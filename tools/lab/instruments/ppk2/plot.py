# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Offline PPK2 waveform renderer built on ``Pillow`` and ``numpy``.

Uses 2x supersampled anti-aliasing and per-column min/max envelopes for long
captures. Downsampling is strictly for display and never alters raw-sample
integration performed by :mod:`lab.instruments.ppk2.analysis`.

Both ``numpy`` and ``PIL`` are imported lazily inside functions so importing
this module never fails on a minimal Python environment.
"""

from __future__ import annotations

import math
import os
import re
import tempfile
from typing import Any
from typing import Dict
from typing import List
from typing import Mapping
from typing import Optional
from typing import Sequence
from typing import Tuple

from .analysis import _slice_bounds
from .analysis import export_events_csv

_SUPERSAMPLE = 2
_MIN_WIDTH = 320
_MIN_HEIGHT = 200
_LOG_FLOOR_UA = 0.1

_BG_COLOR = (255, 255, 255)
_PANEL_BG = (250, 251, 253)
_GRID_COLOR = (224, 229, 236)
_AXIS_COLOR = (75, 85, 99)
_TEXT_COLOR = (31, 41, 55)
_MUTED_COLOR = (107, 114, 128)
_ENV_COLOR = (147, 197, 253)
_LINE_COLOR = (29, 78, 216)
_THRESH_COLOR = (220, 38, 38)
_MARK_COLOR = (124, 58, 237)
_DIG_COLOR = (15, 118, 110)

_CLUSTER_BAND_COLORS: Dict[str, Tuple[int, int, int, int]] = {
    "A": (59, 130, 246, 38),
    "B": (16, 185, 129, 38),
    "C": (245, 158, 11, 42),
    "D": (168, 85, 247, 38),
    "E": (236, 72, 153, 38),
    "F": (20, 184, 166, 38),
    "overlapped": (239, 68, 68, 52),
    "unknown": (107, 114, 128, 38),
    "truncated": (156, 163, 175, 32),
}

_FONT_CANDIDATES = (
    "segoeui.ttf",
    "arial.ttf",
    "C:\\Windows\\Fonts\\segoeui.ttf",
    "C:\\Windows\\Fonts\\arial.ttf",
    "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
    "/usr/share/fonts/TTF/DejaVuSans.ttf",
    "/System/Library/Fonts/Helvetica.ttc",
)


def _load_font(size: int) -> Any:
    from PIL import ImageFont

    for candidate in _FONT_CANDIDATES:
        try:
            return ImageFont.truetype(candidate, size=size)
        except OSError:
            continue
    try:
        return ImageFont.load_default(size=size)
    except TypeError:
        return ImageFont.load_default()


def _parse_channels(digital_channels: Sequence[Any]) -> List[int]:
    if isinstance(digital_channels, (str, bytes)):
        raise ValueError(
            "digital_channels must be a sequence of channels (e.g. ['D0', 'D1']), "
            f"not {digital_channels!r}"
        )
    result: List[int] = []
    seen = set()
    for ch in digital_channels:
        if isinstance(ch, bool):
            raise ValueError(f"invalid digital channel {ch!r}")
        if isinstance(ch, int):
            idx = ch
        elif isinstance(ch, str):
            text = ch.strip().upper()
            if text.startswith("D"):
                text = text[1:]
            idx = int(text)
        else:
            raise ValueError(
                f"digital channel must be int or 'D0'..'D7', got {ch!r}"
            )
        if not 0 <= idx <= 7:
            raise ValueError(
                f"digital channel must be D0..D7 (0..7), got {ch!r}"
            )
        if idx not in seen:
            seen.add(idx)
            result.append(idx)
    return result


def _draw_dashed_line(
    draw: Any,
    x0: float,
    y0: float,
    x1: float,
    y1: float,
    fill: Tuple[int, int, int],
    width: int = 2,
    dash: int = 10,
    gap: int = 6,
) -> None:
    dx = x1 - x0
    dy = y1 - y0
    length = math.hypot(dx, dy)
    if length <= 0:
        return
    ux = dx / length
    uy = dy / length
    pos = 0.0
    while pos < length:
        end = min(length, pos + dash)
        draw.line(
            (x0 + ux * pos, y0 + uy * pos, x0 + ux * end, y0 + uy * end),
            fill=fill,
            width=width,
        )
        pos += dash + gap


def _format_current(val_ua: float, use_ma: bool) -> str:
    if use_ma:
        return f"{val_ua / 1000.0:.2f} mA"
    if abs(val_ua) >= 100.0:
        return f"{val_ua:.1f} uA"
    return f"{val_ua:.2f} uA"


def _format_log_current(val_ua: float) -> str:
    if abs(val_ua) >= 1000.0:
        return f"{val_ua / 1000.0:g} mA"
    return f"{val_ua:g} uA"


def _format_time(t_s: float, use_ms: bool) -> str:
    if use_ms:
        return f"{t_s * 1000.0:.2f} ms"
    return f"{t_s:.3f} s"


def _nice_ticks(lo: float, hi: float, count: int = 5) -> List[float]:
    if not math.isfinite(lo) or not math.isfinite(hi) or hi <= lo:
        return [lo]
    span = hi - lo
    raw_step = span / max(1, count)
    exp = math.floor(math.log10(raw_step))
    frac = raw_step / (10.0 ** exp)
    if frac <= 1.5:
        nice = 1.0
    elif frac <= 3.0:
        nice = 2.0
    elif frac <= 7.0:
        nice = 5.0
    else:
        nice = 10.0
    step = nice * (10.0 ** exp)
    first = math.ceil(lo / step) * step
    ticks: List[float] = []
    val = first
    while val <= hi + 1e-12 * step:
        ticks.append(val)
        val += step
    return ticks if ticks else [lo, hi]


def _log_ticks(lo: float, hi: float) -> Tuple[List[float], List[float]]:
    if lo <= 0:
        lo = _LOG_FLOOR_UA
    if hi <= lo:
        hi = lo * 10.0
    d_lo = int(math.floor(math.log10(lo)))
    d_hi = int(math.ceil(math.log10(hi)))
    majors: List[float] = []
    minors: List[float] = []
    for d in range(d_lo, d_hi + 1):
        base = 10.0 ** d
        if lo <= base <= hi:
            majors.append(base)
        for m in range(2, 10):
            v = m * base
            if lo <= v <= hi:
                minors.append(v)
    if not majors:
        majors = [lo, hi]
    return majors, minors


def _envelope_columns(
    seg: Any, cols: int
) -> Tuple[Any, Any, Any, Any]:
    """Compute per-column ``(valid, col_min, col_max, col_mean)`` without NaN warnings."""
    import numpy as np

    n = seg.size
    edges = np.linspace(0, n, cols + 1, dtype=np.int64)
    col_valid = np.zeros(cols, dtype=bool)
    col_min = np.full(cols, np.nan, dtype=np.float64)
    col_max = np.full(cols, np.nan, dtype=np.float64)
    col_mean = np.full(cols, np.nan, dtype=np.float64)
    for c in range(cols):
        s = int(edges[c])
        e = int(edges[c + 1])
        if e <= s:
            continue
        sl = seg[s:e]
        fin = np.isfinite(sl)
        if not np.any(fin):
            continue
        vals = sl[fin]
        col_valid[c] = True
        col_min[c] = float(np.min(vals))
        col_max[c] = float(np.max(vals))
        col_mean[c] = float(np.mean(vals))
    return col_valid, col_min, col_max, col_mean


def _atomic_save_png(image: Any, output_path: str) -> None:
    parent = os.path.dirname(os.path.abspath(output_path)) or "."
    os.makedirs(parent, exist_ok=True)
    fd, tmp_path = tempfile.mkstemp(prefix=".ppk-plot-", suffix=".png", dir=parent)
    os.close(fd)
    try:
        image.save(tmp_path, format="PNG")
        os.replace(tmp_path, output_path)
    except BaseException:
        try:
            os.remove(tmp_path)
        except OSError:
            pass
        raise


def render_waveform_png(
    trace: Any,
    output_path: str,
    *,
    from_s: Optional[float] = None,
    to_s: Optional[float] = None,
    voltage_mv: Optional[int] = None,
    analysis: Optional[Mapping[str, Any]] = None,
    marks: Sequence[Mapping[str, Any]] = (),
    digital_channels: Sequence[Any] = (),
    yscale: str = "linear",
    width: int = 1400,
    height: int = 600,
    title: Optional[str] = None,
) -> Dict[str, Any]:
    """Render a PPK2 trace (and optional events/marks/digital channels) to PNG."""
    import numpy as np
    from PIL import Image
    from PIL import ImageDraw

    if yscale not in ("linear", "log"):
        raise ValueError(f"yscale must be 'linear' or 'log', got {yscale!r}")
    w = int(width)
    h = int(height)
    if w < _MIN_WIDTH or h < _MIN_HEIGHT:
        raise ValueError(
            f"image dimensions must be at least {_MIN_WIDTH}x{_MIN_HEIGHT}, "
            f"got {w}x{h}"
        )
    channels = _parse_channels(digital_channels)
    rate = int(trace.sample_rate_hz)
    if rate <= 0:
        raise ValueError(f"sample_rate_hz must be positive, got {rate!r}")
    total_len = len(trace.samples_ua)
    if total_len == 0:
        raise ValueError("trace contains zero samples")

    start_idx, end_idx = _slice_bounds(total_len, rate, from_s, to_s)
    seg = np.asarray(trace.samples_ua[start_idx:end_idx], dtype=np.float64)
    t0_s = start_idx / float(rate)
    t1_s = end_idx / float(rate)
    dur_s = max(t1_s - t0_s, 1.0 / float(rate))
    use_ms = dur_s < 2.0

    logic = getattr(trace, "logic", None)
    active_channels = channels if (channels and logic is not None) else []
    dig_gap_px = 18 if active_channels else 0
    dig_h_px = (len(active_channels) * 28 + 12) if active_channels else 0
    min_required_h = max(_MIN_HEIGHT, 58 + 58 + dig_gap_px + dig_h_px + 60)
    if h < min_required_h:
        raise ValueError(
            f"image height {h} is too small for {len(active_channels)} digital "
            f"channel(s); minimum height is {min_required_h}"
        )
    seg_logic = (
        np.asarray(logic[start_idx:end_idx], dtype=np.uint8)
        if active_channels
        else None
    )

    finite = np.isfinite(seg)
    finite_vals = seg[finite]
    mean_ua = float(np.mean(finite_vals)) if finite_vals.size > 0 else math.nan

    # Supersampled geometry.
    sw = w * _SUPERSAMPLE
    sh = h * _SUPERSAMPLE
    pad_l = 104 * _SUPERSAMPLE
    pad_r = 28 * _SUPERSAMPLE
    pad_t = 58 * _SUPERSAMPLE
    pad_b = 58 * _SUPERSAMPLE
    dig_gap = dig_gap_px * _SUPERSAMPLE
    dig_h = dig_h_px * _SUPERSAMPLE
    plot_x0 = pad_l
    plot_x1 = sw - pad_r
    plot_y0 = pad_t
    plot_y1 = sh - pad_b - dig_gap - dig_h
    plot_w = max(1, plot_x1 - plot_x0)
    plot_h = max(1, plot_y1 - plot_y0)

    # Determine Y bounds.
    if finite_vals.size == 0:
        y_lo, y_hi = (0.1, 100.0) if yscale == "log" else (0.0, 100.0)
    elif yscale == "log":
        pos = finite_vals[finite_vals > 0]
        has_non_pos = bool(np.any(finite_vals <= 0))
        if has_non_pos or pos.size == 0:
            raw_lo = _LOG_FLOOR_UA
        else:
            raw_lo = float(np.min(pos))
        raw_hi = float(np.max(finite_vals))
        raw_lo = max(_LOG_FLOOR_UA, raw_lo)
        raw_hi = max(raw_lo * 10.0, raw_hi)
        y_lo = 10.0 ** math.floor(math.log10(raw_lo))
        y_hi = 10.0 ** math.ceil(math.log10(raw_hi))
    else:
        raw_lo = float(np.min(finite_vals))
        raw_hi = float(np.max(finite_vals))
        if raw_hi <= raw_lo:
            level = raw_lo
            raw_lo = min(0.0, level)
            raw_hi = max(level, raw_lo) + max(1.0, abs(level) * 0.2)
        span = raw_hi - raw_lo
        y_lo = max(0.0, raw_lo - 0.05 * span) if raw_lo >= 0 else raw_lo - 0.05 * span
        y_hi = raw_hi + 0.08 * span

    use_ma = y_hi >= 2000.0

    def tx(t_val: float) -> float:
        return plot_x0 + ((t_val - t0_s) / dur_s) * plot_w

    def ty(val_ua: float) -> float:
        if yscale == "log":
            clamped = min(y_hi, max(y_lo, val_ua))
            frac = (math.log10(clamped) - math.log10(y_lo)) / max(
                1e-9, math.log10(y_hi) - math.log10(y_lo)
            )
        else:
            clamped = min(y_hi, max(y_lo, val_ua))
            frac = (clamped - y_lo) / max(1e-9, y_hi - y_lo)
        return plot_y1 - frac * plot_h

    image = Image.new("RGBA", (sw, sh), _BG_COLOR + (255,))
    draw = ImageDraw.Draw(image)
    overlay = Image.new("RGBA", (sw, sh), (0, 0, 0, 0))
    odraw = ImageDraw.Draw(overlay)

    font_title = _load_font(16 * _SUPERSAMPLE)
    font_label = _load_font(12 * _SUPERSAMPLE)
    font_small = _load_font(11 * _SUPERSAMPLE)

    # Panel background.
    draw.rectangle((plot_x0, plot_y0, plot_x1, plot_y1), fill=_PANEL_BG, outline=_AXIS_COLOR, width=2)

    # Event shaded bands (clipped to visible window).
    events = (analysis or {}).get("events") or []
    seen_clusters: List[str] = []
    for ev in events:
        es = float(ev.get("start_s", -1.0))
        ee = float(ev.get("end_s", -1.0))
        if ee <= t0_s or es >= t1_s:
            continue
        cid = str(ev.get("cluster", "unknown"))
        if cid not in seen_clusters:
            seen_clusters.append(cid)
        color = _CLUSTER_BAND_COLORS.get(cid, _CLUSTER_BAND_COLORS["unknown"])
        xs = max(plot_x0, int(tx(es)))
        if xs >= plot_x1:
            continue
        xe = min(plot_x1, max(xs + 2, int(tx(ee))))
        odraw.rectangle((xs, plot_y0 + 2, xe, plot_y1 - 2), fill=color)
        if es >= t0_s:
            marker_rgb = color[:3]
            odraw.line((xs, plot_y0 + 2, xs, plot_y1 - 2), fill=marker_rgb + (140,), width=2)

    image = Image.alpha_composite(image, overlay)
    draw = ImageDraw.Draw(image)

    # Gridlines and ticks.
    if yscale == "log":
        y_majors, y_minors = _log_ticks(y_lo, y_hi)
        for v in y_minors:
            yy = ty(v)
            draw.line((plot_x0, yy, plot_x1, yy), fill=(238, 241, 245), width=1)
        for v in y_majors:
            yy = ty(v)
            draw.line((plot_x0, yy, plot_x1, yy), fill=_GRID_COLOR, width=2)
            lbl = _format_log_current(v)
            draw.text((plot_x0 - 8 * _SUPERSAMPLE, yy), lbl, fill=_MUTED_COLOR, font=font_small, anchor="rm")
    else:
        for v in _nice_ticks(y_lo, y_hi, 5):
            yy = ty(v)
            draw.line((plot_x0, yy, plot_x1, yy), fill=_GRID_COLOR, width=2)
            lbl = _format_current(v, use_ma)
            draw.text((plot_x0 - 8 * _SUPERSAMPLE, yy), lbl, fill=_MUTED_COLOR, font=font_small, anchor="rm")

    x_ticks = _nice_ticks(t0_s, t1_s, 6)
    tick_y = (plot_y1 + dig_gap + dig_h) if active_channels else plot_y1
    for t_val in x_ticks:
        xx = tx(t_val)
        draw.line((xx, plot_y0, xx, plot_y1), fill=_GRID_COLOR, width=2)
        draw.text((xx, tick_y + 6 * _SUPERSAMPLE), _format_time(t_val, use_ms), fill=_MUTED_COLOR, font=font_small, anchor="mt")

    # Waveform plotting (display envelope when samples > pixel columns).
    display_cols = max(1, w - (pad_l + pad_r) // _SUPERSAMPLE)
    bin_width_ms = (dur_s / float(display_cols)) * 1000.0 if seg.size > display_cols else (1000.0 / float(rate))
    if seg.size > display_cols:
        col_valid, col_min, col_max, col_mean = _envelope_columns(seg, display_cols)
        xs = np.linspace(plot_x0, plot_x1, display_cols)
        # Draw min/max vertical envelope bars first.
        for c in range(display_cols):
            if not col_valid[c]:
                continue
            xx = float(xs[c])
            y_hi_px = ty(float(col_max[c]))
            y_lo_px = ty(float(col_min[c]))
            if y_lo_px - y_hi_px < 1.5:
                y_hi_px -= 0.75
                y_lo_px += 0.75
            draw.line((xx, y_hi_px, xx, y_lo_px), fill=_ENV_COLOR, width=2)
        # Draw mean polyline, breaking cleanly at NaN gap columns.
        run_pts: List[Tuple[float, float]] = []
        for c in range(display_cols):
            if col_valid[c]:
                run_pts.append((float(xs[c]), ty(float(col_mean[c]))))
            elif run_pts:
                if len(run_pts) >= 2:
                    draw.line(run_pts, fill=_LINE_COLOR, width=3)
                else:
                    px, py = run_pts[0]
                    draw.ellipse((px - 2, py - 2, px + 2, py + 2), fill=_LINE_COLOR)
                run_pts = []
        if len(run_pts) >= 2:
            draw.line(run_pts, fill=_LINE_COLOR, width=3)
        elif len(run_pts) == 1:
            px, py = run_pts[0]
            draw.ellipse((px - 2, py - 2, px + 2, py + 2), fill=_LINE_COLOR)
    else:
        run_pts = []
        for i in range(seg.size):
            if finite[i]:
                xx = tx(t0_s + i / float(rate))
                run_pts.append((xx, ty(float(seg[i]))))
            elif run_pts:
                if len(run_pts) >= 2:
                    draw.line(run_pts, fill=_LINE_COLOR, width=3)
                else:
                    px, py = run_pts[0]
                    draw.ellipse((px - 2, py - 2, px + 2, py + 2), fill=_LINE_COLOR)
                run_pts = []
        if len(run_pts) >= 2:
            draw.line(run_pts, fill=_LINE_COLOR, width=3)
        elif len(run_pts) == 1:
            px, py = run_pts[0]
            draw.ellipse((px - 2, py - 2, px + 2, py + 2), fill=_LINE_COLOR)

    # Threshold horizontal reference line if present in analysis.
    params = (analysis or {}).get("analysis_params") or {}
    eff_thr = params.get("effective_threshold_ua")
    if eff_thr is None and params.get("detect_events"):
        eff_thr = params.get("threshold_ua")
    if isinstance(eff_thr, (int, float)) and y_lo <= float(eff_thr) <= y_hi:
        yy = ty(float(eff_thr))
        _draw_dashed_line(draw, plot_x0, yy, plot_x1, yy, _THRESH_COLOR, width=2)
        draw.text(
            (plot_x1 - 6 * _SUPERSAMPLE, yy - 4 * _SUPERSAMPLE),
            f"thr {_format_current(float(eff_thr), use_ma)}",
            fill=_THRESH_COLOR,
            font=font_small,
            anchor="rb",
        )

    # User marks vertical lines.
    for m in marks:
        if "time_s" not in m:
            continue
        mt = float(m["time_s"])
        if t0_s <= mt <= t1_s:
            xx = tx(mt)
            _draw_dashed_line(draw, xx, plot_y0, xx, plot_y1, _MARK_COLOR, width=2)
            label = str(m.get("name", "mark"))
            draw.text(
                (xx + 4 * _SUPERSAMPLE, plot_y0 + 6 * _SUPERSAMPLE),
                label,
                fill=_MARK_COLOR,
                font=font_small,
                anchor="lt",
            )

    # Digital channels strip.
    if active_channels and seg_logic is not None:
        strip_y0 = plot_y1 + dig_gap
        draw.rectangle(
            (plot_x0, strip_y0, plot_x1, strip_y0 + dig_h),
            fill=_PANEL_BG,
            outline=_AXIS_COLOR,
            width=2,
        )
        row_h = 28 * _SUPERSAMPLE
        valid_mask = np.isfinite(seg)
        for row_i, ch in enumerate(active_channels):
            ry_base = strip_y0 + 6 * _SUPERSAMPLE + (row_i + 1) * row_h - 6 * _SUPERSAMPLE
            ry_hi = ry_base - 14 * _SUPERSAMPLE
            draw.text(
                (plot_x0 - 8 * _SUPERSAMPLE, (ry_base + ry_hi) / 2.0),
                f"D{ch}",
                fill=_DIG_COLOR,
                font=font_small,
                anchor="rm",
            )
            bits = ((seg_logic >> ch) & 1).astype(np.uint8)
            edges = np.linspace(0, bits.size, display_cols + 1, dtype=np.int64)
            prev_y: Optional[float] = None
            pts: List[Tuple[float, float]] = []
            xs = np.linspace(plot_x0, plot_x1, display_cols)
            for c in range(display_cols):
                s = int(edges[c])
                e = max(s + 1, int(edges[c + 1]))
                if s >= bits.size:
                    break
                end_i = min(bits.size, e)
                sl = bits[s:end_i][valid_mask[s:end_i]]
                if sl.size == 0:
                    if len(pts) >= 2:
                        draw.line(pts, fill=_DIG_COLOR, width=2)
                    pts = []
                    prev_y = None
                    continue
                col_lo = int(sl.min())
                col_hi = int(sl.max())
                xx = float(xs[c])
                if col_lo != col_hi:
                    # Preserve narrow pulses inside downsampled pixel columns.
                    if pts and len(pts) >= 2:
                        draw.line(pts, fill=_DIG_COLOR, width=2)
                    elif pts:
                        px, py = pts[0]
                        draw.line((px, py, xx, py), fill=_DIG_COLOR, width=2)
                    pts = []
                    draw.line((xx, ry_base, xx, ry_hi), fill=_DIG_COLOR, width=2)
                    end_val = int(sl[-1])
                    prev_y = ry_hi if end_val else ry_base
                    pts.append((xx, prev_y))
                else:
                    yy = ry_hi if col_hi else ry_base
                    if prev_y is not None and yy != prev_y:
                        pts.append((xx, prev_y))
                    pts.append((xx, yy))
                    prev_y = yy
            if len(pts) >= 2:
                draw.line(pts, fill=_DIG_COLOR, width=2)

    # Title and metadata annotations.
    source_name = os.path.basename(str(getattr(trace, "source_path", "") or "trace"))
    header = title or f"PPK2 Waveform - {source_name}"
    draw.text((plot_x0, 14 * _SUPERSAMPLE), header, fill=_TEXT_COLOR, font=font_title, anchor="lt")

    v_text = f"{int(voltage_mv)} mV" if voltage_mv is not None else "unknown voltage"
    mean_text = _format_current(mean_ua, use_ma) if math.isfinite(mean_ua) else "n/a"
    info_parts = [
        f"{rate} Hz",
        v_text,
        f"[{_format_time(t0_s, use_ms)} .. {_format_time(t1_s, use_ms)}]",
        f"mean {mean_text}",
        f"bin {bin_width_ms:.3f} ms",
    ]
    if analysis and "event_count" in analysis:
        info_parts.append(f"events {analysis['event_count']}")
    draw.text(
        (plot_x1, 18 * _SUPERSAMPLE),
        " | ".join(info_parts),
        fill=_MUTED_COLOR,
        font=font_label,
        anchor="rt",
    )

    # Cluster legend in footer left.
    if seen_clusters:
        lx = plot_x0
        ly = sh - 22 * _SUPERSAMPLE
        for cid in seen_clusters[:8]:
            color = _CLUSTER_BAND_COLORS.get(cid, _CLUSTER_BAND_COLORS["unknown"])
            draw.rectangle(
                (lx, ly - 6 * _SUPERSAMPLE, lx + 12 * _SUPERSAMPLE, ly + 6 * _SUPERSAMPLE),
                fill=color[:3] + (160,),
                outline=color[:3],
            )
            draw.text((lx + 16 * _SUPERSAMPLE, ly), cid, fill=_TEXT_COLOR, font=font_small, anchor="lm")
            lx += (36 + len(cid) * 8) * _SUPERSAMPLE

    draw.text(
        (plot_x1, sh - 22 * _SUPERSAMPLE),
        f"yscale={yscale} | display envelope only (integration uses raw samples)",
        fill=_MUTED_COLOR,
        font=font_small,
        anchor="rm",
    )

    final_img = image.convert("RGB").resize((w, h), Image.Resampling.LANCZOS)
    _atomic_save_png(final_img, output_path)
    return {
        "output": output_path,
        "width": w,
        "height": h,
        "from_s": t0_s,
        "to_s": t1_s,
        "samples_plotted": int(seg.size),
        "bin_width_ms": bin_width_ms,
        "yscale": yscale,
        "digital_channels": [f"D{ch}" for ch in active_channels],
    }


def render_plot_bundle(
    trace: Any,
    bundle_dir: str,
    analysis: Mapping[str, Any],
    *,
    voltage_mv: Optional[int] = None,
    marks: Sequence[Mapping[str, Any]] = (),
    digital_channels: Sequence[Any] = (),
    yscale: str = "linear",
) -> Dict[str, Any]:
    """Generate ``overview.png``, ``cycle.png``, per-cluster plots, and ``events.csv``."""
    os.makedirs(bundle_dir, exist_ok=True)
    artifacts: Dict[str, Any] = {"bundle_dir": bundle_dir, "clusters": {}}

    overview_path = os.path.join(bundle_dir, "overview.png")
    artifacts["overview"] = render_waveform_png(
        trace,
        overview_path,
        voltage_mv=voltage_mv,
        analysis=analysis,
        marks=marks,
        digital_channels=digital_channels,
        yscale=yscale,
        title="Overview",
    )["output"]

    events = analysis.get("events") or []
    events_csv = os.path.join(bundle_dir, "events.csv")
    export_events_csv(events, events_csv)
    artifacts["events_csv"] = events_csv

    duration_s = float(trace.duration_s)
    clusters = analysis.get("clusters") or []
    clean_events = [ev for ev in events if not ev.get("truncated")]

    # Representative cycle zoom: around the first cluster's second event for 1.2 periods.
    cycle_t0, cycle_t1 = 0.0, min(duration_s, 1.0)
    if clean_events and clusters:
        first_c = clusters[0]
        p_ms = first_c.get("period_median_ms")
        c_evs = [ev for ev in clean_events if ev.get("cluster") == first_c["cluster"]]
        if p_ms and c_evs:
            anchor = c_evs[min(1, len(c_evs) - 1)]
            span_s = min(duration_s, max(0.02, (float(p_ms) / 1000.0) * 1.2))
            cycle_t0 = max(0.0, float(anchor["start_s"]) - 0.1 * span_s)
            cycle_t1 = min(duration_s, cycle_t0 + span_s)
        elif c_evs:
            anchor = c_evs[0]
            pad = max(0.005, float(anchor["duration_ms"]) / 1000.0)
            cycle_t0 = max(0.0, float(anchor["start_s"]) - pad)
            cycle_t1 = min(duration_s, float(anchor["end_s"]) + pad)

    if cycle_t1 > cycle_t0:
        cycle_path = os.path.join(bundle_dir, "cycle.png")
        artifacts["cycle"] = render_waveform_png(
            trace,
            cycle_path,
            from_s=cycle_t0,
            to_s=cycle_t1,
            voltage_mv=voltage_mv,
            analysis=analysis,
            marks=marks,
            digital_channels=digital_channels,
            yscale=yscale,
            title="Representative Cycle",
        )["output"]

    for cl in clusters:
        cid = str(cl["cluster"])
        if cid in ("overlapped", "unknown", "truncated"):
            continue
        if not re.match(r"^[A-Za-z0-9_-]+$", cid):
            continue
        c_evs = [ev for ev in clean_events if ev.get("cluster") == cid]
        if not c_evs:
            continue
        c_evs.sort(key=lambda item: float(item["duration_ms"]))
        rep = c_evs[len(c_evs) // 2]
        pad = max(0.001, (float(rep["duration_ms"]) / 1000.0) * 0.5)
        e0 = max(0.0, float(rep["start_s"]) - pad)
        e1 = min(duration_s, float(rep["end_s"]) + pad)
        if e1 <= e0:
            continue
        cl_path = os.path.join(bundle_dir, f"cluster_{cid}.png")
        artifacts["clusters"][cid] = render_waveform_png(
            trace,
            cl_path,
            from_s=e0,
            to_s=e1,
            voltage_mv=voltage_mv,
            analysis=analysis,
            marks=marks,
            digital_channels=digital_channels,
            yscale=yscale,
            title=f"Cluster {cid} ({cl.get('candidate', cid)})",
        )["output"]

    return artifacts


__all__ = [
    "render_plot_bundle",
    "render_waveform_png",
]
