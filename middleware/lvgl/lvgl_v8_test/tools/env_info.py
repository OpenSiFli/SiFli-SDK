#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Test-environment snapshot shared by the LVGL v8 benchmark report generators.

The measure / stress report and the baseline comparison report both embed the same
block, so a report can always be attributed to a board, a firmware binary, an SDK
commit and a render path months after the fact. Values that cannot be resolved are
reported as "-" and listed under "Missing", never guessed.

Configuration is read from the build's .config, not from proj.conf: .config is the
resolved result of proj.conf > board.conf > Kconfig defaults.
"""
import html
import json
import platform
import re
import subprocess
from datetime import datetime
from pathlib import Path

import hw_config

TOOLS_DIR = Path(__file__).resolve().parent
PROJECT_DIR = TOOLS_DIR.parent / "project"
SDK_ROOT = TOOLS_DIR.parents[3]
LVGL_HEADER = SDK_ROOT / "external" / "lvgl_v8" / "lvgl.h"
ENV_TAG = "lvbench-env"


def _dash(v):
    return v if v not in (None, "") else "-"


# ---------------------------------------------------------------------------
# data sources
# ---------------------------------------------------------------------------
def _read_kconfig(path):
    """Parse a build .config into {key: value}, disabled symbols map to None."""
    cfg = {}
    try:
        text = path.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return cfg
    for line in text.splitlines():
        line = line.strip()
        if line.startswith("# CONFIG_") and line.endswith(" is not set"):
            cfg[line[2:].split(" is not set")[0].strip()] = None
        elif line.startswith("CONFIG_") and "=" in line:
            k, v = line.split("=", 1)
            cfg[k.strip()] = v.strip().strip('"')
    return cfg


def _flag(cfg, key):
    """A missing key is distinct from an explicitly disabled option."""
    if key not in cfg:
        return "-"
    return "on" if cfg.get(key) not in (None, "", "n") else "off"


def _git(*args):
    """Run git in the SDK root; returns '' when git or the repo is unavailable."""
    try:
        r = subprocess.run(["git", "-C", str(SDK_ROOT), *args],
                           capture_output=True, text=True, timeout=10)
    except (OSError, subprocess.SubprocessError):
        return ""
    return r.stdout.strip() if r.returncode == 0 else ""


def _lvgl_version():
    try:
        text = LVGL_HEADER.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return "-"

    def num(name):
        m = re.search(rf"#define\s+{name}\s+(\d+)", text)
        return m.group(1) if m else "?"

    return f"{num('LVGL_VERSION_MAJOR')}.{num('LVGL_VERSION_MINOR')}.{num('LVGL_VERSION_PATCH')}"


def _pyserial_version():
    try:
        import serial
        return getattr(serial, "__version__", "?")
    except ImportError:
        return "-"


def _render_path(cfg):
    """The legacy API can also use EPIC. Its drawing mode is not in .config."""
    epic = _flag(cfg, "CONFIG_BSP_USING_EPIC")
    if epic == "on" and _flag(cfg, "CONFIG_DRV_EPIC_NEW_API") == "on":
        return "EPIC hardware draw (LV_USE_GPU_SIFLI_EPIC)"
    return "software draw (lv_draw_sw)" if epic == "off" else "-"


def _fb_mode(cfg):
    for key, label in (
        ("CONFIG_LCD_FB_USING_TWO_UNCOMPRESSED", "two uncompressed framebuffers"),
        ("CONFIG_LCD_FB_USING_TWO_COMPRESSED", "two compressed framebuffers"),
        ("CONFIG_LCD_FB_USING_ONE_UNCOMPRESSED", "one uncompressed framebuffer"),
        ("CONFIG_LCD_FB_USING_ONE_COMPRESSED", "one compressed framebuffer"),
        ("CONFIG_LCD_FB_USING_NONE", "no framebuffer"),
    ):
        if _flag(cfg, key) == "on":
            lines = cfg.get("CONFIG_LV_FB_LINE_NUM")
            return f"{label}, {lines} lines" if lines else label
    return "-"


def _mtime(path):
    try:
        return datetime.fromtimestamp(path.stat().st_mtime).strftime("%Y-%m-%d %H:%M")
    except OSError:
        return "-"


def _bytes(n):
    return f"{n:,} B"


# ---------------------------------------------------------------------------
# collector
# ---------------------------------------------------------------------------
def collect(w=None, h=None, mode=None, rounds=None, pages=None, board=None, *,
            port=hw_config.SERIAL_PORT, baud=hw_config.SERIAL_BAUD,
            relay=hw_config.RELAY_PORT, relay_channel=hw_config.RELAY_CHANNEL, no_reset=False):
    """Collect the environment of one benchmark run.

    w / h come from the runtime READY line; mode / rounds / pages describe the run.
    Returns {"meta": {...}, "hardware": {...}, "software": {...}, "missing": [...]}.
    """
    board = board or hw_config.BOARD
    build_dir = PROJECT_DIR / f"build_{board}"
    cfg_path = build_dir / ".config"
    cfg = _read_kconfig(cfg_path)
    fw = build_dir / "output" / "main.bin"
    sha = _git("rev-parse", "--short", "HEAD")
    branch = _git("rev-parse", "--abbrev-ref", "HEAD")
    dirty = bool(_git("status", "--porcelain", "--untracked-files=no"))

    freetype = _flag(cfg, "CONFIG_LV_USING_FREETYPE_ENGINE")
    cache = cfg.get("CONFIG_FT_CACHE_SIZE")
    if freetype == "on" and cache:
        freetype = f"on, cache {cache} B"
    image_cache = cfg.get("CONFIG_IMAGE_CACHE_IN_PSRAM_SIZE")
    hardware = {
        "Board": board,
        "SoC": hw_config.CHIP,
        "Display": f"{w}x{h}" if w and h else "-",
        "Console UART": f"{port} @ {baud} baud",
        "Reset relay": "disabled" if no_reset else f"{relay} ch{relay_channel} (power pulse)",
        "Host": f"{platform.system()} {platform.release()} ({platform.machine()})",
        "Host Python": f"{platform.python_version()} / pyserial {_pyserial_version()}",
    }
    software = {
        "LVGL": f"v{_lvgl_version()}",
        "Render path": _render_path(cfg),
        "Color depth": _dash(cfg.get("CONFIG_LV_COLOR_DEPTH")),
        "LCD framebuffer": _fb_mode(cfg),
        "FreeType": freetype,
        "Image cache (PSRAM)": f"{image_cache} B" if image_cache else "-",
        "Firmware": (f"{fw.name} {_bytes(fw.stat().st_size)}, built {_mtime(fw)}"
                     if fw.exists() else "-"),
        "Build .config": f"{cfg_path.relative_to(SDK_ROOT).as_posix()} ({_mtime(cfg_path)})" if cfg else "-",
        "SDK commit": (f"{sha} on {branch}{' (worktree modified)' if dirty else ''}"
                       if sha else "-"),
        "Collector": "/".join(str(x) for x in (mode, f"{rounds} round(s)" if rounds else None,
                                               f"pages {pages}" if pages else None) if x) or "-",
    }
    meta = {"Generated": datetime.now().strftime("%Y-%m-%d %H:%M:%S")}
    missing = [f"{section}: {k}" for section, d in (("hardware", hardware),
                                                     ("software", software))
               for k, v in d.items() if v == "-"]
    return {"meta": meta, "hardware": hardware, "software": software, "missing": missing}


# ---------------------------------------------------------------------------
# rendering
# ---------------------------------------------------------------------------
def _safe_json(env):
    # "</" would terminate the surrounding <script> tag early
    return json.dumps(env, ensure_ascii=False).replace("</", "<\\/")


def render_html(env):
    """Environment block for the measure / stress report."""
    if not env:
        return ""
    rows = []
    for section, title in (("hardware", "Hardware"), ("software", "Software")):
        rows.append(f'<tr><th colspan="2" class="envhead">{title}</th></tr>')
        for k, v in env.get(section, {}).items():
            rows.append(f'<tr><th>{html.escape(k)}</th><td>{html.escape(str(v))}</td></tr>')
    if env.get("missing"):
        rows.append(f'<tr><th>Missing</th><td>{html.escape(", ".join(env["missing"]))}</td></tr>')
    gen = html.escape(env.get("meta", {}).get("Generated", "-"))
    return f"""
<div class="env">
<h2>Test environment</h2>
<table class="envt">
{''.join(rows)}
</table>
<div class="envnote">Generated: {gen}</div>
</div>
<script type="application/json" id="{ENV_TAG}">{_safe_json(env)}</script>"""


def render_diff_html(base, cur):
    """Baseline vs current environment table for the comparison report.

    A baseline collected before the environment block existed yields None: its rows
    print "-" instead of failing the comparison.
    """
    base = base or {}
    cur = cur or {}
    rows = []
    for section, title in (("hardware", "Hardware"), ("software", "Software")):
        rows.append(f'<tr><th colspan="3" class="envhead">{title}</th></tr>')
        keys = list(dict.fromkeys(list(base.get(section, {})) + list(cur.get(section, {}))))
        for k in keys:
            rows.append(f'<tr><th>{html.escape(k)}</th>'
                        f'<td>{html.escape(str(base.get(section, {}).get(k, "-")))}</td>'
                        f'<td>{html.escape(str(cur.get(section, {}).get(k, "-")))}</td></tr>')
    note = "" if base else ('<div class="envnote">Baseline report has no environment block '
                           '(collected before this field existed).</div>')
    gen = cur.get("meta", {}).get("Generated", "-")
    return f"""
<div class="env">
<h2>Test environment</h2>
<table class="envt">
<tr><th></th><th>Baseline</th><th>Current ({html.escape(gen)})</th></tr>
{''.join(rows)}
</table>
{note}
</div>"""


def load_from_html(path):
    """Extract the embedded environment from a generated report, or None."""
    try:
        text = Path(path).read_text(encoding="utf-8", errors="replace")
    except OSError:
        return None
    m = re.search(rf'<script type="application/json" id="{ENV_TAG}">(.*?)</script>',
                  text, re.S)
    if not m:
        return None
    try:
        return json.loads(m.group(1).replace("<\\/", "</"))
    except ValueError:
        return None
