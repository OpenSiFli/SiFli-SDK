# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""LVGL automated test session helper for ``harness: pytest`` suites.

Talks to ``middleware/lvgl/lv_autotest.c`` over the MSH console through a
standard :class:`~lab.runner.pytest_plugin.Dut`, adding:

* touch (tap / double_tap / long_press / swipe), keypad, and rotary encoder
  injection backed by the firmware's non-blocking ring queue;
* structured visible widget-tree parsing (with off-screen scroll clipping and
  FNV-1a hash matching for long strings exceeding ``RT_CONSOLEBUF_SIZE``);
* silent render frame-counter, active ``gui_app_fwk`` page, and RT-Thread heap
  queries;
* streaming PackBits16/PackBits RGB565 screen & ROI snapshot decoding with
  CRC32 integrity verification;
* two-phase bare ``\\r`` timeout probing so a dropped newline on a 1 Mbaud UART
  never causes a duplicate touch event, plus incremental fast-fail crash
  detection (``HardFault``, ``RT_ASSERT``, ``LV_ASSERT``, watchdog reset).
"""

from __future__ import annotations

import base64
import math
import os
import re
import time
import zlib
from dataclasses import dataclass
from typing import Any
from typing import Dict
from typing import List
from typing import Optional
from typing import Sequence
from typing import Tuple
from typing import Union

from .lvgl_image import ROI
from .lvgl_image import image_from_rgb_bytes
from .lvgl_image import rgb565_le_to_rgb888
from .simulator import is_timeout_error

#: RT-Thread's default ``FINSH_CMD_SIZE`` is 80 bytes (including terminator).
MAX_MSH_COMMAND_LEN = 78

#: Upper bound on snapshot width/height to reject corrupted UART headers early.
MAX_SNAPSHOT_DIM = 4096

_FATAL_PATTERNS = (
    re.compile(r"\bHardFault\b|Hard fault on thread|bus fault|usage fault|mem manage", re.IGNORECASE),
    re.compile(r"\bpsf Status\s*:", re.IGNORECASE),
    re.compile(r"assertion failed at function|RT_ASSERT|LV_ASSERT", re.IGNORECASE),
    re.compile(r"watchdog\s+(?:timeout|reset)|WDT\s+reset", re.IGNORECASE),
)

_PROMPT_RE = re.compile(r"msh\s*/?>")
_CMD_NOT_FOUND_RE = re.compile(r"command not found", re.IGNORECASE)
_KV_TOKEN_RE = re.compile(r'([a-zA-Z0-9_]+)=("(?:\\.|[^"\\])*"|\S+)')
_TREE_BEGIN_RE = re.compile(r"@TREE:BEGIN\s+scr=(\d+)x(\d+)\s+rot=(\d+)")
_TREE_END_RE = re.compile(r"@TREE:END\s+count=(\d+)")
_STATS_RE = re.compile(
    r"@STATS:frames=(\d+)\s+tick_ms=(\d+)(?:\s+last_ms=(\d+))?\s+anims=(\d+)"
    r"(?:\s+w=(\d+)\s+h=(\d+)\s+rot=(\d+))?"
)
_SNAP_BEGIN_RE = re.compile(
    r"@SNAP:BEGIN\s+w=(\d+)\s+h=(\d+)(?:\s+x=(-?\d+)\s+y=(-?\d+))?"
    r"\s+fmt=(\S+)\s+raw=(\d+)\s+enc=(\S+)"
)
_SNAP_END_RE = re.compile(r"@SNAP:END\s+enc_bytes=(\d+)\s+crc32=([0-9a-fA-F]{1,8})")
_IN_QUEUED_RE = re.compile(r"@IN:QUEUED\s+id=(\d+)")
_IN_ERR_RE = re.compile(r"@(?:IN|TREE|STATS|SNAP|AT):ERR\s+reason=(\S+)")


class LvglCrashError(AssertionError):
    """Raised immediately when the firmware emits a fault or assertion banner."""


def _cmd_not_found_hint(text: str) -> str:
    if not _CMD_NOT_FOUND_RE.search(text):
        return ""
    return (
        "\nHint: the firmware reported 'command not found'; the LVGL autotest "
        "commands (ui_tree/ui_stats/ui_input/ui_snap) need "
        "CONFIG_LVGL_USING_AUTOTEST=y."
    )


def fnv1a_utf8(text: str) -> Tuple[int, str]:
    """Compute ``(byte_length, 8_hex_char_fnv1a)`` matching ``lv_autotest.c``."""
    raw = text.encode("utf-8")
    h = 0x811C9DC5
    for byte in raw:
        h ^= byte
        h = (h * 0x01000193) & 0xFFFFFFFF
    return len(raw), f"{h:08x}"


def _unescape_quoted(token: str) -> str:
    if len(token) >= 2 and token[0] == '"' and token[-1] == '"':
        token = token[1:-1]
    out: List[str] = []
    i = 0
    while i < len(token):
        ch = token[i]
        if ch == "\\" and i + 1 < len(token):
            nxt = token[i + 1]
            if nxt == "n":
                out.append("\n")
            elif nxt == "r":
                out.append("\r")
            elif nxt in ('"', "\\"):
                out.append(nxt)
            else:
                out.append(nxt)
            i += 2
        else:
            out.append(ch)
            i += 1
    return "".join(out)


def _parse_int_quad(raw: str) -> Tuple[int, int, int, int]:
    parts = [int(p) for p in raw.split(",")]
    if len(parts) != 4:
        raise ValueError(f"Expected 4 comma-separated ints, got {raw!r}")
    return (parts[0], parts[1], parts[2], parts[3])


def decode_packbits(encoded: bytes, expected_len: int) -> bytes:
    """Decompress classic 8-bit PackBits RLE bytes."""
    if expected_len < 0:
        raise ValueError(f"Negative expected_len {expected_len}")
    out = bytearray()
    pos = 0
    n = len(encoded)
    while pos < n:
        hdr = encoded[pos]
        pos += 1
        if hdr <= 127:
            count = hdr + 1
            if pos + count > n:
                raise ValueError("Truncated PackBits literal packet")
            if len(out) + count > expected_len:
                raise ValueError("PackBits stream exceeds expected byte length")
            out.extend(encoded[pos : pos + count])
            pos += count
        elif hdr >= 129:
            count = 257 - hdr
            if pos >= n:
                raise ValueError("Truncated PackBits run packet")
            if len(out) + count > expected_len:
                raise ValueError("PackBits stream exceeds expected byte length")
            out.extend(bytes([encoded[pos]]) * count)
            pos += 1
    if len(out) != expected_len:
        raise ValueError(
            f"PackBits decoded {len(out)} bytes, expected {expected_len}"
        )
    return bytes(out)


def decode_packbits16(encoded: bytes, expected_len: int) -> bytes:
    """Decompress 16-bit pixel PackBits RLE bytes emitted by ``lv_autotest.c``."""
    if expected_len < 0:
        raise ValueError(f"Negative expected_len {expected_len}")
    out = bytearray()
    pos = 0
    n = len(encoded)
    while pos < n:
        hdr = encoded[pos]
        pos += 1
        if hdr <= 127:
            count = (hdr + 1) * 2
            if pos + count > n:
                raise ValueError("Truncated PackBits16 literal packet")
            if len(out) + count > expected_len:
                raise ValueError("PackBits16 stream exceeds expected byte length")
            out.extend(encoded[pos : pos + count])
            pos += count
        elif hdr >= 129:
            count = 257 - hdr
            if pos + 2 > n:
                raise ValueError("Truncated PackBits16 run packet")
            if len(out) + (count * 2) > expected_len:
                raise ValueError("PackBits16 stream exceeds expected byte length")
            out.extend(encoded[pos : pos + 2] * count)
            pos += 2
    if len(out) != expected_len:
        raise ValueError(
            f"PackBits16 decoded {len(out)} bytes, expected {expected_len}"
        )
    return bytes(out)


@dataclass(frozen=True)
class Widget:
    """One visible widget exported by ``ui_tree``."""

    id: int
    parent_id: int
    depth: int
    type: str
    rect: Tuple[int, int, int, int]
    clip: Tuple[int, int, int, int]
    text: Optional[str] = None
    text_prefix: Optional[str] = None
    text_len: Optional[int] = None
    text_fnv1a: Optional[str] = None
    value: Optional[int] = None
    min_value: Optional[int] = None
    max_value: Optional[int] = None
    selected: Optional[int] = None
    checked: Optional[bool] = None
    focused: bool = False
    disabled: bool = False
    clickable: bool = False

    @property
    def center(self) -> Tuple[int, int]:
        """Center point of the visible ``clip`` area, safe for touch injection."""
        return ((self.clip[0] + self.clip[2]) // 2, (self.clip[1] + self.clip[3]) // 2)

    @property
    def roi(self) -> ROI:
        """Visible ``(x, y, width, height)`` bounding box suitable for ``snapshot``."""
        return (
            self.clip[0],
            self.clip[1],
            self.clip[2] - self.clip[0] + 1,
            self.clip[3] - self.clip[1] + 1,
        )

    @property
    def width(self) -> int:
        return self.rect[2] - self.rect[0] + 1

    @property
    def height(self) -> int:
        return self.rect[3] - self.rect[1] + 1

    @property
    def visible_width(self) -> int:
        return self.clip[2] - self.clip[0] + 1

    @property
    def visible_height(self) -> int:
        return self.clip[3] - self.clip[1] + 1

    @property
    def display_text(self) -> str:
        """Inline ``text`` if short, else ``text_prefix`` (or ``""``)."""
        if self.text is not None:
            return self.text
        return self.text_prefix or ""

    def matches_text(self, expected: str) -> bool:
        """Exact match against inline ``text`` or long-text ``(len, fnv1a)``."""
        if self.text is not None:
            return self.text == expected
        if self.text_fnv1a is not None and self.text_len is not None:
            exp_len, exp_hash = fnv1a_utf8(expected)
            return exp_len == self.text_len and exp_hash.lower() == self.text_fnv1a.lower()
        return False


def parse_node_line(line: str) -> Optional[Widget]:
    """Parse one ``@NODE:...`` line into a :class:`Widget`."""
    idx = line.find("@NODE:")
    if idx < 0:
        return None
    body = line[idx + len("@NODE:") :].strip()
    fields = {k: v for k, v in _KV_TOKEN_RE.findall(body)}
    if "id" not in fields or "t" not in fields or "r" not in fields:
        return None

    rect = _parse_int_quad(fields["r"])
    clip = _parse_int_quad(fields["c"]) if "c" in fields else rect
    checked: Optional[bool] = None
    if "chk" in fields:
        checked = int(fields["chk"]) != 0
    elif "st" in fields and "CHECKED" in fields["st"]:
        checked = True

    return Widget(
        id=int(fields["id"]),
        parent_id=int(fields.get("p", "0")),
        depth=int(fields.get("d", "0")),
        type=fields["t"],
        rect=rect,
        clip=clip,
        text=_unescape_quoted(fields["txt"]) if "txt" in fields else None,
        text_prefix=_unescape_quoted(fields["pfx"]) if "pfx" in fields else None,
        text_len=int(fields["len"]) if "len" in fields else None,
        text_fnv1a=fields["fnv"].lower() if "fnv" in fields else None,
        value=int(fields["val"]) if "val" in fields else None,
        min_value=int(fields["min"]) if "min" in fields else None,
        max_value=int(fields["max"]) if "max" in fields else None,
        selected=int(fields["sel"]) if "sel" in fields else None,
        checked=checked,
        focused=fields.get("foc") == "1",
        disabled=fields.get("dis") == "1" or ("st" in fields and "DISABLED" in fields["st"]),
        clickable=fields.get("clk") == "1",
    )


class LvglSession:
    """High-level LVGL UI automation driver over :class:`~lab.runner.pytest_plugin.Dut`."""

    def __init__(
        self,
        dut: Any,
        *,
        command_timeout: float = 5.0,
        probe_timeout: float = 1.0,
        prefer_pil: bool = True,
    ) -> None:
        self.dut = dut
        self.command_timeout = float(command_timeout)
        self.probe_timeout = float(probe_timeout)
        self.prefer_pil = prefer_pil
        self.last_screen_size: Optional[Tuple[int, int]] = None
        self.last_rotation: int = 0
        self._health_cursor = len(self._transcript())
        self._last_match_end_offset = 0
        self._strict_pending: Optional[Tuple[int, re.Pattern]] = None

    # -- low-level buffer & health monitoring --------------------------------

    def _transcript(self) -> str:
        return getattr(self.dut, "_buffer", "")

    def _synchronize_after_strict_timeout(self) -> None:
        pending = self._strict_pending
        if pending is None:
            return
        start_offset, end_re = pending
        deadline = time.monotonic() + max(0.0, self.probe_timeout)
        while True:
            segment = self._transcript()[start_offset:]
            if end_re.search(segment) or _IN_ERR_RE.search(segment):
                self._strict_pending = None
                return
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError(
                    "Previous strict command timed out and its response did not "
                    "finish; the firmware console is out of sync"
                )
            self._pull(
                min(0.2, remaining),
                request_timeout=max(0.001, remaining),
            )

    def _pull(
        self, timeout: float, request_timeout: Optional[float] = None
    ) -> str:
        if request_timeout is None:
            chunk = self.dut.read(timeout)
        else:
            chunk = self.dut.read(timeout, request_timeout=request_timeout)
        self.check_health()
        return chunk

    def check_health(self) -> None:
        """Scan newly arrived console output for crashes or failed assertions."""
        buf = self._transcript()
        if len(buf) < self._health_cursor:
            # `dut.drain()` reset the underlying buffer.
            self._health_cursor = 0
        # Keep a small overlap window so a token split across two chunks matches.
        scan_start = max(0, self._health_cursor - 64)
        window = buf[scan_start:]
        self._health_cursor = len(buf)
        if not window:
            return
        for pattern in _FATAL_PATTERNS:
            match = pattern.search(window)
            if match:
                context_start = max(0, scan_start + match.start() - 200)
                context_end = min(len(buf), scan_start + match.end() + 300)
                snippet = buf[context_start:context_end].strip()
                raise LvglCrashError(
                    f"Device fault/assertion detected ({match.group(0)!r}):\n{snippet}"
                )

    def poll_health(self, timeout: float = 0.0) -> None:
        """Read pending console output and raise on crash/assertion banners."""
        self._pull(max(0.0, float(timeout)))

    def _wait_slice(
        self,
        start_offset: int,
        end_regex: re.Pattern,
        timeout: float,
        deadline: Optional[float] = None,
    ) -> Optional[Tuple[str, re.Match]]:
        end = time.monotonic() + max(0.0, timeout)
        if deadline is not None:
            end = min(end, deadline)
        while True:
            self.check_health()
            buf = self._transcript()
            segment = buf[start_offset:]
            err_match = _IN_ERR_RE.search(segment)
            if err_match:
                raise AssertionError(
                    f"Firmware autotest agent reported error: {err_match.group(0)}"
                )
            match = end_regex.search(segment)
            if match:
                abs_end = start_offset + match.end()
                self._last_match_end_offset = abs_end
                if hasattr(self.dut, "_cursor"):
                    self.dut._cursor = max(self.dut._cursor, abs_end)
                return segment[: match.end()], match

            remaining = end - time.monotonic()
            if remaining <= 0:
                return None
            request_timeout = (
                max(0.001, deadline - time.monotonic())
                if deadline is not None
                else None
            )
            self._pull(min(0.2, remaining), request_timeout=request_timeout)

    def _recover_wedged_board(self, cmd: str, tail: str) -> None:
        reset_note = ""
        reset_fn = getattr(self.dut, "reset", None)
        if callable(reset_fn) and getattr(self.dut, "client", None) is not None:
            try:
                reset_fn()
                self._health_cursor = 0
                reset_note = " (board reset triggered via Lab Agent)"
            except Exception as exc:  # noqa: BLE001
                reset_note = f" (board reset attempt failed: {exc})"
        raise AssertionError(
            f"Device console did not respond to `{cmd}` or bare `\\r` probe{reset_note}.\n"
            f"--- console tail ---\n{tail or '<silent>'}\n--------------------"
            f"{_cmd_not_found_hint(tail)}"
        )

    def _execute_command(
        self,
        cmd: str,
        end_pattern: Union[str, re.Pattern],
        *,
        timeout: Optional[float] = None,
        idempotent: bool = True,
        strict_timeout: bool = False,
    ) -> Tuple[str, re.Match]:
        """Send ``cmd`` with two-phase bare ``\\r`` timeout recovery.

        If ``cmd`` times out because its trailing CR was lost on the 1 Mbaud
        UART, sending a bare ``\\r`` flushes the FinSH line buffer and completes
        the original command **without** re-sending it (preventing duplicate
        taps).  For non-idempotent input commands (``idempotent=False``), a
        retry is sent **only** when FinSH explicitly reports ``command not
        found`` (proving the corrupted command did not execute); for idempotent
        read-only queries, a bare prompt also permits a single retry.
        """
        if len(cmd) > MAX_MSH_COMMAND_LEN:
            raise ValueError(
                f"MSH command `{cmd}` ({len(cmd)} chars) exceeds safe FINSH_CMD_SIZE limit ({MAX_MSH_COMMAND_LEN})"
            )

        budget = float(timeout if timeout is not None else self.command_timeout)
        end_re = re.compile(end_pattern) if isinstance(end_pattern, str) else end_pattern

        if self._strict_pending is not None:
            self._synchronize_after_strict_timeout()
        self.check_health()
        start_offset = len(self._transcript())
        deadline = time.monotonic() + budget if strict_timeout else None
        try:
            if deadline is not None:
                send_timeout = max(0.001, deadline - time.monotonic())
                self.dut.send_line(cmd, request_timeout=send_timeout)
            else:
                self.dut.send_line(cmd)

            found = self._wait_slice(
                start_offset, end_re, budget, deadline=deadline
            )
        except BaseException as exc:
            if strict_timeout and is_timeout_error(exc):
                self._strict_pending = (start_offset, end_re)
            raise
        if found is not None:
            return found
        if strict_timeout:
            self._strict_pending = (start_offset, end_re)
            raise TimeoutError(
                f"Timed out waiting for /{end_re.pattern}/ after `{cmd}` "
                f"within {budget:.1f}s"
            )

        # Phase 1: bare `\r` probe -- do NOT re-send `cmd` yet!
        probe_offset = len(self._transcript())
        self.dut.write("\r")
        found = self._wait_slice(start_offset, end_re, self.probe_timeout)
        if found is not None:
            return found

        probe_reply = self._transcript()[probe_offset:]
        if not probe_reply.strip():
            self._recover_wedged_board(cmd, self._transcript()[start_offset:])

        can_retry = bool(_CMD_NOT_FOUND_RE.search(probe_reply)) or (
            idempotent and bool(_PROMPT_RE.search(probe_reply))
        )
        if can_retry:
            retry_offset = len(self._transcript())
            self.dut.send_line(cmd)
            found = self._wait_slice(retry_offset, end_re, budget)
            if found is not None:
                return found

        device_said = self._transcript()[start_offset:]
        raise AssertionError(
            f"Timed out waiting for /{end_re.pattern}/ after `{cmd}`.\n"
            f"--- device said ---\n{device_said or '<nothing>'}\n"
            f"-------------------{_cmd_not_found_hint(device_said)}"
        )

    # -- readiness -----------------------------------------------------------

    def wait_ready(self, timeout: float = 15.0) -> Dict[str, Any]:
        """Wait until the MSH shell and LVGL refresh loop have rendered >= 1 frame."""
        deadline = time.monotonic() + timeout
        last_stats: Optional[Dict[str, Any]] = None
        while time.monotonic() < deadline:
            self.check_health()
            remaining = max(0.5, min(2.0, deadline - time.monotonic()))
            try:
                stats = self.get_render_stats(timeout=remaining)
                last_stats = stats
                if stats["frames"] >= 1 and stats["w"] > 0 and stats["h"] > 0:
                    return stats
            except LvglCrashError:
                raise
            except AssertionError:
                pass
            time.sleep(0.05)

        raise AssertionError(
            f"LVGL UI did not render its first frame within {timeout:.1f}s "
            f"(last stats={last_stats!r})"
        )

    # -- 1. input simulation -------------------------------------------------

    def _resolve_point(
        self, x_or_widget: Union[int, Widget], y: Optional[int]
    ) -> Tuple[int, int]:
        if isinstance(x_or_widget, Widget):
            if y is not None:
                raise ValueError("Pass either a Widget or (x, y) coordinates, not both")
            return x_or_widget.center
        if y is None:
            raise ValueError("y coordinate is required when x is an integer")
        return (int(x_or_widget), int(y))

    def _send_input(self, cmd: str, *, wait: bool, wait_timeout: float) -> int:
        _segment, match = self._execute_command(cmd, _IN_QUEUED_RE, idempotent=False)
        event_id = int(match.group(1))
        if not wait:
            return event_id

        # `@IN:END id=<N>` may already have arrived in the same UART chunk right
        # after `@IN:QUEUED`, or arrive across future ticks.
        end_re = re.compile(rf"@IN:END\s+id={event_id}\s+status=(\S+)")
        queued_end_offset = self._last_match_end_offset
        done = self._wait_slice(max(0, queued_end_offset), end_re, wait_timeout)
        if done is None:
            raise AssertionError(
                f"Input event id={event_id} (`{cmd}`) did not emit @IN:END within {wait_timeout:.1f}s"
            )
        status = done[1].group(1)
        if status != "ok":
            raise AssertionError(f"Input event id={event_id} (`{cmd}`) ended with status={status!r}")
        return event_id

    def tap(
        self,
        x_or_widget: Union[int, Widget],
        y: Optional[int] = None,
        duration_ms: int = 50,
        *,
        wait: bool = True,
    ) -> int:
        """Inject a single touch tap at ``(x, y)`` or at a :class:`Widget`'s visible center."""
        px, py = self._resolve_point(x_or_widget, y)
        dur = max(1, int(duration_ms))
        budget = max(self.command_timeout, (dur / 1000.0) + 3.0)
        return self._send_input(f"ui_input tap {px} {py} {dur}", wait=wait, wait_timeout=budget)

    def double_tap(
        self,
        x_or_widget: Union[int, Widget],
        y: Optional[int] = None,
        *,
        gap_ms: int = 80,
        duration_ms: int = 40,
    ) -> Tuple[int, int]:
        """Inject two consecutive taps separated by ``gap_ms``."""
        px, py = self._resolve_point(x_or_widget, y)
        first = self.tap(px, py, duration_ms=duration_ms, wait=True)
        if gap_ms > 0:
            time.sleep(gap_ms / 1000.0)
        second = self.tap(px, py, duration_ms=duration_ms, wait=True)
        return (first, second)

    def long_press(
        self,
        x_or_widget: Union[int, Widget],
        y: Optional[int] = None,
        duration_ms: int = 600,
        *,
        wait: bool = True,
    ) -> int:
        """Inject a touch long-press held for ``duration_ms``."""
        return self.tap(x_or_widget, y, duration_ms=duration_ms, wait=wait)

    def swipe(
        self,
        x1: int,
        y1: int,
        x2: int,
        y2: int,
        duration_ms: int = 300,
        steps: int = 15,
        hold_ms: int = 0,
        *,
        wait: bool = True,
    ) -> int:
        """Inject a linearly interpolated touch swipe/drag from ``(x1, y1)`` to ``(x2, y2)``."""
        dur = max(1, int(duration_ms))
        st = max(0, int(steps))
        hold = max(0, int(hold_ms))
        budget = max(self.command_timeout, ((dur + hold) / 1000.0) + 3.0)
        cmd = f"ui_input swipe {int(x1)} {int(y1)} {int(x2)} {int(y2)} {dur} {st} {hold}"
        return self._send_input(cmd, wait=wait, wait_timeout=budget)

    def press_key(
        self,
        key: Union[str, int],
        duration_ms: int = 50,
        *,
        wait: bool = True,
    ) -> int:
        """Inject an LVGL keypad key press/release (symbolic name like ``'ENTER'`` or int code)."""
        dur = max(1, int(duration_ms))
        token = str(key).strip()
        if not token or any(ch.isspace() for ch in token):
            raise ValueError(f"Invalid key token {key!r}: must be a single non-empty token")
        budget = max(self.command_timeout, (dur / 1000.0) + 3.0)
        return self._send_input(f"ui_input key {token} {dur}", wait=wait, wait_timeout=budget)

    def rotate_encoder(self, steps: int, *, wait: bool = True) -> int:
        """Inject signed rotary encoder step delta (positive = clockwise / next)."""
        return self._send_input(
            f"ui_input enc {int(steps)}",
            wait=wait,
            wait_timeout=self.command_timeout,
        )

    # -- 2. widget tree & runtime state --------------------------------------

    def get_ui_tree(self, *, timeout: Optional[float] = None) -> List[Widget]:
        """Dump and parse all visible widgets from ``scr_act`` and ``layer_top``."""
        segment, _end_match = self._execute_command(
            "ui_tree",
            _TREE_END_RE,
            timeout=timeout or max(self.command_timeout, 8.0),
        )
        begin_matches = list(_TREE_BEGIN_RE.finditer(segment))
        if not begin_matches:
            raise AssertionError(f"ui_tree output missing @TREE:BEGIN:\n{segment}")
        begin = begin_matches[-1]
        self.last_screen_size = (int(begin.group(1)), int(begin.group(2)))
        self.last_rotation = int(begin.group(3))

        body = segment[begin.end() :]
        widgets: List[Widget] = []
        for raw_line in body.splitlines():
            line = raw_line.strip()
            if "@NODE:" in line:
                node = parse_node_line(line)
                if node is not None:
                    widgets.append(node)
        return widgets

    def find_widgets(
        self,
        *,
        type: Optional[Union[str, Sequence[str]]] = None,  # noqa: A002
        text: Optional[str] = None,
        text_contains: Optional[str] = None,
        text_startswith: Optional[str] = None,
        text_regex: Optional[str] = None,
        checked: Optional[bool] = None,
        focused: Optional[bool] = None,
        within: Optional[Widget] = None,
        near: Optional[Tuple[int, int]] = None,
        sort_by: Optional[str] = None,
        tree: Optional[Sequence[Widget]] = None,
    ) -> List[Widget]:
        """Filter visible widgets by type, text, state, parent/container, or proximity."""
        nodes = list(tree) if tree is not None else self.get_ui_tree()
        allowed_types: Optional[set] = None
        if type is not None:
            allowed_types = {type} if isinstance(type, str) else set(type)
        compiled_re = re.compile(text_regex) if text_regex is not None else None

        descendant_ids: Optional[set] = None
        if within is not None:
            descendant_ids = {within.id}
            changed = True
            while changed:
                changed = False
                for n in nodes:
                    if n.parent_id in descendant_ids and n.id not in descendant_ids:
                        descendant_ids.add(n.id)
                        changed = True
            descendant_ids.discard(within.id)

        matched: List[Widget] = []
        for node in nodes:
            if allowed_types is not None and node.type not in allowed_types:
                continue
            if text is not None and not node.matches_text(text):
                continue
            if text_contains is not None and text_contains not in node.display_text:
                continue
            if text_startswith is not None and not node.display_text.startswith(text_startswith):
                continue
            if compiled_re is not None and not compiled_re.search(node.display_text):
                continue
            if checked is not None and node.checked is not checked:
                continue
            if focused is not None and node.focused is not focused:
                continue
            if within is not None:
                in_subtree = descendant_ids is not None and node.id in descendant_ids
                cx, cy = node.center
                in_bounds = (
                    within.clip[0] <= cx <= within.clip[2]
                    and within.clip[1] <= cy <= within.clip[3]
                    and node.id != within.id
                )
                if not (in_subtree or in_bounds):
                    continue
            matched.append(node)

        if near is not None:
            nx, ny = (int(near[0]), int(near[1]))
            matched.sort(key=lambda w: math.hypot(w.center[0] - nx, w.center[1] - ny))
        elif sort_by == "y":
            matched.sort(key=lambda w: (w.clip[1], w.clip[0], w.id))
        elif sort_by == "x":
            matched.sort(key=lambda w: (w.clip[0], w.clip[1], w.id))
        elif sort_by == "id":
            matched.sort(key=lambda w: w.id)

        return matched

    def find_widget(
        self,
        *,
        index: int = 0,
        **criteria: Any,
    ) -> Widget:
        """Return one matching :class:`Widget` (default first, ``index=0``) or fail."""
        matches = self.find_widgets(**criteria)
        if not matches:
            raise AssertionError(f"No visible widget matched criteria {criteria!r}")
        try:
            return matches[index]
        except IndexError as exc:
            raise AssertionError(
                f"Widget index {index} out of range ({len(matches)} match(es) for {criteria!r})"
            ) from exc

    def get_render_stats(
        self,
        sample_ms: int = 0,
        *,
        timeout: Optional[float] = None,
    ) -> Dict[str, Any]:
        """Query cumulative ``frames``, ``tick_ms``, ``anims``, and optional measured ``fps``."""
        _seg1, m1 = self._execute_command("ui_stats", _STATS_RE, timeout=timeout)
        first = {
            "frames": int(m1.group(1)),
            "tick_ms": int(m1.group(2)),
            "last_ms": int(m1.group(3) or 0),
            "anims": int(m1.group(4)),
            "w": int(m1.group(5) or 0),
            "h": int(m1.group(6) or 0),
            "rot": int(m1.group(7) or 0),
            "fps": 0.0,
        }
        if sample_ms <= 0:
            return first

        time.sleep(sample_ms / 1000.0)
        _seg2, m2 = self._execute_command("ui_stats", _STATS_RE, timeout=timeout)
        frames2 = int(m2.group(1))
        tick2 = int(m2.group(2))
        dt = max(1, tick2 - first["tick_ms"])
        df = max(0, frames2 - first["frames"])
        return {
            "frames": frames2,
            "delta_frames": df,
            "tick_ms": tick2,
            "last_ms": int(m2.group(3) or 0),
            "anims": int(m2.group(4)),
            "w": int(m2.group(5) or first["w"]),
            "h": int(m2.group(6) or first["h"]),
            "rot": int(m2.group(7) or first["rot"]),
            "fps": round((df * 1000.0) / dt, 2),
        }

    def run_cmd(
        self,
        cmd: str,
        expect: str = r"msh\s*/?>",
        timeout: float = 5.0,
    ) -> str:
        """Execute an arbitrary MSH shell command (e.g. ``share_prefs``, ``ezip``) and return output."""
        segment, _match = self._execute_command(cmd, expect, timeout=timeout)
        return segment

    def get_active_app(self, *, timeout: float = 5.0) -> Optional[str]:
        """Query ``list_app`` and return the active ``gui_app_fwk`` application ID, if any."""
        output = self.run_cmd("list_app", timeout=timeout)
        # Match common gui_app_fwk list_app table rows marking RUNNING / ACTIVE / foreground app.
        active: Optional[str] = None
        for raw_line in output.splitlines():
            line = raw_line.strip()
            if not line or line.startswith(("list_app", "-", "id", "app_id", "msh")):
                continue
            if re.search(r"\b(?:active|running|foreground|ACT|RUN)\b", line, re.IGNORECASE):
                tokens = line.split()
                for tok in tokens:
                    if not tok.startswith("[") and not tok.isdigit():
                        active = tok.strip("[]():,")
                        break
                if active:
                    return active
        return active

    # -- 3. screen & ROI snapshot --------------------------------------------

    def snapshot(
        self,
        roi: Optional[Union[ROI, Widget]] = None,
        *,
        save_as: Optional[str] = None,
        timeout: float = 20.0,
        strict_timeout: bool = False,
    ):
        """Capture full screen or ``roi`` and return a ``PIL.Image.Image`` (or :class:`RgbImage`)."""
        if roi is None:
            cmd = "ui_snap"
        else:
            if isinstance(roi, Widget):
                rx, ry, rw, rh = roi.roi
            else:
                rx, ry, rw, rh = (int(roi[0]), int(roi[1]), int(roi[2]), int(roi[3]))
            cmd = f"ui_snap {rx} {ry} {rw} {rh}"

        segment, end_match = self._execute_command(
            cmd,
            _SNAP_END_RE,
            timeout=timeout,
            strict_timeout=strict_timeout,
        )
        exp_enc_bytes = int(end_match.group(1))
        exp_crc32 = int(end_match.group(2), 16)

        begin_matches = list(_SNAP_BEGIN_RE.finditer(segment))
        if not begin_matches:
            raise AssertionError(f"ui_snap output missing @SNAP:BEGIN:\n{segment[:400]}")
        begin = begin_matches[-1]
        width = int(begin.group(1))
        height = int(begin.group(2))
        fmt = begin.group(5).lower()
        raw_bytes_expected = int(begin.group(6))
        enc = begin.group(7).lower()

        if fmt != "rgb565":
            raise AssertionError(f"Unsupported snapshot pixel format {fmt!r}")
        if width <= 0 or height <= 0 or width > MAX_SNAPSHOT_DIM or height > MAX_SNAPSHOT_DIM:
            raise AssertionError(
                f"Invalid snapshot dimensions {width}x{height} (limit {MAX_SNAPSHOT_DIM}x{MAX_SNAPSHOT_DIM})"
            )
        expected_raw_bytes = width * height * 2
        if raw_bytes_expected != expected_raw_bytes:
            raise AssertionError(
                f"Snapshot header raw byte count {raw_bytes_expected} != {width}x{height}x2 ({expected_raw_bytes})"
            )
        max_enc_bytes = expected_raw_bytes * 2 + 256
        if exp_enc_bytes <= 0 or exp_enc_bytes > max_enc_bytes:
            raise AssertionError(
                f"Invalid snapshot encoded byte count {exp_enc_bytes} (expected 1..{max_enc_bytes})"
            )

        # Collect only `@S:` payload lines, filtering out any interleaved RTOS logs.
        b64_chunks: List[str] = []
        payload_region = segment[begin.end() : end_match.start()]
        for raw_line in payload_region.splitlines():
            idx = raw_line.find("@S:")
            if idx >= 0:
                chunk = raw_line[idx + 3 :].strip()
                # Strip anything accidentally appended after non-base64 whitespace
                chunk = chunk.split()[0] if chunk else ""
                if chunk:
                    b64_chunks.append(chunk)

        try:
            encoded = base64.b64decode("".join(b64_chunks), validate=True)
        except Exception as exc:
            raise AssertionError(f"Corrupted snapshot Base64 stream: {exc}") from exc

        if len(encoded) != exp_enc_bytes:
            raise AssertionError(
                f"Snapshot byte count mismatch: got {len(encoded)} encoded bytes, "
                f"header declared {exp_enc_bytes} (UART dropped bytes?)"
            )

        try:
            if enc == "packbits16":
                raw_rgb565 = decode_packbits16(encoded, raw_bytes_expected)
            elif enc == "packbits":
                raw_rgb565 = decode_packbits(encoded, raw_bytes_expected)
            elif enc == "raw":
                if len(encoded) != raw_bytes_expected:
                    raise ValueError(
                        f"Raw snapshot size {len(encoded)} != expected {raw_bytes_expected}"
                    )
                raw_rgb565 = encoded
            else:
                raise AssertionError(f"Unsupported snapshot encoding {enc!r}")
        except ValueError as exc:
            raise AssertionError(f"Snapshot decompression failed: {exc}") from exc

        actual_crc32 = zlib.crc32(raw_rgb565) & 0xFFFFFFFF
        if actual_crc32 != exp_crc32:
            raise AssertionError(
                f"Snapshot CRC32 mismatch: computed 0x{actual_crc32:08x}, "
                f"firmware reported 0x{exp_crc32:08x}"
            )

        rgb888 = rgb565_le_to_rgb888(raw_rgb565, width, height)
        img = image_from_rgb_bytes(width, height, rgb888, prefer_pil=self.prefer_pil)

        if save_as:
            out_path = save_as
            if not os.path.isabs(out_path):
                base_dir = getattr(self.dut, "build_dir", None) or os.getcwd()
                out_path = os.path.join(base_dir, out_path)
            parent_dir = os.path.dirname(out_path)
            if parent_dir:
                os.makedirs(parent_dir, exist_ok=True)
            img.save(out_path)

        return img

    # -- 4. memory & health queries ------------------------------------------

    def get_memory_info(self, *, timeout: float = 5.0) -> Dict[str, int]:
        """Run RT-Thread ``free`` and parse total / used / max_used / available bytes."""
        output = self.run_cmd("free", timeout=timeout)
        info: Dict[str, int] = {}

        # RT-Thread `list_mem` format:
        # total memory: 262144
        # used memory : 45120
        # maximum allocated memory: 58240
        m_total = re.search(r"total\s+memory\s*:\s*(\d+)", output, re.IGNORECASE)
        m_used = re.search(r"used\s+memory\s*:\s*(\d+)", output, re.IGNORECASE)
        m_max = re.search(r"maximum\s+allocated\s+memory\s*:\s*(\d+)", output, re.IGNORECASE)
        if m_total and m_used:
            total = int(m_total.group(1))
            used = int(m_used.group(1))
            info["total"] = total
            info["used"] = used
            info["available"] = max(0, total - used)
            if m_max:
                info["max_used"] = int(m_max.group(1))
            return info

        # RT-Thread `list_memheap` tabular format:
        # pool_name   total_size   max_used_size   available_size
        # heap        262144       58240           217024
        pool_total = 0
        pool_avail = 0
        pool_max = 0
        matched_pools = 0
        for raw_line in output.splitlines():
            cols = raw_line.strip().split()
            if len(cols) >= 4 and cols[-3].isdigit() and cols[-2].isdigit() and cols[-1].isdigit():
                t_val, m_val, a_val = int(cols[-3]), int(cols[-2]), int(cols[-1])
                pool_total += t_val
                pool_max += m_val
                pool_avail += a_val
                matched_pools += 1

        if matched_pools > 0:
            return {
                "total": pool_total,
                "used": max(0, pool_total - pool_avail),
                "max_used": pool_max,
                "available": pool_avail,
                "pools": matched_pools,
            }

        raise AssertionError(f"Could not parse memory statistics from `free`:\n{output}")


__all__ = [
    "LvglCrashError",
    "LvglSession",
    "MAX_MSH_COMMAND_LEN",
    "Widget",
    "decode_packbits",
    "decode_packbits16",
    "fnv1a_utf8",
    "parse_node_line",
]
