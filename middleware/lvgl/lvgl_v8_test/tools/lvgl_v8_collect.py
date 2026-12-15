#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""
LVGL v8 static page performance collection script

Usage:
    # single-round collection + snapshot + HTML report
    python lvgl_v8_collect.py --rounds 1 --pages 0-13 --out report.html

    # stress test (leak detection): no snapshots, reset only once, rounds configurable
    python lvgl_v8_collect.py --stress --rounds 50 --out stress.html

Dependency: pyserial

Board firmware protocol (serial output, machine-readable lines start with @@LVB):
    @@LVB READY <pages> <w>x<h>
    @@LVB PAGE  <id> <name> font=<freetype|montserrat>
    @@LVB CONTEXT <page> <stat_seq>    (after PAGE for stat, before SNAP for standalone snap)
    @@LVB FPS   <fps> ms=<window>       (average frame rate within a 6-second window)
    @@LVB CPU   <pct>
    @@LVB MEM   <total> <used> <max_used>            system heap
    @@LVB MEMHEAP pool=<n> used=<n> max=<n> name=<name>   one line per memheap
    @@LVB SNAP  <w>x<h> crc=0xXXXX
    (followed by w*h*2 bytes of RGB565 little-endian pixels)
    @@LVB END
The snapshot binary has no trailing newline, so the script reads the declared payload
length before parsing the following "@@LVB END" protocol line. Marker-like bytes inside
the RGB565 payload are therefore ignored.
Stress mode uses the firmware "lvbench stat" command (same as measure but skips SNAP),
about 7s per round (mostly the firmware's 6s FPS sampling window).
"""
import argparse
import html
import json
import os
import re
import struct
import sys
import time
import zlib
from pathlib import Path
from urllib.parse import quote

import env_info
import hw_config

try:
    import serial
except ImportError:
    print("pyserial is required: pip install pyserial", file=sys.stderr)
    sys.exit(1)

# LCD driver-side frame rate statistics line (enabled by lcd_ctrl fps 1, driver prints one line every 2 seconds):
#   [2055089413] I/drv.lcd: fps=33,flush_time[14~24],err_cnt=0
LCD_FPS_RE = re.compile(r"fps=(\d+),flush_time\[(\d+)~(\d+)\],err_cnt=(\d+)")

# The ulog color reset code (\x1b[0m) has no newline and sticks to the start of the next output line,
# so "@@LVB FPS ..." no longer starts with "@@LVB " and gets dropped.
ANSI_RE = re.compile(rb"\x1b\[[0-9;]*[A-Za-z]")


# ---------------------------------------------------------------------------
# Relay control (port/baud/channel see hw_config.ini)
# ---------------------------------------------------------------------------
class RelayReset:
    START = 0xA0

    def __init__(self, port, baud=9600, channel=1):
        self.port = port
        self.baud = baud
        self.channel = channel

    def _send(self, ch, op):
        r = serial.Serial(self.port, self.baud, timeout=1)
        try:
            r.write(bytes([self.START, ch, op, (self.START + ch + op) & 0xFF]))
            r.flush()
        finally:
            r.close()

    def pulse_reset(self):
        self._send(self.channel, 0x01)   # on
        time.sleep(0.2)
        self._send(self.channel, 0x00)   # off


# ---------------------------------------------------------------------------
# Board-side collection client
# ---------------------------------------------------------------------------
class BenchClient:
    def __init__(self, port, baud=1000000):
        self.port = port
        self.baud = baud
        self.ser = None
        self.w = self.h = 0
        self.n_pages = 0
        self.pages = []       # [(id, name), ...]
        self.quiet = False    # when True _collect does not print line by line (stress mode)
        self.stat_context = None  # (page_id, sequence) of the last verified stat on this connection
        self.lcd_stats_on = False  # whether lcd_ctrl fps 1 is enabled
        self._lcd_samples = []     # LCD driver-side statistics samples collected this round

    # ----- lifecycle -----
    def open(self):
        self.ser = serial.Serial(self.port, self.baud, timeout=0.2)
        self.ser.reset_input_buffer()

    def close(self):
        self.stat_context = None
        if self.ser:
            try:
                self.ser.close()
            finally:
                self.ser = None

    # ----- basic send/receive -----
    def _cmd(self, text):
        self.ser.write((text + "\n").encode())

    def _lcd_stats_enable(self, on):
        """Enable/disable driver-side frame rate statistics (lcd_ctrl fps 1/0, driver prints one LOG_I line every 2 s)."""
        if on == self.lcd_stats_on:
            return
        self._cmd(f"lcd_ctrl fps {1 if on else 0}")
        self.lcd_stats_on = on

    def _note_lcd_fps(self, line):
        """Extract driver-side statistics from a non-@@LVB text line, e.g. 'fps=55,flush_time[15~31],err_cnt=0'."""
        m = LCD_FPS_RE.search(line)
        if m:
            self._lcd_samples.append({
                "fps": int(m.group(1)),
                "flush_min": int(m.group(2)),
                "flush_max": int(m.group(3)),
                "err": int(m.group(4)),
            })

    def _read_raw(self, timeout_s=1.5, max_size=16384):
        """Read a chunk of raw serial output (including non-@@LVB lines)."""
        end = time.time() + timeout_s
        buf = b""
        while time.time() < end and len(buf) < max_size:
            n = self.ser.in_waiting
            if n:
                buf += self.ser.read(min(n, max_size - len(buf)))
            else:
                time.sleep(0.02)
        return buf.decode("utf-8", "replace")

    def _collect(self, timeout_s=40, stop=None, drain=False):
        """Read one complete response: returns (@@ line text list, snapshot binary or None, snapshot meta or None).

        Text is parsed line by line; after a SNAP line exactly the declared number of binary bytes is read.
        The following @@LVB END line completes the snapshot, so marker-like pixel bytes are never parsed as text.
        stop(text) truthy ends early (e.g. wait only for the READY line).
        """
        lines = []
        binary = None
        binary_data = bytearray()
        meta = None
        buf = bytearray()
        start = time.time()
        in_binary = False

        while time.time() - start < timeout_s:
            # Always consume buffered data before checking for more serial input.
            if in_binary:
                remaining = meta["size"] - len(binary_data)
                if buf:
                    take = min(remaining, len(buf))
                    binary_data += buf[:take]
                    del buf[:take]
                if len(binary_data) == meta["size"]:
                    in_binary = False
                    # END may already be buffered after the final payload byte.
                    continue
            else:
                while True:
                    idx = buf.find(b"\n")
                    if idx < 0:
                        break
                    line = ANSI_RE.sub(b"", bytes(buf[:idx])).rstrip(b"\r")
                    del buf[:idx + 1]
                    if not line.startswith(b"@@LVB "):
                        self._note_lcd_fps(line.decode("utf-8", "replace"))
                        continue
                    text = line[6:].decode("utf-8", "replace")
                    lines.append(text)
                    if drain:
                        if stop(text):
                            return lines, None, None
                        continue
                    if not self.quiet:
                        print(f"  <<< {text}")

                    if text.startswith("SNAP "):
                        meta = self._parse_snap(text)
                        if meta is not None:
                            binary_data = bytearray()
                            in_binary = True
                            break
                        continue
                    if text.startswith("END"):
                        if meta is not None and len(binary_data) == meta["size"]:
                            binary = bytes(binary_data)
                        return lines, binary, meta
                    if stop and stop(text):
                        return lines, None, meta

                if in_binary:
                    continue

            n = self.ser.in_waiting
            if n:
                data = self.ser.read(n)
                if data:
                    buf += data
                    continue
            time.sleep(0.005)

        if in_binary:
            print(f"  !!! snapshot incomplete: {len(binary_data)}/{meta['size']} bytes")
        elif meta is not None:
            print("  !!! END line not found after snapshot")
        return lines, None, meta

    def _parse_snap(self, text):
        """Parse 'SNAP 390x450 crc=0x45b3 len=351000' (len optional, defaults to w*h*2)."""
        m = re.match(r"^SNAP (\d+)x(\d+) crc=0x([0-9a-fA-F]+)(?: len=(\d+))?$", text)
        if not m:
            print(f"  !!! parse SNAP fail: {text}")
            return None
        w, h, crc = int(m.group(1)), int(m.group(2)), int(m.group(3), 16)
        size = int(m.group(4)) if m.group(4) else w * h * 2
        if (w, h) != (self.w, self.h) or size != w * h * 2:
            return None
        return {"w": w, "h": h, "crc": crc, "size": size}

    @staticmethod
    def _crc_ok(binary, meta):
        if not binary or not meta:
            return False
        if len(binary) != meta["size"]:
            return False
        total = sum(struct.unpack_from("<%dH" % (len(binary) // 2), binary)) & 0xFFFF
        return total == meta["crc"]

    # ----- startup sync -----
    def wait_ready(self, timeout_s=25):
        """Wait for the READY line and parse resolution and page list."""
        self._cmd("lvbench ready")
        lines, _, _ = self._collect(timeout_s, stop=lambda t: t.startswith("READY "))
        ready = next((l for l in lines if l.startswith("READY ")), None)
        if not ready:
            return False

        pages, width, height = 14, 390, 450
        expected = f"READY {pages} {width}x{height}"
        if ready != expected:
            print(f"expected {expected!r}, received {ready!r}", file=sys.stderr)
            return False
        self.n_pages, self.w, self.h = pages, width, height

        # page name list has no @@LVB prefix, use raw read; retry if insufficient (some lines may be swallowed by the startup buffer)
        for _ in range(3):
            self.pages = []
            self._cmd("lvbench list")
            raw = self._read_raw(timeout_s=2.5)
            for raw_line in raw.splitlines():
                m = re.match(r"\s*(\d+):\s+(.+?)\s*$", raw_line)
                if m:
                    self.pages.append((int(m.group(1)), m.group(2).strip()))
            self.pages = sorted(set(self.pages))
            if len(self.pages) >= self.n_pages:
                break
            print(f"  ... list retry ({len(self.pages)}/{self.n_pages})")

        if not self.pages:
            self.pages = [(i, f"page_{i}") for i in range(self.n_pages)]

        print(f"  board ready: {len(self.pages)}/{self.n_pages} pages, {self.w}x{self.h}")
        return True

    def page_name(self, pid):
        return dict(self.pages).get(pid, f"page_{pid}")

    def resync(self, timeout_s=40):
        """Wait until the board has drained pending work and answers a fresh READY.

        A measure that timed out leaves its reply in flight. Without draining it the next
        page reads the previous page's output, so every later page is shifted by one and
        the snapshots get saved under the wrong page id.
        """
        self.ser.reset_input_buffer()
        self._cmd("lvbench ready")
        expected = f"READY {self.n_pages} {self.w}x{self.h}"
        # A late END and the new READY can arrive in the same serial read.
        lines, _, _ = self._collect(timeout_s, stop=lambda t: t == expected, drain=True)
        return expected in lines

    # ----- snapshot retry (resend only the snapshot, do not rerun metrics) -----
    def snap_only(self, timeout_s=40):
        if self.stat_context is None:
            raise ValueError("snapshot requires a verified stat CONTEXT")
        page_id, seq = self.stat_context
        self.ser.reset_input_buffer()
        self._cmd("lvbench snap")
        lines, binary, meta = self._collect(timeout_s)
        expected = f"CONTEXT {page_id} {seq}"
        if lines and (lines[0] != expected or
                      any(line.startswith(("CONTEXT", "READY", "PAGE")) for line in lines[1:])):
            raise ValueError(f"expected only {expected} before SNAP, possible board reset")
        if not meta or len(lines) != 3 or not lines[1].startswith("SNAP ") or lines[-1] != f"END sent={meta['size']}":
            return None, meta
        return binary, meta

    # ----- protocol line parsing (shared by measure / stat) -----
    def _parse_result(self, page_id, lines):
        failed = {"page_id": page_id, "done": False}
        if (not lines or lines[-1] != "END sent=0" or
                sum(line.startswith("PAGE ") for line in lines) != 1 or
                not lines[0].startswith(f"PAGE {page_id} ")):
            return failed
        result = {"page_id": page_id, "done": True}
        for line in lines:
            if line.startswith("PAGE "):
                parts = line.split()
                result["page_name"] = parts[2]
                result["font"] = parts[3][5:] if len(parts) > 3 and parts[3].startswith("font=") else ""
            elif line.startswith("FPS "):
                result["fps"] = int(line.split()[1])
            elif line.startswith("CPU "):
                result["cpu"] = float(line.split()[1])
            elif line.startswith("MEMHEAP "):
                parts = line.split()
                kv = dict(p.split("=", 1) for p in parts[1:] if "=" in p)
                if not kv.get("name") or not all(kv.get(k, "").isdecimal() for k in ("pool", "used", "max")):
                    continue
                result.setdefault("memheaps", []).append({
                    "name": kv["name"],
                    "pool": int(kv["pool"]),
                    "used": int(kv["used"]),
                    "max": int(kv["max"]),
                })
            elif line.startswith("MEM "):
                parts = line.split()
                result["mem_total"] = int(parts[1])
                result["mem_used"] = int(parts[2])
                result["mem_max"] = int(parts[3])
            elif line.startswith("SNAP PARTIAL"):
                result["snap_partial"] = line
        if not all(key in result for key in ("fps", "cpu", "mem_used")):
            return failed
        return result

    # ----- metrics only -----
    def stat_page(self, page_id, timeout_s=25):
        self.stat_context = None
        self.ser.reset_input_buffer()
        self._lcd_samples = []
        self._lcd_stats_enable(True)
        interrupted = False
        try:
            self._cmd(f"lvbench stat {page_id}")
            lines, _, _ = self._collect(timeout_s)
        finally:
            try:
                self._lcd_stats_enable(False)
            except (serial.SerialException, KeyboardInterrupt) as exc:
                print(f"could not stop LCD statistics: {exc}", file=sys.stderr)
                interrupted = True
        try:
            result = self._parse_result(page_id, lines)
        except (ValueError, IndexError):
            result = {"page_id": page_id, "done": False}
        if result["done"]:
            match = re.fullmatch(rf"CONTEXT {page_id} ([1-9][0-9]{{0,9}})", lines[1])
            if (not match or int(match[1]) > 0xFFFFFFFF or
                    any(line.startswith(("CONTEXT", "READY", "SNAP")) for line in lines[2:])):
                print(f"missing or invalid stat CONTEXT for page {page_id}; update board firmware",
                      file=sys.stderr)
                return {"page_id": page_id, "done": False, "interrupted": True}
            self.stat_context = (page_id, int(match[1]))
        if interrupted:
            result["interrupted"] = True
        result["lcd_fps"] = list(self._lcd_samples)
        return result

    # ----- full single-page collection -----
    def measure_page(self, page_id, snap_retries=2, timeout_s=40):
        # FinSH processes commands synchronously. Queue fps 0 before snap,
        # not while a combined measure command is already sending pixels.
        result = self.stat_page(page_id, timeout_s)
        if result.get("interrupted"):
            return result
        if not result["done"]:
            print(f"  !!! invalid or missing reply for page {page_id}, resyncing")
            result["interrupted"] = not self.resync()
            return result
        try:
            self._collect_snapshot(page_id, result, snap_retries, timeout_s)
        except (serial.SerialException, KeyboardInterrupt, ValueError) as exc:
            print(f"snapshot interrupted: {exc}", file=sys.stderr)
            result["interrupted"] = True
        return result

    def _collect_snapshot(self, page_id, result, snap_retries, timeout_s):
        for attempt in range(max(0, snap_retries) + 1):
            binary, meta = self.snap_only(timeout_s)
            result["snap_retries"] = attempt
            result["snap_meta"] = dict(meta or {}, crc_ok=self._crc_ok(binary, meta),
                                       got=len(binary) if binary else 0)
            if result["snap_meta"]["crc_ok"]:
                result["snap"] = binary
                break
            # READY alone cannot prove continuity. Each retry must echo the original stat context.
            if binary is None and not self.resync():
                print(f"snapshot resync failed for page {page_id}", file=sys.stderr)
                result["interrupted"] = True
                break


# ---------------------------------------------------------------------------
# RGB565 -> PNG (pure Python zlib, no Pillow dependency)
# ---------------------------------------------------------------------------
def rgb565_to_png(w, h, data, out_path):
    """Write RGB565 little-endian raw bytes as an 8bpp RGBA PNG."""
    rows = bytearray()
    row_len = w * 2
    for y in range(h):
        rows.append(0)  # filter type 0
        row = data[y * row_len:(y + 1) * row_len]
        for i in range(0, len(row) - 1, 2):
            px = row[i] | (row[i + 1] << 8)
            r5 = (px >> 11) & 0x1F
            g6 = (px >> 5) & 0x3F
            b5 = px & 0x1F
            rows += bytes((
                (r5 << 3) | (r5 >> 2),
                (g6 << 2) | (g6 >> 4),
                (b5 << 3) | (b5 >> 2),
                0xFF,
            ))

    def chunk(tag, payload):
        return (struct.pack(">I", len(payload)) + tag + payload +
                struct.pack(">I", zlib.crc32(tag + payload) & 0xFFFFFFFF))

    ihdr = struct.pack(">IIBBBBB", w, h, 8, 6, 0, 0, 0)  # 8bpp RGBA
    with open(out_path, "wb") as f:
        f.write(b"\x89PNG\r\n\x1a\n")
        f.write(chunk(b"IHDR", ihdr))
        f.write(chunk(b"IDAT", zlib.compress(bytes(rows), 9)))
        f.write(chunk(b"IEND", b""))


# ---------------------------------------------------------------------------
# Stress leak analysis
# ---------------------------------------------------------------------------

# The first N rounds are warm-up: the font cache pool (app_ft_m), image caches etc. are global pools
# shared across pages, and only expand/fill on demand during the first full pass over all pages. If the
# slope is computed starting from round 1, this one-time ramp-up would be misjudged as LEAK (e.g.
# app_ft_m went from 106 KB to 266 KB and then stayed completely flat).
STRESS_WARMUP_ROUNDS = 2


def _drop_warmup(series):
    """Drop leading warm-up samples, keeping at least 2 points for the slope verdict."""
    warm = min(STRESS_WARMUP_ROUNDS, max(0, len(series) - 2))
    return series[warm:], warm


def _slope_verdict(series):
    """Heap usage series -> (verdict text, whether leaking).

    Slope > 1 KB with significantly more rising steps than falling steps is judged LEAK; within +/-128 B is treated as allocator jitter.
    """
    if len(series) < 2:
        return "insufficient samples", False
    slope = series[-1] - series[0]
    up = sum(1 for i in range(1, len(series)) if series[i] > series[i - 1])
    down = sum(1 for i in range(1, len(series)) if series[i] < series[i - 1])
    if slope > 1024 and up > down * 3:
        return f"LEAK +{slope} B", True
    if slope > 128:
        return f"drift +{slope} B", False
    if slope < -128:
        return f"trend {slope} B", False
    return f"clean ({slope:+d} B)", False


def _trend(samples):
    """A missing round breaks the series, even if both neighbours succeeded."""
    runs = []
    previous = None
    for rnd, value in samples:
        if previous is None or rnd != previous + 1:
            runs.append([])
        runs[-1].append(value)
        previous = rnd
    series, warm = _drop_warmup(max(runs, key=len, default=[]))
    verdict, leak = _slope_verdict(series)
    return {"warmup": warm, "samples": len(series), "verdict": verdict, "leak": leak,
            "first": series[0] if series else None, "last": series[-1] if series else None,
            "slope": series[-1] - series[0] if len(series) >= 2 else None}


def analyze_stress(results, attempts=None):
    """Find each heap's longest continuous run independently."""
    attempts = attempts or {}
    by_page = {pid: [] for pid in attempts}
    for r in results:
        by_page.setdefault(r["page_id"], []).append(r)

    analysis = {}
    for pid, records in sorted(by_page.items()):
        valid = [r for r in records if r.get("done") and r.get("mem_used") is not None]
        entry = _trend((r["round"], r["mem_used"]) for r in valid)
        pools = {}
        for r in valid:
            for h in r.get("memheaps", []):
                pools.setdefault(h["name"], []).append((r["round"], h["used"]))
        heaps = {name: _trend(samples) for name, samples in sorted(pools.items())}
        entry.update(rounds_ok=len(valid), rounds_attempted=attempts.get(pid, len(records)), memheaps=heaps)
        entry["heap_verdict"] = entry["verdict"]
        leaking = [name for name, h in heaps.items() if h["leak"]]
        if entry["leak"]:
            leaking.insert(0, "heap")
        if leaking:
            entry["leak"] = True
            entry["verdict"] = "LEAK: " + ", ".join(leaking)
        entry["insufficient"] = entry["samples"] < 2 or any(h["samples"] < 2 for h in heaps.values())
        if entry["insufficient"] and not entry["leak"]:
            entry["verdict"] = "insufficient samples"
        analysis[pid] = entry
    return analysis


# ---------------------------------------------------------------------------
# HTML report generation
# ---------------------------------------------------------------------------
def _kb(v):
    return f"{v // 1024} KB" if v is not None else "-"


def _size(v):
    """Display KB / MB according to magnitude."""
    if v is None:
        return "-"
    if v >= 1024 * 1024:
        return f"{v / (1024 * 1024):.1f} MB"
    return f"{v // 1024} KB"


def gen_html_report(results, out_path, rounds=1, stress=None, env=None, interrupted=False):
    """results: list of dict, one entry per page per collection. Aggregated by page (average/extremes over multiple rounds).
    stress: result of analyze_stress(); when provided, append a leak verdict column to the table.
    env: env_info.collect() output, rendered as a test-environment block and embedded as JSON."""
    now = time.strftime("%Y-%m-%d %H:%M:%S")

    by_page = {pid: [] for pid in (stress or {})}
    for r in results:
        by_page.setdefault(r.get("page_id"), []).append(r)

    rows_html = []
    stats = []
    for pid in sorted(by_page):
        rs = by_page[pid]
        ok_rs = [r for r in rs if r.get("done") and r.get("fps") is not None]
        attempted_rounds = stress[pid]["rounds_attempted"] if stress and pid in stress else len(rs)
        successful_rounds = len(ok_rs)
        fully_ok = successful_rounds == rounds and attempted_rounds == rounds

        info = (ok_rs or rs)[-1] if rs else {}
        name = html.escape(info.get("page_name") or f"page_{pid}")
        font = html.escape(info.get("font", "") or "-")

        heaps = {}
        for r in ok_rs:
            for h in r.get("memheaps", []):
                agg = heaps.setdefault(h["name"], {"pool": h["pool"], "used": [], "max": 0})
                agg["used"].append(h["used"])
                agg["max"] = max(agg["max"], h["max"])

        if ok_rs:
            fps_vals = [r["fps"] for r in ok_rs]
            cpu_vals = [r.get("cpu", 0.0) for r in ok_rs]
            fps_cell = f"{sum(fps_vals) / len(fps_vals):.1f}"
            if len(fps_vals) > 1:
                fps_cell += f" <span class='dim'>({min(fps_vals)}~{max(fps_vals)})</span>"
            # LCD driver-side frame rate: each measurement includes multiple 2 s windows, take the last sample
            # (the first window often includes idle/transient time before the page switch, the last falls in the steady redraw phase)
            lcd_vals = []
            for r in ok_rs:
                vals = [s["fps"] for s in r.get("lcd_fps", [])]
                if vals:
                    lcd_vals.append(vals[-1])
            if lcd_vals:
                lcd_cell = f"{sorted(lcd_vals)[len(lcd_vals) // 2]}"
                if len(lcd_vals) > 1:
                    lcd_cell += (f" <span class='dim'>({min(lcd_vals)}~"
                                 f"{max(lcd_vals)})</span>")
            else:
                lcd_cell = "-"
            cpu_cell = f"{sum(cpu_vals) / len(cpu_vals):.1f}%"
            mem_used = sum(r.get("mem_used", 0) for r in ok_rs) // len(ok_rs)
            mem_total = ok_rs[-1].get("mem_total", 0)
            mem_max = max((r["mem_max"] for r in ok_rs if "mem_max" in r), default=None)
            mem_cell = (f"{_kb(mem_used)} / {_kb(mem_total)}"
                        if mem_total else _kb(mem_used))
            memheap_lines = []
            memheap_used_sum = 0
            for hname, agg in sorted(heaps.items()):
                u = sum(agg["used"]) // len(agg["used"])
                memheap_used_sum += u
                memheap_lines.append(
                    f"{html.escape(hname)}: {_kb(u)} / {_kb(agg['pool'])}")
            memheap_cell = "<br>".join(memheap_lines) if memheap_lines else "-"
            if fully_ok:
                status = "<span class='ok'>OK</span>"
                stats.append((sum(fps_vals) / len(fps_vals), cpu_cell, mem_used,
                              memheap_used_sum if heaps else None))
            else:
                status = "<span class='warn'>PARTIAL</span>"
            status += f"<br><span class='dim'>{successful_rounds}/{attempted_rounds} rounds</span>"
        else:
            fps_cell = cpu_cell = mem_cell = memheap_cell = lcd_cell = "-"
            mem_max = None
            status = (f"<span class='fail'>FAIL</span><br><span class='dim'>"
                      f"0/{attempted_rounds} rounds</span>")

        leak_cell = "-"
        if stress is not None and pid in stress:
            st = stress[pid]
            mh_txt = "; ".join(f"{n} {m['verdict']} ({m['samples']} samples)" for n, m in st["memheaps"].items())
            rounds_txt = f"heap: {st['heap_verdict']} ({st['samples']} samples after {st['warmup']} warm-up)"
            details = f"{rounds_txt}; {mh_txt}" if mh_txt else rounds_txt
            cls = "fail" if st["leak"] else ("warn" if st["insufficient"] else "ok")
            leak_cell = (f"<span class='{cls}'>{html.escape(st['verdict'])}</span>"
                         f"<br><span class='dim'>{html.escape(details)}</span>")

        last = next((r for r in reversed(ok_rs) if r.get("snap_png") and
                     r["snap_meta"]["crc_ok"] and (out_path.parent / r["snap_png"]).is_file()), None)
        snap_cell = "-"
        if last:
            rel_img = html.escape(quote(last["snap_png"]))
            img_tag = (f'<img src="{rel_img}" data-url-encoded="1" width="195" height="225" '
                       f'loading="lazy" alt="page {pid}" />')
            snap_cell = f'<a href="{rel_img}" target="_blank">{img_tag}</a>'
            snap_cell += "<br><span class='ok'>CRC OK</span>"
            if rounds > 1:
                snap_cell += f" (round {last['round']})"
        if stress is None:
            failures = [str(r["round"]) for r in rs if not r.get("snap_png")]
            if failures:
                snap_cell += f"<br><span class='fail'>Snapshot failed: round {', '.join(failures)}</span>"

        rows_html.append(f"""
        <tr>
          <td>{pid}</td>
          <td>{name}</td>
          <td>{font}</td>
          <td>{status}</td>
          <td>{fps_cell}</td>
          <td>{lcd_cell}</td>
          <td>{cpu_cell}</td>
          <td>{mem_cell}</td>
          <td>{_kb(mem_max)}</td>
          <td>{memheap_cell}</td>
          {"<td>" + leak_cell + "</td>" if stress is not None else ""}
          <td>{snap_cell}</td>
        </tr>""")

    n_ok = len(stats)
    summary = "Averages unavailable: no fully successful pages."
    if n_ok:
        pool_totals = [s[3] for s in stats if s[3] is not None]
        pool_avg = sum(pool_totals) // len(pool_totals) if pool_totals else None
        summary = (f"Averages over {n_ok} fully successful pages: "
                   f"<span><b>Avg FPS</b>{sum(s[0] for s in stats) / n_ok:.1f}</span>"
                   f"<span><b>Avg CPU usage</b>{sum(float(s[1].rstrip('%')) for s in stats) / n_ok:.1f}%</span>"
                   f"<span><b>Avg heap usage</b>{sum(s[2] for s in stats) // n_ok // 1024} KB</span>"
                   f"<span><b>Avg memheap usage</b>{_size(pool_avg)}</span>")
    if interrupted:
        summary += "<p class='fail'>Collection interrupted. Results are incomplete.</p>"
    leak_th = warm_txt = ""
    mode_txt = "measure"
    if stress is not None:
        mode_txt = "stress (no snapshots)"
        leak_th = '<th style="width:170px">Leak verdict</th>'
        leaks = sum(st["leak"] for st in stress.values())
        unknown = sum(st["insufficient"] and not st["leak"] for st in stress.values())
        summary += f"<span>Leaking pages: {leaks}; insufficient samples: {unknown}</span>"
        warm_txt = ("<br>Each heap uses its longest consecutive run, excluding up to two warm-up "
                    "samples. Status shows successful/attempted rounds; sample counts exclude warm-up.")

    content = f"""<!DOCTYPE html>
<html lang="zh-CN"><head><meta charset="utf-8">
<title>LVGL v8 Static Page Performance Report</title>
<style>
  body {{ font-family: "Segoe UI", Arial, sans-serif; margin: 24px; color: #222; }}
  h1 {{ color: #2b3a67; margin-bottom: 4px; }}
  .meta {{ color: #666; font-size: 13px; }}
  table {{ border-collapse: collapse; width: 100%; margin-top: 16px; }}
  th, td {{ border: 1px solid #ddd; padding: 8px; text-align: left; font-size: 14px; vertical-align: middle; }}
  th {{ background: #2b3a67; color: #fff; }}
  tr:nth-child(even) {{ background: #f8f9fb; }}
  .summary {{ background: #eef2ff; padding: 12px 16px; border-radius: 6px; margin-top: 12px; }}
  .summary b {{ color: #2b3a67; margin-right: 4px; }}
  .summary span {{ margin-right: 18px; }}
  .dim {{ color: #888; font-size: 12px; }}
  .ok {{ color: #1a7f37; font-size: 12px; }}
  .warn {{ color: #9a6700; font-weight: bold; font-size: 12px; }}
  .fail {{ color: #c0392b; font-weight: bold; font-size: 12px; }}
  img {{ display: block; border: 1px solid #ccc; }}
  .note {{ margin-top: 20px; font-size: 12px; color: #777; line-height: 1.6; }}
  .env {{ margin-top: 14px; border: 1px solid #dbe1f0; border-radius: 6px; padding: 10px 16px; background: #fbfcff; }}
  .env h2 {{ font-size: 15px; color: #2b3a67; margin: 0 0 8px 0; }}
  .envt {{ border-collapse: collapse; width: auto; margin-top: 0; font-size: 13px; }}
  .envt th, .envt td {{ border: 1px solid #e3e7f2; padding: 4px 10px; text-align: left; vertical-align: top; background: none; }}
  .envt th {{ color: #444; font-weight: 600; background: #f1f4fb; white-space: nowrap; }}
  .envt th.envhead {{ color: #2b3a67; background: #e6ebf8; }}
  .envnote {{ margin-top: 6px; font-size: 12px; color: #888; }}
</style></head><body>

<h1>LVGL v8 Static Page Performance Report</h1>
<p class="meta">Generated: {now} &nbsp;|&nbsp; Mode: {mode_txt} &nbsp;|&nbsp; Rounds: {rounds} &nbsp;|&nbsp; Pages: {len(by_page)} &nbsp;|&nbsp; OK: {n_ok}</p>
{env_info.render_html(env)}

<div class="summary">
  {summary}
</div>

<table>
  <tr>
    <th style="width:40px">id</th>
    <th>Page</th>
    <th>Font</th>
    <th style="width:60px">Status</th>
    <th style="width:110px">FPS</th>
    <th style="width:90px" title="driver-side lcd_ctrl fps statistics (2 s window)">LCD FPS</th>
    <th style="width:80px">CPU</th>
    <th style="width:150px">heap used / total</th>
    <th style="width:90px">heap peak</th>
    <th style="width:170px">memheap used / pool</th>
    {leak_th}
    <th style="width:210px">Snapshot</th>
  </tr>
  {''.join(rows_html)}
</table>

<p class="note">
Measurement basis: FPS is the average frame rate within a continuous 6-second window (each frame fully redraws the screen via <code>lv_refr_now()</code>);
after each <code>lv_task_handler()</code> the firmware invalidates the whole screen, guaranteeing a full-redraw basis and not relying on <code>gpu_cfg force_full</code>;
LCD FPS comes from the LCD driver's own statistics (the script sends <code>lcd_ctrl fps 1</code> before measuring; the driver prints one line every 2 s,
and the report takes the last window of each measurement to avoid page-switch transients); it is the number of frames actually pushed by the driver, with a small difference from the full-redraw FPS above;
CPU is the cpu_usage_profiler sample; heap comes from <code>rt_memory_info()</code> (system heap),
memheap comes from registered memheap objects (e.g. PSRAM pool), and the peak is the maximum since boot.
Snapshots are generated on the board by <code>lv_snapshot_take()</code> as RGB565 pixels, transferred over serial and converted to PNG by this script;
the board CRC is a pixel-sum checksum that the script recomputes and compares; MISMATCH means dropped serial bytes (the script automatically resends the snapshot).{warm_txt}
</p>
</body></html>"""

    with open(out_path, "w", encoding="utf-8") as f:
        f.write(content)


# ---------------------------------------------------------------------------
# main
# ---------------------------------------------------------------------------
def _parse_pages(spec):
    pages = []
    for tok in spec.split(","):
        tok = tok.strip()
        if not tok:
            continue
        if "-" in tok:
            a, b = map(int, tok.split("-"))
            pages.extend(range(a, b + 1))
        else:
            pages.append(int(tok))
    return list(dict.fromkeys(pages))


def _valid_pages(pages, count):
    for pid in pages:
        if pid >= count:
            print(f"[skip] page {pid} >= page count {count}", file=sys.stderr)
    return [pid for pid in pages if pid < count]


def _collect_pages(args, client, relay, pages, out_path, snap_dir, all_results, stress_attempts):
    """Append completed records as they arrive so a disconnect preserves prior rounds."""
    interrupted = False

    if args.stress:
        # stress keeps the serial port open and never resets during the whole run, otherwise the heap accumulation series is cleared and leaks become invisible
        try:
            client.open()
            if not args.no_reset:
                print("[reset] pulse relay...")
                relay.pulse_reset()
                time.sleep(0.5)
            if not client.wait_ready():
                print("board not ready", file=sys.stderr)
                return True

            pages = _valid_pages(pages, client.n_pages)
            total = len(pages) * args.rounds
            n_done = 0
            expected_seq = None
            t0 = time.time()
            for rnd in range(args.rounds):
                for pid in pages:
                    r = client.stat_page(pid)
                    stress_attempts[pid] = rnd + 1
                    if not r["done"] or client.stat_context is None:
                        print(f"invalid or missing stress reply for page {pid}, stopping", file=sys.stderr)
                        interrupted = True
                        break
                    _, seq = client.stat_context
                    if expected_seq is not None and seq != expected_seq:
                        print(f"stress CONTEXT discontinuity on page {pid}: expected {expected_seq}, got {seq}",
                              file=sys.stderr)
                        interrupted = True
                        break
                    expected_seq = seq + 1
                    r["round"] = rnd + 1
                    all_results.append(r)
                    if r.get("interrupted"):
                        interrupted = True
                        break
                    n_done += 1
                    eta = (time.time() - t0) / n_done * (total - n_done)
                    print(f"\r[stress {n_done}/{total}] round {rnd + 1}/{args.rounds} "
                          f"page {pid} ok  ETA {eta / 60:.1f}m   ",
                          end="", flush=True)
                if interrupted:
                    break
            print()
        finally:
            client.close()
    else:
        for rnd in range(args.rounds):
            print(f"\n=== Round {rnd + 1}/{args.rounds} ===")

            # open the serial port before resetting, so the READY line printed at boot is not lost
            try:
                client.open()
                if not args.no_reset:
                    print("[reset] pulse relay...")
                    relay.pulse_reset()
                    time.sleep(0.5)

                if not client.wait_ready():
                    print("board not ready, stopping collection", file=sys.stderr)
                    interrupted = True
                    break

                for pid in _valid_pages(pages, client.n_pages):
                    print(f"\n[measure] page {pid}: {client.page_name(pid)}")
                    r = client.measure_page(pid, snap_retries=args.snap_retries)
                    r["round"] = rnd + 1
                    all_results.append(r)
                    if r.get("interrupted"):
                        interrupted = True
                        break
                    pixels = r.pop("snap", None)
                    if pixels and r["snap_meta"]["crc_ok"]:
                        fname = (f"page_{pid}.png" if args.rounds == 1
                                 else f"page_{pid}_r{rnd + 1}.png")
                        png_path = snap_dir / fname
                        rgb565_to_png(client.w, client.h, pixels, png_path)
                        r["snap_png"] = Path(os.path.relpath(png_path, out_path.parent)).as_posix()
                        print(f"  snap saved: {png_path}")
                    else:
                        print(f"  !!! no valid snapshot for page {pid}")
            finally:
                client.close()
            if interrupted:
                break
    return interrupted


def main():
    ap = argparse.ArgumentParser(description="LVGL v8 static page performance collection")
    ap.add_argument("--port", default=hw_config.SERIAL_PORT, help="board log serial port")
    ap.add_argument("--baud", type=int, default=hw_config.SERIAL_BAUD)
    ap.add_argument("--relay", default=hw_config.RELAY_PORT, help="relay serial port")
    ap.add_argument("--relay-channel", type=int, default=hw_config.RELAY_CHANNEL,
                    help="relay channel (the one wired to the board power)")
    ap.add_argument("--no-reset", action="store_true", help="do not reset, collect directly")
    ap.add_argument("--rounds", type=int, default=1)
    ap.add_argument("--stress", action="store_true",
                    help="stress mode: use lvbench stat without snapshots (~7s/round), "
                         "reset only once during the whole run, output heap leak verdict at the end; rounds controlled by --rounds")
    ap.add_argument("--pages", default="0-13", help="page range, e.g. '0-13' '0,3,5'")
    ap.add_argument("--snap-retries", type=int, default=2, help="retry count when snapshot verification fails")
    ap.add_argument("--out", default="report.html", help="HTML report output path")
    ap.add_argument("--snap-dir", help="snapshot directory beside the report by default: "
                                       "snaps for report.html, <report filename>.snaps otherwise")
    args = ap.parse_args()

    out_path = Path(args.out).resolve()
    default_snaps = "snaps" if out_path.name == "report.html" else out_path.name + ".snaps"
    snap_dir = (Path(args.snap_dir) if args.snap_dir else out_path.parent / default_snaps).resolve()
    if out_path.drive.lower() != snap_dir.drive.lower():
        ap.error("--out and --snap-dir must be on the same drive")

    tools_dir = Path(__file__).resolve().parent
    outputs = [out_path, snap_dir]
    if args.stress:
        outputs.append(out_path.with_suffix(".stress.json").resolve())
    for baseline_dir in (tools_dir / "baseline", tools_dir / "baseline_sw"):
        for path in outputs:
            if path.is_relative_to(baseline_dir.resolve()):
                ap.error(f"output {path} must not be inside {baseline_dir}")
    if args.rounds < 1:
        ap.error("--rounds must be positive")
    try:
        pages = _parse_pages(args.pages)
    except ValueError:
        ap.error("invalid --pages selection")
    if not pages:
        ap.error("--pages must select at least one page")

    try:
        out_path.parent.mkdir(parents=True, exist_ok=True)
        if not args.stress:
            snap_dir.mkdir(parents=True, exist_ok=True)
    except OSError as exc:
        ap.error(f"cannot create output directory: {exc}")

    relay = RelayReset(args.relay, baud=hw_config.RELAY_BAUD, channel=args.relay_channel)
    client = BenchClient(args.port, args.baud)
    client.quiet = args.stress
    all_results = []
    stress_attempts = {}
    try:
        interrupted = _collect_pages(args, client, relay, pages, out_path, snap_dir, all_results, stress_attempts)
    except KeyboardInterrupt:
        print("collection cancelled by user", file=sys.stderr)
        interrupted = True
    except serial.SerialException as exc:
        print(f"serial error: {exc}", file=sys.stderr)
        interrupted = True

    if not all_results:
        print("no results collected, report not written", file=sys.stderr)
        return 1

    # snapshot the environment once the run is over: board resolution comes from the
    # firmware READY line, the rest from the build .config and the SDK worktree
    env = env_info.collect(w=client.w, h=client.h,
                           mode="stress" if args.stress else "measure",
                           rounds=args.rounds, pages=args.pages, port=args.port, baud=args.baud,
                           relay=args.relay, relay_channel=args.relay_channel, no_reset=args.no_reset)

    stress = None
    if args.stress:
        stress = analyze_stress(all_results, stress_attempts)
        print(f"\n===== Leak verdict ({args.rounds} rounds x {len(stress)} pages) =====")
        for pid, st in sorted(stress.items()):
            mark = "LEAK" if st["leak"] else ("INSUFFICIENT" if st["insufficient"] else "ok")
            print(f"page {pid}: {st['rounds_ok']}/{st['rounds_attempted']} valid rounds, "
                  f"[{mark}] heap {st['first']} -> {st['last']} ({st['samples']} samples) {st['heap_verdict']}")
            for name, m in st["memheaps"].items():
                print(f"    memheap {name}: {m['first']:,} -> {m['last']:,} ({m['samples']} samples) {m['verdict']}")
        # dump the raw series to disk for later review or plotting
        json_path = out_path.with_suffix(".stress.json")
        with open(json_path, "w", encoding="utf-8") as f:
            json.dump({"rounds": args.rounds, "interrupted": interrupted, "env": env, "results": all_results,
                       "analysis": {str(k): v for k, v in stress.items()}},
                      f, ensure_ascii=False, default=str)
        print(f"[stress] raw data -> {json_path}")

    print(f"\n[report] writing {out_path}  ({len(all_results)} measurements)")
    gen_html_report(all_results, out_path, rounds=args.rounds, stress=stress, env=env, interrupted=interrupted)
    if interrupted:
        print("collection interrupted: partial results saved", file=sys.stderr)
        return 1
    if not any(r.get("done") and r.get("fps") is not None for r in all_results):
        print("no valid measurements", file=sys.stderr)
        return 1
    print("done.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
