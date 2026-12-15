# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Per-page LVGL v8 refresh-rate test, driven through the framework console.

The firmware (``src/main.c``) speaks a line protocol on the console. For each
of the 9 static pages the suite sends ``lvbench measure <id>`` and reads back
the ``@@LVB`` lines: page banner, FPS over a 6-second full-screen-redraw
window, CPU usage, system heap, every registered memheap, then a snapshot
header whose binary payload follows. The console transport is UTF-8 text
(``SerialTransport.read`` decodes with ``errors="replace"``), so the binary
pixels are *not* verified here -- the suite asserts on the SNAP header and on the
byte count the firmware echoes in ``@@LVB END`` instead. Pixel-level checks
belong to ``tools/lvgl_v8_collect.py``, which owns a raw serial port.

Each expectation below waits on text the device only prints *after* the command
was sent, which is what makes a passing page proof of that page's measurement
rather than of output buffered from an earlier one.
"""

from __future__ import annotations

import re

import pytest

#: The firmware reports this many pages in ``@@LVB READY``; the suite
#: parametrizes over the same range, so a mismatch fails loudly in the first
#: test instead of silently testing fewer pages.
PAGE_COUNT = 14

#: Per-expectation budgets. The FPS line lands after ~1s of settle plus the
#: 6s measurement window; END lands after the snapshot transfer (~350 KB at
#: 1 Mbaud through a text console).
FPS_TIMEOUT = 30.0
END_TIMEOUT = 90.0

READY_RE = r"@@LVB READY (\d+) (\d+)x(\d+)"
FPS_RE = r"@@LVB FPS (\d+) ms=6000"
CPU_RE = r"@@LVB CPU ([\d.]+)"
MEM_RE = r"@@LVB MEM (\d+) (\d+) (\d+)"
#: One match per protocol line after MEM: more MEMHEAP entries, the SNAP
#: header, or END closing the page.
TRAILER_RE = (
    r"@@LVB (?:MEMHEAP pool=(\d+) used=(\d+) max=(\d+) name=(\S+)"
    r"|SNAP (\d+)x(\d+) crc=0x([0-9A-Fa-f]+) len=(\d+)"
    r"|END sent=(\d+))"
)

#: (page, name, fps, cpu, heap_used, heap_total, memheaps, snap) per page.
RESULTS = []


@pytest.fixture(scope="session", autouse=True)
def summary():
    """Print the collected table once the suite is done, pass or fail."""
    yield
    if not RESULTS:
        return
    print("\n===== LVGL v8 page summary =====")
    for page, name, fps, cpu, used, total, heaps, snap in RESULTS:
        heap_txt = ", ".join(f"{n}={u}" for n, u in heaps) or "-"
        print(
            f"page {page} {name}: fps={fps} cpu={cpu:.2f}% "
            f"heap={used}/{total} memheap[{heap_txt}] snap={snap}"
        )


def test_device_reports_ready(dut):
    """The firmware boots, loads its font, and announces the page roster."""
    matched = dut.expect(READY_RE, timeout=60)
    pages, width, height = (int(v) for v in re.search(READY_RE, matched).groups())
    assert pages == PAGE_COUNT, f"firmware reports {pages} pages, suite knows {PAGE_COUNT}"
    assert width > 0 and height > 0


@pytest.mark.parametrize("page", list(range(PAGE_COUNT)))
def test_page_framerate(dut, page):
    """One page: switch, settle, 6s FPS window, memory, snapshot."""
    dut.send_line(f"lvbench measure {page}")

    matched = dut.expect(rf"@@LVB PAGE {page} (\S+) font=(\S+)", timeout=30)
    name, font = re.search(rf"@@LVB PAGE {page} (\S+) font=(\S+)", matched).groups()
    # montserrat means the TTF failed to load from the filesystem image and the
    # whole page rendered with fallback fonts -- that is a different product,
    # so it is a failure rather than a footnote.
    assert font == "freetype", f"page {page}: font is {font}, TTF did not load"

    matched = dut.expect(FPS_RE, timeout=FPS_TIMEOUT)
    fps = int(re.search(FPS_RE, matched).group(1))
    assert fps > 0, f"page {page}: no frame completed in the 6s window"

    matched = dut.expect(CPU_RE, timeout=10)
    cpu = float(re.search(CPU_RE, matched).group(1))

    matched = dut.expect(MEM_RE, timeout=10)
    heap_total, heap_used, _heap_max = (
        int(v) for v in re.search(MEM_RE, matched).groups()
    )
    assert heap_used < heap_total, f"page {page}: heap exhausted ({heap_used}/{heap_total})"

    heaps = []
    snap = None
    while True:
        matched = dut.expect(TRAILER_RE, timeout=END_TIMEOUT)
        groups = re.search(TRAILER_RE, matched).groups()
        if groups[8] is not None:  # END sent=<n>
            sent = int(groups[8])
            assert snap is not None, f"page {page}: END before SNAP header"
            assert sent == snap[1], (
                f"page {page}: snapshot truncated on the wire "
                f"({sent} of {snap[1]} bytes sent)"
            )
            break
        if groups[4] is not None:  # SNAP header
            snap = (int(groups[6], 16), int(groups[7]))  # (crc, len)
        else:  # MEMHEAP line
            heaps.append((groups[3], int(groups[1])))

    RESULTS.append((page, name, fps, cpu, heap_used, heap_total, heaps, snap))
