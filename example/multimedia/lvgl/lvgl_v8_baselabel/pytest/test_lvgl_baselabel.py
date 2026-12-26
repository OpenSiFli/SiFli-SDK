# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Display acceptance test for ``lvgl_v8_baselabel``.

The example draws a title and an ``uptime MM:SS`` label whose text a 1 s LVGL
timer updates through ``lvsf_baselabel``. Two screenshots therefore prove the
display path: the first must be a real frame of the board's panel size, and a
later frame must contain a changed region (the timer refreshed the label).

The suite uses the ``ui`` fixture only, so the same file runs on a real board
(firmware ``lv_autotest`` agent) and on the full-chip QEMU backend (emulated
panel and touch controller). Predicates count absolute pixels, so they do not
depend on the panel size.
"""

from __future__ import annotations

from lab.runner.suite_helpers.lvgl_image import is_blank_or_solid
from lab.runner.suite_helpers.lvgl_image import region_diff

#: Minimum number of pixels that must differ between the two frames.  The
#: uptime text changes ~260-330 px on the 390x450 panel; leave margin for
#: different fonts/antialiasing on larger panels.
_MIN_CHANGED_PIXELS = 50


def _changed_pixels(first, second) -> int:
    width, height = first.size
    return int(round(region_diff(first, second, pixel_tol=8) * width * height))


def test_renders_panel_and_refreshes(ui):
    ui.wait_ready(timeout=60.0)
    ui.wait_for(
        # A solid/blank screen is 100% one colour (0.999 allows for any
        # antialiasing noise); real content is ~0.4-1.6% of the panel.
        lambda img: not is_blank_or_solid(img, max_dominant_ratio=0.999),
        timeout=60.0,
        interval=0.25,
    )
    # Wait for a settled frame so a half-flushed first frame cannot be
    # mistaken for a later timer refresh.
    first = ui.wait_stable(timeout=15.0, interval=0.2, save_as="frame0.png")
    assert first.size == ui.size, (
        f"frame is {first.size}, expected panel size {ui.size}"
    )

    # Wait for the LVGL 1 s timer to redraw the uptime label instead of sleeping
    # a fixed period: slow runs may take longer than one wall-clock second to
    # complete the timer callback and the next flush.
    second = ui.wait_for(
        lambda img: _changed_pixels(first, img) >= _MIN_CHANGED_PIXELS,
        timeout=10.0,
        interval=0.2,
        save_as="frame1.png",
    )
    changed = _changed_pixels(first, second)
    assert changed >= _MIN_CHANGED_PIXELS, (
        f"baselabel screen did not change between two frames ({changed} px < "
        f"{_MIN_CHANGED_PIXELS}); the LVGL refresh path is not running"
    )
