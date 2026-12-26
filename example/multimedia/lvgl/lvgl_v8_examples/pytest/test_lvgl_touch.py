# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Touch acceptance test for ``lvgl_v8_examples``.

``lv_example_scroll_1`` centres a 200x200 scrollable panel with overflowing
children. The test waits until the UI is ready, captures the frame, injects an
upward swipe and asserts that the rendered content moved by a meaningful number
of pixels.

The suite uses the ``ui`` fixture only, so the same file runs on a real board
(firmware ``lv_autotest`` agent) and on the full-chip QEMU backend (emulated
panel and ft6146 touch controller).
"""

from __future__ import annotations

from lab.runner.suite_helpers.lvgl_image import is_blank_or_solid
from lab.runner.suite_helpers.lvgl_image import region_diff

#: Minimum number of pixels that must change after the swipe.
_MIN_CHANGED_PIXELS = 200


def _central_roi(width: int, height: int):
    """The middle 60% of the panel, excluding the perf-monitor corner.

    Some examples draw an FPS/CPU overlay in the bottom-right corner that
    changes on its own; the scrollable panel lives in the centre, so compare
    only the central region.
    """
    return (width // 5, height // 5, (width * 3) // 5, (height * 3) // 5)


def _changed_pixels(first, second, roi) -> int:
    _rx, _ry, rw, rh = roi
    return int(round(region_diff(first, second, roi, pixel_tol=8) * rw * rh))


def test_swipe_scrolls_panel(ui):
    ui.wait_ready(timeout=60.0)
    width, height = ui.size
    roi = _central_roi(width, height)
    ui.wait_for(
        lambda img: not is_blank_or_solid(img, max_dominant_ratio=0.999),
        timeout=60.0,
        interval=0.25,
    )
    # Wait for a settled frame inside the ROI before taking the baseline, so a
    # half-drawn panel cannot later look like a scroll induced by the swipe.
    before = ui.wait_stable(
        timeout=15.0, interval=0.2, roi=roi, save_as="before.png"
    )
    center_x = width // 2
    center_y = height // 2
    # The panel is 200x200 centred on screen; a swipe inside its height keeps
    # the gesture on the scrollable object.
    ui.swipe(
        center_x,
        center_y + min(50, height // 8),
        center_x,
        center_y - min(50, height // 8),
        duration_ms=400,
        steps=12,
    )
    after = ui.wait_for(
        lambda img: _changed_pixels(before, img, roi) >= _MIN_CHANGED_PIXELS,
        timeout=10.0,
        interval=0.2,
        save_as="after.png",
    )
    changed = _changed_pixels(before, after, roi)
    assert changed >= _MIN_CHANGED_PIXELS, (
        f"screen changed by only {changed} px (< {_MIN_CHANGED_PIXELS}) after "
        "the swipe; the touch event did not reach the LVGL scrollable panel"
    )
