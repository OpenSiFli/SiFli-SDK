# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""One UI test interface for real boards and the full-chip QEMU backend.

A pytest suite that drives the UI should not care whether it runs on real
hardware (through the Lab Agent's console) or on ``qemu_system`` (through the
loopback session server). Both expose the same two primitives the tests need:

* grab the current frame (``screenshot``) -- on a real board via the firmware's
  ``lv_autotest`` agent (``ui_snap``), on QEMU via the emulated panel
  (``screendump``);
* inject touch (``tap`` / ``swipe``) -- on a real board via ``ui_input``, on
  QEMU via the emulated ``ft6146`` controller.

The returned image objects and helpers are the same
(:mod:`sdk_test.suite_helpers.lvgl_image`), so the same assertion and
comparison code runs on both carriers. Real-board runs need the firmware built
with ``CONFIG_LVGL_USING_AUTOTEST=y`` (the testcase declares that through
``extra_configs:``); QEMU runs need no firmware change.
"""
from __future__ import annotations

import os
import time
from typing import Any
from typing import Callable
from typing import Optional
from typing import Tuple

from .lvgl import LvglSession
from .lvgl_image import region_diff
from .simulator import Display
from .simulator import HostSessionClient
from .simulator import Touch
from .simulator import is_timeout_error
from .simulator import save_image as _save_image
from .simulator import wait_timeout_assertion


class UiTarget:
    """The UI operations a test uses, independent of the carrier."""

    def screenshot(
        self, *, save_as: Optional[str] = None, timeout: Optional[float] = None
    ) -> Any:
        raise NotImplementedError

    def snapshot(
        self, *, save_as: Optional[str] = None, timeout: Optional[float] = None
    ) -> Any:
        """Alias of :meth:`screenshot` (matches ``LvglSession.snapshot``)."""
        if timeout is None:
            return self.screenshot(save_as=save_as)
        return self.screenshot(save_as=save_as, timeout=timeout)

    def wait_for(
        self,
        predicate: Callable[[Any], bool],
        *,
        timeout: float = 10.0,
        interval: float = 0.2,
        save_as: Optional[str] = None,
    ) -> Any:
        deadline = time.monotonic() + float(timeout)
        last_img = None
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise wait_timeout_assertion(
                    "UI condition was not met", timeout, last_img, save_as
                )
            try:
                img = self.screenshot(timeout=remaining)
            except Exception as exc:
                if (
                    last_img is not None
                    and time.monotonic() >= deadline
                    and is_timeout_error(exc)
                ):
                    raise wait_timeout_assertion(
                        "UI condition was not met", timeout, last_img, save_as
                    ) from exc
                raise
            last_img = img
            if predicate(img):
                if save_as:
                    _save_image(img, save_as)
                return img
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                continue
            time.sleep(min(interval, remaining))

    @property
    def size(self) -> Tuple[int, int]:
        raise NotImplementedError

    def wait_stable(
        self,
        *,
        timeout: float = 5.0,
        interval: float = 0.2,
        roi: Optional[Tuple[int, int, int, int]] = None,
        save_as: Optional[str] = None,
    ) -> Any:
        """Wait until two consecutive screenshots (optionally in ``roi``) match.

        Guards the next assertion against capturing a frame mid-flush: a
        half-drawn frame followed by the complete one would otherwise look like
        a change caused by the feature under test.
        """
        deadline = time.monotonic() + float(timeout)
        previous = self.screenshot(timeout=timeout)
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise wait_timeout_assertion(
                    "screen did not settle", timeout, previous, save_as
                )
            time.sleep(min(interval, remaining))
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                continue
            try:
                current = self.screenshot(timeout=remaining)
            except Exception as exc:
                if time.monotonic() >= deadline and is_timeout_error(exc):
                    raise wait_timeout_assertion(
                        "screen did not settle", timeout, previous, save_as
                    ) from exc
                raise
            if (
                previous.size == current.size
                and region_diff(previous, current, roi, pixel_tol=0) == 0.0
            ):
                if save_as:
                    _save_image(current, save_as)
                return current
            previous = current

    def wait_ready(self, timeout: float = 60.0) -> Any:
        """Wait until the target can serve a screenshot / input."""
        return None

    def tap(self, x: int, y: int, duration_ms: int = 50) -> None:
        raise NotImplementedError

    def swipe(
        self,
        x1: int,
        y1: int,
        x2: int,
        y2: int,
        duration_ms: int = 300,
        steps: int = 15,
    ) -> None:
        raise NotImplementedError


class QemuUi(UiTarget):
    """UI on the full-chip QEMU backend: emulated panel + emulated ft6146."""

    def __init__(self, display: Display, touch: Optional[Touch]) -> None:
        self._display = display
        self._touch = touch

    @property
    def size(self) -> Tuple[int, int]:
        return self._display.size

    def screenshot(
        self, *, save_as: Optional[str] = None, timeout: Optional[float] = None
    ) -> Any:
        return self._display.screenshot(save_as=save_as, timeout=timeout)

    def _get_size(self, timeout: Optional[float] = None) -> Tuple[int, int]:
        getter = getattr(self._display, "get_size", None)
        if getter is not None and timeout is not None:
            return getter(timeout=timeout)
        return self._display.size

    def wait_ready(self, timeout: float = 60.0) -> Any:
        deadline = time.monotonic() + float(timeout)
        if self._touch is not None:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise AssertionError(
                    f"touch did not initialise within {timeout:.1f}s "
                    "(no 'ft6146 ... id_L=' in the console)"
                )
            self._touch.wait_ready(timeout=remaining)
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise AssertionError(
                f"display did not reach configured size within {timeout:.1f}s "
                "(last frame None)"
            )
        expected = self._get_size(timeout=remaining)
        if expected == (0, 0):
            return None
        # A ramless/EPD/DSI panel starts at QEMU's default size and only
        # reaches its configured resolution once firmware writes the
        # controller registers; wait for that before the test grabs frames.
        last_img = None
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                size = getattr(last_img, "size", None)
                raise AssertionError(
                    f"display did not reach {expected[0]}x{expected[1]} within "
                    f"{timeout:.1f}s (last frame {size})"
                )
            img = self.screenshot(timeout=remaining)
            last_img = img
            if img.size == expected:
                return None
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise AssertionError(
                    f"display did not reach {expected[0]}x{expected[1]} within "
                    f"{timeout:.1f}s (last frame {img.size})"
                )
            time.sleep(min(0.2, remaining))

    def _require_touch(self) -> Touch:
        if self._touch is None or not self._touch.available:
            raise AssertionError(
                "touch is not available on this target: the QEMU board build "
                "does not attach an ft6146 device"
            )
        return self._touch

    def tap(self, x: int, y: int, duration_ms: int = 50) -> None:
        self._require_touch().tap(x, y, hold_ms=duration_ms)

    def swipe(
        self,
        x1: int,
        y1: int,
        x2: int,
        y2: int,
        duration_ms: int = 300,
        steps: int = 15,
    ) -> None:
        self._require_touch().swipe(
            x1, y1, x2, y2, duration_ms=duration_ms, steps=steps
        )


class FirmwareUi(UiTarget):
    """UI on a real board through the firmware's ``lv_autotest`` agent."""

    def __init__(self, dut: Any) -> None:
        self._lvgl = LvglSession(dut)
        self._size: Optional[Tuple[int, int]] = None

    def _capture(self, timeout: Optional[float] = None) -> Any:
        if timeout is None:
            img = self._lvgl.snapshot()
        else:
            img = self._lvgl.snapshot(timeout=timeout, strict_timeout=True)
        try:
            self._size = (int(img.size[0]), int(img.size[1]))
        except Exception:  # noqa: BLE001 - image container without .size tuple
            pass
        return img

    @property
    def size(self) -> Tuple[int, int]:
        if self._size is None:
            self._capture()
        return self._size or (0, 0)

    def screenshot(
        self, *, save_as: Optional[str] = None, timeout: Optional[float] = None
    ) -> Any:
        img = self._capture(timeout=timeout)
        if save_as:
            _save_image(img, save_as)
        return img

    def wait_ready(self, timeout: float = 60.0) -> Any:
        stats = self._lvgl.wait_ready(timeout=timeout)
        w = stats.get("w") if isinstance(stats, dict) else None
        h = stats.get("h") if isinstance(stats, dict) else None
        if w and h:
            self._size = (int(w), int(h))
        return stats

    def tap(self, x: int, y: int, duration_ms: int = 50) -> None:
        self._lvgl.tap(x, y, duration_ms=duration_ms)

    def swipe(
        self,
        x1: int,
        y1: int,
        x2: int,
        y2: int,
        duration_ms: int = 300,
        steps: int = 15,
    ) -> None:
        self._lvgl.swipe(
            x1, y1, x2, y2, duration_ms=duration_ms, steps=steps
        )


def open_ui(dut: Any) -> UiTarget:
    """Pick the UI implementation for the current pytest session.

    ``SIFLI_TEST_UI=firmware`` forces the firmware-agent path (useful to
    exercise the real-board code path on QEMU); ``SIFLI_TEST_UI=qemu`` forces
    the emulated-panel/touch path. Default: QEMU when the session has a host
    endpoint, firmware otherwise.
    """
    from ..harness.pytest import ENV_HOST_URL

    host_url = os.environ.get(ENV_HOST_URL)
    preference = os.environ.get("SIFLI_TEST_UI", "").strip().lower()
    if preference not in ("", "qemu", "firmware"):
        raise RuntimeError(
            f'SIFLI_TEST_UI must be "qemu" or "firmware", got {preference!r}'
        )
    if preference == "firmware":
        return FirmwareUi(dut)
    if host_url and preference in ("", "qemu"):
        client = HostSessionClient(host_url)
        info = client.info()
        touch = Touch(client) if (info.get("touch") or {}).get("available") else None
        return QemuUi(Display(client), touch)
    if preference == "qemu":
        raise RuntimeError("SIFLI_TEST_UI=qemu needs a qemu_system session")
    return FirmwareUi(dut)


__all__ = [
    "FirmwareUi",
    "QemuUi",
    "UiTarget",
    "open_ui",
]
