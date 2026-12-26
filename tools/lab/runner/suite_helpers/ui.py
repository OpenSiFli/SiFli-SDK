# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""One UI test interface for real boards and the full-chip QEMU backend.

A pytest suite that drives the UI should not care whether it runs on real
hardware (through the Lab Agent's console) or on ``qemu_system`` (through the
loopback session server). Both expose the same primitives the tests need:

* grab the current frame (``screenshot`` / ``snapshot``) -- on a real board via
  the firmware's ``lv_autotest`` agent (``ui_snap``), on QEMU via the emulated
  panel (``screendump``);
* inject touch (``tap`` / ``double_tap`` / ``long_press`` / ``swipe``) -- on a
  real board via ``ui_input``, on QEMU via the emulated ``ft6146`` controller;
* inspect and drive the firmware UI (widget tree, render stats, MSH commands,
  keys, encoder, crash health) -- through the same ``LvglSession`` bound to the
  DUT serial console on both carriers. On QEMU, physical keys and the rotary
  encoder are driven through the emulated GPIO input lines instead of the
  firmware's ``ui_input``.

The returned image objects and helpers are the same
(:mod:`lab.runner.suite_helpers.lvgl_image`), so the same assertion and
comparison code runs on both carriers. Real-board runs need the firmware built
with ``CONFIG_LVGL_USING_AUTOTEST=y`` (the testcase declares that through
``extra_configs:``); QEMU runs need no firmware change for touch and snapshot,
but widget-tree/render-stats and firmware-side input commands need
``CONFIG_LVGL_USING_AUTOTEST=y`` too.
"""
from __future__ import annotations

import os
import time
from typing import Any
from typing import Callable
from typing import Dict
from typing import List
from typing import Optional
from typing import Sequence
from typing import Tuple
from typing import Union

from .lvgl import LvglCrashError
from .lvgl import LvglSession
from .lvgl import Widget
from .lvgl import fnv1a_utf8
from .lvgl_image import ROI
from .lvgl_image import region_diff
from .simulator import Display
from .simulator import HostSessionClient
from .simulator import Touch
from .simulator import is_timeout_error
from .simulator import save_image as _save_image
from .simulator import wait_timeout_assertion

#: How long each encoder quadrature pulse holds A high and low, in milliseconds.
#: The firmware's dk05e01t driver counts on a 1 ms timer armed by A's rising edge.
_ENCODER_PULSE_MS = 5


def _resolve_point(
    x_or_widget: Union[int, Widget], y: Optional[int]
) -> Tuple[int, int]:
    """Accept either a :class:`Widget` (visible center) or ``(x, y)`` coordinates."""
    if isinstance(x_or_widget, Widget):
        if y is not None:
            raise ValueError("Pass either a Widget or (x, y) coordinates, not both")
        return x_or_widget.center
    if y is None:
        raise ValueError("y coordinate is required when x is an integer")
    return (int(x_or_widget), int(y))


class UiTarget:
    """The UI operations a test uses, independent of the carrier."""

    # -- frame capture -------------------------------------------------------

    def screenshot(
        self, *, save_as: Optional[str] = None, timeout: Optional[float] = None
    ) -> Any:
        raise NotImplementedError

    def snapshot(
        self,
        roi: Optional[Union[ROI, Widget]] = None,
        *,
        save_as: Optional[str] = None,
        timeout: Optional[float] = None,
    ) -> Any:
        """Capture the full screen or ``roi`` (a ``Widget`` or ``(x, y, w, h)``)."""
        if roi is not None:
            raise NotImplementedError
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

    # -- touch input ---------------------------------------------------------

    def tap(
        self,
        x_or_widget: Union[int, Widget],
        y: Optional[int] = None,
        duration_ms: int = 50,
        *,
        wait: bool = True,
    ) -> Optional[int]:
        """Tap at ``(x, y)`` or at a :class:`Widget`'s visible center."""
        return self._require_lvgl().tap(
            x_or_widget, y, duration_ms=duration_ms, wait=wait
        )

    def double_tap(
        self,
        x_or_widget: Union[int, Widget],
        y: Optional[int] = None,
        *,
        gap_ms: int = 80,
        duration_ms: int = 40,
    ) -> Tuple[Optional[int], Optional[int]]:
        """Two consecutive taps separated by ``gap_ms``."""
        return self._require_lvgl().double_tap(
            x_or_widget, y, gap_ms=gap_ms, duration_ms=duration_ms
        )

    def long_press(
        self,
        x_or_widget: Union[int, Widget],
        y: Optional[int] = None,
        duration_ms: int = 600,
        *,
        wait: bool = True,
    ) -> Optional[int]:
        """Tap held for ``duration_ms``."""
        return self._require_lvgl().long_press(
            x_or_widget, y, duration_ms=duration_ms, wait=wait
        )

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
    ) -> Optional[int]:
        """Linear swipe from ``(x1, y1)`` to ``(x2, y2)``, held ``hold_ms`` first."""
        return self._require_lvgl().swipe(
            x1,
            y1,
            x2,
            y2,
            duration_ms=duration_ms,
            steps=steps,
            hold_ms=hold_ms,
            wait=wait,
        )

    # -- key / encoder input -------------------------------------------------

    def press_key(
        self, key: Union[str, int], duration_ms: int = 50, *, wait: bool = True
    ) -> Optional[int]:
        """Inject a key press.

        On ``qemu_system`` the board's physical keys ``"KEY1"`` / ``"KEY2"``
        (case-insensitive) are driven through the emulated GPIO lines, while
        LVGL key names (for example ``"ENTER"``) and numeric key codes use the
        firmware's ``ui_input key`` command. On a real board keys are always
        LVGL key names / numeric codes through ``ui_input key``.
        """
        return self._require_lvgl().press_key(
            key, duration_ms=duration_ms, wait=wait
        )

    def rotate_encoder(self, steps: int, *, wait: bool = True) -> Optional[int]:
        """Inject a signed rotary-encoder step delta (positive = clockwise)."""
        return self._require_lvgl().rotate_encoder(steps, wait=wait)

    # -- firmware console capabilities ---------------------------------------

    def _require_lvgl(self) -> LvglSession:
        lvgl = getattr(self, "_lvgl", None)
        if lvgl is None:
            raise AssertionError(
                "no firmware console: this UI target has no DUT serial session; "
                "firmware-side operations need a bound dut "
                "(open_ui(dut) binds one on QEMU)"
            )
        return lvgl

    def get_ui_tree(self, *, timeout: Optional[float] = None) -> List[Widget]:
        """Dump and parse all visible widgets from the firmware's ``ui_tree``."""
        return self._require_lvgl().get_ui_tree(timeout=timeout)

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
        """Filter visible widgets by type, text, state, container or proximity."""
        return self._require_lvgl().find_widgets(
            type=type,
            text=text,
            text_contains=text_contains,
            text_startswith=text_startswith,
            text_regex=text_regex,
            checked=checked,
            focused=focused,
            within=within,
            near=near,
            sort_by=sort_by,
            tree=tree,
        )

    def find_widget(self, *, index: int = 0, **criteria: Any) -> Widget:
        """Return one matching :class:`Widget` (default first) or fail."""
        return self._require_lvgl().find_widget(index=index, **criteria)

    def get_render_stats(
        self, sample_ms: int = 0, *, timeout: Optional[float] = None
    ) -> Dict[str, Any]:
        """Query frame counter, tick, animation count and optional measured fps."""
        return self._require_lvgl().get_render_stats(sample_ms, timeout=timeout)

    def run_cmd(
        self,
        cmd: str,
        expect: str = r"msh\s*/?>",
        timeout: float = 5.0,
    ) -> str:
        """Execute an arbitrary MSH shell command and return its output."""
        return self._require_lvgl().run_cmd(cmd, expect=expect, timeout=timeout)

    def get_active_app(self, *, timeout: float = 5.0) -> Optional[str]:
        """Query ``list_app`` and return the active application ID, if any."""
        return self._require_lvgl().get_active_app(timeout=timeout)

    def get_memory_info(self, *, timeout: float = 5.0) -> Dict[str, int]:
        """Run ``free`` and parse total / used / max_used / available bytes."""
        return self._require_lvgl().get_memory_info(timeout=timeout)

    def check_health(self) -> None:
        """Poll pending console output and raise ``LvglCrashError`` on a fault."""
        lvgl = getattr(self, "_lvgl", None)
        if lvgl is not None:
            lvgl.poll_health(0.0)

    @property
    def last_screen_size(self) -> Optional[Tuple[int, int]]:
        lvgl = getattr(self, "_lvgl", None)
        return lvgl.last_screen_size if lvgl is not None else None

    @property
    def last_rotation(self) -> int:
        lvgl = getattr(self, "_lvgl", None)
        return lvgl.last_rotation if lvgl is not None else 0


class QemuUi(UiTarget):
    """UI on the full-chip QEMU backend.

    Touch and screenshots come from the emulated panel and ft6146 controller;
    the firmware console (widget tree, render stats, MSH commands, health)
    goes through the bound ``dut``. Physical keys and the rotary encoder are
    driven through the emulated GPIO input lines via the session client.
    """

    def __init__(
        self,
        display: Display,
        touch: Optional[Touch],
        dut: Any = None,
        *,
        client: Optional[HostSessionClient] = None,
    ) -> None:
        self._display = display
        self._touch = touch
        self._dut = dut
        self._client = client
        if dut is not None and callable(getattr(dut, "read", None)):
            self._lvgl: Optional[LvglSession] = LvglSession(dut)
        else:
            self._lvgl = None

    @property
    def size(self) -> Tuple[int, int]:
        return self._display.size

    def screenshot(
        self, *, save_as: Optional[str] = None, timeout: Optional[float] = None
    ) -> Any:
        self.check_health()
        return self._display.screenshot(save_as=save_as, timeout=timeout)

    def snapshot(
        self,
        roi: Optional[Union[ROI, Widget]] = None,
        *,
        save_as: Optional[str] = None,
        timeout: Optional[float] = None,
    ) -> Any:
        img = self.screenshot(timeout=timeout)
        if roi is not None:
            img = self._crop_to_roi(img, roi)
        if save_as:
            _save_image(img, save_as)
        return img

    @staticmethod
    def _crop_to_roi(img: Any, roi: Union[ROI, Widget]) -> Any:
        if isinstance(roi, Widget):
            x, y, w, h = roi.roi
        else:
            try:
                x, y, w, h = (int(roi[0]), int(roi[1]), int(roi[2]), int(roi[3]))
            except (TypeError, ValueError, IndexError, KeyError) as exc:
                raise ValueError(
                    f"ROI must be a Widget or (x, y, w, h), got {roi!r}"
                ) from exc
        width, height = img.size
        left = max(0, min(int(width), x))
        top = max(0, min(int(height), y))
        right = max(left, min(int(width), x + w))
        bottom = max(top, min(int(height), y + h))
        if right <= left or bottom <= top:
            raise ValueError(
                f"ROI {(x, y, w, h)!r} does not intersect the {width}x{height} screen"
            )
        return img.crop((left, top, right, bottom))

    def _get_size(self, timeout: Optional[float] = None) -> Tuple[int, int]:
        getter = getattr(self._display, "get_size", None)
        if getter is not None and timeout is not None:
            return getter(timeout=timeout)
        return self._display.size

    def wait_ready(self, timeout: float = 60.0) -> Any:
        self.check_health()
        deadline = time.monotonic() + float(timeout)
        if self._touch is not None:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise AssertionError(
                    f"touch did not initialise within {timeout:.1f}s "
                    "(no 'ft6146 ... id_L=' in the console)"
                )
            self._touch.wait_ready(timeout=remaining, check=self.check_health)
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

    # -- touch input (emulated ft6146) ---------------------------------------

    def tap(
        self,
        x_or_widget: Union[int, Widget],
        y: Optional[int] = None,
        duration_ms: int = 50,
        *,
        wait: bool = True,
    ) -> Optional[int]:
        self.check_health()
        px, py = _resolve_point(x_or_widget, y)
        self._require_touch().tap(px, py, hold_ms=duration_ms)
        return None

    def double_tap(
        self,
        x_or_widget: Union[int, Widget],
        y: Optional[int] = None,
        *,
        gap_ms: int = 80,
        duration_ms: int = 40,
    ) -> Tuple[Optional[int], Optional[int]]:
        self.check_health()
        px, py = _resolve_point(x_or_widget, y)
        touch = self._require_touch()
        touch.tap(px, py, hold_ms=duration_ms)
        gap = max(0, int(gap_ms))
        if gap:
            time.sleep(gap / 1000.0)
        touch.tap(px, py, hold_ms=duration_ms)
        return (None, None)

    def long_press(
        self,
        x_or_widget: Union[int, Widget],
        y: Optional[int] = None,
        duration_ms: int = 600,
        *,
        wait: bool = True,
    ) -> Optional[int]:
        self.check_health()
        px, py = _resolve_point(x_or_widget, y)
        self._require_touch().tap(px, py, hold_ms=duration_ms)
        return None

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
    ) -> Optional[int]:
        self.check_health()
        self._require_touch().swipe(
            x1,
            y1,
            x2,
            y2,
            duration_ms=duration_ms,
            steps=steps,
            hold_ms=hold_ms,
        )
        return None

    # -- key / encoder input (emulated GPIO) ---------------------------------

    def _input_info(self) -> Dict[str, Any]:
        if self._client is None:
            return {}
        info = self._client.info()
        return info.get("input") or {}

    def press_key(
        self, key: Union[str, int], duration_ms: int = 50, *, wait: bool = True
    ) -> Optional[int]:
        token = str(key).strip()
        if token.upper() in ("KEY1", "KEY2"):
            self._press_physical_key(token.upper(), duration_ms)
            return None
        return self._require_lvgl().press_key(
            key, duration_ms=duration_ms, wait=wait
        )

    def _press_physical_key(self, name: str, duration_ms: int) -> None:
        if self._client is None:
            raise AssertionError(
                f'physical key "{name}" is not available on this QEMU target: '
                "no simulator session client is attached"
            )
        info = self._input_info()
        key_cfg: Optional[Dict[str, Any]] = None
        for entry in info.get("keys") or ():
            if isinstance(entry, dict) and str(entry.get("name", "")).upper() == name:
                key_cfg = entry
                break
        if key_cfg is None:
            reason = info.get("reason") or "no physical keys are configured"
            raise AssertionError(
                f'physical key "{name}" is not available on this QEMU target: {reason}'
            )
        pin = int(key_cfg["pin"])
        active_high = bool(key_cfg.get("active_high"))
        active_level = 1 if active_high else 0
        idle_level = 0 if active_high else 1
        hold = max(1, int(duration_ms))
        self._client.set_gpio(pin, active_level)
        try:
            time.sleep(hold / 1000.0)
        finally:
            self._client.set_gpio(pin, idle_level)

    def rotate_encoder(self, steps: int, *, wait: bool = True) -> Optional[int]:
        count = abs(int(steps))
        encoder = self._input_info().get("encoder") if self._client is not None else None
        if not encoder:
            return self._require_lvgl().rotate_encoder(steps, wait=wait)
        pin_a = int(encoder["pin_a"])
        pin_b = int(encoder["pin_b"])
        # dk05e01t_f412 counts on A's rising edge via a 1 ms timer: B high adds
        # one step, B low subtracts one. The B level is set before A rises.
        b_level = 1 if int(steps) > 0 else 0
        pulse_s = _ENCODER_PULSE_MS / 1000.0
        for _ in range(count):
            self._client.set_gpio(pin_b, b_level)
            self._client.set_gpio(pin_a, 1)
            time.sleep(pulse_s)
            self._client.set_gpio(pin_a, 0)
            time.sleep(pulse_s)
        return None


class FirmwareUi(UiTarget):
    """UI on a real board through the firmware's ``lv_autotest`` agent."""

    def __init__(self, dut: Any) -> None:
        self._lvgl = LvglSession(dut)
        self._size: Optional[Tuple[int, int]] = None

    def _capture(
        self,
        timeout: Optional[float] = None,
        roi: Optional[Union[ROI, Widget]] = None,
    ) -> Any:
        if roi is None:
            if timeout is None:
                img = self._lvgl.snapshot()
            else:
                img = self._lvgl.snapshot(timeout=timeout, strict_timeout=True)
        else:
            if timeout is None:
                img = self._lvgl.snapshot(roi)
            else:
                img = self._lvgl.snapshot(
                    roi, timeout=timeout, strict_timeout=True
                )
        if roi is None:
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

    def snapshot(
        self,
        roi: Optional[Union[ROI, Widget]] = None,
        *,
        save_as: Optional[str] = None,
        timeout: Optional[float] = None,
    ) -> Any:
        img = self._capture(timeout=timeout, roi=roi)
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
        return QemuUi(Display(client), touch, dut, client=client)
    if preference == "qemu":
        raise RuntimeError("SIFLI_TEST_UI=qemu needs a qemu_system session")
    return FirmwareUi(dut)


__all__ = [
    "FirmwareUi",
    "LvglCrashError",
    "QemuUi",
    "UiTarget",
    "Widget",
    "fnv1a_utf8",
    "open_ui",
]
