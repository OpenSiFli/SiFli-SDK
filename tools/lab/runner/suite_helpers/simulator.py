# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Client-side helpers for a host-run simulator session.

The runner exposes one session over a loopback HTTP server
(:mod:`lab.runner.host_session`). This module is the pytest-suite side of that
contract:

* :class:`HostSessionClient` / :class:`LocalConsole` are shaped like the Lab
  Agent client/console so :class:`lab.runner.pytest_plugin.Dut` works unchanged;
* :class:`Display` captures the emulated panel through QEMU's ``screendump``;
* :class:`Touch` injects presses into the emulated touch controller.
"""
from __future__ import annotations

import json
import os
import re
import time
import urllib.error
import urllib.parse
import urllib.request
from typing import Any
from typing import Callable
from typing import Dict
from typing import Optional
from typing import Tuple

from .lvgl_image import decode_ppm
from .lvgl_image import image_from_rgb_bytes

_FT6146_READY_RE = re.compile(r"ft6146[^\r\n]*id_L=")


class SimulatorError(RuntimeError):
    """A simulator session request failed or a capability is unavailable."""


def _out_dir() -> str:
    return os.environ.get("SIFLI_TEST_OUT_DIR") or os.getcwd()


def save_image(img: Any, save_as: str) -> str:
    path = save_as if os.path.isabs(save_as) else os.path.join(_out_dir(), save_as)
    if not path.lower().endswith(".png"):
        path = os.path.splitext(path)[0] + ".png"
    parent = os.path.dirname(path)
    if parent:
        os.makedirs(parent, exist_ok=True)
    img.save(path)
    return path


#: Kept for internal callers; the public name is :func:`save_image`.
_save_image = save_image


def is_timeout_error(exc: BaseException) -> bool:
    """Whether an exception (or its cause chain) came from a socket timeout."""
    seen = set()
    pending = [exc]
    while pending:
        current = pending.pop()
        if id(current) in seen:
            continue
        seen.add(id(current))
        if isinstance(current, TimeoutError):
            return True
        reason = getattr(current, "reason", None)
        if isinstance(reason, BaseException):
            pending.append(reason)
        elif isinstance(reason, str) and (
            "timed out" in reason.lower() or "timeout" in reason.lower()
        ):
            return True
        text = str(current).lower()
        if "timed out" in text or "timeout" in text:
            return True
        cause = current.__cause__ or current.__context__
        if cause is not None:
            pending.append(cause)
    return False


def wait_timeout_assertion(
    prefix: str,
    timeout: float,
    last_img: Any,
    save_as: Optional[str],
) -> AssertionError:
    """Build the timeout failure and persist the last received frame."""
    saved = ""
    if save_as and last_img is not None:
        timeout_name = os.path.splitext(save_as)[0] + ".last.png"
        try:
            path = _save_image(last_img, timeout_name)
            saved = f"; last frame saved to {path}"
        except Exception as exc:  # noqa: BLE001 - diagnostic only
            saved = f"; could not save last frame: {exc}"
    size = getattr(last_img, "size", None)
    return AssertionError(
        f"{prefix} within {timeout:.1f}s (last frame size {size}){saved}"
    )


class LocalConsole:
    """Console over the host session HTTP endpoint; same API as RemoteConsole."""

    def __init__(self, client: "HostSessionClient", stream: str = "dut") -> None:
        if stream != "dut":
            raise SimulatorError(
                f'named console "{stream}" is not available on a host simulator '
                "(the qemu_system backend has one serial console)"
            )
        self._client = client
        self.stream = stream
        self._cursor = 0

    @property
    def cursor(self) -> int:
        return self._cursor

    def reposition(self, cursor: int) -> None:
        if isinstance(cursor, bool) or not isinstance(cursor, int) or cursor < 0:
            raise ValueError(f"cursor must be a non-negative int, got {cursor!r}")
        self._cursor = cursor

    def read(
        self, timeout: float = 1.0, request_timeout: Optional[float] = None
    ) -> str:
        data, self._cursor = self._client.console_read(
            "local",
            self._cursor,
            timeout,
            stream=self.stream,
            request_timeout=request_timeout,
        )
        return data

    def read_from(
        self,
        cursor: int,
        timeout: float = 1.0,
        request_timeout: Optional[float] = None,
    ) -> Tuple[str, int]:
        return self._client.console_read(
            "local",
            cursor,
            timeout,
            stream=self.stream,
            request_timeout=request_timeout,
        )

    def write(self, data: str, request_timeout: Optional[float] = None) -> None:
        self._client.console_write(
            "local", data, stream=self.stream, request_timeout=request_timeout
        )

    def send_line(self, line: str, request_timeout: Optional[float] = None) -> None:
        self.write(line + "\r\n", request_timeout=request_timeout)

    def open(self) -> None:
        self._client.console_open("local", stream=self.stream)

    def close(self) -> None:
        self._client.console_close("local", stream=self.stream)
        self._cursor = 0

    def for_stream(self, stream: str) -> "LocalConsole":
        return LocalConsole(self._client, stream)

    def drain(self, timeout: float = 0.0) -> str:
        return self.read(timeout)

    def skip_to_end(self) -> int:
        while True:
            _data, cursor = self._client.console_read(
                "local", self._cursor, 0.0, stream=self.stream
            )
            if cursor <= self._cursor:
                return self._cursor
            self._cursor = cursor


class HostSessionClient:
    """Minimal HTTP client for :class:`lab.runner.host_session.HostSessionServer`."""

    def __init__(self, base_url: str, timeout: float = 10.0) -> None:
        self.base_url = base_url.rstrip("/")
        self.timeout = float(timeout)
        # Loopback only: never let a system HTTP proxy intercept the session.
        self._opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))

    # -- transport -----------------------------------------------------------

    def _request(
        self,
        method: str,
        path: str,
        *,
        query: Optional[Dict[str, Any]] = None,
        payload: Any = None,
        timeout: Optional[float] = None,
    ) -> Tuple[bytes, str]:
        url = self.base_url + path
        if query:
            url += "?" + urllib.parse.urlencode(query)
        data = None
        headers = {}
        if payload is not None:
            data = json.dumps(payload).encode("utf-8")
            headers["Content-Type"] = "application/json"
        request = urllib.request.Request(url, data=data, headers=headers, method=method)
        try:
            with self._opener.open(
                request, timeout=float(timeout or self.timeout)
            ) as response:
                return response.read(), response.headers.get("Content-Type", "")
        except urllib.error.HTTPError as exc:
            body = exc.read()
            detail = body.decode("utf-8", errors="replace")
            try:
                parsed = json.loads(detail)
                if isinstance(parsed, dict) and parsed.get("error"):
                    detail = str(parsed["error"])
            except ValueError:
                pass
            raise SimulatorError(f"{method} {path} failed ({exc.code}): {detail}") from exc
        except urllib.error.URLError as exc:
            raise SimulatorError(f"{method} {path} failed: {exc}") from exc
        except OSError as exc:
            raise SimulatorError(f"{method} {path} failed: {exc}") from exc

    def _get_json(self, path: str, query: Optional[Dict[str, Any]] = None,
                  timeout: Optional[float] = None) -> Any:
        raw, _ctype = self._request("GET", path, query=query, timeout=timeout)
        try:
            return json.loads(raw.decode("utf-8"))
        except ValueError as exc:
            raise SimulatorError(f"invalid JSON from {path}: {exc}") from exc

    def _post_json(self, path: str, payload: Any = None,
                   timeout: Optional[float] = None) -> Any:
        raw, _ctype = self._request("POST", path, payload=payload or {}, timeout=timeout)
        try:
            return json.loads(raw.decode("utf-8"))
        except ValueError as exc:
            raise SimulatorError(f"invalid JSON from {path}: {exc}") from exc

    # -- LabAgentClient-compatible subset -----------------------------------

    def console_for(self, testbed_id: str = "local", stream: str = "dut") -> LocalConsole:
        if stream != "dut":
            raise SimulatorError(
                f'named console "{stream}" is not available on a host simulator '
                "(the qemu_system backend has one serial console)"
            )
        return LocalConsole(self, stream=stream)

    def console_read(
        self,
        testbed_id: str,
        cursor: int,
        timeout: float,
        stream: str = "dut",
        request_timeout: Optional[float] = None,
    ) -> Tuple[str, int]:
        if request_timeout is None:
            http_timeout = max(self.timeout, float(timeout) + 10.0)
        else:
            http_timeout = max(0.001, float(request_timeout))
        payload = self._get_json(
            "/console/read",
            query={"cursor": int(cursor), "timeout": float(timeout)},
            timeout=http_timeout,
        )
        return str(payload.get("data", "")), int(payload.get("cursor", cursor))

    def console_write(
        self,
        testbed_id: str,
        data: str,
        stream: str = "dut",
        request_timeout: Optional[float] = None,
    ) -> None:
        self._post_json("/console/write", {"data": data}, timeout=request_timeout)

    def console_open(self, testbed_id: str, stream: str = "dut") -> None:
        return None

    def console_close(self, testbed_id: str, stream: str = "dut") -> None:
        return None

    def reset(self, testbed_id: str = "local") -> Dict[str, Any]:
        return self._post_json("/console/reset", {})

    # -- simulator capabilities ---------------------------------------------

    def info(self, timeout: Optional[float] = None) -> Dict[str, Any]:
        return self._get_json("/sim/info", timeout=timeout)

    def screendump(self, timeout: Optional[float] = None) -> bytes:
        if timeout is None:
            request_timeout = max(self.timeout, 30.0)
        else:
            request_timeout = max(0.001, float(timeout))
        raw, _ctype = self._request(
            "GET", "/sim/screendump", timeout=request_timeout
        )
        return raw

    def touch_set(self, x: int, y: int, down: bool) -> None:
        self._post_json("/sim/touch", {"x": int(x), "y": int(y), "down": bool(down)})

    def set_gpio(self, pin: int, level: int) -> None:
        """Drive one emulated GPIO input line (SDK ``rt_pin`` number, level 0/1)."""
        self._post_json("/sim/gpio", {"pin": int(pin), "level": int(level)})

    def transcript(
        self, timeout: Optional[float] = None, cursor: int = 0
    ) -> str:
        data, _cursor = self.console_read(
            "local", int(cursor), 0.0, request_timeout=timeout
        )
        return data


class Display:
    """The emulated panel of a simulator session."""

    def __init__(self, client: HostSessionClient) -> None:
        self._client = client

    def _info(self, timeout: Optional[float] = None) -> Dict[str, Any]:
        if timeout is None:
            info = self._client.info()
        else:
            info = self._client.info(timeout=max(0.001, float(timeout)))
        display = info.get("display") or {}
        if not display.get("available"):
            raise SimulatorError(
                "this build/board has no emulated display (LCD disabled or no "
                "display model for it)"
            )
        return display

    @property
    def size(self) -> Tuple[int, int]:
        display = self._info()
        return int(display.get("width") or 0), int(display.get("height") or 0)

    def get_size(self, timeout: Optional[float] = None) -> Tuple[int, int]:
        display = self._info(timeout=timeout)
        return int(display.get("width") or 0), int(display.get("height") or 0)

    def screenshot(
        self, *, save_as: Optional[str] = None, timeout: Optional[float] = None
    ) -> Any:
        data = self._client.screendump(timeout=timeout)
        try:
            width, height, rgb = decode_ppm(data)
        except ValueError as exc:
            raise AssertionError(f"cannot decode QEMU screendump: {exc}") from exc
        img = image_from_rgb_bytes(width, height, rgb)
        if save_as:
            _save_image(img, save_as)
        return img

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
                    "display condition was not met", timeout, last_img, save_as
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
                        "display condition was not met", timeout, last_img, save_as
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


class Touch:
    """Emulated FT6146 touch controller."""

    def __init__(self, client: HostSessionClient) -> None:
        self._client = client
        self._last: Tuple[int, int] = (0, 0)

    def _info(self, timeout: Optional[float] = None) -> Dict[str, Any]:
        if timeout is None:
            info = self._client.info()
        else:
            info = self._client.info(timeout=max(0.001, float(timeout)))
        return info.get("touch") or {}

    @property
    def available(self) -> bool:
        return bool(self._info().get("available"))

    @property
    def size(self) -> Tuple[int, int]:
        info = self._info()
        return int(info.get("max_x") or 390), int(info.get("max_y") or 450)

    def _require(self, timeout: Optional[float] = None) -> None:
        if not bool(self._info(timeout=timeout).get("available")):
            raise AssertionError(
                "touch is not available on this board/firmware: no ft6146 "
                "device is attached (the firmware may use a different touch "
                "controller)"
            )

    def _not_ready(self, timeout: float) -> AssertionError:
        return AssertionError(
            f"ft6146 did not initialise within {timeout:.1f}s "
            "(no 'ft6146 ... id_L=' in the console)"
        )

    def wait_ready(
        self,
        timeout: float = 30.0,
        *,
        check: Optional[Callable[[], None]] = None,
    ) -> None:
        """Wait until the firmware's ft6146 driver has printed ``id_L=``.

        ``check`` runs on every polling round so a caller can fail fast when
        the firmware crashes instead of waiting out the timeout.
        """
        deadline = time.monotonic() + float(timeout)
        if check is not None:
            check()
        remaining = max(0.001, deadline - time.monotonic())
        try:
            info = self._client.info(timeout=remaining)
        except SimulatorError:
            if time.monotonic() >= deadline:
                raise self._not_ready(timeout) from None
            raise
        touch_info = info.get("touch") or {}
        if not bool(touch_info.get("available")):
            raise AssertionError(
                "touch is not available on this board/firmware: no ft6146 "
                "device is attached (the firmware may use a different touch "
                "controller)"
            )
        if touch_info.get("log_ready") is False:
            raise AssertionError(
                "ft6146 readiness cannot be observed: this firmware build "
                "compiles out logs (no RT_USING_ULOG/RT_DEBUG/DBG_ENABLE); enable logs "
                "for a QEMU UI testcase that calls wait_ready()"
            )
        console = info.get("console") or {}
        start_cursor = int(console.get("reset_cursor") or 0)
        while True:
            if check is not None:
                check()
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise self._not_ready(timeout)
            try:
                transcript = self._client.transcript(
                    timeout=remaining, cursor=start_cursor
                )
            except SimulatorError:
                if time.monotonic() >= deadline:
                    raise self._not_ready(timeout) from None
                raise
            if _FT6146_READY_RE.search(transcript):
                return
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise self._not_ready(timeout)
            time.sleep(min(0.2, remaining))

    @staticmethod
    def _point(x: Any, y: Any) -> Tuple[int, int]:
        try:
            px, py = int(x), int(y)
        except (TypeError, ValueError) as exc:
            raise ValueError(
                f"touch coordinates must be integers, got ({x!r}, {y!r})"
            ) from exc
        if px < 0 or py < 0:
            raise ValueError(
                f"touch coordinates must be non-negative, got ({px}, {py})"
            )
        return px, py

    def down(self, x: int, y: int) -> None:
        px, py = self._point(x, y)
        self._require()
        self._last = (px, py)
        try:
            self._client.touch_set(px, py, True)
        except BaseException:
            # The press may have reached the server before the response was
            # lost; try to clear it without masking the original failure.
            try:
                self._client.touch_set(px, py, False)
            except Exception:
                pass
            raise

    def up(self) -> None:
        self._require()
        self._client.touch_set(self._last[0], self._last[1], False)

    def tap(self, x: int, y: int, hold_ms: int = 50) -> None:
        self.down(x, y)
        try:
            time.sleep(max(0, int(hold_ms)) / 1000.0)
        finally:
            self.up()

    def swipe(
        self,
        x1: int,
        y1: int,
        x2: int,
        y2: int,
        duration_ms: int = 300,
        steps: int = 15,
        hold_ms: int = 0,
    ) -> None:
        px1, py1 = self._point(x1, y1)
        px2, py2 = self._point(x2, y2)
        self._require()
        count = max(1, int(steps))
        duration = max(1, int(duration_ms))
        hold = max(0, int(hold_ms))
        try:
            self.down(px1, py1)
            if hold:
                time.sleep(hold / 1000.0)
            for step in range(1, count + 1):
                time.sleep(duration / 1000.0 / count)
                frac = step / float(count)
                x = int(round(px1 + (px2 - px1) * frac))
                y = int(round(py1 + (py2 - py1) * frac))
                self._client.touch_set(x, y, True)
                self._last = (x, y)
        except BaseException:
            try:
                self.up()
            except Exception:
                pass
            raise
        else:
            self.up()


__all__ = [
    "Display",
    "HostSessionClient",
    "LocalConsole",
    "SimulatorError",
    "Touch",
    "save_image",
]
