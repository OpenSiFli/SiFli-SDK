# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""A loopback session server for host-run targets.

The runner owns the console of a host backend (a QEMU process it started), but
a ``harness: pytest`` suite runs in a subprocess and needs to reach that same
console -- and, on the full-chip QEMU backend, the emulated display and touch
controller as well. This module bridges the two with a small HTTP server bound
to ``127.0.0.1`` for the lifetime of one session.

The console keeps the cursor semantics the rest of the framework already uses
(``read(cursor, timeout) -> (text, cursor)``), so the client side is a drop-in
for the Lab Agent's :class:`~lab.runner.agent_client.RemoteConsole`.

The server is unauthenticated and bound to ``127.0.0.1`` only: any local
process that discovers the ephemeral port can write the console, inject touch
and reset the guest. That matches the Lab Agent's trust boundary (local tooling)
-- do not bind it to a non-loopback interface.
"""
from __future__ import annotations

import json
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler
from http.server import ThreadingHTTPServer
from typing import Any
from typing import Optional
from urllib.parse import parse_qs
from urllib.parse import urlsplit


class _HostServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def handle_error(self, request: Any, client_address: Any) -> None:
        exc = sys.exc_info()[1]
        if isinstance(exc, OSError):
            # The client may time out and close mid-response; the request is
            # already reported to the caller through its own timeout.
            return
        super().handle_error(request, client_address)


class _Handler(BaseHTTPRequestHandler):
    server_version = "SdkTestHostSession/1.0"

    # -- helpers -------------------------------------------------------------

    def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
        """Silence the default stderr access log."""

    def _send_json(self, status: int, payload: Any) -> None:
        body = json.dumps(payload).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _send_bytes(self, status: int, data: bytes, content_type: str) -> None:
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def _read_json(self) -> Any:
        length = int(self.headers.get("Content-Length") or "0")
        if length <= 0:
            return {}
        raw = self.rfile.read(length)
        return json.loads(raw.decode("utf-8"))

    # -- routing -------------------------------------------------------------

    def do_GET(self) -> None:  # noqa: N802 - http.server naming
        parsed = urlsplit(self.path)
        query = parse_qs(parsed.query)
        console = self.server.host_console  # type: ignore[attr-defined]
        control = self.server.host_control  # type: ignore[attr-defined]
        session = self.server.host_session  # type: ignore[attr-defined]
        try:
            if parsed.path == "/console/read":
                cursor = int(query.get("cursor", ["0"])[0])
                timeout = float(query.get("timeout", ["0"])[0])
                data, new_cursor = console.read_from(cursor, timeout)
                self._send_json(200, {"data": data, "cursor": int(new_cursor)})
                return
            if parsed.path == "/sim/info":
                self._send_json(200, session.info())
                return
            if parsed.path == "/sim/screendump":
                data = control.screendump()
                self._send_bytes(200, data, "image/x-portable-pixmap")
                return
            self._send_json(404, {"error": f"unknown path {parsed.path!r}"})
        except Exception as exc:  # noqa: BLE001 - reported to the client
            self._send_json(500, {"error": f"{type(exc).__name__}: {exc}"})

    def do_POST(self) -> None:  # noqa: N802 - http.server naming
        parsed = urlsplit(self.path)
        console = self.server.host_console  # type: ignore[attr-defined]
        control = self.server.host_control  # type: ignore[attr-defined]
        session = self.server.host_session  # type: ignore[attr-defined]
        try:
            payload = self._read_json()
            if parsed.path == "/console/write":
                data = payload.get("data")
                if not isinstance(data, str):
                    self._send_json(400, {"error": "console/write needs a string \"data\""})
                    return
                session.write_console(data)
                self._send_json(200, {"ok": True})
                return
            if parsed.path == "/console/reset":
                self._send_json(200, session.reset())
                return
            if parsed.path == "/sim/touch":
                x = payload.get("x")
                y = payload.get("y")
                down = payload.get("down")
                if not isinstance(x, int) or isinstance(x, bool):
                    self._send_json(400, {"error": "touch needs an integer \"x\""})
                    return
                if not isinstance(y, int) or isinstance(y, bool):
                    self._send_json(400, {"error": "touch needs an integer \"y\""})
                    return
                if not isinstance(down, bool):
                    self._send_json(400, {"error": "touch needs a boolean \"down\""})
                    return
                control.touch_set(x, y, down)
                self._send_json(200, {"ok": True})
                return
            if parsed.path == "/sim/gpio":
                pin = payload.get("pin")
                level = payload.get("level")
                if not isinstance(pin, int) or isinstance(pin, bool):
                    self._send_json(400, {"error": "gpio needs an integer \"pin\""})
                    return
                if (
                    isinstance(level, bool)
                    or not isinstance(level, int)
                    or level not in (0, 1)
                ):
                    self._send_json(
                        400, {"error": "gpio needs an integer \"level\" of 0 or 1"}
                    )
                    return
                try:
                    control.set_gpio(pin, level)
                except ValueError as exc:
                    self._send_json(400, {"error": str(exc)})
                    return
                self._send_json(200, {"ok": True})
                return
            self._send_json(404, {"error": f"unknown path {parsed.path!r}"})
        except Exception as exc:  # noqa: BLE001 - reported to the client
            self._send_json(500, {"error": f"{type(exc).__name__}: {exc}"})


class HostSessionServer:
    """Loopback HTTP view of one session's console and simulator control."""

    def __init__(self, console: Any, control: Any) -> None:
        self._console = console
        self._control = control
        self._httpd: Optional[_HostServer] = None
        self._thread: Optional[threading.Thread] = None
        self._lock = threading.Lock()
        self._write_lock = threading.Lock()
        self._reset_epoch = 0
        self._reset_cursor = 0

    def _console_cursor(self) -> int:
        console = self._console
        if hasattr(console, "read_from"):
            try:
                _data, cursor = console.read_from(0, 0.0)
                return int(cursor)
            except Exception:  # noqa: BLE001 - fall through to transcript length
                pass
        text = getattr(console, "transcript", None)
        if text is None:
            text = getattr(console, "buffer", "")
        return len(text or "")

    def write_console(self, data: str) -> None:
        """Write one request's bytes atomically on the shared console."""
        with self._write_lock:
            self._console.write(data)

    def info(self) -> dict:
        payload = dict(self._control.info())
        with self._lock:
            payload["console"] = {
                "reset_epoch": self._reset_epoch,
                "reset_cursor": self._reset_cursor,
            }
        return payload

    def _settled_console_cursor(
        self, quiet: float = 0.05, timeout: float = 2.0
    ) -> int:
        """Return the console cursor once no more output is arriving.

        Called while the guest is held paused, so the output already emitted
        before the reset has time to drain without new boot logs moving the
        boundary past the reset.
        """
        deadline = time.monotonic() + timeout
        cursor = self._console_cursor()
        stable_since = time.monotonic()
        while True:
            now = time.monotonic()
            if now >= deadline:
                return self._console_cursor()
            time.sleep(min(0.005, max(0.0, deadline - now)))
            latest = self._console_cursor()
            now = time.monotonic()
            if latest != cursor:
                cursor = latest
                stable_since = now
            elif now - stable_since >= quiet:
                return latest

    def reset(self) -> dict:
        with self._lock:
            reset_held = getattr(self._control, "reset_held", None)
            if callable(reset_held):
                with reset_held():
                    cursor = self._settled_console_cursor()
            else:
                self._control.reset()
                cursor = self._console_cursor()
            self._reset_epoch += 1
            self._reset_cursor = cursor
            return {
                "ok": True,
                "reset_epoch": self._reset_epoch,
                "reset_cursor": cursor,
            }

    def start(self) -> "HostSessionServer":
        if self._httpd is not None:
            return self
        httpd = _HostServer(("127.0.0.1", 0), _Handler)
        httpd.host_console = self._console  # type: ignore[attr-defined]
        httpd.host_control = self._control  # type: ignore[attr-defined]
        httpd.host_session = self  # type: ignore[attr-defined]
        self._httpd = httpd
        self._thread = threading.Thread(
            target=httpd.serve_forever, name="sdk-test-host-session", daemon=True
        )
        self._thread.start()
        return self

    @property
    def url(self) -> str:
        if self._httpd is None:
            raise RuntimeError("HostSessionServer has not been started")
        host, port = self._httpd.server_address[:2]
        return f"http://{host}:{port}"

    def close(self) -> None:
        httpd, self._httpd = self._httpd, None
        thread, self._thread = self._thread, None
        if httpd is not None:
            httpd.shutdown()
            httpd.server_close()
        if thread is not None:
            thread.join(timeout=5.0)

    def __enter__(self) -> "HostSessionServer":
        return self.start()

    def __exit__(self, *_exc: Any) -> None:
        self.close()


__all__ = ["HostSessionServer"]
