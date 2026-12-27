# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""The Lab Agent's HTTP control plane.

Deliberately built on the standard library's ``http.server`` rather than a web
framework: the agent runs on a lab PC next to the hardware, and adding an ASGI
stack there would be a deployment problem for no benefit. The SDK side talks to
it with :mod:`urllib` for the same reason.

Console output is *not* streamed. The client asks for everything after a cursor
and the server blocks up to a timeout for something to arrive. Streaming over
HTTP would mean chunked responses, reconnection logic and a second source of
truth about how far the client has read; a cursor is a single integer and
survives a dropped connection.

Routes::

    GET  /health
    GET  /testbeds
    POST /allocate                     {roles: [{role, platform, fixtures}], pair, holder}
    POST /release                      {group, holder}
    POST /testbed/{id}/firmware        body = a firmware package (tar)
    POST /testbed/{id}/prepare         {firmware, reset}
    POST /testbed/{id}/reset
    POST /testbed/{id}/wake
    POST /testbed/{id}/flash           {firmware}
    GET  /testbed/{id}/memory?address=0x...&length=N
    POST /testbed/{id}/console/open           [?stream=dut|dut:<name>|ble_peer]
    POST /testbed/{id}/console/close          [?stream=dut|dut:<name>|ble_peer]
    GET  /testbed/{id}/console/read?cursor=N&timeout=SECONDS[&stream=...]
    POST /testbed/{id}/console/write   {data}   [?stream=dut|dut:<name>|ble_peer]
    GET  /testbed/{id}/usb/capabilities
    GET  /testbed/{id}/usb/devices
    POST /testbed/{id}/usb/wait                {match, since, timeout, interval}
    POST /testbed/{id}/usb/serial/open         {device_key, com_port, baud, dtr, rts}
    GET  /testbed/{id}/usb/serial/{token}/read?cursor=N&timeout=S
    POST /testbed/{id}/usb/serial/{token}/write  {data_base64}
    POST /testbed/{id}/usb/serial/{token}/lines  {dtr, rts}
    POST /testbed/{id}/usb/serial/{token}/close
    GET  /testbed/{id}/usb/volumes
    GET  /testbed/{id}/usb/files?device_key=...&path=...&encoding=text|base64
    GET  /testbed/{id}/usb/audio?device_key=...
    GET  /testbed/{id}/usb/hid?device_key=...
    GET  /testbed/{id}/ppk2/capabilities
    GET  /testbed/{id}/ppk2/status
    POST /testbed/{id}/ppk2/on|off|cycle|voltage
    POST /testbed/{id}/ppk2/measure/start   {name, seconds, retain_samples}
    GET  /testbed/{id}/ppk2/measure/{token}/wait?timeout=S
    POST /testbed/{id}/ppk2/measure/{token}/stop
    GET  /testbed/{id}/ppk2/measure/{token}/artifact?name=raw&offset=N&length=M
    POST /testbed/{id}/ppk2/measure/{token}/close
    GET  /testbed/{id}/la/capabilities
    POST /testbed/{id}/la/arm                  {channels, samplerate, time_s|samples, trigger, decode}
    GET  /testbed/{id}/la/{token}/wait?timeout=S
    POST /testbed/{id}/la/{token}/stop
    GET  /testbed/{id}/la/{token}/artifact?name=sr&offset=N&length=M
    POST /testbed/{id}/la/decode               {token, stack}
    POST /testbed/{id}/la/{token}/close

Debug routes (``sdk.py debug --agent-url``)::

    GET  /debug/ports                  no testbed, no lease
    POST /debug/lease                  {testbed, holder, ttl_seconds}
    POST /debug/renew                  {testbed, holder, ttl_seconds}
    POST /debug/release                {testbed, holder}
    POST /debug/open-check             {testbed, holder}
    POST /debug/console                {testbed, console, holder, action, cursor, timeout, data}
    POST /debug/probe                  {action: list|connect|halt|regs|read|reset|script, ...}

They are additive to protocol 4: an older agent answers 404, and an older SDK
never calls them. All of them are refused to a non-loopback client unless
``runner.debug.allow_remote`` is set, and the actions that change the target
are refused unless ``runner.debug.allow_destructive`` is set as well.
"""

from __future__ import annotations

import base64
import hashlib
import ipaddress
import json
import logging
import math
import os
import re
import threading
from http.server import BaseHTTPRequestHandler
from http.server import ThreadingHTTPServer
from typing import Any
from typing import Dict
from typing import Optional
from typing import Tuple
from urllib.parse import parse_qs
from urllib.parse import urlparse

from lab.runner.errors import BindingError
from lab.runner.errors import FirmwareError
from lab.runner.firmware import MAX_TOTAL_BYTES

from .config import RunnerSettings
from .config import find_jlink
from .errors import AllocationError
from .errors import ConfigError
from .errors import DebugForbidden
from .errors import DebugNotFound
from .errors import LabAgentError
from .errors import TestbedError
from .errors import TransportError
from lab.instruments.logic_analyzer.base import LA_FIXTURE
from lab.instruments.logic_analyzer.errors import LogicAnalyzerBadRequest
from lab.instruments.ppk2.base import PPK2_FIXTURE
from lab.instruments.ppk2.errors import Ppk2BadRequest
from .testbed import LabManager
from .testbed import allocate_request_from_mapping
from .testbed import debug_console_stream
from .transport.jlink import list_emulators
from .transport.serial import list_ports
from .usb_host.base import USB_HOST_FIXTURE
from .usb_host.errors import UsbHostBadRequest
from .usb_host.serial_sessions import MAX_WRITE_BYTES

#: Default value for an omitted ``timeout`` on a console read, in seconds.
DEFAULT_READ_TIMEOUT = 1.0

#: Upper bound on a single console read, so a client cannot pin a thread forever.
MAX_READ_TIMEOUT = 60.0

#: Upper bound on one memory read. The response is JSON (base64), so this also
#: bounds what a caller can make the agent encode and send; a test that needs
#: more can issue several reads.
MAX_MEMORY_READ = 4 * 1024 * 1024

#: Largest unread request body ``_drain_body`` will discard to keep an HTTP/1.1
#: connection framed. A JSON control request is far smaller; a larger declared
#: length closes the connection instead of being read on the client's word.
MAX_JSON_BODY_BYTES = 4 * 1024 * 1024

_ERROR_STATUS = {
    AllocationError: 409,
    TestbedError: 409,
    TransportError: 502,
    ConfigError: 500,
    # A package the agent cannot accept is the sender's problem, not the lab's:
    # it was built and packed elsewhere. 400 rather than 5xx so a caller goes
    # looking at its own build step instead of at the bench.
    FirmwareError: 400,
    # A fixture spec the caller wrote cannot be parsed. It reaches this layer on
    # several paths -- an allocation's `fixtures`, a console stream name -- and
    # is always the sender's mistake, so it must not surface as a 500.
    BindingError: 400,
    # Least specific, so it must be checked last: a plain LabAgentError is a
    # malformed request (bad JSON, a body that is not an object), which is the
    # client's fault, not the agent's. Reporting it as 500 would make a caller's
    # bad request look like a crashed lab and bury it in a stack trace.
    LabAgentError: 400,
}


def _status_for(error: Exception) -> int:
    # USB errors carry their own status: the capability's contract has more
    # statuses (408, 413, 501, 503) than the base error families do, and a
    # route should not have to translate them a second time.
    status = getattr(error, "status", None)
    if isinstance(status, int):
        return status
    for error_type, status in _ERROR_STATUS.items():
        if isinstance(error, error_type):
            return status
    return 500


#: A capability token is a capability for a COM port or a capture, and an HTTP
#: path is logged. Redacting it keeps the log useful for routing without
#: leaving a usable secret in a log file the lab may ship with a run report.
#: ``measure/start`` is a literal route, not a token, so it stays readable.
_SERIAL_TOKEN_PATH = re.compile(
    r"(/usb/serial/|/ppk2/measure/|/la/)"
    r"(?!start(?:/|$)|capabilities(?:/|$)|arm(?:/|$)|decode(?:/|$))"
    r"([^/?#\s]+)"
)


def _redact_tokens(text: str) -> str:
    def label(match: "re.Match[str]") -> str:
        digest = hashlib.sha256(match.group(2).encode("utf-8")).hexdigest()[:12]
        return f"{match.group(1)}<token:{digest}>"

    return _SERIAL_TOKEN_PATH.sub(label, text)


def debug_remote_allowed(client_host: str, settings: RunnerSettings) -> bool:
    """Whether a client at ``client_host`` may use ``/debug/*`` at all.

    The control plane has no authentication, so a client that is not on this
    machine is refused unless the lab says otherwise. The switch is per-route
    family rather than per-action: the read-only ``/debug/ports`` and
    ``probe list`` stay local too, because they still disclose what the bench
    is wired to, and an operator who wants that from elsewhere can say so.
    """
    if settings.debug.allow_remote:
        return True
    try:
        address = ipaddress.ip_address(client_host)
    except ValueError:
        # Not an IP literal (unexpected for http.server); refuse rather than
        # guess that it is local.
        return False
    # A dual-stack listener reports an IPv4 client as ``::ffff:a.b.c.d``; that
    # address is not itself loopback, but the IPv4 address inside it is.
    mapped = getattr(address, "ipv4_mapped", None)
    return address.is_loopback or (mapped is not None and mapped.is_loopback)


def _parse_int_text(raw: str) -> int:
    """Parse a decimal or ``0x``-hex integer, the way the routes accept both."""
    text = raw.strip()
    if text.lower().lstrip("+-").startswith("0x"):
        return int(text, 16)
    return int(text, 10)


class _Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    server_version = "SiFliLabAgent/0.1"

    # -- plumbing ------------------------------------------------------------

    @property
    def manager(self) -> LabManager:
        return self.server.manager  # type: ignore[attr-defined]

    @property
    def logger(self) -> logging.Logger:
        return self.server.logger  # type: ignore[attr-defined]

    def log_message(self, fmt: str, *args: Any) -> None:
        # Default behaviour writes straight to stderr on every request, which
        # buries the agent's own logging. Route it through the logger instead,
        # with USB serial tokens redacted.
        self.logger.debug(
            "%s - %s", self.address_string(), _redact_tokens(fmt % args)
        )

    def _read_body(self) -> Dict[str, Any]:
        length = self.headers.get("Content-Length")
        if not length:
            return {}
        try:
            size = int(length)
        except ValueError as exc:
            self.close_connection = True
            raise LabAgentError(f'Bad "Content-Length": {length!r}') from exc
        if size < 0:
            self.close_connection = True
            raise LabAgentError(f'Bad "Content-Length": {length!r}')
        if size > MAX_JSON_BODY_BYTES:
            self.close_connection = True
            raise LabAgentError(
                f"Request body is {size} bytes; at most {MAX_JSON_BODY_BYTES} "
                "are accepted"
            )
        try:
            raw = self.rfile.read(size)
        except (ValueError, OSError) as exc:
            raise LabAgentError(f"Cannot read request body: {exc}") from exc
        self._body_consumed = True
        if not raw:
            return {}
        try:
            data = json.loads(raw.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError) as exc:
            raise LabAgentError(f"Request body is not valid JSON: {exc}") from exc
        if not isinstance(data, dict):
            raise LabAgentError("Request body must be a JSON object")
        return data

    def _read_body_bytes(self) -> bytes:
        """Read a raw body -- a firmware package, not JSON.

        The length is taken from the header and enforced before anything is
        read, so a caller cannot make the agent buffer an unbounded amount of
        whatever it feels like sending.
        """
        length = self.headers.get("Content-Length")
        if not length:
            raise LabAgentError('A firmware upload needs a "Content-Length" header')
        try:
            size = int(length)
        except ValueError as exc:
            self.close_connection = True
            raise LabAgentError(f'Bad "Content-Length": {length!r}') from exc
        if size < 0:
            self.close_connection = True
            raise LabAgentError(f'Bad "Content-Length": {length!r}')
        if size == 0:
            raise LabAgentError("A firmware upload cannot be empty")
        if size > MAX_TOTAL_BYTES:
            raise LabAgentError(
                f"Firmware upload is {size} bytes; at most {MAX_TOTAL_BYTES} "
                "are accepted"
            )
        try:
            raw = self.rfile.read(size)
        except OSError as exc:
            raise LabAgentError(f"Cannot read the firmware upload: {exc}") from exc
        self._body_consumed = True
        return raw

    def _drain_body(self) -> None:
        """Discard a POST body no route consumed, so keep-alive stays framed.

        HTTP/1.1 reuses the connection; leftover bytes would be parsed as the
        next request line. A declared length past :data:`MAX_JSON_BODY_BYTES`
        is not worth reading just to preserve the connection: close it instead.
        """
        if self._body_consumed:
            return
        length = self.headers.get("Content-Length")
        if not length:
            return
        try:
            size = int(length)
        except ValueError:
            self.close_connection = True
            return
        if size < 0:
            self.close_connection = True
            return
        if size == 0:
            return
        if size > MAX_JSON_BODY_BYTES:
            self.close_connection = True
            return
        try:
            self.rfile.read(size)
        except (OSError, ValueError):
            self.close_connection = True
            return
        self._body_consumed = True

    def _respond(self, status: int, payload: Any) -> None:
        body = json.dumps(payload, indent=2).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _fail(self, status: int, message: str) -> None:
        self._respond(status, {"error": message})

    # -- verbs ---------------------------------------------------------------

    def do_GET(self) -> None:  # noqa: N802 - name fixed by BaseHTTPRequestHandler
        self._handle("GET")

    def do_POST(self) -> None:  # noqa: N802 - name fixed by BaseHTTPRequestHandler
        self._handle("POST")

    def _handle(self, method: str) -> None:
        self._body_consumed = False
        parsed = urlparse(self.path)
        segments = [segment for segment in parsed.path.split("/") if segment]
        # Blank values are kept so `?stream=` is a visible mistake (a 400 below)
        # rather than silently falling back to the DUT's console.
        query = parse_qs(parsed.query, keep_blank_values=True)

        try:
            status, payload = self._dispatch(method, segments, query)
        except Exception as exc:  # noqa: BLE001 - every failure becomes a response
            status = _status_for(exc)
            payload = {"error": str(exc)}
            # A capability error carries its own code and details. Keying on the
            # attribute rather than a class keeps the handler from importing
            # every capability, and the next host-side capability gets it free.
            code = getattr(exc, "code", None)
            if isinstance(code, str):
                payload["code"] = code
                payload["details"] = getattr(exc, "details", {})
            log_path = _redact_tokens(self.path)
            if status >= 500 and status != 501:
                self.logger.exception("Request failed: %s %s", method, log_path)
            else:
                self.logger.info(
                    "%s %s -> %s: %s", method, log_path, status, exc
                )

        self._drain_body()
        try:
            self._respond(status, payload)
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            # The client went away mid-response; nothing useful to do.
            self.logger.debug("Client disconnected before the response was sent")

    def _dispatch(
        self, method: str, segments: list, query: Dict[str, list]
    ) -> Tuple[int, Any]:
        if not segments:
            return 404, {"error": "Not found", "routes": __doc__}

        head = segments[0]

        if head == "health":
            if method != "GET":
                return 405, {"error": "GET only"}
            return 200, {
                "status": "ok",
                "runner": self.manager.config.settings.name,
                "testbeds": len(self.manager.ids()),
                # What this agent speaks, and what it is built from. A caller
                # compares the first and records the second -- see
                # lab.runner.version for why only one of them is a gate.
                "protocol": self.manager.protocol,
                "revision": self.manager.revision,
            }

        if head == "testbeds":
            if method != "GET":
                return 405, {"error": "GET only"}
            return 200, {"testbeds": self.manager.list()}

        if head == "allocate":
            if method != "POST":
                return 405, {"error": "POST only"}
            request = allocate_request_from_mapping(self._read_body())
            allocation = self.manager.allocate(request)
            self.logger.info(
                "Allocated group %s (%s) to %s",
                allocation.group,
                ", ".join(
                    f"{role}={runtime.testbed.id}"
                    for role, runtime in allocation.duts.items()
                ),
                next(iter(allocation.duts.values())).holder,
            )
            return 200, {
                "group": allocation.group,
                # Keyed by the role names the caller sent, so a suite reads the
                # board it asked for by the name it gave it. One role means one
                # key, which is what keeps a single-DUT run the same shape.
                "duts": {
                    role: {
                        "testbed": runtime.testbed.id,
                        "platform": next(
                            item.platform for item in request.roles if item.role == role
                        ) or runtime.testbed.platform,
                        "platforms": runtime.testbed.supported_platforms,
                        # Carried on the allocation, not on the later /reset
                        # call, because the caller has to know before it
                        # flashes: a manual reset only works for a harness that
                        # never writes to the console, and that is worth
                        # refusing before a flash, not after.
                        "reset": runtime.describe()["reset"],
                    }
                    for role, runtime in allocation.duts.items()
                },
                "pair": allocation.pair,
                "holder": next(iter(allocation.duts.values())).holder,
                # Repeating /health's two answers here because this is the one
                # call every hardware run makes, and the revision has to reach
                # that run's report.
                "protocol": self.manager.protocol,
                "revision": self.manager.revision,
            }

        if head == "release":
            if method != "POST":
                return 405, {"error": "POST only"}
            body = self._read_body()
            group = body.get("group")
            if not group:
                return 400, {"error": '"group" is required'}
            testbeds = self.manager.release_group(str(group), body.get("holder"))
            self.logger.info("Released group %s (%s)", group, ", ".join(testbeds))
            return 200, {
                "released": True,
                "group": str(group),
                "testbeds": testbeds,
            }

        if head == "debug":
            return self._dispatch_debug(method, segments[1:])

        if head == "testbed" and len(segments) >= 3:
            return self._dispatch_testbed(method, segments[1], segments[2:], query)

        return 404, {"error": f"No such route: /{'/'.join(segments)}"}

    # -- debug ---------------------------------------------------------------
    #
    # ``sdk.py debug --agent-url`` drives the bench without a testcase, so
    # there is no allocation to gate on. A TTL'd lease stands in for it: it
    # keeps a test run and a debug session off one board at the same time, and
    # expires by itself so a forgotten client cannot hold a board forever.

    def _dispatch_debug(self, method: str, action: list) -> Tuple[int, Any]:
        if not debug_remote_allowed(
            self.client_address[0], self.manager.config.settings
        ):
            raise DebugForbidden(
                "Debug routes are refused to a client that is not on the "
                "agent's machine; set runner.debug.allow_remote to permit it"
            )

        if not action:
            return 404, {"error": "Not found", "routes": __doc__}
        name = action[0]

        if name == "ports":
            if method != "GET":
                return 405, {"error": "GET only"}
            return 200, {
                "ports": [
                    {
                        "device": port.device,
                        "description": port.description,
                        "hwid": port.hwid,
                    }
                    for port in list_ports()
                ]
            }

        if name in ("lease", "renew", "release"):
            if method != "POST":
                return 405, {"error": "POST only"}
            return self._dispatch_debug_lease(name, self._read_body())

        if name == "open-check":
            if method != "POST":
                return 405, {"error": "POST only"}
            body = self._read_body()
            runtime = self._debug_runtime(body)
            holder = self._required_body_string(body, "holder")
            consoles = runtime.debug_open_check(holder)
            return 200, {"testbed": runtime.testbed.id, "consoles": consoles}

        if name == "console":
            if method != "POST":
                return 405, {"error": "POST only"}
            return self._dispatch_debug_console(self._read_body())

        if name == "probe":
            if method != "POST":
                return 405, {"error": "POST only"}
            return self._dispatch_debug_probe(self._read_body())

        return 404, {"error": f"No such debug route: /debug/{name}"}

    def _dispatch_debug_lease(
        self, action: str, body: Dict[str, Any]
    ) -> Tuple[int, Any]:
        testbed_id = self._required_body_string(body, "testbed")
        holder = self._required_body_string(body, "holder")

        if action == "release":
            released = self.manager.release_debug_lease(testbed_id, holder)
            self.logger.info(
                "Debug lease on %s released by %s (was %s)",
                testbed_id,
                holder,
                "live" if released else "not held",
            )
            return 200, {
                "testbed": testbed_id,
                "holder": holder,
                "released": released,
            }

        ttl = body.get("ttl_seconds")
        if action == "lease":
            lease = self.manager.acquire_debug_lease(testbed_id, holder, ttl)
        else:
            lease = self.manager.renew_debug_lease(testbed_id, holder, ttl)
        self.logger.info(
            "Debug lease on %s %s by %s (%.0fs left)",
            testbed_id,
            "taken" if action == "lease" else "renewed",
            holder,
            lease["expires_in"],
        )
        return 200, lease

    def _dispatch_debug_console(self, body: Dict[str, Any]) -> Tuple[int, Any]:
        runtime = self._debug_runtime(body)
        holder = self._required_body_string(body, "holder")
        # An early check for a fast refusal. The runtime re-validates the lease
        # once it holds the operation lock, which is what makes the check
        # binding: the lease can be released or expire while this request waits.
        runtime.require_debug_lease(holder)

        name = body.get("console", "dut")
        if not isinstance(name, str) or not name.strip():
            raise LabAgentError('"console" must be a non-empty string')
        name = name.strip()
        stream = debug_console_stream(runtime.testbed, name)
        if stream is None:
            known = (
                (["dut"] if runtime.testbed.console is not None else [])
                + sorted(runtime.testbed.consoles)
            )
            raise DebugNotFound(
                f'testbed "{runtime.testbed.id}" has no console "{name}" '
                f"(it has: {', '.join(known) or 'none'})"
            )

        action = self._required_body_string(body, "action")

        if action == "open":
            with runtime.debug_operation(holder):
                runtime.console_open(stream)
            return 200, {
                "testbed": runtime.testbed.id,
                "console": name,
                "open": True,
            }

        if action == "close":
            with runtime.debug_operation(holder):
                runtime.console_close(stream)
            return 200, {
                "testbed": runtime.testbed.id,
                "console": name,
                "open": False,
            }

        if action == "read":
            cursor = body.get("cursor", 0)
            if isinstance(cursor, bool) or not isinstance(cursor, int) or cursor < 0:
                raise LabAgentError('"cursor" must be a non-negative integer')
            timeout = body.get("timeout", DEFAULT_READ_TIMEOUT)
            if isinstance(timeout, bool) or not isinstance(timeout, (int, float)):
                raise LabAgentError('"timeout" must be a number')
            # NaN parses as a number but compares false against every bound, so
            # a `timeout < 0` check alone lets it reach the console and block
            # for an unbounded time. An integer too large for a float is the
            # same bad request as infinity, and converting it would otherwise
            # raise `OverflowError` and answer 500.
            try:
                finite = math.isfinite(timeout)
            except OverflowError:
                finite = False
            if not finite:
                raise LabAgentError('"timeout" must be a finite number')
            if timeout < 0:
                raise LabAgentError('"timeout" must not be negative')
            with runtime.debug_operation(holder):
                data, new_cursor = runtime.console_read(
                    cursor, min(float(timeout), MAX_READ_TIMEOUT), stream
                )
            return 200, {"data": data, "cursor": new_cursor}

        if action == "write":
            # Writing changes what the target does. Allowed only when the lab
            # has said so, the same switch that admits probe halt/reset/script.
            if not self.manager.config.settings.debug.allow_destructive:
                raise DebugForbidden(
                    "Writing to a console is a destructive action; set "
                    "runner.debug.allow_destructive to permit it"
                )
            data = body.get("data")
            if not isinstance(data, str):
                raise LabAgentError('"data" is required and must be a string')
            with runtime.debug_operation(holder):
                runtime.console_write(data, stream)
            return 200, {"written": len(data)}

        raise LabAgentError(
            f'Unknown console action "{action}" (use open, read, write, close)'
        )

    def _dispatch_debug_probe(self, body: Dict[str, Any]) -> Tuple[int, Any]:
        action = self._required_body_string(body, "action")
        settings = self.manager.config.settings

        if action == "list":
            # Enumerating probes is read-only and needs no testbed: a caller
            # asks this before it knows which board it is about to drive.
            jlink_exe = find_jlink(settings.jlink_exe)
            output = list_emulators(jlink_exe, timeout=settings.jlink_timeout)
            return 200, {
                "action": "list",
                "jlink_exe": jlink_exe,
                "output": output,
            }

        if action not in ("connect", "halt", "regs", "read", "reset", "script"):
            raise LabAgentError(
                f'Unknown probe action "{action}" '
                "(use list, connect, halt, regs, read, reset, script)"
            )

        runtime = self._debug_runtime(body)
        holder = self._required_body_string(body, "holder")

        if action in ("halt", "reset", "script"):
            if not settings.debug.allow_destructive:
                raise DebugForbidden(
                    f'Probe action "{action}" changes the target; set '
                    "runner.debug.allow_destructive to permit it"
                )

        device = body.get("device")
        if device is not None and (
            not isinstance(device, str) or not device.strip()
        ):
            raise LabAgentError('"device" must be a non-empty string')
        speed = body.get("speed")
        if speed is not None and (
            isinstance(speed, bool) or not isinstance(speed, int) or speed <= 0
        ):
            raise LabAgentError('"speed" must be a positive integer')
        serial = body.get("serial")
        if serial is not None and not isinstance(serial, str):
            raise LabAgentError('"serial" must be a string')

        address = length = script = None
        if action == "read":
            address, length = self._parse_debug_read(body.get("read"))
        if action == "script":
            script = self._required_body_string(body, "script")
            if not os.path.isfile(script):
                raise LabAgentError(
                    f'script "{script}" does not exist on the agent machine'
                )

        result = runtime.debug_probe(
            action,
            holder=holder,
            device=device.strip() if isinstance(device, str) else None,
            speed=speed,
            serial=serial,
            address=address,
            length=length,
            script=script,
        )
        payload: Dict[str, Any] = {
            "testbed": runtime.testbed.id,
            "action": action,
        }
        payload.update(result)
        return 200, payload

    @staticmethod
    def _parse_debug_read(value: Any) -> Tuple[int, int]:
        """Parse a probe read selector written ``ADDRESS:LENGTH``."""
        if not isinstance(value, str) or not value.strip():
            raise LabAgentError('probe "read" needs "read" written "ADDRESS:LENGTH"')
        parts = value.strip().split(":")
        if len(parts) != 2:
            raise LabAgentError(
                '"read" must be written "ADDRESS:LENGTH" (e.g. 0x20000000:16)'
            )
        try:
            address = _parse_int_text(parts[0])
            length = _parse_int_text(parts[1])
        except (TypeError, ValueError) as exc:
            raise LabAgentError(
                '"read" must be written "ADDRESS:LENGTH" (e.g. 0x20000000:16)'
            ) from exc
        if address < 0:
            raise LabAgentError('"read" address must not be negative')
        if length <= 0 or length > MAX_MEMORY_READ:
            raise LabAgentError(
                f'"read" length must be between 1 and {MAX_MEMORY_READ}'
            )
        return address, length

    def _debug_runtime(self, body: Dict[str, Any]):
        """The runtime a debug body names, with 404 semantics for unknown ids."""
        testbed_id = self._required_body_string(body, "testbed")
        return self.manager.debug_target(testbed_id)

    @staticmethod
    def _requester_for(runtime, body: Dict[str, Any]) -> Optional[str]:
        """Who asked for a call that changes or interrupts the board.

        A debug client sends its own holder, so it may reflash or reset the
        board it has leased; a test run sends none and falls back to its
        allocation's holder.
        """
        requester = body.get("holder")
        if requester is not None and not isinstance(requester, str):
            raise LabAgentError('"holder" must be a string')
        return requester if requester is not None else runtime.holder

    @staticmethod
    def _required_body_string(body: Dict[str, Any], key: str) -> str:
        value = body.get(key)
        if not isinstance(value, str) or not value.strip():
            raise LabAgentError(
                f'"{key}" is required and must be a non-empty string'
            )
        return value.strip()

    def _dispatch_testbed(
        self, method: str, testbed_id: str, action: list, query: Dict[str, list]
    ) -> Tuple[int, Any]:
        try:
            runtime = self.manager.get(testbed_id)
        except TestbedError as exc:
            return 404, {"error": str(exc)}

        name = action[0]

        if name == "firmware":
            if method != "POST":
                return 405, {"error": "POST only"}
            staged = runtime.firmware.stage(self._read_body_bytes())
            self.logger.info(
                "Staged firmware %s (%s bytes) for %s",
                staged["token"][:12],
                staged["bytes"],
                testbed_id,
            )
            return 200, staged

        if name == "prepare":
            if method != "POST":
                return 405, {"error": "POST only"}
            body = self._read_body()
            if "reset" in body and not isinstance(body["reset"], bool):
                return 400, {"error": '"reset" must be true or false'}
            board = body.get("board")
            if board is not None and not isinstance(board, str):
                return 400, {"error": '"board" must be a string'}
            token = str(body.get("firmware") or "")
            requester = self._requester_for(runtime, body)
            # Refuse before touching the firmware store: a live debug lease is
            # a different situation from an unknown token. The runtime checks
            # again under its operation lock, which is the binding one.
            runtime.require_lease_available(requester)
            build_dir = runtime.firmware.path(token)
            flash_log = runtime.prepare(
                build_dir=build_dir,
                reset=bool(body.get("reset", True)),
                requester=requester,
                board=board,
                firmware_token=token,
            )
            # The token is the sha256 of the package bytes
            # (lab.runner.firmware.digest), so the identity is recorded under
            # both names: a client may pin firmware by either.
            runtime.record_program(token, sha256=token)
            response = {
                "prepared": True,
                "testbed_id": testbed_id,
                "program": runtime.program_info(),
            }
            if flash_log is not None:
                response["flash_log"] = flash_log
            return 200, response

        if name == "reset":
            if method != "POST":
                return 405, {"error": "POST only"}
            body = self._read_body()
            # A reset interrupts whatever is running, a debug session included,
            # so the lease guards it exactly like a flash. The runtime checks
            # again under its operation lock.
            requester = self._requester_for(runtime, body)
            runtime.require_lease_available(requester)
            mode = runtime.reset_mode()
            runtime.reset(requester=requester)
            # `reset` says whether *this call* reset the board. Only `jlink`
            # and `sftool` do: under `manual` nothing was done and the operator
            # is still expected to press the button, and under `auto` the boot
            # is the download's rather than ours. Either way, claiming `true`
            # would be the kind of confident-wrong answer this codebase refuses
            # elsewhere (see RelayNotAvailable).
            return 200, {
                "testbed_id": testbed_id,
                "mode": mode,
                "reset": mode in ("jlink", "sftool", "switch"),
            }

        if name == "wake":
            if method != "POST":
                return 405, {"error": "POST only"}
            mode = runtime.wake_mode()
            body = self._read_body()
            runtime.wake(requester=self._requester_for(runtime, body))
            return 200, {"testbed_id": testbed_id, "mode": mode, "woken": mode == "switch"}

        if name == "flash":
            if method != "POST":
                return 405, {"error": "POST only"}
            body = self._read_body()
            token = str(body.get("firmware") or "")
            if not token:
                return 400, {"error": '"firmware" is required'}
            requester = self._requester_for(runtime, body)
            runtime.require_lease_available(requester)
            build_dir = runtime.firmware.path(token)
            # The runtime drops the recorded program (a failed flash leaves it
            # unknown) and re-checks the lease under its operation lock, which
            # is the binding check: a lease taken while this request waited
            # refuses the flash.
            flash_log = runtime.flash_with_log(build_dir, requester=requester, firmware_token=token)
            # `source` says which entry point did the flash: a reader comparing
            # the recorded program after a test run and a debug session can tell
            # them apart.
            runtime.record_program(token, sha256=token, source="flash")
            response = {
                "flashed": True,
                "testbed_id": testbed_id,
                "program": runtime.program_info(),
            }
            if flash_log is not None:
                response["flash_log"] = flash_log
            return 200, response

        if name == "memory":
            if method != "GET":
                return 405, {"error": "GET only"}
            address = self._required_query_int(query, "address")
            length = self._required_query_int(query, "length")
            if address < 0:
                return 400, {"error": '"address" must not be negative'}
            if length <= 0 or length > MAX_MEMORY_READ:
                return 400, {
                    "error": f'"length" must be between 1 and {MAX_MEMORY_READ}'
                }
            # A memory read drives the probe like a flash does, so a live debug
            # lease refuses it unless the caller is the lease holder. A GET has
            # no body, so the requester is the allocation's holder.
            data = runtime.read_memory(address, length, runtime.holder)
            return 200, {
                "testbed_id": testbed_id,
                "address": address,
                "length": length,
                # Base64 rather than a JSON array of numbers: the payload is
                # binary and can be a framebuffer, and a host-side suite wants
                # bytes, not a list to reassemble.
                "data": base64.b64encode(data).decode("ascii"),
            }

        if name == "usb" and action[1:]:
            return self._dispatch_usb(method, runtime, action[1:], query)

        if name == "ppk2" and action[1:]:
            return self._dispatch_ppk2(method, runtime, action[1:], query)

        if name == "la" and action[1:]:
            return self._dispatch_la(method, runtime, action[1:], query)

        if name == "console" and action[1:]:
            return self._dispatch_console(method, runtime, testbed_id, action[1], query)

        return 404, {"error": f"No such testbed action: {name}"}

    @staticmethod
    def _capability_error(
        status: int, message: str, code: str, details: Any = None
    ) -> Tuple[int, Any]:
        """A capability error body, including the fields a client switches on."""
        return status, {
            "error": message,
            "code": code,
            "details": dict(details or {}),
        }

    def _dispatch_usb(
        self, method: str, runtime, action: list, query: Dict[str, list]
    ) -> Tuple[int, Any]:
        """Host-side USB observation for one testbed.

        Every route except ``capabilities`` asks the runtime for a gated
        service; the gate is what keeps a run from reading (or opening) hardware
        it never declared. ``capabilities`` is deliberately ungated, because its
        answer is how a client learns the bench has no USB backend at all.
        """
        sub = action[0]

        if sub == "capabilities":
            if method != "GET":
                return self._capability_error(405, "GET only", "method_not_allowed")
            return 200, runtime.host_capabilities(USB_HOST_FIXTURE)

        if sub == "serial":
            if action[1:] == ["open"]:
                # The runtime performs the gate and the open under its teardown
                # lock; doing it here as two calls would leave a window where a
                # release slips in between them.
                return self._dispatch_usb_serial(
                    method, runtime, action[1:], query
                )
            if len(action) == 3:
                # A token-addressed route is answered from the retained session
                # registry without the allocation gate. The contract promises
                # that a token from a released run is ``token_not_found`` (404),
                # and the gate would answer ``not_allocated`` (409) first. The
                # registry is emptied by teardown, so the token is the only
                # thing that could still address anything, and it is gone.
                # ``host_service`` takes the capability's lock, so this either
                # runs before close_all or sees its empty result.
                return self._dispatch_usb_serial(
                    method, runtime.host_service(USB_HOST_FIXTURE), action[1:], query
                )
            return self._capability_error(404, "No such usb serial action", "not_found")

        service = runtime.host_for_request(USB_HOST_FIXTURE)

        if sub == "devices":
            if method != "GET":
                return self._capability_error(405, "GET only", "method_not_allowed")
            return 200, service.devices_payload()

        if sub == "wait":
            if method != "POST":
                return self._capability_error(405, "POST only", "method_not_allowed")
            body = self._read_body()
            device, elapsed = service.wait(
                body.get("match"),
                since=body.get("since"),
                timeout=body.get("timeout", 15.0),
                interval=body.get("interval", 0.25),
            )
            return 200, {"device": device.to_dict(), "elapsed": elapsed}

        if sub == "volumes":
            if method != "GET":
                return self._capability_error(405, "GET only", "method_not_allowed")
            return 200, service.volumes_payload()

        if sub == "files":
            if method != "GET":
                return self._capability_error(405, "GET only", "method_not_allowed")
            device_key = self._required_usb_query(query, "device_key")
            path = self._required_usb_query(query, "path")
            encoding = (query.get("encoding") or ["text"])[0]
            return 200, service.read_file(device_key, path, encoding)

        if sub == "audio":
            if method != "GET":
                return self._capability_error(405, "GET only", "method_not_allowed")
            return 200, service.audio_payload(
                self._required_usb_query(query, "device_key")
            )

        if sub == "hid":
            if method != "GET":
                return self._capability_error(405, "GET only", "method_not_allowed")
            return 200, service.hid_payload(
                self._required_usb_query(query, "device_key")
            )

        return self._capability_error(404, f"No such usb action: {sub}", "not_found")

    def _dispatch_usb_serial(
        self, method: str, target, action: list, query: Dict[str, list]
    ) -> Tuple[int, Any]:
        # ``target`` is the runtime for ``open`` (the gate and the open must be
        # one locked operation) and the service for every token-addressed verb.
        if action == ["open"]:
            if method != "POST":
                return self._capability_error(405, "POST only", "method_not_allowed")
            body = self._read_body()
            device_key = body.get("device_key")
            if not device_key:
                return self._capability_error(
                    400, '"device_key" is required', "bad_request"
                )
            baud = body.get("baud")
            if baud is not None:
                try:
                    baud = int(baud)
                except (TypeError, ValueError) as exc:
                    raise UsbHostBadRequest('"baud" must be an integer') from exc
            dtr = body.get("dtr", False)
            rts = body.get("rts", False)
            if not isinstance(dtr, bool) or not isinstance(rts, bool):
                return self._capability_error(
                    400,
                    '"dtr" and "rts" must be true or false',
                    "bad_request",
                )
            return 200, target.host_call(
                USB_HOST_FIXTURE,
                lambda service: service.open_serial(
                    str(device_key),
                    None if body.get("com_port") is None else str(body["com_port"]),
                    baud=baud,
                    dtr=dtr,
                    rts=rts,
                ),
            )

        if len(action) != 2:
            return self._capability_error(404, "No such usb serial action", "not_found")
        token, operation = action

        if operation == "read":
            if method != "GET":
                return self._capability_error(405, "GET only", "method_not_allowed")
            cursor = self._usb_query_int(query, "cursor", 0)
            timeout = self._usb_query_float(
                query, "timeout", DEFAULT_READ_TIMEOUT
            )
            if timeout < 0:
                return self._capability_error(
                    400, '"timeout" must not be negative', "bad_request"
                )
            return 200, target.read_serial(
                token, cursor, min(timeout, MAX_READ_TIMEOUT)
            )

        if operation == "write":
            if method != "POST":
                return self._capability_error(405, "POST only", "method_not_allowed")
            body = self._read_body()
            raw = body.get("data_base64")
            if raw is None:
                return self._capability_error(
                    400, '"data_base64" is required', "bad_request"
                )
            try:
                data = base64.b64decode(str(raw), validate=True)
            except (ValueError, TypeError) as exc:
                raise UsbHostBadRequest('"data_base64" is not valid base64') from exc
            if len(data) > MAX_WRITE_BYTES:
                return self._capability_error(
                    400,
                    f"at most {MAX_WRITE_BYTES} bytes may be written at once",
                    "bad_request",
                )
            return 200, target.write_serial(token, data)

        if operation == "lines":
            if method != "POST":
                return self._capability_error(405, "POST only", "method_not_allowed")
            body = self._read_body()
            if "dtr" not in body and "rts" not in body:
                return self._capability_error(
                    400, '"dtr" or "rts" is required', "bad_request"
                )
            dtr = body.get("dtr")
            rts = body.get("rts")
            if (dtr is not None and not isinstance(dtr, bool)) or (
                rts is not None and not isinstance(rts, bool)
            ):
                return self._capability_error(
                    400,
                    '"dtr" and "rts" must be true or false',
                    "bad_request",
                )
            return 200, target.set_lines(token, dtr, rts)

        if operation == "close":
            if method != "POST":
                return self._capability_error(405, "POST only", "method_not_allowed")
            return 200, target.close_serial(token)

        return self._capability_error(
            404, f"No such usb serial action: {operation}", "not_found"
        )

    def _dispatch_ppk2(
        self, method: str, runtime, action: list, query: Dict[str, list]
    ) -> Tuple[int, Any]:
        """PPK2 supply and current measurement for one testbed.

        ``capabilities`` and the token-addressed capture routes are ungated; the
        former is how a client learns the bench has no supply, and the latter
        must answer ``token_not_found`` (404) for a released run rather than
        ``not_allocated`` (409). Everything else goes through the runtime's
        gate under its teardown lock.
        """
        sub = action[0]

        if sub == "measure":
            return self._dispatch_ppk2_capture(method, runtime, action[1:], query)

        if len(action) != 1:
            return self._capability_error(
                404, f"No such ppk2 action: {'/'.join(action)}", "not_found"
            )

        if sub == "capabilities":
            if method != "GET":
                return self._capability_error(405, "GET only", "method_not_allowed")
            return 200, runtime.host_capabilities(PPK2_FIXTURE)

        if sub == "status":
            if method != "GET":
                return self._capability_error(405, "GET only", "method_not_allowed")
            return 200, runtime.host_call(
                PPK2_FIXTURE, lambda service: service.status()
            )

        if sub == "on":
            if method != "POST":
                return self._capability_error(405, "POST only", "method_not_allowed")
            return 200, runtime.host_call(
                PPK2_FIXTURE, lambda service: service.power_on(), exclusive=True
            )

        if sub == "off":
            if method != "POST":
                return self._capability_error(405, "POST only", "method_not_allowed")
            return 200, runtime.host_call(
                PPK2_FIXTURE, lambda service: service.power_off(), exclusive=True
            )

        if sub == "cycle":
            if method != "POST":
                return self._capability_error(405, "POST only", "method_not_allowed")
            body = self._read_body()
            off_s = body.get("off_s", 1.0)
            return 200, runtime.host_call(
                PPK2_FIXTURE, lambda service: service.cycle(off_s), exclusive=True
            )

        if sub == "voltage":
            if method != "POST":
                return self._capability_error(405, "POST only", "method_not_allowed")
            body = self._read_body()
            if "voltage_mv" not in body:
                raise Ppk2BadRequest('"voltage_mv" is required')
            voltage = body.get("voltage_mv")
            return 200, runtime.host_call(
                PPK2_FIXTURE,
                lambda service: service.set_voltage(voltage),
                exclusive=True,
            )

        return self._capability_error(
            404, f"No such ppk2 action: {sub}", "not_found"
        )

    def _dispatch_ppk2_capture(
        self, method: str, runtime, action: list, query: Dict[str, list]
    ) -> Tuple[int, Any]:
        if action == ["start"]:
            if method != "POST":
                return self._capability_error(405, "POST only", "method_not_allowed")
            body = self._read_body()
            retain = body.get("retain_samples", True)
            if not isinstance(retain, bool):
                raise Ppk2BadRequest('"retain_samples" must be true or false')
            name = body.get("name", "measure")
            seconds = body.get("seconds")
            return 200, runtime.host_call(
                PPK2_FIXTURE,
                lambda service: service.start_capture(name, seconds, retain),
            )

        if len(action) != 2:
            return self._capability_error(
                404, "No such ppk2 measure action", "not_found"
            )
        token, operation = action
        # Token routes deliberately skip the allocation gate: a token from a
        # released run must answer token_not_found, and release empties the
        # registry under the same lock the service uses.
        service = runtime.host_service(PPK2_FIXTURE)

        if operation == "wait":
            if method != "GET":
                return self._capability_error(405, "GET only", "method_not_allowed")
            timeout = self._ppk2_query_float(query, "timeout", 30.0)
            if timeout < 0:
                raise Ppk2BadRequest('"timeout" must not be negative')
            return 200, service.wait_capture(token, timeout)

        if operation == "stop":
            if method != "POST":
                return self._capability_error(405, "POST only", "method_not_allowed")
            return 200, service.stop_capture(token)

        if operation == "artifact":
            if method != "GET":
                return self._capability_error(405, "GET only", "method_not_allowed")
            name = (query.get("name") or ["raw"])[0]
            offset = self._ppk2_query_int(query, "offset", 0)
            length = None
            if "length" in query:
                length = self._ppk2_query_int(query, "length", 0)
                if length <= 0:
                    raise Ppk2BadRequest('"length" must be positive')
            result = service.read_artifact(token, name, offset, length)
            # base64 rather than a JSON array: the artifact is binary samples,
            # and a suite wants bytes rather than a list to reassemble.
            result["data"] = base64.b64encode(result["data"]).decode("ascii")
            return 200, result

        if operation == "close":
            if method != "POST":
                return self._capability_error(405, "POST only", "method_not_allowed")
            return 200, service.close_capture(token)

        return self._capability_error(
            404, f"No such ppk2 measure action: {operation}", "not_found"
        )

    def _dispatch_la(
        self, method: str, runtime, action: list, query: Dict[str, list]
    ) -> Tuple[int, Any]:
        """Logic-analyzer captures for one testbed.

        ``capabilities`` and the token-addressed routes (including ``decode``)
        are ungated so a released token answers 404; ``arm`` goes through the
        allocation gate under the teardown lock.
        """
        sub = action[0]

        if sub == "capabilities":
            if method != "GET":
                return self._capability_error(405, "GET only", "method_not_allowed")
            return 200, runtime.host_capabilities(LA_FIXTURE)

        if sub == "arm":
            if method != "POST":
                return self._capability_error(405, "POST only", "method_not_allowed")
            body = self._read_body()
            return 200, runtime.host_call(LA_FIXTURE, lambda service: service.arm(body))

        if sub == "decode":
            if method != "POST":
                return self._capability_error(405, "POST only", "method_not_allowed")
            body = self._read_body()
            token = body.get("token")
            if not token:
                raise LogicAnalyzerBadRequest('"token" is required')
            stack = body.get("stack")
            return 200, runtime.host_service(LA_FIXTURE).decode(
                str(token), stack
            )

        if len(action) != 2:
            return self._capability_error(
                404, "No such la action", "not_found"
            )
        token, operation = action
        # Token routes skip the allocation gate: a token from a released run
        # must answer 404, and release empties the registry.
        service = runtime.host_service(LA_FIXTURE)

        if operation == "wait":
            if method != "GET":
                return self._capability_error(405, "GET only", "method_not_allowed")
            timeout = self._la_query_float(query, "timeout", 5.0)
            if timeout < 0:
                raise LogicAnalyzerBadRequest('"timeout" must not be negative')
            return 200, service.wait(token, timeout)

        if operation == "stop":
            if method != "POST":
                return self._capability_error(405, "POST only", "method_not_allowed")
            return 200, service.stop(token)

        if operation == "artifact":
            if method != "GET":
                return self._capability_error(405, "GET only", "method_not_allowed")
            name = (query.get("name") or ["sr"])[0]
            offset = self._la_query_int(query, "offset", 0)
            length = None
            if "length" in query:
                length = self._la_query_int(query, "length", 0)
                if length <= 0:
                    raise LogicAnalyzerBadRequest('"length" must be positive')
            result = service.read_artifact(token, name, offset, length)
            result["data"] = base64.b64encode(result["data"]).decode("ascii")
            return 200, result

        if operation == "close":
            if method != "POST":
                return self._capability_error(405, "POST only", "method_not_allowed")
            return 200, service.close_capture(token)

        return self._capability_error(
            404, f"No such la action: {operation}", "not_found"
        )

    def _required_query(self, query: Dict[str, list], key: str) -> str:
        values = query.get(key)
        if not values or not values[0].strip():
            raise LabAgentError(f'Query parameter "{key}" is required')
        return values[0]

    def _required_usb_query(self, query: Dict[str, list], key: str) -> str:
        try:
            return self._required_query(query, key)
        except LabAgentError as exc:
            raise UsbHostBadRequest(str(exc)) from exc

    def _usb_query_int(self, query: Dict[str, list], key: str, default: int) -> int:
        try:
            return self._query_int(query, key, default)
        except LabAgentError as exc:
            raise UsbHostBadRequest(str(exc)) from exc

    def _usb_query_float(
        self, query: Dict[str, list], key: str, default: float
    ) -> float:
        try:
            return self._query_float(query, key, default)
        except LabAgentError as exc:
            raise UsbHostBadRequest(str(exc)) from exc

    def _ppk2_query_int(
        self, query: Dict[str, list], key: str, default: int
    ) -> int:
        try:
            return self._query_int(query, key, default)
        except LabAgentError as exc:
            raise Ppk2BadRequest(str(exc)) from exc

    def _ppk2_query_float(
        self, query: Dict[str, list], key: str, default: float
    ) -> float:
        try:
            return self._query_float(query, key, default)
        except LabAgentError as exc:
            raise Ppk2BadRequest(str(exc)) from exc

    def _la_query_int(
        self, query: Dict[str, list], key: str, default: int
    ) -> int:
        try:
            return self._query_int(query, key, default)
        except LabAgentError as exc:
            raise LogicAnalyzerBadRequest(str(exc)) from exc

    def _la_query_float(
        self, query: Dict[str, list], key: str, default: float
    ) -> float:
        try:
            return self._query_float(query, key, default)
        except LabAgentError as exc:
            raise LogicAnalyzerBadRequest(str(exc)) from exc

    def _dispatch_console(
        self, method: str, runtime, testbed_id: str, action: str, query: Dict[str, list]
    ) -> Tuple[int, Any]:
        # One console for the DUT (plus any named ones its binding declares),
        # plus one per instrument fixture the allocation asked for. `stream`
        # names which; the default keeps every existing caller and URL unchanged.
        stream = (query.get("stream") or ["dut"])[0]
        if not stream:
            return 400, {"error": '"stream" must not be empty'}
        named_dut = stream.startswith("dut:")
        if named_dut and not stream[len("dut:"):]:
            return 400, {"error": '"stream" needs a console name after "dut:"'}
        # Anything that is neither "dut" nor "dut:<name>" names an instrument
        # fixture, which the allocation has to have declared.
        instrument = stream != "dut" and not named_dut

        # Every action below drives the board, so it runs under the same
        # operation lock as a flash and re-checks the debug lease there: a
        # leased board belongs to the debug client, and a request whose
        # allocation was released while it waited must not reach the port.
        requester = runtime.holder

        if action == "open":
            if method != "POST":
                return 405, {"error": "POST only"}
            with runtime.hardware_operation(requester):
                if instrument:
                    runtime.fixture_console_open(stream)
                else:
                    runtime.console_open(stream)
            return 200, {"console_open": True, "testbed_id": testbed_id, "stream": stream}

        if action == "close":
            if method != "POST":
                return 405, {"error": "POST only"}
            with runtime.hardware_operation(requester):
                if instrument:
                    runtime.fixture_console_close(stream)
                else:
                    runtime.console_close(stream)
            return 200, {"console_open": False, "testbed_id": testbed_id, "stream": stream}

        if action == "read":
            if method != "GET":
                return 405, {"error": "GET only"}
            cursor = self._query_int(query, "cursor", 0)
            timeout = self._query_float(query, "timeout", DEFAULT_READ_TIMEOUT)
            if timeout < 0:
                return 400, {"error": '"timeout" must not be negative'}
            timeout = min(timeout, MAX_READ_TIMEOUT)
            with runtime.hardware_operation(requester):
                if instrument:
                    data, new_cursor = runtime.fixture_console_read(
                        stream, cursor, timeout
                    )
                else:
                    data, new_cursor = runtime.console_read(cursor, timeout, stream)
            return 200, {"data": data, "cursor": new_cursor}

        if action == "write":
            if method != "POST":
                return 405, {"error": "POST only"}
            data = self._read_body().get("data")
            if data is None:
                return 400, {"error": '"data" is required'}
            with runtime.hardware_operation(requester):
                if instrument:
                    runtime.fixture_console_write(stream, str(data))
                else:
                    runtime.console_write(str(data), stream)
            return 200, {"written": len(str(data))}

        return 404, {"error": f"No such console action: {action}"}

    def _query_int(self, query: Dict[str, list], key: str, default: int) -> int:
        values = query.get(key)
        if not values:
            return default
        try:
            return int(values[0])
        except (TypeError, ValueError) as exc:
            raise LabAgentError(f'Query parameter "{key}" must be an integer') from exc

    def _required_query_int(self, query: Dict[str, list], key: str) -> int:
        """A query parameter that must be present, read as decimal or 0x-hex.

        Addresses are written in hex by every tool that shows one, so accepting
        ``0x2005a7c0`` is not a convenience -- it is the spelling a caller will
        reach for. Decimal is parsed as base 10 explicitly rather than with
        ``int(x, 0)``, which rejects a legal value such as ``length=0008``.
        """
        values = query.get(key)
        if not values or not values[0].strip():
            raise LabAgentError(f'Query parameter "{key}" is required')
        raw = values[0].strip()
        try:
            return _parse_int_text(raw)
        except (TypeError, ValueError) as exc:
            raise LabAgentError(
                f'Query parameter "{key}" must be an integer (decimal or 0x-hex)'
            ) from exc

    def _query_float(self, query: Dict[str, list], key: str, default: float) -> float:
        values = query.get(key)
        if not values:
            return default
        try:
            value = float(values[0])
        except (TypeError, ValueError, OverflowError) as exc:
            raise LabAgentError(f'Query parameter "{key}" must be a number') from exc
        # `float("nan")` parses without error but compares false against every
        # bound, so a negative check would pass it through to a console read.
        if not math.isfinite(value):
            raise LabAgentError(
                f'Query parameter "{key}" must be a finite number'
            )
        return value


class _Server(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, address, handler, manager, logger):
        self.manager = manager
        self.logger = logger
        super().__init__(address, handler)


class LabAgentServer:
    """Runs the control plane until stopped."""

    def __init__(
        self,
        manager: LabManager,
        logger: Optional[logging.Logger] = None,
    ) -> None:
        self.manager = manager
        self.logger = logger or logging.getLogger("lab.agent")
        settings = manager.config.settings
        self._server = _Server(
            (settings.host, settings.port), _Handler, manager, self.logger
        )
        self._thread: Optional[threading.Thread] = None
        #: Serializes the manager's shutdown so the serving thread and a
        #: caller's ``stop`` cannot both run it; the bench must be released
        #: exactly once, and whichever path runs last must still find it done.
        self._shutdown_lock = threading.Lock()
        self._shutdown_done = False

    @property
    def address(self) -> Tuple[str, int]:
        return self._server.server_address[0], self._server.server_address[1]

    @property
    def url(self) -> str:
        host, port = self.address
        return f"http://{host}:{port}"

    def _serve(self) -> None:
        """Serve until stopped, then release the bench exactly once.

        Shared by the foreground and the background entry points: whichever
        way the loop ends -- ``stop``, an exception, the process taking the
        server down -- the manager's shutdown runs, so a PPK2's port is closed
        rather than left to the OS when the process exits.
        """
        try:
            self._server.serve_forever()
        finally:
            self._shutdown_manager()

    def _shutdown_manager(self) -> None:
        """Run the manager's idempotent shutdown once, whichever path asks."""
        with self._shutdown_lock:
            if self._shutdown_done:
                return
            try:
                self.manager.shutdown()
            finally:
                self._shutdown_done = True

    def serve_forever(self) -> None:
        """Block, serving requests until :meth:`stop` is called."""
        self.logger.info(
            "Lab Agent serving %d testbed(s) on %s",
            len(self.manager.ids()),
            self.url,
        )
        self._serve()

    def start_background(self) -> None:
        """Serve on a daemon thread (used by tests and embedding)."""
        if self._thread is not None:
            return
        self._thread = threading.Thread(
            target=self._serve, name="lab-agent", daemon=True
        )
        self._thread.start()

    def stop(self) -> None:
        self._server.shutdown()
        self._server.server_close()
        if self._thread is not None:
            self._thread.join(timeout=5.0)
            self._thread = None
        # The serving thread's ``finally`` normally did this already. Running
        # it here too covers a stop that races the thread's exit, and is a
        # no-op when the shutdown has happened: the flag is under a lock.
        self._shutdown_manager()
