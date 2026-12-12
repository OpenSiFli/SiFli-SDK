# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""HTTP client for a Lab Agent's debug routes.

Deliberately small and self-contained: :mod:`sdk_test.agent_client` is the
test-framework client and has no methods for ``/debug/*`` (the routes were added
after it, and it must not grow a second, half-supported surface). This client
speaks only the debug protocol, so the CLI's remote backend has one place to
look.

Every request's HTTP status is kept on the exception. ``409`` is the agent
refusing a lease (the holder and the remaining time are in its message),
``403`` is a policy refusal, and a ``404`` on a route the agent does not
know means it predates these routes; a ``404`` from a known route keeps the
agent's own message (for example, a console name this bench does not have).
The CLI turns each into a message rather than a stack trace.
"""

from __future__ import annotations

import json
import urllib.error
import urllib.request
from typing import Any
from typing import Dict
from typing import List
from typing import Optional

from .errors import DebugError

DEFAULT_TIMEOUT = 60.0


class AgentError(DebugError):
    """A debug request the agent answered with a non-2xx status."""

    def __init__(
        self,
        message: str,
        status: Optional[int] = None,
        code: Optional[str] = None,
        details: Any = None,
    ) -> None:
        super().__init__(message)
        self.status = status
        self.code = code
        self.details = details


class AgentDebugClient:
    """Talks to one Lab Agent, debug routes only."""

    def __init__(self, base_url: str, timeout: float = DEFAULT_TIMEOUT) -> None:
        self.base_url = str(base_url).rstrip("/")
        self.timeout = timeout

    # -- plumbing ------------------------------------------------------------

    def _request(
        self,
        method: str,
        path: str,
        body: Optional[dict] = None,
        timeout: Optional[float] = None,
    ) -> Dict[str, Any]:
        data = None
        if body is not None:
            data = json.dumps(body).encode("utf-8")

        request = urllib.request.Request(self.base_url + path, data=data, method=method)
        if data is not None:
            request.add_header("Content-Type", "application/json")

        try:
            with urllib.request.urlopen(
                request, timeout=timeout or self.timeout
            ) as response:
                raw = response.read()
        except urllib.error.HTTPError as error:
            detail = ""
            code: Optional[str] = None
            details: Any = None
            try:
                payload = json.loads(error.read() or b"{}")
            except (ValueError, OSError):
                payload = {}
            if isinstance(payload, dict):
                reported = payload.get("error")
                if reported:
                    detail = str(reported)
                reported_code = payload.get("code")
                if isinstance(reported_code, str) and reported_code:
                    code = reported_code
                details = payload.get("details")
            if not detail:
                detail = str(error.reason or "")

            if error.code == 404 and path.startswith("/debug/"):
                # The agent answers 404 in three shapes here. A revision with
                # no /debug/* routes at all falls through its dispatcher with
                # "No such route: /debug/..."; a newer agent with an unknown
                # sub-route says "No such debug route" or serves the route
                # table. A known route answers 404 for a missing testbed or
                # console with only its own message. Only the first three mean
                # the agent is too old -- the last is an answer the caller
                # asked for.
                if isinstance(payload, dict) and (
                    "routes" in payload
                    or "No such debug route" in detail
                    or "No such route:" in detail
                ):
                    detail = (
                        "this Lab Agent does not support the debug routes; "
                        f"restart it from a revision that has /debug/* ({detail})"
                    )
            raise AgentError(
                f"{method} {path} failed ({error.code}): {detail}",
                status=error.code,
                code=code,
                details=details,
            ) from error
        except urllib.error.URLError as error:
            raise AgentError(
                f"Cannot reach the Lab Agent at {self.base_url}: {error.reason}. "
                "Start it with `python tools/lab_agent/runner.py --config <file>`."
            ) from error
        except OSError as error:
            raise AgentError(f"{method} {path} failed: {error}") from error

        if not raw:
            return {}
        try:
            payload = json.loads(raw.decode("utf-8"))
        except (UnicodeDecodeError, ValueError) as error:
            raise AgentError(
                f"The Lab Agent returned a non-JSON response to {method} {path}"
            ) from error
        if not isinstance(payload, dict):
            raise AgentError(
                f"The Lab Agent returned {type(payload).__name__} instead of an "
                f"object for {method} {path}"
            )
        return payload

    # -- routes --------------------------------------------------------------

    def testbeds(self) -> List[Dict[str, Any]]:
        payload = self._request("GET", "/testbeds")
        entries = payload.get("testbeds")
        if not isinstance(entries, list):
            raise AgentError(
                "The Lab Agent's GET /testbeds response has no \"testbeds\" "
                "list; it is incomplete, or this URL is not a Lab Agent"
            )
        return [entry for entry in entries if isinstance(entry, dict)]

    def debug_ports(self) -> List[Dict[str, Any]]:
        payload = self._request("GET", "/debug/ports")
        entries = payload.get("ports")
        if not isinstance(entries, list):
            raise AgentError(
                "The Lab Agent's GET /debug/ports response has no \"ports\" list"
            )
        return [entry for entry in entries if isinstance(entry, dict)]

    def lease(self, testbed: str, holder: str, ttl: int) -> Dict[str, Any]:
        return self._request(
            "POST",
            "/debug/lease",
            {"testbed": testbed, "holder": holder, "ttl_seconds": int(ttl)},
        )

    def renew(self, testbed: str, holder: str, ttl: int) -> Dict[str, Any]:
        return self._request(
            "POST",
            "/debug/renew",
            {"testbed": testbed, "holder": holder, "ttl_seconds": int(ttl)},
        )

    def release(self, testbed: str, holder: str) -> Dict[str, Any]:
        return self._request(
            "POST",
            "/debug/release",
            {"testbed": testbed, "holder": holder},
        )

    def open_check(self, testbed: str, holder: str) -> Dict[str, Any]:
        return self._request(
            "POST",
            "/debug/open-check",
            {"testbed": testbed, "holder": holder},
        )

    def console(
        self,
        testbed: str,
        console: str,
        holder: str,
        action: str,
        *,
        cursor: Optional[int] = None,
        timeout: Optional[float] = None,
        data: Optional[str] = None,
    ) -> Dict[str, Any]:
        body: Dict[str, Any] = {
            "testbed": testbed,
            "console": console,
            "holder": holder,
            "action": action,
        }
        if cursor is not None:
            body["cursor"] = int(cursor)
        if timeout is not None:
            body["timeout"] = float(timeout)
        if data is not None:
            body["data"] = data

        # A read blocks for `timeout` inside the agent; the socket deadline has
        # to outlast it or every quiet read would look like a dead agent.
        socket_timeout = max(self.timeout, float(timeout or 0.0) + 10.0)
        return self._request(
            "POST", "/debug/console", body, timeout=socket_timeout
        )

    def probe(self, action: str, **fields: Any) -> Dict[str, Any]:
        body: Dict[str, Any] = {"action": action}
        body.update({key: value for key, value in fields.items() if value is not None})
        return self._request("POST", "/debug/probe", body)
