# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Exceptions raised by the Lab Agent's PPK2 capability.

Each class carries the ``code`` the HTTP layer puts in the error body and the
``status`` it answers with. The codes are the contract the SDK-side client
switches on, so a backend adapter must raise these classes rather than inventing
its own: the service and the route layer do not know which backend is in use.
"""

from __future__ import annotations

from typing import Any
from typing import Dict
from typing import Optional

from lab.agent.errors import LabAgentError


class Ppk2Error(LabAgentError):
    """Base class for every failure of the ``ppk2`` capability."""

    code = "ppk2_error"
    status = 400

    def __init__(
        self, message: str, *, details: Optional[Dict[str, Any]] = None
    ) -> None:
        super().__init__(message)
        self.details: Dict[str, Any] = dict(details or {})


class Ppk2Unsupported(Ppk2Error):
    """The agent has no PPK2 backend (null, or pyserial is missing)."""

    code = "ppk2_unsupported"
    status = 501


class Ppk2Unavailable(Ppk2Error):
    """No PPK2 answers, or its metadata/calibration cannot be read."""

    code = "unavailable"
    status = 503


class Ppk2WriteFailed(Ppk2Error):
    """A command which timed out or wrote fewer bytes than requested.

    The port is still open: a timed-out or short write says the device did not
    accept the command, not that the link is gone. The handle is kept so a
    later command (or teardown) can retry on it.
    """

    code = "write_failed"
    status = 503


class Ppk2NotAllocated(Ppk2Error):
    """The testbed must be allocated before its supply may be driven."""

    code = "not_allocated"
    status = 409


class Ppk2FixtureNotRequested(Ppk2Error):
    """This allocation did not ask for the ``ppk2`` fixture."""

    code = "fixture_not_requested"
    status = 409


class Ppk2Busy(Ppk2Error):
    """A capture is running, or another testbed already holds the device."""

    code = "busy"
    status = 409


class Ppk2Capability(Ppk2Error):
    """The request asks for something this PPK2 cannot do."""

    code = "capability"
    status = 400


class Ppk2Timeout(Ppk2Error):
    """The capture did not reach a terminal state within the budget."""

    code = "timeout"
    status = 408


class Ppk2CaptureFailed(Ppk2Error):
    """Samples were dropped, or decoding them failed.

    ``link_lost`` distinguishes "the capture is bad" from "the connection is
    gone": the service closes a lost handle before reporting the failure, so
    the next claim reopens it instead of failing on the same dead port.
    """

    code = "capture_failed"
    status = 503

    def __init__(
        self,
        message: str,
        *,
        details: Optional[Dict[str, Any]] = None,
        link_lost: bool = False,
    ) -> None:
        super().__init__(message, details=details)
        self.link_lost = bool(link_lost)


class Ppk2TokenNotFound(Ppk2Error):
    """No capture session has this token (closed, or released)."""

    code = "token_not_found"
    status = 404


class Ppk2TooLarge(Ppk2Error):
    """One artifact read exceeds the configured maximum."""

    code = "too_large"
    status = 413


class Ppk2BadRequest(Ppk2Error):
    """A request body or route argument is structurally wrong."""

    code = "bad_request"
    status = 400
