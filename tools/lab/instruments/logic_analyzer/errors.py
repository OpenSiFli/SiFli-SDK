# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Exceptions raised by the Lab Agent's logic-analyzer capability.

Each class carries the ``code`` the HTTP layer puts in the error body and the
``status`` it answers with. The codes are the contract the SDK-side client
switches on; a backend must raise these classes rather than inventing its own.
"""

from __future__ import annotations

from typing import Any
from typing import Dict
from typing import Optional

from lab.agent.errors import LabAgentError


class LogicAnalyzerError(LabAgentError):
    """Base class for every failure of the ``logic_analyzer`` capability."""

    code = "logic_analyzer_error"
    status = 400

    def __init__(
        self, message: str, *, details: Optional[Dict[str, Any]] = None
    ) -> None:
        super().__init__(message)
        self.details: Dict[str, Any] = dict(details or {})


class LogicAnalyzerUnsupported(LogicAnalyzerError):
    """The agent has no sigrok backend, device or firmware."""

    code = "unsupported"
    status = 501


class LogicAnalyzerUnavailable(LogicAnalyzerError):
    """sigrok-cli or the device is not available for this capture."""

    code = "unavailable"
    status = 503


class LogicAnalyzerNotAllocated(LogicAnalyzerError):
    """The testbed must be allocated before its analyzer may be used."""

    code = "not_allocated"
    status = 409


class LogicAnalyzerFixtureNotRequested(LogicAnalyzerError):
    """This allocation did not ask for the ``logic_analyzer`` fixture."""

    code = "fixture_not_requested"
    status = 409


class LogicAnalyzerBusy(LogicAnalyzerError):
    """KingstVIS is running, or a capture is already armed."""

    code = "busy"
    status = 409


class LogicAnalyzerCapability(LogicAnalyzerError):
    """The request asks for a channel, rate, trigger or decoder it lacks."""

    code = "capability"
    status = 400


class LogicAnalyzerTimeout(LogicAnalyzerError):
    """The capture did not trigger or finish within the budget."""

    code = "timeout"
    status = 408


class LogicAnalyzerDecoderError(LogicAnalyzerError):
    """sigrok-cli rejected the decoder stack."""

    code = "decoder_error"
    status = 400


class LogicAnalyzerCaptureFailed(LogicAnalyzerError):
    """The capture process failed, or its artifacts are missing."""

    code = "capture_failed"
    status = 503


class LogicAnalyzerTokenNotFound(LogicAnalyzerError):
    """No capture session has this token (closed, or released)."""

    code = "token_not_found"
    status = 404


class LogicAnalyzerTooLarge(LogicAnalyzerError):
    """One artifact read exceeds the configured maximum."""

    code = "too_large"
    status = 413


class LogicAnalyzerBadRequest(LogicAnalyzerError):
    """A request body or route argument is structurally wrong."""

    code = "bad_request"
    status = 400
