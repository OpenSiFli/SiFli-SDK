# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Logic-analyzer capability for automated tests.

The analyzer is a testbed-level connection, like ``usb_host``: the Lab Agent
owns the device, runs sigrok-cli on its own machine and serves captures over
``/testbed/{id}/la/*``. A pytest suite names only ``logic_analyzer`` and never
starts sigrok-cli itself, so the runner and the bench may be different
machines.

``create_service`` is the one entry point the testbed runtime uses. A testbed
whose binding does not wire ``logic_analyzer`` still gets a service, so its
routes answer a protocol error instead of a missing attribute.
"""

from __future__ import annotations

from .base import ArmRequest
from .base import DecoderSpec
from .base import LA_FIXTURE
from .base import LaOptions
from .base import LogicAnalyzerBackend
from .base import MAX_ANNOTATIONS
from .base import la_connection
from .base import parse_arm_request
from .base import parse_decoder_stack
from .base import parse_la_options
from .errors import LogicAnalyzerBadRequest
from .errors import LogicAnalyzerBusy
from .errors import LogicAnalyzerCapability
from .errors import LogicAnalyzerCaptureFailed
from .errors import LogicAnalyzerDecoderError
from .errors import LogicAnalyzerError
from .errors import LogicAnalyzerFixtureNotRequested
from .errors import LogicAnalyzerNotAllocated
from .errors import LogicAnalyzerTimeout
from .errors import LogicAnalyzerTokenNotFound
from .errors import LogicAnalyzerTooLarge
from .errors import LogicAnalyzerUnavailable
from .errors import LogicAnalyzerUnsupported
from .null import UnsupportedLogicAnalyzer
from .service import CaptureSession
from .service import LogicAnalyzerService
from .service import create_service

__all__ = [
    "ArmRequest",
    "CaptureSession",
    "DecoderSpec",
    "LA_FIXTURE",
    "LaOptions",
    "LogicAnalyzerBackend",
    "LogicAnalyzerService",
    "MAX_ANNOTATIONS",
    "la_connection",
    "parse_arm_request",
    "parse_decoder_stack",
    "parse_la_options",
    "LogicAnalyzerBadRequest",
    "LogicAnalyzerBusy",
    "LogicAnalyzerCapability",
    "LogicAnalyzerCaptureFailed",
    "LogicAnalyzerDecoderError",
    "LogicAnalyzerError",
    "LogicAnalyzerFixtureNotRequested",
    "LogicAnalyzerNotAllocated",
    "LogicAnalyzerTimeout",
    "LogicAnalyzerTokenNotFound",
    "LogicAnalyzerTooLarge",
    "LogicAnalyzerUnavailable",
    "LogicAnalyzerUnsupported",
    "UnsupportedLogicAnalyzer",
    "create_service",
]
