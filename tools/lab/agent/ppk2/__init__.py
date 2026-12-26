# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""PPK2 supply and current-measurement capability.

The wire protocol, discovery and decoding live behind :class:`Ppk2Backend`; the
service above it owns the testbed-facing state (power, voltage, capture tokens,
artifacts) and never imports a device library. That boundary is what lets the
self-implemented backend be replaced by one built on ``ppk2-api`` without the
HTTP contract, the runner client or a single test changing.

``create_service`` is the only entry point the testbed runtime uses. A testbed
whose binding does not wire ``ppk2`` still gets a service, so its routes answer
a protocol error instead of failing with an attribute error.
"""

from __future__ import annotations

from .base import PPK2_FIXTURE
from .base import SAMPLE_BYTES
from .base import SAMPLE_RATE_HZ
from .base import SOURCE_MAX_MV
from .base import SOURCE_MIN_MV
from .base import Capture
from .base import Ppk2Backend
from .base import Ppk2Options
from .base import parse_ppk2_options
from .base import ppk2_connection
from .base import ppk2_declared_ports
from .errors import Ppk2BadRequest
from .errors import Ppk2Busy
from .errors import Ppk2Capability
from .errors import Ppk2CaptureFailed
from .errors import Ppk2Error
from .errors import Ppk2FixtureNotRequested
from .errors import Ppk2NotAllocated
from .errors import Ppk2Timeout
from .errors import Ppk2TokenNotFound
from .errors import Ppk2TooLarge
from .errors import Ppk2Unavailable
from .errors import Ppk2Unsupported
from .errors import Ppk2WriteFailed
from .null import UnsupportedPpk2
from .service import Ppk2Measurement
from .service import Ppk2Service
from .service import create_service
from .service import summarize

__all__ = [
    "PPK2_FIXTURE",
    "SAMPLE_BYTES",
    "SAMPLE_RATE_HZ",
    "SOURCE_MAX_MV",
    "SOURCE_MIN_MV",
    "Capture",
    "Ppk2Backend",
    "Ppk2Options",
    "parse_ppk2_options",
    "ppk2_connection",
    "ppk2_declared_ports",
    "Ppk2Error",
    "Ppk2Unsupported",
    "Ppk2Unavailable",
    "Ppk2WriteFailed",
    "Ppk2NotAllocated",
    "Ppk2FixtureNotRequested",
    "Ppk2Busy",
    "Ppk2Capability",
    "Ppk2Timeout",
    "Ppk2CaptureFailed",
    "Ppk2TokenNotFound",
    "Ppk2TooLarge",
    "Ppk2BadRequest",
    "UnsupportedPpk2",
    "Ppk2Measurement",
    "Ppk2Service",
    "create_service",
    "summarize",
]
