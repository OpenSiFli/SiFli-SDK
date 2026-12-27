# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""The backend used when PPK2 support is not available.

Two situations land here: a lab that asked for ``backend: null`` to keep tests
hermetic, and a machine without pyserial. ``capabilities`` must answer 200 with
``supported: false`` -- that is how a suite tells "this bench has no PPK2" from
"this bench cannot be reached" -- and every other call must fail loudly instead
of pretending the supply is off.
"""

from __future__ import annotations

from typing import Any
from typing import Dict
from typing import Optional
from typing import Tuple

from .base import Capture
from .errors import Ppk2Unsupported


class UnsupportedPpk2:
    """A backend that reports itself unsupported and refuses all actions."""

    name = "null"
    supported = False

    def __init__(self, reason: str = "") -> None:
        self.reason = reason or "PPK2 support is not available on this agent"

    def capabilities(self) -> Dict[str, Any]:
        return {
            "supported": False,
            "reason": self.reason,
            "backend": self.name,
            "port": None,
            "ports": [],
            "digital_channels": 0,
        }

    def open(self) -> None:
        raise Ppk2Unsupported(self.reason)

    def close(self) -> None:
        return

    def power_on(self) -> None:
        raise Ppk2Unsupported(self.reason)

    def power_off(self) -> None:
        raise Ppk2Unsupported(self.reason)

    def set_voltage(self, voltage_mv: int) -> int:
        raise Ppk2Unsupported(self.reason)

    def start_capture(self, limit_s: Optional[float] = None) -> None:
        raise Ppk2Unsupported(self.reason)

    def sampling_started(self) -> Optional[float]:
        raise Ppk2Unsupported(self.reason)

    def wait_for_sampling(self, timeout: float) -> Optional[float]:
        return None

    def attempted_ports(self) -> Tuple[str, ...]:
        return ()

    def stop_capture(self) -> Capture:
        raise Ppk2Unsupported(self.reason)
