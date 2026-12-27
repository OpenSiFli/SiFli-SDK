# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""The backend used when the logic analyzer is not available.

``capabilities`` must answer 200 with ``supported: false`` -- that is how a
suite tells "this bench has no analyzer" from "this bench cannot be reached" --
and every other call must fail loudly instead of pretending a capture ran.
"""

from __future__ import annotations

from typing import Any
from typing import Dict

from .errors import LogicAnalyzerUnsupported


class UnsupportedLogicAnalyzer:
    """A backend that reports itself unsupported and refuses all actions."""

    name = "null"
    supported = False

    def __init__(self, reason: str = "") -> None:
        self.reason = reason or "logic-analyzer support is not available"

    def capabilities(self) -> Dict[str, Any]:
        return {
            "supported": False,
            "reason": self.reason,
            "driver": None,
            "devices": [],
            "firmware": {"ok": False, "search_paths": [], "files": []},
            "channels": [],
            "max_samplerate": None,
            "trigger_modes": list(("edge", "level")),
            "kingstvis_running": False,
        }

    def start(self, request, directory):
        raise LogicAnalyzerUnsupported(self.reason)

    def poll(self, handle):
        raise LogicAnalyzerUnsupported(self.reason)

    def stop(self, handle):
        raise LogicAnalyzerUnsupported(self.reason)

    def derive(self, handle):
        raise LogicAnalyzerUnsupported(self.reason)

    def decode(self, handle, stack):
        raise LogicAnalyzerUnsupported(self.reason)

    def close(self, handle):
        return
