# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Shared fixture-name constants without importing ``lab.runner`` or ``lab.agent``."""

from __future__ import annotations

#: Fixture names installed by ``lab.runner.host_instruments``. Registered peer
#: instruments may not shadow these names.
HOST_FIXTURE_NAMES = frozenset({"usb_host", "ppk2", "logic_analyzer"})

__all__ = ["HOST_FIXTURE_NAMES"]
