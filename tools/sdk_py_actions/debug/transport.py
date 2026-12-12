# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Lazy access to the shared hardware transports.

Every import of :mod:`lab_agent` happens inside a function. ``sdk.py`` treats a
builtin extension that fails to import as fatal for the whole CLI, and this
package is loaded on every ``sdk.py`` invocation whether or not the user asked
for ``debug``. Keeping the hardware layer out of import time means a broken
optional dependency can only break the command that needs it.
"""

from __future__ import annotations

from typing import Any
from typing import List
from typing import Optional


def open_serial(
    port: str,
    baud: int = 1000000,
    dtr: Optional[bool] = None,
    rts: Optional[bool] = None,
) -> Any:
    """Open ``port`` through the shared serial transport."""
    from lab_agent.transport.serial import SerialTransport

    return SerialTransport(port, baud=baud, dtr=dtr, rts=rts)


def serial_port_list() -> List[Any]:
    """Enumerate serial ports through the shared transport module."""
    from lab_agent.transport.serial import list_ports

    return list_ports()


def jlink_transport(
    device: str,
    jlink_exe: str,
    speed: int = 4000,
    interface: str = "SWD",
    serial: Optional[str] = None,
) -> Any:
    """Build a J-Link transport against one probe."""
    from lab_agent.transport.jlink import JLinkTransport

    return JLinkTransport(
        device=device,
        jlink_exe=jlink_exe,
        interface=interface,
        speed=speed,
        serial=serial,
    )


def resolve_jlink(explicit: Optional[str] = None) -> str:
    """Find the J-Link commander, or raise a CLI-facing error."""
    from lab_agent.transport.jlink import find_jlink

    from .errors import DebugError

    try:
        return find_jlink(explicit)
    except Exception as exc:  # ConfigError carries the actionable message
        raise DebugError(str(exc)) from exc


def list_emulators(jlink_exe: str) -> str:
    """Return the J-Link commander's attached-probe listing."""
    from lab_agent.transport.jlink import list_emulators as _list_emulators

    from .errors import DebugError

    try:
        return _list_emulators(jlink_exe)
    except Exception as exc:
        raise DebugError(tail(str(exc))) from exc


def tail(message: str, limit: int = 4000) -> str:
    """Keep the end of a long tool transcript, which is where the error is."""
    message = message.strip()
    if len(message) <= limit:
        return message
    return "..." + message[-limit:]
