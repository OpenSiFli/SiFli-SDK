# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Process-wide reservation of serial ports held by PPK2 fixtures.

A PPK2's two CDC interfaces are not visible to other capabilities until the
device has been enumerated, and an ``auto`` port does not exist until a claim
has opened the device; a sibling testbed's ``usb_host`` must nevertheless never
open either interface. The registry is the one place every capability checks:
static entries come from an explicit binding port, dynamic entries from the
ports a claim actually resolved.

Dynamic entries are keyed by their owner, so a re-plugged device whose ports
change replaces the old set instead of leaving stale ports reserved forever.

Reserving and opening a port are one decision, not two: a check that passes and
an open that happens after it can be separated by the other capability's open.
:func:`arbitration` is the lock both sides hold across that pair, and
:func:`open_ports` is the table of ports a ``usb_host`` session currently holds,
so a claim can refuse a device whose interface is already in use rather than
letting the OS fail the open with a message the test cannot read.
"""

from __future__ import annotations

import os
import threading
from typing import Dict
from typing import Iterable
from typing import Tuple

_LOCK = threading.Lock()
_STATIC: Dict[str, Tuple[str, ...]] = {}
_DYNAMIC: Dict[str, Tuple[str, ...]] = {}
#: Ports currently open in a ``usb_host`` serial session, by normalized name.
_OPEN: Dict[str, int] = {}

#: Serializes "check the reservation and open the port" across every
#: capability in the process. Re-entrant because a caller may take it once for
#: a decision and again while registering the result (a service that opens a
#: device through a helper that also asks).
_ARBITRATION = threading.RLock()


def arbitration() -> threading.RLock:
    """The process-wide lock held across checking a port and opening it.

    Both sides of a port conflict take it for the whole decision -- usb_host
    from its forbidden/reserved checks through ``sessions.open``, a PPK2 claim
    from its busy check through ``backend.open`` and the reservation that
    follows -- so neither can register a port after the other has already
    opened it.
    """
    return _ARBITRATION


def normalize_port(port: str) -> str:
    r"""A port name in the form comparisons use.

    Matches the ownership rules of the PPK2 service and serial link: Windows
    strips the ``\\.\`` device-path prefix and treats COM names
    case-insensitively, everything else compares exactly.
    """
    text = str(port).strip()
    if os.name == "nt":
        if text.startswith("\\\\.\\"):
            text = text[4:]
        return text.upper()
    return text


def _normalize_ports(ports: Iterable[str]) -> Tuple[str, ...]:
    result = []
    seen = set()
    for port in ports or ():
        if not port:
            continue
        key = normalize_port(port)
        if not key or key in seen:
            continue
        seen.add(key)
        result.append(key)
    return tuple(result)


def declare(source_id: str, ports: Iterable[str]) -> None:
    """Register ports written explicitly in ``source_id``'s binding."""
    key = str(source_id)
    normalized = _normalize_ports(ports)
    with _LOCK:
        _STATIC[key] = normalized


def reserve(source_id: str, ports: Iterable[str]) -> None:
    """Register ports discovered for ``source_id``, replacing its old set."""
    key = str(source_id)
    normalized = _normalize_ports(ports)
    with _LOCK:
        _DYNAMIC[key] = normalized


def clear(source_id: str) -> None:
    """Drop both the static and the dynamic reservation of ``source_id``."""
    key = str(source_id)
    with _LOCK:
        _STATIC.pop(key, None)
        _DYNAMIC.pop(key, None)


def reserved() -> Tuple[str, ...]:
    """Every reserved port, static and dynamic, in stable order."""
    with _LOCK:
        ports = []
        seen = set()
        for table in (_STATIC, _DYNAMIC):
            for values in table.values():
                for port in values:
                    if port not in seen:
                        seen.add(port)
                        ports.append(port)
        return tuple(ports)


def mark_open(port: str) -> None:
    """Record that a ``usb_host`` session now holds ``port``.

    Counted rather than flagged: two services on one machine cannot really open
    the same port, but a close in one must not hide an open still held by the
    other if the OS ever allows it.
    """
    key = normalize_port(port)
    if not key:
        return
    with _LOCK:
        _OPEN[key] = _OPEN.get(key, 0) + 1


def mark_closed(port: str) -> None:
    """Forget one session on ``port``; a port with none left is no longer open."""
    key = normalize_port(port)
    if not key:
        return
    with _LOCK:
        count = _OPEN.get(key, 0)
        if count <= 1:
            _OPEN.pop(key, None)
        else:
            _OPEN[key] = count - 1


def open_ports() -> Tuple[str, ...]:
    """Ports a ``usb_host`` session currently holds, in stable order."""
    with _LOCK:
        return tuple(_OPEN)


def reset() -> None:
    """Forget every reservation and open session. For tests that need isolation."""
    with _LOCK:
        _STATIC.clear()
        _DYNAMIC.clear()
        _OPEN.clear()


__all__ = [
    "arbitration",
    "clear",
    "declare",
    "mark_closed",
    "mark_open",
    "normalize_port",
    "open_ports",
    "reset",
    "reserve",
    "reserved",
]
