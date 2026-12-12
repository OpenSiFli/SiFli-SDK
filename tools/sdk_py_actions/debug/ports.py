# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Serial-port enumeration and the ``--open-check`` probe."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any
from typing import Callable
from typing import Iterable
from typing import List
from typing import Optional

from .errors import DebugError


@dataclass(frozen=True)
class PortInfo:
    """One serial port as the operating system reports it."""

    device: str
    description: str
    hwid: str


@dataclass(frozen=True)
class OpenCheck:
    """The result of opening and closing one port."""

    device: str
    ok: bool
    error: Optional[str] = None


def describe_ports(
    port_source: Optional[Callable[[], Iterable[Any]]] = None,
) -> List[PortInfo]:
    """List the machine's serial ports.

    ``port_source`` exists so a test can supply entries without pyserial; the
    production default is the shared transport's ``list_ports``.
    """
    if port_source is None:
        from .transport import serial_port_list

        port_source = serial_port_list

    try:
        entries = port_source()
    except Exception as exc:
        raise DebugError(f"cannot enumerate serial ports: {exc}") from exc

    ports: List[PortInfo] = []
    for entry in entries:
        ports.append(
            PortInfo(
                device=str(getattr(entry, "device", entry)),
                description=str(getattr(entry, "description", "") or ""),
                hwid=str(getattr(entry, "hwid", "") or ""),
            )
        )
    return ports


def check_ports_open(
    devices: Iterable[str],
    baud: int = 1000000,
    transport_factory: Optional[Callable[..., Any]] = None,
) -> List[OpenCheck]:
    """Open and close every port, reporting failures without stopping.

    A busy port is the most common lab problem, and one busy port must not hide
    what the other ports would say -- that is the whole point of running this
    over the whole list rather than one port per invocation.
    """
    if transport_factory is None:
        from .transport import open_serial

        transport_factory = open_serial

    results: List[OpenCheck] = []
    for device in devices:
        transport = None
        try:
            transport = transport_factory(device, baud=baud)
            transport.open()
        except Exception as exc:
            results.append(OpenCheck(str(device), False, _reason(exc)))
            try:
                if transport is not None:
                    transport.close()
            except Exception:
                pass
            continue

        try:
            transport.close()
        except Exception as exc:
            results.append(OpenCheck(str(device), False, f"close failed: {exc}"))
            continue
        results.append(OpenCheck(str(device), True))
    return results


def _reason(error: BaseException) -> str:
    message = str(error).strip()
    return message or error.__class__.__name__
