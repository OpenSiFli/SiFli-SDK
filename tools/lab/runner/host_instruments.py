# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""The testbed-level host capabilities a suite can ask for by fixture name.

``usb_host``, ``ppk2`` and ``logic_analyzer`` are not instruments: they have no
console and no line protocol, and the runner reaches them through an agent
route rather than through a second board. What they share is everything the
pytest plugin has to do -- resolve the declared fixture, refuse a parameter or a
second declaration, open the client, require its backend, close it at the end of
the session -- so that part lives once, and this table says which client and
which error family each name means.

Adding a capability with a new client is a row here plus its own module: the
plugin, the agent and the reserved-name rule all read this table.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict

from lab.instruments.logic_analyzer.client import LogicAnalyzer
from lab.instruments.logic_analyzer.client import LogicAnalyzerError
from lab.instruments.logic_analyzer.client import LogicAnalyzerUnavailable
from lab.instruments.ppk2.client import Ppk2
from lab.instruments.ppk2.client import Ppk2Error
from lab.instruments.ppk2.client import Ppk2Unavailable
from .usb_host import UsbHost
from .usb_host import UsbHostError
from .usb_host import UsbHostUnavailable

__all__ = [
    "HOST_FIXTURE_NAMES",
    "HOST_INSTRUMENTS",
    "HostInstrument",
]


@dataclass(frozen=True)
class HostInstrument:
    """One host capability, as the pytest plugin sees it."""

    #: The fixture name a testcase declares on this board, e.g. ``"ppk2"``.
    name: str
    #: The client the fixture yields.
    client: type
    #: Raised when the bench cannot offer the capability at all.
    unavailable: type
    #: Base error for a capability that is there but refused this request.
    error: type
    #: How error messages name it, e.g. ``"logic analyzer"``.
    view: str
    #: The fixture's docstring.
    doc: str


HOST_INSTRUMENTS: Dict[str, HostInstrument] = {
    entry.name: entry
    for entry in (
        HostInstrument(
            "usb_host",
            UsbHost,
            UsbHostUnavailable,
            UsbHostError,
            "USB",
            """The host-side USB view of this bench.

    Deliberately raises rather than skips in every "not available" case -- the
    case did not declare the fixture, the binding does not offer it, the
    agent's backend cannot observe USB, or the agent predates the routes. The
    framework records pytest's exit code as the verdict, so a skip here would
    be a false pass; the global fix for that is a TODO, and this fixture does
    not wait for it (see ``docs/design/usb-host-observation.md``).
    """,
        ),
        HostInstrument(
            "ppk2",
            Ppk2,
            Ppk2Unavailable,
            Ppk2Error,
            "PPK2",
            """The PPK2 supply and current-measurement view of this bench.

    Same contract as ``usb_host``: the fixture raises, never skips, and a case
    that did not declare ``fixture: ppk2`` is a mistake rather than a reason to
    drop the test. Supplying the board is not this fixture's job -- the agent
    powers the DUT on at allocation, so console and unity runs need no
    declaration either.
    """,
        ),
        HostInstrument(
            "logic_analyzer",
            LogicAnalyzer,
            LogicAnalyzerUnavailable,
            LogicAnalyzerError,
            "logic analyzer",
            """The logic-analyzer view of this bench.

    Same contract as ``usb_host`` and ``ppk2``: the fixture raises, never
    skips, and the declaration must be plain ``fixture: logic_analyzer`` --
    channels, rate and trigger belong to the test, not to the binding's name.
    """,
        ),
    )
}

#: The fixture names this package installs itself. A registered instrument may
#: not take one over: the fixture would be silently replaced, and the test that
#: asked for the host capability would get a hardware peer instead.
HOST_FIXTURE_NAMES = frozenset(HOST_INSTRUMENTS)
