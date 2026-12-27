# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""The host-side capabilities a testbed exposes, and how they are wired.

``usb_host``, ``ppk2`` and ``logic_analyzer`` are structurally the same thing:
a connection on the testbed, a service built on first use, a gate that keeps a
run from driving hardware it never declared, and a set of lifecycle hooks. The
differences are a handful of names -- the fixture, the exception pair, which
method powers up and which closes -- so they live in one table here rather
than in three copies of the same method cluster in :mod:`lab.agent.testbed`.

The table holds *wiring facts only*. What a capability does with the hardware
stays in its own module: the USB enumeration and serial sessions, the PPK2
supply and capture, the analyzer's arm and decode.

The one cross-capability dependency is a PPK2's serial ports: ``usb_host``
must never open them. It is not expressed here, because the ports only exist
once a claim has resolved them -- the process-wide
:mod:`lab.instruments.ppk2.registry` holds them by owner, and both capabilities take
its arbitration lock around checking and opening a port. A :attr:`HostCapability.
prepare` hook still exists as a generic seam, and it runs with no capability
lock held, so it may read another capability's state without a second lock
order.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any
from typing import Callable
from typing import Optional
from typing import Tuple

from lab.instruments.logic_analyzer import create_service as create_la_service
from lab.instruments.logic_analyzer.base import LA_FIXTURE
from lab.instruments.logic_analyzer.base import parse_la_options
from lab.instruments.logic_analyzer.errors import LogicAnalyzerFixtureNotRequested
from lab.instruments.logic_analyzer.errors import LogicAnalyzerNotAllocated
from lab.instruments.ppk2 import create_service as create_ppk2_service
from lab.instruments.ppk2.base import PPK2_FIXTURE
from lab.instruments.ppk2.base import parse_ppk2_options
from lab.instruments.ppk2.errors import Ppk2FixtureNotRequested
from lab.instruments.ppk2.errors import Ppk2NotAllocated
from .usb_host import create_service as create_usb_service
from .usb_host.base import USB_HOST_FIXTURE
from .usb_host.base import parse_usb_options
from .usb_host.errors import UsbHostFixtureNotRequested
from .usb_host.errors import UsbHostNotAllocated

__all__ = [
    "HOST_CAPABILITIES",
    "HOST_CAPABILITY_BY_NAME",
    "HostCapability",
    "LIFECYCLE_METHODS",
]


#: The service methods a table entry may name. A misspelt hook would otherwise
#: only fail on the first route that needs it, so entries are checked here,
#: when the table is built.
LIFECYCLE_METHODS = frozenset({"claim", "close_all", "release_claim", "shutdown"})


@dataclass(frozen=True)
class HostCapability:
    """One host-side capability, as far as the testbed runtime is concerned."""

    #: The fixture name a binding and a testcase use, e.g. ``"logic_analyzer"``.
    name: str
    #: Builds the service for one testbed from its binding entry.
    create_service: Callable[[Any], Any]
    #: Raised when the testbed is not allocated.
    not_allocated: type
    #: Raised when the binding or the allocation did not declare the fixture.
    not_requested: type
    #: Service method that brings the capability up for a new allocation.
    on_allocate: Optional[str] = None
    #: Service method called when the claim ends.
    on_release: Optional[str] = None
    #: Service method called when the agent process stops.
    on_shutdown: Optional[str] = None
    #: ``(runtime, service)`` hook run when the service is built.
    prepare: Optional[Callable[[Any, Any], None]] = None
    #: Stage of :meth:`TestBedRuntime._teardown` the release hook belongs to:
    #: 0 closes what *this claim* opened, before the fixture drivers are torn
    #: down; 1 drops power and stops captures, after them.
    teardown_phase: int = 0
    #: Name of the block this capability owns on its binding connection, e.g.
    #: ``"ppk2"``. Configuration validation reads it from here rather than from
    #: a table of its own, so a new capability is validated with no second edit.
    option_key: Optional[str] = None
    #: ``(value, where=...) -> options`` validator for :attr:`option_key`.
    parse_options: Optional[Callable[..., Any]] = None

    def __post_init__(self) -> None:
        for hook in ("on_allocate", "on_release", "on_shutdown"):
            method = getattr(self, hook)
            if method is not None and method not in LIFECYCLE_METHODS:
                raise ValueError(
                    f'host capability "{self.name}": {hook}={method!r} is not '
                    f"one of {sorted(LIFECYCLE_METHODS)}"
                )
        if self.teardown_phase not in (0, 1):
            raise ValueError(
                f'host capability "{self.name}": teardown_phase must be 0 or 1, '
                f"got {self.teardown_phase!r}"
            )
        # Half an option entry would silently skip the block, and half a
        # connection's options would be accepted without being parsed. Both
        # are mistakes in the table, so they are refused when it is built.
        if (self.option_key is None) != (self.parse_options is None):
            raise ValueError(
                f'host capability "{self.name}": option_key and parse_options '
                "must be given together"
            )
        if self.option_key is not None and not self.option_key.isidentifier():
            raise ValueError(
                f'host capability "{self.name}": option_key '
                f"{self.option_key!r} is not a mapping key"
            )


def connection_options() -> Tuple[Tuple[str, str, Callable[..., Any]], ...]:
    """``(fixture, option key, parser)`` for every capability that owns a block.

    The shape the configuration loader consumes, derived from the table so the
    two cannot disagree about which fixture owns which block.
    """
    return tuple(
        (entry.name, entry.option_key, entry.parse_options)
        for entry in HOST_CAPABILITIES
        if entry.option_key is not None
    )


HOST_CAPABILITIES = (
    # Phase 0: a serial session belongs to the claim that opened it, so it is
    # closed before the fixture drivers go down rather than with the power.
    HostCapability(
        USB_HOST_FIXTURE,
        create_usb_service,
        UsbHostNotAllocated,
        UsbHostFixtureNotRequested,
        on_release="close_all",
        teardown_phase=0,
        option_key="usb",
        parse_options=parse_usb_options,
    ),
    # Phase 1, before the analyzer: the DUT loses power last of the two, and
    # the port stays open across allocations so the device does not re-enumerate.
    HostCapability(
        PPK2_FIXTURE,
        create_ppk2_service,
        Ppk2NotAllocated,
        Ppk2FixtureNotRequested,
        on_allocate="claim",
        on_release="release_claim",
        on_shutdown="shutdown",
        teardown_phase=1,
        option_key="ppk2",
        parse_options=parse_ppk2_options,
    ),
    HostCapability(
        LA_FIXTURE,
        create_la_service,
        LogicAnalyzerNotAllocated,
        LogicAnalyzerFixtureNotRequested,
        on_release="close_all",
        on_shutdown="shutdown",
        teardown_phase=1,
        option_key="la",
        parse_options=parse_la_options,
    ),
)

HOST_CAPABILITY_BY_NAME = {entry.name: entry for entry in HOST_CAPABILITIES}
