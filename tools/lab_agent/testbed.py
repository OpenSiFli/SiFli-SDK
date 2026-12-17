# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Testbed lifecycle: exclusive occupation, preparation, and console access.

Two ideas from the design are enforced here rather than trusted to callers:

**Exclusive occupation.** A testbed is the smallest allocatable unit and may be
held by one test program at a time. The lock lives on the runtime object, so a
second allocation fails loudly instead of two tests interleaving on one board.

**Preparation is not optional.** Reset and flash are the runner's job and happen
behind :meth:`TestBedRuntime.prepare`; a test case cannot skip them, and cannot
reach the raw transport to do them differently.

Console reads are *cursor based*: :meth:`TestBedRuntime.console_read` takes the
offset the caller has already consumed and returns the text after it plus the
new offset. Nothing is streamed over HTTP, and a reader that falls behind does
not lose data that is still inside the retention window.
"""

from __future__ import annotations

import base64
import contextlib
import itertools
import logging
import math
import os
import threading
import time
from contextlib import contextmanager
from dataclasses import dataclass
from dataclasses import field
from typing import Any
from typing import Callable
from typing import Dict
from typing import Iterator
from typing import List
from typing import Mapping
from typing import Optional
from typing import Tuple

from sdk_test.fixtures import explain_no_match
from sdk_test.fixtures import parse_fixture_ref
from sdk_test.fixtures import select_testbeds
from sdk_test.fixtures import testbed_blockers
from sdk_test.errors import BindingError
from sdk_test.model import Connection
from sdk_test.model import ConsoleConfig
from sdk_test.model import PairGroup
from sdk_test.model import TestBed
from sdk_test.model import TestInstance

from .config import RunnerSettings
from .config import find_jlink
from .errors import AllocationError
from .errors import DebugForbidden
from .errors import DebugNotFound
from .errors import LabAgentError
from .errors import TestbedError
from .errors import TransportError
from .fixture_drivers import driver_for
from .firmware import FirmwareStore
from .host_capabilities import HOST_CAPABILITIES
from .host_capabilities import HostCapability
from .ppk2 import registry as ppk2_registry
from .ppk2.base import PPK2_FIXTURE
from .ppk2.base import ppk2_declared_ports
from .transport.jlink import JLinkTransport
from .transport.serial import SerialTransport
from .transport.sftool import SftoolTransport
from .transport.sftool import uart_port_key
from .transport.switch import SwitchTransport
from .transport.uartburn import UartburnTransport

from sdk_test.platforms import jlink_device
from sdk_test.version import PROTOCOL
from sdk_test.version import package_root
from sdk_test.version import revision

#: Shares the agent's logger, configured by the runner entry point.
logger = logging.getLogger("lab_agent")

#: How long a debug lease lives when the client does not say, in seconds.
DEFAULT_DEBUG_LEASE_TTL = 30 * 60.0

#: Ceiling on a debug lease. The TTL exists so a client that forgot to release
#: cannot hold a board forever; a longer lease would defeat it.
MAX_DEBUG_LEASE_TTL = 8 * 3600.0


@dataclass
class _DebugLease:
    """One debug client's temporary claim on a testbed.

    Deliberately not an allocation: a test run builds, flashes and asserts
    inside its claim, while a debug session sits between requests and may pause
    for minutes. It is a separate state so each can refuse to be taken while
    the other is live, and so the lease can expire on its own.
    """

    holder: str
    #: Absolute deadline on ``time.monotonic``. A wall-clock deadline would
    #: move when the machine's clock is corrected -- a lease must not.
    expires_at: float


def _debug_lease_ttl(value: Any) -> float:
    """Normalize a requested lease TTL: the default when absent, capped at the max.

    ``NaN`` is rejected along with ``inf`` and absurdly large integers: a NaN
    deadline compares false against every clock reading, so the lease would
    never expire, and ``float(huge_int)`` raises ``OverflowError`` -- which
    would surface as a 500 instead of a bad request.
    """
    if value is None:
        return DEFAULT_DEBUG_LEASE_TTL
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise LabAgentError('"ttl_seconds" must be a finite positive number')
    try:
        ttl = float(value)
    except (OverflowError, ValueError) as exc:
        raise LabAgentError(
            '"ttl_seconds" must be a finite positive number'
        ) from exc
    if not math.isfinite(ttl) or ttl <= 0:
        raise LabAgentError('"ttl_seconds" must be a finite positive number')
    return min(ttl, MAX_DEBUG_LEASE_TTL)


def debug_console_stream(testbed: TestBed, name: str) -> Optional[str]:
    """The internal stream name for a debug console selector, or ``None``.

    The debug API names consoles the way a person does -- ``dut`` for the main
    one, the binding's name (``lcpu``) for the rest -- while the rest of the
    agent addresses them as ``dut`` / ``dut:<name>``.
    """
    if name == "dut":
        return "dut" if testbed.console is not None else None
    if name in testbed.consoles:
        return f"dut:{name}"
    return None


def _fixture_console_config(connection: Connection) -> ConsoleConfig:
    """The serial port an instrument fixture answers on, from its binding entry.

    An active fixture keeps its own settings in the connection entry, and this
    is the one setting the agent needs: where to open a console. Refusing here
    with the fixture's name beats a ``KeyError`` surfacing as a 500.
    """
    options = connection.options.get("console")
    if not isinstance(options, dict):
        raise TestbedError(
            f'fixture "{connection.fixture.spec}" has no console configured; '
            'add "console: {port: ..., baud: ...}" to its connection'
        )
    port = options.get("port")
    if not port:
        raise TestbedError(
            f'fixture "{connection.fixture.spec}" has no console port'
        )
    try:
        baud = int(options.get("baud", 1000000))
    except (TypeError, ValueError) as exc:
        raise TestbedError(
            f'fixture "{connection.fixture.spec}": console baud must be an integer'
        ) from exc
    dtr = options.get("dtr", False)
    if not isinstance(dtr, bool):
        raise TestbedError(
            f'fixture "{connection.fixture.spec}": console dtr must be a boolean'
        )
    rts = options.get("rts", False)
    if not isinstance(rts, bool):
        raise TestbedError(
            f'fixture "{connection.fixture.spec}": console rts must be a boolean'
        )
    return ConsoleConfig(port=str(port), baud=baud, dtr=dtr, rts=rts)


def _default_fixture_console(testbed: TestBed, connection: Connection) -> SerialTransport:
    """The real transport for an instrument console, built from its binding entry."""
    config = _fixture_console_config(connection)
    return SerialTransport(
        port=config.port,
        baud=config.baud,
        dtr=config.dtr,
        rts=config.rts,
    )


def _named_console_config(testbed: TestBed, name: str) -> ConsoleConfig:
    """One named DUT console's config, or a message listing what the binding declares.

    A name the binding never declared is the caller's mistake, not a missing
    board: saying which consoles *do* exist is what turns a 4xx into a fix.
    """
    if not name:
        raise TestbedError(
            f'testbed "{testbed.id}": a "dut:" console stream needs a name'
        )
    config = testbed.consoles.get(name)
    if config is None:
        known = ", ".join(sorted(testbed.consoles)) or "none"
        raise TestbedError(
            f'testbed "{testbed.id}": no DUT console named "{name}" '
            f"(the binding declares: {known})"
        )
    if not str(config.port).strip():
        raise TestbedError(
            f'testbed "{testbed.id}": DUT console "{name}" has no port configured'
        )
    return config


def _default_named_console(testbed: TestBed, name: str) -> SerialTransport:
    """The real transport for a named DUT console, built from its binding entry."""
    config = _named_console_config(testbed, name)
    return SerialTransport(
        port=config.port,
        baud=config.baud,
        dtr=config.dtr,
        rts=config.rts,
    )


def _requests_fixture(entries: List[str], name: str) -> bool:
    """Whether an allocation's fixture list asked for ``name``.

    A malformed entry is skipped rather than fatal: it is already refused when
    the fixture it names is opened, and letting it hide a legitimate request
    later in the list would be worse than the silence.
    """
    for entry in entries:
        try:
            if parse_fixture_ref(entry).name == name:
                return True
        except BindingError:
            continue
    return False


def _wires(testbed: TestBed, name: str) -> bool:
    """Whether the testbed's binding declares the fixture ``name``."""
    return any(connection.fixture.name == name for connection in testbed.connections)


class _HostSlot:
    """One host capability's per-testbed state: its locks, service and factory.

    The service is built lazily, so a testbed whose tests never ask for a
    capability never pays for opening it. ``lock`` spans building, every gated
    command and teardown, which is what keeps a release from interleaving with a
    command that started just before it.

    ``prepare_lock`` serializes the capability's ``prepare`` hook and is held
    *instead of* ``lock`` while that hook runs, because the hook may read
    another capability's ports and therefore has to take that capability's
    ``lock``: holding two of them would be a second lock order to reason about.
    It is reentrant so a hook that goes back through the runtime for its own
    capability cannot deadlock -- it would only see the service that is already
    built.
    """

    def __init__(
        self,
        testbed: TestBed,
        capability: HostCapability,
        factory: Optional[Callable[[TestBed], Any]] = None,
    ) -> None:
        self.testbed = testbed
        self.capability = capability
        self.lock = threading.Lock()
        self.prepare_lock = threading.RLock()
        self.service: Optional[Any] = None
        #: Whether this service has run its ``prepare`` hook. A hook that raises
        #: leaves it false, so the next caller retries -- preparation only
        #: updates state, so a retry is safe.
        self.prepared = False
        #: True while the hook runs. The hook itself may come back through the
        #: runtime for this capability; that must see the service it was given
        #: rather than re-enter the hook.
        self.preparing = False
        self.factory = factory or capability.create_service

    def built(self) -> Any:
        """The service, building it on first use. Caller holds ``lock``."""
        if self.service is None:
            self.service = self.factory(self.testbed)
        return self.service

    def existing(self) -> Optional[Any]:
        """The service if it was built, or ``None``. Caller holds ``lock``."""
        return self.service


def resolve_jlink_device(
    configured: Optional[str],
    from_package: Optional[str],
    platform: str,
    sdk_root: Optional[str] = None,
) -> Optional[str]:
    """Which device name to give the probe, first source first.

    ``download.jlink`` names images and addresses but not the device, and a
    probe is told which one it is attached to in order to pick a flash
    algorithm -- so the name comes from somewhere else, and there are three
    somewheres:

    1. ``jlink.device`` in the lab's own config. A person who wrote it meant it,
       and they are the one holding the probe.
    2. The firmware package, which carries the name the *build* read from the
       board file it was built against.
    3. This checkout's own board file, for a package that says nothing.

    The order is the point. Before the package travelled, a lab on another
    machine had only (1) and (3) -- and (3) is that machine's checkout, which may
    be a different revision than the one that produced the image. A stale board
    file there is not an error the run can see: the probe simply uses the wrong
    flash algorithm, and the flash succeeds.
    """
    return configured or from_package or jlink_device(platform, sdk_root)


class ConsoleStream:
    """A console with a monotonic cursor, fed by a background reader thread.

    The thread exists so that the device can keep talking while the server
    thread is busy answering another request -- a blocking read on the request
    thread would drop output, which for a boot log means a test that fails for
    no reason.
    """

    def __init__(
        self,
        transport: SerialTransport,
        max_buffer: int = 4 * 1024 * 1024,
        poll: float = 0.2,
    ) -> None:
        self._transport = transport
        self._max_buffer = max_buffer
        self._poll = poll
        self._condition = threading.Condition()
        self._buffer = ""
        #: Characters dropped off the front to respect ``max_buffer``. Cursors
        #: stay absolute, so they survive trimming.
        self._dropped = 0
        self._thread: Optional[threading.Thread] = None
        self._stop = threading.Event()
        self._error: Optional[BaseException] = None

    # -- lifecycle -----------------------------------------------------------

    @property
    def is_open(self) -> bool:
        return self._thread is not None

    def start(self, *, flush_input: bool = True) -> None:
        if self._thread is not None:
            return
        if not flush_input and isinstance(self._transport, SerialTransport):
            self._transport.open(flush_input=False)
        else:
            self._transport.open()
        self._stop.clear()
        self._error = None
        self._thread = threading.Thread(
            target=self._pump, name="console-pump", daemon=True
        )
        self._thread.start()

    def stop(self) -> None:
        thread, self._thread = self._thread, None
        self._stop.set()
        with self._condition:
            self._condition.notify_all()
        if thread is not None:
            thread.join(timeout=3.0)
        self._transport.close()

    @contextlib.contextmanager
    def temporarily_released(self):
        """Release the underlying OS serial port for an out-of-band UART reset
        (such as ``sftool``), while preserving retained buffer and cursors."""
        was_open = self.is_open
        if was_open:
            self.stop()
        primary_exc: Optional[BaseException] = None
        try:
            yield
        except BaseException as exc:
            primary_exc = exc
            raise
        finally:
            if was_open:
                try:
                    self.start(flush_input=False)
                except BaseException as reopen_exc:  # noqa: BLE001
                    with self._condition:
                        self._error = reopen_exc
                        self._condition.notify_all()
                    if primary_exc is None:
                        raise
                    if hasattr(primary_exc, "add_note"):
                        primary_exc.add_note(
                            f"Reopening console after reset failure also failed: {reopen_exc}"
                        )

    def _pump(self) -> None:
        while not self._stop.is_set():
            try:
                chunk = self._transport.read(self._poll)
            except BaseException as exc:  # noqa: BLE001 - surfaced to readers
                with self._condition:
                    self._error = exc
                    self._condition.notify_all()
                return
            if not chunk:
                continue
            with self._condition:
                self._buffer += chunk
                excess = len(self._buffer) - self._max_buffer
                if excess > 0:
                    self._buffer = self._buffer[excess:]
                    self._dropped += excess
                self._condition.notify_all()

    # -- cursor arithmetic (call with the lock held) -------------------------

    @property
    def _end(self) -> int:
        return self._dropped + len(self._buffer)

    @property
    def cursor(self) -> int:
        """Absolute offset just past the newest byte received."""
        with self._condition:
            return self._end

    @property
    def transcript(self) -> str:
        """The retained transcript, for logging a failed run."""
        with self._condition:
            return self._buffer

    # -- io ------------------------------------------------------------------

    def write(self, text: str) -> None:
        self._transport.write(text)

    def read_from(self, cursor: int, timeout: float) -> Tuple[str, int]:
        """Wait up to ``timeout`` for text after ``cursor``.

        Returns ``(text, new_cursor)``. ``text`` is empty when nothing new
        arrived in time, which is a normal outcome, not an error.
        """
        cursor = int(cursor)
        deadline = time.monotonic() + max(0.0, float(timeout))
        with self._condition:
            while True:
                if self._error is not None:
                    raise TransportError(f"Console read failed: {self._error}")

                if cursor < self._dropped:
                    # The caller's position has been trimmed away; the best we
                    # can do is resume at the oldest retained byte.
                    cursor = self._dropped
                if self._end > cursor:
                    return self._buffer[cursor - self._dropped :], self._end

                if self._stop.is_set():
                    # Shutting down. Report end-of-stream instead of waiting out
                    # the caller's timeout -- otherwise a stop during a long read
                    # blocks teardown for as long as the read was willing to wait.
                    return "", self._end

                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return "", self._end
                self._condition.wait(remaining)


class _SharedSwitchRegistry:
    """Own switch transports and serialize each operation by switch ID."""

    def __init__(self, factory=None):
        self._factory = factory or self._create_transport
        self._guard = threading.Lock()
        self._transports: Dict[str, SwitchTransport] = {}
        self._pulse_locks: Dict[str, threading.RLock] = {}

    @staticmethod
    def _create_transport(switch_id: str, config: Dict[str, Any]) -> SwitchTransport:
        try:
            return SwitchTransport(
                switch_id=switch_id,
                port=config["port"],
                baud=int(config.get("baud", 9600)),
            )
        except (KeyError, TypeError, ValueError) as exc:
            raise TestbedError(
                f'invalid configuration for switch "{switch_id}" (requires port)'
            ) from exc

    def _get_locked_transport(self, switch_id: str, config: Dict[str, Any]):
        with self._guard:
            transport = self._transports.get(switch_id)
            if transport is None:
                transport = self._factory(switch_id, config)
                self._transports[switch_id] = transport
            operation_lock = self._pulse_locks.setdefault(switch_id, threading.RLock())
        return transport, operation_lock

    def pulse(self, switch_id: str, config: Dict[str, Any], channel: int, duration: float):
        transport, operation_lock = self._get_locked_transport(switch_id, config)
        with operation_lock:
            transport.pulse(channel, duration)

    def with_switch_on(
        self,
        switch_id: str,
        config: Dict[str, Any],
        channel: int,
        operation,
        reset_switch: Optional[str] = None,
    ):
        transport, operation_lock = self._get_locked_transport(switch_id, config)
        # Reserve both controllers in the same order even for crossed BOOT/RESET
        # wiring. The nested reset pulse re-enters its own RLock.
        locks = {switch_id: operation_lock}
        if reset_switch is not None and reset_switch != switch_id:
            with self._guard:
                locks[reset_switch] = self._pulse_locks.setdefault(reset_switch, threading.RLock())
        with contextlib.ExitStack() as stack:
            for key in sorted(locks):
                stack.enter_context(locks[key])
            transport.switchon(channel)
            try:
                return operation()
            finally:
                transport.switchoff(channel)

    def close(self) -> None:
        with self._guard:
            transports = list(self._transports.values())
            self._transports.clear()
            self._pulse_locks.clear()
        for transport in transports:
            transport.close()


class TestBedRuntime:
    """One physical testbed: who holds it, and how to drive its hardware."""

    def __init__(
        self,
        testbed: TestBed,
        settings: Optional[RunnerSettings] = None,
        sdk_root: Optional[str] = None,
        console_factory: Optional[Callable[[TestBed], Any]] = None,
        jlink_factory: Optional[Callable[[TestBed, RunnerSettings], JLinkTransport]] = None,
        firmware_root: Optional[str] = None,
        fixture_console_factory: Optional[Callable[[TestBed, Any], Any]] = None,
        named_console_factory: Optional[Callable[[TestBed, str], Any]] = None,
        host_factories: Optional[Mapping[str, Callable[[TestBed], Any]]] = None,
        switch_factory: Optional[Callable[[str, Dict[str, Any]], SwitchTransport]] = None,
        switches: Optional[Dict[str, Dict[str, Any]]] = None,
        switch_registry: Optional[_SharedSwitchRegistry] = None,
        usb_host_factory: Optional[Callable[[TestBed], Any]] = None,
    ) -> None:
        self.testbed = testbed
        self.settings = settings or RunnerSettings()
        self.switches = switches or {}
        self._switch_factory = switch_factory or self._create_switch_transport
        self._switch_registry = switch_registry
        self._switches: Dict[str, SwitchTransport] = {}
        self._switch_lock = threading.Lock()
        self._last_flashed_firmware: Optional[str] = None
        self._last_flash_log: Optional[Dict[str, str]] = None
        if usb_host_factory is not None:
            host_factories = dict(host_factories or {})
            host_factories.setdefault("usb_host", usb_host_factory)
        self.sdk_root = sdk_root
        self._lock = threading.Lock()
        #: Serializes releases of this board. Held across the teardown, so a
        #: retry that arrives while the first release is still cleaning up waits
        #: for it instead of starting a second teardown on the same hardware.
        self._release_lock = threading.Lock()
        self._holder: Optional[str] = None
        #: Increments whenever the board changes hands: an allocation published
        #: or cleared, a debug lease taken, released or found expired. A command
        #: that queued for a lock while its claim was live compares the value it
        #: saw at the first gate, so it cannot act on a claim it no longer
        #: belongs to. Read and written under ``_lock``.
        self._claim_generation = 0
        #: A debug client's expiring claim. Kept apart from ``_holder`` so a
        #: debug session and a test allocation can never be live together:
        #: each refuses to be taken while the other holds the board.
        self._debug_lease: Optional[_DebugLease] = None
        #: What the last successful preparation flashed. In memory only: after
        #: the agent restarts, what is on the board is unknown, and saying so
        #: is the only honest answer.
        self._program: Optional[Dict[str, Any]] = None
        self._console: Optional[ConsoleStream] = None
        self._jlink: Optional[JLinkTransport] = None
        self._active_fixtures: List[Any] = []
        #: Consoles of instruments attached to this testbed, keyed by the fixture
        #: name the test asked for. They are not testbeds: nothing is built or
        #: flashed for them, and they are only opened when the allocation
        #: requested the fixture.
        self._fixture_consoles: Dict[str, ConsoleStream] = {}
        #: The DUT's extra consoles, keyed by the name the binding gave them.
        #: Unlike ``_fixture_consoles`` they belong to the board under test, so
        #: they are not gated on the allocation's fixture list; they are still
        #: closed with the claim that had them open.
        self._dut_consoles: Dict[str, ConsoleStream] = {}
        #: The fixture specs this allocation asked for, so an instrument cannot
        #: be driven by a test that never declared it.
        self._requested_fixtures: List[str] = []
        #: True from the moment the claim is dropped until teardown finishes.
        #: The holder is cleared first so the board is visibly free, but its
        #: per-claim state (requested fixtures, firmware, probe) is being wiped
        #: -- a new claim in that window would have its state deleted by the old
        #: teardown, so allocation is refused until it settles.
        self._releasing = False
        #: Set while a debug session's consoles are being closed, and cleared
        #: only when that cleanup finishes. A release or an expiry drops the
        #: lease first, so the board looks free; this flag is what keeps an
        #: allocation from taking it while its ports are still being let go.
        #: It stays set if a close fails, so the board is not handed out dirty
        #: (the same policy as ``_releasing``). Every lease observer retries the
        #: cleanup while it is set.
        self._debug_cleaning = False
        #: Serializes every operation that drives this board's hardware --
        #: flash, prepare, reset, probe actions, console I/O in a debug
        #: session, and the cleanup of a released or expired lease. The HTTP
        #: server answers on a thread per request, and each of these starts a
        #: J-Link process, opens a serial port or writes to the target; running
        #: two at once fights over the probe/port and, worse, lets a request
        #: whose lease has since expired still drive a board that now belongs
        #: to someone else. It is re-entrant because a release's cleanup calls
        #: the console/fixture helpers, which also take it.
        #:
        #: Lock order: ``_op_lock`` first, then ``_lock``, ``_probe_lock``, a
        #: console/fixture lock or a host capability's slot lock; nothing
        #: acquires ``_op_lock`` while holding one of those. ``_probe_lock``
        #: may be held while ``jlink()`` takes ``_lock`` to cache the
        #: transport; no path takes them the other way.
        self._op_lock = threading.RLock()
        #: Serializes every operation that drives the debug probe. The HTTP
        #: server answers on a thread per request, and a read, a reset and a
        #: flash all start their own J-Link process: two at once fight over
        #: the probe and one of them fails for a reason that has nothing to do
        #: with the test. Held inside ``_op_lock``.
        self._probe_lock = threading.Lock()
        #: Serializes opening and closing instrument consoles against each other
        #: and against teardown. The HTTP server answers on a thread per request,
        #: and ``transport.open()`` blocks: without this, an open that started
        #: before a release can finish after it and leave a serial port held on
        #: a testbed nobody owns.
        self._fixture_lock = threading.Lock()
        self._dut_console_lock = threading.Lock()
        #: One slot per host-side capability, keyed by its fixture name. The
        #: slot owns that capability's lock, its lazily built service and the
        #: factory behind it; which capabilities exist, and what their lifecycle
        #: hooks are called, comes from :data:`HOST_CAPABILITIES`.
        self._hosts: Dict[str, _HostSlot] = {
            capability.name: _HostSlot(
                testbed, capability, (host_factories or {}).get(capability.name)
            )
            for capability in HOST_CAPABILITIES
        }
        for name in host_factories or {}:
            if name not in self._hosts:
                # A factory for a capability the table does not know would be
                # silently ignored, and the test injecting it would then be
                # exercising the real hardware.
                raise ValueError(
                    f'host factory "{name}" does not name a host capability '
                    f"({', '.join(self._hosts)})"
                )

        #: Firmware uploaded for this board. Keyed by the package's own digest,
        #: and told which platform it serves so it can refuse an image built for
        #: a different board -- a wrong-platform image flashes perfectly well.
        self.firmware = FirmwareStore(
            root=os.path.join(firmware_root, testbed.id) if firmware_root else None,
            platform=testbed.platform,
            platforms=testbed.supported_platforms,
        )
        # Seams so the agent can be exercised without hardware: a fake console
        # transport or a stub probe lets the HTTP surface be tested for real.
        self._console_factory = console_factory or (
            lambda tb: SerialTransport(
                port=tb.console.port,
                baud=tb.console.baud,
                dtr=tb.console.dtr,
                rts=tb.console.rts,
            )
        )
        self._fixture_console_factory = fixture_console_factory or _default_fixture_console
        self._named_console_factory = named_console_factory or _default_named_console
        self._jlink_factory = jlink_factory
        # The binding's explicit PPK2 port is reserved from construction; the
        # ``auto`` device's interfaces are added once a claim has resolved it.
        ppk2_registry.declare(
            testbed.id, ppk2_declared_ports(testbed)
        )

    # -- allocation ----------------------------------------------------------

    @property
    def busy(self) -> bool:
        with self._lock:
            # A testbed being torn down is not available either: its per-claim
            # state is still being cleared, so selection must skip it rather
            # than pick it and fail the allocation. The same goes while a debug
            # session's consoles are being closed.
            return (
                self._holder is not None
                or self._releasing
                or self._debug_cleaning
            )

    @property
    def holder(self) -> Optional[str]:
        with self._lock:
            return self._holder

    def describe_state(self) -> str:
        """One phrase for why this testbed is (un)available, for a message."""
        holder = self.holder
        if holder is not None:
            return f"held by {holder}"
        if self._releasing:
            return "being released"
        if self._debug_cleaning:
            return "being released after a debug session"
        return "free"

    # -- debug lease ---------------------------------------------------------
    #
    # Debugging has no testcase and no build, so it cannot use an allocation;
    # it needs a claim that sits idle between requests and expires on its own.
    # The lease lives next to the holder so every "is this board free" decision
    # -- allocation, lease, prepare -- sees both in one place.

    def _live_lease_locked(self, now: Optional[float] = None) -> Optional[_DebugLease]:
        """The unexpired lease, dropping an expired one. Caller holds ``_lock``.

        Dropping an expired lease only sets ``_debug_cleaning``; nothing is
        closed here. ``console.stop()`` can block for seconds (it joins the
        reader thread), which must not happen while the state lock is held.
        The caller that sees the flag set runs :meth:`_finish_debug_cleanup`
        once ``_lock`` is released.
        """
        if now is None:
            now = time.monotonic()
        lease = self._debug_lease
        if lease is not None and lease.expires_at <= now:
            self._debug_lease = None
            # An expiry is a release nobody asked for: a command that queued
            # under this lease must not reach whatever holds the board next.
            self._claim_generation += 1
            self._debug_cleaning = True
            return None
        return lease

    def _finish_debug_cleanup(self, block: bool = True) -> None:
        """Close what a released or expired debug lease left open.

        Runs outside ``_lock`` but under ``_op_lock``: the closes can block, and
        no other hardware operation may start on a board whose ports are still
        being let go. The flag is cleared only once every stream is closed. A
        stream whose close failed is put back where it was, so the flag stays
        set and a later observation retries it -- handing the board out with a
        port still held is exactly the failure this cleanup exists to stop.

        ``block=False`` is for callers that must not wait on the board (the
        lease listing, which runs while the manager's bench-wide lock is
        held): if another operation owns ``_op_lock``, the cleanup is left to
        it or to the next observer, and the flag keeps the board busy meanwhile.
        """
        if not block:
            if not self._op_lock.acquire(blocking=False):
                return
            try:
                self._cleanup_locked()
            finally:
                self._op_lock.release()
            return
        with self._op_lock:
            self._cleanup_locked()

    def _cleanup_locked(self) -> None:
        """The cleanup body. Caller holds ``_op_lock``."""
        with self._lock:
            if not self._debug_cleaning:
                return
        failures: List[BaseException] = []
        # Only the console streams: a debug session never claimed firmware or
        # fixtures, and deleting firmware a later ``prepare`` expects would
        # make this cleanup destructive.
        console, self._console = self._console, None
        if console is not None:
            try:
                console.stop()
            except BaseException as exc:  # noqa: BLE001 - retried below
                self._console = console
                failures.append(exc)
        failures.extend(
            self._close_stream_map(self._dut_consoles, self._dut_console_lock)
        )
        failures.extend(
            self._close_stream_map(self._fixture_consoles, self._fixture_lock)
        )
        # The host capabilities' phase 1: the lease is what powered the bench
        # (a PPK2 has no other supply), so letting it go drops power as well. A
        # failure joins the same retry policy as the streams -- the flag stays
        # set, because handing the board out with its DUT still powered is the
        # failure this cleanup exists to stop.
        try:
            self.host_release(phase=1)
        except BaseException as exc:  # noqa: BLE001 - retried below
            failures.append(exc)
        if failures:
            raise failures[0]
        with self._lock:
            # The cached probe may have been built for the debug session -- and
            # a transport built from the board's config alone omits the device
            # name the package carries. The next preparation must build its own,
            # exactly as a release of a test allocation drops it.
            self._jlink = None
            self._debug_cleaning = False

    @staticmethod
    def _close_stream_map(
        streams: Dict[str, ConsoleStream], lock: threading.Lock
    ) -> List[BaseException]:
        """Stop every stream in a registry, keeping the ones that failed.

        A failed stream stays registered so the next cleanup retries it instead
        of the port being forgotten about; its exception is returned for the
        caller to report.
        """
        failures: List[BaseException] = []
        with lock:
            for name, stream in list(streams.items()):
                try:
                    stream.stop()
                except BaseException as exc:  # noqa: BLE001 - retried later
                    failures.append(exc)
                    continue
                streams.pop(name, None)
        return failures

    def debug_lease_info(self) -> Optional[Dict[str, Any]]:
        """``{holder, expires_in}`` for the listing, or ``None`` when free.

        Observing the lease is also what settles an expired one: the lease is
        dropped under ``_lock``, then the consoles the debug session had open
        are closed outside it. This runs from ``GET /testbeds`` while the
        manager's bench-wide lock is held, so the cleanup must never wait on
        another operation: when it cannot run now, the board simply stays
        marked cleaning (and therefore busy) and the next operation retries it.
        A cleanup that can take the lock still closes the streams synchronously;
        that pause is the sum of one ``stop()`` per open stream (the main
        console, each named DUT console, each fixture console; each reader join
        is capped at 3 s) and is the price of not leaving a port open. A cleanup
        that fails is also not allowed to take the listing down.
        """
        while True:
            with self._lock:
                lease = self._live_lease_locked()
                cleaning = self._debug_cleaning
                if not cleaning:
                    if lease is None:
                        return None
                    return {
                        "holder": lease.holder,
                        "expires_in": round(
                            max(0.0, lease.expires_at - time.monotonic()), 1
                        ),
                    }
            try:
                self._finish_debug_cleanup(block=False)
            except Exception:  # noqa: BLE001 - reported by the next operation
                return None
            with self._lock:
                if self._debug_cleaning:
                    # Still closing (or an operation holds the board); report
                    # the board as free-of-lease but busy.
                    return None

    def _lease_payload_locked(self, lease: _DebugLease) -> Dict[str, Any]:
        """The lease as a client sees it. Caller holds ``_lock``."""
        remaining = max(0.0, lease.expires_at - time.monotonic())
        return {
            "testbed": self.testbed.id,
            "holder": lease.holder,
            # The agent compares monotonic deadlines; the client needs an
            # instant it can compare against its own clock. Same moment, in
            # wall-clock seconds.
            "expires_at": round(time.time() + remaining, 1),
            "expires_in": round(remaining, 1),
            "program": dict(self._program) if self._program is not None else None,
        }

    @property
    def operation_in_progress(self) -> bool:
        """Whether another thread currently holds ``_op_lock``.

        A non-blocking probe for selection: a real acquire would make the
        caller wait, and the manager runs these checks under its bench-wide
        lock. The lock is re-entrant, so the owning thread sees ``False``,
        which is correct -- it is not waiting on itself.
        """
        if self._op_lock.acquire(blocking=False):
            self._op_lock.release()
            return False
        return True

    @contextmanager
    def _operation(self, block: bool) -> Iterator[None]:
        """Hold ``_op_lock``, or refuse at once when it is busy and not blocking.

        The non-blocking form exists for the manager paths: they run under the
        bench-wide allocation lock, and a single board's flash or console read
        must not hold up every other board on the machine.
        """
        if block:
            with self._op_lock:
                yield
            return
        if not self._op_lock.acquire(blocking=False):
            raise AllocationError(
                f'testbed "{self.testbed.id}" is busy with an operation; retry'
            )
        try:
            yield
        finally:
            self._op_lock.release()

    def acquire_debug_lease(
        self, holder: str, ttl: Any = None, block: bool = True
    ) -> Dict[str, Any]:
        """Take the debug lease, or extend it for the holder that already has it.

        Re-acquiring with the same holder extends the lease: a client that lost
        track of its own deadline comes back without having to wait for an
        expiry it cannot see.

        Runs under ``_op_lock``: taking a lease must not interleave with an
        operation still finishing on the old claim, or with the cleanup of an
        expired one. A board visibly held, releasing or cleaning is refused
        before the lock is taken, so the caller does not wait out an operation
        on data it would be refused for anyway.

        ``block=False`` refuses at once when an operation owns the board; the
        manager passes it so one board's flash cannot stall lease requests for
        the whole bench.

        A first acquisition powers the bench up, exactly as an allocation does:
        a lease is what lets a debug session use the board, and on a PPK2 bench
        that includes the supply. The power-up runs under ``_op_lock`` and
        before the lease is visible, so a supply route arriving in between is
        refused rather than finding a half-initialised device. It can take up
        to the device's enumeration budget; a renewal skips it because the
        session never ended.
        """
        holder = str(holder)
        ttl = _debug_lease_ttl(ttl)
        # Fast refusal, read-only: a stale answer can only refuse (a lease that
        # just went away), never grant, and the locked check below decides.
        with self._lock:
            if self._holder is not None or self._releasing or self._debug_cleaning:
                self._refuse_if_unavailable_for_lease()
            lease = self._debug_lease
            if (
                lease is not None
                and lease.expires_at > time.monotonic()
                and lease.holder != holder
            ):
                raise AllocationError(
                    f'testbed "{self.testbed.id}" already has a debug lease '
                    f'held by "{lease.holder}"; it has to be released first'
                )
        with self._operation(block):
            while True:
                with self._lock:
                    now = time.monotonic()
                    lease = self._live_lease_locked(now)
                    cleaning = self._debug_cleaning
                    if not cleaning:
                        self._refuse_if_unavailable_for_lease()
                        if lease is not None and lease.holder != holder:
                            raise AllocationError(
                                f'testbed "{self.testbed.id}" already has a '
                                f'debug lease held by "{lease.holder}" '
                                f"({max(0.0, lease.expires_at - now):.0f}s left)"
                            )
                        fresh = lease is None
                        break
                # An expired lease's consoles are still being closed; a fresh
                # lease must not sit on top of that. A non-blocking caller
                # leaves the cleanup to the next operation instead of waiting.
                if not block:
                    raise AllocationError(
                        f'testbed "{self.testbed.id}" is still being released '
                        "after a debug session; please retry"
                    )
                self._finish_debug_cleanup()
            # A lease stands in for an allocation, and a PPK2 bench has no other
            # supply: power it up before the lease becomes visible, so the first
            # supply route to pass the gate finds a device at its binding
            # voltage. A renewal powers nothing -- the session never ended.
            if fresh:
                self.host_allocate()
            with self._lock:
                self._debug_lease = _DebugLease(
                    holder=holder, expires_at=time.monotonic() + ttl
                )
                self._claim_generation += 1
                return self._lease_payload_locked(self._debug_lease)

    def _refuse_if_unavailable_for_lease(self) -> None:
        """Refuse a lease the board cannot take. Caller holds ``_lock``.

        Only the holder/releasing decisions are here; a live lease held by
        someone else is reported by the caller, which knows the requested
        holder. Called once before ``_op_lock`` is taken -- so a busy board is
        refused without waiting out its operation -- and again under ``_lock``
        after, where the answer is the binding one.
        """
        if self._holder is not None or self._releasing or self._debug_cleaning:
            if self._holder is not None:
                state = f'held by "{self._holder}"'
            elif self._releasing:
                state = "still being released"
            else:
                state = "still being released after a debug session"
            raise AllocationError(
                f'testbed "{self.testbed.id}" is {state}; a debug lease '
                "needs it free"
            )

    def renew_debug_lease(self, holder: str, ttl: Any = None) -> Dict[str, Any]:
        """Push the lease's deadline out, for the holder that owns it.

        Only the deadline changes, so this stays state-only and does not wait
        behind an operation on the board; the cleanup of an expired lease is
        left to the next observer that needs the board.
        """
        holder = str(holder)
        ttl = _debug_lease_ttl(ttl)
        with self._lock:
            now = time.monotonic()
            lease = self._live_lease_locked(now)
            if lease is None:
                raise AllocationError(
                    f'testbed "{self.testbed.id}" has no debug lease; acquire '
                    "one before renewing it"
                )
            if lease.holder != holder:
                raise AllocationError(
                    f'testbed "{self.testbed.id}" is leased for debug by '
                    f'"{lease.holder}", not by "{holder}"'
                )
            lease.expires_at = now + ttl
            return self._lease_payload_locked(lease)

    def release_debug_lease(self, holder: str) -> bool:
        """Drop the lease and close what the debug session left open.

        Idempotent; a mismatched holder is refused. The cleanup runs under
        ``_op_lock`` so it cannot interleave with a hardware operation that is
        still finishing, and ``_debug_cleaning`` keeps the board unassignable
        until every stream is closed. A retry after a failed cleanup retries
        the cleanup too -- the lease is already gone, so ``released`` is
        ``False``, but the board is not free until its ports are closed.
        """
        holder = str(holder)
        with self._op_lock:
            with self._lock:
                lease = self._live_lease_locked()
                if lease is None:
                    # Nothing to drop; a cleanup left over from a failed
                    # release still has to finish before the board is free.
                    retry = self._debug_cleaning
                    released = False
                else:
                    if lease.holder != holder:
                        raise AllocationError(
                            f'testbed "{self.testbed.id}" is leased for debug '
                            f'by "{lease.holder}", not by "{holder}"'
                        )
                    self._debug_lease = None
                    self._claim_generation += 1
                    # Set in the same critical section that dropped the lease:
                    # the board must not be seen as free before its ports are
                    # closed.
                    self._debug_cleaning = True
                    retry = True
                    released = True
            if retry:
                self._finish_debug_cleanup()
            return released

    @contextmanager
    def debug_operation(self, holder: str) -> Iterator[None]:
        """Hold ``_op_lock`` for one debug operation under a live lease.

        The route layer checks the lease at its entrance for a fast refusal;
        this is the binding check, made after the request has the operation
        lock. A lease released, expired or taken by someone else while the
        request waited is seen here, and nothing is driven.
        """
        with self._op_lock:
            self.require_debug_lease(holder)
            yield

    @contextmanager
    def hardware_operation(self, requester: Optional[str] = None) -> Iterator[None]:
        """Hold ``_op_lock`` for one test-run operation the debug lease gates.

        The counterpart of :meth:`debug_operation` for the allocation-driven
        routes (the legacy console verbs and memory reads): a live debug lease
        refuses anyone but its holder, and a request whose allocation was
        released while it queued must not reach the next owner's board. The
        inner helpers take ``_op_lock`` themselves, which is why the lock is
        re-entrant.
        """
        with self._op_lock:
            self.require_lease_available(requester)
            self._require_allocation_identity(requester)
            yield

    def require_debug_lease(self, holder: str) -> None:
        """Refuse a debug operation unless ``holder`` owns a live lease.

        This is the binding check, not a fast one: an operation calls it again
        under ``_op_lock`` right before it touches the hardware, so a lease
        that expired or was released while the request waited is seen. An
        expired lease first has its consoles closed; a failed close propagates,
        because the board is not safe to drive and saying "no lease" would
        hide that.
        """
        while True:
            with self._lock:
                lease = self._live_lease_locked()
                cleaning = self._debug_cleaning
                if not cleaning:
                    if lease is None:
                        raise AllocationError(
                            f'testbed "{self.testbed.id}" has no debug lease; '
                            "lease it before driving it (POST /debug/lease)"
                        )
                    if lease.holder != str(holder):
                        raise AllocationError(
                            f'testbed "{self.testbed.id}" is leased for debug '
                            f'by "{lease.holder}", not by "{holder}"'
                        )
                    return
            self._finish_debug_cleanup()

    def require_lease_available(self, requester: Optional[str] = None) -> None:
        """Refuse unless no debug lease is live, or ``requester`` owns it.

        Used by the flashing path: a test run must not reimage a board someone
        is debugging, while the debug client itself may reflash the board it
        holds. Also the binding check under ``_op_lock``, so a lease taken while
        a request waited for the board is seen.
        """
        while True:
            with self._lock:
                lease = self._live_lease_locked()
                cleaning = self._debug_cleaning
                if not cleaning:
                    if lease is None or (
                        requester is not None and lease.holder == requester
                    ):
                        return
                    raise AllocationError(
                        f'testbed "{self.testbed.id}" is leased for debug by '
                        f'"{lease.holder}" '
                        f"({max(0.0, lease.expires_at - time.monotonic()):.0f}s "
                        "left); it is held for debug until the lease is released"
                    )
            self._finish_debug_cleanup()

    def _require_allocation_identity(self, requester: Optional[str]) -> None:
        """Refuse a request whose claim on the board is no longer the current one.

        Caller holds ``_op_lock`` and has already passed
        :meth:`require_lease_available`. That check sees only the debug lease,
        so a request that queued for an allocation which was then released and
        the board re-allocated would still reach the new owner's hardware. The
        same rule guards ``hardware_operation`` and ``read_memory``; keeping it
        here means the message and the condition cannot drift.

        A request is the current owner in two ways: it holds the allocation
        (a test run) or a live debug lease (a debug session reflashing the
        board it leased -- ``_holder`` is ``None`` then). ``requester is None``
        is the unallocated diagnostic path: it may drive a board nobody holds,
        but if the board was handed to an owner while the request queued, the
        same refusal applies -- an unallocated request names no claim, so it
        cannot be allowed to reach someone else's claim. The lease's deadline
        is not re-checked here: the caller holds ``_op_lock``, no other path can
        change the holder or the lease while it does, and
        ``require_lease_available`` just accepted the same lease as live --
        re-reading the clock could only refuse a request that check already
        allowed.
        """
        with self._lock:
            holder = self._holder
            allocated = requester is not None and holder == requester
            lease = self._debug_lease
        if requester is None:
            if holder is not None:
                raise AllocationError(
                    f'testbed "{self.testbed.id}" is now allocated to '
                    f'"{holder}"; an unallocated request that queued for it '
                    "must not drive the new owner's board"
                )
            return
        if allocated or (lease is not None and lease.holder == requester):
            return
        raise AllocationError(
            f'testbed "{self.testbed.id}" is no longer allocated to '
            f'"{requester}"; refusing a request that queued for the '
            "previous owner"
        )

    # -- firmware identity ---------------------------------------------------

    def forget_program(self) -> None:
        """Mark what is on the board unknown; called before reimaging it."""
        with self._lock:
            self._program = None
            self._last_flashed_firmware = None

    def record_program(
        self, token: str, sha256: Optional[str] = None, source: str = "prepare"
    ) -> None:
        """Remember which package was last programmed onto this board."""
        with self._lock:
            program: Dict[str, Any] = {
                "token": str(token),
                "time": time.time(),
                "source": source,
            }
            if sha256:
                program["sha256"] = sha256
            self._program = program

    def program_info(self) -> Optional[Dict[str, Any]]:
        with self._lock:
            return dict(self._program) if self._program is not None else None

    def allocate(
        self,
        holder: Optional[str] = None,
        fixtures: Optional[List[str]] = None,
        block: bool = True,
    ) -> None:
        """Claim the testbed. Raises if someone else already holds it.

        ``fixtures`` is what the allocation asked for. It is remembered rather
        than checked here -- selection already matched it -- because it is the
        gate that keeps a test from driving an instrument it never declared.

        Runs under ``_op_lock`` so a claim cannot start while an operation on
        the previous claim is still finishing, nor while a debug cleanup is
        closing ports. The first check is a fast refusal: a board that is
        visibly being released or cleaned answers immediately instead of
        waiting behind a teardown that may take seconds.

        ``block=False`` refuses at once when an operation owns the board; the
        manager passes it so one board's flash cannot stall allocations for the
        whole bench.

        A PPK2-powered bench is brought up here, not on first use: the board has
        no other supply, so a console or unity run needs it too. The claim is
        published only once that succeeds. While it runs the board reads as
        unallocated, so a supply route that arrives mid-initialisation answers
        ``not_allocated`` instead of driving a device whose binding voltage is
        not set yet; a second allocation waits on ``_op_lock`` and then sees the
        holder. A failed bring-up publishes nothing, which is its own rollback,
        and a release that arrives meanwhile is a no-op: the holder is not
        published yet and the client cannot have received this allocation's
        answer.
        """
        with self._lock:
            if self._holder is not None:
                raise AllocationError(
                    f'testbed "{self.testbed.id}" is already held by '
                    f'"{self._holder}"'
                )
            if self._releasing:
                raise AllocationError(
                    f'testbed "{self.testbed.id}" is still being released; '
                    "please retry"
                )
            if self._debug_cleaning:
                raise AllocationError(
                    f'testbed "{self.testbed.id}" is still being released '
                    "after a debug session; please retry"
                )
            live = self._live_lease_locked()
            if live is not None:
                raise AllocationError(
                    f'testbed "{self.testbed.id}" is leased for debug by '
                    f'"{live.holder}" '
                    f"({max(0.0, live.expires_at - time.monotonic()):.0f}s "
                    "left); the debug client has to release it first"
                )
        with self._operation(block):
            while True:
                with self._lock:
                    if self._holder is not None:
                        raise AllocationError(
                            f'testbed "{self.testbed.id}" is already held by '
                            f'"{self._holder}"'
                        )
                    if self._releasing:
                        raise AllocationError(
                            f'testbed "{self.testbed.id}" is still being '
                            "released; please retry"
                        )
                    now = time.monotonic()
                    lease = self._live_lease_locked(now)
                    cleaning = self._debug_cleaning
                    if not cleaning:
                        if lease is not None:
                            raise AllocationError(
                                f'testbed "{self.testbed.id}" is leased for '
                                f'debug by "{lease.holder}" '
                                f"({max(0.0, lease.expires_at - now):.0f}s "
                                "left); the debug client has to release it first"
                            )
                        break
                # An expired lease is being cleaned up; the board is not free
                # until its ports are closed. A non-blocking caller leaves the
                # cleanup to the next operation instead of waiting.
                if not block:
                    raise AllocationError(
                        f'testbed "{self.testbed.id}" is still being released '
                        "after a debug session; please retry"
                    )
                self._finish_debug_cleanup()
            self.host_allocate()
            with self._lock:
                self._holder = holder or "anonymous"
                self._requested_fixtures = list(fixtures or [])
                self._claim_generation += 1

    def release(self, holder: Optional[str] = None) -> None:
        """Drop the claim and return the hardware to a known-idle state.

        A release whose teardown failed leaves the board releasing with no
        holder. Calling it again retries that teardown instead of reporting an
        idle board: the flag is the only record that the hardware still needs
        cleaning, and clearing it without a successful teardown would hand out
        a dirty board.
        """
        # One release at a time per board. Teardown can be slow (a console stop
        # joins its reader, USB sessions and firmware are cleaned up), and a
        # client that timed out retries while the first release is still
        # running. Without this lock the retry would see "releasing, no holder"
        # and enter a second teardown of the same hardware; whichever finished
        # first would clear the flag and make the board assignable while the
        # other was still wiping it.
        with self._release_lock:
            with self._lock:
                retry = self._holder is None and self._releasing
                if self._holder is None and not retry:
                    return
                if not retry:
                    if holder is not None and holder != self._holder:
                        raise AllocationError(
                            f'testbed "{self.testbed.id}" is held by '
                            f'"{self._holder}", not by "{holder}"'
                        )
                    self._holder = None
                    self._claim_generation += 1
                    self._releasing = True
                # On a retry the holder was already cleared, so there is nothing
                # to match against; the manager's claim still names who asked.

            # Teardown happens outside the state lock: it can block on hardware.
            # The releasing flag is what keeps a new claim from starting in the
            # window where the old claim's state is still being cleared. It
            # runs under ``_op_lock`` so it cannot interleave with an operation
            # that started on this claim -- the board has one driver at a time.
            # If the teardown fails, the flag stays on: the board is not back in
            # a known state, so it must not be handed to the next run. That is
            # the whole of the failure policy -- an exception must simply skip
            # clearing the flag below.
            with self._op_lock:
                self._teardown()
                with self._lock:
                    self._releasing = False

    def _teardown(self) -> None:
        self.console_close()
        self.dut_consoles_close()
        self.fixture_consoles_close()
        # Host capabilities release in two stages, and the split is what lets a
        # capability keep a port across allocations. Phase 0 closes what *this
        # claim* opened -- USB serial sessions -- before the fixture drivers go
        # down, for the same reason the consoles are closed: a released run must
        # not leave a COM port held against the next one. Phase 1 drops power
        # and stops captures after the drivers, because the DUT must still be
        # powered while its fixtures are being torn down and the PPK2's port
        # stays open either way.
        self.host_release(phase=0)
        if self._switch_registry is None:
            with self._switch_lock:
                switches = list(self._switches.values())
                self._switches.clear()
            for switch in switches:
                switch.close()
        for connection, driver in reversed(self._active_fixtures):
            try:
                driver.teardown(self.testbed, connection)
            except Exception:
                # Teardown is best-effort: one broken fixture must not prevent
                # the others from being released.
                pass
        self._active_fixtures = []
        self.host_release(phase=1)
        # Firmware goes with the claim that brought it: the next run uploads its
        # own, and keeping a finished run's images unpacked is how a lab PC
        # fills up. It also means "uploaded" can never be confused with
        # "uploaded by the run happening now".
        self.firmware.clear()
        # The next claim declares its own fixtures; keeping last run's would let
        # an instrument be opened by a test that never asked for it.
        self._requested_fixtures = []
        # And the probe goes with it, because part of how it is built comes from
        # the package: a device name is a property of the board the image was
        # built for, and the next run's package may say a different one.
        with self._lock:
            self._jlink = None

    # -- preparation ---------------------------------------------------------

    def _jlink_options(self) -> Dict[str, Any]:
        options = self.testbed.runner_option("jlink") or {}
        if not isinstance(options, dict):
            raise TestbedError(
                f'testbed "{self.testbed.id}": "jlink" must be a mapping'
            )
        return options

    def _make_jlink_transport(
        self,
        device: Optional[str] = None,
        speed: Optional[int] = None,
        serial: Optional[str] = None,
    ) -> JLinkTransport:
        """Build a probe transport from this testbed's ``jlink`` settings.

        The overrides exist for ``/debug/probe``: a caller may be checking
        whether a probe answers for a device name the config does not name.
        """
        options = self._jlink_options()
        resolved = resolve_jlink_device(
            configured=device or options.get("device"),
            from_package=self.firmware.in_use().get("jlink_device"),
            platform=self.firmware.in_use().get("platform") or self.testbed.platform,
            sdk_root=self.sdk_root,
        )
        if not resolved:
            raise TestbedError(
                f'testbed "{self.testbed.id}": no J-Link device name. Set '
                f'`jlink.device` in the runner config, or make sure board '
                f'"{self.testbed.platform}" has a JLINK_DEVICE in its rtconfig.py.'
            )

        return JLinkTransport(
            device=str(resolved),
            jlink_exe=find_jlink(options.get("exe") or self.settings.jlink_exe),
            interface=str(options.get("interface", "SWD")),
            speed=int(speed if speed is not None else options.get("speed", 4000)),
            serial=serial or options.get("serial"),
            timeout=float(options.get("timeout", self.settings.jlink_timeout)),
        )

    def _require_own_probe_serial(self, serial: str) -> None:
        """Refuse a probe serial that is not this testbed's own.

        Caller holds ``_op_lock``. A debug request's lease covers one board,
        and its ``_op_lock`` excludes every other operation on that board --
        not on the probe a different serial names. Letting the caller choose a
        serial would therefore reach another board's probe (``-SelectEmuBySN``)
        while that board is under test, so an override may only restate this
        board's own serial. A board whose ``jlink`` block declares none has no
        serial to restate: an override is refused rather than allowed to pick
        a probe.
        """
        own = self._jlink_options().get("serial")
        own = str(own) if own else None
        if own is None:
            raise DebugForbidden(
                f'testbed "{self.testbed.id}" declares no jlink serial; a '
                "serial override would choose a probe this board does not own"
            )
        if str(serial) != own:
            raise DebugForbidden(
                f'testbed "{self.testbed.id}" own probe serial is "{own}", not '
                f'"{serial}"; a serial override may not select another '
                "testbed's probe"
            )

    def jlink(self) -> JLinkTransport:
        """Build (once) the probe transport for this testbed."""
        with self._lock:
            if self._jlink is not None:
                return self._jlink

        if self._jlink_factory is not None:
            transport = self._jlink_factory(self.testbed, self.settings)
            with self._lock:
                self._jlink = transport
            return transport

        transport = self._make_jlink_transport()
        with self._lock:
            self._jlink = transport
        return transport

    def _reset_options(self) -> Dict[str, Any]:
        options = self.testbed.runner_option("reset") or {}
        if not isinstance(options, dict):
            raise TestbedError(
                f'testbed "{self.testbed.id}": "reset" must be a mapping'
            )
        return options

    def _wake_options(self) -> Dict[str, Any]:
        options = self.testbed.runner_option("wake") or {"method": "auto"}
        if not isinstance(options, dict):
            raise TestbedError(
                f'testbed "{self.testbed.id}": "wake" must be a mapping'
            )
        return options

    def _boot_options(self) -> Dict[str, Any]:
        options = self.testbed.runner_option("boot") or {"method": "auto"}
        if not isinstance(options, dict):
            raise TestbedError(
                f'testbed "{self.testbed.id}": "boot" must be a mapping'
            )
        return options

    def boot_mode(self) -> str:
        method = str(self._boot_options().get("method", "auto")).lower()
        if method not in ("auto", "switch"):
            raise TestbedError(
                f'testbed "{self.testbed.id}": unknown boot method "{method}" '
                '(use "auto" or "switch")'
            )
        return method

    def wake_mode(self) -> str:
        method = str(self._wake_options().get("method", "auto")).lower()
        if method not in ("auto", "switch"):
            raise TestbedError(
                f'testbed "{self.testbed.id}": unknown wake method "{method}" '
                '(use "auto" or "switch")'
            )
        return method

    def _create_switch_transport(
        self, switch_id: str, options: Dict[str, Any]
    ) -> SwitchTransport:
        try:
            return SwitchTransport(
                switch_id=switch_id,
                port=options["port"],
                baud=int(options.get("baud", 9600)),
            )
        except (KeyError, TypeError, ValueError) as exc:
            raise TestbedError(
                f'testbed "{self.testbed.id}": invalid configuration for '
                f'switch "{switch_id}" (requires port)'
            ) from exc

    def _switch_reset(self, options: Dict[str, Any]) -> None:
        switch_id = str(options.get("switch", ""))
        channel = options.get("channel")
        duration = options.get("duration")
        switches = self.switches
        if switch_id not in switches:
            raise TestbedError(
                f'testbed "{self.testbed.id}": reset.switch must name an entry '
                'in the runner "switches" mapping'
            )
        try:
            channel = int(channel)
            duration = float(duration)
            if channel < 0 or duration < 0:
                raise ValueError("negative value")
        except (TypeError, ValueError) as exc:
            raise TestbedError(
                f'testbed "{self.testbed.id}": switch reset requires a '
                'non-negative channel and duration'
            ) from exc
        config = switches[switch_id]
        if not isinstance(config, dict):
            raise TestbedError(
                f'testbed "{self.testbed.id}": switch "{switch_id}" must be a mapping'
            )
        if self._switch_registry is not None:
            self._switch_registry.pulse(switch_id, config, channel, duration)
            return
        with self._switch_lock:
            transport = self._switches.get(switch_id)
            if transport is None:
                transport = self._switch_factory(switch_id, config)
                self._switches[switch_id] = transport
            transport.pulse(channel, duration)

    def reset_mode(self) -> str:
        """How this board is reset: ``jlink`` (the default), ``sftool``, ``auto`` or ``manual``.

        ``jlink`` drives the probe; ``sftool`` drives UART reset + soft_reset via
        ``sftool``. The other two touch nothing, and differ in
        what they promise: ``auto`` says the boot happens regardless of us -- a
        UART download ends by running the new image, and opening the console can
        reset the board again -- while ``manual`` says nothing guarantees it and
        a person may have to press the button. Only the second needs an operator
        standing by, and only the second leaves a harness that writes to the
        device racing a boot that could wipe its command.

        The mode is reported to the caller (see :meth:`describe`) rather than
        assumed -- only this side knows which of the three actually happened.

        Validated here, lazily, and deliberately not in :meth:`describe`: a typo
        in the config must fail the run that needs a reset, not ``GET
        /testbeds``, whose caller would report it as an unreachable agent.
        """
        method = str(self._reset_options().get("method", "jlink")).lower()
        if method not in ("jlink", "sftool", "auto", "manual", "switch"):
            raise TestbedError(
                f'testbed "{self.testbed.id}": unknown reset method "{method}" '
                '(use "jlink", "sftool", "auto", "manual" or "switch")'
            )
        return method

    def reset(self, requester: Optional[str] = None) -> str:
        """Reset the board out-of-band and leave it running.

        ``jlink`` drives the debug probe; ``sftool`` drives a UART-only board's
        DTR/RTS reset lines and temporarily suspends any open console stream
        sharing the reset port. ``auto`` and ``manual`` are deliberate no-ops:
        the mode is already known to the caller from the allocation, which lets
        it prompt for the button in ``manual`` mode and stay quiet in ``auto``.

        ``requester`` re-checks the debug lease and the allocation identity
        under ``_op_lock`` immediately before the hardware is driven.
        """
        with self._op_lock:
            self.require_lease_available(requester)
            self._require_allocation_identity(requester)
            mode = self.reset_mode()
            if mode in ("auto", "manual"):
                return ""
            if mode == "switch":
                self._switch_reset(self._reset_options())
                return ""
            if mode == "sftool":
                reset_options = self._reset_options()
                flash_options = self._flash_options()
                reset_port = (
                    reset_options.get("port")
                    or flash_options.get("port")
                    or (self.testbed.console.port if self.testbed.console is not None else None)
                )
                if not reset_port:
                    raise TestbedError(
                        f'testbed "{self.testbed.id}": sftool reset needs '
                        '"reset.port", "flash.port" or a console port to be configured'
                    )
                transport = SftoolTransport(
                    port=str(reset_port),
                    sftool=reset_options.get("sftool") or flash_options.get("sftool"),
                )
                target_key = uart_port_key(str(reset_port))
                shared_streams: List[ConsoleStream] = []
                if (
                    self._console is not None
                    and self.testbed.console is not None
                    and uart_port_key(str(self.testbed.console.port))
                    == target_key
                ):
                    shared_streams.append(self._console)
                for name, config in self.testbed.consoles.items():
                    stream = self._dut_consoles.get(name)
                    if (
                        stream is not None
                        and uart_port_key(str(config.port)) == target_key
                    ):
                        shared_streams.append(stream)
                with self._fixture_lock:
                    for connection in self.testbed.connections:
                        fix_console = connection.options.get("console")
                        fix_port = (
                            fix_console.get("port")
                            if isinstance(fix_console, dict)
                            else None
                        )
                        stream = self._fixture_consoles.get(connection.fixture.spec)
                        if (
                            stream is not None
                            and fix_port
                            and uart_port_key(str(fix_port))
                            == target_key
                        ):
                            shared_streams.append(stream)
                in_use_dir = self.firmware.in_use_path()
                with contextlib.ExitStack() as stack:
                    for stream in shared_streams:
                        stack.enter_context(stream.temporarily_released())
                    return transport.reset(
                        build_dir=in_use_dir,
                        chip=reset_options.get("chip"),
                        memory=reset_options.get("memory"),
                        address=reset_options.get("address"),
                        platform_name=self.firmware.in_use().get("platform") or self.testbed.platform,
                        sdk_root=self.sdk_root,
                    )
            options = self._jlink_options()
            with self._probe_lock:
                return self.jlink().reset(extra_script=options.get("wdt_script"))

    def wake(self, requester: Optional[str] = None) -> None:
        """Wake the board using its configured mechanism under the operation lock."""
        with self._op_lock:
            self.require_lease_available(requester)
            self._require_allocation_identity(requester)
            if self.wake_mode() == "switch":
                self._switch_reset(self._wake_options())

    def _flash_options(self) -> Dict[str, Any]:
        options = self.testbed.runner_option("flash") or {}
        if not isinstance(options, dict):
            raise TestbedError(
                f'testbed "{self.testbed.id}": "flash" must be a mapping'
            )
        return options

    def flash_method(self) -> str:
        """How images reach this board through J-Link, sftool, or UARTburn."""
        method = str(self._flash_options().get("method", "jlink")).lower()
        if method not in ("jlink", "sftool", "uartburn"):
            raise TestbedError(
                f'testbed "{self.testbed.id}": unknown flash method "{method}" '
                '(use "jlink", "sftool" or "uartburn")'
            )
        return method

    def needs_jlink(self) -> bool:
        """Whether operating this testbed at all requires a debug probe.

        True when either half of the preamble goes through the probe. Flashing
        and resetting are chosen independently -- a board downloaded over UART
        but reset by probe is a real configuration -- so a manual reset does not
        by itself mean the probe can be absent.
        """
        return self.flash_method() == "jlink" or self.reset_mode() == "jlink"

    def _open_console_ports(self) -> List[Tuple[str, str]]:
        """``(label, port)`` of the consoles this runtime currently has open."""
        open_ports: List[Tuple[str, str]] = []
        if (
            self._console is not None
            and self._console.is_open
            and self.testbed.console is not None
        ):
            open_ports.append(("the console", str(self.testbed.console.port)))
        for name, config in self.testbed.consoles.items():
            stream = self._dut_consoles.get(name)
            if stream is not None and stream.is_open:
                open_ports.append((f'the DUT console "{name}"', str(config.port)))
        return open_ports

    def flash(
        self,
        build_dir: str,
        requester: Optional[str] = None,
        board: Optional[str] = None,
        firmware_token: Optional[str] = None,
    ) -> str:
        """Program firmware while enforcing the debug lease and allocation identity."""
        with self._op_lock:
            self.require_lease_available(requester)
            self._require_allocation_identity(requester)
            return self._flash_with_boot(
                build_dir, board=board, firmware_token=firmware_token,
                requester=requester,
            )

    def _flash_with_boot(
        self,
        build_dir: str,
        board: Optional[str] = None,
        firmware_token: Optional[str] = None,
        requester: Optional[str] = None,
    ) -> str:
        """Program images and capture the transport output."""
        if not build_dir:
            raise TestbedError("flash needs a build directory")

        with self._op_lock:
            self.forget_program()
            self._last_flash_log = None

            def reset_and_flash():
                reset_mode = self.reset_mode()
                if reset_mode == "switch" or (
                    self.boot_mode() == "switch"
                    and reset_mode not in ("auto", "manual")
                ):
                    self.reset(requester=requester)
                try:
                    output = self._flash_locked(build_dir)
                except Exception as exc:
                    if self._last_flash_log is None:
                        self._last_flash_log = {
                            "name": "flash.log",
                            "data": base64.b64encode(str(exc).encode("utf-8")).decode("ascii"),
                        }
                    raise
                if self._last_flash_log is None and isinstance(output, str):
                    self._last_flash_log = {
                        "name": "flash.log",
                        "data": base64.b64encode(output.encode("utf-8")).decode("ascii"),
                    }
                if firmware_token is not None:
                    self._last_flashed_firmware = firmware_token
                return output

            if self.boot_mode() == "auto":
                return reset_and_flash()

            options = self._boot_options()
            switch_id = str(options.get("switch", ""))
            try:
                channel = int(options.get("channel"))
                if channel < 0:
                    raise ValueError("negative channel")
            except (TypeError, ValueError) as exc:
                raise TestbedError(
                    f'testbed "{self.testbed.id}": switch boot requires a non-negative channel'
                ) from exc
            if switch_id not in self.switches:
                raise TestbedError(
                    f'testbed "{self.testbed.id}": boot.switch must name an entry '
                    'in the runner "switches" mapping'
                )
            config = self.switches[switch_id]
            if not isinstance(config, dict):
                raise TestbedError(
                    f'testbed "{self.testbed.id}": switch "{switch_id}" must be a mapping'
                )
            if self._switch_registry is None:
                raise TestbedError("switch boot requires a shared switch registry")
            return self._switch_registry.with_switch_on(
                switch_id,
                config,
                channel,
                reset_and_flash,
                reset_switch=(str(self._reset_options().get("switch", ""))
                              if self.reset_mode() == "switch" else None),
            )

    def _capture_flash_log(self, log_path: str) -> None:
        """Keep a UARTburn log in memory until the HTTP response is built."""
        try:
            with open(log_path, "rb") as handle:
                data = handle.read()
        except OSError:
            return
        self._last_flash_log = {
            "name": os.path.basename(log_path),
            "data": base64.b64encode(data).decode("ascii"),
        }

    def flash_with_log(
        self, build_dir: str, requester: Optional[str] = None,
        board: Optional[str] = None, firmware_token: Optional[str] = None,
    ) -> Optional[Dict[str, str]]:
        """Detach this flash's log before another operation can replace it."""
        with self._op_lock:
            try:
                self.flash(build_dir, requester=requester, board=board, firmware_token=firmware_token)
                return self._last_flash_log
            finally:
                self._last_flash_log = None

    def _flash_locked(self, build_dir: str) -> str:
        """The flash itself; caller holds ``_op_lock``."""
        method = self.flash_method()

        if method == "jlink":
            with self._probe_lock:
                return self.jlink().flash(build_dir)

        if method in ("sftool", "uartburn"):
            flash_options = self._flash_options()
            flash_port = flash_options.get("port")
            if flash_port is None and self.testbed.console is not None:
                flash_port = self.testbed.console.port
            if flash_port is None:
                raise TestbedError(
                    f'testbed "{self.testbed.id}": {method} flashing needs '
                    '"flash.port" or a console port to be configured'
                )
            # The download and a console cannot be open on one port at once. The
            # main console used to be the only one this could happen to; a named
            # DUT console is another reader of the board and joins the same set.
            flash_port_key = uart_port_key(str(flash_port))
            for label, port in self._open_console_ports():
                if uart_port_key(str(port)) == flash_port_key:
                    raise TestbedError(
                        f'testbed "{self.testbed.id}": {label} is open on '
                        f"{port}, which is also the download port; close the "
                        "console before flashing over UART"
                    )
            if method == "uartburn":
                timestamp = time.strftime("%Y%m%d%H%M%S", time.localtime())
                agent_dir = os.path.dirname(os.path.abspath(__file__))
                log_path = os.path.join(
                    agent_dir, f"{self.testbed.id}_{timestamp}.txt"
                )
                try:
                    output = UartburnTransport(
                        port=flash_port,
                        baud=int(flash_options.get("baud", 1000000)),
                        uartburn_exe=flash_options.get("uartburn_exe"),
                        log_path=log_path,
                        sdk_root=self.sdk_root,
                    ).flash(build_dir)
                    return output
                except Exception:
                    self._capture_flash_log(log_path)
                    raise
                finally:
                    self._capture_flash_log(log_path)
                    try:
                        os.remove(log_path)
                    except FileNotFoundError:
                        pass
            transport = SftoolTransport(
                port=flash_port,
                sftool=flash_options.get("sftool"),
            )
            if "verify" in flash_options:
                return transport.flash(build_dir, verify=flash_options["verify"])
            return transport.flash(build_dir)

        raise AssertionError(f"unreachable flash method {method!r}")

    def read_memory(
        self, address: int, length: int, requester: Optional[str] = None
    ) -> bytes:
        """Read target memory through this testbed's probe.

        A board that declares neither a probe flash/reset nor a ``jlink`` block
        has not said a probe is attached; guessing one would reach for hardware
        the lab did not declare. An empty ``jlink: {}`` is a declaration -- the
        probe is there and the defaults apply -- so presence is checked by key,
        not by the truthiness of the options.

        ``requester`` re-checks the debug lease and the allocation identity
        under ``_op_lock`` before the probe is driven: a memory read touches the
        board just as a flash does, so a debug session holding the lease must
        not be read from under it, and a request that queued for a released
        allocation must not reach the next owner's board.
        """
        declared = self.testbed.runner_option("jlink") is not None
        if not self.needs_jlink() and not declared:
            raise TestbedError(
                f'testbed "{self.testbed.id}": reading memory needs a J-Link '
                'probe; declare a "jlink" block or a probe flash/reset for '
                "this testbed"
            )
        with self._op_lock:
            self.require_lease_available(requester)
            self._require_allocation_identity(requester)
            with self._probe_lock:
                return self.jlink().read_memory(address, length)

    def setup_fixtures(self) -> None:
        """Prepare every fixture this testbed declares."""
        for connection in self.testbed.connections:
            driver = driver_for(connection)
            try:
                driver.setup(self.testbed, connection)
            except LabAgentError:
                raise
            except Exception as exc:
                raise TestbedError(
                    f'testbed "{self.testbed.id}": setting up fixture '
                    f'"{connection.fixture.spec}" failed: {exc}'
                ) from exc
            self._active_fixtures.append((connection, driver))

    def prepare(
        self,
        build_dir: Optional[str] = None,
        reset: bool = True,
        requester: Optional[str] = None,
        board: Optional[str] = None,
        firmware_token: Optional[str] = None,
    ) -> Optional[Dict[str, str]]:
        """Prepare fixtures and firmware under the allocation and debug guards."""
        with self._op_lock:
            self.require_lease_available(requester)
            self._require_allocation_identity(requester)
            self.forget_program()
            self.setup_fixtures()
            flash_log = None
            if build_dir:
                flash_log = self.flash_with_log(
                    build_dir, requester=requester, board=board,
                    firmware_token=firmware_token,
                )
            if reset and (
                not build_dir
                or self.reset_mode() in ("auto", "manual")
                or self.reset_mode() != "switch" and self.boot_mode() != "switch"
            ):
                self.reset(requester=requester)
            return flash_log

    # -- debug session -------------------------------------------------------
    #
    # Driven by ``/debug/*`` rather than by a test run. They share the console
    # and probe machinery with tests -- one implementation, so a bench problem
    # found in a test reproduces here -- but they are gated on the debug lease
    # instead of an allocation.

    def debug_open_check(self, holder: str) -> List[Dict[str, Any]]:
        """Open and close every declared console of this board once.

        A stream that is already open is reported and left open: the check is
        for the wiring, and closing a stream someone is reading would turn a
        diagnostic into an outage.

        The whole check runs under ``_op_lock`` and re-validates the lease
        there, because opening a port can take a while and a lease released in
        the meantime must not leave a port open on a board nobody owns.
        """
        with self._op_lock:
            self.require_debug_lease(holder)

            targets: List[Tuple[str, str]] = []
            if self.testbed.console is not None:
                targets.append(("dut", str(self.testbed.console.port)))
            for name, config in sorted(self.testbed.consoles.items()):
                targets.append((name, str(config.port)))

            results: List[Dict[str, Any]] = []
            for name, port in targets:
                stream = "dut" if name == "dut" else f"dut:{name}"
                entry: Dict[str, Any] = {"console": name, "port": port, "ok": True}
                already_open = (
                    self._console is not None
                    if stream == "dut"
                    else name in self._dut_consoles
                )
                if already_open:
                    entry["already_open"] = True
                    results.append(entry)
                    continue
                try:
                    self.console_open(stream)
                except Exception as exc:  # noqa: BLE001 - reported per port
                    entry["ok"] = False
                    entry["error"] = str(exc)
                    results.append(entry)
                    continue
                try:
                    self.console_close(stream)
                except Exception as exc:  # noqa: BLE001 - reported per port
                    entry["ok"] = False
                    entry["error"] = str(exc)
                results.append(entry)
            return results

    def debug_probe(
        self,
        action: str,
        *,
        holder: str,
        device: Optional[str] = None,
        speed: Optional[int] = None,
        serial: Optional[str] = None,
        address: Optional[int] = None,
        length: Optional[int] = None,
        script: Optional[str] = None,
    ) -> Dict[str, Any]:
        """Run one probe action for a debug client.

        The ``debug.allow_destructive`` policy is checked in the HTTP layer:
        it belongs to the agent process, while this method only knows what its
        own board can do. ``holder`` is required here so the lease cannot be
        bypassed by an in-process caller.

        The whole action runs under ``_op_lock``, and the lease is re-validated
        there immediately before the probe is driven: the HTTP layer's check
        can be stale by the time this request gets the board, and a lease
        released or taken by someone else in the meantime must refuse it.

        A ``serial`` override may only restate the serial of *this* testbed's
        own probe. ``device`` and ``speed`` widen the session settings, but a
        different serial would move the session onto another board's probe --
        reachable from this request's lease, which is why it is refused rather
        than honoured.
        """
        # The early check keeps the historical answer for an unknown caller and
        # rejects a stale request without waiting on the operation lock; the
        # copy inside the lock is the binding one.
        self.require_debug_lease(holder)
        if action not in ("connect", "halt", "regs", "read", "reset", "script"):
            raise LabAgentError(f'Unknown probe action "{action}"')
        # Parameters are checked before a probe session is built, so a bad
        # request does not depend on this machine having a J-Link.
        if action == "read" and (address is None or length is None):
            raise LabAgentError('probe "read" needs an address and a length')
        if action == "script" and not script:
            raise LabAgentError('probe "script" needs a script path')

        with self._op_lock:
            self.require_debug_lease(holder)
            if serial is not None:
                self._require_own_probe_serial(serial)
            with self._probe_lock:
                if device is None and speed is None and serial is None:
                    # The board's own session, shared with flashing and the test
                    # seam. An override means "check this probe/setting", which
                    # is a separate, deliberately uncached session.
                    transport = self.jlink()
                else:
                    transport = self._make_jlink_transport(device, speed, serial)

                if action == "connect":
                    # Read-only commands: connect and regs issue only inspection
                    # scripts. Whether the J-Link session halts the core is
                    # probe/firmware dependent and has not been verified here; an
                    # explicit halt remains its own action.
                    return {
                        "output": transport.run_script(
                            transport.preamble() + ["exit"], "connect"
                        )
                    }
                if action == "halt":
                    return {
                        "output": transport.run_script(
                            transport.preamble() + ["h", "exit"], "halt"
                        )
                    }
                if action == "regs":
                    return {
                        "output": transport.run_script(
                            transport.preamble() + ["regs", "exit"], "regs"
                        )
                    }
                if action == "reset":
                    # The probe route is the explicit "drive the probe" path, so
                    # it resets even on a board configured for auto/manual reset;
                    # the watchdog pre-script still applies.
                    return {
                        "output": transport.reset(
                            extra_script=self._jlink_options().get("wdt_script")
                        )
                    }
                if action == "read":
                    data = transport.read_memory(int(address), int(length))
                    return {
                        "address": int(address),
                        "length": int(length),
                        "data_base64": base64.b64encode(data).decode("ascii"),
                    }
                if action == "script":
                    # A script file runs verbatim and may erase or load an
                    # image, so what was last programmed no longer describes the
                    # board. Cleared before the run, so a script that fails
                    # halfway still leaves the identity unknown -- the same rule
                    # the flash path follows.
                    self.forget_program()
                    return {"output": transport.run_script_file(script)}

        raise AssertionError(f"unreachable probe action {action!r}")

    # -- console -------------------------------------------------------------
    #
    # A console is addressed by a stream name: "dut" is the main console,
    # "dut:<name>" one the binding declares for the same board, and any other
    # name an instrument fixture. The dispatch lives here so the HTTP route and
    # an in-process caller agree on what a stream name means.

    def console_open(self, stream: str = "dut") -> None:
        # Opening a port is a hardware operation: it must not interleave with a
        # flash, a probe session or a lease cleanup on the same board.
        with self._op_lock:
            if stream == "dut":
                self._open_main_console()
                return
            if stream.startswith("dut:"):
                self._open_dut_console(stream.split(":", 1)[1])
                return
            self.fixture_console_open(stream)

    def _open_main_console(self) -> None:
        if self._console is not None:
            if not self._console.is_open:
                self._console.start(flush_input=False)
            return
        if self.testbed.console is None:
            raise TestbedError(
                f'testbed "{self.testbed.id}" has no console port configured'
            )

        stream = ConsoleStream(
            self._console_factory(self.testbed),
            max_buffer=self.settings.max_buffer,
            poll=self.settings.console_poll,
        )
        stream.start()
        self._console = stream

    def _open_dut_console(self, name: str) -> None:
        """Open one named DUT console, creating its stream on first use.

        No allocation gate: the console belongs to the board under test, not to
        an instrument the allocation has to declare. The binding is the gate --
        a name it does not declare is refused with the names it does.
        """
        _named_console_config(self.testbed, name)
        with self._dut_console_lock:
            if name in self._dut_consoles:
                existing = self._dut_consoles[name]
                if not existing.is_open:
                    existing.start(flush_input=False)
                return
            stream = ConsoleStream(
                self._named_console_factory(self.testbed, name),
                max_buffer=self.settings.max_buffer,
                poll=self.settings.console_poll,
            )
            stream.start()
            self._dut_consoles[name] = stream

    def console_close(self, stream: str = "dut") -> None:
        with self._op_lock:
            if stream == "dut":
                console, self._console = self._console, None
                if console is not None:
                    console.stop()
                return
            if stream.startswith("dut:"):
                name = stream.split(":", 1)[1]
                _named_console_config(self.testbed, name)
                # ``stop()`` closes the port only after its reader has exited, so
                # the lock is held across it: a reopen must not find the port busy.
                with self._dut_console_lock:
                    console = self._dut_consoles.pop(name, None)
                    if console is not None:
                        console.stop()
                return
            self.fixture_console_close(stream)

    def dut_consoles_close(self) -> None:
        with self._op_lock:
            with self._dut_console_lock:
                streams = list(self._dut_consoles.values())
                self._dut_consoles.clear()
                for console in streams:
                    console.stop()

    def _require_console(self, stream: str = "dut") -> ConsoleStream:
        if stream == "dut":
            if self._console is None:
                raise TestbedError(
                    f'testbed "{self.testbed.id}": console is not open'
                )
            return self._console
        if stream.startswith("dut:"):
            name = stream.split(":", 1)[1]
            _named_console_config(self.testbed, name)
            with self._dut_console_lock:
                console = self._dut_consoles.get(name)
            if console is None:
                raise TestbedError(
                    f'testbed "{self.testbed.id}": DUT console "{name}" is not open'
                )
            return console
        return self._require_fixture_console(stream)

    def console_read(
        self, cursor: int, timeout: float, stream: str = "dut"
    ) -> Tuple[str, int]:
        # A read blocks for its timeout, so a write started meanwhile would be
        # interleaved with it on the port; one operation at a time.
        with self._op_lock:
            return self._require_console(stream).read_from(cursor, timeout)

    def console_write(self, data: str, stream: str = "dut") -> None:
        with self._op_lock:
            self._require_console(stream).write(data)

    def console_send_line(self, line: str, stream: str = "dut") -> None:
        with self._op_lock:
            self._require_console(stream).write(line + "\r\n")

    @property
    def console_cursor(self) -> int:
        with self._op_lock:
            return self._require_console().cursor

    @property
    def console_transcript(self) -> str:
        with self._op_lock:
            return self._require_console().transcript

    # -- instrument consoles -------------------------------------------------
    #
    # A fixture with a console is an instrument the test drives -- a peer board,
    # in this first use. It is deliberately not a console on the DUT's stream:
    # a test must not be able to mistake the two, and the two are opened and
    # closed independently. Addressing a stream by fixture name also keeps the
    # test out of the binding: the port number never leaves this file.

    def fixture_console_open(self, spec: str) -> None:
        with self._op_lock:
            self._fixture_console_open_locked(spec)

    def _fixture_console_open_locked(self, spec: str) -> None:
        connection = self._instrument_connection(spec)
        # Keyed by the *connection's* spec, not by what the caller wrote: the
        # bare name and a pinned instance are two spellings of one port, and two
        # ConsoleStreams on one serial port split or drop bytes unpredictably.
        key = connection.fixture.spec
        with self._fixture_lock:
            # Checked under the lock so a release that already tore the consoles
            # down cannot be outlived by this open.
            #
            # It cannot tell *which* allocation this request belongs to: the
            # console routes carry no claim identity, so a request abandoned by
            # an earlier round can still open the stream of a newer one that
            # re-declared the same fixture. That is bounded and benign -- the
            # open is idempotent (the new round would open the same stream), it
            # only starts the agent's retention sooner, and the next release
            # closes it. Removing the window entirely needs the client to send
            # its claim, i.e. a protocol addition.
            if self._holder is None:
                raise TestbedError(
                    f'testbed "{self.testbed.id}" is not allocated; refusing to '
                    f'open the console of fixture "{key}"'
                )
            if key in self._fixture_consoles:
                existing = self._fixture_consoles[key]
                if not existing.is_open:
                    existing.start(flush_input=False)
                return
            requested = [parse_fixture_ref(entry) for entry in self._requested_fixtures]
            if not any(need.accepts(connection.fixture) for need in requested):
                declared = ", ".join(entry for entry in self._requested_fixtures) or "none"
                raise TestbedError(
                    f'testbed "{self.testbed.id}": fixture "{connection.fixture.spec}" '
                    f"was not requested by this allocation (requested: {declared})"
                )

            # Validate the port here rather than only inside the default factory:
            # the factory is a test seam, and a binding mistake must be caught on
            # the real path even when the seam is replaced.
            _fixture_console_config(connection)

            # Held across start() on purpose: it opens a port and starts a
            # thread, and a release must not slip in between that and the
            # registration below.
            stream = ConsoleStream(
                self._fixture_console_factory(self.testbed, connection),
                max_buffer=self.settings.max_buffer,
                poll=self.settings.console_poll,
            )
            stream.start()
            self._fixture_consoles[key] = stream

    def fixture_console_close(self, spec: str) -> None:
        with self._op_lock:
            self._fixture_console_close_locked(spec)

    def _fixture_console_close_locked(self, spec: str) -> None:
        key = self._instrument_connection(spec).fixture.spec
        # ``stop()`` closes the port only after its reader thread has exited, so
        # the lock is held across it: a reopen that slipped in after the pop but
        # before the port was released would fail on Windows (port still busy).
        with self._fixture_lock:
            stream = self._fixture_consoles.pop(key, None)
            if stream is not None:
                stream.stop()

    def fixture_consoles_close(self) -> None:
        with self._op_lock:
            with self._fixture_lock:
                streams = list(self._fixture_consoles.values())
                self._fixture_consoles.clear()
                for stream in streams:
                    stream.stop()

    def fixture_console_read(
        self, spec: str, cursor: int, timeout: float
    ) -> Tuple[str, int]:
        with self._op_lock:
            return self._require_fixture_console(spec).read_from(cursor, timeout)

    def fixture_console_write(self, spec: str, data: str) -> None:
        with self._op_lock:
            self._require_fixture_console(spec).write(data)

    def _require_fixture_console(self, spec: str) -> ConsoleStream:
        key = self._instrument_connection(spec).fixture.spec
        with self._fixture_lock:
            stream = self._fixture_consoles.get(key)
        if stream is None:
            raise TestbedError(
                f'testbed "{self.testbed.id}": the console of fixture "{key}" '
                "is not open"
            )
        return stream

    def _instrument_connection(self, spec: str) -> Connection:
        """Find the connection an instrument stream name refers to.

        The client may name the fixture (``ble_peer``) or pin one of several
        instances (``ble_peer:peer1``). A pinned name must match exactly -- the
        same rule as ``FixtureRef.accepts``, so asking for ``peer2`` can never
        reach ``peer1`` under another spelling. Only an unpinned name falls back
        to the testbed's single connection of that type.

        The caller's spec is matched with :meth:`FixtureRef.accepts`: a bare
        name, a bus instance, a capability list (``bt_peer:ble,classic``) and an
        instance pin (``bt_peer@peer1:ble``) all resolve here, and an exact spec
        wins over a connection that merely satisfies it.
        """
        wanted = None
        try:
            wanted = parse_fixture_ref(spec)
        except BindingError as exc:
            # A caller-supplied name that cannot be parsed is a bad request, not
            # an agent failure: LabAgentError maps to 400, where a BindingError
            # would fall through to a 500 and a server-side stack trace.
            raise LabAgentError(
                f'testbed "{self.testbed.id}": "{spec}" is not a fixture name: {exc}'
            ) from exc
        # The exact spec first: a lab may wire both `bt_peer:ble` and
        # `bt_peer:ble,classic`, and a case that named one of them means that
        # one. Only when nothing matches exactly does `accepts()` decide, which
        # is what lets a richer instrument serve a case asking for less.
        exact = [c for c in self.testbed.connections if c.fixture.spec == wanted.spec]
        matching = exact or [
            c for c in self.testbed.connections if wanted.accepts(c.fixture)
        ]
        offered = ", ".join(c.fixture.spec for c in self.testbed.connections) or "none"
        if len(matching) == 1:
            return matching[0]
        if not matching:
            raise TestbedError(
                f'testbed "{self.testbed.id}" has no fixture "{wanted.spec}" '
                f"(it offers: {offered})"
            )
        raise TestbedError(
            f'testbed "{self.testbed.id}" offers several fixtures that satisfy '
            f'"{wanted.spec}" '
            f"({', '.join(c.fixture.spec for c in matching)}); pin one with "
            "'name@instance'"
        )

    # -- host-side capabilities ----------------------------------------------
    #
    # usb_host, ppk2 and logic_analyzer belong to the testbed, not to a fixture
    # driver: none has a console, a line protocol or anything to build. They are
    # still gated on the allocation, because each drives hardware the agent
    # shares with every other testbed on the machine. Which capability exists,
    # which exceptions it raises and which lifecycle method it runs come from
    # :data:`~lab_agent.host_capabilities.HOST_CAPABILITIES`; everything below
    # is the same for all of them.

    def _host_slot(self, name: str) -> _HostSlot:
        slot = self._hosts.get(name)
        if slot is None:
            # A fixture name the table does not know is a caller's mistake --
            # code, not configuration -- so it raises here rather than quietly
            # building a service for a capability that does not exist.
            raise TestbedError(
                f'"{name}" is not a host capability '
                f"({', '.join(self._hosts) or 'none'})"
            )
        return slot

    def _host_gate_locked(self, slot: _HostSlot) -> Tuple[int, bool]:
        """Refuse unless this allocation declared the capability.

        Reads the runtime's own state under ``_lock`` and nothing about the
        capability, so it is safe both before the capability's lock is taken
        (the fast refusal) and under it (the binding check).

        Both halves matter. The allocation must be active, and the binding must
        actually wire the capability: an explicit ``testbed_id`` allocation can
        name a fixture the binding does not offer, and falling back to default
        options would let it drive hardware nobody declared.

        A live debug lease stands in for the allocation. The lease is what
        powered the bench, its holder is the only user of the board, and a
        session that could not read the supply it just turned on would be
        useless. The routes carry no holder, so the live lease itself is the
        permission, and the fixture list does not apply either: a debug session
        never declares one.

        Returns ``(generation, holder_is_none)``: the claim snapshot a caller
        compares once it holds the locks it waited for. A lease holding the
        board leaves ``_holder`` empty, so the generation alone cannot tell the
        two states apart for a reader that wants to describe them; the pair is
        what :meth:`host_call` carries from its first gate to its second.
        """
        capability = slot.capability
        with self._lock:
            holder = self._holder
            requested = list(self._requested_fixtures)
            lease = self._debug_lease
            snapshot = (self._claim_generation, holder is None)
        if holder is None:
            if lease is not None and lease.expires_at > time.monotonic():
                return snapshot
            raise capability.not_allocated(
                f'testbed "{self.testbed.id}" is not allocated; its '
                f'"{capability.name}" view belongs to the run holding the testbed'
            )
        if not _wires(self.testbed, capability.name):
            raise capability.not_requested(
                f'testbed "{self.testbed.id}" does not wire fixture '
                f'"{capability.name}" in its binding'
            )
        if not _requests_fixture(requested, capability.name):
            declared = ", ".join(requested) or "none"
            raise capability.not_requested(
                f'testbed "{self.testbed.id}" allocation did not request fixture '
                f'"{capability.name}" (requested: {declared})'
            )
        return snapshot

    def _host_prepare(self, slot: _HostSlot, service: Any, *, always: bool = False) -> None:
        """Run the capability's prepare hook, if it has one.

        The hook runs with no capability lock held. It may have to read another
        capability's ports, which takes that capability's lock, and holding two
        of them is the one thing this module's locking is arranged to avoid.
        ``prepare_lock`` serializes the hook itself, so a service is never
        prepared by two threads at once; it is reentrant only so that a hook
        which comes back through the runtime for its own capability runs once
        rather than recursing or deadlocking.

        A hook that raises leaves the capability unprepared, so the next caller
        retries: preparation only updates state, so a retry is safe.
        """
        capability = slot.capability
        if capability.prepare is None:
            return
        with slot.prepare_lock:
            if slot.preparing or (slot.prepared and not always):
                return
            slot.preparing = True
            try:
                capability.prepare(self, service)
            finally:
                slot.preparing = False
            slot.prepared = True

    def _host_service(self, slot: _HostSlot) -> Any:
        """The service, built on first use and prepared."""
        with slot.lock:
            service = slot.built()
        self._host_prepare(slot, service)
        return service

    def host_service(self, name: str) -> Any:
        """The testbed's service for one capability, built on first use.

        Not gated: ``capabilities`` has to answer even for a testbed nobody
        holds, because that is how a client discovers it should not have asked.
        """
        return self._host_service(self._host_slot(name))

    def host_capabilities(self, name: str) -> Dict[str, Any]:
        """What one capability's backend can do. Never gated."""
        return self.host_service(name).capabilities()

    def host_for_request(self, name: str) -> Any:
        """The service for a route that needs an allocated, declared testbed.

        Gated again after preparation, for the same reason :meth:`host_call`
        does: preparing runs outside the capability's lock, so a release can
        act between the first check and the return.
        """
        slot = self._host_slot(name)
        with slot.lock:
            self._host_gate_locked(slot)
        service = self._host_service(slot)
        with slot.lock:
            self._host_gate_locked(slot)
        return service

    def host_call(
        self,
        name: str,
        action: Callable[[Any], Any],
        *,
        exclusive: bool = False,
    ) -> Any:
        """Gate, then run ``action(service)`` under the teardown lock.

        The gate alone would leave a window where a release acts between the
        check and the command -- powers the board off, closes a session, stops
        a capture. Holding the capability's lock across both makes an action
        either happen entirely before teardown or see the released testbed and
        fail.

        The gate runs twice: once before the capability's lock, so a command
        that arrives while the capability is being brought up is refused at
        once instead of queueing behind the power-up, and again with the lock
        held, because building and preparing the service happens outside it and
        a release can slip in during that. The second check is what keeps the
        action itself on a live claim.

        The first gate also records which claim the command was issued under.
        Waiting for ``_op_lock`` can outlast that claim -- a release and a new
        allocation fit in the wait -- and the second gate alone would then pass
        for the *new* owner. The generation snapshot makes that case a
        ``not_allocated`` refusal instead of a command reaching someone else's
        board.

        ``exclusive`` makes the action wait for the board's operation lock
        before anything else, once the fast gate has passed. A supply command
        belongs there: it changes the power the board runs on, and a flash must
        not overlap the supply dropping off -- the write would fail for a
        reason the test cannot see. The order (``_op_lock``, then the
        capability's lock) is the one :meth:`allocate` uses when it powers the
        bench up, so the two cannot deadlock, and waiting is the same semantics
        a console or flash request gets: it queues rather than being refused.
        The gate runs before ``_op_lock`` too, so a supply command that arrives
        while the allocation is still powering the bench answers
        ``not_allocated`` at once instead of queueing behind the very power-up
        that has not published the claim yet. ``status`` and ``measure/start``
        are deliberately not exclusive -- measuring current through a flash is
        a legitimate use, not a conflict.
        """
        slot = self._host_slot(name)
        issued_under = self._host_gate_locked(slot)
        if exclusive:
            with self._op_lock:
                return self._host_call_locked(slot, action, issued_under)
        return self._host_call_locked(slot, action, issued_under)

    def _host_call_locked(
        self,
        slot: _HostSlot,
        action: Callable[[Any], Any],
        issued_under: Tuple[int, bool],
    ) -> Any:
        # The first refusal already happened in ``host_call``, before the
        # capability's lock: a command that arrives while the capability is
        # being brought up (a power-up holds that lock for as long as the
        # supply takes to enumerate) answers "not allocated" rather than
        # queueing behind it. What remains here is the binding answer under the
        # lock, so a release that slipped in while this call waited is refused.
        service = self._host_service(slot)
        try:
            with slot.lock:
                # Compare the claim before re-gating: a command that queued
                # across a release and a new allocation passes the gate for the
                # new owner, and must be told it lost its claim instead of the
                # new owner's fixture list being reported as its own fault.
                with self._lock:
                    current = (self._claim_generation, self._holder is None)
                if current != issued_under:
                    raise slot.capability.not_allocated(
                        f'testbed "{self.testbed.id}" allocation changed while '
                        f'this "{slot.capability.name}" command waited; it '
                        "belongs to the previous claim and is refused"
                    )
                self._host_gate_locked(slot)
                return action(service)
        finally:
            if slot.capability.name == PPK2_FIXTURE:
                self._register_ppk2_ports()

    def host_ports(self, name: str) -> Tuple[str, ...]:
        """Ports on which this capability currently answers.

        Read from the service's own ``status``, because a port declared as
        ``auto`` exists only once the service has opened the device. It is the
        generic accessor a ``prepare`` hook uses to read another capability
        without calling that capability's ``host_service``. An unbuilt service
        reports none, so building it is left to whoever needs it. A service
        with no ``status`` (a stand-in injected by a test, or a capability that
        has no port at all) reports none too: this is called from a prepare
        hook, where raising would turn a ``capabilities`` 200 into a 500.
        """
        slot = self._host_slot(name)
        with slot.lock:
            service = slot.existing()
            if service is None:
                return ()
            status = getattr(service, "status", None)
            if status is None:
                return ()
            payload = status()
        port = payload.get("port") if isinstance(payload, Mapping) else None
        return (str(port),) if port else ()

    def host_allocate(self) -> None:
        """Bring every capability up for a new allocation.

        A PPK2-powered bench is powered here, not on first use: the board has
        no other supply, so a console or unity run needs it too. A capability
        whose binding does not wire it is skipped rather than built, so a bench
        without the instrument pays nothing. A failure propagates: the caller
        rolls the claim back, because a run that cannot power the board cannot
        do anything else either.
        """
        for capability in HOST_CAPABILITIES:
            method = capability.on_allocate
            if method is None or not _wires(self.testbed, capability.name):
                continue
            slot = self._host_slot(capability.name)
            service = self._host_service(slot)
            with slot.lock:
                getattr(service, method)()
        # A prepare hook may depend on state that only exists once the
        # capability has been brought up (a port declared as ``auto``, for
        # example), so the hooks are re-run after the allocation claimed what
        # it wires. No capability lock is held while a hook runs; each hook
        # reads at most one other capability's ports, one lock at a time.
        for capability in HOST_CAPABILITIES:
            if capability.prepare is None:
                continue
            slot = self._host_slot(capability.name)
            with slot.lock:
                service = slot.existing()
            if service is not None:
                self._host_prepare(slot, service, always=True)
        self._register_ppk2_ports()

    def _register_ppk2_ports(self) -> None:
        """Publish every interface of this testbed's PPK2 to the registry.

        The dynamic entry is replaced per testbed, so a re-plugged device that
        re-enumerates on new ports drops the old ones instead of reserving them
        forever. A capability without the method (a stand-in in a test) simply
        publishes nothing beyond its static binding ports.
        """
        slot = self._hosts.get(PPK2_FIXTURE)
        if slot is None:
            return
        with slot.lock:
            service = slot.existing()
        ports: Tuple[str, ...] = ()
        if service is not None:
            getter = getattr(service, "ppk2_reserved_ports", None)
            if getter is not None:
                try:
                    ports = tuple(getter())
                except Exception:  # noqa: BLE001 - reservation is best effort
                    logger.warning(
                        'testbed "%s": reading the PPK2 ports failed',
                        self.testbed.id,
                        exc_info=True,
                    )
        ppk2_registry.reserve(self.testbed.id, ports)

    def host_release(self, phase: int) -> None:
        """Run the release hook of every capability in one teardown phase.

        Split by phase rather than called once so that a serial session a claim
        opened is closed *before* the fixture drivers go down, while power and
        captures are dropped *after* them -- see :meth:`_teardown`.
        """
        for capability in HOST_CAPABILITIES:
            if capability.teardown_phase != phase or capability.on_release is None:
                continue
            slot = self._host_slot(capability.name)
            with slot.lock:
                service = slot.existing()
                if service is not None:
                    getattr(service, capability.on_release)()

    def host_shutdown(self) -> None:
        """Stop every capability that needs it, in table order, on shutdown.

        ``release`` has already dropped power and stopped captures; this is the
        agent process exiting, so it closes what the next allocation would
        otherwise keep open -- the PPK2's serial port in particular.

        Each capability is stopped on its own: this is the last thing that
        happens before the process ends, and one device refusing to close must
        not leave the next one open. The failure is logged, because a silent
        ``except`` here would be a port held with nothing to point at.
        """
        for capability in HOST_CAPABILITIES:
            method = capability.on_shutdown
            if method is None:
                continue
            slot = self._host_slot(capability.name)
            try:
                with slot.lock:
                    service = slot.existing()
                    if service is not None:
                        getattr(service, method)()
            except Exception:
                logger.exception(
                    'host capability "%s" failed to shut down', capability.name
                )
        ppk2_registry.clear(self.testbed.id)

    def set_host_factory(
        self, name: str, factory: Callable[[TestBed], Any]
    ) -> None:
        """Swap the factory behind one capability, for tests without hardware.

        Only allowed before the service exists: replacing a built service would
        leave the old one's ports and sessions unmanaged.
        """
        slot = self._host_slot(name)
        with slot.lock:
            if slot.existing() is not None:
                raise TestbedError(
                    f'testbed "{self.testbed.id}": the "{name}" service is '
                    "already built; inject its factory before first use"
                )
            slot.factory = factory

    # -- reporting -----------------------------------------------------------
    def describe(self) -> Dict[str, Any]:
        testbed = self.testbed
        # Read leniently on purpose: a malformed "reset" block is
        # reset_mode()'s to report at the moment a reset is asked for. Raising
        # here instead would fail GET /testbeds, and the SDK side reports that
        # as an unreachable agent -- a misleading symptom for a typo.
        reset_options = testbed.runner_option("reset")
        reset = (
            str(reset_options.get("method", "jlink")).lower()
            if isinstance(reset_options, dict)
            else "jlink"
        )
        return {
            "id": testbed.id,
            "platform": testbed.platform,
            "platforms": testbed.supported_platforms,
            "runner": testbed.runner,
            "fixtures": [fixture.spec for fixture in testbed.fixtures],
            "muxes": [mux.id for mux in testbed.muxes],
            "console": (
                {"port": testbed.console.port, "baud": testbed.console.baud}
                if testbed.console
                else None
            ),
            # The DUT's extra consoles, so the SDK side can refuse a test that
            # asks for one this board does not have before it builds anything.
            "consoles": [
                {"name": name, "port": config.port, "baud": config.baud}
                for name, config in sorted(testbed.consoles.items())
            ],
            "busy": self.busy,
            "holder": self.holder,
            "console_open": self._console is not None and self._console.is_open,
            # Instruments are not testbeds, but a control plane still needs to
            # see which ones are talking: a stuck peer console looks exactly
            # like a quiet one until someone asks.
            "fixture_consoles": sorted(self._fixture_consoles),
            # Surfaced so a control plane can tell three kinds of lab apart: one
            # that can power-cycle a wedged board, one that can only reset it
            # through the probe, and one where a person presses the button.
            "relay_available": False,
            "reset": reset,
            # Additive fields for ``sdk.py debug``: who holds the board for
            # debugging, and what was last programmed onto it. ``program`` is
            # in-memory, so it is ``None`` after an agent restart -- the board's
            # content is then genuinely unknown.
            "debug_lease": self.debug_lease_info(),
            "program": self.program_info(),
        }


@dataclass
class RoleRequest:
    """One role's half of an allocation request.

    ``role`` is the name the client will index the answer by; the agent keeps it
    only as a key, which is why it is the client that chooses it. The rest has
    the same meaning it has always had for a single testbed: which platform and
    which fixtures this end needs, and optionally which board to pin.
    """

    role: str
    platform: Optional[str] = None
    fixtures: List[str] = None  # type: ignore[assignment]
    testbed_id: Optional[str] = None

    def __post_init__(self) -> None:
        if self.fixtures is None:
            self.fixtures = []


@dataclass
class AllocationRequest:
    """What a client asks for: the roles it needs, allocated together.

    A single-DUT test sends one role, and then this is the request it always
    was. Several roles are only satisfiable from a lab-declared pair; ``pair``
    may name one, and is otherwise left to the agent.
    """

    roles: List[RoleRequest] = field(default_factory=list)
    pair: Optional[str] = None
    holder: Optional[str] = None


@dataclass
class Allocation:
    """One claimed group: the name it is released by, and the board per role."""

    group: str
    duts: Dict[str, "TestBedRuntime"]
    pair: Optional[str] = None


@dataclass
class _GroupClaim:
    """What the agent remembers about one allocation, for the release to find.

    The runtimes carry their own holder, but not the fact that they were handed
    out *together*: releasing a group has to know which boards to give back, and
    releasing one member has to know the group is no longer whole.
    """

    group: str
    holder: str
    members: Dict[str, str]
    #: True while a release of this claim is running. Guarded by the manager
    #: lock; a second release of the same group is refused rather than racing
    #: the first one's stale member list.
    releasing: bool = False


class LabManager:
    """Owns every testbed on this machine and hands them out one at a time."""

    def __init__(
        self,
        config,
        sdk_root: Optional[str] = None,
        console_factory: Optional[Callable[[TestBed], Any]] = None,
        jlink_factory: Optional[Callable[[TestBed, RunnerSettings], JLinkTransport]] = None,
        firmware_root: Optional[str] = None,
        fixture_console_factory: Optional[Callable[[TestBed, Any], Any]] = None,
        named_console_factory: Optional[Callable[[TestBed, str], Any]] = None,
        host_factories: Optional[Mapping[str, Callable[[TestBed], Any]]] = None,
        switch_factory: Optional[Callable[[str, Dict[str, Any]], SwitchTransport]] = None,
        usb_host_factory: Optional[Callable[[TestBed], Any]] = None,
    ) -> None:
        self.config = config
        self.sdk_root = sdk_root
        #: What this agent speaks and what it is built from. Both are reported on
        #: every allocation: the caller refuses on a protocol mismatch, and
        #: records the revision so a strange result can be explained later. See
        #: :mod:`sdk_test.version` for why only the protocol is a gate.
        self.protocol = PROTOCOL
        self.revision = revision(package_root())
        self._switch_registry = _SharedSwitchRegistry(switch_factory)
        self._runtimes: Dict[str, TestBedRuntime] = {
            testbed.id: TestBedRuntime(
                testbed,
                config.settings,
                sdk_root,
                console_factory,
                jlink_factory,
                firmware_root,
                fixture_console_factory,
                named_console_factory,
                host_factories,
                switch_factory=switch_factory,
                switches=getattr(config, "switches", {}),
                switch_registry=self._switch_registry,
                usb_host_factory=usb_host_factory,
            )
            for testbed in config.testbeds
        }
        #: Wiring the lab declared: which boards are physically joined. Kept by
        #: id so a request can name one, and iterated in file order so selection
        #: is deterministic.
        self._pairs: Dict[str, PairGroup] = {
            pair.id: pair for pair in getattr(config, "pairs", [])
        }
        #: Which group each live allocation is, keyed by the name it is released
        #: by. A single testbed's group is named after the testbed, which is what
        #: makes ``/release {group}`` the one call for both shapes.
        self._claims: Dict[str, _GroupClaim] = {}
        #: Testbed ids a request has selected but not yet claimed. The claim
        #: itself is made by the runtime outside this lock -- bringing a PPK2
        #: bench up can wait up to 15 s for the supply to enumerate -- so this
        #: marker is what keeps a second request from selecting the same board
        #: while the first is still initialising it. It only covers the window
        #: before the runtime publishes its holder; from then on ``busy`` does.
        self._pending: set = set()
        self._lock = threading.Lock()

    # -- queries -------------------------------------------------------------

    def ids(self) -> List[str]:
        return list(self._runtimes)

    def get(self, testbed_id: str) -> TestBedRuntime:
        runtime = self._runtimes.get(testbed_id)
        if runtime is None:
            raise TestbedError(
                f'Unknown testbed "{testbed_id}" '
                f"(this runner has: {', '.join(self._runtimes) or 'none'})"
            )
        return runtime

    def list(self) -> List[Dict[str, Any]]:
        return [runtime.describe() for runtime in self._runtimes.values()]

    # -- debug sessions ------------------------------------------------------

    def debug_target(self, testbed_id: str) -> "TestBedRuntime":
        """The runtime a debug route names, or a 404 if this bench has no such id."""
        try:
            return self.get(testbed_id)
        except TestbedError as exc:
            raise DebugNotFound(str(exc)) from exc

    def acquire_debug_lease(
        self, testbed_id: str, holder: str, ttl: Any = None
    ) -> Dict[str, Any]:
        """Take a debug lease without holding the allocation lock across it.

        The free/busy decision is serialized with :meth:`allocate` by the
        pending marker: the board is reserved under this lock, the runtime makes
        the claim outside it, and the marker is dropped in either case. A
        per-testbed lock alone would leave a window where both decisions read
        the board as free; holding this bench-wide lock across the claim would
        instead stall every other board behind one supply's enumeration.

        The runtime is asked not to wait for an operation on the board: one
        board's flash or console read must not stall lease requests for the
        whole bench. A board mid-operation is refused with "busy with an
        operation; retry".
        """
        runtime = self.debug_target(testbed_id)
        with self._lock:
            if testbed_id in self._pending:
                raise AllocationError(
                    f'testbed "{testbed_id}" is being allocated by another '
                    "request; retry"
                )
            self._pending.add(testbed_id)
        try:
            return runtime.acquire_debug_lease(holder, ttl, block=False)
        finally:
            with self._lock:
                self._pending.discard(testbed_id)

    def renew_debug_lease(
        self, testbed_id: str, holder: str, ttl: Any = None
    ) -> Dict[str, Any]:
        runtime = self.debug_target(testbed_id)
        with self._lock:
            return runtime.renew_debug_lease(holder, ttl)

    def release_debug_lease(self, testbed_id: str, holder: str) -> bool:
        """Drop a lease without the allocation lock.

        Deliberately not under ``self._lock``: the runtime closes the console
        ports the debug session left open, which can block on a reader thread,
        and the allocation lock spans every board on the bench. Only the two
        *freeing* decisions -- release and allocate -- ever conflict, and the
        runtime's own ``_op_lock`` already serializes them per board.
        """
        runtime = self.debug_target(testbed_id)
        return runtime.release_debug_lease(holder)

    def _reserved(self) -> set:
        """Testbed ids a live group claim still owns. Call with ``_lock`` held.

        A group being released keeps its claim until every member is clean, and
        a member released earlier in that pass is physically free while still
        owned by the group. Letting a new allocation take it would let a later
        retry of the group release touch a board that request holds.
        """
        return {
            member
            for claim in self._claims.values()
            for member in claim.members.values()
        }

    # -- allocation ----------------------------------------------------------

    def _role_instance(self, role: RoleRequest) -> TestInstance:
        """The single-testbed view of one role, for the shared selection rule."""
        return TestInstance(
            id=f"<allocate {role.role}>",
            testsuite_root="",
            testcase_dir="",
            tests_key="<allocate>",
            platform_allow=[role.platform] if role.platform else [],
            fixtures=[parse_fixture_ref(spec) for spec in role.fixtures],
        )

    def _candidates(
        self, role: RoleRequest
    ) -> Tuple[List[TestBed], TestInstance]:
        instance = self._role_instance(role)
        testbeds = [runtime.testbed for runtime in self._runtimes.values()]
        return select_testbeds(instance, testbeds), instance

    def allocate(self, request: AllocationRequest) -> Allocation:
        """Claim the role(s) ``request`` asks for.

        One role is the single-DUT path and behaves as it always has. Several
        are matched against a lab-declared pair and claimed all together:
        either every role gets its board or nothing is held, because a half
        pair is not a usable bench.

        The decision has two phases. Under this lock a request only selects its
        board(s) and marks them pending; the runtime claim -- which on a PPK2
        bench waits for the supply to enumerate, up to 15 s -- runs outside it,
        so one board's power-up cannot stall every other board's allocation. The
        pending marker keeps a concurrent request from selecting the same board
        in between; once the runtime publishes its holder, ``busy`` does.
        """
        if not request.roles:
            raise AllocationError('"roles" must name at least one role')
        if len(request.roles) == 1 and request.pair:
            # A pair is allocated as its members; one role names one board, and
            # honouring the pair here would mean silently choosing a member the
            # caller did not ask for, or ignoring the pair it did ask for.
            raise AllocationError(
                f'a request with one role cannot name pair "{request.pair}": '
                "a pair is allocated as a group of its members"
            )

        if len(request.roles) == 1:
            return self._allocate_single(request)
        return self._allocate_group(request)

    def _reserve(self, runtime: "TestBedRuntime") -> None:
        """Mark a selected board as initialising. Caller holds ``_lock``."""
        self._pending.add(runtime.testbed.id)

    def _unreserve(self, runtime: "TestBedRuntime") -> None:
        with self._lock:
            self._pending.discard(runtime.testbed.id)

    def _allocate_single(self, request: AllocationRequest) -> Allocation:
        role = request.roles[0]
        if role.testbed_id:
            runtime = self.get(role.testbed_id)
            with self._lock:
                reserved = self._reserved()
                if runtime.testbed.id in reserved and not runtime.busy:
                    # Free on the hardware, but a group release still owns it.
                    raise AllocationError(
                        f'testbed "{runtime.testbed.id}" is still being released as '
                        "part of its group; finish that release first"
                    )
                if runtime.testbed.id in self._pending:
                    raise AllocationError(
                        f'testbed "{runtime.testbed.id}" is being allocated by '
                        "another request; retry"
                    )
                self._reserve(runtime)
            try:
                runtime.allocate(request.holder, role.fixtures, block=False)
            finally:
                self._unreserve(runtime)
            return self._record_or_release(
                runtime.testbed.id,
                {role.role: runtime},
                pair=None,
                holder=request.holder,
            )

        with self._lock:
            candidates, instance = self._candidates(role)
            reserved = self._reserved()
            free = [
                testbed
                for testbed in candidates
                if not self._runtimes[testbed.id].busy
                and not self._runtimes[testbed.id].operation_in_progress
                and testbed.id not in reserved
                and testbed.id not in self._pending
                and self._runtimes[testbed.id].debug_lease_info() is None
            ]
            if not free:
                if not candidates:
                    all_testbeds = [
                        runtime.testbed for runtime in self._runtimes.values()
                    ]
                    raise AllocationError(explain_no_match(instance, all_testbeds))
                busy = ", ".join(
                    f"{testbed.id} ({self._blocked_state(testbed.id, reserved)})"
                    for testbed in candidates
                )
                raise AllocationError(
                    f"every testbed matching the request is busy: {busy}"
                )
            chosen = self._runtimes[free[0].id]
            self._reserve(chosen)
        try:
            chosen.allocate(request.holder, role.fixtures, block=False)
        finally:
            self._unreserve(chosen)
        return self._record_or_release(
            chosen.testbed.id, {role.role: chosen}, pair=None, holder=request.holder
        )

    def _allocate_group(self, request: AllocationRequest) -> Allocation:
        if request.pair:
            pair = self._pairs.get(request.pair)
            if pair is None:
                known = ", ".join(sorted(self._pairs)) or "none"
                raise AllocationError(
                    f'unknown pair "{request.pair}" (this lab declares: {known})'
                )
            candidates = [pair]
        else:
            candidates = list(self._pairs.values())
            if not candidates:
                raise AllocationError(
                    "this lab declares no pairs; a multi-DUT run needs a "
                    "`pairs:` entry in the runner config"
                )

        unmatched: List[str] = []
        busy: List[str] = []
        with self._lock:
            reserved = self._reserved()
            for pair in candidates:
                assignment = self._match_pair(pair, request.roles)
                if assignment is None:
                    unmatched.append(self._pair_reason(pair, request.roles))
                    continue
                held = [
                    (role, runtime)
                    for role, runtime in assignment.items()
                    if runtime.busy
                    or runtime.operation_in_progress
                    or runtime.testbed.id in reserved
                    or runtime.testbed.id in self._pending
                    or runtime.debug_lease_info() is not None
                ]
                if held:
                    busy.append(self._busy_reason(pair, held, reserved))
                    continue
                for runtime in assignment.values():
                    self._reserve(runtime)
                break
            else:
                if busy:
                    raise AllocationError("; ".join(busy))
                raise AllocationError(
                    "no pair satisfies the request:\n" + "\n".join(unmatched)
                )

        # Initialize one member at a time, outside the lock: each claim may
        # bring a supply up, and the pending markers keep another request off
        # these boards meanwhile.
        cleanup_failed = False
        try:
            for role in request.roles:
                assignment[role.role].allocate(
                    request.holder, role.fixtures, block=False
                )
        except Exception:
            # All-or-nothing: the members claimed before the failure are given
            # back in reverse order before the error leaves this method.
            for role in reversed(request.roles):
                try:
                    assignment[role.role].release(request.holder)
                except Exception:
                    cleanup_failed = True
            if cleanup_failed:
                # A board that could not be cleaned is not free, and with no
                # claim left the pair's name would no longer name it. Keep the
                # claim so releasing the pair can retry the cleanup.
                with self._lock:
                    self._claims.setdefault(
                        pair.id,
                        _GroupClaim(
                            group=pair.id,
                            holder=request.holder or "anonymous",
                            members={
                                role: runtime.testbed.id
                                for role, runtime in assignment.items()
                            },
                        ),
                    )
            raise
        finally:
            with self._lock:
                for runtime in assignment.values():
                    self._pending.discard(runtime.testbed.id)
        return self._record_or_release(
            pair.id, assignment, pair=pair.id, holder=request.holder
        )

    def _match_pair(
        self, pair: PairGroup, roles: List[RoleRequest]
    ) -> Optional[Dict[str, "TestBedRuntime"]]:
        """The first member assignment that satisfies every role, or ``None``.

        Every permutation is tried, because a pair is unordered: the binding
        says these boards are joined, not which one is the master. Whichever
        order matches the roles' platforms and fixtures is the right one.
        """
        if len(roles) != len(pair.members):
            return None
        runtimes = [self._runtimes[member] for member in pair.members]
        for order in itertools.permutations(runtimes):
            assignment: Dict[str, TestBedRuntime] = {}
            for role, runtime in zip(roles, order):
                if role.testbed_id and runtime.testbed.id != role.testbed_id:
                    break
                if not select_testbeds(self._role_instance(role), [runtime.testbed]):
                    break
                assignment[role.role] = runtime
            else:
                return assignment
        return None

    def _role_blockers(
        self, role: RoleRequest, runtime: "TestBedRuntime"
    ) -> List[str]:
        blockers: List[str] = []
        if role.testbed_id and runtime.testbed.id != role.testbed_id:
            blockers.append(f'the request pins testbed "{role.testbed_id}"')
        blockers.extend(testbed_blockers(self._role_instance(role), runtime.testbed))
        return blockers

    def _pair_reason(self, pair: PairGroup, roles: List[RoleRequest]) -> str:
        """Why no assignment of ``pair``'s members satisfies ``roles``."""
        lines = [f'  pair "{pair.id}":']
        if len(roles) != len(pair.members):
            lines.append(
                f"    the pair has {len(pair.members)} member(s), the test asks "
                f"for {len(roles)} role(s)"
            )
            return "\n".join(lines)
        members = [self._runtimes[member] for member in pair.members]
        for role in roles:
            parts = []
            for runtime in members:
                blockers = self._role_blockers(role, runtime)
                if blockers:
                    parts.append(f'{runtime.testbed.id} ({"; ".join(blockers)})')
            unavailable = ", ".join(parts) if parts else "any member"
            lines.append(f'    role "{role.role}": cannot use {unavailable}')
        return "\n".join(lines)

    def _blocked_state(self, testbed_id: str, reserved: set) -> str:
        """Why a testbed cannot be allocated, including a claim still holding it."""
        runtime = self._runtimes[testbed_id]
        if runtime.busy:
            return runtime.describe_state()
        if testbed_id in reserved:
            return "still being released as part of its group"
        if testbed_id in self._pending:
            return "being allocated by another request; retry"
        if runtime.operation_in_progress:
            return "busy with an operation; retry"
        lease = runtime.debug_lease_info()
        if lease is not None:
            return (
                f'leased for debug by "{lease["holder"]}" '
                f'({lease["expires_in"]:.0f}s left)'
            )
        return runtime.describe_state()

    def _busy_reason(
        self,
        pair: PairGroup,
        held: List[Tuple[str, "TestBedRuntime"]],
        reserved: set,
    ) -> str:
        parts = [
            f'role "{role}" needs testbed "{runtime.testbed.id}", which is '
            f"{self._blocked_state(runtime.testbed.id, reserved)}"
            for role, runtime in held
        ]
        return f'pair "{pair.id}": ' + "; ".join(parts)

    def _record_or_release(
        self,
        group: str,
        duts: Dict[str, "TestBedRuntime"],
        pair: Optional[str],
        holder: Optional[str],
    ) -> Allocation:
        """Record the claim, giving the boards back if the name is taken.

        The runtimes are already claimed here, so a collision must not leave
        them busy without a claim: nothing would ever name them again short of
        shutting the agent down. The give-back is a hardware teardown, so it
        runs outside the lock -- it may close ports and cut power.
        """
        failure: Optional[BaseException] = None
        with self._lock:
            try:
                return self._record(group, duts, pair)
            except Exception as exc:  # noqa: BLE001 - re-raised below
                failure = exc
        assert failure is not None
        for runtime in duts.values():
            try:
                runtime.release(holder)
            except Exception:
                pass
        raise failure

    def _record(
        self,
        group: str,
        duts: Dict[str, "TestBedRuntime"],
        pair: Optional[str],
    ) -> Allocation:
        if group in self._claims:
            raise AllocationError(f'group "{group}" is already allocated')
        holder = next(iter(duts.values())).holder or "anonymous"
        self._claims[group] = _GroupClaim(
            group=group,
            holder=holder,
            members={role: runtime.testbed.id for role, runtime in duts.items()},
        )
        return Allocation(group=group, duts=duts, pair=pair)

    def release_group(self, group: str, holder: Optional[str] = None) -> List[str]:
        """Give back the whole group a name refers to.

        The name is a pair id or, for a single-DUT run, the testbed's own id --
        which is what lets one route release both shapes. A *member's* id is
        accepted too and releases the whole allocation it belongs to: releasing
        half a pair would leave the other board held with no name left to free
        it. Releasing a group that is already free is a no-op; one whose release
        is already running is refused (retry when it finishes); an unknown name
        is an error, because it means the caller and the lab disagree about
        what exists.
        """
        with self._lock:
            claim = self._claims.get(group)
            if claim is None:
                claim = next(
                    (
                        candidate
                        for candidate in self._claims.values()
                        if group in candidate.members.values()
                    ),
                    None,
                )
            if claim is not None:
                if holder is not None and holder != claim.holder:
                    raise AllocationError(
                        f'group "{group}" is held by "{claim.holder}", not by '
                        f'"{holder}"'
                    )
                if claim.releasing:
                    # The other request already owns this claim's member list.
                    # Letting a second one walk it could touch a board that was
                    # reallocated after the first deleted the claim.
                    raise TestbedError(
                        f'group "{claim.group}" is already being released; '
                        "retry when that finishes"
                    )
                claim.releasing = True
            elif group not in self._runtimes and group not in self._pairs:
                known = ", ".join(
                    sorted(set(self._claims) | set(self._pairs) | set(self._runtimes))
                ) or "none"
                raise TestbedError(f'unknown group "{group}" (known: {known})')

        if claim is None:
            # A free board or an already-free pair: nothing is held, so there is
            # nothing to release. Touching the runtime here would race a new
            # allocation that took the board between the lock and the call.
            return []

        members = list(claim.members.values())
        failures: List[str] = []
        for testbed_id in members:
            try:
                self.get(testbed_id).release(claim.holder)
            except Exception as exc:
                # Continue with the other members, but do not report success:
                # the caller has to know that a board is not clean.
                failures.append(f"{testbed_id}: {exc}")
        if failures:
            # The claim stays. A member that failed is not free, and the group
            # name is the only handle that can retry it; dropping the claim
            # here would leave a board that nothing can release.
            with self._lock:
                claim.releasing = False
            raise TestbedError(
                f'releasing group "{claim.group}" failed for ' + "; ".join(failures)
            )
        with self._lock:
            # Drop the name only once every member is clean. Until then it is
            # still the handle for a retry, and no one else can take the
            # members anyway: a releasing board is not free.
            if self._claims.get(claim.group) is claim:
                del self._claims[claim.group]
        return members

    def release(self, testbed_id: str, holder: Optional[str] = None) -> None:
        """Release the allocation that holds this testbed.

        A board that is one member of a pair must be released together with its
        peer; the group claim decides that, and :meth:`release_group` already
        accepts a member's id. Kept as the name other code reads, with no state
        of its own to get out of step.
        """
        self.release_group(testbed_id, holder)

    def shutdown(self) -> None:
        """Release every testbed. Used on server stop."""
        for runtime in self._runtimes.values():
            try:
                runtime.release()
            except Exception:
                pass
            try:
                # release() powers the DUT off but keeps the PPK2 port; the
                # process is exiting, so this is the one place that closes it.
                runtime.host_shutdown()
            except Exception:
                pass
        with self._lock:
            self._claims.clear()
        self._switch_registry.close()


def allocate_request_from_mapping(data: Dict[str, Any]) -> AllocationRequest:
    """Build an :class:`AllocationRequest` from a decoded JSON body."""
    if not isinstance(data, dict):
        raise AllocationError("Request body must be a JSON object")

    raw_roles = data.get("roles")
    if not isinstance(raw_roles, list) or not raw_roles:
        raise AllocationError(
            '"roles" is required and must be a non-empty list of '
            "{role, platform, fixtures}"
        )

    roles: List[RoleRequest] = []
    seen: set = set()
    for index, entry in enumerate(raw_roles):
        if not isinstance(entry, dict):
            raise AllocationError(f'"roles[{index}]" must be an object')
        name = entry.get("role")
        if not isinstance(name, str) or not name:
            # A role names a key in the answer and a board in every message; a
            # number would come back stringified and no longer match the caller.
            raise AllocationError(
                f'"roles[{index}]" needs a non-empty string "role" name'
            )
        if name in seen:
            raise AllocationError(f'duplicate role "{name}" in "roles"')
        seen.add(name)

        unknown = set(entry) - {"role", "platform", "fixtures", "testbed_id"}
        if unknown:
            # A key that is silently ignored is a caller believing it said
            # something: `fixture` for `fixtures` would otherwise allocate
            # without the hardware the test asked for.
            raise AllocationError(
                f'"roles[{index}]" has unknown key(s) {", ".join(sorted(unknown))} '
                "(known: role, platform, fixtures, testbed_id)"
            )

        platform = entry.get("platform")
        if platform is not None and not isinstance(platform, str):
            raise AllocationError(f'"roles[{index}].platform" must be a string')
        testbed_id = entry.get("testbed_id")
        if testbed_id is not None and not isinstance(testbed_id, str):
            raise AllocationError(f'"roles[{index}].testbed_id" must be a string')

        roles.append(
            RoleRequest(
                role=name,
                platform=platform,
                fixtures=_string_list(entry.get("fixtures"), f"roles[{index}].fixtures"),
                testbed_id=testbed_id,
            )
        )

    pair = data.get("pair")
    if pair is not None and not isinstance(pair, str):
        raise AllocationError('"pair" must be a string')
    return AllocationRequest(roles=roles, pair=pair, holder=data.get("holder"))


def _string_list(value: Any, field: str) -> List[str]:
    if value is None:
        return []
    if isinstance(value, str):
        return [value]
    if isinstance(value, (list, tuple)):
        return [str(item) for item in value]
    raise AllocationError(f'"{field}" must be a string or a list of strings')
