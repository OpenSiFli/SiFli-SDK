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

import itertools
import os
import threading
import time
from dataclasses import dataclass
from dataclasses import field
from typing import Any
from typing import Dict
from typing import List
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
from .errors import LabAgentError
from .errors import TestbedError
from .errors import TransportError
from .fixture_drivers import driver_for
from .firmware import FirmwareStore
from .transport.jlink import JLinkTransport
from .transport.serial import SerialTransport
from .transport.sftool import SftoolTransport
from .usb_host import UsbHostService
from .usb_host import create_service
from .usb_host.base import USB_HOST_FIXTURE
from .usb_host.errors import UsbHostFixtureNotRequested
from .usb_host.errors import UsbHostNotAllocated
from .usb_host.service import usb_host_connection

from sdk_test.platforms import jlink_device
from sdk_test.version import PROTOCOL
from sdk_test.version import package_root
from sdk_test.version import revision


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
    return ConsoleConfig(port=str(port), baud=baud)


def _default_fixture_console(testbed: TestBed, connection: Connection) -> SerialTransport:
    """The real transport for an instrument console, built from its binding entry."""
    config = _fixture_console_config(connection)
    return SerialTransport(port=config.port, baud=config.baud)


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
    return SerialTransport(port=config.port, baud=config.baud)


def _requests_usb_host(entries: List[str]) -> bool:
    """Whether an allocation's fixture list asked for ``usb_host``.

    A malformed entry is skipped rather than fatal: it is already refused when
    the fixture it names is opened, and letting it hide a legitimate
    ``usb_host`` later in the list would be worse than the silence.
    """
    for entry in entries:
        try:
            if parse_fixture_ref(entry).name == USB_HOST_FIXTURE:
                return True
        except BindingError:
            continue
    return False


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

    def start(self) -> None:
        if self._thread is not None:
            return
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
        usb_host_factory: Optional[Callable[[TestBed], UsbHostService]] = None,
        named_console_factory: Optional[Callable[[TestBed, str], Any]] = None,
    ) -> None:
        self.testbed = testbed
        self.settings = settings or RunnerSettings()
        self.sdk_root = sdk_root
        self._lock = threading.Lock()
        #: Serializes releases of this board. Held across the teardown, so a
        #: retry that arrives while the first release is still cleaning up waits
        #: for it instead of starting a second teardown on the same hardware.
        self._release_lock = threading.Lock()
        self._holder: Optional[str] = None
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
        #: Serializes every operation that drives the debug probe. The HTTP
        #: server answers on a thread per request, and a read, a reset and a
        #: flash all start their own J-Link process: two at once fight over
        #: the probe and one of them fails for a reason that has nothing to do
        #: with the test.
        self._probe_lock = threading.Lock()
        #: Serializes opening and closing instrument consoles against each other
        #: and against teardown. The HTTP server answers on a thread per request,
        #: and ``transport.open()`` blocks: without this, an open that started
        #: before a release can finish after it and leave a serial port held on
        #: a testbed nobody owns.
        self._fixture_lock = threading.Lock()
        #: Serializes opening and closing named DUT consoles against each other:
        #: ``transport.open()`` blocks, so without it two opens could both start
        #: a stream for one name, and a close's ``stop()`` could race an open.
        #: It does not stop an open that begins after ``release()`` has already
        #: closed the streams -- the console routes carry no claim identity, so
        #: that open can still start and register a stream on a testbed nobody
        #: owns. Named consoles deliberately need no allocation (the main
        #: console always behaved this way); closing the window fully would need
        #: the client to send its claim, i.e. a protocol addition.
        self._dut_console_lock = threading.Lock()
        #: Serializes creation of the USB host service and its teardown. The
        #: service is built lazily: a testbed whose tests never ask for USB
        #: never pays for an enumeration, and a non-Windows agent only reports
        #: ``supported: false`` when someone actually asks.
        self._usb_lock = threading.Lock()
        self._usb_host_service: Optional[UsbHostService] = None
        self._usb_host_factory = usb_host_factory or create_service
        #: Firmware uploaded for this board. Keyed by the package's own digest,
        #: and told which platform it serves so it can refuse an image built for
        #: a different board -- a wrong-platform image flashes perfectly well.
        self.firmware = FirmwareStore(
            root=os.path.join(firmware_root, testbed.id) if firmware_root else None,
            platform=testbed.platform,
        )
        # Seams so the agent can be exercised without hardware: a fake console
        # transport or a stub probe lets the HTTP surface be tested for real.
        self._console_factory = console_factory or (
            lambda tb: SerialTransport(port=tb.console.port, baud=tb.console.baud)
        )
        self._fixture_console_factory = fixture_console_factory or _default_fixture_console
        self._named_console_factory = named_console_factory or _default_named_console
        self._jlink_factory = jlink_factory

    # -- allocation ----------------------------------------------------------

    @property
    def busy(self) -> bool:
        with self._lock:
            # A testbed being torn down is not available either: its per-claim
            # state is still being cleared, so selection must skip it rather
            # than pick it and fail the allocation.
            return self._holder is not None or self._releasing

    @property
    def holder(self) -> Optional[str]:
        with self._lock:
            return self._holder

    def describe_state(self) -> str:
        """One phrase for why this testbed is (un)available, for a message."""
        holder = self.holder
        if holder is not None:
            return f"held by {holder}"
        return "being released" if self._releasing else "free"

    def allocate(
        self, holder: Optional[str] = None, fixtures: Optional[List[str]] = None
    ) -> None:
        """Claim the testbed. Raises if someone else already holds it.

        ``fixtures`` is what the allocation asked for. It is remembered rather
        than checked here -- selection already matched it -- because it is the
        gate that keeps a test from driving an instrument it never declared.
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
            self._holder = holder or "anonymous"
            self._requested_fixtures = list(fixtures or [])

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
                    self._releasing = True
                # On a retry the holder was already cleared, so there is nothing
                # to match against; the manager's claim still names who asked.

            # Teardown happens outside the state lock: it can block on hardware.
            # The releasing flag is what keeps a new claim from starting in the
            # window where the old claim's state is still being cleared. If the
            # teardown fails, the flag stays on: the board is not back in a
            # known state, so it must not be handed to the next run. That is
            # the whole of the failure policy -- an exception must simply skip
            # clearing the flag below.
            self._teardown()
            with self._lock:
                self._releasing = False

    def _teardown(self) -> None:
        self.console_close()
        self.dut_consoles_close()
        self.fixture_consoles_close()
        # USB serial sessions belong to the claim that opened them. They are
        # closed here for the same reason the consoles are: a run that is
        # released must not leave a COM port held against the next one.
        self.usb_host_close()
        for connection, driver in reversed(self._active_fixtures):
            try:
                driver.teardown(self.testbed, connection)
            except Exception:
                # Teardown is best-effort: one broken fixture must not prevent
                # the others from being released.
                pass
        self._active_fixtures = []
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

        options = self._jlink_options()
        device = resolve_jlink_device(
            configured=options.get("device"),
            from_package=self.firmware.in_use().get("jlink_device"),
            platform=self.testbed.platform,
            sdk_root=self.sdk_root,
        )
        if not device:
            raise TestbedError(
                f'testbed "{self.testbed.id}": no J-Link device name. Set '
                f'`jlink.device` in the runner config, or make sure board '
                f'"{self.testbed.platform}" has a JLINK_DEVICE in its rtconfig.py.'
            )

        transport = JLinkTransport(
            device=str(device),
            jlink_exe=find_jlink(options.get("exe") or self.settings.jlink_exe),
            interface=str(options.get("interface", "SWD")),
            speed=int(options.get("speed", 4000)),
            serial=options.get("serial"),
            timeout=float(options.get("timeout", self.settings.jlink_timeout)),
        )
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

    def reset_mode(self) -> str:
        """How this board is reset: ``jlink`` (the default), ``auto`` or ``manual``.

        ``jlink`` drives the probe. The other two touch nothing, and differ in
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
        if method not in ("jlink", "auto", "manual"):
            raise TestbedError(
                f'testbed "{self.testbed.id}": unknown reset method "{method}" '
                '(use "jlink", "auto" or "manual")'
            )
        return method

    def reset(self) -> str:
        """Reset the board out-of-band and leave it running.

        Only ``jlink`` does anything here. The other two return without touching
        the probe, for opposite reasons: in ``manual`` mode the board has no
        probe and an operator is expected to press the reset button, while in
        ``auto`` mode there is nothing to do at all -- the boot that follows the
        download, or the console being opened, is the reset.

        Both are deliberate no-ops rather than silent failures: the mode is
        already known to the caller from the allocation, which is what lets it
        prompt for the button in the one case and stay quiet in the other.
        """
        if self.reset_mode() in ("auto", "manual"):
            return ""
        options = self._jlink_options()
        with self._probe_lock:
            return self.jlink().reset(extra_script=options.get("wdt_script"))

    def _flash_options(self) -> Dict[str, Any]:
        options = self.testbed.runner_option("flash") or {}
        if not isinstance(options, dict):
            raise TestbedError(
                f'testbed "{self.testbed.id}": "flash" must be a mapping'
            )
        return options

    def flash_method(self) -> str:
        """How images reach this board: ``jlink`` (the default) or ``sftool``."""
        method = str(self._flash_options().get("method", "jlink")).lower()
        if method not in ("jlink", "sftool"):
            raise TestbedError(
                f'testbed "{self.testbed.id}": unknown flash method "{method}" '
                '(use "jlink" or "sftool")'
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
        if self._console is not None and self.testbed.console is not None:
            open_ports.append(("the console", str(self.testbed.console.port)))
        for name, config in self.testbed.consoles.items():
            if name in self._dut_consoles:
                open_ports.append((f'the DUT console "{name}"', str(config.port)))
        return open_ports

    def flash(self, build_dir: str) -> str:
        """Program the images built in ``build_dir``.

        The transport is chosen per testbed, because the same lab can hold a
        board with a probe and one wired only for UART download.
        """
        if not build_dir:
            raise TestbedError("flash needs a build directory")

        method = self.flash_method()

        if method == "jlink":
            with self._probe_lock:
                return self.jlink().flash(build_dir)

        if method == "sftool":
            flash_options = self._flash_options()
            flash_port = flash_options.get("port")
            if flash_port is None and self.testbed.console is not None:
                flash_port = self.testbed.console.port
            if flash_port is None:
                raise TestbedError(
                    f'testbed "{self.testbed.id}": sftool flashing needs '
                    '"flash.port" or a console port to be configured'
                )
            # The download and a console cannot be open on one port at once. The
            # main console used to be the only one this could happen to; a named
            # DUT console is another reader of the board and joins the same set.
            for label, port in self._open_console_ports():
                if str(port).strip().casefold() == str(flash_port).strip().casefold():
                    raise TestbedError(
                        f'testbed "{self.testbed.id}": {label} is open on '
                        f"{port}, which is also the download port; close the "
                        "console before flashing over UART"
                    )
            return SftoolTransport(
                port=flash_port,
                sftool=flash_options.get("sftool"),
            ).flash(build_dir)

        raise AssertionError(f"unreachable flash method {method!r}")

    def read_memory(self, address: int, length: int) -> bytes:
        """Read target memory through this testbed's probe.

        A board that declares neither a probe flash/reset nor a ``jlink`` block
        has not said a probe is attached; guessing one would reach for hardware
        the lab did not declare. An empty ``jlink: {}`` is a declaration -- the
        probe is there and the defaults apply -- so presence is checked by key,
        not by the truthiness of the options.
        """
        declared = self.testbed.runner_option("jlink") is not None
        if not self.needs_jlink() and not declared:
            raise TestbedError(
                f'testbed "{self.testbed.id}": reading memory needs a J-Link '
                'probe; declare a "jlink" block or a probe flash/reset for '
                "this testbed"
            )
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

    def prepare(self, build_dir: Optional[str] = None, reset: bool = True) -> None:
        """Run the whole non-optional preamble: fixtures, flash, reset.

        A test case never calls this; the runner does it between allocation and
        the test itself, which is what makes it impossible to skip.
        """
        self.setup_fixtures()
        if build_dir:
            self.flash(build_dir)
        if reset:
            self.reset()

    # -- console -------------------------------------------------------------
    #
    # A console is addressed by a stream name: "dut" is the main console,
    # "dut:<name>" one the binding declares for the same board, and any other
    # name an instrument fixture. The dispatch lives here so the HTTP route and
    # an in-process caller agree on what a stream name means.

    def console_open(self, stream: str = "dut") -> None:
        if stream == "dut":
            self._open_main_console()
            return
        if stream.startswith("dut:"):
            self._open_dut_console(stream.split(":", 1)[1])
            return
        self.fixture_console_open(stream)

    def _open_main_console(self) -> None:
        if self._console is not None:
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
                return
            stream = ConsoleStream(
                self._named_console_factory(self.testbed, name),
                max_buffer=self.settings.max_buffer,
                poll=self.settings.console_poll,
            )
            stream.start()
            self._dut_consoles[name] = stream

    def console_close(self, stream: str = "dut") -> None:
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
        return self._require_console(stream).read_from(cursor, timeout)

    def console_write(self, data: str, stream: str = "dut") -> None:
        self._require_console(stream).write(data)

    def console_send_line(self, line: str, stream: str = "dut") -> None:
        self._require_console(stream).write(line + "\r\n")

    @property
    def console_cursor(self) -> int:
        return self._require_console().cursor

    @property
    def console_transcript(self) -> str:
        return self._require_console().transcript

    # -- instrument consoles -------------------------------------------------
    #
    # A fixture with a console is an instrument the test drives -- a peer board,
    # in this first use. It is deliberately not a console on the DUT's stream:
    # a test must not be able to mistake the two, and the two are opened and
    # closed independently. Addressing a stream by fixture name also keeps the
    # test out of the binding: the port number never leaves this file.

    def fixture_console_open(self, spec: str) -> None:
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
        key = self._instrument_connection(spec).fixture.spec
        # ``stop()`` closes the port only after its reader thread has exited, so
        # the lock is held across it: a reopen that slipped in after the pop but
        # before the port was released would fail on Windows (port still busy).
        with self._fixture_lock:
            stream = self._fixture_consoles.pop(key, None)
            if stream is not None:
                stream.stop()

    def fixture_consoles_close(self) -> None:
        with self._fixture_lock:
            streams = list(self._fixture_consoles.values())
            self._fixture_consoles.clear()
            for stream in streams:
                stream.stop()

    def fixture_console_read(
        self, spec: str, cursor: int, timeout: float
    ) -> Tuple[str, int]:
        return self._require_fixture_console(spec).read_from(cursor, timeout)

    def fixture_console_write(self, spec: str, data: str) -> None:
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

    # -- USB host observation ------------------------------------------------
    #
    # The capability belongs to the testbed, not to a fixture driver: there is
    # no console, no line protocol and nothing to build. It is still gated on
    # the allocation, because the agent's USB bus is shared by every testbed on
    # the machine and a test must not read it without saying it needs it.

    def _usb_service_locked(self) -> UsbHostService:
        """Build the service on first use. Caller holds ``_usb_lock``."""
        if self._usb_host_service is None:
            self._usb_host_service = self._usb_host_factory(self.testbed)
        return self._usb_host_service

    def _usb_gate_locked(self) -> None:
        """Refuse unless this allocation declared ``usb_host``. Caller holds
        ``_usb_lock``.

        Both halves matter. The allocation must be active, and the binding must
        actually wire the capability: an explicit ``testbed_id`` allocation can
        name a fixture the binding does not offer, and falling back to default
        options would let it read the whole host bus.
        """
        with self._lock:
            holder = self._holder
            requested = list(self._requested_fixtures)
        if holder is None:
            raise UsbHostNotAllocated(
                f'testbed "{self.testbed.id}" is not allocated; its USB view '
                "belongs to the run holding the testbed"
            )
        if usb_host_connection(self.testbed) is None:
            raise UsbHostFixtureNotRequested(
                f'testbed "{self.testbed.id}" does not wire fixture '
                f'"{USB_HOST_FIXTURE}" in its binding'
            )
        if not _requests_usb_host(requested):
            declared = ", ".join(requested) or "none"
            raise UsbHostFixtureNotRequested(
                f'testbed "{self.testbed.id}" allocation did not request fixture '
                f'"{USB_HOST_FIXTURE}" (requested: {declared})'
            )

    def usb_host_service(self) -> UsbHostService:
        """The testbed's USB service, built on first use.

        Not gated: ``capabilities`` has to answer even for a testbed nobody
        holds, because that is how a client discovers it should not have asked.
        """
        with self._usb_lock:
            return self._usb_service_locked()

    def usb_host_capabilities(self) -> Dict[str, Any]:
        return self.usb_host_service().capabilities()

    def usb_host_for_request(self) -> UsbHostService:
        """The service for a route that needs an allocated, declared testbed."""
        with self._usb_lock:
            self._usb_gate_locked()
            return self._usb_service_locked()

    def usb_host_open_serial(
        self,
        device_key: str,
        com_port: Optional[str] = None,
        *,
        baud: Optional[int] = None,
        dtr: bool = False,
        rts: bool = False,
    ) -> Dict[str, Any]:
        """Gate, then open a serial session, under the teardown lock.

        The gate alone is not enough: a release between the gate and the open
        would let a COM port be opened on a testbed nobody owns, and the token
        route (deliberately ungated so a released token answers 404) would keep
        it reachable. Holding ``_usb_lock`` across both makes an open either
        happen entirely before teardown -- and be closed by it -- or see the
        released testbed and fail.
        """
        with self._usb_lock:
            self._usb_gate_locked()
            return self._usb_service_locked().open_serial(
                device_key, com_port, baud=baud, dtr=dtr, rts=rts
            )

    def usb_host_close(self) -> None:
        """Close every USB serial session.

        The service object is retained rather than dropped, because the session
        registry is what turns a token from the released run into
        ``token_not_found`` (404) instead of an allocation error -- the contract
        the SDK-side client relies on. Teardown empties the registry, and it
        holds ``_usb_lock`` so no open can register a session behind it.
        """
        with self._usb_lock:
            service = self._usb_host_service
            if service is not None:
                service.close_all()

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
            "console_open": self._console is not None,
            # Instruments are not testbeds, but a control plane still needs to
            # see which ones are talking: a stuck peer console looks exactly
            # like a quiet one until someone asks.
            "fixture_consoles": sorted(self._fixture_consoles),
            # Surfaced so a control plane can tell three kinds of lab apart: one
            # that can power-cycle a wedged board, one that can only reset it
            # through the probe, and one where a person presses the button.
            "relay_available": False,
            "reset": reset,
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
        usb_host_factory: Optional[Callable[[TestBed], UsbHostService]] = None,
        named_console_factory: Optional[Callable[[TestBed, str], Any]] = None,
    ) -> None:
        self.config = config
        self.sdk_root = sdk_root
        #: What this agent speaks and what it is built from. Both are reported on
        #: every allocation: the caller refuses on a protocol mismatch, and
        #: records the revision so a strange result can be explained later. See
        #: :mod:`sdk_test.version` for why only the protocol is a gate.
        self.protocol = PROTOCOL
        self.revision = revision(package_root())
        self._runtimes: Dict[str, TestBedRuntime] = {
            testbed.id: TestBedRuntime(
                testbed,
                config.settings,
                sdk_root,
                console_factory,
                jlink_factory,
                firmware_root,
                fixture_console_factory,
                usb_host_factory,
                named_console_factory,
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

        # One lock for the whole decision: the busy check, the pair matching
        # and every member's claim happen in one critical section. Two requests
        # therefore cannot each observe the same pair free and then take half
        # of it, nor can a rollback release a board another request holds.
        with self._lock:
            if len(request.roles) == 1:
                return self._allocate_single(request)
            return self._allocate_group(request)

    def _allocate_single(self, request: AllocationRequest) -> Allocation:
        role = request.roles[0]
        reserved = self._reserved()
        if role.testbed_id:
            runtime = self.get(role.testbed_id)
            if runtime.testbed.id in reserved and not runtime.busy:
                # Free on the hardware, but a group release still owns it.
                raise AllocationError(
                    f'testbed "{runtime.testbed.id}" is still being released as '
                    "part of its group; finish that release first"
                )
            runtime.allocate(request.holder, role.fixtures)
            return self._record_or_release(
                runtime.testbed.id,
                {role.role: runtime},
                pair=None,
                holder=request.holder,
            )

        candidates, instance = self._candidates(role)
        free = [
            testbed
            for testbed in candidates
            if not self._runtimes[testbed.id].busy and testbed.id not in reserved
        ]
        if not free:
            if not candidates:
                all_testbeds = [runtime.testbed for runtime in self._runtimes.values()]
                raise AllocationError(explain_no_match(instance, all_testbeds))
            busy = ", ".join(
                f"{testbed.id} ({self._blocked_state(testbed.id, reserved)})"
                for testbed in candidates
            )
            raise AllocationError(
                f"every testbed matching the request is busy: {busy}"
            )

        chosen = self._runtimes[free[0].id]
        chosen.allocate(request.holder, role.fixtures)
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
        reserved = self._reserved()
        for pair in candidates:
            assignment = self._match_pair(pair, request.roles)
            if assignment is None:
                unmatched.append(self._pair_reason(pair, request.roles))
                continue
            held = [
                (role, runtime)
                for role, runtime in assignment.items()
                if runtime.busy or runtime.testbed.id in reserved
            ]
            if held:
                busy.append(self._busy_reason(pair, held, reserved))
                continue

            try:
                for role in request.roles:
                    assignment[role.role].allocate(request.holder, role.fixtures)
            except Exception:
                # All-or-nothing: a member claimed before the failure is given
                # back before the error leaves this method.
                cleanup_failed = False
                for runtime in assignment.values():
                    try:
                        runtime.release(request.holder)
                    except Exception:
                        cleanup_failed = True
                if cleanup_failed:
                    # A board that could not be cleaned is not free, and with no
                    # claim left the pair's name would no longer name it. Keep
                    # the claim so releasing the pair can retry the cleanup.
                    # Already under the manager lock: allocate() holds it for
                    # the whole group decision.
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
            return self._record_or_release(
                pair.id, assignment, pair=pair.id, holder=request.holder
            )

        if busy:
            raise AllocationError("; ".join(busy))
        raise AllocationError(
            "no pair satisfies the request:\n" + "\n".join(unmatched)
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
        shutting the agent down.
        """
        try:
            return self._record(group, duts, pair)
        except Exception:
            for runtime in duts.values():
                try:
                    runtime.release(holder)
                except Exception:
                    pass
            raise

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
        with self._lock:
            self._claims.clear()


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
