# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Tests for the host-capability table and the runtime's generic wiring.

The three capabilities are the same shape, so what has to be pinned is the
table itself -- one row per fixture, every hook name real, the teardown order --
and the generic path that reads it. A capability that is only in the table must
be served end to end, which is what the fake fourth entry below proves.
"""

from __future__ import annotations

import threading
import time
import unittest

from _support import LabTestCase
from _support import serial_port_for_test

from lab.agent.config import HOST_CONNECTION_OPTIONS
from lab.agent.config import parse_runner_config
from lab.agent.errors import AllocationError
from lab.agent.errors import ConfigError
from lab.agent.host_capabilities import HOST_CAPABILITIES
from lab.agent.host_capabilities import HOST_CAPABILITY_BY_NAME
from lab.agent.host_capabilities import LIFECYCLE_METHODS
from lab.agent.host_capabilities import HostCapability
from lab.agent.host_capabilities import connection_options
from lab.instruments.logic_analyzer.base import LA_FIXTURE
from lab.instruments.logic_analyzer.errors import LogicAnalyzerFixtureNotRequested
from lab.instruments.logic_analyzer.errors import LogicAnalyzerNotAllocated
from lab.instruments.ppk2 import Ppk2Service
from lab.instruments.ppk2 import registry
from lab.instruments.ppk2.base import PPK2_FIXTURE
from lab.instruments.ppk2.errors import Ppk2FixtureNotRequested
from lab.instruments.ppk2.errors import Ppk2NotAllocated
from lab.agent.testbed import TestBedRuntime
from lab.agent.usb_host.base import USB_HOST_FIXTURE
from lab.agent.usb_host.errors import UsbHostFixtureNotRequested
from lab.agent.usb_host.errors import UsbHostNotAllocated

WIRED_CONFIG = f"""
runner:
  name: test-runner
  host: 127.0.0.1
  port: 0
  console_poll: 0.01

testbed:
  - id: tb_01
    platform: sf32lb52-lcd_n16r8
    console:
      port: {serial_port_for_test(13)}
    connections:
      - fixture: usb_host
      - fixture: ppk2
        ppk2:
          port: COM7
          voltage_mv: 3300
      - fixture: logic_analyzer
        la:
          driver: kingst-la2016
          channels:
            D0: USB_DP
          samplerate: 48000000
"""

UNWIRED_CONFIG = f"""
runner:
  name: test-runner
  host: 127.0.0.1
  port: 0
  console_poll: 0.01

testbed:
  - id: tb_01
    platform: sf32lb52-lcd_n16r8
    console:
      port: {serial_port_for_test(13)}
"""


class FakeService:
    """A capability service that only records what was asked of it."""

    def __init__(self, name: str = "") -> None:
        self.name = name
        self.calls = []
        self.port = None

    def capabilities(self):
        return {"supported": True}

    def status(self):
        return {"port": self.port}

    def claim(self):
        self.calls.append("claim")
        self.port = "COM7"

    def close_all(self):
        self.calls.append(f"{self.name}.close_all" if self.name else "close_all")

    def release_claim(self):
        self.calls.append(
            f"{self.name}.release_claim" if self.name else "release_claim"
        )

    def shutdown(self):
        self.calls.append(f"{self.name}.shutdown" if self.name else "shutdown")

    def ppk2_reserved_ports(self):
        return (self.port,) if self.port else ()


class TestTable(LabTestCase):
    def test_every_entry_is_keyed_by_its_own_name(self):
        for entry in HOST_CAPABILITIES:
            self.assertIs(HOST_CAPABILITY_BY_NAME[entry.name], entry)

    def test_every_entry_owns_a_connection_block(self):
        # One block per capability, named on the field rather than in a second
        # table: the loader derives its validation from these.
        keys = [entry.option_key for entry in HOST_CAPABILITIES]
        self.assertEqual(len(keys), len(set(keys)))
        for entry in HOST_CAPABILITIES:
            self.assertTrue(entry.option_key, entry.name)
            self.assertTrue(callable(entry.parse_options), entry.name)

    def test_the_connection_options_are_the_tables_own(self):
        expected = tuple(
            (entry.name, entry.option_key, entry.parse_options)
            for entry in HOST_CAPABILITIES
        )
        self.assertEqual(connection_options(), expected)
        self.assertEqual(HOST_CONNECTION_OPTIONS, expected)
        self.assertEqual(
            {fixture for fixture, _key, _parse in HOST_CONNECTION_OPTIONS},
            {entry.name for entry in HOST_CAPABILITIES},
        )

    def test_a_half_filled_option_entry_is_refused(self):
        with self.assertRaises(ValueError) as caught:
            HostCapability(
                "oscilloscope",
                lambda testbed: FakeService(),
                LookupError,
                RuntimeError,
                option_key="scope",
            )
        self.assertIn("option_key", str(caught.exception))

    def test_an_option_key_that_is_not_a_mapping_key_is_refused(self):
        with self.assertRaises(ValueError) as caught:
            HostCapability(
                "oscilloscope",
                lambda testbed: FakeService(),
                LookupError,
                RuntimeError,
                option_key="scope: v1",
                parse_options=lambda value, where="": None,
            )
        self.assertIn("option_key", str(caught.exception))

    def test_every_hook_names_a_known_lifecycle_method(self):
        for entry in HOST_CAPABILITIES:
            for field in ("on_allocate", "on_release", "on_shutdown"):
                method = getattr(entry, field)
                if method is not None:
                    self.assertIn(method, LIFECYCLE_METHODS, entry.name)

    def test_a_misspelt_hook_is_refused_when_the_table_is_built(self):
        with self.assertRaises(ValueError) as caught:
            HostCapability(
                "oscilloscope",
                lambda testbed: FakeService(),
                LookupError,
                RuntimeError,
                on_release="close_al",
            )
        self.assertIn("on_release", str(caught.exception))

    def test_usb_closes_sessions_before_the_drivers_and_the_power_after(self):
        phases = {entry.name: entry.teardown_phase for entry in HOST_CAPABILITIES}
        self.assertEqual(phases[USB_HOST_FIXTURE], 0)
        self.assertEqual(phases[PPK2_FIXTURE], 1)
        self.assertEqual(phases[LA_FIXTURE], 1)

    def test_the_supply_is_brought_up_at_allocation(self):
        allocate = [
            entry.name for entry in HOST_CAPABILITIES if entry.on_allocate
        ]
        self.assertEqual(allocate, [PPK2_FIXTURE])


class TestGenericWiring(LabTestCase):
    def setUp(self):
        super().setUp()
        self.dut_service = FakeService()
        self.la_service = FakeService()
        self.runtime = TestBedRuntime(
            self.make_config(WIRED_CONFIG).testbeds[0],
            host_factories={
                USB_HOST_FIXTURE: lambda testbed: self.dut_service,
                PPK2_FIXTURE: lambda testbed: FakeService(),
                LA_FIXTURE: lambda testbed: self.la_service,
            },
        )

    def test_the_gate_raises_each_capabilitys_own_exceptions(self):
        self.runtime.allocate("holder", [])
        cases = (
            (USB_HOST_FIXTURE, UsbHostNotAllocated, UsbHostFixtureNotRequested),
            (PPK2_FIXTURE, Ppk2NotAllocated, Ppk2FixtureNotRequested),
            (LA_FIXTURE, LogicAnalyzerNotAllocated, LogicAnalyzerFixtureNotRequested),
        )
        for name, not_allocated, not_requested in cases:
            with self.subTest(capability=name, state="not requested"):
                with self.assertRaises(not_requested):
                    self.runtime.host_for_request(name)
        self.runtime.release()
        for name, not_allocated, _not_requested in cases:
            with self.subTest(capability=name, state="not allocated"):
                with self.assertRaises(not_allocated):
                    self.runtime.host_for_request(name)

    def test_a_capability_the_binding_does_not_wire_is_refused(self):
        runtime = TestBedRuntime(
            self.make_config(UNWIRED_CONFIG).testbeds[0],
            host_factories={LA_FIXTURE: lambda testbed: FakeService()},
        )
        runtime.allocate("holder", [LA_FIXTURE])
        with self.assertRaises(LogicAnalyzerFixtureNotRequested):
            runtime.host_for_request(LA_FIXTURE)

    def test_capabilities_are_answered_without_an_allocation(self):
        for name in HOST_CAPABILITY_BY_NAME:
            payload = self.runtime.host_capabilities(name)
            self.assertTrue(payload["supported"], name)

    def test_release_runs_the_hooks_of_the_matching_phase_only(self):
        self.runtime.allocate("holder", [PPK2_FIXTURE, LA_FIXTURE])
        # Build all three: an unbuilt capability is skipped, which the next
        # test pins separately.
        for name in (USB_HOST_FIXTURE, PPK2_FIXTURE, LA_FIXTURE):
            self.runtime.host_service(name)
        self.runtime.host_release(phase=0)
        self.assertEqual(self.dut_service.calls, ["close_all"])
        self.assertEqual(self.la_service.calls, [])
        self.runtime.host_release(phase=1)
        self.assertEqual(self.la_service.calls, ["close_all"])

    def test_teardown_closes_sessions_then_drivers_then_the_power(self):
        # The full release, not just the two phases: session closure must come
        # before the fixture drivers and the power after them, or a released run
        # can have a port closed under a driver that is still using it.
        order = []

        class Driver:
            def teardown(self, testbed, connection):
                order.append("driver")

        class RecordingService(FakeService):
            def __init__(self, name):
                super().__init__(name)

            def _record(self, hook):
                order.append(f"{self.name}.{hook}")

            def claim(self):
                self._record("claim")

            def close_all(self):
                self._record("close_all")

            def release_claim(self):
                self._record("release_claim")

        self.runtime.set_host_factory(
            USB_HOST_FIXTURE, lambda testbed: RecordingService("usb_host")
        )
        self.runtime.set_host_factory(
            PPK2_FIXTURE, lambda testbed: RecordingService("ppk2")
        )
        self.runtime._active_fixtures.append((object(), Driver()))
        # A ppk2 connection is wired, so the allocation claims it.
        self.runtime.allocate("holder", [PPK2_FIXTURE])
        self.runtime.host_service(USB_HOST_FIXTURE)
        order.clear()
        self.runtime.release()

        self.assertEqual(
            order, ["usb_host.close_all", "driver", "ppk2.release_claim"]
        )

    def test_an_unbuilt_capability_is_not_built_by_teardown(self):
        calls = []

        def factory(testbed):
            calls.append(testbed.id)
            return FakeService()

        runtime = TestBedRuntime(
            self.make_config(UNWIRED_CONFIG).testbeds[0],
            host_factories={LA_FIXTURE: factory},
        )
        runtime.allocate("holder", [])
        runtime.host_release(phase=0)
        runtime.host_release(phase=1)
        runtime.host_shutdown()
        self.assertEqual(calls, [])

    def test_shutdown_calls_the_hooks_in_table_order(self):
        # Two capabilities that both shut down, so the assertion can tell the
        # table's order from an arbitrary one: reversing the table must fail.
        order = []

        class RecordingService(FakeService):
            def __init__(self, name):
                super().__init__(name)

            def shutdown(self):
                order.append(f"{self.name}.shutdown")

        runtime = TestBedRuntime(
            self.make_config(WIRED_CONFIG).testbeds[0],
            host_factories={
                PPK2_FIXTURE: lambda testbed: RecordingService("ppk2"),
                LA_FIXTURE: lambda testbed: RecordingService("logic_analyzer"),
            },
        )
        runtime.host_service(PPK2_FIXTURE)
        runtime.host_service(LA_FIXTURE)
        runtime.host_shutdown()
        self.assertEqual(order, ["ppk2.shutdown", "logic_analyzer.shutdown"])

    def test_one_failing_shutdown_does_not_leave_the_next_capability_open(self):
        # The process is exiting: a supply that cannot close its port must not
        # cost the analyzer its cleanup, or the port stays held with nothing
        # left to release it.
        closed = []

        class FailingService(FakeService):
            def shutdown(self):
                raise RuntimeError("the supply refused to close")

        class RecordingService(FakeService):
            def shutdown(self):
                closed.append(self.name)

        runtime = TestBedRuntime(
            self.make_config(WIRED_CONFIG).testbeds[0],
            host_factories={
                PPK2_FIXTURE: lambda testbed: FailingService("ppk2"),
                LA_FIXTURE: lambda testbed: RecordingService("logic_analyzer"),
            },
        )
        runtime.host_service(PPK2_FIXTURE)
        runtime.host_service(LA_FIXTURE)
        with self.assertLogs("lab.agent", "ERROR") as logs:
            runtime.host_shutdown()
        self.assertEqual(closed, ["logic_analyzer"])
        # The failure is reported, not swallowed: a silent except here leaves a
        # port held with nothing in the log to point at.
        self.assertTrue(
            any("ppk2" in line for line in logs.output), logs.output
        )

    def test_a_prepare_hook_reading_its_own_capability_does_not_deadlock(self):
        # The hook runs with no capability lock held, so a hook that goes back
        # through the runtime for its own ports -- or its own service -- must
        # complete rather than wait forever on a lock the same thread holds.
        finished = threading.Event()
        seen = {}

        def prepare(runtime, service):
            seen["ports"] = runtime.host_ports("oscilloscope")
            seen["other"] = runtime.host_ports(PPK2_FIXTURE)
            seen["service"] = runtime.host_service("oscilloscope")
            # The hook must run outside the capability's own lock: holding it
            # while reading another capability would put two slot locks in one
            # thread's stack, the lock order this module avoids.
            seen["own_lock_held"] = runtime._hosts["oscilloscope"].lock.locked()
            finished.set()

        entry = HostCapability(
            "oscilloscope",
            lambda testbed: FakeService("oscilloscope"),
            LookupError,
            RuntimeError,
            prepare=prepare,
            teardown_phase=1,
        )
        import lab.agent.testbed as testbed_module

        saved = testbed_module.HOST_CAPABILITIES
        testbed_module.HOST_CAPABILITIES = (
            HOST_CAPABILITIES[:1] + (entry,) + HOST_CAPABILITIES[1:]
        )
        self.addCleanup(setattr, testbed_module, "HOST_CAPABILITIES", saved)

        runtime = TestBedRuntime(
            self.make_config(WIRED_CONFIG).testbeds[0],
            host_factories={
                USB_HOST_FIXTURE: lambda testbed: FakeService("usb_host"),
                PPK2_FIXTURE: lambda testbed: FakeService("ppk2"),
            },
        )
        # Daemon so a regression that deadlocks fails the assertion and lets
        # the interpreter exit; a non-daemon worker would hang the whole run.
        worker = threading.Thread(
            target=runtime.host_service, args=("oscilloscope",), daemon=True
        )
        worker.start()
        worker.join(5.0)
        self.assertFalse(worker.is_alive(), "prepare deadlocked on its own lock")
        self.assertTrue(finished.is_set())
        self.assertEqual(seen["ports"], ())
        self.assertEqual(seen["other"], ())
        self.assertFalse(seen["own_lock_held"], "prepare ran under its own lock")
        self.assertIsNotNone(seen["service"])

    def test_the_ppk2_resolved_port_is_published_to_the_registry(self):
        # usb_host no longer keeps a local set of PPK2 ports: the claim
        # publishes them by owner, and usb_host asks the registry at open time.
        # Build the USB view first, before the supply has resolved anything:
        # this is the ordering a ``capabilities`` route produces.
        registry.reset()
        self.addCleanup(registry.reset)
        runtime = self.runtime
        runtime.host_service(USB_HOST_FIXTURE)
        self.assertEqual(registry.reserved(), ())
        runtime.allocate("holder", [PPK2_FIXTURE])
        self.assertIn(registry.normalize_port("COM7"), registry.reserved())

        runtime.host_shutdown()
        self.assertEqual(registry.reserved(), ())

    def test_host_ports_reports_nothing_until_the_service_is_built(self):
        self.assertEqual(self.runtime.host_ports(PPK2_FIXTURE), ())
        self.runtime.host_service(PPK2_FIXTURE).port = "COM9"
        self.assertEqual(self.runtime.host_ports(PPK2_FIXTURE), ("COM9",))

    def test_host_ports_reports_nothing_for_a_service_without_status(self):
        # ``host_ports`` is a generic seam for prepare hooks, so a stand-in
        # without ``status`` has to answer "no ports" rather than raise: an
        # AttributeError there is a ``capabilities`` 200 turned into a 500.
        class NoStatus(FakeService):
            status = None

        runtime = TestBedRuntime(
            self.make_config(WIRED_CONFIG).testbeds[0],
            host_factories={
                PPK2_FIXTURE: lambda testbed: NoStatus("ppk2"),
                USB_HOST_FIXTURE: lambda testbed: FakeService("usb_host"),
            },
        )
        runtime.host_service(PPK2_FIXTURE)
        self.assertEqual(runtime.host_ports(PPK2_FIXTURE), ())
        self.assertTrue(runtime.host_capabilities(USB_HOST_FIXTURE)["supported"])

    def test_a_factory_for_a_capability_the_table_does_not_know_is_refused(self):
        with self.assertRaises(ValueError) as caught:
            TestBedRuntime(
                self.make_config(WIRED_CONFIG).testbeds[0],
                host_factories={"usb-host": lambda testbed: FakeService()},
            )
        message = str(caught.exception)
        self.assertIn("usb-host", message)
        self.assertIn(USB_HOST_FIXTURE, message)

    def test_an_unknown_capability_is_refused(self):
        from lab.agent.errors import TestbedError

        with self.assertRaises(TestbedError):
            self.runtime.host_service("oscilloscope")

    def test_a_factory_cannot_replace_a_built_service(self):
        from lab.agent.errors import TestbedError

        self.runtime.host_service(LA_FIXTURE)
        with self.assertRaises(TestbedError):
            self.runtime.set_host_factory(LA_FIXTURE, lambda testbed: FakeService())

    def test_set_host_factory_injects_before_first_use(self):
        injected = FakeService()
        self.runtime.set_host_factory(LA_FIXTURE, lambda testbed: injected)
        self.assertIs(self.runtime.host_service(LA_FIXTURE), injected)


class TestAFourthCapabilityIsOneRow(LabTestCase):
    """A capability that exists only as a table row is served end to end.

    This is the acceptance criterion for the registry: the entry below adds no
    method to :class:`TestBedRuntime`, no change to the shared route/plumbing and
    no second configuration table -- the config loader derives its block
    validation from the same row. What the test cannot show is a fourth *device
    module*; the row points at a stand-in service instead.
    """

    CONFIG = f"""
runner:
  name: test-runner
  host: 127.0.0.1
  port: 0
  console_poll: 0.01

testbed:
  - id: tb_scope
    platform: sf32lb52-lcd_n16r8
    console:
      port: {serial_port_for_test(13)}
    connections:
      - fixture: oscilloscope
        scope:
          probe: 1x
"""

    def setUp(self):
        super().setUp()
        self.service = FakeService("oscilloscope")
        self.entry = HostCapability(
            "oscilloscope",
            lambda testbed: self.service,
            LookupError,
            PermissionError,
            on_allocate="claim",
            on_release="release_claim",
            on_shutdown="shutdown",
            teardown_phase=1,
            option_key="scope",
            parse_options=self._parse_scope,
        )
        self._install_row(self.entry)

    @staticmethod
    def _parse_scope(value, where='"scope"'):
        if value is not None and not isinstance(value, dict):
            raise ConfigError(f"{where} must be a mapping")
        return value or {}

    def _install_row(self, entry):
        # Two names hold the table: the registry module, which derives the
        # config blocks from it, and the runtime module, which imported it. A
        # row that is only in one of them is not "one row" at all.
        import lab.agent.host_capabilities as registry_module
        import lab.agent.testbed as testbed_module

        for module in (registry_module, testbed_module):
            saved = module.HOST_CAPABILITIES
            module.HOST_CAPABILITIES = saved + (entry,)
            self.addCleanup(setattr, module, "HOST_CAPABILITIES", saved)

    def test_a_new_row_gets_the_gate_the_lifecycle_and_the_service(self):
        runtime = TestBedRuntime(self.make_config(self.CONFIG).testbeds[0])
        self.assertIs(runtime.host_service("oscilloscope"), self.service)
        with self.assertRaises(LookupError):
            runtime.host_for_request("oscilloscope")
        runtime.allocate("holder", ["oscilloscope"])
        self.assertIn("claim", self.service.calls)
        self.assertIs(runtime.host_for_request("oscilloscope"), self.service)
        self.assertIs(runtime.host_call("oscilloscope", lambda s: s), self.service)
        runtime.host_release(phase=1)
        self.assertIn("oscilloscope.release_claim", self.service.calls)
        runtime.host_shutdown()
        self.assertIn("oscilloscope.shutdown", self.service.calls)

    def test_the_rows_block_can_be_loaded(self):
        # This only proves the config *loads* with the row present: an unknown
        # block is ignored rather than rejected, so a stale hand-written table
        # in config.py would still pass here. The assertion that the block is
        # actually attributed to this row is the negative sibling below, which
        # puts the same block on another capability and expects a refusal.
        parsed = self.make_config(self.CONFIG)
        self.assertEqual(len(parsed.testbeds), 1)

    def test_the_rows_block_is_refused_on_another_connection(self):
        misplaced = self.CONFIG.replace(
            "      - fixture: oscilloscope\n        scope:\n          probe: 1x\n",
            "      - fixture: usb_host\n        scope:\n          probe: 1x\n",
        )
        self.assertNotEqual(misplaced, self.CONFIG)
        with self.assertRaises(ConfigError) as caught:
            self.make_config(misplaced)
        self.assertIn('belongs on a "oscilloscope" connection', str(caught.exception))


class TestRealServicesComeFromTheTable(LabTestCase):
    """Without an injected factory, a row builds its own module's service."""

    def test_the_supply_row_builds_the_real_service(self):
        runtime = TestBedRuntime(self.make_config(WIRED_CONFIG).testbeds[0])
        service = runtime.host_service(PPK2_FIXTURE)
        self.assertIsInstance(service, Ppk2Service)


class BlockingClaimService(FakeService):
    """A supply whose power-up blocks until the test lets it finish."""

    def __init__(self) -> None:
        super().__init__("ppk2")
        self.claim_entered = threading.Event()
        self.claim_release = threading.Event()

    def claim(self):
        self.calls.append("claim")
        self.port = "COM7"
        self.claim_entered.set()
        self.claim_release.wait(5.0)


class TestAllocationPublishesAfterThePowerUp(LabTestCase):
    """A claim becomes visible only once the supply is up.

    The board reads as unallocated while its PPK2 is being opened, so a supply
    route that arrives in that window is refused instead of driving a device
    whose binding voltage has not been set yet. A second allocation waits on the
    operation lock and is then refused by the holder.
    """

    def setUp(self):
        super().setUp()
        self.service = BlockingClaimService()
        self.addCleanup(self.service.claim_release.set)
        self.runtime = TestBedRuntime(
            self.make_config(WIRED_CONFIG).testbeds[0],
            host_factories={PPK2_FIXTURE: lambda testbed: self.service},
        )

    def test_a_supply_route_does_not_pass_the_gate_while_initialising(self):
        worker = threading.Thread(
            target=self.runtime.allocate, args=("job-1", [PPK2_FIXTURE])
        )
        worker.start()
        try:
            self.assertTrue(self.service.claim_entered.wait(2.0))
            self.assertIsNone(self.runtime.holder)
            with self.assertRaises(Ppk2NotAllocated):
                self.runtime.host_call(PPK2_FIXTURE, lambda service: service.status())
            with self.assertRaises(AllocationError):
                self.runtime.allocate("job-2", [PPK2_FIXTURE], block=False)
        finally:
            self.service.claim_release.set()
            worker.join(5.0)

        self.assertFalse(worker.is_alive())
        self.assertEqual(self.runtime.holder, "job-1")
        self.assertEqual(
            self.runtime.host_call(PPK2_FIXTURE, lambda service: service.status())[
                "port"
            ],
            "COM7",
        )


class TestExclusiveHostCall(LabTestCase):
    """Supply commands queue behind a flash; status does not.

    A flash and a supply change on one board fight over the hardware, so the
    supply command waits for the operation lock instead of being refused. A
    measurement read is deliberately outside that class: measuring current
    through a flash is a legitimate use.
    """

    def setUp(self):
        super().setUp()
        self.service = FakeService("ppk2")
        self.runtime = TestBedRuntime(
            self.make_config(WIRED_CONFIG).testbeds[0],
            host_factories={PPK2_FIXTURE: lambda testbed: self.service},
        )
        self.runtime.allocate("holder", [PPK2_FIXTURE])

    def hold_operation(self):
        """Hold the board's operation lock from another thread."""
        holding = threading.Event()
        release = threading.Event()

        def hold():
            with self.runtime._op_lock:
                holding.set()
                release.wait(5.0)

        thread = threading.Thread(target=hold, daemon=True)
        thread.start()
        # LIFO: release the lock before joining, so a failed assertion does not
        # leave the teardown waiting out the hold.
        self.addCleanup(thread.join, 5)
        self.addCleanup(release.set)
        self.assertTrue(holding.wait(2.0), "the worker never took the op lock")
        return release

    def test_an_exclusive_call_waits_for_the_operation_lock(self):
        release = self.hold_operation()
        seen = []
        worker = threading.Thread(
            target=lambda: self.runtime.host_call(
                PPK2_FIXTURE, lambda service: seen.append("off"), exclusive=True
            )
        )
        worker.start()
        worker.join(0.2)
        self.assertTrue(worker.is_alive(), "the supply command did not wait")
        self.assertEqual(seen, [])

        release.set()
        worker.join(5.0)
        self.assertEqual(seen, ["off"])

    def test_a_non_exclusive_call_runs_while_the_operation_lock_is_held(self):
        release = self.hold_operation()
        results = []
        worker = threading.Thread(
            target=lambda: results.append(
                self.runtime.host_call(PPK2_FIXTURE, lambda service: service.status())
            )
        )
        worker.start()
        worker.join(1.0)
        self.assertFalse(worker.is_alive(), "status waited for the operation")
        self.assertEqual(results[0]["port"], "COM7")
        release.set()

    def test_a_command_queued_across_a_new_allocation_is_refused(self):
        # A release and a new allocation fit inside one supply command's wait
        # for ``_op_lock``. The command was issued against the old claim, so it
        # must not reach the new owner's supply -- and saying "not allocated"
        # is the truthful answer, not "the fixture was not requested".
        holding = threading.Event()
        proceed = threading.Event()
        switched = threading.Event()
        self.addCleanup(proceed.set)

        def hold_and_reallocate():
            # ``_op_lock`` is re-entrant: the thread that owns it (the "flash"
            # this command queues behind) can release and allocate meanwhile.
            with self.runtime._op_lock:
                holding.set()
                proceed.wait(5.0)
                self.runtime.release("holder")
                self.runtime.allocate("new-holder", [PPK2_FIXTURE])
                switched.set()

        holder = threading.Thread(target=hold_and_reallocate, daemon=True)
        self.addCleanup(holder.join, 5)
        holder.start()
        self.assertTrue(holding.wait(2.0), "the holder never took the op lock")

        seen = []
        errors = []

        def supply_off():
            try:
                self.runtime.host_call(
                    PPK2_FIXTURE, lambda service: seen.append("off"), exclusive=True
                )
            except Exception as exc:  # noqa: BLE001 - asserted below
                errors.append(exc)

        worker = threading.Thread(target=supply_off, daemon=True)
        worker.start()
        worker.join(0.2)
        self.assertTrue(worker.is_alive(), "the supply command did not wait")

        proceed.set()
        self.assertTrue(switched.wait(2.0), "the allocation never changed")
        worker.join(5.0)
        self.assertFalse(worker.is_alive())
        self.assertEqual(seen, [], "the old claim reached the new owner's supply")
        self.assertEqual(len(errors), 1)
        self.assertIsInstance(errors[0], Ppk2NotAllocated)
        self.assertIn("allocation changed", str(errors[0]))


class TestDebugLeasePowersTheBench(LabTestCase):
    """A debug lease stands in for an allocation, including the supply.

    The lease is what powers the bench and its holder is the only user of the
    board, so the supply routes pass the gate while it is live. A renewal does
    not power up again, and letting the lease go -- released or expired --
    drops power with it.
    """

    def setUp(self):
        super().setUp()
        self.service = FakeService("ppk2")
        self.runtime = TestBedRuntime(
            self.make_config(WIRED_CONFIG).testbeds[0],
            host_factories={PPK2_FIXTURE: lambda testbed: self.service},
        )

    def test_the_first_lease_claims_the_supply_and_a_renewal_does_not(self):
        self.runtime.acquire_debug_lease("cli-1")
        self.assertEqual(self.service.calls, ["claim"])

        self.runtime.acquire_debug_lease("cli-1")
        self.assertEqual(self.service.calls, ["claim"])

    def test_releasing_the_lease_cuts_the_power(self):
        self.runtime.acquire_debug_lease("cli-1")

        self.runtime.release_debug_lease("cli-1")

        self.assertIn("ppk2.release_claim", self.service.calls)

    def test_an_expired_lease_cuts_the_power_when_it_is_noticed(self):
        self.runtime.acquire_debug_lease("cli-1", ttl=0.01)
        time.sleep(0.02)

        self.runtime.debug_lease_info()

        self.assertIn("ppk2.release_claim", self.service.calls)

    def test_a_live_lease_passes_the_gate_and_its_end_does_not(self):
        self.runtime.acquire_debug_lease("cli-1")
        self.assertIs(
            self.runtime.host_call(PPK2_FIXTURE, lambda service: service),
            self.service,
        )

        self.runtime.release_debug_lease("cli-1")
        with self.assertRaises(Ppk2NotAllocated):
            self.runtime.host_call(PPK2_FIXTURE, lambda service: service)

    def test_a_lease_passes_the_gate_without_a_fixture_declaration(self):
        # The debug session never declares fixtures, and the binding may not
        # even wire the supply; the lease itself is the permission.
        runtime = TestBedRuntime(
            self.make_config(UNWIRED_CONFIG).testbeds[0],
            host_factories={PPK2_FIXTURE: lambda testbed: self.service},
        )
        runtime.acquire_debug_lease("cli-1")

        self.assertIs(
            runtime.host_call(PPK2_FIXTURE, lambda service: service),
            self.service,
        )
        self.assertNotIn("claim", self.service.calls)


if __name__ == "__main__":
    unittest.main()
