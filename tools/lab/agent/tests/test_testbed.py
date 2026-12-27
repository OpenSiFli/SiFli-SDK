# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Tests for the testbed runtime: allocation, preparation and dispatch.

The exclusivity rule is the one that matters most. Two test programs sharing a
board produce results that look like firmware bugs and are almost impossible to
diagnose after the fact, so it is enforced here rather than trusted to callers.
"""

from __future__ import annotations

import threading
import time
import unittest
from unittest import mock

from _support import CONFIG_YAML  # noqa: F401  (also fixes sys.path)
from _support import FakeJLink
from _support import FakeSerialTransport
from _support import LabTestCase
from _support import allocate_one
from _support import serial_port_for_test

from lab.agent import testbed as testbed_module
from lab.agent.errors import AllocationError
from lab.agent.errors import LabAgentError
from lab.agent.errors import RelayNotAvailable
from lab.agent.errors import TestbedError
from lab.agent.errors import TransportError
from lab.instruments.ppk2.base import PPK2_FIXTURE
from lab.agent.testbed import LabManager
from lab.agent.testbed import allocate_request_from_mapping


class _SlowCloseTransport(FakeSerialTransport):
    """A port whose close blocks, so a concurrent reopen can be observed."""

    def __init__(self) -> None:
        super().__init__()
        self.closing = threading.Event()
        self.allow_close = threading.Event()

    def close(self) -> None:
        self.closing.set()
        self.allow_close.wait(5)
        super().close()


class TestAllocation(LabTestCase):
    TWO_PEERS_CONFIG = f"""
    runner:
      name: test-runner
      host: 127.0.0.1
      port: 0
      console_poll: 0.01

    testbed:
      - id: tb_a
        platform: sf32lb52-lcd_n16r8
        console:
          port: {serial_port_for_test(13)}
        connections:
          - fixture: ble_peer
            console:
              port: {serial_port_for_test(99)}

      - id: tb_b
        platform: sf32lb52-lcd_n16r8
        console:
          port: {serial_port_for_test(14)}
        connections:
          - fixture: ble_peer
            console:
              port: {serial_port_for_test(98)}
    """

    def test_a_releasing_testbed_is_skipped_by_selection(self):
        # A board being torn down is not free: its per-claim state is still
        # being cleared. Selection must pick another candidate instead of the
        # releasing one and then failing the allocation.
        manager = self.make_manager(self.TWO_PEERS_CONFIG)
        first = allocate_one(manager, {"testbed_id": "tb_a"})
        entered = threading.Event()
        finish = threading.Event()
        original = first._teardown

        def slow_teardown():
            entered.set()
            finish.wait(5)
            original()

        first._teardown = slow_teardown  # type: ignore[method-assign]
        release = threading.Thread(target=manager.release, args=("tb_a",))
        release.start()
        try:
            self.assertTrue(entered.wait(2), "release never reached teardown")
            chosen = allocate_one(
                manager, {"platform": "sf32lb52-lcd_n16r8", "fixtures": ["ble_peer"]}
            )
            self.assertEqual(chosen.testbed.id, "tb_b")
        finally:
            finish.set()
            release.join(5)

    def test_a_testbed_has_exactly_one_holder(self):
        manager = self.make_manager()
        runtime = allocate_one(manager, {"testbed_id": "tb_01", "holder": "job-1"})
        self.assertTrue(runtime.busy)
        self.assertEqual(runtime.holder, "job-1")

    def test_a_second_claim_is_refused_and_names_the_holder(self):
        manager = self.make_manager()
        allocate_one(manager, {"testbed_id": "tb_01", "holder": "job-1"})
        with self.assertRaises(AllocationError) as caught:
            allocate_one(manager, {"testbed_id": "tb_01", "holder": "job-2"})
        message = str(caught.exception)
        self.assertIn("job-1", message)
        self.assertIn("tb_01", message)

    def test_release_frees_the_testbed_for_the_next_job(self):
        manager = self.make_manager()
        allocate_one(manager, {"testbed_id": "tb_01", "holder": "job-1"})
        manager.release("tb_01", "job-1")
        runtime = allocate_one(manager, {"testbed_id": "tb_01", "holder": "job-2"})
        self.assertEqual(runtime.holder, "job-2")

    def test_release_by_a_different_holder_is_refused(self):
        manager = self.make_manager()
        allocate_one(manager, {"testbed_id": "tb_01", "holder": "job-1"})
        with self.assertRaises(AllocationError):
            manager.release("tb_01", "job-2")
        self.assertTrue(manager.get("tb_01").busy, "a refused release must not free it")

    def test_release_is_idempotent(self):
        manager = self.make_manager()
        allocate_one(manager, {"testbed_id": "tb_01"})
        manager.release("tb_01")
        manager.release("tb_01")  # must not raise
        self.assertFalse(manager.get("tb_01").busy)

    def test_release_closes_the_console(self):
        manager = self.make_manager()
        runtime = allocate_one(manager, {"testbed_id": "tb_01"})
        runtime.console_open()
        self.assertTrue(runtime.describe()["console_open"])

        manager.release("tb_01")
        self.assertFalse(runtime.describe()["console_open"])
        self.assertEqual(manager.transports["tb_01"].closed, 1)

    def test_an_unknown_testbed_id_is_reported(self):
        manager = self.make_manager()
        with self.assertRaises(TestbedError) as caught:
            manager.get("no_such_testbed")
        self.assertIn("tb_01", str(caught.exception))  # says what does exist


class _BlockingClaimService:
    """A supply whose power-up blocks, so the initialisation window is real."""

    def __init__(self) -> None:
        self.port = None
        self.claim_entered = threading.Event()
        self.claim_release = threading.Event()

    def capabilities(self):
        return {"supported": True}

    def status(self):
        return {"port": self.port}

    def claim(self):
        self.port = "COM7"
        self.claim_entered.set()
        self.claim_release.wait(5.0)

    def release_claim(self):
        self.port = None

    def shutdown(self):
        self.port = None


class TestManagerDoesNotHoldTheBenchDuringAPowerUp(LabTestCase):
    """One board's power-up must not stall the rest of the bench.

    Bringing a PPK2 bench up waits for the supply to enumerate -- up to 15 s --
    so the manager decides and reserves under its lock but claims the runtime
    outside it. The reservation is what keeps a concurrent request off the
    board in between.
    """

    CONFIG = f"""
    runner:
      name: test-runner
      host: 127.0.0.1
      port: 0
      console_poll: 0.01

    testbed:
      - id: tb_a
        platform: sf32lb52-lcd_n16r8
        console:
          port: {serial_port_for_test(13)}
        connections:
          - fixture: ppk2
            ppk2:
              port: COM7
              voltage_mv: 3300

      - id: tb_b
        platform: eh-lb563
        console:
          port: {serial_port_for_test(30)}
    """

    def setUp(self):
        super().setUp()
        self.service = _BlockingClaimService()
        self.addCleanup(self.service.claim_release.set)
        self.manager = LabManager(
            self.make_config(self.CONFIG),
            sdk_root=self.root,
            host_factories={PPK2_FIXTURE: lambda testbed: self.service},
        )
        self.addCleanup(self.manager.shutdown)

    @staticmethod
    def request(testbed_id: str, fixtures=None, holder=None):
        role = {"role": "dut", "testbed_id": testbed_id}
        if fixtures:
            role["fixtures"] = list(fixtures)
        body = {"roles": [role]}
        if holder is not None:
            body["holder"] = holder
        return allocate_request_from_mapping(body)

    def start_in_background(self, target):
        errors = []

        def run():
            try:
                target()
            except Exception as exc:  # noqa: BLE001 - asserted by the caller
                errors.append(exc)

        worker = threading.Thread(target=run)
        worker.start()
        self.addCleanup(worker.join, 5.0)
        return worker, errors

    def test_another_board_allocates_while_one_power_up_blocks(self):
        worker, errors = self.start_in_background(
            lambda: self.manager.allocate(self.request("tb_a", [PPK2_FIXTURE]))
        )
        self.assertTrue(
            self.service.claim_entered.wait(2.0), "the claim never started"
        )

        # The timing measurement has to be the first manager call made while
        # the power-up is blocked: a manager lock held across the power-up would
        # show up here as a multi-second wait.
        started = time.monotonic()
        allocation = self.manager.allocate(self.request("tb_b"))
        elapsed = time.monotonic() - started
        self.assertLess(elapsed, 1.0, f"the other board waited {elapsed:.2f}s")
        self.assertEqual(list(allocation.duts), ["dut"])

        # The board being initialised is reserved, not free.
        with self.assertRaises(AllocationError):
            self.manager.allocate(self.request("tb_a", [PPK2_FIXTURE]))

        self.service.claim_release.set()
        worker.join(5.0)
        self.assertFalse(worker.is_alive())
        self.assertEqual(errors, [])
        self.assertEqual(self.manager.get("tb_a").holder, "anonymous")

    def test_taking_a_lease_does_not_stall_the_next_boards_allocation(self):
        worker, errors = self.start_in_background(
            lambda: self.manager.acquire_debug_lease("tb_a", "cli-1")
        )
        self.assertTrue(
            self.service.claim_entered.wait(2.0), "the claim never started"
        )

        started = time.monotonic()
        self.manager.allocate(self.request("tb_b"))
        elapsed = time.monotonic() - started
        self.assertLess(elapsed, 1.0, f"the other board waited {elapsed:.2f}s")

        self.service.claim_release.set()
        worker.join(5.0)
        self.assertEqual(errors, [])
        lease = self.manager.get("tb_a").debug_lease_info()
        self.assertEqual(lease["holder"], "cli-1")


class TestCapabilityMatching(LabTestCase):
    def test_a_request_is_matched_on_fixture(self):
        manager = self.make_manager()
        runtime = allocate_one(manager, {"fixtures": ["i2c_sensor"], "holder": "j"})
        self.assertEqual(runtime.testbed.id, "tb_01")

    def test_a_request_is_matched_on_platform(self):
        manager = self.make_manager()
        runtime = allocate_one(manager, {"platform": "eh-lb563", "holder": "j"})
        self.assertEqual(runtime.testbed.id, "tb_02")

    def test_two_testbeds_offering_the_same_fixture_are_interchangeable(self):
        # Both testbeds offer spi_nor_flash:spi1, so the first in binding order
        # wins, and the second is used once the first is taken.
        manager = self.make_manager()
        first = allocate_one(
            manager, {"fixtures": ["spi_nor_flash:spi1"], "holder": "j1"}
        )
        second = allocate_one(
            manager, {"fixtures": ["spi_nor_flash:spi1"], "holder": "j2"}
        )
        self.assertEqual((first.testbed.id, second.testbed.id), ("tb_01", "tb_02"))

    def test_an_unsatisfiable_request_explains_why(self):
        manager = self.make_manager()
        with self.assertRaises(AllocationError) as caught:
            allocate_one(manager, {"fixtures": ["spi_nor_flash:spi9"], "holder": "j"})
        message = str(caught.exception)
        self.assertIn("spi_nor_flash:spi9", message)
        self.assertIn("offers", message)

    def test_all_candidates_busy_is_reported_as_such(self):
        manager = self.make_manager()
        allocate_one(manager, {"fixtures": ["spi_nor_flash:spi1"], "holder": "j1"})
        allocate_one(manager, {"fixtures": ["spi_nor_flash:spi1"], "holder": "j2"})
        with self.assertRaises(AllocationError) as caught:
            allocate_one(manager, {"fixtures": ["spi_nor_flash:spi1"], "holder": "j3"})
        self.assertIn("busy", str(caught.exception))

    def test_a_scalar_is_accepted_where_a_list_is_expected(self):
        request = allocate_request_from_mapping(
            {"roles": [{"role": "dut", "fixtures": "i2c_sensor"}]}
        )
        self.assertEqual(request.roles[0].fixtures, ["i2c_sensor"])

    def test_a_bad_field_type_is_rejected(self):
        with self.assertRaises(AllocationError):
            allocate_request_from_mapping(
                {"roles": [{"role": "dut", "fixtures": {"not": "a list"}}]}
            )

    def test_a_non_string_role_name_is_refused(self):
        # Stringifying it would answer with a key the caller never sent.
        for name in (123, ["master"], {"role": "master"}, True):
            with self.subTest(name=name):
                with self.assertRaises(AllocationError) as caught:
                    allocate_request_from_mapping({"roles": [{"role": name}]})
                self.assertIn("string", str(caught.exception))

    def test_roles_are_required(self):
        # The flat single-testbed body is gone with protocol 4: one way to say
        # it, so the two sides cannot disagree about which one was meant.
        with self.assertRaises(AllocationError) as caught:
            allocate_request_from_mapping({"testbed_id": "tb_01"})
        self.assertIn("roles", str(caught.exception))

    def test_a_duplicate_role_is_refused(self):
        with self.assertRaises(AllocationError) as caught:
            allocate_request_from_mapping(
                {"roles": [{"role": "a"}, {"role": "a"}]}
            )
        self.assertIn('duplicate role "a"', str(caught.exception))


class TestJLinkDeviceResolution(LabTestCase):
    """Which device name the probe gets, and from where.

    A generated ``download.jlink`` names images and addresses but not the device
    it programs, and that name picks the flash algorithm. So it comes from
    somewhere else, and before the firmware travelled the only somewheres a lab
    on another machine had were its own config and its own checkout -- the
    second being a board file from a possibly different revision, whose wrong
    answer produces a flash that succeeds against the wrong algorithm.

    Driven through ``runtime.jlink()`` rather than through the resolver alone:
    what matters is the name the probe is actually built with.
    """

    def a_runtime(self, platform: str = "my-board", device: str = ""):
        """A testbed whose probe is really constructed, with JLinkExe stubbed."""
        configured = f"                jlink: {{device: {device}}}\n" if device else ""
        manager = self.make_manager(
            f"""
            testbed:
              - id: tb
                platform: {platform}
                console: {{port: {serial_port_for_test(1)}}}
{configured}"""
        )
        runtime = manager.get("tb")
        runtime._jlink_factory = None  # take the real construction path
        return runtime

    def the_probe_device(self, runtime) -> str:
        with mock.patch.object(testbed_module, "find_jlink", lambda _path: "JLinkExe"):
            return runtime.jlink().device

    def stage(
        self,
        runtime,
        device: str = "",
        platform: str = "my-board",
        suffix: str = "",
    ) -> None:
        """Put a package in front of the testbed, as a run would."""
        payload = self.a_firmware_package(
            platform=platform, jlink_device=device, suffix=suffix
        )
        runtime.firmware.path(runtime.firmware.stage(payload)["token"])

    def a_board_file(self, device: str) -> None:
        self.write(
            "customer/boards/my-board/hcpu/rtconfig.py",
            f"JLINK_DEVICE = '{device}'\n",
        )

    def test_the_config_wins_when_it_names_one(self):
        # A person who wrote the device into their own config meant it, and they
        # are the one holding the probe.
        self.a_board_file("FROM_RTCONFIG")
        runtime = self.a_runtime(device="FROM_CONFIG")
        self.stage(runtime, "FROM_PACKAGE")
        self.assertEqual(self.the_probe_device(runtime), "FROM_CONFIG")

    def test_the_package_is_used_when_the_config_is_silent(self):
        # The case the package was made to carry: the board file on *this*
        # machine says something else, and this machine is not the one that
        # built the image.
        self.a_board_file("FROM_RTCONFIG")
        runtime = self.a_runtime()
        self.stage(runtime, "FROM_PACKAGE")
        self.assertEqual(self.the_probe_device(runtime), "FROM_PACKAGE")

    def test_the_checkout_is_the_last_resort(self):
        self.a_board_file("FROM_RTCONFIG")
        runtime = self.a_runtime()
        self.assertEqual(self.the_probe_device(runtime), "FROM_RTCONFIG")

    def test_a_package_that_says_nothing_falls_through_to_the_checkout(self):
        # Boards that are not real hardware declare no device, and the package
        # omits the field rather than carrying an empty name.
        self.a_board_file("FROM_RTCONFIG")
        runtime = self.a_runtime()
        self.stage(runtime, "")
        self.assertEqual(self.the_probe_device(runtime), "FROM_RTCONFIG")

    def test_the_next_runs_package_builds_its_own_probe(self):
        # The device travels with the package, so a probe built for one run's
        # image must not be handed to the next run's. Claimed and released the
        # way a run does it, because that is the boundary the probe is dropped
        # at -- a release that had nothing to release is not a run.
        self.a_board_file("FROM_RTCONFIG")
        runtime = self.a_runtime()
        runtime.allocate("job-1")
        self.stage(runtime, "FIRST_PACKAGE")
        self.assertEqual(self.the_probe_device(runtime), "FIRST_PACKAGE")

        runtime.release("job-1")
        runtime.allocate("job-2")
        self.stage(runtime, "SECOND_PACKAGE", suffix="2")
        self.assertEqual(self.the_probe_device(runtime), "SECOND_PACKAGE")

    def test_a_testbed_without_a_probe_and_without_board_metadata_fails_clearly(self):
        manager = self.make_manager(
            f"""
            testbed:
              - id: tb
                platform: unknown-board
                console:
                  port: {serial_port_for_test(1)}
            """
        )
        runtime = manager.get("tb")
        runtime._jlink_factory = None
        with self.assertRaises(TestbedError) as caught:
            runtime.jlink()
        self.assertIn("unknown-board", str(caught.exception))


class TestFlashDispatch(LabTestCase):
    def test_crossed_switches_are_reserved_in_the_same_order_before_boot(self):
        runtime = self.make_manager().get("tb_01")
        events = []
        transport = mock.Mock()
        transport.switchon.side_effect = lambda channel: events.append("on")
        registry = testbed_module._SharedSwitchRegistry(lambda *_: transport)
        runtime._switch_registry = registry
        runtime.switches = {"a": {}, "b": {}}
        for key in runtime.switches:
            lock = mock.MagicMock()
            lock.__enter__.side_effect = lambda *args, key=key: events.append(key)
            registry._pulse_locks[key] = lock
        for boot, reset in (("a", "b"), ("b", "a"), ("a", "a")):
            events.clear()
            with mock.patch.object(runtime, "_boot_options", return_value={
                "method": "switch", "switch": boot, "channel": 1,
            }), mock.patch.object(runtime, "_reset_options", return_value={
                "method": "switch", "switch": reset, "channel": 2, "duration": 0.1,
            }):
                runtime.flash("/tmp/build")
            self.assertEqual(events, sorted({boot, reset}) + ["on", reset])

    def test_flash_log_is_detached_before_releasing_operation_lock(self):
        runtime = self.make_manager().get("tb_01")
        with mock.patch.object(runtime, "_flash_locked", return_value="first"):
            log = runtime.flash_with_log("/tmp/build")
        self.assertEqual(log["data"], "Zmlyc3Q=")
        self.assertIsNone(runtime._last_flash_log)
        with mock.patch.object(runtime, "_flash_locked", side_effect=RuntimeError("failed")):
            with self.assertRaises(RuntimeError):
                runtime.flash_with_log("/tmp/build")
        self.assertIsNone(runtime.prepare(reset=False))

    def test_repeated_prepare_flashes_and_resets(self):
        manager = self.make_manager()
        runtime = manager.get("tb_01")
        first = runtime.prepare("/tmp/build", reset=False, firmware_token="same")
        self.assertIsNotNone(first)
        with mock.patch.object(runtime, "reset") as reset:
            self.assertIsNotNone(runtime.prepare("/tmp/build", firmware_token="same"))
        reset.assert_called_once_with(requester=None)
        self.assertEqual(manager.probes["tb_01"].flashed, ["/tmp/build", "/tmp/build"])

    def test_failed_flash_invalidates_the_previous_cached_firmware(self):
        manager = self.make_manager()
        runtime = manager.get("tb_01")
        runtime.flash("/tmp/first", firmware_token="first")
        with mock.patch.object(runtime, "_flash_locked", side_effect=RuntimeError("failed")):
            with self.assertRaisesRegex(RuntimeError, "failed"):
                runtime.flash("/tmp/second", firmware_token="second")
        runtime.flash("/tmp/first", firmware_token="first")
        self.assertEqual(manager.probes["tb_01"].flashed, ["/tmp/first", "/tmp/first"])

    def test_jlink_is_the_default_transport(self):
        manager = self.make_manager(
            f"""
            testbed:
              - id: tb
                platform: b
                console: {{port: {serial_port_for_test(1)}}}
            """
        )
        manager.get("tb").flash("/tmp/build")
        self.assertEqual(manager.probes["tb"].flashed, ["/tmp/build"])

    def test_an_explicit_jlink_method_uses_the_probe(self):
        manager = self.make_manager()
        manager.get("tb_01").flash("/tmp/build")
        self.assertEqual(manager.probes["tb_01"].flashed, ["/tmp/build"])

    def test_a_missing_build_dir_is_refused(self):
        manager = self.make_manager()
        with self.assertRaises(TestbedError):
            manager.get("tb_01").flash("")

    def test_an_unknown_method_is_refused_with_the_valid_ones(self):
        manager = self.make_manager(
            f"""
            testbed:
              - id: tb
                platform: b
                console: {{port: {serial_port_for_test(1)}}}
                flash: {{method: telepathy}}
            """
        )
        with self.assertRaises(TestbedError) as caught:
            manager.get("tb").flash("/tmp/build")
        self.assertIn("telepathy", str(caught.exception))
        self.assertIn("sftool", str(caught.exception))

    def test_sftool_flashing_refuses_while_the_console_holds_the_port(self):
        # The download port IS the console port; pretending otherwise would
        # produce a port conflict or a corrupt download.
        manager = self.make_manager(
            f"""
            testbed:
              - id: tb
                platform: b
                console: {{port: {serial_port_for_test(1)}}}
                flash: {{method: sftool}}
            """
        )
        runtime = manager.get("tb")
        runtime.console_open()
        with self.assertRaises(TestbedError) as caught:
            runtime.flash("/tmp/build")
        self.assertIn("close the console", str(caught.exception))

    @mock.patch.object(testbed_module, "SftoolTransport")
    def test_sftool_defaults_to_the_console_port(self, sftool_transport):
        manager = self.make_manager(
            f"""
            testbed:
              - id: tb
                platform: b
                console: {{port: {serial_port_for_test(1)}}}
                flash: {{method: sftool}}
            """
        )
        manager.get("tb").flash("/tmp/build")
        sftool_transport.assert_called_once_with(
            port=serial_port_for_test(1), sftool=None
        )

    @mock.patch.object(testbed_module, "SftoolTransport")
    def test_sftool_uses_a_separate_flash_port_while_console_is_open(
        self, sftool_transport
    ):
        manager = self.make_manager(
            f"""
            testbed:
              - id: tb
                platform: b
                console: {{port: {serial_port_for_test(1)}}}
                flash: {{method: sftool, port: {serial_port_for_test(2)}}}
            """
        )
        runtime = manager.get("tb")
        runtime.console_open()
        try:
            runtime.flash("/tmp/build")
        finally:
            runtime.console_close()

        sftool_transport.assert_called_once_with(
            port=serial_port_for_test(2), sftool=None
        )
        sftool_transport.return_value.flash.assert_called_once_with("/tmp/build")

    @mock.patch.object(testbed_module, "SftoolTransport")
    def test_sftool_can_use_flash_port_without_a_console(self, sftool_transport):
        manager = self.make_manager(
            f"""
            testbed:
              - id: tb
                platform: b
                flash: {{method: sftool, port: {serial_port_for_test(2)}}}
            """
        )
        manager.get("tb").flash("/tmp/build")
        sftool_transport.assert_called_once_with(
            port=serial_port_for_test(2), sftool=None
        )

    def test_sftool_flashing_needs_a_console_or_flash_port(self):
        manager = self.make_manager(
            """
            testbed:
              - id: tb
                platform: b
                flash: {method: sftool}
            """
        )
        with self.assertRaises(TestbedError) as caught:
            manager.get("tb").flash("/tmp/build")
        self.assertIn("flash.port", str(caught.exception))


class TestPreparation(LabTestCase):
    def test_prepare_flashes_then_resets_in_that_order(self):
        manager = self.make_manager()
        runtime = manager.get("tb_01")
        runtime.prepare(build_dir="/tmp/build")

        # Flash must precede reset: resetting first would boot the old image.
        self.assertEqual(manager.probes["tb_01"].flashed, ["/tmp/build"])
        self.assertEqual(manager.probes["tb_01"].resets, [None])

    def test_prepare_without_a_build_dir_still_resets(self):
        manager = self.make_manager()
        runtime = manager.get("tb_01")
        runtime.prepare()
        self.assertEqual(manager.probes["tb_01"].flashed, [])
        self.assertEqual(len(manager.probes["tb_01"].resets), 1)

    def test_prepare_can_skip_the_reset(self):
        manager = self.make_manager()
        manager.get("tb_01").prepare(build_dir="/tmp/build", reset=False)
        self.assertEqual(manager.probes["tb_01"].flashed, ["/tmp/build"])
        self.assertEqual(manager.probes["tb_01"].resets, [])

    def test_the_watchdog_script_is_passed_through_when_configured(self):
        manager = self.make_manager(
            f"""
            testbed:
              - id: tb
                platform: b
                console: {{port: {serial_port_for_test(1)}}}
                jlink: {{wdt_script: tools/segger/halt_all_cpu_and_disable_all_wdt_56x.jlink}}
            """
        )
        manager.get("tb").reset()
        self.assertEqual(
            manager.probes["tb"].resets,
            ["tools/segger/halt_all_cpu_and_disable_all_wdt_56x.jlink"],
        )


MANUAL_YAML = f"""
testbed:
  - id: tb
    platform: b
    console: {{port: {serial_port_for_test(1)}}}
    reset:
      method: manual
"""

#: The same probe-less bench, but with the boot guaranteed by the download
#: rather than left to whoever is standing there. Same no-op, opposite promise.
AUTO_YAML = f"""
testbed:
  - id: tb
    platform: b
    console: {{port: {serial_port_for_test(1)}}}
    reset:
      method: auto
"""


class TestResetMode(LabTestCase):
    """The two modes that never touch a probe -- and why they are two.

    Both leave the reset to somebody else, but they promise different things,
    and only that difference decides whether an operator is asked and whether a
    harness that writes to the device may run at all. The tests that matter are
    the ones that would let either quietly look like a probed bench: the probe
    must never be built, and the mode must reach the caller that has to tell
    them apart.
    """

    def test_manual_reset_does_not_touch_the_probe(self):
        manager = self.make_manager(MANUAL_YAML)
        self.assertEqual(manager.get("tb").reset(), "")
        # The whole point: no probe is constructed, so a lab without J-Link
        # installed can still run this board.
        self.assertEqual(manager.probes, {})

    def test_manual_reset_survives_the_prepare_preamble(self):
        manager = self.make_manager(MANUAL_YAML)
        manager.get("tb").prepare()
        self.assertEqual(manager.probes, {})

    def test_auto_reset_does_not_touch_the_probe(self):
        manager = self.make_manager(AUTO_YAML)
        self.assertEqual(manager.get("tb").reset(), "")
        self.assertEqual(manager.probes, {})

    def test_auto_reset_survives_the_prepare_preamble(self):
        # The regression guard in the other direction: `prepare` must not start
        # resetting a bench just because the mode it does not drive changed.
        manager = self.make_manager(AUTO_YAML)
        manager.get("tb").prepare()
        self.assertEqual(manager.probes, {})

    def test_the_default_is_still_the_probe(self):
        # The regression guard: adding a mode must not make resetting opt-in.
        manager = self.make_manager()
        manager.get("tb_01").reset()
        self.assertEqual(len(manager.probes["tb_01"].resets), 1)

    def test_an_unknown_reset_method_is_refused(self):
        manager = self.make_manager(
            f"""
            testbed:
              - id: tb
                platform: b
                console: {{port: {serial_port_for_test(1)}}}
                reset: {{method: telepathy}}
            """
        )
        with self.assertRaises(TestbedError) as caught:
            manager.get("tb").reset()
        self.assertIn("telepathy", str(caught.exception))
        self.assertIn("tb", str(caught.exception))

    def test_a_non_mapping_reset_block_is_refused(self):
        manager = self.make_manager(
            f"""
            testbed:
              - id: tb
                platform: b
                console: {{port: {serial_port_for_test(1)}}}
                reset: manual
            """
        )
        with self.assertRaises(TestbedError) as caught:
            manager.get("tb").reset()
        self.assertIn("must be a mapping", str(caught.exception))

    def test_describe_reports_the_mode(self):
        manager = self.make_manager(MANUAL_YAML)
        self.assertEqual(manager.get("tb").describe()["reset"], "manual")

    def test_describe_reports_auto_too(self):
        # It has to reach the caller: `auto` and `manual` are the same no-op on
        # this side and opposite behaviour on the other.
        manager = self.make_manager(AUTO_YAML)
        self.assertEqual(manager.get("tb").describe()["reset"], "auto")

    def test_describe_reports_a_typo_instead_of_failing(self):
        # describe() feeds GET /testbeds and the allocation. A typo must not
        # take those down -- the SDK side would report an unreachable agent,
        # which points nowhere near the actual mistake.
        manager = self.make_manager(
            f"""
            testbed:
              - id: tb
                platform: b
                console: {{port: {serial_port_for_test(1)}}}
                reset: {{method: telepathy}}
            """
        )
        self.assertEqual(manager.get("tb").describe()["reset"], "telepathy")
        with self.assertRaises(TestbedError):
            manager.get("tb").reset_mode()

    def test_describe_survives_a_non_mapping_reset_block(self):
        manager = self.make_manager(
            f"""
            testbed:
              - id: tb
                platform: b
                console: {{port: {serial_port_for_test(1)}}}
                reset: manual
            """
        )
        self.assertEqual(manager.get("tb").describe()["reset"], "jlink")


class TestNeedsJlink(LabTestCase):
    """Whether the probe is needed at all, decided from both halves.

    Flashing and resetting are configured independently, so the predicate has
    to look at both -- a manual reset must not hide a board that still needs
    the probe to flash.
    """

    def test_a_manual_reset_over_uart_needs_no_probe(self):
        manager = self.make_manager(
            f"""
            testbed:
              - id: tb
                platform: b
                console: {{port: {serial_port_for_test(1)}}}
                reset: {{method: manual}}
                flash: {{method: sftool}}
            """
        )
        self.assertFalse(manager.get("tb").needs_jlink())

    def test_an_auto_reset_over_uart_needs_no_probe(self):
        manager = self.make_manager(
            f"""
            testbed:
              - id: tb
                platform: b
                console: {{port: {serial_port_for_test(1)}}}
                reset: {{method: auto}}
                flash: {{method: sftool}}
            """
        )
        self.assertFalse(manager.get("tb").needs_jlink())

    def test_a_manual_reset_still_needs_the_probe_to_flash(self):
        manager = self.make_manager(MANUAL_YAML)
        self.assertTrue(manager.get("tb").needs_jlink())

    def test_a_probe_reset_over_uart_still_needs_the_probe(self):
        manager = self.make_manager(
            f"""
            testbed:
              - id: tb
                platform: b
                console: {{port: {serial_port_for_test(1)}}}
                flash: {{method: sftool}}
            """
        )
        self.assertTrue(manager.get("tb").needs_jlink())


class TestConsoleAccess(LabTestCase):
    def test_reading_before_opening_is_refused(self):
        manager = self.make_manager()
        with self.assertRaises(TestbedError) as caught:
            manager.get("tb_01").console_read(0, 0.0)
        self.assertIn("not open", str(caught.exception))

    def test_a_testbed_without_a_console_port_cannot_open_one(self):
        manager = self.make_manager(
            """
            testbed:
              - id: tb
                platform: b
            """
        )
        with self.assertRaises(TestbedError) as caught:
            manager.get("tb").console_open()
        self.assertIn("no console port", str(caught.exception))

    def test_open_is_idempotent(self):
        manager = self.make_manager()
        runtime = manager.get("tb_01")
        runtime.console_open()
        runtime.console_open()
        self.assertEqual(manager.transports["tb_01"].opened, 1)

    def test_console_write_reaches_the_port(self):
        manager = self.make_manager()
        runtime = manager.get("tb_01")
        runtime.console_open()
        runtime.console_send_line("unity_run lz4")
        self.assertEqual(manager.transports["tb_01"].sent, "unity_run lz4\r\n")


class TestDescribe(LabTestCase):
    def test_describe_reports_what_a_control_plane_needs(self):
        manager = self.make_manager()
        described = {item["id"]: item for item in manager.list()}

        first = described["tb_01"]
        self.assertEqual(first["platform"], "sf32lb52-lcd_n16r8")
        self.assertEqual(
            first["console"], {"port": serial_port_for_test(13), "baud": 1000000}
        )
        self.assertEqual(first["fixtures"], ["spi_nor_flash:spi1", "i2c_sensor"])
        self.assertFalse(first["busy"])
        self.assertIsNone(first["holder"])
        # A control plane must be able to tell a lab that can power-cycle a
        # wedged board from one that cannot.
        self.assertFalse(first["relay_available"])

    def test_describe_reflects_allocation(self):
        manager = self.make_manager()
        allocate_one(manager, {"testbed_id": "tb_01", "holder": "j1"})
        described = {item["id"]: item for item in manager.list()}
        self.assertTrue(described["tb_01"]["busy"])
        self.assertEqual(described["tb_01"]["holder"], "j1")
        self.assertFalse(described["tb_02"]["busy"])

    def test_shutdown_releases_everything(self):
        manager = self.make_manager()
        allocate_one(manager, {"testbed_id": "tb_01"})
        allocate_one(manager, {"testbed_id": "tb_02"})
        manager.shutdown()
        self.assertFalse(any(item["busy"] for item in manager.list()))


class TestInstrumentConsoles(LabTestCase):
    """A fixture with a console is an instrument the test may drive.

    It is not a testbed: nothing is built or flashed for it, and it is opened
    only when the allocation asked for that fixture -- the alternative is a test
    quietly driving hardware it never declared.
    """

    PEER_CONFIG = f"""
    runner:
      name: test-runner
      host: 127.0.0.1
      port: 0
      console_poll: 0.01

    testbed:
      - id: tb_peer
        platform: sf32lb52-lcd_n16r8
        console:
          port: {serial_port_for_test(13)}
        connections:
          - fixture: ble_peer
            console:
              port: {serial_port_for_test(99)}
              baud: 1000000

      - id: tb_peer_no_console
        platform: sf32lb52-lcd_n16r8
        console:
          port: {serial_port_for_test(14)}
        connections:
          - fixture: ble_peer
    """

    PINNED_CONFIG = f"""
    runner:
      name: test-runner
      host: 127.0.0.1
      port: 0
      console_poll: 0.01

    testbed:
      - id: tb_peer
        platform: sf32lb52-lcd_n16r8
        console:
          port: {serial_port_for_test(13)}
        connections:
          - fixture: ble_peer@peer1
            console:
              port: {serial_port_for_test(99)}
              baud: 1000000
    """

    def test_two_spellings_of_one_instrument_share_one_stream(self):
        # The bare name and the pinned instance are the same physical port.
        # Opening both would put two pump threads on one serial port, splitting
        # or dropping bytes between them.
        manager = self.make_manager(self.PINNED_CONFIG)
        runtime = allocate_one(
            manager, {"testbed_id": "tb_peer", "fixtures": ["ble_peer"]}
        )
        runtime.fixture_console_open("ble_peer")
        runtime.fixture_console_open("ble_peer@peer1")

        self.assertEqual(runtime.describe()["fixture_consoles"], ["ble_peer@peer1"])
        self.assertEqual(len(manager.fixture_transports), 1)

        # And closing by either spelling closes that one stream.
        runtime.fixture_console_close("ble_peer")
        self.assertEqual(manager.fixture_transports["ble_peer@peer1"].closed, 1)

    def test_a_pinned_instance_that_does_not_exist_is_not_substituted(self):
        # `ble_peer@peer2` must not reach peer1 because they share a name: a
        # pinned spec is a claim about which instance, and silently choosing
        # another would drive the wrong instrument.
        manager = self.make_manager(self.PINNED_CONFIG)
        runtime = allocate_one(
            manager, {"testbed_id": "tb_peer", "fixtures": ["ble_peer"]}
        )
        with self.assertRaises(TestbedError) as caught:
            runtime.fixture_console_open("ble_peer@peer2")
        message = str(caught.exception)
        self.assertIn("ble_peer@peer2", message)
        self.assertIn("ble_peer@peer1", message)  # says what does exist

    SUBSET_CONFIG = f"""
    runner:
      name: test-runner
      host: 127.0.0.1
      port: 0
      console_poll: 0.01

    testbed:
      - id: tb_peer
        platform: sf32lb52-lcd_n16r8
        console:
          port: {serial_port_for_test(13)}
        connections:
          - fixture: ble_peer:ble
            console:
              port: {serial_port_for_test(99)}
          - fixture: ble_peer:ble,classic
            console:
              port: {serial_port_for_test(98)}
    """

    def test_a_case_asking_for_less_uses_the_exact_wiring(self):
        # Both connections satisfy `ble_peer:ble`, so the exact one is chosen:
        # a lab that wires a dual-mode peer next to a BLE-only one must not have
        # its BLE-only case silently routed to the other port.
        manager = self.make_manager(self.SUBSET_CONFIG)
        runtime = allocate_one(
            manager, {"testbed_id": "tb_peer", "fixtures": ["ble_peer:ble"]}
        )

        runtime.fixture_console_open("ble_peer:ble")

        self.assertEqual(runtime.describe()["fixture_consoles"], ["ble_peer:ble"])

    def test_a_case_asking_for_more_gets_the_richer_peer(self):
        manager = self.make_manager(self.SUBSET_CONFIG)
        runtime = allocate_one(
            manager, {"testbed_id": "tb_peer", "fixtures": ["ble_peer:ble,classic"]}
        )

        runtime.fixture_console_open("ble_peer:ble,classic")

        self.assertEqual(
            runtime.describe()["fixture_consoles"], ["ble_peer:ble,classic"]
        )

    def test_an_instrument_cannot_be_opened_after_the_testbed_was_released(self):
        # The HTTP server answers on a thread per request, so an open can
        # arrive after the release it raced with; it must be refused rather
        # than leave a port open on a testbed nobody owns.
        manager = self.make_manager(self.PINNED_CONFIG)
        runtime = allocate_one(
            manager, {"testbed_id": "tb_peer", "fixtures": ["ble_peer"]}
        )
        manager.release("tb_peer")

        with self.assertRaises(TestbedError) as caught:
            runtime.fixture_console_open("ble_peer")
        self.assertIn("not allocated", str(caught.exception))

    def test_a_new_claim_waits_for_the_previous_release_to_finish(self):
        # The holder is cleared before teardown, so a claim that arrives during
        # teardown would have its own requested-fixtures/firmware wiped by the
        # old one's cleanup. Allocation is refused until the release settles.
        manager = self.make_manager(self.PINNED_CONFIG)
        runtime = allocate_one(manager, {"testbed_id": "tb_peer"})
        entered = threading.Event()
        finish = threading.Event()
        original = runtime._teardown

        def slow_teardown():
            entered.set()
            finish.wait(5)
            original()

        runtime._teardown = slow_teardown  # type: ignore[method-assign]
        release = threading.Thread(target=manager.release, args=("tb_peer",))
        release.start()
        try:
            self.assertTrue(entered.wait(2), "release never reached teardown")
            with self.assertRaises(AllocationError) as caught:
                allocate_one(manager, {"testbed_id": "tb_peer"})
            self.assertIn("still being released", str(caught.exception))
        finally:
            finish.set()
            release.join(5)

        claimed = allocate_one(manager, {"testbed_id": "tb_peer"})
        self.assertTrue(claimed.busy)

    def test_a_malformed_instrument_name_is_the_callers_error(self):
        # `parse_fixture_ref(":peer1")` raises BindingError, which the server
        # does not map: it would surface as a 500 and a server stack trace.
        manager = self.make_manager(self.PEER_CONFIG)
        runtime = allocate_one(
            manager, {"testbed_id": "tb_peer", "fixtures": ["ble_peer"]}
        )
        with self.assertRaises(LabAgentError) as caught:
            runtime.fixture_console_open(":peer1")
        self.assertIn("not a fixture name", str(caught.exception))

    def test_reopening_waits_until_the_old_port_is_closed(self):
        # ConsoleStream.stop() closes the port last; a reopen that slipped in
        # after the map entry was removed would find the port still busy.
        transports = []
        created = threading.Event()

        def factory(testbed, connection):
            transport = _SlowCloseTransport()
            transports.append(transport)
            created.set()
            return transport

        manager = LabManager(
            self.make_config(self.PINNED_CONFIG),
            sdk_root=self.root,
            console_factory=lambda tb: FakeSerialTransport(),
            jlink_factory=lambda tb, settings: FakeJLink(),
            fixture_console_factory=factory,
        )
        runtime = allocate_one(
            manager, {"testbed_id": "tb_peer", "fixtures": ["ble_peer"]}
        )
        runtime.fixture_console_open("ble_peer")
        created.clear()

        closing = threading.Thread(
            target=runtime.fixture_console_close, args=("ble_peer",)
        )
        opening = threading.Thread(
            target=runtime.fixture_console_open, args=("ble_peer",)
        )
        closing.start()
        try:
            self.assertTrue(transports[0].closing.wait(2), "close never started")
            opening.start()
            opening.join(0.2)
            self.assertTrue(
                opening.is_alive(),
                "a reopen must wait until the old stream has released the port",
            )
            self.assertFalse(
                created.is_set(),
                "the reopen built a transport while the old port was still closing",
            )
        finally:
            transports[0].allow_close.set()
            closing.join(5)
            if opening.ident is not None:
                opening.join(5)

        self.assertFalse(opening.is_alive())
        self.assertTrue(created.is_set())
        self.assertEqual(len(transports), 2)

    def test_the_stream_is_refused_until_the_allocation_declares_it(self):
        manager = self.make_manager(self.PEER_CONFIG)
        runtime = allocate_one(manager, {"testbed_id": "tb_peer"})
        with self.assertRaises(TestbedError) as caught:
            runtime.fixture_console_open("ble_peer")
        message = str(caught.exception)
        self.assertIn("not requested", message)
        self.assertIn("ble_peer", message)

    def test_an_instrument_console_round_trips_text(self):
        manager = self.make_manager(
            self.PEER_CONFIG, fixture_script="SIFLI_APP-aa-bb\r\n"
        )
        runtime = allocate_one(
            manager, {"testbed_id": "tb_peer", "fixtures": ["ble_peer"]}
        )
        runtime.fixture_console_open("ble_peer")

        data, _cursor = runtime.fixture_console_read("ble_peer", 0, 1.0)
        self.assertIn("SIFLI_APP-aa-bb", data)

        runtime.fixture_console_write("ble_peer", "diss help\r\n")
        self.assertIn("diss help", manager.fixture_transports["ble_peer"].sent)
        self.assertEqual(runtime.describe()["fixture_consoles"], ["ble_peer"])

    def test_reading_an_unopened_instrument_stream_is_reported(self):
        manager = self.make_manager(self.PEER_CONFIG)
        runtime = allocate_one(
            manager, {"testbed_id": "tb_peer", "fixtures": ["ble_peer"]}
        )
        with self.assertRaises(TestbedError) as caught:
            runtime.fixture_console_read("ble_peer", 0, 0.1)
        self.assertIn("not open", str(caught.exception))

    def test_release_closes_the_instrument_console(self):
        manager = self.make_manager(self.PEER_CONFIG)
        runtime = allocate_one(
            manager, {"testbed_id": "tb_peer", "fixtures": ["ble_peer"]}
        )
        runtime.fixture_console_open("ble_peer")
        manager.release("tb_peer")

        self.assertEqual(runtime.describe()["fixture_consoles"], [])
        self.assertEqual(manager.fixture_transports["ble_peer"].closed, 1)

    def test_a_fixture_without_a_console_says_so(self):
        manager = self.make_manager(self.PEER_CONFIG)
        runtime = allocate_one(
            manager, {"testbed_id": "tb_peer_no_console", "fixtures": ["ble_peer"]}
        )
        with self.assertRaises(TestbedError) as caught:
            runtime.fixture_console_open("ble_peer")
        self.assertIn("no console configured", str(caught.exception))

    def test_an_unknown_fixture_lists_what_the_testbed_offers(self):
        manager = self.make_manager(self.PEER_CONFIG)
        runtime = allocate_one(
            manager, {"testbed_id": "tb_peer", "fixtures": ["ble_peer"]}
        )
        with self.assertRaises(TestbedError) as caught:
            runtime.fixture_console_open("no_such_instrument")
        self.assertIn("ble_peer", str(caught.exception))


class TestDefaultConsoleFactories(LabTestCase):
    def test_read_timeout_matches_console_poll(self):
        for setting in ("", "console_poll: 0.01"):
            config = self.make_config(f"""
                runner:
                  name: test-runner
                  {setting}
                testbed:
                  - id: tb
                    platform: board_a
                    console: {{port: loop://dut}}
                    consoles: [{{name: lcpu, port: loop://lcpu}}]
                    connections:
                      - fixture: ble_peer
                        console: {{port: loop://peer}}
            """)
            runtime = LabManager(config, sdk_root=self.root).get("tb")
            tb = runtime.testbed
            for name, transport in (
                ("dut", runtime._console_factory(tb)),
                ("named", runtime._named_console_factory(tb, "lcpu")),
                ("fixture", runtime._fixture_console_factory(tb, tb.connections[0])),
            ):
                with self.subTest(console=name, poll=runtime.settings.console_poll):
                    self.assertEqual(transport.read_timeout, runtime.settings.console_poll)


class TestNamedDutConsoles(LabTestCase):
    """``consoles:`` are the board's own extra consoles, not instruments.

    They belong to the DUT, so no allocation has to declare them; the binding is
    the gate. Each gets its own stream, cursor and log, addressed as
    ``dut:<name>``.
    """

    NAMED_CONFIG = f"""
    runner:
      name: test-runner
      host: 127.0.0.1
      port: 0
      console_poll: 0.01

    testbed:
      - id: tb58
        platform: board_a
        console:
          port: {serial_port_for_test(6)}
        consoles:
          - {{name: lcpu, port: {serial_port_for_test(7)}}}
          - {{name: acpu, port: {serial_port_for_test(8)}, baud: 921600}}
        connections:
          - fixture: spi_nor_flash:spi1
    """

    def runtime(self, **kwargs):
        manager = self.make_manager(self.NAMED_CONFIG, **kwargs)
        return manager, manager.get("tb58")

    def test_a_named_console_round_trips_independently_of_the_main_one(self):
        manager, runtime = self.runtime(named_script="rx: hello\r\n")
        runtime.console_open("dut")
        runtime.console_open("dut:lcpu")

        data, cursor = runtime.console_read(0, 2.0, "dut:lcpu")
        self.assertIn("rx: hello", data)
        self.assertGreater(cursor, 0)

        # The main console has its own (empty) stream: the named one does not
        # leak into it.
        self.assertEqual(runtime.console_read(0, 0.0, "dut")[0], "")

        runtime.console_send_line("trigger", "dut:lcpu")
        self.assertEqual(
            manager.named_transports[("tb58", "lcpu")].sent, "trigger\r\n"
        )
        self.assertEqual(manager.transports["tb58"].sent, "")

        runtime.console_close("dut:lcpu")
        self.assertEqual(manager.named_transports[("tb58", "lcpu")].closed, 1)
        # Closing the named console leaves the main one open.
        self.assertTrue(runtime.describe()["console_open"])

    def test_opening_is_idempotent_per_name(self):
        manager, runtime = self.runtime()
        runtime.console_open("dut:lcpu")
        runtime.console_open("dut:lcpu")
        self.assertEqual(manager.named_transports[("tb58", "lcpu")].opened, 1)
        self.assertEqual(len(manager.named_transports), 1)

    def test_a_named_console_needs_no_allocation(self):
        # It is part of the DUT, not an instrument: the allocation gate that
        # protects a fixture console does not apply.
        manager, runtime = self.runtime()
        self.assertIsNone(runtime.holder)
        runtime.console_open("dut:lcpu")
        self.assertEqual(manager.named_transports[("tb58", "lcpu")].opened, 1)
        self.assertFalse(runtime.describe()["console_open"])  # main untouched

    def test_an_undeclared_name_is_refused_with_the_known_ones(self):
        _, runtime = self.runtime()
        with self.assertRaises(TestbedError) as caught:
            runtime.console_open("dut:gpu")
        message = str(caught.exception)
        self.assertIn("gpu", message)
        self.assertIn("lcpu", message)
        self.assertIn("acpu", message)

    def test_an_empty_name_is_refused(self):
        _, runtime = self.runtime()
        with self.assertRaises(TestbedError) as caught:
            runtime.console_open("dut:")
        self.assertIn("needs a name", str(caught.exception))

    def test_reading_an_unopened_named_console_is_reported(self):
        _, runtime = self.runtime()
        with self.assertRaises(TestbedError) as caught:
            runtime.console_read(0, 0.0, "dut:lcpu")
        self.assertIn("not open", str(caught.exception))

    def test_describe_lists_the_declared_consoles(self):
        _, runtime = self.runtime()
        consoles = runtime.describe()["consoles"]
        self.assertEqual(
            consoles,
            [
                {"name": "acpu", "port": serial_port_for_test(8), "baud": 921600},
                {"name": "lcpu", "port": serial_port_for_test(7), "baud": 1000000},
            ],
        )

    def test_release_closes_the_named_consoles(self):
        manager, runtime = self.runtime()
        allocate_one(manager, {"testbed_id": "tb58"})
        runtime.console_open("dut:lcpu")
        runtime.console_open("dut:acpu")
        manager.release_group("tb58")
        self.assertEqual(manager.named_transports[("tb58", "lcpu")].closed, 1)
        self.assertEqual(manager.named_transports[("tb58", "acpu")].closed, 1)

    def test_a_fixture_stream_still_routes_to_the_instrument_path(self):
        manager = self.make_manager(
            f"""
            runner:
              name: test-runner
              port: 0
              console_poll: 0.01
            testbed:
              - id: tb
                platform: board_a
                console: {{port: {serial_port_for_test(6)}}}
                consoles:
                  - {{name: lcpu, port: {serial_port_for_test(7)}}}
                connections:
                  - fixture: ble_peer
                    console: {{port: {serial_port_for_test(99)}}}
            """,
            fixture_script="msh />\r\n",
        )
        runtime = allocate_one(manager, {"testbed_id": "tb", "fixtures": ["ble_peer"]})
        # The fixture path through the generic console verbs behaves exactly as
        # fixture_console_* did: the allocation gate still applies.
        runtime.console_open("ble_peer")
        data, _ = runtime.console_read(0, 2.0, "ble_peer")
        self.assertIn("msh", data)
        runtime.console_write("diss help\r\n", "ble_peer")
        self.assertIn("diss help", manager.fixture_transports["ble_peer"].sent)

    @mock.patch.object(testbed_module, "SftoolTransport")
    def test_sftool_refuses_a_flash_port_held_by_a_named_console(
        self, sftool_transport
    ):
        manager = self.make_manager(
            f"""
            testbed:
              - id: tb
                platform: board_a
                console: {{port: {serial_port_for_test(6)}}}
                consoles:
                  - {{name: lcpu, port: {serial_port_for_test(7)}}}
                flash: {{method: sftool, port: {serial_port_for_test(7)}}}
            """
        )
        runtime = manager.get("tb")
        runtime.console_open("dut:lcpu")
        with self.assertRaises(TestbedError) as caught:
            runtime.flash("/tmp/build")
        message = str(caught.exception)
        self.assertIn("lcpu", message)
        self.assertIn("download port", message)
        sftool_transport.assert_not_called()

    @mock.patch.object(testbed_module, "SftoolTransport")
    def test_sftool_can_use_another_port_while_a_named_console_is_open(
        self, sftool_transport
    ):
        manager = self.make_manager(
            f"""
            testbed:
              - id: tb
                platform: board_a
                console: {{port: {serial_port_for_test(6)}}}
                consoles:
                  - {{name: lcpu, port: {serial_port_for_test(7)}}}
                flash: {{method: sftool, port: {serial_port_for_test(9)}}}
            """
        )
        runtime = manager.get("tb")
        runtime.console_open("dut:lcpu")
        runtime.flash("/tmp/build")
        sftool_transport.assert_called_once_with(
            port=serial_port_for_test(9), sftool=None
        )
        sftool_transport.return_value.flash.assert_called_once_with("/tmp/build")


class TestRelay(LabTestCase):
    def test_relay_control_fails_loudly_rather_than_silently_doing_nothing(self):
        # A silent no-op would let a test "pass" without the power cycle it
        # asked for, which is worse than failing.
        from lab.agent.transport.relay import RelayTransport

        relay = RelayTransport("mux_01", channels=4)
        self.assertFalse(relay.available)
        for call in (relay.power_on, relay.power_off, relay.power_cycle, relay.mux_release):
            with self.assertRaises(RelayNotAvailable):
                call()
        with self.assertRaises(RelayNotAvailable):
            relay.mux_select(1)


class TestProbeMemory(LabTestCase):
    """Memory reads through the testbed's probe.

    Three properties the transport cannot enforce on its own: an empty
    ``jlink: {}`` is a declaration, a testbed with no probe is refused, and one
    testbed never drives two J-Link processes at once.
    """

    EMPTY_JLINK_CONFIG = f"""
runner:
  name: test-runner
  host: 127.0.0.1
  port: 0
  console_poll: 0.01

testbed:
  - id: tb_probe
    platform: sf32lb52-lcd_n16r8
    console:
      port: {serial_port_for_test(13)}
    jlink: {{}}
    flash:
      method: sftool
    reset:
      method: auto
"""

    def test_an_empty_jlink_block_declares_a_probe(self):
        # `jlink: {}` means "the probe is here, defaults apply". Testing the
        # options for truthiness would refuse a declaration the README says is
        # enough.
        manager = self.make_manager(self.EMPTY_JLINK_CONFIG)
        runtime = manager.get("tb_probe")
        data = runtime.read_memory(0x20000000, 4)
        self.assertEqual(data, bytes((0x20000000 + i) & 0xFF for i in range(4)))
        self.assertEqual(manager.probes["tb_probe"].memory_reads, [(0x20000000, 4)])

    def test_without_a_declared_probe_the_read_is_refused(self):
        yaml_text = self.EMPTY_JLINK_CONFIG.replace("    jlink: {}\n", "")
        manager = self.make_manager(yaml_text)
        with self.assertRaises(TestbedError) as caught:
            manager.get("tb_probe").read_memory(0x20000000, 4)
        self.assertIn("jlink", str(caught.exception))

    def test_reads_on_one_testbed_are_serialized(self):
        probe = _ConcurrencyProbe()
        manager = LabManager(
            self.make_config(),
            sdk_root=self.root,
            console_factory=lambda testbed: FakeSerialTransport(),
            jlink_factory=lambda testbed, settings: probe,
        )
        runtime = manager.get("tb_01")
        threads = [
            threading.Thread(target=runtime.read_memory, args=(0x20000000, 4))
            for _ in range(4)
        ]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join(timeout=5)
        self.assertEqual(probe.max_active, 1)


PAIR_CONFIG = f"""
runner:
  name: test-runner
  host: 127.0.0.1
  port: 0
  console_poll: 0.01

testbed:
  - id: tb_52d_a
    platform: sf32lb52-lcd_52d
    console:
      port: {serial_port_for_test(13)}
  - id: tb_a128_b
    platform: sf32lb52-lcd_a128r16
    console:
      port: {serial_port_for_test(14)}

pairs:
  - id: i2c_pair_01
    members: [tb_52d_a, tb_a128_b]
    link: {{bus: i2c}}
"""


class TestGroupAllocation(LabTestCase):
    """A pair is allocated whole or not at all, and matched without an order."""

    def make_pair_manager(self, yaml_text: str = PAIR_CONFIG):
        return self.make_manager(yaml_text)

    @staticmethod
    def request(*roles, pair=None, holder=None):
        body = {"roles": [dict({"role": name}, **fields) for name, fields in roles]}
        if pair is not None:
            body["pair"] = pair
        if holder is not None:
            body["holder"] = holder
        return allocate_request_from_mapping(body)

    def test_the_roles_are_matched_onto_the_members_by_platform(self):
        allocation = self.make_pair_manager().allocate(
            self.request(
                ("master", {"platform": "sf32lb52-lcd_52d"}),
                ("slave", {"platform": "sf32lb52-lcd_a128r16"}),
            )
        )

        self.assertEqual(allocation.group, "i2c_pair_01")
        self.assertEqual(allocation.pair, "i2c_pair_01")
        self.assertEqual(allocation.duts["master"].testbed.id, "tb_52d_a")
        self.assertEqual(allocation.duts["slave"].testbed.id, "tb_a128_b")

    def test_the_member_order_in_the_binding_does_not_matter(self):
        # The binding says these boards are wired, not which one is the master.
        reversed_config = PAIR_CONFIG.replace(
            "members: [tb_52d_a, tb_a128_b]", "members: [tb_a128_b, tb_52d_a]"
        )
        allocation = self.make_pair_manager(reversed_config).allocate(
            self.request(
                ("master", {"platform": "sf32lb52-lcd_52d"}),
                ("slave", {"platform": "sf32lb52-lcd_a128r16"}),
            )
        )

        self.assertEqual(allocation.duts["master"].testbed.id, "tb_52d_a")
        self.assertEqual(allocation.duts["slave"].testbed.id, "tb_a128_b")

    def test_a_pair_can_be_requested_by_name(self):
        allocation = self.make_pair_manager().allocate(
            self.request(
                ("master", {"platform": "sf32lb52-lcd_52d"}),
                ("slave", {"platform": "sf32lb52-lcd_a128r16"}),
                pair="i2c_pair_01",
            )
        )
        self.assertEqual(allocation.pair, "i2c_pair_01")

    def test_one_busy_member_fails_the_whole_group_and_names_the_role(self):
        manager = self.make_pair_manager()
        allocate_one(manager, {"testbed_id": "tb_a128_b", "holder": "other"})

        with self.assertRaises(AllocationError) as caught:
            manager.allocate(
                self.request(
                    ("master", {"platform": "sf32lb52-lcd_52d"}),
                    ("slave", {"platform": "sf32lb52-lcd_a128r16"}),
                )
            )

        message = str(caught.exception)
        self.assertIn('role "slave"', message)
        self.assertIn("tb_a128_b", message)
        self.assertIn("other", message)
        # All or nothing: the free member was not claimed before the refusal.
        self.assertFalse(manager.get("tb_52d_a").busy)

    def test_a_group_that_cannot_match_names_each_role(self):
        manager = self.make_pair_manager()

        with self.assertRaises(AllocationError) as caught:
            manager.allocate(
                self.request(
                    ("master", {"platform": "board_x"}),
                    ("slave", {"platform": "board_y"}),
                )
            )

        message = str(caught.exception)
        self.assertIn('role "master"', message)
        self.assertIn('role "slave"', message)
        self.assertIn("board_x", message)

    def test_a_lab_without_pairs_says_so(self):
        manager = self.make_manager()
        with self.assertRaises(AllocationError) as caught:
            manager.allocate(
                self.request(
                    ("master", {"fixtures": []}),
                    ("slave", {"fixtures": []}),
                )
            )
        self.assertIn("pairs", str(caught.exception))

    def test_naming_an_unknown_pair_lists_the_known_ones(self):
        manager = self.make_pair_manager()
        with self.assertRaises(AllocationError) as caught:
            manager.allocate(
                self.request(
                    ("master", {}),
                    ("slave", {}),
                    pair="nope",
                )
            )
        message = str(caught.exception)
        self.assertIn("nope", message)
        self.assertIn("i2c_pair_01", message)

    def test_a_whole_group_is_released_by_its_name(self):
        manager = self.make_pair_manager()
        manager.allocate(
            self.request(
                ("master", {"platform": "sf32lb52-lcd_52d"}),
                ("slave", {"platform": "sf32lb52-lcd_a128r16"}),
                holder="job-1",
            )
        )

        released = manager.release_group("i2c_pair_01", "job-1")

        self.assertEqual(sorted(released), ["tb_52d_a", "tb_a128_b"])
        self.assertFalse(manager.get("tb_52d_a").busy)
        self.assertFalse(manager.get("tb_a128_b").busy)
        # And the group can be allocated again.
        allocation = manager.allocate(
            self.request(
                ("master", {"platform": "sf32lb52-lcd_52d"}),
                ("slave", {"platform": "sf32lb52-lcd_a128r16"}),
                holder="job-2",
            )
        )
        self.assertEqual(allocation.group, "i2c_pair_01")

    def test_release_by_a_different_holder_is_refused(self):
        manager = self.make_pair_manager()
        manager.allocate(
            self.request(
                ("master", {"platform": "sf32lb52-lcd_52d"}),
                ("slave", {"platform": "sf32lb52-lcd_a128r16"}),
                holder="job-1",
            )
        )
        with self.assertRaises(AllocationError):
            manager.release_group("i2c_pair_01", "job-2")
        self.assertTrue(manager.get("tb_52d_a").busy)
        self.assertTrue(manager.get("tb_a128_b").busy)

    def test_releasing_a_free_group_is_a_no_op(self):
        manager = self.make_pair_manager()
        self.assertEqual(manager.release_group("i2c_pair_01"), [])

    def test_releasing_an_unknown_group_lists_what_exists(self):
        manager = self.make_pair_manager()
        with self.assertRaises(TestbedError) as caught:
            manager.release_group("no_such_group")
        message = str(caught.exception)
        self.assertIn("tb_52d_a", message)
        self.assertIn("i2c_pair_01", message)

    def test_releasing_a_member_releases_the_whole_group(self):
        # Releasing half a pair would leave the other board held with no name
        # left to free it, so a member's name frees its allocation.
        manager = self.make_pair_manager()
        manager.allocate(
            self.request(
                ("master", {"platform": "sf32lb52-lcd_52d"}),
                ("slave", {"platform": "sf32lb52-lcd_a128r16"}),
                holder="job-1",
            )
        )

        manager.release("tb_52d_a", "job-1")

        self.assertFalse(manager.get("tb_52d_a").busy)
        self.assertFalse(manager.get("tb_a128_b").busy)
        # And the pair can be handed out again under its own name.
        allocation = manager.allocate(
            self.request(
                ("master", {"platform": "sf32lb52-lcd_52d"}),
                ("slave", {"platform": "sf32lb52-lcd_a128r16"}),
                holder="job-2",
            )
        )
        self.assertEqual(allocation.group, "i2c_pair_01")

    def test_releasing_a_member_by_the_group_route_frees_the_peer(self):
        manager = self.make_pair_manager()
        manager.allocate(
            self.request(
                ("master", {"platform": "sf32lb52-lcd_52d"}),
                ("slave", {"platform": "sf32lb52-lcd_a128r16"}),
                holder="job-1",
            )
        )

        released = manager.release_group("tb_a128_b", "job-1")

        self.assertEqual(sorted(released), ["tb_52d_a", "tb_a128_b"])
        self.assertFalse(manager.get("tb_52d_a").busy)
        self.assertFalse(manager.get("tb_a128_b").busy)

    def test_a_failed_claim_record_gives_the_board_back(self):
        # A name collision is the one way recording can fail, and it happens
        # after the runtime is claimed: a board nobody can name would stay
        # occupied until the agent shuts down.
        manager = self.make_manager()
        with mock.patch.object(
            manager, "_record", side_effect=AllocationError("name taken")
        ):
            with self.assertRaises(AllocationError):
                allocate_one(manager, {"testbed_id": "tb_01", "holder": "job-1"})
        self.assertFalse(manager.get("tb_01").busy)

    def test_a_failed_group_record_gives_both_boards_back(self):
        manager = self.make_pair_manager()
        with mock.patch.object(
            manager, "_record", side_effect=AllocationError("name taken")
        ):
            with self.assertRaises(AllocationError):
                manager.allocate(
                    self.request(
                        ("master", {"platform": "sf32lb52-lcd_52d"}),
                        ("slave", {"platform": "sf32lb52-lcd_a128r16"}),
                    )
                )
        self.assertFalse(manager.get("tb_52d_a").busy)
        self.assertFalse(manager.get("tb_a128_b").busy)

    def test_releasing_a_free_testbed_is_a_no_op(self):
        # A board nobody holds has nothing to tear down. The runtime must not be
        # touched at all: the claim is looked up and its absence decided while
        # the manager lock is held, so an allocation that took the board in the
        # meantime cannot be released by this call.
        manager = self.make_pair_manager()

        with mock.patch.object(manager.get("tb_52d_a"), "release") as release:
            self.assertEqual(manager.release_group("tb_52d_a"), [])
        release.assert_not_called()

        allocation = manager.allocate(
            self.request(("dut", {"platform": "sf32lb52-lcd_52d"}), holder="job-1")
        )
        self.assertEqual(allocation.group, "tb_52d_a")

    def test_a_failed_teardown_keeps_the_board_unavailable(self):
        manager = self.make_pair_manager()
        runtime = manager.allocate(
            self.request(("dut", {"platform": "sf32lb52-lcd_52d"}), holder="job-1")
        ).duts["dut"]

        def failing_teardown():
            raise RuntimeError("serial port would not close")

        runtime._teardown = failing_teardown
        with self.assertRaises(TestbedError) as caught:
            manager.release("tb_52d_a", "job-1")
        self.assertIn("serial port would not close", str(caught.exception))

        # Half-torn-down hardware must not be handed to the next run.
        self.assertTrue(runtime.busy)
        with self.assertRaises(AllocationError) as caught:
            manager.allocate(
                self.request(("dut", {"testbed_id": "tb_52d_a"}), holder="job-2")
            )
        self.assertIn("still being released", str(caught.exception))

    def test_a_group_release_reports_a_member_that_failed_to_clean_up(self):
        manager = self.make_pair_manager()
        allocation = manager.allocate(
            self.request(
                ("master", {"platform": "sf32lb52-lcd_52d"}),
                ("slave", {"platform": "sf32lb52-lcd_a128r16"}),
                holder="job-1",
            )
        )

        def failing_teardown():
            raise RuntimeError("console close failed")

        manager.get("tb_52d_a")._teardown = failing_teardown

        with self.assertRaises(TestbedError) as caught:
            manager.release_group("i2c_pair_01", "job-1")

        message = str(caught.exception)
        self.assertIn("tb_52d_a", message)
        self.assertIn("console close failed", message)
        # The other member was still released, and the failed one stays out of
        # service rather than being handed out dirty.
        self.assertFalse(manager.get("tb_a128_b").busy)
        self.assertTrue(manager.get("tb_52d_a").busy)

    def test_one_role_cannot_name_a_pair(self):
        # One role is one board; honouring a pair here would either pick a
        # member the caller did not ask for or ignore the pair it did.
        manager = self.make_pair_manager()
        with self.assertRaises(AllocationError) as caught:
            manager.allocate(
                self.request(
                    ("dut", {"platform": "sf32lb52-lcd_52d"}),
                    pair="i2c_pair_01",
                )
            )
        self.assertIn("i2c_pair_01", str(caught.exception))

    def test_two_concurrent_group_allocations_claim_the_pair_once(self):
        # The busy check, the matching and the claims are one critical section;
        # without that, the loser's rollback could hand back a board the winner
        # already holds.
        manager = self.make_pair_manager()
        barrier = threading.Barrier(2)
        allocations = []
        failures = []

        def attempt(holder):
            barrier.wait()
            try:
                allocations.append(
                    manager.allocate(
                        self.request(
                            ("master", {"platform": "sf32lb52-lcd_52d"}),
                            ("slave", {"platform": "sf32lb52-lcd_a128r16"}),
                            holder=holder,
                        )
                    )
                )
            except AllocationError as exc:
                failures.append(str(exc))

        threads = [
            threading.Thread(target=attempt, args=(f"job-{index}",))
            for index in range(2)
        ]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join(timeout=5)

        self.assertEqual(1, len(allocations))
        self.assertEqual(1, len(failures))
        self.assertEqual(sorted(allocations[0].duts), ["master", "slave"])
        self.assertTrue(manager.get("tb_52d_a").busy)
        self.assertTrue(manager.get("tb_a128_b").busy)

    def test_a_second_release_of_the_same_group_is_refused_while_one_runs(self):
        # Two requests must not walk the same member list: the second could
        # reach a board that a new allocation took after the first deleted the
        # claim, and release it if the holder string happened to match.
        manager = self.make_pair_manager()
        manager.allocate(
            self.request(
                ("master", {"platform": "sf32lb52-lcd_52d"}),
                ("slave", {"platform": "sf32lb52-lcd_a128r16"}),
                holder="job-1",
            )
        )
        runtime = manager.get("tb_52d_a")
        real_teardown = runtime._teardown
        entered = threading.Event()
        allow = threading.Event()

        def slow_teardown():
            entered.set()
            allow.wait(timeout=5)
            real_teardown()

        runtime._teardown = slow_teardown
        results = []

        def first_release():
            results.append(manager.release_group("i2c_pair_01", "job-1"))

        thread = threading.Thread(target=first_release)
        thread.start()
        self.assertTrue(entered.wait(timeout=5))

        with self.assertRaises(TestbedError) as caught:
            manager.release_group("i2c_pair_01", "job-1")
        self.assertIn("already being released", str(caught.exception))

        allow.set()
        thread.join(timeout=5)
        self.assertEqual(1, len(results))
        self.assertFalse(manager.get("tb_52d_a").busy)

    def test_a_failed_member_release_can_be_retried_by_the_group_name(self):
        # The claim is the only handle that can retry a member whose teardown
        # failed; dropping it up front would leave a board nothing can free.
        manager = self.make_pair_manager()
        manager.allocate(
            self.request(
                ("master", {"platform": "sf32lb52-lcd_52d"}),
                ("slave", {"platform": "sf32lb52-lcd_a128r16"}),
                holder="job-1",
            )
        )
        runtime = manager.get("tb_52d_a")
        real_teardown = runtime._teardown
        attempts = {"count": 0}

        def flaky_teardown():
            attempts["count"] += 1
            if attempts["count"] == 1:
                raise RuntimeError("console close failed")
            real_teardown()

        runtime._teardown = flaky_teardown
        with self.assertRaises(TestbedError):
            manager.release_group("i2c_pair_01", "job-1")
        self.assertTrue(manager.get("tb_52d_a").busy)

        released = manager.release_group("i2c_pair_01", "job-1")

        self.assertEqual(sorted(released), ["tb_52d_a", "tb_a128_b"])
        self.assertFalse(manager.get("tb_52d_a").busy)
        self.assertFalse(manager.get("tb_a128_b").busy)

    def test_two_concurrent_releases_tear_the_board_down_once(self):
        # A client that timed out retries while the first release is still
        # cleaning up. The second call is refused while the claim belongs to the
        # first, so it cannot enter a second teardown or walk a stale list.
        manager = self.make_pair_manager()
        manager.allocate(
            self.request(
                ("master", {"platform": "sf32lb52-lcd_52d"}),
                ("slave", {"platform": "sf32lb52-lcd_a128r16"}),
                holder="job-1",
            )
        )
        runtime = manager.get("tb_52d_a")
        real_teardown = runtime._teardown
        entered = threading.Event()
        allow = threading.Event()
        calls = {"count": 0}

        def slow_teardown():
            calls["count"] += 1
            entered.set()
            allow.wait(timeout=5)
            real_teardown()

        runtime._teardown = slow_teardown
        results = []
        errors = []

        def release():
            try:
                results.append(manager.release_group("i2c_pair_01", "job-1"))
            except Exception as exc:  # noqa: BLE001 - recorded, asserted empty
                errors.append(exc)

        first = threading.Thread(target=release)
        first.start()
        self.assertTrue(entered.wait(timeout=5))
        second = threading.Thread(target=release)
        second.start()
        time.sleep(0.2)
        self.assertEqual(1, calls["count"])

        allow.set()
        first.join(timeout=5)
        second.join(timeout=5)

        self.assertEqual(1, calls["count"])
        self.assertEqual(1, len(results))
        self.assertEqual(1, len(errors))
        self.assertIn("already being released", str(errors[0]))
        self.assertFalse(manager.get("tb_52d_a").busy)
        self.assertFalse(manager.get("tb_a128_b").busy)

    def test_a_released_member_stays_reserved_until_the_group_is_gone(self):
        # While a group is being released its earlier members are physically
        # free but still owned by the claim; handing one out would let the
        # retry of that release touch a board a new request now holds.
        manager = self.make_pair_manager()
        manager.allocate(
            self.request(
                ("master", {"platform": "sf32lb52-lcd_52d"}),
                ("slave", {"platform": "sf32lb52-lcd_a128r16"}),
                holder="job-1",
            )
        )
        runtime = manager.get("tb_a128_b")
        real_teardown = runtime._teardown
        entered = threading.Event()
        allow = threading.Event()

        def slow_teardown():
            entered.set()
            allow.wait(timeout=5)
            real_teardown()

        runtime._teardown = slow_teardown
        errors = []

        def release():
            try:
                manager.release_group("i2c_pair_01", "job-1")
            except Exception as exc:  # noqa: BLE001 - asserted empty below
                errors.append(exc)

        thread = threading.Thread(target=release)
        thread.start()
        self.assertTrue(entered.wait(timeout=5))

        # The first member is already clean, but the claim still owns it.
        self.assertFalse(manager.get("tb_52d_a").busy)
        with self.assertRaises(AllocationError) as caught:
            manager.allocate(
                self.request(("dut", {"testbed_id": "tb_52d_a"}), holder="job-2")
            )
        self.assertIn("tb_52d_a", str(caught.exception))

        allow.set()
        thread.join(timeout=5)
        self.assertEqual([], errors)

        allocation = manager.allocate(
            self.request(("dut", {"testbed_id": "tb_52d_a"}), holder="job-2")
        )
        self.assertEqual(allocation.duts["dut"].testbed.id, "tb_52d_a")

    def test_a_failed_rollback_keeps_the_pair_name_for_a_retry(self):
        # A member that cannot be cleaned during an allocation rollback is not
        # free; with no claim the pair's name would no longer lead to it.
        manager = self.make_pair_manager()
        runtime = manager.get("tb_52d_a")
        real_teardown = runtime._teardown
        attempts = {"count": 0}

        def flaky_teardown():
            attempts["count"] += 1
            if attempts["count"] == 1:
                raise RuntimeError("console close failed")
            real_teardown()

        runtime._teardown = flaky_teardown
        with mock.patch.object(
            manager.get("tb_a128_b"), "allocate", side_effect=AllocationError("boom")
        ):
            with self.assertRaises(AllocationError):
                manager.allocate(
                    self.request(
                        ("master", {"platform": "sf32lb52-lcd_52d"}),
                        ("slave", {"platform": "sf32lb52-lcd_a128r16"}),
                        holder="job-1",
                    )
                )
        self.assertTrue(manager.get("tb_52d_a").busy)

        released = manager.release_group("i2c_pair_01", "job-1")

        self.assertEqual(sorted(released), ["tb_52d_a", "tb_a128_b"])
        self.assertFalse(manager.get("tb_52d_a").busy)
        self.assertFalse(manager.get("tb_a128_b").busy)

    def test_a_single_role_request_still_allocates_one_board(self):
        manager = self.make_pair_manager()
        allocation = manager.allocate(
            self.request(("dut", {"platform": "sf32lb52-lcd_52d"}), holder="job-1")
        )
        self.assertEqual(allocation.group, "tb_52d_a")
        self.assertEqual(allocation.duts["dut"].testbed.id, "tb_52d_a")
        self.assertEqual(manager.release_group("tb_52d_a", "job-1"), ["tb_52d_a"])


class _ConcurrencyProbe:
    """Records how many reads are inside the probe at once."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self.active = 0
        self.max_active = 0

    def read_memory(self, address: int, length: int) -> bytes:
        with self._lock:
            self.active += 1
            self.max_active = max(self.max_active, self.active)
        time.sleep(0.05)
        with self._lock:
            self.active -= 1
        return bytes(length)


class TestSftoolSingleUsbBench(LabTestCase):
    """Single-USB benches use sftool for both flashing and resetting over the console UART."""

    SFTOOL_BENCH_CONFIG = f"""
    runner:
      name: uart-only-runner
      host: 127.0.0.1
      port: 0
      console_poll: 0.005

    testbed:
      - id: tb_uart
        platform: sf32lb52-lcd_n16r8
        console:
          port: {serial_port_for_test(13)}
          dtr: false
          rts: false
        flash:
          method: sftool
          sftool: sftool
        reset:
          method: sftool
    """

    def test_pure_sftool_bench_does_not_require_jlink(self):
        manager = self.make_manager(self.SFTOOL_BENCH_CONFIG)
        runtime = manager.get("tb_uart")
        self.assertEqual(runtime.flash_method(), "sftool")
        self.assertEqual(runtime.reset_mode(), "sftool")
        self.assertFalse(runtime.needs_jlink())

    def test_sftool_reset_temporarily_releases_open_console_preserving_cursor(self):
        manager = self.make_manager(self.SFTOOL_BENCH_CONFIG)
        runtime = allocate_one(manager, {"testbed_id": "tb_uart", "holder": "lvgl-job"})
        try:
            transport = FakeSerialTransport("boot-before-reset\r\n", chunk=64)
            manager.transports["tb_uart"] = transport
            runtime._console_factory = lambda _tb: transport

            runtime.console_open()
            deadline = time.monotonic() + 1.0
            chunk1, cur1 = "", 0
            while "boot-before-reset" not in chunk1 and time.monotonic() < deadline:
                piece, cur1 = runtime.console_read(cur1, timeout=0.1)
                chunk1 += piece
            self.assertIn("boot-before-reset", chunk1)
            self.assertEqual(transport.opened, 1)
            self.assertEqual(transport.closed, 0)

            observed_port_closed_during_sftool = []

            def fake_sftool_reset(_self_tx, **_kwargs):
                # While sftool runs on the shared COM port, ConsoleStream must
                # have closed the underlying serial handle.
                observed_port_closed_during_sftool.append(
                    transport.closed == 1 and transport.opened == 1
                )
                transport.script += "boot-after-reset\r\nmsh />"
                return "sftool soft_reset ok"

            with mock.patch.object(
                testbed_module.SftoolTransport, "reset", fake_sftool_reset
            ):
                out = runtime.reset(requester="lvgl-job")

            self.assertEqual(out, "sftool soft_reset ok")
            self.assertEqual(observed_port_closed_during_sftool, [True])
            self.assertEqual(transport.closed, 1)
            self.assertEqual(transport.opened, 2)

            deadline = time.monotonic() + 1.0
            chunk2, cur2 = "", cur1
            while "boot-after-reset" not in chunk2 and time.monotonic() < deadline:
                piece, cur2 = runtime.console_read(cur2, timeout=0.1)
                chunk2 += piece
            self.assertIn("boot-after-reset", chunk2)
            self.assertGreater(cur2, cur1)
            self.assertIn("boot-before-reset", runtime.console_transcript)
            self.assertIn("boot-after-reset", runtime.console_transcript)
        finally:
            manager.release("tb_uart", "lvgl-job")

    def test_sftool_reset_error_is_not_masked_when_console_reopen_also_fails(self):
        class _FailOnReopenTransport(FakeSerialTransport):
            def __init__(self, *args, **kwargs):
                super().__init__(*args, **kwargs)
                self.block_reopen = True

            def open(self, *, flush_input: bool = True) -> None:
                if self.block_reopen and self.opened >= 1:
                    raise TransportError("COM13 busy on reopen")
                super().open()

        manager = self.make_manager(self.SFTOOL_BENCH_CONFIG)
        runtime = allocate_one(manager, {"testbed_id": "tb_uart", "holder": "lvgl-job"})
        try:
            transport = _FailOnReopenTransport("boot\r\n", chunk=64)
            manager.transports["tb_uart"] = transport
            runtime._console_factory = lambda _tb: transport
            runtime.console_open()

            def failing_sftool_reset(_self_tx, **_kwargs):
                raise TransportError("sftool timed out after 30s on COM13")

            with mock.patch.object(
                testbed_module.SftoolTransport, "reset", failing_sftool_reset
            ):
                with self.assertRaises(TransportError) as caught:
                    runtime.reset(requester="lvgl-job")

            self.assertIn("sftool timed out", str(caught.exception))
            with self.assertRaises(TransportError) as read_caught:
                runtime.console_read(0, timeout=0.05)
            self.assertIn("COM13 busy on reopen", str(read_caught.exception))

            # Once the port is free again, console_open() recovers the existing stream
            # without losing its retained transcript.
            transport.block_reopen = False
            transport.script += "recovered\r\n"
            runtime.console_open()
            deadline = time.monotonic() + 1.0
            out, cur = "", 0
            while "recovered" not in out and time.monotonic() < deadline:
                piece, cur = runtime.console_read(cur, timeout=0.05)
                out += piece
            self.assertIn("boot", out)
            self.assertIn("recovered", out)
        finally:
            manager.release("tb_uart", "lvgl-job")


if __name__ == "__main__":
    unittest.main()
