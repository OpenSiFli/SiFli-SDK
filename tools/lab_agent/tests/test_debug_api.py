# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Tests for the Lab Agent's ``/debug/*`` routes and debug leases.

The agent runs for real on an ephemeral port with the console and probe faked
at the transport seams, so routing, status codes, the lease/allocate
interaction and the program record are the production code paths. No COM port
is opened and no J-Link is started; ``/debug/ports`` and ``probe list`` are
mocked at their single implementation, the same functions the CLI's local mode
uses.
"""

from __future__ import annotations

import base64
import threading
import time
import unittest
from unittest import mock

from _support import CONFIG_YAML
from _support import FakeSerialTransport
from _support import LabTestCase
from _support import serial_port_for_test
from lab_agent.config import RunnerSettings
from lab_agent.errors import AllocationError
from lab_agent.errors import ConfigError
from lab_agent.server import debug_remote_allowed
from lab_agent.transport.serial import SerialPortInfo
from test_server import ServerTestCase

DEBUG_CONFIG_YAML = f"""
runner:
  name: test-runner
  host: 127.0.0.1
  port: 0
  console_poll: 0.01
  debug:
    allow_remote: false
    allow_destructive: false

testbed:
  - id: tb_01
    platform: sf32lb52-lcd_n16r8
    console:
      port: {serial_port_for_test(13)}
    consoles:
      - {{name: lcpu, port: {serial_port_for_test(7)}}}
    connections:
      - fixture: spi_nor_flash:spi1
    jlink:
      device: SF32LB52X
      serial: "59605049"
    flash:
      method: jlink

  - id: tb_02
    platform: eh-lb563
    console:
      port: {serial_port_for_test(30)}
"""

PAIR_CONFIG_YAML = DEBUG_CONFIG_YAML + """
pairs:
  - id: pair_01
    members: [tb_01, tb_02]
"""


#: Two boards wired to different probes, plus one whose ``jlink`` block
#: declares no serial at all. Used by the probe-serial ownership tests.
SERIAL_CONFIG_YAML = f"""
runner:
  name: test-runner
  host: 127.0.0.1
  port: 0
  console_poll: 0.01
  debug:
    allow_remote: false
    allow_destructive: false

testbed:
  - id: tb_a
    platform: sf32lb52-lcd_n16r8
    console:
      port: {serial_port_for_test(13)}
    jlink:
      device: SF32LB52X
      serial: "11111111"

  - id: tb_b
    platform: sf32lb52-lcd_n16r8
    console:
      port: {serial_port_for_test(14)}
    jlink:
      device: SF32LB52X
      serial: "22222222"

  - id: tb_no_serial
    platform: sf32lb52-lcd_n16r8
    console:
      port: {serial_port_for_test(15)}
    jlink:
      device: SF32LB52X
"""


class DebugServerTestCase(ServerTestCase):
    """A real agent with one board that has a named console."""

    config_yaml = DEBUG_CONFIG_YAML
    script = "Hello world!\r\n"
    named_script = "lcpu says hi\r\n"

    def lease(self, holder="cli-1", testbed="tb_01", ttl=None):
        body = {"testbed": testbed, "holder": holder}
        if ttl is not None:
            body["ttl_seconds"] = ttl
        status, payload = self.request("POST", "/debug/lease", body)
        self.assertEqual(status, 200, payload)
        return payload

    def allow(self, destructive=False, remote=False):
        """Turn the agent's debug switches on for one test."""
        settings = self.manager.config.settings.debug
        settings.allow_destructive = destructive
        settings.allow_remote = remote

    def listing(self):
        status, payload = self.request("GET", "/testbeds")
        self.assertEqual(status, 200, payload)
        return {item["id"]: item for item in payload["testbeds"]}


class TestHardwareOperation(DebugServerTestCase):
    def test_a_queued_operation_from_a_previous_allocation_is_refused(self):
        runtime = self.manager.get("tb_01")
        runtime.allocate("old")
        runtime.release("old")
        runtime.allocate("new")
        try:
            with self.assertRaises(AllocationError):
                with runtime.hardware_operation("old"):
                    pass
        finally:
            runtime.release("new")

    def test_a_queued_memory_read_from_a_previous_allocation_is_refused(self):
        runtime = self.manager.get("tb_01")
        runtime.allocate("old")
        runtime.release("old")
        runtime.allocate("new")
        try:
            with self.assertRaises(AllocationError):
                runtime.read_memory(0x20000000, 4, requester="old")
        finally:
            runtime.release("new")


class TestQueuedOperationIdentity(DebugServerTestCase):
    """A flash/reset/prepare that queued for one owner must not run for the next.

    ``require_lease_available`` sees only the debug lease. These tests hold
    ``_op_lock`` so a call is provably waiting there, hand the board to a new
    owner, and then let it run: without the allocation-identity check it would
    drive the probe on the next owner's board.
    """

    def run_while_reallocated(self, target):
        """Run ``target`` on a worker that queues on ``_op_lock``, reassign the
        board to "new", and return the exception it raised.

        ``allocate("new")`` happens while this thread still holds ``_op_lock``,
        so the worker cannot have passed the binding checks before the swap.
        """
        runtime = self.manager.get("tb_01")
        runtime.allocate("old")
        started = threading.Event()
        results, errors = [], []

        def worker():
            started.set()
            try:
                results.append(target(runtime))
            except Exception as exc:  # noqa: BLE001 - asserted by the caller
                errors.append(exc)

        with runtime._op_lock:
            thread = threading.Thread(target=worker)
            thread.start()
            self.assertTrue(started.wait(2), "the worker never started")
            runtime.release("old")
            runtime.allocate("new")

        thread.join(5)
        self.assertFalse(thread.is_alive(), "the operation never finished")
        self.addCleanup(runtime.release, "new")
        self.assertEqual(results, [])
        self.assertEqual(len(errors), 1)
        return errors[0]

    def assert_refused(self, error, requester="old"):
        self.assertIsInstance(error, AllocationError)
        self.assertIn(f'no longer allocated to "{requester}"', str(error))
        # Nothing reached the probe, so the board was not touched.
        self.assertIsNone(self.manager.probes.get("tb_01"))

    def test_a_queued_flash_from_a_previous_allocation_is_refused(self):
        error = self.run_while_reallocated(
            lambda runtime: runtime.flash("/tmp/build", requester="old")
        )
        self.assert_refused(error)

    def test_a_queued_reset_from_a_previous_allocation_is_refused(self):
        error = self.run_while_reallocated(
            lambda runtime: runtime.reset(requester="old")
        )
        self.assert_refused(error)

    def test_a_queued_prepare_from_a_previous_allocation_is_refused(self):
        error = self.run_while_reallocated(
            lambda runtime: runtime.prepare("/tmp/build", requester="old")
        )
        self.assert_refused(error)

    def run_unallocated_while_allocating(self, target):
        """Run ``target`` with ``requester=None`` on a worker queued on
        ``_op_lock`` while the board is free, then allocate it to "new".

        The direct diagnostic path sends no holder, so its requester is None.
        It may drive a board nobody holds, but if the board is allocated while
        it waits, it must not reach the new owner either. Returns what the
        target appended to ``results`` and the exception it raised.
        """
        runtime = self.manager.get("tb_01")
        started = threading.Event()
        results, errors = [], []

        def worker():
            started.set()
            try:
                results.append(target(runtime))
            except Exception as exc:  # noqa: BLE001 - asserted by the caller
                errors.append(exc)

        with runtime._op_lock:
            thread = threading.Thread(target=worker)
            thread.start()
            self.assertTrue(started.wait(2), "the worker never started")
            runtime.allocate("new")

        thread.join(5)
        self.assertFalse(thread.is_alive(), "the operation never finished")
        self.addCleanup(runtime.release, "new")
        self.assertEqual(len(errors), 1)
        return results, errors

    def assert_unallocated_refused(self, error):
        self.assertIsInstance(error, AllocationError)
        self.assertIn('is now allocated to "new"', str(error))
        # Nothing reached the probe, so the new owner's board was not touched.
        self.assertIsNone(self.manager.probes.get("tb_01"))

    def test_an_unallocated_flash_that_queued_does_not_reach_a_new_owner(self):
        results, errors = self.run_unallocated_while_allocating(
            lambda runtime: runtime.flash("/tmp/build", requester=None)
        )
        self.assertEqual(results, [])
        self.assert_unallocated_refused(errors[0])

    def test_an_unallocated_memory_read_that_queued_is_refused(self):
        results, errors = self.run_unallocated_while_allocating(
            lambda runtime: runtime.read_memory(0x20000000, 4, requester=None)
        )
        self.assertEqual(results, [])
        self.assert_unallocated_refused(errors[0])

    def test_an_unallocated_console_operation_that_queued_is_refused(self):
        entered = []

        def target(runtime):
            with runtime.hardware_operation(None):
                entered.append(True)

        results, errors = self.run_unallocated_while_allocating(target)
        self.assertEqual(results, [])
        self.assertEqual(entered, [])
        self.assert_unallocated_refused(errors[0])


class TestDebugLease(DebugServerTestCase):
    def test_a_lease_reports_itself_and_is_listed(self):
        before = time.time()
        payload = self.lease(ttl=120)

        self.assertEqual(payload["testbed"], "tb_01")
        self.assertEqual(payload["holder"], "cli-1")
        self.assertGreaterEqual(payload["expires_at"], before + 100)
        self.assertAlmostEqual(payload["expires_in"], 120, delta=5)
        self.assertIsNone(payload["program"])

        listed = self.listing()["tb_01"]
        self.assertEqual(listed["debug_lease"]["holder"], "cli-1")
        self.assertGreater(listed["debug_lease"]["expires_in"], 0)
        self.assertIsNone(listed["program"])
        # A lease is not a test allocation: the board is visibly not busy, and
        # a test is still refused by the lease, not by the holder.
        self.assertFalse(listed["busy"])
        self.assertIsNone(listed["holder"])

    def test_another_holder_is_refused(self):
        self.lease()
        status, payload = self.request(
            "POST", "/debug/lease", {"testbed": "tb_01", "holder": "cli-2"}
        )
        self.assertEqual(status, 409)
        self.assertIn("cli-1", payload["error"])

    def test_the_same_holder_extends_its_own_lease(self):
        first = self.lease(ttl=60)
        second = self.lease(ttl=600)
        self.assertGreater(second["expires_in"], first["expires_in"])

    def test_renew_needs_the_lease_and_its_holder(self):
        status, payload = self.request(
            "POST", "/debug/renew", {"testbed": "tb_01", "holder": "cli-1"}
        )
        self.assertEqual(status, 409)
        self.assertIn("no debug lease", payload["error"])

        self.lease(ttl=60)
        status, payload = self.request(
            "POST", "/debug/renew", {"testbed": "tb_01", "holder": "cli-2"}
        )
        self.assertEqual(status, 409)
        self.assertIn("cli-1", payload["error"])

        status, payload = self.request(
            "POST",
            "/debug/renew",
            {"testbed": "tb_01", "holder": "cli-1", "ttl_seconds": 600},
        )
        self.assertEqual(status, 200)
        self.assertAlmostEqual(payload["expires_in"], 600, delta=5)

    def test_release_checks_the_holder_and_is_idempotent(self):
        self.lease()
        status, payload = self.request(
            "POST", "/debug/release", {"testbed": "tb_01", "holder": "cli-2"}
        )
        self.assertEqual(status, 409)
        self.assertIn("cli-1", payload["error"])

        status, payload = self.request(
            "POST", "/debug/release", {"testbed": "tb_01", "holder": "cli-1"}
        )
        self.assertEqual(status, 200)
        self.assertTrue(payload["released"])
        self.assertIsNone(self.listing()["tb_01"]["debug_lease"])

        status, payload = self.request(
            "POST", "/debug/release", {"testbed": "tb_01", "holder": "cli-1"}
        )
        self.assertEqual(status, 200)
        self.assertFalse(payload["released"])

    def test_an_expired_lease_cleans_itself_up(self):
        self.lease(ttl=0.05)
        time.sleep(0.15)

        self.assertIsNone(self.listing()["tb_01"]["debug_lease"])
        status, _ = self.request(
            "POST", "/debug/renew", {"testbed": "tb_01", "holder": "cli-1"}
        )
        self.assertEqual(status, 409)
        # And the board is allocatable again.
        self.allocate(testbed_id="tb_01", holder="job-1")

    def test_the_ttl_is_capped(self):
        payload = self.lease(ttl=10 * 24 * 3600)
        self.assertLessEqual(payload["expires_in"], 8 * 3600)

    def test_a_bad_ttl_is_a_400(self):
        for value in (
            "soon",
            0,
            -5,
            True,
            float("nan"),
            float("inf"),
            10 ** 400,
        ):
            status, _ = self.request(
                "POST",
                "/debug/lease",
                {"testbed": "tb_01", "holder": "cli-1", "ttl_seconds": value},
            )
            self.assertEqual(status, 400, value)
            # A refused request must not leave a lease behind.
            self.assertIsNone(
                self.listing()["tb_01"]["debug_lease"], value
            )

    def test_a_test_held_board_cannot_be_leased(self):
        self.allocate(testbed_id="tb_01", holder="job-1")
        status, payload = self.request(
            "POST", "/debug/lease", {"testbed": "tb_01", "holder": "cli-1"}
        )
        self.assertEqual(status, 409)
        self.assertIn("job-1", payload["error"])

    def test_an_unknown_testbed_is_a_404(self):
        status, payload = self.request(
            "POST", "/debug/lease", {"testbed": "nope", "holder": "cli-1"}
        )
        self.assertEqual(status, 404)
        self.assertIn("tb_01", payload["error"])

    def test_a_missing_holder_is_a_400(self):
        status, payload = self.request(
            "POST", "/debug/lease", {"testbed": "tb_01"}
        )
        self.assertEqual(status, 400)
        self.assertIn("holder", payload["error"])

    def test_the_routes_are_post_only(self):
        status, _ = self.request("GET", "/debug/lease")
        self.assertEqual(status, 405)


class TestDebugLeaseBlocksTestRuns(DebugServerTestCase):
    def test_allocation_pinned_to_a_leased_board_is_a_409(self):
        self.lease()
        status, payload = self.request(
            "POST",
            "/allocate",
            {
                "roles": [{"role": "dut", "testbed_id": "tb_01"}],
                "holder": "job-1",
            },
        )
        self.assertEqual(status, 409)
        self.assertIn("cli-1", payload["error"])

    def test_an_unpinned_allocation_moves_to_another_board(self):
        self.lease()
        payload = self.allocate(holder="job-1")
        self.assertEqual(self.board_of(payload), "tb_02")

    def test_prepare_is_refused_while_leased(self):
        token = self.stage("tb_01")
        self.lease()

        status, payload = self.request(
            "POST", "/testbed/tb_01/prepare", {"firmware": token}
        )
        self.assertEqual(status, 409)
        self.assertIn("cli-1", payload["error"])
        # Nothing reached the probe.
        self.assertIsNone(self.manager.probes.get("tb_01"))

    def test_the_lease_holder_may_prepare_and_the_program_is_recorded(self):
        token = self.stage("tb_01")
        self.lease()

        status, payload = self.request(
            "POST",
            "/testbed/tb_01/prepare",
            {"firmware": token, "holder": "cli-1"},
        )
        self.assertEqual(status, 200, payload)
        program = payload["program"]
        self.assertEqual(program["token"], token)
        # The token *is* the sha256 of the package bytes.
        self.assertEqual(program["sha256"], token)
        self.assertEqual(program["source"], "prepare")
        self.assertIn("time", program)
        self.assertEqual(len(self.manager.probes["tb_01"].flashed), 1)
        listed = self.listing()["tb_01"]["program"]
        self.assertEqual(listed["token"], token)
        self.assertEqual(listed["source"], "prepare")

    def test_prepare_works_again_after_release(self):
        token = self.stage("tb_01")
        self.lease()
        self.request(
            "POST", "/debug/release", {"testbed": "tb_01", "holder": "cli-1"}
        )
        status, _ = self.request(
            "POST", "/testbed/tb_01/prepare", {"firmware": token}
        )
        self.assertEqual(status, 200)

    def test_flash_is_refused_while_leased_and_the_holder_may_flash(self):
        token = self.stage("tb_01")
        self.lease()

        status, payload = self.request(
            "POST", "/testbed/tb_01/flash", {"firmware": token}
        )
        self.assertEqual(status, 409)
        self.assertIn("cli-1", payload["error"])
        self.assertIsNone(self.manager.probes.get("tb_01"))

        status, payload = self.request(
            "POST",
            "/testbed/tb_01/flash",
            {"firmware": token, "holder": "cli-1"},
        )
        self.assertEqual(status, 200, payload)
        self.assertEqual(payload["program"]["token"], token)
        self.assertEqual(payload["program"]["source"], "flash")
        self.assertEqual(len(self.manager.probes["tb_01"].flashed), 1)
        self.assertEqual(
            self.listing()["tb_01"]["program"]["source"], "flash"
        )

    def test_reset_is_refused_while_leased_and_the_holder_may_reset(self):
        self.lease()

        status, payload = self.request(
            "POST", "/testbed/tb_01/reset", {}
        )
        self.assertEqual(status, 409)
        self.assertIn("cli-1", payload["error"])
        self.assertIsNone(self.manager.probes.get("tb_01"))

        status, payload = self.request(
            "POST", "/testbed/tb_01/reset", {"holder": "cli-1"}
        )
        self.assertEqual(status, 200, payload)
        self.assertEqual(len(self.manager.probes["tb_01"].resets), 1)

    def test_a_memory_read_is_refused_while_leased(self):
        # A memory read drives the probe, so it is hardware of the same kind
        # as a flash: the lease holder's board must not be read by a test run.
        self.lease()
        status, payload = self.request(
            "GET", "/testbed/tb_01/memory?address=0x20000000&length=4"
        )
        self.assertEqual(status, 409, payload)
        self.assertIn("cli-1", payload["error"])
        self.assertIsNone(self.manager.probes.get("tb_01"))

        self.request(
            "POST", "/debug/release", {"testbed": "tb_01", "holder": "cli-1"}
        )
        status, payload = self.request(
            "GET", "/testbed/tb_01/memory?address=0x20000000&length=4"
        )
        self.assertEqual(status, 200, payload)
        self.assertEqual(
            self.manager.probes["tb_01"].memory_reads, [(0x20000000, 4)]
        )

    def test_the_legacy_console_verbs_are_refused_while_leased(self):
        self.lease()
        for method, path, body in (
            ("POST", "/testbed/tb_01/console/open", None),
            ("GET", "/testbed/tb_01/console/read?cursor=0", None),
            ("POST", "/testbed/tb_01/console/write", {"data": "x"}),
            ("POST", "/testbed/tb_01/console/close", None),
        ):
            status, payload = self.request(method, path, body)
            self.assertEqual(status, 409, (method, path, payload))
            self.assertIn("cli-1", payload["error"], (method, path))
        # Not even a stream was started.
        self.assertNotIn("tb_01", self.manager.transports)

    def test_an_allocated_run_reads_memory_and_the_console(self):
        # The gate is the lease, not the operation lock: a normal allocated
        # run is unaffected.
        self.allocate(testbed_id="tb_01", holder="job-1")
        status, payload = self.request(
            "GET", "/testbed/tb_01/memory?address=0x20000000&length=4"
        )
        self.assertEqual(status, 200, payload)
        status, payload = self.request("POST", "/testbed/tb_01/console/open")
        self.assertEqual(status, 200, payload)
        status, payload = self.request("POST", "/testbed/tb_01/console/close")
        self.assertEqual(status, 200, payload)


class TestDebugLeaseBlocksPairs(DebugServerTestCase):
    config_yaml = PAIR_CONFIG_YAML

    def test_a_leased_member_blocks_the_group(self):
        self.lease()
        status, payload = self.request(
            "POST",
            "/allocate",
            {
                "roles": [
                    {"role": "dut_a", "platform": "sf32lb52-lcd_n16r8"},
                    {"role": "dut_b", "platform": "eh-lb563"},
                ],
                "pair": "pair_01",
                "holder": "job-1",
            },
        )
        self.assertEqual(status, 409)
        self.assertIn("cli-1", payload["error"])


class TestProgramIdentity(DebugServerTestCase):
    def test_a_fresh_agent_knows_no_firmware(self):
        self.assertIsNone(self.listing()["tb_01"]["program"])

    def test_a_restarted_agent_does_not_invent_one(self):
        token = self.stage("tb_01")
        status, _ = self.request(
            "POST", "/testbed/tb_01/prepare", {"firmware": token}
        )
        self.assertEqual(status, 200)

        # A second manager is a second agent process: the record is in memory.
        restarted = self.make_manager(DEBUG_CONFIG_YAML)
        self.assertIsNone(restarted.get("tb_01").program_info())

    def test_a_failed_prepare_leaves_the_program_unknown(self):
        token = self.stage("tb_01")
        status, _ = self.request(
            "POST", "/testbed/tb_01/prepare", {"firmware": token}
        )
        self.assertEqual(status, 200)
        self.assertIsNotNone(self.listing()["tb_01"]["program"])

        self.manager.probes["tb_01"].fail = True
        status, _ = self.request(
            "POST", "/testbed/tb_01/prepare", {"firmware": token}
        )
        self.assertEqual(status, 500)
        self.assertIsNone(self.listing()["tb_01"]["program"])

    def test_a_failed_flash_leaves_the_program_unknown(self):
        token = self.stage("tb_01")
        status, _ = self.request(
            "POST", "/testbed/tb_01/flash", {"firmware": token}
        )
        self.assertEqual(status, 200)
        self.assertIsNotNone(self.listing()["tb_01"]["program"])

        self.manager.probes["tb_01"].fail = True
        status, _ = self.request(
            "POST", "/testbed/tb_01/flash", {"firmware": token}
        )
        self.assertEqual(status, 500)
        self.assertIsNone(self.listing()["tb_01"]["program"])


class TestDebugConsole(DebugServerTestCase):
    def console(self, action, holder="cli-1", console="dut", **fields):
        body = {
            "testbed": "tb_01",
            "holder": holder,
            "console": console,
            "action": action,
        }
        body.update(fields)
        return self.request("POST", "/debug/console", body)

    def test_it_needs_a_lease(self):
        status, payload = self.console("open")
        self.assertEqual(status, 409)
        self.assertIn("debug lease", payload["error"])

    def test_another_holder_is_refused(self):
        self.lease()
        status, payload = self.console("open", holder="cli-2")
        self.assertEqual(status, 409)
        self.assertIn("cli-1", payload["error"])

    def test_open_read_close_round_trips(self):
        self.lease()
        status, payload = self.console("open")
        self.assertEqual(status, 200)
        self.assertTrue(payload["open"])

        status, payload = self.console("read", cursor=0, timeout=2)
        self.assertEqual(status, 200)
        self.assertIn("Hello world!", payload["data"])
        cursor = payload["cursor"]
        self.assertEqual(cursor, len(self.script))

        status, payload = self.console("read", cursor=cursor, timeout=0.2)
        self.assertEqual(payload["data"], "")
        self.assertEqual(payload["cursor"], cursor)

        status, payload = self.console("close")
        self.assertEqual(status, 200)
        self.assertFalse(payload["open"])
        # Closing an already closed stream is a no-op, not an error.
        status, _ = self.console("close")
        self.assertEqual(status, 200)

    def test_a_named_console_is_addressable_by_its_name(self):
        self.lease()
        status, _ = self.console("open", console="lcpu")
        self.assertEqual(status, 200)
        status, payload = self.console(
            "read", console="lcpu", cursor=0, timeout=2
        )
        self.assertEqual(status, 200)
        self.assertIn("lcpu says hi", payload["data"])

    def test_an_unknown_console_is_a_404(self):
        self.lease()
        status, payload = self.console("open", console="acpu")
        self.assertEqual(status, 404)
        self.assertIn("lcpu", payload["error"])

    def test_reading_a_closed_console_is_a_409(self):
        self.lease()
        status, payload = self.console("read", cursor=0, timeout=0.05)
        self.assertEqual(status, 409)
        self.assertIn("not open", payload["error"])

    def test_writing_is_refused_until_the_lab_allows_it(self):
        self.lease()
        self.console("open")

        status, payload = self.console("write", data="reset\r\n")
        self.assertEqual(status, 403)
        self.assertIn("allow_destructive", payload["error"])
        self.assertEqual(self.manager.transports["tb_01"].sent, "")

        self.allow(destructive=True)
        status, payload = self.console("write", data="reset\r\n")
        self.assertEqual(status, 200)
        self.assertEqual(payload["written"], len("reset\r\n"))
        self.assertEqual(self.manager.transports["tb_01"].sent, "reset\r\n")

    def test_write_without_data_is_a_400(self):
        self.lease()
        self.allow(destructive=True)
        self.console("open")
        status, payload = self.console("write")
        self.assertEqual(status, 400)
        self.assertIn("data", payload["error"])

    def test_a_malformed_cursor_or_timeout_is_a_400(self):
        self.lease()
        self.console("open")
        for fields in (
            {"cursor": -1},
            {"cursor": "x"},
            {"timeout": -1},
            {"timeout": "soon"},
        ):
            status, _ = self.console("read", **fields)
            self.assertEqual(status, 400, fields)

    def test_a_non_finite_timeout_is_a_400(self):
        # NaN parses as a number but compares false against every bound, so a
        # `timeout < 0` check alone would let it reach the console.
        self.lease()
        self.console("open")
        for value in (float("nan"), float("inf"), float("-inf")):
            status, payload = self.console("read", cursor=0, timeout=value)
            self.assertEqual(status, 400, value)
            self.assertIn("finite", payload["error"])

    def test_an_unknown_action_is_a_400(self):
        self.lease()
        status, payload = self.console("poke")
        self.assertEqual(status, 400)
        self.assertIn("open, read, write, close", payload["error"])


class TestDebugLeaseCleanup(DebugServerTestCase):
    """A released or expired debug lease closes the consoles it opened.

    Otherwise the next allocation finds the download port held by a stream
    nobody is reading, and a UART flash fails with "console is open on the
    download port".
    """

    #: The console in this file answers on the download port, so a leftover
    #: stream is exactly what a later sftool flash would trip over.
    config_yaml = DEBUG_CONFIG_YAML.replace(
        "    flash:\n      method: jlink\n", "    flash:\n      method: sftool\n"
    )

    def console(self, action, holder="cli-1", console="dut", **fields):
        body = {
            "testbed": "tb_01",
            "holder": holder,
            "console": console,
            "action": action,
        }
        body.update(fields)
        return self.request("POST", "/debug/console", body)

    def test_releasing_the_lease_closes_the_main_and_named_consoles(self):
        self.lease()
        status, _ = self.console("open")
        self.assertEqual(status, 200)
        status, _ = self.console("open", console="lcpu")
        self.assertEqual(status, 200)

        status, payload = self.request(
            "POST", "/debug/release", {"testbed": "tb_01", "holder": "cli-1"}
        )
        self.assertEqual(status, 200, payload)
        self.assertTrue(payload["released"])

        self.assertEqual(self.manager.transports["tb_01"].closed, 1)
        self.assertEqual(self.manager.named_transports[("tb_01", "lcpu")].closed, 1)
        self.assertFalse(self.listing()["tb_01"]["console_open"])

    def test_a_released_console_does_not_block_the_next_uart_flash(self):
        self.lease()
        self.console("open")
        self.request(
            "POST", "/debug/release", {"testbed": "tb_01", "holder": "cli-1"}
        )

        self.allocate(testbed_id="tb_01", holder="job-1")
        token = self.stage("tb_01")
        with mock.patch("lab_agent.testbed.SftoolTransport") as sftool:
            status, payload = self.request(
                "POST", "/testbed/tb_01/flash", {"firmware": token}
            )
        self.assertEqual(status, 200, payload)
        # The flash reached the transport instead of being refused for a held
        # port.
        sftool.assert_called_once()
        sftool.return_value.flash.assert_called_once()

    def test_a_failed_cleanup_is_retried_by_the_next_release(self):
        # The failure policy is "_debug_cleaning stays set": the board is not
        # free until its ports are closed, and a retry must run the cleanup
        # again even though the lease is already gone.
        self.lease()
        self.console("open")
        transport = self.manager.transports["tb_01"]
        real_close = transport.close
        attempts = {"count": 0}

        def flaky_close():
            attempts["count"] += 1
            if attempts["count"] == 1:
                raise OSError("port would not close")
            real_close()

        transport.close = flaky_close

        status, payload = self.request(
            "POST", "/debug/release", {"testbed": "tb_01", "holder": "cli-1"}
        )
        self.assertEqual(status, 500, payload)
        # Not handed out with a port still held.
        status, payload = self.request(
            "POST",
            "/allocate",
            {"roles": [{"role": "dut", "testbed_id": "tb_01"}], "holder": "job-1"},
        )
        self.assertEqual(status, 409)
        self.assertIn("debug", payload["error"].lower())

        # The retry finds no lease but finishes the cleanup; `released` is
        # False because there was nothing left to drop.
        status, payload = self.request(
            "POST", "/debug/release", {"testbed": "tb_01", "holder": "cli-1"}
        )
        self.assertEqual(status, 200, payload)
        self.assertFalse(payload["released"])
        self.assertEqual(attempts["count"], 2)
        self.assertEqual(transport.closed, 1)

        self.allocate(testbed_id="tb_01", holder="job-1")

    def test_an_expired_lease_closes_its_consoles(self):
        # A TTL long enough that both opens finish well inside it; the sleep
        # then lets it expire before the board is observed.
        self.lease(ttl=1.0)
        status, payload = self.console("open")
        self.assertEqual(status, 200, payload)
        status, payload = self.console("open", console="lcpu")
        self.assertEqual(status, 200, payload)
        time.sleep(1.2)

        # Observing the board is what settles the expiry.
        self.assertIsNone(self.listing()["tb_01"]["debug_lease"])
        self.assertEqual(self.manager.transports["tb_01"].closed, 1)
        self.assertEqual(self.manager.named_transports[("tb_01", "lcpu")].closed, 1)

        self.allocate(testbed_id="tb_01", holder="job-1")
        token = self.stage("tb_01")
        with mock.patch("lab_agent.testbed.SftoolTransport") as sftool:
            status, payload = self.request(
                "POST", "/testbed/tb_01/flash", {"firmware": token}
            )
        self.assertEqual(status, 200, payload)
        sftool.assert_called_once()

    def test_an_expired_lease_blocks_allocation_until_the_cleanup_finishes(self):
        # Expiry is detected lazily; while the consoles are still being closed
        # the board must not be seen as free.
        runtime = self.manager.get("tb_01")
        self.lease(ttl=0.5)
        status, payload = self.console("open")
        self.assertEqual(status, 200, payload)
        entered = threading.Event()
        finish = threading.Event()

        transport = self.manager.transports["tb_01"]
        original_close = transport.close

        def slow_close():
            entered.set()
            finish.wait(5)
            original_close()

        transport.close = slow_close
        time.sleep(0.6)
        observer = threading.Thread(target=runtime.debug_lease_info)
        observer.start()
        try:
            self.assertTrue(entered.wait(2), "expiry never closed the console")
            status, payload = self.request(
                "POST",
                "/allocate",
                {"roles": [{"role": "dut", "testbed_id": "tb_01"}], "holder": "job-1"},
            )
            self.assertEqual(status, 409)
            self.assertIn("debug", payload["error"].lower())
        finally:
            finish.set()
            observer.join(5)

        # Once the close returns, the board is free again.
        self.allocate(testbed_id="tb_01", holder="job-1")


class TestLeaseCheckIsBinding(DebugServerTestCase):
    """A lease change while a request waits for the board refuses that request.

    The route checks the lease at its entrance for a fast refusal, but the
    request then queues behind whatever is driving the board. This class holds
    those operations back deliberately and moves the lease meanwhile, so the
    check made at the entrance is provably stale.
    """

    def a_worker(self, target):
        results = []

        def run():
            results.append(target())

        thread = threading.Thread(target=run)
        thread.start()
        return thread, results

    def entrance_seen(self, runtime, method: str):
        """Set an event when the worker reaches ``runtime.<method>``.

        That call is the route's entrance lease check, made before the request
        queues on the operation lock. Waiting on it (rather than sleeping) is
        what makes the "check was made, lease moved afterwards" window real
        instead of timing-dependent.
        """
        entered = threading.Event()
        original = getattr(runtime, method)

        def wrapper(*args, **kwargs):
            entered.set()
            return original(*args, **kwargs)

        return mock.patch.object(runtime, method, wrapper), entered

    def probe(self, holder="cli-1", testbed="tb_01", **fields):
        body = {"testbed": testbed, "holder": holder}
        body.update(fields)
        return self.request("POST", "/debug/probe", body)

    def test_a_halted_probe_is_refused_after_its_lease_was_released(self):
        self.allow(destructive=True)
        self.lease()
        runtime = self.manager.get("tb_01")

        with runtime._op_lock:
            patcher, entered = self.entrance_seen(runtime, "require_debug_lease")
            with patcher:
                thread, results = self.a_worker(lambda: self.probe(action="halt"))
                self.assertTrue(entered.wait(2), "worker never checked the lease")
                # The request has passed its entrance check and is waiting for
                # the operation lock. Release the lease re-entrantly, as another
                # request would once the board is free.
                runtime.release_debug_lease("cli-1")

        thread.join(5)
        self.assertFalse(thread.is_alive())
        status, payload = results[0]
        self.assertEqual(status, 409, payload)
        self.assertIn("no debug lease", payload["error"])
        # The probe was never built, so nothing reached the target.
        self.assertIsNone(self.manager.probes.get("tb_01"))

    def test_a_prepare_is_refused_when_a_lease_is_taken_while_it_waits(self):
        token = self.stage("tb_01")
        runtime = self.manager.get("tb_01")

        with runtime._op_lock:
            patcher, entered = self.entrance_seen(runtime, "require_lease_available")
            with patcher:
                thread, results = self.a_worker(
                    lambda: self.request(
                        "POST", "/testbed/tb_01/prepare", {"firmware": token}
                    )
                )
                self.assertTrue(entered.wait(2), "worker never checked the lease")
                # The prepare's entrance check saw a free board; take the lease
                # before it reaches the flash.
                runtime.acquire_debug_lease("cli-1")

        thread.join(5)
        self.assertFalse(thread.is_alive())
        status, payload = results[0]
        self.assertEqual(status, 409, payload)
        self.assertIn("cli-1", payload["error"])
        self.assertIsNone(self.manager.probes.get("tb_01"))
        # The lease still holds the board.
        self.assertEqual(self.listing()["tb_01"]["debug_lease"]["holder"], "cli-1")

    def test_a_flash_is_refused_when_a_lease_is_taken_while_it_waits(self):
        token = self.stage("tb_01")
        runtime = self.manager.get("tb_01")

        with runtime._op_lock:
            patcher, entered = self.entrance_seen(runtime, "require_lease_available")
            with patcher:
                thread, results = self.a_worker(
                    lambda: self.request(
                        "POST", "/testbed/tb_01/flash", {"firmware": token}
                    )
                )
                self.assertTrue(entered.wait(2), "worker never checked the lease")
                runtime.acquire_debug_lease("cli-1")

        thread.join(5)
        self.assertFalse(thread.is_alive())
        status, payload = results[0]
        self.assertEqual(status, 409, payload)
        self.assertIn("cli-1", payload["error"])
        self.assertIsNone(self.manager.probes.get("tb_01"))


class TestManagerDoesNotStallOnOneBoard(DebugServerTestCase):
    """Allocation and lease decisions must not wait for a board's operation.

    The manager serializes its decisions under one bench-wide lock. If a
    runtime call under that lock waited on a board's ``_op_lock`` (a flash, a
    console read), every other board on the machine would stall behind it.
    """

    #: Both boards offer ``spi_nor_flash:spi1``, so an unpinned request has a
    #: real alternative while one of them is busy with an operation.
    config_yaml = CONFIG_YAML

    def hold_operation(self, runtime):
        """Keep ``_op_lock`` held on ``runtime`` from another thread."""
        holding = threading.Event()
        release = threading.Event()

        def hold():
            with runtime._op_lock:
                holding.set()
                release.wait(5)

        thread = threading.Thread(target=hold, daemon=True)
        thread.start()
        self.addCleanup(thread.join, 5)
        self.addCleanup(release.set)
        self.assertTrue(holding.wait(2), "the worker never took the op lock")
        return release

    def call_with_timeout(self, target, timeout=5.0):
        """Run ``target`` on a worker and return ``(results, errors)``.

        A hung call leaves the worker alive; the test asserts on that rather
        than blocking the whole run.
        """
        results, errors = [], []

        def run():
            try:
                results.append(target())
            except Exception as exc:  # noqa: BLE001 - asserted by the caller
                errors.append(exc)

        thread = threading.Thread(target=run)
        thread.start()
        thread.join(timeout)
        self.assertFalse(thread.is_alive(), "the call blocked on a board")
        return results, errors

    def test_allocating_another_board_does_not_wait_for_a_flash(self):
        busy = self.manager.get("tb_01")
        self.hold_operation(busy)

        results, errors = self.call_with_timeout(
            lambda: self.request(
                "POST",
                "/allocate",
                {
                    "roles": [
                        {"role": "dut", "fixtures": ["spi_nor_flash:spi1"]}
                    ],
                    "holder": "job-1",
                },
            )
        )
        self.assertEqual(errors, [])
        status, payload = results[0]
        # The operation-in-progress board is skipped; the other one is used.
        self.assertEqual(status, 200, payload)
        self.assertEqual(self.board_of(payload), "tb_02")

    def test_a_pinned_allocation_of_a_busy_board_is_refused_not_waited_out(self):
        busy = self.manager.get("tb_01")
        self.hold_operation(busy)

        results, errors = self.call_with_timeout(
            lambda: self.request(
                "POST",
                "/allocate",
                {"roles": [{"role": "dut", "testbed_id": "tb_01"}], "holder": "job-1"},
            )
        )
        self.assertEqual(errors, [])
        status, payload = results[0]
        self.assertEqual(status, 409, payload)
        self.assertIn("busy with an operation", payload["error"])

    def test_taking_a_lease_does_not_wait_for_an_operation(self):
        busy = self.manager.get("tb_01")
        self.hold_operation(busy)

        results, errors = self.call_with_timeout(
            lambda: self.request(
                "POST", "/debug/lease", {"testbed": "tb_01", "holder": "cli-1"}
            )
        )
        self.assertEqual(errors, [])
        status, payload = results[0]
        self.assertEqual(status, 409, payload)
        self.assertIn("busy with an operation", payload["error"])


class TestDebugOpenCheck(DebugServerTestCase):
    def open_check(self, holder="cli-1"):
        return self.request(
            "POST", "/debug/open-check", {"testbed": "tb_01", "holder": holder}
        )

    def test_every_declared_console_is_opened_and_closed(self):
        self.lease()
        status, payload = self.open_check()
        self.assertEqual(status, 200, payload)
        self.assertEqual(
            [entry["console"] for entry in payload["consoles"]],
            ["dut", "lcpu"],
        )
        self.assertTrue(all(entry["ok"] for entry in payload["consoles"]))

        main = self.manager.transports["tb_01"]
        self.assertEqual((main.opened, main.closed), (1, 1))
        named = self.manager.named_transports[("tb_01", "lcpu")]
        self.assertEqual((named.opened, named.closed), (1, 1))

    def test_an_already_open_stream_is_left_open(self):
        self.lease()
        self.request(
            "POST",
            "/debug/console",
            {"testbed": "tb_01", "holder": "cli-1", "action": "open"},
        )
        status, payload = self.open_check()
        self.assertEqual(status, 200)
        entries = {entry["console"]: entry for entry in payload["consoles"]}
        self.assertTrue(entries["dut"]["already_open"])
        # The stream the caller was reading is still open.
        self.assertEqual(self.manager.transports["tb_01"].closed, 0)

    def test_it_needs_the_lease_and_its_holder(self):
        status, payload = self.open_check()
        self.assertEqual(status, 409)
        self.lease()
        status, payload = self.open_check(holder="cli-2")
        self.assertEqual(status, 409)
        self.assertIn("cli-1", payload["error"])

    def test_a_port_that_cannot_open_is_reported_per_console(self):
        self.lease()

        fake = FakeSerialTransport()

        def fail_open():
            raise OSError("port is busy")

        fake.open = fail_open
        # The console factory is the transport seam; this injects a port the
        # OS refuses to open without touching the real one.
        self.manager.get("tb_01")._console_factory = lambda testbed: fake

        status, payload = self.open_check()
        self.assertEqual(status, 200)
        entries = {entry["console"]: entry for entry in payload["consoles"]}
        self.assertFalse(entries["dut"]["ok"])
        self.assertIn("busy", entries["dut"]["error"])
        # One broken port does not hide the state of the other.
        self.assertTrue(entries["lcpu"]["ok"])


class TestDebugProbe(DebugServerTestCase):
    def probe(self, holder="cli-1", testbed="tb_01", **fields):
        body = {"testbed": testbed, "holder": holder}
        body.update(fields)
        return self.request("POST", "/debug/probe", body)

    def test_list_needs_no_lease_and_uses_the_configured_commander(self):
        with mock.patch(
            "lab_agent.server.find_jlink", return_value="JLink.exe"
        ) as locator, mock.patch(
            "lab_agent.server.list_emulators", return_value="Emulator list"
        ) as lister:
            status, payload = self.request(
                "POST", "/debug/probe", {"action": "list"}
            )
        self.assertEqual(status, 200, payload)
        self.assertEqual(payload["output"], "Emulator list")
        self.assertEqual(payload["jlink_exe"], "JLink.exe")
        locator.assert_called_once()
        lister.assert_called_once_with(
            "JLink.exe", timeout=self.manager.config.settings.jlink_timeout
        )

    def test_connect_runs_a_read_only_session(self):
        self.lease()
        status, payload = self.probe(action="connect")
        self.assertEqual(status, 200, payload)
        what, lines = self.manager.probes["tb_01"].scripts[-1]
        self.assertEqual(what, "connect")
        self.assertIn("connect", lines)

    def test_regs_reads_registers(self):
        self.lease()
        status, payload = self.probe(action="regs")
        self.assertEqual(status, 200, payload)
        _, lines = self.manager.probes["tb_01"].scripts[-1]
        self.assertIn("regs", lines)

    def test_read_returns_the_bytes_as_base64(self):
        self.lease()
        status, payload = self.probe(action="read", read="0x20000000:4")
        self.assertEqual(status, 200, payload)
        self.assertEqual(payload["address"], 0x20000000)
        self.assertEqual(payload["length"], 4)
        self.assertEqual(
            base64.b64decode(payload["data_base64"]), bytes([0, 1, 2, 3])
        )
        self.assertEqual(
            self.manager.probes["tb_01"].memory_reads, [(0x20000000, 4)]
        )

    def test_a_malformed_read_is_a_400(self):
        self.lease()
        for value in (
            "20000000",
            "0x20000000:0",
            "0x20000000:-1",
            "0x20000000:999999999",
            "zz:4",
            "",
        ):
            status, _ = self.probe(action="read", read=value)
            self.assertEqual(status, 400, value)

    def test_halt_and_reset_need_allow_destructive(self):
        self.lease()
        for action in ("halt", "reset"):
            status, payload = self.probe(action=action)
            self.assertEqual(status, 403, action)
            self.assertIn("allow_destructive", payload["error"])

        self.allow(destructive=True)
        status, payload = self.probe(action="halt")
        self.assertEqual(status, 200, payload)
        _, lines = self.manager.probes["tb_01"].scripts[-1]
        self.assertIn("h", lines)

        status, payload = self.probe(action="reset")
        self.assertEqual(status, 200, payload)
        self.assertEqual(self.manager.probes["tb_01"].resets, [None])

    def test_script_needs_allow_destructive_and_an_existing_file(self):
        self.lease()
        path = self.write("halt.jlink", "h\nexit\n")

        status, payload = self.probe(action="script", script=path)
        self.assertEqual(status, 403)

        self.allow(destructive=True)
        status, payload = self.probe(action="script", script=path)
        self.assertEqual(status, 200, payload)
        self.assertEqual(self.manager.probes["tb_01"].script_files, [path])

        status, payload = self.probe(action="script", script=path + ".missing")
        self.assertEqual(status, 400)
        self.assertIn("does not exist", payload["error"])

    def test_it_needs_the_lease_and_its_holder(self):
        status, payload = self.probe(action="connect")
        self.assertEqual(status, 409)
        self.lease()
        status, payload = self.probe(action="connect", holder="cli-2")
        self.assertEqual(status, 409)
        self.assertIn("cli-1", payload["error"])

    def test_a_script_forgets_the_program_identity(self):
        # A script file runs verbatim and may erase or load an image, so the
        # lease listing must stop describing the previous preparation.
        token = self.stage("tb_01")
        self.lease()
        status, _ = self.request(
            "POST", "/testbed/tb_01/prepare", {"firmware": token, "holder": "cli-1"}
        )
        self.assertEqual(status, 200)
        self.assertIsNotNone(self.listing()["tb_01"]["program"])

        self.allow(destructive=True)
        path = self.write("load.jlink", "loadfile app.bin 0x60000000\nexit\n")
        status, _ = self.probe(action="script", script=path)
        self.assertEqual(status, 200)
        self.assertIsNone(self.listing()["tb_01"]["program"])

    def test_a_failed_script_also_forgets_the_program_identity(self):
        token = self.stage("tb_01")
        self.lease()
        status, _ = self.request(
            "POST", "/testbed/tb_01/prepare", {"firmware": token, "holder": "cli-1"}
        )
        self.assertEqual(status, 200)
        self.assertIsNotNone(self.listing()["tb_01"]["program"])

        self.allow(destructive=True)
        self.manager.probes["tb_01"].fail = True
        path = self.write("erase.jlink", "erase\nexit\n")
        status, _ = self.probe(action="script", script=path)
        self.assertEqual(status, 500)
        # "Unknown" is the truth when a script that may have erased did not
        # finish.
        self.assertIsNone(self.listing()["tb_01"]["program"])

    def test_a_debug_session_drops_its_cached_probe_on_release(self):
        # The debug transport may be built from the board's config alone and so
        # omit the device name the package carries; the next preparation must
        # build its own rather than inherit the debug session's.
        self.lease()
        status, _ = self.probe(action="connect")
        self.assertEqual(status, 200)
        runtime = self.manager.get("tb_01")
        debug_transport = runtime._jlink
        self.assertIsNotNone(debug_transport)

        self.request(
            "POST", "/debug/release", {"testbed": "tb_01", "holder": "cli-1"}
        )
        self.assertIsNone(runtime._jlink)

        token = self.stage("tb_01")
        status, payload = self.request(
            "POST", "/testbed/tb_01/flash", {"firmware": token}
        )
        self.assertEqual(status, 200, payload)
        self.assertIsNotNone(runtime._jlink)
        self.assertIsNot(runtime._jlink, debug_transport)

    def test_an_unknown_action_is_a_400(self):
        status, payload = self.probe(action="erase")
        self.assertEqual(status, 400)
        self.assertIn("read, reset, script", payload["error"])

    def test_an_unknown_testbed_is_a_404(self):
        status, payload = self.probe(action="connect", testbed="nope")
        self.assertEqual(status, 404)
        self.assertIn("tb_01", payload["error"])


class TestJLinkTransportConstruction(DebugServerTestCase):
    """The probe a debug request drives is built from the testbed's settings."""

    def test_the_testbed_settings_are_used_without_overrides(self):
        runtime = self.manager.get("tb_01")
        with mock.patch(
            "lab_agent.testbed.JLinkTransport"
        ) as transport_cls, mock.patch(
            "lab_agent.testbed.find_jlink", return_value="JLink.exe"
        ):
            runtime._make_jlink_transport()

        transport_cls.assert_called_once_with(
            device="SF32LB52X",
            jlink_exe="JLink.exe",
            interface="SWD",
            speed=4000,
            serial="59605049",
            timeout=self.manager.config.settings.jlink_timeout,
        )

    def test_overrides_reach_the_probe_through_the_route(self):
        self.lease()
        with mock.patch(
            "lab_agent.testbed.JLinkTransport"
        ) as transport_cls, mock.patch(
            "lab_agent.testbed.find_jlink", return_value="JLink.exe"
        ):
            transport_cls.return_value.preamble.return_value = ["connect"]
            transport_cls.return_value.run_script.return_value = "ok"
            status, payload = self.request(
                "POST",
                "/debug/probe",
                {
                    "testbed": "tb_01",
                    "holder": "cli-1",
                    "action": "connect",
                    "device": "SF32LB56X",
                    "speed": 1000,
                    # A device/speed override may widen the session; the serial
                    # must still be this board's own (TestProbeSerialOwnership).
                    "serial": "59605049",
                },
            )

        self.assertEqual(status, 200, payload)
        self.assertEqual(payload["output"], "ok")
        transport_cls.assert_called_once_with(
            device="SF32LB56X",
            jlink_exe="JLink.exe",
            interface="SWD",
            speed=1000,
            serial="59605049",
            timeout=self.manager.config.settings.jlink_timeout,
        )

    def test_a_device_and_speed_only_override_keeps_the_configured_serial(self):
        # The serial ownership check must not turn an override that names no
        # serial into a refusal: device and speed widen the session, while the
        # probe stays this board's own.
        self.lease()
        with mock.patch(
            "lab_agent.testbed.JLinkTransport"
        ) as transport_cls, mock.patch(
            "lab_agent.testbed.find_jlink", return_value="JLink.exe"
        ):
            transport_cls.return_value.preamble.return_value = ["connect"]
            transport_cls.return_value.run_script.return_value = "ok"
            status, payload = self.request(
                "POST",
                "/debug/probe",
                {
                    "testbed": "tb_01",
                    "holder": "cli-1",
                    "action": "connect",
                    "device": "SF32LB56X",
                    "speed": 1000,
                },
            )

        self.assertEqual(status, 200, payload)
        self.assertEqual(payload["output"], "ok")
        transport_cls.assert_called_once_with(
            device="SF32LB56X",
            jlink_exe="JLink.exe",
            interface="SWD",
            speed=1000,
            serial="59605049",
            timeout=self.manager.config.settings.jlink_timeout,
        )


class TestProbeSerialOwnership(DebugServerTestCase):
    """A probe override may restate this board's serial, never pick another.

    The lease covers one board and ``_op_lock`` excludes operations on that
    board; a serial in ``-SelectEmuBySN`` would reach whichever probe answers,
    so a different serial is refused before a session is built.
    """

    config_yaml = SERIAL_CONFIG_YAML

    def probe_serial(self, testbed, serial, action="connect"):
        with mock.patch(
            "lab_agent.testbed.JLinkTransport"
        ) as transport_cls, mock.patch(
            "lab_agent.testbed.find_jlink", return_value="JLink.exe"
        ):
            transport_cls.return_value.preamble.return_value = ["connect"]
            transport_cls.return_value.run_script.return_value = "ok"
            status, payload = self.request(
                "POST",
                "/debug/probe",
                {
                    "testbed": testbed,
                    "holder": "cli-1",
                    "action": action,
                    "serial": serial,
                },
            )
        return status, payload, transport_cls

    def test_another_boards_serial_is_refused_and_no_probe_is_started(self):
        self.lease(testbed="tb_a")
        self.allow(destructive=True)
        status, payload, transport_cls = self.probe_serial(
            "tb_a", "22222222", action="halt"
        )
        self.assertEqual(status, 403, payload)
        self.assertIn("22222222", payload["error"])
        self.assertIn("11111111", payload["error"])
        transport_cls.assert_not_called()
        self.assertIsNone(self.manager.get("tb_a")._jlink)

    def test_the_leased_boards_own_serial_is_allowed(self):
        self.lease(testbed="tb_a")
        status, payload, transport_cls = self.probe_serial("tb_a", "11111111")
        self.assertEqual(status, 200, payload)
        transport_cls.assert_called_once()
        self.assertEqual(transport_cls.call_args.kwargs["serial"], "11111111")

    def test_a_board_without_a_declared_serial_refuses_any_override(self):
        # tb_no_serial's ``jlink`` block is a declaration of a probe but names
        # no serial, so there is none this board owns to restate.
        self.lease(testbed="tb_no_serial")
        status, payload, transport_cls = self.probe_serial(
            "tb_no_serial", "11111111"
        )
        self.assertEqual(status, 403, payload)
        self.assertIn("no jlink serial", payload["error"])
        transport_cls.assert_not_called()


class TestDebugPortsAndRemoteGate(DebugServerTestCase):
    def test_ports_lists_the_agents_machine(self):
        listed = SerialPortInfo("COM13", "USB-SERIAL CH340", "USB VID:PID=1A86:7523")
        with mock.patch("lab_agent.server.list_ports", return_value=[listed]):
            status, payload = self.request("GET", "/debug/ports")
        self.assertEqual(status, 200, payload)
        self.assertEqual(
            payload["ports"],
            [
                {
                    "device": "COM13",
                    "description": "USB-SERIAL CH340",
                    "hwid": "USB VID:PID=1A86:7523",
                }
            ],
        )

    def test_ports_is_get_only(self):
        status, _ = self.request("POST", "/debug/ports", {})
        self.assertEqual(status, 405)

    def test_the_remote_policy_looks_at_the_client_address(self):
        settings = self.manager.config.settings
        self.assertTrue(debug_remote_allowed("127.0.0.1", settings))
        self.assertTrue(debug_remote_allowed("::1", settings))
        self.assertTrue(debug_remote_allowed("::ffff:127.0.0.1", settings))
        self.assertFalse(debug_remote_allowed("10.1.2.3", settings))
        self.assertFalse(debug_remote_allowed("::ffff:10.1.2.3", settings))
        self.assertFalse(debug_remote_allowed("not-an-address", settings))

        settings.debug.allow_remote = True
        self.assertTrue(debug_remote_allowed("10.1.2.3", settings))

    def test_every_debug_route_refuses_a_remote_client_by_default(self):
        with mock.patch(
            "lab_agent.server.debug_remote_allowed", return_value=False
        ):
            status, payload = self.request("GET", "/debug/ports")
            self.assertEqual(status, 403)
            self.assertIn("allow_remote", payload["error"])

            status, _ = self.request(
                "POST", "/debug/lease", {"testbed": "tb_01", "holder": "cli-1"}
            )
            self.assertEqual(status, 403)

            status, _ = self.request(
                "POST", "/debug/probe", {"action": "list"}
            )
            self.assertEqual(status, 403)


class TestDebugSettings(LabTestCase):
    def test_both_switches_default_to_off(self):
        settings = RunnerSettings.from_mapping(None)
        self.assertFalse(settings.debug.allow_destructive)
        self.assertFalse(settings.debug.allow_remote)

    def test_the_debug_block_is_parsed(self):
        settings = RunnerSettings.from_mapping(
            {"debug": {"allow_destructive": True, "allow_remote": True}}
        )
        self.assertTrue(settings.debug.allow_destructive)
        self.assertTrue(settings.debug.allow_remote)

    def test_an_unknown_debug_key_is_rejected(self):
        with self.assertRaises(ConfigError) as caught:
            RunnerSettings.from_mapping({"debug": {"allow_destuctive": True}})
        message = str(caught.exception)
        self.assertIn("allow_destuctive", message)
        self.assertIn("allow_destructive", message)

    def test_a_non_boolean_switch_is_rejected(self):
        for value in ("yes", 1, None):
            with self.assertRaises(ConfigError):
                RunnerSettings.from_mapping({"debug": {"allow_remote": value}})

    def test_a_non_string_key_in_the_debug_block_is_a_config_error(self):
        # Same hole as the runner block: an integer key beside an unknown
        # string key makes `sorted()` raise TypeError before the report.
        with self.assertRaises(ConfigError) as caught:
            RunnerSettings.from_mapping({"debug": {1: True, "nope": True}})
        message = str(caught.exception)
        self.assertIn("int", message)
        self.assertIn("strings", message)

    def test_the_debug_block_must_be_a_mapping(self):
        with self.assertRaises(ConfigError):
            RunnerSettings.from_mapping({"debug": [True]})

    def test_the_runner_block_still_lists_debug_among_its_keys(self):
        with self.assertRaises(ConfigError) as caught:
            RunnerSettings.from_mapping({"prot": 1})
        self.assertIn("debug", str(caught.exception))


if __name__ == "__main__":
    unittest.main()
