# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""HTTP tests for the PPK2 routes.

The server runs for real on an ephemeral port over a fake backend, so routing,
the allocation gate, JSON/base64 encoding, query parsing and the error-to-status
mapping are the production paths. This is the seam the unit tests cannot cover:
the client and the server each look right on their own, but only a real request
proves the contract between them.
"""

from __future__ import annotations

import base64
import http.client
import json
import os
import struct
import sys
import threading
import unittest
import urllib.parse
from unittest import mock

from _support import LabTestCase
from _support import serial_port_for_test

from lab.instruments.ppk2 import Ppk2Options
from lab.instruments.ppk2 import Ppk2Service
from lab.instruments.ppk2.base import PPK2_FIXTURE
from lab.instruments.ppk2 import service as service_module
from test_ppk2_service import FakeBackend
from test_ppk2_service import SlowStopBackend
from test_server import ServerTestCase

PPK2_CONFIG = f"""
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
      - fixture: ppk2
        ppk2:
          port: COM7
          voltage_mv: 3300
"""

OPTIONS = Ppk2Options(port="COM7", voltage_mv=3300)


class Ppk2ServerTestCase(ServerTestCase):
    """A real server over a fake PPK2 backend."""

    config_yaml = PPK2_CONFIG

    def setUp(self):
        super().setUp()
        with service_module._DEVICE_LOCK:
            service_module._DEVICE_OWNERS.clear()
        self.backend = self.backend_class()
        self.service = Ppk2Service(
            self.backend,
            OPTIONS,
            testbed_id="tb_01",
            artifact_dir=os.path.join(self.root, "artifacts"),
        )
        self.addCleanup(self.service.shutdown)
        for runtime in self.manager._runtimes.values():
            runtime.set_host_factory(PPK2_FIXTURE, lambda testbed: self.service)

    backend_class = FakeBackend

    def allocate_ppk2(self):
        return self.board_of(
            self.allocate(testbed_id="tb_01", fixtures=["ppk2"])
        )

    def start_capture(self, **body):
        payload = {"name": "idle", "retain_samples": True}
        payload.update(body)
        status, response = self.request(
            "POST", "/testbed/tb_01/ppk2/measure/start", payload
        )
        self.assertEqual(status, 200, response)
        return response["token"]


class TestPpk2GatingOverHttp(Ppk2ServerTestCase):
    def test_capabilities_answer_without_an_allocation(self):
        status, payload = self.request(
            "GET", "/testbed/tb_01/ppk2/capabilities"
        )
        self.assertEqual(status, 200, payload)
        self.assertTrue(payload["supported"])
        self.assertEqual(payload["backend"], "fake")

    def test_status_without_an_allocation_is_a_409(self):
        status, payload = self.request("GET", "/testbed/tb_01/ppk2/status")
        self.assertEqual(status, 409)
        self.assertEqual(payload["code"], "not_allocated")

    def test_status_without_the_fixture_is_a_409(self):
        self.allocate(testbed_id="tb_01")
        status, payload = self.request("GET", "/testbed/tb_01/ppk2/status")
        self.assertEqual(status, 409)
        self.assertEqual(payload["code"], "fixture_not_requested")

    def test_the_supply_is_powered_on_by_the_allocation(self):
        self.allocate_ppk2()
        status, payload = self.request("GET", "/testbed/tb_01/ppk2/status")
        self.assertEqual(status, 200, payload)
        self.assertTrue(payload["powered"])
        self.assertEqual(payload["voltage_mv"], 3300)


class BlockingOpenBackend(FakeBackend):
    """A supply whose open blocks until the test lets discovery finish."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.open_entered = threading.Event()
        self.open_release = threading.Event()

    def open(self):
        self.calls.append("open")
        self.open_entered.set()
        self.open_release.wait(5.0)


class TestPpk2SupplyDuringInitialisation(Ppk2ServerTestCase):
    """A supply route arriving while the claim powers up is refused at once.

    The allocation has not published its holder yet, so the command must get
    409 ``not_allocated`` rather than queue on the operation lock behind the
    very power-up whose binding voltage it would otherwise precede.
    """

    backend_class = BlockingOpenBackend

    def test_a_supply_route_is_refused_while_the_allocation_initialises(self):
        allocate_body = {
            "roles": [
                {
                    "role": "dut",
                    "testbed_id": "tb_01",
                    "fixtures": ["ppk2"],
                }
            ],
            "holder": "job-1",
        }
        allocated = {}

        def allocate():
            allocated["response"] = self.request(
                "POST", "/allocate", allocate_body
            )

        self.addCleanup(self.backend.open_release.set)
        worker = threading.Thread(target=allocate, daemon=True)
        worker.start()
        try:
            self.assertTrue(
                self.backend.open_entered.wait(5.0),
                "the allocation never reached the supply",
            )
            self.assertIsNone(self.manager.get("tb_01").holder)
            answer = {}

            def power_on():
                answer["response"] = self.request(
                    "POST", "/testbed/tb_01/ppk2/on"
                )

            supply_worker = threading.Thread(target=power_on, daemon=True)
            supply_worker.start()
            supply_worker.join(2.0)
            self.assertFalse(
                supply_worker.is_alive(),
                "the supply command queued behind the power-up",
            )
            status, payload = answer["response"]
            self.assertEqual(status, 409, payload)
            self.assertEqual(payload["code"], "not_allocated")

            self.backend.open_release.set()
            worker.join(5.0)
            self.assertFalse(worker.is_alive())
            status, payload = allocated["response"]
            self.assertEqual(status, 200, payload)
        finally:
            self.backend.open_release.set()
            worker.join(5.0)

        status, payload = self.request("POST", "/testbed/tb_01/ppk2/on")
        self.assertEqual(status, 200, payload)


class TestPpk2SupplyOverHttp(Ppk2ServerTestCase):
    def test_on_off_voltage_and_cycle(self):
        self.allocate_ppk2()
        for method, path, body in (
            ("POST", "/testbed/tb_01/ppk2/on", None),
            ("POST", "/testbed/tb_01/ppk2/off", None),
            ("POST", "/testbed/tb_01/ppk2/voltage", {"voltage_mv": 3800}),
            ("POST", "/testbed/tb_01/ppk2/cycle", {"off_s": 0.0}),
        ):
            status, payload = self.request(method, path, body)
            self.assertEqual(status, 200, (path, payload))
        self.assertIn(("voltage", 3800), self.backend.calls)
        self.assertIn("on", self.backend.calls)

    def test_an_out_of_range_voltage_is_a_capability_error(self):
        self.allocate_ppk2()
        status, payload = self.request(
            "POST", "/testbed/tb_01/ppk2/voltage", {"voltage_mv": 700}
        )
        self.assertEqual(status, 400)
        self.assertEqual(payload["code"], "capability")

    def test_a_cycle_longer_than_the_cap_is_refused(self):
        self.allocate_ppk2()
        status, payload = self.request(
            "POST", "/testbed/tb_01/ppk2/cycle", {"off_s": 61}
        )
        self.assertEqual(status, 400)
        self.assertEqual(payload["code"], "capability")

    def test_invalid_supply_values_are_bad_requests(self):
        self.allocate_ppk2()
        calls = list(self.backend.calls)
        for path, body in (
            ("/testbed/tb_01/ppk2/cycle", {"off_s": float("nan")}),
            ("/testbed/tb_01/ppk2/cycle", {"off_s": True}),
            ("/testbed/tb_01/ppk2/voltage", {"voltage_mv": 3300.5}),
            ("/testbed/tb_01/ppk2/voltage", {"voltage_mv": "3300"}),
        ):
            with self.subTest(path=path, body=body):
                status, payload = self.request("POST", path, body)
                self.assertEqual(status, 400, payload)
                self.assertEqual(payload["code"], "bad_request")
        self.assertEqual(self.backend.calls, calls)

    def test_extra_path_segments_are_not_supply_actions(self):
        self.allocate_ppk2()
        calls = list(self.backend.calls)
        for method, path, body in (
            ("POST", "/testbed/tb_01/ppk2/on/extra", None),
            ("POST", "/testbed/tb_01/ppk2/off/extra", None),
            ("POST", "/testbed/tb_01/ppk2/cycle/extra", {"off_s": 0}),
            ("POST", "/testbed/tb_01/ppk2/voltage/extra", {"voltage_mv": 3300}),
            ("GET", "/testbed/tb_01/ppk2/status/extra", None),
        ):
            with self.subTest(path=path):
                status, payload = self.request(method, path, body)
                self.assertEqual(status, 404, payload)
                self.assertEqual(payload["code"], "not_found")
        self.assertEqual(self.backend.calls, calls)

    def test_a_post_body_is_consumed_between_keep_alive_requests(self):
        self.allocate_ppk2()
        parsed = urllib.parse.urlparse(self.base)
        connection = http.client.HTTPConnection(
            parsed.hostname, parsed.port, timeout=10
        )
        self.addCleanup(connection.close)
        body = json.dumps({"padding": "x" * 4096})
        connection.request(
            "POST",
            "/testbed/tb_01/ppk2/off",
            body=body,
            headers={"Content-Type": "application/json"},
        )
        response = connection.getresponse()
        payload = json.loads(response.read() or b"{}")
        self.assertEqual(response.status, 200, payload)
        self.assertFalse(payload["powered"])

        connection.request("GET", "/testbed/tb_01/ppk2/status")
        response = connection.getresponse()
        payload = json.loads(response.read() or b"{}")
        self.assertEqual(response.status, 200, payload)
        self.assertIn("powered", payload)


class TestPpk2CaptureOverHttp(Ppk2ServerTestCase):
    def test_start_stop_wait_artifact_close(self):
        self.allocate_ppk2()
        token = self.start_capture()

        status, payload = self.request(
            "POST", f"/testbed/tb_01/ppk2/measure/{token}/stop"
        )
        self.assertEqual(status, 200, payload)

        status, payload = self.request(
            "GET", f"/testbed/tb_01/ppk2/measure/{token}/wait?timeout=5"
        )
        self.assertEqual(status, 200, payload)
        self.assertEqual(payload["state"], "done")
        self.assertEqual(payload["summary"]["samples"], 100_000)
        self.assertAlmostEqual(payload["summary"]["mean_ua"], 1000.0)

        status, payload = self.request(
            "GET",
            f"/testbed/tb_01/ppk2/measure/{token}"
            "/artifact?name=raw&offset=0&length=16",
        )
        self.assertEqual(status, 200, payload)
        data = base64.b64decode(payload["data"])
        self.assertEqual(len(data), 16)
        self.assertAlmostEqual(struct.unpack("<f", data[:4])[0], 1000.0)

        status, payload = self.request(
            "POST", f"/testbed/tb_01/ppk2/measure/{token}/close"
        )
        self.assertEqual(status, 200, payload)
        status, payload = self.request(
            "GET", f"/testbed/tb_01/ppk2/measure/{token}/wait?timeout=1"
        )
        self.assertEqual(status, 404)
        self.assertEqual(payload["code"], "token_not_found")

    def test_a_second_capture_is_busy(self):
        self.allocate_ppk2()
        self.start_capture()
        status, payload = self.request(
            "POST", "/testbed/tb_01/ppk2/measure/start", {"name": "second"}
        )
        self.assertEqual(status, 409)
        self.assertEqual(payload["code"], "busy")

    def test_retain_samples_must_be_a_bool(self):
        self.allocate_ppk2()
        status, payload = self.request(
            "POST",
            "/testbed/tb_01/ppk2/measure/start",
            {"name": "idle", "retain_samples": "yes"},
        )
        self.assertEqual(status, 400)
        self.assertEqual(payload["code"], "bad_request")

    def test_seconds_over_the_limit_is_a_capability_error(self):
        self.allocate_ppk2()
        status, payload = self.request(
            "POST",
            "/testbed/tb_01/ppk2/measure/start",
            {"name": "idle", "seconds": 31},
        )
        self.assertEqual(status, 400)
        self.assertEqual(payload["code"], "capability")

    def test_wait_timeout_over_the_cap_is_a_bad_request(self):
        self.allocate_ppk2()
        token = self.start_capture()
        status, payload = self.request(
            "GET",
            f"/testbed/tb_01/ppk2/measure/{token}/wait?timeout=61",
        )
        self.assertEqual(status, 400)
        self.assertEqual(payload["code"], "bad_request")

    def test_a_zero_length_artifact_read_is_refused(self):
        self.allocate_ppk2()
        token = self.start_capture()
        self.request("POST", f"/testbed/tb_01/ppk2/measure/{token}/stop")
        self.request(
            "GET", f"/testbed/tb_01/ppk2/measure/{token}/wait?timeout=5"
        )
        status, payload = self.request(
            "GET",
            f"/testbed/tb_01/ppk2/measure/{token}"
            "/artifact?name=raw&offset=0&length=0",
        )
        self.assertEqual(status, 400)
        self.assertEqual(payload["code"], "bad_request")

    def test_a_released_run_answers_404_not_409(self):
        self.allocate_ppk2()
        token = self.start_capture()
        self.request("POST", f"/testbed/tb_01/ppk2/measure/{token}/stop")
        self.request(
            "GET", f"/testbed/tb_01/ppk2/measure/{token}/wait?timeout=5"
        )
        status, payload = self.request(
            "POST", "/release", {"group": "tb_01"}
        )
        self.assertEqual(status, 200, payload)
        status, payload = self.request(
            "GET", f"/testbed/tb_01/ppk2/measure/{token}/wait?timeout=1"
        )
        self.assertEqual(status, 404)
        self.assertEqual(payload["code"], "token_not_found")

    def test_wrong_method_and_unknown_action_are_protocol_errors(self):
        self.allocate_ppk2()
        status, payload = self.request("GET", "/testbed/tb_01/ppk2/on")
        self.assertEqual(status, 405)
        self.assertEqual(payload["code"], "method_not_allowed")
        status, payload = self.request("GET", "/testbed/tb_01/ppk2/nonsense")
        self.assertEqual(status, 404)
        self.assertEqual(payload["code"], "not_found")


class TestPpk2WaitTimeoutOverHttp(Ppk2ServerTestCase):
    backend_class = SlowStopBackend

    def test_a_slow_capture_times_out_and_can_be_waited_again(self):
        self.allocate_ppk2()
        token = self.start_capture()
        self.request("POST", f"/testbed/tb_01/ppk2/measure/{token}/stop")
        status, payload = self.request(
            "GET", f"/testbed/tb_01/ppk2/measure/{token}/wait?timeout=0.05"
        )
        self.assertEqual(status, 408)
        self.assertEqual(payload["code"], "timeout")
        self.backend.release.set()
        status, payload = self.request(
            "GET", f"/testbed/tb_01/ppk2/measure/{token}/wait?timeout=5"
        )
        self.assertEqual(status, 200, payload)
        self.assertEqual(payload["state"], "done")


class TestPpk2ForbiddenPortOverHttp(Ppk2ServerTestCase):
    def test_the_resolved_ppk2_port_is_reserved_from_usb_host(self):
        # Build the usb_host service first, then allocate: the claim must add
        # the resolved PPK2 port to the set usb_host refuses to open.
        from lab.agent.usb_host.base import USB_HOST_FIXTURE
        from lab.agent.usb_host.base import ComPort
        from lab.agent.usb_host.base import UsbDevice
        from lab.agent.usb_host.errors import UsbHostPortForbidden
        from lab.agent.usb_host.service import UsbHostService

        class FakeUsbBackend:
            def capabilities(self):
                return {"supported": True}

            def enumerate(self):
                return [UsbDevice(key="k", com_ports=(ComPort("COM7"),))]

            def volumes(self):
                return []

        usb = UsbHostService(FakeUsbBackend(), forbidden_ports=[])
        self.addCleanup(usb.close_all)
        for runtime in self.manager._runtimes.values():
            runtime.set_host_factory(USB_HOST_FIXTURE, lambda testbed: usb)
        # The unallocated capabilities call builds the service before the PPK2
        # has resolved its port.
        self.assertEqual(
            self.request("GET", "/testbed/tb_01/usb/capabilities")[0], 200
        )
        self.allocate_ppk2()
        with self.assertRaises(UsbHostPortForbidden):
            usb.open_serial("k", "COM7")


class TestArtifactFailureLogging(Ppk2ServerTestCase):
    def test_a_failed_artifact_read_does_not_log_the_token(self):
        self.allocate_ppk2()
        token = self.start_capture()
        with self.assertLogs("lab.agent", level="INFO") as logs:
            status, payload = self.request(
                "GET", f"/testbed/tb_01/ppk2/measure/{token}/artifact?name=raw"
            )
        self.assertEqual(status, 400, payload)
        self.assertNotIn(token, payload.get("error", ""))
        logged = "\n".join(logs.output)
        self.assertNotIn(token, logged)
        # The route is still logged, with the token replaced rather than
        # dropped: an operator needs to see which capture was asked for.
        self.assertIn("<token:", logged)


class TestTokenErrorsDoNotLeakTokens(Ppk2ServerTestCase):
    """Token-addressed failures never echo the capability into body or logs."""

    def assert_token_not_echoed(self, token, method, path):
        with self.assertLogs("lab.agent", level="INFO") as logs:
            status, payload = self.request(method, path)
        self.assertEqual(status, 404, payload)
        self.assertEqual(payload["code"], "token_not_found")
        self.assertNotIn(token, json.dumps(payload))
        logged = "\n".join(logs.output)
        self.assertNotIn(token, logged)
        self.assertIn("<token:", logged)

    def check_routes(self, token):
        measure = f"/testbed/tb_01/ppk2/measure/{token}"
        self.assert_token_not_echoed(token, "POST", measure + "/stop")
        self.assert_token_not_echoed(token, "GET", measure + "/wait?timeout=1")
        self.assert_token_not_echoed(token, "POST", measure + "/close")
        self.assert_token_not_echoed(
            token, "GET", measure + "/artifact?name=raw"
        )

    def test_an_unknown_token_is_never_echoed(self):
        self.allocate_ppk2()
        self.check_routes("a-token-that-never-existed")

    def test_a_closed_token_is_never_echoed(self):
        self.allocate_ppk2()
        token = self.start_capture()
        status, payload = self.request(
            "POST", f"/testbed/tb_01/ppk2/measure/{token}/stop"
        )
        self.assertEqual(status, 200, payload)
        status, payload = self.request(
            "GET", f"/testbed/tb_01/ppk2/measure/{token}/wait?timeout=5"
        )
        self.assertEqual(status, 200, payload)
        status, payload = self.request(
            "POST", f"/testbed/tb_01/ppk2/measure/{token}/close"
        )
        self.assertEqual(status, 200, payload)
        self.check_routes(token)


class TestBackgroundStopReleasesTheBench(Ppk2ServerTestCase):
    def test_stop_powers_off_and_closes_the_supply_exactly_once(self):
        # The allocation powers the supply; stopping the background server must
        # still run the manager's shutdown, which powers it off and closes the
        # port -- and a second stop must not repeat it.
        self.allocate_ppk2()
        self.server.stop()
        self.assertIn("off", self.backend.calls)
        self.assertIn("close", self.backend.calls)
        closes = self.backend.calls.count("close")
        offs = self.backend.calls.count("off")

        self.server.stop()
        self.assertEqual(self.backend.calls.count("close"), closes)
        self.assertEqual(self.backend.calls.count("off"), offs)


class TestPpk2CloseTimeoutOverHttp(Ppk2ServerTestCase):
    backend_class = SlowStopBackend

    def test_a_close_that_times_out_reports_it_and_succeeds_later(self):
        self.allocate_ppk2()
        token = self.start_capture()
        with mock.patch.object(service_module, "STOP_TIMEOUT_S", 0.05):
            status, payload = self.request(
                "POST", f"/testbed/tb_01/ppk2/measure/{token}/close"
            )
        self.assertEqual(status, 200, payload)
        self.assertEqual(payload, {"closed": False, "state": "stopping"})

        self.backend.release.set()
        status, payload = self.request(
            "POST", f"/testbed/tb_01/ppk2/measure/{token}/close"
        )
        self.assertEqual(status, 200, payload)
        self.assertEqual(payload, {"closed": True})
        status, payload = self.request(
            "GET", f"/testbed/tb_01/ppk2/measure/{token}/wait?timeout=1"
        )
        self.assertEqual(status, 404)
        self.assertEqual(payload["code"], "token_not_found")


class TestPpk2UnderADebugLease(Ppk2ServerTestCase):
    """A debug lease powers the bench and may drive the supply it turned on."""

    def lease(self, holder="cli-1"):
        status, payload = self.request(
            "POST", "/debug/lease", {"testbed": "tb_01", "holder": holder}
        )
        self.assertEqual(status, 200, payload)
        return payload

    def release(self, holder="cli-1"):
        status, payload = self.request(
            "POST", "/debug/release", {"testbed": "tb_01", "holder": holder}
        )
        self.assertEqual(status, 200, payload)
        return payload

    def test_a_lease_claims_the_supply_and_may_drive_it(self):
        self.lease()
        # The lease brought the bench up the way an allocation would.
        self.assertIn("open", self.backend.calls)
        self.assertEqual(self.backend.calls[-1], "on")
        self.assertIsNone(self.manager.get("tb_01").holder)

        status, payload = self.request("POST", "/testbed/tb_01/ppk2/on")
        self.assertEqual(status, 200, payload)
        status, payload = self.request("GET", "/testbed/tb_01/ppk2/status")
        self.assertEqual(status, 200, payload)
        self.assertTrue(payload["powered"])

        self.release()
        self.assertFalse(self.backend.powered)
        status, payload = self.request("GET", "/testbed/tb_01/ppk2/status")
        self.assertEqual(status, 409)
        self.assertEqual(payload["code"], "not_allocated")

    def test_a_renewal_does_not_claim_the_supply_again(self):
        self.lease()
        self.lease()
        self.assertEqual(self.backend.calls.count("open"), 1)


class TestPpk2MissingPyserialOverHttp(ServerTestCase):
    config_yaml = PPK2_CONFIG

    def test_capabilities_are_200_and_commands_are_501(self):
        with mock.patch.dict(sys.modules, {"serial": None}):
            status, payload = self.request(
                "GET", "/testbed/tb_01/ppk2/capabilities"
            )
            self.assertEqual(status, 200, payload)
            self.assertFalse(payload["supported"])
            self.assertIn("pyserial", payload["reason"])
            status, payload = self.request(
                "POST",
                "/allocate",
                {
                    "roles": [
                        {
                            "role": "dut",
                            "testbed_id": "tb_01",
                            "fixtures": ["ppk2"],
                        }
                    ]
                },
            )
        self.assertEqual(status, 501, payload)
        self.assertEqual(payload["code"], "ppk2_unsupported")


if __name__ == "__main__":
    unittest.main()
