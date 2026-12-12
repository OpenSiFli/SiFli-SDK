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
import os
import struct
import unittest

from _support import LabTestCase

from lab_agent.ppk2 import Ppk2Options
from lab_agent.ppk2 import Ppk2Service
from lab_agent.ppk2 import service as service_module
from test_ppk2_service import FakeBackend
from test_ppk2_service import SlowStopBackend
from test_server import ServerTestCase

PPK2_CONFIG = """
runner:
  name: test-runner
  host: 127.0.0.1
  port: 0
  console_poll: 0.01

testbed:
  - id: tb_01
    platform: sf32lb52-lcd_n16r8
    console:
      port: COM13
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
            runtime._ppk2_factory = lambda testbed: self.service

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
        from lab_agent.usb_host.base import ComPort
        from lab_agent.usb_host.base import UsbDevice
        from lab_agent.usb_host.errors import UsbHostPortForbidden
        from lab_agent.usb_host.service import UsbHostService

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
            runtime._usb_host_factory = lambda testbed: usb
        # The unallocated capabilities call builds the service before the PPK2
        # has resolved its port.
        self.assertEqual(
            self.request("GET", "/testbed/tb_01/usb/capabilities")[0], 200
        )
        self.allocate_ppk2()
        with self.assertRaises(UsbHostPortForbidden):
            usb.open_serial("k", "COM7")


if __name__ == "__main__":
    unittest.main()
