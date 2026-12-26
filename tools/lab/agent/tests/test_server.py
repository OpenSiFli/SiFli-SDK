# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Tests for the Lab Agent's HTTP control plane.

The server runs for real on an ephemeral port and is driven over HTTP, with only
the console and probe faked. That way routing, JSON encoding, status codes and
threading are the production code paths, not a mock of them.
"""

from __future__ import annotations

import base64
import json
import socket
import unittest
import urllib.error
import urllib.parse
import urllib.request

from _support import CONFIG_YAML
from _support import LabTestCase
from _support import serial_port_for_test

from lab.agent.server import LabAgentServer
from lab.agent.server import MAX_JSON_BODY_BYTES
from lab.agent.server import MAX_MEMORY_READ
from lab.agent.server import _redact_tokens
from lab.agent.usb_host.base import USB_HOST_FIXTURE
from lab.agent.usb_host.service import UsbHostService
from test_usb_host import CDC_DEVICE
from test_usb_host import FakeBackend
from test_usb_host import FakeSerialFactory


class ServerTestCase(LabTestCase):
    """Starts a real agent on a local port for each test."""

    #: Transcript the fake console replays.
    script = ""
    #: Transcript the fake instrument console replays, if the config has one.
    fixture_script = ""
    #: Transcript the fake named DUT console replays, if the config has one.
    named_script = ""
    #: Runner config the agent is built from; override for a different lab.
    config_yaml = CONFIG_YAML

    def setUp(self):
        super().setUp()
        self.manager = self.make_manager(
            self.config_yaml,
            script=self.script,
            chunk=1,
            fixture_script=self.fixture_script,
            named_script=self.named_script,
        )
        self.manager.config.settings.host = "127.0.0.1"
        self.manager.config.settings.port = 0  # let the OS choose
        self.server = LabAgentServer(self.manager)
        self.server.start_background()
        self.addCleanup(self.server.stop)
        self.base = self.server.url

    def request(self, method, path, body=None):
        """Return ``(status, payload)``; HTTP errors are decoded, not raised."""
        data = None
        if body is not None:
            data = json.dumps(body).encode("utf-8")
        request = urllib.request.Request(
            self.base + path, data=data, method=method
        )
        if data is not None:
            request.add_header("Content-Type", "application/json")
        try:
            with urllib.request.urlopen(request, timeout=10) as response:
                return response.status, json.loads(response.read() or b"{}")
        except urllib.error.HTTPError as error:
            return error.code, json.loads(error.read() or b"{}")

    def upload(self, testbed_id: str, payload: bytes):
        """POST a firmware package. The body is a tar, not JSON."""
        request = urllib.request.Request(
            f"{self.base}/testbed/{testbed_id}/firmware", data=payload, method="POST"
        )
        request.add_header("Content-Type", "application/octet-stream")
        try:
            with urllib.request.urlopen(request, timeout=10) as response:
                return response.status, json.loads(response.read() or b"{}")
        except urllib.error.HTTPError as error:
            return error.code, json.loads(error.read() or b"{}")

    def stage(self, testbed_id: str, platform: str = "sf32lb52-lcd_n16r8") -> str:
        """Upload a package and return the token that names it."""
        status, payload = self.upload(testbed_id, self.a_firmware_package(platform))
        self.assertEqual(status, 200, payload)
        return payload["token"]

    @staticmethod
    def board_of(payload, role: str = "dut") -> str:
        """The board one role got, out of an allocation response."""
        return payload["duts"][role]["testbed"]

    def allocate(self, **fields):
        """Allocate a single role named ``dut`` and return the response body.

        ``holder`` is a property of the allocation, not of a role, and is moved
        to where the protocol expects it.
        """
        holder = fields.pop("holder", None)
        body = {"role": "dut"}
        body.update(fields)
        request = {"roles": [body]}
        if holder is not None:
            request["holder"] = holder
        status, payload = self.request("POST", "/allocate", request)
        self.assertEqual(status, 200, payload)
        return payload


class TestHealth(ServerTestCase):
    def test_health_names_the_runner_and_its_testbed_count(self):
        status, payload = self.request("GET", "/health")
        self.assertEqual(status, 200)
        self.assertEqual(payload["status"], "ok")
        self.assertEqual(payload["runner"], "test-runner")
        self.assertEqual(payload["testbeds"], 2)

    def test_health_says_what_it_speaks_and_what_it_is_built_from(self):
        # A caller compares the first and records the second: only a protocol
        # mismatch is a refusal, because the agent is a long-running process and
        # is routinely older than the checkout driving it.
        from lab.runner.version import PROTOCOL

        status, payload = self.request("GET", "/health")
        self.assertEqual(status, 200)
        self.assertEqual(payload["protocol"], PROTOCOL)
        self.assertTrue(payload["revision"])


class TestTestbeds(ServerTestCase):
    def test_the_listing_exposes_fixtures_not_just_ids(self):
        status, payload = self.request("GET", "/testbeds")
        self.assertEqual(status, 200)
        by_id = {item["id"]: item for item in payload["testbeds"]}
        self.assertEqual(by_id["tb_01"]["platform"], "sf32lb52-lcd_n16r8")
        self.assertEqual(by_id["tb_01"]["fixtures"], ["spi_nor_flash:spi1", "i2c_sensor"])
        self.assertFalse(by_id["tb_01"]["busy"])

    def test_an_unknown_route_is_a_404(self):
        status, payload = self.request("GET", "/nope")
        self.assertEqual(status, 404)
        self.assertIn("error", payload)


class TestAllocation(ServerTestCase):
    def test_allocate_then_release_round_trips(self):
        status, payload = self.request(
            "POST",
            "/allocate",
            {
                "roles": [{"role": "dut", "fixtures": ["i2c_sensor"]}],
                "holder": "job-1",
            },
        )
        self.assertEqual(status, 200)
        self.assertEqual(self.board_of(payload), "tb_01")
        self.assertEqual(payload["holder"], "job-1")
        # A single-DUT allocation is a group of one, named after its testbed.
        self.assertEqual(payload["group"], "tb_01")
        self.assertEqual(payload["pair"], None)
        self.assertEqual(
            payload["duts"]["dut"]["platform"], "sf32lb52-lcd_n16r8"
        )
        self.assertEqual(payload["duts"]["dut"]["platforms"], ["sf32lb52-lcd_n16r8"])

        status, payload = self.request(
            "POST", "/release", {"group": "tb_01", "holder": "job-1"}
        )
        self.assertEqual(status, 200)
        self.assertTrue(payload["released"])
        self.assertEqual(payload["testbeds"], ["tb_01"])

        status, payload = self.request("GET", "/testbeds")
        self.assertFalse(payload["testbeds"][0]["busy"])

    def test_a_second_allocation_of_the_same_testbed_is_a_409(self):
        self.allocate(testbed_id="tb_01", holder="job-1")
        status, payload = self.request(
            "POST",
            "/allocate",
            {"roles": [{"role": "dut", "testbed_id": "tb_01"}], "holder": "job-2"},
        )
        self.assertEqual(status, 409)
        self.assertIn("job-1", payload["error"])

    def test_an_unsatisfiable_request_is_a_409_that_explains_itself(self):
        status, payload = self.request(
            "POST",
            "/allocate",
            {"roles": [{"role": "dut", "fixtures": ["i2c_sensor", "no_such_fixture"]}]},
        )
        self.assertEqual(status, 409)
        self.assertIn("no_such_fixture", payload["error"])

    def test_release_without_a_group_is_a_400(self):
        status, payload = self.request("POST", "/release", {})
        self.assertEqual(status, 400)
        self.assertIn("group", payload["error"])

    def test_release_of_an_unknown_group_is_an_error(self):
        status, payload = self.request("POST", "/release", {"group": "nope"})
        self.assertEqual(status, 409)
        self.assertIn("tb_01", payload["error"])

    def test_an_unknown_testbed_is_a_404(self):
        status, payload = self.request("POST", "/testbed/nope/reset")
        self.assertEqual(status, 404)
        self.assertIn("tb_01", payload["error"])


class TestConsoleOverHttp(ServerTestCase):
    script = "Hello world!\r\nmsh />"

    def test_open_read_write_close(self):
        status, payload = self.request("POST", "/testbed/tb_01/console/open")
        self.assertEqual(status, 200)
        self.assertTrue(payload["console_open"])

        # Reading from cursor 0 returns the transcript and the new cursor.
        status, payload = self.request(
            "GET", "/testbed/tb_01/console/read?cursor=0&timeout=2"
        )
        self.assertEqual(status, 200)
        self.assertIn("Hello world!", payload["data"])
        cursor = payload["cursor"]
        self.assertEqual(cursor, len("Hello world!\r\nmsh />"))

        # Reading again from the advanced cursor yields nothing new.
        status, payload = self.request(
            "GET", f"/testbed/tb_01/console/read?cursor={cursor}&timeout=0.2"
        )
        self.assertEqual(payload["data"], "")
        self.assertEqual(payload["cursor"], cursor)

        status, _ = self.request(
            "POST", "/testbed/tb_01/console/write", {"data": "unity_run lz4\r\n"}
        )
        self.assertEqual(status, 200)
        self.assertEqual(self.manager.transports["tb_01"].sent, "unity_run lz4\r\n")

        status, payload = self.request("POST", "/testbed/tb_01/console/close")
        self.assertFalse(payload["console_open"])
        self.assertEqual(self.manager.transports["tb_01"].closed, 1)

    def test_reading_without_opening_is_a_409(self):
        status, payload = self.request("GET", "/testbed/tb_01/console/read?cursor=0")
        self.assertEqual(status, 409)
        self.assertIn("not open", payload["error"])

    def test_a_non_integer_cursor_is_a_400(self):
        self.request("POST", "/testbed/tb_01/console/open")
        status, payload = self.request(
            "GET", "/testbed/tb_01/console/read?cursor=abc"
        )
        self.assertIn(status, (400, 500))
        self.assertIn("cursor", payload["error"])

    def test_a_negative_timeout_is_refused(self):
        self.request("POST", "/testbed/tb_01/console/open")
        status, payload = self.request(
            "GET", "/testbed/tb_01/console/read?cursor=0&timeout=-1"
        )
        self.assertEqual(status, 400)
        self.assertIn("timeout", payload["error"])

    def test_a_non_finite_timeout_is_refused(self):
        # `float("nan")` parses without error but compares false against every
        # bound, so a negative check alone lets it through to the console.
        self.request("POST", "/testbed/tb_01/console/open")
        for value in ("nan", "inf", "-inf"):
            status, payload = self.request(
                "GET", f"/testbed/tb_01/console/read?cursor=0&timeout={value}"
            )
            self.assertEqual(status, 400, value)
            self.assertIn("finite", payload["error"])

    def test_write_without_data_is_a_400(self):
        self.request("POST", "/testbed/tb_01/console/open")
        status, payload = self.request("POST", "/testbed/tb_01/console/write", {})
        self.assertEqual(status, 400)
        self.assertIn("data", payload["error"])


class TestInstrumentConsoleOverHttp(ServerTestCase):
    """The same console routes, addressed with ``stream=<fixture>``.

    An instrument is a second physical port on the testbed, so it is a second
    stream rather than a second testbed: one allocation, two consoles, and the
    default (``stream`` omitted) still means the DUT.
    """

    config_yaml = f"""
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
    """
    fixture_script = "msh />\r\n"

    def allocate_peer(self):
        return self.board_of(
            self.allocate(testbed_id="tb_peer", fixtures=["ble_peer"])
        )

    def test_the_instrument_stream_is_independent_of_the_dut_stream(self):
        testbed = self.allocate_peer()
        # Open the DUT console too, so "the instrument write never reached it"
        # is checked against a real, open transport rather than a missing one.
        self.request("POST", f"/testbed/{testbed}/console/open")

        status, payload = self.request(
            "POST", f"/testbed/{testbed}/console/open?stream=ble_peer"
        )
        self.assertEqual(status, 200)
        self.assertEqual(payload["stream"], "ble_peer")

        status, payload = self.request(
            "GET", f"/testbed/{testbed}/console/read?stream=ble_peer&cursor=0&timeout=2"
        )
        self.assertEqual(status, 200)
        self.assertIn("msh", payload["data"])

        status, _ = self.request(
            "POST", f"/testbed/{testbed}/console/write?stream=ble_peer", {"data": "diss help\r\n"}
        )
        self.assertEqual(status, 200)
        self.assertIn("diss help", self.manager.fixture_transports["ble_peer"].sent)
        # The DUT console was never written to.
        self.assertEqual(self.manager.transports["tb_peer"].sent, "")

        status, payload = self.request(
            "POST", f"/testbed/{testbed}/console/close?stream=ble_peer"
        )
        self.assertEqual(status, 200)
        self.assertFalse(payload["console_open"])
        self.assertEqual(self.manager.fixture_transports["ble_peer"].closed, 1)

    def test_an_instrument_the_allocation_did_not_ask_for_is_refused(self):
        testbed = self.board_of(self.allocate(testbed_id="tb_peer"))

        status, payload = self.request(
            "POST", f"/testbed/{testbed}/console/open?stream=ble_peer"
        )
        self.assertEqual(status, 409)
        self.assertIn("not requested", payload["error"])

    def test_an_empty_stream_name_is_a_400(self):
        self.allocate_peer()
        status, payload = self.request("POST", "/testbed/tb_peer/console/open?stream=")
        self.assertEqual(status, 400)
        self.assertIn("stream", payload["error"])

    def test_a_malformed_stream_name_is_a_400(self):
        # `parse_fixture_ref` raises BindingError for a name with no fixture
        # part. It used to fall through to a 500 and a server stack trace.
        self.allocate_peer()
        status, payload = self.request(
            "POST", "/testbed/tb_peer/console/open?stream=%3Apeer1"
        )
        self.assertEqual(status, 400)
        self.assertIn("not a fixture name", payload["error"])

    def test_a_malformed_fixture_in_an_allocation_is_a_400(self):
        # The unpinned path parses the request's fixtures during selection; a
        # bad spec there is the caller's mistake, not a lab failure.
        status, payload = self.request(
            "POST",
            "/allocate",
            {
                "roles": [
                    {
                        "role": "dut",
                        "platform": "sf32lb52-lcd_n16r8",
                        "fixtures": [":bogus"],
                    }
                ]
            },
        )
        self.assertEqual(status, 400)
        self.assertIn("bogus", payload["error"])

    def test_a_malformed_requested_fixture_reaches_open_as_a_400(self):
        status, _ = self.request(
            "POST",
            "/allocate",
            {"roles": [{"role": "dut", "testbed_id": "tb_peer", "fixtures": [":bogus"]}]},
        )
        self.assertEqual(status, 200)
        status, payload = self.request(
            "POST", "/testbed/tb_peer/console/open?stream=ble_peer"
        )
        self.assertEqual(status, 400)
        self.assertIn("bogus", payload["error"])


class TestNamedDutConsoleOverHttp(ServerTestCase):
    """The same console routes, addressed with ``stream=dut:<name>``.

    A named console is the board's own second UART -- not an instrument -- so it
    is opened without an allocation asking for a fixture, and ``/testbeds``
    advertises it for the SDK side to check before a build.
    """

    config_yaml = f"""
    runner:
      name: test-runner
      host: 127.0.0.1
      port: 0
      console_poll: 0.01

    testbed:
      - id: tb58
        platform: sf32lb58-lcd_n16r32n1_qspi
        console:
          port: {serial_port_for_test(6)}
        consoles:
          - {{name: lcpu, port: {serial_port_for_test(7)}}}
    """
    named_script = "rx: hello\r\n"

    def test_the_listing_advertises_the_named_consoles(self):
        status, payload = self.request("GET", "/testbeds")
        self.assertEqual(status, 200)
        testbed = payload["testbeds"][0]
        self.assertEqual(
            testbed["consoles"],
            [{"name": "lcpu", "port": serial_port_for_test(7), "baud": 1000000}],
        )

    def test_open_read_write_close_round_trips(self):
        status, payload = self.request(
            "POST", "/testbed/tb58/console/open?stream=dut:lcpu"
        )
        self.assertEqual(status, 200, payload)
        self.assertEqual(payload["stream"], "dut:lcpu")

        status, payload = self.request(
            "GET",
            "/testbed/tb58/console/read?stream=dut:lcpu&cursor=0&timeout=2",
        )
        self.assertEqual(status, 200)
        self.assertIn("rx: hello", payload["data"])

        status, _ = self.request(
            "POST",
            "/testbed/tb58/console/write?stream=dut:lcpu",
            {"data": "trigger\r\n"},
        )
        self.assertEqual(status, 200)
        transport = self.manager.named_transports[("tb58", "lcpu")]
        self.assertEqual(transport.sent, "trigger\r\n")
        # The main console was never opened, let alone written to.
        self.assertNotIn("tb58", self.manager.transports)

        status, payload = self.request(
            "POST", "/testbed/tb58/console/close?stream=dut:lcpu"
        )
        self.assertEqual(status, 200)
        self.assertFalse(payload["console_open"])
        self.assertEqual(transport.closed, 1)

    def test_an_undeclared_name_is_a_4xx_that_lists_the_known_ones(self):
        status, payload = self.request(
            "POST", "/testbed/tb58/console/open?stream=dut:acpu"
        )
        self.assertEqual(status, 409)
        self.assertIn("acpu", payload["error"])
        self.assertIn("lcpu", payload["error"])

    def test_an_empty_named_stream_is_a_400(self):
        status, payload = self.request(
            "POST", "/testbed/tb58/console/open?stream=dut:"
        )
        self.assertEqual(status, 400)
        self.assertIn("name", payload["error"])

    def test_reading_without_opening_the_named_console_is_a_409(self):
        status, payload = self.request(
            "GET", "/testbed/tb58/console/read?stream=dut:lcpu&cursor=0"
        )
        self.assertEqual(status, 409)
        self.assertIn("not open", payload["error"])


class TestPreparationOverHttp(ServerTestCase):
    def test_reset_reaches_the_probe(self):
        status, _ = self.request("POST", "/testbed/tb_01/reset")
        self.assertEqual(status, 200)
        self.assertEqual(len(self.manager.probes["tb_01"].resets), 1)

    def test_flash_needs_a_firmware_token(self):
        status, payload = self.request("POST", "/testbed/tb_01/flash", {})
        self.assertEqual(status, 400)
        self.assertIn("firmware", payload["error"])

    def test_prepare_flashes_the_uploaded_package_and_resets(self):
        token = self.stage("tb_01")

        status, _ = self.request("POST", "/testbed/tb_01/prepare", {"firmware": token})
        self.assertEqual(status, 200)

        flashed = self.manager.probes["tb_01"].flashed
        self.assertEqual(len(flashed), 1)
        # Where it was unpacked, not where it was built -- the two machines need
        # share nothing, so the directory the agent flashes from is its own.
        self.assertTrue(flashed[0].endswith(token), flashed[0])
        self.assertEqual(len(self.manager.probes["tb_01"].resets), 1)


class TestFirmwareUpload(ServerTestCase):
    """A package arrives over HTTP and is flashed from where it landed."""

    def test_a_package_is_staged_under_its_own_digest(self):
        payload = self.a_firmware_package()
        status, body = self.upload("tb_01", payload)

        self.assertEqual(status, 200, body)
        self.assertEqual(body["platform"], "sf32lb52-lcd_n16r8")
        self.assertEqual(body["board"], "sf32lb52-lcd_n16r8_hcpu")
        self.assertEqual(body["bytes"], len(payload))
        # Derived here, not accepted from the caller: it names the package.
        from lab.runner.firmware import digest

        self.assertEqual(body["token"], digest(payload))

    def test_the_same_package_twice_is_staged_once(self):
        # Two test cases sharing one firmware, or a re-run of the same build.
        first = self.stage("tb_01")
        second = self.stage("tb_01")
        self.assertEqual(first, second)

    def test_a_flash_by_token_flashes_the_unpacked_package(self):
        token = self.stage("tb_01")

        status, _ = self.request("POST", "/testbed/tb_01/flash", {"firmware": token})
        self.assertEqual(status, 200)
        self.assertEqual(len(self.manager.probes["tb_01"].flashed), 1)

    def test_a_token_nothing_was_sent_under_is_refused(self):
        # The whole reason the upload and the flash are separate calls. If the
        # agent flashed "whatever arrived last", a run that skipped its upload
        # would test the previous run's image and report green.
        status, payload = self.request(
            "POST", "/testbed/tb_01/flash", {"firmware": "0" * 64}
        )
        self.assertEqual(status, 400)
        self.assertIn("has been uploaded", payload["error"])
        self.assertEqual(self.manager.probes.get("tb_01"), None)

    def test_prepare_by_unknown_token_is_refused_before_anything_moves(self):
        status, payload = self.request(
            "POST", "/testbed/tb_01/prepare", {"firmware": "0" * 64}
        )
        self.assertEqual(status, 400)
        self.assertIn("has been uploaded", payload["error"])
        self.assertEqual(self.manager.probes.get("tb_01"), None)

    def test_a_package_for_another_board_is_refused(self):
        # A wrong-platform image flashes perfectly well, which is why this is
        # checked here: nothing later in the run would notice.
        status, payload = self.upload(
            "tb_01", self.a_firmware_package(platform="eh-lb563")
        )
        self.assertEqual(status, 400)
        self.assertIn("eh-lb563", payload["error"])
        self.assertIn("sf32lb52-lcd_n16r8", payload["error"])

    def test_a_body_that_is_not_a_package_is_refused(self):
        status, payload = self.upload("tb_01", b"this is not a tar at all")
        self.assertEqual(status, 400)
        self.assertIn("not a readable tar", payload["error"])

    def test_an_empty_body_is_refused(self):
        status, payload = self.upload("tb_01", b"")
        self.assertEqual(status, 400)
        self.assertIn("cannot be empty", payload["error"])

    def test_releasing_the_testbed_takes_its_firmware_with_it(self):
        # "Uploaded" must never come to mean "uploaded by the run before this
        # one": the next caller uploads its own, and the disk does not grow.
        self.allocate(testbed_id="tb_01")
        token = self.stage("tb_01")
        status, _ = self.request("POST", "/release", {"group": "tb_01"})
        self.assertEqual(status, 200)

        status, _ = self.request("POST", "/testbed/tb_01/flash", {"firmware": token})
        self.assertEqual(status, 400)


#: A lab with one board that has no probe: downloaded over UART, reset by hand.
MANUAL_CONFIG = f"""
runner:
  name: test-runner
  host: 127.0.0.1
  port: 0
  console_poll: 0.01

testbed:
  - id: tb_manual
    platform: sf32lb52-lcd_a128r16
    console: {{port: {serial_port_for_test(1)}}}
    flash: {{method: sftool}}
    reset: {{method: manual}}
"""


class TestResetModeOverHttp(ServerTestCase):
    """The probed lab: unchanged behaviour, now with the mode spelled out.

    The mode travels on the **allocation**, not on the later ``/reset`` call:
    the caller has to refuse an unusable harness before it flashes, and by the
    time ``/reset`` is reached the download is already done.
    """

    def test_the_allocation_carries_the_reset_mode(self):
        payload = self.allocate()
        self.assertEqual(payload["duts"]["dut"]["reset"], "jlink")

    def test_the_listing_reports_the_mode(self):
        status, payload = self.request("GET", "/testbeds")
        self.assertEqual(status, 200)
        self.assertEqual(payload["testbeds"][0]["reset"], "jlink")

    def test_reset_reports_that_it_reset(self):
        status, payload = self.request("POST", "/testbed/tb_01/reset")
        self.assertEqual(status, 200)
        self.assertEqual(payload["mode"], "jlink")
        self.assertTrue(payload["reset"])


class TestManualResetOverHttp(ServerTestCase):
    config_yaml = MANUAL_CONFIG

    def test_the_allocation_carries_the_reset_mode(self):
        payload = self.allocate()
        self.assertEqual(payload["duts"]["dut"]["reset"], "manual")

    def test_the_listing_reports_the_mode(self):
        status, payload = self.request("GET", "/testbeds")
        self.assertEqual(status, 200)
        self.assertEqual(payload["testbeds"][0]["reset"], "manual")

    def test_reset_reports_that_it_did_not_reset_anything(self):
        # `reset: true` here would be a confident wrong answer: nothing was
        # reset, and whether the operator presses the button is unknowable
        # from this side.
        status, payload = self.request("POST", "/testbed/tb_manual/reset")
        self.assertEqual(status, 200)
        self.assertEqual(payload["mode"], "manual")
        self.assertFalse(payload["reset"])
        self.assertEqual(self.manager.probes, {})


#: The same probe-less board, but the download boots it, so nobody has to be
#: standing by. The mode is the difference; the wiring is identical.
AUTO_CONFIG = f"""
runner:
  name: test-runner
  host: 127.0.0.1
  port: 0
  console_poll: 0.01

testbed:
  - id: tb_auto
    platform: sf32lb52-lcd_a128r16
    console: {{port: {serial_port_for_test(1)}}}
    flash: {{method: sftool}}
    reset: {{method: auto}}
"""


class TestAutoResetOverHttp(ServerTestCase):
    """``auto`` reaches the caller, and is not confused with a real reset."""

    config_yaml = AUTO_CONFIG

    def test_the_allocation_carries_the_reset_mode(self):
        payload = self.allocate()
        self.assertEqual(payload["duts"]["dut"]["reset"], "auto")

    def test_the_listing_reports_the_mode(self):
        status, payload = self.request("GET", "/testbeds")
        self.assertEqual(status, 200)
        self.assertEqual(payload["testbeds"][0]["reset"], "auto")

    def test_reset_reports_that_it_did_not_reset_anything(self):
        # The same confident wrong answer would be available here, and it is
        # the tempting one: `auto` is not `manual`, so the old test for it
        # (`mode != "manual"`) said the board had been reset when the call was
        # a deliberate no-op -- the boot was the download's, not ours.
        status, payload = self.request("POST", "/testbed/tb_auto/reset")
        self.assertEqual(status, 200)
        self.assertEqual(payload["mode"], "auto")
        self.assertFalse(payload["reset"])
        self.assertEqual(self.manager.probes, {})


class TestMemoryOverHttp(ServerTestCase):
    """A memory read is a probe operation on the lab's hardware.

    The probe is faked at the transport boundary, so what is under test is the
    route, the address parsing and the encoding the SDK-side suite decodes.
    """

    def probe_reads(self):
        """What the fake probe was asked to read; empty if it was never built."""
        probe = self.manager.probes.get("tb_01")
        return [] if probe is None else probe.memory_reads

    def test_a_read_round_trips_through_base64(self):
        status, payload = self.request(
            "GET", "/testbed/tb_01/memory?address=0x20000000&length=8"
        )
        self.assertEqual(status, 200, payload)
        self.assertEqual(payload["address"], 0x20000000)
        self.assertEqual(payload["length"], 8)
        # The fake returns address-dependent bytes; a shuffled answer would not
        # survive this.
        self.assertEqual(base64.b64decode(payload["data"]), bytes(range(8)))
        self.assertEqual(self.probe_reads(), [(0x20000000, 8)])

    def test_a_decimal_address_is_accepted_too(self):
        status, payload = self.request(
            "GET", "/testbed/tb_01/memory?address=536870912&length=1"
        )
        self.assertEqual(status, 200, payload)
        self.assertEqual(payload["address"], 0x20000000)

    def test_a_decimal_length_with_leading_zeros_is_accepted(self):
        # `int(x, 0)` rejects "0008"; the route promises decimal input.
        status, payload = self.request(
            "GET", "/testbed/tb_01/memory?address=0x20000000&length=0008"
        )
        self.assertEqual(status, 200, payload)
        self.assertEqual(payload["length"], 8)

    def test_a_decimal_address_with_leading_zeros_is_accepted(self):
        status, payload = self.request(
            "GET", "/testbed/tb_01/memory?address=0536870912&length=1"
        )
        self.assertEqual(status, 200, payload)
        self.assertEqual(payload["address"], 0x20000000)

    def test_a_missing_length_is_a_400(self):
        status, payload = self.request(
            "GET", "/testbed/tb_01/memory?address=0x20000000"
        )
        self.assertEqual(status, 400)
        self.assertIn("length", payload["error"])
        self.assertEqual(self.probe_reads(), [])

    def test_a_zero_length_is_a_400(self):
        status, payload = self.request(
            "GET", "/testbed/tb_01/memory?address=0&length=0"
        )
        self.assertEqual(status, 400)
        self.assertIn("length", payload["error"])

    def test_an_oversized_read_is_a_400(self):
        status, payload = self.request(
            "GET",
            f"/testbed/tb_01/memory?address=0&length={MAX_MEMORY_READ + 1}",
        )
        self.assertEqual(status, 400)
        self.assertIn(str(MAX_MEMORY_READ), payload["error"])

    def test_a_malformed_address_is_a_400(self):
        status, payload = self.request(
            "GET", "/testbed/tb_01/memory?address=nowhere&length=4"
        )
        self.assertEqual(status, 400)
        self.assertIn("address", payload["error"])


class TestMalformedRequests(ServerTestCase):
    def test_a_body_that_is_not_json_is_reported(self):
        request = urllib.request.Request(
            self.base + "/allocate", data=b"not json", method="POST"
        )
        try:
            with urllib.request.urlopen(request, timeout=10) as response:
                status = response.status
                payload = json.loads(response.read())
        except urllib.error.HTTPError as error:
            status = error.code
            payload = json.loads(error.read())
        self.assertEqual(status, 400)
        self.assertIn("JSON", payload["error"])

    def test_a_json_array_body_is_refused(self):
        status, payload = self.request("POST", "/allocate", [])
        self.assertEqual(status, 400)
        self.assertIn("JSON object", payload["error"])

    def test_get_on_a_post_only_route_is_a_405(self):
        status, payload = self.request("GET", "/allocate")
        self.assertEqual(status, 405)

    def raw_request(self, request: bytes):
        parsed = urllib.parse.urlparse(self.base)
        sock = socket.create_connection(
            (parsed.hostname, parsed.port), timeout=2.0
        )
        self.addCleanup(sock.close)
        sock.sendall(request)
        reader = sock.makefile("rb")
        status_line = reader.readline()
        headers = {}
        while True:
            line = reader.readline()
            if line in (b"\r\n", b"\n", b""):
                break
            name, _, value = line.decode("latin-1").partition(":")
            headers[name.strip().lower()] = value.strip()
        return sock, reader, status_line, headers

    def assert_connection_closed(self, reader, headers):
        length = int(headers.get("content-length", "0"))
        if length:
            reader.read(length)
        self.assertEqual(reader.read(1), b"")

    def test_a_malformed_content_length_closes_the_connection(self):
        _, reader, status_line, headers = self.raw_request(
            b"POST /allocate HTTP/1.1\r\n"
            b"Host: localhost\r\n"
            b"Content-Length: nonsense\r\n"
            b"\r\n"
        )
        self.assertTrue(
            status_line.startswith(b"HTTP/1.1 400"), status_line
        )
        self.assert_connection_closed(reader, headers)

    def test_a_malformed_firmware_content_length_closes_the_connection(self):
        _, reader, status_line, headers = self.raw_request(
            b"POST /testbed/tb_01/firmware HTTP/1.1\r\n"
            b"Host: localhost\r\n"
            b"Content-Length: nonsense\r\n"
            b"\r\n"
        )
        self.assertTrue(
            status_line.startswith(b"HTTP/1.1 400"), status_line
        )
        self.assert_connection_closed(reader, headers)

    def test_a_malformed_drained_content_length_closes_the_connection(self):
        _, reader, status_line, headers = self.raw_request(
            b"POST /testbed/tb_01/ppk2/off HTTP/1.1\r\n"
            b"Host: localhost\r\n"
            b"Content-Length: nonsense\r\n"
            b"\r\n"
        )
        self.assertTrue(
            status_line.startswith(b"HTTP/1.1 409"), status_line
        )
        self.assert_connection_closed(reader, headers)

    def test_an_oversized_drained_body_closes_without_reading_it(self):
        _, reader, status_line, headers = self.raw_request(
            b"POST /testbed/tb_01/ppk2/off HTTP/1.1\r\n"
            b"Host: localhost\r\n"
            + f"Content-Length: {MAX_JSON_BODY_BYTES + 1}\r\n".encode("ascii")
            + b"\r\n"
        )
        self.assertTrue(
            status_line.startswith(b"HTTP/1.1 409"), status_line
        )
        self.assert_connection_closed(reader, headers)

    def test_an_oversized_json_body_is_refused_and_closes(self):
        _, reader, status_line, headers = self.raw_request(
            b"POST /allocate HTTP/1.1\r\n"
            b"Host: localhost\r\n"
            + f"Content-Length: {MAX_JSON_BODY_BYTES + 1}\r\n".encode("ascii")
            + b"\r\n"
        )
        self.assertTrue(
            status_line.startswith(b"HTTP/1.1 400"), status_line
        )
        self.assert_connection_closed(reader, headers)

    def test_a_negative_drained_content_length_closes_the_connection(self):
        _, reader, status_line, headers = self.raw_request(
            b"POST /testbed/tb_01/ppk2/off HTTP/1.1\r\n"
            b"Host: localhost\r\n"
            b"Content-Length: -1\r\n"
            b"\r\n"
        )
        self.assertTrue(
            status_line.startswith(b"HTTP/1.1 409"), status_line
        )
        self.assert_connection_closed(reader, headers)


#: A lab whose board carries the USB host-observation capability.
USB_CONFIG = f"""
runner:
  name: test-runner
  host: 127.0.0.1
  port: 0
  console_poll: 0.01

testbed:
  - id: tb_usb
    platform: sf32lb52-lcd_n16r8
    console: {{port: {serial_port_for_test(13)}}}
    connections:
      - fixture: usb_host
"""


class UsbServerTestCase(ServerTestCase):
    """A real server over a fake USB backend.

    The fake is injected at the service factory seam, so routing, gating, JSON
    encoding and the error-to-status mapping are the production paths.
    """

    config_yaml = USB_CONFIG

    def setUp(self):
        super().setUp()
        self.serial_factory = FakeSerialFactory()
        self.backend = FakeBackend(devices=[CDC_DEVICE])
        self.usb_service = UsbHostService(
            self.backend,
            forbidden_ports=[serial_port_for_test(13)],
            serial_factory=self.serial_factory,
            cache_ttl=0,
        )
        for runtime in self.manager._runtimes.values():
            runtime.set_host_factory(
                USB_HOST_FIXTURE, lambda testbed: self.usb_service
            )
        self.addCleanup(self.usb_service.close_all)

    def allocate_usb(self):
        return self.board_of(
            self.allocate(testbed_id="tb_usb", fixtures=["usb_host"])
        )


class TestUsbCapabilitiesOverHttp(UsbServerTestCase):
    def test_capabilities_answer_without_an_allocation(self):
        status, payload = self.request(
            "GET", "/testbed/tb_usb/usb/capabilities"
        )
        self.assertEqual(status, 200, payload)
        self.assertTrue(payload["supported"])
        self.assertEqual(payload["platform"], "test")
        self.assertIn("devices", payload["features"])


class TestUsbGatingOverHttp(UsbServerTestCase):
    def test_devices_without_an_allocation_is_a_409(self):
        status, payload = self.request("GET", "/testbed/tb_usb/usb/devices")
        self.assertEqual(status, 409)
        self.assertEqual(payload["code"], "not_allocated")

    def test_devices_without_the_fixture_is_a_409(self):
        self.allocate(testbed_id="tb_usb")
        status, payload = self.request("GET", "/testbed/tb_usb/usb/devices")
        self.assertEqual(status, 409)
        self.assertEqual(payload["code"], "fixture_not_requested")

    def test_an_allocated_usb_case_sees_the_devices(self):
        testbed = self.allocate_usb()
        status, payload = self.request(
            "GET", f"/testbed/{testbed}/usb/devices"
        )
        self.assertEqual(status, 200, payload)
        self.assertEqual(payload["devices"][0]["key"], CDC_DEVICE.key)
        self.assertTrue(payload["captured_at"])


class TestUsbErrorBodies(UsbServerTestCase):
    """Every USB refusal carries ``code`` (and ``details``) for the client."""

    def test_a_missing_query_is_a_400_with_a_code(self):
        testbed = self.allocate_usb()
        status, payload = self.request(
            "GET", f"/testbed/{testbed}/usb/files?path=README.TXT"
        )
        self.assertEqual(status, 400)
        self.assertEqual(payload["code"], "bad_request")
        self.assertEqual(payload["details"], {})

    def test_a_wrong_method_is_a_405_with_a_code(self):
        testbed = self.allocate_usb()
        status, payload = self.request(
            "POST", f"/testbed/{testbed}/usb/devices"
        )
        self.assertEqual(status, 405)
        self.assertEqual(payload["code"], "method_not_allowed")

    def test_a_malformed_cursor_is_a_400_with_a_code(self):
        testbed = self.allocate_usb()
        status, payload = self.request(
            "POST",
            f"/testbed/{testbed}/usb/serial/open",
            {"device_key": CDC_DEVICE.key, "com_port": "COM12"},
        )
        self.assertEqual(status, 200, payload)
        token = payload["token"]
        status, payload = self.request(
            "GET",
            f"/testbed/{testbed}/usb/serial/{token}/read?cursor=abc",
        )
        self.assertEqual(status, 400)
        self.assertEqual(payload["code"], "bad_request")

    def test_a_serial_token_is_redacted_in_logs(self):
        path = "/testbed/tb/usb/serial/secret-token-123/read?cursor=0"
        redacted = _redact_tokens(path)
        self.assertNotIn("secret-token-123", redacted)
        self.assertIn("/usb/serial/<token:", redacted)


class TestUsbUndeclaredBinding(ServerTestCase):
    """An explicit allocation cannot conjure a capability the binding lacks."""

    def test_a_forced_allocation_cannot_use_an_undeclared_capability(self):
        status, _ = self.request(
            "POST",
            "/allocate",
            {
                "roles": [
                    {"role": "dut", "testbed_id": "tb_01", "fixtures": ["usb_host"]}
                ]
            },
        )
        self.assertEqual(status, 200)
        status, payload = self.request("GET", "/testbed/tb_01/usb/devices")
        self.assertEqual(status, 409)
        self.assertEqual(payload["code"], "fixture_not_requested")
        self.assertIn("binding", payload["error"])


class TestUsbWaitOverHttp(UsbServerTestCase):
    def test_a_match_returns_the_device(self):
        testbed = self.allocate_usb()
        status, payload = self.request(
            "POST",
            f"/testbed/{testbed}/usb/wait",
            {"match": {"serial": "2022123456"}, "timeout": 1.0},
        )
        self.assertEqual(status, 200, payload)
        self.assertEqual(payload["device"]["key"], CDC_DEVICE.key)

    def test_an_unknown_match_key_is_a_400(self):
        testbed = self.allocate_usb()
        status, payload = self.request(
            "POST",
            f"/testbed/{testbed}/usb/wait",
            {"match": {"serial_number": "x"}, "timeout": 0.1},
        )
        self.assertEqual(status, 400)
        self.assertEqual(payload["code"], "bad_match_key")
        self.assertIn("serial_number", payload["error"])


class TestUsbSerialOverHttp(UsbServerTestCase):
    def test_the_console_port_is_refused(self):
        testbed = self.allocate_usb()
        status, payload = self.request(
            "POST",
            f"/testbed/{testbed}/usb/serial/open",
            {"device_key": CDC_DEVICE.key, "com_port": serial_port_for_test(13)},
        )
        self.assertEqual(status, 409)
        self.assertEqual(payload["code"], "forbidden_port")

    def test_open_read_write_lines_close(self):
        testbed = self.allocate_usb()
        status, payload = self.request(
            "POST",
            f"/testbed/{testbed}/usb/serial/open",
            {
                "device_key": CDC_DEVICE.key,
                "com_port": "COM12",
                "baud": 921600,
                "dtr": True,
                "rts": False,
            },
        )
        self.assertEqual(status, 200, payload)
        token = payload["token"]
        self.assertEqual(payload["port"], "COM12")
        self.assertTrue(payload["dtr"])
        self.assertTrue(self.serial_factory.opened["COM12"].dtr)

        status, payload = self.request(
            "POST",
            f"/testbed/{testbed}/usb/serial/{token}/write",
            {"data_base64": base64.b64encode(b"ping").decode("ascii")},
        )
        self.assertEqual(status, 200, payload)
        self.assertEqual(payload["written"], 4)
        self.assertEqual(self.serial_factory.opened["COM12"].writes, [b"ping"])

        status, payload = self.request(
            "POST",
            f"/testbed/{testbed}/usb/serial/{token}/lines",
            {"dtr": False, "rts": True},
        )
        self.assertEqual(status, 200, payload)
        self.assertFalse(payload["dtr"])
        self.assertTrue(payload["rts"])

        status, payload = self.request(
            "GET",
            f"/testbed/{testbed}/usb/serial/{token}/read?cursor=0&timeout=0",
        )
        self.assertEqual(status, 200, payload)
        self.assertEqual(payload["cursor"], 0)
        self.assertFalse(payload["closed"])

        status, payload = self.request(
            "POST", f"/testbed/{testbed}/usb/serial/{token}/close"
        )
        self.assertEqual(status, 200, payload)
        self.assertTrue(payload["closed"])

        status, payload = self.request(
            "GET", f"/testbed/{testbed}/usb/serial/{token}/read?cursor=0"
        )
        self.assertEqual(status, 404)
        self.assertEqual(payload["code"], "token_not_found")

    def test_a_second_open_of_the_same_port_is_a_409(self):
        testbed = self.allocate_usb()
        body = {"device_key": CDC_DEVICE.key, "com_port": "COM12"}
        status, _ = self.request(
            "POST", f"/testbed/{testbed}/usb/serial/open", body
        )
        self.assertEqual(status, 200)
        status, payload = self.request(
            "POST", f"/testbed/{testbed}/usb/serial/open", body
        )
        self.assertEqual(status, 409)
        self.assertEqual(payload["code"], "port_busy")

    def test_release_closes_the_sessions_it_opened(self):
        testbed = self.allocate_usb()
        status, payload = self.request(
            "POST",
            f"/testbed/{testbed}/usb/serial/open",
            {"device_key": CDC_DEVICE.key, "com_port": "COM12"},
        )
        self.assertEqual(status, 200)
        token = payload["token"]

        status, _ = self.request(
            "POST", "/release", {"group": testbed}
        )
        self.assertEqual(status, 200)
        self.assertEqual(self.serial_factory.opened["COM12"].closed, 1)

        status, payload = self.request(
            "GET", f"/testbed/{testbed}/usb/serial/{token}/read?cursor=0"
        )
        self.assertEqual(status, 404)
        self.assertEqual(payload["code"], "token_not_found")

    def test_an_unknown_token_is_a_404(self):
        testbed = self.allocate_usb()
        status, payload = self.request(
            "GET", f"/testbed/{testbed}/usb/serial/nope/read?cursor=0"
        )
        self.assertEqual(status, 404)
        self.assertEqual(payload["code"], "token_not_found")


class TestUsbUnsupportedOverHttp(ServerTestCase):
    """``backend: null`` -- capabilities says no, every other route is a 501."""

    config_yaml = f"""
    runner:
      name: test-runner
      host: 127.0.0.1
      port: 0
      console_poll: 0.01

    testbed:
      - id: tb_null
        platform: sf32lb52-lcd_n16r8
        console: {{port: {serial_port_for_test(13)}}}
        connections:
          - fixture: usb_host
            usb: {{backend: null}}
    """

    def test_capabilities_are_a_200_with_supported_false(self):
        status, payload = self.request(
            "GET", "/testbed/tb_null/usb/capabilities"
        )
        self.assertEqual(status, 200)
        self.assertFalse(payload["supported"])
        self.assertTrue(payload["reason"])

    def test_any_other_route_is_a_501(self):
        status, _ = self.request(
            "POST",
            "/allocate",
            {
                "roles": [
                    {"role": "dut", "testbed_id": "tb_null", "fixtures": ["usb_host"]}
                ]
            },
        )
        self.assertEqual(status, 200)
        status, payload = self.request(
            "GET", "/testbed/tb_null/usb/devices"
        )
        self.assertEqual(status, 501)
        self.assertEqual(payload["code"], "usb_host_unsupported")


PAIRED_CONFIG = f"""
runner:
  name: test-runner
  host: 127.0.0.1
  port: 0
  console_poll: 0.01

testbed:
  - id: tb_52d
    platform: sf32lb52-lcd_52d
    console:
      port: {serial_port_for_test(13)}
  - id: tb_a128
    platform: sf32lb52-lcd_a128r16
    console:
      port: {serial_port_for_test(14)}

pairs:
  - id: i2c_pair_01
    members: [tb_52d, tb_a128]
    link: {{bus: i2c}}
"""


class TestGroupAllocationOverHttp(ServerTestCase):
    """A paired allocation and its release, over the real HTTP surface."""

    config_yaml = PAIRED_CONFIG

    def allocate_pair(self, holder="job-1"):
        return self.request(
            "POST",
            "/allocate",
            {
                "roles": [
                    {"role": "master", "platform": "sf32lb52-lcd_52d"},
                    {"role": "slave", "platform": "sf32lb52-lcd_a128r16"},
                ],
                "holder": holder,
            },
        )

    def test_the_answer_is_keyed_by_the_roles_that_were_asked_for(self):
        status, payload = self.allocate_pair()

        self.assertEqual(status, 200, payload)
        self.assertEqual(payload["group"], "i2c_pair_01")
        self.assertEqual(payload["pair"], "i2c_pair_01")
        self.assertEqual(payload["holder"], "job-1")
        self.assertEqual(
            payload["duts"]["master"],
            {
                "testbed": "tb_52d",
                "platform": "sf32lb52-lcd_52d",
                "platforms": ["sf32lb52-lcd_52d"],
                "reset": "jlink",
            },
        )
        self.assertEqual(payload["duts"]["slave"]["testbed"], "tb_a128")
        from lab.runner.version import PROTOCOL

        self.assertEqual(payload["protocol"], PROTOCOL)

    def test_one_release_frees_the_whole_group(self):
        self.allocate_pair()

        status, payload = self.request(
            "POST", "/release", {"group": "i2c_pair_01", "holder": "job-1"}
        )

        self.assertEqual(status, 200, payload)
        self.assertEqual(sorted(payload["testbeds"]), ["tb_52d", "tb_a128"])
        status, listed = self.request("GET", "/testbeds")
        self.assertFalse(any(item["busy"] for item in listed["testbeds"]))

    def test_one_busy_member_is_a_409_that_names_the_role(self):
        # The free member must not be claimed on the way to that refusal.
        self.allocate(testbed_id="tb_a128", holder="other")

        status, payload = self.allocate_pair()

        self.assertEqual(status, 409)
        message = payload["error"]
        self.assertIn('role "slave"', message)
        self.assertIn("tb_a128", message)
        self.assertIn("other", message)
        status, listed = self.request("GET", "/testbeds")
        by_id = {item["id"]: item for item in listed["testbeds"]}
        self.assertFalse(by_id["tb_52d"]["busy"])

    def test_an_unknown_pair_is_a_409_that_lists_the_known_ones(self):
        status, payload = self.request(
            "POST",
            "/allocate",
            {
                "roles": [
                    {"role": "master", "platform": "sf32lb52-lcd_52d"},
                    {"role": "slave", "platform": "sf32lb52-lcd_a128r16"},
                ],
                "pair": "nope",
            },
        )

        self.assertEqual(status, 409)
        self.assertIn("i2c_pair_01", payload["error"])


if __name__ == "__main__":
    unittest.main()
