# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Tests for the logic-analyzer service, options and testbed wiring.

The backend is a fake that produces the same artifacts a sigrok capture does,
so the token/state machine, completeness of the artifact map, decoder merging
and the allocation gate are the real implementation.
"""

from __future__ import annotations

import os
import unittest

from _support import LabTestCase
from _support import allocate_one
from _support import serial_port_for_test

from lab.agent.config import ConfigError
from lab.instruments.logic_analyzer import ArmRequest
from lab.instruments.logic_analyzer import LogicAnalyzerBadRequest
from lab.instruments.logic_analyzer import LogicAnalyzerBusy
from lab.instruments.logic_analyzer import LogicAnalyzerCapability
from lab.instruments.logic_analyzer import LogicAnalyzerCaptureFailed
from lab.instruments.logic_analyzer import LogicAnalyzerDecoderError
from lab.instruments.logic_analyzer import LogicAnalyzerFixtureNotRequested
from lab.instruments.logic_analyzer import LogicAnalyzerNotAllocated
from lab.instruments.logic_analyzer import LogicAnalyzerService
from lab.instruments.logic_analyzer import LogicAnalyzerTimeout
from lab.instruments.logic_analyzer import LogicAnalyzerTokenNotFound
from lab.instruments.logic_analyzer import LogicAnalyzerUnavailable
from lab.instruments.logic_analyzer import LogicAnalyzerUnsupported
from lab.instruments.logic_analyzer import UnsupportedLogicAnalyzer
from lab.instruments.logic_analyzer import create_service
from lab.instruments.logic_analyzer import parse_la_options
from lab.instruments.logic_analyzer.base import LA_FIXTURE

LA_CONFIG = f"""
runner:
  name: test-runner
  host: 127.0.0.1
  port: 0
  console_poll: 0.01

testbed:
  - id: tb_la
    platform: sf32lb52-lcd_n16r8
    console:
      port: {serial_port_for_test(13)}
    connections:
      - fixture: logic_analyzer
        la:
          driver: kingst-la2016
          conn: null
          channels:
            D0: USB_DP
            D1: USB_DM
          samplerate: 48000000
          trigger: null
          sigrok_cli: null
          firmware_dir: null
          allow_kingstvis: false
          retention_days: 7
"""

OPTIONS = parse_la_options(
    {
        "driver": "kingst-la2016",
        "channels": {"D0": "USB_DP", "D1": "USB_DM"},
        "samplerate": 48_000_000,
    }
)


class FakeLaBackend:
    name = "fake"
    supported = True

    def __init__(
        self,
        *,
        polls_running: int = 1,
        exit_code: int = 0,
        channels=("D0", "D1"),
        trigger_modes=("edge", "level"),
        kingstvis: bool = False,
        decode_error: bool = False,
        derive_error: bool = False,
    ) -> None:
        self.polls_running = polls_running
        self.exit_code = exit_code
        self.channels = list(channels)
        self.trigger_modes = list(trigger_modes)
        self.kingstvis = kingstvis
        self.decode_error = decode_error
        self.derive_error = derive_error
        self.polls = 0
        self.starts = []
        self.stops = 0
        self.closes = 0
        self.directories = []

    def capabilities(self):
        return {
            "supported": True,
            "reason": None,
            "driver": "fake",
            "devices": [{"driver": "fake", "conn": "1.2", "description": "Fake LA"}],
            "firmware": {"ok": True, "search_paths": [], "files": []},
            "channels": list(self.channels),
            "max_samplerate": 200_000_000,
            "trigger_modes": list(self.trigger_modes),
            "kingstvis_running": self.kingstvis,
        }

    def start(self, request: ArmRequest, directory: str):
        self.starts.append(request)
        self.directories.append(directory)
        os.makedirs(directory, exist_ok=True)
        files = {
            "capture.sr": b"SRDATA",
            "capture.vcd": b"$date\n",
            "capture.npz": b"NPZ",
        }
        for name, data in files.items():
            with open(os.path.join(directory, name), "wb") as handle:
                handle.write(data)
        return {"directory": directory, "request": request}

    def poll(self, handle):
        self.polls += 1
        if self.polls <= self.polls_running:
            return None
        return self.exit_code

    def stop(self, handle):
        self.stops += 1

    def derive(self, handle):
        if self.derive_error:
            raise RuntimeError("the capture could not be derived")
        return {
            "summary": {
                "samplerate": handle["request"].samplerate,
                "samples": 4800,
                "duration_s": 0.1,
                "trigger_armed": bool(handle["request"].trigger),
                "channels": {"D0": {"edges": 12}, "D1": {"edges": 0}},
            },
            "artifacts": {
                "sr": "capture.sr",
                "vcd": "capture.vcd",
                "npz": "capture.npz",
            },
        }

    def decode(self, handle, stack):
        if self.decode_error:
            raise RuntimeError("sigrok-cli rejected the stack")
        annotations = {}
        decode_files = {}
        for decoder in stack:
            annotations[decoder.id] = {
                "total": 2,
                "items": [
                    {"start_s": 0.0, "end_s": 0.1, "text": "one"},
                    {"start_s": 0.1, "end_s": 0.2, "text": "two"},
                ],
            }
            name = f"decode-{decoder.id}.txt"
            path = os.path.join(handle["directory"], name)
            with open(path, "wb") as output:
                output.write(b"one\n")
            decode_files[decoder.id] = name
        return {
            "annotations": annotations,
            "artifacts": {"decode": decode_files},
        }

    def close(self, handle):
        self.closes += 1


class ServiceTestCase(LabTestCase):
    def make_service(self, backend=None, options=OPTIONS, testbed_id="tb_la"):
        service = LogicAnalyzerService(
            backend or FakeLaBackend(),
            options,
            testbed_id=testbed_id,
            artifact_dir=os.path.join(self.root, "artifacts"),
        )
        self.addCleanup(service.shutdown)
        return service

    def arm(self, service, **overrides):
        body = {
            "channels": ["D0", "D1"],
            "samplerate": 1000,
            "time_s": 0.5,
        }
        body.update(overrides)
        return service.arm(body)


class TestOptions(LabTestCase):
    def test_a_valid_block_is_parsed(self):
        config = self.make_config(LA_CONFIG)
        connection = config.testbeds[0].connections[0]
        self.assertEqual(connection.fixture.name, "logic_analyzer")
        options = parse_la_options(connection.options["la"])
        self.assertEqual(options.driver, "kingst-la2016")
        self.assertEqual(dict(options.channels), {"D0": "USB_DP", "D1": "USB_DM"})
        self.assertEqual(options.samplerate, 48_000_000)

    def test_unknown_keys_are_refused(self):
        with self.assertRaises(ConfigError):
            self.make_config(LA_CONFIG.replace("conn: null", "conn: null\n          baud: 1"))

    def test_channel_names_and_trigger_modes_are_checked(self):
        bad = [
            LA_CONFIG.replace("D0: USB_DP", "1CH: USB_DP"),
            LA_CONFIG.replace("trigger: null", "trigger: {D0: maybe}"),
            LA_CONFIG.replace("samplerate: 48000000", "samplerate: 0"),
        ]
        for text in bad:
            with self.subTest():
                with self.assertRaises(ConfigError):
                    self.make_config(text)

    def test_the_block_belongs_on_the_logic_analyzer_connection(self):
        wrong = f"""
testbed:
  - id: tb_la
    platform: sf32lb52-lcd_n16r8
    console:
      port: {serial_port_for_test(13)}
    connections:
      - fixture: usb_host
        la:
          driver: kingst-la2016
"""
        with self.assertRaises(ConfigError):
            self.make_config(wrong)

    def test_the_block_does_not_belong_on_the_testbed(self):
        wrong = f"""
testbed:
  - id: tb_la
    platform: sf32lb52-lcd_n16r8
    console:
      port: {serial_port_for_test(13)}
    la:
      driver: kingst-la2016
"""
        with self.assertRaises(ConfigError):
            self.make_config(wrong)


class TestService(ServiceTestCase):
    def test_arm_reports_expected_samples_and_samplerate(self):
        service = self.make_service()
        payload = self.arm(service, time_s=0.25)
        self.assertTrue(payload["token"])
        self.assertEqual(payload["expected_samples"], 250)
        self.assertEqual(payload["samplerate"], 1000)

    def test_capabilities_carry_the_binding_wiring(self):
        # The runner labels an exported waveform from this map: only the
        # binding knows that CH0 is the USB D+ line.
        payload = self.make_service().capabilities()
        self.assertEqual(
            payload["wiring"], {"D0": "USB_DP", "D1": "USB_DM"}
        )

    def test_an_unwired_testbed_has_no_wiring(self):
        service = LogicAnalyzerService(
            UnsupportedLogicAnalyzer("not wired"), None, testbed_id="tb"
        )
        self.assertNotIn("wiring", service.capabilities())

    def test_a_second_arm_is_busy(self):
        service = self.make_service(FakeLaBackend(polls_running=1000))
        self.arm(service)
        with self.assertRaises(LogicAnalyzerBusy):
            self.arm(service)

    def test_unknown_channels_and_trigger_modes_are_capabilities(self):
        service = self.make_service()
        with self.assertRaises(LogicAnalyzerCapability):
            self.arm(service, channels=["D7"])
        service = self.make_service(
            FakeLaBackend(trigger_modes=("edge",))
        )
        with self.assertRaises(LogicAnalyzerCapability):
            self.arm(service, trigger={"D0": "low"})

    def test_kingstvis_is_refused_unless_allowed(self):
        service = self.make_service(FakeLaBackend(kingstvis=True))
        with self.assertRaises(LogicAnalyzerBusy):
            self.arm(service)

    def test_wait_derives_the_summary_and_artifacts(self):
        backend = FakeLaBackend(polls_running=1)
        service = self.make_service(backend)
        token = self.arm(service)["token"]
        result = service.wait(token, timeout=5.0)
        self.assertEqual(result["state"], "done")
        self.assertEqual(result["summary"]["samples"], 4800)
        self.assertEqual(result["artifacts"]["sr"], "capture.sr")
        raw = service.read_artifact(token, "sr", 0, 3)["data"]
        self.assertEqual(raw, b"SRD")

    def test_armed_decoders_run_after_the_capture(self):
        service = self.make_service()
        token = self.arm(service, decode=[{"id": "usb_packet"}])["token"]
        result = service.wait(token, timeout=5.0)
        self.assertEqual(result["annotations"]["usb_packet"]["total"], 2)
        self.assertEqual(
            result["artifacts"]["decode"]["usb_packet"],
            "decode-usb_packet.txt",
        )
        decoded = service.read_artifact(token, "usb_packet", 0, 3)["data"]
        self.assertEqual(decoded, b"one")

    def test_a_timeout_stops_the_capture_and_keeps_partial_artifacts(self):
        backend = FakeLaBackend(polls_running=1000)
        service = self.make_service(backend)
        token = self.arm(service)["token"]
        with self.assertRaises(LogicAnalyzerTimeout) as caught:
            service.wait(token, timeout=0.01)
        self.assertEqual(caught.exception.details["state"], "timed_out")
        self.assertEqual(backend.stops, 1)
        self.assertIn("sr", caught.exception.details["artifacts"])

    def test_stop_ends_a_running_capture(self):
        backend = FakeLaBackend(polls_running=1000)
        service = self.make_service(backend)
        token = self.arm(service)["token"]
        result = service.stop(token)
        self.assertEqual(result["state"], "stopped")
        self.assertEqual(backend.stops, 1)

    def test_a_timeout_with_a_failed_derive_is_still_a_timeout(self):
        backend = FakeLaBackend(polls_running=1000, derive_error=True)
        service = self.make_service(backend)
        token = self.arm(service)["token"]
        with self.assertRaises(LogicAnalyzerTimeout) as caught:
            service.wait(token, timeout=0.01)
        self.assertEqual(caught.exception.details["state"], "timed_out")
        self.assertIn(
            "derive_error", caught.exception.details["details"]
        )

    def test_a_stopped_capture_keeps_its_state_when_derive_fails(self):
        backend = FakeLaBackend(polls_running=1000, derive_error=True)
        service = self.make_service(backend)
        token = self.arm(service)["token"]
        result = service.stop(token)
        self.assertEqual(result["state"], "stopped")
        self.assertIn("derive_error", result["details"])

    def test_a_nonzero_exit_fails_even_when_derive_succeeds(self):
        backend = FakeLaBackend(polls_running=1, exit_code=1)
        service = self.make_service(backend)
        token = self.arm(service)["token"]
        with self.assertRaises(LogicAnalyzerCaptureFailed) as caught:
            service.wait(token, timeout=5.0)
        self.assertIn("exited with 1", str(caught.exception))
        self.assertEqual(
            caught.exception.details["summary"]["samples"], 4800
        )
        self.assertIn("sr", caught.exception.details["artifacts"])

    def test_decode_after_done_and_decoder_errors(self):
        service = self.make_service()
        token = self.arm(service)["token"]
        service.wait(token, timeout=5.0)
        result = service.decode(token, [{"id": "usb_request"}])
        self.assertEqual(result["annotations"]["usb_request"]["total"], 2)

        backend = FakeLaBackend(decode_error=True)
        service = self.make_service(backend)
        token = self.arm(service)["token"]
        service.wait(token, timeout=5.0)
        with self.assertRaises(LogicAnalyzerDecoderError):
            service.decode(token, [{"id": "bad"}])

    def test_close_and_released_tokens_are_404(self):
        service = self.make_service()
        token = self.arm(service)["token"]
        service.wait(token, timeout=5.0)
        service.close_capture(token)
        with self.assertRaises(LogicAnalyzerTokenNotFound):
            service.wait(token, timeout=0.1)
        with self.assertRaises(LogicAnalyzerTokenNotFound):
            service.stop(token)

    def test_close_all_stops_a_running_capture(self):
        backend = FakeLaBackend(polls_running=1000)
        service = self.make_service(backend)
        self.arm(service)
        service.close_all()
        self.assertEqual(backend.stops, 1)

    def test_a_testbed_without_the_connection_is_unsupported(self):
        from lab.runner.binding import parse_binding

        testbed = parse_binding(
            {
                "testbed": [
                    {
                        "id": "tb_la",
                        "platform": "sf32lb52-lcd_n16r8",
                        "console": {"port": "COM13"},
                    }
                ]
            }
        )[0]
        service = create_service(testbed)
        self.assertFalse(service.capabilities()["supported"])
        with self.assertRaises(LogicAnalyzerUnsupported):
            self.arm(service)

    def test_the_null_backend_reports_unsupported(self):
        service = self.make_service(UnsupportedLogicAnalyzer("no sigrok"))
        self.assertFalse(service.capabilities()["supported"])
        with self.assertRaises(LogicAnalyzerUnsupported) as caught:
            self.arm(service)
        self.assertEqual(caught.exception.status, 501)
        self.assertEqual(caught.exception.code, "unsupported")

    def test_arm_rejects_nonfinite_bool_time_and_uncollected_trigger_channel(self):
        service = self.make_service()
        for bad_time in (True, False, float("nan"), float("inf"), float("-inf")):
            with self.subTest(time_s=bad_time):
                with self.assertRaises(LogicAnalyzerBadRequest):
                    service.arm(
                        {"channels": ["D0"], "samplerate": 1000, "time_s": bad_time}
                    )
        with self.assertRaises(LogicAnalyzerBadRequest):
            service.arm(
                {
                    "channels": ["D0"],
                    "samplerate": 1000,
                    "time_s": 0.1,
                    "trigger": {"D1": "rising"},
                }
            )
        # No leaked running session after rejected arm requests.
        armed = self.arm(service)
        self.assertIn("token", armed)

    def test_arm_cleans_up_directory_when_start_fails(self):
        backend = FakeLaBackend()

        def fail_start(request, directory):
            raise LogicAnalyzerCaptureFailed("spawn failed")

        backend.start = fail_start
        service = self.make_service(backend)
        with self.assertRaises(LogicAnalyzerCaptureFailed):
            self.arm(service)
        la_dir = os.path.join(self.root, "artifacts", "la", "tb_la")
        remaining = os.listdir(la_dir) if os.path.isdir(la_dir) else []
        self.assertEqual(remaining, [])

    def test_stop_and_close_survive_backend_stop_errors(self):
        backend = FakeLaBackend(polls_running=1000)

        def fail_stop(handle):
            raise OSError("cannot terminate")

        backend.stop = fail_stop
        service = self.make_service(backend)
        token = self.arm(service)["token"]
        result = service.stop(token)
        self.assertEqual(result["state"], "stopped")
        self.assertIn("stop_error", result["details"])
        # Subsequent arm must not be stuck behind a running session.
        token2 = self.arm(service)["token"]
        service.close_capture(token2)
        self.assertEqual(backend.closes, 1)

    def test_repeated_decode_merges_artifacts_and_resolves_by_filename(self):
        backend = FakeLaBackend()

        def fake_decode(handle, stack):
            annotations = {}
            decode_files = {}
            for dec in stack:
                fname = f"decode-{dec.id}.txt"
                with open(
                    os.path.join(handle["directory"], fname), "wb"
                ) as out:
                    out.write(f"decoded {dec.id}\n".encode("utf-8"))
                decode_files[dec.id] = fname
                annotations[dec.id] = {"total": 1, "items": [{"text": dec.id}]}
            return {"annotations": annotations, "artifacts": {"decode": decode_files}}

        backend.decode = fake_decode
        service = self.make_service(backend)
        token = self.arm(service)["token"]
        service.wait(token, timeout=5.0)
        service.decode(token, [{"id": "uart"}])
        result = service.decode(token, [{"id": "spi"}])
        self.assertEqual(
            result["artifacts"]["decode"],
            {"uart": "decode-uart.txt", "spi": "decode-spi.txt"},
        )
        by_id = service.read_artifact(token, "uart")
        by_filename = service.read_artifact(token, "decode-uart.txt")
        self.assertEqual(by_id["data"], b"decoded uart\n")
        self.assertEqual(by_filename["data"], b"decoded uart\n")

    def test_decode_rejects_bad_decoder_ids_and_option_separators(self):
        service = self.make_service()
        token = self.arm(service)["token"]
        service.wait(token, timeout=5.0)
        for bad_stack in (
            [],
            [{"id": "   "}],
            [{"id": "uart\n"}],
            [{"id": "../evil"}],
            [{"id": "a:b"}],
            [{"id": "uart", "options": {"a:b": "1"}}],
            [{"id": "uart", "options": {"a=b": "1"}}],
            [{"id": "uart", "options": {"baud": "115200:extra=1"}}],
        ):
            with self.subTest(stack=bad_stack):
                with self.assertRaises(LogicAnalyzerBadRequest):
                    service.decode(token, bad_stack)

    def test_read_artifact_validates_offset_type_and_empty_file_bounds(self):
        backend = FakeLaBackend()
        service = self.make_service(backend)
        token = self.arm(service)["token"]
        service.wait(token, timeout=5.0)
        empty_path = os.path.join(
            service._sessions[token].directory, "empty.bin"
        )
        with open(empty_path, "wb"):
            pass
        service._sessions[token].artifacts["empty"] = "empty.bin"
        self.assertEqual(service.read_artifact(token, "empty", offset=0)["data"], b"")
        with self.assertRaises(LogicAnalyzerBadRequest):
            service.read_artifact(token, "empty", offset=1)
        with self.assertRaises(LogicAnalyzerBadRequest):
            service.read_artifact(token, "empty", offset="0")  # type: ignore[arg-type]
        with self.assertRaises(LogicAnalyzerBadRequest):
            service.read_artifact(token, "empty", offset=True)  # type: ignore[arg-type]

    def test_small_time_s_expected_samples_is_at_least_one(self):
        service = self.make_service()
        armed = service.arm(
            {"channels": ["D0"], "samplerate": 1000, "time_s": 1e-9}
        )
        self.assertEqual(armed["expected_samples"], 1)

    def test_error_messages_do_not_leak_token(self):
        backend = FakeLaBackend(polls_running=1000)
        service = self.make_service(backend)
        token = self.arm(service)["token"]
        with self.assertRaises(LogicAnalyzerBadRequest) as running_err:
            service.read_artifact(token, "sr")
        self.assertNotIn(token, str(running_err.exception))
        with self.assertRaises(LogicAnalyzerTimeout) as timeout_err:
            service.wait(token, timeout=0.01)
        self.assertNotIn(token, str(timeout_err.exception))
        with self.assertRaises(LogicAnalyzerBadRequest) as missing_err:
            service.read_artifact(token, "no_such_artifact")
        self.assertNotIn(token, str(missing_err.exception))
        service.close_capture(token)
        with self.assertRaises(LogicAnalyzerTokenNotFound) as not_found_err:
            service.wait(token, timeout=0.01)
        self.assertNotIn(token, str(not_found_err.exception))

    def test_arm_raises_503_when_supported_backend_is_unavailable(self):
        backend = FakeLaBackend()
        backend.capabilities = lambda: {"supported": False, "reason": "cable unplugged"}
        service = self.make_service(backend)
        with self.assertRaises(LogicAnalyzerUnavailable) as caught:
            self.arm(service)
        self.assertEqual(caught.exception.status, 503)
        self.assertEqual(caught.exception.code, "unavailable")

    def test_capabilities_uses_cache_while_capture_is_running(self):
        backend = FakeLaBackend(polls_running=1000)
        probes = 0
        cached = backend.capabilities()

        def counting_caps():
            nonlocal probes
            probes += 1
            return dict(cached)

        backend.capabilities = counting_caps
        backend.cached_capabilities = lambda: dict(cached)
        service = self.make_service(backend)
        token = self.arm(service)["token"]
        probes_after_arm = probes
        payload = service.capabilities()
        self.assertTrue(payload["supported"])
        self.assertEqual(probes, probes_after_arm)
        service.close_capture(token)

    def test_write_meta_error_is_recorded_in_details(self):
        service = self.make_service()
        service._write_meta = lambda session: (_ for _ in ()).throw(
            OSError("disk full")
        )
        token = self.arm(service)["token"]
        result = service.wait(token, timeout=5.0)
        self.assertEqual(result["state"], "done")
        self.assertIn("disk full", result["details"]["meta_error"])


class TestRuntimeWiring(LabTestCase):
    def setUp(self):
        super().setUp()
        from lab.agent.testbed import LabManager

        self.backend = FakeLaBackend()
        self.config = self.make_config(LA_CONFIG)
        self.manager = LabManager(
            self.config,
            sdk_root=self.root,
            host_factories={
                LA_FIXTURE: lambda testbed: LogicAnalyzerService(
                    self.backend,
                    OPTIONS,
                    testbed_id=testbed.id,
                    artifact_dir=os.path.join(self.root, "artifacts"),
                )
            },
        )
        self.addCleanup(self.manager.shutdown)

    def test_capabilities_are_ungated_but_arm_needs_the_allocation(self):
        runtime = self.manager.get("tb_la")
        self.assertTrue(runtime.host_capabilities(LA_FIXTURE)["supported"])
        with self.assertRaises(LogicAnalyzerNotAllocated):
            runtime.host_for_request(LA_FIXTURE)

    def test_allocation_and_fixture_gate_the_analyzer(self):
        allocate_one(
            self.manager,
            role={"platform": "sf32lb52-lcd_n16r8", "fixtures": ["logic_analyzer"]},
        )
        runtime = self.manager.get("tb_la")
        self.assertTrue(
            runtime.host_for_request(LA_FIXTURE).capabilities()["supported"]
        )
        self.manager.release("tb_la")

        allocate_one(self.manager, role={"platform": "sf32lb52-lcd_n16r8"})
        with self.assertRaises(LogicAnalyzerFixtureNotRequested):
            self.manager.get("tb_la").host_for_request(LA_FIXTURE)

    def test_release_stops_captures_and_shutdown_closes_them(self):
        allocate_one(
            self.manager,
            role={"platform": "sf32lb52-lcd_n16r8", "fixtures": ["logic_analyzer"]},
        )
        runtime = self.manager.get("tb_la")
        service = runtime.host_for_request(LA_FIXTURE)
        service.arm(
            {"channels": ["D0"], "samplerate": 1000, "time_s": 0.5}
        )
        self.manager.release("tb_la")
        self.assertGreaterEqual(self.backend.stops, 1)
        self.manager.shutdown()
        self.assertGreaterEqual(self.backend.closes, 1)


class ParseVcdTest(LabTestCase):
    """The VCD reader has to accept both VCD layouts sigrok-cli has emitted."""

    def _parse(self, text: str, request: ArmRequest):
        """The edge arrays alone, which is what most cases here assert on."""
        return self._parse_both(text, request)[0]

    def _parse_both(self, text: str, request: ArmRequest):
        import tempfile

        from lab.instruments.logic_analyzer.sigrok import _parse_vcd

        with tempfile.NamedTemporaryFile(
            "w", suffix=".vcd", delete=False, encoding="utf-8"
        ) as handle:
            handle.write(text)
            path = handle.name
        try:
            return _parse_vcd(path, request)
        finally:
            os.unlink(path)

    @staticmethod
    def _request(channels=("CH0", "CH1"), samplerate=1_000_000) -> ArmRequest:
        return ArmRequest(
            channels=tuple(channels),
            samplerate=samplerate,
            time_s=None,
            samples=10_000,
            trigger={},
            decode=(),
        )

    def test_sigrok_writes_timestamp_and_value_on_one_line(self):
        text = (
            "$timescale 1 us $end\n"
            "$var wire 1 ! CH0 $end\n"
            "$var wire 1 \" CH1 $end\n"
            "#0  0!\n"
            "#287  1!\n"
            "#487  0!\n"
            "#1287  1!\n"
            "#1487  0!\n"
        )
        parsed = self._parse(text, self._request())
        self.assertEqual(parsed["CH0"], [287, 487, 1287, 1487])
        self.assertEqual(parsed["CH1"], [])

    def test_several_values_share_one_timestamp_line(self):
        # The real 48 MHz dual-channel capture starts with `#0  0! 0"` and
        # later changes both channels on one line.
        text = (
            "$timescale 1 us $end\n"
            "$var wire 1 ! CH0 $end\n"
            "$var wire 1 \" CH1 $end\n"
            "#0  0! 0\"\n"
            "#100  1! 1\"\n"
            "#200  1! 0\"\n"
        )
        parsed = self._parse(text, self._request())
        self.assertEqual(parsed["CH0"], [100])
        self.assertEqual(parsed["CH1"], [100, 200])

    def test_the_initial_level_of_every_channel_on_a_shared_line_is_kept(self):
        text = (
            "$timescale 1 us $end\n"
            "$var wire 1 ! CH0 $end\n"
            "$var wire 1 \" CH1 $end\n"
            "#0  0! 1\"\n"
            "#100  1! 1\"\n"
        )
        parsed = self._parse(text, self._request())
        self.assertEqual(parsed["CH0"], [100])
        # CH1 started high and stayed high: the line's first value is a level,
        # not an edge.
        self.assertEqual(parsed["CH1"], [])

    def test_header_lines_are_not_read_as_value_changes(self):
        # A header token such as the "0!" inside a $comment must not set the
        # initial level; otherwise the real level change at #0 becomes an edge.
        text = (
            "$timescale 1 us $end\n"
            "$var wire 1 ! CH0 $end\n"
            "$comment 0! $end\n"
            "#0  1!\n"
            "#100  0!\n"
        )
        parsed, levels = self._parse_both(text, self._request(("CH0",)))
        self.assertEqual(parsed["CH0"], [100])
        self.assertEqual(levels, {"CH0": 1})

    def test_the_starting_level_is_reported_with_the_edges(self):
        # An edge list says when the level changed, not which phase it began
        # in: these two signals have the same edges and opposite waveforms.
        high_first = (
            "$timescale 1 us $end\n"
            "$var wire 1 ! CH0 $end\n"
            "#0  1!\n"
            "#100  0!\n"
        )
        low_first = high_first.replace("#0  1!", "#0  0!")
        parsed, levels = self._parse_both(high_first, self._request(("CH0",)))
        self.assertEqual(parsed["CH0"], [100])
        self.assertEqual(levels, {"CH0": 1})
        self.assertEqual(
            self._parse_both(low_first, self._request(("CH0",)))[1],
            {"CH0": 0},
        )

    def test_the_level_precedes_a_later_change_on_the_same_line(self):
        # "#0 1! 0!": the channel's first value in file order is the level it
        # started at; the second is the first edge.
        text = (
            "$timescale 1 us $end\n"
            "$var wire 1 ! CH0 $end\n"
            "#0  1! 0!\n"
        )
        parsed, levels = self._parse_both(text, self._request(("CH0",)))
        self.assertEqual(parsed["CH0"], [0])
        self.assertEqual(levels, {"CH0": 1})

    def test_a_channel_with_no_value_has_no_level(self):
        text = (
            "$timescale 1 us $end\n"
            "$var wire 1 ! CH0 $end\n"
            "$var wire 1 \" CH1 $end\n"
            "#0  0!\n"
            "#100  1!\n"
        )
        _, levels = self._parse_both(text, self._request())
        self.assertEqual(levels, {"CH0": 0})

    def test_multiline_header_block_body_is_not_read_as_value_changes(self):
        text = (
            "$timescale 1 us $end\n"
            "$var wire 1 ! CH0 $end\n"
            "$comment\n"
            "  0! 1!\n"
            "$end\n"
            "#0  1!\n"
            "#100  0!\n"
        )
        parsed = self._parse(text, self._request(("CH0",)))
        self.assertEqual(parsed["CH0"], [100])

    def test_a_vcd_without_a_timescale_is_an_error(self):
        text = (
            "$var wire 1 ! CH0 $end\n"
            "#0  0!\n"
            "#100  1!\n"
        )
        with self.assertRaises(LogicAnalyzerCaptureFailed):
            self._parse(text, self._request(("CH0",)))

    def test_standard_layout_with_the_value_on_its_own_line(self):
        text = (
            "$timescale 1 us $end\n"
            "$var wire 1 ! CH0 $end\n"
            "#0\n"
            "0!\n"
            "#100\n"
            "1!\n"
            "#200\n"
            "0!\n"
        )
        parsed = self._parse(text, self._request(("CH0",)))
        self.assertEqual(parsed["CH0"], [100, 200])

    def test_the_first_observed_level_is_not_an_edge(self):
        text = (
            "$timescale 1 us $end\n"
            "$var wire 1 ! CH0 $end\n"
            "#0  1!\n"
            "#5000  1!\n"
        )
        parsed = self._parse(text, self._request(("CH0",)))
        self.assertEqual(parsed["CH0"], [])

    def test_timescale_is_converted_to_sample_positions(self):
        text = (
            "$timescale 1 ns $end\n"
            "$var wire 1 ! CH0 $end\n"
            "#0  0!\n"
            "#1000  1!\n"
        )
        parsed = self._parse(text, self._request(("CH0",)))
        self.assertEqual(parsed["CH0"], [1])


if __name__ == "__main__":
    unittest.main()
