# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Tests for the parts of the sigrok backend that do not need a device.

The command lines and parsers are pinned here against the output sigrok-cli
0.8.0-git actually produced on a Kingst LA2016: the option separator in a
decoder stack, the per-decoder annotation format, the firmware file names the
driver requires, and a ``--show`` that cannot describe the device.
"""

from __future__ import annotations

import json
import os
import subprocess
import unittest
from unittest import mock

from _support import LabTestCase

from lab.instruments.logic_analyzer import ArmRequest
from lab.instruments.logic_analyzer import DecoderSpec
from lab.instruments.logic_analyzer import LaOptions
from lab.instruments.logic_analyzer import LogicAnalyzerDecoderError
from lab.instruments.logic_analyzer.sigrok import CaptureHandle
from lab.instruments.logic_analyzer.sigrok import SigrokBackend

SCAN_OK = (
    "kingst-la2016:conn=1.2 - Kingst LA2016 with 18 channels: CH0 CH1\n"
)
SHOW_OK = (
    "kingst-la2016 with 18 channels: CH0 CH1\n"
    "Supported triggers: 0 1 r f\n"
    "samplerate - supported samplerates:\n"
    "  20 kHz\n"
    "  200 MHz\n"
)


class FakeProcess:
    def __init__(self, code=0) -> None:
        self._code = code

    def poll(self):
        return self._code


def _request(channels=("CH0",), samplerate=48_000_000) -> ArmRequest:
    return ArmRequest(
        channels=tuple(channels),
        samplerate=samplerate,
        time_s=None,
        samples=1000,
        trigger={},
        decode=(),
    )


class DecodeStackTest(LabTestCase):
    """The decoder command line and the per-decoder annotation format."""

    def _backend(self, stdout_for_call):
        backend = SigrokBackend(LaOptions(sigrok_cli="sigrok-cli"))
        calls = []

        def fake_run(args):
            calls.append(list(args))
            return subprocess.CompletedProcess(
                args, 0, stdout=stdout_for_call(len(calls) - 1), stderr=""
            )

        backend._run = fake_run
        directory = self.mkdir("capture")
        with open(os.path.join(directory, "capture.sr"), "wb") as handle:
            handle.write(b"SRDATA")
        handle = CaptureHandle(
            process=FakeProcess(),
            directory=directory,
            request=_request(),
            started_at=0.0,
            log=None,
        )
        return backend, handle, calls, directory

    def test_each_decoder_runs_the_full_stack_with_its_own_annotation(self):
        backend, handle, calls, directory = self._backend(
            lambda index: (
                "3-12 usb_signalling-1: SETUP\n"
                if index == 0
                else "20-24 usb_request-1: GET\n"
            )
        )
        stack = [
            DecoderSpec(
                "usb_signalling",
                {"signalling": "full-speed", "dp": "CH0", "dm": "CH1"},
            ),
            DecoderSpec("usb_request"),
        ]
        result = backend.decode(handle, stack)

        self.assertEqual(len(calls), 2)
        first, second = calls
        # Options are separated by ':' -- a comma makes sigrok read the next
        # option as part of the previous value and fail to load the decoder.
        self.assertIn(
            "usb_signalling:signalling=full-speed:dp=CH0:dm=CH1", first
        )
        self.assertIn("usb_request", first)
        self.assertEqual(first[first.index("-A") + 1], "usb_signalling")
        self.assertEqual(second[second.index("-A") + 1], "usb_request")
        for args in (first, second):
            self.assertIn("--protocol-decoder-samplenum", args)

        signalled = result["annotations"]["usb_signalling"]
        self.assertEqual(signalled["total"], 1)
        self.assertEqual(
            signalled["items"][0],
            {
                "start_s": 3 / 48_000_000.0,
                "end_s": 12 / 48_000_000.0,
                "text": "SETUP",
            },
        )
        request = result["annotations"]["usb_request"]["items"][0]
        self.assertEqual(request["text"], "GET")
        self.assertAlmostEqual(request["start_s"], 20 / 48_000_000.0)

        self.assertEqual(
            result["artifacts"]["decode"],
            {
                "usb_signalling": "decode-usb_signalling.txt",
                "usb_request": "decode-usb_request.txt",
            },
        )
        with open(
            os.path.join(directory, "decode-usb_request.txt"),
            encoding="utf-8",
        ) as output:
            self.assertIn("usb_request-1: GET", output.read())

    def test_a_rejected_decoder_stack_is_a_decoder_error(self):
        backend = SigrokBackend(LaOptions(sigrok_cli="sigrok-cli"))
        backend._run = lambda args: subprocess.CompletedProcess(
            args, 1, stdout="", stderr="Failed to load protocol decoder"
        )
        directory = self.mkdir("capture")
        with open(os.path.join(directory, "capture.sr"), "wb") as handle:
            handle.write(b"SRDATA")
        handle = CaptureHandle(
            process=FakeProcess(),
            directory=directory,
            request=_request(),
            started_at=0.0,
            log=None,
        )
        with self.assertRaises(LogicAnalyzerDecoderError) as caught:
            backend.decode(handle, [DecoderSpec("bad")])
        self.assertIn("Failed to load protocol decoder", str(caught.exception))


class FirmwareTest(LabTestCase):
    """The driver's own firmware pair, not just any Kingst file."""

    def _firmware(self, names):
        directory = self.mkdir("fw")
        for name in names:
            with open(os.path.join(directory, name), "w", encoding="utf-8"):
                pass
        backend = SigrokBackend(LaOptions(firmware_dir=directory))
        backend._firmware_paths = lambda: [directory]
        return backend._firmware()

    def test_the_required_pair_is_ok(self):
        payload = self._firmware(
            ["kingst-la2016-fpga.bitstream", "kingst-la-01a2.fw"]
        )
        self.assertTrue(payload["ok"])
        self.assertEqual(
            payload["files"],
            ["kingst-la-01a2.fw", "kingst-la2016-fpga.bitstream"],
        )

    def test_unrelated_kingst_files_are_not_ok(self):
        payload = self._firmware(
            ["kingst-la5016-fpga.bitstream", "kingst-la5016.fw"]
        )
        self.assertFalse(payload["ok"])

    def test_a_missing_bitstream_is_not_ok(self):
        payload = self._firmware(["kingst-la-01a2.fw"])
        self.assertFalse(payload["ok"])

    def test_a_driver_without_required_firmware_is_ok(self):
        directory = self.mkdir("fw_demo")
        backend = SigrokBackend(LaOptions(driver="demo", firmware_dir=directory))
        backend._firmware_paths = lambda: [directory]
        payload = backend._firmware()
        self.assertTrue(payload["ok"])


class ProbeTest(LabTestCase):
    """Capabilities are only supported when --show described the device."""

    def _probe(self, show_text, conn=None, driver="kingst-la2016"):
        backend = SigrokBackend(LaOptions(driver=driver, conn=conn))
        backend._exe = lambda: "sigrok-cli"
        backend._firmware = lambda: {"ok": True, "search_paths": [], "files": []}
        backend._kingstvis_running = lambda: False
        self.calls = []

        def fake_run(args):
            self.calls.append(list(args))
            stdout = SCAN_OK if "--scan" in args else show_text
            return subprocess.CompletedProcess(args, 0, stdout=stdout, stderr="")

        backend._run = fake_run
        return backend._probe()

    def test_the_scan_is_scoped_to_the_configured_driver(self):
        self._probe(SHOW_OK)
        self.assertEqual(self.calls[0], ["-d", "kingst-la2016", "--scan"])

    def test_the_scan_carries_the_configured_conn(self):
        self._probe(SHOW_OK, conn="1.2")
        self.assertEqual(
            self.calls[0], ["-d", "kingst-la2016:conn=1.2", "--scan"]
        )

    def test_a_complete_show_publishes_the_device(self):
        payload = self._probe(SHOW_OK)
        self.assertTrue(payload["supported"])
        self.assertEqual(payload["channels"], ["CH0", "CH1"])
        self.assertEqual(payload["max_samplerate"], 200_000_000)
        self.assertIn("edge", payload["trigger_modes"])
        self.assertIn("level", payload["trigger_modes"])

    def test_a_show_without_channels_is_unsupported(self):
        payload = self._probe(
            "samplerate - supported samplerates:\n  200 MHz\n"
        )
        self.assertFalse(payload["supported"])
        self.assertIn("no channels", payload["reason"])

    def test_a_show_without_samplerates_is_unsupported(self):
        payload = self._probe("kingst-la2016 with 18 channels: CH0 CH1\n")
        self.assertFalse(payload["supported"])
        self.assertIn("no samplerates", payload["reason"])

    def test_a_show_that_raises_is_unsupported(self):
        backend = SigrokBackend(LaOptions())
        backend._exe = lambda: "sigrok-cli"
        backend._firmware = lambda: {"ok": True, "search_paths": [], "files": []}
        backend._kingstvis_running = lambda: False

        def fake_run(args):
            if "--scan" in args:
                return subprocess.CompletedProcess(
                    args, 0, stdout=SCAN_OK, stderr=""
                )
            raise OSError("sigrok-cli --show timed out")

        backend._run = fake_run
        payload = backend._probe()
        self.assertFalse(payload["supported"])
        self.assertIn("--show failed", payload["reason"])

    def test_nonzero_scan_and_show_surface_stderr(self):
        backend = SigrokBackend(LaOptions())
        backend._exe = lambda: "sigrok-cli"
        backend._firmware = lambda: {"ok": True, "search_paths": [], "files": []}
        backend._kingstvis_running = lambda: False
        backend._run = lambda args: subprocess.CompletedProcess(
            args, 1, stdout="", stderr="libusb permission denied"
        )
        payload = backend._probe()
        self.assertFalse(payload["supported"])
        self.assertIn("libusb permission denied", payload["reason"])

        def fake_run_show_fail(args):
            if "--scan" in args:
                return subprocess.CompletedProcess(args, 0, stdout=SCAN_OK, stderr="")
            return subprocess.CompletedProcess(args, 2, stdout="", stderr="device busy")

        backend._run = fake_run_show_fail
        payload = backend._probe()
        self.assertFalse(payload["supported"])
        self.assertIn("device busy", payload["reason"])


class DeriveArchiveTest(LabTestCase):
    """The NPZ ``derive()`` writes is what the file exporters replay.

    ``meta.levels`` is the half of a capture an edge array cannot express: the
    same four positions describe a signal and its inverse. Without it an
    exported waveform starts low whatever the capture did.
    """

    def _derive(self, vcd_text, exit_code=0):
        directory = self.mkdir("archive")
        with open(os.path.join(directory, "capture.sr"), "wb") as handle:
            handle.write(b"SRDATA")
        backend = SigrokBackend(LaOptions(sigrok_cli="sigrok-cli"))

        def fake_run(args):
            vcd = args[args.index("-o") + 1]
            with open(vcd, "w", encoding="utf-8") as output:
                output.write(vcd_text)
            return subprocess.CompletedProcess(args, 0, stdout="", stderr="")

        backend._run = fake_run
        request = ArmRequest(
            channels=("CH0", "CH1"),
            samplerate=1_000_000,
            time_s=None,
            samples=100,
            trigger={},
            decode=(),
        )
        handle = CaptureHandle(
            process=FakeProcess(exit_code),
            directory=directory,
            request=request,
            started_at=0.0,
            log=None,
        )
        backend.derive(handle)
        with open(os.path.join(directory, "capture.npz"), "rb") as handle_in:
            return handle_in.read()

    def test_the_archive_records_each_starting_level(self):
        meta = json.loads(
            _meta_of(
                self._derive(
                    "$timescale 1 us $end\n"
                    "$var wire 1 ! CH0 $end\n"
                    "$var wire 1 \" CH1 $end\n"
                    "#0  1! 0\"\n"
                    "#100  0! 0\"\n"
                )
            )
        )
        self.assertEqual(meta["levels"], {"CH0": 1, "CH1": 0})
        self.assertEqual(meta["samplerate"], 1_000_000)
        self.assertEqual(meta["samples"], 100)

    def test_a_channel_the_capture_never_mentions_has_no_level(self):
        meta = json.loads(
            _meta_of(
                self._derive(
                    "$timescale 1 us $end\n"
                    "$var wire 1 ! CH0 $end\n"
                    "$var wire 1 \" CH1 $end\n"
                    "#0  0!\n"
                    "#100  1!\n"
                )
            )
        )
        self.assertEqual(meta["levels"], {"CH0": 0})

    def test_the_edges_survive_the_archive(self):
        import io
        import zipfile

        data = self._derive(
            "$timescale 1 us $end\n"
            "$var wire 1 ! CH0 $end\n"
            "#0  1!\n"
            "#100  0!\n"
        )
        with zipfile.ZipFile(io.BytesIO(data)) as archive:
            self.assertIn("pos_CH0.npy", archive.namelist())


def _meta_of(npz_bytes):
    """The ``meta`` string of an NPZ, without numpy."""
    import io
    import zipfile

    with zipfile.ZipFile(io.BytesIO(npz_bytes)) as archive:
        blob = archive.read("meta.npy")
    # magic, version, 2-byte header length, the header, then UTF-32-LE text.
    length = int.from_bytes(blob[8:10], "little")
    return blob[10 + length:].decode("utf-32-le").rstrip("\x00")


class StartCommandTest(LabTestCase):
    """``start`` asks for a sample count, not a millisecond duration.

    ``--time`` takes whole milliseconds while ``meta.samples`` is computed from
    the exact seconds, so a duration like 0.0129 s captured 13 ms of samples
    and declared 12900: an edge in the overshoot then sat past the end that
    both exporters check against.
    """

    def _start(self, **request):
        directory = self.mkdir("start")
        backend = SigrokBackend(LaOptions(sigrok_cli="sigrok-cli"))
        backend.capabilities = lambda: {
            "supported": True,
            "devices": [{"driver": "kingst-la2016", "conn": None}],
            "kingstvis_running": False,
        }
        backend._exe = lambda: "sigrok-cli"
        started = []

        class _Process:
            def poll(self):
                return 0

        handle = None
        with mock.patch(
            "lab.instruments.logic_analyzer.sigrok.subprocess.Popen",
            side_effect=lambda args, **kwargs: started.append(args) or _Process(),
        ):
            handle = backend.start(
                ArmRequest(
                    channels=("CH0",),
                    samplerate=1_000_000,
                    time_s=request.get("time_s"),
                    samples=request.get("samples"),
                    trigger={},
                    decode=(),
                ),
                directory,
            )
        # start() opened the capture log; let the temp tree be removed on Windows.
        self.addCleanup(handle.log.close)
        return started[0]

    def test_a_duration_becomes_a_sample_count(self):
        args = self._start(time_s=0.0129)
        self.assertNotIn("--time", args)
        # 0.0129 s at 1 MHz, rounded the same way meta.samples is.
        self.assertEqual(args[args.index("--samples") + 1], "12900")

    def test_an_explicit_sample_count_is_passed_through(self):
        args = self._start(samples=4200)
        self.assertNotIn("--time", args)
        self.assertEqual(args[args.index("--samples") + 1], "4200")


class DeriveSummaryTest(LabTestCase):
    """`trigger_armed` records the request, not an observed trigger event."""

    def _summary(self, exit_code, trigger):
        directory = self.mkdir("derive")
        with open(os.path.join(directory, "capture.sr"), "wb") as handle:
            handle.write(b"SRDATA")
        backend = SigrokBackend(LaOptions(sigrok_cli="sigrok-cli"))

        def fake_run(args):
            vcd = args[args.index("-o") + 1]
            with open(vcd, "w", encoding="utf-8") as output:
                output.write(
                    "$timescale 1 us $end\n"
                    "$var wire 1 ! CH0 $end\n"
                    "#0  0!\n"
                    "#100  1!\n"
                )
            return subprocess.CompletedProcess(args, 0, stdout="", stderr="")

        backend._run = fake_run
        request = ArmRequest(
            channels=("CH0",),
            samplerate=1_000_000,
            time_s=None,
            samples=100,
            trigger=dict(trigger),
            decode=(),
        )
        handle = CaptureHandle(
            process=FakeProcess(exit_code),
            directory=directory,
            request=request,
            started_at=0.0,
            log=None,
        )
        return backend.derive(handle)["summary"]

    def test_trigger_armed_reflects_the_request_not_the_exit_status(self):
        self.assertFalse(self._summary(0, {})["trigger_armed"])
        self.assertTrue(
            self._summary(0, {"CH0": "rising"})["trigger_armed"]
        )
        # sigrok-cli cannot tell a matched trigger from an impossible one, so
        # the exit status must not change what the request asked for.
        self.assertTrue(
            self._summary(1, {"CH0": "rising"})["trigger_armed"]
        )

    def test_the_summary_has_no_trigger_timestamp(self):
        summary = self._summary(0, {"CH0": "rising"})
        self.assertNotIn("trigger_at_s", summary)
        self.assertNotIn("triggered", summary)


if __name__ == "__main__":
    unittest.main()
