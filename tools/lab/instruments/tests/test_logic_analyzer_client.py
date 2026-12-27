# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Tests for the runner-side ``logic_analyzer`` client and its pytest fixture.

The agent is replaced by a scripted client: what is pinned here is the client's
own contract -- how it decodes the capabilities and result JSON, how it maps the
agent's error bodies onto the exception types a suite catches, that the capture
context manager arms/wait/stop on the right paths, that artifacts are fetched in
bounded chunks, and that the fixture name is reserved for the framework.
"""

from __future__ import annotations

import base64
import io
import json
import os
import subprocess
import sys
import threading
import unittest
import zipfile
from http.server import BaseHTTPRequestHandler
from http.server import ThreadingHTTPServer
from unittest import mock

from _support import SdkTestCase
from _support import TOOLS_DIR

from lab.runner.agent_client import LabAgentClient
from lab.runner.agent_client import TRANSPORT_ERROR_CODE
from lab.runner.errors import LabAgentError
from lab.runner.harness.pytest import ENV_AGENT_URL
from lab.runner.harness.pytest import ENV_FIXTURES
from lab.runner.harness.pytest import ENV_TESTBED_ID
from lab.instruments.peers import registry
from lab.instruments.logic_analyzer.client import Capture
from lab.instruments.logic_analyzer.client import CaptureToken
from lab.instruments.logic_analyzer.client import Decoded
from lab.instruments.logic_analyzer.client import LogicAnalyzer
from lab.instruments.logic_analyzer.client import LogicAnalyzerBadRequest
from lab.instruments.logic_analyzer.client import LogicAnalyzerBusy
from lab.instruments.logic_analyzer.client import LogicAnalyzerCapability
from lab.instruments.logic_analyzer.client import LogicAnalyzerCaptureError
from lab.instruments.logic_analyzer.client import LogicAnalyzerError
from lab.instruments.logic_analyzer.client import LogicAnalyzerNotAllocated
from lab.instruments.logic_analyzer.client import LogicAnalyzerNotFound
from lab.instruments.logic_analyzer.client import LogicAnalyzerTimeout
from lab.instruments.logic_analyzer.client import LogicAnalyzerTooLarge
from lab.instruments.logic_analyzer.client import LogicAnalyzerUnavailable
from lab.instruments.logic_analyzer.client import translate_error

try:
    import pytest as _pytest  # noqa: F401

    HAVE_PYTEST = True
except ImportError:  # pragma: no cover - depends on the machine
    HAVE_PYTEST = False

TESTBED = "tb_01"

CAPABILITIES = {
    "supported": True,
    "reason": None,
    "driver": "kingst-la2016",
    "devices": [
        {
            "driver": "kingst-la2016",
            "conn": "1.2",
            "description": "Kingst LA2016",
        }
    ],
    "firmware": {
        "ok": True,
        "search_paths": ["C:\\Users\\me\\AppData\\Local\\sigrok-firmware"],
        "files": ["kingst-la2016.fpga", "kingst-la2016.fw"],
    },
    "channels": ["CH0", "CH1", "CH2", "CH3"],
    "max_samplerate": 200000000,
    "trigger_modes": ["edge", "level"],
    "kingstvis_running": False,
    "retention_days": 7,
}

WAIT_PAYLOAD = {
    "state": "done",
    "summary": {
        "samplerate": 48000000,
        "samples": 5760000,
        "duration_s": 0.12,
        "trigger_armed": True,
        "channels": {"CH0": {"edges": 4213}, "CH1": {"edges": 4188}},
    },
    "artifacts": {
        "sr": "capture.sr",
        "vcd": "capture.vcd",
        "npz": "capture.npz",
        "decode": {"usb_request": "decode-usb_request.txt"},
    },
    "annotations": {
        "usb_request": {
            "total": 12,
            "items": [
                {
                    "start_s": 0.0031,
                    "end_s": 0.0034,
                    "text": "SETUP 80 06 00 01 00 40 00 00",
                }
            ],
        }
    },
}


class FakeLaClient:
    """The slice of ``LabAgentClient`` that ``LogicAnalyzer`` actually calls."""

    def __init__(self) -> None:
        self.calls = []
        self.capabilities_payload = dict(CAPABILITIES)
        self.arm_payload = {
            "token": "tok-1",
            "expected_samples": 5760000,
            "samplerate": 48000000,
        }
        self.wait_payload = WAIT_PAYLOAD
        self.stop_payload = {
            "state": "stopped",
            "summary": dict(WAIT_PAYLOAD["summary"], trigger_armed=False),
        }
        self.decode_payload = {
            "summary": dict(WAIT_PAYLOAD["summary"]),
            "artifacts": {"decode": {"usb_request": "decode-usb_request.txt"}},
            "annotations": WAIT_PAYLOAD["annotations"],
        }
        self.artifact = b"0123456789"
        self.reported_size = None
        self.omit_size = False
        self.raise_past_end = False
        self.errors = {}

    def _record(self, name, *args):
        self.calls.append((name, args))
        error = self.errors.get(name)
        if error is not None:
            raise error

    def la_capabilities(self, testbed_id):
        self._record("capabilities", testbed_id)
        return self.capabilities_payload

    def la_arm(self, testbed_id, body):
        self._record("arm", testbed_id, body)
        return dict(self.arm_payload)

    def la_wait(self, testbed_id, token, timeout):
        self._record("wait", testbed_id, token, timeout)
        return self.wait_payload

    def la_stop(self, testbed_id, token):
        self._record("stop", testbed_id, token)
        return self.stop_payload

    def la_decode(self, testbed_id, token, stack):
        self._record("decode", testbed_id, token, stack)
        return self.decode_payload

    def la_close(self, testbed_id, token):
        self._record("close", testbed_id, token)
        return {"closed": True}

    def la_artifact(self, testbed_id, token, name, offset, length):
        self._record("artifact", testbed_id, token, name, offset, length)
        if self.raise_past_end and offset >= len(self.artifact) and offset > 0:
            raise LabAgentError(
                "offset is past the artifact",
                status=400,
                code="bad_request",
            )
        chunk = self.artifact[offset : offset + length]
        payload = {
            "name": name,
            "offset": offset,
            "length": len(chunk),
            "data": chunk,
        }
        if not self.omit_size:
            payload["size"] = (
                len(self.artifact)
                if self.reported_size is None
                else self.reported_size
            )
        return payload


def names(client):
    return [call[0] for call in client.calls]


class TestCapabilities(SdkTestCase):
    def test_a_wiring_of_another_shape_degrades_to_none(self):
        # The agent and the runner may be at different versions; a label map
        # the runner cannot read must not fail a capture.
        for wiring in (["CH0"], "CH0", 5, None):
            with self.subTest(wiring=wiring):
                client = FakeLaClient()
                client.capabilities_payload = dict(CAPABILITIES, wiring=wiring)
                capabilities = LogicAnalyzer(client, TESTBED).capabilities()
                self.assertEqual(dict(capabilities.wiring), {})

    def test_decodes_the_documented_payload(self):
        capabilities = LogicAnalyzer(FakeLaClient(), TESTBED).capabilities()
        self.assertTrue(capabilities.supported)
        self.assertEqual(capabilities.driver, "kingst-la2016")
        self.assertEqual(
            [(entry.driver, entry.conn, entry.description)
             for entry in capabilities.devices],
            [("kingst-la2016", "1.2", "Kingst LA2016")],
        )
        self.assertTrue(capabilities.firmware.ok)
        self.assertEqual(
            capabilities.firmware.files,
            ("kingst-la2016.fpga", "kingst-la2016.fw"),
        )
        self.assertEqual(capabilities.channels, ("CH0", "CH1", "CH2", "CH3"))
        self.assertEqual(capabilities.max_samplerate, 200000000)
        self.assertEqual(capabilities.trigger_modes, ("edge", "level"))
        self.assertFalse(capabilities.kingstvis_running)
        self.assertEqual(capabilities.retention_days, 7)

    def test_require_supported_names_the_reason(self):
        client = FakeLaClient()
        client.capabilities_payload = dict(
            CAPABILITIES, supported=False, reason="sigrok-cli not found"
        )
        with self.assertRaises(LogicAnalyzerUnavailable) as caught:
            LogicAnalyzer(client, TESTBED).require_supported()
        self.assertIn("sigrok-cli not found", str(caught.exception))

    def test_require_supported_owns_the_present_device(self):
        LogicAnalyzer(FakeLaClient(), TESTBED).require_supported()


class TestArmAndWait(SdkTestCase):
    def test_arm_sends_only_the_parameters_it_was_given(self):
        client = FakeLaClient()
        analyzer = LogicAnalyzer(client, TESTBED)
        token = analyzer.arm(
            channels=["CH0", "CH1"],
            samplerate=48000000,
            samples=100,
            trigger={"CH0": "falling"},
            decode=["usb_signalling"],
        )
        self.assertIsInstance(token, CaptureToken)
        self.assertEqual(token.token, "tok-1")
        self.assertEqual(token.expected_samples, 5760000)
        self.assertEqual(names(client), ["arm"])
        body = client.calls[0][1][1]
        self.assertEqual(body["channels"], ["CH0", "CH1"])
        self.assertEqual(body["samplerate"], 48000000)
        self.assertEqual(body["samples"], 100)
        self.assertEqual(body["trigger"], {"CH0": "falling"})
        self.assertEqual(body["decode"], [{"id": "usb_signalling"}])
        self.assertNotIn("time_s", body)

    def test_an_arm_without_a_token_is_an_error(self):
        client = FakeLaClient()
        client.arm_payload = {}
        with self.assertRaises(LogicAnalyzerError):
            LogicAnalyzer(client, TESTBED).arm(samples=10)

    def test_wait_accepts_the_token_object_and_its_string(self):
        client = FakeLaClient()
        analyzer = LogicAnalyzer(client, TESTBED)
        token = analyzer.arm(samples=10)
        first = analyzer.wait(token, timeout=2.0)
        self.assertIsInstance(first, Capture)
        self.assertEqual(first.state, "done")
        self.assertEqual(
            client.calls[1][1], (TESTBED, "tok-1", 2.0)
        )
        second = analyzer.wait("tok-1")
        self.assertEqual(second.token, "tok-1")

    def test_wait_decodes_summary_and_annotations(self):
        capture = LogicAnalyzer(FakeLaClient(), TESTBED).wait("tok-1")
        self.assertTrue(capture.trigger_armed)
        self.assertEqual(capture.samples, 5760000)
        self.assertEqual(capture.channels["CH0"].edges, 4213)
        items = capture.annotations("usb_request")
        self.assertEqual(len(items), 1)
        self.assertEqual(items[0].text, "SETUP 80 06 00 01 00 40 00 00")
        self.assertEqual(capture.total_for("usb_request"), 12)
        self.assertEqual(capture.annotations("missing"), ())

    def test_stop_returns_the_partial_capture(self):
        client = FakeLaClient()
        capture = LogicAnalyzer(client, TESTBED).stop("tok-1")
        self.assertEqual(capture.state, "stopped")
        self.assertFalse(capture.trigger_armed)
        self.assertEqual(client.calls[0][1], (TESTBED, "tok-1"))

    def test_details_travel_with_the_result(self):
        client = FakeLaClient()
        client.wait_payload = dict(
            WAIT_PAYLOAD, details={"derive_error": "vcd missing"}
        )
        capture = LogicAnalyzer(client, TESTBED).wait("tok-1")
        self.assertEqual(capture.details["derive_error"], "vcd missing")


class TestCaptureContext(SdkTestCase):
    def test_capture_arms_and_waits_on_the_normal_path(self):
        client = FakeLaClient()
        analyzer = LogicAnalyzer(client, TESTBED)
        with analyzer.capture(
            channels=["CH0"], samplerate=48000000, time_s=0.12
        ) as capture:
            # The summary is not readable until the block ends.
            with self.assertRaises(RuntimeError):
                _ = capture.trigger_armed
        self.assertEqual(names(client), ["arm", "wait"])
        self.assertTrue(capture.trigger_armed)
        self.assertEqual(client.calls[0][1][1]["time_s"], 0.12)

    def test_capture_stops_and_reraises_when_the_block_fails(self):
        client = FakeLaClient()
        analyzer = LogicAnalyzer(client, TESTBED)
        with self.assertRaises(AssertionError):
            with analyzer.capture(channels=["CH0"], samplerate=1000000, samples=10):
                raise AssertionError("the suite's own failure")
        self.assertEqual(names(client), ["arm", "stop"])

    def test_a_failing_stop_does_not_replace_the_block_exception(self):
        client = FakeLaClient()
        client.errors["stop"] = LabAgentError(
            "gone", status=404, code="token_not_found"
        )
        analyzer = LogicAnalyzer(client, TESTBED)
        with self.assertRaises(AssertionError):
            with analyzer.capture(channels=["CH0"], samplerate=1000000, samples=10):
                raise AssertionError("the suite's own failure")

    def test_a_failed_wait_is_its_exception_type(self):
        client = FakeLaClient()
        client.errors["wait"] = LabAgentError(
            "did not finish", status=408, code="timeout"
        )
        analyzer = LogicAnalyzer(client, TESTBED)
        with self.assertRaises(LogicAnalyzerTimeout):
            with analyzer.capture(channels=["CH0"], samplerate=1000000, samples=10):
                pass

    def test_an_unarmed_capture_context_is_an_error(self):
        client = FakeLaClient()
        analyzer = LogicAnalyzer(client, TESTBED)
        context = analyzer.capture(
            channels=["CH0"], samplerate=1000000, samples=10
        )
        with self.assertRaises(LogicAnalyzerError) as caught:
            analyzer.decode(context, ["usb_request"])
        self.assertIn("not been armed", str(caught.exception))
        self.assertEqual(names(client), [])

    def test_stop_accepts_the_capture_context_inside_the_block(self):
        client = FakeLaClient()
        analyzer = LogicAnalyzer(client, TESTBED)
        with analyzer.capture(
            channels=["CH0"], samplerate=1000000, samples=10
        ) as context:
            capture = analyzer.stop(context)
        self.assertEqual(capture.token, "tok-1")
        self.assertEqual(names(client), ["arm", "stop", "wait"])
        self.assertEqual(client.calls[1][1], (TESTBED, "tok-1"))


class TestDecode(SdkTestCase):
    def test_decode_merges_the_extra_stack(self):
        client = FakeLaClient()
        analyzer = LogicAnalyzer(client, TESTBED)
        decoded = analyzer.decode("tok-1", ["usb_request"])
        self.assertIsInstance(decoded, Decoded)
        self.assertEqual(
            client.calls[0][1], (TESTBED, "tok-1", [{"id": "usb_request"}])
        )
        self.assertEqual(len(decoded.annotations("usb_request")), 1)
        self.assertEqual(decoded.summary.samples, 5760000)

    def test_decode_accepts_a_finished_capture(self):
        client = FakeLaClient()
        analyzer = LogicAnalyzer(client, TESTBED)
        capture = analyzer.wait("tok-1")
        decoded = analyzer.decode(capture, ["usb_packet"])
        self.assertEqual(client.calls[-1][1][1], "tok-1")
        self.assertEqual(len(decoded.annotations("usb_request")), 1)

    def test_decode_accepts_the_capture_context_after_the_block(self):
        client = FakeLaClient()
        analyzer = LogicAnalyzer(client, TESTBED)
        with analyzer.capture(
            channels=["CH0"], samplerate=1000000, samples=10
        ) as context:
            pass
        decoded = analyzer.decode(context, ["usb_request"])
        self.assertIsInstance(decoded, Decoded)
        self.assertEqual(
            client.calls[-1][1], (TESTBED, "tok-1", [{"id": "usb_request"}])
        )

    def test_decode_mapping_entries_pass_their_options(self):
        client = FakeLaClient()
        analyzer = LogicAnalyzer(client, TESTBED)
        analyzer.decode(
            "tok-1",
            [
                {
                    "id": "usb_signalling",
                    "options": {"signalling": "full-speed", "dp": "CH0"},
                }
            ],
        )
        self.assertEqual(
            client.calls[0][1][2],
            [
                {
                    "id": "usb_signalling",
                    "options": {"signalling": "full-speed", "dp": "CH0"},
                }
            ],
        )


class TestArtifacts(SdkTestCase):
    def test_artifact_is_fetched_in_bounded_chunks(self):
        client = FakeLaClient()
        capture = LogicAnalyzer(client, TESTBED).wait("tok-1")
        with mock.patch("lab.instruments.logic_analyzer.client.CHUNK_BYTES", 4):
            data = capture.read_artifact("sr")
        self.assertEqual(data, b"0123456789")
        calls = [call[1] for call in client.calls if call[0] == "artifact"]
        self.assertEqual(
            calls,
            [
                (TESTBED, "tok-1", "sr", 0, 4),
                (TESTBED, "tok-1", "sr", 4, 4),
                (TESTBED, "tok-1", "sr", 8, 4),
            ],
        )

    def test_save_artifact_writes_the_exact_bytes(self):
        capture = LogicAnalyzer(FakeLaClient(), TESTBED).wait("tok-1")
        path = os.path.join(self.root, "capture.sr")
        with mock.patch("lab.instruments.logic_analyzer.client.CHUNK_BYTES", 4):
            written = capture.save_artifact("sr", path)
        self.assertEqual(written, path)
        with open(path, "rb") as handle:
            self.assertEqual(handle.read(), b"0123456789")

    def test_an_empty_artifact_does_not_loop(self):
        client = FakeLaClient()
        client.artifact = b""
        capture = LogicAnalyzer(client, TESTBED).wait("tok-1")
        self.assertEqual(capture.read_artifact("sr"), b"")

    def test_a_truncated_artifact_is_an_error(self):
        client = FakeLaClient()
        client.artifact = b"0123"
        client.reported_size = 10
        capture = LogicAnalyzer(client, TESTBED).wait("tok-1")
        with mock.patch("lab.instruments.logic_analyzer.client.CHUNK_BYTES", 4):
            with self.assertRaises(LogicAnalyzerCaptureError):
                capture.read_artifact("sr")

    def test_a_missing_size_stops_on_a_short_chunk(self):
        client = FakeLaClient()
        client.omit_size = True
        capture = LogicAnalyzer(client, TESTBED).wait("tok-1")
        with mock.patch("lab.instruments.logic_analyzer.client.CHUNK_BYTES", 4):
            data = capture.read_artifact("sr")
        self.assertEqual(data, b"0123456789")
        offsets = [
            call[1][3] for call in client.calls if call[0] == "artifact"
        ]
        self.assertEqual(offsets, [0, 4, 8])

    def test_an_exact_chunk_multiple_without_a_size_ends_on_the_rejection(self):
        client = FakeLaClient()
        client.artifact = b"01234567"  # exactly two 4-byte chunks
        client.omit_size = True
        client.raise_past_end = True
        capture = LogicAnalyzer(client, TESTBED).wait("tok-1")
        with mock.patch("lab.instruments.logic_analyzer.client.CHUNK_BYTES", 4):
            data = capture.read_artifact("sr")
        self.assertEqual(data, b"01234567")
        offsets = [
            call[1][3] for call in client.calls if call[0] == "artifact"
        ]
        self.assertEqual(offsets, [0, 4, 8])

    def test_another_bad_request_on_the_artifact_still_raises(self):
        client = FakeLaClient()
        client.errors["artifact"] = LabAgentError(
            "no such artifact", status=400, code="bad_request"
        )
        capture = LogicAnalyzer(client, TESTBED).wait("tok-1")
        with self.assertRaises(LogicAnalyzerBadRequest):
            capture.read_artifact("sr")


class TestExports(SdkTestCase):
    """``save_kvdat`` / ``save_srzip`` read the archive and name the signals."""

    def _with_archive(self, client, edges, levels=None, samplerate=1_000_000,
                      samples=100):
        """Point the fake at an NPZ shaped like ``derive()`` writes."""
        meta = {
            "samplerate": samplerate,
            "samples": samples,
            "channels": sorted(edges),
            "trigger": {},
            "levels": dict(levels or {}),
        }
        buffer = io.BytesIO()
        with zipfile.ZipFile(buffer, "w") as archive:
            archive.writestr("meta.npy", _npy_string(json.dumps(meta)))
            for channel, positions in edges.items():
                archive.writestr(
                    f"pos_{channel}.npy",
                    _npy_uint64(positions, samples),
                )
        client.artifact = buffer.getvalue()

    def test_save_kvdat_writes_the_captures_channels(self):
        client = FakeLaClient()
        self._with_archive(client, {"CH0": (10, 20)}, levels={"CH0": 1})
        capture = LogicAnalyzer(client, TESTBED).wait("tok-1")
        path = os.path.join(self.root, "capture.kvdat")
        self.assertEqual(capture.save_kvdat(path), path)
        with open(path, "rb") as handle:
            self.assertIn(b"kvdat\x00\x00\x00", handle.read())

    def test_the_binding_wiring_names_the_signals(self):
        client = FakeLaClient()
        client.capabilities_payload = dict(
            CAPABILITIES, wiring={"CH0": "USB_DP", "CH1": "USB_DM"}
        )
        self._with_archive(client, {"CH0": (10,), "CH1": (20,)})
        capture = LogicAnalyzer(client, TESTBED).wait("tok-1")
        path = os.path.join(self.root, "capture.kvdat")
        capture.save_kvdat(path)
        with open(path, "rb") as handle:
            settings = handle.read().decode("utf-8", errors="replace")
        self.assertIn("<chnShowName0>USB_DP</chnShowName0>", settings)
        self.assertIn("<chnShowName1>USB_DM</chnShowName1>", settings)

    def test_a_wiring_that_names_nothing_falls_back_to_the_channel(self):
        client = FakeLaClient()
        self._with_archive(client, {"CH2": (10,)})
        capture = LogicAnalyzer(client, TESTBED).wait("tok-1")
        path = os.path.join(self.root, "capture.kvdat")
        capture.save_kvdat(path)
        with open(path, "rb") as handle:
            self.assertIn(b"<chnShowName2>CH2</chnShowName2>", handle.read())

    def test_the_wiring_is_asked_for_once(self):
        client = FakeLaClient()
        analyzer = LogicAnalyzer(client, TESTBED)
        analyzer.wiring()
        analyzer.wiring()
        self.assertEqual(
            len([call for call in client.calls if call[0] == "capabilities"]), 1
        )

    def test_save_srzip_writes_a_sigrok_session(self):
        client = FakeLaClient()
        self._with_archive(client, {"CH0": (10,)}, levels={"CH0": 0}, samples=20)
        capture = LogicAnalyzer(client, TESTBED).wait("tok-1")
        path = os.path.join(self.root, "capture.sr")
        capture.save_srzip(path)
        with zipfile.ZipFile(path) as archive:
            self.assertEqual(
                set(archive.namelist()), {"version", "metadata", "logic-1-1"}
            )

    def test_an_unreadable_archive_is_a_capture_error(self):
        client = FakeLaClient()
        client.artifact = b"not an archive"
        capture = LogicAnalyzer(client, TESTBED).wait("tok-1")
        with self.assertRaises(LogicAnalyzerCaptureError):
            capture.save_kvdat(os.path.join(self.root, "capture.kvdat"))
        self.assertFalse(os.path.exists(os.path.join(self.root, "capture.kvdat")))


def _npy_string(text):
    """A 0-d ``<U`` ``.npy`` holding ``text``, as ``np.asarray(str)`` writes."""
    body = text.encode("utf-32-le")
    header = "{'descr': '<U%d', 'fortran_order': False, 'shape': (), }" % len(text)
    padded = header + " " * ((64 - (10 + len(header) + 1) % 64) % 64) + "\n"
    return (
        b"\x93NUMPY\x01\x00"
        + len(padded).to_bytes(2, "little")
        + padded.encode("latin-1")
        + body
    )


def _npy_uint64(values, samples):
    """A 1-D ``<u8`` ``.npy`` of edge positions."""
    header = (
        "{'descr': '<u8', 'fortran_order': False, 'shape': (%d,), }"
        % len(values)
    )
    padded = header + " " * ((64 - (10 + len(header) + 1) % 64) % 64) + "\n"
    return (
        b"\x93NUMPY\x01\x00"
        + len(padded).to_bytes(2, "little")
        + padded.encode("latin-1")
        + b"".join(int(value).to_bytes(8, "little") for value in values)
    )


class TestClose(SdkTestCase):
    def test_close_closes_every_token_and_ignores_a_released_one(self):
        client = FakeLaClient()
        analyzer = LogicAnalyzer(client, TESTBED)
        analyzer.arm(samples=10)
        client.errors["close"] = LabAgentError(
            "gone", status=404, code="token_not_found"
        )
        analyzer.close()  # a released token is not an error
        analyzer.close()  # idempotent
        self.assertEqual(
            [call for call in client.calls if call[0] == "close"],
            [("close", (TESTBED, "tok-1"))],
        )


class TestErrorTranslation(SdkTestCase):
    def test_codes_win_over_status(self):
        cases = [
            (LabAgentError("x", status=404), LogicAnalyzerUnavailable),
            (
                LabAgentError("x", status=404, code="token_not_found"),
                LogicAnalyzerNotFound,
            ),
            (LabAgentError("x", status=409, code="busy"), LogicAnalyzerBusy),
            (
                LabAgentError("x", status=400, code="capability"),
                LogicAnalyzerCapability,
            ),
            (
                LabAgentError("x", status=503, code="capture_failed"),
                LogicAnalyzerCaptureError,
            ),
            (
                LabAgentError("x", status=400, code="decoder_error"),
                LogicAnalyzerCaptureError,
            ),
            (LabAgentError("x", status=408, code="timeout"), LogicAnalyzerTimeout),
            (
                LabAgentError("x", status=503, code="unavailable"),
                LogicAnalyzerUnavailable,
            ),
            (
                LabAgentError("x", status=501, code="unavailable"),
                LogicAnalyzerUnavailable,
            ),
            (
                LabAgentError("x", status=409, code="not_allocated"),
                LogicAnalyzerNotAllocated,
            ),
            (
                LabAgentError("x", status=409, code="fixture_not_requested"),
                LogicAnalyzerNotAllocated,
            ),
            (
                LabAgentError("x", status=413, code="too_large"),
                LogicAnalyzerTooLarge,
            ),
            (
                LabAgentError("x", status=400, code="bad_request"),
                LogicAnalyzerBadRequest,
            ),
            # The code decides even when the status says something else.
            (
                LabAgentError("x", status=503, code="timeout"),
                LogicAnalyzerTimeout,
            ),
            (
                LabAgentError("x", status=400, code="capture_failed"),
                LogicAnalyzerCaptureError,
            ),
            (
                LabAgentError("x", status=408, code="unavailable"),
                LogicAnalyzerUnavailable,
            ),
            # No code: the HTTP status is the only thing to go on.
            (LabAgentError("x", status=408), LogicAnalyzerTimeout),
            (LabAgentError("x", status=503), LogicAnalyzerUnavailable),
            (LabAgentError("x", status=413), LogicAnalyzerTooLarge),
            (LabAgentError("x", status=409), LogicAnalyzerBusy),
            (
                LabAgentError("x", code=TRANSPORT_ERROR_CODE),
                LogicAnalyzerUnavailable,
            ),
            (LabAgentError("x", status=400), LogicAnalyzerError),
        ]
        for error, expected in cases:
            with self.subTest(error=error, expected=expected):
                self.assertIsInstance(translate_error(error), expected)


class TestFixtureNameIsReserved(SdkTestCase):
    def test_an_instrument_may_not_take_the_logic_analyzer_name(self):
        class _Dummy:
            def __init__(self, console, *, capability=""):
                self.capability = capability

        with self.assertRaises(ValueError) as caught:
            registry.register_instrument("logic_analyzer", _Dummy)
        self.assertIn("host capability", str(caught.exception))


class _LaStub(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *_args):
        pass

    def _reply(self, payload):
        body = json.dumps(payload).encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):  # noqa: N802 - name fixed by the base class
        paths = getattr(self.server, "paths", None)
        if paths is not None:
            paths.append(self.path)
        if self.path == "/testbed/tb_01/la/capabilities":
            self._reply(CAPABILITIES)
            return
        if self.path.startswith(
            "/testbed/tb_01/la/tok%2F1/artifact?"
        ):
            self._reply(
                {
                    "name": "sr",
                    "size": 16,
                    "offset": 8,
                    "length": 4,
                    "data": base64.b64encode(b"\x01\x02\x03\x04").decode(
                        "ascii"
                    ),
                }
            )
            return
        self.send_response(404)
        self.send_header("Content-Length", "0")
        self.end_headers()


class TestAgentClientRoutes(SdkTestCase):
    def test_the_artifact_request_is_url_encoded_and_decoded(self):
        server = ThreadingHTTPServer(("127.0.0.1", 0), _LaStub)
        server.paths = []
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        host, port = server.server_address

        client = LabAgentClient(f"http://{host}:{port}")
        payload = client.la_artifact("tb_01", "tok/1", "sr", 8, 4)
        self.assertEqual(payload["data"], b"\x01\x02\x03\x04")
        self.assertEqual(payload["size"], 16)
        self.assertEqual(
            server.paths[-1],
            "/testbed/tb_01/la/tok%2F1/artifact"
            "?name=sr&offset=8&length=4",
        )

    def test_capabilities_route_decodes_over_http(self):
        server = ThreadingHTTPServer(("127.0.0.1", 0), _LaStub)
        server.paths = []
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        host, port = server.server_address

        client = LabAgentClient(f"http://{host}:{port}")
        capabilities = client.la_capabilities("tb_01")
        self.assertTrue(capabilities["supported"])
        self.assertEqual(server.paths[-1], "/testbed/tb_01/la/capabilities")


class TestRouteTimeouts(SdkTestCase):
    """The cold-start and decoder budgets the agent measured in practice."""

    def test_capabilities_and_arm_get_a_cold_start_budget(self):
        client = LabAgentClient("http://127.0.0.1:1")
        seen = []

        def fake_request(method, path, body=None, timeout=None):
            seen.append((method, path, timeout))
            return {"token": "tok-1"} if path.endswith("/arm") else {}

        client._request = fake_request
        client.la_capabilities(TESTBED)
        client.la_arm(TESTBED, {"samples": 10})
        client.la_wait(TESTBED, "tok-1", 5.0)

        self.assertGreaterEqual(seen[0][2], 30.0)
        self.assertGreaterEqual(seen[1][2], 30.0)
        # wait blocks for the requested timeout and may run the decoder stack.
        self.assertGreaterEqual(seen[2][2], 65.0)


@unittest.skipUnless(HAVE_PYTEST, "pytest is not installed in this interpreter")
class TestLogicAnalyzerFixture(SdkTestCase):
    """The fixture's failure mode, driven through a real pytest process."""

    def run_suite(
        self,
        body: str,
        declared: str = "[]",
        agent_url: str = "http://127.0.0.1:1",
    ):
        self.write("suite/test_la.py", body)
        env = dict(os.environ)
        env["PYTHONPATH"] = TOOLS_DIR + (
            os.pathsep + env["PYTHONPATH"] if env.get("PYTHONPATH") else ""
        )
        env[ENV_AGENT_URL] = agent_url
        env[ENV_TESTBED_ID] = "tb_01"
        env[ENV_FIXTURES] = declared
        env["PYTHONIOENCODING"] = "utf-8"
        env["PYTHONUTF8"] = "1"
        completed = subprocess.run(
            [
                sys.executable,
                "-m",
                "pytest",
                os.path.join(self.root, "suite"),
                "-p",
                "lab.runner.pytest_plugin",
                "-p",
                "no:cacheprovider",
                "-q",
            ],
            cwd=self.root,
            env=env,
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
            timeout=120,
            check=False,
        )
        return completed.returncode, (completed.stdout or "") + (
            completed.stderr or ""
        )

    def test_an_undeclared_fixture_is_an_error_not_a_skip(self):
        code, output = self.run_suite(
            "def test_capture(logic_analyzer):\n"
            "    raise AssertionError('unreachable')\n"
        )
        self.assertNotEqual(code, 0, output)
        self.assertNotIn("skipped", output.lower())
        self.assertIn("logic_analyzer", output)
        self.assertIn("did not declare", output)

    def test_a_supported_agent_yields_the_client(self):
        server = ThreadingHTTPServer(("127.0.0.1", 0), _LaStub)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        host, port = server.server_address

        code, output = self.run_suite(
            "def test_capture(logic_analyzer):\n"
            "    assert logic_analyzer.capabilities().supported\n",
            declared='["logic_analyzer"]',
            agent_url=f"http://{host}:{port}",
        )
        self.assertEqual(code, 0, output)
        self.assertIn("1 passed", output)

    def test_a_parameterised_fixture_is_an_error(self):
        code, output = self.run_suite(
            "def test_capture(logic_analyzer):\n    pass\n",
            declared='["logic_analyzer:usb-fs"]',
        )
        self.assertNotEqual(code, 0, output)
        self.assertIn("takes no capability", output)


if __name__ == "__main__":
    unittest.main()
