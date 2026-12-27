# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Tests for the runner-side ``ppk2`` client and the pytest fixture contract.

The agent is replaced by a scripted client: what is pinned here is the client's
own contract -- how it decodes the capability/status JSON, how it maps the
agent's error bodies onto the exception types a suite catches, that the capture
context manager stops and waits on both the happy and the failing path, and
that raw samples are fetched in bounded chunks.
"""

from __future__ import annotations

import base64
import json
import math
import os
import struct
import subprocess
import sys
import tempfile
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
from lab.runner.harness.pytest import ENV_DUTS_FILE
from lab.runner.harness.pytest import ENV_FIXTURES
from lab.runner.harness.pytest import ENV_TESTBED_ID
from lab.instruments.peers import registry
from lab.instruments.ppk2.client import Measurement
from lab.instruments.ppk2.client import Ppk2
from lab.instruments.ppk2.client import Ppk2CaptureError
from lab.instruments.ppk2.client import Ppk2Capability
from lab.instruments.ppk2.client import Ppk2Conflict
from lab.instruments.ppk2.client import Ppk2Error
from lab.instruments.ppk2.client import Ppk2NotFound
from lab.instruments.ppk2.client import Ppk2Timeout
from lab.instruments.ppk2.client import Ppk2Unavailable
from lab.instruments.ppk2.client import translate_error

try:
    import pytest as _pytest  # noqa: F401

    HAVE_PYTEST = True
except ImportError:  # pragma: no cover - depends on the machine
    HAVE_PYTEST = False

TESTBED = "tb_01"

CAPABILITIES = {
    "supported": True,
    "reason": None,
    "backend": "ppk2_serial",
    "port": "COM7",
    "ports": [
        {"port": "COM7", "description": "nRF Connect USB CDC ACM (COM7)"},
        {"port": "COM9", "description": "nRF Connect USB CDC ACM (COM9)"},
    ],
    "voltage_range_mv": [800, 5000],
    "sample_rate_hz": 100000,
    "sample_bytes": 4,
    "digital_channels": 8,
    "calibrated": True,
    "max_capture_s": 30,
    "artifact_retention_days": 7,
    "powered": True,
}

SUMMARY = {
    "name": "idle",
    "voltage_mv": 3300,
    "sample_rate_hz": 100000,
    "samples": 1000,
    "expected_samples": 1000,
    "elapsed_s": 0.01,
    "duration_s": 0.01,
    "dropped": False,
    "mean_ua": 1000.0,
    "min_ua": 10.0,
    "max_ua": 2000.0,
    "p50_ua": 900.0,
    "p99_ua": 1800.0,
    "rms_ua": 1100.0,
    "charge_uah": 0.0028,
    "energy_uwh": 0.0092,
}


class FakePpk2Client:
    """The slice of ``LabAgentClient`` that ``Ppk2`` actually calls."""

    def __init__(self) -> None:
        self.calls = []
        self.capabilities_payload = dict(CAPABILITIES)
        self.start_payload = {
            "token": "tok-1",
            "name": "idle",
            "sample_rate_hz": 100000,
            "voltage_mv": 3300,
            "started_at": "2026-12-12T00:00:00+00:00",
        }
        self.wait_payload = {
            "state": "done",
            "summary": dict(SUMMARY),
            "artifacts": {
                "raw": {
                    "name": "raw",
                    "size": 16,
                    "dtype": "float32",
                    "order": "little",
                }
            },
        }
        self.status_payload = {
            "port": "COM7",
            "powered": True,
            "voltage_mv": 3300,
            "measuring": False,
            "measurement": None,
            "since": "2026-12-12T00:00:00+00:00",
        }
        self.artifact = b"\x00\x00\x80\x3f" * 4  # four 1.0f samples
        self.logic = None
        self.errors = {}
        #: Payloads a close consumes in order; ``None`` answers ``closed``.
        self.close_payloads = None

    def _record(self, name, *args):
        self.calls.append((name, args))
        error = self.errors.get(name)
        if error is not None:
            raise error

    def ppk2_capabilities(self, testbed_id):
        self._record("capabilities", testbed_id)
        return self.capabilities_payload

    def ppk2_status(self, testbed_id):
        self._record("status", testbed_id)
        return self.status_payload

    def ppk2_on(self, testbed_id):
        self._record("on", testbed_id)
        return {"powered": True}

    def ppk2_off(self, testbed_id):
        self._record("off", testbed_id)
        return {"powered": False}

    def ppk2_cycle(self, testbed_id, off_s):
        self._record("cycle", testbed_id, off_s)
        return {"powered": True, "cycle_s": off_s}

    def ppk2_voltage(self, testbed_id, voltage_mv):
        self._record("voltage", testbed_id, voltage_mv)
        return {"voltage_mv": voltage_mv}

    def ppk2_measure_start(self, testbed_id, name, seconds, retain_samples):
        self._record("start", testbed_id, name, seconds, retain_samples)
        return dict(self.start_payload)

    def ppk2_measure_wait(self, testbed_id, token, timeout):
        self._record("wait", testbed_id, token, timeout)
        return self.wait_payload

    def ppk2_measure_stop(self, testbed_id, token):
        self._record("stop", testbed_id, token)
        return {"state": "stopping"}

    def ppk2_measure_close(self, testbed_id, token):
        self._record("close", testbed_id, token)
        if self.close_payloads:
            return dict(self.close_payloads.pop(0))
        return {"closed": True}

    def ppk2_artifact(self, testbed_id, token, name, offset, length):
        self._record("artifact", testbed_id, token, name, offset, length)
        data = self.logic if name == "logic" else self.artifact
        return data[offset : offset + length]


def names(client):
    return [call[0] for call in client.calls]


class TestCapabilities(SdkTestCase):
    def test_the_module_docstring_points_at_the_agent_sources(self):
        import lab.instruments.ppk2.client as ppk2_module

        doc = ppk2_module.__doc__ or ""
        self.assertIn("tools/lab/agent/server.py", doc)
        self.assertIn("tools/lab/instruments/ppk2/service.py", doc)
        self.assertNotIn("docs/design/wip", doc)

    def test_decodes_the_documented_payload(self):
        capabilities = Ppk2(FakePpk2Client(), TESTBED).capabilities()
        self.assertTrue(capabilities.supported)
        self.assertEqual(capabilities.backend, "ppk2_serial")
        self.assertEqual(capabilities.port, "COM7")
        self.assertEqual(
            [entry.port for entry in capabilities.ports], ["COM7", "COM9"]
        )
        self.assertEqual(capabilities.voltage_range_mv, (800, 5000))
        self.assertTrue(capabilities.calibrated)
        self.assertEqual(capabilities.max_capture_s, 30)
        self.assertEqual(capabilities.digital_channels, 8)

    def test_an_unknown_calibration_text_is_not_reported_as_true(self):
        client = FakePpk2Client()
        client.capabilities_payload["calibrated"] = "unknown"
        capabilities = Ppk2(client, TESTBED).capabilities()
        self.assertIsNone(capabilities.calibrated)

    def test_an_older_agent_without_the_field_reports_no_channels(self):
        client = FakePpk2Client()
        client.capabilities_payload.pop("digital_channels", None)
        capabilities = Ppk2(client, TESTBED).capabilities()
        self.assertEqual(capabilities.digital_channels, 0)

    def test_require_supported_names_the_reason(self):
        client = FakePpk2Client()
        client.capabilities_payload.update(
            {"supported": False, "reason": "no matching PPK2 port"}
        )
        with self.assertRaises(Ppk2Unavailable) as caught:
            Ppk2(client, TESTBED).require_supported()
        self.assertIn("no matching PPK2 port", str(caught.exception))


class TestSupplyCommands(SdkTestCase):
    def test_power_cycle_voltage_reach_the_agent(self):
        client = FakePpk2Client()
        supply = Ppk2(client, TESTBED)
        supply.on()
        supply.off()
        supply.cycle(0.5)
        supply.set_voltage(3800)
        self.assertEqual(
            names(client), ["on", "off", "cycle", "voltage"]
        )
        self.assertEqual(client.calls[2][1], (TESTBED, 0.5))
        self.assertEqual(client.calls[3][1], (TESTBED, 3800))

    def test_status_decodes(self):
        status = Ppk2(FakePpk2Client(), TESTBED).status()
        self.assertTrue(status.powered)
        self.assertEqual(status.voltage_mv, 3300)
        self.assertFalse(status.measuring)

    def test_voltage_context_restores_the_previous_value(self):
        client = FakePpk2Client()
        supply = Ppk2(client, TESTBED)
        with supply.voltage(3800):
            pass
        self.assertEqual(
            [call[1][1] for call in client.calls if call[0] == "voltage"],
            [3800, 3300],
        )

    def test_voltage_context_restores_after_a_failing_block(self):
        client = FakePpk2Client()
        supply = Ppk2(client, TESTBED)
        with self.assertRaises(RuntimeError):
            with supply.voltage(3800):
                raise RuntimeError("assertion inside the block")
        self.assertEqual(
            [call[1][1] for call in client.calls if call[0] == "voltage"],
            [3800, 3300],
        )

    def test_voltage_context_refuses_an_unknown_current_voltage(self):
        client = FakePpk2Client()
        client.status_payload["voltage_mv"] = None
        supply = Ppk2(client, TESTBED)
        with self.assertRaises(Ppk2Unavailable):
            with supply.voltage(3800):
                pass
        self.assertNotIn("voltage", names(client))

    def test_voltage_context_restores_even_when_the_value_already_matches(self):
        client = FakePpk2Client()
        supply = Ppk2(client, TESTBED)
        with supply.voltage(3300):
            pass
        self.assertEqual(
            [call[1][1] for call in client.calls if call[0] == "voltage"],
            [3300, 3300],
        )


class TestCapture(SdkTestCase):
    def test_measure_arms_stops_and_waits(self):
        client = FakePpk2Client()
        supply = Ppk2(client, TESTBED)
        with supply.measure("idle", timeout=5.0) as measurement:
            with self.assertRaises(RuntimeError):
                _ = measurement.mean_ua
        self.assertEqual(names(client), ["start", "stop", "wait"])
        self.assertAlmostEqual(measurement.mean_ua, 1000.0)
        self.assertEqual(measurement.samples, 1000)

    def test_measure_stops_even_when_the_block_fails(self):
        client = FakePpk2Client()
        supply = Ppk2(client, TESTBED)
        with self.assertRaises(AssertionError):
            with supply.measure():
                raise AssertionError("the suite's own failure")
        self.assertEqual(names(client), ["start", "stop", "wait"])

    def test_a_failed_capture_is_its_exception_type(self):
        client = FakePpk2Client()
        client.errors["wait"] = LabAgentError(
            "samples were dropped", status=503, code="capture_failed"
        )
        supply = Ppk2(client, TESTBED)
        with self.assertRaises(Ppk2CaptureError):
            with supply.measure():
                pass

    def test_a_wait_answer_must_be_done(self):
        for state in ("running", "stopping", "failed", None):
            with self.subTest(state=state):
                client = FakePpk2Client()
                if state is None:
                    client.wait_payload.pop("state")
                else:
                    client.wait_payload["state"] = state
                with self.assertRaises(Ppk2CaptureError):
                    Ppk2(client, TESTBED).measure_for(1.0)

    def test_a_missing_or_incomplete_summary_is_a_capture_error(self):
        broken = [
            None,
            "not a mapping",
            {},
            {
                key: value
                for key, value in SUMMARY.items()
                if key != "mean_ua"
            },
            dict(SUMMARY, samples="many"),
            dict(SUMMARY, sample_rate_hz=None),
            dict(SUMMARY, mean_ua=True),
        ]
        for summary in broken:
            with self.subTest(summary=summary):
                client = FakePpk2Client()
                client.wait_payload["summary"] = summary
                with self.assertRaises(Ppk2CaptureError):
                    Ppk2(client, TESTBED).measure_for(1.0)

    def test_measure_for_does_not_sleep_in_the_runner(self):
        client = FakePpk2Client()
        supply = Ppk2(client, TESTBED)
        measurement = supply.measure_for(2.0)
        self.assertIsInstance(measurement, Measurement)
        self.assertEqual(
            names(client), ["start", "wait"]
        )
        self.assertEqual(client.calls[0][1][2], 2.0)

    def test_dropped_keeps_its_tri_state(self):
        client = FakePpk2Client()
        supply = Ppk2(client, TESTBED)
        for value in (True, False, None):
            with self.subTest(value=value):
                client.wait_payload["summary"] = dict(SUMMARY, dropped=value)
                measurement = supply.measure_for(1.0)
                self.assertIs(measurement.dropped, value)
        client.wait_payload["summary"] = {
            key: value for key, value in SUMMARY.items() if key != "dropped"
        }
        self.assertIsNone(supply.measure_for(1.0).dropped)

    def test_a_long_wait_is_split_into_segments_of_the_default_budget(self):
        client = FakePpk2Client()

        def wait(testbed_id, token, timeout):
            client._record("wait", testbed_id, token, timeout)
            if len([call for call in client.calls if call[0] == "wait"]) == 1:
                raise LabAgentError("not yet", status=408)
            return dict(client.wait_payload)

        client.ppk2_measure_wait = wait
        measurement = Ppk2(client, TESTBED).measure_for(40.0)
        self.assertIsInstance(measurement, Measurement)
        timeouts = [
            call[1][2] for call in client.calls if call[0] == "wait"
        ]
        self.assertEqual(timeouts, [60.0, 10.0])

    def test_a_long_wait_exhausts_its_budget_in_bounded_segments(self):
        client = FakePpk2Client()
        client.errors["wait"] = LabAgentError("too slow", status=408)
        with self.assertRaises(Ppk2Timeout):
            Ppk2(client, TESTBED).measure_for(1.0, timeout=130.0)
        timeouts = [
            call[1][2] for call in client.calls if call[0] == "wait"
        ]
        self.assertEqual(timeouts, [60.0, 60.0, 10.0])

    def test_a_non_finite_or_negative_timeout_is_refused(self):
        for value in (math.inf, math.nan, -1.0):
            with self.subTest(timeout=value):
                client = FakePpk2Client()
                with self.assertRaises(ValueError):
                    Ppk2(client, TESTBED).measure_for(1.0, timeout=value)
                self.assertEqual(names(client), [])

    def test_a_context_refuses_an_invalid_timeout_before_arming(self):
        for value in (math.inf, math.nan, -1.0):
            with self.subTest(timeout=value):
                client = FakePpk2Client()
                supply = Ppk2(client, TESTBED)
                with self.assertRaises(ValueError):
                    with supply.measure(timeout=value):
                        pass
                self.assertEqual(names(client), [])

    def test_a_timed_out_measure_for_closes_and_untracks_the_token(self):
        client = FakePpk2Client()
        client.errors["wait"] = LabAgentError("too slow", status=408)
        supply = Ppk2(client, TESTBED)
        with self.assertRaises(Ppk2Timeout):
            supply.measure_for(1.0)
        self.assertIn("close", names(client))
        self.assertEqual(supply._tokens, [])

    def test_a_failed_close_after_timeout_is_ignored(self):
        client = FakePpk2Client()
        client.errors["wait"] = LabAgentError("too slow", status=408)
        client.errors["close"] = LabAgentError("still stopping", status=409)
        supply = Ppk2(client, TESTBED)
        with self.assertRaises(Ppk2Timeout):
            supply.measure_for(1.0)
        self.assertIn("close", names(client))
        # The close failed, so the token stays tracked for a later close().
        self.assertEqual(supply._tokens, ["tok-1"])
        client.errors.pop("close")
        supply.close()
        self.assertEqual(supply._tokens, [])

    def test_a_zero_timeout_still_asks_the_agent_once(self):
        client = FakePpk2Client()
        client.errors["wait"] = LabAgentError("too slow", status=408)
        with self.assertRaises(Ppk2Timeout):
            Ppk2(client, TESTBED).measure_for(1.0, timeout=0.0)
        self.assertEqual(
            [call[1][2] for call in client.calls if call[0] == "wait"],
            [0.0],
        )

    def test_close_closes_every_token_and_ignores_a_released_one(self):
        client = FakePpk2Client()
        supply = Ppk2(client, TESTBED)
        supply.measure_for(1.0)
        client.errors["close"] = LabAgentError(
            "gone", status=404, code="token_not_found"
        )
        supply.close()  # a released token is not an error
        self.assertEqual(supply._tokens, [])
        supply.close()  # idempotent
        self.assertEqual(
            [call for call in client.calls if call[0] == "close"],
            [("close", (TESTBED, "tok-1"))],
        )

    def test_close_retries_while_the_agent_reports_stopping(self):
        client = FakePpk2Client()
        supply = Ppk2(client, TESTBED)
        supply.measure_for(1.0)
        client.close_payloads = [
            {"closed": False, "state": "stopping"},
            {"closed": False, "state": "stopping"},
            {"closed": True},
        ]
        with mock.patch("lab.instruments.ppk2.client.CLOSE_RETRY_DELAY_S", 0.0):
            supply.close()
        self.assertEqual(
            [call for call in client.calls if call[0] == "close"],
            [("close", (TESTBED, "tok-1"))] * 3,
        )

    def test_close_reports_a_capture_that_never_settles(self):
        client = FakePpk2Client()
        supply = Ppk2(client, TESTBED)
        supply.measure_for(1.0)
        client.close_payloads = [{"closed": False, "state": "stopping"}] * 3
        with mock.patch("lab.instruments.ppk2.client.CLOSE_RETRY_DELAY_S", 0.0):
            with self.assertRaises(Ppk2Conflict) as caught:
                supply.close()
        self.assertIn("still stopping", str(caught.exception))
        self.assertEqual(
            len([call for call in client.calls if call[0] == "close"]), 3
        )
        self.assertEqual(supply._tokens, ["tok-1"])
        client.close_payloads = [{"closed": True}]
        supply.close()
        self.assertEqual(supply._tokens, [])

    def test_close_keeps_a_failed_token_and_raises_the_first_error(self):
        client = FakePpk2Client()
        supply = Ppk2(client, TESTBED)
        supply._track("tok-a")
        supply._track("tok-b")

        def close(testbed_id, token):
            client._record("close", testbed_id, token)
            if token == "tok-a":
                raise LabAgentError("still stopping", status=409)
            return {"closed": True}

        client.ppk2_measure_close = close
        with self.assertRaises(Ppk2Conflict):
            supply.close()
        self.assertEqual(supply._tokens, ["tok-a"])
        self.assertEqual(
            [call[1][1] for call in client.calls if call[0] == "close"],
            ["tok-a", "tok-b"],
        )

    def test_load_samples_fetches_in_chunks_and_caches(self):
        client = FakePpk2Client()
        supply = Ppk2(client, TESTBED)
        measurement = supply.measure_for(1.0)
        with mock.patch("lab.instruments.ppk2.client.CHUNK_BYTES", 8):
            samples = measurement.load_samples()
            again = measurement.load_samples()
        self.assertEqual(samples.tolist(), [1.0, 1.0, 1.0, 1.0])
        self.assertIs(samples, again)
        offsets = [
            call[1][3] for call in client.calls if call[0] == "artifact"
        ]
        self.assertEqual(offsets, [0, 8])

    def test_an_artifact_fetch_error_is_translated(self):
        client = FakePpk2Client()
        measurement = Ppk2(client, TESTBED).measure_for(1.0)
        client.errors["artifact"] = LabAgentError(
            "samples were dropped", status=503, code="capture_failed"
        )
        with self.assertRaises(Ppk2CaptureError):
            measurement.load_samples()

    def test_a_context_exit_value_error_surfaces_after_a_clean_block(self):
        client = FakePpk2Client()
        supply = Ppk2(client, TESTBED)
        context = supply.measure(timeout=5.0)
        with self.assertRaises(ValueError):
            with context:
                context._timeout = -1.0

    def test_a_context_exit_error_does_not_mask_the_blocks_own_failure(self):
        client = FakePpk2Client()
        supply = Ppk2(client, TESTBED)
        context = supply.measure(timeout=5.0)
        with self.assertRaises(AssertionError):
            with context:
                context._timeout = -1.0
                raise AssertionError("the suite's own failure")

    def test_a_reused_context_clears_its_previous_result_and_token(self):
        client = FakePpk2Client()
        supply = Ppk2(client, TESTBED)
        context = supply.measure(timeout=5.0)
        with context:
            pass
        self.assertIsNotNone(context.result)
        self.assertIsNotNone(context.token)
        client.errors["start"] = LabAgentError("busy", status=409)
        with self.assertRaises(Ppk2Conflict):
            context.__enter__()
        self.assertIsNone(context.result)
        self.assertIsNone(context.token)

    def test_mean_between_uses_sample_indices(self):
        client = FakePpk2Client()
        client.wait_payload["summary"] = dict(SUMMARY, sample_rate_hz=1000)
        client.artifact = b"".join(
            struct.pack("<f", value) for value in (0.0, 100.0, 200.0, 300.0)
        )
        supply = Ppk2(client, TESTBED)
        measurement = supply.measure_for(1.0)
        measurement._artifacts["raw"]["size"] = 16
        self.assertAlmostEqual(measurement.mean_between(0.001, 0.003), 150.0)

    def test_mean_between_rounds_window_bounds_up(self):
        client = FakePpk2Client()
        client.wait_payload["summary"] = dict(SUMMARY, sample_rate_hz=1000)
        client.artifact = b"".join(
            struct.pack("<f", value) for value in (0.0, 100.0, 200.0, 300.0)
        )
        measurement = Ppk2(client, TESTBED).measure_for(1.0)
        measurement._artifacts["raw"]["size"] = 16
        # The window is [ceil(1.2), ceil(2.8)) = [2, 3), unlike the old
        # round-to-nearest [1, 3), which would also include sample 1.
        self.assertAlmostEqual(
            measurement.mean_between(0.0012, 0.0028), 200.0
        )

    def test_mean_between_keeps_a_boundary_aligned_to_a_sample(self):
        client = FakePpk2Client()
        client.wait_payload["summary"] = dict(SUMMARY, sample_rate_hz=100000)
        values = [100.0] * 2000
        values[1700] = 400.0
        client.artifact = b"".join(
            struct.pack("<f", value) for value in values
        )
        measurement = Ppk2(client, TESTBED).measure_for(1.0)
        measurement._artifacts["raw"]["size"] = 8000
        # 0.017 * 100000 is a hair above 1700 in binary floating point; the
        # window must still start at sample 1700, not 1701.
        self.assertAlmostEqual(measurement.mean_between(0.017, 0.02), 101.0)

    def test_load_samples_without_a_raw_artifact_raises(self):
        client = FakePpk2Client()
        client.wait_payload["artifacts"] = {}
        measurement = Ppk2(client, TESTBED).measure_for(1.0)
        with self.assertRaises(Ppk2Error):
            measurement.load_samples()

    def test_save_csv_rejects_a_non_positive_period(self):
        measurement = Ppk2(FakePpk2Client(), TESTBED).measure_for(1.0)
        with tempfile.TemporaryDirectory() as directory:
            with self.assertRaises(ValueError):
                measurement.save_csv(
                    os.path.join(directory, "x.csv"), period_s=0
                )

    def test_mean_between_rejects_an_empty_window(self):
        measurement = Ppk2(FakePpk2Client(), TESTBED).measure_for(1.0)
        with self.assertRaises(ValueError):
            measurement.mean_between(0.5, 0.5)

    def test_save_csv_writes_period_means(self):
        client = FakePpk2Client()
        client.wait_payload["summary"] = dict(SUMMARY, sample_rate_hz=1000)
        client.artifact = b"".join(
            struct.pack("<f", value) for value in (0.0, 100.0, 200.0, 300.0)
        )
        supply = Ppk2(client, TESTBED)
        measurement = supply.measure_for(1.0)
        measurement._artifacts["raw"]["size"] = 16
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, "wave.csv")
            measurement.save_csv(path, period_s=0.002)
            with open(path, "r", encoding="utf-8") as handle:
                lines = handle.read().splitlines()
        self.assertEqual(lines[0], "time_s,current_ua")
        self.assertEqual(len(lines), 3)
        self.assertAlmostEqual(float(lines[1].split(",")[1]), 50.0)
        self.assertAlmostEqual(float(lines[2].split(",")[1]), 250.0)

    def test_save_csv_keeps_a_trailing_partial_period(self):
        client = FakePpk2Client()
        client.wait_payload["summary"] = dict(
            SUMMARY, sample_rate_hz=1000, samples=5, expected_samples=5
        )
        client.artifact = b"".join(
            struct.pack("<f", value)
            for value in (0.0, 100.0, 200.0, 300.0, 400.0)
        )
        measurement = Ppk2(client, TESTBED).measure_for(1.0)
        measurement._artifacts["raw"]["size"] = 20
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, "wave.csv")
            measurement.save_csv(path, period_s=0.002)
            with open(path, "r", encoding="utf-8") as handle:
                lines = handle.read().splitlines()
        self.assertEqual(lines[0], "time_s,current_ua")
        self.assertEqual(len(lines), 4)
        self.assertEqual(lines[3], "0.004000,400.000")

    def test_save_csv_writes_a_capture_shorter_than_one_period(self):
        client = FakePpk2Client()
        client.wait_payload["summary"] = dict(
            SUMMARY, sample_rate_hz=1000, samples=4, expected_samples=4
        )
        client.artifact = b"".join(
            struct.pack("<f", value) for value in (0.0, 100.0, 200.0, 300.0)
        )
        logic = bytes([0x00, 0x01, 0x02, 0x03])
        client.logic = logic
        client.wait_payload["artifacts"] = {
            "raw": dict(client.wait_payload["artifacts"]["raw"]),
            "logic": {
                "name": "logic",
                "size": len(logic),
                "dtype": "uint8",
                "channels": 8,
            },
        }
        measurement = Ppk2(client, TESTBED).measure_for(1.0)
        measurement._artifacts["raw"]["size"] = 16
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, "wave.csv")
            measurement.save_csv(path, period_s=0.010, include_logic=True)
            with open(path, "r", encoding="utf-8") as handle:
                lines = handle.read().splitlines()
        self.assertEqual(len(lines), 2)
        fields = lines[1].split(",")
        self.assertEqual(fields[0], "0.000000")
        self.assertAlmostEqual(float(fields[1]), 150.0)
        self.assertEqual(fields[2:4], ["1", "1"])
        self.assertEqual(fields[4], "0")

    def test_save_ppk2_writes_the_capture_at_its_own_rate(self):
        client = FakePpk2Client()
        client.wait_payload["summary"] = dict(SUMMARY, sample_rate_hz=1000)
        client.artifact = b"".join(
            struct.pack("<f", value) for value in (0.0, 100.0, 200.0, 300.0)
        )
        supply = Ppk2(client, TESTBED)
        measurement = supply.measure_for(1.0)
        measurement._artifacts["raw"]["size"] = 16
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, "wave.ppk2")
            measurement.save_ppk2(path)
            with zipfile.ZipFile(path) as archive:
                metadata = json.loads(archive.read("metadata.json"))
                raw = archive.read("session.raw")
        self.assertEqual(
            metadata["metadata"]["samplesPerSecond"], 1000
        )
        # The full-rate samples must come through as they were fetched, not
        # resampled or zeroed on the way to the writer.
        currents = [
            struct.unpack_from("<f", raw, offset)[0]
            for offset in range(0, len(raw), 6)
        ]
        self.assertEqual(currents, [0.0, 100.0, 200.0, 300.0])


class TestDigitalChannels(SdkTestCase):
    """The digital-channel API: bits, edges and the CSV/ppk2 round trip."""

    def capture(self, *, logic=None, samples=(0.0, 100.0, 200.0, 300.0)):
        client = FakePpk2Client()
        client.wait_payload["summary"] = dict(
            SUMMARY,
            sample_rate_hz=1000,
            samples=len(samples),
            expected_samples=len(samples),
        )
        client.artifact = b"".join(
            struct.pack("<f", value) for value in samples
        )
        if logic is not None:
            client.logic = bytes(logic)
            client.wait_payload["artifacts"] = {
                "raw": dict(client.wait_payload["artifacts"]["raw"]),
                "logic": {
                    "name": "logic",
                    "size": len(logic),
                    "dtype": "uint8",
                    "channels": 8,
                },
            }
        measurement = Ppk2(client, TESTBED).measure_for(1.0)
        measurement._artifacts["raw"]["size"] = 4 * len(samples)
        return client, measurement

    def test_a_capture_without_logic_reports_no_channels(self):
        _, measurement = self.capture()
        self.assertEqual(measurement.digital_channels, 0)
        self.assertIsNone(measurement.load_logic())
        with self.assertRaises(Ppk2Capability):
            measurement.channel_bits("D0")
        with self.assertRaises(Ppk2Capability):
            measurement.digital_edges("D0")

    def test_bits_are_read_from_the_byte_laid_out_in_the_design(self):
        _, measurement = self.capture(logic=[0x00, 0x01, 0x80, 0xFF])
        self.assertEqual(measurement.digital_channels, 8)
        self.assertEqual(
            measurement.channel_bits("D0").tolist(),
            [False, True, False, True],
        )
        self.assertEqual(
            measurement.channel_bits(7).tolist(), [False, False, True, True]
        )
        # The byte is cached, not fetched twice.
        self.assertIs(measurement.load_logic(), measurement.load_logic())

    def test_edges_name_the_first_sample_on_the_far_side(self):
        _, measurement = self.capture(logic=[0x00, 0x01, 0x01, 0x00])
        self.assertEqual(measurement.digital_edges("D0"), (1, 3))
        self.assertEqual(
            measurement.digital_edges("D0", edge="rising"), (1,)
        )
        self.assertEqual(
            measurement.digital_edges("D0", edge="falling"), (3,)
        )
        self.assertEqual(
            measurement.digital_edge_times("D0"), (0.001, 0.003)
        )

    def test_a_channel_that_never_moves_has_no_edges(self):
        _, measurement = self.capture(logic=[0x02, 0x02, 0x02, 0x02])
        self.assertEqual(measurement.digital_edges("D1"), ())

    def test_an_unknown_channel_or_edge_is_refused(self):
        _, measurement = self.capture(logic=[0x00, 0x01, 0x02, 0x03])
        for channel in ("D8", "-1", "x", 8, True):
            with self.assertRaises(ValueError):
                measurement.channel_bits(channel)
        with self.assertRaises(ValueError):
            measurement.digital_edges("D0", edge="sideways")

    def test_current_crossings_skip_the_requested_window(self):
        _, measurement = self.capture(
            samples=(0.0, 500.0, 0.0, 900.0), logic=[0, 0, 0, 0]
        )
        measurement._artifacts["raw"]["size"] = 16
        self.assertEqual(measurement.current_crossings(400.0), (1, 3))
        self.assertEqual(
            measurement.current_crossings(400.0, rising=False), (2,)
        )
        self.assertEqual(
            measurement.current_crossings(400.0, after_s=0.002), (3,)
        )

    def test_current_crossings_keeps_first_event_after_fractional_cutoff(self):
        # At 1000 Hz, after_s=0.0016 rounds to index 2, but the crossing at
        # index 2 (0.002 s) is strictly after the cutoff and must be reported,
        # including when index 2 is the last sample.
        _, four = self.capture(
            samples=(0.0, 0.0, 500.0, 500.0), logic=[0, 0, 0, 0]
        )
        four._artifacts["raw"]["size"] = 16
        self.assertEqual(four.current_crossings(400.0, after_s=0.0016), (2,))
        self.assertEqual(four.current_crossings(400.0, after_s=0.002), ())

        _, three = self.capture(
            samples=(0.0, 0.0, 500.0), logic=[0, 0, 0]
        )
        three._artifacts["raw"]["size"] = 12
        self.assertEqual(three.current_crossings(400.0, after_s=0.0016), (2,))

    def test_window_around_is_clamped_to_the_capture(self):
        _, measurement = self.capture()
        self.assertEqual(measurement.window_around(2, before_s=0.001,
                                                  after_s=0.001), (0.001, 0.003))
        self.assertEqual(measurement.window_around(0, before_s=1.0,
                                                  after_s=0.0), (0.0, 0.0))
        with self.assertRaises(ValueError):
            measurement.window_around(0, before_s=-1.0, after_s=0.0)

    def test_window_around_clamps_an_index_outside_the_capture(self):
        _, measurement = self.capture()
        # A stale or foreign index must not produce a window that runs
        # backwards or past the end.
        self.assertEqual(measurement.window_around(-5, before_s=0.0,
                                                  after_s=0.001), (0.0, 0.001))
        start, end = measurement.window_around(10**6, before_s=0.001,
                                               after_s=0.001)
        self.assertLessEqual(start, end)
        self.assertLessEqual(end, measurement.duration_s)

    def test_a_transient_fetch_failure_does_not_become_no_channels(self):
        client, measurement = self.capture(logic=[0x00, 0x01, 0x00, 0x01])
        original = client.ppk2_artifact

        def flaky(testbed_id, token, name, offset, length):
            if name == "logic":
                raise Ppk2Error("transient")
            return original(testbed_id, token, name, offset, length)

        client.ppk2_artifact = flaky
        with self.assertRaises(Ppk2Error):
            measurement.load_logic()
        client.ppk2_artifact = original
        self.assertEqual(measurement.load_logic().tolist(), [0, 1, 0, 1])

    def test_a_logic_artifact_fetch_error_is_translated(self):
        client, measurement = self.capture(logic=[0x00, 0x01, 0x00, 0x01])
        client.errors["artifact"] = LabAgentError(
            "gone", status=404, code="token_not_found"
        )
        with self.assertRaises(Ppk2NotFound):
            measurement.load_logic()

    def test_a_numpy_integer_names_a_channel(self):
        import numpy as np

        _, measurement = self.capture(logic=[0x00, 0x02, 0x00, 0x02])
        self.assertEqual(
            measurement.channel_bits(np.int64(1)).tolist(),
            [False, True, False, True],
        )

    def test_save_csv_can_add_the_digital_columns(self):
        _, measurement = self.capture(
            samples=(0.0, 100.0, 200.0, 300.0), logic=[0x00, 0x01, 0x02, 0x03]
        )
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, "wave.csv")
            measurement.save_csv(path, period_s=0.001, include_logic=True)
            with open(path, "r", encoding="utf-8") as handle:
                lines = handle.read().splitlines()
        header = lines[0].split(",")
        self.assertEqual(header[:2], ["time_s", "current_ua"])
        self.assertEqual(header[2:], [f"D{c}" for c in range(8)])
        # One row per sample at 1 ms; the level is that sample's own, not a mean.
        self.assertEqual(lines[2].split(",")[2:][0], "1")
        self.assertEqual(lines[3].split(",")[2:], ["0", "1", "0", "0", "0",
                                                   "0", "0", "0"])

    def test_save_csv_refuses_logic_the_capture_does_not_have(self):
        _, measurement = self.capture()
        with tempfile.TemporaryDirectory() as directory:
            with self.assertRaises(Ppk2Capability):
                measurement.save_csv(
                    os.path.join(directory, "wave.csv"), include_logic=True
                )

    def test_a_digital_level_is_the_last_sample_of_the_period(self):
        # Two samples per row (a 2 ms period at 1 kS/s): the row's level must
        # be the second sample's, not a mean -- a mean of "low then high" is
        # not a level the pin ever held.
        _, measurement = self.capture(
            samples=(0.0, 100.0, 200.0, 300.0),
            logic=[0x00, 0x01, 0x01, 0x00],
        )
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, "wave.csv")
            measurement.save_csv(path, period_s=0.002, include_logic=True)
            with open(path, "r", encoding="utf-8") as handle:
                lines = handle.read().splitlines()
        first = lines[1].split(",")
        second = lines[2].split(",")
        self.assertEqual(first[2:], ["1", "0", "0", "0", "0", "0", "0", "0"])
        self.assertEqual(second[2:], ["0", "0", "0", "0", "0", "0", "0", "0"])

    def test_save_ppk2_carries_the_digital_channels(self):
        _, measurement = self.capture(
            samples=(0.0, 100.0, 200.0, 300.0), logic=[0x00, 0x01, 0x80, 0xFF]
        )
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, "wave.ppk2")
            measurement.save_ppk2(path)
            with zipfile.ZipFile(path) as archive:
                raw = archive.read("session.raw")
        pairs = [
            struct.unpack_from(">H", raw, offset + 4)[0]
            for offset in range(0, len(raw), 6)
        ]
        self.assertEqual(
            pairs, [0x5555, 0x5556, 0x9555, 0xAAAA]
        )


class TestErrorTranslation(SdkTestCase):
    def test_codes_win_over_status(self):
        cases = [
            (LabAgentError("x", status=404), Ppk2Unavailable),
            (LabAgentError("x", status=404, code="token_not_found"), Ppk2NotFound),
            (LabAgentError("x", status=503, code="capture_failed"), Ppk2CaptureError),
            (LabAgentError("x", status=503), Ppk2Unavailable),
            (LabAgentError("x", status=501), Ppk2Unavailable),
            (LabAgentError("x", status=408), Ppk2Timeout),
            (LabAgentError("x", status=409), Ppk2Conflict),
            (LabAgentError("x", status=400, code="capability"), Ppk2Capability),
            (
                LabAgentError("x", code=TRANSPORT_ERROR_CODE),
                Ppk2Unavailable,
            ),
            (LabAgentError("x", status=400), Ppk2Error),
        ]
        for error, expected in cases:
            with self.subTest(error=error, expected=expected):
                self.assertIsInstance(translate_error(error), expected)


class TestFixtureNameIsReserved(SdkTestCase):
    def test_an_instrument_may_not_take_the_ppk2_name(self):
        class _Dummy:
            def __init__(self, console, *, capability=""):
                self.capability = capability

        with self.assertRaises(ValueError) as caught:
            registry.register_instrument("ppk2", _Dummy)
        self.assertIn("host capability", str(caught.exception))


class _Ppk2Stub(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *_args):
        pass

    def do_GET(self):  # noqa: N802 - name fixed by the base class
        paths = getattr(self.server, "paths", None)
        if paths is not None:
            paths.append(self.path)
        if self.path == "/testbed/tb_01/ppk2/capabilities":
            body = json.dumps(CAPABILITIES).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        if self.path.startswith(
            "/testbed/tb_01/ppk2/measure/tok/artifact?"
        ):
            body = json.dumps(
                {
                    "name": "raw",
                    "size": 16,
                    "offset": 8,
                    "length": 4,
                    "data": base64.b64encode(b"\x01\x02\x03\x04").decode(
                        "ascii"
                    ),
                }
            ).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        self.send_response(404)
        self.send_header("Content-Length", "0")
        self.end_headers()


class TestAgentClientRoutes(SdkTestCase):
    def test_the_artifact_request_is_url_encoded_and_decoded(self):
        server = ThreadingHTTPServer(("127.0.0.1", 0), _Ppk2Stub)
        server.paths = []
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        host, port = server.server_address

        client = LabAgentClient(f"http://{host}:{port}")
        data = client.ppk2_artifact("tb_01", "tok", "raw", 8, 4)
        self.assertEqual(data, b"\x01\x02\x03\x04")
        self.assertEqual(
            server.paths[-1],
            "/testbed/tb_01/ppk2/measure/tok/artifact"
            "?name=raw&offset=8&length=4",
        )

    def test_non_finite_values_are_refused_before_sending(self):
        client = LabAgentClient("http://127.0.0.1:1")
        for value in (math.inf, -math.inf, math.nan):
            with self.subTest(value=value):
                with mock.patch.object(client, "_request") as request:
                    with self.assertRaises(ValueError):
                        client.ppk2_cycle(TESTBED, value)
                    with self.assertRaises(ValueError):
                        client.ppk2_measure_start(TESTBED, "idle", value)
                    request.assert_not_called()


@unittest.skipUnless(HAVE_PYTEST, "pytest is not installed in this interpreter")
class TestPpk2Fixture(SdkTestCase):
    """The fixture's failure mode, driven through a real pytest process."""

    def run_suite(
        self,
        body: str,
        declared: str = "[]",
        agent_url: str = "http://127.0.0.1:1",
        connection: bool = True,
        duts_file: bool = False,
    ):
        self.write("suite/test_ppk2.py", body)
        env = dict(os.environ)
        env["PYTHONPATH"] = TOOLS_DIR + (
            os.pathsep + env["PYTHONPATH"] if env.get("PYTHONPATH") else ""
        )
        env.pop(ENV_DUTS_FILE, None)
        if duts_file:
            env[ENV_DUTS_FILE] = os.path.join(self.root, "duts.json")
        if connection:
            env[ENV_AGENT_URL] = agent_url
            env[ENV_TESTBED_ID] = "tb_01"
        else:
            env.pop(ENV_AGENT_URL, None)
            env.pop(ENV_TESTBED_ID, None)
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
        return completed.returncode, (completed.stdout or "") + (completed.stderr or "")

    def test_an_undeclared_fixture_is_an_error_not_a_skip(self):
        code, output = self.run_suite(
            "def test_power(ppk2):\n    raise AssertionError('unreachable')\n"
        )
        self.assertNotEqual(code, 0, output)
        self.assertNotIn("skipped", output.lower())
        self.assertIn("ppk2", output)
        self.assertIn("did not declare", output)

    def test_a_supported_agent_yields_the_client(self):
        server = ThreadingHTTPServer(("127.0.0.1", 0), _Ppk2Stub)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        host, port = server.server_address

        code, output = self.run_suite(
            "def test_power(ppk2):\n"
            "    assert ppk2.capabilities().supported\n",
            declared='["ppk2"]',
            agent_url=f"http://{host}:{port}",
        )
        self.assertEqual(code, 0, output)
        self.assertIn("1 passed", output)

    def test_a_parameterised_fixture_is_an_error(self):
        code, output = self.run_suite(
            "def test_power(ppk2):\n    pass\n", declared='["ppk2:measure"]'
        )
        self.assertNotEqual(code, 0, output)
        self.assertIn("takes no capability", output)

    def test_a_missing_connection_is_an_error_not_a_skip(self):
        code, output = self.run_suite(
            "def test_power(ppk2):\n"
            "    raise AssertionError('unreachable')\n",
            declared='["ppk2"]',
            connection=False,
        )
        self.assertNotEqual(code, 0, output)
        self.assertNotIn("skipped", output.lower())
        self.assertIn("ppk2", output)
        self.assertIn(ENV_AGENT_URL, output)
        self.assertIn(ENV_TESTBED_ID, output)

    def test_a_paired_run_cannot_resolve_a_host_fixture(self):
        code, output = self.run_suite(
            "def test_power(ppk2):\n"
            "    raise AssertionError('unreachable')\n",
            declared='["ppk2"]',
            connection=False,
            duts_file=True,
        )
        self.assertNotEqual(code, 0, output)
        self.assertNotIn("skipped", output.lower())
        self.assertIn("ppk2", output)
        self.assertIn("paired run", output)


if __name__ == "__main__":
    unittest.main()
