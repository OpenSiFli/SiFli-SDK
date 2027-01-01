# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Tests for the PPK2 service, its binding options and its testbed wiring.

The device backend is a fake that returns a synthetic series, so everything
above the backend -- claim/release, capture tokens, artifacts, summaries, the
allocation gate -- is the real implementation. The hardware-facing decisions
are pinned separately in ``test_ppk2``.
"""

from __future__ import annotations

import hashlib
import json
import os
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from types import SimpleNamespace
from typing import Optional
from unittest import mock

import numpy as np

from _support import LabTestCase
from _support import allocate_one
from _support import serial_port_for_test

from lab.agent.config import ConfigError
from lab.agent.config import parse_runner_config
from lab.agent.errors import TestbedError
from lab.instruments.ppk2 import Capture
from lab.instruments.ppk2 import Ppk2BadRequest
from lab.instruments.ppk2 import Ppk2Busy
from lab.instruments.ppk2 import Ppk2Capability
from lab.instruments.ppk2 import Ppk2CaptureFailed
from lab.instruments.ppk2 import Ppk2FixtureNotRequested
from lab.instruments.ppk2 import Ppk2NotAllocated
from lab.instruments.ppk2 import Ppk2Options
from lab.instruments.ppk2 import Ppk2Service
from lab.instruments.ppk2 import Ppk2Timeout
from lab.instruments.ppk2 import Ppk2TokenNotFound
from lab.instruments.ppk2 import Ppk2TooLarge
from lab.instruments.ppk2 import Ppk2Unavailable
from lab.instruments.ppk2 import Ppk2Unsupported
from lab.instruments.ppk2 import Ppk2WriteFailed
from lab.instruments.ppk2 import UnsupportedPpk2
from lab.instruments.ppk2 import create_service
from lab.instruments.ppk2 import parse_ppk2_options
from lab.instruments.ppk2 import service as service_module
from lab.instruments.ppk2 import summarize
from lab.instruments.ppk2.base import DEFAULT_MAX_ARTIFACT_MB
from lab.instruments.ppk2.base import DEFAULT_MAX_SPOOL_MB
from lab.instruments.ppk2.base import MAX_CAPTURE_S
from lab.instruments.ppk2.base import MAX_MAX_ARTIFACT_MB
from lab.instruments.ppk2.base import MAX_MAX_SPOOL_MB
from lab.instruments.ppk2.base import MIN_MAX_ARTIFACT_MB
from lab.instruments.ppk2.base import MIN_MAX_SPOOL_MB
from lab.instruments.ppk2.base import PPK2_FIXTURE
from lab.instruments.ppk2.base import SAMPLE_BYTES
from lab.instruments.ppk2.base import SAMPLE_RATE_HZ
from lab.instruments.ppk2.protocol import Calibration
from lab.instruments.ppk2.spool import SpoolError
from lab.instruments.ppk2.spool import StreamingStats
from lab.agent.server import _redact_tokens
from lab.agent.usb_host.base import ComPort
from lab.agent.usb_host.base import UsbDevice
from lab.agent.usb_host.base import UsbHostOptions
from lab.agent.usb_host.errors import UsbHostPortForbidden
from lab.agent.usb_host.service import UsbHostService
from lab.agent.usb_host.service import forbidden_ports

OPTIONS = Ppk2Options(port="COM7", voltage_mv=3300)


class FakeBackend:
    """A PPK2 backend with no device behind it."""

    name = "fake"
    supported = True

    def __init__(
        self,
        port: str = "COM7",
        samples=None,
        elapsed_s: float = 1.0,
        logic=None,
        dropped: Optional[bool] = False,
    ) -> None:
        self._port = port
        self.samples = (
            np.full(100_000, 1000.0, dtype=np.float32)
            if samples is None
            else np.asarray(samples, dtype=np.float32)
        )
        #: One byte per sample, bit n = Dn; a backend may also report none.
        self.logic = (
            None if logic is None else np.asarray(logic, dtype=np.uint8)
        )
        self.elapsed_s = elapsed_s
        #: Tri-state, as a device with no frame counter reports ``None``.
        self.dropped = dropped
        self.calls = []
        self.powered = False
        self.voltage_mv = None
        #: Monotonic time the fake's "first sample" arrived.
        self.first_at: Optional[float] = None
        self.limit_s: Optional[float] = None
        #: Fail this many ``power_off`` calls with an unavailable link.
        self.fail_power_off = 0
        #: Exception the next ``power_off`` raises, for a live device that
        #: refuses the command rather than a link that went away.
        self.power_off_error = None

    def capabilities(self):
        return {
            "supported": True,
            "reason": None,
            "backend": self.name,
            "port": self._port,
            "ports": [{"port": self._port, "description": "fake"}],
            "calibrated": True,
            "powered": self.powered,
            "digital_channels": 8,
        }

    def open(self):
        self.calls.append("open")

    def close(self):
        self.calls.append("close")

    def power_on(self):
        self.calls.append("on")
        self.powered = True

    def power_off(self):
        self.calls.append("off")
        if self.power_off_error is not None:
            error, self.power_off_error = self.power_off_error, None
            raise error
        self.powered = False
        if self.fail_power_off:
            self.fail_power_off -= 1
            raise Ppk2Unavailable("simulated unplug")

    def set_voltage(self, voltage_mv):
        self.calls.append(("voltage", voltage_mv))
        self.voltage_mv = voltage_mv
        return 1

    def start_capture(self, limit_s=None):
        self.calls.append("start")
        self.limit_s = limit_s
        self.first_at = time.monotonic()

    def sampling_started(self):
        return self.first_at

    def wait_for_sampling(self, timeout):
        return self.sampling_started()

    def attempted_ports(self):
        return ()

    def stop_capture(self):
        self.calls.append("stop")
        return Capture(
            samples=self.samples,
            elapsed_s=self.elapsed_s,
            sample_rate_hz=100_000,
            meta={"counter": True},
            logic=self.logic,
            dropped=self.dropped,
        )


class ServiceTestCase(LabTestCase):
    def setUp(self) -> None:
        super().setUp()
        with service_module._DEVICE_LOCK:
            service_module._DEVICE_OWNERS.clear()
        self.artifacts = os.path.join(self.root, "artifacts")

    def make_service(self, backend=None, options=OPTIONS, testbed_id="tb_01"):
        service = Ppk2Service(
            backend or FakeBackend(),
            options,
            testbed_id=testbed_id,
            artifact_dir=self.artifacts,
        )
        self.addCleanup(service.shutdown)
        return service

    def artifact_root(self, testbed_id="tb_01"):
        return os.path.join(
            self.artifacts,
            "ppk2",
            service_module._testbed_dir_name(testbed_id),
        )


class TestClaim(ServiceTestCase):
    def test_claim_powers_off_sets_voltage_and_powers_on(self):
        backend = FakeBackend()
        service = self.make_service(backend)
        service.claim()
        self.assertEqual(
            backend.calls, ["open", "off", ("voltage", 3300), "on"]
        )
        status = service.status()
        self.assertTrue(status["powered"])
        self.assertEqual(status["voltage_mv"], 3300)
        self.assertEqual(status["port"], "COM7")

    def test_release_powers_off_and_keeps_the_port(self):
        backend = FakeBackend()
        service = self.make_service(backend)
        service.claim()
        service.release_claim()
        self.assertEqual(backend.calls[-1], "off")
        self.assertNotIn("close", backend.calls)
        self.assertFalse(service.status()["powered"])
        # A second claim reuses the open handle instead of reopening it.
        service.claim()
        self.assertEqual(backend.calls.count("open"), 1)

    def test_shutdown_closes_the_port(self):
        backend = FakeBackend()
        service = self.make_service(backend)
        service.claim()
        service.shutdown()
        self.assertIn("close", backend.calls)

    def test_capabilities_are_available_before_any_claim(self):
        service = self.make_service()
        payload = service.capabilities()
        self.assertTrue(payload["supported"])
        self.assertEqual(payload["backend"], "fake")
        self.assertEqual(payload["max_capture_s"], 30)
        self.assertEqual(payload["max_spool_mb"], DEFAULT_MAX_SPOOL_MB)
        self.assertEqual(payload["max_artifact_mb"], DEFAULT_MAX_ARTIFACT_MB)
        self.assertEqual(payload["voltage_range_mv"], [800, 5000])


class TestCapture(ServiceTestCase):
    def start(self, service, **kwargs):
        payload = service.start_capture("idle", **kwargs)
        token = payload["token"]
        service.stop_capture(token)
        return token

    def test_capture_summary_and_artifact(self):
        backend = FakeBackend()
        service = self.make_service(backend)
        service.claim()
        token = self.start(service)
        payload = service.wait_capture(token, timeout=5.0)
        summary = payload["summary"]
        self.assertEqual(summary["samples"], 100_000)
        self.assertEqual(summary["expected_samples"], 100_000)
        self.assertAlmostEqual(summary["mean_ua"], 1000.0)
        self.assertAlmostEqual(summary["duration_s"], 1.0)
        self.assertAlmostEqual(summary["charge_uah"], 1000.0 / 3600.0)
        self.assertFalse(summary["dropped"])
        self.assertEqual(payload["artifacts"]["raw"]["size"], 400_000)

        raw = service.read_artifact(token, "raw", 0, 16)["data"]
        self.assertEqual(len(raw), 16)
        self.assertAlmostEqual(
            float(np.frombuffer(raw, dtype="<f4")[0]), 1000.0
        )

        directory = os.path.join(self.artifact_root(), token)
        self.assertTrue(os.path.isfile(os.path.join(directory, "meta.json")))
        self.assertTrue(os.path.isfile(os.path.join(directory, "raw.f32")))

        service.close_capture(token)
        with self.assertRaises(Ppk2TokenNotFound):
            service.wait_capture(token, timeout=0.1)

    def test_digital_channels_are_written_and_readable(self):
        logic = np.zeros(100_000, dtype=np.uint8)
        logic[50_000:] = 0x01  # D0 rises halfway through
        backend = FakeBackend(logic=logic)
        service = self.make_service(backend)
        service.claim()
        token = self.start(service)
        payload = service.wait_capture(token, timeout=5.0)

        self.assertEqual(payload["artifacts"]["logic"]["size"], 100_000)
        self.assertEqual(payload["artifacts"]["logic"]["channels"], 8)
        data = service.read_artifact(token, "logic", 49_999, 3)["data"]
        self.assertEqual(list(data), [0x00, 0x01, 0x01])

        directory = os.path.join(self.artifact_root(), token)
        self.assertTrue(os.path.isfile(os.path.join(directory, "logic.u8")))
        with open(os.path.join(directory, "meta.json"), encoding="utf-8") as fh:
            meta = json.load(fh)
        self.assertEqual(meta["logic"], {"channels": 8})

    def test_a_capture_without_logic_bytes_writes_no_logic_artifact(self):
        service = self.make_service(FakeBackend())
        service.claim()
        token = self.start(service)
        payload = service.wait_capture(token, timeout=5.0)

        self.assertNotIn("logic", payload["artifacts"])
        directory = os.path.join(self.artifact_root(), token)
        self.assertFalse(os.path.exists(os.path.join(directory, "logic.u8")))
        with open(os.path.join(directory, "meta.json"), encoding="utf-8") as fh:
            meta = json.load(fh)
        self.assertEqual(meta["logic"], {"channels": 0})

    def test_capabilities_name_the_digital_channel_count(self):
        self.assertEqual(
            self.make_service(FakeBackend()).capabilities()["digital_channels"],
            8,
        )

    def test_a_backend_that_omits_the_count_reports_none(self):
        class Silent(FakeBackend):
            def capabilities(self):
                payload = super().capabilities()
                payload.pop("digital_channels", None)
                return payload

        self.assertEqual(
            self.make_service(Silent()).capabilities()["digital_channels"], 0
        )

    def test_a_null_backend_reports_no_digital_channels(self):
        service = self.make_service(UnsupportedPpk2("backend is null"))
        self.assertEqual(service.capabilities()["digital_channels"], 0)

    def test_a_capture_kept_without_samples_keeps_no_digital_channels(self):
        backend = FakeBackend(logic=np.full(100_000, 0x01, dtype=np.uint8))
        service = self.make_service(backend)
        service.claim()
        token = service.start_capture("summary", retain_samples=False)["token"]
        service.stop_capture(token)
        payload = service.wait_capture(token, timeout=5.0)

        self.assertEqual(payload["artifacts"], {})
        directory = os.path.join(self.artifact_root(), token)
        self.assertFalse(os.path.exists(os.path.join(directory, "logic.u8")))

    def test_a_second_capture_is_busy_until_the_first_stops(self):
        service = self.make_service()
        service.claim()
        token = service.start_capture("first")["token"]
        with self.assertRaises(Ppk2Busy):
            service.start_capture("second")
        service.stop_capture(token)
        service.wait_capture(token, timeout=5.0)
        service.start_capture("third")
        # Leave the service clean for teardown.
        service.close_all()

    def test_power_and_voltage_are_refused_while_measuring(self):
        service = self.make_service()
        service.claim()
        token = service.start_capture("first")["token"]
        for action in (
            service.power_off,
            service.power_on,
            lambda: service.cycle(0.0),
            lambda: service.set_voltage(3800),
        ):
            with self.assertRaises(Ppk2Busy):
                action()
        service.stop_capture(token)
        service.wait_capture(token, timeout=5.0)

    def test_dropped_samples_fail_the_capture(self):
        backend = FakeBackend(samples=np.full(90_000, 1000.0, dtype=np.float32))
        service = self.make_service(backend)
        service.claim()
        token = self.start(service)
        with self.assertRaises(Ppk2CaptureFailed) as caught:
            service.wait_capture(token, timeout=5.0)
        self.assertIn("dropped", str(caught.exception))
        self.assertEqual(caught.exception.details["samples"], 90_000)

    def test_an_empty_capture_fails(self):
        backend = FakeBackend(samples=np.zeros(0, dtype=np.float32))
        service = self.make_service(backend)
        service.claim()
        token = self.start(service)
        with self.assertRaises(Ppk2CaptureFailed):
            service.wait_capture(token, timeout=5.0)

    def test_voltage_range_is_checked_before_the_device(self):
        backend = FakeBackend()
        service = self.make_service(backend)
        service.claim()
        with self.assertRaises(Ppk2Capability):
            service.set_voltage(700)
        self.assertNotIn(("voltage", 700), backend.calls)

    def test_an_oversized_artifact_read_is_refused(self):
        service = self.make_service()
        service.claim()
        token = self.start(service)
        service.wait_capture(token, timeout=5.0)
        with self.assertRaises(Ppk2TooLarge):
            service.read_artifact(token, "raw", 0, 64 * 1024 * 1024 + 1)

    def test_an_offset_past_the_artifact_is_refused(self):
        service = self.make_service()
        service.claim()
        token = self.start(service)
        service.wait_capture(token, timeout=5.0)
        with self.assertRaises(Ppk2BadRequest):
            service.read_artifact(token, "raw", 400_000, 4)

    def test_the_upper_sample_bound_is_enforced_too(self):
        backend = FakeBackend(
            samples=np.full(120_000, 1000.0, dtype=np.float32)
        )
        service = self.make_service(backend)
        service.claim()
        token = self.start(service)
        with self.assertRaises(Ppk2CaptureFailed) as caught:
            service.wait_capture(token, timeout=5.0)
        self.assertEqual(caught.exception.details["samples"], 120_000)

    def test_wait_times_out_without_stopping_the_capture(self):
        backend = SlowStopBackend()
        service = self.make_service(backend)
        service.claim()
        token = service.start_capture("slow")["token"]
        service.stop_capture(token)
        with self.assertRaises(Ppk2Timeout):
            service.wait_capture(token, timeout=0.05)
        backend.release.set()
        payload = service.wait_capture(token, timeout=5.0)
        self.assertEqual(payload["state"], "done")

    def test_a_released_run_cannot_use_its_old_token(self):
        service = self.make_service()
        service.claim()
        token = self.start(service)
        service.wait_capture(token, timeout=5.0)
        service.release_claim()
        with self.assertRaises(Ppk2TokenNotFound):
            service.wait_capture(token, timeout=0.1)

    def test_cycle_off_time_is_bounded(self):
        service = self.make_service()
        service.claim()
        with self.assertRaises(Ppk2Capability):
            service.cycle(61.0)

    def test_seconds_must_be_positive(self):
        service = self.make_service()
        service.claim()
        for value in (0, -1):
            with self.subTest(value=value):
                with self.assertRaises(Ppk2BadRequest):
                    service.start_capture("bad", seconds=value)

    def test_seconds_over_the_bench_limit_is_refused(self):
        options = Ppk2Options(
            port="COM7", voltage_mv=3300, max_capture_s=2
        )
        service = self.make_service(options=options)
        service.claim()
        with self.assertRaises(Ppk2Capability):
            service.start_capture("too-long", seconds=3)

    def test_retain_samples_false_writes_no_raw_artifact(self):
        service = self.make_service()
        service.claim()
        token = service.start_capture("summary", retain_samples=False)["token"]
        service.stop_capture(token)
        payload = service.wait_capture(token, timeout=5.0)
        self.assertEqual(payload["artifacts"], {})
        with self.assertRaises(Ppk2BadRequest):
            service.read_artifact(token, "raw", 0, 4)

    def test_a_fixed_duration_capture_stops_itself(self):
        service = self.make_service()
        service.claim()
        token = service.start_capture("timed", seconds=0.05)["token"]
        payload = service.wait_capture(token, timeout=3.0)
        self.assertEqual(payload["state"], "done")

    def test_a_failed_link_is_closed_so_the_next_claim_reopens(self):
        backend = FakeBackend()
        service = self.make_service(backend)
        service.claim()
        backend.fail_power_off = 1
        service.release_claim()
        self.assertEqual(backend.calls.count("open"), 1)
        self.assertIn("close", backend.calls)
        service.claim()
        self.assertEqual(backend.calls.count("open"), 2)

    def test_expired_artifacts_are_removed_on_release(self):
        options = Ppk2Options(port="COM7", voltage_mv=3300, retention_days=1)
        service = self.make_service(options=options)
        old = os.path.join(self.artifact_root(), "old")
        os.makedirs(old)
        stale = time.time() - 2 * 86400
        os.utime(old, (stale, stale))
        service.claim()
        service.release_claim()
        self.assertFalse(os.path.isdir(old))

    def test_summary_definition_is_the_same_for_any_backend(self):
        capture = Capture(
            samples=np.array([0.0, 100.0, 200.0, 300.0], dtype=np.float32),
            elapsed_s=4.0 / 100_000,
            sample_rate_hz=100_000,
            meta={},
        )
        summary = summarize(capture, name="s", voltage_mv=3000)
        self.assertAlmostEqual(summary["mean_ua"], 150.0)
        self.assertAlmostEqual(summary["p50_ua"], 150.0)
        self.assertAlmostEqual(summary["duration_s"], 4.0 / 100_000)

    def test_the_summary_carries_the_backends_dropped_flag(self):
        for dropped in (False, True, None):
            with self.subTest(dropped=dropped):
                capture = Capture(
                    samples=np.zeros(4, dtype=np.float32),
                    elapsed_s=4.0 / 100_000,
                    sample_rate_hz=100_000,
                    meta={},
                    dropped=dropped,
                )
                summary = summarize(capture, name="s", voltage_mv=3000)
                self.assertIs(summary["dropped"], dropped)


class SlowStopBackend(FakeBackend):
    """A backend whose decode blocks until the test releases it."""

    def __init__(self) -> None:
        super().__init__()
        self.release = threading.Event()

    def stop_capture(self):
        self.calls.append("stop")
        self.release.wait(5.0)
        return Capture(
            samples=self.samples,
            elapsed_s=self.elapsed_s,
            sample_rate_hz=100_000,
            meta={},
        )


class FailingOpenBackend(FakeBackend):
    """A backend whose device is gone before the allocation reaches it."""

    def open(self):
        self.calls.append("open")
        raise Ppk2Unavailable("no PPK2 answering")


class AutoFailingBackend(FakeBackend):
    """An ``auto`` port whose open fails, but whose bus lists an owned PPK2."""

    def open(self):
        self.calls.append("open")
        raise Ppk2Unavailable("cannot open: access denied")

    def attempted_ports(self):
        return (self._port,)

    def capabilities(self):
        payload = super().capabilities()
        payload["port"] = None
        payload["ports"] = [{"port": self._port, "description": "fake"}]
        return payload


class ExplicitMissingBackend(FakeBackend):
    """An explicit port that is missing while another board's PPK2 is owned."""

    def open(self):
        self.calls.append("open")
        raise Ppk2Unavailable("cannot open: no such port")

    def attempted_ports(self):
        return (self._port,)

    def capabilities(self):
        payload = super().capabilities()
        payload["port"] = None
        payload["ports"] = [{"port": "COM7", "description": "other board"}]
        return payload


class FirstSampleBackend(FakeBackend):
    """Reports a first sample that arrived ``age_s`` before it is polled."""

    def __init__(self, age_s: float) -> None:
        super().__init__()
        self.age_s = age_s

    def sampling_started(self):
        return time.monotonic() - self.age_s


class SilentBackend(FakeBackend):
    """A device that is armed but never streams a first sample."""

    def sampling_started(self):
        return None

    def wait_for_sampling(self, timeout):
        deadline = time.monotonic() + max(0.0, float(timeout))
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return None
            time.sleep(min(0.01, remaining))


class LinkLostBackend(FakeBackend):
    """A decode that fails because the link went away."""

    def stop_capture(self):
        self.calls.append("stop")
        raise Ppk2CaptureFailed("the link went away", link_lost=True)


class TestStopTimeout(ServiceTestCase):
    """A decoder that outlives its wait must not be forgotten."""

    def make_slow_service(self):
        backend = SlowStopBackend()
        self.addCleanup(backend.release.set)
        return backend, self.make_service(backend)

    def test_close_reports_still_stopping_and_keeps_the_token(self):
        backend, service = self.make_slow_service()
        service.claim()
        token = service.start_capture("slow")["token"]
        with mock.patch.object(service_module, "STOP_TIMEOUT_S", 0.05):
            result = service.close_capture(token)
        self.assertEqual(result, {"closed": False, "state": "stopping"})
        # The token still names the running decoder and still blocks a second
        # capture: forgetting it here would decode the same device twice.
        with self.assertRaises(Ppk2Busy):
            service.start_capture("second")
        self.assertEqual(service.stop_capture(token), {"state": "stopping"})

        backend.release.set()
        service.wait_capture(token, timeout=5.0)
        self.assertEqual(service.close_capture(token), {"closed": True})
        with self.assertRaises(Ppk2TokenNotFound):
            service.wait_capture(token, timeout=0.1)

    def test_release_keeps_a_capture_that_is_still_stopping(self):
        backend, service = self.make_slow_service()
        service.claim()
        token = service.start_capture("slow")["token"]
        measurement = service._measurements[token]
        service.stop_capture(token)
        off_calls = backend.calls.count("off")
        with mock.patch.object(service_module, "STOP_TIMEOUT_S", 0.05):
            with self.assertRaises(Ppk2Busy):
                service.release_claim()
        # No power-off happened and the token is hidden from the route side
        # while the decoder still owns the device.
        self.assertEqual(backend.calls.count("off"), off_calls)
        self.assertNotIn("close", backend.calls)
        self.assertTrue(service.status()["measuring"])
        with self.assertRaises(Ppk2TokenNotFound):
            service.wait_capture(token, timeout=0.1)
        with self.assertRaises(Ppk2TokenNotFound):
            service.stop_capture(token)
        # A new claim must not share the backend with the old decode.
        with mock.patch.object(service_module, "STOP_TIMEOUT_S", 0.05):
            with self.assertRaises(Ppk2Busy):
                service.claim()
        with self.assertRaises(Ppk2Busy):
            service.start_capture("second")

        backend.release.set()
        self.assertTrue(measurement.done.wait(5.0))
        self.assertNotIn(token, service._hidden_tokens)
        self.assertNotIn(token, service._measurements)
        with self.assertRaises(Ppk2TokenNotFound):
            service.wait_capture(token, timeout=0.1)

        service.release_claim()
        self.assertEqual(backend.calls.count("off"), off_calls + 1)
        self.assertFalse(service.status()["powered"])
        self.assertFalse(service.status()["measuring"])
        service.claim()
        self.assertFalse(service.status()["measuring"])

    def test_stop_all_and_wait_reports_whether_every_capture_settled(self):
        backend, service = self.make_slow_service()
        service.claim()
        token = service.start_capture("slow")["token"]
        measurement = service._measurements[token]
        with mock.patch.object(service_module, "STOP_TIMEOUT_S", 0.05):
            self.assertFalse(service._stop_all_and_wait())
        backend.release.set()
        self.assertTrue(measurement.done.wait(5.0))
        self.assertTrue(service._stop_all_and_wait())

    def test_shutdown_aborts_an_unsettled_capture_before_closing(self):
        class AbortableSlowStopBackend(SlowStopBackend):
            def __init__(self):
                super().__init__()
                self.aborts = 0

            def abort(self):
                self.aborts += 1
                self.release.set()

        backend = AbortableSlowStopBackend()
        self.addCleanup(backend.release.set)
        service = self.make_service(backend)
        service.claim()
        token = service.start_capture("slow")["token"]
        measurement = service._measurements[token]
        with mock.patch.object(service_module, "STOP_TIMEOUT_S", 0.05):
            with self.assertLogs(
                "lab.instruments.ppk2.service", level="WARNING"
            ) as logs:
                service.shutdown()
        self.assertTrue(measurement.done.wait(5.0))
        self.assertEqual(backend.aborts, 1)
        self.assertIn("close", backend.calls)
        self.assertTrue(any("still stopping" in line for line in logs.output))

    def test_shutdown_closes_even_when_the_backend_has_no_abort(self):
        backend, service = self.make_slow_service()
        service.claim()
        token = service.start_capture("slow")["token"]
        measurement = service._measurements[token]
        with mock.patch.object(service_module, "STOP_TIMEOUT_S", 0.05):
            with self.assertLogs(
                "lab.instruments.ppk2.service", level="WARNING"
            ):
                service.shutdown()
        backend.release.set()
        self.assertTrue(measurement.done.wait(5.0))
        self.assertIn("close", backend.calls)

    def test_close_all_keeps_an_unsettled_capture_and_raises_busy(self):
        backend, service = self.make_slow_service()
        service.claim()
        done_token = service.start_capture("first")["token"]
        service.stop_capture(done_token)
        backend.release.set()
        service.wait_capture(done_token, timeout=5.0)
        backend.release.clear()
        slow_token = service.start_capture("slow")["token"]
        measurement = service._measurements[slow_token]
        with mock.patch.object(service_module, "STOP_TIMEOUT_S", 0.05):
            with self.assertRaises(Ppk2Busy):
                service.close_all()
        self.assertNotIn(done_token, service._measurements)
        self.assertIn(slow_token, service._measurements)
        self.assertEqual(service._active_token, slow_token)

        backend.release.set()
        self.assertTrue(measurement.done.wait(5.0))
        service.close_all()
        self.assertEqual(service._measurements, {})
        self.assertIsNone(service._active_token)


class TestCaptureLimit(ServiceTestCase):
    """Every capture is bounded, and its window starts at the first sample."""

    def test_an_omitted_seconds_is_bounded_by_the_bench_limit(self):
        options = Ppk2Options(port="COM7", voltage_mv=3300, max_capture_s=1)
        backend = FakeBackend()
        service = self.make_service(backend, options=options)
        service.claim()

        payload = service.start_capture("untimed")
        self.assertEqual(payload["limit_s"], 1.0)
        self.assertEqual(service.status()["measurement"]["limit_s"], 1.0)
        token = payload["token"]
        result = service.wait_capture(token, timeout=5.0)

        self.assertEqual(result["state"], "done")
        self.assertIn("stop", backend.calls)

    def test_the_window_counts_from_the_first_sample(self):
        # The reported sample is already 0.4 s old, so a 0.5 s capture has
        # only 0.1 s left; a timer started with the START command would wait
        # 0.5 s.
        backend = FirstSampleBackend(age_s=0.4)
        service = self.make_service(backend)
        service.claim()

        started = time.monotonic()
        token = service.start_capture("anchored", seconds=0.5)["token"]
        service.wait_capture(token, timeout=5.0)
        elapsed = time.monotonic() - started

        self.assertGreater(elapsed, 0.05)
        self.assertLess(elapsed, 0.4)

    def test_a_device_that_never_streams_fails_the_capture(self):
        service = self.make_service(SilentBackend())
        service.claim()
        with mock.patch.object(
            service_module, "FIRST_SAMPLE_TIMEOUT_S", 0.05
        ):
            token = service.start_capture("silent")["token"]
            with self.assertRaises(Ppk2CaptureFailed) as caught:
                service.wait_capture(token, timeout=5.0)

        self.assertIn("no samples", str(caught.exception))
        # The failed capture released the busy marker.
        token = service.start_capture("again")["token"]
        service.stop_capture(token)
        service.wait_capture(token, timeout=5.0)

    def test_the_watchdog_waits_for_sampling_instead_of_polling(self):
        class WaitBackend(FakeBackend):
            def __init__(self):
                super().__init__()
                self.wait_timeouts = []

            def sampling_started(self):
                raise AssertionError("the watchdog must not poll")

            def wait_for_sampling(self, timeout):
                self.wait_timeouts.append(timeout)
                return self.first_at

        backend = WaitBackend()
        service = self.make_service(backend)
        service.claim()
        token = service.start_capture("short", seconds=0.05)["token"]
        payload = service.wait_capture(token, timeout=5.0)
        self.assertEqual(payload["state"], "done")
        self.assertTrue(backend.wait_timeouts)
        self.assertTrue(all(value > 0 for value in backend.wait_timeouts))

    def test_a_huge_limit_does_not_overflow_the_watchdog(self):
        options = Ppk2Options(
            port="COM7", voltage_mv=3300, max_capture_s=10**12
        )
        service = self.make_service(options=options)
        service.claim()
        token = service.start_capture("huge")["token"]
        with service._lock:
            thread = service._measurements[token].limit_thread
        time.sleep(0.05)
        self.assertTrue(thread.is_alive())
        service.stop_capture(token)
        service.wait_capture(token, timeout=5.0)
        thread.join(1.0)
        self.assertFalse(thread.is_alive())

    def test_stopping_early_leaves_no_limit_thread(self):
        service = self.make_service()
        service.claim()
        token = service.start_capture("long", seconds=30)["token"]
        with service._lock:
            thread = service._measurements[token].limit_thread
        self.assertTrue(thread.is_alive())

        service.stop_capture(token)
        service.wait_capture(token, timeout=5.0)
        thread.join(1.0)

        self.assertFalse(thread.is_alive())


class TestLostLink(ServiceTestCase):
    def test_a_lost_link_closes_the_handle_and_the_next_claim_reopens_it(self):
        backend = LinkLostBackend()
        service = self.make_service(backend)
        service.claim()
        token = service.start_capture("lost")["token"]
        service.stop_capture(token)

        with self.assertRaises(Ppk2CaptureFailed) as caught:
            service.wait_capture(token, timeout=5.0)
        self.assertTrue(caught.exception.link_lost)
        self.assertIn("close", backend.calls)
        self.assertFalse(service.status()["powered"])

        service.claim()
        self.assertEqual(backend.calls.count("open"), 2)

    def test_a_capture_failure_that_kept_the_link_does_not_close_it(self):
        class StopTimedOutBackend(FakeBackend):
            def stop_capture(self):
                self.calls.append("stop")
                raise Ppk2CaptureFailed(
                    "the STOP write timed out", link_lost=False
                )

        backend = StopTimedOutBackend()
        service = self.make_service(backend)
        service.claim()
        token = service.start_capture("failed")["token"]
        service.stop_capture(token)
        with self.assertRaises(Ppk2CaptureFailed) as caught:
            service.wait_capture(token, timeout=5.0)
        self.assertFalse(caught.exception.link_lost)
        self.assertNotIn("close", backend.calls)
        # The handle is still there, so release reaches POWER_OFF on it.
        service.release_claim()
        self.assertIn("off", backend.calls)


class TestWriteFailure(ServiceTestCase):
    """A timed-out or short write leaves the port open."""

    def test_a_write_timeout_does_not_invalidate_the_handle(self):
        backend = FakeBackend()
        service = self.make_service(backend)
        service.claim()
        backend.power_off_error = Ppk2WriteFailed("write timed out")

        with self.assertRaises(Ppk2WriteFailed):
            service.power_off()
        self.assertNotIn("close", backend.calls)
        self.assertTrue(service.status()["powered"])

        service.power_off()
        self.assertFalse(service.status()["powered"])
        self.assertEqual(backend.calls.count("open"), 1)

    def test_a_write_failure_on_release_power_off_is_retryable(self):
        backend = FakeBackend()
        service = self.make_service(backend)
        service.claim()
        backend.power_off_error = Ppk2WriteFailed("write timed out")

        with self.assertRaises(Ppk2WriteFailed):
            service.release_claim()
        self.assertTrue(service.status()["powered"])
        self.assertNotIn("close", backend.calls)

        service.release_claim()
        self.assertFalse(service.status()["powered"])


class TestReconnectVoltage(ServiceTestCase):
    """A reopened handle has no voltage until the binding's is applied again."""

    def test_power_on_after_a_lost_link_reapplies_the_binding_voltage(self):
        backend = FakeBackend()
        service = self.make_service(backend)
        service.claim()
        backend.fail_power_off = 1
        service.release_claim()  # the link drops; the handle is invalidated
        backend.calls.clear()

        service.power_on()

        self.assertEqual(backend.calls, ["open", ("voltage", 3300), "on"])
        self.assertEqual(service.status()["voltage_mv"], 3300)

    def test_cycle_after_a_lost_link_reapplies_the_binding_voltage(self):
        backend = FakeBackend()
        service = self.make_service(backend)
        service.claim()
        backend.fail_power_off = 1
        service.release_claim()
        backend.calls.clear()

        service.cycle(0.0)

        self.assertEqual(
            backend.calls, ["open", ("voltage", 3300), "off", "on"]
        )

    def test_start_capture_after_a_lost_link_reapplies_the_binding_voltage(self):
        backend = FakeBackend()
        service = self.make_service(backend)
        service.claim()
        backend.fail_power_off = 1
        service.release_claim()
        backend.calls.clear()

        payload = service.start_capture("idle")

        self.assertEqual(
            backend.calls, ["open", ("voltage", 3300), "start"]
        )
        self.assertEqual(payload["voltage_mv"], 3300)

    def test_a_failed_voltage_after_a_reconnect_does_not_power_on(self):
        class FailingVoltage(FakeBackend):
            def set_voltage(self, voltage_mv):
                self.calls.append(("voltage", voltage_mv))
                raise Ppk2Unavailable("the voltage write failed")

        backend = FailingVoltage()
        service = self.make_service(backend)
        with self.assertRaises(Ppk2Unavailable):
            service.power_on()

        self.assertIn("open", backend.calls)
        self.assertNotIn("on", backend.calls)
        self.assertFalse(service.status()["powered"])


class TestReleasePowerOff(ServiceTestCase):
    """A power-off failure on a live link is reported, not swallowed."""

    def test_a_failed_power_off_fails_the_release_and_a_retry_succeeds(self):
        backend = FakeBackend()
        service = self.make_service(backend)
        service.claim()
        backend.power_off_error = Ppk2CaptureFailed("the supply refused")

        with self.assertRaises(Ppk2CaptureFailed):
            service.release_claim()
        self.assertTrue(service.status()["powered"])

        service.release_claim()
        self.assertFalse(service.status()["powered"])

    def test_a_lost_link_still_releases(self):
        backend = FakeBackend()
        service = self.make_service(backend)
        service.claim()
        backend.fail_power_off = 1

        service.release_claim()

        self.assertFalse(service.status()["powered"])
        self.assertIn("close", backend.calls)


class TestOwnership(ServiceTestCase):
    def test_two_testbeds_may_not_drive_the_same_ppk2(self):
        first_backend = FakeBackend()
        second_backend = FakeBackend()
        first = self.make_service(first_backend, testbed_id="tb_a")
        second = self.make_service(second_backend, testbed_id="tb_b")
        first.claim()
        with self.assertRaises(Ppk2Busy) as caught:
            second.claim()
        self.assertIn("tb_a", str(caught.exception))
        # The explicit-port check runs before the open, so the second service
        # never touches the device.
        self.assertEqual(second_backend.calls.count("open"), 0)

    def test_auto_open_failure_becomes_busy_when_the_bus_lists_an_owned_port(self):
        first = self.make_service(testbed_id="tb_a")
        first.claim()
        backend = AutoFailingBackend(port="COM7")
        second = Ppk2Service(
            backend,
            Ppk2Options(port="auto", voltage_mv=3300),
            testbed_id="tb_b",
            artifact_dir=self.artifacts,
        )
        self.addCleanup(second.shutdown)
        with self.assertRaises(Ppk2Busy) as caught:
            second.claim()
        self.assertIn("tb_a", str(caught.exception))
        self.assertEqual(backend.calls.count("open"), 1)

    def test_a_missing_explicit_port_is_not_reported_as_another_boards_busy(self):
        first = self.make_service(testbed_id="tb_a")
        first.claim()
        backend = ExplicitMissingBackend(port="COM9")
        second = Ppk2Service(
            backend,
            Ppk2Options(port="COM9", voltage_mv=3300),
            testbed_id="tb_b",
            artifact_dir=self.artifacts,
        )
        self.addCleanup(second.shutdown)
        with self.assertRaises(Ppk2Unavailable):
            second.claim()
        self.assertEqual(backend.calls.count("open"), 1)

    def test_the_declared_ppk2_port_is_reserved_in_the_registry(self):
        # The constructor's fixed forbidden set is consoles only; a PPK2's
        # ports live in the process-wide registry, so usb_host sees even an
        # ``auto`` device's interfaces once a claim has resolved them.
        from lab.instruments.ppk2 import registry
        from lab.agent.testbed import TestBedRuntime

        registry.reset()
        self.addCleanup(registry.reset)
        testbed = self.make_config(CONFIG).testbeds[0]
        self.assertNotIn("COM7", forbidden_ports(testbed))
        runtime = TestBedRuntime(testbed)
        self.addCleanup(runtime.host_shutdown)
        self.assertIn(registry.normalize_port("COM7"), registry.reserved())

        class FakeUsbBackend:
            def capabilities(self):
                return {"supported": True}

            def enumerate(self):
                return [UsbDevice(key="k", com_ports=(ComPort("COM7"),))]

            def volumes(self):
                return []

        service = UsbHostService(FakeUsbBackend(), UsbHostOptions())
        with self.assertRaises(UsbHostPortForbidden):
            service.open_serial("k", "COM7")

    def test_capture_tokens_are_redacted_in_logs_but_start_is_not(self):
        self.assertEqual(
            _redact_tokens("/testbed/tb_01/ppk2/measure/start"),
            "/testbed/tb_01/ppk2/measure/start",
        )
        redacted = _redact_tokens("/testbed/tb_01/ppk2/measure/abc123/wait")
        self.assertIn("<token:", redacted)
        self.assertNotIn("abc123", redacted)


class TestUnsupported(ServiceTestCase):
    def test_a_testbed_without_the_connection_reports_unsupported(self):
        from lab.runner.binding import parse_binding

        testbed = parse_binding(
            {
                "testbed": [
                    {
                        "id": "tb_01",
                        "platform": "sf32lb52-lcd_n16r8",
                        "console": {"port": "COM13"},
                    }
                ]
            }
        )[0]
        service = create_service(testbed)
        self.assertFalse(service.capabilities()["supported"])
        with self.assertRaises(Ppk2Unsupported):
            service.claim()

    def test_null_backend_is_unsupported(self):
        service = self.make_service(UnsupportedPpk2("backend is null"))
        self.assertFalse(service.capabilities()["supported"])
        self.assertEqual(service.capabilities()["backend"], "null")
        self.assertEqual(UnsupportedPpk2.name, "null")
        with self.assertRaises(Ppk2Unsupported):
            service.claim()

    def test_missing_pyserial_is_unsupported_before_any_open(self):
        with mock.patch.dict(sys.modules, {"serial": None}):
            backend = service_module._build_backend(
                Ppk2Options(port="auto", voltage_mv=3300)
            )
        self.assertIsInstance(backend, UnsupportedPpk2)
        self.assertFalse(backend.capabilities()["supported"])
        self.assertIn("pyserial", backend.capabilities()["reason"])
        with self.assertRaises(Ppk2Unsupported) as caught:
            backend.open()
        self.assertEqual(caught.exception.status, 501)
        self.assertIsNone(backend.wait_for_sampling(0.01))


CONFIG = f"""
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


class TestInputValidation(ServiceTestCase):
    """Bad arguments are refused before any device call is made."""

    def claimed(self, backend=None):
        backend = backend or FakeBackend()
        service = self.make_service(backend)
        service.claim()
        return service, backend

    def test_cycle_rejects_invalid_off_s_before_touching_the_supply(self):
        service, backend = self.claimed()
        calls = list(backend.calls)
        for value in (
            True,
            False,
            "1",
            None,
            [1],
            float("nan"),
            float("inf"),
            float("-inf"),
            10**400,
            -0.1,
        ):
            with self.subTest(value=value):
                with self.assertRaises(Ppk2BadRequest):
                    service.cycle(value)
                self.assertEqual(backend.calls, calls)
                self.assertTrue(backend.powered)

    def test_cycle_over_the_cap_is_refused_before_touching_the_supply(self):
        service, backend = self.claimed()
        calls = list(backend.calls)
        with self.assertRaises(Ppk2Capability):
            service.cycle(61.0)
        self.assertEqual(backend.calls, calls)
        self.assertTrue(backend.powered)

    def test_start_capture_rejects_invalid_seconds_before_the_backend(self):
        service, backend = self.claimed()
        calls = list(backend.calls)
        for value in (
            True,
            False,
            "1",
            [1],
            float("nan"),
            float("inf"),
            float("-inf"),
            10**400,
            0,
            -1,
        ):
            with self.subTest(value=value):
                with self.assertRaises(Ppk2BadRequest):
                    service.start_capture("bad", seconds=value)
                self.assertEqual(backend.calls, calls)
                self.assertFalse(service.status()["measuring"])
        with self.assertRaises(Ppk2Capability):
            service.start_capture("too-long", seconds=31)
        self.assertEqual(backend.calls, calls)

    def test_set_voltage_rejects_non_integers_before_the_backend(self):
        service, backend = self.claimed()
        calls = list(backend.calls)
        for value in (
            True,
            False,
            3300.0,
            3300.9,
            "3300",
            None,
            [1],
            float("nan"),
            float("inf"),
        ):
            with self.subTest(value=value):
                with self.assertRaises(Ppk2BadRequest):
                    service.set_voltage(value)
                self.assertEqual(backend.calls, calls)
        with self.assertRaises(Ppk2Capability):
            service.set_voltage(10**400)
        self.assertEqual(backend.calls, calls)

    def test_wait_timeout_is_validated_before_the_token_lookup(self):
        service, _ = self.claimed()
        for value in (
            True,
            "1",
            None,
            [1],
            float("nan"),
            float("inf"),
            10**400,
            -0.1,
            service_module.MAX_WAIT_S + 0.5,
        ):
            with self.subTest(value=value):
                with self.assertRaises(Ppk2BadRequest):
                    service.wait_capture("missing", timeout=value)
        with self.assertRaises(Ppk2TokenNotFound):
            service.wait_capture("missing", timeout=service_module.MAX_WAIT_S)

    def test_a_timeout_message_does_not_leak_the_token(self):
        backend = SlowStopBackend()
        self.addCleanup(backend.release.set)
        service, _ = self.claimed(backend)
        token = service.start_capture("slow")["token"]
        service.stop_capture(token)
        with self.assertRaises(Ppk2Timeout) as caught:
            service.wait_capture(token, timeout=0.05)
        self.assertNotIn(token, str(caught.exception))

    def test_wait_relooks_up_the_token_after_waking(self):
        service, _ = self.claimed()
        token = service.start_capture("done")["token"]
        service.stop_capture(token)
        service.wait_capture(token, timeout=5.0)
        measurement = service._measurements[token]

        class RemovingEvent:
            def wait(self, timeout):
                with service._lock:
                    service._measurements.pop(token, None)
                return True

        measurement.done = RemovingEvent()
        with self.assertRaises(Ppk2TokenNotFound):
            service.wait_capture(token, timeout=5.0)

    def test_device_key_case_folding_is_windows_only(self):
        with mock.patch.object(
            service_module.os, "name", "posix"
        ):
            self.assertNotEqual(
                service_module._device_key("ttyACM0"),
                service_module._device_key("TTYACM0"),
            )
        with mock.patch.object(
            service_module.os, "name", "nt"
        ):
            self.assertEqual(
                service_module._device_key("COM7"),
                service_module._device_key("com7"),
            )
            self.assertEqual(
                service_module._device_key("\\\\.\\COM7"),
                service_module._device_key("COM7"),
            )

    def test_a_posix_symlink_and_its_target_share_one_device_key(self):
        with tempfile.TemporaryDirectory() as directory:
            target = os.path.join(directory, "ttyACM0")
            os.mkdir(target)
            alias = os.path.join(directory, "by-id-alias")
            if os.name == "nt":
                import _winapi

                _winapi.CreateJunction(target, alias)
            else:
                os.symlink(target, alias, target_is_directory=True)
            with mock.patch.object(
                service_module.os, "name", "posix"
            ):
                self.assertEqual(
                    service_module._device_key(alias),
                    service_module._device_key(target),
                )


class TestArtifactAccess(ServiceTestCase):
    """Artifact reads: no tokens in failures, and a missing file is a 400."""

    def completed(self, service):
        token = service.start_capture("artifact")["token"]
        service.stop_capture(token)
        service.wait_capture(token, timeout=5.0)
        return token

    def test_an_unfinished_capture_is_refused_without_naming_the_token(self):
        service = self.make_service()
        service.claim()
        token = service.start_capture("pending")["token"]
        try:
            with self.assertRaises(Ppk2BadRequest) as caught:
                service.read_artifact(token)
        finally:
            service.stop_capture(token)
            service.wait_capture(token, timeout=5.0)
        self.assertNotIn(token, str(caught.exception))
        self.assertIn("not finished", str(caught.exception))

    def test_an_unknown_token_is_refused_without_naming_it(self):
        service = self.make_service()
        with self.assertRaises(Ppk2TokenNotFound) as caught:
            service.read_artifact("token-that-never-existed")
        self.assertNotIn("token-that-never-existed", str(caught.exception))

    def test_a_deleted_artifact_is_a_bad_request(self):
        service = self.make_service()
        service.claim()
        token = self.completed(service)
        os.remove(service._measurements[token].artifact_paths["raw"])
        with self.assertRaises(Ppk2BadRequest) as caught:
            service.read_artifact(token, "raw", 0, 4)
        self.assertIn("no longer available", str(caught.exception))

    def test_a_failed_read_releases_the_file(self):
        # The handle is opened under the state lock so a close/cleanup cannot
        # remove the file mid-read; the other half of that is closing it on
        # every path. On Windows a leaked handle makes the delete fail, which
        # is what this asserts.
        service = self.make_service()
        service.claim()
        token = self.completed(service)
        path = service._measurements[token].artifact_paths["raw"]
        with self.assertRaises(Ppk2BadRequest):
            service.read_artifact(token, "raw", 400_000, 4)
        os.remove(path)

    def test_the_default_artifact_root_is_under_the_users_home(self):
        service = Ppk2Service(
            FakeBackend(),
            Ppk2Options(port="COM7", voltage_mv=3300, retention_days=0),
            testbed_id="tb_01",
        )
        self.assertEqual(
            service._root,
            os.path.join(os.path.expanduser("~"), ".sifli", "ppk2-artifacts"),
        )

    def test_capture_directories_are_created_mode_0700(self):
        service = self.make_service()
        service.claim()
        with mock.patch.object(
            service_module.os, "makedirs", wraps=os.makedirs
        ) as makedirs:
            token = self.completed(service)
        directory = service._measurements[token].directory
        makedirs.assert_any_call(service._root, mode=0o700, exist_ok=True)
        makedirs.assert_any_call(directory, mode=0o700, exist_ok=True)


class TestArtifactRedirects(ServiceTestCase):
    """A symlink or junction on the artifact path is refused, never followed."""

    def redirect(self, target, link):
        os.makedirs(target, exist_ok=True)
        try:
            os.symlink(target, link, target_is_directory=True)
            return
        except (OSError, NotImplementedError):
            if os.name != "nt":
                raise
        # A junction needs no privilege on Windows; ``_is_redirect`` sees it
        # through the reparse-point attribute.
        result = subprocess.run(
            ["cmd", "/c", "mklink", "/J", link, target],
            capture_output=True,
            text=True,
        )
        if result.returncode != 0:
            self.skipTest(
                f"cannot create a directory redirect: {result.stderr.strip()}"
            )

    def test_a_redirected_testbed_directory_fails_the_capture(self):
        service = self.make_service()
        service.claim()
        os.makedirs(os.path.join(self.artifacts, "ppk2"), exist_ok=True)
        name = service_module._testbed_dir_name("tb_01")
        outside = os.path.join(self.root, "outside")
        self.redirect(outside, os.path.join(self.artifacts, "ppk2", name))

        token = service.start_capture("redirected")["token"]
        service.stop_capture(token)
        with self.assertRaises(Ppk2CaptureFailed) as caught:
            service.wait_capture(token, timeout=5.0)
        self.assertIn("symbolic link", str(caught.exception))
        self.assertEqual(os.listdir(outside), [])

    def test_a_redirected_ppk2_root_skips_cleanup_and_logs(self):
        options = Ppk2Options(port="COM7", voltage_mv=3300, retention_days=1)
        service = self.make_service(options=options)
        outside = os.path.join(self.root, "outside")
        stale = os.path.join(outside, service_module._testbed_dir_name("tb_01"))
        os.makedirs(stale, exist_ok=True)
        os.makedirs(self.artifacts, exist_ok=True)
        self.redirect(outside, os.path.join(self.artifacts, "ppk2"))

        with self.assertLogs(
            "lab.instruments.ppk2.service", level="WARNING"
        ) as logs:
            service._cleanup_artifacts()
        self.assertTrue(os.path.isdir(stale))
        self.assertTrue(
            any("symbolic link" in line for line in logs.output), logs.output
        )

    def test_a_redirected_artifact_root_fails_the_capture(self):
        link = os.path.join(self.root, "artifacts-link")
        outside = os.path.join(self.root, "outside")
        self.redirect(outside, link)
        service = Ppk2Service(
            FakeBackend(), OPTIONS, testbed_id="tb_01", artifact_dir=link
        )
        self.addCleanup(service.shutdown)
        service.claim()
        token = service.start_capture("redirected")["token"]
        service.stop_capture(token)
        with self.assertRaises(Ppk2CaptureFailed) as caught:
            service.wait_capture(token, timeout=5.0)
        self.assertIn("symbolic link", str(caught.exception))
        self.assertEqual(os.listdir(outside), [])

    def test_a_redirected_artifact_root_skips_cleanup_and_logs(self):
        link = os.path.join(self.root, "artifacts-link")
        options = Ppk2Options(port="COM7", voltage_mv=3300, retention_days=1)
        service = Ppk2Service(
            FakeBackend(), options, testbed_id="tb_01", artifact_dir=link
        )
        self.addCleanup(service.shutdown)
        outside = os.path.join(self.root, "outside")
        self.redirect(outside, link)
        stale = os.path.join(
            outside,
            "ppk2",
            service_module._testbed_dir_name("tb_01"),
            "stale",
        )
        os.makedirs(stale, exist_ok=True)

        with self.assertLogs(
            "lab.instruments.ppk2.service", level="WARNING"
        ) as logs:
            service._cleanup_artifacts()
        self.assertTrue(os.path.isdir(stale))
        self.assertTrue(
            any("symbolic link" in line for line in logs.output), logs.output
        )

    def test_a_redirected_default_parent_fails_the_capture(self):
        home = os.path.join(self.root, "home")
        os.makedirs(home)
        options = Ppk2Options(port="COM7", voltage_mv=3300, retention_days=0)
        with mock.patch.object(
            service_module.os.path, "expanduser", return_value=home
        ):
            service = Ppk2Service(FakeBackend(), options, testbed_id="tb_01")
            self.addCleanup(service.shutdown)
        service.claim()
        outside = os.path.join(self.root, "outside")
        self.redirect(outside, os.path.join(home, ".sifli"))
        token = service.start_capture("redirected")["token"]
        service.stop_capture(token)
        with self.assertRaises(Ppk2CaptureFailed) as caught:
            service.wait_capture(token, timeout=5.0)
        self.assertIn("symbolic link", str(caught.exception))
        self.assertEqual(os.listdir(outside), [])

    def test_a_redirected_default_parent_skips_cleanup_and_logs(self):
        home = os.path.join(self.root, "home")
        os.makedirs(home)
        options = Ppk2Options(port="COM7", voltage_mv=3300, retention_days=1)
        with mock.patch.object(
            service_module.os.path, "expanduser", return_value=home
        ):
            service = Ppk2Service(FakeBackend(), options, testbed_id="tb_01")
            self.addCleanup(service.shutdown)
        outside = os.path.join(self.root, "outside")
        self.redirect(outside, os.path.join(home, ".sifli"))
        stale = os.path.join(
            outside,
            "ppk2-artifacts",
            "ppk2",
            service_module._testbed_dir_name("tb_01"),
            "stale",
        )
        os.makedirs(stale, exist_ok=True)

        with self.assertLogs(
            "lab.instruments.ppk2.service", level="WARNING"
        ) as logs:
            service._cleanup_artifacts()
        self.assertTrue(os.path.isdir(stale))
        self.assertTrue(
            any("symbolic link" in line for line in logs.output), logs.output
        )

    def test_a_linked_parent_of_a_custom_artifact_dir_is_not_flagged(self):
        real = os.path.join(self.root, "real-parent")
        os.makedirs(real)
        alias = os.path.join(self.root, "linked-parent")
        self.redirect(real, alias)
        artifacts = os.path.join(alias, "artifacts")
        os.makedirs(artifacts)
        service = Ppk2Service(
            FakeBackend(),
            Ppk2Options(port="COM7", voltage_mv=3300, retention_days=0),
            testbed_id="tb_01",
            artifact_dir=artifacts,
        )
        self.addCleanup(service.shutdown)
        service.claim()
        token = service.start_capture("linked parent")["token"]
        service.stop_capture(token)
        payload = service.wait_capture(token, timeout=5.0)
        self.assertEqual(payload["state"], "done")
        self.assertTrue(
            os.path.isdir(
                os.path.join(
                    real,
                    "artifacts",
                    "ppk2",
                    service_module._testbed_dir_name("tb_01"),
                    token,
                )
            )
        )


class TestArtifactCleanup(ServiceTestCase):
    """Artifact directory naming, retention triggers and cleanup failures."""

    def start_capture(self, service, name="artifact"):
        token = service.start_capture(name)["token"]
        service.stop_capture(token)
        service.wait_capture(token, timeout=5.0)
        return token

    def make_stale(self, path):
        os.makedirs(path, exist_ok=True)
        stale = time.time() - 2 * 86400
        os.utime(path, (stale, stale))

    def test_directory_is_a_prefixed_hash_of_the_testbed_id(self):
        service = self.make_service()
        service.claim()
        token = self.start_capture(service)
        expected = "t_" + hashlib.sha1(b"tb_01").hexdigest()[:16]
        directory = os.path.join(
            self.artifacts, "ppk2", expected, token
        )
        self.assertTrue(os.path.isdir(directory))
        self.assertTrue(os.path.isfile(os.path.join(directory, "raw.f32")))
        with open(os.path.join(directory, "meta.json"), encoding="utf-8") as fh:
            meta = json.load(fh)
        self.assertEqual(meta["testbed_id"], "tb_01")

    def test_dot_testbed_ids_stay_inside_the_ppk2_root(self):
        root = os.path.realpath(os.path.join(self.artifacts, "ppk2"))
        for index, testbed_id in enumerate((".", "..", "../escape")):
            with self.subTest(testbed_id=testbed_id):
                port = f"COM{20 + index}"
                service = self.make_service(
                    backend=FakeBackend(port=port),
                    options=Ppk2Options(port=port, voltage_mv=3300),
                    testbed_id=testbed_id,
                )
                service.claim()
                token = self.start_capture(service)
                directory = service._measurements[token].directory
                self.assertIsNotNone(directory)
                real = os.path.realpath(directory)
                self.assertEqual(os.path.commonpath([root, real]), root)
                self.assertNotEqual(real, root)
                with open(
                    os.path.join(directory, "meta.json"), encoding="utf-8"
                ) as fh:
                    self.assertEqual(json.load(fh)["testbed_id"], testbed_id)

    def test_cleanup_refuses_a_directory_outside_the_ppk2_root(self):
        options = Ppk2Options(port="COM7", voltage_mv=3300, retention_days=1)
        service = self.make_service(options=options)
        outside = os.path.join(self.artifacts, "outside")
        self.make_stale(outside)
        with mock.patch.object(
            service_module, "_testbed_dir_name", return_value=".."
        ):
            service._cleanup_artifacts()
        self.assertTrue(os.path.isdir(outside))

    def test_retention_runs_when_a_capture_starts(self):
        options = Ppk2Options(port="COM7", voltage_mv=3300, retention_days=1)
        service = self.make_service(options=options)
        service.claim()
        old = os.path.join(self.artifact_root(), "stale")
        self.make_stale(old)
        token = service.start_capture("fresh")["token"]
        self.assertFalse(os.path.isdir(old))
        service.close_capture(token)

    def test_retention_runs_when_a_token_is_closed(self):
        options = Ppk2Options(port="COM7", voltage_mv=3300, retention_days=1)
        service = self.make_service(options=options)
        service.claim()
        token = self.start_capture(service)
        old = os.path.join(self.artifact_root(), "stale")
        self.make_stale(old)
        service.close_capture(token)
        self.assertFalse(os.path.isdir(old))

    def test_retention_skips_directories_of_open_tokens(self):
        options = Ppk2Options(port="COM7", voltage_mv=3300, retention_days=1)
        service = self.make_service(options=options)
        service.claim()
        first = self.start_capture(service, "first")
        first_dir = os.path.join(self.artifact_root(), first)
        stale = time.time() - 2 * 86400
        os.utime(first_dir, (stale, stale))
        second = service.start_capture("second")["token"]
        self.assertTrue(os.path.isdir(first_dir))
        service.close_capture(second)
        service.close_capture(first)
        self.assertFalse(os.path.isdir(first_dir))

    def test_a_cleanup_failure_does_not_fail_release(self):
        options = Ppk2Options(port="COM7", voltage_mv=3300, retention_days=1)
        service = self.make_service(options=options)
        service.claim()
        old = os.path.join(self.artifact_root(), "stale")
        self.make_stale(old)
        with mock.patch.object(
            service_module.shutil, "rmtree", side_effect=OSError("locked")
        ):
            with self.assertLogs(
                "lab.instruments.ppk2.service", level="WARNING"
            ) as logs:
                service.release_claim()
        self.assertFalse(service.status()["powered"])
        self.assertTrue(os.path.isdir(old))
        self.assertTrue(any("removing PPK2 artifact" in line for line in logs.output))

    def test_a_scan_failure_does_not_fail_release(self):
        options = Ppk2Options(port="COM7", voltage_mv=3300, retention_days=1)
        service = self.make_service(options=options)
        service.claim()
        old = os.path.join(self.artifact_root(), "stale")
        self.make_stale(old)
        with mock.patch.object(
            service_module.os, "scandir", side_effect=OSError("denied")
        ):
            with self.assertLogs(
                "lab.instruments.ppk2.service", level="WARNING"
            ) as logs:
                service.release_claim()
        self.assertFalse(service.status()["powered"])
        self.assertTrue(os.path.isdir(old))
        self.assertTrue(any("scanning PPK2 artifacts" in line for line in logs.output))


class TestBindingOptions(LabTestCase):
    def parse(self, extra: str):
        return self.make_config(CONFIG.replace("voltage_mv: 3300", extra))

    def test_a_valid_block_is_parsed(self):
        config = self.make_config(CONFIG)
        connection = config.testbeds[0].connections[0]
        self.assertEqual(connection.fixture.name, "ppk2")
        self.assertEqual(connection.options["ppk2"]["port"], "COM7")

    def test_an_unknown_key_is_refused(self):
        with self.assertRaises(ConfigError) as caught:
            self.make_config(CONFIG.replace("voltage_mv: 3300", "voltage_mv: 3300\n          baud: 9600"))
        self.assertIn("unknown option", str(caught.exception))

    def test_voltage_out_of_range_is_refused(self):
        for value in ("voltage_mv: 700", "voltage_mv: 6000", "voltage_mv: 3300.5"):
            with self.subTest(value=value):
                with self.assertRaises(ConfigError):
                    self.parse(value)

    def test_missing_key_is_refused(self):
        for block in ("port: COM7", "voltage_mv: 3300"):
            with self.subTest(block=block):
                with self.assertRaises(ConfigError):
                    self.make_config(
                        CONFIG.replace("port: COM7\n          voltage_mv: 3300", block)
                    )

    def test_the_block_belongs_on_the_ppk2_connection(self):
        wrong = f"""
testbed:
  - id: tb_01
    platform: sf32lb52-lcd_n16r8
    console:
      port: {serial_port_for_test(13)}
    connections:
      - fixture: usb_host
        ppk2:
          port: COM7
          voltage_mv: 3300
"""
        with self.assertRaises(ConfigError):
            self.make_config(wrong)

    def test_the_block_does_not_belong_on_the_testbed(self):
        wrong = f"""
testbed:
  - id: tb_01
    platform: sf32lb52-lcd_n16r8
    console:
      port: {serial_port_for_test(13)}
    ppk2:
      port: COM7
      voltage_mv: 3300
"""
        with self.assertRaises(ConfigError):
            self.make_config(wrong)

    def test_a_ppk2_connection_needs_its_block(self):
        wrong = f"""
testbed:
  - id: tb_01
    platform: sf32lb52-lcd_n16r8
    console:
      port: {serial_port_for_test(13)}
    connections:
      - fixture: ppk2
"""
        with self.assertRaises(ConfigError):
            self.make_config(wrong)

    def test_an_unimplemented_backend_value_is_refused(self):
        with self.assertRaises(ConfigError):
            self.make_config(
                CONFIG.replace(
                    "voltage_mv: 3300", "voltage_mv: 3300\n          backend: ppk2_api"
                )
            )

    def test_capture_and_retention_bounds_are_checked(self):
        for extra in (
            "max_capture_s: 0",
            "max_capture_s: -1",
            "max_capture_s: 1.5",
            f"max_capture_s: {MAX_CAPTURE_S + 1}",
            "retention_days: 0",
            "retention_days: -2",
            f"max_spool_mb: {MIN_MAX_SPOOL_MB - 1}",
            f"max_spool_mb: {MAX_MAX_SPOOL_MB + 1}",
            "max_spool_mb: true",
            "max_spool_mb: 16.5",
            f"max_artifact_mb: {MIN_MAX_ARTIFACT_MB - 1}",
            f"max_artifact_mb: {MAX_MAX_ARTIFACT_MB + 1}",
            "max_artifact_mb: false",
            "max_artifact_mb: 32.5",
        ):
            with self.subTest(extra=extra):
                with self.assertRaises(ConfigError):
                    self.make_config(
                        CONFIG.replace(
                            "voltage_mv: 3300",
                            "voltage_mv: 3300\n          " + extra,
                        )
                    )

    def test_max_capture_s_accepts_its_ceiling(self):
        self.assertEqual(MAX_CAPTURE_S, 3600)
        options = parse_ppk2_options(
            {
                "port": "COM7",
                "voltage_mv": 3300,
                "max_capture_s": MAX_CAPTURE_S,
            }
        )
        self.assertEqual(options.max_capture_s, MAX_CAPTURE_S)
        with self.assertRaises(ConfigError):
            parse_ppk2_options(
                {
                    "port": "COM7",
                    "voltage_mv": 3300,
                    "max_capture_s": MAX_CAPTURE_S + 1,
                }
            )

    def test_an_empty_port_is_refused(self):
        with self.assertRaises(ConfigError):
            self.make_config(CONFIG.replace("port: COM7", 'port: ""'))

    def test_backend_null_is_accepted(self):
        config = self.make_config(
            CONFIG.replace(
                "voltage_mv: 3300", "voltage_mv: 3300\n          backend: null"
            )
        )
        connection = config.testbeds[0].connections[0]
        self.assertIsNone(connection.options["ppk2"]["backend"])

    def test_two_ppk2_connections_are_refused(self):
        duplicate = CONFIG.replace(
            "          voltage_mv: 3300\n",
            "          voltage_mv: 3300\n"
            "      - fixture: ppk2\n"
            "        ppk2:\n"
            "          port: COM9\n"
            "          voltage_mv: 3300\n",
        )
        with self.assertRaises(ConfigError) as caught:
            self.make_config(duplicate)
        self.assertIn("more than once", str(caught.exception))

    def test_a_ppk2_fixture_with_a_parameter_suffix_is_refused(self):
        for value in ("ppk2:xxx", "ppk2@bench"):
            with self.subTest(value=value):
                with self.assertRaises(ConfigError) as caught:
                    self.make_config(
                        CONFIG.replace("- fixture: ppk2", f"- fixture: {value}")
                    )
                self.assertIn("takes no capability", str(caught.exception))

    def test_a_ppk2_port_that_is_the_main_console_is_refused(self):
        win_cfg = CONFIG.replace(f"port: {serial_port_for_test(13)}", "port: COM13")
        with mock.patch("lab.agent.config._host_os", return_value="windows"):
            with self.assertRaises(ConfigError) as caught:
                self.make_config(win_cfg.replace("port: COM7", "port: com13"))
        message = str(caught.exception)
        self.assertIn("ppk2.port", message)
        self.assertIn("console.port", message)

    def test_a_ppk2_port_that_is_a_named_console_is_refused(self):
        conflicting = f"""
testbed:
  - id: tb_01
    platform: sf32lb52-lcd_n16r8
    console:
      port: {serial_port_for_test(13)}
    consoles:
      - {{name: lcpu, port: {serial_port_for_test(15)}}}
    connections:
      - fixture: ppk2
        ppk2:
          port: {serial_port_for_test(15)}
          voltage_mv: 3300
"""
        with self.assertRaises(ConfigError) as caught:
            self.make_config(conflicting)
        message = str(caught.exception)
        self.assertIn("ppk2.port", message)
        self.assertIn("consoles[lcpu].port", message)

    def test_a_ppk2_port_that_is_the_sftool_port_is_refused(self):
        conflicting = f"""
testbed:
  - id: tb_01
    platform: sf32lb52-lcd_n16r8
    console:
      port: {serial_port_for_test(13)}
    flash:
      method: sftool
      port: {serial_port_for_test(17)}
    connections:
      - fixture: ppk2
        ppk2:
          port: {serial_port_for_test(17)}
          voltage_mv: 3300
"""
        with self.assertRaises(ConfigError) as caught:
            self.make_config(conflicting)
        message = str(caught.exception)
        self.assertIn("ppk2.port", message)
        self.assertIn("flash.port", message)

    def test_an_auto_ppk2_port_skips_the_conflict_check(self):
        config = self.make_config(CONFIG.replace("port: COM7", "port: auto"))
        connection = config.testbeds[0].connections[0]
        self.assertEqual(connection.options["ppk2"]["port"], "auto")

    def test_unknown_keys_of_other_types_are_reported_as_strings(self):
        with self.assertRaises(ConfigError) as caught:
            parse_ppk2_options(
                {"port": "COM7", "voltage_mv": 3300, 1: True, "zzz": 1}
            )
        self.assertIn("unknown option", str(caught.exception))
        self.assertIn("1, zzz", str(caught.exception))


class TestRuntimeWiring(LabTestCase):
    def setUp(self) -> None:
        super().setUp()
        with service_module._DEVICE_LOCK:
            service_module._DEVICE_OWNERS.clear()
        self.backend = FakeBackend()
        self.artifacts = self.mkdir("artifacts")
        from lab.agent.testbed import LabManager

        config = self.make_config(CONFIG)
        self.config = config
        self.manager = LabManager(
            config,
            sdk_root=self.root,
            host_factories={
                PPK2_FIXTURE: lambda testbed: Ppk2Service(
                    self.backend,
                    Ppk2Options(port="COM7", voltage_mv=3300),
                    testbed_id=testbed.id,
                    artifact_dir=self.artifacts,
                )
            },
        )
        self.addCleanup(self.manager.shutdown)

    def test_capabilities_are_ungated_but_commands_need_the_allocation(self):
        runtime = self.manager.get("tb_01")
        self.assertTrue(runtime.host_capabilities(PPK2_FIXTURE)["supported"])
        with self.assertRaises(Ppk2NotAllocated):
            runtime.host_for_request(PPK2_FIXTURE)

    def test_allocation_powers_the_board_and_release_powers_it_off(self):
        runtime = allocate_one(
            self.manager,
            role={"platform": "sf32lb52-lcd_n16r8", "fixtures": ["ppk2"]},
        )
        self.assertIn("open", self.backend.calls)
        self.assertEqual(self.backend.calls[-1], "on")
        self.assertTrue(runtime.host_for_request(PPK2_FIXTURE).status()["powered"])
        self.manager.release("tb_01")
        self.assertFalse(self.backend.powered)
        self.assertNotIn("close", self.backend.calls)
        # The port is kept for the next allocation.
        self.assertEqual(self.backend.calls.count("open"), 1)

    def test_a_run_that_did_not_request_the_fixture_cannot_drive_it(self):
        allocate_one(self.manager, role={"platform": "sf32lb52-lcd_n16r8"})
        with self.assertRaises(Ppk2FixtureNotRequested):
            self.manager.get("tb_01").host_for_request(PPK2_FIXTURE)

    def test_shutdown_closes_the_supply_port(self):
        allocate_one(
            self.manager,
            role={"platform": "sf32lb52-lcd_n16r8", "fixtures": ["ppk2"]},
        )
        self.manager.shutdown()
        self.assertIn("close", self.backend.calls)

    def test_a_failed_supply_release_is_retried_by_the_next_release(self):
        allocate_one(
            self.manager,
            role={"platform": "sf32lb52-lcd_n16r8", "fixtures": ["ppk2"]},
        )
        runtime = self.manager.get("tb_01")
        self.backend.power_off_error = Ppk2CaptureFailed("the supply refused")

        with self.assertRaises(TestbedError) as caught:
            self.manager.release("tb_01")
        self.assertIn("failed", str(caught.exception).lower())
        # The board is still marked releasing: it was never powered down, so
        # handing it to the next run would be wrong.
        self.assertTrue(runtime.busy)

        self.manager.release("tb_01")
        self.assertFalse(runtime.busy)
        self.assertFalse(self.backend.powered)

    def test_a_write_failure_on_release_keeps_the_board_releasing(self):
        allocate_one(
            self.manager,
            role={"platform": "sf32lb52-lcd_n16r8", "fixtures": ["ppk2"]},
        )
        runtime = self.manager.get("tb_01")
        self.backend.power_off_error = Ppk2WriteFailed("write timed out")

        with self.assertRaises(TestbedError) as caught:
            self.manager.release("tb_01")
        self.assertIn("write timed out", str(caught.exception))
        self.assertTrue(runtime.busy)
        self.assertTrue(self.backend.powered)

        self.manager.release("tb_01")
        self.assertFalse(runtime.busy)
        self.assertFalse(self.backend.powered)

    def test_a_failed_claim_rolls_the_allocation_back(self):
        from lab.agent.testbed import LabManager

        manager = LabManager(
            self.config,
            sdk_root=self.root,
            host_factories={
                PPK2_FIXTURE: lambda testbed: Ppk2Service(
                    FailingOpenBackend(),
                    Ppk2Options(port="COM8", voltage_mv=3300),
                    testbed_id=testbed.id,
                    artifact_dir=self.artifacts,
                )
            },
        )
        self.addCleanup(manager.shutdown)
        with self.assertRaises(Ppk2Unavailable):
            allocate_one(
                manager,
                role={"platform": "sf32lb52-lcd_n16r8", "fixtures": ["ppk2"]},
            )
        runtime = manager.get("tb_01")
        self.assertIsNone(runtime.holder)
        self.assertFalse(runtime.busy)
        self.assertEqual(runtime._requested_fixtures, [])


class StreamingFakeBackend(FakeBackend):
    """Fake backend exposing ``current_calibration`` and chunked ``on_chunk``."""

    def __init__(
        self,
        *,
        raw_chunks=None,
        elapsed_s: float = 0.01,
        calibration: Optional[Calibration] = None,
        chunk_error: Optional[Exception] = None,
    ) -> None:
        super().__init__(elapsed_s=elapsed_s)
        self._calibration = calibration or Calibration(vdd_mv=3300, calibrated="True")
        if raw_chunks is None:
            frames = [
                (((i & 0xFF) << 24) | ((i & 0x3F) << 18) | 1000).to_bytes(4, "little")
                for i in range(1000)
            ]
            blob = b"".join(frames)
            raw_chunks = [blob[:1500], blob[1500:]]
        self.raw_chunks = list(raw_chunks)
        self.chunk_error = chunk_error
        self.seen_on_chunk = None
        self.seen_retain_chunks = None
        self._stop_error: Optional[Exception] = None

    def current_calibration(self):
        return self._calibration

    def start_capture(self, limit_s=None, *, on_chunk=None, retain_chunks=True):
        self.calls.append("start")
        self.limit_s = limit_s
        self.seen_on_chunk = on_chunk
        self.seen_retain_chunks = retain_chunks
        self._stop_error = None
        self.first_at = time.monotonic()
        if on_chunk is not None:
            for chunk in self.raw_chunks:
                try:
                    if self.chunk_error is not None:
                        raise self.chunk_error
                    on_chunk(chunk)
                except Exception as exc:  # noqa: BLE001 - mirror SampleReader
                    self._stop_error = Ppk2CaptureFailed(
                        f"reading from PPK2 failed: {exc}", link_lost=False
                    )
                    break

    def stop_capture(self):
        self.calls.append("stop")
        if self._stop_error is not None:
            err, self._stop_error = self._stop_error, None
            raise err
        if self.seen_on_chunk is not None and not self.seen_retain_chunks:
            return Capture(
                samples=np.zeros(0, dtype=np.float32),
                elapsed_s=self.elapsed_s,
                sample_rate_hz=SAMPLE_RATE_HZ,
                meta={"spooled": True, "raw_bytes": sum(len(c) for c in self.raw_chunks)},
                logic=None,
                dropped=None,
            )
        return super().stop_capture()


class TestSpooledCaptureAndQuotas(ServiceTestCase):
    def _make_file(self, path: str, size: int, mtime: float) -> None:
        os.makedirs(os.path.dirname(path), mode=0o700, exist_ok=True)
        with open(path, "wb") as handle:
            handle.write(b"\x00" * size)
        os.utime(os.path.dirname(path), (mtime, mtime))

    def test_spooled_capture_retain_samples_writes_artifacts_and_cleans_spool(self):
        backend = StreamingFakeBackend(elapsed_s=0.01)
        service = self.make_service(backend)
        service.claim()
        seen_max_bytes = []
        orig_spooler = service_module.ChunkSpooler

        def _spy_spooler(*args, **kwargs):
            seen_max_bytes.append(kwargs.get("max_total_bytes"))
            return orig_spooler(*args, **kwargs)

        with mock.patch.object(service_module, "ChunkSpooler", side_effect=_spy_spooler):
            started = service.start_capture("streamed", seconds=1.0, retain_samples=True)
        token = started["token"]
        self.assertEqual(seen_max_bytes, [service.options.max_spool_mb * 1024 * 1024])
        self.assertIsNotNone(backend.seen_on_chunk)
        self.assertFalse(backend.seen_retain_chunks)
        service.stop_capture(token)
        result = service.wait_capture(token, timeout=5.0)

        self.assertEqual(result["state"], "done")
        self.assertEqual(result["summary"]["samples"], 1000)
        self.assertEqual(result["summary"]["dropped"], False)
        self.assertEqual(result["artifacts"]["raw"]["size"], 1000 * SAMPLE_BYTES)
        self.assertEqual(result["artifacts"]["logic"]["size"], 1000)

        cap_dir = os.path.join(self.artifact_root(), token)
        self.assertTrue(os.path.isfile(os.path.join(cap_dir, "raw.f32")))
        self.assertTrue(os.path.isfile(os.path.join(cap_dir, "logic.u8")))
        self.assertTrue(os.path.isfile(os.path.join(cap_dir, "meta.json")))
        self.assertFalse(os.path.exists(os.path.join(cap_dir, "spool")))
        with open(os.path.join(cap_dir, "meta.json"), "r", encoding="utf-8") as fh:
            meta = json.load(fh)
        self.assertTrue(meta["capture"]["spooled"])
        self.assertEqual(meta["capture"]["quantile_mode"], "exact")
        self.assertEqual(meta["capture"]["raw_bytes"], 4000)
        raw_blob = service.read_artifact(token, "raw", offset=0, length=4000)
        self.assertEqual(raw_blob["length"], 4000)

    def test_spooled_capture_without_retain_samples_skips_raw_and_logic(self):
        backend = StreamingFakeBackend(elapsed_s=0.01)
        service = self.make_service(backend)
        service.claim()
        started = service.start_capture("summary-only", retain_samples=False)
        token = started["token"]
        service.stop_capture(token)
        result = service.wait_capture(token, timeout=5.0)

        self.assertEqual(result["state"], "done")
        self.assertEqual(result["artifacts"], {})
        self.assertEqual(result["summary"]["samples"], 1000)
        cap_dir = os.path.join(self.artifact_root(), token)
        self.assertFalse(os.path.exists(os.path.join(cap_dir, "raw.f32")))
        self.assertFalse(os.path.exists(os.path.join(cap_dir, "logic.u8")))
        self.assertTrue(os.path.isfile(os.path.join(cap_dir, "meta.json")))
        self.assertFalse(os.path.exists(os.path.join(cap_dir, "spool")))

    def test_spool_quota_error_keeps_link_open_and_cleans_spool(self):
        class OneChunkThenQuotaErrorBackend(StreamingFakeBackend):
            def __init__(self) -> None:
                super().__init__(elapsed_s=0.01)
                self.chunk_files_before_error = 0

            def start_capture(self, limit_s=None, *, on_chunk=None, retain_chunks=True):
                self.calls.append("start")
                self.limit_s = limit_s
                self.seen_on_chunk = on_chunk
                self.seen_retain_chunks = retain_chunks
                self._stop_error = None
                self.first_at = time.monotonic()
                if on_chunk is not None:
                    try:
                        on_chunk(self.raw_chunks[0])
                        raise SpoolError("recording exceeded spool byte limit (1024 bytes)")
                    except Exception as exc:  # noqa: BLE001 - mirror SampleReader
                        self._stop_error = Ppk2CaptureFailed(
                            f"reading from PPK2 failed: {exc}", link_lost=False
                        )

        backend = OneChunkThenQuotaErrorBackend()
        service = self.make_service(backend)
        service.claim()
        started = service.start_capture("quota-hit", retain_samples=True)
        token = started["token"]
        spool_dir = os.path.join(self.artifact_root(), token, "spool")
        # Force the first chunk onto disk before stopping so error cleanup drains real files.
        measurement = service._measurements[token]
        measurement.spooler.drain()
        self.assertGreaterEqual(measurement.spooler.chunk_count(), 1)
        self.assertTrue(os.path.isdir(spool_dir))
        service.stop_capture(token)
        with self.assertRaises(Ppk2CaptureFailed) as ctx:
            service.wait_capture(token, timeout=5.0)
        self.assertFalse(ctx.exception.link_lost)
        self.assertIn("spool byte limit", str(ctx.exception))
        self.assertTrue(service._open)
        cap_dir = os.path.join(self.artifact_root(), token)
        self.assertFalse(os.path.exists(cap_dir))

    def test_spooled_capture_ratio_mismatch_deletes_partial_artifacts(self):
        backend = StreamingFakeBackend(elapsed_s=1.0)
        service = self.make_service(backend)
        service.claim()
        started = service.start_capture("short", retain_samples=True)
        token = started["token"]
        service.stop_capture(token)
        with self.assertRaises(Ppk2CaptureFailed) as ctx:
            service.wait_capture(token, timeout=5.0)
        self.assertEqual(ctx.exception.details["samples"], 1000)
        self.assertEqual(ctx.exception.details["expected_samples"], 100_000)
        cap_dir = os.path.join(self.artifact_root(), token)
        self.assertFalse(os.path.exists(cap_dir))

    def test_spooled_capture_switches_to_streaming_histogram_quantiles(self):
        backend = StreamingFakeBackend(elapsed_s=0.01)
        service = self.make_service(backend)
        service.claim()
        orig_stats = StreamingStats

        def _low_limit_stats(rate, **kwargs):
            return orig_stats(rate, exact_limit=200)

        with mock.patch.object(service_module, "StreamingStats", side_effect=_low_limit_stats):
            started = service.start_capture("hist", retain_samples=True)
            token = started["token"]
            service.stop_capture(token)
            result = service.wait_capture(token, timeout=5.0)
        self.assertEqual(result["state"], "done")
        cap_dir = os.path.join(self.artifact_root(), token)
        with open(os.path.join(cap_dir, "meta.json"), "r", encoding="utf-8") as fh:
            meta = json.load(fh)
        self.assertEqual(meta["capture"]["quantile_mode"], "streaming_histogram")
        self.assertAlmostEqual(
            result["summary"]["p50_ua"],
            result["summary"]["mean_ua"],
            delta=max(1.0, abs(result["summary"]["mean_ua"]) * 0.005),
        )

    def test_lru_eviction_removes_oldest_and_keeps_active_tokens(self):
        options = Ppk2Options(
            port="COM7",
            voltage_mv=3300,
            max_artifact_mb=MIN_MAX_ARTIFACT_MB,
        )
        backend = FakeBackend()
        service = self.make_service(backend, options=options)
        service.claim()
        started = service.start_capture("active")
        active_tok = started["token"]
        service.stop_capture(active_tok)
        service.wait_capture(active_tok, timeout=5.0)

        root = self.artifact_root()
        now = time.time()
        chunk = 14 * 1024 * 1024
        oldest = os.path.join(root, "tok_oldest")
        middle = os.path.join(root, "tok_middle")
        newest = os.path.join(root, "tok_newest")
        self._make_file(os.path.join(oldest, "raw.f32"), chunk, now - 300)
        self._make_file(os.path.join(middle, "raw.f32"), chunk, now - 200)
        self._make_file(os.path.join(newest, "raw.f32"), chunk, now - 100)

        service._cleanup_artifacts()
        self.assertFalse(os.path.exists(oldest))
        self.assertTrue(os.path.exists(middle))
        self.assertTrue(os.path.exists(newest))
        self.assertTrue(os.path.exists(os.path.join(root, active_tok)))

    def test_start_capture_refused_when_active_artifacts_fill_quota(self):
        options = Ppk2Options(
            port="COM7",
            voltage_mv=3300,
            max_artifact_mb=MIN_MAX_ARTIFACT_MB,
        )
        backend = FakeBackend()
        service = self.make_service(backend, options=options)
        service.claim()
        started = service.start_capture("active")
        active_tok = started["token"]
        service.stop_capture(active_tok)
        service.wait_capture(active_tok, timeout=5.0)

        # Fill the active token's directory past max_artifact_mb so LRU cannot evict it.
        active_blob = os.path.join(self.artifact_root(), active_tok, "huge.bin")
        with open(active_blob, "wb") as handle:
            handle.seek(MIN_MAX_ARTIFACT_MB * 1024 * 1024)
            handle.write(b"\x01")

        with self.assertRaises(Ppk2TooLarge) as ctx:
            service.start_capture("blocked")
        self.assertIn("artifact storage", str(ctx.exception))
        self.assertTrue(service._open)
        self.assertIsNone(service._active_token)

    def test_spooled_capture_non_finite_chunk_deletes_partial_artifacts(self):
        backend = StreamingFakeBackend(elapsed_s=0.01)
        service = self.make_service(backend)
        service.claim()
        orig_update = StreamingStats.update

        def _nan_update(stats_self, samples_ua):
            arr = np.asarray(samples_ua, dtype=np.float32).copy()
            if arr.size > 0:
                arr[0] = float("nan")
            return orig_update(stats_self, arr)

        with mock.patch.object(StreamingStats, "update", _nan_update):
            started = service.start_capture("nan-chunk", retain_samples=True)
            token = started["token"]
            service.stop_capture(token)
            with self.assertRaises(Ppk2CaptureFailed) as ctx:
                service.wait_capture(token, timeout=5.0)
        self.assertIn("not finite", str(ctx.exception))
        self.assertEqual(ctx.exception.details["samples"], 1000)
        self.assertFalse(os.path.exists(os.path.join(self.artifact_root(), token)))

    def test_spooled_start_capture_failure_cleans_spool_and_token_dir(self):
        class StartFailingStreamingBackend(StreamingFakeBackend):
            def start_capture(self, limit_s=None, *, on_chunk=None, retain_chunks=True):
                self.calls.append("start")
                raise Ppk2CaptureFailed("start refused", link_lost=False)

        backend = StartFailingStreamingBackend(elapsed_s=0.01)
        service = self.make_service(backend)
        service.claim()
        with self.assertRaises(Ppk2CaptureFailed):
            service.start_capture("fail-start", retain_samples=True)
        self.assertIsNone(service._active_token)
        self.assertTrue(service._open)
        root = self.artifact_root()
        if os.path.isdir(root):
            self.assertEqual(os.listdir(root), [])

    def test_spool_limit_clamped_to_remaining_artifact_quota(self):
        options = Ppk2Options(
            port="COM7",
            voltage_mv=3300,
            max_spool_mb=64,
            max_artifact_mb=MIN_MAX_ARTIFACT_MB,
        )
        backend = StreamingFakeBackend(elapsed_s=0.01)
        service = self.make_service(backend, options=options)
        service.claim()
        seen_max_bytes = []
        orig_spooler = service_module.ChunkSpooler

        def _spy_spooler(*args, **kwargs):
            seen_max_bytes.append(kwargs.get("max_total_bytes"))
            return orig_spooler(*args, **kwargs)

        with mock.patch.object(service_module, "ChunkSpooler", side_effect=_spy_spooler):
            started = service.start_capture("clamped", retain_samples=True)
        token = started["token"]
        expected_cap = int((MIN_MAX_ARTIFACT_MB * 1024 * 1024) / 1.25)
        self.assertEqual(seen_max_bytes, [expected_cap])
        service.stop_capture(token)
        result = service.wait_capture(token, timeout=5.0)
        self.assertEqual(result["state"], "done")

    def test_finish_capture_cleans_spool_before_clearing_active_token(self):
        backend = StreamingFakeBackend(elapsed_s=0.01)
        service = self.make_service(backend)
        service.claim()
        started = service.start_capture("order", retain_samples=True)
        token = started["token"]
        spool_dir = os.path.join(self.artifact_root(), token, "spool")
        spool_exists_at_settle = []
        orig_settle = service._settle_locked

        def _spy_settle(measurement):
            spool_exists_at_settle.append(os.path.exists(spool_dir))
            return orig_settle(measurement)

        with mock.patch.object(service, "_settle_locked", side_effect=_spy_settle):
            service.stop_capture(token)
            result = service.wait_capture(token, timeout=5.0)
        self.assertEqual(result["state"], "done")
        self.assertEqual(spool_exists_at_settle, [False])

    def test_safe_remove_rechecks_active_measurements(self):
        options = Ppk2Options(
            port="COM7",
            voltage_mv=3300,
            retention_days=1,
            max_artifact_mb=MIN_MAX_ARTIFACT_MB,
        )
        service = self.make_service(FakeBackend(), options=options)
        service.claim()
        started = service.start_capture("active-race")
        active_tok = started["token"]
        service.stop_capture(active_tok)
        service.wait_capture(active_tok, timeout=5.0)

        root = self.artifact_root()
        cap_dir = os.path.join(root, active_tok)
        removed = service._safe_remove_artifact_dir(
            testbed_dir=service_module._testbed_dir_name("tb_01"),
            root=root,
            entry_name=active_tok,
            raw_path=cap_dir,
        )
        self.assertFalse(removed)
        self.assertTrue(os.path.isdir(cap_dir))

    def test_write_time_artifact_quota_rolls_back_partial_files(self):
        backend = StreamingFakeBackend(elapsed_s=0.01)
        service = self.make_service(backend)
        service.claim()
        started = service.start_capture("over-write-quota", retain_samples=True)
        token = started["token"]
        service._measurements[token].artifact_quota_bytes = 100
        service.stop_capture(token)
        with self.assertRaises(Ppk2TooLarge):
            service.wait_capture(token, timeout=5.0)
        self.assertFalse(os.path.exists(os.path.join(self.artifact_root(), token)))

    def test_token_redacted_in_errors_and_cleanup_warnings(self):
        backend = StreamingFakeBackend(elapsed_s=0.01)
        service = self.make_service(backend)
        service.claim()
        started = service.start_capture("redact", retain_samples=True)
        token = started["token"]
        with mock.patch.object(
            service_module.StreamingStats,
            "update",
            side_effect=OSError(f"disk error on {os.path.join(self.artifact_root(), token, 'raw.f32')}"),
        ):
            service.stop_capture(token)
            with self.assertRaises(Ppk2CaptureFailed) as ctx:
                service.wait_capture(token, timeout=5.0)
        self.assertNotIn(token, str(ctx.exception))
        self.assertIn("<token>", str(ctx.exception))

        secret_tok = "tok_secret_value_123"
        root = self.artifact_root()
        bad_dir = os.path.join(root, secret_tok)
        os.makedirs(bad_dir, exist_ok=True)
        os.utime(bad_dir, (time.time() - 86400 * 30, time.time() - 86400 * 30))
        with mock.patch.object(
            service_module.shutil, "rmtree", side_effect=OSError(f"locked {bad_dir}")
        ):
            with self.assertLogs(
                "lab.instruments.ppk2.service", level="WARNING"
            ) as logs:
                service._cleanup_artifacts()
        joined = "\n".join(logs.output)
        self.assertNotIn(secret_tok, joined)
        self.assertIn("<token>", joined)

    def test_spooled_capture_allows_linked_ancestor_above_artifact_dir(self):
        real = os.path.join(self.root, "real-spool-parent")
        os.makedirs(real)
        alias = os.path.join(self.root, "linked-spool-parent")
        try:
            os.symlink(real, alias, target_is_directory=True)
        except (OSError, NotImplementedError):
            if os.name != "nt":
                raise
            result = subprocess.run(
                ["cmd", "/c", "mklink", "/J", alias, real],
                capture_output=True,
                text=True,
            )
            if result.returncode != 0:
                self.skipTest(f"cannot create directory redirect: {result.stderr}")
        artifacts = os.path.join(alias, "artifacts")
        os.makedirs(artifacts)
        service = Ppk2Service(
            StreamingFakeBackend(elapsed_s=0.01),
            OPTIONS,
            testbed_id="tb_01",
            artifact_dir=artifacts,
        )
        self.addCleanup(service.shutdown)
        service.claim()
        token = service.start_capture("linked-spool", retain_samples=True)["token"]
        service.stop_capture(token)
        result = service.wait_capture(token, timeout=5.0)
        self.assertEqual(result["state"], "done")
        self.assertFalse(
            os.path.exists(
                os.path.join(
                    real,
                    "artifacts",
                    "ppk2",
                    service_module._testbed_dir_name("tb_01"),
                    token,
                    "spool",
                )
            )
        )

    def test_non_spool_fallback_caps_capture_duration(self):
        options = Ppk2Options(port="COM7", voltage_mv=3300, max_capture_s=600)
        backend = FakeBackend()
        service = self.make_service(backend, options=options)
        service.claim()
        with self.assertRaises(Ppk2Capability):
            service.start_capture("too-long", seconds=121)
        started = service.start_capture("capped")
        self.assertEqual(started["limit_s"], 120.0)
        service.stop_capture(started["token"])
        service.wait_capture(started["token"], timeout=5.0)

    def test_closed_dirs_filling_exact_quota_evict_to_allow_new_capture(self):
        options = Ppk2Options(
            port="COM7",
            voltage_mv=3300,
            max_artifact_mb=MIN_MAX_ARTIFACT_MB,
        )
        service = self.make_service(FakeBackend(), options=options)
        service.claim()
        root = self.artifact_root()
        now = time.time()
        half = (MIN_MAX_ARTIFACT_MB // 2) * 1024 * 1024
        d1 = os.path.join(root, "closed_1")
        d2 = os.path.join(root, "closed_2")
        self._make_file(os.path.join(d1, "raw.f32"), half, now - 200)
        self._make_file(os.path.join(d2, "raw.f32"), half, now - 100)
        started = service.start_capture("after-exact-quota")
        self.assertFalse(os.path.exists(d1))
        self.assertTrue(os.path.exists(d2))
        service.stop_capture(started["token"])
        res = service.wait_capture(started["token"], timeout=5.0)
        self.assertEqual(res["state"], "done")

    def test_non_spool_write_artifacts_enforces_quota(self):
        service = self.make_service(FakeBackend())
        service.claim()
        started = service.start_capture("mem-quota", retain_samples=True)
        tok = started["token"]
        service._measurements[tok].artifact_quota_bytes = 100
        service.stop_capture(tok)
        with self.assertRaises(Ppk2TooLarge):
            service.wait_capture(tok, timeout=5.0)
        self.assertIsNone(service._measurements[tok].directory)
        self.assertFalse(os.path.exists(os.path.join(self.artifact_root(), tok)))
        self.assertFalse(os.path.exists(os.path.join(self.artifact_root(), tok, "raw.f32")))
        self.assertFalse(os.path.exists(os.path.join(self.artifact_root(), tok, "meta.json")))

    def test_non_spool_write_artifacts_cleans_partial_file_on_tofile_error(self):
        orig_asarray = np.asarray

        class _PartialLogic:
            size = 4

            def tofile(self, target):
                with open(target, "wb") as handle:
                    handle.write(b"\x01\x02")
                raise OSError("simulated disk full")

        def _fake_asarray(arr, dtype=None, *args, **kwargs):
            if dtype == np.uint8:
                return _PartialLogic()
            return orig_asarray(arr, dtype=dtype, *args, **kwargs)

        backend = FakeBackend(
            samples=np.array([10.0, 20.0, 30.0, 40.0], dtype=np.float32),
            logic=np.array([0, 1, 0, 1], dtype=np.uint8),
            elapsed_s=4.0 / SAMPLE_RATE_HZ,
        )
        service = self.make_service(backend)
        service.claim()
        started = service.start_capture("partial-logic", retain_samples=True)
        tok = started["token"]
        with mock.patch("numpy.asarray", side_effect=_fake_asarray):
            service.stop_capture(tok)
            with self.assertRaisesRegex(Ppk2CaptureFailed, "simulated disk full"):
                service.wait_capture(tok, timeout=5.0)
        cap_dir = os.path.join(self.artifact_root(), tok)
        self.assertFalse(os.path.exists(os.path.join(cap_dir, "raw.f32")))
        self.assertFalse(os.path.exists(os.path.join(cap_dir, "logic.u8")))
        self.assertFalse(os.path.exists(cap_dir))
        self.assertIsNone(service._measurements[tok].directory)


if __name__ == "__main__":
    unittest.main()
