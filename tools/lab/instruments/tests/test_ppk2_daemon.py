# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Tests for :mod:`lab.instruments.ppk2.daemon` (no real hardware required)."""

from __future__ import annotations

import json
import os
import struct
import threading
import time
import unittest
from unittest import mock
import zipfile

import numpy as np

from _support import InstrumentTestCase
from lab.instruments.ppk2 import daemon as daemon_mod
from lab.instruments.ppk2 import protocol
from lab.instruments.ppk2.base import Capture
from lab.instruments.ppk2.base import SAMPLE_RATE_HZ
from lab.instruments.ppk2.daemon import DeviceLock
from lab.instruments.ppk2.daemon import PpkDaemonAuthError
from lab.instruments.ppk2.daemon import PpkDaemonBusyError
from lab.instruments.ppk2.daemon import PpkDaemonClient
from lab.instruments.ppk2.daemon import PpkDaemonError
from lab.instruments.ppk2.daemon import PpkSessionLostError
from lab.instruments.ppk2.daemon import _PpkDaemon
from lab.instruments.ppk2.daemon import resolve_session
from lab.instruments.ppk2.daemon import run_streaming_trigger
from lab.instruments.ppk2.daemon import serve_daemon
from lab.instruments.ppk2.daemon import validate_capture_name


def _make_raw_frames(count: int, *, adc: int = 200, rng: int = 0, logic_fn=None) -> bytes:
    """Build valid 4-byte little-endian PPK2 frames with wrapping 6-bit counter."""
    words = []
    for idx in range(count):
        cur_adc = adc(idx) if callable(adc) else adc
        cur_rng = rng(idx) if callable(rng) else rng
        ctr = idx & 0x3F
        logic = int(logic_fn(idx)) if callable(logic_fn) else 0
        word = (cur_adc & 0x3FFF) | ((cur_rng & 0x7) << 14) | (ctr << 18) | ((logic & 0xFF) << 24)
        words.append(word)
    return struct.pack(f"<{len(words)}I", *words)


class FakeDaemonBackend:
    """Thread-safe fake PPK2 backend supporting on_chunk streaming and direct return."""

    def __init__(self, *, stream_bytes: bytes = b"", chunk_size: int = 256) -> None:
        self.calls = []
        self._voltage_mv = 3300
        self._powered = False
        self._cal = protocol.Calibration(vdd_mv=3300)
        self.stream_bytes = stream_bytes
        self.chunk_size = chunk_size
        self._reader_thread = None
        self._stop_ev = threading.Event()
        self._armed = False

    def capabilities(self):
        return {
            "supported": True,
            "backend": "fake",
            "port": "COM99",
            "serial_number": "SN123456",
            "calibrated": True,
            "powered": self._powered,
            "digital_channels": 8,
        }

    def current_calibration(self):
        return self._cal.at_voltage(self._voltage_mv)

    def power_on(self):
        self._powered = True
        self.calls.append(("power_on",))

    def power_off(self):
        self._powered = False
        self.calls.append(("power_off",))

    def set_voltage(self, mv):
        self._voltage_mv = int(mv)
        self.calls.append(("set_voltage", int(mv)))
        return 1

    def start_capture(self, limit_s=None, *, on_chunk=None, retain_chunks=True):
        self._armed = True
        self._stop_ev.clear()
        self.calls.append(("start_capture", limit_s, retain_chunks))
        if on_chunk is not None and self.stream_bytes:
            def _feed():
                pos = 0
                while not self._stop_ev.is_set() and pos < len(self.stream_bytes):
                    chunk = self.stream_bytes[pos : pos + self.chunk_size]
                    pos += self.chunk_size
                    keep = on_chunk(chunk)
                    if keep is False:
                        return
                    time.sleep(0.001)

            self._reader_thread = threading.Thread(target=_feed, daemon=True)
            self._reader_thread.start()

    def wait_for_sampling(self, timeout):
        return time.monotonic()

    def stop_capture(self):
        self._stop_ev.set()
        if self._reader_thread is not None:
            self._reader_thread.join(timeout=2.0)
            self._reader_thread = None
        self._armed = False
        self.calls.append(("stop_capture",))
        samples = np.full(200, 25.0, dtype=np.float32)
        logic = np.zeros(200, dtype=np.uint8)
        return Capture(
            samples=samples,
            elapsed_s=len(samples) / float(SAMPLE_RATE_HZ),
            sample_rate_hz=SAMPLE_RATE_HZ,
            meta={},
            logic=logic,
            dropped=False,
        )


class TestValidationAndLock(InstrumentTestCase):
    def test_validate_capture_name(self):
        self.assertEqual(validate_capture_name("gpio_adv"), "gpio_adv")
        self.assertEqual(validate_capture_name("run-1.test"), "run-1.test")
        for bad in ("", "../evil", "a/b", "a\\b", "CON", "nul.ppk2", ".hidden"):
            with self.assertRaises(ValueError, msg=bad):
                validate_capture_name(bad)

    def test_device_lock_mutual_exclusion(self):
        lock1 = DeviceLock("sn:ABC123", session_dir=self.root)
        lock2 = DeviceLock("sn:ABC123", session_dir=self.root)
        lock1.acquire()
        try:
            with self.assertRaises(PpkDaemonBusyError):
                lock2.acquire()
        finally:
            lock1.release()
        lock2.acquire()
        lock2.release()

    def test_stale_session_cleaned_up_without_auto_repower(self):
        stale = {
            "version": 1,
            "session_id": "ppk-dead01",
            "pid": 99999999,
            "host": "127.0.0.1",
            "tcp_port": 1,
            "token": "secret-token",
        }
        path = os.path.join(self.root, "ppk-dead01.json")
        with open(path, "w", encoding="utf-8") as handle:
            json.dump(stale, handle)
        with self.assertRaises(PpkSessionLostError):
            resolve_session(session_dir=self.root)
        self.assertFalse(os.path.exists(path))

    def test_redirect_ancestor_rejected_for_new_child_and_export(self):
        ancestor = os.path.join(self.root, "ancestor")
        os.makedirs(ancestor)
        new_child = os.path.join(ancestor, "new_child")
        norm_ancestor = os.path.normpath(os.path.abspath(ancestor))
        real_is_redirect = daemon_mod._is_redirect

        def _fake_redirect(p: str) -> bool:
            if os.path.normpath(os.path.abspath(p)) == norm_ancestor:
                return True
            return real_is_redirect(p)

        with mock.patch.object(daemon_mod, "_is_redirect", side_effect=_fake_redirect):
            with self.assertRaises(PpkDaemonError):
                daemon_mod._ensure_safe_dir(new_child)
            with self.assertRaises(PpkDaemonError):
                daemon_mod.export_capture_bundle(
                    new_child,
                    "cap",
                    np.full(10, 5.0, dtype=np.float32),
                    SAMPLE_RATE_HZ,
                    {"name": "cap"},
                )
        self.assertFalse(os.path.exists(new_child))

        # Also test with a real symlink when the OS grants symlink privileges.
        target = os.path.join(self.root, "real_target")
        link = os.path.join(self.root, "link_dir")
        os.makedirs(target)
        try:
            os.symlink(target, link, target_is_directory=True)
        except (OSError, NotImplementedError):
            pass
        else:
            with self.assertRaises(PpkDaemonError):
                daemon_mod._ensure_safe_dir(os.path.join(link, "nested"))

    def test_reject_windows_unc_or_device_extended_drive(self):
        with mock.patch.object(daemon_mod.os, "name", "nt"):
            daemon_mod._reject_windows_unc_or_device(r"\\?\C:\temp\ppk")
            with self.assertRaises(ValueError):
                daemon_mod._reject_windows_unc_or_device(r"\\?\1:\temp\ppk")
            with self.assertRaises(ValueError):
                daemon_mod._reject_windows_unc_or_device(r"\\server\share\ppk")
            with self.assertRaises(ValueError):
                daemon_mod._reject_windows_unc_or_device(r"\\.\pipe\ppk")

    def test_spawn_daemon_accepts_windows_shim_pid_with_valid_nonce(self):
        import hashlib
        import io

        captured_nonce = {}

        class _FakeStdin(io.BytesIO):
            def write(self, b):
                captured_nonce["raw"] = bytes(b).decode("ascii").strip()
                return super().write(b)

        class _FakeProc:
            def __init__(self, cmd, **_kw):
                self.pid = os.getpid() + 50000  # simulates launcher shim PID != child PID
                self.returncode = None
                self.killed = False
                self.stdin = _FakeStdin()
                self._sid = next(
                    a.split("=", 1)[1] for a in cmd if a.startswith("--session-id=")
                )

            def poll(self):
                return self.returncode

            def kill(self):
                self.killed = True
                self.returncode = -9

        def _fake_popen(cmd, **kw):
            proc = _FakeProc(cmd, **kw)
            orig_close = proc.stdin.close

            def _write_record_on_close():
                orig_close()
                digest = hashlib.sha256(
                    captured_nonce["raw"].encode("ascii")
                ).hexdigest()
                rec = {
                    "version": 1,
                    "session_id": proc._sid,
                    "pid": os.getpid(),  # distinct live child PID
                    "host": "127.0.0.1",
                    "tcp_port": 12345,
                    "token": "tok_shim",
                    "spawn_digest": digest,
                }
                with open(
                    os.path.join(self.root, f"{proc._sid}.json"), "w", encoding="utf-8"
                ) as handle:
                    json.dump(rec, handle)

            proc.stdin.close = _write_record_on_close
            return proc

        t0 = time.monotonic()
        with mock.patch.object(daemon_mod.os, "name", "nt"), \
             mock.patch.object(daemon_mod, "_pid_alive", return_value=True) as mock_alive, \
             mock.patch.object(daemon_mod.subprocess, "Popen", side_effect=_fake_popen), \
             mock.patch.object(daemon_mod.PpkDaemonClient, "request", return_value={"session_id": "ok"}):
            res = daemon_mod.spawn_daemon(session_dir=self.root)
        mock_alive.assert_called_with(os.getpid())
        self.assertLess(time.monotonic() - t0, 2.0)
        self.assertEqual(res["session_id"], "ok")
        # _strip_secret must drop spawn_digest alongside token.
        stripped = daemon_mod._strip_secret({"session_id": "x", "token": "t", "spawn_digest": "d"})
        self.assertNotIn("spawn_digest", stripped)
        self.assertNotIn("token", stripped)

    def test_spawn_daemon_timeout_keeps_record_when_close_fails_and_pid_alive(self):
        import hashlib
        import io

        sid_holder = {}
        captured_nonce = {}
        root = self.root

        class _CaptureStdin(io.BytesIO):
            def write(self, b):
                captured_nonce["raw"] = b.decode("ascii").strip()
                return super().write(b)

        class _FakeProc:
            def __init__(self, cmd, **_kw):
                self.pid = 999999  # launcher shim
                self.returncode = None
                self.stdin = _CaptureStdin()
                self._sid = next(
                    a.split("=", 1)[1] for a in cmd if a.startswith("--session-id=")
                )
                sid_holder["sid"] = self._sid

            def poll(self):
                return self.returncode

            def kill(self):
                self.returncode = -9

        def _fake_popen(cmd, **kw):
            proc = _FakeProc(cmd, **kw)
            orig_close = proc.stdin.close

            def _write_record_on_close():
                orig_close()
                digest = hashlib.sha256(captured_nonce["raw"].encode("ascii")).hexdigest()
                rec = {
                    "version": 1,
                    "session_id": proc._sid,
                    "pid": os.getpid(),
                    "host": "127.0.0.1",
                    "tcp_port": 12345,
                    "token": "tok_alive",
                    "spawn_digest": digest,
                }
                with open(os.path.join(root, f"{proc._sid}.json"), "w", encoding="utf-8") as fh:
                    json.dump(rec, fh)

            proc.stdin.close = _write_record_on_close
            return proc

        with mock.patch.object(daemon_mod.os, "name", "nt"), \
             mock.patch.object(daemon_mod, "START_TIMEOUT_S", 0.05), \
             mock.patch.object(daemon_mod, "_POLL_S", 0.01), \
             mock.patch.object(daemon_mod, "_pid_alive", return_value=True), \
             mock.patch.object(daemon_mod.subprocess, "Popen", side_effect=_fake_popen), \
             mock.patch.object(daemon_mod.PpkDaemonClient, "request", side_effect=PpkSessionLostError("timeout")):
            with self.assertRaisesRegex(PpkDaemonError, "did not start"):
                daemon_mod.spawn_daemon(session_dir=self.root)
        self.assertTrue(os.path.isfile(os.path.join(self.root, f"{sid_holder['sid']}.json")))

    def test_spawn_daemon_rejects_mismatched_nonce_fast(self):
        import io

        killed_holder = []
        root = self.root

        class _FakeProc:
            def __init__(self, cmd, **_kw):
                self.pid = os.getpid()
                self.returncode = None
                self.stdin = io.BytesIO()
                self._sid = next(
                    a.split("=", 1)[1] for a in cmd if a.startswith("--session-id=")
                )
                rec = {
                    "version": 1,
                    "session_id": self._sid,
                    "pid": os.getpid(),
                    "host": "127.0.0.1",
                    "tcp_port": 12345,
                    "token": "tok_bad",
                    "spawn_digest": "0" * 64,
                }
                with open(
                    os.path.join(root, f"{self._sid}.json"), "w", encoding="utf-8"
                ) as handle:
                    json.dump(rec, handle)

            def poll(self):
                return self.returncode

            def kill(self):
                killed_holder.append(True)
                self.returncode = -9

        t0 = time.monotonic()
        with mock.patch.object(daemon_mod.subprocess, "Popen", side_effect=_FakeProc):
            with self.assertRaisesRegex(PpkDaemonError, "does not match spawned daemon"):
                daemon_mod.spawn_daemon(session_dir=self.root)
        self.assertLess(time.monotonic() - t0, 2.0)
        self.assertTrue(killed_holder)


class TestDaemonServer(InstrumentTestCase):
    def _start_server(self, backend, *, on_exit="power-off", chunk_flush_bytes=512, sleeper=None):
        token = "tok_test_secret_123456"
        daemon = _PpkDaemon(
            backend,
            session_id="ppk-unit1",
            token=token,
            on_exit=on_exit,
            session_dir=self.root,
            chunk_flush_bytes=chunk_flush_bytes,
            sleeper=sleeper or (lambda _s: None),
        )
        holder = {}

        def _run():
            holder["record"] = serve_daemon(
                daemon, session_dir=self.root, write_session_file=True
            )

        thread = threading.Thread(target=_run, daemon=True)
        thread.start()
        sess_path = os.path.join(self.root, "ppk-unit1.json")
        deadline = time.monotonic() + 5.0
        while not os.path.isfile(sess_path) and time.monotonic() < deadline:
            time.sleep(0.01)
        with open(sess_path, "r", encoding="utf-8") as handle:
            record = json.load(handle)
        client = PpkDaemonClient(record)
        return daemon, client, thread

    def test_token_auth_rejects_bad_token_without_leak(self):
        backend = FakeDaemonBackend()
        daemon, client, thread = self._start_server(backend)
        try:
            bad = PpkDaemonClient(
                {
                    "session_id": "ppk-unit1",
                    "host": client.host,
                    "tcp_port": client.tcp_port,
                    "token": "wrong-token",
                }
            )
            with self.assertRaises(PpkDaemonAuthError) as ctx:
                bad.request("status")
            self.assertNotIn("tok_test_secret_123456", str(ctx.exception))

            # Non-ASCII token must yield unauthorized (never TypeError).
            bad_unicode = PpkDaemonClient(
                {
                    "session_id": "ppk-unit1",
                    "host": client.host,
                    "tcp_port": client.tcp_port,
                    "token": "é-non-ascii",
                }
            )
            with self.assertRaises(PpkDaemonAuthError):
                bad_unicode.request("status")

            # Non-loopback host must be refused by client before connecting.
            with self.assertRaises(PpkDaemonError):
                PpkDaemonClient(
                    {
                        "session_id": "ppk-unit1",
                        "host": "10.0.0.1",
                        "tcp_port": 1234,
                        "token": "x",
                    }
                )

            st = client.request("status")
            self.assertEqual(st["session_id"], "ppk-unit1")
            self.assertEqual(st["serial_number"], "SN123456")
        finally:
            client.request("close")
            thread.join(timeout=5.0)

    def test_start_mark_stop_spool_and_leave_power_on(self):
        raw = _make_raw_frames(600, adc=300)  # 2400 bytes -> >= 4 chunks @ 512 B
        backend = FakeDaemonBackend(stream_bytes=raw, chunk_size=256)
        daemon, client, thread = self._start_server(
            backend, on_exit="power-off", chunk_flush_bytes=512
        )
        save_dir = os.path.join(self.root, "saved")
        closed_sent = False
        try:
            client.request("on", voltage_mv=3800)
            start_res = client.request("start", name="gpio_adv", max_seconds=60.0)
            self.assertTrue(start_res["recording"])

            # Poll with timeout instead of fixed sleep.
            deadline = time.monotonic() + 5.0
            st = client.request("status")
            while (st["recording"]["chunk_count"] < 2) and time.monotonic() < deadline:
                time.sleep(0.01)
                st = client.request("status")
            self.assertEqual(st["recording"]["name"], "gpio_adv")
            self.assertGreaterEqual(st["recording"]["chunk_count"], 2)

            # Mutating supply operations are refused while recording.
            with self.assertRaises(PpkDaemonBusyError):
                client.request("voltage", voltage_mv=3300)
            with self.assertRaises(PpkDaemonBusyError):
                client.request("off")

            # Invalid export format on stop must NOT discard the active recording.
            with self.assertRaises(PpkDaemonError):
                client.request("stop", save_dir=save_dir, formats=["bogus"])
            self.assertIsNotNone(client.request("status")["recording"])

            mark = client.request("mark", name="connected", note="ble link up")
            self.assertEqual(mark["name"], "connected")

            stop_res = client.request(
                "stop",
                save_dir=save_dir,
                formats=["ppk2", "json", "csv", "raw"],
                include_logic=True,
            )
            # stop MUST leave DUT powered (neither status nor backend calls power_off)!
            self.assertTrue(client.request("status")["powered"])
            self.assertNotIn(("power_off",), backend.calls)
            self.assertEqual(stop_res["name"], "gpio_adv")
            self.assertEqual(stop_res["samples"], 600)
            self.assertFalse(stop_res["dropped"])
            self.assertEqual(stop_res["marks"][0]["name"], "connected")
            self.assertGreaterEqual(stop_res["spool"]["chunk_count"], 2)

            for ext in ("ppk2", "json", "csv", "raw"):
                fpath = os.path.join(save_dir, f"gpio_adv.{ext}")
                self.assertTrue(os.path.isfile(fpath), fpath)
                self.assertEqual(stop_res["exported"][ext], fpath)
            self.assertTrue(zipfile.is_zipfile(os.path.join(save_dir, "gpio_adv.ppk2")))
            with open(os.path.join(save_dir, "gpio_adv.json"), "r", encoding="utf-8") as handle:
                meta = json.load(handle)
            self.assertEqual(meta["voltage_mv"], 3800)
            self.assertEqual(meta["marks"][0]["name"], "connected")

            # Close honors on_exit="power-off".
            closed = client.request("close")
            closed_sent = True
            self.assertTrue(closed["closed"])
            self.assertIs(closed["powered"], False)
        finally:
            if not closed_sent and thread.is_alive():
                try:
                    client.request("close")
                except PpkSessionLostError:
                    pass
            thread.join(timeout=5.0)
        self.assertIn(("power_off",), backend.calls)

    def test_close_keep_power(self):
        backend = FakeDaemonBackend()
        _daemon, client, thread = self._start_server(backend, on_exit="keep")
        try:
            client.request("on", voltage_mv=3300)
            closed = client.request("close")
            self.assertIs(closed["powered"], True)
        finally:
            thread.join(timeout=5.0)
        self.assertNotIn(("power_off",), backend.calls)

    def test_measure_settle_and_skip_first(self):
        sleeps = []
        backend = FakeDaemonBackend()
        _daemon, client, thread = self._start_server(
            backend, on_exit="power-off", sleeper=sleeps.append
        )
        try:
            res = client.request(
                "measure",
                name="boot_check",
                seconds=0.002,
                settle_s=0.1,
                skip_first_s=0.0005,
                voltage_mv=3600,
                power_on=True,
            )
            self.assertEqual(res["samples"], 150)
            self.assertEqual(res["full_window"]["samples"], 200)
            self.assertEqual(res["voltage_mv"], 3600)
            self.assertEqual(sleeps[0], 0.1)
        finally:
            client.request("close")
            thread.join(timeout=5.0)


class TestStreamingTrigger(InstrumentTestCase):
    def test_current_and_digital_streaming_triggers(self):
        # Digital D0 rising edge at sample 100.
        raw_dig = _make_raw_frames(
            400, adc=100, logic_fn=lambda i: 0x01 if 100 <= i < 200 else 0x00
        )
        backend_dig = FakeDaemonBackend(stream_bytes=raw_dig, chunk_size=128)
        res_dig = run_streaming_trigger(
            backend_dig,
            {
                "kind": "digital",
                "channel": "D0",
                "edge": "rising",
                "pre_trigger_ms": 0.2,   # 20 samples @ 100 kHz
                "post_trigger_ms": 0.5,  # 50 samples @ 100 kHz
                "timeout_s": 2.0,
                "repeat": 1,
            },
        )
        self.assertEqual(res_dig["trigger_mode"], "host_streaming")
        self.assertEqual(res_dig["triggers"][0]["trigger_sample"], 100)
        self.assertEqual(res_dig["samples_ua"].size, 70)

        # Current rising edge across 500 uA with raw ADC jump at sample 120.
        raw_cur = _make_raw_frames(
            400, adc=lambda i: 100 if i < 120 else 5000, rng=0
        )
        backend_cur = FakeDaemonBackend(stream_bytes=raw_cur, chunk_size=128)
        res_cur = run_streaming_trigger(
            backend_cur,
            {
                "kind": "current",
                "threshold_ua": 100.0,
                "hysteresis_ua": 20.0,
                "edge": "rising",
                "pre_trigger_ms": 0.1,
                "post_trigger_ms": 0.3,
                "timeout_s": 2.0,
                "repeat": 1,
            },
        )
        self.assertEqual(res_cur["trigger_mode"], "host_streaming")
        self.assertEqual(len(res_cur["triggers"]), 1)
        self.assertEqual(res_cur["samples_ua"].size, 40)

    def test_streaming_trigger_offset_early_and_repeat_no_ghost(self):
        # 1-byte leading garbage before valid frames: align must recover D0 rising edge.
        raw_shifted = b"\xAA" + _make_raw_frames(
            400, adc=100, logic_fn=lambda i: 0x01 if 150 <= i < 250 else 0x00
        )
        res_shift = run_streaming_trigger(
            FakeDaemonBackend(stream_bytes=raw_shifted, chunk_size=128),
            {
                "kind": "digital",
                "channel": "D0",
                "edge": "rising",
                "pre_trigger_ms": 0.2,
                "post_trigger_ms": 0.5,
                "timeout_s": 2.0,
            },
        )
        self.assertEqual(res_shift["triggers"][0]["trigger_sample"], 150)

        # Early trigger at sample 5 with pre_n=20, post_n=50 -> 5 + 50 = 55 samples (not 70).
        raw_early = _make_raw_frames(
            300, adc=100, logic_fn=lambda i: 0x01 if i >= 5 else 0x00
        )
        res_early = run_streaming_trigger(
            FakeDaemonBackend(stream_bytes=raw_early, chunk_size=128),
            {
                "kind": "digital",
                "channel": "D0",
                "edge": "rising",
                "pre_trigger_ms": 0.2,
                "post_trigger_ms": 0.5,
                "timeout_s": 2.0,
            },
        )
        self.assertEqual(res_early["triggers"][0]["trigger_sample"], 5)
        self.assertEqual(res_early["samples_ua"].size, 55)

        # Pulse [150..155] inside active window of rising edge at 150 must NOT cause
        # a ghost trigger at 170 when edge='both' and repeat=2.
        raw_pulse = _make_raw_frames(
            300, adc=100, logic_fn=lambda i: 0x01 if 150 <= i <= 155 else 0x00
        )
        res_rep = run_streaming_trigger(
            FakeDaemonBackend(stream_bytes=raw_pulse, chunk_size=128),
            {
                "kind": "digital",
                "channel": "D0",
                "edge": "both",
                "pre_trigger_ms": 0.1,
                "post_trigger_ms": 0.2,
                "timeout_s": 0.2,
                "repeat": 2,
            },
        )
        self.assertEqual([t["trigger_sample"] for t in res_rep["triggers"]], [150])

    def test_streaming_trigger_timeout(self):
        raw_flat = _make_raw_frames(100, adc=10, logic_fn=lambda _i: 0)
        backend = FakeDaemonBackend(stream_bytes=raw_flat, chunk_size=64)
        with self.assertRaisesRegex(PpkDaemonError, "did not fire"):
            run_streaming_trigger(
                backend,
                {
                    "kind": "digital",
                    "channel": "D0",
                    "edge": "rising",
                    "pre_trigger_ms": 0.1,
                    "post_trigger_ms": 0.2,
                    "timeout_s": 0.15,
                },
            )

    def test_measure_skip_first_keeps_full_waveform_and_trimmed_stats(self):
        from lab.instruments.ppk2.file import load_raw

        raw = _make_raw_frames(2000, adc=200)
        backend = FakeDaemonBackend(stream_bytes=raw, chunk_size=256)
        daemon = _PpkDaemon(
            backend,
            session_id="ppk-trim1",
            token="tok_trim",
            session_dir=self.root,
            sleeper=lambda _s: None,
        )
        out_dir = os.path.join(self.root, "trim_out")
        res = daemon.handle(
            "measure",
            {
                "seconds": 0.002,
                "skip_first_s": 0.0005,
                "save_dir": out_dir,
                "name": "trimmed",
                "formats": ["raw", "json"],
            },
        )
        loaded = load_raw(res["exported"]["raw"], sample_rate_hz=100_000)
        self.assertEqual(loaded.samples_ua.size, 200)
        self.assertEqual(res["samples"], 150)
        self.assertEqual(res["full_window"]["samples"], 200)
        self.assertEqual(res["skip_first_s"], 0.0005)

    def test_spooler_drain_timeout_raises_and_preserves_spool(self):
        spool_root = os.path.join(self.root, "sp_root")
        spool_dir = os.path.join(spool_root, "cap1")
        spooler = daemon_mod._ChunkSpooler(spool_root, spool_dir, flush_bytes=4)
        with mock.patch.object(spooler._writer, "join", return_value=None), \
             mock.patch.object(spooler._writer, "is_alive", return_value=True):
            with self.assertRaisesRegex(PpkDaemonError, "did not finish"):
                spooler._drain()
            spooler.cleanup()
            self.assertTrue(os.path.isdir(spool_dir))
        # Let real writer exit cleanly before tempdir cleanup.
        spooler._write_q.put(None, timeout=2.0)
        spooler._writer.join(timeout=5.0)
        spooler.cleanup()

    def test_start_max_seconds_auto_stops_cleanly_for_stop_export(self):
        raw = _make_raw_frames(400, adc=250)
        backend = FakeDaemonBackend(stream_bytes=raw, chunk_size=128)
        stop_calls = []
        stopped_ev = threading.Event()
        orig_stop = backend.stop_capture

        def _spy_stop():
            stop_calls.append(1)
            try:
                return orig_stop()
            finally:
                stopped_ev.set()

        daemon = _PpkDaemon(
            backend,
            session_id="ppk-auto1",
            token="tok_auto",
            session_dir=self.root,
        )
        with mock.patch.object(backend, "stop_capture", side_effect=_spy_stop):
            daemon.handle("start", {"name": "auto_cap", "max_seconds": 0.08})
            self.assertTrue(
                stopped_ev.wait(timeout=1.0),
                "max_seconds timer did not auto-stop backend",
            )
            # Wait for _auto_stop to finish recording auto_stopped under _action_lock.
            with daemon._action_lock:
                pass
            self.assertEqual(len(stop_calls), 1)
            out_dir = os.path.join(self.root, "auto_out")
            res = daemon.handle("stop", {"save_dir": out_dir, "formats": ["raw", "json"]})
        self.assertEqual(res["samples"], 400)
        self.assertTrue(os.path.isfile(res["exported"]["raw"]))
        self.assertEqual(len(stop_calls), 1)

    def test_auto_stopped_recording_participates_in_idle_shutdown(self):
        raw = _make_raw_frames(200, adc=250)
        backend = FakeDaemonBackend(stream_bytes=raw, chunk_size=128)
        stopped_ev = threading.Event()
        orig_stop = backend.stop_capture

        def _spy_stop():
            try:
                return orig_stop()
            finally:
                stopped_ev.set()

        daemon = _PpkDaemon(
            backend,
            session_id="ppk-idle1",
            token="tok_idle",
            session_dir=self.root,
            idle_timeout_s=1.0,
            on_exit="power-off",
        )
        daemon.handle("on", {})
        with mock.patch.object(backend, "stop_capture", side_effect=_spy_stop):
            daemon.handle("start", {"name": "idle_cap", "max_seconds": 0.05})
            spool_dir = daemon._recording["spooler"].spool_dir
            with daemon._state_lock:
                # Simulate a long capture whose last RPC predates idle_timeout_s.
                daemon._last_activity -= 10.0
            self.assertTrue(
                stopped_ev.wait(timeout=1.0),
                "max_seconds timer did not auto-stop backend",
            )
            with daemon._action_lock:
                pass
        rec_status = daemon.status()["recording"]
        self.assertTrue(rec_status["auto_stopped"])
        recorded_elapsed = daemon._recording["elapsed_s"]
        self.assertIsNotNone(recorded_elapsed)
        self.assertEqual(rec_status["elapsed_s"], recorded_elapsed)
        # Advance started_mono backwards; elapsed_s must stay frozen at recorded value.
        with daemon._state_lock:
            daemon._recording["started_mono"] -= 5.0
        self.assertEqual(daemon.status()["recording"]["elapsed_s"], recorded_elapsed)
        # Auto-stop refreshed _last_activity so a caller still has an idle window.
        self.assertFalse(daemon.check_idle_expired())
        with daemon._state_lock:
            daemon._last_activity -= daemon.idle_timeout_s + 0.5
        self.assertTrue(daemon.check_idle_expired())
        self.assertTrue(daemon.close_if_idle())
        self.assertTrue(daemon._closed)
        self.assertFalse(daemon._powered)
        self.assertFalse(os.path.exists(spool_dir))

    def test_auto_stop_error_refreshes_idle_and_allows_close(self):
        raw = _make_raw_frames(200, adc=250)
        backend = FakeDaemonBackend(stream_bytes=raw, chunk_size=128)
        stopped_ev = threading.Event()

        def _failing_stop():
            try:
                raise RuntimeError("simulated stop failure")
            finally:
                stopped_ev.set()

        daemon = _PpkDaemon(
            backend,
            session_id="ppk-idle2",
            token="tok_idle2",
            session_dir=self.root,
            idle_timeout_s=1.0,
            on_exit="power-off",
        )
        daemon.handle("on", {})
        with mock.patch.object(backend, "stop_capture", side_effect=_failing_stop):
            daemon.handle("start", {"name": "err_cap", "max_seconds": 0.05})
            spool_dir = daemon._recording["spooler"].spool_dir
            with daemon._state_lock:
                daemon._last_activity -= 10.0
            self.assertTrue(
                stopped_ev.wait(timeout=1.0),
                "max_seconds timer did not fire",
            )
            with daemon._action_lock:
                pass
        rec_status = daemon.status()["recording"]
        self.assertTrue(rec_status["auto_stopped"])
        self.assertIsNotNone(daemon._recording["auto_stop_error"])
        self.assertEqual(rec_status["elapsed_s"], daemon._recording["elapsed_s"])
        self.assertFalse(daemon.check_idle_expired())
        with daemon._state_lock:
            daemon._last_activity -= daemon.idle_timeout_s + 0.5
        self.assertTrue(daemon.check_idle_expired())
        self.assertTrue(daemon.close_if_idle())
        self.assertTrue(daemon._closed)
        self.assertFalse(daemon._powered)
        self.assertFalse(os.path.exists(spool_dir))


if __name__ == "__main__":
    unittest.main()
