#!/usr/bin/env python
#
# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
#
# SPDX-License-Identifier: Apache-2.0
"""Tests for ``sdk.py ppk`` (local and remote, no hardware).

Uses fake local backends, a temporary debug lease file, and an ephemeral
loopback HTTP server stubbing Lab Agent routes so no test touches a real COM
port, port 8760, or ``~/.sifli/debug-leases.json``.
"""

from __future__ import annotations

import base64
import json
import os
import struct
import subprocess
import sys
import tempfile
import threading
import unittest
import zipfile
from contextlib import contextmanager
from http.server import BaseHTTPRequestHandler
from http.server import ThreadingHTTPServer
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

from click.testing import CliRunner

ROOT = Path(__file__).resolve().parents[2]
TOOLS_DIR = ROOT / "tools"
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

from sdk_py_actions import ppk_ext  # noqa: E402
from sdk_py_actions.cli.context import SdkConfig  # noqa: E402
from sdk_py_actions.cli.registry import CommandRegistry  # noqa: E402
from sdk_py_actions.errors import FatalError  # noqa: E402
from sdk_py_actions.errors import UsageError  # noqa: E402
from sdk_py_actions.instruments import ppk as ppk_impl  # noqa: E402


def build_cli():
    registry = CommandRegistry(api_version=2)
    ppk_ext.register(registry)
    return registry.build_click(lambda: None, "sdk")


def make_sdk_ctx():
    return {"sdk_context": mock.Mock(config=SdkConfig(), runner=mock.Mock(), env={})}


class FakePpk2Backend:
    """In-memory stand-in for ``SerialPpk2Backend``."""

    def __init__(
        self,
        samples=None,
        logic=None,
        voltage_mv=3300,
        *,
        no_first_sample=False,
        wait_interrupt=False,
        elapsed_s=None,
    ):
        import numpy as np

        self.calls = []
        self._voltage_mv = voltage_mv
        self._powered = False
        self.no_first_sample = no_first_sample
        self.wait_interrupt = wait_interrupt
        self.elapsed_s = elapsed_s
        self.samples = (
            np.asarray(samples, dtype=np.float32)
            if samples is not None
            else np.asarray([10.0, 20.0, 30.0, 40.0], dtype=np.float32)
        )
        self.logic = (
            np.asarray(logic, dtype=np.uint8) if logic is not None else None
        )

    def capabilities(self):
        return {
            "supported": True,
            "reason": None,
            "backend": "fake",
            "port": "COM7",
            "ports": [{"port": "COM7", "description": "Fake PPK2"}],
            "calibrated": True,
            "powered": self._powered,
            "digital_channels": 8 if self.logic is not None else 0,
        }

    def open(self):
        # Match SerialPpk2Backend.open(): GET_METADATA has no switch state.
        self._powered = False
        self.calls.append(("open",))

    def close(self):
        self.calls.append(("close",))

    def power_on(self):
        self._powered = True
        self.calls.append(("power_on",))

    def power_off(self):
        self._powered = False
        self.calls.append(("power_off",))

    def set_voltage(self, mv):
        self._voltage_mv = mv
        self.calls.append(("set_voltage", mv))
        return 1

    def start_capture(self, limit_s=None):
        self.calls.append(("start_capture", limit_s))

    def wait_for_sampling(self, timeout):
        self.calls.append(("wait_for_sampling", timeout))
        if self.wait_interrupt:
            raise KeyboardInterrupt()
        return None if self.no_first_sample else 1.0

    def stop_capture(self):
        self.calls.append(("stop_capture",))
        return SimpleNamespace(
            samples=self.samples,
            logic=self.logic,
            sample_rate_hz=100_000,
            elapsed_s=(
                self.elapsed_s
                if self.elapsed_s is not None
                else len(self.samples) / 100_000.0
            ),
            dropped=False,
        )


@contextmanager
def stub_ppk_agent(*, fail_artifact=False, fail_close=False):
    import numpy as np

    samples = np.asarray([100.0, 200.0, 300.0, 400.0], dtype="<f4")
    logic = np.asarray([0x01, 0x03, 0x01, 0x00], dtype=np.uint8)
    raw_bytes = samples.tobytes()
    logic_bytes = logic.tobytes()
    state = {
        "requests": [],
        "powered": False,
        "voltage_mv": 3300,
        "token": "tok_ppk_1",
    }

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format, *args):
            return

        def _read_json(self):
            length = int(self.headers.get("Content-Length", "0") or "0")
            if not length:
                return {}
            return json.loads(self.rfile.read(length).decode("utf-8"))

        def _send_json(self, code, payload):
            blob = json.dumps(payload).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(blob)))
            self.end_headers()
            self.wfile.write(blob)

        def do_GET(self):
            path, _, query = self.path.partition("?")
            state["requests"].append(("GET", path, query))
            if path == "/testbeds":
                self._send_json(
                    200,
                    {
                        "testbeds": [
                            {
                                "id": "tb_ppk",
                                "platform": "sf32lb52-lcd_n16r8",
                                "busy": False,
                                "fixtures": ["ppk2"],
                                "program": {"sha256": "deadbeef"},
                            }
                        ]
                    },
                )
                return
            if path == "/testbed/tb_ppk/ppk2/capabilities":
                self._send_json(
                    200,
                    {
                        "supported": True,
                        "reason": None,
                        "backend": "stub",
                        "port": "COM9",
                        "ports": [{"port": "COM9", "description": "Stub PPK2"}],
                        "voltage_range_mv": [800, 5000],
                        "sample_rate_hz": 100_000,
                        "digital_channels": 8,
                        "calibrated": True,
                        "powered": state["powered"],
                        "max_capture_s": 60,
                    },
                )
                return
            if path == "/testbed/tb_ppk/ppk2/status":
                self._send_json(
                    200,
                    {
                        "testbed_id": "tb_ppk",
                        "port": "COM9",
                        "powered": state["powered"],
                        "voltage_mv": state["voltage_mv"],
                        "calibrated": True,
                    },
                )
                return
            if path == f"/testbed/tb_ppk/ppk2/measure/{state['token']}/wait":
                self._send_json(
                    200,
                    {
                        "state": "done",
                        "summary": {
                            "name": "idle",
                            "voltage_mv": state["voltage_mv"],
                            "sample_rate_hz": 100_000,
                            "samples": 4,
                            "expected_samples": 4,
                            "elapsed_s": 0.00004,
                            "duration_s": 0.00004,
                            "dropped": False,
                            "mean_ua": 250.0,
                            "min_ua": 100.0,
                            "max_ua": 400.0,
                            "p50_ua": 250.0,
                            "p99_ua": 397.0,
                            "rms_ua": 273.86,
                            "charge_uah": 0.0000027,
                            "energy_uwh": 0.000009,
                        },
                        "artifacts": {
                            "raw": {"size": len(raw_bytes)},
                            "logic": {"size": len(logic_bytes), "channels": 8},
                        },
                    },
                )
                return
            if path == f"/testbed/tb_ppk/ppk2/measure/{state['token']}/artifact":
                if fail_artifact:
                    self._send_json(
                        500, {"error": "injected artifact failure", "code": "capture_failed"}
                    )
                    return
                if "name=logic" in query:
                    data = logic_bytes
                else:
                    data = raw_bytes
                self._send_json(
                    200,
                    {
                        "name": "logic" if "name=logic" in query else "raw",
                        "size": len(data),
                        "offset": 0,
                        "length": len(data),
                        "data": base64.b64encode(data).decode("ascii"),
                    },
                )
                return
            self._send_json(404, {"error": f"No such route: {path}"})

        def do_POST(self):
            path, _, _ = self.path.partition("?")
            body = self._read_json()
            state["requests"].append(("POST", path, body))
            if path in ("/debug/lease", "/debug/renew"):
                self._send_json(
                    200,
                    {
                        "testbed": "tb_ppk",
                        "holder": body.get("holder"),
                        "expires_in": 1800,
                        "program": {"sha256": "deadbeef"},
                    },
                )
                return
            if path == "/testbed/tb_ppk/ppk2/on":
                state["powered"] = True
                self._send_json(200, {"powered": True, "voltage_mv": state["voltage_mv"]})
                return
            if path == "/testbed/tb_ppk/ppk2/off":
                state["powered"] = False
                self._send_json(200, {"powered": False})
                return
            if path == "/testbed/tb_ppk/ppk2/voltage":
                state["voltage_mv"] = body["voltage_mv"]
                self._send_json(200, {"voltage_mv": state["voltage_mv"]})
                return
            if path == "/testbed/tb_ppk/ppk2/cycle":
                state["powered"] = True
                self._send_json(200, {"powered": True, "voltage_mv": state["voltage_mv"]})
                return
            if path == "/testbed/tb_ppk/ppk2/measure/start":
                self._send_json(
                    200,
                    {
                        "token": state["token"],
                        "name": body.get("name", "measure"),
                        "sample_rate_hz": 100_000,
                        "voltage_mv": state["voltage_mv"],
                    },
                )
                return
            if path == f"/testbed/tb_ppk/ppk2/measure/{state['token']}/stop":
                self._send_json(200, {"state": "stopping"})
                return
            if path == f"/testbed/tb_ppk/ppk2/measure/{state['token']}/close":
                if fail_close:
                    self._send_json(
                        500, {"error": "injected close failure", "code": "capture_failed"}
                    )
                    return
                self._send_json(200, {"closed": True})
                return
            self._send_json(404, {"error": f"No such route: {path}"})

    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        yield f"http://127.0.0.1:{server.server_port}", state
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=5)


class PpkTestCase(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory(prefix="test_ppk_ext_")
        self.addCleanup(self._tmp.cleanup)
        self.root = self._tmp.name
        self.cli = build_cli()
        self.runner = CliRunner()
        self.lease_file = os.path.join(self.root, "debug-leases.json")
        self._patch_state = mock.patch(
            "sdk_py_actions.debug.state.state_path",
            return_value=self.lease_file,
        )
        self._patch_state.start()
        self.addCleanup(self._patch_state.stop)


class TestLocalPpk(PpkTestCase):
    def test_info_and_status(self):
        fake = FakePpk2Backend(logic=[0, 1, 0, 1])
        local = ppk_impl.LocalPpkBackend(lambda port, mv: fake)
        with mock.patch("sdk_py_actions.instruments.ppk.LocalPpkBackend", return_value=local):
            res = self.runner.invoke(self.cli, ["ppk", "info", "--json"], obj=make_sdk_ctx())
            self.assertEqual(res.exit_code, 0, res.output)
            data = json.loads(res.output)
            self.assertTrue(data["supported"])
            self.assertEqual(data["mode"], "local")
            self.assertIsNone(data["powered"])
            self.assertEqual(data["digital_channels"], 8)

            res = self.runner.invoke(self.cli, ["ppk", "status", "--json"], obj=make_sdk_ctx())
            self.assertEqual(res.exit_code, 0, res.output)
            st = json.loads(res.output)
            self.assertEqual(st["voltage_mv"], 3300)
            self.assertIsNone(st["powered"])

            res = self.runner.invoke(self.cli, ["ppk", "status"], obj=make_sdk_ctx())
            self.assertEqual(res.exit_code, 0, res.output)
            self.assertIn("powered   : unknown", res.output)
        self.assertNotIn(("power_off",), fake.calls)

    def test_on_leaves_power_on_on_close(self):
        fake = FakePpk2Backend()
        local = ppk_impl.LocalPpkBackend(lambda port, mv: fake)
        with mock.patch("sdk_py_actions.instruments.ppk.LocalPpkBackend", return_value=local):
            res = self.runner.invoke(
                self.cli, ["ppk", "on", "--voltage", "1800"], obj=make_sdk_ctx()
            )
        self.assertEqual(res.exit_code, 0, res.output)
        self.assertIn(("set_voltage", 1800), fake.calls)
        self.assertIn(("power_on",), fake.calls)
        self.assertIn(("close",), fake.calls)
        self.assertNotIn(("power_off",), fake.calls)

    def test_off_voltage_and_cycle(self):
        fake = FakePpk2Backend()
        sleeps = []
        local = ppk_impl.LocalPpkBackend(lambda port, mv: fake, sleeper=sleeps.append)
        with mock.patch("sdk_py_actions.instruments.ppk.LocalPpkBackend", return_value=local):
            self.assertEqual(self.runner.invoke(self.cli, ["ppk", "off"], obj=make_sdk_ctx()).exit_code, 0)
            self.assertEqual(self.runner.invoke(self.cli, ["ppk", "voltage", "3000"], obj=make_sdk_ctx()).exit_code, 0)
            bad = self.runner.invoke(self.cli, ["ppk", "voltage", "700"], obj=make_sdk_ctx())
            self.assertIsInstance(bad.exception, UsageError)
            cyc = self.runner.invoke(self.cli, ["ppk", "cycle", "--off", "0.25"], obj=make_sdk_ctx())
            self.assertEqual(cyc.exit_code, 0, cyc.output)
            too_long = self.runner.invoke(self.cli, ["ppk", "cycle", "--off", "31"], obj=make_sdk_ctx())
            self.assertIsInstance(too_long.exception, UsageError)
        self.assertEqual(sleeps, [0.25])
        self.assertIn(("set_voltage", 3000), fake.calls)

    def test_measure_exports_csv_ppk2_and_raw(self):
        fake = FakePpk2Backend(
            samples=[10.0, 20.0, 30.0, 40.0],
            logic=[0x01, 0x02, 0x01, 0x00],
        )
        local = ppk_impl.LocalPpkBackend(lambda port, mv: fake, sleeper=lambda _s: None)
        csv_path = os.path.join(self.root, "out.csv")
        ppk2_path = os.path.join(self.root, "out.ppk2")
        raw_path = os.path.join(self.root, "out.raw")
        with mock.patch("sdk_py_actions.instruments.ppk.LocalPpkBackend", return_value=local):
            res = self.runner.invoke(
                self.cli,
                [
                    "ppk", "measure", "--seconds", "0.1", "--json",
                    "--csv", csv_path, "--include-logic",
                    "--ppk2", ppk2_path, "--raw", raw_path,
                ],
                obj=make_sdk_ctx(),
            )
        self.assertEqual(res.exit_code, 0, res.output)
        payload = json.loads(res.output)
        self.assertAlmostEqual(payload["mean_ua"], 25.0)
        self.assertEqual(payload["samples"], 4)
        self.assertEqual(payload["digital_channels"], 8)
        self.assertNotIn(("power_off",), fake.calls)
        start_idx = fake.calls.index(("start_capture", 0.1))
        wait_idx = fake.calls.index(("wait_for_sampling", ppk_impl.FIRST_SAMPLE_TIMEOUT_S))
        stop_idx = fake.calls.index(("stop_capture",))
        self.assertLess(start_idx, wait_idx)
        self.assertLess(wait_idx, stop_idx)

        csv_text = Path(csv_path).read_text(encoding="utf-8")
        self.assertTrue(csv_text.startswith("time_s,current_ua,D0,D1,D2,D3,D4,D5,D6,D7\n"))

        with zipfile.ZipFile(ppk2_path, "r") as zf:
            names = set(zf.namelist())
        self.assertTrue({"metadata.json", "session.raw", "minimap.raw"} <= names)

        raw = Path(raw_path).read_bytes()
        self.assertEqual(struct.unpack("<4f", raw), (10.0, 20.0, 30.0, 40.0))

    def test_measure_fails_when_first_sample_times_out(self):
        fake = FakePpk2Backend(no_first_sample=True)
        local = ppk_impl.LocalPpkBackend(lambda port, mv: fake, sleeper=lambda _s: None)
        with mock.patch("sdk_py_actions.instruments.ppk.LocalPpkBackend", return_value=local):
            res = self.runner.invoke(
                self.cli, ["ppk", "measure", "--seconds", "0.1"], obj=make_sdk_ctx()
            )
        self.assertIsInstance(res.exception, FatalError)
        self.assertEqual(res.exception.exit_code, 2)
        self.assertIn("no samples", str(res.exception))
        self.assertIn(("stop_capture",), fake.calls)
        self.assertIn(("close",), fake.calls)

    def test_measure_stops_capture_on_interrupt_during_first_sample_wait(self):
        fake = FakePpk2Backend(wait_interrupt=True)
        local = ppk_impl.LocalPpkBackend(lambda port, mv: fake, sleeper=lambda _s: None)
        with mock.patch("sdk_py_actions.instruments.ppk.LocalPpkBackend", return_value=local):
            with self.assertRaises(KeyboardInterrupt):
                local.measure(seconds=0.1)
        self.assertEqual(fake.calls.count(("stop_capture",)), 1)
        self.assertIn(("close",), fake.calls)

    def test_measure_rejects_short_or_excess_sample_count(self):
        import numpy as np
        from sdk_py_actions.instruments.errors import InstrumentCliError

        short_samples = np.ones(100_000, dtype=np.float32)
        fake = FakePpk2Backend(samples=short_samples, elapsed_s=5.0)
        local = ppk_impl.LocalPpkBackend(lambda port, mv: fake, sleeper=lambda _s: None)
        with mock.patch("sdk_py_actions.instruments.ppk.LocalPpkBackend", return_value=local):
            res = self.runner.invoke(
                self.cli, ["ppk", "measure", "--seconds", "5.0"], obj=make_sdk_ctx()
            )
        self.assertIsInstance(res.exception, FatalError)
        self.assertEqual(res.exception.exit_code, 2)
        self.assertIn("dropped or duplicated", str(res.exception))

        excess_samples = np.ones(500_000, dtype=np.float32)
        with self.assertRaises(InstrumentCliError):
            ppk_impl.summarize_samples(
                excess_samples,
                100_000,
                voltage_mv=3300,
                name="excess",
                elapsed_s=1.0,
            )

    def test_measure_validates_csv_period_before_open(self):
        fake = FakePpk2Backend()
        local = ppk_impl.LocalPpkBackend(lambda port, mv: fake, sleeper=lambda _s: None)
        csv_path = os.path.join(self.root, "bad_period.csv")
        with mock.patch("sdk_py_actions.instruments.ppk.LocalPpkBackend", return_value=local):
            res = self.runner.invoke(
                self.cli,
                ["ppk", "measure", "--seconds", "0.1", "--csv", csv_path, "--csv-period", "-1"],
                obj=make_sdk_ctx(),
            )
        self.assertIsInstance(res.exception, UsageError)
        self.assertEqual(fake.calls, [])

    def test_convert_and_raw_errors_exit_2(self):
        bad_csv = os.path.join(self.root, "bad.csv")
        out_path = os.path.join(self.root, "bad.ppk2")
        Path(bad_csv).write_text("not_a_header\nfoo,bar\n", encoding="utf-8")
        res = self.runner.invoke(
            self.cli, ["ppk", "convert", bad_csv, out_path], obj=make_sdk_ctx()
        )
        self.assertIsInstance(res.exception, FatalError)
        self.assertEqual(res.exception.exit_code, 2)

        fake = FakePpk2Backend()
        local = ppk_impl.LocalPpkBackend(lambda port, mv: fake, sleeper=lambda _s: None)
        missing_raw = os.path.join(self.root, "no_such_dir", "out.raw")
        with mock.patch("sdk_py_actions.instruments.ppk.LocalPpkBackend", return_value=local):
            res = self.runner.invoke(
                self.cli,
                ["ppk", "measure", "--seconds", "0.1", "--raw", missing_raw],
                obj=make_sdk_ctx(),
            )
        self.assertIsInstance(res.exception, FatalError)
        self.assertEqual(res.exception.exit_code, 2)

    def test_convert_csv_to_ppk2(self):
        csv_path = os.path.join(self.root, "in.csv")
        out_path = os.path.join(self.root, "converted.ppk2")
        Path(csv_path).write_text(
            "time_s,current_ua\n0.000000,100.0\n0.001000,200.0\n0.002000,150.0\n",
            encoding="utf-8",
        )
        res = self.runner.invoke(
            self.cli, ["ppk", "convert", csv_path, out_path], obj=make_sdk_ctx()
        )
        self.assertEqual(res.exit_code, 0, res.output)
        self.assertTrue(zipfile.is_zipfile(out_path))


class TestRemotePpk(PpkTestCase):
    def test_info_takes_no_lease(self):
        with stub_ppk_agent() as (url, state):
            res = self.runner.invoke(
                self.cli, ["ppk", "info", "--agent-url", url, "--json"], obj=make_sdk_ctx()
            )
        self.assertEqual(res.exit_code, 0, res.output)
        payload = json.loads(res.output)
        self.assertEqual(payload["testbed_id"], "tb_ppk")
        self.assertTrue(payload["supported"])
        paths = [entry[1] for entry in state["requests"]]
        self.assertNotIn("/debug/lease", paths)

    def test_remote_measure_and_export(self):
        csv_path = os.path.join(self.root, "remote.csv")
        ppk2_path = os.path.join(self.root, "remote.ppk2")
        raw_path = os.path.join(self.root, "remote.raw")
        with stub_ppk_agent() as (url, state):
            remote = ppk_impl.RemotePpkBackend()
            with mock.patch("sdk_py_actions.instruments.ppk.RemotePpkBackend", return_value=remote):
                res = self.runner.invoke(
                    self.cli,
                    [
                        "ppk", "measure", "--agent-url", url, "--testbed-id", "tb_ppk",
                        "--seconds", "0.1", "--voltage", "3000", "--power-on",
                        "--csv", csv_path, "--include-logic",
                        "--ppk2", ppk2_path, "--raw", raw_path, "--json",
                    ],
                    obj=make_sdk_ctx(),
                )
        self.assertEqual(res.exit_code, 0, res.output)
        payload = json.loads(res.output)
        self.assertAlmostEqual(payload["mean_ua"], 250.0)
        self.assertTrue(os.path.isfile(csv_path))
        self.assertTrue(zipfile.is_zipfile(ppk2_path))
        self.assertEqual(len(Path(raw_path).read_bytes()), 16)
        paths = [entry[1] for entry in state["requests"]]
        self.assertNotIn("/testbed/tb_ppk/ppk2/measure/tok_ppk_1/stop", paths)
        self.assertIn("/testbed/tb_ppk/ppk2/measure/tok_ppk_1/wait", paths)
        self.assertIn("/testbed/tb_ppk/ppk2/measure/tok_ppk_1/close", paths)

    def test_remote_measure_closes_token_on_artifact_error(self):
        raw_path = os.path.join(self.root, "fail.raw")
        with stub_ppk_agent(fail_artifact=True) as (url, state):
            remote = ppk_impl.RemotePpkBackend()
            with mock.patch("sdk_py_actions.instruments.ppk.RemotePpkBackend", return_value=remote):
                res = self.runner.invoke(
                    self.cli,
                    [
                        "ppk", "measure", "--agent-url", url, "--testbed-id", "tb_ppk",
                        "--seconds", "0.1", "--raw", raw_path,
                    ],
                    obj=make_sdk_ctx(),
                )
        self.assertIsInstance(res.exception, FatalError)
        self.assertEqual(res.exception.exit_code, 2)
        paths = [entry[1] for entry in state["requests"]]
        self.assertIn("/testbed/tb_ppk/ppk2/measure/tok_ppk_1/close", paths)

    def test_remote_measure_preserves_primary_error_when_close_fails(self):
        raw_path = os.path.join(self.root, "fail_close.raw")
        with stub_ppk_agent(fail_artifact=True, fail_close=True) as (url, state):
            remote = ppk_impl.RemotePpkBackend()
            with mock.patch("sdk_py_actions.instruments.ppk.RemotePpkBackend", return_value=remote):
                res = self.runner.invoke(
                    self.cli,
                    [
                        "ppk", "measure", "--agent-url", url, "--testbed-id", "tb_ppk",
                        "--seconds", "0.1", "--raw", raw_path,
                    ],
                    obj=make_sdk_ctx(),
                )
        self.assertIsInstance(res.exception, FatalError)
        self.assertEqual(res.exception.exit_code, 2)
        self.assertIn("injected artifact failure", str(res.exception))
        paths = [entry[1] for entry in state["requests"]]
        self.assertIn("/testbed/tb_ppk/ppk2/measure/tok_ppk_1/close", paths)

    def test_remote_supply_verbs(self):
        with stub_ppk_agent() as (url, state):
            res = self.runner.invoke(
                self.cli,
                ["ppk", "on", "--agent-url", url, "--testbed-id", "tb_ppk", "--voltage", "2500"],
                obj=make_sdk_ctx(),
            )
            self.assertEqual(res.exit_code, 0, res.output)
            self.assertTrue(state["powered"])
            self.assertEqual(state["voltage_mv"], 2500)

            res = self.runner.invoke(
                self.cli,
                ["ppk", "status", "--agent-url", url, "--testbed-id", "tb_ppk", "--json"],
                obj=make_sdk_ctx(),
            )
            self.assertEqual(res.exit_code, 0, res.output)
            st = json.loads(res.output)
            self.assertIs(st["powered"], True)
            self.assertEqual(st["voltage_mv"], 2500)

            res = self.runner.invoke(
                self.cli,
                ["ppk", "voltage", "3300", "--agent-url", url, "--testbed-id", "tb_ppk"],
                obj=make_sdk_ctx(),
            )
            self.assertEqual(res.exit_code, 0, res.output)
            self.assertEqual(state["voltage_mv"], 3300)

            before_cycle = len(state["requests"])
            res = self.runner.invoke(
                self.cli,
                [
                    "ppk", "cycle", "--off", "0.5", "--voltage", "1800",
                    "--agent-url", url, "--testbed-id", "tb_ppk",
                ],
                obj=make_sdk_ctx(),
            )
            self.assertEqual(res.exit_code, 0, res.output)
            self.assertTrue(state["powered"])
            self.assertEqual(state["voltage_mv"], 1800)
            cycle_seq = [
                (path, body)
                for method, path, body in state["requests"][before_cycle:]
                if method == "POST" and path.startswith("/testbed/tb_ppk/ppk2/")
            ]
            self.assertEqual(
                cycle_seq,
                [
                    ("/testbed/tb_ppk/ppk2/off", {}),
                    ("/testbed/tb_ppk/ppk2/voltage", {"voltage_mv": 1800}),
                    ("/testbed/tb_ppk/ppk2/cycle", {"off_s": 0.5}),
                ],
            )

            res = self.runner.invoke(
                self.cli,
                ["ppk", "off", "--agent-url", url, "--testbed-id", "tb_ppk"],
                obj=make_sdk_ctx(),
            )
            self.assertEqual(res.exit_code, 0, res.output)
            self.assertFalse(state["powered"])

            # Non-boolean calibrated strings must not be coerced to "yes".
            self.assertEqual(ppk_impl._format_calibrated(True), "yes")
            self.assertEqual(ppk_impl._format_calibrated(False), "no")
            self.assertEqual(ppk_impl._format_calibrated("unknown"), "unknown")


class TestPpkPolicies(PpkTestCase):
    def test_cross_mode_and_non_loopback_guards(self):
        for args in (
            ["ppk", "info", "--platform", "b"],
            ["ppk", "info", "--agent-url", "http://127.0.0.1:1", "--port", "COM1"],
            ["ppk", "info", "--agent-url", "http://10.0.0.2:8760"],
            ["ppk", "info", "--agent-url", "http://127.0.0.1:1", "--platform", "a", "--testbed-id", "b"],
        ):
            res = self.runner.invoke(self.cli, args, obj=make_sdk_ctx())
            self.assertIsInstance(res.exception, UsageError, f"{args}: {res.exception!r}")

    def test_check_remote_local_options_defaults(self):
        from sdk_py_actions.instruments.remote import check_remote_local_options

        check_remote_local_options(None)
        check_remote_local_options("http://127.0.0.1:8760", remote_flags={"--ttl": True})
        check_remote_local_options(None, local_flags={"--port": "COM3"})

    def test_imports_without_numpy_or_serial(self):
        probe = f"""
import sys
sys.path.insert(0, {str(TOOLS_DIR)!r})

class Blocker:
    def find_spec(self, name, path=None, target=None):
        top = name.split(".", 1)[0]
        if top in ("numpy", "serial"):
            raise ModuleNotFoundError(f"blocked {{top}}", name=top)
        return None

sys.meta_path.insert(0, Blocker())
import sdk_py_actions.ppk_ext as mod
assert mod.EXTENSION_ID == "ppk"
assert "numpy" not in sys.modules
assert "serial" not in sys.modules
print("ok")
"""
        completed = subprocess.run(
            [sys.executable, "-I", "-c", probe],
            capture_output=True,
            text=True,
            encoding="utf-8",
            timeout=30,
        )
        self.assertEqual(completed.returncode, 0, completed.stderr)
        self.assertEqual(completed.stdout.strip(), "ok")


if __name__ == "__main__":
    unittest.main()
