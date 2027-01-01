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
        if top in ("numpy", "serial", "PIL"):
            raise ModuleNotFoundError(f"blocked {{top}}", name=top)
        return None

sys.meta_path.insert(0, Blocker())
import sdk_py_actions.ppk_ext as mod
assert mod.EXTENSION_ID == "ppk"
assert "numpy" not in sys.modules
assert "serial" not in sys.modules
assert "PIL" not in sys.modules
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


class TestPpkP0P1Commands(PpkTestCase):
    def setUp(self):
        super().setUp()
        self.sess_dir = os.path.join(self.root, "sessions")
        self.rem_state = os.path.join(self.root, "remote-captures.json")
        p1 = mock.patch.dict(
            os.environ,
            {
                "SIFLI_PPK_SESSION_DIR": self.sess_dir,
                "SIFLI_PPK_REMOTE_STATE": self.rem_state,
            },
        )
        p1.start()
        self.addCleanup(p1.stop)

    def test_option_a_implicit_on_and_off_and_explicit_session(self):
        calls = []

        def fake_spawn(**kwargs):
            calls.append(("spawn", kwargs))
            return {
                "session_id": "ppk-imp1",
                "origin": kwargs.get("origin"),
                "on_exit": kwargs.get("on_exit"),
                "powered": bool(kwargs.get("power_on")),
                "voltage_mv": kwargs.get("voltage_mv"),
                "port": "COM3",
            }

        def fake_req(record, op, **args):
            calls.append(("req", record["session_id"], op, args))
            if op == "close":
                return {"closed": True, "session_id": record["session_id"], "powered": False}
            return {"session_id": record["session_id"], "powered": False, "voltage_mv": 3300}

        local = ppk_impl.LocalPpkBackend(session_dir=self.sess_dir, use_daemon=True)
        with mock.patch("sdk_py_actions.instruments.ppk.LocalPpkBackend", return_value=local), \
             mock.patch("lab.instruments.ppk2.daemon.spawn_daemon", side_effect=fake_spawn), \
             mock.patch("lab.instruments.ppk2.daemon.resolve_session", return_value=None), \
             mock.patch("lab.instruments.ppk2.daemon.PpkDaemonClient.request") as m_req:
            res = self.runner.invoke(
                self.cli, ["ppk", "on", "--voltage", "3800", "--json"], obj=make_sdk_ctx()
            )
        self.assertEqual(res.exit_code, 0, res.output)
        payload = json.loads(res.output)
        self.assertEqual(payload["origin"], "implicit")
        self.assertEqual(payload["mode"], "local-session")
        self.assertEqual(calls[0][1]["voltage_mv"], 3800)
        self.assertTrue(calls[0][1]["power_on"])
        m_req.assert_not_called()

        # Implicit session closed automatically on `ppk off`.
        rec_imp = {"session_id": "ppk-imp1", "origin": "implicit", "host": "127.0.0.1", "tcp_port": 1, "token": "t"}
        with mock.patch("sdk_py_actions.instruments.ppk.LocalPpkBackend", return_value=local), \
             mock.patch("lab.instruments.ppk2.daemon.resolve_session", return_value=rec_imp), \
             mock.patch.object(local, "_daemon_request", side_effect=fake_req):
            res_off = self.runner.invoke(self.cli, ["ppk", "off", "--json"], obj=make_sdk_ctx())
        self.assertEqual(res_off.exit_code, 0, res_off.output)
        self.assertEqual(calls[-1][2], "close")

        # Explicit session stays open on `ppk off` unless --close is passed.
        rec_exp = {"session_id": "ppk-exp1", "origin": "explicit", "host": "127.0.0.1", "tcp_port": 1, "token": "t"}
        with mock.patch("sdk_py_actions.instruments.ppk.LocalPpkBackend", return_value=local), \
             mock.patch("lab.instruments.ppk2.daemon.resolve_session", return_value=rec_exp), \
             mock.patch.object(local, "_daemon_request", side_effect=fake_req):
            res_off2 = self.runner.invoke(self.cli, ["ppk", "off", "--json"], obj=make_sdk_ctx())
            res_off3 = self.runner.invoke(self.cli, ["ppk", "off", "--close", "--json"], obj=make_sdk_ctx())
        self.assertEqual(res_off2.exit_code, 0, res_off2.output)
        self.assertEqual(calls[-2][2], "off")
        self.assertEqual(res_off3.exit_code, 0, res_off3.output)
        self.assertEqual(calls[-1][2], "close")

    def test_start_mark_stop_save_dir_uses_start_name(self):
        rec = {"session_id": "ppk-exp1", "origin": "explicit", "host": "127.0.0.1", "tcp_port": 1, "token": "t"}
        seen = []
        started = {}

        def fake_req(_rec, op, **args):
            seen.append((op, args))
            if op == "start":
                started["name"] = args["name"]
                return {"recording": True, "name": args["name"], "max_seconds": args["max_seconds"]}
            if op == "mark":
                return {"name": args["name"], "time_s": 1.25}
            chosen_name = started["name"]
            return {
                "name": chosen_name,
                "samples": 4,
                "sample_rate_hz": 100_000,
                "duration_s": 0.00004,
                "mean_ua": 10.0,
                "min_ua": 10.0,
                "max_ua": 10.0,
                "p50_ua": 10.0,
                "p99_ua": 10.0,
                "rms_ua": 10.0,
                "charge_uah": 0.0,
                "exported": {"ppk2": os.path.join(args["save_dir"], f"{chosen_name}.ppk2")},
            }

        save_dir = os.path.join(self.root, "out_dir")
        local = ppk_impl.LocalPpkBackend(session_dir=self.sess_dir, use_daemon=True)
        with mock.patch("sdk_py_actions.instruments.ppk.LocalPpkBackend", return_value=local), \
             mock.patch("lab.instruments.ppk2.daemon.resolve_session", return_value=rec), \
             mock.patch.object(local, "_daemon_request", side_effect=fake_req):
            r1 = self.runner.invoke(self.cli, ["ppk", "start", "--name", "gpio_adv", "--json"], obj=make_sdk_ctx())
            r2 = self.runner.invoke(self.cli, ["ppk", "mark", "--name", "connected", "--json"], obj=make_sdk_ctx())
            r3 = self.runner.invoke(self.cli, ["ppk", "stop", "--save", save_dir, "--raw", "--json"], obj=make_sdk_ctx())
        self.assertEqual(r1.exit_code, 0, r1.output)
        self.assertEqual(r2.exit_code, 0, r2.output)
        self.assertEqual(r3.exit_code, 0, r3.output)
        self.assertEqual(seen[0][1]["name"], "gpio_adv")
        self.assertNotIn("name", seen[2][1])
        self.assertEqual(seen[2][1]["save_dir"], os.path.abspath(save_dir))
        self.assertIn("raw", seen[2][1]["formats"])
        self.assertEqual(json.loads(r3.output)["name"], "gpio_adv")

    def test_active_session_measure_explicit_exports(self):
        rec = {"session_id": "ppk-exp1", "origin": "explicit", "host": "127.0.0.1", "tcp_port": 1, "token": "t"}
        csv_dst = os.path.join(self.root, "exp.csv")
        ppk2_dst = os.path.join(self.root, "exp.ppk2")
        raw_dst = os.path.join(self.root, "exp.raw")
        seen = []

        def fake_req(_rec, op, **args):
            seen.append((op, args))
            sd = args["save_dir"]
            exported = {}
            for fmt in args["formats"]:
                p = os.path.join(sd, f"{args['name']}.{fmt}")
                with open(p, "wb") as handle:
                    handle.write(f"data-{fmt}".encode("utf-8"))
                exported[fmt] = p
            return {
                "name": args["name"],
                "samples": 4,
                "sample_rate_hz": 100_000,
                "duration_s": 0.00004,
                "mean_ua": 10.0,
                "min_ua": 10.0,
                "max_ua": 10.0,
                "p50_ua": 10.0,
                "p99_ua": 10.0,
                "rms_ua": 10.0,
                "charge_uah": 0.0,
                "exported": exported,
            }

        def fail_direct(*_args, **_kwargs):
            raise AssertionError("direct backend open must not be called with active session")

        local = ppk_impl.LocalPpkBackend(fail_direct, session_dir=self.sess_dir, use_daemon=True)
        with mock.patch("sdk_py_actions.instruments.ppk.LocalPpkBackend", return_value=local), \
             mock.patch("lab.instruments.ppk2.daemon.resolve_session", return_value=rec), \
             mock.patch.object(local, "_daemon_request", side_effect=fake_req):
            res = self.runner.invoke(
                self.cli,
                [
                    "ppk", "measure", "--name", "custom_m", "--seconds", "0.1",
                    "--csv", csv_dst, "--ppk2", ppk2_dst, "--raw", raw_dst, "--json",
                ],
                obj=make_sdk_ctx(),
            )
        self.assertEqual(res.exit_code, 0, res.output)
        payload = json.loads(res.output)
        self.assertEqual(payload["mode"], "local-session")
        self.assertEqual(payload["name"], "custom_m")
        self.assertEqual(seen[0][0], "measure")
        self.assertEqual(set(seen[0][1]["formats"]), {"csv", "ppk2", "raw"})
        for fmt, dst in (("csv", csv_dst), ("ppk2", ppk2_dst), ("raw", raw_dst)):
            self.assertEqual(payload["exported"][fmt], dst)
            with open(dst, "r", encoding="utf-8") as handle:
                self.assertEqual(handle.read(), f"data-{fmt}")

    def test_session_open_list_status_close_cli(self):
        rec = {
            "session_id": "ppk-exp9",
            "origin": "explicit",
            "on_exit": "power-off",
            "port": "COM9",
            "serial_number": "SN9",
            "pid": os.getpid(),
            "alive": True,
            "host": "127.0.0.1",
            "tcp_port": 1,
            "token": "secret",
        }
        rec_public = {k: v for k, v in rec.items() if k != "token"}
        local = ppk_impl.LocalPpkBackend(session_dir=self.sess_dir, use_daemon=True)
        with mock.patch("sdk_py_actions.instruments.ppk.LocalPpkBackend", return_value=local), \
             mock.patch("lab.instruments.ppk2.daemon.spawn_daemon", return_value=rec), \
             mock.patch("lab.instruments.ppk2.daemon.list_sessions", return_value=[rec_public]) as m_list, \
             mock.patch("lab.instruments.ppk2.daemon.resolve_session", return_value=rec), \
             mock.patch.object(local, "_daemon_request", side_effect=[
                 {"session_id": "ppk-exp9", "origin": "explicit", "on_exit": "power-off", "port": "COM9", "powered": False},
                 {"closed": True, "session_id": "ppk-exp9", "powered": False},
             ]):
            r_open = self.runner.invoke(self.cli, ["ppk", "session", "open", "--voltage", "3300", "--json"], obj=make_sdk_ctx())
            r_list = self.runner.invoke(self.cli, ["ppk", "session", "list", "--json"], obj=make_sdk_ctx())
            r_stat = self.runner.invoke(self.cli, ["ppk", "session", "status", "--json"], obj=make_sdk_ctx())
            r_close = self.runner.invoke(self.cli, ["ppk", "session", "close", "--json"], obj=make_sdk_ctx())
        self.assertEqual(r_open.exit_code, 0, r_open.output)
        self.assertEqual(r_list.exit_code, 0, r_list.output)
        m_list.assert_called_once_with(self.sess_dir, prune_stale=False)
        self.assertEqual(json.loads(r_list.output)["sessions"][0]["session_id"], "ppk-exp9")
        self.assertNotIn("token", json.loads(r_list.output)["sessions"][0])
        self.assertEqual(r_stat.exit_code, 0, r_stat.output)
        self.assertEqual(r_close.exit_code, 0, r_close.output)

    def test_start_without_session_fails_clearly(self):
        local = ppk_impl.LocalPpkBackend(session_dir=self.sess_dir, use_daemon=True)
        with mock.patch("sdk_py_actions.instruments.ppk.LocalPpkBackend", return_value=local), \
             mock.patch("lab.instruments.ppk2.daemon.resolve_session", return_value=None):
            res = self.runner.invoke(self.cli, ["ppk", "start", "--name", "x"], obj=make_sdk_ctx())
        self.assertIsInstance(res.exception, FatalError)
        self.assertIn("no active PPK2 session", str(res.exception))

    def test_offline_analyze_plot_and_compare_cli(self):
        import numpy as np
        from lab.instruments.ppk2.file import save_ppk2

        ppk_a = os.path.join(self.root, "a.ppk2")
        ppk_b = os.path.join(self.root, "b.ppk2")
        samples_a = np.full(10_000, 10.0, dtype=np.float32)
        samples_a[2000:2400] = 2000.0
        samples_b = np.full(10_000, 20.0, dtype=np.float32)
        save_ppk2(ppk_a, samples_a, 100_000)
        save_ppk2(ppk_b, samples_b, 100_000)

        events_csv = os.path.join(self.root, "events.csv")
        res_a = self.runner.invoke(
            self.cli,
            ["ppk", "analyze", ppk_a, "--events", "--events-csv", events_csv, "--json"],
            obj=make_sdk_ctx(),
        )
        self.assertEqual(res_a.exit_code, 0, res_a.output)
        ana = json.loads(res_a.output)
        self.assertFalse(ana["voltage_known"])
        self.assertIsNone(ana["energy_uj"])
        self.assertEqual(ana["event_count"], 1)
        self.assertTrue(os.path.isfile(events_csv))

        png_out = os.path.join(self.root, "a.png")
        res_p = self.runner.invoke(
            self.cli,
            ["ppk", "plot", ppk_a, "--output", png_out, "--events", "--voltage", "3800", "--json"],
            obj=make_sdk_ctx(),
        )
        self.assertEqual(res_p.exit_code, 0, res_p.output)
        with open(png_out, "rb") as handle:
            self.assertEqual(handle.read(8), b"\x89PNG\r\n\x1a\n")
        from PIL import Image

        with Image.open(png_out) as img:
            self.assertEqual(img.size, (1400, 600))

        cmp_csv = os.path.join(self.root, "cmp.csv")
        res_c = self.runner.invoke(
            self.cli,
            ["ppk", "compare", ppk_a, ppk_b, "--output", cmp_csv, "--json"],
            obj=make_sdk_ctx(),
        )
        self.assertEqual(res_c.exit_code, 0, res_c.output)
        import csv

        with open(cmp_csv, "r", encoding="utf-8", newline="") as handle:
            rows = list(csv.reader(handle))
        self.assertIn("label", rows[0])
        self.assertIn("mean_ua", rows[0])
        self.assertEqual(len(rows), 3)

    def test_remote_start_mark_stop_and_offline_trigger(self):
        save_dir = os.path.join(self.root, "rem_out")
        with stub_ppk_agent() as (url, state):
            r_start = self.runner.invoke(
                self.cli,
                ["ppk", "start", "--name", "rem_seg", "--agent-url", url, "--testbed-id", "tb_ppk", "--json"],
                obj=make_sdk_ctx(),
            )
            self.assertEqual(r_start.exit_code, 0, r_start.output)
            # Omitted --max-seconds adopts stub bench max_capture_s (60 s).
            self.assertEqual(json.loads(r_start.output)["max_seconds"], 60.0)
            start_reqs = [b for m, p, b in state["requests"] if m == "POST" and p.endswith("/measure/start")]
            self.assertEqual(start_reqs[-1]["seconds"], 60.0)
            r_mark = self.runner.invoke(
                self.cli,
                ["ppk", "mark", "--name", "key2", "--agent-url", url, "--testbed-id", "tb_ppk", "--json"],
                obj=make_sdk_ctx(),
            )
            self.assertEqual(r_mark.exit_code, 0, r_mark.output)
            r_stop = self.runner.invoke(
                self.cli,
                ["ppk", "stop", "--save", save_dir, "--agent-url", url, "--testbed-id", "tb_ppk", "--json"],
                obj=make_sdk_ctx(),
            )
            self.assertEqual(r_stop.exit_code, 0, r_stop.output)
            stopped = json.loads(r_stop.output)
            self.assertEqual(stopped["name"], "rem_seg")
            self.assertEqual(stopped["marks"][0]["name"], "key2")
            self.assertTrue(os.path.isfile(os.path.join(save_dir, "rem_seg.ppk2")))
            self.assertTrue(os.path.isfile(os.path.join(save_dir, "rem_seg.json")))
            self.assertTrue(os.path.isfile(os.path.join(save_dir, "rem_seg.csv")))

            r_trig = self.runner.invoke(
                self.cli,
                [
                    "ppk", "measure", "--agent-url", url, "--testbed-id", "tb_ppk",
                    "--seconds", "0.1", "--trigger", "D0", "--edge", "falling", "--json",
                ],
                obj=make_sdk_ctx(),
            )
            self.assertEqual(r_trig.exit_code, 0, r_trig.output)
            trig_out = json.loads(r_trig.output)
            self.assertEqual(trig_out["trigger_mode"], "offline_window")

            # Explicit --max-seconds overrides the bench default cap query value.
            r_start_exp = self.runner.invoke(
                self.cli,
                ["ppk", "start", "--name", "rem_exp", "--max-seconds", "12", "--agent-url", url, "--testbed-id", "tb_ppk", "--json"],
                obj=make_sdk_ctx(),
            )
            self.assertEqual(r_start_exp.exit_code, 0, r_start_exp.output)
            self.assertEqual(json.loads(r_start_exp.output)["max_seconds"], 12.0)
            start_reqs = [b for m, p, b in state["requests"] if m == "POST" and p.endswith("/measure/start")]
            self.assertEqual(start_reqs[-1]["seconds"], 12.0)

    def test_remote_start_cleanup_and_stop_failure_recovery(self):
        # 1. Corrupt non-dict state file must raise instead of overwriting.
        with open(self.rem_state, "w", encoding="utf-8") as handle:
            handle.write("[]")
        with stub_ppk_agent() as (url, state):
            with mock.patch.object(
                ppk_impl.RemotePpkBackend, "_ppk", wraps=ppk_impl.RemotePpkBackend()._ppk
            ):
                r_bad_start = self.runner.invoke(
                    self.cli,
                    ["ppk", "start", "--name", "orphan", "--agent-url", url, "--testbed-id", "tb_ppk", "--json"],
                    obj=make_sdk_ctx(),
                )
            self.assertIsInstance(r_bad_start.exception, FatalError)
            self.assertEqual(r_bad_start.exception.exit_code, 2)
            # Token must have been closed on local state failure.
            self.assertTrue(
                any(m == "POST" and p.endswith("/close") for m, p, _ in state["requests"]),
                state["requests"],
            )
        os.remove(self.rem_state)

        # 2. Export failure during remote stop must keep record and skip close(), then retry succeeds.
        save_dir = os.path.join(self.root, "retry_out")
        with stub_ppk_agent() as (url, state):
            r_start = self.runner.invoke(
                self.cli,
                ["ppk", "start", "--name", "keep_me", "--agent-url", url, "--testbed-id", "tb_ppk", "--json"],
                obj=make_sdk_ctx(),
            )
            self.assertEqual(r_start.exit_code, 0, r_start.output)
            state["requests"].clear()
            with mock.patch(
                "lab.instruments.ppk2.daemon.export_capture_bundle",
                side_effect=OSError("disk full"),
            ):
                r_fail = self.runner.invoke(
                    self.cli,
                    ["ppk", "stop", "--save", save_dir, "--agent-url", url, "--testbed-id", "tb_ppk", "--json"],
                    obj=make_sdk_ctx(),
                )
            self.assertIsInstance(r_fail.exception, FatalError)
            self.assertIn("kept", str(r_fail.exception))
            self.assertFalse(
                any(m == "POST" and p.endswith("/close") for m, p, _ in state["requests"]),
                state["requests"],
            )
            self.assertTrue(os.path.isfile(self.rem_state))

            # Retry with working export succeeds and cleans up state + remote token.
            r_ok = self.runner.invoke(
                self.cli,
                ["ppk", "stop", "--save", save_dir, "--agent-url", url, "--testbed-id", "tb_ppk", "--json"],
                obj=make_sdk_ctx(),
            )
            self.assertEqual(r_ok.exit_code, 0, r_ok.output)
            self.assertTrue(
                any(m == "POST" and p.endswith("/close") for m, p, _ in state["requests"]),
                state["requests"],
            )
            with open(self.rem_state, "r", encoding="utf-8") as handle:
                self.assertEqual(json.load(handle)["captures"], {})

        # 3. 404 Ppk2NotFound (no .status attr) on stop must clear stale local record.
        from lab.instruments.ppk2.client import Ppk2NotFound

        with stub_ppk_agent() as (url, _state):
            r_start2 = self.runner.invoke(
                self.cli,
                ["ppk", "start", "--name", "stale_seg", "--agent-url", url, "--testbed-id", "tb_ppk", "--json"],
                obj=make_sdk_ctx(),
            )
            self.assertEqual(r_start2.exit_code, 0, r_start2.output)
            with mock.patch(
                "lab.instruments.ppk2.client.Ppk2._stop",
                side_effect=Ppk2NotFound("POST /testbed/tb_ppk/ppk2/measure/tok_stale99/stop failed (404): token_not_found"),
            ):
                r_404 = self.runner.invoke(
                    self.cli,
                    ["ppk", "stop", "--agent-url", url, "--testbed-id", "tb_ppk", "--json"],
                    obj=make_sdk_ctx(),
                )
            self.assertIsInstance(r_404.exception, FatalError)
            self.assertEqual(r_404.exception.exit_code, 2)
            self.assertNotIn("tok_stale99", str(r_404.exception))
            with open(self.rem_state, "r", encoding="utf-8") as handle:
                self.assertEqual(json.load(handle)["captures"], {})

    def test_token_redaction_and_agent_url_sanitization(self):
        raw_err = "POST /testbed/tb1/ppk2/measure/SECRET_TOK_1234/stop failed (500): token=abc999"
        red = ppk_impl.redact_tokens(raw_err, ("EXTRA_SECRET",))
        self.assertNotIn("SECRET_TOK_1234", red)
        self.assertNotIn("abc999", red)
        self.assertIn("/ppk2/measure/<redacted>/stop", red)

        # _guard must redact before raising FatalError.
        @ppk_ext._guard
        def _boom():
            raise ppk_impl.InstrumentCliError(
                "GET /testbed/tb1/ppk2/measure/TOPSECRET987/artifact failed (404)"
            )

        with self.assertRaises(FatalError) as ctx:
            _boom()
        self.assertNotIn("TOPSECRET987", str(ctx.exception))
        self.assertEqual(ctx.exception.exit_code, 2)

        # client.py capture <token> phrasings must also be redacted, while normal prose stays intact.
        for msg, secret in (
            ('capture "tok_abc123" finished without a summary', "tok_abc123"),
            ("capture tok_xyz999 is still stopping after 3 close attempts", "tok_xyz999"),
            ("wait answer for capture raw_tok_77", "raw_tok_77"),
        ):
            self.assertNotIn(secret, ppk_impl.redact_tokens(msg), msg)
        self.assertEqual(
            ppk_impl.redact_tokens("capture duration exceeded limit"),
            "capture duration exceeded limit",
        )
        # Preserve literal /ppk2/measure/start route while still redacting tokens starting with "start".
        self.assertEqual(
            ppk_impl.redact_tokens("POST /testbed/tb1/ppk2/measure/start failed (400)"),
            "POST /testbed/tb1/ppk2/measure/start failed (400)",
        )
        red_start_tok = ppk_impl.redact_tokens(
            "POST /testbed/tb1/ppk2/measure/start_tok_99/stop failed (500)"
        )
        self.assertNotIn("start_tok_99", red_start_tok)
        self.assertIn("/ppk2/measure/<redacted>/stop", red_start_tok)

        self.assertEqual(
            ppk_impl._sanitize_agent_url("HTTP://user:pass@LOCALHOST:8760/"),
            "http://localhost:8760",
        )
        self.assertEqual(
            ppk_impl._remote_key("HTTP://user:pass@127.0.0.1:8760/", "tb1"),
            ppk_impl._remote_key("http://127.0.0.1:8760", "tb1"),
        )

    def test_error_translation_and_consistency_guards(self):
        import numpy as np
        from lab.instruments.ppk2.file import save_ppk2

        ppk_a = os.path.join(self.root, "guard_a.ppk2")
        raw_a = os.path.join(self.root, "guard_a.raw")
        save_ppk2(ppk_a, np.full(1000, 10.0, dtype=np.float32), 100_000)
        with open(raw_a, "wb") as handle:
            handle.write(b"\x00" * 16)

        # UsageError guards: skip-first+trigger, remote hysteresis, negative merge-gap, huge width, compare .raw.
        for args in (
            ["ppk", "measure", "--trigger", "D0", "--skip-first", "0.1"],
            ["ppk", "measure", "--agent-url", "http://127.0.0.1:1", "--trigger-current-ua", "50", "--trigger-hysteresis-ua", "5"],
            ["ppk", "probe", "--merge-gap-ms", "-1"],
            ["ppk", "plot", ppk_a, "--output", os.path.join(self.root, "w.png"), "--width", "99999"],
            ["ppk", "compare", ppk_a, raw_a],
        ):
            res = self.runner.invoke(self.cli, args, obj=make_sdk_ctx())
            self.assertIsInstance(res.exception, UsageError, f"{args}: {res.exception!r}")

        # plot inverted window must translate ValueError to FatalError exit_code=2 (not raw ValueError).
        res_inv = self.runner.invoke(
            self.cli,
            ["ppk", "plot", ppk_a, "--output", os.path.join(self.root, "inv.png"), "--events", "--from", "10", "--to", "2"],
            obj=make_sdk_ctx(),
        )
        self.assertIsInstance(res_inv.exception, FatalError)
        self.assertEqual(res_inv.exception.exit_code, 2)

        # format_compare prints "baseline" only for row 0; row 1 None prints "n/a".
        cmp_text = ppk_impl.format_compare({
            "rows": [
                {"label": "first", "voltage_mv": 3300, "mean_ua": 10.0, "delta_ua_vs_first": None},
                {"label": "second", "voltage_mv": 3300, "mean_ua": None, "delta_ua_vs_first": None},
            ]
        })
        self.assertIn("baseline", cmp_text.splitlines()[0])
        self.assertIn("n/a", cmp_text.splitlines()[1])
        self.assertNotIn("baseline", cmp_text.splitlines()[1])

        # format_analyze includes filtered summary when present.
        ana_text = ppk_impl.format_analyze({
            "source_path": "a.ppk2",
            "source_format": "ppk2",
            "sample_rate_hz": 100_000,
            "from_s": 0.0,
            "to_s": 1.0,
            "valid_duration_s": 1.0,
            "voltage_known": False,
            "mean_ua": 50.0,
            "min_ua": 10.0,
            "max_ua": 2000.0,
            "charge_uc": 50.0,
            "charge_uah": 0.01,
            "spike_count": 2,
            "filtered": {"mean_ua": 12.0, "affected_samples": 2},
        })
        self.assertIn("filtered  : 12.00 uA (raw 50.00 uA, affected=2)", ana_text)

    def test_p0_p1_option_guards(self):
        save_dir = os.path.join(self.root, "s")
        for args in (
            ["ppk", "status", "--agent-url", "http://127.0.0.1:1", "--session", "ppk-1"],
            ["ppk", "off", "--agent-url", "http://127.0.0.1:1", "--close"],
            ["ppk", "stop", "--raw"],
            ["ppk", "stop", "--formats", "csv"],
            ["ppk", "measure", "--raw-export"],
            ["ppk", "measure", "--formats", "csv"],
            ["ppk", "session", "close", "--power-off", "--keep-power"],
            ["ppk", "measure", "--save", save_dir, "--ppk2", "x.ppk2"],
            ["ppk", "measure", "--trigger-current-ua", "100", "--trigger", "D0"],
        ):
            res = self.runner.invoke(self.cli, args, obj=make_sdk_ctx())
            self.assertIsInstance(res.exception, UsageError, f"{args}: {res.exception!r}")

        # _resolve_active must respect explicit --port and reject mismatched --session/--port.
        sess_a = {"session_id": "ppk-portA", "port": "COM10"}
        sess_b = {"session_id": "ppk-portB", "port": "COM12"}
        local_daemon = ppk_impl.LocalPpkBackend(use_daemon=True, session_dir=self.root)
        with mock.patch("lab.instruments.ppk2.daemon.list_sessions", return_value=[sess_a, sess_b]):
            self.assertIsNone(local_daemon._resolve_active(None, port="COM11"))
            self.assertEqual(local_daemon._resolve_active(None, port="COM10"), sess_a)
            self.assertEqual(local_daemon._resolve_active(None, port="COM12"), sess_b)
        with mock.patch("lab.instruments.ppk2.daemon.resolve_session", return_value=sess_a):
            with self.assertRaises(UsageError):
                local_daemon._resolve_active("ppk-portA", port="COM11")

        # Remote settle sleep must execute inside lease_heartbeat.
        hb_state = {"active": False, "slept_inside_hb": None}

        @contextmanager
        def _fake_hb(*_a, **_kw):
            hb_state["active"] = True
            try:
                yield
            finally:
                hb_state["active"] = False

        def _fake_sleep(_s):
            hb_state["slept_inside_hb"] = hb_state["active"]

        with stub_ppk_agent() as (url, _state):
            with mock.patch.object(ppk_impl, "lease_heartbeat", _fake_hb), \
                 mock.patch.object(ppk_impl.time, "sleep", side_effect=_fake_sleep):
                ppk_impl.RemotePpkBackend().measure(
                    url, platform=None, testbed_id="tb_ppk",
                    seconds=0.1, settle_s=0.05,
                )
        self.assertIs(hb_state["slept_inside_hb"], True)

        # Remote stop must not delete a newer capture record with a different token.
        state_file = os.path.join(self.root, "remote_state.json")
        with stub_ppk_agent() as (url, _state):
            with mock.patch.dict(os.environ, {"SIFLI_PPK_REMOTE_STATE": state_file}):
                remote = ppk_impl.RemotePpkBackend()
                remote.start(url, platform=None, testbed_id="tb_ppk", name="cap1")
                orig_wait = ppk_impl.RemotePpkBackend._ppk

                class _SwappingPpk:
                    def __init__(self, inner):
                        self._inner = inner

                    def __getattr__(self, item):
                        return getattr(self._inner, item)

                    def _stop(self, tok):
                        # Simulate another process replacing the state record before stop finishes.
                        data = json.loads(Path(state_file).read_text(encoding="utf-8"))
                        for k in data["captures"]:
                            data["captures"][k]["token"] = "tok_newer_other"
                        Path(state_file).write_text(json.dumps(data), encoding="utf-8")
                        return self._inner._stop(tok)

                def _wrap_ppk(self_b, lab_client, tb_id):
                    return _SwappingPpk(orig_wait(self_b, lab_client, tb_id))

                with mock.patch.object(ppk_impl.RemotePpkBackend, "_ppk", _wrap_ppk):
                    remote.stop(url, platform=None, testbed_id="tb_ppk")
                data = json.loads(Path(state_file).read_text(encoding="utf-8"))
                self.assertEqual(len(data["captures"]), 1)
                only = next(iter(data["captures"].values()))
                self.assertEqual(only["token"], "tok_newer_other")

        fake = FakePpk2Backend(samples=[0.1, 0.1, 0.1, 0.1])
        local = ppk_impl.LocalPpkBackend(lambda port, mv: fake, sleeper=lambda _s: None)
        with mock.patch("sdk_py_actions.instruments.ppk.LocalPpkBackend", return_value=local):
            res = self.runner.invoke(
                self.cli, ["ppk", "probe", "--seconds", "0.1", "--min-ua", "2.0", "--strict"], obj=make_sdk_ctx()
            )
        self.assertIsInstance(res.exception, FatalError)
        self.assertEqual(res.exception.exit_code, 2)

    def test_status_filters_active_session_by_explicit_port(self):
        rec_com7 = {
            "session_id": "ppk-com7",
            "origin": "explicit",
            "port": "COM7",
            "host": "127.0.0.1",
            "tcp_port": 1,
            "token": "tok7",
        }
        opened_ports = []

        def _build(port, _mv=None):
            opened_ports.append(port)
            fake = FakePpk2Backend(samples=[10.0, 10.0])
            fake._port = port
            return fake

        local = ppk_impl.LocalPpkBackend(_build, session_dir=os.path.join(self.root, "status_port_sess"), use_daemon=True)
        with mock.patch("lab.instruments.ppk2.daemon.list_sessions", return_value=[rec_com7]), \
             mock.patch("lab.instruments.ppk2.daemon.resolve_session", return_value=rec_com7), \
             mock.patch.object(local, "_daemon_request", return_value={"session_id": "ppk-com7", "port": "COM7"}):
            st_match = local.status(port="COM7")
            st_other = local.status(port="COM9")
        self.assertEqual(st_match["mode"], "local-session")
        self.assertEqual(st_match["session_id"], "ppk-com7")
        self.assertEqual(st_other["mode"], "local")
        self.assertEqual(opened_ports, ["COM9"])


if __name__ == "__main__":
    unittest.main()
