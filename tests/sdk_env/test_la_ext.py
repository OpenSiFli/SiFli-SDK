#!/usr/bin/env python
#
# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
#
# SPDX-License-Identifier: Apache-2.0
"""Tests for ``sdk.py la`` (local, remote, and offline NPZ analysis; no hardware)."""

from __future__ import annotations

import base64
import io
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
from unittest import mock

from click.testing import CliRunner

ROOT = Path(__file__).resolve().parents[2]
TOOLS_DIR = ROOT / "tools"
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

from sdk_py_actions import la_ext  # noqa: E402
from sdk_py_actions.cli.context import SdkConfig  # noqa: E402
from sdk_py_actions.cli.registry import CommandRegistry  # noqa: E402
from sdk_py_actions.errors import FatalError  # noqa: E402
from sdk_py_actions.errors import UsageError  # noqa: E402
from sdk_py_actions.instruments import la as la_impl  # noqa: E402


def build_cli():
    registry = CommandRegistry(api_version=2)
    la_ext.register(registry)
    return registry.build_click(lambda: None, "sdk")


def make_sdk_ctx():
    return {"sdk_context": mock.Mock(config=SdkConfig(), runner=mock.Mock(), env={})}


def make_capture_npz(
    edges,
    *,
    samplerate=1_000_000,
    samples=10_000,
    levels=None,
) -> bytes:
    """Build a ``capture.npz`` matching ``sigrok.py::derive`` without numpy."""

    def _npy_bytes(descr, shape, body):
        header = str({"descr": descr, "fortran_order": False, "shape": shape}).encode("latin-1")
        pad_len = (16 - ((10 + len(header) + 1) % 16)) % 16
        header = header + (b" " * pad_len) + b"\n"
        return b"\x93NUMPY\x01\x00" + struct.pack("<H", len(header)) + header + body

    meta = {
        "samplerate": samplerate,
        "samples": samples,
        "channels": sorted(edges),
        "trigger": {},
    }
    if levels is not None:
        meta["levels"] = dict(levels)
    meta_text = json.dumps(meta)
    meta_body = meta_text.encode("utf-32-le")

    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        zf.writestr("meta.npy", _npy_bytes(f"<U{len(meta_text)}", (), meta_body))
        for ch, positions in edges.items():
            body = b"".join(struct.pack("<Q", p) for p in positions)
            zf.writestr(f"pos_{ch}.npy", _npy_bytes("<u8", (len(positions),), body))
    return buf.getvalue()


class FakeLaBackend:
    name = "fake"
    supported = True

    def __init__(self, npz_bytes: bytes, *, fail_poll=False, decode_error=None):
        self.npz_bytes = npz_bytes
        self.fail_poll = fail_poll
        self.decode_error = decode_error
        self.closed = 0
        self.armed_requests = []

    def capabilities(self):
        return {
            "supported": True,
            "reason": None,
            "backend": "fake",
            "devices": [{"driver": "kingst-la2016", "conn": "2.5", "description": "Fake LA"}],
            "channels": ["CH0", "CH1"],
            "max_samplerate": 48_000_000,
            "trigger_modes": ["edge", "level"],
            "firmware": {
                "ok": True,
                "search_paths": ["/fw"],
                "files": ["kingst-la2016a1-fpga.bitstream"],
            },
            "kingstvis_running": False,
        }

    def start(self, request, directory):
        self.armed_requests.append(request)
        npz_path = os.path.join(directory, "capture.npz")
        vcd_path = os.path.join(directory, "capture.vcd")
        Path(npz_path).write_bytes(self.npz_bytes)
        Path(vcd_path).write_bytes(b"$timescale 1 us $end\n")
        return {"dir": directory, "npz": npz_path, "vcd": vcd_path, "request": request}

    def poll(self, handle):
        return 1 if self.fail_poll else 0

    def stop(self, handle):
        return None

    def derive(self, handle):
        return {
            "summary": {
                "samplerate": 1_000_000,
                "samples": 10_000,
                "duration_s": 0.01,
                "trigger_armed": bool(handle["request"].trigger),
                "channels": {"CH0": {"edges": 6, "initial_level": 0}},
            },
            "artifacts": {
                "npz": "capture.npz",
                "vcd": "capture.vcd",
            },
        }

    def decode(self, handle, stack):
        if self.decode_error:
            raise RuntimeError(self.decode_error)
        return {
            "annotations": {
                spec.id: {
                    "total": 1,
                    "items": [{"start_s": 0.0, "end_s": 0.001, "text": "0x55"}],
                }
                for spec in stack
            }
        }

    def close(self, handle):
        self.closed += 1


@contextmanager
def stub_la_agent(npz_bytes: bytes, *, fail_artifact=False, fail_close=False, decode_error=None):
    state = {"requests": [], "token": "tok_la_1"}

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
                                "id": "tb_la",
                                "platform": "dpi-hdk_lb575",
                                "busy": False,
                                "fixtures": ["logic_analyzer"],
                                "program": {"sha256": "cafebabe"},
                            }
                        ]
                    },
                )
                return
            if path == "/testbed/tb_la/la/capabilities":
                self._send_json(
                    200,
                    {
                        "supported": True,
                        "reason": None,
                        "backend": "stub",
                        "devices": [{"driver": "kingst-la2016", "conn": "2.5", "description": "Stub LA"}],
                        "channels": ["CH0", "CH1"],
                        "max_samplerate": 48_000_000,
                        "trigger_modes": ["edge", "level"],
                        "firmware": {
                            "ok": True,
                            "search_paths": ["/fw"],
                            "files": ["kingst-la2016a1-fpga.bitstream"],
                        },
                        "kingstvis_running": False,
                        "wiring": {"CH0": "SCL", "CH1": "SDA"},
                    },
                )
                return
            if path == f"/testbed/tb_la/la/{state['token']}/wait":
                payload = {
                    "state": "done",
                    "summary": {
                        "samplerate": 1_000_000,
                        "samples": 10_000,
                        "duration_s": 0.01,
                        "trigger_armed": True,
                        "channels": {"CH0": {"edges": 6, "initial_level": 0}},
                    },
                    "artifacts": {
                        "npz": {"size": len(npz_bytes)},
                        "vcd": {"size": 10},
                    },
                    "annotations": {
                        "uart": {
                            "total": 1,
                            "items": [{"start_s": 0.0, "end_s": 0.001, "text": "OK"}],
                        }
                    },
                }
                if decode_error:
                    payload["details"] = {"decode_error": decode_error}
                self._send_json(200, payload)
                return
            if path == f"/testbed/tb_la/la/{state['token']}/artifact":
                if fail_artifact:
                    self._send_json(500, {"error": "injected artifact failure", "code": "capture_failed"})
                    return
                data = b"vcd-bytes!" if "name=vcd" in query else npz_bytes
                self._send_json(
                    200,
                    {
                        "name": "vcd" if "name=vcd" in query else "npz",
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
                        "testbed": "tb_la",
                        "holder": body.get("holder"),
                        "expires_in": 1800,
                        "program": {"sha256": "cafebabe"},
                    },
                )
                return
            if path == "/testbed/tb_la/la/arm":
                self._send_json(
                    200,
                    {
                        "token": state["token"],
                        "expected_samples": 10_000,
                        "samplerate": body.get("samplerate", 1_000_000),
                    },
                )
                return
            if path == f"/testbed/tb_la/la/{state['token']}/close":
                if fail_close:
                    self._send_json(500, {"error": "injected close failure", "code": "capture_failed"})
                    return
                self._send_json(200, {"closed": True})
                return
            if path == f"/testbed/tb_la/la/{state['token']}/stop":
                self._send_json(200, {"state": "stopped"})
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


class LaTestCase(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory(prefix="test_la_ext_")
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


class TestLaParsers(unittest.TestCase):
    def test_parse_rate(self):
        self.assertEqual(la_impl.parse_rate("48M"), 48_000_000)
        self.assertEqual(la_impl.parse_rate("1MHz"), 1_000_000)
        self.assertEqual(la_impl.parse_rate("500k"), 500_000)
        self.assertEqual(la_impl.parse_rate("1.5M"), 1_500_000)
        self.assertEqual(la_impl.parse_rate("1000000"), 1_000_000)
        for bad in ("0", "-1", "abc", "", "9" * 310, "1" + "0" * 305 + "G"):
            with self.assertRaises(UsageError):
                la_impl.parse_rate(bad)

    def test_parse_channels_triggers_decoders_names(self):
        self.assertEqual(la_impl.parse_channels(["CH0,CH1", "CH2"]), ("CH0", "CH1", "CH2"))
        self.assertEqual(
            la_impl.parse_triggers(["CH0=rising", "CH1=LOW"]),
            {"CH0": "rising", "CH1": "low"},
        )
        self.assertEqual(
            la_impl.parse_decoders(["uart", "spi:clk=CH0,mosi=CH1"]),
            [
                {"id": "uart", "options": {}},
                {"id": "spi", "options": {"clk": "CH0", "mosi": "CH1"}},
            ],
        )
        self.assertEqual(la_impl.parse_names(["CH0=SCL", "CH1=SDA"]), {"CH0": "SCL", "CH1": "SDA"})


class TestOfflineAnalyze(LaTestCase):
    def test_initial_level_controls_duty_cycle(self):
        # Asymmetric waveform: intervals 800, 200, 800, 200, 800 (period 1000 -> 1000 Hz)
        edges = {"CH0": (200, 1000, 1200, 2000, 2200, 3000)}
        low_path = os.path.join(self.root, "low.npz")
        high_path = os.path.join(self.root, "high.npz")
        none_path = os.path.join(self.root, "none.npz")
        Path(low_path).write_bytes(make_capture_npz(edges, levels={"CH0": 0}))
        Path(high_path).write_bytes(make_capture_npz(edges, levels={"CH0": 1}))
        Path(none_path).write_bytes(make_capture_npz(edges, levels=None))

        res_low = self.runner.invoke(self.cli, ["la", "analyze", low_path, "--json"], obj=make_sdk_ctx())
        self.assertEqual(res_low.exit_code, 0, res_low.output)
        ch_low = json.loads(res_low.output)["channels"]["CH0"]
        self.assertAlmostEqual(ch_low["frequency_hz"], 1000.0)
        self.assertAlmostEqual(ch_low["duty_cycle"], 0.8)

        res_high = self.runner.invoke(self.cli, ["la", "analyze", high_path, "--json"], obj=make_sdk_ctx())
        self.assertEqual(res_high.exit_code, 0, res_high.output)
        self.assertAlmostEqual(json.loads(res_high.output)["channels"]["CH0"]["duty_cycle"], 0.2)

        res_none = self.runner.invoke(self.cli, ["la", "analyze", none_path, "--json"], obj=make_sdk_ctx())
        self.assertEqual(res_none.exit_code, 0, res_none.output)
        self.assertIsNone(json.loads(res_none.output)["channels"]["CH0"]["duty_cycle"])

    def test_analyze_exports_kvdat_and_sr_and_rejects_corrupt(self):
        npz_path = os.path.join(self.root, "cap.npz")
        kvdat_path = os.path.join(self.root, "cap.kvdat")
        sr_path = os.path.join(self.root, "cap.sr")
        Path(npz_path).write_bytes(
            make_capture_npz({"CH0": (200, 1000, 1200, 2000)}, samples=3000, levels={"CH0": 0})
        )
        res = self.runner.invoke(
            self.cli,
            [
                "la", "analyze", npz_path, "--channel", "CH0",
                "--kvdat", kvdat_path, "--sr", sr_path, "--name", "CH0=PWM", "--json",
            ],
            obj=make_sdk_ctx(),
        )
        self.assertEqual(res.exit_code, 0, res.output)
        self.assertIn(b"kvdat\x00\x00\x00", Path(kvdat_path).read_bytes())
        self.assertIn(b"PWM", Path(kvdat_path).read_bytes())
        self.assertTrue(zipfile.is_zipfile(sr_path))

        bad_path = os.path.join(self.root, "bad.npz")
        Path(bad_path).write_bytes(b"not a zip")
        bad = self.runner.invoke(self.cli, ["la", "analyze", bad_path], obj=make_sdk_ctx())
        self.assertIsInstance(bad.exception, FatalError)
        self.assertEqual(bad.exception.exit_code, 2)


class TestLocalLa(LaTestCase):
    def test_info_and_capture_with_exports(self):
        npz = make_capture_npz({"CH0": (200, 1000, 1200, 2000)}, samples=3000, levels={"CH0": 0})
        fake = FakeLaBackend(npz)
        local = la_impl.LocalLaBackend(lambda _opts: fake)
        kvdat_path = os.path.join(self.root, "local.kvdat")
        sr_path = os.path.join(self.root, "local.sr")
        npz_path = os.path.join(self.root, "local.npz")
        vcd_path = os.path.join(self.root, "local.vcd")
        with mock.patch("sdk_py_actions.instruments.la.LocalLaBackend", return_value=local):
            info = self.runner.invoke(self.cli, ["la", "info", "--json"], obj=make_sdk_ctx())
            self.assertEqual(info.exit_code, 0, info.output)
            info_payload = json.loads(info.output)
            self.assertTrue(info_payload["supported"])
            self.assertTrue(info_payload["firmware"]["ok"])

            info_text = self.runner.invoke(self.cli, ["la", "info"], obj=make_sdk_ctx())
            self.assertEqual(info_text.exit_code, 0, info_text.output)
            self.assertIn("firmware  : ok", info_text.output)

            cap = self.runner.invoke(
                self.cli,
                [
                    "la", "capture", "--channels", "CH0", "--rate", "1M", "--time", "0.01",
                    "--trigger", "CH0=rising", "--decode", "uart:rx=CH0",
                    "--analyze", "--kvdat", kvdat_path, "--sr", sr_path,
                    "--npz", npz_path, "--vcd", vcd_path, "--json",
                ],
                obj=make_sdk_ctx(),
            )
        self.assertEqual(cap.exit_code, 0, cap.output)
        payload = json.loads(cap.output)
        self.assertAlmostEqual(payload["analysis"]["channels"]["CH0"]["frequency_hz"], 1000.0)
        self.assertEqual(payload["annotations"]["uart"]["items"][0]["text"], "0x55")
        self.assertTrue(os.path.isfile(kvdat_path))
        self.assertTrue(zipfile.is_zipfile(sr_path))
        self.assertTrue(os.path.isfile(npz_path))
        self.assertTrue(os.path.isfile(vcd_path))
        self.assertGreaterEqual(fake.closed, 1)

    def test_time_and_samples_exclusive(self):
        res = self.runner.invoke(
            self.cli,
            ["la", "capture", "--channels", "CH0", "--time", "0.1", "--samples", "100"],
            obj=make_sdk_ctx(),
        )
        self.assertIsInstance(res.exception, UsageError)

    def test_wait_timeout_samples_and_validation(self):
        self.assertEqual(
            la_impl._resolve_wait_timeout(
                None, time_s=None, samples=50_000_000, samplerate=1_000_000
            ),
            60.0,
        )
        self.assertEqual(
            la_impl._resolve_wait_timeout(
                None, time_s=0.1, samples=None, samplerate=1_000_000
            ),
            10.1,
        )
        self.assertEqual(
            la_impl._resolve_wait_timeout(
                None, time_s=295.0, samples=None, samplerate=1_000_000
            ),
            300.0,
        )
        for bad in (-1.0, 0.0, float("nan"), float("inf"), 301.0):
            with self.assertRaises(UsageError):
                la_impl._resolve_wait_timeout(
                    bad, time_s=0.1, samples=None, samplerate=1_000_000
                )
        with self.assertRaises(UsageError):
            la_impl._resolve_wait_timeout(
                None, time_s=301.0, samples=None, samplerate=1_000_000
            )
        with self.assertRaises(UsageError):
            la_impl._resolve_wait_timeout(
                None, time_s=None, samples=301_000_000, samplerate=1_000_000
            )

    def test_local_capture_decode_error_exits_2_and_preserves_output(self):
        npz = make_capture_npz({"CH0": (200, 1000, 1200, 2000)}, samples=3000, levels={"CH0": 0})
        fake = FakeLaBackend(npz, decode_error="unknown decoder baddec")
        local = la_impl.LocalLaBackend(lambda _opts: fake)
        npz_path = os.path.join(self.root, "decode_err.npz")
        with mock.patch("sdk_py_actions.instruments.la.LocalLaBackend", return_value=local):
            res_text = self.runner.invoke(
                self.cli,
                [
                    "la", "capture", "--channels", "CH0", "--rate", "1M", "--time", "0.01",
                    "--decode", "baddec", "--npz", npz_path,
                ],
                obj=make_sdk_ctx(),
            )
            res_json = self.runner.invoke(
                self.cli,
                [
                    "la", "capture", "--channels", "CH0", "--rate", "1M", "--time", "0.01",
                    "--decode", "baddec", "--json",
                ],
                obj=make_sdk_ctx(),
            )
        self.assertIsInstance(res_text.exception, FatalError)
        self.assertEqual(res_text.exception.exit_code, 2)
        self.assertIn("capture   :", res_text.output)
        self.assertIn("decode error: unknown decoder baddec", res_text.output)
        self.assertTrue(os.path.isfile(npz_path))
        self.assertIsInstance(res_json.exception, FatalError)
        self.assertEqual(res_json.exception.exit_code, 2)
        self.assertEqual(
            json.loads(res_json.output)["details"]["decode_error"],
            "unknown decoder baddec",
        )

    def test_unwritable_export_paths_exit_2(self):
        npz = make_capture_npz({"CH0": (200, 1000, 1200, 2000)}, samples=3000, levels={"CH0": 0})
        fake = FakeLaBackend(npz)
        local = la_impl.LocalLaBackend(lambda _opts: fake)
        missing_kvdat = os.path.join(self.root, "no_such_dir", "out.kvdat")
        missing_npz = os.path.join(self.root, "no_such_dir", "out.npz")
        with mock.patch("sdk_py_actions.instruments.la.LocalLaBackend", return_value=local):
            for extra in (["--kvdat", missing_kvdat], ["--npz", missing_npz]):
                res = self.runner.invoke(
                    self.cli,
                    ["la", "capture", "--channels", "CH0", "--rate", "1M", "--time", "0.01"] + extra,
                    obj=make_sdk_ctx(),
                )
                self.assertIsInstance(res.exception, FatalError)
                self.assertEqual(res.exception.exit_code, 2)


class TestRemoteLa(LaTestCase):
    def test_info_takes_no_lease_and_reports_wiring(self):
        npz = make_capture_npz({"CH0": (200, 1000, 1200, 2000)}, samples=3000, levels={"CH0": 0})
        with stub_la_agent(npz) as (url, state):
            res = self.runner.invoke(
                self.cli, ["la", "info", "--agent-url", url, "--json"], obj=make_sdk_ctx()
            )
            res_text = self.runner.invoke(
                self.cli, ["la", "info", "--agent-url", url], obj=make_sdk_ctx()
            )
        self.assertEqual(res.exit_code, 0, res.output)
        payload = json.loads(res.output)
        self.assertEqual(payload["wiring"], {"CH0": "SCL", "CH1": "SDA"})
        self.assertTrue(payload["firmware"]["ok"])
        self.assertEqual(res_text.exit_code, 0, res_text.output)
        self.assertIn("firmware  : ok", res_text.output)
        self.assertNotIn("/debug/lease", [entry[1] for entry in state["requests"]])

    def test_capture_merges_wiring_with_name_override(self):
        npz = make_capture_npz(
            {"CH0": (200, 1000, 1200, 2000), "CH1": (300, 900, 1500, 2100)},
            samples=3000,
            levels={"CH0": 0, "CH1": 1},
        )
        kvdat_path = os.path.join(self.root, "remote.kvdat")
        with stub_la_agent(npz) as (url, state):
            res = self.runner.invoke(
                self.cli,
                [
                    "la", "capture", "--agent-url", url, "--testbed-id", "tb_la",
                    "--channels", "CH0,CH1", "--rate", "1M", "--time", "0.01",
                    "--analyze", "--kvdat", kvdat_path, "--name", "CH0=CLK_OVERRIDE",
                    "--json",
                ],
                obj=make_sdk_ctx(),
            )
        self.assertEqual(res.exit_code, 0, res.output)
        blob = Path(kvdat_path).read_bytes()
        self.assertIn(b"CLK_OVERRIDE", blob)
        self.assertIn(b"SDA", blob)
        self.assertNotIn(b"SCL", blob)
        paths = [entry[1] for entry in state["requests"]]
        self.assertIn("/testbed/tb_la/la/tok_la_1/close", paths)

    def test_capture_closes_token_on_artifact_error(self):
        npz = make_capture_npz({"CH0": (200, 1000, 1200, 2000)}, samples=3000, levels={"CH0": 0})
        with stub_la_agent(npz, fail_artifact=True) as (url, state):
            res = self.runner.invoke(
                self.cli,
                [
                    "la", "capture", "--agent-url", url, "--testbed-id", "tb_la",
                    "--channels", "CH0", "--rate", "1M", "--time", "0.01", "--analyze",
                ],
                obj=make_sdk_ctx(),
            )
        self.assertIsInstance(res.exception, FatalError)
        self.assertEqual(res.exception.exit_code, 2)
        paths = [entry[1] for entry in state["requests"]]
        self.assertIn("/testbed/tb_la/la/tok_la_1/close", paths)

    def test_remote_capture_decode_error_exits_2_and_preserves_output(self):
        npz = make_capture_npz({"CH0": (200, 1000, 1200, 2000)}, samples=3000, levels={"CH0": 0})
        with stub_la_agent(npz, decode_error="invalid decoder option") as (url, state):
            res_text = self.runner.invoke(
                self.cli,
                [
                    "la", "capture", "--agent-url", url, "--testbed-id", "tb_la",
                    "--channels", "CH0", "--rate", "1M", "--time", "0.01",
                    "--decode", "uart:bad=1",
                ],
                obj=make_sdk_ctx(),
            )
            res_json = self.runner.invoke(
                self.cli,
                [
                    "la", "capture", "--agent-url", url, "--testbed-id", "tb_la",
                    "--channels", "CH0", "--rate", "1M", "--time", "0.01",
                    "--decode", "uart:bad=1", "--json",
                ],
                obj=make_sdk_ctx(),
            )
        self.assertIsInstance(res_text.exception, FatalError)
        self.assertEqual(res_text.exception.exit_code, 2)
        self.assertIn("decode error: invalid decoder option", res_text.output)
        self.assertIsInstance(res_json.exception, FatalError)
        self.assertEqual(res_json.exception.exit_code, 2)
        self.assertEqual(
            json.loads(res_json.output)["details"]["decode_error"],
            "invalid decoder option",
        )
        paths = [entry[1] for entry in state["requests"]]
        self.assertIn("/testbed/tb_la/la/tok_la_1/close", paths)

    def test_capture_preserves_primary_error_when_close_fails(self):
        npz = make_capture_npz({"CH0": (200, 1000, 1200, 2000)}, samples=3000, levels={"CH0": 0})
        with stub_la_agent(npz, fail_artifact=True, fail_close=True) as (url, state):
            res = self.runner.invoke(
                self.cli,
                [
                    "la", "capture", "--agent-url", url, "--testbed-id", "tb_la",
                    "--channels", "CH0", "--rate", "1M", "--time", "0.01", "--analyze",
                ],
                obj=make_sdk_ctx(),
            )
        self.assertIsInstance(res.exception, FatalError)
        self.assertEqual(res.exception.exit_code, 2)
        self.assertIn("injected artifact failure", str(res.exception))
        paths = [entry[1] for entry in state["requests"]]
        self.assertIn("/testbed/tb_la/la/tok_la_1/close", paths)


class TestLaPolicies(LaTestCase):
    def test_cross_mode_and_non_loopback_guards(self):
        for args in (
            ["la", "info", "--platform", "b"],
            ["la", "info", "--agent-url", "http://127.0.0.1:1", "--driver", "fx2lafw"],
            ["la", "info", "--agent-url", "http://10.0.0.2:8760"],
        ):
            res = self.runner.invoke(self.cli, args, obj=make_sdk_ctx())
            self.assertIsInstance(res.exception, UsageError, f"{args}: {res.exception!r}")

    def test_imports_without_numpy(self):
        probe = f"""
import sys
sys.path.insert(0, {str(TOOLS_DIR)!r})

class NoNumpy:
    def find_spec(self, name, path=None, target=None):
        if name.split(".", 1)[0] == "numpy":
            raise ModuleNotFoundError("blocked numpy", name="numpy")
        return None

sys.meta_path.insert(0, NoNumpy())
import sdk_py_actions.la_ext as mod
assert mod.EXTENSION_ID == "la"
assert "numpy" not in sys.modules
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
