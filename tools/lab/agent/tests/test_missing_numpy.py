# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""The agent starts without numpy; only the PPK2 capability degrades.

numpy is an optional dependency of the PPK2 decoder, not of the agent: a bench
without a PPK2 must still load its configuration and serve HTTP. Each case runs
in a fresh interpreter whose import machinery refuses numpy, so the test process
(which uses numpy itself) is not affected and no module already imported can
mask a module-level import.
"""

from __future__ import annotations

import json
import subprocess
import sys
import unittest

from _support import LabTestCase
from _support import TOOLS_DIR

_SCENARIO_SCRIPT = r"""
import json
import os
import sys


def _port(index):
    if os.name == "nt":
        return f"COM{index}"
    if sys.platform == "darwin":
        return f"/dev/cu.usbmodem{index}"
    return f"/dev/ttyACM{index}"


class _BlockNumpy:
    def find_spec(self, fullname, path=None, target=None):
        if fullname == "numpy" or fullname.startswith("numpy."):
            raise ModuleNotFoundError("No module named 'numpy'", name="numpy")
        return None


def _config(ppk2):
    testbed = {
        "id": "tb_01",
        "platform": "sf32lb52-lcd_n16r8",
        "console": {"port": _port(13)},
        "connections": [],
    }
    if ppk2:
        testbed["connections"].append(
            {"fixture": "ppk2", "ppk2": {"port": "COM7", "voltage_mv": 3300}}
        )
    return {
        "runner": {
            "name": "test-runner",
            "host": "127.0.0.1",
            "port": 0,
            "console_poll": 0.01,
        },
        "testbed": [testbed],
    }


def _request(base, method, path, body=None):
    import urllib.error
    import urllib.request

    data = None if body is None else json.dumps(body).encode("utf-8")
    request = urllib.request.Request(base + path, data=data, method=method)
    if data is not None:
        request.add_header("Content-Type", "application/json")
    try:
        with urllib.request.urlopen(request, timeout=10) as response:
            return response.status, json.loads(response.read() or b"{}")
    except urllib.error.HTTPError as error:
        return error.code, json.loads(error.read() or b"{}")


scenario = sys.argv[1]
tools_dir = sys.argv[2]
root = sys.argv[3]
sys.path.insert(0, tools_dir)
sys.modules.pop("numpy", None)
sys.meta_path.insert(0, _BlockNumpy())

if scenario == "imports":
    from lab.agent.config import parse_runner_config
    from lab.instruments.ppk2 import protocol
    from lab.instruments.ppk2.base import parse_ppk2_options

    options = parse_ppk2_options({"port": "COM7", "voltage_mv": 3300})
    config = parse_runner_config(_config(False), source="<memory>", sdk_root=root)
    result = {
        "numpy_loaded": "numpy" in sys.modules,
        "port": options.port,
        "voltage_mv": options.voltage_mv,
        "testbeds": [testbed.id for testbed in config.testbeds],
        "voltage_command": protocol.encode_voltage(3300).hex(),
    }
elif scenario == "runtime":
    from lab.agent.config import parse_runner_config
    from lab.agent.testbed import LabManager
    from lab.agent.testbed import TestBedRuntime

    config = parse_runner_config(_config(False), source="<memory>", sdk_root=root)
    manager = LabManager(config, sdk_root=root)
    runtime = manager.get("tb_01")
    result = {
        "numpy_loaded": "numpy" in sys.modules,
        "testbeds": manager.ids(),
        "is_runtime": isinstance(runtime, TestBedRuntime),
    }
elif scenario == "ppk2":
    from lab.agent.config import parse_runner_config
    from lab.instruments.ppk2 import create_service
    from lab.instruments.ppk2.null import UnsupportedPpk2
    from lab.agent.server import LabAgentServer
    from lab.agent.testbed import LabManager

    config = parse_runner_config(_config(True), source="<memory>", sdk_root=root)
    service = create_service(config.testbeds[0])
    manager = LabManager(config, sdk_root=root)
    server = LabAgentServer(manager)
    server.start_background()
    try:
        base = server.url
        cap_status, cap_payload = _request(
            base, "GET", "/testbed/tb_01/ppk2/capabilities"
        )
        alloc_status, alloc_payload = _request(
            base,
            "POST",
            "/allocate",
            {
                "roles": [
                    {"role": "dut", "testbed_id": "tb_01", "fixtures": ["ppk2"]}
                ]
            },
        )
    finally:
        server.stop()
    result = {
        "numpy_loaded": "numpy" in sys.modules,
        "is_unsupported": isinstance(service.backend, UnsupportedPpk2),
        "reason": service.capabilities()["reason"],
        "capabilities_status": cap_status,
        "capabilities_supported": cap_payload.get("supported"),
        "capabilities_reason": cap_payload.get("reason"),
        "allocate_status": alloc_status,
        "allocate_code": alloc_payload.get("code"),
    }
else:
    raise SystemExit(f"unknown scenario: {scenario}")

print(json.dumps(result))
"""


class TestAgentWithoutNumpy(LabTestCase):
    def run_scenario(self, scenario):
        root = self.mkdir("sdk_root")
        completed = subprocess.run(
            [sys.executable, "-c", _SCENARIO_SCRIPT, scenario, TOOLS_DIR, root],
            cwd=self.root,
            capture_output=True,
            text=True,
            encoding="utf-8",
            timeout=120,
        )
        self.assertEqual(
            completed.returncode,
            0,
            f"scenario {scenario} failed:\n{completed.stderr}",
        )
        return json.loads(completed.stdout.strip().splitlines()[-1])

    def test_config_and_options_import_without_numpy(self):
        result = self.run_scenario("imports")
        self.assertFalse(result["numpy_loaded"])
        self.assertEqual(result["port"], "COM7")
        self.assertEqual(result["voltage_mv"], 3300)
        self.assertEqual(result["testbeds"], ["tb_01"])
        self.assertTrue(result["voltage_command"])

    def test_a_testbed_without_ppk2_builds_without_numpy(self):
        result = self.run_scenario("runtime")
        self.assertFalse(result["numpy_loaded"])
        self.assertEqual(result["testbeds"], ["tb_01"])
        self.assertTrue(result["is_runtime"])

    def test_ppk2_degrades_to_unsupported_naming_numpy(self):
        result = self.run_scenario("ppk2")
        self.assertFalse(result["numpy_loaded"])
        self.assertTrue(result["is_unsupported"])
        self.assertIn("numpy", result["reason"])
        self.assertNotIn("pyserial", result["reason"])
        self.assertEqual(result["capabilities_status"], 200)
        self.assertFalse(result["capabilities_supported"])
        self.assertIn("numpy", result["capabilities_reason"])
        self.assertEqual(result["allocate_status"], 501)
        self.assertEqual(result["allocate_code"], "ppk2_unsupported")


if __name__ == "__main__":
    unittest.main()
