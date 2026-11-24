# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0

"""Drive the "bt" shell command of the rt_bt_app framework."""

PROMPT = r"msh [^>\n]*>"
STATE: dict = {}

def _require(key: str) -> None:
    if not STATE.get(key):
        import pytest
        pytest.skip(f"needs {key} from an earlier test")

def test_shell_is_alive(dut):
    dut.send_line("")
    dut.expect(PROMPT, timeout=30)
    STATE["shell"] = True

def test_bt_lists_services(dut):
    _require("shell")
    dut.send_line("bt")
    dut.expect(r"registered BT services:", timeout=10)
    dut.expect(r"hfp\s+\(event group 0x41\)", timeout=10)
    dut.expect(r'use "bt <service>" to list its sub-commands', timeout=10)
    dut.expect(PROMPT, timeout=10)
    STATE["services"] = True

def test_bt_lists_hfp_subcommands(dut):
    _require("services")
    dut.send_line("bt hfp")
    dut.expect(r"usage: bt hfp <sub-command> \[args\.\.\.\]", timeout=10)
    dut.expect(r"start_inquiry", timeout=10)
    dut.expect(r"hfp_connect", timeout=10)
    dut.expect(PROMPT, timeout=10)
