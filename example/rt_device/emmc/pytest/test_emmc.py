# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0

"""Run the eMMC filesystem speed-test commands."""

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

def test_fs_write_512k(dut):
    _require("shell")
    dut.send_line("fs_write_ex /1.txt 512k")
    dut.expect(
        r"cmd_fs_write_t path=/1\.txt num=1024 blocks "
        r"testtime=[\d.]+uS,speed_test=[\d.]+Mb/s",
        timeout=120,
    )
    dut.expect(PROMPT, timeout=30)
    STATE["wrote"] = True

def test_fs_read_512k(dut):
    _require("wrote")
    dut.send_line("fs_read_ex /1.txt 512k")
    dut.expect(
        r"cmd_fs_read_t\s+path=/1\.txt num=1024 blocks "
        r"testtime=[\d.]+uS,speed_test=[\d.]+Mb/s",
        timeout=120,
    )
    dut.expect(PROMPT, timeout=30)
