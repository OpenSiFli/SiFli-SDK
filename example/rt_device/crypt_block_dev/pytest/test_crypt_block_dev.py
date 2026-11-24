# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0

"""Check the encrypted filesystem created by crypt_block_dev."""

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

def test_crypt_verify_round_trip(dut):
    _require("shell")
    dut.send_line("crypt_verify /verify.bin")
    dut.expect(r"Wrote 1MB random data to '/verify\.bin'", timeout=120)
    dut.expect(r"Verify PASS: all 512KB at offset 512KB match", timeout=120)
    dut.expect(PROMPT, timeout=30)
    STATE["verified"] = True

def test_crypt_raw_read(dut):
    _require("verified")
    dut.send_line("crypt_raw_read 64")
    dut.expect(r"crypt_raw_read: sectors=64, blocks_per_call=1, time=[\d.]+ s, speed=[\d.]+ MBps", timeout=60)
    dut.expect(PROMPT, timeout=30)
