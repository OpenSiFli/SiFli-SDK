# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0

"""Hardware test for the i2s example."""
import pytest

PROMPT = r"msh [^>\n]*>"

BUFFER_FILL_TIMEOUT = 120

RECORD_TIMEOUT = 180

STATE = {}

def _require(key):
    if not STATE.get(key):
        pytest.skip(f"the {key} step did not run")

def test_shell_is_alive(dut):
    dut.send_line("")
    dut.expect(PROMPT, timeout=30)
    STATE["shell"] = True

def test_recording_fills_the_ram_buffer(dut):
    """Record from the codec into the buffer that ``i2s tx`` sends out.

    This is the first step of the chain the README describes (record, send,
    play). The codec clocks frames whether or not a microphone is wired, so
    the buffer fills with silence on a bare board; never reaching "recording
    finished" is a codec or microphone-power failure, not a quiet input.
    """
    _require("shell")
    dut.send_line("audprc rx 1 16000 16")
    dut.expect(r"\[EX_I2S\]Start recording\.", timeout=30)
    dut.expect(r"\[EX_I2S\]audprc_rx_entry", timeout=30)
    dut.expect(r"\[EX_I2S\]recording\. size:\d+", timeout=60)
    dut.expect(r"\[EX_I2S\]recording finished\. size:[1-9]\d*", timeout=RECORD_TIMEOUT)
    dut.expect(r"\[EX_I2S\]Recording finished\.", timeout=30)
    dut.expect(PROMPT, timeout=30)
    STATE["recorded"] = True

def test_tx_drains_the_ram_buffer(dut):
    _require("recorded")
    dut.send_line("i2s tx 1 16000 16")
    dut.expect(r"\[EX_I2S\]I2S TX:", timeout=30)
    dut.expect(r"\[EX_I2S\]i2s_tx_entry", timeout=30)
    dut.expect(r"\[EX_I2S\]i2s_start_tx", timeout=30)
    dut.expect(r"\[EX_I2S\]I2S TX finished\.", timeout=BUFFER_FILL_TIMEOUT)
    dut.expect(r"\[EX_I2S\]i2s_stop_tx", timeout=30)
    dut.expect(PROMPT, timeout=30)
    STATE["tx"] = True
