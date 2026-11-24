# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0

"""Hardware test for the audprc example."""
import pytest

PROMPT = r"msh [^>\n]*>"

BUFFER_FILL_TIMEOUT = 120
PLAY_TIMEOUT = 120

STATE = {}

def _require(key):
    if not STATE.get(key):
        pytest.skip(f"the {key} step did not run")

def test_shell_is_alive(dut):
    dut.send_line("")
    dut.expect(PROMPT, timeout=30)
    STATE["shell"] = True

def test_recording_fills_the_ram_buffer(dut):
    _require("shell")
    dut.send_line("audprc rx 1 16000 16")
    dut.expect(r"audprc_rx_entry", timeout=30)
    dut.expect(r"codec input parameter:sub_type=4 channels 1, rate 16000, bits 16", timeout=30)
    dut.expect(r"start_rx", timeout=30)
    dut.expect(r"Record finished\.", timeout=BUFFER_FILL_TIMEOUT)
    dut.expect(r"RX finished\.", timeout=30)
    dut.expect(r"stop_rx", timeout=30)
    dut.expect(PROMPT, timeout=30)
    STATE["recorded"] = True

def test_playback_drains_the_buffer(dut):
    _require("recorded")
    dut.send_line("audprc tx 1 16000 16")
    dut.expect(r"audprc_tx_entry", timeout=30)
    dut.expect(r"prc_codec : sub_type=1 channel 1, samplerate 16000, bits 16", timeout=30)
    dut.expect(r"start_tx", timeout=30)
    dut.expect(r"Play finished\.", timeout=PLAY_TIMEOUT)
    dut.expect(r"stop_tx", timeout=30)
    dut.expect(PROMPT, timeout=30)
    STATE["played"] = True

def test_loopback_starts_and_stops(dut):
    _require("played")
    dut.send_line("audprc txrx 1 16000 16 1 16000 16")
    dut.expect(r"example_audprc_tx_rx\r?\n", timeout=30)
    dut.expect(r"audprc_rx_tx_entry", timeout=30)
    dut.expect(r"start_txrx", timeout=30)

    dut.send_line("audprc txrxstop")
    dut.expect(r"example_audprc_tx_rx_stop", timeout=30)
    dut.expect(PROMPT, timeout=30)
    STATE["loopback"] = True
