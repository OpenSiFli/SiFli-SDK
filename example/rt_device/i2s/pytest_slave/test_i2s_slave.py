# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0

"""Receive over I2S in slave mode and let the DMA fill the whole buffer.

The rx side is clocked by the on-chip audio path even with nothing on the I2S pins, so one
board fills the buffer; read this suite as "the receive path runs and reports every step",
not as "bytes crossed a wire".
"""

import re

import pytest

PROMPT = r"msh [^>\n]*>"
RX_COMMAND = "i2s rx 1 16000 16"

# The last size the example reports with its buffer full: 163 reports of 6400 bytes.
FULL_BUFFER = 1043200
SIZE_RE = r"\[EX_I2S\]I2S RX\. size:(\d+)"

PLAYBACK_TIMEOUT = 180

STATE = {}

def _require(key):
    if not STATE.get(key):
        pytest.skip("earlier step did not complete: %s" % key)

def test_shell_is_alive(dut):
    dut.send_line("")
    dut.expect(PROMPT, timeout=30)
    STATE["prompt"] = True

def test_rx_starts_in_slave_mode(dut):
    _require("prompt")
    dut.send_line(RX_COMMAND)
    dut.expect(r"\[EX_I2S\]I2S RX\.", timeout=30)
    dut.expect(
        r"\[EX_I2S\]Config i2s parameter: channel 1, samplerate 16000, bitwidth 16",
        timeout=30,
    )
    dut.expect(r"i2s rx mode config slave", timeout=10)
    dut.expect(r"\[EX_I2S\]i2s_start_rx", timeout=30)
    STATE["started"] = True

def test_rx_fills_the_whole_buffer(dut):
    _require("started")
    line = dut.expect(SIZE_RE, timeout=60)
    size = int(re.search(SIZE_RE, line).group(1))
    assert size > 0, "no bytes were received at all: %r" % line

    while size < FULL_BUFFER:
        line = dut.expect(SIZE_RE, timeout=60)
        nxt = int(re.search(SIZE_RE, line).group(1))
        assert nxt > size, "byte count went backwards: %d after %d" % (nxt, size)
        size = nxt

    STATE["size"] = size
    assert size == FULL_BUFFER, (
        "the slave stopped at %d bytes instead of %d" % (size, FULL_BUFFER)
    )

def test_rx_reports_finished_and_returns_to_shell(dut):
    _require("started")
    dut.expect(r"\[EX_I2S\]I2S RX finished\.", timeout=30)
    dut.expect(PROMPT, timeout=30)

def test_playback_drains_the_received_buffer(dut):
    """Play the buffer the receive step filled, closing the chain.

    ``i2s rx`` left the received audio in the same RAM buffer ``audprc tx``
    reads from, so this is the play half of the README's two-board chain; a
    silent speaker is expected, only the drain is asserted.
    """
    _require("size")
    dut.send_line("audprc tx 1 16000 16")
    dut.expect(r"\[EX_I2S\]audprc_tx_entry", timeout=30)
    dut.expect(r"\[EX_I2S\]Play finished\.", timeout=PLAYBACK_TIMEOUT)
    dut.expect(PROMPT, timeout=30)
