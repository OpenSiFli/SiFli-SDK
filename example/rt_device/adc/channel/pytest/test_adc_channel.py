# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0

"""Hardware checks for example/rt_device/adc/channel."""

import re

import pytest

PROMPT = r"msh [^>\n]*>"
VOLTAGE = r"ch\[0\]voltage=(\d+);"
READING = r"rt_adc_read:0,value:(\d+)"
END_MARKER = r"spi adc end!"

MAX_MV10 = 33000  # the 52X reference is 3.3 V; readings are in 0.1 mV units

STATE = {}

def _require(key):
    if not STATE.get(key):
        pytest.skip("earlier step did not pass, skipping")

def _number(dut, pattern, timeout):
    text = dut.expect(pattern, timeout=timeout)
    found = re.search(pattern, text)
    assert found, "pattern %r matched but carried no number: %r" % (pattern, text)
    return int(found.group(1))

def test_the_boot_sample_is_reported(dut):
    """The banner, one sample and the end marker, in the order the example prints them."""
    dut.expect("Start adc demo!", timeout=60)

    voltage = _number(dut, VOLTAGE, 30)
    reading = _number(dut, READING, 30)
    assert voltage == reading, (
        "the driver line and the rt_adc_read line report the same sample, "
        "but they disagree: %d vs %d" % (voltage, reading)
    )
    assert 0 <= reading <= MAX_MV10, (
        "the reading is %.1f mV, outside the 0..3300 mV input range"
        % (reading / 10.0)
    )

    dut.expect(END_MARKER, timeout=15)
    STATE["sampled"] = True
    STATE["reading"] = reading

def test_shell_is_alive(dut):
    """main() idles after the sample, so poke the shell to get a fresh prompt."""
    _require("sampled")
    dut.send_line("")
    dut.expect(PROMPT, timeout=30)
    STATE["shell"] = True

def test_the_adc_device_is_registered(dut):
    _require("shell")
    dut.send_line("list_device")
    text = dut.expect(r"bat1\s+Miscellaneous Device", timeout=30)
    assert "bat1" in text
    dut.expect(PROMPT, timeout=15)
    STATE["device"] = True

def test_pa28_is_switched_to_analog_input(dut):
    """dut.expect() returns only the matched text, so the mode belongs in the pattern."""
    _require("shell")
    dut.send_line("pin status 28")
    dut.expect(r"PIN 28,\s+FUNC=\d+,\s+VAL=\d+,\s+ANA_IN", timeout=30)
    dut.expect(PROMPT, timeout=15)
    STATE["pinmux"] = True
