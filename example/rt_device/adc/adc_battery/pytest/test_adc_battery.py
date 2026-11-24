# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0

"""Hardware test for the adc_battery example."""
import re

import pytest

PROMPT = r"msh [^>\n]*>"
READING = r"rt_adc_read:\s*(\d+),\s*value:\s*(\d+)"

CHANNEL_BY_PLATFORM = {
    "sf32lb52-lcd_a128r16": 7,
    "sf32lb57-lcd_n16r16_dpi": 11,
    "sf32lb58-lcd_n16r32n1_dpi": 2,
}

MIN_VALUE = 2000
MAX_VALUE = 60000

STATE = {}

def _require(key):
    if not STATE.get(key):
        pytest.skip(f"the {key} step did not run")

def _next_reading(dut, timeout=60):
    """Return (channel, value) of the next sample the example logs."""
    matched = dut.expect(READING, timeout=timeout)
    found = re.search(READING, matched)
    assert found, f"could not parse a channel/value pair out of {matched!r}"
    return int(found.group(1)), int(found.group(2))

def test_shell_is_alive(dut):
    dut.send_line("")
    dut.expect(PROMPT, timeout=30)
    STATE["shell"] = True

def test_list_device_has_bat1(dut):
    _require("shell")
    dut.send_line("list_device")
    dut.expect(r"bat1\s+Miscellaneous Device", timeout=30)
    dut.expect(PROMPT, timeout=10)
    STATE["device"] = True

def test_the_battery_channel_is_sampled(dut):
    _require("device")
    channel, _ = _next_reading(dut)
    expected = CHANNEL_BY_PLATFORM.get(dut.platform)
    if expected is None:
        pytest.fail(
            f"no battery channel is known for {dut.platform}: add it to "
            "CHANNEL_BY_PLATFORM and confirm it on the board; skipping would report "
            "a green run without ever checking which channel was sampled")
    assert channel == expected, (
        f"{dut.platform} samples battery channel {expected}, but the log says "
        f"channel {channel}; ADC_DEV_CHANNEL in src/main.c does not match the board")
    STATE["channel"] = channel

def test_the_voltage_is_in_the_battery_range(dut):
    _require("channel")
    _, value = _next_reading(dut)
    assert MIN_VALUE <= value <= MAX_VALUE, (
        f"battery reading {value} (0.1 mV units) is outside {MIN_VALUE} .. {MAX_VALUE}, "
        f"i.e. 0.2 V .. 6.0 V; a reading near zero means the channel is not wired to a supply")
    STATE["value"] = value

def test_consecutive_samples_stay_close(dut):
    _require("value")
    values = [_next_reading(dut)[1] for _ in range(5)]
    spread = max(values) - min(values)
    allowed = max(2000, int(sum(values) / len(values) * 0.10))
    assert spread <= allowed, (
        f"five consecutive samples of one battery rail differ by {spread} (0.1 mV units), "
        f"more than the {allowed} allowed: {values}; that looks like noise, not a supply")
