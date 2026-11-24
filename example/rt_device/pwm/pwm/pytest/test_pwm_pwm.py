# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0

"""pwm_set / incap_start / incap_stop coverage for example/rt_device/pwm/pwm."""

import pytest

PROMPT = r"msh [^>\n]*>"

INCAP_NAME = r"(incap3c2|incap2c1)"

STATE: dict = {}

def _require(key):
    if not STATE.get(key):
        pytest.skip(f"the {key} step did not run")

def _expect_op_ok(dut, timeout=20):
    """Consume the command output; fail if the PWM device lookup failed."""
    matched = dut.expect(r"find pwmt1 err|" + PROMPT, timeout=timeout)
    assert "find pwmt1 err" not in matched, "pwmt1 is not registered, pwm_set could not run"

def test_shell_is_alive(dut):
    """The shell must answer before any command is sent."""
    dut.send_line("")
    dut.expect(PROMPT, timeout=30)
    STATE["shell"] = True

def test_pwm_set_duty(dut):
    """pwm_set applies the requested duty cycle to pwmt1 channel 2."""
    _require("shell")
    dut.send_line("pwm_set 42 1000")
    dut.expect(r"pwm_set:percentage:42,period:1000000,freq:1000hz", timeout=20)  # src/main.c:135
    _expect_op_ok(dut)
    STATE["pwm_set"] = True

def test_pwm_set_clamps_invalid_percentage(dut):
    """A percentage above 100 is reported and replaced by 20 %."""
    _require("pwm_set")
    dut.send_line("pwm_set 200 1000")
    dut.expect(r"warning: invalid percentage 200, valid range is 0~100, use 20", timeout=20)  # src/main.c:296
    dut.expect(r"pwm_set:percentage:20,period:1000000,freq:1000hz", timeout=20)
    _expect_op_ok(dut)

def test_pwm_set_rejects_invalid_period(dut):
    """A period outside 1..65000 us is reported and replaced by 1000 us."""
    _require("pwm_set")
    dut.send_line("pwm_set 42 70000")
    dut.expect(r"warning: invalid period_us 70000, valid range is 1~65000, use 1000", timeout=20)  # src/main.c:308
    dut.expect(r"pwm_set:percentage:42,period:1000000,freq:1000hz", timeout=20)
    _expect_op_ok(dut)

def test_incap_start(dut):
    """incap_start restores the PWM output and starts the input capture."""
    _require("pwm_set")
    dut.send_line("pwm_set 42 1000")
    dut.expect(r"pwm_set:percentage:42,period:1000000,freq:1000hz", timeout=20)
    _expect_op_ok(dut)

    dut.send_line("incap_start")
    dut.expect(r"pwm_set:percentage:0,period:1000000,freq:1000hz", timeout=30)     # src/main.c:204
    dut.expect(r"pwm_set:percentage:42,period:1000000,freq:1000hz", timeout=20)    # src/main.c:242
    dut.expect(r"input capture started on " + INCAP_NAME, timeout=20)              # src/main.c:245
    dut.expect(PROMPT, timeout=20)
    STATE["incap"] = True

def test_incap_start_twice(dut):
    """A second incap_start is refused instead of reopening the device."""
    _require("incap")
    dut.send_line("incap_start")
    dut.expect(r"input capture already started", timeout=20)                       # src/main.c:182
    dut.expect(PROMPT, timeout=20)

def test_capture_loop_runs(dut):
    """The capture loop reports real pulse widths; the jumper must be fitted."""
    _require("incap")
    dut.expect(r"captured: pulse=\d+ us, (HIGH|LOW)", timeout=30)                     # src/main.c:102-103
    STATE["capture"] = True

def test_incap_stop(dut):
    """incap_stop closes the capture device."""
    _require("capture")
    dut.send_line("incap_stop")
    dut.expect(r"input capture stopped", timeout=20)                               # src/main.c:275
    dut.expect(PROMPT, timeout=20)

def test_incap_stop_twice(dut):
    """A second incap_stop reports that nothing is running."""
    _require("capture")
    dut.send_line("incap_stop")
    dut.expect(r"input capture not started", timeout=20)                           # src/main.c:265
    dut.expect(PROMPT, timeout=20)
