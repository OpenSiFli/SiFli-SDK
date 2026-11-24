# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0

"""USB CDC-ACM virtual COM port -- the part of the README a bare board can check."""

import pytest

PROMPT = r"msh [^>\n]*>"
PAYLOAD = "123456"
STATE = {}

def _require(key: str) -> None:
    """Fail instead of skipping when an earlier step did not get there.

    A skip would let the case end green without ever running vcom_write, which is
    what this case exists to prove; failing keeps that hole visible.
    """
    if not STATE.get(key):
        pytest.fail(f"requires {key!r} from an earlier step")

def test_shell_is_alive(dut):
    dut.send_line("")
    dut.expect(PROMPT, timeout=30)
    STATE["shell"] = True

def test_vcom_write_reports_success(dut):
    _require("shell")

    dut.send_line("vcom_write " + PAYLOAD)
    dut.expect(r"write succ!", timeout=30)
    dut.expect(PROMPT, timeout=30)

    STATE["wrote"] = True

def test_console_is_still_alive_after_the_write(dut):
    """The write must not wedge the shell or trip an assert in the USB stack.

    "write succ!" alone would also be printed by a device that hangs right
    after it, so the shell is asked for one more prompt.
    """
    _require("wrote")

    dut.send_line("")
    dut.expect(PROMPT, timeout=30)

    STATE["alive"] = True
