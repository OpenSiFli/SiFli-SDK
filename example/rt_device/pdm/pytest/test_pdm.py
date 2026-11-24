# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0

"""pdm record/play coverage for example/rt_device/pdm."""

import re
import time

import pytest

PROMPT = r"msh [^>\n]*>"

STATE: dict = {}

def _require(key):
    if not STATE.get(key):
        pytest.skip(f"the {key} step did not run")

def test_shell_is_alive(dut):
    """The shell must answer before any command is sent."""
    dut.send_line("")
    dut.expect(PROMPT, timeout=30)
    STATE["shell"] = True

def test_pdm_record(dut):
    """pdm open starts a recording session that survives the flash erase."""
    _require("shell")
    dut.send_line("pdm open 2 16 16000")
    dut.expect(r"example_pdm_record_start", timeout=30)          # src/main.c:359
    dut.expect(r"PDM opened", timeout=30)                        # src/main.c:372
    dut.expect(r"pdm_record_init", timeout=30)                   # src/main.c:187
    dut.expect(r"erasing flash\.", timeout=30)                   # src/main.c:214
    dut.expect(r"erase finished\.", timeout=120)                 # src/main.c:220
    dut.expect(r"CONFIG ch 2 samplefmt 16 samplerate 16000", timeout=30)  # src/main.c:390
    dut.expect(PROMPT, timeout=30)
    STATE["record"] = True

def test_pdm_stop_stores_audio(dut):
    """pdm stop flushes the cache and reports a non-zero total size."""
    _require("record")
    time.sleep(3)  # three seconds of audio; the ISR keeps filling, this is not a handshake
    dut.send_line("pdm stop")
    dut.expect(r"example_pdm_record_stop", timeout=30)           # src/main.c:411
    dut.expect(r"pdm_record_deinit", timeout=30)                 # src/main.c:229
    matched = dut.expect(r"FINSH\. Total size : 0x([0-9a-fA-F]+)", timeout=60)  # src/main.c:179
    dut.expect(PROMPT, timeout=30)
    size = int(re.search(r"0x([0-9a-fA-F]+)", matched).group(1), 16)
    assert size > 0, f"the record path stored no audio (FINSH. Total size : 0x{size:x})"
    STATE["stop"] = True

def test_pdm_play(dut):
    """pdm play sends the recording out and returns when the data is drained."""
    _require("stop")
    dut.send_line("pdm play 2 16 16000")
    dut.expect(r"pdm_record_play", timeout=30)                   # src/main.c:311
    dut.expect(r"PDM start play\.", timeout=30)                  # src/main.c:336
    dut.expect(r"PDM play end\.", timeout=180)                   # src/main.c:341
    dut.expect(PROMPT, timeout=30)
