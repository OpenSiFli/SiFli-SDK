# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""End-to-end check of the acpu_task example: dispatch tasks to the ACPU.

The example prints nothing until the HCPU shell sends `run_acpu <n>`, so a
read-only console harness cannot check it. This suite types the commands
through `dut` and asserts on the strings the ACPU returns.

Only the HCPU console is observed. The ACPU has its own uart4, which is not
wired to this bench, so the only evidence that the other core ran is what the
HCPU prints on its behalf: the `LOG_I` line carrying the returned string, and
`acpu_printf` output, which is forwarded to the HCPU console.

Three properties shape the code below:

* the suite does not reset the board itself. The runner opens the console and
  *then* resets the board, so the boot transcript is already retained when
  pytest starts; calling `dut.reset()` here would drain that transcript, and on
  a bench where the suite cannot reach the reset it would leave the boot test
  waiting for output that can no longer arrive. The other side of that: on a
  bench whose reset method is ``auto`` the download boots before the console
  opens, so no banner is retained and `test_boot_and_shell` cannot pass. That
  is a limit of that bench, not a firmware fault.
* `run_acpu` blocks: `acpu_run_task` waits up to 1000 ms for the result and
  RT_ASSERTs on timeout, so on success the result string and the returning
  prompt arrive in the same burst. Each test reads a fixed window instead of
  chaining expectations -- `acpu_printf` output and the `LOG_I` result come
  from different queues and threads, so neither can be asserted to come first.
* `dut` is session-scoped and its `expect` cursor only moves forward, so every
  test drains what is left before sending its command -- a stale reply left
  behind could otherwise satisfy this one's expectation.

What this suite cannot prove with a single console: that the returned string
came from the ACPU rather than from the HCPU printing a fixed string itself.
The reply carries no attribution, and the ACPU side is not observable here.
"""

from __future__ import annotations

import re
import time

#: The prompt is ``msh />`` with a DFS working directory and ``msh >`` without.
PROMPT = r"msh [^>\n]*>"

#: The banner line RT-Thread prints once per boot.
BOOT = "- SiFli Corporation"

#: Budget for the shell prompt. It matches the boot test's own wait so that a
#: test selected alone with ``-k`` is not the first to run out of patience.
PROMPT_TIMEOUT = 30.0

#: How long to keep reading after sending the command. The ACPU holds the call
#: for at most 1 s before asserting, and the result plus the prompt reach the
#: console right after that; 5 s covers the transfer with room to spare.
RESULT_WINDOW = 5.0


def _collect(dut, seconds):
    """Read the console for ``seconds`` and return everything it said."""
    text = ""
    deadline = time.monotonic() + seconds
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            return text
        text += dut.read(min(0.5, remaining))


def _wait_prompt(dut):
    """Wait until the shell is ready to take a command."""
    dut.send_line("")
    dut.expect(PROMPT, timeout=PROMPT_TIMEOUT)


def test_boot_and_shell(dut):
    """The banner and the prompt are in the transcript the runner already kept.

    The runner opens the console first and resets the board afterwards, so this
    output was captured rather than raced. Resetting again here would discard
    that transcript, and this test would then wait out its whole timeout for a
    boot that already happened. A bench whose reset method is ``auto`` boots
    before the console opens, so this test cannot pass there.
    """
    dut.expect(BOOT, timeout=30)
    dut.expect(PROMPT, timeout=20)


def test_task0_returns_its_string(dut):
    """`run_acpu 0` returns ACPU_TASK_0's string, then the shell comes back.

    The window is read as a whole rather than as two chained `expect` calls:
    the `acpu mem total=` line is forwarded by `acpu_printf` through one
    request, the `LOG_I` line carries the result through another, and their
    order is not guaranteed. The prompt is part of the same assertion because
    `run_acpu` blocks -- a dispatch that never completed would also produce no
    prompt.

    `acpu mem total=` is asserted as well, since it exercises the ACPU-to-HCPU
    printf channel with an argument, not just a fixed string. It is a secondary
    assertion: if this board turns out not to print it, the expectation has to
    be re-checked against the firmware rather than skipped.

    The other task's string must not appear: a firmware that answered every
    request with both strings would otherwise satisfy both task tests.
    """
    dut.drain()
    _wait_prompt(dut)
    dut.send_line("run_acpu 0")
    text = _collect(dut, RESULT_WINDOW)
    assert re.search(r"I/main[^\r\n]*task_0", text), text
    assert "task_1" not in text, text
    assert re.search(PROMPT, text), text
    assert re.search(r"acpu mem total=\d+ used=\d+", text), text


def test_task1_returns_its_string(dut):
    """`run_acpu 1` returns ACPU_TASK_1's string, then the shell comes back.

    ACPU_TASK_1 only sends its result, so this window checks the dispatch path
    without the printf round trip from the previous test. The other task's
    string must not appear, for the same reason as in the previous test.
    """
    dut.drain()
    _wait_prompt(dut)
    dut.send_line("run_acpu 1")
    text = _collect(dut, RESULT_WINDOW)
    assert re.search(r"I/main[^\r\n]*task_1", text), text
    assert "task_0" not in text, text
    assert re.search(PROMPT, text), text


def test_unknown_task_is_reported(dut):
    """An out-of-range id is answered by the ACPU's default branch.

    `run_acpu <n>` passes `atoi(argv[1]) + ACPU_TASK_0` to the dispatcher, and
    ACPU_TASK_0 is 1, so `run_acpu 2` asks for id 3 -- no case in the ACPU's
    switch, which prints `acpu: unknown task id 3` and returns `unknown task`.
    Both halves are asserted: the printf shows the id the ACPU actually
    received, the result string shows the default branch answered rather than
    silently dropped the request. Neither of the two known task strings may
    appear, so an answer that also dispatched a real task is still a failure.
    """
    dut.drain()
    _wait_prompt(dut)
    dut.send_line("run_acpu 2")
    text = _collect(dut, RESULT_WINDOW)
    assert re.search(r"I/main[^\r\n]*unknown task", text), text
    assert "acpu: unknown task id 3" in text, text
    assert "task_0" not in text, text
    assert "task_1" not in text, text
    assert re.search(PROMPT, text), text
