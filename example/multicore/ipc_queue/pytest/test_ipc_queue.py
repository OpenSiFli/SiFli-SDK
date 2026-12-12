# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""End-to-end check of the ipc_queue example: start the LCPU and drive the queue.

The example prints nothing until the HCPU shell sends a message, so a
read-only console harness cannot check it. This suite types the commands
through `dut` and asserts on the `rx:` lines. The LCPU's own console is
`dut.stream("lcpu")`; one test reads it to assert the payload the LCPU prints,
which is the README's own example.

Three properties shape the code below:

* the suite does not reset the board itself. The runner opens the console and
  *then* resets the board, so the boot transcript is already retained when
  pytest starts; calling `dut.reset()` here would drain that transcript, and on
  a bench where the suite cannot reach the reset it would leave the boot test
  waiting for output that can no longer arrive. The other side of that: on a
  bench whose reset method is ``auto`` the download boots before the console
  opens, so no banner is retained and ``test_boot_and_shell`` cannot pass. That
  is a limit of that bench, not a firmware fault.
* `lcpu on` has no acknowledgement, and a message written before the LCPU has
  opened the queue can lose its notification. `_ensure_lcpu` therefore polls
  with up to three sends instead of sleeping. `QUIET_WINDOW` after the first
  success collects the extra replies those sends may still produce; without it
  a later test could count leftovers as its own reply.
* `dut` is session-scoped and its `expect` cursor only moves forward, so every
  test drains what is left before sending its command -- a stale reply left
  behind could otherwise satisfy this one's expectation.

Two consoles are read. The HCPU-side tests below still see only the fixed reply
`rx: lcpu received msg`, which carries no attribution; the LCPU-console test
adds the LCPU's own `rx: <payload>` line, so it proves which text the LCPU
read. What remains unproved is narrower: the fixed reply that reaches the HCPU
still has no attribution (the LCPU's own `send()` prints nothing), and the
HCPU-side tests cannot attribute a reply to one particular warm-up send.
"""

from __future__ import annotations

import time

#: The prompt is ``msh />`` with a DFS working directory and ``msh >`` without.
PROMPT = r"msh [^>\n]*>"

#: The banner line RT-Thread prints once per boot.
BOOT = "- SiFli Corporation"

#: The fixed reply the LCPU sends after it reads a message, as the HCPU prints
#: it. Deliberately literal: it is the contract this suite checks.
REPLY = "rx: lcpu received msg"

#: Budget for one reply, used for the retry loop and for every read window.
REPLY_TIMEOUT = 10.0

#: Budget for the shell prompt. It matches the boot test's own wait so that a
#: test selected alone with ``-k`` is not the first to run out of patience.
PROMPT_TIMEOUT = 30.0

#: How long to keep reading after the LCPU is known to be up, so that replies
#: still in flight from the warm-up sends cannot leak into a later test.
QUIET_WINDOW = 2.0

#: Set once `lcpu on` has been followed by a successful round trip in this
#: session. Tests that need the LCPU call `_ensure_lcpu`, so each of them also
#: works when selected alone with ``-k``.
_LCPU_READY = False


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


def _ensure_lcpu(dut):
    """Start the LCPU once per session and leave no reply behind for later tests."""
    global _LCPU_READY

    if _LCPU_READY:
        return

    dut.drain()
    _wait_prompt(dut)
    # `lcpu on` prints nothing at all, so there is no acknowledgement to wait
    # for: the reply to a message is the only proof the other core is up.
    dut.send_line("lcpu on")
    # No fixed sleep: the send/expect loop below is the poll. A message written
    # while the LCPU has not opened the queue still succeeds -- it stays in the
    # sender's ring buffer and its notification can be lost -- so the first
    # sends may produce nothing until the LCPU is running.
    for attempt in range(3):
        dut.send_line(f"send ipc_warmup_{attempt}")
        try:
            dut.expect(REPLY, timeout=REPLY_TIMEOUT)
            break
        except AssertionError:
            if attempt == 2:
                raise

    # The successful attempt may have left more messages in the queue than the
    # one reply already consumed; keep reading until the console goes quiet, so
    # that a later test cannot count a leftover reply as its own.
    _collect(dut, QUIET_WINDOW)
    dut.drain()
    _LCPU_READY = True


def test_boot_and_shell(dut):
    """The banner and the prompt are in the transcript the runner already kept.

    The runner opens the console first and resets the board afterwards, so this
    output was captured rather than raced. Resetting again here would discard
    that transcript, and this test would then wait out its whole timeout for a
    boot that already happened.
    """
    dut.expect(BOOT, timeout=30)
    dut.expect(PROMPT, timeout=20)


def test_lcpu_on_and_first_round_trip(dut):
    """Starting the LCPU and sending a message gets the fixed reply back.

    The work is `_ensure_lcpu`'s first call: it types `lcpu on` and proves the
    round trip for the first time. A later call is a no-op.
    """
    _ensure_lcpu(dut)


def test_second_round_trip_is_a_new_reply(dut):
    """A second message is answered exactly once inside its own window.

    `_ensure_lcpu` has already drained what was in flight and the console is
    drained again before the write, so exactly one reply in this window can be
    attributed to the message sent here. The count is the stronger claim: it
    also fails a firmware that answers twice.
    """
    _ensure_lcpu(dut)
    dut.drain()
    _wait_prompt(dut)
    dut.send_line("send ipc_probe_b")
    text = _collect(dut, REPLY_TIMEOUT)
    assert text.count(REPLY) == 1, text


def test_hcpu_does_not_read_its_own_message(dut):
    """The message leaves the HCPU, and only the LCPU's single reply comes back.

    Both assertions are needed. Exactly one reply fails a firmware that answers
    twice, and the missing message text fails one that reads its own write;
    either assertion alone would pass on a firmware that does the other thing
    wrong, or never answers at all.
    """
    _ensure_lcpu(dut)
    dut.drain()
    _wait_prompt(dut)
    dut.send_line("send ipc_probe_echo")
    text = _collect(dut, REPLY_TIMEOUT)
    assert text.count(REPLY) == 1, text
    assert "rx: ipc_probe_echo" not in text, text


def test_lcpu_console_prints_the_sent_message(dut):
    """The README's own example, read on the LCPU's console.

    The HCPU-side tests can only see the fixed reply `rx: lcpu received msg`,
    which says nothing about which text was read. Here the LCPU prints the
    payload itself, so the assertion names the exact message typed on the HCPU
    shell.

    No prompt check afterwards: the LCPU's `rx:` line is printed by its receive
    thread, and the LCPU shell prints no new prompt for a message it did not
    take, so waiting for one would only time out.
    """
    lcpu = dut.stream("lcpu")
    _ensure_lcpu(dut)
    # Drop the LCPU boot log and the warm-up replies `_ensure_lcpu` provoked, so
    # the text read below can only come from the send typed here.
    lcpu.drain()
    dut.send_line('send "Hello LCPU, this is HCPU"')
    lcpu.expect(r"rx: Hello LCPU, this is HCPU", timeout=REPLY_TIMEOUT)
