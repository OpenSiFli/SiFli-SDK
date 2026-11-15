# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""End-to-end check of the data_service example: subscribe, request, notify.

Most of the example's output arrives on its own -- the HCPU prints its
subscribe result at boot and the LCPU pushes a notification every 5 s -- but
the request direction needs a command typed at the HCPU shell. This suite
reads the boot transcript the runner kept, types `request` through `dut`, and
asserts on the `data rsp:` / `data ntf:` / `data2 ind:` lines the HCPU prints.

Only the HCPU console is observed. The LCPU prints on its own uart, which the
bench cannot see, so the only evidence that the other core served the request
or pushed a notification is what the HCPU prints on its behalf.

Four properties shape the code below:

* the suite does not reset the board itself. The runner opens the console and
  *then* resets the board, so the boot transcript is already retained when
  pytest starts; calling `dut.reset()` here would drain that transcript, and on
  a bench where the suite cannot reach the reset it would leave the boot test
  waiting for output that can no longer arrive. The other side of that: on a
  bench whose reset method is ``auto`` the download boots before the console
  opens, so no banner is retained and the boot test cannot pass. That is a
  limit of that bench, not a firmware fault.
* the boot test reads one long window and asserts over the whole of it, instead
  of consuming `Subscribe result` with an `expect` first. The LCPU starts its
  5 s push loop on its own schedule, so a push can land before the HCPU's
  subscribe reply; an `expect` on the reply would then move the cursor past
  those lines, and the following expectations would wait for output that had
  already been read.
* `dut` is session-scoped and its `expect` cursor only moves forward, so every
  later test drains what is left before sending its command -- a stale reply
  left behind could otherwise satisfy this one's expectation.
* the automatic pushes keep coming every 5 s in every test. They carry a
  counter, so they cannot be confused with a `request` reply, but they do mean
  that "the console was quiet" is never a usable condition.

What this suite cannot prove with a single console: that the `data rsp` value
was produced by the LCPU's handler rather than by the HCPU printing an
increasing counter of its own. The reply carries no attribution. The two
requests do prove that each request is answered, and the notification tests
prove that both push paths keep producing fresh values.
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

#: How long to read at the start of the session. It has to cover the retained
#: transcript plus the HCPU's subscribe reply and the first two automatic
#: pushes, which arrive at 5 s intervals after the LCPU starts.
BOOT_WINDOW = 30.0

#: Budget for the reply to one `request`. The LCPU answers as soon as its
#: service thread runs the queued message, so this is generous by design.
REPLY_TIMEOUT = 10.0

#: Sampling window for the later automatic pushes. The LCPU alternates the two
#: kinds every 5 s, so 25 s carries about five pushes -- at least two of each
#: kind, which is what makes the strictly-increasing check meaningful.
NOTIFY_WINDOW = 25.0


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


def test_boot_subscribe_and_first_notifications(dut):
    """The HCPU subscribed and the LCPU's first two pushes arrived.

    The whole window is read once and asserted as a transcript, rather than
    chained as `expect` calls, because the subscribe reply and the LCPU's first
    pushes come from different threads and either can be printed first. A
    forward-only cursor that consumed `Subscribe result` could step over a push
    that arrived before it.

    The counters start from zero on the LCPU, so a clean reset gives
    `data2 ind:1` (the first loop pass calls `trigger2`) and then `data ntf:2`
    (the second calls `trigger`). Their order is asserted as well: it is the
    observable signature of the alternating loop.

    A `Subscribe result:-1` means the HCPU subscribed before the LCPU had
    registered the service. That is a race in the example, and it is reported
    as a failure here with the console text attached -- not skipped, and not
    relaxed to accept either value.
    """
    text = _collect(dut, BOOT_WINDOW)
    assert BOOT in text, text

    match = re.search(r"Subscribe result:(-?\d+)", text)
    assert match, text
    assert int(match.group(1)) == 0, text

    # Match the number, not a prefix: `"data2 ind:1" in text` would also be
    # satisfied by `data2 ind:10`..`19`, which is exactly the "not a clean
    # reset" case this test is meant to catch. The lookahead accepts the end of
    # the line (`\r`) and any other non-digit, and tolerates a `msh />` prompt
    # in front of the asynchronous push.
    first = re.search(r"data2 ind:1(?=\D|$)", text)
    second = re.search(r"data ntf:2(?=\D|$)", text)
    assert first, text
    assert second, text
    assert first.start() < second.start(), text


def test_request_response_and_counter_increases(dut):
    """Two `request` commands are answered, and the second counter is larger.

    The value in `data rsp:<n>` is the LCPU's service counter, which its
    handler increments for every request. An automatic `trigger`/`trigger2`
    between the two requests increments the same counter, so the second value
    must be strictly larger either way -- that is why the assertion is `>` and
    not `+ 1`.

    This proves that both requests reached the LCPU and that both replies came
    back to the HCPU's callback.
    """
    dut.drain()
    _wait_prompt(dut)
    dut.send_line("request")
    text = _collect(dut, REPLY_TIMEOUT)
    first = re.search(r"data rsp:(\d+)", text)
    assert first, text
    v1 = int(first.group(1))

    dut.send_line("request")
    text = _collect(dut, REPLY_TIMEOUT)
    second = re.search(r"data rsp:(\d+)", text)
    assert second, text
    v2 = int(second.group(1))

    assert v2 > v1, (v1, v2, text)


def test_later_notifications_are_monotonic(dut):
    """Both automatic push paths keep producing new, increasing values.

    The LCPU alternates `trigger2` (`data2 ind:<n>`) and `trigger`
    (`data ntf:<n>`) every 5 s, and both increment the same counter. Over the
    sampling window each kind should appear at least twice, so there is at
    least one pair to compare.

    Strictly increasing values prove these are fresh pushes rather than the
    framework replaying an earlier message to the client. A stalled push path
    shows up either as a missing kind or as a repeated value.
    """
    dut.drain()
    _wait_prompt(dut)
    text = _collect(dut, NOTIFY_WINDOW)

    ntf = [int(value) for value in re.findall(r"data ntf:(\d+)", text)]
    ind = [int(value) for value in re.findall(r"data2 ind:(\d+)", text)]

    assert ntf, text
    assert ind, text
    # The docstring's "at least two of each" is part of the design: with a
    # single value the strictly-increasing check below would pass vacuously.
    assert len(ntf) >= 2, ntf
    assert len(ind) >= 2, ind
    assert all(b > a for a, b in zip(ntf, ntf[1:])), ntf
    assert all(b > a for a, b in zip(ind, ind[1:])), ind
