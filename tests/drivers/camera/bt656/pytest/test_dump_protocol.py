#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Offline checks for the UART dump protocol.

The host code that reads a dump is the only thing standing between a corrupted
serial transfer and a wrong picture that looks right, so it is worth testing
without a board: the parser's happy path, that each kind of damage is rejected
rather than tolerated, and that the reader survives a transcript arriving in
pieces. The transcripts here are built by ``encode_dump_transcript()``, which
mirrors ``bt656test_uart_dump`` in ``src/bt656_test_cmd.c``; the firmware itself
is exercised by the hardware case.
"""

import base64
import shutil
import sys
import time
import zlib
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from test_bt656_capture import DumpError
from test_bt656_capture import capture_uart
from test_bt656_capture import encode_dump_transcript
from test_bt656_capture import output_dir
from test_bt656_capture import parse_dump_text
from test_bt656_capture import png_size
from test_bt656_capture import read_dump_text
from test_bt656_capture import save_frame
from test_bt656_capture import settle_console

#: CVBS NTSC, the format project/proj.conf pins: 720x240, stride 1440.
WIDTH, HEIGHT = 720, 240


def _frame_bytes(seed: int = 7) -> bytes:
    """A frame-shaped payload with enough entropy that a swapped byte shows."""
    span = WIDTH * HEIGHT * 2
    return bytes((i * 31 + seed * 7) & 0xFF for i in range(span))


def _expect_rejection(transcript: str, needle: str) -> None:
    try:
        parse_dump_text(transcript)
    except DumpError as exc:
        assert needle in str(exc), (
            "rejected, but for another reason: %s" % exc)
    else:
        raise AssertionError("a damaged transcript was accepted: needed %r"
                             % needle)


def test_transcript_round_trip():
    """The parser returns exactly the bytes the device encoded."""
    data = _frame_bytes()

    frame = parse_dump_text(encode_dump_transcript(data, WIDTH, HEIGHT, seq=42,
                                                   signal="locked"))

    assert frame.data == data
    assert (frame.width, frame.height) == (WIDTH, HEIGHT)
    assert frame.stride == 2 * WIDTH
    assert (frame.seq, frame.signal, frame.fmt) == (42, "locked", "UYVY")
    assert frame.source == "uart"


def test_transcript_survives_crlf_and_blank_lines():
    """A console that doubles newlines, or pads, changes nothing."""
    data = _frame_bytes(seed=3)
    transcript = encode_dump_transcript(data, WIDTH, HEIGHT)

    mangled = transcript.replace("\n", "\r\n") + "\r\n\r\n"

    assert parse_dump_text(mangled).data == data


def test_one_flipped_character_is_rejected():
    """A single wrong base64 character must not survive the CRC."""
    data = _frame_bytes(seed=11)
    transcript = encode_dump_transcript(data, WIDTH, HEIGHT)

    begin_end = transcript.index("\n") + 1
    index = begin_end + len(transcript[begin_end:]) // 2
    original = transcript[index]
    # A different but still legal base64 character, so only the CRC can catch it.
    swapped = "B" if original != "B" else "C"
    corrupted = transcript[:index] + swapped + transcript[index + 1:]

    _expect_rejection(corrupted, "CRC mismatch")


def test_truncated_payload_is_rejected():
    """A transfer that stops halfway must not decode as a short frame."""
    transcript = encode_dump_transcript(_frame_bytes(seed=5), WIDTH, HEIGHT)

    _expect_rejection(transcript[:len(transcript) // 2], "BT656_DUMP_END")


def test_a_slice_is_rejected():
    """A partial dump (off/len) cannot become a whole picture."""
    data = _frame_bytes(seed=9)
    transcript = encode_dump_transcript(data, WIDTH, HEIGHT)
    header_line = transcript.splitlines()[0]

    sliced = header_line.replace("len=%d" % (WIDTH * HEIGHT * 2),
                                 "len=%d" % (WIDTH * HEIGHT)) + "\r\n"
    payload = base64.b64encode(data[:WIDTH * HEIGHT]).decode("ascii")
    sliced += payload + "\nBT656_DUMP_END len=%d sent=%d crc32=0x%08X\n" % (
        WIDTH * HEIGHT, WIDTH * HEIGHT,
        zlib.crc32(data[:WIDTH * HEIGHT]) & 0xFFFFFFFF)

    _expect_rejection(sliced, "slice")


def test_padded_stride_is_rejected():
    """A stride wider than 2*width would skew the picture, so it is refused."""
    data = _frame_bytes(seed=13)
    transcript = encode_dump_transcript(data, WIDTH, HEIGHT, line=120)
    begin, rest = transcript.split("\n", 1)

    skewed = begin.replace("stride=%d" % (2 * WIDTH), "stride=%d" % (2 * WIDTH + 32))
    _expect_rejection(skewed + "\n" + rest, "stride")


def test_inconsistent_total_is_rejected():
    """The header's byte count must agree with stride*height."""
    transcript = encode_dump_transcript(_frame_bytes(seed=17), WIDTH, HEIGHT)
    begin, rest = transcript.split("\n", 1)
    total = WIDTH * HEIGHT * 2

    # total and len agree with each other, so only the stride*height check can
    # catch it -- which is the point: a plausible header over the wrong size.
    broken = (begin.replace("total=%d " % total, "total=%d " % (total - 2))
                   .replace("len=%d " % total, "len=%d " % (total - 2)))
    _expect_rejection(broken + "\n" + rest, "total")


def test_short_send_is_rejected():
    """An END line that admits it sent less than the frame is a failure."""
    transcript = encode_dump_transcript(_frame_bytes(seed=19), WIDTH, HEIGHT)
    total = WIDTH * HEIGHT * 2

    broken = transcript.replace("sent=%d" % total, "sent=%d" % (total - 1))
    _expect_rejection(broken, "sent")


def test_missing_end_is_rejected():
    """A header with no END line is not a frame."""
    transcript = encode_dump_transcript(_frame_bytes(seed=23), WIDTH, HEIGHT)
    header = transcript.split("\n", 1)[0]

    _expect_rejection(header + "\n", "BT656_DUMP_END")


class _ScriptedConsole:
    """A console that hands out prepared chunks, then silence."""

    def __init__(self, chunks):
        self._chunks = list(chunks)
        self.sent = []

    @property
    def remaining(self):
        return len(self._chunks)

    def send_line(self, command):
        self.sent.append(command)

    def drain(self):
        return None

    def read(self, timeout=0.2):
        return self._chunks.pop(0) if self._chunks else ""


def _pieces(text: str, size: int = 97):
    """Split a transcript at boundaries unrelated to its 120-column lines."""
    return [text[index:index + size] for index in range(0, len(text), size)]


def test_capture_rebuilds_a_frame_from_small_pieces():
    """The reader must survive a transcript arriving in arbitrary pieces.

    The parser tests above are handed whole strings; this is the layer that
    reads the console, and the piece boundaries deliberately do not line up with
    the base64 lines -- a reader that assumed one read per line fails here.
    """
    data = _frame_bytes(seed=31)
    transcript = encode_dump_transcript(data, WIDTH, HEIGHT, seq=5)
    console = _ScriptedConsole(_pieces(transcript))

    frame = capture_uart(console, settle=False, stall_timeout=1.0)

    assert frame.data == data
    assert frame.source == "uart"
    assert console.sent == ["bt656test_uart_dump"]


def test_a_console_that_dies_mid_frame_is_rejected():
    """Half a transfer is a failed dump, not half a picture."""
    transcript = encode_dump_transcript(_frame_bytes(seed=33), WIDTH, HEIGHT)
    console = _ScriptedConsole(_pieces(transcript[:len(transcript) // 3]))

    try:
        capture_uart(console, settle=False, stall_timeout=0.2)
    except DumpError as exc:
        assert "stalled" in str(exc), "rejected, but as %r" % str(exc)[:120]
    else:
        raise AssertionError("a console that stopped mid-frame was accepted")


def test_a_silent_console_is_rejected():
    """No header at all is the command not running, and the error says so."""
    try:
        read_dump_text(_ScriptedConsole([]), preamble_timeout=0.2)
    except DumpError as exc:
        assert "BT656_DUMP_BEGIN" in str(exc)
    else:
        raise AssertionError("a silent console was accepted")


def test_settle_waits_for_the_autorun_to_finish():
    """The boot autorun must be over before a dump starts.

    This is the failure that was measured on hardware: the suites' PASS lines
    and the driver's ulog landed inside a live dump, 501 foreign characters in
    a 460,800-character payload. A quiet gap *inside* the autorun must not be
    mistaken for the end -- the driver waits seconds between cases.
    """
    console = _ScriptedConsole([
        "SiFli SDK BT.656 driver tests (Unity)\n",
        "test_bt656_api.c:1:bt656_api.init_idempotent:PASS\n",
        "",                                     # the gap between cases
        "",                                     # still nothing
        "unity: 11 case(s) selected, 0 failure(s)\n",
        "msh />",
    ])

    settle_console(console, deadline=5.0)

    assert console.remaining == 1, (
        "settle_console returned before the autorun's summary; %d chunk(s) left, "
        "so the dump would have started mid-run" % console.remaining)


def test_settle_does_not_wait_when_nothing_is_running():
    """A build without autorun pays one read, not the whole deadline."""
    console = _ScriptedConsole(["SiFli SDK BT.656 driver tests (Unity)\n"])

    started = time.monotonic()
    settle_console(console, deadline=30.0)
    elapsed = time.monotonic() - started

    assert console.remaining == 0
    assert elapsed < 5.0, "waited %.1fs on a console with no autorun" % elapsed


def test_png_of_a_synthetic_frame_is_written():
    """End to end offline: transcript -> frame -> PNG of the right geometry.

    This is the whole host-side chain minus the serial port, so a regression in
    the parser or the writer shows up without a bench. It writes into a scratch
    directory, not the run's: the only pictures left behind are real frames.
    """
    data = _frame_bytes(seed=29)
    frame = parse_dump_text(encode_dump_transcript(data, WIDTH, HEIGHT, seq=7))

    scratch = output_dir() / ".scratch"
    scratch.mkdir(parents=True, exist_ok=True)
    try:
        paths = save_frame(frame, out_dir=scratch)

        assert Path(paths["yuv"]).read_bytes() == data
        assert png_size(paths["png"]) == (WIDTH, HEIGHT)
    finally:
        shutil.rmtree(scratch, ignore_errors=True)


if __name__ == "__main__":
    failures = 0
    for name, func in sorted(globals().items()):
        if not name.startswith("test_") or not callable(func):
            continue
        try:
            func()
            print("ok    %s" % name)
        except Exception as exc:                 # noqa: BLE001 - report, keep going
            failures += 1
            print("FAIL  %s: %s" % (name, exc))
    print("\n%s" % ("all protocol checks passed" if not failures
                    else "%d check(s) failed" % failures))
    sys.exit(1 if failures else 0)
