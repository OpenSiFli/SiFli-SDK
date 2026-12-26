# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Host-side BT.656 frame checks.

The firmware cannot judge a picture, so the pixels have to leave the device:

* **UART dump** (default, ``bt656test_uart_dump``): the frame is copied into the
  firmware's snapshot buffer, released, and sent as base64 text -- text because
  the Lab Agent decodes the console as UTF-8, so raw binary would arrive
  corrupted. Needs no probe.
* **Lab probe** (``BT656_CAPTURE=probe``): ``bt656test_snapshot`` reports the
  buffer address and ``dut.read_memory()`` reads it back.

Both produce the same :class:`Frame`. The wire contract carries the geometry of
the frame it describes, so nothing below assumes a resolution. Every capture is
saved as raw YUV and as a PNG in this run's directory, which is what a human
looks at when a frame is reported bad. Standard library only.
"""

import base64
import binascii
import json
import os
import re
import struct
import time
import zlib
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

import pytest

# -- wire contracts ----------------------------------------------------------
#
# Both patterns require the line terminator. A match without one means the line
# is still arriving, and reading its fields then would parse a truncated number
# as if it were the real one.

DUMP_BEGIN_RE = re.compile(r"BT656_DUMP_BEGIN(.*?)\r?\n")
DUMP_END_RE = re.compile(r"BT656_DUMP_END(.*?)\r?\n")
DUMP_ERR_RE = re.compile(r"DUMP err=(\S+)([^\r\n]*)")

#: Contract with ``bt656test_snapshot``; the probe path only.
SNAP_RE = r"SNAP addr=0x([0-9A-Fa-f]+) bytes=(\d+) w=(\d+) h=(\d+) seq=(\d+)(?: signal=(\w+))?"
_SNAP_FULL = re.compile(SNAP_RE)

#: Contract with ``unity_run <suite>`` (middleware/test_fwk).
_UNITY_SUMMARY = re.compile(
    r"unity: (\d+) case\(s\) selected, (\d+) failure\(s\)")

_KV_RE = re.compile(r"([A-Za-z0-9_]+)=(\S+)")


class DumpError(RuntimeError):
    """The device did not deliver a usable frame.

    Raised rather than asserted so the message can carry the transcript tail:
    on a bench the difference between "no dump" and "half a dump" is the whole
    diagnosis, and that is what the operator needs to see.
    """


@dataclass
class Frame:
    """One frame as it left the device."""

    data: bytes
    width: int
    height: int
    seq: int
    signal: str
    fmt: str = "UYVY"
    stride: int = 0
    source: str = ""

    @property
    def pixels(self) -> int:
        return self.width * self.height

    def describe(self) -> str:
        return ("%dx%d %s seq=%d signal=%s from %s, %d bytes"
                % (self.width, self.height, self.fmt, self.seq, self.signal,
                   self.source, len(self.data)))


# -- configuration -----------------------------------------------------------

def _get_expected_geometry():
    """The geometry this bench is wired for, from ``BT656_EXPECTED_GEOMETRY``."""
    geometry = os.environ.get("BT656_EXPECTED_GEOMETRY", "720,240")
    width, height = (int(part) for part in geometry.split(","))
    return (width, height)


#: The format pinned in project/proj.conf. A bench that feeds another format
#: overrides proj.conf through project/<board>/proj.conf; then this constant,
#: and nothing else, has to follow the bench.
EXPECTED_GEOMETRY = _get_expected_geometry()

#: "uart" or "probe". ``BT656_USE_UART=false`` is the older spelling of
#: "use the probe" and is still honoured.
def _capture_method():
    method = os.environ.get("BT656_CAPTURE", "").strip().lower()
    if method in ("uart", "probe"):
        return method
    if os.environ.get("BT656_USE_UART", "").strip().lower() == "false":
        return "probe"
    return "uart"


CAPTURE_METHOD = _capture_method()

#: Captures are cached for the session: one dump costs seconds of wire time, and
#: most checks below ask the same question of the same frame. Tests that need a
#: *different* frame call capture(fresh=True).
_FRAME_CACHE = {}


def _repo_root() -> Path:
    """The SDK checkout root, found by walking up to ``export.ps1``.

    Only a fallback for a pytest started by hand, which has no run directory.
    """
    for parent in Path(__file__).resolve().parents:
        if (parent / "export.ps1").is_file():
            return parent
    return Path.cwd()


def _get_output_dir() -> Path:
    """Where this run's frames go, created if needed.

    ``TEST_OUTPUT_DIR`` overrides; otherwise this run's own evidence directory
    (``SIFLI_TEST_OUT_DIR``, unique per run); otherwise a directory beside the
    checkout's ``test-out``.
    """
    configured = os.environ.get("TEST_OUTPUT_DIR")
    if configured:
        path = Path(configured)
        output_dir = path if path.is_absolute() else _repo_root() / path
    elif os.environ.get("SIFLI_TEST_OUT_DIR"):
        output_dir = Path(os.environ["SIFLI_TEST_OUT_DIR"])
    else:
        output_dir = _repo_root() / "test-out" / "bt656_capture"
    output_dir.mkdir(parents=True, exist_ok=True)
    return output_dir


def output_dir() -> Path:
    """Where this suite puts its artefacts."""
    return _get_output_dir()


# -- the device link ---------------------------------------------------------
#
# The reader talks to anything shaped like the ``dut`` fixture: ``drain()``,
# ``send_line()`` and ``read(timeout) -> str``. The offline checks feed it the
# same interface, which is how the reading loop is tested without a board.

# -- dump transcript: reading -------------------------------------------------

def _tail(text: str, size: int = 600) -> str:
    return text[-size:] if len(text) > size else text


#: Printed only while the firmware's own suites are running: the banner lists
#: ``unity_list``/``unity_run`` but never these.
_SUITES_RUNNING_RE = re.compile(r"test_bt656_\w+\.c:|unity: \d+ case\(s\) selected")
_UNITY_SUMMARY_RE = re.compile(r"unity: \d+ case\(s\) selected, \d+ failure\(s\)")


def settle_console(dut, deadline: float = 45.0) -> None:
    """Wait out a Unity autorun that would otherwise interleave with the dump.

    ``proj.conf`` builds with ``CONFIG_TEST_FWK_AUTORUN``, and the shell is a
    separate thread, so a command sent now lands in the middle of the suites'
    output -- inside the base64 payload, where no checksum can undo it. Returns
    on the summary line, or as soon as none are running.
    """
    text = ""
    started = time.monotonic()
    while time.monotonic() - started < deadline:
        if _UNITY_SUMMARY_RE.search(text):
            return
        chunk = dut.read(0.2)
        if chunk:
            text += chunk
        elif not _SUITES_RUNNING_RE.search(text):
            return


def read_dump_text(link, preamble_timeout: float = 20.0,
                   stall_timeout: float = 20.0,
                   budget: float = 180.0) -> str:
    """Ask for a dump and return its transcript, from BEGIN through END.

    Three timeouts, because on a bench they mean different things: no header is
    the command not running, a stall is the console dying, and overrunning the
    budget is a link slower than the frame allows.
    """
    started = time.monotonic()
    buf = ""

    while True:
        begin = DUMP_BEGIN_RE.search(buf)
        if begin:
            text = buf[begin.start():]
            break

        failure = DUMP_ERR_RE.search(buf)
        if failure:
            raise DumpError("the device refused the dump: %s"
                            % failure.group(0).strip())

        elapsed = time.monotonic() - started
        if elapsed > preamble_timeout:
            raise DumpError(
                "no BT656_DUMP_BEGIN within %.0fs; the device said:\n%s"
                % (preamble_timeout, _tail(buf)))
        chunk = link.read(min(0.2, max(0.02, preamble_timeout - elapsed)))
        if chunk:
            buf += chunk
            if len(buf) > 1 << 20:      # noise before the header
                buf = buf[-8192:]

    last_progress = time.monotonic()
    while True:
        # The END line is the last thing sent, so only its neighbourhood has to
        # be searched again; re-scanning the whole payload each read would make
        # this quadratic in a megabyte-scale frame.
        end = DUMP_END_RE.search(text, max(0, len(text) - 256))
        if end:
            return text[:end.end()]

        now = time.monotonic()
        if now - started > budget:
            raise DumpError(
                "dump did not finish within %.0fs: %d characters received, no "
                "BT656_DUMP_END.\n--- tail ---\n%s"
                % (budget, len(text), _tail(text)))
        chunk = link.read(0.2)
        if chunk:
            text += chunk
            last_progress = time.monotonic()
        elif time.monotonic() - last_progress > stall_timeout:
            raise DumpError(
                "dump stalled: nothing for %.0fs after %d characters.\n"
                "--- tail ---\n%s" % (stall_timeout, len(text), _tail(text)))


def _kv(fields: str) -> dict:
    return {name: value for name, value in _KV_RE.findall(fields or "")}


#: One line of the payload as the firmware writes it: base64 only.
_BASE64_LINE_RE = re.compile(r"[A-Za-z0-9+/=]+")


def _number(fields: dict, key: str, where: str) -> int:
    if key not in fields:
        raise DumpError("%s is missing %s= in %r" % (where, key, fields))
    try:
        return int(fields[key], 0)
    except ValueError:
        raise DumpError("%s has a non-numeric %s=%r"
                        % (where, key, fields[key])) from None


def parse_dump_text(text: str) -> Frame:
    """Turn a ``BT656_DUMP_*`` transcript into a verified :class:`Frame`.

    Each check guards a failure that would otherwise become a plausible-looking
    wrong picture. Raises :class:`DumpError`.
    """
    begin = DUMP_BEGIN_RE.search(text)
    if not begin:
        raise DumpError("no BT656_DUMP_BEGIN in the transcript:\n%s"
                        % _tail(text))
    end = DUMP_END_RE.search(text, begin.end())
    if not end:
        raise DumpError("no BT656_DUMP_END: the transfer was cut short.\n"
                        "--- tail ---\n%s" % _tail(text))

    head = _kv(begin.group(1))
    foot = _kv(end.group(1))

    width = _number(head, "w", "BT656_DUMP_BEGIN")
    height = _number(head, "h", "BT656_DUMP_BEGIN")
    stride = _number(head, "stride", "BT656_DUMP_BEGIN")
    total = _number(head, "total", "BT656_DUMP_BEGIN")
    off = _number(head, "off", "BT656_DUMP_BEGIN")
    length = _number(head, "len", "BT656_DUMP_BEGIN")
    seq = _number(head, "seq", "BT656_DUMP_BEGIN")
    expect_crc = _number(head, "crc32", "BT656_DUMP_BEGIN")

    if off != 0 or length != total:
        raise DumpError(
            "the dump is a slice, not a frame (off=%d len=%d total=%d). This "
            "suite reads whole frames because the PNG has to be one."
            % (off, length, total))
    if stride != width * 2:
        raise DumpError(
            "stride=%d is not 2*width=%d: the buffer has padding this decoder "
            "does not handle, so the picture would be skewed"
            % (stride, width * 2))
    if total != stride * height:
        raise DumpError(
            "total=%d is not stride*height=%d: the device and the host disagree "
            "on the frame size" % (total, stride * height))

    body = text[begin.end():end.start()]
    # A line that is not pure base64 came from another writer on the console.
    # Naming it beats "invalid base64": the two have different owners.
    noise = [line.strip() for line in body.splitlines()
             if line.strip() and not _BASE64_LINE_RE.fullmatch(line.strip())]
    if noise:
        raise DumpError(
            "%d line(s) of console output landed inside the dump, so the payload "
            "is interleaved, not merely damaged. First: %r\nsettle_console() "
            "should have waited out the firmware's autorun."
            % (len(noise), noise[0][:160]))

    payload = "".join(body.split())
    try:
        data = base64.b64decode(payload, validate=True)
    except (binascii.Error, ValueError) as exc:
        raise DumpError(
            "the base64 payload is corrupt (%s); %d characters, expected %d"
            % (exc, len(payload), 4 * ((length + 2) // 3))) from None

    if len(data) != length:
        raise DumpError("decoded %d bytes of a %d byte frame"
                        % (len(data), length))

    actual_crc = zlib.crc32(data) & 0xFFFFFFFF
    if actual_crc != expect_crc:
        raise DumpError(
            "CRC mismatch: the header says 0x%08X, the payload is 0x%08X. The "
            "transfer itself is suspect, not the driver." % (expect_crc, actual_crc))

    if "sent" in foot and _number(foot, "sent", "BT656_DUMP_END") != length:
        raise DumpError("the device sent %s of %d bytes"
                        % (foot["sent"], length))
    if "crc32" in foot and _number(foot, "crc32", "BT656_DUMP_END") != expect_crc:
        raise DumpError(
            "BEGIN and END disagree on the CRC (0x%08X vs 0x%08X): the frame "
            "changed underneath the dump"
            % (expect_crc, _number(foot, "crc32", "BT656_DUMP_END")))

    return Frame(data=data, width=width, height=height, seq=seq,
                 signal=head.get("signal", "unknown"), fmt=head.get("fmt", "UYVY"),
                 stride=stride, source="uart")


def encode_dump_transcript(data: bytes, width: int, height: int, seq: int = 1,
                           signal: str = "locked", fmt: str = "UYVY",
                           line: int = 120) -> str:
    """Build the transcript the firmware would send.

    For the offline checks and for replaying a saved frame through the real
    parser; the producer is ``bt656test_uart_dump`` in ``src/bt656_test_cmd.c``,
    and this mirrors it byte for byte.
    """
    stride = width * 2
    total = stride * height
    if len(data) != total:
        raise ValueError("%d bytes is not %dx%d %s (%d bytes)"
                         % (len(data), width, height, fmt, total))
    encoded = base64.b64encode(data).decode("ascii")
    body = "\n".join(encoded[i:i + line] for i in range(0, len(encoded), line))
    crc = zlib.crc32(data) & 0xFFFFFFFF
    return ("BT656_DUMP_BEGIN w=%d h=%d stride=%d total=%d off=0 len=%d seq=%d "
            "signal=%s fmt=%s crc32=0x%08X\n%s\n"
            "BT656_DUMP_END len=%d sent=%d crc32=0x%08X\n"
            % (width, height, stride, total, total, seq, signal, fmt, crc,
               body, total, total, crc))


def _dump_timeout(expected_bytes: int) -> float:
    """Budget for one transfer: base64 plus slack, at 1 Mbaud.

    The override exists for a bench whose console runs at another baud rate; it
    is not a way to paper over a slow link, which is why the default is generous
    rather than infinite.
    """
    override = os.environ.get("BT656_DUMP_TIMEOUT")
    if override:
        return float(override)
    return 30.0 + expected_bytes / 20000.0    # ~75 kB/s of payload at 1 Mbaud


# -- capture -----------------------------------------------------------------

def capture_uart(dut, timeout: Optional[float] = None,
                 stall_timeout: float = 20.0, settle: bool = True) -> Frame:
    """One frame over the console: ``bt656test_uart_dump`` + base64 decode.

    ``settle`` waits out a boot-time Unity autorun, which writes to this same
    console and would land inside the payload; it also gives the decoder the
    seconds it needs to lock after a reset.
    """
    expected = EXPECTED_GEOMETRY[0] * EXPECTED_GEOMETRY[1] * 2
    budget = timeout if timeout is not None else _dump_timeout(expected)

    if settle:
        settle_console(dut)
    dut.drain()
    dut.send_line("bt656test_uart_dump")
    text = read_dump_text(dut, budget=budget, stall_timeout=stall_timeout)
    try:
        return parse_dump_text(text)
    finally:
        # The transcript is megabytes and the console buffer is forward-only.
        dut.drain()


def capture_probe(dut) -> Frame:
    """One frame read out of target RAM through the lab probe."""
    dut.drain()
    dut.send_line("bt656test_snapshot")
    text = dut.expect(SNAP_RE, timeout=20)
    match = _SNAP_FULL.search(text)
    if not match:
        raise DumpError("snapshot line not understood: %r" % (text,))

    address, length, width, height, seq = (int(match.group(i))
                                           for i in range(1, 6))
    # Backward compatible: signal field is optional on older firmware.
    signal = match.group(6) or "unknown"

    data = dut.read_memory(address, length)
    if len(data) != length:
        raise DumpError("read %d of %d bytes at 0x%08x"
                        % (len(data), length, address))
    return Frame(data=bytes(data), width=width, height=height, seq=seq,
                 signal=signal, stride=width * 2, source="probe")


def capture(dut, fresh: bool = False) -> Frame:
    """One frame, by the configured transfer, cached for the session.

    A cache because a dump costs seconds of wire time and most checks ask the
    same question of the same frame; ``fresh=True`` for the check whose subject
    is that two captures differ.
    """
    if not fresh and "frame" in _FRAME_CACHE:
        return _FRAME_CACHE["frame"]

    if CAPTURE_METHOD == "probe":
        frame = capture_probe(dut)
    else:
        frame = capture_uart(dut)

    _FRAME_CACHE["frame"] = frame
    return frame


# -- decoding ----------------------------------------------------------------

#: Byte offset of (U, Y0, V, Y1) inside the 4-byte packed YUV422 group. The
#: driver only emits UYVY; the others are here so a bench that feeds a different
#: decoder is a constant change, not a rewrite.
PACKINGS = {
    "UYVY": (0, 1, 2, 3),
    "YUYV": (1, 0, 3, 2),
    "YVYU": (3, 0, 1, 2),
    "VYUY": (2, 1, 0, 3),
}


@dataclass(frozen=True)
class RgbImage:
    """A decoded picture: ``data`` is ``width * height * 3`` RGB bytes."""

    width: int
    height: int
    data: bytes

    def pixel(self, x: int, y: int) -> tuple:
        offset = (y * self.width + x) * 3
        return (self.data[offset], self.data[offset + 1], self.data[offset + 2])


#: The BT.601 integer matrix, precomputed over the byte range:
#:
#:     R = (298(Y-16) + 409(V-128) + 128) >> 8
#:     G = (298(Y-16) - 100(U-128) - 208(V-128) + 128) >> 8
#:     B = (298(Y-16) + 516(U-128) + 128) >> 8
_LUMA = [298 * (value - 16) for value in range(256)]
_RED_V = [409 * (value - 128) for value in range(256)]
_BLUE_U = [516 * (value - 128) for value in range(256)]
_GREEN_U = [-100 * (value - 128) for value in range(256)]
_GREEN_V = [-208 * (value - 128) for value in range(256)]


def decode_yuv422(data: bytes, width: int, height: int,
                  fmt: str = "UYVY") -> RgbImage:
    """Packed YUV422 -> RGB888, standard library only.

    Two pixels share their U and V, so the loop walks groups. Values are clamped
    rather than wrapped: an over-range pixel is white or black, not a different hue.
    """
    packing = fmt.upper()
    if packing not in PACKINGS:
        raise ValueError("unknown YUV422 packing %r (have: %s)"
                         % (fmt, ", ".join(PACKINGS)))

    width -= width % 2                    # a group is two pixels
    if width <= 0 or height <= 0:
        raise ValueError("bad geometry %dx%d" % (width, height))
    needed = width * height * 2
    if len(data) < needed:
        raise ValueError("only %d of %d bytes for %dx%d"
                         % (len(data), needed, width, height))

    u_idx, y0_idx, v_idx, y1_idx = PACKINGS[packing]
    luma, red_v, blue_u = _LUMA, _RED_V, _BLUE_U
    green_u, green_v = _GREEN_U, _GREEN_V
    out = bytearray(width * height * 3)
    at = 0
    group = 0

    for _ in range(height):
        for _ in range(width // 2):
            base = group * 4
            u = data[base + u_idx]
            v = data[base + v_idx]
            rv = red_v[v]
            gu = green_u[u]
            gv = green_v[v]
            bu = blue_u[u]

            for y in (data[base + y0_idx], data[base + y1_idx]):
                lum = luma[y]
                red = (lum + rv + 128) >> 8
                green = (lum + gu + gv + 128) >> 8
                blue = (lum + bu + 128) >> 8
                out[at] = 0 if red < 0 else (255 if red > 255 else red)
                out[at + 1] = 0 if green < 0 else (255 if green > 255 else green)
                out[at + 2] = 0 if blue < 0 else (255 if blue > 255 else blue)
                at += 3
            group += 1

    return RgbImage(width=width, height=height, data=bytes(out))


def write_png(path: Path, image: RgbImage) -> Path:
    """Write an :class:`RgbImage` as a PNG, using only the standard library."""
    if image.width <= 0 or image.height <= 0:
        raise ValueError("bad geometry %dx%d" % (image.width, image.height))
    stride = image.width * 3
    if len(image.data) != stride * image.height:
        raise ValueError("%d bytes is not %dx%d RGB"
                         % (len(image.data), image.width, image.height))

    # PNG scanlines: filter byte 0 (None) then the row.
    raw = bytearray()
    for row in range(image.height):
        raw.append(0)
        raw += image.data[row * stride:(row + 1) * stride]

    def chunk(tag: bytes, payload: bytes) -> bytes:
        return (struct.pack(">I", len(payload)) + tag + payload
                + struct.pack(">I", zlib.crc32(tag + payload) & 0xFFFFFFFF))

    png = (b"\x89PNG\r\n\x1a\n"
           + chunk(b"IHDR", struct.pack(">IIBBBBB", image.width, image.height,
                                        8, 2, 0, 0, 0))
           + chunk(b"IDAT", zlib.compress(bytes(raw), 6))
           + chunk(b"IEND", b""))
    path = Path(path)
    path.write_bytes(png)
    return path


def png_size(path) -> tuple:
    """``(width, height)`` from a PNG's IHDR, or raise if it is not a PNG."""
    blob = Path(path).read_bytes()
    if not blob.startswith(b"\x89PNG\r\n\x1a\n"):
        raise ValueError("%s is not a PNG" % (path,))
    if blob[12:16] != b"IHDR":
        raise ValueError("%s has no IHDR" % (path,))
    width, height = struct.unpack(">II", blob[16:24])
    return (width, height)


def _frame_paths(frame, out_dir):
    stem = "frame_%04d_%dx%d_%s" % (frame.seq, frame.width, frame.height,
                                    frame.signal)

    return out_dir / (stem + ".yuv"), out_dir / (stem + ".png")


def save_frame(frame: Frame, out_dir: Optional[Path] = None) -> dict:
    """Save the raw YUV and the PNG for one frame; return both paths.

    The YUV is written unconditionally: it is what survives whatever the decoder
    does, and a reprocessing run can rebuild the picture from it.
    """
    out_dir = Path(out_dir) if out_dir else _get_output_dir()
    out_dir.mkdir(parents=True, exist_ok=True)
    yuv_path, png_path = _frame_paths(frame, out_dir)
    yuv_path.write_bytes(frame.data)

    rgb = decode_yuv422(frame.data, frame.width, frame.height, frame.fmt)
    write_png(png_path, rgb)

    return {"yuv": yuv_path, "png": png_path}


# -- tests -------------------------------------------------------------------

def test_capture_geometry(dut):
    """The frame the driver lent matches the format it reports."""
    frame = capture(dut)

    assert (frame.width, frame.height) == EXPECTED_GEOMETRY, (
        "%s, but this bench is wired for %dx%d"
        % (frame.describe(), EXPECTED_GEOMETRY[0], EXPECTED_GEOMETRY[1]))
    # Packed YUV422: two bytes per pixel, so a whole frame is width*height*2.
    assert len(frame.data) == frame.width * frame.height * 2, (
        "%s: %d bytes for %d pixels"
        % (frame.describe(), len(frame.data), frame.pixels))


def test_capture_has_content(dut):

    data = capture(dut).data
    luma = data[1::16]
    assert any(luma), "every sampled luma byte is zero"
    assert len(set(luma)) >= 4, (
        "sampled luma holds only %d distinct value(s): the frame looks blank"
        % len(set(luma)))


def test_capture_writes_a_png(dut):
    """The frame is saved as YUV *and* decoded to a PNG of the same geometry.

    This is the artefact a human looks at, so it is asserted rather than left to
    chance: a decoder that produced no picture would otherwise pass every check
    above while showing nobody anything.
    """
    from lab.runner.image_check import prepare_image_check, run_image_check

    frame = capture(dut)
    capture_dir = output_dir()
    report_path = capture_dir / "image_check.json"
    references = prepare_image_check((*_frame_paths(frame, capture_dir), report_path))
    paths = save_frame(frame, capture_dir)

    yuv_bytes = Path(paths["yuv"]).read_bytes()
    assert len(yuv_bytes) == len(frame.data), (
        "%s holds %d bytes, the frame was %d"
        % (paths["yuv"], len(yuv_bytes), len(frame.data)))

    assert Path(paths["yuv"]).parent == output_dir(), (
        "%s is not in this run's directory, so the next run would overwrite it"
        % (paths["yuv"],))
    assert png_size(paths["png"]) == (frame.width, frame.height), (
        "%s does not describe the %dx%d frame"
        % (paths["png"], frame.width, frame.height))

    if references is not None:
        result = run_image_check(paths["png"], references, report_path)
        if result["verdict"] == "SKIP":
            print("Skipped reference-image check: %s" % result.get("reason", ""))
        assert result["verdict"] in ("PASS", "SKIP"), result


def test_capture_runs_image_check(monkeypatch, tmp_path):
    from lab.runner import image_check

    width, height = EXPECTED_GEOMETRY
    frame = Frame(data=bytes((128, 80, 128, 160)) * (width * height // 2),
                  width=width, height=height, seq=1, signal="locked")
    reference = tmp_path / "reference.jpg"
    reference.write_bytes(b"reference")
    monkeypatch.setattr(__import__(__name__), "capture", lambda dut: frame)
    monkeypatch.setattr(__import__(__name__), "_get_output_dir", lambda: tmp_path)
    monkeypatch.setenv("SIFLI_TEST_IMAGE_CHECK", json.dumps({
        "reference_images": [str(reference)]
    }))
    checked = {}

    def check_output_paths(references, outputs):
        checked["references"] = references
        checked["outputs"] = tuple(outputs)

    def run_image_check(captured, references, report_path):
        checked["captured"] = Path(captured)
        checked["report"] = Path(report_path)
        return {"verdict": "PASS"}

    monkeypatch.setattr(image_check, "check_output_paths", check_output_paths)
    monkeypatch.setattr(image_check, "run_image_check", run_image_check)

    test_capture_writes_a_png(None)

    assert checked["references"] == [str(reference)]
    assert checked["captured"].is_file()
    assert checked["report"].name == "image_check.json"
    assert checked["report"] in checked["outputs"]


def test_capture_rejects_image_check_output_conflict(monkeypatch, tmp_path):
    width, height = EXPECTED_GEOMETRY
    frame = Frame(data=bytes((128, 80, 128, 160)) * (width * height // 2),
                  width=width, height=height, seq=1, signal="locked")
    monkeypatch.setattr(__import__(__name__), "capture", lambda dut: frame)
    monkeypatch.setattr(__import__(__name__), "_get_output_dir", lambda: tmp_path)
    output = tmp_path / ("frame_%04d_%dx%d_%s.png" %
                         (frame.seq, frame.width, frame.height, frame.signal))
    monkeypatch.setenv("SIFLI_TEST_IMAGE_CHECK", json.dumps({
        "reference_images": [str(output)]
    }))

    with pytest.raises(ValueError, match="conflicts with capture output"):
        test_capture_writes_a_png(None)
    assert not output.exists()


def test_capture_accepts_skipped_image_check(monkeypatch, tmp_path):
    from lab.runner import image_check

    width, height = EXPECTED_GEOMETRY
    frame = Frame(data=bytes((128, 80, 128, 160)) * (width * height // 2),
                  width=width, height=height, seq=1, signal="locked")
    monkeypatch.setattr(__import__(__name__), "capture", lambda dut: frame)
    monkeypatch.setattr(__import__(__name__), "_get_output_dir", lambda: tmp_path)
    monkeypatch.setenv("SIFLI_TEST_IMAGE_CHECK", json.dumps({
        "reference_images": [str(tmp_path / "imgcheck" / "imgcheck.png")]
    }))

    calls = []

    def run_image_check(captured, references, report_path):
        calls.append((captured, references, report_path))
        return {"verdict": "SKIP", "reason": "reference images are not provisioned"}

    monkeypatch.setattr(image_check, "run_image_check", run_image_check)

    test_capture_writes_a_png(None)

    assert calls, "the skipped check still needs a report path"
    assert calls[0][2] == tmp_path / "image_check.json"


def test_capture_records_skip_when_references_are_unprovisioned(monkeypatch, tmp_path):
    width, height = EXPECTED_GEOMETRY
    frame = Frame(data=bytes((128, 80, 128, 160)) * (width * height // 2),
                  width=width, height=height, seq=1, signal="locked")
    monkeypatch.setattr(__import__(__name__), "capture", lambda dut: frame)
    monkeypatch.setattr(__import__(__name__), "_get_output_dir", lambda: tmp_path)
    reference = tmp_path / "imgcheck" / "imgcheck.png"
    monkeypatch.setenv("SIFLI_TEST_IMAGE_CHECK", json.dumps({
        "reference_images": [str(reference)]
    }))

    test_capture_writes_a_png(None)

    report = json.loads((tmp_path / "image_check.json").read_text())
    assert report["verdict"] == "SKIP"
    assert report["reference_images"] == [str(reference.resolve())]
    assert report["reason"]


def test_two_captures_advance(dut):
    """Two captures are two different frames, and the sequence moves.

    The driver's own accounting rather than picture content: a still test
    pattern is a legal bench, so comparing pixels would be a false failure.
    """
    first = capture(dut, fresh=True)
    second = capture(dut, fresh=True)

    assert second.seq > first.seq, (
        "sequence did not advance: %d then %d (frames: %s / %s)"
        % (first.seq, second.seq, first.describe(), second.describe()))


def test_stress_success_rate(dut):
    """Borrowing many frames in a row succeeds at a healthy rate."""
    dut.drain()
    dut.send_line("bt656test_stress 100")
    text = dut.expect(r"STRESS ok=(\d+) timeout=(\d+) other=(\d+) of 100",
                      timeout=90)

    ok = int(re.search(r"ok=(\d+)", text).group(1))
    assert ok >= 80, "only %d of 100 borrows succeeded: %r" % (ok, text)


def test_api_suite_passes_on_device(dut):
    """The API suite runs from the host too, not only from the autorun.

    A red case here with green pixel checks points at the driver's bookkeeping
    rather than at the video source.
    """
    dut.drain()
    dut.send_line("unity_run bt656_api")
    text = dut.expect(r"unity: (\d+) case\(s\) selected, (\d+) failure\(s\)",
                      timeout=90)

    match = _UNITY_SUMMARY.search(text)
    assert match, "unity summary not understood: %r" % (text,)
    selected, failures = (int(match.group(i)) for i in range(1, 3))

    assert selected >= 5, (
        "the API suite selected only %d case(s): is it still registered?"
        % selected)
    assert failures == 0, "%d of %d API case(s) failed" % (failures, selected)


def test_blue_screen_detection(dut):
    """Without a source the decoder reports ``blue_screen`` and returns a frame."""
    frame = capture(dut)
    if frame.signal == "blue_screen":
        assert len(frame.data) == frame.width * frame.height * 2
        assert any(frame.data), "the unlocked frame is all zero"
    if frame.signal == "locked":
            return
    data = frame.data
    
    y_mean = sum(data[1::2]) / float(len(data[1::2]))      # Y at odd indices
    u_mean = sum(data[0::4]) / float(len(data[0::4]))      # U at 0, 4, 8, ...
    v_mean = sum(data[2::4]) / float(len(data[2::4]))      # V at 2, 6, 10, ...

    assert 31 <= y_mean <= 51, (
        "Blue screen Y should be ~41, got %.1f (signal=%s)"
        % (y_mean, frame.signal))
    assert 230 <= u_mean <= 250, (
        "Blue screen U should be ~240, got %.1f (signal=%s)"
        % (u_mean, frame.signal))
    assert 100 <= v_mean <= 120, (
        "Blue screen V should be ~110, got %.1f (signal=%s)"
        % (v_mean, frame.signal))
