# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Host-side RGB565 frame transfer checks for the camera framework."""

import base64
import binascii
import json
import os
import re
import struct
import time
import zlib
from pathlib import Path

import pytest


BEGIN_RE = re.compile(r"CAM_DUMP_BEGIN([^\r\n]*)\r?\n")
END_RE = re.compile(r"CAM_DUMP_END([^\r\n]*)\r?\n")
ERROR_RE = re.compile(r"CAM_DUMP err=([^\r\n]+)")
KV_RE = re.compile(r"([A-Za-z0-9_]+)=(\S+)")
BASE64_RE = re.compile(r"[A-Za-z0-9+/=]+")
UNITY_RUNNING_RE = re.compile(r"test_camera_\w+\.c:|unity: \d+ case\(s\) selected")
UNITY_DONE_RE = re.compile(r"unity: \d+ case\(s\) selected, \d+ failure\(s\)")


class DumpError(RuntimeError):
    """The device did not deliver a valid RGB565 frame."""


def parse_dump(text):
    begin = BEGIN_RE.search(text)
    if not begin:
        raise DumpError("missing CAM_DUMP_BEGIN")
    end = END_RE.search(text, begin.end())
    if not end:
        raise DumpError("missing CAM_DUMP_END")

    head = dict(KV_RE.findall(begin.group(1)))
    foot = dict(KV_RE.findall(end.group(1)))
    try:
        width = int(head["w"], 0)
        height = int(head["h"], 0)
        stride = int(head["stride"], 0)
        total = int(head["total"], 0)
        offset = int(head["off"], 0)
        length = int(head["len"], 0)
        expected_crc = int(head["crc32"], 0)
        sent = int(foot["sent"], 0)
        end_crc = int(foot["crc32"], 0)
        end_length = int(foot["len"], 0)
    except (KeyError, ValueError):
        raise DumpError("invalid or missing dump metadata") from None

    if head.get("fmt") != "RGB565":
        raise DumpError("unexpected pixel format %r" % head.get("fmt"))
    if (width, height) not in ((640, 480), (320, 240), (240, 320)):
        raise DumpError("unsupported frame dimensions %dx%d" % (width, height))
    if offset != 0 or stride != width * 2 or total != stride * height:
        raise DumpError("frame geometry and byte counts disagree")
    if length != total or end_length != length:
        raise DumpError("reported frame lengths disagree")

    body = text[begin.end():end.start()]
    lines = [line.strip() for line in body.splitlines() if line.strip()]
    if not lines or any(not BASE64_RE.fullmatch(line) for line in lines):
        raise DumpError("empty or interleaved base64 payload")
    try:
        data = base64.b64decode("".join(lines), validate=True)
    except (binascii.Error, ValueError):
        raise DumpError("invalid base64 payload") from None
    if len(data) != length or sent != length:
        raise DumpError("received %d of %d frame bytes" % (len(data), length))
    actual_crc = zlib.crc32(data) & 0xFFFFFFFF
    if actual_crc != expected_crc or end_crc != expected_crc:
        raise DumpError("frame CRC mismatch")
    if not any(data) or len(set(data)) < 2:
        raise DumpError("frame contains no useful pixel variation")
    return width, height, data


def read_dump(dut, timeout=180.0):
    settle_console(dut)
    dut.drain()
    dut.send_line("camera_test_uart_dump")
    started = time.monotonic()
    transcript = ""
    while time.monotonic() - started < timeout:
        if BEGIN_RE.search(transcript):
            end = END_RE.search(transcript)
            if end:
                return transcript[:end.end()]
        error = ERROR_RE.search(transcript)
        if error:
            raise DumpError("device capture failed: %s" % error.group(1))
        transcript += dut.read(0.2)
    raise DumpError("camera frame transfer timed out")


def settle_console(dut, deadline=45.0):
    """Wait for boot-time Unity autorun to finish before starting a dump."""
    transcript = ""
    started = time.monotonic()
    last_output = started
    while time.monotonic() - started < deadline:
        chunk = dut.read(0.2)
        if chunk:
            transcript += chunk
            last_output = time.monotonic()
            if UNITY_DONE_RE.search(transcript):
                return
        elif not UNITY_RUNNING_RE.search(transcript) and time.monotonic() - last_output > 1.0:
            return


#: Byte order of the two RGB565 bytes on the wire. The DVP path on the boards
#: tested so far delivers the low byte first, but the sensor or a future backend
#: may disagree, so the order is taken from the frame itself unless the operator
#: pins it with CAMERA_RGB565_ORDER=le|be.
BYTE_ORDER_ENV = "CAMERA_RGB565_ORDER"


def _rgb565_pixel(data, offset, little_endian):
    low, high = data[offset], data[offset + 1]
    value = (high << 8) | low if little_endian else (low << 8) | high
    return ((value >> 11) & 0x1F, (value >> 5) & 0x3F, value & 0x1F)


def _roughness(width, height, data, little_endian, step=2):
    """Sum of neighbouring-pixel channel differences.

    A picture is smooth in its true byte order and noise in the wrong one, so
    the smaller total identifies the order without trusting any one sensor.
    """
    total = 0
    for y in range(0, height, step):
        base = y * width
        for x in range(0, width - step, step):
            first = _rgb565_pixel(data, (base + x) * 2, little_endian)
            second = _rgb565_pixel(data, (base + x + step) * 2, little_endian)
            total += (abs(first[0] - second[0]) +
                      abs(first[1] - second[1]) +
                      abs(first[2] - second[2]))
    return total


def choose_byte_order(width, height, data):
    """True when the frame is low-byte-first, False when it is high-byte-first.

    ``CAMERA_RGB565_ORDER`` overrides the decision. A uniform frame scores the
    same in both orders and renders identically, so the tie goes to the DVP
    path's usual little-endian layout.
    """
    override = os.environ.get(BYTE_ORDER_ENV, "").strip().lower()
    if override in ("le", "little", "little-endian", "low"):
        return True
    if override in ("be", "big", "big-endian", "high"):
        return False
    if override:
        raise DumpError("unknown %s=%r; use le or be"
                        % (BYTE_ORDER_ENV, override))
    if len(data) < width * height * 2:
        raise DumpError("frame shorter than its geometry")
    return (_roughness(width, height, data, True) <=
            _roughness(width, height, data, False))


def rgb565_png(width, height, data, little_endian=True):
    rows = bytearray()
    for y in range(height):
        rows.append(0)
        base = y * width
        for x in range(width):
            red, green, blue = _rgb565_pixel(data, (base + x) * 2, little_endian)
            rows.extend((red * 255 // 31, green * 255 // 63, blue * 255 // 31))

    def chunk(tag, payload):
        body = tag + payload
        return struct.pack(">I", len(payload)) + body + struct.pack(">I", zlib.crc32(body) & 0xFFFFFFFF)

    header = struct.pack(">2I5B", width, height, 8, 2, 0, 0, 0)
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", header) +
            chunk(b"IDAT", zlib.compress(bytes(rows))) + chunk(b"IEND", b""))


def png_size(path):
    """``(width, height)`` from a PNG's IHDR, or raise if it is not a PNG."""
    blob = Path(path).read_bytes()
    if not blob.startswith(b"\x89PNG\r\n\x1a\n") or blob[12:16] != b"IHDR":
        raise ValueError("%s is not a PNG" % (path,))
    return struct.unpack(">II", blob[16:24])



def test_dump_parser_rejects_truncation_and_corruption():
    frame = bytes((index % 251 for index in range(320 * 240 * 2)))
    encoded = base64.b64encode(frame).decode("ascii")
    crc = zlib.crc32(frame) & 0xFFFFFFFF
    transcript = (
        "CAM_DUMP_BEGIN w=320 h=240 stride=640 total=153600 off=0 len=153600 "
        "seq=0 fmt=RGB565 crc32=0x%08X\n%s\n"
        "CAM_DUMP_END len=153600 sent=153600 crc32=0x%08X\n"
        % (crc, encoded, crc))
    assert parse_dump(transcript) == (320, 240, frame)
    with pytest.raises(DumpError):
        parse_dump(transcript[:-30])
    damaged = transcript.replace(encoded[:20], "!" + encoded[1:20], 1)
    with pytest.raises(DumpError):
        parse_dump(damaged)
    bad_crc = transcript.replace("crc32=0x%08X" % crc,
                                 "crc32=0x%08X" % (crc ^ 1), 1)
    with pytest.raises(DumpError):
        parse_dump(bad_crc)


def test_vga_dump_is_accepted():
    """VGA is the size both OV2640 and GC032A offer, so the parser must take it."""
    width, height = 640, 480
    total = width * height * 2
    frame = bytes((index // 3) % 251 for index in range(total))
    encoded = base64.b64encode(frame).decode("ascii")
    crc = zlib.crc32(frame) & 0xFFFFFFFF
    transcript = (
        "CAM_DUMP_BEGIN w=640 h=480 stride=1280 total=%d off=0 len=%d "
        "seq=0 fmt=RGB565 crc32=0x%08X\n%s\n"
        "CAM_DUMP_END len=%d sent=%d crc32=0x%08X\n"
        % (total, total, crc, encoded, total, total, crc))
    assert parse_dump(transcript) == (640, 480, frame)


def test_byte_order_is_taken_from_the_frame(monkeypatch):
    width, height = 64, 48
    little = _smooth_frame(width, height, True)
    big = _smooth_frame(width, height, False)

    assert choose_byte_order(width, height, little) is True
    assert choose_byte_order(width, height, big) is False

    monkeypatch.setenv(BYTE_ORDER_ENV, "be")
    assert choose_byte_order(width, height, little) is False
    monkeypatch.setenv(BYTE_ORDER_ENV, "le")
    assert choose_byte_order(width, height, big) is True


def test_png_geometry(tmp_path):
    width, height = 64, 48
    path = tmp_path / "frame.png"
    path.write_bytes(rgb565_png(width, height, _smooth_frame(width, height, True)))
    assert png_size(path) == (width, height)


def _smooth_frame(width, height, little_endian):
    """A gradient frame packed in the requested byte order."""
    data = bytearray()
    for y in range(height):
        for x in range(width):
            value = ((x * 31 // max(1, width - 1)) << 11 |
                     (y * 63 // max(1, height - 1)) << 5 | 16)
            low, high = value & 0xFF, value >> 8
            data += bytes((low, high) if little_endian else (high, low))
    return bytes(data)


def test_camera_frame_over_uart(dut):
    from lab.runner.image_check import prepare_image_check, run_image_check

    output_dir = Path(os.environ.get("SIFLI_TEST_OUT_DIR", "test-out"))
    raw_path = output_dir / "camera_frame.rgb565"
    png_path = output_dir / "camera_frame.png"
    report_path = output_dir / "image_check.json"
    references = prepare_image_check((raw_path, png_path, report_path))
    transcript = read_dump(dut)
    width, height, data = parse_dump(transcript)
    little_endian = choose_byte_order(width, height, data)
    print("RGB565 byte order: %s" % ("little-endian" if little_endian
                                     else "big-endian"))
    output_dir.mkdir(parents=True, exist_ok=True)
    raw_path.write_bytes(data)
    png_path.write_bytes(rgb565_png(width, height, data, little_endian))
    assert png_size(png_path) == (width, height), (
        "%s does not describe the %dx%d frame" % (png_path, width, height))
    if references is not None:
        result = run_image_check(png_path, references, report_path)
        if result["verdict"] == "SKIP":
            print("Skipped reference-image check: %s" % result.get("reason", ""))
        assert result["verdict"] in ("PASS", "SKIP"), result


def test_script_references_override_runner(monkeypatch, tmp_path):
    from lab.runner.image_check import prepare_image_check

    monkeypatch.chdir(tmp_path)
    monkeypatch.delenv("SIFLI_TEST_IMAGE_CHECK", raising=False)
    outputs = (tmp_path / "camera_frame.png", tmp_path / "image_check.json")
    assert prepare_image_check(outputs) is None
    reference = Path("ov2640.png")
    assert prepare_image_check(outputs, reference) == [str(tmp_path / reference)]

    monkeypatch.setenv("SIFLI_TEST_IMAGE_CHECK", json.dumps({"reference_images": ["default.png"]}))
    assert prepare_image_check(outputs) == [str(tmp_path / "default.png")]
    paths = [reference, "second.png", reference]
    assert prepare_image_check(outputs, paths) == [str(tmp_path / path) for path in paths]
    with pytest.raises(ValueError, match="conflicts with capture output"):
        prepare_image_check(outputs, [reference, outputs[1]])
    with pytest.raises(ValueError, match="conflicts with capture output"):
        prepare_image_check(str(outputs[0]), outputs[0])


def test_invalid_references_do_not_disable_checks(monkeypatch, tmp_path):
    from lab.runner.image_check import prepare_image_check

    outputs = (tmp_path / "camera_frame.png",)
    monkeypatch.setenv("SIFLI_TEST_IMAGE_CHECK", "invalid JSON")
    with pytest.raises(ValueError, match="SIFLI_TEST_IMAGE_CHECK"):
        prepare_image_check(outputs)
    for invalid in ([], " ", ["reference.png", ""], [None]):
        with pytest.raises(ValueError, match="reference_images"):
            prepare_image_check(outputs, invalid)


def test_camera_accepts_skipped_image_check(monkeypatch, tmp_path):
    from lab.runner import image_check

    module = __import__(__name__)
    width, height = 640, 480
    data = _smooth_frame(width, height, True)
    monkeypatch.setattr(module, "read_dump", lambda dut: "")
    monkeypatch.setattr(module, "parse_dump", lambda text: (width, height, data))

    output_dir = tmp_path / "out"
    monkeypatch.setenv("SIFLI_TEST_OUT_DIR", str(output_dir))
    monkeypatch.setenv("SIFLI_TEST_IMAGE_CHECK", json.dumps({
        "reference_images": [str(tmp_path / "imgcheck" / "imgcheck.png")]
    }))

    calls = []

    def run_image_check(captured, references, report_path):
        calls.append((captured, references, report_path))
        return {"verdict": "SKIP", "reason": "reference images are not provisioned"}

    monkeypatch.setattr(image_check, "run_image_check", run_image_check)

    test_camera_frame_over_uart(None)

    assert calls, "the skipped check still needs a report path"
    assert calls[0][2] == output_dir / "image_check.json"


@pytest.mark.parametrize("filename", ["camera_frame.rgb565", "camera_frame.png", "image_check.json"])
@pytest.mark.parametrize("alias", ["same_path", "hardlink", "symlink"])
def test_capture_preserves_reference_on_output_conflict(tmp_path, monkeypatch, filename, alias):
    out_dir = tmp_path / "output"
    out_dir.mkdir()
    output = out_dir / filename
    reference = output if alias == "same_path" else tmp_path / "reference.png"
    reference.write_bytes(b"reference data")
    if alias == "hardlink":
        os.link(reference, output)
    elif alias == "symlink":
        try:
            output.symlink_to(reference)
        except OSError as exc:
            pytest.skip(f"Cannot create symbolic links on this host: {exc}")
    monkeypatch.setenv("SIFLI_TEST_OUT_DIR", str(out_dir))
    references = [str(tmp_path / "first.png"), str(reference)]
    monkeypatch.setenv("SIFLI_TEST_IMAGE_CHECK", json.dumps({"reference_images": references}))
    with pytest.raises(ValueError, match="conflicts with capture output"):
        test_camera_frame_over_uart(None)
    assert reference.read_bytes() == b"reference data"
    assert list(out_dir.iterdir()) == [output]
