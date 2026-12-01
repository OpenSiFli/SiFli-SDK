#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Offline checks for the YUV decode and the PNG writer.

No device, no probe, no serial port, and nothing outside the standard library:
these run in any checkout, which makes them the first thing to look at when a
capture produces a picture that looks wrong. The decoder is the same object the
pytest suite uses -- imported, not copied, so the two cannot drift.

Run standalone for a quick sanity check:

    python example/test/bt656_driver/pytest/test_yuv_conversion.py
"""

import struct
import sys
import zlib
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from test_bt656_capture import decode_yuv422
from test_bt656_capture import output_dir
from test_bt656_capture import write_png


def read_png_rgb(path):
    """Decode a PNG back to bytes, independently of the writer under test.

    Parses the chunks and checks every chunk CRC, so a writer that emitted a
    plausible header over a broken image fails here rather than in the reviewer's
    image viewer.
    """
    blob = Path(path).read_bytes()
    assert blob[:8] == b"\x89PNG\r\n\x1a\n", "not a PNG signature"
    pos, idat = 8, b""
    width = height = None
    while pos < len(blob):
        length = struct.unpack(">I", blob[pos:pos + 4])[0]
        tag = blob[pos + 4:pos + 8]
        payload = blob[pos + 8:pos + 8 + length]
        crc = struct.unpack(">I", blob[pos + 8 + length:pos + 12 + length])[0]
        assert crc == zlib.crc32(tag + payload) & 0xFFFFFFFF, (
            "chunk %r has a bad CRC" % tag)
        if tag == b"IHDR":
            width, height, depth, colour = struct.unpack(">IIBB", payload[:10])
            assert (depth, colour) == (8, 2), "expected 8-bit RGB"
        elif tag == b"IDAT":
            idat += payload
        pos += 12 + length

    raw = zlib.decompress(idat)
    stride = width * 3
    assert len(raw) == height * (stride + 1), (
        "decompressed %d bytes for %dx%d" % (len(raw), width, height))
    rows = []
    for y in range(height):
        row = raw[y * (stride + 1):(y + 1) * (stride + 1)]
        assert row[0] == 0, "unexpected scanline filter %d" % row[0]
        rows.append(row[1:])
    return width, height, b"".join(rows)


def _uyvy(width, height, y_val, u_val, v_val):
    """A flat UYVY frame of one colour."""
    group = bytes([u_val & 0xFF, y_val & 0xFF, v_val & 0xFF, y_val & 0xFF])
    return group * (width // 2) * height


def test_pure_white():
    """Y=235, U=V=128 is white in BT.601 limited range."""
    rgb = decode_yuv422(_uyvy(4, 2, 235, 128, 128), 4, 2)

    assert (rgb.width, rgb.height) == (4, 2)
    assert min(rgb.data) >= 250, "white decoded as %r" % (rgb.pixel(0, 0),)


def test_pure_black():
    """Y=16, U=V=128 is black."""
    rgb = decode_yuv422(_uyvy(4, 2, 16, 128, 128), 4, 2)

    assert max(rgb.data) <= 5, "black decoded as %r" % (rgb.pixel(0, 0),)


def test_blue_screen_is_blue():
    """The ARK7128 blue screen (Y≈41, U≈240, V≈110) reads as blue."""
    rgb = decode_yuv422(_uyvy(4, 2, 41, 240, 110), 4, 2)

    red, green, blue = rgb.pixel(0, 0)
    assert blue > red and blue > green, (
        "blue screen decoded as R=%d G=%d B=%d" % (red, green, blue))


def test_every_packing_decodes_the_same_picture():
    """UYVY/YUYV/YVYU/VYUY describe the same 4 bytes in four orders.

    A lane table that is wrong in one entry produces a picture that is plausible
    but colour-shifted, which no geometry check would catch.

    The expected byte order below is written out by name, from the packing
    descriptions in ``pixel_formats.py``, rather than read from the table under
    test: building the input with that same table would make the comparison
    tautological -- a self-consistent swap of U and V would cancel out and pass.
    """
    width, height = 8, 4
    #: Which component sits in each of the four bytes of a group.
    layout = {
        "UYVY": ("U", "Y0", "V", "Y1"),
        "YUYV": ("Y0", "U", "Y1", "V"),
        "YVYU": ("Y0", "V", "Y1", "U"),
        "VYUY": ("V", "Y0", "U", "Y1"),
    }
    # (U, Y0, V, Y1) per group, cycled so every lane value is distinguishable.
    palette = [(12, 30, 66, 40), (140, 70, 128, 90),
               (200, 90, 90, 120), (60, 200, 20, 170)]
    groups = [dict(zip(("U", "Y0", "V", "Y1"), palette[i % len(palette)]))
              for i in range(height * width // 2)]

    decoded = {}
    for name, order in layout.items():
        buf = bytearray()
        for group in groups:
            buf += bytes(group[component] for component in order)
        rgb = decode_yuv422(bytes(buf), width, height, name)
        assert (rgb.width, rgb.height) == (width, height), "%s: %r" % (name, rgb)
        decoded[name] = rgb

    reference = decoded["UYVY"]
    for name, rgb in decoded.items():
        assert rgb.data == reference.data, (
            "%s decodes differently from UYVY; its lane order in PACKINGS is "
            "wrong" % name)


def test_luma_lands_on_the_right_pixel():
    """Y0 is the left of the pair and Y1 the right, not the other way round.

    Checked against a hand-built UYVY group, so it holds even if the lane table
    is wrong: the byte layout of UYVY is fixed by the driver's documentation.
    """
    # One group: U=128, Y0=16 (black), V=128, Y1=235 (white).
    rgb = decode_yuv422(bytes([128, 16, 128, 235]) * 4, 8, 1)

    left = sum(rgb.pixel(0, 0)) // 3
    right = sum(rgb.pixel(1, 0)) // 3
    assert left < 10, "the first pixel of the group decoded as %d, not black" % left
    assert right > 245, "the second pixel decoded as %d, not white" % right


def test_odd_width_drops_the_last_column():
    """A group is two pixels, so an odd width cannot be honoured in full."""
    rgb = decode_yuv422(_uyvy(4, 2, 128, 128, 128), 5, 2)

    assert (rgb.width, rgb.height) == (4, 2)


def test_short_frame_raises():
    """Too few bytes is an error, not a silently padded picture."""
    try:
        decode_yuv422(b"\x00" * 16, 8, 8)
    except ValueError as exc:
        assert "only" in str(exc)
    else:
        raise AssertionError("a 16-byte frame for 8x8 was accepted")


def test_unknown_packing_raises():
    """A typo in the packing name must not decode as UYVY."""
    try:
        decode_yuv422(_uyvy(4, 2, 128, 128, 128), 4, 2, "UYUV")
    except ValueError as exc:
        assert "packing" in str(exc)
    else:
        raise AssertionError("an unknown packing name was accepted")


def test_png_round_trip():
    """The PNG writer emits a file that decodes back to the same pixels."""
    width, height = 16, 8
    rgb = decode_yuv422(_uyvy(width, height, 120, 90, 200), width, height)

    out = output_dir() / "roundtrip.png"
    write_png(out, rgb)

    got_w, got_h, pixels = read_png_rgb(out)
    assert (got_w, got_h) == (width, height)
    assert pixels == rgb.data, "the PNG does not carry the decoded pixels"
    out.unlink()        # leave only the frames a run actually captured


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
    print("\n%s" % ("all conversion checks passed" if not failures
                    else "%d check(s) failed" % failures))
    sys.exit(1 if failures else 0)
