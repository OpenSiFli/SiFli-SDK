# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Unit tests for ``lab.runner.suite_helpers.lvgl_image`` (no hardware required)."""

from __future__ import annotations

import os
import struct
import unittest
import zlib

from _support import SdkTestCase

from lab.runner.suite_helpers.lvgl import Widget
from lab.runner.suite_helpers.lvgl_image import RgbImage
from lab.runner.suite_helpers.lvgl_image import _png_chunk
from lab.runner.suite_helpers.lvgl_image import decode_png_rgb
from lab.runner.suite_helpers.lvgl_image import image_from_rgb_bytes
from lab.runner.suite_helpers.lvgl_image import image_similarity
from lab.runner.suite_helpers.lvgl_image import is_blank_or_solid
from lab.runner.suite_helpers.lvgl_image import open_image
from lab.runner.suite_helpers.lvgl_image import region_diff
from lab.runner.suite_helpers.lvgl_image import rgb565_le_to_rgb888


def _make_canvas(width: int, height: int, bg=(20, 30, 40)) -> bytearray:
    buf = bytearray(width * height * 3)
    for idx in range(0, len(buf), 3):
        buf[idx] = bg[0]
        buf[idx + 1] = bg[1]
        buf[idx + 2] = bg[2]
    return buf


def _fill_rect(buf: bytearray, width: int, x: int, y: int, w: int, h: int, color) -> None:
    for row in range(y, y + h):
        for col in range(x, x + w):
            idx = (row * width + col) * 3
            buf[idx] = color[0]
            buf[idx + 1] = color[1]
            buf[idx + 2] = color[2]


class TestRgb565AndPngCodec(SdkTestCase):
    def test_rgb565_little_endian_primary_colors_expand_accurately(self):
        # Black, White, Red (0xF800), Green (0x07E0), Blue (0x001F)
        pixels = struct.pack("<5H", 0x0000, 0xFFFF, 0xF800, 0x07E0, 0x001F)
        rgb = rgb565_le_to_rgb888(pixels, 5, 1)
        img = RgbImage(5, 1, rgb)
        self.assertEqual(img.getpixel((0, 0)), (0, 0, 0))
        self.assertEqual(img.getpixel((1, 0)), (255, 255, 255))
        self.assertEqual(img.getpixel((2, 0)), (255, 0, 0))
        self.assertEqual(img.getpixel((3, 0)), (0, 255, 0))
        self.assertEqual(img.getpixel((4, 0)), (0, 0, 255))

    def test_pure_stdlib_png_round_trip_and_crop(self):
        buf = _make_canvas(16, 12, bg=(10, 20, 30))
        _fill_rect(buf, 16, 4, 3, 6, 5, (200, 120, 40))
        img = image_from_rgb_bytes(16, 12, bytes(buf), prefer_pil=False)
        self.assertIsInstance(img, RgbImage)

        out_path = os.path.join(self.root, "snap.png")
        img.save(out_path)
        reloaded = open_image(out_path, prefer_pil=False)
        self.assertEqual(reloaded.size, (16, 12))
        self.assertEqual(reloaded.tobytes(), img.tobytes())

        cropped = reloaded.crop((4, 3, 10, 8))
        self.assertEqual(cropped.size, (6, 5))
        self.assertEqual(cropped.getpixel((0, 0)), (200, 120, 40))

    def test_png_decoder_handles_sub_up_avg_and_paeth_filters(self):
        # Build a 2x2 RGBA PNG whose two rows exercise filter types 1 (Sub) and 4 (Paeth).
        # Row 0 pixels: (10,20,30,255), (50,60,70,255) -> Sub filter: (10,20,30,255), (40,40,40,0)
        # Row 1 pixels: (10,20,30,255), (50,60,70,255) -> Paeth against identical upper row = all zeros
        raw = bytes(
            [1, 10, 20, 30, 255, 40, 40, 40, 0]
            + [4, 0, 0, 0, 0, 0, 0, 0, 0]
        )
        png = (
            b"\x89PNG\r\n\x1a\n"
            + _png_chunk(b"IHDR", struct.pack(">IIBBBBB", 2, 2, 8, 6, 0, 0, 0))
            + _png_chunk(b"IDAT", zlib.compress(raw))
            + _png_chunk(b"IEND", b"")
        )
        w, h, rgb = decode_png_rgb(png)
        self.assertEqual((w, h), (2, 2))
        self.assertEqual(rgb, bytes([10, 20, 30, 50, 60, 70, 10, 20, 30, 50, 60, 70]))


class TestVisualComparisonHelpers(SdkTestCase):
    def test_is_blank_or_solid_detects_uniform_and_dithered_screens(self):
        black = RgbImage(20, 20, bytes(20 * 20 * 3))
        self.assertTrue(is_blank_or_solid(black))

        # Minor +-2 LSB dithering noise on a solid background still counts as solid.
        dithered = bytearray(20 * 20 * 3)
        for i in range(0, len(dithered), 3):
            lsb = 1 if (i // 3) % 2 else 0
            dithered[i] = 128 + lsb
            dithered[i + 1] = 128
            dithered[i + 2] = 128 + lsb
        self.assertTrue(is_blank_or_solid(RgbImage(20, 20, bytes(dithered))))

        # Drawing a visible UI element drops dominant ratio well below 98%.
        ui_buf = _make_canvas(20, 20, bg=(0, 0, 0))
        _fill_rect(ui_buf, 20, 4, 4, 8, 8, (255, 255, 255))
        self.assertFalse(is_blank_or_solid(RgbImage(20, 20, bytes(ui_buf))))

    def test_region_diff_isolates_local_widget_updates(self):
        b1 = _make_canvas(40, 40, bg=(30, 30, 30))
        b2 = bytearray(b1)
        _fill_rect(b2, 40, 10, 12, 10, 8, (0, 200, 100))

        img1 = image_from_rgb_bytes(40, 40, bytes(b1))
        img2 = image_from_rgb_bytes(40, 40, bytes(b2))

        widget = Widget(
            id=2,
            parent_id=1,
            depth=1,
            type="btn",
            rect=(10, 12, 19, 19),
            clip=(10, 12, 19, 19),
        )
        self.assertAlmostEqual(region_diff(img1, img2, roi=widget), 1.0)
        self.assertAlmostEqual(region_diff(img1, img2, roi=(0, 0, 8, 8)), 0.0)
        self.assertAlmostEqual(region_diff(img1, img2), (10 * 8) / (40.0 * 40.0))

    def test_image_similarity_scores_identical_close_and_inverted_frames(self):
        base_buf = _make_canvas(32, 32, bg=(25, 40, 65))
        _fill_rect(base_buf, 32, 6, 6, 20, 12, (230, 180, 50))
        base = image_from_rgb_bytes(32, 32, bytes(base_buf))

        self.assertAlmostEqual(image_similarity(base, base), 1.0, places=5)

        # 1-LSB rounding difference stays > 0.99
        close_buf = bytearray(min(255, b + 1) for b in base_buf)
        close = image_from_rgb_bytes(32, 32, bytes(close_buf))
        self.assertGreater(image_similarity(base, close), 0.99)

        # Color-inverted image drops sharply
        inv_buf = bytearray(255 - b for b in base_buf)
        inverted = image_from_rgb_bytes(32, 32, bytes(inv_buf))
        self.assertLess(image_similarity(base, inverted), 0.35)


if __name__ == "__main__":
    unittest.main()
