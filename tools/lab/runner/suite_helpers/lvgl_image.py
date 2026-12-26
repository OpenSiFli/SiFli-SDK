# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Image representation and visual comparison helpers for LVGL test suites.

When ``Pillow`` (``PIL.Image``) is installed in the test environment, images
decoded from firmware snapshots are returned as standard :class:`PIL.Image.Image`
instances in ``"RGB"`` mode.  When ``Pillow`` is absent -- for example when the
test framework's own pure-stdlib self-tests run -- :class:`RgbImage` provides a
drop-in RGB container with PNG read/write support built on Python's standard
``zlib`` and ``struct`` modules.
"""

from __future__ import annotations

import math
import struct
import zlib
from collections import Counter
from typing import Any
from typing import Optional
from typing import Tuple
from typing import Union

_PNG_SIGNATURE = b"\x89PNG\r\n\x1a\n"

ROI = Tuple[int, int, int, int]


def _png_chunk(tag: bytes, payload: bytes) -> bytes:
    crc = zlib.crc32(tag + payload) & 0xFFFFFFFF
    return struct.pack(">I", len(payload)) + tag + payload + struct.pack(">I", crc)


def encode_png_rgb(width: int, height: int, rgb_bytes: bytes) -> bytes:
    """Encode packed 24-bit RGB888 bytes into a valid 8-bit PNG byte string."""
    if width <= 0 or height <= 0:
        raise ValueError(f"Invalid PNG dimensions {width}x{height}")
    expected = width * height * 3
    if len(rgb_bytes) != expected:
        raise ValueError(f"Expected {expected} RGB bytes, got {len(rgb_bytes)}")

    stride = width * 3
    raw_rows = bytearray()
    for row in range(height):
        raw_rows.append(0)  # filter type 0 (None)
        start = row * stride
        raw_rows.extend(rgb_bytes[start : start + stride])

    ihdr = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    idat = zlib.compress(bytes(raw_rows), level=6)
    return (
        _PNG_SIGNATURE
        + _png_chunk(b"IHDR", ihdr)
        + _png_chunk(b"IDAT", idat)
        + _png_chunk(b"IEND", b"")
    )


def _paeth_predictor(a: int, b: int, c: int) -> int:
    p = a + b - c
    pa = abs(p - a)
    pb = abs(p - b)
    pc = abs(p - c)
    if pa <= pb and pa <= pc:
        return a
    if pb <= pc:
        return b
    return c


def decode_png_rgb(png_bytes: bytes) -> Tuple[int, int, bytes]:
    """Decode an 8-bit RGB or RGBA PNG byte string using pure standard library."""
    if not png_bytes.startswith(_PNG_SIGNATURE):
        raise ValueError("Not a valid PNG file")

    pos = len(_PNG_SIGNATURE)
    width = 0
    height = 0
    color_type = -1
    idat_parts = bytearray()

    while pos + 8 <= len(png_bytes):
        length = struct.unpack(">I", png_bytes[pos : pos + 4])[0]
        tag = png_bytes[pos + 4 : pos + 8]
        data_start = pos + 8
        data_end = data_start + length
        if data_end + 4 > len(png_bytes):
            raise ValueError("Truncated PNG chunk")
        payload = png_bytes[data_start:data_end]
        pos = data_end + 4

        if tag == b"IHDR":
            width, height, bit_depth, color_type, comp, filt, interlace = struct.unpack(
                ">IIBBBBB", payload
            )
            if bit_depth != 8 or color_type not in (2, 6) or comp != 0 or filt != 0 or interlace != 0:
                raise ValueError(
                    f"Unsupported PNG format (depth={bit_depth}, color_type={color_type}, interlace={interlace})"
                )
        elif tag == b"IDAT":
            idat_parts.extend(payload)
        elif tag == b"IEND":
            break

    if width <= 0 or height <= 0:
        raise ValueError("PNG missing IHDR chunk")

    bpp = 3 if color_type == 2 else 4
    stride = width * bpp
    decompressed = zlib.decompress(bytes(idat_parts))
    expected_len = height * (1 + stride)
    if len(decompressed) < expected_len:
        raise ValueError("Truncated decompressed PNG scanlines")

    prev_row = bytearray(stride)
    cur_row = bytearray(stride)
    rgb_out = bytearray(width * height * 3)
    src_pos = 0
    dst_pos = 0

    for _y in range(height):
        ftype = decompressed[src_pos]
        src_pos += 1
        scan = decompressed[src_pos : src_pos + stride]
        src_pos += stride

        if ftype == 0:
            cur_row[:] = scan
        elif ftype == 1:
            for i in range(stride):
                left = cur_row[i - bpp] if i >= bpp else 0
                cur_row[i] = (scan[i] + left) & 0xFF
        elif ftype == 2:
            for i in range(stride):
                cur_row[i] = (scan[i] + prev_row[i]) & 0xFF
        elif ftype == 3:
            for i in range(stride):
                left = cur_row[i - bpp] if i >= bpp else 0
                cur_row[i] = (scan[i] + ((left + prev_row[i]) >> 1)) & 0xFF
        elif ftype == 4:
            for i in range(stride):
                left = cur_row[i - bpp] if i >= bpp else 0
                up = prev_row[i]
                up_left = prev_row[i - bpp] if i >= bpp else 0
                cur_row[i] = (scan[i] + _paeth_predictor(left, up, up_left)) & 0xFF
        else:
            raise ValueError(f"Unsupported PNG filter type {ftype}")

        if bpp == 3:
            rgb_out[dst_pos : dst_pos + stride] = cur_row
            dst_pos += stride
        else:
            for px in range(0, stride, 4):
                rgb_out[dst_pos] = cur_row[px]
                rgb_out[dst_pos + 1] = cur_row[px + 1]
                rgb_out[dst_pos + 2] = cur_row[px + 2]
                dst_pos += 3

        prev_row[:] = cur_row

    return width, height, bytes(rgb_out)


_PPM_WHITESPACE = b" \t\r\n\v\f"


def decode_ppm(data: bytes) -> Tuple[int, int, bytes]:
    """Decode a binary 8-bit PPM (``P6``) byte string into ``(w, h, rgb)``.

    QEMU's ``screendump`` writes this format by default. Comments and arbitrary
    whitespace are allowed in the header, then a single whitespace byte
    separates the header from the raster.
    """
    if not isinstance(data, (bytes, bytearray)):
        raise ValueError("PPM data must be bytes")
    n = len(data)
    pos = 0

    def next_token() -> bytes:
        nonlocal pos
        while True:
            while pos < n and data[pos] in _PPM_WHITESPACE:
                pos += 1
            if pos < n and data[pos : pos + 1] == b"#":
                while pos < n and data[pos : pos + 1] not in (b"\n", b"\r"):
                    pos += 1
                continue
            break
        start = pos
        while (
            pos < n
            and data[pos] not in _PPM_WHITESPACE
            and data[pos] != 0x23  # '#' starts a header comment
        ):
            pos += 1
        return bytes(data[start:pos])

    magic = next_token()
    if magic != b"P6":
        raise ValueError(f"Unsupported PPM magic {magic!r}; expected P6")
    try:
        width = int(next_token())
        height = int(next_token())
        maxval = int(next_token())
    except ValueError as exc:
        raise ValueError(f"Invalid PPM header: {exc}") from exc
    if width <= 0 or height <= 0:
        raise ValueError(f"Invalid PPM dimensions {width}x{height}")
    if maxval != 255:
        raise ValueError(f"Unsupported PPM maxval {maxval}; only 255 is supported")
    if pos >= n or data[pos] not in _PPM_WHITESPACE:
        raise ValueError("PPM header requires whitespace after maxval")
    expected = width * height * 3

    def raster_length_ok(available: int) -> bool:
        if available == expected:
            return True
        extra = available - expected
        if extra <= 0 or extra % height != 0:
            return False
        stride = width * 3 + extra // height
        return stride > width * 3 and stride - width * 3 <= 3 and stride % 4 == 0

    if pos < n and data[pos] in _PPM_WHITESPACE:
        if data[pos] == 0x0D and pos + 1 < n and data[pos + 1] == 0x0A:
            # A CRLF line ending is two separator bytes, but a single CR
            # followed by a first pixel of 0x0A is still a one-byte separator.
            crlf_ok = raster_length_ok(n - (pos + 2))
            cr_ok = raster_length_ok(n - (pos + 1))
            # When both fit, prefer the standard compact CRLF raster over
            # reading the LF as pixel data plus a padded row.
            if crlf_ok:
                pos += 2
            elif cr_ok:
                pos += 1
            else:
                pos += 2
        else:
            pos += 1
    available = n - pos
    if available == expected:
        return width, height, bytes(data[pos:n])
    # QEMU's screendump has been observed to pad every row to a 4-byte
    # boundary (e.g. width 390 -> stride 1172 instead of 1170).  Standard PPM
    # has no padding, so accept it only when the remaining bytes fit exactly
    # such a stride.
    row_bytes = width * 3
    extra = available - expected
    if extra > 0 and extra % height == 0:
        stride = row_bytes + extra // height
        if stride > row_bytes and stride - row_bytes <= 3 and stride % 4 == 0:
            packed = bytearray(width * height * 3)
            for y in range(height):
                src = pos + y * stride
                dst = y * row_bytes
                packed[dst : dst + row_bytes] = data[src : src + row_bytes]
            return width, height, bytes(packed)
    if available < expected:
        raise ValueError(
            f"Truncated PPM raster: got {available} bytes, expected {expected}"
        )
    raise ValueError(
        f"PPM raster size {available} does not match {width}x{height}x3 "
        f"({expected}, or a 4-byte padded stride)"
    )


class RgbImage:
    """Lightweight pure-stdlib RGB888 image container compatible with PIL.Image."""

    def __init__(self, width: int, height: int, rgb_bytes: bytes) -> None:
        if width <= 0 or height <= 0:
            raise ValueError(f"Invalid image size {width}x{height}")
        if len(rgb_bytes) != width * height * 3:
            raise ValueError(
                f"RGB byte buffer size {len(rgb_bytes)} does not match {width}x{height}x3"
            )
        self.width = int(width)
        self.height = int(height)
        self._data = bytes(rgb_bytes)

    @property
    def mode(self) -> str:
        return "RGB"

    @property
    def size(self) -> Tuple[int, int]:
        return (self.width, self.height)

    def tobytes(self) -> bytes:
        return self._data

    def convert(self, mode: str) -> "RgbImage":
        if mode != "RGB":
            raise ValueError(f"RgbImage only supports 'RGB' conversion, got {mode!r}")
        return self

    def getpixel(self, xy: Tuple[int, int]) -> Tuple[int, int, int]:
        x, y = int(xy[0]), int(xy[1])
        if not (0 <= x < self.width and 0 <= y < self.height):
            raise IndexError(f"Pixel ({x}, {y}) out of bounds for {self.width}x{self.height}")
        idx = (y * self.width + x) * 3
        return (self._data[idx], self._data[idx + 1], self._data[idx + 2])

    def crop(self, box: Tuple[int, int, int, int]) -> "RgbImage":
        left, upper, right, lower = (int(box[0]), int(box[1]), int(box[2]), int(box[3]))
        left = max(0, min(self.width, left))
        upper = max(0, min(self.height, upper))
        right = max(left, min(self.width, right))
        lower = max(upper, min(self.height, lower))
        w = right - left
        h = lower - upper
        if w <= 0 or h <= 0:
            raise ValueError(f"Empty crop box {box!r} for image {self.size}")
        out = bytearray(w * h * 3)
        row_bytes = w * 3
        for row in range(h):
            src_start = ((upper + row) * self.width + left) * 3
            dst_start = row * row_bytes
            out[dst_start : dst_start + row_bytes] = self._data[src_start : src_start + row_bytes]
        return RgbImage(w, h, bytes(out))

    def save(self, fp: Any, format: Optional[str] = None) -> None:  # noqa: A002
        if format is not None and str(format).upper() != "PNG":
            raise ValueError(f"RgbImage only saves PNG format, got {format!r}")
        png = encode_png_rgb(self.width, self.height, self._data)
        if hasattr(fp, "write"):
            fp.write(png)
        else:
            with open(fp, "wb") as handle:
                handle.write(png)


def image_from_rgb_bytes(width: int, height: int, rgb_bytes: bytes, *, prefer_pil: bool = True):
    """Build a ``PIL.Image.Image`` when Pillow is available, else :class:`RgbImage`."""
    if prefer_pil:
        try:
            from PIL import Image  # type: ignore[import-not-found]

            return Image.frombytes("RGB", (width, height), rgb_bytes)
        except ImportError:
            pass
    return RgbImage(width, height, rgb_bytes)


def open_image(path: str, *, prefer_pil: bool = True):
    """Load an RGB image from disk using Pillow when available, else stdlib PNG."""
    if prefer_pil:
        try:
            from PIL import Image  # type: ignore[import-not-found]

            with Image.open(path) as img:
                return img.convert("RGB")
        except ImportError:
            pass
    with open(path, "rb") as handle:
        w, h, rgb = decode_png_rgb(handle.read())
    return RgbImage(w, h, rgb)


def rgb565_le_to_rgb888(raw_rgb565: bytes, width: int, height: int) -> bytes:
    """Convert packed little-endian RGB565 pixels to 24-bit RGB888 bytes."""
    expected = width * height * 2
    if len(raw_rgb565) != expected:
        raise ValueError(
            f"RGB565 buffer length {len(raw_rgb565)} does not match {width}x{height}x2 ({expected})"
        )
    out = bytearray(width * height * 3)
    dst = 0
    for src in range(0, expected, 2):
        px = raw_rgb565[src] | (raw_rgb565[src + 1] << 8)
        r5 = (px >> 11) & 0x1F
        g6 = (px >> 5) & 0x3F
        b5 = px & 0x1F
        out[dst] = (r5 << 3) | (r5 >> 2)
        out[dst + 1] = (g6 << 2) | (g6 >> 4)
        out[dst + 2] = (b5 << 3) | (b5 >> 2)
        dst += 3
    return bytes(out)


def _normalize_rgb_view(img: Any, roi: Optional[Union[ROI, Any]] = None) -> Tuple[int, int, bytes]:
    if getattr(img, "mode", None) != "RGB" and hasattr(img, "convert"):
        img = img.convert("RGB")
    width, height = img.size
    if roi is not None:
        if hasattr(roi, "roi"):
            rx, ry, rw, rh = roi.roi
        elif hasattr(roi, "clip"):
            cx1, cy1, cx2, cy2 = roi.clip
            rx, ry, rw, rh = (cx1, cy1, cx2 - cx1 + 1, cy2 - cy1 + 1)
        else:
            rx, ry, rw, rh = (int(roi[0]), int(roi[1]), int(roi[2]), int(roi[3]))
        x1 = max(0, min(width, rx))
        y1 = max(0, min(height, ry))
        x2 = max(x1, min(width, rx + rw))
        y2 = max(y1, min(height, ry + rh))
        if x2 <= x1 or y2 <= y1:
            raise ValueError(f"ROI {roi!r} does not intersect image of size {width}x{height}")
        cropped = img.crop((x1, y1, x2, y2))
        return cropped.size[0], cropped.size[1], cropped.tobytes()
    return width, height, img.tobytes()


def is_blank_or_solid(
    img: Any,
    *,
    roi: Optional[Union[ROI, Any]] = None,
    max_dominant_ratio: float = 0.98,
    quantize_shift: int = 2,
) -> bool:
    """Return ``True`` when a single color dominates ``>= max_dominant_ratio`` of pixels.

    Channels are right-shifted by ``quantize_shift`` bits (default 2) so minor
    RGB565 rounding or EPIC dithering on a blank/solid screen still collapses
    into one bucket.
    """
    width, height, data = _normalize_rgb_view(img, roi=roi)
    total = width * height
    if total <= 0:
        return True

    shift = max(0, min(7, int(quantize_shift)))
    counts: Counter = Counter()
    for idx in range(0, len(data), 3):
        key = (data[idx] >> shift, data[idx + 1] >> shift, data[idx + 2] >> shift)
        counts[key] += 1

    most_common = counts.most_common(1)[0][1]
    return (most_common / float(total)) >= float(max_dominant_ratio)


def region_diff(
    img1: Any,
    img2: Any,
    roi: Optional[Union[ROI, Any]] = None,
    *,
    pixel_tol: int = 6,
) -> float:
    """Fraction ``[0.0, 1.0]`` of pixels in ``roi`` whose RGB channels differ by ``> pixel_tol``."""
    if img1.size != img2.size:
        raise ValueError(f"Image sizes differ: {img1.size} vs {img2.size}")

    w1, h1, b1 = _normalize_rgb_view(img1, roi=roi)
    _w2, _h2, b2 = _normalize_rgb_view(img2, roi=roi)
    total = w1 * h1
    if total <= 0:
        return 0.0

    tol = max(0, int(pixel_tol))
    changed = 0
    for idx in range(0, len(b1), 3):
        if (
            abs(b1[idx] - b2[idx]) > tol
            or abs(b1[idx + 1] - b2[idx + 1]) > tol
            or abs(b1[idx + 2] - b2[idx + 2]) > tol
        ):
            changed += 1
    return changed / float(total)


#: Backwards-compatible alias used in earlier drafts.
region_diff_ratio = region_diff


def image_similarity(
    img1: Any,
    img2: Any,
    roi: Optional[Union[ROI, Any]] = None,
) -> float:
    """Compute visual similarity in ``[0.0, 1.0]`` between two same-sized images.

    Combines normalized RGB fidelity ``(1 - MAE / 255)`` with structural
    luminance correlation (SSIM-style global mean/variance/covariance term) so
    both color inversions and layout shifts are caught reliably without external
    NumPy/SciPy dependencies.
    """
    if img1.size != img2.size:
        raise ValueError(f"Image sizes differ: {img1.size} vs {img2.size}")

    w, h, b1 = _normalize_rgb_view(img1, roi=roi)
    _w2, _h2, b2 = _normalize_rgb_view(img2, roi=roi)
    total = w * h
    if total <= 0:
        return 1.0

    abs_channel_sum = 0
    sum_x = 0.0
    sum_y = 0.0
    sum_x2 = 0.0
    sum_y2 = 0.0
    sum_xy = 0.0

    for idx in range(0, len(b1), 3):
        r1, g1, bl1 = b1[idx], b1[idx + 1], b1[idx + 2]
        r2, g2, bl2 = b2[idx], b2[idx + 1], b2[idx + 2]
        abs_channel_sum += abs(r1 - r2) + abs(g1 - g2) + abs(bl1 - bl2)

        lum1 = 0.299 * r1 + 0.587 * g1 + 0.114 * bl1
        lum2 = 0.299 * r2 + 0.587 * g2 + 0.114 * bl2
        sum_x += lum1
        sum_y += lum2
        sum_x2 += lum1 * lum1
        sum_y2 += lum2 * lum2
        sum_xy += lum1 * lum2

    n = float(total)
    mae_score = 1.0 - (abs_channel_sum / (n * 3.0 * 255.0))

    mu_x = sum_x / n
    mu_y = sum_y / n
    var_x = max(0.0, (sum_x2 / n) - (mu_x * mu_x))
    var_y = max(0.0, (sum_y2 / n) - (mu_y * mu_y))
    cov_xy = (sum_xy / n) - (mu_x * mu_y)

    c1 = (0.01 * 255.0) ** 2
    c2 = (0.03 * 255.0) ** 2
    ssim_num = (2.0 * mu_x * mu_y + c1) * (2.0 * cov_xy + c2)
    ssim_den = (mu_x * mu_x + mu_y * mu_y + c1) * (var_x + var_y + c2)
    ssim_score = max(0.0, min(1.0, ssim_num / ssim_den)) if ssim_den > 0 else 1.0

    score = 0.5 * mae_score + 0.5 * ssim_score
    if math.isnan(score):
        return 0.0
    return max(0.0, min(1.0, score))


__all__ = [
    "ROI",
    "RgbImage",
    "decode_png_rgb",
    "decode_ppm",
    "encode_png_rgb",
    "image_from_rgb_bytes",
    "image_similarity",
    "is_blank_or_solid",
    "open_image",
    "region_diff",
    "region_diff_ratio",
    "rgb565_le_to_rgb888",
]
