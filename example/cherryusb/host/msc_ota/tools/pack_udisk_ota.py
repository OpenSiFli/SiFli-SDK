#!/usr/bin/env python
# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""
Package or verify a USB U-disk direct-overwrite OTA firmware image.

Compatible with both Python 2.7 and Python 3.x (standard library only).

Header layout (64 bytes, little-endian, matches common/udisk_ota_common.h):
  offset  0: uint32 magic        = 0x4F554653 ("SFUO")
  offset  4: uint32 hdr_version  = 1
  offset  8: uint32 hdr_size     = 64
  offset 12: uint32 img_size     = len(payload)
  offset 16: uint32 img_crc32    = IEEE 802.3 CRC32(payload)
  offset 20: uint32 target_addr  = Expected flash start address (0 = any)
  offset 24: char[32] fw_version = Optional ASCII version string, null-padded
  offset 56: uint32 reserved     = 0
  offset 60: uint32 hdr_crc32    = IEEE 802.3 CRC32(header[0:60])
"""

from __future__ import print_function

import argparse
import os
import struct
import sys
import zlib

PKG_MAGIC = 0x4F554653  # "SFUO"
PKG_HDR_VERSION = 1
PKG_HDR_SIZE = 64
PKG_HDR_FMT = "<6I32s2I"
PKG_HDR_NO_CRC_FMT = "<6I32sI"

DEFAULT_TARGET_ADDR = 0  # 0 = accept any board HCPU_FLASH_CODE_START_ADDR
HPSYS_RAM_BASE = 0x20000000
HPSYS_RAM_END = 0x20080000
NOR_XIP_BASE = 0x10000000
NOR_XIP_END = 0x20000000


def ieee_crc32(data):
    return zlib.crc32(data) & 0xFFFFFFFF


def decode_ascii_safe(raw):
    zero = raw.find(b"\x00")
    if zero != -1:
        raw = raw[:zero]
    return raw.decode("ascii", "replace").replace(u"\ufffd", "?")


def check_vectors(payload, target_addr, strict=False):
    if len(payload) < 64:
        if strict:
            print("[FAIL] Firmware binary too small (%d bytes)" % len(payload))
            return False
        raise ValueError("Firmware binary too small (%d bytes)" % len(payload))
    sp, reset = struct.unpack_from("<2I", payload, 0)
    level = "FAIL" if strict else "WARN"
    valid = True
    if (sp & 0x3) != 0 or not (HPSYS_RAM_BASE < sp <= HPSYS_RAM_END):
        print(
            "[%s] Initial SP 0x%08X is outside HPSYS SRAM (0x%08X..0x%08X]"
            % (level, sp, HPSYS_RAM_BASE, HPSYS_RAM_END)
        )
        valid = False
    if (reset & 0x1) == 0:
        print(
            "[%s] Reset_Handler 0x%08X does not have Thumb bit set"
            % (level, reset)
        )
        valid = False
    else:
        reset_addr = reset & ~0x1
        if target_addr != 0:
            if (reset_addr < target_addr + 8) or (
                (reset_addr - target_addr) > (len(payload) - 2)
            ):
                print(
                    "[%s] Reset_Handler 0x%08X is outside payload range (0x%08X..0x%08X)"
                    % (level, reset, target_addr + 8, target_addr + len(payload))
                )
                valid = False
        else:
            if not (NOR_XIP_BASE <= reset_addr < NOR_XIP_END):
                print(
                    "[%s] Reset_Handler 0x%08X is outside NOR XIP address space (0x%08X..0x%08X)"
                    % (level, reset, NOR_XIP_BASE, NOR_XIP_END)
                )
                valid = False
            elif strict:
                print(
                    "[INFO] target_addr=0 (auto): pass --target-addr to enforce exact payload bounds"
                )
    print("Vector check : SP=0x%08X, Reset_Handler=0x%08X" % (sp, reset))
    return valid


def pack_image(input_path, output_path, version, target_addr):
    ver_bytes = version.encode("ascii")
    if len(ver_bytes) >= 32:
        raise ValueError("Version string must be <= 31 ASCII characters")
    ver_padded = ver_bytes + (b"\x00" * (32 - len(ver_bytes)))

    with open(input_path, "rb") as f:
        payload = f.read()
    check_vectors(payload, target_addr, strict=False)

    img_size = len(payload)
    img_crc = ieee_crc32(payload)

    hdr_no_crc = struct.pack(
        PKG_HDR_NO_CRC_FMT,
        PKG_MAGIC,
        PKG_HDR_VERSION,
        PKG_HDR_SIZE,
        img_size,
        img_crc,
        target_addr,
        ver_padded,
        0,
    )
    hdr_crc = ieee_crc32(hdr_no_crc)
    header = hdr_no_crc + struct.pack("<I", hdr_crc)
    assert len(header) == PKG_HDR_SIZE

    out_dir = os.path.dirname(os.path.abspath(output_path))
    if out_dir and not os.path.exists(out_dir):
        os.makedirs(out_dir)

    with open(output_path, "wb") as f:
        f.write(header)
        f.write(payload)

    print("Packed OTA package successfully:")
    print("  Input       : %s (%d bytes)" % (input_path, img_size))
    print("  Output      : %s (%d bytes)" % (output_path, len(header) + img_size))
    print("  FW version  : %s" % (version if version else "(empty/reserved)"))
    print(
        "  Target addr : %s"
        % ("0x%08X" % target_addr if target_addr else "0x00000000 (auto)")
    )
    print("  Image CRC32 : 0x%08X" % img_crc)
    print("  Header CRC32: 0x%08X" % hdr_crc)


def verify_image(pkg_path, expected_target_addr=0):
    with open(pkg_path, "rb") as f:
        data = f.read()

    if len(data) < PKG_HDR_SIZE + 64:
        print("[FAIL] File too small (%d bytes)" % len(data))
        return 1

    fields = struct.unpack_from(PKG_HDR_FMT, data, 0)
    (
        magic,
        hdr_ver,
        hdr_size,
        img_size,
        img_crc,
        target_addr,
        ver_raw,
        reserved,
        hdr_crc,
    ) = fields
    calc_hdr_crc = ieee_crc32(data[:60])
    payload = data[PKG_HDR_SIZE:]
    calc_img_crc = ieee_crc32(payload)
    ver_str = decode_ascii_safe(ver_raw)

    ok = True
    if magic != PKG_MAGIC:
        print("[FAIL] Bad magic: 0x%08X (expect 0x%08X)" % (magic, PKG_MAGIC))
        ok = False
    if hdr_ver != PKG_HDR_VERSION or hdr_size != PKG_HDR_SIZE:
        print("[FAIL] Unsupported header version=%d size=%d" % (hdr_ver, hdr_size))
        ok = False
    if calc_hdr_crc != hdr_crc:
        print(
            "[FAIL] Header CRC32 mismatch: calc=0x%08X stored=0x%08X"
            % (calc_hdr_crc, hdr_crc)
        )
        ok = False
    if len(payload) != img_size:
        print(
            "[FAIL] Payload size mismatch: actual=%d header=%d"
            % (len(payload), img_size)
        )
        ok = False
    if calc_img_crc != img_crc:
        print(
            "[FAIL] Image CRC32 mismatch: calc=0x%08X stored=0x%08X"
            % (calc_img_crc, img_crc)
        )
        ok = False
    if (
        expected_target_addr != 0
        and target_addr != 0
        and target_addr != expected_target_addr
    ):
        print(
            "[FAIL] Target addr mismatch: header=0x%08X expect=0x%08X"
            % (target_addr, expected_target_addr)
        )
        ok = False

    effective_target = target_addr if target_addr != 0 else expected_target_addr
    if not check_vectors(payload, effective_target, strict=True):
        ok = False
    print(
        "[%s] %s: version='%s', img_size=%d, target=0x%08X, img_crc=0x%08X, reserved=%d"
        % (
            "PASS" if ok else "FAIL",
            pkg_path,
            ver_str,
            img_size,
            target_addr,
            img_crc,
            reserved,
        )
    )
    return 0 if ok else 1


def parse_int(val):
    return int(val, 0)


def main():
    parser = argparse.ArgumentParser(
        description="Pack or verify a USB U-disk OTA firmware package"
    )
    parser.add_argument(
        "-i", "--input", help="Input raw firmware binary (main.bin)"
    )
    parser.add_argument(
        "-o",
        "--output",
        default="update.bin",
        help="Output package path (default: update.bin)",
    )
    parser.add_argument(
        "-v",
        "--version",
        default="",
        help="Optional firmware version string stored in 32-byte header slot (e.g. 1.0.1)",
    )
    parser.add_argument(
        "--target-addr",
        type=parse_int,
        default=DEFAULT_TARGET_ADDR,
        help="Expected target flash address (default: 0 = auto match board flash)",
    )
    parser.add_argument(
        "--verify", help="Verify an existing update.bin package"
    )
    args = parser.parse_args()

    if args.verify:
        return verify_image(args.verify, args.target_addr)

    if not args.input:
        parser.error(
            "Packing requires --input <main.bin> (or use --verify <update.bin>)"
        )

    pack_image(args.input, args.output, args.version, args.target_addr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
