# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Unit tests for ``lab.runner.suite_helpers.lvgl`` (no hardware required)."""

from __future__ import annotations

import base64
import os
import struct
import time
import unittest
import zlib
from typing import Callable
from typing import List
from typing import Optional
from typing import Tuple

from _support import SdkTestCase

from lab.runner.suite_helpers.lvgl import LvglCrashError
from lab.runner.suite_helpers.lvgl import LvglSession
from lab.runner.suite_helpers.lvgl import fnv1a_utf8


def _encode_packbits16_frame(pixels_rgb565: List[int]) -> Tuple[bytes, int]:
    """Encode a list of 16-bit RGB565 pixels using the firmware's PackBits16 format."""
    raw = struct.pack(f"<{len(pixels_rgb565)}H", *pixels_rgb565)
    raw_crc32 = zlib.crc32(raw) & 0xFFFFFFFF
    encoded = bytearray()
    n = len(pixels_rgb565)
    i = 0
    while i < n:
        if i + 1 < n and pixels_rgb565[i] == pixels_rgb565[i + 1]:
            run = 2
            while i + run < n and run < 128 and pixels_rgb565[i + run] == pixels_rgb565[i]:
                run += 1
            encoded.append(257 - run)
            encoded.extend(struct.pack("<H", pixels_rgb565[i]))
            i += run
        else:
            start = i
            lit = 1
            i += 1
            while i < n and lit < 128:
                if i + 1 < n and pixels_rgb565[i] == pixels_rgb565[i + 1]:
                    break
                i += 1
                lit += 1
            encoded.append(lit - 1)
            for px in pixels_rgb565[start : start + lit]:
                encoded.extend(struct.pack("<H", px))
    return bytes(encoded), raw_crc32


class ScriptedDut:
    """Fake ``Dut`` feeding scripted console chunks in response to ``send_line`` / ``write``."""

    def __init__(
        self,
        responder: Callable[["ScriptedDut", str, bool], Optional[List[str]]],
        *,
        with_client: bool = True,
        build_dir: Optional[str] = None,
    ) -> None:
        self._responder = responder
        self.client = object() if with_client else None
        self.build_dir = build_dir
        self._buffer = ""
        self._cursor = 0
        self._pending_chunks: List[str] = []
        self.sent_lines: List[str] = []
        self.raw_writes: List[str] = []
        self.send_request_timeouts: List[Optional[float]] = []
        self.read_request_timeouts: List[Optional[float]] = []
        self.resets = 0

    def _enqueue(self, chunks: Optional[List[str]]) -> None:
        if chunks:
            self._pending_chunks.extend(chunks)

    def send_line(self, line: str, request_timeout: Optional[float] = None) -> None:
        self.sent_lines.append(line)
        self.send_request_timeouts.append(request_timeout)
        self._enqueue(self._responder(self, line, True))

    def write(self, data: str, request_timeout: Optional[float] = None) -> None:
        self.raw_writes.append(data)
        self._enqueue(self._responder(self, data, False))

    def read(self, timeout: float = 0.1, request_timeout: Optional[float] = None) -> str:
        self.read_request_timeouts.append(request_timeout)
        if self._pending_chunks:
            chunk = self._pending_chunks.pop(0)
            self._buffer += chunk
            return chunk
        return ""

    def drain(self) -> None:
        self._pending_chunks.clear()
        self._buffer = ""
        self._cursor = 0

    def reset(self) -> None:
        self.resets += 1
        self.drain()


class TestInputAndWidgetTree(SdkTestCase):
    def test_widget_tree_parsing_long_text_fnv_and_clipped_tap(self):
        long_para = "Multilingual LVGL paragraph: 思澈科技自动化测试长文本哈希校验 ABCDEFG 1234567890!"
        byte_len, fnv_hex = fnv1a_utf8(long_para)

        tree_dump = (
            "@TREE:BEGIN scr=390x450 rot=90\r\n"
            "@NODE:id=1 p=0 d=0 t=obj r=0,0,389,449 c=0,0,389,449\r\n"
            '@NODE:id=2 p=1 d=1 t=label r=16,12,240,44 c=16,12,240,44 txt="Settings"\r\n'
            f'@NODE:id=3 p=1 d=1 t=label r=16,60,360,180 c=16,60,360,180 pfx="Multilingual" len={byte_len} fnv={fnv_hex}\r\n'
            # Partially scrolled list item: raw rect extends down to y=510, but clip stops at y=449
            '@NODE:id=4 p=1 d=1 t=checkbox r=20,410,360,510 c=20,410,360,449 chk=0 txt="Wi-Fi"\r\n'
            "@TREE:END count=4\r\n"
        )

        def responder(_dut: ScriptedDut, payload: str, is_line: bool):
            if is_line and payload == "ui_tree":
                return [tree_dump]
            if is_line and payload.startswith("ui_input tap"):
                return ["@IN:QUEUED id=1\r\n", "@IN:START id=1 kind=tap\r\n@IN:END id=1 status=ok\r\n"]
            if is_line and payload.startswith("ui_input swipe"):
                return ["@IN:QUEUED id=2\r\n"]
            if is_line and payload.startswith("ui_input key"):
                return ["@IN:QUEUED id=3\r\n@IN:END id=3 status=ok\r\n"]
            if is_line and payload.startswith("ui_input enc"):
                return ["@IN:QUEUED id=4\r\n@IN:END id=4 status=ok\r\n"]
            return []

        dut = ScriptedDut(responder)
        lvgl = LvglSession(dut, command_timeout=0.5, probe_timeout=0.2)

        widgets = lvgl.get_ui_tree()
        self.assertEqual(len(widgets), 4)
        self.assertEqual(lvgl.last_screen_size, (390, 450))
        self.assertEqual(lvgl.last_rotation, 90)

        # Long text matches transparently via UTF-8 byte length + FNV-1a hash
        matched_long = lvgl.find_widget(type="label", text=long_para, tree=widgets)
        self.assertEqual(matched_long.id, 3)

        # Partially scrolled checkbox taps the center of `clip` (429), NOT off-screen `rect` (460)
        cb = lvgl.find_widget(type="checkbox", checked=False, tree=widgets)
        self.assertEqual(cb.center, (190, 429))
        lvgl.tap(cb)
        self.assertEqual(dut.sent_lines[-1], "ui_input tap 190 429 50")

        # Open-loop `wait=False` returns immediately after `@IN:QUEUED` without waiting for `@IN:END`
        ev_id = lvgl.swipe(300, 220, 60, 220, duration_ms=250, steps=12, hold_ms=0, wait=False)
        self.assertEqual(ev_id, 2)
        self.assertEqual(dut.sent_lines[-1], "ui_input swipe 300 220 60 220 250 12 0")

        self.assertEqual(lvgl.press_key("ENTER", duration_ms=40), 3)
        self.assertEqual(lvgl.rotate_encoder(-3), 4)

    def test_stats_active_app_and_memory_parsers(self):
        stats_calls = {"n": 0}

        def responder(_dut: ScriptedDut, payload: str, is_line: bool):
            if not is_line:
                return []
            if payload == "ui_stats":
                stats_calls["n"] += 1
                if stats_calls["n"] == 1:
                    return ["@STATS:frames=100 tick_ms=1000 last_ms=995 anims=2 w=390 h=450 rot=0\r\n"]
                return ["@STATS:frames=115 tick_ms=1500 last_ms=1495 anims=2 w=390 h=450 rot=0\r\n"]
            if payload == "list_app":
                return ["app_id   state\r\nclock    RUNNING\r\nsetting  SUSPEND\r\nmsh />\r\n"]
            if payload == "free":
                return [
                    "total memory: 262144\r\n"
                    "used memory : 62144\r\n"
                    "maximum allocated memory: 90000\r\n"
                    "msh />\r\n"
                ]
            return []

        dut = ScriptedDut(responder)
        lvgl = LvglSession(dut, command_timeout=0.5)

        stats = lvgl.get_render_stats(sample_ms=10)
        self.assertEqual(stats["frames"], 115)
        self.assertEqual(stats["delta_frames"], 15)
        self.assertAlmostEqual(stats["fps"], 30.0)
        self.assertEqual(lvgl.get_active_app(), "clock")

        mem = lvgl.get_memory_info()
        self.assertEqual(mem["total"], 262144)
        self.assertEqual(mem["used"], 62144)
        self.assertEqual(mem["available"], 200000)
        self.assertEqual(mem["max_used"], 90000)


class TestSnapshotAndFaultTolerance(SdkTestCase):
    def test_snapshot_decodes_packbits16_despite_interleaved_rtos_logs(self):
        # 4x3 RGB565 frame: 4 red, 4 green, 4 blue pixels
        pixels = [0xF800] * 4 + [0x07E0] * 4 + [0x001F] * 4
        encoded, raw_crc32 = _encode_packbits16_frame(pixels)
        b64 = base64.b64encode(encoded).decode("ascii")
        mid = len(b64) // 2

        chunks = [
            f"@SNAP:BEGIN w=4 h=3 x=0 y=0 fmt=rgb565 raw=24 enc=packbits16\r\n",
            f"[I/LVGL] async timer log before payload\r\n@S:{b64[:mid]}\r\n",
            f"[D/ble] noisy background log\r\n@S:{b64[mid:]}\r\n",
            f"@SNAP:END enc_bytes={len(encoded)} crc32={raw_crc32:08x}\r\n",
        ]

        dut = ScriptedDut(
            lambda _d, line, is_line: chunks if (is_line and line == "ui_snap") else [],
            build_dir=self.root,
        )
        lvgl = LvglSession(dut, command_timeout=0.5, prefer_pil=False)
        img = lvgl.snapshot(save_as="frame.png")

        self.assertEqual(img.size, (4, 3))
        self.assertEqual(img.getpixel((0, 0)), (255, 0, 0))
        self.assertEqual(img.getpixel((2, 1)), (0, 255, 0))
        self.assertEqual(img.getpixel((3, 2)), (0, 0, 255))
        self.assertTrue(os.path.isfile(os.path.join(self.root, "frame.png")))

    def test_snapshot_crc32_mismatch_raises_assertion(self):
        pixels = [0xFFFF] * 8
        encoded, raw_crc32 = _encode_packbits16_frame(pixels)
        b64 = base64.b64encode(encoded).decode("ascii")
        bad_crc = (raw_crc32 ^ 0x12345678) & 0xFFFFFFFF

        reply = [
            "@SNAP:BEGIN w=4 h=2 fmt=rgb565 raw=16 enc=packbits16\r\n"
            f"@S:{b64}\r\n"
            f"@SNAP:END enc_bytes={len(encoded)} crc32={bad_crc:08x}\r\n"
        ]
        dut = ScriptedDut(lambda _d, _l, _i: reply)
        lvgl = LvglSession(dut, command_timeout=0.5, prefer_pil=False)
        with self.assertRaises(AssertionError) as caught:
            lvgl.snapshot()
        self.assertIn("CRC32 mismatch", str(caught.exception))

    def test_bare_cr_probe_flushes_pending_tap_without_duplicate_resend(self):
        # Simulate dropped trailing `\r`: first send_line produces nothing,
        # then bare `\r` flushes FinSH buffer and executes the queued tap.
        def responder(_dut: ScriptedDut, payload: str, is_line: bool):
            if is_line and payload.startswith("ui_input tap"):
                return []  # trailing CR dropped on UART!
            if not is_line and payload == "\r":
                return ["@IN:QUEUED id=7\r\n@IN:START id=7 kind=tap\r\n@IN:END id=7 status=ok\r\n"]
            return []

        dut = ScriptedDut(responder)
        lvgl = LvglSession(dut, command_timeout=0.1, probe_timeout=0.2)
        ev_id = lvgl.tap(100, 120)
        self.assertEqual(ev_id, 7)
        # Critical invariant: `ui_input tap` was sent ONLY ONCE!
        self.assertEqual(dut.sent_lines, ["ui_input tap 100 120 50"])
        self.assertEqual(dut.raw_writes, ["\r"])

    def test_bare_cr_probe_retries_input_only_on_cmd_not_found_and_queries_on_prompt(self):
        # 1. Non-idempotent `ui_input tap` retries when FinSH explicitly reports
        #    `command not found` (proving the corrupted line never executed).
        attempts = {"tap": 0}

        def responder_cmd_err(_dut: ScriptedDut, payload: str, is_line: bool):
            if is_line and payload.startswith("ui_input tap"):
                attempts["tap"] += 1
                if attempts["tap"] == 1:
                    return []
                return ["@IN:QUEUED id=1\r\n@IN:END id=1 status=ok\r\n"]
            if not is_line and payload == "\r":
                return ["ui_inpt: command not found.\r\nmsh />"]
            return []

        dut = ScriptedDut(responder_cmd_err)
        lvgl = LvglSession(dut, command_timeout=0.1, probe_timeout=0.2)
        self.assertEqual(lvgl.tap(50, 60), 1)
        self.assertEqual(len(dut.sent_lines), 2)

        # 2. Non-idempotent `ui_input tap` does NOT blindly resend on a bare
        #    prompt (prevents duplicate taps if `@IN:QUEUED` was lost on RX).
        def responder_ambiguous_prompt(_dut: ScriptedDut, payload: str, is_line: bool):
            if not is_line and payload == "\r":
                return ["msh />\r\n"]
            return []

        dut_ambig = ScriptedDut(responder_ambiguous_prompt)
        lvgl_ambig = LvglSession(dut_ambig, command_timeout=0.1, probe_timeout=0.1)
        with self.assertRaises(AssertionError):
            lvgl_ambig.tap(50, 60)
        self.assertEqual(dut_ambig.sent_lines, ["ui_input tap 50 60 50"])

        # 3. Idempotent read-only queries (`ui_stats`) safely retry once on a bare prompt.
        query_attempts = {"stats": 0}

        def responder_query(_dut: ScriptedDut, payload: str, is_line: bool):
            if is_line and payload == "ui_stats":
                query_attempts["stats"] += 1
                if query_attempts["stats"] == 1:
                    return []
                return ["@STATS:frames=5 tick_ms=100 last_ms=90 anims=0 w=390 h=450 rot=0\r\n"]
            if not is_line and payload == "\r":
                return ["msh />\r\n"]
            return []

        dut_query = ScriptedDut(responder_query)
        lvgl_query = LvglSession(dut_query, command_timeout=0.1, probe_timeout=0.1)
        self.assertEqual(lvgl_query.get_render_stats()["frames"], 5)
        self.assertEqual(len(dut_query.sent_lines), 2)

    def test_snapshot_header_dimension_mismatch_fails_before_decode(self):
        def responder(_dut: ScriptedDut, payload: str, is_line: bool):
            if is_line and payload == "ui_snap":
                return [
                    "@SNAP:BEGIN w=16 h=16 x=0 y=0 fmt=rgb565 raw=999999 enc=packbits16\r\n"
                    "@S:AAAA\r\n"
                    "@SNAP:END enc_bytes=3 crc32=00000000\r\n"
                ]
            return []

        dut = ScriptedDut(responder)
        lvgl = LvglSession(dut, command_timeout=0.5, prefer_pil=False)
        with self.assertRaises(AssertionError) as caught:
            lvgl.snapshot()
        self.assertIn("raw byte count", str(caught.exception))

    def test_wedged_board_triggers_out_of_band_reset(self):
        dut = ScriptedDut(lambda _d, _p, _i: [])
        lvgl = LvglSession(dut, command_timeout=0.1, probe_timeout=0.1)
        with self.assertRaises(AssertionError) as caught:
            lvgl.get_ui_tree()
        self.assertEqual(dut.resets, 1)
        self.assertIn("board reset triggered", str(caught.exception))

    def test_snapshot_strict_timeout_skips_probe_retry_and_reset(self):
        def responder(_dut: ScriptedDut, payload: str, is_line: bool):
            return []

        dut = ScriptedDut(responder)
        lvgl = LvglSession(dut, command_timeout=0.1, probe_timeout=0.5)
        started = time.monotonic()
        with self.assertRaises(TimeoutError):
            lvgl.snapshot(timeout=0.05, strict_timeout=True)
        self.assertLess(time.monotonic() - started, 0.4)
        self.assertEqual(dut.sent_lines, ["ui_snap"])
        self.assertEqual(dut.raw_writes, [])
        self.assertEqual(dut.resets, 0)
        self.assertIsNotNone(dut.send_request_timeouts[0])
        self.assertTrue(dut.read_request_timeouts)
        self.assertTrue(all(t is not None for t in dut.read_request_timeouts))

    def test_strict_timeout_drains_late_response_before_next_snapshot(self):
        old_pixels = [0xF800]
        old_enc, old_crc = _encode_packbits16_frame(old_pixels)
        old_b64 = base64.b64encode(old_enc).decode("ascii")
        old_chunks = [
            "@SNAP:BEGIN w=1 h=1 fmt=rgb565 raw=2 enc=packbits16\r\n",
            f"@S:{old_b64}\r\n",
            f"@SNAP:END enc_bytes={len(old_enc)} crc32={old_crc:08x}\r\n",
        ]
        new_pixels = [0x001F]
        new_enc, new_crc = _encode_packbits16_frame(new_pixels)
        new_b64 = base64.b64encode(new_enc).decode("ascii")
        new_chunks = [
            "@SNAP:BEGIN w=1 h=1 fmt=rgb565 raw=2 enc=packbits16\r\n",
            f"@S:{new_b64}\r\n",
            f"@SNAP:END enc_bytes={len(new_enc)} crc32={new_crc:08x}\r\n",
        ]
        calls = {"snap": 0}

        def responder(_dut, line, is_line):
            if is_line and line == "ui_snap":
                calls["snap"] += 1
                if calls["snap"] == 2:
                    return new_chunks
            return []

        dut = ScriptedDut(responder)
        lvgl = LvglSession(dut, command_timeout=0.2, probe_timeout=0.2, prefer_pil=False)
        with self.assertRaises(TimeoutError):
            lvgl.snapshot(timeout=0.05, strict_timeout=True)
        dut._enqueue(old_chunks)
        img = lvgl.snapshot(timeout=0.5, strict_timeout=True)
        self.assertEqual(img.getpixel((0, 0)), (0, 0, 255))

    def test_strict_timeout_rejects_next_command_until_old_response_finishes(self):
        def responder(_dut, line, is_line):
            return []

        dut = ScriptedDut(responder)
        lvgl = LvglSession(dut, command_timeout=0.2, probe_timeout=0.05, prefer_pil=False)
        with self.assertRaises(TimeoutError):
            lvgl.snapshot(timeout=0.05, strict_timeout=True)
        with self.assertRaises(TimeoutError) as caught:
            lvgl.snapshot(timeout=0.05, strict_timeout=True)
        self.assertIn("out of sync", str(caught.exception))
        self.assertEqual(dut.sent_lines, ["ui_snap"])

    def test_poll_health_reads_and_scans_new_output(self):
        class _HealthDut:
            def __init__(self, chunks):
                self._buffer = ""
                self._chunks = list(chunks)
                self.read_timeouts = []

            def read(self, timeout=0.1, request_timeout=None):
                self.read_timeouts.append(timeout)
                if self._chunks:
                    chunk = self._chunks.pop(0)
                    self._buffer += chunk
                    return chunk
                return ""

        dut = _HealthDut(["[I/main] normal log\r\n"])
        lvgl = LvglSession(dut, command_timeout=0.5)
        lvgl.poll_health(0.25)
        self.assertEqual(dut.read_timeouts, [0.25])

        dut._chunks.append("ERROR: LV_ASSERT failed\r\n")
        with self.assertRaises(LvglCrashError) as caught:
            lvgl.poll_health()
        self.assertEqual(dut.read_timeouts[-1], 0.0)
        self.assertIn("LV_ASSERT", str(caught.exception))

    def test_command_not_found_hint_mentions_lvgl_autotest_config(self):
        def responder(_dut: ScriptedDut, payload: str, is_line: bool):
            if not is_line and payload == "\r":
                return ["ui_tree: command not found.\r\nmsh />\r\n"]
            return []

        dut = ScriptedDut(responder)
        lvgl = LvglSession(dut, command_timeout=0.05, probe_timeout=0.05)
        with self.assertRaises(AssertionError) as caught:
            lvgl.get_ui_tree(timeout=0.05)
        self.assertIn("command not found", str(caught.exception))
        self.assertIn("CONFIG_LVGL_USING_AUTOTEST", str(caught.exception))

    def test_command_timeout_without_command_not_found_has_no_autotest_hint(self):
        def responder(_dut: ScriptedDut, payload: str, is_line: bool):
            return []

        dut = ScriptedDut(responder)
        lvgl = LvglSession(dut, command_timeout=0.05, probe_timeout=0.05)
        with self.assertRaises(AssertionError) as caught:
            lvgl.get_ui_tree(timeout=0.05)
        self.assertIn("board reset triggered", str(caught.exception))
        self.assertNotIn("CONFIG_LVGL_USING_AUTOTEST", str(caught.exception))

    def test_hardfault_or_rt_assert_aborts_immediately(self):
        def responder(_dut: ScriptedDut, payload: str, is_line: bool):
            if is_line:
                return ["(flag == 1) assertion failed at function:lv_refr_now, line number:118\r\n"]
            return []

        dut = ScriptedDut(responder)
        lvgl = LvglSession(dut, command_timeout=5.0)
        with self.assertRaises(LvglCrashError) as caught:
            lvgl.tap(10, 10)
        self.assertIn("assertion failed", str(caught.exception))


if __name__ == "__main__":
    unittest.main()
