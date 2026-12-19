# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Host-side tests for the full-chip QEMU backend and its helpers (no QEMU)."""

from __future__ import annotations

import contextlib
import json
import os
import socket
import struct
import threading
import time
import unittest
from unittest import mock

from _support import SdkTestCase

from sdk_test.backends import is_host_backend
from sdk_test.backends.qemu_board import BoardQemuConfig
from sdk_test.backends.qemu_board import REPOSITORY_ROOT
from sdk_test.backends.qemu_board import PanelConfig
from sdk_test.backends.qemu_board import build_command
from sdk_test.backends.qemu_board import derive_board_config
from sdk_test.backends.qemu_board import elf_load_address
from sdk_test.backends.qemu_board import elf_vector_address
from sdk_test.backends.qemu_board import parse_rtconfig_h
from sdk_test.backends.qemu_system import QemuControl
from sdk_test.backends.qemu_system import QemuSystemBackend
from sdk_test.backends.qemu_system import QmpClient
from sdk_test.errors import BackendError
from sdk_test.host_session import HostSessionServer
from sdk_test.model import FixtureRef
from sdk_test.model import TestInstance
from sdk_test.pytest_plugin import Dut
from sdk_test.runner import RunOptions
from sdk_test.runner import TestRunner
from sdk_test.suite_helpers.lvgl_image import decode_ppm
from sdk_test.suite_helpers.lvgl_image import is_blank_or_solid
from sdk_test.suite_helpers.lvgl_image import RgbImage
from sdk_test.suite_helpers.simulator import Display
from sdk_test.suite_helpers.simulator import HostSessionClient
from sdk_test.suite_helpers.simulator import SimulatorError
from sdk_test.suite_helpers.simulator import Touch
from sdk_test.suite_helpers.ui import FirmwareUi
from sdk_test.suite_helpers.ui import QemuUi
from sdk_test.suite_helpers.ui import open_ui
from sdk_test.harness.pytest import ENV_HOST_URL


def write_elf(path: str, segments: list) -> None:
    """Write a minimal little-endian ELF32 with PT_LOAD segments."""
    phoff = 52
    e_ident = b"\x7fELF\x01\x01\x01" + b"\x00" * 9
    header = struct.pack(
        "<16sHHIIIIIHHHHHH",
        e_ident,
        2,  # ET_EXEC
        40,  # EM_ARM
        1,
        0,
        phoff,
        0,
        0,
        52,
        32,
        len(segments),
        0,
        0,
        0,
    )
    phdrs = b""
    for vaddr, paddr in segments:
        phdrs += struct.pack(
            "<IIIIIIII", 1, 0, vaddr, paddr, 16, 16, 5, 4  # PT_LOAD
        )
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "wb") as handle:
        handle.write(header + phdrs)


def write_elf_with_vectors(path: str, vector_addr: int) -> None:
    """ELF32 with a low .retm_bss PT_LOAD and a .vectors section elsewhere."""
    shoff = 52 + 32
    shentsize = 40
    shnum = 3
    shstrtab_index = 2
    header = struct.pack(
        "<16sHHIIIIIHHHHHH",
        b"\x7fELF\x01\x01\x01" + b"\x00" * 9,
        2,
        40,
        1,
        0,
        52,  # e_phoff
        shoff,  # e_shoff
        0,  # e_flags
        52,
        32,
        1,
        shentsize,
        shnum,
        shstrtab_index,
    )
    phdr = struct.pack(
        "<IIIIIIII", 1, 0, 0x27000, 0x27000, 0x154, 0x154, 6, 0x1000
    )
    strtab = b"\x00.vectors\x00.shstrtab\x00"
    shstrtab_offset = shoff + shentsize * shnum
    null = b"\x00" * 40
    vectors = struct.pack(
        "<IIIIIIIIII",
        1,  # sh_name: ".vectors"
        1,
        2,
        vector_addr,
        0,
        4,
        0,
        0,
        4,
        0,
    )
    shstrtab = struct.pack(
        "<IIIIIIIIII",
        10,  # sh_name: ".shstrtab"
        3,
        0,
        0,
        shstrtab_offset,
        len(strtab),
        0,
        0,
        1,
        0,
    )
    with open(path, "wb") as handle:
        handle.write(header + phdr + null + vectors + shstrtab + strtab)


class TestQemuBoard(SdkTestCase):
    def _build(self, board: str, rtconfig: str, segments=None) -> str:
        build_dir = os.path.join(self.root, "build_" + board + "_hcpu")
        os.makedirs(build_dir, exist_ok=True)
        self.write(os.path.relpath(os.path.join(build_dir, "rtconfig.h"), self.root), rtconfig)
        write_elf(
            os.path.join(build_dir, "main.elf"),
            segments if segments is not None else [(0x10000000, 0x10000000)],
        )
        return build_dir

    def test_parse_rtconfig_h_handles_flags_ints_and_strings(self):
        path = self.write(
            "rt.h",
            """
            #define SOC_SF32LB52X 1
            #define BSP_USING_PSRAM1
            #define LCD_HOR_RES_MAX (390)
            #define TOUCH_DEVICE_NAME "i2c4"
            #define ZEROED 0
            """,
        )
        defs = parse_rtconfig_h(path)
        self.assertEqual(defs["SOC_SF32LB52X"], "1")
        self.assertEqual(defs["BSP_USING_PSRAM1"], "1")
        self.assertEqual(defs["LCD_HOR_RES_MAX"], "(390)")
        self.assertEqual(defs["TOUCH_DEVICE_NAME"], '"i2c4"')
        self.assertEqual(defs["ZEROED"], "0")

    def test_elf_load_address_is_lowest_load_segment(self):
        path = os.path.join(self.root, "x.elf")
        write_elf(path, [(0x20000000, 0x20000000), (0x10000000, 0x10000000)])
        self.assertEqual(elf_load_address(path), 0x10000000)

    def test_elf_vector_address_prefers_vectors_section_over_low_segment(self):
        path = os.path.join(self.root, "y.elf")
        write_elf_with_vectors(path, 0x10000000)
        self.assertEqual(elf_load_address(path), 0x27000)
        self.assertEqual(elf_vector_address(path), 0x10000000)

    def test_52x_qspi_co5300_board(self):
        rtconfig = """
            #define SOC_SF32LB52X 1
            #define BSP_USING_LCD 1
            #define BSP_LCDC_USING_QADSPI 1
            #define LCD_HOR_RES_MAX 390
            #define LCD_VER_RES_MAX 450
            #define LCD_USING_TFT_CO5300 1
            #define BSP_USING_TOUCHD 1
            #define TSC_USING_FT6146 1
            #define TOUCH_DEVICE_NAME "i2c1"
            #define TOUCH_IRQ_PIN 31
            #define BSP_USING_PSRAM1 1
            #define BSP_QSPI1_MEM_SIZE 16
            #define LV_USE_EZIP 1
        """
        build_dir = self._build("sf32lb52-lcd_a128r16", rtconfig)
        cfg = derive_board_config(build_dir, "sf32lb52-lcd_a128r16")
        self.assertEqual(cfg.machine, "sf32lb52x")
        self.assertEqual(cfg.display_kind, "qspi")
        self.assertEqual(cfg.display_size, (390, 450))
        self.assertEqual(cfg.panel, PanelConfig(390, 450, 0x331100, 4))
        self.assertIsNotNone(cfg.touch)
        self.assertEqual(cfg.touch.bus, "i2c1")
        self.assertEqual(cfg.touch.irqchip, "gpio1")
        self.assertEqual(cfg.touch.irq_pin, 31)
        self.assertEqual((cfg.touch.max_x, cfg.touch.max_y), (390, 450))
        props = dict(cfg.machine_props)
        self.assertEqual(props["mpi1-psram"], "on")
        self.assertEqual(props["flash-base"], "0x10000000")
        self.assertEqual(props["flash-size"], "0x2000000")
        self.assertEqual(props["psram-size"], "0x1000000")

        command = build_command(
            cfg, "qemu-system-arm", "main.elf", 12345, name="sdk-test-1"
        )
        text = " ".join(command)
        self.assertEqual(command[command.index("-name") + 1], "sdk-test-1")
        self.assertIn("-M", command)
        self.assertIn("sf32lb52x,", command[2])
        self.assertIn("-device sifli-lcd-panel,id=panel,width=390,height=450,id-reg=4", text)
        self.assertIn("-global sifli-lcd-panel.id=0x331100", text)
        self.assertIn("-device ft6146,id=touch,bus=i2c1,irqchip=gpio1,irq-pin=31,address=0x38,max-x=390,max-y=450", text)
        self.assertIn("tcp:127.0.0.1:12345,server=on,wait=off", text)
        self.assertEqual(command[-2:], ["-kernel", "main.elf"])
        self.assertEqual(command[command.index("-display") + 1], "none")

    def test_56x_dpi_gt911_has_no_panel_or_touch_device(self):
        rtconfig = """
            #define SOC_SF32LB56X 1
            #define BSP_USING_LCD 1
            #define BSP_LCDC_USING_DPI 1
            #define LCD_HOR_RES_MAX 1024
            #define LCD_VER_RES_MAX 600
            #define BSP_USING_TOUCHD 1
            #define TSC_USING_GT911 1
            #define BSP_USING_PSRAM1 1
            #define BSP_QSPI1_MEM_SIZE 8
            #define BSP_USING_PSRAM2 1
            #define BSP_QSPI2_MEM_SIZE 4
        """
        build_dir = self._build(
            "sf32lb56-lcd_n16r12n1", rtconfig, segments=[(0x14000000, 0x14000000)]
        )
        cfg = derive_board_config(build_dir, "sf32lb56-lcd_n16r12n1")
        self.assertEqual(cfg.machine, "sf32lb56x")
        self.assertEqual(cfg.display_kind, "dpi")
        self.assertEqual(cfg.display_size, (1024, 600))
        self.assertIsNone(cfg.panel)
        self.assertIsNone(cfg.touch)
        props = dict(cfg.machine_props)
        self.assertEqual(props["flash-base"], "0x14000000")
        self.assertEqual(props["flash-size"], "0x1000000")
        self.assertEqual(props["psram-size"], "0x800000")
        self.assertEqual(props["psram2-size"], "0x400000")
        self.assertNotIn("mpi1-psram", props)
        command = build_command(cfg, "qemu-system-arm", "main.elf", 9000)
        text = " ".join(command)
        self.assertNotIn("sifli-lcd-panel", text)
        self.assertNotIn("ft6146", text)
        self.assertIn("-M sf32lb56x,", text)

    def test_57x_legacy_ptab_qspi_and_epd(self):
        rtconfig_qspi = """
            #define SOC_SF32LB57X 1
            #define BSP_USING_LCD 1
            #define BSP_LCDC_USING_QADSPI 1
            #define LCD_HOR_RES_MAX 390
            #define LCD_VER_RES_MAX 450
            #define LCD_USING_TFT_CO5300 1
            #define BSP_USING_TOUCHD 1
            #define TSC_USING_FT6146 1
            #define TOUCH_DEVICE_NAME "i2c1"
            #define TOUCH_IRQ_PIN 6
            #define BSP_USING_PSRAM1 1
            #define BSP_QSPI1_MEM_SIZE 8
            #define BSP_USING_PSRAM2 1
            #define BSP_QSPI2_MEM_SIZE 4
        """
        build_dir = self._build(
            "dpi-hdk_lb57eybbn6_n16_qspi",
            rtconfig_qspi,
            segments=[(0x14020000, 0x14020000)],
        )
        cfg = derive_board_config(build_dir, "dpi-hdk_lb57eybbn6_n16_qspi")
        self.assertEqual(cfg.machine, "sf32lb57x")
        props = dict(cfg.machine_props)
        self.assertEqual(props["flash-base"], "0x14020000")
        self.assertEqual(props["flash-size"], "0x700000")
        self.assertEqual(props["psram-size"], "0x800000")
        self.assertEqual(props["psram2-size"], "0x400000")
        self.assertIsNotNone(cfg.panel)
        self.assertEqual(cfg.touch.irq_pin, 6)

        rtconfig_epd = """
            #define SOC_SF32LB57X 1
            #define BSP_USING_LCD 1
            #define BSP_LCDC_USING_DIRECT_EPD 1
            #define LCD_HOR_RES_MAX 1024
            #define LCD_VER_RES_MAX 758
            #define BSP_USING_TOUCHD 1
            #define BSP_MPI2_MODE_0 1
            #define BSP_QSPI2_MEM_SIZE 16
            #define BSP_USING_PSRAM1 1
            #define BSP_QSPI1_MEM_SIZE 16
        """
        build_dir = self._build(
            "dpi-hdk_lb57gyd7n6_epd",
            rtconfig_epd,
            segments=[(0x12020000, 0x12020000)],
        )
        epd = derive_board_config(build_dir, "dpi-hdk_lb57gyd7n6_epd")
        self.assertEqual(epd.display_kind, "epd")
        self.assertIsNone(epd.panel)
        self.assertIsNone(epd.touch)
        self.assertEqual(epd.display_size, (1024, 758))
        epd_props = dict(epd.machine_props)
        self.assertEqual(epd_props["psram-size"], "0x1000000")
        # MPI2 is NOR flash here, so PSRAM2 must be explicitly disabled even
        # though BSP_QSPI2_MEM_SIZE is set.
        self.assertEqual(epd_props["psram2-size"], "0")

    def test_52x_mpi1_nor_omits_psram_size(self):
        rtconfig = """
            #define SOC_SF32LB52X 1
            #define BSP_USING_LCD 1
            #define BSP_LCDC_USING_QADSPI 1
            #define LCD_HOR_RES_MAX 390
            #define LCD_VER_RES_MAX 450
            #define BSP_QSPI1_MEM_SIZE 8
            #define BSP_MPI1_MODE_0 1
            #define BSP_QSPI1_MODE 0
        """
        build_dir = self._build("sf32lb52-lcd_a128r16", rtconfig)
        cfg = derive_board_config(build_dir, "sf32lb52-lcd_a128r16")
        props = dict(cfg.machine_props)
        self.assertNotIn("psram-size", props)
        self.assertEqual(props["mpi1-psram"], "off")

    def test_52x_mpi1_psram_with_mpi2_nor(self):
        rtconfig = """
            #define SOC_SF32LB52X 1
            #define BSP_USING_LCD 1
            #define BSP_LCDC_USING_QADSPI 1
            #define LCD_HOR_RES_MAX 390
            #define LCD_VER_RES_MAX 450
            #define BSP_QSPI1_MEM_SIZE 8
            #define BSP_MPI1_MODE_3 1
            #define BSP_QSPI1_MODE 3
            #define BSP_USING_PSRAM1 1
            #define BSP_MPI2_MODE_0 1
            #define BSP_QSPI2_MODE 0
        """
        build_dir = self._build("sf32lb52-lcd_a128r16", rtconfig)
        cfg = derive_board_config(build_dir, "sf32lb52-lcd_a128r16")
        props = dict(cfg.machine_props)
        self.assertEqual(props["mpi1-psram"], "on")
        self.assertEqual(props["psram-size"], "0x800000")
        self.assertNotIn("psram2-size", props)

    def test_52x_without_mode_or_boot_address_is_rejected(self):
        rtconfig = """
            #define SOC_SF32LB52X 1
            #define BSP_USING_LCD 1
            #define BSP_LCDC_USING_QADSPI 1
            #define LCD_HOR_RES_MAX 390
            #define LCD_VER_RES_MAX 450
        """
        build_dir = self._build("eh-lb52xu", rtconfig)
        os.remove(os.path.join(build_dir, "main.elf"))
        with self.assertRaises(BackendError) as caught:
            derive_board_config(build_dir, "eh-lb52xu")
        self.assertIn("MPI1 boot medium", str(caught.exception))

    def test_58x_qspi_has_exec_base_and_psram2(self):
        rtconfig = """
            #define SOC_SF32LB58X 1
            #define BSP_USING_LCD 1
            #define BSP_LCDC_USING_QADSPI 1
            #define LCD_HOR_RES_MAX 390
            #define LCD_VER_RES_MAX 450
            #define LCD_USING_TFT_CO5300 1
            #define BSP_USING_TOUCHD 1
            #define TSC_USING_FT6146 1
            #define TOUCH_DEVICE_NAME "i2c4"
            #define TOUCH_IRQ_PIN 17
            #define BSP_USING_PSRAM1 1
            #define BSP_QSPI1_MEM_SIZE 16
            #define BSP_USING_PSRAM2 1
            #define BSP_QSPI2_MEM_SIZE 16
        """
        build_dir = self._build("sf32lb58-lcd_n16r32n1_qspi", rtconfig)
        cfg = derive_board_config(build_dir, "sf32lb58-lcd_n16r32n1_qspi")
        self.assertEqual(cfg.machine, "sf32lb58x")
        props = dict(cfg.machine_props)
        self.assertEqual(props["flash-base"], "0x18000000")
        self.assertEqual(props["flash-size"], "0x1000000")
        self.assertEqual(props["exec-base"], "0x60000000")
        self.assertEqual(props["psram-size"], "0x1000000")
        self.assertEqual(props["psram2-size"], "0x1000000")
        self.assertEqual(cfg.touch.bus, "i2c4")
        self.assertEqual(cfg.touch.irq_pin, 17)

    def test_machine_property_commas_are_escaped(self):
        cfg = BoardQemuConfig(
            board="b",
            machine="sf32lb52x",
            machine_props=(("ezip-tool", r"C:\Tools\my,tools\ezip.exe"),),
            display_kind="qspi",
            display_size=(390, 450),
            panel=None,
            touch=None,
        )
        command = build_command(cfg, "qemu-system-arm", "main.elf", 12345)
        self.assertIn(r"ezip-tool=C:\Tools\my,,tools\ezip.exe", command[2])

    def test_project_level_ptab_overrides_board_ptab(self):
        rtconfig = """
            #define SOC_SF32LB58X 1
            #define BSP_USING_LCD 1
            #define BSP_LCDC_USING_QADSPI 1
            #define LCD_HOR_RES_MAX 390
            #define LCD_VER_RES_MAX 450
            #define LCD_USING_TFT_CO5300 1
            #define BSP_USING_PSRAM1 1
            #define BSP_QSPI1_MEM_SIZE 16
        """
        board = "sf32lb58-lcd_n16r32n1_qspi"
        build_dir = self._build(board, rtconfig)
        board_ptab = os.path.join(
            REPOSITORY_ROOT, "customer", "boards", board, "ptab.yaml"
        )
        with open(board_ptab, encoding="utf-8") as handle:
            ptab_text = handle.read()
        old_code = (
            "  - name: hcpu_flash_code\n"
            "    type: app\n"
            "    subtype: factory\n"
            "    region: mpi4\n"
            "    offset: 0x00000000\n"
            "    size: 0x00400000\n"
            "    core: HCPU\n"
            "    exec:\n"
            "      region: psram1\n"
            "      offset: 0x00000000"
        )
        new_code = old_code.replace("offset: 0x00000000", "offset: 0x00010000", 1)
        new_code = new_code.replace("offset: 0x00000000", "offset: 0x00100000", 1)
        self.assertIn(old_code, ptab_text)
        project_ptab_dir = os.path.join(self.root, board + "_hcpu")
        os.makedirs(project_ptab_dir, exist_ok=True)
        project_ptab = os.path.join(project_ptab_dir, "ptab.yaml")
        with open(project_ptab, "w", encoding="utf-8") as handle:
            handle.write(ptab_text.replace(old_code, new_code, 1))
        cfg = derive_board_config(build_dir, board)
        props = dict(cfg.machine_props)
        self.assertEqual(props["flash-base"], "0x18010000")
        self.assertEqual(props["exec-base"], "0x60100000")

    def test_board_without_ptab_falls_back_to_elf(self):
        rtconfig = """
            #define SOC_SF32LB52X 1
            #define BSP_USING_LCD 1
            #define BSP_LCDC_USING_QADSPI 1
            #define LCD_HOR_RES_MAX 390
            #define LCD_VER_RES_MAX 450
            #define BSP_USING_PSRAM1 1
            #define BSP_QSPI1_MEM_SIZE 16
        """
        build_dir = self._build("eh-lb52xu", rtconfig)
        cfg = derive_board_config(build_dir, "eh-lb52xu")
        props = dict(cfg.machine_props)
        self.assertEqual(props["flash-base"], "0x10000000")
        self.assertEqual(props["flash-size"], "0x2000000")

    def test_52x_without_ptab_uses_vector_for_mpi1_mode(self):
        rtconfig = """
            #define SOC_SF32LB52X 1
            #define BSP_USING_LCD 1
            #define BSP_LCDC_USING_QADSPI 1
            #define LCD_HOR_RES_MAX 390
            #define LCD_VER_RES_MAX 450
            #define BSP_QSPI1_MODE 0
        """
        build_dir = self._build(
            "eh-lb52xu", rtconfig, segments=[(0x10000000, 0x10000000)]
        )
        cfg = derive_board_config(build_dir, "eh-lb52xu")
        props = dict(cfg.machine_props)
        self.assertEqual(props["mpi1-psram"], "off")
        self.assertEqual(props["flash-base"], "0x10000000")

    def test_56x_and_58x_without_psram2_disable_psram2_window(self):
        for platform_name, soc in (
            ("sf32lb56-lcd_n16r12n1", "SOC_SF32LB56X"),
            ("sf32lb58-lcd_n16r32n1_qspi", "SOC_SF32LB58X"),
        ):
            rtconfig = f"""
                #define {soc} 1
                #define BSP_USING_LCD 1
                #define BSP_LCDC_USING_DPI 1
                #define BSP_MPI2_MODE_0 1
                #define BSP_QSPI2_MEM_SIZE 16
            """
            build_dir = self._build(platform_name, rtconfig)
            cfg = derive_board_config(build_dir, platform_name)
            props = dict(cfg.machine_props)
            self.assertEqual(props.get("psram2-size"), "0", platform_name)

    def test_touch_logger_flag_follows_logging_config(self):
        base = """
            #define SOC_SF32LB52X 1
            #define BSP_USING_LCD 1
            #define BSP_LCDC_USING_QADSPI 1
            #define LCD_HOR_RES_MAX 390
            #define LCD_VER_RES_MAX 450
            #define BSP_USING_TOUCHD 1
            #define TSC_USING_FT6146 1
            #define TOUCH_DEVICE_NAME "i2c1"
            #define TOUCH_IRQ_PIN 31
        """
        build_dir = self._build("sf32lb52-lcd_a128r16", base)
        cfg = derive_board_config(build_dir, "sf32lb52-lcd_a128r16")
        self.assertIsNotNone(cfg.touch)
        self.assertFalse(cfg.touch.logger_enabled)
        info = QemuControl(None, cfg, None).info()
        self.assertIs(info["touch"]["log_ready"], False)

        build_dir = self._build(
            "sf32lb52-lcd_a128r16", base + "\n#define RT_USING_ULOG 1\n"
        )
        cfg = derive_board_config(build_dir, "sf32lb52-lcd_a128r16")
        self.assertTrue(cfg.touch.logger_enabled)
        info = QemuControl(None, cfg, None).info()
        self.assertIs(info["touch"]["log_ready"], True)

    def test_pseudo_soc_and_missing_rtconfig_are_rejected(self):
        build_dir = self._build(
            "qemu_sf32lb52x", "#define SOC_QEMU 1\n#define SOC_SF32LB52X 1\n"
        )
        with self.assertRaises(BackendError) as caught:
            derive_board_config(build_dir, "qemu_sf32lb52x")
        self.assertIn("pseudo-SoC", str(caught.exception))
        with self.assertRaises(BackendError):
            derive_board_config(os.path.join(self.root, "empty"), "sf32lb52-lcd_a128r16")


class TestQmpClient(SdkTestCase):
    def _server(self, handler):
        listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        listener.bind(("127.0.0.1", 0))
        listener.listen(1)
        port = listener.getsockname()[1]

        def run():
            try:
                conn, _addr = listener.accept()
            except OSError:
                return
            try:
                handler(conn)
            finally:
                conn.close()
                listener.close()

        thread = threading.Thread(target=run, daemon=True)
        thread.start()
        self.addCleanup(listener.close)
        return port

    def test_greeting_events_and_id_matching(self):
        def handler(conn):
            stream = conn.makefile("rw", encoding="utf-8", newline="\n")
            stream.write(json.dumps({"QMP": {"version": {}, "capabilities": []}}) + "\n")
            stream.flush()
            caps = json.loads(stream.readline())
            stream.write(json.dumps({"return": {}, "id": caps["id"]}) + "\n")
            stream.flush()
            command = json.loads(stream.readline())
            stream.write(json.dumps({"event": "STOP", "data": {}}) + "\n")
            stream.write(json.dumps({"return": {"width": 390}, "id": command["id"]}) + "\n")
            stream.flush()

        port = self._server(handler)
        client = QmpClient.connect("127.0.0.1", port, timeout=5.0)
        self.addCleanup(client.close)
        self.assertEqual(client.execute("query-test"), {"width": 390})

    def test_error_reply_raises(self):
        def handler(conn):
            stream = conn.makefile("rw", encoding="utf-8", newline="\n")
            stream.write(json.dumps({"QMP": {"version": {}, "capabilities": []}}) + "\n")
            stream.flush()
            caps = json.loads(stream.readline())
            stream.write(json.dumps({"return": {}, "id": caps["id"]}) + "\n")
            stream.flush()
            command = json.loads(stream.readline())
            stream.write(
                json.dumps(
                    {"error": {"class": "GenericError", "desc": "boom"}, "id": command["id"]}
                )
                + "\n"
            )
            stream.flush()

        port = self._server(handler)
        client = QmpClient.connect("127.0.0.1", port, timeout=5.0)
        self.addCleanup(client.close)
        with self.assertRaises(BackendError) as caught:
            client.execute("bad")
        self.assertIn("boom", str(caught.exception))

    def test_connect_verifies_process_name(self):
        def make_handler(reply_name):
            def handler(conn):
                stream = conn.makefile("rw", encoding="utf-8", newline="\n")
                stream.write(
                    json.dumps({"QMP": {"version": {}, "capabilities": []}}) + "\n"
                )
                stream.flush()
                caps = json.loads(stream.readline())
                stream.write(json.dumps({"return": {}, "id": caps["id"]}) + "\n")
                stream.flush()
                command = json.loads(stream.readline())
                self.assertEqual(command["execute"], "query-name")
                stream.write(
                    json.dumps(
                        {"return": {"name": reply_name}, "id": command["id"]}
                    )
                    + "\n"
                )
                stream.flush()
            return handler

        port = self._server(make_handler("sdk-test-mine"))
        client = QmpClient.connect(
            "127.0.0.1", port, timeout=5.0, expected_name="sdk-test-mine"
        )
        client.close()
        port = self._server(make_handler("sdk-test-other"))
        with self.assertRaises(BackendError) as caught:
            QmpClient.connect(
                "127.0.0.1", port, timeout=5.0, expected_name="sdk-test-mine"
            )
        self.assertIn("does not belong", str(caught.exception))

    def test_read_timeout_invalidates_connection(self):
        release = threading.Event()

        def handler(conn):
            stream = conn.makefile("rw", encoding="utf-8", newline="\n")
            stream.write(json.dumps({"QMP": {"version": {}, "capabilities": []}}) + "\n")
            stream.flush()
            caps = json.loads(stream.readline())
            stream.write(json.dumps({"return": {}, "id": caps["id"]}) + "\n")
            stream.flush()
            stream.readline()
            release.wait(2.0)

        port = self._server(handler)
        client = QmpClient.connect("127.0.0.1", port, timeout=5.0)
        self.addCleanup(release.set)
        self.addCleanup(client.close)
        with self.assertRaises(BackendError) as caught:
            client._read_message(timeout=0.05)
        self.assertIn("read failed", str(caught.exception))
        with self.assertRaises(BackendError) as second:
            client.execute("query-test")
        self.assertIn("closed", str(second.exception))


class FakeConsole:
    def __init__(self) -> None:
        self.buffer = ""
        self.written = []
        self._condition = threading.Condition()

    def read_from(self, cursor, timeout):
        with self._condition:
            data = self.buffer[int(cursor):]
            return data, int(cursor) + len(data)

    def write(self, data):
        self.written.append(data)
        with self._condition:
            self.buffer += data
            self._condition.notify_all()


class FakeControl:
    def __init__(self) -> None:
        self.touch_calls = []
        self.resets = 0
        self.info_payload = {
            "board": "sf32lb52-lcd_a128r16",
            "machine": "sf32lb52x",
            "display": {"available": True, "width": 2, "height": 2, "kind": "qspi"},
            "touch": {"available": True, "max_x": 390, "max_y": 450},
        }
        self.ppm = b"P6\n2 2\n255\n" + bytes(
            [
                255, 0, 0,
                0, 255, 0,
                0, 0, 255,
                255, 255, 255,
            ]
        )

    def info(self):
        return self.info_payload

    def screendump(self):
        return self.ppm

    def touch_set(self, x, y, down):
        self.touch_calls.append((int(x), int(y), bool(down)))

    def reset(self):
        self.resets += 1


class TestHostSessionAndSimulator(SdkTestCase):
    def setUp(self):
        super().setUp()
        self.console = FakeConsole()
        self.control = FakeControl()
        self.server = HostSessionServer(self.console, self.control).start()
        self.addCleanup(self.server.close)
        self.client = HostSessionClient(self.server.url)
        self._out = os.environ.get("SIFLI_TEST_OUT_DIR")
        os.environ["SIFLI_TEST_OUT_DIR"] = self.mkdir("out")
        self.addCleanup(self._restore_out)

    def _restore_out(self):
        if self._out is None:
            os.environ.pop("SIFLI_TEST_OUT_DIR", None)
        else:
            os.environ["SIFLI_TEST_OUT_DIR"] = self._out

    def test_host_session_serializes_console_writes(self):
        events = []
        original = self.console.write

        def slow_write(data):
            events.append(("start", data))
            time.sleep(0.05)
            original(data)
            events.append(("end", data))

        self.console.write = slow_write
        errors = []

        def send(text):
            try:
                self.client.console_write("local", text)
            except Exception as exc:  # noqa: BLE001
                errors.append(exc)

        threads = [
            threading.Thread(target=send, args=("one",)),
            threading.Thread(target=send, args=("two",)),
        ]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join(timeout=5.0)
        self.assertEqual(errors, [])
        self.assertEqual(len(events), 4)
        self.assertEqual([kind for kind, _ in events], ["start", "end", "start", "end"])
        self.assertEqual(events[0][1], events[1][1])
        self.assertEqual(events[2][1], events[3][1])

    def test_console_cursor_and_write_roundtrip(self):
        console = self.client.console_for("local")
        console.write("abc")
        self.assertEqual(console.read(), "abc")
        self.assertEqual(console.cursor, 3)
        self.assertEqual(console.read(), "")
        self.assertEqual(console.read_from(0, 0.0), ("abc", 3))
        console.skip_to_end()
        self.assertEqual(console.cursor, 3)

    def test_display_screenshot_and_save(self):
        display = Display(self.client)
        self.assertEqual(display.size, (2, 2))
        image = display.screenshot(save_as="frame.png")
        self.assertEqual(image.size, (2, 2))
        self.assertEqual(image.getpixel((0, 0)), (255, 0, 0))
        path = os.path.join(os.environ["SIFLI_TEST_OUT_DIR"], "frame.png")
        self.assertTrue(os.path.isfile(path))
        self.assertFalse(is_blank_or_solid(image))

    def test_touch_injection_and_readiness(self):
        touch = Touch(self.client)
        self.assertTrue(touch.available)
        self.assertEqual(touch.size, (390, 450))
        self.console.buffer = "boot\nE/drv.ft6146 tp_init: ft6146 id_L=56\n"
        touch.wait_ready(timeout=1.0)
        touch.tap(120, 200, hold_ms=1)
        self.assertEqual(
            self.control.touch_calls,
            [(120, 200, True), (120, 200, False)],
        )
        touch.swipe(0, 0, 10, 10, duration_ms=2, steps=2)
        self.assertEqual(self.control.touch_calls[-1], (10, 10, False))

    def test_touch_rejects_invalid_swipe_before_pressing(self):
        touch = Touch(self.client)
        with self.assertRaises(ValueError):
            touch.swipe(10, 10, -10, 10, duration_ms=1, steps=2)
        self.assertEqual(self.control.touch_calls, [])

    def test_touch_down_failure_attempts_release(self):
        class _LostAckClient:
            def __init__(self):
                self.calls = []

            def info(self, timeout=None):
                return {"touch": {"available": True}}

            def touch_set(self, x, y, down):
                self.calls.append((x, y, down))
                if down:
                    raise SimulatorError("timed out")

        client = _LostAckClient()
        touch = Touch(client)
        with self.assertRaises(SimulatorError):
            touch.down(10, 20)
        self.assertEqual(client.calls, [(10, 20, True), (10, 20, False)])

        client.calls.clear()
        with self.assertRaises(SimulatorError):
            touch.swipe(10, 20, 30, 40, duration_ms=1, steps=2)
        self.assertEqual(client.calls[:2], [(10, 20, True), (10, 20, False)])

    def test_touch_swipe_failure_still_releases_last_valid_point(self):
        touch = Touch(self.client)
        original = self.client.touch_set

        def failing_touch_set(x, y, down):
            if down and x == 20:
                raise SimulatorError("touch failed")
            return original(x, y, down)

        self.client.touch_set = failing_touch_set
        with self.assertRaises(SimulatorError):
            touch.swipe(10, 10, 20, 10, duration_ms=2, steps=2)
        self.assertEqual(self.control.touch_calls[-1], (15, 10, False))

    def test_reset_goes_through_control(self):
        self.client.reset("local")
        self.assertEqual(self.control.resets, 1)

    def test_unavailable_display_is_reported(self):
        self.control.info_payload["display"]["available"] = False
        display = Display(self.client)
        with self.assertRaises(SimulatorError):
            _ = display.size

    def test_decode_ppm_comments_and_truncation(self):
        data = b"P6\n# comment\n1 1\n255\n" + bytes([1, 2, 3])
        self.assertEqual(decode_ppm(data), (1, 1, bytes([1, 2, 3])))
        with self.assertRaises(ValueError):
            decode_ppm(b"P6\n1 1\n255\n" + bytes([1, 2]))

    def test_decode_ppm_accepts_4byte_padded_rows(self):
        # 2x2 RGB: row bytes 6 -> padded stride 8 (2 padding bytes per row).
        row0 = bytes([1, 2, 3, 4, 5, 6])
        row1 = bytes([7, 8, 9, 10, 11, 12])
        padded = row0 + b"\x00\x00" + row1 + b"\x00\x00"
        width, height, rgb = decode_ppm(b"P6\n2 2\n255\n" + padded)
        self.assertEqual((width, height), (2, 2))
        self.assertEqual(rgb, row0 + row1)

    def test_decode_ppm_accepts_vt_and_ff_header_whitespace(self):
        data = b"P6\v2\f1\r\n255\v" + bytes([1, 2, 3, 4, 5, 6])
        self.assertEqual(decode_ppm(data), (2, 1, bytes([1, 2, 3, 4, 5, 6])))

    def test_decode_ppm_crlf_header_starts_raster_after_lf(self):
        pixels = bytes([1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12])
        data = b"P6\r\n2 2\r\n255\r\n" + pixels
        self.assertEqual(decode_ppm(data), (2, 2, pixels))

    def test_decode_ppm_accepts_comment_immediately_after_number(self):
        pixels = bytes([1, 2, 3])
        data = b"P6\n1# width\n1\n255\n" + pixels
        self.assertEqual(decode_ppm(data), (1, 1, pixels))

    def test_decode_ppm_single_cr_separator_before_lf_pixel(self):
        pixels = bytes([10, 20, 30])
        data = b"P6\n1 1\n255\r" + pixels
        self.assertEqual(decode_ppm(data), (1, 1, pixels))

    def test_decode_ppm_prefers_compact_crlf_when_padding_also_fits(self):
        data = b"P6\n1 1\n255\r" + bytes([0x0A, 0x20, 0x30, 0x00])
        self.assertEqual(decode_ppm(data), (1, 1, bytes([0x20, 0x30, 0x00])))

    def test_decode_ppm_single_row_crlf_compact(self):
        pixels = bytes([1, 2, 3])
        data = b"P6\r\n1 1\r\n255\r\n" + pixels
        self.assertEqual(decode_ppm(data), (1, 1, pixels))

    def test_decode_ppm_requires_whitespace_after_maxval(self):
        for data in (b"P6\n1 1\n255#xx", b"P6\n1 1\n255"):
            with self.assertRaises(ValueError) as caught:
                decode_ppm(data)
            self.assertIn("whitespace after maxval", str(caught.exception))

    def test_local_console_rejects_unknown_stream(self):
        console = self.client.console_for("local")
        with self.assertRaises(SimulatorError):
            console.for_stream("lcpu")

    def test_touch_wait_ready_honours_timeout(self):
        original = self.console.read_from

        def slow_read(cursor, timeout):
            threading.Event().wait(0.3)
            return original(cursor, timeout)

        self.console.read_from = slow_read
        self.console.buffer = ""
        touch = Touch(self.client)
        started = time.monotonic()
        with self.assertRaises(AssertionError) as caught:
            touch.wait_ready(timeout=0.05)
        self.assertLess(time.monotonic() - started, 1.0)
        self.assertIn("did not initialise", str(caught.exception))

    def test_touch_wait_ready_reports_disabled_logging(self):
        self.control.info_payload["touch"]["log_ready"] = False
        touch = Touch(self.client)
        with self.assertRaises(AssertionError) as caught:
            touch.wait_ready(timeout=0.5)
        self.assertIn("compiles out logs", str(caught.exception))

    def test_touch_wait_ready_ignores_logs_before_reset(self):
        self.console.buffer = "E/drv.ft6146 tp_init: ft6146 id_L=56\n"
        touch = Touch(self.client)
        touch.wait_ready(timeout=0.5)
        self.client.reset("local")
        with self.assertRaises(AssertionError):
            touch.wait_ready(timeout=0.05)
        self.console.buffer += "E/drv.ft6146 tp_init: ft6146 id_L=56\n"
        touch.wait_ready(timeout=0.5)

    def test_reset_boundary_drains_output_while_guest_is_paused(self):
        class _DrainingConsole(FakeConsole):
            pending = False
            drained = False

            def read_from(self, cursor, timeout):
                if self.pending and not self.drained:
                    self.drained = True
                    self.buffer += "E/drv.ft6146 tp_init: ft6146 id_L=56\n"
                return super().read_from(cursor, timeout)

        draining = _DrainingConsole()
        draining.buffer = "boot before reset\n"

        class _HeldControl(FakeControl):
            @contextlib.contextmanager
            def reset_held(self):
                self.resets += 1
                draining.pending = True
                yield

        control = _HeldControl()
        server = HostSessionServer(draining, control).start()
        self.addCleanup(server.close)
        client = HostSessionClient(server.url)
        touch = Touch(client)
        result = client.reset("local")
        self.assertEqual(control.resets, 1)
        expected_cursor = len(
            "boot before reset\n"
            "E/drv.ft6146 tp_init: ft6146 id_L=56\n"
        )
        self.assertEqual(result["reset_cursor"], expected_cursor)
        with self.assertRaises(AssertionError):
            touch.wait_ready(timeout=0.05)
        draining.buffer += "E/drv.ft6146 tp_init: ft6146 id_L=56\n"
        touch.wait_ready(timeout=0.5)

    def test_dut_reset_uses_server_reset_cursor(self):
        console = FakeConsole()
        console.buffer = "boot before reset\n"

        class _HeldControl(FakeControl):
            @contextlib.contextmanager
            def reset_held(self):
                self.resets += 1
                console.buffer += "E/drv.ft6146 tp_init: ft6146 id_L=56\n"
                yield

        control = _HeldControl()
        server = HostSessionServer(console, control).start()
        self.addCleanup(server.close)
        client = HostSessionClient(server.url)
        local = client.console_for("local")
        dut = Dut(console=local, client=client, testbed_id="local")
        dut.reset()
        self.assertEqual(local.cursor, len(console.buffer))
        with self.assertRaises(AssertionError):
            dut.expect("ft6146", timeout=0.05)
        console.buffer += "E/drv.ft6146 tp_init: ft6146 id_L=56\n"
        dut.expect("ft6146", timeout=0.5)

    def test_reset_held_stops_resets_and_resumes_in_order(self):
        class _RecordingQmp:
            def __init__(self):
                self.commands = []

            def execute(self, command, **arguments):
                self.commands.append(command)
                return {}

        qmp = _RecordingQmp()
        cfg = BoardQemuConfig(
            board="b",
            machine="sf32lb52x",
            machine_props=(),
            display_kind="qspi",
            display_size=(2, 2),
            panel=None,
            touch=None,
        )
        control = QemuControl(qmp, cfg, None)
        control.reset()
        self.assertEqual(qmp.commands, ["stop", "system_reset", "cont"])

    def test_reset_held_preserves_body_error_when_resume_fails(self):
        class _FailingContQmp:
            def __init__(self):
                self.commands = []

            def execute(self, command, **arguments):
                self.commands.append(command)
                if command == "cont":
                    raise BackendError("QMP closed")
                return {}

        qmp = _FailingContQmp()
        cfg = BoardQemuConfig(
            board="b",
            machine="sf32lb52x",
            machine_props=(),
            display_kind="qspi",
            display_size=(2, 2),
            panel=None,
            touch=None,
        )
        control = QemuControl(qmp, cfg, None)
        with self.assertRaisesRegex(ValueError, "body failed"):
            with control.reset_held():
                raise ValueError("body failed")
        self.assertEqual(qmp.commands, ["stop", "system_reset", "cont"])

    def test_reset_holds_touch_lock_during_system_reset(self):
        class _LockCheckingQmp:
            def __init__(self):
                self.locked_at_reset = None

            def execute(self, command, **arguments):
                if command == "system_reset":
                    self.locked_at_reset = control._touch_lock.locked()

        qmp = _LockCheckingQmp()
        cfg = BoardQemuConfig(
            board="b",
            machine="sf32lb52x",
            machine_props=(),
            display_kind="qspi",
            display_size=(2, 2),
            panel=None,
            touch=None,
        )
        control = QemuControl(qmp, cfg, None)
        control.reset()
        self.assertTrue(qmp.locked_at_reset)

    def test_open_cleans_up_when_console_ready_fails(self):
        rtconfig = """
            #define SOC_SF32LB52X 1
            #define BSP_USING_LCD 1
            #define BSP_LCDC_USING_QADSPI 1
            #define LCD_HOR_RES_MAX 390
            #define LCD_VER_RES_MAX 450
            #define LCD_USING_TFT_CO5300 1
            #define BSP_USING_PSRAM1 1
            #define BSP_QSPI1_MEM_SIZE 16
        """
        build_dir = os.path.join(
            self.root, "build_sf32lb52-lcd_a128r16_hcpu"
        )
        os.makedirs(build_dir, exist_ok=True)
        with open(
            os.path.join(build_dir, "rtconfig.h"), "w", encoding="utf-8"
        ) as handle:
            handle.write(rtconfig)
        write_elf(
            os.path.join(build_dir, "main.elf"), [(0x10000000, 0x10000000)]
        )
        process = mock.MagicMock()
        process.poll.return_value = None
        process.wait.return_value = 0
        process.stdin = None
        process.stdout = None
        console = mock.MagicMock()
        console.transcript = ""
        qmp = mock.MagicMock()
        server = mock.MagicMock()
        server.start.return_value = server
        instance = TestInstance(
            id="case/test",
            testsuite_root=self.root,
            testcase_dir=self.root,
            tests_key="test",
        )
        with mock.patch(
            "sdk_test.backends.qemu_system.find_qemu", return_value="qemu"
        ), mock.patch(
            "sdk_test.backends.qemu_system._ensure_machine_supported"
        ), mock.patch(
            "sdk_test.backends.qemu_system.subprocess.Popen", return_value=process
        ), mock.patch(
            "sdk_test.backends.qemu_system.QemuConsole", return_value=console
        ), mock.patch(
            "sdk_test.backends.qemu_system.QmpClient.connect", return_value=qmp
        ), mock.patch(
            "sdk_test.backends.qemu_system.HostSessionServer", return_value=server
        ), mock.patch(
            "sdk_test.backends.qemu_system.wait_until_ready",
            side_effect=BackendError("qemu exited"),
        ):
            with self.assertRaises(BackendError):
                QemuSystemBackend().open(
                    instance, "sf32lb52-lcd_a128r16", build_dir=build_dir
                )
        server.close.assert_called_once()
        qmp.close.assert_called_once()
        console.stop.assert_called_once()
        process.terminate.assert_called_once()

    def test_open_retries_when_qmp_port_is_stolen(self):
        rtconfig = """
            #define SOC_SF32LB52X 1
            #define BSP_USING_LCD 1
            #define BSP_LCDC_USING_QADSPI 1
            #define LCD_HOR_RES_MAX 390
            #define LCD_VER_RES_MAX 450
            #define LCD_USING_TFT_CO5300 1
            #define BSP_USING_PSRAM1 1
            #define BSP_QSPI1_MEM_SIZE 16
        """
        build_dir = os.path.join(self.root, "build_sf32lb52-lcd_a128r16_hcpu")
        os.makedirs(build_dir, exist_ok=True)
        with open(
            os.path.join(build_dir, "rtconfig.h"), "w", encoding="utf-8"
        ) as handle:
            handle.write(rtconfig)
        write_elf(
            os.path.join(build_dir, "main.elf"), [(0x10000000, 0x10000000)]
        )
        processes = []
        for _ in range(2):
            process = mock.MagicMock()
            process.poll.return_value = None
            process.wait.return_value = 0
            process.stdin = None
            process.stdout = None
            processes.append(process)
        consoles = []
        for _ in range(2):
            console = mock.MagicMock()
            console.transcript = ""
            consoles.append(console)
        qmp = mock.MagicMock()
        server = mock.MagicMock()
        server.start.return_value = server
        instance = TestInstance(
            id="case/test",
            testsuite_root=self.root,
            testcase_dir=self.root,
            tests_key="test",
        )
        with mock.patch(
            "sdk_test.backends.qemu_system.find_qemu", return_value="qemu"
        ), mock.patch(
            "sdk_test.backends.qemu_system._ensure_machine_supported"
        ), mock.patch(
            "sdk_test.backends.qemu_system.subprocess.Popen",
            side_effect=processes,
        ) as popen, mock.patch(
            "sdk_test.backends.qemu_system.QemuConsole", side_effect=consoles
        ), mock.patch(
            "sdk_test.backends.qemu_system.QmpClient.connect",
            side_effect=[
                BackendError("QMP connection does not belong to 'sdk-test'"),
                qmp,
            ],
        ) as connect, mock.patch(
            "sdk_test.backends.qemu_system.HostSessionServer", return_value=server
        ), mock.patch(
            "sdk_test.backends.qemu_system.wait_until_ready"
        ):
            sess = QemuSystemBackend().open(
                instance, "sf32lb52-lcd_a128r16", build_dir=build_dir
            )
            self.addCleanup(sess.close)
        self.assertEqual(popen.call_count, 2)
        self.assertEqual(connect.call_count, 2)
        consoles[0].stop.assert_called_once()
        processes[0].terminate.assert_called_once()
        consoles[1].stop.assert_not_called()

    def test_open_retries_when_qemu_fails_to_bind_port(self):
        rtconfig = """
            #define SOC_SF32LB52X 1
            #define BSP_USING_LCD 1
            #define BSP_LCDC_USING_QADSPI 1
            #define LCD_HOR_RES_MAX 390
            #define LCD_VER_RES_MAX 450
            #define LCD_USING_TFT_CO5300 1
            #define BSP_USING_PSRAM1 1
            #define BSP_QSPI1_MEM_SIZE 16
        """
        build_dir = os.path.join(self.root, "build_sf32lb52-lcd_a128r16_hcpu")
        os.makedirs(build_dir, exist_ok=True)
        with open(
            os.path.join(build_dir, "rtconfig.h"), "w", encoding="utf-8"
        ) as handle:
            handle.write(rtconfig)
        write_elf(
            os.path.join(build_dir, "main.elf"), [(0x10000000, 0x10000000)]
        )
        first = mock.MagicMock()
        first.poll.return_value = 1
        first.wait.return_value = 0
        first.stdin = None
        first.stdout = None
        second = mock.MagicMock()
        second.poll.return_value = None
        second.wait.return_value = 0
        second.stdin = None
        second.stdout = None
        first_console = mock.MagicMock()
        first_console.transcript = "Failed to find an available port: Unknown error\n"
        second_console = mock.MagicMock()
        second_console.transcript = ""
        qmp = mock.MagicMock()
        server = mock.MagicMock()
        server.start.return_value = server
        instance = TestInstance(
            id="case/test",
            testsuite_root=self.root,
            testcase_dir=self.root,
            tests_key="test",
        )
        with mock.patch(
            "sdk_test.backends.qemu_system.find_qemu", return_value="qemu"
        ), mock.patch(
            "sdk_test.backends.qemu_system._ensure_machine_supported"
        ), mock.patch(
            "sdk_test.backends.qemu_system.subprocess.Popen",
            side_effect=[first, second],
        ) as popen, mock.patch(
            "sdk_test.backends.qemu_system.QemuConsole",
            side_effect=[first_console, second_console],
        ), mock.patch(
            "sdk_test.backends.qemu_system.QmpClient.connect",
            side_effect=[
                BackendError("QEMU exited with code 1 before exposing QMP"),
                qmp,
            ],
        ) as connect, mock.patch(
            "sdk_test.backends.qemu_system.HostSessionServer", return_value=server
        ), mock.patch(
            "sdk_test.backends.qemu_system.wait_until_ready"
        ):
            sess = QemuSystemBackend().open(
                instance, "sf32lb52-lcd_a128r16", build_dir=build_dir
            )
            self.addCleanup(sess.close)
        self.assertEqual(popen.call_count, 2)
        self.assertEqual(connect.call_count, 2)
        first_console.stop.assert_called_once()
        second_console.stop.assert_not_called()

    def test_open_does_not_retry_when_qmp_fails_with_live_process(self):
        rtconfig = """
            #define SOC_SF32LB52X 1
            #define BSP_USING_LCD 1
            #define BSP_LCDC_USING_QADSPI 1
            #define LCD_HOR_RES_MAX 390
            #define LCD_VER_RES_MAX 450
            #define LCD_USING_TFT_CO5300 1
            #define BSP_USING_PSRAM1 1
            #define BSP_QSPI1_MEM_SIZE 16
        """
        build_dir = os.path.join(self.root, "build_sf32lb52-lcd_a128r16_hcpu")
        os.makedirs(build_dir, exist_ok=True)
        with open(
            os.path.join(build_dir, "rtconfig.h"), "w", encoding="utf-8"
        ) as handle:
            handle.write(rtconfig)
        write_elf(
            os.path.join(build_dir, "main.elf"), [(0x10000000, 0x10000000)]
        )
        process = mock.MagicMock()
        process.poll.return_value = None
        process.wait.return_value = 0
        process.stdin = None
        process.stdout = None
        console = mock.MagicMock()
        console.transcript = "booting\n"
        instance = TestInstance(
            id="case/test",
            testsuite_root=self.root,
            testcase_dir=self.root,
            tests_key="test",
        )
        with mock.patch(
            "sdk_test.backends.qemu_system.find_qemu", return_value="qemu"
        ), mock.patch(
            "sdk_test.backends.qemu_system._ensure_machine_supported"
        ), mock.patch(
            "sdk_test.backends.qemu_system.subprocess.Popen",
            return_value=process,
        ) as popen, mock.patch(
            "sdk_test.backends.qemu_system.QemuConsole", return_value=console
        ), mock.patch(
            "sdk_test.backends.qemu_system.QmpClient.connect",
            side_effect=BackendError("QMP read failed: timed out"),
        ) as connect:
            with self.assertRaises(BackendError) as caught:
                QemuSystemBackend().open(
                    instance, "sf32lb52-lcd_a128r16", build_dir=build_dir
                )
        self.assertIn("timed out", str(caught.exception))
        self.assertEqual(popen.call_count, 1)
        self.assertEqual(connect.call_count, 1)
        console.stop.assert_called_once()
        process.terminate.assert_called_once()

    def test_ui_wait_stable_handles_resolution_change(self):
        class _ResizingDisplay:
            size = (4, 4)

            def __init__(self):
                self.calls = 0

            def screenshot(self, *, save_as=None, timeout=None):
                self.calls += 1
                side = 2 if self.calls == 1 else 4
                return RgbImage(side, side, bytes([1, 2, 3] * (side * side)))

        img = QemuUi(_ResizingDisplay(), None).wait_stable(
            timeout=1.0, interval=0.01
        )
        self.assertEqual(img.size, (4, 4))

    def test_screendump_honours_caller_timeout(self):
        original = self.control.screendump

        def slow_screendump():
            threading.Event().wait(0.3)
            return original()

        self.control.screendump = slow_screendump
        with self.assertRaises(SimulatorError):
            self.client.screendump(timeout=0.05)

    def test_ui_wait_stable_timeout_raises_and_saves_last_frame(self):
        class _AnimatedDisplay:
            size = (2, 2)

            def __init__(self):
                self.calls = 0

            def screenshot(self, *, save_as=None, timeout=None):
                self.calls += 1
                value = self.calls % 256
                return RgbImage(2, 2, bytes([value, 0, 0] * 4))

        ui = QemuUi(_AnimatedDisplay(), None)
        with self.assertRaises(AssertionError) as caught:
            ui.wait_stable(timeout=0.05, interval=0.01, save_as="never.png")
        last = os.path.join(os.environ["SIFLI_TEST_OUT_DIR"], "never.last.png")
        self.assertIn("did not settle", str(caught.exception))
        self.assertIn(last, str(caught.exception))
        self.assertTrue(os.path.isfile(last))

    def test_ui_wait_stable_screenshot_timeout_saves_last_frame(self):
        class _TimeoutAfterFirst:
            def __init__(self):
                self.calls = 0

            def screenshot(self, *, save_as=None, timeout=None):
                self.calls += 1
                if self.calls == 1:
                    return RgbImage(2, 2, bytes([1, 2, 3] * 4))
                time.sleep(0.06)
                raise SimulatorError("GET /sim/screendump failed: timed out")

        ui = QemuUi(_TimeoutAfterFirst(), None)
        with self.assertRaises(AssertionError) as caught:
            ui.wait_stable(timeout=0.05, interval=0.01, save_as="stable_timeout.png")
        last = os.path.join(
            os.environ["SIFLI_TEST_OUT_DIR"], "stable_timeout.last.png"
        )
        self.assertIn("screen did not settle", str(caught.exception))
        self.assertIn(last, str(caught.exception))
        self.assertTrue(os.path.isfile(last))
        self.assertIsInstance(caught.exception.__cause__, SimulatorError)

    def test_ui_wait_for_screenshot_timeout_saves_last_frame(self):
        class _TimeoutAfterFirst:
            def __init__(self):
                self.calls = 0

            def screenshot(self, *, save_as=None, timeout=None):
                self.calls += 1
                if self.calls == 1:
                    return RgbImage(2, 2, bytes([1, 2, 3] * 4))
                time.sleep(0.06)
                raise SimulatorError("GET /sim/screendump failed: timed out")

        ui = QemuUi(_TimeoutAfterFirst(), None)
        with self.assertRaises(AssertionError) as caught:
            ui.wait_for(
                lambda _img: False,
                timeout=0.05,
                interval=0.01,
                save_as="wait_timeout.png",
            )
        last = os.path.join(os.environ["SIFLI_TEST_OUT_DIR"], "wait_timeout.last.png")
        self.assertIn("UI condition was not met", str(caught.exception))
        self.assertIn(last, str(caught.exception))
        self.assertTrue(os.path.isfile(last))
        self.assertIsInstance(caught.exception.__cause__, SimulatorError)

    def test_firmware_ui_screenshot_uses_strict_timeout(self):
        calls = []

        class _Lvgl:
            def snapshot(self, *, timeout=None, strict_timeout=False):
                calls.append((timeout, strict_timeout))
                return RgbImage(2, 2, bytes([1, 2, 3] * 4))

        ui = FirmwareUi(mock.MagicMock())
        ui._lvgl = _Lvgl()
        ui.screenshot(timeout=0.5)
        self.assertEqual(calls, [(0.5, True)])

    def test_ui_wait_for_propagates_non_timeout_screenshot_error(self):
        class _BrokenAfterFirst:
            def __init__(self):
                self.calls = 0

            def screenshot(self, *, save_as=None, timeout=None):
                self.calls += 1
                if self.calls == 1:
                    return RgbImage(2, 2, bytes([1, 2, 3] * 4))
                raise SimulatorError("GET /sim/screendump failed: connection refused")

        ui = QemuUi(_BrokenAfterFirst(), None)
        with self.assertRaises(SimulatorError):
            ui.wait_for(lambda _img: False, timeout=1.0, interval=0.01)

    def test_screendump_uses_absolute_path_for_relative_out_dir(self):
        class _FakeQmp:
            def __init__(self):
                self.filenames = []
                self.commands = []

            def execute(self, command, **arguments):
                self.commands.append(command)
                filename = arguments["filename"]
                self.filenames.append(filename)
                with open(filename, "wb") as handle:
                    handle.write(b"P6\n2 2\n255\n" + bytes(12))

        original_cwd = os.getcwd()
        self.addCleanup(os.chdir, original_cwd)
        os.chdir(self.root)
        qmp = _FakeQmp()
        cfg = BoardQemuConfig(
            board="b",
            machine="sf32lb52x",
            machine_props=(),
            display_kind="qspi",
            display_size=(2, 2),
            panel=None,
            touch=None,
        )
        control = QemuControl(qmp, cfg, "relative-out")
        self.assertEqual(len(control.screendump()), len(b"P6\n2 2\n255\n") + 12)
        self.assertEqual(len(qmp.filenames), 1)
        self.assertEqual(qmp.commands, ["screendump"])
        self.assertTrue(os.path.isabs(qmp.filenames[0]))

    def test_display_wait_for_timeout_saves_last_frame(self):
        display = Display(self.client)
        with self.assertRaises(AssertionError) as caught:
            display.wait_for(lambda _img: False, timeout=0.05, interval=0.01,
                             save_as="never.png")
        last = os.path.join(os.environ["SIFLI_TEST_OUT_DIR"], "never.last.png")
        self.assertIn(last, str(caught.exception))
        self.assertTrue(os.path.isfile(last))

    def test_display_wait_for_screenshot_timeout_saves_last_frame(self):
        display = Display(self.client)
        calls = {"n": 0}

        def screenshot(*, save_as=None, timeout=None):
            calls["n"] += 1
            if calls["n"] == 1:
                return RgbImage(2, 2, bytes([1, 2, 3] * 4))
            time.sleep(0.06)
            raise SimulatorError("GET /sim/screendump failed: timed out")

        display.screenshot = screenshot
        with self.assertRaises(AssertionError) as caught:
            display.wait_for(
                lambda _img: False,
                timeout=0.05,
                interval=0.01,
                save_as="display_timeout.png",
            )
        last = os.path.join(
            os.environ["SIFLI_TEST_OUT_DIR"], "display_timeout.last.png"
        )
        self.assertIn("display condition was not met", str(caught.exception))
        self.assertIn(last, str(caught.exception))
        self.assertTrue(os.path.isfile(last))
        self.assertIsInstance(caught.exception.__cause__, SimulatorError)

    def test_ui_fixture_selects_qemu_and_swipes(self):
        previous = os.environ.get(ENV_HOST_URL)
        os.environ[ENV_HOST_URL] = self.server.url
        self.addCleanup(
            lambda: os.environ.pop(ENV_HOST_URL, None)
            if previous is None
            else os.environ.__setitem__(ENV_HOST_URL, previous)
        )
        previous_ui = os.environ.pop("SIFLI_TEST_UI", None)
        self.addCleanup(
            lambda: os.environ.__setitem__("SIFLI_TEST_UI", previous_ui)
            if previous_ui is not None
            else None
        )
        ui = open_ui(object())
        self.assertIsInstance(ui, QemuUi)
        self.assertEqual(ui.size, (2, 2))
        self.console.buffer = "E/drv.ft6146 tp_init: ft6146 id_L=0\n"
        ui.wait_ready(timeout=1.0)
        ui.tap(5, 6, duration_ms=1)
        ui.swipe(0, 0, 4, 4, duration_ms=2, steps=2)
        self.assertIn((5, 6, True), self.control.touch_calls)
        self.assertEqual(self.control.touch_calls[-1], (4, 4, False))

    def test_ui_wait_ready_waits_for_panel_size(self):
        class _ChangingDisplay:
            size = (4, 4)

            def __init__(self):
                self.calls = 0

            def screenshot(self, *, save_as=None, timeout=None):
                self.calls += 1
                side = 2 if self.calls < 3 else 4
                return RgbImage(side, side, bytes(side * side * 3))

        display = _ChangingDisplay()
        QemuUi(display, None).wait_ready(timeout=1.0)
        self.assertEqual(display.calls, 3)

        class _WrongSizeDisplay(_ChangingDisplay):
            def screenshot(self, *, save_as=None, timeout=None):
                self.calls += 1
                return RgbImage(2, 2, bytes(2 * 2 * 3))

        wrong = _WrongSizeDisplay()
        with self.assertRaises(AssertionError) as caught:
            QemuUi(wrong, None).wait_ready(timeout=0.05)
        self.assertIn("last frame (2, 2)", str(caught.exception))

    def test_ui_wait_ready_passes_budget_to_display_metadata(self):
        class _SlowMetadataDisplay:
            size = (4, 4)

            def __init__(self):
                self.timeouts = []

            def get_size(self, timeout=None):
                self.timeouts.append(timeout)
                return (4, 4)

            def screenshot(self, *, save_as=None, timeout=None):
                return RgbImage(4, 4, bytes(4 * 4 * 3))

        display = _SlowMetadataDisplay()
        QemuUi(display, None).wait_ready(timeout=0.5)
        self.assertEqual(len(display.timeouts), 1)
        self.assertIsNotNone(display.timeouts[0])
        self.assertLessEqual(display.timeouts[0], 0.5)

    def test_ui_fixture_without_host_url_is_firmware_ui(self):
        previous = os.environ.pop(ENV_HOST_URL, None)
        self.addCleanup(
            lambda: os.environ.__setitem__(ENV_HOST_URL, previous)
            if previous is not None
            else None
        )
        previous_ui = os.environ.pop("SIFLI_TEST_UI", None)
        self.addCleanup(
            lambda: os.environ.__setitem__("SIFLI_TEST_UI", previous_ui)
            if previous_ui is not None
            else None
        )
        ui = open_ui(object())
        self.assertIsInstance(ui, FirmwareUi)


class TestBackendSelection(SdkTestCase):
    def test_host_backend_classification(self):
        self.assertTrue(is_host_backend("qemu_system"))
        self.assertTrue(is_host_backend("qemu"))
        self.assertFalse(is_host_backend("board"))

    def _project(self):
        project = self.mkdir("case/project")
        for marker in ("SConstruct", "proj.conf"):
            with open(os.path.join(project, marker), "w", encoding="utf-8") as handle:
                handle.write("")
        return os.path.join(self.root, "case")

    def test_backend_override_runs_real_board_platform_without_agent(self):
        case_dir = self._project()
        instance = TestInstance(
            id="case/test",
            testsuite_root=self.root,
            testcase_dir=case_dir,
            tests_key="test",
            harness="pytest",
            project_dir="project",
            integration_platforms=["sf32lb52-lcd_a128r16"],
        )
        runner = TestRunner(
            RunOptions(
                testsuite_root=self.root,
                platform="sf32lb52-lcd_a128r16",
                backend="qemu_system",
            )
        )
        planned = runner.make_planned_run(instance, "sf32lb52-lcd_a128r16")
        self.assertEqual(planned.backend, "qemu_system")
        self.assertEqual(planned.platform, "sf32lb52-lcd_a128r16")
        self.assertEqual(planned.board, "sf32lb52-lcd_a128r16_hcpu")
        self.assertTrue(planned.build_dir.endswith("build_sf32lb52-lcd_a128r16_hcpu"))

    def test_without_override_same_platform_is_board_backend(self):
        case_dir = self._project()
        instance = TestInstance(
            id="case/test",
            testsuite_root=self.root,
            testcase_dir=case_dir,
            tests_key="test",
            harness="console",
            project_dir="project",
            integration_platforms=["sf32lb52-lcd_a128r16"],
        )
        runner = TestRunner(
            RunOptions(
                testsuite_root=self.root,
                platform="sf32lb52-lcd_a128r16",
            )
        )
        planned = runner.make_planned_run(instance, "sf32lb52-lcd_a128r16")
        self.assertEqual(planned.backend, "board")

    def test_consoles_are_rejected_on_host_backend(self):
        case_dir = self._project()
        instance = TestInstance(
            id="case/test",
            testsuite_root=self.root,
            testcase_dir=case_dir,
            tests_key="test",
            harness="pytest",
            project_dir="project",
            integration_platforms=["sf32lb52-lcd_a128r16"],
            consoles=("lcpu",),
        )
        runner = TestRunner(
            RunOptions(
                testsuite_root=self.root,
                platform="sf32lb52-lcd_a128r16",
                backend="qemu_system",
            )
        )
        with self.assertRaises(BackendError) as caught:
            runner.make_planned_run(instance, "sf32lb52-lcd_a128r16")
        self.assertIn("consoles", str(caught.exception))

    def test_fixtures_are_rejected_on_host_backend(self):
        case_dir = self._project()
        instance = TestInstance(
            id="case/test",
            testsuite_root=self.root,
            testcase_dir=case_dir,
            tests_key="test",
            harness="pytest",
            project_dir="project",
            integration_platforms=["sf32lb52-lcd_a128r16"],
            fixtures=[FixtureRef(name="bt_peer")],
        )
        runner = TestRunner(
            RunOptions(
                testsuite_root=self.root,
                platform="sf32lb52-lcd_a128r16",
                backend="qemu_system",
            )
        )
        with self.assertRaises(BackendError) as caught:
            runner.make_planned_run(instance, "sf32lb52-lcd_a128r16")
        self.assertIn("fixtures", str(caught.exception))


if __name__ == "__main__":
    unittest.main()
