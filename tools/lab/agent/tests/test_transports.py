# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Tests for the flash transports' pure logic.

Flashing itself needs hardware, but the parts that decide *what* gets programmed
are worth pinning: a wrong address silently bricks a board, and a missing image
must be caught before the probe is invoked rather than during it.

The manifests those parts read are shared with the SDK side that packs them, so
parsing them is tested there (:mod:`lab.runner.tests.test_firmware`); what is left
here is what each transport does with one.
"""

from __future__ import annotations

import json
import os
import subprocess
import unittest
from unittest import mock

from _support import LabTestCase

from lab.agent.errors import TransportError
from lab.agent.transport import jlink as jlink_module
from lab.agent.transport import sftool as sftool_module
from lab.agent.transport.jlink import JLinkTransport
from lab.agent.transport.serial import SerialTransport
from lab.agent.transport.sftool import SftoolTransport
from lab.agent.transport.sftool import build_flash_arguments
from lab.agent.transport.sftool import infer_chip_from_platform
from lab.agent.transport.sftool import normalize_uart_port
from lab.agent.transport.sftool import resolve_sftool_target
from lab.runner.errors import FirmwareError
from lab.runner.firmware import read_sftool_param

#: Exactly the shape tools/build/sdk_resource.py generates.
DOWNLOAD_JLINK = """\
si SWD
speed 10000
r
loadbin ER_IROM1.bin 0x12000000
loadbin fs.bin 0x64200000
loadfile main.hex
exit
"""


class TestSftoolParam(LabTestCase):
    def make_param(self, payload: dict, images=("ER_IROM1.bin", "main.hex")) -> str:
        """Write a build directory containing ``payload`` and placeholder images."""
        directory = self.mkdir("build_x")
        for name in images:
            self.write(f"build_x/{name}", "placeholder")
        self.write("build_x/sftool_param.json", json.dumps(payload, indent=2))
        return directory

    def test_images_become_file_at_address_arguments(self):
        build_dir = self.make_param(
            {
                "chip": "SF32LB56",
                "memory": "NAND",
                "write_flash": {
                    "verify": True,
                    "files": [
                        {"path": "ER_IROM1.bin", "address": "0x12000000"},
                        {"path": "main.hex"},
                    ],
                },
            }
        )
        config = read_sftool_param(build_dir)
        arguments = build_flash_arguments(build_dir, config)
        # A hex/elf image carries no address: the file itself declares where it
        # goes. Only raw binaries get `file@address`.
        self.assertEqual(len(arguments), 2)
        self.assertTrue(arguments[0].endswith("ER_IROM1.bin@0x12000000"))
        self.assertTrue(arguments[1].endswith("main.hex"))
        self.assertNotIn("@", arguments[1])

    def test_relative_paths_resolve_against_the_build_directory(self):
        build_dir = self.mkdir("build_x")
        self.write("build_x/image.bin", "x")
        self.write(
            "build_x/sftool_param.json",
            json.dumps(
                {
                    "chip": "SF32LB52",
                    "memory": "NOR",
                    "write_flash": {"files": [{"path": "image.bin", "address": "0x0"}]},
                }
            ),
        )
        arguments = build_flash_arguments(build_dir, read_sftool_param(build_dir))
        self.assertTrue(arguments[0].startswith(build_dir.replace("/", "\\")) or
                        arguments[0].startswith(build_dir))

    def test_a_missing_image_is_caught_before_the_probe_is_used(self):
        build_dir = self.make_param(
            {
                "chip": "SF32LB52",
                "memory": "NOR",
                "write_flash": {"files": [{"path": "absent.bin", "address": "0x0"}]},
            }
        )
        with self.assertRaises(FirmwareError) as caught:
            build_flash_arguments(build_dir, read_sftool_param(build_dir))
        self.assertIn("absent.bin", str(caught.exception))

    def test_an_empty_image_list_is_reported(self):
        build_dir = self.make_param(
            {"chip": "SF32LB52", "memory": "NOR", "write_flash": {"files": []}}
        )
        with self.assertRaises(FirmwareError) as caught:
            build_flash_arguments(build_dir, read_sftool_param(build_dir))
        self.assertIn("no flashable images", str(caught.exception))

    def test_a_windows_separator_still_resolves(self):
        # The generator writes `output\main.bin`, and the package preserves that
        # text verbatim. Whatever separator a manifest uses, the lookup has to
        # work wherever the directory actually is.
        build_dir = self.mkdir("build_x")
        self.write("build_x/output/main.bin", "x")
        self.write(
            "build_x/sftool_param.json",
            json.dumps(
                {
                    "chip": "SF32LB52",
                    "memory": "NAND",
                    "write_flash": {
                        "files": [{"path": "output\\main.bin", "address": "0x620A0000"}]
                    },
                }
            ),
        )
        arguments = build_flash_arguments(build_dir, read_sftool_param(build_dir))
        self.assertEqual(len(arguments), 1)
        self.assertIn("main.bin@0x620A0000", arguments[0].replace("\\", "/"))


class TestFlashRunsInTheBuildDirectory(LabTestCase):
    """The probe is run from the build directory, because the script needs it to be.

    A generated ``download.jlink`` names its images relatively -- the real one
    this board's build produced says ``loadbin output\\main.bin 0x620A0000`` --
    and the build's own launcher resolves that by ``cd``-ing into the build
    directory first. This transport writes its script to the system temp
    directory instead, so without a cwd those paths are resolved against
    wherever the agent happened to be started: the flash fails, or it finds
    some other file that happens to sit at that relative path.
    """

    def flash_with_a_faked_probe(self, build_dir: str) -> dict:
        """Run ``flash``; return what the probe was told and the script it read."""
        seen: dict = {}

        def fake_run(command, **kwargs):
            script_path = command[command.index("-CommandFile") + 1]
            # Read it here: the transport deletes it as soon as this returns.
            with open(script_path, "r", encoding="ascii") as handle:
                seen["script"] = handle.read()
            seen["kwargs"] = kwargs
            return subprocess.CompletedProcess(command, 0, "ok", "")

        with mock.patch.object(jlink_module.subprocess, "run", fake_run):
            JLinkTransport(device="SF32LB52X", jlink_exe="JLinkExe").flash(build_dir)
        return seen

    def a_build_directory(self) -> str:
        build = self.mkdir("build_x")
        self.write("build_x/download.jlink", DOWNLOAD_JLINK)
        return build

    def test_the_probe_runs_from_the_build_directory(self):
        build = self.a_build_directory()
        self.assertEqual(self.flash_with_a_faked_probe(build)["kwargs"]["cwd"], build)

    def test_the_load_paths_are_left_relative(self):
        # Verbatim, because `cwd` is what makes them resolvable. Rewriting them
        # into absolute paths would be a second statement of where the images
        # are, and it would tie a package to the directory it was built in.
        seen = self.flash_with_a_faked_probe(self.a_build_directory())
        self.assertIn("loadbin ER_IROM1.bin 0x12000000", seen["script"])
        self.assertIn("loadfile main.hex", seen["script"])

    def test_windows_backslashes_in_download_jlink_are_normalized_on_posix(self):
        build = self.mkdir("build_win_pkg")
        self.write(
            "build_win_pkg/download.jlink",
            "si SWD\nspeed 10000\nr\nloadbin output\\main.bin 0x12020000\nloadfile lcpu\\sub.hex\nexit\n",
        )
        with mock.patch.object(jlink_module.os, "name", "posix"):
            seen = self.flash_with_a_faked_probe(build)
        self.assertIn("loadbin output/main.bin 0x12020000", seen["script"])
        self.assertIn("loadfile lcpu/sub.hex", seen["script"])


class TestMemoryRead(LabTestCase):
    """The probe's dump is how a suite sees what the firmware produced.

    Only the parts that decide whether the answer is usable are pinned here:
    the CPU is halted and resumed around the read, and a dump shorter than the
    request is an error rather than a smaller answer the caller would read as
    data.
    """

    def read_with_a_faked_probe(self, address: int, length: int, payload=None):
        seen = {}

        def fake_run(command, **kwargs):
            script_path = command[command.index("-CommandFile") + 1]
            # Read it here: the transport deletes the script on return.
            with open(script_path, "r", encoding="ascii") as handle:
                seen["script"] = handle.read()
            seen["kwargs"] = kwargs
            data = payload
            if data is None:
                data = bytes((address + offset) & 0xFF for offset in range(length))
            with open(os.path.join(kwargs["cwd"], "memory.bin"), "wb") as handle:
                handle.write(data)
            return subprocess.CompletedProcess(command, 0, "ok", "")

        with mock.patch.object(jlink_module.subprocess, "run", fake_run):
            data = JLinkTransport(
                device="SF32LB58X_NAND", jlink_exe="JLink.exe"
            ).read_memory(address, length)
        return data, seen

    def test_the_dump_round_trips_verbatim(self):
        data, _ = self.read_with_a_faked_probe(0x2005A7C0, 16)
        self.assertEqual(
            data, bytes((0x2005A7C0 + offset) & 0xFF for offset in range(16))
        )

    def test_the_cpu_is_halted_and_resumed_around_the_read(self):
        _, seen = self.read_with_a_faked_probe(0x20000000, 4)
        lines = seen["script"].splitlines()
        self.assertIn("h", lines)
        self.assertIn("g", lines)
        self.assertLess(lines.index("h"), lines.index("g"))
        self.assertTrue(
            any(line.startswith("savebin memory.bin 0x20000000 0x4") for line in lines)
        )

    def test_the_probe_runs_where_the_dump_lands(self):
        # A relative savebin name only resolves if the probe runs in the
        # directory the transport then reads the file from.
        _, seen = self.read_with_a_faked_probe(0x20000000, 4)
        self.assertTrue(seen["kwargs"]["cwd"])
        self.assertIn("savebin memory.bin ", seen["script"])

    def test_a_short_dump_is_an_error(self):
        with self.assertRaises(TransportError) as caught:
            self.read_with_a_faked_probe(0x20000000, 8, payload=b"abcd")
        self.assertIn("4 of 8", str(caught.exception))

    def test_a_zero_length_read_never_reaches_the_probe(self):
        calls = []

        def fake_run(*args, **kwargs):
            calls.append(kwargs)
            return subprocess.CompletedProcess([], 0, "", "")

        with mock.patch.object(jlink_module.subprocess, "run", fake_run):
            with self.assertRaises(TransportError):
                JLinkTransport(
                    device="SF32LB58X_NAND", jlink_exe="JLink.exe"
                ).read_memory(0x20000000, 0)
        self.assertEqual(calls, [])

    def test_a_relative_probe_path_is_pinned_before_the_temp_cwd(self):
        # A read runs the probe from a temporary directory; a relative
        # executable path would then resolve against that directory and the
        # probe would look missing.
        folder = self.mkdir("segger")
        exe = os.path.join(folder, "JLink.exe")
        with open(exe, "w", encoding="ascii") as handle:
            handle.write("")
        original = os.getcwd()
        os.chdir(self.root)
        self.addCleanup(os.chdir, original)
        transport = JLinkTransport(
            device="SF32LB58X_NAND", jlink_exe=os.path.join("segger", "JLink.exe")
        )
        self.assertTrue(os.path.isabs(transport.jlink_exe), transport.jlink_exe)
        self.assertEqual(
            os.path.normcase(transport.jlink_exe),
            os.path.normcase(os.path.abspath(exe)),
        )

    def test_a_failed_read_resumes_the_core(self):
        # The read happens between `h` and `g`; a failure there would leave the
        # board halted, so the transport must send a resume instead of walking
        # away from a dead console.
        scripts = []

        def fake_run(command, **kwargs):
            script_path = command[command.index("-CommandFile") + 1]
            with open(script_path, "r", encoding="ascii") as handle:
                scripts.append(handle.read())
            if len(scripts) == 1:
                return subprocess.CompletedProcess(command, 1, "savebin failed", "")
            return subprocess.CompletedProcess(command, 0, "ok", "")

        with mock.patch.object(jlink_module.subprocess, "run", fake_run):
            with self.assertRaises(TransportError):
                JLinkTransport(
                    device="SF32LB58X_NAND", jlink_exe="JLink.exe"
                ).read_memory(0x20000000, 8)

        self.assertEqual(len(scripts), 2, scripts)
        self.assertIn("savebin memory.bin 0x20000000 0x8", scripts[0])
        resume = [line.strip() for line in scripts[1].splitlines()]
        self.assertIn("g", resume)
        self.assertNotIn("savebin", scripts[1])


class TestPortNormalization(LabTestCase):
    def test_platform_specific_normalization_is_applied(self):
        import platform

        if platform.system() != "Windows":
            self.assertEqual(normalize_uart_port("13"), "13")
            return
        # Accepted forms, as sdk.py flash accepts them.
        self.assertEqual(normalize_uart_port("13"), "COM13")
        self.assertEqual(normalize_uart_port("com13"), "COM13")
        self.assertEqual(normalize_uart_port("COM13"), "COM13")


class TestSerialDtrRtsGuard(LabTestCase):
    """Single-USB CH343P benches pulse RESET/BOOT if DTR/RTS assert on open."""

    def test_dtr_and_rts_are_configured_before_opening_the_port(self):
        import sys
        import types

        events = []

        class FakePySerial:
            def __init__(self, **kwargs):
                events.append(("init", dict(kwargs)))
                self._port = None
                self._dtr = None
                self._rts = None

            @property
            def port(self):
                return self._port

            @port.setter
            def port(self, value):
                self._port = value
                events.append(("port", value))

            @property
            def dtr(self):
                return self._dtr

            @dtr.setter
            def dtr(self, value):
                self._dtr = value
                events.append(("dtr", value))

            @property
            def rts(self):
                return self._rts

            @rts.setter
            def rts(self, value):
                self._rts = value
                events.append(("rts", value))

            def open(self):
                events.append(("open", self._port, self._dtr, self._rts))

            def reset_input_buffer(self):
                events.append(("flush_in",))

            def reset_output_buffer(self):
                events.append(("flush_out",))

            def close(self):
                events.append(("close",))

        fake_mod = types.ModuleType("serial")
        fake_mod.Serial = FakePySerial

        with mock.patch.dict(sys.modules, {"serial": fake_mod}):
            transport = SerialTransport("COM15", dtr=False, rts=False)
            transport.open()
            transport.close()

            events_override = []
            events = events_override
            custom = SerialTransport("COM16", dtr=True, rts=False)
            custom.open()
            custom.close()

        # Explicit override: dtr=True, rts=False set strictly before open()
        open_idx = next(i for i, e in enumerate(events) if e[0] == "open")
        self.assertEqual(events[open_idx], ("open", "COM16", True, False))

        # Re-verify testbed console sequence (dtr=False, rts=False, including
        # post-open and pre-close guard)
        events = []
        with mock.patch.dict(sys.modules, {"serial": fake_mod}):
            default_tx = SerialTransport("COM15", dtr=False, rts=False)
            default_tx.open()
            default_tx.close()
        open_event = next(e for e in events if e[0] == "open")
        self.assertEqual(open_event, ("open", "COM15", False, False))
        dtr_idx = next(i for i, e in enumerate(events) if e[0] == "dtr")
        rts_idx = next(i for i, e in enumerate(events) if e[0] == "rts")
        open_idx = next(i for i, e in enumerate(events) if e[0] == "open")
        close_idx = next(i for i, e in enumerate(events) if e[0] == "close")
        self.assertLess(dtr_idx, open_idx)
        self.assertLess(rts_idx, open_idx)
        self.assertEqual(events[close_idx - 2], ("dtr", False))
        self.assertEqual(events[close_idx - 1], ("rts", False))

    def test_posix_open_clears_hupcl_so_close_preserves_control_lines(self):
        import sys
        import types

        from lab.agent.transport import serial as serial_module

        applied = []

        class FakePosixSerial:
            def __init__(self, **_kwargs):
                self.port = None
                self.dtr = False
                self.rts = False
                self.fd = 7

            def open(self):
                pass

            def reset_input_buffer(self):
                pass

            def reset_output_buffer(self):
                pass

            def close(self):
                pass

        fake_serial = types.ModuleType("serial")
        fake_serial.Serial = FakePosixSerial
        fake_termios = types.ModuleType("termios")
        fake_termios.HUPCL = 0x0400
        fake_termios.TCSANOW = 0
        fake_termios.tcgetattr = lambda _fd: [0, 0, 0x0400 | 0x0030, 0, 0, 0, []]
        fake_termios.tcsetattr = lambda fd, when, attrs: applied.append(
            (fd, when, list(attrs))
        )

        with mock.patch.object(serial_module.os, "name", "posix"), mock.patch.dict(
            sys.modules, {"serial": fake_serial, "termios": fake_termios}
        ):
            # Unconfigured dtr/rts leaves POSIX HUPCL untouched.
            raw_tx = SerialTransport("/dev/ttyACM0")
            raw_tx.open()
            raw_tx.close()
            self.assertEqual(len(applied), 0)

            tx = SerialTransport("/dev/ttyACM0", dtr=False, rts=False)
            tx.open()
            tx.close()

        self.assertEqual(len(applied), 1)
        self.assertEqual(applied[0][0], 7)
        self.assertEqual(applied[0][2][2] & 0x0400, 0)


class TestSftoolFlashAndReset(LabTestCase):
    def test_flash_honors_verify_from_param_and_explicit_override(self):
        build_dir = self.mkdir("build_sf")
        self.write("build_sf/main.bin", "img")
        self.write(
            "build_sf/sftool_param.json",
            json.dumps(
                {
                    "chip": "SF32LB52",
                    "memory": "NOR",
                    "write_flash": {
                        "verify": True,
                        "files": [{"path": "main.bin", "address": "0x12020000"}],
                    },
                }
            ),
        )
        commands = []

        def fake_run(command, **_kwargs):
            commands.append(list(command))
            return subprocess.CompletedProcess(command, 0, "ok", "")

        tx = SftoolTransport(port="COM13", sftool="sftool")
        with mock.patch.object(sftool_module.subprocess, "run", fake_run):
            tx.flash(build_dir)
            tx.flash(build_dir, verify=False)

        self.assertIn("--verify", commands[0])
        self.assertNotIn("--verify", commands[1])

    def test_flash_parses_string_false_verify_and_rejects_non_booleans(self):
        build_dir = self.mkdir("build_sf_str")
        self.write("build_sf_str/main.bin", "img")
        self.write(
            "build_sf_str/sftool_param.json",
            json.dumps(
                {
                    "chip": "SF32LB52",
                    "memory": "NOR",
                    "write_flash": {
                        "verify": "false",
                        "files": [{"path": "main.bin", "address": "0x12020000"}],
                    },
                }
            ),
        )
        commands = []

        def fake_run(command, **_kwargs):
            commands.append(list(command))
            return subprocess.CompletedProcess(command, 0, "ok", "")

        tx = SftoolTransport(port="COM13", sftool="sftool")
        with mock.patch.object(sftool_module.subprocess, "run", fake_run):
            tx.flash(build_dir)
            tx.flash(build_dir, verify="true")  # type: ignore[arg-type]
            with self.assertRaises(TransportError):
                tx.flash(build_dir, verify=1)  # type: ignore[arg-type]

        self.assertNotIn("--verify", commands[0])
        self.assertIn("--verify", commands[1])

    def test_infer_chip_and_resolve_sftool_target(self):
        self.assertEqual(infer_chip_from_platform("sf32lb52-lcd_n16r8"), "SF32LB52")
        self.assertEqual(infer_chip_from_platform("sf32lb58-lcd_n16r64n4"), "SF32LB58")
        self.assertEqual(infer_chip_from_platform("eh-lb563"), "SF32LB56")
        self.assertIsNone(infer_chip_from_platform("unknown_board"))

        chip, mem, addr = resolve_sftool_target(platform_name="sf32lb52-lcd_n16r8")
        self.assertEqual((chip, mem, addr), ("SF32LB52", "nor", "0x12000000"))

        self.assertEqual(
            resolve_sftool_target(chip="SF32LB56", memory="nand"),
            ("SF32LB56", "nand", "0x64000000"),
        )
        self.assertEqual(
            resolve_sftool_target(chip="SF32LB58", memory="nand"),
            ("SF32LB58", "nand", "0x68000000"),
        )
        self.assertEqual(
            resolve_sftool_target(chip="SF32LB57", memory="emmc"),
            ("SF32LB57", "emmc", "0x64000000"),
        )
        self.assertEqual(
            resolve_sftool_target(chip="SF32LB55", memory="sd"),
            ("SF32LB55", "sd", "0x68000000"),
        )

        # Board rtconfig.py JLINK_DEVICE informs chip & NAND/NOR/EMMC before first flash,
        # including suffixed names such as SF32LB58X_NAND_TYPE1 / SF32LB58X_SD_TYPE1.
        self.write(
            "customer/boards/custom-nand-board/hcpu/rtconfig.py",
            "JLINK_DEVICE = 'SF32LB52X_NAND'\n",
        )
        self.assertEqual(
            resolve_sftool_target(
                platform_name="custom-nand-board", sdk_root=self.root
            ),
            ("SF32LB52", "nand", "0x62000000"),
        )
        self.write(
            "customer/boards/custom-58-type1/hcpu/rtconfig.py",
            "JLINK_DEVICE = 'SF32LB58X_NAND_TYPE1'\n",
        )
        self.assertEqual(
            resolve_sftool_target(
                platform_name="custom-58-type1", sdk_root=self.root
            ),
            ("SF32LB58", "nand_type1", "0x68000000"),
        )

        # Even when sdk_root=None, repository ptab.json is consulted (eh-lb520 -> 0x10000000).
        self.assertEqual(
            resolve_sftool_target(platform_name="eh-lb520", sdk_root=None),
            ("SF32LB52", "nor", "0x10000000"),
        )

        # Relative sftool executable paths are pinned to absolute paths before cwd switches.
        bin_dir = self.mkdir("local_bin")
        rel_tool = os.path.join(bin_dir, "sftool")
        with open(rel_tool, "w", encoding="ascii") as handle:
            handle.write("")
        orig_cwd = os.getcwd()
        os.chdir(self.root)
        self.addCleanup(os.chdir, orig_cwd)
        pinned_tx = SftoolTransport("COM13", sftool=os.path.join("local_bin", "sftool"))
        self.assertTrue(os.path.isabs(pinned_tx.sftool), pinned_tx.sftool)

        # Board ptab.json controller base wins when sdk_root is available
        # (including `<board>_hcpu` platform names).
        self.write(
            "customer/boards/sf32lb52-nano_n4/ptab.json",
            json.dumps(
                [
                    {"version": "2"},
                    {
                        "mem": "flash1",
                        "base": "0x10000000",
                        "regions": [{"tags": ["HCPU_FLASH_CODE"]}],
                    },
                ]
            ),
        )
        self.assertEqual(
            resolve_sftool_target(
                platform_name="sf32lb52-nano_n4_hcpu", sdk_root=self.root
            ),
            ("SF32LB52", "nor", "0x10000000"),
        )

        # Boards such as ec-lb583 map NOR flash4 with HCPU_FLASH_CODE at 0x68000000.
        self.assertEqual(
            resolve_sftool_target(platform_name="ec-lb583", sdk_root=None),
            ("SF32LB58", "nor", "0x68000000"),
        )
        # Explicit reset.chip forms such as SF32LB52X_NOR / sf32lb52 normalize to SF32LB52.
        self.assertEqual(
            resolve_sftool_target(chip="SF32LB52X_NOR", memory="nor"),
            ("SF32LB52", "nor", "0x12000000"),
        )
        # Explicit memory="sd" on a NOR board ignores its 0x10000000 NOR HCPU_FLASH_CODE.
        self.assertEqual(
            resolve_sftool_target(
                platform_name="sf32lb52-nano_n4_hcpu",
                memory="sd",
                sdk_root=self.root,
            ),
            ("SF32LB52", "sd", "0x62000000"),
        )
        self.assertEqual(
            sftool_module.uart_port_key("/dev/tty.usbmodem123"),
            sftool_module.uart_port_key("/dev/cu.usbmodem123"),
        )

    def test_reset_invokes_read_flash_with_canonical_base_or_explicit_address(self):
        build_dir = self.mkdir("build_rst")
        self.write(
            "build_rst/sftool_param.json",
            json.dumps(
                {
                    "chip": "SF32LB52",
                    "memory": "NAND",
                    "write_flash": {
                        "files": [{"path": "main.bin", "address": "0x620A0000"}]
                    },
                }
            ),
        )
        commands = []

        def fake_run(command, **_kwargs):
            commands.append(list(command))
            return subprocess.CompletedProcess(command, 0, "reset ok", "")

        tx = SftoolTransport(port="COM13", sftool="sftool")
        with mock.patch.object(sftool_module.subprocess, "run", fake_run):
            out = tx.reset(build_dir=build_dir)
            tx.reset(build_dir=build_dir, address="0x62020000")

        self.assertEqual(out, "reset ok")
        cmd = commands[0]
        self.assertIn("--before", cmd)
        self.assertEqual(cmd[cmd.index("--before") + 1], "default_reset")
        self.assertIn("--after", cmd)
        self.assertEqual(cmd[cmd.index("--after") + 1], "soft_reset")
        self.assertIn("read_flash", cmd)
        # Partition offset 0x620A0000 from write_flash.files is ignored in favor
        # of the canonical SF32LB52 NAND flash base 0x62000000.
        self.assertTrue(cmd[-1].endswith("@0x62000000:4"), cmd[-1])
        self.assertTrue(commands[1][-1].endswith("@0x62020000:4"), commands[1][-1])


if __name__ == "__main__":
    unittest.main()
