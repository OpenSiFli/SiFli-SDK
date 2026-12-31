#!/usr/bin/env python
#
# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Host-side unit tests for ``sdk.py run`` (no hardware, no QEMU binary)."""

from __future__ import annotations

import logging
import os
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

from click.testing import CliRunner

ROOT = os.path.realpath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "tools"))

from lab.runner.backends.qemu_board import BoardQemuConfig  # noqa: E402
from lab.runner.errors import BackendError  # noqa: E402
from sdk_py_actions import run_ext  # noqa: E402
from sdk_py_actions.cli.context import SdkConfig  # noqa: E402
from sdk_py_actions.cli.context import SdkContext  # noqa: E402
from sdk_py_actions.cli.registry import CommandRegistry  # noqa: E402
from sdk_py_actions.errors import CommandExecutionError  # noqa: E402
from sdk_py_actions.errors import EnvironmentError as SdkEnvironmentError  # noqa: E402
from sdk_py_actions.errors import UsageError  # noqa: E402


def _make_ctx(project_dir: str, build_dir: str) -> SdkContext:
    return SdkContext(
        project_dir=project_dir,
        build_dir=build_dir,
        env={},
        logger=logging.getLogger("test_run_ext"),
        runner=mock.Mock(),
        config=SdkConfig(),
    )


def _make_board_cfg(
    board: str = "sf32lb52-lcd_a128r16",
    machine: str = "sf32lb52x",
    display_kind: str = "qspi",
) -> BoardQemuConfig:
    return BoardQemuConfig(
        board=board,
        machine=machine,
        machine_props=(("flash-base", "0x10000000"),),
        display_kind=display_kind,
        display_size=(390, 450) if display_kind != "none" else (0, 0),
        panel=None,
        touch=None,
    )


def _build_cli(ctx: SdkContext):
    registry = CommandRegistry(api_version=2)
    run_ext.register(registry)

    def _root():
        import click

        click.get_current_context().ensure_object(dict)["sdk_context"] = ctx

    return registry.build_click(_root, "sdk")


class RunExtTests(unittest.TestCase):
    def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory()
        self.root = self._tmp.name
        self.project_dir = os.path.join(self.root, "project")
        os.makedirs(self.project_dir, exist_ok=True)

    def tearDown(self) -> None:
        self._tmp.cleanup()

    def _make_build_dir(
        self,
        name: str,
        *,
        with_elf: bool = True,
        rtconfig: str = "",
        absolute: bool = False,
    ) -> str:
        path = os.path.join(self.root, name) if absolute else os.path.join(self.project_dir, name)
        os.makedirs(path, exist_ok=True)
        if with_elf:
            with open(os.path.join(path, "main.elf"), "wb") as handle:
                handle.write(b"\x7fELF")
        if rtconfig:
            with open(os.path.join(path, "rtconfig.h"), "w", encoding="utf-8") as handle:
                handle.write(rtconfig)
        return os.path.realpath(path)

    def _write_project_toml(self, board: str) -> None:
        with open(os.path.join(self.project_dir, ".project.toml"), "w", encoding="utf-8") as handle:
            handle.write(f'board = "{board}"\n')

    # -- CLI registration & options ------------------------------------------

    def test_cli_help_lists_expected_options(self) -> None:
        build_dir = self._make_build_dir("build_sf32lb52-lcd_a128r16_hcpu")
        cli = _build_cli(_make_ctx(self.project_dir, build_dir))
        result = CliRunner().invoke(cli, ["run", "--help"])
        self.assertEqual(result.exit_code, 0, result.output)
        for flag in (
            "-d",
            "--device",
            "--board",
            "--qemu",
            "--build",
            "-j",
            "--jobs",
            "--board-search-path",
            "--board_search_path",
            "-t, -u, --transport, --protocol",
            "-p",
            "--port",
            "-b",
            "--baud",
            "-m",
            "--monitor",
            "--qemu-root",
            "--display",
            "--qemu-arg",
        ):
            self.assertIn(flag, result.output)

    def test_cli_board_alias_invokes_run_callback(self) -> None:
        build_dir = self._make_build_dir("build_sf32lb52-lcd_a128r16_hcpu")
        ctx = _make_ctx(self.project_dir, os.path.join(self.project_dir, "build"))
        cli = _build_cli(ctx)
        with mock.patch("sdk_py_actions.flash_ext.flash_jlink") as flash_jlink:
            result = CliRunner().invoke(cli, ["run", "--board", "sf32lb52-lcd_a128r16", "-u", "jlink"])
        self.assertEqual(result.exit_code, 0, result.output)
        flash_jlink.assert_called_once_with(ctx, build_dir=build_dir)

    def test_cli_transport_short_and_long_aliases(self) -> None:
        build_dir = self._make_build_dir("build_sf32lb52-lcd_a128r16_hcpu")
        ctx = _make_ctx(self.project_dir, os.path.join(self.project_dir, "build"))
        cli = _build_cli(ctx)
        for flag in ("-t", "--transport", "-u", "--protocol"):
            with (
                self.subTest(flag=flag),
                mock.patch("sdk_py_actions.flash_ext.flash_jlink") as flash_jlink,
            ):
                result = CliRunner().invoke(
                    cli, ["run", "--board", "sf32lb52-lcd_a128r16", flag, "jlink"]
                )
                self.assertEqual(result.exit_code, 0, result.output)
                flash_jlink.assert_called_once_with(ctx, build_dir=build_dir)
        rejected = CliRunner().invoke(
            cli, ["run", "--board", "sf32lb52-lcd_a128r16", "--qemu", "-t", "jlink"]
        )
        self.assertNotEqual(rejected.exit_code, 0)
        self.assertIsInstance(rejected.exception, UsageError)
        self.assertIn("--transport/-t", str(rejected.exception))

    # -- Target resolution ---------------------------------------------------

    def test_device_board_name_resolves_hcpu_suffix(self) -> None:
        build_dir = self._make_build_dir("build_sf32lb52-lcd_a128r16_hcpu")
        ctx = _make_ctx(self.project_dir, os.path.join(self.project_dir, "build"))
        with mock.patch("sdk_py_actions.flash_ext.flash_uart") as flash_uart:
            run_ext.run_callback(ctx, device="sf32lb52-lcd_a128r16", port="COM8")
        flash_uart.assert_called_once_with(ctx, build_dir=build_dir, port="COM8", baud=1000000)

    def test_device_prefers_exact_build_dir_name(self) -> None:
        exact = self._make_build_dir("build_custom_board")
        self._make_build_dir("build_custom_board_hcpu")
        ctx = _make_ctx(self.project_dir, os.path.join(self.project_dir, "build"))
        with mock.patch("sdk_py_actions.flash_ext.flash_jlink") as flash_jlink:
            run_ext.run_callback(ctx, device="custom_board", protocol="jlink")
        flash_jlink.assert_called_once_with(ctx, build_dir=exact)

    def test_device_accepts_absolute_build_dir_path(self) -> None:
        abs_dir = self._make_build_dir("build_sf32lb52-lcd_n16r8_hcpu", absolute=True)
        ctx = _make_ctx(self.project_dir, os.path.join(self.project_dir, "build"))
        with mock.patch("sdk_py_actions.flash_ext.flash_jlink") as flash_jlink:
            run_ext.run_callback(ctx, device=abs_dir, protocol="jlink")
        flash_jlink.assert_called_once_with(ctx, build_dir=abs_dir)

    def test_missing_build_dir_raises_environment_error(self) -> None:
        ctx = _make_ctx(self.project_dir, os.path.join(self.project_dir, "build_missing"))
        with self.assertRaises(SdkEnvironmentError):
            run_ext.run_callback(ctx, port="COM8")

    # -- Real board mode -----------------------------------------------------

    def test_board_uart_with_monitor_flashes_then_opens_miniterm(self) -> None:
        build_dir = self._make_build_dir("build_sf32lb52-lcd_a128r16_hcpu")
        ctx = _make_ctx(self.project_dir, build_dir)
        events: list = []

        def fake_flash(*args, **kwargs):
            events.append(("flash_uart", kwargs))

        def fake_popen(cmd, cwd=None):
            events.append(("popen", cmd, cwd))
            proc = mock.Mock()
            proc.wait.return_value = 0
            return proc

        with (
            mock.patch("sdk_py_actions.flash_ext.flash_uart", side_effect=fake_flash),
            mock.patch("sdk_py_actions.flash_ext.normalize_uart_port", return_value="COM8"),
            mock.patch("sdk_py_actions.run_ext.subprocess.Popen", side_effect=fake_popen),
        ):
            run_ext.run_callback(ctx, port="8", baud=921600, monitor=True)

        self.assertEqual(len(events), 2)
        self.assertEqual(
            events[0],
            ("flash_uart", {"build_dir": build_dir, "port": "8", "baud": 921600}),
        )
        self.assertEqual(
            events[1],
            (
                "popen",
                [sys.executable, "-m", "serial.tools.miniterm", "COM8", "921600", "--dtr", "0", "--rts", "0"],
                build_dir,
            ),
        )

    def test_board_jlink_does_not_require_port_without_monitor(self) -> None:
        build_dir = self._make_build_dir("build_sf32lb56-lcd_n16r12n1_hcpu")
        ctx = _make_ctx(self.project_dir, build_dir)
        with (
            mock.patch("sdk_py_actions.flash_ext.flash_jlink") as flash_jlink,
            mock.patch("sdk_py_actions.run_ext.subprocess.Popen") as popen,
        ):
            run_ext.run_callback(ctx, protocol="jlink")
        flash_jlink.assert_called_once_with(ctx, build_dir=build_dir)
        popen.assert_not_called()

    def test_board_jlink_with_monitor_requires_port(self) -> None:
        build_dir = self._make_build_dir("build_sf32lb56-lcd_n16r12n1_hcpu")
        ctx = _make_ctx(self.project_dir, build_dir)
        with self.assertRaises(UsageError):
            run_ext.run_callback(ctx, protocol="jlink", monitor=True)

    def test_board_jlink_with_monitor_opens_miniterm(self) -> None:
        build_dir = self._make_build_dir("build_sf32lb56-lcd_n16r12n1_hcpu")
        ctx = _make_ctx(self.project_dir, build_dir)
        events: list = []

        def fake_jlink(*args, **kwargs):
            events.append(("flash_jlink", kwargs))

        def fake_popen(cmd, cwd=None):
            events.append(("popen", cmd, cwd))
            proc = mock.Mock()
            proc.wait.return_value = 0
            return proc

        with (
            mock.patch("sdk_py_actions.flash_ext.flash_jlink", side_effect=fake_jlink),
            mock.patch("sdk_py_actions.flash_ext.normalize_uart_port", return_value="COM8"),
            mock.patch("sdk_py_actions.run_ext.subprocess.Popen", side_effect=fake_popen),
        ):
            run_ext.run_callback(ctx, protocol="jlink", port="COM8", monitor=True)

        self.assertEqual(
            events,
            [
                ("flash_jlink", {"build_dir": build_dir}),
                (
                    "popen",
                    [sys.executable, "-m", "serial.tools.miniterm", "COM8", "1000000", "--dtr", "0", "--rts", "0"],
                    build_dir,
                ),
            ],
        )

    def test_board_rejects_qemu_only_options(self) -> None:
        build_dir = self._make_build_dir("build_sf32lb52-lcd_a128r16_hcpu")
        ctx = _make_ctx(self.project_dir, build_dir)
        for kwargs in (
            {"qemu_root": "/opt/qemu"},
            {"display": "none"},
            {"qemu_arg": ("-d",)},
        ):
            with self.subTest(kwargs=kwargs):
                with self.assertRaises(UsageError):
                    run_ext.run_callback(ctx, port="COM8", **kwargs)

    # -- QEMU (mps2-an505) mode ----------------------------------------------

    def test_qemu_board_uses_mps2_with_or_without_qemu_flag(self) -> None:
        build_dir = self._make_build_dir("build_qemu_sf32lb52x_hcpu")
        elf = os.path.join(build_dir, "main.elf")
        ctx = _make_ctx(self.project_dir, build_dir)
        for use_qemu in (False, True):
            with (
                self.subTest(use_qemu=use_qemu),
                mock.patch.dict(os.environ, {"SIFLI_QEMU_EXTRA_ARGS": "-nographic"}, clear=False),
                mock.patch("sdk_py_actions.run_ext.find_qemu", return_value="qemu-system-arm") as find_qemu_mock,
                mock.patch("sdk_py_actions.run_ext.subprocess.Popen") as popen,
            ):
                popen.return_value.wait.return_value = 0
                run_ext.run_callback(
                    ctx,
                    qemu=use_qemu,
                    qemu_root="C:\\qemu",
                    qemu_arg=("-S",),
                )
                find_qemu_mock.assert_called_once_with("C:\\qemu")
                popen.assert_called_once_with(
                    [
                        "qemu-system-arm",
                        "-machine",
                        "mps2-an505",
                        "-cpu",
                        "cortex-m33",
                        "-display",
                        "none",
                        "-monitor",
                        "none",
                        "-serial",
                        "stdio",
                        "-kernel",
                        elf,
                        "-nographic",
                        "-S",
                    ],
                    cwd=build_dir,
                )

    def test_custom_dir_with_soc_qemu_selects_qemu_mode(self) -> None:
        custom_dir = self._make_build_dir(
            "out_custom",
            rtconfig="#define SOC_QEMU 1\n",
            absolute=True,
        )
        ctx = _make_ctx(self.project_dir, custom_dir)
        with (
            mock.patch.dict(os.environ, {"SIFLI_QEMU_EXTRA_ARGS": ""}, clear=False),
            mock.patch("sdk_py_actions.run_ext.find_qemu", return_value="qemu-system-arm"),
            mock.patch("sdk_py_actions.run_ext.subprocess.Popen") as popen,
        ):
            popen.return_value.wait.return_value = 0
            run_ext.run_callback(ctx)
        cmd = popen.call_args[0][0]
        self.assertIn("mps2-an505", cmd)

    def test_qemu_rejects_gui_display_and_allows_none(self) -> None:
        build_dir = self._make_build_dir("build_qemu_sf32lb52x_hcpu")
        ctx = _make_ctx(self.project_dir, build_dir)
        with self.assertRaises(UsageError):
            run_ext.run_callback(ctx, display="sdl")
        with (
            mock.patch.dict(os.environ, {"SIFLI_QEMU_EXTRA_ARGS": ""}, clear=False),
            mock.patch("sdk_py_actions.run_ext.find_qemu", return_value="qemu-system-arm"),
            mock.patch("sdk_py_actions.run_ext.subprocess.Popen") as popen,
        ):
            popen.return_value.wait.return_value = 0
            run_ext.run_callback(ctx, display="none")
        cmd = popen.call_args[0][0]
        self.assertEqual(cmd[cmd.index("-display") + 1], "none")

    # -- qemu_system mode ----------------------------------------------------

    def test_qemu_system_with_lcd_omits_qmp_and_display(self) -> None:
        build_dir = self._make_build_dir("build_sf32lb52-lcd_a128r16_hcpu")
        ctx = _make_ctx(self.project_dir, build_dir)
        cfg = _make_board_cfg(display_kind="qspi")
        with (
            mock.patch.dict(os.environ, {"SIFLI_QEMU_DISPLAY": ""}, clear=False),
            mock.patch("sdk_py_actions.run_ext.derive_board_config", return_value=cfg) as derive,
            mock.patch("sdk_py_actions.run_ext.find_qemu", return_value="qemu-system-arm") as find_q,
            mock.patch("sdk_py_actions.run_ext.ensure_machine_supported") as ensure_m,
            mock.patch("sdk_py_actions.run_ext.subprocess.Popen") as popen,
        ):
            popen.return_value.wait.return_value = 0
            run_ext.run_callback(ctx, qemu=True, qemu_root="E:\\Tools\\qemu")

        derive.assert_called_once_with(build_dir, "sf32lb52-lcd_a128r16_hcpu")
        find_q.assert_called_once_with("E:\\Tools\\qemu")
        ensure_m.assert_called_once_with("qemu-system-arm", "sf32lb52x")
        cmd = popen.call_args[0][0]
        self.assertNotIn("-qmp", cmd)
        self.assertNotIn("-display", cmd)
        self.assertIn("-serial", cmd)
        self.assertIn("stdio", cmd)

    def test_qemu_system_without_lcd_uses_display_none(self) -> None:
        build_dir = self._make_build_dir("build_sf32lb52-lcd_a128r16_hcpu")
        ctx = _make_ctx(self.project_dir, build_dir)
        cfg = _make_board_cfg(display_kind="none")
        with (
            mock.patch.dict(os.environ, {"SIFLI_QEMU_DISPLAY": ""}, clear=False),
            mock.patch("sdk_py_actions.run_ext.derive_board_config", return_value=cfg),
            mock.patch("sdk_py_actions.run_ext.find_qemu", return_value="qemu-system-arm"),
            mock.patch("sdk_py_actions.run_ext.ensure_machine_supported"),
            mock.patch("sdk_py_actions.run_ext.subprocess.Popen") as popen,
        ):
            popen.return_value.wait.return_value = 0
            run_ext.run_callback(ctx, qemu=True)
        cmd = popen.call_args[0][0]
        idx = cmd.index("-display")
        self.assertEqual(cmd[idx + 1], "none")

    def test_qemu_system_display_priority_flag_over_env(self) -> None:
        build_dir = self._make_build_dir("build_sf32lb52-lcd_a128r16_hcpu")
        ctx = _make_ctx(self.project_dir, build_dir)
        cfg = _make_board_cfg(display_kind="qspi")
        with (
            mock.patch.dict(
                os.environ,
                {"SIFLI_QEMU_DISPLAY": "sdl", "SIFLI_QEMU_EXTRA_ARGS": ""},
                clear=False,
            ),
            mock.patch("sdk_py_actions.run_ext.derive_board_config", return_value=cfg),
            mock.patch("sdk_py_actions.run_ext.find_qemu", return_value="qemu-system-arm"),
            mock.patch("sdk_py_actions.run_ext.ensure_machine_supported"),
            mock.patch("sdk_py_actions.run_ext.subprocess.Popen") as popen,
        ):
            popen.return_value.wait.return_value = 0
            run_ext.run_callback(ctx, qemu=True)
            cmd_env = popen.call_args[0][0]
            run_ext.run_callback(ctx, qemu=True, display="none")
            cmd_flag = popen.call_args[0][0]

        self.assertEqual(cmd_env[cmd_env.index("-display") + 1], "sdl")
        self.assertEqual(cmd_flag[cmd_flag.index("-display") + 1], "none")

    def test_qemu_system_custom_dir_without_board_name_raises(self) -> None:
        custom_dir = self._make_build_dir("custom_out", absolute=True)
        ctx = _make_ctx(self.project_dir, custom_dir)
        with self.assertRaises(UsageError):
            run_ext.run_callback(ctx, qemu=True)

    def test_qemu_modes_reject_board_options(self) -> None:
        build_dir = self._make_build_dir("build_sf32lb52-lcd_a128r16_hcpu")
        ctx = _make_ctx(self.project_dir, build_dir)
        for kwargs in (
            {"protocol": "uart"},
            {"port": "COM8"},
            {"baud": 1000000},
            {"monitor": True},
        ):
            with self.subTest(kwargs=kwargs):
                with self.assertRaises(UsageError):
                    run_ext.run_callback(ctx, qemu=True, **kwargs)

    def test_missing_elf_and_backend_error_map_to_environment_error(self) -> None:
        build_dir = self._make_build_dir("build_qemu_sf32lb52x_hcpu", with_elf=False)
        ctx = _make_ctx(self.project_dir, build_dir)
        with self.assertRaises(SdkEnvironmentError):
            run_ext.run_callback(ctx)

        with open(os.path.join(build_dir, "main.elf"), "wb") as handle:
            handle.write(b"\x7fELF")
        with mock.patch("sdk_py_actions.run_ext.find_qemu", side_effect=BackendError("missing qemu")):
            with self.assertRaises(SdkEnvironmentError) as caught:
                run_ext.run_callback(ctx)
        self.assertIn("missing qemu", str(caught.exception))

    # -- --build mode --------------------------------------------------------

    def test_jobs_without_build_raises_usage_error(self) -> None:
        build_dir = self._make_build_dir("build_sf32lb52-lcd_a128r16_hcpu")
        ctx = _make_ctx(self.project_dir, build_dir)
        with self.assertRaises(UsageError):
            run_ext.run_callback(ctx, port="COM8", jobs=4)

    def test_build_validates_options_before_invoking_scons(self) -> None:
        ctx = _make_ctx(self.project_dir, os.path.join(self.project_dir, "build"))
        with self.assertRaises(UsageError):
            run_ext.run_callback(ctx, device="sf32lb52-lcd_a128r16", build=True)
        ctx.runner.run.assert_not_called()

        with self.assertRaises(UsageError):
            run_ext.run_callback(
                ctx,
                device="sf32lb52-lcd_a128r16",
                build=True,
                qemu=True,
                port="COM8",
            )
        ctx.runner.run.assert_not_called()

    def test_build_rejects_absolute_path_device(self) -> None:
        abs_dir = self._make_build_dir("build_sf32lb52-lcd_a128r16_hcpu", absolute=True)
        ctx = _make_ctx(self.project_dir, abs_dir)
        with self.assertRaises(UsageError):
            run_ext.run_callback(ctx, device=abs_dir, build=True, qemu=True)
        ctx.runner.run.assert_not_called()

    def test_build_from_project_toml_then_runs_qemu_system(self) -> None:
        self._write_project_toml("sf32lb52-lcd_a128r16")
        build_dir = os.path.join(self.project_dir, "build_sf32lb52-lcd_a128r16_hcpu")
        ctx = _make_ctx(self.project_dir, build_dir)

        def fake_build(cmd, cwd=None):
            self._make_build_dir("build_sf32lb52-lcd_a128r16_hcpu")

        ctx.runner.run.side_effect = fake_build
        cfg = _make_board_cfg(display_kind="none")
        with (
            mock.patch.dict(
                os.environ,
                {"SIFLI_QEMU_DISPLAY": "", "SIFLI_QEMU_EXTRA_ARGS": ""},
                clear=False,
            ),
            mock.patch("sdk_py_actions.run_ext.derive_board_config", return_value=cfg) as derive,
            mock.patch("sdk_py_actions.run_ext.find_qemu", return_value="qemu-system-arm"),
            mock.patch("sdk_py_actions.run_ext.ensure_machine_supported"),
            mock.patch("sdk_py_actions.run_ext.subprocess.Popen") as popen,
        ):
            popen.return_value.wait.return_value = 0
            run_ext.run_callback(ctx, build=True, jobs=4, qemu=True)

        ctx.runner.run.assert_called_once_with(
            ["scons", "--board=sf32lb52-lcd_a128r16", "-j4"],
            cwd=self.project_dir,
        )
        derive.assert_called_once_with(os.path.realpath(build_dir), "sf32lb52-lcd_a128r16")
        cmd = popen.call_args[0][0]
        self.assertEqual(cmd[cmd.index("-display") + 1], "none")
        self.assertNotIn("-qmp", cmd)

    def test_build_does_not_fallback_to_stale_other_board_dir(self) -> None:
        stale_dir = self._make_build_dir("build_other_board_hcpu")
        ctx = _make_ctx(self.project_dir, stale_dir)
        with mock.patch("sdk_py_actions.run_ext.derive_board_config") as derive:
            with self.assertRaises(SdkEnvironmentError) as caught:
                run_ext.run_callback(ctx, device="sf32lb52-lcd_a128r16", build=True, qemu=True)
        derive.assert_not_called()
        ctx.runner.run.assert_called_once()
        cmd = ctx.runner.run.call_args[0][0]
        self.assertEqual(cmd[:2], ["scons", "--board=sf32lb52-lcd_a128r16"])
        self.assertIn("no build directory was found", str(caught.exception))
        self.assertIn("sf32lb52-lcd_a128r16", str(caught.exception))

    def test_extra_qemu_args_invalid_quotes_raises_usage_error(self) -> None:
        with mock.patch.dict(os.environ, {"SIFLI_QEMU_EXTRA_ARGS": '"unterminated'}, clear=False):
            with self.assertRaises(UsageError):
                run_ext._extra_qemu_args(())

    def test_invalid_protocol_direct_call_raises_usage_error(self) -> None:
        build_dir = self._make_build_dir("build_sf32lb52-lcd_a128r16_hcpu")
        ctx = _make_ctx(self.project_dir, build_dir)
        with self.assertRaises(UsageError):
            run_ext.run_callback(ctx, protocol="serial", port="COM8")

    def test_format_command_quotes_spaces(self) -> None:
        formatted = run_ext._format_command(["qemu-system-arm", "-kernel", "/tmp/my build/main.elf"])
        self.assertIn("/tmp/my build/main.elf", formatted)
        self.assertTrue('"/tmp/my build/main.elf"' in formatted or "'/tmp/my build/main.elf'" in formatted)

    # -- Interactive process handling ----------------------------------------

    def test_interactive_keyboard_interrupt_terminates_cleanly(self) -> None:
        proc = mock.Mock()
        proc.wait.side_effect = [KeyboardInterrupt(), 0]
        proc.poll.return_value = None
        with mock.patch("sdk_py_actions.run_ext.subprocess.Popen", return_value=proc):
            run_ext._run_interactive(["qemu-system-arm"], cwd=self.root)
        proc.terminate.assert_called_once()
        proc.kill.assert_not_called()

    def test_interactive_keyboard_interrupt_kills_after_timeout(self) -> None:
        proc = mock.Mock()
        proc.wait.side_effect = [
            KeyboardInterrupt(),
            subprocess.TimeoutExpired(cmd="qemu", timeout=5.0),
            0,
        ]
        proc.poll.return_value = None
        with mock.patch("sdk_py_actions.run_ext.subprocess.Popen", return_value=proc):
            run_ext._run_interactive(["qemu-system-arm"], cwd=self.root)
        proc.terminate.assert_called_once()
        proc.kill.assert_called_once()

    def test_interactive_nonzero_exit_raises_command_error(self) -> None:
        proc = mock.Mock()
        proc.wait.return_value = 2
        with mock.patch("sdk_py_actions.run_ext.subprocess.Popen", return_value=proc):
            with self.assertRaises(CommandExecutionError):
                run_ext._run_interactive(["qemu-system-arm"], cwd=self.root)

    def test_run_board_uses_separate_flash_and_console_ports_from_lab(self) -> None:
        sdk_root = os.path.realpath(os.path.join(self.root, "sdk"))
        home_dir = os.path.realpath(os.path.join(self.root, "home"))
        ws_dir = os.path.join(sdk_root, ".sifli")
        lab_dir = os.path.join(home_dir, ".sifli", "lab")
        os.makedirs(ws_dir, exist_ok=True)
        os.makedirs(lab_dir, exist_ok=True)
        build_dir = os.path.realpath(os.path.join(self.project_dir, "build_dual_uart_hcpu"))
        os.makedirs(build_dir, exist_ok=True)

        with open(os.path.join(ws_dir, "config.toml"), "w", encoding="utf-8") as handle:
            handle.write('board = "dual_uart"\n')
        with open(os.path.join(lab_dir, "lab.yaml"), "w", encoding="utf-8") as handle:
            handle.write(
                "testbed:\n"
                "  - id: dual_01\n"
                "    platform: dual_uart\n"
                "    console: {port: COM8, baud: 1000000}\n"
                "    flash: {method: sftool, port: COM12, baud: 1500000}\n"
            )

        ctx = _make_ctx(self.project_dir, build_dir)
        ctx.env = {"SIFLI_SDK_PATH": sdk_root, "HOME": home_dir, "USERPROFILE": home_dir}
        cli = _build_cli(ctx)
        with (
            mock.patch("sdk_py_actions.flash_ext.flash_uart") as flash_uart,
            mock.patch("sdk_py_actions.run_ext._run_interactive") as run_interactive,
        ):
            result = CliRunner().invoke(cli, ["run", "-m"])
        self.assertEqual(result.exit_code, 0, result.output)
        flash_uart.assert_called_once_with(ctx, build_dir=build_dir, port="COM12", baud=1500000)
        run_interactive.assert_called_once()
        cmd = run_interactive.call_args.args[0]
        self.assertIn("COM8", cmd)
        self.assertIn("1000000", cmd)

    def test_run_uart_monitor_without_console_port_raises_usage_error_before_flash_and_build(self) -> None:
        sdk_root = os.path.realpath(os.path.join(self.root, "sdk"))
        home_dir = os.path.realpath(os.path.join(self.root, "home"))
        ws_dir = os.path.join(sdk_root, ".sifli")
        lab_dir = os.path.join(home_dir, ".sifli", "lab")
        os.makedirs(ws_dir, exist_ok=True)
        os.makedirs(lab_dir, exist_ok=True)
        build_dir = os.path.realpath(os.path.join(self.project_dir, "build_uart_no_console_hcpu"))
        os.makedirs(build_dir, exist_ok=True)

        with open(os.path.join(ws_dir, "config.toml"), "w", encoding="utf-8") as handle:
            handle.write('board = "uart_no_console"\n')
        with open(os.path.join(lab_dir, "lab.yaml"), "w", encoding="utf-8") as handle:
            handle.write(
                "testbed:\n"
                "  - id: uart_nc_01\n"
                "    platform: uart_no_console\n"
                "    flash: {method: sftool, port: COM12, baud: 1500000}\n"
            )

        ctx = _make_ctx(self.project_dir, build_dir)
        ctx.env = {"SIFLI_SDK_PATH": sdk_root, "HOME": home_dir, "USERPROFILE": home_dir}
        cli = _build_cli(ctx)

        with (
            mock.patch("sdk_py_actions.flash_ext.flash_uart") as flash_uart,
            mock.patch("sdk_py_actions.run_ext._run_interactive") as run_interactive,
        ):
            result = CliRunner().invoke(cli, ["run", "-m"])
        self.assertNotEqual(result.exit_code, 0)
        self.assertIsInstance(result.exception, UsageError)
        self.assertIn("--monitor/-m", str(result.exception))
        self.assertIn("--port/-p", str(result.exception))
        flash_uart.assert_not_called()
        run_interactive.assert_not_called()

        with mock.patch("sdk_py_actions.flash_ext.flash_uart") as flash_uart:
            with self.assertRaises(UsageError) as caught:
                run_ext.run_callback(ctx, build=True, monitor=True)
        self.assertIn("--monitor/-m", str(caught.exception))
        self.assertIn("--port/-p", str(caught.exception))
        ctx.runner.run.assert_not_called()
        flash_uart.assert_not_called()

    def test_run_qemu_ignores_workspace_board_transport_and_port(self) -> None:
        sdk_root = os.path.realpath(os.path.join(self.root, "sdk"))
        ws_dir = os.path.join(sdk_root, ".sifli")
        os.makedirs(ws_dir, exist_ok=True)
        build_dir = os.path.realpath(os.path.join(self.project_dir, "build_sf32lb52-lcd_a128r16_hcpu"))
        os.makedirs(build_dir, exist_ok=True)
        with open(os.path.join(build_dir, "main.elf"), "wb") as handle:
            handle.write(b"elf")
        with open(os.path.join(ws_dir, "config.toml"), "w", encoding="utf-8") as handle:
            handle.write('board = "sf32lb52-lcd_a128r16"\ntransport = "uart"\nport = "COM8"\nbaud = 921600\n')

        ctx = _make_ctx(self.project_dir, build_dir)
        ctx.env = {"SIFLI_SDK_PATH": sdk_root}
        cli = _build_cli(ctx)
        with (
            mock.patch("sdk_py_actions.run_ext.derive_board_config") as derive_cfg,
            mock.patch("sdk_py_actions.run_ext.find_qemu", return_value="qemu-system-arm"),
            mock.patch("sdk_py_actions.run_ext.ensure_machine_supported"),
            mock.patch("sdk_py_actions.run_ext._run_interactive") as run_interactive,
        ):
            derive_cfg.return_value = mock.Mock(
                machine="sf32lb52x", display_kind="none"
            )
            with mock.patch(
                "sdk_py_actions.run_ext.build_qemu_system_command",
                return_value=["qemu-system-arm", "-M", "sf32lb52x"],
            ):
                result = CliRunner().invoke(cli, ["run", "--qemu"])
        self.assertEqual(result.exit_code, 0, result.output)
        run_interactive.assert_called_once()

    def test_run_board_jlink_with_console_monitor_from_lab(self) -> None:
        sdk_root = os.path.realpath(os.path.join(self.root, "sdk"))
        home_dir = os.path.realpath(os.path.join(self.root, "home"))
        ws_dir = os.path.join(sdk_root, ".sifli")
        lab_dir = os.path.join(home_dir, ".sifli", "lab")
        os.makedirs(ws_dir, exist_ok=True)
        os.makedirs(lab_dir, exist_ok=True)
        build_dir = os.path.realpath(os.path.join(self.project_dir, "build_fpga_hcpu"))
        os.makedirs(build_dir, exist_ok=True)

        with open(os.path.join(ws_dir, "config.toml"), "w", encoding="utf-8") as handle:
            handle.write('board = "fpga"\n')
        with open(os.path.join(lab_dir, "lab.yaml"), "w", encoding="utf-8") as handle:
            handle.write(
                "testbed:\n"
                "  - id: fpga_01\n"
                "    platform: fpga\n"
                "    console: {port: COM27, baud: 1000000}\n"
                "    flash: {method: jlink}\n"
            )

        ctx = _make_ctx(self.project_dir, build_dir)
        ctx.env = {"SIFLI_SDK_PATH": sdk_root, "HOME": home_dir, "USERPROFILE": home_dir}
        cli = _build_cli(ctx)
        with (
            mock.patch("sdk_py_actions.flash_ext.flash_jlink") as flash_jlink,
            mock.patch("sdk_py_actions.run_ext._run_interactive") as run_interactive,
        ):
            result = CliRunner().invoke(cli, ["run", "-m"])
        self.assertEqual(result.exit_code, 0, result.output)
        flash_jlink.assert_called_once_with(ctx, build_dir=build_dir)
        run_interactive.assert_called_once()
        cmd = run_interactive.call_args.args[0]
        self.assertIn("COM27", cmd)
        self.assertIn("1000000", cmd)

    def test_run_build_dir_switch_without_d_isolates_old_board_port(self) -> None:
        sdk_root = os.path.realpath(os.path.join(self.root, "sdk"))
        home_dir = os.path.realpath(os.path.join(self.root, "home"))
        ws_dir = os.path.join(sdk_root, ".sifli")
        lab_dir = os.path.join(home_dir, ".sifli", "lab")
        os.makedirs(ws_dir, exist_ok=True)
        os.makedirs(lab_dir, exist_ok=True)
        other_build = os.path.realpath(os.path.join(self.project_dir, "build_other_board_hcpu"))
        os.makedirs(other_build, exist_ok=True)

        with open(os.path.join(ws_dir, "config.toml"), "w", encoding="utf-8") as handle:
            handle.write('board = "board_a"\ntransport = "uart"\nport = "COM8"\nbaud = 921600\n')
        with open(os.path.join(lab_dir, "lab.yaml"), "w", encoding="utf-8") as handle:
            handle.write(
                "testbed:\n"
                "  - id: other_01\n"
                "    platform: other_board\n"
                "    console: {port: COM46, baud: 1000000}\n"
                "    flash: {method: sftool, port: COM47, baud: 1500000}\n"
            )

        ctx = _make_ctx(self.project_dir, other_build)
        ctx.env = {"SIFLI_SDK_PATH": sdk_root, "HOME": home_dir, "USERPROFILE": home_dir}
        cli = _build_cli(ctx)
        with (
            mock.patch("sdk_py_actions.flash_ext.flash_uart") as flash_uart,
            mock.patch("sdk_py_actions.run_ext._run_interactive") as run_interactive,
        ):
            result = CliRunner().invoke(cli, ["run", "-m"])
        self.assertEqual(result.exit_code, 0, result.output)
        flash_uart.assert_called_once_with(ctx, build_dir=other_build, port="COM47", baud=1500000)
        cmd = run_interactive.call_args.args[0]
        self.assertIn("COM46", cmd)
        self.assertIn("1000000", cmd)


if __name__ == "__main__":
    unittest.main()
