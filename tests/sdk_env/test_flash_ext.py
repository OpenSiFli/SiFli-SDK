#!/usr/bin/env python
#
# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
#
# SPDX-License-Identifier: Apache-2.0
"""Host-side unit tests for ``sdk.py flash`` CLI aliases and build dir lookup."""

from __future__ import annotations

import logging
import os
import sys
import tempfile
import unittest
from unittest import mock

import click
from click.testing import CliRunner

ROOT = os.path.realpath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "tools"))

from sdk_py_actions import flash_ext  # noqa: E402
from sdk_py_actions.cli.context import SdkConfig  # noqa: E402
from sdk_py_actions.cli.context import SdkContext  # noqa: E402
from sdk_py_actions.cli.registry import CommandRegistry  # noqa: E402
from sdk_py_actions.errors import EnvironmentError as SdkEnvironmentError  # noqa: E402
from sdk_py_actions.errors import UsageError  # noqa: E402


def _make_ctx(project_dir: str, build_dir: str, env: dict[str, str] | None = None) -> SdkContext:
    return SdkContext(
        project_dir=project_dir,
        build_dir=build_dir,
        env={} if env is None else env,
        logger=logging.getLogger("test_flash_ext"),
        runner=mock.Mock(),
        config=SdkConfig(),
    )


def _build_cli(ctx: SdkContext):
    registry = CommandRegistry(api_version=2)
    flash_ext.register(registry)

    def _root():
        click.get_current_context().ensure_object(dict)["sdk_context"] = ctx

    return registry.build_click(_root, "sdk")


class FlashExtTests(unittest.TestCase):
    def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory()
        self.project_dir = os.path.join(self._tmp.name, "project")
        self.build_dir = os.path.join(self.project_dir, "build_sf32lb56-lcd_n16r12n1_hcpu")
        os.makedirs(self.build_dir, exist_ok=True)
        self.build_dir = os.path.realpath(self.build_dir)

    def tearDown(self) -> None:
        self._tmp.cleanup()

    def test_cli_help_lists_transport_and_legacy_aliases(self) -> None:
        ctx = _make_ctx(self.project_dir, self.build_dir)
        cli = _build_cli(ctx)
        result = CliRunner().invoke(cli, ["flash", "--help"])
        self.assertEqual(result.exit_code, 0, result.output)
        self.assertIn("-t, -u, --transport, --protocol", result.output)
        self.assertIn("-d, --device, --board", result.output)

    def test_cli_transport_short_and_long_aliases_select_jlink(self) -> None:
        ctx = _make_ctx(self.project_dir, self.build_dir)
        cli = _build_cli(ctx)
        for flag in ("-t", "--transport", "-u", "--protocol"):
            with (
                self.subTest(flag=flag),
                mock.patch("sdk_py_actions.flash_ext.flash_jlink") as flash_jlink,
            ):
                result = CliRunner().invoke(
                    cli, ["flash", "-d", "sf32lb56-lcd_n16r12n1_hcpu", flag, "jlink"]
                )
                self.assertEqual(result.exit_code, 0, result.output)
                flash_jlink.assert_called_once_with(ctx, build_dir=self.build_dir)

    def test_cli_legacy_protocol_uart_calls_flash_uart(self) -> None:
        ctx = _make_ctx(self.project_dir, self.build_dir)
        cli = _build_cli(ctx)
        with mock.patch("sdk_py_actions.flash_ext.flash_uart") as flash_uart:
            result = CliRunner().invoke(
                cli,
                ["flash", "-d", "sf32lb56-lcd_n16r12n1_hcpu", "--protocol", "uart", "-p", "COM8"],
            )
        self.assertEqual(result.exit_code, 0, result.output)
        flash_uart.assert_called_once_with(
            ctx, build_dir=self.build_dir, port="COM8", baud=1000000
        )

    def test_cli_device_board_name_resolves_hcpu_suffix(self) -> None:
        ctx = _make_ctx(self.project_dir, os.path.join(self.project_dir, "build"))
        cli = _build_cli(ctx)
        for flag in ("-d", "--board"):
            with (
                self.subTest(flag=flag),
                mock.patch("sdk_py_actions.flash_ext.flash_jlink") as flash_jlink,
            ):
                result = CliRunner().invoke(
                    cli, ["flash", flag, "sf32lb56-lcd_n16r12n1", "-t", "jlink"]
                )
                self.assertEqual(result.exit_code, 0, result.output)
                flash_jlink.assert_called_once_with(ctx, build_dir=self.build_dir)

    def test_cli_device_prefers_exact_build_dir_over_hcpu_fallback(self) -> None:
        exact = os.path.realpath(os.path.join(self.project_dir, "build_custom_board"))
        os.makedirs(exact, exist_ok=True)
        os.makedirs(os.path.join(self.project_dir, "build_custom_board_hcpu"), exist_ok=True)
        ctx = _make_ctx(self.project_dir, os.path.join(self.project_dir, "build"))
        cli = _build_cli(ctx)
        with mock.patch("sdk_py_actions.flash_ext.flash_jlink") as flash_jlink:
            result = CliRunner().invoke(cli, ["flash", "-d", "custom_board", "-t", "jlink"])
        self.assertEqual(result.exit_code, 0, result.output)
        flash_jlink.assert_called_once_with(ctx, build_dir=exact)

    def test_cli_device_with_core_suffix_does_not_append_hcpu(self) -> None:
        ctx = _make_ctx(self.project_dir, os.path.join(self.project_dir, "build"))
        cli = _build_cli(ctx)
        for suffix in ("_hcpu", "_lcpu", "_acpu"):
            os.makedirs(
                os.path.join(self.project_dir, f"build_missing_board{suffix}_hcpu"),
                exist_ok=True,
            )
            with (
                self.subTest(suffix=suffix),
                mock.patch("sdk_py_actions.flash_ext.flash_jlink") as flash_jlink,
            ):
                result = CliRunner().invoke(
                    cli, ["flash", "-d", f"missing_board{suffix}", "-t", "jlink"]
                )
                flash_jlink.assert_not_called()
                self.assertNotEqual(result.exit_code, 0)
                self.assertIsInstance(result.exception, SdkEnvironmentError)
                self.assertIn("Cannot find build directory", str(result.exception))

    def test_cli_empty_device_raises_usage_error(self) -> None:
        ctx = _make_ctx(self.project_dir, self.build_dir)
        cli = _build_cli(ctx)
        for flag in ("-d", "--board"):
            with (
                self.subTest(flag=flag),
                mock.patch("sdk_py_actions.flash_ext.flash_jlink") as flash_jlink,
            ):
                result = CliRunner().invoke(cli, ["flash", flag, "", "-t", "jlink"])
                flash_jlink.assert_not_called()
                self.assertNotEqual(result.exit_code, 0)
                self.assertIsInstance(result.exception, UsageError)
                self.assertIn("cannot be empty", str(result.exception))

    def test_cli_uses_workspace_and_lab_and_isolates_switched_board(self) -> None:
        sdk_root = os.path.realpath(os.path.join(self._tmp.name, "sdk"))
        home_dir = os.path.realpath(os.path.join(self._tmp.name, "home"))
        ws_dir = os.path.join(sdk_root, ".sifli")
        lab_dir = os.path.join(home_dir, ".sifli", "lab")
        os.makedirs(ws_dir, exist_ok=True)
        os.makedirs(lab_dir, exist_ok=True)
        other_build = os.path.realpath(os.path.join(self.project_dir, "build_other_board_hcpu"))
        os.makedirs(other_build, exist_ok=True)

        with open(os.path.join(ws_dir, "config.toml"), "w", encoding="utf-8") as handle:
            handle.write('board = "sf32lb56-lcd_n16r12n1"\ntransport = "uart"\nport = "COM8"\nbaud = 921600\n')
        with open(os.path.join(lab_dir, "lab.yaml"), "w", encoding="utf-8") as handle:
            handle.write(
                "testbed:\n"
                "  - id: other_01\n"
                "    platform: other_board\n"
                "    console: {port: COM46, baud: 1000000}\n"
                "    flash: {method: sftool, port: COM47, baud: 1500000}\n"
            )

        ctx = _make_ctx(
            self.project_dir,
            self.build_dir,
            env={"SIFLI_SDK_PATH": sdk_root, "HOME": home_dir, "USERPROFILE": home_dir},
        )
        cli = _build_cli(ctx)

        # Default target uses workspace config
        with mock.patch("sdk_py_actions.flash_ext.flash_uart") as flash_uart:
            result = CliRunner().invoke(cli, ["flash"])
        self.assertEqual(result.exit_code, 0, result.output)
        flash_uart.assert_called_once_with(ctx, build_dir=self.build_dir, port="COM8", baud=921600)

        # Explicit -d other_board switches to lab.yaml for other_board without leaking COM8
        with mock.patch("sdk_py_actions.flash_ext.flash_uart") as flash_uart:
            result = CliRunner().invoke(cli, ["flash", "-d", "other_board"])
        self.assertEqual(result.exit_code, 0, result.output)
        flash_uart.assert_called_once_with(ctx, build_dir=other_build, port="COM47", baud=1500000)

    def test_cli_build_dir_switch_without_d_isolates_old_board_port(self) -> None:
        sdk_root = os.path.realpath(os.path.join(self._tmp.name, "sdk"))
        home_dir = os.path.realpath(os.path.join(self._tmp.name, "home"))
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

        ctx = _make_ctx(
            self.project_dir,
            other_build,
            env={"SIFLI_SDK_PATH": sdk_root, "HOME": home_dir, "USERPROFILE": home_dir},
        )
        cli = _build_cli(ctx)
        with mock.patch("sdk_py_actions.flash_ext.flash_uart") as flash_uart:
            result = CliRunner().invoke(cli, ["flash"])
        self.assertEqual(result.exit_code, 0, result.output)
        flash_uart.assert_called_once_with(ctx, build_dir=other_build, port="COM47", baud=1500000)


if __name__ == "__main__":
    unittest.main()
