#!/usr/bin/env python
#
# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
#
# SPDX-License-Identifier: Apache-2.0
"""Host-side unit tests for ``sdk_py_actions.target_config`` and ``set-target``."""

from __future__ import annotations

import logging
import os
import sys
import tempfile
import tomllib
import unittest
from unittest import mock

import click
from click.testing import CliRunner

ROOT = os.path.realpath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "tools"))

from sdk_py_actions import core_ext  # noqa: E402
from sdk_py_actions import ptab_ext  # noqa: E402
from sdk_py_actions import target_config  # noqa: E402
from sdk_py_actions.cli.context import SdkConfig  # noqa: E402
from sdk_py_actions.cli.context import SdkContext  # noqa: E402
from sdk_py_actions.cli.registry import CommandRegistry  # noqa: E402
from sdk_py_actions.errors import EnvironmentError as SdkEnvironmentError  # noqa: E402
from sdk_py_actions.errors import FatalError  # noqa: E402
from sdk_py_actions.errors import UsageError  # noqa: E402


def _make_ctx(project_dir: str, env: dict[str, str]) -> SdkContext:
    build_dir = os.path.join(project_dir, "build")
    return SdkContext(
        project_dir=project_dir,
        build_dir=build_dir,
        env=env,
        logger=logging.getLogger("test_target_config"),
        runner=mock.Mock(),
        config=SdkConfig(),
    )


def _build_core_cli(ctx: SdkContext):
    registry = CommandRegistry(api_version=2)
    core_ext.register(registry)

    def _root():
        click.get_current_context().ensure_object(dict)["sdk_context"] = ctx

    return registry.build_click(_root, "sdk")


def _write_text(path: str, content: str) -> str:
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as handle:
        handle.write(content)
    return path


class TargetConfigTests(unittest.TestCase):
    def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory()
        self.sdk_root = os.path.realpath(os.path.join(self._tmp.name, "sdk"))
        self.project_dir = os.path.realpath(os.path.join(self.sdk_root, "example", "demo", "project"))
        self.home_dir = os.path.realpath(os.path.join(self._tmp.name, "home"))
        os.makedirs(self.project_dir, exist_ok=True)
        os.makedirs(self.home_dir, exist_ok=True)
        self.env = {
            "SIFLI_SDK_PATH": self.sdk_root,
            "HOME": self.home_dir,
            "USERPROFILE": self.home_dir,
        }

    def tearDown(self) -> None:
        self._tmp.cleanup()

    def test_normalize_board_base_strips_known_core_suffixes(self) -> None:
        self.assertEqual(target_config.normalize_board_base("sf32lb52-lcd_a128r16_hcpu"), "sf32lb52-lcd_a128r16")
        self.assertEqual(target_config.normalize_board_base("sf32lb52-lcd_a128r16_lcpu"), "sf32lb52-lcd_a128r16")
        self.assertEqual(target_config.normalize_board_base("sf32lb57-hdk_acpu"), "sf32lb57-hdk")
        self.assertEqual(target_config.normalize_board_base("  sf32lb52-lcd_a128r16  "), "sf32lb52-lcd_a128r16")

    def test_read_project_config_missing_file_returns_none_fields(self) -> None:
        self.assertEqual(
            target_config.read_project_config(self.project_dir),
            {"board": None, "board_search_path": None},
        )

    def test_write_project_config_preserves_unknown_keys_and_board(self) -> None:
        path = _write_text(
            os.path.join(self.project_dir, ".project.toml"),
            'board = "old_board"\ncustom_key = "keep_me"\n',
        )
        target_config.write_project_config(self.project_dir, board="new_board", board_search_path=None)
        target_config.write_project_config(self.project_dir, board=None, board_search_path="boards")

        with open(path, "rb") as handle:
            data = tomllib.load(handle)
        self.assertEqual(data["board"], "new_board")
        self.assertEqual(data["board_search_path"], "boards")
        self.assertEqual(data["custom_key"], "keep_me")

    def test_write_project_config_refuses_to_overwrite_corrupt_file(self) -> None:
        path = os.path.join(self.project_dir, ".project.toml")
        corrupt = b"board = [unclosed\n"
        with open(path, "wb") as handle:
            handle.write(corrupt)

        with self.assertRaises(FatalError):
            target_config.write_project_config(self.project_dir, board="new_board", board_search_path=None)

        with open(path, "rb") as handle:
            self.assertEqual(handle.read(), corrupt)

    def test_write_toml_atomic_cleans_temp_file_on_dump_error(self) -> None:
        path = os.path.join(self.project_dir, ".project.toml")
        with mock.patch("sdk_py_actions.target_config.tomli_w.dump", side_effect=TypeError("bad value")):
            with self.assertRaises(TypeError):
                target_config.write_toml_atomic(path, {"board": "x"})

        self.assertEqual(os.listdir(self.project_dir), [])

    def test_read_toml_file_and_callers_strict_on_invalid_toml(self) -> None:
        path = _write_text(os.path.join(self.project_dir, ".project.toml"), "board = [unclosed\n")
        with self.assertRaises(FatalError):
            target_config.read_toml_file(path, strict=True)
        with self.assertRaises(FatalError):
            core_ext._read_project_config(self.project_dir)
        with self.assertRaises(FatalError):
            ptab_ext._read_project_config(self.project_dir)
        self.assertEqual(target_config.read_toml_file(path, strict=False), {})

    def test_precedence_cli_over_project_over_workspace_over_env(self) -> None:
        env = dict(self.env, MENUCONFIG_BOARD="env_board", MENUCONFIG_BOARD_SEARCH_PATH="env_path")
        # Env only
        self.assertEqual(
            target_config.resolve_board_options(self.project_dir, env=env),
            ("env_board", "env_path"),
        )
        # Workspace overrides env
        _write_text(
            os.path.join(self.sdk_root, ".sifli", "config.toml"),
            'board = "ws_board"\nboard_search_path = "ws_path"\n',
        )
        self.assertEqual(
            target_config.resolve_board_options(self.project_dir, env=env),
            ("ws_board", "ws_path"),
        )
        # Project overrides workspace
        _write_text(
            os.path.join(self.project_dir, ".project.toml"),
            'board = "proj_board"\nboard_search_path = "proj_path"\n',
        )
        self.assertEqual(
            target_config.resolve_board_options(self.project_dir, env=env),
            ("proj_board", "proj_path"),
        )
        # CLI overrides project
        self.assertEqual(
            target_config.resolve_board_options(
                self.project_dir, board="cli_board", board_search_path="cli_path", env=env
            ),
            ("cli_board", "cli_path"),
        )

    def test_build_cli_respects_workspace_over_menuconfig_env(self) -> None:
        _write_text(
            os.path.join(self.sdk_root, ".sifli", "config.toml"),
            'board = "ws_board"\nboard_search_path = "ws_boards"\n',
        )
        env = dict(self.env, MENUCONFIG_BOARD="env_board", MENUCONFIG_BOARD_SEARCH_PATH="env_boards")
        ctx = _make_ctx(self.project_dir, env)
        cli = _build_core_cli(ctx)
        with mock.patch.dict(os.environ, env, clear=False):
            result = CliRunner().invoke(cli, ["build", "-j", "4"])
        self.assertEqual(result.exit_code, 0, result.output)
        ctx.runner.run.assert_called_once_with(
            ["scons", "--board=ws_board", "--board_search_path=ws_boards", "-j4"],
            cwd=self.project_dir,
        )

    def test_infer_default_build_dir_precedence_and_all_core_suffixes(self) -> None:
        default_dir = os.path.join(self.project_dir, "build")
        self.assertEqual(target_config.infer_default_build_dir(self.project_dir, self.env), default_dir)

        env_with_board = dict(self.env, MENUCONFIG_BOARD="env_board_lcpu")
        self.assertEqual(
            target_config.infer_default_build_dir(self.project_dir, env_with_board),
            os.path.join(self.project_dir, "build_env_board_lcpu"),
        )

        ws_path = _write_text(
            os.path.join(self.sdk_root, ".sifli", "config.toml"),
            'board = "ws_board_acpu"\n',
        )
        self.assertEqual(
            target_config.infer_default_build_dir(self.project_dir, env_with_board),
            os.path.join(self.project_dir, "build_ws_board_acpu"),
        )

        proj_path = _write_text(
            os.path.join(self.project_dir, ".project.toml"),
            'board = "sf32lb52-lcd_a128r16"\n',
        )
        self.assertEqual(
            target_config.infer_default_build_dir(self.project_dir, env_with_board),
            os.path.join(self.project_dir, "build_sf32lb52-lcd_a128r16_hcpu"),
        )

        _write_text(proj_path, "board = [unclosed\n")
        self.assertEqual(
            target_config.infer_default_build_dir(self.project_dir, env_with_board),
            os.path.join(self.project_dir, "build_ws_board_acpu"),
        )
        os.unlink(ws_path)
        _write_text(proj_path, 'board = "   "\n')
        self.assertEqual(
            target_config.infer_default_build_dir(self.project_dir, self.env),
            default_dir,
        )

    def test_set_target_workspace_default_partial_update_and_clear_stale_board_settings(self) -> None:
        ctx = _make_ctx(self.project_dir, self.env)
        cli = _build_core_cli(ctx)
        ws_path = os.path.join(self.sdk_root, ".sifli", "config.toml")

        res = CliRunner().invoke(
            cli,
            [
                "set-target",
                "board_a",
                "--board-search-path",
                "custom_boards",
                "--lab-config",
                "lab.yaml",
                "--testbed",
                "board_a_01",
                "-t",
                "uart",
                "-p",
                "COM8",
                "-b",
                "921600",
            ],
        )
        self.assertEqual(res.exit_code, 0, res.output)
        self.assertTrue(os.path.isfile(ws_path))
        self.assertFalse(os.path.exists(os.path.join(self.project_dir, ".project.toml")))

        # Inject a custom unknown key to verify non-board keys are preserved
        with open(ws_path, "a", encoding="utf-8") as f:
            f.write('custom_note = "keep-me"\n')

        # Partial update keeps board, testbed, and other settings
        res = CliRunner().invoke(cli, ["set-target", "-p", "COM9"])
        self.assertEqual(res.exit_code, 0, res.output)
        cfg = target_config.load_target_config(self.project_dir, self.env)
        self.assertEqual(cfg.board, "board_a")
        self.assertEqual(cfg.testbed, "board_a_01")
        self.assertEqual(cfg.transport, "uart")
        self.assertEqual(cfg.port, "COM9")
        self.assertEqual(cfg.baud, 921600)

        # Switching core suffix only (same base board) retains board-scoped settings
        res = CliRunner().invoke(cli, ["set-target", "board_a_lcpu"])
        self.assertEqual(res.exit_code, 0, res.output)
        self.assertNotIn("cleared stale", res.output)
        cfg = target_config.load_target_config(self.project_dir, self.env)
        self.assertEqual(cfg.board, "board_a_lcpu")
        self.assertEqual(cfg.testbed, "board_a_01")
        self.assertEqual(cfg.transport, "uart")
        self.assertEqual(cfg.port, "COM9")
        self.assertEqual(cfg.baud, 921600)

        # Switching base board clears all stale board-scoped settings, keeping workspace keys
        res = CliRunner().invoke(cli, ["set-target", "board_b"])
        self.assertEqual(res.exit_code, 0, res.output)
        self.assertIn("(cleared stale testbed, transport, port, baud)", res.output)
        self.assertNotIn("retained", res.output)
        cfg = target_config.load_target_config(self.project_dir, self.env)
        self.assertEqual(cfg.board, "board_b")
        self.assertEqual(cfg.board_search_path, "custom_boards")
        self.assertEqual(cfg.lab_config, "lab.yaml")
        self.assertIsNone(cfg.testbed)
        self.assertIsNone(cfg.transport)
        self.assertIsNone(cfg.port)
        self.assertIsNone(cfg.baud)
        raw = target_config.read_toml_file(ws_path, strict=True)
        self.assertEqual(raw.get("custom_note"), "keep-me")
        for key in ("testbed", "transport", "port", "baud"):
            self.assertNotIn(key, raw)

        # Set board-scoped keys again, then switch base board with explicit -t override
        res = CliRunner().invoke(
            cli,
            ["set-target", "--testbed", "board_b_01", "-t", "uart", "-p", "COM10", "-b", "1000000"],
        )
        self.assertEqual(res.exit_code, 0, res.output)
        res = CliRunner().invoke(cli, ["set-target", "board_c", "-t", "jlink"])
        self.assertEqual(res.exit_code, 0, res.output)
        self.assertIn("(cleared stale testbed, port, baud)", res.output)
        cfg = target_config.load_target_config(self.project_dir, self.env)
        self.assertEqual(cfg.board, "board_c")
        self.assertEqual(cfg.transport, "jlink")
        self.assertIsNone(cfg.testbed)
        self.assertIsNone(cfg.port)
        self.assertIsNone(cfg.baud)
        raw = target_config.read_toml_file(ws_path, strict=True)
        for key in ("testbed", "port", "baud"):
            self.assertNotIn(key, raw)

        # --clear removes workspace config
        res = CliRunner().invoke(cli, ["set-target", "--clear"])
        self.assertEqual(res.exit_code, 0, res.output)
        self.assertFalse(os.path.exists(ws_path))

    def test_set_target_local_writes_and_clears_project_toml(self) -> None:
        ctx = _make_ctx(self.project_dir, self.env)
        cli = _build_core_cli(ctx)
        proj_path = os.path.join(self.project_dir, ".project.toml")
        ws_path = os.path.join(self.sdk_root, ".sifli", "config.toml")

        res = CliRunner().invoke(cli, ["set-target", "proj_board", "--local"])
        self.assertEqual(res.exit_code, 0, res.output)
        self.assertTrue(os.path.isfile(proj_path))
        self.assertFalse(os.path.exists(ws_path))

        res = CliRunner().invoke(cli, ["set-target", "--clear", "--local"])
        self.assertEqual(res.exit_code, 0, res.output)
        self.assertFalse(os.path.exists(proj_path))

    def test_set_target_show_displays_sources_and_lab_match(self) -> None:
        lab_path = _write_text(
            os.path.join(self.home_dir, ".sifli", "lab", "lab.yaml"),
            (
                "testbed:\n"
                "  - id: board_a_01\n"
                "    platform: board_a\n"
                "    console: {port: COM8, baud: 1000000}\n"
                "    flash: {method: sftool, port: COM12, baud: 1500000}\n"
            ),
        )
        ws_path = _write_text(
            os.path.join(self.sdk_root, ".sifli", "config.toml"),
            'board = "board_a"\n',
        )
        ctx = _make_ctx(self.project_dir, self.env)
        cli = _build_core_cli(ctx)
        res = CliRunner().invoke(cli, ["set-target", "--show"])
        self.assertEqual(res.exit_code, 0, res.output)
        self.assertIn(f"Board            : board_a  [{ws_path}]", res.output)
        self.assertIn(f"Lab match        : board_a_01  [{lab_path}]", res.output)
        self.assertIn(f"Transport        : uart  [{lab_path}]", res.output)
        self.assertIn(f"Flash port/baud  : COM12 @ 1500000  [{lab_path}]", res.output)
        self.assertIn(f"Console port/baud: COM8 @ 1000000  [{lab_path}]", res.output)

        # When baud comes from a different layer than port, both sources are displayed
        _write_text(ws_path, 'board = "board_a"\nbaud = 921600\n')
        res = CliRunner().invoke(cli, ["set-target", "--show"])
        self.assertEqual(res.exit_code, 0, res.output)
        self.assertIn(
            f"Flash port/baud  : COM12 @ 921600  [port: {lab_path}; baud: {ws_path}]",
            res.output,
        )
        self.assertIn(
            f"Console port/baud: COM8 @ 921600  [port: {lab_path}; baud: {ws_path}]",
            res.output,
        )

        # When port is unset (e.g. jlink with no flash port), baud source is still shown
        _write_text(
            lab_path,
            (
                "testbed:\n"
                "  - id: board_a_01\n"
                "    platform: board_a\n"
                "    flash: {method: jlink}\n"
            ),
        )
        _write_text(ws_path, 'board = "board_a"\n')
        res = CliRunner().invoke(cli, ["set-target", "--show"])
        self.assertEqual(res.exit_code, 0, res.output)
        self.assertIn("Flash port/baud  : (not set) @ 1000000  [baud: default]", res.output)
        self.assertIn("Console port/baud: (not set) @ 1000000  [baud: default]", res.output)

    def test_fullclean_uses_workspace_config_and_ignores_env(self) -> None:
        ws_build = os.path.join(self.project_dir, "build_ws_board_hcpu")
        env_build = os.path.join(self.project_dir, "build_env_board_hcpu")
        os.makedirs(ws_build, exist_ok=True)
        os.makedirs(env_build, exist_ok=True)

        # Env alone must NOT trigger deletion
        ctx_env = _make_ctx(self.project_dir, dict(self.env, MENUCONFIG_BOARD="env_board"))
        with self.assertRaises(UsageError):
            core_ext.fullclean_callback(ctx_env)
        self.assertTrue(os.path.isdir(env_build))

        # Workspace config deletes ws_build only
        _write_text(os.path.join(self.sdk_root, ".sifli", "config.toml"), 'board = "ws_board"\n')
        core_ext.fullclean_callback(ctx_env)
        self.assertFalse(os.path.exists(ws_build))
        self.assertTrue(os.path.isdir(env_build))

    def test_lab_config_resolution_ignores_sifli_test_binding_env(self) -> None:
        custom_lab = _write_text(
            os.path.join(self._tmp.name, "env_lab.yaml"),
            "testbed:\n  - id: env_tb\n    platform: board_a\n",
        )
        default_lab = _write_text(
            os.path.join(self.home_dir, ".sifli", "lab", "lab.yaml"),
            "testbed:\n  - id: default_tb\n    platform: board_a\n",
        )
        env = dict(self.env, SIFLI_TEST_BINDING=custom_lab)
        cfg = target_config.load_target_config(self.project_dir, env)
        path, explicit = target_config.resolve_lab_config_path(self.project_dir, cfg, env)
        self.assertEqual(path, default_lab)
        self.assertFalse(explicit)

    def test_lab_config_bare_filename_and_directory_and_missing_explicit(self) -> None:
        # Bare filename falls back to ~/.sifli/lab/<name>
        alt_lab = _write_text(
            os.path.join(self.home_dir, ".sifli", "lab", "bootrom.yaml"),
            "testbed:\n  - id: tb_boot\n    platform: board_a\n",
        )
        _write_text(
            os.path.join(self.sdk_root, ".sifli", "config.toml"),
            'board = "board_a"\nlab_config = "bootrom.yaml"\n',
        )
        cfg = target_config.load_target_config(self.project_dir, self.env)
        path, explicit = target_config.resolve_lab_config_path(self.project_dir, cfg, self.env)
        self.assertEqual(path, alt_lab)
        self.assertTrue(explicit)

        # Directory path appends lab.yaml
        lab_dir = os.path.join(self._tmp.name, "labdir")
        dir_lab = _write_text(os.path.join(lab_dir, "lab.yaml"), "testbed: []\n")
        _write_text(
            os.path.join(self.project_dir, ".project.toml"),
            f'lab_config = "{lab_dir.replace(os.sep, "/")}"\n',
        )
        cfg = target_config.load_target_config(self.project_dir, self.env)
        path, explicit = target_config.resolve_lab_config_path(self.project_dir, cfg, self.env)
        self.assertEqual(os.path.realpath(path), os.path.realpath(dir_lab))
        self.assertTrue(explicit)

        # Missing explicit lab_config raises SdkEnvironmentError
        _write_text(os.path.join(self.project_dir, ".project.toml"), 'lab_config = "missing.yaml"\n')
        with self.assertRaises(SdkEnvironmentError):
            target_config.resolve_hardware(
                self.project_dir,
                self.env,
                board_name="board_a",
                switched_board=False,
            )

    def test_lab_ambiguity_disambiguation_uartburn_and_descriptor_errors(self) -> None:
        lab_path = _write_text(
            os.path.join(self.home_dir, ".sifli", "lab", "lab.yaml"),
            (
                "testbed:\n"
                "  - id: dup_1\n"
                "    platform: dup_board\n"
                "    console: {port: COM1}\n"
                "    flash: {method: sftool}\n"
                "  - id: dup_2\n"
                "    platform: dup_board\n"
                "    console: {port: COM2}\n"
                "    flash: {method: jlink}\n"
                "  - id: burn_tb\n"
                "    platform: burn_board\n"
                "    console: {port: COM3}\n"
                "    flash: {method: uartburn}\n"
                "  - id: desc_tb\n"
                "    platform: desc_board\n"
                "    console: {port: serial-A}\n"
                "    flash: {method: sftool}\n"
            ),
        )
        # Ambiguity raises UsageError listing both IDs
        with self.assertRaises(UsageError) as caught:
            target_config.resolve_hardware(
                self.project_dir, self.env, board_name="dup_board", switched_board=False
            )
        self.assertIn("dup_1", str(caught.exception))
        self.assertIn("dup_2", str(caught.exception))

        # Selecting testbed resolves ambiguity
        _write_text(
            os.path.join(self.sdk_root, ".sifli", "config.toml"),
            'board = "dup_board"\ntestbed = "dup_2"\n',
        )
        hw = target_config.resolve_hardware(
            self.project_dir, self.env, board_name="dup_board", switched_board=False
        )
        self.assertEqual(hw.transport, "jlink")
        self.assertEqual(hw.console_port, "COM2")
        self.assertEqual(hw.lab_config_path, lab_path)

        # uartburn rejected unless overridden via CLI
        with self.assertRaises(UsageError) as caught:
            target_config.resolve_hardware(
                self.project_dir, self.env, board_name="burn_board", switched_board=True
            )
        self.assertIn("uartburn", str(caught.exception))
        hw_override = target_config.resolve_hardware(
            self.project_dir,
            self.env,
            board_name="burn_board",
            switched_board=True,
            transport="uart",
        )
        self.assertEqual(hw_override.transport, "uart")

        # Descriptor port rejected when used from lab.yaml
        with self.assertRaises(UsageError) as caught:
            target_config.resolve_hardware(
                self.project_dir, self.env, board_name="desc_board", switched_board=True
            )
        self.assertIn("serial-A", str(caught.exception))

    def test_external_project_without_git_does_not_write_home_sifli_config(self) -> None:
        # Ensure ~/.sifli/lab exists (as on real machines)
        os.makedirs(os.path.join(self.home_dir, ".sifli", "lab"), exist_ok=True)
        external_proj = os.path.realpath(os.path.join(self.home_dir, "scratch", "ext_app"))
        os.makedirs(external_proj, exist_ok=True)

        write_path = target_config.resolve_workspace_write_path(external_proj, self.env)
        self.assertNotEqual(
            os.path.realpath(write_path),
            os.path.realpath(os.path.join(self.home_dir, ".sifli", "config.toml")),
        )
        self.assertEqual(
            os.path.realpath(write_path),
            os.path.realpath(os.path.join(self.sdk_root, ".sifli", "config.toml")),
        )

        # Even if ~/.sifli/config.toml somehow exists, both lookup and write skip home
        _write_text(os.path.join(self.home_dir, ".sifli", "config.toml"), 'board = "home_board"\n')
        self.assertIsNone(target_config.find_workspace_config_path(external_proj, self.env))
        self.assertEqual(
            os.path.realpath(target_config.resolve_workspace_write_path(external_proj, self.env)),
            os.path.realpath(os.path.join(self.sdk_root, ".sifli", "config.toml")),
        )

    def test_nested_worktree_does_not_inherit_parent_repo_workspace_config(self) -> None:
        parent_repo = os.path.realpath(os.path.join(self._tmp.name, "parent_sdk"))
        nested_wt = os.path.realpath(os.path.join(parent_repo, ".worktrees", "wt1"))
        nested_proj = os.path.realpath(os.path.join(nested_wt, "example", "demo", "project"))
        os.makedirs(nested_proj, exist_ok=True)
        _write_text(os.path.join(parent_repo, ".sifli", "config.toml"), 'board = "parent_board"\n')

        env = dict(self.env, SIFLI_SDK_PATH=nested_wt)
        self.assertIsNone(target_config.find_workspace_config_path(nested_proj, env))

    def test_project_board_override_does_not_inherit_workspace_hardware_fields(self) -> None:
        _write_text(
            os.path.join(self.sdk_root, ".sifli", "config.toml"),
            'board = "board_a"\ntestbed = "board_a_01"\ntransport = "uart"\nport = "COM8"\nbaud = 921600\n',
        )
        _write_text(
            os.path.join(self.project_dir, ".project.toml"),
            'board = "board_b"\n',
        )
        cfg = target_config.load_target_config(self.project_dir, self.env)
        self.assertEqual(cfg.board, "board_b")
        self.assertIsNone(cfg.testbed)
        self.assertIsNone(cfg.transport)
        self.assertIsNone(cfg.port)
        self.assertIsNone(cfg.baud)

    def test_lab_config_relative_tilde_bare_dir_drive_relative_and_invalid_yaml(self) -> None:
        # Relative path resolves against .sifli/ directory
        rel_lab = _write_text(os.path.join(self.sdk_root, ".sifli", "labs", "bench.yaml"), "testbed: []\n")
        _write_text(
            os.path.join(self.sdk_root, ".sifli", "config.toml"),
            'board = "board_a"\nlab_config = "labs/bench.yaml"\n',
        )
        cfg = target_config.load_target_config(self.project_dir, self.env)
        path, explicit = target_config.resolve_lab_config_path(self.project_dir, cfg, self.env)
        self.assertEqual(os.path.realpath(path), os.path.realpath(rel_lab))
        self.assertTrue(explicit)

        # ~/ expansion
        tilde_lab = _write_text(os.path.join(self.home_dir, "my_lab.yaml"), "testbed: []\n")
        _write_text(os.path.join(self.project_dir, ".project.toml"), 'lab_config = "~/my_lab.yaml"\n')
        cfg = target_config.load_target_config(self.project_dir, self.env)
        path, _ = target_config.resolve_lab_config_path(self.project_dir, cfg, self.env)
        self.assertEqual(os.path.realpath(path), os.path.realpath(tilde_lab))

        # Bare directory name containing lab.yaml
        bare_dir_lab = _write_text(
            os.path.join(self.home_dir, ".sifli", "lab", "mybench", "lab.yaml"),
            "testbed: []\n",
        )
        _write_text(os.path.join(self.project_dir, ".project.toml"), 'lab_config = "mybench"\n')
        cfg = target_config.load_target_config(self.project_dir, self.env)
        path, _ = target_config.resolve_lab_config_path(self.project_dir, cfg, self.env)
        self.assertEqual(os.path.realpath(path), os.path.realpath(bare_dir_lab))

        # Invalid YAML raises FatalError
        _write_text(os.path.join(self.project_dir, ".project.toml"), 'lab_config = "broken.yaml"\n')
        _write_text(os.path.join(self.home_dir, ".sifli", "lab", "broken.yaml"), "testbed: [unclosed\n")
        with self.assertRaises(FatalError):
            target_config.resolve_hardware(
                self.project_dir, self.env, board_name="board_a", switched_board=False
            )

        # Windows drive-relative path rejected explicitly
        if os.name == "nt":
            _write_text(os.path.join(self.project_dir, ".project.toml"), 'lab_config = "C:lab.yaml"\n')
            cfg = target_config.load_target_config(self.project_dir, self.env)
            with self.assertRaises(UsageError):
                target_config.resolve_lab_config_path(self.project_dir, cfg, self.env)

    def test_lab_multi_platform_and_default_jlink_method(self) -> None:
        _write_text(
            os.path.join(self.home_dir, ".sifli", "lab", "lab.yaml"),
            (
                "testbed:\n"
                "  - id: multi_01\n"
                "    platform: board_first, board_second\n"
                "    console: {port: COM30, baud: 1000000}\n"
            ),
        )
        hw = target_config.resolve_hardware(
            self.project_dir, self.env, board_name="board_second_hcpu", switched_board=False
        )
        self.assertEqual(hw.testbed_id, "multi_01")
        self.assertEqual(hw.transport, "jlink")
        self.assertEqual(hw.console_port, "COM30")

    def test_set_target_show_local_rejected(self) -> None:
        ctx = _make_ctx(self.project_dir, self.env)
        cli = _build_core_cli(ctx)
        res = CliRunner().invoke(cli, ["set-target", "--show", "--local"])
        self.assertNotEqual(res.exit_code, 0)
        self.assertIsInstance(res.exception, UsageError)


if __name__ == "__main__":
    unittest.main()
