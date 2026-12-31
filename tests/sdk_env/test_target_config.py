#!/usr/bin/env python
#
# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
#
# SPDX-License-Identifier: Apache-2.0
"""Host-side unit tests for ``sdk_py_actions.target_config``."""

from __future__ import annotations

import os
import sys
import tempfile
import tomllib
import unittest
from unittest import mock

ROOT = os.path.realpath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "tools"))

from sdk_py_actions import core_ext  # noqa: E402
from sdk_py_actions import ptab_ext  # noqa: E402
from sdk_py_actions import target_config  # noqa: E402
from sdk_py_actions.errors import FatalError  # noqa: E402


class TargetConfigRefactorTests(unittest.TestCase):
    def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory()
        self.project_dir = os.path.join(self._tmp.name, "project")
        os.makedirs(self.project_dir, exist_ok=True)

    def tearDown(self) -> None:
        self._tmp.cleanup()

    def test_read_project_config_missing_file_returns_none_fields(self) -> None:
        self.assertEqual(
            target_config.read_project_config(self.project_dir),
            {"board": None, "board_search_path": None},
        )

    def test_write_project_config_preserves_unknown_keys_and_board(self) -> None:
        path = os.path.join(self.project_dir, ".project.toml")
        with open(path, "w", encoding="utf-8") as handle:
            handle.write('board = "old_board"\ncustom_key = "keep_me"\n')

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
        path = os.path.join(self.project_dir, ".project.toml")
        with open(path, "w", encoding="utf-8") as handle:
            handle.write("board = [unclosed\n")

        with self.assertRaises(FatalError):
            target_config.read_toml_file(path, strict=True)
        with self.assertRaises(FatalError):
            core_ext._read_project_config(self.project_dir)
        with self.assertRaises(FatalError):
            ptab_ext._read_project_config(self.project_dir)
        self.assertEqual(target_config.read_toml_file(path, strict=False), {})

    def test_infer_default_build_dir_matches_existing_behavior(self) -> None:
        default_dir = os.path.join(self.project_dir, "build")
        self.assertEqual(target_config.infer_default_build_dir(self.project_dir), default_dir)

        path = os.path.join(self.project_dir, ".project.toml")
        for raw in ("board = [unclosed\n", 'board = "   "\n', "board = 123\n"):
            with self.subTest(raw=raw):
                with open(path, "w", encoding="utf-8") as handle:
                    handle.write(raw)
                self.assertEqual(target_config.infer_default_build_dir(self.project_dir), default_dir)

        with open(path, "w", encoding="utf-8") as handle:
            handle.write('board = "sf32lb52-lcd_a128r16"\n')
        self.assertEqual(
            target_config.infer_default_build_dir(self.project_dir),
            os.path.join(self.project_dir, "build_sf32lb52-lcd_a128r16_hcpu"),
        )
        with open(path, "w", encoding="utf-8") as handle:
            handle.write('board = "sf32lb52-lcd_a128r16_hcpu"\n')
        self.assertEqual(
            target_config.infer_default_build_dir(self.project_dir),
            os.path.join(self.project_dir, "build_sf32lb52-lcd_a128r16_hcpu"),
        )


if __name__ == "__main__":
    unittest.main()
