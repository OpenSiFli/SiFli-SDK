# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Tests for the pytest plugin's per-role fixtures.

A paired run hands the suite one ``Dut`` per role through a file the runner
writes. What matters here is that the file is read strictly (a malformed one is
the runner's bug, not a reason to skip), that each role keeps its own console
and cursor, and that a failure names the end it came from.
"""

from __future__ import annotations

import json
import os
import unittest

from _support import SdkTestCase  # noqa: F401  (also fixes sys.path)

from lab.runner.pytest_plugin import Dut
from lab.runner.pytest_plugin import DutGroup
from lab.runner.pytest_plugin import _read_duts_file


class FakeConsole:
    """A console that hands back one fixed script, like a quiet device."""

    def __init__(self, script: str = "") -> None:
        self.script = script
        self.written = []

    def read(self, timeout: float = 0.0) -> str:
        return self.script

    def read_from(self, cursor: int, timeout: float = 0.0):
        return self.script[int(cursor) :], len(self.script)

    def write(self, data: str) -> None:
        self.written.append(data)


class DutsFileTest(SdkTestCase):
    def write_duts(self, entries) -> str:
        return self.write("duts.json", json.dumps(entries))

    def test_the_entries_are_read_in_order(self):
        path = self.write_duts(
            [
                {"role": "master", "testbed_id": "tb_m"},
                {"role": "slave", "testbed_id": "tb_s"},
            ]
        )
        entries = _read_duts_file(path)
        self.assertEqual([entry["role"] for entry in entries], ["master", "slave"])

    def test_a_missing_file_is_reported_as_a_runner_problem(self):
        with self.assertRaises(RuntimeError) as caught:
            _read_duts_file(os.path.join(self.root, "missing.json"))
        self.assertIn("SIFLI_TEST_DUTS_FILE", str(caught.exception))

    def test_every_entry_needs_a_role_and_a_testbed(self):
        for entry in ({"role": "master"}, {"testbed_id": "tb_m"}, {}):
            with self.subTest(entry=entry):
                path = self.write_duts([entry])
                with self.assertRaises(RuntimeError) as caught:
                    _read_duts_file(path)
                self.assertIn("role", str(caught.exception))

    def test_a_role_may_not_repeat(self):
        path = self.write_duts(
            [
                {"role": "master", "testbed_id": "tb_1"},
                {"role": "master", "testbed_id": "tb_2"},
            ]
        )
        with self.assertRaises(RuntimeError) as caught:
            _read_duts_file(path)
        self.assertIn('"master" twice', str(caught.exception))

    def test_an_empty_list_is_rejected(self):
        path = self.write_duts([])
        with self.assertRaises(RuntimeError):
            _read_duts_file(path)

    def test_a_document_that_is_not_a_list_is_rejected(self):
        path = self.write("duts.json", json.dumps({"master": "tb_m"}))
        with self.assertRaises(RuntimeError):
            _read_duts_file(path)


class DutGroupTest(unittest.TestCase):
    def group(self) -> DutGroup:
        return DutGroup(
            {
                "master": Dut(FakeConsole("master: one\r"), role="master"),
                "slave": Dut(FakeConsole("slave: one\r"), role="slave"),
            }
        )

    def test_it_is_keyed_by_role_and_keeps_declaration_order(self):
        group = self.group()
        self.assertEqual(group.roles, ["master", "slave"])
        self.assertEqual(list(group), ["master", "slave"])
        self.assertEqual(len(group), 2)
        self.assertEqual(group["slave"].role, "slave")

    def test_an_unknown_role_is_a_key_error(self):
        with self.assertRaises(KeyError):
            self.group()["nonexistent"]

    def test_each_role_keeps_its_own_buffer_and_cursor(self):
        group = self.group()
        self.assertIn("slave: one", group["slave"].expect("slave: one", timeout=0.1))
        # Reading the slave must not have consumed the master's console.
        self.assertIn("master: one", group["master"].expect("master: one", timeout=0.1))


class RolePrefixTest(unittest.TestCase):
    def test_a_failure_says_which_role_it_came_from(self):
        dut = Dut(FakeConsole("something else"), role="slave")
        with self.assertRaises(AssertionError) as caught:
            dut.expect("I2C Slave Init Success!", timeout=0.05)
        self.assertIn("slave: expected", str(caught.exception))

    def test_a_single_dut_failure_has_no_prefix(self):
        dut = Dut(FakeConsole("something else"))
        with self.assertRaises(AssertionError) as caught:
            dut.expect("anything", timeout=0.05)
        self.assertTrue(str(caught.exception).startswith("expected /"))


class LvglFixtureRegistrationTest(unittest.TestCase):
    def test_lvgl_fixture_wraps_dut_into_lvgl_session(self):
        from lab.runner import pytest_plugin
        from lab.runner.suite_helpers.lvgl import LvglSession

        dut = Dut(FakeConsole("msh />"))
        fn = getattr(pytest_plugin.lvgl, "__wrapped__", pytest_plugin.lvgl)
        session = fn(dut)
        self.assertIsInstance(session, LvglSession)
        self.assertIs(session.dut, dut)


if __name__ == "__main__":
    unittest.main()
