# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Tests for the host-capability table the pytest plugin installs from.

What matters here is that the table is the only place these fixtures are
defined: every entry produces a fixture of its own name, an instrument may not
take that name, and a capability the agent cannot offer fails the suite rather
than skipping it. The last one is driven through a real pytest process, because
the difference between a failure and a skip is pytest's exit code.

The two tables -- this side's and the agent's -- are separate on purpose (one
holds clients and error families, the other services and gates), so the one
thing they must agree on is pinned here: the fixture names a testcase writes.
"""

from __future__ import annotations

import os
import subprocess
import sys
import unittest

from _support import SdkTestCase
from _support import TOOLS_DIR

from lab.agent.host_capabilities import HOST_CAPABILITIES as AGENT_HOST_CAPABILITIES
from lab.instruments.constants import HOST_FIXTURE_NAMES as INSTRUMENT_HOST_FIXTURE_NAMES
from lab.instruments.peers import registry
from lab.runner.host_instruments import HOST_FIXTURE_NAMES
from lab.runner.host_instruments import HOST_INSTRUMENTS
from lab.runner.host_instruments import HostInstrument

try:
    import pytest as _pytest  # noqa: F401

    HAVE_PYTEST = True
except ImportError:  # pragma: no cover - depends on the machine
    HAVE_PYTEST = False


class TestTable(SdkTestCase):
    def test_it_is_keyed_by_the_fixture_name(self):
        for name, entry in HOST_INSTRUMENTS.items():
            self.assertEqual(name, entry.name)
        self.assertEqual(frozenset(HOST_INSTRUMENTS), HOST_FIXTURE_NAMES)
        self.assertEqual(HOST_FIXTURE_NAMES, INSTRUMENT_HOST_FIXTURE_NAMES)

    def test_every_entry_carries_what_the_fixture_needs(self):
        for entry in HOST_INSTRUMENTS.values():
            self.assertTrue(entry.name.isidentifier(), entry.name)
            self.assertTrue(callable(entry.client), entry.name)
            self.assertTrue(issubclass(entry.unavailable, entry.error), entry.name)
            self.assertTrue(entry.view)
            self.assertTrue(entry.doc.strip())

    def test_the_agent_and_the_runner_name_the_same_fixtures(self):
        # A name on one side only is a capability a testcase can ask for and
        # the agent will not answer, or hardware the agent serves that no suite
        # can request. Either way it surfaces as a fixture that cannot resolve.
        agent = {entry.name for entry in AGENT_HOST_CAPABILITIES}
        self.assertEqual(agent, set(HOST_FIXTURE_NAMES))

    def test_an_instrument_may_not_take_a_host_capabilitys_name(self):
        class _Dummy:
            def __init__(self, console, *, capability=""):
                self.capability = capability

        for name in HOST_FIXTURE_NAMES:
            with self.subTest(name=name):
                with self.assertRaises(ValueError) as caught:
                    registry.register_instrument(name, _Dummy)
                self.assertIn("host capability", str(caught.exception))


class TestFixtureNameGuards(SdkTestCase):
    """The plugin's two install loops refuse the same unusable names.

    Both end in ``globals()[name] = fixture``, so a name they disagree about is
    a fixture bound over an import or another capability's fixture.
    """

    def setUp(self):
        super().setUp()
        import lab.runner.pytest_plugin as plugin

        self.plugin = plugin

    def test_the_instrument_loop_refuses_a_host_capabilitys_name(self):
        for name in HOST_FIXTURE_NAMES:
            with self.subTest(name=name):
                with self.assertRaises(RuntimeError) as caught:
                    self.plugin._check_fixture_name(name)
                self.assertIn("host capability", str(caught.exception))

    def test_both_loops_refuse_a_reserved_name(self):
        for check in (
            self.plugin._check_fixture_name,
            self.plugin._check_host_fixture_name,
        ):
            for name in ("request", "tmp_path", "capsys", "dut", "console"):
                with self.subTest(check=check.__name__, name=name):
                    with self.assertRaises(RuntimeError) as caught:
                        check(name)
                    self.assertIn("cannot be installed", str(caught.exception))

    def test_both_loops_refuse_a_name_this_module_already_imports(self):
        for check in (
            self.plugin._check_fixture_name,
            self.plugin._check_host_fixture_name,
        ):
            with self.subTest(check=check.__name__):
                with self.assertRaises(RuntimeError) as caught:
                    check("pytest")
                self.assertIn("cannot be installed", str(caught.exception))

    def test_both_loops_refuse_a_name_that_is_not_an_identifier(self):
        for check in (
            self.plugin._check_fixture_name,
            self.plugin._check_host_fixture_name,
        ):
            with self.subTest(check=check.__name__):
                with self.assertRaises(RuntimeError) as caught:
                    check("bt peer")
                self.assertIn("identifier", str(caught.exception))

    def test_the_host_loop_still_accepts_its_own_names(self):
        # The one difference between the loops: the host names are what that
        # loop installs, so refusing them would make the table unusable.
        for name in HOST_FIXTURE_NAMES:
            self.plugin._check_host_fixture_name(name)


@unittest.skipUnless(HAVE_PYTEST, "pytest is not installed in this interpreter")
class TestFixturesAreInstalled(SdkTestCase):
    def setUp(self):
        super().setUp()
        import lab.runner.pytest_plugin as plugin

        self.plugin = plugin
        # ``pytest_configure`` is a process-level hook: it sets ``_configured``
        # and binds fixtures into the module's globals, and a test that leaves
        # both behind changes what the *next* test sees (any later registration
        # would install its fixture). Snapshot and restore them.
        self._saved_configured = plugin._configured
        self._saved_globals = dict(vars(plugin))
        self.addCleanup(self._restore)

    def _restore(self) -> None:
        plugin = self.plugin
        for name in set(vars(plugin)) - set(self._saved_globals):
            if not name.startswith("__"):
                delattr(plugin, name)
        for name, value in self._saved_globals.items():
            setattr(plugin, name, value)
        plugin._configured = self._saved_configured

    def test_the_installed_fixtures_are_exactly_the_tables_names(self):
        self.plugin.pytest_configure(None)
        installed = {
            name
            for name in HOST_FIXTURE_NAMES
            if name in vars(self.plugin)
            and getattr(vars(self.plugin)[name], "name", None) == name
        }
        self.assertEqual(installed, set(HOST_FIXTURE_NAMES))

    def test_an_entry_added_to_the_table_gets_a_fixture_too(self):
        class _Client:
            def __init__(self, client, testbed_id):
                self.client = client
                self.testbed_id = testbed_id

            def require_supported(self):
                pass

            def close(self):
                pass

        entry = HostInstrument(
            "oscilloscope",
            _Client,
            LookupError,
            LookupError,
            "oscilloscope",
            "The oscilloscope view of this bench.",
        )
        saved = dict(HOST_INSTRUMENTS)
        HOST_INSTRUMENTS[entry.name] = entry

        def restore():
            HOST_INSTRUMENTS.clear()
            HOST_INSTRUMENTS.update(saved)

        self.addCleanup(restore)
        self.plugin.pytest_configure(None)
        fixture = vars(self.plugin).get("oscilloscope")
        self.assertIsNotNone(fixture)
        self.assertEqual(fixture.name, "oscilloscope")


@unittest.skipUnless(HAVE_PYTEST, "pytest is not installed in this interpreter")
class TestHostFixtureFailsRatherThanSkips(SdkTestCase):
    """A capability the bench cannot offer is a failure, driven for real."""

    def run_suite(self, body: str, declared: str = "[]"):
        self.write("suite/test_host.py", body)
        env = dict(os.environ)
        env["PYTHONPATH"] = TOOLS_DIR + (
            os.pathsep + env["PYTHONPATH"] if env.get("PYTHONPATH") else ""
        )
        env["SIFLI_TEST_AGENT_URL"] = "http://127.0.0.1:1"
        env["SIFLI_TEST_TESTBED_ID"] = "tb_01"
        env["SIFLI_TEST_FIXTURES"] = declared
        env["PYTHONIOENCODING"] = "utf-8"
        env["PYTHONUTF8"] = "1"
        completed = subprocess.run(
            [
                sys.executable,
                "-m",
                "pytest",
                os.path.join(self.root, "suite"),
                "-p",
                "lab.runner.pytest_plugin",
                "-p",
                "no:cacheprovider",
                "-q",
            ],
            cwd=self.root,
            env=env,
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
            timeout=120,
            check=False,
        )
        return completed.returncode, (completed.stdout or "") + (
            completed.stderr or ""
        )

    def test_every_installed_fixture_can_be_requested(self):
        # Requesting it is enough: the "did not declare it" refusal is what the
        # assertion below looks for, and reaching it proves the fixture exists.
        for name in sorted(HOST_FIXTURE_NAMES):
            with self.subTest(name=name):
                code, output = self.run_suite(
                    f"def test_host({name}):\n    raise AssertionError('unreachable')\n"
                )
                self.assertNotEqual(code, 0, output)
                self.assertNotIn("no fixture named", output)
                self.assertIn(name, output)
                self.assertIn("did not declare", output)

    def test_an_unavailable_agent_fails_instead_of_skipping(self):
        # Declared and reachable through the plugin, but the agent is not
        # answering: ``require_supported`` raises, and pytest must not record
        # that as a pass.
        code, output = self.run_suite(
            "def test_host(ppk2):\n    raise AssertionError('unreachable')\n",
            declared='["ppk2"]',
        )
        self.assertNotEqual(code, 0, output)
        self.assertNotIn("skipped", output.lower())
        self.assertIn("ppk2", output)


if __name__ == "__main__":
    unittest.main()
