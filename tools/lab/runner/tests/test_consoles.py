# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Tests for a DUT's named consoles: the second UART of the same board.

A test that observes the other core is one ``consoles: [lcpu]`` declaration and
one ``dut.stream("lcpu")`` call, but the interesting parts are all ordering and
answers: the port has to be open before the reset, a name the lab does not
declare has to be refused before a build, and each console needs its own log and
its own cursor. Those are what this module pins, without a bench.
"""

from __future__ import annotations

import json
import os
import unittest
from unittest import mock

from _support import SdkTestCase  # noqa: F401  (also fixes sys.path)

from lab.runner import params
from lab.runner import pytest_plugin
from lab.runner import report
from lab.runner.backends.board import BoardBackend
from lab.runner.backends.board import BoardSession
from lab.runner.cli import describe_plan
from lab.runner.errors import BackendError
from lab.runner.errors import LabAgentError
from lab.runner.errors import MatchError
from lab.runner.fixtures import console_gap
from lab.runner.fixtures import testbeds_from_descriptions as rebuild_testbeds
from lab.runner.harness.pytest import ENV_CONSOLES
from lab.runner.harness.pytest import plugin_env
from lab.runner.model import ConsoleConfig
from lab.runner.model import TestBed
from lab.runner.model import TestInstance
from lab.runner.pytest_plugin import Dut
from lab.runner.engine import RunOptions
from lab.runner.engine import TestRunner
from lab.runner.version import PROTOCOL


def make_instance(consoles=("lcpu",), harness="pytest") -> TestInstance:
    return TestInstance(
        id="case",
        testsuite_root="/suite",
        testcase_dir="/suite/case",
        tests_key="case",
        harness=harness,
        consoles=tuple(consoles),
    )


def bed_entry(consoles=(("lcpu", "COM7"),)):
    return {
        "id": "tb_01",
        "platform": "board_a",
        "fixtures": [],
        "console": {"port": "COM6", "baud": 1000000},
        "consoles": [
            {"name": name, "port": port, "baud": 1000000}
            for name, port in consoles
        ],
    }


class FakeStream:
    """The agent-side console: one retained buffer, shared by its handles.

    A real ``console_for()`` builds a fresh ``RemoteConsole`` whose cursor
    starts at zero, while the agent -- not the handle -- keeps the bytes.
    Modelled separately so a test cannot pass with a missing cursor reset just
    because the fake handed out one object for the whole stream.
    """

    def __init__(self, script: str = "") -> None:
        self.script = script
        self.written: list = []
        self.skips = 0

    def handle(self) -> "FakeConsole":
        """A new view with its own cursor, as ``console_for()`` returns."""
        return FakeConsole(self)


class FakeConsole:
    """One handle on a :class:`FakeStream`, with a ``RemoteConsole``'s cursor."""

    def __init__(self, stream: "FakeStream | str" = "") -> None:
        if not isinstance(stream, FakeStream):
            stream = FakeStream(stream)
        self.stream = stream
        self._offset = 0

    @property
    def script(self) -> str:
        return self.stream.script

    @script.setter
    def script(self, value: str) -> None:
        self.stream.script = value

    @property
    def written(self) -> list:
        return self.stream.written

    @property
    def skips(self) -> int:
        return self.stream.skips

    def read(self, timeout: float = 0.0) -> str:
        data = self.stream.script[self._offset :]
        self._offset = len(self.stream.script)
        return data

    def read_from(self, cursor: int, timeout: float = 0.0):
        return self.stream.script[int(cursor) :], len(self.stream.script)

    def reposition(self, cursor: int) -> None:
        self._offset = int(cursor)

    def skip_to_end(self) -> int:
        self.stream.skips += 1
        self._offset = len(self.stream.script)
        return self._offset

    def write(self, data: str) -> None:
        self.stream.written.append(data)

    def send_line(self, line: str) -> None:
        self.stream.written.append(line + "\r\n")


class FakeAgent:
    """The allocation surface and ``GET /testbeds``, recording every call."""

    def __init__(self, entries=None, group="tb_01") -> None:
        self._entries = list(entries or [bed_entry()])
        self.group = group
        self.calls = []
        self.consoles = {}
        self.fail_open = set()

    def testbeds(self):
        self.calls.append(("testbeds",))
        return self._entries

    def allocate(self, roles, pair=None, holder=None):
        self.calls.append(("allocate", [dict(role) for role in roles], pair, holder))
        return {
            "protocol": PROTOCOL,
            "group": self.group,
            "duts": {
                "dut": {"testbed": "tb_01", "platform": "board_a", "reset": "jlink"}
            },
            "revision": "rev-1",
        }

    def upload_firmware(self, testbed_id: str, payload: bytes):
        self.calls.append(("upload", testbed_id, bytes(payload)))
        return {"token": f"tok_{testbed_id}"}

    def prepare(self, testbed_id: str, firmware: str, reset: bool = True, board=None):
        self.calls.append(("prepare", testbed_id, firmware, reset))
        return {"prepared": True}

    def console_open(self, testbed_id: str, stream: str = "dut") -> None:
        self.calls.append(("console_open", testbed_id, stream))
        if (testbed_id, stream) in self.fail_open:
            raise LabAgentError("access denied: port busy")

    def console_close(self, testbed_id: str, stream: str = "dut") -> None:
        self.calls.append(("console_close", testbed_id, stream))

    def console_for(self, testbed_id: str, stream: str = "dut"):
        self.calls.append(("console_for", testbed_id, stream))
        return self.consoles.setdefault(stream, FakeConsole())

    def reset(self, testbed_id: str) -> None:
        self.calls.append(("reset", testbed_id))

    def release(self, group: str, holder=None):
        self.calls.append(("release", group, holder))
        return [group]


class RecordingBackend(BoardBackend):
    """A board backend whose package is a string, so no build is needed."""

    def _package(self, instance, platform, build_dir):
        return f"package:{platform}".encode("utf-8")


def call_kinds(agent) -> list:
    return [call for call in agent.calls if call[0] != "console_for"]


class TestTestbedDescriptions(SdkTestCase):
    """``/testbeds`` carries the named consoles back as the binding declared them."""

    def test_named_consoles_are_rebuilt_with_port_and_baud(self):
        testbeds = rebuild_testbeds([bed_entry()])
        console = testbeds[0].consoles["lcpu"]
        self.assertEqual((console.port, console.baud), ("COM7", 1000000))

    def test_an_agent_from_before_the_field_reads_as_none(self):
        entry = bed_entry()
        entry.pop("consoles")
        self.assertEqual(rebuild_testbeds([entry])[0].consoles, {})

    def test_a_malformed_list_is_refused(self):
        entry = bed_entry()
        entry["consoles"] = "lcpu"
        with self.assertRaises(LabAgentError):
            rebuild_testbeds([entry])

    def test_a_console_without_a_port_is_refused(self):
        entry = bed_entry()
        entry["consoles"] = [{"name": "lcpu"}]
        with self.assertRaises(LabAgentError) as caught:
            rebuild_testbeds([entry])
        self.assertIn("lcpu", str(caught.exception))


class TestConsoleGap(unittest.TestCase):
    def test_one_testbed_declaring_every_name_satisfies_the_test(self):
        testbeds = [
            TestBed(
                id="tb_01",
                platform="board_a",
                consoles={"lcpu": ConsoleConfig("COM7")},
            )
        ]
        self.assertIsNone(console_gap(["lcpu"], "board_a", testbeds))

    def test_a_name_nobody_declares_is_reported(self):
        testbeds = [
            TestBed(
                id="tb_01",
                platform="board_a",
                consoles={"lcpu": ConsoleConfig("COM7")},
            )
        ]
        gap = console_gap(["acpu"], "board_a", testbeds)
        self.assertIsNotNone(gap)
        self.assertEqual(gap.unoffered, ("acpu",))

    def test_names_split_across_two_testbeds_do_not_add_up(self):
        testbeds = [
            TestBed(
                id="tb_01",
                platform="board_a",
                consoles={"lcpu": ConsoleConfig("COM7")},
            ),
            TestBed(
                id="tb_02",
                platform="board_a",
                consoles={"acpu": ConsoleConfig("COM8")},
            ),
        ]
        gap = console_gap(["lcpu", "acpu"], "board_a", testbeds)
        self.assertTrue(gap.split)
        self.assertEqual(gap.unoffered, ())

    def test_a_console_on_another_platform_does_not_help(self):
        testbeds = [
            TestBed(
                id="tb_01",
                platform="board_b",
                consoles={"lcpu": ConsoleConfig("COM7")},
            )
        ]
        gap = console_gap(["lcpu"], "board_a", testbeds)
        self.assertEqual(gap.unoffered, ("lcpu",))

    def test_no_requirement_is_no_gap(self):
        self.assertIsNone(console_gap([], "board_a", []))


class TestBoardOpening(SdkTestCase):
    """The named console opens before the reset and is given back on failure."""

    def test_a_declared_console_opens_after_the_main_one_and_before_reset(self):
        agent = FakeAgent()
        session = RecordingBackend(agent).open(
            make_instance(), "board_a", build_dir="/p/build"
        )

        self.assertEqual(
            [call for call in call_kinds(agent) if call[0] in
             ("prepare", "console_open", "reset")],
            [
                ("prepare", "tb_01", "tok_tb_01", False),
                ("console_open", "tb_01", "dut"),
                ("console_open", "tb_01", "dut:lcpu"),
                ("reset", "tb_01"),
            ],
        )
        self.assertIn("lcpu", session.consoles)
        self.assertIs(session.consoles["lcpu"], agent.consoles["dut:lcpu"])

    def test_closing_closes_the_named_console_and_the_main_one(self):
        agent = FakeAgent()
        session = RecordingBackend(agent).open(
            make_instance(), "board_a", build_dir="/p/build"
        )

        session.close()
        session.close()  # idempotent

        self.assertEqual(
            [call for call in call_kinds(agent) if call[0] == "console_close"],
            [
                ("console_close", "tb_01", "dut:lcpu"),
                ("console_close", "tb_01", "dut"),
            ],
        )
        self.assertIn(("release", "tb_01", None), agent.calls)

    def test_a_console_the_board_does_not_declare_is_refused_before_flashing(self):
        agent = FakeAgent()
        backend = RecordingBackend(agent)

        with self.assertRaises(BackendError) as caught:
            backend.open(make_instance(consoles=("acpu",)), "board_a",
                         build_dir="/p/build")

        message = str(caught.exception)
        self.assertIn("acpu", message)
        self.assertIn("lcpu", message)  # what this board does declare
        kinds = [call[0] for call in agent.calls]
        self.assertNotIn("upload", kinds)
        self.assertNotIn("console_open", kinds)
        self.assertIn("release", kinds)

    def test_a_failed_open_names_the_console_and_its_port_and_cleans_up(self):
        agent = FakeAgent()
        agent.fail_open.add(("tb_01", "dut:lcpu"))

        with self.assertRaises(BackendError) as caught:
            RecordingBackend(agent).open(
                make_instance(), "board_a", build_dir="/p/build"
            )

        message = str(caught.exception)
        self.assertIn("lcpu", message)
        self.assertIn("COM7", message)
        self.assertIn("busy", message)
        kinds = [call[0] for call in agent.calls]
        self.assertNotIn("reset", kinds)
        self.assertIn(("console_close", "tb_01", "dut:lcpu"), agent.calls)
        self.assertIn(("console_close", "tb_01", "dut"), agent.calls)
        self.assertIn(("release", "tb_01", None), agent.calls)

    def test_a_harness_that_reads_one_console_opens_no_second_port(self):
        agent = FakeAgent()
        backend = RecordingBackend(agent)

        session = backend.open(
            make_instance(harness="console"), "board_a", build_dir="/p/build"
        )

        self.assertEqual(session.consoles, {})
        self.assertNotIn("testbeds", [call[0] for call in agent.calls])
        streams = [call[2] for call in agent.calls if call[0] == "console_open"]
        self.assertEqual(streams, ["dut"])


class TestSessionConsoles(SdkTestCase):
    """The session reads a named console's retained transcript, not its cursor."""

    def session(self, console):
        return BoardSession(
            client=mock.Mock(),
            testbed_id="tb_01",
            console=FakeConsole(),
            platform="board_a",
            holder=None,
            consoles={"lcpu": console},
        )

    def test_the_retained_transcript_is_read_from_zero(self):
        console = FakeConsole("boot: lcpu")
        session = self.session(console)
        self.assertEqual(session.console_transcript("lcpu"), "boot: lcpu")
        # Reading it did not consume what the harness has been reading.
        self.assertEqual(console._offset, 0)

    def test_a_console_this_run_did_not_open_is_none(self):
        self.assertIsNone(self.session(FakeConsole("x")).console_transcript("acpu"))

    def test_an_agent_that_says_not_open_is_none_but_other_errors_raise(self):
        class Closed(FakeConsole):
            def read_from(self, cursor, timeout=0.0):
                raise LabAgentError("console is not open", status=409)

        self.assertIsNone(self.session(Closed()).console_transcript("lcpu"))

        class Broken(FakeConsole):
            def read_from(self, cursor, timeout=0.0):
                raise LabAgentError("agent went away", status=500)

        with self.assertRaises(LabAgentError):
            self.session(Broken()).console_transcript("lcpu")


class FakeClient:
    """``console_for`` returns a fresh handle on the named stream each call."""

    def __init__(self, streams=None):
        self.streams = dict(streams or {})
        self.calls = []

    def console_for(self, testbed_id, stream="dut"):
        self.calls.append((testbed_id, stream))
        return self.streams[stream].handle()

    def reset(self, testbed_id):
        self.calls.append(("reset", testbed_id))


class TestDutStream(SdkTestCase):
    """``dut.stream()`` is a second view with its own buffer and cursor."""

    def make(self):
        main = FakeStream("main says hi\r\n")
        lcpu = FakeStream("lcpu says hi\r\n")
        acpu = FakeStream("acpu says hi\r\n")
        client = FakeClient(
            {"dut": main, "dut:lcpu": lcpu, "dut:acpu": acpu}
        )
        dut = Dut(
            console=main.handle(),
            client=client,
            testbed_id="tb_01",
            console_names=("lcpu", "acpu"),
        )
        return dut, client, main, lcpu

    def test_the_view_is_cached_and_addressed_by_stream(self):
        dut, client, _main, lcpu = self.make()

        view = dut.stream("lcpu")

        self.assertIs(view, dut.stream("lcpu"))
        self.assertEqual(client.calls, [("tb_01", "dut:lcpu")])
        self.assertEqual(view.role, "lcpu")
        # A fresh handle with its own cursor, which is what the real
        # ``console_for()`` returns -- not the stream's storage itself.
        self.assertIsNot(view.console, lcpu)
        self.assertIs(view.console.stream, lcpu)
        self.assertEqual(view.console.script, lcpu.script)
        self.assertEqual(view.testbed_id, "tb_01")

    def test_two_views_do_not_consume_each_others_output(self):
        dut, _client, _main, _lcpu = self.make()

        self.assertIn("lcpu says hi", dut.stream("lcpu").expect("lcpu says hi"))
        self.assertIn("main says hi", dut.expect("main says hi"))

    def test_an_undeclared_name_lists_the_available_ones(self):
        dut, _client, _main, _lcpu = self.make()

        with self.assertRaises(RuntimeError) as caught:
            dut.stream("acpu2")

        self.assertIn("lcpu, acpu", str(caught.exception))

    def test_a_failure_on_a_named_console_says_which_one(self):
        dut, _client, _main, _lcpu = self.make()

        with self.assertRaises(AssertionError) as caught:
            dut.stream("lcpu").expect("never printed", timeout=0.05)

        self.assertTrue(str(caught.exception).startswith("lcpu: expected"))

    def test_the_main_dut_keeps_its_unaltered_message(self):
        dut, _client, _main, _lcpu = self.make()

        with self.assertRaises(AssertionError) as caught:
            dut.expect("never printed", timeout=0.05)

        self.assertTrue(str(caught.exception).startswith("expected /"))

    def test_a_reset_from_the_root_starts_every_view_over(self):
        dut, _client, _main, lcpu = self.make()
        view = dut.stream("lcpu")
        self.assertIn("lcpu says hi", view.expect("lcpu says hi"))

        dut.reset()
        lcpu.script += "lcpu after reset\r\n"

        # The pre-reset text must not satisfy a post-reset expectation, even
        # though this view read it before the reset.
        with self.assertRaises(AssertionError):
            view.expect("lcpu says hi", timeout=0.05)
        self.assertGreaterEqual(lcpu.skips, 1)
        self.assertIn("lcpu after reset", view.expect("lcpu after reset"))

    def test_a_reset_from_a_view_drains_the_root_and_every_other_console(self):
        dut, client, main, lcpu = self.make()
        # Create the view but do not read it: the reset has to advance this
        # handle itself, not one that happens to be at the end already.
        view = dut.stream("lcpu")

        view.reset()

        acpu = client.streams["dut:acpu"]
        self.assertGreaterEqual(main.skips, 1)
        self.assertGreaterEqual(lcpu.skips, 1)
        # Declared but never viewed, so it still has to be advanced -- or a
        # later view of it would start from the pre-reset transcript.
        self.assertGreaterEqual(acpu.skips, 1)
        # Both existing handles started at 0; only the reset can have moved
        # them to the end.
        self.assertEqual(dut.console._offset, len(main.script))
        self.assertEqual(view.console._offset, len(lcpu.script))

    def test_a_reset_forgets_text_read_but_not_yet_matched(self):
        dut, _client, _main, lcpu = self.make()
        view = dut.stream("lcpu")
        # read() keeps the text in the view's buffer for a later expect(); the
        # reset must still discard it, or that expect would match pre-reset
        # output without reading anything new.
        self.assertIn("lcpu says hi", view.read())

        dut.reset()
        lcpu.script += "lcpu after reset\r\n"

        with self.assertRaises(AssertionError):
            view.expect("lcpu says hi", timeout=0.05)
        self.assertIn("lcpu after reset", view.expect("lcpu after reset"))

    def test_a_view_created_after_a_reset_starts_at_the_reset_cursor(self):
        dut, _client, _main, lcpu = self.make()
        dut.reset()
        lcpu.script += "lcpu after reset\r\n"

        view = dut.stream("lcpu")

        self.assertEqual(view.console._offset, len("lcpu says hi\r\n"))

    def test_a_view_created_after_a_reset_skips_the_pre_reset_transcript(self):
        dut, _client, _main, lcpu = self.make()
        dut.reset()
        lcpu.script += "lcpu after reset\r\n"

        view = dut.stream("lcpu")

        with self.assertRaises(AssertionError):
            view.expect("lcpu says hi", timeout=0.05)
        self.assertIn("lcpu after reset", view.expect("lcpu after reset"))

    def test_a_reset_asks_the_agent_to_reset_exactly_once(self):
        dut, client, _main, _lcpu = self.make()

        dut.reset()
        self.assertEqual(
            [call for call in client.calls if call[0] == "reset"],
            [("reset", "tb_01")],
        )
        dut.stream("lcpu").reset()
        self.assertEqual(
            [call for call in client.calls if call[0] == "reset"],
            [("reset", "tb_01"), ("reset", "tb_01")],
        )


class TestConsoleEnvironment(SdkTestCase):
    """The declared names reach the suite, and nothing else can be opened."""

    def test_plugin_env_carries_the_declared_names(self):
        instance = make_instance(consoles=("lcpu", "acpu"))
        env = plugin_env(instance, None)
        self.assertEqual(json.loads(env[ENV_CONSOLES]), ["lcpu", "acpu"])

    def test_no_declaration_is_an_empty_array(self):
        env = plugin_env(make_instance(consoles=()), None)
        self.assertEqual(json.loads(env[ENV_CONSOLES]), [])

    def test_the_plugin_reads_the_names(self):
        with mock.patch.dict(
            os.environ, {ENV_CONSOLES: json.dumps(["lcpu"])}, clear=False
        ):
            self.assertEqual(pytest_plugin._declared_consoles(), ("lcpu",))

    def test_an_unset_variable_means_no_named_console(self):
        with mock.patch.dict(os.environ, {ENV_CONSOLES: ""}, clear=False):
            self.assertEqual(pytest_plugin._declared_consoles(), ())

    def test_a_malformed_value_is_an_error(self):
        with mock.patch.dict(os.environ, {ENV_CONSOLES: "lcpu"}, clear=False):
            with self.assertRaises(RuntimeError):
                pytest_plugin._declared_consoles()


class TestConsoleLogs(SdkTestCase):
    """Each named console gets its own file, named by role, never inlined."""

    def test_a_named_console_is_written_beside_device_log(self):
        out = os.path.join(self.root, "logs")
        report.write_instance_logs(
            out,
            "dut says",
            "runner says",
            console_logs={"lcpu": "lcpu says"},
        )
        with open(os.path.join(out, "lcpu.log"), encoding="utf-8") as handle:
            self.assertEqual(handle.read(), "lcpu says")

    def test_a_name_cannot_take_a_layer_log(self):
        names = report.console_log_names(["device", "runner", "lcpu"])
        self.assertNotIn(
            names["device"].lower(), {"device.log", "runner.log", "build.log"}
        )
        self.assertNotIn(
            names["runner"].lower(), {"device.log", "runner.log", "build.log"}
        )
        self.assertEqual(names["lcpu"], "lcpu.log")

    def test_a_console_cannot_take_a_role_log(self):
        names = report.console_log_names(["lcpu"], taken=["lcpu.log"])
        self.assertEqual(names["lcpu"], "lcpu-2.log")

    def test_the_report_names_the_files_but_does_not_inline_them(self):
        summary = report.RunSummary(started_at=0.0)
        summary.add(
            report.TestResult(
                "a/lcpu",
                report.PASSED,
                console_logs={"lcpu": "lcpu said a lot"},
            )
        )
        document = report.summary_to_dict(summary)
        suite = document["testsuites"][0]
        self.assertEqual(suite["console_logs"], ["lcpu.log"])
        self.assertNotIn("lcpu said a lot", json.dumps(document))

    def test_a_secret_is_redacted_from_a_named_console_log(self):
        result = report.TestResult(
            "a/lcpu", report.PASSED, console_logs={"lcpu": "token s3cret here"}
        )
        params.redact_result(result, ["s3cret"])
        self.assertNotIn("s3cret", result.console_logs["lcpu"])
        self.assertIn(params.REDACTED, result.console_logs["lcpu"])


class ConsolePlanCase(SdkTestCase):
    def write_case(self, consoles=None):
        line = "" if consoles is None else f"\n                consoles: {consoles}"
        self.write(
            "case/testcase.yaml",
            f"""
            tests:
              - id: probe
                harness: pytest
                integration_platforms: [board_a]
                harness_config:
                  pytest_root: .{line}
            """,
        )
        self.write("case/project/SConstruct", "# project\n")
        self.write("case/project/proj.conf", "CONFIG_X=y\n")
        return self.root


class TestConsolePreflight(ConsolePlanCase):
    """A missing console is refused before anything is built or flashed."""

    def test_a_declared_console_the_platform_has_passes(self):
        self.write_case("[lcpu]")
        agent = FakeAgent([bed_entry()])
        lines = []

        code = describe_plan(
            self.root,
            platform="board_a",
            echo=lines.append,
            client_factory=lambda _url: agent,
        )

        self.assertEqual(code, 0)
        self.assertIn("would run", "\n".join(lines))

    def test_a_missing_console_fails_and_lists_what_the_platform_has(self):
        self.write_case("[acpu]")
        agent = FakeAgent([bed_entry()])
        lines = []

        with self.assertRaises(MatchError):
            describe_plan(
                self.root,
                platform="board_a",
                echo=lines.append,
                client_factory=lambda _url: agent,
            )

        text = "\n".join(lines)
        self.assertIn("needs console acpu", text)
        self.assertIn("platform board_a consoles:", text)
        self.assertIn("tb_01: lcpu", text)
        # The plan never claimed a run was about to start.
        self.assertNotIn("would run", text)

    def test_a_case_without_consoles_does_not_contact_the_agent(self):
        self.write_case(None)
        agent = FakeAgent()
        agent.testbeds = mock.Mock(side_effect=AssertionError("not asked"))
        lines = []

        code = describe_plan(
            self.root,
            platform="board_a",
            echo=lines.append,
            client_factory=lambda _url: agent,
        )

        self.assertEqual(code, 0)
        self.assertIn("would run", "\n".join(lines))

    def test_run_records_a_missing_console_as_a_case_error_before_the_build(self):
        self.write_case("[acpu]")
        agent = FakeAgent([bed_entry()])
        built = []

        runner = TestRunner(
            RunOptions(
                testsuite_root=self.root,
                platform="board_a",
                out_dir=self.mkdir("out"),
            ),
            build_fn=lambda *args, **kwargs: built.append(args),
            client_factory=lambda _url: agent,
            echo=lambda _line: None,
        )

        summary = runner.run()

        self.assertEqual(built, [])
        self.assertEqual(len(summary.results), 1)
        result = summary.results[0]
        self.assertEqual(result.status, report.ERROR)
        self.assertEqual(result.stage, report.STAGE_PLAN)
        self.assertIn("needs console acpu", result.message)

    def test_run_keeps_the_other_cases_when_one_console_is_missing(self):
        self.write_case(None)
        self.write(
            "case/testcase.yaml",
            """
            tests:
              - id: bad
                harness: pytest
                integration_platforms: [board_a]
                consoles: [acpu]
                harness_config:
                  pytest_root: .
              - id: good
                harness: pytest
                integration_platforms: [board_a]
                build_only: true
                harness_config:
                  pytest_root: .
            """,
        )
        agent = FakeAgent([bed_entry()])
        built = []
        out_dir = self.mkdir("out")

        runner = TestRunner(
            RunOptions(
                testsuite_root=self.root,
                platform="board_a",
                out_dir=out_dir,
            ),
            build_fn=lambda *args, **kwargs: built.append(args) or "ok",
            client_factory=lambda _url: agent,
            echo=lambda _line: None,
        )

        summary = runner.run()

        by_id = {result.id: result for result in summary.results}
        self.assertEqual(by_id["case/bad"].status, report.ERROR)
        self.assertEqual(by_id["case/bad"].stage, report.STAGE_PLAN)
        self.assertIn("needs console acpu", by_id["case/bad"].message)
        # The other case was still built, and its own (build-only) verdict kept.
        self.assertEqual(by_id["case/good"].status, report.SKIPPED)
        self.assertEqual(len(built), 1)
        self.assertTrue(
            os.path.exists(os.path.join(summary.out_dir, "sifli.json"))
        )

    def test_an_unreachable_agent_errors_only_the_console_cases(self):
        self.write_case(None)
        self.write(
            "case/testcase.yaml",
            """
            tests:
              - id: checked
                harness: pytest
                integration_platforms: [board_a]
                consoles: [lcpu]
                harness_config:
                  pytest_root: .
              - id: unhosted
                harness: pytest
                integration_platforms: [board_a]
                build_only: true
                harness_config:
                  pytest_root: .
            """,
        )
        agent = FakeAgent([bed_entry()])
        agent.testbeds = mock.Mock(
            side_effect=LabAgentError("agent unreachable: connection refused")
        )
        built = []
        out_dir = self.mkdir("out")

        runner = TestRunner(
            RunOptions(
                testsuite_root=self.root,
                platform="board_a",
                out_dir=out_dir,
            ),
            build_fn=lambda *args, **kwargs: built.append(args) or "ok",
            client_factory=lambda _url: agent,
            echo=lambda _line: None,
        )

        summary = runner.run()

        by_id = {result.id: result for result in summary.results}
        # The run whose console could not be checked is a plan-stage error that
        # carries the agent's own reason.
        self.assertEqual(by_id["case/checked"].status, report.ERROR)
        self.assertEqual(by_id["case/checked"].stage, report.STAGE_PLAN)
        self.assertIn("cannot check consoles", by_id["case/checked"].message)
        self.assertIn("agent unreachable", by_id["case/checked"].message)
        # The case that would never use a console still ran, and the report was
        # written instead of the selection being abandoned.
        self.assertEqual(by_id["case/unhosted"].status, report.SKIPPED)
        self.assertEqual(len(built), 1)
        self.assertTrue(
            os.path.exists(os.path.join(summary.out_dir, "sifli.json"))
        )
