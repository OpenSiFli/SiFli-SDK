# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Tests for the board backend's multi-DUT orchestration.

A paired run has two failure modes worth pinning before any hardware exists:
spending the bench on a build that was already broken, and leaving half a pair
allocated when the second board fails to flash. Both are ordering rules, so the
fake agent records the calls and the tests assert on their sequence.
"""

from __future__ import annotations

import json
import os
import tempfile
import unittest
from types import SimpleNamespace
from unittest import mock

from _support import SdkTestCase  # noqa: F401  (also fixes sys.path)

from lab.runner.backends.board import BoardBackend
from lab.runner.errors import BackendError
from lab.runner.errors import BuildError
from lab.runner.errors import LabAgentError
from lab.runner.model import DutPlan
from lab.runner.model import DutSpec
from lab.runner.model import TestInstance
from lab.runner.report import ERROR
from lab.runner.report import SKIPPED
from lab.runner.engine import PlannedRun
from lab.runner.engine import RunOptions
from lab.runner.engine import TestRunner
from lab.runner.version import PROTOCOL

_SCRATCH = tempfile.TemporaryDirectory(prefix="sdk_test_group_")


class FakeConsole:
    def __init__(self, script: str = "") -> None:
        self.script = script
        self.written = []

    def read(self, timeout: float = 0.0) -> str:
        return self.script

    def read_from(self, cursor: int, timeout: float = 0.0):
        return self.script[int(cursor) :], len(self.script)

    def write(self, data: str) -> None:
        self.written.append(data)


class FakeAgent:
    """The protocol-4 allocation surface, recording every call in order."""

    def __init__(self, duts, log=None, fail=None, group="grp_1") -> None:
        self.duts = duts
        self.log = log if log is not None else []
        #: ``(operation, testbed_id)`` at which to raise, or ``None``.
        self.fail = fail
        self.group = group
        self.consoles = {}
        self.calls = self.log

    def _record(self, *call):
        self.calls.append(call)

    def allocate(self, roles, pair=None, holder=None):
        self._record("allocate", [dict(role) for role in roles], pair, holder)
        return {
            "protocol": PROTOCOL,
            "group": self.group,
            "duts": self.duts,
            "revision": "rev-1",
        }

    def upload_firmware(self, testbed_id: str, payload: bytes):
        self._record("upload", testbed_id, bytes(payload))
        if self.fail == ("upload", testbed_id):
            raise LabAgentError("upload failed")
        return {"token": f"tok_{testbed_id}"}

    def prepare(self, testbed_id: str, firmware: str, reset: bool = True, board=None):
        self._record("prepare", testbed_id, firmware, reset)
        self.prepared_boards = getattr(self, "prepared_boards", {})
        self.prepared_boards[testbed_id] = board
        if self.fail == ("prepare", testbed_id):
            raise LabAgentError("flash failed")
        return {"prepared": True}

    def console_open(self, testbed_id: str):
        self._record("console_open", testbed_id)
        if self.fail == ("console_open", testbed_id):
            raise LabAgentError("port busy")

    def console_close(self, testbed_id: str):
        self._record("console_close", testbed_id)

    def console_for(self, testbed_id: str, stream: str = "dut"):
        self._record("console_for", testbed_id)
        if self.fail == ("console_for", testbed_id):
            raise LabAgentError("no console")
        return self.consoles.setdefault(testbed_id, FakeConsole())

    def reset(self, testbed_id: str):
        self._record("reset", testbed_id)

    def release(self, group: str, holder=None):
        self._record("release", group, holder)
        return [
            entry["testbed"]
            for entry in self.duts.values()
            if entry.get("testbed")
        ] if group == self.group else [group]


class RecordingBackend(BoardBackend):
    """A board backend whose packages are strings, so no build is needed."""

    def _package(self, instance, platform, build_dir):
        self.client._record("package", platform, build_dir)
        return f"package:{platform}".encode("utf-8")


def pair_instance(start_order=None) -> TestInstance:
    return TestInstance(
        id="pair",
        testsuite_root="/suite",
        testcase_dir="/suite/pair",
        tests_key="pair",
        harness="pytest",
        duts=[
            DutSpec(role="master", platform_allow=["board_a"]),
            DutSpec(role="slave", platform_allow=["board_b"]),
        ],
        start_order=list(start_order or []),
    )


def pair_plans(master="board_a", slave="board_b"):
    return {
        "master": DutPlan(
            role="master",
            platform=master,
            project_dir="/p/master",
            build_dir=f"/p/master/build_{master}_hcpu",
        ),
        "slave": DutPlan(
            role="slave",
            platform=slave,
            project_dir="/p/slave",
            build_dir=f"/p/slave/build_{slave}_hcpu",
        ),
    }


def duts_table(master="board_a", slave="board_b", reset="jlink"):
    return {
        "master": {"testbed": "tb_m", "platform": master, "reset": reset},
        "slave": {"testbed": "tb_s", "platform": slave, "reset": reset},
    }


class GroupOpenTest(unittest.TestCase):
    def test_group_saves_each_roles_flash_log(self):
        agent = FakeAgent(duts_table())
        logs = {"tb_m": "bWFzdGVy", "tb_s": "c2xhdmU="}
        agent.prepare = lambda testbed, **kw: {"flash_log": {"data": logs[testbed]}}
        with tempfile.TemporaryDirectory() as out_dir:
            RecordingBackend(agent).open_group(pair_instance(), pair_plans(), out_dir=out_dir)
            for role in ("master", "slave"):
                with open(os.path.join(out_dir, "burn", role + ".log"), "rb") as handle:
                    self.assertEqual(handle.read(), role.encode())

    def test_every_package_is_built_before_hardware_is_claimed(self):
        log = []
        agent = FakeAgent(duts_table(), log=log)
        backend = RecordingBackend(agent)

        backend.open_group(pair_instance(), pair_plans())

        kinds = [call[0] for call in log]
        self.assertEqual(kinds.count("package"), 2)
        allocate = kinds.index("allocate")
        self.assertLess(kinds.index("package"), allocate)
        self.assertLess(
            max(index for index, kind in enumerate(kinds) if kind == "package"),
            allocate,
        )

    def test_roles_are_uploaded_flashed_and_opened_one_at_a_time(self):
        agent = FakeAgent(duts_table())

        backend = RecordingBackend(agent)
        backend.open_group(pair_instance(), pair_plans())
        self.assertEqual(agent.prepared_boards, {"tb_m": "board_a", "tb_s": "board_b"})

        tail = [
            call
            for call in agent.calls
            if call[0] in ("upload", "prepare", "console_open")
        ]
        self.assertEqual(
            tail,
            [
                ("upload", "tb_m", b"package:board_a"),
                ("upload", "tb_s", b"package:board_b"),
                ("prepare", "tb_m", "tok_tb_m", False),
                ("prepare", "tb_s", "tok_tb_s", False),
                ("console_open", "tb_m"),
                ("console_open", "tb_s"),
            ],
        )

    def test_preparation_follows_start_order(self):
        # On a bench whose reset is the download, the first board flashed starts
        # running at once; bringing up the end that must be ready first keeps it
        # from being flashed mid-transfer.
        agent = FakeAgent(duts_table())

        RecordingBackend(agent).open_group(
            pair_instance(start_order=["slave", "master"]), pair_plans()
        )

        tail = [
            call
            for call in agent.calls
            if call[0] in ("upload", "prepare", "console_open")
        ]
        self.assertEqual(
            tail,
            [
                ("upload", "tb_s", b"package:board_b"),
                ("upload", "tb_m", b"package:board_a"),
                ("prepare", "tb_s", "tok_tb_s", False),
                ("prepare", "tb_m", "tok_tb_m", False),
                ("console_open", "tb_s"),
                ("console_open", "tb_m"),
            ],
        )

    def test_a_start_order_that_leaves_a_role_out_is_refused(self):
        agent = FakeAgent(duts_table())

        with self.assertRaises(BackendError) as caught:
            RecordingBackend(agent).open_group(
                pair_instance(start_order=["slave"]), pair_plans()
            )

        message = str(caught.exception)
        self.assertIn("start_order", message)
        self.assertIn("master", message)
        self.assertEqual([], agent.calls)

    def test_open_resets_nothing(self):
        # Which end comes up first is the suite's knowledge, so the framework
        # must not reset a board behind its back.
        agent = FakeAgent(duts_table())

        RecordingBackend(agent).open_group(pair_instance(), pair_plans())

        self.assertNotIn("reset", [call[0] for call in agent.calls])

    def test_a_failed_prepare_releases_the_whole_group_and_names_the_role(self):
        agent = FakeAgent(duts_table(), fail=("prepare", "tb_s"))

        with self.assertRaises(BackendError) as caught:
            RecordingBackend(agent).open_group(pair_instance(), pair_plans())

        message = str(caught.exception)
        self.assertIn('role "slave"', message)
        self.assertIn("grp_1", message)
        self.assertIn("flash failed", message)
        self.assertIn(("release", "grp_1", None), agent.calls)

    def test_a_failed_console_releases_the_whole_group(self):
        agent = FakeAgent(duts_table(), fail=("console_open", "tb_m"))

        with self.assertRaises(BackendError):
            RecordingBackend(agent).open_group(pair_instance(), pair_plans())

        self.assertIn(("release", "grp_1", None), agent.calls)

    def test_a_response_about_other_roles_is_refused_and_released(self):
        # Guessing which board is which would run the suite against the wrong
        # pair; the answer is refused before anything is flashed.
        table = {"master": {"testbed": "tb_m", "platform": "board_a"}}
        agent = FakeAgent(table)

        with self.assertRaises(BackendError) as caught:
            RecordingBackend(agent).open_group(pair_instance(), pair_plans())

        self.assertIn("slave", str(caught.exception))
        self.assertIn(("release", "grp_1", None), agent.calls)
        self.assertNotIn("upload", [call[0] for call in agent.calls])

    def test_an_allocation_on_the_wrong_platform_is_refused_and_released(self):
        # The protocol promises the role key set, not the platforms; an agent
        # that swapped the two boards would otherwise be flashed as if it were
        # right, and a symmetric pair could pass while testing the wrong end.
        agent = FakeAgent(duts_table(master="board_b", slave="board_a"))

        with self.assertRaises(BackendError) as caught:
            RecordingBackend(agent).open_group(pair_instance(), pair_plans())

        message = str(caught.exception)
        self.assertIn('role "master"', message)
        self.assertIn("board_b", message)
        self.assertIn(("release", "grp_1", None), agent.calls)
        self.assertNotIn("upload", [call[0] for call in agent.calls])

    def test_a_failed_handle_construction_releases_the_group(self):
        # Building a console handle happens after the boards are claimed; an
        # exception there must not leave the pair allocated.
        agent = FakeAgent(duts_table(), fail=("console_for", "tb_s"))

        with self.assertRaises(BackendError) as caught:
            RecordingBackend(agent).open_group(pair_instance(), pair_plans())

        self.assertIn('role "slave"', str(caught.exception))
        self.assertIn(("release", "grp_1", None), agent.calls)

    def test_the_session_reports_the_shared_platform_and_manual_members(self):
        session = RecordingBackend(
            FakeAgent(duts_table(master="board_a", slave="board_a", reset="manual"))
        ).open_group(pair_instance(), pair_plans(master="board_a", slave="board_a"))

        self.assertEqual(session.platform, "board_a")
        self.assertTrue(session.manual_reset)
        self.assertEqual(
            session.manual_members, ["master (tb_m)", "slave (tb_s)"]
        )

    def test_different_platforms_leave_the_session_platform_empty(self):
        session = RecordingBackend(FakeAgent(duts_table())).open_group(
            pair_instance(), pair_plans()
        )
        self.assertEqual(session.platform, "")

    def test_the_first_role_in_start_order_owns_the_session_console(self):
        agent = FakeAgent(duts_table())
        session = RecordingBackend(agent).open_group(
            pair_instance(start_order=["slave", "master"]), pair_plans()
        )
        self.assertIs(session.console, agent.consoles["tb_s"])
        self.assertIs(session.duts["master"].console, agent.consoles["tb_m"])

    def test_a_failed_group_release_can_be_retried_by_closing_again(self):
        # The agent keeps a group whose member failed to clean up; the session
        # must not mark itself closed before the release succeeds, or nothing
        # would ever send the retry.
        agent = FakeAgent(duts_table())
        real_release = agent.release
        calls = {"count": 0}

        def flaky_release(group, holder=None):
            calls["count"] += 1
            if calls["count"] == 1:
                raise LabAgentError("release failed")
            return real_release(group, holder)

        agent.release = flaky_release
        session = RecordingBackend(agent).open_group(pair_instance(), pair_plans())

        with self.assertRaises(LabAgentError):
            session.close()
        session.close()

        self.assertEqual(2, calls["count"])

    def test_closing_releases_the_group_and_every_console_once(self):
        agent = FakeAgent(duts_table())
        session = RecordingBackend(agent).open_group(pair_instance(), pair_plans())

        session.close()
        session.close()  # idempotent

        self.assertEqual(
            [call for call in agent.calls if call[0] == "console_close"],
            [("console_close", "tb_m"), ("console_close", "tb_s")],
        )
        self.assertEqual(
            [call for call in agent.calls if call[0] == "release"],
            [("release", "grp_1", None)],
        )

    def test_the_transcript_names_each_role(self):
        agent = FakeAgent(duts_table())
        session = RecordingBackend(agent).open_group(pair_instance(), pair_plans())
        agent.consoles["tb_m"].script = "master says hi"
        agent.consoles["tb_s"].script = "slave says hi"

        transcript = session.transcript

        self.assertIn("role master: tb_m (board_a)", transcript)
        self.assertIn("master says hi", transcript)
        self.assertIn("role slave: tb_s (board_b)", transcript)
        self.assertIn("slave says hi", transcript)


class SingleBoardRegressionTest(unittest.TestCase):
    """The single-DUT path still speaks one role and releases one group."""

    def instance(self) -> TestInstance:
        return TestInstance(
            id="single",
            testsuite_root="/suite",
            testcase_dir="/suite/single",
            tests_key="single",
            harness="pytest",
        )

    def test_a_single_board_allocation_is_a_one_role_request(self):
        agent = FakeAgent(
            {"dut": {"testbed": "tb_01", "platform": "board_a", "reset": "jlink"}},
            # The agent names a single-DUT group after its own testbed, which is
            # what makes one release call serve both shapes.
            group="tb_01",
        )
        backend = RecordingBackend(agent)

        session = backend.open(self.instance(), "board_a", build_dir="/p/build")
        self.assertEqual(agent.prepared_boards, {"tb_01": "board_a"})

        self.assertEqual(
            agent.calls[1],
            (
                "allocate",
                [{"role": "dut", "platform": "board_a", "fixtures": []}],
                None,
                None,
            ),
        )
        kinds = [call[0] for call in agent.calls]
        self.assertLess(kinds.index("console_open"), kinds.index("reset"))
        self.assertIn(("prepare", "tb_01", "tok_tb_01", False), agent.calls)

        session.close()
        self.assertIn(("release", "tb_01", None), agent.calls)


def make_runner(**options) -> TestRunner:
    settings = {"testsuite_root": "/suite", "build": False, "out_dir": _SCRATCH.name}
    settings.update(options)
    return TestRunner(RunOptions(**settings))


class GroupRunFailureTest(SdkTestCase):
    """The runner's ``finally`` gives the whole group back when the suite dies."""

    def test_a_raising_harness_releases_the_group(self):
        instance = pair_instance()
        plans = pair_plans()
        planned = PlannedRun(
            instance=instance,
            platform="",
            backend="board",
            project_dir="",
            build_dir="",
            out_dir=self.mkdir("logs"),
            platforms={role: plan.platform for role, plan in plans.items()},
            duts=plans,
        )
        session = mock.Mock()
        session.testbed_id = None
        session.platform = ""
        session.manual_reset = False
        session.agent_revision = "rev-1"
        session.transcript = ""
        session.dropped = 0
        session.console = object()
        session.dut_transcripts.return_value = {
            "master": "master said",
            "slave": "slave said",
        }
        session.duts = {
            "master": SimpleNamespace(testbed_id="tb_m", platform="board_a"),
            "slave": SimpleNamespace(testbed_id="tb_s", platform="board_b"),
        }
        backend = mock.Mock()
        backend.name = "board"
        backend.open_group.return_value = session

        with mock.patch("lab.runner.engine.create_backend", return_value=backend), \
                mock.patch(
                    "lab.runner.engine.run_harness", side_effect=RuntimeError("boom")
                ):
            result = make_runner().run_one(planned)

        self.assertEqual(result.status, ERROR)
        self.assertIn("boom", result.message)
        backend.open_group.assert_called_once()
        backend.open.assert_not_called()
        backend.close.assert_called_once_with(session)
        self.assertEqual(
            result.duts,
            {
                "master": {"testbed": "tb_m", "platform": "board_a"},
                "slave": {"testbed": "tb_s", "platform": "board_b"},
            },
        )
        self.assertEqual(
            result.dut_logs,
            {"master": "master said", "slave": "slave said"},
        )

        with open(
            os.path.join(planned.out_dir, "duts.json"), encoding="utf-8"
        ) as handle:
            entries = json.load(handle)
        self.assertEqual([entry["role"] for entry in entries], ["master", "slave"])
        self.assertTrue(os.path.isfile(os.path.join(planned.out_dir, "master.log")))
        self.assertTrue(os.path.isfile(os.path.join(planned.out_dir, "slave.log")))


class GroupBuildFailureTest(SdkTestCase):
    """A role that fails to build keeps the roles before it in build.log."""

    def test_a_failing_role_keeps_the_earlier_build_log_and_names_it(self):
        plans = pair_plans()
        planned = PlannedRun(
            instance=pair_instance(),
            platform="",
            backend="board",
            project_dir="",
            build_dir="",
            out_dir=self.mkdir("logs"),
            platforms={role: plan.platform for role, plan in plans.items()},
            duts=plans,
        )

        def build_fn(project_dir, board, args, jobs):
            if board == "board_b":
                raise BuildError("compiler failed", output="slave compiler says")
            return "master compiler says"

        runner = TestRunner(
            RunOptions(testsuite_root="/suite", build=True, out_dir=_SCRATCH.name),
            build_fn=build_fn,
        )
        result = runner.run_one(planned)

        self.assertEqual(result.status, ERROR)
        self.assertIn('role "slave"', result.message)
        self.assertIn('role "master"', result.build_output)
        self.assertIn("master compiler says", result.build_output)
        self.assertIn('role "slave"', result.build_output)
        self.assertIn("slave compiler says", result.build_output)


class BuildOnlyGroupTest(SdkTestCase):
    """Build-only is an instance decision, and a pair is an instance."""

    def test_a_build_only_pair_builds_both_roles_and_runs_none(self):
        plans = pair_plans()
        planned = PlannedRun(
            instance=pair_instance(),
            platform="",
            backend="board",
            project_dir="",
            build_dir="",
            out_dir=self.mkdir("logs"),
            platforms={role: plan.platform for role, plan in plans.items()},
            duts=plans,
        )
        planned.instance.build_only = True
        built = []

        def build_fn(project_dir, board, args, jobs):
            built.append((project_dir, board))
            return f"built {board}"

        runner = TestRunner(
            RunOptions(testsuite_root="/suite", build=True, out_dir=_SCRATCH.name),
            build_fn=build_fn,
        )
        result = runner.run_one(planned)

        self.assertEqual(result.status, SKIPPED)
        self.assertIn("build_only", result.message)
        self.assertEqual(
            built,
            [("/p/master", "board_a"), ("/p/slave", "board_b")],
        )


if __name__ == "__main__":
    unittest.main()
