# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Tests for planning in ``lab.runner.engine``.

Planning asks whether a platform can host the test at all, from platform
metadata alone. Which *board* of that platform will run it is no longer decided
here -- the Lab Agent allocates from its own configuration when hardware is
requested -- so the tests care about the seam that is left: a test that is
silently not scheduled is worse than one that fails, and that is what the
filtered half of a plan exists to prevent.
"""

from __future__ import annotations

import json
import os
import tempfile
import unittest
from unittest import mock

from _support import SdkTestCase  # noqa: F401  (also fixes sys.path)

from lab.runner.errors import BackendError
from lab.runner.errors import DiscoveryError
from lab.runner.errors import PlatformError
from lab.runner.harness.unity import registered_suites
from lab.runner.model import TestInstance
from lab.runner.report import SKIPPED
from lab.runner.engine import PlannedRun
from lab.runner.engine import RunOptions
from lab.runner.engine import TestRunner

#: A real board of this repository that declares no peripheral at all, and so
#: fails any `depends_on:` -- no fixture needed, the file is in the tree.
EMPTY_CARRIER = "qemu_sf32lb52x"

#: A real board with no feature declaration at all, for the gradual-rollout case.
UNANNOTATED = "sf32lb52-lcd_n16r8"


#: Artifacts go to a scratch directory, not the default ``test-out`` beside the
#: working directory: these tests exercise planning, and a run leaves a log tree
#: behind wherever it is pointed. Held in a module global so the directory is
#: removed when the interpreter exits.
_SCRATCH = tempfile.TemporaryDirectory(prefix="sdk_test_plan_")


def make_runner(**options):
    settings = {
        "testsuite_root": "/suite",
        "build": False,
        "out_dir": _SCRATCH.name,
    }
    settings.update(options)
    return TestRunner(RunOptions(**settings))


def make_instance(test_id="t", **kwargs):
    return TestInstance(
        id=test_id,
        testsuite_root="/suite",
        testcase_dir="/suite/dir",
        tests_key=test_id,
        **kwargs)


class PlannedPlatformsTest(unittest.TestCase):
    def test_an_explicit_platform_is_the_whole_answer(self):
        runner = make_runner(platform="board_a")
        instance = make_instance(integration_platforms=["board_b"])
        self.assertEqual(["board_a"], runner.planned_platforms(instance))

    def test_integration_platforms_is_the_list_it_says_it_is(self):
        # It used to be read as `[0]`, which silently discarded the rest of what
        # the testcase asked for -- and is not what the field means.
        runner = make_runner()
        instance = make_instance(integration_platforms=["a", "b", "c"])
        self.assertEqual(["a", "b", "c"], runner.planned_platforms(instance))

    def test_a_test_that_names_no_platform_leaves_it_to_the_lab(self):
        self.assertEqual([], make_runner().planned_platforms(make_instance()))


class FilterReasonTest(unittest.TestCase):
    def test_the_allow_and_exclude_lists_are_consulted_first(self):
        runner = make_runner()
        instance = make_instance(platform_exclude=["board_a"])
        self.assertIn("not allowed", runner.filter_reason(instance, "board_a"))

    def test_a_test_requiring_nothing_is_never_filtered(self):
        # And so a board nobody has annotated keeps working for it: no
        # feature file is read at all.
        self.assertIsNone(make_runner().filter_reason(make_instance(), UNANNOTATED))

    def test_a_type_requirement_is_unmet_by_a_carrier_with_no_instances(self):
        runner = make_runner()
        instance = make_instance(depends_on=["spi"])
        reason = runner.filter_reason(instance, EMPTY_CARRIER)
        self.assertIn("spi", reason)
        self.assertIn("declares: none", reason)

    def test_a_type_requirement_is_met_by_any_instance(self):
        runner = make_runner()
        instance = make_instance(depends_on=["spi"])
        with mock.patch("lab.runner.engine.load_platform_features",
                        return_value=["spi1", "i2c2"]):
            self.assertIsNone(runner.filter_reason(instance, "board_a"))

    def test_an_instance_requirement_pins_that_instance(self):
        runner = make_runner()
        instance = make_instance(depends_on=["spi2"])
        with mock.patch("lab.runner.engine.load_platform_features",
                        return_value=["spi1"]):
            self.assertIn("spi2", runner.filter_reason(instance, "board_a"))

    def test_a_requirement_needs_a_declaration_to_be_checked_against(self):
        # Silence is not "no peripherals": for a test that asks, it is an
        # omission, and saying so beats guessing.
        runner = make_runner()
        instance = make_instance(depends_on=["spi"])
        with self.assertRaises(PlatformError) as caught:
            runner.filter_reason(instance, UNANNOTATED)
        self.assertIn("features.yaml", str(caught.exception))


class PlanInstanceTest(SdkTestCase):
    def test_every_named_platform_becomes_a_run(self):
        runner = make_runner()
        instance = make_instance(integration_platforms=[EMPTY_CARRIER,
                                                        "qemu_sf32lb55x"])
        with mock.patch("lab.runner.engine.find_project_dir", return_value="/p"):
            planned, filtered = runner.plan_instance(instance)
        self.assertEqual(2, len(planned))
        self.assertEqual([EMPTY_CARRIER, "qemu_sf32lb55x"],
                         [run.platform for run in planned])
        self.assertEqual([], filtered)

    def test_a_platform_the_test_cannot_use_is_reported_not_dropped(self):
        runner = make_runner()
        instance = make_instance(depends_on=["spi"],
                                 integration_platforms=[EMPTY_CARRIER])
        planned, filtered = runner.plan_instance(instance)
        self.assertEqual([], planned)
        self.assertEqual(1, len(filtered))
        self.assertEqual(EMPTY_CARRIER, filtered[0].platform)
        self.assertIn("spi", filtered[0].reason)
        self.assertEqual("t", filtered[0].id)

    def test_a_run_names_a_platform_and_no_board(self):
        # Which board of the platform answers the run is the agent's business,
        # decided when hardware is requested -- so a plan entry carries no
        # testbed and the SDK side keeps no copy of the lab's inventory.
        runner = make_runner()
        instance = make_instance(integration_platforms=[EMPTY_CARRIER])
        with mock.patch("lab.runner.engine.find_project_dir", return_value="/p"):
            planned, _filtered = runner.plan_instance(instance)
        self.assertEqual(1, len(planned))
        self.assertEqual(EMPTY_CARRIER, planned[0].platform)
        self.assertFalse(hasattr(planned[0], "testbed"))

    def test_a_test_that_names_no_platform_is_refused_with_both_ways_out(self):
        # Nothing on this side can choose for it any more: naming the platform
        # is the user's job, and the case's own declaration is the other way.
        runner = make_runner()
        with self.assertRaises(BackendError) as caught:
            runner.plan_instance(make_instance())
        self.assertIn("integration_platforms", str(caught.exception))
        self.assertIn("--platform", str(caught.exception))


class PlanWithFilteredTest(SdkTestCase):
    """What the whole-tree plan calls an error, and what it calls an answer.

    ``--platform`` asks for one board. A case whose own gate turns that board
    away is not a mistake -- it is simply not that board's work -- so it comes
    back as a filtered pair to be reported. Without ``--platform`` the case's
    own platforms are the only ones considered, so a case that refuses all of
    them is a case contradicting itself, and that still raises.
    """

    def suite(self, tests_yaml: str) -> str:
        self.write("testcase.yaml", tests_yaml)
        self.write("project/SConstruct", "# project\n")
        self.write("project/proj.conf", "CONFIG_X=y\n")
        return self.root

    def test_a_gated_case_is_an_answer_when_the_command_line_named_the_platform(self):
        suite = self.suite("""
            tests:
              - id: only_a
                harness: console
                platform_allow: [board_a]
                integration_platforms: [board_a]
                harness_config:
                  record: ["x"]
        """)
        runner = make_runner(testsuite_root=suite, platform="board_b")

        planned, turned_away = runner.plan_with_filtered()

        self.assertEqual([], planned)
        self.assertEqual(1, len(turned_away))
        self.assertEqual("only_a", turned_away[0].id)
        self.assertEqual("board_b", turned_away[0].platform)
        self.assertIn("not allowed", turned_away[0].reason)
        # And the wrapper callers that only want runs does not raise over it.
        self.assertEqual([], runner.plan())

    def test_a_case_that_refuses_every_platform_it_names_still_raises(self):
        # No `--platform`, so the case's own list is all there is: refusing all
        # of it is self-contradiction, and the wording is the one it always had.
        suite = self.suite("""
            tests:
              - id: self_contradicting
                harness: console
                platform_exclude: [board_a]
                integration_platforms: [board_a]
                harness_config:
                  record: ["x"]
        """)
        runner = make_runner(testsuite_root=suite)

        with self.assertRaises(BackendError) as caught:
            runner.plan()
        self.assertIn("self_contradicting", str(caught.exception))
        self.assertIn("not allowed", str(caught.exception))

        with self.assertRaises(BackendError):
            runner.plan_with_filtered()

    def test_a_case_naming_no_platform_still_raises(self):
        suite = self.suite("""
            tests:
              - id: nowhere
                harness: console
                harness_config:
                  record: ["x"]
        """)
        with self.assertRaises(BackendError) as caught:
            make_runner(testsuite_root=suite).plan()
        self.assertIn("integration_platforms", str(caught.exception))

    def test_a_multi_platform_case_keeps_its_runs_and_reports_the_gated_one(self):
        # The gated platform does not take the case's other runs down with it:
        # this half is a run, that half is an answer.
        suite = self.suite("""
            tests:
              - id: two_of_three
                harness: console
                platform_exclude: [board_c]
                integration_platforms: [board_a, board_c]
                harness_config:
                  record: ["x"]
        """)
        runner = make_runner(testsuite_root=suite)

        planned, turned_away = runner.plan_with_filtered()

        self.assertEqual(["board_a"], [run.platform for run in planned])
        self.assertEqual(["board_c"], [item.platform for item in turned_away])
        self.assertIn("not allowed", turned_away[0].reason)


class RunReportsFilteredTest(SdkTestCase):
    """The end of the pipeline: a filtered pair must appear in the summary."""

    def test_a_filtered_test_is_skipped_with_its_reason(self):
        self.write("testcase.yaml", f"""
            tests:
              - id: needs_a_bus
                harness: unity
                integration_platforms: [{EMPTY_CARRIER}]
                depends_on: [spi]
        """)

        summary = make_runner(testsuite_root=self.root).run()

        self.assertEqual(1, summary.total)
        result = summary.results[0]
        self.assertEqual(SKIPPED, result.status)
        self.assertIn("filtered:", result.message)
        self.assertIn("spi", result.message)
        self.assertEqual(EMPTY_CARRIER, result.platform)
        # A filtered test is not a failure: nothing is broken, it just does not
        # belong here.
        self.assertFalse(result.failed)

    def test_a_plan_with_no_runs_says_what_it_turned_away(self):
        # Nothing scheduled, so there is no runs block to append to -- and the
        # opening must still account for the pair the closing summary counts as
        # a skipped test, in the words `test plan` uses for the same plan.
        self.write("testcase.yaml", f"""
            tests:
              - id: needs_a_bus
                harness: unity
                integration_platforms: [{EMPTY_CARRIER}]
                depends_on: [spi]
        """)
        lines = []

        summary = TestRunner(
            RunOptions(
                testsuite_root=self.root, build=False, out_dir=_SCRATCH.name
            ),
            echo=lines.append,
        ).run()

        text = "\n".join(lines)
        self.assertEqual(1, summary.total)
        self.assertIn(
            "Nothing to run. All 1 (test, platform) pair(s) were turned away:", text
        )
        self.assertIn("needs_a_bus", text)
        self.assertIn("spi", text)
        # The runs block never appeared, so nothing claims a test is about to be
        # built and run.
        self.assertNotIn("test(s) to run", text)


class RegistryCheckTest(SdkTestCase):
    """The plan refuses a Unity suite the firmware does not have.

    The registry is generated from what the project compiles, so the firmware --
    not the testcase -- is the authority on which suites exist. Asking it at plan
    time is what separates "the suite failed" from "the suite is not in this
    build", which on a serial console look identical.
    """

    BUILD = "build_board_a_hcpu"

    def manifest(self, board, suites, where="src/gen"):
        self.write(f"{self.BUILD}/{where}/unity_suites_gen.json",
                   json.dumps({"board": board, "suites": {name: [] for name in suites}}))
        return os.path.join(self.root, self.BUILD)

    def planned(self, suite="lz4", harness="unity", board="board_a_hcpu"):
        instance = make_instance(harness=harness, harness_config={"suite": suite})
        return PlannedRun(
            instance=instance,
            platform="board_a",
            backend="qemu",
            project_dir=self.root,
            build_dir=os.path.join(self.root, self.BUILD),
            board=board)

    def test_the_suites_of_a_matching_build_are_read(self):
        build_dir = self.manifest("board_a", ["lz4", "cjson"])
        self.assertEqual(["cjson", "lz4"], registered_suites(build_dir, "board_a_hcpu"))

    def test_a_manifest_for_another_board_is_not_an_answer(self):
        # It says nothing about the build being planned, and guessing from it
        # would be worse than not checking.
        build_dir = self.manifest("board_b", ["lz4"])
        self.assertIsNone(registered_suites(build_dir, "board_a_hcpu"))

    def test_a_build_that_has_not_happened_is_not_an_answer(self):
        self.assertIsNone(registered_suites(os.path.join(self.root, "nowhere"),
                                            "board_a_hcpu"))

    def test_a_firmware_with_no_suite_is_an_answer_not_silence(self):
        build_dir = self.manifest("board_a", [])
        self.assertEqual([], registered_suites(build_dir, "board_a_hcpu"))

    def test_a_suite_that_is_missing_is_named_with_what_is_there(self):
        self.manifest("board_a", ["cjson", "lz4"])
        with self.assertRaises(DiscoveryError) as caught:
            make_runner().check_registry(self.planned(suite="circular_buf"))
        message = str(caught.exception)
        self.assertIn("circular_buf", message)
        self.assertIn("cjson, lz4", message)

    def test_a_suite_that_is_there_passes(self):
        self.manifest("board_a", ["lz4"])
        make_runner().check_registry(self.planned(suite="lz4"))

    def test_an_unbuilt_project_is_not_checked(self):
        make_runner().check_registry(self.planned(suite="lz4"))

    def test_another_harness_is_not_checked(self):
        self.manifest("board_a", ["cjson"])
        make_runner().check_registry(self.planned(suite="lz4", harness="console"))


class MultiDutPlanTest(SdkTestCase):
    """A paired test resolves to one platform and one build per role."""

    def suite(self, yaml_text: str) -> str:
        self.write("pair/testcase.yaml", yaml_text)
        for role in ("master", "slave"):
            self.write(f"pair/{role}/SConstruct", "# project\n")
            self.write(f"pair/{role}/proj.conf", "CONFIG_X=y\n")
        return self.root

    def paired(self, duts: str, extra: str = "") -> str:
        return self.suite(f"""
            tests:
              - id: pair
                harness: pytest
                dut:
{duts}
{extra}
        """)

    def test_each_role_gets_its_own_platform_and_build(self):
        suite = self.paired(
            """                  - role: master
                    project_dir: master
                    platform_allow: [board_a]
                    integration_platforms: [board_a]
                  - role: slave
                    project_dir: slave
                    platform_allow: [board_b]
                    integration_platforms: [board_b]""",
            "                start_order: [slave, master]",
        )
        runs = make_runner(testsuite_root=suite).plan()

        self.assertEqual(1, len(runs))
        run = runs[0]
        self.assertEqual(run.platforms, {"master": "board_a", "slave": "board_b"})
        # Roles on different platforms: there is no single platform to claim.
        self.assertEqual(run.platform, "")
        self.assertEqual(run.duts["master"].platform, "board_a")
        self.assertTrue(
            run.duts["master"].build_dir.endswith("build_board_a_hcpu")
        )
        self.assertEqual(
            [target.role for target in run.build_targets()], ["master", "slave"]
        )
        self.assertIn("master@board_a", run.platform_label)
        self.assertIn("slave@board_b", run.platform_label)
        self.assertIn("master@board_a", run.out_dir)

    def test_roles_on_one_platform_share_it(self):
        suite = self.paired(
            """                  - role: master
                    project_dir: master
                    platform_allow: [board_a]
                    integration_platforms: [board_a]
                  - role: slave
                    project_dir: slave
                    platform_allow: [board_a]
                    integration_platforms: [board_a]"""
        )
        run = make_runner(testsuite_root=suite).plan()[0]
        self.assertEqual(run.platform, "board_a")
        self.assertEqual(run.platform_label, "master@board_a, slave@board_a")

    def test_platform_sets_produce_one_run_each(self):
        suite = self.paired(
            """                  - role: master
                    project_dir: master
                    platform_allow: [board_a, board_c]
                  - role: slave
                    project_dir: slave
                    platform_allow: [board_b, board_d]""",
            """                platform_sets:
                  - {master: board_a, slave: board_b}
                  - {master: board_c, slave: board_d}""",
        )
        runs = make_runner(testsuite_root=suite).plan()

        self.assertEqual(2, len(runs))
        self.assertEqual(
            [run.platforms for run in runs],
            [
                {"master": "board_a", "slave": "board_b"},
                {"master": "board_c", "slave": "board_d"},
            ],
        )
        # One id, two runs: the log directories must not collide.
        self.assertEqual(len({run.out_dir for run in runs}), 2)
        self.assertIn("master@board_a", runs[0].out_dir)
        self.assertIn("slave@board_b", runs[0].out_dir)

    def test_the_platform_override_applies_to_every_role(self):
        suite = self.paired(
            """                  - role: master
                    project_dir: master
                    platform_allow: [board_a]
                  - role: slave
                    project_dir: slave
                    platform_allow: [board_a]"""
        )
        runs = make_runner(testsuite_root=suite, platform="board_a").plan()

        self.assertEqual(1, len(runs))
        self.assertEqual(
            runs[0].platforms, {"master": "board_a", "slave": "board_a"}
        )

    def test_the_platform_override_wins_over_platform_sets(self):
        suite = self.paired(
            """                  - role: master
                    project_dir: master
                    platform_allow: [board_a, board_c]
                  - role: slave
                    project_dir: slave
                    platform_allow: [board_a, board_b]""",
            """                platform_sets:
                  - {master: board_c, slave: board_b}""",
        )
        runs = make_runner(testsuite_root=suite, platform="board_a").plan()

        self.assertEqual(1, len(runs))
        self.assertEqual(
            runs[0].platforms, {"master": "board_a", "slave": "board_a"}
        )

    def test_a_role_that_names_no_single_platform_is_refused_by_name(self):
        suite = self.paired(
            """                  - role: master
                    project_dir: master
                    platform_allow: [board_a]
                  - role: slave
                    project_dir: slave
                    platform_allow: [board_b]"""
        )
        with self.assertRaises(BackendError) as caught:
            make_runner(testsuite_root=suite).plan()
        message = str(caught.exception)
        self.assertIn('"master"', message)
        self.assertIn("integration_platforms", message)

    def test_a_role_the_case_gate_refuses_is_reported_with_its_name(self):
        suite = self.paired(
            """                  - role: master
                    project_dir: master
                    platform_allow: [board_a]
                  - role: slave
                    project_dir: slave
                    platform_allow: [board_b]"""
        )
        runner = make_runner(testsuite_root=suite, platform="board_a")

        planned, turned_away = runner.plan_with_filtered()

        self.assertEqual([], planned)
        self.assertEqual(1, len(turned_away))
        self.assertIn('role "slave"', turned_away[0].reason)
        self.assertIn("not allowed", turned_away[0].reason)

    def test_a_paired_run_needs_boards(self):
        # Two QEMU carriers cannot be a pair: there is no Lab Agent to allocate
        # them from and no wiring to allocate.
        suite = self.paired(
            """                  - role: master
                    project_dir: master
                    platform_allow: [qemu_sf32lb52x]
                    integration_platforms: [qemu_sf32lb52x]
                  - role: slave
                    project_dir: slave
                    platform_allow: [qemu_sf32lb55x]
                    integration_platforms: [qemu_sf32lb55x]"""
        )
        with self.assertRaises(BackendError) as caught:
            make_runner(testsuite_root=suite).plan()
        self.assertIn("Lab Agent", str(caught.exception))

    def test_an_explicit_non_board_backend_is_refused(self):
        # --backend is honoured by the single-DUT path; a paired run must not
        # silently flash hardware when the user asked for a simulator.
        suite = self.paired(
            """                  - role: master
                    project_dir: master
                    platform_allow: [board_a]
                    integration_platforms: [board_a]
                  - role: slave
                    project_dir: slave
                    platform_allow: [board_a]
                    integration_platforms: [board_a]"""
        )
        with self.assertRaises(BackendError) as caught:
            make_runner(testsuite_root=suite, backend="qemu").plan()
        message = str(caught.exception)
        self.assertIn("qemu", message)
        self.assertIn("board backend", message)


if __name__ == "__main__":
    unittest.main()
