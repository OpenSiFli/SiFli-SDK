# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Tests for ``lab.runner.discovery``.

The test id rule (``<directory relative to the testsuite root>/<tests key>``)
and the ``common:`` merge are the two behaviours every other part of the
framework silently depends on, so they are pinned here first.
"""

from __future__ import annotations

import json
import os
import unittest

from _support import SdkTestCase  # noqa: F401  (also fixes sys.path)

from lab.runner import discovery
from lab.runner.errors import DiscoveryError


class TestAllowedKeys(SdkTestCase):
    def test_schema_is_the_single_source_of_truth(self):
        keys = discovery.allowed_test_keys()
        # A representative sample: if the schema loses these, callers break.
        for expected in (
            "id",
            "tags",
            "harness",
            "harness_config",
            "timeout",
            "platform_allow",
            "platform_exclude",
            "depends_on",
            "extra_args",
            "extra_configs",
            "build_only",
            "skip",
        ):
            self.assertIn(expected, keys)

    def test_the_keys_the_harnesses_read_validate(self):
        # Read by harness/unity.py. A schema that rejects one makes the guide's
        # own example invalid before anything is built -- which is what
        # `prompt` did until it was added here.
        discovery._validate(
            {
                "tests": [
                    {
                        "id": "a",
                        "harness": "unity",
                        "harness_config": {
                            "suite": "lz4",
                            "prompt": "msh />",
                            "autorun": True,
                        },
                    }
                ]
            },
            "testcase.yaml",
        )


class TestParamsDeclarations(SdkTestCase):
    """A params declaration object must declare something."""

    def validate(self, declaration) -> None:
        discovery._validate(
            {"tests": [{"id": "a", "params": {"cloud.token": declaration}}]},
            "testcase.yaml",
        )

    def test_an_empty_declaration_object_is_rejected(self):
        # `{}` declares neither required nor secret, so it would read as a
        # default of "nothing" while looking like a declaration.
        with self.assertRaises(DiscoveryError) as caught:
            self.validate({})
        self.assertIn("invalid testcase file", str(caught.exception))

    def test_required_secret_and_both_are_accepted(self):
        for declaration in (
            {"required": True},
            {"secret": True},
            {"required": True, "secret": True},
        ):
            with self.subTest(declaration=declaration):
                self.validate(declaration)

    def parse(self, declaration) -> None:
        path = self.write(
            "case/testcase.yaml",
            f"""
            tests:
              upload:
                params:
                  cloud.token: {json.dumps(declaration)}
            """,
        )
        discovery.parse_testcase_file(path, self.root)

    def test_a_declaration_whose_flags_are_all_false_is_rejected(self):
        # `{required: false}` passes the schema's minProperties rule but says
        # the same nothing as `{}`, so discovery rejects it explicitly.
        for declaration in ({"required": False}, {"secret": False}):
            with self.subTest(declaration=declaration):
                with self.assertRaises(DiscoveryError) as caught:
                    self.parse(declaration)
                self.assertIn(
                    "declares neither required nor secret",
                    str(caught.exception),
                )

    def test_a_declaration_with_a_true_flag_is_accepted(self):
        for declaration in ({"required": True}, {"secret": True}):
            with self.subTest(declaration=declaration):
                self.parse(declaration)


class TestListForm(SdkTestCase):
    def test_ids_are_prefixed_with_the_relative_directory(self):
        self.write(
            "get-started/hello_world/testcase.yaml",
            """
            tests:
              - id: hello_world.console
                harness: console
                harness_config:
                  record: ["Hello world!"]
            """,
        )
        instances = discovery.discover(self.root)
        self.assertEqual(len(instances), 1)
        self.assertEqual(instances[0].id, "get-started/hello_world/hello_world.console")
        self.assertEqual(instances[0].tests_key, "hello_world.console")
        self.assertEqual(instances[0].harness, "console")

    def test_a_file_at_the_testsuite_root_has_no_prefix(self):
        self.write("testcase.yaml", "tests:\n  - id: bare\n")
        instances = discovery.discover(self.root)
        self.assertEqual([instance.id for instance in instances], ["bare"])


class TestMappingForm(SdkTestCase):
    def test_mapping_form_is_accepted(self):
        self.write(
            "unit/testcase.yaml",
            """
            tests:
              lz4.roundtrip:
                harness: unity
              lz4.bounds:
                harness: unity
            """,
        )
        instances = discovery.discover(self.root)
        self.assertEqual(
            [instance.id for instance in instances],
            ["unit/lz4.bounds", "unit/lz4.roundtrip"],
        )

    def test_an_empty_mapping_entry_is_allowed(self):
        self.write("unit/testcase.yaml", "tests:\n  only:\n")
        instances = discovery.discover(self.root)
        self.assertEqual(len(instances), 1)
        # Nothing was declared, so the documented default applies.
        self.assertEqual(instances[0].harness, "console")


class TestCommonMerge(SdkTestCase):
    def test_common_supplies_defaults_and_per_test_wins(self):
        self.write(
            "unit/testcase.yaml",
            """
            common:
              harness: unity
              timeout: 30
              tags: [unit]
            tests:
              - id: alpha
              - id: beta
                timeout: 90
                tags: [slow]
            """,
        )
        by_id = {instance.id: instance for instance in discovery.discover(self.root)}

        alpha = by_id["unit/alpha"]
        self.assertEqual(alpha.harness, "unity")
        self.assertEqual(alpha.timeout, 30)
        self.assertEqual(alpha.tags, ["unit"])

        beta = by_id["unit/beta"]
        self.assertEqual(beta.harness, "unity")  # still inherited
        self.assertEqual(beta.timeout, 90)  # overridden
        self.assertEqual(beta.tags, ["slow"])  # replaced, not merged

    def test_common_does_not_leak_between_entries(self):
        self.write(
            "unit/testcase.yaml",
            """
            common:
              harness_config:
                record: ["one"]
            tests:
              - id: alpha
              - id: beta
                harness_config:
                  record: ["two"]
            """,
        )
        by_id = {instance.id: instance for instance in discovery.discover(self.root)}
        self.assertEqual(by_id["unit/alpha"].harness_config["record"], ["one"])
        self.assertEqual(by_id["unit/beta"].harness_config["record"], ["two"])


class TestFixtures(SdkTestCase):
    def test_fixtures_come_from_harness_config(self):
        self.write(
            "unit/testcase.yaml",
            """
            tests:
              - id: spi
                harness_config:
                  fixture:
                    - spi_nor_flash_py25q128:spi2
                    - i2c_sensor
            """,
        )
        instance = discovery.discover(self.root)[0]
        self.assertEqual(
            [fixture.spec for fixture in instance.fixtures],
            ["spi_nor_flash_py25q128:spi2", "i2c_sensor"],
        )

    def test_a_scalar_fixture_is_accepted(self):
        self.write(
            "unit/testcase.yaml",
            """
            tests:
              - id: spi
                harness_config:
                  fixture: spi_nor_flash
            """,
        )
        instance = discovery.discover(self.root)[0]
        self.assertEqual([fixture.name for fixture in instance.fixtures], ["spi_nor_flash"])

    def test_no_fixtures_declared_yields_an_empty_list(self):
        self.write("unit/testcase.yaml", "tests:\n  - id: plain\n")
        self.assertEqual(discovery.discover(self.root)[0].fixtures, [])


class TestConsoles(SdkTestCase):
    """``consoles:`` names the DUT's extra consoles a test needs."""

    def parse(self, entry: str):
        self.write(
            "case/testcase.yaml",
            f"""
            tests:
              - id: probe
                harness: pytest
{entry}
            """,
        )
        return discovery.discover(self.root)

    def test_names_are_parsed_in_order(self):
        instance = self.parse("                consoles: [lcpu, acpu]")[0]
        self.assertEqual(instance.consoles, ("lcpu", "acpu"))

    def test_omitting_the_field_means_the_main_console_only(self):
        instance = self.parse("                timeout: 30")[0]
        self.assertEqual(instance.consoles, ())

    def test_a_bare_string_is_refused(self):
        with self.assertRaises(DiscoveryError):
            self.parse("                consoles: lcpu")

    def test_an_empty_list_is_refused(self):
        with self.assertRaises(DiscoveryError):
            self.parse("                consoles: []")

    def test_a_duplicate_name_is_refused(self):
        with self.assertRaises(DiscoveryError):
            self.parse("                consoles: [lcpu, lcpu]")

    def test_a_non_string_name_is_refused(self):
        with self.assertRaises(DiscoveryError):
            self.parse("                consoles: [1]")

    def test_a_paired_test_cannot_declare_consoles(self):
        with self.assertRaises(DiscoveryError) as caught:
            self.parse(
                "                dut:\n"
                "                  - {role: master}\n"
                "                  - {role: slave}\n"
                "                consoles: [lcpu]"
            )
        self.assertIn("consoles", str(caught.exception))

    def test_only_the_pytest_harness_may_declare_consoles(self):
        self.write(
            "case/testcase.yaml",
            """
            tests:
              - id: probe
                harness: console
                consoles: [lcpu]
            """,
        )
        with self.assertRaises(DiscoveryError) as caught:
            discovery.discover(self.root)
        self.assertIn("pytest", str(caught.exception))


class TestDiscoveryErrors(SdkTestCase):
    def test_missing_root_is_reported(self):
        with self.assertRaises(DiscoveryError) as caught:
            discovery.discover(os.path.join(self.root, "does-not-exist"))
        self.assertIn("does not exist", str(caught.exception))

    def test_empty_file_is_reported(self):
        path = self.write("unit/testcase.yaml", "\n")
        with self.assertRaises(DiscoveryError) as caught:
            discovery.discover(self.root)
        self.assertIn("empty", str(caught.exception))
        self.assertIn(os.path.basename(path), str(caught.exception))

    def test_missing_tests_key_is_reported(self):
        self.write("unit/testcase.yaml", "common:\n  harness: console\n")
        with self.assertRaises(DiscoveryError) as caught:
            discovery.discover(self.root)
        self.assertIn("'tests' is a required property", str(caught.exception))

    def test_unknown_field_is_rejected(self):
        self.write(
            "unit/testcase.yaml",
            """
            tests:
              - id: alpha
                not_a_real_field: 1
            """,
        )
        with self.assertRaises(DiscoveryError) as caught:
            discovery.discover(self.root)
        self.assertIn("not_a_real_field", str(caught.exception))

    def test_duplicate_id_inside_one_file_is_rejected(self):
        self.write(
            "unit/testcase.yaml",
            """
            tests:
              - id: alpha
              - id: alpha
            """,
        )
        with self.assertRaises(DiscoveryError) as caught:
            discovery.discover(self.root)
        self.assertIn("duplicate test id", str(caught.exception).lower())

    def test_duplicate_id_across_the_tree_is_rejected(self):
        # A root-level test may spell out an id that a subdirectory reaches
        # implicitly: `a/k` from both sides.
        self.write("testcase.yaml", "tests:\n  - id: a/k\n")
        self.write("a/testcase.yaml", "tests:\n  - id: k\n")
        with self.assertRaises(DiscoveryError) as caught:
            discovery.discover(self.root)
        self.assertIn("Duplicate test id", str(caught.exception))
        self.assertIn("a/k", str(caught.exception))

    def test_malformed_yaml_is_reported(self):
        self.write("unit/testcase.yaml", "tests: [unclosed\n")
        with self.assertRaises(DiscoveryError) as caught:
            discovery.discover(self.root)
        self.assertIn("malformed YAML", str(caught.exception))

    def test_a_non_mapping_entry_in_the_list_form_is_rejected(self):
        # The schema is checked before the hand-written parser, so the wording
        # comes from jsonschema; what matters is that it is rejected loudly.
        self.write("unit/testcase.yaml", "tests:\n  - just-a-string\n")
        with self.assertRaises(DiscoveryError) as caught:
            discovery.discover(self.root)
        self.assertIn("tests", str(caught.exception))


class TestSkippedDirectories(SdkTestCase):
    def test_build_and_hidden_directories_are_not_descended(self):
        self.write("unit/testcase.yaml", "tests:\n  - id: kept\n")
        self.write("build_sf32lb52/testcase.yaml", "tests:\n  - id: from_build\n")
        self.write("build/testcase.yaml", "tests:\n  - id: from_build_dir\n")
        self.write(".cache/testcase.yaml", "tests:\n  - id: from_cache\n")

        ids = [instance.id for instance in discovery.discover(self.root)]
        self.assertEqual(ids, ["unit/kept"])


class TestTagFilter(SdkTestCase):
    def setUp(self):
        super().setUp()
        self.write(
            "unit/testcase.yaml",
            """
            tests:
              - id: fast
                tags: [unit, quick]
              - id: flashy
                tags: [unit, flash]
              - id: lonely
            """,
        )

    def test_union_of_requested_tags(self):
        ids = [
            instance.id
            for instance in discovery.discover(self.root, tags=["quick", "flash"])
        ]
        self.assertEqual(ids, ["unit/fast", "unit/flashy"])

    def test_no_tag_filter_keeps_everything(self):
        self.assertEqual(len(discovery.discover(self.root)), 3)

    def test_a_tag_nobody_carries_selects_nothing(self):
        self.assertEqual(discovery.discover(self.root, tags=["nope"]), [])


class TestDiscoveryOrder(SdkTestCase):
    def test_results_are_sorted_by_id(self):
        self.write("z/testcase.yaml", "tests:\n  - id: last\n")
        self.write("a/testcase.yaml", "tests:\n  - id: first\n")
        ids = [instance.id for instance in discovery.discover(self.root)]
        self.assertEqual(ids, sorted(ids))


class TestBuildDirName(SdkTestCase):
    def test_build_dir_name_is_none_until_a_platform_is_chosen(self):
        self.write("unit/testcase.yaml", "tests:\n  - id: alpha\n")
        instance = discovery.discover(self.root)[0]
        self.assertIsNone(instance.build_dir_name)
        instance.platform = "sf32lb52-lcd_n16r8"
        self.assertEqual(instance.build_dir_name, "build_sf32lb52-lcd_n16r8")


class TestMultiDut(SdkTestCase):
    """The ``dut:`` list: several roles, each with its own project and boards."""

    def parse(self, yaml_text: str):
        self.write("pair/testcase.yaml", yaml_text)
        return discovery.discover(self.root)

    def test_roles_are_parsed_with_their_own_fields(self):
        instances = self.parse("""
            tests:
              - id: pair
                harness: pytest
                dut:
                  - role: master
                    project_dir: ../master/project
                    platform_allow: [board_a]
                    integration_platforms: [board_a]
                  - role: slave
                    project_dir: ../slave/project
                    platform_allow: [board_b]
                    integration_platforms: [board_b]
                start_order: [slave, master]
        """)
        self.assertEqual(len(instances), 1)
        instance = instances[0]
        self.assertTrue(instance.multi_dut)
        self.assertEqual([dut.role for dut in instance.duts], ["master", "slave"])
        self.assertEqual(instance.duts[0].project_dir, "../master/project")
        self.assertEqual(instance.duts[0].platform_allow, ["board_a"])
        self.assertEqual(instance.duts[1].integration_platforms, ["board_b"])
        self.assertEqual(instance.start_order, ["slave", "master"])

    def test_platform_sets_are_parsed(self):
        instance = self.parse("""
            tests:
              - id: pair
                harness: pytest
                dut:
                  - {role: master, platform_allow: [board_a]}
                  - {role: slave, platform_allow: [board_b]}
                platform_sets:
                  - {master: board_a, slave: board_b}
        """)[0]
        self.assertEqual(
            instance.platform_sets, [{"master": "board_a", "slave": "board_b"}]
        )

    def test_a_duplicate_role_is_rejected_and_named(self):
        with self.assertRaises(DiscoveryError) as caught:
            self.parse("""
                tests:
                  - id: pair
                    harness: pytest
                    dut:
                      - {role: master}
                      - {role: master}
            """)
        self.assertIn('duplicate role "master"', str(caught.exception))

    def test_a_role_name_that_cannot_be_a_file_name_is_rejected(self):
        # The role names that role's log file, so a path separator in it would
        # write outside the run's directory.
        with self.assertRaises(DiscoveryError) as caught:
            self.parse("""
                tests:
                  - id: pair
                    harness: pytest
                    dut:
                      - {role: ../escape}
                      - {role: slave}
            """)
        self.assertIn("../escape", str(caught.exception))
        self.assertIn("log file", str(caught.exception))

    def test_a_paired_test_that_forgets_the_harness_is_refused(self):
        # `harness` defaults to console, which reads one console; the message
        # has to say so rather than let the run find out.
        with self.assertRaises(DiscoveryError) as caught:
            self.parse("""
                tests:
                  - id: pair
                    dut:
                      - {role: master}
                      - {role: slave}
            """)
        self.assertIn("harness: pytest", str(caught.exception))

    def test_another_harness_beside_dut_is_refused(self):
        with self.assertRaises(DiscoveryError) as caught:
            self.parse("""
                tests:
                  - id: pair
                    harness: console
                    dut:
                      - {role: master}
                      - {role: slave}
            """)
        message = str(caught.exception)
        self.assertIn("console", message)
        self.assertIn("pytest", message)

    def test_a_fixture_beside_dut_is_refused(self):
        # One fixture list would be requested for every role, while the paired
        # suite refuses to open an instrument for a group; the run would
        # allocate the bench and then fail inside the suite.
        with self.assertRaises(DiscoveryError) as caught:
            self.parse("""
                tests:
                  - id: pair
                    harness: pytest
                    harness_config:
                      fixture: wifi_ap:5g
                    dut:
                      - {role: master}
                      - {role: slave}
            """)
        message = str(caught.exception)
        self.assertIn("wifi_ap:5g", message)
        self.assertIn("fixture", message)

    def test_more_than_two_roles_is_refused_at_discovery(self):
        # No lab pair can match a larger group; failing here names the
        # configuration instead of failing after every role has been built.
        with self.assertRaises(DiscoveryError) as caught:
            discovery._dut_specs(
                {"dut": [{"role": "a"}, {"role": "b"}, {"role": "c"}]}, "pair"
            )
        self.assertIn("3 roles", str(caught.exception))
        self.assertIn("two boards", str(caught.exception))

    def test_three_roles_are_named_before_the_schema(self):
        # With jsonschema installed the schema would answer with the generic
        # oneOf text; the pre-check runs first and names the field.
        with self.assertRaises(DiscoveryError) as caught:
            self.parse("""
                tests:
                  - id: pair
                    harness: pytest
                    dut:
                      - {role: a}
                      - {role: b}
                      - {role: c}
            """)
        self.assertIn("lists 3 roles", str(caught.exception))

    def test_a_non_string_role_is_refused_without_the_schema(self):
        # With jsonschema the schema rejects it; this path must hold on its own,
        # or `role: 123` becomes a valid-looking name.
        with self.assertRaises(DiscoveryError) as caught:
            discovery._dut_specs(
                {"dut": [{"role": 123}, {"role": "slave"}]}, "pair"
            )
        self.assertIn("string", str(caught.exception))

    def test_a_non_mapping_common_is_rejected(self):
        # `common: false` must not be folded into an empty mapping: that would
        # silently ignore a malformed shared block.
        with self.assertRaises(DiscoveryError) as caught:
            self.parse("""
                common: false
                tests:
                  - id: one
                    harness: console
            """)
        message = str(caught.exception)
        self.assertIn("common", message)
        self.assertIn("mapping", message)

    def test_a_non_mapping_harness_config_beside_dut_is_a_discovery_error(self):
        # The pre-check runs before the schema; a shape it cannot read must be
        # left to the schema rather than raising AttributeError out of discovery.
        with self.assertRaises(DiscoveryError) as caught:
            self.parse("""
                tests:
                  - id: pair
                    harness: pytest
                    harness_config: oops
                    dut:
                      - {role: master}
                      - {role: slave}
            """)
        self.assertIn("harness_config", str(caught.exception))

    def test_a_single_instance_field_beside_dut_is_refused(self):
        # The schema says these two shapes are exclusive; the message has to
        # name the field instead of saying "valid under none of the schemas".
        with self.assertRaises(DiscoveryError) as caught:
            self.parse("""
                tests:
                  - id: pair
                    harness: pytest
                    project_dir: project
                    dut:
                      - {role: master}
                      - {role: slave}
            """)
        self.assertIn("project_dir", str(caught.exception))
        self.assertIn("per role", str(caught.exception))

    def test_start_order_has_to_name_every_role(self):
        with self.assertRaises(DiscoveryError) as caught:
            self.parse("""
                tests:
                  - id: pair
                    harness: pytest
                    start_order: [slave]
                    dut:
                      - {role: master}
                      - {role: slave}
            """)
        message = str(caught.exception)
        self.assertIn("master", message)
        self.assertIn("leaves out", message)

    def test_start_order_cannot_name_a_role_that_does_not_exist(self):
        with self.assertRaises(DiscoveryError) as caught:
            self.parse("""
                tests:
                  - id: pair
                    harness: pytest
                    start_order: [master, slave, other]
                    dut:
                      - {role: master}
                      - {role: slave}
            """)
        self.assertIn("other", str(caught.exception))

    def test_start_order_without_dut_is_refused(self):
        with self.assertRaises(DiscoveryError) as caught:
            self.parse("""
                tests:
                  - id: single
                    harness: pytest
                    start_order: [a]
            """)
        self.assertIn("dut", str(caught.exception))

    def test_a_platform_set_has_to_cover_every_role(self):
        with self.assertRaises(DiscoveryError) as caught:
            self.parse("""
                tests:
                  - id: pair
                    harness: pytest
                    dut:
                      - {role: master, platform_allow: [board_a]}
                      - {role: slave, platform_allow: [board_b]}
                    platform_sets:
                      - {master: board_a}
            """)
        message = str(caught.exception)
        self.assertIn("slave", message)
        self.assertIn("leaves out", message)

    def test_a_platform_set_cannot_name_an_unknown_role(self):
        with self.assertRaises(DiscoveryError) as caught:
            self.parse("""
                tests:
                  - id: pair
                    harness: pytest
                    dut:
                      - {role: master, platform_allow: [board_a]}
                      - {role: slave, platform_allow: [board_b]}
                    platform_sets:
                      - {master: board_a, slave: board_b, extra: board_c}
            """)
        self.assertIn("extra", str(caught.exception))

    def test_a_platform_set_outside_a_roles_allow_list_is_refused(self):
        # The combination must be one the role was verified on; a typo that
        # slipped past every other check would fail at allocation instead.
        with self.assertRaises(DiscoveryError) as caught:
            self.parse("""
                tests:
                  - id: pair
                    harness: pytest
                    dut:
                      - {role: master, platform_allow: [board_a]}
                      - {role: slave, platform_allow: [board_b]}
                    platform_sets:
                      - {master: board_x, slave: board_b}
            """)
        message = str(caught.exception)
        self.assertIn('role "master"', message)
        self.assertIn("board_x", message)

    def test_platform_sets_and_integration_platforms_are_exclusive(self):
        with self.assertRaises(DiscoveryError) as caught:
            self.parse("""
                tests:
                  - id: pair
                    harness: pytest
                    dut:
                      - {role: master, platform_allow: [board_a], integration_platforms: [board_a]}
                      - {role: slave, platform_allow: [board_b]}
                    platform_sets:
                      - {master: board_a, slave: board_b}
            """)
        message = str(caught.exception)
        self.assertIn("master", message)
        self.assertIn("platform_sets", message)

    def test_a_role_may_not_list_several_integration_platforms(self):
        # A candidate list would silently become a cartesian product of boards
        # that were never wired together.
        with self.assertRaises(DiscoveryError) as caught:
            self.parse("""
                tests:
                  - id: pair
                    harness: pytest
                    dut:
                      - {role: master, integration_platforms: [board_a, board_b]}
                      - {role: slave}
            """)
        self.assertIn("invalid testcase file", str(caught.exception))

    def test_common_supplies_the_dut_list(self):
        self.write("pair/testcase.yaml", """
            common:
              dut:
                - {role: master}
                - {role: slave}
              start_order: [slave, master]
            tests:
              - id: one
                harness: pytest
              - id: two
                harness: pytest
        """)
        instances = {
            instance.id: instance for instance in discovery.discover(self.root)
        }
        self.assertEqual(len(instances), 2)
        for instance in instances.values():
            self.assertEqual([dut.role for dut in instance.duts], ["master", "slave"])
            self.assertEqual(instance.start_order, ["slave", "master"])

    def test_a_common_start_order_can_meet_a_dut_from_the_entry(self):
        # `common:` is a template, not an entry: it may carry a key that only
        # becomes meaningful once an entry supplies the rest.
        self.write("pair/testcase.yaml", """
            common:
              start_order: [slave, master]
            tests:
              - id: ordered
                harness: pytest
                dut:
                  - {role: master}
                  - {role: slave}
        """)
        instance = discovery.discover(self.root)[0]
        self.assertEqual(instance.start_order, ["slave", "master"])

    def test_common_may_not_carry_an_id(self):
        # Every entry would inherit the same id, and in the list form it would
        # override the entry's own: the id names exactly one test.
        self.write("pair/testcase.yaml", """
            common:
              id: shared
            tests:
              - harness: pytest
        """)
        with self.assertRaises(DiscoveryError) as caught:
            discovery.discover(self.root)
        message = str(caught.exception)
        self.assertIn("common", message)
        self.assertIn("id", message)

    def test_a_list_entry_without_an_id_is_reported(self):
        self.write("unit/testcase.yaml", """
            tests:
              - harness: console
        """)
        with self.assertRaises(DiscoveryError) as caught:
            discovery.discover(self.root)
        self.assertIn("id", str(caught.exception))

    def test_a_numeric_platform_set_key_is_read_as_its_role_name(self):
        # YAML writes an unquoted `1` as an int, and a role may be named "1";
        # the key-set check and the lookups have to agree on one spelling.
        instance = self.parse("""
            tests:
              - id: pair
                harness: pytest
                dut:
                  - {role: "1", platform_allow: [board_a]}
                  - {role: "2", platform_allow: [board_b]}
                platform_sets:
                  - {1: board_a, 2: board_b}
        """)[0]
        self.assertEqual(instance.platform_sets, [{"1": "board_a", "2": "board_b"}])

    def test_platform_set_keys_that_collide_as_role_names_are_refused(self):
        with self.assertRaises(DiscoveryError) as caught:
            self.parse("""
                tests:
                  - id: pair
                    harness: pytest
                    dut:
                      - {role: "1", platform_allow: [board_a]}
                      - {role: "2", platform_allow: [board_a]}
                    platform_sets:
                      - {1: board_a, "1": board_a, 2: board_a}
            """)
        self.assertIn("collide", str(caught.exception))

    def test_a_paired_case_may_be_build_only(self):
        # Build-only means "build both roles, run neither"; it is an instance
        # decision, so the paired shape accepts it like the single one does.
        instance = self.parse("""
            tests:
              - id: pair
                harness: pytest
                build_only: true
                dut:
                  - {role: master}
                  - {role: slave}
        """)[0]
        self.assertTrue(instance.build_only)

    def test_a_role_cannot_list_two_platforms_even_without_jsonschema(self):
        # The schema says maxItems: 1, but `_validate` is a no-op when
        # jsonschema is unavailable, and the planner reads this list.
        with self.assertRaises(DiscoveryError) as caught:
            discovery._dut_specs(
                {
                    "dut": [
                        {
                            "role": "master",
                            "integration_platforms": ["board_a", "board_b"],
                        },
                        {"role": "slave"},
                    ]
                },
                "pair",
            )
        message = str(caught.exception)
        self.assertIn('"master"', message)
        self.assertIn("platform_sets", message)

    def test_a_duplicated_start_order_role_is_refused_without_jsonschema(self):
        with self.assertRaises(DiscoveryError) as caught:
            discovery._start_order(
                {"start_order": ["master", "slave", "master"]},
                "pair",
                ["master", "slave"],
            )
        self.assertIn("more than once", str(caught.exception))

    def test_a_test_entry_may_override_a_key_common_supplied(self):
        # `common:` names the roles and one entry adds its own start order: the
        # schema has to see the merged entry, or it rejects the split as an
        # entry with `start_order` but no `dut`.
        self.write("pair/testcase.yaml", """
            common:
              dut:
                - {role: master}
                - {role: slave}
            tests:
              - id: plain
                harness: pytest
              - id: ordered
                harness: pytest
                start_order: [slave, master]
        """)
        instances = {
            instance.id: instance for instance in discovery.discover(self.root)
        }
        self.assertEqual(instances["pair/ordered"].start_order, ["slave", "master"])
        self.assertEqual(instances["pair/plain"].start_order, [])

    def test_a_single_dut_test_is_still_a_single_dut_test(self):
        self.write("single/testcase.yaml", """
            tests:
              - id: plain
                harness: console
        """)
        instance = discovery.discover(self.root)[0]
        self.assertFalse(instance.multi_dut)
        self.assertEqual(instance.duts, [])
        self.assertEqual(instance.start_order, [])
        self.assertEqual(instance.platform_sets, [])


class TestExtraConfigs(SdkTestCase):
    def test_extra_configs_are_parsed_and_normalized(self):
        self.write(
            "ui/testcase.yaml",
            """
            tests:
              - id: lvgl.smoke
                harness: pytest
                extra_configs:
                  - CONFIG_LVGL_USING_AUTOTEST=y
                  - LV_USE_SNAPSHOT=y
                  - "# CONFIG_ULOG_USING_COLOR is not set"
            """,
        )
        instance = discovery.discover(self.root)[0]
        self.assertEqual(
            instance.extra_configs,
            [
                "CONFIG_LVGL_USING_AUTOTEST=y",
                "CONFIG_LV_USE_SNAPSHOT=y",
                "# CONFIG_ULOG_USING_COLOR is not set",
            ],
        )

    def test_common_extra_configs_inherit_and_per_test_wins(self):
        self.write(
            "ui/testcase.yaml",
            """
            common:
              extra_configs:
                - CONFIG_LVGL_USING_AUTOTEST=y
            tests:
              - id: alpha
              - id: beta
                extra_configs:
                  - CONFIG_CUSTOM_MODE=1
            """,
        )
        by_id = {item.id: item for item in discovery.discover(self.root)}
        self.assertEqual(
            by_id["ui/alpha"].extra_configs, ["CONFIG_LVGL_USING_AUTOTEST=y"]
        )
        self.assertEqual(by_id["ui/beta"].extra_configs, ["CONFIG_CUSTOM_MODE=1"])

    def test_malformed_extra_config_is_rejected(self):
        self.write(
            "ui/testcase.yaml",
            """
            tests:
              - id: bad
                extra_configs:
                  - NOT_A_KCONFIG_ASSIGNMENT
            """,
        )
        with self.assertRaises(DiscoveryError) as caught:
            discovery.discover(self.root)
        self.assertIn("extra_configs", str(caught.exception))

    def test_paired_case_also_accepts_extra_configs(self):
        self.write(
            "pair/testcase.yaml",
            """
            tests:
              - id: link
                harness: pytest
                extra_configs:
                  - CONFIG_LVGL_USING_AUTOTEST=y
                dut:
                  - {role: master}
                  - {role: slave}
            """,
        )
        instance = discovery.discover(self.root)[0]
        self.assertEqual(instance.extra_configs, ["CONFIG_LVGL_USING_AUTOTEST=y"])


if __name__ == "__main__":
    unittest.main()
