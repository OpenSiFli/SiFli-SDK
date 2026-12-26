# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Tests for ``lab.runner.binding``.

The binding file is the only place in the framework that mentions physical
reality, and it is written by the hardware team rather than by test authors.
That makes a clear error message the feature under test here: a typo in a mux
reference or a missing console port must fail at load time, with the offending
location named.
"""

from __future__ import annotations

import unittest

from _support import SdkTestCase  # noqa: F401  (also fixes sys.path)

from lab.runner import binding
from lab.runner.errors import BindingError

MINIMAL = {
    "testbed": [
        {
            "id": "tb_01",
            "platform": "sf32lb52-lcd_n16r8",
            "console": {"port": "COM13"},
        }
    ]
}


class TestTopLevelShapes(SdkTestCase):
    def test_a_bare_list_is_accepted(self):
        testbeds = binding.parse_binding(list(MINIMAL["testbed"]))
        self.assertEqual([t.id for t in testbeds], ["tb_01"])

    def test_a_missing_testbed_key_is_reported(self):
        with self.assertRaises(BindingError) as caught:
            binding.parse_binding({"boards": []}, source="b.yaml")
        self.assertIn("testbed", str(caught.exception))

    def test_a_non_list_testbed_is_reported(self):
        with self.assertRaises(BindingError):
            binding.parse_binding({"testbed": {"id": "x"}})

    def test_a_scalar_top_level_is_reported(self):
        with self.assertRaises(BindingError):
            binding.parse_binding("just a string")


class TestTestbedValidation(SdkTestCase):
    def test_a_missing_id_is_reported(self):
        with self.assertRaises(BindingError) as caught:
            binding.parse_binding({"testbed": [{"platform": "p"}]})
        self.assertIn('needs an "id"', str(caught.exception))

    def test_a_missing_platform_is_reported_with_the_testbed_id(self):
        with self.assertRaises(BindingError) as caught:
            binding.parse_binding({"testbed": [{"id": "tb_01"}]})
        self.assertIn("tb_01", str(caught.exception))
        self.assertIn("platform", str(caught.exception))

    def test_a_non_mapping_entry_is_reported_with_its_index(self):
        with self.assertRaises(BindingError) as caught:
            binding.parse_binding({"testbed": ["nope"]})
        self.assertIn("testbed[0]", str(caught.exception))

    def test_duplicate_testbed_ids_are_rejected(self):
        entry = {"id": "tb_01", "platform": "p"}
        with self.assertRaises(BindingError) as caught:
            binding.parse_binding({"testbed": [entry, dict(entry)]}, source="b.yaml")
        self.assertIn("duplicate testbed id", str(caught.exception))

    def test_a_testbed_without_a_console_is_still_loadable(self):
        # A build-only or host-backed testbed has no serial port to name.
        testbeds = binding.parse_binding({"testbed": [{"id": "t", "platform": "p"}]})
        self.assertIsNone(testbeds[0].console)


class TestConsoleValidation(SdkTestCase):
    def test_the_default_baud_matches_the_sdk_console(self):
        testbeds = binding.parse_binding(MINIMAL)
        self.assertEqual(testbeds[0].console.baud, 1000000)

    def test_a_missing_port_is_reported(self):
        with self.assertRaises(BindingError) as caught:
            binding.parse_binding(
                {"testbed": [{"id": "t", "platform": "p", "console": {"baud": 9600}}]}
            )
        self.assertIn('needs a "port"', str(caught.exception))

    def test_a_non_integer_baud_is_reported(self):
        with self.assertRaises(BindingError) as caught:
            binding.parse_binding(
                {"testbed": [{"id": "t", "platform": "p", "console": {"port": "COM1", "baud": "fast"}}]}
            )
        self.assertIn("baud must be an integer", str(caught.exception))

    def test_dtr_and_rts_default_to_false_and_accept_booleans(self):
        testbeds = binding.parse_binding(MINIMAL)
        self.assertFalse(testbeds[0].console.dtr)
        self.assertFalse(testbeds[0].console.rts)

        overridden = binding.parse_binding(
            {
                "testbed": [
                    {
                        "id": "t",
                        "platform": "p",
                        "console": {"port": "COM9", "dtr": True, "rts": False},
                    }
                ]
            }
        )
        self.assertTrue(overridden[0].console.dtr)
        self.assertFalse(overridden[0].console.rts)

    def test_non_boolean_dtr_or_rts_is_reported(self):
        for field_name, bad_val in (("dtr", 1), ("rts", "false")):
            with self.subTest(field_name=field_name):
                with self.assertRaises(BindingError) as caught:
                    binding.parse_binding(
                        {
                            "testbed": [
                                {
                                    "id": "t",
                                    "platform": "p",
                                    "console": {"port": "COM9", field_name: bad_val},
                                }
                            ]
                        }
                    )
                self.assertIn(f".{field_name} must be a boolean", str(caught.exception))


class TestNamedConsoles(SdkTestCase):
    """``consoles:`` -- the DUT's second UART, named by role.

    The main ``console:`` is what a console harness reads; a named entry is
    addressed as ``dut:<name>``. These rules exist because two streams on one
    physical port split or drop bytes, and because a name a test can address
    must be unambiguous.
    """

    def document(self, consoles, console=None):
        entry = {"id": "tb", "platform": "p"}
        if console is not None:
            entry["console"] = console
        entry["consoles"] = consoles
        return {"testbed": [entry]}

    def test_named_consoles_are_parsed_by_name(self):
        testbeds = binding.parse_binding(
            self.document(
                [
                    {"name": "lcpu", "port": "COM7"},
                    {"name": "acpu", "port": "COM8", "baud": 921600},
                ],
                console={"port": "COM6"},
            )
        )
        consoles = testbeds[0].consoles
        self.assertEqual(sorted(consoles), ["acpu", "lcpu"])
        self.assertEqual(consoles["lcpu"].port, "COM7")
        self.assertEqual(consoles["lcpu"].baud, 1000000)  # the shared default
        self.assertEqual(consoles["acpu"].baud, 921600)

    def test_a_testbed_without_named_consoles_has_an_empty_map(self):
        self.assertEqual(binding.parse_binding(MINIMAL)[0].consoles, {})

    def test_the_instances_console_requirement_defaults_to_empty(self):
        from lab.runner.model import TestInstance

        instance = TestInstance(
            id="t", testsuite_root="/s", testcase_dir="/s/d", tests_key="t"
        )
        self.assertEqual(instance.consoles, ())
        self.assertEqual(
            TestInstance(
                id="t",
                testsuite_root="/s",
                testcase_dir="/s/d",
                tests_key="t",
                consoles=("lcpu",),
            ).consoles,
            ("lcpu",),
        )

    def test_consoles_must_be_a_list(self):
        with self.assertRaises(BindingError) as caught:
            binding.parse_binding(self.document({"name": "lcpu", "port": "COM7"}))
        message = str(caught.exception)
        self.assertIn("testbed[0].consoles", message)
        self.assertIn("list", message)

    def test_an_entry_must_be_a_mapping(self):
        with self.assertRaises(BindingError) as caught:
            binding.parse_binding(self.document(["COM7"]))
        self.assertIn("testbed[0].consoles[0]", str(caught.exception))

    def test_a_missing_name_is_reported(self):
        with self.assertRaises(BindingError) as caught:
            binding.parse_binding(self.document([{"port": "COM7"}]))
        self.assertIn('non-empty "name"', str(caught.exception))

    def test_an_empty_name_is_reported(self):
        with self.assertRaises(BindingError) as caught:
            binding.parse_binding(self.document([{"name": "  ", "port": "COM7"}]))
        self.assertIn('non-empty "name"', str(caught.exception))

    def test_the_reserved_name_dut_is_rejected(self):
        with self.assertRaises(BindingError) as caught:
            binding.parse_binding(self.document([{"name": "dut", "port": "COM7"}]))
        message = str(caught.exception)
        self.assertIn('"dut"', message)
        self.assertIn("reserved", message)

    def test_duplicate_names_are_rejected(self):
        with self.assertRaises(BindingError) as caught:
            binding.parse_binding(
                self.document(
                    [
                        {"name": "lcpu", "port": "COM7"},
                        {"name": "lcpu", "port": "COM8"},
                    ]
                )
            )
        self.assertIn('duplicate console name "lcpu"', str(caught.exception))

    def test_a_missing_port_is_reported(self):
        with self.assertRaises(BindingError) as caught:
            binding.parse_binding(self.document([{"name": "lcpu", "baud": 9600}]))
        self.assertIn('needs a "port"', str(caught.exception))

    def test_a_non_integer_baud_is_reported(self):
        with self.assertRaises(BindingError) as caught:
            binding.parse_binding(
                self.document([{"name": "lcpu", "port": "COM7", "baud": "fast"}])
            )
        self.assertIn("baud must be an integer", str(caught.exception))

    def test_an_unknown_key_is_rejected_with_the_known_ones_listed(self):
        # Unlike the testbed entry, a console entry has no runner-owned keys: a
        # typo such as `badu` would otherwise leave the console at the default
        # rate and surface as garbled output much later.
        with self.assertRaises(BindingError) as caught:
            binding.parse_binding(
                self.document([{"name": "lcpu", "port": "COM7", "badu": 9600}])
            )
        message = str(caught.exception)
        self.assertIn("badu", message)
        for key in ("name", "port", "baud"):
            self.assertIn(key, message)

    def test_two_consoles_on_one_port_are_rejected(self):
        with self.assertRaises(BindingError) as caught:
            binding.parse_binding(
                self.document(
                    [
                        {"name": "lcpu", "port": "COM7"},
                        {"name": "acpu", "port": "COM7"},
                    ]
                )
            )
        message = str(caught.exception)
        self.assertIn("COM7", message)
        self.assertIn("one physical port", message)

    def test_port_uniqueness_ignores_case_and_surrounding_space(self):
        with self.assertRaises(BindingError):
            binding.parse_binding(
                self.document(
                    [
                        {"name": "lcpu", "port": "COM7"},
                        {"name": "acpu", "port": " com7 "},
                    ]
                )
            )

    def test_a_named_console_may_not_share_the_main_console_port(self):
        with self.assertRaises(BindingError) as caught:
            binding.parse_binding(
                self.document([{"name": "lcpu", "port": "com6"}], console={"port": "COM6"})
            )
        message = str(caught.exception)
        self.assertIn("main console", message)
        self.assertIn("com6", message.casefold())

    def test_the_binding_keeps_consoles_verbatim_for_the_runner(self):
        testbeds = binding.parse_binding(
            self.document([{"name": "lcpu", "port": "COM7"}])
        )
        self.assertEqual(testbeds[0].raw["consoles"], [{"name": "lcpu", "port": "COM7"}])


class TestConnectionValidation(SdkTestCase):
    def test_a_connection_without_a_fixture_is_reported(self):
        with self.assertRaises(BindingError) as caught:
            binding.parse_binding(
                {"testbed": [{"id": "t", "platform": "p", "connections": [{"pinmap": []}]}]}
            )
        self.assertIn('needs a "fixture"', str(caught.exception))

    def test_a_connection_is_reported_against_its_testbed_and_index(self):
        with self.assertRaises(BindingError) as caught:
            binding.parse_binding(
                {"testbed": [{"id": "t", "platform": "p", "connections": [{"fixture": "f", "pinmap": 3}]}]}
            )
        message = str(caught.exception)
        self.assertIn("testbed[0].connections[0]", message)
        self.assertIn("pinmap must be a list", message)

    def test_a_connection_without_a_pinmap_gets_an_empty_one(self):
        testbeds = binding.parse_binding(
            {"testbed": [{"id": "t", "platform": "p", "connections": [{"fixture": "f"}]}]}
        )
        self.assertEqual(testbeds[0].connections[0].pinmap, [])


class TestMuxValidation(SdkTestCase):
    def test_muxes_are_parsed(self):
        testbeds = binding.parse_binding(
            {
                "testbed": [
                    {
                        "id": "t",
                        "platform": "p",
                        "muxes": [{"id": "mux_01", "type": "relay", "channel_num": 4}],
                    }
                ]
            }
        )
        self.assertEqual(testbeds[0].muxes[0].id, "mux_01")
        self.assertEqual(testbeds[0].muxes[0].channel_num, 4)

    def test_a_missing_mux_id_is_reported(self):
        with self.assertRaises(BindingError):
            binding.parse_binding({"testbed": [{"id": "t", "platform": "p", "muxes": [{"type": "relay"}]}]})

    def test_a_non_integer_channel_count_is_reported(self):
        with self.assertRaises(BindingError):
            binding.parse_binding(
                {"testbed": [{"id": "t", "platform": "p", "muxes": [{"id": "m", "channel_num": "four"}]}]}
            )

    def test_a_connection_naming_an_undeclared_mux_is_rejected(self):
        with self.assertRaises(BindingError) as caught:
            binding.parse_binding(
                {
                    "testbed": [
                        {
                            "id": "t",
                            "platform": "p",
                            "muxes": [{"id": "mux_01", "channel_num": 4}],
                            "connections": [{"fixture": "f", "mux": "mux_99.channel.1"}],
                        }
                    ]
                }
            )
        message = str(caught.exception)
        self.assertIn("mux_99", message)
        # The message should say what *is* available, not just what is wrong.
        self.assertIn("mux_01", message)

    def test_a_mux_reference_is_allowed_when_the_testbed_declares_none(self):
        # Muxes are owned by the runner rather than the testbed, so a binding
        # may name a mux from the runner's pool; only a *contradicted* reference
        # (testbed declares muxes, but not this one) is an error.
        testbeds = binding.parse_binding(
            {
                "testbed": [
                    {"id": "t", "platform": "p", "connections": [{"fixture": "f", "mux": "mux_01.channel.1"}]}
                ]
            }
        )
        self.assertEqual(testbeds[0].connections[0].mux, "mux_01.channel.1")

    def test_the_channel_suffix_is_not_part_of_the_mux_id(self):
        testbeds = binding.parse_binding(
            {
                "testbed": [
                    {
                        "id": "t",
                        "platform": "p",
                        "muxes": [{"id": "mux_01", "channel_num": 8}],
                        "connections": [{"fixture": "f", "mux": "mux_01.channel.7"}],
                    }
                ]
            }
        )
        self.assertEqual(len(testbeds[0].muxes), 1)


class TestRunnerOwnedKeys(SdkTestCase):
    """The binding file is shared with the Lab Agent, so keys parsing leaves
    alone must survive it instead of being dropped."""

    def test_unknown_keys_are_preserved_for_the_runner(self):
        testbeds = binding.parse_binding(
            {
                "testbed": [
                    {
                        "id": "tb_01",
                        "platform": "p",
                        "jlink": {"serial": "59605049", "speed": 4000},
                        "flash": {"method": "jlink"},
                    }
                ]
            }
        )
        testbed = testbeds[0]
        self.assertEqual(testbed.runner_option("flash"), {"method": "jlink"})
        self.assertEqual(testbed.raw["jlink"]["serial"], "59605049")

    def test_an_absent_runner_option_yields_the_default(self):
        testbeds = binding.parse_binding(MINIMAL)
        self.assertIsNone(testbeds[0].runner_option("jlink"))
        self.assertEqual(testbeds[0].runner_option("flash", {}), {})

    def test_interpreted_keys_are_still_in_raw_so_the_runner_sees_one_view(self):
        testbeds = binding.parse_binding(MINIMAL)
        self.assertEqual(testbeds[0].raw["console"]["port"], "COM13")

    def test_a_connection_keeps_the_keys_the_agent_needs(self):
        # An instrument's console lives on its connection, next to the fixture
        # name. Parsing only fixture/pinmap/mux would drop it silently, and the
        # agent would then report "no console configured" for a binding that
        # plainly has one.
        testbeds = binding.parse_binding(
            {
                "testbed": [
                    {
                        "id": "tb_01",
                        "platform": "sf32lb52-lcd_n16r8",
                        "connections": [
                            {
                                "fixture": "ble_peer",
                                "console": {"port": "COM99", "baud": 1000000},
                            }
                        ],
                    }
                ]
            }
        )
        connection = testbeds[0].connections[0]
        self.assertEqual(connection.fixture.name, "ble_peer")
        self.assertEqual(connection.options["console"]["port"], "COM99")
        self.assertEqual(connection.options["console"]["baud"], 1000000)


class TestPairs(SdkTestCase):
    """The ``pairs:`` block: boards wired to each other, declared by the lab."""

    PAIRED = {
        "testbed": [
            {"id": "tb_a", "platform": "board_a", "runner": "local"},
            {"id": "tb_b", "platform": "board_b", "runner": "local"},
            {"id": "tb_c", "platform": "board_a", "runner": "local"},
        ],
        "pairs": [
            {
                "id": "pair_ab",
                "members": ["tb_a", "tb_b"],
                "link": {"bus": "i2c", "signals": ["SCL: PA41", "SDA: PA42"]},
            }
        ],
    }

    def parse(self, document=None):
        document = document if document is not None else self.PAIRED
        testbeds = binding.parse_binding(document)
        return binding.parse_pairs(document, testbeds, source="b.yaml")

    def test_a_pair_is_parsed_with_its_link_verbatim(self):
        pairs = self.parse()
        self.assertEqual([pair.id for pair in pairs], ["pair_ab"])
        self.assertEqual(pairs[0].members, ["tb_a", "tb_b"])
        self.assertEqual(
            pairs[0].link, {"bus": "i2c", "signals": ["SCL: PA41", "SDA: PA42"]}
        )

    def test_a_binding_without_pairs_has_none(self):
        document = {"testbed": [{"id": "tb", "platform": "p"}]}
        self.assertEqual(binding.parse_pairs(document, binding.parse_binding(document)), [])

    def test_a_bare_list_has_no_pairs(self):
        testbeds = binding.parse_binding([{"id": "tb", "platform": "p"}])
        self.assertEqual(binding.parse_pairs([{"id": "tb", "platform": "p"}], testbeds), [])

    def test_pairs_must_be_a_list(self):
        document = dict(self.PAIRED, pairs={"id": "x"})
        with self.assertRaises(BindingError):
            self.parse(document)

    def test_an_unknown_member_lists_what_exists(self):
        document = dict(self.PAIRED)
        document["pairs"] = [{"id": "p", "members": ["tb_a", "tb_x"]}]
        with self.assertRaises(BindingError) as caught:
            self.parse(document)
        message = str(caught.exception)
        self.assertIn("tb_x", message)
        self.assertIn("tb_a", message)  # says what the file does declare

    def test_a_pair_has_exactly_two_members(self):
        for members in (["tb_a"], ["tb_a", "tb_b", "tb_c"]):
            with self.subTest(members=members):
                document = dict(self.PAIRED)
                document["pairs"] = [{"id": "p", "members": members}]
                with self.assertRaises(BindingError) as caught:
                    self.parse(document)
                self.assertIn("exactly two", str(caught.exception))

    def test_a_board_cannot_be_paired_with_itself(self):
        document = dict(self.PAIRED)
        document["pairs"] = [{"id": "p", "members": ["tb_a", "tb_a"]}]
        with self.assertRaises(BindingError) as caught:
            self.parse(document)
        self.assertIn("twice", str(caught.exception))

    def test_a_board_cannot_belong_to_two_pairs(self):
        document = dict(self.PAIRED)
        document["pairs"] = [
            {"id": "p1", "members": ["tb_a", "tb_b"]},
            {"id": "p2", "members": ["tb_a", "tb_c"]},
        ]
        with self.assertRaises(BindingError) as caught:
            self.parse(document)
        message = str(caught.exception)
        self.assertIn("tb_a", message)
        self.assertIn("p1", message)

    def test_members_have_to_share_a_runner(self):
        document = {
            "testbed": [
                {"id": "tb_a", "platform": "board_a", "runner": "local"},
                {"id": "tb_b", "platform": "board_b", "runner": "lab2"},
            ],
            "pairs": [{"id": "p", "members": ["tb_a", "tb_b"]}],
        }
        with self.assertRaises(BindingError) as caught:
            self.parse(document)
        message = str(caught.exception)
        self.assertIn("lab2", message)
        self.assertIn("local", message)

    def test_duplicate_pair_ids_are_rejected(self):
        document = dict(self.PAIRED)
        document["pairs"] = [
            {"id": "p", "members": ["tb_a", "tb_b"]},
            {"id": "p", "members": ["tb_c", "tb_b"]},
        ]
        with self.assertRaises(BindingError) as caught:
            self.parse(document)
        self.assertIn("duplicate pair id", str(caught.exception))

    def test_a_pair_id_must_not_reuse_a_testbed_id(self):
        # `/release {group}` would otherwise be ambiguous between one board and
        # one group, and releasing the wrong one loses somebody's bench.
        document = dict(self.PAIRED)
        document["pairs"] = [{"id": "tb_a", "members": ["tb_b", "tb_c"]}]
        with self.assertRaises(BindingError) as caught:
            self.parse(document)
        message = str(caught.exception)
        self.assertIn("tb_a", message)
        self.assertIn("distinct", message)


if __name__ == "__main__":
    unittest.main()
