# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Tests for ``lab.agent.config``."""

from __future__ import annotations

import unittest
from unittest import mock

from _support import CONFIG_YAML  # noqa: F401  (also fixes sys.path)
from _support import LabTestCase
from _support import serial_port_for_test

from lab.runner.binding import parse_binding
from lab.runner.model import Connection
from lab.runner.model import FixtureRef
from lab.runner.model import TestBed

from lab.agent.config import RunnerSettings
from lab.agent.config import find_jlink
from lab.agent.config import load_runner_config
from lab.agent.config import parse_runner_config
from lab.agent.config import rule_out_contradictions
from lab.agent.errors import ConfigError


class TestRunnerSettings(LabTestCase):
    def test_defaults_are_usable_without_a_runner_block(self):
        settings = RunnerSettings.from_mapping(None)
        self.assertEqual(settings.host, "127.0.0.1")
        self.assertEqual(settings.name, "local")

    def test_an_absent_block_and_an_empty_block_agree(self):
        self.assertEqual(RunnerSettings.from_mapping(None), RunnerSettings.from_mapping({}))

    def test_values_are_applied(self):
        settings = RunnerSettings.from_mapping({"name": "rack-3", "port": 9000})
        self.assertEqual((settings.name, settings.port), ("rack-3", 9000))

    def test_an_unknown_key_is_rejected_with_the_known_ones_listed(self):
        with self.assertRaises(ConfigError) as caught:
            RunnerSettings.from_mapping({"prot": 8760})
        message = str(caught.exception)
        self.assertIn("prot", message)
        self.assertIn("port", message)  # the suggestion

    def test_a_non_mapping_block_is_rejected(self):
        with self.assertRaises(ConfigError):
            RunnerSettings.from_mapping([1, 2])

    def test_port_must_be_an_integer(self):
        with self.assertRaises(ConfigError):
            RunnerSettings.from_mapping({"port": "8760"})

    def test_max_buffer_must_be_a_sane_integer(self):
        with self.assertRaises(ConfigError):
            RunnerSettings.from_mapping({"max_buffer": 10})

    def test_timings_must_be_positive(self):
        with self.assertRaises(ConfigError):
            RunnerSettings.from_mapping({"console_poll": 0})
        with self.assertRaises(ConfigError):
            RunnerSettings.from_mapping({"jlink_timeout": -1})

    def test_a_non_string_key_is_a_config_error_not_a_type_error(self):
        # `sorted()` over mixed key types raises TypeError before the
        # unknown-key report can name anything, so the caller would see a
        # traceback instead of a configuration error.
        with self.assertRaises(ConfigError) as caught:
            RunnerSettings.from_mapping({1: True, "port": 8760})
        message = str(caught.exception)
        self.assertIn("int", message)
        self.assertIn("strings", message)


class TestParseRunnerConfig(LabTestCase):
    def test_agent_block_parses_settings_and_debug_flags(self):
        text = """
        agent:
          name: bench-a
          port: 9010
          debug:
            allow_remote: true
            allow_destructive: true
        testbed:
          - id: tb_01
            platform: board_a
        """
        config = self.make_config(text)
        self.assertEqual(config.settings.name, "bench-a")
        self.assertEqual(config.settings.port, 9010)
        self.assertTrue(config.settings.debug.allow_remote)
        self.assertTrue(config.settings.debug.allow_destructive)

    def test_legacy_runner_block_remains_supported(self):
        text = """
        runner:
          name: legacy-bench
          port: 9020
          debug:
            allow_remote: true
        testbed:
          - id: tb_01
            platform: board_a
        """
        config = self.make_config(text)
        self.assertEqual(config.settings.name, "legacy-bench")
        self.assertEqual(config.settings.port, 9020)
        self.assertTrue(config.settings.debug.allow_remote)
        self.assertFalse(config.settings.debug.allow_destructive)

        bad_text = """
        runner:
          port: "9020"
        testbed:
          - id: tb_01
            platform: board_a
        """
        with self.assertRaises(ConfigError) as caught:
            self.make_config(bad_text)
        self.assertIn("runner.port", str(caught.exception))

    def test_both_agent_and_runner_blocks_are_rejected(self):
        both_set = """
        agent:
          name: new
        runner:
          name: old
        testbed:
          - id: tb_01
            platform: board_a
        """
        with self.assertRaises(ConfigError) as caught:
            self.make_config(both_set)
        self.assertIn("not both", str(caught.exception))

        one_empty = """
        agent:
        runner:
          name: old
        testbed:
          - id: tb_01
            platform: board_a
        """
        with self.assertRaises(ConfigError) as caught:
            self.make_config(one_empty)
        self.assertIn("not both", str(caught.exception))

    def test_agent_block_error_names_agent_prefix(self):
        bad_key = """
        agent:
          prot: 8760
        testbed:
          - id: tb_01
            platform: board_a
        """
        with self.assertRaises(ConfigError) as caught:
            self.make_config(bad_key)
        self.assertIn('"agent" block', str(caught.exception))

        bad_debug = """
        agent:
          debug:
            allow_remote: "yes"
        testbed:
          - id: tb_01
            platform: board_a
        """
        with self.assertRaises(ConfigError) as caught:
            self.make_config(bad_debug)
        self.assertIn("agent.debug.allow_remote", str(caught.exception))

    def test_a_full_config_parses(self):
        config = self.make_config()
        self.assertEqual(config.settings.name, "test-runner")
        self.assertEqual([tb.id for tb in config.testbeds], ["tb_01", "tb_02"])

    def test_the_runner_block_is_not_mistaken_for_a_testbed(self):
        config = self.make_config()
        self.assertEqual(len(config.testbeds), 2)

    def test_testbed_entries_keep_their_runner_owned_settings(self):
        config = self.make_config()
        first = config.by_id("tb_01")
        self.assertEqual(first.runner_option("jlink")["serial"], "59605049")
        self.assertEqual(first.runner_option("flash")["method"], "jlink")

    def test_a_non_mapping_document_is_rejected(self):
        with self.assertRaises(ConfigError):
            parse_runner_config(["not", "a", "mapping"])

    def test_duplicate_testbed_ids_are_rejected(self):
        text = """
        testbed:
          - id: same
            platform: a
          - id: same
            platform: b
        """
        with self.assertRaises(Exception) as caught:
            self.make_config(text)
        self.assertIn("duplicate", str(caught.exception).lower())

    def test_by_id_names_the_known_testbeds_when_asked_for_a_stranger(self):
        config = self.make_config()
        with self.assertRaises(ConfigError) as caught:
            config.by_id("nope")
        self.assertIn("tb_01", str(caught.exception))


class TestSerialPortResolution(LabTestCase):
    def _ports(self, *ports):
        return [
            mock.Mock(device=device, serial_number=serial, description=description)
            for device, serial, description in ports
        ]

    def test_com_ports_are_preserved_case_insensitively(self):
        with mock.patch("lab.agent.config._host_os", return_value="windows"):
            config = self.make_config(
                """
                testbed:
                  - id: tb
                    platform: board_a
                    console: {port: com5}
                """
            )
        self.assertEqual(config.by_id("tb").console.port, "com5")

    @mock.patch("serial.tools.list_ports.comports")
    def test_descriptor_resolves_dut_fixture_and_flash_ports(self, comports):
        comports.side_effect = [
            self._ports(("COM11", "DUT-SERIAL", "USB Serial")),
            self._ports(("COM13", "FLASH-SERIAL", "USB Serial")),
            self._ports(("COM12", "PEER-SERIAL", "USB Serial")),
        ]
        config = self.make_config(
            """
            testbed:
              - id: tb
                platform: board_a
                console: {port: DUT-SERIAL}
                flash: {method: sftool, port: FLASH-SERIAL}
                connections:
                  - fixture: bt_peer:ble
                    console: {port: PEER-SERIAL}
            """
        )
        testbed = config.by_id("tb")
        self.assertEqual(testbed.console.port, "COM11")
        self.assertEqual(testbed.connections[0].options["console"]["port"], "COM12")
        self.assertEqual(testbed.runner_option("flash")["port"], "COM13")
        self.assertEqual(comports.call_count, 3)

    @mock.patch("serial.tools.list_ports.comports")
    def test_descriptor_without_match_is_a_config_error(self, comports):
        comports.return_value = []
        with self.assertRaises(ConfigError) as caught:
            self.make_config(
                """
                testbed:
                  - id: tb
                    platform: board_a
                    console: {port: UNKNOWN-SERIAL}
                """
            )
        self.assertIn("no COM port found", str(caught.exception))

    @mock.patch("serial.tools.list_ports.comports")
    def test_ambiguous_descriptor_is_a_config_error(self, comports):
        comports.return_value = self._ports(
            ("COM11", "SHARED-SERIAL", "USB Serial"),
            ("COM12", "SHARED-SERIAL", "USB Serial"),
        )
        with self.assertRaises(ConfigError) as caught:
            self.make_config(
                """
                testbed:
                  - id: tb
                    platform: board_a
                    console: {port: SHARED-SERIAL}
                """
            )
        self.assertIn("multiple COM ports found", str(caught.exception))
        self.assertIn("COM11, COM12", str(caught.exception))


class TestNamedConsoles(LabTestCase):
    """``consoles:`` on a testbed reaches the agent through the shared parser."""

    NAMED_CONFIG = f"""
    testbed:
      - id: tb
        platform: board_a
        console: {{port: {serial_port_for_test(6)}}}
        consoles:
          - {{name: lcpu, port: {serial_port_for_test(7)}, baud: 921600}}
    """

    def test_the_shared_parser_carries_them_into_the_config(self):
        testbed = self.make_config(self.NAMED_CONFIG).by_id("tb")
        self.assertEqual(sorted(testbed.consoles), ["lcpu"])
        self.assertEqual(testbed.consoles["lcpu"].port, serial_port_for_test(7))
        self.assertEqual(testbed.consoles["lcpu"].baud, 921600)

    def test_consoles_is_not_treated_as_a_runner_owned_testbed_key(self):
        # The SDK-side binding parser accepts the key, and nothing on the agent
        # path may reject it as unknown. The raw view keeps it as written.
        testbed = self.make_config(self.NAMED_CONFIG).by_id("tb")
        self.assertEqual(
            testbed.raw["consoles"],
            [{"name": "lcpu", "port": serial_port_for_test(7), "baud": 921600}],
        )

    def test_a_named_console_port_may_be_a_serial_descriptor(self):
        with mock.patch("serial.tools.list_ports.comports") as comports:
            comports.side_effect = [
                self._ports(("COM11", "DUT-SERIAL", "USB Serial")),
                self._ports(("COM12", "LCPU-SERIAL", "USB Serial")),
            ]
            config = self.make_config(
                """
                testbed:
                  - id: tb
                    platform: board_a
                    console: {port: DUT-SERIAL}
                    consoles:
                      - {name: lcpu, port: LCPU-SERIAL}
                """
            )
        testbed = config.by_id("tb")
        self.assertEqual(testbed.console.port, "COM11")
        self.assertEqual(testbed.consoles["lcpu"].port, "COM12")

    def test_a_descriptor_that_lands_on_the_main_console_port_is_refused(self):
        with mock.patch("serial.tools.list_ports.comports") as comports:
            comports.side_effect = [
                self._ports(("COM11", "DUT-SERIAL", "USB Serial")),
                self._ports(("COM11", "LCPU-SERIAL", "USB Serial")),
            ]
            with self.assertRaises(ConfigError) as caught:
                self.make_config(
                    """
                    testbed:
                      - id: tb
                        platform: board_a
                        console: {port: DUT-SERIAL}
                        consoles:
                          - {name: lcpu, port: LCPU-SERIAL}
                    """
                )
        self.assertIn("both resolve to", str(caught.exception))
        self.assertIn("COM11", str(caught.exception))

    def test_two_named_consoles_that_land_on_one_port_are_refused(self):
        with mock.patch("serial.tools.list_ports.comports") as comports:
            comports.side_effect = [
                self._ports(("COM12", "LCPU-SERIAL", "USB Serial")),
                self._ports(("COM12", "ACPU-SERIAL", "USB Serial")),
            ]
            with self.assertRaises(ConfigError) as caught:
                self.make_config(
                    f"""
                    testbed:
                      - id: tb
                        platform: board_a
                        console: {{port: {serial_port_for_test(6)}}}
                        consoles:
                          - {{name: lcpu, port: LCPU-SERIAL}}
                          - {{name: acpu, port: ACPU-SERIAL}}
                    """
                )
        self.assertIn("both resolve to", str(caught.exception))
        self.assertIn("COM12", str(caught.exception))

    def test_an_unresolvable_named_console_descriptor_names_its_path(self):
        with mock.patch("serial.tools.list_ports.comports") as comports:
            comports.return_value = []
            with self.assertRaises(ConfigError) as caught:
                self.make_config(
                    f"""
                    testbed:
                      - id: tb
                        platform: board_a
                        console: {{port: {serial_port_for_test(6)}}}
                        consoles:
                          - {{name: lcpu, port: UNKNOWN-SERIAL}}
                    """
                )
        message = str(caught.exception)
        self.assertIn("tb", message)
        self.assertIn("lcpu", message)

    def _ports(self, *ports):
        return [
            mock.Mock(device=device, serial_number=serial, description=description)
            for device, serial, description in ports
        ]

    def test_check_reports_nothing_for_a_well_formed_named_console(self):
        self.assertEqual(self.make_config(self.NAMED_CONFIG).check(), [])

    def test_check_flags_a_named_console_on_the_main_console_port(self):
        # The parser already refuses this; rechecking catches a config built in
        # code, and reports it at startup rather than as a failed open.
        config = self.make_config(self.NAMED_CONFIG)
        console = config.by_id("tb").consoles["lcpu"]
        console.port = f" {serial_port_for_test(6).lower()} "
        warnings = config.check()
        self.assertTrue(
            any('"lcpu"' in warning and "same port" in warning for warning in warnings),
            warnings,
        )

    def test_check_flags_a_named_console_without_a_port(self):
        config = self.make_config(self.NAMED_CONFIG)
        config.by_id("tb").consoles["lcpu"].port = "  "
        warnings = config.check()
        self.assertTrue(
            any('"lcpu"' in warning and "no port" in warning for warning in warnings),
            warnings,
        )


class TestCheck(LabTestCase):
    def test_a_well_formed_config_reports_nothing(self):
        self.assertEqual(self.make_config().check(), [])

    def test_a_testbed_without_a_console_is_flagged(self):
        config = self.make_config(
            """
            testbed:
              - id: tb_no_console
                platform: some-board
            """
        )
        warnings = config.check()
        self.assertEqual(len(warnings), 1)
        self.assertIn("tb_no_console", warnings[0])
        self.assertIn("console", warnings[0])


class TestUsbHostConfig(LabTestCase):
    """The ``usb:`` block is validated where the config is loaded."""

    USB_CONFIG = """
    testbed:
      - id: tb_usb
        platform: board_a
        console: {port: COM8}
        connections:
          - fixture: usb_host
            usb:
              backend: null
              exclude_ports: [COM8, COM6]
              max_file_bytes: 1024
    """

    def test_a_usb_host_connection_parses(self):
        from lab.agent.usb_host.base import parse_usb_options

        with mock.patch("lab.agent.config._host_os", return_value="windows"):
            config = self.make_config(self.USB_CONFIG)
        connection = config.by_id("tb_usb").connections[0]
        self.assertEqual(connection.fixture.spec, "usb_host")
        options = parse_usb_options(connection.options["usb"])
        # YAML renders an unquoted ``null`` as Python None; it still names the
        # null backend rather than the default.
        self.assertEqual(options.backend, "null")
        self.assertEqual(options.exclude_ports, ("COM8", "COM6"))
        self.assertEqual(options.max_file_bytes, 1024)

    def test_an_unknown_option_is_refused(self):
        text = """
        testbed:
          - id: tb_usb
            platform: board_a
            connections:
              - fixture: usb_host
                usb:
                  backends: auto
        """
        with self.assertRaises(ConfigError) as caught:
            self.make_config(text)
        message = str(caught.exception)
        self.assertIn("backends", message)
        self.assertIn("backend", message)

    def test_a_usb_block_on_the_testbed_is_refused(self):
        text = """
        testbed:
          - id: tb_usb
            platform: board_a
            usb: {backend: null}
        """
        with self.assertRaises(ConfigError) as caught:
            self.make_config(text)
        message = str(caught.exception)
        self.assertIn("tb_usb", message)
        self.assertIn("connection", message)

    def test_a_usb_block_on_another_fixture_is_refused(self):
        text = """
        testbed:
          - id: tb
            platform: board_a
            connections:
              - fixture: bt_peer
                usb: {backend: auto}
        """
        with self.assertRaises(ConfigError) as caught:
            self.make_config(text)
        self.assertIn("usb_host", str(caught.exception))

    def test_a_non_windows_runner_is_warned_about_usb_host(self):
        with mock.patch("lab.agent.config._host_os", return_value="windows"):
            config = self.make_config(self.USB_CONFIG)
        with mock.patch("lab.agent.config.os.name", "posix"):
            warnings = config.check()
        self.assertTrue(
            any("usb_host" in warning and "501" in warning for warning in warnings),
            warnings,
        )

    def test_a_windows_runner_is_not_warned(self):
        with mock.patch("lab.agent.config._host_os", return_value="windows"):
            config = self.make_config(self.USB_CONFIG)
        with mock.patch("lab.agent.config.os.name", "nt"):
            warnings = config.check()
        self.assertFalse(any("usb_host" in warning for warning in warnings))


class TestLoadRunnerConfig(LabTestCase):
    def test_a_missing_file_is_reported(self):
        with self.assertRaises(ConfigError) as caught:
            load_runner_config(self.root + "/absent.yaml")
        self.assertIn("not found", str(caught.exception))

    def test_an_empty_file_is_reported(self):
        path = self.write("lab.yaml", "\n")
        with self.assertRaises(ConfigError) as caught:
            load_runner_config(path)
        self.assertIn("empty", str(caught.exception))

    def test_malformed_yaml_is_reported(self):
        path = self.write("lab.yaml", "testbed: [unclosed\n")
        with self.assertRaises(ConfigError) as caught:
            load_runner_config(path)
        self.assertIn("malformed YAML", str(caught.exception))

    def test_the_shipped_example_config_is_valid(self):
        # The example is a template users copy; it must stay loadable.
        import os

        from _support import TOOLS_DIR

        example = os.path.join(
            TOOLS_DIR, "lab", "agent", "examples", "lab.local.yaml"
        )
        with mock.patch("lab.agent.config._host_os", return_value="windows"):
            config = load_runner_config(example)
            self.assertGreaterEqual(len(config.testbeds), 1)
            self.assertEqual(config.check(), [])


class TestFindJlink(LabTestCase):
    def test_an_explicit_missing_path_is_reported(self):
        with self.assertRaises(ConfigError) as caught:
            find_jlink(self.root + "/no-such-jlink.exe")
        self.assertIn("does not exist", str(caught.exception))

    def test_an_explicit_existing_path_wins(self):
        path = self.write("tools/jlink.exe", "")
        self.assertEqual(find_jlink(path), path)


class TestContradictionCheck(LabTestCase):
    """A lab wired to a bus the board does not declare is refused.

    The two files are in hand only here: the wiring is this machine's, and
    ``features.yaml`` belongs to the board, in the SDK checkout the agent runs
    from. Refusing at load time means ``--check``, ``--list`` and startup all
    catch it, rather than a test failing to schedule later on for a reason
    nothing in the report can show.
    """

    def declare(self, platform: str, features: str) -> str:
        return self.write(
            f"customer/boards/{platform}/hcpu/features.yaml",
            f"features: {features}\n",
        )

    def a_testbed(self, platform: str, bus: str) -> TestBed:
        return TestBed(
            id="tb_01",
            platform=platform,
            connections=[Connection(FixtureRef("spi_nor_flash", bus))],
        )

    def test_a_connection_to_an_undeclared_bus_is_refused(self):
        self.declare("board_a", "[i2c0]")
        with self.assertRaises(ConfigError) as caught:
            rule_out_contradictions(
                [self.a_testbed("board_a", "spi1")], "cfg.yaml", root=self.root
            )
        message = str(caught.exception)
        self.assertIn("spi1", message)
        self.assertIn("board_a", message)

    def test_a_declared_bus_is_fine(self):
        self.declare("board_a", "[spi1, i2c0]")
        rule_out_contradictions(
            [self.a_testbed("board_a", "spi1")], "cfg.yaml", root=self.root
        )

    def test_an_empty_declaration_contradicts_a_connection(self):
        # An empty declaration is a claim -- "this board has no bus at all" --
        # and a claim can disagree. A missing file is silence, and cannot.
        self.declare("board_a", "[]")
        with self.assertRaises(ConfigError):
            rule_out_contradictions(
                [self.a_testbed("board_a", "spi1")], "cfg.yaml", root=self.root
            )

    def test_a_board_with_no_declaration_says_nothing_to_contradict(self):
        rule_out_contradictions(
            [self.a_testbed("board_a", "spi1")], "cfg.yaml", root=self.root
        )

    def test_the_config_loader_runs_the_check(self):
        # The point of the wiring: a config that is internally consistent but
        # contradicts the board is refused where the config is loaded, not later
        # when some test fails to schedule.
        self.declare("board_a", "[i2c0]")
        with self.assertRaises(ConfigError) as caught:
            parse_runner_config(
                {
                    "testbed": [
                        {
                            "id": "tb_01",
                            "platform": "board_a",
                            "connections": [{"fixture": "spi_nor_flash:spi1"}],
                        }
                    ]
                },
                source="cfg.yaml",
                sdk_root=self.root,
            )
        self.assertIn("spi1", str(caught.exception))


class TestFixtureContractAtLoad(LabTestCase):
    """A binding that carries a credential takes only its own testbed out.

    The agent must keep serving the rest of the bench: one lab entry with a
    password written into it is a mistake to report, not a reason to refuse to
    start.
    """

    BAD_AND_GOOD = f"""
    testbed:
      - id: tb_bad
        platform: board_a
        console: {{port: {serial_port_for_test(1)}}}
        connections:
          - fixture: wifi_ap:5g
            psk: leaked
      - id: tb_good
        platform: board_a
        console: {{port: {serial_port_for_test(2)}}}
        connections:
          - fixture: spi_nor_flash:spi1
    """

    def test_the_offending_testbed_is_dropped_and_the_other_stays(self):
        config = self.make_config(self.BAD_AND_GOOD)

        self.assertEqual([tb.id for tb in config.testbeds], ["tb_good"])
        self.assertEqual([item[0] for item in config.rejected], ["tb_bad"])
        reason = config.rejected[0][1][0]
        self.assertIn('"psk"', reason)
        self.assertIn("params", reason)
        # And the reason is where a startup / `--check` reader will see it.
        rendered = "\n".join(config.check())
        self.assertIn("tb_bad", rendered)
        self.assertIn("params", rendered)

    def test_an_unknown_connection_key_is_a_warning_not_a_drop(self):
        config = self.make_config(
            f"""
            testbed:
              - id: tb
                platform: board_a
                console: {{port: {serial_port_for_test(1)}}}
                connections:
                  - fixture: wifi_ap:5g
                    password: typo
            """
        )
        self.assertEqual([tb.id for tb in config.testbeds], ["tb"])
        self.assertEqual(config.rejected, [])
        self.assertEqual(len(config.contract_warnings), 1)
        self.assertIn("password", config.contract_warnings[0])

    def test_a_dropped_testbed_cannot_abort_the_lab_through_its_wiring(self):
        # tb_bad both leaks a credential and is wired to a bus board_a does not
        # declare. It is already out of service, so its contradiction must not
        # stop the agent; tb_good must still load.
        self.write(
            "customer/boards/board_a/hcpu/features.yaml",
            "features: [i2c0]\n",
        )
        self.write(
            "customer/boards/board_b/hcpu/features.yaml",
            "features: [spi1]\n",
        )

        document = {
            "testbed": [
                {
                    "id": "tb_bad",
                    "platform": "board_a",
                    "console": {"port": serial_port_for_test(1)},
                    "connections": [
                        {"fixture": "spi_nor_flash:spi1"},
                        {"fixture": "wifi_ap:5g", "psk": "leaked"},
                    ],
                },
                {
                    "id": "tb_good",
                    "platform": "board_b",
                    "console": {"port": serial_port_for_test(2)},
                    "connections": [{"fixture": "spi_nor_flash:spi1"}],
                },
            ]
        }
        # Pin the premise: on the unfiltered set the wiring check would abort.
        # If it ever stops seeing this, this test must fail rather than pass by
        # testing nothing.
        parsed = parse_binding(document, source="cfg.yaml")
        with self.assertRaises(ConfigError) as caught:
            rule_out_contradictions(parsed, "cfg.yaml", self.root)
        self.assertIn("spi1", str(caught.exception))

        config = parse_runner_config(
            document,
            source="cfg.yaml",
            sdk_root=self.root,
        )

        self.assertEqual([tb.id for tb in config.testbeds], ["tb_good"])
        self.assertEqual([item[0] for item in config.rejected], ["tb_bad"])

    def test_a_remaining_wiring_error_still_names_the_disabled_testbeds(self):
        # Two problems in one config: one testbed is dropped for a credential
        # in its binding, and another still contradicts its board. The operator
        # must see both in one start, not after two restarts.
        self.write(
            "customer/boards/board_a/hcpu/features.yaml",
            "features: [i2c0]\n",
        )
        document = {
            "testbed": [
                {
                    "id": "tb_bad",
                    "platform": "board_a",
                    "console": {"port": serial_port_for_test(1)},
                    "connections": [{"fixture": "wifi_ap:5g", "psk": "leaked"}],
                },
                {
                    "id": "tb_wired",
                    "platform": "board_a",
                    "console": {"port": serial_port_for_test(2)},
                    "connections": [{"fixture": "spi_nor_flash:spi1"}],
                },
            ]
        }

        with self.assertRaises(ConfigError) as caught:
            parse_runner_config(document, source="cfg.yaml", sdk_root=self.root)
        message = str(caught.exception)
        self.assertIn("spi1", message)
        self.assertIn("tb_bad", message)
        self.assertIn("params", message)


class TestPairsAtLoad(LabTestCase):
    """Pairs reach the manager through the config, not through a second file."""

    def document(self):
        return {
            "testbed": [
                {
                    "id": "tb_a",
                    "platform": "board_a",
                    "runner": "local",
                    "console": {"port": serial_port_for_test(1)},
                },
                {
                    "id": "tb_b",
                    "platform": "board_b",
                    "runner": "local",
                    "console": {"port": serial_port_for_test(2)},
                },
            ],
            "pairs": [
                {
                    "id": "pair_1",
                    "members": ["tb_a", "tb_b"],
                    "link": {"bus": "i2c"},
                }
            ],
        }

    def test_pairs_are_carried_into_the_runner_config(self):
        config = parse_runner_config(
            self.document(), source="cfg.yaml", sdk_root=self.root
        )
        self.assertEqual([pair.id for pair in config.pairs], ["pair_1"])
        self.assertEqual(config.pairs[0].members, ["tb_a", "tb_b"])
        self.assertEqual(config.pairs[0].link, {"bus": "i2c"})

    def test_a_pair_with_a_disabled_member_is_dropped_and_reported(self):
        # One bad connection must not take the pair down silently: the group is
        # gone, so say so at startup instead of at allocation time.
        document = self.document()
        document["testbed"][1]["connections"] = [
            {"fixture": "wifi_ap:5g", "psk": "leaked"}
        ]

        config = parse_runner_config(
            document, source="cfg.yaml", sdk_root=self.root
        )

        self.assertEqual(config.pairs, [])
        warnings = " ".join(config.contract_warnings)
        self.assertIn("pair_1", warnings)
        self.assertIn("tb_b", warnings)

    def test_a_malformed_pair_is_a_load_error(self):
        from lab.runner.errors import BindingError

        document = self.document()
        document["pairs"] = [{"id": "pair_1", "members": ["tb_a"]}]
        with self.assertRaises(BindingError):
            parse_runner_config(document, source="cfg.yaml", sdk_root=self.root)


class TestHostOsAutoDetection(LabTestCase):
    """Cross-platform serial port and J-Link commander resolution on Windows, macOS, and Linux."""

    @mock.patch("serial.tools.list_ports.comports")
    def test_macos_linux_and_url_ports_pass_through_without_descriptor_scan(
        self, comports
    ):
        from lab.agent import config as config_module

        for fake_os, port in (
            ("macos", "/dev/cu.usbmodem0000696023921"),
            ("linux", "/dev/ttyACM0"),
            ("windows", r"\\.\COM13"),
            ("linux", "rfc2217://127.0.0.1:4000"),
        ):
            with self.subTest(host_os=fake_os, port=port), mock.patch.object(
                config_module, "_host_os", return_value=fake_os
            ):
                cfg = self.make_config(
                    f"""
                    testbed:
                      - id: tb
                        platform: sf32lb58-lcd_n16r32n1_dpi
                        console:
                          port: '{port}'
                    """
                )
                self.assertEqual(cfg.by_id("tb").console.port, port)
        comports.assert_not_called()

    @mock.patch("serial.tools.list_ports.comports")
    def test_macos_descriptor_lookup_prefers_cu_callout_device(self, comports):
        from lab.agent import config as config_module

        comports.return_value = [
            mock.Mock(
                device="/dev/tty.usbmodem696023921",
                serial_number="69602392",
                description="J-Link CDC",
            ),
            mock.Mock(
                device="/dev/cu.usbmodem696023921",
                serial_number="69602392",
                description="J-Link CDC",
            ),
        ]
        with mock.patch.object(config_module, "_host_os", return_value="macos"):
            cfg = self.make_config(
                """
                testbed:
                  - id: tb
                    platform: sf32lb58-lcd_n16r32n1_dpi
                    console: {port: "69602392"}
                """
            )
        self.assertEqual(cfg.by_id("tb").console.port, "/dev/cu.usbmodem696023921")

    def test_macos_check_warns_on_blocking_dev_tty_but_accepts_dev_cu(self):
        from lab.agent import config as config_module

        with mock.patch.object(config_module, "_host_os", return_value="macos"):
            good = self.make_config(
                """
                testbed:
                  - id: tb_cu
                    platform: sf32lb58-lcd_n16r32n1_dpi
                    console: {port: /dev/cu.usbmodem0000696023921}
                """
            )
            self.assertEqual(good.check(), [])

            bad = self.make_config(
                """
                testbed:
                  - id: tb_tty
                    platform: sf32lb58-lcd_n16r32n1_dpi
                    console: {port: /dev/tty.usbmodem0000696023921}
                """
            )
            warnings = bad.check()
            self.assertEqual(len(warnings), 1, warnings)
            self.assertIn("/dev/cu.*", warnings[0])

    def test_find_jlink_auto_discovers_macos_and_linux_default_installs(self):
        from lab.agent import config as config_module

        with mock.patch.object(
            config_module, "_host_os", return_value="macos"
        ), mock.patch.object(
            config_module.shutil, "which", return_value=None
        ), mock.patch.object(
            config_module.glob,
            "glob",
            return_value=[
                "/Applications/SEGGER/JLink_V796/JLinkExe",
                "/Applications/SEGGER/JLink_V1000/JLinkExe",
            ],
        ), mock.patch.object(
            config_module.os.path,
            "isfile",
            side_effect=lambda p: p
            in (
                "/Applications/SEGGER/JLink_V796/JLinkExe",
                "/Applications/SEGGER/JLink_V1000/JLinkExe",
            ),
        ):
            self.assertEqual(
                find_jlink(), "/Applications/SEGGER/JLink_V1000/JLinkExe"
            )
        self.assertEqual(
            config_module._sort_versioned_jlink(
                ["/opt/SEGGER/JLink_V812a/JLinkExe", "/opt/SEGGER/JLink_V812b/JLinkExe"]
            )[0],
            "/opt/SEGGER/JLink_V812b/JLinkExe",
        )

        with mock.patch.object(
            config_module, "_host_os", return_value="linux"
        ), mock.patch.object(
            config_module.shutil, "which", return_value=None
        ), mock.patch.object(
            config_module.glob, "glob", return_value=[]
        ), mock.patch.object(
            config_module.os.path,
            "isfile",
            side_effect=lambda p: p == "/opt/SEGGER/JLink/JLinkExe",
        ):
            self.assertEqual(find_jlink(), "/opt/SEGGER/JLink/JLinkExe")

    def test_equivalent_device_paths_collide_across_win32_and_macos_spellings(self):
        from lab.agent import config as config_module

        with mock.patch.object(config_module, "_host_os", return_value="windows"):
            with self.assertRaises(ConfigError) as caught_win:
                self.make_config(
                    r"""
                    testbed:
                      - id: tb_win
                        platform: board_a
                        console: {port: COM13}
                        consoles:
                          - {name: lcpu, port: '\\.\COM13'}
                    """
                )
            self.assertIn("both resolve to", str(caught_win.exception))

        with mock.patch.object(config_module, "_host_os", return_value="macos"):
            with self.assertRaises(ConfigError) as caught_mac:
                self.make_config(
                    """
                    testbed:
                      - id: tb_mac
                        platform: board_a
                        console: {port: /dev/cu.usbmodem123}
                        consoles:
                          - {name: lcpu, port: /dev/tty.usbmodem123}
                    """
                )
            self.assertIn("both resolve to", str(caught_mac.exception))


if __name__ == "__main__":
    unittest.main()
