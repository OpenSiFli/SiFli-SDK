#!/usr/bin/env python
#
# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
#
# SPDX-License-Identifier: Apache-2.0
"""Tests for ``sdk.py debug`` (phase 1, local direct connect).

Everything here runs against fake serial ports and a fake J-Link transport: no
test may touch a real COM port or probe, because another session may hold the
bench. What is pinned is the command construction -- the part that decides what
the hardware is asked to do.
"""

from __future__ import annotations

import json
import os
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from click.testing import CliRunner

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))

from sdk_py_actions import debug_ext  # noqa: E402
from sdk_py_actions.cli.context import SdkConfig  # noqa: E402
from sdk_py_actions.cli.registry import CommandRegistry  # noqa: E402
from sdk_py_actions.debug import binding as debug_binding  # noqa: E402
from sdk_py_actions.debug import console as debug_console  # noqa: E402
from sdk_py_actions.debug import ports as debug_ports  # noqa: E402
from sdk_py_actions.debug import probe as debug_probe  # noqa: E402
from sdk_py_actions.debug import transport as debug_transport  # noqa: E402
from sdk_py_actions.debug.errors import DebugError  # noqa: E402
from sdk_py_actions.debug.ports import OpenCheck  # noqa: E402
from sdk_py_actions.debug.ports import PortInfo  # noqa: E402
from sdk_py_actions.errors import UsageError  # noqa: E402
from sdk_test.errors import BindingError  # noqa: E402


def make_sdk_ctx() -> mock.Mock:
    return mock.Mock(config=SdkConfig(), runner=mock.Mock(), env={})


def build_cli() -> object:
    registry = CommandRegistry(api_version=2)
    debug_ext.register(registry)
    return registry.build_click(lambda: None, "sdk")


class ManualClock:
    """A clock the fake transport advances, so delays are exact in a test."""

    def __init__(self) -> None:
        self.now = 0.0

    def __call__(self) -> float:
        return self.now

    def advance(self, seconds: float) -> None:
        self.now += seconds


class FakeSerial:
    """Just enough of :class:`SerialTransport` for the CLI layer."""

    def __init__(self, port, baud=1000000, dtr=None, rts=None, clock=None):
        self.port = port
        self.baud = baud
        self.dtr = dtr
        self.rts = rts
        self.clock = clock
        self.chunks: list = []
        self.sent: list = []
        self.opened = False
        self.closed = False
        self.fail_open: Exception | None = None
        self.fail_read: Exception | None = None
        self.read_step = 0.1

    def open(self) -> None:
        if self.fail_open is not None:
            raise self.fail_open
        self.opened = True

    def close(self) -> None:
        self.closed = True

    def send_line(self, line: str) -> None:
        at = self.clock() if self.clock is not None else None
        self.sent.append((line, at))

    def read_bytes(self, timeout=None) -> bytes:
        if self.fail_read is not None:
            raise self.fail_read
        if self.clock is not None:
            self.clock.advance(self.read_step)
        if self.chunks:
            return self.chunks.pop(0)
        return b""


class FakeJLink:
    def __init__(self, device, jlink_exe, speed=4000, interface="SWD", serial=None):
        self.device = device
        self.jlink_exe = jlink_exe
        self.speed = speed
        self.interface = interface
        self.serial = serial
        self.script = None
        self.script_what = None
        self.script_file = None

    def preamble(self):
        return ["si SWD", f"speed {self.speed}", "connect"]

    def run_script(self, lines, what="script", cwd=None):
        self.script = list(lines)
        self.script_what = what
        return "probe output"

    def run_script_file(self, path):
        self.script_file = path
        return "file output"


class RegistrationTests(unittest.TestCase):
    def test_register_adds_the_debug_group_and_four_commands(self) -> None:
        registry = CommandRegistry(api_version=2)

        debug_ext.register(registry)

        self.assertIn("debug", registry._groups)
        self.assertIn("debug/ports", registry._commands)
        self.assertIn("debug/console", registry._commands)
        self.assertIn("debug/probe", registry._commands)
        self.assertIn("debug/binding", registry._commands)


class PortsTests(unittest.TestCase):
    def test_describe_ports_maps_the_transport_listing(self) -> None:
        class Entry:
            device = "COM7"
            description = "USB-Enhanced-SERIAL-A CH342 (COM7)"
            hwid = "USB VID:PID=1A86:55D2"

        ports = debug_ports.describe_ports(port_source=lambda: [Entry()])

        self.assertEqual(1, len(ports))
        self.assertEqual("COM7", ports[0].device)
        self.assertIn("CH342", ports[0].description)
        self.assertIn("1A86:55D2", ports[0].hwid)

    def test_open_check_reports_a_busy_port_and_keeps_going(self) -> None:
        attempts = []

        def factory(device, baud=1000000):
            attempts.append(device)
            transport = FakeSerial(device, baud=baud)
            if device == "COM6":
                transport.fail_open = OSError("Access is denied")
            return transport

        results = debug_ports.check_ports_open(
            ["COM6", "COM7", "COM9"], baud=1000000, transport_factory=factory
        )

        self.assertEqual(["COM6", "COM7", "COM9"], attempts)
        self.assertFalse(results[0].ok)
        self.assertIn("Access is denied", results[0].error)
        self.assertTrue(results[1].ok)
        self.assertTrue(results[2].ok)


class ConsoleTests(unittest.TestCase):
    def test_send_schedule_keeps_order_and_delay(self) -> None:
        schedule = debug_console.build_send_schedule(["first", "second"], 0.5)

        self.assertEqual(
            [("first", 0.5), ("second", 0.5)],
            [(step.text, step.delay) for step in schedule],
        )

    def test_negative_delay_is_a_usage_error(self) -> None:
        with self.assertRaises(UsageError):
            debug_console.build_send_schedule(["x"], -1)

    def test_raw_with_timestamp_is_rejected(self) -> None:
        with self.assertRaises(UsageError):
            debug_console.run_console(
                "COM7",
                seconds=1,
                raw=True,
                timestamp=True,
                transport_factory=lambda *a, **k: FakeSerial("COM7"),
            )

    def capture(self, serial: FakeSerial, clock: ManualClock, **kwargs):
        text = []
        raw = []
        serial.chunks = kwargs.pop("chunks", [])
        debug_console.run_console(
            "COM7",
            seconds=kwargs.pop("seconds", 1.0),
            transport_factory=lambda *a, **k: serial,
            write_text=text.append,
            write_raw=raw.append,
            clock=clock,
            **kwargs,
        )
        return "".join(text), raw, serial

    def test_sends_happen_in_order_with_the_configured_delay(self) -> None:
        clock = ManualClock()
        serial = FakeSerial("COM7", clock=clock)

        self.capture(
            serial,
            clock,
            seconds=3.0,
            sends=["a", "b", "c"],
            delay=1.0,
        )

        self.assertEqual(["a", "b", "c"], [text for text, _ in serial.sent])
        sent_at = [at for _, at in serial.sent]
        # The capture loop polls in read-sized steps, so a send lands at the
        # first poll after its delay, never before it.
        self.assertGreaterEqual(sent_at[1], 1.0)
        self.assertGreaterEqual(sent_at[2], 2.0)
        self.assertLess(sent_at[1] - sent_at[0], 1.2)
        self.assertLess(sent_at[2] - sent_at[1], 1.2)
        self.assertTrue(serial.opened)
        self.assertTrue(serial.closed)

    def test_dtr_and_rts_reach_the_transport_only_when_given(self) -> None:
        seen = {}
        clock = ManualClock()

        def factory(port, baud=1000000, dtr=None, rts=None):
            seen.update(dtr=dtr, rts=rts)
            return FakeSerial(port, baud=baud, dtr=dtr, rts=rts, clock=clock)

        debug_console.run_console(
            "COM7",
            seconds=0.1,
            dtr=False,
            rts=True,
            transport_factory=factory,
            write_text=lambda text: None,
            clock=clock,
        )
        self.assertEqual({"dtr": False, "rts": True}, seen)

        debug_console.run_console(
            "COM7",
            seconds=0.1,
            transport_factory=factory,
            write_text=lambda text: None,
            clock=clock,
        )
        self.assertEqual({"dtr": None, "rts": None}, seen)

    def test_text_output_replaces_invalid_utf8_and_flushes_the_last_line(self) -> None:
        clock = ManualClock()
        serial = FakeSerial("COM7", clock=clock)

        text, raw, _ = self.capture(
            serial,
            clock,
            seconds=1.0,
            chunks=[b"hello\r\n", b"\xff", b"\n", b"tail"],
        )

        self.assertEqual(["hello", "\ufffd", "tail"], text.splitlines())
        self.assertEqual([], raw)

    def test_timestamps_are_relative_to_the_capture_start(self) -> None:
        clock = ManualClock()
        serial = FakeSerial("COM7", clock=clock)

        text, _, _ = self.capture(
            serial,
            clock,
            seconds=1.0,
            timestamp=True,
            chunks=[b"line\n"],
        )

        self.assertRegex(text, r"^\[\s*[\d. ]+\] line\n$")

    def test_raw_mode_writes_bytes_untouched(self) -> None:
        clock = ManualClock()
        serial = FakeSerial("COM7", clock=clock)

        text, raw, _ = self.capture(
            serial,
            clock,
            seconds=1.0,
            raw=True,
            chunks=[b"\x00\xff\n"],
        )

        self.assertEqual("", text)
        self.assertEqual([b"\x00\xff\n"], raw)

    def test_out_file_receives_what_the_console_showed(self) -> None:
        clock = ManualClock()
        serial = FakeSerial("COM7", clock=clock)

        with tempfile.TemporaryDirectory() as temp_dir:
            out = os.path.join(temp_dir, "console.log")
            text, _, _ = self.capture(
                serial, clock, seconds=1.0, out=out, chunks=[b"hello\n"]
            )
            with open(out, "r", encoding="utf-8") as handle:
                self.assertEqual(text, handle.read())

    def test_a_bad_out_path_fails_and_closes_the_port(self) -> None:
        clock = ManualClock()
        serial = FakeSerial("COM7", clock=clock)

        with tempfile.TemporaryDirectory() as temp_dir:
            with self.assertRaises(DebugError) as caught:
                debug_console.run_console(
                    "COM7",
                    seconds=1.0,
                    out=temp_dir,
                    transport_factory=lambda *a, **k: serial,
                    write_text=lambda text: None,
                    clock=clock,
                )

        self.assertIn(temp_dir, str(caught.exception))
        self.assertTrue(serial.opened)
        self.assertTrue(serial.closed)

    def test_an_out_file_that_fails_to_close_is_a_debug_error(self) -> None:
        clock = ManualClock()
        serial = FakeSerial("COM7", clock=clock)

        class FailingSink:
            def __init__(self) -> None:
                self.closed = False

            def write(self, _data) -> None:
                pass

            def close(self) -> None:
                self.closed = True
                raise OSError("No space left on device")

        sink = FailingSink()
        with mock.patch.object(debug_console, "open", return_value=sink, create=True):
            with self.assertRaises(DebugError) as caught:
                debug_console.run_console(
                    "COM7",
                    seconds=1.0,
                    out="console.log",
                    transport_factory=lambda *a, **k: serial,
                    write_text=lambda text: None,
                    clock=clock,
                )

        self.assertIn("console.log", str(caught.exception))
        self.assertIn("No space left on device", str(caught.exception))
        self.assertTrue(sink.closed)
        self.assertTrue(serial.closed)

    def test_a_blocking_send_does_not_type_the_rest_past_the_deadline(self) -> None:
        clock = ManualClock()

        class SlowSerial(FakeSerial):
            def send_line(self, line: str) -> None:
                # A real write can block for seconds; model it crossing the
                # deadline mid-schedule.
                clock.advance(0.6)
                self.sent.append((line, clock()))

        serial = SlowSerial("COM7", clock=clock)

        with self.assertRaises(DebugError) as caught:
            debug_console.run_console(
                "COM7",
                seconds=0.5,
                sends=["first", "second", "third"],
                delay=0.0,
                transport_factory=lambda *a, **k: serial,
                write_text=lambda text: None,
                clock=clock,
            )

        self.assertEqual(["first"], [text for text, _ in serial.sent])
        self.assertIn("2 --send line(s)", str(caught.exception))

    def test_a_capture_failure_is_not_replaced_by_a_close_failure(self) -> None:
        clock = ManualClock()
        serial = FakeSerial("COM7", clock=clock)
        serial.fail_read = OSError("device disconnected")

        class FailingSink:
            def write(self, _data) -> None:
                pass

            def close(self) -> None:
                raise OSError("No space left on device")

        with mock.patch.object(
            debug_console, "open", return_value=FailingSink(), create=True
        ):
            with self.assertRaises(DebugError) as caught:
                debug_console.run_console(
                    "COM7",
                    seconds=1.0,
                    out="console.log",
                    transport_factory=lambda *a, **k: serial,
                    write_text=lambda text: None,
                    clock=clock,
                )

        # The read error is the one that explains the run; the close failure is
        # a consequence and must not mask it.
        self.assertIn("device disconnected", str(caught.exception))
        self.assertNotIn("No space left", str(caught.exception))

    def test_the_default_text_writer_flushes_each_line_to_stdout(self) -> None:
        clock = ManualClock()
        serial = FakeSerial("COM7", clock=clock)
        serial.chunks = [b"hello\n"]

        stream = mock.Mock()
        stream.buffer = None
        with mock.patch.object(debug_console.sys, "stdout", stream):
            debug_console.run_console(
                "COM7",
                seconds=1.0,
                transport_factory=lambda *a, **k: serial,
                clock=clock,
            )

        # A pipe (tee, a log collector) only sees the line if it was flushed.
        stream.write.assert_any_call("hello\n")
        stream.flush.assert_called()

    def test_no_send_reaches_the_target_after_the_deadline(self) -> None:
        clock = ManualClock()
        serial = FakeSerial("COM7", clock=clock)

        # The second send is due at 0.45 s, but the loop is inside a read from
        # 0.4 s to 0.5 s -- exactly the deadline. Scheduling before the deadline
        # check used to type it into the target anyway.
        with self.assertRaises(DebugError) as caught:
            debug_console.run_console(
                "COM7",
                seconds=0.5,
                sends=["first", "second"],
                delay=0.45,
                transport_factory=lambda *a, **k: serial,
                write_text=lambda text: None,
                clock=clock,
            )

        self.assertIn("1 --send line(s)", str(caught.exception))
        self.assertEqual(["first"], [text for text, _ in serial.sent])
        self.assertGreaterEqual(clock.now, 0.5)

    def test_unsent_sends_after_the_deadline_are_an_error(self) -> None:
        clock = ManualClock()
        serial = FakeSerial("COM7", clock=clock)

        with self.assertRaises(DebugError) as caught:
            debug_console.run_console(
                "COM7",
                seconds=0.5,
                sends=["a", "b", "c"],
                delay=1.0,
                transport_factory=lambda *a, **k: serial,
                write_text=lambda text: None,
                clock=clock,
            )

        self.assertIn("2 --send line(s)", str(caught.exception))
        self.assertEqual(["a"], [text for text, _ in serial.sent])
        self.assertTrue(serial.closed)

    def test_a_port_that_cannot_open_is_a_debug_error_naming_port_and_baud(self) -> None:
        serial = FakeSerial("COM7")
        serial.fail_open = OSError("Access is denied")

        with self.assertRaises(DebugError) as caught:
            debug_console.run_console(
                "COM7",
                baud=921600,
                seconds=1.0,
                transport_factory=lambda *a, **k: serial,
                write_text=lambda text: None,
                clock=ManualClock(),
            )

        message = str(caught.exception)
        self.assertIn("COM7", message)
        self.assertIn("921600", message)
        self.assertIn("Access is denied", message)


class ProbeTests(unittest.TestCase):
    def test_read_spec_is_address_and_byte_length(self) -> None:
        self.assertEqual((0x20000000, 16), debug_probe.parse_read_spec("0x20000000:16"))
        self.assertEqual((0x1000, 3), debug_probe.parse_read_spec("0x1000:3"))

    def test_read_spec_is_decimal_unless_0x_is_given(self) -> None:
        # `int(text, 0)` is what makes "100" decimal and "0x100" hexadecimal;
        # pin it so a future parser change cannot silently reinterpret an
        # address and read the wrong register.
        self.assertEqual((100, 4), debug_probe.parse_read_spec("100:4"))
        self.assertEqual((256, 4), debug_probe.parse_read_spec("0x100:4"))

    def test_bad_read_specs_are_usage_errors(self) -> None:
        for spec in ("0x20000000", "abc:4", "0x10:0", "-4:8"):
            with self.subTest(spec=spec):
                with self.assertRaises(UsageError):
                    debug_probe.parse_read_spec(spec)

    def test_a_read_length_that_would_overrun_the_address_space_is_rejected(self) -> None:
        # mem32 takes a word count; an unbounded LEN becomes an enormous one and
        # the probe spends minutes reading, or faults, on a typo.
        for spec in (
            "0x20000000:0x10000001",
            "0xFFFFFFFF:8",
            "0x20000000:4294967296",
            "0xFFFFFFFE:2",
        ):
            with self.subTest(spec=spec):
                with self.assertRaises(UsageError) as caught:
                    debug_probe.parse_read_spec(spec)
                self.assertIn("--read", str(caught.exception))

    def test_a_read_at_the_top_of_the_read_limit_is_accepted(self) -> None:
        # Exactly 1 MiB, and a range that ends exactly at 0x100000000, are both
        # inside the space; the bound must not reject its own edge.
        self.assertEqual((0x20000000, 1 << 20), debug_probe.parse_read_spec("0x20000000:0x100000"))
        self.assertEqual(
            (0xFFFFFFFC, 4), debug_probe.parse_read_spec("0xFFFFFFFC:4")
        )

    def test_reads_become_mem32_word_counts(self) -> None:
        commands = debug_probe.build_probe_commands(reads=["0x20000000:8"])

        self.assertEqual(["mem32 0x20000000 2"], commands)

    def test_a_byte_length_is_rounded_up_to_words(self) -> None:
        commands = debug_probe.build_probe_commands(reads=["0x20000000:5"])

        self.assertEqual(["mem32 0x20000000 2"], commands)

    def test_reset_lets_the_core_run_unless_halt_was_asked_for(self) -> None:
        self.assertEqual(
            ["r", "Sleep 500", "g"], debug_probe.build_probe_commands(reset=True)
        )
        self.assertEqual(["h", "r"], debug_probe.build_probe_commands(halt=True, reset=True))

    def test_registers_and_reads_follow_a_halt(self) -> None:
        commands = debug_probe.build_probe_commands(
            halt=True, regs=True, reads=["0x20000000:4"]
        )

        self.assertEqual(["h", "regs", "mem32 0x20000000 1"], commands)

    def test_connect_runs_preamble_then_actions_then_exit(self) -> None:
        transport = {}

        def factory(**kwargs):
            transport.update(kwargs)
            transport["instance"] = FakeJLink(**kwargs)
            return transport["instance"]

        output = debug_probe.run_probe(
            "SF32LB58X",
            jlink_exe="JLink.exe",
            speed=1000,
            serial="123",
            commands=["h", "regs"],
            transport_factory=factory,
        )

        self.assertEqual("probe output", output)
        self.assertEqual("SF32LB58X", transport["device"])
        self.assertEqual("JLink.exe", transport["jlink_exe"])
        self.assertEqual(1000, transport["speed"])
        self.assertEqual("123", transport["serial"])
        self.assertEqual(
            ["si SWD", "speed 1000", "connect", "h", "regs", "exit"],
            transport["instance"].script,
        )

    def test_a_script_file_is_run_verbatim_without_a_generated_preamble(self) -> None:
        created = []

        def factory(**kwargs):
            created.append(FakeJLink(**kwargs))
            return created[-1]

        debug_probe.run_probe(
            "SF32LB58X",
            jlink_exe="JLink.exe",
            script_path="C:\\lab\\inspect.jlink",
            transport_factory=factory,
        )

        self.assertEqual("C:\\lab\\inspect.jlink", created[0].script_file)
        self.assertIsNone(created[0].script)


class BindingTests(unittest.TestCase):
    BINDING = """\
testbed:
  - id: bench_01
    platform: sf32lb58-lcd_n16r32n1_qspi
    console:
      port: COM6
      baud: 1000000
    consoles:
      - name: lcpu
        port: COM7
        baud: 1000000
"""

    def write_binding(self, directory: str, text: str) -> str:
        path = os.path.join(directory, "binding.yaml")
        with open(path, "w", encoding="utf-8") as handle:
            handle.write(text)
        return path

    def test_consoles_list_the_main_console_first_then_named_ones(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            path = self.write_binding(temp_dir, self.BINDING)
            testbeds = debug_binding.load_testbeds(path)

        refs = debug_binding.consoles_of(testbeds[0])
        self.assertEqual(["dut", "lcpu"], [ref.name for ref in refs])
        self.assertEqual(["COM6", "COM7"], [ref.port for ref in refs])
        self.assertTrue(all(ref.literal for ref in refs))

    def test_a_console_without_a_port_is_a_binding_error(self) -> None:
        text = "testbed:\n  - id: bench_01\n    platform: p\n    console: {}\n"
        with tempfile.TemporaryDirectory() as temp_dir:
            path = self.write_binding(temp_dir, text)
            with self.assertRaises(BindingError) as caught:
                debug_binding.load_testbeds(path)

        self.assertIn("port", str(caught.exception))

    def test_a_descriptor_port_is_reported_not_resolved(self) -> None:
        text = (
            "testbed:\n"
            "  - id: bench_01\n"
            "    platform: p\n"
            "    console:\n"
            "      port: DUT-SERIAL\n"
        )
        with tempfile.TemporaryDirectory() as temp_dir:
            path = self.write_binding(temp_dir, text)
            testbeds = debug_binding.load_testbeds(path)

        report = debug_binding.binding_report(path, testbeds)

        self.assertFalse(report["ok"])
        self.assertIn("phase 1", report["errors"][0])
        self.assertIn("DUT-SERIAL", report["errors"][0])

    def test_a_non_utf8_file_is_a_binding_error(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            path = os.path.join(temp_dir, "utf16.yaml")
            with open(path, "wb") as handle:
                handle.write("testbed: []\n".encode("utf-16"))
            with self.assertRaises(BindingError) as caught:
                debug_binding.load_testbeds(path)

        self.assertIn("UTF-8", str(caught.exception))

    def test_a_non_binding_yaml_fails_the_command_with_exit_2(self) -> None:
        text = "build:\n  chip: sf32lb52x\n  board: sf32lb58-lcd_n16r32n1_qspi\n"
        with tempfile.TemporaryDirectory() as temp_dir:
            path = self.write_binding(temp_dir, text)
            result = CliRunner().invoke(
                build_cli(),
                ["debug", "binding", "--file", path],
                obj={"sdk_context": make_sdk_ctx()},
            )

        self.assertIsInstance(result.exception, DebugError)
        self.assertEqual(2, result.exception.exit_code)
        self.assertIn("testbed", str(result.exception))

    def test_open_check_marks_each_console_and_reports_failures(self) -> None:
        def factory(device, baud=1000000):
            transport = FakeSerial(device, baud=baud)
            if device == "COM7":
                transport.fail_open = OSError("Access is denied")
            return transport

        with tempfile.TemporaryDirectory() as temp_dir:
            path = self.write_binding(temp_dir, self.BINDING)
            testbeds = debug_binding.load_testbeds(path)
            report = debug_binding.binding_report(
                path, testbeds, open_ports=True, transport_factory=factory
            )

        consoles = report["testbeds"][0]["consoles"]
        self.assertIs(True, consoles[0]["opened"])
        self.assertIs(False, consoles[1]["opened"])
        self.assertFalse(report["ok"])
        self.assertIn("Access is denied", report["errors"][0])

    def test_binding_command_emits_json_for_a_literal_binding(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            path = self.write_binding(temp_dir, self.BINDING)
            result = CliRunner().invoke(
                build_cli(),
                ["debug", "binding", "--file", path, "--json"],
                obj={"sdk_context": make_sdk_ctx()},
            )

        self.assertEqual(0, result.exit_code, result.output)
        report = json.loads(result.output)
        self.assertTrue(report["ok"])
        consoles = report["testbeds"][0]["consoles"]
        self.assertEqual(["dut", "lcpu"], [entry["name"] for entry in consoles])
        self.assertEqual(["COM6", "COM7"], [entry["port"] for entry in consoles])

    def test_binding_command_fails_when_a_port_is_not_literal(self) -> None:
        text = (
            "testbed:\n"
            "  - id: bench_01\n"
            "    platform: p\n"
            "    console:\n"
            "      port: DUT-SERIAL\n"
        )
        with tempfile.TemporaryDirectory() as temp_dir:
            path = self.write_binding(temp_dir, text)
            result = CliRunner().invoke(
                build_cli(),
                ["debug", "binding", "--file", path],
                obj={"sdk_context": make_sdk_ctx()},
            )

        self.assertNotEqual(0, result.exit_code)
        self.assertIsInstance(result.exception, DebugError)
        self.assertIn("phase 1", result.output)


class CliTests(unittest.TestCase):
    def test_ports_json_uses_stable_field_names(self) -> None:
        entries = [debug_ports.PortInfo("COM7", "CH342 A", "VID:PID=1A86:55D2")]

        with mock.patch.object(debug_ext, "describe_ports", return_value=entries):
            result = CliRunner().invoke(
                build_cli(),
                ["debug", "ports", "--json"],
                obj={"sdk_context": make_sdk_ctx()},
            )

        self.assertEqual(0, result.exit_code, result.output)
        payload = json.loads(result.output)
        self.assertEqual(
            ["device", "description", "hwid", "open", "error"],
            list(payload["ports"][0].keys()),
        )

    def test_ports_open_check_merges_results_and_fails_with_a_busy_port(self) -> None:
        entries = [
            PortInfo("COM6", "CH342 B", "VID:PID=1A86:55D2"),
            PortInfo("COM7", "CH342 A", "VID:PID=1A86:55D2"),
        ]
        checks = [
            OpenCheck("COM6", True),
            OpenCheck("COM7", False, "Access is denied"),
        ]

        with mock.patch.object(
            debug_ext, "describe_ports", return_value=entries
        ), mock.patch.object(
            debug_ext, "check_ports_open", return_value=checks
        ) as check_ports_open:
            result = CliRunner().invoke(
                build_cli(),
                ["debug", "ports", "--open-check", "--json"],
                obj={"sdk_context": make_sdk_ctx()},
            )

        check_ports_open.assert_called_once_with(["COM6", "COM7"], baud=1000000)
        self.assertIsInstance(result.exception, DebugError)
        self.assertEqual(2, result.exception.exit_code)
        # The report is printed before the failure, so --json stays parseable.
        payload = json.loads(result.output)
        self.assertIs(True, payload["ports"][0]["open"])
        self.assertIs(False, payload["ports"][1]["open"])
        self.assertEqual("Access is denied", payload["ports"][1]["error"])

    def test_ports_open_check_all_ok_exits_0(self) -> None:
        entries = [PortInfo("COM7", "CH342 A", "VID:PID=1A86:55D2")]

        with mock.patch.object(
            debug_ext, "describe_ports", return_value=entries
        ), mock.patch.object(
            debug_ext, "check_ports_open", return_value=[OpenCheck("COM7", True)]
        ):
            result = CliRunner().invoke(
                build_cli(),
                ["debug", "ports", "--open-check", "--json"],
                obj={"sdk_context": make_sdk_ctx()},
            )

        self.assertEqual(0, result.exit_code, result.output)

    def test_a_device_listed_twice_is_checked_once_and_each_row_shows_its_result(self) -> None:
        # pyserial may return one device twice (two descriptions, two
        # interfaces); checking it twice would make the second answer overwrite
        # the first in the map the rows read.
        entries = [
            PortInfo("COM7", "CH342 A", "VID:PID=1A86:55D2"),
            PortInfo("COM7", "CH342 B", "VID:PID=1A86:55D2"),
        ]

        with mock.patch.object(
            debug_ext, "describe_ports", return_value=entries
        ), mock.patch.object(
            debug_ext,
            "check_ports_open",
            return_value=[OpenCheck("COM7", False, "Access is denied")],
        ) as check_ports_open:
            result = CliRunner().invoke(
                build_cli(),
                ["debug", "ports", "--open-check", "--json"],
                obj={"sdk_context": make_sdk_ctx()},
            )

        check_ports_open.assert_called_once_with(["COM7"], baud=1000000)
        payload = json.loads(result.output)
        self.assertEqual(["COM7", "COM7"], [row["device"] for row in payload["ports"]])
        self.assertEqual(
            ["Access is denied", "Access is denied"],
            [row["error"] for row in payload["ports"]],
        )
        self.assertEqual([False, False], [row["open"] for row in payload["ports"]])
        self.assertEqual(2, result.exception.exit_code)

    def test_console_options_reach_the_capture_layer(self) -> None:
        with mock.patch.object(debug_ext, "run_console") as capture:
            result = CliRunner().invoke(
                build_cli(),
                [
                    "debug",
                    "console",
                    "COM7",
                    "--baud",
                    "921600",
                    "--seconds",
                    "5",
                    "--timestamp",
                    "--dtr",
                    "--no-rts",
                    "--send",
                    "one",
                    "--send",
                    "two",
                    "--delay",
                    "0.5",
                ],
                obj={"sdk_context": make_sdk_ctx()},
            )

        self.assertEqual(0, result.exit_code, result.output)
        kwargs = capture.call_args.kwargs
        self.assertEqual(921600, kwargs["baud"])
        self.assertEqual(5, kwargs["seconds"])
        self.assertIs(True, kwargs["timestamp"])
        self.assertIs(True, kwargs["dtr"])
        self.assertIs(False, kwargs["rts"])
        self.assertEqual(["one", "two"], kwargs["sends"])
        self.assertEqual(0.5, kwargs["delay"])

    def test_probe_list_needs_no_device_and_ignores_the_transport_factory(self) -> None:
        with mock.patch.object(
            debug_transport, "resolve_jlink", return_value="JLink.exe"
        ) as resolve, mock.patch.object(
            debug_transport, "list_emulators", return_value="probe A\n"
        ) as list_emulators:
            result = CliRunner().invoke(
                build_cli(),
                ["debug", "probe", "--list"],
                obj={"sdk_context": make_sdk_ctx()},
            )

        self.assertEqual(0, result.exit_code, result.output)
        resolve.assert_called_once_with(None)
        list_emulators.assert_called_once_with("JLink.exe")
        self.assertIn("probe A", result.output)

    def test_probe_without_an_action_is_a_usage_error(self) -> None:
        result = CliRunner().invoke(
            build_cli(),
            ["debug", "probe", "--device", "SF32LB58X"],
            obj={"sdk_context": make_sdk_ctx()},
        )

        self.assertNotEqual(0, result.exit_code)
        self.assertIsInstance(result.exception, UsageError)

    def test_probe_action_without_a_device_is_a_usage_error(self) -> None:
        result = CliRunner().invoke(
            build_cli(),
            ["debug", "probe", "--connect"],
            obj={"sdk_context": make_sdk_ctx()},
        )

        self.assertNotEqual(0, result.exit_code)
        self.assertIsInstance(result.exception, UsageError)

    def test_script_cannot_be_combined_with_generated_actions(self) -> None:
        with tempfile.NamedTemporaryFile("w", suffix=".jlink", delete=False) as handle:
            handle.write("r\n")
            script = handle.name
        try:
            result = CliRunner().invoke(
                build_cli(),
                [
                    "debug",
                    "probe",
                    "--device",
                    "SF32LB58X",
                    "--script",
                    script,
                    "--halt",
                ],
                obj={"sdk_context": make_sdk_ctx()},
            )
        finally:
            os.unlink(script)

        self.assertNotEqual(0, result.exit_code)
        self.assertIsInstance(result.exception, UsageError)

    def test_connect_cannot_be_combined_with_script(self) -> None:
        with tempfile.NamedTemporaryFile("w", suffix=".jlink", delete=False) as handle:
            handle.write("r\n")
            script = handle.name
        try:
            result = CliRunner().invoke(
                build_cli(),
                [
                    "debug",
                    "probe",
                    "--device",
                    "SF32LB58X",
                    "--connect",
                    "--script",
                    script,
                ],
                obj={"sdk_context": make_sdk_ctx()},
            )
        finally:
            os.unlink(script)

        self.assertIsInstance(result.exception, UsageError)

    def test_a_bad_read_spec_is_rejected_before_the_probe_is_looked_for(self) -> None:
        with mock.patch.object(debug_transport, "resolve_jlink") as resolve:
            result = CliRunner().invoke(
                build_cli(),
                ["debug", "probe", "--device", "SF32LB58X", "--read", "not-a-spec"],
                obj={"sdk_context": make_sdk_ctx()},
            )

        self.assertIsInstance(result.exception, UsageError)
        resolve.assert_not_called()

    def test_a_script_run_still_validates_the_speed(self) -> None:
        # --script bypasses the generated preamble, not the CLI's option checks:
        # a non-positive speed must not start a J-Link process.
        with tempfile.NamedTemporaryFile("w", suffix=".jlink", delete=False) as handle:
            handle.write("r\n")
            script = handle.name
        try:
            with mock.patch.object(debug_transport, "resolve_jlink") as resolve:
                result = CliRunner().invoke(
                    build_cli(),
                    [
                        "debug",
                        "probe",
                        "--device",
                        "SF32LB58X",
                        "--script",
                        script,
                        "--speed",
                        "0",
                    ],
                    obj={"sdk_context": make_sdk_ctx()},
                )
        finally:
            os.unlink(script)

        self.assertIsInstance(result.exception, UsageError)
        self.assertIn("--speed", str(result.exception))
        resolve.assert_not_called()


if __name__ == "__main__":
    unittest.main()
