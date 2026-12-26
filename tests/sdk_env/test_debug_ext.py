#!/usr/bin/env python
#
# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
#
# SPDX-License-Identifier: Apache-2.0
"""Tests for ``sdk.py debug`` (local and remote, no hardware).

Everything here runs against fake serial ports, a fake J-Link transport and a
stub HTTP server bound to an ephemeral loopback port: no test may touch a real
COM port, a probe, or a Lab Agent on 8760. What is pinned is the command
construction -- the part that decides what hardware (or agent) is asked to do.
"""

from __future__ import annotations

import base64
import json
import os
import socket
import sys
import tempfile
import threading
import time
import unittest
from contextlib import contextmanager
from http.server import BaseHTTPRequestHandler
from http.server import ThreadingHTTPServer
from pathlib import Path
from unittest import mock

from click.testing import CliRunner

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))

from sdk_py_actions import debug_ext  # noqa: E402
from sdk_py_actions.cli.context import SdkConfig  # noqa: E402
from sdk_py_actions.cli.registry import CommandRegistry  # noqa: E402
from sdk_py_actions.debug import binding as debug_binding  # noqa: E402
from sdk_py_actions.debug import backends as debug_backends  # noqa: E402
from sdk_py_actions.debug import console as debug_console  # noqa: E402
from sdk_py_actions.debug import ports as debug_ports  # noqa: E402
from sdk_py_actions.debug import probe as debug_probe  # noqa: E402
from sdk_py_actions.debug import remote as debug_remote  # noqa: E402
from sdk_py_actions.debug import state as debug_state  # noqa: E402
from sdk_py_actions.debug import transport as debug_transport  # noqa: E402
from sdk_py_actions.debug.agent import AgentDebugClient  # noqa: E402
from sdk_py_actions.debug.agent import AgentError  # noqa: E402
from sdk_py_actions.debug.console import run_remote_console  # noqa: E402
from sdk_py_actions.debug.errors import DebugError  # noqa: E402
from sdk_py_actions.debug.ports import OpenCheck  # noqa: E402
from sdk_py_actions.debug.ports import PortInfo  # noqa: E402
from sdk_py_actions.errors import UsageError  # noqa: E402
from lab.runner.errors import BindingError  # noqa: E402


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

        with mock.patch.object(
            debug_backends.LocalDebugBackend, "list_ports", return_value=entries
        ):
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
            debug_backends.LocalDebugBackend, "list_ports", return_value=entries
        ), mock.patch.object(
            debug_backends.LocalDebugBackend, "open_check", return_value=checks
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
            debug_backends.LocalDebugBackend, "list_ports", return_value=entries
        ), mock.patch.object(
            debug_backends.LocalDebugBackend,
            "open_check",
            return_value=[OpenCheck("COM7", True)],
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
            debug_backends.LocalDebugBackend, "list_ports", return_value=entries
        ), mock.patch.object(
            debug_backends.LocalDebugBackend,
            "open_check",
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
        with mock.patch.object(
            debug_backends.LocalDebugBackend, "capture"
        ) as capture:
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


# -- remote mode -------------------------------------------------------------


class _StubHandler(BaseHTTPRequestHandler):
    """Records requests and answers from ``server.routes``."""

    protocol_version = "HTTP/1.1"

    def log_message(self, *_args):
        pass

    def do_GET(self):
        self._handle("GET")

    def do_POST(self):
        self._handle("POST")

    def _handle(self, method: str) -> None:
        length = int(self.headers.get("Content-Length") or 0)
        raw = self.rfile.read(length) if length else b""
        body = None
        if raw:
            try:
                body = json.loads(raw.decode("utf-8"))
            except ValueError:
                body = raw

        self.server.requests.append(
            {"method": method, "path": self.path, "body": body}
        )
        path = self.path.split("?", 1)[0]
        rule = self.server.routes.get((method, path))
        if rule is None:
            # The real agent's router answers an unknown route with the route
            # table; a known route answers 404 for a missing testbed/console
            # with only an error message.
            status, payload = 404, {"error": "Not found", "routes": "GET /testbeds ..."}
        elif callable(rule):
            status, payload = rule(body)
        else:
            status, payload = rule

        data = json.dumps(payload).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)


class StubAgent:
    """A loopback HTTP server standing in for a Lab Agent."""

    def __init__(self) -> None:
        self.httpd = ThreadingHTTPServer(("127.0.0.1", 0), _StubHandler)
        self.httpd.requests = []
        self.httpd.routes = {}
        self.thread = threading.Thread(
            target=lambda: self.httpd.serve_forever(poll_interval=0.05),
            daemon=True,
        )

    def __enter__(self) -> "StubAgent":
        self.thread.start()
        return self

    def __exit__(self, *_exc) -> None:
        self.httpd.shutdown()
        self.httpd.server_close()
        self.thread.join(timeout=5)

    @property
    def url(self) -> str:
        return f"http://127.0.0.1:{self.httpd.server_address[1]}"

    def route(self, method: str, path: str, payload, status: int = 200) -> None:
        self.httpd.routes[(method, path)] = (status, payload)

    def handler(self, method: str, path: str, function) -> None:
        self.httpd.routes[(method, path)] = function

    @property
    def requests(self):
        return self.httpd.requests

    def requests_to(self, method: str, path: str):
        return [
            request
            for request in self.httpd.requests
            if request["method"] == method
            and request["path"].split("?", 1)[0] == path
        ]


#: A firmware record shaped exactly like the agent's ``program`` field.
PROGRAM = {"token": "tok-current", "sha256": "c" * 64, "source": "prepare"}


def testbed_entry(**overrides):
    entry = {
        "id": "bench_01",
        "platform": "bench_platform",
        "busy": False,
        "holder": None,
        "console": {"port": "COM6", "baud": 1000000},
        "consoles": [{"name": "lcpu", "port": "COM7", "baud": 1000000}],
        "debug_lease": None,
        "program": PROGRAM,
    }
    entry.update(overrides)
    return entry


def lease_payload(holder="tester@host", ttl=1800, program=PROGRAM):
    return {
        "testbed": "bench_01",
        "holder": holder,
        "expires_at": time.time() + ttl,
        "expires_in": float(ttl),
        "program": program,
    }


def configure_agent(stub: StubAgent, testbeds=None, program=PROGRAM) -> None:
    """Install the routes every remote command needs."""
    entries = testbeds if testbeds is not None else [testbed_entry()]
    stub.route("GET", "/testbeds", {"testbeds": entries})

    def lease(body):
        return 200, lease_payload(body.get("holder"), body.get("ttl_seconds", 1800), program)

    stub.handler("POST", "/debug/lease", lease)
    stub.handler("POST", "/debug/renew", lease)
    stub.handler("POST", "/debug/release", lambda body: (200, {
        "testbed": body.get("testbed"), "holder": body.get("holder"), "released": True,
    }))
    stub.route("POST", "/debug/open-check", {
        "testbed": "bench_01",
        "consoles": [
            {"console": "dut", "port": "COM6", "ok": True},
            {"console": "lcpu", "port": "COM7", "ok": True},
        ],
    })


@contextmanager
def remote_state():
    """A temporary lease file and a fixed holder for one test."""
    with tempfile.TemporaryDirectory() as temp_dir:
        path = os.path.join(temp_dir, "debug-leases.json")
        with mock.patch.object(
            debug_state, "state_path", return_value=path
        ), mock.patch.object(
            debug_state, "holder_name", return_value="tester@host"
        ):
            yield path


def invoke(args):
    return CliRunner().invoke(
        build_cli(), args, obj={"sdk_context": make_sdk_ctx()}
    )


class LeaseStateTests(unittest.TestCase):
    def test_two_agents_can_hold_the_same_testbed_name(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            path = os.path.join(temp_dir, "state.json")
            leases = {}
            debug_state.upsert(
                leases,
                debug_state.LeaseRecord(
                    "http://a:8760/", "bench", "u@h", 123.0, {"token": "t"}
                ),
            )
            debug_state.upsert(
                leases,
                debug_state.LeaseRecord("http://b:8760", "bench", "u@h"),
            )
            debug_state.save_state(leases, path)

            loaded = debug_state.load_state(path)

        self.assertEqual(
            {"http://a:8760|bench", "http://b:8760|bench"}, set(loaded)
        )
        first = loaded["http://a:8760|bench"]
        self.assertEqual("u@h", first.holder)
        self.assertEqual(123.0, first.expires_at)
        self.assertEqual({"token": "t"}, first.expected_program)

    def test_corrupt_state_is_reported_not_silently_discarded(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            path = os.path.join(temp_dir, "state.json")
            with open(path, "w", encoding="utf-8") as handle:
                handle.write("{not json")
            with self.assertRaises(debug_state.StateError) as caught:
                debug_state.load_state(path)

        self.assertIn(path, str(caught.exception))
        self.assertIn("JSON", str(caught.exception))

    def test_an_invalid_record_is_reported_not_skipped(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            path = os.path.join(temp_dir, "state.json")
            document = {
                "version": 1,
                "leases": {
                    "http://a|good": {
                        "agent_url": "http://a",
                        "testbed": "good",
                        "holder": "u@h",
                    },
                    # Skipping this one on load would let the next save rewrite
                    # the file without it, losing that board's baseline.
                    "http://a|bad": {"agent_url": "http://a", "testbed": "bad"},
                },
            }
            with open(path, "w", encoding="utf-8") as handle:
                json.dump(document, handle)

            with self.assertRaises(debug_state.StateError) as caught:
                debug_state.load_state(path)
            self.assertIn("http://a|bad", str(caught.exception))
            self.assertIn("holder", str(caught.exception))

            # A normal save path must report the problem and leave the bad
            # record in place instead of dropping it.
            with self.assertRaises(debug_state.StateError):
                debug_state.update_lease(
                    debug_state.LeaseRecord("http://a", "new", "u@h"), path
                )
            with open(path, "r", encoding="utf-8") as handle:
                saved = json.load(handle)
            self.assertIn("http://a|bad", saved["leases"])

    def test_sequential_updates_keep_both_records(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            path = os.path.join(temp_dir, "state.json")
            debug_state.update_lease(
                debug_state.LeaseRecord("http://a", "one", "u@h"), path
            )
            debug_state.update_lease(
                debug_state.LeaseRecord("http://a", "two", "u@h"), path
            )
            loaded = debug_state.load_state(path)

        self.assertEqual(
            {"http://a|one", "http://a|two"}, set(loaded)
        )

    def test_concurrent_updates_keep_both_records(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            path = os.path.join(temp_dir, "state.json")
            barrier = threading.Barrier(2)

            def update(testbed: str) -> None:
                barrier.wait(timeout=5)
                debug_state.update_lease(
                    debug_state.LeaseRecord("http://a", testbed, "u@h"), path
                )

            threads = [
                threading.Thread(target=update, args=(name,))
                for name in ("one", "two")
            ]
            for thread in threads:
                thread.start()
            for thread in threads:
                thread.join(timeout=10)
            loaded = debug_state.load_state(path)

        self.assertEqual(
            {"http://a|one", "http://a|two"}, set(loaded)
        )

    def test_discard_lease_preserves_the_other_record(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            path = os.path.join(temp_dir, "state.json")
            debug_state.update_lease(
                debug_state.LeaseRecord("http://a", "one", "u@h"), path
            )
            debug_state.update_lease(
                debug_state.LeaseRecord("http://a", "two", "u@h"), path
            )

            self.assertTrue(
                debug_state.discard_lease("http://a", "one", path)
            )
            loaded = debug_state.load_state(path)

        self.assertEqual(["two"], [record.testbed for record in loaded.values()])

    def test_discard_removes_only_the_named_record(self) -> None:
        leases = {}
        debug_state.upsert(
            leases, debug_state.LeaseRecord("http://a", "one", "u@h")
        )
        debug_state.upsert(
            leases, debug_state.LeaseRecord("http://a", "two", "u@h")
        )

        self.assertTrue(debug_state.discard(leases, "http://a", "one"))
        self.assertEqual(["two"], [record.testbed for record in leases.values()])

    def test_holder_can_be_overridden(self) -> None:
        with mock.patch.dict(os.environ, {"SIFLI_DEBUG_HOLDER": "ci@lab"}):
            self.assertEqual("ci@lab", debug_state.holder_name())


class TestbedSelectionTests(unittest.TestCase):
    def test_testbed_id_must_exist(self) -> None:
        with self.assertRaises(DebugError) as caught:
            debug_remote.select_testbed(
                [testbed_entry()], None, "missing", "tester@host"
            )
        self.assertIn("bench_01", str(caught.exception))

    def test_platform_skips_busy_and_foreign_leases(self) -> None:
        entries = [
            testbed_entry(id="busy_01", busy=True, holder="run@host"),
            testbed_entry(
                id="leased_01",
                debug_lease={"holder": "other@host", "expires_in": 42.0},
            ),
            testbed_entry(id="free_01"),
        ]

        chosen = debug_remote.select_testbed(
            entries, "bench_platform", None, "tester@host"
        )

        self.assertEqual("free_01", chosen["id"])

    def test_our_own_lease_counts_as_free(self) -> None:
        entries = [
            testbed_entry(
                debug_lease={"holder": "tester@host", "expires_in": 42.0}
            )
        ]
        chosen = debug_remote.select_testbed(
            entries, "bench_platform", None, "tester@host"
        )
        self.assertEqual("bench_01", chosen["id"])

    def test_all_busy_names_every_holder(self) -> None:
        entries = [
            testbed_entry(id="one", busy=True, holder="run@host"),
            testbed_entry(
                id="two", debug_lease={"holder": "other@host", "expires_in": 30.0}
            ),
        ]
        with self.assertRaises(DebugError) as caught:
            debug_remote.select_testbed(
                entries, "bench_platform", None, "tester@host"
            )
        message = str(caught.exception)
        self.assertIn("run@host", message)
        self.assertIn("other@host", message)

    def test_a_selector_is_required(self) -> None:
        with self.assertRaises(UsageError):
            debug_remote.select_testbed([testbed_entry()], None, None, "tester@host")

    def test_binding_open_may_use_the_only_listed_testbed(self) -> None:
        chosen = debug_remote.choose_listed_testbed(
            [testbed_entry()], None, None, "tester@host"
        )
        self.assertEqual("bench_01", chosen["id"])

    def test_binding_open_refuses_to_guess_between_several(self) -> None:
        with self.assertRaises(UsageError):
            debug_remote.choose_listed_testbed(
                [testbed_entry(id="one"), testbed_entry(id="two")],
                None,
                None,
                "tester@host",
            )

    def test_binding_open_prefers_the_recorded_board(self) -> None:
        entries = [testbed_entry(id="board_a"), testbed_entry(id="board_b")]

        chosen = debug_remote.choose_listed_testbed(
            entries,
            "bench_platform",
            None,
            "tester@host",
            preferred_ids=["board_b"],
        )

        self.assertEqual("board_b", chosen["id"])

    def test_platform_and_testbed_id_are_mutually_exclusive(self) -> None:
        with self.assertRaises(UsageError):
            debug_remote.select_testbed(
                [testbed_entry()], "bench_platform", "bench_01", "tester@host"
            )


class ProgramIdentityTests(unittest.TestCase):
    def test_a_token_compares_against_the_same_token_plus_a_hash(self) -> None:
        # The documented rule: compare by hash only when both sides have one,
        # otherwise by token. One-sided hashes must not force a false change.
        self.assertIs(
            True,
            debug_remote.program_matches(
                {"token": "same"}, {"token": "same", "sha256": "a" * 64}
            ),
        )
        self.assertIs(
            False,
            debug_remote.program_matches(
                {"token": "one"}, {"token": "two", "sha256": "a" * 64}
            ),
        )

    def test_two_hashes_compare_by_content_not_by_token(self) -> None:
        self.assertIs(
            True,
            debug_remote.program_matches(
                {"token": "a", "sha256": "c" * 64},
                {"token": "b", "sha256": "c" * 64},
            ),
        )
        self.assertIs(
            False,
            debug_remote.program_matches(
                {"token": "a", "sha256": "c" * 64},
                {"token": "a", "sha256": "d" * 64},
            ),
        )

    def test_missing_identity_is_unknown_not_equal(self) -> None:
        self.assertIsNone(debug_remote.program_matches({}, {"token": "t"}))
        self.assertIsNone(
            debug_remote.program_matches({"source": "x"}, {"source": "y"})
        )
        self.assertIsNone(debug_remote.program_matches("junk", {"token": "t"}))

    def test_a_record_without_identity_warns_instead_of_claiming_a_match(self) -> None:
        warnings = []
        expected = {"source": "prepare"}
        current = {"source": "prepare"}

        kept = debug_remote._compare_program(
            "bench_01", expected, current, False, warnings
        )

        # Neither side identifies an image: warn, and keep the baseline rather
        # than silently treating two anonymous records as the same firmware.
        self.assertEqual(expected, kept)
        self.assertIn("identity is missing", warnings[0])
        self.assertNotIn("not comparable", warnings[0])

    def test_incomparable_identities_take_the_current_record(self) -> None:
        # Both sides identify an image, but by different kinds; there is
        # nothing to compare, and the warning must say so instead of claiming
        # an identity is missing.
        expected = {"sha256": "a" * 64}
        current = {"token": "tok-current"}
        warnings = []

        kept = debug_remote._compare_program(
            "bench_01", expected, current, False, warnings
        )

        self.assertEqual(current, kept)
        self.assertIn("not comparable", warnings[0])
        self.assertIn("new baseline", warnings[0])
        self.assertNotIn("identity is missing", warnings[0])

    def test_the_known_side_becomes_the_baseline(self) -> None:
        current = {"sha256": "b" * 64}
        warnings = []
        self.assertEqual(
            current,
            debug_remote._compare_program(
                "bench_01", {"source": "x"}, current, False, warnings
            ),
        )

        expected = {"sha256": "a" * 64}
        warnings = []
        self.assertEqual(
            expected,
            debug_remote._compare_program(
                "bench_01", expected, {"source": "x"}, False, warnings
            ),
        )


_UNSET = object()


class FakeDebugClient:
    """In-process stand-in for :class:`AgentDebugClient` in lease tests."""

    base_url = "http://127.0.0.1:8760"

    def __init__(
        self, testbeds, renew_error=None, lease_program=_UNSET, granted_ttl=None
    ) -> None:
        self._testbeds = testbeds
        self.renew_error = renew_error
        # ``lease_program`` models the agent's own view under the lock, which
        # may differ from the ``GET /testbeds`` listing it served earlier.
        self.lease_program = lease_program
        # ``granted_ttl`` models the agent's cap: the lease response lifetime
        # may be shorter (or non-finite) than the requested TTL.
        self.granted_ttl = granted_ttl
        self.calls = []

    def testbeds(self):
        return self._testbeds

    def _program(self, testbed):
        if self.lease_program is not _UNSET:
            return self.lease_program
        for entry in self._testbeds:
            if str(entry.get("id", "")) == testbed:
                return entry.get("program")
        return None

    def _granted(self, ttl):
        return ttl if self.granted_ttl is None else self.granted_ttl

    def lease(self, testbed, holder, ttl):
        self.calls.append(("lease", testbed, holder, ttl))
        return lease_payload(holder, self._granted(ttl), self._program(testbed))

    def renew(self, testbed, holder, ttl):
        self.calls.append(("renew", testbed, holder, ttl))
        if self.renew_error is not None:
            raise self.renew_error
        return lease_payload(holder, self._granted(ttl), self._program(testbed))

    def release(self, testbed, holder):
        self.calls.append(("release", testbed, holder))
        return {"testbed": testbed, "holder": holder, "released": True}


class LeaseFlowTests(unittest.TestCase):
    def test_first_acquire_records_the_program(self) -> None:
        with remote_state() as path:
            client = FakeDebugClient([testbed_entry()])
            target = debug_remote.prepare_target(
                client, None, "bench_01", "tester@host"
            )
            state = debug_state.load_state(path)

        self.assertEqual([("lease", "bench_01", "tester@host", 1800)], client.calls)
        record = state["http://127.0.0.1:8760|bench_01"]
        self.assertEqual(PROGRAM, record.expected_program)
        self.assertEqual("tester@host", target.holder)

    def test_an_existing_lease_is_renewed_not_reacquired(self) -> None:
        with remote_state() as path:
            leases = debug_state.upsert(
                {},
                debug_state.LeaseRecord(
                    "http://127.0.0.1:8760", "bench_01", "tester@host", None, PROGRAM
                ),
            )
            debug_state.save_state(leases, path)

            client = FakeDebugClient([testbed_entry()])
            debug_remote.prepare_target(client, None, "bench_01", "tester@host")

        self.assertEqual("renew", client.calls[0][0])

    def test_an_expired_lease_falls_back_to_acquire(self) -> None:
        with remote_state() as path:
            leases = debug_state.upsert(
                {},
                debug_state.LeaseRecord(
                    "http://127.0.0.1:8760", "bench_01", "tester@host", None, PROGRAM
                ),
            )
            debug_state.save_state(leases, path)

            client = FakeDebugClient(
                [testbed_entry()],
                renew_error=AgentError(
                    "testbed \"bench_01\" has no debug lease; acquire one "
                    "before renewing it",
                    status=409,
                ),
            )
            debug_remote.prepare_target(client, None, "bench_01", "tester@host")

        self.assertEqual(["renew", "lease"], [call[0] for call in client.calls])

    def test_program_mismatch_refuses_until_accepted(self) -> None:
        old = {"token": "tok-old", "sha256": "a" * 64, "source": "prepare"}
        with remote_state() as path:
            leases = debug_state.upsert(
                {},
                debug_state.LeaseRecord(
                    "http://127.0.0.1:8760", "bench_01", "tester@host", None, old
                ),
            )
            debug_state.save_state(leases, path)

            client = FakeDebugClient([testbed_entry()])
            with self.assertRaises(DebugError) as caught:
                debug_remote.prepare_target(client, None, "bench_01", "tester@host")
            self.assertIn("tok-old", str(caught.exception))
            self.assertIn("tok-current", str(caught.exception))

            debug_remote.prepare_target(
                client,
                None,
                "bench_01",
                "tester@host",
                accept_firmware_change=True,
            )
            state = debug_state.load_state(path)

        self.assertEqual(PROGRAM, state["http://127.0.0.1:8760|bench_01"].expected_program)

    def test_reuploaded_identical_image_is_not_a_mismatch(self) -> None:
        same_image = {"token": "another-token", "sha256": "c" * 64}
        with remote_state() as path:
            leases = debug_state.upsert(
                {},
                debug_state.LeaseRecord(
                    "http://127.0.0.1:8760", "bench_01", "tester@host", None, same_image
                ),
            )
            debug_state.save_state(leases, path)
            client = FakeDebugClient([testbed_entry()])
            debug_remote.prepare_target(client, None, "bench_01", "tester@host")

        self.assertEqual("renew", client.calls[0][0])

    def test_unknown_current_program_warns_but_continues(self) -> None:
        warnings = []
        with remote_state():
            client = FakeDebugClient([testbed_entry(program=None)])
            debug_remote.prepare_target(
                client,
                None,
                "bench_01",
                "tester@host",
                warn=warnings.append,
            )

        self.assertEqual([("lease", "bench_01", "tester@host", 1800)], client.calls)
        self.assertIn("unknown", warnings[0])

    def test_state_held_by_another_holder_with_a_live_lease_is_refused(self) -> None:
        with remote_state() as path:
            leases = debug_state.upsert(
                {},
                debug_state.LeaseRecord(
                    "http://127.0.0.1:8760", "bench_01", "someone@else", None, PROGRAM
                ),
            )
            debug_state.save_state(leases, path)
            with self.assertRaises(DebugError) as caught:
                debug_remote.prepare_target(
                    FakeDebugClient(
                        [
                            testbed_entry(
                                debug_lease={
                                    # The agent still has a live lease, but the
                                    # local record names somebody else.
                                    "holder": "tester@host",
                                    "expires_in": 60.0,
                                }
                            )
                        ]
                    ),
                    None,
                    "bench_01",
                    "tester@host",
                )
        self.assertIn("someone@else", str(caught.exception))
        self.assertIn("debug release --testbed-id", str(caught.exception))

    def test_a_stale_local_holder_is_ignored_when_the_agent_has_no_lease(self) -> None:
        warnings = []
        with remote_state() as path:
            leases = debug_state.upsert(
                {},
                debug_state.LeaseRecord(
                    "http://127.0.0.1:8760", "bench_01", "someone@else", None, PROGRAM
                ),
            )
            debug_state.save_state(leases, path)
            client = FakeDebugClient([testbed_entry()])
            debug_remote.prepare_target(
                client,
                None,
                "bench_01",
                "tester@host",
                warn=warnings.append,
            )
            state = debug_state.load_state(path)

        self.assertEqual("lease", client.calls[0][0])
        self.assertIn("someone@else", warnings[0])
        self.assertEqual(
            "tester@host",
            state["http://127.0.0.1:8760|bench_01"].holder,
        )

    def test_platform_prefers_the_board_already_recorded_for_the_holder(self) -> None:
        with remote_state():
            entries = [testbed_entry(id="board_a"), testbed_entry(id="board_b")]
            # The first command cannot use board_a, so it leases board_b.
            entries[0]["busy"] = True
            client = FakeDebugClient(entries)
            first = debug_remote.prepare_target(
                client, "bench_platform", None, "tester@host"
            )
            self.assertEqual("board_b", first.testbed_id)

            # board_a frees up: the recorded board must still win, or the next
            # command would start a second firmware baseline elsewhere.
            entries[0]["busy"] = False
            second = debug_remote.prepare_target(
                client, "bench_platform", None, "tester@host"
            )
            self.assertEqual("board_b", second.testbed_id)
            self.assertEqual(
                ("renew", "board_b", "tester@host", 1800), client.calls[-1]
            )

            # A recorded board that is taken falls back to another free one.
            entries[1]["busy"] = True
            third = debug_remote.prepare_target(
                client, "bench_platform", None, "tester@host"
            )
            self.assertEqual("board_a", third.testbed_id)

    def test_the_lease_response_program_wins_over_the_listing(self) -> None:
        # The board changed hands between the listing and the lease, so the
        # listing's program is stale. The lease response is authoritative.
        listing = {"token": "tok-listing", "sha256": "a" * 64}
        leased = {"token": "tok-leased", "sha256": "b" * 64}
        with remote_state() as path:
            leases = debug_state.upsert(
                {},
                debug_state.LeaseRecord(
                    "http://127.0.0.1:8760", "bench_01", "tester@host", None, leased
                ),
            )
            debug_state.save_state(leases, path)

            client = FakeDebugClient(
                [testbed_entry(program=listing)], lease_program=leased
            )
            debug_remote.prepare_target(client, None, "bench_01", "tester@host")

        # A listing mismatch that the lease response contradicts is not a change.
        self.assertEqual("renew", client.calls[0][0])
        self.assertNotIn(("release", "bench_01", "tester@host"), client.calls)

    def test_a_lease_program_that_differs_from_the_listing_is_refused(self) -> None:
        listing = {"token": "tok-listing", "sha256": "a" * 64}
        leased = {"token": "tok-leased", "sha256": "b" * 64}
        with remote_state() as path:
            leases = debug_state.upsert(
                {},
                debug_state.LeaseRecord(
                    "http://127.0.0.1:8760", "bench_01", "tester@host", None, listing
                ),
            )
            debug_state.save_state(leases, path)

            client = FakeDebugClient(
                [testbed_entry(program=listing)], lease_program=leased
            )
            with self.assertRaises(DebugError) as caught:
                debug_remote.prepare_target(
                    client, None, "bench_01", "tester@host"
                )
            self.assertIn("tok-leased", str(caught.exception))
            # The just-acquired lease must not stay held on a refused board.
            self.assertIn(("release", "bench_01", "tester@host"), client.calls)

            debug_remote.prepare_target(
                client,
                None,
                "bench_01",
                "tester@host",
                accept_firmware_change=True,
            )
            state = debug_state.load_state(path)

        # Accepting records the lease-response image, not the stale listing.
        self.assertEqual(
            leased, state["http://127.0.0.1:8760|bench_01"].expected_program
        )

    def test_the_same_token_with_a_hash_on_one_side_is_not_a_change(self) -> None:
        expected = {"token": "tok-current"}
        with remote_state() as path:
            leases = debug_state.upsert(
                {},
                debug_state.LeaseRecord(
                    "http://127.0.0.1:8760", "bench_01", "tester@host", None, expected
                ),
            )
            debug_state.save_state(leases, path)

            client = FakeDebugClient([testbed_entry()])
            debug_remote.prepare_target(client, None, "bench_01", "tester@host")

        self.assertEqual("renew", client.calls[0][0])

    def test_a_save_failure_after_a_new_lease_releases_it(self) -> None:
        # `debug release` finds a lease through the state file. A new lease
        # whose record could not be saved would stay on the agent for the whole
        # TTL with no way to give it back, so it is released right away.
        with remote_state():
            client = FakeDebugClient([testbed_entry()])
            with mock.patch.object(
                debug_remote.lease_state,
                "update_lease",
                side_effect=OSError("No space left on device"),
            ):
                with self.assertRaises(DebugError) as caught:
                    debug_remote.prepare_target(
                        client, None, "bench_01", "tester@host"
                    )

        self.assertIn(("release", "bench_01", "tester@host"), client.calls)
        message = str(caught.exception)
        self.assertIn("No space left on device", message)
        self.assertIn("was released", message)

    def test_a_save_failure_while_renewing_keeps_the_lease(self) -> None:
        # A renewed lease belongs to an earlier session whose record is still
        # in the file, so `debug release` can return it; releasing it here
        # would cut that session off.
        with remote_state() as path:
            leases = debug_state.upsert(
                {},
                debug_state.LeaseRecord(
                    "http://127.0.0.1:8760", "bench_01", "tester@host", None, PROGRAM
                ),
            )
            debug_state.save_state(leases, path)

            client = FakeDebugClient([testbed_entry()])
            with mock.patch.object(
                debug_remote.lease_state,
                "update_lease",
                side_effect=OSError("No space left on device"),
            ):
                with self.assertRaises(DebugError) as caught:
                    debug_remote.prepare_target(
                        client, None, "bench_01", "tester@host"
                    )

        self.assertEqual(["renew"], [call[0] for call in client.calls])
        message = str(caught.exception)
        self.assertIn("renewed", message)
        self.assertIn("No space left on device", message)

    def test_a_release_that_fails_after_the_save_failure_says_the_board_is_held(
        self,
    ) -> None:
        class UnreachableClient(FakeDebugClient):
            def release(self, testbed, holder):
                self.calls.append(("release", testbed, holder))
                raise AgentError("Cannot reach the Lab Agent")

        with remote_state():
            client = UnreachableClient([testbed_entry()])
            with mock.patch.object(
                debug_remote.lease_state,
                "update_lease",
                side_effect=OSError("No space left on device"),
            ):
                with self.assertRaises(DebugError) as caught:
                    debug_remote.prepare_target(
                        client, None, "bench_01", "tester@host"
                    )

        message = str(caught.exception)
        self.assertIn("No space left on device", message)
        self.assertIn("Cannot reach the Lab Agent", message)
        self.assertIn("stays held", message)


class HeartbeatTests(unittest.TestCase):
    def target(self, record=None):
        return debug_remote.RemoteTarget(
            agent_url="http://127.0.0.1:8760",
            testbed_id="bench_01",
            platform="bench_platform",
            holder="tester@host",
            record=record
            or debug_state.LeaseRecord(
                "http://127.0.0.1:8760", "bench_01", "tester@host"
            ),
        )

    def test_interval_is_half_the_ttl_with_a_floor(self) -> None:
        self.assertEqual(
            50.0, debug_remote.LeaseHeartbeat(FakeDebugClient([]), self.target(), 100).interval
        )
        self.assertEqual(
            2.0, debug_remote.LeaseHeartbeat(FakeDebugClient([]), self.target(), 1).interval
        )

    def test_interval_follows_the_granted_lifetime_not_the_request(self) -> None:
        # 16 h was requested, the agent capped the lease at 8 h: renewing after
        # half the request (8 h) would land exactly at expiry.
        target = self.target()
        target.expires_in = 8 * 3600.0
        heartbeat = debug_remote.LeaseHeartbeat(
            FakeDebugClient([]), target, 16 * 3600
        )

        self.assertEqual(4 * 3600.0, heartbeat.interval)

    def test_a_renew_refreshes_the_interval(self) -> None:
        client = FakeDebugClient([testbed_entry()])
        target = self.target()
        target.expires_in = 100.0
        heartbeat = debug_remote.LeaseHeartbeat(
            client, target, 1000, warn=lambda message: None
        )
        self.assertEqual(50.0, heartbeat.interval)

        self.assertTrue(heartbeat._tick())

        # FakeDebugClient's renew echoes the requested TTL as the grant.
        self.assertEqual(1000.0, target.expires_in)
        self.assertEqual(500.0, heartbeat.interval)

    def test_prepare_target_records_the_granted_lifetime(self) -> None:
        # 16 h was requested, the agent capped it at 8 h: the target must carry
        # the grant, not the request, or the heartbeat would renew too late.
        with remote_state():
            client = FakeDebugClient([testbed_entry()], granted_ttl=8 * 3600)
            target = debug_remote.prepare_target(
                client, None, "bench_01", "tester@host", ttl=16 * 3600
            )

        self.assertEqual(8 * 3600.0, target.expires_in)

    def test_a_non_finite_granted_lifetime_is_ignored(self) -> None:
        for granted in (float("inf"), float("nan")):
            with self.subTest(granted=granted):
                with remote_state():
                    client = FakeDebugClient(
                        [testbed_entry()], granted_ttl=granted
                    )
                    target = debug_remote.prepare_target(
                        client, None, "bench_01", "tester@host", ttl=100
                    )

                self.assertIsNone(target.expires_in)
                self.assertIsNone(target.record.expires_at)
                heartbeat = debug_remote.LeaseHeartbeat(
                    client, target, 100
                )
                self.assertEqual(50.0, heartbeat.interval)

    def test_a_non_finite_renewal_grant_is_dropped(self) -> None:
        client = FakeDebugClient([testbed_entry()], granted_ttl=float("inf"))
        target = self.target()
        target.expires_in = 100.0
        heartbeat = debug_remote.LeaseHeartbeat(
            client, target, 1000, warn=lambda message: None
        )
        self.assertEqual(50.0, heartbeat.interval)

        self.assertTrue(heartbeat._tick())

        self.assertIsNone(target.expires_in)
        self.assertEqual(500.0, heartbeat.interval)

    def test_a_tick_renews_and_moves_the_expiry(self) -> None:
        client = FakeDebugClient([testbed_entry()])
        target = self.target()
        heartbeat = debug_remote.LeaseHeartbeat(
            client, target, 60, warn=lambda message: None
        )

        self.assertTrue(heartbeat._tick())
        self.assertEqual("renew", client.calls[0][0])
        self.assertIsNotNone(target.record.expires_at)

    def test_a_failed_tick_warns_and_stops_the_loop(self) -> None:
        client = FakeDebugClient(
            [testbed_entry()], renew_error=AgentError("lease is gone", status=409)
        )
        warnings = []
        waits = [False, False, True]
        heartbeat = debug_remote.LeaseHeartbeat(
            client,
            self.target(),
            60,
            warn=warnings.append,
            interval=0,
            wait=lambda _timeout: waits.pop(0),
        )

        heartbeat.start()
        heartbeat._thread.join(timeout=5)

        self.assertFalse(heartbeat._thread.is_alive())
        self.assertIsNotNone(heartbeat.error)
        self.assertEqual(1, len(client.calls))
        self.assertEqual(1, len(warnings))
        self.assertIn("renewal failed", warnings[0])


class AgentClientRequestTests(unittest.TestCase):
    def test_ports_are_fetched_from_the_debug_route(self) -> None:
        with StubAgent() as agent:
            agent.route("GET", "/debug/ports", {
                "ports": [{"device": "COM6", "description": "dut", "hwid": "VID"}],
            })
            ports = AgentDebugClient(agent.url).debug_ports()

        self.assertEqual("COM6", ports[0]["device"])
        self.assertEqual(1, len(agent.requests_to("GET", "/debug/ports")))

    def test_lease_renew_and_release_bodies(self) -> None:
        with StubAgent() as agent:
            configure_agent(agent)
            client = AgentDebugClient(agent.url)
            client.lease("bench_01", "tester@host", 60)
            client.renew("bench_01", "tester@host", 90)
            client.release("bench_01", "tester@host")

            lease_body = agent.requests_to("POST", "/debug/lease")[0]["body"]
            renew_body = agent.requests_to("POST", "/debug/renew")[0]["body"]
            release_body = agent.requests_to("POST", "/debug/release")[0]["body"]

        self.assertEqual({"testbed": "bench_01", "holder": "tester@host", "ttl_seconds": 60}, lease_body)
        self.assertEqual(90, renew_body["ttl_seconds"])
        self.assertEqual({"testbed": "bench_01", "holder": "tester@host"}, release_body)

    def test_console_read_sends_the_cursor_and_returns_the_new_one(self) -> None:
        with StubAgent() as agent:
            agent.route("POST", "/debug/console", {"data": "boot\n", "cursor": 9})
            payload = AgentDebugClient(agent.url).console(
                "bench_01", "lcpu", "tester@host", "read", cursor=3, timeout=0.5
            )
            body = agent.requests_to("POST", "/debug/console")[0]["body"]

        self.assertEqual("boot\n", payload["data"])
        self.assertEqual(9, payload["cursor"])
        self.assertEqual(
            {
                "testbed": "bench_01",
                "console": "lcpu",
                "holder": "tester@host",
                "action": "read",
                "cursor": 3,
                "timeout": 0.5,
            },
            body,
        )

    def test_probe_body_only_carries_the_fields_it_was_given(self) -> None:
        with StubAgent() as agent:
            agent.route("POST", "/debug/probe", {"output": "ok"})
            AgentDebugClient(agent.url).probe(
                "read", testbed="bench_01", holder="tester@host", read="0x0:4"
            )
            body = agent.requests_to("POST", "/debug/probe")[0]["body"]

        self.assertEqual(
            {"action": "read", "testbed": "bench_01", "holder": "tester@host", "read": "0x0:4"},
            body,
        )

    def test_a_404_on_a_debug_route_says_the_agent_is_too_old(self) -> None:
        with StubAgent() as agent:
            with self.assertRaises(AgentError) as caught:
                AgentDebugClient(agent.url).debug_ports()

        self.assertEqual(404, caught.exception.status)
        self.assertIn("does not support the debug routes", str(caught.exception))

    def test_a_404_naming_a_missing_route_says_the_agent_is_too_old(self) -> None:
        # The agent's router also has a text form for an unknown action.
        with StubAgent() as agent:
            agent.route(
                "POST",
                "/debug/probe",
                {"error": "No such debug route: /debug/probe"},
                status=404,
            )
            with self.assertRaises(AgentError) as caught:
                AgentDebugClient(agent.url).probe("list")

        self.assertIn("does not support the debug routes", str(caught.exception))

    def test_a_404_from_a_revision_without_the_routes_says_the_agent_is_too_old(
        self,
    ) -> None:
        # A revision that predates /debug/* falls through its dispatcher with
        # this exact body (`server.py` before the routes existed). It has no
        # "routes" key, so only the message identifies it.
        with StubAgent() as agent:
            agent.route(
                "GET",
                "/debug/ports",
                {"error": "No such route: /debug/ports"},
                status=404,
            )
            with self.assertRaises(AgentError) as caught:
                AgentDebugClient(agent.url).debug_ports()

        self.assertEqual(404, caught.exception.status)
        self.assertIn("does not support the debug routes", str(caught.exception))

    def test_a_missing_console_404_keeps_the_agents_message(self) -> None:
        # A known route answers 404 for something this bench does not have;
        # that is an answer, not an old agent.
        message = 'testbed "bench_01" has no console "gpu" (it has: dut, lcpu)'
        with StubAgent() as agent:
            agent.route("POST", "/debug/console", {"error": message}, status=404)
            with self.assertRaises(AgentError) as caught:
                AgentDebugClient(agent.url).console(
                    "bench_01", "gpu", "tester@host", "open"
                )

        self.assertEqual(404, caught.exception.status)
        self.assertIn(message, str(caught.exception))
        self.assertNotIn("does not support the debug routes", str(caught.exception))

    def test_a_409_stays_an_agent_error_with_its_message(self) -> None:
        with StubAgent() as agent:
            agent.route(
                "POST",
                "/debug/lease",
                {"error": 'testbed "bench_01" already has a debug lease held by "other"'},
                status=409,
            )
            with self.assertRaises(AgentError) as caught:
                AgentDebugClient(agent.url).lease("bench_01", "tester@host", 60)

        self.assertEqual(409, caught.exception.status)
        self.assertIn('held by "other"', str(caught.exception))


class RemoteUrlPolicyTests(unittest.TestCase):
    def test_a_non_loopback_agent_needs_the_flag(self) -> None:
        with self.assertRaises(UsageError) as caught:
            debug_remote.make_client("http://192.0.2.10:8760")
        self.assertIn("allow-remote-debug", str(caught.exception))

    def test_the_flag_admits_a_non_loopback_agent(self) -> None:
        client = debug_remote.make_client(
            "http://192.0.2.10:8760", allow_remote=True
        )
        self.assertEqual("http://192.0.2.10:8760", client.base_url)

    def test_a_bad_scheme_is_a_usage_error(self) -> None:
        with self.assertRaises(UsageError):
            debug_remote.make_client("ftp://127.0.0.1:8760")


class RemotePortsTests(unittest.TestCase):
    def test_ports_json_comes_from_the_agent(self) -> None:
        with StubAgent() as agent:
            agent.route("GET", "/debug/ports", {
                "ports": [{"device": "COM6", "description": "dut", "hwid": "VID"}],
            })
            with remote_state():
                result = invoke(["debug", "ports", "--agent-url", agent.url, "--json"])

        self.assertEqual(0, result.exit_code, result.output)
        payload = json.loads(result.output)
        self.assertEqual("COM6", payload["ports"][0]["device"])
        self.assertIsNone(payload["ports"][0]["open"])

    def test_open_check_needs_a_testbed_selector(self) -> None:
        with StubAgent() as agent:
            agent.route("GET", "/debug/ports", {"ports": []})
            with remote_state():
                result = invoke(
                    [
                        "debug",
                        "ports",
                        "--agent-url",
                        agent.url,
                        "--open-check",
                    ]
                )

        self.assertIsInstance(result.exception, UsageError)
        self.assertEqual([], agent.requests_to("POST", "/debug/open-check"))

    def test_open_check_leases_then_checks_the_consoles(self) -> None:
        with StubAgent() as agent:
            configure_agent(agent)
            with remote_state() as path:
                result = invoke(
                    [
                        "debug",
                        "ports",
                        "--agent-url",
                        agent.url,
                        "--open-check",
                        "--testbed-id",
                        "bench_01",
                        "--json",
                    ]
                )
                state = debug_state.load_state(path)

        self.assertEqual(0, result.exit_code, result.output)
        payload = json.loads(result.output)
        self.assertEqual("bench_01", payload["testbed"])
        self.assertEqual(["dut", "lcpu"], [item["console"] for item in payload["consoles"]])
        # The JSON shape is stable: a field is present even when there is no
        # error, exactly like the local ports report.
        for console in payload["consoles"]:
            self.assertIn("error", console)
            self.assertIsNone(console["error"])
            self.assertIn("already_open", console)
            self.assertIs(False, console["already_open"])
        lease_body = agent.requests_to("POST", "/debug/lease")[0]["body"]
        self.assertEqual("tester@host", lease_body["holder"])
        self.assertIn("http://127.0.0.1", next(iter(state)))

    def test_open_check_failure_exits_2_and_keeps_the_json(self) -> None:
        with StubAgent() as agent:
            configure_agent(agent)
            agent.route("POST", "/debug/open-check", {
                "testbed": "bench_01",
                "consoles": [
                    {"console": "dut", "port": "COM6", "ok": True},
                    {"console": "lcpu", "port": "COM7", "ok": False, "error": "Access is denied"},
                ],
            })
            with remote_state():
                result = invoke(
                    [
                        "debug",
                        "ports",
                        "--agent-url",
                        agent.url,
                        "--open-check",
                        "--testbed-id",
                        "bench_01",
                        "--json",
                    ]
                )

        self.assertIsInstance(result.exception, DebugError)
        self.assertEqual(2, result.exception.exit_code)
        payload = json.loads(result.output)
        self.assertIs(False, payload["consoles"][1]["ok"])
        self.assertIn("Access is denied", payload["consoles"][1]["error"])

    def test_an_agent_404_is_reported_as_an_old_agent(self) -> None:
        with StubAgent() as agent:
            with remote_state():
                result = invoke(
                    ["debug", "ports", "--agent-url", agent.url, "--json"]
                )

        self.assertIsInstance(result.exception, AgentError)
        self.assertIn("does not support the debug routes", str(result.exception))


class RemoteConsoleTests(unittest.TestCase):
    def test_remote_console_rejects_local_only_options(self) -> None:
        with StubAgent() as agent:
            configure_agent(agent)
            with remote_state():
                for extra in (
                    ["--raw"],
                    ["--dtr"],
                    ["--baud", "115200"],
                ):
                    with self.subTest(extra=extra):
                        result = invoke(
                            [
                                "debug",
                                "console",
                                "lcpu",
                                "--agent-url",
                                agent.url,
                                "--testbed-id",
                                "bench_01",
                                *extra,
                            ]
                        )
                        self.assertIsInstance(result.exception, UsageError)

    def test_send_needs_allow_destructive(self) -> None:
        with StubAgent() as agent:
            configure_agent(agent)
            with remote_state():
                result = invoke(
                    [
                        "debug",
                        "console",
                        "lcpu",
                        "--agent-url",
                        agent.url,
                        "--testbed-id",
                        "bench_01",
                        "--send",
                        "version",
                    ]
                )

        self.assertIsInstance(result.exception, UsageError)
        self.assertIn("--allow-destructive", str(result.exception))

    def test_console_leases_and_delegates_the_capture(self) -> None:
        with StubAgent() as agent:
            configure_agent(agent)
            with remote_state():
                with mock.patch.object(
                    debug_backends, "run_remote_console"
                ) as capture:
                    result = invoke(
                        [
                            "debug",
                            "console",
                            "lcpu",
                            "--agent-url",
                            agent.url,
                            "--testbed-id",
                            "bench_01",
                            "--seconds",
                            "60",
                            "--ttl",
                            "10",
                            "--timestamp",
                            "--send",
                            "version",
                            "--delay",
                            "0.5",
                            "--allow-destructive",
                        ]
                    )

        self.assertEqual(0, result.exit_code, result.output)
        kwargs = capture.call_args.kwargs
        self.assertEqual(60, kwargs["seconds"])
        self.assertIs(True, kwargs["timestamp"])
        self.assertEqual(["version"], kwargs["sends"])
        self.assertEqual(0.5, kwargs["delay"])
        session = capture.call_args.args[0]
        self.assertEqual("lcpu", session.console)
        self.assertEqual("bench_01", session.testbed)
        lease_body = agent.requests_to("POST", "/debug/lease")[0]["body"]
        # The initial lease must outlast the capture: seconds + margin, even
        # though --ttl asked for less.
        self.assertEqual(60 + debug_remote.TTL_MARGIN, lease_body["ttl_seconds"])

    def test_remote_capture_driver_formats_and_sends(self) -> None:
        clock = ManualClock()

        class Session:
            def __init__(self):
                self.opened = False
                self.closed = False
                self.sent = []
                self.script = ["boot\n"]

            def open(self):
                self.opened = True

            def close(self):
                self.closed = True

            def send_line(self, text):
                self.sent.append(text)

            def read(self, timeout):
                clock.advance(0.3)
                return self.script.pop(0) if self.script else ""

        session = Session()
        text = []
        run_remote_console(
            session,
            "lcpu",
            "bench_01",
            seconds=1.0,
            sends=["version"],
            delay=0.0,
            write_text=text.append,
            clock=clock,
        )

        self.assertTrue(session.opened)
        self.assertTrue(session.closed)
        self.assertEqual(["version"], session.sent)
        self.assertIn("boot\n", "".join(text))


class RemoteProbeTests(unittest.TestCase):
    def test_probe_list_needs_no_lease(self) -> None:
        with StubAgent() as agent:
            agent.route("POST", "/debug/probe", {"action": "list", "output": "probe A"})
            with remote_state():
                result = invoke(
                    ["debug", "probe", "--agent-url", agent.url, "--list"]
                )

        self.assertEqual(0, result.exit_code, result.output)
        self.assertIn("probe A", result.output)
        self.assertEqual([], agent.requests_to("POST", "/debug/lease"))
        self.assertEqual("list", agent.requests_to("POST", "/debug/probe")[0]["body"]["action"])

    def test_read_leases_and_formats_the_memory(self) -> None:
        data = b"\x01\x00\x00\x00"
        with StubAgent() as agent:
            configure_agent(agent)
            agent.route("POST", "/debug/probe", {
                "testbed": "bench_01",
                "action": "read",
                "address": 0x20000000,
                "length": len(data),
                "data_base64": base64.b64encode(data).decode("ascii"),
            })
            with remote_state():
                result = invoke(
                    [
                        "debug",
                        "probe",
                        "--agent-url",
                        agent.url,
                        "--testbed-id",
                        "bench_01",
                        "--read",
                        "0x20000000:4",
                    ]
                )

        self.assertEqual(0, result.exit_code, result.output)
        self.assertIn("20000000 = 00000001", result.output)
        body = agent.requests_to("POST", "/debug/probe")[0]["body"]
        self.assertEqual("read", body["action"])
        self.assertEqual("0x20000000:4", body["read"])
        self.assertEqual("tester@host", body["holder"])

    def test_halt_and_reset_need_allow_destructive(self) -> None:
        with StubAgent() as agent:
            with remote_state():
                result = invoke(
                    [
                        "debug",
                        "probe",
                        "--agent-url",
                        agent.url,
                        "--testbed-id",
                        "bench_01",
                        "--halt",
                    ]
                )

        self.assertIsInstance(result.exception, UsageError)
        self.assertIn("--allow-destructive", str(result.exception))
        self.assertEqual([], agent.requests)

    def test_remote_script_is_refused_explicitly(self) -> None:
        with tempfile.NamedTemporaryFile("w", suffix=".jlink", delete=False) as handle:
            handle.write("r\n")
            script = handle.name
        try:
            with StubAgent() as agent:
                with remote_state():
                    result = invoke(
                        [
                            "debug",
                            "probe",
                            "--agent-url",
                            agent.url,
                            "--testbed-id",
                            "bench_01",
                            "--script",
                            script,
                        ]
                    )
                requests = list(agent.requests)
        finally:
            os.unlink(script)

        self.assertIsInstance(result.exception, UsageError)
        self.assertIn("agent machine", str(result.exception))
        self.assertEqual([], requests)

    def test_jlink_exe_is_local_only(self) -> None:
        with StubAgent() as agent:
            with remote_state():
                result = invoke(
                    [
                        "debug",
                        "probe",
                        "--agent-url",
                        agent.url,
                        "--testbed-id",
                        "bench_01",
                        "--connect",
                        "--jlink-exe",
                        "C:\\JLink\\JLink.exe",
                    ]
                )

        self.assertIsInstance(result.exception, UsageError)
        self.assertIn("--jlink-exe", str(result.exception))

    def test_serial_is_local_only(self) -> None:
        # The agent drives only the probe serial its board's jlink block
        # declares, so a remote selector has nothing to choose between and is
        # refused before any request reaches the agent.
        with StubAgent() as agent:
            with remote_state():
                result = invoke(
                    [
                        "debug",
                        "probe",
                        "--agent-url",
                        agent.url,
                        "--testbed-id",
                        "bench_01",
                        "--connect",
                        "--serial",
                        "12345678",
                    ]
                )
                requests = list(agent.requests)

        self.assertIsInstance(result.exception, UsageError)
        self.assertIn("--serial", str(result.exception))
        self.assertEqual([], requests)

    def test_halt_with_reset_is_refused_remotely(self) -> None:
        # The agent's reset ends with `g`, so the core is running again before
        # a second halt could stop it; a remote reset-and-halt cannot be kept.
        with StubAgent() as agent:
            configure_agent(agent)
            with remote_state():
                result = invoke(
                    [
                        "debug",
                        "probe",
                        "--agent-url",
                        agent.url,
                        "--testbed-id",
                        "bench_01",
                        "--halt",
                        "--reset",
                        "--allow-destructive",
                    ]
                )
            requests = list(agent.requests)

        self.assertIsInstance(result.exception, UsageError)
        self.assertIn("locally", str(result.exception))
        self.assertEqual([], requests)

    def test_the_probe_sequence_renews_the_lease_between_actions(self) -> None:
        # The agent re-checks the lease on every probe request; with a short
        # --ttl a slow action would expire it and the next one would be
        # refused. The heartbeat must renew while the sequence runs.
        tick_now = threading.Event()
        renewed = threading.Event()
        actions = []
        real_heartbeat = debug_remote.LeaseHeartbeat

        with StubAgent() as agent:
            configure_agent(agent)

            def renew(body):
                renewed.set()
                return 200, lease_payload(
                    body.get("holder"), body.get("ttl_seconds", 1800)
                )

            def probe(body):
                actions.append(body["action"])
                if len(actions) == 1:
                    # Let the heartbeat tick after the first response, so the
                    # renewal lands between the two actions.
                    tick_now.set()
                    return 200, {"action": body["action"], "output": "core"}
                # Hold the second response until the renewal has reached the
                # agent, making the ordering deterministic. Without a heartbeat
                # this times out and no renewal is ever recorded.
                renewed.wait(5)
                return 200, {"action": body["action"], "output": "regs"}

            agent.handler("POST", "/debug/renew", renew)
            agent.handler("POST", "/debug/probe", probe)

            def heartbeat_factory(client, target, ttl, warn=None):
                budget = {"ticks": 3}

                def wait(_timeout):
                    # Hold the first tick until the first action has answered,
                    # so the renewals land inside the sequence; then let a
                    # bounded number of ticks run and end the thread.
                    if not tick_now.wait(5):
                        return True
                    if budget["ticks"] <= 0:
                        return True
                    budget["ticks"] -= 1
                    return False

                return real_heartbeat(
                    client, target, ttl, warn=warn, interval=0.0, wait=wait
                )

            with remote_state():
                with mock.patch.object(
                    debug_remote, "LeaseHeartbeat", heartbeat_factory
                ):
                    result = invoke(
                        [
                            "debug",
                            "probe",
                            "--agent-url",
                            agent.url,
                            "--testbed-id",
                            "bench_01",
                            "--connect",
                            "--regs",
                        ]
                    )
            renewals = len(agent.requests_to("POST", "/debug/renew"))

        self.assertEqual(0, result.exit_code, result.output)
        self.assertEqual(["connect", "regs"], actions)
        self.assertGreaterEqual(renewals, 1)

    def test_the_probe_heartbeat_is_stopped_when_an_action_fails(self) -> None:
        class RecordingHeartbeat:
            def __init__(self, client, target, ttl, warn=None):
                self.stopped = False

            def start(self):
                return self

            def stop(self):
                self.stopped = True

        created = []

        def heartbeat_factory(client, target, ttl, warn=None):
            heartbeat = RecordingHeartbeat(client, target, ttl, warn=warn)
            created.append(heartbeat)
            return heartbeat

        with StubAgent() as agent:
            configure_agent(agent)
            agent.route(
                "POST", "/debug/probe", {"error": "probe exploded"}, status=500
            )
            with remote_state():
                with mock.patch.object(
                    debug_remote, "LeaseHeartbeat", heartbeat_factory
                ):
                    result = invoke(
                        [
                            "debug",
                            "probe",
                            "--agent-url",
                            agent.url,
                            "--testbed-id",
                            "bench_01",
                            "--connect",
                        ]
                    )

        self.assertIsInstance(result.exception, DebugError)
        self.assertIn("probe exploded", str(result.exception))
        self.assertEqual(1, len(created))
        self.assertTrue(created[0].stopped)


class RemoteBindingTests(unittest.TestCase):
    def test_listing_comes_from_testbeds(self) -> None:
        with StubAgent() as agent:
            configure_agent(agent)
            with remote_state():
                result = invoke(
                    ["debug", "binding", "--agent-url", agent.url, "--json"]
                )

        self.assertEqual(0, result.exit_code, result.output)
        payload = json.loads(result.output)
        testbed = payload["testbeds"][0]
        self.assertEqual("bench_01", testbed["id"])
        self.assertEqual(
            ["dut", "lcpu"], [console["name"] for console in testbed["consoles"]]
        )
        self.assertEqual("tok-current", testbed["program"]["token"])
        self.assertEqual([], agent.requests_to("POST", "/debug/lease"))

    def test_file_and_agent_url_are_mutually_exclusive(self) -> None:
        with StubAgent() as agent:
            with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as handle:
                handle.write("testbed: []\n")
                path = handle.name
            try:
                result = invoke(
                    [
                        "debug",
                        "binding",
                        "--file",
                        path,
                        "--agent-url",
                        agent.url,
                    ]
                )
            finally:
                os.unlink(path)

        self.assertIsInstance(result.exception, UsageError)
        self.assertEqual([], agent.requests)

    def test_platform_and_testbed_id_are_rejected_together(self) -> None:
        with StubAgent() as agent:
            configure_agent(agent)
            with remote_state():
                result = invoke(
                    [
                        "debug",
                        "binding",
                        "--agent-url",
                        agent.url,
                        "--platform",
                        "bench_platform",
                        "--testbed-id",
                        "bench_01",
                    ]
                )

        self.assertIsInstance(result.exception, UsageError)
        self.assertEqual([], agent.requests)

    def test_open_leases_the_chosen_testbed(self) -> None:
        with StubAgent() as agent:
            configure_agent(agent)
            with remote_state():
                result = invoke(
                    [
                        "debug",
                        "binding",
                        "--agent-url",
                        agent.url,
                        "--open",
                        "--testbed-id",
                        "bench_01",
                        "--json",
                    ]
                )

        self.assertEqual(0, result.exit_code, result.output)
        payload = json.loads(result.output)
        consoles = payload["testbeds"][0]["consoles"]
        self.assertTrue(consoles[0]["opened"])
        self.assertEqual(1, len(agent.requests_to("POST", "/debug/open-check")))


class StatusAndReleaseTests(unittest.TestCase):
    def test_status_shows_expected_and_current_firmware(self) -> None:
        with StubAgent() as agent:
            configure_agent(
                agent,
                testbeds=[
                    testbed_entry(
                        debug_lease={"holder": "tester@host", "expires_in": 600}
                    )
                ],
            )
            with remote_state() as path:
                # The recorded agent URL is the stub's own port.
                leases = debug_state.upsert(
                    {},
                    debug_state.LeaseRecord(
                        agent.url,
                        "bench_01",
                        "tester@host",
                        time.time() + 600,
                        PROGRAM,
                    ),
                )
                debug_state.save_state(leases, path)

                result = invoke(["debug", "status", "--agent-url", agent.url])

        self.assertEqual(0, result.exit_code, result.output)
        self.assertIn("tester@host", result.output)
        self.assertIn("tok-current", result.output)
        self.assertIn("held by", result.output)

    def test_status_survives_a_record_that_needs_allow_remote_debug(self) -> None:
        # A recorded non-loopback agent without --allow-remote-debug is a
        # UsageError from make_client, not a DebugError. It must not abort the
        # listing of the other records.
        with StubAgent() as agent:
            configure_agent(agent)
            with remote_state() as path:
                leases = {}
                debug_state.upsert(
                    leases,
                    debug_state.LeaseRecord(
                        "http://192.0.2.10:8760",
                        "remote_01",
                        "tester@host",
                        time.time() + 600,
                        PROGRAM,
                    ),
                )
                debug_state.upsert(
                    leases,
                    debug_state.LeaseRecord(
                        agent.url,
                        "bench_01",
                        "tester@host",
                        time.time() + 600,
                        PROGRAM,
                    ),
                )
                debug_state.save_state(leases, path)

                result = invoke(["debug", "status"])

        self.assertEqual(0, result.exit_code, result.output)
        self.assertIn("remote_01", result.output)
        self.assertIn("needs --allow-remote-debug", result.output)
        self.assertIn("bench_01", result.output)
        self.assertIn("tok-current", result.output)

    def test_release_calls_the_agent_and_clears_the_state(self) -> None:
        with StubAgent() as agent:
            configure_agent(agent)
            with remote_state() as path:
                leases = debug_state.upsert(
                    {},
                    debug_state.LeaseRecord(
                        agent.url, "bench_01", "tester@host", time.time() + 600, PROGRAM
                    ),
                )
                debug_state.save_state(leases, path)

                result = invoke(
                    [
                        "debug",
                        "release",
                        "--agent-url",
                        agent.url,
                        "--testbed-id",
                        "bench_01",
                    ]
                )
                state = debug_state.load_state(path)

        self.assertEqual(0, result.exit_code, result.output)
        self.assertEqual({}, state)
        body = agent.requests_to("POST", "/debug/release")[0]["body"]
        self.assertEqual({"testbed": "bench_01", "holder": "tester@host"}, body)

    def test_release_requires_a_selector(self) -> None:
        with StubAgent() as agent:
            with remote_state():
                result = invoke(
                    ["debug", "release", "--agent-url", agent.url]
                )
        self.assertIsInstance(result.exception, UsageError)

    def test_release_404_clears_the_local_record(self) -> None:
        with StubAgent() as agent:
            agent.route(
                "POST", "/debug/release", {"error": "no such testbed"}, status=404
            )
            with remote_state() as path:
                leases = debug_state.upsert(
                    {},
                    debug_state.LeaseRecord(
                        agent.url, "gone_01", "tester@host", time.time() + 60, PROGRAM
                    ),
                )
                debug_state.save_state(leases, path)

                result = invoke(
                    [
                        "debug",
                        "release",
                        "--agent-url",
                        agent.url,
                        "--testbed-id",
                        "gone_01",
                    ]
                )
                state = debug_state.load_state(path)

        self.assertEqual(0, result.exit_code, result.output)
        self.assertEqual({}, state)
        self.assertIn("clearing local state", result.output)

    def test_release_409_keeps_the_local_record(self) -> None:
        with StubAgent() as agent:
            agent.route(
                "POST",
                "/debug/release",
                {"error": 'leased by "other@host"'},
                status=409,
            )
            with remote_state() as path:
                leases = debug_state.upsert(
                    {},
                    debug_state.LeaseRecord(
                        agent.url, "bench_01", "tester@host", time.time() + 60, PROGRAM
                    ),
                )
                debug_state.save_state(leases, path)

                result = invoke(
                    [
                        "debug",
                        "release",
                        "--agent-url",
                        agent.url,
                        "--testbed-id",
                        "bench_01",
                    ]
                )
                state = debug_state.load_state(path)

        self.assertIsInstance(result.exception, AgentError)
        self.assertEqual(409, result.exception.status)
        self.assertEqual(["bench_01"], [record.testbed for record in state.values()])

    def test_release_unreachable_agent_keeps_the_local_record(self) -> None:
        probe = socket.socket()
        try:
            probe.bind(("127.0.0.1", 0))
            closed_port = probe.getsockname()[1]
        finally:
            probe.close()
        url = f"http://127.0.0.1:{closed_port}"

        with remote_state() as path:
            leases = debug_state.upsert(
                {},
                debug_state.LeaseRecord(
                    url, "bench_01", "tester@host", time.time() + 60, PROGRAM
                ),
            )
            debug_state.save_state(leases, path)

            result = invoke(
                ["debug", "release", "--agent-url", url, "--testbed-id", "bench_01"]
            )
            state = debug_state.load_state(path)

        self.assertIsInstance(result.exception, DebugError)
        self.assertEqual(2, result.exception.exit_code)
        self.assertIn("retry", str(result.exception))
        self.assertEqual(["bench_01"], [record.testbed for record in state.values()])


if __name__ == "__main__":
    unittest.main()
