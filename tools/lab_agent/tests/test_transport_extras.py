# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Tests for the transport primitives added for ``sdk.py debug``.

These run on a host with no board: ``serial.Serial``, pyserial's port listing
and ``subprocess.run`` are all mocked. What is pinned is the contract the CLI
builds on -- when DTR/RTS are driven, what ``read_bytes``/``write_bytes`` send,
and exactly which command line the J-Link helper builds.
"""

from __future__ import annotations

import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

#: ``tools/`` -- holds ``lab_agent`` and ``sdk_test``.
TOOLS_DIR = Path(__file__).resolve().parents[2]
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

from lab_agent.errors import ConfigError  # noqa: E402
from lab_agent.errors import TransportError  # noqa: E402
from lab_agent.transport import jlink as jlink_module  # noqa: E402
from lab_agent.transport.serial import SerialPortInfo  # noqa: E402
from lab_agent.transport.serial import SerialTransport  # noqa: E402
from lab_agent.transport.serial import list_ports  # noqa: E402


class FakeSerialHandle:
    """What ``serial.Serial`` returns; records what the transport does to it."""

    def __init__(self) -> None:
        self.timeout = None
        self.read_return = b""
        self.read_calls = 0
        self.written = []
        self.flushed = 0
        self.resets = 0
        self.closed = False
        self.port = None
        self.is_open = False
        self._dtr = None
        self._rts = None

    @property
    def dtr(self):
        return self._dtr

    @dtr.setter
    def dtr(self, value):
        self._dtr = value

    @property
    def rts(self):
        return self._rts

    @rts.setter
    def rts(self, value):
        self._rts = value

    def reset_input_buffer(self) -> None:
        self.resets += 1

    def reset_output_buffer(self) -> None:
        self.resets += 1

    def read(self, size: int) -> bytes:
        self.read_calls += 1
        return self.read_return

    def write(self, data: bytes) -> None:
        self.written.append(data)

    def flush(self) -> None:
        self.flushed += 1

    def open(self) -> None:
        self.is_open = True

    def close(self) -> None:
        self.closed = True
        self.is_open = False


class RejectingDtrHandle(FakeSerialHandle):
    """A driver that refuses to change DTR."""

    @FakeSerialHandle.dtr.setter
    def dtr(self, value):
        raise OSError("line is not configurable")


class SerialModemLineTests(unittest.TestCase):
    def setUp(self) -> None:
        self.handle = FakeSerialHandle()

    def opens_with(self, **kwargs) -> None:
        """Open a transport whose ``serial.Serial`` is ``self.handle``.

        The real code sets DTR/RTS on the closed handle, then assigns ``port``,
        which opens it; this fake follows the same contract so a test can
        observe the line state at open time.
        """
        with mock.patch("serial.Serial", return_value=self.handle):
            SerialTransport("COM7", **kwargs).open()

    def test_none_does_not_drive_the_lines(self) -> None:
        self.opens_with()

        self.assertIsNone(self.handle.dtr)
        self.assertIsNone(self.handle.rts)

    def test_given_values_are_set_before_the_port_opens(self) -> None:
        # The line may be wired to reset or boot mode. Opening the port applies
        # pyserial's remembered states at once, so setting them afterwards would
        # have already pulsed the line.
        self.opens_with(dtr=False, rts=True)

        self.assertIs(False, self.handle.dtr)
        self.assertIs(True, self.handle.rts)

    def test_the_lines_are_in_place_when_open_is_called(self) -> None:
        seen = {}

        def record_open(handle):
            seen["dtr"] = handle.dtr
            seen["rts"] = handle.rts
            handle.is_open = True

        with mock.patch.object(FakeSerialHandle, "open", record_open):
            self.opens_with(dtr=False, rts=True)

        self.assertEqual({"dtr": False, "rts": True}, seen)

    def test_a_line_that_cannot_be_set_never_opens_the_port(self) -> None:
        factory = mock.Mock(return_value=RejectingDtrHandle())

        with mock.patch("serial.Serial", factory):
            with self.assertRaises(TransportError) as caught:
                SerialTransport("COM7", dtr=False).open()

        self.assertIn("DTR/RTS", str(caught.exception))
        # The handle never opened: ``port`` was never assigned, so the target
        # line was not pulsed and there is no open port to close.
        self.assertIsNone(factory.return_value.port)


class SerialIoTests(unittest.TestCase):
    def opened(self, handle=None, **kwargs):
        handle = handle or FakeSerialHandle()
        with mock.patch("serial.Serial", return_value=handle):
            transport = SerialTransport("COM7", **kwargs)
            transport.open()
        return transport, handle

    def test_read_bytes_restores_the_per_call_timeout(self) -> None:
        handle = FakeSerialHandle()
        handle.read_return = b"abc"
        transport, handle = self.opened(handle, read_timeout=0.05)

        self.assertEqual(b"abc", transport.read_bytes(0.2))
        self.assertEqual(0.05, handle.timeout)

    def test_read_keeps_its_text_contract(self) -> None:
        handle = FakeSerialHandle()
        handle.read_return = b"ok\n"
        transport, _ = self.opened(handle)

        self.assertEqual("ok\n", transport.read())

    def test_write_bytes_sends_the_bytes_verbatim(self) -> None:
        transport, handle = self.opened()

        transport.write_bytes(b"\x00\xff\r\n")

        self.assertEqual([b"\x00\xff\r\n"], handle.written)
        self.assertEqual(1, handle.flushed)


class PortListingTests(unittest.TestCase):
    class Entry:
        def __init__(self) -> None:
            self.device = "COM7"
            self.description = "CH342 A"
            self.hwid = "USB VID:PID=1A86:55D2"

    def test_ports_are_mapped_to_the_stable_shape(self) -> None:
        with mock.patch(
            "serial.tools.list_ports.comports", return_value=[self.Entry()]
        ):
            ports = list_ports()

        self.assertEqual(
            [SerialPortInfo("COM7", "CH342 A", "USB VID:PID=1A86:55D2")],
            ports,
        )

    def test_missing_pyserial_is_a_transport_error(self) -> None:
        with mock.patch.dict(sys.modules, {"serial": None, "serial.tools": None}):
            with self.assertRaises(TransportError) as caught:
                list_ports()

        self.assertIn("pyserial", str(caught.exception))


class JLinkPreambleTests(unittest.TestCase):
    def transport(self, **kwargs):
        return jlink_module.JLinkTransport(
            device="SF32LB52X", jlink_exe="JLink.exe", **kwargs
        )

    def test_the_default_preamble_selects_swd(self) -> None:
        self.assertEqual(
            ["si SWD", "speed 4000", "connect"], self.transport().preamble()
        )

    def test_a_configured_interface_reaches_the_script(self) -> None:
        # The command line passes ``-if JTAG``; a script that still says
        # ``si SWD`` would connect through the wrong interface or fail.
        transport = self.transport(interface="JTAG", speed=1000)

        self.assertEqual(
            ["si JTAG", "speed 1000", "connect"], transport.preamble()
        )


class EmulatorListingTests(unittest.TestCase):
    def run_listing(self, *args, **kwargs):
        seen = {}

        def fake_run(command, **run_kwargs):
            script_path = command[command.index("-CommandFile") + 1]
            with open(script_path, "r", encoding="ascii") as handle:
                seen["script"] = handle.read()
            seen["command"] = command
            seen["kwargs"] = run_kwargs
            seen["script_path"] = script_path
            return subprocess.CompletedProcess(command, 0, "Emulator list\n", "")

        with mock.patch.object(jlink_module.subprocess, "run", fake_run):
            output = jlink_module.list_emulators(*args, **kwargs)
        return output, seen

    def test_the_command_asks_for_the_emulator_list(self) -> None:
        output, seen = self.run_listing("JLink.exe", timeout=5)

        self.assertEqual("Emulator list\n", output)
        self.assertEqual("ShowEmuList\nexit\n", seen["script"])
        self.assertEqual("JLink.exe", seen["command"][0])
        self.assertIn("-NoGui", seen["command"])
        self.assertIn("-CommandFile", seen["command"])
        self.assertEqual(5, seen["kwargs"]["timeout"])
        # The temporary script is cleaned up even on the success path.
        self.assertFalse(os.path.exists(seen["script_path"]))

    def test_a_non_zero_exit_carries_the_output(self) -> None:
        def fake_run(command, **kwargs):
            return subprocess.CompletedProcess(command, 3, "", "no probe found")

        with mock.patch.object(jlink_module.subprocess, "run", fake_run):
            with self.assertRaises(TransportError) as caught:
                jlink_module.list_emulators("JLink.exe")

        self.assertIn("no probe found", str(caught.exception))

    def test_a_missing_executable_is_a_transport_error(self) -> None:
        with mock.patch.object(
            jlink_module.subprocess, "run", side_effect=FileNotFoundError("absent")
        ):
            with self.assertRaises(TransportError) as caught:
                jlink_module.list_emulators("absent-JLink.exe")

        self.assertIn("not found", str(caught.exception))

    def test_a_timeout_is_a_transport_error(self) -> None:
        with mock.patch.object(
            jlink_module.subprocess,
            "run",
            side_effect=subprocess.TimeoutExpired("JLink.exe", 5),
        ):
            with self.assertRaises(TransportError) as caught:
                jlink_module.list_emulators("JLink.exe", timeout=5)

        self.assertIn("timed out", str(caught.exception))


class FindJLinkTests(unittest.TestCase):
    def test_it_delegates_to_the_machine_wide_search(self) -> None:
        with mock.patch(
            "lab_agent.config.find_jlink", return_value="C:/SEGGER/JLink.exe"
        ) as find:
            self.assertEqual("C:/SEGGER/JLink.exe", jlink_module.find_jlink("x"))

        find.assert_called_once_with("x")

    def test_an_explicit_missing_path_is_reported(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            missing = os.path.join(temp_dir, "JLink.exe")
            with self.assertRaises(ConfigError):
                jlink_module.find_jlink(missing)


if __name__ == "__main__":
    unittest.main()
