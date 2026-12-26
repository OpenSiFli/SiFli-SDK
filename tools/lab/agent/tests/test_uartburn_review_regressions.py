# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Regression tests for UARTburn package validation and executable lookup."""

import os
import subprocess
import unittest
from unittest import mock

from _support import LabTestCase

from lab.agent.errors import TransportError
from lab.agent.transport import uartburn
from lab.runner.errors import FirmwareError


class TestUartburnReviewRegressions(LabTestCase):
    def setUp(self):
        super().setUp()
        self.build = self.mkdir("build")
        self.write("build/downfile.ini", "[FILE_INFO]\nDEV_TYPE=SF32LB52\nFILE_NAME_1=main.bin\n")
        self.write("build/main.bin", "image")
        self.transport = uartburn.UartburnTransport("COM3", uartburn_exe="ImgDownUart.exe")

    def test_cross_drive_commonpath_error_becomes_firmware_error(self):
        with mock.patch.object(uartburn.os.path, "commonpath", side_effect=ValueError("different drives")):
            with self.assertRaisesRegex(FirmwareError, "escapes package") as caught:
                self.transport.command(self.build)
        self.assertIsInstance(caught.exception.__cause__, ValueError)

    def test_outside_package_and_missing_images_are_rejected(self):
        with mock.patch.object(uartburn.os.path, "commonpath", return_value="outside"):
            with self.assertRaisesRegex(FirmwareError, "escapes package"):
                self.transport.command(self.build)
        os.remove(os.path.join(self.build, "main.bin"))
        with self.assertRaisesRegex(FirmwareError, "image is missing"):
            self.transport.command(self.build)

    def test_executable_name_is_resolved_from_path(self):
        executable = self.write("bin/ImgDownUart.exe", "placeholder")
        os.chmod(executable, 0o755)
        with mock.patch.dict(os.environ, {"PATH": os.path.dirname(executable)}):
            with mock.patch.object(uartburn.subprocess, "run") as run:
                run.return_value = subprocess.CompletedProcess([], 0, b"flashed", b"")
                self.assertEqual(self.transport.flash(self.build), "flashed")
        self.assertEqual(run.call_args.args[0][0], executable)
        self.assertEqual(run.call_args.kwargs["cwd"], self.build)

    def test_explicit_executable_path_is_preserved(self):
        executable = self.write("bin/ImgDownUart.exe", "placeholder")
        self.transport.uartburn_exe = executable
        with mock.patch.object(uartburn.subprocess, "run") as run:
            run.return_value = subprocess.CompletedProcess([], 0, b"", b"")
            self.transport.flash(self.build)
        self.assertEqual(run.call_args.args[0][0], executable)

    def test_missing_executable_does_not_start_process(self):
        self.transport.uartburn_exe = os.path.join(self.build, "missing-ImgDownUart.exe")
        with mock.patch.object(uartburn.subprocess, "run") as run:
            with self.assertRaisesRegex(TransportError, "executable not found"):
                self.transport.flash(self.build)
        run.assert_not_called()


if __name__ == "__main__":
    unittest.main()
