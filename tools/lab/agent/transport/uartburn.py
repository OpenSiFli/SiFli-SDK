# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""UART firmware download transport using ImgDownUart.exe."""

from __future__ import annotations

import locale
import logging
import os
import shutil
import subprocess
from typing import List
from typing import Optional

from lab.runner.firmware import read_uartburn_ini
from lab.runner.platforms import REPOSITORY_ROOT

from ..errors import TransportError
from lab.runner.errors import FirmwareError
from .sftool import normalize_uart_port


_LOG = logging.getLogger(__name__)


class UartburnTransport:
    """Flashes the package described by its ``downfile.ini`` file."""

    def __init__(
        self,
        port: str,
        baud: int = 1000000,
        uartburn_exe: Optional[str] = None,
        timeout: float = 300.0,
        log_path: Optional[str] = None,
        sdk_root: Optional[str] = None,
    ) -> None:
        self.port = normalize_uart_port(str(port))
        self.baud = baud
        self.uartburn_exe = uartburn_exe or os.path.join(
            sdk_root or REPOSITORY_ROOT, "tools", "uart_download", "ImgDownUart.exe"
        )
        self.timeout = timeout
        self.log_path = log_path

    def command(self, build_dir: str) -> List[str]:
        """Build the exact downloader command after validating package inputs."""
        ini_path = os.path.join(build_dir, "downfile.ini")
        if not os.path.isfile(ini_path):
            raise FirmwareError(f'No downfile.ini in "{build_dir}"')
        device, images = read_uartburn_ini(ini_path)
        for image in images:
            image_path = os.path.normpath(os.path.join(build_dir, image.replace("\\", os.sep)))
            root = os.path.abspath(build_dir)
            try:
                common = os.path.commonpath((root, os.path.abspath(image_path)))
            except ValueError as exc:
                raise FirmwareError(f"downfile.ini image escapes package: {image}") from exc
            if common != root:
                raise FirmwareError(f"downfile.ini image escapes package: {image}")
            if not os.path.isfile(image_path):
                raise FirmwareError(f'downfile.ini image is missing: "{image}"')
        return [
            self.uartburn_exe,
            "--func", "0",
            "--port", self.port,
            "--baund", str(self.baud),
            "--device", device,
            "--loadram", "1",
            "--verify",
            "--postact", "1",
            "--file", "downfile.ini",
            "--showtype", "1",
            *(["--log", self.log_path] if self.log_path else []),
        ]

    def flash(self, build_dir: str) -> str:
        command = self.command(build_dir)
        executable = self.uartburn_exe
        if not os.path.dirname(executable):
            executable = shutil.which(executable)
        if not executable or not os.path.isfile(executable):
            raise TransportError(f'ImgDownUart executable not found: "{self.uartburn_exe}"')
        command[0] = os.path.abspath(executable)
        _LOG.info(
            "Running ImgDownUart: cwd=%s command=%s",
            build_dir,
            subprocess.list2cmdline(command),
        )
        try:
            completed = subprocess.run(
                command,
                capture_output=True,
                timeout=self.timeout,
                cwd=build_dir,
                check=False,
            )
        except FileNotFoundError as exc:
            raise TransportError(f"ImgDownUart executable not found: {self.uartburn_exe}") from exc
        except subprocess.TimeoutExpired as exc:
            raise TransportError(
                f"ImgDownUart timed out after {self.timeout:.0f}s on {self.port}"
            ) from exc
        encoding = locale.getpreferredencoding(False) or "utf-8"
        stdout = completed.stdout or b""
        stderr = completed.stderr or b""
        if isinstance(stdout, bytes):
            stdout = stdout.decode(encoding, errors="replace")
        if isinstance(stderr, bytes):
            stderr = stderr.decode(encoding, errors="replace")
        output = stdout + stderr
        if completed.returncode != 0:
            raise TransportError(
                f"ImgDownUart failed (exit {completed.returncode}):\n{output.strip()}"
            )
        return output
