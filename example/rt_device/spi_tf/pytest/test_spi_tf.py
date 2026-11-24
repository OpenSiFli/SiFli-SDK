# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0

"""Command-line checks for example/rt_device/spi_tf."""

import pytest

PROMPT = r"msh [^>\n]*>"

STATE: dict = {}

def _require(key):
    if not STATE.get(key):
        pytest.skip(f"the {key} step did not run")

def _drain(dut, timeout=30):
    """Consume the shell prompt left by the previous command."""
    dut.expect(PROMPT, timeout=timeout)

def test_shell_is_alive(dut):
    dut.send_line("")
    dut.expect(PROMPT, timeout=30)
    STATE["shell"] = True

def test_sd_configuration(dut):
    """sd_optimize reports a card and an SPI configuration, not an error."""
    _require("shell")
    dut.send_line("sd_optimize")
    dut.expect(r"SD Card Configuration", timeout=30)
    dut.expect(r"SD Card Type: (MMC|SDHC|SD V1\.x|SD V2\.0|Unknown)", timeout=30)
    dut.expect(r"Block Size: \d+ bytes", timeout=30)
    dut.expect(r"SPI Device Flags: 0x[0-9A-Fa-f]{4}", timeout=30)
    dut.expect(r"DMA RX: (ENABLED|DISABLED)", timeout=30)
    line = dut.expect(r"Buffer Address: 0x[0-9A-Fa-f]+", timeout=30)
    address = int(line.rsplit("0x", 1)[1], 16)
    assert address and address % 512 == 0, (
        f"the SD buffer sits at {address:#x}, which is not a 512-byte aligned address")
    dut.expect(r"Buffer Size: 64 KB", timeout=30)
    _drain(dut)
    STATE["config"] = True

def test_write_file(dut):
    """fs_write create a 1 MB file and reports its average speed."""
    _require("shell")
    dut.send_line("fs_write /test.dat 1")
    dut.expect(r"Write Speed Test", timeout=30)
    dut.expect(r"File: /test\.dat", timeout=30)
    dut.expect(r"Size: 1 MB", timeout=30)
    dut.expect(r"Buffer: 64 KB", timeout=30)
    dut.expect(r"Write Test Results", timeout=180)
    dut.expect(r"Total bytes: 1048576 \(1 MB\)", timeout=30)
    dut.expect(r"Average speed: \d+\.\d+ MB/s", timeout=30)
    _drain(dut)
    STATE["written"] = True

def test_read_file(dut):
    """fs_read returns the same byte count the write reported."""
    _require("written")
    dut.send_line("fs_read /test.dat 1")
    dut.expect(r"Read Speed Test", timeout=30)
    dut.expect(r"Read Test Results", timeout=180)
    dut.expect(r"Total bytes: 1048576 \(1 MB\)", timeout=30)
    dut.expect(r"Average speed: \d+\.\d+ MB/s", timeout=30)
    _drain(dut)
