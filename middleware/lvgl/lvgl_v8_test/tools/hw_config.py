# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Hardware connection configuration for the LVGL v8 test, shared by all python scripts under tools/.

To switch to another test machine just change this file; each script's --port/--baud/--relay
command-line options can still temporarily override the values here.

Usage::

    import hw_config
    cli = BenchClient(port=hw_config.SERIAL_PORT, baud=hw_config.SERIAL_BAUD)
    relay = RelayReset(hw_config.RELAY_PORT, baud=hw_config.RELAY_BAUD,
                       channel=hw_config.RELAY_CHANNEL)
"""

# board used by `scons --board=<BOARD>`; also locates project/build_<BOARD>/output/main.bin,
# so the report can record which firmware binary and which resolved .config produced the numbers
BOARD = "sf32lb58-lcd_a128r32n1_qspi_hcpu"
CHIP = "SF32LB58X"

# board console serial port (console port of the CH342 composite device)
SERIAL_PORT = "COM21"
SERIAL_BAUD = 1000000

# serial relay, protocol see lvgl_v8_collect.RelayReset (4-byte frame A0 <ch> <op> <sum>)
RELAY_PORT = "COM3"     # CH340 driving the relay board
RELAY_BAUD = 9600
RELAY_CHANNEL = 1   # channel wired to the board power, pulse = power-cycle reset
