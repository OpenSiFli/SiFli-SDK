# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""The i2c master/slave exchange, asserted on both ends.

A paired run: ``dut`` is a mapping keyed by the roles the testcase declared, so
each end is read through its own console and its own forward-only cursor. The
slave is proven up first -- by answering a transfer, which is the behaviour the
master needs rather than a boot message that may predate the console -- and then
a fresh exchange is asserted on both sides.

The master loops its exchange every two seconds. ``reset()`` starts a fresh
observation window, and on a bench with a probe it also reboots the board; on a
bench whose reset is the UART download the boards booted when they were flashed
and the loop is already running, which is why the readiness claim is a transfer
rather than a banner.
"""

from __future__ import annotations

#: How long to wait for one exchange, in seconds.
EXCHANGE_TIMEOUT = 30

MASTER_SENT = r"Slave Receive Success, data: 0x11  0x22  0x33  0x44"
SLAVE_SENT = r"Master receive success, data: 0xAA 0xBB 0xCC 0xDD"


def test_slave_answers(dut):
    """The slave is ready: it answered a transfer from the looping master."""
    dut["slave"].expect(MASTER_SENT, timeout=EXCHANGE_TIMEOUT)


def test_exchange(dut):
    master = dut["master"]
    slave = dut["slave"]

    master.reset()
    # Both ends start a fresh window: the master loops every two seconds and
    # the slave's console already holds answers to earlier exchanges, so
    # without this the slave's assertions could be met by stale output.
    slave.drain()
    master.expect(r"Master transmit success!", timeout=EXCHANGE_TIMEOUT)
    master.expect(SLAVE_SENT, timeout=EXCHANGE_TIMEOUT)
    slave.expect(MASTER_SENT, timeout=EXCHANGE_TIMEOUT)
    slave.expect(r"Slave Transmit Success!", timeout=EXCHANGE_TIMEOUT)
