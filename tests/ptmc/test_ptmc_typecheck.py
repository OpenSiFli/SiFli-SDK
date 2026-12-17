#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Single-tick pin conflicts, unbounded stalls and pipeline diagnostics."""

from __future__ import annotations

import os
import sys
import unittest
from typing import List
from typing import Tuple

HERE = os.path.dirname(os.path.realpath(__file__))
ROOT = os.path.realpath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "tools"))
sys.path.insert(0, HERE)

import ptmc_kernel as k  # noqa: E402

from ptmc import pipeline  # noqa: E402
from ptmc.backend import layout  # noqa: E402
from ptmc.diag import Diagnostic  # noqa: E402
from ptmc.diag import Loc  # noqa: E402
from ptmc.diag import PtmcError  # noqa: E402
from ptmc.kernel import ir  # noqa: E402
from ptmc.kernel import typecheck  # noqa: E402
from ptmc.machine.isa import Reg  # noqa: E402

D = k.in_("d", 4)


def diagnostics(target: ir.Unit) -> List[Diagnostic]:
    try:
        typecheck.check(target)
    except PtmcError as refused:
        return list(refused.diagnostics)
    return []


def codes(target: ir.Unit) -> List[Tuple[str, Loc]]:
    return [(each.code, each.loc) for each in diagnostics(target)]


class StallWithPinTest(unittest.TestCase):
    def unit(self, *effects: ir.Effect, block: bool = True, rx=True) -> ir.Unit:
        channel = k.shift_in("rx", block=block, loc=k.at(3)) if rx else k.shift_out("tx", block=block, loc=k.at(3))
        return k.unit(k.tick(*effects), params=(D, k.out("q", 4), k.out("cs"), channel))

    def test_a_shift_of_a_blocking_channel_with_a_pin_action(self):
        for shift, rx in ((k.sample("d"), True), (k.emit("q", "tx"), False)):
            refused = diagnostics(self.unit(shift, k.high("cs", loc=k.at(5, 9)), rx=rx))
            self.assertEqual([(each.code, each.loc) for each in refused], [("E0602", k.at(5, 9))])
            fifo, name = ("IFIFO", "rx") if rx else ("OFIFO", "tx")
            self.assertEqual(refused[0].message,
                             f"this tick can wait for the {fifo} of `{name}`, and its pin action takes effect only "
                             "in the cycle the wait ends, which the CPU or the DMA decides (P15)")
            self.assertIn("block = false", refused[0].hint)
            self.assertEqual(refused[0].notes[-1].loc, k.at(3))

    def test_the_same_tick_without_block_or_without_the_pin(self):
        self.assertEqual(codes(self.unit(k.sample("d"), k.high("cs"), block=False)), [])
        self.assertEqual(codes(self.unit(k.emit("q", "tx"), k.low("cs"), block=False, rx=False)), [])
        self.assertEqual(codes(self.unit(k.sample("d"))), [])
        self.assertEqual(codes(self.unit(k.high("cs"), k.low("q", 1))), [])


def blink() -> ir.Unit:
    """docs/source/zh_CN/hal/ptm.md:188-191: `IO_PUSH8` and `IO_OUT0_H` in one tick, OUT0 being pin 0 of the group."""
    body = (
        k.reg("y", Reg.Y),
        k.loop(
            k.tick(k.assign("y", 0)),
            k.tick(k.emit("q", "tx", loc=k.at(4, 10)), k.high("q", 0, loc=k.at(4, 22))),
            k.idle(101),
        ),
    )
    return k.unit(*body, params=(k.out("q", 8), k.shift_out("tx")), bind={"q": range(8)})


class WriteConflictTest(unittest.TestCase):
    def test_the_blink_example_of_the_document_is_refused(self):
        refused = diagnostics(blink())
        self.assertEqual([(each.code, each.loc) for each in refused], [("E0603", k.at(4, 22))])
        self.assertIn("CH0", refused[0].message)
        self.assertEqual(refused[0].notes[0].loc, k.at(4, 10))
        self.assertIn("P16", refused[0].message)

    def test_two_pin_actions_on_one_channel(self):
        params = (k.out("q", 4), k.out("cs"), k.out("ck"))
        self.assertEqual(codes(k.unit(k.tick(k.high("cs"), k.low("cs", loc=k.at(5))), params=params)),
                         [("E0603", k.at(5))])
        # two parameters bound to one channel
        self.assertEqual(codes(k.unit(k.tick(k.high("cs"), k.low("ck", loc=k.at(5))), params=params,
                                      bind={"cs": 6, "ck": 6})), [("E0603", k.at(5))])
        self.assertEqual(codes(k.unit(k.tick(k.high("cs"), k.low("ck")), params=params)), [])

    def test_a_pin_action_inside_and_outside_the_group_shifted_out(self):
        params = (k.out("q", 4), k.out("cs"), k.shift_out("tx"))
        bind = {"q": range(8, 12), "cs": 3}
        for pin in range(4):
            self.assertEqual(codes(k.unit(k.tick(k.emit("q"), k.toggle("q", pin, loc=k.at(5))), params=params,
                                          bind=bind)), [("E0603", k.at(5))])
        self.assertEqual(codes(k.unit(k.tick(k.emit("q"), k.high("cs")), params=params, bind=bind)), [])
        self.assertEqual(codes(k.unit(k.tick(k.emit("q"), k.high("cs")), params=params, bind={"q": range(8, 12),
                                                                                             "cs": 10})),
                         [("E0603", k.at(1))])

    def test_a_sample_writes_no_channel(self):
        params = (k.in_("d", 4), k.out("cs"), k.shift_in("rx"))
        self.assertEqual(codes(k.unit(k.tick(k.sample("d"), k.high("cs")), params=params,
                                      bind={"d": range(4), "cs": 0})), [])


class SpaceAndLayoutTest(unittest.TestCase):
    def test_a_shift_of_four_bits_and_a_pin_action_inside_its_group(self):
        params = (k.out("q", 4), k.shift_out("tx"))
        refused = diagnostics(k.unit(k.tick(k.emit("q", loc=k.at(3, 10)), k.high("q", 2, loc=k.at(3, 20))),
                                     params=params, bind={"q": range(4, 8)}))
        self.assertEqual([(each.code, each.loc) for each in refused], [("E0603", k.at(3, 20))])
        self.assertEqual([note.loc for note in refused[0].notes], [k.at(3, 10)])
        self.assertIn("CH6", refused[0].message)

    def test_the_assertion_of_two_cycles_in_the_loop_that_wraps(self):
        def make(cycles):
            body = k.loop(k.let("t"), k.tick(k.high("sck")), k.tick(k.low("sck")), k.static_assert("t", cycles))
            return k.unit(body, params=[k.out("sck")], bind={"sck": 0})

        image = pipeline.build(make(2))
        self.assertEqual(k.hex_words(image), "4C000000 48000000")
        self.assertEqual((image.config.ccr["END0"], image.config.ccr["REP"]), (1, 255))
        with self.assertRaises(PtmcError) as raised:
            pipeline.build(make(3))
        self.assertEqual(raised.exception.codes, ("E0601",))
        self.assertIn("exactly 2 cycles", str(raised.exception))


class PipelineTest(unittest.TestCase):
    def test_the_type_rules_run_before_the_layout(self):
        # 17 words and an assertion that does not hold: the layout, which refuses the size, does not run
        target = k.unit(k.let("t"), *[k.tick()] * 17, k.static_assert("t", 0), place="tcm")
        with self.assertRaises(PtmcError) as raised:
            pipeline.build(target)
        self.assertEqual(raised.exception.codes, ("E0601",))
        with self.assertRaises(PtmcError) as raised:
            layout.lay_out(target)
        self.assertEqual(raised.exception.codes, ("E0401",))

    def test_every_finding_of_the_pass_is_reported(self):
        target = k.unit(k.reg("x", Reg.X), k.tick(k.add("x", 1, loc=k.at(3))), k.let("t"),
                        k.static_assert("t", 1, loc=k.at(4)), k.tick(k.high("q"), k.low("q", loc=k.at(5))),
                        params=[k.out("q")])
        self.assertEqual(codes(target), [("E0603", k.at(5)), ("E0607", k.at(3)), ("E0601", k.at(4))])


if __name__ == "__main__":
    unittest.main()
