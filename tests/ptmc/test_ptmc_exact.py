#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Constant widths, single-instruction restrictions and executable diagnostic hints."""

from __future__ import annotations

import os
import re
import sys
import unittest
from typing import Tuple

HERE = os.path.dirname(os.path.realpath(__file__))
ROOT = os.path.realpath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "tools"))
sys.path.insert(0, HERE)

import ptmc_kernel as k  # noqa: E402

from ptmc import frontend  # noqa: E402
from ptmc import pipeline  # noqa: E402
from ptmc.diag import PtmcError  # noqa: E402
from ptmc.kernel import ir  # noqa: E402
from ptmc.machine.env import RunResult  # noqa: E402
from ptmc.machine.env import ScriptedEnv  # noqa: E402
from ptmc.machine.isa import Op  # noqa: E402
from ptmc.machine.isa import Reg  # noqa: E402
from ptmc.machine.params import Params  # noqa: E402
from ptmc.machine.state import EntryState  # noqa: E402
from ptmc.verify import dynamic  # noqa: E402
from ptmc.verify import structure  # noqa: E402

FILE = "exact.ptm"
SIGNED = Params()
UNSIGNED = Params(add_sign_extends=False)
#: Registers of the programs of :func:`program`: their binding, register and width.
REGS = (("x", "X", 32), ("y", "Y", 32), ("a", "A", 16), ("b", "B", 16))


def program(body: str) -> str:
    regs = "\n".join(f"    pub let {name}: u{bits} in {place}" for name, place, bits in REGS)
    lines = "\n".join(f"    {line}" for line in body.split("; "))
    return f"proc t() {{\n{regs}\n{lines}\n}}\ninstance i = t()\n"


def build(text: str, params: Params = SIGNED):
    unit = frontend.translate(text, FILE, params)
    return unit, pipeline.build(unit, params=params)


def run_both(unit: ir.Unit, image, entry: EntryState, params: Params = SIGNED,
             **script) -> Tuple[RunResult, RunResult]:
    """The results of the source and of the words, which :func:`ptmc.verify.dynamic.compare` finds equal."""
    correspondence = structure.check(image, unit, params)
    scenario = dynamic.Scenario("the run", entry, ScriptedEnv(**script), 64)
    return dynamic.compare(image, unit, correspondence, scenario, params)


def hint_of(error: PtmcError) -> str:
    """The longest text in backquotes of the hint of the first diagnostic: the statements it writes."""
    hint = error.diagnostics[0].hint
    assert hint is not None, error
    return max(re.findall(r"`([^`]+)`", hint), key=len)


def ticks(unit: ir.Unit) -> int:
    """Instructions of a body without control flow."""
    return sum(isinstance(stmt, ir.Tick) for stmt in unit.proc.body)


def refusal(text: str, params: Params = SIGNED) -> PtmcError:
    try:
        build(text, params)
    except PtmcError as error:
        return error
    raise AssertionError(f"accepted:\n{text}")


class MeaningTest(unittest.TestCase):
    def test_immediate_extension_boundaries(self):
        for statement, expected, signed, unsigned in (
            ("x += 0x7FFF", 0x7FFE, 1, 1),
            ("x += 0x8000", 0x7FFF, 2, 1),
            ("x -= 0x8000", 0xFFFF7FFF, 1, 2),
            ("x += 0x10000", 0xFFFF, 2, 2),
            ("x = -1", 0xFFFFFFFF, 1, 2),
            ("x = 0xFFFF", 0xFFFF, 1, 1),
        ):
            for params, count in ((SIGNED, signed), (UNSIGNED, unsigned)):
                with self.subTest(statement=statement, sign_extends=params.add_sign_extends):
                    unit, image = build(program(statement), params)
                    self.assertEqual(ticks(unit), count)
                    for result in run_both(unit, image, EntryState(x=0xFFFFFFFF), params):
                        self.assertEqual(result.final.x, expected)


class RefusalTest(unittest.TestCase):
    def test_the_message_says_what_the_machine_makes_of_the_immediate(self):
        cases = {
            ("x += 0x8000", SIGNED): "the immediate 0x8000 adds -0x8000 to the 32 bit `x`, not 0x8000: ADD sign "
                                     "extends it (P10), so one SET adds -0x8000..0x7fff",
            ("x -= 0x10000", SIGNED): "one SET adds -0x8000..0x7fff to the 32 bit `x`, and this adds -0x10000: ADD "
                                      "sign extends its 16 bit immediate (P10)",
            ("x -= 1", UNSIGNED): "the immediate 0xffff adds 0xffff to the 32 bit `x`, not -0x1: ADD does not sign "
                                  "extend it (P10), so one SET adds 0..0xffff",
            ("x = 0xFFFFFFFF", UNSIGNED): "no SET loads 0xffffffff into the 32 bit `x`: from 0, OR and ADD give "
                                          "0..0xffff, ADD does not sign extend its 16 bit immediate (P10)",
            ("x = 0x12345678", SIGNED): "no SET loads 0x12345678 into the 32 bit `x`: from 0, OR gives 0..0xffff, and "
                                        "ADD, which sign extends its 16 bit immediate (P10), also "
                                        "0xffff8000..0xffffffff",
            ("x &= 0xFF", SIGNED): "AND only changes bits 15..0 of its 32 bit source (P23): the immediate 0xff ANDs "
                                   "with 0xffff00ff, and `& 0xff` also clears bits above them",
            ("x |= 0x12345", SIGNED): "OR takes its 16 bit immediate with zeros above it (P23): it leaves bits 31..16 "
                                      "of the 32 bit `x` as they are, and `| 0x12345` changes some of them",
        }
        for (statement, params), message in cases.items():
            with self.subTest(statement=statement):
                error = refusal(program(f"tick {{ {statement} }}"), params)
                self.assertEqual(error.codes, ("E0819",))
                self.assertEqual(error.diagnostics[0].message, message)
                self.assertEqual(error.diagnostics[0].hint, "outside `tick { }` this assignment is 2 instructions")
                # the position is that of the constant
                self.assertEqual(error.diagnostics[0].loc.line, len(REGS) + 2)
                # outside a tick the same statement is accepted, as two instructions
                unit, _image = build(program(statement), params)
                self.assertEqual(ticks(unit), 2)

    def test_a_constant_that_changes_one_half_fits_a_tick(self):
        for statement, value in (("x |= 0x10000", 0x12355678), ("x &= 0x0000FFFF", 0x5678),
                                 ("x ^= 0xFFFF0000", 0xEDCB5678)):
            with self.subTest(statement=statement):
                unit, image = build(program(f"tick {{ {statement} }}"))
                self.assertEqual(ticks(unit), 1)
                for result in run_both(unit, image, EntryState(x=0x12345678)):
                    self.assertEqual(hex(result.final.x), hex(value))

    def test_a_constant_past_32_bits_fits_nowhere(self):
        for statement in ("x = 1 << 32", "tick { x = 1 << 32 }", "x += -(1 << 31) - 1"):
            with self.subTest(statement=statement):
                error = refusal(program(statement))
                self.assertEqual(error.codes, ("E0806",))
                self.assertIn("does not fit the 32 bits of `x`", error.diagnostics[0].message)

    def test_a_computed_value_in_a_tick(self):
        error = refusal(program("tick { x = (x << 2) + 1 }"))
        self.assertEqual(error.codes, ("E0814",))
        self.assertEqual(error.diagnostics[0].message, "this assignment is 2 instructions, and a tick is one")
        error = refusal("proc t() {\n    tick { mem[0x20000000] = 0x12345 }\n}\ninstance i = t()\n")
        self.assertEqual(error.codes, ("E0814",))

    def test_a_word_for_the_ififo_is_one_set(self):
        fifo = ("proc t(rx: ShiftIn<dir = Right, push_every = 32, block = false>) {\n"
                "    rx.fifo = 0x8000 + 0x8000\n}\ninstance i = t()\n")
        error = refusal(fifo)
        self.assertEqual(error.codes, ("E0821",))
        self.assertEqual(error.diagnostics[0].hint, "build the word in a `u32` variable and push that")

    def test_a_store_of_a_constant_borrows_a_32_bit_register(self):
        unit = frontend.translate("proc t() {\n    mem[0x20000000] = 0xFFFF\n}\ninstance i = t()\n", FILE)
        self.assertEqual(unit.proc.body[0].place, Reg.Y)
        self.assertEqual((unit.proc.body[1].effects[0].op, unit.proc.body[1].effects[0].imm), (Op.OR, 0xFFFF))
        unit, image = build("proc t() {\n    mem[0x20000000] = 0x12345\n}\ninstance i = t()\n")
        self.assertEqual(ticks(unit), 3)
        for result in run_both(unit, image, EntryState()):
            stores = [(obs.bus.addr, obs.bus.data) for obs in result.trace if obs.bus is not None]
            self.assertEqual(stores, [(0x20000000, 0x12345)])


class WideLoadHintTest(unittest.TestCase):
    """The hint of E0203 for a constant past 16 bits writes statements that build and load it."""

    def test_a_kernel_update_of_a_32_bit_register(self):
        with self.assertRaises(PtmcError) as raised:
            pipeline.build(k.unit(k.reg("x", k.Reg.X, pub=True), k.tick(k.assign("x", 0x10000))))
        self.assertEqual(raised.exception.codes, ("E0203",))
        self.assertEqual(raised.exception.diagnostics[0].hint, "load it in steps: `x = 0x1; x <<= 16`")
        unit, image = build(program(hint_of(raised.exception)))
        for result in run_both(unit, image, EntryState(x=0xFFFFFFFF)):
            self.assertEqual(result.final.x, 0x10000)

    def test_a_16_bit_register(self):
        error = refusal(program("a = 0x12345"))
        self.assertEqual(error.codes, ("E0203",))
        self.assertEqual(error.diagnostics[0].hint, "`a` holds 16 bits; load the value into a `u32` binding `w` in "
                                                    "steps: `w = 0x1; w <<= 16; w |= 0x2345`")
        written = hint_of(error)
        text = ("proc t() {\n    pub let w: u32 in X\n" + "".join(f"    {line}\n" for line in written.split("; "))
                + "}\ninstance i = t()\n")
        unit, image = build(text)
        for result in run_both(unit, image, EntryState(x=0xFFFFFFFF)):
            self.assertEqual(result.final.x, 0x12345)

    def test_no_hint_for_an_operation_other_than_a_load(self):
        self.assertIsNone(refusal(program("a |= 0x10000")).diagnostics[0].hint)

    def test_the_message_gives_the_constant_of_the_source(self):
        # `-` adds the negated constant; the message does not
        for statement, message in (("a -= 0x10000", "the constant 0x10000 does not fit the 16 bits of SET"),
                                   ("a += 0x10000", "the immediate 0x10000 does not fit the 16 bits of SET"),
                                   ("a &= -0x8001", "the immediate -0x8001 does not fit the 16 bits of SET")):
            with self.subTest(statement=statement):
                error = refusal(program(statement))
                self.assertEqual(error.codes, ("E0203",))
                self.assertEqual(error.diagnostics[0].message, message)


if __name__ == "__main__":
    unittest.main()
