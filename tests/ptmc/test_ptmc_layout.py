#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Instruction encoding, jump targets, source positions and TCM limits."""

from __future__ import annotations

import os
import sys
import unittest
from typing import List
from typing import Optional
from typing import Tuple

HERE = os.path.dirname(os.path.realpath(__file__))
ROOT = os.path.realpath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "tools"))
sys.path.insert(0, HERE)

import ptmc_corpus  # noqa: E402
import ptmc_kernel as k  # noqa: E402
import ptmc_programs  # noqa: E402

from ptmc import pipeline  # noqa: E402
from ptmc.backend import layout  # noqa: E402
from ptmc.backend.layout import Image  # noqa: E402
from ptmc.backend.layout import Origin  # noqa: E402
from ptmc.backend.layout import Role  # noqa: E402
from ptmc.diag import PtmcError  # noqa: E402
from ptmc.kernel import atom  # noqa: E402
from ptmc.kernel import ir  # noqa: E402
from ptmc.kernel import rules  # noqa: E402
from ptmc.kernel import validate  # noqa: E402
from ptmc.kernel.rules import Ending  # noqa: E402
from ptmc.machine import isa  # noqa: E402
from ptmc.machine.env import Finished  # noqa: E402
from ptmc.machine.env import Unfinished  # noqa: E402
from ptmc.machine.isa import Cond  # noqa: E402
from ptmc.machine.isa import Op  # noqa: E402
from ptmc.machine.isa import Out  # noqa: E402
from ptmc.machine.isa import OutAct  # noqa: E402
from ptmc.machine.isa import Reg  # noqa: E402
from ptmc.machine.isa import Rel  # noqa: E402
from ptmc.machine.isa import Shift  # noqa: E402
from ptmc.machine.isa import ShiftDir  # noqa: E402
from ptmc.machine.isa import WaitSrc  # noqa: E402
from ptmc.machine.state import EntryState  # noqa: E402

#: p is IN0 and r is IN1 of the core, q its OUT0, e is EVT5.
PARAMS = (k.in_("p"), k.in_("r"), k.out("q"), k.event("e"))
BIND = {"e": 5}
REGS = (k.reg("x", Reg.X, pub=True), k.reg("y", Reg.Y, pub=True))

P_HIGH = k.level("p", 1)
R_LOW = k.level("r", 0)
GREATER = k.compare("x", Cond.GT, "y")
NOP = isa.Wait(WaitSrc.TRIG0, 0, 0)


def s(value: int) -> ir.Tick:
    """``tick { x = value }``, an instruction that can be told from the others."""
    return k.tick(k.assign("x", value))


def SET(value: int) -> isa.Set:
    return isa.Set(Reg.X, Reg.ZERO, Op.ADD, value)


def JMP(offset: int, rn=Reg.ZERO, cond: Cond = Cond.EQ, rm: Reg = Reg.ZERO) -> isa.Jmp:
    """JMP by ``offset`` words from itself; without a condition it is always taken."""
    return isa.Jmp(Rel(offset), rn, cond, rm)


def build(*body: ir.Stmt, window: int = 16, place: Optional[str] = None) -> Image:
    return pipeline.build(k.unit(*REGS, *body, params=PARAMS, bind=BIND, place=place), window)


def instructions(*body: ir.Stmt) -> List[isa.Instruction]:
    return list(build(*body).instructions)


def end(image: Image) -> Tuple[Ending, int, int]:
    return image.shape.ending, image.config.ccr["REP"], image.config.ccr["END0"]


class IfTest(unittest.TestCase):
    def test_an_arm_is_jumped_over_with_the_negation(self):
        self.assertEqual(instructions(s(0), k.if_(P_HIGH, [s(1), s(2)]), s(9)),
                         [SET(0), JMP(3, 0, Cond.EQCH, Reg.ZERO), SET(1), SET(2), SET(9)])
        self.assertEqual(instructions(s(0), k.if_(R_LOW, [s(1)]), s(9)),
                         [SET(0), JMP(2, 1, Cond.EQCH, Reg.ALL1), SET(1), SET(9)])
        self.assertEqual(instructions(s(0), k.if_(k.level(ir.EventRef("e"), 1), [s(1)]), s(9)),
                         [SET(0), JMP(2, 5, Cond.EQEVT, Reg.ZERO), SET(1), SET(9)])
        self.assertEqual(instructions(s(0), k.if_(k.compare("x", Cond.EQ, "y"), [s(1)]), s(9)),
                         [SET(0), JMP(2, Reg.X, Cond.NEQ, Reg.Y), SET(1), SET(9)])
        self.assertEqual(instructions(s(0), k.if_(k.compare("y", Cond.NEQ, k.ZERO), [s(1)]), s(9)),
                         [SET(0), JMP(2, Reg.Y, Cond.EQ, Reg.ZERO), SET(1), SET(9)])

    def test_a_condition_without_a_negation_jumps_to_its_arm(self):
        self.assertEqual(instructions(s(0), k.if_(GREATER, [s(1), s(2)]), s(9)),
                         [SET(0), JMP(2, Reg.X, Cond.GT, Reg.Y), JMP(3), SET(1), SET(2), SET(9)])
        self.assertEqual(instructions(s(0), k.if_(k.compare("y", Cond.EQDEC, k.ZERO), [s(1)]), s(9)),
                         [SET(0), JMP(2, Reg.Y, Cond.EQDEC, Reg.ZERO), JMP(2), SET(1), SET(9)])

    def test_two_arms(self):
        self.assertEqual(instructions(s(0), k.if_(P_HIGH, [s(1)], [s(2), s(3)]), s(9)),
                         [SET(0), JMP(3, 0, Cond.EQCH, Reg.ZERO), SET(1), JMP(3), SET(2), SET(3), SET(9)])
        # the else arm comes first when the condition has no negation
        self.assertEqual(instructions(s(0), k.if_(GREATER, [s(1)], [s(2), s(3)]), s(9)),
                         [SET(0), JMP(4, Reg.X, Cond.GT, Reg.Y), SET(2), SET(3), JMP(2), SET(1), SET(9)])

    def test_a_then_arm_without_words_is_jumped_to_with_the_condition_itself(self):
        self.assertEqual(instructions(s(0), k.if_(P_HIGH, [], [s(2), s(3)]), s(9)),
                         [SET(0), JMP(3, 0, Cond.EQCH, Reg.ALL1), SET(2), SET(3), SET(9)])
        self.assertEqual(instructions(s(0), k.if_(GREATER, [k.idle(0)], [s(2)]), s(9)),
                         [SET(0), JMP(2, Reg.X, Cond.GT, Reg.Y), SET(2), SET(9)])
        self.assertEqual(instructions(s(0), k.if_(k.compare("y", Cond.NEQDEC, k.ZERO)), s(9)),
                         [SET(0), JMP(1, Reg.Y, Cond.NEQDEC, Reg.ZERO), SET(9)])

    def test_each_arm_runs_when_its_condition_holds(self):
        # p is CH0; y is 5 at the start, so x > y only once x was set above it
        cases = [
            (k.if_(P_HIGH, [s(1)], [s(2)]), 1, 2),
            (k.if_(R_LOW, [s(1)], [s(2)]), 1, 1),
            (k.if_(P_HIGH, [s(1)]), 1, 9),
            (k.if_(P_HIGH, [], [s(2)]), 9, 2),
            (k.if_(k.compare("y", Cond.GT, "x"), [s(1)], [s(2)]), 1, 1),
            (k.if_(k.compare("x", Cond.GT, "y"), [s(1)], [s(2)]), 2, 2),
            (k.if_(k.compare("y", Cond.GT, "x"), [s(1)]), 1, 1),
            (k.if_(k.compare("x", Cond.GT, "y"), [s(1)]), 9, 9),
        ]
        for stmt, when_high, when_low in cases:
            image = build(s(9), stmt, k.idle(1))
            for pins, expected in ((0b01, when_high), (0b00, when_low)):
                result = k.run(image, entry=EntryState(y=10), pins=pins)
                self.assertIsInstance(result.outcome, Finished, stmt)
                self.assertEqual(result.final.x, expected, (stmt, pins))


class LoopTest(unittest.TestCase):
    def test_a_loop_jumps_back_and_its_break_and_continue_are_one_jump_each(self):
        image = build(s(0), k.loop(k.if_(P_HIGH, [k.brk()]), k.if_(R_LOW, [k.cont()]), s(1)), s(9))
        self.assertEqual(list(image.instructions), [
            SET(0),
            JMP(4, 0, Cond.EQCH, Reg.ALL1),   # break: to the SET after the loop
            JMP(-1, 1, Cond.EQCH, Reg.ZERO),  # continue: to the head of the loop
            SET(1),
            JMP(-3),
            SET(9),
        ])
        self.assertEqual(end(image), (Ending.LAST, 0, 5))

    def test_no_jump_passes_over_the_else_arm_when_the_then_arm_leaves(self):
        with_break = instructions(s(0), k.loop(k.if_(P_HIGH, [s(1), k.brk()], [s(2)])), s(9))
        self.assertEqual(with_break, [
            SET(0),
            JMP(3, 0, Cond.EQCH, Reg.ZERO),
            SET(1),
            JMP(3),                           # the break; nothing passes over the else arm
            SET(2),
            JMP(-4),
            SET(9),
        ])
        general = instructions(s(0), k.loop(k.if_(P_HIGH, [s(1), s(3)], [s(2)]), k.if_(R_LOW, [k.brk()])), s(9))
        self.assertEqual(general[1:5], [JMP(4, 0, Cond.EQCH, Reg.ZERO), SET(1), SET(3), JMP(2)])

    def test_a_forever_loop_whose_body_leaves_has_no_jump_back(self):
        self.assertEqual(instructions(s(0), k.loop(s(1), k.if_(P_HIGH, [k.brk()], [k.cont()])), s(9)), [
            SET(0),
            SET(1),
            JMP(2, 0, Cond.EQCH, Reg.ZERO),
            JMP(2),                           # break
            JMP(-3),                          # continue
            SET(9),
        ])

    def test_a_while_loop_tests_at_its_end_and_continue_goes_to_the_test(self):
        # the counter is B: EQDEC / NEQDEC decrement A and B only (P29)
        body = (s(0), k.loop(s(1), k.if_(P_HIGH, [k.cont()]), s(2), while_=k.compare("n", Cond.NEQDEC, k.ZERO)), s(9))
        image = pipeline.build(k.unit(*REGS, k.reg("n", Reg.B, pub=True), *body, params=PARAMS, bind=BIND), 16)
        self.assertEqual(list(image.instructions), [
            SET(0),
            SET(1),
            JMP(2, 0, Cond.EQCH, Reg.ALL1),
            SET(2),
            JMP(-3, Reg.B, Cond.NEQDEC, Reg.ZERO),
            SET(9),
        ])
        # p high: three rounds of the SET at 1 and none of the one at 3, then n is 0 and the loop ends
        result = k.run(image, entry=EntryState(b=2), pins=1)
        self.assertEqual([at for _tick, at in result.starts], [0, 1, 2, 4, 1, 2, 4, 1, 2, 4, 5])

    def test_the_loop_that_wraps_has_no_jump_and_continue_goes_to_address_0(self):
        image = build(k.loop(s(1), k.if_(P_HIGH, [k.cont()]), s(2)))
        self.assertEqual(list(image.instructions), [SET(1), JMP(-1, 0, Cond.EQCH, Reg.ALL1), SET(2)])
        self.assertEqual(end(image), (Ending.WRAP, 255, 2))
        self.assertEqual(image.shape.wrapped, (2,))

    def test_a_break_leaves_the_loop_it_is_written_in(self):
        image = build(k.loop(s(1), k.loop(k.if_(P_HIGH, [k.brk()]), s(2)), s(3)))
        self.assertEqual(list(image.instructions), [SET(1), JMP(3, 0, Cond.EQCH, Reg.ALL1), SET(2), JMP(-2), SET(3)])
        self.assertEqual(end(image), (Ending.WRAP, 255, 4))

    def test_a_loop_of_one_instruction_is_the_instruction_and_a_jump(self):
        image = build(s(0), k.loop(s(1)))
        self.assertEqual(list(image.instructions), [SET(0), SET(1), JMP(-1)])
        self.assertEqual(end(image), (Ending.NEVER, 0, 0))


class EndTest(unittest.TestCase):
    def test_the_end_marker_is_an_empty_tick_after_the_last_instruction(self):
        image = build(s(1))
        self.assertEqual(list(image.instructions), [SET(1), NOP])
        self.assertEqual(end(image), (Ending.MARKER, 0, 1))
        image = build(s(0), k.loop(s(1), while_=P_HIGH))
        self.assertEqual(list(image.instructions), [SET(0), SET(1), JMP(-1, 0, Cond.EQCH, Reg.ALL1), NOP])
        self.assertEqual(end(image), (Ending.MARKER, 0, 3))

    def test_a_jump_past_the_last_statement_lands_on_the_end_marker(self):
        image = build(s(0), k.if_(P_HIGH, [s(1)]))
        self.assertEqual(list(image.instructions), [SET(0), JMP(2, 0, Cond.EQCH, Reg.ZERO), SET(1), NOP])
        for pins, expected in ((1, 1), (0, 0)):
            result = k.run(image, pins=pins)
            self.assertEqual((result.outcome, result.final.x), (Finished(4 if pins else 3), expected))

    def test_a_proc_that_ends_in_a_tick_has_no_marker(self):
        image = build(s(0), k.wait("p", 1))
        self.assertEqual(list(image.instructions), [SET(0), isa.Wait(WaitSrc.IN0, 1, 0)])
        self.assertEqual(end(image), (Ending.LAST, 0, 1))


class InstructionTest(unittest.TestCase):
    """A tick and a wait as an instruction, with the numbers the core gives the channels."""

    #: d is IN0..IN7 from CH4, strobe is CH2; q4 is OUT0..OUT3 from CH8, cs is CH5; events 1 and 3.
    PARAMS = (k.in_("d", 8), k.in_("strobe"), k.out("q4", 4), k.out("cs"), k.shift_in("rx"), k.shift_out("tx"),
              k.event("e1"), k.event("e3"))
    BIND = {"d": range(4, 12), "strobe": 2, "q4": range(8, 12), "cs": 5, "e1": 1, "e3": 3}

    @staticmethod
    def lay_out(unit: ir.Unit) -> Image:
        """``unit`` laid out without the type rules: its bindings sit in X and Y next to the shift channels."""
        validate.check(unit)
        rules.check(unit.proc)
        atom.check(unit)
        return layout.lay_out(unit)

    def one(self, stmt: ir.Stmt) -> isa.Instruction:
        """The instruction of ``stmt`` in a proc that shifts ``d`` in and ``q4`` out: IBASE is 4 and OBASE 8."""
        shifts = (k.tick(k.sample("d")), k.tick(k.emit("q4")))
        image = self.lay_out(k.unit(*REGS, *shifts, stmt, k.idle(1), params=self.PARAMS, bind=self.BIND))
        self.assertEqual((image.config.icr["IBASE"], image.config.ocr["OBASE"]), (4, 8))
        return image.instructions[2]

    def test_a_tick(self):
        table = [
            (k.idle(5), isa.Wait(WaitSrc.TRIG0, 0, 4)),
            (k.tick(k.update("y", "x", Op.XOR, 0xA5A5)), isa.Set(Reg.Y, Reg.X, Op.XOR, 0xA5A5)),
            (k.tick(k.clear()), isa.Set(Reg.Y, Reg.ZERO, Op.ADD, 0)),
            (k.tick(k.set_events("e1", "e3")), isa.Set(Reg.EVTS, Reg.ZERO, Op.OR, 0b1010)),
            (k.tick(k.update(ir.Fifo("rx"), "x", Op.ADD, 0)), isa.Set(Reg.FIFO, Reg.X, Op.ADD, 0)),
            (k.tick(k.sample("d"), hold=2), isa.Io(Shift(ShiftDir.PULL, 8), None, None, 2)),
            (k.tick(k.emit("q4")), isa.Io(Shift(ShiftDir.PUSH, 4))),
            # cs is CH5: output 13 of the core
            (k.tick(k.emit("q4"), k.high("cs"), k.low("q4", 2), hold=63),
             isa.Io(Shift(ShiftDir.PUSH, 4), Out(13, OutAct.H), Out(2, OutAct.L), 63)),
            (k.tick(k.toggle("q4", 3)), isa.Io(om=Out(3, OutAct.R))),
            (k.tick(k.load("x", 0x20000000)), isa.Ldm(Reg.X, 0x20000000)),
            (k.tick(k.store("y", 0x20000004)), isa.Stm(Reg.Y, 0x20000004)),
            (k.tick(k.load("y", -4, base="x")), isa.Ldr(Reg.Y, Reg.X, -4)),
            (k.tick(k.store("x", 8, base="y")), isa.Str(Reg.X, Reg.Y, 8)),
        ]
        for stmt, expected in table:
            self.assertEqual(self.one(stmt), expected, stmt)

    def test_a_wait(self):
        table = [
            # strobe is CH2: input 14 of the core
            (k.wait("strobe", 1), isa.Wait(WaitSrc.IN14, 1, 0)),
            (k.wait(ir.PinRef("d", 7), 0, hold=65535), isa.Wait(WaitSrc.IN7, 0, 65535)),
            (k.wait(ir.EventRef("e3"), 1), isa.Wait(WaitSrc.EVT3, 1, 0)),
            (k.wait(ir.Trigger(127), 0, hold=3), isa.Wait(WaitSrc.TRIG127, 0, 3)),
            (k.wait(ir.Pad(7), 1), isa.Wait(WaitSrc.PA07, 1, 0)),
            (k.wait(ir.Pad(79), 0), isa.Wait(WaitSrc.PA79, 0, 0)),
            (k.wait(ir.FifoFlag("rx", ir.Flag.FULL), 0), isa.Wait(WaitSrc.IFULL, 0, 0)),
            (k.wait(ir.FifoFlag("tx", ir.Flag.EMPTY), 1), isa.Wait(WaitSrc.OEMPTY, 1, 0)),
        ]
        for stmt, expected in table:
            self.assertEqual(self.one(stmt), expected, stmt)

    def test_a_jump_tests_the_number_the_core_gives_the_pin(self):
        unit = k.unit(*REGS, k.tick(k.sample("d")), k.if_(k.level("strobe", 1), [s(1)]), k.idle(1),
                      params=self.PARAMS, bind=self.BIND)
        self.assertEqual(self.lay_out(unit).instructions[1], JMP(2, 14, Cond.EQCH, Reg.ZERO))

    def test_a_proc_that_shifts_nothing_numbers_the_channels_from_0(self):
        unit = k.unit(k.wait("strobe", 1), k.tick(k.toggle("q4", 3), k.high("cs")), params=self.PARAMS, bind=self.BIND)
        image = pipeline.build(unit)
        self.assertEqual(list(image.instructions),
                         [isa.Wait(WaitSrc.IN2, 1, 0), isa.Io(om=Out(11, OutAct.R), on=Out(5, OutAct.H))])

    def test_the_words_are_the_encoded_instructions(self):
        image = build(s(0x1234), k.tick(k.update("y", "x", Op.ADD, 1)))
        # example/hal/ptm/ptm_macro/src/main.c:46-47
        self.assertEqual(k.hex_words(image), "360F1234 36100001")
        self.assertEqual(image.words, tuple(isa.encode(instruction) for instruction in image.instructions))


class ImageTest(unittest.TestCase):
    def test_every_word_of_the_dvp_program_has_its_source(self):
        image = pipeline.build(ptmc_corpus.dvp())
        self.assertEqual([(origin.loc.origin[1], origin.role) for origin in image.origins], [
            (16, Role.STEP), (17, Role.STEP), (17, Role.STEP), (19, Role.STEP), (19, Role.STEP),
            (20, Role.TEST), (21, Role.TEST), (23, Role.STEP), (18, Role.BACK), (25, Role.STEP),
        ])
        # a word that comes from an inlined function keeps its position there and the call it came through
        second = image.origins[2].loc
        self.assertEqual((second.line, second.col), (8, 5))
        self.assertEqual([(call.callee, call.line, call.col) for call in second.calls], [("fall", 17, 9)])
        self.assertEqual(image.origins[5].loc.origin, ("cam.ptm", 20, 13))

    def test_an_address_leads_back_to_its_statement(self):
        cond = k.compare("y", Cond.NEQDEC, k.ZERO, loc=k.at(6, 9))
        body = (
            k.tick(k.assign("x", 0), loc=k.at(2)),
            k.loop(
                k.if_(GREATER, [k.tick(loc=k.at(4, 5))], [k.cont(loc=k.at(5, 5))], loc=k.at(3)),
                k.brk(loc=k.at(5, 20)),
                while_=cond, loc=k.at(3, 1)),
        )
        proc = k.proc(*REGS, *body, end=k.at(7))
        image = pipeline.build(ir.Unit(proc, k.instance(proc)))
        # the loop is statement 3 of the body, after the two declarations and the tick
        self.assertEqual(list(image.origins), [
            Origin((2,), Role.STEP, k.at(2)),
            Origin((3, 0, 0), Role.TEST, k.at(3)),
            Origin((3, 0, 0, 1, 0), Role.CONTINUE, k.at(5, 5)),
            Origin((3, 0, 0, 0, 0), Role.STEP, k.at(4, 5)),
            Origin((3, 0, 1), Role.BREAK, k.at(5, 20)),
            Origin((3,), Role.WHILE, k.at(6, 9)),
            Origin((), Role.END, k.at(7)),
        ])
        for address, origin in enumerate(image.origins[:-1]):
            self.assertEqual(ir.stmt_at(proc.body, origin.path).loc.line, (2, 3, 5, 4, 5, 3)[address])
        self.assertEqual(list(image.instructions), [
            SET(0), JMP(2, Reg.X, Cond.GT, Reg.Y), JMP(3), NOP, JMP(2), JMP(-4, Reg.Y, Cond.NEQDEC, Reg.ZERO), NOP])

    def test_the_jump_over_an_arm_belongs_to_its_if(self):
        image = build(s(0), k.if_(P_HIGH, [s(1)], [s(2)], loc=k.at(4)), s(9))
        self.assertEqual(image.origins[3], Origin((3,), Role.SKIP, k.at(4)))

    def test_what_an_image_says_about_its_unit(self):
        image = pipeline.build(ptmc_corpus.dvp())
        self.assertEqual((image.name, image.proc, image.core), ("cam", "dvp8", 1))
        self.assertEqual(image.pub, (("frames", Reg.X),))
        unit = k.unit(k.reg("a", Reg.A, pub=True), k.reg("x", Reg.X), k.reg("yh", Reg.YH, pub=True), s(1), core=None)
        image = pipeline.build(unit)
        self.assertEqual((image.name, image.proc, image.core), ("i", "p", None))
        self.assertEqual(image.pub, (("a", Reg.A), ("yh", Reg.YH)))


class ReachTest(unittest.TestCase):
    """A jump is relative, and reaches 127 words either way."""

    @staticmethod
    def forward(distance: int) -> ir.Unit:
        """A conditional break whose JMP goes ``distance`` words forward."""
        return k.unit(k.loop(k.if_(P_HIGH, [k.brk()], loc=k.at(3)), *[k.tick()] * (distance - 2)), params=[k.in_("p")],
                      place="tcm")

    @staticmethod
    def backward(distance: int) -> ir.Unit:
        """A loop whose jump back goes ``distance`` words backward."""
        return k.unit(k.tick(), k.loop(*[k.tick()] * distance, loc=k.at(5)), place="tcm")

    def test_a_jump_of_127_words(self):
        image = pipeline.build(self.forward(127), window=200)
        self.assertEqual(image.instructions[0], JMP(127, 0, Cond.EQCH, Reg.ALL1))
        self.assertEqual(len(image.words), 128)
        image = pipeline.build(self.backward(127), window=200)
        self.assertEqual(image.instructions[-1], JMP(-127))

    def test_a_jump_of_128_words_is_an_error(self):
        for unit, line in ((self.forward(128), 3), (self.backward(128), 5)):
            with self.assertRaises(PtmcError) as raised:
                pipeline.build(unit, window=200)
            found = raised.exception.diagnostics[0]
            self.assertEqual((found.code, found.loc.line), ("E0402", line))
            self.assertIn("128 words", found.message)

    def test_the_window_of_a_core_is_checked_first(self):
        with self.assertRaises(PtmcError) as raised:
            pipeline.build(self.forward(128))
        self.assertEqual(raised.exception.codes, ("E0401",))


class SpaceAndLayoutTest(unittest.TestCase):
    def test_idle_of_0_of_65536_and_of_65537_cycles(self):
        self.assertEqual(instructions(k.idle(0), s(1), k.idle(0), s(2)), [SET(1), SET(2)])
        self.assertEqual(instructions(k.idle(65536), s(1)), [isa.Wait(WaitSrc.TRIG0, 0, 65535), SET(1)])
        with self.assertRaises(PtmcError) as raised:
            build(k.idle(65537), s(1))
        self.assertEqual(raised.exception.codes, ("E0202",))

    def test_a_proc_of_idle_0_is_empty(self):
        with self.assertRaises(PtmcError) as raised:
            pipeline.build(k.unit(k.idle(0)))
        self.assertEqual(raised.exception.codes, ("E0303",))
        # an `idle 0` an inlined function leaves behind is taken out, and the proc ends normally
        image = build(k.idle(0), s(7), k.idle(0))
        self.assertEqual(list(image.instructions), [SET(7), NOP])
        result = k.run(image)
        self.assertEqual((result.outcome, result.final.x), (Finished(2), 7))

    def test_a_delay_loop(self):
        image = pipeline.build(k.unit(k.loop(k.idle(101))))
        self.assertEqual(k.hex_words(image), "00000064 20FF03FF")
        self.assertEqual(list(image.words), ptmc_programs.words(ptmc_programs.PTM_IO_C, "program_loop"))
        self.assertEqual(end(image), (Ending.NEVER, 0, 0))
        self.assertNotIn(Role.END, [origin.role for origin in image.origins])

    def test_a_delay_loop_with_a_break(self):
        image = build(k.loop(k.if_(P_HIGH, [k.brk()]), k.idle(101)))
        self.assertEqual(list(image.instructions),
                         [JMP(3, 0, Cond.EQCH, Reg.ALL1), isa.Wait(WaitSrc.TRIG0, 0, 100), JMP(-2), NOP])
        self.assertEqual(end(image), (Ending.MARKER, 0, 3))
        # a round is the JMP, 101 ticks of WAIT and the JMP back: the test runs in ticks 0, 103 and 206.
        # p rises in tick 150, the third test sees it, and the marker is tick 207
        result = k.run(image, limit=400, pins=lambda tick: 1 if tick >= 150 else 0)
        self.assertEqual(result.outcome, Finished(208))
        self.assertEqual(k.run(image, limit=400, pins=0).outcome, Unfinished(400))

    def test_a_statement_after_a_forever_loop_without_break(self):
        with self.assertRaises(PtmcError) as raised:
            build(k.loop(s(1), s(2)), k.tick(loc=k.at(8)))
        self.assertEqual([(found.code, found.loc.line) for found in raised.exception.diagnostics], [("E0301", 8)])

    def test_an_arm_that_ends_in_break_saves_the_jump_over_the_else_arm(self):
        # two loops that differ in the last statement of the then arm only: a break, or a tick
        leaves = build(k.loop(k.if_(R_LOW, [k.brk()]), k.if_(P_HIGH, [s(1), k.brk()], [s(2)]), s(3)))
        general = build(k.loop(k.if_(R_LOW, [k.brk()]), k.if_(P_HIGH, [s(1), s(4)], [s(2)]), s(3)))
        self.assertEqual(list(leaves.instructions), [
            JMP(7, 1, Cond.EQCH, Reg.ZERO), JMP(3, 0, Cond.EQCH, Reg.ZERO), SET(1), JMP(4), SET(2), SET(3), JMP(-6),
            NOP])
        self.assertEqual(len(general.words), len(leaves.words) + 1)
        self.assertNotIn(Role.SKIP, [origin.role for origin in leaves.origins])
        self.assertIn(Role.SKIP, [origin.role for origin in general.origins])

    def test_an_assertion_in_the_loop_that_wraps_changes_no_word(self):
        clock = [k.tick(k.high("sck")), k.tick(k.low("sck"))]
        asserted = pipeline.build(k.unit(k.loop(k.let("t"), *clock, k.static_assert("t", 2)), params=[k.out("sck")]))
        plain = pipeline.build(k.unit(k.loop(*clock), params=[k.out("sck")]))
        for image in (asserted, plain):
            self.assertEqual(k.hex_words(image), "4C000000 48000000")
            self.assertEqual(end(image), (Ending.WRAP, 255, 1))
            self.assertEqual([obs.do & 1 for obs in k.run(image, limit=6).trace], [1, 0, 1, 0, 1, 0])
        self.assertEqual(asserted.config, plain.config)

    def test_a_proc_of_more_than_16_words(self):
        build(*[s(n) for n in range(16)])
        with self.assertRaises(PtmcError) as raised:
            build(*[k.tick(k.assign("x", n), loc=k.at(10 + n)) for n in range(15)],
                  k.loop(k.tick(loc=k.at(31)), while_=k.level("p", 1, loc=k.at(32, 9)), loc=k.at(30)), place="tcm")
        found = raised.exception.diagnostics[0]
        self.assertEqual(found.code, "E0401")
        self.assertIn("18 words", found.message)
        self.assertEqual([(note.message, note.loc and note.loc.line) for note in found.notes][14:],
                         [("1 word: tick", 24), ("1 word: condition of the `loop`", 30), ("1 word: tick", 31),
                          ("1 word: end marker", 999), ("the proc is written `in tcm`", None)])


if __name__ == "__main__":
    unittest.main()
