#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Whether a tick fits one PTM instruction and which physical operands it uses."""

from __future__ import annotations

import os
import sys
import unittest
from typing import Tuple

HERE = os.path.dirname(os.path.realpath(__file__))
ROOT = os.path.realpath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "tools"))
sys.path.insert(0, HERE)

import ptmc_kernel as k  # noqa: E402

from ptmc.diag import PtmcError  # noqa: E402
from ptmc.kernel import atom  # noqa: E402
from ptmc.kernel import ir  # noqa: E402
from ptmc.kernel.atom import Kind  # noqa: E402
from ptmc.machine import step  # noqa: E402
from ptmc.machine.isa import Cond  # noqa: E402
from ptmc.machine.isa import Op  # noqa: E402
from ptmc.machine.isa import OutAct  # noqa: E402
from ptmc.machine.isa import Reg  # noqa: E402

#: d on CH4..CH11, p on CH2, q on CH0..CH3 (as outputs), cs on CH9, events 1 and 3.
PARAMS = (k.in_("d", 8), k.in_("p"), k.out("q", 4), k.out("cs"), k.shift_in("rx"), k.shift_out("tx"),
          k.event("e1"), k.event("e3"))
BIND = {"d": range(4, 12), "p": 2, "q": range(4), "cs": 9, "e1": 1, "e3": 3}
REGS = (k.reg("x", Reg.X), k.reg("y", Reg.Y), k.reg("a", Reg.A), k.reg("xl", Reg.XL))
NAMES = atom.scope(k.unit(*REGS, k.tick(), params=PARAMS, bind=BIND))


def refused(make, *args) -> Tuple[str, ...]:
    """Numbers of the diagnostics ``make(*args)`` raises, empty when it raises none."""
    try:
        make(*args)
    except PtmcError as error:
        return error.codes
    return ()


def tick_refused(*effects: ir.Effect, hold: int = 0) -> Tuple[str, ...]:
    return refused(atom.step_of, k.tick(*effects, hold=hold), NAMES)


class KindTest(unittest.TestCase):
    def test_the_instruction_a_set_of_effects_makes(self):
        table = {
            (): Kind.NOP,
            (k.assign("x", 1),): Kind.SET,
            (k.clear(),): Kind.SET,
            (k.set_events("e1", "e3"),): Kind.SET,
            (k.sample(),): Kind.IO,
            (k.emit(),): Kind.IO,
            (k.high("cs"),): Kind.IO,
            (k.high("cs"), k.low("q", 2)): Kind.IO,
            (k.emit(), k.high("cs"), k.toggle("cs")): Kind.IO,
            (k.load("x", 0),): Kind.MEM,
            (k.store("x", 0, base="y"),): Kind.MEM,
        }
        for effects, kind in table.items():
            self.assertIs(atom.kind(k.tick(*effects)), kind, effects)

    def test_effects_that_are_not_one_instruction(self):
        table = [
            (k.assign("x", 1), k.assign("y", 1)),
            (k.assign("x", 1), k.clear()),
            (k.assign("x", 1), k.high("cs")),
            (k.set_events("e1"), k.sample()),
            (k.sample(), k.emit()),
            (k.sample(), k.sample()),
            (k.high("cs"), k.low("cs"), k.high("q")),
            (k.load("x", 0), k.store("y", 4)),
            (k.load("x", 0), k.assign("y", 1)),
            (k.store("x", 0), k.high("cs")),
        ]
        for effects in table:
            self.assertEqual(refused(atom.kind, k.tick(*effects)), ("E0201",), effects)

    def test_the_diagnostic_points_at_the_effects_and_does_not_offer_to_split(self):
        tick = k.tick(k.assign("x", 1, k.at(3, 5)), k.high("cs", loc=k.at(3, 14)), loc=k.at(3, 1))
        with self.assertRaises(PtmcError) as raised:
            atom.kind(tick)
        found = raised.exception.diagnostics[0]
        self.assertEqual(str(found.loc), "test.ptm:3:1")
        self.assertEqual([str(note.loc) for note in found.notes], ["test.ptm:3:5", "test.ptm:3:14"])
        self.assertIn("two ticks", found.hint)


class HoldTest(unittest.TestCase):
    def test_how_long_each_instruction_holds(self):
        self.assertEqual(atom.HOLD_LIMIT, {Kind.NOP: 65535, Kind.SET: 0, Kind.IO: 63, Kind.MEM: 0})
        self.assertEqual(atom.WAIT_HOLD_LIMIT, 65535)

    def test_a_hold_at_the_limit_and_one_past_it(self):
        limits = [((), 65535), ((k.assign("x", 1),), 0), ((k.clear(),), 0), ((k.sample(),), 63),
                  ((k.high("cs"),), 63), ((k.load("x", 0),), 0), ((k.store("x", 0, base="y"),), 0)]
        for effects, limit in limits:
            self.assertEqual(tick_refused(*effects, hold=limit), (), effects)
            self.assertEqual(tick_refused(*effects, hold=limit + 1), ("E0202",), effects)
        self.assertEqual(refused(atom.wait_of, k.wait("p", 1, hold=65535), NAMES), ())
        self.assertEqual(refused(atom.wait_of, k.wait("p", 1, hold=65536), NAMES), ("E0202",))

    def test_idle_is_one_instruction_up_to_65536_cycles(self):
        self.assertEqual(refused(atom.step_of, k.idle(1), NAMES), ())
        self.assertEqual(refused(atom.step_of, k.idle(65536), NAMES), ())
        with self.assertRaises(PtmcError) as raised:
            atom.step_of(k.idle(65537), NAMES)
        found = raised.exception.diagnostics[0]
        self.assertEqual(found.code, "E0202")
        self.assertIn("idle of 65537 cycles", found.message)
        self.assertIn("loop", found.hint)

    def test_the_hint_says_where_the_cycles_go(self):
        with self.assertRaises(PtmcError) as raised:
            atom.step_of(k.tick(k.assign("x", 1), hold=7), NAMES)
        self.assertEqual(raised.exception.diagnostics[0].hint, "write `idle 7` after it")
        with self.assertRaises(PtmcError) as raised:
            atom.step_of(k.tick(k.sample(), hold=70), NAMES)
        self.assertEqual(raised.exception.diagnostics[0].hint, "hold 63 and write `idle 7` after it")


class OperandTest(unittest.TestCase):
    def test_operands_at_the_ends_of_their_fields(self):
        accepted = [
            k.assign("x", 0), k.assign("x", 0xFFFF), k.update("x", "y", Op.LSL, 31), k.update("a", "x", Op.LSR, 0),
            k.load("x", 0), k.load("y", 0x7FFFFFFC), k.store("x", 0x20000004),
            k.load("x", 32767, base="y"), k.store("y", -32768, base="x"), k.load("x", 3, base="x"),
        ]
        for effect in accepted:
            self.assertEqual(tick_refused(effect), (), effect)

    def test_an_operand_its_field_cannot_hold(self):
        table = [
            k.assign("x", 0x10000), k.assign("x", -1),
            k.load("x", 0x80000000), k.load("x", 0x20000002), k.store("y", -4), k.store("y", 0xDEADBEEF),
            k.load("a", 0x20000000), k.store("xl", 0x20000000),
            k.load("x", 32768, base="y"), k.store("x", -32769, base="y"),
            k.load("x", 0, base="a"), k.store("x", 0, base="xl"),
        ]
        for effect in table:
            self.assertEqual(tick_refused(effect), ("E0203",), effect)

    def test_accum_and_the_halves_of_a_32_bit_binding(self):
        self.assertEqual(atom.step_of(k.tick(k.update("x", "y", Op.ACCUM, 0)), NAMES),
                         step.RegUpdate(Reg.X, Reg.Y, Op.ACCUM, 0))
        table = {(ir.Half("x", True), Reg.XH), (ir.Half("x", False), Reg.XL), (ir.Half("y", True), Reg.YH),
                 (ir.Half("y", False), Reg.YL)}
        for half, reg in table:
            self.assertEqual(atom.step_of(k.tick(k.update(half, half, Op.ADD, 1)), NAMES),
                             step.RegUpdate(reg, reg, Op.ADD, 1), half)

    def test_the_diagnostic_of_an_address_shows_what_the_macro_would_make_of_it(self):
        with self.assertRaises(PtmcError) as raised:
            atom.step_of(k.tick(k.load("x", 0xDEADBEEF)), NAMES)
        self.assertIn("0x5eadbeec", raised.exception.diagnostics[0].notes[0].message)

    def test_an_operation_the_machine_model_does_not_define(self):
        table = [
            k.update(ir.Fifo("rx"), "x", Op.ACCUM, 0),
            k.update("x", k.ALL1, Op.ADD, 0),
            k.update(ir.Fifo("rx"), ir.Fifo("tx"), Op.ADD, 0),
            k.update("x", "x", Op.LSL, 32), k.update("x", "x", Op.LSR, 33),
            k.load("a", 0, base="x"), k.store("xl", 0, base="y"),
        ]
        for effect in table:
            self.assertEqual(tick_refused(effect), ("E0204",), effect)
        self.assertEqual(refused(atom.test_of, k.compare("x", Cond.EQ, k.ALL1), NAMES), ("E0204",))
        self.assertEqual(refused(atom.test_of, k.compare("x", Cond.EQ, k.ZERO), NAMES), ())
        for op in (Op.NOP, Op.XOR, Op.AND, Op.OR, Op.LSL, Op.LSR, Op.ADD, Op.ACCUM, Op.REV32, Op.REV16, Op.REV8):
            self.assertEqual(tick_refused(k.update("x", "y", op, 3)), (), op)


class ResolveTest(unittest.TestCase):
    """Names become registers, physical channels and event numbers."""

    def test_the_scope_of_a_unit(self):
        self.assertEqual(NAMES.regs, {"x": Reg.X, "y": Reg.Y, "a": Reg.A, "xl": Reg.XL})
        self.assertEqual(NAMES.pins["d"], (4, 5, 6, 7, 8, 9, 10, 11))
        self.assertEqual(NAMES.events, {"e1": 1, "e3": 3})
        inner = atom.scope(k.unit(k.loop(k.if_(k.level("p", 1), [k.reg("deep", Reg.YH), k.brk()])), params=PARAMS))
        self.assertEqual(inner.regs, {"deep": Reg.YH})
        # what the builders bind when a test does not: inputs, outputs and events each count from 0
        params = [k.in_("p"), k.in_("d", 4), k.out("q"), k.out("r", 2), k.event("e"), k.event("f")]
        unbound = atom.scope(k.unit(k.tick(), params=params))
        self.assertEqual(unbound.pins, {"p": (0,), "d": (1, 2, 3, 4), "q": (0,), "r": (1, 2)})
        self.assertEqual(unbound.events, {"e": 0, "f": 1})

    def test_the_step_of_a_tick(self):
        table = [
            ((), None),
            ((k.update("a", "x", Op.XOR, 0x8001),), step.RegUpdate(Reg.A, Reg.X, Op.XOR, 0x8001)),
            ((k.assign("xl", 7),), step.RegUpdate(Reg.XL, Reg.ZERO, Op.ADD, 7)),
            ((k.update(ir.Fifo("rx"), "x", Op.ADD, 0),), step.RegUpdate(Reg.FIFO, Reg.X, Op.ADD, 0)),
            ((k.update("y", ir.Fifo("tx"), Op.ADD, 0),), step.RegUpdate(Reg.Y, Reg.FIFO, Op.ADD, 0)),
            # rx.clear() is the SET the drivers clear Y with
            ((k.clear(),), step.RegUpdate(Reg.Y, Reg.ZERO, Op.ADD, 0)),
            ((k.set_events("e3", "e1"),), step.RegUpdate(Reg.EVTS, Reg.ZERO, Op.OR, 0b1010)),
            ((k.set_events("e1"),), step.RegUpdate(Reg.EVTS, Reg.ZERO, Op.OR, 0b0010)),
            ((k.sample(),), step.IoStep(step.ShiftIn((4, 5, 6, 7, 8, 9, 10, 11)))),
            ((k.sample("p"),), step.IoStep(step.ShiftIn((2,)))),
            ((k.emit(),), step.IoStep(step.ShiftOut((0, 1, 2, 3)))),
            ((k.low("q", 3), k.emit(), k.high("cs")),
             step.IoStep(step.ShiftOut((0, 1, 2, 3)), (step.PinAct(3, OutAct.L), step.PinAct(9, OutAct.H)))),
            ((k.toggle("cs"),), step.IoStep(None, (step.PinAct(9, OutAct.R),))),
            ((k.load("x", 0x20000000),), step.Load(Reg.X, None, 0x20000000)),
            ((k.load("y", -8, base="x"),), step.Load(Reg.Y, Reg.X, -8)),
            ((k.store("y", 0x1000),), step.Store(Reg.Y, None, 0x1000)),
            ((k.store("x", 12, base="y"),), step.Store(Reg.X, Reg.Y, 12)),
        ]
        for effects, expected in table:
            self.assertEqual(atom.step_of(k.tick(*effects), NAMES), expected, effects)

    def test_what_a_wait_waits_for(self):
        table = [
            (k.wait("p", 1), (step.Pin(2), 1)),
            (k.wait(ir.PinRef("d", 7), 0), (step.Pin(11), 0)),
            (k.wait(ir.EventRef("e3"), 1), (step.Event(3), 1)),
            (k.wait(ir.Trigger(100), 0), (step.Trigger(100), 0)),
            (k.wait(ir.Pad(44), 1), (step.Pad(44), 1)),
            (k.wait(ir.FifoFlag("rx", ir.Flag.FULL), 0), (step.FifoFlag.IFULL, 0)),
            (k.wait(ir.FifoFlag("rx", ir.Flag.EMPTY), 1), (step.FifoFlag.IEMPTY, 1)),
            (k.wait(ir.FifoFlag("tx", ir.Flag.FULL), 1), (step.FifoFlag.OFULL, 1)),
            (k.wait(ir.FifoFlag("tx", ir.Flag.EMPTY), 0), (step.FifoFlag.OEMPTY, 0)),
        ]
        for wait, expected in table:
            self.assertEqual(atom.wait_of(wait, NAMES), expected, wait)

    def test_what_a_jump_tests(self):
        table = [
            (k.level("p", 0), atom.LevelTest(step.Pin(2), 0)),
            (k.level(ir.PinRef("d", 1), 1), atom.LevelTest(step.Pin(5), 1)),
            (k.level(ir.EventRef("e1"), 1), atom.LevelTest(step.Event(1), 1)),
            (k.compare("x", Cond.GT, "a"), step.Compare(Reg.X, Cond.GT, Reg.A)),
            (k.compare("a", Cond.NEQDEC, k.ZERO), step.Compare(Reg.A, Cond.NEQDEC, Reg.ZERO)),
        ]
        for cond, expected in table:
            self.assertEqual(atom.test_of(cond, NAMES), expected, cond)

    def test_every_statement_of_a_proc_is_checked(self):
        body = (
            *REGS,
            k.tick(k.assign("x", 1), hold=1, loc=k.at(2)),
            k.loop(
                k.wait("p", 1, hold=65536, loc=k.at(4)),
                k.if_(k.compare("x", Cond.LT, k.ALL1, loc=k.at(5)), [k.tick(k.sample(), k.emit(), loc=k.at(6))]),
                while_=k.compare("y", Cond.EQ, k.ALL1, loc=k.at(7))),
        )
        unit = k.unit(*body, params=PARAMS, bind=BIND)
        with self.assertRaises(PtmcError) as raised:
            atom.check(unit)
        self.assertEqual([(found.code, found.loc.line) for found in raised.exception.diagnostics],
                         [("E0202", 2), ("E0204", 7), ("E0202", 4), ("E0204", 5), ("E0201", 6)])
        atom.check(k.unit(*REGS, k.tick(k.assign("x", 1)), k.wait("p", 1), params=PARAMS, bind=BIND))


if __name__ == "__main__":
    unittest.main()
