#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Overlapping registers, ownership across branches and loops, and reads before writes."""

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

from ptmc.diag import Diagnostic  # noqa: E402
from ptmc.diag import Loc  # noqa: E402
from ptmc.diag import PtmcError  # noqa: E402
from ptmc.kernel import ir  # noqa: E402
from ptmc.kernel import registers  # noqa: E402
from ptmc.kernel import typecheck  # noqa: E402
from ptmc.machine.chips import sf32lb57x as chip  # noqa: E402
from ptmc.machine.isa import Cond  # noqa: E402
from ptmc.machine.isa import Op  # noqa: E402
from ptmc.machine.isa import Reg  # noqa: E402

PARAMS = (k.in_("p"), k.in_("r"), k.in_("d", 4), k.out("q", 4))
P_HIGH = k.level("p", 1)
R_HIGH = k.level("r", 1)
#: Where a test reads ``x``: a position of its own.
READ = k.at(50, 9)
AFTER = k.at(60, 9)


def x(pub: bool = False) -> Tuple[ir.Stmt, ...]:
    """``reg x in X``, written."""
    return (k.reg("x", Reg.X, pub=pub, loc=k.at(2)), k.tick(k.assign("x", 0)))


def read(name: str = "x", loc: Loc = READ) -> ir.Tick:
    """A tick that reads ``name``: ``a = name + 0`` into the exported ``a``."""
    return k.tick(k.update("a", name, Op.ADD, 0, loc), loc=loc)


def unit(*body: ir.Stmt, params=PARAMS) -> ir.Unit:
    return k.unit(k.reg("a", Reg.A, pub=True), *body, params=params)


def found(target: ir.Unit) -> List[Tuple[str, Loc]]:
    try:
        typecheck.check(target)
    except PtmcError as refused:
        return [(each.code, each.loc) for each in refused.diagnostics]
    return []


def diagnostics(target: ir.Unit) -> List[Diagnostic]:
    with_errors = []
    try:
        typecheck.check(target)
    except PtmcError as refused:
        with_errors = list(refused.diagnostics)
    return with_errors


class PlaceTest(unittest.TestCase):
    """Who can hold a register."""

    def test_overlap(self):
        self.assertTrue(registers.overlap(Reg.X, Reg.XH))
        self.assertTrue(registers.overlap(Reg.YL, Reg.Y))
        self.assertTrue(registers.overlap(Reg.A, Reg.A))
        self.assertFalse(registers.overlap(Reg.XH, Reg.XL))
        self.assertFalse(registers.overlap(Reg.X, Reg.Y))
        self.assertFalse(registers.overlap(Reg.XH, Reg.YH))
        self.assertFalse(registers.overlap(Reg.A, Reg.B))

    def test_two_names_in_one_register(self):
        self.assertEqual(found(unit(k.reg("u", Reg.B), k.reg("v", Reg.B, loc=k.at(3)), k.tick())),
                         [("E0605", k.at(3))])
        self.assertEqual(found(unit(k.reg("u", Reg.B), k.reg("v", Reg.XL), k.tick())), [])

    def test_a_register_and_its_halves(self):
        for whole, half in ((Reg.X, Reg.XH), (Reg.X, Reg.XL), (Reg.Y, Reg.YH), (Reg.Y, Reg.YL)):
            self.assertEqual(found(unit(k.reg("u", whole), k.reg("v", half, loc=k.at(3)), k.tick())),
                             [("E0605", k.at(3))], (whole, half))
            self.assertEqual(found(unit(k.reg("v", half), k.reg("u", whole, loc=k.at(3)), k.tick())),
                             [("E0605", k.at(3))], (whole, half))
        self.assertEqual(found(unit(k.reg("h", Reg.XH), k.reg("l", Reg.XL), k.tick())), [])

    def test_the_register_of_a_shift_channel(self):
        rx, tx = k.shift_in("rx"), k.shift_out("tx")
        for place in (Reg.Y, Reg.YH, Reg.YL):
            refused = diagnostics(unit(k.reg("u", place), k.tick(), params=PARAMS + (rx,)))
            self.assertEqual([each.code for each in refused], ["E0605"])
            self.assertIn("shift channel `rx`", refused[0].message)
        for place in (Reg.X, Reg.XH, Reg.XL):
            self.assertEqual([code for code, _ in found(unit(k.reg("u", place), k.tick(), params=PARAMS + (tx,)))],
                             ["E0605"])
        self.assertEqual(found(unit(k.reg("u", Reg.X), k.tick(), params=PARAMS + (rx,))), [])
        self.assertEqual(found(unit(k.reg("u", Reg.Y), k.tick(), params=PARAMS + (tx,))), [])

    def test_a_channel_uses_its_register_without_a_write(self):
        params = PARAMS + (k.shift_in("rx"), k.shift_out("tx"))
        self.assertEqual(found(unit(k.tick(k.sample("d")), k.tick(k.emit("q")), k.tick(k.clear()), params=params)),
                         [])

    def test_a_drop_frees_the_register(self):
        self.assertEqual(found(unit(k.reg("u", Reg.B), k.drop("u"), k.reg("v", Reg.B), k.tick())), [])
        self.assertEqual(found(unit(k.reg("u", Reg.X), k.drop("u"), k.reg("v", Reg.XH), k.tick())), [])

    def test_the_end_of_its_block_frees_the_register(self):
        self.assertEqual(found(unit(k.if_(P_HIGH, [k.reg("u", Reg.B), k.tick()]), k.reg("v", Reg.B), k.tick(),
                                    params=PARAMS)), [])
        self.assertEqual(found(unit(k.loop(k.reg("u", Reg.B), k.tick(k.assign("u", 1)), read("u"),
                                           k.if_(P_HIGH, [k.brk()])), k.reg("v", Reg.B), k.tick())), [])
        # in the same block it is still held
        self.assertEqual(found(unit(k.if_(P_HIGH, [k.reg("u", Reg.B), k.reg("v", Reg.B, loc=k.at(3)), k.tick()]))),
                         [("E0605", k.at(3))])

    def test_a_pub_reg_holds_its_register_for_the_whole_proc(self):
        # from the start, so a binding before it cannot take the register either
        refused = diagnostics(unit(k.reg("tmp", Reg.X, loc=k.at(3)), k.drop("tmp"),
                                   k.reg("frames", Reg.X, pub=True, loc=k.at(4)), k.tick()))
        self.assertEqual([(each.code, each.loc) for each in refused], [("E0605", k.at(3))])
        self.assertIn("pub reg frames", refused[0].message)
        self.assertEqual([code for code, _ in found(unit(k.reg("u", Reg.Y, pub=True), k.reg("v", Reg.YL, pub=True),
                                                         k.tick()))], ["E0605"])


class EndTest(unittest.TestCase):
    """A binding ends at `drop` and at the end of its block, and every edge to a use has to keep it."""

    def test_a_use_after_a_drop(self):
        self.assertEqual(found(unit(*x(), k.drop("x"), read())), [("E0604", READ)])
        self.assertEqual(found(unit(*x(), read())), [])
        # a write is a use as well, and so is a second drop
        self.assertEqual(found(unit(*x(), k.drop("x"), k.tick(k.assign("x", 1, READ)))), [("E0604", READ)])
        self.assertEqual(found(unit(*x(), k.drop("x"), k.drop("x", loc=READ), k.tick())), [("E0604", READ)])

    def test_every_operand_is_a_use(self):
        regs = (k.reg("x", Reg.X, loc=k.at(2)), k.reg("y", Reg.Y), k.tick(k.assign("x", 0)), k.tick(k.assign("y", 0)))
        uses = [k.tick(k.load("x", 0x20000000, loc=READ)), k.tick(k.store("x", 0x20000000, loc=READ)),
                k.tick(k.load("y", 4, base="x", loc=READ)), k.tick(k.store("y", 4, base="x", loc=READ))]
        for use in uses:
            self.assertEqual(found(unit(*regs, k.drop("x"), use)), [("E0604", READ)], use)
        for cond in (k.compare("x", Cond.EQ, loc=READ), k.compare("y", Cond.NEQ, "x", loc=READ),
                     k.compare("x", Cond.EQDEC, loc=READ)):
            self.assertEqual(found(unit(*regs, k.drop("x"), k.if_(cond, [k.tick()]))), [("E0604", READ)], cond)

    def test_the_diagnostic_points_at_the_end(self):
        refused = diagnostics(unit(*x(), k.if_(P_HIGH, [k.drop("x", loc=k.at(5))]), read()))
        self.assertEqual(refused[0].message, "`x` may have ended here")
        self.assertEqual([(note.message, note.loc) for note in refused[0].notes],
                         [("a path that reaches this point ends `x` here", k.at(5)), ("declared here", k.at(2))])

    def test_one_ended_binding_is_reported_once_on_a_path(self):
        self.assertEqual(found(unit(*x(), k.drop("x"), read(), read(loc=AFTER), k.drop("x", loc=k.at(70)))),
                         [("E0604", READ)])


class MergeTest(unittest.TestCase):
    """Every kind of edge, carrying a drop and carrying an unwritten binding."""

    def test_the_arms_of_an_if(self):
        self.assertEqual(found(unit(*x(), k.if_(P_HIGH, [k.drop("x")]), read())), [("E0604", READ)])
        self.assertEqual(found(unit(*x(), k.if_(P_HIGH, [k.tick()], [k.drop("x")]), read())), [("E0604", READ)])
        self.assertEqual(found(unit(*x(), k.if_(P_HIGH, [k.tick()], [k.tick()]), read())), [])
        decl = k.reg("x", Reg.X)
        self.assertEqual(found(unit(decl, k.if_(P_HIGH, [k.tick(k.assign("x", 1))]), read())), [("E0607", READ)])
        self.assertEqual(found(unit(decl, k.if_(P_HIGH, [k.tick()], [k.tick(k.assign("x", 1))]), read())),
                         [("E0607", READ)])
        self.assertEqual(found(unit(decl, k.if_(P_HIGH, [k.tick(k.assign("x", 1))], [k.tick(k.assign("x", 2))]),
                                    read())), [])

    def test_an_arm_that_breaks_takes_no_part_after_the_if(self):
        self.assertEqual(found(unit(*x(), k.loop(k.if_(P_HIGH, [k.drop("x"), k.brk()]), read()))), [])
        fresh = k.reg("u", Reg.B)
        self.assertEqual(found(unit(k.loop(fresh, k.if_(P_HIGH, [k.tick(k.assign("u", 1))], [k.brk()]), read("u")))),
                         [])
        self.assertEqual(found(unit(k.loop(fresh, k.if_(P_HIGH, [k.tick(k.assign("u", 1))], [k.tick()]), read("u"),
                                           k.if_(R_HIGH, [k.brk()])))), [("E0607", READ)])

    def test_an_arm_that_continues_takes_no_part_after_the_if(self):
        # the binding of the body is a new one in every round, so the continue carries it nowhere
        body = (k.reg("u", Reg.B), k.tick(k.assign("u", 0)))
        self.assertEqual(found(unit(k.loop(*body, k.if_(P_HIGH, [k.drop("u"), k.cont()]), read("u"),
                                           while_=R_HIGH))), [])
        self.assertEqual(found(unit(k.loop(*body, k.if_(P_HIGH, [k.drop("u")]), read("u"), while_=R_HIGH))),
                         [("E0604", READ)])
        fresh = (k.reg("u", Reg.B),)
        self.assertEqual(found(unit(k.loop(*fresh, k.if_(P_HIGH, [k.cont()]), k.tick(k.assign("u", 0)), read("u"),
                                           while_=R_HIGH))), [])
        self.assertEqual(found(unit(k.loop(*fresh, k.if_(P_HIGH, [k.tick(k.assign("u", 0))]), read("u"),
                                           while_=R_HIGH))), [("E0607", READ)])

    def test_the_entry_of_a_loop(self):
        self.assertEqual(found(unit(*x(), k.if_(P_HIGH, [k.drop("x")]), k.loop(read(), k.if_(R_HIGH, [k.brk()])))),
                         [("E0604", READ)])
        decl = k.reg("x", Reg.X)
        self.assertEqual(found(unit(decl, k.if_(P_HIGH, [k.tick(k.assign("x", 1))]),
                                    k.loop(read(), k.if_(R_HIGH, [k.brk()])))), [("E0607", READ)])

    def test_the_end_of_the_body_goes_back_to_the_head(self):
        for cond in (None, R_HIGH):
            self.assertEqual(found(unit(*x(), k.loop(read(), k.if_(P_HIGH, [k.drop("x", loc=k.at(5))]),
                                                     k.if_(R_HIGH, [k.brk()]), while_=cond))),
                             [("E0604", READ)], cond)
            self.assertEqual(found(unit(*x(), k.loop(read(), k.if_(P_HIGH, [k.drop("x"), k.brk()]),
                                                     k.if_(R_HIGH, [k.brk()]), while_=cond))), [], cond)

    def test_a_continue_goes_back_to_the_head(self):
        for cond in (None, R_HIGH):
            self.assertEqual(found(unit(*x(), k.loop(read(), k.if_(P_HIGH, [k.drop("x", loc=k.at(5)), k.cont()]),
                                                     k.if_(R_HIGH, [k.brk()]), while_=cond))),
                             [("E0604", READ)], cond)
        # write before read: what a continue carries to the head of a forever loop
        decl = k.reg("u", Reg.B)
        self.assertEqual(found(unit(decl, k.tick(k.assign("u", 0)), k.loop(
            k.reg("w", Reg.X), k.if_(P_HIGH, [k.tick(k.assign("w", 0))]), read("w", AFTER), k.drop("w"),
            k.if_(R_HIGH, [k.brk()])))), [("E0607", AFTER)])

    def test_a_break_reaches_after_the_loop(self):
        self.assertEqual(found(unit(*x(), k.loop(k.if_(P_HIGH, [k.drop("x"), k.brk()]), read(), while_=R_HIGH),
                                    read(loc=AFTER))), [("E0604", AFTER)])
        decl = k.reg("x", Reg.X)
        self.assertEqual(found(unit(decl, k.loop(k.if_(P_HIGH, [k.brk()]), k.tick(k.assign("x", 1)), while_=R_HIGH),
                                    read(loc=AFTER))), [("E0607", AFTER)])
        self.assertEqual(found(unit(decl, k.loop(k.tick(k.assign("x", 1)), k.if_(P_HIGH, [k.brk()]), while_=R_HIGH),
                                    read(loc=AFTER))), [])

    def test_the_condition_reaches_after_the_loop_when_it_does_not_hold(self):
        # the condition is the only way out: what reaches it reaches after the loop
        refused = found(unit(*x(), k.loop(k.if_(P_HIGH, [k.drop("x", loc=k.at(5))]), while_=R_HIGH),
                             read(loc=AFTER)))
        self.assertIn(("E0604", AFTER), refused)
        self.assertEqual(found(unit(*x(), k.loop(k.tick(), while_=R_HIGH), read(loc=AFTER))), [])
        decl = k.reg("x", Reg.X)
        self.assertEqual(found(unit(decl, k.loop(k.if_(P_HIGH, [k.tick(k.assign("x", 1)), k.brk()]),
                                                 while_=R_HIGH), read(loc=AFTER))), [("E0607", AFTER)])
        self.assertEqual(found(unit(decl, k.loop(k.if_(P_HIGH, [k.tick(k.assign("x", 1)), k.brk()]),
                                                 k.tick(k.assign("x", 2)), while_=R_HIGH), read(loc=AFTER))), [])


class WriteBeforeReadTest(unittest.TestCase):
    def test_a_read_before_any_write(self):
        refused = diagnostics(unit(k.reg("x", Reg.X, loc=k.at(2)), read()))
        self.assertEqual([(each.code, each.loc) for each in refused], [("E0607", READ)])
        self.assertEqual(refused[0].notes[0].loc, k.at(2))
        self.assertIn("pub let", refused[0].hint)

    def test_a_pub_reg_is_an_input(self):
        self.assertEqual(found(unit(k.reg("x", Reg.X, pub=True), read())), [])

    def test_a_write_is_not_a_read(self):
        self.assertEqual(found(unit(k.reg("x", Reg.X), k.tick(k.assign("x", 1)), read())), [])
        self.assertEqual(found(unit(k.reg("x", Reg.X), k.tick(k.load("x", 0x20000000)), read())), [])

    def test_the_source_is_read_before_the_destination_is_written(self):
        self.assertEqual(found(unit(k.reg("x", Reg.X), k.tick(k.add("x", 1, READ)))), [("E0607", READ)])
        self.assertEqual(found(unit(k.reg("x", Reg.X), k.tick(k.load("x", 0, base="x", loc=READ)))), [("E0607", READ)])
        # a comparison that decrements reads first
        self.assertEqual(found(unit(k.reg("x", Reg.X), k.loop(k.tick(), while_=k.compare("x", Cond.NEQDEC, loc=READ)))),
                         [("E0607", READ)])

    def test_a_binding_written_by_halves(self):
        high, low = ir.Half("x", True), ir.Half("x", False)
        both = (k.tick(k.update(high, k.ZERO, Op.ADD, 1)), k.tick(k.update(low, k.ZERO, Op.ADD, 2)))
        self.assertEqual(found(unit(k.reg("x", Reg.X), *both, read())), [])
        # one half written is not the binding written, but that half is
        self.assertEqual(found(unit(k.reg("x", Reg.X), both[0], read())), [("E0607", READ)])
        self.assertEqual(found(unit(k.reg("x", Reg.X), both[0],
                                    k.tick(k.update("a", high, Op.ADD, 0, READ), loc=READ))), [])
        self.assertEqual(found(unit(k.reg("x", Reg.X), both[0],
                                    k.tick(k.update("a", low, Op.ADD, 0, READ), loc=READ))), [("E0607", READ)])

    def test_accum_reads_its_destination(self):
        self.assertEqual(found(unit(k.reg("x", Reg.X), k.tick(k.update("x", "a", Op.ACCUM, 0, READ), loc=READ))),
                         [("E0607", READ)])

    def test_a_new_round_declares_a_new_binding(self):
        self.assertEqual(found(unit(k.loop(k.reg("u", Reg.B), read("u"), k.tick(k.assign("u", 1)),
                                           k.if_(P_HIGH, [k.brk()])))), [("E0607", READ)])


class OwnershipTest(unittest.TestCase):
    def test_a_drop_in_the_loop_ends_the_binding_for_the_next_round(self):
        target = unit(k.reg("st", Reg.X, loc=k.at(7, 5)), k.tick(k.assign("st", 0)),
                      k.loop(k.if_(k.compare("st", Cond.EQ, loc=k.at(9, 12)), [k.drop("st", loc=k.at(9, 22))],
                                   loc=k.at(9, 9)), k.tick(), loc=k.at(8, 5)))
        refused = diagnostics(target)
        self.assertEqual([(each.code, each.loc) for each in refused], [("E0604", k.at(9, 12))])
        self.assertEqual(refused[0].notes[0].message, "the round before ends `st` here")
        self.assertEqual(refused[0].notes[0].loc, k.at(9, 22))

    def test_drop_and_break_in_one_arm(self):
        body = (k.if_(P_HIGH, [k.drop("x"), k.brk()], [read()]), read(loc=k.at(55)))
        self.assertEqual(found(unit(*x(), k.loop(*body))), [])
        self.assertEqual(found(unit(*x(), k.loop(*body), read(loc=AFTER))), [("E0604", AFTER)])

    def test_a_drop_of_a_pub_reg(self):
        refused = diagnostics(unit(*x(pub=True), k.drop("x", loc=k.at(5))))
        self.assertEqual([(each.code, each.loc) for each in refused], [("E0606", k.at(5))])

    def test_a_constant_address_of_the_ptm(self):
        regs = (k.reg("x", Reg.X, pub=True),)
        for address in (chip.core_reg_addr(0, "X"), chip.core_reg_addr(3, "IFIFO"), chip.tcm_addr(1, 5),
                        chip.PTM_BASE, chip.PTM_BASE + chip.PTM_SIZE - 4):
            for access in (k.load, k.store):
                self.assertEqual(found(unit(*regs, k.tick(access("x", address, loc=READ)))), [("E0608", READ)],
                                 hex(address))
        for address in (chip.PTM_BASE - 4, chip.PTM_BASE + chip.PTM_SIZE, 0x20000000):
            self.assertEqual(found(unit(*regs, k.tick(k.load("x", address)))), [], hex(address))
        # an address from a register is not checked
        self.assertEqual(found(unit(*regs, k.tick(k.load("x", 0, base="x")))), [])


class SharedTest(unittest.TestCase):
    """Two bindings in one register, judged from the reads and writes alone (:func:`registers.clobbers`)."""

    def clobbers(self, *body: ir.Stmt) -> List[str]:
        return registers.clobbers(unit(k.reg("u", Reg.B), k.reg("v", Reg.B), *body).proc)

    def test_values_that_do_not_meet(self):
        self.assertEqual(self.clobbers(k.tick(k.assign("u", 1)), read("u"), k.tick(k.assign("v", 2)), read("v")), [])

    def test_the_instruction_that_reads_one_writes_the_other(self):
        self.assertEqual(self.clobbers(k.tick(k.assign("u", 1)), k.tick(k.update("v", "u", Op.ADD, 1)), read("v")),
                         [])

    def test_a_write_while_the_other_is_still_read(self):
        self.assertEqual(self.clobbers(k.tick(k.assign("u", 1)), k.tick(k.assign("v", 2), loc=k.at(7, 5)),
                                       read("u"), read("v")),
                         [f"`v` is written in B at {k.at(7, 5)} while `u`, in B, is still to be read"])

    def test_a_value_read_in_the_next_round(self):
        body = (read("u"), k.tick(k.assign("v", 2)), read("v"), k.if_(P_HIGH, [k.brk()]))
        self.assertEqual(len(self.clobbers(k.tick(k.assign("u", 1)), k.loop(*body))), 1)
        # written again at the start of every round, it is not carried
        self.assertEqual(self.clobbers(k.loop(k.tick(k.assign("u", 1)), *body)), [])

    def test_a_value_read_after_a_break(self):
        body = (k.if_(P_HIGH, [k.brk()]), k.tick(k.assign("v", 2)), read("v"))
        self.assertEqual(len(self.clobbers(k.tick(k.assign("u", 1)), k.loop(*body), read("u"))), 1)
        self.assertEqual(self.clobbers(k.tick(k.assign("u", 1)), k.loop(*body)), [])

    def test_the_decrement_of_a_comparison_writes(self):
        loop = k.loop(read("v"), while_=k.compare("u", Cond.NEQDEC, loc=k.at(8, 5)))
        found = self.clobbers(k.tick(k.assign("u", 3)), k.tick(k.assign("v", 2)), loop)
        self.assertIn(f"`u` is written in B at {k.at(8, 5)} while `v`, in B, is still to be read", found)

    def test_halves(self):
        target = (k.reg("w", Reg.Y), k.reg("z", Reg.YL), k.tick(k.assign("z", 1)),
                  k.tick(k.assign(ir.Half("w", True), 1)), read("z"), k.tick(k.assign(ir.Half("w", False), 2)),
                  read("w"))
        self.assertEqual(registers.clobbers(unit(*target).proc), [])
        late = target[:-2] + (k.tick(k.assign(ir.Half("w", False), 2)), read("z"), read("w"))
        self.assertEqual(len(registers.clobbers(unit(*late).proc)), 1)
        self.assertIn("`w` is written in YL", registers.clobbers(unit(*late).proc)[0])

    def test_an_exported_value_is_read_at_any_time(self):
        self.assertEqual(registers.clobbers(unit(k.reg("c", Reg.A), k.tick(k.assign("c", 1)), read("c")).proc),
                         [f"`c` is written in A at {k.HERE} while `a`, in A, is still to be read"])


if __name__ == "__main__":
    unittest.main()
