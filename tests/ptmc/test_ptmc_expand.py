#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Source expansion, compile-time expressions, function signatures and diagnostics."""

from __future__ import annotations

import dataclasses
import os
import sys
import unittest

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "tools"))
sys.path.insert(0, HERE)

import ptmc_front as front  # noqa: E402
import ptmc_kernel as k  # noqa: E402

from ptmc import frontend  # noqa: E402
from ptmc import pipeline  # noqa: E402
from ptmc.diag import CallSite  # noqa: E402
from ptmc.diag import PtmcError  # noqa: E402
from ptmc.kernel import ir  # noqa: E402
from ptmc.machine.isa import Cond  # noqa: E402
from ptmc.machine.isa import Op  # noqa: E402
from ptmc.machine.isa import Reg  # noqa: E402

REGS = "let x: u32 in X\nlet y: u32 in Y\nlet a: u16 in A\n"
#: Line of the statement that follows :data:`REGS` in a body of :func:`ptmc_front.program`.
AFTER_REGS = front.BODY_LINE + 3
CONSTS = "const N = 3\nconst ZERO_VALUE = 0"


def last_effect(line: str, before: str = CONSTS):
    """The one effect of the tick ``line`` stands for, after the bindings of :data:`REGS`."""
    stmt = front.lexical(REGS + line, before=before)[-1]
    assert isinstance(stmt, ir.Tick) and len(stmt.effects) == 1, stmt
    return stmt.effects[0]


def at(line: int, col: int = 1, *calls: CallSite):
    return k.at(line, col, *calls)


def number(expr: str) -> int:
    """Value of the compile time integer ``expr``, read back from the immediate of a SET."""
    effect = front.lexical("let a: u16 in A\na = C", before=f"const C = {expr}")[-1].effects[0]
    return effect.imm - 0x10000 if effect.imm >= 0x8000 else effect.imm


def truth(expr: str) -> bool:
    stmt = front.lexical(f"comptime if {expr} {{ idle 1 }} else {{ idle 2 }}")[0]
    return stmt.hold == 0


class EffectTest(unittest.TestCase):
    def test_register_updates(self):
        loc = at(AFTER_REGS + 2)
        cases = {
            "x = y + N * 2": k.update("x", "y", Op.ADD, 6, loc),
            "x = 0 ^ 5": k.update("x", k.ZERO, Op.XOR, 5, loc),
            "x = ZERO_VALUE ^ 5": k.update("x", k.ZERO, Op.ADD, 5, loc),
            "x = 0 >> 32": k.update("x", k.ZERO, Op.ADD, 0, loc),
            "x = 0 << 40": k.update("x", k.ZERO, Op.ADD, 0, loc),
            "x -= 0xFFFFFFFF": k.update("x", "x", Op.ADD, 1, loc),
            "x = nop(y)": k.update("x", "y", Op.NOP, 0, loc),
            "x = accum(y, 2)": k.update("x", "y", Op.ACCUM, 2, loc),
            "x = rev32(y)": k.update("x", "y", Op.REV32, 0, loc),
            "x = rev16(0, 1)": k.update("x", k.ZERO, Op.REV16, 1, loc),
            "x = rev8(tx.fifo)": k.update("x", ir.Fifo("tx"), Op.REV8, 0, loc),
            "rx.fifo = y + 1": k.update(ir.Fifo("rx"), "y", Op.ADD, 1, loc),
            "rx.fifo = 9": k.update(ir.Fifo("rx"), k.ZERO, Op.ADD, 9, loc),
            "rx.fifo = 0xFFFF": k.update(ir.Fifo("rx"), k.ZERO, Op.OR, 0xFFFF, loc),
            "x = tx.fifo": k.update("x", ir.Fifo("tx"), Op.ADD, 0, loc),
            "a = tx.fifo + 2": k.update("a", ir.Fifo("tx"), Op.ADD, 2, loc),
        }
        for line, expected in cases.items():
            self.assertEqual(last_effect(line), expected, line)

    def test_a_negative_add_to_a_16_bit_register_is_its_twos_complement(self):
        def word(line):
            text = (f"proc t() {{\n    pub let x: u32 in X\n    let n: u16 in A\n    n = 0\n    {line}\n"
                    "    x += 1\n}\ninstance i = t()\n")
            return k.hex_words(pipeline.build(front.unit(text))).split()[1]

        cases = {"n -= 1": "3622FFFF", "n += -1": "3622FFFF", "n = n - 1": "3622FFFF",
                 "n = n + -0x8000": "36228000", "n -= 0x8000": "36228000", "n += 0xFFFF": "3622FFFF",
                 # the constant of a 16 bit destination is taken modulo 2**16, the negation of `-` too
                 "n -= 0x8001": "36227FFF", "n -= 0xFFFF": "36220001", "n &= ~0x00FF": "3222FF00",
                 "n ^= -1": "3122FFFF"}
        for line, expected in cases.items():
            self.assertEqual(word(line), expected, line)
        for line in ("n -= 0x10000", "n = n + -0x8001"):
            with self.assertRaises(PtmcError, msg=line) as raised:
                word(line)
            self.assertEqual(raised.exception.codes, ("E0203",), line)

    def test_channel_event_and_pin_effects(self):
        loc = at(AFTER_REGS + 2)
        cases = {
            "rx.clear()": k.clear("rx", loc),
            "e.set()": k.set_events("e", loc=loc),
            "(e, ev).set()": k.set_events("e", "ev", loc=loc),
            "rx.sample(d)": k.sample("d", "rx", loc),
            "rx.sample(p)": k.sample("p", "rx", loc),
            "tx.emit(q)": k.emit("q", "tx", loc),
            "sck = high": k.high("sck", 0, loc),
            "q[2] = low": k.low("q", 2, loc),
            "q[N] = low": k.low("q", 3, loc),
            "cs = toggle": k.toggle("cs", 0, loc),
        }
        for line, expected in cases.items():
            self.assertEqual(last_effect(line), expected, line)

    def test_memory_accesses(self):
        loc = at(AFTER_REGS + 2)
        cases = {
            "x = mem[0x100]": k.load("x", 0x100, None, loc),
            "x = mem[0x100 + N]": k.load("x", 0x103, None, loc),
            "x = mem[y]": k.load("x", 0, "y", loc),
            "x = mem[y + 8]": k.load("x", 8, "y", loc),
            "x = mem[y - 8]": k.load("x", -8, "y", loc),
            "mem[0x100] = x": k.store("x", 0x100, None, loc),
            "mem[y + 4] = x": k.store("x", 4, "y", loc),
        }
        for line, expected in cases.items():
            self.assertEqual(last_effect(line), expected, line)

    def test_a_tick_holds_its_effects_and_its_hold(self):
        stmt = front.lexical("tick { sck = high; tx.emit(q) } hold 1")[0]
        self.assertEqual(stmt, k.tick(k.high("sck", 0, at(2, 8)), k.emit("q", "tx", at(2, 20)), hold=1, loc=at(2)))
        self.assertEqual(front.lexical("tick { } hold 7")[0], k.tick(hold=7, loc=at(2)))
        self.assertEqual(front.lexical("tick { sck = low } hold 2cyc")[0].hold, 2)

    def test_idle(self):
        self.assertEqual(front.lexical("idle 0\nidle 1\nidle 3cyc\nidle N + 1", before="const N = 4"),
                         (ir.Skip(at(3)), k.tick(loc=at(4)), k.tick(hold=2, loc=at(5)), k.tick(hold=4, loc=at(6))))

    def test_forms_that_are_no_instruction(self):
        cases = {
            "x = y + p": "E0806",
            "x = mem[0] + 1": "E0821",
            "tick { mem[0] = 5 }": "E0814",
            "mem[0] += x": "E0821",
            "rx.fifo += 1": "E0821",
            "rx.fifo = mem[0]": "E0821",
            "sck = 1": "E0821",
            "sck += high": "E0821",
            "x = rev8(1)": "E0821",
            "x = rev8(y, 1, 2)": "E0821",
            "tick { rise(p) }": "E0814",
            "rev8(x)": "E0821",
            "x = rx.fifo": "E0803",
            "tx.fifo = x": "E0803",
            "p = high": "E0803",
            "q = high": "E0803",
            "rx.emit(q)": "E0803",
            "rx.sample(q)": "E0803",
            "rx.sample(d[0])": "E0803",
            "x.set()": "E0803",
            "rx.clear(d)": "E0809",
            "(e, ev) = 1": "E0821",
        }
        for line, code in cases.items():
            self.assertEqual(front.codes(front.program(REGS + line)), (code,), line)

    def test_a_value_computed_in_steps(self):
        # one step of the source expression is one instruction; a constant on the left of `+` is one step too
        add = Op.ADD
        cases = {
            "x = y + 1 + 2": ((add, "y", 1), (add, "x", 2)),
            "x = 3 + y": ((add, "y", 3),),
            "x = (y << 2) + a + 1": ((Op.LSL, "y", 2), (Op.ACCUM, "a", 0), (add, "x", 1)),
        }
        for line, steps in cases.items():
            ticks = front.lexical(REGS + line)[3:]
            self.assertEqual([(t.effects[0].op, t.effects[0].src.name, t.effects[0].imm) for t in ticks],
                             list(steps), line)
            self.assertTrue(all(t.effects[0].dst == ir.Named("x") for t in ticks), line)


class BorrowTest(unittest.TestCase):
    TX = "tx: ShiftOut<dir = Left, pop_every = 8, block = true>"

    def test_the_binding_ends_with_the_statement(self):
        # the second statement borrows Y again, and a variable after them both is free to take it
        text = ("proc t() {\n  mem[0x2000_0000] = mem[0x2000_0004]\n"
                "  mem[0x2000_0008] = mem[0x2000_000C]\n  let z: u32 in Y\n  z = 1\n}\ninstance i = t()\n")
        image = pipeline.build(front.unit(text))
        self.assertEqual(k.hex_words(image), "A8000001 E8000000 A8000003 E8000002 361F0001")

    def test_no_register_to_borrow(self):
        error = front.refused(front.program("mem[0] = 5"))
        self.assertEqual(error.codes, ("E0820",))
        found = error.diagnostics[0]
        self.assertEqual(found.message, "no register is free for the value this store passes through (u32)")
        self.assertEqual([note.message for note in found.notes],
                         ["a store of `mem[...]` or of a constant loads the value into X or Y first",
                          "Y is held by the shift channel `rx`", "X is held by the shift channel `tx`"])

    def test_a_tick_borrows_nothing(self):
        for line in ("tick { mem[0] = mem[4] }", "tick { mem[0] = 5 }"):
            self.assertEqual(front.codes(front.program(line, params=self.TX, bind="")), ("E0814",), line)
        self.assertEqual(front.codes(front.program("let x: u32\ntick { x = 0x12345 }", params=self.TX, bind="")),
                         ("E0819",))


class PredicateTest(unittest.TestCase):
    def test_testable_predicates(self):
        cond_loc = at(AFTER_REGS + 2, 4)
        cases = {
            "p == 1": k.level("p", 1, cond_loc),
            "p == 0": k.level("p", 0, cond_loc),
            "d[3] == 0": k.level(ir.PinRef("d", 3), 0, cond_loc),
            "e == 1": k.level(ir.EventRef("e"), 1, cond_loc),
            "x == y": k.compare("x", Cond.EQ, "y", cond_loc),
            "x != 0": k.compare("x", Cond.NEQ, k.ZERO, cond_loc),
            "x != ZERO_VALUE": k.compare("x", Cond.NEQ, k.ZERO, cond_loc),
            "x > y": k.compare("x", Cond.GT, "y", cond_loc),
            "x < y": k.compare("x", Cond.LT, "y", cond_loc),
            "a-- == 0": k.compare("a", Cond.EQDEC, k.ZERO, cond_loc),
            "a-- != y": k.compare("a", Cond.NEQDEC, "y", cond_loc),
        }
        for text, expected in cases.items():
            stmt = front.lexical(REGS + f"if {text} {{ idle 1 }} else {{ idle 2 }}", before=CONSTS)[-1]
            self.assertEqual(stmt.cond, expected, text)
        # without `else` a decrement is tested as its opposite, which one JMP skips on: EQDEC and NEQDEC
        # decrement whether they jump or not (P2)
        for text, opposite in (("a-- == 0", Cond.NEQDEC), ("a-- != y", Cond.EQDEC)):
            stmt = front.lexical(REGS + f"if {text} {{ idle 1 }}", before=CONSTS)[-1]
            self.assertEqual(stmt.cond, dataclasses.replace(cases[text], cond=opposite), text)
            self.assertEqual((len(stmt.then), len(stmt.orelse)), (0, 1), text)

    def test_if_else_and_loop_while(self):
        body = front.lexical("if p == 1 { idle 1 } else { idle 2 }\nloop { idle 3 } while r == 0\n"
                          "if p == 0 { idle 1 } else if r == 1 { idle 2 }")
        self.assertEqual(body[0], k.if_(k.level("p", 1, at(2, 4)), [k.tick(loc=at(2, 13))],
                                        [k.tick(hold=1, loc=at(2, 29))], loc=at(2)))
        self.assertEqual(body[1], k.loop(k.tick(hold=2, loc=at(3, 8)), while_=k.level("r", 0, at(3, 23)), loc=at(3)))
        nested = body[2].orelse[0]
        self.assertEqual(nested.cond, k.level("r", 1, at(4, 30)))
        self.assertEqual(body[2].orelse, (nested,))

    def test_waitable_predicates(self):
        cases = {
            "p == 1": ir.PinRef("p"),
            "d[2] == 1": ir.PinRef("d", 2),
            "e == 1": ir.EventRef("e"),
            "trigger.GPTIM1_UPDATE == 1": ir.Trigger(2),
            "trigger.PTM1_EVT7 == 1": ir.Trigger(127),
            "pad.PA05 == 1": ir.Pad(5),
            "pad.PA79 == 1": ir.Pad(79),
            "rx.full == 1": ir.FifoFlag("rx", ir.Flag.FULL),
            "tx.empty == 1": ir.FifoFlag("tx", ir.Flag.EMPTY),
        }
        for text, signal in cases.items():
            self.assertEqual(front.lexical(f"wait {text} hold 4")[0], ir.Wait(ir.Until(signal, 1, at(2)), 4, at(2)),
                             text)
        self.assertEqual(front.lexical("wait p == 0")[0].until.level, 0)
        self.assertEqual(front.lexical("let t = wait r == 0 hold 1")[0],
                         ir.Wait(ir.Until(ir.PinRef("r"), 0, at(2, 9)), 1, at(2), "t"))

    def test_a_predicate_of_the_other_class(self):
        cases = ["if rx.full == 1 { idle 1 }", "if trigger.DCMI_VSYNC == 1 { idle 1 }", "if pad.PA01 == 1 { idle 1 }",
                 "loop { idle 1 } while tx.empty == 0", "wait x == y", "wait x-- != 0", "wait a == 0"]
        for line in cases:
            error = front.refused(front.program(REGS + line))
            self.assertEqual(error.codes, ("E0807",), line)
        message = front.refused(front.program("if rx.full == 1 { idle 1 }")).diagnostics[0]
        self.assertIn("can be waited for, not tested", message.message)
        self.assertIn("`wait rx.full == b`", message.hint)
        message = front.refused(front.program(REGS + "wait x == y")).diagnostics[0]
        self.assertIn("WAIT has no register source", message.message)

    def test_predicates_no_instruction_has(self):
        cases = {"if p != 1 { idle 1 }": "E0821", "if x-- > 0 { idle 1 }": "E0821", "if p-- == 0 { idle 1 }": "E0821",
                 "if x-- == 0 { idle 1 }": "E0821", "wait p != 1": "E0821", "if x == tx.fifo { idle 1 }": "E0821",
                 "if x { idle 1 }": "E0821",
                 "if q[0] == 1 { idle 1 }": "E0803", "if d == 1 { idle 1 }": "E0803", "wait sck == 1": "E0803",
                 "wait trigger.NOPE == 1": "E0801", "wait pad.PA99 == 1": "E0801", "wait trigger == 1": "E0803",
                 "wait rx.half == 1": "E0803"}
        for line, code in cases.items():
            self.assertEqual(front.codes(front.program(REGS + line)), (code,), line)

    def test_a_decrement_of_a_32_bit_register(self):
        error = front.refused(front.program(REGS + "loop { idle 1 } while x-- != 0"))
        self.assertEqual(error.codes, ("E0821",))
        found = error.diagnostics[0]
        self.assertEqual(found.message, "`x--` decrements a u32")
        self.assertIn("only decrements A and B", found.notes[0].message)

    def test_predicates_in_more_than_one_instruction(self):
        cond_loc = at(AFTER_REGS, 4)
        loaded = front.lexical(REGS + "if x == 5 { idle 1 }")[3:]
        self.assertEqual([type(stmt).__name__ for stmt in loaded], ["RegDecl", "Tick", "If"])
        self.assertEqual(loaded[0].place, Reg.A)
        self.assertEqual(loaded[2].cond, k.compare("x", Cond.EQ, loaded[0].name, cond_loc))
        # `x >= y` is the test `x < y` with the arms swapped
        swapped = front.lexical(REGS + "if x >= y { idle 1 }")[3]
        self.assertEqual((swapped.cond, swapped.then, len(swapped.orelse)), (k.compare("x", Cond.LT, "y", cond_loc),
                                                                             (), 1))


class CompileTimeTest(unittest.TestCase):
    def test_arithmetic(self):
        cases = {"1 + 2 * 3": 7, "10 - 3 - 2": 5, "1 << 2 + 1": 8, "6 & 3 | 8": 10, "1 | 2 ^ 3": 1, "-2 * 3": -6,
                 "2 * -3": -6, "(1 + 2) * 3": 9, "0x10 >> 2": 4, "~0 & 0xFF": 0xFF, "-7 / 2": -3, "-7 % 2": -1,
                 "7 / -2": -3, "7 % -2": 1, "7 / 2": 3, "0b1010_1010": 0xAA}
        for expr, value in cases.items():
            self.assertEqual(number(expr), value, expr)

    def test_truth_values(self):
        cases = {"1 < 2 && 2 < 3": True, "!true || false": False, "1 == 1": True, "1 != 1": False,
                 "3cyc > 2cyc": True, "1cyc + 1cyc == 2cyc": True,
                 "2 >= 3": False, "2 <= 2": True, "true == false": False}
        for expr, value in cases.items():
            self.assertEqual(truth(expr), value, expr)

    def test_cycles(self):
        self.assertEqual(front.lexical("idle 3cyc + 2cyc\nidle 2 * 3cyc\nidle 6cyc / 2\nidle 6cyc / 2cyc\n"
                                    "idle 7cyc % 4cyc"),
                         tuple(k.tick(hold=hold, loc=at(line)) for line, hold in ((2, 4), (3, 5), (4, 2), (5, 2),
                                                                                  (6, 2))))
        for expr in ("3cyc + 2", "3cyc * 2cyc", "2 / 3cyc", "3cyc << 1", "3cyc == 3", "true + 1", "1 && true", "-true",
                     "!1", "~1cyc", "3cyc < 4"):
            self.assertEqual(front.codes(front.program("idle C", before=f"const C = {expr}")), ("E0806",), expr)

    def test_overflow(self):
        for expr in ("0x7FFF_FFFF_FFFF_FFFF + 1", "-0x7FFF_FFFF_FFFF_FFFF - 2", "1 << 63", "1 << 64", "1 >> -1",
                     "0x1_0000_0000_0000_0000", "(-0x7FFF_FFFF_FFFF_FFFF - 1) / -1", "2 * 0x4000_0000_0000_0000",
                     "-(-0x7FFF_FFFF_FFFF_FFFF - 1)"):
            self.assertEqual(front.codes(front.program("idle 1", before=f"const C = {expr}")), ("E0804",), expr)
        self.assertEqual(number("0x7FFF_FFFF_FFFF_FFFF - 0x7FFF_FFFF_FFFF_FFFE"), 1)

    def test_division_by_zero(self):
        for expr in ("1 / 0", "1 % 0", "1 / (2 - 2)", "4cyc / 0"):
            error = front.refused(front.program("idle 1", before=f"const C = {expr}"))
            self.assertEqual(error.codes, ("E0805",), expr)
        error = front.refused(front.program("idle 1", before="const C = 1 / 0"))
        self.assertEqual((error.diagnostics[0].loc.line, error.diagnostics[0].loc.col), (1, 13))

    def test_a_constant_defined_in_terms_of_itself(self):
        error = front.refused(front.program("idle 1", before="const A = B + 1\nconst B = A"))
        self.assertEqual(error.codes, ("E0808",))

    def test_values_of_the_wrong_kind(self):
        cases = {"let t = 5": "E0813", "idle -1": "E0806", "idle true": "E0806", "idle p": "E0806",
                 "let t = now\nstatic_assert(now - t == 3)": "E0806", "idle now": "E0806", "idle rise(p)": "E0806",
                 "comptime if 1 { idle 1 }": "E0806", "comptime for i in 0..2cyc { }": "E0806",
                 "wait p == 1 hold true": "E0806", "idle e[0]": "E0803", "idle e.x": "E0803",
                 "idle (1, 2)": "E0806"}
        for line, code in cases.items():
            self.assertEqual(front.codes(front.program(line)), (code,), line)

    def test_a_pin_past_the_last_of_its_group(self):
        self.assertEqual(front.lexical("q[3] = high")[0], k.tick(k.high("q", 3, at(2)), loc=at(2)))
        for line, message in (("q[4] = high", "`q` has the pins 0..3, not 4"),
                              ("q[-1] = high", "`q` has the pins 0..3, not -1"),
                              ("wait d[8] == 1", "`d` has the pins 0..7, not 8")):
            error = front.refused(front.program(line))
            self.assertEqual(error.codes, ("E0806",), line)
            self.assertEqual(error.diagnostics[0].message, message, line)
            self.assertEqual(error.diagnostics[0].loc.col, line.index("[") + 2, line)


class ComptimeTest(unittest.TestCase):
    def test_for_runs_from_the_lower_bound_up_to_the_upper(self):
        self.assertEqual(front.lexical("comptime for i in 0..3 { idle i + 1 }"),
                         tuple(k.tick(hold=hold, loc=at(2, 26)) for hold in range(3)))
        self.assertEqual(front.lexical("comptime for i in 2..5 { idle i }")[0], k.tick(hold=1, loc=at(2, 26)))
        self.assertEqual(front.lexical("comptime for i in 2..2 { idle 1 }\nidle 1"), (k.tick(loc=at(3)),))
        self.assertEqual(front.lexical("comptime for i in 3..1 { idle 1 }\nidle 1"), (k.tick(loc=at(3)),))

    def test_for_over_the_pins_of_a_group(self):
        body = front.lexical("comptime for i in 0..8 { wait d[i] == 1 }")
        self.assertEqual([stmt.until.signal for stmt in body], [ir.PinRef("d", index) for index in range(8)])

    def test_if_picks_one_arm(self):
        text = "comptime if N > 0 { idle 1 } else comptime if N == 0 { idle 2 } else { idle 3 }"
        self.assertEqual(front.lexical(text, before="const N = 1"), (k.tick(loc=at(3, 21)),))
        self.assertEqual(front.lexical(text, before="const N = 0")[0].hold, 1)
        self.assertEqual(front.lexical(text, before="const N = -1")[0].hold, 2)
        self.assertEqual(front.lexical("comptime if false { idle 1 }\nidle 5")[0].hold, 4)

    def test_a_round_has_names_of_its_own_and_ends_its_bindings(self):
        body = front.body("comptime for i in 0..2 {\n  let t = now\n  let z: u16 in A\n  z = i\n"
                          "  static_assert(now - t == 1cyc)\n}", params="", bind="")
        self.assertEqual([type(stmt).__name__ for stmt in body],
                         ["LetNow", "RegDecl", "Tick", "Drop", "StaticAssert"] * 2)
        self.assertEqual([body[0].name, body[1].name, body[3].name, body[4].since], ["t#1", "z#1", "z#1", "t#1"])
        self.assertEqual([body[5].name, body[6].name, body[8].name, body[9].since], ["t#2", "z#2", "z#2", "t#2"])
        self.assertEqual(body[3].loc, at(4, 3))
        text = front.program("comptime for i in 0..2 {\n  let z: u16 in A\n  z = i\n}\nlet w: u16 in A\nw = 1",
                             params="", bind="")
        self.assertEqual(len(pipeline.build(front.unit(text)).words), 3)

    def test_the_variable_is_seen_inside_only(self):
        self.assertEqual(front.codes(front.program("comptime for i in 0..2 { idle 1 }\nidle i")), ("E0801",))

    def test_rounds_are_bounded(self):
        self.assertEqual(front.codes(front.program(f"comptime for i in 0..{4097} {{ idle 0 }}\nidle 1")), ("E0815",))
        self.assertEqual(len(front.lexical(f"comptime for i in 0..{4096} {{ idle 0 }}\nidle 1")), 4097)


FNS = """fn two(p: In<1>) {
    wait p == 1
    inner(p)
}
fn inner(p: In<1>) {
    wait p == 0
}"""


class FunctionTest(unittest.TestCase):
    def test_inlined_nodes_carry_the_chain_of_calls(self):
        body = front.lexical("    two(r)", before=FNS)
        outer = CallSite(front.FILE, 9, 5, "two")
        inner = CallSite(front.FILE, 3, 5, "inner")
        self.assertEqual(body, (k.wait(ir.PinRef("r"), 1, loc=at(2, 5, outer)),
                                k.wait(ir.PinRef("r"), 0, loc=at(6, 5, outer, inner))))

    def test_the_value_of_a_function_is_its_last_wait(self):
        body = front.lexical("let t = two(d[3])\nstatic_assert(now - t == 1cyc)", before=FNS)
        self.assertEqual([stmt.bind for stmt in body[:2]], [None, "t"])
        self.assertEqual(body[1].until.signal, ir.PinRef("d", 3))
        self.assertEqual(body[2], k.static_assert("t", 1, loc=at(10)))

    def test_the_value_of_a_function_is_its_last_wait_with_its_locals_around_it(self):
        before = "fn f(p: In<1>) {\n  let z: u16 in A\n  z = 1\n  wait p == 1\n}"
        body = front.lexical("let t = f(r)\nstatic_assert(now - t == 1cyc)", before=before)
        self.assertEqual([type(stmt).__name__ for stmt in body], ["RegDecl", "Tick", "Wait", "StaticAssert"])
        self.assertEqual((body[0].name, body[2].bind), ("f.z", "t"))
        body = front.body("let t = f(r)\nstatic_assert(now - t == 1cyc)", before=before)
        self.assertEqual([type(stmt).__name__ for stmt in body], ["RegDecl", "Tick", "Drop", "Wait", "StaticAssert"])
        self.assertEqual((body[2].name, body[3].bind), ("f.z", "t"))

    def test_a_function_without_a_value(self):
        before = ("fn f(p: In<1>) {\n  wait p == 1\n  idle 1\n}\nfn g() -> Instant {\n  idle 1\n}\n"
                  "fn h() -> u32 {\n  idle 1\n}")
        self.assertEqual(front.codes(front.program("let t = f(p)", before=before)), ("E0810",))
        self.assertEqual(front.codes(front.program("g()", before=before)), ("E0810",))
        self.assertEqual(front.codes(front.program("h()", before=before)), ("E0816",))
        self.assertEqual(front.codes(front.program("let t = f", before=before)), ("E0813",))

    def test_arguments(self):
        before = ("fn pulse(pin: Out<1>, n: int, len: cyc, on: bool, c: ShiftIn, g: In<8>, ev: Event, r: Reg) {\n"
                  "  comptime for i in 0..n { pin = toggle }\n  idle len\n  comptime if on { c.sample(g) }\n"
                  "  ev.set()\n  r += 1\n}")
        call = "pulse(sck, 2, 3cyc, true, rx, d, e, a)"
        body = front.lexical("let a: u16 in A\n" + call, before=before)
        self.assertEqual([type(stmt).__name__ for stmt in body], ["RegDecl"] + ["Tick"] * 6)
        self.assertEqual(body[1].effects[0].pin, ir.PinRef("sck"))
        self.assertEqual(body[3].hold, 2)
        self.assertEqual(body[4].effects[0], k.sample("d", "rx", at(4, 20, CallSite(front.FILE, 10, 1, "pulse"))))
        self.assertEqual(body[6].effects[0].dst, ir.Named("a"))
        for bad in ("pulse(sck, 2, 3, true, rx, d, e, a)", "pulse(q, 2, 3cyc, true, rx, d, e, a)",
                    "pulse(sck, 2cyc, 3cyc, true, rx, d, e, a)", "pulse(sck, 2, 3cyc, 1, rx, d, e, a)",
                    "pulse(sck, 2, 3cyc, true, tx, d, e, a)", "pulse(sck, 2, 3cyc, true, rx, p, e, a)",
                    "pulse(sck, 2, 3cyc, true, rx, d, p, a)", "pulse(sck, 2, 3cyc, true, rx, d, e, 1)",
                    "pulse(sck, 2)"):
            self.assertEqual(front.codes(front.program("let a: u16 in A\n" + bad, before=before)), ("E0809",), bad)
        self.assertEqual(front.lexical("rise(d[3])")[1].until.signal, ir.PinRef("d", 3))

    def test_parameter_types(self):
        for decl in ("fn f(n: u7) { idle 1 }", "fn f(c: ShiftIn<dir = Right>) { idle 1 }", "fn f(n: int<3>) { idle 1 }",
                     "fn f(g: In<8, 2>) { idle 1 }"):
            self.assertEqual(front.codes(front.program("f(rx)", before=decl)), ("E0816",), decl)

    def test_a_function_sees_its_parameters_and_the_items_only(self):
        before = "fn f() {\n  x += 1\n}"
        self.assertEqual(front.codes(front.program(REGS + "f()", before=before)), ("E0801",))
        self.assertEqual(front.lexical("f()", before="const N = 2\nfn f() {\n  idle N\n}")[0].hold, 1)

    def test_recursion(self):
        self.assertEqual(front.codes(front.program("f()", before="fn f() {\n  f()\n}")), ("E0808",))
        error = front.refused(front.program("a()", before="fn a() {\n  b()\n}\nfn b() {\n  a()\n}"))
        self.assertEqual(error.codes, ("E0808",))
        self.assertIn("a -> b -> a", error.diagnostics[0].message)

    def test_statements_a_function_cannot_hold(self):
        cases = {"fn f() {\n  break\n}": "loop { f() }", "fn f() {\n  continue\n}": "loop { f() }",
                 "fn f() {\n  pub let z: u32 in X\n}": "f()"}
        for before, body in cases.items():
            self.assertEqual(front.codes(front.program(body, before=before)), ("E0817",), before)
        body = front.lexical("f()", before="fn f() {\n  loop {\n    break\n  }\n  idle 1\n}")
        self.assertIsInstance(body[0].body[0], ir.Break)

    def test_locals_get_names_of_their_own_and_end_with_their_last_use(self):
        before = "fn f() {\n  let t = now\n  let z: u16 in A\n  z = 1\n  static_assert(now - t == 1cyc)\n}"
        body = front.body("f()\nf()", before=before, params="", bind="")
        self.assertEqual([stmt.name for stmt in body if isinstance(stmt, (ir.LetNow, ir.RegDecl, ir.Drop))],
                         ["f.t", "f.z", "f.z", "f.t#1", "f.z#1", "f.z#1"])
        first = CallSite(front.FILE, 8, 1, "f")
        self.assertEqual(body[3], k.drop("f.z", at(3, 3, first)))
        self.assertEqual(len(pipeline.build(front.unit(front.program("f()\nf()", before=before, params="",
                                                                       bind=""))).words), 2)

    def test_the_standard_library_is_seen_and_a_definition_shadows_it(self):
        body = front.lexical("rise(p)")
        self.assertEqual([stmt.loc.file for stmt in body], [frontend.STD_FILE] * 2)
        self.assertEqual([stmt.until.level for stmt in body], [0, 1])
        self.assertEqual([stmt.loc.line for stmt in body], [6, 7])
        shadowed = front.lexical("rise(p)", before="fn rise(p: In<1>) {\n  wait p == 1\n}")
        self.assertEqual(shadowed, (k.wait("p", 1, loc=at(2, 3, CallSite(front.FILE, 5, 1, "rise"))),))
        self.assertEqual(front.codes(front.program("rise(p)", before="const rise = 1")), ("E0803",))
        self.assertIn("fn rise", frontend.std_source())

    def test_calls_of_what_is_no_function(self):
        cases = {"N(1)": "E0803", "nothing(1)": "E0801", "t()": "E0803"}
        for line, code in cases.items():
            self.assertEqual(front.codes(front.program(line, before=CONSTS)), (code,), line)


SIG = "fn f(p: In<1>) ! {{ {sig} }} {{\n{body}\n}}"


def signature(sig: str, body: str, call: str = "f(p)", **kwargs):
    return front.program(call, before=SIG.format(sig=sig, body=body), **kwargs)


class SignatureTest(unittest.TestCase):
    def assert_holds(self, sig, body, **kwargs):
        text = signature(sig, body, **kwargs)
        plain = text.replace(f"! {{ {sig} }} ", "")
        self.assertEqual(front.unit(text), front.unit(plain), sig)

    def assert_refused(self, sig, body, **kwargs):
        error = front.refused(signature(sig, body, **kwargs))
        self.assertEqual(error.codes, ("E0811",), sig)
        return error.diagnostics[0]

    def test_words(self):
        self.assert_holds("words: 2", "  wait p == 0\n  wait p == 1")
        # a proc without an instruction is refused (E0303): the call is followed by one
        self.assert_holds("words: 0", "  idle 0", call="f(p)\nidle 1")
        found = self.assert_refused("words: 1", "  wait p == 0\n  wait p == 1")
        self.assertIn("takes 2 words here, and its signature declares 1", found.message)
        self.assertEqual([(note.loc.line, note.loc.col) for note in found.notes], [(1, 20)])

    def test_time(self):
        self.assert_holds("time: 3cyc", "  idle 3")
        self.assert_holds("time: 2cyc..", "  idle 3")
        self.assert_holds("time: 1cyc..3cyc", "  idle 3")
        self.assert_holds("time: 2cyc..", "  wait p == 0\n  wait p == 1")
        self.assert_holds("time: 0cyc", "  idle 0", call="f(p)\nidle 1")
        self.assertIn("takes 3 cycles here", self.assert_refused("time: 2cyc", "  idle 3").message)
        self.assert_refused("time: 4cyc..", "  idle 3")
        self.assert_refused("time: 1cyc..2cyc", "  idle 3")
        found = self.assert_refused("time: 2cyc..5cyc", "  wait p == 0\n  wait p == 1")
        self.assertIn("takes 2.. cycles", found.message)
        self.assertIn("never returns", self.assert_refused("time: 1cyc..", "  loop {\n    idle 2\n  }").message)

    def test_time_follows_the_channel_a_call_passes(self):
        before = "fn grab(c: ShiftIn, g: In<8>) ! { time: 1cyc } {\n  c.sample(g)\n}"
        timed = "d: In<8>, rx: ShiftIn<dir = Right, push_every = 8, block = false>"
        stalls = "d: In<8>, rx: ShiftIn<dir = Right, push_every = 8, block = true>"
        front.unit(front.program("grab(rx, d)", before=before, params=timed, bind="d = CH[0..8]"))
        error = front.refused(front.program("grab(rx, d)", before=before, params=stalls, bind="d = CH[0..8]"))
        self.assertEqual(error.codes, ("E0811",))
        self.assertIn("1.. cycles", error.diagnostics[0].message)

    def test_registers(self):
        before = "fn bump(r: Reg) ! {{ regs: [{regs}] }} {{\n  r += 1\n}}"
        for place, regs in (("A", "A"), ("XH", "X"), ("XH", "XH, A"), ("A", "B, A")):
            # `z` is written before `bump` reads it (E0607)
            text = front.program(f"let z: u{32 if place in 'XY' else 16} in {place} = 0\nbump(z)",
                                 before=before.format(regs=regs), params="", bind="")
            front.unit(text)
        for place, regs in (("X", "A"), ("X", "XH"), ("A", "")):
            text = front.program(f"let z: u{32 if place in 'XY' else 16} in {place}\nbump(z)",
                                 before=before.format(regs=regs), params="", bind="")
            self.assertEqual(front.codes(text), ("E0811",), (place, regs))
        sample = "fn grab(c: ShiftIn, g: In<8>) ! { regs: [] } {\n  c.sample(g)\n}"
        error = front.refused(front.program("grab(rx, d)", before=sample))
        self.assertIn("uses Y", error.diagnostics[0].message)
        local = "fn tmp() ! { regs: [B] } {\n  let t: u16 in A\n  t = 1\n}"
        self.assertIn("uses A", front.refused(front.program("tmp()", before=local)).diagnostics[0].message)
        self.assertEqual(front.codes(front.program("let z: u16 in A\nbump(z)", before=before.format(regs="Q"))),
                         ("E0813",))

    def test_every_call_is_checked_where_it_is(self):
        before = "fn f(n: int) ! { words: 1 } {\n  comptime for i in 0..n { idle 1 }\n}"
        error = front.refused(front.program("f(1)\nf(2)\nf(3)", before=before))
        self.assertEqual([(each.code, each.loc.line) for each in error.diagnostics], [("E0811", 6), ("E0811", 7)])

    def test_the_signatures_of_the_standard_library_hold(self):
        front.unit(front.program("rise(p)\nfall(r)"))


class NameTest(unittest.TestCase):
    def test_a_name_that_is_not_defined(self):
        error = front.refused(front.program(REGS + "x = y + M", before="const N = 1\nconst MM = 2"))
        self.assertEqual(error.codes, ("E0801",))
        self.assertEqual(error.diagnostics[0].hint, "did you mean `MM`?")

    def test_a_name_defined_twice(self):
        self.assertEqual(front.codes(front.program("idle 1", before="const A = 1\nfn A() {\n  idle 1\n}")), ("E0802",))
        self.assertEqual(front.codes(front.program("idle 1", params="a: In<1>, a: In<1>", bind="a = CH0")),
                         ("E0802",))
        self.assertEqual(front.codes(front.program("idle 1", before="proc t() {\n  idle 1\n}")), ("E0802",))

    def test_a_name_of_another_kind(self):
        cases = {REGS + "let t = now\nstatic_assert(now - x == 1cyc)": "E0803", "idle trigger": "E0803"}
        for body, code in cases.items():
            self.assertEqual(front.codes(front.program(body)), (code,), body)

    def test_register_declarations(self):
        self.assertEqual(front.lexical("pub let x: u32 in X\nlet b: u16 in B")[:2],
                         (k.reg("x", Reg.X, pub=True, loc=at(2)), k.reg("b", Reg.B, loc=at(3))))
        for decl in ("let x: u16 in X", "let x: u32 in A", "let x: u32 in XH", "let x: u8 in A", "let x: u32 in Z",
                     "let x: u16 in ZERO"):
            self.assertEqual(front.codes(front.program(decl)), ("E0813",), decl)

    def test_proc_parameters(self):
        proc = front.unit(front.program("idle 1", params="rx: ShiftIn<dir = Left, push_every = 8, block = true, "
                                        "extra_shift = 24>, tx: ShiftOut<dir = Right, pop_every = 16, block = false>",
                                        bind="")).proc
        self.assertEqual(proc.params, (k.shift_in("rx", False, 8, True, 24, at(1, 8)),
                                       k.shift_out("tx", True, 16, False, 0, at(1, 81))))
        for params in ("rx: ShiftIn<dir = Right, block = false>",
                       "rx: ShiftIn<dir = Up, push_every = 8, block = false>",
                       "rx: ShiftIn<dir = Right, push_every = 8, block = false, depth = 3>",
                       "rx: ShiftIn<dir = Right, dir = Left, push_every = 8, block = false>",
                       "rx: ShiftIn<Right, 8, false>", "p: In", "p: In<1, 2>", "p: Pin<1>", "e: Event<1>", "n: int"):
            self.assertEqual(front.codes(front.program("idle 1", params=params, bind="")), ("E0816",), params)
        self.assertEqual(front.codes(front.program("idle 1", params="rx: ShiftIn<dir = Right, push_every = 8cyc, "
                                                   "block = false>", bind="")), ("E0806",))
        prescaled = front.program("idle 1", params="", bind="").replace(") {", ") psc 2 * 3 {", 1)
        self.assertEqual(front.unit(prescaled).proc.psc, 6)


class BindingTest(unittest.TestCase):
    def test_a_channel_range_outside_the_chip_is_refused_from_its_bounds(self):
        # The widest ranges have more channels than a list can hold: they are refused without one.
        cases = {"d = CH[2..0x7FFF_FFFF_FFFF_FFFF]": 16, "d = CH[-0x7FFF_FFFF_FFFF_FFFF - 1..10]": -(1 << 63),
                 "d = CH[12..20]": 16, "d = CH[-1..7]": -1, "p = CH16": 16, "p = CH[16..17]": 16}
        for bind, first in cases.items():
            name = bind.split(" ")[0]
            text = front.program("idle 1", bind=front.BIND.replace(f"{name} = CH[2..10]" if name == "d" else
                                                                   f"{name} = CH0", bind))
            error = front.refused(text)
            self.assertEqual(error.codes, ("E0903",), bind)
            self.assertEqual(error.diagnostics[0].message,
                             f"CH{first} does not exist: a core has the channels CH0..CH15", bind)
        empty = front.refused(front.program("idle 1", bind=front.BIND.replace("d = CH[2..10]", "d = CH[20..18]")))
        self.assertEqual(empty.codes, ("E0904",))
        self.assertIn("bound to 0 channels", empty.diagnostics[0].message)


class RecoveryTest(unittest.TestCase):
    def test_independent_errors_are_all_reported(self):
        text = front.program(REGS + "x = nothing\nidle -1\nwait x == y\nlet w: u16 in X\nx = 1")
        self.assertEqual(front.codes(text), ("E0801", "E0806", "E0807", "E0813"))

    def test_a_declaration_in_error_is_not_reported_again_where_it_is_used(self):
        self.assertEqual(front.codes(front.program("let w: u16 in X\nw = 1\nw += 2")), ("E0813",))
        self.assertEqual(front.codes(front.program("let t = f(nothing)\nstatic_assert(now - t == 1cyc)",
                                                   before="fn f(p: In<1>) {\n  wait p == 1\n}")), ("E0801",))
        self.assertEqual(front.codes(front.program("idle C\nidle C", before="const C = 1 / 0")), ("E0805",))

    def test_syntax_errors_stop_before_expansion(self):
        self.assertEqual(front.codes(front.program("x = = 1\nidle nothing")), ("E0703",))


if __name__ == "__main__":
    unittest.main()
