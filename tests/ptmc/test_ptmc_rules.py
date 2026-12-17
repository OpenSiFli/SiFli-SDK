#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Word counts, control flow and program-size limits."""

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

from ptmc.diag import PtmcError  # noqa: E402
from ptmc.kernel import ir  # noqa: E402
from ptmc.kernel import rules  # noqa: E402
from ptmc.kernel.rules import Ending  # noqa: E402
from ptmc.kernel.rules import Shape  # noqa: E402
from ptmc.machine.isa import Cond  # noqa: E402
from ptmc.machine.isa import Reg  # noqa: E402

#: A condition one JMP can test the negation of, and one it cannot.
PIN = k.level("p", 1)
GREATER = k.compare("x", Cond.GT, "y")
T = k.tick()
#: One of every statement that produces no instruction.
ZERO_WORD = (k.let("t"), k.drop("r"), k.static_assert("t", 2), k.reg("r", Reg.A), k.idle(0))


def shape(*body: ir.Stmt) -> Shape:
    return rules.shape(k.proc(*body))


def failure(*body: ir.Stmt) -> List[Tuple[str, str]]:
    """``(number, position)`` of what :func:`rules.check` reports for a proc with ``body``."""
    try:
        rules.check(k.proc(*body, loc=k.at(100)))
    except PtmcError as refused:
        return [(found.code, str(found.loc)) for found in refused.diagnostics]
    return []


class WordsTest(unittest.TestCase):
    def test_a_statement_that_produces_an_instruction_takes_one_word(self):
        for stmt in (T, k.tick(k.high("q"), hold=63), k.idle(1), k.idle(65536), k.wait("p", 1, hold=9),
                     k.wait("p", 1, bind="t"), k.brk(), k.cont()):
            self.assertEqual(rules.stmt_words(stmt), 1, stmt)

    def test_a_zero_word_statement_takes_none(self):
        for stmt in ZERO_WORD:
            self.assertEqual(rules.stmt_words(stmt), 0, stmt)
        self.assertEqual(rules.words(ZERO_WORD), 0)
        self.assertEqual(rules.emitting((k.let("t"), T, k.idle(0), k.brk())), ((1, T), (3, k.brk())))
        self.assertIsNone(rules.last_emitting(ZERO_WORD))
        self.assertEqual(rules.last_emitting((T, k.wait("p", 0), k.static_assert("t", 2))), k.wait("p", 0))

    def test_which_predicates_one_jump_can_negate(self):
        self.assertEqual(rules.negation(k.level("p", 1)), k.level("p", 0))
        self.assertEqual(rules.negation(k.level(ir.EventRef("e"), 0)), k.level(ir.EventRef("e"), 1))
        self.assertEqual(rules.negation(k.compare("x", Cond.EQ, "y")), k.compare("x", Cond.NEQ, "y"))
        self.assertEqual(rules.negation(k.compare("x", Cond.NEQ, k.ZERO)), k.compare("x", Cond.EQ, k.ZERO))
        for cond in (Cond.GT, Cond.LT, Cond.EQDEC, Cond.NEQDEC):
            self.assertIsNone(rules.negation(k.compare("x", cond, "y")), cond)

    def test_a_conditional_break_or_continue_is_one_jump(self):
        for leave in (k.brk(), k.cont()):
            for cond in (PIN, GREATER):
                plain = k.if_(cond, [leave])
                self.assertEqual(rules.stmt_words(plain), 1)
                self.assertEqual(rules.if_form(plain), rules.IfForm(leave, cond, False, 0, False))
                # zero word statements in either arm change nothing
                padded = k.if_(cond, [k.let("t"), leave], [k.idle(0), k.static_assert("t", 1)])
                self.assertEqual(rules.stmt_words(padded), 1)
                self.assertIs(rules.if_form(padded).jump, leave)

    def test_a_break_with_a_statement_next_to_it_is_an_ordinary_arm(self):
        # JMP over the arm, the tick, the JMP of the break
        self.assertEqual(rules.stmt_words(k.if_(PIN, [T, k.brk()])), 3)
        self.assertIsNone(rules.if_form(k.if_(PIN, [T, k.brk()])).jump)
        # JMP to the else arm, the break, the tick: nothing passes over the else arm
        self.assertEqual(rules.stmt_words(k.if_(PIN, [k.brk()], [T])), 3)
        self.assertIsNone(rules.if_form(k.if_(PIN, [k.brk()], [T])).jump)

    def test_an_if_without_else_words(self):
        arm = [T, T]
        # the negation jumps over the arm
        self.assertEqual(rules.stmt_words(k.if_(PIN, arm)), 3)
        self.assertEqual(rules.if_form(k.if_(PIN, arm)), rules.IfForm(None, k.level("p", 0), True, 0, False))
        # without a negation: the condition jumps to the arm, and a second JMP passes over it
        self.assertEqual(rules.stmt_words(k.if_(GREATER, arm)), 4)
        self.assertEqual(rules.if_form(k.if_(GREATER, arm)), rules.IfForm(None, GREATER, False, 1, True))
        # an else arm of zero word statements is no else arm
        self.assertEqual(rules.stmt_words(k.if_(PIN, arm, ZERO_WORD)), 3)
        self.assertEqual(rules.stmt_words(k.if_(GREATER, arm, ZERO_WORD)), 4)

    def test_an_if_with_two_arms(self):
        then, orelse = [T, T], [T, T, T]
        self.assertEqual(rules.stmt_words(k.if_(PIN, then, orelse)), 2 + 2 + 3)
        self.assertEqual(rules.if_form(k.if_(PIN, then, orelse)), rules.IfForm(None, k.level("p", 0), True, 0, True))
        self.assertEqual(rules.stmt_words(k.if_(GREATER, then, orelse)), 2 + 2 + 3)
        self.assertEqual(rules.if_form(k.if_(GREATER, then, orelse)), rules.IfForm(None, GREATER, False, 1, True))

    def test_no_jump_follows_an_arm_that_does_not_reach_its_end(self):
        # the then arm is placed first when the condition can be negated
        self.assertEqual(rules.stmt_words(k.if_(PIN, [T, k.brk()], [T, T])), 1 + 2 + 2)
        self.assertFalse(rules.if_form(k.if_(PIN, [T, k.brk()], [T, T])).skip)
        self.assertEqual(rules.stmt_words(k.if_(PIN, [T, T], [T, k.brk()])), 2 + 2 + 2)
        # and the else arm when it cannot
        self.assertEqual(rules.stmt_words(k.if_(GREATER, [T, T], [T, k.cont()])), 1 + 2 + 2)
        self.assertFalse(rules.if_form(k.if_(GREATER, [T, T], [T, k.cont()])).skip)
        self.assertEqual(rules.stmt_words(k.if_(GREATER, [T, k.cont()], [T, T])), 2 + 2 + 2)

    def test_a_then_arm_without_words_needs_no_negation(self):
        for cond in (PIN, GREATER):
            for then in ([], [k.let("t"), k.idle(0)]):
                stmt = k.if_(cond, then, [T, T])
                self.assertEqual(rules.stmt_words(stmt), 3)
                self.assertEqual(rules.if_form(stmt), rules.IfForm(None, cond, False, 1, False))
            # with no word in either arm the JMP is still there: its condition can decrement
            self.assertEqual(rules.stmt_words(k.if_(cond)), 1)

    def test_a_loop_takes_its_body_and_one_jump(self):
        self.assertEqual(rules.stmt_words(k.loop(T, T)), 3)
        self.assertEqual(rules.stmt_words(k.loop(T, T, while_=PIN)), 3)
        self.assertEqual(rules.stmt_words(k.loop(T, k.if_(PIN, [k.brk()]), T)), 4)
        self.assertEqual(rules.stmt_words(k.loop()), 1)
        self.assertEqual(rules.stmt_words(k.loop(k.loop(T, while_=PIN), T)), 4)

    def test_a_forever_loop_whose_body_does_not_reach_its_end_has_no_jump_back(self):
        self.assertEqual(rules.stmt_words(k.loop(T, k.brk())), 2)
        self.assertEqual(rules.stmt_words(k.loop(T, k.cont())), 2)
        self.assertFalse(rules.loop_jump(k.loop(T, k.cont())))
        self.assertEqual(rules.stmt_words(k.loop(k.if_(PIN, [T, k.brk()], [T, k.cont()]))), 1 + 2 + 2)
        # the test of a while loop is a word of its own, whichever way the body is left
        self.assertEqual(rules.stmt_words(k.loop(T, k.cont(), while_=PIN)), 3)
        self.assertTrue(rules.loop_jump(k.loop(T, k.cont(), while_=PIN)))

    def test_what_leaves_a_loop_and_what_reaches_the_end_of_a_block(self):
        inner = k.loop(k.if_(PIN, [k.brk()]), k.if_(GREATER, [k.cont()]))
        self.assertTrue(rules.breaks(inner.body))
        self.assertTrue(rules.continues(inner.body))
        # the break and the continue of a loop inside are not those of the loop around it
        self.assertFalse(rules.breaks((T, inner)))
        self.assertFalse(rules.continues((T, inner)))
        self.assertTrue(rules.breaks((k.if_(PIN, [T], [T, k.brk()]),)))

        self.assertTrue(rules.falls(()))
        self.assertTrue(rules.falls((T, k.if_(PIN, [k.brk()]))))
        self.assertFalse(rules.falls((T, k.brk())))
        self.assertFalse(rules.falls((k.if_(PIN, [k.brk()], [k.cont()]), T)))
        self.assertFalse(rules.completes(k.loop(T)))
        self.assertTrue(rules.completes(inner))
        self.assertTrue(rules.completes(k.loop(T, while_=PIN)))
        self.assertTrue(rules.completes(k.loop(T, k.cont(), while_=PIN)))
        self.assertFalse(rules.completes(k.loop(k.loop(T, k.brk()), k.loop(T))))
        # a while loop whose condition no path reaches ends as little as a forever loop
        self.assertFalse(rules.completes(k.loop(T, k.loop(T), while_=PIN)))
        self.assertTrue(rules.condition_reached(k.loop(k.if_(PIN, [k.cont()]), k.brk(), while_=GREATER)))
        self.assertFalse(rules.condition_reached(k.loop(T, k.brk(), while_=GREATER)))


class ShapeTest(unittest.TestCase):
    """How a proc ends: the three steps, in their order."""

    def test_step_1_the_outermost_forever_loop_is_the_restart_of_the_core(self):
        self.assertEqual(shape(k.loop(T, T)), Shape(Ending.WRAP, 2, (0,)))
        self.assertEqual((shape(k.loop(T, T)).rep, shape(k.loop(T, T)).end0), (255, 1))
        self.assertEqual(shape(k.loop(T, k.wait("p", 1))), Shape(Ending.WRAP, 2, (0,)))
        self.assertEqual(shape(k.loop(T, k.if_(PIN, [k.cont()]), T)), Shape(Ending.WRAP, 3, (0,)))
        # the break of a loop inside is not a break of the loop that wraps
        self.assertEqual(shape(k.loop(k.loop(k.if_(PIN, [k.brk()]), T), T)), Shape(Ending.WRAP, 4, (0,)))

    def test_step_1_looks_at_the_statements_that_produce_instructions(self):
        before = (k.reg("r", Reg.A), k.let("t"), k.idle(0))
        self.assertEqual(shape(*before, k.loop(T, T)), Shape(Ending.WRAP, 2, (3,)))
        # the last statement of the body is an assertion, the last instruction a tick
        body = (k.let("t"), k.tick(k.high("sck")), k.tick(k.low("sck")), k.static_assert("t", 2))
        self.assertEqual(shape(k.loop(*body)), Shape(Ending.WRAP, 2, (0,)))

    def test_step_1_does_not_hold(self):
        # a body of one word: the instruction and a jump back, and no end address
        self.assertEqual(shape(k.loop(k.idle(101))), Shape(Ending.NEVER, 2))
        # a break of the loop: it is not forever
        self.assertEqual(shape(k.loop(T, k.if_(PIN, [k.brk()]), T)), Shape(Ending.MARKER, 5))
        # the body does not end in a tick or a wait
        self.assertEqual(shape(k.loop(T, T, k.if_(PIN, [k.cont()]))), Shape(Ending.NEVER, 4))
        self.assertEqual(shape(k.loop(T, k.loop(T, while_=PIN))), Shape(Ending.NEVER, 4))
        # an instruction before the loop
        self.assertEqual(shape(T, k.loop(T, T)), Shape(Ending.NEVER, 4))
        # a while loop is not forever
        self.assertEqual(shape(k.loop(T, T, while_=PIN)), Shape(Ending.MARKER, 4))

    def test_step_2_a_proc_whose_end_no_path_reaches_has_no_end_address(self):
        for body in ((k.loop(k.idle(101)),), (T, T, k.loop(T)), (k.loop(),),
                     (k.loop(k.loop(T, k.if_(PIN, [k.brk()])), k.if_(PIN, [T])),)):
            found = shape(*body)
            self.assertIs(found.ending, Ending.NEVER, body)
            self.assertEqual((found.rep, found.end0), (0, 0), body)
            self.assertEqual(found.words, rules.words(body))

    def test_step_3_the_last_instruction_is_the_end_address(self):
        self.assertEqual(shape(T, T), Shape(Ending.LAST, 2))
        self.assertEqual((shape(T, T).rep, shape(T, T).end0), (0, 1))
        self.assertEqual(shape(T, k.loop(T, while_=PIN), k.wait("p", 1)), Shape(Ending.LAST, 4))
        self.assertEqual(shape(T, k.wait("p", 1), k.static_assert("t", 1), k.idle(0)), Shape(Ending.LAST, 2))
        self.assertEqual(shape(k.loop(T, k.brk()), T), Shape(Ending.LAST, 3))

    def test_step_3_an_end_marker_is_appended(self):
        # one word: address 0 is never an end address
        self.assertEqual(shape(T), Shape(Ending.MARKER, 2))
        self.assertEqual(shape(k.wait("p", 1)), Shape(Ending.MARKER, 2))
        self.assertEqual((shape(T).rep, shape(T).end0), (0, 1))
        # the last instruction is a jump
        self.assertEqual(shape(T, T, k.if_(PIN, [T])), Shape(Ending.MARKER, 5))
        self.assertEqual(shape(T, k.loop(T, while_=PIN)), Shape(Ending.MARKER, 4))
        self.assertEqual(shape(k.loop(k.if_(PIN, [k.brk()]), k.idle(101))), Shape(Ending.MARKER, 4))
        self.assertEqual(shape(k.loop(k.if_(PIN, [k.brk()]), k.idle(101))).end0, 3)

    def test_a_proc_that_ends_without_an_instruction_is_an_error(self):
        for body in ((), (k.idle(0),), ZERO_WORD):
            with self.assertRaises(PtmcError) as raised:
                rules.shape(k.proc(*body, loc=k.at(7)))
            found = raised.exception.diagnostics[0]
            self.assertEqual((found.code, str(found.loc)), ("E0303", "test.ptm:7:1"))
            self.assertIn("idle 1", found.hint)
        # an `idle 0` next to an instruction is taken out and the proc is not empty
        self.assertEqual(shape(k.idle(0), T), Shape(Ending.MARKER, 2))

    def test_zero_word_statements_change_no_step(self):
        z = ZERO_WORD
        for body in ((k.loop(T, T),), (k.loop(T),), (T, T), (T,), (T, k.if_(PIN, [T])),
                     (k.loop(k.if_(PIN, [k.brk()]), T),)):
            padded = tuple(stmt for each in body for stmt in (*z, each))
            self.assertEqual(shape(*padded).ending, shape(*body).ending, body)
            self.assertEqual(shape(*padded).words, shape(*body).words, body)


class CheckTest(unittest.TestCase):
    """Statements that cannot execute."""

    def test_a_statement_after_one_that_never_completes(self):
        late = k.tick(loc=k.at(9))
        self.assertEqual(failure(k.loop(T), late), [("E0301", "test.ptm:9:1")])
        self.assertEqual(failure(k.loop(T, k.brk(), late)), [("E0301", "test.ptm:9:1")])
        self.assertEqual(failure(k.loop(T, k.cont(), late)), [("E0301", "test.ptm:9:1")])
        self.assertEqual(failure(k.loop(k.if_(PIN, [k.brk()], [k.cont()]), late)), [("E0301", "test.ptm:9:1")])
        self.assertEqual(failure(k.loop(T, k.loop(T), late)), [("E0301", "test.ptm:9:1")])
        # a statement that produces no instruction cannot execute there either
        self.assertEqual(failure(k.loop(T), k.static_assert("t", 1, loc=k.at(9))), [("E0301", "test.ptm:9:1")])

    def test_a_statement_after_one_that_can_complete(self):
        self.assertEqual(failure(k.loop(T, k.if_(PIN, [k.brk()])), T), [])
        self.assertEqual(failure(k.loop(k.if_(PIN, [k.brk()], [T]), T), T), [])
        self.assertEqual(failure(k.loop(T, while_=PIN), T), [])
        self.assertEqual(failure(k.loop(k.loop(T, k.brk()), T)), [])

    def test_the_first_statement_of_each_block_that_cannot_execute_is_reported(self):
        body = (
            k.loop(k.brk(), k.tick(loc=k.at(3)), k.tick(loc=k.at(4))),
            k.loop(k.if_(PIN, [k.cont(), k.tick(loc=k.at(6))]), T),
            k.loop(T, loc=k.at(8)),
            k.tick(loc=k.at(9)),
        )
        self.assertEqual(failure(*body),
                         [("E0301", "test.ptm:3:1"), ("E0301", "test.ptm:6:1"), ("E0301", "test.ptm:8:1")])

    def test_the_diagnostic_names_the_statement_that_does_not_complete(self):
        with self.assertRaises(PtmcError) as raised:
            rules.check(k.proc(k.loop(T, loc=k.at(2)), k.tick(loc=k.at(5))))
        found = raised.exception.diagnostics[0]
        self.assertEqual([(note.message, str(note.loc)) for note in found.notes],
                         [("this loop has no `break`, so it never ends", "test.ptm:2:1")])

    def test_a_loop_condition_no_path_reaches(self):
        cond = k.level("p", 1, loc=k.at(6, 13))
        self.assertEqual(failure(k.loop(T, k.brk(), while_=cond)), [("E0302", "test.ptm:6:13")])
        self.assertEqual(failure(T, k.loop(k.if_(GREATER, [k.brk()], [T, k.brk()]), while_=cond)),
                         [("E0302", "test.ptm:6:13")])
        self.assertEqual(failure(k.loop(T, while_=cond)), [])
        # a continue goes to the condition
        self.assertEqual(failure(k.loop(k.if_(GREATER, [k.cont()]), k.brk(), while_=cond)), [])
        # without a break the loop does not end either, and what follows it cannot execute
        self.assertEqual(failure(k.loop(k.loop(T), while_=cond), k.tick(loc=k.at(9))),
                         [("E0302", "test.ptm:6:13"), ("E0301", "test.ptm:9:1")])

    def test_an_empty_proc_is_reported_when_nothing_else_is(self):
        self.assertEqual(failure(k.idle(0)), [("E0303", "test.ptm:100:1")])
        self.assertEqual(failure(k.let("t"), k.static_assert("t", 0)), [("E0303", "test.ptm:100:1")])
        self.assertEqual(failure(k.idle(0), T), [])


class SizeTest(unittest.TestCase):
    def test_the_words_of_a_proc_statement_by_statement(self):
        body = (
            k.reg("n", Reg.B),
            k.tick(),
            k.loop(
                k.if_(PIN, [k.let("t"), k.brk()]),
                k.if_(GREATER, [T], [T]),
                k.loop(T, while_=GREATER),
            ),
        )
        shares = rules.breakdown(k.proc(*body))
        self.assertEqual([(share.path, share.words, share.what) for share in shares], [
            ((1,), 1, "tick"),
            ((2,), 1, "jump back of the `loop`"),
            ((2, 0, 0), 1, "conditional `break`"),
            ((2, 0, 1), 2, "test of the `if` and the jump over its other arm"),
            ((2, 0, 1, 0, 0), 1, "tick"),
            ((2, 0, 1, 1, 0), 1, "tick"),
            ((2, 0, 2), 1, "condition of the `loop`"),
            ((2, 0, 2, 0, 0), 1, "tick"),
            ((), 1, "end marker"),
        ])
        self.assertEqual(sum(share.words for share in shares), rules.shape(k.proc(*body)).words)

    def test_the_loop_that_wraps_has_no_word_of_its_own(self):
        shares = rules.breakdown(k.proc(k.loop(T, k.wait("p", 1))))
        self.assertEqual([(share.path, share.words, share.what) for share in shares],
                         [((0, 0, 0), 1, "tick"), ((0, 0, 1), 1, "wait")])

    def test_a_proc_fills_the_window_or_is_refused_with_its_words(self):
        rules.check_size(k.proc(*[T] * 16), 16)
        # the loop that wraps has no jump back to make it 17
        rules.check_size(k.proc(k.loop(*[T] * 16)), 16)
        with self.assertRaises(PtmcError):
            rules.check_size(k.proc(T, k.loop(*[T] * 15)), 16)
        body = [k.tick(loc=k.at(line)) for line in range(2, 16)] + [k.if_(PIN, [k.tick(loc=k.at(17))], loc=k.at(16))]
        with self.assertRaises(PtmcError) as raised:
            rules.check_size(k.proc(*body, loc=k.at(1), end=k.at(18)), 16)
        found = raised.exception.diagnostics[0]
        self.assertEqual((found.code, str(found.loc)), ("E0401", "test.ptm:1:1"))
        self.assertIn("takes 17 words", found.message)
        self.assertIn("holds 16", found.message)
        notes = [(note.message, note.loc.line) for note in found.notes]
        self.assertEqual(notes[:14], [("1 word: tick", line) for line in range(2, 16)])
        self.assertEqual(notes[14:],
                         [("1 word: test of the `if`", 16), ("1 word: tick", 17), ("1 word: end marker", 18)])


if __name__ == "__main__":
    unittest.main()
