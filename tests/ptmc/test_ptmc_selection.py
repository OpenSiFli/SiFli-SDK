#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Semantics and instruction counts of assignments, branches and loops. Reject altered selection claims."""

from __future__ import annotations

import dataclasses
import os
import re
import sys
import unittest
from typing import Callable
from typing import Dict
from typing import Sequence
from typing import Tuple
from unittest import mock

HERE = os.path.dirname(os.path.realpath(__file__))
ROOT = os.path.realpath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "tools"))
sys.path.insert(0, HERE)

import ptmc_kernel as k  # noqa: E402

from ptmc import artifacts  # noqa: E402
from ptmc import frontend  # noqa: E402
from ptmc import pipeline  # noqa: E402
from ptmc.diag import PtmcError  # noqa: E402
from ptmc.diag import TranslationError  # noqa: E402
from ptmc.frontend import allocate  # noqa: E402
from ptmc.frontend import expand  # noqa: E402
from ptmc.kernel import interp as source_interp  # noqa: E402
from ptmc.kernel import ir  # noqa: E402
from ptmc.kernel import rules  # noqa: E402
from ptmc.machine.env import Finished  # noqa: E402
from ptmc.machine.isa import Cond  # noqa: E402
from ptmc.machine.env import RunResult  # noqa: E402
from ptmc.machine.env import ScriptedEnv  # noqa: E402
from ptmc.machine.params import Params  # noqa: E402
from ptmc.machine.state import EntryState  # noqa: E402
from ptmc.verify import claims  # noqa: E402
from ptmc.verify import dynamic  # noqa: E402
from ptmc.verify import selection  # noqa: E402
from ptmc.verify import structure  # noqa: E402

FILE = "sel.ptm"
M32 = 0xFFFFFFFF
#: Values at the edges of 16 and 32 bits.
EDGES32 = (0, 1, 0x7FFF, 0x8000, 0xFFFF, 0x10000, 0x7FFFFFFF, 0x80000000, 0xFFFF8000, 0xFFFFFFFE, M32)
EDGES16 = (0, 1, 0x7FFE, 0x7FFF, 0x8000, 0x8001, 0xFFFE, 0xFFFF)
#: Statements before the one a test measures: two words, so the image never pads.
AROUND = "o = high\no = low"
#: A statement after it, so that no jump of it targets the end of the program.
AFTER = "o = high"


def program(body: str, decls: str) -> str:
    lines = "\n".join(f"    {line}" for line in (decls + "\n" + body).strip("\n").split("\n"))
    return f"proc t(p: In<1>, o: Out<1>) {{\n{lines}\n}}\ninstance i = t(p = CH0, o = CH1)\n"


def build(text: str, params: Params = Params()):
    unit = frontend.translate(text, FILE, params)
    return unit, pipeline.build(unit, params=params)


def words(body: str, decls: str) -> int:
    """Words ``body`` adds to a program with the declarations ``decls``."""
    _unit, image = build(program(f"{AROUND}\n{body}\n{AFTER}", decls))
    _unit, base = build(program(f"{AROUND}\n{AFTER}", decls))
    return len(image.words) - len(base.words)


def run_both(unit: ir.Unit, image, entry: EntryState, limit: int = 256, **script) -> Tuple[RunResult, RunResult]:
    """The results of the source and of the words, which :func:`ptmc.verify.dynamic.compare` finds equal."""
    correspondence = structure.check(image, unit, Params())
    scenario = dynamic.Scenario("the run", entry, ScriptedEnv(**script), limit)
    return dynamic.compare(image, unit, correspondence, scenario, Params())


def refusal(text: str) -> PtmcError:
    try:
        build(text)
    except PtmcError as error:
        return error
    raise AssertionError(f"accepted:\n{text}")


#: Every variable in a register of its own; nothing is free to borrow.
FULL = "pub let x: u32 in X\npub let y: u32 in Y\npub let a: u16 in A\npub let b: u16 in B"
#: Y free for the register a memory access borrows.
MEMORY = "pub let x: u32 in X\npub let a: u16 in A\npub let b: u16 in B"
SRC, DST = 0x20000000, 0x20000004


def cut(value: int, bits: int) -> int:
    return value & ((1 << bits) - 1)


#: ``(statement, declarations, words, register, what the register holds after it from a start state)``.
ASSIGNMENTS: Tuple[Tuple[str, str, int, str, Callable[[EntryState], int]], ...] = (
    ("let w: u32 in Y = 0x12345678", "pub let x: u32 in X", 2, "y", lambda s: 0x12345678),
    ("a = 0xBEEF", FULL, 1, "a", lambda s: 0xBEEF),
    ("a = -1", FULL, 1, "a", lambda s: 0xFFFF),
    ("x = 0xFFFF", FULL, 1, "x", lambda s: 0xFFFF),
    ("x = 0xFFFF8000", FULL, 1, "x", lambda s: 0xFFFF8000),
    ("x = 0x12345678", FULL, 2, "x", lambda s: 0x12345678),
    ("x = 0x10000", FULL, 2, "x", lambda s: 0x10000),
    ("x = b", FULL, 1, "x", lambda s: s.b),
    ("a = y", FULL, 1, "a", lambda s: cut(s.y, 16)),
    ("x += 32767", FULL, 1, "x", lambda s: cut(s.x + 32767, 32)),
    ("x -= 32768", FULL, 1, "x", lambda s: cut(s.x - 32768, 32)),
    ("x += 32768", FULL, 2, "x", lambda s: cut(s.x + 32768, 32)),
    ("x -= 100000", FULL, 2, "x", lambda s: cut(s.x - 100000, 32)),
    ("x += 0x10000", FULL, 2, "x", lambda s: cut(s.x + 0x10000, 32)),
    ("a += 0xFFFF", FULL, 1, "a", lambda s: cut(s.a + 0xFFFF, 16)),
    ("a -= 0xFFFF", FULL, 1, "a", lambda s: cut(s.a - 0xFFFF, 16)),
    ("a &= ~0x00FF", FULL, 1, "a", lambda s: s.a & 0xFF00),
    ("a ^= 0x8001", FULL, 1, "a", lambda s: s.a ^ 0x8001),
    ("a &= 0x00F0", FULL, 1, "a", lambda s: s.a & 0x00F0),
    ("a |= 0x8000", FULL, 1, "a", lambda s: s.a | 0x8000),
    ("x ^= 0xFFFF", FULL, 1, "x", lambda s: s.x ^ 0xFFFF),
    ("x ^= 0xFF00FF00", FULL, 2, "x", lambda s: s.x ^ 0xFF00FF00),
    ("x |= 0x10000", FULL, 1, "x", lambda s: s.x | 0x10000),
    ("x |= 0x80000001", FULL, 2, "x", lambda s: s.x | 0x80000001),
    ("x &= 0xFFFF00FF", FULL, 1, "x", lambda s: s.x & 0xFFFF00FF),
    ("x &= 0x00FFFFFF", FULL, 1, "x", lambda s: s.x & 0x00FFFFFF),
    ("x &= 0x0F0F0F0F", FULL, 2, "x", lambda s: s.x & 0x0F0F0F0F),
    ("x <<= 31", FULL, 1, "x", lambda s: cut(s.x << 31, 32)),
    ("x >>= 1", FULL, 1, "x", lambda s: s.x >> 1),
    ("a <<= 15", FULL, 1, "a", lambda s: cut(s.a << 15, 16)),
    ("x *= 8", FULL, 1, "x", lambda s: cut(s.x * 8, 32)),
    ("x /= 16", FULL, 1, "x", lambda s: s.x // 16),
    ("x %= 16", FULL, 2, "x", lambda s: s.x % 16),
    ("a %= 16", FULL, 1, "a", lambda s: s.a % 16),
    ("x = y * 4", FULL, 1, "x", lambda s: cut(s.y * 4, 32)),
    ("x = 8 * y", FULL, 1, "x", lambda s: cut(s.y * 8, 32)),
    ("x = (4 * y) + 1", FULL, 2, "x", lambda s: cut(s.y * 4 + 1, 32)),
    ("x = y + 5", FULL, 1, "x", lambda s: cut(s.y + 5, 32)),
    ("x = y ^ 0x10000", FULL, 2, "x", lambda s: s.y ^ 0x10000),
    ("x = y & 0x0000FFFF", FULL, 2, "x", lambda s: s.y & 0xFFFF),
    ("x = b & 0x123", FULL, 1, "x", lambda s: s.b & 0x123),
    ("x = y + 0x12345", FULL, 2, "x", lambda s: cut(s.y + 0x12345, 32)),
    ("x += y", FULL, 1, "x", lambda s: cut(s.x + s.y, 32)),
    ("x += b", FULL, 1, "x", lambda s: cut(s.x + s.b, 32)),
    ("a += x", FULL, 1, "a", lambda s: cut(s.a + s.x, 16)),
    ("x = y + a", FULL, 2, "x", lambda s: cut(s.y + s.a, 32)),
    ("a = b + y", FULL, 2, "a", lambda s: cut(s.b + s.y, 16)),
    ("x = x + y", FULL, 1, "x", lambda s: cut(s.x + s.y, 32)),
    ("x = y + x", FULL, 1, "x", lambda s: cut(s.y + s.x, 32)),
    ("x = (y << 3) + 5", FULL, 2, "x", lambda s: cut((s.y << 3) + 5, 32)),
    ("x = (y << 2) + a + 1", FULL, 3, "x", lambda s: cut((s.y << 2) + s.a + 1, 32)),
    ("a = ((b >> 4) ^ 0x0F) + x", FULL, 3, "a", lambda s: cut(((s.b >> 4) ^ 0x0F) + s.x, 16)),
    ("x = mem[0x20000000]", MEMORY, 1, "x", lambda s: 0xCAFEF00D),
    ("a = mem[0x20000000]", MEMORY, 2, "a", lambda s: 0xF00D),
)


def memory_after(statement: str, decls: str, entry: EntryState) -> Dict[int, int]:
    """The words a program stores, by address."""
    unit, image = build(program(statement, decls))
    stored: Dict[int, int] = {}
    for result in run_both(unit, image, entry, memory={SRC: 0xCAFEF00D}):
        stored = {obs.bus.addr: obs.bus.data for obs in result.trace
                  if obs.bus is not None and obs.bus.data is not None}
    return stored


class AssignmentTest(unittest.TestCase):
    STARTS = tuple(EntryState(x=v, y=v ^ 0xA5A5A5A5, a=cut(v, 16), b=cut(v >> 16, 16) ^ 0x5A5A) for v in EDGES32)

    def test_every_row_of_the_table(self):
        for statement, decls, count, register, meaning in ASSIGNMENTS:
            with self.subTest(statement=statement):
                self.assertEqual(words(statement, decls), count)
                unit, image = build(program(statement, decls))
                for start in self.STARTS:
                    for result in run_both(unit, image, start, memory={SRC: 0xCAFEF00D}):
                        self.assertIsInstance(result.outcome, Finished)
                        self.assertEqual(hex(getattr(result.final, register)), hex(meaning(start)), start)

    def test_a_constant_on_the_left_of_a_product(self):
        for written, swapped in (("x = 8 * y", "x = y * 8"), ("x = (4 * y) + 1", "x = (y * 4) + 1"),
                                 ("a = 2 * b", "a = b * 2")):
            with self.subTest(statement=written):
                self.assertEqual(build(program(written, FULL))[1].words, build(program(swapped, FULL))[1].words)

    def test_stores(self):
        cases = (("mem[0x20000004] = x", 1, 0x89ABCDEF), ("mem[0x20000004] = 0x00010003", 3, 0x00010003),
                 ("mem[0x20000004] = 5", 2, 5), ("mem[0x20000004] = mem[0x20000000]", 2, 0xCAFEF00D),
                 ("mem[0x20000004] = a", 2, 0xCDEF))
        for statement, count, stored in cases:
            with self.subTest(statement=statement):
                self.assertEqual(words(statement, MEMORY), count)
                entry = EntryState(x=0x89ABCDEF, a=0xCDEF, b=0x1234)
                self.assertEqual(memory_after(statement, MEMORY, entry).get(DST), stored)


#: x and y in X and Y, a in A; B is left for the constant a comparison borrows when it fits 16 bits.
COMPARE = "pub let x: u32 in X\npub let y: u32 in Y\npub let a: u16 in A"


def driven(result: RunResult) -> bool:
    return bool(result.final.do & 2)


#: The places of a condition, each as a statement around it: an ``if`` without
#: ``else``, which skips on the opposite; an ``if`` with ``else``; a branch that is one ``break`` and a loop
#: condition, which jump when it holds.
POSITIONS = {"skip": "if {} {{ o = high }}", "either": "if {} {{ o = high }} else {{ o = low }}",
             "break": "loop {{\n  if {} {{ break }}\n  x += 1\n}}", "while": "loop {{ x += 1 }} while {}"}
#: Words of each of those besides the load of the constant and the jumps of the condition.
OUTSIDE = {"skip": 1, "either": 3, "break": 2, "while": 1}
#: ``(comparison of x, what it means, (words of the load, bits of the borrowed register) at each position)``.
CONSTANTS: Tuple[Tuple[str, Callable[[EntryState], bool], Tuple[Tuple[int, int], ...]], ...] = (
    ("x == 5", lambda s: s.x == 5, ((1, 16),) * 4),
    ("x != 0x12345", lambda s: s.x != 0x12345, ((2, 32),) * 4),
    # `< k` skips on `> k - 1` and jumps on `< k`
    ("x < 5", lambda s: s.x < 5, ((1, 16),) * 4),
    ("x < 0x10000", lambda s: s.x < 0x10000, ((1, 16), (2, 32), (2, 32), (2, 32))),
    # `> k` skips on `< k + 1` and jumps on `> k`
    ("x > 5", lambda s: s.x > 5, ((1, 16),) * 4),
    ("x > 0xFFFF", lambda s: s.x > 0xFFFF, ((2, 32), (1, 16), (1, 16), (1, 16))),
    # `<= k` skips on `> k` and jumps on `< k + 1`
    ("x <= 9", lambda s: s.x <= 9, ((1, 16),) * 4),
    ("x <= 0xFFFF", lambda s: s.x <= 0xFFFF, ((1, 16), (2, 32), (2, 32), (2, 32))),
    # `>= k` skips on `< k` and jumps on `> k - 1`
    ("x >= 100000", lambda s: s.x >= 100000, ((2, 32),) * 4),
    ("x >= 0x10000", lambda s: s.x >= 0x10000, ((2, 32), (1, 16), (1, 16), (1, 16))),
    ("x >= 0xFFFFFFFF", lambda s: s.x == M32, ((1, 32),) * 4),
    # with 0, and what is the same as a comparison with 0
    ("x == 0", lambda s: s.x == 0, ((0, 0),) * 4),
    ("x != 0", lambda s: s.x != 0, ((0, 0),) * 4),
    ("x > 0", lambda s: s.x > 0, ((0, 0),) * 4),
    ("x >= 1", lambda s: s.x >= 1, ((0, 0),) * 4),
    ("x < 1", lambda s: s.x < 1, ((0, 0),) * 4),
    ("x <= 0", lambda s: s.x <= 0, ((0, 0),) * 4),
)


class ConditionTest(unittest.TestCase):
    def assert_branch(self, cond: str, decls: str, holds: Callable[[EntryState], bool],
                      starts: Sequence[EntryState]) -> None:
        unit, image = build(program(f"if {cond} {{ o = high }}", decls))
        for start in starts:
            for result in run_both(unit, image, start):
                self.assertEqual(driven(result), holds(start), (cond, start))

    def pairs32(self) -> Tuple[EntryState, ...]:
        return tuple(EntryState(x=one, y=other, a=cut(one, 16)) for one in EDGES32 for other in (0, one, M32))

    def test_one_jump(self):
        # an `if` jumps over its body on the opposite test; no JMP tests the opposite of `<` and `>`, so an `if`
        # of those takes a second jump, as it does when written as a JMP of the kernel
        cases = {"x == y": (2, lambda s: s.x == s.y), "x != 0": (2, lambda s: s.x != 0),
                 "x < y": (3, lambda s: s.x < s.y), "x > y": (3, lambda s: s.x > s.y),
                 "a > x": (3, lambda s: s.a > s.x),
                 "p == 1": (2, lambda s: False)}
        for cond, (count, holds) in cases.items():
            with self.subTest(cond=cond):
                self.assertEqual(words(f"if {cond} {{ o = high }}", COMPARE), count)
                self.assert_branch(cond, COMPARE, holds, self.pairs32())

    def test_a_decrement_without_else_is_one_jump(self):
        # EQDEC and NEQDEC decrement whether they jump or not (P2): each is the opposite of the other
        decls = "pub let n: u16 in A\npub let m: u16 in B"
        starts = tuple(EntryState(a=one, b=other) for one in EDGES16 for other in (0, 1, 0xFFFF))
        cases = {"n-- != 0": (2, lambda s: s.a != 0), "n-- == 0": (2, lambda s: s.a == 0),
                 "n-- != m": (2, lambda s: s.a != s.b),
                 "n-- != 0 && m-- != 0": (3, lambda s: s.a != 0 and s.b != 0)}
        for cond, (count, holds) in cases.items():
            with self.subTest(cond=cond):
                self.assertEqual(words(f"if {cond} {{ o = high }}", decls), count)
                unit, image = build(program(f"if {cond} {{ o = high }}", decls))
                for start in starts:
                    for result in run_both(unit, image, start):
                        self.assertEqual(driven(result), holds(start), (cond, start))
                        self.assertEqual(result.final.a, cut(start.a - 1, 16), (cond, start))
        # with `else` the arms swap as they need: one jump to the arm placed second
        self.assertEqual(words("if n-- != 0 { o = high } else { o = low }", decls), 4)

    def test_a_decrement_that_does_not_decrement_when_not_taken_is_tested_as_written(self):
        # where P2 reads otherwise the two are no opposites, and the `if` keeps the second jump
        decls = "pub let n: u16 in A"
        for params, cond, count in ((Params(), Cond.EQDEC, 1), (Params(dec_when_not_taken=False), Cond.NEQDEC, 2)):
            with self.subTest(dec_when_not_taken=params.dec_when_not_taken):
                done = frontend.expanded(program("if n-- != 0 { o = high }", decls), FILE, params)
                stmt = next(stmt for stmt in done.unit.proc.body if isinstance(stmt, ir.If))
                self.assertEqual(stmt.cond.cond, cond)
                self.assertEqual(rules.stmt_words(stmt) - rules.words(stmt.then + stmt.orelse), count)

    def test_at_most_and_at_least_swap_the_arms(self):
        for cond, opposite, holds in (("x <= y", "x > y", lambda s: s.x <= s.y),
                                      ("x >= y", "x < y", lambda s: s.x >= s.y)):
            with self.subTest(cond=cond):
                both = "if {} {{ o = high }} else {{ o = low }}"
                self.assertEqual(words(both.format(cond), COMPARE), words(both.format(opposite), COMPARE))
                self.assertEqual(words(f"if {cond} {{ o = high }}", COMPARE), 2)
                self.assert_branch(cond, COMPARE, holds, self.pairs32())

    def test_at_most_as_the_condition_of_a_loop_is_two_jumps(self):
        # x counts up to y: the loop runs while x <= y
        decls = "pub let x: u32 in X\npub let y: u32 in Y"
        loop = "loop { x += 1 } while x <= y"
        self.assertEqual(words(loop, decls), 3)
        unit, image = build(program(loop, decls))
        for x, y in ((0, 0), (0, 5), (7, 3), (0xFFFFFFF0, 0xFFFFFFF8)):
            for result in run_both(unit, image, EntryState(x=x, y=y), limit=128):
                self.assertEqual(result.final.x, max(x, y) + 1 if x <= y else x + 1)
        branch = "loop {\n  if x >= y { break }\n  x += 1\n}"
        self.assertEqual(words(branch, decls), 4)

    def test_a_constant_is_loaded_into_a_borrowed_register(self):
        # each comparison with a constant is one jump where it is used: the constant loaded is k or the one next
        # to it, and the register borrowed is as wide as the constant loaded
        decls = "pub let x: u32 in X"
        for cond, holds, places in CONSTANTS:
            for position, (load, borrowed) in zip(POSITIONS, places):
                with self.subTest(cond=cond, position=position):
                    text = POSITIONS[position].format(cond)
                    self.assertEqual(words(text, decls), load + 1 + OUTSIDE[position])
                    lowered = frontend.lower(program(text, decls), FILE)
                    widths = [each.variable.bits for each in lowered.placed if each.variable.borrowed]
                    self.assertEqual(widths, [borrowed] if borrowed else [])
            starts = tuple(EntryState(x=value) for value in EDGES32 + (4, 5, 6, 0x12344, 0x12345, 0x12346))
            with self.subTest(cond=cond):
                self.assert_positions(cond, decls, holds, starts)

    def test_a_comparison_that_always_or_never_holds(self):
        # no constant next to 0 below it nor next to 2**32 - 1 above it: where the form one jump takes would need
        # one, the comparison takes the other form, and a second jump
        decls = "pub let x: u32 in X"
        cases = (("x < 0", lambda s: False, ((0, 2), (0, 1), (0, 1), (0, 1))),
                 ("x >= 0", lambda s: True, ((0, 1), (0, 1), (0, 2), (0, 2))),
                 ("x <= 0xFFFFFFFF", lambda s: True, ((1, 1), (1, 1), (1, 2), (1, 2))),
                 ("x > 0xFFFFFFFF", lambda s: False, ((1, 2), (1, 1), (1, 1), (1, 1))))
        for cond, holds, places in cases:
            for position, (load, jumps) in zip(POSITIONS, places):
                with self.subTest(cond=cond, position=position):
                    self.assertEqual(words(POSITIONS[position].format(cond), decls), load + jumps + OUTSIDE[position])
            with self.subTest(cond=cond):
                self.assert_positions(cond, decls, holds, tuple(EntryState(x=value) for value in EDGES32))

    def assert_positions(self, cond: str, decls: str, holds: Callable[[EntryState], bool],
                         starts: Sequence[EntryState]) -> None:
        """``cond`` selects the same branch in an ``if`` without and with ``else`` and before a ``break``."""
        self.assert_branch(cond, decls, holds, starts)
        for text, low in ((f"if {cond} {{ o = high }} else {{ o = low }}", False),
                          (f"loop {{\n  if {cond} {{ break }}\n  o = high\n  break\n}}", True)):
            unit, image = build(program(text, decls))
            for start in starts:
                for result in run_both(unit, image, start):
                    self.assertEqual(driven(result), holds(start) != low, (text, start))

    def test_a_constant_of_a_loop_condition_is_loaded_before_the_loop(self):
        decls = "pub let x: u32 in X"
        self.assertEqual(words("loop { x += 1 } while x < 1000", decls), 3)
        unit, image = build(program("loop { x += 1 } while x < 1000", decls))
        for result in run_both(unit, image, EntryState(x=0), limit=4000):
            self.assertEqual(result.final.x, 1000)

    def test_comparisons_at_the_16_bit_sign_boundary(self):
        decls = "pub let a: u16 in A"
        for cond, holds in (("a <= 0x7FFF", lambda v: v <= 0x7FFF), ("a > 0x8000", lambda v: v > 0x8000)):
            with self.subTest(cond=cond):
                _unit, image = build(program(f"if {cond} {{ o = high }}", decls))
                for value in EDGES16:
                    result = k.run(image, 16, EntryState(a=value))
                    if driven(result) != holds(value):
                        self.fail(f"a = {value:#x}")
        # a loop condition tests the comparison itself: `a < 0x8000`, after loading 0x8000 before the loop
        _unit, image = build(program("loop { a += 0x3001 } while a <= 0x7FFF", decls))
        for value in EDGES16:
            expected = (value + 0x3001) & 0xFFFF
            while expected <= 0x7FFF:
                expected = (expected + 0x3001) & 0xFFFF
            if k.run(image, 32, EntryState(a=value)).final.a != expected:
                self.fail(f"a = {value:#x}")

    def test_and_and_or(self):
        decls = "pub let a: u16 in A\npub let b: u16 in B"
        both = "if a != 0 && b == 0 { o = high }"
        self.assertEqual(words(both, decls), words("if a != 0 {\n  if b == 0 { o = high }\n}", decls))
        starts = tuple(EntryState(a=one, b=other) for one in (0, 1) for other in (0, 1))
        self.assert_branch("a != 0 && b == 0", decls, lambda s: s.a != 0 and s.b == 0, starts)
        either = "loop {\n  if a == 0 || b == 0 { break }\n  a -= 1\n  b -= 1\n}"
        self.assertEqual(words(either, decls), 5)
        unit, image = build(program(either, decls))
        for a, b in ((0, 3), (3, 0), (2, 5), (5, 2)):
            for result in run_both(unit, image, EntryState(a=a, b=b), limit=64):
                self.assertEqual((result.final.a, result.final.b), (a - min(a, b), b - min(a, b)))

    def test_and_and_or_where_the_branch_does_not_allow_them(self):
        decls = "pub let a: u16 in A\npub let b: u16 in B"
        for body in ("if a != 0 && b == 0 { o = high } else { o = low }", "if a == 0 || b == 0 { o = high }"):
            with self.subTest(body=body):
                self.assertEqual(refusal(program(body, decls)).codes, ("E0821",))


def repeat_text(count: str, decls: str = "pub let n: u32 in Y", body: str = "n += 1") -> str:
    return program(f"repeat {count} {{\n  {body}\n}}\n{AFTER}", decls)


def rounds(text: str, entry: EntryState, limit: int, register: str = "y") -> Tuple[int, int]:
    """The counter of the rounds after a run of the words and after a run of the source, both finished."""
    unit, image = build(text)
    machine = k.run(image, limit, entry)
    source = source_interp.run(unit, entry, ScriptedEnv(), limit)
    for result in (machine, source):
        assert isinstance(result.outcome, Finished), result.outcome
    return getattr(machine.final, register), getattr(source.final, register)


class RepeatTest(unittest.TestCase):
    def test_a_constant_count(self):
        for count, outside, borrowed in ((0, 0, None), (1, 0, None), (2, 2, 16), (8, 2, 16), (65536, 2, 16),
                                         (65537, 4, 32)):
            with self.subTest(count=count):
                body = f"repeat {count} {{\n  o = high\n}}"
                self.assertEqual(words(body, "pub let n: u32 in Y"), outside + (count > 0))
                # with an instruction after it, so that `repeat 0` leaves the proc one (E0303)
                lowered = frontend.lower(program(f"{body}\no = low", "pub let n: u32 in Y"), FILE)
                widths = [each.variable.bits for each in lowered.placed if each.variable.borrowed]
                self.assertEqual(widths, [borrowed] if borrowed else [])
                if count <= 8:
                    self.assertEqual(rounds(repeat_text(str(count)), EntryState(), 4 * count + 16), (count, count))

    def test_a_count_past_16_bits_is_counted_down_in_a_32_bit_register(self):
        unit = frontend.translate(repeat_text(str(1 << 32)), FILE)
        loop = next(stmt for stmt in unit.proc.body if isinstance(stmt, ir.Loop))
        self.assertEqual(loop.rounds, 1 << 32)
        # the count 2**32 is loaded as 0: the decrement comes before the test
        self.assertEqual(words(f"repeat {1 << 32} {{\n  o = high\n}}", "pub let n: u32 in Y"), 4)

    def test_a_variable_count(self):
        # a u32 count takes X and its counter Y, so the rounds are counted in A, modulo 2**16
        for decls, register, counts, outside in (("pub let n: u32 in Y\npub let c: u16 in A", "a", (0, 1, 7), 3),
                                                 ("pub let n: u16 in A\npub let c: u32 in X", "x", (0, 1, 9), 4)):
            counter = "y" if register == "a" else "a"
            for count in counts:
                with self.subTest(decls=decls, count=count):
                    self.assertEqual(words("repeat c {\n  o = high\n}", decls), outside + 1)
                    entry = EntryState(**{register: count})
                    self.assertEqual(rounds(repeat_text("c", decls), entry, 5 * count + 16, counter),
                                     (count & 0xFFFF, count & 0xFFFF) if counter == "a" else (count, count))

    def test_writing_the_count_in_the_body_leaves_the_rounds(self):
        text = repeat_text("c", "pub let n: u32 in Y\npub let c: u16 in A", "n += 1\n  c += 5")
        self.assertEqual(rounds(text, EntryState(a=7), 128), (7, 7))
        text = repeat_text("c", "pub let n: u32 in Y\npub let c: u16 in A", "n += 1\n  c = 0")
        self.assertEqual(rounds(text, EntryState(a=7), 128), (7, 7))

    def test_break_and_continue(self):
        decls = "pub let n: u32 in Y\npub let m: u16 in B"
        stop = program("repeat 10 {\n  n += 1\n  if p == 1 { break }\n  m += 1\n}", decls)
        skip = program("repeat 10 {\n  n += 1\n  if p == 1 { continue }\n  m += 1\n}", decls)
        unit, image = build(stop)
        for pin, expected in ((1, (1, 0)), (0, (10, 10))):
            for result in run_both(unit, image, EntryState(), limit=128, pins=pin):
                self.assertEqual((result.final.y, result.final.b), expected)
        unit, image = build(skip)
        for pin, expected in ((1, (10, 0)), (0, (10, 10))):
            for result in run_both(unit, image, EntryState(), limit=128, pins=pin):
                self.assertEqual((result.final.y, result.final.b), expected)
        # `repeat 1` with a jump of its own needs the loop to leave or to continue
        once = program("repeat 1 {\n  if p == 1 { continue }\n  m += 1\n}", decls)
        unit, image = build(once)
        for pin, expected in ((1, 0), (0, 1)):
            for result in run_both(unit, image, EntryState(), limit=64, pins=pin):
                self.assertEqual(result.final.b, expected)

    def test_the_body_of_repeat_0_is_checked(self):
        error = refusal(program("repeat 0 {\n  n = q\n}", "pub let n: u32 in Y"))
        self.assertEqual(error.codes, ("E0801",))

    def test_the_count_and_the_burst_listing(self):
        text = ("proc burst(clk: Out<1>) {\n    repeat 8 {\n        clk = high\n        clk = low\n    }\n}\n"
                "instance b = burst(clk = CH0)\n")
        listing = artifacts_of(text, "burst.ptm")["burst.ptm.lst"]
        # the end marker follows, as the program ends with the loop
        self.assertEqual(instructions(listing)[:4], ["SET  A = ZERO + 7", "IO   OUT0_H", "IO   OUT0_L",
                                                     "JMP  -2 if A-- != ZERO"])
        lines = [line for line in listing.splitlines() if re.match(r"\s+\d+\s", line)]
        # the load of the count and the jump back show on the line of `repeat`
        for line in (lines[0], lines[3]):
            self.assertRegex(line.rstrip(), r"burst\.ptm:2\s+repeat 8 \{$")


# ---- what is refused ---------------------------------------------------------------------------------------------


class RefusalTest(unittest.TestCase):
    def test_forms_the_machine_has_no_instructions_for(self):
        decls = "let s: u32\npub let a: u16\npub let b: u16"
        wide = "pub let v: u32\npub let n: u32"
        cases = {
            ("s = a & b", decls): "`a & b` combines two registers",
            ("s = a - b", decls): "`a - b` combines two registers",
            ("s = a + (b << 2)", decls): "`a + (b << 2)` adds `b << 2`, which is in no register",
            ("v *= 3", wide): "`* 3` multiplies by a number that is no power of two below 2**32",
            ("v <<= 32", wide): "`<< 32` shifts by 32 bits",
            ("repeat n + 1 {\n  o = high\n}", wide): "the count of `repeat` is a constant or a variable, and `n + 1` "
                                                      "is neither",
            ("loop { o = high } while n-- != 0", wide): "`n--` decrements a u32",
        }
        for (body, names), message in cases.items():
            with self.subTest(body=body):
                error = refusal(program(body, names))
                self.assertEqual(error.codes, ("E0821",))
                self.assertEqual(error.diagnostics[0].message, message)

    def test_the_message_of_two_registers(self):
        error = refusal(program("s = a & b", "let s: u32\npub let a: u16\npub let b: u16"))
        found = error.diagnostics[0]
        self.assertEqual([note.message for note in found.notes],
                         ["two registers can be added (`a + b`) and compared (`a < b`); no instruction subtracts, "
                          "masks or shifts one register by another"])
        self.assertEqual(found.hint, "a mask by a constant is one instruction (`a & 0x00FF`); a mask by a run-time "
                                     "value has to come from the CPU, through a `pub let`")
        self.assertEqual((found.loc.line, found.loc.col), (5, 9))

    def test_the_hint_of_a_decrement_names_the_variable_and_its_place(self):
        cases = (("pub let v: u32\npub let m: u32", "m", "`m--` decrements a u32",
                  "count with a `u16` variable, or write `m -= 1` as a statement of its own"),
                 ("pub let h: u16 in XL", "h", "`h--` decrements a u16 in XL",
                  "leave out `in XL`, so that `h` sits in A or B, or write `h -= 1` as a statement of its own"))
        for decls, name, message, hint in cases:
            with self.subTest(name=name):
                found = refusal(program(f"loop {{ o = high }} while {name}-- != 0", decls)).diagnostics[0]
                self.assertEqual((found.code, found.message, found.hint), ("E0821", message, hint))

    def test_an_addend_the_steps_already_overwrote(self):
        error = refusal(program("s = (s << 1) + s", "pub let s: u32"))
        self.assertEqual(error.codes, ("E0821",))

    def test_the_hint_of_a_computed_count(self):
        # a name the proc does not declare yet, of the width of the variables the count reads
        cases = (("pub let n: u16", "repeat n + 1 {\n  o = high\n}", "let count: u16 = n + 1"),
                 ("pub let n: u32", "repeat n + 1 {\n  o = high\n}", "let count: u32 = n + 1"),
                 ("pub let n: u16\npub let w: u32", "repeat (n << 2) + w {\n  o = high\n}",
                  "let count: u32 = (n << 2) + w"),
                 ("pub let count: u16\nlet count1: u16 = 2\nif count == count1 { o = low }",
                  "repeat count + 1 {\n  o = high\n}", "let count2: u16 = count + 1"))
        for decls, body, written in cases:
            with self.subTest(body=body, decls=decls):
                error = refusal(program(body, decls))
                self.assertEqual(error.codes, ("E0821",))
                self.assertEqual(error.diagnostics[0].hint, f"assign it to a variable first: `{written}`")
                # what the hint writes builds
                build(program(body.replace(written.split(" = ")[1], written.split(":")[0][4:]),
                              f"{decls}\n{written}"))

    def test_a_count_out_of_range(self):
        for count in ("-1", str((1 << 32) + 1)):
            with self.subTest(count=count):
                self.assertEqual(refusal(repeat_text(count)).codes, ("E0806",))


def artifacts_of(text: str, name: str) -> Dict[str, str]:
    lowered = frontend.lower(text, name)
    image = pipeline.build(lowered.unit)
    return artifacts.generate(lowered.unit, image, name[:-len(".ptm")], frontend.sources(text, name),
                              lowered.placed)


def instructions(listing: str) -> list:
    """The instruction column of a listing."""
    found = []
    for line in listing.splitlines():
        match = re.match(r"\s*\d+\s+[0-9A-F]{8}\s+(.*?)\s+\S+\.ptm:\d+\s", line)
        if match:
            found.append(match.group(1))
    return found


class HeaderTest(unittest.TestCase):
    def header(self, body: str) -> str:
        text = program(body, "pub let rounds: u32\npub let n: u16")
        made = artifacts_of(text, "h.ptm")["h.ptm.h"]
        return next(line for line in made.splitlines() if "PTMP_I_REG_ROUNDS" in line)

    def test_the_most_instructions_of_an_update(self):
        self.assertTrue(self.header("rounds = 0x12345678\nrounds += 1\nn = 1").endswith(
            "; an update takes up to 2 instructions: the CPU may read it half written */"))
        self.assertTrue(self.header("rounds += 1\nrounds = 0xFFFF\nn = 1").endswith(
            "; every update is one instruction */"))
        self.assertTrue(self.header("n = 1").endswith("; the program does not write it */"))
        self.assertTrue(self.header("rounds = (rounds << 2) + n + 1").endswith(
            "; an update takes up to 3 instructions: the CPU may read it half written */"))


# ---- the check itself ----------------------------------------------------------------------------------------------


def expanded_and_places(text: str, params: Params = Params()):
    done = frontend.expanded(text, FILE, params)
    allocation = allocate.allocate(done.unit, done.variables, params)
    return done, {each.variable.name: each.place for each in allocation.placed}


class SelectionCheckTest(unittest.TestCase):
    def test_interleaved_checks_explore_both_branches(self):
        outer, inner = selection._Bdd(), selection._Bdd()

        def branch():
            selection._explore(inner, lambda: bool(selection.SymBool(inner, inner.var(0))), "inner")
            return bool(selection.SymBool(outer, outer.var(0)))

        paths = selection._explore(outer, branch, "outer")
        self.assertCountEqual([result for _, result in paths], [False, True])

    def assert_refused(self, done, made, places, params: Params = Params()) -> None:
        with self.assertRaises(TranslationError) as raised:
            selection.check(done.unit, made, places, params)
        self.assertEqual(raised.exception.check, "selection")

    def test_the_machine_parameters_decide(self):
        # with the sign extension of ADD, `x += -1` is one ADD of 0xFFFF; without it, that adds 0xFFFF
        for body in ("x += -1", "x = 0xFFFF8000", "x -= 0x8000\nx += 0x7FFF"):
            with self.subTest(body=body):
                done, places = expanded_and_places(program(body, "pub let x: u32 in X"))
                selection.check(done.unit, done.claims, places, Params())
                self.assert_refused(done, done.claims, places, Params(add_sign_extends=False))

    def test_a_claim_with_another_meaning(self):
        text = program("x = 0x12345678\nif x <= y { o = high }\nrepeat 7 {\n  y += 1\n}",
                       "pub let x: u32 in X\npub let y: u32 in Y")
        done, places = expanded_and_places(text)
        selection.check(done.unit, done.claims, places)
        for index, claim in enumerate(done.claims):
            if isinstance(claim, claims.Assign):
                changed = dataclasses.replace(claim, value=claims.Const(0x12345679))
            elif isinstance(claim, claims.Branch):
                changed = dataclasses.replace(claim, cond=dataclasses.replace(claim.cond, op="<"))
            elif isinstance(claim, claims.Repeat):
                changed = dataclasses.replace(claim, count=claims.Const(8))
            else:
                continue
            with self.subTest(claim=type(claim).__name__):
                made = list(done.claims)
                made[index] = changed
                self.assert_refused(done, made, places)

    def test_a_tick_with_another_effect(self):
        done, places = expanded_and_places(program("x = 0x12345678", "pub let x: u32 in X"))
        claim = done.claims[0]
        tick = claim.ticks[1]
        effect = dataclasses.replace(tick.effects[0], imm=0x5679)
        wrong = dataclasses.replace(tick, effects=(effect,))
        body = tuple(wrong if stmt is tick else stmt for stmt in done.unit.proc.body)
        unit = k.with_body(done.unit, body)
        made = [dataclasses.replace(claim, ticks=(claim.ticks[0], wrong))]
        with self.assertRaises(TranslationError):
            selection.check(unit, made, places)

    def test_a_hole_holds_the_block_of_the_source(self):
        # the arms of an `if` whose JMP tests the negation, left in the order of the source: the condition
        # still reaches the hole the claim names, which now holds the other block
        def swapped(stmts, node, wrong):
            out = []
            for stmt in stmts:
                if stmt is node:
                    stmt = wrong
                elif isinstance(stmt, ir.If):
                    stmt = dataclasses.replace(stmt, then=swapped(stmt.then, node, wrong),
                                               orelse=swapped(stmt.orelse, node, wrong))
                out.append(stmt)
            return tuple(out)

        decls = "pub let x: u32 in X\npub let y: u32 in Y\npub let a: u16 in A"
        for body in ("if x <= y { o = high } else { o = low }", "if x <= y { o = high }",
                     "if a == 1 && x <= y { o = high }"):
            with self.subTest(body=body):
                done, places = expanded_and_places(program(body, decls))
                claim = next(each for each in done.claims if isinstance(each, claims.Branch))
                node = claim.then.owner
                wrong = dataclasses.replace(node, then=node.orelse, orelse=node.then)

                def moved(outcome):
                    return dataclasses.replace(outcome, owner=wrong) if isinstance(outcome, claims.Hole) else outcome

                made = [dataclasses.replace(claim, region=swapped(claim.region, node, wrong), then=moved(claim.then),
                                            orelse=moved(claim.orelse))]
                unit = k.with_body(done.unit, swapped(done.unit.proc.body, node, wrong))
                with self.assertRaises(TranslationError) as raised:
                    selection.check(unit, made, places)
                self.assertEqual(raised.exception.item, "hole")

    def test_an_assignment_in_a_tick_is_claimed_of_its_tick(self):
        # no `hold`: the machine model refuses a SET that holds, and the check skips a claim it refuses
        text = program("tick { v += 1 }\ntick { w = v & 0xFF0F }\ntick { o = high }",
                       "pub let v: u32 in X\npub let w: u16 in A")
        done, places = expanded_and_places(text)
        ticks = [stmt for stmt in done.unit.proc.body if isinstance(stmt, ir.Tick)]
        self.assertEqual([(claim.dst, claim.ticks) for claim in done.claims], [("v", (ticks[0],)), ("w", (ticks[1],))])
        self.assertEqual(done.claims[1].value, claims.Apply("&", claims.Var("v"), claims.Const(0xFF0F)))
        selection.check(done.unit, done.claims, places)
        # each claim is judged: one with another value is refused
        for index, value in ((0, claims.Apply("+", claims.Var("v"), claims.Const(7))), (1, claims.Var("v"))):
            with self.subTest(claim=index):
                made = list(done.claims)
                made[index] = dataclasses.replace(made[index], value=value)
                self.assert_refused(done, made, places)

    def test_an_assignment_in_a_tick_that_is_more_than_its_one_instruction(self):
        # the expansion keeps the first of the instructions an update takes, where it should refuse the tick
        original = expand._Expander.compute
        for body in ("tick { v &= 0x12345678 }", "tick { v += 0x9000 }", "tick { v = w & 0x1234FFFF }"):
            with self.subTest(body=body):
                text = program(body, "pub let v: u32 in Y\npub let w: u32 in X")
                with mock.patch.object(expand._Expander, "compute", lambda *args: original(*args)[:1]):
                    with self.assertRaises(TranslationError) as raised:
                        frontend.lower(text, FILE)
                self.assertEqual((raised.exception.check, raised.exception.item), ("selection", "value"))


if __name__ == "__main__":
    unittest.main()
