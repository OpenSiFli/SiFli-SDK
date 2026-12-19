#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""The cycles of every construct along each of its paths (``ptmc.kernel.cycles``).

Each rule is compared with what the instruction level interpreter of the
machine model does with the laid out image: the start ticks of the
instructions it executes (``RunResult.starts``) give the cycles between two
points of the program.  Every comparison is made under the working
assumptions and under a set of answers to P1, P7, P8 and P14 that makes every
count different, with the same ``Params`` given to both sides.
"""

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
from ptmc.backend.layout import Image  # noqa: E402
from ptmc.kernel import cycles  # noqa: E402
from ptmc.kernel import ir  # noqa: E402
from ptmc.kernel.rules import Role  # noqa: E402
from ptmc.machine.isa import Cond  # noqa: E402
from ptmc.machine.isa import Op  # noqa: E402
from ptmc.machine.isa import Reg  # noqa: E402
from ptmc.machine.params import Params  # noqa: E402
from ptmc.machine.state import EntryState  # noqa: E402

#: The working assumptions, and answers under which no two counts are alike.
ANSWERS = (Params(), Params(jmp_taken_cycles=2, jmp_not_taken_cycles=3, wait_cycles=4, mem_cycles=5, wrap_cycles=6))

#: p is CH0 and r is CH1; x and y are exported, so that a run can start them anywhere.
PARAMS = (k.in_("p"), k.in_("r"), k.in_("d", 4), k.out("q", 4), k.out("cs"), k.shift_in("rx"),
          k.shift_out("tx", pop_every=4), k.event("e"))
BIND = {"p": 0, "r": 1, "d": range(4, 8), "q": range(8, 12), "cs": 3}
REGS = (k.reg("a", Reg.A, pub=True), k.reg("b", Reg.B, pub=True))
CHANNELS = {param.name: param for param in PARAMS}

P_HIGH = k.level("p", 1)
GREATER = k.compare("a", Cond.GT, "b")


def s(value: int) -> ir.Tick:
    return k.tick(k.assign("a", value))


def build(*body: ir.Stmt, params: Params, extra: Tuple[ir.Param, ...] = ()) -> Image:
    return pipeline.build(k.unit(*REGS, *body, params=PARAMS + extra, bind=BIND), params=params)


def starts(image: Image, params: Params, limit: int = 200, entry: EntryState = EntryState(),
           **script) -> List[Tuple[int, ir.Path, Role]]:
    """``(tick, path, role)`` of every instruction the run of ``image`` starts."""
    result = k.run(image, limit, entry, params, **script)
    return [(tick, image.origins[address].path, image.origins[address].role) for tick, address in result.starts]


def first(trace: List[Tuple[int, ir.Path, Role]], path: ir.Path, role: Role = Role.STEP, after: int = -1) -> int:
    """Start tick of the first instruction ``(path, role)`` that starts after tick ``after``."""
    return next(tick for tick, here, what in trace if here == path and what is role and tick > after)


class StallTest(unittest.TestCase):
    def stall(self, *effects: ir.Effect, blocking: bool = True) -> bool:
        channels = dict(CHANNELS, rx=k.shift_in("rx", block=blocking), tx=k.shift_out("tx", block=blocking))
        return cycles.stall(k.tick(*effects), channels) is not None

    def test_a_shift_or_a_fifo_operand_of_a_blocking_channel_may_stall(self):
        for effect in (k.sample("d"), k.emit("q"), k.update(ir.Fifo("rx"), "a", Op.ADD, 0),
                       k.update("a", ir.Fifo("tx"), Op.ADD, 0)):
            self.assertTrue(self.stall(effect), effect)
            self.assertFalse(self.stall(effect, blocking=False), effect)

    def test_a_memory_access_may_stall_until_p8_is_known(self):
        for blocking in (True, False):
            self.assertTrue(self.stall(k.load("a", 0x20000000), blocking=blocking))
            self.assertTrue(self.stall(k.store("a", 4, base="b"), blocking=blocking))

    def test_the_other_ticks_are_timed(self):
        for effects in ((), (k.assign("a", 1),), (k.clear(),), (k.set_events("e"),), (k.high("cs"),),
                        (k.toggle("q", 2), k.low("cs"))):
            self.assertFalse(self.stall(*effects), effects)

    def test_the_stalling_effect_is_named(self):
        channels = dict(CHANNELS, rx=k.shift_in("rx", block=True))
        shift = k.sample("d", loc=k.at(7))
        self.assertIs(cycles.stall(k.tick(shift, k.high("cs")), channels), shift)


class TickAndWaitTest(unittest.TestCase):
    def test_a_tick_takes_its_cycles(self):
        ticks = [k.idle(1), k.idle(9), k.tick(k.assign("a", 1)), k.tick(k.high("cs")), k.tick(k.high("cs"), hold=5),
                 k.tick(k.sample("d"), hold=2), k.tick(k.emit("q"))]
        for params in ANSWERS:
            for tick in ticks:
                with self.subTest(params=params, tick=tick):
                    # 4 bits left in X: the emit finds what it shifts out
                    trace = starts(build(tick, s(9), params=params), params, entry=EntryState(x_cnt=4))
                    spent = cycles.tick_cycles(tick, CHANNELS, params)
                    self.assertEqual(trace[1][0] - trace[0][0], spent.least)
                    self.assertTrue(spent.timed)

    def test_a_memory_access_takes_its_cycles_when_the_bus_answers_at_once(self):
        regs = (k.reg("x", Reg.X, pub=True), k.reg("y", Reg.Y, pub=True))
        for params in ANSWERS:
            for tick in (k.tick(k.load("x", 0x20000000)), k.tick(k.store("y", 8, base="x"))):
                with self.subTest(params=params, tick=tick):
                    image = pipeline.build(k.unit(*regs, tick, k.tick(k.assign("x", 9))), params=params)
                    trace = starts(image, params, entry=EntryState(x=0x20000000))
                    spent = cycles.tick_cycles(tick, {}, params)
                    self.assertEqual(trace[1][0] - trace[0][0], spent.least)
                    self.assertFalse(spent.timed)

    def test_the_counts_follow_the_answers_to_the_open_points(self):
        changed = ANSWERS[1]
        self.assertEqual(cycles.tick_cycles(k.idle(3), CHANNELS, changed).least, changed.wait_cycles + 2)
        self.assertEqual(cycles.tick_cycles(k.tick(k.load("a", 0)), CHANNELS, changed).least, changed.mem_cycles)
        self.assertEqual(cycles.tick_cycles(k.tick(k.assign("a", 1)), CHANNELS, changed).least, 1)
        self.assertEqual(cycles.tick_cycles(k.tick(k.high("cs"), hold=7), CHANNELS, changed).least, 8)

    def test_a_wait_takes_its_cycles_from_the_tick_it_sees_its_condition(self):
        for params in ANSWERS:
            for hold in (0, 3):
                for seen in (0, 6):
                    wait = k.wait("p", 1, hold=hold)
                    trace = starts(build(wait, s(9), params=params), params, pins=[0] * seen + [1])
                    self.assertEqual(trace[1][0] - max(seen, trace[0][0]), cycles.wait_cycles(wait, params))


class IfTest(unittest.TestCase):
    """The cycles an ``if`` adds to the path through each arm."""

    def check(self, stmt: ir.If, then: dict, orelse: dict) -> None:
        """``then`` and ``orelse`` are the scripts that send control into each arm."""
        for params in ANSWERS:
            image = build(stmt, s(9), params=params)
            spent = cycles.if_cycles(stmt, params)
            for arm, script in ((0, then), (1, orelse)):
                with self.subTest(params=params, arm=arm):
                    trace = starts(image, params, **script)
                    test = first(trace, (2,), Role.TEST)
                    after = first(trace, (3,))
                    arm_ticks = [tick for tick, path, _role in trace if path[:2] == (2, arm)]
                    if arm_ticks:
                        self.assertEqual(arm_ticks[0] - test, spent.enter[arm])
                        # every arm statement here is `a = n`, which takes one cycle
                        self.assertEqual(after - (arm_ticks[-1] + 1), spent.leave[arm])
                    else:
                        self.assertEqual(after - test, spent.enter[arm] + spent.leave[arm])

    def test_one_arm_with_a_negation(self):
        self.check(k.if_(P_HIGH, [s(1), s(2)]), {"pins": 1}, {"pins": 0})

    def test_one_arm_without_a_negation(self):
        self.check(k.if_(GREATER, [s(1)]), {"entry": EntryState(a=2, b=1)}, {"entry": EntryState(a=1, b=2)})

    def test_two_arms(self):
        self.check(k.if_(P_HIGH, [s(1)], [s(2), s(3)]), {"pins": 1}, {"pins": 0})
        self.check(k.if_(GREATER, [s(1)], [s(2), s(3)]), {"entry": EntryState(a=2, b=1)},
                   {"entry": EntryState(a=1, b=2)})

    def test_a_then_arm_without_words(self):
        self.check(k.if_(P_HIGH, [k.idle(0)], [s(2)]), {"pins": 1}, {"pins": 0})

    def test_a_first_arm_that_does_not_reach_its_end_has_no_jump_over_the_second(self):
        loop = k.loop(k.if_(P_HIGH, [s(1), k.brk()], [s(2)]), k.idle(1))
        for params in ANSWERS:
            stmt = loop.body[0]
            self.assertEqual(cycles.if_cycles(stmt, params).leave, (0, 0))
            trace = starts(build(loop, params=params), params, pins=0)
            # else arm: taken JMP, then its tick
            self.assertEqual(first(trace, (2, 0, 0, 1, 0)) - first(trace, (2, 0, 0), Role.TEST),
                             params.jmp_taken_cycles)

    def test_a_conditional_break_and_continue_are_taken_into_their_arm(self):
        for leave in (k.brk, k.cont):
            stmt = k.if_(P_HIGH, [k.let("u"), leave()])
            loop = k.loop(s(1), stmt, s(2), while_=k.level("r", 1))
            for params in ANSWERS:
                spent = cycles.if_cycles(stmt, params)
                self.assertEqual(spent, cycles.IfCycles((params.jmp_taken_cycles, params.jmp_not_taken_cycles),
                                                        (0, 0)))
                image = build(loop, s(9), params=params)
                # the condition holds: the next instruction is where the break or continue goes
                trace = starts(image, params, pins=1)
                test = first(trace, (2, 0, 1), Role.TEST)
                target = (3,) if leave is k.brk else (2,)
                role = Role.STEP if leave is k.brk else Role.WHILE
                self.assertEqual(first(trace, target, role, after=test) - test, spent.enter[0])
                trace = starts(image, params, pins=0)
                test = first(trace, (2, 0, 1), Role.TEST)
                self.assertEqual(first(trace, (2, 0, 2), after=test) - test, spent.enter[1])


class JumpAndLoopTest(unittest.TestCase):
    def test_a_break_or_continue_of_its_own(self):
        for params in ANSWERS:
            trace = starts(build(k.loop(s(1), k.brk()), s(9), params=params), params)
            self.assertEqual(first(trace, (3,)) - first(trace, (2, 0, 1), Role.BREAK), cycles.jump_cycles(params))
            loop = k.loop(k.if_(P_HIGH, [k.brk()]), s(1), k.cont())
            trace = starts(build(loop, s(9), params=params), params, pins=[0] * 10 + [1])
            jump = first(trace, (2, 0, 2), Role.CONTINUE)
            self.assertEqual(first(trace, (2, 0, 0), Role.TEST, after=jump) - jump, cycles.jump_cycles(params))

    def test_the_jump_back_of_a_forever_loop(self):
        loop = k.loop(k.if_(P_HIGH, [k.brk()]), s(1))
        for params in ANSWERS:
            back = cycles.loop_cycles(loop, params, wrapped=False)
            self.assertEqual(back, cycles.LoopCycles(params.jmp_taken_cycles, None, None))
            trace = starts(build(loop, s(9), params=params), params, pins=[0] * 10 + [1])
            jump = first(trace, (2,), Role.BACK)
            self.assertEqual(jump - (first(trace, (2, 0, 1)) + 1), 0)
            self.assertEqual(first(trace, (2, 0, 0), Role.TEST, after=jump) - jump, back.back)

    def test_the_loop_that_wraps(self):
        loop = k.loop(s(1), s(2))
        for params in ANSWERS:
            back = cycles.loop_cycles(loop, params, wrapped=True)
            self.assertEqual(back, cycles.LoopCycles(params.wrap_cycles, None, None))
            trace = starts(build(loop, params=params), params)
            last = first(trace, (2, 0, 1))
            self.assertEqual(first(trace, (2, 0, 0), after=last) - (last + 1), back.back)

    def test_a_forever_loop_whose_body_does_not_reach_its_end_has_no_back_edge(self):
        loop = k.loop(s(1), k.brk())
        self.assertEqual(cycles.loop_cycles(loop, Params(), wrapped=False), cycles.LoopCycles(None, None, None))

    def test_the_condition_of_a_loop(self):
        loop = k.loop(s(1), while_=P_HIGH)
        for params in ANSWERS:
            edges = cycles.loop_cycles(loop, params, wrapped=False)
            self.assertEqual(edges, cycles.LoopCycles(None, params.jmp_taken_cycles, params.jmp_not_taken_cycles))
            trace = starts(build(loop, s(9), params=params), params, pins=[1] * 6 + [0])
            tests = [tick for tick, path, role in trace if role is Role.WHILE]
            bodies = [tick for tick, path, _role in trace if path == (2, 0, 0)]
            self.assertEqual(bodies[1] - tests[0], edges.again)
            self.assertEqual(first(trace, (3,)) - tests[-1], edges.leave)


if __name__ == "__main__":
    unittest.main()
