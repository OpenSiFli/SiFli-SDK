#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Timing assertions, instruction bounds, action gaps and loop durations."""

from __future__ import annotations

import os
import sys
import unittest
from typing import List
from typing import Optional

HERE = os.path.dirname(os.path.realpath(__file__))
ROOT = os.path.realpath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "tools"))
sys.path.insert(0, HERE)

import ptmc_corpus  # noqa: E402
import ptmc_kernel as k  # noqa: E402

from ptmc import frontend  # noqa: E402
from ptmc import pipeline  # noqa: E402
from ptmc.diag import Diagnostic  # noqa: E402
from ptmc.diag import PtmcError  # noqa: E402
from ptmc.kernel import ir  # noqa: E402
from ptmc.kernel import typecheck  # noqa: E402
from ptmc.kernel.rules import Role  # noqa: E402
from ptmc.kernel.timing import Span  # noqa: E402
from ptmc.machine.env import Unfinished  # noqa: E402
from ptmc.machine import isa  # noqa: E402
from ptmc.machine.isa import Cond  # noqa: E402
from ptmc.machine.isa import Reg  # noqa: E402
from ptmc.machine.params import Params  # noqa: E402
from ptmc.machine.state import EntryState  # noqa: E402
from ptmc.verify import record  # noqa: E402

EQ, GE, LE = ir.Relation.EQ, ir.Relation.GE, ir.Relation.LE

#: p is CH0, r is CH1, d is CH4..CH11; n is exported.
PARAMS = (k.in_("p"), k.in_("r"), k.in_("d", 8), k.out("cs"))
BIND = {"p": 0, "r": 1, "d": range(4, 12), "cs": 12}
N = k.reg("n", Reg.A, pub=True)


def unit(*body: ir.Stmt, params=PARAMS, bind=BIND) -> ir.Unit:
    return k.unit(N, *body, params=params, bind=bind)


def inc() -> ir.Tick:
    """``n += 1``, one cycle."""
    return k.tick(k.add("n", 1))


def found(target: ir.Unit, params: Params = Params()) -> List[Diagnostic]:
    """The diagnostics of the type rules for ``target``; empty when it is accepted."""
    try:
        typecheck.check(target, params)
    except PtmcError as refused:
        return list(refused.diagnostics)
    return []


class TimeCase(unittest.TestCase):
    def accepted(self, target: ir.Unit, params: Params = Params()) -> None:
        self.assertEqual([str(each) for each in found(target, params)], [])

    def rejected(self, target: ir.Unit, params: Params = Params()) -> Diagnostic:
        """The one diagnostic ``target`` gets, which is a time assertion that does not hold."""
        diagnostics = found(target, params)
        self.assertEqual([each.code for each in diagnostics], ["E0601"], [str(each) for each in diagnostics])
        return diagnostics[0]

    def edge(self, make, at: int, relation: ir.Relation = EQ, params: Params = Params()) -> None:
        """``make(relation, k)`` is accepted for ``k == at`` and rejected one cycle to either side that matters."""
        self.accepted(make(relation, at), params)
        if relation is not LE:
            self.rejected(make(relation, at + 1), params)
        if relation is not GE and at:
            self.rejected(make(relation, at - 1), params)


def repeat(rounds: int, *body: ir.Stmt, name: str = "c") -> List[ir.Stmt]:
    """``repeat rounds { body }`` as the expansion writes it, its counter in B."""
    return [k.reg(name, Reg.B), k.tick(k.assign(name, rounds - 1)),
            ir.Loop(tuple(body), k.compare(name, Cond.NEQDEC), k.HERE, rounds), k.drop(name)]


def high() -> ir.Tick:
    return k.tick(k.high("cs"))


def low() -> ir.Tick:
    return k.tick(k.low("cs"))


def measured(image, limit: int) -> List[int]:
    """Cycles between the starts of the actions one after the other in a run of ``image``, all of them timed."""
    result = k.run(image, limit)
    ticks = [tick for tick, address in result.starts if record.acts(isa.decode(image.words[address]))]
    return [later - earlier for earlier, later in zip(ticks, ticks[1:])]


def span_before(target: ir.Unit, path: ir.Path, name: str, params: Params = Params()) -> Span:
    return dict(typecheck.check(target, params).before[path])[name]


class TransferTest(TimeCase):
    """One rule of the time state each."""

    def test_let_now_captures_the_boundary(self):
        self.edge(lambda rel, at: unit(k.let("t"), k.static_assert("t", at, rel), k.idle(1)), 0)
        self.rejected(unit(k.let("t"), k.static_assert("t", 1, GE), k.idle(1)))

    def test_a_timed_tick_adds_its_cycles_to_both_ends(self):
        for tick, cycles in ((k.idle(1), 1), (k.idle(5), 5), (inc(), 1), (k.tick(k.high("cs"), hold=6), 7),
                             (k.tick(k.sample("d"), hold=2), 3)):
            params = PARAMS + (k.shift_in("rx"),)
            for relation in (EQ, GE, LE):
                self.edge(lambda rel, at: unit(k.let("t"), tick, k.static_assert("t", at, rel), params=params),
                          cycles, relation)

    def test_a_tick_that_may_stall_adds_to_the_lower_end_only(self):
        params = PARAMS + (k.shift_in("rx", block=True),)
        stalls = k.tick(k.sample("d", loc=k.at(5, 9)), hold=2, loc=k.at(5))
        self.edge(lambda rel, at: unit(k.let("t"), stalls, k.static_assert("t", at, rel), params=params), 3, GE)
        for relation in (EQ, LE):
            refused = self.rejected(unit(k.let("t"), stalls, k.static_assert("t", 1000, relation), params=params))
            self.assertIn("at least 3 cycles", refused.message)
            # the diagnostic points at the effect that can wait
            self.assertEqual(refused.notes[0].loc, k.at(5, 9))
            self.assertIn("IFIFO", refused.notes[0].message)

    def test_a_wait_adds_to_the_lower_end_only(self):
        wait = k.wait("p", 1, hold=4, loc=k.at(6))
        self.edge(lambda rel, at: unit(k.let("t"), wait, k.static_assert("t", at, rel)), 5, GE)
        refused = self.rejected(unit(k.let("t"), wait, k.static_assert("t", 5)))
        self.assertEqual(refused.notes[0].loc, k.at(6))
        self.rejected(unit(k.let("t"), wait, k.static_assert("t", 10 ** 6, LE)))

    def test_let_wait_captures_the_tick_the_condition_is_seen_in(self):
        for hold in (0, 3):
            self.edge(lambda rel, at: unit(k.wait("p", 1, hold=hold, bind="t"), k.static_assert("t", at, rel)),
                      1 + hold)
            self.edge(lambda rel, at: unit(k.wait("p", 1, hold=hold, bind="t"), inc(), k.static_assert("t", at, rel)),
                      2 + hold)

    def test_the_arms_of_an_if_meet_in_the_union_of_their_spans(self):
        # one arm of no instruction and one of two: the test is 1 cycle, the arm 2
        def make(rel, at):
            return unit(k.let("t"), k.if_(k.level("p", 1), [inc(), inc()]), k.static_assert("t", at, rel))

        self.edge(make, 1, GE)
        self.edge(make, 3, LE)
        refused = self.rejected(make(EQ, 1))
        self.assertIn("between 1 and 3 cycles", refused.message)
        self.assertEqual(span_before(make(GE, 0), (3,), "t"), Span(1, 3))

    def test_an_instant_captured_in_one_arm_leaves_the_scope_at_the_merge(self):
        target = unit(k.if_(k.level("p", 1), [k.let("u"), inc()]), inc())
        before = typecheck.check(target).before
        self.assertEqual(dict(before[(1, 0, 1)]), {"u": Span(0, 0)})
        self.assertEqual(dict(before[(2,)]), {})

    def test_in_a_loop_an_instant_from_outside_keeps_the_lower_end_of_the_entry(self):
        def make(rel, at):
            return unit(k.let("t"), inc(), k.loop(k.static_assert("t", at, rel), inc(), k.if_(k.level("p", 1), [k.brk()])))

        self.edge(make, 1, GE)
        refused = self.rejected(make(LE, 10 ** 6))
        self.assertIn("at least 1 cycle", refused.message)
        self.assertIn("any number of rounds", refused.notes[0].message)

    def test_a_loop_that_never_gets_back_to_its_head_runs_one_round(self):
        # every path through the body leaves it: after 2 cycles at `break` in the arm, after 4 at the end
        def make(rel, at):
            return unit(k.let("t"), k.loop(k.idle(1), k.if_(k.level("p", 1), [k.brk()]), k.idle(1), k.brk()),
                        k.static_assert("t", at, rel), k.tick())

        self.edge(make, 4, LE)
        self.edge(make, 2, GE)
        self.assertEqual(self.rejected(make(LE, 3)).notes[0].message, "the paths through this loop take 2 and 4 cycles")

    def test_an_instant_captured_in_a_loop_does_not_outlive_the_round(self):
        def make(rel, at):
            return unit(k.loop(k.let("u"), inc(), k.static_assert("u", at, rel), k.if_(k.level("p", 1), [k.brk()])))

        self.edge(make, 1)

    def test_a_break_reaches_the_statement_after_the_loop_only(self):
        # the path that breaks takes 5 more cycles; it does not reach the assertion in the body
        def make(rel, at):
            return unit(k.loop(k.let("u"), k.if_(k.level("p", 1), [k.idle(5), k.brk()]), k.static_assert("u", at, rel),
                               inc(), while_=k.level("r", 1)))

        self.edge(make, 1)

    def test_a_continue_reaches_the_condition_only(self):
        def make(rel, at):
            return unit(k.loop(k.let("u"), k.if_(k.level("p", 1), [k.idle(5), k.cont()]),
                               k.static_assert("u", at, rel), inc(), while_=k.level("r", 1)))

        self.edge(make, 1)

    def test_the_end_of_the_body_reaches_the_condition_and_the_exit(self):
        def make(rel, at):
            return unit(k.let("t"), k.loop(k.idle(3), while_=k.level("p", 1)), k.static_assert("t", at, rel))

        # one round and the condition that does not hold
        self.edge(make, 4, GE)

    def test_a_loop_whose_only_way_out_is_a_break(self):
        def make(rel, at):
            return unit(k.let("t"), k.loop(k.idle(2), k.if_(k.level("p", 1), [k.idle(3), k.brk()]), inc()),
                        k.static_assert("t", at, rel))

        # 2, the JMP that falls into the arm 1, 3, and the break of its own 1
        self.edge(make, 7, GE)

    def test_the_diagnostic_names_the_assertion_the_capture_and_what_made_the_span_vary(self):
        target = unit(k.let("t", loc=k.at(11, 5)), k.if_(k.level("p", 1), [inc(), inc()], loc=k.at(12, 5)),
                      k.static_assert("t", 1, loc=k.at(14, 5)))
        refused = self.rejected(target)
        self.assertEqual(refused.loc, k.at(14, 5))
        self.assertEqual([(note.loc, note.message) for note in refused.notes], [
            (k.at(12, 5), "the paths through this `if` take 3 and 1 cycles"), (k.at(11, 5), "`t` is captured here")])
        self.assertIn("`>=` or `<=`", refused.hint)

    def test_the_counts_come_from_the_params(self):
        def make(rel, at):
            return unit(k.wait("p", 1, bind="t"), inc(), k.idle(2), k.static_assert("t", at, rel))

        # wait_cycles + 1 + (wait_cycles + 1): idle 2 is a WAIT that holds 1
        self.edge(make, 4)
        self.edge(make, 2 + 1 + 3, params=Params(wait_cycles=2))

        def jumps(rel, at):
            return unit(k.let("t"), k.loop(k.if_(k.level("p", 1), [k.brk()]), inc(), while_=k.level("r", 1)),
                        k.static_assert("t", at, rel))

        self.edge(jumps, 1, GE)
        self.edge(jumps, 3, GE, params=Params(jmp_taken_cycles=3, jmp_not_taken_cycles=2))


class TimingResultTest(unittest.TestCase):
    """What the time analysis gives for each instruction."""

    def test_every_instruction_has_an_entry(self):
        target = unit(k.let("t"), inc(),
                      k.loop(k.if_(k.level("p", 1), [inc()], [inc(), inc()]), k.if_(k.level("r", 1), [k.brk()]),
                             k.cont(), while_=k.compare("n", Cond.NEQ)))
        image = pipeline.build(target)
        keys = {(origin.path, origin.role) for origin in image.origins}
        self.assertEqual(keys, set(image.timing.starts))
        # 1, then both arms of the first `if` 3, the second test 1 and the continue 1
        self.assertEqual(image.timing.at((3,), Role.WHILE), {"t": Span(6, None)})
        # the shortest way out is the break of the first round
        self.assertEqual(image.timing.at((), Role.END), {"t": Span(5, None)})


class RecordTest(unittest.TestCase):
    def gaps(self, target: ir.Unit, params: Params = Params()) -> List[Optional[Span]]:
        image = pipeline.build(target, params=params)
        return [image.timing.gaps.get((origin.path, origin.role)) for origin in image.origins]

    def test_the_first_action_has_no_gap_and_the_next_one_counts_from_its_start(self):
        self.assertEqual(self.gaps(unit(high(), k.idle(3), low())), [None, None, Span(4, 4)])

    def test_registers_idle_and_jumps_are_no_action_and_a_tick_is_one(self):
        both = k.tick(k.high("cs"), k.sample("d"))
        target = unit(high(), inc(), k.idle(2), k.if_(k.level("p", 1), [inc()]), both, low(),
                      params=PARAMS + (k.shift_in("rx"),))
        # high, n += 1, idle, the JMP over the arm, n += 1 in the arm, the tick of two effects, low
        self.assertEqual(self.gaps(target), [None, None, None, None, None, Span(5, 6), Span(1, 1)])

    def test_a_wait_and_a_tick_that_may_stall_act_from_their_start_on(self):
        self.assertEqual(self.gaps(unit(high(), k.wait("p", 1, hold=2), low())), [None, Span(1, None), Span(3, 3)])
        blocking = PARAMS + (k.shift_in("rx", block=True),)
        self.assertEqual(self.gaps(unit(high(), k.tick(k.sample("d"), hold=1), low(), params=blocking)),
                         [None, Span(1, None), Span(2, None)])

    def test_an_action_counts_from_every_action_right_before_it(self):
        # low comes 2 after high through the arm, or 3 after the start of the WAIT and at least 1 after it acts
        target = unit(k.wait("p", 1), k.if_(k.level("r", 1), [high()]), low())
        self.assertEqual(self.gaps(target)[-1], Span(1, 2))
        # around a loop: low, the test that falls and the jump back
        target = unit(k.loop(high(), k.idle(4), low(), k.if_(k.level("p", 1), [k.brk()])), high())
        self.assertEqual(self.gaps(target), [Span(3, 3), None, Span(5, 5), None, None, Span(2, 2)])

    def test_the_counts_come_from_the_params(self):
        target = unit(k.loop(high(), k.wait("p", 1), low(), k.if_(k.level("r", 1), [k.brk()]), inc()))
        params = Params(jmp_taken_cycles=3, jmp_not_taken_cycles=2, wait_cycles=4)
        # back to high: 1 for low, 2 for the test that falls, 1 for n += 1, 3 for the jump back
        self.assertEqual(self.gaps(target, params)[:3], [Span(7, 7), Span(1, None), Span(4, 4)])

    def test_the_round_of_every_forever_loop(self):
        target = unit(k.loop(high(), k.loop(k.idle(2), k.if_(k.level("p", 1), [k.brk()])), low()))
        image = pipeline.build(target)
        self.assertEqual(image.shape.ending.value, "wrap")
        # high 1, the inner loop at least once 2 + 1, low 1; the inner loop 2, the test 1 and the jump back 1
        self.assertEqual(image.timing.rounds, {(1,): Span(5, None), (1, 0, 1): Span(4, 4)})
        # a loop control never gets back around has none
        self.assertEqual(pipeline.build(unit(k.loop(high(), k.brk()), low())).timing.rounds, {})

    def test_a_known_number_of_rounds(self):
        target = unit(high(), *repeat(3, k.idle(5)), low())
        # 1 for high, 1 to load the counter, 3 rounds of 5 and the JMP
        self.assertEqual(self.gaps(target)[-1], Span(20, 20))
        self.assertEqual(measured(pipeline.build(target), 100), [20])

    def test_a_known_number_of_rounds_with_an_action_in_each(self):
        # the action of the last round is the one right before low; before it, high of the first round
        target = unit(*repeat(4, k.idle(3), high()), low())
        self.assertEqual(self.gaps(target), [None, None, Span(5, 5), None, Span(2, 2)])

    def test_a_round_that_may_pass_no_action(self):
        # a round passes the arm or not, so an action counts from high up to all 4 rounds back
        target = unit(high(), *repeat(4, k.idle(2), k.if_(k.level("p", 1), [low()])), low())
        gaps = self.gaps(target)
        # the arm of the first round: 1, the load 1, 2 and the test 1; 3 rounds without the arm of 2 + 1 + 1
        self.assertEqual(gaps[4], Span(5, 5 + 3 * 4))
        # after the arm of the last round: low and the condition; after none: 1 + 1 and 4 rounds
        self.assertEqual(gaps[-1], Span(2, 2 + 4 * 4))

    def test_a_break_leaves_the_rounds_unknown(self):
        target = unit(high(), *repeat(3, k.idle(5), k.if_(k.level("p", 1), [k.brk()])), low())
        # the shortest way out is the break of the first round: 1 + 1 + 5 + 1
        self.assertEqual(self.gaps(target)[-1], Span(8, None))

    def test_instants_across_and_inside_a_loop_of_known_rounds(self):
        def make(rel, at):
            return unit(k.let("t"), *repeat(3, k.idle(5)), k.static_assert("t", at, rel))

        TimeCase.edge(self.case, make, 19)

        def inside(rel, at):
            return unit(k.let("t"), *repeat(3, k.static_assert("t", at, rel), k.idle(5)))

        # 1 for the load, then up to 2 rounds of 6 before the last
        TimeCase.edge(self.case, inside, 13, LE)
        TimeCase.edge(self.case, inside, 1, GE)
        self.assertIn("this loop runs 3 rounds", self.case.rejected(inside(EQ, 1)).notes[0].message)

    def setUp(self):
        self.case = TimeCase()


class RepeatTimeTest(TimeCase):
    def build(self, text: str):
        lowered = frontend.lower(text, "burst.ptm")
        return lowered.unit, pipeline.build(lowered.unit)

    def test_eight_pulses_take_25_cycles_and_nine_do_not(self):
        text = """
proc burst(clk: Out<1>) {{
    let t = now
    repeat {count} {{
        clk = high
        clk = low
    }}
    static_assert(now - t == 25cyc)
}}

instance b = burst(clk = CH0)
"""
        unit_, image = self.build(text.format(count=8))
        self.assertEqual(len(image.words), 5)
        with self.assertRaises(PtmcError) as refused:
            frontend.translate(text.format(count=9), "burst.ptm")
            self.build(text.format(count=9))
        self.assertEqual([each.code for each in refused.exception.diagnostics], ["E0601"])
        self.assertIn("exactly 28 cycles", refused.exception.diagnostics[0].message)

    def long(self, rounds: int, cycles: int):
        """``p = low`` after ``repeat rounds { idle cycles }`` after ``p = high``, and its gap."""
        _unit, image = self.build(f"""
proc long(p: Out<1>) {{
    p = high
    repeat {rounds} {{ idle {cycles} }}
    p = low
}}

instance l = long(p = CH0)
""")
        gap = image.timing.gaps[(image.origins[-1].path, Role.STEP)]
        self.assertEqual(gap.lo, gap.hi)
        return image, gap.lo

    def test_a_delay_longer_than_one_instruction_is_exact(self):
        # 1 for p = high, 1 for the load, each round the WAIT and the JMP; the interpreter takes 24 s to
        # run all of it, so it runs the same loop with fewer rounds and with a shorter delay
        self.assertEqual(self.long(100, 60000)[1], 1 + 1 + 100 * 60001)
        for rounds, cycles in ((2, 60000), (100, 600)):
            with self.subTest(rounds=rounds, cycles=cycles):
                image, gap = self.long(rounds, cycles)
                self.assertEqual(measured(image, gap + 10), [gap])

    def test_rounds_that_are_not_known_give_a_lower_bound_of_the_fewest(self):
        _unit, image = self.build("""
proc unknown(p: Out<1>, r: In<1>) {
    pub let count: u16
    p = high
    repeat count { idle 10 }
    p = low
    repeat 5 { idle 10; if r == 1 { break } }
    p = high
    let n: u16 = 3
    loop { idle 10 } while n-- != 0
    p = low
}

instance u = unknown(p = CH0, r = CH1)
""")
        gaps = [image.timing.gaps.get((origin.path, origin.role)) for origin in image.origins]
        actions = [gap for gap, origin in zip(gaps, image.origins) if gap is not None]
        # no round: the copy, the test that leaves; one round to the break: the load, 10, the test;
        # one round: the load of n, 10, the test
        self.assertEqual(actions, [Span(3, None), Span(13, None), Span(13, None)])


def dvp(*asserts: ir.Stmt) -> ir.Unit:
    """cam.ptm with ``asserts`` before the sample instead of its own, and ``done`` captured after ``rise``."""
    program = ptmc_corpus.dvp()
    frames, outer = program.proc.body
    inner = outer.body[3]
    rise = inner.body[:2]
    body = rise + (k.let("done"),) + inner.body[2:4] + tuple(asserts) + inner.body[5:]
    inner = ir.Loop(body, inner.cond, inner.loc)
    outer = ir.Loop(outer.body[:3] + (inner,) + outer.body[4:], outer.cond, outer.loc)
    return k.with_body(program, (frames, outer))


class TraceTimeTest(TimeCase):
    def test_dvp_on_the_path_where_neither_test_jumps(self):
        self.accepted(dvp(k.static_assert("t", 3)))
        self.accepted(dvp(k.static_assert("done", 2)))
        self.assertIn("exactly 2 cycles", self.rejected(dvp(k.static_assert("t", 2))).message)
        self.assertIn("exactly 2 cycles", self.rejected(dvp(k.static_assert("done", 3))).message)

    def test_an_instant_captured_after_arms_of_different_lengths(self):
        self.accepted(unit(k.if_(k.level("p", 1), [inc(), inc()]), k.let("t"), k.idle(1), k.static_assert("t", 1)))

    def test_an_instant_captured_before_arms_of_no_and_two_instructions(self):
        def make(rel, at):
            return unit(k.let("t"), k.if_(k.level("p", 1), [inc(), inc()]), k.static_assert("t", at, rel))

        refused = self.rejected(make(EQ, 1))
        self.assertIn("between 1 and 3 cycles", refused.message)
        self.accepted(make(GE, 1))
        self.accepted(make(LE, 3))

    def test_a_loop_left_by_a_break(self):
        def make(at):
            return unit(k.let("t"), k.loop(k.if_(k.level("p", 1), [k.brk()]), k.idle(1), while_=k.level("r", 1)),
                        k.static_assert("t", at, GE))

        self.accepted(make(1))
        self.rejected(make(2))

    def test_a_loop_with_a_continue(self):
        def make(at):
            return unit(k.let("t"), k.loop(k.if_(k.level("p", 1), [k.cont()]), k.idle(5), while_=k.level("r", 1)),
                        k.static_assert("t", at, GE))

        self.accepted(make(2))
        self.rejected(make(3))

    def test_a_sample_that_waits_for_room_in_a_full_ififo(self):
        params = PARAMS + (k.shift_in("rx", push_every=8, block=True, loc=k.at(3)),)

        def make(relation, at):
            return unit(k.let("t"), k.tick(k.sample("d", loc=k.at(7, 9)), loc=k.at(7)), k.tick(k.high("cs")),
                        k.static_assert("t", at, relation), params=params)

        refused = self.rejected(make(EQ, 2))
        self.assertEqual(refused.notes[0].loc, k.at(7, 9))
        self.accepted(make(GE, 2))
        # the IFIFO is full and a complete word waits in Y: this sample waits until that word is pushed, at
        # the end of the tick of the read (P21)
        image = pipeline.build(make(GE, 2))
        full = EntryState(y_cnt=8, ififo=(0,) * 8)

        def rise_of_cs(**script) -> Optional[int]:
            result = k.run(image, 64, full, **script)
            return next((obs.tick for obs in result.trace if obs.do >> 12 & 1), None)

        self.assertEqual(rise_of_cs(ififo_take={0: 1}), 2)
        self.assertEqual(rise_of_cs(ififo_take={9: 1}), 11)
        never = k.run(image, 64, full)
        self.assertEqual(never.outcome, Unfinished(64))
        self.assertTrue(all(not obs.do for obs in never.trace))

    def test_a_wait_whose_instant_is_not_used(self):
        image = pipeline.build(unit(k.wait("p", 1, bind="t"), inc()))
        self.assertEqual(len(image.words), 2)
        image = pipeline.build(unit(k.wait("p", 1, bind="t")))
        self.assertEqual(len(image.words), 2)
        self.assertEqual(k.run(image, 50, pins=0).outcome, Unfinished(50))


if __name__ == "__main__":
    unittest.main()
