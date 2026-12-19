#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Compare timing bounds with instruction traces for generated programs and the PTM examples."""

from __future__ import annotations

import dataclasses
import os
import random
import sys
import unittest
from typing import Dict
from typing import List
from typing import Optional
from typing import Tuple

HERE = os.path.dirname(os.path.realpath(__file__))
ROOT = os.path.realpath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "tools"))
sys.path.insert(0, HERE)

import ptmc_generate  # noqa: E402
import ptmc_kernel as k  # noqa: E402

from ptmc import frontend  # noqa: E402
from ptmc import pipeline  # noqa: E402
from ptmc.backend.layout import Image  # noqa: E402
from ptmc.backend.layout import Origin  # noqa: E402
from ptmc.kernel import ir  # noqa: E402
from ptmc.kernel import rules  # noqa: E402
from ptmc.kernel.rules import Role  # noqa: E402
from ptmc.machine import isa  # noqa: E402
from ptmc.machine import interp  # noqa: E402
from ptmc.machine.chips import sf32lb57x as chip  # noqa: E402
from ptmc.machine.params import Params  # noqa: E402
from ptmc.machine.state import EntryState  # noqa: E402
from ptmc.verify import dynamic  # noqa: E402
from ptmc.verify import record  # noqa: E402

SEED = 0x54494D45
PROGRAMS = 32
LIMIT = 240
# Allow longer loops to finish in the examples.
CORPUS_LIMIT = 1500
#: Directories of the tree that hold PTM programs.
TREE = ("tests/ptmc/ptm", "example/hal/ptm/ptm_lang/src", "example/hal/ptm/ptm_lang/probe/src")
#: The working assumptions and two sets of answers that change every count the time rules use.
ANSWERS = (
    Params(),
    Params(jmp_not_taken_cycles=2, wait_cycles=2),
    Params(jmp_taken_cycles=3, jmp_not_taken_cycles=2, wait_cycles=3, mem_cycles=2, wrap_cycles=2),
)
#: The fetch from RAM0, the slowest RAM measured: the record of a program in RAM, made with the least fetch
#: of the working assumptions, holds where the buffer is linked into RAM0 as well.
RAM0 = dataclasses.replace(Params(), fetch_hclk=8)
#: Generated programs in RAM, each run at every prescaler of :data:`RAM_PSC` and every fetch time of
#: :data:`RAM_FETCH`: a fetch takes the same cycles of hclk at any prescaler, so fewer ticks of the core.
RAM_PROGRAMS = 24
RAM_PSC = (0, 1, 3, 255)
RAM_FETCH = (6, 8)


def in_scope(declared: ir.Path, origin: Origin) -> bool:
    """Whether the word of ``origin`` belongs to the statements after ``declared`` in its block."""
    block, index = declared[:-1], declared[-1]
    if origin.role is Role.END:
        return block == ()
    path = origin.path
    return len(path) > len(block) and path[:len(block)] == block and path[len(block)] > index


def loop_around(body: ir.Block, path: ir.Path) -> ir.Path:
    for length in range(len(path) - 2, 0, -2):
        if isinstance(ir.stmt_at(body, path[:length]), ir.Loop):
            return path[:length]
    raise AssertionError(f"{path} is in no loop")


def loop_back(unit: ir.Unit, image: Image, origin: Origin) -> ir.Path:
    """The loop whose head an edge back from the word of ``origin`` goes to."""
    body = unit.proc.body
    if origin.role in (Role.BACK, Role.WHILE):
        return origin.path
    if origin.role is Role.CONTINUE:
        return loop_around(body, origin.path)
    if origin.role is Role.TEST and isinstance(rules.if_form(ir.stmt_at(body, origin.path)).jump, ir.Continue):
        return loop_around(body, origin.path + (0, 0))
    assert image.shape.wrapped is not None, origin
    return image.shape.wrapped


def inside(loop: ir.Path, origin: Origin) -> bool:
    """Whether the word of ``origin`` belongs to the loop ``loop``: its body or its own jump."""
    if origin.role is Role.END:
        return False
    path = origin.path
    return path[:len(loop) + 1] == loop + (0,) or (path == loop and origin.role in (Role.BACK, Role.WHILE))


def own_cycles(ins: isa.Instruction, params: Params) -> int:
    """Cycles the instruction ``ins`` takes once it sees its condition or ends its stall."""
    if isinstance(ins, isa.Wait):
        return params.wait_cycles + ins.dly
    if isinstance(ins, isa.Io):
        return 1 + ins.dly
    if isinstance(ins, isa.Set):
        return 1
    return params.mem_cycles


def may_wait(ins: isa.Instruction) -> bool:
    """Whether ``ins`` can see its condition or end a stall after the tick it starts in."""
    if isinstance(ins, isa.Wait):
        return True
    if isinstance(ins, isa.Io):
        return bool(ins.iocnt.bits)
    return isinstance(ins, isa.Set) and isa.Reg.FIFO in (ins.rd, ins.rn)


def seen(step: Step, params: Params, fetch: int) -> Optional[Tuple[int, int]]:
    """The earliest and latest tick the instruction of ``step`` sees its condition or acts in; None for the last.

    The next instruction starts its own cycles after that tick, the restart of the core in between; from RAM it
    starts no earlier than the fetch time after the start, and when that is what decides the next start the
    tick is known only to be no later.
    """
    if step.after is None:
        return None
    latest = step.after - (params.wrap_cycles if step.restarts else 0) - own_cycles(step.ins, params)
    if not step.in_ram or step.after > step.tick + fetch:
        return latest, latest
    return (step.tick, latest) if may_wait(step.ins) else (step.tick, step.tick)


def within(span, elapsed: int) -> bool:
    return span.lo <= elapsed and (span.hi is None or elapsed <= span.hi)


#: Words a proc in RAM has for its place, left out of the run in source order.
_PLACED = (Role.ENTRY, Role.ENTER, Role.RETURN, Role.LEAVE)


@dataclasses.dataclass
class Step:
    """An instruction a run executed, in source order: its start, the next start, and where it is."""

    tick: int
    after: Optional[int]
    index: int
    rank: int
    origin: Origin
    ins: isa.Instruction
    in_ram: bool
    #: Whether the next start is 0 after the end word, a restart of the core.
    restarts: bool
    #: ``(start, origin)`` of the words for the place of a proc in RAM run since the instruction before.
    placed: Tuple[Tuple[int, Origin], ...] = ()


def source_order(image: Image) -> Dict[int, int]:
    """Rank in source order of every word of ``image``, the words of the TCM first and those of RAM after."""
    tcm = len(image.words)
    if not image.ram:
        return {index: index for index in range(tcm)}
    groups: List[List[int]] = [[]]
    end = None
    for index, origin in enumerate(image.origins):
        if origin.role is Role.RETURN:
            if groups[-1]:
                groups.append([])
        elif origin.role is Role.END:
            end = index
        elif origin.role is not Role.ENTRY:
            groups[-1].append(index)
    fragments = iter(group for group in groups if group)
    order: List[int] = []
    for index, origin in enumerate(image.ram_origins):
        if origin.role is Role.ENTER:
            order += next(fragments)
        elif origin.role is Role.LEAVE:
            order.append(end)
        else:
            order.append(tcm + index)
    return {index: rank for rank, index in enumerate(order)}


def steps(image: Image, starts: List[Tuple[int, int]]) -> List[Step]:
    """The instructions of a run without those a proc in RAM has for its place."""
    tcm = len(image.words)
    words = list(image.words) + list(image.ram)
    origins = list(image.origins) + list(image.ram_origins)
    rank = source_order(image)

    def index(address: int) -> int:
        return tcm + (address - dynamic.RAM_BASE) // 4 if image.ram and address >= dynamic.RAM_BASE else address

    wrap_from = image.config.ccr["END0"] if image.config.ccr["REP"] else None
    out = []
    placed: List[Tuple[int, Origin]] = []
    for number, (tick, address) in enumerate(starts):
        at = index(address)
        origin = origins[at]
        if origin.role in _PLACED:
            placed.append((tick, origin))
            continue
        after = starts[number + 1] if number + 1 < len(starts) else None
        out.append(Step(tick, None if after is None else after[0], at, rank[at], origin, isa.decode(words[at]),
                        at >= tcm, after is not None and at == wrap_from and after[1] == 0, tuple(placed)))
        placed = []
    return out


def placed_after(image: Image, declared: ir.Path, origin: Origin, first: bool) -> bool:
    """Whether a word for the place of a proc in RAM runs after the statement ``declared`` in the walk of the proc.

    The jump into a fragment comes before its first statement and the way back to RAM before the
    statement ``back`` (``ptmc.kernel.place.Fragment``); the jump to the end word comes after the body,
    and the entry after the end word of a proc whose outermost loop wraps, but not at the ``first``
    instruction of a run.
    """
    if origin.role is Role.ENTER:
        return in_scope(declared, origin)
    if origin.role is Role.RETURN:
        (fragment,) = [each for each in image.placement.fragments if each.path == origin.path]
        return in_scope(declared, Origin(fragment.block + (fragment.back,), Role.STEP, origin.loc))
    if origin.role is Role.ENTRY and first:
        return False
    return len(declared) == 1


def boundary(image: Image, declared: ir.Path, step: Step, first: bool) -> int:
    """The tick the zero word statement ``declared`` stands for, control passing it on the way to ``step``.

    It is the start of the first word that runs after it, a word for the place of a proc in RAM included:
    those take their cycles in the time analysis too.
    """
    for tick, origin in step.placed:
        if placed_after(image, declared, origin, first):
            return tick
    return step.tick


def corpus() -> List[Tuple[str, str]]:
    found = []
    for directory in TREE:
        folder = os.path.join(ROOT, directory)
        for name in sorted(os.listdir(folder)):
            if name.endswith(".ptm"):
                with open(os.path.join(folder, name), encoding="utf-8") as stream:
                    found.append((name, stream.read()))
    return found


def checkable(body: ir.Block) -> List[Tuple[ir.Path, ir.StaticAssert]]:
    """The time assertions followed by an instruction of their own block."""
    found = []
    for path, stmt in ir.walk(body):
        if isinstance(stmt, ir.StaticAssert):
            block = body if len(path) == 1 else ir.blocks(ir.stmt_at(body, path[:-2]))[path[-2]]
            if rules.emitting(block[path[-1] + 1:]):
                found.append((path, stmt))
    return found


def environment(rng: random.Random, image: Image, limit: int = LIMIT) -> Dict[str, object]:
    """A script for ``ScriptedEnv``: levels that hold for a few ticks, FIFO traffic, events, memory."""
    def held(bits: int) -> List[int]:
        levels = []
        while len(levels) < limit:
            levels += [rng.getrandbits(bits)] * rng.randrange(1, 12)
        return levels[:limit]

    script: Dict[str, object] = {"pins": held(16), "triggers": [level & ~1 for level in held(128)],
                                 "pads": held(80)}
    if image.config.icr["IFIFO"]:
        script["ififo_take"] = {tick: 1 for tick in range(limit) if rng.random() < 0.3}
    if image.config.ocr["OFIFO"]:
        script["ofifo_put"] = {tick: (rng.getrandbits(32),) for tick in range(limit) if rng.random() < 0.08}
    script["set_events"] = {tick: rng.getrandbits(16) for tick in range(limit) if rng.random() < 0.2}
    # what a load reads decides loops on it: mostly 0, at times a word that keeps them going
    script["memory"] = {ins.addr * 4: rng.choice((0, 0, 0, 1)) for ins in map(isa.decode, image.words)
                        if isinstance(ins, isa.Ldm)}
    return script


def entry(rng: random.Random, image: Image) -> EntryState:
    both = image.config.icr["IFIFO"] and image.config.ocr["OFIFO"]
    depth = chip.FIFO_DEPTH_SHARED if both else chip.FIFO_DEPTH_ALONE
    return EntryState(
        x=rng.getrandbits(32), y=rng.getrandbits(32), a=rng.choice((0, 1, 5, rng.getrandbits(16))),
        b=rng.choice((0, 2, rng.getrandbits(16))), y_cnt=rng.choice((0, 8, 24)), x_cnt=rng.choice((0, 4, 8)),
        ififo=tuple(range(rng.randrange(depth + 1))) if image.config.icr["IFIFO"] else (),
        ofifo=tuple(range(rng.randrange(depth + 1))) if image.config.ocr["OFIFO"] else (),
        events=rng.getrandbits(16))


class TimeSoundnessTest(unittest.TestCase):
    def test_ram_fifo_gap_starts_when_data_arrives(self):
        text = ("proc t(tx: ShiftOut<dir = Left, pop_every = 8, block = true>, q: Out<1>) in ram {\n"
                "    let n: u16 = tx.fifo\n    q = high\n    q = low\n}\ninstance main = t(q = CH0) on core 0\n")
        image = pipeline.build(frontend.translate(text, "fifo.ptm"))
        trace = k.run(image, ofifo_put={10: (7,)}).trace
        popped = next(t for t, cycle in enumerate(trace) if cycle.ofifo_popped == 7)
        high = next(t for t, cycle in enumerate(trace) if cycle.do)
        self.assertEqual((popped, high), (10, 11))
        gaps = [span.lo for _, span in sorted(image.timing.gaps.items())]
        self.assertEqual(gaps, [high - popped, 6])

    def check_run(self, unit: ir.Unit, image: Image, params: Params, starts: List[Tuple[int, int]]) -> None:
        body = unit.proc.body
        timing = image.timing
        lets = {stmt.name: path for path, stmt in ir.walk(body) if isinstance(stmt, ir.LetNow)}
        waits = {path: stmt for path, stmt in ir.walk(body) if isinstance(stmt, ir.Wait) and stmt.bind is not None}
        declared = dict(lets, **{stmt.bind: path for path, stmt in waits.items()})
        asserts = checkable(body)
        captured: Dict[str, Tuple[int, int]] = {}
        run = steps(image, starts)
        fetch = interp.fetch_ticks(params, unit.proc.psc)
        previous: Optional[Step] = None
        for step in run:
            tick, origin = step.tick, step.origin
            first = previous is None
            passed = []
            for path in list(lets.values()) + [path for path, _stmt in asserts]:
                if not in_scope(path, origin):
                    continue
                if previous is not None:
                    before = previous.origin
                    if in_scope(path, before) and not (
                            step.rank <= previous.rank and path[:len(loop_back(unit, image, before)) + 1]
                            == loop_back(unit, image, before) + (0,)):
                        continue
                passed.append(path)
            for name, path in lets.items():
                if path in passed:
                    at = boundary(image, path, step, first)
                    captured[name] = (at, at)
            for path, stmt in asserts:
                if path in passed:
                    early, late = captured[stmt.since]
                    at = boundary(image, path, step, first)
                    least, most = at - late, at - early
                    span = dict(timing.before[path])[stmt.since]
                    self.assertTrue(span.lo <= most and (span.hi is None or least <= span.hi),
                                    (path, stmt, span, least, most))
                    if least == most:
                        self.assertTrue(span.holds(ir.Relation.EQ, least) or stmt.relation is not ir.Relation.EQ)
                    holds = {ir.Relation.EQ: least == most == stmt.cycles, ir.Relation.GE: most >= stmt.cycles,
                             ir.Relation.LE: least <= stmt.cycles}[stmt.relation]
                    self.assertTrue(holds, (path, stmt, least, most))
            spans = timing.at(origin.path, origin.role)
            for name, path in declared.items():
                if not in_scope(path, origin):
                    self.assertNotIn(name, spans, origin)
                    continue
                span = spans[name]
                early, late = captured[name]
                self.assertTrue(span.lo <= tick - early and (span.hi is None or tick - late <= span.hi),
                                (origin, name, span, tick - late, tick - early))
            if origin.role is Role.STEP and origin.path in waits:
                when = seen(step, params, fetch)
                if when is not None:
                    captured[waits[origin.path].bind] = when
            previous = step
        self.check_record(unit, image, params, run, fetch)

    def check_record(self, unit: ir.Unit, image: Image, params: Params, run: List[Step], fetch: int) -> None:
        """The cycles between actions one after the other, and of each round of a forever loop."""
        timing = image.timing
        forever = {path for path, stmt in ir.walk(unit.proc.body) if isinstance(stmt, ir.Loop) and stmt.cond is None}
        last: Optional[Tuple[int, int]] = None
        heads: Dict[ir.Path, int] = {}
        for number, step in enumerate(run):
            tick, origin = step.tick, step.origin
            before = run[number - 1].origin if number else None
            if number and step.rank <= run[number - 1].rank:
                loop = loop_back(unit, image, before)
                if loop in forever:
                    span = timing.rounds[loop]
                    self.assertTrue(within(span, tick - heads[loop]), (loop, span, tick - heads[loop]))
                    heads[loop] = tick
            for loop in forever:
                if inside(loop, origin) and (before is None or not inside(loop, before)):
                    heads[loop] = tick
            if not record.acts(step.ins):
                continue
            when = seen(step, params, fetch)
            if when is None:
                break
            if last is not None:
                gap = timing.gaps[(origin.path, origin.role)]
                least, most = when[0] - last[1], when[1] - last[0]
                self.assertTrue(gap.lo <= most and (gap.hi is None or least <= gap.hi), (origin, gap, least, most))
            last = when

    def test_the_spans_hold_on_every_run(self):
        for case, params in enumerate(ANSWERS):
            rng = random.Random(SEED + case)
            programs = ptmc_generate.units(SEED + case, PROGRAMS, chip.TCM_WORDS_PER_CORE, params)
            for number, unit in enumerate(programs):
                with self.subTest(params=case, program=number):
                    unit = ptmc_generate.counted(unit, rng, 0.4, chip.TCM_WORDS_PER_CORE, params)
                    unit = ptmc_generate.timed(unit, rng, 0.4, params)
                    image = pipeline.build(unit, params=params)
                    result = k.run(image, LIMIT, entry(rng, image), params, **environment(rng, image))
                    self.check_run(unit, image, params, list(result.starts))

    def test_the_spans_hold_on_every_run_in_ram(self):
        rng = random.Random(SEED)
        programs = ptmc_generate.in_ram(SEED, RAM_PROGRAMS, shifts=0.3, known=0.4)
        for number, drawn in enumerate(programs):
            for psc in RAM_PSC:
                unit = ir.Unit(dataclasses.replace(drawn.proc, psc=psc), drawn.instance)
                image = pipeline.build(unit)
                for fetch in RAM_FETCH:
                    machine = Params(fetch_hclk=fetch)
                    with self.subTest(program=number, psc=psc, fetch_hclk=fetch):
                        result = k.run(image, LIMIT, entry(rng, image), machine, **environment(rng, image))
                        self.check_run(unit, image, machine, list(result.starts))

    def test_the_record_holds_on_every_run_of_the_corpus(self):
        rng = random.Random(SEED)
        for name, text in corpus():
            unit = frontend.translate(text, name)
            image = pipeline.build(unit)
            for machine in (Params(), RAM0) if image.ram else (Params(),):
                with self.subTest(program=name, fetch_hclk=machine.fetch_hclk):
                    script = environment(rng, image, CORPUS_LIMIT)
                    result = k.run(image, CORPUS_LIMIT, entry(rng, image), machine, **script)
                    self.check_run(unit, image, machine, list(result.starts))


if __name__ == "__main__":
    unittest.main()
