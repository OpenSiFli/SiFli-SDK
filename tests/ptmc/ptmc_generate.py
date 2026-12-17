# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Seeded, well-typed programs for timing and differential tests."""

from __future__ import annotations

import dataclasses
import os
import random
import sys
from typing import Callable
from typing import Iterator
from typing import List

import ptmc_kernel as k
import ptmc_sources

sys.path.insert(0, os.path.join(ptmc_sources.ROOT, "tools"))

from ptmc.diag import Loc  # noqa: E402
from ptmc.kernel import ir  # noqa: E402
from ptmc.kernel import place  # noqa: E402
from ptmc.kernel import registers  # noqa: E402
from ptmc.kernel import rules  # noqa: E402
from ptmc.kernel import typecheck  # noqa: E402
from ptmc import pipeline  # noqa: E402
from ptmc.diag import PtmcError  # noqa: E402
from ptmc.machine.chips import sf32lb57x as chip  # noqa: E402
from ptmc.machine.isa import Cond  # noqa: E402
from ptmc.machine.isa import Op  # noqa: E402
from ptmc.machine.isa import Reg  # noqa: E402
from ptmc.machine.params import Params  # noqa: E402

_OPS = (Op.XOR, Op.AND, Op.OR, Op.LSL, Op.LSR, Op.ADD)


class _Draw:
    """One unit: its parameters and registers are fixed by ``shifts``, its body is drawn.

    With ``ram``, a unit leaves X or Y, drawn, to the entry of a proc in RAM: one without shift
    channels does not bind it, one with them has only the input or only the output channel.
    """

    def __init__(self, rng: random.Random, shifts: bool, ram: bool = False) -> None:
        self.rng = rng
        self.shifts = shifts
        self.line = 10
        self.fresh = 0
        # A unit takes the words of `tx` either with emit() or with a SET, never both (E0504); the one
        # drawn first decides, and the other is drawn as the same kind of effect on `rx`.
        self.emits = False
        self.pops = False
        if shifts:
            # the shift channels own X and Y: the program keeps to A and B, and has no local binding
            self.params = (k.in_("d", 8, self.loc()), k.in_("p", 1, self.loc()), k.in_("r", 1, self.loc()),
                           k.out("q", 4, self.loc()), k.out("cs", 1, self.loc()), k.out("ck", 1, self.loc()),
                           k.shift_in("rx", rng.random() < 0.5, 32, rng.random() < 0.5, 0, self.loc()),
                           # pop_every a multiple of the 4 bits of q, the only group emitted (E0505)
                           k.shift_out("tx", rng.random() < 0.5, rng.choice((8, 32)), rng.random() < 0.5, 0,
                                       self.loc()),
                           k.event("e", self.loc()))
            self.bind = {"d": range(4, 12), "p": 13, "r": 2, "q": range(9, 13), "cs": 3, "ck": 14,
                         "e": rng.randrange(16)}
            self.channels = ("rx", "tx")
            if ram:
                self.channels = (rng.choice(self.channels),)
                self.params = tuple(param for param in self.params
                                    if not isinstance(param, (ir.ShiftIn, ir.ShiftOut)) or param.name in self.channels)
            self.regs = {"a": Reg.A, "b": Reg.B}
            self.local = None
        else:
            self.params = (k.in_("p", 1, self.loc()), k.in_("r", 1, self.loc()), k.out("cs", 1, self.loc()),
                           k.out("ck", 1, self.loc()), k.event("e", self.loc()))
            cs, ck = rng.sample(range(16), 2)
            self.bind = {"p": rng.randrange(16), "r": rng.randrange(16), "cs": cs, "ck": ck,
                         "e": rng.randrange(16)}
            self.channels = ()
            self.regs = {"x": Reg.X, "y": Reg.Y, "a": Reg.A}
            if ram:
                del self.regs[rng.choice(("x", "y"))]
            self.local = Reg.B

    def loc(self) -> Loc:
        self.line += 1
        return k.at(self.line, self.rng.randrange(1, 40))

    def name(self, prefix: str) -> str:
        self.fresh += 1
        return f"{prefix}{self.fresh}"

    # ---- predicates -----------------------------------------------------------

    def test(self) -> ir.Test:
        rng = self.rng
        kind = rng.randrange(4)
        if kind == 0:
            return k.level(rng.choice(("p", "r")), rng.randrange(2), self.loc())
        if kind == 1:
            return k.level(ir.EventRef("e"), rng.randrange(2), self.loc())
        lhs = rng.choice(sorted(self.regs))
        rhs = rng.choice(sorted(self.regs) + [k.ZERO])
        return k.compare(lhs, rng.choice(ir.COMPARISONS), rhs, self.loc())

    def signal(self) -> ir.Signal:
        rng = self.rng
        choices: List[Callable[[], ir.Signal]] = [
            lambda: ir.PinRef(rng.choice(("p", "r"))), lambda: ir.EventRef("e"),
            lambda: ir.Trigger(rng.randrange(1, 128)), lambda: ir.Pad(rng.randrange(80)),
        ]
        if self.shifts:
            choices += [lambda: ir.PinRef("d", rng.randrange(8)),
                        lambda: ir.FifoFlag(rng.choice(self.channels), rng.choice(list(ir.Flag)))]
        return rng.choice(choices)()

    # ---- statements -----------------------------------------------------------

    def tick(self) -> ir.Tick:
        rng = self.rng
        regs = sorted(self.regs)
        kinds = ["idle", "set", "events", "pin"]
        kinds += ["io", "io", "clear", "fifo"] if self.shifts else ["memory"]
        if "rx" not in self.channels and "clear" in kinds:
            kinds.remove("clear")
        kind = rng.choice(kinds)
        loc = self.loc()
        if kind == "idle":
            return k.tick(hold=rng.choice((0, 1, 100, 65535)), loc=loc)
        if kind == "set":
            op = rng.choice(_OPS)
            imm = rng.randrange(32) if op in (Op.LSL, Op.LSR) else rng.choice((0, 1, 0x8000, 0xFFFF))
            return k.tick(k.update(rng.choice(regs), rng.choice(regs + [k.ZERO]), op, imm, self.loc()), loc=loc)
        if kind == "events":
            return k.tick(k.set_events("e", loc=self.loc()), loc=loc)
        if kind == "clear":
            return k.tick(k.clear("rx", self.loc()), loc=loc)
        if kind == "fifo":
            push = rng.random() < 0.5 or self.emits
            if "tx" not in self.channels:
                push = True
            elif "rx" not in self.channels:
                if self.emits:
                    # the words of `tx` are taken by emit() (E0504)
                    return k.tick(loc=loc)
                push = False
            if push:
                return k.tick(k.update(ir.Fifo("rx"), rng.choice(regs), Op.ADD, 0, self.loc()), loc=loc)
            self.pops = True
            return k.tick(k.update(rng.choice(regs), ir.Fifo("tx"), Op.ADD, 0, self.loc()), loc=loc)
        if kind == "memory":
            wide = [name for name in ("x", "y") if name in self.regs]
            data, base = rng.choice(wide), rng.choice(wide + [None])
            offset = rng.randrange(-0x8000, 0x8000) if base else rng.randrange(0, 0x80000000, 4)
            if base is None and chip.is_ptm_addr(offset):
                offset = 0x20000000
            access = k.load if rng.random() < 0.5 else k.store
            return k.tick(access(data, offset, base, self.loc()), loc=loc)
        effects: List[ir.Effect] = []
        if kind == "io":
            shift = rng.choice((k.sample("d", "rx", self.loc()), k.emit("q", "tx", self.loc())))
            if isinstance(shift, ir.Emit) and self.pops:
                shift = k.sample("d", "rx", shift.loc)
            if "rx" not in self.channels:
                # the words of `tx` are taken by a SET (E0504)
                shift = None if self.pops else k.emit("q", "tx", shift.loc)
            elif "tx" not in self.channels:
                shift = k.sample("d", "rx", shift.loc)
            if shift is not None:
                self.emits = self.emits or isinstance(shift, ir.Emit)
                effects.append(shift)
        stalls = bool(effects) and self.blocks[effects[0].channel]
        acts = 0 if stalls else rng.randrange(0 if effects else 1, 3)
        for pin in rng.sample(("cs", "ck"), acts):
            act = rng.choice((k.high, k.low, k.toggle))
            effects.append(act(pin, 0, self.loc()))
        rng.shuffle(effects)
        return k.tick(*effects, hold=rng.choice((0, 0, 7, 63)), loc=loc)

    def zero_word(self, instants: List[str]) -> List[ir.Stmt]:
        rng = self.rng
        kind = rng.randrange(4)
        if kind == 0:
            instants.append(self.name("t"))
            return [k.let(instants[-1], self.loc())]
        if kind == 1 and instants:
            # its bound comes from the timing of the complete unit, see bounded()
            return [k.static_assert(rng.choice(instants), 0, ir.Relation.GE, self.loc())]
        if kind == 2 and self.local is not None:
            local = self.name("local")
            return [k.reg(local, self.local, loc=self.loc()), k.drop(local, self.loc())]
        return [k.idle(0, self.loc())]

    def block(self, depth: int, in_loop: bool, instants: List[str], length: int) -> ir.Block:
        """Statements control runs through: nothing follows one that does not complete."""
        rng = self.rng
        instants = list(instants)
        out: List[ir.Stmt] = []
        for _ in range(length):
            roll = rng.random()
            if roll < 0.30:
                out.append(self.tick())
            elif roll < 0.42:
                bind = self.name("t") if rng.random() < 0.3 else None
                out.append(k.wait(self.signal(), rng.randrange(2), rng.choice((0, 0, 9)), bind, self.loc()))
                if bind:
                    instants.append(bind)
            elif roll < 0.60:
                out += self.zero_word(instants)
            elif roll < 0.80 and depth:
                out.append(self.branch(depth, in_loop, instants))
            elif roll < 0.92 and depth:
                out.append(self.loop(depth, instants))
            elif in_loop:
                leave = k.brk if rng.random() < 0.5 else k.cont
                if rng.random() < 0.7:
                    arm = [leave(self.loc())]
                    if rng.random() < 0.3:
                        arm = self.zero_word(instants[:]) + arm
                    cond = self.test()
                    orelse = [k.idle(0, self.loc())] if rng.random() < 0.2 else []
                    out.append(k.if_(cond, arm, orelse, self.loc()))
                else:
                    out.append(leave(self.loc()))
            if out and not rules.completes(out[-1]):
                break
        return tuple(out)

    def branch(self, depth: int, in_loop: bool, instants: List[str]) -> ir.If:
        rng = self.rng
        then = self.block(depth - 1, in_loop, instants, rng.randrange(0, 4))
        orelse = self.block(depth - 1, in_loop, instants, rng.randrange(0, 3)) if rng.random() < 0.6 else ()
        return k.if_(self.test(), then, orelse, self.loc())

    def loop(self, depth: int, instants: List[str]) -> ir.Loop:
        rng = self.rng
        body = self.block(depth - 1, True, instants, rng.randrange(0, 5))
        loop = k.loop(*body, while_=self.test() if rng.random() < 0.5 else None, loc=self.loc())
        if loop.cond is not None and not rules.condition_reached(loop):
            loop = ir.Loop(loop.body, None, loop.loc)
        return loop

    @property
    def blocks(self):
        return {param.name: param.block for param in self.params if isinstance(param, (ir.ShiftIn, ir.ShiftOut))}

    def unit(self) -> ir.Unit:
        rng = self.rng
        wraps = rng.random() < 0.35
        decls = [k.reg(name, place, pub=wraps or rng.random() < 0.3, loc=self.loc())
                 for name, place in sorted(self.regs.items())]
        # every binding that is not exported is written before anything reads it
        first = [k.tick(k.assign(decl.name, rng.randrange(0x10000), self.loc()), loc=self.loc())
                 for decl in decls if not decl.pub]
        if wraps:
            # a candidate for the loop that wraps, with zero word statements around it at times
            before = self.zero_word([]) if rng.random() < 0.5 else []
            body = before + [k.loop(*self.block(2, True, [], rng.randrange(1, 6)), loc=self.loc())]
        else:
            body = first + list(self.block(3, False, [], rng.randrange(1, 7)))
        if rules.falls(tuple(body)) and rules.words(tuple(body)) == 0:
            body.append(self.tick())
        made = k.proc(*decls, *body, params=self.params, name="p", psc=rng.choice((0, 0, 255)), loc=self.loc(),
                      end=self.loc())
        return ir.Unit(made, k.instance(made, self.bind, core=rng.choice((None, 0, 3)), loc=self.loc()))


def bounded(unit: ir.Unit, rng: random.Random, params: Params) -> ir.Unit:
    """``unit`` with a bound that holds for every time assertion, a tight one more often than not."""
    before = typecheck.check(unit, params).before

    def bound(path: ir.Path, stmt: ir.StaticAssert) -> ir.StaticAssert:
        span = dict(before[path])[stmt.since]
        choices = [(ir.Relation.GE, span.lo), (ir.Relation.GE, rng.randrange(span.lo + 1))]
        if span.hi is not None:
            choices += [(ir.Relation.LE, span.hi), (ir.Relation.LE, span.hi + rng.randrange(3))]
        if span.lo == span.hi:
            choices += [(ir.Relation.EQ, span.lo)] * 2
        relation, cycles = rng.choice(choices)
        return ir.StaticAssert(stmt.since, relation, cycles, stmt.loc)

    def block(stmts: ir.Block, path: ir.Path) -> ir.Block:
        out: List[ir.Stmt] = []
        for index, stmt in enumerate(stmts):
            here = path + (index,)
            if isinstance(stmt, ir.StaticAssert):
                stmt = bound(here, stmt)
            elif isinstance(stmt, ir.If):
                stmt = ir.If(stmt.cond, block(stmt.then, here + (0,)), block(stmt.orelse, here + (1,)), stmt.loc)
            elif isinstance(stmt, ir.Loop):
                stmt = dataclasses.replace(stmt, body=block(stmt.body, here + (0,)))
            out.append(stmt)
        return tuple(out)

    return k.with_body(unit, block(unit.proc.body, ()))


def units(seed: int, count: int, window: int, params: Params = Params()) -> Iterator[ir.Unit]:
    """``count`` units of at most ``window`` words each, whose time assertions hold under ``params``."""
    rng = random.Random(seed)
    made = 0
    while made < count:
        unit = _Draw(rng, shifts=rng.random() < 0.6).unit()
        words = rules.shape(unit.proc).words
        if words <= window:
            made += 1
            if words > place.TCM_WINDOW:
                # laid out against a window larger than the TCM of a core
                unit = ir.Unit(dataclasses.replace(unit.proc, place="tcm"), unit.instance)
            yield bounded(unit, rng, params)


def in_ram(seed: int, count: int, params: Params = Params(), shifts: float = 0.0,
           known: float = 0.0) -> Iterator[ir.Unit]:
    """``count`` units written ``in ram``, each with the entry register X or Y that the build accepts.

    A unit gets captures and time assertions (:func:`timed`), bound as it would run in the TCM: the
    steps of an assertion ``==`` or ``<=`` stay there, and a step in RAM takes no fewer cycles than in
    the TCM, so the bounds hold in RAM as well.  It is tried with X, then Y, as its entry register, and
    kept with the first that :func:`ptmc.pipeline.build` accepts; a unit whose fragments are refused
    (E0401, E0403) is drawn again.

    :param shifts: the share of the units drawn with a shift channel, the input or the output one
    :param known: the share of the loops of a unit without shift channels made loops of known rounds
        (:func:`counted`)
    """
    rng = random.Random(seed)
    made = 0
    while made < count:
        drawn = _Draw(rng, shifts=bool(shifts) and rng.random() < shifts, ram=True).unit()
        drawn = ir.Unit(dataclasses.replace(drawn.proc, place="tcm"), drawn.instance)
        if known:
            drawn = counted(drawn, rng, known, 4 * place.TCM_WINDOW, params)
        try:
            drawn = timed(drawn, rng, 0.6, params)
        except PtmcError:
            continue
        for entry in (Reg.X, Reg.Y):
            unit = ir.Unit(dataclasses.replace(drawn.proc, place="ram", entry=entry), drawn.instance)
            try:
                pipeline.build(unit, params=params)
            except PtmcError:
                continue
            made += 1
            yield unit
            break


def counted(unit: ir.Unit, rng: random.Random, share: float, window: int, params: Params) -> ir.Unit:
    """``unit`` with ``share`` of its loops made the loop of ``repeat k``, as the expansion writes it.

    A counter in B is loaded with ``k - 1`` before the loop and tested with a decrement at its end,
    and the loop records ``k`` rounds: the rounds the counter gives unless a ``break`` leaves it.  B
    is the register a unit without shift channels keeps for its bindings that come and go, and those
    are left out of a loop made so.  No such loop is inside another.  A unit with shift channels, or
    whose result would not be well typed or not fit ``window`` words, comes back as it is.
    """
    if any(isinstance(param, (ir.ShiftIn, ir.ShiftOut)) for param in unit.proc.params) or any(
            isinstance(stmt, ir.RegDecl) and stmt.place is Reg.B for stmt in unit.proc.body):
        return unit
    counter = [0]

    def plain(stmts: ir.Block) -> ir.Block:
        """``stmts`` without the bindings in B."""
        local = {stmt.name for _path, stmt in ir.walk(stmts) if isinstance(stmt, ir.RegDecl) and stmt.place is Reg.B}
        out: List[ir.Stmt] = []
        for stmt in stmts:
            if isinstance(stmt, (ir.RegDecl, ir.Drop)) and stmt.name in local:
                continue
            if isinstance(stmt, ir.If):
                stmt = ir.If(stmt.cond, plain(stmt.then), plain(stmt.orelse), stmt.loc)
            elif isinstance(stmt, ir.Loop):
                stmt = dataclasses.replace(stmt, body=plain(stmt.body))
            out.append(stmt)
        return tuple(out)

    def block(stmts: ir.Block) -> ir.Block:
        out: List[ir.Stmt] = []
        for stmt in stmts:
            if isinstance(stmt, ir.If):
                out.append(ir.If(stmt.cond, block(stmt.then), block(stmt.orelse), stmt.loc))
                continue
            if not isinstance(stmt, ir.Loop):
                out.append(stmt)
                continue
            body = plain(stmt.body)
            made = ir.Loop(body, k.compare("cnt", Cond.NEQDEC, k.ZERO, stmt.loc), stmt.loc, 1)
            if rng.random() >= share or not rules.condition_reached(made):
                out.append(dataclasses.replace(stmt, body=block(stmt.body)))
                continue
            counter[0] += 1
            name = f"cnt{counter[0]}"
            rounds = rng.choice((1, 2, 3, 5))
            out += [k.reg(name, Reg.B, loc=stmt.loc), k.tick(k.assign(name, rounds - 1, stmt.loc), loc=stmt.loc),
                    ir.Loop(body, k.compare(name, Cond.NEQDEC, k.ZERO, stmt.loc), stmt.loc, rounds),
                    k.drop(name, stmt.loc)]
        return tuple(out)

    made = k.with_body(unit, block(unit.proc.body))
    try:
        pipeline.build(made, window, params)
    except PtmcError:
        return unit
    return made


# ---- zero word statements -----------------------------------------------------


def timed(unit: ir.Unit, rng: random.Random, share: float, params: Params) -> ir.Unit:
    """``unit`` with captures and time assertions added at ``share`` of the places control can reach.

    The places are those of :func:`padded`.  An assertion is on an instant in
    scope at its place and gets a bound that holds under ``params``.
    """
    counter = [0]

    def block(stmts: ir.Block, instants: List[str]) -> ir.Block:
        instants = list(instants)
        out: List[ir.Stmt] = []

        def some() -> None:
            if rng.random() >= share:
                return
            if instants and rng.random() < 0.6:
                out.append(k.static_assert(rng.choice(instants), 0, ir.Relation.GE))
                return
            counter[0] += 1
            instants.append(f"time{counter[0]}")
            out.append(k.let(instants[-1]))

        for stmt in stmts:
            some()
            if isinstance(stmt, ir.If):
                stmt = ir.If(stmt.cond, block(stmt.then, instants), block(stmt.orelse, instants), stmt.loc)
            elif isinstance(stmt, ir.Loop):
                stmt = dataclasses.replace(stmt, body=block(stmt.body, instants))
            out.append(stmt)
            name = stmt.name if isinstance(stmt, ir.LetNow) else stmt.bind if isinstance(stmt, ir.Wait) else None
            if name is not None:
                instants.append(name)
        if rules.falls(stmts):
            some()
        return tuple(out)

    return bounded(k.with_body(unit, block(unit.proc.body, [])), rng, params)


def padded(unit: ir.Unit, rng: random.Random, share: float) -> ir.Unit:
    """``unit`` with zero word statements added at ``share`` of the places control can reach.

    A place is in front of a statement control reaches, or at the end of a
    block whose end it reaches; the arms of every ``if`` and the bodies of
    every loop are blocks like the body of the proc.  A binding added and
    dropped at once takes a register that no binding and no channel of the
    unit uses.
    """
    counter = [0]
    taken = [stmt.place for _path, stmt in ir.walk(unit.proc.body) if isinstance(stmt, ir.RegDecl)]
    taken += [Reg.Y if isinstance(param, ir.ShiftIn) else Reg.X for param in unit.proc.params
              if isinstance(param, (ir.ShiftIn, ir.ShiftOut))]
    free = [place for place in (Reg.A, Reg.B, Reg.X, Reg.Y)
            if not any(registers.overlap(place, other) for other in taken)]

    def some() -> List[ir.Stmt]:
        if rng.random() >= share:
            return []
        counter[0] += 1
        fresh = f"pad{counter[0]}"
        kind = rng.randrange(4)
        if kind == 0:
            return [k.let(fresh)]
        if kind == 1:
            return [k.let(fresh), k.static_assert(fresh, 0, ir.Relation.GE)]
        if kind == 2 and free:
            return [k.reg(fresh, free[0]), k.drop(fresh)]
        return [k.idle(0)]

    def block(stmts: ir.Block) -> ir.Block:
        out: List[ir.Stmt] = []
        for stmt in stmts:
            out += some()
            if isinstance(stmt, ir.If):
                stmt = ir.If(stmt.cond, block(stmt.then), block(stmt.orelse), stmt.loc)
            elif isinstance(stmt, ir.Loop):
                stmt = dataclasses.replace(stmt, body=block(stmt.body))
            out.append(stmt)
        if rules.falls(stmts):
            out += some()
        return tuple(out)

    return k.with_body(unit, block(unit.proc.body))
