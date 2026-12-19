# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Kernel IR as the tests write it.

One function per construct of the kernel language, with the argument a test
does not care about left out: a node sits at :data:`HERE` unless a test gives
it a position, a register operand is written as the name of its ``reg``
binding, and :func:`unit` binds every parameter a test does not bind itself.

:func:`run` gives what the compiler made of a unit to the instruction level
interpreter of the machine model.
"""

from __future__ import annotations

import dataclasses
import os
import sys
from typing import Dict
from typing import Iterable
from typing import Optional
from typing import Sequence
from typing import Union

import ptmc_sources

sys.path.insert(0, os.path.join(ptmc_sources.ROOT, "tools"))

from ptmc.diag import CallSite  # noqa: E402
from ptmc.diag import Loc  # noqa: E402
from ptmc.backend.layout import Image  # noqa: E402
from ptmc.kernel import ir  # noqa: E402
from ptmc.machine import interp  # noqa: E402
from ptmc.machine.env import RunResult  # noqa: E402
from ptmc.machine.env import ScriptedEnv  # noqa: E402
from ptmc.machine.isa import Cond  # noqa: E402
from ptmc.machine.isa import Op  # noqa: E402
from ptmc.machine.isa import OutAct  # noqa: E402
from ptmc.machine.isa import Reg  # noqa: E402
from ptmc.machine.params import Params  # noqa: E402
from ptmc.machine.state import EntryState  # noqa: E402
from ptmc.verify import dynamic  # noqa: E402

FILE = "test.ptm"


def at(line: int, col: int = 1, *calls: CallSite, file: str = FILE) -> Loc:
    return Loc(file, line, col, tuple(calls))


#: Position of a node whose position a test does not look at.
HERE = at(1)
#: Closing brace of a proc built by :func:`proc`.
END = at(999)

ZERO = ir.Const.ZERO
ALL1 = ir.Const.ALL1

Operand = Union[str, ir.Fifo, ir.Const]


def _operand(operand: Operand) -> ir.RegOperand:
    return ir.Named(operand) if isinstance(operand, str) else operand


# ---- effects ------------------------------------------------------------------


def update(dst: Operand, src: Operand, op: Op, imm: int, loc: Loc = HERE) -> ir.RegUpdate:
    """``dst := src op imm``."""
    return ir.RegUpdate(_operand(dst), _operand(src), op, imm, loc)


def assign(dst: Operand, value: int, loc: Loc = HERE) -> ir.RegUpdate:
    """``dst = value``, which the machine does as ``dst := ZERO + value``."""
    return update(dst, ZERO, Op.ADD, value, loc)


def add(dst: str, imm: int, loc: Loc = HERE) -> ir.RegUpdate:
    """``dst += imm``."""
    return update(dst, dst, Op.ADD, imm, loc)


def clear(channel: str = "rx", loc: Loc = HERE) -> ir.Clear:
    return ir.Clear(channel, loc)


def set_events(*events: str, loc: Loc = HERE) -> ir.SetEvents:
    return ir.SetEvents(tuple(events), loc)


def sample(group: str = "d", channel: str = "rx", loc: Loc = HERE) -> ir.Sample:
    return ir.Sample(channel, group, loc)


def emit(group: str = "q", channel: str = "tx", loc: Loc = HERE) -> ir.Emit:
    return ir.Emit(channel, group, loc)


def high(param: str, index: int = 0, loc: Loc = HERE) -> ir.PinAct:
    return ir.PinAct(ir.PinRef(param, index), OutAct.H, loc)


def low(param: str, index: int = 0, loc: Loc = HERE) -> ir.PinAct:
    return ir.PinAct(ir.PinRef(param, index), OutAct.L, loc)


def toggle(param: str, index: int = 0, loc: Loc = HERE) -> ir.PinAct:
    return ir.PinAct(ir.PinRef(param, index), OutAct.R, loc)


def load(dst: str, offset: int, base: Optional[str] = None, loc: Loc = HERE) -> ir.Load:
    return ir.Load(ir.Named(dst), None if base is None else ir.Named(base), offset, loc)


def store(src: str, offset: int, base: Optional[str] = None, loc: Loc = HERE) -> ir.Store:
    return ir.Store(ir.Named(src), None if base is None else ir.Named(base), offset, loc)


# ---- predicates ---------------------------------------------------------------


def _signal(signal: Union[str, ir.Signal]) -> ir.Signal:
    return ir.PinRef(signal) if isinstance(signal, str) else signal


def level(signal: Union[str, ir.PinRef, ir.EventRef], value: int, loc: Loc = HERE) -> ir.LevelIs:
    """Testable ``signal == value``; a name is pin 0 of that parameter."""
    return ir.LevelIs(_signal(signal), value, loc)


def compare(lhs: str, cond: Cond, rhs: Union[str, ir.Const] = ZERO, loc: Loc = HERE) -> ir.Compare:
    return ir.Compare(ir.Named(lhs), cond, _operand(rhs), loc)


# ---- statements ---------------------------------------------------------------


def tick(*effects: ir.Effect, hold: int = 0, loc: Loc = HERE) -> ir.Tick:
    return ir.Tick(tuple(effects), hold, loc)


def idle(cycles: int, loc: Loc = HERE) -> ir.Stmt:
    return ir.idle(cycles, loc)


def wait(signal: Union[str, ir.Signal], value: int, hold: int = 0, bind: Optional[str] = None,
         loc: Loc = HERE) -> ir.Wait:
    """``wait signal == value hold``; a name is pin 0 of that parameter."""
    return ir.Wait(ir.Until(_signal(signal), value, loc), hold, loc, bind)


def if_(cond: ir.Test, then: Sequence[ir.Stmt] = (), orelse: Sequence[ir.Stmt] = (), loc: Loc = HERE) -> ir.If:
    return ir.If(cond, tuple(then), tuple(orelse), loc)


def loop(*body: ir.Stmt, while_: Optional[ir.Test] = None, loc: Loc = HERE) -> ir.Loop:
    """``loop { body }``, or ``loop { body } while while_`` when ``while_`` is given."""
    return ir.Loop(tuple(body), while_, loc)


def brk(loc: Loc = HERE) -> ir.Break:
    return ir.Break(loc)


def cont(loc: Loc = HERE) -> ir.Continue:
    return ir.Continue(loc)


def let(name: str, loc: Loc = HERE) -> ir.LetNow:
    return ir.LetNow(name, loc)


def drop(name: str, loc: Loc = HERE) -> ir.Drop:
    return ir.Drop(name, loc)


def static_assert(since: str, cycles: int, relation: ir.Relation = ir.Relation.EQ, loc: Loc = HERE) -> ir.StaticAssert:
    return ir.StaticAssert(since, relation, cycles, loc)


def reg(name: str, place: Reg, pub: bool = False, loc: Loc = HERE) -> ir.RegDecl:
    return ir.RegDecl(name, place, pub, loc)


# ---- parameters, procs and units ----------------------------------------------


def in_(name: str, width: int = 1, loc: Loc = HERE) -> ir.In:
    return ir.In(name, width, loc)


def out(name: str, width: int = 1, loc: Loc = HERE) -> ir.Out:
    return ir.Out(name, width, loc)


def shift_in(name: str = "rx", right: bool = True, push_every: int = 32, block: bool = False, extra_shift: int = 0,
             loc: Loc = HERE) -> ir.ShiftIn:
    return ir.ShiftIn(name, right, push_every, block, extra_shift, loc)


def shift_out(name: str = "tx", right: bool = True, pop_every: int = 32, block: bool = False, extra_shift: int = 0,
              loc: Loc = HERE) -> ir.ShiftOut:
    return ir.ShiftOut(name, right, pop_every, block, extra_shift, loc)


def event(name: str, loc: Loc = HERE) -> ir.Event:
    return ir.Event(name, loc)


def proc(*body: ir.Stmt, params: Sequence[ir.Param] = (), name: str = "p", psc: int = 0, loc: Loc = HERE,
         end: Loc = END, place: Optional[str] = None, entry: Optional[Reg] = None) -> ir.Proc:
    return ir.Proc(name, tuple(params), tuple(body), loc, end, psc, place, entry)


Binding = Union[int, Iterable[int]]


def instance(of: ir.Proc, bind: Optional[Dict[str, Binding]] = None, core: Optional[int] = 0, name: str = "i",
             loc: Loc = HERE) -> ir.Instance:
    """An instance of ``of``.

    ``bind`` gives a pin parameter its channels and an event parameter its
    number.  A parameter it leaves out gets the lowest numbers no parameter
    before it took: inputs and outputs count channels apart, as they are two
    directions of the same sixteen, and events count from 0.
    """
    bind = dict(bind or {})
    pins = []
    events = []
    free = {ir.In: 0, ir.Out: 0, ir.Event: 0}
    for param in of.params:
        if isinstance(param, (ir.In, ir.Out)):
            given = bind.pop(param.name, None)
            if given is None:
                given = range(free[type(param)], free[type(param)] + param.width)
            channels = (given,) if isinstance(given, int) else tuple(given)
            free[type(param)] = max([free[type(param)]] + [channel + 1 for channel in channels])
            pins.append((param.name, channels))
        elif isinstance(param, ir.Event):
            number = bind.pop(param.name, free[ir.Event])
            free[ir.Event] = max(free[ir.Event], number + 1)
            events.append((param.name, number))
    if bind:
        raise ValueError(f"{sorted(bind)} are no pin or event parameters of `{of.name}`")
    return ir.Instance(name, of.name, tuple(pins), tuple(events), core, loc)


def unit(*body: ir.Stmt, params: Sequence[ir.Param] = (), bind: Optional[Dict[str, Binding]] = None,
         core: Optional[int] = 0, psc: int = 0, name: str = "p", place: Optional[str] = None,
         entry: Optional[Reg] = None) -> ir.Unit:
    """A proc with ``body`` and an instance of it, see :func:`instance`."""
    made = proc(*body, params=params, name=name, psc=psc, place=place, entry=entry)
    return ir.Unit(made, instance(made, bind, core))


def with_body(of: ir.Unit, body: Sequence[ir.Stmt]) -> ir.Unit:
    """``of`` with another body."""
    made = dataclasses.replace(of.proc, body=tuple(body))
    return ir.Unit(made, of.instance)


def hex_words(image: Image) -> str:
    """Instruction words in listing order."""
    return " ".join(f"{word:08X}" for word in image.words)


def run(image: Image, limit: int = 64, entry: EntryState = EntryState(), params: Params = Params(),
        **script) -> RunResult:
    """Run the words of ``image`` with its configuration; ``script`` goes to :class:`ScriptedEnv`.

    The trace records the exported registers of the image, in their order.  The buffer of a program in
    RAM is at ``ptmc.verify.dynamic.RAM_BASE``, its address filled into the TCM as the load does, so a
    start in the buffer is a byte address from there.
    """
    config = image.config
    words = dynamic.patched(image, dynamic.RAM_BASE) if image.ram else image.words
    return interp.run(words, config.ccr_value, config.icr_value, config.ocr_value, entry,
                      ScriptedEnv(**script), limit, params, core=image.core or 0,
                      pub=[place for _name, place in image.pub], ram=image.ram, ram_base=dynamic.RAM_BASE)
