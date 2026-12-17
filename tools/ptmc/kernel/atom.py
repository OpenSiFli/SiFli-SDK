# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""A tick, a wait and a test as the one instruction each of them is.

A ``tick`` is exactly one instruction.  :func:`kind` says which one its
effects make, and :func:`step_of` gives the tick as the atomic step of
:mod:`ptmc.machine.step` that instruction performs:

======================================== ======================= ==========
effects                                  instruction             hold up to
======================================== ======================= ==========
none                                     WAIT of source 0 (NOP)  65535
one register update                      SET                     0
at most one shift and two pin actions    IO                      63
one memory access                        LDM / STM / LDR / STR   0
======================================== ======================= ==========

Effects that are not one row of the table, a hold beyond the delay field of
the instruction, an operand its fields cannot hold and an operation the
machine model gives no meaning are errors.  Nothing is split over two
instructions and no operand is cut to its field.

:func:`wait_of` and :func:`test_of` do the same for the predicate of a WAIT
and of a JMP.

The steps and signals returned are on resolved operands: machine registers
and physical channels, as the ``reg`` bindings of the proc and the bindings
of the instance give them (:class:`Scope`).  The numbers a core gives its
inputs and outputs, which depend on ``IBASE`` / ``OBASE``, do not appear:
they belong to the instruction words, not to what the program does.
"""

from __future__ import annotations

import enum
from dataclasses import dataclass
from typing import Dict
from typing import List
from typing import Optional
from typing import Tuple
from typing import Union

from ..diag import Diagnostic
from ..diag import Note
from ..diag import PtmcError
from ..diag import error
from ..machine import isa
from ..machine import step
from ..machine.isa import Op
from ..machine.isa import Reg
from . import ir


@dataclass(frozen=True)
class Scope:
    """What the names of a unit stand for."""

    params: Dict[str, ir.Param]
    #: ``reg`` binding -> its register.
    regs: Dict[str, Reg]
    #: :class:`~ptmc.kernel.ir.In` / :class:`~ptmc.kernel.ir.Out` parameter -> its channels, pin 0 first.
    pins: Dict[str, Tuple[int, ...]]
    #: :class:`~ptmc.kernel.ir.Event` parameter -> its event number.
    events: Dict[str, int]


def scope(unit: ir.Unit) -> Scope:
    """The names of a unit that passed :func:`ptmc.kernel.validate.check`."""
    regs = {stmt.name: stmt.place for _path, stmt in ir.walk(unit.proc.body) if isinstance(stmt, ir.RegDecl)}
    return Scope({param.name: param for param in unit.proc.params}, regs,
                 dict(unit.instance.pins), dict(unit.instance.events))


class Kind(enum.Enum):
    """The instruction a tick is."""

    NOP = "WAIT"
    SET = "SET"
    IO = "IO"
    MEM = "LDM / STM / LDR / STR"


_DELAY = {fmt.cls: (1 << field.width) - 1 for fmt in isa.FORMATS for field in fmt.fields if field.name == "dly"}

#: Longest hold of a tick of each kind: what the delay field of its instruction holds.
HOLD_LIMIT: Dict[Kind, int] = {Kind.NOP: _DELAY[isa.Wait], Kind.SET: 0, Kind.IO: _DELAY[isa.Io], Kind.MEM: 0}
#: Longest hold of a wait.
WAIT_HOLD_LIMIT = _DELAY[isa.Wait]

#: SET operations allowed in an update.  ACCUM adds the source to the destination.
_OPS = (Op.NOP, Op.XOR, Op.AND, Op.OR, Op.LSL, Op.LSR, Op.ADD, Op.ACCUM, Op.REV32, Op.REV16, Op.REV8)
_HALVES = {(Reg.X, True): Reg.XH, (Reg.X, False): Reg.XL, (Reg.Y, True): Reg.YH, (Reg.Y, False): Reg.YL}

_SPLIT = "write two ticks: the compiler does not split one, the effects would no longer share a cycle"


def kind(tick: ir.Tick) -> Kind:
    """Which instruction the effects of ``tick`` make.

    :raises PtmcError: they do not fit one instruction.
    """
    updates = [effect for effect in tick.effects if isinstance(effect, (ir.RegUpdate, ir.Clear, ir.SetEvents))]
    shifts = [effect for effect in tick.effects if isinstance(effect, (ir.Sample, ir.Emit))]
    pins = [effect for effect in tick.effects if isinstance(effect, ir.PinAct)]
    accesses = [effect for effect in tick.effects if isinstance(effect, (ir.Load, ir.Store))]
    classes = [(Kind.SET, updates), (Kind.IO, shifts + pins), (Kind.MEM, accesses)]
    used = [(name, effects) for name, effects in classes if effects]
    if not used:
        return Kind.NOP

    def too_many(message: str, effects: List[ir.Effect]) -> PtmcError:
        return error("E0201", message, tick.loc, notes=[Note("in this tick", effect.loc) for effect in effects],
                     hint=_SPLIT)

    if len(used) > 1:
        raise too_many("a tick is one instruction, and a register update (SET), a shift or pin action (IO) and a "
                       "memory access are instructions of their own", [effects[0] for _name, effects in used])
    if len(updates) > 1:
        raise too_many("a tick is one instruction, and SET updates one register", updates)
    if len(accesses) > 1:
        raise too_many("a tick is one instruction, and an instruction makes one memory access", accesses)
    if len(shifts) > 1:
        raise too_many("a tick is one instruction, and IO shifts once", shifts)
    if len(pins) > 2:
        raise too_many("a tick is one instruction, and IO has two single output fields", pins)
    return used[0][0]


def _check_hold(tick: ir.Tick, what: Kind) -> None:
    limit = HOLD_LIMIT[what]
    if tick.hold <= limit:
        return
    if what is Kind.NOP:
        raise error("E0202", f"an idle of {tick.hold + 1} cycles does not fit one WAIT: its delay field holds "
                    f"{limit}, which is `idle {limit + 1}`", tick.loc,
                    hint="use a loop for a longer delay, or one `idle` after another")
    if limit == 0:
        raise error("E0202", f"this tick cannot hold {tick.hold} cycles: {what.value} has no delay field", tick.loc,
                    hint=f"write `idle {tick.hold}` after it")
    raise error("E0202", f"a hold of {tick.hold} cycles does not fit the delay field of {what.value}, which holds "
                f"{limit}", tick.loc, hint=f"hold {limit} and write `idle {tick.hold - limit}` after it")


def _reg(operand: ir.RegOperand, names: Scope) -> Reg:
    if isinstance(operand, ir.Named):
        return names.regs[operand.name]
    if isinstance(operand, ir.Half):
        return _HALVES[names.regs[operand.name], operand.high]
    if isinstance(operand, ir.Fifo):
        return Reg.FIFO
    return Reg.ZERO if operand is ir.Const.ZERO else Reg.ALL1


def _update(effect: Union[ir.RegUpdate, ir.Clear, ir.SetEvents], names: Scope) -> step.RegUpdate:
    if isinstance(effect, ir.Clear):
        return step.RegUpdate(Reg.Y, Reg.ZERO, Op.ADD, 0)
    if isinstance(effect, ir.SetEvents):
        mask = 0
        for event in effect.events:
            mask |= 1 << names.events[event]
        return step.RegUpdate(Reg.EVTS, Reg.ZERO, Op.OR, mask)
    if effect.op not in _OPS:
        raise error("E0204", f"SET with the operation {effect.op.name} is not part of the language", effect.loc)
    if effect.op is Op.ACCUM and isinstance(effect.dst, ir.Fifo):
        raise error("E0204", "ACCUM into the IFIFO, which holds no value to add to, is not documented (P10)",
                    effect.loc)
    if effect.src is ir.Const.ALL1:
        raise error("E0204", "the value ALL1 has as the source of a SET is not documented (U1)", effect.loc)
    if isinstance(effect.dst, ir.Fifo) and isinstance(effect.src, ir.Fifo):
        raise error("E0204", "a SET that pops the OFIFO and pushes to the IFIFO is not documented (U1)",
                    effect.loc, hint="pop into a register in one tick and push it in the next")
    if effect.op in (Op.LSL, Op.LSR) and effect.imm >= 32:
        raise error("E0204", f"a shift by {effect.imm} bits is not documented (U2)", effect.loc)
    if not 0 <= effect.imm <= 0xFFFF:
        raise error("E0203", f"the immediate {effect.imm:#x} does not fit the 16 bits of SET", effect.loc,
                    hint=_wide_load(effect, names))
    return step.RegUpdate(_reg(effect.dst, names), _reg(effect.src, names), effect.op, effect.imm)


def _wide_load(effect: ir.RegUpdate, names: Scope) -> Optional[str]:
    """How to load the value of ``dst := ZERO + imm`` that does not fit 16 bits; None for any other update.

    The first step writes the whole register: steps that load its two halves
    are refused at the first read of the whole register (E0607).
    """
    if effect.op is not Op.ADD or effect.src is not ir.Const.ZERO or not 0 <= effect.imm <= 0xFFFFFFFF:
        return None
    if isinstance(effect.dst, ir.Named) and names.regs[effect.dst.name] in (Reg.X, Reg.Y):
        name, before = effect.dst.name, "load it in steps"
    elif isinstance(effect.dst, ir.Named):
        name, before = "w", f"`{effect.dst.name}` holds 16 bits; load the value into a `u32` binding `w` in steps"
    else:
        return None
    steps = [f"{name} = {effect.imm >> 16:#x}", f"{name} <<= 16"]
    if effect.imm & 0xFFFF:
        steps.append(f"{name} |= {effect.imm & 0xFFFF:#x}")
    return f"{before}: `{'; '.join(steps)}`"


def _access(effect: Union[ir.Load, ir.Store], names: Scope) -> Union[step.Load, step.Store]:
    reg = names.regs[(effect.dst if isinstance(effect, ir.Load) else effect.src).name]
    if effect.base is None:
        if reg not in (Reg.X, Reg.Y):
            raise error("E0203", f"LDM and STM move X or Y, and this binding sits in {reg.name}", effect.loc)
        if not 0 <= effect.offset < 0x80000000 or effect.offset % 4:
            raise error(
                "E0203", f"the address {effect.offset:#x} is not a multiple of 4 below 0x80000000: LDM and STM "
                "hold a 29 bit word address", effect.loc,
                notes=[Note(f"the instruction macro would cut it to {effect.offset & 0x7FFFFFFC:#x} without a word")])
        base = None
    else:
        base = names.regs[effect.base.name]
        if base not in (Reg.X, Reg.Y):
            raise error("E0203", f"the base of LDR and STR is X or Y, and this binding sits in {base.name}",
                        effect.loc)
        if reg not in (Reg.X, Reg.Y):
            raise error("E0204", f"what LDR and STR move for the 16 bit register {reg.name} is not documented (U1)",
                        effect.loc)
        if not -0x8000 <= effect.offset <= 0x7FFF:
            raise error("E0203", f"the offset {effect.offset} does not fit the signed 16 bits of LDR and STR",
                        effect.loc)
    if isinstance(effect, ir.Load):
        return step.Load(reg, base, effect.offset)
    return step.Store(reg, base, effect.offset)


def step_of(tick: ir.Tick, names: Scope) -> Optional[step.Step]:
    """The atomic step ``tick`` performs before it holds; None for the empty tick, which does nothing.

    :raises PtmcError: the tick is not one instruction of the machine model.
    """
    what = kind(tick)
    _check_hold(tick, what)
    if what is Kind.NOP:
        return None
    if what is Kind.SET:
        return _update(tick.effects[0], names)
    if what is Kind.MEM:
        return _access(tick.effects[0], names)
    shift: Optional[Union[step.ShiftIn, step.ShiftOut]] = None
    acts = []
    for effect in tick.effects:
        if isinstance(effect, ir.Sample):
            shift = step.ShiftIn(names.pins[effect.group])
        elif isinstance(effect, ir.Emit):
            shift = step.ShiftOut(names.pins[effect.group])
        else:
            acts.append(step.PinAct(names.pins[effect.pin.param][effect.pin.index], effect.act))
    return step.IoStep(shift, tuple(acts))


def _signal(signal: ir.Signal, names: Scope) -> step.Signal:
    if isinstance(signal, ir.PinRef):
        return step.Pin(names.pins[signal.param][signal.index])
    if isinstance(signal, ir.EventRef):
        return step.Event(names.events[signal.param])
    if isinstance(signal, ir.Trigger):
        return step.Trigger(signal.source)
    if isinstance(signal, ir.Pad):
        return step.Pad(signal.pad)
    side = "I" if isinstance(names.params[signal.channel], ir.ShiftIn) else "O"
    return step.FifoFlag[side + signal.flag.name]


def wait_of(wait: ir.Wait, names: Scope) -> Tuple[step.Signal, int]:
    """The signal and the level ``wait`` waits for.

    :raises PtmcError: the hold does not fit the delay field of WAIT.
    """
    if wait.hold > WAIT_HOLD_LIMIT:
        raise error("E0202", f"a hold of {wait.hold} cycles does not fit the delay field of WAIT, which holds "
                    f"{WAIT_HOLD_LIMIT}", wait.loc,
                    hint=f"hold {WAIT_HOLD_LIMIT} and write `idle {wait.hold - WAIT_HOLD_LIMIT}` after it")
    return _signal(wait.until.signal, names), wait.until.level


@dataclass(frozen=True)
class LevelTest:
    """A pin or an event is at ``level``: what an EQCH or EQEVT jump tests."""

    signal: Union[step.Pin, step.Event]
    level: int


def test_of(cond: ir.Test, names: Scope) -> Union[step.Compare, LevelTest]:
    """The predicate of a JMP on resolved operands.

    :raises PtmcError: the machine model gives the comparison no meaning.
    """
    if isinstance(cond, ir.LevelIs):
        return LevelTest(_signal(cond.signal, names), cond.level)
    if cond.rhs is ir.Const.ALL1:
        raise error("E0204", "the value a register is compared with as ALL1 is not documented (U1)", cond.loc,
                    hint="compare with a register that holds the value")
    return step.Compare(_reg(cond.lhs, names), cond.cond, _reg(cond.rhs, names))


def check(unit: ir.Unit) -> None:
    """Raise :class:`~ptmc.diag.PtmcError` unless every tick, wait and test of the proc is one instruction."""
    names = scope(unit)
    found: List[Diagnostic] = []
    for _path, stmt in ir.walk(unit.proc.body):
        try:
            if isinstance(stmt, ir.Tick):
                step_of(stmt, names)
            elif isinstance(stmt, ir.Wait):
                wait_of(stmt, names)
            elif isinstance(stmt, (ir.If, ir.Loop)) and stmt.cond is not None:
                test_of(stmt.cond, names)
        except PtmcError as refused:
            found.extend(refused.diagnostics)
    if found:
        raise PtmcError(found)
