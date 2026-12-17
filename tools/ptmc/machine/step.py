# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""The effect of one instruction, on resolved operands.

An atomic step is what one instruction does to the state of a core: one
register update (SET), one parallel shift with up to two single output actions
(IO), or one memory access (LDM / STM / LDR / STR).  The predicates a WAIT or
a JMP evaluates are here as well.

Operands are resolved.  A channel is a physical channel ``CH[n]`` of the PTM,
and how a shift path works is given by the
:class:`~ptmc.machine.state.IoConfig` of the run.  Nothing in this module
takes an instruction word, a program counter or the value of ``ICR`` /
``OCR``.  The instruction level interpreter resolves the operands of an
instruction with ``IBASE`` / ``OBASE`` and calls in; an interpreter of the
source language resolves them from the pin bindings and the channel types of
a program and calls the same functions.  This shared definition is what a
comparison of the two cannot check: it is only as good as its sources.

How many ticks a step takes and where control goes next is left to the
interpreter.  :func:`apply` only says whether the step is done, has to be
tried again in the next tick because a FIFO made it wait, or ended in a bus
error.

Where the sources are silent the step raises
:class:`~ptmc.machine.params.Unmodelled`, see :mod:`ptmc.machine.params`.
"""

from __future__ import annotations

import enum
from dataclasses import dataclass
from typing import Optional
from typing import Tuple
from typing import Union

from .env import BusRequest
from .env import PADS
from .env import TRIGGERS
from .env import Timeline
from .env import extra_shift
from .isa import CHANNELS
from .isa import Cond
from .isa import EVENTS
from .isa import MAX_SHIFT_BITS
from .isa import Op
from .isa import OutAct
from .isa import Reg
from .params import OutR
from .params import StallEffects
from .params import Unmodelled
from .state import MASK16
from .state import MASK32
from .state import REG_WIDTH

# ---- steps --------------------------------------------------------------------


def _check_channel(channel: int) -> None:
    if type(channel) is not int or not 0 <= channel < CHANNELS:
        raise ValueError(f"{channel!r} is not a channel, expected 0..{CHANNELS - 1}")


def _check_channels(channels: Tuple[int, ...]) -> None:
    if type(channels) is not tuple or not 1 <= len(channels) <= MAX_SHIFT_BITS:
        raise ValueError(f"a shift moves 1..{MAX_SHIFT_BITS} channels, not {channels!r}")
    for channel in channels:
        _check_channel(channel)
    if len(set(channels)) != len(channels):
        raise ValueError(f"a shift names a channel twice: {channels!r}")


@dataclass(frozen=True)
class RegUpdate:
    """``rd = rn op imm`` with the 16 bit pattern ``imm`` (SET)."""

    rd: Reg
    rn: Reg
    op: Op
    imm: int

    def __post_init__(self) -> None:
        if type(self.imm) is not int or not 0 <= self.imm <= MASK16:
            raise ValueError(f"imm = {self.imm!r}: expected a 16 bit pattern")


@dataclass(frozen=True)
class ShiftIn:
    """Shift the levels of ``channels`` into Y; ``channels[k]`` is the channel of core input ``IN[k]``."""

    channels: Tuple[int, ...]

    def __post_init__(self) -> None:
        _check_channels(self.channels)


@dataclass(frozen=True)
class ShiftOut:
    """Shift bits of X out to ``channels``; ``channels[k]`` is the channel of core output ``OUT[k]``."""

    channels: Tuple[int, ...]

    def __post_init__(self) -> None:
        _check_channels(self.channels)


@dataclass(frozen=True)
class PinAct:
    """Single output action on a channel."""

    channel: int
    act: OutAct

    def __post_init__(self) -> None:
        _check_channel(self.channel)


@dataclass(frozen=True)
class IoStep:
    """At most one shift and at most two single output actions (IO)."""

    shift: Optional[Union[ShiftIn, ShiftOut]] = None
    pins: Tuple[PinAct, ...] = ()

    def __post_init__(self) -> None:
        if type(self.pins) is not tuple or len(self.pins) > 2:
            raise ValueError(f"an IO step has at most two single output actions, not {self.pins!r}")


@dataclass(frozen=True)
class Load:
    """``rd = [offset]``, or ``rd = [base + offset]`` when ``base`` is X or Y (LDM / LDR)."""

    rd: Reg
    base: Optional[Reg]
    offset: int


@dataclass(frozen=True)
class Store:
    """``[offset] = rn``, or ``[base + offset] = rn`` when ``base`` is X or Y (STM / STR)."""

    rn: Reg
    base: Optional[Reg]
    offset: int


Step = Union[RegUpdate, IoStep, Load, Store]


class Progress(enum.Enum):
    """What became of a step in the open tick."""

    DONE = "done"
    #: A FIFO made the step wait: apply it again in the next tick, with ``resumed`` set.
    STALLED = "stalled"
    #: The bus access failed.  The core stops on the instruction (docs/source/zh_CN/hal/ptm.md:228).
    FAULT = "fault"


def apply(tl: Timeline, step: Step, resumed: bool = False) -> Progress:
    """Apply an atomic step to the open tick of ``tl``.

    :param resumed: the step was already applied in the tick before and came
        back :attr:`Progress.STALLED`.
    :raises Unmodelled: the step needs behaviour the model does not define.
    """
    if isinstance(step, RegUpdate):
        return _set(tl, step)
    if isinstance(step, IoStep):
        return _io(tl, step, resumed)
    if isinstance(step, (Load, Store)):
        return _mem(tl, step)
    raise TypeError(f"not an atomic step: {step!r}")


# ---- FIFOs --------------------------------------------------------------------
# SVD, ICRx.IBLOCK / OCRx.OBLOCK: with the bit set the core waits for room in the IFIFO or for a
# word in the OFIFO; with the bit clear it goes on and the new word is discarded (IOF).  "Related
# instruction are PTM_IO and PTM_SET."  The automatic transfers are not steps:
# :meth:`ptmc.machine.env.Timeline.transfer` makes them at the end of every tick.


def _ififo_waits(tl: Timeline) -> bool:
    """Whether a word a SET pushes has to wait: the IFIFO is full and ``IBLOCK`` is set."""
    if not tl.io.inp.fifo:
        raise Unmodelled("U3", "the core pushes to the IFIFO, which is not enabled")
    return tl.io.inp.block and len(tl.core.ififo) >= tl.io.ififo_depth


def _push(tl: Timeline, word: int) -> None:
    """Queue ``word`` in the IFIFO, or lose it to a full one; :func:`_ififo_waits` comes first."""
    if len(tl.core.ififo) >= tl.io.ififo_depth:
        tl.log.ififo_dropped = word
        return
    tl.core.ififo.append(word)
    tl.log.ififo_pushed = word


def _pop(tl: Timeline) -> Optional[int]:
    """Take a word from the OFIFO for a SET.  ``None``: the OFIFO is empty and the core has to wait.

    A SET that pops the empty OFIFO without ``OBLOCK`` is not modelled.  The
    SVD gives 0 (``OCRx.OUF``: "Poped data will be 0"); the board gave
    26197 (``P20 gate word 5, OAUTO = 1, no bit left in X``, the A of that line).
    """
    if not tl.io.out.fifo:
        raise Unmodelled("U3", "the core pops the OFIFO, which is not enabled")
    if not tl.core.ofifo:
        if tl.io.out.block:
            return None
        raise Unmodelled("U3", "a SET pops the empty OFIFO, which does not block")
    word = tl.core.ofifo.pop(0)
    tl.log.ofifo_popped = word
    return word


# ---- SET ----------------------------------------------------------------------

_P10_REGS = (Reg.OS, Reg.OC, Reg.OEREV, Reg.IN)
#: The registers a SET clears the count of input bits with, and those it reloads the count of output bits with (P12).
_IN_SHIFT_REGS = (Reg.Y, Reg.YL, Reg.YH)
_OUT_SHIFT_REGS = (Reg.X, Reg.XL, Reg.XH)


def _reverse_bits(value: int, width: int) -> int:
    """``value`` of ``width`` bits with its bit order reversed."""
    return int(format(value, f"0{width}b")[::-1], 2)


def _reverse_groups(value: int, width: int) -> int:
    """Each group of ``width`` bits of a 32 bit ``value`` with its bits reversed in place (REV32, REV16, REV8)."""
    out = 0
    for lo in range(0, 32, width):
        out |= _reverse_bits((value >> lo) & ((1 << width) - 1), width) << lo
    return out


_REV_WIDTH = {Op.REV32: 32, Op.REV16: 16, Op.REV8: 8}


def _set(tl: Timeline, step: RegUpdate) -> Progress:
    """``Rd = Rn Op Imm`` (drivers/Include/ptm_ins.h:530-536).

    The operands are taken as unsigned numbers of 32 bits, a 16 bit register
    or a half with zeros above it (P26, P27), and the result is cut to the
    width of the destination (P28); a half as destination keeps the other
    half (P10).  ADD takes the immediate as signed (ptm_ins.h:535).  XOR and
    OR take it with zeros above it, and AND only changes bits 15..0, so bits
    31..16 of the result are those of the source, 0 for a 16 bit source (P23,
    P26).  NOP copies the source, ACCUM adds the source to the destination,
    and REV32 / REV16 / REV8 reverse the order of the bits in each group of
    32, 16 or 8 bits; none of the four reads the immediate (P10).
    The destination EVTS sets the events of the result
    (docs/source/zh_CN/hal/ptm.md:122).  FIFO as the destination pushes to the
    IFIFO and as the source pops the OFIFO (SVD, ``ICRx.IAUTO`` / ``OCRx.OAUTO``:
    "PTM_SET instruction can push IFIFO instead").
    """
    core, params = tl.core, tl.params
    rd, rn, op, imm = step.rd, step.rn, step.op, step.imm
    for reg in (rd, rn):
        if reg in _P10_REGS:
            raise Unmodelled("P10", f"SET with the operand {reg.name}")
    if rd in REG_WIDTH:
        width = REG_WIDTH[rd]
    elif rd is Reg.FIFO:
        width = 32
    elif rd is Reg.EVTS:
        width = EVENTS
    else:
        raise Unmodelled("U1", f"SET with the destination {rd.name}")
    if rn is not Reg.ZERO and rn is not Reg.FIFO and rn not in REG_WIDTH:
        raise Unmodelled("U1", f"SET with the source {'ALL1' if rn is Reg.ALL1 else rn.name}")
    if rn is Reg.FIFO and rd is Reg.FIFO:
        raise Unmodelled("U1", "SET with FIFO as source and destination")
    if op in (Op.LSL, Op.LSR) and imm >= 32:
        raise Unmodelled("U2", f"SET that shifts by {imm} bits")
    if op is Op.ACCUM and rd not in REG_WIDTH:
        raise Unmodelled("P10", f"ACCUM into {rd.name}, which has no value to add to")

    if rn is Reg.FIFO:
        popped = _pop(tl)
        if popped is None:
            return Progress.STALLED
        value = popped
    else:
        value = 0 if rn is Reg.ZERO else core.read(rn)
    if op is Op.NOP:
        pass
    elif op is Op.ACCUM:
        value += core.read(rd)
    elif op in _REV_WIDTH:
        value = _reverse_groups(value, _REV_WIDTH[op])
    elif op is Op.XOR:
        value ^= imm
    elif op is Op.AND:
        value &= imm | (MASK32 ^ MASK16)
    elif op is Op.OR:
        value |= imm
    elif op is Op.LSL:
        value <<= imm
    elif op is Op.LSR:
        value >>= imm
    else:
        # ADD.  Cut to 16 bits the sum is the same for a signed and an unsigned immediate, so
        # the parameter only shows in a 32 bit destination (P10).
        value += imm - 0x10000 if params.add_sign_extends and imm >= 0x8000 else imm
    value &= (1 << width) - 1

    if rd is Reg.FIFO:
        if _ififo_waits(tl):
            return Progress.STALLED
        _push(tl, value)
    elif rd is Reg.EVTS:
        core.evt |= value
        tl.log.events_set |= value
    else:
        core.write(rd, value, params.half_write_keeps_other_half)
        if params.set_resets_bit_count and (rd in (Reg.X, Reg.Y) or params.set_half_resets_bit_count):
            if rd in _IN_SHIFT_REGS:
                core.y_cnt = 0
            elif rd in _OUT_SHIFT_REGS:
                core.x_cnt = tl.io.out.threshold
    return Progress.DONE


# ---- IO -----------------------------------------------------------------------


def _holds_word(tl: Timeline) -> bool:
    """Whether a complete word waits in Y for room in the IFIFO (P21, :meth:`ptmc.machine.env.Timeline.transfer`)."""
    path = tl.io.inp
    return path.auto and tl.core.y_cnt >= path.threshold


def _io(tl: Timeline, step: IoStep, resumed: bool) -> Progress:
    """Parallel shift and single output actions.

    A shift through a path whose automatic transfer is on needs the transfer
    to have happened: an input shift while a complete word waits in Y, and an
    output shift while no bit is left in X, wait with ``IBLOCK`` /
    ``OBLOCK`` set (P20, P21).  Without ``IBLOCK`` the input shift goes on, the
    word in Y is lost (``ICRx.IOF``) and the count starts again from the bits
    of this shift; without ``OBLOCK`` an output shift with no bit left is not
    modelled (U5).

    An instruction that waits does the part that needs no FIFO either before
    it waits or when it completes (P15, ``params.stall_effects``).  The bits
    of an input shift are counted in the tick it completes either way.  A
    path counts only while its automatic transfer is on; the chip counts
    either way, which no observable of a run can tell apart (P22, see
    :mod:`ptmc.machine.params`).
    """
    core = tl.core
    early = tl.params.stall_effects is StallEffects.ON_ENTRY
    shift = step.shift
    lost: Optional[int] = None
    if not resumed:
        _check_io(tl, step)
        if isinstance(shift, ShiftIn) and _holds_word(tl) and not tl.io.inp.block:
            lost = extra_shift(core.y, tl.io.inp, tl.params.extra_right_shift_arithmetic)
        if early:
            _act(tl, step.pins)
            if isinstance(shift, ShiftIn):
                _sample(tl, shift)
    if isinstance(shift, ShiftIn):
        path = tl.io.inp
        if lost is None and _holds_word(tl):
            return Progress.STALLED
        if not early:
            _sample(tl, shift)
        if lost is not None:
            tl.log.ififo_dropped = lost
            core.y_cnt = 0
        if path.auto:
            # SVD, ICRx.ILIMIT: a count that "reaches or exceeds" the threshold pushes and is
            # cleared, so a count past the threshold is held at it
            core.y_cnt = min(core.y_cnt + len(shift.channels), path.threshold)
    elif isinstance(shift, ShiftOut):
        if tl.io.out.auto and core.x_cnt == 0:
            return Progress.STALLED
        _drive(tl, shift)
    if not early:
        _act(tl, step.pins)
    return Progress.DONE


def _check_io(tl: Timeline, step: IoStep) -> None:
    """Stop before any effect if the model does not define the step."""
    written = []
    if isinstance(step.shift, ShiftIn):
        if tl.io.inp.auto and not tl.io.inp.fifo:
            raise Unmodelled("U3", "an input shift with automatic push to the IFIFO, which is not enabled")
    elif isinstance(step.shift, ShiftOut):
        path = tl.io.out
        written = list(step.shift.channels)
        if path.auto and not path.fifo:
            raise Unmodelled("U3", "an output shift with automatic pop of the OFIFO, which is not enabled")
        if path.auto and tl.core.x_cnt == 0 and not path.block:
            raise Unmodelled("U5", f"output shift of {len(written)} bits with no bit left, through an OFIFO "
                                   "that does not block")
        # SVD, OCRx.OLIMIT: the pop comes when the count "reaches 0"; a shift that would take it
        # below 0 is not described.
        left = tl.core.x_cnt or path.threshold
        if path.auto and len(written) > left:
            raise Unmodelled("U5", f"output shift of {len(written)} bits with {left} left before the next pop")
    for pin in step.pins:
        if pin.channel in written:
            raise Unmodelled("P16", f"CH{pin.channel} is written twice by one IO")
        written.append(pin.channel)


def _sample(tl: Timeline, shift: ShiftIn) -> None:
    """Shift the levels of the channels into Y.

    SVD, ``ICRx.IRSH``: with IRSH = 1 Y is shifted right and ``IN[0]`` goes to
    ``Y[31]``, ``IN[1]`` to ``Y[30]`` and so on; with IRSH = 0 Y is shifted
    left and ``IN[k]`` goes to ``Y[k]``.
    """
    core = tl.core
    bits = len(shift.channels)
    sampled = [(tl.inputs.pins >> channel) & 1 for channel in shift.channels]
    if tl.io.inp.right:
        y = core.y >> bits
        for k, bit in enumerate(sampled):
            y |= bit << (31 - k)
    else:
        y = (core.y << bits) & MASK32
        for k, bit in enumerate(sampled):
            y |= bit << k
    core.y = y


def _drive(tl: Timeline, shift: ShiftOut) -> None:
    """Shift bits of X out to the channels.

    SVD, ``OCRx.ORSH``: with ORSH = 1 ``X[k]`` goes to ``OUT[k]`` and X is
    shifted right; with ORSH = 0 ``X[31 - k]`` goes to ``OUT[k]`` and X is
    shifted left.  Every channel shifted to has its output enable set (P25).
    """
    core, path = tl.core, tl.io.out
    bits = len(shift.channels)
    for k, channel in enumerate(shift.channels):
        bit = (core.x >> (k if path.right else 31 - k)) & 1
        core.do = (core.do & ~(1 << channel)) | (bit << channel)
        core.doe |= 1 << channel
    core.x = core.x >> bits if path.right else (core.x << bits) & MASK32
    if path.auto:
        core.x_cnt -= bits


def _act(tl: Timeline, pins: Tuple[PinAct, ...]) -> None:
    """Single output actions: ``_H`` and ``_L`` write the output value, ``_R`` as ``params.out_r`` says (P9).

    An action that writes the output value also sets the output enable of
    its channel (P25).
    """
    core = tl.core
    for pin in pins:
        bit = 1 << pin.channel
        if pin.act is OutAct.H:
            core.do |= bit
        elif pin.act is OutAct.L:
            core.do &= ~bit
        elif tl.params.out_r is OutR.TOGGLE:
            core.do ^= bit
        else:
            core.doe &= ~bit
            continue
        core.doe |= bit


# ---- memory -------------------------------------------------------------------


def _mem(tl: Timeline, step: Union[Load, Store]) -> Progress:
    """One bus access with X or Y.

    LDM / STM take an address, LDR / STR add a signed offset to X or Y
    (drivers/Include/ptm_ins.h:584-633).  A bus error stops the core on the
    instruction (docs/source/zh_CN/hal/ptm.md:228).  The access goes to the
    environment, unless :meth:`~ptmc.machine.env.Timeline.bus` stops the run:
    an address of the PTM itself (P8) or one that is not word aligned (U7).
    """
    core = tl.core
    reg = step.rd if isinstance(step, Load) else step.rn
    if reg not in (Reg.X, Reg.Y):
        raise Unmodelled("U1", f"memory access with the 16 bit register {reg.name}")
    if step.base is None:
        addr = step.offset
    elif step.base in (Reg.X, Reg.Y):
        addr = (core.read(step.base) + step.offset) & MASK32
    else:
        raise ValueError(f"the base of a memory access is X or Y, not {step.base!r}")
    if isinstance(step, Load):
        reply = tl.bus(BusRequest(addr))
        if reply.error:
            return Progress.FAULT
        core.write(reg, reply.data)
        return Progress.DONE
    if tl.bus(BusRequest(addr, core.read(reg))).error:
        return Progress.FAULT
    return Progress.DONE


# ---- predicates ---------------------------------------------------------------


@dataclass(frozen=True)
class Pin:
    """Level of a channel as the core samples it."""

    channel: int

    def __post_init__(self) -> None:
        _check_channel(self.channel)


@dataclass(frozen=True)
class Event:
    """Event flag ``EVTn``."""

    event: int

    def __post_init__(self) -> None:
        if type(self.event) is not int or not 0 <= self.event < EVENTS:
            raise ValueError(f"{self.event!r} is not an event, expected 0..{EVENTS - 1}")


@dataclass(frozen=True)
class Trigger:
    """Trigger source ``n`` of the chip."""

    source: int

    def __post_init__(self) -> None:
        if type(self.source) is not int or not 0 <= self.source < TRIGGERS:
            raise ValueError(f"{self.source!r} is not a trigger source, expected 0..{TRIGGERS - 1}")


@dataclass(frozen=True)
class Pad:
    """Level of pad ``PAnn``."""

    pad: int

    def __post_init__(self) -> None:
        if type(self.pad) is not int or not 0 <= self.pad < PADS:
            raise ValueError(f"{self.pad!r} is not a pad, expected 0..{PADS - 1}")


class FifoFlag(enum.Enum):
    """Status flag of a FIFO (``OCRx.OEMPTY`` .. ``ICRx.IFULL``)."""

    OEMPTY = "OEMPTY"
    OFULL = "OFULL"
    IEMPTY = "IEMPTY"
    IFULL = "IFULL"


Signal = Union[Pin, Event, Trigger, Pad, FifoFlag]


def level(tl: Timeline, signal: Signal) -> int:
    """Level, 0 or 1, of what a WAIT waits for or an EQCH / EQEVT jump tests, sampled in the open tick.

    The inputs of the environment for the tick are already in: its FIFO
    accesses and event writes show in the flags.
    """
    core = tl.core
    if isinstance(signal, Pin):
        return (tl.inputs.pins >> signal.channel) & 1
    if isinstance(signal, Event):
        return (core.evt >> signal.event) & 1
    if isinstance(signal, Trigger):
        return (tl.inputs.triggers >> signal.source) & 1
    if isinstance(signal, Pad):
        return (tl.inputs.pads >> signal.pad) & 1
    if signal in (FifoFlag.IEMPTY, FifoFlag.IFULL):
        enabled, held, depth = tl.io.inp.fifo, len(core.ififo), tl.io.ififo_depth
    elif signal in (FifoFlag.OEMPTY, FifoFlag.OFULL):
        enabled, held, depth = tl.io.out.fifo, len(core.ofifo), tl.io.ofifo_depth
    else:
        raise TypeError(f"not a signal: {signal!r}")
    if not enabled:
        raise Unmodelled("U3", f"the flag {signal.name} of a FIFO that is not enabled")
    return int(held == (0 if signal in (FifoFlag.IEMPTY, FifoFlag.OEMPTY) else depth))


@dataclass(frozen=True)
class Compare:
    """``rn cond rm`` with ``cond`` one of EQ, NEQ, GT, LT, EQDEC, NEQDEC (JMP)."""

    rn: Reg
    cond: Cond
    rm: Reg

    def __post_init__(self) -> None:
        if self.cond in (Cond.EQCH, Cond.EQEVT):
            raise ValueError(f"{self.cond.name} tests a channel or an event, see level()")


def _compared(reg: Reg, tl: Timeline) -> Tuple[int, int]:
    """Value and width of a register operand of a comparison."""
    if reg in REG_WIDTH:
        return tl.core.read(reg), REG_WIDTH[reg]
    if reg is Reg.ZERO:
        return 0, 1
    if reg in _P10_REGS:
        raise Unmodelled("P10", f"JMP that compares {reg.name}")
    raise Unmodelled("U1", f"JMP that compares {'ALL1' if reg is Reg.ALL1 else reg.name}")


def _signed(value: int, width: int) -> int:
    """``value`` of ``width`` bits read as a two's complement number."""
    return value - ((value >> (width - 1)) << width)


def compare(tl: Timeline, test: Compare) -> bool:
    """Evaluate a register comparison in the open tick; EQDEC / NEQDEC may decrement ``rn``.

    "if Rm and Rn match Cond" (drivers/Include/ptm_ins.h:548).  The operands
    are unsigned numbers, a 16 bit register or a half next to a 32 bit one
    with zeros above it (P26, P29).  Which operand of GT / LT is on the left
    and whether they are signed is P3; signed, the two have to be of one
    width.  EQDEC / NEQDEC compare first and decrement after
    (example/hal/ptm/ptm_macro/src/main.c:104-106); whether they decrement X,
    Y and the halves is ``params.dec_wide_registers`` (P29).
    """
    params = tl.params
    left, left_width = _compared(test.rn, tl)
    right, right_width = _compared(test.rm, tl)
    decrements = test.cond in (Cond.EQDEC, Cond.NEQDEC)
    if decrements and test.rn not in REG_WIDTH:
        raise Unmodelled("U1", f"JMP that decrements {test.rn.name}")
    if test.cond in (Cond.EQ, Cond.EQDEC):
        holds = left == right
    elif test.cond in (Cond.NEQ, Cond.NEQDEC):
        holds = left != right
    else:
        if params.compare_signed:
            if left_width != right_width and Reg.ZERO not in (test.rn, test.rm):
                raise Unmodelled("P3", f"signed {test.cond.name} of {test.rn.name} and {test.rm.name}")
            left, right = _signed(left, left_width), _signed(right, right_width)
        if not params.compare_rn_first:
            left, right = right, left
        holds = left > right if test.cond is Cond.GT else left < right
    wide = test.rn not in (Reg.A, Reg.B)
    if decrements and (holds or params.dec_when_not_taken) and (params.dec_wide_registers or not wide):
        tl.core.write(test.rn, tl.core.read(test.rn) - 1, params.half_write_keeps_other_half)
    return holds
