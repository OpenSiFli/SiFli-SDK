# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Instruction words as text, one line per instruction.

The text is 1:1 with the instruction: two different instructions never share a
line.  Each line is the mnemonic followed by the operands::

    SET  X = X + 1                  SET  EVTS = ZERO | 0x2
    JMP  -3 if IN9 == 0             JMP  TCM3
    WAIT IN10 == 1 hold 4           WAIT hold 100
    IO   shift in 8, OUT0_H         IO   NOP, OUT3_L hold 2
    LDR  XH = [Y - 4]               STR  [X + 8] = A
    LDM  X = [0x500A104C]           STM  [0x20000000] = Y

Short forms, each standing for exactly one operand combination:

* a JMP without ``if`` is the unconditional ``ZERO == ZERO``;
* a WAIT without a condition is ``TRIG0 == 0``, which always holds, so the
  instruction only delays;
* ``== 0`` / ``== 1`` after ``INn`` or ``EVTn`` are the ``ZERO`` / ``ALL1``
  operands;
* an IO that names an output leaves out ``shift out 0``, and leaves out the
  second output when it is ``NOP``;
* ``hold`` is left out when the delay is 0.

Code 14 is printed as ``EVTC`` where it is written and as ``ALL1`` where it is
read, the two names ``ptm_ins.h`` gives it.
"""

from __future__ import annotations

from typing import List
from typing import Optional

from . import isa
from .isa import Cond
from .isa import Op
from .isa import Reg

_INFIX = {
    Op.XOR: "^",
    Op.AND: "&",
    Op.OR: "|",
    Op.LSL: "<<",
    Op.LSR: ">>",
}

_COMPARE = {
    Cond.EQ: "{} == {}",
    Cond.NEQ: "{} != {}",
    Cond.EQDEC: "{}-- == {}",
    Cond.NEQDEC: "{}-- != {}",
    Cond.GT: "{} > {}",
    Cond.LT: "{} < {}",
}

_LEVEL = {Reg.ZERO: "0", Reg.ALL1: "1"}


def _src(reg: Reg) -> str:
    return "ALL1" if reg is Reg.ALL1 else reg.name


def _dst(reg: Reg) -> str:
    return reg.name


def _hold(dly: int) -> List[str]:
    return [f"hold {dly}"] if dly else []


def _signed(value: int) -> str:
    return f"- {-value}" if value < 0 else f"+ {value}"


def _set(ins: isa.Set) -> str:
    if ins.op is Op.ADD:
        # ptm_ins.h: the immediate is "considered as a signed value for add operation"
        rhs = _signed(ins.imm - 0x10000 if ins.imm >= 0x8000 else ins.imm)
    elif ins.op in (Op.LSL, Op.LSR):
        rhs = f"{_INFIX[ins.op]} {ins.imm}"
    else:
        rhs = f"{_INFIX.get(ins.op, ins.op.name)} 0x{ins.imm:X}"
    return f"{_dst(ins.rd)} = {_src(ins.rn)} {rhs}"


def _target(tgt: isa.Target) -> str:
    if isinstance(tgt, isa.Rel):
        return f"{tgt.off:+d}"
    if isinstance(tgt, isa.Tcm):
        return f"TCM{tgt.index}"
    return tgt.reg.name


def _jmp(ins: isa.Jmp) -> str:
    parts = [_target(ins.tgt)]
    if ins.cond in (Cond.EQCH, Cond.EQEVT):
        tested = ("IN" if ins.cond is Cond.EQCH else "EVT") + str(ins.rn)
        parts.append(f"if {tested} == {_LEVEL.get(ins.rm, _src(ins.rm))}")
    elif (ins.cond, ins.rn, ins.rm) != (Cond.EQ, Reg.ZERO, Reg.ZERO):
        parts.append("if " + _COMPARE[ins.cond].format(_src(ins.rn), _src(ins.rm)))
    return " ".join(parts + _hold(ins.dly))


def _wait(ins: isa.Wait) -> str:
    parts = []
    if (ins.src, ins.pol) != (isa.WaitSrc.TRIG0, 0):
        parts.append(f"{ins.src.name} == {ins.pol}")
    return " ".join(parts + _hold(ins.dly))


def _out(out: Optional[isa.Out]) -> str:
    return "NOP" if out is None else f"OUT{out.ch}_{out.act.name}"


def _io(ins: isa.Io) -> str:
    parts = []
    if ins.iocnt != isa.NO_SHIFT or (ins.om is None and ins.on is None):
        direction = "out" if ins.iocnt.dir is isa.ShiftDir.PUSH else "in"
        parts.append(f"shift {direction} {ins.iocnt.bits}")
    if ins.on is not None:
        parts += [_out(ins.om), _out(ins.on)]
    elif ins.om is not None:
        parts.append(_out(ins.om))
    return " ".join([", ".join(parts)] + _hold(ins.dly))


def _indexed(base: Reg, off: int) -> str:
    return f"[{base.name} {_signed(off)}]"


_OPERANDS = {
    isa.Set: _set,
    isa.Jmp: _jmp,
    isa.Wait: _wait,
    isa.Io: _io,
    isa.Ldr: lambda ins: f"{_dst(ins.rd)} = {_indexed(ins.base, ins.off)}",
    isa.Str: lambda ins: f"{_indexed(ins.base, ins.off)} = {_src(ins.rn)}",
    isa.Ldm: lambda ins: f"{_dst(ins.rd)} = [0x{ins.addr:08X}]",
    isa.Stm: lambda ins: f"[0x{ins.addr:08X}] = {_src(ins.rn)}",
}


def format_instruction(ins: isa.Instruction) -> str:
    """Return the text of an instruction.

    :raises isa.EncodeError: the instruction is not legal, so it has no text.
    """
    isa.encode(ins)
    return f"{isa.format_of(ins).mnemonic:<4} {_OPERANDS[type(ins)](ins)}".rstrip()


def disassemble(word: int) -> str:
    """Return the text of an instruction word.

    :raises isa.DecodeError: the word is not a legal instruction.
    """
    return format_instruction(isa.decode(word))
