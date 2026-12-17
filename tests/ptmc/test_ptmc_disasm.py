#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Instruction spelling and distinct disassembly for distinct words."""

from __future__ import annotations

import os
import sys
import unittest

HERE = os.path.dirname(os.path.realpath(__file__))
ROOT = os.path.realpath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "tools"))
sys.path.insert(0, HERE)

from ptmc.machine import disasm  # noqa: E402
from ptmc.machine import isa  # noqa: E402
from ptmc.machine.isa import Cond  # noqa: E402
from ptmc.machine.isa import Op  # noqa: E402
from ptmc.machine.isa import Out  # noqa: E402
from ptmc.machine.isa import OutAct  # noqa: E402
from ptmc.machine.isa import Reg  # noqa: E402
from ptmc.machine.isa import Rel  # noqa: E402
from ptmc.machine.isa import Shift  # noqa: E402
from ptmc.machine.isa import ShiftDir  # noqa: E402
from ptmc.machine.isa import Tcm  # noqa: E402
from ptmc.machine.isa import Via  # noqa: E402
from ptmc.machine.isa import WaitSrc  # noqa: E402

import ptmc_macros  # noqa: E402

SEED = 0x50544D33

#: Words of existing programs and the line each one has to give.
WORDS = (
    # DVP capture, rtos/rtthread/bsp/sifli/drivers/drv_dcmi.c
    (0x361F0000, "SET  Y = ZERO + 0"),
    (0x01EA0000, "WAIT IN10 == 1"),
    (0x00EA0000, "WAIT IN10 == 0"),
    (0x00E80000, "WAIT IN8 == 0"),
    (0x01E80000, "WAIT IN8 == 1"),
    (0x22EA0004, "JMP  +4 if IN10 == 1"),
    (0x22F903FD, "JMP  -3 if IN9 == 0"),
    (0x40000028, "IO   shift in 8"),
    (0x20FF03FB, "JMP  -5"),
    (0x36000001, "SET  X = X + 1"),
    # example/hal/ptm/ptm_macro and ptm_io: counted loop, delay, end marker
    (0x25F303FF, "JMP  -1 if B-- != ZERO"),
    (0x00000064, "WAIT hold 100"),
    (0x00000000, "WAIT"),
    # example/hal/ptm/ptm_multi: set EVT1, wait for it
    (0x33DF0002, "SET  EVTS = ZERO | 0x2"),
    (0x01F10000, "WAIT EVT1 == 1"),
)

#: One line for every form of every instruction.
INSTRUCTIONS = (
    (isa.Set(Reg.X, Reg.X, Op.ADD, 0xFFE2), "SET  X = X - 30"),
    (isa.Set(Reg.A, Reg.B, Op.ADD, 0x8000), "SET  A = B - 32768"),
    (isa.Set(Reg.A, Reg.B, Op.ADD, 0x7FFF), "SET  A = B + 32767"),
    (isa.Set(Reg.XH, Reg.ZERO, Op.ADD, 0x2000), "SET  XH = ZERO + 8192"),
    (isa.Set(Reg.Y, Reg.Y, Op.LSL, 8), "SET  Y = Y << 8"),
    (isa.Set(Reg.Y, Reg.Y, Op.LSR, 24), "SET  Y = Y >> 24"),
    (isa.Set(Reg.X, Reg.Y, Op.XOR, 0xFFFF), "SET  X = Y ^ 0xFFFF"),
    (isa.Set(Reg.X, Reg.Y, Op.AND, 0xFF00), "SET  X = Y & 0xFF00"),
    (isa.Set(Reg.FIFO, Reg.Y, Op.OR, 0), "SET  FIFO = Y | 0x0"),
    (isa.Set(Reg.X, Reg.FIFO, Op.NOP, 0), "SET  X = FIFO NOP 0x0"),
    (isa.Set(Reg.X, Reg.Y, Op.ACCUM, 1), "SET  X = Y ACCUM 0x1"),
    (isa.Set(Reg.X, Reg.Y, Op.REV32, 0), "SET  X = Y REV32 0x0"),
    (isa.Set(Reg.X, Reg.Y, Op.REV16, 0), "SET  X = Y REV16 0x0"),
    (isa.Set(Reg.X, Reg.Y, Op.REV8, 0), "SET  X = Y REV8 0x0"),
    # code 14 is EVTC where it is written and ALL1 where it is read
    (isa.Set(Reg.EVTC, Reg.ALL1, Op.AND, 0x10), "SET  EVTC = ALL1 & 0x10"),
    (isa.Jmp(Rel(0), Reg.ZERO, Cond.EQ, Reg.ZERO), "JMP  +0"),
    (isa.Jmp(Rel(127), Reg.ZERO, Cond.EQ, Reg.ZERO, 63), "JMP  +127 hold 63"),
    (isa.Jmp(Tcm(18), Reg.ZERO, Cond.EQ, Reg.ZERO), "JMP  TCM18"),
    (isa.Jmp(Via(Reg.X), Reg.ZERO, Cond.EQ, Reg.ZERO), "JMP  X"),
    (isa.Jmp(Via(Reg.Y), Reg.X, Cond.NEQ, Reg.ZERO), "JMP  Y if X != ZERO"),
    (isa.Jmp(Rel(3), Reg.ALL1, Cond.EQ, Reg.ALL1), "JMP  +3 if ALL1 == ALL1"),
    (isa.Jmp(Rel(3), Reg.ZERO, Cond.EQ, Reg.X), "JMP  +3 if ZERO == X"),
    (isa.Jmp(Rel(-2), Reg.A, Cond.EQDEC, Reg.B), "JMP  -2 if A-- == B"),
    (isa.Jmp(Rel(-2), Reg.XL, Cond.GT, Reg.YL), "JMP  -2 if XL > YL"),
    (isa.Jmp(Rel(-2), Reg.XH, Cond.LT, Reg.YH, 1), "JMP  -2 if XH < YH hold 1"),
    (isa.Jmp(Rel(1), 0, Cond.EQCH, Reg.X), "JMP  +1 if IN0 == X"),
    (isa.Jmp(Rel(1), 15, Cond.EQEVT, Reg.ALL1), "JMP  +1 if EVT15 == 1"),
    (isa.Jmp(Rel(1), 3, Cond.EQEVT, Reg.ZERO), "JMP  +1 if EVT3 == 0"),
    # the register IN is not the core input IN11
    (isa.Jmp(Rel(1), Reg.IN, Cond.EQ, Reg.ZERO), "JMP  +1 if IN == ZERO"),
    (isa.Jmp(Rel(1), 11, Cond.EQCH, Reg.ZERO), "JMP  +1 if IN11 == 0"),
    (isa.Wait(WaitSrc.TRIG0, 1), "WAIT TRIG0 == 1"),
    (isa.Wait(WaitSrc.TRIG103, 0), "WAIT TRIG103 == 0"),
    (isa.Wait(WaitSrc.PA05, 1, 7), "WAIT PA05 == 1 hold 7"),
    (isa.Wait(WaitSrc.OEMPTY, 1), "WAIT OEMPTY == 1"),
    (isa.Wait(WaitSrc.IFULL, 0), "WAIT IFULL == 0"),
    (isa.Io(), "IO   shift out 0"),
    (isa.Io(Shift(ShiftDir.PULL, 0)), "IO   shift in 0"),
    (isa.Io(Shift(ShiftDir.PUSH, 16), dly=3), "IO   shift out 16 hold 3"),
    (isa.Io(om=Out(0, OutAct.H)), "IO   OUT0_H"),
    (isa.Io(om=Out(0, OutAct.L)), "IO   OUT0_L"),
    (isa.Io(on=Out(3, OutAct.L)), "IO   NOP, OUT3_L"),
    (isa.Io(om=Out(5, OutAct.R), on=Out(5, OutAct.H), dly=2), "IO   OUT5_R, OUT5_H hold 2"),
    (isa.Io(Shift(ShiftDir.PUSH, 1), Out(15, OutAct.L)), "IO   shift out 1, OUT15_L"),
    (isa.Io(Shift(ShiftDir.PULL, 0), Out(1, OutAct.H)), "IO   shift in 0, OUT1_H"),
    (isa.Io(Shift(ShiftDir.PULL, 8), on=Out(2, OutAct.R)), "IO   shift in 8, NOP, OUT2_R"),
    (isa.Ldr(Reg.XH, Reg.Y, -4), "LDR  XH = [Y - 4]"),
    (isa.Ldr(Reg.X, Reg.X, 0), "LDR  X = [X + 0]"),
    (isa.Str(Reg.A, Reg.X, 8), "STR  [X + 8] = A"),
    (isa.Ldm(Reg.X, 0x500A104C), "LDM  X = [0x500A104C]"),
    (isa.Stm(Reg.Y, 0x20000000), "STM  [0x20000000] = Y"),
    (isa.Ldm(Reg.Y, 0), "LDM  Y = [0x00000000]"),
)


class TextTest(unittest.TestCase):
    def test_words_of_existing_programs(self):
        for word, text in WORDS:
            self.assertEqual(disasm.disassemble(word), text, f"{word:08X}")

    def test_every_form_of_every_instruction(self):
        for ins, text in INSTRUCTIONS:
            self.assertEqual(disasm.format_instruction(ins), text, repr(ins))
        covered = {type(ins) for ins, _text in INSTRUCTIONS}
        self.assertEqual(covered, {fmt.cls for fmt in isa.FORMATS})

    def test_a_word_and_its_instruction_give_the_same_text(self):
        for ins, text in INSTRUCTIONS:
            self.assertEqual(disasm.disassemble(isa.encode(ins)), text)

    def test_no_text_for_what_is_not_an_instruction(self):
        with self.assertRaises(isa.DecodeError):
            disasm.disassemble(0x50000000)
        with self.assertRaises(isa.EncodeError):
            disasm.format_instruction(isa.Ldm(Reg.X, 0xDEADBEEF))


class OneToOneTest(unittest.TestCase):
    def setUp(self):
        self.word_of = {}

    def see(self, word: int) -> None:
        text = disasm.disassemble(word)
        other = self.word_of.setdefault(text, word)
        self.assertEqual(other, word, f"{other:08X} and {word:08X} are both {text!r}")

    def test_every_code_of_every_field_up_to_10_bits(self):
        bases = [isa.encode(ins) for ins, _text in INSTRUCTIONS]
        for base in bases:
            for field in isa.format_of(isa.decode(base)).fields:
                if field.width > 10:
                    continue
                for code in range(1 << field.width):
                    word = (base & ~field.mask) | (code << field.lo)
                    try:
                        self.see(word)
                    except isa.DecodeError:
                        continue

    def test_random_instructions(self):
        for macro, args in ptmc_macros.boundary_calls() + ptmc_macros.random_calls(SEED, 32):
            self.see(ptmc_macros.model_word(macro, args))


if __name__ == "__main__":
    unittest.main()
