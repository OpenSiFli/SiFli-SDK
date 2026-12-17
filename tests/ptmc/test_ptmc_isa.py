#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Instruction encoding, independent legality checks and round trips."""

from __future__ import annotations

import dataclasses
import os
import random
import sys
import unittest

HERE = os.path.dirname(os.path.realpath(__file__))
ROOT = os.path.realpath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "tools"))
sys.path.insert(0, HERE)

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

SEED = 0x50544D32

#: The DVP capture program of rtos/rtthread/bsp/sifli/drivers/drv_dcmi.c, as words and as instructions.
DVP = (
    (0x361F0000, isa.Set(Reg.Y, Reg.ZERO, Op.ADD, 0)),
    (0x01EA0000, isa.Wait(WaitSrc.IN10, 1)),
    (0x00EA0000, isa.Wait(WaitSrc.IN10, 0)),
    (0x00E80000, isa.Wait(WaitSrc.IN8, 0)),
    (0x01E80000, isa.Wait(WaitSrc.IN8, 1)),
    (0x22EA0004, isa.Jmp(Rel(4), 10, Cond.EQCH, Reg.ALL1)),
    (0x22F903FD, isa.Jmp(Rel(-3), 9, Cond.EQCH, Reg.ZERO)),
    (0x40000028, isa.Io(Shift(ShiftDir.PULL, 8))),
    (0x20FF03FB, isa.Jmp(Rel(-5), Reg.ZERO, Cond.EQ, Reg.ZERO)),
    (0x36000001, isa.Set(Reg.X, Reg.X, Op.ADD, 1)),
)

#: One legal instruction of every format, the starting point of the field sweeps.
SAMPLES = (
    isa.Wait(WaitSrc.TRIG0, 0),
    isa.Jmp(Rel(0), Reg.X, Cond.EQ, Reg.X),
    isa.Set(Reg.X, Reg.X, Op.NOP, 0),
    isa.Io(),
    isa.Ldr(Reg.X, Reg.X, 0),
    isa.Str(Reg.X, Reg.X, 0),
    isa.Ldm(Reg.X, 0),
    isa.Stm(Reg.X, 0),
)

#: Number of legal codes of the fields that do not accept every code.
LEGAL_CODES = {
    ("WAIT", "src"): 128 + 80 + 4 + 16 + 16,
    ("JMP", "tgt"): 128 + 128 + 2 + 127,
    ("SET", "op"): 11,
    ("IO", "om"): 1 + 3 * 16,
    ("IO", "on"): 1 + 3 * 16,
    ("IO", "iocnt"): 17 + 17,
}


def spec_legal(word: int) -> bool:
    """Whether a word is a legal instruction, written out without the format table.

    The fixed bits and the field positions are those of the ``PTM_SET`` ..
    ``PTM_IO`` macros of ptm_ins.h.  A field is legal when it holds a code the
    header defines: ``WAIT.src`` 0..207, 216..219 or 224..255; ``JMP.tgt``
    0..257 or the backward offsets 0x381..0x3FF; ``SET.op`` up to 10;
    ``IO.iocnt`` 0..16 or 32..48; ``IO.om`` / ``on`` 0 or 16..63.
    """

    def bits(hi: int, lo: int) -> int:
        return (word >> lo) & ((1 << (hi - lo + 1)) - 1)

    if bits(31, 25) == 0:  # WAIT
        return bits(23, 16) <= 207 or 216 <= bits(23, 16) <= 219 or bits(23, 16) >= 224
    if bits(31, 27) == 0b00100:  # JMP
        return bits(9, 0) <= 257 or bits(9, 0) >= 0x381
    if bits(31, 28) == 0b0011:  # SET
        return bits(27, 24) <= 10
    if bits(31, 28) == 0b0100:  # IO
        return (
            bits(9, 6) == 0
            and (bits(5, 0) <= 16 or 32 <= bits(5, 0) <= 48)
            and all(out == 0 or out >= 16 for out in (bits(27, 22), bits(21, 16)))
        )
    if bits(31, 24) in (0x66, 0x76):  # LDR, STR
        return bits(23, 23) == 0 and bits(19, 17) == 0
    return bits(31, 31) == 1  # LDM, STM


def decodes(word: int) -> bool:
    try:
        isa.decode(word)
    except isa.DecodeError:
        return False
    return True


class FormatTableTest(unittest.TestCase):
    def test_the_formats_are_the_eight_instructions(self):
        self.assertEqual(
            [fmt.mnemonic for fmt in isa.FORMATS],
            ["WAIT", "JMP", "SET", "IO", "LDR", "STR", "LDM", "STM"],
        )

    def test_no_word_matches_two_formats(self):
        for first in isa.FORMATS:
            for second in isa.FORMATS:
                if first is not second:
                    shared = first.mask & second.mask
                    self.assertNotEqual(first.value & shared, second.value & shared,
                                        (first.mnemonic, second.mnemonic))

    def test_a_format_that_is_not_a_layout_of_its_instruction_is_refused(self):
        wait, jmp = isa.FORMATS[0], isa.FORMATS[1]
        pol, src, dly = wait.fields
        cond, rm, rn, hold, tgt = jmp.fields
        # one rule of Format broken per case; the text tells which rule refused it
        for cls, fixed, fields, reason in (
            (isa.Wait, wait.fixed, (pol, src, dataclasses.replace(dly, hi=14)), "not assigned"),
            (isa.Wait, wait.fixed, (pol, src, dataclasses.replace(dly, hi=16)), "dly overlaps"),
            (isa.Wait, wait.fixed, (pol, src, dataclasses.replace(dly, name="delay")), "not the operands"),
            (isa.Wait, ((31, 25, 0), (25, 25, 0)), wait.fields, "bad fixed bits"),
            (isa.Wait, ((31, 25, 0x80),), wait.fields, "bad fixed bits"),
            # the domain of JMP.rn is selected by cond, which then has to be decoded first
            (isa.Jmp, jmp.fixed, (rm, rn, cond, hold, tgt), "later field"),
        ):
            with self.assertRaisesRegex(ValueError, reason):
                isa.Format(cls, fixed, fields)


class RoundTripTest(unittest.TestCase):
    def test_random_words_decode_and_encode_back_or_are_illegal(self):
        rng = random.Random(SEED)
        for _ in range(256):
            uniform = rng.getrandbits(32)
            fmt = rng.choice(isa.FORMATS)
            # the second word has the fixed bits of a format, so that every format is hit often
            for word in (uniform, (uniform & ~fmt.mask) | fmt.value):
                if spec_legal(word):
                    self.assertEqual(isa.encode(isa.decode(word)), word, f"{word:08X}")
                else:
                    with self.assertRaises(isa.DecodeError, msg=f"{word:08X}"):
                        isa.decode(word)

    def test_every_code_of_every_field_up_to_10_bits(self):
        for sample in SAMPLES:
            fmt = isa.format_of(sample)
            base = isa.encode(sample)
            for field in fmt.fields:
                if field.width > 10:
                    continue
                legal = 0
                for code in range(1 << field.width):
                    word = (base & ~field.mask) | (code << field.lo)
                    self.assertEqual(decodes(word), spec_legal(word), f"{word:08X}")
                    if decodes(word):
                        legal += 1
                        self.assertEqual(isa.encode(isa.decode(word)), word, f"{word:08X}")
                expected = LEGAL_CODES.get((fmt.mnemonic, field.name), 1 << field.width)
                self.assertEqual(legal, expected, f"{fmt.mnemonic}.{field.name}")

    def test_random_instructions_encode_and_decode_back(self):
        calls = ptmc_macros.boundary_calls() + ptmc_macros.random_calls(SEED, 32)
        for macro, args in calls:
            ins = ptmc_macros.instruction(macro, args)
            self.assertEqual(isa.decode(isa.encode(ins)), ins, ptmc_macros.call_text(macro, args))

    def test_dvp_program(self):
        for word, ins in DVP:
            self.assertEqual(isa.decode(word), ins, f"{word:08X}")
            self.assertEqual(isa.encode(ins), word, f"{word:08X}")


class OperandDomainTest(unittest.TestCase):
    #: (instruction, field the model has to reject)
    REFUSED = (
        # immediates and delays that do not fit their field
        (isa.Set(Reg.X, Reg.X, Op.ADD, 0x10000), "imm"),
        (isa.Set(Reg.X, Reg.X, Op.ADD, -1), "imm"),
        (isa.Wait(WaitSrc.TRIG0, 0, 0x10000), "dly"),
        (isa.Wait(WaitSrc.TRIG0, 2), "pol"),
        (isa.Wait(WaitSrc.TRIG0, -1), "pol"),
        (isa.Jmp(Rel(1), Reg.X, Cond.EQ, Reg.X, 64), "dly"),
        (isa.Io(dly=64), "dly"),
        (isa.Ldr(Reg.X, Reg.X, 0x8000), "off"),
        (isa.Ldr(Reg.X, Reg.X, -0x8001), "off"),
        (isa.Str(Reg.X, Reg.X, 0xFFFF), "off"),
        # LDM / STM addresses the 29 bit word address cannot hold
        (isa.Ldm(Reg.X, 0xDEADBEEF), "addr"),
        (isa.Ldm(Reg.X, 0x20000001), "addr"),
        (isa.Ldm(Reg.X, 0x20000002), "addr"),
        (isa.Stm(Reg.Y, 0x80000000), "addr"),
        (isa.Stm(Reg.Y, -4), "addr"),
        # jump targets
        (isa.Jmp(Rel(128), Reg.X, Cond.EQ, Reg.X), "tgt"),
        (isa.Jmp(Rel(-128), Reg.X, Cond.EQ, Reg.X), "tgt"),
        (isa.Jmp(Tcm(128), Reg.X, Cond.EQ, Reg.X), "tgt"),
        (isa.Jmp(Tcm(-1), Reg.X, Cond.EQ, Reg.X), "tgt"),
        (isa.Jmp(Via(Reg.A), Reg.X, Cond.EQ, Reg.X), "tgt"),
        (isa.Jmp(4, Reg.X, Cond.EQ, Reg.X), "tgt"),
        # IO shift counts and single outputs
        (isa.Io(Shift(ShiftDir.PUSH, 17)), "iocnt"),
        (isa.Io(Shift(ShiftDir.PULL, 17)), "iocnt"),
        (isa.Io(Shift(ShiftDir.PULL, -1)), "iocnt"),
        (isa.Io(8), "iocnt"),
        (isa.Io(om=Out(16, OutAct.H)), "om"),
        (isa.Io(on=Out(-1, OutAct.L)), "on"),
        (isa.Io(om=48), "om"),
        # registers a narrow field cannot name
        (isa.Ldm(Reg.A, 0), "rd"),
        (isa.Stm(Reg.ZERO, 0), "rn"),
        (isa.Ldr(Reg.OS, Reg.X, 0), "rd"),
        (isa.Ldr(Reg.X, Reg.A, 0), "base"),
        (isa.Str(Reg.FIFO, Reg.X, 0), "rn"),
        (isa.Str(Reg.X, Reg.B, 0), "base"),
        # operands of the wrong kind
        (isa.Set(0, Reg.X, Op.ADD, 0), "rd"),
        (isa.Set(Reg.X, Reg.X, Cond.EQ, 0), "op"),
        (isa.Set(Reg.X, Reg.X, Op.ADD, True), "imm"),
        (isa.Wait(232, 1), "src"),
        (isa.Jmp(Rel(1), Reg.X, 0, Reg.X), "cond"),
        (isa.Jmp(Rel(1), 3, Cond.EQ, Reg.X), "rn"),
        (isa.Jmp(Rel(1), Reg.IN, Cond.EQCH, Reg.ZERO), "rn"),
        (isa.Jmp(Rel(1), 16, Cond.EQCH, Reg.ZERO), "rn"),
        (isa.Jmp(Rel(1), 16, Cond.EQEVT, Reg.ZERO), "rn"),
        # bool is an int for Python, but not a number an operand may hold
        (isa.Jmp(Rel(True), Reg.X, Cond.EQ, Reg.X), "tgt"),
        (isa.Jmp(Tcm(True), Reg.X, Cond.EQ, Reg.X), "tgt"),
        (isa.Io(Shift(ShiftDir.PUSH, True)), "iocnt"),
        (isa.Io(om=Out(True, OutAct.H)), "om"),
        (isa.Ldr(Reg.X, Reg.X, True), "off"),
        (isa.Ldm(Reg.X, False), "addr"),
    )

    #: (instruction at the edge of a domain, its word)
    ACCEPTED = (
        (isa.Set(Reg.ZERO, Reg.ZERO, Op.REV8, 0xFFFF), 0x3AFFFFFF),
        (isa.Wait(WaitSrc.EVT15, 1, 0xFFFF), 0x01FFFFFF),
        (isa.Jmp(Rel(127), Reg.X, Cond.EQ, Reg.X, 63), 0x2000FC7F),
        (isa.Jmp(Rel(-127), Reg.X, Cond.EQ, Reg.X), 0x20000381),
        (isa.Jmp(Rel(-1), Reg.X, Cond.EQ, Reg.X), 0x200003FF),
        (isa.Jmp(Tcm(0), Reg.X, Cond.EQ, Reg.X), 0x20000080),
        (isa.Jmp(Tcm(127), Reg.X, Cond.EQ, Reg.X), 0x200000FF),
        (isa.Jmp(Via(Reg.X), Reg.X, Cond.EQ, Reg.X), 0x20000100),
        (isa.Jmp(Via(Reg.Y), Reg.X, Cond.EQ, Reg.X), 0x20000101),
        (isa.Jmp(Rel(0), 15, Cond.EQEVT, Reg.ALL1), 0x23EF0000),
        (isa.Io(Shift(ShiftDir.PUSH, 16), Out(15, OutAct.H), Out(0, OutAct.R), 63), 0x4FD0FC10),
        (isa.Io(Shift(ShiftDir.PULL, 0)), 0x40000020),
        (isa.Io(Shift(ShiftDir.PULL, 16)), 0x40000030),
        (isa.Ldr(Reg.YH, Reg.Y, -0x8000), 0x66718000),
        (isa.Str(Reg.YH, Reg.Y, 0x7FFF), 0x76717FFF),
        (isa.Ldm(Reg.Y, 0x7FFFFFFC), 0xBFFFFFFF),
        (isa.Stm(Reg.X, 0), 0xC0000000),
    )

    def test_operands_outside_their_field_are_refused(self):
        for ins, field in self.REFUSED:
            with self.assertRaises(isa.EncodeError, msg=repr(ins)) as caught:
                isa.encode(ins)
            self.assertEqual(caught.exception.field, field, repr(ins))
            self.assertEqual(caught.exception.mnemonic, type(ins).__name__.upper())
            self.assertIs(caught.exception.value, getattr(ins, field), repr(ins))

    def test_operands_at_the_edge_of_their_field_are_encoded(self):
        for ins, word in self.ACCEPTED:
            self.assertEqual(isa.encode(ins), word, repr(ins))
            self.assertEqual(isa.decode(word), ins, repr(ins))

    def test_the_address_of_the_fault_example_is_an_error_and_not_another_address(self):
        # PTM_LDM(PTM_X, 0xDEADBEEFU) of example/hal/ptm/ptm_multi compiles to
        # 0x97AB6FBB, which loads from 0x5EADBEEC.
        with self.assertRaises(isa.EncodeError) as caught:
            isa.encode(isa.Ldm(Reg.X, 0xDEADBEEF))
        self.assertEqual(caught.exception.reason, "0xdeadbeef is outside 0..0x7ffffffc")
        self.assertEqual(str(caught.exception), "LDM.addr = 3735928559: 0xdeadbeef is outside 0..0x7ffffffc")
        self.assertEqual(isa.decode(0x97AB6FBB), isa.Ldm(Reg.X, 0x5EADBEEC))

    def test_something_that_is_no_instruction_is_a_type_error(self):
        with self.assertRaises(TypeError):
            isa.encode(0x361F0000)
        with self.assertRaises(TypeError):
            isa.encode(Rel(1))


class IllegalWordTest(unittest.TestCase):
    #: (word, text the reason of the error has to contain)
    ILLEGAL = (
        (0x02000000, "fixed bits"),  # [31:25] = 0000001
        (0x10000000, "fixed bits"),
        (0x28000000, "fixed bits"),  # [31:27] = 00101
        (0x50000000, "fixed bits"),
        (0x67000000, "fixed bits"),
        (0x40000040, "fixed bits"),  # IO with bit 6 set
        (0x66800000, "fixed bits"),  # LDR with bit 23 set
        (0x76020000, "fixed bits"),  # STR with bit 17 set
        (0x00D00000, "WAIT.src"),  # 208
        (0x00DF0000, "WAIT.src"),  # 223
        (0x20000102, "JMP.tgt"),  # 258
        (0x20000380, "JMP.tgt"),  # -128
        (0x3B000000, "SET.op"),  # 11
        (0x40000011, "IO.iocnt"),  # 17
        (0x40000031, "IO.iocnt"),  # 49
        (0x40400000, "IO.om"),  # 1
        (0x400F0000, "IO.on"),  # 15
    )

    def test_illegal_words_are_refused_with_the_reason(self):
        for word, reason in self.ILLEGAL:
            self.assertFalse(spec_legal(word), f"{word:08X}")
            with self.assertRaises(isa.DecodeError, msg=f"{word:08X}") as caught:
                isa.decode(word)
            self.assertIn(reason, caught.exception.reason)
            self.assertEqual(str(caught.exception), f"{word:#010x}: {caught.exception.reason}")
            self.assertEqual(caught.exception.word, word)

    def test_a_value_that_is_no_32_bit_word_is_refused(self):
        for value in (-1, 1 << 32):
            with self.assertRaises(isa.DecodeError):
                isa.decode(value)
        for value in ("361F0000", 1.0, True):
            with self.assertRaises(TypeError):
                isa.decode(value)


if __name__ == "__main__":
    unittest.main()
