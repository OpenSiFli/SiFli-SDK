/*
 * SPDX-FileCopyrightText: 2026 HalfSweet
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Probes of what SET computes and JMP compares where the sources are silent:
 * the half registers XL / XH / YL / YH as source and destination (P27), a
 * 32 bit value written to a 16 bit register (P28), the half registers in a
 * comparison or a decrement of JMP (P29), and the operations NOP, ACCUM,
 * REV32, REV16 and REV8 (P10).
 *
 * A probe is one instruction of s_one_code followed by the end word, or one
 * of the short programs below.  The CPU writes X, Y, A and B after the load,
 * runs the program to its end and prints the four registers.  The label of a
 * probe names the entry values it depends on; the others are 0.
 */
#include "probe.h"

static const PTM_IoFifoInitTypeDef s_alu_io = {0};

/* END0 on the last word of a program of 2, 3 .. 16 words. */
static const PTM_CoreCfgTypeDef s_alu_cfg[] =
{
    {.psc = 0U, .rep = 0U, .end0 = 1U, .end1 = 0U},
    {.psc = 0U, .rep = 0U, .end0 = 2U, .end1 = 0U},
    {.psc = 0U, .rep = 0U, .end0 = 3U, .end1 = 0U},
    {.psc = 0U, .rep = 0U, .end0 = 4U, .end1 = 0U},
    {.psc = 0U, .rep = 0U, .end0 = 5U, .end1 = 0U},
    {.psc = 0U, .rep = 0U, .end0 = 6U, .end1 = 0U},
    {.psc = 0U, .rep = 0U, .end0 = 7U, .end1 = 0U},
    {.psc = 0U, .rep = 0U, .end0 = 8U, .end1 = 0U},
    {.psc = 0U, .rep = 0U, .end0 = 9U, .end1 = 0U},
    {.psc = 0U, .rep = 0U, .end0 = 10U, .end1 = 0U},
    {.psc = 0U, .rep = 0U, .end0 = 11U, .end1 = 0U},
    {.psc = 0U, .rep = 0U, .end0 = 12U, .end1 = 0U},
    {.psc = 0U, .rep = 0U, .end0 = 13U, .end1 = 0U},
    {.psc = 0U, .rep = 0U, .end0 = 14U, .end1 = 0U},
    {.psc = 0U, .rep = 0U, .end0 = 15U, .end1 = 0U},
};

static const uint32_t s_end_code[] =
{
    PTM_WAIT(0, 0, 0),
};

/* One instruction each; probe_alu() gives the entry values.  The comment of
   an instruction says which reading each result stands for. */
static const uint32_t s_one_code[] =
{
    /* 0..3, P27: does an ADD into a half carry into the other half, and how is
       the immediate extended?  XL + 1 from 0xffff gives 0x12340000 when the
       carry stops at bit 15, 0x12350000 when it goes on into XH. */
    PTM_SET(PTM_XL, PTM_XL, OP_ADD, 0x0001),
    PTM_SET(PTM_XL, PTM_XL, OP_ADD, 0xFFFF),
    PTM_SET(PTM_XH, PTM_XH, OP_ADD, 0x0001),
    PTM_SET(PTM_XH, PTM_XH, OP_ADD, 0xFFFF),
    /* 4..11, P27: logic operations and shifts on a half.  XH as a source is
       bits 31..16 moved down when XH & 0x0f0f gives 0x0204; XL >> 4 gives
       0x0567 when XL is read as 16 bits, 0x4567 when X is shifted and cut. */
    PTM_SET(PTM_XL, PTM_XL, OP_AND, 0x0F0F),
    PTM_SET(PTM_XH, PTM_XH, OP_AND, 0x0F0F),
    PTM_SET(PTM_XH, PTM_XH, OP_XOR, 0x00FF),
    PTM_SET(PTM_XH, PTM_XH, OP_OR, 0x8000),
    PTM_SET(PTM_XL, PTM_XL, OP_LSL, 4),
    PTM_SET(PTM_XL, PTM_XL, OP_LSR, 4),
    PTM_SET(PTM_XH, PTM_XH, OP_LSL, 4),
    PTM_SET(PTM_XH, PTM_XH, OP_LSR, 4),
    /* 12..14, P27: a half into the whole register, 0x00001234 for XH when it is
       moved down and extended with zeros; XH + 0xffff then gives 0x00001233. */
    PTM_SET(PTM_X, PTM_XH, OP_ADD, 0),
    PTM_SET(PTM_X, PTM_XL, OP_ADD, 0),
    PTM_SET(PTM_X, PTM_XH, OP_ADD, 0xFFFF),
    /* 15..17, P27: a 32 bit register into a half; bits 15..0 of the result go
       to the half when XH = X + 1 from 0x1234ffff leaves X = 0x0000ffff. */
    PTM_SET(PTM_XL, PTM_Y, OP_ADD, 0),
    PTM_SET(PTM_XH, PTM_Y, OP_ADD, 0),
    PTM_SET(PTM_XH, PTM_X, OP_ADD, 0x0001),
    /* 18..21, P27: a half and a 16 bit register, and one half into the other. */
    PTM_SET(PTM_A, PTM_XH, OP_ADD, 0),
    PTM_SET(PTM_XH, PTM_A, OP_ADD, 0),
    PTM_SET(PTM_XL, PTM_B, OP_XOR, 0),
    PTM_SET(PTM_XL, PTM_XH, OP_ADD, 0),
    /* 22..23, P27: the halves of Y behave as those of X. */
    PTM_SET(PTM_YL, PTM_YL, OP_ADD, 0x0001),
    PTM_SET(PTM_YH, PTM_YH, OP_LSR, 4),
    /* 24..28, P28: a 32 bit value into A or B.  X >> 16 gives A = 0x1234 when
       the operation is done on 32 bits and the result cut, 0 when the source
       is cut first. */
    PTM_SET(PTM_A, PTM_X, OP_ADD, 0),
    PTM_SET(PTM_B, PTM_Y, OP_XOR, 0x00FF),
    PTM_SET(PTM_A, PTM_X, OP_LSR, 16),
    PTM_SET(PTM_B, PTM_Y, OP_LSR, 4),
    PTM_SET(PTM_A, PTM_X, OP_AND, 0x0F0F),
    /* 29..30, P10: NOP.  X = 0x11111111 kept, 0x22222222 copied from Y, or
       0x00003333 the immediate. */
    PTM_SET(PTM_X, PTM_Y, OP_NOP, 0x3333),
    PTM_SET(PTM_A, PTM_B, OP_NOP, 0x3333),
    /* 31..37, P10: REV32 / REV16 / REV8 of 0x12345678.  REV32: 0x1e6a2c48
       reverses the bits, 0x78563412 the bytes.  REV16: 0x34127856 swaps the
       bytes of each half, 0x2c481e6a reverses the bits of each half, 0x56781234
       swaps the halves.  REV8: 0x482c6a1e reverses the bits of each byte. */
    PTM_SET(PTM_X, PTM_Y, OP_REV32, 0),
    PTM_SET(PTM_X, PTM_Y, OP_REV32, 0xFFFF),
    PTM_SET(PTM_X, PTM_Y, OP_REV16, 0),
    PTM_SET(PTM_X, PTM_Y, OP_REV8, 0),
    PTM_SET(PTM_A, PTM_B, OP_REV16, 0),
    PTM_SET(PTM_A, PTM_B, OP_REV8, 0),
    PTM_SET(PTM_A, PTM_B, OP_REV32, 0),
    /* 38..44, P10: ACCUM.  From X = 0x00010000, Y = 0x00000100, imm 1:
       0x00010101 is X + Y + imm, 0x00010100 X + Y, 0x00010001 X + imm,
       0x00000101 Y + imm.  X = 3, Y = 0x0f0f0f0f, imm 0 tells a sum
       (0x0f0f0f12) from a count of the bits of Y (16, or 19 added to X). */
    PTM_SET(PTM_X, PTM_Y, OP_ACCUM, 0x0001),
    PTM_SET(PTM_X, PTM_Y, OP_ACCUM, 0x0000),
    PTM_SET(PTM_X, PTM_Y, OP_ACCUM, 0xFFFF),
    PTM_SET(PTM_X, PTM_X, OP_ACCUM, 0x0001),
    PTM_SET(PTM_X, PTM_Y, OP_ACCUM, 0x0000),
    PTM_SET(PTM_A, PTM_B, OP_ACCUM, 0x0001),
    PTM_SET(PTM_X, PTM_ZERO, OP_ACCUM, 0x0007),
    /* 45..46, P29: a decrement of a half by EQDEC / NEQDEC; the JMP goes to
       the next word either way.  XL from 0 gives X = 0x1234ffff when the
       borrow stays in the half. */
    PTM_JMP(1, PTM_XL, JMP_NEQDEC, PTM_ZERO, 0),
    PTM_JMP(1, PTM_XH, JMP_NEQDEC, PTM_ZERO, 0),
    /* 47..50, P10: the widths of ACCUM.  0xffffffff + 2 gives 1 when the sum
       wraps at 32 bits; X + A from 0xffff0000 and 0xffff gives 0xffffffff when
       A is extended with zeros; A + X from 1 and 0x0001ffff gives 0 when the
       sum is cut to 16 bits; XL + YL from 0xffff and 1 gives 0x12340000 when
       the carry stays in the half. */
    PTM_SET(PTM_X, PTM_Y, OP_ACCUM, 0),
    PTM_SET(PTM_X, PTM_A, OP_ACCUM, 0),
    PTM_SET(PTM_A, PTM_X, OP_ACCUM, 0),
    PTM_SET(PTM_XL, PTM_YL, OP_ACCUM, 0),
};

/* P29: whether EQDEC / NEQDEC compare and decrement a half or a 32 bit
   register.  The JMP skips the SET when it is taken, so B = 1 when it is not.
   From XL = 5: B = 0 and X = 0x12340004 when NEQDEC compares XL with ZERO and
   decrements it; from XL = 0: B = 1, and X = 0x1234ffff when it decrements. */
static const uint32_t s_dec_xl_code[] =
{
    PTM_JMP(2, PTM_XL, JMP_NEQDEC, PTM_ZERO, 0),
    PTM_SET(PTM_B, PTM_ZERO, OP_OR, 0x0001),
    PTM_WAIT(0, 0, 0),
};

static const uint32_t s_dec_yh_code[] =
{
    PTM_JMP(2, PTM_YH, JMP_EQDEC, PTM_ZERO, 0),
    PTM_SET(PTM_B, PTM_ZERO, OP_OR, 0x0001),
    PTM_WAIT(0, 0, 0),
};

static const uint32_t s_dec_x_code[] =
{
    PTM_JMP(2, PTM_X, JMP_NEQDEC, PTM_ZERO, 0),
    PTM_SET(PTM_B, PTM_ZERO, OP_OR, 0x0001),
    PTM_WAIT(0, 0, 0),
};

static const uint32_t s_dec_y_code[] =
{
    PTM_JMP(2, PTM_Y, JMP_EQDEC, PTM_ZERO, 0),
    PTM_SET(PTM_B, PTM_ZERO, OP_OR, 0x0001),
    PTM_WAIT(0, 0, 0),
};

/* P10: two ACCUMs in a row, which tell an operation of its operands from one
   that keeps a state of its own between instructions. */
static const uint32_t s_accum2_code[] =
{
    PTM_SET(PTM_X, PTM_Y, OP_ACCUM, 0x0001),
    PTM_SET(PTM_X, PTM_Y, OP_ACCUM, 0x0001),
    PTM_WAIT(0, 0, 0),
};

/* P29: equality of a half with a half, with A, with Y and with ZERO.  Each
   JMP skips its SET when the two differ, so bit n of B is set when the
   comparison n found them equal:
     bit 0  XL == XH     bit 1  XL == A     bit 2  XH == A
     bit 3  XL == Y      bit 4  XH == Y     bit 5  YL == A
     bit 6  YH == ZERO
   With X = 0x12341234, Y = 0x00001234, A = 0x1234, B = 0x7f when a half is a
   16 bit value, bits 31..16 moved down for XH and YH, extended with zeros
   next to 32 bits.  With X = 0x56781234, Y = 0x00005678, A = 0x1234 the same
   reading gives 0x52. */
static const uint32_t s_cmp_eq_code[] =
{
    PTM_JMP(2, PTM_XL, JMP_NEQ, PTM_XH, 0),
    PTM_SET(PTM_B, PTM_B, OP_OR, 0x0001),
    PTM_JMP(2, PTM_XL, JMP_NEQ, PTM_A, 0),
    PTM_SET(PTM_B, PTM_B, OP_OR, 0x0002),
    PTM_JMP(2, PTM_XH, JMP_NEQ, PTM_A, 0),
    PTM_SET(PTM_B, PTM_B, OP_OR, 0x0004),
    PTM_JMP(2, PTM_XL, JMP_NEQ, PTM_Y, 0),
    PTM_SET(PTM_B, PTM_B, OP_OR, 0x0008),
    PTM_JMP(2, PTM_XH, JMP_NEQ, PTM_Y, 0),
    PTM_SET(PTM_B, PTM_B, OP_OR, 0x0010),
    PTM_JMP(2, PTM_YL, JMP_NEQ, PTM_A, 0),
    PTM_SET(PTM_B, PTM_B, OP_OR, 0x0020),
    PTM_JMP(2, PTM_YH, JMP_NEQ, PTM_ZERO, 0),
    PTM_SET(PTM_B, PTM_B, OP_OR, 0x0040),
    PTM_WAIT(0, 0, 0),
};

/* P29: GT / LT with halves.  Each JMP skips its SET when it is taken, so bit
   n of B is set when the comparison n does not hold:
     bit 0  XH > XL      bit 1  XL < A      bit 2  XH > Y      bit 3  XL > ZERO
   With X = 0xffff0001, Y = 0x00010000, A = 2, B = 0x04 when the halves are
   unsigned 16 bit values that meet 32 bits extended with zeros. */
static const uint32_t s_cmp_gt_code[] =
{
    PTM_JMP(2, PTM_XH, JMP_GT, PTM_XL, 0),
    PTM_SET(PTM_B, PTM_B, OP_OR, 0x0001),
    PTM_JMP(2, PTM_XL, JMP_LT, PTM_A, 0),
    PTM_SET(PTM_B, PTM_B, OP_OR, 0x0002),
    PTM_JMP(2, PTM_XH, JMP_GT, PTM_Y, 0),
    PTM_SET(PTM_B, PTM_B, OP_OR, 0x0004),
    PTM_JMP(2, PTM_XL, JMP_GT, PTM_ZERO, 0),
    PTM_SET(PTM_B, PTM_B, OP_OR, 0x0008),
    PTM_WAIT(0, 0, 0),
};

/**
 * @brief  Load a program, write the entry values, run it to its end and print X, Y, A and B.
 * @param  code  Instruction words; the last one is the end word
 * @param  words Number of words, 2..16
 * @param  x     Entry value of X; y, a and b likewise
 * @param  label Probe and the entry values it uses
 */
static void alu_run(const uint32_t *code, uint32_t words, uint32_t x, uint32_t y, uint32_t a, uint32_t b,
                    const char *label)
{
    const probe_words_t prog = {code, words, &s_alu_cfg[words - 2U], &s_alu_io};

    if (probe_claim_words(&prog) != RT_EOK)
    {
        rt_kprintf("%s: no reading\n", label);
        return;
    }
    (void)HAL_PTM_CoreSetReg(&g_probe_core, PTM_REG_X, x);
    (void)HAL_PTM_CoreSetReg(&g_probe_core, PTM_REG_Y, y);
    (void)HAL_PTM_CoreSetReg(&g_probe_core, PTM_REG_A, a);
    (void)HAL_PTM_CoreSetReg(&g_probe_core, PTM_REG_B, b);
    if (probe_run_to_end() == RT_EOK)
    {
        rt_kprintf("%s: X = 0x%08x, Y = 0x%08x, A = 0x%04x, B = 0x%04x\n", label,
                   (unsigned)HAL_PTM_CoreGetReg(&g_probe_core, PTM_REG_X),
                   (unsigned)HAL_PTM_CoreGetReg(&g_probe_core, PTM_REG_Y),
                   (unsigned)HAL_PTM_CoreGetReg(&g_probe_core, PTM_REG_A),
                   (unsigned)HAL_PTM_CoreGetReg(&g_probe_core, PTM_REG_B));
    }
    else
    {
        rt_kprintf("%s: no reading\n", label);
    }
    probe_release();
}

/**
 * @brief  Run instruction @p index of s_one_code followed by the end word.
 * @param  index Instruction
 * @param  x     Entry value of X; y, a and b likewise
 * @param  label Probe and the entry values it uses
 */
static void alu_one(uint32_t index, uint32_t x, uint32_t y, uint32_t a, uint32_t b, const char *label)
{
    uint32_t code[2];

    code[0] = s_one_code[index];
    code[1] = s_end_code[0];
    alu_run(code, 2U, x, y, a, b, label);
}

void probe_alu(void)
{
    rt_kprintf("\n[5] operations: half registers, 16 bits next to 32, NOP, ACCUM, REV\n");

    alu_one(0U, 0x1234FFFFU, 0U, 0U, 0U, "P27 set XL = XL + 0x0001, X = 0x1234ffff");
    alu_one(1U, 0x12340000U, 0U, 0U, 0U, "P27 set XL = XL + 0xffff, X = 0x12340000");
    alu_one(2U, 0xFFFF1234U, 0U, 0U, 0U, "P27 set XH = XH + 0x0001, X = 0xffff1234");
    alu_one(3U, 0x00005678U, 0U, 0U, 0U, "P27 set XH = XH + 0xffff, X = 0x00005678");
    alu_one(4U, 0x12345678U, 0U, 0U, 0U, "P27 set XL = XL & 0x0f0f, X = 0x12345678");
    alu_one(5U, 0x12345678U, 0U, 0U, 0U, "P27 set XH = XH & 0x0f0f, X = 0x12345678");
    alu_one(6U, 0x12345678U, 0U, 0U, 0U, "P27 set XH = XH ^ 0x00ff, X = 0x12345678");
    alu_one(7U, 0x12345678U, 0U, 0U, 0U, "P27 set XH = XH | 0x8000, X = 0x12345678");
    alu_one(8U, 0x12345678U, 0U, 0U, 0U, "P27 set XL = XL << 4, X = 0x12345678");
    alu_one(9U, 0x12345678U, 0U, 0U, 0U, "P27 set XL = XL >> 4, X = 0x12345678");
    alu_one(10U, 0x12345678U, 0U, 0U, 0U, "P27 set XH = XH << 4, X = 0x12345678");
    alu_one(11U, 0x12345678U, 0U, 0U, 0U, "P27 set XH = XH >> 4, X = 0x12345678");
    alu_one(12U, 0x12345678U, 0U, 0U, 0U, "P27 set X = XH + 0, X = 0x12345678");
    alu_one(13U, 0x12345678U, 0U, 0U, 0U, "P27 set X = XL + 0, X = 0x12345678");
    alu_one(14U, 0x12345678U, 0U, 0U, 0U, "P27 set X = XH + 0xffff, X = 0x12345678");
    alu_one(15U, 0x11111111U, 0x12345678U, 0U, 0U, "P27 set XL = Y + 0, X = 0x11111111, Y = 0x12345678");
    alu_one(16U, 0x11111111U, 0x12345678U, 0U, 0U, "P27 set XH = Y + 0, X = 0x11111111, Y = 0x12345678");
    alu_one(17U, 0x1234FFFFU, 0U, 0U, 0U, "P27 set XH = X + 0x0001, X = 0x1234ffff");
    alu_one(18U, 0x12345678U, 0U, 0U, 0U, "P27 set A = XH + 0, X = 0x12345678");
    alu_one(19U, 0x12345678U, 0U, 0xBEEFU, 0U, "P27 set XH = A + 0, X = 0x12345678, A = 0xbeef");
    alu_one(20U, 0x12345678U, 0U, 0U, 0xBEEFU, "P27 set XL = B ^ 0, X = 0x12345678, B = 0xbeef");
    alu_one(21U, 0x12345678U, 0U, 0U, 0U, "P27 set XL = XH + 0, X = 0x12345678");
    alu_one(22U, 0U, 0x1234FFFFU, 0U, 0U, "P27 set YL = YL + 0x0001, Y = 0x1234ffff");
    alu_one(23U, 0U, 0x12345678U, 0U, 0U, "P27 set YH = YH >> 4, Y = 0x12345678");
    alu_one(24U, 0x12345678U, 0U, 0U, 0U, "P28 set A = X + 0, X = 0x12345678");
    alu_one(25U, 0U, 0x12345678U, 0U, 0U, "P28 set B = Y ^ 0x00ff, Y = 0x12345678");
    alu_one(26U, 0x12345678U, 0U, 0U, 0U, "P28 set A = X >> 16, X = 0x12345678");
    alu_one(27U, 0U, 0x12345678U, 0U, 0U, "P28 set B = Y >> 4, Y = 0x12345678");
    alu_one(28U, 0x12345678U, 0U, 0U, 0U, "P28 set A = X & 0x0f0f, X = 0x12345678");
    alu_one(29U, 0x11111111U, 0x22222222U, 0U, 0U, "P10 set X = Y nop 0x3333, X = 0x11111111, Y = 0x22222222");
    alu_one(30U, 0U, 0U, 0x1111U, 0x2222U, "P10 set A = B nop 0x3333, A = 0x1111, B = 0x2222");
    alu_one(31U, 0U, 0x12345678U, 0U, 0U, "P10 set X = Y rev32 0, Y = 0x12345678");
    alu_one(32U, 0U, 0x12345678U, 0U, 0U, "P10 set X = Y rev32 0xffff, Y = 0x12345678");
    alu_one(33U, 0U, 0x12345678U, 0U, 0U, "P10 set X = Y rev16 0, Y = 0x12345678");
    alu_one(34U, 0U, 0x12345678U, 0U, 0U, "P10 set X = Y rev8 0, Y = 0x12345678");
    alu_one(35U, 0U, 0U, 0U, 0x1234U, "P10 set A = B rev16 0, B = 0x1234");
    alu_one(36U, 0U, 0U, 0U, 0x1234U, "P10 set A = B rev8 0, B = 0x1234");
    alu_one(37U, 0U, 0U, 0U, 0x1234U, "P10 set A = B rev32 0, B = 0x1234");
    alu_one(38U, 0x00010000U, 0x00000100U, 0U, 0U, "P10 set X = Y accum 0x0001, X = 0x00010000, Y = 0x00000100");
    alu_one(39U, 0x00010000U, 0x00000100U, 0U, 0U, "P10 set X = Y accum 0x0000, X = 0x00010000, Y = 0x00000100");
    alu_one(40U, 0x00010000U, 0x00000100U, 0U, 0U, "P10 set X = Y accum 0xffff, X = 0x00010000, Y = 0x00000100");
    alu_one(41U, 0x00000005U, 0U, 0U, 0U, "P10 set X = X accum 0x0001, X = 0x00000005");
    alu_one(42U, 0x00000003U, 0x0F0F0F0FU, 0U, 0U, "P10 set X = Y accum 0x0000, X = 0x00000003, Y = 0x0f0f0f0f");
    alu_one(43U, 0U, 0U, 0x0100U, 0x0010U, "P10 set A = B accum 0x0001, A = 0x0100, B = 0x0010");
    alu_one(44U, 0x00000100U, 0U, 0U, 0U, "P10 set X = ZERO accum 0x0007, X = 0x00000100");
    alu_run(s_accum2_code, sizeof(s_accum2_code) / sizeof(s_accum2_code[0]), 0x00010000U, 0x00000100U, 0U, 0U,
            "P10 set X = Y accum 0x0001 twice, X = 0x00010000, Y = 0x00000100");
    alu_one(47U, 0xFFFFFFFFU, 0x00000002U, 0U, 0U, "P10 set X = Y accum 0, X = 0xffffffff, Y = 0x00000002");
    alu_one(48U, 0xFFFF0000U, 0U, 0xFFFFU, 0U, "P10 set X = A accum 0, X = 0xffff0000, A = 0xffff");
    alu_one(49U, 0x0001FFFFU, 0U, 0x0001U, 0U, "P10 set A = X accum 0, X = 0x0001ffff, A = 0x0001");
    alu_one(50U, 0x1234FFFFU, 0x00000001U, 0U, 0U, "P10 set XL = YL accum 0, X = 0x1234ffff, Y = 0x00000001");
    alu_one(45U, 0x12340000U, 0U, 0U, 0U, "P29 jmp XL != ZERO with decrement, X = 0x12340000");
    alu_one(46U, 0x00005678U, 0U, 0U, 0U, "P29 jmp XH != ZERO with decrement, X = 0x00005678");
    alu_run(s_dec_xl_code, sizeof(s_dec_xl_code) / sizeof(s_dec_xl_code[0]), 0x12340005U, 0U, 0U, 0U,
            "P29 jmp XL != ZERO with decrement, else B = 1, X = 0x12340005");
    alu_run(s_dec_xl_code, sizeof(s_dec_xl_code) / sizeof(s_dec_xl_code[0]), 0x12340000U, 0U, 0U, 0U,
            "P29 jmp XL != ZERO with decrement, else B = 1, X = 0x12340000");
    alu_run(s_dec_yh_code, sizeof(s_dec_yh_code) / sizeof(s_dec_yh_code[0]), 0U, 0x00005678U, 0U, 0U,
            "P29 jmp YH == ZERO with decrement, else B = 1, Y = 0x00005678");
    alu_run(s_dec_x_code, sizeof(s_dec_x_code) / sizeof(s_dec_x_code[0]), 0x00010000U, 0U, 0U, 0U,
            "P29 jmp X != ZERO with decrement, else B = 1, X = 0x00010000");
    alu_run(s_dec_y_code, sizeof(s_dec_y_code) / sizeof(s_dec_y_code[0]), 0U, 0x00000000U, 0U, 0U,
            "P29 jmp Y == ZERO with decrement, else B = 1, Y = 0x00000000");
    alu_run(s_cmp_eq_code, sizeof(s_cmp_eq_code) / sizeof(s_cmp_eq_code[0]), 0x12341234U, 0x00001234U, 0x1234U, 0U,
            "P29 equal bits, X = 0x12341234, Y = 0x00001234, A = 0x1234");
    alu_run(s_cmp_eq_code, sizeof(s_cmp_eq_code) / sizeof(s_cmp_eq_code[0]), 0x56781234U, 0x00005678U, 0x1234U, 0U,
            "P29 equal bits, X = 0x56781234, Y = 0x00005678, A = 0x1234");
    alu_run(s_cmp_gt_code, sizeof(s_cmp_gt_code) / sizeof(s_cmp_gt_code[0]), 0xFFFF0001U, 0x00010000U, 0x0002U, 0U,
            "P29 bits not taken, X = 0xffff0001, Y = 0x00010000, A = 0x0002");
}
