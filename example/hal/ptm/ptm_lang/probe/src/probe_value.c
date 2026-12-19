/*
 * SPDX-FileCopyrightText: 2026 HalfSweet
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Probes read from the registers after one run of a program that ends.
 *
 * The CPU writes the entry values <UNIT>_<register>_ENTRY after the load, whose
 * core reset clears X, Y, A and B, and before the start.  The comment of each
 * .ptm says what each reading of its open point gives.
 */
#include "probe.h"
#include "dec.ptm.h"
#include "compare.ptm.h"
#include "add.ptm.h"
#include "logic.ptm.h"
#include "logic2.ptm.h"
#include "widen.ptm.h"
#include "halves.ptm.h"
#include "toggle.ptm.h"
#include "drive.ptm.h"

#define LOGIC_Y_ENTRY           0xFFFFFFFFU
#define LOGIC2_Y_ENTRY          0xFFFFFFFFU
#define WIDEN_X_ENTRY           0x12345678U
#define WIDEN_Y_ENTRY           0x0000FFFFU
#define HALVES_X_ENTRY          0x12345678U
#define HALVES_Y_ENTRY          0x12345678U
#define TOGGLE_DO_ENTRY         0x0080U
#define TOGGLE_DOE_ENTRY        0x0080U
#define TOGGLE_LOW_DO_ENTRY     0x0000U
#define TOGGLE_LOW_DOE_ENTRY    0x0080U
#define RELEASED_DO_ENTRY       0x0080U
#define RELEASED_DOE_ENTRY      0x0000U
#define DRIVE_DO_ENTRY          0x0050U
#define DRIVE_DOE_ENTRY         0x0000U
#define DRIVE_WORD              0x00000001U
#define SHIFT_X_ENTRY           0x12345678U
#define SHIFT_Y_ENTRY           0x12345678U

static const PTM_IoFifoInitTypeDef s_no_io = {0};
static const uint32_t s_drive_word = DRIVE_WORD;

/* P23, where the upper half of a logic operation with an immediate comes from
   when the source and the destination differ.  Y is written before the start.
     Y = X & 0x0f0f, X = 0x12345678, Y = 0xffffffff before:
       0x12340608 when the upper half comes from the source;
       0xffff0608 when the destination keeps its own.
     Y = A & 0x0f0f, A = 0xffff, Y = 0xffffffff before:
       0x00000f0f when it comes from the source, extended with zeros;
       0xffff0f0f when the destination keeps its own.
     Y = X | 0x8000, X = 0x12345678, Y = 0 before:
       0x1234d678 from the source; 0x0000d678 kept from the destination.
   The language has no way to write the result of the second reading, so the
   SETs are written with the macros. */
static const uint32_t s_and_x_code[] =
{
    PTM_SET(PTM_Y, PTM_X, OP_AND, 0x0F0F),
    PTM_WAIT(0, 0, 0),
};

static const uint32_t s_and_a_code[] =
{
    PTM_SET(PTM_Y, PTM_A, OP_AND, 0x0F0F),
    PTM_WAIT(0, 0, 0),
};

static const uint32_t s_or_x_code[] =
{
    PTM_SET(PTM_Y, PTM_X, OP_OR, 0x8000),
    PTM_WAIT(0, 0, 0),
};

static const PTM_CoreCfgTypeDef s_one_cfg =
{
    .psc  = 0U,
    .rep  = 0U,
    .end0 = 1U,
    .end1 = 0U,
};

/* P6: a JMP at the end address whose condition holds.  X counts up to A = 3:
     X = 1 when the end test wins and the task ends after the first pass;
     X = 3 when the jump wins and the task ends at the first JMP not taken. */
static const uint32_t s_end_jmp_code[] =
{
    PTM_SET(PTM_A, PTM_ZERO, OP_ADD, 3),
    PTM_SET(PTM_X, PTM_X, OP_ADD, 1),
    PTM_JMP(-1, PTM_X, JMP_NEQ, PTM_A, 0),
};

static const PTM_CoreCfgTypeDef s_end_jmp_cfg =
{
    .psc  = 0U,
    .rep  = 0U,
    .end0 = 2U,
    .end1 = 0U,
};

/* U2, recorded only: LSL and LSR of SHIFT_X_ENTRY / SHIFT_Y_ENTRY by 32 and 33.
   0 when a shift of 32 or more clears the register; the entry itself after 32,
   and 0x2468acf0 / 0x091a2b3c after 33, when only the low 5 bits count. */
static const uint32_t s_shift32_code[] =
{
    PTM_SET(PTM_X, PTM_X, OP_LSL, 32),
    PTM_SET(PTM_Y, PTM_Y, OP_LSR, 32),
    PTM_WAIT(0, 0, 0),
};

static const uint32_t s_shift33_code[] =
{
    PTM_SET(PTM_X, PTM_X, OP_LSL, 33),
    PTM_SET(PTM_Y, PTM_Y, OP_LSR, 33),
    PTM_WAIT(0, 0, 0),
};

static const PTM_CoreCfgTypeDef s_shift_cfg =
{
    .psc  = 0U,
    .rep  = 0U,
    .end0 = 2U,
    .end1 = 0U,
};

/**
 * @brief  Claim the core and load a program.
 * @param  load Load function of the program
 * @param  what Probe, printed when there is no reading
 * @retval RT_EOK when the program is loaded; the core stays claimed
 */
static rt_err_t value_start(probe_load_t load, const char *what)
{
    if (probe_claim(load) != RT_EOK)
    {
        rt_kprintf("%s: no reading\n", what);
        return -RT_ERROR;
    }

    return RT_EOK;
}

/**
 * @brief  Run the loaded program to its end.
 * @param  what Probe, printed when there is no reading
 * @retval RT_EOK when the task completed; otherwise the core is released
 */
static rt_err_t value_run(const char *what)
{
    if (probe_run_to_end() != RT_EOK)
    {
        rt_kprintf("%s: no reading\n", what);
        probe_release();
        return -RT_ERROR;
    }

    return RT_EOK;
}

/**
 * @brief  Read a register of the probe core.
 * @param  which Register
 * @retval Its value
 */
static uint32_t reg(PTM_RegTypeDef which)
{
    return HAL_PTM_CoreGetReg(&g_probe_core, which);
}

static void probe_dec(void)
{
    if ((value_start(ptmp_dec_load, "P2") != RT_EOK) || (value_run("P2") != RT_EOK))
    {
        return;
    }
    rt_kprintf("P2 eqdec not taken, A = 5: A = 0x%04x\n", (unsigned)reg(PTM_REG_A));
    rt_kprintf("P2 neqdec not taken, B = 0: B = 0x%04x\n", (unsigned)reg(PTM_REG_B));
    probe_release();
}

static void probe_compare(void)
{
    if ((value_start(ptmp_compare_load, "P3") != RT_EOK) || (value_run("P3") != RT_EOK))
    {
        return;
    }
    rt_kprintf("P3 gt/lt taken bits: X = 0x%x\n", (unsigned)reg(PTM_REG_X));
    probe_release();
}

static void probe_add(void)
{
    if ((value_start(ptmp_add_load, "P10") != RT_EOK) || (value_run("P10") != RT_EOK))
    {
        return;
    }
    rt_kprintf("P10 add 0xffff to X = 0: X = 0x%08x\n", (unsigned)reg(PTM_REG_X));
    probe_release();
}

static void probe_logic(void)
{
    if (value_start(ptmp_logic_load, "P23") != RT_EOK)
    {
        return;
    }
    (void)HAL_PTM_CoreSetReg(&g_probe_core, PTM_REG_Y, LOGIC_Y_ENTRY);
    if (value_run("P23") != RT_EOK)
    {
        return;
    }
    rt_kprintf("P23 xor 0x8000 into X = 0: X = 0x%08x\n", (unsigned)reg(PTM_REG_X));
    rt_kprintf("P23 and 0x8000 into Y = 0x%08x: Y = 0x%08x\n", (unsigned)LOGIC_Y_ENTRY,
               (unsigned)reg(PTM_REG_Y));
    probe_release();

    if (value_start(ptmp_logic2_load, "P23") != RT_EOK)
    {
        return;
    }
    (void)HAL_PTM_CoreSetReg(&g_probe_core, PTM_REG_Y, LOGIC2_Y_ENTRY);
    if (value_run("P23") != RT_EOK)
    {
        return;
    }
    rt_kprintf("P23 or 0x8000 into X = 0: X = 0x%08x\n", (unsigned)reg(PTM_REG_X));
    rt_kprintf("P23 and 0x0f0f into Y = 0x%08x: Y = 0x%08x\n", (unsigned)LOGIC2_Y_ENTRY,
               (unsigned)reg(PTM_REG_Y));
    probe_release();
}

static void probe_widen(void)
{
    if (value_start(ptmp_widen_load, "P26") != RT_EOK)
    {
        return;
    }
    (void)HAL_PTM_CoreSetReg(&g_probe_core, PTM_REG_X, WIDEN_X_ENTRY);
    (void)HAL_PTM_CoreSetReg(&g_probe_core, PTM_REG_Y, WIDEN_Y_ENTRY);
    if (value_run("P26") != RT_EOK)
    {
        return;
    }
    rt_kprintf("P26 set X = A = 0xffff, X = 0x%08x before: X = 0x%08x\n", (unsigned)WIDEN_X_ENTRY,
               (unsigned)reg(PTM_REG_X));
    rt_kprintf("P26 A == Y taken bits, Y = 0x0000ffff then 0xffffffff: B = 0x%04x\n", (unsigned)reg(PTM_REG_B));
    probe_release();
}

static void probe_halves(void)
{
    if (value_start(ptmp_halves_load, "P10") != RT_EOK)
    {
        return;
    }
    (void)HAL_PTM_CoreSetReg(&g_probe_core, PTM_REG_X, HALVES_X_ENTRY);
    (void)HAL_PTM_CoreSetReg(&g_probe_core, PTM_REG_Y, HALVES_Y_ENTRY);
    if (value_run("P10") != RT_EOK)
    {
        return;
    }
    rt_kprintf("P10 write XL = 0xabcd, X = 0x%08x before: X = 0x%08x\n", (unsigned)HALVES_X_ENTRY,
               (unsigned)reg(PTM_REG_X));
    rt_kprintf("P10 write YH = 0xabcd, Y = 0x%08x before: Y = 0x%08x\n", (unsigned)HALVES_Y_ENTRY,
               (unsigned)reg(PTM_REG_Y));
    probe_release();
}

/**
 * @brief  P23: one logic SET from a source register into Y, which is written first.
 * @param  code   s_and_x_code, s_and_a_code or s_or_x_code
 * @param  src    Source register of the SET
 * @param  source Value written to it
 * @param  before Value written to Y
 * @param  label  Probe and what it does
 */
static void probe_logic_source(const uint32_t *code, PTM_RegTypeDef src, uint32_t source, uint32_t before,
                               const char *label)
{
    const probe_words_t prog = {code, 2U, &s_one_cfg, &s_no_io};

    if (probe_claim_words(&prog) != RT_EOK)
    {
        rt_kprintf("%s: no reading\n", label);
        return;
    }
    (void)HAL_PTM_CoreSetReg(&g_probe_core, src, source);
    (void)HAL_PTM_CoreSetReg(&g_probe_core, PTM_REG_Y, before);
    if (value_run(label) != RT_EOK)
    {
        return;
    }
    rt_kprintf("%s, Y = 0x%08x before: Y = 0x%08x\n", label, (unsigned)before, (unsigned)reg(PTM_REG_Y));
    probe_release();
}

/** @brief P6: the end test against a JMP taken at the end address. */
static void probe_end_jmp(void)
{
    static const probe_words_t prog =
    {
        s_end_jmp_code, sizeof(s_end_jmp_code) / sizeof(s_end_jmp_code[0]), &s_end_jmp_cfg, &s_no_io
    };

    if (probe_claim_words(&prog) != RT_EOK)
    {
        rt_kprintf("P6: no reading\n");
        return;
    }
    if (value_run("P6") != RT_EOK)
    {
        return;
    }
    rt_kprintf("P6 jmp taken at END0 while X counts to A = 3: X = %u\n", (unsigned)reg(PTM_REG_X));
    probe_release();
}

/**
 * @brief  U2: shifts by 32 bits or more, recorded only.
 * @param  code   s_shift32_code or s_shift33_code
 * @param  amount Shift of the program, printed
 */
static void probe_wide_shift(const uint32_t *code, uint32_t amount)
{
    const probe_words_t prog = {code, 3U, &s_shift_cfg, &s_no_io};

    if (probe_claim_words(&prog) != RT_EOK)
    {
        rt_kprintf("U2: no reading\n");
        return;
    }
    (void)HAL_PTM_CoreSetReg(&g_probe_core, PTM_REG_X, SHIFT_X_ENTRY);
    (void)HAL_PTM_CoreSetReg(&g_probe_core, PTM_REG_Y, SHIFT_Y_ENTRY);
    if (value_run("U2") != RT_EOK)
    {
        return;
    }
    rt_kprintf("U2 lsl X / lsr Y by %u, both 0x%08x before: X = 0x%08x, Y = 0x%08x\n", (unsigned)amount,
               (unsigned)SHIFT_X_ENTRY, (unsigned)reg(PTM_REG_X), (unsigned)reg(PTM_REG_Y));
    probe_release();
}

/**
 * @brief  Run a program that drives channels, from a given DOR / DOER, and print both after it.
 * @param  load   Load function of the program
 * @param  mask   Channels of the program
 * @param  value  DOR bits of those channels before the start
 * @param  enable DOER bits of those channels before the start
 * @param  word   OFIFO word written before the start, NULL for none
 * @param  label  Probe and what it does
 */
static void probe_outputs(probe_load_t load, uint16_t mask, uint16_t value, uint16_t enable, const uint32_t *word,
                          const char *label)
{
    PTM_HandleTypeDef *hptm = HAL_PTM_GetHandle();
    uint16_t before_do;
    uint16_t before_doe;

    if (value_start(load, label) != RT_EOK)
    {
        return;
    }
    probe_set_outputs(mask, value, enable);
    if (word != NULL)
    {
        (void)HAL_PTM_CorePushOFifo(&g_probe_core, *word);
    }
    before_do = HAL_PTM_GetOutput(hptm);
    before_doe = HAL_PTM_GetOutputEnable(hptm);
    if (probe_run_to_end() == RT_EOK)
    {
        rt_kprintf("%s, DO = 0x%04x, DOE = 0x%04x before: DO = 0x%04x, DOE = 0x%04x\n", label, (unsigned)value,
                   (unsigned)enable, (unsigned)HAL_PTM_GetOutput(hptm), (unsigned)HAL_PTM_GetOutputEnable(hptm));
        rt_kprintf("    [read back before the start: DO = 0x%04x, DOE = 0x%04x]\n", (unsigned)before_do,
                   (unsigned)before_doe);
    }
    else
    {
        rt_kprintf("%s: no reading\n", label);
    }
    probe_clear_outputs(mask);
    probe_release();
}

void probe_value(void)
{
    rt_kprintf("\n[2] values: registers and outputs after one run\n");

    probe_dec();
    probe_compare();
    probe_add();
    probe_logic();
    probe_logic_source(s_and_x_code, PTM_REG_X, 0x12345678U, 0xFFFFFFFFU, "P23 set Y = X & 0x0f0f, X = 0x12345678");
    probe_logic_source(s_and_a_code, PTM_REG_A, 0xFFFFU, 0xFFFFFFFFU, "P23 set Y = A & 0x0f0f, A = 0xffff");
    probe_logic_source(s_or_x_code, PTM_REG_X, 0x12345678U, 0U, "P23 set Y = X | 0x8000, X = 0x12345678");
    probe_widen();
    probe_halves();
    probe_outputs(ptmp_toggle_load, PTMP_TOGGLE_OUT_CHANNELS, TOGGLE_DO_ENTRY, TOGGLE_DOE_ENTRY, NULL,
                  "P9 out_r on CH7");
    /* toggle.ptm from CH7 low: DO = 0x0080 when _R inverts the output value,
       DO = 0x0000 when it drives the channel low. */
    probe_outputs(ptmp_toggle_load, PTMP_TOGGLE_OUT_CHANNELS, TOGGLE_LOW_DO_ENTRY, TOGGLE_LOW_DOE_ENTRY, NULL,
                  "P9 out_r on CH7");
    probe_outputs(ptmp_drive_load, PTMP_DRIVE_OUT_CHANNELS, DRIVE_DO_ENTRY, DRIVE_DOE_ENTRY, NULL,
                  "P25 shift CH4, high CH5, low CH6");
    /* drive.ptm with DRIVE_WORD written before the start, so that the shift
       moves out bit 0 of a known word: DO = 0x0030 when CH4 carries it. */
    probe_outputs(ptmp_drive_load, PTMP_DRIVE_OUT_CHANNELS, DRIVE_DO_ENTRY, DRIVE_DOE_ENTRY, &s_drive_word,
                  "P25 shift 0x00000001 to CH4, high CH5, low CH6");
    /* toggle.ptm on a disabled channel: DO = 0x0000, DOE = 0x0000 when _R leaves
       the output enable; DOE = 0x0080 when it enables the channel. */
    probe_outputs(ptmp_toggle_load, PTMP_TOGGLE_OUT_CHANNELS, RELEASED_DO_ENTRY, RELEASED_DOE_ENTRY, NULL,
                  "P25 out_r on CH7");
    probe_end_jmp();
    probe_wide_shift(s_shift32_code, 32U);
    probe_wide_shift(s_shift33_code, 33U);
}
