/*
 * SPDX-FileCopyrightText: 2026 HalfSweet
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Probes of the output path: the capacity of the OFIFO, when a word moves from
 * the OFIFO to X, what OLIMIT = 0 counts, whether a SET of X reloads the count
 * of bits left (P12) and what the extra shift moves in (P19).
 *
 * The programs are written with the ptm_ins.h macros: they shift out with no
 * single output action and read X, which the PTM language does not give a
 * name while a shift channel holds it.  Most start with a WAIT of
 * XFER_START_DLY ticks, about 8 us, in which the CPU writes their words; the
 * CPU holds its interrupts off from the start to its last write, so that the
 * writes fit in the WAIT however busy the system is.
 * Every shift goes to CH8..15 (OBASE = 8), which this board does not route to
 * a pad.
 */
#include "rthw.h"
#include "probe.h"

/** Ticks the programs wait before their first shift, for the CPU to write the OFIFO. */
#define XFER_START_DLY          2000U

/** Channels of every shift here, OBASE = 8. */
#define XFER_CHANNELS           0xFF00U

/** Most words the capacity probe writes. */
#define XFER_MOST_WORDS         16U

/* Words the CPU writes, oldest first. */
static const uint32_t s_words[] =
{
    0x44332211U, 0x88776655U, 0xCCBBAA99U,
};

/* A core that runs and never touches X or the OFIFO.  The JMP is not at the
   end address, which keeps P6 out of it. */
static const uint32_t s_idle_code[] =
{
    PTM_WAIT(0, 0, 1000),
    PTM_JMP(-1, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_WAIT(0, 0, 0),
};

static const PTM_CoreCfgTypeDef s_idle_cfg =
{
    .psc  = 0U,
    .rep  = 0U,
    .end0 = 2U,
    .end1 = 0U,
};

/* The OFIFO alone and next to the IFIFO, with no automatic pop. */
static const PTM_IoFifoInitTypeDef s_manual_alone_io =
{
    .ofifo_en = 1U,
    .oauto    = 0U,
};

static const PTM_IoFifoInitTypeDef s_manual_shared_io =
{
    .ififo_en = 1U,
    .ofifo_en = 1U,
    .oauto    = 0U,
};

/* Automatic pop every 8 and every 32 bits (OLIMIT = 0). */
static const PTM_IoFifoInitTypeDef s_auto8_io =
{
    .ofifo_en = 1U,
    .oauto    = 1U,
    .obase    = 8U,
    .orsh     = 1U,
    .olimit   = 8U,
};

static const PTM_IoFifoInitTypeDef s_auto32_io =
{
    .ofifo_en = 1U,
    .oauto    = 1U,
    .obase    = 8U,
    .orsh     = 1U,
    .olimit   = 0U,
};

/* One shift of 8 bits after the start delay, then the core runs on without
   shifting.  The CPU writes s_words[0] before the shift and s_words[1] after
   it, once the count of bits left is 0 and the OFIFO empty:
     X = 0x88776655 and OEMPTY = 1 after the second word when a word that
     arrives while no bit is left goes to X at once;
     X unchanged and OEMPTY = 0 when it waits in the OFIFO for the next shift. */
static const uint32_t s_emptied_code[] =
{
    PTM_WAIT(0, 0, XFER_START_DLY),
    PTM_IO(IO_PUSH8, IO_NOP, IO_NOP, 0),
    PTM_WAIT(0, 0, 1000),
    PTM_JMP(-1, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_WAIT(0, 0, 0),
};

static const PTM_CoreCfgTypeDef s_emptied_cfg =
{
    .psc  = 0U,
    .rep  = 0U,
    .end0 = 4U,
    .end1 = 0U,
};

/* OLIMIT = 0: shifts of 8 bits of s_words[0] and s_words[1], which the CPU
   writes during the start delay; END0 = 3 ends after 3 shifts, 4 after 4.
     After 3: X = 0x00000044, the first word moved right by 24, when OLIMIT = 0
     counts 32 bits (HAL, PTM_IoFifoInitTypeDef.olimit);
     after 4: X = 0x88776655 when the count that reaches 0 reloads X at once,
     0x00000000 when the pop waits for the next shift. */
static const uint32_t s_four_code[] =
{
    PTM_WAIT(0, 0, XFER_START_DLY),
    PTM_IO(IO_PUSH8, IO_NOP, IO_NOP, 0),
    PTM_IO(IO_PUSH8, IO_NOP, IO_NOP, 0),
    PTM_IO(IO_PUSH8, IO_NOP, IO_NOP, 0),
    PTM_IO(IO_PUSH8, IO_NOP, IO_NOP, 0),
    PTM_WAIT(0, 0, 0),
};

static const PTM_CoreCfgTypeDef s_three_cfg =
{
    .psc  = 0U,
    .rep  = 0U,
    .end0 = 3U,
    .end1 = 0U,
};

static const PTM_CoreCfgTypeDef s_four_cfg =
{
    .psc  = 0U,
    .rep  = 0U,
    .end0 = 4U,
    .end1 = 0U,
};

/* P20, words written after the load, which ends with a core reset, and before
   the start; the first instruction shifts 8 bits out (pop every 8, not
   blocking).  One word, 0x44332211:
     before the start OEMPTY = 1, X = 0; after it DO = 0x0000 on CH8..15,
     X = 0, OUF = 1 when a core that is not started drops the write (HAL,
     HAL_PTM_CorePushOFifo());
     OEMPTY = 0, X = 0, then DO = 0x1100, X = 0x00443322 when the word waits in
     the OFIFO;
     OEMPTY = 1, X = 0x44332211, then the same DO and X when it goes to X at
     once, as it does on a running core.
   Two words: X = 0x88776655, OEMPTY = 1 at the end when both were kept (the
   reload after the last bit); X = 0, OUF = 1 when both were dropped. */
static const uint32_t s_first_shift_code[] =
{
    PTM_IO(IO_PUSH8, IO_NOP, IO_NOP, 0),
    PTM_WAIT(0, 0, 0),
};

static const PTM_CoreCfgTypeDef s_first_shift_cfg =
{
    .psc  = 0U,
    .rep  = 0U,
    .end0 = 1U,
    .end1 = 0U,
};

/* P12, output half: a pop every 16 bits; a shift of 8, X = 0x1234, a shift of 8.
   X at the end:
     0x88776655, the second word, when the SET leaves the 8 bits left, so that
     the second shift empties the count and X is reloaded at once, as P20 reads;
     0x00000012 when the SET reloads the count with 16;
     0x00887766 when the SET clears it, so that the second shift pops first. */
static const uint32_t s_reload_code[] =
{
    PTM_WAIT(0, 0, XFER_START_DLY),
    PTM_IO(IO_PUSH8, IO_NOP, IO_NOP, 0),
    PTM_SET(PTM_X, PTM_ZERO, OP_OR, 0x1234),
    PTM_IO(IO_PUSH8, IO_NOP, IO_NOP, 0),
    PTM_WAIT(0, 0, 0),
};

/* P12, the halves of X: s_reload_code with XL or XH written in place of X.
   After the first shift X = 0x00443322.  X at the end:
     0x88776655 when the write leaves the 8 bits left;
     0x00441234 >> 8 = 0x00004412 (XL) or 0x12343322 >> 8 = 0x00123433 (XH)
     when it reloads the count with 16;
     0x00887766 when it clears it. */
static const uint32_t s_reload_xl_code[] =
{
    PTM_WAIT(0, 0, XFER_START_DLY),
    PTM_IO(IO_PUSH8, IO_NOP, IO_NOP, 0),
    PTM_SET(PTM_XL, PTM_ZERO, OP_OR, 0x1234),
    PTM_IO(IO_PUSH8, IO_NOP, IO_NOP, 0),
    PTM_WAIT(0, 0, 0),
};

static const uint32_t s_reload_xh_code[] =
{
    PTM_WAIT(0, 0, XFER_START_DLY),
    PTM_IO(IO_PUSH8, IO_NOP, IO_NOP, 0),
    PTM_SET(PTM_XH, PTM_ZERO, OP_OR, 0x1234),
    PTM_IO(IO_PUSH8, IO_NOP, IO_NOP, 0),
    PTM_WAIT(0, 0, 0),
};

static const PTM_CoreCfgTypeDef s_reload_cfg =
{
    .psc  = 0U,
    .rep  = 0U,
    .end0 = 3U,
    .end1 = 0U,
};

static const PTM_IoFifoInitTypeDef s_auto16_io =
{
    .ofifo_en = 1U,
    .oauto    = 1U,
    .obase    = 8U,
    .orsh     = 1U,
    .olimit   = 16U,
};

/* P19: the CPU writes s_extra_word; the pop moves it right by OSHIFT = 4, and one
   shift of 1 bit follows.  X at the end:
     0x04000000 when the extra shift moves in zeros;
     0x7c000000 or 0xfc000000 when it copies bit 31, the output shift moving
     in a zero or bit 31 in turn. */
static const uint32_t s_extra_code[] =
{
    PTM_WAIT(0, 0, XFER_START_DLY),
    PTM_IO(IO_PUSH1, IO_NOP, IO_NOP, 0),
    PTM_WAIT(0, 0, 0),
};

static const PTM_CoreCfgTypeDef s_extra_cfg =
{
    .psc  = 0U,
    .rep  = 0U,
    .end0 = 1U,
    .end1 = 0U,
};

/* Word P19 writes: only bit 31 set. */
static const uint32_t s_extra_word = 0x80000000U;

static const PTM_IoFifoInitTypeDef s_extra_io =
{
    .ofifo_en = 1U,
    .oauto    = 1U,
    .obase    = 8U,
    .orsh     = 1U,
    .oshift   = 4U,
    .olimit   = 8U,
};

/**
 * @brief  Read the FIFO flags of the probe core.
 * @retval PTM_FIFO_FLAG_xxx
 */
static uint32_t xfer_flags(void)
{
    return HAL_PTM_CoreGetFifoStatus(&g_probe_core);
}

/**
 * @brief  1 when the OFIFO of the probe core is empty.
 * @retval 0 or 1
 */
static uint32_t xfer_oempty(void)
{
    return ((xfer_flags() & PTM_FIFO_FLAG_OFIFO_EMPTY) != 0U) ? 1U : 0U;
}

/**
 * @brief  Claim the core with a hand written program.
 * @param  code  Instruction words
 * @param  words Number of words
 * @param  cfg   CCRx
 * @param  io    ICRx / OCRx
 * @param  label Probe, printed when there is no reading
 * @retval RT_EOK when the program is loaded
 */
static rt_err_t xfer_claim(const uint32_t *code, uint32_t words, const PTM_CoreCfgTypeDef *cfg,
                           const PTM_IoFifoInitTypeDef *io, const char *label)
{
    const probe_words_t prog = {code, words, cfg, io};

    if (probe_claim_words(&prog) != RT_EOK)
    {
        rt_kprintf("%s: no reading\n", label);
        return -RT_ERROR;
    }

    return RT_EOK;
}

/**
 * @brief  Stop and release the core and the channels of the shifts.
 */
static void xfer_release(void)
{
    (void)HAL_PTM_CoreStop(&g_probe_core);
    probe_clear_outputs(XFER_CHANNELS);
    probe_release();
}

/**
 * @brief  Run a program that ends, with words written during its start delay, and read X.
 * @param  code  Instruction words
 * @param  words Number of words
 * @param  cfg   CCRx
 * @param  io    ICRx / OCRx
 * @param  push  Words to write
 * @param  n     Number of words to write
 * @param  label Probe and what it does; the reading is printed after it
 */
static void xfer_run_x(const uint32_t *code, uint32_t words, const PTM_CoreCfgTypeDef *cfg,
                       const PTM_IoFifoInitTypeDef *io, const uint32_t *push, uint32_t n, const char *label)
{
    rt_base_t level;
    uint32_t i;

    if (xfer_claim(code, words, cfg, io, label) != RT_EOK)
    {
        return;
    }
    level = rt_hw_interrupt_disable();
    (void)HAL_PTM_CoreStart(&g_probe_core);
    for (i = 0U; i < n; i++)
    {
        (void)HAL_PTM_CorePushOFifo(&g_probe_core, push[i]);
    }
    rt_hw_interrupt_enable(level);

    if (HAL_PTM_CoreWaitDone(&g_probe_core, 100U) == HAL_OK)
    {
        rt_kprintf("%s: X = 0x%08x\n", label, (unsigned)HAL_PTM_CoreGetReg(&g_probe_core, PTM_REG_X));
    }
    else
    {
        rt_kprintf("%s: no reading\n", label);
    }
    xfer_release();
}

/**
 * @brief  P20: words the CPU writes until OFULL while the core does not read the OFIFO.
 *
 * 8 alone and 4 next to the IFIFO are the depths of the HAL ("depth 4 or 8");
 * one more each when the OFIFO has a stage after it that takes a word.
 * @param  io    ICRx / OCRx, no automatic pop
 * @param  label Probe and what it does
 */
static void probe_capacity(const PTM_IoFifoInitTypeDef *io, const char *label)
{
    uint32_t written = 0U;

    if (xfer_claim(s_idle_code, sizeof(s_idle_code) / sizeof(s_idle_code[0]), &s_idle_cfg, io, label) != RT_EOK)
    {
        return;
    }
    (void)HAL_PTM_CoreStart(&g_probe_core);

    while ((written < XFER_MOST_WORDS) && ((xfer_flags() & PTM_FIFO_FLAG_OFIFO_FULL) == 0U))
    {
        (void)HAL_PTM_CorePushOFifo(&g_probe_core, s_words[written % 3U]);
        written++;
        /* OFULL is read only after the write has surely reached the FIFO. */
        HAL_Delay_us(1U);
    }

    rt_kprintf("%s: %u\n", label, (unsigned)written);
    xfer_release();
}

/**
 * @brief  P20: one word written with the automatic pop on, to a core that never shifts.
 *
 * OEMPTY = 0 and X = 0 when the word waits in the OFIFO for a shift;
 * OEMPTY = 1 and X = 0x44332211 when it goes to X as soon as it arrives.
 * @param  io    ICRx / OCRx with the automatic pop
 * @param  label Probe and what it does
 */
static void probe_word_at_rest(const PTM_IoFifoInitTypeDef *io, const char *label)
{
    if (xfer_claim(s_idle_code, sizeof(s_idle_code) / sizeof(s_idle_code[0]), &s_idle_cfg, io, label) != RT_EOK)
    {
        return;
    }
    (void)HAL_PTM_CoreStart(&g_probe_core);
    (void)HAL_PTM_CorePushOFifo(&g_probe_core, s_words[0]);
    HAL_Delay_us(10U);

    rt_kprintf("%s: OEMPTY = %u, X = 0x%08x\n", label, (unsigned)xfer_oempty(),
               (unsigned)HAL_PTM_CoreGetReg(&g_probe_core, PTM_REG_X));
    xfer_release();
}

/** @brief P20: a word that arrives after the count of bits left has reached 0 on an empty OFIFO. */
static void probe_word_after_empty(void)
{
    static const char label[] = "P20 count emptied on an empty OFIFO, then a word";
    rt_base_t level;
    uint32_t before;

    if (xfer_claim(s_emptied_code, sizeof(s_emptied_code) / sizeof(s_emptied_code[0]), &s_emptied_cfg,
                   &s_auto8_io, label) != RT_EOK)
    {
        return;
    }
    level = rt_hw_interrupt_disable();
    (void)HAL_PTM_CoreStart(&g_probe_core);
    (void)HAL_PTM_CorePushOFifo(&g_probe_core, s_words[0]);
    rt_hw_interrupt_enable(level);
    /* The shift comes XFER_START_DLY ticks after the start, about 8 us. */
    HAL_Delay_us(30U);
    before = HAL_PTM_CoreGetReg(&g_probe_core, PTM_REG_X);
    (void)HAL_PTM_CorePushOFifo(&g_probe_core, s_words[1]);
    HAL_Delay_us(10U);

    rt_kprintf("%s: X = 0x%08x before it, 0x%08x after, OEMPTY = %u\n", label, (unsigned)before,
               (unsigned)HAL_PTM_CoreGetReg(&g_probe_core, PTM_REG_X), (unsigned)xfer_oempty());
    xfer_release();
}

/**
 * @brief  P20: words written before the start, then a shift of 8 as the first instruction.
 * @param  words Words to write, s_words[0..words - 1]
 */
static void probe_before_start(uint32_t words)
{
    static const char label[] = "P20 words before the start";
    PTM_HandleTypeDef *hptm = HAL_PTM_GetHandle();
    uint32_t oempty;
    uint32_t x;
    uint32_t flags;
    uint32_t i;

    if (xfer_claim(s_first_shift_code, sizeof(s_first_shift_code) / sizeof(s_first_shift_code[0]),
                   &s_first_shift_cfg, &s_auto8_io, label) != RT_EOK)
    {
        return;
    }
    for (i = 0U; i < words; i++)
    {
        (void)HAL_PTM_CorePushOFifo(&g_probe_core, s_words[i]);
    }
    HAL_Delay_us(1U);
    oempty = xfer_oempty();
    x = HAL_PTM_CoreGetReg(&g_probe_core, PTM_REG_X);

    if (HAL_PTM_CoreStart(&g_probe_core) != HAL_OK)
    {
        rt_kprintf("%s: no reading\n", label);
    }
    else if (HAL_PTM_CoreWaitDone(&g_probe_core, 100U) != HAL_OK)
    {
        rt_kprintf("%s: no reading, the task did not complete\n", label);
    }
    else
    {
        flags = xfer_flags();
        rt_kprintf("P20 %u word(s) before the start: OEMPTY = %u, X = 0x%08x\n", (unsigned)words, (unsigned)oempty,
                   (unsigned)x);
        rt_kprintf("P20 then a first shift of 8: DO = 0x%04x, X = 0x%08x, OEMPTY = %u, OUF = %u\n",
                   (unsigned)(HAL_PTM_GetOutput(hptm) & XFER_CHANNELS),
                   (unsigned)HAL_PTM_CoreGetReg(&g_probe_core, PTM_REG_X),
                   ((flags & PTM_FIFO_FLAG_OFIFO_EMPTY) != 0U) ? 1U : 0U,
                   ((flags & PTM_FIFO_FLAG_OFIFO_UNF) != 0U) ? 1U : 0U);
    }
    xfer_release();
}

void probe_ofifo(void)
{
    rt_kprintf("\n[4] the output path: OFIFO, X and their counts\n");

    probe_capacity(&s_manual_alone_io, "P20 words written until OFULL, OAUTO = 0, IFIFO off");
    probe_capacity(&s_manual_shared_io, "P20 words written until OFULL, OAUTO = 0, IFIFO on");
    probe_word_at_rest(&s_auto8_io, "P20 one word, OAUTO = 1, OLIMIT = 8, no shift");
    probe_word_at_rest(&s_auto32_io, "P20 one word, OAUTO = 1, OLIMIT = 0, no shift");
    probe_word_after_empty();
    probe_before_start(1U);
    probe_before_start(2U);
    xfer_run_x(s_four_code, sizeof(s_four_code) / sizeof(s_four_code[0]), &s_three_cfg, &s_auto32_io, s_words, 2U,
               "P20 OLIMIT = 0, after 3 shifts of 8");
    xfer_run_x(s_four_code, sizeof(s_four_code) / sizeof(s_four_code[0]), &s_four_cfg, &s_auto32_io, s_words, 2U,
               "P20 OLIMIT = 0, after 4 shifts of 8");
    xfer_run_x(s_reload_code, sizeof(s_reload_code) / sizeof(s_reload_code[0]), &s_reload_cfg, &s_auto16_io,
               s_words, 3U, "P12 set X = 0x1234 between two shifts of 8, pop every 16");
    xfer_run_x(s_reload_xl_code, sizeof(s_reload_xl_code) / sizeof(s_reload_xl_code[0]), &s_reload_cfg, &s_auto16_io,
               s_words, 3U, "P12 set XL = 0x1234 between two shifts of 8, pop every 16");
    xfer_run_x(s_reload_xh_code, sizeof(s_reload_xh_code) / sizeof(s_reload_xh_code[0]), &s_reload_cfg, &s_auto16_io,
               s_words, 3U, "P12 set XH = 0x1234 between two shifts of 8, pop every 16");
    xfer_run_x(s_extra_code, sizeof(s_extra_code) / sizeof(s_extra_code[0]), &s_extra_cfg, &s_extra_io,
               &s_extra_word, 1U, "P19 pop 0x80000000 with OSHIFT = 4, then a shift of 1");
}
