/*
 * SPDX-FileCopyrightText: 2026 HalfSweet
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Probes of the FIFOs, of the bit counts and of stalls.
 *
 * None of them needs a level on a pad: the bit counts are read from the moment
 * the IFIFO gets a word, whatever the sampled channels carry, and the outputs
 * from DOR.  The gated programs (s_gate_clear_code, s_gate_code) take one
 * step for each word the CPU writes to their OFIFO, so the CPU knows how many
 * bits the core has sampled when it looks at the IFIFO.  They are written with
 * the ptm_ins.h macros to run with configurations gate32.ptm does not have:
 * other push thresholds, a blocking input path, IAUTO = 0 (P22) and the
 * automatic pop of the race in probe_gate_race().
 */
#include "rthw.h"
#include "probe.h"
#include "gate32.ptm.h"
#include "fill.ptm.h"

/** Polls of 1 us the CPU waits for the core to take a gate word. */
#define GATE_TIMEOUT_US         1000U

/** Steps tried before a probe gives up waiting for an IFIFO word. */
#define GATE_MOST_STEPS         8

/** Gate words the blocking probe of P21 tries before it gives up. */
#define GATE_BLOCK_STEPS        16

/** Steps of 8 bits that make 6 words of 16 bits, one more than the IFIFO and its held word take. */
#define GATE_LOSS_STEPS         12U

/** Most words read back from the IFIFO. */
#define IFIFO_MOST_WORDS        8

/** Gate word of the P20 race: not 0, so that the program clears Y with it. */
#define GATE_RACE_WORD          5U

/** Channels the CPU drives to feed the input shift of the gated programs. */
#define FEED_CHANNELS           0x00FFU

/** DO of P15 before the start: CH9 high. */
#define STALL_DO_ENTRY          0x0200U
/** Channels of P15: the shift on CH8, the single action on CH9. */
#define STALL_CHANNELS          0x0300U
/** Word the CPU writes to end the stall of P15; bit 0 goes to CH8. */
#define STALL_WORD              0x00000001U

/** Channels of P16. */
#define OVERLAP_CHANNELS        0x0C00U

/* Words the CPU writes to the OFIFO in P20, oldest first. */
static const uint32_t s_fill_words[] =
{
    0x44332211U, 0x88776655U, 0xCCBBAA99U, 0x00FFEEDDU, 0x13121110U, 0x17161514U,
    0x1B1A1918U, 0x1F1E1D1CU, 0x23222120U, 0x27262524U, 0x2B2A2928U, 0x2F2E2D2CU,
};

/* P15: an IO that shifts one bit out and drives CH9 low stalls on the empty
   OFIFO (automatic pop, blocking).  The CPU reads DOR during the stall, then
   writes STALL_WORD and reads it again after the end:
     during 0x0200, after 0x0100 when the single action waits for the transfer;
     during 0x0000 when it takes effect before the stall. */
static const uint32_t s_stall_code[] =
{
    PTM_IO(IO_PUSH1, IO_OUT1_L, IO_NOP, 0),
    PTM_WAIT(0, 0, 0),
};

static const PTM_CoreCfgTypeDef s_stall_cfg =
{
    .psc  = 0U,
    .rep  = 0U,
    .end0 = 1U,
    .end1 = 0U,
};

static const PTM_IoFifoInitTypeDef s_stall_io =
{
    .ofifo_en = 1U,
    .oauto    = 1U,
    .obase    = 8U,
    .orsh     = 1U,
    .oblock   = 1U,
    .olimit   = 0U,
};

/* P16: one IO shifts two bits out of X = 2 to CH10 (0) and CH11 (1) and drives
   CH10 high and CH11 low.  DO of the two channels:
     0x0800 when the shift wins, 0x0400 when the single actions win, 0x0c00
     when a 1 wins, 0x0000 when a 0 wins. */
static const uint32_t s_overlap_code[] =
{
    PTM_SET(PTM_X, PTM_ZERO, OP_OR, 2),
    PTM_IO(IO_PUSH2, IO_OUT0_H, IO_OUT1_L, 0),
    PTM_WAIT(0, 0, 0),
};

static const PTM_CoreCfgTypeDef s_overlap_cfg =
{
    .psc  = 0U,
    .rep  = 0U,
    .end0 = 2U,
    .end1 = 0U,
};

static const PTM_IoFifoInitTypeDef s_overlap_io =
{
    .obase    = 10U,
    .orsh     = 1U,
};

/* The gated program of P18, P12 and P21: a gate word of 0 samples CH0..7 into
   Y, any other word clears Y.  It is the code ptmc makes of gate32.ptm. */
static const uint32_t s_gate_clear_code[] =
{
    PTM_WAIT(WAIT_OEMPTY, 0, 0),
    PTM_SET(PTM_A, PTM_FIFO, OP_ADD, 0),
    PTM_JMP(3, PTM_A, JMP_EQ, PTM_ZERO, 0),
    PTM_SET(PTM_Y, PTM_ZERO, OP_ADD, 0),
    PTM_JMP(2, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_IO(IO_PULL8, IO_NOP, IO_NOP, 0),
    PTM_JMP(-6, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
};

/* P12, the halves of Y: s_gate_clear_code with the gate word that is not 0
   writing YL or YH instead of the whole of Y. */
static const uint32_t s_gate_clear_yl_code[] =
{
    PTM_WAIT(WAIT_OEMPTY, 0, 0),
    PTM_SET(PTM_A, PTM_FIFO, OP_ADD, 0),
    PTM_JMP(3, PTM_A, JMP_EQ, PTM_ZERO, 0),
    PTM_SET(PTM_YL, PTM_ZERO, OP_ADD, 0),
    PTM_JMP(2, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_IO(IO_PULL8, IO_NOP, IO_NOP, 0),
    PTM_JMP(-6, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
};

static const uint32_t s_gate_clear_yh_code[] =
{
    PTM_WAIT(WAIT_OEMPTY, 0, 0),
    PTM_SET(PTM_A, PTM_FIFO, OP_ADD, 0),
    PTM_JMP(3, PTM_A, JMP_EQ, PTM_ZERO, 0),
    PTM_SET(PTM_YH, PTM_ZERO, OP_ADD, 0),
    PTM_JMP(2, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_IO(IO_PULL8, IO_NOP, IO_NOP, 0),
    PTM_JMP(-6, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
};

/* A push every 32 bits (P18, P12), every 16 bits (P21), every 16 bits with a
   blocking input path (P21); the gate OFIFO never pops by itself. */
static const PTM_IoFifoInitTypeDef s_gate32_io =
{
    .ififo_en = 1U,
    .iauto    = 1U,
    .irsh     = 1U,
    .ilimit   = 0U,
    .ofifo_en = 1U,
    .oauto    = 0U,
};

static const PTM_IoFifoInitTypeDef s_gate16_io =
{
    .ififo_en = 1U,
    .iauto    = 1U,
    .irsh     = 1U,
    .ilimit   = 16U,
    .ofifo_en = 1U,
    .oauto    = 0U,
};

static const PTM_IoFifoInitTypeDef s_gate16b_io =
{
    .ififo_en = 1U,
    .iauto    = 1U,
    .irsh     = 1U,
    .iblock   = 1U,
    .ilimit   = 16U,
    .ofifo_en = 1U,
    .oauto    = 0U,
};

/* P20, the race: s_gate_clear_code with the automatic pop on, which ptmc does
   not set for a proc that does not emit.  After the reset no bit is left in X,
   so the automatic pop wants the first word the CPU writes as well; the
   program waits for OEMPTY = 0 and reads the word with its next SET.  The CPU
   writes GATE_RACE_WORD and reads A, X and OEMPTY:
     A = 5, X = 0, OEMPTY = 1 when the SET takes the word first;
     X = 5, OEMPTY = 1 when the automatic pop takes it, A then holding what a
     SET reads from an empty OFIFO. */
static const PTM_IoFifoInitTypeDef s_gate_race_io =
{
    .ififo_en = 1U,
    .iauto    = 1U,
    .irsh     = 1U,
    .ilimit   = 0U,
    .ofifo_en = 1U,
    .oauto    = 1U,
    .orsh     = 1U,
};

/* P22: s_gate_clear_code without the clear and with the automatic transfers set by the
   CPU.  3 steps with IAUTO as given, a stop, IAUTO = 1, a start, then steps
   until the IFIFO holds a word:
     IAUTO = 1 first (the control): 1, the stop, the start and the write of ICR
     keep the 24 bits; with 4 the probe below cannot tell anything.
     IAUTO = 0 first: 4 when the count only runs with the automatic push on,
     1 when it counted the 24 bits all the same. */
static const uint32_t s_gate_code[] =
{
    PTM_WAIT(WAIT_OEMPTY, 0, 0),
    PTM_SET(PTM_A, PTM_FIFO, OP_ADD, 0),
    PTM_IO(IO_PULL8, IO_NOP, IO_NOP, 0),
    PTM_JMP(-3, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
};

static const PTM_CoreCfgTypeDef s_gate_cfg =
{
    .psc  = 0U,
    .rep  = 0U,
    .end0 = 0U,
    .end1 = 0U,
};

static const PTM_IoFifoInitTypeDef s_gate_io_manual =
{
    .ififo_en = 1U,
    .iauto    = 0U,
    .irsh     = 1U,
    .ilimit   = 0U,
    .ofifo_en = 1U,
    .oauto    = 0U,
};

static const PTM_IoFifoInitTypeDef s_gate_io_auto =
{
    .ififo_en = 1U,
    .iauto    = 1U,
    .irsh     = 1U,
    .ilimit   = 0U,
    .ofifo_en = 1U,
    .oauto    = 0U,
};

/**
 * @brief  Read the FIFO flags of the probe core.
 * @retval PTM_FIFO_FLAG_xxx
 */
static uint32_t fifo_flags(void)
{
    return HAL_PTM_CoreGetFifoStatus(&g_probe_core);
}

/**
 * @brief  Claim the core with s_gate_clear_code.
 * @param  io ICRx / OCRx, which give the push threshold and the blocking
 * @retval RT_EOK when the program is loaded
 */
static rt_err_t gate_claim(const PTM_IoFifoInitTypeDef *io)
{
    const probe_words_t prog =
    {
        s_gate_clear_code, sizeof(s_gate_clear_code) / sizeof(s_gate_clear_code[0]), &s_gate_cfg, io
    };

    return probe_claim_words(&prog);
}

/**
 * @brief  Write a gate word and wait for the core to take it.
 * @param  word Gate word: 0 samples, anything else clears (s_gate_clear_code)
 * @retval RT_EOK when the core took the word, -RT_ETIMEOUT when it did not
 *         within GATE_TIMEOUT_US, -RT_ERROR when the gate OFIFO is full
 */
static rt_err_t gate_try(uint32_t word)
{
    uint32_t waited;

    if ((fifo_flags() & PTM_FIFO_FLAG_OFIFO_FULL) != 0U)
    {
        return -RT_ERROR;
    }
    (void)HAL_PTM_CorePushOFifo(&g_probe_core, word);

    for (waited = 0U; waited < GATE_TIMEOUT_US; waited++)
    {
        HAL_Delay_us(1U);
        if ((fifo_flags() & PTM_FIFO_FLAG_OFIFO_EMPTY) != 0U)
        {
            /* The core takes the word with its SET; the few instructions of the
               step after it take far less than this extra microsecond. */
            HAL_Delay_us(1U);
            return RT_EOK;
        }
    }

    return -RT_ETIMEOUT;
}

/**
 * @brief  Make the gated program take one step.
 * @param  word Gate word, see gate_try()
 * @retval RT_EOK when the core took the word, an error otherwise (printed)
 */
static rt_err_t gate_step(uint32_t word)
{
    rt_err_t err = gate_try(word);

    if (err == -RT_ERROR)
    {
        rt_kprintf("    the gate OFIFO is full\n");
    }
    else if (err != RT_EOK)
    {
        rt_kprintf("    the core did not take the gate word\n");
    }

    return err;
}

/**
 * @brief  Read the IFIFO until it is empty.
 * @param  words Where the words read go, in the order read; NULL to drop them
 * @param  most  Most words to read
 * @retval Words read
 */
static int32_t ififo_drain(uint32_t *words, int32_t most)
{
    int32_t n;
    uint32_t data;

    /* The 1 us lets a word held back by the full IFIFO move in after a read. */
    for (n = 0; (n < most) && ((fifo_flags() & PTM_FIFO_FLAG_IFIFO_EMPTY) == 0U); n++)
    {
        (void)HAL_PTM_CorePopIFifo(&g_probe_core, &data);
        if (words != NULL)
        {
            words[n] = data;
        }
        HAL_Delay_us(1U);
    }

    return n;
}

/**
 * @brief  Take sampling steps until the IFIFO holds a word.
 * @retval Steps taken when the IFIFO got its word, 0 when it got none within
 *         GATE_MOST_STEPS, -1 when a step failed
 */
static int32_t gate_steps_to_push(void)
{
    int32_t steps;

    for (steps = 1; steps <= GATE_MOST_STEPS; steps++)
    {
        if (gate_step(0U) != RT_EOK)
        {
            return -1;
        }
        if ((fifo_flags() & PTM_FIFO_FLAG_IFIFO_EMPTY) == 0U)
        {
            return steps;
        }
    }

    return 0;
}

/**
 * @brief  Take sampling steps.
 * @param  steps Number of steps
 * @retval RT_EOK, or the error of the step that failed
 */
static rt_err_t gate_samples(uint32_t steps)
{
    uint32_t i;
    rt_err_t err = RT_EOK;

    for (i = 0U; (i < steps) && (err == RT_EOK); i++)
    {
        err = gate_step(0U);
    }

    return err;
}

/**
 * @brief  P18 or P12: 24 bits, then a core reset or SET Y = 0, then steps until the IFIFO has a word.
 *
 * P18: 4 when the reset clears the count of input bits, 1 when the 24 bits
 * survive it.  P12: 1 when the SET leaves the count, 4 when it clears it.
 * @param  label     Probe and what it does
 * @param  use_reset 1: a core reset (P18); 0: a gate word that clears Y (P12)
 */
static void probe_count_after(const char *label, int use_reset)
{
    uint32_t empty = 0U;
    int32_t steps = -1;

    if (gate_claim(&s_gate32_io) != RT_EOK)
    {
        rt_kprintf("%s: no reading\n", label);
        return;
    }
    (void)HAL_PTM_CoreStart(&g_probe_core);

    if (gate_samples(3U) == RT_EOK)
    {
        empty = ((fifo_flags() & PTM_FIFO_FLAG_IFIFO_EMPTY) != 0U) ? 1U : 0U;
        if (use_reset)
        {
            (void)HAL_PTM_CoreReset(&g_probe_core);
            (void)HAL_PTM_CoreStart(&g_probe_core);
            steps = gate_steps_to_push();
        }
        else if (gate_step(1U) == RT_EOK)
        {
            steps = gate_steps_to_push();
        }
    }

    if (steps < 0)
    {
        rt_kprintf("%s: no reading\n", label);
    }
    else
    {
        rt_kprintf("%s: %d\n", label, (int)steps);
        rt_kprintf("    [IFIFO empty after the first 24 bits: %u]\n", (unsigned)empty);
    }
    (void)HAL_PTM_CoreStop(&g_probe_core);
    probe_release();
}

/**
 * @brief  P12, the halves of Y: 24 bits, a write of YL or YH, then steps until the IFIFO has a word.
 *
 * 1 when the write leaves the count of input bits, 4 when it clears it, as
 * for the whole of Y in probe_count_after().
 * @param  label Probe and what it does
 * @param  code  s_gate_clear_yl_code or s_gate_clear_yh_code, of 7 words
 */
static void probe_count_after_half(const char *label, const uint32_t *code)
{
    const probe_words_t prog = {code, 7U, &s_gate_cfg, &s_gate32_io};
    int32_t steps = -1;

    if (probe_claim_words(&prog) != RT_EOK)
    {
        rt_kprintf("%s: no reading\n", label);
        return;
    }
    (void)HAL_PTM_CoreStart(&g_probe_core);

    if ((gate_samples(3U) == RT_EOK) && (gate_step(1U) == RT_EOK))
    {
        steps = gate_steps_to_push();
    }

    if (steps < 0)
    {
        rt_kprintf("%s: no reading\n", label);
    }
    else
    {
        rt_kprintf("%s: %d\n", label, (int)steps);
    }
    (void)HAL_PTM_CoreStop(&g_probe_core);
    probe_release();
}

/** @brief P21: a word made into the full IFIFO, then a read and one more step. */
static void probe_lost_word(void)
{
    static const char label[] = "P21 words in the IFIFO after 10 steps, a read and one step";
    uint32_t full = 0U;
    uint32_t overflow = 0U;
    uint32_t refilled = 0U;
    uint32_t data;
    int32_t words = -1;

    if (gate_claim(&s_gate16_io) != RT_EOK)
    {
        rt_kprintf("%s: no reading\n", label);
        return;
    }
    (void)HAL_PTM_CoreStart(&g_probe_core);

    if (gate_samples(8U) == RT_EOK)
    {
        full = ((fifo_flags() & PTM_FIFO_FLAG_IFIFO_FULL) != 0U) ? 1U : 0U;
        if (gate_samples(2U) == RT_EOK)
        {
            overflow = ((fifo_flags() & PTM_FIFO_FLAG_IFIFO_OVF) != 0U) ? 1U : 0U;
            (void)HAL_PTM_CorePopIFifo(&g_probe_core, &data);
            /* Full again right after the read: the 5th word was held, not lost. */
            HAL_Delay_us(1U);
            refilled = ((fifo_flags() & PTM_FIFO_FLAG_IFIFO_FULL) != 0U) ? 1U : 0U;
            if (gate_step(0U) == RT_EOK)
            {
                words = ififo_drain(NULL, IFIFO_MOST_WORDS);
            }
        }
    }

    if (words < 0)
    {
        rt_kprintf("%s: no reading\n", label);
    }
    else
    {
        rt_kprintf("%s: %d\n", label, (int)words);
        rt_kprintf("    [IFULL after 8 steps: %u, IOF after 10: %u, IFULL after the read: %u]\n", (unsigned)full,
                   (unsigned)overflow, (unsigned)refilled);
    }
    (void)HAL_PTM_CoreStop(&g_probe_core);
    probe_release();
}

/**
 * @brief  P21: how many words the IFIFO gives back after 12 steps of 8 bits, 6 words of 16 made.
 *
 * 4 with IOF set when the IFIFO holds 4 words and the 5th and 6th are lost;
 * 5 when one word made into a full IFIFO is held until there is room;
 * 6 when the IFIFO holds more than 4 words.  Which word is held cannot be told
 * here: the input does not follow DOR (probe_input_source()), and this board
 * routes no pad to the PTM.
 */
static void probe_held_words(void)
{
    static const char label[] = "P21 words read back after 12 steps, 6 words made";
    uint32_t overflow = 0U;
    int32_t words = -1;

    if (gate_claim(&s_gate16_io) != RT_EOK)
    {
        rt_kprintf("%s: no reading\n", label);
        return;
    }
    (void)HAL_PTM_CoreStart(&g_probe_core);

    if (gate_samples(GATE_LOSS_STEPS) == RT_EOK)
    {
        overflow = ((fifo_flags() & PTM_FIFO_FLAG_IFIFO_OVF) != 0U) ? 1U : 0U;
        words = ififo_drain(NULL, IFIFO_MOST_WORDS);
    }

    if (words < 0)
    {
        rt_kprintf("%s: no reading\n", label);
    }
    else
    {
        rt_kprintf("%s: %d\n", label, (int)words);
        rt_kprintf("    [IOF after 12 steps: %u]\n", (unsigned)overflow);
    }
    (void)HAL_PTM_CoreStop(&g_probe_core);
    probe_release();
}

/**
 * @brief  P21: IOF after 11 steps, one step after the 5th word is complete.
 *
 * 1 when the shift of step 11 drops the word that waits in Y; 0 when the word
 * is latched aside and IOF waits for the 6th (step 12).
 */
static void probe_overflow_flag(void)
{
    static const char label[] = "P21 IOF after 11 steps";

    if (gate_claim(&s_gate16_io) != RT_EOK)
    {
        rt_kprintf("%s: no reading\n", label);
        return;
    }
    (void)HAL_PTM_CoreStart(&g_probe_core);

    if (gate_samples(GATE_LOSS_STEPS - 1U) == RT_EOK)
    {
        rt_kprintf("%s: %u\n", label, ((fifo_flags() & PTM_FIFO_FLAG_IFIFO_OVF) != 0U) ? 1U : 0U);
    }
    else
    {
        rt_kprintf("%s: no reading\n", label);
    }
    (void)HAL_PTM_CoreStop(&g_probe_core);
    probe_release();
}

/**
 * @brief  P21: the bit count after a word made into the full IFIFO.
 *
 * @p steps steps of 8 bits, optionally 8 more bits, a read until empty, 8
 * bits; the words read and the words in the IFIFO at the end.  The 5th word is
 * complete after step 10.
 *   After 12 steps, then 8 bits: 1 word at the end, and after 12 steps with
 *   the read at once: 0, when the lost word cleared the count like a queued
 *   one; 1 and 1 when the count stays at the threshold and a word is
 *   pushed as soon as there is room.
 *   After 11 steps with the read at once: 4 words read and 1 at the end when
 *   the word waits in Y only while the count stays at the threshold, so that
 *   the shift of step 11 drops it and the count restarts with its 8 bits;
 *   5 read and 0 at the end when the word is latched aside and the count
 *   restarts at 0.
 * @param  label Probe and what it does
 * @param  steps Steps before the read
 * @param  extra 1: 8 more bits before the read; 0: the read at once
 */
static void probe_after_loss(const char *label, uint32_t steps, int extra)
{
    int32_t drained = -1;
    int32_t words = -1;
    rt_err_t err;

    if (gate_claim(&s_gate16_io) != RT_EOK)
    {
        rt_kprintf("%s: no reading\n", label);
        return;
    }
    (void)HAL_PTM_CoreStart(&g_probe_core);

    err = gate_samples(steps);
    if ((err == RT_EOK) && extra)
    {
        err = gate_step(0U);
    }
    if (err == RT_EOK)
    {
        drained = ififo_drain(NULL, IFIFO_MOST_WORDS);
        if (gate_step(0U) == RT_EOK)
        {
            words = ififo_drain(NULL, IFIFO_MOST_WORDS);
        }
    }

    if (words < 0)
    {
        rt_kprintf("%s: no reading\n", label);
    }
    else
    {
        rt_kprintf("%s: %d word(s)\n", label, (int)words);
        rt_kprintf("    [read until empty: %d word(s)]\n", (int)drained);
    }
    (void)HAL_PTM_CoreStop(&g_probe_core);
    probe_release();
}

/**
 * @brief  P21: the step in which a core with a blocking input path stops on the full IFIFO.
 *
 * The CPU writes gate words of 0 until the core no longer takes one within
 * GATE_TIMEOUT_US.  The IFIFO holds 4 words of 16 bits, made by steps 2, 4, 6
 * and 8; the first word not taken is that of step
 *   11 when the IO of step 10, which makes the 5th word, stalls on the full
 *   IFIFO;
 *   12 when the 5th word waits in Y for room and the IO of step 11, which
 *   would shift more bits into Y, stalls;
 *   13 when the 5th word is held aside and the IO of step 12, which makes the
 *   6th, stalls.
 */
static void probe_blocked_step(void)
{
    static const char label[] = "P21 block = true, the first gate word not taken: step";
    uint32_t flags;
    int32_t step;
    rt_err_t err = RT_EOK;

    if (gate_claim(&s_gate16b_io) != RT_EOK)
    {
        rt_kprintf("%s: no reading\n", label);
        return;
    }
    (void)HAL_PTM_CoreStart(&g_probe_core);

    for (step = 1; step <= GATE_BLOCK_STEPS; step++)
    {
        err = gate_try(0U);
        if (err != RT_EOK)
        {
            break;
        }
    }
    flags = fifo_flags();

    if (err == RT_EOK)
    {
        rt_kprintf("%s: none of %d\n", label, (int)GATE_BLOCK_STEPS);
    }
    else if (err != -RT_ETIMEOUT)
    {
        rt_kprintf("%s: no reading\n", label);
    }
    else
    {
        rt_kprintf("%s %d\n", label, (int)step);
        rt_kprintf("    [IFULL %u, IOF %u]\n", ((flags & PTM_FIFO_FLAG_IFIFO_FULL) != 0U) ? 1U : 0U,
                   ((flags & PTM_FIFO_FLAG_IFIFO_OVF) != 0U) ? 1U : 0U);
    }
    (void)HAL_PTM_CoreStop(&g_probe_core);
    probe_release();
}

/**
 * @brief  P21: whether the input shift samples what the CPU drives on CH0..7.
 *
 * 4 steps of the gate with DO = 0x11, 0x22, 0x33 and 0x44 and the output
 * enabled.  The word is 0x44332211 (shift right, the newest byte on top) when
 * the input follows DOR; a word that does not depend on the values when it
 * reads the pads, which this board does not route to the PTM.  Only then can
 * a probe tell which word the IFIFO holds back.
 */
static void probe_input_source(void)
{
    static const char label[] = "P21 input of CH0..7 driven with 0x11, 0x22, 0x33, 0x44: IFIFO word";
    uint32_t word = 0U;
    uint32_t step;
    int32_t n = -1;

    if (gate_claim(&s_gate32_io) != RT_EOK)
    {
        rt_kprintf("%s: no reading\n", label);
        return;
    }
    (void)HAL_PTM_CoreStart(&g_probe_core);

    for (step = 1U; step <= 4U; step++)
    {
        probe_set_outputs(FEED_CHANNELS, (uint16_t)(0x11U * step), FEED_CHANNELS);
        if (gate_step(0U) != RT_EOK)
        {
            break;
        }
    }
    if (step > 4U)
    {
        n = ififo_drain(&word, 1);
    }

    if (n != 1)
    {
        rt_kprintf("%s: no reading\n", label);
    }
    else
    {
        rt_kprintf("%s = 0x%08x\n", label, (unsigned)word);
    }
    probe_clear_outputs(FEED_CHANNELS);
    (void)HAL_PTM_CoreStop(&g_probe_core);
    probe_release();
}

/**
 * @brief  P20: start the loaded gated program, write GATE_RACE_WORD, print A, X
 *         and OEMPTY, then release the core.
 * @param  label Probe and what it does
 */
static void gate_word_reading(const char *label)
{
    (void)HAL_PTM_CoreStart(&g_probe_core);
    (void)HAL_PTM_CorePushOFifo(&g_probe_core, GATE_RACE_WORD);
    HAL_Delay_us(10U);

    rt_kprintf("%s: A = %u, X = 0x%08x, OEMPTY = %u\n", label, (unsigned)HAL_PTM_CoreGetReg(&g_probe_core, PTM_REG_A),
               (unsigned)HAL_PTM_CoreGetReg(&g_probe_core, PTM_REG_X),
               ((fifo_flags() & PTM_FIFO_FLAG_OFIFO_EMPTY) != 0U) ? 1U : 0U);
    (void)HAL_PTM_CoreStop(&g_probe_core);
    probe_release();
}

/** @brief P20: one gate word to s_gate_clear_code with the automatic pop on (s_gate_race_io). */
static void probe_gate_race(void)
{
    static const char label[] = "P20 gate word 5, OAUTO = 1, no bit left in X";

    if (gate_claim(&s_gate_race_io) != RT_EOK)
    {
        rt_kprintf("%s: no reading\n", label);
        return;
    }
    gate_word_reading(label);
}

/** @brief P20: the same gate word to gate32.ptm, configured as ptmc derives it. */
static void probe_gate_derived(void)
{
    static const char label[] = "P20 gate word 5 to gate32.ptm, OAUTO = 0 as ptmc derives it";

    if (probe_claim(ptmp_gate32_load) != RT_EOK)
    {
        rt_kprintf("%s: no reading\n", label);
        return;
    }
    gate_word_reading(label);
}

/**
 * @brief  P22: 3 steps with the given ICR, a stop, IAUTO = 1, a start, steps until the IFIFO has a word.
 * @param  label Probe and what it does
 * @param  first ICR / OCR of the first 3 steps
 */
static void probe_count_without_auto(const char *label, const PTM_IoFifoInitTypeDef *first)
{
    const probe_words_t prog = {s_gate_code, sizeof(s_gate_code) / sizeof(s_gate_code[0]), &s_gate_cfg, first};
    int32_t steps = -1;

    if (probe_claim_words(&prog) != RT_EOK)
    {
        rt_kprintf("%s: no reading\n", label);
        return;
    }
    (void)HAL_PTM_CoreStart(&g_probe_core);

    if (gate_samples(3U) == RT_EOK)
    {
        (void)HAL_PTM_CoreStop(&g_probe_core);
        if (HAL_PTM_CoreConfigIo(&g_probe_core, &s_gate_io_auto) == HAL_OK)
        {
            (void)HAL_PTM_CoreStart(&g_probe_core);
            steps = gate_steps_to_push();
        }
        else
        {
            rt_kprintf("    ConfigIo refused after the stop\n");
        }
    }

    if (steps < 0)
    {
        rt_kprintf("%s: no reading\n", label);
    }
    else
    {
        rt_kprintf("%s: %d\n", label, (int)steps);
    }
    (void)HAL_PTM_CoreStop(&g_probe_core);
    probe_release();
}

/** @brief P20: fill the OFIFO, let the program shift 8 bits out, read X. */
static void probe_pop_tick(void)
{
    PTM_HandleTypeDef *hptm = HAL_PTM_GetHandle();
    rt_base_t level;
    uint32_t written = 0U;

    if (probe_claim(ptmp_fill_load) != RT_EOK)
    {
        rt_kprintf("P20: no reading\n");
        return;
    }
    /* fill.ptm shifts `idle 2000` ticks, about 8 us, after OFULL; the read of
       OFULL that stops the writes has to come before that. */
    level = rt_hw_interrupt_disable();
    (void)HAL_PTM_CoreStart(&g_probe_core);

    while ((written < sizeof(s_fill_words) / sizeof(s_fill_words[0]))
            && ((fifo_flags() & PTM_FIFO_FLAG_OFIFO_FULL) == 0U))
    {
        (void)HAL_PTM_CorePushOFifo(&g_probe_core, s_fill_words[written]);
        written++;
        /* OFULL is read only after the write has surely reached the FIFO. */
        HAL_Delay_us(1U);
    }
    rt_hw_interrupt_enable(level);

    if (HAL_PTM_CoreWaitDone(&g_probe_core, 100U) == HAL_OK)
    {
        rt_kprintf("P20 words written until OFULL: %u\n", (unsigned)written);
        rt_kprintf("P20 X after one 8 bit shift: X = 0x%08x\n",
                   (unsigned)HAL_PTM_CoreGetReg(&g_probe_core, PTM_REG_X));
        rt_kprintf("    [DO = 0x%04x]\n", (unsigned)HAL_PTM_GetOutput(hptm));
    }
    else
    {
        rt_kprintf("P20: no reading, %u words written\n", (unsigned)written);
        (void)HAL_PTM_CoreStop(&g_probe_core);
    }
    probe_clear_outputs(PTMP_FILL_OUT_CHANNELS);
    probe_release();
}

/** @brief P15: the output during and after the stall of an IO that drives a single output. */
static void probe_stall(void)
{
    static const probe_words_t prog =
    {
        s_stall_code, sizeof(s_stall_code) / sizeof(s_stall_code[0]), &s_stall_cfg, &s_stall_io
    };
    PTM_HandleTypeDef *hptm = HAL_PTM_GetHandle();
    PTM_CoreStatusTypeDef status;
    uint16_t during;

    if (probe_claim_words(&prog) != RT_EOK)
    {
        rt_kprintf("P15: no reading\n");
        return;
    }
    probe_set_outputs(STALL_CHANNELS, STALL_DO_ENTRY, 0U);
    (void)HAL_PTM_CoreStart(&g_probe_core);
    HAL_Delay_us(10U);
    during = HAL_PTM_GetOutput(hptm);
    (void)HAL_PTM_CoreGetStatus(&g_probe_core, &status);

    (void)HAL_PTM_CorePushOFifo(&g_probe_core, STALL_WORD);
    if (HAL_PTM_CoreWaitDone(&g_probe_core, 100U) == HAL_OK)
    {
        rt_kprintf("P15 stalled IO with OUT1_L on CH9, DO = 0x%04x before: during 0x%04x, after 0x%04x\n",
                   (unsigned)STALL_DO_ENTRY, (unsigned)during, (unsigned)HAL_PTM_GetOutput(hptm));
        rt_kprintf("    [running during the stall: %u, pc %u]\n", (unsigned)status.running, (unsigned)status.pc);
    }
    else
    {
        rt_kprintf("P15: no reading\n");
        (void)HAL_PTM_CoreStop(&g_probe_core);
    }
    probe_clear_outputs(STALL_CHANNELS);
    probe_release();
}

/** @brief P16: a shift and single actions that write the same two channels. */
static void probe_overlap(void)
{
    static const probe_words_t prog =
    {
        s_overlap_code, sizeof(s_overlap_code) / sizeof(s_overlap_code[0]), &s_overlap_cfg, &s_overlap_io
    };

    if (probe_claim_words(&prog) != RT_EOK)
    {
        rt_kprintf("P16: no reading\n");
        return;
    }
    probe_clear_outputs(OVERLAP_CHANNELS);
    if (probe_run_to_end() == RT_EOK)
    {
        rt_kprintf("P16 shift 0 to CH10 and 1 to CH11, high CH10, low CH11: DO = 0x%04x\n",
                   (unsigned)HAL_PTM_GetOutput(HAL_PTM_GetHandle()));
    }
    else
    {
        rt_kprintf("P16: no reading\n");
    }
    probe_clear_outputs(OVERLAP_CHANNELS);
    probe_release();
}

void probe_fifo(void)
{
    rt_kprintf("\n[3] FIFOs, bit counts and stalls\n");

    probe_count_after("P18 steps to the first push after a core reset", 1);
    probe_count_after("P12 steps to the first push after set Y = 0", 0);
    probe_count_after_half("P12 steps to the first push after set YL = 0", s_gate_clear_yl_code);
    probe_count_after_half("P12 steps to the first push after set YH = 0", s_gate_clear_yh_code);
    probe_input_source();
    probe_lost_word();
    probe_held_words();
    probe_after_loss("P21 12 steps, then 8 bits, read until empty, 8 bits", GATE_LOSS_STEPS, 1);
    probe_after_loss("P21 12 steps, then read until empty, 8 bits", GATE_LOSS_STEPS, 0);
    probe_overflow_flag();
    probe_after_loss("P21 11 steps, then read until empty, 8 bits", GATE_LOSS_STEPS - 1U, 0);
    probe_blocked_step();
    probe_count_without_auto("P22 steps to the first push, IAUTO = 1 before", &s_gate_io_auto);
    probe_count_without_auto("P22 steps to the first push, IAUTO = 0 before", &s_gate_io_manual);
    probe_pop_tick();
    probe_gate_race();
    probe_gate_derived();
    probe_stall();
    probe_overlap();
}
