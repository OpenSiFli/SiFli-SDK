/*
 * SPDX-FileCopyrightText: 2026 HalfSweet
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * P20 on a cold core: what an OFIFO write does to a core that has never been
 * started since the chip reset, and what it does after one run.
 *
 * Every reading here relies on COLD_CORE never having been started before:
 * main() calls probe_cold() before any other probe, no other probe starts
 * COLD_CORE, and nothing on this board starts a PTM core before main() (the
 * ramless LCD driver uses core 0 only).  probe_ram() claims COLD_CORE after
 * these probes and writes its TCM window (B4, B12), but never starts it.
 * A HAL_PTM_CoreStart() of COLD_CORE added to any probe breaks the readings
 * here: only a chip reset is known to make a core cold again, so the next run
 * that does not follow one reads a warm core.  So does moving these probes
 * after another one that starts COLD_CORE, or running them on a core started
 * before.  COLD_CORE stays claimed from the first reading to the last, so no
 * module reset comes in between.
 *
 * The OFIFO is set up with OAUTO = 1, OLIMIT = 0 (a pop every 32 bits) and
 * OBASE = 8.  For one word written, 0x44332211:
 *   OEMPTY = 1, X = 0 when the write is dropped;
 *   OEMPTY = 0, X = 0 when the word waits in the OFIFO;
 *   OEMPTY = 1, X = 0x44332211 when it goes to X at once.
 * The words written after it until OFULL (at most COLD_MOST_WORDS) tell the
 * same apart: COLD_MOST_WORDS with OFULL = 0 when the writes are dropped, 8
 * when they are kept and X holds the first word, 7 when X takes none.  The
 * first writes go to the core before its OCR is written, the next ones after
 * the load, before and after a first start.
 */
#include "probe.h"

/** Core of these probes; no other probe starts it. */
#define COLD_CORE               3U

/** Channels of the shift, OBASE = 8. */
#define COLD_CHANNELS           0xFF00U

/** Most words written after the first one, one more than the depth of the OFIFO. */
#define COLD_MOST_WORDS         9U

/** Word written to the OFIFO. */
#define COLD_WORD               0x44332211U

/* A shift of 8 bits, then the end. */
static const uint32_t s_cold_shift_code[] =
{
    PTM_IO(IO_PUSH8, IO_NOP, IO_NOP, 0),
    PTM_WAIT(0, 0, 0),
};

/* One SET, then the end: a run that touches neither X nor the OFIFO. */
static const uint32_t s_cold_end_code[] =
{
    PTM_SET(PTM_A, PTM_ZERO, OP_ADD, 0),
    PTM_WAIT(0, 0, 0),
};

static const PTM_CoreCfgTypeDef s_cold_cfg =
{
    .psc  = 0U,
    .rep  = 0U,
    .end0 = 1U,
    .end1 = 0U,
};

static const PTM_IoFifoInitTypeDef s_cold_io =
{
    .ofifo_en = 1U,
    .oauto    = 1U,
    .obase    = 8U,
    .orsh     = 1U,
    .oblock   = 0U,
    .olimit   = 0U,
};

static const PTM_IoFifoInitTypeDef s_cold_block_io =
{
    .ofifo_en = 1U,
    .oauto    = 1U,
    .obase    = 8U,
    .orsh     = 1U,
    .oblock   = 1U,
    .olimit   = 0U,
};

/** Handle of COLD_CORE; the HAL keeps a pointer to it, so it has static storage. */
static PTM_CoreHandleTypeDef s_cold_core;

/**
 * @brief  Load a program into COLD_CORE, in the order of a ptmc load function.
 * @param  code  Instruction words
 * @param  words Number of words
 * @param  io    ICRx / OCRx
 * @retval HAL_OK, or the status of the first HAL call that fails
 */
static HAL_StatusTypeDef cold_load(const uint32_t *code, uint32_t words, const PTM_IoFifoInitTypeDef *io)
{
    HAL_StatusTypeDef status;

    status = HAL_PTM_CoreLoadCode(&s_cold_core, code, words);
    if (status == HAL_OK)
    {
        status = HAL_PTM_CoreConfig(&s_cold_core, &s_cold_cfg);
    }
    if (status == HAL_OK)
    {
        status = HAL_PTM_CoreConfigIo(&s_cold_core, io);
    }
    if (status == HAL_OK)
    {
        status = HAL_PTM_CoreReset(&s_cold_core);
    }

    return status;
}

/**
 * @brief  1 when a FIFO flag of COLD_CORE is set.
 * @param  flag PTM_FIFO_FLAG_xxx
 * @retval 0 or 1
 */
static uint32_t cold_flag(uint32_t flag)
{
    return ((HAL_PTM_CoreGetFifoStatus(&s_cold_core) & flag) != 0U) ? 1U : 0U;
}

/**
 * @brief  Write one word to the core, which is not running, then more until OFULL, and print both readings.
 * @param  state What the core has been through, printed at the head of both lines
 */
static void cold_write(const char *state)
{
    uint32_t written = 0U;

    (void)HAL_PTM_CorePushOFifo(&s_cold_core, COLD_WORD);
    HAL_Delay_us(1U);
    rt_kprintf("P20 %s, 1 word: OEMPTY = %u, OFULL = %u, OUF = %u, X = 0x%08x\n", state,
               (unsigned)cold_flag(PTM_FIFO_FLAG_OFIFO_EMPTY), (unsigned)cold_flag(PTM_FIFO_FLAG_OFIFO_FULL),
               (unsigned)cold_flag(PTM_FIFO_FLAG_OFIFO_UNF),
               (unsigned)HAL_PTM_CoreGetReg(&s_cold_core, PTM_REG_X));

    while ((written < COLD_MOST_WORDS) && (cold_flag(PTM_FIFO_FLAG_OFIFO_FULL) == 0U))
    {
        (void)HAL_PTM_CorePushOFifo(&s_cold_core, COLD_WORD);
        written++;
        /* OFULL is read only after the write has surely reached the FIFO. */
        HAL_Delay_us(1U);
    }
    rt_kprintf("P20 %s, more words until OFULL: %u, OFULL = %u, OEMPTY = %u\n", state, (unsigned)written,
               (unsigned)cold_flag(PTM_FIFO_FLAG_OFIFO_FULL), (unsigned)cold_flag(PTM_FIFO_FLAG_OFIFO_EMPTY));
}

/**
 * @brief  Start the never started core on a blocking shift, then write one word.
 *
 * done = 1, DO = 0x1100, X = 0x00443322 when the started core takes the word
 * and shifts it out; done = 0 and DO = 0x0000 when the write is dropped and
 * the shift waits.
 */
static void cold_start_then_write(void)
{
    PTM_HandleTypeDef *hptm = HAL_PTM_GetHandle();
    uint32_t done;

    (void)HAL_PTM_CoreStart(&s_cold_core);
    HAL_Delay_us(10U);
    (void)HAL_PTM_CorePushOFifo(&s_cold_core, COLD_WORD);
    done = (HAL_PTM_CoreWaitDone(&s_cold_core, 100U) == HAL_OK) ? 1U : 0U;
    if (done == 0U)
    {
        (void)HAL_PTM_CoreStop(&s_cold_core);
    }
    rt_kprintf("P20 cold, started on a blocking shift of 8, then 1 word: done = %u, DO = 0x%04x, X = 0x%08x\n",
               (unsigned)done, (unsigned)(HAL_PTM_GetOutput(hptm) & COLD_CHANNELS),
               (unsigned)HAL_PTM_CoreGetReg(&s_cold_core, PTM_REG_X));
    probe_clear_outputs(COLD_CHANNELS);
}

void probe_cold(void)
{
    rt_kprintf("\n[0] OFIFO writes to core %u, never started since the chip reset\n", (unsigned)COLD_CORE);

    s_cold_core.core = COLD_CORE;
    if (HAL_PTM_CoreInit(&s_cold_core) != HAL_OK)
    {
        rt_kprintf("    CoreInit of core %u failed\n", (unsigned)COLD_CORE);
        return;
    }

    /* CoreInit() ends with a core reset that leaves OCR at its reset value. */
    cold_write("cold, CoreInit only, OCR not written");

    if (cold_load(s_cold_shift_code, sizeof(s_cold_shift_code) / sizeof(s_cold_shift_code[0]), &s_cold_io)
            == HAL_OK)
    {
        cold_write("cold, loaded, never started");
    }

    /* The load clears the OFIFO and leaves the core never started. */
    if (cold_load(s_cold_shift_code, sizeof(s_cold_shift_code) / sizeof(s_cold_shift_code[0]), &s_cold_block_io)
            == HAL_OK)
    {
        cold_start_then_write();
    }

    /* A run that ends, so that the core has been started once. */
    if ((cold_load(s_cold_end_code, sizeof(s_cold_end_code) / sizeof(s_cold_end_code[0]), &s_cold_io) == HAL_OK)
            && (HAL_PTM_CoreStart(&s_cold_core) == HAL_OK)
            && (HAL_PTM_CoreWaitDone(&s_cold_core, 100U) == HAL_OK)
            && (cold_load(s_cold_shift_code, sizeof(s_cold_shift_code) / sizeof(s_cold_shift_code[0]), &s_cold_io)
                == HAL_OK))
    {
        cold_write("after one run, reloaded");
    }
    else
    {
        rt_kprintf("P20 after one run: no reading\n");
    }

    (void)HAL_PTM_CoreDeInit(&s_cold_core);
}
