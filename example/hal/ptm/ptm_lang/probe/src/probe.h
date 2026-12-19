/*
 * SPDX-FileCopyrightText: 2026 HalfSweet
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef __PROBE_H__
#define __PROBE_H__

#include "rtthread.h"
#include "bf0_hal.h"

/** Core the probes run their programs on.  probe_cold() takes core 3
    (COLD_CORE), which no probe starts; probe_ram() also claims cores 1 and 3
    for their TCM windows and runs a loop on core 1.  Not core 0, which the
    ramless LCD driver loads with raw register writes (bf0_hal_lcdc_aux.c), so
    the probes never load its TCM.  A release by the last user of the PTM
    still resets the whole module, core 0 included (probe_release()). */
#define PROBE_CORE              2U

/** Load function of a program compiled by ptmc, ptmp_<unit>_load(). */
typedef HAL_StatusTypeDef (*probe_load_t)(PTM_CoreHandleTypeDef *hcore);

/** Program written with the ptm_ins.h macros, with its CCRx and ICRx / OCRx. */
typedef struct
{
    const uint32_t *code;               /**< instruction words from address 0 */
    uint32_t words;                     /**< number of words */
    const PTM_CoreCfgTypeDef *cfg;      /**< CCRx */
    const PTM_IoFifoInitTypeDef *io;    /**< ICRx / OCRx */
} probe_words_t;

/** Handle of PROBE_CORE; the HAL keeps a pointer to it, so it has static storage. */
extern PTM_CoreHandleTypeDef g_probe_core;

/**
 * @brief  Claim PROBE_CORE and load a program compiled by ptmc into it.
 * @param  load Load function of the program; it ends with a core reset
 * @retval RT_EOK, or -RT_ERROR with the core released again
 */
rt_err_t probe_claim(probe_load_t load);

/**
 * @brief  Claim PROBE_CORE and load a hand written program, in the order of a
 *         ptmc load function: words, CCR, ICR / OCR, core reset.
 * @param  prog Program and configuration
 * @retval RT_EOK, or -RT_ERROR with the core released again
 */
rt_err_t probe_claim_words(const probe_words_t *prog);

/**
 * @brief  Release PROBE_CORE; the last release also resets the PTM and stops its clock.
 */
void probe_release(void);

/**
 * @brief  Start the loaded program and wait for the end of its task.
 * @retval RT_EOK when the task completed, otherwise -RT_ERROR (printed)
 */
rt_err_t probe_run_to_end(void);

/**
 * @brief  Set the output value and the output enable of the channels of @p mask.
 * @param  mask Channels to set
 * @param  value DOR bits of those channels
 * @param  enable DOER bits of those channels
 */
void probe_set_outputs(uint16_t mask, uint16_t value, uint16_t enable);

/**
 * @brief  Release the channels of @p mask: output enable and value 0.
 * @param  mask Channels to release
 */
void probe_clear_outputs(uint16_t mask);

/** P20 on a core never started since the chip reset (probe_cold.c); has to run before any other probe. */
void probe_cold(void);

/** Timing probes: P1, P7, P8, P14 and the clock check (probe_time.c). */
void probe_time(void);

/** Probes read from the registers after one run: P2, P3, P6, P9, P10, P23, P25, P26, U2 (probe_value.c). */
void probe_value(void);

/** Probes of the FIFOs and of stalls: P12, P15, P16, P18, P20, P21, P22 (probe_fifo.c). */
void probe_fifo(void);

/** Probes of the output path: P12, P19, P20 (probe_ofifo.c). */
void probe_ofifo(void);

/** Probes of the operations of SET and JMP: P10, P27, P28, P29 (probe_alu.c). */
void probe_alu(void);

/** Probes of a core that fetches from a bus address: B1 .. B15 (probe_ram.c). */
void probe_ram(void);

#endif /* __PROBE_H__ */
