/*
 * SPDX-FileCopyrightText: 2026 HalfSweet
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * PTM probes: the open points of the machine model of ptmc, read on a board.
 *
 * Each probe is a minimal program and a reading the CPU takes back: a register,
 * DOR / DOER, a FIFO flag, or the rounds a loop counts in a measured window.
 * Every probe prints one line "<point> <what>: <reading>"; the comment of its
 * program says what each reading of the open point gives.  The firmware only
 * reads and converts to integers.  Which reading the model takes is in
 * tools/ptmc/machine/params.py, and tests/ptmc/test_ptmc_probe.py checks that
 * the interpreter of the model gives what testcase.yaml asserts.
 *
 * Programs the PTM language can write are .ptm files compiled by ptmc during
 * the build (src/SConscript).  The others are written with the ptm_ins.h
 * macros: the ones it refuses by design (a JMP with a delay or at the end
 * address, a single output action in an IO that can stall, a shift and a
 * single action on one channel, a shift by 32 or more, the SET operations
 * NOP, ACCUM and REV*), the ones that need an
 * address known at link time, a FIFO configuration ptmc does not derive for
 * the program, twins of a .ptm loop that differ in the prescaler only, and X
 * read or written while a shift channel holds it.
 */
#include "probe.h"

PTM_CoreHandleTypeDef g_probe_core;

rt_err_t probe_claim(probe_load_t load)
{
    g_probe_core.core = PROBE_CORE;
    if (HAL_PTM_CoreInit(&g_probe_core) != HAL_OK)
    {
        rt_kprintf("    CoreInit of core %u failed\n", (unsigned)PROBE_CORE);
        return -RT_ERROR;
    }

    if (load(&g_probe_core) != HAL_OK)
    {
        rt_kprintf("    load failed\n");
        (void)HAL_PTM_CoreDeInit(&g_probe_core);
        return -RT_ERROR;
    }

    return RT_EOK;
}

/**
 * @brief  Load a hand written program the way a ptmc load function does.
 * @param  hcore Claimed core
 * @param  prog  Program and configuration
 * @retval HAL status of the first step that failed, HAL_OK otherwise
 */
static HAL_StatusTypeDef probe_load_words(PTM_CoreHandleTypeDef *hcore, const probe_words_t *prog)
{
    HAL_StatusTypeDef status;

    status = HAL_PTM_CoreLoadCode(hcore, prog->code, prog->words);
    if (status == HAL_OK)
    {
        status = HAL_PTM_CoreConfig(hcore, prog->cfg);
    }
    if (status == HAL_OK)
    {
        status = HAL_PTM_CoreConfigIo(hcore, prog->io);
    }
    if (status == HAL_OK)
    {
        status = HAL_PTM_CoreReset(hcore);
    }

    return status;
}

rt_err_t probe_claim_words(const probe_words_t *prog)
{
    g_probe_core.core = PROBE_CORE;
    if (HAL_PTM_CoreInit(&g_probe_core) != HAL_OK)
    {
        rt_kprintf("    CoreInit of core %u failed\n", (unsigned)PROBE_CORE);
        return -RT_ERROR;
    }

    if (probe_load_words(&g_probe_core, prog) != HAL_OK)
    {
        rt_kprintf("    load failed\n");
        (void)HAL_PTM_CoreDeInit(&g_probe_core);
        return -RT_ERROR;
    }

    return RT_EOK;
}

void probe_release(void)
{
    (void)HAL_PTM_CoreDeInit(&g_probe_core);
}

rt_err_t probe_run_to_end(void)
{
    PTM_CoreStatusTypeDef status;
    HAL_StatusTypeDef done;

    (void)HAL_PTM_CoreStart(&g_probe_core);
    done = HAL_PTM_CoreWaitDone(&g_probe_core, 100U);
    if (done == HAL_OK)
    {
        return RT_EOK;
    }

    (void)HAL_PTM_CoreGetStatus(&g_probe_core, &status);
    rt_kprintf("    the task did not complete (%s): pc = %u, running = %u, error = %u\n",
               (done == HAL_ERROR) ? "aborted" : "timeout", (unsigned)status.pc,
               (unsigned)status.running, (unsigned)status.error);
    (void)HAL_PTM_CoreStop(&g_probe_core);

    return -RT_ERROR;
}

void probe_set_outputs(uint16_t mask, uint16_t value, uint16_t enable)
{
    PTM_HandleTypeDef *hptm = HAL_PTM_GetHandle();

    (void)HAL_PTM_SetOutput(hptm, mask, value);
    (void)HAL_PTM_SetOutputEnable(hptm, mask, enable);
}

void probe_clear_outputs(uint16_t mask)
{
    probe_set_outputs(mask, 0U, 0U);
}

int main(void)
{
    rt_kprintf("PTM probes: the open points of the machine model, on core %u\n", (unsigned)PROBE_CORE);

    probe_cold();
    probe_time();
    probe_value();
    probe_fifo();
    probe_ofifo();
    probe_alu();
    probe_ram();

    rt_kprintf("\ndone\n");

    return 0;
}
