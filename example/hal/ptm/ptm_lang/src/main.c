/*
 * SPDX-FileCopyrightText: 2026 HalfSweet
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * PTM example: programs written in the PTM language.
 *
 * The .ptm files are compiled by ptmc during the build (env.PtmProgram() in
 * src/SConscript).  For each of them the build generates <stem>.ptm.c with
 * the instruction words, the configuration and the load function, and
 * <stem>.ptm.h with the load function and the constants of the program: the
 * core it runs on and the register of each `pub let`.  <stem>.ptm.lst lists
 * every word with the source line it comes from.
 *
 * The flow of a program that ends:
 *   HAL_PTM_CoreInit()      claim the core the header names
 *   ptmp_<unit>_load()      words, CCR, ICR and OCR, then a core reset
 *   HAL_PTM_CoreSetReg()    entry values of the pub variables
 *   HAL_PTM_CoreStart()     run it in polling mode
 *   HAL_PTM_CoreWaitDone()  wait for the end of the task
 *   HAL_PTM_CoreGetReg()    read the pub variables back
 *   HAL_PTM_CoreDeInit()    release the core
 *
 * checksum.ptm runs from RAM and does not end: it is stopped with
 * HAL_PTM_CoreStop() before HAL_PTM_CoreDeInit().  Its load function is
 * called the same way and needs no buffer from the caller.
 *
 * PTM exists on SF32LB57x only, and this HAL is enabled for the HCPU side.
 */
#include "rtthread.h"
#include "rthw.h"
#include "bf0_hal.h"
#include "count.ptm.h"
#include "pace.ptm.h"
#include "steps.ptm.h"
#include "checksum.ptm.h"

/* Entry values of the pub variables, <unit>_<variable>_ENTRY.  The values
   testcase.yaml expects are those the interpreters of ptmc compute from these
   (tests/ptmc/test_ptmc_example.py). */
#define COUNT_TOTAL_ENTRY       100U
#define PACE_LEFT_ENTRY         5U
#define STEPS_VALUE_ENTRY       5000U

/* Lower bound of a round of checksum.ptm, in core cycles: "a round takes >= k
   cycles" in checksum.ptm.lst.  test_ptmc_example.py checks it against the
   listing. */
#define CHECKSUM_ROUND_CYCLES   130U

/** hclk cycles in which the rounds of checksum.ptm are counted, about 4.4 ms at 240 MHz. */
#define CHECKSUM_WINDOW         (1UL << 20)

/* The words checksum.ptm adds up, then the word it writes their sum to.  A
   static array is in HPSYS RAM, which the PTM reaches over the bus and the
   HCPU does not cache.  test_ptmc_example.py reads this initializer. */
static volatile uint32_t checksum_table[] =
{
    0x00001000U, 0x00002000U, 0x0000F000U, 0x12340000U,
    0x0000FFFFU, 0x00000001U, 0xABCD8000U, 0x00008000U,
    0U,
};

#define CHECKSUM_SUM_INDEX      (sizeof(checksum_table) / sizeof(checksum_table[0]) - 1U)

/* A core handle must have static storage: the HAL keeps a pointer to it. */
static PTM_CoreHandleTypeDef ptm_core;

/**
 * @brief  Claim the core of a program and load the program into it.
 * @param  core Core the header of the program names, PTMP_<UNIT>_CORE
 * @param  load Load function of the program, ptmp_<unit>_load()
 * @retval RT_EOK when the core is claimed and loaded; otherwise -RT_ERROR, and
 *         the core is released again
 */
static rt_err_t ptm_claim_and_load(uint32_t core, HAL_StatusTypeDef (*load)(PTM_CoreHandleTypeDef *hcore))
{
    ptm_core.core = core;
    if (HAL_PTM_CoreInit(&ptm_core) != HAL_OK)
    {
        rt_kprintf("    CoreInit failed: is that core already taken?\n");
        return -RT_ERROR;
    }

    if (load(&ptm_core) != HAL_OK)
    {
        rt_kprintf("    load failed\n");
        (void)HAL_PTM_CoreDeInit(&ptm_core);
        return -RT_ERROR;
    }

    return RT_EOK;
}

static void ptm_run_count(void)
{
    rt_kprintf("\n[1] count.ptm: a counting loop on any core\n");

    if (ptm_claim_and_load(PTMP_COUNT_CORE, ptmp_count_load) != RT_EOK)
    {
        return;
    }

    /* The load ends with a core reset, which clears the registers: the entry
       values are written after it, before the start. */
    (void)HAL_PTM_CoreSetReg(&ptm_core, PTMP_COUNT_REG_TOTAL, COUNT_TOTAL_ENTRY);
    (void)HAL_PTM_CoreStart(&ptm_core);

    if (HAL_PTM_CoreWaitDone(&ptm_core, 1000U) == HAL_OK)
    {
        rt_kprintf("    completed: total = %u\n",
                   (unsigned)HAL_PTM_CoreGetReg(&ptm_core, PTMP_COUNT_REG_TOTAL));
    }
    else
    {
        rt_kprintf("    the task did not complete\n");
    }

    (void)HAL_PTM_CoreDeInit(&ptm_core);
}

static void ptm_run_pace(void)
{
    rt_kprintf("\n[2] pace.ptm: a count down at a fixed pace on core %u\n", (unsigned)PTMP_PACE_CORE);

    if (ptm_claim_and_load(PTMP_PACE_CORE, ptmp_pace_load) != RT_EOK)
    {
        return;
    }

    /* `rounds` keeps the 0 the reset of the load leaves in it. */
    (void)HAL_PTM_CoreSetReg(&ptm_core, PTMP_PACE_REG_LEFT, PACE_LEFT_ENTRY);
    (void)HAL_PTM_CoreStart(&ptm_core);

    if (HAL_PTM_CoreWaitDone(&ptm_core, 1000U) == HAL_OK)
    {
        rt_kprintf("    completed: left = %u, rounds = %u\n",
                   (unsigned)HAL_PTM_CoreGetReg(&ptm_core, PTMP_PACE_REG_LEFT),
                   (unsigned)HAL_PTM_CoreGetReg(&ptm_core, PTMP_PACE_REG_ROUNDS));
    }
    else
    {
        rt_kprintf("    the task did not complete\n");
    }

    (void)HAL_PTM_CoreDeInit(&ptm_core);
}

static void ptm_run_steps(void)
{
    rt_kprintf("\n[3] steps.ptm: wide constants, a comparison and repeat on any core\n");

    if (ptm_claim_and_load(PTMP_STEPS_CORE, ptmp_steps_load) != RT_EOK)
    {
        return;
    }

    /* `hits` keeps the 0 the reset of the load leaves in it. */
    (void)HAL_PTM_CoreSetReg(&ptm_core, PTMP_STEPS_REG_VALUE, STEPS_VALUE_ENTRY);
    (void)HAL_PTM_CoreStart(&ptm_core);

    if (HAL_PTM_CoreWaitDone(&ptm_core, 1000U) == HAL_OK)
    {
        rt_kprintf("    completed: value = %u, hits = %u\n",
                   (unsigned)HAL_PTM_CoreGetReg(&ptm_core, PTMP_STEPS_REG_VALUE),
                   (unsigned)HAL_PTM_CoreGetReg(&ptm_core, PTMP_STEPS_REG_HITS));
    }
    else
    {
        rt_kprintf("    the task did not complete\n");
    }

    (void)HAL_PTM_CoreDeInit(&ptm_core);
}

/**
 * @brief  Read the cycle counter and the rounds of checksum.ptm together.
 * @param  cycles hclk cycle count
 * @param  rounds `rounds` of the program
 */
static void checksum_sample(uint32_t *cycles, uint16_t *rounds)
{
    rt_base_t level = rt_hw_interrupt_disable();

    *cycles = HAL_DBG_DWT_GetCycles();
    *rounds = (uint16_t)HAL_PTM_CoreGetReg(&ptm_core, PTMP_CHECKSUM_REG_ROUNDS);
    rt_hw_interrupt_enable(level);
}

/**
 * @brief  Name of the RAM an address is in.
 * @param  addr Byte address
 * @retval "RAM0", "RAM1" or "RAM2", or NULL when it is in none of them
 */
static const char *checksum_ram_name(uint32_t addr)
{
    if ((addr >= HPSYS_RAM0_BASE) && (addr < HPSYS_RAM1_BASE))
    {
        return "RAM0";
    }
    if ((addr >= HPSYS_RAM1_BASE) && (addr < HPSYS_RAM2_BASE))
    {
        return "RAM1";
    }
    if ((addr >= HPSYS_RAM2_BASE) && (addr <= HPSYS_RAM_END))
    {
        return "RAM2";
    }
    return NULL;
}

/**
 * @brief  Time the rounds of the running checksum.ptm and compare them with the listing.
 *
 * The rounds are counted between two samples at least CHECKSUM_WINDOW hclk
 * cycles apart.  The interval can begin just before one count and end just
 * after another, so n counts take at least n - 1 whole rounds.  `rounds` is a
 * u16, and r1 - r0 modulo 2^16 is the count only while fewer than 65536 rounds
 * pass between the samples: an interval of at most 2 * CHECKSUM_WINDOW keeps
 * that for rounds of more than 32 hclk, and a longer one, when the sampling
 * loop was held off, is sampled again once.  PSC is 0, so a core cycle is an
 * hclk cycle.  The PC the CPU reads while the core is in RAM is a byte address
 * there, which tells the RAM the buffer is in: a word takes 8 hclk to fetch
 * from RAM0 and 6 from RAM1 or RAM2.
 */
static void checksum_time(void)
{
    PTM_CoreStatusTypeDef status;
    const char *ram = NULL;
    uint32_t t0;
    uint32_t t1;
    uint16_t r0;
    uint16_t r1;
    uint16_t rounds;
    uint32_t tries;

    /* HAL_DBG_DWT_Init() clears CYCCNT under any other thread that times with
       it, such as one in HAL_Delay_us(), and does not check that the counter
       exists. */
    if (0 == HAL_DBG_DWT_IsInit())
    {
        HAL_DBG_DWT_Init();
    }
    if ((DWT->CTRL & DWT_CTRL_NOCYCCNT_Msk) != 0U)
    {
        rt_kprintf("    the HCPU has no cycle counter: the rounds are not timed\n");
        return;
    }

    for (tries = 0U; tries < 2U; tries++)
    {
        checksum_sample(&t0, &r0);
        do
        {
            if ((ram == NULL) && (HAL_PTM_CoreGetStatus(&ptm_core, &status) == HAL_OK))
            {
                ram = checksum_ram_name(status.pc);
            }
            checksum_sample(&t1, &r1);
        }
        while ((t1 - t0) < CHECKSUM_WINDOW);
        if ((t1 - t0) <= 2U * CHECKSUM_WINDOW)
        {
            break;
        }
    }
    if (tries == 2U)
    {
        rt_kprintf("    the rounds are not timed: two intervals of more than %u hclk cycles\n",
                   (unsigned)(2U * CHECKSUM_WINDOW));
        return;
    }

    rounds = (uint16_t)(r1 - r0);
    if (rounds == 0U)
    {
        rt_kprintf("    no round in %u hclk cycles\n", (unsigned)(t1 - t0));
        return;
    }

    rt_kprintf("    from %s, a round takes %u cycles: %s the %u of the listing\n", (ram != NULL) ? ram : "?",
               (unsigned)(((t1 - t0) + rounds / 2U) / rounds),
               ((uint64_t)(rounds - 1U) * CHECKSUM_ROUND_CYCLES <= (uint64_t)(t1 - t0)) ? "at least" : "fewer than",
               (unsigned)CHECKSUM_ROUND_CYCLES);
}

static void ptm_run_checksum(void)
{
    rt_kprintf("\n[4] checksum.ptm: a checksum again every round, from RAM on any core\n");

    if (ptm_claim_and_load(PTMP_CHECKSUM_CORE, ptmp_checksum_load) != RT_EOK)
    {
        return;
    }

    (void)HAL_PTM_CoreSetReg(&ptm_core, PTMP_CHECKSUM_REG_TABLE, (uint32_t)(uintptr_t)checksum_table);
    (void)HAL_PTM_CoreStart(&ptm_core);

    checksum_time();

    /* Stop the core before it is released: a core reset while it fetches from
       RAM, which HAL_PTM_CoreDeInit() does, can leave the PTM unable to fetch
       from RAM until the module is reset. */
    (void)HAL_PTM_CoreStop(&ptm_core);
    rt_kprintf("    stopped: sum = 0x%04x\n", (unsigned)checksum_table[CHECKSUM_SUM_INDEX]);

    (void)HAL_PTM_CoreDeInit(&ptm_core);
}

int main(void)
{
    rt_kprintf("PTM example: programs written in the PTM language\n");

    ptm_run_count();
    ptm_run_pace();
    ptm_run_steps();
    ptm_run_checksum();

    rt_kprintf("\ndone\n");

    return 0;
}
