/*
 * SPDX-FileCopyrightText: 2026 HalfSweet
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Timing probes.
 *
 * A timing loop adds 1 to X every round and never ends.  It runs for a window
 * timed with the cycle counter of the HCPU (DWT->CYCCNT, which counts hclk);
 * X is then the number of rounds.  Each loop runs in a short and in a long
 * window, and
 *
 *     cycles per round = (window_long - window_short) / (PSC + 1)
 *                        / (count_long - count_short)
 *
 * so the fixed delays of the start and the stop drop out.  The cycles of one
 * instruction are the difference of two loops that differ in that instruction
 * only; loop_hold.ptm checks the clock this relies on.
 *
 * Error of one period, in core cycles: a count is off by less than one round
 * at each end of its window, and the latencies of the start and the stop
 * differ between two windows by at most PROBE_JITTER hclk cycles, that is
 * PROBE_JITTER / (PSC + 1) core cycles, which gives
 * 2 x (period + PROBE_JITTER / (PSC + 1)) / (count_long - count_short).  The
 * windows are long enough to keep that below 0.1 cycle for every loop here, so
 * a reading rounds to one integer only.
 */
#include "rthw.h"
#include "probe.h"
#include "loop_jmp.ptm.h"
#include "loop_set.ptm.h"
#include "loop_skip.ptm.h"
#include "loop_wrap.ptm.h"
#include "loop_wait.ptm.h"
#include "loop_event.ptm.h"
#include "loop_hold.ptm.h"

/** The two windows, in hclk cycles: about 4.4 ms and 17.5 ms at 240 MHz. */
#define PROBE_WINDOW_SHORT      (1UL << 20)
#define PROBE_WINDOW_LONG       (1UL << 22)

/** Bound, in hclk cycles, of the difference between the start and stop latencies
    of two windows: the same code with interrupts masked, in the cache after a
    first window that is not used. */
#define PROBE_JITTER            64U

/** Delay field of the JMPs of L4 and L5. */
#define PROBE_JMP_DLY           20U

/** Marks a derived value that has no reading. */
#define NO_READING              INT32_MIN

/** Timing loops, in the order they are measured and printed. */
enum
{
    L_JMP,          /**< L1  loop_jmp.ptm   */
    L_SET,          /**< L2  loop_set.ptm   */
    L_SKIP,         /**< L3  loop_skip.ptm  */
    L_JMP_DLY,      /**< L4  s_loop_jmp_dly */
    L_SKIP_DLY,     /**< L5  s_loop_skip_dly */
    L_WRAP,         /**< L6  loop_wrap.ptm  */
    L_WAIT,         /**< L7  loop_wait.ptm  */
    L_EVENT,        /**< L8  loop_event.ptm */
    L_HOLD,         /**< L9  loop_hold.ptm  */
    L_LDM,          /**< L10 loop_ldm       */
    L_STM,          /**< L11 loop_stm       */
    L_JMP_P1,       /**< L12 s_loop_jmp, PSC = 1 */
    L_LDM_P1,       /**< L13 loop_ldm, PSC = 1 */
    L_STM_P1,       /**< L14 loop_stm, PSC = 1 */
    L_JMP_P3,       /**< L15 s_loop_jmp, PSC = 3 */
    L_LDM_P3,       /**< L16 loop_ldm, PSC = 3 */
    L_STM_P3,       /**< L17 loop_stm, PSC = 3 */
    L_COUNT
};

/** Reading of one timing loop. */
typedef struct
{
    uint32_t count[2];      /**< rounds in the short and in the long window */
    uint32_t window[2];     /**< hclk cycles from the start to the stop */
    int32_t period_m;       /**< cycles per round, in thousandths; NO_READING if none */
    int32_t error_m;        /**< bound of the error of period_m, in thousandths */
} loop_reading_t;

/** One term of a derived value: coef x the period of loop. */
typedef struct
{
    int8_t coef;
    uint8_t loop;
} term_t;

static loop_reading_t s_loops[L_COUNT];

/** Word of HPSYS RAM that only L10 and L11 use.  The LDM reads it, which has no
    side effect, and the STM writes Y into it, 0 after the reset; nothing else
    reads it.  Its address is known at link time only, which the PTM language
    cannot take as the address of `mem[...]`. */
static volatile uint32_t s_probe_mem;

#define PROBE_MEM_ADDR          ((uint32_t)&s_probe_mem)

static const PTM_IoFifoInitTypeDef s_loop_io = {0};

/* L4: L1 (loop_jmp.ptm) with a delay on its taken JMP.  L4 - L1 = 20 when the
   delay of a taken JMP adds its cycles, 0 when it is ignored. */
static const uint32_t s_loop_jmp_dly[] =
{
    PTM_SET(PTM_B, PTM_ZERO, OP_ADD, 0),
    PTM_SET(PTM_X, PTM_X, OP_ADD, 1),
    PTM_JMP(-1, PTM_B, JMP_EQ, PTM_ZERO, PROBE_JMP_DLY),
    PTM_WAIT(0, 0, 0),
};

static const PTM_CoreCfgTypeDef s_loop_jmp_dly_cfg =
{
    .psc  = 0U,
    .rep  = 0U,
    .end0 = 3U,
    .end1 = 0U,
};

/* L5: L3 (loop_skip.ptm) with a delay on the JMP that is not taken.  L5 - L3 = 0
   when the delay belongs to the taken side only, 20 when a JMP spends
   it either way. */
static const uint32_t s_loop_skip_dly[] =
{
    PTM_SET(PTM_A, PTM_ZERO, OP_ADD, 0),
    PTM_SET(PTM_B, PTM_ZERO, OP_ADD, 0),
    PTM_SET(PTM_X, PTM_X, OP_ADD, 1),
    PTM_JMP(2, PTM_A, JMP_NEQ, PTM_ZERO, PROBE_JMP_DLY),
    PTM_JMP(-2, PTM_B, JMP_EQ, PTM_ZERO, 0),
    PTM_WAIT(0, 0, 0),
};

static const PTM_CoreCfgTypeDef s_loop_skip_dly_cfg =
{
    .psc  = 0U,
    .rep  = 0U,
    .end0 = 5U,
    .end1 = 0U,
};

/* L12 and L15: L1 (loop_jmp.ptm) with a prescaler, the reference of L13, L14,
   L16 and L17. */
static const uint32_t s_loop_jmp[] =
{
    PTM_SET(PTM_B, PTM_ZERO, OP_ADD, 0),
    PTM_SET(PTM_X, PTM_X, OP_ADD, 1),
    PTM_JMP(-1, PTM_B, JMP_EQ, PTM_ZERO, 0),
    PTM_WAIT(0, 0, 0),
};

static const PTM_CoreCfgTypeDef s_loop_jmp_cfg[] =
{
    {.psc = 1U, .rep = 0U, .end0 = 3U, .end1 = 0U},
    {.psc = 3U, .rep = 0U, .end0 = 3U, .end1 = 0U},
};

/* L10 and L11: L7 (loop_wait.ptm) with an LDM or an STM in place of the WAIT.
   L10 - L1 and L11 - L1 are the cycles of the access to s_probe_mem (P8).
   L13 / L14 and L16 / L17 are the same with PSC = 1 and 3, against
   L12 and L15: the same number of cycles at every PSC when the access takes a
   number of core cycles; 8 / (PSC + 1) when it takes 8 hclk cycles whatever
   the core clock. */
static const PTM_CoreCfgTypeDef s_loop_mem_cfg[] =
{
    {.psc = 0U, .rep = 0U, .end0 = 4U, .end1 = 0U},
    {.psc = 1U, .rep = 0U, .end0 = 4U, .end1 = 0U},
    {.psc = 3U, .rep = 0U, .end0 = 4U, .end1 = 0U},
};

/**
 * @brief  Run the loaded loop for one window.
 * @param  target Length of the window, in hclk cycles
 * @param  count  Rounds the loop counted
 * @param  window Measured length of the window, in hclk cycles
 * @retval RT_EOK, or -RT_ERROR when the core reported an error
 */
static rt_err_t loop_window(uint32_t target, uint32_t *count, uint32_t *window)
{
    PTM_CoreStatusTypeDef status;
    rt_base_t level;
    uint32_t start;

    if (HAL_PTM_CoreReset(&g_probe_core) != HAL_OK)
    {
        return -RT_ERROR;
    }
    (void)HAL_PTM_CoreSetReg(&g_probe_core, PTM_REG_X, 0U);

    level = rt_hw_interrupt_disable();
    start = HAL_DBG_DWT_GetCycles();
    (void)HAL_PTM_CoreStart(&g_probe_core);
    while ((HAL_DBG_DWT_GetCycles() - start) < target)
    {
    }
    (void)HAL_PTM_CoreStop(&g_probe_core);
    *window = HAL_DBG_DWT_GetCycles() - start;
    rt_hw_interrupt_enable(level);

    *count = HAL_PTM_CoreGetReg(&g_probe_core, PTM_REG_X);
    (void)HAL_PTM_CoreGetStatus(&g_probe_core, &status);
    if ((status.error != 0U) || (status.tcm_conflict != 0U))
    {
        rt_kprintf("    core error: pc = %u, error = %u, tcm conflict = %u\n", (unsigned)status.pc,
                   (unsigned)status.error, (unsigned)status.tcm_conflict);
        return -RT_ERROR;
    }

    return RT_EOK;
}

/**
 * @brief  Measure the loaded loop and print its reading.
 * @param  index Loop, L_xxx
 * @param  name  Name printed with the reading
 */
static void loop_measure(uint32_t index, const char *name)
{
    loop_reading_t *r = &s_loops[index];
    uint32_t warm_count;
    uint32_t warm_window;
    uint64_t span;
    uint64_t rounds;
    uint32_t div = (uint32_t)g_probe_core.Init.psc + 1U;

    r->period_m = NO_READING;
    if ((loop_window(PROBE_WINDOW_SHORT, &warm_count, &warm_window) != RT_EOK)
            || (loop_window(PROBE_WINDOW_SHORT, &r->count[0], &r->window[0]) != RT_EOK)
            || (loop_window(PROBE_WINDOW_LONG, &r->count[1], &r->window[1]) != RT_EOK)
            || (r->count[1] <= r->count[0]))
    {
        rt_kprintf("%s: no reading\n", name);
        return;
    }

    span = (uint64_t)(r->window[1] - r->window[0]);
    rounds = (uint64_t)(r->count[1] - r->count[0]) * div;
    r->period_m = (int32_t)((span * 1000U + rounds / 2U) / rounds);
    /* 2 x (period + PROBE_JITTER / div) / (rounds / div), rounded up. */
    r->error_m = (int32_t)((2000U * (span * div + (uint64_t)PROBE_JITTER * rounds) + rounds * rounds - 1U)
                           / (rounds * rounds));

    rt_kprintf("%s: period %dm +- %dm\n", name, (int)r->period_m, (int)r->error_m);
    rt_kprintf("    [count %u / %u, window %u / %u]\n", (unsigned)r->count[0], (unsigned)r->count[1],
               (unsigned)r->window[0], (unsigned)r->window[1]);
}

/**
 * @brief  Measure a loop compiled by ptmc.
 * @param  index Loop, L_xxx
 * @param  name  Name printed with the reading
 * @param  load  Load function of the loop
 */
static void loop_ptm(uint32_t index, const char *name, probe_load_t load)
{
    s_loops[index].period_m = NO_READING;
    if (probe_claim(load) != RT_EOK)
    {
        rt_kprintf("%s: no reading\n", name);
        return;
    }
    loop_measure(index, name);
    probe_release();
}

/**
 * @brief  Measure a hand written loop.
 * @param  index Loop, L_xxx
 * @param  name  Name printed with the reading
 * @param  prog  The loop
 */
static void loop_words(uint32_t index, const char *name, const probe_words_t *prog)
{
    s_loops[index].period_m = NO_READING;
    if (probe_claim_words(prog) != RT_EOK)
    {
        rt_kprintf("%s: no reading\n", name);
        return;
    }
    loop_measure(index, name);
    probe_release();
}

/**
 * @brief  Measure an LDM and an STM loop, whose words take the address of s_probe_mem.
 * @param  cfg      CCRx, which gives the prescaler
 * @param  ldm_loop L_xxx of the LDM loop
 * @param  ldm_name Name of the LDM loop
 * @param  stm_loop L_xxx of the STM loop
 * @param  stm_name Name of the STM loop
 */
static void loop_mem(const PTM_CoreCfgTypeDef *cfg, uint32_t ldm_loop, const char *ldm_name, uint32_t stm_loop,
                     const char *stm_name)
{
    const uint32_t loop_ldm[] =
    {
        PTM_SET(PTM_B, PTM_ZERO, OP_ADD, 0),
        PTM_SET(PTM_X, PTM_X, OP_ADD, 1),
        PTM_LDM(PTM_Y, PROBE_MEM_ADDR),
        PTM_JMP(-2, PTM_B, JMP_EQ, PTM_ZERO, 0),
        PTM_WAIT(0, 0, 0),
    };
    const uint32_t loop_stm[] =
    {
        PTM_SET(PTM_B, PTM_ZERO, OP_ADD, 0),
        PTM_SET(PTM_X, PTM_X, OP_ADD, 1),
        PTM_STM(PTM_Y, PROBE_MEM_ADDR),
        PTM_JMP(-2, PTM_B, JMP_EQ, PTM_ZERO, 0),
        PTM_WAIT(0, 0, 0),
    };
    const probe_words_t ldm = {loop_ldm, sizeof(loop_ldm) / sizeof(loop_ldm[0]), cfg, &s_loop_io};
    const probe_words_t stm = {loop_stm, sizeof(loop_stm) / sizeof(loop_stm[0]), cfg, &s_loop_io};

    loop_words(ldm_loop, ldm_name, &ldm);
    loop_words(stm_loop, stm_name, &stm);
}

/**
 * @brief  Print a value derived from loop periods, rounded to whole cycles.
 * @param  label   Probe and what it measures
 * @param  formula The derivation, printed with the reading
 * @param  terms   Terms of the derivation
 * @param  n       Number of terms
 */
static void print_cycles(const char *label, const char *formula, const term_t *terms, uint32_t n)
{
    int32_t value_m = 0;
    int32_t error_m = 0;
    int32_t rounded;
    uint32_t i;

    for (i = 0U; i < n; i++)
    {
        const loop_reading_t *r = &s_loops[terms[i].loop];

        if (r->period_m == NO_READING)
        {
            rt_kprintf("%s: no reading\n", label);
            return;
        }
        value_m += terms[i].coef * r->period_m;
        error_m += ((terms[i].coef < 0) ? -terms[i].coef : terms[i].coef) * r->error_m;
    }

    rounded = (value_m >= 0) ? ((value_m + 500) / 1000) : -((500 - value_m) / 1000);
    rt_kprintf("%s: %d cycle(s)", label, (int)rounded);
    rt_kprintf("  [%s = %dm +- %dm]\n", formula, (int)value_m, (int)error_m);
}

void probe_time(void)
{
    static const term_t set[] = {{1, L_SET}, {-1, L_JMP}};
    static const term_t taken[] = {{2, L_JMP}, {-1, L_SET}};
    static const term_t not_taken[] = {{1, L_SKIP}, {-1, L_JMP}};
    static const term_t dly_taken[] = {{1, L_JMP_DLY}, {-1, L_JMP}};
    static const term_t dly_not_taken[] = {{1, L_SKIP_DLY}, {-1, L_SKIP}};
    static const term_t wrap[] = {{1, L_WRAP}, {-2, L_SET}, {2, L_JMP}};
    static const term_t wait_trig[] = {{1, L_WAIT}, {-1, L_JMP}};
    static const term_t wait_event[] = {{1, L_EVENT}, {-1, L_JMP}};
    static const term_t hold[] = {{1, L_HOLD}, {-1, L_WAIT}};
    static const term_t ldm[] = {{1, L_LDM}, {-1, L_JMP}};
    static const term_t stm[] = {{1, L_STM}, {-1, L_JMP}};
    static const term_t ldm_p1[] = {{1, L_LDM_P1}, {-1, L_JMP_P1}};
    static const term_t stm_p1[] = {{1, L_STM_P1}, {-1, L_JMP_P1}};
    static const term_t ldm_p3[] = {{1, L_LDM_P3}, {-1, L_JMP_P3}};
    static const term_t stm_p3[] = {{1, L_STM_P3}, {-1, L_JMP_P3}};
    static const probe_words_t jmp_dly =
    {
        s_loop_jmp_dly, sizeof(s_loop_jmp_dly) / sizeof(s_loop_jmp_dly[0]), &s_loop_jmp_dly_cfg, &s_loop_io
    };
    static const probe_words_t skip_dly =
    {
        s_loop_skip_dly, sizeof(s_loop_skip_dly) / sizeof(s_loop_skip_dly[0]), &s_loop_skip_dly_cfg, &s_loop_io
    };
    static const probe_words_t jmp_p1 =
    {
        s_loop_jmp, sizeof(s_loop_jmp) / sizeof(s_loop_jmp[0]), &s_loop_jmp_cfg[0], &s_loop_io
    };
    static const probe_words_t jmp_p3 =
    {
        s_loop_jmp, sizeof(s_loop_jmp) / sizeof(s_loop_jmp[0]), &s_loop_jmp_cfg[1], &s_loop_io
    };

    rt_kprintf("\n[1] timing: rounds of a loop in a window of hclk cycles\n");

    /* HAL_DBG_DWT_Init() does not check that the counter exists. */
    HAL_DBG_DWT_Init();
    if ((DWT->CTRL & DWT_CTRL_NOCYCCNT_Msk) != 0U)
    {
        rt_kprintf("    the HCPU has no cycle counter: no timing reading\n");
        return;
    }

    rt_kprintf("C0 clock: hclk = %u Hz, windows of %u and %u hclk cycles\n",
               (unsigned)HAL_RCC_GetHCLKFreq(CORE_ID_HCPU), (unsigned)PROBE_WINDOW_SHORT,
               (unsigned)PROBE_WINDOW_LONG);

    loop_ptm(L_JMP, "L1 set; jmp", ptmp_loop_jmp_load);
    loop_ptm(L_SET, "L2 set; set; jmp", ptmp_loop_set_load);
    loop_ptm(L_SKIP, "L3 set; jmp not taken; jmp", ptmp_loop_skip_load);
    loop_words(L_JMP_DLY, "L4 set; jmp dly 20", &jmp_dly);
    loop_words(L_SKIP_DLY, "L5 set; jmp not taken dly 20; jmp", &skip_dly);
    loop_ptm(L_WRAP, "L6 set; set; wrap", ptmp_loop_wrap_load);
    loop_ptm(L_WAIT, "L7 set; wait; jmp", ptmp_loop_wait_load);
    loop_ptm(L_EVENT, "L8 set; wait evt; jmp", ptmp_loop_event_load);
    loop_ptm(L_HOLD, "L9 set; wait dly 250; jmp", ptmp_loop_hold_load);
    loop_mem(&s_loop_mem_cfg[0], L_LDM, "L10 set; ldm; jmp", L_STM, "L11 set; stm; jmp");
    loop_words(L_JMP_P1, "L12 set; jmp, PSC = 1", &jmp_p1);
    loop_mem(&s_loop_mem_cfg[1], L_LDM_P1, "L13 set; ldm; jmp, PSC = 1", L_STM_P1, "L14 set; stm; jmp, PSC = 1");
    loop_words(L_JMP_P3, "L15 set; jmp, PSC = 3", &jmp_p3);
    loop_mem(&s_loop_mem_cfg[2], L_LDM_P3, "L16 set; ldm; jmp, PSC = 3", L_STM_P3, "L17 set; stm; jmp, PSC = 3");

    print_cycles("C1 set", "L2 - L1", set, 2U);
    print_cycles("P1 jmp taken", "2 x L1 - L2", taken, 2U);
    print_cycles("P1 jmp not taken", "L3 - L1", not_taken, 2U);
    print_cycles("P1 dly 20 on a taken jmp", "L4 - L1", dly_taken, 2U);
    print_cycles("P1 dly 20 on a jmp not taken", "L5 - L3", dly_not_taken, 2U);
    print_cycles("P14 wrap from END0 to 0", "L6 - 2 x L2 + 2 x L1", wrap, 3U);
    print_cycles("P7 wait on TRIG0 that holds", "L7 - L1", wait_trig, 2U);
    print_cycles("P7 wait on EVT4 that is set", "L8 - L1", wait_event, 2U);
    print_cycles("C2 wait dly 250", "L9 - L7", hold, 2U);
    print_cycles("P8 ldm from HPSYS RAM", "L10 - L1", ldm, 2U);
    print_cycles("P8 stm to HPSYS RAM", "L11 - L1", stm, 2U);
    print_cycles("P8 ldm from HPSYS RAM, PSC = 1", "L13 - L12", ldm_p1, 2U);
    print_cycles("P8 stm to HPSYS RAM, PSC = 1", "L14 - L12", stm_p1, 2U);
    print_cycles("P8 ldm from HPSYS RAM, PSC = 3", "L16 - L15", ldm_p3, 2U);
    print_cycles("P8 stm to HPSYS RAM, PSC = 3", "L17 - L15", stm_p3, 2U);
}
