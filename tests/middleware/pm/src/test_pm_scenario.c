/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <rtthread.h>
#include <drivers/pm.h>

#include "bf0_hal.h"
#include "bf0_pm.h"
#include "drv_flash.h"
#include "unity.h"

#define PM_SCEN_TEST_STACK_SIZE   (2048)
#define PM_SCEN_JOIN_TIMEOUT_MS   (2000)
#define PM_SCEN_STRESS_TIMEOUT_MS (10000)
#define PM_SCEN_STRESS_ITERS      (50)

typedef struct
{
    pm_scenario_name_t scenario;
    volatile int done_flag;
    rt_bool_t sem_inited;
    struct rt_semaphore done_sem;
} race_worker_ctx_t;

typedef struct
{
    volatile int done_flag;
    rt_bool_t sem_inited;
    struct rt_semaphore done_sem;
} stress_worker_ctx_t;

/* Keep worker sync objects static so a timed-out worker cannot hit a dead stack. */
static race_worker_ctx_t s_race_start_ctx;
static race_worker_ctx_t s_race_stop_ctx;
static stress_worker_ctx_t s_stress_ui_ctx;
static stress_worker_ctx_t s_stress_audio_ctx;
#ifdef BSP_USING_SPI_NAND
    static stress_worker_ctx_t s_stress_nand_ctx;
#endif /* BSP_USING_SPI_NAND */

static rt_err_t _sync_sem_prepare(struct rt_semaphore *sem, rt_bool_t *inited, const char *name)
{
    if (*inited)
    {
        /* Reclaim a late-finishing worker before re-initializing; avoid RT_ASSERT. */
        if (rt_sem_take(sem, 0) != RT_EOK)
        {
            return -RT_EBUSY;
        }
        rt_sem_detach(sem);
        *inited = RT_FALSE;
    }

    if (rt_sem_init(sem, name, 0, RT_IPC_FLAG_FIFO) != RT_EOK)
    {
        return -RT_ERROR;
    }
    *inited = RT_TRUE;
    return RT_EOK;
}

static void _sync_sem_detach(struct rt_semaphore *sem, rt_bool_t *inited)
{
    if (*inited)
    {
        rt_sem_detach(sem);
        *inited = RT_FALSE;
    }
}

static void _pm_scenario_reset_idle(void)
{
    pm_scenario_stop(PM_SCENARIO_UI);
    pm_scenario_stop(PM_SCENARIO_AUDIO);
}

#ifdef BSP_USING_SPI_NAND
static void _race_start_entry(void *parameter)
{
    race_worker_ctx_t *ctx = (race_worker_ctx_t *)parameter;

    pm_scenario_start(ctx->scenario);
    ctx->done_flag = 1;
    rt_sem_release(&ctx->done_sem);
}

static void _race_stop_entry(void *parameter)
{
    race_worker_ctx_t *ctx = (race_worker_ctx_t *)parameter;

    pm_scenario_stop(ctx->scenario);
    ctx->done_flag = 1;
    rt_sem_release(&ctx->done_sem);
}

static void _run_nand_lock_race(pm_scenario_name_t scenario,
                                int *created_ok,
                                int *a_started_blocked,
                                int *b_finished_early,
                                rt_err_t *a_join_err,
                                rt_err_t *b_join_err,
                                rt_uint8_t *final_mode,
                                uint32_t *final_dbgr)
{
    rt_uint8_t main_prio;
    rt_thread_t worker_a;
    rt_thread_t worker_b;

    rt_err_t rc_a;
    rt_err_t rc_b;

    *created_ok = 0;
    *a_started_blocked = 0;
    *b_finished_early = 0;
    *a_join_err = -RT_ERROR;
    *b_join_err = -RT_ERROR;
    *final_mode = PM_RUN_MODE_MAX;
    *final_dbgr = 0;

    main_prio = rt_thread_self()->current_priority;
    if (main_prio < 3)
    {
        return;
    }

    rc_a = _sync_sem_prepare(&s_race_start_ctx.done_sem, &s_race_start_ctx.sem_inited, "pmr_a");
    rc_b = _sync_sem_prepare(&s_race_stop_ctx.done_sem, &s_race_stop_ctx.sem_inited, "pmr_b");
    if ((rc_a != RT_EOK) || (rc_b != RT_EOK))
    {
        /* Only detach semaphores freshly initialized by this call. */
        if (RT_EOK == rc_a)
        {
            _sync_sem_detach(&s_race_start_ctx.done_sem, &s_race_start_ctx.sem_inited);
        }
        if (RT_EOK == rc_b)
        {
            _sync_sem_detach(&s_race_stop_ctx.done_sem, &s_race_stop_ctx.sem_inited);
        }
        return;
    }

    _pm_scenario_reset_idle();

    s_race_start_ctx.scenario = scenario;
    s_race_start_ctx.done_flag = 0;
    s_race_stop_ctx.scenario = scenario;
    s_race_stop_ctx.done_flag = 0;

    worker_a = rt_thread_create("pm_ra",
                                _race_start_entry,
                                &s_race_start_ctx,
                                PM_SCEN_TEST_STACK_SIZE,
                                main_prio - 2,
                                5);
    worker_b = rt_thread_create("pm_rb",
                                _race_stop_entry,
                                &s_race_stop_ctx,
                                PM_SCEN_TEST_STACK_SIZE,
                                main_prio - 1,
                                5);
    if ((RT_NULL == worker_a) || (RT_NULL == worker_b))
    {
        if (worker_a != RT_NULL)
        {
            rt_thread_delete(worker_a);
        }
        if (worker_b != RT_NULL)
        {
            rt_thread_delete(worker_b);
        }
        _sync_sem_detach(&s_race_start_ctx.done_sem, &s_race_start_ctx.sem_inited);
        _sync_sem_detach(&s_race_stop_ctx.done_sem, &s_race_stop_ctx.sem_inited);
        return;
    }

    *created_ok = 1;

    /* Hold nand_lock so higher-priority worker_a blocks inside pm_scenario_start(). */
    rt_nand_lock();

    /* Strict priority preemption: worker_a runs immediately and blocks on nand_lock. */
    rt_thread_startup(worker_a);
    *a_started_blocked = (0 == s_race_start_ctx.done_flag);

    /*
     * worker_b preempts main:
     * - With mutex serialization, worker_b blocks on pm_scen until worker_a exits.
     * - Without it, worker_b finishes immediately while worker_a is still blocked.
     */
    rt_thread_startup(worker_b);
    *b_finished_early = s_race_stop_ctx.done_flag;

    /* Release lock and finish all cleanup before returning to Unity assertions. */
    rt_nand_unlock();

    *a_join_err = rt_sem_take(&s_race_start_ctx.done_sem,
                              rt_tick_from_millisecond(PM_SCEN_JOIN_TIMEOUT_MS));
    *b_join_err = rt_sem_take(&s_race_stop_ctx.done_sem,
                              rt_tick_from_millisecond(PM_SCEN_JOIN_TIMEOUT_MS));

    *final_mode = rt_pm_run_mode_get();
#ifdef SF32LB52X
    *final_dbgr = hwp_hpsys_rcc->DBGR;
#endif /* SF32LB52X */

    if (RT_EOK == *a_join_err)
    {
        _sync_sem_detach(&s_race_start_ctx.done_sem, &s_race_start_ctx.sem_inited);
    }
    if (RT_EOK == *b_join_err)
    {
        _sync_sem_detach(&s_race_stop_ctx.done_sem, &s_race_stop_ctx.sem_inited);
    }

    /* Skip reset if a worker timed out so we do not block on a leaked scenario mutex. */
    if ((RT_EOK == *a_join_err) && (RT_EOK == *b_join_err))
    {
        _pm_scenario_reset_idle();
    }
}
#endif /* BSP_USING_SPI_NAND */

static void _stress_ui_entry(void *parameter)
{
    stress_worker_ctx_t *ctx = (stress_worker_ctx_t *)parameter;
    int i;

    for (i = 0; i < PM_SCEN_STRESS_ITERS; i++)
    {
        pm_scenario_start(PM_SCENARIO_UI);
        rt_thread_yield();
        pm_scenario_stop(PM_SCENARIO_UI);
        rt_thread_yield();
    }

    ctx->done_flag = 1;
    rt_sem_release(&ctx->done_sem);
}

static void _stress_audio_entry(void *parameter)
{
    stress_worker_ctx_t *ctx = (stress_worker_ctx_t *)parameter;
    int i;

    for (i = 0; i < PM_SCEN_STRESS_ITERS; i++)
    {
        pm_scenario_start(PM_SCENARIO_AUDIO);
        rt_thread_yield();
        pm_scenario_stop(PM_SCENARIO_AUDIO);
        rt_thread_yield();
    }

    ctx->done_flag = 1;
    rt_sem_release(&ctx->done_sem);
}

#ifdef BSP_USING_SPI_NAND
static void _stress_nand_entry(void *parameter)
{
    stress_worker_ctx_t *ctx = (stress_worker_ctx_t *)parameter;
    int i;

    for (i = 0; i < PM_SCEN_STRESS_ITERS; i++)
    {
        rt_nand_lock();
        rt_thread_yield();
        rt_nand_unlock();
        rt_thread_yield();
    }

    ctx->done_flag = 1;
    rt_sem_release(&ctx->done_sem);
}
#endif /* BSP_USING_SPI_NAND */

/**
 * @brief Verify basic scenario transitions and AUDIO DBGR flag.
 */
void test_pm_scenario_state_transitions_and_audio_dbgr(void)
{
    _pm_scenario_reset_idle();
    TEST_ASSERT_EQUAL_UINT8(PM_RUN_MODE_MEDIUM_SPEED, rt_pm_run_mode_get());
#ifdef SF32LB52X
    TEST_ASSERT_EQUAL_HEX32(0, hwp_hpsys_rcc->DBGR & HPSYS_RCC_DBGR_FORCE_HP);
#endif /* SF32LB52X */

    pm_scenario_start(PM_SCENARIO_AUDIO);
    TEST_ASSERT_EQUAL_UINT8(PM_RUN_MODE_HIGH_SPEED, rt_pm_run_mode_get());
#ifdef SF32LB52X
    TEST_ASSERT_NOT_EQUAL(0, hwp_hpsys_rcc->DBGR & HPSYS_RCC_DBGR_FORCE_HP);
#endif /* SF32LB52X */

    pm_scenario_start(PM_SCENARIO_UI);
    TEST_ASSERT_EQUAL_UINT8(PM_RUN_MODE_HIGH_SPEED, rt_pm_run_mode_get());
#ifdef SF32LB52X
    TEST_ASSERT_NOT_EQUAL(0, hwp_hpsys_rcc->DBGR & HPSYS_RCC_DBGR_FORCE_HP);
#endif /* SF32LB52X */

    pm_scenario_stop(PM_SCENARIO_UI);
    TEST_ASSERT_EQUAL_UINT8(PM_RUN_MODE_HIGH_SPEED, rt_pm_run_mode_get());
#ifdef SF32LB52X
    TEST_ASSERT_NOT_EQUAL(0, hwp_hpsys_rcc->DBGR & HPSYS_RCC_DBGR_FORCE_HP);
#endif /* SF32LB52X */

    pm_scenario_stop(PM_SCENARIO_AUDIO);
    TEST_ASSERT_EQUAL_UINT8(PM_RUN_MODE_MEDIUM_SPEED, rt_pm_run_mode_get());
#ifdef SF32LB52X
    TEST_ASSERT_EQUAL_HEX32(0, hwp_hpsys_rcc->DBGR & HPSYS_RCC_DBGR_FORCE_HP);
#endif /* SF32LB52X */
}

/**
 * @brief Verify stop(UI) waits when start(UI) is blocked inside rt_nand_lock().
 */
void test_pm_scenario_start_nand_lock_vs_stop_serialized(void)
{
#ifdef BSP_USING_SPI_NAND
    int created_ok;
    int a_started_blocked;
    int b_finished_early;
    rt_err_t a_join_err;
    rt_err_t b_join_err;
    rt_uint8_t final_mode;
    uint32_t final_dbgr;

    /* Guard against rt_nand_lock() degrading to a no-op when nand_sys_init == 0. */
    TEST_ASSERT_NOT_NULL(rt_object_find("nandlock", RT_Object_Class_Semaphore));

    _run_nand_lock_race(PM_SCENARIO_UI,
                        &created_ok,
                        &a_started_blocked,
                        &b_finished_early,
                        &a_join_err,
                        &b_join_err,
                        &final_mode,
                        &final_dbgr);
    (void)final_dbgr;

    TEST_ASSERT_EQUAL_INT(1, created_ok);
    TEST_ASSERT_EQUAL_INT(1, a_started_blocked);
    TEST_ASSERT_EQUAL_INT(RT_EOK, a_join_err);
    TEST_ASSERT_EQUAL_INT(RT_EOK, b_join_err);
    TEST_ASSERT_EQUAL_INT(0, b_finished_early);
    TEST_ASSERT_EQUAL_UINT8(PM_RUN_MODE_MEDIUM_SPEED, final_mode);
#else
    TEST_IGNORE_MESSAGE("requires BSP_USING_SPI_NAND");
#endif /* BSP_USING_SPI_NAND */
}

/**
 * @brief Verify stop(AUDIO) waits when start(AUDIO) is blocked inside rt_nand_lock().
 */
void test_pm_scenario_audio_start_nand_lock_vs_stop_no_dbgr_clobber(void)
{
#ifdef BSP_USING_SPI_NAND
    int created_ok;
    int a_started_blocked;
    int b_finished_early;
    rt_err_t a_join_err;
    rt_err_t b_join_err;
    rt_uint8_t final_mode;
    uint32_t final_dbgr;

    /* Guard against rt_nand_lock() degrading to a no-op when nand_sys_init == 0. */
    TEST_ASSERT_NOT_NULL(rt_object_find("nandlock", RT_Object_Class_Semaphore));

    _run_nand_lock_race(PM_SCENARIO_AUDIO,
                        &created_ok,
                        &a_started_blocked,
                        &b_finished_early,
                        &a_join_err,
                        &b_join_err,
                        &final_mode,
                        &final_dbgr);

    TEST_ASSERT_EQUAL_INT(1, created_ok);
    TEST_ASSERT_EQUAL_INT(1, a_started_blocked);
    TEST_ASSERT_EQUAL_INT(RT_EOK, a_join_err);
    TEST_ASSERT_EQUAL_INT(RT_EOK, b_join_err);
    TEST_ASSERT_EQUAL_INT(0, b_finished_early);
    TEST_ASSERT_EQUAL_UINT8(PM_RUN_MODE_MEDIUM_SPEED, final_mode);
#ifdef SF32LB52X
    TEST_ASSERT_EQUAL_HEX32(0, final_dbgr & HPSYS_RCC_DBGR_FORCE_HP);
#endif /* SF32LB52X */
#else
    TEST_IGNORE_MESSAGE("requires BSP_USING_SPI_NAND");
#endif /* BSP_USING_SPI_NAND */
}

/**
 * @brief Stress concurrent UI, AUDIO, and NAND lock toggles across equal-priority threads.
 */
void test_pm_scenario_multithread_stress(void)
{
    rt_uint8_t main_prio;
    rt_thread_t t_ui;
    rt_thread_t t_audio;
    rt_err_t e_ui;
    rt_err_t e_audio;
    rt_uint8_t final_mode;
    rt_bool_t all_joined;
#ifdef SF32LB52X
    uint32_t final_dbgr = 0;
#endif /* SF32LB52X */
    rt_err_t rc_ui;
    rt_err_t rc_audio;
#ifdef BSP_USING_SPI_NAND
    rt_thread_t t_nand;
    rt_err_t e_nand;
    rt_err_t rc_nand;
#endif /* BSP_USING_SPI_NAND */

    main_prio = rt_thread_self()->current_priority;
    TEST_ASSERT_GREATER_OR_EQUAL_UINT8(2, main_prio);

    rc_ui = _sync_sem_prepare(&s_stress_ui_ctx.done_sem, &s_stress_ui_ctx.sem_inited, "pms_ui");
    rc_audio = _sync_sem_prepare(&s_stress_audio_ctx.done_sem, &s_stress_audio_ctx.sem_inited, "pms_au");
#ifdef BSP_USING_SPI_NAND
    rc_nand = _sync_sem_prepare(&s_stress_nand_ctx.done_sem, &s_stress_nand_ctx.sem_inited, "pms_nd");
#endif /* BSP_USING_SPI_NAND */

    if ((rc_ui != RT_EOK) || (rc_audio != RT_EOK)
#ifdef BSP_USING_SPI_NAND
            || (rc_nand != RT_EOK)
#endif /* BSP_USING_SPI_NAND */
       )
    {
        /* Only detach semaphores freshly initialized by this call. */
        if (RT_EOK == rc_ui)
        {
            _sync_sem_detach(&s_stress_ui_ctx.done_sem, &s_stress_ui_ctx.sem_inited);
        }
        if (RT_EOK == rc_audio)
        {
            _sync_sem_detach(&s_stress_audio_ctx.done_sem, &s_stress_audio_ctx.sem_inited);
        }
#ifdef BSP_USING_SPI_NAND
        if (RT_EOK == rc_nand)
        {
            _sync_sem_detach(&s_stress_nand_ctx.done_sem, &s_stress_nand_ctx.sem_inited);
        }
#endif /* BSP_USING_SPI_NAND */
        TEST_FAIL_MESSAGE("failed to prepare stress worker semaphore");
    }

    _pm_scenario_reset_idle();

    s_stress_ui_ctx.done_flag = 0;
    s_stress_audio_ctx.done_flag = 0;
#ifdef BSP_USING_SPI_NAND
    s_stress_nand_ctx.done_flag = 0;
#endif /* BSP_USING_SPI_NAND */

    t_ui = rt_thread_create("pm_sui",
                            _stress_ui_entry,
                            &s_stress_ui_ctx,
                            PM_SCEN_TEST_STACK_SIZE,
                            main_prio - 1,
                            2);
    t_audio = rt_thread_create("pm_sau",
                               _stress_audio_entry,
                               &s_stress_audio_ctx,
                               PM_SCEN_TEST_STACK_SIZE,
                               main_prio - 1,
                               2);
#ifdef BSP_USING_SPI_NAND
    t_nand = rt_thread_create("pm_snd",
                              _stress_nand_entry,
                              &s_stress_nand_ctx,
                              PM_SCEN_TEST_STACK_SIZE,
                              main_prio - 1,
                              2);
#endif /* BSP_USING_SPI_NAND */

    if ((RT_NULL == t_ui) || (RT_NULL == t_audio)
#ifdef BSP_USING_SPI_NAND
            || (RT_NULL == t_nand)
#endif /* BSP_USING_SPI_NAND */
       )
    {
        if (t_ui != RT_NULL)
        {
            rt_thread_delete(t_ui);
        }
        if (t_audio != RT_NULL)
        {
            rt_thread_delete(t_audio);
        }
#ifdef BSP_USING_SPI_NAND
        if (t_nand != RT_NULL)
        {
            rt_thread_delete(t_nand);
        }
        _sync_sem_detach(&s_stress_nand_ctx.done_sem, &s_stress_nand_ctx.sem_inited);
#endif /* BSP_USING_SPI_NAND */
        _sync_sem_detach(&s_stress_ui_ctx.done_sem, &s_stress_ui_ctx.sem_inited);
        _sync_sem_detach(&s_stress_audio_ctx.done_sem, &s_stress_audio_ctx.sem_inited);
        TEST_FAIL_MESSAGE("failed to create stress worker thread");
    }

    rt_thread_startup(t_ui);
    rt_thread_startup(t_audio);
#ifdef BSP_USING_SPI_NAND
    rt_thread_startup(t_nand);
#endif /* BSP_USING_SPI_NAND */

    e_ui = rt_sem_take(&s_stress_ui_ctx.done_sem,
                       rt_tick_from_millisecond(PM_SCEN_STRESS_TIMEOUT_MS));
    e_audio = rt_sem_take(&s_stress_audio_ctx.done_sem,
                          rt_tick_from_millisecond(PM_SCEN_STRESS_TIMEOUT_MS));
#ifdef BSP_USING_SPI_NAND
    e_nand = rt_sem_take(&s_stress_nand_ctx.done_sem,
                         rt_tick_from_millisecond(PM_SCEN_STRESS_TIMEOUT_MS));
#endif /* BSP_USING_SPI_NAND */

    final_mode = rt_pm_run_mode_get();
#ifdef SF32LB52X
    final_dbgr = hwp_hpsys_rcc->DBGR;
#endif /* SF32LB52X */

    if (RT_EOK == e_ui)
    {
        _sync_sem_detach(&s_stress_ui_ctx.done_sem, &s_stress_ui_ctx.sem_inited);
    }
    if (RT_EOK == e_audio)
    {
        _sync_sem_detach(&s_stress_audio_ctx.done_sem, &s_stress_audio_ctx.sem_inited);
    }
#ifdef BSP_USING_SPI_NAND
    if (RT_EOK == e_nand)
    {
        _sync_sem_detach(&s_stress_nand_ctx.done_sem, &s_stress_nand_ctx.sem_inited);
    }
#endif /* BSP_USING_SPI_NAND */

    all_joined = (RT_EOK == e_ui) && (RT_EOK == e_audio);
#ifdef BSP_USING_SPI_NAND
    all_joined = all_joined && (RT_EOK == e_nand);
#endif /* BSP_USING_SPI_NAND */

    /* Skip reset if a worker timed out so we do not block on a leaked scenario mutex. */
    if (all_joined)
    {
        _pm_scenario_reset_idle();
    }

    TEST_ASSERT_EQUAL_INT(RT_EOK, e_ui);
    TEST_ASSERT_EQUAL_INT(RT_EOK, e_audio);
#ifdef BSP_USING_SPI_NAND
    TEST_ASSERT_EQUAL_INT(RT_EOK, e_nand);
#endif /* BSP_USING_SPI_NAND */
    TEST_ASSERT_EQUAL_UINT8(PM_RUN_MODE_MEDIUM_SPEED, final_mode);
#ifdef SF32LB52X
    TEST_ASSERT_EQUAL_HEX32(0, final_dbgr & HPSYS_RCC_DBGR_FORCE_HP);
#endif /* SF32LB52X */

    pm_scenario_start(PM_SCENARIO_UI);
    TEST_ASSERT_EQUAL_UINT8(PM_RUN_MODE_HIGH_SPEED, rt_pm_run_mode_get());
    pm_scenario_stop(PM_SCENARIO_UI);
    TEST_ASSERT_EQUAL_UINT8(PM_RUN_MODE_MEDIUM_SPEED, rt_pm_run_mode_get());
}
