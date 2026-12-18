/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <string.h>

#include "unity.h"
#include "tlsf_test_common.h"

/* suite: tlsf_sys */

#ifdef RT_USING_TLSF

#ifdef RT_USING_FINSH
extern void list_tlsf(void);
#ifdef RT_USING_MEMTRACE
extern int memcheck(void);
extern int memtrace(int argc, char **argv);
#endif
#endif

static volatile rt_uint32_t s_malloc_hook_cnt;
static volatile rt_uint32_t s_free_hook_cnt;

static void _sys_test_malloc_hook(void *ptr, rt_size_t size)
{
    (void)ptr;
    (void)size;
    ++s_malloc_hook_cnt;
}

static void _sys_test_free_hook(void *ptr)
{
    (void)ptr;
    ++s_free_hook_cnt;
}

/* Verify system heap rt_malloc/calloc/realloc/align/free, stats, and rt_mem_is_sysheap(). */
void test_tlsf_sys_alloc_align_and_stats(void)
{
    rt_uint32_t total = 0U;
    rt_uint32_t used_before = 0U;
    rt_uint32_t used_after = 0U;
    rt_uint32_t max_used = 0U;
    uint8_t *buf;
    uint8_t *grown;
    uint8_t *zbuf;
    void *abuf;
    rt_size_t i;

    rt_memory_info(&total, &used_before, &max_used);
    TEST_ASSERT_GREATER_THAN_UINT32(0U, total);
    TEST_ASSERT_GREATER_THAN_UINT32(0U, rt_mem_available_size());

    buf = (uint8_t *)rt_malloc(137U);
    TEST_ASSERT_NOT_NULL(buf);
    TEST_ASSERT_EQUAL_UINT32(0U, (rt_uint32_t)((rt_ubase_t)buf & (RT_ALIGN_SIZE - 1U)));
    TEST_ASSERT_EQUAL_UINT8(1U, rt_mem_is_sysheap(buf));
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(137U, (rt_uint32_t)rt_mem_size(buf));
    tlsf_test_fill_pattern(buf, 137U, 0x77U);

    grown = (uint8_t *)rt_realloc(buf, 521U);
    TEST_ASSERT_NOT_NULL(grown);
    TEST_ASSERT_EQUAL_UINT32(0U, (rt_uint32_t)((rt_ubase_t)grown & (RT_ALIGN_SIZE - 1U)));
    tlsf_test_verify_pattern(grown, 137U, 0x77U);

    zbuf = (uint8_t *)rt_calloc(32U, 4U);
    TEST_ASSERT_NOT_NULL(zbuf);
    for (i = 0U; i < 128U; ++i)
    {
        TEST_ASSERT_EQUAL_UINT8(0U, zbuf[i]);
    }

    abuf = rt_malloc_align(256U, 32U);
    TEST_ASSERT_NOT_NULL(abuf);
    TEST_ASSERT_EQUAL_UINT32(0U, (rt_uint32_t)((rt_ubase_t)abuf & 31U));
    rt_free_align(abuf);

    rt_free(zbuf);
    rt_free(grown);

    rt_memory_info(&total, &used_after, &max_used);
    TEST_ASSERT_EQUAL_UINT32(used_before, used_after);
}

/* Verify malloc/free hooks fire on success and never fire free_hook on failed realloc. */
void test_tlsf_sys_hooks_and_failed_realloc(void)
{
#ifdef RT_USING_HOOK
    uint8_t *p;

    s_malloc_hook_cnt = 0U;
    s_free_hook_cnt = 0U;
    rt_malloc_sethook(_sys_test_malloc_hook);
    rt_free_sethook(_sys_test_free_hook);

    p = (uint8_t *)rt_malloc(128U);
    TEST_ASSERT_NOT_NULL(p);
    TEST_ASSERT_EQUAL_UINT32(1U, s_malloc_hook_cnt);
    TEST_ASSERT_EQUAL_UINT32(0U, s_free_hook_cnt);
    tlsf_test_fill_pattern(p, 128U, 0x93U);

    /* Impossible size must fail without invoking free_hook or corrupting p */
    TEST_ASSERT_NULL(rt_realloc(p, (rt_size_t)32U * 1024U * 1024U));
    TEST_ASSERT_EQUAL_UINT32(1U, s_malloc_hook_cnt);
    TEST_ASSERT_EQUAL_UINT32(0U, s_free_hook_cnt);
    tlsf_test_verify_pattern(p, 128U, 0x93U);

    rt_free(p);
    TEST_ASSERT_EQUAL_UINT32(1U, s_free_hook_cnt);

    rt_malloc_sethook(RT_NULL);
    rt_free_sethook(RT_NULL);
#else
    TEST_IGNORE_MESSAGE("RT_USING_HOOK is not enabled");
#endif
}

/* Verify secondary fallback heap linking, cross-heap realloc migration, and -RT_EBUSY unlink guard. */
void test_tlsf_sys_fallback_and_remove_busy(void)
{
    uint8_t *sp;
    uint8_t *migrated;
    rt_uint32_t sec_total = 0U;
    rt_uint32_t sec_used = 0U;
    rt_uint32_t sec_max = 0U;

    TEST_ASSERT_EQUAL_INT(RT_EOK,
                          rt_tlsf_init(&g_tlsf_heap_b, "sys_fb", g_tlsf_pool_b, sizeof(g_tlsf_pool_b)));
    TEST_ASSERT_EQUAL_INT(RT_EOK, rt_tlsf_add_to_sys(&g_tlsf_heap_b));
    rt_tlsf_info(&g_tlsf_heap_b, &sec_total, &sec_used, &sec_max);

    sp = (uint8_t *)rt_tlsf_alloc(&g_tlsf_heap_b, 256U);
    TEST_ASSERT_NOT_NULL(sp);
    tlsf_test_fill_pattern(sp, 256U, 0x5CU);
    TEST_ASSERT_EQUAL_UINT8(1U, rt_mem_is_sysheap(sp));

    /* Neither detach nor remove_from_sys may succeed while live allocations exist */
    TEST_ASSERT_EQUAL_INT(-RT_EBUSY, rt_tlsf_detach(&g_tlsf_heap_b));
    TEST_ASSERT_EQUAL_INT(-RT_EBUSY, rt_tlsf_remove_from_sys(&g_tlsf_heap_b));

    /* Growing past secondary pool capacity migrates the block into the primary system heap */
    if (rt_mem_available_size() > (sec_total + 4096U))
    {
        migrated = (uint8_t *)rt_realloc(sp, sec_total + 1024U);
        TEST_ASSERT_NOT_NULL(migrated);
        TEST_ASSERT_TRUE(migrated < g_tlsf_pool_b || migrated >= g_tlsf_pool_b + sizeof(g_tlsf_pool_b));
        tlsf_test_verify_pattern(migrated, 256U, 0x5CU);
        TEST_ASSERT_EQUAL_UINT32(0U, (rt_uint32_t)g_tlsf_heap_b.used_size);
        rt_free(migrated);
    }
    else
    {
        rt_free(sp);
        TEST_ASSERT_EQUAL_UINT32(0U, (rt_uint32_t)g_tlsf_heap_b.used_size);
    }

    TEST_ASSERT_EQUAL_INT(RT_EOK, rt_tlsf_remove_from_sys(&g_tlsf_heap_b));
    TEST_ASSERT_EQUAL_INT(RT_EOK, rt_tlsf_detach(&g_tlsf_heap_b));
}

/* Verify unlinked private heaps never migrate into the system heap on failed rt_realloc(). */
void test_tlsf_sys_private_heap_isolation(void)
{
    uint8_t *priv_p;
    rt_uint32_t priv_total = 0U;
    rt_uint32_t priv_used = 0U;
    rt_uint32_t priv_max = 0U;

    TEST_ASSERT_EQUAL_INT(RT_EOK,
                          rt_tlsf_init(&g_tlsf_heap_a, "priv_h", g_tlsf_pool_a, 16U * 1024U));
    rt_tlsf_info(&g_tlsf_heap_a, &priv_total, &priv_used, &priv_max);

    priv_p = (uint8_t *)rt_tlsf_alloc(&g_tlsf_heap_a, 128U);
    TEST_ASSERT_NOT_NULL(priv_p);
    TEST_ASSERT_EQUAL_UINT8(0U, rt_mem_is_sysheap(priv_p));
    tlsf_test_fill_pattern(priv_p, 128U, 0x4DU);

#ifdef RT_USING_HOOK
    s_malloc_hook_cnt = 0U;
    s_free_hook_cnt = 0U;
    rt_malloc_sethook(_sys_test_malloc_hook);
    rt_free_sethook(_sys_test_free_hook);
#endif

    /* Exceeds private pool capacity: must fail in place without migrating to system heap */
    TEST_ASSERT_NULL(rt_realloc(priv_p, priv_total + 4096U));
#ifdef RT_USING_HOOK
    TEST_ASSERT_EQUAL_UINT32(0U, s_free_hook_cnt);
    TEST_ASSERT_EQUAL_UINT32(0U, s_malloc_hook_cnt);
    rt_malloc_sethook(RT_NULL);
    rt_free_sethook(RT_NULL);
#endif
    TEST_ASSERT_EQUAL_UINT8(0U, rt_mem_is_sysheap(priv_p));
    tlsf_test_verify_pattern(priv_p, 128U, 0x4DU);
    TEST_ASSERT_EQUAL_INT(RT_EOK, rt_tlsf_check(&g_tlsf_heap_a));

    rt_tlsf_heap_free(&g_tlsf_heap_a, priv_p);
    TEST_ASSERT_EQUAL_INT(RT_EOK, rt_tlsf_detach(&g_tlsf_heap_a));
}

/* Verify FinSH diagnostics: memcheck(), list_tlsf() with 8-char name, and lock-free memtrace(). */
void test_tlsf_sys_shell_diagnostics(void)
{
#ifdef RT_USING_FINSH
    void *live_blk;

    /* Register a heap whose name fills RT_NAME_MAX bytes with no trailing NUL */
    TEST_ASSERT_EQUAL_INT(RT_EOK,
                          rt_tlsf_init(&g_tlsf_heap_a, "1234567890", g_tlsf_pool_a, sizeof(g_tlsf_pool_a)));
    list_tlsf();
    TEST_ASSERT_EQUAL_INT(RT_EOK, rt_tlsf_detach(&g_tlsf_heap_a));

#ifdef RT_USING_MEMTRACE
    live_blk = rt_malloc(96U);
    TEST_ASSERT_NOT_NULL(live_blk);
    TEST_ASSERT_EQUAL_INT(0, memcheck());
    TEST_ASSERT_EQUAL_INT(0, memtrace(0, RT_NULL));
    rt_free(live_blk);
    TEST_ASSERT_EQUAL_INT(0, memcheck());
#else
    (void)live_blk;
#endif
#else
    TEST_IGNORE_MESSAGE("RT_USING_FINSH is not enabled");
#endif
}

#endif /* RT_USING_TLSF */
