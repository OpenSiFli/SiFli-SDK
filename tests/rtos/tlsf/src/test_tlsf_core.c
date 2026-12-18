/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <string.h>

#include "unity.h"
#include "tlsf_test_common.h"

/* suite: tlsf_core */

/* Verify hole reuse, bidirectional coalescing, and 100% byte conservation. */
void test_tlsf_core_coalescing_and_conservation(void)
{
    rt_uint32_t total = 0U;
    rt_uint32_t used = 0U;
    rt_uint32_t max_used = 0U;
    uint8_t *p150;
    uint8_t *p100;
    uint8_t *p120;
    uint8_t *p200;
    uint8_t *p60;

    TEST_ASSERT_EQUAL_INT(RT_EOK,
                          rt_tlsf_init(&g_tlsf_heap_a, "t_coal", g_tlsf_pool_a, sizeof(g_tlsf_pool_a)));
    TEST_ASSERT_EQUAL_INT(RT_EOK, rt_tlsf_check(&g_tlsf_heap_a));

    rt_tlsf_info(&g_tlsf_heap_a, &total, &used, &max_used);
    TEST_ASSERT_GREATER_THAN_UINT32(12U * 1024U, total);
    TEST_ASSERT_EQUAL_UINT32(0U, used);
    TEST_ASSERT_EQUAL_UINT32(total, rt_tlsf_available_size(&g_tlsf_heap_a));

    p150 = (uint8_t *)rt_tlsf_alloc(&g_tlsf_heap_a, 150U);
    p100 = (uint8_t *)rt_tlsf_alloc(&g_tlsf_heap_a, 100U);
    p120 = (uint8_t *)rt_tlsf_alloc(&g_tlsf_heap_a, 120U);
    p200 = (uint8_t *)rt_tlsf_alloc(&g_tlsf_heap_a, 200U);
    TEST_ASSERT_NOT_NULL(p150);
    TEST_ASSERT_NOT_NULL(p100);
    TEST_ASSERT_NOT_NULL(p120);
    TEST_ASSERT_NOT_NULL(p200);

    tlsf_test_fill_pattern(p150, 150U, 0x15U);
    tlsf_test_fill_pattern(p100, 100U, 0x10U);
    tlsf_test_fill_pattern(p120, 120U, 0x12U);
    tlsf_test_fill_pattern(p200, 200U, 0x20U);

    /* Free sandwiched block and reuse it with a smaller request */
    rt_tlsf_free(p100);
    TEST_ASSERT_EQUAL_INT(RT_EOK, rt_tlsf_check(&g_tlsf_heap_a));

    p60 = (uint8_t *)rt_tlsf_alloc(&g_tlsf_heap_a, 60U);
    TEST_ASSERT_EQUAL_PTR(p100, p60);
    tlsf_test_fill_pattern(p60, 60U, 0x60U);
    TEST_ASSERT_EQUAL_INT(RT_EOK, rt_tlsf_check(&g_tlsf_heap_a));

    /* Verify neighbors remain untouched */
    tlsf_test_verify_pattern(p150, 150U, 0x15U);
    tlsf_test_verify_pattern(p120, 120U, 0x12U);
    tlsf_test_verify_pattern(p200, 200U, 0x20U);

    /* Free all blocks and confirm exact conservation */
    rt_tlsf_heap_free(&g_tlsf_heap_a, p120);
    rt_tlsf_heap_free(&g_tlsf_heap_a, p60);
    rt_tlsf_heap_free(&g_tlsf_heap_a, p200);
    rt_tlsf_heap_free(&g_tlsf_heap_a, p150);

    rt_tlsf_info(&g_tlsf_heap_a, &total, &used, &max_used);
    TEST_ASSERT_EQUAL_UINT32(0U, used);
    TEST_ASSERT_GREATER_THAN_UINT32(0U, max_used);
    TEST_ASSERT_EQUAL_UINT32(total, rt_tlsf_available_size(&g_tlsf_heap_a));
    TEST_ASSERT_EQUAL_INT(RT_EOK, rt_tlsf_check(&g_tlsf_heap_a));
    TEST_ASSERT_EQUAL_INT(RT_EOK, rt_tlsf_detach(&g_tlsf_heap_a));
}

/* Verify invalid arguments, integer overflows (including SIZE_MAX), and oversized init guards. */
void test_tlsf_core_boundaries_and_overflow(void)
{
    struct rt_tlsf_heap copy;
    void *near_max = (void *)(~(rt_ubase_t)0U - 2U);
    const rt_size_t align_msb = ((rt_size_t)1U << (sizeof(rt_size_t) * 8U - 1U));
    const rt_size_t align_fl_max = ((rt_size_t)1U << 26U);
#if defined(_WIN64) || defined(__LP64__)
    const rt_size_t huge_pool_size = ((rt_size_t)1U << 33U);
#else
    const rt_size_t huge_pool_size = ((rt_size_t)1U << 27U);
#endif
    void *fake_low = (void *)((rt_ubase_t)0x10000U);

    /* Invalid init parameters */
    TEST_ASSERT_EQUAL_INT(-RT_EINVAL, rt_tlsf_init(RT_NULL, "bad", g_tlsf_pool_a, sizeof(g_tlsf_pool_a)));
    TEST_ASSERT_EQUAL_INT(-RT_EINVAL, rt_tlsf_init(&g_tlsf_heap_a, "bad", RT_NULL, sizeof(g_tlsf_pool_a)));
    TEST_ASSERT_EQUAL_INT(-RT_EINVAL, rt_tlsf_init(&g_tlsf_heap_a, "bad", g_tlsf_pool_a, 0U));
    TEST_ASSERT_EQUAL_INT(-RT_EINVAL, rt_tlsf_init(&g_tlsf_heap_a, "wrap", near_max, 2U));
    TEST_ASSERT_EQUAL_INT(-RT_ENOMEM, rt_tlsf_init(&g_tlsf_heap_a, "tiny", g_tlsf_pool_a, 256U));

    /* Oversized init must fail cleanly without modifying heap or touching fake_low */
    rt_memset(&g_tlsf_heap_a, 0x5A, sizeof(g_tlsf_heap_a));
    copy = g_tlsf_heap_a;
    TEST_ASSERT_EQUAL_INT(-RT_ENOMEM, rt_tlsf_init(&g_tlsf_heap_a, "oversz", fake_low, huge_pool_size));
    TEST_ASSERT_EQUAL_MEMORY(&copy, &g_tlsf_heap_a, sizeof(g_tlsf_heap_a));

    /* Stale RT_TLSF_HEAP_MAGIC in uninitialized struct must not block valid init */
    g_tlsf_heap_a.magic = RT_TLSF_HEAP_MAGIC;
    TEST_ASSERT_EQUAL_INT(RT_EOK,
                          rt_tlsf_init(&g_tlsf_heap_a, "t_bnd", g_tlsf_pool_a, sizeof(g_tlsf_pool_a)));
    TEST_ASSERT_EQUAL_INT(-RT_EBUSY,
                          rt_tlsf_init(&g_tlsf_heap_a, "dup", g_tlsf_pool_b, sizeof(g_tlsf_pool_b)));

    /* Allocation boundary & overflow checks */
    TEST_ASSERT_NULL(rt_tlsf_alloc(&g_tlsf_heap_a, 0U));
    TEST_ASSERT_NULL(rt_tlsf_alloc(&g_tlsf_heap_a, (rt_size_t) -1));
    TEST_ASSERT_NULL(rt_tlsf_alloc(&g_tlsf_heap_a, (rt_size_t) -4));
    TEST_ASSERT_NULL(rt_tlsf_calloc(&g_tlsf_heap_a, 0U, 16U));
    TEST_ASSERT_NULL(rt_tlsf_calloc(&g_tlsf_heap_a, 16U, 0U));
    TEST_ASSERT_NULL(rt_tlsf_calloc(&g_tlsf_heap_a, (rt_size_t) -1, 2U));
    TEST_ASSERT_NULL(rt_tlsf_memalign(&g_tlsf_heap_a, 0U, 32U));
    TEST_ASSERT_NULL(rt_tlsf_memalign(&g_tlsf_heap_a, 3U, 32U));
    TEST_ASSERT_NULL(rt_tlsf_memalign(&g_tlsf_heap_a, 6U, 32U));
    TEST_ASSERT_NULL(rt_tlsf_memalign(&g_tlsf_heap_a, align_msb, 32U));
    TEST_ASSERT_NULL(rt_tlsf_memalign(&g_tlsf_heap_a, align_msb, (rt_size_t) -1));
    TEST_ASSERT_NULL(rt_tlsf_memalign(&g_tlsf_heap_a, align_fl_max, 32U));

    /* NULL free is a safe no-op */
    rt_tlsf_free(RT_NULL);
    rt_tlsf_heap_free(&g_tlsf_heap_a, RT_NULL);
    TEST_ASSERT_EQUAL_UINT32(0U, (rt_uint32_t)g_tlsf_heap_a.used_size);
    TEST_ASSERT_EQUAL_INT(RT_EOK, rt_tlsf_check(&g_tlsf_heap_a));
    TEST_ASSERT_EQUAL_INT(RT_EOK, rt_tlsf_detach(&g_tlsf_heap_a));
}

/* Verify power-of-two memalign (4B..4096B) and tight-pool large alignment. */
void test_tlsf_core_memalign_and_large_align(void)
{
    static const rt_size_t aligns[] = { 4U, 8U, 16U, 32U, 64U, 128U, 256U, 512U, 1024U, 2048U, 4096U };
    const rt_size_t tight_pool_sz = (sizeof(void *) == 8U) ? (14U * 1024U) : (9U * 1024U);
    rt_size_t i;
    void *p;

    TEST_ASSERT_EQUAL_INT(RT_EOK,
                          rt_tlsf_init(&g_tlsf_heap_a, "t_algn", g_tlsf_pool_a, sizeof(g_tlsf_pool_a)));

    for (i = 0U; i < (sizeof(aligns) / sizeof(aligns[0])); ++i)
    {
        uint8_t *blk = (uint8_t *)rt_tlsf_memalign(&g_tlsf_heap_a, aligns[i], 64U + i * 7U);
        TEST_ASSERT_NOT_NULL(blk);
        TEST_ASSERT_EQUAL_UINT32(0U, (rt_uint32_t)((rt_ubase_t)blk & (aligns[i] - 1U)));
        tlsf_test_fill_pattern(blk, 64U + i * 7U, (uint8_t)(0x30U + i));
        tlsf_test_verify_pattern(blk, 64U + i * 7U, (uint8_t)(0x30U + i));
        rt_tlsf_heap_free(&g_tlsf_heap_a, blk);
    }
    TEST_ASSERT_EQUAL_UINT32(0U, (rt_uint32_t)g_tlsf_heap_a.used_size);
    TEST_ASSERT_EQUAL_INT(RT_EOK, rt_tlsf_check(&g_tlsf_heap_a));
    TEST_ASSERT_EQUAL_INT(RT_EOK, rt_tlsf_detach(&g_tlsf_heap_a));

    /* Large alignment (4096) must succeed inside a pool with < 8192 bytes available */
    TEST_ASSERT_EQUAL_INT(RT_EOK,
                          rt_tlsf_init(&g_tlsf_heap_a, "t_lgal", g_tlsf_pool_a, tight_pool_sz));
    TEST_ASSERT_LESS_THAN_UINT32(8192U, rt_tlsf_available_size(&g_tlsf_heap_a));
    p = rt_tlsf_memalign(&g_tlsf_heap_a, 4096U, 64U);
    TEST_ASSERT_NOT_NULL(p);
    TEST_ASSERT_EQUAL_UINT32(0U, (rt_uint32_t)((rt_ubase_t)p & 4095U));
    rt_tlsf_heap_free(&g_tlsf_heap_a, p);
    TEST_ASSERT_EQUAL_UINT32(0U, (rt_uint32_t)g_tlsf_heap_a.used_size);
    TEST_ASSERT_EQUAL_INT(RT_EOK, rt_tlsf_check(&g_tlsf_heap_a));
    TEST_ASSERT_EQUAL_INT(RT_EOK, rt_tlsf_detach(&g_tlsf_heap_a));
}

/* Verify in-place shrink/grow, forced relocation, RT_ALIGN_SIZE guarantee, and data integrity. */
void test_tlsf_core_realloc_in_place_and_relocate(void)
{
    uint8_t *p1;
    uint8_t *p2;
    void *barrier;
    rt_size_t i;

    TEST_ASSERT_EQUAL_INT(RT_EOK,
                          rt_tlsf_init(&g_tlsf_heap_a, "t_rlc", g_tlsf_pool_a, sizeof(g_tlsf_pool_a)));

    /* NULL ptr acts as alloc; size 0 acts as free */
    p1 = (uint8_t *)rt_tlsf_realloc(&g_tlsf_heap_a, RT_NULL, 128U);
    TEST_ASSERT_NOT_NULL(p1);
    TEST_ASSERT_EQUAL_UINT32(0U, (rt_uint32_t)((rt_ubase_t)p1 & (RT_ALIGN_SIZE - 1U)));
    tlsf_test_fill_pattern(p1, 128U, 0x41U);

    /* In-place grow when tail is free */
    p2 = (uint8_t *)rt_tlsf_realloc(&g_tlsf_heap_a, p1, 512U);
    TEST_ASSERT_EQUAL_PTR(p1, p2);
    tlsf_test_verify_pattern(p2, 128U, 0x41U);

    /* In-place shrink */
    p1 = (uint8_t *)rt_tlsf_realloc(&g_tlsf_heap_a, p2, 64U);
    TEST_ASSERT_EQUAL_PTR(p2, p1);
    tlsf_test_verify_pattern(p1, 64U, 0x41U);
    TEST_ASSERT_NULL(rt_tlsf_realloc(&g_tlsf_heap_a, p1, 0U));
    TEST_ASSERT_EQUAL_UINT32(0U, (rt_uint32_t)g_tlsf_heap_a.used_size);

    /* Forced relocation across varied sizes must preserve RT_ALIGN_SIZE and contents */
    for (i = 0U; i < 16U; ++i)
    {
        const rt_size_t init_sz = 19U + i * 7U;
        const rt_size_t grow_sz = init_sz + 141U + i * 11U;

        p1 = (uint8_t *)rt_tlsf_alloc(&g_tlsf_heap_a, init_sz);
        barrier = rt_tlsf_alloc(&g_tlsf_heap_a, 24U);
        TEST_ASSERT_NOT_NULL(p1);
        TEST_ASSERT_NOT_NULL(barrier);
        tlsf_test_fill_pattern(p1, init_sz, (uint8_t)(0x20U + i));

        p2 = (uint8_t *)rt_tlsf_realloc(&g_tlsf_heap_a, p1, grow_sz);
        TEST_ASSERT_NOT_NULL(p2);
        TEST_ASSERT_NOT_EQUAL(p1, p2);
        TEST_ASSERT_EQUAL_UINT32(0U, (rt_uint32_t)((rt_ubase_t)p2 & (RT_ALIGN_SIZE - 1U)));
        tlsf_test_verify_pattern(p2, init_sz, (uint8_t)(0x20U + i));

        rt_tlsf_heap_free(&g_tlsf_heap_a, barrier);
        rt_tlsf_heap_free(&g_tlsf_heap_a, p2);
    }

    TEST_ASSERT_EQUAL_UINT32(0U, (rt_uint32_t)g_tlsf_heap_a.used_size);
    TEST_ASSERT_EQUAL_INT(RT_EOK, rt_tlsf_check(&g_tlsf_heap_a));
    TEST_ASSERT_EQUAL_INT(RT_EOK, rt_tlsf_detach(&g_tlsf_heap_a));
}

/* Verify dynamic add_pool/remove_pool, overlap rejection, and busy pool guard. */
void test_tlsf_core_multi_pool_lifecycle(void)
{
    rt_uint32_t cap1 = 0U;
    rt_uint32_t cap2 = 0U;
    rt_uint32_t used = 0U;
    rt_uint32_t max_used = 0U;
    void *plug;
    void *in_pool_b;

    TEST_ASSERT_EQUAL_INT(RT_EOK,
                          rt_tlsf_init(&g_tlsf_heap_a, "t_mp", g_tlsf_pool_a, sizeof(g_tlsf_pool_a)));
    rt_tlsf_info(&g_tlsf_heap_a, &cap1, &used, &max_used);

    /* Overlapping region must be rejected */
    TEST_ASSERT_EQUAL_INT(-RT_EBUSY,
                          rt_tlsf_add_pool(&g_tlsf_heap_a, g_tlsf_pool_a + 1024U, 8U * 1024U));
    TEST_ASSERT_EQUAL_INT(-RT_EBUSY,
                          rt_tlsf_init(&g_tlsf_heap_b, "ovlp", g_tlsf_pool_a + 512U, 12U * 1024U));

    /* Attach secondary pool */
    TEST_ASSERT_EQUAL_INT(RT_EOK,
                          rt_tlsf_add_pool(&g_tlsf_heap_a, g_tlsf_pool_b, sizeof(g_tlsf_pool_b)));
    rt_tlsf_info(&g_tlsf_heap_a, &cap2, &used, &max_used);
    TEST_ASSERT_GREATER_THAN_UINT32(cap1 + 16U * 1024U, cap2);

    /* Primary pool cannot be removed */
    TEST_ASSERT_EQUAL_INT(-RT_EINVAL, rt_tlsf_remove_pool(&g_tlsf_heap_a, g_tlsf_pool_a));

    /* Allocate a block in pool_b and confirm busy pool cannot be removed */
    plug = rt_tlsf_alloc(&g_tlsf_heap_a, cap1 - 512U);
    TEST_ASSERT_NOT_NULL(plug);
    in_pool_b = rt_tlsf_alloc(&g_tlsf_heap_a, 4U * 1024U);
    TEST_ASSERT_NOT_NULL(in_pool_b);
    TEST_ASSERT_TRUE((uint8_t *)in_pool_b >= g_tlsf_pool_b &&
                     (uint8_t *)in_pool_b < g_tlsf_pool_b + sizeof(g_tlsf_pool_b));
    TEST_ASSERT_EQUAL_INT(-RT_EBUSY, rt_tlsf_remove_pool(&g_tlsf_heap_a, g_tlsf_pool_b));

    /* Free block in pool_b -> removal succeeds and capacity drops back to cap1 */
    rt_tlsf_heap_free(&g_tlsf_heap_a, in_pool_b);
    TEST_ASSERT_EQUAL_INT(RT_EOK, rt_tlsf_remove_pool(&g_tlsf_heap_a, g_tlsf_pool_b));
    rt_tlsf_info(&g_tlsf_heap_a, &cap2, &used, &max_used);
    TEST_ASSERT_EQUAL_UINT32(cap1, cap2);

    rt_tlsf_heap_free(&g_tlsf_heap_a, plug);
    TEST_ASSERT_EQUAL_UINT32(0U, (rt_uint32_t)g_tlsf_heap_a.used_size);
    TEST_ASSERT_EQUAL_INT(RT_EOK, rt_tlsf_check(&g_tlsf_heap_a));
    TEST_ASSERT_EQUAL_INT(RT_EOK, rt_tlsf_detach(&g_tlsf_heap_a));
}

/* Verify rt_tlsf_check() safely reports -RT_ERROR on corrupted metadata without crashing or looping. */
void test_tlsf_core_corrupt_heap_check(void)
{
    void *b1;
    void *b2;
    void *b3;
    rt_size_t *b1_sz;
    rt_size_t orig_b1_sz;
    void **b3_prev_phys;
    void *orig_b3_prev;
    void **b2_next_free;
    void *orig_b2_next_free;
#ifdef RT_USING_TLSF
    const rt_size_t trace_off = (rt_size_t)rt_mem_header_size() - sizeof(rt_size_t);
#else
    const rt_size_t trace_off = 0U;
#endif

    TEST_ASSERT_EQUAL_INT(RT_EOK,
                          rt_tlsf_init(&g_tlsf_heap_a, "t_chk", g_tlsf_pool_a, sizeof(g_tlsf_pool_a)));
    b1 = rt_tlsf_alloc(&g_tlsf_heap_a, 128U);
    b2 = rt_tlsf_alloc(&g_tlsf_heap_a, 128U);
    b3 = rt_tlsf_alloc(&g_tlsf_heap_a, 128U);
    TEST_ASSERT_NOT_NULL(b1);
    TEST_ASSERT_NOT_NULL(b2);
    TEST_ASSERT_NOT_NULL(b3);

    rt_tlsf_heap_free(&g_tlsf_heap_a, b2);
    TEST_ASSERT_EQUAL_INT(RT_EOK, rt_tlsf_check(&g_tlsf_heap_a));

    /* 1. Huge corrupted block size (unsigned wraparound attempt) */
    b1_sz = (rt_size_t *)((uint8_t *)b1 - trace_off - sizeof(rt_size_t));
    orig_b1_sz = *b1_sz;
    *b1_sz = ((~(rt_size_t)0U) & ~((rt_size_t)3U));
    TEST_ASSERT_EQUAL_INT(-RT_ERROR, rt_tlsf_check(&g_tlsf_heap_a));
    *b1_sz = orig_b1_sz;
    TEST_ASSERT_EQUAL_INT(RT_EOK, rt_tlsf_check(&g_tlsf_heap_a));

    /* 2. Corrupted prev_phys_block pointer */
    b3_prev_phys = (void **)((uint8_t *)b3 - trace_off - sizeof(rt_size_t) - sizeof(void *));
    orig_b3_prev = *b3_prev_phys;
    *b3_prev_phys = (void *)(rt_ubase_t)0xDEAD0000U;
    TEST_ASSERT_EQUAL_INT(-RT_ERROR, rt_tlsf_check(&g_tlsf_heap_a));
    *b3_prev_phys = orig_b3_prev;
    TEST_ASSERT_EQUAL_INT(RT_EOK, rt_tlsf_check(&g_tlsf_heap_a));

    /* 3. Corrupted free-list pointers: NULL, self-cycle, and out-of-pool address */
    b2_next_free = (void **)((uint8_t *)b2 - trace_off);
    orig_b2_next_free = *b2_next_free;

    *b2_next_free = RT_NULL;
    TEST_ASSERT_EQUAL_INT(-RT_ERROR, rt_tlsf_check(&g_tlsf_heap_a));

    *b2_next_free = (void *)((uint8_t *)b2 - trace_off - sizeof(rt_size_t) - sizeof(void *));
    TEST_ASSERT_EQUAL_INT(-RT_ERROR, rt_tlsf_check(&g_tlsf_heap_a));

    *b2_next_free = (void *)(rt_ubase_t)0x00001234U;
    TEST_ASSERT_EQUAL_INT(-RT_ERROR, rt_tlsf_check(&g_tlsf_heap_a));

    *b2_next_free = orig_b2_next_free;
    TEST_ASSERT_EQUAL_INT(RT_EOK, rt_tlsf_check(&g_tlsf_heap_a));

    rt_tlsf_heap_free(&g_tlsf_heap_a, b1);
    rt_tlsf_heap_free(&g_tlsf_heap_a, b3);
    TEST_ASSERT_EQUAL_INT(RT_EOK, rt_tlsf_detach(&g_tlsf_heap_a));
}
