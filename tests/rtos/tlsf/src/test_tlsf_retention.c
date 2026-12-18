/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <string.h>

#include "unity.h"
#include "tlsf_test_common.h"

/* suite: tlsf_retention */

typedef struct
{
    rt_uint32_t call_count;
    rt_uint32_t total_bytes;
    rt_uint32_t fail_after_calls;
} tlsf_test_dump_ctx_t;

static rt_uint32_t _test_dump_cb(rt_uint32_t addr, rt_uint32_t len, void *user_data, rt_uint32_t *actual_len)
{
    tlsf_test_dump_ctx_t *ctx = (tlsf_test_dump_ctx_t *)user_data;

    (void)addr;
    if (ctx->fail_after_calls > 0U && ctx->call_count >= ctx->fail_after_calls)
    {
        if (actual_len != RT_NULL)
        {
            *actual_len = 0U;
        }
        return 0U;
    }
    ++ctx->call_count;
    ctx->total_bytes += len;
    if (actual_len != RT_NULL)
    {
        *actual_len = len;
    }
    return len;
}

/* Verify uncompressed backup/restore preserves live blocks and free-list consistency. */
void test_tlsf_retention_backup_restore_roundtrip(void)
{
    uint8_t *p1;
    uint8_t *p2;
    uint8_t *p3;
    uint8_t *p4;
    rt_uint32_t used_size = 0U;

    TEST_ASSERT_EQUAL_INT(RT_EOK,
                          rt_tlsf_init(&g_tlsf_heap_a, "t_bkp", g_tlsf_pool_a, sizeof(g_tlsf_pool_a)));
    p1 = (uint8_t *)rt_tlsf_alloc(&g_tlsf_heap_a, 256U);
    p2 = (uint8_t *)rt_tlsf_alloc(&g_tlsf_heap_a, 512U);
    p3 = (uint8_t *)rt_tlsf_alloc(&g_tlsf_heap_a, 1024U);
    TEST_ASSERT_NOT_NULL(p1);
    TEST_ASSERT_NOT_NULL(p2);
    TEST_ASSERT_NOT_NULL(p3);

    tlsf_test_fill_pattern(p1, 256U, 0x11U);
    tlsf_test_fill_pattern(p2, 512U, 0x22U);
    tlsf_test_fill_pattern(p3, 1024U, 0x33U);
    rt_tlsf_heap_free(&g_tlsf_heap_a, p2); /* Create an active hole */

    TEST_ASSERT_EQUAL_INT(RT_EOK,
                          rt_tlsf_backup(&g_tlsf_heap_a, g_tlsf_bkp_buf,
                                         sizeof(g_tlsf_bkp_buf), &used_size, RT_NULL));
    TEST_ASSERT_GREATER_THAN_UINT32(0U, used_size);
    TEST_ASSERT_LESS_THAN_UINT32(sizeof(g_tlsf_pool_a), used_size);

    /* Simulate SRAM power loss by wiping pool memory */
    rt_memset(g_tlsf_pool_a, 0x00, sizeof(g_tlsf_pool_a));

    TEST_ASSERT_EQUAL_INT(RT_EOK,
                          rt_tlsf_restore(&g_tlsf_heap_a, g_tlsf_bkp_buf, used_size, RT_NULL));
    TEST_ASSERT_EQUAL_INT(RT_EOK, rt_tlsf_check(&g_tlsf_heap_a));
    tlsf_test_verify_pattern(p1, 256U, 0x11U);
    tlsf_test_verify_pattern(p3, 1024U, 0x33U);

    /* Verify post-restore allocations and frees work cleanly */
    p4 = (uint8_t *)rt_tlsf_alloc(&g_tlsf_heap_a, 384U);
    TEST_ASSERT_NOT_NULL(p4);
    rt_tlsf_heap_free(&g_tlsf_heap_a, p4);
    rt_tlsf_heap_free(&g_tlsf_heap_a, p1);
    rt_tlsf_heap_free(&g_tlsf_heap_a, p3);
    TEST_ASSERT_EQUAL_UINT32(0U, (rt_uint32_t)g_tlsf_heap_a.used_size);
    TEST_ASSERT_EQUAL_INT(RT_EOK, rt_tlsf_check(&g_tlsf_heap_a));
    TEST_ASSERT_EQUAL_INT(RT_EOK, rt_tlsf_detach(&g_tlsf_heap_a));
}

/* Verify compressed backup/restore, failing decompressor cleanup, retry, and detach. */
void test_tlsf_retention_compressed_and_failure_retry(void)
{
    uint8_t *p;
    rt_uint32_t used_size = 0U;

    TEST_ASSERT_EQUAL_INT(RT_EOK,
                          rt_tlsf_init(&g_tlsf_heap_a, "t_cmp", g_tlsf_pool_a, sizeof(g_tlsf_pool_a)));
    p = (uint8_t *)rt_tlsf_alloc(&g_tlsf_heap_a, 300U);
    TEST_ASSERT_NOT_NULL(p);
    tlsf_test_fill_pattern(p, 300U, 0x5DU);

    TEST_ASSERT_EQUAL_INT(RT_EOK,
                          rt_tlsf_backup(&g_tlsf_heap_a, g_tlsf_bkp_buf,
                                         sizeof(g_tlsf_bkp_buf), &used_size, tlsf_test_xor_codec));
    TEST_ASSERT_GREATER_THAN_UINT32(0U, used_size);

    /* Failing decompressor must return RT_ERROR and invalidate heap cleanly */
    TEST_ASSERT_EQUAL_INT(RT_ERROR,
                          rt_tlsf_restore(&g_tlsf_heap_a, g_tlsf_bkp_buf, used_size, tlsf_test_failing_codec));
    TEST_ASSERT_EQUAL_UINT32(0U, g_tlsf_heap_a.magic);
    TEST_ASSERT_NULL(g_tlsf_heap_a.tlsf_ctrl);

    /* Retrying with a valid decompressor must reconstruct the heap cleanly */
    rt_memset(g_tlsf_pool_a, 0x00, sizeof(g_tlsf_pool_a));
    TEST_ASSERT_EQUAL_INT(RT_EOK,
                          rt_tlsf_restore(&g_tlsf_heap_a, g_tlsf_bkp_buf, used_size, tlsf_test_xor_codec));
    TEST_ASSERT_EQUAL_UINT32(RT_TLSF_HEAP_MAGIC, g_tlsf_heap_a.magic);
    TEST_ASSERT_EQUAL_INT(RT_EOK, rt_tlsf_check(&g_tlsf_heap_a));
    tlsf_test_verify_pattern(p, 300U, 0x5DU);

    /* Detach after failed decompression must also succeed cleanly */
    TEST_ASSERT_EQUAL_INT(RT_ERROR,
                          rt_tlsf_restore(&g_tlsf_heap_a, g_tlsf_bkp_buf, used_size, tlsf_test_failing_codec));
    TEST_ASSERT_EQUAL_INT(RT_EOK, rt_tlsf_detach(&g_tlsf_heap_a));
}

/* Verify pool-filtered selective backup/restore keeps retained secondary pool untouched in place. */
void test_tlsf_retention_filtered_mixed_pools(void)
{
    tlsf_test_region_filter_t f_a = { g_tlsf_pool_a, sizeof(g_tlsf_pool_a), 0U };
    tlsf_test_region_filter_t f_b = { g_tlsf_pool_b, sizeof(g_tlsf_pool_b), 0U };
    uint8_t *in_a;
    uint8_t *in_b;
    void *plug;
    rt_uint32_t cap_a = 0U;
    rt_uint32_t used = 0U;
    rt_uint32_t max_used = 0U;
    rt_uint32_t bkp_len = 0U;

    TEST_ASSERT_EQUAL_INT(RT_EOK,
                          rt_tlsf_init(&g_tlsf_heap_a, "t_mix", g_tlsf_pool_a, sizeof(g_tlsf_pool_a)));
    rt_tlsf_info(&g_tlsf_heap_a, &cap_a, &used, &max_used);
    TEST_ASSERT_EQUAL_INT(RT_EOK,
                          rt_tlsf_add_pool(&g_tlsf_heap_a, g_tlsf_pool_b, sizeof(g_tlsf_pool_b)));

    TEST_ASSERT_TRUE(rt_tlsf_has_pool(&g_tlsf_heap_a, tlsf_test_region_filter, &f_a));
    TEST_ASSERT_TRUE(rt_tlsf_has_pool(&g_tlsf_heap_a, tlsf_test_region_filter, &f_b));

    in_a = (uint8_t *)rt_tlsf_alloc(&g_tlsf_heap_a, 256U);
    plug = rt_tlsf_alloc(&g_tlsf_heap_a, cap_a - 1024U);
    in_b = (uint8_t *)rt_tlsf_alloc(&g_tlsf_heap_a, 4096U);
    TEST_ASSERT_NOT_NULL(in_a);
    TEST_ASSERT_NOT_NULL(plug);
    TEST_ASSERT_NOT_NULL(in_b);
    TEST_ASSERT_TRUE(in_b >= g_tlsf_pool_b && in_b < g_tlsf_pool_b + sizeof(g_tlsf_pool_b));

    tlsf_test_fill_pattern(in_a, 256U, 0xA1U);
    tlsf_test_fill_pattern(in_b, 4096U, 0xB2U);
    rt_tlsf_heap_free(&g_tlsf_heap_a, plug);

    /* Back up only pool_a (simulated non-retention SRAM); pool_b stays retained in place */
    f_a.match_count = 0U;
    TEST_ASSERT_EQUAL_INT(RT_EOK,
                          rt_tlsf_backup_filtered(&g_tlsf_heap_a, g_tlsf_bkp_buf,
                                  sizeof(g_tlsf_bkp_buf), &bkp_len,
                                  RT_NULL, tlsf_test_region_filter, &f_a));
    TEST_ASSERT_LESS_THAN_UINT32(4096U, bkp_len);

    /* Wipe ONLY pool_a; leave pool_b intact as hardware-retained RAM */
    rt_memset(g_tlsf_pool_a, 0x00, sizeof(g_tlsf_pool_a));

    TEST_ASSERT_EQUAL_INT(RT_EOK,
                          rt_tlsf_restore(&g_tlsf_heap_a, g_tlsf_bkp_buf, bkp_len, RT_NULL));
    TEST_ASSERT_EQUAL_INT(RT_EOK, rt_tlsf_check(&g_tlsf_heap_a));
    tlsf_test_verify_pattern(in_a, 256U, 0xA1U);
    tlsf_test_verify_pattern(in_b, 4096U, 0xB2U);

    rt_tlsf_heap_free(&g_tlsf_heap_a, in_a);
    rt_tlsf_heap_free(&g_tlsf_heap_a, in_b);
    TEST_ASSERT_EQUAL_UINT32(0U, (rt_uint32_t)g_tlsf_heap_a.used_size);
    TEST_ASSERT_EQUAL_INT(RT_EOK, rt_tlsf_check(&g_tlsf_heap_a));
    TEST_ASSERT_EQUAL_INT(RT_EOK, rt_tlsf_detach(&g_tlsf_heap_a));
}

/* Verify tampered backup rejection, filtered coredump export, and RT_EFULL propagation. */
void test_tlsf_retention_coredump_and_tamper_guards(void)
{
    tlsf_test_dump_ctx_t dump_ctx;
    tlsf_test_region_filter_t f_a = { g_tlsf_pool_a, sizeof(g_tlsf_pool_a), 0U };
    uint8_t *p;
    rt_uint32_t bkp_len = 0U;
    rt_uint32_t dump_sz = 0U;
    rt_uint32_t actual_sz = 0U;

    TEST_ASSERT_EQUAL_INT(RT_EOK,
                          rt_tlsf_init(&g_tlsf_heap_a, "t_dmp", g_tlsf_pool_a, sizeof(g_tlsf_pool_a)));
    p = (uint8_t *)rt_tlsf_alloc(&g_tlsf_heap_a, 512U);
    TEST_ASSERT_NOT_NULL(p);
    tlsf_test_fill_pattern(p, 512U, 0x6EU);

    /* Tampered backup header magic must be rejected before touching live heap */
    TEST_ASSERT_EQUAL_INT(RT_EOK,
                          rt_tlsf_backup(&g_tlsf_heap_a, g_tlsf_bkp_buf,
                                         sizeof(g_tlsf_bkp_buf), &bkp_len, RT_NULL));
    g_tlsf_bkp_buf[0] ^= 0xFFU;
    TEST_ASSERT_EQUAL_INT(RT_ERROR,
                          rt_tlsf_restore(&g_tlsf_heap_a, g_tlsf_bkp_buf, bkp_len, RT_NULL));
    TEST_ASSERT_EQUAL_INT(RT_EOK, rt_tlsf_check(&g_tlsf_heap_a));
    tlsf_test_verify_pattern(p, 512U, 0x6EU);

    /* Full and filtered coredump must succeed and report non-zero dumped bytes */
    rt_memset(&dump_ctx, 0, sizeof(dump_ctx));
    TEST_ASSERT_EQUAL_INT(RT_EOK,
                          rt_tlsf_dump_filtered(&g_tlsf_heap_a, _test_dump_cb, &dump_ctx,
                                  tlsf_test_region_filter, &f_a, &dump_sz, &actual_sz));
    TEST_ASSERT_GREATER_THAN_UINT32(0U, dump_ctx.call_count);
    TEST_ASSERT_EQUAL_UINT32(dump_sz, actual_sz);
    TEST_ASSERT_EQUAL_UINT32(dump_ctx.total_bytes, dump_sz);

    /* Callback returning RT_EFULL must propagate immediately */
    rt_memset(&dump_ctx, 0, sizeof(dump_ctx));
    dump_ctx.fail_after_calls = 1U;
    TEST_ASSERT_EQUAL_INT(RT_EFULL,
                          rt_tlsf_dump(&g_tlsf_heap_a, _test_dump_cb, &dump_ctx, RT_NULL, RT_NULL));

    rt_tlsf_heap_free(&g_tlsf_heap_a, p);
    TEST_ASSERT_EQUAL_INT(RT_EOK, rt_tlsf_detach(&g_tlsf_heap_a));
}
