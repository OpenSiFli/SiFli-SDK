/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <string.h>

#include "unity.h"
#include "tlsf_test_common.h"

struct rt_tlsf_heap g_tlsf_heap_a;
struct rt_tlsf_heap g_tlsf_heap_b;

ALIGN(8) uint8_t g_tlsf_pool_a[TLSF_TEST_POOL_A_SIZE];
ALIGN(8) uint8_t g_tlsf_pool_b[TLSF_TEST_POOL_B_SIZE];
ALIGN(8) uint8_t g_tlsf_bkp_buf[TLSF_TEST_BKP_BUF_SIZE];

void setUp(void)
{
    rt_memset(&g_tlsf_heap_a, 0, sizeof(g_tlsf_heap_a));
    rt_memset(&g_tlsf_heap_b, 0, sizeof(g_tlsf_heap_b));
}

void tearDown(void)
{
#if defined(RT_USING_TLSF) && defined(RT_USING_HOOK)
    rt_malloc_sethook(RT_NULL);
    rt_free_sethook(RT_NULL);
#endif
    /* Best-effort cleanup if a Unity assertion aborted a test early */
    if (g_tlsf_heap_a.magic == RT_TLSF_HEAP_MAGIC)
    {
        (void)rt_tlsf_detach(&g_tlsf_heap_a);
    }
    if (g_tlsf_heap_b.magic == RT_TLSF_HEAP_MAGIC)
    {
        (void)rt_tlsf_detach(&g_tlsf_heap_b);
    }
}

void tlsf_test_fill_pattern(uint8_t *buf, rt_size_t len, uint8_t seed)
{
    rt_size_t i;

    for (i = 0U; i < len; ++i)
    {
        buf[i] = (uint8_t)(((i * 17U) + seed) & 0xFFU);
    }
}

void tlsf_test_verify_pattern(const uint8_t *buf, rt_size_t len, uint8_t seed)
{
    rt_size_t i;

    for (i = 0U; i < len; ++i)
    {
        TEST_ASSERT_EQUAL_UINT8((uint8_t)(((i * 17U) + seed) & 0xFFU), buf[i]);
    }
}

rt_bool_t tlsf_test_region_filter(const void *pool_start, rt_size_t pool_size, void *user_data)
{
    tlsf_test_region_filter_t *ctx = (tlsf_test_region_filter_t *)user_data;
    const rt_ubase_t ps = (rt_ubase_t)pool_start;
    const rt_ubase_t rs = (rt_ubase_t)ctx->region_start;

    (void)pool_size;
    if (ps >= rs && ps < (rs + ctx->region_size))
    {
        ++ctx->match_count;
        return RT_TRUE;
    }
    return RT_FALSE;
}

rt_ubase_t tlsf_test_xor_codec(void *dst, const void *src, rt_ubase_t src_size, rt_ubase_t dst_size)
{
    const uint8_t *s = (const uint8_t *)src;
    uint8_t *d = (uint8_t *)dst;
    rt_ubase_t i;

    if (src_size > dst_size)
    {
        return 0U;
    }
    for (i = 0U; i < src_size; ++i)
    {
        d[i] = (uint8_t)(s[i] ^ 0x5AU);
    }
    return src_size;
}

rt_ubase_t tlsf_test_failing_codec(void *dst, const void *src, rt_ubase_t src_size, rt_ubase_t dst_size)
{
    (void)dst;
    (void)src;
    (void)src_size;
    (void)dst_size;
    return 0U;
}
