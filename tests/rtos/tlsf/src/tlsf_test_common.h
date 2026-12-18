/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef __TLSF_TEST_COMMON_H__
#define __TLSF_TEST_COMMON_H__

#include <stdint.h>
#include <rtthread.h>
#include <rttlsf.h>

#define TLSF_TEST_POOL_A_SIZE   (24U * 1024U)
#define TLSF_TEST_POOL_B_SIZE   (24U * 1024U)
#define TLSF_TEST_BKP_BUF_SIZE  (24U * 1024U)

extern struct rt_tlsf_heap g_tlsf_heap_a;
extern struct rt_tlsf_heap g_tlsf_heap_b;
extern uint8_t g_tlsf_pool_a[TLSF_TEST_POOL_A_SIZE];
extern uint8_t g_tlsf_pool_b[TLSF_TEST_POOL_B_SIZE];
extern uint8_t g_tlsf_bkp_buf[TLSF_TEST_BKP_BUF_SIZE];

typedef struct
{
    const void *region_start;
    rt_size_t   region_size;
    rt_uint32_t match_count;
} tlsf_test_region_filter_t;

void tlsf_test_fill_pattern(uint8_t *buf, rt_size_t len, uint8_t seed);
void tlsf_test_verify_pattern(const uint8_t *buf, rt_size_t len, uint8_t seed);
rt_bool_t tlsf_test_region_filter(const void *pool_start, rt_size_t pool_size, void *user_data);
rt_ubase_t tlsf_test_xor_codec(void *dst, const void *src, rt_ubase_t src_size, rt_ubase_t dst_size);
rt_ubase_t tlsf_test_failing_codec(void *dst, const void *src, rt_ubase_t src_size, rt_ubase_t dst_size);

#endif /* __TLSF_TEST_COMMON_H__ */
