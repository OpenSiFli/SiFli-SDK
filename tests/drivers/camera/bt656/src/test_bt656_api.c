/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Driver API behaviour that does not need a video source: return values, the
 * format table's internal consistency, the decoder's I2C presence and the
 * source-select bounds. A bench with the board and the decoder but no video
 * generator still gets a verdict from this suite.
 *
 * Every case establishes the state it asserts on instead of relying on the one
 * the previous case left behind: the runner walks the registry in one session.
 */

#include <rtthread.h>

#include "unity.h"
#include "bt656.h"

/**
 * @brief  Init is idempotent: a second call neither fails nor resets state.
 */
void test_bt656_api_init_idempotent(void)
{
    TEST_ASSERT_EQUAL(RT_EOK, bt656_init());
    TEST_ASSERT_EQUAL(RT_EOK, bt656_init());
}

/**
 * @brief  get(RT_NULL) is rejected before the state is looked at.
 *
 * @details The NULL check runs first in bt656_get(), so this case holds even
 *          while capture is running.
 */
void test_bt656_api_get_null_frame(void)
{
    TEST_ASSERT_EQUAL(RT_EOK, bt656_init());
    TEST_ASSERT_EQUAL(-RT_EINVAL, bt656_get(RT_NULL, 0));
}

/**
 * @brief  get() before start() is refused, not made to spin.
 */
void test_bt656_api_get_before_start(void)
{
    struct bt656_frame frame;

    TEST_ASSERT_EQUAL(RT_EOK, bt656_init());
    /* A previous case may have left capture running; stop() is a no-op when it
       did not, so this also covers the "already stopped" path. */
    TEST_ASSERT_EQUAL(RT_EOK, bt656_stop());

    TEST_ASSERT_EQUAL(-RT_EIO, bt656_get(&frame, 0));
    TEST_ASSERT_NULL(frame.data);
    TEST_ASSERT_NULL(frame.token);
}

/**
 * @brief  The format table describes packed YUV422 consistently.
 *
 * @details stride is two bytes per pixel and frame_bytes is one whole
 *          frame/field, which is the contract the capture layer relies on when
 *          it validates the pool. Deriving the expectation from the reported
 *          geometry keeps this case valid for every format the Kconfig choice
 *          can select, instead of pinning one resolution here.
 */
void test_bt656_api_format_geometry(void)
{
    const struct bt656_format *fmt;

    TEST_ASSERT_EQUAL(RT_EOK, bt656_init());
    fmt = bt656_get_format();
    TEST_ASSERT_NOT_NULL(fmt);
    TEST_ASSERT_NOT_NULL(fmt->name);

    TEST_ASSERT_TRUE(fmt->width > 0U);
    TEST_ASSERT_TRUE(fmt->height > 0U);
    TEST_ASSERT_EQUAL_UINT32((rt_uint32_t)fmt->width * 2U, fmt->stride);
    TEST_ASSERT_EQUAL_UINT32((rt_uint32_t)fmt->stride * fmt->height,
                             fmt->frame_bytes);
}

/**
 * @brief  The counters can be read at any time, including before start.
 *
 * @details Each pointer is filled, so a NULL write leaves the sentinel in
 *          place and the case fails instead of reading uninitialised memory.
 */
void test_bt656_api_stats_readable(void)
{
    rt_uint32_t frames = 0xFFFFFFFFU;
    rt_uint32_t dropped = 0xFFFFFFFFU;
    rt_uint32_t errors = 0xFFFFFFFFU;

    TEST_ASSERT_EQUAL(RT_EOK, bt656_init());
    bt656_stats(&frames, &dropped, &errors);

    TEST_ASSERT_TRUE(frames != 0xFFFFFFFFU);
    TEST_ASSERT_TRUE(dropped != 0xFFFFFFFFU);
    TEST_ASSERT_TRUE(errors != 0xFFFFFFFFU);
}

/**
 * @brief  The decoder answers on I2C.
 *
 * @details This is the check that separates "the bench has a decoder" from
 *          "the bench has video": it passes with the source unplugged, so a red
 *          stream suite with a green API suite points at the cable, not at the
 *          board.
 */
void test_bt656_api_detect_chip(void)
{
    TEST_ASSERT_EQUAL(RT_EOK, bt656_init());
    TEST_ASSERT_TRUE(bt656_detect() != 0U);
}

/**
 * @brief  Source select accepts the chip's four inputs and refuses a fifth.
 */
void test_bt656_api_set_source_bounds(void)
{
    TEST_ASSERT_EQUAL(RT_EOK, bt656_init());
    TEST_ASSERT_EQUAL(RT_EOK, bt656_set_source(0));
    TEST_ASSERT_EQUAL(-RT_EINVAL, bt656_set_source(4));
}
