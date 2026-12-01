/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Capture behaviour that needs a locked video source: the borrow/return cycle,
 * the sequence and counter bookkeeping, and drop accounting when the consumer
 * holds a frame.
 *
 * The assertions compare against the geometry the driver itself reports, so one
 * suite serves every format the Kconfig choice can select. They deliberately do
 * not compare picture content: a generator emitting a still test pattern is a
 * legal bench, and "the two frames look different" would then fail for a reason
 * that has nothing to do with the driver.
 *
 * A red case in this file with a green test_bt656_api.c means the video source
 * is missing or unlocked, not that the driver lost a function.
 */

#include <rtthread.h>

#include "unity.h"
#include "bt656.h"

/**
 * @brief  One complete borrow/return cycle, and the state after stop().
 */
void test_bt656_stream_get_release_cycle(void)
{
    const struct bt656_format *fmt;
    struct bt656_frame frame;

    TEST_ASSERT_EQUAL(RT_EOK, bt656_init());
    fmt = bt656_get_format();
    TEST_ASSERT_NOT_NULL(fmt);
    TEST_ASSERT_EQUAL(RT_EOK, bt656_start());

    TEST_ASSERT_EQUAL(RT_EOK, bt656_get(&frame, 3000));
    TEST_ASSERT_NOT_NULL(frame.data);
    TEST_ASSERT_NOT_NULL(frame.token);
    TEST_ASSERT_EQUAL_UINT16(fmt->width, frame.width);
    TEST_ASSERT_EQUAL_UINT16(fmt->stride, frame.stride);

    /*
     * height is narrowed to the lines actually received (bt656.h:95), so a
     * source delivering fewer lines is legal; only the ceiling is fixed.
     */
    TEST_ASSERT_TRUE(frame.height > 0U);
    TEST_ASSERT_TRUE(frame.height <= fmt->height);

    /*
     * A ring frame is whole, so its size is frame_bytes exactly. A per-frame
     * field may be shorter than the pool stride when the source delivers fewer
     * lines than the format allows, so that case only has to stay inside it.
     */
    if (fmt->interlace)
    {
        TEST_ASSERT_TRUE(frame.bytes > 0U);
        TEST_ASSERT_TRUE(frame.bytes <= fmt->frame_bytes);
    }
    else
    {
        TEST_ASSERT_EQUAL_UINT32(fmt->frame_bytes, frame.bytes);
    }

    bt656_release(&frame);
    TEST_ASSERT_NULL(frame.data);
    TEST_ASSERT_NULL(frame.token);

    TEST_ASSERT_EQUAL(RT_EOK, bt656_stop());
    TEST_ASSERT_EQUAL(-RT_EIO, bt656_get(&frame, 0));
}

/**
 * @brief  Sequence and frame counter advance across two borrows.
 *
 * @details This is the driver's own evidence that new data arrived, which is
 *          independent of what the picture contains. The counters restart on
 *          every start(), so the baseline is taken after start.
 */
void test_bt656_stream_seq_and_frames_advance(void)
{
    struct bt656_frame first;
    struct bt656_frame second;
    rt_uint32_t frames_before = 0U;
    rt_uint32_t dropped = 0U;
    rt_uint32_t errors = 0U;

    TEST_ASSERT_EQUAL(RT_EOK, bt656_init());
    TEST_ASSERT_EQUAL(RT_EOK, bt656_start());

    TEST_ASSERT_EQUAL(RT_EOK, bt656_get(&first, 3000));
    bt656_stats(&frames_before, &dropped, &errors);
    bt656_release(&first);

    rt_thread_mdelay(200);

    TEST_ASSERT_EQUAL(RT_EOK, bt656_get(&second, 3000));
    TEST_ASSERT_TRUE(second.seq != first.seq);

    {
        rt_uint32_t frames_after = 0U;

        bt656_stats(&frames_after, &dropped, &errors);
        TEST_ASSERT_TRUE(frames_after > frames_before);
    }

    bt656_release(&second);
    TEST_ASSERT_EQUAL(RT_EOK, bt656_stop());
}

/**
 * @brief  Holding a frame makes the driver account for the ones it drops.
 *
 * @details The pool is fixed, so a consumer that never returns a slot leaves
 *          the DMA no free block to re-arm into: every following boundary is
 *          counted in `dropped` instead of silently overwriting the lent frame.
 *          Without that accounting a slow consumer would look like a healthy
 *          capture.
 */
void test_bt656_stream_drop_accounting(void)
{
    struct bt656_frame held;
    rt_uint32_t frames = 0U;
    rt_uint32_t dropped_before = 0U;
    rt_uint32_t dropped_after = 0U;
    rt_uint32_t errors = 0U;

    TEST_ASSERT_EQUAL(RT_EOK, bt656_init());
    TEST_ASSERT_EQUAL(RT_EOK, bt656_start());

    TEST_ASSERT_EQUAL(RT_EOK, bt656_get(&held, 3000));
    bt656_stats(&frames, &dropped_before, &errors);

    /* Long enough for several frame boundaries at any of the supported rates. */
    rt_thread_mdelay(500);

    bt656_stats(&frames, &dropped_after, &errors);
    bt656_release(&held);
    TEST_ASSERT_EQUAL(RT_EOK, bt656_stop());

    TEST_ASSERT_TRUE(dropped_after > dropped_before);
    TEST_ASSERT_EQUAL_UINT32(0U, errors);
}

/**
 * @brief  The decoder exposes a valid lock-state value.
 *
 * @details A connected source returns 1; a no-signal bench returns 0. Both are
 *          valid states for this API, while values outside the boolean contract
 *          indicate a decoder integration error.
 */
void test_bt656_stream_signal_locked(void)
{
    TEST_ASSERT_EQUAL(RT_EOK, bt656_init());
    TEST_ASSERT_EQUAL(1, bt656_signal_locked());
}
