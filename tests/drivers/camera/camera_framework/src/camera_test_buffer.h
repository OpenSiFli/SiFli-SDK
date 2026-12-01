/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef __CAMERA_TEST_BUFFER_H__
#define __CAMERA_TEST_BUFFER_H__

#include <rtthread.h>
#include "camera_handle.h"

#define CAMERA_TEST_BUFFER_SIZE (1600U * 1200U * 2U)

/* Frames discarded after a settings change so AEC/AWB have settled. */
#define CAMERA_TEST_WARMUP_FRAMES 8U

/**
 * @brief  Width and height of a framesize this suite can transfer.
 *
 * @return RT_EOK for a supported framesize, -RT_EINVAL otherwise.
 */
static inline int camera_test_frame_geometry(framesize_t framesize,
        uint32_t *width,
        uint32_t *height)
{
    switch (framesize)
    {
    case FRAMESIZE_VGA:
        *width = 640U;
        *height = 480U;
        break;
    case FRAMESIZE_QVGA:
        *width = 320U;
        *height = 240U;
        break;
    case FRAMESIZE_240X320:
        *width = 240U;
        *height = 320U;
        break;
    default:
        return -RT_EINVAL;
    }
    return RT_EOK;
}

/**
 * @brief  Bytes one RGB565 frame of @p framesize occupies, or 0 when unsupported.
 */
static inline uint32_t camera_test_frame_bytes(framesize_t framesize)
{
    uint32_t width;
    uint32_t height;

    if (camera_test_frame_geometry(framesize, &width, &height) != RT_EOK)
    {
        return 0U;
    }
    return width * height * 2U;
}

/**
 * @brief  The largest framesize this suite knows how to transfer.
 *
 * @details VGA first: both OV2640 and GC032A support it, and it is the size the
 *          host-side image checks are expected to exercise. BF30A2 only offers
 *          240x320, so the smaller layouts remain as fallbacks.
 */
static inline framesize_t camera_test_framesize(const camera_capabilities_t *caps)
{
    uint32_t i;
    framesize_t preferred[] =
    {
        FRAMESIZE_VGA,
        FRAMESIZE_QVGA,
        FRAMESIZE_240X320
    };
    uint32_t p;

    if (caps == RT_NULL || caps->framesizes == RT_NULL)
    {
        return (framesize_t) -1;
    }
    for (p = 0; p < sizeof(preferred) / sizeof(preferred[0]); p++)
    {
        for (i = 0; i < caps->num_framesizes; i++)
        {
            if (caps->framesizes[i] == preferred[p])
            {
                return caps->framesizes[i];
            }
        }
    }
    return (framesize_t) -1;
}

extern rt_uint8_t g_camera_test_buffer[CAMERA_TEST_BUFFER_SIZE];
extern rt_bool_t g_camera_test_buffer_safe;

#endif
