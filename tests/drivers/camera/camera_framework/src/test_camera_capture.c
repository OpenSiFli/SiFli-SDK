/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Camera framework capture tests: frame acquisition and stress testing.
 * These tests require a working camera sensor connected to the board.
 */

#include <rtthread.h>
#include <rtdevice.h>
#include "mem_section.h"
#include "camera_test_buffer.h"

#include "unity.h"
#include "sifli_unity.h"

#ifdef BSP_USING_CAMERA1
#include "camera_handle.h"

/* The OV2640 worst-case frame lives in DMA-accessible memory outside the RT heap. */
L2_NON_RET_BSS_SECT(frambuf,
                    ALIGN(64) uint8_t g_camera_test_buffer[CAMERA_TEST_BUFFER_SIZE]);
rt_bool_t g_camera_test_buffer_safe = RT_TRUE;

static camera_handle_status_t camera_test_stop_capture(camera_handler_instance_t *camera)
{
    camera_handle_status_t ret;
    int retry;

    for (retry = 0; retry < 200; retry++)
    {
        ret = camera_stop_capture(camera);
        if (ret == CAMERA_OK)
        {
            return ret;
        }
        if (ret != CAMERA_ERRORRESOURCE)
        {
            break;
        }
        rt_thread_mdelay(1);
    }
    g_camera_test_buffer_safe = RT_FALSE;
    return ret;
}

static camera_handle_status_t camera_test_deinit(camera_handler_instance_t **camera)
{
    camera_handle_status_t ret;
    int retry;

    for (retry = 0; retry < 200; retry++)
    {
        ret = camera_deinit(camera);
        if (ret != CAMERA_ERRORRESOURCE)
            return ret;
        rt_thread_mdelay(1);
    }
    return ret;
}
#endif

/**
 * @brief  Test basic frame capture
 */
void test_camera_capture_basic(void)
{
#ifdef BSP_USING_CAMERA1
    camera_handler_instance_t *camera = RT_NULL;
    const camera_capabilities_t *caps = RT_NULL;
    camera_capture_config_t config =
    {
        .pixformat = PIXFORMAT_RGB565,
        .framesize = FRAMESIZE_QVGA,
        .quality = 0
    };
    camera_capture_request_t request = {0};
    camera_handle_status_t ret;
    framesize_t framesize;
    rt_size_t expected_size;
    camera_handle_status_t stop_ret;

    TEST_ASSERT_TRUE_MESSAGE(g_camera_test_buffer_safe,
                             "Capture buffer ownership was not released");

    ret = camera_handler_instance_init(&camera);
    TEST_ASSERT_EQUAL_INT_MESSAGE(CAMERA_OK, ret, "Init should succeed");

    ret = camera_get_capabilities(camera, &caps);
    if (ret != CAMERA_OK || caps == RT_NULL)
    {
        camera_deinit(&camera);
        TEST_IGNORE_MESSAGE("No sensor detected - test requires camera hardware");
        return;
    }

    TEST_ASSERT_TRUE_MESSAGE(caps->max_buffer_size <= sizeof(g_camera_test_buffer),
                             "Camera frame exceeds test buffer capacity");

    framesize = camera_test_framesize(caps);
    TEST_ASSERT_TRUE_MESSAGE((int)framesize >= 0, "No supported RGB565 test frame size");
    config.framesize = framesize;
    expected_size = camera_test_frame_bytes(framesize);
    TEST_ASSERT_TRUE_MESSAGE(expected_size > 0, "Unsupported RGB565 test frame size");

    ret = camera_change_settings(camera, &config);
    TEST_ASSERT_EQUAL_INT_MESSAGE(CAMERA_OK, ret, "Settings change should succeed");

    request.buffer = g_camera_test_buffer;
    request.buffer_size = expected_size;
    request.frame_size = 0;

    ret = camera_capture_single_timeout(camera, &request, 3000);
    stop_ret = camera_test_stop_capture(camera);
    TEST_ASSERT_EQUAL_INT_MESSAGE(CAMERA_OK, stop_ret,
                                  "Capture buffer must be released before use");

    TEST_ASSERT_EQUAL_INT_MESSAGE(CAMERA_OK, ret, "Capture should succeed");
    TEST_ASSERT_TRUE_MESSAGE(request.frame_size > 0, "Frame size should be positive");
    TEST_ASSERT_TRUE_MESSAGE(request.frame_size <= request.buffer_size,
                             "Frame should fit in buffer");
    TEST_ASSERT_EQUAL_UINT32(expected_size, request.frame_size);

    TEST_ASSERT_EQUAL_INT_MESSAGE(CAMERA_OK, camera_test_deinit(&camera),
                                  "Camera should deinitialize after capture");
#else
    TEST_IGNORE_MESSAGE("BSP_USING_CAMERA1 not enabled");
#endif
}

/**
 * @brief  Test stop_capture idempotency
 */
void test_camera_capture_stop_capture(void)
{
#ifdef BSP_USING_CAMERA1
    camera_handler_instance_t *camera = RT_NULL;
    camera_handle_status_t ret;

    ret = camera_handler_instance_init(&camera);
    TEST_ASSERT_EQUAL_INT_MESSAGE(CAMERA_OK, ret, "Init should succeed");

    /* Stop when nothing is running should be safe */
    ret = camera_stop_capture(camera);
    TEST_ASSERT_TRUE_MESSAGE(ret == CAMERA_OK || ret == CAMERA_ERRORRESOURCE,
                             "Stop should be safe when idle");

    camera_deinit(&camera);
#else
    TEST_IGNORE_MESSAGE("BSP_USING_CAMERA1 not enabled");
#endif
}

/**
 * @brief  Test multiple consecutive captures
 */
void test_camera_capture_stress_light(void)
{
#ifdef BSP_USING_CAMERA1
    camera_handler_instance_t *camera = RT_NULL;
    const camera_capabilities_t *caps = RT_NULL;
    camera_capture_config_t config =
    {
        .pixformat = PIXFORMAT_RGB565,
        .framesize = FRAMESIZE_QVGA,
        .quality = 0
    };
    camera_capture_request_t request = {0};
    camera_handle_status_t ret;
    int i;
    int success = 0;
    int failed = 0;
    const int ITERATIONS = 5;
    framesize_t framesize;
    rt_size_t expected_size;
    camera_handle_status_t stop_ret;

    TEST_ASSERT_TRUE_MESSAGE(g_camera_test_buffer_safe,
                             "Capture buffer ownership was not released");

    ret = camera_handler_instance_init(&camera);
    TEST_ASSERT_EQUAL_INT_MESSAGE(CAMERA_OK, ret, "Init should succeed");

    ret = camera_get_capabilities(camera, &caps);
    if (ret != CAMERA_OK || caps == RT_NULL)
    {
        camera_deinit(&camera);
        TEST_IGNORE_MESSAGE("No sensor detected");
        return;
    }

    TEST_ASSERT_TRUE_MESSAGE(caps->max_buffer_size <= sizeof(g_camera_test_buffer),
                             "Camera frame exceeds test buffer capacity");

    framesize = camera_test_framesize(caps);
    TEST_ASSERT_TRUE_MESSAGE((int)framesize >= 0, "No supported RGB565 test frame size");
    config.framesize = framesize;
    expected_size = camera_test_frame_bytes(framesize);
    TEST_ASSERT_TRUE_MESSAGE(expected_size > 0, "Unsupported RGB565 test frame size");

    ret = camera_change_settings(camera, &config);
    TEST_ASSERT_EQUAL_INT_MESSAGE(CAMERA_OK, ret, "Settings change should succeed");

    request.buffer = g_camera_test_buffer;
    request.buffer_size = expected_size;

    for (i = 0; i < ITERATIONS; i++)
    {
        request.frame_size = 0;
        ret = camera_capture_single_timeout(camera, &request, 2000);
        stop_ret = camera_test_stop_capture(camera);
        if (stop_ret != CAMERA_OK)
        {
            failed++;
            break;
        }

        if (ret == CAMERA_OK && request.frame_size > 0)
        {
            success++;
        }
        rt_thread_mdelay(50);
    }

    if (g_camera_test_buffer_safe)
    {
        TEST_ASSERT_EQUAL_INT_MESSAGE(CAMERA_OK, camera_test_deinit(&camera),
                                      "Camera should deinitialize after capture");
    }

    TEST_ASSERT_TRUE_MESSAGE(success >= (ITERATIONS - failed) * 4 / 5,
                             "At least 80% captures should succeed");
    rt_kprintf("  Stress test: %d/%d captures succeeded\n", success, ITERATIONS);
#else
    TEST_IGNORE_MESSAGE("BSP_USING_CAMERA1 not enabled");
#endif
}

/* Test functions are auto-registered by test_registry.py based on naming pattern:
 * test_<suite>_<case>() functions are scanned and added to unity_suites_gen.c */
