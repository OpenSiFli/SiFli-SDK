/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Camera framework API tests: initialization, sensor detection, and basic
 * framework behavior. These tests do not require a working camera sensor,
 * only the board and I2C bus.
 */

#include <rtthread.h>
#include <rtdevice.h>
#include <stdlib.h>

#include "unity.h"
#include "sifli_unity.h"
#include "camera_test_buffer.h"

/* Camera framework headers */
#ifdef BSP_USING_CAMERA1
    #include "camera_handle.h"
#endif

/**
 * @brief  Test camera framework initialization
 */
void test_camera_api_init(void)
{
#ifdef BSP_USING_CAMERA1
    camera_handler_instance_t *camera = RT_NULL;
    camera_handle_status_t ret = camera_handler_instance_init(&camera);
    TEST_ASSERT_EQUAL_INT_MESSAGE(CAMERA_OK, ret,
                                  "Framework init should succeed");
    TEST_ASSERT_NOT_NULL_MESSAGE(camera, "Camera handle should be allocated");

    if (camera != RT_NULL)
    {
        camera_deinit(&camera);
    }
#else
    TEST_IGNORE_MESSAGE("BSP_USING_CAMERA1 not enabled");
#endif
}

/**
 * @brief  Test sensor detection and capabilities query
 */
void test_camera_api_capabilities(void)
{
#ifdef BSP_USING_CAMERA1
    camera_handler_instance_t *camera = RT_NULL;
    const camera_capabilities_t *caps = RT_NULL;
    camera_handle_status_t ret;

    ret = camera_handler_instance_init(&camera);
    TEST_ASSERT_EQUAL_INT_MESSAGE(CAMERA_OK, ret, "Init should succeed");

    ret = camera_get_capabilities(camera, &caps);

    if (ret == CAMERA_OK)
    {
        TEST_ASSERT_NOT_NULL_MESSAGE(caps, "Capabilities should be available when sensor detected");
        TEST_ASSERT_TRUE_MESSAGE(caps->num_pixformats > 0, "Should support at least one pixel format");
        TEST_ASSERT_TRUE_MESSAGE(caps->num_framesizes > 0, "Should support at least one frame size");
        TEST_ASSERT_TRUE_MESSAGE(caps->max_buffer_size > 0, "Max buffer size should be valid");
        rt_kprintf("  Detected sensor: formats=%u sizes=%u\n",
                   caps->num_pixformats, caps->num_framesizes);
    }
    else
    {
        rt_kprintf("  No sensor detected (expected if camera not connected)\n");
    }

    camera_deinit(&camera);
#else
    TEST_IGNORE_MESSAGE("BSP_USING_CAMERA1 not enabled");
#endif
}

/**
 * @brief  Test deinit/reinit cycle
 */
void test_camera_api_deinit_reinit(void)
{
#ifdef BSP_USING_CAMERA1
    camera_handler_instance_t *camera = RT_NULL;
    camera_handle_status_t ret;

    ret = camera_handler_instance_init(&camera);
    TEST_ASSERT_EQUAL_INT_MESSAGE(CAMERA_OK, ret, "First init should succeed");

    ret = camera_deinit(&camera);
    TEST_ASSERT_EQUAL_INT_MESSAGE(CAMERA_OK, ret, "Deinit should succeed");
    TEST_ASSERT_NULL_MESSAGE(camera, "Handle should be cleared after deinit");

    ret = camera_handler_instance_init(&camera);
    TEST_ASSERT_EQUAL_INT_MESSAGE(CAMERA_OK, ret, "Reinit after deinit should succeed");

    camera_deinit(&camera);
#else
    TEST_IGNORE_MESSAGE("BSP_USING_CAMERA1 not enabled");
#endif
}

/**
 * @brief  Test settings change API
 */
void test_camera_api_change_settings(void)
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
    framesize_t framesize;
    camera_handle_status_t ret;

    ret = camera_handler_instance_init(&camera);
    TEST_ASSERT_EQUAL_INT_MESSAGE(CAMERA_OK, ret, "Init should succeed");

    ret = camera_get_capabilities(camera, &caps);
    if (ret == CAMERA_OK && caps != RT_NULL)
    {
        framesize = camera_test_framesize(caps);
        TEST_ASSERT_TRUE_MESSAGE((int)framesize >= 0, "No supported RGB565 test frame size");
        config.framesize = framesize;
        ret = camera_change_settings(camera, &config);
        TEST_ASSERT_EQUAL_INT_MESSAGE(CAMERA_OK, ret, "Settings change should succeed with detected sensor");
    }
    else
    {
        TEST_IGNORE_MESSAGE("No sensor detected - settings change requires hardware");
    }

    camera_deinit(&camera);
#else
    TEST_IGNORE_MESSAGE("BSP_USING_CAMERA1 not enabled");
#endif
}

/* Test functions are auto-registered by test_registry.py based on naming pattern:
 * test_<suite>_<case>() functions are scanned and added to unity_suites_gen.c */
