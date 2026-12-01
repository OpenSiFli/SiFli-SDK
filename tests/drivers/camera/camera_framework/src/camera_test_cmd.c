/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Host-side helpers and test commands for camera framework testing.
 * Provides snapshot capture and stress testing functionality.
 */

#include <rtthread.h>
#include <rtdevice.h>
#include <stdlib.h>
#include <string.h>
#include <dfs_posix.h>
#include "camera_test_buffer.h"

#include <board.h>

/* Camera framework headers */
#ifdef BSP_USING_CAMERA1
    #include "camera_handle.h"
#endif

static uint32_t g_capture_count = 0;
static uint32_t g_capture_success = 0;
static uint32_t g_capture_failed = 0;

#ifdef BSP_USING_CAMERA1
static camera_handler_instance_t *g_camera = RT_NULL;

static camera_handle_status_t camera_test_stop_capture(void)
{
    camera_handle_status_t ret;
    int retry;

    for (retry = 0; retry < 200; retry++)
    {
        ret = camera_stop_capture(g_camera);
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
#endif

/**
 * @brief  Print camera framework status
 */
static int camera_test_info(int argc, char **argv)
{
    (void)argc;
    (void)argv;

#ifdef BSP_USING_CAMERA1
    camera_handle_status_t ret;
    const camera_capabilities_t *caps = RT_NULL;

    if (g_camera == RT_NULL)
    {
        ret = camera_handler_instance_init(&g_camera);
        if (ret != CAMERA_OK)
        {
            rt_kprintf("camera: init failed status=%d\n", ret);
            return -RT_ERROR;
        }
    }

    ret = camera_get_capabilities(g_camera, &caps);
    if (ret == CAMERA_OK && caps != RT_NULL)
    {
        rt_kprintf("camera: status=detected formats=%u sizes=%u max_buf=%u\n",
                   caps->num_pixformats, caps->num_framesizes,
                   (uint32_t)caps->max_buffer_size);
    }
    else
    {
        rt_kprintf("camera: status=no_sensor or not_initialized\n");
    }

    rt_kprintf("camera: captured=%u success=%u failed=%u\n",
               g_capture_count, g_capture_success, g_capture_failed);

    return RT_EOK;
#else
    rt_kprintf("camera: BSP_USING_CAMERA1 not enabled\n");
    return -RT_ENOSYS;
#endif
}
MSH_CMD_EXPORT_ALIAS(camera_test_info, camera_test_info,
                     print camera framework status);

/**
 * @brief  Capture one frame and save to test-out directory
 */
static int camera_test_snapshot(int argc, char **argv)
{
    (void)argc;
    (void)argv;

#ifdef BSP_USING_CAMERA1
    camera_handle_status_t ret;
    int fd = -1;
    char filename[64];
    static uint32_t photo_id = 0;
    const camera_capabilities_t *caps = RT_NULL;
    framesize_t framesize;
    uint32_t expected_size;
    camera_capture_config_t config =
    {
        .pixformat = PIXFORMAT_RGB565,
        .framesize = FRAMESIZE_QVGA,
        .quality = 0
    };
    camera_capture_request_t request = {0};

    if (!g_camera_test_buffer_safe)
    {
        rt_kprintf("SNAP err=-EBUSY capture buffer is unsafe\n");
        return -RT_ERROR;
    }
    if (g_camera == RT_NULL)
    {
        ret = camera_handler_instance_init(&g_camera);
        if (ret != CAMERA_OK)
        {
            rt_kprintf("SNAP err=%d init\n", ret);
            return -RT_ERROR;
        }
    }

    ret = camera_get_capabilities(g_camera, &caps);
    if (ret != CAMERA_OK || caps == RT_NULL)
    {
        rt_kprintf("SNAP err=%d no_sensor\n", ret);
        return -RT_ERROR;
    }

    if (caps->max_buffer_size > sizeof(g_camera_test_buffer))
    {
        rt_kprintf("SNAP err=-ENOMEM size=%u\n", (uint32_t)caps->max_buffer_size);
        return -RT_ENOMEM;
    }
    framesize = camera_test_framesize(caps);
    if ((int)framesize < 0)
    {
        rt_kprintf("SNAP err=-EINVAL framesize\n");
        return -RT_EINVAL;
    }
    config.framesize = framesize;
    expected_size = camera_test_frame_bytes(framesize);

    ret = camera_change_settings(g_camera, &config);
    if (ret != CAMERA_OK)
    {
        rt_kprintf("SNAP err=%d config\n", ret);
        return -RT_ERROR;
    }

    /* Capture single frame */
    request.buffer = g_camera_test_buffer;
    request.buffer_size = expected_size;
    request.frame_size = 0;

    ret = camera_capture_single_timeout(g_camera, &request, 3000);
    if (camera_test_stop_capture() != CAMERA_OK)
    {
        rt_kprintf("SNAP err=-EBUSY capture did not stop\n");
        return -RT_ERROR;
    }

    if (ret != CAMERA_OK || request.frame_size == 0)
    {
        rt_kprintf("SNAP err=%d capture\n", ret);
        return -RT_ERROR;
    }

    /* Create test-out directory if it doesn't exist */
    mkdir("/test-out", 0777);

    /* Save to file */
    rt_snprintf(filename, sizeof(filename), "/test-out/photo_%04u.rgb565", ++photo_id);
    fd = open(filename, O_WRONLY | O_CREAT | O_TRUNC, 0666);
    if (fd < 0)
    {
        rt_kprintf("SNAP err=-EIO file=%s\n", filename);
        return -RT_EIO;
    }

    if (write(fd, g_camera_test_buffer, request.frame_size) != (int)request.frame_size)
    {
        close(fd);
        rt_kprintf("SNAP err=-EIO write\n");
        return -RT_EIO;
    }
    close(fd);

    g_capture_count++;
    g_capture_success++;

    rt_kprintf("SNAP ok=%s bytes=%u id=%u\n",
               filename, (uint32_t)request.frame_size, photo_id);
    return RT_EOK;
#else
    rt_kprintf("SNAP err=-ENOSYS BSP_USING_CAMERA1\n");
    return -RT_ENOSYS;
#endif
}
MSH_CMD_EXPORT_ALIAS(camera_test_snapshot, camera_test_snapshot,
                     capture one frame to test - out directory);

/**
 * @brief  Stress test: capture N frames and report success rate
 */
static int camera_test_stress(int argc, char **argv)
{
#ifdef BSP_USING_CAMERA1
    int count = 10;
    int ok = 0;
    int failed = 0;
    int i;
    camera_handle_status_t ret;
    framesize_t framesize;
    uint32_t expected_size;
    const camera_capabilities_t *caps = RT_NULL;
    camera_capture_config_t config =
    {
        .pixformat = PIXFORMAT_RGB565,
        .framesize = FRAMESIZE_QVGA,
        .quality = 0
    };
    camera_capture_request_t request = {0};

    if (!g_camera_test_buffer_safe)
    {
        rt_kprintf("STRESS err=-EBUSY capture buffer is unsafe\n");
        return -RT_ERROR;
    }
    if (argc > 1)
    {
        count = atoi(argv[1]);
    }
    if (count <= 0 || count > 1000)
    {
        rt_kprintf("STRESS err=-EINVAL count\n");
        return -RT_EINVAL;
    }

    if (g_camera == RT_NULL)
    {
        ret = camera_handler_instance_init(&g_camera);
        if (ret != CAMERA_OK)
        {
            rt_kprintf("STRESS err=%d init\n", ret);
            return -RT_ERROR;
        }
    }

    ret = camera_get_capabilities(g_camera, &caps);
    if (ret != CAMERA_OK || caps == RT_NULL)
    {
        rt_kprintf("STRESS err=%d no_sensor\n", ret);
        return -RT_ERROR;
    }

    if (caps->max_buffer_size > sizeof(g_camera_test_buffer))
    {
        rt_kprintf("STRESS err=-ENOMEM size=%u\n", (uint32_t)caps->max_buffer_size);
        return -RT_ENOMEM;
    }
    framesize = camera_test_framesize(caps);
    if ((int)framesize < 0)
    {
        rt_kprintf("STRESS err=-EINVAL framesize\n");
        return -RT_EINVAL;
    }
    config.framesize = framesize;
    expected_size = camera_test_frame_bytes(framesize);

    ret = camera_change_settings(g_camera, &config);
    if (ret != CAMERA_OK)
    {
        rt_kprintf("STRESS err=%d config\n", ret);
        return -RT_ERROR;
    }

    request.buffer = g_camera_test_buffer;
    request.buffer_size = expected_size;

    for (i = 0; i < count; i++)
    {
        request.frame_size = 0;
        ret = camera_capture_single_timeout(g_camera, &request, 2000);
        if (camera_test_stop_capture() != CAMERA_OK)
        {
            rt_kprintf("STRESS err=-EBUSY capture did not stop\n");
            failed++;
            g_capture_failed++;
            g_capture_count++;
            break;
        }

        if (ret == CAMERA_OK && request.frame_size > 0)
        {
            ok++;
            g_capture_success++;
        }
        else
        {
            failed++;
            g_capture_failed++;
        }
        g_capture_count++;

        rt_thread_mdelay(50); /* Small delay between captures */
    }

    rt_kprintf("STRESS ok=%d failed=%d of %d\n", ok, failed, count);

    /* More than one frame in five failing is concerning */
    return (ok * 5 > count * 4) ? RT_EOK : -RT_ERROR;
#else
    rt_kprintf("STRESS err=-ENOSYS BSP_USING_CAMERA1\n");
    return -RT_ENOSYS;
#endif
}
MSH_CMD_EXPORT_ALIAS(camera_test_stress, camera_test_stress,
                     capture N frames and print success rate);

#ifdef BSP_USING_CAMERA1
static uint32_t camera_test_crc32(const uint8_t *data, uint32_t length)
{
    uint32_t crc = 0xFFFFFFFFU;
    uint32_t i;

    for (i = 0; i < length; i++)
    {
        uint32_t bit;
        crc ^= data[i];
        for (bit = 0; bit < 8; bit++)
        {
            crc = (crc >> 1) ^ ((crc & 1U) ? 0xEDB88320U : 0U);
        }
    }
    return ~crc;
}

static int camera_test_uart_dump(int argc, char **argv)
{
    static const char alphabet[] =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    camera_capture_config_t config =
    {
        .pixformat = PIXFORMAT_RGB565,
        .framesize = FRAMESIZE_QVGA,
        .quality = 0
    };
    camera_capture_request_t request = {0};
    const camera_capabilities_t *caps = RT_NULL;
    framesize_t framesize;
    uint32_t expected_size;
    uint32_t width;
    uint32_t height;
    uint32_t warmup;
    uint32_t offset;
    uint32_t crc;
    camera_handle_status_t ret;
    camera_handle_status_t stop_ret;

    (void)argc;
    (void)argv;
    if (!g_camera_test_buffer_safe)
    {
        rt_kprintf("CAM_DUMP err=-EBUSY capture buffer is unsafe\n");
        return -RT_ERROR;
    }
    if (g_camera == RT_NULL)
    {
        ret = camera_handler_instance_init(&g_camera);
        if (ret != CAMERA_OK)
        {
            rt_kprintf("CAM_DUMP err=%d init\n", ret);
            return -RT_ERROR;
        }
    }
    ret = camera_get_capabilities(g_camera, &caps);
    if (ret != CAMERA_OK || caps == RT_NULL ||
            caps->max_buffer_size > sizeof(g_camera_test_buffer))
    {
        rt_kprintf("CAM_DUMP err=%d capabilities\n", ret);
        return -RT_ERROR;
    }
    framesize = camera_test_framesize(caps);
    if ((int)framesize < 0 ||
            camera_test_frame_geometry(framesize, &width, &height) != RT_EOK)
    {
        rt_kprintf("CAM_DUMP err=-EINVAL framesize\n");
        return -RT_EINVAL;
    }
    config.framesize = framesize;
    expected_size = camera_test_frame_bytes(framesize);
    ret = camera_change_settings(g_camera, &config);
    if (ret != CAMERA_OK)
    {
        rt_kprintf("CAM_DUMP err=%d settings\n", ret);
        return -RT_ERROR;
    }
    request.buffer = g_camera_test_buffer;
    request.buffer_size = expected_size;
    /*
     * A settings change restarts the sensor's AEC/AWB. The first frames are
     * dark and green, so discard a few and send one the sensor has settled on.
     */
    for (warmup = 0; warmup < CAMERA_TEST_WARMUP_FRAMES; warmup++)
    {
        request.frame_size = 0;
        (void)camera_capture_single_timeout(g_camera, &request, 2000);
        (void)camera_test_stop_capture();
    }
    request.frame_size = 0;
    ret = camera_capture_single_timeout(g_camera, &request, 5000);
    stop_ret = camera_test_stop_capture();
    if (stop_ret != CAMERA_OK)
    {
        rt_kprintf("CAM_DUMP err=%d capture did not stop\n", stop_ret);
        return -RT_ERROR;
    }
    if (ret != CAMERA_OK || request.frame_size != expected_size)
    {
        rt_kprintf("CAM_DUMP err=%d bytes=%u expected=%u capture\n", ret,
                   (uint32_t)request.frame_size, expected_size);
        return -RT_ERROR;
    }

    crc = camera_test_crc32(g_camera_test_buffer, expected_size);
    rt_kprintf("CAM_DUMP_BEGIN w=%u h=%u stride=%u total=%u off=0 len=%u seq=0 fmt=RGB565 crc32=0x%08X\n",
               width, height, width * 2U,
               expected_size, expected_size, crc);
    for (offset = 0; offset < expected_size; offset += 90U)
    {
        char line[121];
        uint32_t remaining = expected_size - offset;
        uint32_t count = remaining > 90U ? 90U : remaining;
        uint32_t input = 0;
        uint32_t output = 0;

        while (input < count)
        {
            uint32_t a = g_camera_test_buffer[offset + input++];
            uint32_t b = g_camera_test_buffer[offset + input++];
            uint32_t c = g_camera_test_buffer[offset + input++];
            line[output++] = alphabet[a >> 2];
            line[output++] = alphabet[((a & 3U) << 4) | (b >> 4)];
            line[output++] = alphabet[((b & 15U) << 2) | (c >> 6)];
            line[output++] = alphabet[c & 63U];
        }
        line[output] = '\0';
        rt_kprintf("%s\n", line);
    }
    rt_kprintf("CAM_DUMP_END len=%u sent=%u crc32=0x%08X\n",
               expected_size, expected_size, crc);
    return RT_EOK;
}
MSH_CMD_EXPORT_ALIAS(camera_test_uart_dump, camera_test_uart_dump,
                     capture RGB565 frame over console);
#endif
