/**
 * @file bt656_lvgl_switch.c
 * @brief Demo application on top of the BT656 video overlay library.
 *
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/** @brief Dashboard (instrument cluster) + video switching demo.
 *
 * This file is the *application*, i.e. an example of how a customer project
 * uses the library in bt656_lvgl.c. It only does two things:
 *
 *   1. builds a dashboard screen (the "仪表界面") with plain LVGL widgets;
 *   2. binds one shell command that follows the application flow:
 *
 *        video ui      - create/show the dashboard (LVGL starts on first use)
 *        video open    - bt656_video_open()   -> full screen video
 *        video close   - bt656_video_close()  -> back to the dashboard
 *        video deinit  - close the video, delete the dashboard, stop LVGL
 *
 * The library remembers which screen was active when the video opened, so the
 * application does not have to tell it what the dashboard is:
 * bt656_video_close() simply restores that screen. Everything the application
 * draws (dashboard, menus, gauges, ...) keeps working exactly as before,
 * because the A/B canvases and the DIRECT render mode only exist while the
 * video is open.
 *
 * The LVGL host thread belongs to the library. LVGL is not thread safe, so the
 * dashboard is created through bt656_lvgl_call() from the shell thread.
 */

#include "rtconfig.h"
#include <rtthread.h>

#if defined(BT656_DEMO_USING_LVGL)

#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>
#include <string.h>

#include "lvgl.h"

#include "bt656_lvgl.h"

#define DBG_TAG "bt656.app"
#define DBG_LVL DBG_INFO
#include <rtdbg.h>

/** @brief How long the shell waits for a UI transition (ms) */
#define APP_CALL_MS     1000

/** @brief The dashboard screen ("仪表界面") */
static lv_obj_t *dashboard_screen;
/** @brief Status line of the dashboard, updated on every transition */
static lv_obj_t *dashboard_status;

/*==============================================================================
 * Dashboard UI (LVGL host thread only)
 *============================================================================*/

/** @brief Create the dashboard screen and show it. */
static void dashboard_create(void *arg)
{
    lv_obj_t *title;
    lv_obj_t *rect;
    lv_obj_t *label;

    (void)arg;

    if (dashboard_screen != RT_NULL)
    {
        lv_screen_load(dashboard_screen);
        return;
    }

    dashboard_screen = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(dashboard_screen, lv_color_hex(0x1a1a1a), 0);
    lv_obj_set_style_bg_opa(dashboard_screen, LV_OPA_COVER, 0);
    lv_obj_remove_flag(dashboard_screen, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_scrollbar_mode(dashboard_screen, LV_SCROLLBAR_MODE_OFF);

    /* Title */
    title = lv_label_create(dashboard_screen);
    lv_label_set_text(title, "BT656 Video System");
    lv_obj_set_style_text_color(title, lv_color_white(), 0);
    lv_obj_set_style_text_font(title, &lv_font_montserrat_24, 0);
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 40);

    /* Video Input (red) */
    rect = lv_obj_create(dashboard_screen);
    lv_obj_set_size(rect, 200, 180);
    lv_obj_set_style_bg_color(rect, lv_color_hex(0xe74c3c), 0);
    lv_obj_set_style_border_width(rect, 0, 0);
    lv_obj_set_style_radius(rect, 12, 0);
    lv_obj_align(rect, LV_ALIGN_CENTER, -240, 0);
    lv_obj_remove_flag(rect, LV_OBJ_FLAG_SCROLLABLE);
    label = lv_label_create(rect);
    lv_label_set_text(label, "Video\nInput");
    lv_obj_set_style_text_color(label, lv_color_white(), 0);
    lv_obj_set_style_text_align(label, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_font(label, &lv_font_montserrat_20, 0);
    lv_obj_center(label);

    /* Display System (green) */
    rect = lv_obj_create(dashboard_screen);
    lv_obj_set_size(rect, 200, 180);
    lv_obj_set_style_bg_color(rect, lv_color_hex(0x27ae60), 0);
    lv_obj_set_style_border_width(rect, 0, 0);
    lv_obj_set_style_radius(rect, 12, 0);
    lv_obj_align(rect, LV_ALIGN_CENTER, 0, 0);
    lv_obj_remove_flag(rect, LV_OBJ_FLAG_SCROLLABLE);
    label = lv_label_create(rect);
    lv_label_set_text(label, "Display\nSystem");
    lv_obj_set_style_text_color(label, lv_color_white(), 0);
    lv_obj_set_style_text_align(label, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_font(label, &lv_font_montserrat_20, 0);
    lv_obj_center(label);

    /* LVGL UI (blue) */
    rect = lv_obj_create(dashboard_screen);
    lv_obj_set_size(rect, 200, 180);
    lv_obj_set_style_bg_color(rect, lv_color_hex(0x3498db), 0);
    lv_obj_set_style_border_width(rect, 0, 0);
    lv_obj_set_style_radius(rect, 12, 0);
    lv_obj_align(rect, LV_ALIGN_CENTER, 240, 0);
    lv_obj_remove_flag(rect, LV_OBJ_FLAG_SCROLLABLE);
    label = lv_label_create(rect);
    lv_label_set_text(label, "LVGL\nUI");
    lv_obj_set_style_text_color(label, lv_color_white(), 0);
    lv_obj_set_style_text_align(label, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_font(label, &lv_font_montserrat_20, 0);
    lv_obj_center(label);

    /* Status bar */
    dashboard_status = lv_label_create(dashboard_screen);
    lv_label_set_text(dashboard_status, "Ready - 'video open' starts the camera");
    lv_obj_set_style_text_color(dashboard_status, lv_color_hex(0xaaaaaa), 0);
    lv_obj_align(dashboard_status, LV_ALIGN_BOTTOM_MID, 0, -24);

    lv_screen_load(dashboard_screen);
    LOG_I("dashboard created");
}

/** @brief Delete the dashboard screen (LVGL host thread only). */
static void dashboard_delete(void *arg)
{
    (void)arg;

    if (dashboard_screen != RT_NULL)
    {
        lv_obj_delete(dashboard_screen);
        dashboard_screen = RT_NULL;
    }
    dashboard_status = RT_NULL;

    /* Deleting the active screen leaves the display without one, and LVGL would
     * warn on every refresh until the host thread stops. Give it a blank
     * screen instead. */
    if (lv_screen_active() == RT_NULL)
    {
        lv_obj_t *scr = lv_obj_create(NULL);

        if (scr != RT_NULL)
        {
            lv_obj_set_style_bg_color(scr, lv_color_black(), 0);
            lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);
            lv_screen_load(scr);
        }
    }
}

/*==============================================================================
 * Command helpers
 *============================================================================*/

/** @brief Create the dashboard if needed; also starts the LVGL host thread. */
static int app_start(void)
{
    int ret = bt656_lvgl_init();

    if (ret != RT_EOK)
    {
        rt_kprintf("LVGL init failed: %d\n", ret);
        return ret;
    }

    ret = bt656_lvgl_call(dashboard_create, RT_NULL, APP_CALL_MS);
    if (ret != RT_EOK)
    {
        rt_kprintf("Dashboard creation failed: %d\n", ret);
        return ret;
    }

    return RT_EOK;
}

/** @brief Open the video (the customer API). */
static int app_video_open(void)
{
    int ret;

    if (bt656_video_is_open())
    {
        rt_kprintf("video already open\n");
        return RT_EOK;
    }

    /* Make sure there is a screen to come back to */
    ret = app_start();
    if (ret != RT_EOK)
    {
        return ret;
    }

    ret = bt656_video_open();
    if (ret != RT_EOK)
    {
        rt_kprintf("video open failed: %d\n", ret);
        return ret;
    }

    rt_kprintf("video opened, 'video close' goes back\n");
    return RT_EOK;
}

/** @brief Close the video and go back to the dashboard. */
static int app_video_close(void)
{
    int ret = bt656_video_close();

    if (ret != RT_EOK)
    {
        rt_kprintf("video close failed: %d\n", ret);
        return ret;
    }

    rt_kprintf("video closed, dashboard restored\n");
    return RT_EOK;
}

/*==============================================================================
 * Shell commands
 *
 * One command, four sub-commands, mirroring the application flow:
 *
 *   video ui      - create/show the dashboard (starts LVGL on first use)
 *   video open    - bt656_video_open(): full screen video
 *   video close   - bt656_video_close(): back to the dashboard
 *   video deinit  - close the video, delete the dashboard and stop LVGL
 *============================================================================*/

/** @brief `video ui | open | close | deinit`. */
static int video_cmd(int argc, char **argv)
{
    if (argc < 2)
    {
        goto usage;
    }

    if ((strcmp(argv[1], "ui") == 0) || (strcmp(argv[1], "init") == 0))
    {
        int ret = app_start();

        if (ret == RT_EOK)
        {
            rt_kprintf("dashboard ready\n");
        }
        return ret;
    }

    if (strcmp(argv[1], "open") == 0)
    {
        return app_video_open();
    }

    if ((strcmp(argv[1], "close") == 0) || (strcmp(argv[1], "home") == 0))
    {
        return app_video_close();
    }

    if (strcmp(argv[1], "deinit") == 0)
    {
        (void)bt656_video_close();

        if (bt656_lvgl_active())
        {
            (void)bt656_lvgl_call(dashboard_delete, RT_NULL, APP_CALL_MS);
            bt656_lvgl_deinit();
        }

        rt_kprintf("deinitialized\n");
        return RT_EOK;
    }

usage:
    rt_kprintf("usage:\n");
    rt_kprintf("  video ui      - create and show the dashboard\n");
    rt_kprintf("  video open    - bt656_video_open(): full screen video\n");
    rt_kprintf("  video close   - bt656_video_close(): back to the dashboard\n");
    rt_kprintf("  video deinit  - close the video and stop LVGL\n");
    return -RT_EINVAL;
}
/* MSH_CMD_EXPORT() derives the command name from the function name, which would
 * register "video_cmd"; the alias makes it "video". */
MSH_CMD_EXPORT_ALIAS(video_cmd, video, video ui / open / close / deinit);

#endif /* BT656_DEMO_USING_LVGL */
