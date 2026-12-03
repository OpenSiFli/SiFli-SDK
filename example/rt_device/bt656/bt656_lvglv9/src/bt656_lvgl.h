/**
 * @file bt656_lvgl.h
 * @brief BT656 video overlay library for LVGL v9 - customer API.
 *
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef __BT656_LVGL_H__
#define __BT656_LVGL_H__

#include <rtthread.h>

#include "bt656.h"

#ifdef __cplusplus
extern "C" {
#endif

#if defined(BT656_DEMO_USING_LVGL)

#include "lvgl.h"

/**
 * @brief Size of the live picture on the panel, in pixels.
 *
 * @details The picture occupies exactly this W x H (the widget is sized to it,
 *          or `lv_image` is scaled to it). X and Y are independent, so the
 *          aspect ratio may change; EPIC does the scaling in both modes.
 *
 *          **0 means "the whole screen on that axis"**: the panel resolution is
 *          read at run time and the video fills the screen
 *          (`BT656_VIDEO_DISP_W`/`_H` = 0 -> full screen, e.g. 1024x600 on this
 *          board).
 *
 *          Set explicit pixels to make the picture smaller or to keep a specific
 *          aspect ratio, e.g. AHD 1280x720 undistorted on a 1024x600 panel:
 *          `-D BT656_VIDEO_DISP_W=1024 -D BT656_VIDEO_DISP_H=576` (or 800/450
 *          for half size). Setting only one axis fills the other.
 *
 *          Values larger than the panel are clamped.
 */
#ifndef BT656_VIDEO_DISP_W
#define BT656_VIDEO_DISP_W  480
#endif
#ifndef BT656_VIDEO_DISP_H
#define BT656_VIDEO_DISP_H  272
#endif

/**
 * @brief Which drawing path the live picture uses.
 *
 * @details Both modes show the same thing and honour BT656_VIDEO_DISP_W / _H;
 *          they differ in how many EPIC passes one frame costs.
 *
 *          0 (default) - **LVGL image widget, two EPIC passes**:
 *              the frame is converted UYVY -> RGB565 in place (no extra buffer,
 *              both formats are 2 bytes per pixel), then handed to `lv_image`,
 *              and LVGL's EPIC draw unit scales it onto the canvas.
 *              Use this when the picture must be a real `lv_image`
 *              (rotation, `lv_image_set_*`, snapshots, ...). Costs one extra
 *              full-frame EPIC pass per frame.
 *
 *          1 - **single EPIC pass**: the widget is a plain `lv_obj` whose
 *              `LV_EVENT_DRAW_MAIN` callback calls `camera_epic_blit()`, so EPIC
 *              reads the YUV422 source, scales it and converts to RGB565 in one
 *              blend - the same pass the native `camera stream` path uses. The
 *              frame buffer is never modified and the frame rate matches the
 *              native preview, but the picture is not an `lv_image`.
 *
 *          Change the default below (or define it in your own project); the
 *          `scons` build of this SDK has no `--D` option to pass macros.
 *
 * @note Feeding UYVY straight to `lv_image` (one pass AND an image widget) is
 *       not possible with this SDK's LVGL: `lv_color_format_get_bpp(UYVY)`
 *       returns 0 and `lv_epic_setup_bg_and_output_layer()` is not wired for
 *       YUV output layers either, so EPIC ends in `output cf=0x0` and a
 *       `wait_gpu_done` timeout. That would need LVGL source changes.
 */
#ifndef BT656_VIDEO_FAST_PATH
#define BT656_VIDEO_FAST_PATH   0
#endif

/*==============================================================================
 * Customer API
 *============================================================================*/

/**
 * @brief Open the video: the LCD shows the camera picture.
 *
 * @details Starts the BT656 capture, switches the display to the A/B canvas
 *          mode and loads a full screen video screen on top of whatever is
 *          active now. The screen that was active is remembered, so
 *          bt656_video_close() can return to it without the library knowing
 *          anything about that UI.
 *
 *          The normal UI display setup (single buffer, PARTIAL render mode, the
 *          SDK flush callback) is saved when the video opens and restored
 *          exactly when it closes, so the dashboard/UI logic is unaffected by
 *          the A/B canvases and by DIRECT mode.
 *
 *          The LVGL host thread is started on the first use (bt656_lvgl_init()),
 *          so this can be called from any thread, e.g. a shell command or a
 *          button handler.
 *
 * @return RT_EOK on success.
 * @retval -RT_EBUSY `camera stream` (the native preview) is running.
 * @retval -RT_ENOSYS The LVGL draw buffer is not screen sized
 *                    (CONFIG_LV_FB_LINE_NUM must equal the panel height).
 * @retval Others     Capture or UI start-up error.
 *
 * @note Call bt656_video_close() before the application closes the display or
 *       frees the LVGL screens.
 */
int bt656_video_open(void);

/**
 * @brief Close the video and go back to the screen that was active before.
 *
 * @details Stops the frame polling, returns the borrowed frame to the driver,
 *          deletes the video screen, restores the saved display setup, reloads
 *          the previous screen and stops the capture.
 *
 * @return RT_EOK on success (also when the video was not open).
 * @retval -RT_ETIMEOUT The LVGL host thread did not service the request.
 */
int bt656_video_close(void);

/**
 * @brief Query whether the video is open.
 *
 * @return RT_TRUE while bt656_video_open() is in effect.
 */
rt_bool_t bt656_video_is_open(void);

/*==============================================================================
 * Integration API
 *
 * Only needed when the application has no LVGL main loop of its own, or when it
 * has to touch LVGL from a non-LVGL thread.
 *============================================================================*/

/**
 * @brief Start the LVGL host thread and bring the display up (idempotent).
 *
 * @details The host thread runs `lv_timer_handler()` every 5 ms and services
 *          bt656_lvgl_call() requests. LVGL itself is initialised exactly once
 *          per boot.
 *
 *          If the project already runs its own LVGL main loop, first call
 *          bt656_lvgl_set_external_loop(RT_TRUE) and drive
 *          bt656_lvgl_poll_calls() from that loop; no host thread is created
 *          then.
 *
 * @return RT_EOK when LVGL is usable.
 */
int bt656_lvgl_init(void);

/**
 * @brief Tell the library that the application owns the LVGL main loop.
 *
 * @details Call once, before bt656_lvgl_init()/bt656_video_open(), when the
 *          project already calls `lv_timer_handler()` itself. The library then
 *          creates no host thread; the application must call
 *          bt656_lvgl_poll_calls() once per iteration so that
 *          bt656_video_open()/close() from other threads still work.
 *
 * @param[in] external RT_TRUE when the application owns the LVGL loop
 */
void bt656_lvgl_set_external_loop(rt_bool_t external);

/**
 * @brief Stop the LVGL host thread (closes the video first).
 */
void bt656_lvgl_deinit(void);

/**
 * @brief Run a callback on the LVGL host thread and wait for it.
 *
 * @details LVGL is not thread safe. Everything that touches lv_*() from another
 *          thread (creating screens, widgets, changing texts, ...) has to be
 *          marshalled with this function.
 *
 * @param[in] fn         Callback executed on the LVGL host thread
 * @param[in] arg        Opaque argument passed to @p fn
 * @param[in] timeout_ms How long the caller waits for the callback to finish
 *
 * @return RT_EOK when the callback ran, -RT_EBUSY when another call is pending,
 *         -RT_ETIMEOUT when the host thread did not service it in time.
 */
int bt656_lvgl_call(void (*fn)(void *arg), void *arg, rt_int32_t timeout_ms);

/**
 * @brief Service a pending bt656_lvgl_call(); called by the host thread loop.
 *
 * @note Only needed if the application runs its own LVGL loop; call it once per
 *       iteration before lv_timer_handler().
 */
void bt656_lvgl_poll_calls(void);

/**
 * @brief Query whether the LVGL host thread is alive.
 *
 * @return RT_TRUE when the LVGL application owns the display.
 */
rt_bool_t bt656_lvgl_active(void);

#endif /* BT656_DEMO_USING_LVGL */

#ifdef __cplusplus
}
#endif

#endif /* __BT656_LVGL_H__ */
