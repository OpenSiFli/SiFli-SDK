/**
 * @file bt656_show.h
 * @brief BT656 example display and continuous preview interface.
 *
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef __BT656_SHOW_H__
#define __BT656_SHOW_H__

#include <rtthread.h>

#include "bt656.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Capture mode of the continuous preview.
 *
 * @note Both modes currently use the same continuous capture path; the mode is
 *       only stored so that `camera info` can report which one was requested.
 */
typedef enum
{
    BT656_PREVIEW_FRAME = 0,  /**< Requested as "frame"; same path as stream */
    BT656_PREVIEW_STREAM,     /**< Requested as "stream"; same path as frame */
} camera_preview_mode_t;

/**
 * @brief Bring the LCD path up before capture starts.
 *
 * @details Points the LCDC scan at the canvas and clears it to white. Call it
 *          before bt656_start(): bringing the panel up takes a moment, and a
 *          capture running without a consumer overflows the DCMI FIFO, which
 *          shifts the first bytes written into the ring.
 *
 * @return Error code.
 */
int camera_display_init(void);

/**
 * @brief Capture and show one frame (snapshot).
 *
 * @param[in] timeout_ms Capture timeout in milliseconds; <= 0 uses the default.
 *
 * @return Error code.
 *
 * @pre bt656_init() + bt656_start() must already have been called.
 */
int camera_show_once(rt_int32_t timeout_ms);

/**
 * @brief Start the continuous preview.
 *
 * @details Initializes bt656_init() / bt656_start() internally. Each start is a
 *          new session: decoder soft reset -> reload register table -> wait for
 *          a stable lock -> DCMI init -> start streaming -> establish the LCD
 *          self-scan.
 *
 * @param[in] mode        Preview mode: FRAME / STREAM.
 * @param[in] interval_ms Minimum interval between two frames in milliseconds;
 *                        0 means full speed.
 *
 * @return Error code.
 * @retval RT_EOK Success.
 * @retval -RT_EBUSY Preview is already running.
 * @retval -RT_ENOMEM Thread creation failed.
 */
int camera_preview_start(camera_preview_mode_t mode, rt_int32_t interval_ms);

/**
 * @brief Stop the preview and wait for the thread to exit.
 *
 * @return Error code.
 * @retval RT_EOK Fully stopped.
 * @retval -RT_ETIMEOUT The thread did not exit within 3 seconds.
 */
int camera_preview_stop(void);

/**
 * @brief Query whether the preview is running.
 *
 * @return RT_TRUE when running.
 */
rt_bool_t camera_preview_running(void);

/**
 * @brief Get the current preview mode.
 *
 * @return Preview mode.
 */
camera_preview_mode_t camera_preview_mode(void);

/**
 * @brief Read preview statistics.
 *
 * @param[out] frames Number of captured frames (may be NULL).
 * @param[out] fails  Number of capture failures (may be NULL).
 *
 * @note The statistics are retained after stop.
 */
void camera_preview_stats(rt_uint32_t *frames, rt_uint32_t *fails);

/**
 * @brief Query whether the LVGL application owns the LCD / capture path.
 *
 * @details `camera stream` (native preview) and the LVGL application both use
 *          the LCDC and the DCMI, so every entry point must refuse to start
 *          while this returns RT_TRUE. Implemented by the LVGL library
 *          (bt656_lvgl.c); when the LVGL demo is compiled out it always returns
 *          RT_FALSE.
 *
 * @return RT_TRUE while the LVGL host thread is running.
 */
rt_bool_t bt656_lvgl_active(void);

/**
 * @brief Composite one YUV422 (packed UYVY) frame into an RGB565 canvas.
 *
 * @details Same EPIC hardware colour conversion as the native preview, but the
 *          destination canvas is supplied by the caller. Used by the LVGL demos
 *          to blit the live picture straight into LVGL's draw buffer.
 *
 *          The frame is scaled onto exactly the (x, y, w, h) window. EPIC
 *          scales X and Y independently, so this is a non-uniform (stretch)
 *          scaling: the caller decides the final W/H and the aspect ratio does
 *          not have to be preserved (see BT656_VIDEO_DISP_W / _H in
 *          bt656_lvgl.h). Both w and h are rounded down to even numbers.
 *          The caller must guarantee that (x + w) <= canvas_width and
 *          (y + h) <= canvas_height.
 *
 * @param[in] canvas        Top-left pixel of the destination RGB565 canvas
 * @param[in] canvas_width  Canvas width in pixels (EPIC coordinate system)
 * @param[in] canvas_height Canvas height in pixels
 * @param[in] frame         Borrowed capture frame
 * @param[in] x, y          Destination window position on the canvas
 * @param[in] w, h          Destination window size (exact, not a maximum)
 *
 * @return RT_EOK when EPIC rendered the frame.
 * @retval -RT_EINVAL Bad canvas / frame / window.
 * @retval -RT_EEMPTY The frame does not hold one complete line yet.
 * @retval -RT_EIO    EPIC is unavailable or the blend failed.
 */
int camera_epic_blit(rt_uint8_t *canvas, rt_int32_t canvas_width,
                     rt_int32_t canvas_height,
                     const struct bt656_frame *frame,
                     rt_int32_t x, rt_int32_t y, rt_int32_t w, rt_int32_t h);

/**
 * @brief Convert one captured frame from UYVY to RGB565 in place.
 *
 * @details Packed YUV422 and RGB565 are both 2 bytes per pixel, so the frame
 *          buffer can hold either representation - no extra canvas is needed.
 *          EPIC converts one output window at a time (read the window, write it
 *          back), so source == destination is safe.
 *
 *          Used by the LVGL overlay default mode (BT656_VIDEO_FAST_PATH = 0):
 *          the converted buffer is a plain RGB565 image that `lv_image` can draw
 *          and scale through LVGL's own API.
 *
 * @param[in,out] frame Frame whose buffer is converted; geometry unchanged.
 *
 * @return RT_EOK, -RT_EINVAL for a bad frame, -RT_EIO when EPIC failed.
 *
 * @warning The frame content is destroyed (it becomes RGB565). Do not read it as
 *          YUV afterwards and do not convert it twice.
 */
int camera_epic_rgb_inplace(const struct bt656_frame *frame);

/**
 * @brief Borrow the full-screen RGB565 canvas.
 *
 * @param[out] size Canvas size in bytes (may be NULL).
 *
 * @return Canvas address, or RT_NULL when the canvas is unavailable.
 *
 * @note The canvas belongs to the native preview, and the LVGL overlay
 *       (`bt656_video_open()`) reuses it as its second (back) draw buffer.
 *       External callers must not touch it while either `camera stream` or the
 *       LVGL overlay is running; camera_show_once() rejects that case.
 */
rt_uint8_t *camera_show_canvas(rt_uint32_t *size);

/**
 * @brief Borrow LVGL's full-screen canvas as the native preview's back buffer.
 *
 * @param[out] size Canvas size in bytes (may be NULL).
 *
 * @return `buf1_1`, or RT_NULL while the video is open (the video owns both
 *         canvases) or when the LVGL demo is not compiled.
 *
 * @note `camera stream` and the LVGL application are mutually exclusive. The
 *       native preview uses this canvas as its second (back) buffer so it can
 *       switch the LCDC layer after EPIC completed, without allocating a third
 *       1.2 MB buffer. Returns RT_NULL when the LVGL demo is not built, in
 *       which case the native preview stays single-buffered.
 */
rt_uint8_t *bt656_lvgl_canvas(rt_uint32_t *size);

#ifdef __cplusplus
}
#endif

#endif /* __BT656_SHOW_H__ */
