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
 * @brief Query whether the LVGL preview owns the capture path.
 *
 * @details The native preview and the LVGL preview both consume bt656_get()
 *          frames and own the LCD, so only one of them may run at a time. This
 *          returns the LVGL side of that state; when the LVGL demo is compiled
 *          out it always returns RT_FALSE.
 *
 * @return RT_TRUE when the camera_lvgl demo is active.
 */
rt_bool_t camera_lvgl_running(void);

/**
 * @brief Borrow the full-screen RGB565 canvas.
 *
 * @param[out] size Canvas size in bytes (may be NULL).
 *
 * @return Canvas address, or RT_NULL when the canvas is unavailable.
 *
 * @note The canvas belongs to the native preview, and `camera_lvgl` reuses it
 *       as its second (back) draw buffer. External callers must not touch it
 *       while either `camera stream` or `camera_lvgl` is running;
 *       camera_show_once() rejects that case.
 */
rt_uint8_t *camera_show_canvas(rt_uint32_t *size);

/**
 * @brief Borrow LVGL's full-screen canvas as the native preview's back buffer.
 *
 * @param[out] size Canvas size in bytes (may be NULL).
 *
 * @return `buf1_1`, or RT_NULL when the LVGL demo is not compiled or
 *         `camera_lvgl` is currently running.
 *
 * @note `camera stream` and `camera_lvgl` are mutually exclusive. The native
 *       preview uses this canvas as its second (back) buffer so it can switch
 *       the LCDC layer after EPIC completed, without allocating a third 1.2 MB
 *       buffer. Returns RT_NULL when the LVGL demo is not built, in which case
 *       the native preview stays single-buffered.
 */
rt_uint8_t *camera_lvgl_canvas(rt_uint32_t *size);

#ifdef __cplusplus
}
#endif

#endif /* __BT656_SHOW_H__ */
