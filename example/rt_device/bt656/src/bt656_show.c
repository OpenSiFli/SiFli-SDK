/**
 * @file bt656_show.c
 * @brief BT656 local display on the LCD (EPIC/CPU color conversion).
 *
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/** @brief BT656 -> LCD display (RT-Thread native path, no LVGL dependency).
 *
 * Data flow:
 *   snapshot: bt656_get() borrows a frame -> EPIC YUV422 -> RGB565 -> release
 *   frame/stream: the same capture thread loops get -> render -> release
 *
 * Key points:
 *   - The panel is RAMLESS DPI with line-buffer bypass: draw_rect can only cover
 *     the full screen, and the PTC state machine keeps scanning whatever buffer
<<<<<<< HEAD   (0cd56a fix(board/eh-lb520): use project level ptab for 1MB SiP NOR)
 *     was handed to it first. So the scan start is pointed at show_fb only once,
<<<<<<< PATCH SET (cb46fa feat(example/rt_device/bt656): add LVGL preview mode for UI )
 *     then every frame just updates the canvas and writes back the cache;
=======
 *     was handed to it. When a second canvas is available (LVGL's buf1_1 while
 *     camera_lvgl is not running), each completed frame is handed to the LCDC
 *     and the scan base is switched; otherwise the scan starts on show_fb once
 *     and every frame updates that canvas in place;
>>>>>>> CHANGE (350f5c feat(example/rt_device/bt656): add LVGL preview mode for UI )
=======
 *     then every frame just updates the canvas;
>>>>>>> BASE      (8d7bbc feat(example/rt_device/bt656): add AHD 720P support with sca)
 *   - RTGRAPHIC_CTRL_SET_BUF_FORMAT(RGB565) must come first, otherwise the layer
 *     data_format is 0 and HAL_LCDC_GetPixelSize() asserts;
 *   - Only EPIC hardware conversion is used (EPIC_INPUT_YUV422_PACKED_UYVY ->
 *     EPIC_COLOR_RGB565). There is no CPU color conversion and no fallback:
 *     if EPIC fails the frame is reported as an error and the previous picture
 *     stays on screen;
 *   - The capture side always keeps the full 1280x720 frame. The display layer
 *     either center-crops it 1:1 to the panel (SHOW_SCALE_TO_FIT 0) or scales
 *     it down to fit the panel through the EPIC video layer
 *     (SHOW_SCALE_TO_FIT 1, the default);
 *   - EPIC is an asynchronous DMA whose completion callback is awaited by
 *     show_epic_draw(), so "render, then return" is enough. On AHD the circular
 *     capture DMA may already overwrite the source slot again; that is accepted
 *     (a slow consumer gets a torn frame, never a stalled capture).
 */

#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>
#include <string.h>
#include <stdlib.h>

#include "mem_section.h"
#include "bt656.h"
#include "bt656_show.h"
#include "cpu_usage_profiler.h"

/**
 * EPIC hardware color conversion (YUV422 -> RGB565).
 * Same path LVGL uses on the 57x (EPIC_INPUT_YUV422_PACKED_* +
 * EPIC_COLOR_RGB565); the low-level drv_epic_blend() is called directly here.
 */
#if defined(BSP_USING_EPIC) && !defined(DRV_EPIC_NEW_API)
    #define SHOW_EPIC_ENABLE    1
    #include <drv_epic.h>
#else
    #define SHOW_EPIC_ENABLE    0
#endif

#define DBG_TAG "bt656.show"
#define DBG_LVL DBG_INFO
#include <rtdbg.h>

#ifndef LCD_HOR_RES_MAX
    #define LCD_HOR_RES_MAX 1024
#endif
#ifndef LCD_VER_RES_MAX
    #define LCD_VER_RES_MAX 600
#endif

/** @brief EPIC 1:1 scale value (EPIC_INPUT_SCALE_NONE in bf0_hal_epic.h), any
 *         other value is a scale factor: >1:1 scales down, <1:1 scales up. */
#if SHOW_EPIC_ENABLE
    #define SHOW_EPIC_SCALE_NONE    EPIC_INPUT_SCALE_NONE
#else
    /* EPIC is compiled out and show_init() refuses to display at all, so this
    * value is only used by the 1:1 calls into the stub; keep it equal to
    * EPIC_INPUT_SCALE_NONE to document the intent. */
    #define SHOW_EPIC_SCALE_NONE    1024
#endif

/**
 * @brief Scale a source larger than the panel down so that it fits, instead of
 *        center-cropping it 1:1.
 *
 * AHD delivers 1280x720 while the panel is 1024x600, so the 1:1 crop path
 * throws away 128 columns on each side of the picture. With this enabled (the
 * default) the whole frame is scaled down by the EPIC video layer, keeping the
 * aspect ratio (1280x720 -> 1024x576, 12 white rows above and below). Define it
 * as 0 to restore the 1:1 center crop.
 *
 * Deliberately a macro of this file and not a Kconfig option: it only selects
 * the display policy of the BT656 local preview.
 */
#ifndef SHOW_SCALE_TO_FIT
    #define SHOW_SCALE_TO_FIT   1
#endif

#define FB_LINE_BYTES   (LCD_HOR_RES_MAX * 2)
#define FB_BYTES        (FB_LINE_BYTES * LCD_VER_RES_MAX)

/** Full-screen RGB565 canvas (1024*600*2 = 1.2 MB).
 *
 * Kept in the PSRAM2 frambuf section: the AHD capture pool now uses PSRAM1 so
 * that PSRAM2 is free for both this canvas and LVGL's full-screen framebuffer.
 */
L2_NON_RET_BSS_SECT(frambuf, ALIGN(64) static rt_uint8_t show_fb[FB_BYTES]);

/** Double-buffer roles for the native preview. `show_front` is being scanned,
 *  `show_back` is being composed, `show_target` is the canvas the current
 *  render writes into. With no second canvas all three point at show_fb and
 *  show_swap() is a no-op. */
static rt_uint8_t *show_target = show_fb;
static rt_uint8_t *show_front = show_fb;
static rt_uint8_t *show_back = show_fb;
static rt_uint8_t *show_second = RT_NULL;

/** @brief Borrow the full-screen RGB565 canvas (see bt656_show.h).
 *
 * @param[out] size Canvas size in bytes.
 *
 * @return The full-screen RGB565 canvas.
 *
 * @note The canvas belongs to the native preview and is reused by
 *       `camera_lvgl` as its second draw buffer. The canvas is placed in the
 *       PSRAM2 frambuf section and is cacheable: a caller that writes it from
 *       the CPU must clean the cache before the LCDC/PTC reads it.
 */
rt_uint8_t *camera_show_canvas(rt_uint32_t *size)
{
    if (size != RT_NULL)
    {
        *size = (rt_uint32_t)sizeof(show_fb);
    }

    return show_fb;
}

static rt_device_t show_lcd;
static struct rt_semaphore show_done;
static rt_bool_t show_inited = RT_FALSE;
static rt_bool_t show_sem_inited = RT_FALSE;

/** show and preview share the same show_fb and LCD message queue, so they must
 *  be serialized */
static struct rt_mutex show_lock;
static rt_bool_t show_lock_inited = RT_FALSE;

static void show_lock_take(void)
{
    if (show_lock_inited)
    {
        rt_mutex_take(&show_lock, RT_WAITING_FOREVER);
    }
}

static void show_lock_release(void)
{
    if (show_lock_inited)
    {
        rt_mutex_release(&show_lock);
    }
}

/** Whether the LCDC continuous scan already points at show_fb (established once) */
static rt_bool_t show_attached = RT_FALSE;

/** Number of EPIC blend failures, used to rate-limit the error log */
static rt_uint32_t show_epic_fail;
/** Consecutive EPIC successes; only a healthy run clears the failure history so
 *  the rate-limited log cannot be defeated by an alternating fail/success */
static rt_uint32_t show_epic_ok;

static rt_err_t show_lcd_tx_done(rt_device_t dev, void *buffer)
{
    (void)dev;
    (void)buffer;
    rt_sem_release(&show_done);
    return RT_EOK;
}

#if SHOW_EPIC_ENABLE
static struct rt_semaphore show_epic_sem;
static rt_bool_t show_epic_sem_inited = RT_FALSE;

static void show_epic_done(EPIC_HandleTypeDef *epic)
{
    (void)epic;
    rt_sem_release(&show_epic_sem);
}

/** @brief Largest window drv_epic_blend() handles in one call (57x limit).
 *
 * @note Must stay EVEN: each tile's source address is
 *       x * 2 bytes, and a YUV422 chroma pair is 4 bytes. Splitting at an odd x
 *       (for example 505) starts the next tile in the middle of a pair, which
 *       swaps U and V for that whole tile (red turns blue on one side).
 */
#define SHOW_EPIC_TILE_MAX  504

/** @brief EPIC completion timeout for one 1:1 tile. A 504x504 YUV blend needs
 *         a few milliseconds, so 100 ms already means "EPIC is stuck". */
#define SHOW_EPIC_TILE_WAIT_MS      100

/** @brief EPIC completion timeout for a scaled window. drv_epic_blend() splits
 *         it into several tiles that are chained from the completion interrupt,
 *         so one call has to wait for the whole sequence. It must stay below
 *         ~1 s: camera_preview_stop() joins the preview thread within 3 s, and
 *         the thread may also be blocked in bt656_get() for PREVIEW_WAIT_MS. */
#define SHOW_EPIC_SCALED_WAIT_MS    500

/** @brief Get the EPIC completion semaphore ready for one blend operation.
 *
 * @return RT_TRUE when the semaphore can be used.
 */
static rt_bool_t show_epic_begin(void)
{
    if (!show_epic_sem_inited)
    {
        if (rt_sem_init(&show_epic_sem, "ark_epic", 0, RT_IPC_FLAG_FIFO) != RT_EOK)
        {
            return RT_FALSE;
        }
        show_epic_sem_inited = RT_TRUE;
    }
    while (rt_sem_take(&show_epic_sem, 0) == RT_EOK)
    {
    }

    return RT_TRUE;
}

<<<<<<< PATCH SET (cb46fa feat(example/rt_device/bt656): add LVGL preview mode for UI )
<<<<<<< HEAD   (0cd56a fix(board/eh-lb520): use project level ptab for 1MB SiP NOR)
    /*
     * Restrict the output canvas to the video rectangle: a full-screen output
     * would overwrite the white border around the video every frame.
     */
    HAL_EPIC_LayerConfigInit(&out);
    out.data = show_fb + ((rt_uint32_t)dy * LCD_HOR_RES_MAX + (rt_uint32_t)dx) * 2U;
    out.color_mode = EPIC_COLOR_RGB565;
    out.width = (uint16_t)w;
    out.height = (uint16_t)h;
    out.total_width = LCD_HOR_RES_MAX;
    out.x_offset = 0;
    out.y_offset = 0;
    out.data_size = (uint32_t)LCD_HOR_RES_MAX * (uint32_t)h * 2U;
    out.color_en = RT_FALSE;

    if (drv_epic_blend(&fg, 1, &out, show_epic_done) != RT_EOK)
=======
/** @brief EPIC result bookkeeping: failure accounting/rate-limited log, and the
 *         cache maintenance for the rows EPIC wrote into the target canvas.
 *
 * @param[in] ok RT_FALSE when a blend failed
 * @param[in] dy First canvas row written
 * @param[in] h  Number of rows written
 *
 * @return ok, so the caller can return it directly.
 */
static rt_bool_t show_epic_report(rt_bool_t ok, rt_int32_t dy, rt_int32_t h)
{
    if (!ok)
>>>>>>> CHANGE (350f5c feat(example/rt_device/bt656): add LVGL preview mode for UI )
=======
/** @brief EPIC result bookkeeping: failure accounting/rate-limited log, and the
 *         cache maintenance for the rows EPIC wrote into show_fb.
 *
 * @param[in] ok RT_FALSE when a blend failed
 * @param[in] dy First canvas row written
 * @param[in] h  Number of rows written
 *
 * @return ok, so the caller can return it directly.
 */
static rt_bool_t show_epic_report(rt_bool_t ok, rt_int32_t dy, rt_int32_t h)
{
    if (!ok)
>>>>>>> BASE      (8d7bbc feat(example/rt_device/bt656): add AHD 720P support with sca)
    {
        show_epic_ok = 0U;
        show_epic_fail++;
        if ((show_epic_fail <= 3U) || ((show_epic_fail % 100U) == 0U))
        {
            LOG_E("epic blend failed (%u times), keep previous picture",
                  (unsigned int)show_epic_fail);
        }
        return RT_FALSE;
    }

    /* EPIC writes the target canvas through DMA; the CPU must drop the stale
     * cache lines for these rows */
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    SCB_InvalidateDCache_by_Addr((uint32_t *)(show_target + dy * FB_LINE_BYTES),
                                 (int32_t)(h * FB_LINE_BYTES));
#endif
    __DSB();
    /*
     * Only a sustained healthy run clears the failure history: resetting it on
     * every success would defeat the rate-limited log when EPIC alternates
     * between success and failure.
     */
    if (show_epic_ok < 10U)
    {
        show_epic_ok++;
        if (show_epic_ok >= 10U)
        {
            show_epic_fail = 0U;
        }
    }
    return RT_TRUE;
}
<<<<<<< PATCH SET (cb46fa feat(example/rt_device/bt656): add LVGL preview mode for UI )
<<<<<<< HEAD   (0cd56a fix(board/eh-lb520): use project level ptab for 1MB SiP NOR)
=======

/** @brief Composite ONE source window onto the canvas through EPIC, optionally
 *         scaling it (drv_epic_blend(), LVGL's YUV image path, at alpha=255).
 *
 * @param[in] src             First source pixel of the window
 * @param[in] src_stride      Bytes per source line (src_total_width * 2)
 * @param[in] src_total_width Source line width in pixels
 * @param[in] src_w, src_h    Visible source window in pixels
 * @param[in] dx, dy          Canvas position of the window (top-left)
 * @param[in] dst_w, dst_h    Window size on the canvas
 * @param[in] scale_x, scale_y EPIC scale, SHOW_EPIC_SCALE_NONE for 1:1
 * @param[in] wait_ms         EPIC completion timeout
 *
 * @note A scale maps the source rect onto the destination rect about the
 *       window's top-left corner, so the pivot is passed as (0,0) on purpose:
 *       the HAL replaces the requested pivot with the layer centre and
 *       compensates the layer offset, and any non-zero pivot here would keep
 *       the centre (instead of the top-left) in place and shift the picture.
 *
 * @return RT_TRUE when EPIC completed this window.
 */
static rt_bool_t show_epic_blend_window(const rt_uint8_t *src, rt_int32_t src_stride,
                                        rt_int32_t src_total_width,
                                        rt_int32_t src_w, rt_int32_t src_h,
                                        rt_int32_t dx, rt_int32_t dy,
                                        rt_int32_t dst_w, rt_int32_t dst_h,
                                        rt_uint32_t scale_x, rt_uint32_t scale_y,
                                        rt_int32_t wait_ms)
{
    EPIC_LayerConfigTypeDef fg;
    EPIC_LayerConfigTypeDef out;

    HAL_EPIC_LayerConfigInit(&fg);
    fg.data = (uint8_t *)src;
    fg.color_mode = EPIC_INPUT_YUV422_PACKED_UYVY;
    fg.width = (uint16_t)src_w;
    fg.height = (uint16_t)src_h;
    fg.total_width = (uint16_t)src_total_width;
    fg.x_offset = (int16_t)dx;
    fg.y_offset = (int16_t)dy;
    fg.alpha = 255;
    fg.yuv.y_buf = fg.data;
    /* Cover the rows from this window's origin to its last row */
    fg.data_size = (uint32_t)src_h * (uint32_t)src_stride;

    if ((scale_x != SHOW_EPIC_SCALE_NONE) || (scale_y != SHOW_EPIC_SCALE_NONE))
    {
        fg.transform_cfg.scale_x = scale_x;
        fg.transform_cfg.scale_y = scale_y;
        fg.transform_cfg.pivot_x = 0;
        fg.transform_cfg.pivot_y = 0;
        fg.transform_cfg.angle = 0;
        fg.transform_cfg.h_mirror = 0;
        fg.transform_cfg.v_mirror = 0;
    }

    /*
     * Restrict the output canvas to the window: a full-screen output would
     * overwrite the white border around the video every frame.
     */
    HAL_EPIC_LayerConfigInit(&out);
    out.data = show_target + ((rt_uint32_t)dy * LCD_HOR_RES_MAX + (rt_uint32_t)dx) * 2U;
    out.color_mode = EPIC_COLOR_RGB565;
    out.width = (uint16_t)dst_w;
    out.height = (uint16_t)dst_h;
    out.total_width = LCD_HOR_RES_MAX;
    out.x_offset = (int16_t)dx;
    out.y_offset = (int16_t)dy;
    out.data_size = (uint32_t)LCD_HOR_RES_MAX * (uint32_t)dst_h * 2U;
    out.color_en = RT_FALSE;

    if (drv_epic_blend(&fg, 1, &out, show_epic_done) != RT_EOK)
    {
        return RT_FALSE;
    }
    if (rt_sem_take(&show_epic_sem, rt_tick_from_millisecond(wait_ms)) != RT_EOK)
    {
        /* Do not call drv_epic_wait_done: it asserts in the debug build */
        return RT_FALSE;
    }

    return RT_TRUE;
}

/** @brief Render one window onto the canvas with EPIC, either 1:1 (crop) or
 *         scaled.
 *
 * @param[in] src, src_stride, src_total_width See show_epic_blend_window()
 * @param[in] dx, dy           Canvas position of the window
 * @param[in] src_w, src_h     Visible source window
 * @param[in] dst_w, dst_h     Window size on the canvas: equal to src_w/src_h is
 *                             a 1:1 crop, otherwise the window is scaled
 * @param[in] scale_x, scale_y EPIC scale used by the scaled case
 *
 * @details The 57x EPIC handles at most 505 pixels per blend, so a 1:1 window
 *          is split here into <= SHOW_EPIC_TILE_MAX tiles, each tile moving both
 *          the source origin and the destination origin: no scaling is
 *          configured and the source window is exactly the requested crop.
 *          Doing it here (instead of relying on drv_epic_blend()'s internal
 *          split) avoids depending on how that split maps a non-zero source
 *          offset together with a total_width that differs from the visible
 *          width.
 *
 *          A scaled window is handed to drv_epic_blend() in one call: it splits
 *          the destination itself and the HAL turns every split back into a
 *          source sub-window (the transform is computed in canvas coordinates),
 *          which keeps the scale phase identical across the splits by design;
 *          whether the seam is pixel-exact still has to be confirmed on the
 *          board. Splitting it here would have to invent the source window of
 *          every tile, and the scale/rounding of each tile edge would leave
 *          seams.
 *
 * @return RT_TRUE on success: show_fb was written by EPIC and invalidated.
 */
static rt_bool_t show_epic_draw(const rt_uint8_t *src, rt_int32_t src_stride,
                                rt_int32_t src_total_width,
                                rt_int32_t dx, rt_int32_t dy,
                                rt_int32_t src_w, rt_int32_t src_h,
                                rt_int32_t dst_w, rt_int32_t dst_h,
                                rt_uint32_t scale_x, rt_uint32_t scale_y)
{
    rt_bool_t ok = RT_TRUE;
    rt_bool_t crop;

    if ((src == RT_NULL) || (src_w <= 0) || (src_h <= 0) ||
            (dst_w <= 0) || (dst_h <= 0) ||
            (src_total_width < src_w) || (src_stride != (src_total_width * 2)))
    {
        return RT_FALSE;
    }
    if ((dx < 0) || (dy < 0) ||
            ((dx + dst_w) > LCD_HOR_RES_MAX) || ((dy + dst_h) > LCD_VER_RES_MAX))
    {
        return RT_FALSE;
    }

    if (!show_epic_begin())
    {
        return RT_FALSE;
    }

    crop = ((dst_w == src_w) && (dst_h == src_h)) ? RT_TRUE : RT_FALSE;

    if (crop)
    {
        rt_int32_t tx;
        rt_int32_t ty;

        for (ty = 0; (ty < dst_h) && ok; ty += SHOW_EPIC_TILE_MAX)
        {
            rt_int32_t th = dst_h - ty;

            if (th > SHOW_EPIC_TILE_MAX)
            {
                th = SHOW_EPIC_TILE_MAX;
            }

            for (tx = 0; (tx < dst_w) && ok; tx += SHOW_EPIC_TILE_MAX)
            {
                rt_int32_t tw = dst_w - tx;

                if (tw > SHOW_EPIC_TILE_MAX)
                {
                    tw = SHOW_EPIC_TILE_MAX;
                }

                ok = show_epic_blend_window(src + (rt_uint32_t)ty * (rt_uint32_t)src_stride +
                                            (rt_uint32_t)tx * 2U,
                                            src_stride, src_total_width,
                                            tw, th, dx + tx, dy + ty, tw, th,
                                            SHOW_EPIC_SCALE_NONE, SHOW_EPIC_SCALE_NONE,
                                            SHOW_EPIC_TILE_WAIT_MS);
            }
        }
    }
    else
    {
        ok = show_epic_blend_window(src, src_stride, src_total_width,
                                    src_w, src_h, dx, dy, dst_w, dst_h,
                                    scale_x, scale_y, SHOW_EPIC_SCALED_WAIT_MS);
    }

    return show_epic_report(ok, dy, dst_h);
}
>>>>>>> CHANGE (350f5c feat(example/rt_device/bt656): add LVGL preview mode for UI )
#else
static rt_bool_t show_epic_blit(const rt_uint8_t *src, rt_int32_t stride,
=======

/** @brief Composite ONE source window onto the canvas through EPIC, optionally
 *         scaling it (drv_epic_blend(), LVGL's YUV image path, at alpha=255).
 *
 * @param[in] src             First source pixel of the window
 * @param[in] src_stride      Bytes per source line (src_total_width * 2)
 * @param[in] src_total_width Source line width in pixels
 * @param[in] src_w, src_h    Visible source window in pixels
 * @param[in] dx, dy          Canvas position of the window (top-left)
 * @param[in] dst_w, dst_h    Window size on the canvas
 * @param[in] scale_x, scale_y EPIC scale, SHOW_EPIC_SCALE_NONE for 1:1
 * @param[in] wait_ms         EPIC completion timeout
 *
 * @note A scale maps the source rect onto the destination rect about the
 *       window's top-left corner, so the pivot is passed as (0,0) on purpose:
 *       the HAL replaces the requested pivot with the layer centre and
 *       compensates the layer offset, and any non-zero pivot here would keep
 *       the centre (instead of the top-left) in place and shift the picture.
 *
 * @return RT_TRUE when EPIC completed this window.
 */
static rt_bool_t show_epic_blend_window(const rt_uint8_t *src, rt_int32_t src_stride,
                                        rt_int32_t src_total_width,
                                        rt_int32_t src_w, rt_int32_t src_h,
                                        rt_int32_t dx, rt_int32_t dy,
                                        rt_int32_t dst_w, rt_int32_t dst_h,
                                        rt_uint32_t scale_x, rt_uint32_t scale_y,
                                        rt_int32_t wait_ms)
{
    EPIC_LayerConfigTypeDef fg;
    EPIC_LayerConfigTypeDef out;

    HAL_EPIC_LayerConfigInit(&fg);
    fg.data = (uint8_t *)src;
    fg.color_mode = EPIC_INPUT_YUV422_PACKED_UYVY;
    fg.width = (uint16_t)src_w;
    fg.height = (uint16_t)src_h;
    fg.total_width = (uint16_t)src_total_width;
    fg.x_offset = (int16_t)dx;
    fg.y_offset = (int16_t)dy;
    fg.alpha = 255;
    fg.yuv.y_buf = fg.data;
    /* Cover the rows from this window's origin to its last row */
    fg.data_size = (uint32_t)src_h * (uint32_t)src_stride;

    if ((scale_x != SHOW_EPIC_SCALE_NONE) || (scale_y != SHOW_EPIC_SCALE_NONE))
    {
        fg.transform_cfg.scale_x = scale_x;
        fg.transform_cfg.scale_y = scale_y;
        fg.transform_cfg.pivot_x = 0;
        fg.transform_cfg.pivot_y = 0;
        fg.transform_cfg.angle = 0;
        fg.transform_cfg.h_mirror = 0;
        fg.transform_cfg.v_mirror = 0;
    }

    /*
     * Restrict the output canvas to the window: a full-screen output would
     * overwrite the white border around the video every frame.
     */
    HAL_EPIC_LayerConfigInit(&out);
    out.data = show_fb + ((rt_uint32_t)dy * LCD_HOR_RES_MAX + (rt_uint32_t)dx) * 2U;
    out.color_mode = EPIC_COLOR_RGB565;
    out.width = (uint16_t)dst_w;
    out.height = (uint16_t)dst_h;
    out.total_width = LCD_HOR_RES_MAX;
    out.x_offset = (int16_t)dx;
    out.y_offset = (int16_t)dy;
    out.data_size = (uint32_t)LCD_HOR_RES_MAX * (uint32_t)dst_h * 2U;
    out.color_en = RT_FALSE;

    if (drv_epic_blend(&fg, 1, &out, show_epic_done) != RT_EOK)
    {
        return RT_FALSE;
    }
    if (rt_sem_take(&show_epic_sem, rt_tick_from_millisecond(wait_ms)) != RT_EOK)
    {
        /* Do not call drv_epic_wait_done: it asserts in the debug build */
        return RT_FALSE;
    }

    return RT_TRUE;
}

/** @brief Render one window onto the canvas with EPIC, either 1:1 (crop) or
 *         scaled.
 *
 * @param[in] src, src_stride, src_total_width See show_epic_blend_window()
 * @param[in] dx, dy           Canvas position of the window
 * @param[in] src_w, src_h     Visible source window
 * @param[in] dst_w, dst_h     Window size on the canvas: equal to src_w/src_h is
 *                             a 1:1 crop, otherwise the window is scaled
 * @param[in] scale_x, scale_y EPIC scale used by the scaled case
 *
 * @details The 57x EPIC handles at most 505 pixels per blend, so a 1:1 window
 *          is split here into <= SHOW_EPIC_TILE_MAX tiles, each tile moving both
 *          the source origin and the destination origin: no scaling is
 *          configured and the source window is exactly the requested crop.
 *          Doing it here (instead of relying on drv_epic_blend()'s internal
 *          split) avoids depending on how that split maps a non-zero source
 *          offset together with a total_width that differs from the visible
 *          width.
 *
 *          A scaled window is handed to drv_epic_blend() in one call: it splits
 *          the destination itself and the HAL turns every split back into a
 *          source sub-window (the transform is computed in canvas coordinates),
 *          which keeps the scale phase identical across the splits by design;
 *          whether the seam is pixel-exact still has to be confirmed on the
 *          board. Splitting it here would have to invent the source window of
 *          every tile, and the scale/rounding of each tile edge would leave
 *          seams.
 *
 * @return RT_TRUE on success: show_fb was written by EPIC and invalidated.
 */
static rt_bool_t show_epic_draw(const rt_uint8_t *src, rt_int32_t src_stride,
                                rt_int32_t src_total_width,
>>>>>>> BASE      (8d7bbc feat(example/rt_device/bt656): add AHD 720P support with sca)
                                rt_int32_t dx, rt_int32_t dy,
                                rt_int32_t src_w, rt_int32_t src_h,
                                rt_int32_t dst_w, rt_int32_t dst_h,
                                rt_uint32_t scale_x, rt_uint32_t scale_y)
{
    rt_bool_t ok = RT_TRUE;
    rt_bool_t crop;

    if ((src == RT_NULL) || (src_w <= 0) || (src_h <= 0) ||
            (dst_w <= 0) || (dst_h <= 0) ||
            (src_total_width < src_w) || (src_stride != (src_total_width * 2)))
    {
        return RT_FALSE;
    }
    if ((dx < 0) || (dy < 0) ||
            ((dx + dst_w) > LCD_HOR_RES_MAX) || ((dy + dst_h) > LCD_VER_RES_MAX))
    {
        return RT_FALSE;
    }

    if (!show_epic_begin())
    {
        return RT_FALSE;
    }

    crop = ((dst_w == src_w) && (dst_h == src_h)) ? RT_TRUE : RT_FALSE;

    if (crop)
    {
        rt_int32_t tx;
        rt_int32_t ty;

        for (ty = 0; (ty < dst_h) && ok; ty += SHOW_EPIC_TILE_MAX)
        {
            rt_int32_t th = dst_h - ty;

            if (th > SHOW_EPIC_TILE_MAX)
            {
                th = SHOW_EPIC_TILE_MAX;
            }

            for (tx = 0; (tx < dst_w) && ok; tx += SHOW_EPIC_TILE_MAX)
            {
                rt_int32_t tw = dst_w - tx;

                if (tw > SHOW_EPIC_TILE_MAX)
                {
                    tw = SHOW_EPIC_TILE_MAX;
                }

                ok = show_epic_blend_window(src + (rt_uint32_t)ty * (rt_uint32_t)src_stride +
                                            (rt_uint32_t)tx * 2U,
                                            src_stride, src_total_width,
                                            tw, th, dx + tx, dy + ty, tw, th,
                                            SHOW_EPIC_SCALE_NONE, SHOW_EPIC_SCALE_NONE,
                                            SHOW_EPIC_TILE_WAIT_MS);
            }
        }
    }
    else
    {
        ok = show_epic_blend_window(src, src_stride, src_total_width,
                                    src_w, src_h, dx, dy, dst_w, dst_h,
                                    scale_x, scale_y, SHOW_EPIC_SCALED_WAIT_MS);
    }

    return show_epic_report(ok, dy, dst_h);
}
#else
static rt_bool_t show_epic_draw(const rt_uint8_t *src, rt_int32_t src_stride,
                                rt_int32_t src_total_width,
                                rt_int32_t dx, rt_int32_t dy,
                                rt_int32_t src_w, rt_int32_t src_h,
                                rt_int32_t dst_w, rt_int32_t dst_h,
                                rt_uint32_t scale_x, rt_uint32_t scale_y)
{
    (void)src;
    (void)src_stride;
    (void)src_total_width;
    (void)dx;
    (void)dy;
    (void)src_w;
    (void)src_h;
    (void)dst_w;
    (void)dst_h;
    (void)scale_x;
    (void)scale_y;
    return RT_FALSE;
}
#endif /* SHOW_EPIC_ENABLE */

/* The fit/scale path only exists when EPIC can actually scale; without EPIC
 * nothing is displayed at all (see show_init()). */
#if SHOW_SCALE_TO_FIT && SHOW_EPIC_ENABLE
/** @brief Fit a source window into the panel, keeping the aspect ratio.
 *
 * @param[in]  sw, sh       Source window size
 * @param[out] p_dw, p_dh   Scaled size on the canvas (both even: YUV422 needs
 *                          an even width, and an even height keeps the top and
 *                          bottom border symmetric)
 * @param[out] p_scale_x, p_scale_y EPIC scale for this size: the value is
 *                          EPIC_INPUT_SCALE_NONE * source / destination, so
 *                          anything above 1:1 means scaling down
 */
static void show_fit_scale(rt_int32_t sw, rt_int32_t sh,
                           rt_int32_t *p_dw, rt_int32_t *p_dh,
                           rt_uint32_t *p_scale_x, rt_uint32_t *p_scale_y)
{
    rt_int32_t dw;
    rt_int32_t dh;

    /* Width-limited when sw/sh >= panel width/height, height-limited otherwise */
    if ((sw * LCD_VER_RES_MAX) >= (sh * LCD_HOR_RES_MAX))
    {
        dw = LCD_HOR_RES_MAX;
        dh = (sh * dw + sw / 2) / sw;
    }
    else
    {
        dh = LCD_VER_RES_MAX;
        dw = (sw * dh + sh / 2) / sh;
    }

    dw &= ~1;
    dh &= ~1;
    if (dw < 2)
    {
        dw = 2;
    }
    if (dh < 2)
    {
        dh = 2;
    }

    *p_dw = dw;
    *p_dh = dh;
    *p_scale_x = ((rt_uint32_t)SHOW_EPIC_SCALE_NONE * (rt_uint32_t)sw +
                  (rt_uint32_t)dw / 2U) / (rt_uint32_t)dw;
    *p_scale_y = ((rt_uint32_t)SHOW_EPIC_SCALE_NONE * (rt_uint32_t)sh +
                  (rt_uint32_t)dh / 2U) / (rt_uint32_t)dh;
}
#endif /* SHOW_SCALE_TO_FIT && SHOW_EPIC_ENABLE */

/** @brief Render one frame onto the canvas with EPIC, centered.
 *
 *  The capture side always delivers the full frame (AHD 1280x720, stride 2560);
 *  this function only chooses the visible window:
 *    source smaller than the panel -> white border around it (CVBS), 1:1;
 *    source larger than the panel  -> scaled down to fit
 *                                     (SHOW_SCALE_TO_FIT 1, default) or center
 *                                     cropped 1:1 (SHOW_SCALE_TO_FIT 0).
 *
 * @return RT_EOK when EPIC rendered the frame; -RT_EINVAL for a bad frame;
 *         -RT_EEMPTY when the frame does not contain a full line yet (nothing
 *         is rendered and the previous picture stays); -RT_EIO when EPIC is
 *         unavailable or failed (previous picture stays).
 */
static rt_err_t show_blit(const struct bt656_frame *frame)
{
    rt_int32_t sw = frame->width;
    rt_int32_t sh = frame->height;
    const rt_uint8_t *src = frame->data;
    rt_int32_t stride = frame->stride;
    rt_int32_t src_pitch_px;
    rt_int32_t src_bytes = (rt_int32_t)frame->bytes;
    rt_int32_t x0, y0;

    if ((sw <= 0) || (sh <= 0) || (frame->stride < sw * 2) ||
            (frame->data == RT_NULL) || ((frame->stride & 1) != 0))
    {
        return -RT_EINVAL;
    }

    /* Packed YUV input: the DCMI strips SAV/EAV and delivers UYVY for both
     * interlaced and progressive input, so the buffer is read as-is. */
    /* Safety net: never read more lines than the bytes actually received */
    if ((stride > 0) && (src_bytes > 0))
    {
        rt_int32_t avail = src_bytes / stride;

        if (avail <= 0)
        {
            /* Nothing complete enough to render: keep the previous picture */
            return -RT_EEMPTY;
        }
        sh = (sh > avail) ? avail : sh;
    }

    /*
     * The decoder/DCMI output is packed: the SAV/EAV codes are stripped by the
     * FSM and the capture is cropped to the active area, so a frame is exactly
     * stride * height with no per-line offset. There is deliberately no layout
     * detection here any more: a 0xFF 00 00 pattern inside a saturated picture
     * used to be mistaken for a timing code and shifted the whole image.
     */
    src_pitch_px = stride / 2;

#if SHOW_SCALE_TO_FIT && SHOW_EPIC_ENABLE
    /*
     * AHD 720p is larger than the 1024x600 panel: scale the whole frame down to
     * fit so that nothing of the picture is lost (1280x720 -> 1024x576, which
     * leaves 12 white rows above and below). Only the display window is scaled;
     * the frame in memory keeps its full size.
     */
    if ((sw > LCD_HOR_RES_MAX) || (sh > LCD_VER_RES_MAX))
    {
        rt_int32_t dw;
        rt_int32_t dh;
        rt_uint32_t scale_x;
        rt_uint32_t scale_y;

        /*
         * Fit the nominal frame, not the (possibly truncated) line count from
         * the completeness safety net: a partial frame then simply shows fewer
         * rows at the same scale instead of being stretched vertically.
         */
        show_fit_scale(sw, frame->height, &dw, &dh, &scale_x, &scale_y);

        x0 = (LCD_HOR_RES_MAX - dw) / 2;
        y0 = (LCD_VER_RES_MAX - dh) / 2;
        x0 &= ~1;   /* Start on an even pixel for YUV422 */

        if (!show_epic_draw(src, stride, src_pitch_px, x0, y0, sw, sh,
                            dw, dh, scale_x, scale_y))
        {
            return -RT_EIO;
        }

        return RT_EOK;
    }
#else
    /*
     * Center-crop when the source is larger than the panel (AHD 720p on a
     * 1024x600 screen). Cropping here only moves the EPIC source window; the
     * frame in memory keeps its full size.
     */
    if (sw > LCD_HOR_RES_MAX)
    {
        rt_int32_t xoff = (sw - LCD_HOR_RES_MAX) / 2;

        xoff &= ~1;     /* Start on an even pixel for YUV422 */
        src += xoff * 2;
        sw = (sw - xoff > LCD_HOR_RES_MAX) ? LCD_HOR_RES_MAX : (sw - xoff);
    }
    if (sh > LCD_VER_RES_MAX)
    {
        rt_int32_t yoff = (sh - LCD_VER_RES_MAX) / 2;

        src += yoff * stride;
        sh = (sh - yoff > LCD_VER_RES_MAX) ? LCD_VER_RES_MAX : (sh - yoff);
    }
#endif /* SHOW_SCALE_TO_FIT && SHOW_EPIC_ENABLE */

    x0 = (LCD_HOR_RES_MAX - sw) / 2;
    y0 = (LCD_VER_RES_MAX - sh) / 2;
    x0 &= ~1;   /* Start on an even pixel for YUV422 */

    /* EPIC hardware color conversion, 1:1: source total_width != visible width
     * is the crop, no scaling is configured */
    if (!show_epic_draw(src, stride, src_pitch_px, x0, y0, sw, sh, sw, sh,
                        SHOW_EPIC_SCALE_NONE, SHOW_EPIC_SCALE_NONE))
    {
        return -RT_EIO;
    }

    return RT_EOK;
}

/** @brief Fill one canvas with a byte value and clean the D-cache.
 *
 * @param[in] canvas Canvas to fill; RT_NULL is ignored.
 * @param[in] value  RGB565 byte value (0xFF is white).
 */
static void show_canvas_fill(rt_uint8_t *canvas, rt_uint8_t value)
{
    if (canvas == RT_NULL)
    {
        return;
    }

    memset(canvas, value, FB_BYTES);
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    SCB_CleanDCache_by_Addr((uint32_t *)canvas, (int32_t)FB_BYTES);
#endif
    __DSB();
}

static int show_wait_lcd_ready(void)
{
    struct rt_device_graphic_info info;
    int i;

    for (i = 0; i < 60; i++)    /* Up to 3 s */
    {
        memset(&info, 0, sizeof(info));
        if ((rt_device_control(show_lcd, RTGRAPHIC_CTRL_GET_INFO, &info) == RT_EOK) &&
                (info.width > 0) && (info.bits_per_pixel > 0))
        {
            LOG_I("lcd ready: %dx%d %dbpp", info.width, info.height, info.bits_per_pixel);
            return RT_EOK;
        }
        rt_thread_mdelay(50);
    }

    LOG_E("lcd not ready in 3s");
    return -RT_ETIMEOUT;
}

static int show_init(void)
{
    rt_err_t err;
    rt_uint16_t fmt = RTGRAPHIC_PIXEL_FORMAT_RGB565;

#if !SHOW_EPIC_ENABLE
    /* The display has no CPU conversion any more, so a build without the EPIC
     * driver cannot show video at all: fail loudly instead of showing black */
    LOG_E("EPIC not enabled (BSP_USING_EPIC / DRV_EPIC_NEW_API), display unavailable");
    return -RT_ENOSYS;
#endif

    /*
     * Initialize the semaphore/mutex only once: show_init() may be called
     * repeatedly while the LCD is not ready yet, and re-initializing a kernel
     * object corrupts it -> hardfault.
     */
    if (!show_lock_inited)
    {
        rt_mutex_init(&show_lock, "ark_show", RT_IPC_FLAG_PRIO);
        show_lock_inited = RT_TRUE;
    }
    if (!show_sem_inited)
    {
        err = rt_sem_init(&show_done, "ark_show", 0, RT_IPC_FLAG_FIFO);
        if (err != RT_EOK)
        {
            return err;
        }
        show_sem_inited = RT_TRUE;
    }

    show_lcd = rt_device_find("lcd");
    if (show_lcd == RT_NULL)
    {
        LOG_E("can't find lcd device");
        return -RT_EIO;
    }

    if (rt_device_open(show_lcd, RT_DEVICE_OFLAG_RDWR) != RT_EOK)
    {
        LOG_W("lcd open busy, continue");
    }
    rt_device_set_tx_complete(show_lcd, show_lcd_tx_done);

    err = show_wait_lcd_ready();
    if (err != RT_EOK)
    {
        return err;
    }

    /* Tell drv_lcd that RGB565 is sent in -- it calls HAL_LCDC_LayerSetFormat()
     * internally */
    rt_device_control(show_lcd, RTGRAPHIC_CTRL_SET_BUF_FORMAT, &fmt);

    show_inited = RT_TRUE;
    LOG_I("ready: lcd %dx%d", LCD_HOR_RES_MAX, LCD_VER_RES_MAX);
    return RT_EOK;
}

/** @brief Make the LCDC scan `canvas` (full screen) and wait for the switch.
 *
 * @details `draw_rect` is synchronous on this LCD; the async fallback waits on
 *          the TX-complete semaphore. Used both for the first attach and for
 *          each double-buffer swap.
 *
 * @return RT_EOK when the LCDC accepted the canvas.
 */
static int show_lcd_send(const rt_uint8_t *canvas, rt_int32_t timeout_ms)
{
    const struct rt_device_graphic_ops *ops;

    if ((show_lcd == RT_NULL) || (canvas == RT_NULL))
    {
        return -RT_EINVAL;
    }

    ops = rt_graphix_ops(show_lcd);
    if ((ops == RT_NULL) || (ops->set_window == RT_NULL) ||
            ((ops->draw_rect == RT_NULL) && (ops->draw_rect_async == RT_NULL)))
    {
        LOG_E("lcd graphic ops not supported");
        return -RT_ENOSYS;
    }

    while (rt_sem_take(&show_done, 0) == RT_EOK)
    {
    }

    ops->set_window(0, 0, LCD_HOR_RES_MAX - 1, LCD_VER_RES_MAX - 1);

    if (ops->draw_rect != RT_NULL)
    {
        ops->draw_rect((const char *)canvas,
                       0, 0, LCD_HOR_RES_MAX - 1, LCD_VER_RES_MAX - 1);
    }
    else
    {
        ops->draw_rect_async((const char *)canvas,
                             0, 0, LCD_HOR_RES_MAX - 1, LCD_VER_RES_MAX - 1);
        if (rt_sem_take(&show_done, rt_tick_from_millisecond(timeout_ms)) != RT_EOK)
        {
            LOG_W("lcd switch tx timeout");
            return -RT_ETIMEOUT;
        }
    }

<<<<<<< PATCH SET (cb46fa feat(example/rt_device/bt656): add LVGL preview mode for UI )
<<<<<<< HEAD   (0cd56a fix(board/eh-lb520): use project level ptab for 1MB SiP NOR)
    show_dirty_y0 = -1;
    show_dirty_y1 = -1;
    show_flushed_y0 = -1;
    show_flushed_y1 = -1;
=======
>>>>>>> BASE      (8d7bbc feat(example/rt_device/bt656): add AHD 720P support with sca)
    show_attached = RT_TRUE;
    LOG_I("lcd attached: panel now scans show_fb continuously");
=======
>>>>>>> CHANGE (350f5c feat(example/rt_device/bt656): add LVGL preview mode for UI )
    return RT_EOK;
}

<<<<<<< PATCH SET (cb46fa feat(example/rt_device/bt656): add LVGL preview mode for UI )
<<<<<<< HEAD   (0cd56a fix(board/eh-lb520): use project level ptab for 1MB SiP NOR)
=======
/** @brief Point the LCDC continuous scan start at the front canvas.
 *
 * This is a RAMLESS DPI panel: the HAL uses the PTC state machine to move the
 * full-screen data from PSRAM into the SRAM line buffer block by block and
 * keeps scanning once it is set up. The front canvas is attached once per
 * display init; with a second canvas, later frames use show_swap_target() to
 * switch the base, otherwise they update the same canvas in place.
 *
 * The caller must already hold show_lock.
 */
static int show_attach_locked(void)
{
    rt_uint32_t second_size = 0U;
    rt_uint8_t *second;

    if (show_attached)
    {
        return RT_EOK;
    }

    /*
     * Use LVGL's canvas as the native preview's back buffer when it is not in
     * use (camera stream and camera_lvgl are mutually exclusive). No third
     * 1.2 MB canvas is allocated; without LVGL the preview stays single-buffered.
     */
    second = camera_lvgl_canvas(&second_size);
    if ((second == show_fb) || (second == RT_NULL) || (second_size < FB_BYTES))
    {
        second = RT_NULL;
    }

    show_second = second;
    show_front = show_fb;
    show_back = (second != RT_NULL) ? second : show_fb;
    show_target = show_front;

    /* White background: RGB565 0xFFFF, memset 0xFF byte-wise. Fill the front
     * first, switch the LCDC to it, then initialize the back canvas. Writing
     * the back before the switch could flash white on the canvas that is still
     * being scanned. */
    show_canvas_fill(show_front, 0xFFU);

    if (show_lcd_send(show_front, 1000) != RT_EOK)
    {
        LOG_W("lcd attach: tx timeout");
        return -RT_ETIMEOUT;
    }

    if (show_back != show_front)
    {
        show_canvas_fill(show_back, 0xFFU);
    }

    show_attached = RT_TRUE;
    LOG_I("lcd attached: panel scans %p, back %p", (void *)show_front,
          (void *)show_back);
    return RT_EOK;
}

/** @brief Give the completed back canvas to the LCDC and swap the roles.
 *
 * @details Must be called after show_epic_draw() returned RT_EOK (EPIC complete).
 */
static void show_swap_target(void)
{
    if ((show_target == RT_NULL) || (show_target == show_front))
    {
        return;
    }

    if (show_lcd_send(show_target, 1000) != RT_EOK)
    {
        LOG_W("lcd swap: tx timeout");
        return;
    }

    show_front = show_target;
    show_back = (show_front == show_fb) ?
                ((show_second != RT_NULL) ? show_second : show_fb) : show_fb;
}

/** @brief Render one frame with EPIC. The previous picture stays on screen when
 *         EPIC is not available or fails; there is no CPU fallback.
 *
 * @return RT_EOK, -RT_EINVAL for a bad frame, or -RT_EIO when EPIC failed.
 */
>>>>>>> CHANGE (350f5c feat(example/rt_device/bt656): add LVGL preview mode for UI )
=======
/** @brief Render one frame with EPIC. The previous picture stays on screen when
 *         EPIC is not available or fails; there is no CPU fallback.
 *
 * @return RT_EOK, -RT_EINVAL for a bad frame, or -RT_EIO when EPIC failed.
 */
>>>>>>> BASE      (8d7bbc feat(example/rt_device/bt656): add AHD 720P support with sca)
static int show_render(const struct bt656_frame *frame)
{
    return show_blit(frame);
}

/** @brief Capture and show one frame (snapshot).
 * bt656_init() + bt656_start() must already have been called.
 */
int camera_show_once(rt_int32_t timeout_ms)
{
    struct bt656_frame frame;
    int ret;

    /* camera_lvgl borrows show_fb as its second draw buffer: a snapshot here
     * would overwrite the LVGL back canvas and corrupt the preview. */
    if (camera_lvgl_running())
    {
        LOG_W("camera_lvgl is running, stop it first");
        return -RT_EBUSY;
    }

    if (!show_inited)
    {
        ret = show_init();
        if (ret != RT_EOK)
        {
            return ret;
        }
    }

    /* show and preview are mutually exclusive: the same show_fb / LCD message
     * queue cannot be used concurrently */
    show_lock_take();

    ret = show_attach_locked();
    if (ret == RT_EOK)
    {
        /* A snapshot is a single frame on the front canvas (no swap). */
        show_target = show_front;

        ret = bt656_get(&frame, (timeout_ms > 0) ? timeout_ms : 1000);
        if (ret == RT_EOK)
        {
            LOG_D("show %dx%d stride=%d bytes=%u",
                  frame.width, frame.height, frame.stride,
                  (unsigned int)frame.bytes);
            ret = show_render(&frame);
        }
        bt656_release(&frame);
    }

    show_lock_release();
    return ret;
}

/* -------------------------------------------------------------------------- */
/* Continuous preview: one thread doing get -> display -> release */
/* -------------------------------------------------------------------------- */

/** @brief Convert a tick delta to milliseconds */
#define PREVIEW_TICKS_TO_MS(ticks)  \
    ((rt_uint32_t)(((rt_uint64_t)(ticks) * 1000U) / RT_TICK_PER_SECOND))

/** @brief Single capture timeout */
#define PREVIEW_WAIT_MS     500
/** @brief Period for printing fps while running */
#define PREVIEW_STAT_MS     2000
/** @brief This many consecutive failures is treated as "no signal"; a hint is
 *         printed but the loop keeps running */
#define PREVIEW_FAIL_LOG    50

static volatile rt_bool_t preview_run = RT_FALSE;
static rt_thread_t preview_thread = RT_NULL;

static camera_preview_mode_t preview_mode = BT656_PREVIEW_FRAME;
static rt_int32_t preview_interval;

static volatile rt_uint32_t preview_ok;
static volatile rt_uint32_t preview_fail;
static volatile rt_uint32_t preview_ms_sum;
static volatile rt_uint32_t preview_ms_max;

/** @brief Capture thread: take a frame -> render (show_render returns after EPIC
 *         completed) -> return it.
 *
 * On CVBS the driver does not hand this buffer back to the DMA before it is
 * returned. On AHD the two-slot circular DMA may overwrite it while it is being
 * read (a torn frame is accepted, and the driver ignores the stale token on
 * release), so the render must not hold the frame longer than necessary.
 * When display is slower than capture the driver simply drops new frames
 * (counted in dropped), so there is no backlog in memory.
 */
static void preview_entry(void *parameter)
{
    rt_tick_t t_start = rt_tick_get();
    rt_tick_t t_stat = t_start;
    rt_uint32_t fail_run = 0U;

    (void)parameter;

    while (preview_run)
    {
        struct bt656_frame frame;
        rt_tick_t t0 = rt_tick_get();
        rt_uint32_t dt;
        int ret;

        ret = bt656_get(&frame, PREVIEW_WAIT_MS);
        if (ret == RT_EOK)
        {
            show_lock_take();
<<<<<<< PATCH SET (cb46fa feat(example/rt_device/bt656): add LVGL preview mode for UI )
<<<<<<< HEAD   (0cd56a fix(board/eh-lb520): use project level ptab for 1MB SiP NOR)
            (void)show_render(&frame);
=======
            /* Compose the whole frame into the back canvas; only after EPIC
             * completed do we switch the LCDC to it. */
            show_target = show_back;
            ret = show_render(&frame);
            if (ret == RT_EOK)
            {
                show_swap_target();
            }
            show_target = show_front;
>>>>>>> CHANGE (350f5c feat(example/rt_device/bt656): add LVGL preview mode for UI )
=======
            ret = show_render(&frame);
>>>>>>> BASE      (8d7bbc feat(example/rt_device/bt656): add AHD 720P support with sca)
            show_lock_release();

            bt656_release(&frame);
        }

        if (ret == RT_EOK)
        {
            dt = PREVIEW_TICKS_TO_MS(rt_tick_get() - t0);
            preview_ok++;
            preview_ms_sum += dt;
            if (dt > preview_ms_max)
            {
                preview_ms_max = dt;
            }
            fail_run = 0U;

            if (preview_interval > 0)
            {
                /* Sleep in slices so a long interval still reacts quickly to
                 * `camera stop` */
                rt_int32_t wait = preview_interval;

                while ((wait > 0) && preview_run)
                {
                    rt_int32_t slice = (wait > 20) ? 20 : wait;

                    rt_thread_mdelay(slice);
                    wait -= slice;
                }
            }
        }
        else if (ret == -RT_EEMPTY)
        {
            /* Frame not complete enough to render yet: not a failure, just
             * wait for the next one */
            rt_thread_mdelay(2);
        }
        else
        {
            preview_fail++;
            /*
             * Failures must yield the CPU: back off longer as the failure run
             * grows. A failed render (EPIC) keeps the previous picture, so the
             * loop simply tries the next frame.
             */
            if (++fail_run == PREVIEW_FAIL_LOG)
            {
                rt_kprintf("[camera] %u frames failed (ret=%d), check signal/EPIC\n",
                           (unsigned int)fail_run, ret);
            }
            rt_thread_mdelay((fail_run >= PREVIEW_FAIL_LOG) ? 50 : 5);
        }

        if ((rt_tick_get() - t_stat) >= rt_tick_from_millisecond(PREVIEW_STAT_MS))
        {
            rt_int32_t ms = (rt_int32_t)PREVIEW_TICKS_TO_MS(rt_tick_get() - t_start);
            rt_uint32_t ok = preview_ok;

            if (ms <= 0)
            {
                ms = 1;
            }
#if defined(USING_CPU_USAGE_PROFILER)
            rt_kprintf("[camera] %.1f fps, %u ms/frame, fail=%u, cpu %.1f%%\n",
                       (double)ok * 1000.0 / (double)ms,
                       (unsigned int)((ok > 0U) ? (preview_ms_sum / ok) : 0U),
                       (unsigned int)preview_fail,
                       (double)cpu_get_usage());
#else
            rt_kprintf("[camera] %.1f fps, %u ms/frame, fail=%u\n",
                       (double)ok * 1000.0 / (double)ms,
                       (unsigned int)((ok > 0U) ? (preview_ms_sum / ok) : 0U),
                       (unsigned int)preview_fail);
#endif
            t_stat = rt_tick_get();
        }
    }

    {
        rt_int32_t ms = (rt_int32_t)PREVIEW_TICKS_TO_MS(rt_tick_get() - t_start);
        rt_uint32_t ok = preview_ok;

        if (ms <= 0)
        {
            ms = 1;
        }
        rt_kprintf("[camera] stopped: %d ms, ok=%u fail=%u, %.1f fps, %u ms/frame\n",
                   (int)ms, (unsigned int)ok, (unsigned int)preview_fail,
                   (double)ok * 1000.0 / (double)ms,
                   (unsigned int)((ok > 0U) ? (preview_ms_sum / ok) : 0U));
    }

    /* Safety net: if the thread exits without camera_preview_stop(), do not
     * leave the DCMI running */
    (void)bt656_stop();

    preview_thread = RT_NULL;
    /* Return directly: the thread entry's LR is rt_thread_exit, so the kernel
     * reclaims the thread normally */
}

<<<<<<< PATCH SET (cb46fa feat(example/rt_device/bt656): add LVGL preview mode for UI )
<<<<<<< HEAD   (0cd56a fix(board/eh-lb520): use project level ptab for 1MB SiP NOR)
=======
/** @brief Bring the LCD path up before capture starts (see bt656_show.h). */
int camera_display_init(void)
{
    int ret;

    if (!show_inited)
    {
        ret = show_init();
        if (ret != RT_EOK)
        {
            return ret;
        }
    }

    show_lock_take();
    /* The LCDC may currently scan camera_lvgl's buffer or another canvas:
     * always point it back at show_fb when a preview starts. show_attach_locked()
     * also clears both canvases. */
    show_attached = RT_FALSE;
    ret = show_attach_locked();
    show_lock_release();

    return ret;
}

>>>>>>> CHANGE (350f5c feat(example/rt_device/bt656): add LVGL preview mode for UI )
=======
/** @brief Bring the LCD path up before capture starts (see bt656_show.h). */
int camera_display_init(void)
{
    int ret;

    if (!show_inited)
    {
        ret = show_init();
        if (ret != RT_EOK)
        {
            return ret;
        }
    }

    show_lock_take();
    ret = show_attach_locked();
    if (ret == RT_EOK)
    {
        show_canvas_white();
    }
    show_lock_release();

    return ret;
}

>>>>>>> BASE      (8d7bbc feat(example/rt_device/bt656): add AHD 720P support with sca)
static int camera_preview_start_internal(camera_preview_mode_t mode,
        rt_int32_t interval_ms)
{
    const struct bt656_format *info;
    int ret;

    if (preview_run || (preview_thread != RT_NULL))
    {
        return -RT_EBUSY;
    }
    if (camera_lvgl_running())
    {
        rt_kprintf("[camera] camera_lvgl is running, 'camera_lvgl stop' first\n");
        return -RT_EBUSY;
    }
    if (interval_ms < 0)
    {
        interval_ms = 0;
    }

    /*
     * Bring the display up BEFORE the capture starts: the LCD attach takes a
     * moment, and if the DCMI/DMA is already running with nobody reading the
     * frame it overflows and the first bytes of the ring are lost, which shows
     * up as a fixed horizontal offset.
     */
    ret = camera_display_init();
    if (ret != RT_EOK)
    {
        return ret;
    }

    /* Snapshot, frame and stream all use the same stream capture path */
    ret = bt656_init();
    if (ret != RT_EOK)
    {
        rt_kprintf("[camera] capture init failed: %d\n", ret);
        return ret;
    }

    info = bt656_get_format();
    if (info == RT_NULL)
    {
        return -RT_EINVAL;
    }

    ret = bt656_start();
    if (ret != RT_EOK)
    {
        rt_kprintf("[camera] capture start failed: %d\n", ret);
        return ret;
    }

    preview_ok = 0U;
    preview_fail = 0U;
    preview_ms_sum = 0U;
    preview_ms_max = 0U;
    preview_mode = mode;
    preview_interval = interval_ms;
    preview_run = RT_TRUE;

    preview_thread = rt_thread_create("ark_prev", preview_entry,
                                      RT_NULL, 4096, 21, 10);
    if (preview_thread == RT_NULL)
    {
        preview_run = RT_FALSE;
        (void)bt656_stop();
        return -RT_ENOMEM;
    }
    rt_thread_startup(preview_thread);

    rt_kprintf("[camera] %s started: %s, interval %d ms\n",
               (mode == BT656_PREVIEW_STREAM) ? "stream" : "frame",
               info->name, (int)interval_ms);
    return RT_EOK;
}

int camera_preview_start(camera_preview_mode_t mode, rt_int32_t interval_ms)
{
    return camera_preview_start_internal(mode, interval_ms);
}

int camera_preview_stop(void)
{
    int i;

    if (!preview_run && (preview_thread == RT_NULL))
    {
        return RT_EOK;
    }

    preview_run = RT_FALSE;

    /* The capture thread waits at most 500 ms in get(); 3 s is plenty */
    for (i = 0; (i < 60) && (preview_thread != RT_NULL); i++)
    {
        rt_thread_mdelay(50);
    }
    if (preview_thread != RT_NULL)
    {
        rt_kprintf("[camera] thread did not exit in 3s\n");
        return -RT_ETIMEOUT;
    }

    (void)bt656_stop();
    return RT_EOK;
}

rt_bool_t camera_preview_running(void)
{
    return (preview_run || (preview_thread != RT_NULL)) ? RT_TRUE : RT_FALSE;
}

camera_preview_mode_t camera_preview_mode(void)
{
    return preview_mode;
}

void camera_preview_stats(rt_uint32_t *frames, rt_uint32_t *fails)
{
    if (frames != RT_NULL)
    {
        *frames = preview_ok;
    }
    if (fails != RT_NULL)
    {
        *fails = preview_fail;
    }
}
