/**
 * @file bt656_lvgl.c
 * @brief BT656 + LVGL image widget preview example.
 *
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/** @brief BT656 + LVGL image widget example (optional build).
 *
 * In the project directory run `sdk.py menuconfig --board=<board>` and enable
 * the top-level option `BT656 + LVGL preview demo` (BT656_DEMO_USING_LVGL in
 * Kconfig.proj). The middleware/lvgl options CONFIG_PKG_USING_LITTLEVGL2RTT=y,
 * CONFIG_LVGL_V8=y, CONFIG_RT_USING_MEMHEAP=y and the Montserrat fonts used by
 * the default theme are required as well.
 *
 * Principle:
 *   The LVGL v8 image widget supports LV_IMG_CF_YUV422_PACKED_UYVY/YUYV, and
 *   the SDK's LVGL GPU driver hands it to the EPIC hardware compositor, so
 *   neither CPU color conversion nor a separate capture-to-RGB pass is needed.
 *   The DCMI delivers UYVY for both CVBS fields and AHD full frames, so the
 *   buffer is handed to LVGL as-is.
 *
 * Scaling:
 *   A frame larger than the display is scaled by the LVGL image zoom, which
 *   the SDK GPU driver maps to the EPIC transform unit. AHD 1280x720 is fitted
 *   to 1020x574 and centered (black bars above and below); a frame that already
 *   fits is shown 1:1 and centered.
 *
 * Canvas:
 *   The example reuses the native preview's full-screen RGB565 canvas
 *   (camera_show_canvas(), `show_fb`) as LVGL's second draw buffer instead of
 *   enabling LV_FB_TWO_*, which would allocate another 1.2 MB. The two paths
 *   are mutually exclusive. With two buffers LVGL draws the next frame into
 *   the back canvas while the panel scans the front one; cam_lcd_flush()
 *   switches the LCDC layer to the completed canvas.
 *
 * Frame ownership:
 *   The lv_timer takes one frame non-blocking every 16 ms, updates
 *   lv_img_dsc_t and then returns the "previous frame" to the driver. The
 *   previous frame has already gone through at least one LVGL refresh (EPIC
 *   completed), so it can be reclaimed safely; the current frame is returned on
 *   the next update.
 *
 * Note:
 *   This example creates its own LVGL host thread and calls
 *   littlevgl2rtt_init("lcd"); if the project already has an LVGL thread, move
 *   the cam_timer / dsc update part there instead of initializing twice.
 *   Do not run it together with `camera stream` (both own the LCD path).
 */

#include "rtconfig.h"
#include <rtthread.h>

#if defined(BT656_DEMO_USING_LVGL)

#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>
#include <string.h>

#include "lvgl.h"
#include "littlevgl2rtt.h"
#include "lv_ex_data.h"

#include "bt656.h"
#include "bt656_show.h"
#include "cpu_usage_profiler.h"

/* Implemented by middleware/lvgl/lv_drivers/lv_lcd.c; there is no public
 * header for it in this SDK. It initializes an lv_disp_draw_buf_t with the
 * SDK-specific width/height/cf fields, which lv_disp_draw_buf_init() leaves
 * zero. */
extern void lv_disp_buf_init3(lv_disp_draw_buf_t *disp_buf, void *buf1,
                              void *buf2, uint16_t width, uint16_t height,
                              uint8_t cf);

/* Implemented by lv_lcd.c: returns the static LVGL frame buffer (buf1_1) even
 * before littlevgl2rtt_init(); used as camera stream's back canvas. */
extern void *get_display_frame_buf(uint32_t *size);

#define DBG_TAG "bt656.lvgl"
#define DBG_LVL DBG_INFO
#include <rtdbg.h>

#if (LVGL_VERSION_MAJOR != 8)
    #error "bt656_lvgl demo requires LVGL v8"
#endif

/** @brief Image widget refresh period (ms) */
#define CAM_POLL_MS     16

static lv_obj_t *cam_img = RT_NULL;
static lv_img_dsc_t cam_dsc;
static struct bt656_frame cam_held;
static rt_bool_t cam_held_valid = RT_FALSE;
static lv_timer_t *cam_timer = RT_NULL;

/** FPS label and its 1 s measurement window */
static lv_obj_t *fps_label = RT_NULL;
static rt_uint32_t fps_frames;
static rt_uint32_t fps_last_tick;

/** Cumulative preview statistics, printed every CAM_STAT_MS like the native
 *  `camera stream` path: "[camera] 24.8 fps, 40 ms/frame, fail=0, cpu 3.7%" */
#define CAM_STAT_MS     2000
static rt_uint32_t cam_ok;
static rt_uint32_t cam_fail;
static rt_tick_t cam_start_tick;
static rt_tick_t cam_stat_tick;

/** @brief LCDC canvas state.
 *
 * `cam_double_buf` is set when `show_fb` could be used as LVGL's second draw
 * buffer. In that mode every completed frame is handed to the LCDC (the PTC
 * must switch its layer base); otherwise the old single-canvas "attach once,
 * then only ack" model is kept.
 */
static rt_bool_t cam_double_buf = RT_FALSE;
static rt_bool_t cam_lcd_sent = RT_FALSE;
static lv_disp_draw_buf_t cam_disp_buf;
static struct rt_semaphore cam_lcd_sem;
static rt_bool_t cam_lcd_sem_inited = RT_FALSE;
/** The active screen persists across camera_lvgl start/stop; add its COVER
 *  callback only once. */
static rt_bool_t cam_scr_cover_added = RT_FALSE;

static rt_err_t cam_lcd_tx_done(rt_device_t dev, void *buffer)
{
    (void)dev;
    (void)buffer;
    rt_sem_release(&cam_lcd_sem);
    return RT_EOK;
}

/** @brief Clean the CPU-written canvas and make the LCDC scan `color_p`.
 *
 * @details Safe to call for both the single-buffer and the double-buffer
 *          model. The full-screen canvas is cacheable and the FPS label is
 *          drawn by the CPU, so the cache must be cleaned here even though the
 *          EPIC driver already cleaned the image area.
 *
 * @return RT_TRUE when the LCDC accepted the frame.
 */
static rt_bool_t cam_lcd_send(const lv_disp_drv_t *drv, lv_color_t *color_p)
{
    rt_device_t lcd = rt_device_find("lcd");
    const struct rt_device_graphic_ops *ops;
    rt_int32_t w = drv->hor_res;
    rt_int32_t h = drv->ver_res;

    if ((color_p == RT_NULL) || (w <= 0) || (h <= 0))
    {
        return RT_FALSE;
    }

    if (lcd == RT_NULL)
    {
        LOG_E("can't find lcd device");
        return RT_FALSE;
    }

    ops = rt_graphix_ops(lcd);
    if ((ops == RT_NULL) || (ops->set_window == RT_NULL))
    {
        LOG_E("lcd graphic ops not supported");
        return RT_FALSE;
    }

#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    SCB_CleanDCache_by_Addr((uint32_t *)color_p, (int32_t)(w * h * 2));
#endif
    __DSB();

    ops->set_window(0, 0, w - 1, h - 1);

    if (ops->draw_rect != RT_NULL)
    {
        ops->draw_rect((const char *)color_p, 0, 0, w - 1, h - 1);
    }
    else if (ops->draw_rect_async != RT_NULL)
    {
        if (!cam_lcd_sem_inited)
        {
            if (rt_sem_init(&cam_lcd_sem, "lvattach", 0, RT_IPC_FLAG_FIFO) != RT_EOK)
            {
                return RT_FALSE;
            }
            cam_lcd_sem_inited = RT_TRUE;
        }
        while (rt_sem_take(&cam_lcd_sem, 0) == RT_EOK)
        {
        }
        rt_device_set_tx_complete(lcd, cam_lcd_tx_done);
        ops->draw_rect_async((const char *)color_p, 0, 0, w - 1, h - 1);
        if (rt_sem_take(&cam_lcd_sem, rt_tick_from_millisecond(1000)) != RT_EOK)
        {
            LOG_W("lcd switch tx timeout");
            return RT_FALSE;
        }
    }
    else
    {
        LOG_E("lcd has no draw_rect op");
        return RT_FALSE;
    }

    if (!cam_lcd_sent)
    {
        cam_lcd_sent = RT_TRUE;
        LOG_I("lcd canvas %p attached (%dx%d), double buffer %d",
              (void *)color_p, (int)w, (int)h, (int)cam_double_buf);
    }

    return RT_TRUE;
}

/** @brief Replacement for lv_lcd's flush_cb.
 *
 * @details Single-buffer mode attaches the panel to the first full-screen
 *          frame and then only acks. Double-buffer mode gives the completed
 *          back canvas to the LCDC on every frame: LVGL has already waited for
 *          EPIC in draw_buf_flush() before calling this, so the canvas is
 *          complete; the next refresh draws into the other buffer.
 *
 * @note The per-frame switch uses the LCD draw_rect/draw_rect_async path. On
 *       this RAMLESS DPI panel that restarts the PTC state machine, so switch
 *       tearing/black edges are possible (see
 *       docs/bt656_display_pipeline_tearing.md §2.4/§12.3). If that shows up,
 *       the switch must move to a VBI/line-done hook instead of the flush.
 */
static void cam_lcd_flush(lv_disp_drv_t *drv, const lv_area_t *area,
                          lv_color_t *color_p)
{
    (void)area;

    if (cam_double_buf || !cam_lcd_sent)
    {
        (void)cam_lcd_send(drv, color_p);
    }

    lv_disp_flush_ready(drv);
}

/** @brief Use the native preview's canvas as LVGL's second draw buffer.
 *
 * @details Enabling LV_FB_TWO_* would allocate another 1.2 MB static buffer.
 *          The demo and the native preview are mutually exclusive, so
 *          `show_fb` (same 1024x600 RGB565 format) can serve as the back
 *          canvas instead. Must be called after littlevgl2rtt_init() and
 *          before the first refresh.
 */
static void cam_lcd_setup_draw_buf(lv_disp_t *disp)
{
    lv_disp_draw_buf_t *old = lv_disp_get_draw_buf(disp);
    rt_uint32_t fb2_size = 0U;
    rt_uint8_t *fb2 = camera_show_canvas(&fb2_size);
    rt_int32_t w = lv_disp_get_hor_res(disp);
    rt_int32_t h = lv_disp_get_ver_res(disp);
    rt_uint32_t bytes;

    cam_double_buf = RT_FALSE;

    if ((old == RT_NULL) || (old->buf1 == RT_NULL) || (w <= 0) || (h <= 0))
    {
        LOG_W("no valid draw buffer, keep single buffer");
        return;
    }

    if (old->size < ((uint32_t)w * (uint32_t)h))
    {
        lv_disp_buf_init3(&cam_disp_buf, old->buf1, RT_NULL, (uint16_t)w,
                          (uint16_t)h, (uint8_t)LV_IMG_CF_TRUE_COLOR);
        disp->driver->draw_buf = &cam_disp_buf;
        LOG_W("draw buffer is not full screen (%u px), keep single buffer",
              (unsigned int)old->size);
        return;
    }

    bytes = (rt_uint32_t)w * (rt_uint32_t)h * 2U;

    if ((fb2 == RT_NULL) || (fb2_size < bytes))
    {
        /* Make sure a previous start's double-buffer setup cannot leave the
         * display pointing at a canvas that cam_lcd_flush() no longer switches */
        lv_disp_buf_init3(&cam_disp_buf, old->buf1, RT_NULL, (uint16_t)w,
                          (uint16_t)h, (uint8_t)LV_IMG_CF_TRUE_COLOR);
        disp->driver->draw_buf = &cam_disp_buf;
        LOG_W("show_fb unavailable (%u < %u), keep single buffer",
              (unsigned int)fb2_size, (unsigned int)bytes);
        return;
    }

    lv_disp_buf_init3(&cam_disp_buf, old->buf1, fb2, (uint16_t)w, (uint16_t)h,
                      (uint8_t)LV_IMG_CF_TRUE_COLOR);
    disp->driver->draw_buf = &cam_disp_buf;
    cam_double_buf = RT_TRUE;

    /*
     * The back canvas may still contain the native preview's white picture.
     * LVGL's first refresh only fills buf1 (full_refresh=1), so clear buf2
     * here instead of waiting for the first image frame.
     */
    memset(fb2, 0, bytes);
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    SCB_CleanDCache_by_Addr((uint32_t *)fb2, (int32_t)bytes);
#endif
    __DSB();

    LOG_I("LVGL double buffer: front %p, back %p", old->buf1, (void *)fb2);
}

/** Source geometry the current zoom was computed for */
static rt_uint16_t cam_zoom_w;
static rt_uint16_t cam_zoom_h;

static volatile rt_bool_t lvgl_run = RT_FALSE;
static rt_thread_t lvgl_thread = RT_NULL;
/** Signals the shell command that the thread finished LCD/LVGL/capture setup */
static struct rt_semaphore cam_start_sem;
static rt_bool_t cam_start_sem_inited = RT_FALSE;
static volatile int cam_start_ret;

/** @brief Wait until the LCD driver has published its geometry.
 *
 * @details api_lcd_open() only posts LCD_MSG_OPEN to lcd_task and returns
 *          immediately. lv_lcd_init() calls rt_device_open() followed by
 *          RTGRAPHIC_CTRL_GET_INFO without waiting, so when the LCD was not
 *          opened before, it can read a zero geometry (and start drawing before
 *          drv_gpu_open()/lcd_hw_open() finished). Open the device once here
 *          and poll until the geometry is valid; the later
 *          littlevgl2rtt_init() open only increments the reference count.
 *
 * @return RT_EOK when the LCD is ready.
 */
static int camera_lcd_ready(void)
{
    rt_device_t lcd = rt_device_find("lcd");
    struct rt_device_graphic_info info;
    int i;

    if (lcd == RT_NULL)
    {
        LOG_E("can't find lcd device");
        return -RT_EIO;
    }

    (void)rt_device_open(lcd, RT_DEVICE_OFLAG_RDWR);

    for (i = 0; i < 60; i++)    /* Up to 3 s, same as the native preview */
    {
        memset(&info, 0, sizeof(info));
        if ((rt_device_control(lcd, RTGRAPHIC_CTRL_GET_INFO, &info) == RT_EOK) &&
                (info.width > 0U) && (info.bits_per_pixel > 0U))
        {
            LOG_I("lcd ready: %ux%u %ubpp", info.width, info.height,
                  info.bits_per_pixel);
            return RT_EOK;
        }
        rt_thread_mdelay(50);
    }

    LOG_E("lcd not ready in 3s");
    return -RT_ETIMEOUT;
}
/** LVGL itself is initialized only once: littlevgl2rtt_init() must not run
 *  again after a stop/start cycle */
static rt_bool_t s_lvgl_inited = RT_FALSE;

/** @brief Pick the LVGL color format and the first readable byte of a frame.
 *
 * @param[in]  f      Frame borrowed from bt656_get()
 * @param[out] cf     LVGL image color format
 * @param[out] data   First byte passed to LVGL
 * @param[out] offset Bytes skipped at the front of f->data
 *
 * @return RT_TRUE when the frame can be handed to LVGL.
 *
 * @details lv_img_dsc_t has no stride field, so only packed YUV422 with
 *          stride == 2 * width is supported. The DCMI delivers UYVY for both
 *          interlaced and progressive input, so no offset is needed.
 */
static rt_bool_t cam_frame_yuv(const struct bt656_frame *f, lv_img_cf_t *cf,
                               const rt_uint8_t **data, rt_uint32_t *offset)
{
    if ((f->data == RT_NULL) || (f->width == 0U) || (f->height == 0U) ||
            (f->stride != (rt_uint16_t)(f->width * 2U)))
    {
        return RT_FALSE;
    }

    *data = f->data;
    *offset = 0U;
    *cf = LV_IMG_CF_YUV422_PACKED_UYVY;

    return RT_TRUE;
}

/** @brief Scale factor (LVGL zoom, 256 = 1:1) that fits a frame on the display.
 *
 * @details Only shrinks: CVBS (720x240) keeps its 1:1 size, AHD (1280x720)
 *          becomes 1020x574 on the 1024x600 panel. Keeping the aspect ratio is
 *          enough; the widget is centered.
 */
static uint16_t cam_fit_zoom(uint16_t w, uint16_t h)
{
    rt_int32_t hor = lv_disp_get_hor_res(RT_NULL);
    rt_int32_t ver = lv_disp_get_ver_res(RT_NULL);
    uint32_t zoom = LV_IMG_ZOOM_NONE;

    if (hor <= 0)
    {
        hor = w;
    }
    if (ver <= 0)
    {
        ver = h;
    }

    if (w > hor)
    {
        zoom = (uint32_t)hor * LV_IMG_ZOOM_NONE / w;
    }
    if (h > ver)
    {
        uint32_t z = (uint32_t)ver * LV_IMG_ZOOM_NONE / h;

        if (z < zoom)
        {
            zoom = z;
        }
    }

    if (zoom < 1U)
    {
        zoom = 1U;
    }

    return (uint16_t)zoom;
}

/** @brief Tell LVGL an object covers the whole refresh area.
 *
 * @details With direct mode, `refr_area()` passes the **full screen** as
 *          `draw_ctx->buf_area`, so `lv_refr_get_top_obj()` asks whether an
 *          object covers the full screen, not just the dirty area. The AHD
 *          image (1025x578) does not cover the full 1024x600 screen. If no
 *          object claims COVER, LVGL first fills the dirty area with the
 *          display background (black) and only then composites the image,
 *          which shows up as a black flash split across the EPIC tiles.
 *
 *          The screen uses a transparent background and the canvas keeps the
 *          previous frame, so claiming COVER on the screen is safe: the screen
 *          itself paints nothing and its children (image, label) are still
 *          drawn clipped to the dirty area. No background fill is pushed to the
 *          continuously scanned canvas.
 */
static void cam_cover_cb(lv_event_t *e)
{
    lv_cover_check_info_t *info = lv_event_get_param(e);

    if (info->res != LV_COVER_RES_MASKED)
    {
        info->res = LV_COVER_RES_COVER;
    }
}

/** @brief Wait for the pending EPIC job before drawing an object.
 *
 * @details The camera image is composed by the asynchronous EPIC path. The FPS
 *          label overlaps the lower part of the picture; without this wait the
 *          label can be drawn first and then be overwritten when the image
 *          blend completes. The draw event carries the draw context, whose
 *          `wait_for_finish` is `my_gpu_wait()` in the SDK GPU driver.
 */
static void cam_draw_wait_cb(lv_event_t *e)
{
    lv_draw_ctx_t *ctx = lv_event_get_param(e);

    if ((ctx != RT_NULL) && (ctx->wait_for_finish != RT_NULL))
    {
        ctx->wait_for_finish(ctx);
    }
}

static void cam_timer_cb(lv_timer_t *timer)
{
    struct bt656_frame f;
    lv_img_cf_t cf;
    const rt_uint8_t *data;
    rt_uint32_t offset;
    rt_uint32_t now;
    rt_uint32_t elapsed;
    rt_err_t err;

    (void)timer;
    now = lv_tick_get();

    /* Non-blocking take: use the frame if there is one, otherwise keep showing
     * the previous one */
    err = bt656_get(&f, 0);
    if (err == RT_EOK)
    {
        if (!cam_frame_yuv(&f, &cf, &data, &offset))
        {
            static rt_bool_t warned = RT_FALSE;

            if (!warned)
            {
                LOG_W("unsupported frame layout (%ux%u stride=%u field=%u), skipped",
                      (unsigned int)f.width, (unsigned int)f.height,
                      (unsigned int)f.stride, (unsigned int)f.field);
                warned = RT_TRUE;
            }
            bt656_release(&f);
            cam_fail++;
        }
        else
        {
            /* The data address stays the same while the content changes: make
             * LVGL drop its image cache */
            if (cam_dsc.data != RT_NULL)
            {
                lv_img_cache_invalidate_src(&cam_dsc);
            }

            cam_dsc.header.always_zero = 0;
            cam_dsc.header.cf          = cf;
            cam_dsc.header.w           = f.width;
            cam_dsc.header.h           = f.height;
            cam_dsc.data               = data;
            cam_dsc.data_size          = (uint32_t)f.stride * f.height - offset;

            lv_img_set_src(cam_img, &cam_dsc);

            if ((cam_zoom_w != f.width) || (cam_zoom_h != f.height))
            {
                cam_zoom_w = f.width;
                cam_zoom_h = f.height;
                lv_img_set_zoom(cam_img, cam_fit_zoom(f.width, f.height));
                /* With LV_IMG_SIZE_MODE_REAL the widget must be resized to the
                 * zoomed picture size; otherwise it keeps the 1280x720 source
                 * size, overflows the screen and creates scrollbars. */
                lv_obj_refresh_self_size(cam_img);
                lv_obj_align(cam_img, LV_ALIGN_CENTER, 0, 0);
            }

            /*
             * The picture overlaps the lower half of the FPS label, and the
             * image is composed by the asynchronous EPIC path. The label lives
             * on the top layer and is normally redrawn only when its text
             * changes, so an EPIC image blend that finishes late can cover it.
             * Invalidate the label together with the image so both are redrawn
             * in the same refresh, image first and label after it.
             */
            if (fps_label != RT_NULL)
            {
                lv_obj_invalidate(fps_label);
            }

            /*
             * Safe to return the previous frame here: LVGL is single threaded,
             * the DSC has just been pointed at the new frame, and any refresh
             * that ran with the old frame waited for EPIC in draw_buf_flush()
             * before its flush. A refresh that has not run yet will use the new
             * DSC. So no refresh can still be reading cam_held.
             */
            if (cam_held_valid)
            {
                bt656_release(&cam_held);
            }
            cam_held = f;
            cam_held_valid = RT_TRUE;

            cam_ok++;

            /* On-screen label: frames actually handed to LVGL in the last 1 s */
            fps_frames++;
            elapsed = now - fps_last_tick;
            if (elapsed >= 1000U)
            {
                rt_uint32_t fps10 = (fps_frames * 10000U + elapsed / 2U) / elapsed;

                if (fps_label != RT_NULL)
                {
                    lv_label_set_text_fmt(fps_label, "FPS %u.%u",
                                          (unsigned int)(fps10 / 10U),
                                          (unsigned int)(fps10 % 10U));
                }
                fps_frames = 0U;
                fps_last_tick = now;
            }
        }
    }
    else if (err != -RT_ETIMEOUT)
    {
        /* Polling faster than the camera frame rate is normal; any other error
         * is counted as a failed frame. */
        cam_fail++;
    }

    /*
     * Console statistics with the same wording as the native `camera stream`
     * path (including CPU usage when the profiler is enabled). Cumulative from
     * `camera_lvgl start`, printed every 2 s.
     */
    if ((now - cam_stat_tick) >= CAM_STAT_MS)
    {
        rt_uint32_t ms = (rt_uint32_t)(now - cam_start_tick);

        if (ms == 0U)
        {
            ms = 1U;
        }
#if defined(USING_CPU_USAGE_PROFILER)
        rt_kprintf("[camera] %.1f fps, %u ms/frame, fail=%u, cpu %.1f%%\n",
                   (double)cam_ok * 1000.0 / (double)ms,
                   (unsigned int)((cam_ok > 0U) ? (ms / cam_ok) : 0U),
                   (unsigned int)cam_fail,
                   (double)cpu_get_usage());
#else
        rt_kprintf("[camera] %.1f fps, %u ms/frame, fail=%u\n",
                   (double)cam_ok * 1000.0 / (double)ms,
                   (unsigned int)((cam_ok > 0U) ? (ms / cam_ok) : 0U),
                   (unsigned int)cam_fail);
#endif
        cam_stat_tick = now;
    }
}

static void lvgl_thread_entry(void *parameter)
{
    int ret;

    (void)parameter;

    /* Bring LVGL up only after the LCD driver is initialized, and start the
     * capture only after the display path exists: the old order let LVGL draw
     * while lcd_task was still processing LCD_MSG_OPEN. */
    ret = camera_lcd_ready();
    if (ret == RT_EOK)
    {
        if (!s_lvgl_inited)
        {
            littlevgl2rtt_init("lcd");
            /* lv_refr() calls lv_ex_process_data() on every refresh, and that
             * takes data_sema; without this init the semaphore is zero and the
             * first refresh asserts in rt_sem_take(). */
            lv_ex_data_pool_init();
            s_lvgl_inited = RT_TRUE;

            /* littlevgl2rtt_init() and drv_lcd_fb_init() each post another
             * LCD_MSG_OPEN; give lcd_task a moment to finish them before the
             * first refresh touches the LCD/EPIC drivers. */
            rt_thread_mdelay(50);
        }

        if (lv_disp_get_default() == RT_NULL)
        {
            ret = -RT_EIO;
        }
        else
        {
            lv_disp_t *disp = lv_disp_get_default();
            lv_obj_t *scr = lv_scr_act();

            /*
             * Two full-screen canvases: LVGL's own buf1_1 and the native
             * preview's show_fb (same 1024x600 RGB565 format). Reusing show_fb
             * avoids enabling LV_FB_TWO_* and allocating another 1.2 MB.
             * The backend draws into the back canvas while the panel scans the
             * front one; cam_lcd_flush() gives the completed canvas to the
             * LCDC. If the second canvas cannot be used, setup keeps the old
             * single-canvas "attach once" model.
             */
            cam_lcd_setup_draw_buf(disp);
            cam_lcd_sent = RT_FALSE;

            /*
             * Direct mode is required: LVGL must draw each dirty area at its
             * absolute position inside the canvas, because the panel scans the
             * whole canvas continuously. The first refresh paints the whole
             * canvas; later refreshes only touch dirty areas.
             */
            disp->driver->direct_mode = 1;
            disp->driver->full_refresh = 1;     /* first paint covers the canvas */
            disp->driver->flush_cb = cam_lcd_flush;
            disp->driver->wait_cb = RT_NULL;

            lv_disp_set_bg_color(disp, lv_color_black());
            lv_disp_set_bg_opa(disp, LV_OPA_COVER);

            /* Black background; the screen itself must not scroll. In the
             * default fit mode the AHD image keeps black bars above/below. */
            lv_obj_set_style_bg_color(scr, lv_color_black(), 0);
            lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);
            lv_obj_clear_flag(scr, LV_OBJ_FLAG_SCROLLABLE);
            lv_obj_set_scrollbar_mode(scr, LV_SCROLLBAR_MODE_OFF);
            /* Direct mode asks the screen to cover the full draw area; without
             * this the display background is filled before every image. */
            if (!cam_scr_cover_added)
            {
                lv_obj_add_event_cb(scr, cam_cover_cb, LV_EVENT_COVER_CHECK, RT_NULL);
                cam_scr_cover_added = RT_TRUE;
            }

            /* Render one full black frame into buf1 and hand it to the LCDC. */
            lv_obj_invalidate(scr);
            lv_refr_now(NULL);

            /* From now on render dirty areas only, no background repaint. */
            disp->driver->full_refresh = 0;
            lv_obj_set_style_bg_opa(scr, LV_OPA_TRANSP, 0);
        }
    }

    if (ret == RT_EOK)
    {
        cam_img = lv_img_create(lv_scr_act());
        lv_obj_clear_flag(cam_img, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_add_event_cb(cam_img, cam_cover_cb, LV_EVENT_COVER_CHECK, RT_NULL);
        /* Make the widget exactly the zoomed picture size (1020x574 for AHD on
         * this 1024x600 panel) instead of keeping the 1280x720 source size and
         * relying on the parent to clip it. */
        lv_img_set_size_mode(cam_img, LV_IMG_SIZE_MODE_REAL);
        lv_obj_align(cam_img, LV_ALIGN_CENTER, 0, 0);

        fps_label = lv_label_create(lv_layer_top());
        lv_obj_set_style_text_color(fps_label, lv_color_white(), 0);
        lv_obj_set_style_bg_color(fps_label, lv_color_black(), 0);
        /* Opaque background: a translucent one would blend the new text over
         * the previous frame's text and look like the two overwrite each other. */
        lv_obj_set_style_bg_opa(fps_label, LV_OPA_COVER, 0);
        lv_obj_set_style_pad_all(fps_label, 2, 0);
        lv_label_set_text(fps_label, "FPS --");
        lv_obj_align(fps_label, LV_ALIGN_TOP_LEFT, 4, 4);
        /* Draw the label only after the asynchronous EPIC image is complete. */
        lv_obj_add_event_cb(fps_label, cam_draw_wait_cb,
                            LV_EVENT_DRAW_MAIN_BEGIN, RT_NULL);

        fps_frames = 0U;
        fps_last_tick = lv_tick_get();
        cam_ok = 0U;
        cam_fail = 0U;
        cam_start_tick = lv_tick_get();
        cam_stat_tick = cam_start_tick;

        cam_timer = lv_timer_create(cam_timer_cb, CAM_POLL_MS, RT_NULL);

        ret = bt656_start();
    }

    if (ret == RT_EOK)
    {
        LOG_I("LVGL image preview started (poll %d ms)", CAM_POLL_MS);
        cam_start_ret = RT_EOK;
        rt_sem_release(&cam_start_sem);

        while (lvgl_run)
        {
            lv_task_handler();
            rt_thread_mdelay(5);
        }
    }
    else
    {
        LOG_E("LVGL preview start failed: %d", ret);
        cam_start_ret = ret;
        rt_sem_release(&cam_start_sem);
        lvgl_run = RT_FALSE;
    }

    if (cam_timer != RT_NULL)
    {
        lv_timer_del(cam_timer);
        cam_timer = RT_NULL;
    }
    if (cam_img != RT_NULL)
    {
        lv_obj_del(cam_img);
        cam_img = RT_NULL;
    }
    if (fps_label != RT_NULL)
    {
        lv_obj_del(fps_label);
        fps_label = RT_NULL;
    }
    if (cam_held_valid)
    {
        bt656_release(&cam_held);
        cam_held_valid = RT_FALSE;
    }

    lvgl_thread = RT_NULL;
}

static int camera_lvgl(int argc, char **argv)
{
    if (argc < 2)
    {
        rt_kprintf("usage: camera_lvgl start | stop\n");
        return -RT_EINVAL;
    }

    if (strcmp(argv[1], "start") == 0)
    {
        int ret;
        int i;

        if (lvgl_run)
        {
            return RT_EOK;
        }
        if (camera_preview_running())
        {
            rt_kprintf("[camera_lvgl] 'camera stop' first\n");
            return -RT_EBUSY;
        }

        ret = bt656_init();
        if (ret != RT_EOK)
        {
            rt_kprintf("[camera_lvgl] capture init failed: %d\n", ret);
            return ret;
        }

        if (!cam_start_sem_inited)
        {
            ret = rt_sem_init(&cam_start_sem, "bt656st", 0, RT_IPC_FLAG_FIFO);
            if (ret != RT_EOK)
            {
                return ret;
            }
            cam_start_sem_inited = RT_TRUE;
        }

        cam_start_ret = -RT_EIO;
        lvgl_run = RT_TRUE;
        lvgl_thread = rt_thread_create("ark_lvgl", lvgl_thread_entry,
                                       RT_NULL, 8192, 22, 10);
        if (lvgl_thread == RT_NULL)
        {
            lvgl_run = RT_FALSE;
            return -RT_ENOMEM;
        }
        rt_thread_startup(lvgl_thread);

        /* The thread initializes the LCD/LVGL first and then starts capture. */
        ret = rt_sem_take(&cam_start_sem, rt_tick_from_millisecond(5000));
        if (ret != RT_EOK)
        {
            rt_kprintf("[camera_lvgl] start timeout\n");
            lvgl_run = RT_FALSE;
            return -RT_ETIMEOUT;
        }

        ret = cam_start_ret;
        if (ret != RT_EOK)
        {
            rt_kprintf("[camera_lvgl] start failed: %d\n", ret);
            lvgl_run = RT_FALSE;
            for (i = 0; (i < 20) && (lvgl_thread != RT_NULL); i++)
            {
                rt_thread_mdelay(50);
            }
            (void)bt656_stop();
            return ret;
        }

        return RT_EOK;
    }

    if (strcmp(argv[1], "stop") == 0)
    {
        int i;

        if (!lvgl_run && (lvgl_thread == RT_NULL))
        {
            /* LVGL preview was never started: the native preview may own the
             * capture path, so do not stop it here */
            return RT_EOK;
        }

        lvgl_run = RT_FALSE;
        for (i = 0; (i < 60) && (lvgl_thread != RT_NULL); i++)
        {
            rt_thread_mdelay(50);
        }
        if (lvgl_thread != RT_NULL)
        {
            rt_kprintf("[camera_lvgl] thread did not exit in 3s\n");
            return -RT_ETIMEOUT;
        }
        (void)bt656_stop();
        return RT_EOK;
    }

    rt_kprintf("usage: camera_lvgl start | stop\n");
    return -RT_EINVAL;
}
MSH_CMD_EXPORT(camera_lvgl, BT656 LVGL image widget preview);

#endif /* BT656_DEMO_USING_LVGL */

rt_bool_t camera_lvgl_running(void)
{
#if defined(BT656_DEMO_USING_LVGL)
    return (lvgl_run || (lvgl_thread != RT_NULL)) ? RT_TRUE : RT_FALSE;
#else
    return RT_FALSE;
#endif
}

rt_uint8_t *camera_lvgl_canvas(rt_uint32_t *size)
{
#if defined(BT656_DEMO_USING_LVGL)
    uint32_t sz = 0U;
    void *fb;

    if (size != RT_NULL)
    {
        *size = 0U;
    }

    /* The stream and LVGL preview are mutually exclusive. While LVGL is
     * running its own draw buffers must not be touched. */
    if (camera_lvgl_running())
    {
        return RT_NULL;
    }

    fb = get_display_frame_buf(&sz);
    if (size != RT_NULL)
    {
        *size = sz;
    }

    return (rt_uint8_t *)fb;
#else
    if (size != RT_NULL)
    {
        *size = 0U;
    }
    return RT_NULL;
#endif
}
