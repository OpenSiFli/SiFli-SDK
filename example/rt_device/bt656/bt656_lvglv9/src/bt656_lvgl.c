<<<<<<< HEAD   (538c80 fix(middleware/lvgl): align v9 draw buffers for write-back d)
=======
/**
 * @file bt656_lvgl.c
 * @brief BT656 video overlay library for LVGL v9 (customer API).
 *
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/** @brief BT656 + LVGL v9 video overlay library.
 *
 * Customer API (see BT656_LVGL_API.md):
 *   bt656_video_open()   - the LCD shows the camera picture full screen
 *   bt656_video_close()  - close it and go back to the previous screen
 *   bt656_video_is_open()- query the state
 *
 * Integration API:
 *   bt656_lvgl_init()    - start the LVGL host thread + the display (idempotent)
 *   bt656_lvgl_deinit()  - stop it again
 *   bt656_lvgl_call()    - run a function on the LVGL host thread
 *   bt656_lvgl_active()  - is the host thread alive
 *
 * Design notes
 * ------------
 *  1. `littlevgl2rtt_init()` runs exactly once per boot. It ends in
 *     `lv_lcd_init()`, which calls `rt_sem_init(&lcd_sema, "lv_lcd")` on a static
 *     object; a second call makes `rt_object_init()` trip
 *     `RT_ASSERT(obj != object)`. All bring-up therefore lives in
 *     camera_lvgl_display_init(), guarded by s_lvgl_core_inited.
 *
 *  2. The normal UI keeps the SDK display setup untouched (single buffer,
 *     LV_DISPLAY_RENDER_MODE_PARTIAL, lv_lcd.c's own flush callback). Only while
 *     the video is open is the display switched to the A/B canvases in DIRECT
 *     mode, and the previous setup is restored exactly when it closes. That
 *     keeps the customer's dashboard/UI logic unchanged: it never sees the
 *     A/B canvases, the DIRECT mode or this flush callback.
 *
 *  3. A/B canvases + our flush are required by this RAMLESS DPI panel: writing
 *     the canvas the PTC is scanning makes the line buffer underrun, and the
 *     panel shows black bands rolling down the picture. The two canvases are
 *     LVGL's own buffer (buf1_1) and the native preview's show_fb, which is free
 *     while the video is open.
 *
 *  4. The live picture is a plain lv_obj whose LV_EVENT_DRAW_MAIN callback calls
 *     camera_epic_blit(): EPIC converts YUV422 -> RGB565 and scales it in ONE
 *     blend, straight into LVGL's canvas - exactly the single pass the native
 *     `camera stream` path uses. BT656_VIDEO_DISP_W / _H sets the widget size,
 *     and EPIC scales X and Y independently, so the aspect ratio may change.
 *
 *     It is not an lv_image because this SDK's LVGL cannot take packed YUV422
 *     through its image pipeline: `lv_color_format_get_bpp(UYVY)` returns 0 (no
 *     case in lv_color.c), and after that is worked around
 *     `lv_epic_setup_bg_and_output_layer()` still builds the output layer from
 *     `lv_img_2_epic_cf(layer->color_format)`, which is not set up for YUV - EPIC
 *     then gets "output cf=0x0" and wait_gpu_done times out. Both fixes would mean
 *     changing SDK/LVGL sources, which this example keeps out of scope.
 *
 *  5. LVGL is not thread safe: everything that touches lv_*() runs on the host
 *     thread started by bt656_lvgl_init(), and other threads marshal work with
 *     bt656_lvgl_call().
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
/* lv_image_cache_drop(): not pulled in by lvgl.h, and the v8 macro that used to
 * wrap it (lv_img_cache_invalidate_src) is a no-op in lv_conf_sifli.h. */
#include "lv_image_cache.h"
/* The display mode switch below saves/restores the display driver fields, the
 * same way middleware/lvgl/lv_drivers_v9/lv_lcd.c reaches them. There is no
 * public getter for the flush callback, so the private header is unavoidable. */
#include "lv_display_private.h"

#include "bt656.h"
#include "bt656_show.h"
#include "bt656_lvgl.h"
#include "cpu_usage_profiler.h"

#define DBG_TAG "bt656.lvgl"
#define DBG_LVL DBG_INFO
#include <rtdbg.h>

#if (LVGL_VERSION_MAJOR != 9)
    #error "bt656_lvgl requires LVGL v9"
#endif

/** @brief LCD device name used by the LVGL port and by this library */
#define CAM_LCD_NAME        "lcd"
/** @brief Video frame poll period (ms) */
#define CAM_POLL_MS         16
/** @brief Console statistics period (ms) */
#define CAM_STAT_MS         2000
/** @brief How long a thread waits for the LVGL host to run its callback */
#define UI_CALL_MS          3000

/*==============================================================================
 * D-cache helpers
 *
 * The canvases live in PSRAM and are cacheable: a CPU write only reaches PSRAM
 * after the dirty lines are cleaned, while EPIC (DMA) writes have to be
 * invalidated before the CPU reads them. The EPIC driver already does both for
 * the region it writes; these helpers cover the CPU-drawn parts (LVGL's
 * software fill / label path) and the initial canvas hand-over.
 *============================================================================*/

/** @brief Clean (write back) a byte range of a canvas to PSRAM.
 *
 * @note SCB_CleanDCache_by_Addr() extends an unaligned start to the beginning
 *       of its cache line internally, so the exact byte range can be passed.
 */
static void cam_dcache_clean(void *addr, rt_uint32_t len)
{
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    if ((addr != RT_NULL) && (len > 0U))
    {
        SCB_CleanDCache_by_Addr((uint32_t *)addr, (int32_t)len);
    }
#else
    (void)addr;
    (void)len;
#endif
    __DSB();
}

/*==============================================================================
 * One-time LVGL / LCD bring-up
 *============================================================================*/

/** @brief LVGL core (lv_lcd_init + lv_ex_data_pool_init) is up */
static rt_bool_t s_lvgl_core_inited;

/** @brief The application runs its own LVGL loop (no host thread) */
static rt_bool_t s_ext_loop;
/** @brief The thread that runs lv_timer_handler() for this library */
static rt_thread_t s_lvgl_owner;

/** @brief Wait until the LCD driver has published its geometry.
 *
 * @details api_lcd_open() only posts LCD_MSG_OPEN to lcd_task and returns
 *          immediately, and RTGRAPHIC_CTRL_GET_INFO is asynchronous as well
 *          (it posts a message and lcd_task fills the struct later). Polling
 *          with a delay is therefore required before the geometry can be
 *          trusted; this is why lv_lcd_init() itself sees bits_per_pixel == 0
 *          and prints its "framebuffer color depth(0) mismatch" warning.
 *
 * @return RT_EOK when the LCD is ready.
 */
static int cam_lcd_ready(void)
{
    rt_device_t lcd = rt_device_find(CAM_LCD_NAME);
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

/** @brief Bring LVGL and the LCD up (once per boot; safe to call repeatedly).
 *
 * @details Leaves the display exactly as the SDK configured it: single
 *          full-screen buffer, PARTIAL render mode, lv_lcd.c's flush callback.
 *          The A/B canvases are only installed by video_disp_enter().
 *
 * @return RT_EOK when LVGL can be used.
 */
static int camera_lvgl_display_init(void)
{
    lv_display_t *disp;

    if (s_lvgl_core_inited)
    {
        return RT_EOK;
    }

    /* Bring LVGL up only after the LCD driver published its geometry: the old
     * order let LVGL draw while lcd_task was still processing LCD_MSG_OPEN. */
    if (cam_lcd_ready() != RT_EOK)
    {
        return -RT_ETIMEOUT;
    }

    /* Must run exactly once per boot, see the file header. */
    littlevgl2rtt_init(CAM_LCD_NAME);
    /* lv_refr() calls lv_ex_process_data() on every refresh and that takes
     * data_sema; without this init the semaphore is zero and the first refresh
     * asserts in rt_sem_take(). */
    lv_ex_data_pool_init();

    disp = lv_display_get_default();
    if (disp == RT_NULL)
    {
        LOG_E("LVGL display not created");
        return -RT_EIO;
    }

    s_lvgl_core_inited = RT_TRUE;

    /* littlevgl2rtt_init() and drv_lcd_fb_init() each post another
     * LCD_MSG_OPEN; give lcd_task a moment to finish them. */
    rt_thread_mdelay(50);

    LOG_I("LVGL ready: %dx%d (SDK display setup kept for the UI)",
          (int)lv_display_get_horizontal_resolution(disp),
          (int)lv_display_get_vertical_resolution(disp));
    return RT_EOK;
}

/*==============================================================================
 * Cross-thread calls into LVGL
 *============================================================================*/

static struct
{
    void (*fn)(void *arg);
    void *arg;
    volatile int state;     /**< 0 idle, 1 pending, 2 running */
    struct rt_semaphore done;
    rt_bool_t inited;
} s_call;

int bt656_lvgl_call(void (*fn)(void *arg), void *arg, rt_int32_t timeout_ms)
{
    if (fn == RT_NULL)
    {
        return -RT_EINVAL;
    }

    /* Already on the LVGL thread: run it inline. Marshalling would dead lock,
     * because the callback can only be executed by the thread that is waiting
     * here. */
    if (rt_thread_self() == s_lvgl_owner)
    {
        fn(arg);
        return RT_EOK;
    }

    if (!s_call.inited)
    {
        if (rt_sem_init(&s_call.done, "lvcall", 0, RT_IPC_FLAG_FIFO) != RT_EOK)
        {
            return -RT_ENOMEM;
        }
        s_call.inited = RT_TRUE;
    }

    if (s_call.state != 0)
    {
        return -RT_EBUSY;
    }

    s_call.fn = fn;
    s_call.arg = arg;
    s_call.state = 1;

    if (rt_sem_take(&s_call.done, rt_tick_from_millisecond(timeout_ms)) != RT_EOK)
    {
        s_call.state = 0;
        return -RT_ETIMEOUT;
    }

    return RT_EOK;
}

void bt656_lvgl_poll_calls(void)
{
    if (s_call.state == 1)
    {
        s_call.state = 2;
        s_call.fn(s_call.arg);
        s_call.state = 0;
        rt_sem_release(&s_call.done);
    }
}

/*==============================================================================
 * Video widget
 *
 * Two implementations, selected by BT656_VIDEO_FAST_PATH (bt656_lvgl.h):
 *
 *  0 (default) - a real lv_image. The frame is converted UYVY -> RGB565 IN PLACE
 *                first (both are 2 bytes per pixel, so the frame buffer holds
 *                either), then LVGL's EPIC draw unit scales that image onto the
 *                canvas. Two EPIC submissions per frame.
 *                This is the "use the LVGL image widget" path; it is also the
 *                only way to get lv_image features (rotation, ...) on the panel.
 *
 *  1           - a plain lv_obj whose LV_EVENT_DRAW_MAIN callback calls
 *                camera_epic_blit(): EPIC reads the YUV422 source, scales it and
 *                converts to RGB565 in ONE blend, writing straight into the
 *                canvas - the same single pass as the native `camera stream`
 *                path. One EPIC submission per frame, so it is faster, but the
 *                picture is not an lv_image.
 *
 * Why not "lv_image fed with UYVY", which would be both at once: this SDK's
 * LVGL cannot take packed YUV422 through its image pipeline.
 * lv_color_format_get_bpp(LV_COLOR_FORMAT_UYVY) has no case (returns 0, so
 * img_total_width divides by zero) AND lv_epic_setup_bg_and_output_layer()
 * builds the output layer from lv_img_2_epic_cf(layer->color_format), which is
 * not set up for YUV - feeding UYVY to lv_image ends in "output cf=0x0" and an
 * EPIC wait_gpu_done timeout. Both would need LVGL changes, out of scope here.
 *
 * In both cases the widget is a normal LVGL object: LVGL owns the layout, the
 * dirty areas, when it is drawn, the flush and the A/B canvas switch.
 *============================================================================*/

static lv_obj_t *s_video_obj;
/** True while the widget has a picture */
static rt_bool_t s_video_valid;
static rt_uint32_t s_video_fail;

#if BT656_VIDEO_FAST_PATH
    /** Frame handed to EPIC (borrowed from the camera until the next one arrives) */
    static struct bt656_frame s_video_frame;
    /** Widget size on screen, from BT656_VIDEO_DISP_W/H (0 while not set yet) */
    static rt_int32_t s_video_w;
    static rt_int32_t s_video_h;
#else
    /** Descriptor handed to lv_image; header/data are refreshed on every frame */
    static lv_image_dsc_t s_video_dsc;
    static rt_int32_t s_video_src_w;
    static rt_int32_t s_video_src_h;
    static uint32_t s_video_zx;
    static uint32_t s_video_zy;
#endif

/** @brief On-screen size in pixels, from BT656_VIDEO_DISP_W / _H.
 *
 * @details 0 means "the whole screen on that axis" (the default: full screen
 *          video, the panel resolution is read at run time). Values larger than
 *          the panel are clamped.
 */
static void video_target_size(int32_t *p_w, int32_t *p_h)
{
    lv_display_t *disp = lv_display_get_default();
    int32_t scr_w = (disp != RT_NULL) ? lv_display_get_horizontal_resolution(disp) : 0;
    int32_t scr_h = (disp != RT_NULL) ? lv_display_get_vertical_resolution(disp) : 0;
    int32_t dw = BT656_VIDEO_DISP_W;
    int32_t dh = BT656_VIDEO_DISP_H;

    if (dw <= 0)
    {
        dw = scr_w;
    }
    if (dh <= 0)
    {
        dh = scr_h;
    }
    if ((scr_w > 0) && (dw > scr_w))
    {
        dw = scr_w;
    }
    if ((scr_h > 0) && (dh > scr_h))
    {
        dh = scr_h;
    }

    *p_w = dw;
    *p_h = dh;
}

#if !BT656_VIDEO_FAST_PATH
/** @brief LVGL zoom factors (LV_SCALE_NONE = 256 = 1:1) for a frame.
 *
 * @details Derived from video_target_size(); X and Y are computed
 *          independently, so the aspect ratio may change. LVGL scales with a
 *          fixed point factor, so the size reached on screen is
 *          source * zoom / 256, i.e. within a pixel of the request.
 */
static void video_zoom(int32_t src_w, int32_t src_h, uint32_t *p_zx, uint32_t *p_zy)
{
    int32_t dw;
    int32_t dh;
    uint32_t zx;
    uint32_t zy;

    if ((src_w <= 0) || (src_h <= 0))
    {
        *p_zx = LV_SCALE_NONE;
        *p_zy = LV_SCALE_NONE;
        return;
    }

    video_target_size(&dw, &dh);
    if ((dw <= 0) || (dh <= 0))
    {
        *p_zx = LV_SCALE_NONE;
        *p_zy = LV_SCALE_NONE;
        return;
    }

    zx = (uint32_t)(((int64_t)dw * LV_SCALE_NONE + src_w / 2) / src_w);
    zy = (uint32_t)(((int64_t)dh * LV_SCALE_NONE + src_h / 2) / src_h);

    /* Nearest may overshoot by a pixel, which would crop a full screen picture;
     * fall back to the floor factor in that case. */
    if ((int64_t)src_w * zx / LV_SCALE_NONE > dw)
    {
        zx = (uint32_t)(((int64_t)dw * LV_SCALE_NONE) / src_w);
    }
    if ((int64_t)src_h * zy / LV_SCALE_NONE > dh)
    {
        zy = (uint32_t)(((int64_t)dh * LV_SCALE_NONE) / src_h);
    }

    if (zx == 0U)
    {
        zx = 1U;
    }
    if (zy == 0U)
    {
        zy = 1U;
    }

    *p_zx = zx;
    *p_zy = zy;
}
#endif /* !BT656_VIDEO_FAST_PATH */

#if BT656_VIDEO_FAST_PATH
/** @brief Composite the current frame into the widget area (EPIC, one pass).
 *
 * @details EPIC converts UYVY -> RGB565 and scales it in one blend, straight
 *          into LVGL's draw buffer, exactly like the native preview.
 */
static void video_draw_cb(lv_event_t *e)
{
    lv_layer_t *layer = lv_event_get_layer(e);
    lv_obj_t *obj = lv_event_get_target_obj(e);
    lv_draw_buf_t *db;
    lv_area_t coords;
    rt_int32_t bw;
    rt_int32_t bh;
    rt_int32_t stride;
    rt_int32_t x;
    rt_int32_t y;
    rt_int32_t w;
    rt_int32_t h;
    int ret;

    if (!s_video_valid || (layer == RT_NULL) || (obj == RT_NULL))
    {
        return;
    }

    db = layer->draw_buf;
    if ((db == RT_NULL) || (db->data == RT_NULL))
    {
        return;
    }

    /* EPIC addresses the canvas as canvas_width pixels per line */
    bw = lv_area_get_width(&layer->buf_area);
    bh = lv_area_get_height(&layer->buf_area);
    stride = (rt_int32_t)db->header.stride;
    if ((bw <= 0) || (bh <= 0) || (stride != bw * 2))
    {
        return;
    }

    lv_obj_get_coords(obj, &coords);
    x = coords.x1 - layer->buf_area.x1;
    y = coords.y1 - layer->buf_area.y1;
    w = lv_area_get_width(&coords);
    h = lv_area_get_height(&coords);
    if ((w <= 0) || (h <= 0) || (x < 0) || (y < 0) ||
            ((x + w) > bw) || ((y + h) > bh))
    {
        return;
    }

    ret = camera_epic_blit((rt_uint8_t *)db->data, bw, bh, &s_video_frame,
                           x, y, w, h);
    if ((ret != RT_EOK) && (ret != -RT_EEMPTY))
    {
        s_video_fail++;
        if ((s_video_fail == 1U) || ((s_video_fail % 100U) == 0U))
        {
            LOG_W("EPIC video blit failed (%u times, ret=%d)",
                  (unsigned int)s_video_fail, ret);
        }
    }
}

/** @brief Claim full coverage so LVGL skips the screen background fill. */
static void video_cover_cb(lv_event_t *e)
{
    if (lv_event_get_code(e) == LV_EVENT_COVER_CHECK)
    {
        /* Only while the draw callback actually paints the area */
        if (s_video_valid)
        {
            lv_event_set_cover_res(e, LV_COVER_RES_COVER);
        }
    }
}
#endif /* BT656_VIDEO_FAST_PATH */

/** @brief Create the widget that shows the live picture. */
static rt_bool_t video_widget_create(lv_obj_t *parent)
{
    if (s_video_obj != RT_NULL)
    {
        return RT_TRUE;
    }

    if (parent == RT_NULL)
    {
        parent = lv_screen_active();
    }
    if (parent == RT_NULL)
    {
        LOG_E("no active screen for the video widget");
        return RT_FALSE;
    }

#if BT656_VIDEO_FAST_PATH
    s_video_obj = lv_obj_create(parent);
#else
    s_video_obj = lv_image_create(parent);
#endif
    if (s_video_obj == RT_NULL)
    {
        LOG_E("failed to create the video widget");
        return RT_FALSE;
    }

    /* The widget draws only the picture: no background, border or padding. */
    lv_obj_remove_flag(s_video_obj, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_remove_flag(s_video_obj, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_style_bg_opa(s_video_obj, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(s_video_obj, 0, 0);
    lv_obj_set_style_radius(s_video_obj, 0, 0);
    lv_obj_set_style_pad_all(s_video_obj, 0, 0);

    s_video_valid = RT_FALSE;
    s_video_fail = 0U;

#if BT656_VIDEO_FAST_PATH
    /* Cleared here: video_widget_set_frame() only calls lv_obj_set_size() when
     * the wanted size differs from these, so a stale value from a previous
     * session would leave the widget at 1x1 - frames are still counted but
     * nothing is drawn. */
    s_video_w = 0;
    s_video_h = 0;

    /* The draw callback composites the frame into the widget area, so the
     * widget owns its size: set from BT656_VIDEO_DISP_W/H on the first frame.
     * video_cover_cb claims full coverage so LVGL skips the screen background. */
    lv_obj_add_event_cb(s_video_obj, video_draw_cb, LV_EVENT_DRAW_MAIN, RT_NULL);
    lv_obj_add_event_cb(s_video_obj, video_cover_cb, LV_EVENT_COVER_CHECK, RT_NULL);
    lv_obj_set_size(s_video_obj, 1, 1);
#else
    s_video_src_w = 0;
    s_video_src_h = 0;
    s_video_zx = LV_SCALE_NONE;
    s_video_zy = LV_SCALE_NONE;

    /* Opaque image: LVGL's own COVER_CHECK can then skip the screen background
     * fill over the window. Nothing is shown until the first frame arrives; the
     * widget keeps its LV_SIZE_CONTENT sizing on purpose, lv_image takes its
     * size from the source image and the scale then shrinks/grows the drawn
     * area around the widget centre. Do not lv_obj_set_size() it. */
    lv_obj_set_style_image_opa(s_video_obj, LV_OPA_COVER, 0);
    memset(&s_video_dsc, 0, sizeof(s_video_dsc));
    lv_image_set_src(s_video_obj, NULL);
#endif
    lv_obj_align(s_video_obj, LV_ALIGN_CENTER, 0, 0);

    LOG_I("video widget created (%s)",
          BT656_VIDEO_FAST_PATH ? "lv_obj + EPIC draw callback, one pass"
          : "lv_image + in-place RGB565, two passes");
    return RT_TRUE;
}

/** @brief Blank the picture and delete the widget. */
static void video_widget_delete(void)
{
    s_video_valid = RT_FALSE;
#if BT656_VIDEO_FAST_PATH
    s_video_w = 0;
    s_video_h = 0;
#else
    memset(&s_video_dsc, 0, sizeof(s_video_dsc));
    s_video_src_w = 0;
    s_video_src_h = 0;
#endif

    if (s_video_obj != RT_NULL)
    {
#if !BT656_VIDEO_FAST_PATH
        lv_image_set_src(s_video_obj, NULL);
#endif
        lv_obj_delete(s_video_obj);
        s_video_obj = RT_NULL;
    }
}

/** @brief Hand @p frame to the widget, or blank it on NULL.
 *
 * @details BT656_VIDEO_FAST_PATH = 0: the frame is converted UYVY -> RGB565 in
 *          place (both are 2 B/px) and published as an lv_image source; LVGL's
 *          EPIC draw unit then scales it onto the canvas (two EPIC passes).
 *          BT656_VIDEO_FAST_PATH = 1: just store it, the draw callback passes
 *          the YUV frame to EPIC which converts and scales in one blend.
 */
static void video_widget_set_frame(const struct bt656_frame *frame)
{
#if BT656_VIDEO_FAST_PATH
    int32_t dw;
    int32_t dh;

    if (s_video_obj == RT_NULL)
    {
        return;
    }

    if ((frame == RT_NULL) || (frame->data == RT_NULL))
    {
        s_video_valid = RT_FALSE;
        lv_obj_invalidate(s_video_obj);
        return;
    }

    video_target_size(&dw, &dh);
    if ((dw != s_video_w) || (dh != s_video_h))
    {
        s_video_w = dw;
        s_video_h = dh;
        lv_obj_set_size(s_video_obj, dw, dh);
        lv_obj_align(s_video_obj, LV_ALIGN_CENTER, 0, 0);
        LOG_I("video %ux%u -> %dx%d on screen",
              (unsigned int)frame->width, (unsigned int)frame->height,
              (int)dw, (int)dh);
    }

    s_video_frame = *frame;
    s_video_valid = RT_TRUE;

    /* Redraw the live area (EPIC composites into the draw buffer) */
    lv_obj_invalidate(s_video_obj);
#else
    uint32_t zx;
    uint32_t zy;
    int ret;

    if (s_video_obj == RT_NULL)
    {
        return;
    }

    if ((frame == RT_NULL) || (frame->data == RT_NULL))
    {
        s_video_valid = RT_FALSE;
        lv_image_set_src(s_video_obj, NULL);
        return;
    }

    /* 1) UYVY -> RGB565 in place (both are 2 B/px, the frame buffer is enough) */
    ret = camera_epic_rgb_inplace(frame);
    if (ret != RT_EOK)
    {
        if (ret != -RT_EEMPTY)
        {
            s_video_fail++;
            if ((s_video_fail == 1U) || ((s_video_fail % 100U) == 0U))
            {
                LOG_W("EPIC UYVY->RGB565 failed (%u times, ret=%d)",
                      (unsigned int)s_video_fail, ret);
            }
        }
        return;
    }

    /* 2) Publish the converted frame as a plain RGB565 image */
    s_video_dsc.header.magic = LV_IMAGE_HEADER_MAGIC;
    s_video_dsc.header.cf = LV_COLOR_FORMAT_RGB565;
    s_video_dsc.header.flags = 0;
    s_video_dsc.header.w = frame->width;
    s_video_dsc.header.h = frame->height;
    s_video_dsc.header.stride = frame->stride;
    s_video_dsc.data = frame->data;
    s_video_dsc.data_size = (uint32_t)frame->stride * (uint32_t)frame->height;

    /* The descriptor address is constant while its pixels change, so the image
     * cache entry has to be dropped before the next draw re-reads it. This is
     * what lv_img_cache_invalidate_src() did in v8 and what is a no-op in
     * lv_conf_sifli.h now, so the v9 API is called directly. */
    lv_image_cache_drop((const void *)&s_video_dsc);
    lv_image_set_src(s_video_obj, &s_video_dsc);

    /* 3) Scale: LVGL hands scale_x / scale_y to EPIC independently */
    video_zoom(frame->width, frame->height, &zx, &zy);
    lv_image_set_scale_x(s_video_obj, zx);
    lv_image_set_scale_y(s_video_obj, zy);

    if ((frame->width != s_video_src_w) || (frame->height != s_video_src_h) ||
            (zx != s_video_zx) || (zy != s_video_zy))
    {
        s_video_src_w = frame->width;
        s_video_src_h = frame->height;
        s_video_zx = zx;
        s_video_zy = zy;
        /* The widget keeps the source size; the scale shrinks/grows the drawn
         * area around its centre, so keep the object centred on the screen. */
        lv_obj_align(s_video_obj, LV_ALIGN_CENTER, 0, 0);
        LOG_I("video %ux%u, zoom x%u/%u y%u/%u -> %dx%d on screen",
              (unsigned int)frame->width, (unsigned int)frame->height,
              (unsigned int)zx, (unsigned int)LV_SCALE_NONE,
              (unsigned int)zy, (unsigned int)LV_SCALE_NONE,
              (int)(((int64_t)frame->width * zx + LV_SCALE_NONE / 2) / LV_SCALE_NONE),
              (int)(((int64_t)frame->height * zy + LV_SCALE_NONE / 2) / LV_SCALE_NONE));
    }

    s_video_valid = RT_TRUE;

    /* Redraw the live area (LVGL's EPIC draw unit does the blend) */
    lv_obj_invalidate(s_video_obj);
#endif /* BT656_VIDEO_FAST_PATH */
}

/*==============================================================================
 * Video display mode: A/B canvases in DIRECT mode, used only while the video is
 * open. Everything here runs on the LVGL host thread.
 *============================================================================*/

/** @brief Display driver state while the video is closed (the SDK's setup) */
typedef struct
{
    lv_draw_buf_t *buf_1;
    lv_draw_buf_t *buf_2;
    lv_draw_buf_t *buf_act;
    lv_display_render_mode_t render_mode;
    lv_display_flush_cb_t flush_cb;
    lv_display_flush_wait_cb_t wait_cb;
    uint32_t stride_is_auto;
} ui_disp_state_t;

static ui_disp_state_t s_ui_disp;
/** @brief The A/B mode is installed */
static rt_bool_t s_ab_mode;
/** @brief Two canvases are in use (false = single canvas fallback) */
static rt_bool_t s_dbl_buf;
/** @brief Draw buffer descriptors over the UI canvas and show_fb */
static lv_draw_buf_t s_ab_front;
static lv_draw_buf_t s_ab_back;
/** @brief Canvas currently handed to the LCDC, and whether it is attached */
static void *s_lcd_canvas;
static rt_bool_t s_lcd_attached;
/** @brief Completion of the asynchronous LCDC switch, when draw_rect is absent */
static struct rt_semaphore s_lcd_switch_sem;
static rt_bool_t s_lcd_switch_sem_inited;

static rt_err_t cam_lcd_tx_done(rt_device_t dev, void *buffer)
{
    (void)dev;
    (void)buffer;
    rt_sem_release(&s_lcd_switch_sem);
    return RT_EOK;
}

/** @brief Point the LCDC continuous scan at @p canvas (RGB565, full screen).
 *
 * @details One transaction per completed frame: after it the panel keeps
 *          scanning the canvas, and LVGL draws the next frame into the other
 *          one.
 *
 * @return RT_TRUE when the LCDC accepted the canvas.
 */
static rt_bool_t cam_lcd_attach(void *canvas, rt_int32_t w, rt_int32_t h)
{
    rt_device_t lcd = rt_device_find(CAM_LCD_NAME);
    const struct rt_device_graphic_ops *ops;

    if (lcd == RT_NULL)
    {
        LOG_E("can't find lcd device");
        return RT_FALSE;
    }

    ops = rt_graphix_ops(lcd);
    if ((ops == RT_NULL) || (ops->set_window == RT_NULL) ||
            ((ops->draw_rect == RT_NULL) && (ops->draw_rect_async == RT_NULL)))
    {
        LOG_E("lcd graphic ops not supported");
        return RT_FALSE;
    }

    ops->set_window(0, 0, w - 1, h - 1);

    if (ops->draw_rect != RT_NULL)
    {
        ops->draw_rect((const char *)canvas, 0, 0, w - 1, h - 1);
        return RT_TRUE;
    }

    if (!s_lcd_switch_sem_inited)
    {
        if (rt_sem_init(&s_lcd_switch_sem, "lvattach", 0, RT_IPC_FLAG_FIFO) != RT_EOK)
        {
            return RT_FALSE;
        }
        s_lcd_switch_sem_inited = RT_TRUE;
    }
    while (rt_sem_take(&s_lcd_switch_sem, 0) == RT_EOK)
    {
    }
    rt_device_set_tx_complete(lcd, cam_lcd_tx_done);
    ops->draw_rect_async((const char *)canvas, 0, 0, w - 1, h - 1);
    if (rt_sem_take(&s_lcd_switch_sem, rt_tick_from_millisecond(1000)) != RT_EOK)
    {
        LOG_W("lcd attach tx timeout");
        return RT_FALSE;
    }

    return RT_TRUE;
}

/** @brief Flush callback of the A/B video mode.
 *
 * @details With two canvases the completed canvas is handed to the LCDC once
 *          the whole refresh is done, so the panel switches to a finished
 *          picture and LVGL continues in the other canvas. The whole canvas is
 *          cleaned first: LVGL copies the previously changed areas into the
 *          back buffer from the CPU (refr_sync_areas()), so those pixels are
 *          only in the D-cache.
 *
 *          With a single canvas (fallback) the canvas is attached once and the
 *          refreshed areas are cleaned on every flush.
 *
 * @note In DIRECT render mode the flushed area is in absolute canvas
 *       coordinates and `px_map` is the canvas base, which is what the offset
 *       arithmetic below relies on.
 */
static void ab_lcd_flush(lv_display_t *disp, const lv_area_t *area, uint8_t *px_map)
{
    lv_draw_buf_t *db = lv_display_get_buf_active(disp);
    rt_int32_t w = lv_display_get_horizontal_resolution(disp);
    rt_int32_t h = lv_display_get_vertical_resolution(disp);

    if ((db != RT_NULL) && (db->data != RT_NULL) && (w > 0) && (h > 0))
    {
        rt_uint32_t canvas_bytes = (rt_uint32_t)w * (rt_uint32_t)h * 2U;
        rt_bool_t new_canvas = !s_lcd_attached || (s_lcd_canvas != db->data);

        if (s_dbl_buf)
        {
            /* Only switch once the refresh is complete: the buffer must hold a
             * whole frame before the panel scans it. The full-screen case is a
             * safety net for a single-area refresh that v9 does not flag as
             * "last". */
            rt_bool_t full = (area != RT_NULL) &&
                             (lv_area_get_width(area) == w) &&
                             (lv_area_get_height(area) == h);

            if (lv_display_flush_is_last(disp) || (new_canvas && full))
            {
                cam_dcache_clean(db->data, canvas_bytes);
                if (cam_lcd_attach(db->data, w, h))
                {
                    s_lcd_canvas = db->data;
                    s_lcd_attached = RT_TRUE;
                }
            }
        }
        else if (new_canvas)
        {
            cam_dcache_clean(db->data, canvas_bytes);
            if (cam_lcd_attach(db->data, w, h))
            {
                s_lcd_canvas = db->data;
                s_lcd_attached = RT_TRUE;
                LOG_I("lcd canvas %p attached (%dx%d, single buffer, direct mode)",
                      db->data, (int)w, (int)h);
            }
        }
        else if ((area != RT_NULL) && (px_map != RT_NULL))
        {
            rt_int32_t stride = (rt_int32_t)db->header.stride;
            rt_int32_t aw = lv_area_get_width(area);
            rt_int32_t ah = lv_area_get_height(area);

            if ((aw > 0) && (ah > 0) && (area->x1 >= 0) && (area->y1 >= 0))
            {
                uint8_t *p = px_map + (rt_int32_t)area->y1 * stride + (rt_int32_t)area->x1 * 2;

                cam_dcache_clean(p, (rt_uint32_t)((ah - 1) * stride + aw * 2));
            }
        }
    }

    lv_display_flush_ready(disp);
}

/** @brief Switch the display to the A/B video mode (LVGL host thread). */
static int video_disp_enter(lv_display_t *disp)
{
    lv_draw_buf_t *ui;
    rt_int32_t w;
    rt_int32_t h;
    rt_uint32_t canvas_bytes;
    rt_uint32_t fb2_size = 0U;
    rt_uint8_t *fb2;

    if (disp == RT_NULL)
    {
        return -RT_EIO;
    }
    if (s_ab_mode)
    {
        return RT_EOK;
    }

    ui = lv_display_get_buf_active(disp);
    w = lv_display_get_horizontal_resolution(disp);
    h = lv_display_get_vertical_resolution(disp);
    canvas_bytes = (rt_uint32_t)w * (rt_uint32_t)h * 2U;

    /* DIRECT mode needs one screen sized buffer; the SDK allocates exactly one
     * (buf1_1, LV_FB_LINE_NUM lines). */
    if ((ui == RT_NULL) || (ui->data == RT_NULL) || (w <= 0) || (h <= 0) ||
            (ui->header.h < h) || (ui->data_size < canvas_bytes))
    {
        LOG_E("LVGL draw buffer is not screen sized (need %dx%d RGB565); "
              "set CONFIG_LV_FB_LINE_NUM=%d", (int)w, (int)h, (int)h);
        return -RT_ENOSYS;
    }

    /* Remember the SDK setup; video_disp_leave() restores it exactly */
    s_ui_disp.buf_1 = disp->buf_1;
    s_ui_disp.buf_2 = disp->buf_2;
    s_ui_disp.buf_act = disp->buf_act;
    s_ui_disp.render_mode = disp->render_mode;
    s_ui_disp.flush_cb = disp->flush_cb;
    s_ui_disp.wait_cb = disp->flush_wait_cb;
    s_ui_disp.stride_is_auto = disp->stride_is_auto;

    (void)lv_draw_buf_init(&s_ab_front, (uint32_t)w, (uint32_t)h,
                           LV_COLOR_FORMAT_NATIVE, (uint32_t)w * 2U,
                           ui->data, canvas_bytes);

    /* Second canvas: the native preview's full-screen RGB565 buffer. It is
     * unused while the video is open (the two paths are mutually exclusive), so
     * no third 1.2 MB canvas is allocated. */
    fb2 = camera_show_canvas(&fb2_size);
    if ((fb2 != RT_NULL) && (fb2 != (rt_uint8_t *)ui->data) &&
            (fb2_size >= canvas_bytes))
    {
        (void)lv_draw_buf_init(&s_ab_back, (uint32_t)w, (uint32_t)h,
                               LV_COLOR_FORMAT_NATIVE, (uint32_t)w * 2U,
                               fb2, canvas_bytes);
        lv_display_set_draw_buffers(disp, &s_ab_front, &s_ab_back);
        s_dbl_buf = RT_TRUE;
    }
    else
    {
        LOG_W("no second canvas for the video (show_fb %p, %u bytes); "
              "expect tearing", (void *)fb2, (unsigned int)fb2_size);
        lv_display_set_draw_buffers(disp, &s_ab_front, RT_NULL);
        s_dbl_buf = RT_FALSE;
    }

    lv_display_set_render_mode(disp, LV_DISPLAY_RENDER_MODE_DIRECT);
    lv_display_set_flush_cb(disp, ab_lcd_flush);
    /* Nothing is waited for: the LCDC switch is a message to lcd_task, and
     * lv_lcd.c's wait callback would block on a semaphore only its own flush
     * path releases. */
    lv_display_set_flush_wait_cb(disp, NULL);

    s_lcd_canvas = RT_NULL;
    s_lcd_attached = RT_FALSE;
    s_ab_mode = RT_TRUE;

    LOG_I("video display mode: %dx%d, %s, direct mode", (int)w, (int)h,
          s_dbl_buf ? "A/B canvases" : "single canvas");
    return RT_EOK;
}

/** @brief Restore the SDK display setup (LVGL host thread). */
static void video_disp_leave(lv_display_t *disp)
{
    if ((disp == RT_NULL) || !s_ab_mode)
    {
        return;
    }

    disp->buf_1 = s_ui_disp.buf_1;
    disp->buf_2 = s_ui_disp.buf_2;
    disp->buf_act = s_ui_disp.buf_act;
    disp->render_mode = s_ui_disp.render_mode;
    disp->flush_cb = s_ui_disp.flush_cb;
    disp->flush_wait_cb = s_ui_disp.wait_cb;
    disp->stride_is_auto = s_ui_disp.stride_is_auto;

    s_lcd_canvas = RT_NULL;
    s_lcd_attached = RT_FALSE;
    s_ab_mode = RT_FALSE;

    /* Repaint the whole screen with the SDK flush: that both restores the
     * picture and re-points the LCDC at the UI canvas. */
    lv_obj_invalidate(lv_screen_active());
    LOG_I("video display mode closed, UI display setup restored");
}

/*==============================================================================
 * Video open/close: the customer API
 *============================================================================*/

/** @brief Result of a marshalled call */
typedef struct
{
    int ret;
} call_result_t;

/** @brief Capture + video UI are up (the customer visible state) */
static rt_bool_t s_video_open;
/** @brief The video screen is loaded and the poll timer runs */
static rt_bool_t s_video_ui_on;
/** @brief Screen that was active before the video opened */
static lv_obj_t *s_prev_screen;
static lv_obj_t *s_video_screen;
static lv_obj_t *s_fps_label;
static lv_timer_t *s_video_timer;

/** Frame currently shown by the widget; lent by the driver until replaced */
static struct bt656_frame s_held;
static rt_bool_t s_held_valid;

/** Statistics, same wording as the native `camera stream` path */
static rt_uint32_t s_ok;
static rt_uint32_t s_fail;
static rt_uint32_t s_fps_frames;
static rt_uint32_t s_fps_last_tick;
static rt_uint32_t s_stat_tick;
static rt_uint32_t s_start_tick;

/** @brief Frame poll timer (LVGL host thread). */
static void video_timer_cb(lv_timer_t *timer)
{
    struct bt656_frame f;
    rt_uint32_t now;
    rt_uint32_t elapsed;
    rt_err_t err;

    (void)timer;

    if (!s_video_ui_on)
    {
        return;
    }

    now = lv_tick_get();

    /* Non-blocking take: use the frame if there is one, otherwise keep showing
     * the previous one */
    err = bt656_get(&f, 0);
    if (err == RT_EOK)
    {
        if ((f.data == RT_NULL) || (f.width == 0U) || (f.height == 0U) ||
                (f.stride != (rt_uint16_t)(f.width * 2U)))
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
            s_fail++;
        }
        else
        {
            /* Convert + hand the frame to the widget. The previous frame is
             * returned below: EPIC has completed for every refresh that used
             * it (the draw unit waits for EPIC at the end of each draw task). */
            video_widget_set_frame(&f);

            /* The picture overlaps the FPS label: redraw both in the same
             * refresh, image first and label after it. */
            if (s_fps_label != RT_NULL)
            {
                lv_obj_invalidate(s_fps_label);
            }

            if (s_held_valid)
            {
                bt656_release(&s_held);
            }
            s_held = f;
            s_held_valid = RT_TRUE;

            s_ok++;

            s_fps_frames++;
            elapsed = now - s_fps_last_tick;
            if (elapsed >= 1000U)
            {
                rt_uint32_t fps10 = (s_fps_frames * 10000U + elapsed / 2U) / elapsed;

                if (s_fps_label != RT_NULL)
                {
                    lv_label_set_text_fmt(s_fps_label, "FPS %u.%u",
                                          (unsigned int)(fps10 / 10U),
                                          (unsigned int)(fps10 % 10U));
                }
                s_fps_frames = 0U;
                s_fps_last_tick = now;
            }
        }
    }
    else if (err != -RT_ETIMEOUT)
    {
        s_fail++;
    }

    if ((now - s_stat_tick) >= CAM_STAT_MS)
    {
        rt_uint32_t ms = now - s_start_tick;

        if (ms == 0U)
        {
            ms = 1U;
        }
#if defined(USING_CPU_USAGE_PROFILER)
        rt_kprintf("[camera] %.1f fps, %u ms/frame, fail=%u, cpu %.1f%%\n",
                   (double)s_ok * 1000.0 / (double)ms,
                   (unsigned int)((s_ok > 0U) ? (ms / s_ok) : 0U),
                   (unsigned int)s_fail,
                   (double)cpu_get_usage());
#else
        rt_kprintf("[camera] %.1f fps, %u ms/frame, fail=%u\n",
                   (double)s_ok * 1000.0 / (double)ms,
                   (unsigned int)((s_ok > 0U) ? (ms / s_ok) : 0U),
                   (unsigned int)s_fail);
#endif
        s_stat_tick = now;
    }
}

/** @brief bt656_lvgl_call() target: switch to the video screen. */
static void video_ui_enter(void *arg)
{
    call_result_t *res = (call_result_t *)arg;
    lv_display_t *disp = lv_display_get_default();
    int ret;

    ret = video_disp_enter(disp);
    if (ret != RT_EOK)
    {
        res->ret = ret;
        return;
    }

    /* Remember what the customer was looking at; bt656_video_close() returns
     * there. The library does not need to know anything about that screen. */
    s_prev_screen = lv_screen_active();

    s_video_screen = lv_obj_create(NULL);
    if (s_video_screen == RT_NULL)
    {
        s_prev_screen = RT_NULL;
        video_disp_leave(disp);
        res->ret = -RT_ENOMEM;
        return;
    }
    lv_obj_set_style_bg_color(s_video_screen, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(s_video_screen, LV_OPA_COVER, 0);
    lv_obj_remove_flag(s_video_screen, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_scrollbar_mode(s_video_screen, LV_SCROLLBAR_MODE_OFF);
    lv_screen_load(s_video_screen);

    if (!video_widget_create(s_video_screen))
    {
        lv_obj_delete(s_video_screen);
        s_video_screen = RT_NULL;
        if (s_prev_screen != RT_NULL)
        {
            lv_screen_load(s_prev_screen);
            s_prev_screen = RT_NULL;
        }
        video_disp_leave(disp);
        res->ret = -RT_ENOMEM;
        return;
    }

    s_fps_label = lv_label_create(s_video_screen);
    lv_obj_set_style_text_color(s_fps_label, lv_color_white(), 0);
    lv_obj_set_style_bg_color(s_fps_label, lv_color_black(), 0);
    /* Opaque background: a translucent one would blend the new text over the
     * previous frame's text. */
    lv_obj_set_style_bg_opa(s_fps_label, LV_OPA_COVER, 0);
    lv_obj_set_style_pad_all(s_fps_label, 2, 0);
    lv_label_set_text(s_fps_label, "FPS --");
    lv_obj_align(s_fps_label, LV_ALIGN_TOP_LEFT, 4, 4);

    s_ok = 0U;
    s_fail = 0U;
    s_fps_frames = 0U;
    s_fps_last_tick = lv_tick_get();
    s_start_tick = s_fps_last_tick;
    s_stat_tick = s_start_tick;

    if (s_video_timer == RT_NULL)
    {
        s_video_timer = lv_timer_create(video_timer_cb, CAM_POLL_MS, RT_NULL);
    }
    else
    {
        lv_timer_resume(s_video_timer);
    }

    s_video_ui_on = RT_TRUE;
    res->ret = RT_EOK;
    LOG_I("video screen loaded");
}

/** @brief bt656_lvgl_call() target: leave the video screen, restore the UI. */
static void video_ui_leave(void *arg)
{
    call_result_t *res = (call_result_t *)arg;
    lv_display_t *disp = lv_display_get_default();

    /* Stop polling before anything is torn down */
    if (s_video_timer != RT_NULL)
    {
        lv_timer_pause(s_video_timer);
    }
    s_video_ui_on = RT_FALSE;

    /* Drop the widget's reference before the frame goes back to the driver */
    video_widget_delete();

    if (s_held_valid)
    {
        bt656_release(&s_held);
        s_held_valid = RT_FALSE;
    }

    s_fps_label = RT_NULL;
    if (s_video_screen != RT_NULL)
    {
        lv_obj_delete(s_video_screen);
        s_video_screen = RT_NULL;
    }

    if (s_prev_screen != RT_NULL)
    {
        lv_screen_load(s_prev_screen);
        s_prev_screen = RT_NULL;
    }

    video_disp_leave(disp);

    res->ret = RT_EOK;
    LOG_I("back to the previous screen");
}

int bt656_video_open(void)
{
    call_result_t res;
    int ret;

    if (s_video_open)
    {
        return RT_EOK;
    }

    /* LVGL host thread + display; nothing to do when the customer already has
     * his own LVGL main loop. */
    ret = bt656_lvgl_init();
    if (ret != RT_EOK)
    {
        LOG_E("LVGL init failed: %d", ret);
        return ret;
    }

    if (camera_preview_running())
    {
        LOG_E("'camera stream' is running, stop it first");
        return -RT_EBUSY;
    }

    /* Capture first (blocking, the decoder lock may take a while), then the
     * UI. Starting the capture before the switch means the first frame is
     * already on its way when the video screen appears. */
    ret = bt656_init();
    if (ret != RT_EOK)
    {
        LOG_E("bt656_init failed: %d", ret);
        return ret;
    }

    ret = bt656_start();
    if (ret != RT_EOK)
    {
        LOG_E("bt656_start failed: %d", ret);
        (void)bt656_stop();
        return ret;
    }

    res.ret = -RT_EIO;
    ret = bt656_lvgl_call(video_ui_enter, &res, UI_CALL_MS);
    if (ret != RT_EOK)
    {
        LOG_E("video UI switch failed: %d", ret);
        (void)bt656_stop();
        return ret;
    }
    if (res.ret != RT_EOK)
    {
        LOG_E("video UI switch failed: %d", res.ret);
        (void)bt656_stop();
        return res.ret;
    }

    s_video_open = RT_TRUE;
    LOG_I("video opened");
    return RT_EOK;
}

int bt656_video_close(void)
{
    call_result_t res;
    int ret;

    if (!s_video_open)
    {
        return RT_EOK;
    }

    res.ret = -RT_EIO;
    ret = bt656_lvgl_call(video_ui_leave, &res, UI_CALL_MS);

    /* The UI stopped polling and returned the frame, so capture can go down */
    (void)bt656_stop();
    s_video_open = RT_FALSE;

    if (ret != RT_EOK)
    {
        LOG_E("video UI restore failed: %d", ret);
        return ret;
    }

    LOG_I("video closed");
    return res.ret;
}

rt_bool_t bt656_video_is_open(void)
{
    return s_video_open;
}

/*==============================================================================
 * LVGL host thread
 *============================================================================*/

static volatile rt_bool_t s_host_run;
static rt_thread_t s_host_thread;
static struct rt_semaphore s_host_sem;
static rt_bool_t s_host_sem_inited;
static volatile int s_host_init_ret;

static void lvgl_host_entry(void *parameter)
{
    int ret;

    (void)parameter;

    /* Record the thread that owns LVGL before anything else can call in */
    s_lvgl_owner = rt_thread_self();

    ret = camera_lvgl_display_init();
    s_host_init_ret = ret;
    rt_sem_release(&s_host_sem);

    if (ret != RT_EOK)
    {
        LOG_E("LVGL host start failed: %d", ret);
        s_host_run = RT_FALSE;
        s_lvgl_owner = RT_NULL;
        s_host_thread = RT_NULL;
        return;
    }

    while (s_host_run)
    {
        bt656_lvgl_poll_calls();
        lv_timer_handler();
        rt_thread_mdelay(5);
    }

    /* Tear the video UI down from the LVGL thread before leaving */
    if (s_video_ui_on)
    {
        call_result_t res;

        video_ui_leave(&res);
    }

    s_lvgl_owner = RT_NULL;
    s_host_thread = RT_NULL;
    LOG_I("LVGL host thread exiting");
}

void bt656_lvgl_set_external_loop(rt_bool_t external)
{
    s_ext_loop = external ? RT_TRUE : RT_FALSE;
}

int bt656_lvgl_init(void)
{
    int ret;

    /* The application drives lv_timer_handler() itself: only bring the display
     * up (from the LVGL thread) and remember who owns LVGL. */
    if (s_ext_loop)
    {
        if (s_lvgl_core_inited)
        {
            if (s_lvgl_owner == RT_NULL)
            {
                s_lvgl_owner = rt_thread_self();
            }
            return RT_EOK;
        }

        ret = camera_lvgl_display_init();
        if (ret == RT_EOK)
        {
            s_lvgl_owner = rt_thread_self();
        }
        return ret;
    }

    if (!s_host_sem_inited)
    {
        ret = rt_sem_init(&s_host_sem, "lv_host", 0, RT_IPC_FLAG_FIFO);
        if (ret != RT_EOK)
        {
            return ret;
        }
        s_host_sem_inited = RT_TRUE;
    }

    if (bt656_lvgl_active())
    {
        return RT_EOK;
    }

    s_host_init_ret = -RT_EIO;
    s_host_run = RT_TRUE;
    s_host_thread = rt_thread_create("bt656_lvgl", lvgl_host_entry,
                                     RT_NULL, 8192, 22, 10);
    if (s_host_thread == RT_NULL)
    {
        s_host_run = RT_FALSE;
        return -RT_ENOMEM;
    }
    rt_thread_startup(s_host_thread);

    ret = rt_sem_take(&s_host_sem, rt_tick_from_millisecond(5000));
    if (ret != RT_EOK)
    {
        LOG_E("LVGL init timeout");
        s_host_run = RT_FALSE;
        return -RT_ETIMEOUT;
    }

    return s_host_init_ret;
}

void bt656_lvgl_deinit(void)
{
    int i;

    if (!bt656_lvgl_active())
    {
        return;
    }

    (void)bt656_video_close();

    if (s_ext_loop)
    {
        /* Nothing to stop: the application owns the loop. LVGL itself stays
         * initialised (littlevgl2rtt_init() must not run twice). */
        s_lvgl_owner = RT_NULL;
        return;
    }

    s_host_run = RT_FALSE;
    for (i = 0; (i < 60) && (s_host_thread != RT_NULL); i++)
    {
        rt_thread_mdelay(50);
    }

    if (s_host_thread != RT_NULL)
    {
        LOG_W("LVGL host thread did not exit in 3s");
    }
}

rt_bool_t bt656_lvgl_active(void)
{
    return (s_lvgl_owner != RT_NULL) ? RT_TRUE : RT_FALSE;
}

/* Declared in bt656_show.h: the native preview borrows LVGL's canvas as its
 * back buffer while the video is closed. */

rt_uint8_t *bt656_lvgl_canvas(rt_uint32_t *size)
{
    lv_display_t *disp;

    if (size != RT_NULL)
    {
        *size = 0U;
    }

    /* While the video runs it owns both canvases */
    if (s_video_open || s_ab_mode)
    {
        return RT_NULL;
    }

    disp = lv_display_get_default();
    if (disp == RT_NULL)
    {
        return RT_NULL;
    }
    if ((disp->buf_1 == RT_NULL) || (disp->buf_1->data == RT_NULL) ||
            (disp->buf_1->data_size == 0U))
    {
        return RT_NULL;
    }

    if (size != RT_NULL)
    {
        *size = disp->buf_1->data_size;
    }

    return (rt_uint8_t *)disp->buf_1->data;
}

#else /* !BT656_DEMO_USING_LVGL */

/* The native preview (bt656_show.c) always calls these two, so keep them
 * linkable when the LVGL demo is compiled out. */

rt_bool_t bt656_lvgl_active(void)
{
    return RT_FALSE;
}

rt_uint8_t *bt656_lvgl_canvas(rt_uint32_t *size)
{
    if (size != RT_NULL)
    {
        *size = 0U;
    }

    return RT_NULL;
}

#endif /* BT656_DEMO_USING_LVGL */
>>>>>>> CHANGE (ecc1f6 feat(peripheral/ark7128): make the input channel a Kconfig o)
