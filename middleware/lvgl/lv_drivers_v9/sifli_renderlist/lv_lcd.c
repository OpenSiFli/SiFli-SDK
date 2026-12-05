/*
 * SPDX-FileCopyrightText: 2019-2022 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "lvgl.h"
#include "board.h"
#include "drv_lcd.h"
#include "log.h"
#include "bf0_pm.h"
#include "section.h"
#include "mem_section.h"
#include <string.h>
#ifdef RT_USING_DFS
    #include <dfs_posix.h>
#endif
#include "drv_epic.h"
#include "lvsf_perf.h"

#include "cpu_usage_profiler.h"

#include "lv_display_private.h"
#include "lv_refr_private.h"
#include "lv_draw_epic.h"

#if defined(BSP_USING_LCD_FRAMEBUFFER)
    #include "drv_lcd_fb.h"
#endif

#if (8 != LV_COLOR_DEPTH) && (16 != LV_COLOR_DEPTH) && (24 != LV_COLOR_DEPTH) && (32 != LV_COLOR_DEPTH)
    #error "Unsupported color depth"
#endif

/*LCD resolution can't small than LVGL's*/
#ifdef BSP_USING_LCD
    #if (LV_HOR_RES_MAX>LCD_HOR_RES_MAX)
        #error "LV_HOR_RES_MAX>LCD_HOR_RES_MAX, Select right LCD please!"
    #endif

    #if (LV_VER_RES_MAX>LCD_VER_RES_MAX)
        #error "LV_VER_RES_MAX>LCD_VER_RES_MAX, Select right LCD please!"
    #endif
#endif /* BSP_USING_LCD */

#if defined(LV_FB_TWO_SCREEN_SIZE) || defined(LV_FB_ONE_SCREEN_SIZE)
    #define LV_FB_LINE_NUM LV_VER_RES_MAX
#endif /* LV_FB_TWO_SCREEN_SIZE || LV_FB_ONE_SCREEN_SIZE*/
#if defined(LV_FB_ONE_SCREEN_SIZE) && defined(LCD_FB_USING_NONE)
    #error "Not supported on v9 now!"
#endif
#if !defined(LV_FB_TWO_NOT_SCREEN_SIZE) && !defined(LV_FB_TWO_SCREEN_SIZE)
    #error "LV_FB_TWO_xxx must be selected for EPIC render-list mode"
#endif


#define LCD_FLUSH_EXP_MS   (5000)

#ifdef FRAME_BUFFER_IN_PSRAM
    #define FRAME_BUFFER_BSS_SECT_BEGIN(frambuf) L2_NON_RET_BSS_SECT_BEGIN(frambuf)
    #define FRAME_BUFFER_BSS_SECT_END L2_NON_RET_BSS_SECT_END
    #define FRAME_BUFFER_BSS_SECT(frambuf, var) L2_NON_RET_BSS_SECT(frambuf, var)
#else
    #define FRAME_BUFFER_BSS_SECT_BEGIN(frambuf) L1_NON_RET_BSS_SECT_BEGIN(frambuf)
    #define FRAME_BUFFER_BSS_SECT_END L1_NON_RET_BSS_SECT_END
    #define FRAME_BUFFER_BSS_SECT(frambuf, var) L1_NON_RET_BSS_SECT(frambuf, var)
#endif

extern void perf_monitor(lv_display_t *disp_drv, uint32_t time, uint32_t px);
#ifdef LV_USE_LVSF
    #define debug_lcd_flush_start(x1, y1, x2, y2)  LV_DEBUG_LCD_FLUSH_START(x1, y1, x2, y2)
    #define debug_lcd_flush_end()                  LV_DEBUG_LCD_FLUSH_STOP()
#else
    #define debug_lcd_flush_start(x1, y1, x2, y2)
    #define debug_lcd_flush_end()
#endif

static rt_device_t device;
static struct rt_device_graphic_info info;
struct rt_semaphore lcd_sema;
static lv_display_t *disp;

#if (LV_COLOR_DEPTH == 8)
    typedef uint8_t lv_fb_color_t;
#elif (LV_COLOR_DEPTH == 24)
    typedef lv_color_t lv_fb_color_t;
#elif (LV_COLOR_DEPTH == 16)
    typedef lv_color16_t lv_fb_color_t;
#elif (LV_COLOR_DEPTH == 32)
    typedef lv_color32_t lv_fb_color_t;
#endif

/**************************************************
   1. Defination of LVGL buffer(s) on SRAM
****************************************************/
FRAME_BUFFER_BSS_SECT_BEGIN(frambuf)
FRAME_BUFFER_BSS_SECT(frambuf, ALIGN(FB_ALIGN_BYTE) static lv_fb_color_t  buf1_1[FB_ALIGNED_HOR_RES * LV_FB_LINE_NUM]);
#if defined(LV_FB_TWO_NOT_SCREEN_SIZE) || defined(LV_FB_TWO_SCREEN_SIZE)
    FRAME_BUFFER_BSS_SECT(frambuf, ALIGN(FB_ALIGN_BYTE) static lv_fb_color_t  buf1_2[FB_ALIGNED_HOR_RES * LV_FB_LINE_NUM]);
#endif
FRAME_BUFFER_BSS_SECT_END

/**************************************************
   2. Defination of LCD buffer(s) on PSRAM
****************************************************/
#ifdef LCD_FB_USING_AUTO
    #if (LV_COLOR_DEPTH == 8) || (LV_COLOR_DEPTH == 32)
        #if defined(BSP_USING_RAMLESS_LCD)
            #define LCD_FB_USING_TWO_UNCOMPRESSED
        #else
            #define LCD_FB_USING_ONE_UNCOMPRESSED
        #endif
    #elif defined(BSP_USING_RAMLESS_LCD) && defined(DRV_LCD_COMPRESSED_BUF_AVALIABLE)
        #define LCD_FB_USING_TWO_COMPRESSED
    #elif defined(BSP_USING_RAMLESS_LCD) && !defined(DRV_LCD_COMPRESSED_BUF_AVALIABLE)
        #define LCD_FB_USING_TWO_UNCOMPRESSED
    #elif !defined(BSP_USING_RAMLESS_LCD) && defined(DRV_LCD_COMPRESSED_BUF_AVALIABLE)
        #define LCD_FB_USING_ONE_COMPRESSED
    #elif !defined(BSP_USING_RAMLESS_LCD) && !defined(DRV_LCD_COMPRESSED_BUF_AVALIABLE)
        #define LCD_FB_USING_ONE_UNCOMPRESSED
    #endif
#endif

#ifdef LCD_FB_USING_NONE
    #if defined(LV_FB_ONE_SCREEN_SIZE)
        #define FB_LINE_SIZE FB_ALIGNED_HOR_RES
        #define FB_TYPE      lv_fb_color_t

        #undef get_draw_buf
        #define get_draw_buf()  (&buf1_1[0])
    #endif
#else
    #if defined(LCD_FB_USING_ONE_UNCOMPRESSED) || defined(LCD_FB_USING_TWO_UNCOMPRESSED)
        #define FB_LINE_SIZE FB_ALIGNED_HOR_RES
        #define FB_TYPE      lv_fb_color_t

    #elif defined(LCD_FB_USING_ONE_COMPRESSED) || defined(LCD_FB_USING_TWO_COMPRESSED)
        #define FB_TYPE      uint32_t
        #if (LV_COLOR_DEPTH == 24)
            #define FB_CMPR_RATE 3
            #define FB_LINE_SIZE TARGET_SIZE_TO_CMPR_WORDS(CMPR_3_RGB888_TGT_SIZE(RT_ALIGN(LV_HOR_RES_MAX*3, 4)/4))
        #elif (LV_COLOR_DEPTH == 16)
            #define FB_CMPR_RATE 1
            #define FB_LINE_SIZE TARGET_SIZE_TO_CMPR_WORDS(CMPR_1_RGB565_TGT_SIZE(RT_ALIGN(LV_HOR_RES_MAX*2, 4)/4))
        #else
            #error "Compressed LCD framebuffer is only supported for 16-bit and 24-bit LV_COLOR_DEPTH"
        #endif
    #endif

    L2_NON_RET_BSS_SECT_BEGIN(frambuf)
    L2_NON_RET_BSS_SECT(frambuf, ALIGN(64) static FB_TYPE buf2_1[FB_LINE_SIZE * LV_VER_RES_MAX]);
    L2_NON_RET_BSS_SECT_END

    #if defined(LCD_FB_USING_TWO_UNCOMPRESSED)||defined(LCD_FB_USING_TWO_COMPRESSED)
        L2_NON_RET_BSS_SECT_BEGIN(frambuf)
        L2_NON_RET_BSS_SECT(frambuf, ALIGN(64) static FB_TYPE buf2_2[FB_LINE_SIZE * LV_VER_RES_MAX]);
        L2_NON_RET_BSS_SECT_END

        static FB_TYPE *using_buf;
        #undef get_draw_buf
        #define get_draw_buf()  ((using_buf == &buf2_1[0]) ? &buf2_2[0] : &buf2_1[0])
        #define switch_draw_buf()  (using_buf = get_draw_buf())
    #else
        #undef get_draw_buf
        #define get_draw_buf()  (&buf2_1[0])
    #endif
#endif

static void dummy_func2(void)
{
};

static void dummy_func3(void)
{
}

#ifdef BSP_USING_LCD_FRAMEBUFFER
static void update_fb(void)
{
    lcd_fb_desc_t fb_dsc;
    uint16_t cf;

    if (8 == LV_COLOR_DEPTH)
        cf = RTGRAPHIC_PIXEL_FORMAT_L8;
    else if (16 == LV_COLOR_DEPTH)
        cf = RTGRAPHIC_PIXEL_FORMAT_RGB565;
    else if (24 == LV_COLOR_DEPTH)
        cf = RTGRAPHIC_PIXEL_FORMAT_RGB888;
    else if (32 == LV_COLOR_DEPTH)
        cf = RTGRAPHIC_PIXEL_FORMAT_ARGB888;
    else
    {
        RT_ASSERT(0);
    }

    fb_dsc.area.x0 = disp->offset_x;
    fb_dsc.area.y0 = disp->offset_y;
    fb_dsc.area.x1 = disp->offset_x + disp->hor_res - 1;
    fb_dsc.area.y1 = disp->offset_y + disp->ver_res - 1;
    fb_dsc.p_data = (uint8_t *)get_draw_buf();
#ifdef FB_CMPR_RATE
    fb_dsc.cmpr_rate = FB_CMPR_RATE;
#else
    fb_dsc.cmpr_rate = 0;
#endif
    fb_dsc.line_bytes = FB_LINE_SIZE * sizeof(FB_TYPE);
    fb_dsc.format = cf;
    drv_lcd_fb_set(&fb_dsc);
}
#endif

static void rounder_cb(lv_event_t *e)
{
    lv_area_t *area = lv_event_get_param(e);
    uint32_t align_size = (info.draw_align != 0) ? info.draw_align : 1;

    area->x1 = RT_ALIGN_DOWN(area->x1, align_size);
    area->x2 = RT_ALIGN(area->x2 + 1, align_size) - 1;

    area->y1 = RT_ALIGN_DOWN(area->y1, align_size);
    area->y2 = RT_ALIGN(area->y2 + 1, align_size) - 1;

#if defined(FB_CMPR_RATE) || defined(LV_USE_PARTIAL_REFRESH)
    area->x1 = 0;
    area->x2 = LV_HOR_RES_MAX - 1;
#endif

}

#ifdef LV_USE_PARTIAL_REFRESH
static lv_area_t previous_dirty_area;
static bool previous_dirty_valid;
static lv_obj_t *previous_screen;

/* Called at RENDER_START, after layout invalidations and LVGL area joining.
 * Submit one bounding area per EPIC list. The default copy path requires a
 * full-width band.
 */
static void prepare_partial_refresh(void)
{
    lv_area_t current;
    bool valid = false;
    for (uint32_t i = 0; i < disp->inv_p; ++i)
    {
        if (disp->inv_area_joined[i]) continue;
        if (!valid) current = disp->inv_areas[i];
        else lv_area_join(&current, &current, &disp->inv_areas[i]);
        valid = true;
    }
    if (!valid) return;

    if (!previous_dirty_valid || previous_screen != disp->act_scr || disp->prev_scr ||
            drv_epic_get_rotation() != DRV_EPIC_ROT_NONE)
    {
        current = (lv_area_t){0, 0, disp->hor_res - 1, disp->ver_res - 1};
    }
    current.x1 = 0;
    current.x2 = disp->hor_res - 1;

    lv_area_t redraw = current;
#if defined(LCD_FB_USING_TWO_COMPRESSED) || defined(LCD_FB_USING_TWO_UNCOMPRESSED)
    /* The alternating back buffer missed the previous logical update.
     * Save CURRENT, not the expanded redraw, otherwise the initial full-screen
     * area would remain in the history forever. FIFO submission preserves order.
     */
    if (previous_dirty_valid) lv_area_join(&redraw, &redraw, &previous_dirty_area);
#endif
    previous_dirty_area = current;
    previous_dirty_valid = true;
    previous_screen = disp->act_scr;
    disp->inv_areas[0] = redraw;
    disp->inv_area_joined[0] = 0;
    disp->inv_p = 1;
}
#endif

static void render_start(lv_event_t *e)
{
#ifdef LV_USE_PARTIAL_REFRESH
    prepare_partial_refresh();
#else
#if defined(LCD_FB_USING_TWO_COMPRESSED)||defined(LCD_FB_USING_TWO_UNCOMPRESSED)
    if (disp->inv_p > 0)
    {
        const lv_area_t scr_area = { 0, 0, LV_HOR_RES_MAX - 1, LV_VER_RES_MAX - 1};
        lv_inv_area(disp, &scr_area);
    }
#endif
#endif

    int ret = render_list_create_main_frame(disp);
    LV_UNUSED(ret);

}

static void wait_flush_done(lv_display_t *disp_drv)
{
    rt_err_t err;
    err = rt_sem_take(&lcd_sema, rt_tick_from_millisecond(LCD_FLUSH_EXP_MS));
    RT_ASSERT(RT_EOK == err);
    err = rt_sem_release(&lcd_sema);
    RT_ASSERT(RT_EOK == err);
}

#ifdef BSP_USING_LCD_FRAMEBUFFER
#if defined(LCD_FB_USING_TWO_COMPRESSED)||defined(LCD_FB_USING_TWO_UNCOMPRESSED)
/* Set when the LAST partition of a frame is sent, so its flush-completion
   switches the draw buffer (mirrors the v8 driver): the next frame then renders
   into the freed buffer instead of the one just sent, avoiding the scanline wait. */
static volatile uint8_t pending_switch_draw_buf;
#endif
static void lcd_flush_done(lcd_fb_desc_t *fb_desc)
{
    LV_UNUSED(fb_desc);
    rt_err_t err;

#if defined(LCD_FB_USING_TWO_COMPRESSED)||defined(LCD_FB_USING_TWO_UNCOMPRESSED)
    if (pending_switch_draw_buf)
    {
        pending_switch_draw_buf = 0;
        /* Switch BEFORE releasing lcd_sema so the next frame (unblocked from
           wait_flush_done) renders into the freed back buffer, not the one just sent. */
        switch_draw_buf();
        update_fb();
    }
#endif

    err = rt_sem_release(&lcd_sema);
    RT_ASSERT(RT_EOK == err);
}
#else
static rt_err_t lcd_flush_done(rt_device_t dev, void *buffer)
{
    LV_UNUSED(dev);
    LV_UNUSED(buffer);
    debug_lcd_flush_end();

    rt_err_t err;
    err = rt_sem_release(&lcd_sema);
    RT_ASSERT(RT_EOK == err);

    return RT_EOK;
}

#endif

uint8_t drv_gpu_is_cached_ram(uint32_t start, uint32_t len)
{
#ifndef FRAME_BUFFER_IN_PSRAM
    uint32_t buf1_start = (uint32_t)&buf1_1[0];
    if ((start >= buf1_start) && ((start - buf1_start) <= sizeof(buf1_1)) &&
        (len <= (sizeof(buf1_1) - (start - buf1_start))))
    {
        return 0;
    }
#if defined(LV_FB_TWO_NOT_SCREEN_SIZE) || defined(LV_FB_TWO_SCREEN_SIZE)
    uint32_t buf2_start = (uint32_t)&buf1_2[0];
    if ((start >= buf2_start) && ((start - buf2_start) <= sizeof(buf1_2)) &&
        (len <= (sizeof(buf1_2) - (start - buf2_start))))
    {
        return 0;
    }
#endif
#endif
#ifndef LCD_FB_USING_NONE
    uint32_t uncached_start, uncached_end;

    uncached_start = (uint32_t)&buf2_1[0];
    uncached_end = uncached_start + sizeof(buf2_1);
    if ((start >= uncached_start) && (start + len <= uncached_end))
    {
        return 0;
    }

#if defined(switch_draw_buf)
    uncached_start = (uint32_t)&buf2_2[0];
    uncached_end = uncached_start + sizeof(buf2_2);
    if ((start >= uncached_start) && (start + len <= uncached_end))
    {
        return 0;
    }
#endif
#endif

    return 1;
}

void main_frame_render_done_callback(drv_epic_render_list_t rl, EPIC_LayerConfigTypeDef *p_dst, void *usr_data, uint32_t last)
{
    lv_display_t *disp = (lv_display_t *)usr_data;
    LV_UNUSED(disp);

    if (p_dst)
    {
        LCD_AreaDef flush_area = {
            .x0 = p_dst->x_offset,
            .x1 = p_dst->x_offset + p_dst->width - 1,
            .y0 = p_dst->y_offset,
            .y1 = p_dst->y_offset + p_dst->height - 1
        };

        if (!(flush_area.x0 > flush_area.x1 || flush_area.y0 > flush_area.y1))
        {
            rt_err_t err = rt_sem_take(&lcd_sema, rt_tick_from_millisecond(LCD_FLUSH_EXP_MS));
            if (err == RT_EOK)
            {
                if (device)
                {
#ifdef BSP_USING_LCD_FRAMEBUFFER
#if defined(LCD_FB_USING_TWO_COMPRESSED)||defined(LCD_FB_USING_TWO_UNCOMPRESSED)
                    /* Last partition: request the draw-buffer switch to happen
                       when this send completes (in lcd_flush_done). */
                    if (last)
                        pending_switch_draw_buf = 1;
#endif
                    drv_lcd_fb_write_send(&flush_area, &flush_area, (uint8_t *)p_dst->data, lcd_flush_done, last);
#else
                    debug_lcd_flush_start(flush_area.x0, flush_area.y0, flush_area.x1, flush_area.y1);
                    rt_device_set_tx_complete(device, lcd_flush_done);
                    rt_graphix_ops(device)->set_window(flush_area.x0, flush_area.y0, flush_area.x1, flush_area.y1);
                    rt_graphix_ops(device)->draw_rect_async((const char *)p_dst->data,
                                                            flush_area.x0, flush_area.y0,
                                                            flush_area.x1, flush_area.y1);
#endif
                }
                else
                {
                    rt_sem_release(&lcd_sema);
                    LV_LOG_ERROR("EPIC: LCD device is NULL in render-list callback\n");
                }
            }
            else
            {
                LV_LOG_ERROR("EPIC: Failed to take LCD semaphore in render-list callback, err=%d\n", err);
            }
        }
    }

    if (last && rl)
    {
        render_list_release_by_handle(rl);
    }

}

static void lcd_flush(lv_display_t *disp_drv, const lv_area_t *refresh_area, uint8_t *color_p)
{
    (void)color_p;

    render_list_submit_main_frame();

    if ((refresh_area->x1 > refresh_area->x2) || (refresh_area->y1 > refresh_area->y2))
    {
        lv_disp_flush_ready(disp_drv);
        return;
    }
    else
    {
        lv_display_flush_ready(disp_drv);
    }

}

void *get_disp_buf(uint32_t size)
{
    lv_display_t *disp = lv_display_get_default();
    if (!disp)
    {
        LOG_E("Display not initialized");
        return NULL;
    }

    if (size <= sizeof(buf1_1))
    {
        return (void *)buf1_1;
    }

    if (size <= (sizeof(buf1_1) + sizeof(buf1_2))
            && (((uintptr_t)&buf1_1[0]) + sizeof(buf1_1) == (uintptr_t)&buf1_2[0]))
    {
        return (void *)buf1_1;
    }

    LOG_W("No suitable real render buffer found for size: %u", size);
    return NULL;
}

void lv_lcd_init(const char *name)
{
    uint16_t cf;
    uint32_t i;

    device = rt_device_find(name);
    RT_ASSERT(device != RT_NULL);

    if (rt_device_open(device, RT_DEVICE_OFLAG_RDWR) == RT_EOK)
    {
        rt_device_control(device, RTGRAPHIC_CTRL_GET_INFO, &info);
    }

    if ((info.bits_per_pixel != LV_COLOR_DEPTH) && (info.bits_per_pixel != 32 && LV_COLOR_DEPTH != 24))
    {
        rt_kprintf("Warning: framebuffer color depth(%d) mismatch! (Should match with LV_COLOR_DEPTH)\n",
                   info.bits_per_pixel);
    }

    if (8 == LV_COLOR_DEPTH)
        cf = RTGRAPHIC_PIXEL_FORMAT_L8;
    else if (16 == LV_COLOR_DEPTH)
        cf = RTGRAPHIC_PIXEL_FORMAT_RGB565;
    else if (24 == LV_COLOR_DEPTH)
        cf = RTGRAPHIC_PIXEL_FORMAT_RGB888;
    else if (32 == LV_COLOR_DEPTH)
        cf = RTGRAPHIC_PIXEL_FORMAT_ARGB888;
    else
    {
        RT_ASSERT(0);
    }

    rt_device_control(device, RTGRAPHIC_CTRL_SET_BUF_FORMAT, &cf);

    disp = lv_display_create(LV_HOR_RES_MAX, LV_VER_RES_MAX);
    if (disp == NULL)
    {
        RT_ASSERT(0);
    }

    static lv_draw_buf_t draw_buf;
    const uint32_t rl_buf_stride = LV_HOR_RES_MAX * (LV_COLOR_DEPTH >> 3);
    const uint32_t rl_buf_size = LV_HOR_RES_MAX * LV_VER_RES_MAX * (LV_COLOR_DEPTH >> 3);

    lv_draw_buf_init(&draw_buf, LV_HOR_RES_MAX, LV_VER_RES_MAX,
                     LV_COLOR_FORMAT_NATIVE,
                     rl_buf_stride,
                     (void *)0xCCCCCCC0, rl_buf_size);

    drv_epic_setup_render_buffer((uint8_t *)buf1_1, (uint8_t *)buf1_2, sizeof(buf1_1));

    rt_sem_init(&lcd_sema, "lv_lcd", 1, RT_IPC_FLAG_FIFO);
    lv_display_set_draw_buffers(disp, &draw_buf, NULL);

#ifdef LV_USE_PARTIAL_REFRESH
    /* One virtual full-screen descriptor preserves absolute OP coordinates.
     * The hardware still renders into the existing two partial buffers.
     */
    lv_display_set_render_mode(disp, LV_DISPLAY_RENDER_MODE_DIRECT);
#else
    lv_display_set_render_mode(disp, LV_DISPLAY_RENDER_MODE_FULL);
#endif

    uint32_t align_size = (info.draw_align != 0) ? info.draw_align : 1;
    int32_t offset_x = 0;
    int32_t offset_y = 0;

    if (LV_HOR_RES_MAX < info.width)
    {
        offset_x = RT_ALIGN_DOWN((info.width - LV_HOR_RES_MAX) / 2, align_size);
    }

    if (LV_VER_RES_MAX < info.height)
    {
        offset_y = RT_ALIGN_DOWN((info.height - LV_VER_RES_MAX) / 2, align_size);
    }
    lv_display_set_offset(disp, offset_x, offset_y);
    lv_display_set_flush_cb(disp, lcd_flush);
    lv_display_set_flush_wait_cb(disp, wait_flush_done);
    lv_display_add_event_cb(disp, rounder_cb, LV_EVENT_INVALIDATE_AREA, &info);
#ifdef LV_USE_PARTIAL_REFRESH
    lv_display_add_event_cb(disp, render_start, LV_EVENT_RENDER_START, NULL);
#else
    lv_display_add_event_cb(disp, render_start, LV_EVENT_REFR_START, NULL);
#endif

    lv_display_set_driver_data(disp, device);
    render_list_set_display_pixel_align(disp, align_size);

#ifdef BSP_USING_LCD_FRAMEBUFFER
    drv_lcd_fb_init(name);
    update_fb();
#endif

}

bool lv_refreshing_done(void)
{
    bool lcd_drawing;
    rt_device_control(device, RTGRAPHIC_CTRL_GET_BUSY, &lcd_drawing);
    if (lcd_drawing) return false;

    if (drv_epic_is_busy())
    {
        return false;
    }

    return true;
}
