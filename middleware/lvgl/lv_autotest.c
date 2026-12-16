/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <rtthread.h>
#include <rthw.h>
#include <errno.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rtconfig.h"

#ifdef LVGL_USING_AUTOTEST

#include "littlevgl2rtt.h"
#include "lvgl.h"
#include "app_mem.h"
#include "lv_autotest.h"

#ifdef RT_USING_PM
    #include <drivers/pm.h>
#endif

#ifdef RT_USING_FINSH
    #include <finsh.h>
#endif

#if !defined(BSP_USING_PC_SIMULATOR) && !defined(_MSC_VER)
    #include "bf0_hal.h"
#endif

#if defined(BSP_USING_EPIC) || (defined(LV_USE_GPU) && (1 == LV_USE_GPU))
    #include "drv_epic.h"
#endif

#ifdef LVGL_V9
    #if LV_USE_SNAPSHOT
        #include "lv_draw_private.h"
        #include "lv_obj_draw_private.h"
        #include "lv_refr_private.h"
        #include "lv_display_private.h"
        #include "lv_obj_private.h"
        #include "lv_snapshot.h"
    #endif
#else
    #if LV_USE_SNAPSHOT
        #include "lv_snapshot.h"
    #endif
#endif

/* Cross-version compatibility macros for LVGL v8 and v9 */
#ifdef LVGL_V9
    #define AT_SCR_ACT()                lv_screen_active()
    #define AT_LAYER_TOP()              lv_layer_top()
    #define AT_INDEV_PRESSED            LV_INDEV_STATE_PRESSED
    #define AT_INDEV_RELEASED           LV_INDEV_STATE_RELEASED
    #define AT_OBJ_GET_CHILD_CNT(obj)   lv_obj_get_child_count(obj)
    typedef lv_indev_t                  at_indev_cb_arg_t;
    typedef lv_indev_read_cb_t          at_indev_read_fn_t;
#else
    #define AT_SCR_ACT()                lv_scr_act()
    #define AT_LAYER_TOP()              lv_layer_top()
    #define AT_INDEV_PRESSED            LV_INDEV_STATE_PR
    #define AT_INDEV_RELEASED           LV_INDEV_STATE_REL
    #define AT_OBJ_GET_CHILD_CNT(obj)   lv_obj_get_child_cnt(obj)
    typedef lv_indev_drv_t              at_indev_cb_arg_t;
    typedef void (*at_indev_read_fn_t)(struct _lv_indev_drv_t *drv, lv_indev_data_t *data);
#endif

#ifdef MSH_CMD_EXPORT_REL
    #define AT_MSH_EXPORT(cmd, desc)    MSH_CMD_EXPORT_REL(cmd, cmd, desc)
#elif defined(RT_USING_FINSH)
    #define AT_MSH_EXPORT(cmd, desc)    MSH_CMD_EXPORT(cmd, desc)
#else
    #define AT_MSH_EXPORT(cmd, desc)
#endif

#define AT_INPUT_QUEUE_CAP              16U
#define AT_MAX_WRAPPED_INDEVS           8U
#define AT_SERVICE_PERIOD_MS            20U
#define AT_QUERY_TIMEOUT_MS             10000U
#define AT_SNAP_TIMEOUT_MS              120000U
#define AT_NODE_TEXT_INLINE_MAX         32U
#define AT_NODE_PREFIX_MAX              16U
#define AT_B64_LINE_CHARS               72U
#define AT_SNAP_FALLBACK_STRIP_ROWS     16

enum lv_autotest_input_kind
{
    AT_INPUT_NONE = 0,                  /**< Idle input slot */
    AT_INPUT_TAP,                       /**< Touch tap or long press */
    AT_INPUT_SWIPE,                     /**< Linearly interpolated swipe or drag */
    AT_INPUT_KEY,                       /**< Keypad key press and release */
    AT_INPUT_ENC                        /**< Encoder step rotation */
};

struct lv_autotest_input_cmd
{
    uint32_t id;                        /**< Monotonic input event identifier */
    uint8_t kind;                       /**< Event kind from lv_autotest_input_kind */
    int16_t x1;                         /**< Start logical X coordinate */
    int16_t y1;                         /**< Start logical Y coordinate */
    int16_t x2;                         /**< End logical X coordinate */
    int16_t y2;                         /**< End logical Y coordinate */
    uint16_t dur_ms;                    /**< Gesture or press duration in ms */
    uint16_t steps;                     /**< Optional discrete interpolation steps */
    uint16_t hold_ms;                   /**< Pre-release hold duration at end point */
    uint32_t key;                       /**< LVGL keycode for keypad injection */
    int16_t enc_steps;                  /**< Signed step delta for encoder injection */
};

enum lv_autotest_pointer_phase
{
    AT_PTR_IDLE = 0,                    /**< Waiting for queued pointer commands */
    AT_PTR_ACTIVE,                      /**< Reporting pressed coordinates */
    AT_PTR_RELEASE                      /**< Reporting final release coordinate */
};

enum lv_autotest_key_phase
{
    AT_KEY_IDLE = 0,                    /**< Waiting for queued keypad commands */
    AT_KEY_ACTIVE,                      /**< Reporting key pressed */
    AT_KEY_RELEASE                      /**< Reporting key released */
};

enum lv_autotest_query_kind
{
    AT_QUERY_NONE = 0,                  /**< No pending synchronous query */
    AT_QUERY_TREE,                      /**< Dump visible widget hierarchy */
    AT_QUERY_STATS,                     /**< Dump cumulative render statistics */
    AT_QUERY_SNAP                       /**< Capture and stream RGB565 snapshot */
};

struct lv_autotest_wrapped_indev
{
    lv_indev_t *indev;                  /**< Registered LVGL input device */
    at_indev_cb_arg_t *cb_key;          /**< Callback first argument key */
    at_indev_read_fn_t orig_cb;         /**< Original hardware read callback */
    lv_indev_type_t type;               /**< Input device type */
};

struct lv_autotest_snap_stream
{
    uint32_t raw_crc32;                 /**< IEEE 802.3 CRC32 over raw RGB565 bytes */
    uint32_t enc_bytes;                 /**< Total compressed PackBits16 byte count */
    uint32_t b64_lines;                 /**< Number of @S: lines emitted so far */
    uint8_t b64_tail[3];                /**< Pending 0..2 bytes awaiting Base64 group */
    uint8_t b64_tail_len;               /**< Valid byte count in b64_tail */
    char line_buf[AT_B64_LINE_CHARS + 8]; /**< Current @S: output line buffer */
    uint8_t line_pos;                   /**< Write cursor inside line_buf */
};

struct lv_autotest_snap_req
{
    int16_t x;                          /**< Requested ROI left coordinate */
    int16_t y;                          /**< Requested ROI top coordinate */
    int16_t w;                          /**< Requested ROI width */
    int16_t h;                          /**< Requested ROI height */
    bool has_roi;                       /**< Whether ROI arguments were supplied */
};

static bool s_initialized = false;
#ifdef RT_USING_PM
static bool s_pm_idle_locked = false;
#endif
static rt_thread_t s_lvgl_thread = RT_NULL;
static struct rt_mutex s_query_lock;
static struct rt_semaphore s_query_done;
static volatile uint8_t s_query_kind = AT_QUERY_NONE;
static volatile bool s_query_busy = false;
static volatile uint32_t s_query_req_seq = 0;
static volatile uint32_t s_query_done_seq = 0;
static int16_t s_snap_req_x = 0;
static int16_t s_snap_req_y = 0;
static int16_t s_snap_req_w = 0;
static int16_t s_snap_req_h = 0;
static bool s_snap_has_roi = false;

static struct lv_autotest_input_cmd s_input_ring[AT_INPUT_QUEUE_CAP];
static volatile uint8_t s_ring_head = 0;
static volatile uint8_t s_ring_tail = 0;
static volatile uint8_t s_ring_count = 0;
static volatile uint32_t s_next_input_id = 0;

static struct lv_autotest_wrapped_indev s_wrapped[AT_MAX_WRAPPED_INDEVS];
static uint8_t s_wrapped_count = 0;
#ifndef LVGL_V9
static lv_indev_drv_t s_virt_ptr_drv;
static lv_indev_drv_t s_virt_key_drv;
static lv_indev_drv_t s_virt_enc_drv;
#endif

static uint8_t s_ptr_phase = AT_PTR_IDLE;
static struct lv_autotest_input_cmd s_ptr_cur;
static uint32_t s_ptr_start_tick = 0;
static bool s_ptr_sent_press = false;
static bool s_phys_quarantine = false;

static uint8_t s_key_phase = AT_KEY_IDLE;
static struct lv_autotest_input_cmd s_key_cur;
static uint32_t s_key_start_tick = 0;
static bool s_key_sent_press = false;

static volatile uint32_t s_render_frames = 0;
static volatile uint32_t s_render_pixels = 0;
static volatile uint32_t s_last_refr_tick = 0;
#ifdef LVGL_V9
static lv_display_t *s_hooked_disp = NULL;
#else
static void (*s_orig_monitor_cb)(struct _lv_disp_drv_t *disp_drv, uint32_t time, uint32_t px) = NULL;
#endif

static const char s_b64_table[] =
    "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

/**
 * @brief    Compute IEEE 802.3 CRC32 incrementally without a 1 KB lookup table.
 *
 * @param    crc is the running CRC32 state (initialize with 0xFFFFFFFFU).
 *
 * @param    data points to the input byte buffer.
 *
 * @param    len is the number of bytes to process.
 *
 * @return   Updated running CRC32 state (XOR with 0xFFFFFFFFU to finalize).
 */
static uint32_t _crc32_update(uint32_t crc, const uint8_t *data, size_t len)
{
    size_t i;
    uint8_t bit;

    for (i = 0; i < len; i++)
    {
        crc ^= (uint32_t)data[i];
        for (bit = 0; bit < 8U; bit++)
        {
            if (crc & 1U)
            {
                crc = (crc >> 1) ^ 0xEDB88320U;
            }
            else
            {
                crc >>= 1;
            }
        }
    }
    return crc;
}

/**
 * @brief    Compute 32-bit FNV-1a hash over a NUL-terminated string.
 *
 * @param    str points to the UTF-8 string.
 *
 * @param    out_len receives the byte length of str.
 *
 * @return   32-bit FNV-1a hash value.
 */
static uint32_t _fnv1a_str(const char *str, uint32_t *out_len)
{
    uint32_t hash = 0x811C9DC5U;
    uint32_t len = 0;

    if (str != NULL)
    {
        while (str[len] != '\0')
        {
            hash ^= (uint8_t)str[len];
            hash *= 0x01000193U;
            len++;
        }
    }
    if (out_len != NULL)
    {
        *out_len = len;
    }
    return hash;
}

/**
 * @brief    Intersect two rectangles and indicate whether the result is non-empty.
 *
 * @param    dst receives the intersected area.
 *
 * @param    a is the first rectangle.
 *
 * @param    b is the second rectangle.
 *
 * @return   true if the intersection contains at least one pixel, false otherwise.
 */
static bool _intersect_area(lv_area_t *dst, const lv_area_t *a, const lv_area_t *b)
{
    dst->x1 = (a->x1 > b->x1) ? a->x1 : b->x1;
    dst->y1 = (a->y1 > b->y1) ? a->y1 : b->y1;
    dst->x2 = (a->x2 < b->x2) ? a->x2 : b->x2;
    dst->y2 = (a->y2 < b->y2) ? a->y2 : b->y2;
    return (dst->x1 <= dst->x2) && (dst->y1 <= dst->y2);
}

/**
 * @brief    Query logical screen width, height, and rotation in degrees.
 *
 * @param    out_w receives logical horizontal resolution.
 *
 * @param    out_h receives logical vertical resolution.
 *
 * @param    out_rot_deg receives rotation degrees (0, 90, 180, or 270).
 */
static void _get_display_geometry(int32_t *out_w, int32_t *out_h, int32_t *out_rot_deg)
{
    int32_t w = 0;
    int32_t h = 0;
    int32_t rot_deg = 0;

#ifdef LVGL_V9
    lv_display_t *disp = lv_display_get_default();
    if (disp != NULL)
    {
        lv_display_rotation_t rot = lv_display_get_rotation(disp);
        w = lv_display_get_horizontal_resolution(disp);
        h = lv_display_get_vertical_resolution(disp);
        if (rot == LV_DISPLAY_ROTATION_90)
        {
            rot_deg = 90;
        }
        else if (rot == LV_DISPLAY_ROTATION_180)
        {
            rot_deg = 180;
        }
        else if (rot == LV_DISPLAY_ROTATION_270)
        {
            rot_deg = 270;
        }
    }
#else
    lv_disp_t *disp = lv_disp_get_default();
    if (disp != NULL)
    {
        lv_disp_rot_t rot = lv_disp_get_rotation(disp);
        w = (int32_t)lv_disp_get_hor_res(disp);
        h = (int32_t)lv_disp_get_ver_res(disp);
        if (rot == LV_DISP_ROT_90)
        {
            rot_deg = 90;
        }
        else if (rot == LV_DISP_ROT_180)
        {
            rot_deg = 180;
        }
        else if (rot == LV_DISP_ROT_270)
        {
            rot_deg = 270;
        }
    }
#endif

    if (out_w != NULL)
    {
        *out_w = w;
    }
    if (out_h != NULL)
    {
        *out_h = h;
    }
    if (out_rot_deg != NULL)
    {
        *out_rot_deg = rot_deg;
    }
}

/**
 * @brief    Convert logical screen coordinates into raw panel coordinates expected
 *           by LVGL's indev_pointer_proc() rotation transform.
 *
 * @param    log_x is the logical X coordinate.
 *
 * @param    log_y is the logical Y coordinate.
 *
 * @param    out_pt receives the raw point to store in lv_indev_data_t.
 */
static void _logical_to_raw_point(int32_t log_x, int32_t log_y, lv_point_t *out_pt)
{
    int32_t log_w = 0;
    int32_t log_h = 0;
    int32_t rot_deg = 0;
    int32_t x_adj = log_x;
    int32_t y_adj = log_y;
    int32_t raw_x = log_x;
    int32_t raw_y = log_y;

    _get_display_geometry(&log_w, &log_h, &rot_deg);
    if (log_w <= 0 || log_h <= 0)
    {
        out_pt->x = (lv_coord_t)log_x;
        out_pt->y = (lv_coord_t)log_y;
        return;
    }

#ifndef LVGL_V9
    {
        lv_disp_t *disp = lv_disp_get_default();
        if (disp != NULL && disp->driver != NULL)
        {
            x_adj += (int32_t)disp->driver->offset_x;
            y_adj += (int32_t)disp->driver->offset_y;
        }
    }
#endif

    if (rot_deg == 90)
    {
        /* raw_w = log_h, raw_h = log_w */
        raw_x = y_adj;
        raw_y = log_w - 1 - x_adj;
    }
    else if (rot_deg == 180)
    {
        raw_x = log_w - 1 - x_adj;
        raw_y = log_h - 1 - y_adj;
    }
    else if (rot_deg == 270)
    {
        /* raw_w = log_h, raw_h = log_w */
        raw_x = log_h - 1 - y_adj;
        raw_y = x_adj;
    }
    else
    {
        raw_x = x_adj;
        raw_y = y_adj;
    }

    out_pt->x = (lv_coord_t)raw_x;
    out_pt->y = (lv_coord_t)raw_y;
}

/**
 * @brief    Enqueue an input command into the interrupt-protected ring buffer.
 *
 * @param    cmd points to the populated command template (id assigned inside).
 *
 * @param    out_id receives the assigned monotonic command ID on success.
 *
 * @return   true if queued, false if the ring buffer is full.
 */
static bool _input_queue_push(const struct lv_autotest_input_cmd *cmd, uint32_t *out_id)
{
    rt_base_t level;
    struct lv_autotest_input_cmd copy;

    level = rt_hw_interrupt_disable();
    if (s_ring_count >= AT_INPUT_QUEUE_CAP)
    {
        rt_hw_interrupt_enable(level);
        return false;
    }

    copy = *cmd;
    s_next_input_id++;
    copy.id = s_next_input_id;
    s_input_ring[s_ring_tail] = copy;
    s_ring_tail = (uint8_t)((s_ring_tail + 1U) % AT_INPUT_QUEUE_CAP);
    s_ring_count++;
    *out_id = copy.id;
    rt_hw_interrupt_enable(level);
    return true;
}

/**
 * @brief    Pop the oldest queued input command matching one or two event kinds.
 *
 * @param    kind_a is the primary event kind to match.
 *
 * @param    kind_b is an optional secondary event kind to match.
 *
 * @param    out_cmd receives the dequeued command.
 *
 * @return   true if a matching command was popped, false otherwise.
 */
static bool _input_queue_pop_kind(uint8_t kind_a, uint8_t kind_b,
                                  struct lv_autotest_input_cmd *out_cmd)
{
    rt_base_t level;
    uint8_t i;
    uint8_t idx;
    uint8_t next_idx;

    level = rt_hw_interrupt_disable();
    for (i = 0; i < s_ring_count; i++)
    {
        idx = (uint8_t)((s_ring_head + i) % AT_INPUT_QUEUE_CAP);
        if (s_input_ring[idx].kind == kind_a || s_input_ring[idx].kind == kind_b)
        {
            *out_cmd = s_input_ring[idx];
            while (i > 0)
            {
                next_idx = (uint8_t)((idx + AT_INPUT_QUEUE_CAP - 1U) % AT_INPUT_QUEUE_CAP);
                s_input_ring[idx] = s_input_ring[next_idx];
                idx = next_idx;
                i--;
            }
            s_ring_head = (uint8_t)((s_ring_head + 1U) % AT_INPUT_QUEUE_CAP);
            s_ring_count--;
            rt_hw_interrupt_enable(level);
            return true;
        }
    }
    rt_hw_interrupt_enable(level);
    return false;
}

/**
 * @brief    Look up the original hardware read callback for a wrapped indev.
 *
 * @param    cb_key is the callback first parameter (lv_indev_t* or lv_indev_drv_t*).
 *
 * @return   Original callback function pointer, or NULL for pure virtual devices.
 */
static at_indev_read_fn_t _find_orig_read_cb(at_indev_cb_arg_t *cb_key)
{
    uint8_t i;

    for (i = 0; i < s_wrapped_count; i++)
    {
        if (s_wrapped[i].cb_key == cb_key)
        {
            return s_wrapped[i].orig_cb;
        }
    }
    return NULL;
}

/**
 * @brief    Ensure keypad and encoder input devices are attached to the default group.
 */
static void _bind_default_groups(void)
{
    lv_group_t *def_grp = lv_group_get_default();
    lv_indev_t *indev;

    if (def_grp == NULL)
    {
        return;
    }

    indev = lv_indev_get_next(NULL);
    while (indev != NULL)
    {
        lv_indev_type_t t = lv_indev_get_type(indev);
        if (t == LV_INDEV_TYPE_KEYPAD || t == LV_INDEV_TYPE_ENCODER)
        {
#ifdef LVGL_V9
            if (lv_indev_get_group(indev) == NULL)
            {
                lv_indev_set_group(indev, def_grp);
            }
#else
            if (indev->group == NULL)
            {
                lv_indev_set_group(indev, def_grp);
            }
#endif
        }
        indev = lv_indev_get_next(indev);
    }
}

/**
 * @brief    Wrapped LVGL pointer read callback with physical quarantine and
 *           linear swipe interpolation.
 *
 * @param    arg is the LVGL input device or driver pointer.
 *
 * @param    data receives the pointer state and coordinates.
 */
static void _autotest_pointer_read_cb(at_indev_cb_arg_t *arg, lv_indev_data_t *data)
{
    at_indev_read_fn_t orig_cb = _find_orig_read_cb(arg);
    lv_indev_data_t phys_data;

    rt_memset(&phys_data, 0, sizeof(phys_data));
    phys_data.state = AT_INDEV_RELEASED;
    if (orig_cb != NULL)
    {
        orig_cb(arg, &phys_data);
    }

    if (s_ptr_phase == AT_PTR_IDLE)
    {
        if (_input_queue_pop_kind(AT_INPUT_TAP, AT_INPUT_SWIPE, &s_ptr_cur))
        {
            s_ptr_phase = AT_PTR_ACTIVE;
            s_ptr_start_tick = lv_tick_get();
            s_ptr_sent_press = false;
            s_phys_quarantine = true;
            rt_kprintf("@IN:START id=%lu kind=%s\n",
                       (unsigned long)s_ptr_cur.id,
                       (s_ptr_cur.kind == AT_INPUT_SWIPE) ? "swipe" : "tap");
        }
    }

    if (s_ptr_phase == AT_PTR_ACTIVE)
    {
        uint32_t elapsed = lv_tick_elaps(s_ptr_start_tick);
        int32_t cur_x = s_ptr_cur.x1;
        int32_t cur_y = s_ptr_cur.y1;
        uint32_t total_ms = (uint32_t)s_ptr_cur.dur_ms + (uint32_t)s_ptr_cur.hold_ms;

        if (s_ptr_cur.kind == AT_INPUT_SWIPE)
        {
            if (s_ptr_cur.dur_ms == 0 || elapsed >= s_ptr_cur.dur_ms)
            {
                cur_x = s_ptr_cur.x2;
                cur_y = s_ptr_cur.y2;
            }
            else
            {
                uint32_t num = elapsed;
                uint32_t den = s_ptr_cur.dur_ms;
                if (s_ptr_cur.steps > 1U)
                {
                    uint32_t step_idx = (elapsed * s_ptr_cur.steps) / s_ptr_cur.dur_ms;
                    if (step_idx > s_ptr_cur.steps)
                    {
                        step_idx = s_ptr_cur.steps;
                    }
                    num = step_idx;
                    den = s_ptr_cur.steps;
                }
                cur_x = s_ptr_cur.x1 + (int32_t)(((int32_t)(s_ptr_cur.x2 - s_ptr_cur.x1) * (int32_t)num) / (int32_t)den);
                cur_y = s_ptr_cur.y1 + (int32_t)(((int32_t)(s_ptr_cur.y2 - s_ptr_cur.y1) * (int32_t)num) / (int32_t)den);
            }
        }

        _logical_to_raw_point(cur_x, cur_y, &data->point);
        data->state = AT_INDEV_PRESSED;
        data->continue_reading = false;

        if (s_ptr_sent_press && elapsed >= total_ms)
        {
            s_ptr_phase = AT_PTR_RELEASE;
        }
        s_ptr_sent_press = true;
        return;
    }

    if (s_ptr_phase == AT_PTR_RELEASE)
    {
        int32_t end_x = (s_ptr_cur.kind == AT_INPUT_SWIPE) ? s_ptr_cur.x2 : s_ptr_cur.x1;
        int32_t end_y = (s_ptr_cur.kind == AT_INPUT_SWIPE) ? s_ptr_cur.y2 : s_ptr_cur.y1;

        _logical_to_raw_point(end_x, end_y, &data->point);
        data->state = AT_INDEV_RELEASED;
        data->continue_reading = false;
        s_ptr_phase = AT_PTR_IDLE;
        rt_kprintf("@IN:END id=%lu status=ok\n", (unsigned long)s_ptr_cur.id);
        return;
    }

    if (s_phys_quarantine)
    {
        if (phys_data.state == AT_INDEV_RELEASED && !phys_data.continue_reading)
        {
            s_phys_quarantine = false;
        }
        data->state = AT_INDEV_RELEASED;
        data->continue_reading = false;
        return;
    }

    if (orig_cb != NULL)
    {
        *data = phys_data;
    }
    else
    {
        data->state = AT_INDEV_RELEASED;
        data->continue_reading = false;
    }
}

/**
 * @brief    Wrapped LVGL keypad read callback for virtual key press injection.
 *
 * @param    arg is the LVGL input device or driver pointer.
 *
 * @param    data receives the keycode and state.
 */
static void _autotest_keypad_read_cb(at_indev_cb_arg_t *arg, lv_indev_data_t *data)
{
    at_indev_read_fn_t orig_cb = _find_orig_read_cb(arg);

    if (s_key_phase == AT_KEY_IDLE)
    {
        if (_input_queue_pop_kind(AT_INPUT_KEY, AT_INPUT_KEY, &s_key_cur))
        {
            _bind_default_groups();
            s_key_phase = AT_KEY_ACTIVE;
            s_key_start_tick = lv_tick_get();
            s_key_sent_press = false;
            rt_kprintf("@IN:START id=%lu kind=key\n", (unsigned long)s_key_cur.id);
        }
    }

    if (s_key_phase != AT_KEY_IDLE)
    {
        if (orig_cb != NULL)
        {
            lv_indev_data_t discard_data;
            rt_memset(&discard_data, 0, sizeof(discard_data));
            discard_data.state = AT_INDEV_RELEASED;
            orig_cb(arg, &discard_data);
        }

        if (s_key_phase == AT_KEY_ACTIVE)
        {
            uint32_t elapsed = lv_tick_elaps(s_key_start_tick);
            data->key = s_key_cur.key;
            data->state = AT_INDEV_PRESSED;
            data->continue_reading = false;
            if (s_key_sent_press && elapsed >= s_key_cur.dur_ms)
            {
                s_key_phase = AT_KEY_RELEASE;
            }
            s_key_sent_press = true;
            return;
        }

        data->key = s_key_cur.key;
        data->state = AT_INDEV_RELEASED;
        data->continue_reading = false;
        s_key_phase = AT_KEY_IDLE;
        rt_kprintf("@IN:END id=%lu status=ok\n", (unsigned long)s_key_cur.id);
        return;
    }

    /* Idle: pass underlying physical keypad events straight through untouched */
    rt_memset(data, 0, sizeof(*data));
    data->state = AT_INDEV_RELEASED;
    if (orig_cb != NULL)
    {
        orig_cb(arg, data);
    }
}

/**
 * @brief    Wrapped LVGL encoder read callback for rotary step injection.
 *
 * @param    arg is the LVGL input device or driver pointer.
 *
 * @param    data receives the encoder step delta.
 */
static void _autotest_encoder_read_cb(at_indev_cb_arg_t *arg, lv_indev_data_t *data)
{
    at_indev_read_fn_t orig_cb = _find_orig_read_cb(arg);
    struct lv_autotest_input_cmd cmd;

    if (_input_queue_pop_kind(AT_INPUT_ENC, AT_INPUT_ENC, &cmd))
    {
        if (orig_cb != NULL)
        {
            lv_indev_data_t discard_data;
            rt_memset(&discard_data, 0, sizeof(discard_data));
            discard_data.state = AT_INDEV_RELEASED;
            orig_cb(arg, &discard_data);
        }
        _bind_default_groups();
        rt_kprintf("@IN:START id=%lu kind=enc\n", (unsigned long)cmd.id);
        data->enc_diff = cmd.enc_steps;
        data->state = AT_INDEV_RELEASED;
        data->continue_reading = false;
        rt_kprintf("@IN:END id=%lu status=ok\n", (unsigned long)cmd.id);
        return;
    }

    /* Idle: pass underlying physical encoder events straight through untouched */
    rt_memset(data, 0, sizeof(*data));
    data->state = AT_INDEV_RELEASED;
    if (orig_cb != NULL)
    {
        orig_cb(arg, data);
    }
}

/**
 * @brief    Check whether an LVGL input device is already wrapped by autotest.
 *
 * @param    indev points to the LVGL input device.
 *
 * @return   true if already wrapped, false otherwise.
 */
static bool _is_indev_wrapped(const lv_indev_t *indev)
{
    uint8_t i;

    for (i = 0; i < s_wrapped_count; i++)
    {
        if (s_wrapped[i].indev == indev)
        {
            return true;
        }
    }
    return false;
}

/**
 * @brief    Hook all existing input devices and register virtual fallbacks for
 *           any missing POINTER, KEYPAD, or ENCODER device types.
 *
 * @param    create_missing controls whether virtual devices should be created.
 */
static void _sync_input_devices(bool create_missing)
{
    bool has_ptr = false;
    bool has_key = false;
    bool has_enc = false;
    lv_indev_t *indev = lv_indev_get_next(NULL);

    while (indev != NULL)
    {
        lv_indev_type_t t = lv_indev_get_type(indev);
        at_indev_read_fn_t target_cb = NULL;

        if (t == LV_INDEV_TYPE_POINTER)
        {
            has_ptr = true;
            target_cb = _autotest_pointer_read_cb;
        }
        else if (t == LV_INDEV_TYPE_KEYPAD)
        {
            has_key = true;
            target_cb = _autotest_keypad_read_cb;
        }
        else if (t == LV_INDEV_TYPE_ENCODER)
        {
            has_enc = true;
            target_cb = _autotest_encoder_read_cb;
        }

        if (target_cb != NULL && !_is_indev_wrapped(indev) && s_wrapped_count < AT_MAX_WRAPPED_INDEVS)
        {
#ifdef LVGL_V9
            at_indev_read_fn_t cur_cb = lv_indev_get_read_cb(indev);
            s_wrapped[s_wrapped_count].indev = indev;
            s_wrapped[s_wrapped_count].cb_key = indev;
            s_wrapped[s_wrapped_count].orig_cb = (cur_cb == target_cb) ? NULL : cur_cb;
            s_wrapped[s_wrapped_count].type = t;
            s_wrapped_count++;
            lv_indev_set_read_cb(indev, target_cb);
#else
            if (indev->driver != NULL)
            {
                at_indev_read_fn_t cur_cb = indev->driver->read_cb;
                s_wrapped[s_wrapped_count].indev = indev;
                s_wrapped[s_wrapped_count].cb_key = indev->driver;
                s_wrapped[s_wrapped_count].orig_cb = (cur_cb == target_cb) ? NULL : cur_cb;
                s_wrapped[s_wrapped_count].type = t;
                s_wrapped_count++;
                indev->driver->read_cb = target_cb;
            }
#endif
        }
        indev = lv_indev_get_next(indev);
    }

    if (create_missing)
    {
#ifdef LVGL_V9
        if (!has_ptr && s_wrapped_count < AT_MAX_WRAPPED_INDEVS)
        {
            lv_indev_t *v = lv_indev_create();
            if (v != NULL)
            {
                lv_indev_set_type(v, LV_INDEV_TYPE_POINTER);
                lv_indev_set_read_cb(v, _autotest_pointer_read_cb);
                s_wrapped[s_wrapped_count++] = (struct lv_autotest_wrapped_indev){v, v, NULL, LV_INDEV_TYPE_POINTER};
            }
        }
        if (!has_key && s_wrapped_count < AT_MAX_WRAPPED_INDEVS)
        {
            lv_indev_t *v = lv_indev_create();
            if (v != NULL)
            {
                lv_indev_set_type(v, LV_INDEV_TYPE_KEYPAD);
                lv_indev_set_read_cb(v, _autotest_keypad_read_cb);
                s_wrapped[s_wrapped_count++] = (struct lv_autotest_wrapped_indev){v, v, NULL, LV_INDEV_TYPE_KEYPAD};
            }
        }
        if (!has_enc && s_wrapped_count < AT_MAX_WRAPPED_INDEVS)
        {
            lv_indev_t *v = lv_indev_create();
            if (v != NULL)
            {
                lv_indev_set_type(v, LV_INDEV_TYPE_ENCODER);
                lv_indev_set_read_cb(v, _autotest_encoder_read_cb);
                s_wrapped[s_wrapped_count++] = (struct lv_autotest_wrapped_indev){v, v, NULL, LV_INDEV_TYPE_ENCODER};
            }
        }
#else
        if (!has_ptr && s_wrapped_count < AT_MAX_WRAPPED_INDEVS)
        {
            lv_indev_t *v;
            lv_indev_drv_init(&s_virt_ptr_drv);
            s_virt_ptr_drv.type = LV_INDEV_TYPE_POINTER;
            s_virt_ptr_drv.read_cb = _autotest_pointer_read_cb;
            v = lv_indev_drv_register(&s_virt_ptr_drv);
            if (v != NULL)
            {
                s_wrapped[s_wrapped_count++] = (struct lv_autotest_wrapped_indev){v, &s_virt_ptr_drv, NULL, LV_INDEV_TYPE_POINTER};
            }
        }
        if (!has_key && s_wrapped_count < AT_MAX_WRAPPED_INDEVS)
        {
            lv_indev_t *v;
            lv_indev_drv_init(&s_virt_key_drv);
            s_virt_key_drv.type = LV_INDEV_TYPE_KEYPAD;
            s_virt_key_drv.read_cb = _autotest_keypad_read_cb;
            v = lv_indev_drv_register(&s_virt_key_drv);
            if (v != NULL)
            {
                s_wrapped[s_wrapped_count++] = (struct lv_autotest_wrapped_indev){v, &s_virt_key_drv, NULL, LV_INDEV_TYPE_KEYPAD};
            }
        }
        if (!has_enc && s_wrapped_count < AT_MAX_WRAPPED_INDEVS)
        {
            lv_indev_t *v;
            lv_indev_drv_init(&s_virt_enc_drv);
            s_virt_enc_drv.type = LV_INDEV_TYPE_ENCODER;
            s_virt_enc_drv.read_cb = _autotest_encoder_read_cb;
            v = lv_indev_drv_register(&s_virt_enc_drv);
            if (v != NULL)
            {
                s_wrapped[s_wrapped_count++] = (struct lv_autotest_wrapped_indev){v, &s_virt_enc_drv, NULL, LV_INDEV_TYPE_ENCODER};
            }
        }
#endif
    }

    _bind_default_groups();
}

#ifdef LVGL_V9
static void _autotest_v9_refr_ready_cb(lv_event_t *e)
{
    LV_UNUSED(e);
    s_render_frames++;
    s_last_refr_tick = lv_tick_get();
}
#else
static void _autotest_v8_monitor_cb(struct _lv_disp_drv_t *disp_drv, uint32_t time, uint32_t px)
{
    if (s_orig_monitor_cb != NULL && s_orig_monitor_cb != _autotest_v8_monitor_cb)
    {
        s_orig_monitor_cb(disp_drv, time, px);
    }
    s_render_frames++;
    s_render_pixels += px;
    s_last_refr_tick = lv_tick_get();
}
#endif

/**
 * @brief    Attach (or re-attach if overwritten by an app such as lv_demo_benchmark)
 *           the silent frame counter hook on the default display.
 */
static void _hook_display_monitor(void)
{
#ifdef LVGL_V9
    {
        lv_display_t *disp = lv_display_get_default();
        if (disp != NULL && disp != s_hooked_disp)
        {
            lv_display_add_event_cb(disp, _autotest_v9_refr_ready_cb, LV_EVENT_REFR_READY, NULL);
            s_hooked_disp = disp;
        }
    }
#else
    {
        lv_disp_t *disp = lv_disp_get_default();
        if (disp != NULL && disp->driver != NULL
            && disp->driver->monitor_cb != _autotest_v8_monitor_cb)
        {
            s_orig_monitor_cb = disp->driver->monitor_cb;
            disp->driver->monitor_cb = _autotest_v8_monitor_cb;
        }
    }
#endif
}

/**
 * @brief    Escape a UTF-8 string into dst without splitting multi-byte UTF-8
 *           sequences at the truncation boundary.
 *
 * @param    src is the input UTF-8 string.
 *
 * @param    max_src_bytes limits how many source bytes are consumed.
 *
 * @param    dst receives the escaped ASCII-safe string.
 *
 * @param    dst_cap is the capacity of dst including NUL terminator.
 */
static void _escape_utf8_bounded(const char *src, size_t max_src_bytes, char *dst, size_t dst_cap)
{
    size_t si = 0;
    size_t di = 0;

    if (dst_cap == 0)
    {
        return;
    }
    if (src == NULL)
    {
        dst[0] = '\0';
        return;
    }

    while (src[si] != '\0' && si < max_src_bytes && (di + 2U) < dst_cap)
    {
        uint8_t ch = (uint8_t)src[si];
        if (ch == '"' || ch == '\\')
        {
            if ((di + 3U) >= dst_cap)
            {
                break;
            }
            dst[di++] = '\\';
            dst[di++] = (char)ch;
            si++;
        }
        else if (ch == '\n')
        {
            if ((di + 3U) >= dst_cap)
            {
                break;
            }
            dst[di++] = '\\';
            dst[di++] = 'n';
            si++;
        }
        else if (ch == '\r')
        {
            if ((di + 3U) >= dst_cap)
            {
                break;
            }
            dst[di++] = '\\';
            dst[di++] = 'r';
            si++;
        }
        else if (ch < 0x20U)
        {
            dst[di++] = ' ';
            si++;
        }
        else if (ch >= 0x80U)
        {
            size_t seq_len = 1U;
            if ((ch & 0xE0U) == 0xC0U)
            {
                seq_len = 2U;
            }
            else if ((ch & 0xF0U) == 0xE0U)
            {
                seq_len = 3U;
            }
            else if ((ch & 0xF8U) == 0xF0U)
            {
                seq_len = 4U;
            }
            if ((si + seq_len) > max_src_bytes || (di + seq_len) >= dst_cap)
            {
                break;
            }
            while (seq_len > 0U && src[si] != '\0')
            {
                dst[di++] = src[si++];
                seq_len--;
            }
        }
        else
        {
            dst[di++] = (char)ch;
            si++;
        }
    }
    dst[di] = '\0';
}

/**
 * @brief    Identify widget type name and extract optional value/text metadata.
 *
 * @param    obj points to the LVGL widget.
 *
 * @param    out_extra receives compact key=value attributes.
 *
 * @param    extra_cap is the byte capacity of out_extra.
 *
 * @param    text_buf receives copied dropdown/roller selected string when needed.
 *
 * @param    text_buf_cap is the byte capacity of text_buf.
 *
 * @param    out_text receives a pointer to the widget's text (or NULL).
 *
 * @return   Short widget type identifier string.
 */
static const char *_classify_widget(lv_obj_t *obj, char *out_extra, size_t extra_cap,
                                    char *text_buf, size_t text_buf_cap, const char **out_text)
{
    const char *type_name = "obj";
    lv_state_t st = lv_obj_get_state(obj);

    out_extra[0] = '\0';
    *out_text = NULL;

#if LV_USE_DROPDOWN
    if (lv_obj_has_class(obj, &lv_dropdown_class))
    {
        type_name = "dropdown";
        lv_dropdown_get_selected_str(obj, text_buf, (uint32_t)text_buf_cap);
        *out_text = text_buf;
        rt_snprintf(out_extra, extra_cap, " sel=%u", (unsigned int)lv_dropdown_get_selected(obj));
        return type_name;
    }
#endif
#if LV_USE_ROLLER
    if (lv_obj_has_class(obj, &lv_roller_class))
    {
        type_name = "roller";
        lv_roller_get_selected_str(obj, text_buf, (uint32_t)text_buf_cap);
        *out_text = text_buf;
        rt_snprintf(out_extra, extra_cap, " sel=%u", (unsigned int)lv_roller_get_selected(obj));
        return type_name;
    }
#endif
#if LV_USE_CHECKBOX
    if (lv_obj_has_class(obj, &lv_checkbox_class))
    {
        type_name = "checkbox";
        *out_text = lv_checkbox_get_text(obj);
        rt_snprintf(out_extra, extra_cap, " chk=%d", (st & LV_STATE_CHECKED) ? 1 : 0);
        return type_name;
    }
#endif
#if LV_USE_SWITCH
    if (lv_obj_has_class(obj, &lv_switch_class))
    {
        type_name = "switch";
        rt_snprintf(out_extra, extra_cap, " chk=%d", (st & LV_STATE_CHECKED) ? 1 : 0);
        return type_name;
    }
#endif
#if LV_USE_SLIDER
    if (lv_obj_has_class(obj, &lv_slider_class))
    {
        type_name = "slider";
        rt_snprintf(out_extra, extra_cap, " val=%d min=%d max=%d",
                    (int)lv_slider_get_value(obj),
                    (int)lv_slider_get_min_value(obj),
                    (int)lv_slider_get_max_value(obj));
        return type_name;
    }
#endif
#if LV_USE_BAR
    if (lv_obj_has_class(obj, &lv_bar_class))
    {
        type_name = "bar";
        rt_snprintf(out_extra, extra_cap, " val=%d min=%d max=%d",
                    (int)lv_bar_get_value(obj),
                    (int)lv_bar_get_min_value(obj),
                    (int)lv_bar_get_max_value(obj));
        return type_name;
    }
#endif
#if LV_USE_ARC
    if (lv_obj_has_class(obj, &lv_arc_class))
    {
        type_name = "arc";
        rt_snprintf(out_extra, extra_cap, " val=%d min=%d max=%d",
                    (int)lv_arc_get_value(obj),
                    (int)lv_arc_get_min_value(obj),
                    (int)lv_arc_get_max_value(obj));
        return type_name;
    }
#endif
#if LV_USE_TEXTAREA
    if (lv_obj_has_class(obj, &lv_textarea_class))
    {
        type_name = "textarea";
        *out_text = lv_textarea_get_text(obj);
        return type_name;
    }
#endif
#ifdef LVGL_V9
    #if LV_USE_IMAGEBUTTON
    if (lv_obj_has_class(obj, &lv_imagebutton_class))
    {
        type_name = "imgbtn";
        rt_snprintf(out_extra, extra_cap, " chk=%d", (st & LV_STATE_CHECKED) ? 1 : 0);
        return type_name;
    }
    #endif
    #if LV_USE_BUTTON
    if (lv_obj_has_class(obj, &lv_button_class))
    {
        type_name = "btn";
        rt_snprintf(out_extra, extra_cap, " chk=%d", (st & LV_STATE_CHECKED) ? 1 : 0);
        return type_name;
    }
    #endif
    #if LV_USE_IMAGE
    if (lv_obj_has_class(obj, &lv_image_class))
    {
        type_name = "img";
        return type_name;
    }
    #endif
#else
    #if LV_USE_IMGBTN
    if (lv_obj_has_class(obj, &lv_imgbtn_class))
    {
        type_name = "imgbtn";
        rt_snprintf(out_extra, extra_cap, " chk=%d", (st & LV_STATE_CHECKED) ? 1 : 0);
        return type_name;
    }
    #endif
    #if LV_USE_BTN
    if (lv_obj_has_class(obj, &lv_btn_class))
    {
        type_name = "btn";
        rt_snprintf(out_extra, extra_cap, " chk=%d", (st & LV_STATE_CHECKED) ? 1 : 0);
        return type_name;
    }
    #endif
    #if LV_USE_IMG
    if (lv_obj_has_class(obj, &lv_img_class))
    {
        type_name = "img";
        return type_name;
    }
    #endif
#endif
#if LV_USE_LABEL
    if (lv_obj_has_class(obj, &lv_label_class))
    {
        type_name = "label";
        *out_text = lv_label_get_text(obj);
        return type_name;
    }
#endif

    if (lv_obj_has_flag(obj, LV_OBJ_FLAG_CLICKABLE))
    {
        rt_snprintf(out_extra, extra_cap, " clk=1");
    }
    return type_name;
}

/**
 * @brief    Recursively walk an LVGL object subtree and print visible nodes.
 *
 * @note     Every @NODE: line is strictly bounded below 120 bytes so RT-Thread
 *           rt_kprintf (RT_CONSOLEBUF_SIZE = 128) never truncates lines.
 */
static void _dump_tree_recursive(lv_obj_t *obj, uint32_t parent_id, uint32_t depth,
                                 const lv_area_t *parent_clip, uint32_t *io_counter)
{
    lv_area_t coords;
    lv_area_t clip;
    bool visible;
    uint32_t my_id;
    uint32_t child_cnt;
    uint32_t i;
    lv_area_t next_clip;

    if (obj == NULL || lv_obj_has_flag(obj, LV_OBJ_FLAG_HIDDEN))
    {
        return;
    }

    lv_obj_get_coords(obj, &coords);
    visible = _intersect_area(&clip, &coords, parent_clip);
    if (!visible && !lv_obj_has_flag(obj, LV_OBJ_FLAG_OVERFLOW_VISIBLE))
    {
        return;
    }

    my_id = parent_id;
    if (visible)
    {
        char extra[36];
        char sel_buf[64];
        char esc_buf[48];
        char line[124];
        const char *raw_text = NULL;
        const char *type_name;
        lv_state_t st = lv_obj_get_state(obj);
        int written;

        (*io_counter)++;
        my_id = *io_counter;
        type_name = _classify_widget(obj, extra, sizeof(extra),
                                     sel_buf, sizeof(sel_buf), &raw_text);

        written = rt_snprintf(line, sizeof(line),
                              "@NODE:id=%lu p=%lu d=%lu t=%s r=%d,%d,%d,%d c=%d,%d,%d,%d%s%s%s",
                              (unsigned long)my_id,
                              (unsigned long)parent_id,
                              (unsigned long)depth,
                              type_name,
                              (int)coords.x1, (int)coords.y1, (int)coords.x2, (int)coords.y2,
                              (int)clip.x1, (int)clip.y1, (int)clip.x2, (int)clip.y2,
                              extra,
                              (st & LV_STATE_FOCUSED) ? " foc=1" : "",
                              (st & LV_STATE_DISABLED) ? " dis=1" : "");

        if (raw_text != NULL && written > 0 && (size_t)written < (sizeof(line) - 16U))
        {
            uint32_t raw_len = 0;
            uint32_t fnv = _fnv1a_str(raw_text, &raw_len);
            size_t rem = sizeof(line) - (size_t)written;

            if (raw_len <= AT_NODE_TEXT_INLINE_MAX)
            {
                _escape_utf8_bounded(raw_text, raw_len, esc_buf, sizeof(esc_buf));
                if ((strlen(esc_buf) + 8U) < rem)
                {
                    rt_snprintf(line + written, rem, " txt=\"%s\"", esc_buf);
                }
                else
                {
                    _escape_utf8_bounded(raw_text, AT_NODE_PREFIX_MAX, esc_buf, 20U);
                    rt_snprintf(line + written, rem, " pfx=\"%s\" len=%lu fnv=%08lx",
                                esc_buf, (unsigned long)raw_len, (unsigned long)fnv);
                }
            }
            else
            {
                _escape_utf8_bounded(raw_text, AT_NODE_PREFIX_MAX, esc_buf, 20U);
                rt_snprintf(line + written, rem, " pfx=\"%s\" len=%lu fnv=%08lx",
                            esc_buf, (unsigned long)raw_len, (unsigned long)fnv);
            }
        }

        rt_kprintf("%s\n", line);
        if ((my_id & 15U) == 0U)
        {
            rt_thread_mdelay(1);
        }
    }

    next_clip = lv_obj_has_flag(obj, LV_OBJ_FLAG_OVERFLOW_VISIBLE) ? *parent_clip : clip;
    child_cnt = AT_OBJ_GET_CHILD_CNT(obj);
    for (i = 0; i < child_cnt; i++)
    {
        lv_obj_t *child = lv_obj_get_child(obj, (int32_t)i);
        _dump_tree_recursive(child, my_id, depth + 1U, &next_clip, io_counter);
    }
}

/**
 * @brief    Execute ui_tree safely on the LVGL host thread.
 */
static void _exec_query_tree(void)
{
    int32_t scr_w = 0;
    int32_t scr_h = 0;
    int32_t rot_deg = 0;
    uint32_t count = 0;
    lv_area_t scr_clip;
    lv_obj_t *scr_act;
    lv_obj_t *layer_top;

    _get_display_geometry(&scr_w, &scr_h, &rot_deg);
    if (scr_w <= 0 || scr_h <= 0)
    {
        rt_kprintf("@TREE:ERR reason=no_display\n");
        return;
    }

    scr_act = AT_SCR_ACT();
    if (scr_act != NULL)
    {
        lv_obj_update_layout(scr_act);
    }
    layer_top = AT_LAYER_TOP();
    if (layer_top != NULL && AT_OBJ_GET_CHILD_CNT(layer_top) > 0U)
    {
        lv_obj_update_layout(layer_top);
    }

    scr_clip.x1 = 0;
    scr_clip.y1 = 0;
    scr_clip.x2 = (lv_coord_t)(scr_w - 1);
    scr_clip.y2 = (lv_coord_t)(scr_h - 1);

    rt_kprintf("@TREE:BEGIN scr=%dx%d rot=%d\n", (int)scr_w, (int)scr_h, (int)rot_deg);
    if (scr_act != NULL)
    {
        _dump_tree_recursive(scr_act, 0U, 0U, &scr_clip, &count);
    }
    if (layer_top != NULL && AT_OBJ_GET_CHILD_CNT(layer_top) > 0U)
    {
        uint32_t i;
        uint32_t top_cnt = AT_OBJ_GET_CHILD_CNT(layer_top);
        for (i = 0; i < top_cnt; i++)
        {
            _dump_tree_recursive(lv_obj_get_child(layer_top, (int32_t)i),
                                 0U, 1U, &scr_clip, &count);
        }
    }
    rt_kprintf("@TREE:END count=%lu\n", (unsigned long)count);
}

/**
 * @brief    Execute ui_stats safely on the LVGL host thread.
 */
static void _exec_query_stats(void)
{
    int32_t scr_w = 0;
    int32_t scr_h = 0;
    int32_t rot_deg = 0;
    uint16_t anims = lv_anim_count_running();

    _get_display_geometry(&scr_w, &scr_h, &rot_deg);
    rt_kprintf("@STATS:frames=%lu tick_ms=%lu last_ms=%lu anims=%u w=%d h=%d rot=%d\n",
               (unsigned long)s_render_frames,
               (unsigned long)lv_tick_get(),
               (unsigned long)s_last_refr_tick,
               (unsigned int)anims,
               (int)scr_w,
               (int)scr_h,
               (int)rot_deg);
}

#if LV_USE_SNAPSHOT
/**
 * @brief    Initialize streaming PackBits16 + Base64 + CRC32 encoder state.
 */
static void _snap_stream_init(struct lv_autotest_snap_stream *st)
{
    rt_memset(st, 0, sizeof(*st));
    st->raw_crc32 = 0xFFFFFFFFU;
    st->line_buf[0] = '@';
    st->line_buf[1] = 'S';
    st->line_buf[2] = ':';
    st->line_pos = 3U;
}

/**
 * @brief    Append 4 Base64 characters to the @S: line buffer and pace UART TX.
 */
static void _snap_emit_b64_quad(struct lv_autotest_snap_stream *st, const char quad[4])
{
    st->line_buf[st->line_pos++] = quad[0];
    st->line_buf[st->line_pos++] = quad[1];
    st->line_buf[st->line_pos++] = quad[2];
    st->line_buf[st->line_pos++] = quad[3];

    if ((st->line_pos - 3U) >= AT_B64_LINE_CHARS)
    {
        st->line_buf[st->line_pos++] = '\n';
        st->line_buf[st->line_pos] = '\0';
        rt_kprintf("%s", st->line_buf);
        st->line_pos = 3U;
        st->b64_lines++;
        if ((st->b64_lines & 7U) == 0U)
        {
            rt_thread_mdelay(1);
        }
    }
}

/**
 * @brief    Feed compressed PackBits16 bytes into the streaming Base64 writer.
 */
static void _snap_feed_encoded_bytes(struct lv_autotest_snap_stream *st,
                                     const uint8_t *bytes, size_t len)
{
    size_t i;

    st->enc_bytes += (uint32_t)len;
    for (i = 0; i < len; i++)
    {
        st->b64_tail[st->b64_tail_len++] = bytes[i];
        if (st->b64_tail_len == 3U)
        {
            char quad[4];
            uint32_t v = ((uint32_t)st->b64_tail[0] << 16) |
                         ((uint32_t)st->b64_tail[1] << 8) |
                         (uint32_t)st->b64_tail[2];
            quad[0] = s_b64_table[(v >> 18) & 0x3FU];
            quad[1] = s_b64_table[(v >> 12) & 0x3FU];
            quad[2] = s_b64_table[(v >> 6) & 0x3FU];
            quad[3] = s_b64_table[v & 0x3FU];
            st->b64_tail_len = 0U;
            _snap_emit_b64_quad(st, quad);
        }
    }
}

/**
 * @brief    Flush remaining Base64 tail bytes and partial @S: line.
 */
static void _snap_stream_finish(struct lv_autotest_snap_stream *st)
{
    if (st->b64_tail_len == 1U)
    {
        char quad[4];
        uint32_t v = (uint32_t)st->b64_tail[0] << 16;
        quad[0] = s_b64_table[(v >> 18) & 0x3FU];
        quad[1] = s_b64_table[(v >> 12) & 0x3FU];
        quad[2] = '=';
        quad[3] = '=';
        st->b64_tail_len = 0U;
        _snap_emit_b64_quad(st, quad);
    }
    else if (st->b64_tail_len == 2U)
    {
        char quad[4];
        uint32_t v = ((uint32_t)st->b64_tail[0] << 16) |
                     ((uint32_t)st->b64_tail[1] << 8);
        quad[0] = s_b64_table[(v >> 18) & 0x3FU];
        quad[1] = s_b64_table[(v >> 12) & 0x3FU];
        quad[2] = s_b64_table[(v >> 6) & 0x3FU];
        quad[3] = '=';
        st->b64_tail_len = 0U;
        _snap_emit_b64_quad(st, quad);
    }

    if (st->line_pos > 3U)
    {
        st->line_buf[st->line_pos++] = '\n';
        st->line_buf[st->line_pos] = '\0';
        rt_kprintf("%s", st->line_buf);
        st->line_pos = 3U;
    }
}

/**
 * @brief    Compress one row of RGB565 pixels using 16-bit PackBits RLE and
 *           update the raw little-endian RGB565 CRC32.
 */
static void _snap_encode_rgb565_row(struct lv_autotest_snap_stream *st,
                                    const uint16_t *row_px, int32_t width)
{
    int32_t x = 0;

    while (x < width)
    {
        if ((x + 1) < width && row_px[x] == row_px[x + 1])
        {
            int32_t run = 2;
            uint8_t pkt[3];
            uint8_t raw2[2];
            int32_t k;

            while ((x + run) < width && run < 128 && row_px[x + run] == row_px[x])
            {
                run++;
            }
            raw2[0] = (uint8_t)(row_px[x] & 0xFFU);
            raw2[1] = (uint8_t)((row_px[x] >> 8) & 0xFFU);
            for (k = 0; k < run; k++)
            {
                st->raw_crc32 = _crc32_update(st->raw_crc32, raw2, 2U);
            }
            pkt[0] = (uint8_t)(257 - run);
            pkt[1] = raw2[0];
            pkt[2] = raw2[1];
            _snap_feed_encoded_bytes(st, pkt, 3U);
            x += run;
        }
        else
        {
            int32_t lit_start = x;
            int32_t lit_len = 1;
            uint8_t hdr;
            int32_t k;

            x++;
            while (x < width && lit_len < 128)
            {
                if ((x + 1) < width && row_px[x] == row_px[x + 1])
                {
                    break;
                }
                x++;
                lit_len++;
            }
            hdr = (uint8_t)(lit_len - 1);
            _snap_feed_encoded_bytes(st, &hdr, 1U);
            for (k = 0; k < lit_len; k++)
            {
                uint16_t px = row_px[lit_start + k];
                uint8_t raw2[2];
                raw2[0] = (uint8_t)(px & 0xFFU);
                raw2[1] = (uint8_t)((px >> 8) & 0xFFU);
                st->raw_crc32 = _crc32_update(st->raw_crc32, raw2, 2U);
                _snap_feed_encoded_bytes(st, raw2, 2U);
            }
        }
    }
}

/**
 * @brief    Wait for EPIC asynchronous drawing to finish and invalidate D-Cache.
 */
static void _sync_gpu_and_dcache(void *buf, size_t byte_size)
{
#if defined(BSP_USING_EPIC) || (defined(LV_USE_GPU) && (1 == LV_USE_GPU))
    drv_epic_wait_done();
#endif
#if !defined(BSP_USING_PC_SIMULATOR) && !defined(_MSC_VER)
    if (buf != NULL && byte_size > 0U)
    {
        mpu_dcache_invalidate(buf, (uint32_t)byte_size);
    }
#else
    LV_UNUSED(buf);
    LV_UNUSED(byte_size);
#endif
}

/**
 * @brief    Check whether lv_layer_top() has any visible child intersecting area.
 */
static bool _layer_top_intersects(lv_obj_t *layer_top, const lv_area_t *area)
{
    uint32_t i;
    uint32_t cnt;

    if (layer_top == NULL)
    {
        return false;
    }
    cnt = AT_OBJ_GET_CHILD_CNT(layer_top);
    for (i = 0; i < cnt; i++)
    {
        lv_obj_t *child = lv_obj_get_child(layer_top, (int32_t)i);
        if (child != NULL && !lv_obj_has_flag(child, LV_OBJ_FLAG_HIDDEN))
        {
            lv_area_t c_area;
            lv_area_t inter;
            lv_obj_get_coords(child, &c_area);
            if (_intersect_area(&inter, &c_area, area))
            {
                return true;
            }
        }
    }
    return false;
}

#ifdef LVGL_V9
/**
 * @brief    Render an arbitrary screen rectangle of scr_act + layer_top into
 *           an RGB565 buffer in LVGL v9.
 */
static bool _render_strip_v9(lv_obj_t *scr_act, lv_obj_t *layer_top,
                             const lv_area_t *strip_area, void *aligned_buf,
                             uint32_t stride, uint32_t buf_bytes)
{
    int32_t w = strip_area->x2 - strip_area->x1 + 1;
    int32_t h = strip_area->y2 - strip_area->y1 + 1;
    lv_draw_buf_t draw_buf;
    lv_layer_t layer;
    lv_display_t *disp_old;
    lv_display_t *disp_new;
    lv_layer_t *layer_old;

    rt_memset(aligned_buf, 0, buf_bytes);
    lv_draw_buf_init(&draw_buf, w, h, LV_COLOR_FORMAT_RGB565, stride, aligned_buf, buf_bytes);

    lv_layer_init(&layer);
    layer.draw_buf = &draw_buf;
    layer.buf_area = *strip_area;
    layer.color_format = LV_COLOR_FORMAT_RGB565;
    layer._clip_area = *strip_area;
    layer.phy_clip_area = *strip_area;

    disp_old = lv_refr_get_disp_refreshing();
    disp_new = lv_obj_get_display(scr_act);
    if (disp_new == NULL)
    {
        disp_new = lv_display_get_default();
    }
    if (disp_new == NULL)
    {
        return false;
    }

    layer_old = disp_new->layer_head;
    disp_new->layer_head = &layer;
    lv_refr_set_disp_refreshing(disp_new);

    lv_obj_redraw(&layer, scr_act);
    if (_layer_top_intersects(layer_top, strip_area))
    {
        lv_obj_redraw(&layer, layer_top);
    }

    while (layer.draw_task_head != NULL)
    {
        lv_draw_dispatch_wait_for_request();
        lv_draw_dispatch();
    }

    disp_new->layer_head = layer_old;
    lv_refr_set_disp_refreshing(disp_old);
    _sync_gpu_and_dcache(aligned_buf, buf_bytes);
    return true;
}
#else
/**
 * @brief    Render an arbitrary screen rectangle of scr_act + layer_top into
 *           a true-color buffer in LVGL v8 within a single draw pass so top
 *           overlays blend transparently over the active screen.
 */
static bool _render_strip_v8(lv_obj_t *scr_act, lv_obj_t *layer_top,
                             const lv_area_t *strip_area, void *buf, uint32_t buf_bytes)
{
    lv_area_t snapshot_area;
    lv_disp_t *obj_disp;
    lv_disp_drv_t driver;
    lv_disp_t fake_disp;
    lv_draw_ctx_t *draw_ctx;
    lv_disp_t *refr_ori;

    lv_obj_update_layout(scr_act);
    if (layer_top != NULL && AT_OBJ_GET_CHILD_CNT(layer_top) > 0U)
    {
        lv_obj_update_layout(layer_top);
    }

    obj_disp = lv_obj_get_disp(scr_act);
    if (obj_disp == NULL)
    {
        obj_disp = lv_disp_get_default();
    }
    if (obj_disp == NULL || obj_disp->driver == NULL)
    {
        return false;
    }

    rt_memset(buf, 0, buf_bytes);
    snapshot_area = *strip_area;

    lv_disp_drv_init(&driver);
    driver.hor_res = lv_disp_get_hor_res(obj_disp);
    driver.ver_res = lv_disp_get_ver_res(obj_disp);
    lv_disp_drv_use_generic_set_px_cb(&driver, LV_IMG_CF_TRUE_COLOR);

    rt_memset(&fake_disp, 0, sizeof(fake_disp));
    fake_disp.driver = &driver;

    draw_ctx = (lv_draw_ctx_t *)lv_mem_alloc(obj_disp->driver->draw_ctx_size);
    if (draw_ctx == NULL)
    {
        return false;
    }
    obj_disp->driver->draw_ctx_init(fake_disp.driver, draw_ctx);
    fake_disp.driver->draw_ctx = draw_ctx;
    draw_ctx->clip_area = &snapshot_area;
    draw_ctx->buf_area = &snapshot_area;
    draw_ctx->buf = buf;
    driver.draw_ctx = draw_ctx;

    refr_ori = _lv_refr_get_disp_refreshing();
    _lv_refr_set_disp_to_draw_start(&fake_disp);

    lv_obj_redraw(draw_ctx, scr_act);
    if (_layer_top_intersects(layer_top, &snapshot_area))
    {
        lv_obj_redraw(draw_ctx, layer_top);
    }

    if (draw_ctx->wait_for_finish != NULL)
    {
        draw_ctx->wait_for_finish(draw_ctx);
    }
    _lv_refr_set_disp_to_draw_end(refr_ori, &snapshot_area);
    obj_disp->driver->draw_ctx_deinit(fake_disp.driver, draw_ctx);
    lv_mem_free(draw_ctx);

    _sync_gpu_and_dcache(buf, buf_bytes);
    return true;
}
#endif /* LVGL_V9 */
#endif /* LV_USE_SNAPSHOT */

/**
 * @brief    Execute ui_snap safely on the LVGL host thread with automatic
 *           low-memory strip fallback.
 */
static void _exec_query_snap(void)
{
#if !LV_USE_SNAPSHOT
    rt_kprintf("@SNAP:ERR reason=snapshot_disabled\n");
#else
    int32_t scr_w = 0;
    int32_t scr_h = 0;
    int32_t rot_deg = 0;
    int32_t req_x;
    int32_t req_y;
    int32_t req_w;
    int32_t req_h;
    int32_t strip_rows;
    uint32_t stride;
    uint32_t alloc_bytes = 0;
    void *raw_alloc = NULL;
    bool from_cache = false;
    uint8_t *aligned_buf = NULL;
    lv_obj_t *scr_act;
    lv_obj_t *layer_top;
    struct lv_autotest_snap_stream stream;
    int32_t cur_y;
#ifndef LVGL_V9
    uint16_t *conv_row = NULL;
#endif

    _get_display_geometry(&scr_w, &scr_h, &rot_deg);
    if (scr_w <= 0 || scr_h <= 0)
    {
        rt_kprintf("@SNAP:ERR reason=no_display\n");
        return;
    }

    if (s_snap_has_roi)
    {
        req_x = s_snap_req_x;
        req_y = s_snap_req_y;
        req_w = s_snap_req_w;
        req_h = s_snap_req_h;
    }
    else
    {
        req_x = 0;
        req_y = 0;
        req_w = scr_w;
        req_h = scr_h;
    }

    if (req_x < 0)
    {
        req_w += req_x;
        req_x = 0;
    }
    if (req_y < 0)
    {
        req_h += req_y;
        req_y = 0;
    }
    if ((req_x + req_w) > scr_w)
    {
        req_w = scr_w - req_x;
    }
    if ((req_y + req_h) > scr_h)
    {
        req_h = scr_h - req_y;
    }
    if (req_w <= 0 || req_h <= 0)
    {
        rt_kprintf("@SNAP:ERR reason=invalid_roi\n");
        return;
    }

    scr_act = AT_SCR_ACT();
    layer_top = AT_LAYER_TOP();
    if (scr_act == NULL)
    {
        rt_kprintf("@SNAP:ERR reason=no_active_screen\n");
        return;
    }

    lv_refr_now(NULL);
    _sync_gpu_and_dcache(NULL, 0U);

#ifdef LVGL_V9
    stride = (uint32_t)RT_ALIGN(req_w * 2, 64);
#else
    stride = (uint32_t)(req_w * (int32_t)sizeof(lv_color_t));
#endif

    /* Try full ROI buffer first; fall back to 16/8/4/1 row strips when RAM is tight */
    strip_rows = req_h;
    {
        const int32_t candidates[] = {req_h, AT_SNAP_FALLBACK_STRIP_ROWS, 8, 4, 1};
        size_t ci;
        for (ci = 0; ci < (sizeof(candidates) / sizeof(candidates[0])); ci++)
        {
            int32_t rows = candidates[ci];
            uint32_t need;
            if (rows <= 0 || rows > req_h)
            {
                continue;
            }
            need = stride * (uint32_t)rows + 64U;
            raw_alloc = app_cache_alloc(need, IMAGE_CACHE_PSRAM);
            if (raw_alloc != NULL)
            {
                from_cache = true;
                strip_rows = rows;
                alloc_bytes = stride * (uint32_t)rows;
                break;
            }
            raw_alloc = rt_malloc(need);
            if (raw_alloc != NULL)
            {
                from_cache = false;
                strip_rows = rows;
                alloc_bytes = stride * (uint32_t)rows;
                break;
            }
        }
    }

    if (raw_alloc == NULL)
    {
        rt_kprintf("@SNAP:ERR reason=oom\n");
        return;
    }

#ifndef LVGL_V9
    if (sizeof(lv_color_t) != 2U)
    {
        conv_row = (uint16_t *)rt_malloc((size_t)req_w * sizeof(uint16_t));
        if (conv_row == NULL)
        {
            if (from_cache)
            {
                app_cache_free(raw_alloc);
            }
            else
            {
                rt_free(raw_alloc);
            }
            rt_kprintf("@SNAP:ERR reason=oom_row\n");
            return;
        }
    }
#endif

    aligned_buf = (uint8_t *)RT_ALIGN((uintptr_t)raw_alloc, 64U);
    _snap_stream_init(&stream);

    {
        bool header_emitted = false;
        bool render_ok = true;

        for (cur_y = req_y; cur_y < (req_y + req_h); cur_y += strip_rows)
        {
            int32_t cur_h = (req_y + req_h) - cur_y;
            lv_area_t strip_area;
            int32_t row;
            bool ok;

            if (cur_h > strip_rows)
            {
                cur_h = strip_rows;
            }
            strip_area.x1 = (lv_coord_t)req_x;
            strip_area.y1 = (lv_coord_t)cur_y;
            strip_area.x2 = (lv_coord_t)(req_x + req_w - 1);
            strip_area.y2 = (lv_coord_t)(cur_y + cur_h - 1);

#ifdef LVGL_V9
            ok = _render_strip_v9(scr_act, layer_top, &strip_area, aligned_buf,
                                  stride, stride * (uint32_t)cur_h);
#else
            ok = _render_strip_v8(scr_act, layer_top, &strip_area, aligned_buf,
                                  stride * (uint32_t)cur_h);
#endif
            if (!ok)
            {
                render_ok = false;
                break;
            }

            if (!header_emitted)
            {
                rt_kprintf("@SNAP:BEGIN w=%d h=%d x=%d y=%d fmt=rgb565 raw=%lu enc=packbits16\n",
                           (int)req_w,
                           (int)req_h,
                           (int)req_x,
                           (int)req_y,
                           (unsigned long)((uint32_t)req_w * (uint32_t)req_h * 2U));
                header_emitted = true;
            }

            for (row = 0; row < cur_h; row++)
            {
#ifdef LVGL_V9
                const uint16_t *row_px = (const uint16_t *)(aligned_buf + (uint32_t)row * stride);
                _snap_encode_rgb565_row(&stream, row_px, req_w);
#else
                if (sizeof(lv_color_t) == 2U)
                {
                    const uint16_t *row_px = (const uint16_t *)(aligned_buf + (uint32_t)row * stride);
                    _snap_encode_rgb565_row(&stream, row_px, req_w);
                }
                else
                {
                    const lv_color_t *src_row = (const lv_color_t *)(aligned_buf + (uint32_t)row * stride);
                    int32_t col;
                    for (col = 0; col < req_w; col++)
                    {
                        conv_row[col] = lv_color_to16(src_row[col]);
                    }
                    _snap_encode_rgb565_row(&stream, conv_row, req_w);
                }
#endif
            }
        }

        if (render_ok)
        {
            _snap_stream_finish(&stream);
            rt_kprintf("@SNAP:END enc_bytes=%lu crc32=%08lx\n",
                       (unsigned long)stream.enc_bytes,
                       (unsigned long)(stream.raw_crc32 ^ 0xFFFFFFFFU));
        }
        else
        {
            if (stream.line_pos > 0U)
            {
                rt_kprintf("\n");
            }
            rt_kprintf("@SNAP:ERR reason=render_failed\n");
        }
    }

#ifndef LVGL_V9
    if (conv_row != NULL)
    {
        rt_free(conv_row);
    }
#endif
    LV_UNUSED(alloc_bytes);
    if (from_cache)
    {
        app_cache_free(raw_alloc);
    }
    else
    {
        rt_free(raw_alloc);
    }
#endif /* !LV_USE_SNAPSHOT */
}

/**
 * @brief    Periodic 20 ms LVGL timer servicing synchronous queries and
 *           lazy input/group bindings on the LVGL host thread.
 *
 * @param    timer points to the LVGL timer instance.
 */
static void _autotest_service_timer_cb(lv_timer_t *timer)
{
    uint8_t req;
    uint32_t seq;
    rt_base_t level;

    LV_UNUSED(timer);
    _hook_display_monitor();
    _sync_input_devices(false);

    level = rt_hw_interrupt_disable();
    if (!s_query_busy || s_query_kind == AT_QUERY_NONE)
    {
        rt_hw_interrupt_enable(level);
        return;
    }
    req = s_query_kind;
    seq = s_query_req_seq;
    s_query_kind = AT_QUERY_NONE;
    rt_hw_interrupt_enable(level);

    if (req == AT_QUERY_TREE)
    {
        _exec_query_tree();
    }
    else if (req == AT_QUERY_STATS)
    {
        _exec_query_stats();
    }
    else if (req == AT_QUERY_SNAP)
    {
        _exec_query_snap();
    }

    level = rt_hw_interrupt_disable();
    s_query_done_seq = seq;
    s_query_busy = false;
    rt_hw_interrupt_enable(level);

    rt_sem_release(&s_query_done);
}

/**
 * @brief    Submit a single-frame synchronous query from tshell and wait for
 *           the LVGL timer callback to complete it.
 *
 * @param    kind is the query type from lv_autotest_query_kind.
 *
 * @param    snap_req points to optional snapshot ROI parameters when kind == AT_QUERY_SNAP.
 *
 * @param    timeout_ms is the maximum wait time in milliseconds.
 *
 * @return   0 on completion, negative error code on timeout or uninitialized state.
 */
static int _submit_sync_query(uint8_t kind, const struct lv_autotest_snap_req *snap_req,
                              uint32_t timeout_ms)
{
    rt_base_t level;
    uint32_t my_seq;
    rt_tick_t start_tick;
    rt_tick_t budget_ticks;

    if (!s_initialized)
    {
        rt_kprintf("@AT:ERR reason=not_initialized\n");
        return -RT_ERROR;
    }

    /* If invoked directly from the LVGL host thread, execute inline */
    if (s_lvgl_thread != RT_NULL && rt_thread_self() == s_lvgl_thread)
    {
        if (snap_req != NULL)
        {
            s_snap_req_x = snap_req->x;
            s_snap_req_y = snap_req->y;
            s_snap_req_w = snap_req->w;
            s_snap_req_h = snap_req->h;
            s_snap_has_roi = snap_req->has_roi;
        }
        if (kind == AT_QUERY_TREE)
        {
            _exec_query_tree();
        }
        else if (kind == AT_QUERY_STATS)
        {
            _exec_query_stats();
        }
        else if (kind == AT_QUERY_SNAP)
        {
            _exec_query_snap();
        }
        return 0;
    }

    rt_mutex_take(&s_query_lock, RT_WAITING_FOREVER);

    level = rt_hw_interrupt_disable();
    if (s_query_busy)
    {
        /* A prior timed-out request is still executing on the LVGL thread */
        rt_hw_interrupt_enable(level);
        rt_mutex_release(&s_query_lock);
        rt_kprintf("@AT:ERR reason=busy\n");
        return -RT_EBUSY;
    }
    rt_hw_interrupt_enable(level);

    while (rt_sem_trytake(&s_query_done) == RT_EOK)
    {
        /* Drain any stale completion token left by an earlier timed-out call */
    }

    level = rt_hw_interrupt_disable();
    s_query_req_seq++;
    if (s_query_req_seq == 0U)
    {
        s_query_req_seq = 1U;
    }
    my_seq = s_query_req_seq;
    if (snap_req != NULL)
    {
        s_snap_req_x = snap_req->x;
        s_snap_req_y = snap_req->y;
        s_snap_req_w = snap_req->w;
        s_snap_req_h = snap_req->h;
        s_snap_has_roi = snap_req->has_roi;
    }
    s_query_kind = kind;
    s_query_busy = true;
    rt_hw_interrupt_enable(level);

    start_tick = rt_tick_get();
    budget_ticks = rt_tick_from_millisecond(timeout_ms);
    while (1)
    {
        rt_tick_t elapsed = rt_tick_get() - start_tick;
        rt_tick_t remain = (elapsed < budget_ticks) ? (budget_ticks - elapsed) : 0U;
        rt_err_t err = rt_sem_take(&s_query_done, remain);
        bool matched = false;

        level = rt_hw_interrupt_disable();
        if (s_query_done_seq == my_seq)
        {
            matched = true;
        }
        rt_hw_interrupt_enable(level);

        if (matched)
        {
            rt_mutex_release(&s_query_lock);
            return 0;
        }

        if (err != RT_EOK || remain == 0U)
        {
            level = rt_hw_interrupt_disable();
            if (s_query_kind != AT_QUERY_NONE)
            {
                /* Timer has not picked up this request yet; cancel cleanly */
                s_query_kind = AT_QUERY_NONE;
                s_query_busy = false;
            }
            rt_hw_interrupt_enable(level);
            rt_mutex_release(&s_query_lock);
            rt_kprintf("@AT:ERR reason=lvgl_timeout\n");
            return -RT_ETIMEOUT;
        }
    }
}

/**
 * @brief    Parse a symbolic or numeric LVGL key argument.
 *
 * @param    token is the key string (e.g. "ENTER", "NEXT", "27").
 *
 * @param    out_key receives the resolved LVGL keycode.
 *
 * @return   true if parsed validly, false otherwise.
 */
static bool _parse_keycode(const char *token, uint32_t *out_key)
{
    char *endptr = NULL;
    unsigned long val;

    if (token == NULL || token[0] == '\0')
    {
        return false;
    }
    if (strcmp(token, "ENTER") == 0)
    {
        *out_key = LV_KEY_ENTER;
        return true;
    }
    if (strcmp(token, "ESC") == 0)
    {
        *out_key = LV_KEY_ESC;
        return true;
    }
    if (strcmp(token, "NEXT") == 0)
    {
        *out_key = LV_KEY_NEXT;
        return true;
    }
    if (strcmp(token, "PREV") == 0)
    {
        *out_key = LV_KEY_PREV;
        return true;
    }
    if (strcmp(token, "UP") == 0)
    {
        *out_key = LV_KEY_UP;
        return true;
    }
    if (strcmp(token, "DOWN") == 0)
    {
        *out_key = LV_KEY_DOWN;
        return true;
    }
    if (strcmp(token, "LEFT") == 0)
    {
        *out_key = LV_KEY_LEFT;
        return true;
    }
    if (strcmp(token, "RIGHT") == 0)
    {
        *out_key = LV_KEY_RIGHT;
        return true;
    }
    if (strcmp(token, "BACKSPACE") == 0)
    {
        *out_key = LV_KEY_BACKSPACE;
        return true;
    }
    if (strcmp(token, "DEL") == 0)
    {
        *out_key = LV_KEY_DEL;
        return true;
    }
    if (strcmp(token, "HOME") == 0)
    {
        *out_key = LV_KEY_HOME;
        return true;
    }
    if (strcmp(token, "END") == 0)
    {
        *out_key = LV_KEY_END;
        return true;
    }

    val = strtoul(token, &endptr, 0);
    if (endptr != token && *endptr == '\0')
    {
        *out_key = (uint32_t)val;
        return true;
    }
    if (token[1] == '\0')
    {
        *out_key = (uint32_t)(uint8_t)token[0];
        return true;
    }
    return false;
}

/**
 * @brief    Parse a base-10 signed integer within an inclusive [min_val, max_val] range.
 *
 * @param    token is the decimal argument string.
 *
 * @param    min_val is the minimum accepted value.
 *
 * @param    max_val is the maximum accepted value.
 *
 * @param    out_val receives the validated int32_t value.
 *
 * @return   true if token is a valid integer within [min_val, max_val], false otherwise.
 */
static bool _parse_i32_range(const char *token, int32_t min_val, int32_t max_val, int32_t *out_val)
{
    char *endptr = NULL;
    long val;

    if (token == NULL || token[0] == '\0')
    {
        return false;
    }
    errno = 0;
    val = strtol(token, &endptr, 10);
    if (errno != 0 || endptr == token || *endptr != '\0')
    {
        return false;
    }
    if (val < (long)min_val || val > (long)max_val)
    {
        return false;
    }
    *out_val = (int32_t)val;
    return true;
}

static int ui_input(int argc, char **argv)
{
    struct lv_autotest_input_cmd cmd;
    uint32_t assigned_id = 0;

    if (!s_initialized)
    {
        rt_kprintf("@IN:ERR reason=not_initialized\n");
        return -1;
    }
    if (argc < 2)
    {
        rt_kprintf("@IN:ERR reason=usage\n");
        return -1;
    }

    if (strcmp(argv[1], "pm") == 0)
    {
        int32_t pm_en = 0;
        if (argc != 3 || !_parse_i32_range(argv[2], 0, 1, &pm_en))
        {
            rt_kprintf("@IN:ERR reason=pm_args\n");
            return -1;
        }
        lv_autotest_set_pm_keepawake(pm_en != 0);
        rt_kprintf("@IN:PM keepawake=%d\n", (int)pm_en);
        return 0;
    }

    rt_memset(&cmd, 0, sizeof(cmd));

    if (strcmp(argv[1], "tap") == 0)
    {
        int32_t x = 0;
        int32_t y = 0;
        int32_t dur = 50;

        if (argc < 4 || argc > 5
            || !_parse_i32_range(argv[2], -16384, 16384, &x)
            || !_parse_i32_range(argv[3], -16384, 16384, &y)
            || (argc == 5 && !_parse_i32_range(argv[4], 1, 60000, &dur)))
        {
            rt_kprintf("@IN:ERR reason=tap_args\n");
            return -1;
        }
        cmd.kind = AT_INPUT_TAP;
        cmd.x1 = (int16_t)x;
        cmd.y1 = (int16_t)y;
        cmd.x2 = cmd.x1;
        cmd.y2 = cmd.y1;
        cmd.dur_ms = (uint16_t)dur;
    }
    else if (strcmp(argv[1], "swipe") == 0)
    {
        int32_t x1 = 0;
        int32_t y1 = 0;
        int32_t x2 = 0;
        int32_t y2 = 0;
        int32_t dur = 0;
        int32_t steps = 0;
        int32_t hold = 0;

        if (argc < 7 || argc > 9
            || !_parse_i32_range(argv[2], -16384, 16384, &x1)
            || !_parse_i32_range(argv[3], -16384, 16384, &y1)
            || !_parse_i32_range(argv[4], -16384, 16384, &x2)
            || !_parse_i32_range(argv[5], -16384, 16384, &y2)
            || !_parse_i32_range(argv[6], 1, 60000, &dur)
            || (argc >= 8 && !_parse_i32_range(argv[7], 0, 1000, &steps))
            || (argc == 9 && !_parse_i32_range(argv[8], 0, 60000, &hold)))
        {
            rt_kprintf("@IN:ERR reason=swipe_args\n");
            return -1;
        }
        cmd.kind = AT_INPUT_SWIPE;
        cmd.x1 = (int16_t)x1;
        cmd.y1 = (int16_t)y1;
        cmd.x2 = (int16_t)x2;
        cmd.y2 = (int16_t)y2;
        cmd.dur_ms = (uint16_t)dur;
        cmd.steps = (uint16_t)steps;
        cmd.hold_ms = (uint16_t)hold;
    }
    else if (strcmp(argv[1], "key") == 0)
    {
        int32_t dur = 50;

        if (argc < 3 || argc > 4
            || !_parse_keycode(argv[2], &cmd.key)
            || (argc == 4 && !_parse_i32_range(argv[3], 1, 60000, &dur)))
        {
            rt_kprintf("@IN:ERR reason=key_args\n");
            return -1;
        }
        cmd.kind = AT_INPUT_KEY;
        cmd.dur_ms = (uint16_t)dur;
    }
    else if (strcmp(argv[1], "enc") == 0)
    {
        int32_t enc = 0;

        if (argc != 3 || !_parse_i32_range(argv[2], -32767, 32767, &enc))
        {
            rt_kprintf("@IN:ERR reason=enc_args\n");
            return -1;
        }
        cmd.kind = AT_INPUT_ENC;
        cmd.enc_steps = (int16_t)enc;
    }
    else
    {
        rt_kprintf("@IN:ERR reason=unknown_subcmd\n");
        return -1;
    }

    if (!_input_queue_push(&cmd, &assigned_id))
    {
        rt_kprintf("@IN:ERR reason=queue_full\n");
        return -1;
    }

    rt_kprintf("@IN:QUEUED id=%lu\n", (unsigned long)assigned_id);
    return 0;
}
AT_MSH_EXPORT(ui_input, Inject LVGL touch / keypad / encoder input events);

static int ui_tree(int argc, char **argv)
{
    LV_UNUSED(argc);
    LV_UNUSED(argv);
    return _submit_sync_query(AT_QUERY_TREE, NULL, AT_QUERY_TIMEOUT_MS);
}
AT_MSH_EXPORT(ui_tree, Dump visible LVGL widget hierarchy);

static int ui_stats(int argc, char **argv)
{
    LV_UNUSED(argc);
    LV_UNUSED(argv);
    return _submit_sync_query(AT_QUERY_STATS, NULL, AT_QUERY_TIMEOUT_MS);
}
AT_MSH_EXPORT(ui_stats, Dump LVGL render frame statistics);

static int ui_snap(int argc, char **argv)
{
    struct lv_autotest_snap_req req;

    rt_memset(&req, 0, sizeof(req));
    if (argc == 5)
    {
        int32_t rx = 0;
        int32_t ry = 0;
        int32_t rw = 0;
        int32_t rh = 0;

        if (!_parse_i32_range(argv[1], -16384, 16384, &rx)
            || !_parse_i32_range(argv[2], -16384, 16384, &ry)
            || !_parse_i32_range(argv[3], 1, 16384, &rw)
            || !_parse_i32_range(argv[4], 1, 16384, &rh))
        {
            rt_kprintf("@SNAP:ERR reason=invalid_roi\n");
            return -1;
        }
        req.x = (int16_t)rx;
        req.y = (int16_t)ry;
        req.w = (int16_t)rw;
        req.h = (int16_t)rh;
        req.has_roi = true;
    }
    else if (argc == 1)
    {
        req.has_roi = false;
    }
    else
    {
        rt_kprintf("@SNAP:ERR reason=usage\n");
        return -1;
    }

    return _submit_sync_query(AT_QUERY_SNAP, &req, AT_SNAP_TIMEOUT_MS);
}
AT_MSH_EXPORT(ui_snap, Capture RGB565 LVGL screen or ROI snapshot);

void lv_autotest_set_pm_keepawake(bool enable)
{
#ifdef RT_USING_PM
    rt_base_t level;
    bool do_req = false;
    bool do_rel = false;

    level = rt_hw_interrupt_disable();
    if (enable && !s_pm_idle_locked)
    {
        s_pm_idle_locked = true;
        do_req = true;
    }
    else if (!enable && s_pm_idle_locked)
    {
        s_pm_idle_locked = false;
        do_rel = true;
    }
    rt_hw_interrupt_enable(level);

    if (do_req)
    {
        rt_pm_request(PM_SLEEP_MODE_IDLE);
    }
    else if (do_rel)
    {
        rt_pm_release(PM_SLEEP_MODE_IDLE);
    }
#else
    LV_UNUSED(enable);
#endif
}

int lv_autotest_init(void)
{
    if (s_initialized)
    {
        return 0;
    }

    /* Hold PM_SLEEP_MODE_IDLE by default during automated test builds so the
     * console UART RX interrupt stays active; suites testing low-power sleep
     * can release and re-acquire it via `ui_input pm 0` / `ui_input pm 1`. */
    lv_autotest_set_pm_keepawake(true);

    s_lvgl_thread = rt_thread_self();
    rt_mutex_init(&s_query_lock, "at_qlk", RT_IPC_FLAG_PRIO);
    rt_sem_init(&s_query_done, "at_qdn", 0, RT_IPC_FLAG_FIFO);

    _hook_display_monitor();
    _sync_input_devices(true);
    lv_timer_create(_autotest_service_timer_cb, AT_SERVICE_PERIOD_MS, NULL);

    s_initialized = true;
    return 0;
}

#endif /* LVGL_USING_AUTOTEST */
