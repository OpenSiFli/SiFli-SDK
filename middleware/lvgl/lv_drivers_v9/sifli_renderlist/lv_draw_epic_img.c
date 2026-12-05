/*
 * SPDX-FileCopyrightText: 2019-2022 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */


/*********************
 *      INCLUDES
 *********************/

#include "lv_draw_epic.h"

#if LV_USE_DRAW_EPIC
#include "lv_epic_utils.h"

#include "../../misc/lv_area_private.h"
#include "blend/lv_draw_sw_blend_private.h"
#include "../lv_image_decoder_private.h"
#include "../lv_draw_image_private.h"
#include "../lv_draw_private.h"
#include "lv_draw_sw.h"

#include "../../display/lv_display.h"
#include "../../display/lv_display_private.h"
#include "../../misc/lv_log.h"
#include "../../core/lv_refr_private.h"
#include "../../stdlib/lv_mem.h"
#include "../../misc/lv_math.h"
#include "../../misc/lv_color.h"
#include "../../stdlib/lv_string.h"
#include "../../core/lv_global.h"

static void img_draw_transform(lv_draw_task_t *task);

/*********************
 *      DEFINES
 *********************/

/**********************
 *      TYPEDEFS
 **********************/

/**********************
 *  STATIC PROTOTYPES
 **********************/

static bool img_decoder_buf_is_persistent(const lv_image_decoder_dsc_t *dsc, const uint8_t *buf)
{
    if ((dsc == NULL) || (dsc->decoded == NULL) || (buf == NULL))
    {
        return false;
    }
    if ((dsc->src_type == LV_IMAGE_SRC_VARIABLE) && (dsc->src != NULL))
    {
        const lv_image_dsc_t *orig = (const lv_image_dsc_t *)dsc->src;
        return (orig->data == buf);
    }
    if ((dsc->src_type == LV_IMAGE_SRC_FILE) && (dsc->user_data == NULL))
    {
        /* Direct NOR XIP mappings explicitly bind mapped_image_handlers
         * (buf_free_cb == NULL); uncached or cached RAM file decoders (such as
         * LodePNG/bin_decoder) use standard freeable draw_buf handlers. */
        return (dsc->decoded->handlers != NULL) &&
               (dsc->decoded->handlers->buf_free_cb == NULL);
    }
    return false;
}

static inline uint8_t img_clamp_u8(int32_t v)
{
    return (v < 0) ? 0U : ((v > 255) ? 255U : (uint8_t)v);
}

static inline void img_yuv_to_rgb(uint8_t y_val, uint8_t u_val, uint8_t v_val,
                                  uint8_t *r_out, uint8_t *g_out, uint8_t *b_out)
{
    int32_t c = (int32_t)y_val - 16;
    int32_t d = (int32_t)u_val - 128;
    int32_t e = (int32_t)v_val - 128;
    if (c < 0) c = 0;
    *r_out = img_clamp_u8((298 * c + 409 * e + 128) >> 8);
    *g_out = img_clamp_u8((298 * c - 100 * d - 208 * e + 128) >> 8);
    *b_out = img_clamp_u8((298 * c + 516 * d + 128) >> 8);
}

static bool img_can_merge_to_argb8888(lv_color_format_t cf, const lv_color32_t *palette, uint16_t palette_cnt)
{
    switch (cf)
    {
    case LV_COLOR_FORMAT_ARGB8888:
    case LV_COLOR_FORMAT_XRGB8888:
    case LV_COLOR_FORMAT_RGB888:
    case LV_COLOR_FORMAT_ARGB8565:
    case LV_COLOR_FORMAT_RGB565:
    case LV_COLOR_FORMAT_RGB565_SWAPPED:
    case LV_COLOR_FORMAT_RGB565A8:
    case LV_COLOR_FORMAT_L8:
    case LV_COLOR_FORMAT_AL88:
    case LV_COLOR_FORMAT_A8:
    case LV_COLOR_FORMAT_A4:
    case LV_COLOR_FORMAT_A2:
    case LV_COLOR_FORMAT_A1:
    case LV_COLOR_FORMAT_I420:
    case LV_COLOR_FORMAT_YUY2:
    case LV_COLOR_FORMAT_UYVY:
        return true;
    case LV_COLOR_FORMAT_I1:
    case LV_COLOR_FORMAT_I2:
    case LV_COLOR_FORMAT_I4:
    case LV_COLOR_FORMAT_I8:
        return (palette != NULL) && (palette_cnt > 0U);
    default:
        return false;
    }
}

static uint8_t *img_merge_to_argb8888_retained(const uint8_t *src_buf, lv_color_format_t cf,
                                               uint32_t w, uint32_t h, uint32_t stride,
                                               const lv_color32_t *palette, uint16_t palette_cnt,
                                               lv_color_t recolor,
                                               const lv_area_t *img_coords,
                                               const uint8_t *mask_buf, uint32_t mask_stride,
                                               const lv_area_t *mask_area)
{
    if ((src_buf == NULL) || (w == 0U) || (h == 0U) || !img_can_merge_to_argb8888(cf, palette, palette_cnt))
    {
        return NULL;
    }
    if (stride == 0U)
    {
        uint32_t bpp = lv_color_format_get_bpp(cf);
        stride = ((w * bpp) + 7U) >> 3;
    }
    uint32_t dst_bytes = w * h * 4U;
    uint8_t *dst_buf = (uint8_t *)lv_malloc(dst_bytes);
    if (dst_buf == NULL)
    {
        return NULL;
    }
    if (!lv_draw_epic_retain_glyph_data(dst_buf))
    {
        lv_free(dst_buf);
        return NULL;
    }

    uint32_t alpha_stride = stride >> 1;
    const uint8_t *alpha_base = (cf == LV_COLOR_FORMAT_RGB565A8) ? (src_buf + stride * h) : NULL;
    uint32_t uv_stride = (stride + 1U) >> 1;
    const uint8_t *u_plane = (cf == LV_COLOR_FORMAT_I420) ? (src_buf + stride * h) : NULL;
    const uint8_t *v_plane = (cf == LV_COLOR_FORMAT_I420) ? (u_plane + uv_stride * ((h + 1U) >> 1)) : NULL;
    int32_t mask_w = (mask_area != NULL) ? lv_area_get_width(mask_area) : 0;
    int32_t mask_h = (mask_area != NULL) ? lv_area_get_height(mask_area) : 0;

    for (uint32_t y = 0; y < h; y++)
    {
        const uint8_t *row = src_buf + y * stride;
        const uint8_t *a_row = (alpha_base != NULL) ? (alpha_base + y * alpha_stride) : NULL;
        uint8_t *dst_row = dst_buf + y * w * 4U;
        for (uint32_t x = 0; x < w; x++)
        {
            uint8_t b = 0U, g = 0U, r = 0U, a = 0xFFU;
            if (cf == LV_COLOR_FORMAT_ARGB8888)
            {
                b = row[x * 4U + 0U];
                g = row[x * 4U + 1U];
                r = row[x * 4U + 2U];
                a = row[x * 4U + 3U];
            }
            else if (cf == LV_COLOR_FORMAT_XRGB8888)
            {
                b = row[x * 4U + 0U];
                g = row[x * 4U + 1U];
                r = row[x * 4U + 2U];
            }
            else if (cf == LV_COLOR_FORMAT_RGB888)
            {
                b = row[x * 3U + 0U];
                g = row[x * 3U + 1U];
                r = row[x * 3U + 2U];
            }
            else if (cf == LV_COLOR_FORMAT_ARGB8565)
            {
                uint16_t px = (uint16_t)row[x * 3U + 0U] | ((uint16_t)row[x * 3U + 1U] << 8);
                uint8_t r5 = (uint8_t)((px >> 11) & 0x1FU);
                uint8_t g6 = (uint8_t)((px >> 5) & 0x3FU);
                uint8_t b5 = (uint8_t)(px & 0x1FU);
                b = (uint8_t)((b5 << 3) | (b5 >> 2));
                g = (uint8_t)((g6 << 2) | (g6 >> 4));
                r = (uint8_t)((r5 << 3) | (r5 >> 2));
                a = row[x * 3U + 2U];
            }
            else if ((cf == LV_COLOR_FORMAT_RGB565) || (cf == LV_COLOR_FORMAT_RGB565_SWAPPED) ||
                     (cf == LV_COLOR_FORMAT_RGB565A8))
            {
                uint16_t px = (cf == LV_COLOR_FORMAT_RGB565_SWAPPED)
                              ? (uint16_t)(((uint16_t)row[x * 2U] << 8) | row[x * 2U + 1U])
                              : ((const uint16_t *)row)[x];
                uint8_t r5 = (uint8_t)((px >> 11) & 0x1FU);
                uint8_t g6 = (uint8_t)((px >> 5) & 0x3FU);
                uint8_t b5 = (uint8_t)(px & 0x1FU);
                b = (uint8_t)((b5 << 3) | (b5 >> 2));
                g = (uint8_t)((g6 << 2) | (g6 >> 4));
                r = (uint8_t)((r5 << 3) | (r5 >> 2));
                if (a_row != NULL)
                {
                    a = a_row[x];
                }
            }
            else if (cf == LV_COLOR_FORMAT_L8)
            {
                b = g = r = row[x];
            }
            else if (cf == LV_COLOR_FORMAT_AL88)
            {
                b = g = r = row[x * 2U + 0U];
                a = row[x * 2U + 1U];
            }
            else if ((cf == LV_COLOR_FORMAT_A8) || (cf == LV_COLOR_FORMAT_A4) ||
                     (cf == LV_COLOR_FORMAT_A2) || (cf == LV_COLOR_FORMAT_A1))
            {
                b = recolor.blue;
                g = recolor.green;
                r = recolor.red;
                if (cf == LV_COLOR_FORMAT_A8)
                {
                    a = row[x];
                }
                else if (cf == LV_COLOR_FORMAT_A4)
                {
                    uint8_t v = (row[x >> 1] >> (4U - 4U * (x & 1U))) & 0x0FU;
                    a = (uint8_t)((v << 4) | v);
                }
                else if (cf == LV_COLOR_FORMAT_A2)
                {
                    uint8_t v = (row[x >> 2] >> (6U - 2U * (x & 3U))) & 0x03U;
                    a = (uint8_t)(v * 85U);
                }
                else
                {
                    uint8_t v = (row[x >> 3] >> (7U - (x & 7U))) & 0x01U;
                    a = v ? 0xFFU : 0x00U;
                }
            }
            else if (LV_COLOR_FORMAT_IS_INDEXED(cf))
            {
                uint8_t idx = 0U;
                if (cf == LV_COLOR_FORMAT_I8)
                {
                    idx = row[x];
                }
                else if (cf == LV_COLOR_FORMAT_I4)
                {
                    idx = (row[x >> 1] >> (4U - 4U * (x & 1U))) & 0x0FU;
                }
                else if (cf == LV_COLOR_FORMAT_I2)
                {
                    idx = (row[x >> 2] >> (6U - 2U * (x & 3U))) & 0x03U;
                }
                else if (cf == LV_COLOR_FORMAT_I1)
                {
                    idx = (row[x >> 3] >> (7U - (x & 7U))) & 0x01U;
                }
                if (idx < palette_cnt)
                {
                    b = palette[idx].blue;
                    g = palette[idx].green;
                    r = palette[idx].red;
                    a = palette[idx].alpha;
                }
            }
            else if (cf == LV_COLOR_FORMAT_I420)
            {
                uint8_t yv = row[x];
                uint8_t uv = u_plane[(y >> 1) * uv_stride + (x >> 1)];
                uint8_t vv = v_plane[(y >> 1) * uv_stride + (x >> 1)];
                img_yuv_to_rgb(yv, uv, vv, &r, &g, &b);
            }
            else if ((cf == LV_COLOR_FORMAT_YUY2) || (cf == LV_COLOR_FORMAT_UYVY))
            {
                const uint8_t *pair = row + (x & ~1U) * 2U;
                uint8_t yv = (cf == LV_COLOR_FORMAT_YUY2)
                             ? pair[(x & 1U) ? 2U : 0U]
                             : pair[(x & 1U) ? 3U : 1U];
                uint8_t uv = (cf == LV_COLOR_FORMAT_YUY2) ? pair[1U] : pair[0U];
                uint8_t vv = (cf == LV_COLOR_FORMAT_YUY2) ? pair[3U] : pair[2U];
                img_yuv_to_rgb(yv, uv, vv, &r, &g, &b);
            }

            if ((mask_buf != NULL) && (mask_area != NULL) && (img_coords != NULL))
            {
                int32_t mx = (img_coords->x1 + (int32_t)x) - mask_area->x1;
                int32_t my = (img_coords->y1 + (int32_t)y) - mask_area->y1;
                if ((mx >= 0) && (mx < mask_w) && (my >= 0) && (my < mask_h))
                {
                    uint8_t ma = mask_buf[(uint32_t)my * mask_stride + (uint32_t)mx];
                    a = LV_OPA_MIX2(a, ma);
                }
                else
                {
                    a = 0U;
                }
            }

            dst_row[x * 4U + 0U] = b;
            dst_row[x * 4U + 1U] = g;
            dst_row[x * 4U + 2U] = r;
            dst_row[x * 4U + 3U] = a;
        }
    }
    return dst_buf;
}

static void img_draw_core(lv_draw_task_t *draw_task, const lv_draw_image_dsc_t *draw_dsc,
                          const lv_image_decoder_dsc_t *decoder_dsc, lv_draw_image_sup_t *sup,
                          const lv_area_t *img_coords, const lv_area_t *clipped_img_area);
static bool img_cf_can_overwrite_dst(lv_color_format_t cf);

/**********************
 *  STATIC VARIABLES
 **********************/
#define _draw_info LV_GLOBAL_DEFAULT()->draw_info

/**********************
 *      MACROS
 **********************/

/**********************
 *   GLOBAL FUNCTIONS
 **********************/

void lv_draw_epic_layer(lv_draw_task_t *draw_task, const lv_draw_image_dsc_t *draw_dsc, const lv_area_t *coords)
{
    lv_layer_t *layer_to_draw = (draw_dsc != NULL) ? (lv_layer_t *)draw_dsc->src : NULL;

    if ((layer_to_draw == NULL) || (layer_to_draw->draw_buf == NULL))
    {
        return;
    }

    if (draw_dsc->blend_mode != LV_BLEND_MODE_NORMAL)
    {
        LV_LOG_WARN("EPIC: Skip layer draw in render-list mode for non-normal blend mode %d", draw_dsc->blend_mode);
        lv_draw_epic_retire_sub_layer(layer_to_draw);
        return;
    }

    lv_draw_buf_t *retained_draw_buf = layer_to_draw->draw_buf;
    if (!lv_draw_epic_retain_sub_layer(layer_to_draw))
    {
        LV_LOG_ERROR("EPIC: Failed to retain layer draw buffer before recording layer draw");
        lv_draw_epic_retire_sub_layer(layer_to_draw);
        return;
    }

    lv_draw_image_dsc_t new_draw_dsc = *draw_dsc;
    new_draw_dsc.src = retained_draw_buf;
    lv_draw_epic_img(draw_task, &new_draw_dsc, coords);
#if LV_USE_LAYER_DEBUG || LV_USE_PARALLEL_DRAW_DEBUG
    lv_area_t area_rot;
    lv_area_copy(&area_rot, coords);
    if (draw_dsc->rotation || draw_dsc->scale_x != LV_SCALE_NONE || draw_dsc->scale_y != LV_SCALE_NONE)
    {
        int32_t w = lv_area_get_width(coords);
        int32_t h = lv_area_get_height(coords);

        _lv_image_buf_get_transformed_area(&area_rot, w, h, draw_dsc->rotation, draw_dsc->scale_x, draw_dsc->scale_y,
                                           &draw_dsc->pivot);

        area_rot.x1 += coords->x1;
        area_rot.y1 += coords->y1;
        area_rot.x2 += coords->x1;
        area_rot.y2 += coords->y1;
    }
    lv_area_t draw_area;
    if (!lv_area_intersect(&draw_area, &area_rot, &draw_task->clip_area)) return;
#endif

#if LV_USE_LAYER_DEBUG
    lv_draw_fill_dsc_t fill_dsc;
    lv_draw_fill_dsc_init(&fill_dsc);
    fill_dsc.color = lv_color_hex(layer_to_draw->color_format == LV_COLOR_FORMAT_ARGB8888 ? 0xff0000 : 0x00ff00);
    fill_dsc.opa = LV_OPA_20;
    lv_draw_sw_fill(draw_task, &fill_dsc, &area_rot);

    lv_draw_border_dsc_t border_dsc;
    lv_draw_border_dsc_init(&border_dsc);
    border_dsc.color = fill_dsc.color;
    border_dsc.opa = LV_OPA_60;
    border_dsc.width = 2;
    lv_draw_sw_border(draw_task, &border_dsc, &area_rot);

#endif

#if LV_USE_PARALLEL_DRAW_DEBUG
    uint32_t idx = 0;
    lv_draw_task_t *draw_task_tmp = _draw_info.unit_head;
    while (draw_task_tmp != draw_task)
    {
        draw_task_tmp = draw_task_tmp->next;
        idx++;
    }

    lv_draw_fill_dsc_t fill_dsc;
    lv_draw_rect_dsc_init(&fill_dsc);
    fill_dsc.color = lv_palette_main(idx % _LV_PALETTE_LAST);
    fill_dsc.opa = LV_OPA_10;
    lv_draw_sw_fill(draw_task, &fill_dsc, &area_rot);

    lv_draw_border_dsc_t border_dsc;
    lv_draw_border_dsc_init(&border_dsc);
    border_dsc.color = lv_palette_main(idx % _LV_PALETTE_LAST);
    border_dsc.opa = LV_OPA_100;
    border_dsc.width = 2;
    lv_draw_sw_border(draw_task, &border_dsc, &area_rot);

    lv_point_t txt_size;
    lv_text_get_size(&txt_size, "W", LV_FONT_DEFAULT, 0, 0, 100, LV_TEXT_FLAG_NONE);

    lv_area_t txt_area;
    txt_area.x1 = draw_area.x1;
    txt_area.x2 = draw_area.x1 + txt_size.x - 1;
    txt_area.y2 = draw_area.y2;
    txt_area.y1 = draw_area.y2 - txt_size.y + 1;

    lv_draw_fill_dsc_init(&fill_dsc);
    fill_dsc.color = lv_color_black();
    lv_draw_sw_fill(draw_task, &fill_dsc, &txt_area);

    char buf[8];
    lv_snprintf(buf, sizeof(buf), "%d", idx);
    lv_draw_label_dsc_t label_dsc;
    lv_draw_label_dsc_init(&label_dsc);
    label_dsc.color = lv_color_white();
    label_dsc.text = buf;
    lv_draw_sw_label(draw_task, &label_dsc, &txt_area);
#endif
}
void lv_draw_epic_img(lv_draw_task_t *draw_task, const lv_draw_image_dsc_t *draw_dsc,
                      const lv_area_t *coords)
{
    if (draw_dsc->src == NULL && draw_dsc->base.user_data != NULL)
    {
        img_draw_transform(draw_task);
        return;
    }

    if (draw_dsc->blend_mode != LV_BLEND_MODE_NORMAL)
    {
        LV_LOG_WARN("EPIC: Skip image draw in render-list mode for non-normal blend mode %d", draw_dsc->blend_mode);
        return;
    }

    if (lv_draw_epic_bg_img(draw_task, draw_dsc, coords))
        return;

    if (!draw_dsc->tile)
    {
        lv_draw_image_normal_helper(draw_task, draw_dsc, coords, img_draw_core);
    }
    else
    {
        lv_draw_image_tiled_helper(draw_task, draw_dsc, coords, img_draw_core);
    }
}

rt_err_t lv_draw_epic_transform(lv_layer_t *target, const EPIC_LayerConfigTypeDef *layer,
                              const EPIC_LayerConfigTypeDef *mask, const lv_area_t *clip)
{
    lv_area_t area;
    if (!lv_area_intersect(&area, clip, &target->_clip_area)) return RT_EOK;

    lv_draw_epic_transform_dsc_t *dsc = lv_malloc_zeroed(sizeof(*dsc));
    if (dsc == NULL) return -RT_ENOMEM;
    dsc->layer = *layer;
    HAL_EPIC_LayerConfigInit(&dsc->mask);
    if (mask) dsc->mask = *mask;
#ifdef EPIC_SUPPORT_TRANS_MATRIX
    if (layer->transform_cfg.trans_matrix)
    {
        dsc->matrix = *layer->transform_cfg.trans_matrix;
        dsc->layer.transform_cfg.trans_matrix = &dsc->matrix;
    }
#endif

    lv_draw_task_t *task = lv_draw_add_task(target, &area, LV_DRAW_TASK_TYPE_IMAGE);
    lv_draw_image_dsc_t *image_dsc = lv_draw_task_get_image_dsc(task);
    lv_draw_image_dsc_init(image_dsc);
    image_dsc->base.user_data = dsc;
    lv_draw_finalize_task_creation(target, task);
    return RT_EOK;
}

static void img_draw_transform(lv_draw_task_t *task)
{
    lv_draw_image_dsc_t *image_dsc = task->draw_dsc;
    lv_draw_epic_transform_dsc_t *dsc = image_dsc->base.user_data;
    image_dsc->base.user_data = NULL;
    drv_epic_render_buf *render_buf = render_list_get_current_buf();
    if (render_buf == NULL) goto done;

    int32_t offset_x, offset_y;
    lv_epic_get_coord_offset(task, &offset_x, &offset_y, NULL);
    lv_area_t draw_area;
    lv_epic_area_to_render_coords(&task->area, offset_x, offset_y, &draw_area);
    if (!lv_epic_clip_area_by_render_buf(&draw_area, render_buf)) goto done;

    EPIC_LayerConfigTypeDef layer = dsc->layer;

#ifdef EPIC_SUPPORT_TRANS_MATRIX
    sifli_matrix_3x3_t *matrix = NULL;
    if (layer.transform_cfg.trans_matrix)
    {
        matrix = lv_malloc(sizeof(*matrix));
        LV_ASSERT_MALLOC(matrix);
        if (matrix == NULL) goto done;
        /* Move the projected destination from display to layer-buffer space. */
        sifli_matrix_3x3_t translation;
        sifli_identity_3x3(&translation);
        sifli_mat_translate_3x3(-offset_x, -offset_y, &translation);
        sifli_mat_multiply_3x3(&translation, layer.transform_cfg.trans_matrix, matrix);
        if (!lv_draw_epic_retain_transform(matrix))
        {
            lv_free(matrix);
            LV_ASSERT(0);
            goto done;
        }
    }
    else
#endif
    {
        layer.x_offset -= offset_x;
        layer.y_offset -= offset_y;
    }

    drv_epic_operation *op = drv_epic_alloc_op(render_buf);
    LV_ASSERT_NULL(op);
    if (op == NULL) goto done;

    op->op = DRV_EPIC_DRAW_IMAGE;
    op->clip_area.x0 = draw_area.x1;
    op->clip_area.y0 = draw_area.y1;
    op->clip_area.x1 = draw_area.x2;
    op->clip_area.y1 = draw_area.y2;
    op->mask = dsc->mask;
    op->mask.x_offset -= offset_x;
    op->mask.y_offset -= offset_y;
    op->desc.blend.layer = layer;
#ifdef EPIC_SUPPORT_TRANS_MATRIX
    op->desc.blend.layer.transform_cfg.trans_matrix = matrix;
#endif
    op->desc.blend.use_dest_as_bg = EPIC_BLEND_MODE_NORMAL;
    rt_err_t err = drv_epic_commit_op(op);
    RT_ASSERT(err == RT_EOK);

done:
    lv_free(dsc);
}

/**********************
 *   STATIC FUNCTIONS
 **********************/

static void img_draw_core(lv_draw_task_t *draw_task, const lv_draw_image_dsc_t *draw_dsc,
                          const lv_image_decoder_dsc_t *decoder_dsc, lv_draw_image_sup_t *sup,
                          const lv_area_t *img_coords, const lv_area_t *clipped_img_area)
{
    const lv_draw_buf_t *decoded = decoder_dsc->decoded;
    const uint8_t *src_buf = decoded->data;
    lv_color_format_t cf = decoded->header.cf;
    uint32_t img_total_width;

#ifndef EPIC_SUPPORT_JPEGD
    if (decoded->header.flags & LV_IMAGE_FLAGS_JPEG)
    {
        LV_LOG_WARN("EPIC JPEG input is not supported on this chip\n");
        return;
    }
#endif

    if (decoded->header.flags & (LV_IMAGE_FLAGS_EZIP | LV_IMAGE_FLAGS_JPEG))
        img_total_width = decoded->header.w;
    else
        img_total_width = decoded->header.stride / lv_color_format_get_size(cf);

    if (src_buf)
    {
        drv_epic_render_buf *render_buf = render_list_get_current_buf();
        if (render_buf == NULL) {
            LV_LOG_ERROR("EPIC: No render buffer available for image operation\n");
            return;
        }

        int32_t coord_offset_x = 0;
        int32_t coord_offset_y = 0;
        bool is_sub_layer = false;
        lv_epic_get_coord_offset(draw_task, &coord_offset_x, &coord_offset_y, &is_sub_layer);

        lv_area_t op_clip_area;
        lv_epic_area_to_render_coords(clipped_img_area, coord_offset_x, coord_offset_y, &op_clip_area);

        if (!lv_epic_clip_area_by_render_buf(&op_clip_area, render_buf)) 
        {
            return;
        }

        const uint8_t *effective_src = src_buf;
        uint32_t effective_data_size = decoded->data_size;
        const uint8_t *effective_palette = (const uint8_t *)decoder_dsc->palette;
        uint16_t effective_palette_size = (decoder_dsc->palette_size > EPIC_MAX_LOOKUP_TABLE_CNT)
                                          ? EPIC_MAX_LOOKUP_TABLE_CNT
                                          : (uint16_t)decoder_dsc->palette_size;
        bool has_transform = (((draw_dsc->rotation + 3600) % 3600) != 0) ||
                             (draw_dsc->scale_x != LV_SCALE_NONE) ||
                             (draw_dsc->scale_y != LV_SCALE_NONE);

#ifdef EPIC_SUPPORT_MASK
        const uint8_t *ext_mask_buf = NULL;
        uint32_t ext_mask_stride = 0U;
        lv_area_t ext_mask_src_area = {0, 0, -1, -1};
        lv_area_t ext_mask_render_area = {0, 0, -1, -1};
        if (draw_dsc->bitmap_mask_src != NULL)
        {
            lv_image_decoder_dsc_t mask_dec;
            lv_result_t mres = lv_image_decoder_open(&mask_dec, draw_dsc->bitmap_mask_src, NULL);
            if ((mres == LV_RESULT_OK) && (mask_dec.decoded != NULL) &&
                (mask_dec.decoded->data != NULL) &&
                ((mask_dec.decoded->header.cf == LV_COLOR_FORMAT_A8) ||
                 (mask_dec.decoded->header.cf == LV_COLOR_FORMAT_L8)))
            {
                const lv_draw_buf_t *mdec = mask_dec.decoded;
                uint32_t mstride = (mdec->header.stride != 0U) ? mdec->header.stride : mdec->header.w;
                uint32_t mbytes = (mdec->data_size != 0U) ? mdec->data_size : (mstride * mdec->header.h);
                const uint8_t *mdata = mdec->data;

                const lv_area_t *image_area = (lv_area_get_width(&draw_dsc->image_area) < 0)
                                              ? img_coords : &draw_dsc->image_area;
                lv_area_set(&ext_mask_src_area, 0, 0, mdec->header.w - 1, mdec->header.h - 1);
                lv_area_align(image_area, &ext_mask_src_area, LV_ALIGN_CENTER, 0, 0);

                if (has_transform)
                {
                    lv_area_t src_intersect;
                    if (!lv_area_intersect(&src_intersect, img_coords, &ext_mask_src_area))
                    {
                        lv_image_decoder_close(&mask_dec);
                        return;
                    }
                    if (!(decoded->header.flags & (LV_IMAGE_FLAGS_EZIP | LV_IMAGE_FLAGS_JPEG)))
                    {
                        uint8_t *merged = img_merge_to_argb8888_retained(
                            src_buf, cf, decoded->header.w, decoded->header.h, decoded->header.stride,
                            decoder_dsc->palette, effective_palette_size, draw_dsc->recolor,
                            img_coords, mdata, mstride, &ext_mask_src_area);
                        lv_image_decoder_close(&mask_dec);
                        if (merged == NULL)
                        {
                            LV_LOG_ERROR("EPIC: Failed to pre-apply bitmap mask before transform\n");
                            return;
                        }
                        effective_src = merged;
                        cf = LV_COLOR_FORMAT_ARGB8888;
                        img_total_width = decoded->header.w;
                        effective_data_size = (uint32_t)decoded->header.w * decoded->header.h * 4U;
                    }
                    else
                    {
                        LV_LOG_WARN("EPIC: Hardware compressed EZIP/JPEG image cannot apply bitmap_mask_src with transform\n");
                        lv_image_decoder_close(&mask_dec);
                    }
                }
                else
                {
                    lv_epic_area_to_render_coords(&ext_mask_src_area, coord_offset_x, coord_offset_y, &ext_mask_render_area);
                    if (!lv_area_intersect(&op_clip_area, &op_clip_area, &ext_mask_render_area))
                    {
                        lv_image_decoder_close(&mask_dec);
                        return;
                    }

                    if (!img_decoder_buf_is_persistent(&mask_dec, mdata) && (mbytes > 0U))
                    {
                        uint8_t *retained_mask = (uint8_t *)lv_malloc(mbytes);
                        if (retained_mask == NULL)
                        {
                            lv_image_decoder_close(&mask_dec);
                            LV_LOG_ERROR("EPIC: Failed to retain bitmap mask (%u bytes)\n", mbytes);
                            return;
                        }
                        lv_memcpy(retained_mask, mdata, mbytes);
                        if (!lv_draw_epic_retain_glyph_data(retained_mask))
                        {
                            lv_free(retained_mask);
                            lv_image_decoder_close(&mask_dec);
                            LV_LOG_ERROR("EPIC: Failed to register retained bitmap mask\n");
                            return;
                        }
                        ext_mask_buf = retained_mask;
                    }
                    else
                    {
                        ext_mask_buf = mdata;
                    }
                    ext_mask_stride = mstride;
                    lv_image_decoder_close(&mask_dec);
                }
            }
            else if (mres == LV_RESULT_OK)
            {
                lv_image_decoder_close(&mask_dec);
            }
        }
#endif /* EPIC_SUPPORT_MASK */

        /* Retain decoder-owned EZIP/JPEG input until the render list is done.
         * The 58X decoder retains its RGB draw buffer in decoder_close(). */
        if ((decoded->header.flags & (LV_IMAGE_FLAGS_EZIP | LV_IMAGE_FLAGS_JPEG)) &&
            decoder_dsc->user_data != NULL)
        {
            if (!lv_draw_epic_retain_image_data(decoder_dsc->user_data))
            {
                LV_LOG_ERROR("EPIC: Failed to retain JPEG file data\n");
                return;
            }
            ((lv_image_decoder_dsc_t *)decoder_dsc)->user_data = NULL;
        }
        else if (!(decoded->header.flags & (LV_IMAGE_FLAGS_EZIP | LV_IMAGE_FLAGS_JPEG)))
        {
            if ((cf == LV_COLOR_FORMAT_RGB565A8) && (has_transform || (draw_dsc->bitmap_mask_src != NULL)))
            {
                /* EPIC mask layers do not inherit color-layer transforms and have
                 * a single hardware mask slot; pre-merge RGB565 + A8 into ARGB8888. */
                uint8_t *merged = img_merge_to_argb8888_retained(
                    src_buf, cf, decoded->header.w, decoded->header.h, decoded->header.stride,
                    NULL, 0U, draw_dsc->recolor, NULL, NULL, 0U, NULL);
                if (merged == NULL)
                {
                    LV_LOG_ERROR("EPIC: Failed to merge RGB565A8 buffer\n");
                    return;
                }
                effective_src = merged;
                cf = LV_COLOR_FORMAT_ARGB8888;
                img_total_width = decoded->header.w;
                effective_data_size = (uint32_t)decoded->header.w * decoded->header.h * 4U;
            }
            else if (effective_src == src_buf)
            {
                bool is_persistent = img_decoder_buf_is_persistent(decoder_dsc, src_buf);
                if (!is_persistent && decoded->data_size > 0U)
                {
                    uint8_t *retained = (uint8_t *)lv_malloc(decoded->data_size);
                    if (retained == NULL)
                    {
                        LV_LOG_ERROR("EPIC: Failed to retain decoded image (%u bytes)\n", decoded->data_size);
                        return;
                    }
                    lv_memcpy(retained, src_buf, decoded->data_size);
                    if (!lv_draw_epic_retain_glyph_data(retained))
                    {
                        lv_free(retained);
                        LV_LOG_ERROR("EPIC: Failed to register retained decoded image\n");
                        return;
                    }
                    effective_src = retained;
                }
            }

            if ((lv_img_2_epic_cf(cf) == EPIC_INPUT_L8) &&
                (cf != LV_COLOR_FORMAT_L8) &&
                (decoder_dsc->palette != NULL) &&
                (effective_palette_size > 0U))
            {
                uint32_t pal_bytes = (uint32_t)effective_palette_size * sizeof(lv_color32_t);
                uint8_t *retained_pal = (uint8_t *)lv_malloc(pal_bytes);
                if (retained_pal == NULL)
                {
                    LV_LOG_ERROR("EPIC: Failed to retain palette (%u bytes)\n", pal_bytes);
                    return;
                }
                lv_memcpy(retained_pal, decoder_dsc->palette, pal_bytes);
                if (!lv_draw_epic_retain_glyph_data(retained_pal))
                {
                    lv_free(retained_pal);
                    LV_LOG_ERROR("EPIC: Failed to register retained palette\n");
                    return;
                }
                effective_palette = retained_pal;
            }
        }

        drv_epic_operation *op = drv_epic_alloc_op(render_buf);
        if (op == NULL) {
            LV_LOG("EPIC: Failed to allocate EPIC operation, returning\n");
            return;
        }

        op->op = DRV_EPIC_DRAW_IMAGE;
        op->clip_area.x0 = op_clip_area.x1;
        op->clip_area.y0 = op_clip_area.y1;
        op->clip_area.x1 = op_clip_area.x2;
        op->clip_area.y1 = op_clip_area.y2;

        HAL_EPIC_LayerConfigInit(&op->desc.blend.layer);

        op->desc.blend.layer.transform_cfg.angle   = (draw_dsc->rotation + 3600) % 3600;
        op->desc.blend.layer.transform_cfg.pivot_x = draw_dsc->pivot.x;
        op->desc.blend.layer.transform_cfg.pivot_y = draw_dsc->pivot.y;
        op->desc.blend.layer.transform_cfg.scale_x = LV_SCALE_NONE * EPIC_INPUT_SCALE_NONE / (uint32_t)draw_dsc->scale_x;
        op->desc.blend.layer.transform_cfg.scale_y = LV_SCALE_NONE * EPIC_INPUT_SCALE_NONE / (uint32_t)draw_dsc->scale_y;

        op->desc.blend.layer.alpha = draw_dsc->opa;
        op->desc.blend.layer.x_offset = img_coords->x1 - coord_offset_x;
        op->desc.blend.layer.y_offset = img_coords->y1 - coord_offset_y;

#ifdef EPIC_SUPPORT_JPEGD
        if (decoded->header.flags & LV_IMAGE_FLAGS_JPEG)
            op->desc.blend.layer.color_mode = EPIC_INPUT_JPEG;
        else if (decoded->header.flags & (LV_IMAGE_FLAGS_EZIP | LV_IMAGE_FLAGS_USER1))
#else
        if (decoded->header.flags & (LV_IMAGE_FLAGS_EZIP | LV_IMAGE_FLAGS_USER1))
#endif
            op->desc.blend.layer.color_mode = EPIC_INPUT_EZIP;
        else
            op->desc.blend.layer.color_mode = lv_img_2_epic_cf(cf);

        op->desc.blend.layer.data = (uint8_t *)effective_src;
        op->desc.blend.layer.data_size = effective_data_size;

        op->desc.blend.layer.width = lv_area_get_width(img_coords);
        op->desc.blend.layer.height = lv_area_get_height(img_coords);
        op->desc.blend.layer.total_width = img_total_width;

        if (EPIC_INPUT_A8 == op->desc.blend.layer.color_mode)
        {
            op->desc.blend.layer.color_en = true;
            op->desc.blend.layer.color_r = draw_dsc->recolor.red;
            op->desc.blend.layer.color_g = draw_dsc->recolor.green;
            op->desc.blend.layer.color_b = draw_dsc->recolor.blue;
        }
        else if (EPIC_INPUT_L8 == op->desc.blend.layer.color_mode)
        {
#ifdef EPIC_SUPPORT_L8
            if (LV_COLOR_FORMAT_L8 == cf)
            {
                op->desc.blend.layer.lookup_table = (uint8_t *)HAL_EPIC_GetLinearGrayCLUT();
                op->desc.blend.layer.lookup_table_size = EPIC_MAX_LOOKUP_TABLE_CNT;
            }
            else if ((effective_palette != NULL) && (effective_palette_size > 0U))
            {
                op->desc.blend.layer.lookup_table = (uint8_t *)effective_palette;
                op->desc.blend.layer.lookup_table_size = effective_palette_size;
            }
            else
            {
                op->desc.blend.layer.lookup_table = (uint8_t *)HAL_EPIC_GetLinearGrayCLUT();
                op->desc.blend.layer.lookup_table_size = EPIC_MAX_LOOKUP_TABLE_CNT;
            }
#else
            op->desc.blend.layer.lookup_table = (uint8_t *)effective_palette;
            op->desc.blend.layer.lookup_table_size = effective_palette_size;
#endif
        }
        else
        {
            op->desc.blend.layer.color_en = false;
        }

#ifdef EPIC_SUPPORT_MASK
        if (LV_COLOR_FORMAT_RGB565A8 == cf)
        {
            HAL_EPIC_LayerConfigInit(&op->mask);
            op->mask.alpha = draw_dsc->opa;
            op->mask.x_offset = op->desc.blend.layer.x_offset;
            op->mask.y_offset = op->desc.blend.layer.y_offset;
            op->mask.color_mode = EPIC_INPUT_A8;
            op->mask.data = (uint8_t *)effective_src + (uint32_t)decoded->header.stride * decoded->header.h;
            op->mask.ax_mode = ALPHA_BLEND_OVERWRITE;
            op->mask.width = op->desc.blend.layer.width;
            op->mask.height = op->desc.blend.layer.height;
            op->mask.total_width = decoded->header.stride >> 1;
            HAL_EPIC_LayerSetDataOffset((EPIC_BlendingDataType *)&op->mask, op->clip_area.x0, op->clip_area.y0);
            op->mask.x_offset = op->clip_area.x0;
            op->mask.y_offset = op->clip_area.y0;
            op->mask.width = HAL_EPIC_AreaWidth(&op->clip_area);
            op->mask.height = HAL_EPIC_AreaHeight(&op->clip_area);
        }
        else if (ext_mask_buf != NULL)
        {
            HAL_EPIC_LayerConfigInit(&op->mask);
            op->mask.alpha = 255;
            op->mask.x_offset = ext_mask_render_area.x1;
            op->mask.y_offset = ext_mask_render_area.y1;
            op->mask.color_mode = EPIC_INPUT_A8;
            op->mask.data = (uint8_t *)ext_mask_buf;
            op->mask.ax_mode = ALPHA_BLEND_MASK;
            op->mask.width = lv_area_get_width(&ext_mask_render_area);
            op->mask.height = lv_area_get_height(&ext_mask_render_area);
            op->mask.total_width = ext_mask_stride;
            HAL_EPIC_LayerSetDataOffset((EPIC_BlendingDataType *)&op->mask, op->clip_area.x0, op->clip_area.y0);
            op->mask.x_offset = op->clip_area.x0;
            op->mask.y_offset = op->clip_area.y0;
            op->mask.width = HAL_EPIC_AreaWidth(&op->clip_area);
            op->mask.height = HAL_EPIC_AreaHeight(&op->clip_area);
        }
#endif /* EPIC_SUPPORT_MASK */

        bool no_transform = (op->desc.blend.layer.transform_cfg.angle == 0)
                            && (op->desc.blend.layer.transform_cfg.scale_x == EPIC_INPUT_SCALE_NONE)
                            && (op->desc.blend.layer.transform_cfg.scale_y == EPIC_INPUT_SCALE_NONE);
        bool can_overwrite_dst = no_transform
                                 && (draw_dsc->opa >= LV_OPA_MAX)
                                 && !(decoded->header.flags & (LV_IMAGE_FLAGS_EZIP | LV_IMAGE_FLAGS_USER1 | LV_IMAGE_FLAGS_JPEG))
                                 && (op->mask.data == NULL)
                                 && img_cf_can_overwrite_dst(cf);
        op->desc.blend.use_dest_as_bg = can_overwrite_dst ? EPIC_BLEND_MODE_OVERWRITE : EPIC_BLEND_MODE_NORMAL;

        drv_epic_commit_op(op);
    }
}

static bool img_cf_can_overwrite_dst(lv_color_format_t cf)
{
    switch (cf)
    {
    case LV_COLOR_FORMAT_RGB565:
    case LV_COLOR_FORMAT_RGB888:
    case LV_COLOR_FORMAT_XRGB8888:
    case LV_COLOR_FORMAT_L8:
        return true;
    default:
        return false;
    }
}




#endif /*LV_USE_DRAW_EPIC*/
