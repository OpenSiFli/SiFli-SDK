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
#include "lv_draw_sw_mask_private.h"
#include "../lv_draw_private.h"
#include "lv_draw_sw.h"


#include "blend/lv_draw_sw_blend_private.h"
#include "lv_draw_sw_grad.h"

#if LV_GRADIENT_MAX_STOPS > DRV_EPIC_GRADIENT_STOP_MAX
#error "LV_GRADIENT_MAX_STOPS exceeds the EPIC gradient operation capacity"
#endif

/*********************
 *      DEFINES
 *********************/

/**********************
 *      TYPEDEFS
 **********************/

/**********************
 *  STATIC PROTOTYPES
 **********************/

/**********************
 *  STATIC VARIABLES
 **********************/

/**********************
 *      MACROS
 **********************/

/**********************
 *   GLOBAL FUNCTIONS
 **********************/

/* A constant gradient needs neither interpolation nor a pixel buffer. */
static bool gradient_is_constant(const lv_grad_dsc_t *grad)
{
    const lv_grad_stop_t *first = &grad->stops[0];
    for (uint8_t i = 1; i < grad->stops_count; i++)
    {
        const lv_grad_stop_t *stop = &grad->stops[i];
        if (stop->color.red != first->color.red || stop->color.green != first->color.green ||
            stop->color.blue != first->color.blue || stop->opa != first->opa)
            return false;
    }
    return true;
}

static uint32_t gradient_stop_argb(const lv_grad_stop_t *stop, lv_opa_t opa)
{
    uint32_t alpha = ((uint32_t)stop->opa * opa + 127) / 255;
    return (alpha << 24) | ((uint32_t)stop->color.red << 16) |
           ((uint32_t)stop->color.green << 8) | stop->color.blue;
}

/* RECT scales a 2x2 ARGB image. Keep its scale-register restriction separate
 * from the gradient's color/geometry capabilities. */
static bool gradient_rect_size_supported(int32_t width, int32_t height)
{
    return width > 0 && height > 0 && width <= EPIC_INPUT_SCALE_NONE &&
           height <= EPIC_INPUT_SCALE_NONE;
}

/* Four-corner interpolation represents one affine color interval. PAD regions
 * may be constant; crossing a stop or a repeat boundary requires CPU colors.
 * Test the original rectangle, so clipping never restarts the gradient. */
static bool gradient_rect_colors(const lv_draw_fill_dsc_t *dsc, const lv_area_t *coords,
                                  rect_vertex_color_t *colors)
{
    const lv_grad_dsc_t *grad = &dsc->grad;
    int32_t width = lv_area_get_width(coords);
    int32_t height = lv_area_get_height(coords);
    if (!gradient_rect_size_supported(width, height)) return false;

    float t[4];
    if (grad->dir == LV_GRAD_DIR_HOR || grad->dir == LV_GRAD_DIR_VER)
    {
        /* LVGL's simple horizontal/vertical gradients do not use extend. */
        float end = (grad->dir == LV_GRAD_DIR_HOR ? width : height) > 1 ? 1.0f : 0.0f;
        t[0] = 0.0f;
        t[1] = grad->dir == LV_GRAD_DIR_HOR ? end : 0.0f;
        t[2] = grad->dir == LV_GRAD_DIR_VER ? end : 0.0f;
        t[3] = end;
    }
    else if (grad->dir == LV_GRAD_DIR_LINEAR && grad->extend == LV_GRAD_EXTEND_PAD)
    {
        float sx = lv_pct_to_px(grad->params.linear.start.x, width);
        float sy = lv_pct_to_px(grad->params.linear.start.y, height);
        float dx = lv_pct_to_px(grad->params.linear.end.x, width) - sx;
        float dy = lv_pct_to_px(grad->params.linear.end.y, height) - sy;
        float length2 = dx * dx + dy * dy;
        if (length2 == 0.0f) return false;
        t[0] = (-sx * dx - sy * dy) / length2;
        t[1] = t[0] + (width - 1) * dx / length2;
        t[2] = t[0] + (height - 1) * dy / length2;
        t[3] = t[1] + t[2] - t[0];
    }
    else
    {
        return false;
    }

    float low = t[0], high = t[0];
    for (uint8_t i = 0; i < 4; i++)
    {
        t[i] *= 255.0f;
        low = i == 0 || t[i] < low ? t[i] : low;
        high = i == 0 || t[i] > high ? t[i] : high;
    }

    uint8_t first = 0, last = grad->stops_count - 1;
    if (high <= grad->stops[0].frac)
        last = 0;
    else if (low >= grad->stops[last].frac)
        first = last;
    else
    {
        bool interval_found = false;
        for (uint8_t i = 1; i < grad->stops_count; i++)
        {
            if (grad->stops[i].frac > grad->stops[i - 1].frac &&
                low >= grad->stops[i - 1].frac && high <= grad->stops[i].frac)
            {
                first = i - 1;
                last = i;
                interval_found = true;
                break;
            }
        }
        if (!interval_found) return false;
    }

    uint32_t argb[4];
    for (uint8_t i = 0; i < 4; i++)
    {
        lv_grad_stop_t stop = grad->stops[first];
        if (first != last)
        {
            const lv_grad_stop_t *end = &grad->stops[last];
            float mix = (t[i] - stop.frac) / (end->frac - stop.frac);
            stop.color.red += (int32_t)((end->color.red - stop.color.red) * mix);
            stop.color.green += (int32_t)((end->color.green - stop.color.green) * mix);
            stop.color.blue += (int32_t)((end->color.blue - stop.color.blue) * mix);
            stop.opa += (int32_t)((end->opa - stop.opa) * mix);
        }
        argb[i] = gradient_stop_argb(&stop, dsc->opa);
    }
    colors->tl = argb[0];
    colors->tr = argb[1];
    colors->bl = argb[2];
    colors->br = argb[3];
    return true;
}

/* Collect disjoint color intervals in the current list. The original area
 * supplies the rounded outline; only the gradient map and clip are per tile. */
static void collect_axis_gradient(drv_epic_render_buf *render_buf,
                                  const lv_draw_fill_dsc_t *dsc,
                                  const lv_area_t *area, const lv_area_t *clip)
{
    bool horizontal = dsc->grad.dir == LV_GRAD_DIR_HOR;
    int32_t length = horizontal ? lv_area_get_width(area) : lv_area_get_height(area);
    int32_t origin = horizontal ? area->x1 : area->y1;
    int32_t first = (horizontal ? clip->x1 : clip->y1) - origin;
    int32_t limit = (horizontal ? clip->x2 : clip->y2) - origin + 1;
    for (int32_t start = first; start < limit;)
    {
        int32_t end = LV_MIN(limit, start + EPIC_INPUT_SCALE_NONE);
        for (uint8_t i = 0; i < dsc->grad.stops_count; i++)
        {
            int32_t boundary = (int32_t)dsc->grad.stops[i].frac * length >> 8;
            if (boundary > start && boundary < end) end = boundary;
        }
        lv_grad_stop_t colors[2];
        lv_draw_sw_grad_color_calculate(&dsc->grad, length, start,
                                        &colors[0].color, &colors[0].opa);
        lv_draw_sw_grad_color_calculate(&dsc->grad, length, end - 1,
                                        &colors[1].color, &colors[1].opa);
        uint32_t argb0 = gradient_stop_argb(&colors[0], dsc->opa);
        uint32_t argb1 = gradient_stop_argb(&colors[1], dsc->opa);
        int32_t cross_first = horizontal ? clip->y1 : clip->x1;
        int32_t cross_limit = (horizontal ? clip->y2 : clip->x2) + 1;
        for (int32_t cross = cross_first; cross < cross_limit;)
        {
            int32_t cross_end = LV_MIN(cross_limit, cross + EPIC_INPUT_SCALE_NONE);
            EPIC_AreaTypeDef tile;
            tile.x0 = horizontal ? origin + start : cross;
            tile.x1 = horizontal ? origin + end - 1 : cross_end - 1;
            tile.y0 = horizontal ? cross : origin + start;
            tile.y1 = horizontal ? cross_end - 1 : origin + end - 1;
            drv_epic_operation *op = drv_epic_alloc_op(render_buf);
            if (op == NULL)
            {
                LV_LOG_ERROR("EPIC: Failed to allocate gradient rectangle");
                return;
            }
            op->op = DRV_EPIC_DRAW_RECT;
            op->clip_area = tile;
            op->desc.rectangle.area = (EPIC_AreaTypeDef){area->x1, area->y1, area->x2, area->y2};
            op->desc.rectangle.radius = dsc->radius;
            op->desc.rectangle.top_fillet = dsc->radius != 0;
            op->desc.rectangle.bot_fillet = dsc->radius != 0;
            op->desc.rectangle.argb8888 = argb0;
            op->desc.rectangle.grad_color_en = 1;
            op->desc.rectangle.grad_area_en = 1;
            op->desc.rectangle.grad_area = tile;
            op->desc.rectangle.grad_color.tl = argb0;
            op->desc.rectangle.grad_color.tr = horizontal ? argb1 : argb0;
            op->desc.rectangle.grad_color.bl = horizontal ? argb0 : argb1;
            op->desc.rectangle.grad_color.br = argb1;
            drv_epic_commit_op(op);
            cross = cross_end;
        }
        start = end;
    }
}

void lv_draw_epic_fill(lv_draw_task_t *draw_task, const lv_draw_fill_dsc_t *dsc,
                       const lv_area_t *coords)
{
    if (dsc->opa <= (lv_opa_t)LV_OPA_MIN)
        return;

    lv_layer_t *layer = draw_task->target_layer;

    lv_area_t blend_area;
    if (!lv_area_intersect(&blend_area, coords, &draw_task->clip_area))
        return;

    if (!lv_area_intersect(&blend_area, &blend_area, &layer->buf_area))
        return;

    lv_grad_dir_t grad_dir = (lv_grad_dir_t) dsc->grad.dir;

    drv_epic_render_buf *render_buf = render_list_get_current_buf();
    if (render_buf == NULL) {
        LV_LOG_ERROR("EPIC: No render buffer available for fill operation\n");
        return;
    }

    int32_t coord_offset_x = 0;
    int32_t coord_offset_y = 0;
    bool is_sub_layer = false;
    lv_epic_get_coord_offset(draw_task, &coord_offset_x, &coord_offset_y, &is_sub_layer);

    lv_area_t op_blend_area;
    lv_epic_area_to_render_coords(&blend_area, coord_offset_x, coord_offset_y, &op_blend_area);

    if (!lv_epic_clip_area_by_render_buf(&op_blend_area, render_buf))
    {
        return;
    }

    bool gradient = grad_dir != LV_GRAD_DIR_NONE;
    if (gradient && (dsc->grad.stops_count == 0 ||
                     dsc->grad.stops_count > DRV_EPIC_GRADIENT_STOP_MAX))
        return;

    if (gradient && (grad_dir > LV_GRAD_DIR_CONICAL || dsc->grad.extend > LV_GRAD_EXTEND_REFLECT))
    {
        LV_LOG_ERROR("EPIC: Invalid gradient descriptor");
        return;
    }
    for (uint8_t i = 1; gradient && i < dsc->grad.stops_count; i++)
    {
        if (dsc->grad.stops[i].frac < dsc->grad.stops[i - 1].frac)
        {
            LV_LOG_ERROR("EPIC: Gradient stops must be ordered");
            return;
        }
    }

    uint32_t solid_color = ((uint32_t)dsc->opa << 24) | ((uint32_t)dsc->color.red << 16) |
                           ((uint32_t)dsc->color.green << 8) | dsc->color.blue;
    if (gradient && gradient_is_constant(&dsc->grad))
    {
        solid_color = gradient_stop_argb(&dsc->grad.stops[0], dsc->opa);
        gradient = false;
    }
    rect_vertex_color_t rect_colors;
    bool rect_gradient = gradient && gradient_rect_colors(dsc, coords, &rect_colors);

    if (gradient && !rect_gradient && (grad_dir == LV_GRAD_DIR_HOR || grad_dir == LV_GRAD_DIR_VER))
    {
        lv_area_t area;
        lv_epic_area_to_render_coords(coords, coord_offset_x, coord_offset_y, &area);
        collect_axis_gradient(render_buf, dsc, &area, &op_blend_area);
        return;
    }

    drv_epic_operation *op = drv_epic_alloc_op(render_buf);
    if (op == NULL)
    {
        LV_LOG("EPIC: Failed to allocate fill operation\n");
        return;
    }

    op->clip_area.x0 = op_blend_area.x1;
    op->clip_area.y0 = op_blend_area.y1;
    op->clip_area.x1 = op_blend_area.x2;
    op->clip_area.y1 = op_blend_area.y2;
    op->op = DRV_EPIC_DRAW_FILL;

    if (gradient && !rect_gradient)
    {
        lv_area_t rect_area_local;
        lv_epic_area_to_render_coords(coords, coord_offset_x, coord_offset_y, &rect_area_local);
        op->desc.fill.type = DRV_EPIC_FILL_GRADIENT;
        drv_epic_gradient_t *out = &op->desc.fill.gradient;
        out->area.x0 = rect_area_local.x1;
        out->area.y0 = rect_area_local.y1;
        out->area.x1 = rect_area_local.x2;
        out->area.y1 = rect_area_local.y2;
        out->radius = dsc->radius;
        out->direction = (uint8_t)grad_dir;
        out->extend = (uint8_t)dsc->grad.extend;
        out->stop_count = dsc->grad.stops_count;
        out->opa = dsc->opa;
        for (uint8_t i = 0; i < out->stop_count; i++)
        {
            out->stops[i].r = dsc->grad.stops[i].color.red;
            out->stops[i].g = dsc->grad.stops[i].color.green;
            out->stops[i].b = dsc->grad.stops[i].color.blue;
            out->stops[i].opa = dsc->grad.stops[i].opa;
            out->stops[i].frac = dsc->grad.stops[i].frac;
        }

        int32_t width = lv_area_get_width(coords);
        int32_t height = lv_area_get_height(coords);
        if (grad_dir == LV_GRAD_DIR_LINEAR)
        {
            out->p[0] = lv_pct_to_px(dsc->grad.params.linear.start.x, width);
            out->p[1] = lv_pct_to_px(dsc->grad.params.linear.start.y, height);
            out->p[2] = lv_pct_to_px(dsc->grad.params.linear.end.x, width);
            out->p[3] = lv_pct_to_px(dsc->grad.params.linear.end.y, height);
        }
        else if (grad_dir == LV_GRAD_DIR_RADIAL)
        {
            out->p[0] = lv_pct_to_px(dsc->grad.params.radial.focal.x, width);
            out->p[1] = lv_pct_to_px(dsc->grad.params.radial.focal.y, height);
            out->p[2] = lv_pct_to_px(dsc->grad.params.radial.focal_extent.x, width);
            out->p[3] = lv_pct_to_px(dsc->grad.params.radial.focal_extent.y, height);
            out->p[4] = lv_pct_to_px(dsc->grad.params.radial.end.x, width);
            out->p[5] = lv_pct_to_px(dsc->grad.params.radial.end.y, height);
            out->p[6] = lv_pct_to_px(dsc->grad.params.radial.end_extent.x, width);
            out->p[7] = lv_pct_to_px(dsc->grad.params.radial.end_extent.y, height);
        }
        else if (grad_dir == LV_GRAD_DIR_CONICAL)
        {
            out->p[0] = lv_pct_to_px(dsc->grad.params.conical.center.x, width);
            out->p[1] = lv_pct_to_px(dsc->grad.params.conical.center.y, height);
            out->start_angle = dsc->grad.params.conical.start_angle;
            out->end_angle = dsc->grad.params.conical.end_angle;
        }
    }
    else if (rect_gradient || dsc->radius != 0 || (solid_color >> 24) < LV_OPA_MAX)
    {
        lv_area_t rect_area_local;
        lv_epic_area_to_render_coords(coords, coord_offset_x, coord_offset_y, &rect_area_local);

        op->op = DRV_EPIC_DRAW_RECT;
        op->desc.rectangle.area.x0 = rect_area_local.x1;
        op->desc.rectangle.area.y0 = rect_area_local.y1;
        op->desc.rectangle.area.x1 = rect_area_local.x2;
        op->desc.rectangle.area.y1 = rect_area_local.y2;
        op->desc.rectangle.radius = dsc->radius;
        op->desc.rectangle.top_fillet = (dsc->radius != 0) ? 1 : 0;
        op->desc.rectangle.bot_fillet = (dsc->radius != 0) ? 1 : 0;
        op->desc.rectangle.grad_color_en = rect_gradient;
        op->desc.rectangle.argb8888 = solid_color;
        if (rect_gradient) op->desc.rectangle.grad_color = rect_colors;
    }
    else
    {
        op->desc.fill.type = DRV_EPIC_FILL_SOLID;
        op->desc.fill.r = (uint8_t)(solid_color >> 16);
        op->desc.fill.g = (uint8_t)(solid_color >> 8);
        op->desc.fill.b = (uint8_t)solid_color;
        op->desc.fill.opa = (uint8_t)(solid_color >> 24);
    }

    drv_epic_commit_op(op);
}

/**********************
 *   STATIC FUNCTIONS
 **********************/


#endif /*LV_USE_DRAW_EPIC*/
