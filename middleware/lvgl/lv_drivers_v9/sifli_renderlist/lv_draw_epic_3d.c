/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "lv_draw_epic.h"

#if LV_USE_DRAW_EPIC && defined(LV_EPIC_3DTEXTURE)
#include "../lv_draw_3d.h"
#include "../lv_draw_private.h"
#include "../../misc/lv_area_private.h"

#ifdef EPIC_SUPPORT_TRANS_MATRIX
#include "lv_epic_utils.h"
#include <math.h>

#define EPIC_3D_MATRIX_ID 0x53463344u

void lv_epic_3d_dsc_init(lv_epic_3d_dsc_t *dsc)
{
    *dsc = (lv_epic_3d_dsc_t){.zoom = 256, .fov = 40, .opa = LV_OPA_COVER};
}

static bool is_texture_valid(const lv_image_dsc_t *src)
{
    if (!src || !src->data || !src->header.w || !src->header.h ||
        (src->header.flags & (LV_IMAGE_FLAGS_COMPRESSED | LV_IMAGE_FLAGS_PREMULTIPLIED))) return false;
    lv_color_format_t cf = src->header.cf;
    if (cf != LV_COLOR_FORMAT_RGB565 && cf != LV_COLOR_FORMAT_RGB888 &&
        cf != LV_COLOR_FORMAT_ARGB8565 && cf != LV_COLOR_FORMAT_ARGB8888) return false;
    unsigned bytes = lv_color_format_get_size(cf);
    /* SDK ROM images use zero stride for tightly packed rows. */
    uint32_t row = bytes * src->header.w;
    uint32_t stride = src->header.stride ? src->header.stride : row;
    return stride >= row && stride % bytes == 0 && stride <= src->data_size / src->header.h;
}

/* Project around the local pivot so a partial refresh never changes the camera. */
static bool transform_3d_vertices(const lv_epic_3d_dsc_t *dsc, const lv_area_t *area, sifli_quad_2d_t q)
{
    if (!dsc->quad && (!dsc->zoom || !dsc->fov || dsc->fov >= 180)) return false;
    float w = lv_area_get_width(area), h = lv_area_get_height(area);
    if (w <= 0 || h <= 0) return false;
    sifli_matrix_4x4_t rot;
    float distance = 0;
    if (!dsc->quad)
    {
        distance = h * 0.5f * sifli_get_perspective_scaling_factor(dsc->fov);
        sifli_identity_4x4(&rot);
        sifli_rotate_z(dsc->angle_z * 0.1f, &rot);
        sifli_rotate_y(dsc->angle_y * 0.1f, &rot);
        sifli_rotate_x(dsc->angle_x * 0.1f, &rot);
    }
    for (unsigned i = 0; i < 4; i++)
    {
        unsigned j = i;
        if (dsc->quad)
        {
            q[i] = (sifli_vertex_2d_t){dsc->quad[j].x, dsc->quad[j].y};
            continue;
        }
        sifli_vertex_3d_t v = {(j >= 2 ? w : 0) - dsc->pivot.x,
                               (j == 1 || j == 2 ? h : 0) - dsc->pivot.y, -dsc->pivot_z};
        sifli_mat_vertex_multiply_4x4(&rot, &v, &v);
        float depth = distance - (v.z + dsc->pivot_z + dsc->z_offset);
        if (depth <= 0.001f) return false;
        float scale = distance / depth * (dsc->zoom / 256.0f);
        q[i].x = area->x1 + (float)dsc->pivot.x + v.x * scale;
        q[i].y = area->y1 + (float)dsc->pivot.y + v.y * scale;
    }
    return true;
}

/* Solve the two perspective coefficients of the unit square -> convex quad
 * homography. A general trapezoid cannot be represented by an affine map. */
static bool calculate_texture_matrix(const sifli_quad_2d_t q, float w, float h, sifli_matrix_3x3_t *m, lv_area_t *bounds)
{
    float sign = 0;
    for (unsigned i = 0; i < 4; i++)
    {
        const sifli_vertex_2d_t a = q[i], b = q[(i + 1) % 4], c = q[(i + 2) % 4];
        float cross = (b.x - a.x) * (c.y - b.y) - (b.y - a.y) * (c.x - b.x);
        if (!(fabsf(a.x) < 32767 && fabsf(a.y) < 32767 && fabsf(cross) >= 1) || cross * sign < 0) return false;
        sign = cross;
        if (!i || a.x < bounds->x1) bounds->x1 = floorf(a.x);
        if (!i || a.y < bounds->y1) bounds->y1 = floorf(a.y);
        if (!i || a.x > bounds->x2 + 1) bounds->x2 = ceilf(a.x) - 1;
        if (!i || a.y > bounds->y2 + 1) bounds->y2 = ceilf(a.y) - 1;
    }
    float ax = q[3].x - q[2].x, ay = q[3].y - q[2].y;
    float bx = q[1].x - q[2].x, by = q[1].y - q[2].y;
    float dx = q[0].x - q[1].x - ax, dy = q[0].y - q[1].y - ay;
    float det = ax * by - ay * bx;
    float u = (dx * by - dy * bx) / det, v = (ax * dy - ay * dx) / det;
    *m = (sifli_matrix_3x3_t){.m = {
        {((1 + u) * q[3].x - q[0].x) / w, ((1 + v) * q[1].x - q[0].x) / h, q[0].x},
        {((1 + u) * q[3].y - q[0].y) / w, ((1 + v) * q[1].y - q[0].y) / h, q[0].y},
        {u / w, v / h, 1}}};
    return true;
}

rt_err_t lv_draw_epic_3d(lv_layer_t *layer, const lv_epic_3d_dsc_t *dsc, const lv_area_t *coords)
{
    if (!layer || !dsc || !coords || !is_texture_valid(dsc->src)) return -RT_EINVAL;
    if (dsc->opa <= LV_OPA_MIN) return RT_EOK;
    sifli_quad_2d_t q;
    sifli_matrix_3x3_t matrix;
    lv_area_t bounds;
    if (!transform_3d_vertices(dsc, coords, q) || !calculate_texture_matrix(q, dsc->src->header.w, dsc->src->header.h,
                                                   &matrix, &bounds)) return -RT_EINVAL;
    if (!lv_area_intersect(&bounds, &bounds, &layer->_clip_area)) return RT_EOK;
    /* Mirror source pixel centers, not the outer edge at width/height. */
    if (dsc->h_flip || dsc->v_flip)
    {
        sifli_mat_translate_3x3(dsc->h_flip ? dsc->src->header.w - 1 : 0,
                                dsc->v_flip ? dsc->src->header.h - 1 : 0, &matrix);
        sifli_mat_scale_3x3(dsc->h_flip ? -1 : 1, dsc->v_flip ? -1 : 1, &matrix);
    }
    lv_draw_3d_dsc_t texture;
    lv_draw_3d_dsc_init(&texture);
    texture.tex_id = dsc->src;
    texture.opa = dsc->opa;
    texture.base.id1 = EPIC_3D_MATRIX_ID;
    texture.base.user_data = lv_malloc(sizeof(matrix));
    if (!texture.base.user_data) return -RT_ENOMEM;
    lv_memcpy(texture.base.user_data, &matrix, sizeof(matrix));
    lv_draw_3d(layer, &texture, &bounds);
    return RT_EOK;
}

static void draw_texture_with_matrix(lv_draw_task_t *task, lv_draw_3d_dsc_t *tex)
{
    const lv_image_dsc_t *src = tex->tex_id;
    lv_draw_epic_transform_dsc_t transform;
    if (tex->base.id1 == EPIC_3D_MATRIX_ID && tex->base.user_data)
    {
        transform.matrix = *(sifli_matrix_3x3_t *)tex->base.user_data;
        lv_free(tex->base.user_data);
        tex->base.user_data = NULL;
    }
    else
    {
        if (!is_texture_valid(src)) return;
        lv_area_t a = task->area;
        float sx = (float)lv_area_get_width(&a) / src->header.w;
        float sy = (float)lv_area_get_height(&a) / src->header.h;
        sifli_identity_3x3(&transform.matrix);
        sifli_mat_translate_3x3(tex->h_flip ? a.x1 + (src->header.w - 1) * sx : a.x1,
                                tex->v_flip ? a.y1 + (src->header.h - 1) * sy : a.y1, &transform.matrix);
        sifli_mat_scale_3x3(tex->h_flip ? -sx : sx, tex->v_flip ? -sy : sy, &transform.matrix);
    }
    HAL_EPIC_LayerConfigInit(&transform.mask);
    EPIC_LayerConfigTypeDef *layer = &transform.layer;
    HAL_EPIC_LayerConfigInit(layer);
    layer->data = (uint8_t *)src->data;
    layer->data_size = src->data_size;
    layer->width = src->header.w;
    layer->height = src->header.h;
    layer->total_width = src->header.stride ? src->header.stride / lv_color_format_get_size(src->header.cf) : src->header.w;
    layer->color_mode = lv_img_2_epic_cf(src->header.cf);
    layer->alpha = tex->opa;
    layer->transform_cfg.trans_matrix = &transform.matrix;
    lv_epic_submit_transform(task, &transform);
}
#endif /* EPIC_SUPPORT_TRANS_MATRIX */

void lv_draw_epic_3d_execute(lv_draw_task_t *task)
{
    lv_draw_3d_dsc_t *tex = task->draw_dsc;
    const lv_image_dsc_t *src = tex->tex_id;
    if (!src || tex->opa <= LV_OPA_MIN) return;

    bool native = !tex->h_flip && !tex->v_flip && src->header.w == lv_area_get_width(&task->area) &&
                  src->header.h == lv_area_get_height(&task->area);
#ifdef EPIC_SUPPORT_TRANS_MATRIX
    if (!native || (tex->base.id1 == EPIC_3D_MATRIX_ID && tex->base.user_data))
    {
        draw_texture_with_matrix(task, tex);
        return;
    }
#else
    if (!native)
    {
        LV_LOG_WARN("EPIC: 3D textures require native size without flipping");
        return;
    }
#endif

    lv_draw_image_dsc_t img;
    lv_draw_image_dsc_init(&img);
    img.src = src;
    img.header = src->header;
    img.opa = tex->opa;
    lv_draw_epic_img(task, &img, &task->area);
}
#endif
