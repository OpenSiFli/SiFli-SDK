/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "lv_draw_epic.h"

#if LV_USE_DRAW_EPIC
#include "app_mem.h"
#include "lv_epic_utils.h"
#include "../lv_image_decoder_private.h"
#include "../../stdlib/lv_string.h"
#include <stdint.h>

typedef struct
{
    EPIC_LayerConfigTypeDef image;
    lv_image_decoder_dsc_t decoder;
    uint8_t *file_data;
    uint8_t *repacked;
} epic_image_resource_t;

/* Called on the UI thread after the render list finishes using the pixels. */
void lv_draw_epic_image_release(void *image)
{
    epic_image_resource_t *resource = image;
    if (resource == NULL) return;
    if (resource->decoder.decoder) lv_image_decoder_close(&resource->decoder);
    app_free(resource->file_data);
    app_free(resource->repacked);
    app_free(resource);
}

bool lv_draw_epic_is_indexed(lv_color_format_t cf)
{
#ifdef EPIC_SUPPORT_L8
    if (cf == LV_COLOR_FORMAT_I8) return true;
#endif
#ifdef EPIC_SUPPORT_L4
    if (cf == LV_COLOR_FORMAT_I4) return true;
#endif
    (void)cf;
    return false;
}

/* Keep raw LVGL palette + index data intact even with streaming bin decoding. */
static bool open_indexed(epic_image_resource_t *resource, const void *src, lv_draw_buf_t *buf)
{
    lv_image_src_t type = lv_image_src_get_type(src);
    if (lv_image_decoder_get_info(src, &buf->header) != LV_RESULT_OK ||
        !lv_draw_epic_is_indexed(buf->header.cf)) return false;

    if (!(buf->header.flags & LV_IMAGE_FLAGS_COMPRESSED))
    {
        if (type == LV_IMAGE_SRC_VARIABLE)
        {
            const lv_image_dsc_t *image = src;
            if (image->header.cf == buf->header.cf)
            {
                buf->data = (uint8_t *)image->data;
                buf->data_size = image->data_size;
                return true;
            }
        }
        else if (type == LV_IMAGE_SRC_FILE && lv_strcmp(lv_fs_get_ext(src), "bin") == 0)
        {
            uint32_t palette_bytes = LV_COLOR_INDEXED_PALETTE_SIZE(buf->header.cf) * sizeof(lv_color32_t);
            uint32_t pixel_bytes = (uint32_t)buf->header.stride * buf->header.h;
            if (!pixel_bytes || pixel_bytes > UINT32_MAX - palette_bytes) return false;
            buf->data_size = palette_bytes + pixel_bytes;
            lv_fs_file_t file;
            if (lv_fs_open(&file, src, LV_FS_MODE_RD) != LV_FS_RES_OK) return false;
            uint32_t bytes_read = 0;
            bool ok = false;
            if (lv_fs_seek(&file, sizeof(lv_image_header_t), LV_FS_SEEK_SET) == LV_FS_RES_OK)
            {
                resource->file_data = app_malloc(buf->data_size);
                buf->data = resource->file_data;
                ok = buf->data && lv_fs_read(&file, buf->data, buf->data_size, &bytes_read) == LV_FS_RES_OK &&
                     bytes_read == buf->data_size;
            }
            lv_fs_close(&file);
            return ok;
        }
    }

    /* Encoded resources still belong to their registered decoder. */
    lv_image_decoder_args_t args = {.use_indexed = true, .no_cache = true};
    if (lv_image_decoder_open(&resource->decoder, src, &args) != LV_RESULT_OK)
    {
        resource->decoder.decoder = NULL;
        return false;
    }
    if (!resource->decoder.decoded) return false;
    *buf = *resource->decoder.decoded;
    return true;
}

/* A single shared compare mask can describe a closed RGB box only when
 * all channels span equally sized, aligned power-of-two intervals. */
bool lv_draw_epic_colorkey_filter_mask(const lv_image_colorkey_t *key, uint8_t *mask)
{
    lv_color_t low = key->low;
    lv_color_t high = key->high;
    uint8_t varying = low.red ^ high.red;
    if ((varying & (varying + 1u)) != 0 ||
        ((low.red | low.green | low.blue) & varying) != 0 ||
        (low.red | varying) != high.red ||
        (low.green | varying) != high.green ||
        (low.blue | varying) != high.blue)
        return false;

    /* EPIC FILTER_MASK marks bits to ignore in each RGB channel. */
    *mask = varying;
    return true;
}

static EPIC_LayerConfigTypeDef *indexed_prepare(const lv_draw_image_dsc_t *dsc)
{
    const lv_image_colorkey_t *key = dsc->colorkey;
    uint8_t filter_mask = 0;
    if (key && !lv_draw_epic_colorkey_filter_mask(key, &filter_mask))
    {
        LV_LOG_WARN("EPIC: Indexed color key range cannot be represented by one RGB mask");
        return NULL;
    }
    size_t size = sizeof(epic_image_resource_t);
    if (dsc->recolor_opa > LV_OPA_MIN)
    {
#ifdef EPIC_SUPPORT_COLOR_MATRIX
        size += 20 * sizeof(float);
#else
        LV_LOG_WARN("EPIC: Indexed recolor requires the color matrix engine");
        return NULL;
#endif
    }
    epic_image_resource_t *resource = app_malloc(size);
    if (resource == NULL) return NULL;
    *resource = (epic_image_resource_t){0};
    lv_draw_buf_t indexed = {0};
    const lv_draw_buf_t *buf = &indexed;
    if (!open_indexed(resource, dsc->src, &indexed) || !buf->data || !lv_draw_epic_is_indexed(buf->header.cf) ||
        !buf->header.w || !buf->header.h || (buf->header.flags & LV_IMAGE_FLAGS_PREMULTIPLIED))
        goto fail;

    uint32_t palette_count = LV_COLOR_INDEXED_PALETTE_SIZE(buf->header.cf);
    uint32_t palette_bytes = palette_count * sizeof(lv_color32_t);
    uint32_t stride = buf->header.stride;
    bool packed = buf->header.cf == LV_COLOR_FORMAT_I4;
    uint32_t row_bytes = packed ? (buf->header.w + 1u) / 2u : buf->header.w;
    if (stride < row_bytes || buf->data_size < palette_bytes ||
        stride > (buf->data_size - palette_bytes) / buf->header.h)
        goto fail;

    EPIC_LayerConfigTypeDef *image = &resource->image;
    HAL_EPIC_LayerConfigInit(image);
    image->color_mode = lv_img_2_epic_cf(buf->header.cf);
    image->lookup_table = buf->data;
    image->lookup_table_size = palette_count;
    image->width = buf->header.w;
    image->height = buf->header.h;
    image->total_width = stride;
    image->data = buf->data + palette_bytes;
    image->data_size = stride * image->height;
    if (packed)
    {
        /* LVGL stores the left pixel in the high nibble. EPIC pitch is in pixels. */
        if (stride > UINT16_MAX / 2u) goto fail;
        image->total_width = stride * 2u;
    }
    image->alpha = dsc->opa;
    if (key)
    {
        image->color_en = true;
        image->filter_mask = filter_mask;
        image->color_r = key->low.red;
        image->color_g = key->low.green;
        image->color_b = key->low.blue;
    }
#ifdef EPIC_SUPPORT_COLOR_MATRIX
    if (dsc->recolor_opa > LV_OPA_MIN)
    {
        /* The HAL programs the rows in A,R,G,B order. Keep palette alpha
         * and mix each RGB channel with a constant, after the CLUT lookup. */
        float mix = dsc->recolor_opa >= LV_OPA_MAX ? 1.0f : dsc->recolor_opa / 255.0f;
        float keep = 1.0f - mix;
        float matrix[4][5] = {
            {1, 0, 0, 0, 0},
            {0, keep, 0, 0, mix * dsc->recolor.red},
            {0, 0, keep, 0, mix * dsc->recolor.green},
            {0, 0, 0, keep, mix * dsc->recolor.blue},
        };
        image->color_matrix = (float *)(resource + 1);
        lv_memcpy(image->color_matrix, matrix, sizeof(matrix));
    }
#endif
    return image;
fail:
    lv_draw_epic_image_release(resource);
    return NULL;
}

EPIC_LayerConfigTypeDef *lv_draw_epic_image_prepare_dsc(const lv_draw_image_dsc_t *dsc,
                                                        EPIC_LayerConfigTypeDef *mask)
{
    if (lv_draw_epic_is_indexed(dsc->header.cf))
    {
        HAL_EPIC_LayerConfigInit(mask);
        return indexed_prepare(dsc);
    }
    return lv_draw_epic_image_prepare(dsc->src, dsc->opa, dsc->recolor, mask);
}

/* Keep the decoder/cache reference alive instead of copying its pixels.
 * Only byte strides that EPIC cannot express in pixels need repacking. */
EPIC_LayerConfigTypeDef *lv_draw_epic_image_prepare(const void *src, lv_opa_t opa,
                                                    lv_color_t color,
                                                    EPIC_LayerConfigTypeDef *mask)
{
    (void)color; /* Used for alpha-only images when EPIC_SUPPORT_A8 is enabled. */
    HAL_EPIC_LayerConfigInit(mask);
    epic_image_resource_t *resource = app_malloc(sizeof(*resource));
    if (resource == NULL) return NULL;
    *resource = (epic_image_resource_t){0};
    if (lv_image_decoder_open(&resource->decoder, src, NULL) != LV_RESULT_OK)
    {
        app_free(resource);
        return NULL;
    }

    EPIC_LayerConfigTypeDef *image = NULL;
    const lv_draw_buf_t *decoded = resource->decoder.decoded;
    if (resource->decoder.error_msg != NULL || decoded == NULL ||
        decoded->data == NULL || decoded->data_size == 0 ||
        decoded->header.w == 0 || decoded->header.h == 0)
        goto done;

    uint32_t color_mode;
    bool compressed = false;
    bool separate_alpha = false;
    if (decoded->header.flags & LV_IMAGE_FLAGS_EZIP)
    {
    #ifdef HAL_EZIP_MODULE_ENABLED
        color_mode = EPIC_INPUT_EZIP;
        compressed = true;
    #else
        goto done;
    #endif
    }
    else if (decoded->header.flags & LV_IMAGE_FLAGS_JPEG)
    {
    #ifdef EPIC_SUPPORT_JPEGD
        color_mode = EPIC_INPUT_JPEG;
        compressed = true;
    #else
        goto done;
    #endif
    }
    else
    {
        switch (decoded->header.cf)
        {
        case LV_COLOR_FORMAT_RGB565:
        case LV_COLOR_FORMAT_RGB888:
        case LV_COLOR_FORMAT_ARGB8888:
        case LV_COLOR_FORMAT_XRGB8888:
        case LV_COLOR_FORMAT_ARGB8565:
            break;
    #ifdef EPIC_SUPPORT_MASK
        case LV_COLOR_FORMAT_RGB565A8:
            separate_alpha = true;
            break;
    #endif
    #ifdef EPIC_SUPPORT_A8
        case LV_COLOR_FORMAT_A8:
            break;
    #endif
        default:
            goto done;
        }
        color_mode = lv_img_2_epic_cf(decoded->header.cf);
        if (decoded->header.flags & LV_IMAGE_FLAGS_PREMULTIPLIED)
            goto done;
    }

    size_t row_bytes = 0;
    size_t pixel_bytes = decoded->data_size;
    uint32_t pitch = decoded->header.w;
    bool repack = false;
    if (!compressed)
    {
        uint32_t color_size =
            separate_alpha ? 2 : lv_color_format_get_size(decoded->header.cf);
        row_bytes = (size_t)decoded->header.w * color_size;
        size_t source_size = (size_t)decoded->header.stride * decoded->header.h;
        if (color_size == 0 || decoded->header.stride < row_bytes)
            goto done;
        if (separate_alpha)
        {
            if (decoded->header.stride % 2 != 0 ||
                source_size > SIZE_MAX - source_size / 2)
                goto done;
            source_size += source_size / 2;
        }
        if (source_size > decoded->data_size)
            goto done;
        repack = decoded->header.stride % color_size != 0;
        if (!repack)
            pitch = decoded->header.stride / color_size;
        if (pitch > UINT16_MAX) goto done;
        size_t bytes_per_row =
            row_bytes + (separate_alpha ? decoded->header.w : 0);
        if (decoded->header.h > (SIZE_MAX - sizeof(*image)) / bytes_per_row)
            goto done;
        pixel_bytes = bytes_per_row * decoded->header.h;
    }
    if (pixel_bytes > SIZE_MAX - sizeof(*image) || pixel_bytes > UINT32_MAX)
        goto done;

    if (repack)
    {
        resource->repacked = app_malloc(pixel_bytes);
        if (resource->repacked == NULL) goto done;
    }
    image = &resource->image;
    HAL_EPIC_LayerConfigInit(image);
    image->data = repack ? resource->repacked : decoded->data;
    image->data_size = compressed ? decoded->data_size :
                       (repack ? row_bytes : decoded->header.stride) * decoded->header.h;
    image->color_mode = color_mode;
    image->alpha = opa;
    image->width = decoded->header.w;
    image->height = decoded->header.h;
    image->total_width = pitch;
    #ifdef EPIC_SUPPORT_A8
    if (color_mode == EPIC_INPUT_A8)
    {
        image->color_en = true;
        image->color_r = color.red;
        image->color_g = color.green;
        image->color_b = color.blue;
    }
    #endif
    if (repack)
    {
        /* EPIC expresses pitch in pixels. Repack rows to also handle RGB888
         * decoder strides that are aligned to bytes rather than whole pixels.
         */
        for (uint32_t row = 0; row < image->height; row++)
            lv_memcpy(image->data + row * row_bytes,
                      decoded->data + row * decoded->header.stride, row_bytes);
    }
    if (separate_alpha)
    {
        *mask = *image;
        mask->data = decoded->data + (size_t)decoded->header.stride * image->height;
        mask->data_size = (size_t)(decoded->header.stride / 2) * image->height;
        mask->color_mode = EPIC_INPUT_A8;
        mask->alpha = LV_OPA_COVER;
        mask->ax_mode = ALPHA_BLEND_MASK;
    }
    return image;
done:
    lv_draw_epic_image_release(resource);
    return NULL;
}

#endif /*LV_USE_DRAW_EPIC*/
