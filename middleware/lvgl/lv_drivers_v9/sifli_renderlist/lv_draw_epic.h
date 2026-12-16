/*
 * SPDX-FileCopyrightText: 2019-2022 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */


#ifndef LV_DRAW_EPIC_H
#define LV_DRAW_EPIC_H

#ifdef __cplusplus
extern "C" {
#endif

/*********************
 *      INCLUDES
 *********************/

#include "../../lv_conf_internal.h"

#if LV_USE_DRAW_EPIC
#include "lv_draw_sw.h"

#include "drv_epic.h"
/*********************
 *      DEFINES
 *********************/
#define GPU_BLEND_EXP_MS     100
#define LV_EPIC_LOG     LV_LOG_INFO
/**********************
 *      TYPEDEFS
 **********************/

typedef lv_layer_t lv_epic_layer_t;

typedef struct
{
    EPIC_LayerConfigTypeDef layer;
    EPIC_LayerConfigTypeDef mask;
#ifdef EPIC_SUPPORT_TRANS_MATRIX
    sifli_matrix_3x3_t matrix;
#endif
} lv_draw_epic_transform_dsc_t;

#if defined(LV_EPIC_3DTEXTURE) && defined(EPIC_SUPPORT_TRANS_MATRIX)
/* Persistent, unpacked RGB565/RGB888/ARGB8565/ARGB8888 source. */
typedef struct
{
    const lv_image_dsc_t *src;
    lv_point_t pivot;           /* Relative to the untransformed destination, in pixels */
    int16_t pivot_z, z_offset;  /* Positive Z points towards the viewer */
    int16_t angle_x, angle_y, angle_z; /* Tenths of a degree, applied X then Y then Z */
    uint16_t zoom;              /* 256 = 1x */
    uint8_t fov;                /* Vertical field of view over destination height, degrees */
    lv_opa_t opa;
    bool h_flip, v_flip;
    const lv_point_t *quad;     /* Optional absolute TL, BL, BR, TR corners override pose */
} lv_epic_3d_dsc_t;
#endif

/**********************
 * GLOBAL PROTOTYPES
 **********************/

void lv_draw_buf_epic_init_handlers(void);

void lv_draw_epic_init(void);

void lv_draw_epic_deinit(void);

void lv_draw_epic_fill(lv_draw_task_t *draw_task, const lv_draw_fill_dsc_t *dsc,
                       const lv_area_t *coords);

void lv_draw_epic_img(lv_draw_task_t *draw_task, const lv_draw_image_dsc_t *dsc,
                      const lv_area_t *coords);

void lv_draw_epic_layer(lv_draw_task_t *draw_task, const lv_draw_image_dsc_t *draw_dsc,
                        const lv_area_t *coords);

void lv_draw_epic_label(lv_draw_task_t *draw_task, const lv_draw_label_dsc_t *dsc,
                        const lv_area_t *coords);

void lv_draw_epic_letter(lv_draw_task_t *draw_task, const lv_draw_letter_dsc_t *dsc,
                         const lv_area_t *coords);

void lv_draw_epic_border(lv_draw_task_t *draw_task, const lv_draw_border_dsc_t *dsc,
                         const lv_area_t *coords);
void lv_draw_epic_shadow(lv_draw_task_t *draw_task, const lv_draw_box_shadow_dsc_t *dsc,
                         const lv_area_t *coords);
void lv_draw_epic_arc(lv_draw_task_t *draw_task, const lv_draw_arc_dsc_t *dsc, const lv_area_t *coords);
void lv_draw_epic_line(lv_draw_task_t *draw_task, const lv_draw_line_dsc_t *dsc);

bool lv_draw_epic_retain_glyph_data(void *glyph_data);
bool lv_draw_epic_retain_image_layer(void *image);
EPIC_LayerConfigTypeDef *lv_draw_epic_image_prepare(const void *src, lv_opa_t opa,
                                                  lv_color_t color, EPIC_LayerConfigTypeDef *mask);
void lv_draw_epic_image_release(void *image);
bool lv_draw_epic_is_indexed(lv_color_format_t cf);
bool lv_draw_epic_colorkey_filter_mask(const lv_image_colorkey_t *key, uint8_t *mask);
EPIC_LayerConfigTypeDef *lv_draw_epic_image_prepare_dsc(const lv_draw_image_dsc_t *dsc,
                                                        EPIC_LayerConfigTypeDef *mask);
bool lv_draw_epic_bg_img(lv_draw_task_t *draw_task, const lv_draw_image_dsc_t *dsc,
                         const lv_area_t *coords);
bool lv_draw_epic_retain_bg_image(void *image);
void lv_draw_epic_release_bg_image(void *image);
void lv_draw_epic_mask_rect(lv_draw_task_t *draw_task, const lv_draw_mask_rect_dsc_t *dsc);
/* Unlike lv_draw_mask_rect, also accepts opaque destinations (clear to black). */
void lv_epic_mask_rect(lv_layer_t *layer, const lv_draw_mask_rect_dsc_t *dsc);
bool lv_draw_epic_retain_mask_data(void *mask);

bool lv_draw_epic_retain_image_data(void *image_data);

bool lv_draw_epic_retain_transform(sifli_matrix_3x3_t *matrix);

#ifdef LV_EPIC_3DTEXTURE
void lv_draw_epic_3d_execute(lv_draw_task_t *task);
#ifdef EPIC_SUPPORT_TRANS_MATRIX
void lv_epic_3d_dsc_init(lv_epic_3d_dsc_t *dsc);
rt_err_t lv_draw_epic_3d(lv_layer_t *layer, const lv_epic_3d_dsc_t *dsc, const lv_area_t *coords);
#endif
#endif

void lv_epic_submit_transform(lv_draw_task_t *task, const lv_draw_epic_transform_dsc_t *dsc);

/* Queue a private EPIC image task on the target LVGL layer. */
rt_err_t lv_draw_epic_transform(lv_layer_t *target, const EPIC_LayerConfigTypeDef *layer,
                              const EPIC_LayerConfigTypeDef *mask, const lv_area_t *clip);

bool lv_draw_epic_retain_layer_draw_buf(lv_draw_buf_t *draw_buf);

void lv_draw_epic_release_deferred_resources(void);

void render_list_set_display_pixel_align(lv_display_t *disp, uint32_t pixel_align);
drv_epic_render_buf *render_list_get_current_buf(void);
bool render_list_is_offscreen_layer(const lv_layer_t *layer);

int render_list_create_main_frame(lv_display_t *disp);
int render_list_submit_main_frame(void);
drv_epic_render_list_t render_list_get_current_frame_handle(void);
int render_list_release_by_handle(drv_epic_render_list_t rl);
/**********************
 *      MACROS
 **********************/
#endif /*LV_USE_DRAW_EPIC*/

#ifdef __cplusplus
} /*extern "C"*/
#endif

#endif /*LV_DRAW_EPIC_H*/
