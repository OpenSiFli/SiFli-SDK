/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * LVGL v8 static page demo.
 *
 * Each page is a fixed composition that exercises a family of the LVGL v8 APIs
 * used by the SDK examples under example/multimedia/lvgl (lvgl_v8_*).  This file
 * only builds the widget tree: page switching, the FPS/CPU/heap measurement,
 * the snapshot stream and the host-side report live in main.c and tools/, so a
 * page can also be looked at on its own, by eye on the panel.
 *
 * Page layout:
 *   0 obj/style          core object, style, area and state APIs
 *   1 label/span         lv_label, long modes, recolor, spangroup, text APIs
 *   2 image/canvas       lv_img, lv_imgbtn, lv_animimg, lv_canvas, draw dsc
 *   3 chart/meter        lv_chart, lv_meter, lv_arc, lv_bar, lv_slider
 *   4 table/list         lv_table, lv_list, lv_btnmatrix, dropdown, roller,
 *                        spinbox
 *   5 input              checkbox, switch, textarea, keyboard, led, line,
 *                        spinner, colorwheel
 *   6 containers         tabview, tileview, win, menu
 *   7 calendar/msgbox    lv_msgbox, lv_calendar
 *   8 layout/anim        flex, grid, scroll, animation, timer, event, group
 *   9 menu/honeycomb     watch mainmenu: 19 ezip icons in a hex grid, zoomed
 *  10 clock/rotate_bg    watch face "rotate_bg": ezip bg + rotating hands
 *  11 clock/simple       watch face "simple": large-ezip bg + 3 rotating hands
 *  12 clock/dial         watch face "dial": large-ezip bg zoom-to-fit + hands
 *  13 msg/dropdown       watch pull-down notification list (multi-size fonts)
 */
#include <rtthread.h>
#include "lvgl.h"
#include "bench_pages.h"
#include "bench_img.h"
#include "bench_font.h"
#include "bench_watch_res.h"

/* ------------------------------------------------------------------------- */
/* Resolution adaptation                                                    */
/*                                                                           */
/* Pages are designed for 390x450; absolute pixels are scaled to the screen. */
/* Special values such as LV_PCT / LV_SIZE_CONTENT (>= LV_COORD_SET_SPEC)   */
/* pass through unchanged; new pages call (lv_obj_xxx)(...) for real pixels. */
/* ------------------------------------------------------------------------- */
#define BENCH_REF_HOR 390
#define BENCH_REF_VER 450

static lv_coord_t bench_scale_x(lv_coord_t v)
{
    if (LV_COORD_IS_SPEC(v))
        return v;
    return (lv_coord_t)((int32_t)v * lv_disp_get_hor_res(NULL) / BENCH_REF_HOR);
}

static lv_coord_t bench_scale_y(lv_coord_t v)
{
    if (LV_COORD_IS_SPEC(v))
        return v;
    return (lv_coord_t)((int32_t)v * lv_disp_get_ver_res(NULL) / BENCH_REF_VER);
}

#define lv_obj_set_pos(o, x, y)        lv_obj_set_pos(o, bench_scale_x(x), bench_scale_y(y))
#define lv_obj_set_size(o, w, h)       lv_obj_set_size(o, bench_scale_x(w), bench_scale_y(h))
#define lv_obj_set_x(o, x)             lv_obj_set_x(o, bench_scale_x(x))
#define lv_obj_set_y(o, y)             lv_obj_set_y(o, bench_scale_y(y))
#define lv_obj_set_width(o, w)         lv_obj_set_width(o, bench_scale_x(w))
#define lv_obj_set_height(o, h)        lv_obj_set_height(o, bench_scale_y(h))
#define lv_obj_align(o, a, x, y)       lv_obj_align(o, a, bench_scale_x(x), bench_scale_y(y))
#define lv_obj_align_to(o, b, a, x, y) lv_obj_align_to(o, b, a, bench_scale_x(x), bench_scale_y(y))

/* ------------------------------------------------------------------------- */
/* shared state                                                              */
/* ------------------------------------------------------------------------- */

static lv_obj_t *cur_scr;
static lv_obj_t *title_lbl;
static uint8_t styles_ready;

static lv_style_t st_card;
static lv_style_t st_border;
static lv_style_t st_grad;
static lv_style_t st_text;

/* persistent buffers used by the image/canvas page */
static uint16_t cv_buf[64 * 64];
static uint16_t px_buf[32 * 32];
static lv_img_dsc_t px_dsc;

/* persistent buffers used by the chart page */
static lv_coord_t chart_vals[10] = {10, 40, 25, 60, 80, 55, 70, 30, 45, 90};

/* persistent layout descriptors */
static lv_coord_t grid_col_dsc[] = {LV_GRID_FR(1), LV_GRID_FR(1), LV_GRID_FR(1), LV_GRID_TEMPLATE_LAST};
static lv_coord_t grid_row_dsc[] = {LV_GRID_FR(1), LV_GRID_FR(1), LV_GRID_TEMPLATE_LAST};

/* persistent data used by calendar / scroll snap */
static lv_calendar_date_t cal_high[2];
static const char *msgbox_btns[] = {"Yes", "No", ""};

static int click_cnt;
static lv_obj_t *click_lbl;
static int timer_cnt;

/* ------------------------------------------------------------------------- */
/* helpers                                                                   */
/* ------------------------------------------------------------------------- */

static void styles_init(void)
{
    if (styles_ready)
        return;

    lv_style_init(&st_card);
    lv_style_set_radius(&st_card, 8);
    lv_style_set_bg_opa(&st_card, LV_OPA_COVER);
    lv_style_set_shadow_width(&st_card, 10);
    lv_style_set_shadow_ofs_x(&st_card, 1);
    lv_style_set_shadow_ofs_y(&st_card, 3);
    lv_style_set_shadow_opa(&st_card, LV_OPA_40);
    lv_style_set_shadow_spread(&st_card, 2);
    lv_style_set_shadow_color(&st_card, lv_color_black());
    lv_style_set_pad_all(&st_card, 6);

    lv_style_init(&st_border);
    lv_style_set_border_width(&st_border, 2);
    lv_style_set_border_color(&st_border, lv_palette_main(LV_PALETTE_RED));
    lv_style_set_border_side(&st_border, LV_BORDER_SIDE_FULL);
    lv_style_set_outline_width(&st_border, 3);
    lv_style_set_outline_color(&st_border, lv_palette_main(LV_PALETTE_BLUE));
    lv_style_set_outline_pad(&st_border, 4);

    lv_style_init(&st_grad);
    lv_style_set_bg_opa(&st_grad, LV_OPA_COVER);
    lv_style_set_bg_color(&st_grad, lv_palette_main(LV_PALETTE_ORANGE));
    lv_style_set_bg_grad_color(&st_grad, lv_palette_main(LV_PALETTE_PURPLE));
    lv_style_set_bg_grad_dir(&st_grad, LV_GRAD_DIR_VER);

    lv_style_init(&st_text);
    lv_style_set_text_font(&st_text, bench_font_get(12));
    lv_style_set_text_color(&st_text, lv_color_white());
    lv_style_set_text_letter_space(&st_text, 1);
    lv_style_set_text_line_space(&st_text, 2);
    lv_style_set_text_opa(&st_text, LV_OPA_COVER);

    styles_ready = 1;
}

static lv_obj_t *new_screen(void)
{
    styles_init();

    if (cur_scr == NULL)
    {
        cur_scr = lv_obj_create(NULL);
        lv_obj_remove_style_all(cur_scr);
        lv_obj_clear_flag(cur_scr, LV_OBJ_FLAG_SCROLLABLE);
        lv_scr_load(cur_scr);
    }

    lv_obj_clean(cur_scr);
    /* Restore the default white background on every rebuild: watch pages switch
     * it to black, and leaving it would carry over to the next page */
    lv_obj_set_style_bg_color(cur_scr, lv_color_white(), 0);
    lv_obj_set_style_bg_opa(cur_scr, LV_OPA_COVER, 0);
    return cur_scr;
}

static void freeze_scroll(lv_obj_t *obj)
{
    uint32_t i;

    lv_obj_set_scrollbar_mode(obj, LV_SCROLLBAR_MODE_OFF);
    lv_obj_clear_flag(obj, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_scroll_to(obj, 0, 0, LV_ANIM_OFF);

    for (i = 0; i < lv_obj_get_child_cnt(obj); i++)
        freeze_scroll(lv_obj_get_child(obj, i));
}

static void add_title(lv_obj_t *scr, const char *txt)
{
    lv_obj_t *l = lv_label_create(scr);

    lv_label_set_text(l, txt);
    lv_label_set_long_mode(l, LV_LABEL_LONG_CLIP);
    lv_obj_set_pos(l, 8, 6);
    lv_obj_set_style_text_font(l, bench_font_get(16), 0);
    lv_obj_set_style_text_color(l, lv_color_black(), 0);
    title_lbl = l;
}

static lv_obj_t *box(lv_obj_t *parent, int x, int y, int w, int h, lv_color_t bg,
                     const char *txt)
{
    lv_obj_t *o = lv_obj_create(parent);

    lv_obj_remove_style_all(o);
    lv_obj_set_pos(o, x, y);
    lv_obj_set_size(o, w, h);
    lv_obj_set_style_bg_color(o, bg, 0);
    lv_obj_set_style_bg_opa(o, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(o, 6, 0);
    lv_obj_add_style(o, &st_text, 0);

    if (txt != NULL)
    {
        lv_obj_t *l = lv_label_create(o);
        lv_label_set_text(l, txt);
        lv_obj_center(l);
    }

    return o;
}

/* ------------------------------------------------------------------------- */
/* page 0: core object / style APIs                                          */
/* ------------------------------------------------------------------------- */

static void page_obj(lv_obj_t *scr)
{
    lv_area_t area;
    lv_sqrt_res_t sq;
    lv_obj_t *a;
    lv_obj_t *b;
    lv_obj_t *c;
    lv_obj_t *d;
    lv_obj_t *e;
    lv_obj_t *f;

    add_title(scr, "obj / style");

    /* solid + shadow style */
    a = box(scr, 10, 38, 150, 66, lv_palette_main(LV_PALETTE_BLUE), "card");
    lv_obj_add_style(a, &st_card, 0);

    /* gradient */
    b = box(scr, 10, 118, 150, 66, lv_palette_main(LV_PALETTE_ORANGE), "gradient");
    lv_obj_add_style(b, &st_grad, 0);

    /* border + outline */
    c = box(scr, 10, 198, 150, 66, lv_palette_lighten(LV_PALETTE_GREY, 3),
            "border/outline");
    lv_obj_set_style_text_color(c, lv_color_black(), 0);
    lv_obj_add_style(c, &st_border, 0);

    /* clip corner, opa, pad */
    d = box(scr, 10, 278, 150, 66, lv_color_hex(0x3060A0), "clip/opa");
    lv_obj_set_style_clip_corner(d, true, 0);
    lv_obj_set_style_opa(d, LV_OPA_70, 0);
    lv_obj_set_style_pad_all(d, 2, 0);
    lv_obj_set_style_pad_top(d, 8, 0);
    lv_obj_set_style_pad_left(d, 8, 0);
    lv_obj_set_style_pad_right(d, 4, 0);
    lv_obj_set_style_pad_bottom(d, 1, 0);
    lv_obj_set_style_pad_hor(d, 4, 0);
    lv_obj_set_style_pad_ver(d, 3, 0);

    /* transform */
    e = box(scr, 210, 38, 66, 66, lv_palette_main(LV_PALETTE_PURPLE), "tf");
    lv_obj_set_style_transform_angle(e, 150, 0);
    lv_obj_set_style_transform_zoom(e, 180, 0);
    lv_obj_set_style_transform_pivot_x(e, 33, 0);
    lv_obj_set_style_transform_pivot_y(e, 33, 0);
    lv_obj_set_style_translate_x(e, 6, 0);

    /* colour helpers */
    f = box(scr, 210, 118, 66, 66,
            lv_color_mix(lv_palette_main(LV_PALETTE_RED),
                         lv_palette_main(LV_PALETTE_BLUE), 140), "mix");
    lv_obj_set_style_bg_grad_color(f, lv_color_hex3(0x0A0), 0);
    lv_obj_set_style_bg_grad_dir(f, LV_GRAD_DIR_HOR, 0);

    /* geometry / tree queries */
    lv_obj_get_coords(a, &area);
    lv_obj_set_style_max_width(b, LV_PCT(100), 0);
    lv_obj_set_x(a, 10);
    lv_obj_set_y(a, 38);
    lv_obj_set_width(a, 150);
    lv_obj_set_height(a, 66);
    lv_obj_set_align(a, LV_ALIGN_TOP_LEFT);
    lv_obj_align(b, LV_ALIGN_TOP_LEFT, 10, 118);
    lv_obj_align_to(f, b, LV_ALIGN_OUT_RIGHT_TOP, 6, 0);
    lv_obj_get_width(a);
    lv_obj_get_height(a);
    lv_obj_get_x(a);
    lv_obj_get_y(a);
    lv_obj_get_self_width(a);
    lv_obj_get_self_height(a);
    lv_obj_get_content_width(a);
    lv_obj_get_content_height(a);
    lv_obj_get_child_cnt(a);
    lv_obj_get_child(a, 0);
    lv_obj_get_child_id(a);
    lv_obj_get_index(a);
    lv_obj_get_parent(a);
    lv_area_get_width(&area);
    lv_area_get_height(&area);

    /* state / flag / user data */
    lv_obj_add_flag(b, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_flag(b, LV_OBJ_FLAG_OVERFLOW_VISIBLE);
    lv_obj_has_flag(b, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_state(c, LV_STATE_CHECKED);
    lv_obj_add_state(c, LV_STATE_PRESSED);
    lv_obj_get_state(c);
    lv_obj_has_state(c, LV_STATE_CHECKED);
    lv_obj_clear_state(c, LV_STATE_PRESSED);
    lv_obj_set_user_data(c, (void *)&click_cnt);
    if (lv_obj_get_user_data(c) == (void *)&click_cnt)
        lv_obj_set_style_border_color(c, lv_palette_main(LV_PALETTE_GREEN), 0);

    /* z-order */
    lv_obj_move_foreground(e);
    lv_obj_move_background(e);
    lv_obj_move_to_index(e, 1);
    lv_obj_swap(e, f);

    /* misc object helpers */
    lv_obj_check_type(a, &lv_obj_class);
    lv_obj_is_valid(a);
    lv_obj_set_style_anim_time(b, 200, 0);
    lv_obj_set_style_base_dir(b, LV_BASE_DIR_LTR, 0);
    lv_obj_set_style_max_height(b, 100, 0);
    lv_obj_set_style_size(d, 150, 0);
    lv_obj_set_style_height(d, 66, 0);
    lv_obj_set_style_x(e, 210, 0);
    lv_obj_set_style_y(e, 38, 0);
    lv_obj_refr_size(a);
    lv_obj_refresh_ext_draw_size(a);
    lv_obj_invalidate(a);
    lv_obj_update_layout(scr);

    /* colour helper coverage */
    lv_color_black();
    lv_color_white();
    lv_color_brightness(lv_palette_main(LV_PALETTE_ORANGE));
    lv_color_darken(lv_palette_main(LV_PALETTE_ORANGE), LV_OPA_20);
    lv_color_hex(0x123456);
    lv_color_hex3(0xABC);
    lv_color_make(10, 20, 30);
    lv_palette_darken(LV_PALETTE_BLUE, 2);
    lv_palette_main(LV_PALETTE_TEAL);
    lv_palette_lighten(LV_PALETTE_TEAL, 2);
    lv_pct(50);
    lv_map(50, 0, 100, 0, 1000);
    lv_rand(0, 100);
    lv_sqrt(100, &sq, 0x00F0);

    /* style object lifecycle: note that remove_style_all also clears local styles
     * such as geometry/background, so they must be set again afterwards, otherwise
     * the object falls back to the class default size (300x300 on this board) and
     * covers half the screen */
    lv_obj_remove_style_all(f);
    lv_obj_add_style(f, &st_grad, LV_PART_MAIN);
    lv_obj_remove_style(f, NULL, LV_PART_MAIN);
    lv_obj_add_style(f, &st_card, LV_PART_MAIN);

    lv_obj_set_pos(f, 210, 130);
    lv_obj_set_size(f, 66, 66);
    lv_obj_set_style_bg_color(f, lv_color_mix(lv_palette_main(LV_PALETTE_RED),
                              lv_palette_main(LV_PALETTE_BLUE), 140), 0);
    lv_obj_set_style_bg_grad_color(f, lv_color_hex3(0x0A0), 0);
    lv_obj_set_style_bg_grad_dir(f, LV_GRAD_DIR_HOR, 0);
    lv_obj_set_style_radius(f, 8, 0);
    {
        lv_obj_t *l = lv_obj_get_child(f, 0);

        if (l != NULL)
        {
            lv_obj_set_style_text_font(l, bench_font_get(12), 0);
            lv_obj_set_style_text_color(l, lv_color_black(), 0);
        }
    }
}

/* ------------------------------------------------------------------------- */
/* page 1: label / span / text APIs                                          */
/* ------------------------------------------------------------------------- */

static void page_label(lv_obj_t *scr)
{
    const lv_font_t *fonts[6];
    static const int ypos[] = {36, 54, 76, 104, 136, 172};
    static const char *txts[] =
    {
        "12px: The quick brown fox jumps over the lazy dog",
        "16px: The quick brown fox jumps over the lazy dog",
        "20px: Sphinx of black quartz",
        "24px: Pack my box",
        "28px: Judge",
        "36px: Wg"
    };
    fonts[0] = bench_font_get(12);
    fonts[1] = bench_font_get(16);
    fonts[2] = bench_font_get(20);
    fonts[3] = bench_font_get(24);
    fonts[4] = bench_font_get(28);
    fonts[5] = bench_font_get(36);
    lv_point_t size;
    lv_obj_t *l;
    lv_obj_t *wrap;
    lv_obj_t *dot;
    lv_obj_t *rc;
    lv_obj_t *span;
    lv_span_t *s;
    lv_obj_t *fmt;
    int i;

    add_title(scr, "label / span / text");

    for (i = 0; i < 6; i++)
    {
        l = lv_label_create(scr);
        lv_label_set_text(l, txts[i]);
        lv_label_set_long_mode(l, LV_LABEL_LONG_CLIP);
        lv_obj_set_pos(l, 8, ypos[i]);
        lv_obj_set_style_text_font(l, fonts[i], 0);
        lv_obj_set_style_text_color(l, lv_color_black(), 0);
        lv_obj_set_style_text_letter_space(l, 1, 0);
        lv_obj_set_style_text_line_space(l, 2, 0);
    }

    /* long modes */
    wrap = lv_label_create(scr);
    lv_label_set_text(wrap, "wrap: a long text that is broken into several lines "
                      "by the label widget itself");
    lv_label_set_long_mode(wrap, LV_LABEL_LONG_WRAP);
    lv_obj_set_pos(wrap, 8, 222);
    lv_obj_set_size(wrap, 170, 60);
    lv_obj_set_style_text_font(wrap, bench_font_get(12), 0);
    lv_obj_set_style_text_color(wrap, lv_color_black(), 0);
    lv_obj_set_style_text_align(wrap, LV_TEXT_ALIGN_LEFT, 0);

    dot = lv_label_create(scr);
    lv_label_set_text(dot, "dot: this text is clipped with three dots");
    lv_label_set_long_mode(dot, LV_LABEL_LONG_DOT);
    lv_obj_set_pos(dot, 8, 288);
    lv_obj_set_size(dot, 170, 20);
    lv_obj_set_style_text_font(dot, bench_font_get(12), 0);
    lv_obj_set_style_text_color(dot, lv_color_black(), 0);

    /* recolor + text formatting + decoration */
    rc = lv_label_create(scr);
    lv_label_set_recolor(rc, true);
    lv_label_set_text(rc, "recolor #ff0000 red# #0000ff blue# #00aa00 green#");
    lv_obj_set_pos(rc, 190, 222);
    lv_obj_set_size(rc, 190, 60);
    lv_obj_set_style_text_font(rc, bench_font_get(12), 0);
    lv_obj_set_style_text_align(rc, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_color(rc, lv_color_black(), 0);

    fmt = lv_label_create(scr);
    lv_label_set_text_fmt(fmt, "fmt: %d%%  %s  %d", 42, "ok", 2026);
    lv_obj_set_pos(fmt, 8, 316);
    lv_obj_set_style_text_font(fmt, bench_font_get(16), 0);
    lv_obj_set_style_text_color(fmt, lv_color_black(), 0);
    lv_label_get_text(fmt);

    /* underline / strikethrough through a style */
    l = lv_label_create(scr);
    lv_label_set_text(l, "underline + strikethrough");
    lv_obj_set_pos(l, 8, 344);
    lv_obj_set_style_text_font(l, bench_font_get(16), 0);
    lv_obj_set_style_text_decor(l, LV_TEXT_DECOR_UNDERLINE | LV_TEXT_DECOR_STRIKETHROUGH, 0);
    lv_obj_set_style_text_color(l, lv_color_black(), 0);

    /* span group */
    span = lv_spangroup_create(scr);
    lv_obj_set_pos(span, 8, 374);
    lv_obj_set_size(span, 370, 66);
    lv_spangroup_set_align(span, LV_TEXT_ALIGN_CENTER);
    lv_spangroup_set_indent(span, 4);
    lv_spangroup_set_mode(span, LV_SPAN_MODE_BREAK);
    lv_spangroup_set_overflow(span, LV_SPAN_OVERFLOW_CLIP);

    s = lv_spangroup_new_span(span);
    lv_span_set_text_static(s, "span: ");
    lv_span_set_text(s, " span: ");
    s = lv_spangroup_new_span(span);
    lv_span_set_text(s, "bold");
    lv_style_set_text_font(&s->style, bench_font_get(24));
    lv_style_set_text_color(&s->style, lv_palette_main(LV_PALETTE_RED));
    s = lv_spangroup_new_span(span);
    lv_span_set_text(s, " and coloured");
    lv_style_set_text_font(&s->style, bench_font_get(16));
    lv_style_set_text_color(&s->style, lv_palette_main(LV_PALETTE_BLUE));
    lv_spangroup_refr_mode(span);

    /* text helpers */
    lv_txt_get_size(&size, "measure", bench_font_get(16), 0, 0,
                    LV_COORD_MAX, LV_TEXT_FLAG_NONE);
    lv_font_get_line_height(bench_font_get(16));
    lv_theme_get_font_small(NULL);
    lv_theme_get_font_normal(NULL);
    lv_theme_get_font_large(NULL);
    lv_theme_get_color_primary(NULL);
}

/* ------------------------------------------------------------------------- */
/* page 2: image / canvas APIs                                               */
/* ------------------------------------------------------------------------- */

static void page_image(lv_obj_t *scr)
{
    lv_obj_t *img;
    lv_obj_t *can;
    lv_draw_rect_dsc_t rdsc;
    lv_draw_label_dsc_t ldsc;
    lv_img_header_t hdr;
    lv_obj_t *ib;

    add_title(scr, "image / canvas");

    img = lv_img_create(scr);
    lv_img_set_src(img, bench_img_get(0));
    lv_obj_set_pos(img, 10, 38);
    lv_img_set_size_mode(img, LV_IMG_SIZE_MODE_REAL);
    lv_img_get_src(img);

    img = lv_img_create(scr);
    lv_img_set_src(img, bench_img_get(1));
    lv_img_set_zoom(img, 200);
    lv_obj_set_pos(img, 70, 38);
    lv_obj_set_style_img_opa(img, LV_OPA_60, 0);
    lv_img_get_zoom(img);

    img = lv_img_create(scr);
    lv_img_set_src(img, bench_img_get(2));
    lv_img_set_angle(img, 200);
    lv_img_set_pivot(img, 24, 24);
    lv_img_set_antialias(img, true);
    lv_img_set_offset_y(img, 1);
    lv_obj_set_pos(img, 160, 38);

    img = lv_img_create(scr);
    lv_img_set_src(img, bench_img_get(0));
    lv_obj_set_pos(img, 230, 38);
    lv_obj_set_style_img_recolor(img, lv_palette_main(LV_PALETTE_RED), 0);
    lv_obj_set_style_img_recolor_opa(img, LV_OPA_60, 0);

    /* image button */
    ib = lv_imgbtn_create(scr);
    lv_obj_set_pos(ib, 300, 38);
    lv_obj_set_size(ib, 60, 60);
    lv_imgbtn_set_src(ib, LV_IMGBTN_STATE_RELEASED, NULL, bench_img_get(1), NULL);
    lv_imgbtn_set_src(ib, LV_IMGBTN_STATE_PRESSED, NULL, bench_img_get(2), NULL);
    lv_imgbtn_set_src(ib, LV_IMGBTN_STATE_CHECKED_RELEASED, NULL, bench_img_get(0), NULL);

    /* static placeholder where the animation used to be */
    img = lv_img_create(scr);
    lv_img_set_src(img, bench_img_get(0));
    lv_obj_set_pos(img, 10, 110);
    lv_obj_set_size(img, 60, 60);

    /* canvas: buffer, pixels, rect, text */
    can = lv_canvas_create(scr);
    lv_canvas_set_buffer(can, cv_buf, 64, 64, LV_IMG_CF_TRUE_COLOR);
    lv_obj_set_pos(can, 90, 110);
    lv_canvas_fill_bg(can, lv_palette_main(LV_PALETTE_BLUE_GREY), LV_OPA_COVER);
    lv_canvas_set_px_color(can, 6, 6, lv_color_white());

    lv_draw_rect_dsc_init(&rdsc);
    rdsc.bg_color = lv_palette_main(LV_PALETTE_AMBER);
    rdsc.bg_opa = LV_OPA_COVER;
    rdsc.radius = 6;
    rdsc.border_color = lv_palette_main(LV_PALETTE_RED);
    rdsc.border_width = 2;
    lv_canvas_draw_rect(can, 4, 4, 40, 24, &rdsc);

    lv_draw_label_dsc_init(&ldsc);
    ldsc.color = lv_color_white();
    ldsc.font = bench_font_get(12);
    ldsc.align = LV_TEXT_ALIGN_CENTER;
    lv_canvas_draw_text(can, 0, 34, 64, &ldsc, "canvas");

    /* canvas transform from an image descriptor */
    lv_canvas_transform(can, bench_img_get(0), 150, 180, 8, 8, 24, 24, true);

    /* raw image buffer helpers */
    px_dsc.header.always_zero = 0;
    px_dsc.header.w = 32;
    px_dsc.header.h = 32;
    px_dsc.header.cf = LV_IMG_CF_TRUE_COLOR;
    px_dsc.data_size = sizeof(px_buf);
    px_dsc.data = (const uint8_t *)px_buf;
    lv_img_buf_set_px_color(&px_dsc, 3, 3, lv_color_white());
    lv_img_buf_set_px_alpha(&px_dsc, 4, 4, LV_OPA_50);

    img = lv_img_create(scr);
    lv_img_set_src(img, &px_dsc);
    lv_obj_set_pos(img, 170, 110);

    lv_img_decoder_get_info(&px_dsc, &hdr);
    lv_img_cache_invalidate_src(&px_dsc);

    /* a tiled background image on a plain object */
    lv_obj_t *tile = box(scr, 210, 110, 170, 64, lv_color_white(), NULL);
    lv_obj_set_style_bg_img_src(tile, bench_img_get(1), 0);
    lv_obj_set_style_bg_img_tiled(tile, true, 0);
    lv_obj_set_style_bg_img_opa(tile, LV_OPA_40, 0);
}

/* ------------------------------------------------------------------------- */
/* page 3: chart / meter / arc / bar / slider                                */
/* ------------------------------------------------------------------------- */

static void page_chart(lv_obj_t *scr)
{
    lv_obj_t *chart;
    lv_chart_series_t *ser;
    lv_chart_cursor_t *cur;
    lv_obj_t *meter;
    lv_meter_scale_t *scale;
    lv_meter_indicator_t *ind;
    lv_obj_t *arc;
    lv_obj_t *bar;
    lv_obj_t *sl;
    lv_point_t pt;

    add_title(scr, "chart / meter / arc / bar / slider");

    chart = lv_chart_create(scr);
    lv_obj_set_pos(chart, 10, 38);
    lv_obj_set_size(chart, 230, 140);
    lv_chart_set_type(chart, LV_CHART_TYPE_LINE);
    lv_chart_set_point_count(chart, 10);
    lv_chart_set_range(chart, LV_CHART_AXIS_PRIMARY_Y, 0, 100);
    lv_chart_set_div_line_count(chart, 4, 4);
    lv_chart_set_update_mode(chart, LV_CHART_UPDATE_MODE_SHIFT);
    lv_chart_set_zoom_x(chart, 256);
    lv_chart_set_zoom_y(chart, 256);
    lv_chart_set_axis_tick(chart, LV_CHART_AXIS_PRIMARY_Y, 4, 2, 5, 2, true, 20);
    lv_chart_set_axis_tick(chart, LV_CHART_AXIS_PRIMARY_X, 4, 2, 5, 2, true, 20);

    ser = lv_chart_add_series(chart, lv_palette_main(LV_PALETTE_RED),
                              LV_CHART_AXIS_PRIMARY_Y);
    lv_chart_set_ext_y_array(chart, ser, chart_vals);
    lv_chart_set_series_color(chart, ser, lv_palette_main(LV_PALETTE_RED));
    lv_chart_set_next_value(chart, ser, 33);
    /* For a line chart (LV_CHART_TYPE_LINE) the scatter-only _by_id2 API returns
     * early inside LVGL v8 (it only accepts LV_CHART_TYPE_SCATTER); use the generic
     * _by_id instead so the write takes effect */
    lv_chart_set_value_by_id(chart, ser, 3, 50);
    lv_chart_get_point_count(chart);
    lv_chart_get_type(chart);
    lv_chart_get_series_next(chart, NULL);
    lv_chart_get_x_array(chart, ser);
    lv_chart_get_y_array(chart, ser);
    lv_chart_get_x_start_point(chart, ser);
    lv_chart_get_point_pos_by_id(chart, ser, 2, &pt);
    lv_chart_get_pressed_point(chart);

    cur = lv_chart_add_cursor(chart, lv_palette_main(LV_PALETTE_BLUE),
                              LV_DIR_TOP | LV_DIR_LEFT);
    lv_chart_set_cursor_point(chart, cur, ser, 5);
    lv_chart_refresh(chart);

    /* arc */
    arc = lv_arc_create(scr);
    lv_obj_set_pos(arc, 250, 38);
    lv_obj_set_size(arc, 120, 120);
    lv_arc_set_bg_angles(arc, 0, 270);
    lv_arc_set_rotation(arc, 90);
    lv_arc_set_start_angle(arc, 0);
    lv_arc_set_end_angle(arc, 200);
    lv_arc_set_value(arc, 60);
    lv_arc_get_value(arc);

    /* meter */
    meter = lv_meter_create(scr);
    lv_obj_set_pos(meter, 250, 168);
    lv_obj_set_size(meter, 130, 130);
    scale = lv_meter_add_scale(meter);
    lv_meter_set_scale_ticks(meter, scale, 21, 2, 8, lv_palette_main(LV_PALETTE_GREY));
    lv_meter_set_scale_major_ticks(meter, scale, 5, 3, 12, lv_color_black(), 8);
    lv_meter_set_scale_range(meter, scale, 0, 100, 240, 150);
    ind = lv_meter_add_needle_line(meter, scale, 3,
                                   lv_palette_main(LV_PALETTE_RED), -10);
    lv_meter_set_indicator_value(meter, ind, 65);
    lv_meter_set_indicator_start_value(meter, ind, 0);
    lv_meter_set_indicator_end_value(meter, ind, 65);
    ind = lv_meter_add_arc(meter, scale, 4, lv_palette_main(LV_PALETTE_BLUE), 0);
    lv_meter_set_indicator_start_value(meter, ind, 0);
    lv_meter_set_indicator_end_value(meter, ind, 55);
    ind = lv_meter_add_needle_img(meter, scale, bench_img_get(2), 24, 24);
    lv_meter_add_scale_lines(meter, scale, lv_palette_main(LV_PALETTE_GREEN),
                             lv_palette_main(LV_PALETTE_GREEN), false, 0);

    /* bar */
    bar = lv_bar_create(scr);
    lv_obj_set_pos(bar, 10, 190);
    lv_obj_set_size(bar, 220, 14);
    lv_bar_set_range(bar, 0, 100);
    lv_bar_set_mode(bar, LV_BAR_MODE_RANGE);
    lv_bar_set_start_value(bar, 20, LV_ANIM_OFF);
    lv_bar_set_value(bar, 70, LV_ANIM_OFF);
    lv_bar_get_value(bar);

    /* slider */
    sl = lv_slider_create(scr);
    lv_obj_set_pos(sl, 10, 220);
    lv_obj_set_size(sl, 220, 16);
    lv_slider_set_range(sl, 0, 100);
    lv_slider_set_mode(sl, LV_SLIDER_MODE_RANGE);
    lv_slider_set_left_value(sl, 20, LV_ANIM_OFF);
    lv_slider_set_value(sl, 80, LV_ANIM_OFF);
    lv_slider_get_value(sl);
    lv_slider_get_left_value(sl);

    /* keep the right column readable */
    lv_obj_t *l = lv_label_create(scr);
    lv_label_set_text(l, "chart: line + cursor + axis tick\n"
                      "arc: bg angles / rotation / value\n"
                      "meter: scale / needle line / arc / img\n"
                      "bar mode=RANGE   slider mode=RANGE");
    lv_obj_set_pos(l, 10, 260);
    lv_obj_set_style_text_font(l, bench_font_get(12), 0);
    lv_obj_set_style_text_color(l, lv_color_black(), 0);
    lv_obj_set_style_text_line_space(l, 6, 0);
}

/* ------------------------------------------------------------------------- */
/* page 4: table / list / btnmatrix / dropdown / roller / spinbox            */
/* ------------------------------------------------------------------------- */

static void page_table(lv_obj_t *scr)
{
    /* LVGL convention: a standalone "\n" item means a line break (same as the
     * default map); appending "\n" to the previous item text is not recognized */
    static const char *bm_map[] =
    {
        "A", "B", "C", "\n",
        "D", "E", "F", "\n",
        "G", "H", "I", ""
    };
    static const char *list_items[] = {"WiFi", "BT", "Audio", "Setup", "Files"};
    lv_obj_t *tbl;
    lv_obj_t *list;
    lv_obj_t *bm;
    lv_obj_t *dd;
    lv_obj_t *roller;
    lv_obj_t *spin;
    char buf[16];
    uint16_t sel_row = 0;
    uint16_t sel_col = 0;
    int r;
    int c;
    int i;

    add_title(scr, "table / list / btnmatrix / dropdown / roller / spinbox");

    tbl = lv_table_create(scr);
    lv_obj_set_pos(tbl, 10, 38);
    lv_obj_set_size(tbl, 220, 140);
    lv_table_set_col_cnt(tbl, 5);
    lv_table_set_row_cnt(tbl, 5);
    lv_table_set_col_width(tbl, 0, 44);
    lv_table_set_col_width(tbl, 1, 44);
    lv_table_set_col_width(tbl, 2, 44);
    lv_table_set_col_width(tbl, 3, 44);
    lv_table_set_col_width(tbl, 4, 44);
    /* With the theme's default font scaled up for 300DPI on this board, a 44px
     * wide cell cannot fit "r0c0"; switch to the 12px font and narrow the padding */
    lv_obj_set_style_text_font(tbl, bench_font_get(12), LV_PART_ITEMS);
    lv_obj_set_style_pad_all(tbl, 2, LV_PART_ITEMS);
    for (r = 0; r < 5; r++)
    {
        for (c = 0; c < 5; c++)
        {
            rt_snprintf(buf, sizeof(buf), "r%dc%d", r, c);
            lv_table_set_cell_value(tbl, r, c, buf);
        }
    }
    lv_table_set_cell_value_fmt(tbl, 0, 0, "m%d", 0);
    lv_table_add_cell_ctrl(tbl, 0, 0, LV_TABLE_CELL_CTRL_MERGE_RIGHT);
    lv_table_has_cell_ctrl(tbl, 0, 0, LV_TABLE_CELL_CTRL_MERGE_RIGHT);
    lv_table_clear_cell_ctrl(tbl, 1, 1, LV_TABLE_CELL_CTRL_MERGE_RIGHT);
    lv_table_get_col_cnt(tbl);
    lv_table_get_selected_cell(tbl, &sel_row, &sel_col);
    lv_table_get_cell_value(tbl, sel_row, sel_col);
    lv_table_get_row_cnt(tbl);
    lv_table_get_col_width(tbl, 0);

    list = lv_list_create(scr);
    lv_obj_set_pos(list, 245, 38);
    lv_obj_set_size(list, 135, 150);
    /* At 300DPI the theme padding (PAD_DEF*2) already eats most of the list width;
     * without shrinking it the button content area is only 1px and text is clipped */
    lv_obj_set_style_pad_all(list, 4, 0);
    lv_list_add_text(list, "System");
    for (i = 0; i < 5; i++)
    {
        /* Private-use icon glyphs are missing from this board's font and render as
         * blank boxes, so no icon is passed in; the theme's button text color is
         * white and invisible on a white background, so set it to black explicitly.
         * The inline label defaults to LONG_SCROLL_CIRCULAR; the enlarged theme font
         * triggers scrolling, which renders with artifacts on this board, so use
         * CLIP + 12px to keep it statically readable */
        lv_obj_t *btn = lv_list_add_btn(list, NULL, list_items[i]);
        lv_obj_t *lbl = lv_obj_get_child(btn, 0);

        lv_obj_set_style_pad_all(btn, 2, 0);
        lv_obj_set_style_text_color(btn, lv_color_black(), 0);
        if (lbl != NULL)
        {
            lv_label_set_long_mode(lbl, LV_LABEL_LONG_CLIP);
            lv_obj_set_style_text_font(lbl, bench_font_get(12), 0);
            lv_obj_set_style_text_color(lbl, lv_color_black(), 0);
        }
    }
    lv_list_get_btn_text(list, lv_obj_get_child(list, 1));

    bm = lv_btnmatrix_create(scr);
    lv_obj_set_pos(bm, 10, 186);
    lv_obj_set_size(bm, 220, 110);
    /* At 300DPI the theme gives btnmatrix a 38px margin, leaving only a small area
     * in the middle and squeezing out the button text; narrow it uniformly here */
    lv_obj_set_style_pad_all(bm, 2, 0);
    lv_obj_set_style_bg_color(bm, lv_palette_lighten(LV_PALETTE_BLUE, 4),
                              LV_PART_ITEMS);
    lv_obj_set_style_text_font(bm, bench_font_get(12), LV_PART_ITEMS);
    lv_obj_set_style_text_color(bm, lv_color_black(), LV_PART_ITEMS);
    /* The theme uses white on blue for checked/pressed states; force black text
     * here so it stays visible */
    lv_obj_set_style_text_color(bm, lv_color_black(),
                                LV_PART_ITEMS | LV_STATE_CHECKED);
    lv_obj_set_style_text_color(bm, lv_color_black(),
                                LV_PART_ITEMS | LV_STATE_PRESSED);
    lv_btnmatrix_set_map(bm, bm_map);
    lv_btnmatrix_set_one_checked(bm, true);
    lv_btnmatrix_set_btn_ctrl(bm, 1, LV_BTNMATRIX_CTRL_CHECKED);
    lv_btnmatrix_set_btn_ctrl(bm, 2, LV_BTNMATRIX_CTRL_DISABLED);
    lv_btnmatrix_set_btn_ctrl_all(bm, LV_BTNMATRIX_CTRL_CLICK_TRIG);
    lv_btnmatrix_clear_btn_ctrl(bm, 2, LV_BTNMATRIX_CTRL_DISABLED);
    lv_btnmatrix_set_btn_width(bm, 3, 2);
    lv_btnmatrix_has_btn_ctrl(bm, 1, LV_BTNMATRIX_CTRL_CHECKED);
    lv_btnmatrix_get_selected_btn(bm);
    lv_btnmatrix_get_btn_text(bm, 0);

    dd = lv_dropdown_create(scr);
    lv_obj_set_pos(dd, 245, 196);
    lv_obj_set_size(dd, 135, 40);
    lv_dropdown_set_options(dd, "Alpha\nBeta\nGamma");
    lv_dropdown_set_dir(dd, LV_DIR_BOTTOM);
    /* Private-use symbol glyphs are missing from this board's font and render as
     * blank boxes, so no symbol is used; no extra prefix text is set either, to
     * avoid clipping on the left. The theme font at 300DPI is taller than the 40px
     * row height, so the main text is shrunk separately */
    lv_obj_set_style_text_font(dd, bench_font_get(12), LV_PART_MAIN);
    lv_dropdown_set_symbol(dd, NULL);
    lv_dropdown_set_selected(dd, 1);
    lv_dropdown_set_selected_highlight(dd, true);
    lv_dropdown_get_selected_str(dd, buf, sizeof(buf));

    roller = lv_roller_create(scr);
    lv_obj_set_pos(roller, 245, 240);
    lv_obj_set_size(roller, 135, 70);
    lv_roller_set_options(roller, "one\ntwo\nthree\nfour", LV_ROLLER_MODE_NORMAL);
    lv_roller_set_visible_row_count(roller, 3);
    lv_roller_set_selected(roller, 1, LV_ANIM_OFF);
    lv_roller_get_selected_str(roller, buf, sizeof(buf));

    spin = lv_spinbox_create(scr);
    lv_obj_set_pos(spin, 10, 306);
    lv_obj_set_size(spin, 140, 40);
    lv_spinbox_set_range(spin, 0, 9999);
    lv_spinbox_set_digit_format(spin, 4, 0);
    lv_spinbox_set_step(spin, 10);
    lv_spinbox_set_value(spin, 1234);
    lv_spinbox_increment(spin);
    lv_spinbox_decrement(spin);
    lv_spinbox_step_prev(spin);
}

/* ------------------------------------------------------------------------- */
/* page 5: input widgets                                                     */
/* ------------------------------------------------------------------------- */

/* These maps exercise static keyboard rendering. LV_SYMBOL_DOWN is a visual
 * placeholder, not a mode switch or a close key in the default handler. */
#define KB_BTN(w) (LV_BTNMATRIX_CTRL_POPOVER | (w))

static const char *const kb_map_lc[] =
{
    "1#", "q", "w", "e", "r", "t", "y", "u", "i", "o", "p", LV_SYMBOL_BACKSPACE, "\n",
    LV_SYMBOL_DOWN, "a", "s", "d", "f", "g", "h", "j", "k", "l", LV_SYMBOL_OK, "\n",
    "_", "-", "z", "x", "c", "v", "b", "n", "m", ".", ",", ":", "\n",
    LV_SYMBOL_DOWN, LV_SYMBOL_LEFT, " ", LV_SYMBOL_RIGHT, LV_SYMBOL_OK, ""
};

static const char *const kb_map_uc[] =
{
    "1#", "Q", "W", "E", "R", "T", "Y", "U", "I", "O", "P", LV_SYMBOL_BACKSPACE, "\n",
    LV_SYMBOL_DOWN, "A", "S", "D", "F", "G", "H", "J", "K", "L", LV_SYMBOL_OK, "\n",
    "_", "-", "Z", "X", "C", "V", "B", "N", "M", ".", ",", ":", "\n",
    LV_SYMBOL_DOWN, LV_SYMBOL_LEFT, " ", LV_SYMBOL_RIGHT, LV_SYMBOL_OK, ""
};

static const char *const kb_map_spec[] =
{
    "1", "2", "3", "4", "5", "6", "7", "8", "9", "0", LV_SYMBOL_BACKSPACE, "\n",
    LV_SYMBOL_DOWN, "+", "-", "/", "*", "=", "%", "!", "?", "#", LV_SYMBOL_LEFT, LV_SYMBOL_RIGHT, "\n",
    "\\", "@", "$", "(", ")", "{", "}", "[", "]", ";", "\"", "'", "\n",
    LV_SYMBOL_DOWN, LV_SYMBOL_LEFT, " ", LV_SYMBOL_RIGHT, LV_SYMBOL_OK, ""
};

static const char *const kb_map_num[] =
{
    "1", "2", "3", LV_SYMBOL_DOWN, "\n",
    "4", "5", "6", LV_SYMBOL_OK, "\n",
    "7", "8", "9", LV_SYMBOL_BACKSPACE, "\n",
    "+/-", "0", ".", LV_SYMBOL_LEFT, LV_SYMBOL_RIGHT, ""
};

static const lv_btnmatrix_ctrl_t kb_ctrl_text[] =
{
    LV_KEYBOARD_CTRL_BTN_FLAGS | 5, KB_BTN(4), KB_BTN(4), KB_BTN(4), KB_BTN(4),
    KB_BTN(4), KB_BTN(4), KB_BTN(4), KB_BTN(4), KB_BTN(4), KB_BTN(4),
    LV_BTNMATRIX_CTRL_CHECKED | 7,
    LV_KEYBOARD_CTRL_BTN_FLAGS | 6, KB_BTN(3), KB_BTN(3), KB_BTN(3), KB_BTN(3),
    KB_BTN(3), KB_BTN(3), KB_BTN(3), KB_BTN(3), KB_BTN(3),
    LV_BTNMATRIX_CTRL_CHECKED | 7,
    LV_BTNMATRIX_CTRL_CHECKED | KB_BTN(1), LV_BTNMATRIX_CTRL_CHECKED | KB_BTN(1),
    KB_BTN(1), KB_BTN(1), KB_BTN(1), KB_BTN(1), KB_BTN(1), KB_BTN(1), KB_BTN(1),
    LV_BTNMATRIX_CTRL_CHECKED | KB_BTN(1), LV_BTNMATRIX_CTRL_CHECKED | KB_BTN(1),
    LV_BTNMATRIX_CTRL_CHECKED | KB_BTN(1),
    LV_KEYBOARD_CTRL_BTN_FLAGS | 2, LV_BTNMATRIX_CTRL_CHECKED | 2, 6,
    LV_BTNMATRIX_CTRL_CHECKED | 2, LV_KEYBOARD_CTRL_BTN_FLAGS | 2
};

static const lv_btnmatrix_ctrl_t kb_ctrl_spec[] =
{
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1, LV_BTNMATRIX_CTRL_CHECKED | 2,
    LV_KEYBOARD_CTRL_BTN_FLAGS | 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    LV_KEYBOARD_CTRL_BTN_FLAGS | 2, LV_BTNMATRIX_CTRL_CHECKED | 2, 6,
    LV_BTNMATRIX_CTRL_CHECKED | 2, LV_KEYBOARD_CTRL_BTN_FLAGS | 2
};

static const lv_btnmatrix_ctrl_t kb_ctrl_num[] =
{
    1, 1, 1, LV_KEYBOARD_CTRL_BTN_FLAGS | 2,
    1, 1, 1, LV_KEYBOARD_CTRL_BTN_FLAGS | 2,
    1, 1, 1, 2,
    1, 1, 1, 1, 1
};

static void page_input(lv_obj_t *scr)
{
    static const lv_point_t line_pts[] = {{0, 0}, {40, 30}, {80, 0}, {120, 30}, {160, 0}};
    lv_obj_t *cb;
    lv_obj_t *sw;
    lv_obj_t *ta;
    lv_obj_t *kb;
    lv_obj_t *led;
    lv_obj_t *line;
    lv_obj_t *cw;
    int i;

    add_title(scr, "input widgets");

    /* checkbox column */
    cb = lv_checkbox_create(scr);
    lv_checkbox_set_text(cb, "checked");
    lv_obj_set_pos(cb, 10, 38);
    lv_obj_add_state(cb, LV_STATE_CHECKED);
    lv_checkbox_get_text(cb);

    cb = lv_checkbox_create(scr);
    lv_checkbox_set_text(cb, "unchecked");
    lv_obj_set_pos(cb, 10, 66);
    lv_obj_clear_state(cb, LV_STATE_CHECKED);

    cb = lv_checkbox_create(scr);
    lv_checkbox_set_text(cb, "disabled");
    lv_obj_set_pos(cb, 10, 94);
    lv_obj_add_state(cb, LV_STATE_DISABLED);

    /* switches */
    for (i = 0; i < 3; i++)
    {
        sw = lv_switch_create(scr);
        lv_obj_set_pos(sw, 150, 38 + i * 30);
        /* The theme's default width, scaled by DPI, overlaps the color wheel on
         * the right; set an explicit size */
        lv_obj_set_size(sw, 60, 28);
        if (i != 1)
            lv_obj_add_state(sw, LV_STATE_CHECKED);
    }

    /* colour wheel */
    cw = lv_colorwheel_create(scr, true);
    lv_obj_set_pos(cw, 250, 38);
    lv_obj_set_size(cw, 120, 120);
    /* At 300DPI the theme enlarges the arc width; knob radius = arc width/2, which
     * becomes a big red disc covering the LED/spinner below; narrow the arc width
     * and clear the knob padding here */
    lv_obj_set_style_arc_width(cw, 10, LV_PART_MAIN);
    lv_obj_set_style_pad_all(cw, 0, LV_PART_KNOB);

    /* led */
    led = lv_led_create(scr);
    lv_obj_set_pos(led, 210, 168);
    lv_obj_set_size(led, 26, 26);
    lv_led_set_color(led, lv_palette_main(LV_PALETTE_GREEN));
    lv_led_set_brightness(led, 200);
    lv_led_on(led);
    lv_led_off(led);
    lv_led_on(led);

    /* static arc replaces the animated spinner (keeps UI footprint, no rotation) */
    {
        lv_obj_t *sa = lv_arc_create(scr);

        lv_obj_set_pos(sa, 250, 168);
        lv_obj_set_size(sa, 40, 40);
        lv_arc_set_start_angle(sa, 0);
        lv_arc_set_end_angle(sa, 200);
        lv_arc_set_value(sa, 50);
    }

    /* line */
    line = lv_line_create(scr);
    lv_obj_set_pos(line, 10, 180);
    lv_line_set_points(line, line_pts, sizeof(line_pts) / sizeof(line_pts[0]));
    lv_obj_set_style_line_color(line, lv_palette_main(LV_PALETTE_RED), 0);
    lv_obj_set_style_line_width(line, 3, 0);
    lv_obj_set_style_line_rounded(line, true, 0);

    /* text area + keyboard */
    ta = lv_textarea_create(scr);
    lv_obj_set_pos(ta, 10, 214);
    lv_obj_set_size(ta, 220, 44);
    lv_textarea_set_one_line(ta, true);
    lv_textarea_set_max_length(ta, 32);
    lv_textarea_set_accepted_chars(ta, "abcdefghijklmnopqrstuvwxyz0123456789 ");
    lv_textarea_set_placeholder_text(ta, "type here");
    lv_textarea_set_text(ta, "hello");
    lv_textarea_add_text(ta, " world");
    /* Must use a character present in accepted_chars, else add_char fails and
     * del_char wrongly deletes existing content */
    lv_textarea_add_char(ta, 'a');
    lv_textarea_del_char(ta);
    lv_textarea_set_cursor_pos(ta, 2);
    lv_textarea_get_text(ta);

    kb = lv_keyboard_create(scr);
    /* The keyboard is created with LV_ALIGN_BOTTOM_MID, so a direct set_pos becomes
     * "bottom-aligned coordinate + offset" and y=264 is pushed off-screen; switch
     * back to top-left alignment first */
    lv_obj_set_align(kb, LV_ALIGN_TOP_LEFT);
    lv_obj_set_pos(kb, 10, 264);
    lv_obj_set_size(kb, 370, 178);
    lv_keyboard_set_mode(kb, LV_KEYBOARD_MODE_TEXT_LOWER);
    lv_keyboard_set_textarea(kb, ta);
    lv_keyboard_set_map(kb, LV_KEYBOARD_MODE_TEXT_LOWER, (const char **)kb_map_lc, kb_ctrl_text);
    lv_keyboard_set_map(kb, LV_KEYBOARD_MODE_TEXT_UPPER, (const char **)kb_map_uc, kb_ctrl_text);
    lv_keyboard_set_map(kb, LV_KEYBOARD_MODE_SPECIAL, (const char **)kb_map_spec, kb_ctrl_spec);
    lv_keyboard_set_map(kb, LV_KEYBOARD_MODE_NUMBER, (const char **)kb_map_num, kb_ctrl_num);
    /* The theme styles keys as white on white, invisible with the enlarged font on
     * this board; uniformly change to light grey background + black text + 12px font */
    lv_obj_set_style_bg_color(kb, lv_palette_lighten(LV_PALETTE_GREY, 4), LV_PART_ITEMS);
    lv_obj_set_style_bg_opa(kb, LV_OPA_COVER, LV_PART_ITEMS);
    lv_obj_set_style_text_color(kb, lv_color_black(), LV_PART_ITEMS);
    lv_obj_set_style_text_font(kb, bench_font_get(12), LV_PART_ITEMS);
}

/* ------------------------------------------------------------------------- */
/* page 6: containers                                                        */
/* ------------------------------------------------------------------------- */

static void page_container(lv_obj_t *scr)
{
    lv_obj_t *tv;
    lv_obj_t *tab;
    lv_obj_t *tile;
    lv_obj_t *win;
    lv_obj_t *menu;
    lv_obj_t *page;
    lv_obj_t *section;
    lv_obj_t *cont;
    lv_obj_t *bar;

    add_title(scr, "containers: tabview / tileview / win / menu");

    tv = lv_tabview_create(scr, LV_DIR_TOP, 34);
    lv_obj_set_pos(tv, 10, 38);
    lv_obj_set_size(tv, 370, 150);
    tab = lv_tabview_add_tab(tv, "One");
    lv_obj_t *l = lv_label_create(tab);
    lv_label_set_text(l, "tab one");
    lv_obj_set_style_text_font(l, bench_font_get(20), 0);
    bar = lv_bar_create(tab);
    lv_obj_set_size(bar, 200, 14);
    lv_obj_align(bar, LV_ALIGN_CENTER, 0, 30);
    lv_bar_set_value(bar, 60, LV_ANIM_OFF);
    lv_tabview_add_tab(tv, "Two");
    lv_tabview_add_tab(tv, "Three");
    lv_tabview_get_content(tv);
    lv_tabview_get_tab_btns(tv);
    lv_tabview_set_act(tv, 0, LV_ANIM_OFF);

    tile = lv_tileview_create(scr);
    lv_obj_set_pos(tile, 10, 196);
    lv_obj_set_size(tile, 180, 110);
    lv_obj_t *t0 = lv_tileview_add_tile(tile, 0, 0, LV_DIR_RIGHT);
    lv_obj_t *t1 = lv_tileview_add_tile(tile, 1, 0, LV_DIR_LEFT);
    lv_obj_t *tl = lv_label_create(t0);
    lv_label_set_text(tl, "tile 0");
    lv_obj_t *tl1 = lv_label_create(t1);
    lv_label_set_text(tl1, "tile 1");
    lv_obj_set_tile_id(tile, 0, 0, LV_ANIM_OFF);

    win = lv_win_create(scr, 34);
    lv_obj_set_pos(win, 200, 196);
    lv_obj_set_size(win, 180, 110);
    lv_win_add_title(win, "win");
    /* Private-use icon glyphs are missing from this board's font and render as
     * blank boxes; use plain text buttons instead of icons here */
    {
        lv_obj_t *wbtn = lv_win_add_btn(win, NULL, 34);
        lv_obj_t *wl = lv_label_create(wbtn);

        lv_label_set_text(wl, "x");
        lv_obj_set_style_text_font(wl, bench_font_get(16), 0);
        lv_obj_set_style_text_color(wl, lv_color_black(), 0);
        lv_obj_center(wl);

        wbtn = lv_win_add_btn(win, NULL, 34);
        wl = lv_label_create(wbtn);
        lv_label_set_text(wl, "-");
        lv_obj_set_style_text_font(wl, bench_font_get(16), 0);
        lv_obj_set_style_text_color(wl, lv_color_black(), 0);
        lv_obj_center(wl);
    }
    lv_obj_t *wc = lv_win_get_content(win);
    lv_obj_t *wl = lv_label_create(wc);
    lv_label_set_text(wl, "content");

    menu = lv_menu_create(scr);
    lv_obj_set_pos(menu, 10, 314);
    lv_obj_set_size(menu, 370, 120);
    page = lv_menu_page_create(menu, "Main");
    section = lv_menu_section_create(page);
    cont = lv_menu_cont_create(section);
    lv_obj_t *cl = lv_label_create(cont);
    lv_label_set_text(cl, "entry A");
    cont = lv_menu_cont_create(section);
    lv_menu_separator_create(section);
    lv_menu_set_load_page_event(menu, cl, page);
    /* The root menu back button uses a private-use icon that shows as a blank box
     * with this board's font; disable it */
    lv_menu_set_mode_root_back_btn(menu, LV_MENU_ROOT_BACK_BTN_DISABLED);
    lv_menu_set_page(menu, page);
    lv_menu_set_sidebar_page(menu, NULL);
    lv_menu_get_main_header(menu);
    lv_menu_get_main_header_back_btn(menu);
    lv_menu_get_cur_sidebar_page(menu);
    lv_menu_back_btn_is_root(menu, NULL);
    lv_menu_clear_history(menu);
}

/* ------------------------------------------------------------------------- */
/* page 7: msgbox / calendar                                                 */
/* ------------------------------------------------------------------------- */

static void cal_header_arrow_fix(lv_obj_t *cal)
{
    lv_obj_t *hdr = lv_obj_get_child(cal, 0);
    int i;

    if (hdr == NULL)
        return;

    /* The default header height, computed from LV_DPI_DEF/3 plus theme padding, is
     * 100px and squeezes the date grid to a few dozen pixels; force it to 44px and
     * shrink the arrow buttons accordingly. The theme also adds ~38px padding to
     * the header, which drives the flex content height negative and clips the top
     * of the month title, so clear that padding too */
    lv_obj_set_height(hdr, 44);
    lv_obj_set_style_pad_all(hdr, 0, 0);
    lv_obj_set_style_pad_column(hdr, 0, 0);

    /* The month title keeps the theme's default font; with the flattened header its
     * top is clipped, so switch to 18px and clear the padding */
    {
        lv_obj_t *hl = lv_obj_get_child(hdr, 1);

        if (hl != NULL)
        {
            lv_obj_set_style_text_font(hl, bench_font_get(18), 0);
            lv_obj_set_style_text_color(hl, lv_color_black(), 0);
            lv_obj_set_style_pad_all(hl, 0, 0);
        }
    }

    /* Header child order: [prev btn, label, next btn].
     * The arrows are private-use symbols in bg_img_src; this board's font lacks the
     * glyphs and only draws blue boxes, so remove the background image and overlay
     * plain text arrows */
    for (i = 0; i < 2; i++)
    {
        lv_obj_t *btn = lv_obj_get_child(hdr, i == 0 ? 0 : 2);
        lv_obj_t *l;

        if (btn == NULL)
            continue;

        lv_obj_set_size(btn, 44, 44);
        lv_obj_remove_local_style_prop(btn, LV_STYLE_BG_IMG_SRC, 0);
        l = lv_label_create(btn);
        lv_label_set_text(l, i == 0 ? "<" : ">");
        lv_obj_set_style_text_font(l, bench_font_get(20), 0);
        lv_obj_set_style_text_color(l, lv_color_black(), 0);
        lv_obj_center(l);
    }
}

static void msgbox_btns_fix(lv_obj_t *mb)
{
    lv_obj_t *btns = lv_msgbox_get_btns(mb);

    if (btns == NULL)
        return;

    /* The theme renders msgbox buttons as white on white, completely invisible on
     * this board; uniformly change to light grey background + black text */
    lv_obj_set_style_bg_color(btns, lv_palette_lighten(LV_PALETTE_GREY, 3), LV_PART_ITEMS);
    lv_obj_set_style_bg_opa(btns, LV_OPA_COVER, LV_PART_ITEMS);
    lv_obj_set_style_text_color(btns, lv_color_black(), LV_PART_ITEMS);
    lv_obj_set_style_text_font(btns, bench_font_get(16), LV_PART_ITEMS);
}

static void page_calendar(lv_obj_t *scr)
{
    lv_obj_t *mb;
    lv_obj_t *cal;
    lv_obj_t *btns;

    add_title(scr, "msgbox / calendar");

    mb = lv_msgbox_create(scr, "Message", "The quick brown fox.\nDo you agree?",
                          msgbox_btns, true);
    lv_obj_set_pos(mb, 10, 38);
    lv_obj_set_size(mb, 370, 200);
    btns = lv_msgbox_get_btns(mb);
    lv_obj_add_flag(btns, LV_OBJ_FLAG_CLICKABLE);
    msgbox_btns_fix(mb);
    lv_msgbox_close(mb);

    mb = lv_msgbox_create(scr, "Message", "A msgbox without a close button.",
                          msgbox_btns, false);
    lv_obj_set_pos(mb, 10, 38);
    lv_obj_set_size(mb, 370, 200);
    msgbox_btns_fix(mb);

    cal_high[0].year = 2026;
    cal_high[0].month = 10;
    cal_high[0].day = 1;
    cal_high[1] = cal_high[0];
    cal_high[1].day = 15;

    cal = lv_calendar_create(scr);
    lv_obj_set_pos(cal, 10, 246);
    lv_obj_set_size(cal, 370, 196);
    /* At 300DPI the theme margins eat up the calendar's available height and the
     * date grid would not be drawn at all; the date cells are the calendar's inner
     * btnmatrix, so the font must be set on its LV_PART_ITEMS */
    lv_obj_set_style_pad_all(cal, 2, 0);
    {
        lv_obj_t *cbtn = lv_calendar_get_btnmatrix(cal);

        if (cbtn != NULL)
        {
            lv_obj_set_style_text_font(cbtn, bench_font_get(12), LV_PART_ITEMS);
            lv_obj_set_style_text_color(cbtn, lv_color_black(), LV_PART_ITEMS);
            lv_obj_set_style_pad_all(cbtn, 0, LV_PART_ITEMS);
        }
    }
    lv_calendar_set_today_date(cal, 2026, 10, 29);
    lv_calendar_set_showed_date(cal, 2026, 10);
    lv_calendar_set_highlighted_dates(cal, cal_high, 2);
    lv_calendar_header_arrow_create(cal);
    cal_header_arrow_fix(cal);
}

/* ------------------------------------------------------------------------- */
/* page 8: layout / animation / timer / event / group                        */
/* ------------------------------------------------------------------------- */

static void anim_x_cb(void *var, int32_t v)
{
    lv_obj_set_x((lv_obj_t *)var, (lv_coord_t)v);
}

static void anim_opa_cb(void *var, int32_t v)
{
    lv_obj_set_style_opa((lv_obj_t *)var, (lv_opa_t)v, 0);
}

static void click_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    lv_obj_t *tgt = lv_event_get_target(e);
    lv_obj_t *cur = lv_event_get_current_target(e);
    void *ud = lv_event_get_user_data(e);

    lv_event_get_param(e);
    (void)cur;
    (void)ud;

    if (code == LV_EVENT_CLICKED)
    {
        click_cnt++;
        if (click_lbl != NULL && lv_obj_is_valid(click_lbl))
            lv_label_set_text_fmt(click_lbl, "clicks: %d", click_cnt);
        lv_obj_set_style_bg_color(tgt, lv_palette_main(LV_PALETTE_TEAL), 0);
    }
}

static void timer_cb(lv_timer_t *t)
{
    timer_cnt++;
    if (click_lbl != NULL && lv_obj_is_valid(click_lbl))
        lv_label_set_text_fmt(click_lbl, "timer: %d", timer_cnt);
    if (t != NULL)
        lv_timer_set_repeat_count(t, 10);
}

static void page_layout(lv_obj_t *scr)
{
    lv_obj_t *flex;
    lv_obj_t *grid;
    lv_obj_t *scroll;
    lv_obj_t *a;
    lv_obj_t *b;
    lv_obj_t *c;
    lv_obj_t *btn;
    lv_obj_t *btn2;
    lv_group_t *grp;
    lv_anim_t anim;
    lv_anim_timeline_t *tl;
    int i;

    add_title(scr, "layout / anim / timer / event / group");

    /* flex */
    flex = box(scr, 10, 38, 370, 90, lv_palette_lighten(LV_PALETTE_GREY, 4), NULL);
    lv_obj_set_flex_flow(flex, LV_FLEX_FLOW_ROW_WRAP);
    lv_obj_set_flex_align(flex, LV_FLEX_ALIGN_SPACE_AROUND, LV_FLEX_ALIGN_CENTER,
                          LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_row(flex, 4, 0);
    lv_obj_set_style_pad_column(flex, 4, 0);
    for (i = 0; i < 4; i++)
    {
        a = box(flex, 0, 0, 60, 34, lv_palette_main(LV_PALETTE_BLUE), NULL);
        lv_obj_set_flex_grow(a, 1);
        lv_obj_set_style_flex_flow(a, LV_FLEX_FLOW_ROW, 0);
    }
    lv_obj_set_layout(flex, LV_LAYOUT_FLEX);

    /* grid */
    grid = box(scr, 10, 138, 370, 100, lv_palette_lighten(LV_PALETTE_GREY, 4), NULL);
    lv_obj_set_grid_dsc_array(grid, grid_col_dsc, grid_row_dsc);
    lv_obj_set_grid_align(grid, LV_GRID_ALIGN_SPACE_BETWEEN,
                          LV_GRID_ALIGN_SPACE_BETWEEN);
    lv_obj_set_style_pad_all(grid, 4, 0);
    for (i = 0; i < 6; i++)
    {
        b = box(grid, 0, 0, 40, 30, lv_palette_main(LV_PALETTE_GREEN), NULL);
        lv_obj_set_grid_cell(b, LV_GRID_ALIGN_STRETCH, i % 3, 1,
                             LV_GRID_ALIGN_STRETCH, i / 3, 1);
    }
    lv_obj_set_layout(grid, LV_LAYOUT_GRID);

    /* scroll */
    scroll = box(scr, 10, 248, 370, 80, lv_palette_lighten(LV_PALETTE_GREY, 3), NULL);
    lv_obj_set_flex_flow(scroll, LV_FLEX_FLOW_ROW);
    lv_obj_set_scroll_dir(scroll, LV_DIR_HOR);
    lv_obj_set_scrollbar_mode(scroll, LV_SCROLLBAR_MODE_ACTIVE);
    lv_obj_set_scroll_snap_x(scroll, LV_SCROLL_SNAP_CENTER);
    for (i = 0; i < 8; i++)
    {
        c = box(scroll, 0, 0, 70, 60, lv_palette_main(LV_PALETTE_ORANGE), NULL);
        lv_obj_set_style_bg_opa(c, LV_OPA_COVER, 0);
    }
    lv_obj_scroll_to(scroll, 40, 0, LV_ANIM_OFF);
    lv_obj_scroll_by(scroll, 20, 0, LV_ANIM_OFF);
    lv_obj_scroll_to_view(lv_obj_get_child(scroll, 2), LV_ANIM_OFF);
    lv_obj_update_snap(scroll, LV_ANIM_OFF);

    /* animation on a box, plus a timeline that moves a second box */
    a = box(scr, 10, 338, 60, 40, lv_palette_main(LV_PALETTE_PURPLE), "anim");
    lv_anim_init(&anim);
    lv_anim_set_var(&anim, a);
    lv_anim_set_values(&anim, 10, 300);
    lv_anim_set_time(&anim, 4000);
    lv_anim_set_delay(&anim, 100);
    lv_anim_set_playback_time(&anim, 4000);
    lv_anim_set_playback_delay(&anim, 100);
    lv_anim_set_repeat_count(&anim, LV_ANIM_REPEAT_INFINITE);
    lv_anim_set_repeat_delay(&anim, 100);
    lv_anim_set_early_apply(&anim, false);
    lv_anim_set_exec_cb(&anim, anim_x_cb);
    lv_anim_set_path_cb(&anim, lv_anim_path_ease_in_out);
    lv_anim_start(&anim);

    b = box(scr, 10, 392, 50, 40, lv_palette_main(LV_PALETTE_RED), "tl");
    lv_anim_t a2;
    lv_anim_init(&a2);
    lv_anim_set_var(&a2, b);
    lv_anim_set_values(&a2, LV_OPA_TRANSP, LV_OPA_COVER);
    lv_anim_set_time(&a2, 2000);
    lv_anim_set_repeat_count(&a2, LV_ANIM_REPEAT_INFINITE);
    lv_anim_set_playback_time(&a2, 2000);
    lv_anim_set_exec_cb(&a2, anim_opa_cb);
    lv_anim_set_path_cb(&a2, lv_anim_path_overshoot);
    tl = lv_anim_timeline_create();
    lv_anim_timeline_add(tl, 0, &a2);
    lv_anim_timeline_set_progress(tl, 0);
    lv_anim_timeline_set_reverse(tl, false);
    lv_anim_timeline_start(tl);
    /* Freeze the box at its progress-0 opacity while the rest of the page is
     * built. The timeline and its descriptor array are not part of the screen's
     * object tree, so they are released explicitly at the end of this function
     * instead of here. */
    lv_anim_timeline_stop(tl);

    /* event handling */
    click_lbl = lv_label_create(scr);
    lv_label_set_text(click_lbl, "clicks: 0");
    lv_obj_set_pos(click_lbl, 150, 338);
    lv_obj_set_style_text_font(click_lbl, bench_font_get(12), 0);
    lv_obj_set_style_text_color(click_lbl, lv_color_black(), 0);

    btn = lv_btn_create(scr);
    lv_obj_set_pos(btn, 150, 360);
    lv_obj_set_size(btn, 90, 36);
    lv_obj_add_event_cb(btn, click_cb, LV_EVENT_CLICKED, (void *)1);
    lv_obj_add_event_cb(btn, click_cb, LV_EVENT_ALL, (void *)2);
    lv_event_send(btn, LV_EVENT_CLICKED, NULL);

    btn2 = lv_btn_create(scr);
    lv_obj_set_pos(btn2, 250, 360);
    lv_obj_set_size(btn2, 90, 36);
    lv_obj_add_event_cb(btn2, click_cb, LV_EVENT_CLICKED, (void *)3);

    /* timer */
    lv_timer_t *t = lv_timer_create(timer_cb, 500, NULL);
    lv_timer_set_period(t, 500);
    lv_timer_set_repeat_count(t, 10);
    lv_timer_pause(t);
    lv_timer_resume(t);
    lv_timer_del(t);

    /* group / indev */
    grp = lv_group_create();
    lv_group_add_obj(grp, btn);
    lv_group_add_obj(grp, btn2);
    lv_group_focus_obj(btn);
    lv_group_focus_next(grp);
    lv_group_set_editing(grp, false);
    lv_group_set_default(grp);
    lv_group_focus_freeze(grp, false);
    {
        lv_indev_t *indev = lv_indev_get_next(NULL);
        if (indev != NULL)
            lv_indev_set_group(indev, grp);
    }
    lv_group_get_default();
    lv_group_remove_obj(btn2);

    /* fade helpers */
    lv_obj_fade_in(btn2, 300, 0);
    lv_obj_fade_out(b, 300, 400);

    /* anim / timer teardown helpers */
    lv_anim_get_timer();
    lv_anim_del(a, anim_x_cb);

    /* The timeline and group are not in the screen's object tree, so lv_obj_clean
     * does not reclaim them. Without explicit destruction each rebuild leaks about
     * 290 B steadily (measured: +14.7 KB over 50 rounds). */
    lv_anim_timeline_del(tl);
    lv_group_set_default(NULL);   /* default group is global; clear it before free */
    lv_group_del(grp);
}

/* ------------------------------------------------------------------------- */
/* page 9: watch mainmenu honeycomb - 19 ezip icons on a hex grid            */
/* ------------------------------------------------------------------------- */

/* Watch reference pages all use a black background: after fitting the dial to the
 * short side the four corners are left over, and a white background would expose
 * large white edges */
static void watch_page_bg(lv_obj_t *scr)
{
    lv_obj_set_style_bg_color(scr, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);
}

/* Axial coordinates (pointy-top hexagonal grid), three rings 1+6+12 = 19 cells.
 * Occupancy condition max(|q|,|r|,|q+r|) <= 2; along x, 2q+r is symmetric in [-4,4] */
#define HEX_ICON_N 19
static const int8_t hex_q[HEX_ICON_N] =
{
    0,
    1,  1,  0, -1, -1,  0,
    2,  2,  1,  0, -1, -2, -2, -2, -1,  0,  1,  2,
};
static const int8_t hex_r[HEX_ICON_N] =
{
    0,
    0, -1, -1,  0,  1,  1,
    -1, -2, -2, -2, -1,  0,  1,  2,  2,  2,  1,  0,
};

static const lv_img_dsc_t *hex_icons[HEX_ICON_N] =
{
    &img_clock,
    &img_messages, &img_mail, &img_phone, &img_camera, &img_passbook, &img_maps,
    &weather, &img_workout, &img_settings, &img_compass, &img_calendar,
    &img_activity, &img_stopwatch, &img_itunes, &img_group, &img_alarm,
    &img_mountion, &img_red_heart,
};

static void page_honeycomb(lv_obj_t *scr)
{
    int hor = lv_disp_get_hor_res(NULL);
    int ver = lv_disp_get_ver_res(NULL);
    /* The hex grid spans 8*cos30 deg = 6.928 cells horizontally and 6 cells
     * vertically; the icon diameter is 1.6 cells, leaving only a narrow gap between
     * neighbours and filling the screen. Compute for both width and height and take
     * the smaller one so nothing goes off-screen */
    int cell_w = hor * 100 / 858;                 /* hor/(6.928+1.60) */
    int cell_h = (ver - 32) * 100 / 760;          /* (ver-title bar)/(6+1.60) */
    int cell = LV_MIN(cell_w, cell_h);
    int icon_w;
    int zoom;
    int cx = hor / 2;
    int cy = 32 + (ver - 32) / 2;                 /* center the area below the title bar */
    int i;

    /* On a screen shorter than the title bar cell_h goes non-positive, which
     * would turn into a negative zoom; keep at least one pixel per cell */
    if (cell < 1)
        cell = 1;

    icon_w = cell * 160 / 100;
    zoom = icon_w * LV_IMG_ZOOM_NONE / 90;        /* ezip source icon is about 90px wide */

    watch_page_bg(scr);
    add_title(scr, "watch mainmenu: ezip honeycomb x19 (fit screen)");
    lv_obj_set_style_text_color(title_lbl, lv_color_white(), 0);

    for (i = 0; i < HEX_ICON_N; i++)
    {
        const lv_img_dsc_t *dsc = hex_icons[i];
        int x = (2 * hex_q[i] + hex_r[i]) * cell * 87 / 100;   /* sqrt(3)/2 step */
        int y = hex_r[i] * cell * 3 / 2;                       /* 1.5 step */
        /* Center using the source image size, not the zoomed size. lv_img defaults
         * to LV_IMG_SIZE_MODE_VIRTUAL: the layout size equals the source size and
         * zoom only affects drawing; centering with the zoomed size would offset
         * everything by (source - zoomed)/2 when zoom != 256, and icons of different
         * sizes would be offset inconsistently */
        lv_obj_t *img = lv_img_create(scr);

        lv_img_set_src(img, dsc);
        lv_img_set_zoom(img, zoom);
        (lv_obj_set_pos)(img, cx + x - dsc->header.w / 2, cy + y - dsc->header.h / 2);
    }
}

/* ------------------------------------------------------------------------- */
/* pages 10-12: watch faces - static 10:09:30, angle unit 0.1 degree         */
/* ------------------------------------------------------------------------- */

#define BENCH_HOUR_ANGLE   (10 * 300 + 9 * 5 + 10)   /* 10:09:30 -> hour hand */
#define BENCH_MINUTE_ANGLE (9 * 60 + 30 + 10)
#define BENCH_SECOND_ANGLE (30 * 60 + 10)

/* Watch dial assets are designed for a 410x494 screen, and the hands are scaled by
 * the design screen width 410; the background is scaled to the real screen's short
 * side so it fills the whole screen */
#define BENCH_CLOCK_DESIGN_W 410
#define BENCH_CLOCK_BG_ANGLE 450   /* rotate_bg background statically rotated 45 deg */

/* The rotate background needs a pixel-level rotation: rotating the source data
 * straight from flash (XIP) costs hundreds of ms per frame (measured only 14 FPS).
 * The watch app first copies the background image to RAM and then rotates, so do
 * the same here: copy it to the system heap and free it on page switch, avoiding
 * pollution of later pages' heap statistics */
static lv_img_dsc_t rotate_bg_ram;

static void rotate_bg_cache_free(void)
{
    if (rotate_bg_ram.data != NULL)
    {
        lv_img_cache_invalidate_src(&rotate_bg_ram);   /* clear the stale cache pointer first */
        rt_free((void *)rotate_bg_ram.data);
        rotate_bg_ram.data = NULL;
        rotate_bg_ram.data_size = 0;
    }
}

static const lv_img_dsc_t *rotate_bg_cached(void)
{
    if (rotate_bg_ram.data == NULL)
    {
        uint32_t sz = clock_rotate_bg_bg.data_size;
        uint8_t *buf = (uint8_t *)rt_malloc(sz);

        if (buf != NULL)
        {
            rt_memcpy(buf, clock_rotate_bg_bg.data, sz);
            rotate_bg_ram.header = clock_rotate_bg_bg.header;
            rotate_bg_ram.data = buf;
            rotate_bg_ram.data_size = sz;
        }
    }
    return rotate_bg_ram.data ? &rotate_bg_ram : &clock_rotate_bg_bg;
}

static void page_clock_rotate(lv_obj_t *scr)
{
    lv_obj_t *bg = lv_img_create(scr);
    lv_obj_t *hour, *minute;
    int short_side = LV_MIN(lv_disp_get_hor_res(NULL), lv_disp_get_ver_res(NULL));
    int bg_zoom = short_side * LV_IMG_ZOOM_NONE / clock_rotate_bg_bg.header.w;
    int hand_zoom = short_side * LV_IMG_ZOOM_NONE / BENCH_CLOCK_DESIGN_W;

    watch_page_bg(scr);
    add_title(scr, "watch face: rotate_bg (ezip bg + hands)");
    lv_obj_set_style_text_color(title_lbl, lv_color_white(), 0);

    lv_img_set_src(bg, rotate_bg_cached());
    lv_img_set_zoom(bg, bg_zoom);
    lv_img_set_angle(bg, BENCH_CLOCK_BG_ANGLE);
    (lv_obj_align)(bg, LV_ALIGN_CENTER, 0, 0);

    /* The hand is 23x240 with the pivot at the image center by default; align CENTER
     * so the pivot lands at the screen center */
    hour = lv_img_create(scr);
    lv_img_set_src(hour, &clock_rotate_bg_hour_hand);
    lv_img_set_zoom(hour, hand_zoom);
    (lv_obj_align)(hour, LV_ALIGN_CENTER, 0, 0);
    lv_img_set_angle(hour, BENCH_HOUR_ANGLE);

    minute = lv_img_create(scr);
    lv_img_set_src(minute, &clock_rotate_bg_minute_hand);
    lv_img_set_zoom(minute, hand_zoom);
    (lv_obj_align)(minute, LV_ALIGN_CENTER, 0, 0);
    lv_img_set_angle(minute, BENCH_MINUTE_ANGLE);
}

static void page_clock_simple(lv_obj_t *scr)
{
    lv_obj_t *bg = lv_img_create(scr);
    lv_obj_t *hour, *minute, *second;
    int short_side = LV_MIN(lv_disp_get_hor_res(NULL), lv_disp_get_ver_res(NULL));
    int bg_zoom = short_side * LV_IMG_ZOOM_NONE / clock_simple_bg.header.w;
    int hand_zoom = short_side * LV_IMG_ZOOM_NONE / BENCH_CLOCK_DESIGN_W;

    watch_page_bg(scr);
    add_title(scr, "watch face: simple (large ezip bg + 3 hands)");
    lv_obj_set_style_text_color(title_lbl, lv_color_white(), 0);

    lv_img_set_src(bg, &clock_simple_bg);
    lv_img_set_zoom(bg, bg_zoom);
    (lv_obj_align)(bg, LV_ALIGN_CENTER, 0, 0);

    /* Hand pivot and offset follow watch app_clock_simple.c: align CENTER so the
     * pivot lands at the dial center. Pivot coordinates are in image space and do
     * not depend on zoom, so the offset formula stays unchanged */
    hour = lv_img_create(bg);
    lv_img_set_src(hour, &clock_simple_hour_hand);
    lv_img_set_zoom(hour, hand_zoom);
    lv_img_set_pivot(hour, 7, 157);
    (lv_obj_align)(hour, LV_ALIGN_CENTER, 0, (clock_simple_hour_hand.header.h >> 1) - 157);
    lv_img_set_angle(hour, BENCH_HOUR_ANGLE);

    minute = lv_img_create(bg);
    lv_img_set_src(minute, &clock_simple_minute_hand);
    lv_img_set_zoom(minute, hand_zoom);
    lv_img_set_pivot(minute, 7, 186);
    (lv_obj_align)(minute, LV_ALIGN_CENTER, 0, (clock_simple_minute_hand.header.h >> 1) - 186);
    lv_img_set_angle(minute, BENCH_MINUTE_ANGLE);

    second = lv_img_create(scr);
    lv_img_set_src(second, &clock_simple_second_hand);
    lv_img_set_zoom(second, hand_zoom);
    lv_img_set_pivot(second, 6, 230);
    (lv_obj_align)(second, LV_ALIGN_CENTER, 0, (clock_simple_second_hand.header.h >> 1) - 230);
    lv_img_set_angle(second, BENCH_SECOND_ANGLE);
}

static void page_clock_dial(lv_obj_t *scr)
{
    lv_obj_t *bg = lv_img_create(scr);
    lv_obj_t *hour, *minute, *second;
    int short_side = LV_MIN(lv_disp_get_hor_res(NULL), lv_disp_get_ver_res(NULL));
    int bg_zoom = short_side * LV_IMG_ZOOM_NONE / img_dial_bg.header.w;
    int hand_zoom = short_side * LV_IMG_ZOOM_NONE / BENCH_CLOCK_DESIGN_W;

    watch_page_bg(scr);
    add_title(scr, "watch face: dial (large ezip bg zoom-to-fit)");
    lv_obj_set_style_text_color(title_lbl, lv_color_white(), 0);

    lv_img_set_src(bg, &img_dial_bg);
    lv_img_set_zoom(bg, bg_zoom);
    (lv_obj_align)(bg, LV_ALIGN_CENTER, 0, 0);

    /* The centering offset of the three hands is computed as source header.h / 2
     * - pivot_y; both pivot coordinates and header size are in source space, so the
     * offset must not be multiplied by hand_zoom; hard-coded values that were scaled
     * by hand_zoom made the pivots drift from the dial center and fail to coincide
     * under different zooms */
    hour = lv_img_create(scr);
    lv_img_set_src(hour, &clock_dial_point_h);
    lv_img_set_zoom(hour, hand_zoom);
    lv_img_set_pivot(hour, 17, 108);
    (lv_obj_align)(hour, LV_ALIGN_CENTER, 0,
                   clock_dial_point_h.header.h / 2 - 108);
    lv_img_set_angle(hour, BENCH_HOUR_ANGLE);

    minute = lv_img_create(scr);
    lv_img_set_src(minute, &clock_dial_point_m);
    lv_img_set_zoom(minute, hand_zoom);
    lv_img_set_pivot(minute, 20, 140);
    (lv_obj_align)(minute, LV_ALIGN_CENTER, 0,
                   clock_dial_point_m.header.h / 2 - 140);
    lv_img_set_angle(minute, BENCH_MINUTE_ANGLE);

    second = lv_img_create(scr);
    lv_img_set_src(second, &clock_dial_point_s);
    lv_img_set_zoom(second, hand_zoom);
    lv_img_set_pivot(second, 8, 160);
    (lv_obj_align)(second, LV_ALIGN_CENTER, 0,
                   clock_dial_point_s.header.h / 2 - 160);
    lv_img_set_angle(second, BENCH_SECOND_ANGLE);
}

/* ------------------------------------------------------------------------- */
/* page 13: watch pull-down notification list (msg/dropdown)                 */
/* ------------------------------------------------------------------------- */

static void page_msg_drop(lv_obj_t *scr)
{
    /* Pull-down message list modelled on watch app_clock_status_bar.c; the ext font
     * manager is replaced by bench_font, and the emoji image font and snapshot
     * optimization are omitted */
    static const struct
    {
        const char *title;
        const char *content;
        uint8_t title_font;
        uint8_t content_font;
        uint32_t content_color;
        uint8_t content_h;      /* container height, percent of screen height */
    } msgs[5] =
    {
        /* Original Chinese text kept on purpose: this page reproduces the watch
         * notification list, and the CJK glyphs are part of the font workload. */
        {"思澈科技欢迎您", "思澈科技欢迎您", 16, 36, 0x00FF00, 16},
        {"思澈科技欢迎您", "思澈科技欢迎您", 16, 28, 0x00FF00, 9},
        {"思澈科技欢迎您", "思澈科技欢迎您", 16, 24, 0x00FF00, 9},
        {
            "关于我们", "思澈科技是一家专注于物联网技术的公司，提供一站式的物联网解决方案。"
            "最先提出嵌入式MCU+GPU的物联网解决方案，为客户提供更高性能、更低功耗的物联网产品。",
            12, 16, 0x000000, 13
        },
        {
            "我们是谁", "思澈科技成立於2019年3月，總部位於上海張江高科技園區，在重慶、北京、深圳、"
            "蘇州均設有分子公司，團隊成員均來自於美國、中國的一線電晶體設計企業，包括Marvell、"
            "Broadcom、Amazon、紫光展銳、聯發科等，碩士以上學歷占比超過80%；團隊骨幹具有豐富的"
            "產品定義->自主研發->大規模量產的全流程經驗，由這些骨幹成員主導研發的晶片累計出貨超過10億顆。",
            12, 12, 0x0080FF, 9
        },
    };

    lv_obj_t *panel = lv_obj_create(scr);
    lv_obj_t *header, *base, *title, *cont, *lbl;
    int i;

    watch_page_bg(scr);
    add_title(scr, "watch pull-down: notification list");
    lv_obj_set_style_text_color(title_lbl, lv_color_white(), 0);

    lv_obj_remove_style_all(panel);
    lv_obj_set_size(panel, LV_PCT(100), LV_PCT(100));
    lv_obj_set_style_bg_color(panel, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(panel, LV_OPA_COVER, 0);

    header = lv_label_create(panel);
    lv_label_set_text(header, "Notifications");
    lv_obj_set_style_text_font(header, bench_font_get(20), 0);
    lv_obj_set_style_text_color(header, lv_color_white(), 0);
    lv_obj_set_width(header, LV_PCT(100));
    lv_obj_align(header, LV_ALIGN_TOP_MID, 0, 8);
    base = header;

    for (i = 0; i < 5; i++)
    {
        title = lv_label_create(panel);
        lv_label_set_text(title, msgs[i].title);
        lv_obj_set_style_text_font(title, bench_font_get(msgs[i].title_font), 0);
        lv_obj_set_style_text_color(title, lv_color_white(), 0);
        lv_obj_set_width(title, LV_PCT(80));
        lv_label_set_long_mode(title, LV_LABEL_LONG_SCROLL_CIRCULAR);
        lv_obj_align_to(title, base, LV_ALIGN_OUT_BOTTOM_LEFT, 0, 14);

        cont = lv_obj_create(panel);
        lv_obj_set_size(cont, LV_PCT(100), LV_PCT(msgs[i].content_h));
        lv_obj_set_style_bg_color(cont, lv_palette_main(LV_PALETTE_GREY), 0);
        lv_obj_set_style_bg_opa(cont, LV_OPA_80, 0);
        lv_obj_set_style_pad_all(cont, 6, 0);
        lv_obj_align_to(cont, title, LV_ALIGN_OUT_BOTTOM_LEFT, 0, 4);

        lbl = lv_label_create(cont);
        lv_label_set_text(lbl, msgs[i].content);
        lv_obj_set_style_text_font(lbl, bench_font_get(msgs[i].content_font), 0);
        lv_obj_set_style_text_color(lbl, lv_color_hex(msgs[i].content_color), 0);
        lv_obj_set_width(lbl, LV_PCT(100));
        lv_label_set_long_mode(lbl, LV_LABEL_LONG_WRAP);
        lv_obj_center(lbl);

        base = cont;
    }
}



/* ------------------------------------------------------------------------- */
/* page table                                                                */
/* ------------------------------------------------------------------------- */

typedef void (*page_builder_t)(lv_obj_t *scr);

static const char *page_names[] =
{
    "obj/style",
    "label/span",
    "image/canvas",
    "chart/meter",
    "table/list",
    "input",
    "containers",
    "calendar/msgbox",
    "layout/anim",
    "menu/honeycomb",
    "clock/rotate_bg",
    "clock/simple",
    "clock/dial",
    "msg/dropdown",
};

static const page_builder_t page_builders[] =
{
    page_obj,
    page_label,
    page_image,
    page_chart,
    page_table,
    page_input,
    page_container,
    page_calendar,
    page_layout,
    page_honeycomb,
    page_clock_rotate,
    page_clock_simple,
    page_clock_dial,
    page_msg_drop,
};

/* ------------------------------------------------------------------------- */
/* public API                                                                */
/* ------------------------------------------------------------------------- */

int bench_page_count(void)
{
    return (int)(sizeof(page_builders) / sizeof(page_builders[0]));
}

const char *bench_page_name(int id)
{
    if (id < 0 || id >= bench_page_count())
        return "?";

    return page_names[id];
}

lv_obj_t *bench_page_build(int id)
{
    lv_obj_t *scr = new_screen();

    /* The old page objects have been freed by lv_obj_clean, so only now is it safe
     * to reclaim the rotate background cache */
    rotate_bg_cache_free();

    if (id < 0 || id >= bench_page_count())
        id = 0;

    click_lbl = NULL;
    title_lbl = NULL;
    click_cnt = 0;
    timer_cnt = 0;

    page_builders[id](scr);

    /* Transform/layer objects inside the page may cover the title; raise the title
     * to the front after building */
    if (title_lbl != NULL && lv_obj_is_valid(title_lbl))
        lv_obj_move_foreground(title_lbl);

    freeze_scroll(scr);
    lv_obj_update_layout(scr);
    lv_obj_invalidate(scr);
    return scr;
}

void bench_pages_reset(void)
{
    if (cur_scr == NULL)
        return;

    lv_obj_clean(cur_scr);
    /* The page objects are gone, so the rotate background copy is no longer
     * referenced and can be returned to the heap */
    rotate_bg_cache_free();
    lv_obj_invalidate(cur_scr);
}
