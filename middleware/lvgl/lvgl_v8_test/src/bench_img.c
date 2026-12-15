/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "bench_img.h"

static lv_color_t img_buf[BENCH_IMG_NUM][BENCH_IMG_W * BENCH_IMG_H];
static lv_img_dsc_t img_dsc[BENCH_IMG_NUM];
static uint8_t img_ready;

static void fill_checker(lv_color_t *buf)
{
    for (int y = 0; y < BENCH_IMG_H; y++)
    {
        for (int x = 0; x < BENCH_IMG_W; x++)
        {
            lv_color_t c;
            if (x < 2 || y < 2 || x >= BENCH_IMG_W - 2 || y >= BENCH_IMG_H - 2)
                c = lv_color_make(220, 20, 20);
            else if (((x >> 3) + (y >> 3)) & 1)
                c = lv_color_make(250, 250, 250);
            else
                c = lv_color_make(20, 40, 120);
            buf[y * BENCH_IMG_W + x] = c;
        }
    }
}

static void fill_gradient(lv_color_t *buf)
{
    for (int y = 0; y < BENCH_IMG_H; y++)
    {
        for (int x = 0; x < BENCH_IMG_W; x++)
        {
            uint8_t r = (uint8_t)(x * 255 / (BENCH_IMG_W - 1));
            uint8_t g = (uint8_t)(y * 255 / (BENCH_IMG_H - 1));
            uint8_t b = (uint8_t)(255 - ((x + y) * 255 / (BENCH_IMG_W + BENCH_IMG_H - 2)));
            buf[y * BENCH_IMG_W + x] = lv_color_make(r, g, b);
        }
    }
}

static void fill_bars(lv_color_t *buf)
{
    static const uint8_t bar_colors[6][3] =
    {
        {248, 0, 0},   /* 0xF800 RGB565 */
        {248, 192, 0}, /* 0xFE00 RGB565 */
        {0, 252, 0},   /* 0x07E0 RGB565 */
        {0, 252, 248}, /* 0x07FF RGB565 */
        {0, 0, 248},   /* 0x001F RGB565 */
        {248, 0, 248}  /* 0xF81F RGB565 */
    };

    for (int y = 0; y < BENCH_IMG_H; y++)
    {
        for (int x = 0; x < BENCH_IMG_W; x++)
        {
            lv_color_t c;
            if (x == y || x + y == BENCH_IMG_W - 1)
                c = lv_color_make(255, 255, 255);
            else
            {
                const uint8_t *rgb = bar_colors[(x * 6) / BENCH_IMG_W];
                c = lv_color_make(rgb[0], rgb[1], rgb[2]);
            }
            buf[y * BENCH_IMG_W + x] = c;
        }
    }
}

void bench_img_init(void)
{
    if (img_ready)
        return;

    fill_checker(img_buf[0]);
    fill_gradient(img_buf[1]);
    fill_bars(img_buf[2]);

    for (int i = 0; i < BENCH_IMG_NUM; i++)
    {
        img_dsc[i].header.always_zero = 0;
        img_dsc[i].header.w = BENCH_IMG_W;
        img_dsc[i].header.h = BENCH_IMG_H;
        img_dsc[i].header.cf = LV_IMG_CF_TRUE_COLOR;
        img_dsc[i].data_size = sizeof(img_buf[i]);
        img_dsc[i].data = (const uint8_t *)img_buf[i];
    }

    img_ready = 1;
}

lv_img_dsc_t *bench_img_get(int idx)
{
    if (idx < 0 || idx >= BENCH_IMG_NUM)
        return NULL;

    bench_img_init();
    return &img_dsc[idx];
}
