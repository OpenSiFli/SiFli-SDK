/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#ifndef BENCH_IMG_H_
#define BENCH_IMG_H_

#include "lvgl.h"

#define BENCH_IMG_W 48
#define BENCH_IMG_H 48
#define BENCH_IMG_NUM 3

void bench_img_init(void);
lv_img_dsc_t *bench_img_get(int idx);

#endif /* BENCH_IMG_H_ */
