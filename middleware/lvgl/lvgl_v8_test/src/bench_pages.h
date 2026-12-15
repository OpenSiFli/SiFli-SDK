/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#ifndef BENCH_PAGES_H
#define BENCH_PAGES_H

#include "lvgl.h"

int bench_page_count(void);
const char *bench_page_name(int id);
lv_obj_t *bench_page_build(int id);
void bench_pages_reset(void);

#endif /* BENCH_PAGES_H */
