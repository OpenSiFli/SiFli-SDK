/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Font resolver: returns a FreeType vector font at the requested size when
 * available, otherwise falls back to the built-in montserrat bitmap font.
 */
#ifndef BENCH_FONT_H_
#define BENCH_FONT_H_

#include "lvgl.h"

/*
 * Returns a font usable at the given pixel size. Tries FreeType first;
 * falls back to lv_font_montserrat_XX when the TTF has not been loaded.
 * Callers should not cache the returned pointer across font reloads.
 */
const lv_font_t *bench_font_get(int size);

/* Returns non-zero when the default TTF is loaded and serving as font source. */
int bench_font_available(void);

#endif /* BENCH_FONT_H_ */
