/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "bench_font.h"

#ifdef LV_USING_FREETYPE_ENGINE
    #include "lvsf/lvsf_font.h"
#endif

#include "lvgl.h"

static const lv_font_t *fallback_montserrat(int size)
{
    switch (size)
    {
    case 12:
        return &lv_font_montserrat_12;
    case 16:
        return &lv_font_montserrat_16;
    case 20:
        return &lv_font_montserrat_20;
    case 24:
        return &lv_font_montserrat_24;
    case 28:
        return &lv_font_montserrat_28;
    case 36:
        return &lv_font_montserrat_36;
    default:
        return LV_FONT_DEFAULT;
    }
}

const lv_font_t *bench_font_get(int size)
{
#ifdef LV_USING_FREETYPE_ENGINE
    lv_font_t *f = lvsf_get_font_by_name("DroidSansFallback_Simplified", size);
    if (f)
        return f;
#endif
    return fallback_montserrat(size);
}

int bench_font_available(void)
{
#ifdef LV_USING_FREETYPE_ENGINE
    return lvsf_get_font_by_name("DroidSansFallback_Simplified", 16) != NULL ? 1 : 0;
#else
    return 0;
#endif
}
