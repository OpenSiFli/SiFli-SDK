/*
 * SPDX-FileCopyrightText: 2019-2022 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef LV_CONF_SIFLI_H
#define LV_CONF_SIFLI_H

#define LV_USE_DEV_VERSION

#include "rtconfig.h"

#include "lv_conf_kconfig_remap_v9.h"
#include "lv_conf_kconfig_remap_v8.h"

#if defined(LVGL_V9) && defined(PSRAM_CACHE_WB)
    /* Cortex-M33 D-Cache lines are 32 bytes. Align LVGL draw buffers so DMA/EPIC
     * destination invalidation cannot share a cache line with adjacent heap data. */
    #if !defined(LV_DRAW_BUF_ALIGN) || (LV_DRAW_BUF_ALIGN < 32)
        #undef LV_DRAW_BUF_ALIGN
        #define LV_DRAW_BUF_ALIGN 32
    #endif
#endif

#if 1//def __RTTHREAD__

    #define LV_RTTHREAD_INCLUDE <rtthread.h>
    #include LV_RTTHREAD_INCLUDE

    #define CONFIG_LV_CONF_SKIP

    #define CONFIG_SILFI_PERF_MONITOR  0 //1- lv_refr task will include empty frame(which has no invalid area).

    #ifdef LV_RES_AUTO
        #undef LV_HOR_RES_MAX
        #undef LV_VER_RES_MAX
        #ifdef LCD_HOR_RES_MAX
            #define LV_HOR_RES_MAX LCD_HOR_RES_MAX
            #define LV_VER_RES_MAX LCD_VER_RES_MAX
        #else
            #define LV_HOR_RES_MAX 368
            #define LV_VER_RES_MAX 448
        #endif
    #endif

    #ifdef DISABLE_LVGL_V9
        #define LV_USE_LVSF
    #endif /* DISABLE_LVGL_V9 */
    /*=========================
    MEMORY SETTINGS
    *=========================*/

    #ifdef RT_USING_HEAP
        #define LV_MEM_CUSTOM 1
        #define LV_MEM_CUSTOM_INCLUDE LV_RTTHREAD_INCLUDE
        #define LV_MEM_CUSTOM_ALLOC   rt_malloc
        #define LV_MEM_CUSTOM_FREE    rt_free
        #define LV_MEM_CUSTOM_REALLOC rt_realloc
    #endif


    #ifdef LV_FRAME_BUF_ALIGNED_FOR_VGLITE
        #if (16 == LV_COLOR_DEPTH)
            #define FB_ALIGN_BYTE   (64)
            #define FB_ALIGNED_HOR_RES  RT_ALIGN(LV_HOR_RES_MAX * 2 , FB_ALIGN_BYTE) / 2
        #elif (24 == LV_COLOR_DEPTH)
            #define FB_ALIGN_BYTE   (48)
            #define FB_ALIGNED_HOR_RES  RT_ALIGN(LV_HOR_RES_MAX * 3 , FB_ALIGN_BYTE) / 3
        #elif (32 == LV_COLOR_DEPTH)
            #define FB_ALIGN_BYTE   (64)
            #define FB_ALIGNED_HOR_RES  RT_ALIGN(LV_HOR_RES_MAX * 4 , FB_ALIGN_BYTE) / 4
        #else
            #define FB_ALIGNED_HOR_RES  LV_HOR_RES_MAX
        #endif  /* 16 ==LV_COLOR_DEPTH */
    #else
        #if defined(LVGL_V9) && defined(PSRAM_CACHE_WB)
            #if defined(LV_DRAW_BUF_ALIGN) && (LV_DRAW_BUF_ALIGN > 32) && \
                ((LV_DRAW_BUF_ALIGN & (LV_DRAW_BUF_ALIGN - 1)) == 0)
                #define FB_ALIGN_BYTE   LV_DRAW_BUF_ALIGN
            #else
                #define FB_ALIGN_BYTE   32
            #endif
        #else
            #define FB_ALIGN_BYTE       (1)
        #endif
        #define FB_ALIGNED_HOR_RES  (LV_HOR_RES_MAX)
    #endif /* LV_FRAME_BUF_ALIGNED_FOR_VGLITE */

    /*====================
    HAL SETTINGS
    *====================*/

    #define LV_TICK_CUSTOM 1
    #define LV_TICK_CUSTOM_INCLUDE LV_RTTHREAD_INCLUDE
    #define LV_TICK_CUSTOM_SYS_TIME_EXPR (rt_tick_get_millisecond())    /*Expression evaluating to current system time in ms*/

    #ifndef PKG_LVGL_DISP_REFR_PERIOD
        #define PKG_LVGL_DISP_REFR_PERIOD 33
    #endif /* PKG_LVGL_DISP_REFR_PERIOD */


    #ifndef LV_DISP_DEF_REFR_PERIOD
        #define LV_DISP_DEF_REFR_PERIOD   PKG_LVGL_DISP_REFR_PERIOD
    #endif

    #if defined(LV_FREETYPE_BPP_8)
        #define FT_BPP    8
    #elif defined(LV_FREETYPE_BPP_4)
        #define FT_BPP    4
    #elif defined(LV_FREETYPE_BPP_2)
        #define FT_BPP    2
    #elif (defined(SF32LB55X)||defined(SF32LB56X)||defined(SF32LB58X))
        #define FT_BPP    4
    #else
        #define FT_BPP    2
    #endif

    #ifdef LVGL_V9
        #define LV_IMG_CF_SEQ             0xFF    /* Generate by ezip for directory with __SEQ*/
        #define LV_IMG_CF_GIF             0xFE    /* Generate by ezip for gif file */
        #define LV_IMG_CF_264             0xFD    /* Generate by ezip for 264 file */
        #define LV_IMG_CF_JPG             0xF8    /* Generate by ezip for jpg file */
    #else
        #define LV_IMG_CF_SEQ             0x1F    /* Generate by ezip for directory with __SEQ*/
        #define LV_IMG_CF_GIF             0x1E    /* Generate by ezip for gif file */
        #define LV_IMG_CF_264             0x1D    /* Generate by ezip for 264 file */
        #define LV_IMG_CF_JPG             0x18    /* Generate by ezip for jpg file. modify to 0x18 for compatible with lvgl v8.0 (LV_IMG_CF_USER_ENCODED_2) */
    #endif

    #ifndef _MSC_VER
        #define LV_USE_GPU_SIFLI_EPIC 1

        #ifdef LV_DPI_DEF
            #undef LV_DPI_DEF /* Replace LVGL DPI configuration with LCD_DPI */
        #endif /* LV_DPI_DEF */
        #define LV_DPI_DEF LCD_DPI

        #define COMPATIBLE_WITH_SIFLI_EPIC_FILL  /*Compatible lvgl fill with sifli EPIC fill*/

        #if ((!defined(SF32LB55X) && (4 == FT_BPP)) || (!(defined(SF32LB55X)||defined(SF32LB56X)||defined(SF32LB58X)) && (2 == FT_BPP))) && LV_USING_FREETYPE_ENGINE
            //TODO:  too complex condition
            #define COMPATIBLE_WITH_SIFLI_EPIC_Ax  1 /*Attach dummy pixels for every row to align to 1 byte for A2/A4 color format*/
        #else
            #define COMPATIBLE_WITH_SIFLI_EPIC_Ax  0 /*55x not support Ax*/
        #endif /* SF32LB55X */
    #else
        #define LV_USE_GPU_SIFLI_EPIC 0
        #ifndef LV_DPI_DEF
            #define LV_DPI_DEF 315
        #endif
        #define COMPATIBLE_WITH_SIFLI_EPIC_Ax  0
    #endif /* !_MSC_VER */

    #define LV_USE_GPU       LV_USE_GPU_SIFLI_EPIC
    #define LV_USE_DRAW_EPIC LV_USE_GPU_SIFLI_EPIC

    /*
    Enable dithering for YUV420 images when output format is RGB565
    */
    #if (16 == LV_COLOR_DEPTH)
        #define EPIC_YUV420_DITHER_LEVEL_DEFAULT  EPIC_DITHER_LEVEL_MIDDLE
    #elif (8 == LV_COLOR_DEPTH) || (24 == LV_COLOR_DEPTH) || (32 == LV_COLOR_DEPTH)
        #define EPIC_YUV420_DITHER_LEVEL_DEFAULT  EPIC_DITHER_LEVEL_DISABLE
    #endif /* LV_COLOR_DEPTH */
    /*=======================
    * FEATURE CONFIGURATION
    *=======================*/

    /*-------------
    * Asserts
    *-----------*/
    #undef LV_ASSERT_HANDLER_INCLUDE
    #define LV_ASSERT_HANDLER_INCLUDE LV_RTTHREAD_INCLUDE
    #define LV_ASSERT_HANDLER RT_ASSERT(0);

    /*-------------
    * Others
    *-----------*/

    #define LV_SPRINTF_CUSTOM 1
    #define LV_SPRINTF_INCLUDE LV_RTTHREAD_INCLUDE
    #ifndef DISABLE_LVGL_V8
        #define lv_snprintf  rt_snprintf
        #define lv_vsnprintf rt_vsnprintf
    #endif
    #define LV_SPRINTF_USE_FLOAT 0

    /*=====================
    *  COMPILER SETTINGS
    *====================*/

    #ifdef ARCH_CPU_BIG_ENDIAN
        #define LV_BIG_ENDIAN_SYSTEM 1
    #else
        #define LV_BIG_ENDIAN_SYSTEM 0
    #endif

    #if defined(LVGL_V9) && defined(LV_DRAW_BUF_ALIGN) && (LV_DRAW_BUF_ALIGN > 4) && \
        ((LV_DRAW_BUF_ALIGN & (LV_DRAW_BUF_ALIGN - 1)) == 0)
        #define LV_ATTRIBUTE_MEM_ALIGN ALIGN(LV_DRAW_BUF_ALIGN)
    #elif defined(LVGL_V9) && defined(PSRAM_CACHE_WB)
        #define LV_ATTRIBUTE_MEM_ALIGN ALIGN(32)
    #else
        #define LV_ATTRIBUTE_MEM_ALIGN ALIGN(4)
    #endif

    /*==================
    * EXAMPLES
    *==================*/

    #ifdef PKG_LVGL_USING_EXAMPLES
        #define LV_BUILD_EXAMPLES 1
    #endif


    #ifdef LV_USING_FREETYPE_ENGINE
        #define LV_THEME_DEFAULT_FONT_SMALL        LV_EXT_FONT_GET(FONT_SMALL)
        #define LV_THEME_DEFAULT_FONT_NORMAL       LV_EXT_FONT_GET(FONT_NORMAL)
        #define LV_THEME_DEFAULT_FONT_SUBTITLE     LV_EXT_FONT_GET(FONT_SUBTITLE)
        #define LV_THEME_DEFAULT_FONT_TITLE        LV_EXT_FONT_GET(FONT_TITLE)
        #define LV_THEME_DEFAULT_FONT_BIGL         LV_EXT_FONT_GET(FONT_BIGL)
    #else
        #if LV_HOR_RES_MAX > 350
            #define LV_THEME_DEFAULT_FONT_SMALL         &lv_font_montserrat_16
            #define LV_THEME_DEFAULT_FONT_NORMAL        &lv_font_montserrat_20
            #define LV_THEME_DEFAULT_FONT_SUBTITLE      &lv_font_montserrat_24
            #define LV_THEME_DEFAULT_FONT_TITLE         &lv_font_montserrat_28
            #define LV_THEME_DEFAULT_FONT_BIGL          &lv_font_montserrat_36
        #else
            #define LV_THEME_DEFAULT_FONT_SMALL         &lv_font_montserrat_12
            #define LV_THEME_DEFAULT_FONT_NORMAL        &lv_font_montserrat_16
            #define LV_THEME_DEFAULT_FONT_SUBTITLE      &lv_font_montserrat_20
            #define LV_THEME_DEFAULT_FONT_TITLE         &lv_font_montserrat_24
            #define LV_THEME_DEFAULT_FONT_BIGL          &lv_font_montserrat_28
        #endif
    #endif

    /*--END OF LV_CONF_SIFLI_H--*/

#endif /*__RTTHREAD__*/
#ifndef BSP_USING_PC_SIMULATOR
    #include "rtconfig.h"
    #include "drv_lcd.h"


    /**************************************************
    2. Defination of LCD buffer(s) on PSRAM
    ****************************************************/
    #ifdef LCD_FB_USING_AUTO
        #if   defined(BSP_USING_RAMLESS_LCD) && defined(DRV_LCD_COMPRESSED_BUF_AVALIABLE)
            #define LCD_FB_USING_TWO_COMPRESSED
        #elif defined(BSP_USING_RAMLESS_LCD) && !defined(DRV_LCD_COMPRESSED_BUF_AVALIABLE)
            #define LCD_FB_USING_TWO_UNCOMPRESSED
        #elif !defined(BSP_USING_RAMLESS_LCD) && defined(DRV_LCD_COMPRESSED_BUF_AVALIABLE)
            #define LCD_FB_USING_ONE_COMPRESSED
        #elif !defined(BSP_USING_RAMLESS_LCD) && !defined(DRV_LCD_COMPRESSED_BUF_AVALIABLE)
            #if defined (DRV_EPIC_NEW_API)
                #define LCD_FB_USING_TWO_UNCOMPRESSED
            #else
                #define LCD_FB_USING_ONE_UNCOMPRESSED
            #endif
        #endif
    #endif /* LCD_FB_USING_AUTO */
#endif // !BSP_USING_PC_SIMULATOR

#if defined (DRV_EPIC_NEW_API) && (defined(BSP_USING_RAMLESS_LCD) || defined(LCD_FB_USING_TWO_COMPRESSED)||defined(LCD_FB_USING_TWO_UNCOMPRESSED))
    #define LV_USE_PARTIAL_REFRESH  1
#endif


#ifdef DISABLE_LVGL_V8
    // #ifdef RT_USING_HEAP
    //     #define LV_USE_STDLIB_MALLOC    LV_STDLIB_RTTHREAD
    // #endif

    //Use assembled memcpy/memset
    #undef LV_USE_STDLIB_STRING
    #define LV_USE_STDLIB_STRING    LV_STDLIB_CLIB

    #if defined(__CC_ARM) || defined(__ARMCC_VERSION)
        #undef LV_USE_STDLIB_STRING
        #define LV_USE_STDLIB_STRING    LV_STDLIB_RTTHREAD
    #endif

    #undef LV_USE_STDLIB_SPRINTF
    #define LV_USE_STDLIB_SPRINTF   LV_STDLIB_CLIB

    #ifndef __FILENAME__
        #define __FILENAME__ (strrchr(__FILE__, '\\') ? strrchr(__FILE__, '\\') + 1 : __FILE__)
    #endif
    /*-------------
    * Asserts
    *-----------*/

    #define LV_ASSERT_HANDLER_INCLUDE LV_RTTHREAD_INCLUDE
    #define LV_ASSERT_HANDLER RT_ASSERT(0);

    /*=====================
    *  COMPILER SETTINGS
    *====================*/

    #ifdef ARCH_CPU_BIG_ENDIAN
        #define LV_BIG_ENDIAN_SYSTEM 1
    #else
        #define LV_BIG_ENDIAN_SYSTEM 0
    #endif




    /* Compatible for V8/V9*/
    #define always_zero reserved_2


    #define LV_IMG_CF_TRUE_COLOR_ALPHA LV_COLOR_FORMAT_NATIVE_WITH_ALPHA
    #define LV_IMG_CF_TRUE_COLOR  LV_COLOR_FORMAT_NATIVE


    #define LV_IMG_CF_ALPHA_8BIT  LV_COLOR_FORMAT_A8
    #define LV_IMG_CF_INDEXED_1BIT LV_COLOR_FORMAT_I1

    #define LV_IMG_CF_RAW        LV_COLOR_FORMAT_RAW
    #define LV_IMG_CF_RAW_ALPHA  LV_COLOR_FORMAT_RAW_ALPHA

    #define LV_IMAGE_FLAGS_EZIP  LV_IMAGE_FLAGS_USER1
    #define LV_IMAGE_FLAGS_JPEG  LV_IMAGE_FLAGS_USER2

    #ifndef LV_USE_BIN
        #define LV_USE_BTN LV_USE_BUTTON
    #endif
    #ifndef LV_USE_IMG
        #define LV_USE_IMG LV_USE_IMAGE
    #endif
    typedef unsigned char lv_img_cf_t;
    #define LV_COLOR_CYAN lv_color_make(0x00, 0xFF, 0xFF)
    #define lv_img_cache_invalidate_src(img) lv_image_cache_drop((const void * )img)

    //#ifdef LV_USE_LVSF


    #if 1//(0 == LVGL_VERSION_MINOR) && (0== LVGL_VERSION_PATCH) //v9.0.0
        //#define lv_btnmatrix_ctrl_t lv_buttonmatrix_ctrl_t
        #define lv_btnmatrix_get_btn_text lv_buttonmatrix_get_button_text
        #define LV_COLOR_WHITE lv_color_make(0xFF, 0xFF, 0xFF)
        #define LV_COLOR_SILVER lv_color_make(0xC0, 0xC0, 0xC0)
        #define LV_COLOR_GRAY lv_color_make(0x80, 0x80, 0x80)
        #define LV_COLOR_BLACK lv_color_make(0x00, 0x00, 0x00)
        #define LV_COLOR_RED lv_color_make(0xFF, 0x00, 0x00)
        #define LV_COLOR_MAROON lv_color_make(0x80, 0x00, 0x00)
        #define LV_COLOR_YELLOW lv_color_make(0xFF, 0xFF, 0x00)
        #define LV_COLOR_OLIVE lv_color_make(0x80, 0x80, 0x00)
        #define LV_COLOR_LIME lv_color_make(0x00, 0xFF, 0x00)
        #define LV_COLOR_GREEN lv_color_make(0x00, 0x80, 0x00)
        #define LV_COLOR_CYAN lv_color_make(0x00, 0xFF, 0xFF)
        #define LV_COLOR_AQUA LV_COLOR_CYAN
        #define LV_COLOR_TEAL lv_color_make(0x00, 0x80, 0x80)
        #define LV_COLOR_BLUE lv_color_make(0x00, 0x00, 0xFF)
        #define LV_COLOR_NAVY lv_color_make(0x00, 0x00, 0x80)
        #define LV_COLOR_MAGENTA lv_color_make(0xFF, 0x00, 0xFF)
        #define LV_COLOR_PURPLE lv_color_make(0x80, 0x00, 0x80)
        #define LV_COLOR_ORANGE lv_color_make(0xFF, 0xA5, 0x00)
        #define LV_IMG_ZOOM_NONE 256
        #define lv_mem_alloc lv_malloc
        #define lv_mem_free lv_free
        #define LV_CANVAS_BUF_SIZE_TRUE_COLOR(w,h) LV_CANVAS_BUF_SIZE(w,h,LV_COLOR_DEPTH,1)
        #define lv_canvas_get_img lv_canvas_get_image
        #define lv_draw_img_dsc_t lv_draw_image_dsc_t
        #define lv_draw_img_dsc_init lv_draw_image_dsc_init
        #define lv_img_t lv_image_t
        #define lv_img_class lv_image_class
        #define lv_img_decoder_t lv_image_decoder_t
        #define lv_img_header_t lv_image_header_t
        #define lv_img_src_t lv_image_src_t
        #define lv_img_src_get_type lv_image_src_get_type

        #define lv_img_decoder_dsc_t lv_image_decoder_dsc_t
        #define lv_img_decoder_get_info lv_image_decoder_get_info
        #define lv_img_decoder_create lv_image_decoder_create
        #define lv_img_decoder_set_info_cb lv_image_decoder_set_info_cb
        #define lv_img_decoder_set_open_cb  lv_image_decoder_set_open_cb
        #define lv_img_decoder_set_read_line_cb  lv_image_decoder_set_read_line_cb
        #define lv_img_decoder_set_close_cb lv_image_decoder_set_close_cb
        #define LV_IMG_SRC_FILE LV_IMAGE_SRC_FILE
        #define LV_INDEV_DEF_READ_PERIOD LV_DEF_REFR_PERIOD
        #define lv_list_btn_class lv_list_button_class
        #define LV_DISP_ROT_NONE LV_DISPLAY_ROTATION_0
        #define LV_DISP_ROT_180 LV_DISPLAY_ROTATION_180
        #define lv_scr_load lv_screen_load
        #define lv_btn_class lv_button_class
        #define lv_btnmatrix_class lv_buttonmatrix_class
        #define lv_disp_drv_t lv_display_t
        #define lv_disp_drv_init lv_display_init
        #define lv_disp_dpx lv_display_dpx
        #define LV_STYLE_PROP_ALL LV_STYLE_PROP_FLAG_ALL
        #define LV_IMG_PX_SIZE_ALPHA_BYTE _LV_COLOR_NATIVE_WITH_ALPHA_SIZE
        #define lv_style_set_bg_img_src lv_style_set_bg_image_src
        #define lv_label_set_text_sel_start lv_label_set_text_selection_start
        #define lv_label_set_text_sel_end lv_label_set_text_selection_end
        #define lv_image_get_size_mode(obj) 0
        #define lv_image_set_size_mode(obj,mode)
        // #define lv_label_get_recolor(obj) 1
        // #define lv_label_set_recolor(obj,en)
        #define lv_indev_drv_t lv_indev_t
    #endif /* 0 */

    #if (2 == LVGL_VERSION_MINOR) && (0== LVGL_VERSION_PATCH) //v9.2.0
        #define lv_img_class lv_image_class
        #define lv_btn_class lv_button_class
        #define lv_btnmatrix_class lv_buttonmatrix_class
        #define lv_list_btn_class lv_list_button_class

        #define lv_theme_get_font_bigl lv_theme_get_font_large
        #define lv_theme_get_font_title lv_theme_get_font_normal
        #define lv_theme_get_font_subtitle lv_theme_get_font_small

        #define lv_disp_drv_t lv_display_t
        #define lv_img_header_t lv_image_header_t
    #endif



    //#endif /* LV_USE_LVSF */

    #if LV_COLOR_DEPTH == 1
        #define LV_COLOR_SIZE 8
    #elif LV_COLOR_DEPTH == 8
        #define LV_COLOR_SIZE 8
    #elif LV_COLOR_DEPTH == 16
        #define LV_COLOR_SIZE 16
    #elif LV_COLOR_DEPTH == 24
        #define LV_COLOR_SIZE 24
    #elif LV_COLOR_DEPTH == 32
        #define LV_COLOR_SIZE 32
    #else
        #error "Invalid LV_COLOR_DEPTH in lv_conf.h! Set it to 1, 8, 16 or 32!"
    #endif

#endif

#define LV_USE_PROFILER 0
#if LV_USE_PROFILER
    /*Define custom profiler include*/
    #define LV_PROFILER_INCLUDE "lv_conf_sifli.h"

    /*Profiler definitions*/
    #ifdef PKG_USING_SEGGER_RTT
        extern void lv_debug_task_start_exec_v9(const void *func, const char *func_name);
        extern void lv_debug_task_stop_exec_v9(const void *func);
        extern void lv_debug_mark_start_v9(uint32_t id, const char *desc);
        extern void lv_debug_mark_stop_v9(uint32_t id);

        /*Profiler start point function*/
        #define LV_PROFILER_BEGIN lv_debug_task_start_exec_v9(__func__, __func__)

        /*Profiler end point function*/
        #define LV_PROFILER_END lv_debug_task_stop_exec_v9(__func__)

        /*Profiler start point function with custom tag*/
        #define LV_PROFILER_BEGIN_TAG(tag) lv_debug_mark_start_v9((uint32_t)(tag), #tag)

        /*Profiler end point function with custom tag*/
        #define LV_PROFILER_END_TAG(tag) lv_debug_mark_stop_v9((uint32_t)(tag))

    #endif /* PKG_USING_SEGGER_RTT */
#endif /* LV_USE_PROFILER */


#endif /*LV_CONF_SIFLI_H*/
