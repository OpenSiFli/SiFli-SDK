/*
 * SPDX-FileCopyrightText: 2025 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef _AIC_COMPILER_H_
#define _AIC_COMPILER_H_

#ifndef __INLINE

    #define __INLINE     //inline
#endif /* _COMPILER_H_ */

#ifndef __STATIC_INLINE
    #define __STATIC_INLINE   static inline
#endif /* __STATIC_INLINE */


#if defined(__CC_ARM)
    #pragma anon_unions
#endif

#if defined ( __ICCARM__ ) /*!< IAR Compiler */
    #define DECLARE_ALIGNED_64() _Pragma("data_alignment=64")
    #define DECLARE_ALIGNED_32() _Pragma("data_alignment=32")
#else
    #define __ALIGN__(n)
#endif


#ifndef dbg_vsnprintf
    #define dbg_vsnprintf vsnprintf
#endif
#ifndef dbg_vsprintf
    #define dbg_vsprintf  vsprintf
#endif

/* Note: aicwf_dbg_snprintf is a platform porting interface (declared in plat_port.h, implemented in plat_port.c);
 * the driver calls that platform function directly, so no same-name macro is defined here to avoid clashing with stdio/platform declarations */
#endif /* _AIC_COMPILER_H_ */
