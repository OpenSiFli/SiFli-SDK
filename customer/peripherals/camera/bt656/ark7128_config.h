/**
 * @file ark7128_config.h
 * @brief Application customization of ARK7128 decoder registers.
 *
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef __ARK7128_CONFIG_H__
#define __ARK7128_CONFIG_H__

#include <rtthread.h>

#ifdef __cplusplus
extern "C"
{
#endif

/**
 * @brief Video input format.
 *
 * Selected by menuconfig under @c ARK7128 @c -> @c Video\ input\ format.
 */
typedef enum
{
    ARK7128_MODE_UNKNOWN = 0, /**< Unconfigured or unknown format */
    ARK7128_MODE_CVBS_PAL,    /**< CVBS PAL, 720x288 single field */
    ARK7128_MODE_CVBS_NTSC,   /**< CVBS NTSC, 720x240 single field */
    ARK7128_MODE_AHD_720P25,  /**< AHD 720P 25fps, 1280x720 full frame */
    ARK7128_MODE_AHD_720P30,  /**< AHD 720P 30fps, 1280x720 full frame */
} ark7128_mode_t;

/**
 * @brief One register operation.
 *
 * @details When the page changes, 0xE8 is written first, then the register
 *          operation is performed.
 */
struct ark7128_reg_op
{
    rt_uint8_t page; /**< Register page number */
    rt_uint8_t reg;  /**< Register address inside the page */
    rt_uint8_t val;  /**< Value to write (ignored by RMW operations) */
    rt_uint8_t op;   /**< Operation type, see ARK7128_OP_xxx */
};

/** @brief Write val directly */
#define ARK7128_OP_WRITE 0U
/** @brief Read-modify-write page 0 register 0xE4: (v & 0xCF) | 0x20 */
#define ARK7128_OP_RMW_E4 1U

/**
 * @brief Register sequences in download order, before input source selection.
 *
 * The main table must include its own page selects. Each optional sequence
 * selects its first page and every subsequent page change automatically.
 * Do not target 0xE8 in either sequence. Use NULL and zero to omit a sequence.
 */
struct ark7128_reg_config
{
    const rt_uint8_t (*reg_tbl)[2]; /**< Required [register, value] pairs */
    rt_uint16_t reg_pairs; /**< Number of pairs, including page selects */
    const struct ark7128_reg_op *extra; /**< Format-specific operations */
    rt_uint16_t extra_cnt;              /**< Number of extra operations */
    const struct ark7128_reg_op *patch; /**< Operations appended after extra */
    rt_uint16_t patch_cnt;              /**< Number of patch operations */
};

/**
 * @brief Override this function to customize each decoder configuration.
 *
 * The driver holds the I2C lock. Only edit the descriptor. Do not retain it,
 * block, perform I2C transfers or re-enter the driver. Supply static const
 * arrays with matching counts and preserve the selected capture geometry,
 * sync codes, pixel format and timing. Use bt656_set_source() for input
 * selection.
 *
 * @param[in] mode Video format selected by Kconfig.
 * @param[in,out] cfg Default main table and extra operations, with no patch.
 * @return RT_EOK to proceed, or an error to abort before writing the table.
 */
int ark7128_customize_config(ark7128_mode_t mode,
                             struct ark7128_reg_config *cfg);

#ifdef __cplusplus
}
#endif

#endif /* __ARK7128_CONFIG_H__ */
