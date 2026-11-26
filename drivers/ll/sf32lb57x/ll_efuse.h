/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef __LL_EFUSE_H
#define __LL_EFUSE_H

#include <stddef.h>
#include <stdint.h>
#include "register.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @file ll_efuse.h
 * @brief Header-only low-level eFuse Controller (EFUSEC) APIs for SF32LB57x.
 *
 *        EFUSEC manages one-time programmable eFuse memory organized in 3 banks
 *        (each 8 x 32-bit words). Supports read mode and program mode.
 * @note CR.BANKSEL is 2 bits wide, but this device only implements BANK0..BANK2
 *       data registers (BANK0_DATA0 @0x30 .. BANK2_DATA7 @0x8C); bank 3 has no
 *       result registers and is rejected by @ref LL_EFUSE_BANK_COUNT.
 */

/** @defgroup LL_EFUSE_MODE eFuse Operation Mode */
/** @{ */
#define LL_EFUSE_MODE_READ    (0x0UL) /**< Read mode */
#define LL_EFUSE_MODE_PROGRAM (0x1UL) /**< Program (write) mode */
/** @} */

/** @defgroup LL_EFUSE_BANK eFuse Bank Selection */
/** @{ */
#define LL_EFUSE_BANK_0 (0x0UL)
#define LL_EFUSE_BANK_1 (0x1UL)
#define LL_EFUSE_BANK_2 (0x2UL)
/** @} */

#define LL_EFUSE_BANK_COUNT      (3UL)
#define LL_EFUSE_BANK_WORD_COUNT (8UL)

/**
 * @brief Enable the eFuse operation interrupt (CR.IE = 1).
 * @param[in] efuse eFuse controller instance pointer.
 */
static inline void ll_efuse_enable_interrupt(EFUSEC_TypeDef *efuse)
{
    SET_BIT(efuse->CR, EFUSEC_CR_IE);
}

/**
 * @brief Disable the eFuse operation interrupt (CR.IE = 0).
 * @param[in] efuse eFuse controller instance pointer.
 */
static inline void ll_efuse_disable_interrupt(EFUSEC_TypeDef *efuse)
{
    CLEAR_BIT(efuse->CR, EFUSEC_CR_IE);
}

/**
 * @brief Select the target bank (CR.BANKSEL).
 * @param[in] efuse eFuse controller instance pointer.
 * @param[in] bank  Bank index.
 */
static inline void ll_efuse_set_bank(EFUSEC_TypeDef *efuse, uint32_t bank)
{
    MODIFY_REG(efuse->CR, EFUSEC_CR_BANKSEL,
               MAKE_REG_VAL(bank, EFUSEC_CR_BANKSEL_Msk, EFUSEC_CR_BANKSEL_Pos));
}

/**
 * @brief Set the operation mode (CR.MODE).
 * @param[in] efuse eFuse controller instance pointer.
 * @param[in] mode  Mode value; see the eFuse chapter for the encoding.
 */
static inline void ll_efuse_set_mode(EFUSEC_TypeDef *efuse, uint32_t mode)
{
    MODIFY_REG(efuse->CR, EFUSEC_CR_MODE,
               MAKE_REG_VAL(mode, EFUSEC_CR_MODE_Msk, EFUSEC_CR_MODE_Pos));
}

/*==============================================================================
 * Basic Control
 *============================================================================*/

/**
 * @brief Trigger the configured eFuse read or program operation (CR.EN = 1).
 * @note CR.EN is a write-one-set, self-clearing command bit. Configure MODE,
 *       BANKSEL and the timing registers before setting it.
 * @param[in] efuse eFuse controller instance pointer.
 */
static inline void ll_efuse_start(EFUSEC_TypeDef *efuse)
{
    SET_BIT(efuse->CR, EFUSEC_CR_EN);
}

/*==============================================================================
 * Timing Configuration
 *============================================================================*/

/**
 * @brief Configure eFuse timing parameters (TCR.PGM / TCR.EXTEND).
 * @param[in] efuse  eFuse controller instance pointer.
 * @param[in] pgm    Program pulse width, 12 bits.
 * @param[in] extend Extended program pulse width, 4 bits.
 */
static inline void ll_efuse_set_timing(EFUSEC_TypeDef *efuse, uint32_t pgm, uint32_t extend)
{
    WRITE_REG(efuse->TCR,
              MAKE_REG_VAL(pgm, EFUSEC_TCR_PGM_Msk, EFUSEC_TCR_PGM_Pos) |
              MAKE_REG_VAL(extend, EFUSEC_TCR_EXTEND_Msk, EFUSEC_TCR_EXTEND_Pos));
}

/*==============================================================================
 * Status & Interrupt
 *============================================================================*/

/**
 * @brief Check the operation done flag (SR.DONE).
 * @param[in] efuse eFuse controller instance pointer.
 * @return 1 when the operation has finished, 0 otherwise.
 */
static inline uint32_t ll_efuse_is_done(EFUSEC_TypeDef *efuse)
{
    return READ_BIT(efuse->SR, EFUSEC_SR_DONE) ? 1UL : 0UL;
}

/**
 * @brief Clear the operation done flag (SR.DONE).
 * @note SR.DONE is cleared by writing one.
 * @param[in] efuse eFuse controller instance pointer.
 */
static inline void ll_efuse_clear_done(EFUSEC_TypeDef *efuse)
{
    WRITE_REG(efuse->SR, EFUSEC_SR_DONE);
}

/*==============================================================================
 * Program (Write) Data
 *============================================================================*/

/**
 * @brief Write one program-data word (PGM_DATA0..7).
 * @param[in] efuse eFuse controller instance pointer.
 * @param[in] idx   Word index, 0..7.
 * @param[in] val   32-bit value to program.
 */
static inline void ll_efuse_set_program_data(EFUSEC_TypeDef *efuse, uint32_t idx, uint32_t val)
{
    volatile uint32_t *pgm_regs = &efuse->PGM_DATA0;
    if (idx < 8U)
    {
        pgm_regs[idx] = val;
    }
}

/**
 * @brief Write all eight program-data words (PGM_DATA0..7).
 * @param[in] efuse eFuse controller instance pointer.
 * @param[in] data  Pointer to 8 words; NULL is ignored.
 */
static inline void ll_efuse_set_program_data_all(EFUSEC_TypeDef *efuse, const uint32_t *data)
{
    volatile uint32_t *pgm_regs = &efuse->PGM_DATA0;
    uint32_t idx;

    if (data == NULL)
    {
        return;
    }

    for (idx = 0U; idx < LL_EFUSE_BANK_WORD_COUNT; idx++)
    {
        pgm_regs[idx] = data[idx];
    }
}

/*==============================================================================
 * Read Bank Data
 *============================================================================*/

/**
 * @brief Read one 32-bit word from a bank
 * @param[in] efuse EFUSEC instance pointer.
 * @param[in] bank Bank index, use @ref LL_EFUSE_BANK_0 to @ref LL_EFUSE_BANK_2.
 * @param[in] idx Word index within the bank, in the range 0 to 7.
 * @return Bank word value, or 0 when @p bank or @p idx is invalid.
 * @note BANKx_DATAy registers hold the result of the last read operation; trigger a
 *       read with @ref LL_EFUSE_MODE_READ before reading.
 */
static inline uint32_t ll_efuse_read_word(EFUSEC_TypeDef *efuse, uint32_t bank, uint32_t idx)
{
    volatile uint32_t *data_reg;

    if ((bank >= LL_EFUSE_BANK_COUNT) || (idx >= LL_EFUSE_BANK_WORD_COUNT))
    {
        return 0UL;
    }

    data_reg =
        (volatile uint32_t *)((uintptr_t)efuse + offsetof(EFUSEC_TypeDef, BANK0_DATA0) +
                              ((bank * LL_EFUSE_BANK_WORD_COUNT + idx) * sizeof(uint32_t)));
    return READ_REG(*data_reg);
}

/**
 * @brief Read entire bank (8 words = 32 bytes) into buffer
 * @param[in] efuse EFUSEC instance pointer.
 * @param[in] bank Bank index, use @ref LL_EFUSE_BANK_0 to @ref LL_EFUSE_BANK_2.
 * @param[out] buf Output buffer with at least @ref LL_EFUSE_BANK_WORD_COUNT words.
 * @return 1 when the bank is read; 0 when @p bank is invalid or @p buf is NULL.
 * @note BANKx_DATAy registers hold the result of the last read operation; trigger a
 *       read with @ref LL_EFUSE_MODE_READ before reading.
 */
static inline uint32_t ll_efuse_read_bank(EFUSEC_TypeDef *efuse, uint32_t bank, uint32_t *buf)
{
    uint32_t idx;

    if ((bank >= LL_EFUSE_BANK_COUNT) || (buf == NULL))
    {
        return 0UL;
    }

    for (idx = 0U; idx < LL_EFUSE_BANK_WORD_COUNT; idx++)
    {
        buf[idx] = ll_efuse_read_word(efuse, bank, idx);
    }

    return 1UL;
}

/**
 * @brief Read one 32-bit word at an absolute register offset from the eFuse base.
 * @param[in] efuse  EFUSEC instance pointer.
 * @param[in] offset Absolute byte offset of the BANKx_DATAy register from the
 *                   eFuse controller base (e.g. from a DT bank-offsets array).
 * @return Register word value.
 * @note BANKx_DATAy registers hold the result of the last read operation; trigger a
 *       read with @ref LL_EFUSE_MODE_READ before reading.
 */
static inline uint32_t ll_efuse_read_word_at(EFUSEC_TypeDef *efuse, uint32_t offset)
{
    volatile uint32_t *data_reg = (volatile uint32_t *)((uintptr_t)efuse + offset);

    return READ_REG(*data_reg);
}

#ifdef __cplusplus
}
#endif

#endif /* __LL_EFUSE_H */
