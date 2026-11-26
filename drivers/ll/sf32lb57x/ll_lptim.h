/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef __LL_LPTIM_H
#define __LL_LPTIM_H

#include <stdint.h>
#include "register.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @file ll_lptim.h
 * @brief Header-only low-level Low-Power Timer (LPTIM) APIs for SF32LB57x.
 *
 *        LPTIM can operate in low-power modes. Supports compare match and auto-reload.
 */

/*==============================================================================
 * Clock Source (CFGR)
 *============================================================================*/

/** @defgroup LL_LPTIM_CLK_SRC Clock Source */
/** @{ */
#define LL_LPTIM_CLK_SRC_LPCLK  (0x0UL)
#define LL_LPTIM_CLK_SRC_PCLK2  (0x1UL)
#define LL_LPTIM_CLK_SRC_INPUT  (0x2UL)
#define LL_LPTIM_CLK_SRC_LPCOMP (0x3UL)
/** @} */

/*==============================================================================
 * Status Flags (ISR / ICR)
 *============================================================================*/

/**
 * @brief Read the compare-match wakeup flag (ISR.OCWKUP).
 * @param[in] tim LPTIM instance pointer.
 * @return 1 when the flag is set, 0 otherwise.
 */
static inline uint32_t ll_lptim_get_compare_wakeup_flag(LPTIM_TypeDef *tim)
{
    return READ_BIT(tim->ISR, LPTIM_ISR_OCWKUP) ? 1UL : 0UL;
}

/**
 * @brief Read the auto-reload wakeup flag (ISR.OFWKUP).
 * @param[in] tim LPTIM instance pointer.
 * @return 1 when the flag is set, 0 otherwise.
 */
static inline uint32_t ll_lptim_get_auto_reload_wakeup_flag(LPTIM_TypeDef *tim)
{
    return READ_BIT(tim->ISR, LPTIM_ISR_OFWKUP) ? 1UL : 0UL;
}

/**
 * @brief Read the update wakeup flag (ISR.UEWKUP).
 * @param[in] tim LPTIM instance pointer.
 * @return 1 when the flag is set, 0 otherwise.
 */
static inline uint32_t ll_lptim_get_update_wakeup_flag(LPTIM_TypeDef *tim)
{
    return READ_BIT(tim->ISR, LPTIM_ISR_UEWKUP) ? 1UL : 0UL;
}

/**
 * @brief Read the external trigger flag (ISR.ET).
 * @param[in] tim LPTIM instance pointer.
 * @return 1 when the flag is set, 0 otherwise.
 */
static inline uint32_t ll_lptim_get_trigger_flag(LPTIM_TypeDef *tim)
{
    return READ_BIT(tim->ISR, LPTIM_ISR_ET) ? 1UL : 0UL;
}

/**
 * @brief Read the compare-match flag (ISR.OC).
 * @param[in] tim LPTIM instance pointer.
 * @return 1 when the flag is set, 0 otherwise.
 */
static inline uint32_t ll_lptim_get_compare_flag(LPTIM_TypeDef *tim)
{
    return READ_BIT(tim->ISR, LPTIM_ISR_OC) ? 1UL : 0UL;
}

/**
 * @brief Read the auto-reload (overflow) flag (ISR.OF).
 * @param[in] tim LPTIM instance pointer.
 * @return 1 when the flag is set, 0 otherwise.
 */
static inline uint32_t ll_lptim_get_auto_reload_flag(LPTIM_TypeDef *tim)
{
    return READ_BIT(tim->ISR, LPTIM_ISR_OF) ? 1UL : 0UL;
}

/**
 * @brief Read the update flag (ISR.UE).
 * @param[in] tim LPTIM instance pointer.
 * @return 1 when the flag is set, 0 otherwise.
 */
static inline uint32_t ll_lptim_get_update_flag(LPTIM_TypeDef *tim)
{
    return READ_BIT(tim->ISR, LPTIM_ISR_UE) ? 1UL : 0UL;
}

/**
 * @brief Clear all wakeup flags at once (ICR.WKUPCLR = 1).
 * @note Wakeup flags must first be disabled in IER before clearing.
 * @param[in] tim LPTIM instance pointer.
 */
static inline void ll_lptim_clear_wakeup_flags(LPTIM_TypeDef *tim)
{
    WRITE_REG(tim->ICR, LPTIM_ICR_WKUPCLR);
}

/**
 * @brief Clear the external trigger flag (ICR.ETCLR = 1).
 * @param[in] tim LPTIM instance pointer.
 */
static inline void ll_lptim_clear_trigger_flag(LPTIM_TypeDef *tim)
{
    WRITE_REG(tim->ICR, LPTIM_ICR_ETCLR);
}

/**
 * @brief Clear the compare-match flag (ICR.OCCLR = 1).
 * @param[in] tim LPTIM instance pointer.
 */
static inline void ll_lptim_clear_compare_flag(LPTIM_TypeDef *tim)
{
    WRITE_REG(tim->ICR, LPTIM_ICR_OCCLR);
}

/**
 * @brief Clear the auto-reload flag (ICR.OFCLR = 1).
 * @param[in] tim LPTIM instance pointer.
 */
static inline void ll_lptim_clear_auto_reload_flag(LPTIM_TypeDef *tim)
{
    WRITE_REG(tim->ICR, LPTIM_ICR_OFCLR);
}

/**
 * @brief Clear the update flag (ICR.UECLR = 1).
 * @param[in] tim LPTIM instance pointer.
 */
static inline void ll_lptim_clear_update_flag(LPTIM_TypeDef *tim)
{
    WRITE_REG(tim->ICR, LPTIM_ICR_UECLR);
}

/**
 * @brief Enable the compare-match wakeup (IER.OCWE = 1).
 * @param[in] tim LPTIM instance pointer.
 */
static inline void ll_lptim_enable_compare_wakeup(LPTIM_TypeDef *tim)
{
    SET_BIT(tim->IER, LPTIM_IER_OCWE);
}

/**
 * @brief Disable the compare-match wakeup (IER.OCWE = 0).
 * @param[in] tim LPTIM instance pointer.
 */
static inline void ll_lptim_disable_compare_wakeup(LPTIM_TypeDef *tim)
{
    CLEAR_BIT(tim->IER, LPTIM_IER_OCWE);
}

/**
 * @brief Enable the auto-reload wakeup (IER.OFWE = 1).
 * @param[in] tim LPTIM instance pointer.
 */
static inline void ll_lptim_enable_auto_reload_wakeup(LPTIM_TypeDef *tim)
{
    SET_BIT(tim->IER, LPTIM_IER_OFWE);
}

/**
 * @brief Disable the auto-reload wakeup (IER.OFWE = 0).
 * @param[in] tim LPTIM instance pointer.
 */
static inline void ll_lptim_disable_auto_reload_wakeup(LPTIM_TypeDef *tim)
{
    CLEAR_BIT(tim->IER, LPTIM_IER_OFWE);
}

/**
 * @brief Enable the update wakeup (IER.UEWE = 1).
 * @param[in] tim LPTIM instance pointer.
 */
static inline void ll_lptim_enable_update_wakeup(LPTIM_TypeDef *tim)
{
    SET_BIT(tim->IER, LPTIM_IER_UEWE);
}

/**
 * @brief Disable the update wakeup (IER.UEWE = 0).
 * @param[in] tim LPTIM instance pointer.
 */
static inline void ll_lptim_disable_update_wakeup(LPTIM_TypeDef *tim)
{
    CLEAR_BIT(tim->IER, LPTIM_IER_UEWE);
}

/**
 * @brief Enable the external trigger interrupt (IER.ETIE = 1).
 * @param[in] tim LPTIM instance pointer.
 */
static inline void ll_lptim_enable_trigger_interrupt(LPTIM_TypeDef *tim)
{
    SET_BIT(tim->IER, LPTIM_IER_ETIE);
}

/**
 * @brief Disable the external trigger interrupt (IER.ETIE = 0).
 * @param[in] tim LPTIM instance pointer.
 */
static inline void ll_lptim_disable_trigger_interrupt(LPTIM_TypeDef *tim)
{
    CLEAR_BIT(tim->IER, LPTIM_IER_ETIE);
}

/*==============================================================================
 * Interrupt
 *============================================================================*/

/**
 * @brief Enable the compare-match interrupt (IER.OCIE = 1).
 * @param[in] tim LPTIM instance pointer.
 */
static inline void ll_lptim_enable_compare_interrupt(LPTIM_TypeDef *tim)
{
    SET_BIT(tim->IER, LPTIM_IER_OCIE);
}

/**
 * @brief Disable the compare-match interrupt (IER.OCIE = 0).
 * @param[in] tim LPTIM instance pointer.
 */
static inline void ll_lptim_disable_compare_interrupt(LPTIM_TypeDef *tim)
{
    CLEAR_BIT(tim->IER, LPTIM_IER_OCIE);
}

/**
 * @brief Enable the auto-reload interrupt (IER.OFIE = 1).
 * @param[in] tim LPTIM instance pointer.
 */
static inline void ll_lptim_enable_auto_reload_interrupt(LPTIM_TypeDef *tim)
{
    SET_BIT(tim->IER, LPTIM_IER_OFIE);
}

/**
 * @brief Disable the auto-reload interrupt (IER.OFIE = 0).
 * @param[in] tim LPTIM instance pointer.
 */
static inline void ll_lptim_disable_auto_reload_interrupt(LPTIM_TypeDef *tim)
{
    CLEAR_BIT(tim->IER, LPTIM_IER_OFIE);
}

/**
 * @brief Enable the update interrupt (IER.UEIE = 1).
 * @param[in] tim LPTIM instance pointer.
 */
static inline void ll_lptim_enable_update_interrupt(LPTIM_TypeDef *tim)
{
    SET_BIT(tim->IER, LPTIM_IER_UEIE);
}

/**
 * @brief Disable the update interrupt (IER.UEIE = 0).
 * @param[in] tim LPTIM instance pointer.
 */
static inline void ll_lptim_disable_update_interrupt(LPTIM_TypeDef *tim)
{
    CLEAR_BIT(tim->IER, LPTIM_IER_UEIE);
}

/**
 * @brief Select the LPTIM counter clock mode (CFGR.COUNTMODE).
 * @param[in] tim  LPTIM instance pointer.
 * @param[in] mode Non-zero to count external input clock edges.
 */
static inline void ll_lptim_set_count_mode(LPTIM_TypeDef *tim, uint32_t mode)
{
    MODIFY_REG(tim->CFGR, LPTIM_CFGR_COUNTMODE,
               mode ? LPTIM_CFGR_COUNTMODE : 0UL);
}

/**
 * @brief Set the output compare waveform polarity (CFGR.WAVPOL).
 * @param[in] tim      LPTIM instance pointer.
 * @param[in] polarity Non-zero to invert the compare waveform.
 */
static inline void ll_lptim_set_wave_polarity(LPTIM_TypeDef *tim, uint32_t polarity)
{
    MODIFY_REG(tim->CFGR, LPTIM_CFGR_WAVPOL,
               polarity ? LPTIM_CFGR_WAVPOL : 0UL);
}

/**
 * @brief Enable or disable set-once waveform mode (CFGR.WAVE).
 * @param[in] tim LPTIM instance pointer.
 * @param[in] en  Non-zero to enable set-once mode.
 */
static inline void ll_lptim_set_waveform(LPTIM_TypeDef *tim, uint32_t en)
{
    MODIFY_REG(tim->CFGR, LPTIM_CFGR_WAVE,
               en ? LPTIM_CFGR_WAVE : 0UL);
}

/**
 * @brief Enable timeout mode, where a compare match resets the counter (CFGR.TIMOUT
 *        = 1).
 * @param[in] tim LPTIM instance pointer.
 */
static inline void ll_lptim_enable_timeout(LPTIM_TypeDef *tim)
{
    SET_BIT(tim->CFGR, LPTIM_CFGR_TIMOUT);
}

/**
 * @brief Disable timeout mode (CFGR.TIMOUT = 0).
 * @param[in] tim LPTIM instance pointer.
 */
static inline void ll_lptim_disable_timeout(LPTIM_TypeDef *tim)
{
    CLEAR_BIT(tim->CFGR, LPTIM_CFGR_TIMOUT);
}

/**
 * @brief Set the external trigger active edge (CFGR.TRIGEN).
 * @param[in] tim       LPTIM instance pointer.
 * @param[in] trigger_en Trigger edge selection, 0..3.
 */
static inline void ll_lptim_set_trigger_edge(LPTIM_TypeDef *tim, uint32_t trigger_en)
{
    MODIFY_REG(tim->CFGR, LPTIM_CFGR_TRIGEN,
               MAKE_REG_VAL(trigger_en, LPTIM_CFGR_TRIGEN_Msk, LPTIM_CFGR_TRIGEN_Pos));
}

/**
 * @brief Set the external trigger source (CFGR.TRIGSEL).
 * @param[in] tim    LPTIM instance pointer.
 * @param[in] source Trigger source selection, 0..7.
 */
static inline void ll_lptim_set_trigger_source(LPTIM_TypeDef *tim, uint32_t source)
{
    MODIFY_REG(tim->CFGR, LPTIM_CFGR_TRIGSEL,
               MAKE_REG_VAL(source, LPTIM_CFGR_TRIGSEL_Msk, LPTIM_CFGR_TRIGSEL_Pos));
}

/**
 * @brief Set the clock prescaler divider 2^div (CFGR.PRESC).
 * @param[in] tim LPTIM instance pointer.
 * @param[in] div Division exponent, 0..7 (divider 1 to 128).
 */
static inline void ll_lptim_set_prescaler(LPTIM_TypeDef *tim, uint32_t div)
{
    MODIFY_REG(tim->CFGR, LPTIM_CFGR_PRESC,
               MAKE_REG_VAL(div, LPTIM_CFGR_PRESC_Msk, LPTIM_CFGR_PRESC_Pos));
}

/*==============================================================================
 * Clock & Mode Configuration
 *============================================================================*/

/**
 * @brief Select the counter clock source (CFGR.CKSEL/INTCKSEL/EXTCKSEL).
 * @param[in] tim LPTIM instance pointer.
 * @param[in] src One of @ref LL_LPTIM_CLK_SRC.
 */
static inline void ll_lptim_set_clock_source(LPTIM_TypeDef *tim, uint32_t src)
{
    switch (src)
    {
    case LL_LPTIM_CLK_SRC_PCLK2:
        MODIFY_REG(tim->CFGR, LPTIM_CFGR_CKSEL | LPTIM_CFGR_INTCKSEL | LPTIM_CFGR_EXTCKSEL,
                   LPTIM_CFGR_INTCKSEL);
        break;
    case LL_LPTIM_CLK_SRC_INPUT:
        MODIFY_REG(tim->CFGR, LPTIM_CFGR_CKSEL | LPTIM_CFGR_INTCKSEL | LPTIM_CFGR_EXTCKSEL,
                   LPTIM_CFGR_CKSEL);
        break;
    case LL_LPTIM_CLK_SRC_LPCOMP:
        MODIFY_REG(tim->CFGR, LPTIM_CFGR_CKSEL | LPTIM_CFGR_INTCKSEL | LPTIM_CFGR_EXTCKSEL,
                   LPTIM_CFGR_CKSEL | LPTIM_CFGR_EXTCKSEL);
        break;
    default:
        MODIFY_REG(tim->CFGR, LPTIM_CFGR_CKSEL | LPTIM_CFGR_INTCKSEL | LPTIM_CFGR_EXTCKSEL,
                   0UL);
        break;
    }
}

/**
 * @brief Set the external trigger digital filter (CFGR.TRGFLT).
 * @param[in] tim    LPTIM instance pointer.
 * @param[in] filter Filter setting, 0..3.
 */
static inline void ll_lptim_set_trigger_filter(LPTIM_TypeDef *tim, uint32_t filter)
{
    MODIFY_REG(tim->CFGR, LPTIM_CFGR_TRGFLT,
               MAKE_REG_VAL(filter, LPTIM_CFGR_TRGFLT_Msk, LPTIM_CFGR_TRGFLT_Pos));
}

/**
 * @brief Set the external clock digital filter (CFGR.CKFLT).
 * @param[in] tim    LPTIM instance pointer.
 * @param[in] filter Filter setting, 0..3.
 */
static inline void ll_lptim_set_clock_filter(LPTIM_TypeDef *tim, uint32_t filter)
{
    MODIFY_REG(tim->CFGR, LPTIM_CFGR_CKFLT,
               MAKE_REG_VAL(filter, LPTIM_CFGR_CKFLT_Msk, LPTIM_CFGR_CKFLT_Pos));
}

/**
 * @brief Set the external clock active edge (CFGR.CKPOL).
 * @param[in] tim       LPTIM instance pointer.
 * @param[in] polarity  Clock polarity selection, 0..2.
 */
static inline void ll_lptim_set_clock_polarity(LPTIM_TypeDef *tim, uint32_t polarity)
{
    MODIFY_REG(tim->CFGR, LPTIM_CFGR_CKPOL,
               MAKE_REG_VAL(polarity, LPTIM_CFGR_CKPOL_Msk, LPTIM_CFGR_CKPOL_Pos));
}

/**
 * @brief Reset the counter through CR.COUNTRST.
 * @note COUNTRST is set by software and cleared by hardware. It must not be set
 *       again before hardware has cleared it, so it is only set when the bit is
 *       already cleared.
 * @param[in] tim LPTIM instance pointer.
 */
static inline void ll_lptim_reset_counter(LPTIM_TypeDef *tim)
{
    if (!READ_BIT(tim->CR, LPTIM_CR_COUNTRST))
    {
        SET_BIT(tim->CR, LPTIM_CR_COUNTRST);
    }
}

/**
 * @brief Start the counter in continuous mode (CR.CNTSTRT = 1).
 * @note CR.ENABLE must be set first.
 * @param[in] tim LPTIM instance pointer.
 */
static inline void ll_lptim_start_continuous(LPTIM_TypeDef *tim)
{
    SET_BIT(tim->CR, LPTIM_CR_CNTSTRT);
}

/**
 * @brief Start the counter in single-shot mode (CR.SNGSTRT = 1).
 * @note CR.ENABLE must be set first. In single-shot mode the counter stops at the
 *       next update event; the repetition counter selects the pulse count.
 * @param[in] tim LPTIM instance pointer.
 */
static inline void ll_lptim_start_single(LPTIM_TypeDef *tim)
{
    SET_BIT(tim->CR, LPTIM_CR_SNGSTRT);
}

/*==============================================================================
 * Basic Control
 *============================================================================*/

/**
 * @brief Enable the LPTIM kernel clock domain (CR.ENABLE = 1).
 * @note The counter only starts after @ref ll_lptim_start_continuous or @ref
 *       ll_lptim_start_single is called.
 * @param[in] tim LPTIM instance pointer.
 */
static inline void ll_lptim_enable(LPTIM_TypeDef *tim)
{
    SET_BIT(tim->CR, LPTIM_CR_ENABLE);
}

/**
 * @brief Disable the LPTIM kernel clock domain (CR.ENABLE = 0).
 * @param[in] tim LPTIM instance pointer.
 */
static inline void ll_lptim_disable(LPTIM_TypeDef *tim)
{
    CLEAR_BIT(tim->CR, LPTIM_CR_ENABLE);
}

/**
 * @brief Check whether the LPTIM kernel clock domain is enabled (CR.ENABLE).
 * @param[in] tim LPTIM instance pointer.
 * @return 1 when enabled, 0 otherwise.
 */
static inline uint32_t ll_lptim_is_enabled(LPTIM_TypeDef *tim)
{
    return READ_BIT(tim->CR, LPTIM_CR_ENABLE) ? 1UL : 0UL;
}

/*==============================================================================
 * Compare & Auto-Reload
 *============================================================================*/

/**
 * @brief Write the compare value (CMP.CMP).
 * @param[in] tim LPTIM instance pointer.
 * @param[in] cmp Compare value, 16 bits.
 */
static inline void ll_lptim_set_compare(LPTIM_TypeDef *tim, uint32_t cmp)
{
    MODIFY_REG(tim->CMP, LPTIM_CMP_CMP,
               MAKE_REG_VAL(cmp, LPTIM_CMP_CMP_Msk, LPTIM_CMP_CMP_Pos));
}

/**
 * @brief Read the compare value (CMP.CMP).
 * @param[in] tim LPTIM instance pointer.
 * @return Current compare value.
 */
static inline uint32_t ll_lptim_get_compare(LPTIM_TypeDef *tim)
{
    return GET_REG_VAL2(tim->CMP, LPTIM_CMP_CMP);
}

/**
 * @brief Write the auto-reload value (ARR.ARR).
 * @note ARR must be strictly greater than CMP[15:0].
 * @param[in] tim LPTIM instance pointer.
 * @param[in] arr Auto-reload value, 16 bits.
 */
static inline void ll_lptim_set_auto_reload(LPTIM_TypeDef *tim, uint32_t arr)
{
    MODIFY_REG(tim->ARR, LPTIM_ARR_ARR,
               MAKE_REG_VAL(arr, LPTIM_ARR_ARR_Msk, LPTIM_ARR_ARR_Pos));
}

/**
 * @brief Read the auto-reload value (ARR.ARR).
 * @param[in] tim LPTIM instance pointer.
 * @return Current auto-reload value.
 */
static inline uint32_t ll_lptim_get_auto_reload(LPTIM_TypeDef *tim)
{
    return GET_REG_VAL2(tim->ARR, LPTIM_ARR_ARR);
}

/*==============================================================================
 * Counter
 *============================================================================*/

/**
 * @brief Read the current counter value (CNT.CNT).
 * @note With an asynchronous clock, read twice until the values match.
 * @param[in] tim LPTIM instance pointer.
 * @return Current counter value.
 */
static inline uint32_t ll_lptim_get_counter(LPTIM_TypeDef *tim)
{
    return GET_REG_VAL2(tim->CNT, LPTIM_CNT_CNT);
}

/*==============================================================================
 * Repetition (RCR)
 *============================================================================*/

/**
 * @brief Write the repetition counter (RCR.REP).
 * @param[in] tim LPTIM instance pointer.
 * @param[in] rep Repetition value; an update event is generated when it reaches zero.
 */
static inline void ll_lptim_set_repetition(LPTIM_TypeDef *tim, uint8_t rep)
{
    MODIFY_REG(tim->RCR, LPTIM_RCR_REP, rep);
}

/**
 * @brief Read the remaining repetition count (RCR.REP).
 * @note With an asynchronous clock, read twice until the values match.
 * @param[in] tim LPTIM instance pointer.
 * @return Remaining repetition count.
 */
static inline uint32_t ll_lptim_get_repetition(LPTIM_TypeDef *tim)
{
    return GET_REG_VAL2(tim->RCR, LPTIM_RCR_REP);
}

#ifdef __cplusplus
}
#endif

#endif /* __LL_LPTIM_H */
