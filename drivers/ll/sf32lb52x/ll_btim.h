/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef __LL_BTIM_H
#define __LL_BTIM_H

#include <stdint.h>
#include "register.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @file ll_btim.h
 * @brief Header-only low-level Basic Timer (BTIM) APIs for SF32LB52x.
 *
 *        BTIM is a simple timer with basic counting and auto-reload, no I/O channels.
 */

/** @defgroup LL_BTIM_MASTER_MODE Master Mode Selection */
/** @{ */
#define LL_BTIM_MASTER_MODE_RESET  (0x0UL)
#define LL_BTIM_MASTER_MODE_ENABLE (0x1UL)
#define LL_BTIM_MASTER_MODE_UPDATE (0x2UL)
#define LL_BTIM_MASTER_MODE_GATING (0x3UL)
/** @} */

/** @defgroup LL_BTIM_SLAVE_MODE Slave Mode Selection */
/** @{ */
#define LL_BTIM_SLAVE_MODE_DISABLED (0x0UL)
#define LL_BTIM_SLAVE_MODE_RESET    (0x1UL)
#define LL_BTIM_SLAVE_MODE_TRIGGER  (0x2UL)
#define LL_BTIM_SLAVE_MODE_COMBINED (0x3UL)
#define LL_BTIM_SLAVE_MODE_EXT_CLK  (0x4UL)
/** @} */

/** @defgroup LL_BTIM_TRIGGER_SOURCE Trigger Source Selection */
/** @{ */
#define LL_BTIM_TRIGGER_SOURCE_ITR0 (0x0UL)
#define LL_BTIM_TRIGGER_SOURCE_ITR1 (0x1UL)
#define LL_BTIM_TRIGGER_SOURCE_ITR2 (0x2UL)
#define LL_BTIM_TRIGGER_SOURCE_ITR3 (0x3UL)
/** @} */

/** @defgroup LL_BTIM_GATING_POLARITY Gating Trigger Polarity */
/** @{ */
#define LL_BTIM_GATING_POLARITY_HIGH (0x0UL)
#define LL_BTIM_GATING_POLARITY_LOW  (0x1UL)
/** @} */

/*==============================================================================
 * Counter Control (CR1)
 *============================================================================*/

/**
 * @brief Enable the ARR preload register (CR1.ARPE).
 * @note With ARPE set, a new ARR value takes effect at the next update event.
 * @param[in] tim BTIM instance pointer.
 */
static inline void ll_btim_enable_auto_reload_preload(BTIM_TypeDef *tim)
{
    SET_BIT(tim->CR1, BTIM_CR1_ARPE);
}

/**
 * @brief Disable the ARR preload register (CR1.ARPE = 0).
 * @param[in] tim BTIM instance pointer.
 */
static inline void ll_btim_disable_auto_reload_preload(BTIM_TypeDef *tim)
{
    CLEAR_BIT(tim->CR1, BTIM_CR1_ARPE);
}

/**
 * @brief Enable one-pulse mode (CR1.OPM).
 * @note The counter stops at the next update event and CEN is cleared by hardware.
 * @param[in] tim BTIM instance pointer.
 */
static inline void ll_btim_enable_one_pulse(BTIM_TypeDef *tim)
{
    SET_BIT(tim->CR1, BTIM_CR1_OPM);
}

/**
 * @brief Disable one-pulse mode (CR1.OPM = 0).
 * @param[in] tim BTIM instance pointer.
 */
static inline void ll_btim_disable_one_pulse(BTIM_TypeDef *tim)
{
    CLEAR_BIT(tim->CR1, BTIM_CR1_OPM);
}

/**
 * @brief Restrict update interrupt and DMA requests to counter overflow (CR1.URS).
 * @note Software UG and slave reset can still load buffered registers without
 *       setting UIF or generating an update request.
 * @param[in] tim BTIM instance pointer.
 */
static inline void ll_btim_set_update_request_overflow_only(BTIM_TypeDef *tim)
{
    SET_BIT(tim->CR1, BTIM_CR1_URS);
}

/**
 * @brief Generate update requests on any update source (CR1.URS = 0).
 * @param[in] tim BTIM instance pointer.
 */
static inline void ll_btim_set_update_request_any_event(BTIM_TypeDef *tim)
{
    CLEAR_BIT(tim->CR1, BTIM_CR1_URS);
}

/**
 * @brief Disable update event generation (CR1.UDIS = 1).
 * @note UG and slave reset still reinitialize the counter and prescaler, but
 *       buffered registers are not loaded and no update notification is sent.
 * @param[in] tim BTIM instance pointer.
 */
static inline void ll_btim_disable_update_event(BTIM_TypeDef *tim)
{
    SET_BIT(tim->CR1, BTIM_CR1_UDIS);
}

/**
 * @brief Allow update event generation (CR1.UDIS = 0).
 * @param[in] tim BTIM instance pointer.
 */
static inline void ll_btim_enable_update_event(BTIM_TypeDef *tim)
{
    CLEAR_BIT(tim->CR1, BTIM_CR1_UDIS);
}

/*==============================================================================
 * Basic Control
 *============================================================================*/

/**
 * @brief Start the counter (CR1.CEN = 1).
 * @param[in] tim BTIM instance pointer.
 */
static inline void ll_btim_enable(BTIM_TypeDef *tim)
{
    SET_BIT(tim->CR1, BTIM_CR1_CEN);
}

/**
 * @brief Stop the counter (CR1.CEN = 0).
 * @param[in] tim BTIM instance pointer.
 */
static inline void ll_btim_disable(BTIM_TypeDef *tim)
{
    CLEAR_BIT(tim->CR1, BTIM_CR1_CEN);
}

/**
 * @brief Check whether the counter is running (CR1.CEN).
 * @param[in] tim BTIM instance pointer.
 * @return 1 when the counter is enabled, 0 otherwise.
 */
static inline uint32_t ll_btim_is_enabled(BTIM_TypeDef *tim)
{
    return READ_BIT(tim->CR1, BTIM_CR1_CEN) ? 1UL : 0UL;
}

/*==============================================================================
 * Master / Slave and Gating Control
 *============================================================================*/

/**
 * @brief Select the TRGO master mode output (CR2.MMS).
 * @param[in] tim  BTIM instance pointer.
 * @param[in] mode Master mode selection value written to CR2.MMS.
 */
static inline void ll_btim_set_master_mode(BTIM_TypeDef *tim, uint32_t mode)
{
    MODIFY_REG(tim->CR2, BTIM_CR2_MMS, MAKE_REG_VAL(mode, BTIM_CR2_MMS, BTIM_CR2_MMS_Pos));
}

/**
 * @brief Enable gated mode (SMCR.GM = 1).
 * @note The counter must also be enabled through CR1.CEN.
 * @param[in] tim BTIM instance pointer.
 */
static inline void ll_btim_enable_gated_mode(BTIM_TypeDef *tim)
{
    SET_BIT(tim->SMCR, BTIM_SMCR_GM);
}

/**
 * @brief Disable gated mode (SMCR.GM = 0).
 * @param[in] tim BTIM instance pointer.
 */
static inline void ll_btim_disable_gated_mode(BTIM_TypeDef *tim)
{
    CLEAR_BIT(tim->SMCR, BTIM_SMCR_GM);
}

/**
 * @brief Set the gating trigger polarity (SMCR.GTP).
 * @param[in] tim      BTIM instance pointer.
 * @param[in] polarity One of @ref LL_BTIM_GATING_POLARITY.
 */
static inline void ll_btim_set_gating_trigger_polarity(BTIM_TypeDef *tim, uint32_t polarity)
{
    MODIFY_REG(tim->SMCR, BTIM_SMCR_GTP, MAKE_REG_VAL(polarity, BTIM_SMCR_GTP, BTIM_SMCR_GTP_Pos));
}

/**
 * @brief Select the gating trigger input (SMCR.GTS).
 * @param[in] tim    BTIM instance pointer.
 * @param[in] source Gating trigger selection value written to SMCR.GTS.
 */
static inline void ll_btim_set_gating_trigger_source(BTIM_TypeDef *tim, uint32_t source)
{
    MODIFY_REG(tim->SMCR, BTIM_SMCR_GTS, MAKE_REG_VAL(source, BTIM_SMCR_GTS, BTIM_SMCR_GTS_Pos));
}

/**
 * @brief Select the slave mode controller behaviour (SMCR.SMS).
 * @param[in] tim  BTIM instance pointer.
 * @param[in] mode Slave mode selection value written to SMCR.SMS.
 */
static inline void ll_btim_set_slave_mode(BTIM_TypeDef *tim, uint32_t mode)
{
    MODIFY_REG(tim->SMCR, BTIM_SMCR_SMS, MAKE_REG_VAL(mode, BTIM_SMCR_SMS, BTIM_SMCR_SMS_Pos));
}

/**
 * @brief Enable master/slave mode (SMCR.MSM = 1).
 * @note Delays the slave trigger action until the master trigger is received.
 * @param[in] tim BTIM instance pointer.
 */
static inline void ll_btim_enable_master_slave_mode(BTIM_TypeDef *tim)
{
    SET_BIT(tim->SMCR, BTIM_SMCR_MSM);
}

/**
 * @brief Disable master/slave mode (SMCR.MSM = 0).
 * @param[in] tim BTIM instance pointer.
 */
static inline void ll_btim_disable_master_slave_mode(BTIM_TypeDef *tim)
{
    CLEAR_BIT(tim->SMCR, BTIM_SMCR_MSM);
}

/**
 * @brief Select the trigger input used by the slave mode controller (SMCR.TS).
 * @param[in] tim    BTIM instance pointer.
 * @param[in] source One of @ref LL_BTIM_TRIGGER_SOURCE.
 */
static inline void ll_btim_set_trigger_source(BTIM_TypeDef *tim, uint32_t source)
{
    MODIFY_REG(tim->SMCR, BTIM_SMCR_TS, MAKE_REG_VAL(source, BTIM_SMCR_TS, BTIM_SMCR_TS_Pos));
}

/**
 * @brief Enable the update-event DMA request (DIER.UDE).
 * @param[in] tim BTIM instance pointer.
 */
static inline void ll_btim_enable_update_dma(BTIM_TypeDef *tim)
{
    SET_BIT(tim->DIER, BTIM_DIER_UDE);
}

/**
 * @brief Disable the update-event DMA request (DIER.UDE = 0).
 * @param[in] tim BTIM instance pointer.
 */
static inline void ll_btim_disable_update_dma(BTIM_TypeDef *tim)
{
    CLEAR_BIT(tim->DIER, BTIM_DIER_UDE);
}

/**
 * @brief Enable the update interrupt (DIER.UIE).
 * @param[in] tim BTIM instance pointer.
 */
static inline void ll_btim_enable_update_interrupt(BTIM_TypeDef *tim)
{
    SET_BIT(tim->DIER, BTIM_DIER_UIE);
}

/**
 * @brief Disable the update interrupt (DIER.UIE = 0).
 * @param[in] tim BTIM instance pointer.
 */
static inline void ll_btim_disable_update_interrupt(BTIM_TypeDef *tim)
{
    CLEAR_BIT(tim->DIER, BTIM_DIER_UIE);
}

/**
 * @brief Clear the update flag by writing 0 to the whole status register (SR).
 * @note SR flags are rc_w0 and this function writes 0 to every bit, so any other
 *       pending flag in SR is cleared as well.
 * @param[in] tim BTIM instance pointer.
 */
static inline void ll_btim_clear_update_flag(BTIM_TypeDef *tim)
{
    WRITE_REG(tim->SR, 0U);
}

/**
 * @brief Read the update interrupt flag (SR.UIF).
 * @param[in] tim BTIM instance pointer.
 * @return 1 when the flag is set, 0 otherwise.
 */
static inline uint32_t ll_btim_get_update_flag(BTIM_TypeDef *tim)
{
    return READ_BIT(tim->SR, BTIM_SR_UIF) ? 1UL : 0UL;
}

/**
 * @brief Generate an update event by software (EGR.UG = 1).
 * @note Reinitializes the counter and prescaler and reloads the buffered registers.
 * @param[in] tim BTIM instance pointer.
 */
static inline void ll_btim_generate_update(BTIM_TypeDef *tim)
{
    WRITE_REG(tim->EGR, BTIM_EGR_UG);
}

/**
 * @brief Write the counter value (CNT).
 * @param[in] tim BTIM instance pointer.
 * @param[in] cnt Counter value.
 */
static inline void ll_btim_set_counter(BTIM_TypeDef *tim, uint32_t cnt)
{
    WRITE_REG(tim->CNT, cnt);
}

/**
 * @brief Read the counter value (CNT).
 * @param[in] tim BTIM instance pointer.
 * @return Current counter value.
 */
static inline uint32_t ll_btim_get_counter(BTIM_TypeDef *tim)
{
    return READ_REG(tim->CNT);
}

/**
 * @brief Write the prescaler (PSC).
 * @note The new value is buffered and only takes effect at the next update event.
 * @param[in] tim BTIM instance pointer.
 * @param[in] psc Prescaler value; f_cnt = f_clk / (psc + 1).
 */
static inline void ll_btim_set_prescaler(BTIM_TypeDef *tim, uint16_t psc)
{
    WRITE_REG(tim->PSC, psc);
}

/**
 * @brief Read the prescaler (PSC).
 * @param[in] tim BTIM instance pointer.
 * @return Current prescaler value (counter clock is f_clk / (psc + 1)).
 */
static inline uint16_t ll_btim_get_prescaler(BTIM_TypeDef *tim)
{
    return (uint16_t)READ_REG(tim->PSC);
}

/**
 * @brief Write the auto-reload value (ARR).
 * @param[in] tim BTIM instance pointer.
 * @param[in] arr Auto-reload value; the counter period is arr + 1 clocks.
 */
static inline void ll_btim_set_auto_reload(BTIM_TypeDef *tim, uint32_t arr)
{
    WRITE_REG(tim->ARR, arr);
}

/**
 * @brief Read the auto-reload value (ARR).
 * @param[in] tim BTIM instance pointer.
 * @return Current auto-reload value.
 */
static inline uint32_t ll_btim_get_auto_reload(BTIM_TypeDef *tim)
{
    return READ_REG(tim->ARR);
}

/**
 * @brief Calculate update frequency.
 * @param[in] clk_freq Timer input clock frequency in Hz.
 * @param[in] psc Prescaler value in the range 0 to 65535.
 * @param[in] arr Auto-reload value in the range 1 to 4294967295.
 * @return Update frequency in Hz, or 0 when ARR is zero.
 */
static inline uint32_t ll_btim_calc_update_freq(uint32_t clk_freq, uint16_t psc, uint32_t arr)
{
    if (arr == 0U)
    {
        return 0U;
    }

    return (uint32_t)(clk_freq / (((uint64_t)psc + 1U) * ((uint64_t)arr + 1U)));
}

#ifdef __cplusplus
}
#endif

#endif /* __LL_BTIM_H */
