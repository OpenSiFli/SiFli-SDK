/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef __ADC_CONFIG_H__
#define __ADC_CONFIG_H__

#include <rtconfig.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifdef BSP_USING_ADC1
#ifndef ADC1_CONFIG
#define ADC1_CONFIG                                                 \
    {                                                               \
       .Instance               = hwp_gpadc1,                        \
       .Init.atten3            = 0,                                 \
       .Init.adc_se            = 1,                                 \
       .Init.adc_force_on      = 0,                                 \
       .Init.dma_en            = 0,                                 \
       .Init.op_mode           = 0,                                 \
       .Init.en_slot           = 0,                                 \
       .Init.data_samp_delay   = 3,                                 \
       .Init.conv_width        = 100,                               \
       .Init.sample_width      = 95,                                \
    }
#endif /* ADC1_CONFIG */

#ifdef BSP_ADC1_USING_DMA
#ifndef ADC1_DMA_CONFIG
#define ADC1_DMA_CONFIG                               \
    {                                                 \
        .dma_irq_prio = GPADC_DMA_IRQ_PRIO,           \
        .Instance = GPADC_DMA_INSTANCE,               \
        .dma_irq = GPADC_DMA_IRQ,                     \
        .request = GPADC_DMA_REQUEST,                 \
    }

#endif  /* ADC_DMA_CONFIG */
#endif  /* BSP_ADC_USING_DMA */

#ifdef BSP_GPADC_SUPPORT_MULTI_CH_SAMPLING
#if defined(BSP_GPADC_USE_GPTIME2)
#define GPADC_TIMER_TRIG_SRC    HAL_ADC_SRC_GPTIM2
#define GPADC_TIMER_RCC_MODULE  RCC_MOD_GPTIM2
#define GPADC_TIMER_INIT()      GPADC_TIMER_SET(GPTIM2, GPTIM2_IRQn, GPTIM2_CORE, "gptim2")
#elif defined(BSP_GPADC_USE_BTIM2)
#define GPADC_TIMER_TRIG_SRC    HAL_ADC_SRC_BTIM2
#define GPADC_TIMER_RCC_MODULE  RCC_MOD_BTIM2
#define GPADC_TIMER_INIT()      GPADC_TIMER_SET(BTIM2, BTIM2_IRQn, BTIM2_CORE, "btim2")
#endif
#endif /* BSP_GPADC_SUPPORT_MULTI_CH_SAMPLING */

#endif /* BSP_USING_ADC1 */

#ifdef __cplusplus
}
#endif

#endif /* __ADC_CONFIG_H__ */

