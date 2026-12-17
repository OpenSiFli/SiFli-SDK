/*
 * SPDX-FileCopyrightText: 2019-2022 SiFli Technologies(Nanjing) Co., Ltd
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
       .Instance                   = hwp_gpadc1,                          \
       .Init.atten3        = 0,             \
       .Init.adc_se            = 1,            \
       .Init.adc_force_on             = 0,           \
       .Init.dma_en          = 0,    \
       .Init.op_mode          = 0,           \
       .Init.en_slot      = 0,                       \
       .Init.data_samp_delay        = 2,          \
       .Init.conv_width        = 24,          \
       .Init.sample_width        = 22,          \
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
#if defined(BSP_GPADC_USE_GPTIME3)
#define GPADC_TIMER_TRIG_SRC    HAL_ADC_SRC_GPTIM3
#define GPADC_TIMER_RCC_MODULE  RCC_MOD_GPTIM3
#define GPADC_TIMER_INIT()      GPADC_TIMER_SET(GPTIM3, GPTIM3_IRQn, GPTIM3_CORE, "gptim3")
#elif defined(BSP_GPADC_USE_GPTIME4)
#define GPADC_TIMER_TRIG_SRC    HAL_ADC_SRC_GPTIM4
#define GPADC_TIMER_RCC_MODULE  RCC_MOD_GPTIM4
#define GPADC_TIMER_INIT()      GPADC_TIMER_SET(GPTIM4, GPTIM4_IRQn, GPTIM4_CORE, "gptim4")
#elif defined(BSP_GPADC_USE_GPTIME5)
#define GPADC_TIMER_TRIG_SRC    HAL_ADC_SRC_GPTIM5
#define GPADC_TIMER_RCC_MODULE  RCC_MOD_GPTIM5
#define GPADC_TIMER_INIT()      GPADC_TIMER_SET(GPTIM5, GPTIM5_IRQn, GPTIM5_CORE, "gptim5")
#elif defined(BSP_GPADC_USE_BTIM3)
#define GPADC_TIMER_TRIG_SRC    HAL_ADC_SRC_BTIM3
#define GPADC_TIMER_RCC_MODULE  RCC_MOD_BTIM3
#define GPADC_TIMER_INIT()      GPADC_TIMER_SET(BTIM3, BTIM3_IRQn, BTIM3_CORE, "btim3")
#elif defined(BSP_GPADC_USE_BTIM4)
#define GPADC_TIMER_TRIG_SRC    HAL_ADC_SRC_BTIM4
#define GPADC_TIMER_RCC_MODULE  RCC_MOD_BTIM4
#define GPADC_TIMER_INIT()      GPADC_TIMER_SET(BTIM4, BTIM4_IRQn, BTIM4_CORE, "btim4")
#endif
#endif /* BSP_GPADC_SUPPORT_MULTI_CH_SAMPLING */

#endif /* BSP_USING_ADC1 */

#ifdef __cplusplus
}
#endif

#endif /* __ADC_CONFIG_H__ */

