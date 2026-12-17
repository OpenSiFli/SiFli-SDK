/*
 * SPDX-FileCopyrightText: 2019-2022 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "rtthread.h"
#include "bf0_hal.h"
#include "drv_io.h"
#include "stdio.h"
#include "string.h"
#include "board.h"
#define DBG_TAG "adc"
#define DBG_LVL DBG_LOG
#include <rtdbg.h>
/* adc example for RT-Thread based platform -----------------------------------------------*/
#include "bf0_sys_cfg.h"
#define ADC_DEV_NAME        "bat1"      /* ADC name */
#define ADC_DEV_CHANNEL     0           /* ADC channe0 */
//#define REFER_VOLTAGE       330         /* referencen voltage 3.3V*/
static rt_device_t s_adc_dev;
static rt_adc_cmd_read_arg_t read_arg;
void adc_example(void)
{
    rt_err_t r;
    /* set pinmux of channel 0 to analog input */
    HAL_PIN_Set_Analog(PAD_PA28, 1);
    /* find device */
    s_adc_dev = rt_device_find(ADC_DEV_NAME);
    /* set channel 0*/
    read_arg.channel = ADC_DEV_CHANNEL;
    r = rt_adc_enable((rt_adc_device_t)s_adc_dev, read_arg.channel);
    /* will call funtion: sifli_adc_control, and only read once from adc */
    // r = rt_device_control(s_adc_dev, RT_ADC_CMD_READ, &read_arg.channel);
    // LOG_I("adc channel:%d,value:%d", read_arg.channel, read_arg.value); /* (0.1mV), 20846 is 2084.6mV or 2.0846V */
    /* another way to read adc, will call funntion:sifli_get_adc_value,read 22 times from adc and get the average */
    rt_uint32_t value = rt_adc_read((rt_adc_device_t)s_adc_dev, ADC_DEV_CHANNEL);
    LOG_I("rt_adc_read:%d,value:%d", read_arg.channel, value); /* (0.1mV), 20700 is 2070mV or 2.070V */
    /* disable adc */
    rt_adc_disable((rt_adc_device_t)s_adc_dev, read_arg.channel);
}
#ifdef BSP_GPADC_SUPPORT_MULTI_CH_SAMPLING
/* Written by the GPADC ISR; the main thread only reads snapshots. */
static volatile uint32_t s_adc_irq_count;

static rt_err_t adc_rx_indicate(rt_device_t dev, rt_size_t size)
{
    s_adc_irq_count++;
    // rt_adc_read((rt_adc_device_t)dev, 0);
    return 0;
}

#endif

/**
  * @brief  Main program
  * @param  None
  * @retval 0 if success, otherwise failure number
  */
int main(void)
{
    rt_kprintf("Start adc demo!\n");
#ifdef BSP_GPADC_SUPPORT_MULTI_CH_SAMPLING
    rt_kprintf("adc multi-channel test!\n");
    HAL_Delay(250);
#if defined(SF32LB52X) || defined(SF32LB57X)
    HAL_PIN_Set_Analog(PAD_PA28, 1);
    HAL_PIN_Set_Analog(PAD_PA29, 1);
    HAL_PIN_Set_Analog(PAD_PA30, 1);
    HAL_PIN_Set_Analog(PAD_PA31, 1);
    HAL_PIN_Set_Analog(PAD_PA32, 1);
    HAL_PIN_Set_Analog(PAD_PA33, 1);
    HAL_PIN_Set_Analog(PAD_PA34, 1);
#endif
#ifdef SF32LB57X
    HAL_PIN_Set_Analog(PAD_PA35, 1);
    HAL_PIN_Set_Analog(PAD_PA36, 1);
    HAL_PIN_Set_Analog(PAD_PA37, 1);
#endif
    s_adc_dev = rt_device_find(ADC_DEV_NAME);
    if (s_adc_dev)
    {
        rt_device_set_rx_indicate(s_adc_dev, adc_rx_indicate);
    }
    else
    {
        rt_kprintf("adc device not found");
        return -1;
    }
#else
    adc_example();
    rt_kprintf("adc end!\n");
#endif

#ifdef BSP_GPADC_SUPPORT_MULTI_CH_SAMPLING
    rt_tick_t last_tick = rt_tick_get();
    uint32_t last_count = s_adc_irq_count;
#endif
    while (1)
    {
#ifdef BSP_GPADC_SUPPORT_MULTI_CH_SAMPLING
        rt_thread_mdelay(1000);

        rt_tick_t now = rt_tick_get();
        uint32_t count = s_adc_irq_count;
        rt_tick_t elapsed_ticks = now - last_tick;

        if (elapsed_ticks != 0)
        {
            uint32_t irq_count = count - last_count;
            uint32_t irq_per_sec = (uint32_t)((uint64_t)irq_count * RT_TICK_PER_SECOND / elapsed_ticks);
            uint32_t elapsed_ms = (uint32_t)((uint64_t)elapsed_ticks * 1000U / RT_TICK_PER_SECOND);

            rt_kprintf("ADC IRQ: %u/s (%u in %u ms), TIM trigger period (cfg): %u us\n",
                       (unsigned int)irq_per_sec, (unsigned int)irq_count, (unsigned int)elapsed_ms,
                       (unsigned int)BSP_GPADC_GPTIME_PEROID);
            last_tick = now;
            last_count = count;
        }
#else
        rt_thread_mdelay(5000);
#endif
    }
    return RT_EOK;
}

