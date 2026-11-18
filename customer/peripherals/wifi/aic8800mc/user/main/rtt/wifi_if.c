/**
 * @attention
 * Copyright (c) 2018-2024 AICSemi Ltd. All rights reserved.
 * Copyright (c) 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */
#include <rtthread.h>
#include <rtdevice.h>
#include "bf0_hal.h"
#include "drv_gpio.h"
#ifdef BSP_USING_PM
    #include "bf0_pm.h"
#endif
#include "sdio_func.h"
#include "aicwf_sdio.h"
#include "osal_debug.h"
#include "wifi_cli.h"
#include "wifi_if.h"
#include "netal_porting.h"
#if defined(BSP_USING_SD_LINE)
    #include "drv_sdio.h"
#endif
#if defined(BSP_USING_SDHCI) || defined(BSP_USING_SDHCI1) || defined(BSP_USING_SDHCI2)
    #include "drv_sdhci.h"
#endif

/* SDIO interface selection: use the project/board-level definition when provided,
   otherwise derive it from the BSP configuration. The derivation order matches the
   #ifdef order of the previous sdio_init() implementation. */
#ifndef AIC_WIFI_SDIO_NUM
    #if defined(BSP_USING_SDHCI1)
        #define AIC_WIFI_SDIO_NUM WIFI_SDIO_SDHCI1
    #elif defined(BSP_USING_SDHCI2)
        #define AIC_WIFI_SDIO_NUM WIFI_SDIO_SDHCI2
    #elif defined(BSP_USING_SD_LINE) && defined(BSP_USING_SDMMC2)
        #define AIC_WIFI_SDIO_NUM WIFI_SDIO_LINE2
    #elif defined(BSP_USING_SD_LINE)
        #define AIC_WIFI_SDIO_NUM WIFI_SDIO_LINE
    #else
        #define AIC_WIFI_SDIO_NUM WIFI_SDIO_SDHCI1
    #endif
#endif

#if defined(BSP_USING_SDHCI1) || defined(BSP_USING_SDHCI2)
    /* The current SDK does not export these two functions in drv_sdhci.h, so declare
    them locally here as the original implementation did. */
    extern int rt_hw_sdmmc_num_init(uint8_t sdhci_idx);
    extern int sdhci_reinit_host(uint8_t host_index);
#endif

struct rt_mmcsd_card *g_wifi_if_sdio = NULL;
struct sdio_func g_wifi_if_sdio_func1;
static uint32_t   g_wifi_if_sdio_detect_delay_ms = 5000;

#if defined(AIC8800_WIFI_WAKEUP_HCPU_PIN) && (AIC8800_WIFI_WAKEUP_HCPU_PIN > -1)
    #define WIFI_USE_WIFI_WAKEUP_HCPU_PIN 1
#else
    #define WIFI_USE_WIFI_WAKEUP_HCPU_PIN 0
#endif

static uint8_t wifi_power_flag = 0;
static uint8_t wifi_sleep_flag = 0; // enters sleep after boot
#ifdef WIFI_USE_WIFI_WAKEUP_HCPU_PIN
//static struct rt_work net_work;
//
//static void wifi_wakeup_host_work(struct rt_work *work, void *work_data)
//{
//    wifi_if_sdio_resume();
//}
static void wifi_wakeup_hcpu_irq_pin_handle(void)
{
    //rt_kprintf("%s\n", __func__);
//    rt_work_init(&net_work, wifi_wakeup_host_work, (void *)0);
//    rt_work_submit(&(net_work.work), 5);
}
static void wifi_wakeup_hcpu_irq_pin_init(void)
{
#if defined(BSP_USING_PM) && defined(AIC8800_WIFI_WAKEUP_HCPU_PIN) && (AIC8800_WIFI_WAKEUP_HCPU_PIN > -1)
    rt_pin_mode(AIC8800_WIFI_WAKEUP_HCPU_PIN, PIN_MODE_INPUT);
    GPIO_TypeDef *gpio = GET_GPIO_INSTANCE(AIC8800_WIFI_WAKEUP_HCPU_PIN);
    uint16_t gpio_pin = GET_GPIOx_PIN(AIC8800_WIFI_WAKEUP_HCPU_PIN);
    int8_t wakeup_pin;
    if (AIC8800_WIFI_WAKEUP_HCPU_PIN > 96)
    {
#if defined (BF0_LCPU)
        wakeup_pin = HAL_LPAON_QueryWakeupPin(gpio, gpio_pin);
#endif
    }
    else
    {
#if defined (BF0_HCPU)
        wakeup_pin = HAL_HPAON_QueryWakeupPin(gpio, gpio_pin);
#endif
    }
    RT_ASSERT(wakeup_pin >= 0);
    pm_enable_pin_wakeup(wakeup_pin, AON_PIN_MODE_NEG_EDGE);
#endif/* BSP_USING_PM */
#if defined(AIC8800_WIFI_WAKEUP_HCPU_PIN) && (AIC8800_WIFI_WAKEUP_HCPU_PIN > -1)
    rt_pin_mode(AIC8800_WIFI_WAKEUP_HCPU_PIN, PIN_MODE_INPUT);
    // enable LSM int
    rt_pin_attach_irq(AIC8800_WIFI_WAKEUP_HCPU_PIN, PIN_IRQ_MODE_FALLING, (void *) wifi_wakeup_hcpu_irq_pin_handle,
                      (void *)(rt_uint32_t) AIC8800_WIFI_WAKEUP_HCPU_PIN);
    rt_pin_irq_enable(AIC8800_WIFI_WAKEUP_HCPU_PIN, 1);
#endif
}
static void wifi_wakeup_hcpu_irq_deinit(void)
{
#if defined(BSP_USING_PM) && defined(AIC8800_WIFI_WAKEUP_HCPU_PIN) && (AIC8800_WIFI_WAKEUP_HCPU_PIN > -1)
    GPIO_TypeDef *gpio = GET_GPIO_INSTANCE(AIC8800_WIFI_WAKEUP_HCPU_PIN);
    int8_t gpio_pin = GET_GPIOx_PIN(AIC8800_WIFI_WAKEUP_HCPU_PIN);
    int8_t wakeup_pin = 0;
#if defined (BF0_HCPU)
    wakeup_pin = HAL_HPAON_QueryWakeupPin(gpio, gpio_pin);
#else
    wakeup_pin = HAL_LPAON_QueryWakeupPin(gpio, gpio_pin);
#endif
    RT_ASSERT(wakeup_pin >= 0);
    pm_disable_pin_wakeup(wakeup_pin);
#endif /* BSP_USING_PM */
#if defined(AIC8800_WIFI_WAKEUP_HCPU_PIN) && (AIC8800_WIFI_WAKEUP_HCPU_PIN > -1)
    rt_pin_irq_enable(AIC8800_WIFI_WAKEUP_HCPU_PIN, 0);
    rt_pin_detach_irq(AIC8800_WIFI_WAKEUP_HCPU_PIN);
    rt_pin_mode(AIC8800_WIFI_WAKEUP_HCPU_PIN, PIN_MODE_INPUT);
#endif
}
#endif

#if defined(BSP_USING_SD_LINE) && defined(BSP_USING_SDMMC1)
    extern void BSP_SDIO_Power_Up(void);
    extern void BSP_SDIO_Power_Down(void);
#endif
#if defined(BSP_USING_SD_LINE) && defined(BSP_USING_SDMMC2)
    extern void BSP_SDIO2_Power_Up(void);
    extern void BSP_SDIO2_Power_Down(void);
#endif
void sdio_pinmux_power_on(void)
{
    switch (AIC_WIFI_SDIO_NUM)
    {
    case WIFI_SDIO_SDHCI1:
#ifdef BSP_USING_SDHCI1

#endif
        break;
    case WIFI_SDIO_SDHCI2:
#ifdef BSP_USING_SDHCI2

#endif
        break;
    case WIFI_SDIO_LINE:
#if defined(BSP_USING_SD_LINE) && defined(BSP_USING_SDMMC1)
        BSP_SDIO_Power_Up();
#endif
        break;
    case WIFI_SDIO_LINE2:
#if defined(BSP_USING_SD_LINE) && defined(BSP_USING_SDMMC2)
        BSP_SDIO2_Power_Up();
#endif
        break;
    default:
        break;
    }
}


void wifi_if_power_on(void)
{
#if defined(AIC8800_WIFI_POWER_PIN) && (AIC8800_WIFI_POWER_PIN >-1)
    rt_pin_mode(AIC8800_WIFI_POWER_PIN, PIN_MODE_OUTPUT);
    rt_pin_write(AIC8800_WIFI_POWER_PIN, PIN_LOW);
    rt_thread_mdelay(20);
    sdio_pinmux_power_on();
    rt_pin_write(AIC8800_WIFI_POWER_PIN, PIN_HIGH);
    rt_thread_mdelay(2);
#endif
#ifdef WIFI_USE_WIFI_WAKEUP_HCPU_PIN
    wifi_wakeup_hcpu_irq_pin_init();
#endif
    rt_thread_mdelay(18);

}

void sdio_pinmux_power_off(void)
{
    switch (AIC_WIFI_SDIO_NUM)
    {
    case WIFI_SDIO_SDHCI1:
#ifdef BSP_USING_SDHCI1
#endif
        break;
    case WIFI_SDIO_SDHCI2:
#ifdef BSP_USING_SDHCI2
#endif
        break;
    case WIFI_SDIO_LINE:
#if defined(BSP_USING_SD_LINE) && defined(BSP_USING_SDMMC1)
        BSP_SDIO_Power_Down();
#endif
        break;
    case WIFI_SDIO_LINE2:
#if defined(BSP_USING_SD_LINE) && defined(BSP_USING_SDMMC2)
        BSP_SDIO2_Power_Down();
#endif
        break;
    default:
        break;
    }
}

void wifi_if_power_off(void)
{
#ifdef WIFI_USE_WIFI_WAKEUP_HCPU_PIN
    wifi_wakeup_hcpu_irq_deinit();
#endif
#if defined(AIC8800_WIFI_POWER_PIN) && (AIC8800_WIFI_POWER_PIN >-1)
    rt_pin_mode(AIC8800_WIFI_POWER_PIN, PIN_MODE_OUTPUT);
    rt_pin_write(AIC8800_WIFI_POWER_PIN, PIN_LOW);
#endif
    /*update pinmux*/
    sdio_pinmux_power_off();
}

void wifi_if_wakeup(void)
{
#if defined(AIC8800_WIFI_WAKEUP_PIN) && (AIC8800_WIFI_WAKEUP_PIN > -1)
    rt_pin_mode(AIC8800_WIFI_WAKEUP_PIN, PIN_MODE_OUTPUT);
    /* Module wake sources are edge triggered (PB0 uses falling edge + internal
       pull-up). Start and end at HIGH so every call produces a falling edge and
       a second call can wake the module again. */
    rt_pin_write(AIC8800_WIFI_WAKEUP_PIN, PIN_HIGH);
    rt_thread_mdelay(10);
    rt_pin_write(AIC8800_WIFI_WAKEUP_PIN, PIN_LOW);
    rt_thread_mdelay(100);
    rt_pin_write(AIC8800_WIFI_WAKEUP_PIN, PIN_HIGH);
#endif
}

static rt_int32_t wifi_if_sdio_probe(struct rt_mmcsd_card *card)
{
    rt_int32_t err;
    rt_uint32_t result = 0;
    uint8_t in_data;
    DBG_APP_INF("%s\n", __func__);
    g_wifi_if_sdio = card;
    g_wifi_if_sdio_func1.num = g_wifi_if_sdio->sdio_function[1]->num;
    err = aicwf_sdio_probe(&g_wifi_if_sdio_func1);
    if (0 != err)
    {
        /* aicwf_sdio_probe() also reports an error when the driver is already
           probed, which happens when the driver is registered again while the
           card is still enumerated. Only roll back a fresh failure, otherwise
           the working device would be reported as missing. */
        if (was_ready)
        {
            return 0;
        }
        DBG_APP_ERR("%s: aicwf_sdio_probe failed: %d\n", __func__, err);
        g_wifi_if_sdio = RT_NULL;
        return err;
    }

    return 0;
}
static rt_int32_t wifi_if_sdio_remove(struct rt_mmcsd_card *card)
{
    aicwf_sdio_remove(&g_wifi_if_sdio_func1);
    g_wifi_if_sdio = NULL;
    return 0;
}
static struct rt_sdio_device_id wifi_if_sdio_id = {0, 0xc8a1, 0};
static struct rt_sdio_driver wifi_if_sdio =
{
    "aicwfsdio",
    wifi_if_sdio_probe,
    wifi_if_sdio_remove,
    &wifi_if_sdio_id,
};
#ifdef BSP_USING_SD_LINE
__weak int rt_hw_sdio_deinit(void)
{
    return 0;
}
#endif
#ifdef BSP_USING_SDHCI
__weak int rt_hw_sdmmc_deinit(uint8_t id)
{
    return 0;
}
#endif
int sdio_init(void)
{
    int ret = 0;

    switch (AIC_WIFI_SDIO_NUM)
    {
    case WIFI_SDIO_SDHCI1:
#ifdef BSP_USING_SDHCI1
        ret = rt_hw_sdmmc_num_init(0);
        if (ret)
        {
            return ret;
        }
#endif
        break;
    case WIFI_SDIO_SDHCI2:
#ifdef BSP_USING_SDHCI2
        ret = rt_hw_sdmmc_num_init(1);
        if (ret)
        {
            return ret;
        }
#endif
        break;
    case WIFI_SDIO_LINE:
#if defined(BSP_USING_SD_LINE) && defined(BSP_USING_SDMMC1)
        ret = sdiox_init(SDIO1_INDEX);
        if (ret)
        {
            return ret;
        }
#endif
        break;
    case WIFI_SDIO_LINE2:
#if defined(BSP_USING_SD_LINE) && defined(BSP_USING_SDMMC2)
        ret = sdiox_init(SDIO2_INDEX);
        if (ret)
        {
            return ret;
        }
#endif
        break;
    default:
        return -RT_ERROR;
        break;
    }

    return 0;
}


void sdio_deinit(void)
{
    switch (AIC_WIFI_SDIO_NUM)
    {
    case WIFI_SDIO_SDHCI1:
#ifdef BSP_USING_SDHCI1
        rt_hw_sdmmc_deinit(0);
#endif
        break;
    case WIFI_SDIO_SDHCI2:
#ifdef BSP_USING_SDHCI2
        rt_hw_sdmmc_deinit(1);
#endif
        break;
    case WIFI_SDIO_LINE:
#if defined(BSP_USING_SD_LINE) && defined(BSP_USING_SDMMC1)
        sdiox_deinit(SDIO1_INDEX);
#endif
        break;
    case WIFI_SDIO_LINE2:
#if defined(BSP_USING_SD_LINE) && defined(BSP_USING_SDMMC2)
        sdiox_deinit(SDIO2_INDEX);
#endif
        break;
    default:
        break;
    }
}
/* Re-post a single SDIO card detect request. mmcsd_detect() only probes one
   round per mailbox message and never retries on failure, so this can restart
   detection when a probe fails.
   The SDHCI path reuses the SDK's existing sdhci_reinit_host(): it only resets the
   controller and re-posts card detection, without re-creating the event/mutex, so
   kernel objects are not initialized twice. */
static int sdio_detect_again(void)
{
    extern void mmcsd_change(struct rt_mmcsd_host * host);
    struct rt_mmcsd_host *host = RT_NULL;

    switch (AIC_WIFI_SDIO_NUM)
    {
    case WIFI_SDIO_SDHCI1:
#if defined(BSP_USING_SDHCI1)
        return sdhci_reinit_host(0);
#else
        break;
#endif
    case WIFI_SDIO_SDHCI2:
#if defined(BSP_USING_SDHCI2)
        return sdhci_reinit_host(1);
#else
        break;
#endif
    case WIFI_SDIO_LINE:
#if defined(BSP_USING_SD_LINE) && defined(BSP_USING_SDMMC1)
        host = rt_sdio_get_host(0);
#endif
        break;
    case WIFI_SDIO_LINE2:
#if defined(BSP_USING_SD_LINE) && defined(BSP_USING_SDMMC2)
        host = rt_sdio_get_host(1);
#endif
        break;
    default:
        return -1;
    }

    if (RT_NULL == host)
    {
        return -1;  /* no usable host yet, retrying is pointless */
    }
    mmcsd_change(host);
    return 0;
}

/* Standalone card re-detection interface:
   On cold boot (card not found yet) it just re-posts one detect request.
   After OTA the old card is still attached to host->card (mmcsd_detect does
   not handle SDIO card removal), so the wifi driver (rwnx/netdev) must be
   released first and the same host re-enumerated. A full sdio_deinit() +
   sdio_init() must be avoided (it re-initializes event/mutex and asserts). */
int wifi_if_sdio_detect(void)
{
    if (RT_NULL == g_wifi_if_sdio)
    {
        return sdio_detect_again();
    }

    wifi_if_sdio_remove(g_wifi_if_sdio); /* release the driver, keep the driver registered */
    rt_thread_mdelay(g_wifi_if_sdio_detect_delay_ms);
    switch (AIC_WIFI_SDIO_NUM)
    {
    case WIFI_SDIO_SDHCI1:
#if defined(BSP_USING_SDHCI1)
        return sdhci_reinit_host(0);
#endif
    case WIFI_SDIO_SDHCI2:
#if defined(BSP_USING_SDHCI2)
        return sdhci_reinit_host(1);
#endif
    case WIFI_SDIO_LINE:
#if defined(BSP_USING_SD_LINE) && defined(BSP_USING_SDMMC1)
        return sdiox_init(0);
#endif
    case WIFI_SDIO_LINE2:
#if defined(BSP_USING_SD_LINE) && defined(BSP_USING_SDMMC2)
        return sdiox_init(1);
#endif
    default:
        return -1;
    }
}

/* Timer-based card re-detection polling after OTA:
   The module reboots ~2s after the last OTA message (HOST_OTA_REBOOT's
   reboot_timer), so first settle and wait for the old card to disappear, then
   detach the old card (warm) and poll periodically for the new card. */
#define WIFI_DETECT_SETTLE_MS   3000
#define WIFI_DETECT_POLL_MS     1000
#define WIFI_DETECT_POLL_MAX    15

static rt_timer_t wifi_detect_timer = RT_NULL;
static rt_tick_t  wifi_detect_start_tick = 0;
static int        wifi_detect_settled = 0;
static int        wifi_detect_poll_cnt = 0;


static void wifi_detect_timer_cb(void *param)
{
    (void)param;

    if (!wifi_detect_settled)
    {
        /* Phase 0: wait for the module to reboot and the old card to disappear. The old card is still present during this window, so re-enumerating immediately would wrongly detach the old card. */
        if (rt_tick_get() - wifi_detect_start_tick < rt_tick_from_millisecond(WIFI_DETECT_SETTLE_MS))
            return;

        wifi_detect_settled = 1;
        wifi_detect_poll_cnt = 0;
        wifi_if_sdio_detect();  /* old card still on host->card, take the warm path to detach and re-enumerate */
        return;
    }

    /* Phase 1: periodic polling. Detection is asynchronous (detect thread), so judge the previous round one beat later. */
    if (RT_NULL != g_wifi_if_sdio)
    {
        DBG_APP_INF("wifi re-detect ok, poll=%d\n", wifi_detect_poll_cnt);
        rt_timer_stop(wifi_detect_timer);
        wifi_detect_settled = 0;
        wifi_detect_poll_cnt = 0;
        return;
    }

    if (++wifi_detect_poll_cnt > WIFI_DETECT_POLL_MAX)
    {
        DBG_APP_ERR("wifi re-detect timeout after %d poll\n", wifi_detect_poll_cnt);
        rt_timer_stop(wifi_detect_timer);
        wifi_detect_settled = 0;
        wifi_detect_poll_cnt = 0;
        return;
    }

    wifi_if_sdio_detect();
}

void wifi_if_sdio_detect_poll_start(uint32_t delay_sec)
{
    if (delay_sec == 0)
    {
        delay_sec = 1;
    }
    g_wifi_if_sdio_detect_delay_ms = delay_sec * 1000U;

    if (RT_NULL == wifi_detect_timer)
    {
        wifi_detect_timer = rt_timer_create("wifi_det",
                                            wifi_detect_timer_cb, RT_NULL,
                                            rt_tick_from_millisecond(WIFI_DETECT_POLL_MS),
                                            RT_TIMER_FLAG_PERIODIC | RT_TIMER_FLAG_SOFT_TIMER);
    }

    wifi_detect_start_tick = rt_tick_get();
    wifi_detect_settled = 0;
    wifi_detect_poll_cnt = 0;
    if (wifi_detect_timer)
    {
        rt_timer_start(wifi_detect_timer);
    }
}



__weak void tcpip_suspend(void)
{

}
__weak void tcpip_resume(void)
{

}
int wifi_if_sdio_suspend(void)
{
    DBG_APP_INF("%s\n", __func__);
#ifdef RT_USING_PM
    rt_pm_release(PM_SLEEP_MODE_IDLE);
#endif

    /* Deep sleep cuts the module side of the sdio link. Release the wifi driver
       (rwnx/netdev) but keep the SDHCI controller and the sdio driver registered,
       so resume can warm-reinit the very same host. A cold sdio_deinit() +
       sdio_init() pair cannot be used here: rt_hw_sdmmc_deinit() only detaches the
       "sdhci" event/mutex under RT_USING_PM, so the second rt_event_init() would
       hit rt_object_init's duplicate-name assert. */
    if (RT_NULL != g_wifi_if_sdio)
    {
        wifi_if_sdio_remove(g_wifi_if_sdio);
    }
    tcpip_suspend();
    return 0;
}
int wifi_if_sdio_resume(void)
{
    DBG_APP_INF("%s\n", __func__);
#ifdef RT_USING_PM
    rt_pm_request(PM_SLEEP_MODE_IDLE);
#endif
    wifi_if_wakeup();
    /* give the module time to exit deep sleep and bring its sdio device up */
    rt_thread_mdelay(300);
    /* Warm-reinit the same host: detach the stale card, reset the controller and
       re-enumerate. The sdio driver is still registered, so the new card is probed
       through wifi_if_sdio_probe() as soon as it appears. Never call sdio_init()
       here (see wifi_if_sdio_suspend). */
    switch (AIC_WIFI_SDIO_NUM)
    {
    case WIFI_SDIO_SDHCI1:
#if defined(BSP_USING_SDHCI1)
        sdhci_reinit_host(0);
#endif
    case WIFI_SDIO_SDHCI2:
#if defined(BSP_USING_SDHCI2)
        sdhci_reinit_host(1);
#endif
    default:
        ;
    }
    /* Detection is one-shot per message request, so retry until the card shows up
       (the module may need more than one round to get its sdio device ready). */
    {
        const int max_retry = 10;
        int retry, wait;

        for (retry = 0; (RT_NULL == g_wifi_if_sdio) && (retry < max_retry); retry++)
        {
            if (sdio_detect_again())
            {
                break;  /* no usable mmcsd host, retrying is pointless */
            }
            for (wait = 0; (RT_NULL == g_wifi_if_sdio) && (wait < 6); wait++)
            {
                rt_thread_mdelay(50);
            }
        }
        if (RT_NULL == g_wifi_if_sdio)
        {
            DBG_APP_ERR("%s: sdio re-detect failed after %d retry\n", __func__, retry);
        }
        else
        {
            DBG_APP_INF("%s: sdio re-detect ok, retry = %d\n", __func__, retry);
        }
    }
    tcpip_resume();
    return 0;
}
uint8_t flag_wifi_opened = 0;
rt_err_t wifi_open(void)
{
    int ret;

    if (flag_wifi_opened)
    {
        DBG_APP_INF("wifi is opened\n");
        return RT_EOK;
    }

    DBG_APP_INF("%s\n", __func__);
#ifdef RT_USING_PM
    rt_pm_request(PM_SLEEP_MODE_IDLE);
#endif
    wifi_if_power_on();
    rt_thread_mdelay(1500);
    ret = sdio_init();
    if (ret != 0)
    {
        DBG_APP_ERR("%s: sdio_init failed, ret=%d\n", __func__, ret);
#ifdef RT_USING_PM
        rt_pm_release(PM_SLEEP_MODE_IDLE);
#endif
        return -RT_ERROR;
    }

    sdio_register_driver(&wifi_if_sdio);
    /* The module-side SDIO device usually becomes ready later than the host's
       first detection (especially on first boot after OTA: the bootloader must
       erase, LZMA-decompress, CRC-verify and rewrite the image before starting
       the app). mmcsd_detect() only probes one round per mailbox message and
       never retries, so a miss would fail permanently and require a host reset.
       Re-post the detect request on failure to turn "one shot" into "wait
       until found". */
    {
        const int max_retry = 10;
        int retry, wait;

        for (retry = 0; (RT_NULL == g_wifi_if_sdio) && (retry < max_retry); retry++)
        {
            if (sdio_detect_again())
            {
                break;  /* no usable mmcsd host, retrying is pointless */
            }
            /* wait for this round of detection to complete (incl. SDIO driver probe), each round is a few tens of ms */
            for (wait = 0; (RT_NULL == g_wifi_if_sdio) && (wait < 6); wait++)
            {
                rt_thread_mdelay(50);
            }
        }
        if (RT_NULL == g_wifi_if_sdio)
        {
            DBG_APP_ERR("%s: sdio detect failed after %d retry\n", __func__, retry);
        }
        else
        {
            DBG_APP_INF("%s: sdio detect ok, retry = %d\n", __func__, retry);
        }
    }
    DBG_APP_INF("%s %d\n", __func__, __LINE__);
#ifdef RT_USING_PM
    rt_pm_release(PM_SLEEP_MODE_IDLE);
#endif
    flag_wifi_opened = 1;
    return RT_EOK;
}

#ifndef WIFI_INIT_OPTIMIZE
int wifi_open_first(void)
{
    wifi_open();
    return 0;
}
INIT_DEVICE_EXPORT(wifi_open_first);
#endif

void wifi_close(void)
{
    struct rt_mmcsd_card *card;
    struct rt_mmcsd_host *host;
    DBG_APP_INF("%s\n", __func__);
    if (!flag_wifi_opened)
    {
        DBG_APP_INF("wifi is closed\n");
        return;
    }
#ifdef RT_USING_PM
    rt_pm_request(PM_SLEEP_MODE_IDLE);
#endif
    card = g_wifi_if_sdio;
    host = (card != RT_NULL) ? card->host : RT_NULL;
    sdio_unregister_driver(&wifi_if_sdio);
    if (g_wifi_if_sdio)
    {
        sdio_unregister_card(g_wifi_if_sdio);
        g_wifi_if_sdio = NULL;
    }

    if (host && host->card)
    {
        rt_free(host->card);
        host->card = RT_NULL;
    }
    sdio_deinit();
    rt_thread_mdelay(10);
    wifi_if_power_off();
#ifdef RT_USING_PM
    rt_pm_release(PM_SLEEP_MODE_IDLE);
#endif
    netif_lwip_reset();
    flag_wifi_opened = 0;
}
int wifi_if_sdio_init(void)
{
    DBG_APP_INF("%s\n", __func__);
    int wifi_power_flag = 1;
    if (wifi_power_flag)
    {
        wifi_open();
    }
    else
    {
        wifi_if_power_off();
    }
    return 0;
}
//INIT_ENV_EXPORT(wifi_if_sdio_init);
void wifi_if_sdio_exit(void)
{
    DBG_APP_INF("%s\n", __func__);
    sdio_unregister_driver(&wifi_if_sdio);
}
int wifi_if_cli_start(void)
{
#ifdef BSP_USING_SDHCI1
    HAL_RCC_EnableModule(RCC_MOD_SDMMC1);
#elif BSP_USING_SDHCI2
    HAL_RCC_EnableModule(RCC_MOD_SDMMC2);
#endif
    return wifi_cli_init();
}
INIT_APP_EXPORT(wifi_if_cli_start);
#ifdef FINSH_USING_MSH
#include <finsh.h>
rt_err_t wifi_test(int argc, char **argv)
{
    int ret;
#ifdef RT_USING_PM
    rt_pm_request(PM_SLEEP_MODE_IDLE);
#endif
    rt_pin_mode(18, PIN_MODE_OUTPUT);
    rt_pin_write(18, PIN_HIGH);

    ret = wifi_cli_handler(argc, argv);
    rt_pin_write(18, PIN_LOW);
#ifdef RT_USING_PM
    rt_pm_release(PM_SLEEP_MODE_IDLE);
#endif
    return ret;
}
MSH_CMD_EXPORT(wifi_test, wifi_test);
//void stats_display(void);
rt_err_t lwip_stat(int argc, char **argv)
{
    //stats_display();
    return 0;
}
MSH_CMD_EXPORT(lwip_stat, lwip stats);
uint8_t test_wifi = 0;
rt_err_t wifi_stat(int argc, char **argv)
{
    test_wifi = 1;
    wifi_if_sdio_init();
    return 0;
}
MSH_CMD_EXPORT(wifi_stat, wifi stats);
rt_err_t wifi_pin(int argc, char **argv)
{
#if defined(AIC8800_WIFI_POWER_PIN) && (AIC8800_WIFI_POWER_PIN >-1)
    rt_pin_mode(AIC8800_WIFI_POWER_PIN, PIN_MODE_OUTPUT);
    rt_pin_write(AIC8800_WIFI_POWER_PIN, PIN_LOW);
    rt_thread_mdelay(2000);
    rt_pin_write(AIC8800_WIFI_POWER_PIN, PIN_HIGH);
    rt_thread_mdelay(20);
#endif
    return 0;
}
MSH_CMD_EXPORT(wifi_pin, wifi pin);

rt_err_t wifi_boot(int argc, char **argv)
{
#if defined(AIC8800_WIFI_WAKEUP_PIN) && (AIC8800_WIFI_WAKEUP_PIN > -1)
    rt_pin_mode(AIC8800_WIFI_WAKEUP_PIN, PIN_MODE_OUTPUT);
    rt_pin_write(AIC8800_WIFI_WAKEUP_PIN, PIN_LOW);
#endif
#if defined(AIC8800_WIFI_WAKEUP_HCPU_PIN) && (AIC8800_WIFI_WAKEUP_HCPU_PIN > -1)
    rt_pin_mode(AIC8800_WIFI_WAKEUP_HCPU_PIN, PIN_MODE_OUTPUT);
    rt_pin_write(AIC8800_WIFI_WAKEUP_HCPU_PIN, PIN_LOW);
#endif

#if defined(AIC8800_WIFI_POWER_PIN) && (AIC8800_WIFI_POWER_PIN >-1)
    rt_pin_mode(AIC8800_WIFI_POWER_PIN, PIN_MODE_OUTPUT);
    rt_pin_write(AIC8800_WIFI_POWER_PIN, PIN_LOW);
    rt_thread_mdelay(20);
    rt_pin_write(AIC8800_WIFI_POWER_PIN, PIN_HIGH);
    rt_thread_mdelay(20);
#endif

    return 0;
}
MSH_CMD_EXPORT(wifi_boot, wifi boot);

#endif
