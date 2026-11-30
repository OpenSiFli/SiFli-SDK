/*
 * SPDX-FileCopyrightText: 2025 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "aic_bt_host.h"

#if defined(AIC_FEATURE_BT) && defined(AIC_FEATURE_NIMBLE)
    extern int nimble_stack_start(void);
    extern int nimble_stack_stop(void);
#endif

#if defined(AIC_FEATURE_BT) && defined(AIC_BT_HOST_BLUEDROID)
#include "esp_bt_main.h"
#include "bt_api.h"
#include "aic_bt_gap.h"
#include "aic_bt_gatt.h"
#include "aic_bt_classic.h"

#include "aic_log.h" /* 平台日志接口: BT 模块 DBG_BT_ERR/DBG_BT_INF */
extern void aic_bt_probe_controller_caps(void);

static int bluedroid_host_stop(void);

static int bluedroid_host_start(void)
{
    esp_err_t err;
    esp_bluedroid_status_t st;
    int fw;

    fw = aic_bt_fw_ready();
    if (!fw)
    {
        DBG_BT_ERR("fw not ready\n");
        return -1;
    }

    st = esp_bluedroid_get_status();
    if (st == ESP_BLUEDROID_STATUS_ENABLED)
    {
        return 0;
    }

    if (st == ESP_BLUEDROID_STATUS_UNINITIALIZED)
    {
        err = esp_bluedroid_init();
        if (err != ESP_OK)
        {
            DBG_BT_ERR("init err=%d\n", (int)err);
            return -1;
        }
    }

    err = esp_bluedroid_enable();
    if (err != ESP_OK)
    {
        DBG_BT_ERR("enable err=%d\n", (int)err);
        return -1;
    }
    DBG_BT_INF("enabled\n");
    aic_bt_probe_controller_caps();
    if (aic_bt_gap_adv_start() != 0)
    {
        (void)bluedroid_host_stop();
        return -1;
    }
    if (aic_bt_gatt_start() != 0)
    {
        (void)bluedroid_host_stop();
        return -1;
    }
    return 0;
}

static int bluedroid_host_stop(void)
{
    esp_err_t err;
    esp_bluedroid_status_t st;

    st = esp_bluedroid_get_status();
    if (st != ESP_BLUEDROID_STATUS_ENABLED)
    {
        return 0;
    }

    (void)aic_bt_classic_stop();
    (void)aic_bt_gap_adv_stop();

    /* disable only; deinit not wired. */
    err = esp_bluedroid_disable();
    if (err != ESP_OK)
    {
        DBG_BT_ERR("disable err=%d\n", (int)err);
        return -1;
    }
    return 0;
}
#endif

int aic_bt_host_start(void)
{
#if defined(AIC_FEATURE_BT) && defined(AIC_FEATURE_NIMBLE)
    return nimble_stack_start();
#elif defined(AIC_FEATURE_BT) && defined(AIC_BT_HOST_BLUEDROID)
    return bluedroid_host_start();
#else
    return 0;
#endif
}

int aic_bt_host_stop(void)
{
#if defined(AIC_FEATURE_BT) && defined(AIC_FEATURE_NIMBLE)
    return nimble_stack_stop();
#elif defined(AIC_FEATURE_BT) && defined(AIC_BT_HOST_BLUEDROID)
    return bluedroid_host_stop();
#else
    return 0;
#endif
}
