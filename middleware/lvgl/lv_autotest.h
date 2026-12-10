/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef __LV_AUTOTEST_H__
#define __LV_AUTOTEST_H__

#include <stdbool.h>
#include "rtconfig.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifdef LVGL_USING_AUTOTEST
/**
 * @brief    Initialize the non-intrusive LVGL automated test agent.
 *
 * @note     Must be called on the LVGL host thread after lv_hal_init() has
 *           registered the display and default input devices.
 *
 * @return   0 on success, negative error code otherwise.
 */
int lv_autotest_init(void);

/**
 * @brief    Acquire or release the PM_SLEEP_MODE_IDLE lock held by the test agent.
 *
 * @param    enable true to hold PM_SLEEP_MODE_IDLE (keeps UART RX awake),
 *                  false to release it for low-power sleep test cases.
 */
void lv_autotest_set_pm_keepawake(bool enable);
#else
static inline int lv_autotest_init(void)
{
    return 0;
}

static inline void lv_autotest_set_pm_keepawake(bool enable)
{
    (void)enable;
}
#endif /* LVGL_USING_AUTOTEST */

#ifdef __cplusplus
}
#endif

#endif /* __LV_AUTOTEST_H__ */
