/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <rtthread.h>
#include <drivers/pm.h>

#include "sifli_unity.h"

/**
 * @brief PM scenario Unity test entry point.
 *
 * Holds PM_SLEEP_MODE_IDLE throughout execution so the board never enters deep
 * sleep (which blocks UART download and J-Link), while still allowing
 * pm_scenario_start()/pm_scenario_stop() run-mode scaling transitions.
 *
 * @return 0 on success.
 */
int main(void)
{
    rt_pm_request(PM_SLEEP_MODE_IDLE);

    rt_kprintf("\nSiFli SDK PM scenario tests (Unity)\n");
    rt_kprintf("  unity_list                  list the registered cases\n");
    rt_kprintf("  unity_run [suite|case|suite.case]\n");

    sifli_unity_autorun();

    while (1)
    {
        rt_thread_mdelay(1000);
    }

    return 0;
}
