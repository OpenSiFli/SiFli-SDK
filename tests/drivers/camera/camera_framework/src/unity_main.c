/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <rtthread.h>

#include "sifli_unity.h"

/**
 * @brief  Camera framework test entry point.
 *
 * @details The case registry is generated from the test sources this project
 *          compiles by tools/build/test_registry.py; see the block in
 *          src/SConscript. This file contains the banner and autorun logic.
 *
 *          Test suites: `camera_api` tests framework initialization and sensor
 *          detection (needs board only), `camera_capture` tests frame capture
 *          (requires working camera sensor).
 *
 *          The firmware runs both at boot when TEST_FWK_AUTORUN is enabled.
 *          The `camera_test_*` commands are for manual testing and host-side
 *          test automation.
 *
 * @param  None
 * @retval 0 if success, otherwise failure number
 */
int main(void)
{
    rt_kprintf("\nSiFli SDK Camera Framework tests (Unity)\n");
    rt_kprintf("  unity_list                  list the registered cases\n");
    rt_kprintf("  unity_run [suite|case|suite.case]\n");
    rt_kprintf("  camera_test_info            sensor status and framework info\n");
    rt_kprintf("  camera_test_snapshot        capture one frame to test-out\n");
    rt_kprintf("  camera_test_stress [count]  capture N frames, print success rate\n");
    rt_kprintf("  camera_test_uart_dump       capture RGB565 frame over UART\n");

    /*
     * Report every suite now if the build asked for it (TEST_FWK_AUTORUN), so
     * the host only has to read the console. A no-op otherwise, and the loop
     * below keeps the shell usable for hands-on work either way.
     */
    sifli_unity_autorun();

    /* Infinite loop */
    while (1)
    {
        /* Delay for 1000 ms to yield CPU time to other threads */
        rt_thread_mdelay(1000);
    }
    return 0;
}
