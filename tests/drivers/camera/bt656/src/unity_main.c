/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <rtthread.h>

#include "sifli_unity.h"

/**
 * @brief  BT.656 driver test entry point.
 *
 * @details The case registry is generated -- from the test sources this project
 *          compiles -- by tools/build/test_registry.py; see the block in
 *          src/SConscript. What is left here is the banner and the autorun.
 *
 *          Two suites come out of it: `bt656_api` needs only the board and the
 *          decoder on I2C, `bt656_stream` also needs the video source connected
 *          and locked. The firmware runs both at boot when the build asked for
 *          it (TEST_FWK_AUTORUN); the `bt656test_*` commands this project also
 *          registers are what the host-side pytest suite drives.
 *
 * @param  None
 * @retval 0 if success, otherwise failure number
 */
int main(void)
{
    rt_kprintf("\nSiFli SDK BT.656 driver tests (Unity)\n");
    rt_kprintf("  unity_list                  list the registered cases\n");
    rt_kprintf("  unity_run [suite|case|suite.case]\n");
    rt_kprintf("  bt656test_info              format, chip id, lock, counters\n");
    rt_kprintf("  bt656test_snapshot          copy one frame for the probe\n");
    rt_kprintf("  bt656test_uart_dump [off] [len]\n");
    rt_kprintf("                              send one frame as base64 text\n");
    rt_kprintf("  bt656test_stress [count]    borrow/count frames, print the rate\n");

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
