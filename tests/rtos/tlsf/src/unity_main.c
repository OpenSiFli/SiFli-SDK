/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <rtthread.h>

#include "sifli_unity.h"

/**
 * @brief  TLSF allocator Unity test entry point.
 *
 * @return 0 on normal exit
 */
int main(void)
{
    rt_kprintf("\nSiFli SDK TLSF allocator unit tests (Unity)\n");
    rt_kprintf("  unity_list                  list the registered cases\n");
    rt_kprintf("  unity_run [suite|case|suite.case]\n");

    sifli_unity_autorun();

    while (1)
    {
        rt_thread_mdelay(1000);
    }
    return 0;
}
