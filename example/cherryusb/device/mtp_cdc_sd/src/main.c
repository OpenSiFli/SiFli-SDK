/*
 * SPDX-FileCopyrightText: 2019-2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <rtthread.h>
#include "bf0_hal.h"

extern void mtp_cdc_init(uint8_t busid, uint32_t reg_base);

int main(void)
{
    rt_kprintf("USB MTP + CDC ACM composite demo (elm on SD card)!\n");

    mtp_cdc_init(0, (uint32_t)USBC_BASE);

    while (1)
    {
        rt_thread_mdelay(1000);
    }

    return 0;
}
