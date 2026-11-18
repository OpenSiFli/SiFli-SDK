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

#ifndef _WIFI_IF_H_
#define _WIFI_IF_H_

#include <rtthread.h>

enum wifi_sdio_num_flag
{
    WIFI_SDIO_SDHCI1,
    WIFI_SDIO_SDHCI2,
    WIFI_SDIO_LINE,
    WIFI_SDIO_LINE2
};
int wifi_if_sdio_init(void);
void wifi_if_sdio_exit(void);

int wifi_if_sdio_suspend(void);
int wifi_if_sdio_resume(void);

rt_err_t wifi_open(void);
void wifi_close(void);
void wifi_if_power_on(void);
void wifi_if_power_off(void);
/* Pulse the wake pin only (no sdio rebuild). Used to wake the module out of
   LIGHT sleep, where the sdio link is kept. For DEEP sleep use wifi_if_sdio_resume(). */
void wifi_if_wakeup(void);

/* Standalone re-detection: re-enumerate the SDIO card (callable on cold boot or after OTA). */
int wifi_if_sdio_detect(void);
/* Start timer-based detection polling: call wifi_if_sdio_detect() periodically until the card is found or timeout.
 * delay_sec is the OTA flash-erase/decompress settle time in seconds, derived from the bin size. */
void wifi_if_sdio_detect_poll_start(uint32_t delay_sec);

#endif /* _WIFI_IF_H_ */
