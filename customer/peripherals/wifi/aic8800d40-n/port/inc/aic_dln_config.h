/*
 * Copyright (C) 2018-2026 AICSemi Ltd.
 *
 * All Rights Reserved
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef AIC_DLN_CONFIG_H
#define AIC_DLN_CONFIG_H
#include <stdint.h>
/* Board RF calibration inputs; DLN is 2.4 GHz only. Values in dBm / offset
 * units follow the supplied DLN userconfig. Calibrated offsets default off. */
struct aic_dln_rf_config
{
    uint8_t level_enable;
    int8_t legacy[12];
    int8_t ht[10];
    int8_t he[12];
    uint8_t adjustment_enable;
    int8_t adjustment[3];
    uint8_t offset_enable;
    int8_t offset[3][3];
};
extern const struct aic_dln_rf_config aic_dln_rf;
#endif
