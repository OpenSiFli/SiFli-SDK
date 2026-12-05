/*
 *  Copyright (C) 2006-2015, ARM Limited, All Rights Reserved
 *  SPDX-License-Identifier: Apache-2.0
 */

#if !defined(MBEDTLS_CONFIG_FILE)
#include "mbedtls/config.h"
#else
#include MBEDTLS_CONFIG_FILE
#endif

#include <sys/types.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

#if defined(MBEDTLS_ENTROPY_HARDWARE_ALT)

#include "mbedtls/entropy.h"
#include "mbedtls/platform_util.h"

#if defined(BSP_USING_RTTHREAD) || defined(__RTTHREAD__) || defined(RT_USING_RTTHREAD)
#include <rtthread.h>
#include "bf0_hal.h"
#endif

#if (defined(BSP_USING_RTTHREAD) || defined(__RTTHREAD__) || defined(RT_USING_RTTHREAD)) && \
    defined(HAL_RNG_MODULE_ENABLED) && defined(TRNG) && !defined(SOC_BF0_LCPU)

static struct rt_mutex s_trng_lock;
static volatile uint8_t s_trng_lock_ready;

static int sifli_trng_lock_init(void)
{
    rt_enter_critical();
    if (!s_trng_lock_ready)
    {
        if (rt_mutex_init(&s_trng_lock, "hwtrng", RT_IPC_FLAG_PRIO) == RT_EOK)
            s_trng_lock_ready = 1;
    }
    rt_exit_critical();
    return 0;
}
INIT_PREV_EXPORT(sifli_trng_lock_init);

static int trng_lock_acquire(void)
{
    if (!s_trng_lock_ready)
    {
        sifli_trng_lock_init();
    }
    if (!s_trng_lock_ready)
        return -1;
    return rt_mutex_take(&s_trng_lock, RT_WAITING_FOREVER) == RT_EOK ? 0 : -1;
}

int sifli_hw_trng_bytes(unsigned char *output, size_t len)
{
    if (!output)
        return -1;
    if (len == 0)
        return 0;
    if (trng_lock_acquire() != 0)
        return -1;

    RNG_HandleTypeDef rng;
    memset(&rng, 0, sizeof(rng));
    rng.Instance = TRNG;

    int ok = (HAL_RNG_Init(&rng) == HAL_OK);
    unsigned char *p = output;
    size_t remaining = len;

    while (ok && remaining > 0)
    {
        uint32_t seed = 0;
        uint32_t words[8];
        ok = (HAL_RNG_Generate(&rng, &seed, 1) == HAL_OK) &&
             (HAL_RNG_Generate(&rng, &words[0], 0) == HAL_OK);
        if (ok)
        {
            words[1] = TRNG->RAND_NUM1;
            words[2] = TRNG->RAND_NUM2;
            words[3] = TRNG->RAND_NUM3;
            words[4] = TRNG->RAND_NUM4;
            words[5] = TRNG->RAND_NUM5;
            words[6] = TRNG->RAND_NUM6;
            words[7] = TRNG->RAND_NUM7;
            size_t n = remaining < sizeof(words) ? remaining : sizeof(words);
            memcpy(p, words, n);
            p += n;
            remaining -= n;
        }
        mbedtls_platform_zeroize(&seed, sizeof(seed));
        mbedtls_platform_zeroize(words, sizeof(words));
    }

    HAL_RNG_DeInit(&rng);
    rt_mutex_release(&s_trng_lock);

    if (!ok)
    {
        mbedtls_platform_zeroize(output, len);
        return -1;
    }
    return 0;
}

int mbedtls_hardware_poll(void *data, unsigned char *output, size_t len, size_t *olen)
{
    (void)data;
    if (!olen)
        return MBEDTLS_ERR_ENTROPY_SOURCE_FAILED;
    *olen = 0;
    if (len == 0)
        return 0;
    if (!output)
        return MBEDTLS_ERR_ENTROPY_SOURCE_FAILED;
    if (sifli_hw_trng_bytes(output, len) != 0)
        return MBEDTLS_ERR_ENTROPY_SOURCE_FAILED;
    *olen = len;
    return 0;
}

#else /* Fallback for platforms without hardware TRNG */

static int os_get_random(unsigned char *buf, size_t len)
{
    size_t i, j;
    unsigned long tmp;
    size_t words = (len >> 2) + (((len & 3U) != 0U) ? 1U : 0U);

    for (i = 0; i < words; i++)
    {
        tmp = (unsigned long)rand();
        for (j = 0; j < 4; j++)
        {
            if ((i * 4 + j) < len)
                buf[i * 4 + j] = (unsigned char)(tmp >> (j * 8));
            else
                break;
        }
    }
    return 0;
}

int mbedtls_hardware_poll(void *data, unsigned char *output, size_t len, size_t *olen)
{
    (void)data;
    if (!olen)
        return MBEDTLS_ERR_ENTROPY_SOURCE_FAILED;
    *olen = 0;
    if (len == 0)
        return 0;
    if (!output)
        return MBEDTLS_ERR_ENTROPY_SOURCE_FAILED;
    os_get_random(output, len);
    *olen = len;
    return 0;
}

#endif /* HAL_RNG_MODULE_ENABLED && TRNG */
#endif /* MBEDTLS_ENTROPY_HARDWARE_ALT */
