/*
 * SPDX-FileCopyrightText: 2019-2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef SIFLI_RESAMPLE
#define SIFLI_RESAMPLE 1

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SIFLI_RESAMPLE_TAPS      32u
#define SIFLI_RESAMPLE_HALF_TAPS (SIFLI_RESAMPLE_TAPS / 2u)
#define SIFLI_RESAMPLE_HIST      (SIFLI_RESAMPLE_TAPS - 1u)
#define SIFLI_RESAMPLE_PHASES    32u

typedef struct
{
    float    ratio;
    int16_t *dst;
    uint32_t dst_size;
    uint32_t dst_bytes;
    uint64_t total_src_index;
    uint64_t next_src_index;
    uint32_t src_phase_remainder;
    uint32_t src_samplerate;
    uint32_t dst_samplerate;
    int16_t  last_left;
    int16_t  last_right;
    uint8_t  channels;
    uint64_t total_dst_index;
    uint32_t step_num;
    uint32_t step_den;
    uint32_t step_int;
    uint32_t step_rem;
    uint32_t phase_int;
    uint32_t phase_rem;
    int16_t *table;
    int16_t  history[SIFLI_RESAMPLE_HIST * 2u];
} sifli_resample_t;

uint32_t sifli_resample_process(sifli_resample_t *p, int16_t *src, uint32_t src_bytes, uint8_t is_last_packet);
sifli_resample_t *sifli_resample_open(uint8_t channels, uint32_t src_samplerate, uint32_t dst_samplerate);
int16_t *sifli_resample_get_output(sifli_resample_t *p);
void sifli_resample_close(sifli_resample_t *p);
void *resample_malloc(uint32_t size);
void resample_free(void *p);

#ifdef __cplusplus
}
#endif
#endif
