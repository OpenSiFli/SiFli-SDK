/*
 * SPDX-FileCopyrightText: 2019-2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <rtthread.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include <audio_mem.h>
#include "sifli_resample.h"

#define SIFLI_RESAMPLE_PI           3.14159265358979323846f
#define SIFLI_RESAMPLE_KAISER_BETA  6.5f

static uint32_t resample_gcd(uint32_t a, uint32_t b)
{
    while (b != 0u)
    {
        uint32_t t = a % b;
        a = b;
        b = t;
    }
    return a ? a : 1u;
}

static float resample_bessel_i0(float x)
{
    float sum = 1.0f;
    float term = 1.0f;
    float half = 0.5f * x;
    for (int k = 1; k <= 20; k++)
    {
        float f = half / (float)k;
        term *= f * f;
        sum += term;
        if (term < 1e-8f * sum)
            break;
    }
    return sum;
}

static int16_t resample_clamp16(int32_t v)
{
    if (v > 32767)
        return 32767;
    if (v < -32768)
        return -32768;
    return (int16_t)v;
}

static int resample_build_table(sifli_resample_t *p)
{
    uint32_t rows = SIFLI_RESAMPLE_PHASES + 1u;
    uint32_t count = rows * SIFLI_RESAMPLE_TAPS;
    int16_t *table = (int16_t *)audio_mem_malloc(count * sizeof(int16_t));
    if (!table)
        return -1;

    float fc;
    if (p->dst_samplerate < p->src_samplerate)
    {
        fc = 0.90f * ((float)p->dst_samplerate / (float)p->src_samplerate);
    }
    else
    {
        fc = 0.92f;
    }

    float inv_i0 = 1.0f / resample_bessel_i0(SIFLI_RESAMPLE_KAISER_BETA);
    float raw[SIFLI_RESAMPLE_TAPS];

    for (uint32_t ph = 0u; ph < rows; ph++)
    {
        float frac = (float)ph / (float)SIFLI_RESAMPLE_PHASES;
        float sum = 0.0f;

        for (uint32_t n = 0u; n < SIFLI_RESAMPLE_TAPS; n++)
        {
            float d = ((float)n - (float)(SIFLI_RESAMPLE_HALF_TAPS - 1u)) - frac;
            float u = d / (float)SIFLI_RESAMPLE_HALF_TAPS;
            float w = 0.0f;
            float u2 = u * u;
            if (u2 < 1.0f)
            {
                w = resample_bessel_i0(SIFLI_RESAMPLE_KAISER_BETA * sqrtf(1.0f - u2)) * inv_i0;
            }
            else if (u2 <= 1.00001f)
            {
                w = inv_i0;
            }

            float x = fc * d;
            float s;
            if (x > -1e-6f && x < 1e-6f)
            {
                s = 1.0f;
            }
            else
            {
                float px = SIFLI_RESAMPLE_PI * x;
                s = sinf(px) / px;
            }

            float h = fc * s * w;
            raw[n] = h;
            sum += h;
        }

        float scale = (sum > 1e-6f) ? (32768.0f / sum) : 0.0f;
        int16_t *row = table + ph * SIFLI_RESAMPLE_TAPS;
        int32_t qsum = 0;

        for (uint32_t n = 0u; n < SIFLI_RESAMPLE_TAPS; n++)
        {
            float v = raw[n] * scale;
            int32_t q = (v >= 0.0f) ? (int32_t)(v + 0.5f) : (int32_t)(v - 0.5f);
            if (q > 32767)
                q = 32767;
            else if (q < -32768)
                q = -32768;
            row[n] = (int16_t)q;
            qsum += q;
        }

        /* Absorb rounding residual into the center tap for exact unity DC gain. */
        int32_t diff = 32768 - qsum;
        uint32_t center = (ph * 2u >= SIFLI_RESAMPLE_PHASES) ? SIFLI_RESAMPLE_HALF_TAPS : (SIFLI_RESAMPLE_HALF_TAPS - 1u);
        int32_t adj = (int32_t)row[center] + diff;
        if (adj >= -32768 && adj <= 32767)
        {
            row[center] = (int16_t)adj;
        }
    }

    p->table = table;
    return 0;
}

static uint32_t resample_process_frames(sifli_resample_t *p, const int16_t *src,
                                        uint32_t frames, int16_t *dst, uint32_t max_out_frames)
{
    uint32_t out_frames = 0u;
    uint8_t ch = p->channels;
    const int16_t *hist = p->history;

    while (p->phase_int < frames && out_frames < max_out_frames)
    {
        uint32_t pos = p->phase_int;
        uint64_t scaled = ((uint64_t)p->phase_rem * ((uint64_t)SIFLI_RESAMPLE_PHASES << 15)) / p->step_den;
        uint32_t ph = (uint32_t)(scaled >> 15);
        int32_t frac = (int32_t)(scaled & 0x7FFFu);
        if (ph >= SIFLI_RESAMPLE_PHASES)
        {
            ph = SIFLI_RESAMPLE_PHASES - 1u;
            frac = 32768;
        }

        const int16_t *t0 = p->table + ph * SIFLI_RESAMPLE_TAPS;
        const int16_t *t1 = t0 + SIFLI_RESAMPLE_TAPS;

        if (ch == 1u)
        {
            int64_t acc0 = 0;
            int64_t acc1 = 0;

            if (pos >= SIFLI_RESAMPLE_HIST)
            {
                const int16_t *s = src + (pos - SIFLI_RESAMPLE_HIST);
                if (frac == 0)
                {
                    for (uint32_t n = 0u; n < SIFLI_RESAMPLE_TAPS; n++)
                        acc0 += (int64_t)s[n] * (int64_t)t0[n];
                }
                else
                {
                    for (uint32_t n = 0u; n < SIFLI_RESAMPLE_TAPS; n++)
                    {
                        int64_t sample = (int64_t)s[n];
                        acc0 += sample * (int64_t)t0[n];
                        acc1 += sample * (int64_t)t1[n];
                    }
                }
            }
            else
            {
                uint32_t from_hist = SIFLI_RESAMPLE_HIST - pos;
                const int16_t *h = hist + pos;
                uint32_t n = 0u;
                if (frac == 0)
                {
                    for (; n < from_hist; n++)
                        acc0 += (int64_t)h[n] * (int64_t)t0[n];
                    for (uint32_t k = 0u; n < SIFLI_RESAMPLE_TAPS; n++, k++)
                        acc0 += (int64_t)src[k] * (int64_t)t0[n];
                }
                else
                {
                    for (; n < from_hist; n++)
                    {
                        int64_t sample = (int64_t)h[n];
                        acc0 += sample * (int64_t)t0[n];
                        acc1 += sample * (int64_t)t1[n];
                    }
                    for (uint32_t k = 0u; n < SIFLI_RESAMPLE_TAPS; n++, k++)
                    {
                        int64_t sample = (int64_t)src[k];
                        acc0 += sample * (int64_t)t0[n];
                        acc1 += sample * (int64_t)t1[n];
                    }
                }
            }

            int64_t acc = (frac == 0)
                              ? acc0
                              : (acc0 + (((acc1 - acc0) * (int64_t)frac) >> 15));
            *dst++ = resample_clamp16((int32_t)((acc + 16384) >> 15));
        }
        else
        {
            int64_t acc0_l = 0, acc0_r = 0;
            int64_t acc1_l = 0, acc1_r = 0;

            if (pos >= SIFLI_RESAMPLE_HIST)
            {
                const int16_t *s = src + ((pos - SIFLI_RESAMPLE_HIST) * 2u);
                if (frac == 0)
                {
                    for (uint32_t n = 0u; n < SIFLI_RESAMPLE_TAPS; n++)
                    {
                        int64_t c0 = (int64_t)t0[n];
                        acc0_l += (int64_t)s[n * 2u] * c0;
                        acc0_r += (int64_t)s[n * 2u + 1u] * c0;
                    }
                }
                else
                {
                    for (uint32_t n = 0u; n < SIFLI_RESAMPLE_TAPS; n++)
                    {
                        int64_t sl = (int64_t)s[n * 2u];
                        int64_t sr = (int64_t)s[n * 2u + 1u];
                        int64_t c0 = (int64_t)t0[n];
                        int64_t c1 = (int64_t)t1[n];
                        acc0_l += sl * c0;
                        acc0_r += sr * c0;
                        acc1_l += sl * c1;
                        acc1_r += sr * c1;
                    }
                }
            }
            else
            {
                uint32_t from_hist = SIFLI_RESAMPLE_HIST - pos;
                const int16_t *h = hist + (pos * 2u);
                uint32_t n = 0u;
                if (frac == 0)
                {
                    for (; n < from_hist; n++)
                    {
                        int64_t c0 = (int64_t)t0[n];
                        acc0_l += (int64_t)h[n * 2u] * c0;
                        acc0_r += (int64_t)h[n * 2u + 1u] * c0;
                    }
                    for (uint32_t k = 0u; n < SIFLI_RESAMPLE_TAPS; n++, k++)
                    {
                        int64_t c0 = (int64_t)t0[n];
                        acc0_l += (int64_t)src[k * 2u] * c0;
                        acc0_r += (int64_t)src[k * 2u + 1u] * c0;
                    }
                }
                else
                {
                    for (; n < from_hist; n++)
                    {
                        int64_t sl = (int64_t)h[n * 2u];
                        int64_t sr = (int64_t)h[n * 2u + 1u];
                        int64_t c0 = (int64_t)t0[n];
                        int64_t c1 = (int64_t)t1[n];
                        acc0_l += sl * c0;
                        acc0_r += sr * c0;
                        acc1_l += sl * c1;
                        acc1_r += sr * c1;
                    }
                    for (uint32_t k = 0u; n < SIFLI_RESAMPLE_TAPS; n++, k++)
                    {
                        int64_t sl = (int64_t)src[k * 2u];
                        int64_t sr = (int64_t)src[k * 2u + 1u];
                        int64_t c0 = (int64_t)t0[n];
                        int64_t c1 = (int64_t)t1[n];
                        acc0_l += sl * c0;
                        acc0_r += sr * c0;
                        acc1_l += sl * c1;
                        acc1_r += sr * c1;
                    }
                }
            }

            int64_t acc_l = (frac == 0)
                                ? acc0_l
                                : (acc0_l + (((acc1_l - acc0_l) * (int64_t)frac) >> 15));
            int64_t acc_r = (frac == 0)
                                ? acc0_r
                                : (acc0_r + (((acc1_r - acc0_r) * (int64_t)frac) >> 15));
            *dst++ = resample_clamp16((int32_t)((acc_l + 16384) >> 15));
            *dst++ = resample_clamp16((int32_t)((acc_r + 16384) >> 15));
        }

        out_frames++;
        p->phase_int += p->step_int;
        if (p->phase_rem >= (p->step_den - p->step_rem))
        {
            p->phase_rem -= (p->step_den - p->step_rem);
            p->phase_int++;
        }
        else
        {
            p->phase_rem += p->step_rem;
        }
    }

    uint32_t consumed = (p->phase_int < frames) ? p->phase_int : frames;
    p->phase_int -= consumed;

    if (consumed >= SIFLI_RESAMPLE_HIST)
    {
        memcpy(p->history, src + ((consumed - SIFLI_RESAMPLE_HIST) * ch),
               SIFLI_RESAMPLE_HIST * ch * sizeof(int16_t));
    }
    else if (consumed > 0u)
    {
        uint32_t keep = SIFLI_RESAMPLE_HIST - consumed;
        memmove(p->history, p->history + (consumed * ch), keep * ch * sizeof(int16_t));
        memcpy(p->history + (keep * ch), src, consumed * ch * sizeof(int16_t));
    }

    if (consumed > 0u)
    {
        if (ch == 1u)
        {
            p->last_left = src[consumed - 1u];
        }
        else
        {
            p->last_left = src[(consumed - 1u) * 2u];
            p->last_right = src[(consumed - 1u) * 2u + 1u];
        }
    }

    p->total_src_index += consumed;
    p->total_dst_index += out_frames;
    return out_frames;
}

void *resample_malloc(uint32_t size)
{
    return audio_mem_malloc(size);
}

void resample_free(void *p)
{
    if (p)
    {
        audio_mem_free(p);
    }
}

sifli_resample_t *sifli_resample_open(uint8_t channels, uint32_t src_samplerate, uint32_t dst_samplerate)
{
    if ((channels != 1u && channels != 2u) || src_samplerate == 0u || dst_samplerate == 0u)
        return NULL;

    sifli_resample_t *p = (sifli_resample_t *)audio_mem_malloc(sizeof(sifli_resample_t));
    if (!p)
        return NULL;

    memset(p, 0, sizeof(sifli_resample_t));
    p->src_samplerate = src_samplerate;
    p->channels = channels;
    p->dst_samplerate = dst_samplerate;
    p->ratio = (float)dst_samplerate / (float)src_samplerate;

    uint32_t g = resample_gcd(src_samplerate, dst_samplerate);
    p->step_num = src_samplerate / g;
    p->step_den = dst_samplerate / g;
    p->step_int = p->step_num / p->step_den;
    p->step_rem = p->step_num % p->step_den;

    uint32_t init_frames = 512u;
    p->dst_size = init_frames * channels * sizeof(int16_t);
    p->dst = (int16_t *)audio_mem_malloc(p->dst_size);
    if (!p->dst)
    {
        audio_mem_free(p);
        return NULL;
    }

    if (src_samplerate != dst_samplerate)
    {
        if (resample_build_table(p) != 0)
        {
            audio_mem_free(p->dst);
            audio_mem_free(p);
            return NULL;
        }
    }

    return p;
}

int16_t *sifli_resample_get_output(sifli_resample_t *p)
{
    if (p)
        return p->dst;
    return NULL;
}

void sifli_resample_close(sifli_resample_t *p)
{
    if (p)
    {
        if (p->table)
        {
            audio_mem_free(p->table);
        }
        if (p->dst)
        {
            audio_mem_free(p->dst);
        }
        audio_mem_free(p);
    }
}

uint32_t sifli_resample_process(sifli_resample_t *p, int16_t *src, uint32_t src_bytes, uint8_t is_last_packet)
{
    if (!p)
        return 0u;

    uint32_t frame_bytes = (uint32_t)p->channels * sizeof(int16_t);
    if (frame_bytes == 0u || (!src && src_bytes > 0u))
    {
        p->dst_bytes = 0u;
        return 0u;
    }

    uint32_t src_frames = src_bytes / frame_bytes;

    if (p->src_samplerate == p->dst_samplerate)
    {
        uint32_t copy_bytes = src_frames * frame_bytes;
        if (copy_bytes > p->dst_size)
        {
            int16_t *grown = (int16_t *)audio_mem_malloc(copy_bytes);
            if (!grown)
            {
                p->dst_bytes = 0u;
                return 0u;
            }
            audio_mem_free(p->dst);
            p->dst = grown;
            p->dst_size = copy_bytes;
        }
        if (copy_bytes > 0u)
        {
            memcpy(p->dst, src, copy_bytes);
        }
        p->total_src_index += src_frames;
        p->total_dst_index += src_frames;
        p->dst_bytes = copy_bytes;
        return copy_bytes;
    }

    uint64_t total_in = (uint64_t)src_frames + (is_last_packet ? SIFLI_RESAMPLE_HALF_TAPS : 0u);
    uint64_t max_out64 = ((total_in * p->dst_samplerate + p->src_samplerate - 1u) / p->src_samplerate) + 4u;
    if (max_out64 > (UINT32_MAX / frame_bytes))
    {
        p->dst_bytes = 0u;
        return 0u;
    }
    uint32_t max_out_frames = (uint32_t)max_out64;
    uint32_t need_bytes = max_out_frames * frame_bytes;
    if (need_bytes > p->dst_size)
    {
        int16_t *grown = (int16_t *)audio_mem_malloc(need_bytes);
        if (!grown)
        {
            p->dst_bytes = 0u;
            return 0u;
        }
        audio_mem_free(p->dst);
        p->dst = grown;
        p->dst_size = need_bytes;
    }

    uint32_t out_frames = 0u;
    if (src_frames > 0u)
    {
        out_frames = resample_process_frames(p, src, src_frames, p->dst, max_out_frames);
    }

    if (is_last_packet && out_frames < max_out_frames)
    {
        int16_t tail_zeros[SIFLI_RESAMPLE_HALF_TAPS * 2u];
        memset(tail_zeros, 0, sizeof(tail_zeros));
        out_frames += resample_process_frames(p, tail_zeros, SIFLI_RESAMPLE_HALF_TAPS,
                                              p->dst + (out_frames * p->channels),
                                              max_out_frames - out_frames);
    }

    p->dst_bytes = out_frames * frame_bytes;
    return p->dst_bytes;
}
