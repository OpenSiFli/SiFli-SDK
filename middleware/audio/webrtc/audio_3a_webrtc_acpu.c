/*
 * SPDX-FileCopyrightText: 2020-2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <rtthread.h>
#include <string.h>
#include <stdlib.h>
#include "acpu_ctrl.h"
#include "audio_3a_webrtc.h"

void acpu_printf(const char *fmt, ...);

void *acpu_call_hcpu_malloc(uint32_t size);
void acpu_call_hcpu_free(void *p);

#define g_cngMode   AecmFalse
#define g_echoMode  kSpeakerphone
#define minLevel    0
#define maxLevel    255
#define ulagcMode   kAgcModeFixedDigital
#define dlagcMode   kAgcModeFixedDigital
#define aec_delay   10

#define g_ul_agc_compression_gain_db        18
#define g_ul_agc_target_level_dbfs          3
#define g_ul_agc_thrhold                    14
#define g_dl_agc_target_level_dbfs          6
#define g_dl_agc_compression_gain_db        10
#define g_dl_agc_thrhold                    14

static NsxHandle *pNS_inst;
static void      *aecmInst;
static void      *agcInst;
static void      *dwlink_agcInst;

int acpu_webrtc_open(uint32_t samplerate)
{
    uint8_t nMode = ANS_HIGH_LEVEL;
    AecmConfig config;
    WebRtcAgcConfig agcConfig;
    int ret = -1;
    do
    {
        pNS_inst = WebRtcNsx_Create();
        if (!pNS_inst)
        {
            break;
        }

        WebRtcNsx_Init(pNS_inst, samplerate);
        WebRtcNsx_set_policy(pNS_inst, nMode);

        aecmInst = WebRtcAecm_Create();
        if (!aecmInst)
        {
            break;
        }

        config.cngMode = g_cngMode;
        config.echoMode = g_echoMode;

        WebRtcAecm_Init(aecmInst, samplerate);
        WebRtcAecm_set_config(aecmInst, config);

        agcConfig.compressionGaindB = g_ul_agc_compression_gain_db;
        agcConfig.limiterEnable = 1;
        agcConfig.targetLevelDbfs = g_ul_agc_target_level_dbfs;
        agcConfig.thrhold = g_ul_agc_thrhold;

        agcInst = WebRtcAgc_Create();
        if (!agcInst)
        {
            break;
        }

        WebRtcAgc_Init(agcInst, minLevel, maxLevel, ulagcMode, samplerate);
        WebRtcAgc_set_config(agcInst, agcConfig);

        agcConfig.compressionGaindB = g_dl_agc_compression_gain_db;
        agcConfig.limiterEnable = 1;
        agcConfig.targetLevelDbfs = g_dl_agc_target_level_dbfs;
        agcConfig.thrhold = g_dl_agc_thrhold;
#if WEBRTC_DOWNLINK_IN_ACPU
        dwlink_agcInst = WebRtcAgc_Create();
        if (!dwlink_agcInst)
        {
            break;
        }

        WebRtcAgc_Init(dwlink_agcInst, minLevel, maxLevel, dlagcMode, samplerate);
        WebRtcAgc_set_config(dwlink_agcInst, agcConfig);
#endif
        ret = 0;
    }
    while (0);

    if (ret < 0)
    {
        acpu_printf("acpu webrtc open error\n");
        acpu_webrtc_close();
    }

    return ret;
}

int acpu_webrtc_close(void)
{
    if (pNS_inst)
    {
        WebRtcNsx_Free(pNS_inst);
        pNS_inst = NULL;
    }

    if (aecmInst)
    {
        WebRtcAecm_Free(aecmInst);
        aecmInst = NULL;
    }

    if (agcInst)
    {
        WebRtcAgc_Free(agcInst);
        agcInst = NULL;
    }
#if WEBRTC_DOWNLINK_IN_ACPU
    if (dwlink_agcInst)
    {
        WebRtcAgc_Free(dwlink_agcInst);
        dwlink_agcInst = NULL;
    }
#endif
    return 0;
}

int acpu_webrtc_downlink(int16_t spframe[160], int16_t outframe[160], uint32_t samplerate)
{
    int32_t micLevelIn = 0;
    int32_t micLevelOut = 0;
    uint8_t saturationWarning;
    uint16_t u16_frame_len = 80;
    int16_t *spframe_p[1] = {&spframe[0]};
    int16_t *outframe_p[1] = {&outframe[0]};

    if (16000 <= samplerate)
    {
        u16_frame_len = 160;
    }

    WebRtcAgc_Process(agcInst, (const int16_t *const *)spframe_p, 1, u16_frame_len, (int16_t *const *)outframe_p, micLevelIn, &micLevelOut, 0, &saturationWarning);

    return 0;
}

static void audio_ans_proc(NsxHandle *p_ns_inst, int16_t spframe[160], int16_t outframe[160])
{
    int16_t *spframe_p[1] = {&spframe[0]};
    int16_t *outframe_p[1] = {&outframe[0]};
    WebRtcNsx_Process(p_ns_inst, (const int16_t *const *)spframe_p, 1, outframe_p);
}

static void audio_aec_proc(void *aecmInst, aec_input_para_t *pt_input_para, uint16_t samplerate)
{
    uint16_t u16_frame_len = 80;

    if (16000 <= samplerate)
    {
        u16_frame_len = 160;
    }

    WebRtcAecm_Process(aecmInst, pt_input_para->nearframe, pt_input_para->nearframe_clean, pt_input_para->outframe, u16_frame_len, aec_delay);
}

void audio_agc_proc(void *agcInst, int16_t spframe[160], int16_t outframe[160], uint16_t samplerate)
{
    int32_t micLevelIn = 0;
    int32_t micLevelOut = 0;
    uint8_t saturationWarning;
    uint16_t u16_frame_len = 80;
    int16_t *spframe_p[1] = {&spframe[0]};
    int16_t *outframe_p[1] = {&outframe[0]};

    if (16000 <= samplerate)
    {
        u16_frame_len = 160;
    }

    WebRtcAgc_Process(agcInst, (const int16_t *const *)spframe_p, 1, u16_frame_len, (int16_t *const *)outframe_p, micLevelIn, &micLevelOut, 0, &saturationWarning);
}

#define SWAP_IN_OUT()  do {temp = in; in = out; out = temp;} while(0)

int acpu_webrtc_uplink(acpu_webrtc_uplink_parameter_t *uplink)
{
    int16_t  *in = uplink->in;
    int16_t  *out = uplink->out;
    int16_t  *temp;
    int16_t  *out_old = uplink->out;

    WebRtcAecm_BufferFarend(aecmInst, (const int16_t *)uplink->far_ref, uplink->frame_len / 2);

    if (!uplink->ans1_disabled)
    {
        audio_ans_proc(pNS_inst, in, out);
    }
    else
    {
        SWAP_IN_OUT();
    }

    SWAP_IN_OUT();

    if (uplink->is_far_putted && uplink->aecm_enable)
    {
        aec_input_para_t input_para;
        input_para.nearframe = in;
        input_para.nearframe_clean = NULL;
        input_para.outframe = out;
        audio_aec_proc(aecmInst, &input_para, uplink->samplerate);
    }
    else
    {
        SWAP_IN_OUT();
    }

    SWAP_IN_OUT();

    if (uplink->uplink_agc_enable && !uplink->disable_uplink_agc)
    {
        audio_agc_proc(agcInst, in, out, uplink->samplerate);
    }
    else
    {
        SWAP_IN_OUT();
    }
    if (out == out_old)
    {
        return 1;
    }

    return 0;
}

