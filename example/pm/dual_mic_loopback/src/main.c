/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <rtthread.h>
#include <rtdevice.h>
#include <finsh.h>
#include <msh.h>
#include <stdlib.h>
#include <string.h>
#include "bf0_hal.h"
#include <drivers/pm.h>
#include "bf0_pm.h"
#include <drivers/audio.h>
#include "drv_audprc.h"

#if !defined(BSP_USING_BOARD_SF32LB57_CORE_N1) || !defined(BF0_HCPU)
    #error This example requires the Core N1 HCPU board
#endif

#define SAMPLE_RATE_HZ       16000U
#define FRAME_MS             10U
#define DEFAULT_MIC_GAIN_DB  30
#define DAC_GAIN_DB          (-9)
#define SAMPLES              (SAMPLE_RATE_HZ * FRAME_MS / 1000U)
#define BYTES                (SAMPLES * sizeof(int16_t))
#define SLOTS                4U

#define ADC_MASK    ((1U << HAL_AUDCODEC_ADC_CH0) | (1U << HAL_AUDCODEC_ADC_CH1))
#define STREAM(ch)  (1U << (8 + (ch)))
#define PREFILLED           1U
#define PREFILL_TIMEOUT_MS  500

extern void bf0_disable_pll(void);
void n1_audio_board_init(void);

static rt_device_t codec, prc;
static int codec_stream = AUDIO_STREAM_RXandTX | (ADC_MASK << 8) | STREAM(HAL_AUDCODEC_DAC_CH0);
static int prc_stream = AUDIO_STREAM_RXandTX | STREAM(HAL_AUDPRC_RX_CH0) |
                        STREAM(HAL_AUDPRC_RX_CH1) | STREAM(HAL_AUDPRC_TX_CH0);
static struct rt_event prefill;
static struct rt_mutex command_lock;
static volatile rt_bool_t ready;
static rt_bool_t running, closing;
static int8_t mic_gain_db = DEFAULT_MIC_GAIN_DB;
static int16_t fifo[2][SLOTS][SAMPLES];
static unsigned written[2], played;
static rt_bool_t primed;

/** @brief Copy each DMA half before the hardware reuses it. */
static void audio_rx_callback(uint8_t channel, uint8_t *data, rt_size_t size)
{
    if (channel > 1 || !data || size != BYTES)
        return;

    rt_base_t level = rt_hw_interrupt_disable();
    unsigned seq = written[channel]++;
    memcpy(fifo[channel][seq % SLOTS], data, BYTES);
    rt_hw_interrupt_enable(level);
}

/** @brief Mix matching frames, skipping pairs overwritten by the circular FIFO. */
static rt_err_t audio_tx_callback(rt_device_t dev, void *buffer)
{
    (void)dev;
    if (!buffer)
        return -RT_EINVAL;

    int16_t *out = buffer;
    rt_base_t level = rt_hw_interrupt_disable();
    unsigned n0 = written[0] - played, n1 = written[1] - played;
    unsigned available = n0 < n1 ? n0 : n1;
    unsigned newest = n0 > n1 ? n0 : n1;
    unsigned skip = newest > SLOTS ? newest - SLOTS : 0;
    if (available < skip + (primed ? 1U : 2U))
    {
        memset(out, 0, BYTES);
    }
    else
    {
        played += skip;
        unsigned slot = played++ % SLOTS;
        for (unsigned i = 0; i < SAMPLES; i++)
            out[i] = (int16_t)(((int32_t)fifo[0][slot][i] + fifo[1][slot][i]) / 2);
        if (!primed)
        {
            primed = RT_TRUE;
            rt_event_send(&prefill, PREFILLED);
        }
    }
    rt_hw_interrupt_enable(level);
    return RT_EOK;
}

/** @brief Route two mono ADC inputs and one mono DAC output at the same rate. */
static rt_err_t configure_audio(void)
{
    struct rt_audio_caps caps = {0};
    struct rt_audio_caps mixer = {0};
    struct rt_audio_sr_convert rate = {0};
    caps.udata.config.channels = 1;
    caps.udata.config.samplerate = SAMPLE_RATE_HZ;
    caps.udata.config.samplefmt = 16;
    rate.channel = 1;
    rate.source_sr = rate.dest_sr = SAMPLE_RATE_HZ;

#define CONTROL(device, cmd, arg) do { if (rt_device_control(device, cmd, arg)) return -RT_ERROR; } while (0)
    CONTROL(codec, RT_DEVICE_CTRL_RESUME, RT_NULL);
    CONTROL(prc, RT_DEVICE_CTRL_RESUME, RT_NULL);
    caps.main_type = AUDIO_TYPE_INPUT;
    caps.sub_type = ADC_MASK;
    CONTROL(codec, AUDIO_CTL_SETINPUT, (void *)AUDPRC_RX_FROM_CODEC);
    CONTROL(codec, AUDIO_CTL_CONFIGURE, &caps);
    CONTROL(prc, AUDIO_CTL_SETINPUT, (void *)AUDPRC_RX_FROM_CODEC);
    for (unsigned ch = 0; ch < 2; ch++)
    {
        caps.sub_type = ch;
        CONTROL(prc, AUDIO_CTL_CONFIGURE, &caps);
    }

    caps.main_type = AUDIO_TYPE_OUTPUT;
    caps.sub_type = 1U << HAL_AUDCODEC_DAC_CH0;
    CONTROL(codec, AUDIO_CTL_SETOUTPUT, (void *)AUDPRC_TX_TO_CODEC);
    CONTROL(codec, AUDIO_CTL_CONFIGURE, &caps);
    CONTROL(prc, AUDIO_CTL_SETOUTPUT, (void *)AUDPRC_TX_TO_CODEC);
    CONTROL(prc, AUDIO_CTL_OUTPUTSRC, &rate);
    mixer.main_type = AUDIO_TYPE_SELECTOR;
    mixer.sub_type = 0xff;
    mixer.udata.value = 0x5050;
    CONTROL(prc, AUDIO_CTL_CONFIGURE, &mixer);
    mixer.main_type = AUDIO_TYPE_MIXER;
    CONTROL(prc, AUDIO_CTL_CONFIGURE, &mixer);
    caps.sub_type = HAL_AUDPRC_TX_CH0;
    CONTROL(prc, AUDIO_CTL_CONFIGURE, &caps);
    /* The codec expects volume in 0.5 dB units. */
    CONTROL(codec, AUDIO_CTL_SETVOLUME, (void *)(DAC_GAIN_DB * 2));
    CONTROL(codec, AUDIO_CTL_MUTE, (void *)1);
#undef CONTROL
    return RT_EOK;
}

/** @brief Release clocks only after device initialization or shutdown. */
static void audio_idle(void)
{
    bf0_disable_pll();
    HAL_RCC_DisableModule(RCC_MOD_AUDPRC);
    HAL_RCC_DisableModule(RCC_MOD_AUDCODEC);
    pm_scenario_stop(PM_SCENARIO_AUDIO);
}

static rt_bool_t prc_started, codec_started;

/** @brief Start both inputs and unmute the DAC from thread context after prefill. */
static rt_err_t audio_start_streams(void)
{
    /* A late notification from a timed-out start must not unmute the next one. */
    rt_event_control(&prefill, RT_IPC_CMD_RESET, RT_NULL);
    written[0] = written[1] = played = 0;
    primed = RT_FALSE;
    HAL_RCC_EnableModule(RCC_MOD_AUDCODEC);
    HAL_RCC_EnableModule(RCC_MOD_AUDPRC);
    if (rt_device_open(prc, RT_DEVICE_OFLAG_RDWR))
        return -RT_ERROR;
    if (rt_device_open(codec, RT_DEVICE_OFLAG_WRONLY) || configure_audio() ||
            rt_device_set_tx_complete(prc, audio_tx_callback))
        return -RT_ERROR;
    rt_device_set_audprc_dma_rx_callback(audio_rx_callback);
    codec_started = RT_TRUE;
    if (rt_device_control(codec, AUDIO_CTL_START, &codec_stream) || Set_mic_gain(mic_gain_db))
        return -RT_ERROR;
    prc_started = RT_TRUE;
    rt_err_t ret = rt_device_control(prc, AUDIO_CTL_START, &prc_stream);
    if (ret != RT_EOK)
        return ret;
    ret = rt_event_recv(&prefill, PREFILLED, RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR,
                        rt_tick_from_millisecond(PREFILL_TIMEOUT_MS), RT_NULL);
    if (ret != RT_EOK)
        return ret;
    return rt_device_control(codec, AUDIO_CTL_MUTE, RT_NULL);
}

/** @brief Stop DMA before releasing the stream buffers and clocks. */
static rt_err_t audio_off(void)
{
    if (!running && !closing)
        return RT_EOK;
    running = RT_FALSE;
    closing = RT_TRUE;
    if (codec_started && primed)
        rt_device_control(codec, AUDIO_CTL_MUTE, (void *)1);
    if (prc_started && !rt_device_control(prc, AUDIO_CTL_STOP, &prc_stream))
        prc_started = RT_FALSE;
    if (codec_started && !rt_device_control(codec, AUDIO_CTL_STOP, &codec_stream))
        codec_started = RT_FALSE;
    if (prc_started || codec_started)
        return -RT_EBUSY;
    rt_device_set_audprc_dma_rx_callback(RT_NULL);
    if (prc->ref_count)
    {
        rt_device_set_tx_complete(prc, RT_NULL);
        if (rt_device_control(prc, AUDIO_CTL_SHUTDOWN, RT_NULL) || rt_device_close(prc))
            return -RT_ERROR;
    }
    if (codec->ref_count && (rt_device_control(codec, AUDIO_CTL_SHUTDOWN, RT_NULL) || rt_device_close(codec)))
        return -RT_ERROR;
    audio_idle();
    closing = RT_FALSE;
    return RT_EOK;
}

/** @brief Start loopback or roll back a partial start before accepting another run. */
static rt_err_t audio_run(void)
{
    if (running)
        return RT_EOK;
    if (closing)
        return -RT_EBUSY;
    rt_err_t ret = pm_scenario_start(PM_SCENARIO_AUDIO);
    if (ret != RT_EOK)
        return ret;

    ret = audio_start_streams();
    if (ret == RT_EOK)
        running = RT_TRUE;
    else
    {
        closing = RT_TRUE;
        rt_err_t cleanup = audio_off();
        if (cleanup != RT_EOK)
            return cleanup;
    }
    return ret;
}

/** @brief Initialize the devices and leave loopback off until the first command. */
int main(void)
{
    char cmd[] = "freq_scale 0";
    if (msh_exec(cmd, sizeof(cmd) - 1) != RT_EOK)
        rt_kprintf("Failed to disable idle frequency scaling\n");

    rt_pm_request(PM_SLEEP_MODE_IDLE);
    /* Keep the active run mode high when the audio scenario ends. */
    if (pm_scenario_start(PM_SCENARIO_APP) != RT_EOK)
        return -RT_ERROR;
    n1_audio_board_init();
    prc = rt_device_find("audprc");
    codec = rt_device_find("audcodec");
    if (!prc || !codec || pm_scenario_start(PM_SCENARIO_AUDIO) != RT_EOK)
        return -RT_ERROR;
    if (rt_device_init(prc) || rt_device_init(codec) ||
            rt_event_init(&prefill, "prefill", RT_IPC_FLAG_FIFO) ||
            rt_mutex_init(&command_lock, "audio", RT_IPC_FLAG_PRIO))
    {
        audio_idle();
        return -RT_ERROR;
    }
    audio_idle();
    ready = RT_TRUE;
    return RT_EOK;
}

/** @brief Apply gain immediately when running, or save it for the next start. */
static int mic_gain(int argc, char **argv)
{
    if (argc == 2)
    {
        rt_kprintf("MIC target: %d dB\n", (int)mic_gain_db);
        return RT_EOK;
    }
    if (argc == 3)
    {
        char *end;
        const char *arg = argv[2];
        const char *digits = arg + (*arg == '+' || *arg == '-');
        long db = strtol(arg, &end, 10);
        if (*digits >= '0' && *digits <= '9' && !*end && db >= -60 && db <= 30)
        {
            if (running && Set_mic_gain((int8_t)db))
                return -RT_ERROR;
            mic_gain_db = (int8_t)db;
            return RT_EOK;
        }
    }
    rt_kprintf("Usage: audio_pm gain [-60..30] (integer dB)\n");
    return -RT_EINVAL;
}

/** @brief Control loopback and microphone gain from the serial console. */
static int audio_pm(int argc, char **argv)
{
    if (!ready || rt_mutex_take(&command_lock, 0) != RT_EOK)
        return -RT_EBUSY;

    rt_err_t ret = -RT_EINVAL;
    if (argc >= 2 && !rt_strcasecmp(argv[1], "gain"))
        ret = mic_gain(argc, argv);
    else if (argc == 2 && !rt_strcasecmp(argv[1], "run"))
        ret = audio_run();
    else if (argc == 2 && !rt_strcasecmp(argv[1], "off"))
        ret = audio_off();

    rt_mutex_release(&command_lock);
    return ret;
}
MSH_CMD_EXPORT(audio_pm, Dual microphone loopback: run or off or gain [dB]);