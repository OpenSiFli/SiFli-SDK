/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <rtthread.h>
#ifdef RT_USING_SYSTEM_WORKQUEUE
#include "ipc/workqueue.h"
#include <string.h>

#include "audioproc.h"
#define DBG_TAG           "audio"
#define DBG_LVL           AUDIO_DBG_LVL
#include "log.h"

#include "audio_bt_voice_sco_stat.h"

#define SCO_STAT_DEFAULT_REPORT_INTERVAL_S  3U
#define SCO_STAT_MAX_CONNECTIONS            3U

typedef struct
{
    uint32_t report_interval_s;
    uint16_t sco_handle;
    uint8_t codec_id;
    uint8_t sco_interval_slots;
    uint8_t active;
    uint8_t stopping;
    rt_tick_t report_ticks;
    rt_tick_t last_snapshot_tick;
    struct rt_work work;
    audio_bt_voice_sco_stat_snapshot_cb_t snapshot_cb;
    void *user_data;
} audio_bt_voice_sco_stat_t;

static audio_bt_voice_sco_stat_t s_sco_stat[SCO_STAT_MAX_CONNECTIONS];
/* Kept for reuse across connection lifetimes. */
static struct rt_workqueue *s_sco_stat_queue;

static void audio_bt_voice_sco_stat_report(audio_bt_voice_sco_stat_t *stat);

static void audio_bt_voice_sco_stat_work_cb(struct rt_work *work, void *parameter)
{
    audio_bt_voice_sco_stat_t *stat = (audio_bt_voice_sco_stat_t *)parameter;

    (void)work;
    if (stat->active && !stat->stopping)
    {
        audio_bt_voice_sco_stat_report(stat);
    }
    rt_enter_critical();
    if (stat->active && !stat->stopping)
    {
        if (rt_workqueue_submit_work(s_sco_stat_queue, &stat->work, stat->report_ticks) != RT_EOK)
        {
            LOG_E("SCO stat reschedule failed, handle=0x%04x", stat->sco_handle);
        }
    }
    rt_exit_critical();
}

static audio_bt_voice_sco_stat_t *audio_bt_voice_sco_stat_find(uint16_t sco_handle, uint8_t allocate)
{
    audio_bt_voice_sco_stat_t *free_slot = NULL;
    uint32_t i;

    for (i = 0; i < SCO_STAT_MAX_CONNECTIONS; i++)
    {
        if (s_sco_stat[i].active && (s_sco_stat[i].sco_handle == sco_handle))
        {
            return &s_sco_stat[i];
        }
        if (!s_sco_stat[i].active && (free_slot == NULL))
        {
            free_slot = &s_sco_stat[i];
        }
    }

    return allocate ? free_slot : NULL;
}

static void audio_bt_voice_sco_stat_report(audio_bt_voice_sco_stat_t *stat)
{
    audio_bt_voice_sco_stat_snapshot_t snapshot = {0};
    rt_tick_t now = rt_tick_get();
    rt_tick_t elapsed_ticks = now - stat->last_snapshot_tick;
    uint32_t expected;
    uint32_t missing_packet;
    uint32_t abnormal_packet;
    uint32_t abnormal_rate_x100;

    if (elapsed_ticks == 0)
    {
        elapsed_ticks = 1;
    }

    if ((stat->snapshot_cb == NULL) || (stat->snapshot_cb(stat->sco_handle, &snapshot, stat->user_data) != RT_EOK))
    {
        stat->last_snapshot_tick = now;
        LOG_E("SCO stat snapshot callback failed, handle=0x%04x", stat->sco_handle);
        return;
    }
    stat->last_snapshot_tick = now;

    expected = stat->sco_interval_slots ?
               (uint32_t)(((uint64_t)elapsed_ticks * 1600U) / ((uint64_t)RT_TICK_PER_SECOND * stat->sco_interval_slots)) : 0;
    missing_packet = (expected > snapshot.total) ? (expected - snapshot.total) : 0;
    abnormal_packet = missing_packet + snapshot.err_packet + snapshot.decode_err;
    abnormal_rate_x100 = expected ? (uint32_t)(((uint64_t)abnormal_packet * 10000U) / expected) : 0;

    LOG_W("SCO=0x%04x expected=%u total=%u missing=%u err=%u decode_err=%u err_rate=%u.%02u%%",
          stat->sco_handle,
          expected,
          snapshot.total,
          missing_packet,
          snapshot.err_packet,
          snapshot.decode_err,
          abnormal_rate_x100 / 100U,
          abnormal_rate_x100 % 100U);
}

rt_err_t audio_bt_voice_sco_stat_start(uint16_t sco_handle,
                                       uint32_t report_interval_s,
                                       uint8_t codec_id,
                                       uint8_t sco_interval_slots,
                                       audio_bt_voice_sco_stat_snapshot_cb_t snapshot_cb,
                                       void *user_data)
{
    audio_bt_voice_sco_stat_t *stat;

    if (snapshot_cb == NULL)
    {
        return -RT_EINVAL;
    }

    if (s_sco_stat_queue == NULL)
    {
        /* Borrow the system queue; it is never destroyed by this module. */
        s_sco_stat_queue = rt_workqueue_sysq();
        if (s_sco_stat_queue == NULL)
        {
            LOG_E("SCO stat system workqueue is not initialized");
            return -RT_ERROR;
        }
    }

    stat = audio_bt_voice_sco_stat_find(sco_handle, 1);
    if (stat == NULL)
    {
        LOG_E("SCO stat slots full, handle=0x%04x", sco_handle);
        return -RT_ERROR;
    }

    memset(stat, 0, sizeof(*stat));
    stat->sco_handle = sco_handle;
    stat->report_interval_s = report_interval_s ? report_interval_s : SCO_STAT_DEFAULT_REPORT_INTERVAL_S;
    stat->codec_id = codec_id;
    stat->sco_interval_slots = sco_interval_slots;
    stat->snapshot_cb = snapshot_cb;
    stat->user_data = user_data;
    stat->last_snapshot_tick = rt_tick_get();
    rt_work_init(&stat->work, audio_bt_voice_sco_stat_work_cb, stat);
    stat->active = 1;

    stat->report_ticks = rt_tick_from_millisecond(stat->report_interval_s * 1000U);
    if ((stat->report_ticks == 0) || (stat->report_ticks >= RT_TICK_MAX / 2))
    {
        memset(stat, 0, sizeof(*stat));
        return -RT_EINVAL;
    }

    if (rt_workqueue_submit_work(s_sco_stat_queue, &stat->work, stat->report_ticks) != RT_EOK)
    {
        memset(stat, 0, sizeof(*stat));
        return -RT_ERROR;
    }

    return RT_EOK;
}

void audio_bt_voice_sco_stat_stop(uint16_t sco_handle)
{
    audio_bt_voice_sco_stat_t *stat = audio_bt_voice_sco_stat_find(sco_handle, 0);

    if (stat != NULL)
    {
        rt_enter_critical();
        stat->stopping = 1;
        rt_exit_critical();
        rt_workqueue_cancel_work_sync(s_sco_stat_queue, &stat->work);
        /* The SDK sync API only waits when work is running. Remove any
         * delayed resubmission made just before stopping was set as well. */
        rt_workqueue_cancel_work(s_sco_stat_queue, &stat->work);
        memset(stat, 0, sizeof(*stat));
    }
}

#endif /* RT_USING_SYSTEM_WORKQUEUE */