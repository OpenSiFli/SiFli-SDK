/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef AUDIO_BT_VOICE_SCO_STAT_H
#define AUDIO_BT_VOICE_SCO_STAT_H

#include <stdint.h>
#include <rtthread.h>

typedef struct
{
    uint32_t total;
    uint32_t err_packet;
    uint32_t decode_err;
} audio_bt_voice_sco_stat_snapshot_t;

typedef rt_err_t (*audio_bt_voice_sco_stat_snapshot_cb_t)(uint16_t sco_handle,
        audio_bt_voice_sco_stat_snapshot_t *snapshot,
        void *user_data);

#ifdef RT_USING_SYSTEM_WORKQUEUE

/**
 * @brief Start a per-SCO periodic reporting session.
 * @param sco_handle SCO connection handle used to keep per-connection statistics.
 * @param report_interval_s Periodic report interval in seconds; zero uses the default.
 * @param codec_id Codec identifier used in the report.
 * @param sco_interval_slots SCO interval in Bluetooth slots (0.625 ms each).
 * @param snapshot_cb Callback that returns the caller-owned counter snapshot.
 * @param user_data Caller context passed to snapshot_cb.
 */
rt_err_t audio_bt_voice_sco_stat_start(uint16_t sco_handle,
                                       uint32_t report_interval_s,
                                       uint8_t codec_id,
                                       uint8_t sco_interval_slots,
                                       audio_bt_voice_sco_stat_snapshot_cb_t snapshot_cb,
                                       void *user_data);

/**
 * @brief Stop reporting, wait for pending work, and clear without a final report.
 * @note Call from a thread, not from an ISR or the statistics work callback.
 * @param sco_handle SCO connection handle.
 */
void audio_bt_voice_sco_stat_stop(uint16_t sco_handle);

#else

/* Statistics are disabled without the system workqueue. */
static inline rt_err_t audio_bt_voice_sco_stat_start(uint16_t sco_handle,
        uint32_t report_interval_s,
        uint8_t codec_id,
        uint8_t sco_interval_slots,
        audio_bt_voice_sco_stat_snapshot_cb_t snapshot_cb,
        void *user_data)
{
    (void)sco_handle;
    (void)report_interval_s;
    (void)codec_id;
    (void)sco_interval_slots;
    (void)snapshot_cb;
    (void)user_data;
    return RT_EOK;
}

static inline void audio_bt_voice_sco_stat_stop(uint16_t sco_handle)
{
    (void)sco_handle;
}

#endif /* RT_USING_SYSTEM_WORKQUEUE */

#endif /* AUDIO_BT_VOICE_SCO_STAT_H */