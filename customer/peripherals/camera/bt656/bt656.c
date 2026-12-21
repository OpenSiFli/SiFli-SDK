/**
 * @file bt656.c
 * @brief Generic BT.656 capture layer: DCMI/DMA setup, slot lending, cache
 *        handling and recovery.
 *
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * @details
 * Knows only the BT.656 protocol and the DCMI controller, never a specific
 * decoder chip (see bt656_decoder.h). One slot engine serves every format; the
 * format plus the buffer pool select a transfer model once in bt656_init():
 * - BT656_XFER_PER_FRAME: one normal DMA per field, transfer-complete is the
 *   completion criterion and the next free slot is armed from the interrupt.
 * - BT656_XFER_RING: one circular DMA over two contiguous frames, HT/TC end
 *   slot 0/1 and hardware wraps; the ring is realigned once on the DCMI frame
 *   event so its fixed byte boundaries sit on frame boundaries.
 * Both models share the slot states, the publish rule ("always the newest
 * complete frame; whatever the new boundary invalidates is dropped"), the
 * take/release path and the recovery path. Only the transfer length, the write
 * pointer owner and the frame-event use differ.
 */

#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>
#include <string.h>

#include "system_bf0_ap.h"
#include "dma_config.h"

#include "bt656.h"
#include "bt656_decoder.h"

#define DBG_TAG "bt656"
#define DBG_LVL DBG_INFO
#include <rtdbg.h>

/** @brief Internal slot index: none */
#define BT656_STREAM_NONE       (-1)

/** @brief Upper bound of software slots (one per buffer of the pool) */
#define BT656_MAX_SLOTS         32U

/* Slot states. Only the CPU side is described here: which slot the DMA is
 * writing is tracked in s_slot_writing (PER_FRAME) or implied by the HT/TC
 * boundary (RING: after HT the DMA writes slot 1, after TC it writes slot 0). */
#define BT656_SLOT_FREE         0U  /**< Not published, may be written by the DMA */
#define BT656_SLOT_READY        1U  /**< Complete frame waiting for bt656_get() */
#define BT656_SLOT_READING      2U  /**< Lent out by bt656_get(), consumer reading */
#define BT656_SLOT_WRITING      3U  /**< The DMA is filling, or is about to fill, this slot */

/**
 * @brief One slot of the capture pool.
 */
struct bt656_slot
{
    rt_uint8_t *buf;            /**< Slot start inside the driver pool */
    volatile rt_uint8_t state;  /**< BT656_SLOT_xxx */
    volatile rt_uint32_t seq;   /**< Publish sequence, invalidated when overwritten */
};

/**
 * @brief Transfer model of the current session, decided once by
 *        bt656_select_capture().
 */
struct bt656_capture
{
    rt_uint8_t  xfer;           /**< BT656_XFER_PER_FRAME or BT656_XFER_RING */
    rt_uint8_t  slots;          /**< Software slots in use */
    rt_uint32_t dma_words;      /**< Length of one HAL_DCMI_Start_DMA, in words */
    rt_bool_t   use_ht;         /**< Install the half-transfer callback (RING) */
    rt_bool_t   align_frame;    /**< Realign on the DCMI frame event (RING) */
    rt_bool_t   zero_on_recover;/**< Clear free slots in the recovery path */
};

/**
 * @brief BT.656 embedded sync codes and comparison masks (protocol constants,
 *        independent of the decoder chip).
 *
 * @details A SAV/EAV byte is 1 F V H P3..P0, and P3..P0 are derived from F/V/H.
 *          Progressive input has F = 1, so the four codes follow from (V, H):
 *
 *          | V | H | meaning      | code |
 *          |---|---|---|---|
 *          | 0 | 0 | active SAV   | 0xC7 |  -> line start  (LSC)
 *          | 0 | 1 | active EAV   | 0xDA |  -> line end    (LEC)
 *          | 1 | 0 | blanking SAV | 0xEC |  -> frame start (FSC)
 *          | 1 | 1 | blanking EAV | 0xF1 |  -> frame end   (FEC)
 *
 *          The frame boundary sits on the blanking lines (like the CVBS table),
 *          so one DCMI frame is exactly the active lines between LSC and LEC.
 *
 *          LEC uses unmask 0xD4 on purpose: it compares 1/F/H/P0 but not V, so
 *          0xDA and 0xF1 both end a line (0xDA & 0xD4 == 0xF1 & 0xD4). Blanking
 *          lines are therefore closed instead of being appended to the last
 *          active line, which keeps frame_bytes == active lines only.
 *
 *          Do not go back to the deprecated 0xC7/0x70 table: it put the frame
 *          start inside the active area and left blanking EAVs unterminated, so
 *          the byte count only matched after a CWSIZE crop (driver note 4.1.1).
 */
struct bt656_sync_codes
{
    rt_uint8_t frame_start_code;    /**< Frame start code */
    rt_uint8_t line_start_code;     /**< Line start code (SAV) */
    rt_uint8_t line_end_code;       /**< Line end code (EAV) */
    rt_uint8_t frame_end_code;      /**< Frame end code */
    rt_uint8_t frame_start_mask;    /**< Comparison mask for the matching code */
    rt_uint8_t line_start_mask;
    rt_uint8_t line_end_mask;
    rt_uint8_t frame_end_mask;
};

static const struct bt656_sync_codes bt656_sync_interlaced =
{
    .frame_start_code = 0xAB,
    .line_start_code  = 0x80,
    .line_end_code    = 0x9D,
    .frame_end_code   = 0xB6,
    .frame_start_mask = 0xFF,
    .line_start_mask  = 0xFF,
    .line_end_mask    = 0xD4,
    .frame_end_mask   = 0xFF,
};

/**
 * @brief Progressive sync codes, computed from the (V, H) code table above.
 */
static const struct bt656_sync_codes bt656_sync_progressive =
{
    .frame_start_code = 0xEC,
    .line_start_code  = 0xC7,
    .line_end_code    = 0xDA,
    .frame_end_code   = 0xF1,
    .frame_start_mask = 0xFF,
    .line_start_mask  = 0xFF,
    .line_end_mask    = 0xD4,
    .frame_end_mask   = 0xFF,
};

static DCMI_HandleTypeDef s_dcmi;
static DMA_HandleTypeDef  s_dma;

static const struct bt656_decoder_ops *s_ops;
static const struct bt656_format *s_fmt;
static struct bt656_capture s_cap;

/* Control may wait on I2C or FRAME. Frame claims only serialize with gate close. */
static struct rt_mutex s_lifecycle;
static struct rt_mutex s_claim;
static struct rt_semaphore s_sem;               /**< A published frame is waiting */
static struct rt_semaphore s_frame_sem;         /**< DCMI frame event (RING alignment) */
static struct rt_semaphore s_display_sem;       /**< Released once the frame phase is valid */
static volatile rt_bool_t s_frame_wait;         /**< Start-up realignment is pending */
static volatile rt_bool_t s_frame_busy;         /**< The FRAME ISR is realigning the ring */
static volatile rt_int32_t s_frame_result;      /**< 0 idle, 1 aligned, <0 re-arm failed */
static rt_bool_t s_frame_sem_inited;
static rt_bool_t s_display_sem_inited;
static volatile rt_bool_t s_display_ready;      /**< External display gate state */
static struct rt_thread *s_monitor_thread;      /**< Link/error recovery worker */
static volatile rt_bool_t s_monitor_run;        /**< Worker thread may keep running */
static volatile rt_bool_t s_monitor_active;     /**< Worker is inside its loop */
static rt_bool_t s_sem_inited;
static rt_bool_t s_inited;

/* Slot engine state. Modified only inside an interrupt-disabled critical
 * section, except s_running which is set while capture is stopped. */
static struct bt656_slot    s_slot[BT656_MAX_SLOTS];
static volatile rt_bool_t   s_running;
static volatile rt_int32_t  s_slot_writing; /**< Slot the DMA is filling */
static volatile rt_bool_t   s_pending;      /**< One notification is already queued in s_sem */
static volatile rt_bool_t   s_progress;     /**< At least one frame was published since the last arm */
static volatile rt_bool_t   s_error;        /**< A DCMI error arrived since the last check */
static volatile rt_uint32_t s_seq;          /**< Publish counter (never reset downwards) */
static volatile rt_uint32_t s_frames;
static volatile rt_uint32_t s_dropped;
static volatile rt_uint32_t s_errors;
static volatile rt_bool_t   s_first;        /**< Drop the first boundary after arming */

static rt_tick_t s_last_recover;            /**< Rate limit for the error-triggered re-sync */
static rt_tick_t s_last_err_log;            /**< Rate limit for the DCMI error log */
static rt_tick_t s_last_nosignal_log;       /**< Rate limit for the "no signal" log */
static rt_bool_t s_recover_deferred;        /**< All buffers lent out: log only once */
static rt_bool_t s_resync_pending;          /**< Error seen while unlocked: re-sync once frames flow */
static rt_bool_t s_stall_pending;           /**< No frame while locked: restart requested */
static rt_bool_t s_align_pending;           /**< Last arm had no FRAME event: byte phase unknown */
static rt_bool_t s_link_down;               /**< Decoder reported no signal for 2 consecutive polls */
static rt_uint8_t s_link_down_cnt;          /**< Debounce counter for the "no signal" edge */
static rt_uint8_t s_link_up_cnt;            /**< Debounce counter for the "signal back" edge */
static rt_uint8_t s_realign_attempts;       /**< Re-align attempts for the current pending phase */
static rt_tick_t s_last_link_poll;          /**< Rate limit for the decoder lock poll */

static const struct dma_config s_dma_cfg =
{
    .Instance     = DCMI_DMA_INSTANCE,
    .request      = DCMI_DMA_REQUEST,
    .dma_irq      = DCMI_DMA_IRQ,
    .dma_irq_prio = DCMI_DMA_IRQ_PRIO,
};

/**
 * @brief Open the external display gate and wake a blocked consumer.
 *
 * @details The gate is opened only after the frame phase is known to be valid
 *          (start or a successful FRAME realignment). The semaphore is the
 *          wakeup source; s_display_ready keeps the gate observable without
 *          consuming the release.
 */
static void bt656_display_open(void)
{
    rt_base_t level;
    rt_bool_t was_ready;

    level = rt_hw_interrupt_disable();
    was_ready = s_display_ready;
    s_display_ready = RT_TRUE;
    rt_hw_interrupt_enable(level);

    if ((!was_ready) && s_display_sem_inited)
    {
        (void)rt_sem_release(&s_display_sem);
    }
}

/**
 * @brief Close the external display gate and drop a pending release.
 */
static void bt656_display_close(void)
{
    rt_base_t level;

    /* Drain a claim through cache invalidation before resetting any slots. */
    rt_mutex_take(&s_claim, RT_WAITING_FOREVER);
    level = rt_hw_interrupt_disable();
    s_display_ready = RT_FALSE;
    rt_hw_interrupt_enable(level);
    rt_mutex_release(&s_claim);

    if (s_display_sem_inited)
    {
        while (rt_sem_take(&s_display_sem, 0) == RT_EOK)
        {
        }
    }
}

static void bt656_dcmi_prepare(void);
static void bt656_dma_half(DMA_HandleTypeDef *hdma);
static void bt656_dma_complete(DMA_HandleTypeDef *hdma);

/**
 * @brief DMA transfer mode of the current session.
 *
 * @details Decided once in bt656_init(); the HAL programs this into CCR
 *          (including CIRC) and a later HAL_DCMI_Start_DMA() only rewrites the
 *          addresses and CNDTR, so it survives stop/start.
 *
 * @return DMA_CIRCULAR for the ring model, DMA_NORMAL otherwise.
 */
static rt_uint32_t bt656_dma_xfer_mode(void)
{
    return (s_cap.xfer == BT656_XFER_RING) ? DMA_CIRCULAR : DMA_NORMAL;
}

/**
 * @brief DCMI capture mode of the current session.
 *
 * @details Both models run continuous capture: the ring relies on HT/TC as
 *          fixed frame boundaries, and a snapshot-like mode would stop the
 *          DCMI at the end of each frame.
 */
static rt_uint32_t bt656_capture_mode(void)
{
    return DCMI_MODE_CONTINUOUS;
}

static rt_uint8_t *bt656_buf_at(rt_int32_t idx)
{
    return (rt_uint8_t *)s_ops->buffer + (rt_uint32_t)idx * s_ops->buffer_stride;
}

/**
 * @brief Pick a FREE slot the DMA may be re-armed into.
 *
 * @param[in] excluded Slot that must not be selected (the one just completed).
 *
 * @return Slot index; BT656_STREAM_NONE when every other slot is in use.
 */
static rt_int32_t bt656_pick_free(rt_int32_t excluded)
{
    rt_uint32_t i;
    rt_uint32_t count = s_cap.slots;
    rt_uint32_t start;

    if (count == 0U)
    {
        return BT656_STREAM_NONE;
    }

    start = (s_slot_writing >= 0) ?
            (((rt_uint32_t)s_slot_writing + 1U) % count) : 0U;

    for (i = 0U; i < count; i++)
    {
        rt_int32_t c = (rt_int32_t)((start + i) % count);

        if ((c == excluded) || (s_slot[c].state != BT656_SLOT_FREE))
        {
            continue;
        }
        return c;
    }

    return BT656_STREAM_NONE;
}

/**
 * @brief Reclaim the oldest READY slot for the DMA.
 *
 * @param[in] excluded Slot that must not be selected (the one just completed).
 *
 * @return Reclaimed slot index, or BT656_STREAM_NONE when no READY slot exists.
 *
 * @details A READY slot holds a complete frame that the consumer has not taken
 *          yet, so it is safe to drop: only a slot lent to the consumer
 *          (READING) must never be overwritten. Reusing the oldest READY
 *          frame keeps the publish rule "the newest complete frame wins"
 *          instead of letting a stale READY frame block every newer one.
 *
 * @note Runs with interrupts disabled, in the critical section already entered
 *       by bt656_slot_publish(). The sequence is invalidated so a consumer
 *       holding an old token cannot match the slot afterwards.
 */
static rt_int32_t bt656_reclaim_ready(rt_int32_t excluded)
{
    rt_int32_t oldest = BT656_STREAM_NONE;
    rt_uint32_t i;

    for (i = 0U; i < s_cap.slots; i++)
    {
        rt_int32_t c = (rt_int32_t)i;

        if ((c == excluded) || (s_slot[c].state != BT656_SLOT_READY))
        {
            continue;
        }

        /* Sequence comparison must survive the 32-bit wrap */
        if ((oldest < 0) ||
                ((rt_int32_t)(s_slot[c].seq - s_slot[oldest].seq) < 0))
        {
            oldest = c;
        }
    }

    if (oldest >= 0)
    {
        s_dropped++;
        s_slot[oldest].seq = ++s_seq;
        s_slot[oldest].state = BT656_SLOT_FREE;
    }

    return oldest;
}

/* -------------------------------------------------------------------------- */
/* Slot engine: shared by both transfer models                                 */
/* -------------------------------------------------------------------------- */

/**
 * @brief Reset the slot engine (and optionally the buffers and statistics).
 *
 * @param[in] clear        Zero the free slot buffers so the display shows black
 *                         instead of stale pixels.
 * @param[in] keep_reading Keep the slots lent to the upper layer: their state
 *                         and sequence stay valid, so a late bt656_release()
 *                         still matches. Used by the PER_FRAME recovery path,
 *                         which must not yank a frame the consumer is reading.
 * @param[in] reset_stats  Clear frames/dropped/errors (start of a new session
 *                         only). The publish sequence is never reset, so a token
 *                         from a previous session can never match a new slot.
 *
 * @note Must only be called while capture is stopped, or before it is armed.
 */
static void bt656_slots_reset(rt_bool_t clear, rt_bool_t keep_reading,
                              rt_bool_t reset_stats)
{
    rt_uint32_t i;
    rt_base_t level = rt_hw_interrupt_disable();

    s_slot_writing = BT656_STREAM_NONE;
    s_first = RT_TRUE;
    s_pending = RT_FALSE;
    /* A fresh arming has not published anything yet: DCMI errors before the
     * first frame are a link/lock condition and must not trigger a restart loop */
    s_progress = RT_FALSE;

    if (reset_stats)
    {
        /* s_seq is deliberately NOT reset: it stays monotonic across sessions,
         * so a token lent by a previous session can never match a new slot */
        s_frames = 0U;
        s_dropped = 0U;
        s_errors = 0U;
    }

    for (i = 0U; i < s_cap.slots; i++)
    {
        s_slot[i].buf = bt656_buf_at((rt_int32_t)i);

        if (keep_reading && (s_slot[i].state == BT656_SLOT_READING))
        {
            continue;
        }

        /* Invalidate the previous sequence even when nothing was published, so
         * a frame lent by the previous session can never be released into this
         * one */
        s_slot[i].seq = ++s_seq;
        s_slot[i].state = BT656_SLOT_FREE;
    }

    rt_hw_interrupt_enable(level);

    if (!clear)
    {
        return;
    }

    for (i = 0U; i < s_cap.slots; i++)
    {
        rt_uint8_t *buf;

        if (keep_reading && (s_slot[i].state == BT656_SLOT_READING))
        {
            continue;
        }

        buf = bt656_buf_at((rt_int32_t)i);
        memset(buf, 0, s_fmt->frame_bytes);
        (void)mpu_dcache_clean(buf, s_ops->buffer_stride);
        (void)mpu_dcache_invalidate(buf, s_ops->buffer_stride);
    }
    __DSB();
}

/**
 * @brief Handle one DMA boundary: publish the completed slot and advance the
 *        write pointer.
 *
 * @param[in] done Slot whose data is complete: RING passes 0 after HT and 1
 *                 after TC; PER_FRAME passes the slot the DMA was writing.
 *
 * @details Two rules make the two models share everything else:
 *          - whichever OTHER slot is still READY (or is the slot the ring is
 *            about to overwrite while the consumer reads it) is lost, so it is
 *            counted as dropped and invalidated;
 *          - only the write pointer advances differently: hardware wraps for
 *            RING, software re-arms the next FREE slot for PER_FRAME.
 *
 * @note Runs in interrupt context. No cache operation, no logging, and no DMA
 *       re-arm inside the critical section.
 *
 * @return RT_TRUE when the notification semaphore must be released.
 */
static rt_bool_t bt656_slot_publish(rt_int32_t done)
{
    rt_int32_t i;
    rt_int32_t next;
    rt_bool_t publish = RT_TRUE;
    rt_bool_t notify = RT_FALSE;
    rt_bool_t rearm = RT_FALSE;
    rt_base_t level;

    level = rt_hw_interrupt_disable();

    if ((!s_running) || (done < 0) || (done >= (rt_int32_t)s_cap.slots))
    {
        rt_hw_interrupt_enable(level);
        return RT_FALSE;
    }

    /* Next slot the DMA writes: hardware wraps the ring, software picks a FREE
     * slot. A negative result must be normalised to `done` before anything
     * indexes s_slot[]: with several slots lent out there may be no FREE slot
     * left, including on the very first boundary after a recovery. */
    next = (s_cap.xfer == BT656_XFER_RING) ? (done ^ 1) : bt656_pick_free(done);

    /*
     * No FREE slot does not necessarily mean every buffer is in use: a READY
     * frame that the consumer has not taken yet can be dropped, and its buffer
     * reused for the next transfer. Do that before dropping the frame that just
     * completed, otherwise a slow consumer would pin the oldest READY frame
     * while every newer frame is discarded.
     *
     * The !s_first guard preserves the arming invariant: after the reset that
     * sets s_first there is no READY slot, so reclaim is a no-op on the first
     * boundary; keeping the guard also stops a future reset change from making
     * that boundary drop two frames.
     */
    if ((next < 0) && (!s_first))
    {
        next = bt656_reclaim_ready(done);
    }

    if (next < 0)
    {
        /* Every other slot is READING: publishing would overwrite a frame the
         * consumer is still using. Keep the DMA in the slot it just completed
         * and drop this one; the boundary is not counted when it is the first
         * one after arming. */
        if (!s_first)
        {
            s_dropped++;
        }
        next = done;
        publish = RT_FALSE;
    }
    else if (s_first)
    {
        /* Capture may start in the middle of a frame, so the first boundary
         * does not necessarily end a frame that began on one */
        publish = RT_FALSE;
    }
    else
    {
        /* Anything the new boundary makes unusable is lost */
        for (i = 0; i < (rt_int32_t)s_cap.slots; i++)
        {
            if (i == done)
            {
                continue;
            }

            if ((s_slot[i].state == BT656_SLOT_READY) ||
                    ((i == next) && (s_slot[i].state == BT656_SLOT_READING)))
            {
                s_dropped++;
                s_slot[i].seq = ++s_seq;
                s_slot[i].state = BT656_SLOT_FREE;
            }
        }

        s_slot[done].seq = ++s_seq;
        s_slot[done].state = BT656_SLOT_READY;
        s_frames++;
        s_progress = RT_TRUE;

        /* Keep the notification binary: without a consumer it must not grow */
        if (!s_pending)
        {
            s_pending = RT_TRUE;
            notify = RT_TRUE;
        }
    }

    s_first = RT_FALSE;

    if (!publish && (next != done))
    {
        /* The completed slot was not published: it becomes writable again */
        s_slot[done].state = BT656_SLOT_FREE;
    }

    s_slot_writing = next;
    s_slot[next].state = BT656_SLOT_WRITING;

    if (s_cap.xfer == BT656_XFER_PER_FRAME)
    {
        rearm = RT_TRUE;
    }

    rt_hw_interrupt_enable(level);

    if (rearm)
    {
        __DSB();

        if (HAL_DCMI_Start_DMA(&s_dcmi, bt656_capture_mode(),
                               (uint32_t)s_slot[next].buf,
                               s_cap.dma_words) != HAL_OK)
        {
            level = rt_hw_interrupt_disable();
            s_errors++;
            s_slot_writing = BT656_STREAM_NONE;
            s_slot[next].state = BT656_SLOT_FREE;
            rt_hw_interrupt_enable(level);
        }
    }

    return notify;
}

/**
 * @brief Half-transfer boundary: slot 0 is complete (RING only).
 *
 * @note Installed only for RING; HAL enables the HT interrupt only when the
 *       half-transfer callback is set, so PER_FRAME never sees one.
 */
static void bt656_dma_half(DMA_HandleTypeDef *hdma)
{
    (void)hdma;

    if (!s_running)
    {
        return;
    }

    if (bt656_slot_publish(0))
    {
        rt_sem_release(&s_sem);
    }
}

/**
 * @brief Transfer-complete boundary: slot 1 (RING) or the current slot
 *        (PER_FRAME).
 *
 * @details For PER_FRAME the HAL has already released the channel when this
 *          callback runs, so the hardware counter must not be used here: a
 *          transfer of exactly one field has completed, which is the whole
 *          completion criterion.
 */
static void bt656_dma_complete(DMA_HandleTypeDef *hdma)
{
    rt_int32_t done;

    (void)hdma;

    if (!s_running)
    {
        return;
    }

    done = (s_cap.xfer == BT656_XFER_RING) ? 1 : s_slot_writing;

    if (bt656_slot_publish(done))
    {
        rt_sem_release(&s_sem);
    }
}

/* -------------------------------------------------------------------------- */
/* Session start / stop / recovery                                             */
/* -------------------------------------------------------------------------- */

/**
 * @brief Arm the two-frame circular ring and wait for the FRAME ISR to
 *        realign it (RING only).
 *
 * @details The ring is armed once per session, then realigned once: the DCMI
 *          starts streaming as soon as CAPTURE is set, i.e. at an arbitrary
 *          line inside the frame, so the fixed HT/TC boundaries would not line
 *          up with the frame boundaries (after a stop/start the picture would
 *          be rolled by an arbitrary number of lines). The DCMI frame event
 *          is raised on a blanking line, so restarting the capture there puts
 *          CAPTURE inside the vertical blanking and the first active line the
 *          DCMI receives is the first line of the next frame: phase 0. The
 *          stop/restart only discards blanking data, active pixels are never
 *          lost.
 *
 *          The realignment itself runs in HAL_DCMI_FrameEventCallback(), not
 *          here: a thread-based restart can be delayed by the scheduler past
 *          the vertical blanking, which leaves a permanent line offset in the
 *          ring. This function only starts the first transfer and waits for
 *          the ISR to finish.
 *
 * @return Error code.
 */
static int bt656_ring_arm(void)
{
    rt_base_t level;
    rt_err_t taken;
    rt_int32_t result;
    rt_bool_t busy;

    bt656_dcmi_prepare();

    if (HAL_DCMI_Init(&s_dcmi) != HAL_OK)
    {
        return -RT_EIO;
    }

    bt656_slots_reset(RT_FALSE, RT_FALSE, RT_FALSE);

    if (!s_frame_sem_inited)
    {
        /* No frame event means no way to realign: keep the best-effort arm */
        if (HAL_DCMI_Start_DMA(&s_dcmi, DCMI_MODE_CONTINUOUS,
                               (uint32_t)bt656_buf_at(0),
                               s_cap.dma_words) != HAL_OK)
        {
            return -RT_EIO;
        }
        s_align_pending = RT_TRUE;
        return RT_EOK;
    }

    while (rt_sem_take(&s_frame_sem, 0) == RT_EOK)
    {
    }

    /*
     * Mask the DCMI interrupt before publishing the pending flag and before
     * HAL_DCMI_Start_DMA(): the FRAME interrupt can fire as soon as the DCMI
     * is enabled, while the HAL handle lock is still held. The pending flag is
     * serviced right after the call, when the callback's HAL_DCMI_Stop()/
     * Start_DMA() cannot hit that lock.
     */
    NVIC_DisableIRQ(DCMI_IRQn);

    level = rt_hw_interrupt_disable();
    s_frame_result = 0;
    s_frame_wait = RT_TRUE;
    rt_hw_interrupt_enable(level);

    if (HAL_DCMI_Start_DMA(&s_dcmi, DCMI_MODE_CONTINUOUS,
                           (uint32_t)bt656_buf_at(0),
                           s_cap.dma_words) != HAL_OK)
    {
        /* Clear the pending flag before unmasking: a stale FRAME event must
         * not start an alignment for a transfer that never began. */
        level = rt_hw_interrupt_disable();
        s_frame_wait = RT_FALSE;
        rt_hw_interrupt_enable(level);
        NVIC_EnableIRQ(DCMI_IRQn);
        return -RT_EIO;
    }

    NVIC_EnableIRQ(DCMI_IRQn);

    taken = rt_sem_take(&s_frame_sem, rt_tick_from_millisecond(100));
    if ((taken != RT_EOK) && s_frame_busy)
    {
        /* The frame event arrived at the timeout boundary and the ISR is
         * still realigning: let it finish instead of returning while the DMA
         * is being re-armed. */
        (void)rt_sem_take(&s_frame_sem, rt_tick_from_millisecond(20));
    }

    /* Sample busy and result together: the ISR clears busy only after it has
     * written result, so this pair tells "finished" from "still running". */
    level = rt_hw_interrupt_disable();
    result = s_frame_result;
    busy = s_frame_busy;
    if ((!busy) && (result == 0))
    {
        s_frame_wait = RT_FALSE;
    }
    rt_hw_interrupt_enable(level);

    if (result != 0)
    {
        /* A FRAME event realigned the ring; a failed restart did not */
        s_align_pending = (result > 0) ? RT_FALSE : RT_TRUE;
        return (result > 0) ? RT_EOK : -RT_EIO;
    }

    if (busy)
    {
        LOG_E("FRAME realign did not finish");
        return -RT_EIO;
    }

    LOG_W("no DCMI frame event, capture phase may be misaligned");
    s_align_pending = RT_TRUE;
    return RT_EOK;
}

/**
 * @brief Start the DMA of a session whose slots have just been reset.
 *
 * @note The caller publishes s_running after this returns, so a boundary that
 *       arrives during arming is ignored.
 *
 * @return Error code.
 */
static int bt656_capture_begin(void)
{
    rt_int32_t idx;

    if (s_cap.xfer == BT656_XFER_RING)
    {
        return bt656_ring_arm();
    }

    bt656_dcmi_prepare();

    if (HAL_DCMI_Init(&s_dcmi) != HAL_OK)
    {
        return -RT_EIO;
    }

    idx = bt656_pick_free(BT656_STREAM_NONE);
    if (idx < 0)
    {
        return -RT_EIO;
    }

    s_slot[idx].state = BT656_SLOT_WRITING;
    s_slot_writing = idx;

    if (HAL_DCMI_Start_DMA(&s_dcmi, bt656_capture_mode(),
                           (uint32_t)s_slot[idx].buf,
                           s_cap.dma_words) != HAL_OK)
    {
        s_errors++;
        s_slot_writing = BT656_STREAM_NONE;
        s_slot[idx].state = BT656_SLOT_FREE;
        return -RT_EIO;
    }

    return RT_EOK;
}

/**
 * @brief Stop the DMA of the current session and clear s_running.
 */
static void bt656_capture_stop(void)
{
    rt_base_t level = rt_hw_interrupt_disable();

    s_running = RT_FALSE;
    /* Cancel a realignment that has not started yet: a later FRAME event
     * must not start the DCMI again after this stop. */
    s_frame_wait = RT_FALSE;
    rt_hw_interrupt_enable(level);

    (void)HAL_DCMI_Stop(&s_dcmi);
}

/**
 * @brief Restart capture after a DCMI error or a stalled state machine.
 *
 * @details Measurements show that re-arming the DMA alone does not bring a
 *          stuck DCMI back: the module must be reset first.
 *
 *          PER_FRAME keeps the slots lent to the upper layer (their contents and
 *          valid tokens) and only clears the free ones, so a frame is valid from
 *          bt656_get() until bt656_release(). RING does not wipe the pool: both
 *          slots are being overwritten anyway and wiping 2 x 1.8 MB from the
 *          timeout path would stall the consumer; every lent frame simply
 *          becomes unusable.
 */
static void bt656_capture_restart(void)
{
    rt_uint32_t i;
    rt_uint32_t reading = 0U;
    rt_base_t level;

    if (!s_running)
    {
        return;
    }

    if ((s_cap.xfer == BT656_XFER_PER_FRAME) && (s_cap.slots > 0U))
    {
        level = rt_hw_interrupt_disable();
        for (i = 0U; i < s_cap.slots; i++)
        {
            if (s_slot[i].state == BT656_SLOT_READING)
            {
                reading++;
            }
        }
        rt_hw_interrupt_enable(level);

        /* bt656_pick_free() never arms a READING slot, so the consumer can hold
         * at most slots - 1 of them and this is a defensive branch */
        if (reading >= s_cap.slots)
        {
            if (!s_recover_deferred)
            {
                s_recover_deferred = RT_TRUE;
                LOG_W("unexpected: all %u buffers lent out, recovery deferred",
                      (unsigned int)s_cap.slots);
            }
            return;
        }
    }
    s_recover_deferred = RT_FALSE;

    bt656_display_close();
    bt656_capture_stop();
    bt656_slots_reset(s_cap.zero_on_recover,
                      (s_cap.xfer == BT656_XFER_PER_FRAME), RT_FALSE);

    if (bt656_capture_begin() != RT_EOK)
    {
        s_errors++;
        s_slot_writing = BT656_STREAM_NONE;
        /* Capture is not running any more: bt656_start() must re-arm instead of
         * returning "already running" while bt656_get() keeps failing. The
         * parked request is left untouched: an aborted re-arm has not satisfied
         * it, and a failed session ends in bt656_start() which resets it. */
        return;
    }

    level = rt_hw_interrupt_disable();
    s_running = RT_TRUE;
    /*
     * Only a re-arm that actually took over satisfies the parked request. While
     * the capture was stopped the error ISR ignores everything, so nothing
     * reported during the arm is dropped here; an error that arrives after this
     * point is a new request for the next poll.
     */
    s_error = RT_FALSE;
    s_resync_pending = RT_FALSE;
    s_stall_pending = RT_FALSE;
    s_last_recover = rt_tick_get();
    rt_hw_interrupt_enable(level);

    if ((!s_link_down) && (!s_align_pending))
    {
        bt656_display_open();
    }

    LOG_W("capture restarted after DCMI module reset");
}

/* -------------------------------------------------------------------------- */
/* Frame lending                                                               */
/* -------------------------------------------------------------------------- */

/**
 * @brief Take the newest complete frame.
 *
 * @return RT_EOK when a frame was taken; -RT_ETIMEOUT when no slot is READY, or
 *         when the newest slot was overwritten again before its cache lines
 *         could be dropped (the caller then waits for the next boundary).
 */
static rt_err_t bt656_slot_take(struct bt656_frame *frame)
{
    rt_int32_t i;
    rt_int32_t best = BT656_STREAM_NONE;
    rt_base_t level;

    level = rt_hw_interrupt_disable();

    for (i = 0; i < (rt_int32_t)s_cap.slots; i++)
    {
        if (s_slot[i].state != BT656_SLOT_READY)
        {
            continue;
        }
        /* Sequence comparison must survive the 32-bit wrap */
        if ((best < 0) || ((rt_int32_t)(s_slot[i].seq - s_slot[best].seq) > 0))
        {
            best = i;
        }
    }

    if (best >= 0)
    {
        s_slot[best].state = BT656_SLOT_READING;
        frame->data = s_slot[best].buf;
        frame->seq = s_slot[best].seq;
    }

    rt_hw_interrupt_enable(level);

    if (best < 0)
    {
        return -RT_ETIMEOUT;
    }

    /* The DMA writes straight into PSRAM, so the CPU must drop the matching
     * cache lines before reading (dump and display source) */
    (void)mpu_dcache_invalidate(frame->data, s_fmt->frame_bytes);

    /*
     * A boundary may have published (and the DMA restarted on) this slot while
     * the cache was being dropped. Do not hand out a frame that is already
     * being overwritten: report "nothing ready" and let the caller retry.
     */
    level = rt_hw_interrupt_disable();
    if ((s_slot[best].state != BT656_SLOT_READING) ||
            (s_slot[best].seq != frame->seq))
    {
        rt_hw_interrupt_enable(level);
        frame->data = RT_NULL;
        frame->token = RT_NULL;
        return -RT_ETIMEOUT;
    }
    rt_hw_interrupt_enable(level);

    frame->width  = s_fmt->width;
    frame->height = s_fmt->height;
    frame->stride = s_fmt->stride;
    frame->field  = (s_fmt->interlace != 0U) ? 1U : 0U;
    frame->bytes  = s_fmt->frame_bytes;
    frame->token  = (void *)(rt_uint32_t)(best + 1U);   /* 0 means "none" */

    /* Give out only what was actually received: narrow height when the byte
     * count is below the theoretical line count (defensive) */
    if ((frame->stride > 0U) && (frame->bytes > 0U))
    {
        rt_uint32_t lines = frame->bytes / frame->stride;

        if ((lines > 0U) && (lines < frame->height))
        {
            frame->height = (rt_uint16_t)lines;
        }
    }

    return RT_EOK;
}

/**
 * @brief Handle the DCMI error callback state.
 *
 * @details A request is consumed only when the capture is actually re-armed.
 *          Clearing it earlier would lose it: no further error may be reported
 *          while frames keep flowing, so neither this function nor the no-frame
 *          timeout path would ever realign the fixed HT/TC byte boundaries and
 *          the (randomly) skewed offset would persist for the whole session.
 *
 *          Two cases are parked instead of being acted on immediately:
 *          - no frame published yet (link/lock condition): restarting the DCMI
 *            here would only reproduce the same error and loop forever. The
 *            request is remembered in s_resync_pending and replayed as soon as
 *            frames flow again;
 *          - last re-sync less than 1 s ago: the restart is rate limited, the
 *            request stays pending and is retried on the next poll.
 *
 * @return RT_TRUE when capture was restarted and the caller should retry.
 */
static rt_bool_t bt656_handle_error(void)
{
    rt_tick_t now;
    rt_bool_t progress;
    rt_base_t level;

    /*
     * Read the progress flag and park a pre-lock request in the same critical
     * section: a boundary publishing the first frame in between would otherwise
     * classify the request as a lock condition and drop it.
     */
    level = rt_hw_interrupt_disable();
    progress = s_progress;
    if (!progress && s_error)
    {
        s_error = RT_FALSE;
        s_resync_pending = RT_TRUE;
    }
    rt_hw_interrupt_enable(level);

    now = rt_tick_get();

    if (!progress)
    {
        /*
         * OVR/FSM/PACK and DMA errors are reported once per second, with the HAL
         * error code (1 = OVR, 2 = FSM/sync, 4 = pack size, 0x40 = DMA) so a
         * stuck link can be identified without spamming.
         */
        if ((s_last_err_log == 0U) ||
                ((now - s_last_err_log) >= rt_tick_from_millisecond(1000)))
        {
            s_last_err_log = now;
            LOG_W("dcmi error 0x%x, waiting for a valid frame",
                  (unsigned int)s_dcmi.ErrorCode);
        }

        return RT_FALSE;
    }

    /*
     * Once frames are flowing, an error may have skewed the fixed byte
     * boundaries, so the ring must be re-armed - at most once a second. Inside
     * that window the request is kept and retried on the next poll instead of
     * being dropped.
     */
    if ((now - s_last_recover) < rt_tick_from_millisecond(1000))
    {
        return RT_FALSE;
    }

    /*
     * The window is opened here so a re-arm that fails cannot be retried in a
     * busy loop; the pending flags themselves are consumed by the restart once
     * it has really taken over (see bt656_capture_restart()).
     */
    level = rt_hw_interrupt_disable();
    s_last_recover = now;
    rt_hw_interrupt_enable(level);

    s_last_err_log = now;
    LOG_W("dcmi error 0x%x, re-sync capture", (unsigned int)s_dcmi.ErrorCode);
    bt656_capture_restart();

    return RT_TRUE;
}

/**
 * @brief Poll the decoder lock state and re-align the ring after a link drop.
 *
 * @details A hot-plug does not necessarily produce a DCMI error or a gap in the
 *          published frames: the DCMI keeps streaming, so the fixed HT/TC
 *          boundaries simply end up at an arbitrary offset of the new stream
 *          and every later frame stays skewed. Nothing else in the driver can
 *          notice that - the error path needs an error, the no-frame path needs
 *          a timeout - so the lock state is polled here at a low rate. Both
 *          edges are debounced because a decoder also reports "unlocked" when
 *          the status read itself fails.
 *
 *          The recovery is a normal restart; the phase itself is restored by the
 *          FRAME interrupt, which stops and re-arms the DMA inside the vertical
 *          blanking (see HAL_DCMI_FrameEventCallback()).
 *
 * @note Runs in the driver's recovery worker, never in bt656_get(), so the
 *       decoder reset and restart may block without stalling the consumer.
 *
 * @note RING only: PER_FRAME has no fixed byte phase to realign, and it would
 *       never clear s_align_pending again.
 */
static void bt656_track_link(void)
{
    rt_tick_t now;
    rt_tick_t backoff;
    rt_bool_t locked;
    rt_bool_t link_just_up = RT_FALSE;

    /*
     * Only the ring has a byte phase that can be skewed: PER_FRAME ends every
     * transfer on its own completion and never re-aligns, so it must not be
     * restarted from here (s_align_pending would never be cleared).
     */
    if (!s_cap.align_frame || !s_running)
    {
        return;
    }

    now = rt_tick_get();

    if (s_ops->signal_locked != RT_NULL)
    {
        if ((s_last_link_poll == 0U) ||
                ((now - s_last_link_poll) >= rt_tick_from_millisecond(250)))
        {
            s_last_link_poll = now;
            locked = (s_ops->signal_locked() != 0U) ? RT_TRUE : RT_FALSE;

            /*
             * Debounce both edges: one failed or noisy I2C read must not look
             * like a hot-plug (a decoder reports "unlocked" on a bus error).
             */
            if (!locked)
            {
                s_link_up_cnt = 0U;
                if (s_link_down_cnt < 2U)
                {
                    s_link_down_cnt++;
                }
                if (!s_link_down && (s_link_down_cnt >= 2U))
                {
                    s_link_down = RT_TRUE;
                    s_realign_attempts = 0U;
                    s_stall_pending = RT_FALSE;
                    bt656_display_close();

                    /*
                     * No signal: clear the decoder's timing counters and lock
                     * state now, while there is no valid stream to disturb, so
                     * the next acquisition starts from a clean phase instead of
                     * keeping the horizontal offset of the previous lock.
                     */
                    if (s_ops->configure != RT_NULL)
                    {
                        if (s_ops->configure(s_fmt) != RT_EOK)
                        {
                            LOG_W("decoder reset on signal loss failed");
                        }
                    }
                }
            }
            else
            {
                s_link_down_cnt = 0U;
                if (s_link_down && (s_link_up_cnt < 2U))
                {
                    s_link_up_cnt++;
                }
                if (s_link_down && (s_link_up_cnt >= 2U))
                {
                    /* The source came back: the byte phase of the running DMA
                     * is arbitrary, so the ring has to be aligned again */
                    s_link_down = RT_FALSE;
                    s_link_up_cnt = 0U;
                    s_align_pending = RT_TRUE;
                    s_realign_attempts = 0U;
                    link_just_up = RT_TRUE;
                }
            }
        }
    }

    if (!s_align_pending)
    {
        s_realign_attempts = 0U;
        return;
    }

    if (s_link_down)
    {
        return;
    }

    /*
     * Back off 1, 2, 4 then 8 s and keep probing at the 8 s floor: an arm that
     * keeps missing the FRAME event must not turn into a 1 Hz reset loop, but it
     * must not stop for good either - the FRAME event may come back later.
     */
    backoff = rt_tick_from_millisecond(1000U << ((s_realign_attempts > 3U) ? 3U : s_realign_attempts));

    if ((!link_just_up) && ((now - s_last_recover) < backoff))
    {
        return;
    }

    s_last_recover = now;
    if (s_realign_attempts == 0U)
    {
        LOG_W("realign capture after link recovery");
    }
    if (s_realign_attempts < 0xFFU)
    {
        s_realign_attempts++;
    }
    bt656_capture_restart();
}

/**
 * @brief Recovery worker: link polling, decoder reset and realignment.
 *
 * @details All operations that may block (I2C register download and waiting for
 *          a FRAME event) run here, so bt656_get() never has to hold the
 *          consumer through a recovery.
 */
static void bt656_monitor_entry(void *parameter)
{
    rt_tick_t now;

    (void)parameter;
    /* The creator marks us active before startup, including delayed startup. */

    while (s_monitor_run)
    {
        if (rt_mutex_take(&s_lifecycle, RT_WAITING_FOREVER) != RT_EOK)
        {
            rt_thread_mdelay(5);
            continue;
        }
        if (s_monitor_run && s_inited && s_running)
        {
            if (s_stall_pending && (!s_link_down))
            {
                now = rt_tick_get();
                if ((now - s_last_recover) >= rt_tick_from_millisecond(1000))
                {
                    s_last_recover = now;
                    s_stall_pending = RT_FALSE;
                    LOG_W("no frame, restart capture");
                    bt656_capture_restart();
                }
            }

            if (s_error || s_resync_pending)
            {
                (void)bt656_handle_error();
            }

            bt656_track_link();
        }
        rt_mutex_release(&s_lifecycle);

        rt_thread_mdelay(5);
    }

    s_monitor_active = RT_FALSE;
}

int bt656_get(struct bt656_frame *frame, rt_int32_t timeout_ms)
{
    rt_tick_t start;
    rt_tick_t tmo;

    if (frame == RT_NULL)
    {
        return -RT_EINVAL;
    }

    frame->data = RT_NULL;
    frame->token = RT_NULL;

    if (!s_running || (s_fmt == RT_NULL))
    {
        return -RT_EIO;
    }

    start = rt_tick_get();
    tmo = (timeout_ms <= 0) ? 0 : rt_tick_from_millisecond(timeout_ms);

    for (;;)
    {
        rt_base_t level;
        rt_err_t taken = -RT_ETIMEOUT;

        /*
         * Drop the notification flag *before* scanning: a boundary that arrives
         * after this point publishes its frame and re-notifies, so the wakeup
         * cannot be lost between the scan and the wait below.
         */
        level = rt_hw_interrupt_disable();
        s_pending = RT_FALSE;
        rt_hw_interrupt_enable(level);

        if (!s_running)
        {
            return -RT_EIO;
        }

        /* External display is allowed only after the driver releases the
         * display semaphore (frame phase valid). */
        if (rt_mutex_take(&s_claim, 0) == RT_EOK)
        {
            if (s_display_ready)
            {
                taken = bt656_slot_take(frame);
            }
            rt_mutex_release(&s_claim);
        }
        if (taken == RT_EOK)
        {
            /*
             * A boundary that arrived while this frame was being fetched may
             * have released the notification semaphore. The frame it announced
             * is already READY and the next scan finds it, so consume the
             * notification here and keep the semaphore count binary instead of
             * letting it grow without a consumer.
             */
            (void)rt_sem_take(&s_sem, 0);
            return RT_EOK;
        }

        if (tmo == 0)
        {
            return -RT_ETIMEOUT;
        }

        if ((rt_tick_get() - start) >= tmo)
        {
            if (s_running)
            {
                if (s_link_down)
                {
                    rt_tick_t now = rt_tick_get();

                    if ((s_last_nosignal_log == 0U) ||
                            ((now - s_last_nosignal_log) >= rt_tick_from_millisecond(1000)))
                    {
                        s_last_nosignal_log = now;
                        LOG_W("no frame in %d ms, no signal, waiting for source",
                              (int)timeout_ms);
                    }
                }
                else
                {
                    rt_base_t level = rt_hw_interrupt_disable();
                    s_stall_pending = RT_TRUE;
                    rt_hw_interrupt_enable(level);
                }
            }
            return -RT_ETIMEOUT;
        }

        /* Must block and wait, otherwise the capture thread would starve the
         * display thread. One tick bounds the latency even if a notification
         * races with the scan above. While the display gate is closed, wait on
         * its semaphore so the gate release is the wakeup. */
        if (!s_display_ready && s_display_sem_inited)
        {
            (void)rt_sem_take(&s_display_sem, rt_tick_from_millisecond(1));
        }
        else
        {
            (void)rt_sem_take(&s_sem, rt_tick_from_millisecond(1));
        }
    }
}

void bt656_release(struct bt656_frame *frame)
{
    rt_uint32_t idx;
    rt_base_t level;

    if ((frame == RT_NULL) || (frame->token == RT_NULL))
    {
        return;
    }

    idx = (rt_uint32_t)frame->token - 1U;

    /*
     * Only the slot that still carries the sequence of the lent frame is
     * returned. When the consumer was slower than the DMA, the slot was already
     * re-published (or is being written), and clearing it here would hide a
     * frame that is actually ready.
     */
    level = rt_hw_interrupt_disable();
    if ((idx < s_cap.slots) &&
            (s_slot[idx].state == BT656_SLOT_READING) &&
            (s_slot[idx].seq == frame->seq))
    {
        s_slot[idx].state = BT656_SLOT_FREE;
    }
    rt_hw_interrupt_enable(level);

    frame->token = RT_NULL;
    frame->data = RT_NULL;
}

/* -------------------------------------------------------------------------- */
/* Configuration and public API                                                */
/* -------------------------------------------------------------------------- */

/**
 * @brief Register the single BT.656 decoder chip implementation.
 */
int bt656_register_decoder(const struct bt656_decoder_ops *ops)
{
    rt_err_t ret;

    if ((ops == RT_NULL) || (ops->format == RT_NULL) ||
            (ops->buffer == RT_NULL) || (ops->buffer_count < 2U) ||
            (ops->buffer_count > BT656_MAX_SLOTS) || (ops->buffer_stride == 0U))
    {
        return -RT_EINVAL;
    }

    if (s_ops != RT_NULL)
    {
        return -RT_EBUSY;
    }

    /* Registration runs once, before the first capture session. */
    ret = rt_mutex_init(&s_lifecycle, "bt656l", RT_IPC_FLAG_PRIO);
    if (ret != RT_EOK)
    {
        return ret;
    }
    ret = rt_mutex_init(&s_claim, "bt656c", RT_IPC_FLAG_PRIO);
    if (ret != RT_EOK)
    {
        rt_mutex_detach(&s_lifecycle);
        return ret;
    }
    s_ops = ops;
    return RT_EOK;
}

/**
 * @brief Decide the transfer model and validate the buffer pool.
 *
 * @details The only place that turns "format + pool" into behaviour. The format
 *          asks for a model explicitly; the pool geometry only validates it,
 *          because a format with stride == frame_bytes and two blocks does NOT
 *          necessarily want a ring (CVBS PAL looks exactly like that).
 *
 * @return Error code.
 */
static int bt656_select_capture(void)
{
    const rt_uint32_t fb = s_fmt->frame_bytes;

    s_cap.xfer = (s_fmt->xfer == BT656_XFER_RING) ?
                 BT656_XFER_RING : BT656_XFER_PER_FRAME;

    if (s_cap.xfer == BT656_XFER_RING)
    {
        /*
         * A circular ring is addressed as slot 0/1 only: one GPDMA transfer
         * produces exactly two boundaries (HT/TC), so more than two slots
         * cannot be tracked without another boundary source (the DCMI line
         * interrupt). Extra pool blocks stay unused.
         */
        if ((s_ops->buffer_count < 2U) || (s_ops->buffer_stride != fb))
        {
            LOG_E("ring capture needs 2 contiguous frames of %u B "
                  "(count=%u, stride=%u)",
                  (unsigned int)fb, (unsigned int)s_ops->buffer_count,
                  (unsigned int)s_ops->buffer_stride);
            return -RT_EINVAL;
        }

        s_cap.slots           = 2U;
        s_cap.dma_words       = (2U * fb) / 4U;
        s_cap.use_ht          = RT_TRUE;
        s_cap.align_frame     = RT_TRUE;
        s_cap.zero_on_recover = RT_FALSE;
    }
    else
    {
        /* A block must hold a whole frame: bt656_buf_at() indexes the pool by
         * the stride the decoder declared */
        if (s_ops->buffer_stride < fb)
        {
            LOG_E("buffer stride %u smaller than frame size %u",
                  (unsigned int)s_ops->buffer_stride, (unsigned int)fb);
            return -RT_EINVAL;
        }

        s_cap.slots           = (rt_uint8_t)s_ops->buffer_count;
        s_cap.dma_words       = fb / 4U;
        s_cap.use_ht          = RT_FALSE;
        s_cap.align_frame     = RT_FALSE;
        s_cap.zero_on_recover = RT_TRUE;
    }

    return RT_EOK;
}

static void bt656_fill_dcmi_config(void)
{
    const struct bt656_sync_codes *sync;
    rt_uint32_t irq = DCMI_IT_OVR | DCMI_IT_ERR | DCMI_IT_PACK;

    if (s_cap.align_frame)
    {
        /* The ring uses the frame event to align the capture phase at start-up
         * (see bt656_ring_arm) */
        irq |= DCMI_IT_FRAME;
    }

    sync = (s_fmt->interlace != 0U) ? &bt656_sync_interlaced : &bt656_sync_progressive;

    s_dcmi.Instance = hwp_dcmi;

    s_dcmi.Init.SynchroMode       = DCMI_SYNCHRO_EMBEDDED;
    /*
     * Keep the CR value that was validated on this board: PCKPOL set and both
     * HS/VS polarities low. With embedded sync the sampled BT.656 codes depend
     * on the pixel-clock edge, so flipping PCKPOL makes the FSM never lock and
     * the DMA counter stays at its initial value.
     */
    s_dcmi.Init.PCKPolarity       = DCMI_PCKPOLARITY_FALLING;
    s_dcmi.Init.VSPolarity        = DCMI_VSPOLARITY_LOW;
    s_dcmi.Init.HSPolarity        = DCMI_HSPOLARITY_LOW;
    s_dcmi.Init.ExtendedDataMode  = DCMI_EXTEND_DATA_8B;

    s_dcmi.Init.SyncroCode.FrameStartCode = sync->frame_start_code;
    s_dcmi.Init.SyncroCode.LineStartCode  = sync->line_start_code;
    s_dcmi.Init.SyncroCode.LineEndCode    = sync->line_end_code;
    s_dcmi.Init.SyncroCode.FrameEndCode   = sync->frame_end_code;

    s_dcmi.Init.SyncUnmask.FrameStartUnmask = sync->frame_start_mask;
    s_dcmi.Init.SyncUnmask.LineStartUnmask  = sync->line_start_mask;
    s_dcmi.Init.SyncUnmask.LineEndUnmask    = sync->line_end_mask;
    s_dcmi.Init.SyncUnmask.FrameEndUnmask   = sync->frame_end_mask;

    s_dcmi.Init.ExtendedSyncSwap  = 1U;
    s_dcmi.Init.DmaBurstNum       = 16U;
    s_dcmi.Init.CaptureMode       = bt656_capture_mode();
    s_dcmi.Init.Interface         = DCMI_INTERFACE_DVP;
    s_dcmi.Init.IrqMode           = DCMI_IRQ_MODE_APPLICATION;
    s_dcmi.Init.IrqMask           = irq;
}

/**
 * @brief Prepare the DCMI block for a new capture session.
 *
 * @details The block is reset with the clock gated for both formats: a reset
 *          pulse taken while the clock is running makes some decoders receive
 *          zero bytes, and a clock-gated reset also gives a clean state on
 *          every start/stop cycle. HAL_DCMI_Init() pulses the reset after
 *          enabling the clock, so the reset is done here and skipped inside the
 *          HAL (Init.SkipReset).
 *
 * @note Must be called immediately before HAL_DCMI_Init().
 */
static void bt656_dcmi_prepare(void)
{
    HAL_RCC_DisableModule(RCC_MOD_DCMI);
    HAL_RCC_ResetModule(RCC_MOD_DCMI);
    rt_thread_mdelay(2);
    s_dcmi.Init.SkipReset = 1U;
}

static int bt656_dma_init(void)
{
    HAL_RCC_EnableModule(RCC_MOD_DMAC1);

    s_dma.Instance                 = s_dma_cfg.Instance;
    s_dma.Init.Request             = s_dma_cfg.request;
    s_dma.Init.Direction           = DMA_PERIPH_TO_MEMORY;
    s_dma.Init.PeriphInc           = DMA_PINC_ENABLE;
    s_dma.Init.MemInc              = DMA_MINC_ENABLE;
    s_dma.Init.PeriphDataAlignment = DMA_PDATAALIGN_WORD;
    s_dma.Init.MemDataAlignment    = DMA_MDATAALIGN_WORD;
    s_dma.Init.Mode                = bt656_dma_xfer_mode();
    s_dma.Init.Priority            = DMA_PRIORITY_HIGH;
    s_dma.Init.BurstSize           = 0x3;
#ifdef DMA_SUPPORT_DYN_CHANNEL_ALLOC
    s_dma.Init.IrqPrio             = s_dma_cfg.dma_irq_prio;
#endif

    if (HAL_DMA_Init(&s_dma) != HAL_OK)
    {
        return -RT_EIO;
    }

    /*
     * HAL_DMA_Init() programs CCR (including CIRC) once. A later
     * HAL_DCMI_Start_DMA() only rewrites the addresses and CNDTR, so the
     * transfer mode survives stop/start and no second HAL_DMA_Init() is needed
     * when the session is re-armed.
     *
     * Completion runs from the DMA interrupt. HAL_DCMI_Start_DMA() in
     * application-managed mode deliberately leaves these callbacks alone, so
     * they stay installed across the whole session. HAL_DMA_Start_IT() enables
     * the half-transfer interrupt only when that callback is set, so the
     * per-frame model must keep it NULL.
     */
    s_dma.XferCpltCallback = bt656_dma_complete;
    s_dma.XferHalfCpltCallback = s_cap.use_ht ? bt656_dma_half : RT_NULL;

    __HAL_LINKDMA(&s_dcmi, DMA_Handle, s_dma);

    /*
     * DCMI and DMA interrupts use the same priority: both arrive almost
     * simultaneously at the end of a frame, and if the DMA interrupt could
     * preempt the DCMI one, the HAL_DMA_Start_IT() inside the callback would
     * hit the DMA handle lock and return HAL_BUSY.
     */
    HAL_NVIC_SetPriority(DCMI_IRQn, s_dma_cfg.dma_irq_prio, 0);
    HAL_NVIC_EnableIRQ(DCMI_IRQn);

#if !defined(DMA_SUPPORT_DYN_CHANNEL_ALLOC)
    /* Static channel: nothing else enables this interrupt. In the dynamic
     * allocation build DMA_AllocChannel() owns it. */
    HAL_NVIC_SetPriority(s_dma_cfg.dma_irq, s_dma_cfg.dma_irq_prio, 0);
    HAL_NVIC_EnableIRQ(s_dma_cfg.dma_irq);
#endif

    return RT_EOK;
}

int bt656_init(void)
{
    int ret;

    if (s_inited)
    {
        return RT_EOK;
    }
    if (s_ops == RT_NULL)
    {
        return -RT_EIO;
    }

    s_fmt = s_ops->format();
    if ((s_fmt == RT_NULL) || (s_fmt->frame_bytes == 0U) ||
            ((s_fmt->frame_bytes & 3U) != 0U))
    {
        LOG_E("invalid format");
        return -RT_EINVAL;
    }

    ret = bt656_select_capture();
    if (ret != RT_EOK)
    {
        return ret;
    }

    if (s_ops->init != RT_NULL)
    {
        ret = s_ops->init();
        if (ret != RT_EOK)
        {
            return ret;
        }
    }

    bt656_fill_dcmi_config();

    ret = bt656_dma_init();
    if (ret != RT_EOK)
    {
        return ret;
    }

    if (!s_sem_inited)
    {
        ret = rt_sem_init(&s_sem, "bt656", 0, RT_IPC_FLAG_FIFO);
        if (ret != RT_EOK)
        {
            return ret;
        }
        s_sem_inited = RT_TRUE;
    }

    if (s_cap.align_frame && !s_frame_sem_inited)
    {
        ret = rt_sem_init(&s_frame_sem, "bt656f", 0, RT_IPC_FLAG_FIFO);
        if (ret != RT_EOK)
        {
            return ret;
        }
        s_frame_sem_inited = RT_TRUE;
    }

    if (!s_display_sem_inited)
    {
        ret = rt_sem_init(&s_display_sem, "bt656d", 0, RT_IPC_FLAG_FIFO);
        if (ret != RT_EOK)
        {
            return ret;
        }
        s_display_sem_inited = RT_TRUE;
    }

    s_inited = RT_TRUE;

    if (s_monitor_thread == RT_NULL)
    {
        s_monitor_run = RT_TRUE;
        s_monitor_thread = rt_thread_create("bt656m", bt656_monitor_entry, RT_NULL,
                                            4096, RT_THREAD_PRIORITY_LOW, 5);
        if (s_monitor_thread == RT_NULL)
        {
            s_monitor_run = RT_FALSE;
            s_inited = RT_FALSE;
            LOG_E("create recovery thread failed");
            return -RT_ENOMEM;
        }
        s_monitor_active = RT_TRUE;
        rt_thread_startup(s_monitor_thread);
    }

    LOG_I("ready: %s %ux%u, %u buffers", s_fmt->name, s_fmt->width,
          s_fmt->height, (unsigned int)s_ops->buffer_count);
    return RT_EOK;
}

int bt656_deinit(void)
{
    if (!s_inited)
    {
        return RT_EOK;
    }

    s_monitor_run = RT_FALSE;
    if (s_monitor_thread != RT_NULL)
    {
        rt_uint32_t i;

        for (i = 0U; (i < 200U) && s_monitor_active; i++)
        {
            rt_thread_mdelay(10);
        }
        if (s_monitor_active)
        {
            return -RT_EBUSY;
        }
        /* Returning from the entry lets RT-Thread reclaim the dynamic thread.
         * The saved handle may already be freed: never delete it here. */
        s_monitor_thread = RT_NULL;
    }

    (void)bt656_stop();

    (void)HAL_DCMI_DeInit(&s_dcmi);
    (void)HAL_DMA_DeInit(&s_dma);
    NVIC_DisableIRQ(DCMI_IRQn);
#if !defined(DMA_SUPPORT_DYN_CHANNEL_ALLOC)
    NVIC_DisableIRQ(s_dma_cfg.dma_irq);
#endif

    if (s_ops->deinit != RT_NULL)
    {
        (void)s_ops->deinit();
    }

    s_inited = RT_FALSE;
    return RT_EOK;
}

int bt656_start(void)
{
    int ret;
    rt_base_t level;

    if ((!s_inited) || (s_ops == RT_NULL) || (s_fmt == RT_NULL))
    {
        return -RT_EIO;
    }
    ret = rt_mutex_take(&s_lifecycle, RT_WAITING_FOREVER);
    if (ret != RT_EOK)
    {
        return ret;
    }
    if (!s_monitor_run)
    {
        ret = -RT_EBUSY;
        goto out;
    }
    if (s_running)
    {
        goto out;
    }

    bt656_display_close();

    if (s_ops->configure != RT_NULL)
    {
        ret = s_ops->configure(s_fmt);
        if (ret != RT_EOK)
        {
            LOG_E("decoder configure failed: %d", ret);
            goto out;
        }
    }

    if (s_ops->wait_ready != RT_NULL)
    {
        ret = s_ops->wait_ready(800);
        if (ret != RT_EOK)
        {
            LOG_W("decoder lock not stable, continue");
        }
    }

    /* New session: black background, clean statistics and no stale wakeup */
    bt656_slots_reset(RT_TRUE, RT_FALSE, RT_TRUE);

    while (rt_sem_take(&s_sem, 0) == RT_EOK)
    {
    }
    if (s_frame_sem_inited)
    {
        while (rt_sem_take(&s_frame_sem, 0) == RT_EOK)
        {
        }
    }

    level = rt_hw_interrupt_disable();
    s_error = RT_FALSE;
    s_resync_pending = RT_FALSE;
    s_stall_pending = RT_FALSE;
    s_align_pending = RT_FALSE;
    s_link_down = RT_FALSE;
    s_link_down_cnt = 0U;
    s_link_up_cnt = 0U;
    s_realign_attempts = 0U;
    s_last_link_poll = 0U;
    s_last_recover = rt_tick_get();
    s_last_err_log = 0U;
    rt_hw_interrupt_enable(level);

    if (bt656_capture_begin() != RT_EOK)
    {
        LOG_E("dcmi dma start failed");
        ret = -RT_EIO;
        goto out;
    }

    /* Published only after the DMA is armed, so a concurrent bt656_get() never
     * observes a half-initialised session */
    level = rt_hw_interrupt_disable();
    s_running = RT_TRUE;
    rt_hw_interrupt_enable(level);

    if ((!s_link_down) && (!s_align_pending))
    {
        bt656_display_open();
    }

    LOG_I("started: %s, %u buffers%s, %u B/frame", s_fmt->name,
          (unsigned int)s_ops->buffer_count,
          (s_cap.xfer == BT656_XFER_RING) ? ", circular 2-frame DMA" : "",
          (unsigned int)s_fmt->frame_bytes);
    ret = RT_EOK;
out:
    rt_mutex_release(&s_lifecycle);
    return ret;
}

int bt656_stop(void)
{
    rt_base_t level;
    rt_uint32_t i;
    rt_err_t ret;

    if (!s_inited)
    {
        return RT_EOK;
    }
    /* Recovery temporarily clears s_running while rearming the DMA. */
    ret = rt_mutex_take(&s_lifecycle, RT_WAITING_FOREVER);
    if (ret != RT_EOK)
    {
        return ret;
    }
    if (!s_running)
    {
        rt_mutex_release(&s_lifecycle);
        return RT_EOK;
    }

    bt656_display_close();
    bt656_capture_stop();

    level = rt_hw_interrupt_disable();
    s_slot_writing = BT656_STREAM_NONE;
    for (i = 0U; i < s_cap.slots; i++)
    {
        s_slot[i].state = BT656_SLOT_FREE;
    }
    s_pending = RT_FALSE;
    rt_hw_interrupt_enable(level);

    /* Drop a notification that was queued for the session that just ended */
    while (rt_sem_take(&s_sem, 0) == RT_EOK)
    {
    }
    if (s_frame_sem_inited)
    {
        while (rt_sem_take(&s_frame_sem, 0) == RT_EOK)
        {
        }
    }

    LOG_I("stopped: %u frames, drop=%u err=%u", (unsigned int)s_frames,
          (unsigned int)s_dropped, (unsigned int)s_errors);
    rt_mutex_release(&s_lifecycle);
    return RT_EOK;
}

void bt656_stats(rt_uint32_t *frames, rt_uint32_t *dropped,
                 rt_uint32_t *errors)
{
    if (frames != RT_NULL)
    {
        *frames = s_frames;
    }
    if (dropped != RT_NULL)
    {
        *dropped = s_dropped;
    }
    if (errors != RT_NULL)
    {
        *errors = s_errors;
    }
}

int bt656_set_source(rt_uint8_t source)
{
    if ((s_ops == RT_NULL) || (s_ops->set_source == RT_NULL))
    {
        return -RT_EIO;
    }

    return s_ops->set_source(source);
}

const struct bt656_format *bt656_get_format(void)
{
    return s_fmt;
}

rt_uint16_t bt656_detect(void)
{
    if ((s_ops == RT_NULL) || (s_ops->detect == RT_NULL))
    {
        return 0U;
    }

    return s_ops->detect();
}

rt_uint8_t bt656_signal_locked(void)
{
    if ((s_ops == RT_NULL) || (s_ops->signal_locked == RT_NULL))
    {
        return 0U;
    }

    return s_ops->signal_locked();
}

/**
 * @brief DCMI frame event (runs from the DCMI interrupt).
 *
 * @details The event is raised on a blanking line, so no active pixel is being
 *          written. The start-up realignment runs here, in interrupt context:
 *          a thread-based Stop/Start could be delayed by the scheduler past
 *          the vertical blanking, into the active area, which leaves a
 *          permanent line offset in the ring.
 *
 *          The realign is one-shot: s_frame_wait is cleared when it is done,
 *          so the periodic frame events are no-ops afterwards.
 */
void HAL_DCMI_FrameEventCallback(DCMI_HandleTypeDef *hdcmi)
{
    rt_base_t level;
    rt_bool_t ok;

    (void)hdcmi;

    if (s_fmt == RT_NULL)
    {
        return;
    }

    level = rt_hw_interrupt_disable();
    if ((!s_frame_wait) || s_frame_busy)
    {
        rt_hw_interrupt_enable(level);
        return;
    }
    s_frame_busy = RT_TRUE;
    rt_hw_interrupt_enable(level);

    /* The event is on a blanking line: the restart only discards blanking
     * samples, never active pixels */
    (void)HAL_DCMI_Stop(&s_dcmi);
    bt656_slots_reset(RT_FALSE, RT_FALSE, RT_FALSE);

    ok = (HAL_DCMI_Start_DMA(&s_dcmi, DCMI_MODE_CONTINUOUS,
                             (uint32_t)bt656_buf_at(0),
                             s_cap.dma_words) == HAL_OK);

    level = rt_hw_interrupt_disable();
    s_frame_wait = RT_FALSE;
    s_frame_busy = RT_FALSE;
    s_frame_result = ok ? 1 : -RT_EIO;
    if (!ok)
    {
        s_errors++;
    }
    rt_hw_interrupt_enable(level);

    rt_sem_release(&s_frame_sem);
}

void HAL_DCMI_ErrorCallback(DCMI_HandleTypeDef *hdcmi)
{
    (void)hdcmi;

    if (s_running)
    {
        s_errors++;

        if (s_cap.xfer == BT656_XFER_RING)
        {
            /*
             * OVR/FSM/PACK means bytes were lost, so the fixed HT/TC boundaries
             * no longer match the frame start. The ring must be re-armed (and
             * one boundary discarded) to re-sync; that is done by the consumer
             * thread, this interrupt only raises the flag.
             */
            s_error = RT_TRUE;
        }
    }
}

void DCMI_IRQHandler(void)
{
    rt_interrupt_enter();
    HAL_DCMI_IRQHandler(&s_dcmi);
    rt_interrupt_leave();
}

#if !defined(DMA_SUPPORT_DYN_CHANNEL_ALLOC)
void DCMI_DMA_IRQHandler(void)
{
    rt_interrupt_enter();
    HAL_DMA_IRQHandler(&s_dma);
    rt_interrupt_leave();
}
#endif
