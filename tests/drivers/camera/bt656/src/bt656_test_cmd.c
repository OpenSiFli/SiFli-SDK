/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Host-side helpers: the seam through which the pytest suite gets a frame's
 * pixels out of the device (lab probe, or the UART dump below).
 *
 * The snapshot is copied into a private buffer rather than reported as the
 * driver's own slot address, because the borrow contract covers that buffer
 * only until release(), and a dump holds the frame for the seconds a serial
 * transfer takes.
 */

#include <rtthread.h>
#include <stdlib.h>
#include <string.h>

#include <board.h>

#include "bt656.h"
#include "mem_section.h"

/*
 * AHD is the largest supported frame (1280x720, two bytes per pixel) and does
 * not fit in HCPU SRAM. The frambuf section is what the display examples use
 * for canvases; this project has no display, so the region is unused otherwise.
 */
#define SNAP_BYTES  (1280U * 720U * 2U)

#define SNAP_B64_IN     3072U   /* payload bytes per encoded block, multiple of 3 */
#define SNAP_B64_OUT    4096U   /* 4/3 of SNAP_B64_IN, the whole block, no padding */
#define SNAP_B64_LINE   120U    /* base64 columns per printed line */

L2_NON_RET_BSS_SECT(frambuf, ALIGN(64) static rt_uint8_t g_snapshot[SNAP_BYTES]);

/*: Geometry of the frame currently held in g_snapshot, set by snap_take(). */
struct snap_info
{
    rt_uint32_t bytes;      /**< Valid bytes, the whole frame as the driver reported it */
    rt_uint32_t seq;        /**< Frame sequence number of that frame */
    rt_uint16_t width;      /**< Active pixel width */
    rt_uint16_t height;     /**< Active lines */
    rt_uint16_t stride;     /**< Bytes per line inside the driver buffer */
    rt_uint8_t  locked;     /**< 1: the decoder is locked to a source */
};

static struct snap_info g_snap;

/**
 * @brief  Take one frame from the driver into g_snapshot.
 *
 * @details On failure g_snap.bytes still holds the size the driver reported, so
 *          the caller can tell "the frame does not fit" from "no frame". The
 *          driver's slot is released before returning: nothing below the copy
 *          runs against a buffer DMA may still be writing.
 *
 * @return Error code; RT_EOK when g_snapshot holds a whole frame.
 */
static int snap_take(void)
{
    struct bt656_frame frame;
    int ret;

    /* start() is a no-op when capture is already up, so these commands do not
     * depend on what ran before them. */
    ret = bt656_start();
    if (ret != RT_EOK)
    {
        return ret;
    }

    ret = bt656_get(&frame, 3000);
    if (ret != RT_EOK)
    {
        return ret;
    }

    g_snap.bytes = frame.bytes;
    g_snap.width = frame.width;
    g_snap.height = frame.height;
    g_snap.stride = frame.stride;
    g_snap.seq = frame.seq;
    g_snap.locked = bt656_signal_locked() ? 1U : 0U;

    if (frame.bytes > sizeof(g_snapshot))
    {
        bt656_release(&frame);
        return -RT_EINVAL;
    }

    memcpy(g_snapshot, frame.data, frame.bytes);

    /* The probe reads physical RAM and bypasses the data cache, so a dirty line
     * would hand it the previous snapshot; the CMSIS helper works on whole
     * lines. */
    SCB_CleanDCache_by_Addr((uint32_t *)g_snapshot,
                            (int32_t)((frame.bytes + 31U) & ~31U));

    bt656_release(&frame);
    return RT_EOK;
}

/**
 * @brief  Print why snap_take() failed, in the tag's own vocabulary.
 *
 * @param[in] tag "SNAP" or "DUMP": the prefix the pytest suite keys on.
 * @param[in] ret Value snap_take() returned.
 */
static void snap_report_error(const char *tag, int ret)
{
    if (g_snap.bytes > sizeof(g_snapshot))
    {
        rt_kprintf("%s err=-E2BIG bytes=%u cap=%u\n", tag, g_snap.bytes,
                   (rt_uint32_t)sizeof(g_snapshot));
    }
    else
    {
        rt_kprintf("%s err=%d\n", tag, ret);
    }
}

/**
 * @brief  Copy the newest frame into the snapshot buffer and report its address.
 *
 * @details The line it prints is the contract with the probe path of pytest:
 *          addr, length and the geometry the driver reported for that very
 *          frame, so the host never has to assume a resolution.
 */
static int bt656test_snapshot(int argc, char **argv)
{
    int ret;

    (void)argc;
    (void)argv;

    ret = snap_take();
    if (ret != RT_EOK)
    {
        snap_report_error("SNAP", ret);
        return ret;
    }

    rt_kprintf("SNAP addr=0x%08x bytes=%u w=%u h=%u seq=%u signal=%s\n",
               (rt_uint32_t)(rt_ubase_t)g_snapshot, g_snap.bytes,
               g_snap.width, g_snap.height, g_snap.seq,
               g_snap.locked ? "locked" : "blue_screen");
    return RT_EOK;
}
MSH_CMD_EXPORT_ALIAS(bt656test_snapshot, bt656test_snapshot,
                     copy one frame to the snapshot buffer);

/**
 * @brief  Print what the driver currently believes about the input.
 */
static int bt656test_info(int argc, char **argv)
{
    const struct bt656_format *fmt;
    rt_uint32_t frames = 0U;
    rt_uint32_t dropped = 0U;
    rt_uint32_t errors = 0U;

    (void)argc;
    (void)argv;

    (void)bt656_init();

    fmt = bt656_get_format();
    if (fmt != RT_NULL)
    {
        rt_kprintf("format=%s %ux%u stride=%u %s\n", fmt->name, fmt->width,
                   fmt->height, fmt->stride,
                   fmt->interlace ? "interlaced" : "progressive");
    }
    else
    {
        rt_kprintf("format=none\n");
    }

    bt656_stats(&frames, &dropped, &errors);
    rt_kprintf("chip=0x%04x signal=%s captured=%u dropped=%u errors=%u\n",
               bt656_detect(), bt656_signal_locked() ? "locked" : "no_lock",
               frames, dropped, errors);
    return RT_EOK;
}
MSH_CMD_EXPORT_ALIAS(bt656test_info, bt656test_info,
                     print the BT.656 driver status);

/**
 * @brief  Borrow and return N frames, then report the success rate.
 *
 * @details The host asserts on the printed counts, so this measures the driver
 *          over many boundaries instead of trusting one lucky get(). A timeout
 *          is reported, not retried: a high count is what a healthy bench looks
 *          like, and hiding it would make a marginal source look fine.
 */
static int bt656test_stress(int argc, char **argv)
{
    struct bt656_frame frame;
    rt_int32_t count = 100;
    rt_int32_t ok = 0;
    rt_int32_t timeout = 0;
    rt_int32_t other = 0;
    rt_int32_t i;
    int ret;

    if (argc > 1)
    {
        count = (rt_int32_t)atoi(argv[1]);
    }
    if ((count <= 0) || (count > 10000))
    {
        rt_kprintf("STRESS err=-EINVAL count\n");
        return -RT_EINVAL;
    }

    ret = bt656_start();
    if (ret != RT_EOK)
    {
        rt_kprintf("STRESS err=%d start\n", ret);
        return ret;
    }

    for (i = 0; i < count; i++)
    {
        ret = bt656_get(&frame, 500);
        if (ret == RT_EOK)
        {
            bt656_release(&frame);
            ok++;
        }
        else if (ret == -RT_ETIMEOUT)
        {
            timeout++;
        }
        else
        {
            other++;
        }
    }

    (void)bt656_stop();

    rt_kprintf("STRESS ok=%d timeout=%d other=%d of %d\n", ok, timeout, other,
               count);

    /* More than one frame in five missing is not a bench worth trusting. */
    return (ok * 5 > count * 4) ? RT_EOK : -RT_ERROR;
}
MSH_CMD_EXPORT_ALIAS(bt656test_stress, bt656test_stress,
                     borrow N frames and print the success rate);

/* -- UART dump ------------------------------------------------------------ */

/*
 * Text, not raw bytes: the lab agent decodes the console as UTF-8 with
 * replacement characters, so a non-ASCII byte would arrive as U+FFFD and
 * corrupt the frame silently. Base64 is the only encoding both a plain serial
 * port and the agent carry unchanged.
 */

/*: Nibble table for CRC-32/ISO-HDLC (poly 0xEDB88320, reflected). */
static const rt_uint32_t g_crc32_nibble[16] =
{
    0x00000000U, 0x1DB71064U, 0x3B6E20C8U, 0x26D930ACU,
    0x76DC4190U, 0x6B6B51F4U, 0x4DB26158U, 0x5005713CU,
    0xEDB88320U, 0xF00F9344U, 0xD6D6A3E8U, 0xCB61B38CU,
    0x9B64C2B0U, 0x86D3D2D4U, 0xA00AE278U, 0xBDBDF21CU,
};

/**
 * @brief  CRC-32 of a buffer, the value zlib.crc32() returns on the host.
 *
 * @param[in] p Bytes to checksum.
 * @param[in] n Byte count.
 * @return CRC-32.
 */
static rt_uint32_t dump_crc32(const rt_uint8_t *p, rt_uint32_t n)
{
    rt_uint32_t crc = 0xFFFFFFFFU;
    rt_uint32_t i;

    for (i = 0U; i < n; i++)
    {
        crc ^= (rt_uint32_t)p[i];
        crc = (crc >> 4) ^ g_crc32_nibble[crc & 0x0FU];
        crc = (crc >> 4) ^ g_crc32_nibble[crc & 0x0FU];
    }
    return ~crc;
}

/**
 * @brief  Write a whole buffer to a device.
 *
 * @details rt_device_write() may accept only part of it, and returns 0 while the
 *          TX ring is full, so a single call is not enough for a frame. A stall
 *          of about five seconds is treated as a dead console instead of
 *          spinning forever on a link that will never drain.
 *
 * @param[in] dev Console device.
 * @param[in] p   Bytes to send.
 * @param[in] n   Byte count.
 * @return Error code.
 */
static int dump_write_all(rt_device_t dev, const rt_uint8_t *p, rt_size_t n)
{
    rt_uint32_t stalls = 0U;

    while (n > 0U)
    {
        rt_size_t w = rt_device_write(dev, 0, p, n);

        if (w == 0U)
        {
            if (++stalls > 5000U)
            {
                return -RT_EIO;
            }
            rt_thread_mdelay(1);
            continue;
        }
        if (w > n)
        {
            w = n;
        }
        stalls = 0U;
        p += w;
        n -= w;
    }
    return RT_EOK;
}

/**
 * @brief  Base64-encode one block.
 *
 * @param[in]  in  Input bytes.
 * @param[in]  n   Byte count.
 * @param[out] out Caller buffer of at least 4 * ((n + 2) / 3) bytes.
 * @return Number of characters written, padding included.
 */
static rt_uint32_t dump_b64_encode(const rt_uint8_t *in, rt_uint32_t n, char *out)
{
    static const char tab[] =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    rt_uint32_t i = 0U;
    rt_uint32_t o = 0U;

    while ((i + 3U) <= n)
    {
        rt_uint32_t v = ((rt_uint32_t)in[i] << 16) |
                        ((rt_uint32_t)in[i + 1U] << 8) |
                        (rt_uint32_t)in[i + 2U];

        out[o++] = tab[(v >> 18) & 0x3FU];
        out[o++] = tab[(v >> 12) & 0x3FU];
        out[o++] = tab[(v >> 6) & 0x3FU];
        out[o++] = tab[v & 0x3FU];
        i += 3U;
    }

    if ((n - i) == 1U)
    {
        rt_uint32_t v = (rt_uint32_t)in[i] << 16;

        out[o++] = tab[(v >> 18) & 0x3FU];
        out[o++] = tab[(v >> 12) & 0x3FU];
        out[o++] = '=';
        out[o++] = '=';
    }
    else if ((n - i) == 2U)
    {
        rt_uint32_t v = ((rt_uint32_t)in[i] << 16) |
                        ((rt_uint32_t)in[i + 1U] << 8);

        out[o++] = tab[(v >> 18) & 0x3FU];
        out[o++] = tab[(v >> 12) & 0x3FU];
        out[o++] = tab[(v >> 6) & 0x3FU];
        out[o++] = '=';
    }

    return o;
}

/**
 * @brief  Send a byte range as base64 lines.
 *
 * @details Lines are wrapped for the transcript's sake, not the decoder's: the
 *          host drops whitespace before decoding, so a short final line per
 *          block is legal. The return value is payload bytes actually sent, so a
 *          console that dies mid-frame is reported by the END line rather than
 *          looking like a complete transfer.
 *
 * @param[in] dev Console device.
 * @param[in] src First byte of the range.
 * @param[in] len Range length.
 * @return Payload bytes fully written.
 */
static rt_uint32_t dump_send_b64(rt_device_t dev, const rt_uint8_t *src,
                                 rt_uint32_t len)
{
    static char enc[SNAP_B64_OUT];
    static const char crlf[2] = { '\r', '\n' };
    rt_uint32_t done = 0U;

    while (done < len)
    {
        rt_uint32_t remain = len - done;
        rt_uint32_t n = (remain > SNAP_B64_IN) ? SNAP_B64_IN : remain;
        rt_uint32_t chars = dump_b64_encode(src + done, n, enc);
        rt_uint32_t o;

        for (o = 0U; o < chars; o += SNAP_B64_LINE)
        {
            rt_uint32_t part = chars - o;

            if (part > SNAP_B64_LINE)
            {
                part = SNAP_B64_LINE;
            }
            if ((dump_write_all(dev, (const rt_uint8_t *)enc + o, part) != RT_EOK) ||
                    (dump_write_all(dev, (const rt_uint8_t *)crlf, 2U) != RT_EOK))
            {
                return done;
            }
        }
        done += n;
    }
    return done;
}

/**
 * @brief  Send one frame over the console as base64 text for host decoding.
 *
 * @details Wire contract, one frame per invocation:
 *
 *            BT656_DUMP_BEGIN w=<px> h=<lines> stride=<bytes> total=<bytes>
 *                             off=<bytes> len=<bytes> seq=<n> signal=<state>
 *                             fmt=UYVY crc32=0x<8 hex>
 *            <base64 of [off, off+len), wrapped at 120 columns>
 *            BT656_DUMP_END len=<bytes> sent=<bytes> crc32=0x<8 hex>
 *
 *          crc32 is CRC-32/ISO-HDLC over the dumped range, the value
 *          zlib.crc32() returns, so a corrupted or truncated transfer is
 *          rejected before it is taken for a picture. fmt is fixed because the
 *          driver only emits packed YUV422 in UYVY order.
 *
 * @param[in] argc Optional: <off> [len].
 * @param[in] argv See argc.
 * @return Error code.
 */
static int bt656test_uart_dump(int argc, char **argv)
{
    rt_device_t console;
    rt_uint32_t off = 0U;
    rt_uint32_t len = 0U;
    rt_uint32_t crc;
    rt_uint32_t sent;
    int ret;

    console = rt_console_get_device();
    if (console == RT_NULL)
    {
        rt_kprintf("DUMP err=-EIO console\n");
        return -RT_EIO;
    }

    ret = snap_take();
    if (ret != RT_EOK)
    {
        snap_report_error("DUMP", ret);
        return ret;
    }

    if (argc > 1)
    {
        off = (rt_uint32_t)strtoul(argv[1], RT_NULL, 0);
    }
    if (argc > 2)
    {
        len = (rt_uint32_t)strtoul(argv[2], RT_NULL, 0);
    }

    if (off >= g_snap.bytes)
    {
        rt_kprintf("DUMP err=-EINVAL off=%u total=%u\n", off, g_snap.bytes);
        return -RT_EINVAL;
    }
    if ((len == 0U) || ((off + len) > g_snap.bytes))
    {
        len = g_snap.bytes - off;
    }

    crc = dump_crc32(g_snapshot + off, len);

    /* One rt_kprintf would be truncated: it formats into RT_CONSOLEBUF_SIZE
     * (128 bytes here). No newline in the first call, so the host reads one
     * line. */
    rt_kprintf("BT656_DUMP_BEGIN w=%u h=%u stride=%u total=%u off=%u len=%u",
               g_snap.width, g_snap.height, g_snap.stride, g_snap.bytes,
               off, len);
    rt_kprintf(" seq=%u signal=%s fmt=UYVY crc32=0x%08X\n",
               g_snap.seq, g_snap.locked ? "locked" : "blue_screen", crc);

    sent = dump_send_b64(console, g_snapshot + off, len);

    rt_kprintf("BT656_DUMP_END len=%u sent=%u crc32=0x%08X\n", len, sent, crc);

    return (sent == len) ? RT_EOK : -RT_EIO;
}
MSH_CMD_EXPORT_ALIAS(bt656test_uart_dump, bt656test_uart_dump,
                     dump one frame over the console as base64);
