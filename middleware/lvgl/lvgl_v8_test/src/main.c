/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * LVGL v8 static page demo with measurement hooks.
 *
 * Serial protocol (lines starting with @@LVB are machine-readable):
 *   @@LVB READY <pages> <w>x<h>
 *   @@LVB PAGE <id> <name> <font>
 *   @@LVB CONTEXT <page> <stat_seq>   -- stat and standalone snap only
 *   @@LVB FPS  <fps> ms=<window>
 *   @@LVB CPU  <pct>
 *   @@LVB MEM  <heap_total> <heap_used> <heap_max>
 *   @@LVB MEMHEAP pool=<n> used=<n> max=<n> name=<name>   (one line per memheap)
 *   @@LVB SNAP <w>x<h> crc=0xXXXX      -- binary RGB565 follows this line
 *   @@LVB END
 */
#define LOG_TAG "lvbench"
#include <rtthread.h>
#include <rtdbg.h>
#include <rthw.h>       /* rt_hw_interrupt_disable/enable, not pulled in by rtthread.h */
#include <finsh.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <unistd.h>
#include "littlevgl2rtt.h"
#include "lv_ex_data.h"
#include "lvgl.h"
#include "bench_pages.h"
#include "bench_img.h"
#include "bench_font.h"

#if LV_COLOR_DEPTH != 16
    #error "LVGL v8 benchmark requires RGB565 color depth"
#endif
#if !LV_USE_SNAPSHOT
    #error "LVGL v8 benchmark requires snapshot support"
#endif
#if !defined(RT_USING_ULOG) || defined(ULOG_USING_ASYNC_OUTPUT)
    #error "LVGL v8 benchmark requires synchronous ulog for snapshot transfer"
#endif

#ifdef LV_USING_FREETYPE_ENGINE
    #include "lvsf/lvsf_font.h"
    #include "lvsf/lvsf_font_manager.h"
#endif

#ifdef RT_USING_DFS
    #include <dfs_posix.h>
#endif

#ifndef _WIN32
    #include "drv_flash.h"
#endif

/* ---------- DFS mount ------------------------------------------------- */

#ifdef RT_USING_DFS
static int mnt_init(void)
{
#ifndef _WIN32
    register_mtd_device(FS_REGION_START_ADDR, FS_REGION_SIZE, "flash0");
#endif
    if (dfs_mount("flash0", "/", "elm", 0, 0) == 0)
        rt_kprintf("fs: mount ok\n");
    else
        rt_kprintf("fs: mount FAILED\n");
    return RT_EOK;
}
INIT_ENV_EXPORT(mnt_init);
#endif

/* ---------- Measurement helpers -------------------------------------- */

/* Measure average refresh FPS over a 6 s window; invalidate the whole screen
 * every frame so partial-refresh differences do not skew the result */
#define FPS_WINDOW_MS 6000

static uint32_t measure_fps_window(void)
{
    lv_disp_t *d = lv_disp_get_default();
    if (!d) return 0;

    /* Render one frame first to reach a steady state */
    lv_obj_invalidate(lv_scr_act());
    lv_refr_now(NULL);

    rt_tick_t start_tick = rt_tick_get();
    const rt_tick_t target = rt_tick_from_millisecond(FPS_WINDOW_MS);
    uint32_t frames = 0;
    rt_tick_t elapsed;
    uint32_t elapsed_ms;

    while ((rt_tick_get() - start_tick) < target)
    {
        lv_obj_invalidate(lv_scr_act());
        lv_refr_now(NULL);
        frames++;
    }

    elapsed = rt_tick_get() - start_tick;
    elapsed_ms = (uint32_t)((uint64_t)elapsed * 1000u / RT_TICK_PER_SECOND);
    return elapsed_ms ? (uint32_t)((uint64_t)frames * 1000u / elapsed_ms) : 0;
}

/* CPU / memory snapshot (uses the CPU profiler and the RT-Thread heap API) */
extern float cpu_get_usage(void);

static void print_mem(void)
{
    rt_uint32_t total = 0, used = 0, max_used = 0;
    rt_memory_info(&total, &used, &max_used);
    rt_kprintf("@@LVB MEM %u %u %u\n", total, used, max_used);

#ifdef RT_USING_MEMHEAP
    /* Extra memheaps are registered besides the system heap (e.g. the PSRAM pool);
     * print each one separately so none is missed */
    struct rt_object_information *info = rt_object_get_information(RT_Object_Class_MemHeap);

    if (info)
    {
        struct rt_list_node *node;

        for (node = info->object_list.next; node != &info->object_list; node = node->next)
        {
            struct rt_memheap *mh = (struct rt_memheap *)rt_list_entry(node, struct rt_object, list);

            /* With RT_NAME_MAX=8 a truncated object name lacks '\0', so %s would
             * read past it; copy it into a local buffer and force-terminate it */
            char name[RT_NAME_MAX + 1];

            rt_memcpy(name, mh->parent.name, RT_NAME_MAX);
            name[RT_NAME_MAX] = '\0';

            /* Name goes last: even if it is bad, the leading numbers stay parseable */
            rt_kprintf("@@LVB MEMHEAP pool=%u used=%u max=%u name=%s\n",
                       (unsigned)mh->pool_size,
                       (unsigned)(mh->pool_size - mh->available_size),
                       (unsigned)mh->max_used_size,
                       name);
        }
    }
#endif
}

/* ---------- Snapshot ------------------------------------------------- */

/* Switch the console UART to a synchronous byte stream for the snapshot.
 *
 * RT-Thread has no control command that changes the TX mode of an already
 * opened serial device, and rt_device_open() keeps RT_DEVICE_FLAG_STREAM, so the
 * two bits have to be toggled in place. Restore only the bits cleared here.
 *
 *   - STREAM: the serial layer expands every '\n' into "\r\n", which would
 *     insert 0x0D bytes into the RGB565 payload.
 *   - DMA_TX: rt_device_write() returns the enqueued length while DMA is still
 *     reading the caller's buffer, so the snapshot would be freed too early.
 */
static rt_uint16_t bench_console_tx_binary(rt_device_t dev)
{
    rt_base_t level = rt_hw_interrupt_disable();
    rt_uint16_t cleared = dev->open_flag & (RT_DEVICE_FLAG_STREAM | RT_DEVICE_FLAG_DMA_TX);

    dev->open_flag &= ~(RT_DEVICE_FLAG_STREAM | RT_DEVICE_FLAG_DMA_TX);
    rt_hw_interrupt_enable(level);
    return cleared;
}

static void bench_console_tx_restore(rt_device_t dev, rt_uint16_t cleared)
{
    rt_base_t level = rt_hw_interrupt_disable();

    dev->open_flag |= cleared;
    rt_hw_interrupt_enable(level);
}

static uint32_t bench_do_snap(void)
{
    lv_img_dsc_t *snap = lv_snapshot_take(lv_scr_act(), LV_IMG_CF_TRUE_COLOR);
    if (!snap)
    {
        rt_kprintf("@@LVB SNAP ERR\n");
        return 0;
    }

    uint16_t crc = 0;
    uint32_t i, n = snap->header.w * snap->header.h;
    const uint16_t *pixels = (const uint16_t *)snap->data;
    for (i = 0; i < n; i++) crc += pixels[i];

    rt_device_t uart = rt_console_get_device();
    if (!uart) uart = rt_device_find("uart1"); /* fallback: the console is usually uart1 */
    uint32_t sent = 0;
    if (uart && ulog_init_ok())
    {
        char header[80];
        rt_size_t len = rt_snprintf(header, sizeof(header), "@@LVB SNAP %dx%d crc=0x%04x len=%u\r\n",
                                    snap->header.w, snap->header.h, crc, (unsigned)snap->data_size);
        const uint8_t *p = (const uint8_t *)snap->data;

        /* Pause before the header. A zero-length binary write takes the synchronous
         * ulog output lock even while paused, draining an in-flight ulog write. */
        log_pause(RT_TRUE);
        ulog_binary((rt_uint8_t *)header, 0, 0);
        rt_uint16_t cleared = bench_console_tx_binary(uart);
        rt_tick_t t0 = rt_tick_get();

        if (len > 0 && len < sizeof(header) && rt_device_write(uart, 0, header, len) == len)
        {
            while (sent < snap->data_size)
            {
                rt_size_t written = rt_device_write(uart, 0, p + sent, snap->data_size - sent);
                if (written == 0)
                {
                    if ((rt_tick_get() - t0) > rt_tick_from_millisecond(30000))
                        break;
                    rt_thread_mdelay(1);
                    continue;
                }
                sent += written;
            }
        }

        bench_console_tx_restore(uart, cleared);
        log_pause(RT_FALSE);
        if (sent != snap->data_size)
            LOG_E("Snapshot transfer incomplete: %u of %u bytes", (unsigned)sent, (unsigned)snap->data_size);
    }
    else
    {
        rt_kprintf("@@LVB SNAP UART_ERR\n");
    }

    lv_snapshot_free(snap);
    return sent;
}

/* ---------- Page switching + state ---------------------------------- */

static struct rt_semaphore g_req_done;
static struct rt_mutex g_req_lock;          /* one request in flight at a time */
static volatile int g_req_type;
static volatile int g_req_arg;
static int g_cur_page = -1;

enum { REQ_RUNNING = -1, REQ_NONE = 0, REQ_PAGE, REQ_LIST, REQ_READY, REQ_FPS, REQ_MEASURE, REQ_SNAP, REQ_STAT };

static int bench_request(int type, int arg); /* forward declaration for msh_cmd */

static void print_ready(void)
{
    rt_kprintf("@@LVB READY %d %dx%d\n", bench_page_count(),
               (int)lv_disp_get_hor_res(NULL), (int)lv_disp_get_ver_res(NULL));
}

static void show_page(int id)
{
    int n = bench_page_count();
    if (id < 0) id = n - 1;
    else if (id >= n) id = 0;

    bench_page_build(id);
    g_cur_page = id;

    rt_kprintf("@@LVB PAGE %d %s font=%s\n",
               id, bench_page_name(id),
               bench_font_available() ? "freetype" : "montserrat");
}

static void settle_on_page(void)
{
    int i;
    for (i = 0; i < 50; i++)
    {
        lv_task_handler();
        rt_thread_mdelay(20);
    }
}

static void run_full_measure(int page_id)
{
    show_page(page_id);
    settle_on_page();

    rt_kprintf("@@LVB FPS %u ms=%u\n", measure_fps_window(), (unsigned)FPS_WINDOW_MS);

    float cpu = cpu_get_usage();
    rt_kprintf("@@LVB CPU %.2f\n", cpu < 0 ? 0 : cpu);

    print_mem();

    uint32_t sent = bench_do_snap();
    rt_kprintf("@@LVB END sent=%u\n", (unsigned)sent);
}

/* stress-test variant: same as run_full_measure but skips the snapshot
 * transfer entirely. One full SNAP is 351 KB over a 1 Mbaud console,
 * taking ~2.8 s per round -- this is pure overhead when we only need
 * the MEM / MEMHEAP used series to spot leaks. */
static void run_stat_only(int page_id, unsigned stat_seq)
{
    show_page(page_id);
    rt_kprintf("@@LVB CONTEXT %d %u\n", g_cur_page, stat_seq);
    settle_on_page();

    rt_kprintf("@@LVB FPS %u ms=%u\n", measure_fps_window(), (unsigned)FPS_WINDOW_MS);

    float cpu = cpu_get_usage();
    rt_kprintf("@@LVB CPU %.2f\n", cpu < 0 ? 0 : cpu);

    print_mem();

    rt_kprintf("@@LVB END sent=0\n");
}

/* ---------- msh command --------------------------------------------- */

static int lvbench_cmd(int argc, char **argv)
{
    if (argc < 2)
    {
        rt_kprintf("usage: lvbench page <id> | next | prev | list | ready | fps | snap | measure <id> | stat <id>\n");
        return -1;
    }

    if (!rt_strcmp(argv[1], "page"))
    {
        if (argc < 3)
        {
            rt_kprintf("usage: lvbench page <id>\n");
            return -1;
        }
        return bench_request(REQ_PAGE, atoi(argv[2]));
    }
    if (!rt_strcmp(argv[1], "next"))  return bench_request(REQ_PAGE, g_cur_page + 1);
    if (!rt_strcmp(argv[1], "prev"))  return bench_request(REQ_PAGE, g_cur_page - 1);
    if (!rt_strcmp(argv[1], "list"))  return bench_request(REQ_LIST, 0);
    if (!rt_strcmp(argv[1], "ready")) return bench_request(REQ_READY, 0);

    if (!rt_strcmp(argv[1], "fps")) return bench_request(REQ_FPS, 0);
    if (!rt_strcmp(argv[1], "snap")) return bench_request(REQ_SNAP, 0);
    if (!rt_strcmp(argv[1], "measure"))
    {
        int id = (argc >= 3) ? atoi(argv[2]) : g_cur_page;
        return bench_request(REQ_MEASURE, id);
    }
    if (!rt_strcmp(argv[1], "stat"))
    {
        int id = (argc >= 3) ? atoi(argv[2]) : g_cur_page;
        return bench_request(REQ_STAT, id);
    }

    rt_kprintf("unknown: %s\n", argv[1]);
    return -1;
}
MSH_CMD_EXPORT_ALIAS(lvbench_cmd, lvbench, LVGL v8 static page demo);

/**
 * @brief Submit one command to the LVGL thread and wait for completion.
 * @param type Command to run.
 * @param arg Command argument.
 * @return Zero on completion, -1 on timeout or lock failure.
 */
static int bench_request(int type, int arg)
{
    rt_base_t level;
    rt_err_t err;

    if (rt_mutex_take(&g_req_lock, RT_WAITING_FOREVER) != RT_EOK)
        return -1;

    level = rt_hw_interrupt_disable();
    g_req_arg = arg;
    g_req_type = type;
    rt_hw_interrupt_enable(level);

    err = rt_sem_take(&g_req_done, rt_tick_from_millisecond(600000));

    if (err != RT_EOK)
    {
        /* A timeout can remove the waiter before it gets CPU time. In that
         * interval the worker may already have posted this command's token. */
        rt_enter_critical();
        if (g_req_type == REQ_NONE)
            rt_sem_trytake(&g_req_done);
        else
            g_req_type = REQ_NONE;
        rt_exit_critical();
    }

    rt_mutex_release(&g_req_lock);

    if (err != RT_EOK)
    {
        rt_kprintf("lvbench: request timeout\n");
        return -1;
    }
    return 0;
}

/* ---------- main ------------------------------------------------------- */

int main(void)
{
    rt_err_t ret;
    rt_base_t level;
    int type;
    int arg;
    unsigned stat_seq = 0; /* Zero identifies a boot with no completed stat request. */

    ret = littlevgl2rtt_init("lcd");
    if (ret != RT_EOK)
    {
        rt_kprintf("littlevgl2rtt_init failed: %d\n", ret);
        return ret;
    }

    rt_sem_init(&g_req_done, "lvbench", 0, RT_IPC_FLAG_FIFO);
    rt_mutex_init(&g_req_lock, "lvbench", RT_IPC_FLAG_PRIO);

    lv_ex_data_pool_init();
    bench_img_init();

#ifdef LV_USING_FREETYPE_ENGINE
    lvsf_font_manager_init(0);

    if (access("/font/DroidSansFallback_Simplified.ttf", 0) == 0)
    {
        if (lvsf_font_load_ex("/font/DroidSansFallback_Simplified.ttf", NULL) != 1)
            LOG_W("Failed to load DroidSansFallback_Simplified, using Montserrat fallback");
        else if (lvsf_font_set_default("DroidSansFallback_Simplified") != 0)
            LOG_W("Failed to set DroidSansFallback_Simplified as default");
        else
            LOG_I("DroidSansFallback_Simplified OK (default)");
    }
    else
    {
        LOG_W("TTF missing, using Montserrat fallback");
    }
#endif

    print_ready();

    show_page(0);

    while (1)
    {
        level = rt_hw_interrupt_disable();
        type = g_req_type;
        arg  = g_req_arg;
        if (type != REQ_NONE)
            g_req_type = REQ_RUNNING;
        rt_hw_interrupt_enable(level);

        if (type != REQ_NONE)
        {
            if (type == REQ_PAGE)   show_page(arg);
            else if (type == REQ_READY) print_ready();
            else if (type == REQ_LIST)
            {
                int i;
                for (i = 0; i < bench_page_count(); i++)
                    rt_kprintf("  %d: %s\n", i, bench_page_name(i));
            }
            else if (type == REQ_FPS)
            {
                show_page(g_cur_page);
                settle_on_page();
                rt_kprintf("@@LVB FPS %u ms=%u\n",
                           measure_fps_window(), (unsigned)FPS_WINDOW_MS);
            }
            else if (type == REQ_MEASURE) run_full_measure(arg);
            else if (type == REQ_STAT)
            {
                if (++stat_seq == 0)
                    stat_seq = 1;
                run_stat_only(arg, stat_seq);
            }
            else if (type == REQ_SNAP)
            {
                rt_kprintf("@@LVB CONTEXT %d %u\n", g_cur_page, stat_seq);
                uint32_t sent = bench_do_snap();
                rt_kprintf("@@LVB END sent=%u\n", (unsigned)sent);
            }

            /* Only this worker can mark a command running. After cancellation
             * the slot may already hold a new command. Keep the state change
             * and notification indivisible with respect to the submitter. */
            rt_enter_critical();
            if (g_req_type == REQ_RUNNING)
            {
                g_req_type = REQ_NONE;
                rt_sem_release(&g_req_done);
            }
            rt_exit_critical();
            continue;
        }

        rt_uint32_t delay = lv_task_handler();
        /* Invalidate the whole screen after each task_handler so the next frame is
         * a full redraw. This keeps the measurement independent of gpu_cfg
         * force_full (that flag stops taking effect after it is reset). */
        lv_obj_invalidate(lv_scr_act());
        if (delay == 0xFFFFFFFFu || delay > 50) delay = 50;
        rt_thread_mdelay(delay);
    }

    return RT_EOK;
}
