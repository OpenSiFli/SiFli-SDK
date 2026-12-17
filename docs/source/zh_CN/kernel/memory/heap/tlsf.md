# TLSF 内存分配器

SDK 提供基于 **TLSF（Two-Level Segregated Fit，二级隔离适配）** 的动态内存分配器（头文件为 _rttlsf.h_ ，通过 _rtthread.h_ 自动引入），支持以下两种使用方式：

- **作为系统主堆（`RT_USING_TLSF`）**：接管标准 `rt_malloc()` / `rt_realloc()` / `rt_calloc()` / `rt_free()` 接口，适用于需要全局恒定分配耗时的工程。
- **作为多实例独立内存堆（`RT_USING_TLSF_HEAP`）**：通过 `struct rt_tlsf_heap` 对象与 `rt_tlsf_*` 接口管理指定内存段（如独立 PSRAM 分区、GUI 渲染池、音频解码池），可与系统默认的 `Small Memory`、`SLAB` 或 `Memheap` 主堆同时使用。

## 主要特性与使用约束

- **时间确定性**：单个堆内的空闲块查找、切分及相邻空闲块合并均为 `O(1)` 恒定时间复杂度，不随运行期碎片数量增长而变慢（多线程信号量竞争、系统主堆后备池链表遍历以及 `rt_tlsf_free()` 按地址查找所属堆的开销不在该 `O(1)` 核心路径内）。
- **内存开销（32 位平台）**：
  - **已分配块头部**：每块固定占用 `4 B`（最小分配净载荷为 `12 B`；开启 `RT_USING_MEMTRACE` 调试时每块额外增加 `16 B` 追踪头）。
  - **堆控制表开销**：调用 `rt_tlsf_init()` 时，会在**首个内存池（Primary Pool）**起始处占用约 `0.95 KB ~ 2.7 KB`（取决于二级细分数与最大池容量配置，见下文配置说明）；后续通过 `rt_tlsf_add_pool()` 追加的辅助内存池仅占 `36 B` 池头。
- **使用约束**：
  - **内存池最小尺寸**：因首池需存放控制表，建议单个 TLSF 堆的首池容量不小于 `16 KB`（`< 16 KB` 的小缓冲区建议使用 `Small Memory` 或静态 `rt_mempool`）。
  - **禁止在中断中调用**：所有 `rt_tlsf_*` 分配、释放及扩池接口内部使用信号量加锁，仅限线程上下文调用，不可在中断服务函数（ISR）中调用。
  - **双核 LCPU ROM 限制**：在 LCPU 工程（`BF0_LCPU`）中，系统主堆符号固化在 ROM 内，不能启用 `RT_USING_TLSF` 替换 LCPU 主堆（HCPU 无此限制；多实例 `RT_USING_TLSF_HEAP` 在 HCPU/LCPU 均不受此限制）。

---

## 配置说明

在 `menuconfig` 中进入 `RT-Thread Kernel -> Memory Management` 进行配置：

```text
RT-Thread Kernel  --->
    Memory Management  --->
        [*] Using TLSF memory heap object  --->
            (5) TLSF second-level subdivision log2 (4=16 bins, 5=32 bins)
            (26) TLSF maximum pool size log2 (bytes)
            Dynamic Memory Management (TLSF Algorithm)  --->
                (X) TLSF Algorithm
        [ ] Enable memory trace
```

### 配置宏说明

| 配置宏 | 默认值 | 说明 |
| :--- | :---: | :--- |
| `RT_USING_TLSF_HEAP` | `n` | 启用多实例 `struct rt_tlsf_heap` 对象及 `rt_tlsf_*` 接口，不改变系统默认主堆算法。 |
| `RT_USING_TLSF` | `n` | 将系统主堆（`rt_malloc`）切换为 TLSF 算法，选中后会自动启用 `RT_USING_TLSF_HEAP`。 |
| `RT_TLSF_SL_INDEX_COUNT_LOG2` | `5` | 二级线性细分指数（范围 `4..5`）。`5`（32 等分）块大小向上取整粒度更细（最大约 `3.1%`）；`4`（16 等分，最大约 `6.25%`）可将首池控制表体积减半。 |
| `RT_TLSF_FL_INDEX_MAX` | `26` | 单个内存池支持的最大字节容量指数（范围 `15..30`）。默认 `26` 支持单池最大 `64 MB`（`1 << 26`）；若仅管理较小 RAM 池，调小该值可进一步缩减控制表体积。 |
| `RT_USING_MEMTRACE` | `n` | 启用内存追踪调试，记录每次分配的调用点返回地址与系统 Tick，并导出 `memcheck` 和 `memtrace` 命令。 |

不同参数组合对应的首池静态控制表占用参考（32 位平台）：

| `RT_TLSF_SL_INDEX_COUNT_LOG2` | `RT_TLSF_FL_INDEX_MAX` | 单池最大容量 | 首池静态控制开销 | 适用场景 |
| :---: | :---: | :---: | :---: | :--- |
| `5`（默认） | `26`（默认） | `64 MB` | 约 `2.7 KB` | 默认配置，适合 HCPU 主堆及常规 SRAM / PSRAM 内存池 |
| `4` | `26` | `64 MB` | 约 `1.4 KB` | 需要管理大跨度内存池、同时希望缩减控制表占用 |
| `4` | `20` | `1 MB` | 约 `0.95 KB` | 数十 KB 至 `1 MB` 以内的紧凑型 SRAM 独立内存池 |

### 常用 _proj.conf_ 配置示例

- **将系统主堆切换为 TLSF（同时可用 `rt_malloc` 与 `rt_tlsf_*`）**：
  ```ini
  CONFIG_RT_USING_TLSF=y
  ```
- **保持原有系统主堆不变，仅开启 `rt_tlsf_*` 多实例接口**：
  ```ini
  CONFIG_RT_USING_TLSF_HEAP=y
  ```
- **针对 `1 MB` 以内紧凑 SRAM 池缩减控制表体积**：
  ```ini
  CONFIG_RT_USING_TLSF_HEAP=y
  CONFIG_RT_TLSF_SL_INDEX_COUNT_LOG2=4
  CONFIG_RT_TLSF_FL_INDEX_MAX=20
  ```

---

## 使用方法与示例

### 1. 作为系统主堆使用及多内存段扩展

开启 `CONFIG_RT_USING_TLSF=y` 后，应用代码直接使用标准 `rt_malloc()`、`rt_calloc()`、`rt_realloc()`、`rt_free()` 即可。若板级存在多段物理不连续的内存区域，可通过以下两种方式将其纳入 `rt_malloc()` 分配范围：

#### 方式一：直接向系统主堆追加内存池（`rt_system_heap_add_pool`）

适合将同类型 RAM 的多个空闲段直接合并进系统主堆统一分配：

```c
#include <rtthread.h>

ALIGN(4) static uint8_t s_extra_sram[32 * 1024];

void app_expand_system_heap(void)
{
    rt_err_t err = rt_system_heap_add_pool(s_extra_sram,
                                           s_extra_sram + sizeof(s_extra_sram));
    RT_ASSERT(err == RT_EOK);
}
```

#### 方式二：挂载独立 `rt_tlsf_heap` 作为主堆后备池（`rt_tlsf_add_to_sys`）

适合“优先分配高速 L1 SRAM 主堆，空间不足时自动溢出到外部 PSRAM 堆，同时支持显式从 PSRAM 堆分配大块内存”的场景：

```c
#include <rtthread.h>
#include "mem_section.h"

L2_CACHE_NON_RET_BSS_SECT_BEGIN(ext_psram_heap)
ALIGN(32) static uint8_t s_psram_arena[2 * 1024 * 1024] L2_CACHE_NON_RET_BSS_SECT(ext_psram_heap);
L2_CACHE_NON_RET_BSS_SECT_END

static struct rt_tlsf_heap s_psram_heap;

void app_init_fallback_heap(void)
{
    rt_err_t err;

    err = rt_tlsf_init(&s_psram_heap, "psram_fb", s_psram_arena, sizeof(s_psram_arena));
    RT_ASSERT(err == RT_EOK);

    /* 挂载后，当默认主堆空间不足时 rt_malloc() 会自动回退至 s_psram_heap */
    err = rt_tlsf_add_to_sys(&s_psram_heap);
    RT_ASSERT(err == RT_EOK);
}
```

如需解除后备挂载关系，请先释放该堆上所有活跃分配块，再调用 `rt_tlsf_remove_from_sys(&s_psram_heap)`（若堆上仍有未释放块或并发访问则返回 `-RT_EBUSY`）。

---

### 2. 创建独立多实例内存堆与动态增减内存池

开启 `CONFIG_RT_USING_TLSF_HEAP=y`（或 `CONFIG_RT_USING_TLSF=y`）后，可在任意静态数组或指定物理地址区间上创建相互隔离的 `struct rt_tlsf_heap` 实例，并支持运行期通过 `rt_tlsf_add_pool()` / `rt_tlsf_remove_pool()` 动态挂载和卸载辅助内存池：

```c
#include <rtthread.h>
#include "mem_section.h"

L2_CACHE_NON_RET_BSS_SECT_BEGIN(gfx_pools)
ALIGN(32) static uint8_t s_gfx_main_pool[256 * 1024] L2_CACHE_NON_RET_BSS_SECT(gfx_pools);
ALIGN(32) static uint8_t s_gfx_temp_pool[128 * 1024] L2_CACHE_NON_RET_BSS_SECT(gfx_pools);
L2_CACHE_NON_RET_BSS_SECT_END

static struct rt_tlsf_heap s_gfx_heap;

int gfx_tlsf_example(void)
{
    rt_err_t err;
    rt_uint32_t total, used, max_used;

    /* 1. 初始化独立 TLSF 堆实例 */
    err = rt_tlsf_init(&s_gfx_heap, "gfx_heap", s_gfx_main_pool, sizeof(s_gfx_main_pool));
    if (err != RT_EOK)
    {
        return -1;
    }

    /* 2. 动态追加一段非连续辅助内存池（例如临时借用空闲缓冲区） */
    err = rt_tlsf_add_pool(&s_gfx_heap, s_gfx_temp_pool, sizeof(s_gfx_temp_pool));
    RT_ASSERT(err == RT_EOK);

    /* 3. 分配、调整大小与清零分配 */
    void *buf = rt_tlsf_alloc(&s_gfx_heap, 256);
    void *new_buf = rt_tlsf_realloc(&s_gfx_heap, buf, 512);
    if (new_buf != RT_NULL)
    {
        buf = new_buf;
    }
    void *arr = rt_tlsf_calloc(&s_gfx_heap, 64, sizeof(uint32_t));

    /* 4. 查询使用统计 */
    rt_tlsf_info(&s_gfx_heap, &total, &used, &max_used);
    rt_kprintf("gfx_heap: total=%u, used=%u, max_used=%u\n", total, used, max_used);

    /* 5. 释放内存（已知所属 heap 时优先使用 rt_tlsf_heap_free） */
    rt_tlsf_heap_free(&s_gfx_heap, arr);
    rt_tlsf_heap_free(&s_gfx_heap, buf);

    /* 6. 卸载辅助内存池（若该辅助池内仍有未释放块，会返回 -RT_EBUSY） */
    err = rt_tlsf_remove_pool(&s_gfx_heap, s_gfx_temp_pool);
    RT_ASSERT(err == RT_EOK);

    /* 7. 注销堆实例 */
    rt_tlsf_detach(&s_gfx_heap);
    return 0;
}
```

---

### 3. 按字节对齐分配（外设对齐与 PSRAM D-Cache 行对齐）

SDK 默认配置下片内 SRAM 不经过 D-Cache，而外部 PSRAM 开启了 D-Cache（Cache Line 为 `32` 字节）。当 TLSF 堆建立在 Cacheable PSRAM 上，且分配的缓冲区需交由外设 DMA 写入并调用 `mpu_dcache_invalidate()`（`SCB_InvalidateDCache_by_Addr`）按行作废缓存，或外设本身对起始地址有特定对齐要求时，可使用 `rt_tlsf_memalign()` 按 `32` 字节（或其他 2 的幂次）对齐起始地址与长度，避免按行作废缓存时丢弃同一 Cache Line 内相邻堆块的头部或数据：

```c
#include <rtthread.h>

#define DCACHE_LINE_SIZE ((rt_size_t)32U)

void *alloc_psram_dma_buf(struct rt_tlsf_heap *heap, rt_size_t len)
{
    if (len == 0U || len > ((rt_size_t)-1) - (DCACHE_LINE_SIZE - 1U))
    {
        return RT_NULL;
    }
    /* align 参数必须为 2 的幂次（如 8、16、32、64、4096） */
    return rt_tlsf_memalign(heap, DCACHE_LINE_SIZE, RT_ALIGN(len, DCACHE_LINE_SIZE));
}
```

> **注意**：`rt_tlsf_memalign(&heap, align, size)` 返回的是原生 TLSF 内存块指针，**直接使用 `rt_tlsf_heap_free(&heap, ptr)` 或 `rt_tlsf_free(ptr)` 释放**（`RT_NULL` 安全忽略），也可直接传给 `rt_tlsf_size()`，请勿对其调用系统主堆的 `rt_free_align()`。虽然该指针也可合法传给 `rt_tlsf_realloc()`，但当无法原地扩容而重新分配新块搬迁时，新地址仅保证基础对齐（32 位平台为 `4` 字节，64 位平台为 `8` 字节），**不会保留原有的高阶对齐（如 `32` 字节）**；若扩容后仍需高阶对齐，请重新调用 `rt_tlsf_memalign()` 分配并拷贝数据后释放旧块。

---

### 4. 对接第三方库自定义分配器回调

对接 LVGL、cJSON 等自定义内存分配接口时，注意区分两种释放函数：

- **`rt_tlsf_heap_free(&heap, ptr)`**：已知该指针属于哪个 `heap` 实例时使用，省去全局堆链表查找，仅在该 `heap` 的内存池链表内校验归属（单池为常数时间，多池为 `O(池数量)`）并以 `O(1)` 完成核心块合并与归还，开销最低。
- **`rt_tlsf_free(ptr)`**：回调参数不携带 `heap` 句柄、且指针可能来自多个已注册 `struct rt_tlsf_heap` 实例时使用，内部自动按地址范围查找所属堆并释放。

```c
#include <rtthread.h>

static struct rt_tlsf_heap s_ui_heap;
ALIGN(4) static uint8_t s_ui_pool[64 * 1024];

/* 在注册或使用以下回调前，必须先初始化并确认返回 RT_EOK */
rt_err_t ui_heap_init(void)
{
    return rt_tlsf_init(&s_ui_heap, "ui_heap", s_ui_pool, sizeof(s_ui_pool));
}

void *custom_malloc_cb(size_t size)
{
    return rt_tlsf_alloc(&s_ui_heap, size);
}

void *custom_realloc_cb(void *ptr, size_t new_size)
{
    return rt_tlsf_realloc(&s_ui_heap, ptr, new_size);
}

void custom_free_cb(void *ptr)
{
    /* 单一固定堆直接调用 rt_tlsf_heap_free；多堆混用场景可调用 rt_tlsf_free(ptr) */
    rt_tlsf_heap_free(&s_ui_heap, ptr);
}
```

---

## 调试诊断与平台联动

### 1. 查看 TLSF 堆水位（`list_tlsf`）

开启 FinSH / MSH 后，在串口终端输入 `list_tlsf` 可查看所有已注册 TLSF 堆实例（包含 TLSF 系统主堆 `heap` 及用户创建的独立实例）的运行状态：

```text
msh />list_tlsf
name     pool_size  usable     used       max_used   available
-------- ---------- ---------- ---------- ---------- ----------
heap     321020     318320     57108      108176     261212
gfx_heap 262144     259444     65536      131072     193908
```

- `pool_size`：初始化及追加内存池的原始物理总字节数。
- `usable`：扣除控制表与池头后的可分配总字节数。
- `used` / `max_used`：当前已分配字节数与历史最高水位（含块头开销）。
- `available`：当前剩余可分配字节数。

### 2. 堆完整性自检（`rt_tlsf_check` / `memcheck`）

怀疑发生数组写越界破坏堆结构时：
- 对任意独立 `struct rt_tlsf_heap` 实例，可在代码中随时调用 `rt_tlsf_check(&heap)`（无需开启 `RT_USING_MEMTRACE`），返回 `RT_EOK` 表示块链与位图一致，返回 `-RT_ERROR` 表示检测到损坏。
- 对 TLSF 系统主堆，开启 `CONFIG_RT_USING_MEMTRACE=y` 后可在串口执行 `memcheck` 或在代码中调用 `memcheck()`。

### 3. 内存泄漏追踪（`memtrace`）

开启 `CONFIG_RT_USING_MEMTRACE=y` 后，在串口执行 `memtrace` 可打印主堆中每个块的块容量（经 TLSF 粒度对齐后的大小，含追踪头）、**调用者返回地址**与**申请时的系统 Tick**：

```text
msh />memtrace
total memory: 252176 used memory : 23372 maximum allocated memory: 36032
actual used memory : 22805 maximum actual allocated memory: 34870

--tlsf memory item information --
pool: [0x2003583c - 0x2006fc00]
[0x200362c4 -    92] 0x1204a5a5 1 0
[0x20036324 -    48] 0x12041b31 1 0
...
[0x2003be4c -  207K] FREE
```

使用 `arm-none-eabi-addr2line -e main.elf -f -p 0x1204a5a5` 即可将返回地址反查至具体的申请代码行；若某行末尾带 `: ***`，表示该块的追踪魔数已被越界写破坏。

### 4. 低功耗休眠备份与死机转储

通过 `rt_tlsf_init()` 注册的堆实例及 TLSF 系统主堆已自动接入 SDK 的低功耗与故障诊断流程，无需编写额外适配代码：
- **低功耗上下文备份（`USING_CONTEXT_BACKUP`）**：在 HCPU 上，系统会按池起始地址筛选并备份位于 HCPU SRAM 或 ITCM 范围内的 TLSF 池（含已分配块与紧凑池描述符），唤醒后在原址恢复；起始地址不在该范围内的附加内存池需具备硬件保持能力（如 PSRAM / RETM），备份时不会复制其载荷、唤醒后在原址自动重挂。请确保预留的保持内存备份缓冲区容量足够容纳所有待备份块，否则保存将返回 `RT_EFULL` 并触发上下文备份失败。
- **死机现场转储（`USING_COREDUMP`）**：当 `COREDUMP_HCPU_HEAP_DATA_ENABLED`（默认开启）启用且触发完整转储（Full Coredump）时，系统会在可用转储存储容量范围内，按内存池粒度自动导出位于 HCPU 片内 SRAM 及外部 PSRAM（开启 `BSP_USING_PSRAM` 时）中的已注册 TLSF 堆（含 TLSF 系统主堆与多实例堆）的元数据与活跃分配块（最小转储 `COREDUMP_MINIDUMP_ENABLED` 不导出堆数据）。

> **注意**：`struct rt_tlsf_heap` 控制变量本身应放置在默认的 `.bss` / `.data` 段或保持型 RAM 中，切勿放入 `*_NON_RET_*` 段。

---

## API 参考

### 多实例接口（`RT_USING_TLSF_HEAP` 或 `RT_USING_TLSF`）

| 函数原型 | 说明 |
| :--- | :--- |
| `rt_err_t rt_tlsf_init(struct rt_tlsf_heap *heap, const char *name, void *start_addr, rt_size_t size)` | 在 `[start_addr, start_addr + size)` 上初始化 TLSF 堆实例并注册。成功返回 `RT_EOK`；参数无效返回 `-RT_EINVAL`；空间不足以容纳控制表返回 `-RT_ENOMEM`；重复初始化或地址重叠返回 `-RT_EBUSY`。 |
| `rt_err_t rt_tlsf_detach(struct rt_tlsf_heap *heap)` | 注销 TLSF 堆实例并释放其内部信号量。独立私有堆支持 Arena 整体销毁（此前分配的所有指针立即失效），成功返回 `RT_EOK`；注销系统主堆返回 `-RT_EINVAL`；注销仍挂载为系统后备池且非空（或存在在途回退分配）的堆返回 `-RT_EBUSY`。 |
| `rt_err_t rt_tlsf_add_pool(struct rt_tlsf_heap *heap, void *start_addr, rt_size_t size)` | 向已初始化的 `heap` 追加一段非连续辅助内存池。成功返回 `RT_EOK`；地址重叠返回 `-RT_EBUSY`。 |
| `rt_err_t rt_tlsf_remove_pool(struct rt_tlsf_heap *heap, void *start_addr)` | 移除通过 `rt_tlsf_add_pool()` 添加的辅助内存池（首池不可移除）。池内块全部空闲时返回 `RT_EOK`；仍有未释放块返回 `-RT_EBUSY`。 |
| `void *rt_tlsf_alloc(struct rt_tlsf_heap *heap, rt_size_t size)` | 从 `heap` 分配 `size` 字节内存（按 `RT_ALIGN_SIZE` 对齐），失败返回 `RT_NULL`。 |
| `void *rt_tlsf_memalign(struct rt_tlsf_heap *heap, rt_size_t align, rt_size_t size)` | 从 `heap` 分配按 `align`（必须为 2 的幂次）字节对齐的 `size` 字节内存，失败返回 `RT_NULL`。 |
| `void *rt_tlsf_calloc(struct rt_tlsf_heap *heap, rt_size_t count, rt_size_t size)` | 从 `heap` 分配 `count * size` 字节并清零，失败或乘法溢出返回 `RT_NULL`。 |
| `void *rt_tlsf_realloc(struct rt_tlsf_heap *heap, void *ptr, rt_size_t newsize)` | 调整内存块大小（非 `RT_NULL` 的 `ptr` 必须属于指定的 `heap` 且处于已分配状态）。`ptr == RT_NULL` 等同于 `rt_tlsf_alloc(heap, newsize)`；`newsize == 0` 时释放原块并返回 `RT_NULL`；`newsize > 0` 调整失败时返回 `RT_NULL` 且原内存块保持不变（搬迁扩容时不保留 `rt_tlsf_memalign()` 的高阶对齐）。 |
| `void rt_tlsf_heap_free(struct rt_tlsf_heap *heap, void *ptr)` | 将 `ptr` 释放回指定的所属 `heap`（`ptr == RT_NULL` 时忽略；非 `RT_NULL` 的 `ptr` 必须属于指定的 `heap` 且处于已分配状态）。 |
| `void rt_tlsf_free(void *ptr)` | 自动查找 `ptr` 所属的已注册 TLSF 堆并释放（`ptr == RT_NULL` 时忽略）。 |
| `rt_size_t rt_tlsf_size(void *ptr)` | 返回已分配块 `ptr` 的可用净载荷字节数（`ptr == RT_NULL` 时返回 `0`）。 |
| `void rt_tlsf_info(struct rt_tlsf_heap *heap, rt_uint32_t *total, rt_uint32_t *used, rt_uint32_t *max_used)` | 获取 `heap` 的可用总容量、当前已用字节数与历史峰值字节数（不需要的输出参数可传 `RT_NULL`）。 |
| `rt_uint32_t rt_tlsf_available_size(struct rt_tlsf_heap *heap)` | 返回 `heap` 当前剩余可用字节数。 |
| `rt_err_t rt_tlsf_check(struct rt_tlsf_heap *heap)` | 校验 `heap` 内部块链与位图完整性，完好返回 `RT_EOK`，损坏返回 `-RT_ERROR`。 |
| `rt_list_t *rt_tlsf_get_heap_list(void)` | 获取全局已注册 `struct rt_tlsf_heap` 链表头。 |
| `rt_bool_t rt_tlsf_has_pool(struct rt_tlsf_heap *heap, rt_tlsf_pool_filter_t pool_filter, void *user_data)` | 检查 `heap` 是否包含至少一个满足 `pool_filter` 过滤条件的内存池（`pool_filter` 为 `RT_NULL` 时匹配任意已挂载池）。 |
| `rt_err_t rt_tlsf_backup(struct rt_tlsf_heap *heap, rt_uint8_t *buf, rt_uint32_t max_size, rt_uint32_t *used_size, rt_compressor_cb_t compressor_cb)` | 将 `heap` 所有池的活跃块序列化备份到 `buf`（主要由 `context_backup` 调用）。 |
| `rt_err_t rt_tlsf_backup_filtered(struct rt_tlsf_heap *heap, rt_uint8_t *buf, rt_uint32_t max_size, rt_uint32_t *used_size, rt_compressor_cb_t compressor_cb, rt_tlsf_pool_filter_t pool_filter, void *filter_data)` | 按 `pool_filter` 选择性序列化备份非保持池的活跃块，并将硬件自保持池记录为原址重挂（主要由 `context_backup` 调用）。 |
| `rt_err_t rt_tlsf_restore(void *instance, rt_uint8_t *buf, rt_uint32_t size, rt_compressor_cb_t decompressor_cb)` | 从备份缓冲区原址恢复 TLSF 堆并重挂硬件自保持池（主要由 `context_backup` 调用）。 |
| `rt_err_t rt_tlsf_dump(struct rt_tlsf_heap *heap, rt_mem_dump_cb_t dump_cb, void *user_data, rt_uint32_t *dump_size, rt_uint32_t *actual_size)` | 通过回调导出 `heap` 所有池的元数据与活跃块（主要由 `coredump` 调用）。 |
| `rt_err_t rt_tlsf_dump_filtered(struct rt_tlsf_heap *heap, rt_mem_dump_cb_t dump_cb, void *user_data, rt_tlsf_pool_filter_t pool_filter, void *filter_data, rt_uint32_t *dump_size, rt_uint32_t *actual_size)` | 按 `pool_filter` 选择性导出 `heap` 中匹配内存池的元数据与活跃块（主要由 `coredump` 调用）。 |

### 系统主堆扩展接口（仅 `RT_USING_TLSF` 开启时有效）

| 函数原型 | 说明 |
| :--- | :--- |
| `rt_err_t rt_system_heap_add_pool(void *begin_addr, void *end_addr)` | 向系统默认 TLSF 主堆追加一段 `[begin_addr, end_addr)` 非连续内存池。 |
| `rt_err_t rt_tlsf_add_to_sys(struct rt_tlsf_heap *heap)` | 将独立 `heap` 挂载为系统主堆 `rt_malloc()` 的后备分配池。 |
| `rt_err_t rt_tlsf_remove_from_sys(struct rt_tlsf_heap *heap)` | 解除 `heap` 与系统主堆的后备挂载关系（堆上仍有活跃分配块或并发访问时返回 `-RT_EBUSY`）。 |
| `rt_uint32_t rt_mem_header_size(void)` | 返回当前配置下系统主堆每块的头部开销字节数。 |
| `rt_uint32_t rt_mem_tail(void)` | 返回系统默认主堆首段内存池的结束地址。 |
