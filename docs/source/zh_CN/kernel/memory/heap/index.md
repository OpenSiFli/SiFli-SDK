# 动态内存堆

动态内存堆用于满足任意大小的变长内存申请与释放需求，在 SDK 内核中支持两种使用形态：

- **系统主堆（`rt_malloc` 系列）**：内核动态对象、C 标准库 `malloc`/`free` 及业务代码共用的默认动态堆。底层可在 [Small Memory 与 SLAB](small_mem_slab.md)（`Small Memory` 默认）、[Memheap 内存堆](memheap.md) 与 [TLSF 内存分配器](tlsf.md) 之间切换，上层代码统一使用下方 `rt_malloc` 系列接口。
- **多实例独立堆（`rt_memheap_*` / `rt_tlsf_*`）**：在独立静态缓冲区或专用物理内存段（如 PSRAM 分区、图形/音频缓存池）上创建隔离堆实例，详见 [Memheap 内存堆](memheap.md) 与 [TLSF 内存分配器](tlsf.md)。

---

## 堆分配器实现

以下 3 篇平级专题分别介绍 SDK 内核支持的各个动态堆分配器实现：

```{toctree}
:titlesonly:

small_mem_slab
memheap
tlsf
```

---

## 通用系统主堆接口（`rt_malloc`）

启用任意系统主堆后端后，包含 `<rtthread.h>` 即可直接调用以下统一的系统动态堆接口。

### 使用示例

```c
#include <rtthread.h>

void sys_heap_example(void)
{
    rt_uint32_t total, used, max_used;

    /* 1. 常规分配、清零分配与调整大小 */
    uint8_t *buf = (uint8_t *)rt_malloc(128);
    if (buf != RT_NULL)
    {
        uint8_t *new_buf = (uint8_t *)rt_realloc(buf, 256);
        if (new_buf != RT_NULL)
        {
            buf = new_buf;
        }
    }

    uint32_t *items = (uint32_t *)rt_calloc(16, sizeof(uint32_t));

    /* 2. 按 32 字节对齐分配（如外设特殊地址对齐或 Cacheable PSRAM 上的 DMA 缓冲区） */
    void *dma_buf = rt_malloc_align(RT_ALIGN(512, 32), 32);

    /* 3. 查询当前主堆水位（RT_USING_SLAB 未实现 rt_mem_available_size） */
    rt_memory_info(&total, &used, &max_used);
#ifndef RT_USING_SLAB
    rt_kprintf("heap: total=%u, used=%u, max_used=%u, avail=%u\n",
               total, used, max_used, rt_mem_available_size());
#else
    rt_kprintf("heap: total=%u, used=%u, max_used=%u\n",
               total, used, max_used);
#endif

    /* 4. 释放内存（rt_malloc_align 必须配对 rt_free_align，且入参不可为 RT_NULL） */
    if (dma_buf != RT_NULL)
    {
        rt_free_align(dma_buf);
    }
    rt_free(items);
    rt_free(buf);
}
```

> **注意**：
>
> 1. **对齐释放配对与判空**：通过 `rt_malloc_align(size, align)` 申请的内存**必须**使用 `rt_free_align(ptr)` 释放，不可传给 `rt_free(ptr)` 或 `rt_realloc(ptr, ...)`；此外 `rt_free_align(ptr)` 内部未对空指针做忽略处理，调用前请确保 `ptr != RT_NULL`。
> 2. **PSRAM DMA 与 D-Cache 行对齐**：SDK 默认配置下片内 SRAM 不经过 D-Cache，而外部 PSRAM 开启了 D-Cache（Cache Line 为 `32` 字节）。若动态堆位于 Cacheable PSRAM 中，且分配的缓冲区需供 DMA 写入并在 CPU 侧执行 `mpu_dcache_invalidate()`（`SCB_InvalidateDCache_by_Addr`）按行作废缓存，则缓冲区的起始地址和长度均应按 `32` 字节对齐，避免作废同一 Cache Line 时丢弃相邻堆块头部或相邻数据的脏缓存。
> 3. **中断限制**：动态内存堆内部使用信号量保护，**不可在中断服务函数（ISR）中调用**。

### 系统主堆 API

| 函数原型 | 说明 |
| :--- | :--- |
| `void *rt_malloc(rt_size_t nbytes)` | 从系统主堆分配 `nbytes` 字节内存（默认按 `RT_ALIGN_SIZE` 对齐），失败返回 `RT_NULL`。 |
| `void *rt_calloc(rt_size_t count, rt_size_t size)` | 从系统主堆分配 `count * size` 字节并清零，失败返回 `RT_NULL`。 |
| `void *rt_realloc(void *ptr, rt_size_t nbytes)` | 调整已分配内存块 `ptr` 的大小；`ptr == RT_NULL` 等同于 `rt_malloc`，`nbytes == 0` 等同于 `rt_free`。 |
| `void rt_free(void *ptr)` | 释放由 `rt_malloc` / `rt_calloc` / `rt_realloc` 分配的内存块（`RT_NULL` 安全忽略）。 |
| `void *rt_malloc_align(rt_size_t size, rt_size_t align)` | 从系统主堆分配地址按 `align`（2 的幂次）字节对齐的 `size` 字节内存。 |
| `void rt_free_align(void *ptr)` | 释放由 `rt_malloc_align()` 分配的对齐内存块（`ptr` 不可为 `RT_NULL`）。 |
| `rt_size_t rt_mem_size(void *ptr)` | 查询主堆已分配块 `ptr` 的大小字节数：`Small Memory` / `Memheap` 返回经对齐与最小块长度调整后记录在块头的大小（如 `Small Memory` 下 `rt_malloc(1)` 返回 `12`，原始业务长度请由调用方自行保存），`TLSF` 返回块实际可用载荷大小（`RT_USING_SLAB` 未实现）。 |
| `void rt_memory_info(rt_uint32_t *total, rt_uint32_t *used, rt_uint32_t *max_used)` | 查询默认系统主堆总容量、当前已用字节数与历史峰值字节数（`Small Memory` / `SLAB` 下依赖默认开启的 `RT_MEM_STATS`；`Memheap` / `TLSF` 下仅统计默认主堆，不含通过 `*_add_to_sys()` 挂接的后备堆）。 |
| `rt_uint32_t rt_mem_available_size(void)` | 获取默认系统主堆当前剩余可用字节数（`RT_USING_SLAB` 未实现；`Memheap` / `TLSF` 下不含后备堆）。 |
| `rt_uint8_t rt_mem_is_sysheap(void *ptr)` | 判断指针 `ptr` 是否属于系统主堆管理范围（是返回 `1`，否返回 `0`；`RT_USING_SLAB` 未实现）。 |
| `void rt_malloc_sethook(void (*hook)(void *ptr, rt_size_t size))` | 设置 `rt_malloc` 分配钩子函数（需开启 `RT_USING_HOOK`，仅支持 `Small Memory` / `SLAB` / `TLSF` 主堆，`RT_USING_MEMHEAP_AS_HEAP` 未实现）。 |
| `void rt_free_sethook(void (*hook)(void *ptr))` | 设置 `rt_free` 释放钩子函数（需开启 `RT_USING_HOOK`，仅支持 `Small Memory` / `SLAB` / `TLSF` 主堆，`RT_USING_MEMHEAP_AS_HEAP` 未实现）。 |
