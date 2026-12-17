# Memheap 内存堆（`rt_memheap`）

`rt_memheap` 是 RT-Thread 内核提供的多实例动态内存堆，用于将一块或多块独立的物理内存区域（例如专用 PSRAM 分区、音频/字体缓冲池、特定外设专用缓存）分别管理为相互隔离的 `struct rt_memheap` 对象。

- **标准实现（`RT_USING_MEMHEAP`）**：32 位下每块基础头部 `28 B`（开启 `RT_USING_MEMTRACE` 后 `36 B`），释放时根据块头指针自动归还至所属 `rt_memheap` 实例。
- **精简块头变体（`RT_USING_MEMHEAP2`）**：顺序扫描查找空闲块，32 位下基础头部缩减至 `20 B`（与 `RT_USING_MEMHEAP_AS_HEAP` 互斥，不可同时开启）。
- **作为系统主堆（`RT_USING_MEMHEAP_AS_HEAP`）**：将系统默认主堆与通过 `rt_memheap_add_to_sys()` 挂接的多个 `rt_memheap` 实例串联作为 `rt_malloc()` 的后备空间。

> **提示**：若对大内存池（`>= 16 KB`）的分配延迟确定性、碎片控制或更小块头（`4 B`）有更高要求，可参考同级别的 [TLSF 内存分配器](tlsf.md)。

---

## Kconfig 配置

在工程的 _proj.conf_ 中启用 `rt_memheap`（也可在 `menuconfig` 的 `RT-Thread Kernel -> Memory Management` 中配置）：

```ini
# 仅启用多实例 rt_memheap（不改变系统默认主堆）
CONFIG_RT_USING_MEMHEAP=y

# 可选：启用精简块头顺序扫描实现（与 RT_USING_MEMHEAP_AS_HEAP 互斥）
# CONFIG_RT_USING_MEMHEAP2=y

# 可选：将已挂载的 rt_memheap 串联作为系统主堆 rt_malloc
# CONFIG_RT_USING_MEMHEAP_AS_HEAP=y
```

---

## 使用示例

```c
#include <rtthread.h>

static struct rt_memheap s_audio_heap;
ALIGN(4) static uint8_t  s_audio_pool[64 * 1024];

void audio_memheap_example(void)
{
    rt_err_t err = rt_memheap_init(&s_audio_heap, "aud_mh",
                                   s_audio_pool, sizeof(s_audio_pool));
    RT_ASSERT(err == RT_EOK);

    void *buf = rt_memheap_alloc(&s_audio_heap, 1024);
    if (buf != RT_NULL)
    {
        void *new_buf = rt_memheap_realloc(&s_audio_heap, buf, 2048);
        if (new_buf != RT_NULL)
        {
            buf = new_buf;
            /* 扩容成功，可按 2048 字节使用 buf */
        }
        else
        {
            /* 扩容失败时原 buf 仍然有效（保持 1024 字节），需按原大小处理或释放 */
        }
        /* rt_memheap_free 会根据块头记录自动归还至所属 memheap */
        rt_memheap_free(buf);
    }

    rt_memheap_detach(&s_audio_heap);
}
```

> **注意**：
>
> 1. **中断限制**：`rt_memheap` 内部使用信号量保护，**不可在中断服务函数（ISR）中调用**。
> 2. **后备堆统计范围**：开启 `RT_USING_MEMHEAP_AS_HEAP` 并调用 `rt_memheap_add_to_sys()` 后，`rt_malloc()` 在默认主堆不足时会自动回退到已挂接的 `rt_memheap`，但 `rt_memory_info()`、`rt_mem_available_size()` 与 `list_mem` 仅统计默认主堆；查看所有实例的水位请使用 `list_memheap` 命令。

---

## API 参考

| 函数原型 | 说明 |
| :--- | :--- |
| `rt_err_t rt_memheap_init(struct rt_memheap *memheap, const char *name, void *start_addr, rt_size_t size)` | 在 `[start_addr, start_addr + size)` 上初始化独立 `memheap` 对象。 |
| `rt_err_t rt_memheap_detach(struct rt_memheap *heap)` | 注销 `memheap` 内核对象并释放其内部锁。 |
| `void *rt_memheap_alloc(struct rt_memheap *heap, rt_size_t size)` | 从指定 `heap` 分配 `size` 字节内存，失败返回 `RT_NULL`。 |
| `void *rt_memheap_calloc(struct rt_memheap *heap, rt_size_t count, rt_size_t size)` | 从指定 `heap` 分配 `count * size` 字节并清零。 |
| `void *rt_memheap_realloc(struct rt_memheap *heap, void *ptr, rt_size_t newsize)` | 在指定 `heap` 内调整已分配块 `ptr` 的大小。 |
| `void rt_memheap_free(void *ptr)` | 释放由 `rt_memheap_alloc` / `calloc` / `realloc` 分配的内存块。 |
| `rt_err_t rt_memheap_add_to_sys(struct rt_memheap *heap)` | 将 `heap` 加入系统主堆后备分配链表（仅 `RT_USING_MEMHEAP_AS_HEAP` 开启时有效）。 |
| `rt_err_t rt_memheap_remove_from_sys(struct rt_memheap *heap)` | 将 `heap` 从系统主堆后备分配链表移除（仅 `RT_USING_MEMHEAP_AS_HEAP` 开启时有效）。 |
