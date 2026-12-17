# Dynamic Memory Heap

Dynamic memory heaps serve arbitrary variable-size allocations and deallocations, supporting two usage models in the SDK kernel:

- **System Heap (`rt_malloc` family)**: The default dynamic heap shared by dynamic kernel objects, standard C `malloc`/`free`, and application code. Its underlying allocator can be switched among [Small Memory and SLAB](small_mem_slab.md) (`Small Memory` default), [Memheap](memheap.md), and [TLSF Memory Allocator](tlsf.md), while callers uniformly use the `rt_malloc` APIs below.
- **Multi-Instance Independent Heaps (`rt_memheap_*` / `rt_tlsf_*`)**: Isolated heap objects created over dedicated static buffers or physical memory partitions (such as PSRAM partitions or graphics/audio pools). See [Memheap](memheap.md) and [TLSF Memory Allocator](tlsf.md).

---

## Heap Allocator Implementations

The three sibling guides below describe each concrete dynamic heap allocator supported by the SDK kernel:

```{toctree}
:titlesonly:

small_mem_slab
memheap
tlsf
```

---

## Common System Heap APIs (`rt_malloc`)

Once any system heap backend is enabled, include `<rtthread.h>` to call the standard dynamic heap APIs below.

### Usage Example

```c
#include <rtthread.h>

void sys_heap_example(void)
{
    rt_uint32_t total, used, max_used;

    /* 1. Standard allocation, zero-initialized allocation, and resize */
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

    /* 2. 32-byte aligned allocation (for peripheral alignment or DMA buffers in cacheable PSRAM) */
    void *dma_buf = rt_malloc_align(RT_ALIGN(512, 32), 32);

    /* 3. Query current system heap watermarks (rt_mem_available_size is unavailable under RT_USING_SLAB) */
    rt_memory_info(&total, &used, &max_used);
#ifndef RT_USING_SLAB
    rt_kprintf("heap: total=%u, used=%u, max_used=%u, avail=%u\n",
               total, used, max_used, rt_mem_available_size());
#else
    rt_kprintf("heap: total=%u, used=%u, max_used=%u\n",
               total, used, max_used);
#endif

    /* 4. Free blocks (rt_malloc_align must be paired with rt_free_align and ptr must not be RT_NULL) */
    if (dma_buf != RT_NULL)
    {
        rt_free_align(dma_buf);
    }
    rt_free(items);
    rt_free(buf);
}
```

> **Note**:
>
> 1. **Aligned Free Pairing and Non-Null Check**: Memory allocated via `rt_malloc_align(size, align)` **must** be freed with `rt_free_align(ptr)`—never pass it to `rt_free(ptr)` or `rt_realloc(ptr, ...)`. In addition, `rt_free_align(ptr)` does not ignore `RT_NULL`, so always verify `ptr != RT_NULL` before calling it.
> 2. **PSRAM DMA and D-Cache Line Alignment**: Under the SDK's default MPU configuration, on-chip SRAM bypasses D-Cache whereas external PSRAM is D-Cached (`32`-byte cache line). When a dynamic heap resides in cacheable PSRAM and a buffer is written by hardware DMA followed by `mpu_dcache_invalidate()` (`SCB_InvalidateDCache_by_Addr`) on the CPU, align both the start address and length to `32` bytes so cache-line invalidation does not discard dirty cache data belonging to adjacent heap block headers or neighboring allocations.
> 3. **ISR Restriction**: Dynamic memory heaps acquire internal semaphores and **must not be called from an Interrupt Service Routine (ISR)**.

### System Heap APIs

| Function Prototype | Description |
| :--- | :--- |
| `void *rt_malloc(rt_size_t nbytes)` | Allocate `nbytes` bytes from the system heap (aligned to `RT_ALIGN_SIZE`), or return `RT_NULL` on failure. |
| `void *rt_calloc(rt_size_t count, rt_size_t size)` | Allocate and zero-initialize `count * size` bytes from the system heap, or return `RT_NULL` on failure. |
| `void *rt_realloc(void *ptr, rt_size_t nbytes)` | Resize an allocated block `ptr`; `ptr == RT_NULL` acts as `rt_malloc`, and `nbytes == 0` acts as `rt_free`. |
| `void rt_free(void *ptr)` | Free a block allocated by `rt_malloc` / `rt_calloc` / `rt_realloc` (`RT_NULL` is safely ignored). |
| `void *rt_malloc_align(rt_size_t size, rt_size_t align)` | Allocate `size` bytes from the system heap aligned to `align` (power of two) bytes. |
| `void rt_free_align(void *ptr)` | Free an aligned block allocated by `rt_malloc_align()` (`ptr` must not be `RT_NULL`). |
| `rt_size_t rt_mem_size(void *ptr)` | Query the size in bytes of an allocated system heap block `ptr`: under `Small Memory` / `Memheap`, returns the aligned and minimum-size-adjusted value recorded in the block header (e.g., `rt_malloc(1)` returns `12` under `Small Memory`; callers should track the original logical length separately); under `TLSF`, returns the usable payload capacity (not implemented under `RT_USING_SLAB`). |
| `void rt_memory_info(rt_uint32_t *total, rt_uint32_t *used, rt_uint32_t *max_used)` | Query total capacity, current allocated bytes, and historical peak bytes of the default system heap (gated by `RT_MEM_STATS`, enabled by default, under `Small Memory` / `SLAB`; under `Memheap` / `TLSF`, reports only the default primary heap, excluding fallback heaps attached via `*_add_to_sys()`). |
| `rt_uint32_t rt_mem_available_size(void)` | Return currently available free bytes in the default system heap (not implemented under `RT_USING_SLAB`; excludes fallback heaps under `Memheap` / `TLSF`). |
| `rt_uint8_t rt_mem_is_sysheap(void *ptr)` | Check whether `ptr` belongs to the system heap (`1` if yes, `0` otherwise; not implemented under `RT_USING_SLAB`). |
| `void rt_malloc_sethook(void (*hook)(void *ptr, rt_size_t size))` | Register an `rt_malloc` allocation hook (requires `RT_USING_HOOK`; supported under `Small Memory` / `SLAB` / `TLSF`, not implemented under `RT_USING_MEMHEAP_AS_HEAP`). |
| `void rt_free_sethook(void (*hook)(void *ptr))` | Register an `rt_free` deallocation hook (requires `RT_USING_HOOK`; supported under `Small Memory` / `SLAB` / `TLSF`, not implemented under `RT_USING_MEMHEAP_AS_HEAP`). |
