# Memheap (`rt_memheap`)

`rt_memheap` is the native RT-Thread multi-instance dynamic heap used to manage one or more isolated physical memory regions (such as dedicated PSRAM partitions, audio/font caches, or peripheral-specific buffers) as independent `struct rt_memheap` objects.

- **Standard variant (`RT_USING_MEMHEAP`)**: `28 B` base header per block on 32-bit targets (`36 B` with `RT_USING_MEMTRACE`); `rt_memheap_free()` automatically returns each block to its owning heap using the pointer stored in the block header.
- **Compact-header variant (`RT_USING_MEMHEAP2`)**: Linear-scan free-block search with a reduced `20 B` base header on 32-bit targets (mutually exclusive with `RT_USING_MEMHEAP_AS_HEAP`).
- **System heap mode (`RT_USING_MEMHEAP_AS_HEAP`)**: Chains the default system heap with additional `rt_memheap` instances registered via `rt_memheap_add_to_sys()` as fallback pools for `rt_malloc()`.

> **Tip**: For large pools (`>= 16 KB`) requiring deterministic allocation latency, stronger fragmentation control, or smaller block headers (`4 B`), see the sibling [TLSF Memory Allocator](tlsf.md) guide.

---

## Kconfig Configuration

Enable `rt_memheap` in your project's _proj.conf_ (or via `menuconfig` under `RT-Thread Kernel -> Memory Management`):

```ini
# Enable multi-instance rt_memheap only (keeps the default system heap unchanged)
CONFIG_RT_USING_MEMHEAP=y

# Optional: enable compact-header linear-scan variant (mutually exclusive with RT_USING_MEMHEAP_AS_HEAP)
# CONFIG_RT_USING_MEMHEAP2=y

# Optional: chain registered rt_memheap instances as the system heap (rt_malloc)
# CONFIG_RT_USING_MEMHEAP_AS_HEAP=y
```

---

## Usage Example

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
            /* Resize succeeded; buf now holds 2048 bytes */
        }
        else
        {
            /* Resize failed; the original 1024-byte buf remains valid and must still be freed */
        }
        /* rt_memheap_free automatically returns the block to its owning memheap */
        rt_memheap_free(buf);
    }

    rt_memheap_detach(&s_audio_heap);
}
```

> **Note**:
>
> 1. **ISR Restriction**: `rt_memheap` acquires an internal semaphore and **must not be called from an Interrupt Service Routine (ISR)**.
> 2. **Fallback Heap Statistics**: When `RT_USING_MEMHEAP_AS_HEAP` is enabled and extra heaps are attached via `rt_memheap_add_to_sys()`, `rt_malloc()` falls back to those heaps automatically when the default heap is full, but `rt_memory_info()`, `rt_mem_available_size()`, and `list_mem` report only the default primary heap; use `list_memheap` to inspect all instances.

---

## API Reference

| Function Prototype | Description |
| :--- | :--- |
| `rt_err_t rt_memheap_init(struct rt_memheap *memheap, const char *name, void *start_addr, rt_size_t size)` | Initialize an independent `memheap` object over `[start_addr, start_addr + size)`. |
| `rt_err_t rt_memheap_detach(struct rt_memheap *heap)` | Unregister a `memheap` kernel object and release its internal lock. |
| `void *rt_memheap_alloc(struct rt_memheap *heap, rt_size_t size)` | Allocate `size` bytes from `heap`, or return `RT_NULL` on failure. |
| `void *rt_memheap_calloc(struct rt_memheap *heap, rt_size_t count, rt_size_t size)` | Allocate and zero-initialize `count * size` bytes from `heap`. |
| `void *rt_memheap_realloc(struct rt_memheap *heap, void *ptr, rt_size_t newsize)` | Resize an allocated block `ptr` within `heap`. |
| `void rt_memheap_free(void *ptr)` | Free a block allocated by `rt_memheap_alloc` / `calloc` / `realloc`. |
| `rt_err_t rt_memheap_add_to_sys(struct rt_memheap *heap)` | Add `heap` to the system heap fallback list (requires `RT_USING_MEMHEAP_AS_HEAP`). |
| `rt_err_t rt_memheap_remove_from_sys(struct rt_memheap *heap)` | Remove `heap` from the system heap fallback list (requires `RT_USING_MEMHEAP_AS_HEAP`). |
