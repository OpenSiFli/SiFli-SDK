# Static Memory Pool (`rt_mempool`)

Static fixed-block memory pools (`RT_USING_MEMPOOL`, enabled by default) pre-divide a contiguous memory buffer into equal-sized blocks, suited for frequent allocations and frees of **fixed-size** objects (such as message packets, communication frames, and event descriptors).

- **Zero external fragmentation**: All blocks share the same size with constant-time allocation and free and no fragmentation.
- **Minimal metadata overhead**: Each block requires only one extra pointer (`sizeof(rt_uint8_t *)`, `4 B` on 32-bit targets) for the internal free list.
- **Blocking thread wait support**: When no free block is available, `rt_mp_alloc()` can suspend the calling thread up to a specified timeout and wake it automatically when another thread calls `rt_mp_free()`.

---

## Usage Example

When initializing a pool statically (`rt_mp_init`), size the backing buffer to include one extra pointer (`sizeof(rt_uint8_t *)`) per block for internal free-list linkage:

```c
#include <rtthread.h>

#define MSG_BLOCK_SIZE   64
#define MSG_BLOCK_COUNT  32

static struct rt_mempool s_msg_mp;
ALIGN(4) static uint8_t s_msg_mp_buf[(MSG_BLOCK_SIZE + sizeof(rt_uint8_t *)) * MSG_BLOCK_COUNT];

void msg_mempool_example(void)
{
    /* Option A: Initialize over a static buffer (or call rt_mp_create to allocate from the system heap) */
    rt_err_t err = rt_mp_init(&s_msg_mp, "msg_mp",
                              s_msg_mp_buf, sizeof(s_msg_mp_buf), MSG_BLOCK_SIZE);
    RT_ASSERT(err == RT_EOK);

    /* Allocate 1 fixed block; wait up to 100 ticks if empty (pass RT_WAITING_NO to return immediately) */
    void *blk = rt_mp_alloc(&s_msg_mp, 100);
    if (blk != RT_NULL)
    {
        rt_memset(blk, 0, MSG_BLOCK_SIZE);
        /* Return the block; automatically wakes a waiting thread if any */
        rt_mp_free(blk);
    }

    rt_mp_detach(&s_msg_mp);
}
```

> **Note**: When allocating from an `rt_mempool` inside an Interrupt Service Routine (ISR), `time` **must** be `RT_WAITING_NO` (`0`); blocking waits are forbidden in interrupt context.

---

## API Reference

| Function Prototype | Description |
| :--- | :--- |
| `rt_err_t rt_mp_init(struct rt_mempool *mp, const char *name, void *start, rt_size_t size, rt_size_t block_size)` | Initialize a fixed-block memory pool over static buffer `[start, start + size)` with usable block size `block_size`. |
| `rt_err_t rt_mp_detach(struct rt_mempool *mp)` | Detach a static memory pool initialized by `rt_mp_init()` (returning `RT_EOK` itself) and wake any suspended waiting threads with thread error code `-RT_ERROR` (causing their `rt_mp_alloc()` to return `RT_NULL`). |
| `rt_mp_t rt_mp_create(const char *name, rt_size_t block_count, rt_size_t block_size)` | Dynamically allocate and create a memory pool of `block_count` blocks of `block_size` bytes from the system heap, or return `RT_NULL` on failure. |
| `rt_err_t rt_mp_delete(rt_mp_t mp)` | Delete a memory pool created by `rt_mp_create()` and free its backing memory. |
| `void *rt_mp_alloc(rt_mp_t mp, rt_int32_t time)` | Allocate one block. `time` specifies wait ticks when empty: `RT_WAITING_NO` (`0`) returns `RT_NULL` immediately; `RT_WAITING_FOREVER` (`-1`) waits indefinitely. |
| `void rt_mp_free(void *block)` | Return a block to its owning memory pool and wake the first waiting thread if any. |
