# TLSF Memory Allocator

The SDK provides a dynamic memory allocator based on **TLSF (Two-Level Segregated Fit)** (declared in _rttlsf.h_ and automatically included via _rtthread.h_), supporting two usage modes:

- **As the System Heap (`RT_USING_TLSF`)**: Backs the standard `rt_malloc()` / `rt_realloc()` / `rt_calloc()` / `rt_free()` interfaces for projects requiring deterministic global allocation latency.
- **As Multi-Instance Independent Heaps (`RT_USING_TLSF_HEAP`)**: Manages dedicated memory regions (such as separate PSRAM partitions, GUI rendering pools, or audio decoding pools) via `struct rt_tlsf_heap` objects and `rt_tlsf_*` APIs, coexisting alongside the default `Small Memory`, `SLAB`, or `Memheap` system heap.

## Key Characteristics and Usage Constraints

- **Deterministic Timing**: Free-block lookup, splitting, and adjacent free-block coalescing within a single heap execute in constant `O(1)` time regardless of runtime fragmentation (multi-threaded semaphore contention, system fallback heap traversal, and address-based heap lookup in `rt_tlsf_free()` are outside that constant-time core path).
- **Memory Overhead (32-bit Targets)**:
  - **Allocated block header**: `4 B` per allocated block (minimum usable payload is `12 B`; enabling `RT_USING_MEMTRACE` for debugging adds a `16 B` trace header per block).
  - **Control table footprint**: Calling `rt_tlsf_init()` places a control structure of `~0.95 KB ~ 2.7 KB` at the start of the **primary pool** (depending on the second-level subdivision and max pool capacity settings below); secondary pools added via `rt_tlsf_add_pool()` consume only `36 B` for a pool descriptor.
- **Usage Constraints**:
  - **Minimum pool size**: Because the primary pool holds the control table, a primary pool size of at least `16 KB` is recommended (for buffers under `16 KB`, prefer `Small Memory` or static `rt_mempool`).
  - **Thread context only**: All `rt_tlsf_*` allocation, free, and pool-management APIs acquire an internal semaphore and must not be called from an Interrupt Service Routine (ISR).
  - **Dual-core LCPU ROM restriction**: On LCPU builds (`BF0_LCPU`), system heap symbols are fixed in ROM, so `RT_USING_TLSF` cannot replace the LCPU system heap (HCPU builds and multi-instance `RT_USING_TLSF_HEAP` on both cores are unaffected).

---

## Configuration

Open `menuconfig` and navigate to `RT-Thread Kernel -> Memory Management`:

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

### Configuration Macros

| Macro | Default | Description |
| :--- | :---: | :--- |
| `RT_USING_TLSF_HEAP` | `n` | Enable multi-instance `struct rt_tlsf_heap` objects and `rt_tlsf_*` APIs without changing the default system heap algorithm. |
| `RT_USING_TLSF` | `n` | Switch the system heap (`rt_malloc`) to TLSF; automatically selects `RT_USING_TLSF_HEAP`. |
| `RT_TLSF_SL_INDEX_COUNT_LOG2` | `5` | Second-level linear subdivision exponent (`4..5`). `5` (32 subdivisions) provides finer block-size rounding (up to `~3.1%`); `4` (16 subdivisions, up to `~6.25%`) halves the primary pool control table footprint. |
| `RT_TLSF_FL_INDEX_MAX` | `26` | Maximum single-pool byte capacity exponent (`15..30`). Default `26` supports up to `64 MB` (`1 << 26`) per pool; lowering it for smaller RAM pools further reduces control table size. |
| `RT_USING_MEMTRACE` | `n` | Enable memory tracing: records caller return address and allocation tick per block, and exports `memcheck` and `memtrace` shell commands. |

Primary pool control table footprint across common parameter combinations (32-bit targets):

| `RT_TLSF_SL_INDEX_COUNT_LOG2` | `RT_TLSF_FL_INDEX_MAX` | Max Single-Pool Capacity | Primary Pool Control Overhead | Typical Use Case |
| :---: | :---: | :---: | :---: | :--- |
| `5` (Default) | `26` (Default) | `64 MB` | `~2.7 KB` | Default setting for HCPU system heap and standard SRAM / PSRAM pools |
| `4` | `26` | `64 MB` | `~1.4 KB` | Large pool address range with reduced control table footprint |
| `4` | `20` | `1 MB` | `~0.95 KB` | Compact dedicated SRAM pools from tens of KB up to `1 MB` |

### Common _proj.conf_ Examples

- **Switch the system heap to TLSF (enables both `rt_malloc` and `rt_tlsf_*`)**:
  ```ini
  CONFIG_RT_USING_TLSF=y
  ```
- **Keep the existing system heap unchanged and enable only multi-instance `rt_tlsf_*` APIs**:
  ```ini
  CONFIG_RT_USING_TLSF_HEAP=y
  ```
- **Reduce control table footprint for compact SRAM pools (`<= 1 MB`)**:
  ```ini
  CONFIG_RT_USING_TLSF_HEAP=y
  CONFIG_RT_TLSF_SL_INDEX_COUNT_LOG2=4
  CONFIG_RT_TLSF_FL_INDEX_MAX=20
  ```

---

## Usage Guide and Examples

### 1. Using TLSF as the System Heap and Expanding Across Discontinuous Regions

With `CONFIG_RT_USING_TLSF=y` enabled, application code uses the standard `rt_malloc()`, `rt_calloc()`, `rt_realloc()`, and `rt_free()` APIs directly. If a board has multiple discontinuous RAM regions, you can include them in `rt_malloc()` using either of two methods:

#### Method 1: Directly Append a Memory Pool to the System Heap (`rt_system_heap_add_pool`)

Merges additional discontinuous regions of same-tier RAM directly into the primary system heap:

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

#### Method 2: Link an Independent `rt_tlsf_heap` as a System Heap Fallback (`rt_tlsf_add_to_sys`)

Prioritizes the primary L1 SRAM system heap and automatically spills over to an external PSRAM heap when L1 SRAM runs low, while still allowing explicit allocations directly from the PSRAM heap:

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

    /* Once linked, rt_malloc() automatically falls back to s_psram_heap when the primary heap is full */
    err = rt_tlsf_add_to_sys(&s_psram_heap);
    RT_ASSERT(err == RT_EOK);
}
```

To unlink that heap from the system fallback list, first free all live allocations on it and then call `rt_tlsf_remove_from_sys(&s_psram_heap)` (returns `-RT_EBUSY` while live blocks or in-flight system operations remain).

---

### 2. Creating Multi-Instance Heaps and Dynamically Adding/Removing Pools

With `CONFIG_RT_USING_TLSF_HEAP=y` (or `CONFIG_RT_USING_TLSF=y`), you can initialize isolated `struct rt_tlsf_heap` instances over static buffers or physical memory ranges, and dynamically attach or remove auxiliary pools at runtime via `rt_tlsf_add_pool()` and `rt_tlsf_remove_pool()`:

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

    /* 1. Initialize an independent TLSF heap instance */
    err = rt_tlsf_init(&s_gfx_heap, "gfx_heap", s_gfx_main_pool, sizeof(s_gfx_main_pool));
    if (err != RT_EOK)
    {
        return -1;
    }

    /* 2. Dynamically attach a discontinuous auxiliary pool (e.g., borrowing an idle buffer) */
    err = rt_tlsf_add_pool(&s_gfx_heap, s_gfx_temp_pool, sizeof(s_gfx_temp_pool));
    RT_ASSERT(err == RT_EOK);

    /* 3. Allocate, resize, and zero-allocate blocks */
    void *buf = rt_tlsf_alloc(&s_gfx_heap, 256);
    void *new_buf = rt_tlsf_realloc(&s_gfx_heap, buf, 512);
    if (new_buf != RT_NULL)
    {
        buf = new_buf;
    }
    void *arr = rt_tlsf_calloc(&s_gfx_heap, 64, sizeof(uint32_t));

    /* 4. Query usage statistics */
    rt_tlsf_info(&s_gfx_heap, &total, &used, &max_used);
    rt_kprintf("gfx_heap: total=%u, used=%u, max_used=%u\n", total, used, max_used);

    /* 5. Free blocks (prefer rt_tlsf_heap_free when the owning heap is known) */
    rt_tlsf_heap_free(&s_gfx_heap, arr);
    rt_tlsf_heap_free(&s_gfx_heap, buf);

    /* 6. Remove the auxiliary pool (returns -RT_EBUSY if any block in that pool is still allocated) */
    err = rt_tlsf_remove_pool(&s_gfx_heap, s_gfx_temp_pool);
    RT_ASSERT(err == RT_EOK);

    /* 7. Detach the heap object */
    rt_tlsf_detach(&s_gfx_heap);
    return 0;
}
```

---

### 3. Byte-Aligned Allocation (Peripheral and PSRAM D-Cache Line Alignment)

Under the SDK's default MPU configuration, on-chip SRAM bypasses D-Cache whereas external PSRAM is D-Cached (`32`-byte cache line). When a TLSF heap resides in cacheable PSRAM and a buffer is written by peripheral DMA followed by `mpu_dcache_invalidate()` (`SCB_InvalidateDCache_by_Addr`), or when a peripheral requires specific address alignment, use `rt_tlsf_memalign()` to align both the start address and padded size to `32` bytes (or another power of two) so cache-line invalidation does not discard dirty cache lines shared with adjacent heap block headers or data:

```c
#include <rtthread.h>

#define DCACHE_LINE_SIZE ((rt_size_t)32U)

void *alloc_psram_dma_buf(struct rt_tlsf_heap *heap, rt_size_t len)
{
    if (len == 0U || len > ((rt_size_t)-1) - (DCACHE_LINE_SIZE - 1U))
    {
        return RT_NULL;
    }
    /* align must be a power of two (e.g., 8, 16, 32, 64, 4096) */
    return rt_tlsf_memalign(heap, DCACHE_LINE_SIZE, RT_ALIGN(len, DCACHE_LINE_SIZE));
}
```

> **Note**: `rt_tlsf_memalign(&heap, align, size)` returns a native TLSF block pointer. **Free it directly with `rt_tlsf_heap_free(&heap, ptr)` or `rt_tlsf_free(ptr)`** (`RT_NULL` is safely ignored), and pass it directly to `rt_tlsf_size()` as needed—do not call the system heap's `rt_free_align()` on it. Although passing it to `rt_tlsf_realloc()` is memory-safe, if the block cannot expand in place and is relocated to a newly allocated block, the new address only guarantees base alignment (`4` bytes on 32-bit targets, `8` bytes on 64-bit targets) and **does not preserve the original higher alignment (such as `32` bytes)**; if strict alignment is still required after resizing, allocate a new block with `rt_tlsf_memalign()`, copy the data, and free the old block.

---

### 4. Wiring Custom Allocator Callbacks for Third-Party Libraries

When adapting custom allocator hooks for libraries such as LVGL or cJSON, choose between the two free functions according to context:

- **`rt_tlsf_heap_free(&heap, ptr)`**: Use when the owning `heap` instance is known; skips global heap-list lookup, validates ownership across `heap`'s pool list (constant for a single pool, `O(pools)` for multi-pool heaps), and performs core block coalescing and free-list insertion in `O(1)` time with minimal overhead.
- **`rt_tlsf_free(ptr)`**: Use when the callback signature does not carry a `heap` handle and pointers may originate from multiple registered `struct rt_tlsf_heap` instances; resolves the owning heap automatically by address range.

```c
#include <rtthread.h>

static struct rt_tlsf_heap s_ui_heap;
ALIGN(4) static uint8_t s_ui_pool[64 * 1024];

/* Must be called and succeed (RT_EOK) before registering or invoking the callbacks below */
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
    /* Call rt_tlsf_heap_free for a single dedicated heap, or rt_tlsf_free(ptr) across multiple heaps */
    rt_tlsf_heap_free(&s_ui_heap, ptr);
}
```

---

## Debugging, Diagnostics, and Platform Integration

### 1. Inspecting Heap Watermarks (`list_tlsf`)

With FinSH / MSH enabled, run `list_tlsf` in the serial console to view all registered TLSF heap instances (including the `heap` system heap and user instances):

```text
msh />list_tlsf
name     pool_size  usable     used       max_used   available
-------- ---------- ---------- ---------- ---------- ----------
heap     321020     318320     57108      108176     261212
gfx_heap 262144     259444     65536      131072     193908
```

- `pool_size`: Total raw physical bytes across initial and added pools.
- `usable`: Net allocatable bytes after deducting control table and pool headers.
- `used` / `max_used`: Current allocated bytes and historical peak watermark (including block headers).
- `available`: Remaining allocatable bytes.

### 2. Heap Integrity Checking (`rt_tlsf_check` / `memcheck`)

To diagnose suspected out-of-bounds writes corrupting heap metadata:
- For any independent `struct rt_tlsf_heap`, call `rt_tlsf_check(&heap)` directly in code (works even without `RT_USING_MEMTRACE`); returns `RT_EOK` if block chains and bitmaps are consistent, or `-RT_ERROR` if corruption is detected.
- For the TLSF system heap, enable `CONFIG_RT_USING_MEMTRACE=y` and run `memcheck` in the console or call `memcheck()` in code.

### 3. Memory Leak Tracing (`memtrace`)

With `CONFIG_RT_USING_MEMTRACE=y` enabled, run `memtrace` in the console to dump every block in the system heap along with its block capacity (TLSF-aligned block size including trace header), **caller return address**, and **allocation tick**:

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

Run `arm-none-eabi-addr2line -e main.elf -f -p 0x1204a5a5` to map the return address back to the exact source file and line; any entry suffixed with `: ***` indicates a block whose trace magic canary was overwritten.

### 4. Low-Power Sleep Retention and Crash Dump

All heaps registered via `rt_tlsf_init()` as well as the TLSF system heap integrate automatically with the SDK's power-management and crash-dump workflows with no extra application code required:
- **Context Backup (`USING_CONTEXT_BACKUP`)**: On HCPU, pools whose start addresses fall within HCPU SRAM or ITCM ranges have their allocated blocks and compact pool descriptors backed up before deep sleep and restored in place upon wakeup; pools outside those ranges are expected to reside in hardware-retained memory (such as PSRAM or RETM) and are re-linked in place without copying their payloads. Ensure the reserved retention backup buffer has enough capacity for all backed-up blocks, otherwise saving returns `RT_EFULL` and fails context backup.
- **Crash Coredump (`USING_COREDUMP`)**: When `COREDUMP_HCPU_HEAP_DATA_ENABLED` (enabled by default) is active and a full coredump is triggered, metadata and active allocated blocks of registered TLSF heaps (including the TLSF system heap and multi-instance heaps) in HCPU on-chip SRAM and external PSRAM (when `BSP_USING_PSRAM` is enabled) are exported automatically at pool granularity within available dump storage capacity (minidump `COREDUMP_MINIDUMP_ENABLED` does not export heap data).

> **Note**: The `struct rt_tlsf_heap` control variable itself should reside in default `.bss` / `.data` or retained RAM rather than `*_NON_RET_*` sections.

---

## API Reference

### Multi-Instance APIs (`RT_USING_TLSF_HEAP` or `RT_USING_TLSF`)

| Function Prototype | Description |
| :--- | :--- |
| `rt_err_t rt_tlsf_init(struct rt_tlsf_heap *heap, const char *name, void *start_addr, rt_size_t size)` | Initialize and register a TLSF heap object over `[start_addr, start_addr + size)`. Returns `RT_EOK` on success, `-RT_EINVAL` on invalid arguments, `-RT_ENOMEM` if too small for the control table, or `-RT_EBUSY` if already initialized or overlapping an existing pool. |
| `rt_err_t rt_tlsf_detach(struct rt_tlsf_heap *heap)` | Unregister a TLSF heap object and detach its internal semaphore. Private heaps support bulk arena teardown (all prior pointers become invalid immediately), returning `RT_EOK`; detaching the primary system heap returns `-RT_EINVAL`, and detaching a non-empty (or in-flight fallback) system-linked heap returns `-RT_EBUSY`. |
| `rt_err_t rt_tlsf_add_pool(struct rt_tlsf_heap *heap, void *start_addr, rt_size_t size)` | Append a discontinuous auxiliary memory pool to an initialized `heap`. Returns `RT_EOK`, or `-RT_EBUSY` on address overlap. |
| `rt_err_t rt_tlsf_remove_pool(struct rt_tlsf_heap *heap, void *start_addr)` | Remove an auxiliary pool added via `rt_tlsf_add_pool()` (the primary pool cannot be removed). Returns `RT_EOK` if all blocks in that pool are free, or `-RT_EBUSY` if any block is still allocated. |
| `void *rt_tlsf_alloc(struct rt_tlsf_heap *heap, rt_size_t size)` | Allocate `size` bytes from `heap` (aligned to `RT_ALIGN_SIZE`), or return `RT_NULL` on failure. |
| `void *rt_tlsf_memalign(struct rt_tlsf_heap *heap, rt_size_t align, rt_size_t size)` | Allocate `size` bytes aligned to `align` (must be a power of two) from `heap`, or return `RT_NULL` on failure. |
| `void *rt_tlsf_calloc(struct rt_tlsf_heap *heap, rt_size_t count, rt_size_t size)` | Allocate and zero-initialize `count * size` bytes from `heap`; returns `RT_NULL` on failure or integer overflow. |
| `void *rt_tlsf_realloc(struct rt_tlsf_heap *heap, void *ptr, rt_size_t newsize)` | Resize an allocated block (a non-`RT_NULL` `ptr` must belong to the specified `heap` and be currently allocated). Acts as `rt_tlsf_alloc(heap, newsize)` when `ptr == RT_NULL`; frees the block and returns `RT_NULL` when `newsize == 0`; when `newsize > 0`, returns `RT_NULL` on failure while leaving the original block intact (relocating expansion does not preserve higher alignment from `rt_tlsf_memalign()`). |
| `void rt_tlsf_heap_free(struct rt_tlsf_heap *heap, void *ptr)` | Free `ptr` back to the specified owning `heap` (`RT_NULL` is ignored; a non-`RT_NULL` `ptr` must belong to the specified `heap` and be currently allocated). |
| `void rt_tlsf_free(void *ptr)` | Automatically locate the owning registered TLSF heap and free `ptr` (`RT_NULL` is ignored). |
| `rt_size_t rt_tlsf_size(void *ptr)` | Return the usable net payload size in bytes of an allocated block `ptr` (returns `0` if `ptr` is `RT_NULL`). |
| `void rt_tlsf_info(struct rt_tlsf_heap *heap, rt_uint32_t *total, rt_uint32_t *used, rt_uint32_t *max_used)` | Query usable capacity, current allocated bytes, and peak allocated bytes (pass `RT_NULL` for any unneeded output). |
| `rt_uint32_t rt_tlsf_available_size(struct rt_tlsf_heap *heap)` | Return currently available free bytes in `heap`. |
| `rt_err_t rt_tlsf_check(struct rt_tlsf_heap *heap)` | Verify internal block chains and bitmaps of `heap`; returns `RT_EOK` if intact or `-RT_ERROR` if corrupted. |
| `rt_list_t *rt_tlsf_get_heap_list(void)` | Return the head of the global registered `struct rt_tlsf_heap` list. |
| `rt_bool_t rt_tlsf_has_pool(struct rt_tlsf_heap *heap, rt_tlsf_pool_filter_t pool_filter, void *user_data)` | Check whether `heap` contains at least one pool matching `pool_filter` (`RT_NULL` matches any attached pool). |
| `rt_err_t rt_tlsf_backup(struct rt_tlsf_heap *heap, rt_uint8_t *buf, rt_uint32_t max_size, rt_uint32_t *used_size, rt_compressor_cb_t compressor_cb)` | Serialize active allocated blocks across all pools of `heap` into `buf` (used by `context_backup`). |
| `rt_err_t rt_tlsf_backup_filtered(struct rt_tlsf_heap *heap, rt_uint8_t *buf, rt_uint32_t max_size, rt_uint32_t *used_size, rt_compressor_cb_t compressor_cb, rt_tlsf_pool_filter_t pool_filter, void *filter_data)` | Selectively serialize active blocks of non-retained pools matching `pool_filter` while recording hardware-retained pools for in-place re-linking (used by `context_backup`). |
| `rt_err_t rt_tlsf_restore(void *instance, rt_uint8_t *buf, rt_uint32_t size, rt_compressor_cb_t decompressor_cb)` | Restore a TLSF heap in place from a backup buffer and re-link any hardware-retained pools (used by `context_backup`). |
| `rt_err_t rt_tlsf_dump(struct rt_tlsf_heap *heap, rt_mem_dump_cb_t dump_cb, void *user_data, rt_uint32_t *dump_size, rt_uint32_t *actual_size)` | Export metadata and active blocks across all pools of `heap` via callback (used by `coredump`). |
| `rt_err_t rt_tlsf_dump_filtered(struct rt_tlsf_heap *heap, rt_mem_dump_cb_t dump_cb, void *user_data, rt_tlsf_pool_filter_t pool_filter, void *filter_data, rt_uint32_t *dump_size, rt_uint32_t *actual_size)` | Selectively export metadata and active blocks of pools in `heap` matching `pool_filter` via callback (used by `coredump`). |

### System Heap Extension APIs (Available Only When `RT_USING_TLSF` Is Enabled)

| Function Prototype | Description |
| :--- | :--- |
| `rt_err_t rt_system_heap_add_pool(void *begin_addr, void *end_addr)` | Append a discontinuous `[begin_addr, end_addr)` memory pool directly to the default TLSF system heap. |
| `rt_err_t rt_tlsf_add_to_sys(struct rt_tlsf_heap *heap)` | Link an independent `heap` as a fallback allocation pool for `rt_malloc()`. |
| `rt_err_t rt_tlsf_remove_from_sys(struct rt_tlsf_heap *heap)` | Unlink `heap` from the system heap fallback list (returns `-RT_EBUSY` while live blocks or in-flight operations remain). |
| `rt_uint32_t rt_mem_header_size(void)` | Return the per-block header size in bytes of the system heap under the active configuration. |
| `rt_uint32_t rt_mem_tail(void)` | Return the end address of the primary system heap pool. |
