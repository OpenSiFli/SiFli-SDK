# Small Memory and SLAB

`Small Memory` and `SLAB` are the two built-in **system-heap-only allocators** in the RT-Thread kernel. Neither exposes standalone multi-instance APIs; once selected, they are accessed through the standard `rt_malloc` / `rt_calloc` / `rt_realloc` / `rt_free` / `rt_malloc_align` APIs documented in [Dynamic Memory Heap](index.md).

---

## Small Memory (`RT_USING_SMALL_MEM`, Default)

`Small Memory` is the SDK's default system heap allocator, optimized for minimal static overhead and simple, predictable behavior on small-to-medium contiguous RAM regions.

### Behavior and Characteristics

- **Single contiguous region with linear scan**: Partitions one contiguous memory region into a doubly-linked block list. Allocations scan linearly from the lowest free pointer (`lfree`) for the first fitting block (First-Fit), and frees coalesce immediately with adjacent free blocks.
- **Metadata overhead**: No global bitmaps or size-class tables; `16 B` base header per block on 32-bit targets (`24 ~ 28 B` with `RT_USING_MEMTRACE`), with a minimum aligned data block size of `12 B`.
- **Full SDK feature support**: Supports `rt_mem_size()`, `rt_mem_available_size()`, `rt_mem_is_sysheap()`, malloc/free hooks (`RT_USING_HOOK`), `memcheck` and per-block `memtrace`, low-power retention (`USING_CONTEXT_BACKUP`), and crash heap dump (`USING_COREDUMP`).
- **Limitations**: Supports only a single contiguous region; under heavy fragmentation, free-block scanning scales linearly (`O(N)`) with the number of blocks in the heap.

### Kconfig Configuration

`RT_USING_SMALL_MEM` is enabled by default; to specify it explicitly in _proj.conf_:

```ini
CONFIG_RT_USING_SMALL_MEM=y
```

---

## SLAB (`RT_USING_SLAB`)

`SLAB` targets high-frequency uniform-size allocations over **large contiguous memory pools** (typically `>= 1 MB`), combining a page allocator with fixed-size object zones.

### Behavior and Characteristics

- **Pages and fixed-class zones**: Manages a single contiguous region in `4 KB` pages and maintains `72` fixed size classes for small objects (starting at `8 B`, with each zone sized `32 ~ 128 KB`; requests up to `zone_limit`, capped at `16 KB`, are served from zones, while larger requests or exact page multiples go directly to the page allocator).
- **Space trade-off**: Very fast allocation and deallocation for frequent same-sized objects with bounded worst-case overhead, but every size class used reserves a full zone (at least `32 KB`), making it unsuitable for small on-chip SRAM budgets.
- **Single contiguous region only**: Like `Small Memory`, `SLAB` does not support adding discontinuous memory pools at runtime.

### Limitations

> **Note**: When `RT_USING_SLAB` is enabled, the following APIs and SDK features are **not supported**:
>
> 1. **Unavailable query APIs**: `rt_mem_size()`, `rt_mem_available_size()`, and `rt_mem_is_sysheap()` are not implemented.
> 2. **Debug command differences**: With `RT_USING_MEMTRACE`, only page/zone summary `memtrace` is exported; `memcheck` is not exported.
> 3. **Low-power retention and coredump**: Neither `USING_CONTEXT_BACKUP` nor `USING_COREDUMP` backs up or dumps a `SLAB` system heap.

### Kconfig Configuration

To switch the system heap to `SLAB` in _proj.conf_:

```ini
CONFIG_RT_USING_SLAB=y
```

---

## Comparison and Switching Guidance

| Feature | Small Memory (Default) | SLAB |
| :--- | :--- | :--- |
| Static / reserved overhead | Minimal (no class tables) | Higher (reserves `32 ~ 128 KB` per active zone) |
| Per-block header (32-bit) | `16 B` (`24 ~ 28 B` with `MEMTRACE`) | No per-chunk header inside zones (managed per zone) |
| Allocation complexity | `O(N)` linear scan | Near-constant time on zone hit |
| Discontinuous pools | Not supported | Not supported |
| Sleep retention / coredump | Supported | Not supported |

If your project requires **discontinuous memory expansion**, **independent multi-instance heaps**, or **deterministic `O(1)` core allocation with `4 B` headers over large pools**, use the sibling [TLSF Memory Allocator](tlsf.md) or [Memheap](memheap.md).
