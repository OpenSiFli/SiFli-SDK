# Memory Management

Memory management in the SDK kernel is divided into two primary categories targeting **variable-size dynamic allocation** and **fixed-size block allocation**:

- **Dynamic Memory Heap**: Allocates arbitrary-sized blocks on demand with internal splitting and coalescing. It covers both the unified system heap (`rt_malloc` family) and multi-instance independent heaps (`rt_memheap_*` / `rt_tlsf_*`), backed by `Small Memory` (default), `SLAB`, `Memheap`, or `TLSF`.
- **Static Memory Pool (`rt_mempool`)**: Pre-divides a buffer into equal-sized fixed blocks with zero external fragmentation and optional thread suspension when no free block is available.

```mermaid
flowchart TD
    App["Application Code / Middleware"]
    Heap["Dynamic Memory Heap (Variable-Size)"]
    Pool["Static Memory Pool (Fixed-Size / Blocking Wait)"]

    SmallSlab["Small Memory (Default) / SLAB"]
    Memheap["Memheap (rt_memheap)"]
    Tlsf["TLSF (rt_tlsf)"]
    Mempool["Mempool (rt_mempool)"]

    App -->|"rt_malloc / multi-instance heaps"| Heap
    App -->|"rt_mp_*"| Pool

    Heap -->|"System heap only"| SmallSlab
    Heap -->|"Multi-instance / system heap"| Memheap
    Heap -->|"Multi-instance / system heap"| Tlsf
    Pool --> Mempool

    classDef default fill:transparent,stroke:#888888,stroke-width:1.5px;
    linkStyle default stroke:#888888,stroke-width:1.5px;
```

---

## Configuration and Component Selection

Open `menuconfig` and navigate to `RT-Thread Kernel -> Memory Management` to configure memory management options:

| Kconfig Macro | Default | Characteristics and Overhead | Recommended Use Case & Guide |
| :--- | :---: | :--- | :--- |
| `RT_USING_SMALL_MEM` | `y` | Default system heap; `16 B` base header per block on 32-bit targets (`24 ~ 28 B` with `RT_USING_MEMTRACE`), minimal static metadata; single contiguous region only. | General small-to-medium single-region RAM system heap. See [Small Memory and SLAB](heap/small_mem_slab.md). |
| `RT_USING_SLAB` | `n` | System heap based on `4 KB` pages and fixed-class zones; single contiguous region only. | High-frequency uniform-size allocations over a large contiguous pool (typically `>= 1 MB`). See [Small Memory and SLAB](heap/small_mem_slab.md). |
| `RT_USING_MEMHEAP` | `n` | Enables multi-instance `struct rt_memheap` (`rt_memheap_*` APIs); `28 B` base header per block on 32-bit targets (`36 B` with `RT_USING_MEMTRACE`), or optional `RT_USING_MEMHEAP2` compact-header linear-scan variant (`20 B` base header). | Existing modules or isolated subsystem heaps built on `rt_memheap`. See [Memheap](heap/memheap.md). |
| `RT_USING_MEMHEAP_AS_HEAP` | `n` | Requires `RT_USING_MEMHEAP` (mutually exclusive with `RT_USING_MEMHEAP2`); links registered `rt_memheap` instances together as the system heap. | Combining multiple discontinuous RAM regions as the system heap via `rt_memheap`. See [Memheap](heap/memheap.md). |
| `RT_USING_TLSF` | `n` | TLSF system heap (automatically selects `RT_USING_TLSF_HEAP`); `O(1)` core free-block lookup, splitting, and coalescing, `4 B` header per block, `~0.95 ~ 2.7 KB` primary control table; supports discontinuous pool expansion (HCPU only; unavailable on LCPU where system heap symbols are ROM-bound). | High-frequency variable-size allocations, GUI / PSRAM pools, and latency-sensitive workloads. See [TLSF Memory Allocator](heap/tlsf.md). |
| `RT_USING_TLSF_HEAP` | `n` | Enables multi-instance `struct rt_tlsf_heap` (`rt_tlsf_*` APIs) without changing the default system heap; `>= 16 KB` per pool recommended. | Managing dedicated PSRAM, rendering, or codec pools while keeping the default system heap unchanged. See [TLSF Memory Allocator](heap/tlsf.md). |
| `RT_USING_MEMPOOL` | `y` | Enables static fixed-block memory pools (`rt_mp_*` APIs); `4 B` internal pointer overhead per block with blocking thread wait support. | Fixed-size message packets, communication frames, or descriptor pools. See [Static Memory Pool](mempool.md). |
| `RT_USING_NOHEAP` | `n` | Disables the system dynamic heap. | Purely static memory allocation builds. |
| `RT_USING_MEMTRACE` | `n` | Enables memory tracing: records block magic canary, caller return address, and allocation tick; exports `memcheck` and per-block `memtrace` under `Small Memory` / `TLSF`, and page/zone `memtrace` under `SLAB` (not exported under `Memheap`). | Debugging heap overflows and memory leaks during development. |

---

## Sections

```{toctree}
:maxdepth: 2
:titlesonly:

heap/index
mempool
```

---

## Memory Inspection and Debugging

### FinSH / MSH Console Commands

| Command | Prerequisites | Purpose |
| :--- | :--- | :--- |
| `list_mem` | System heap enabled + `RT_USING_FINSH` | Display total capacity (`total`), current usage (`used`), and peak watermark (`maximum allocated`) of the default system heap; under `TLSF` and `Memheap` system heaps, also displays net payload excluding headers (`actual used`), but excludes fallback heaps attached via `*_add_to_sys()` (use `list_tlsf` / `list_memheap` to inspect all instances). |
| `list_tlsf` | `RT_USING_TLSF_HEAP` (or `RT_USING_TLSF`) + `RT_USING_FINSH` | Display pool size, usable capacity, current usage, peak watermark, and available bytes for all registered `struct rt_tlsf_heap` instances. |
| `list_memheap` | `RT_USING_MEMHEAP` + `RT_USING_FINSH` | Display `pool size`, `max used size`, and `available size` for all registered `struct rt_memheap` instances. |
| `list_mempool` | `RT_USING_MEMPOOL` + `RT_USING_FINSH` | Display block size, total blocks, free blocks, and suspended threads for all fixed-block memory pools. |
| `memcheck` | `Small Memory` or `TLSF` heap + `RT_USING_MEMTRACE` + `RT_USING_FINSH` | Verify block magic canaries and list/bitmap consistency on the system heap to detect buffer overflows (not exported under `SLAB` / `Memheap`). |
| `memtrace` | `Small Memory` / `TLSF` / `SLAB` heap + `RT_USING_MEMTRACE` + `RT_USING_FINSH` | Under `Small Memory` / `TLSF`, dumps address, size, caller return address (`ret_addr`), and allocation tick of every block (marking corrupted blocks with `: ***`; pass `<ret_addr>` to `arm-none-eabi-addr2line -e main.elf -f -p <ret_addr>`); under `SLAB`, displays page and zone statistics only (not exported under `Memheap`). |

### Low-Power Sleep Retention and Crash Dump

- **Low-Power Sleep Retention (`USING_CONTEXT_BACKUP`)**: On HCPU, the system heap (`Small Memory` / `TLSF` / `Memheap`, excluding `SLAB`) and registered `rt_tlsf_heap` / `rt_memheap` pools located in non-retention HCPU SRAM or ITCM ranges are automatically backed up to the retention RAM buffer before power-down sleep and restored in place on wakeup, requiring no manual reallocation in application code (note that `rt_tlsf_heap` supports pool-level filtering when pools span SRAM and retained PSRAM/RETM, while `rt_memheap` filters by `start_addr`, and total backed-up data must fit within the reserved retention buffer capacity).
- **Crash Coredump (`USING_COREDUMP`)**: When `COREDUMP_HCPU_HEAP_DATA_ENABLED` (enabled by default) is active and a full coredump is triggered, heaps are classified by start address via `HCPU_IS_SRAM_ADDR()` and exported in two phases: HCPU on-chip SRAM heaps first, followed by non-SRAM heaps (such as external PSRAM) when `BSP_USING_PSRAM` is enabled and the region is accessible at crash time; this covers metadata and active allocated blocks of the system heap (`Small Memory` / `TLSF` / `Memheap`, excluding `SLAB`) and registered multi-instance heaps within available dump storage capacity (each heap or pool should lie wholly within one supported memory region; minidump `COREDUMP_MINIDUMP_ENABLED` does not export heap data).
