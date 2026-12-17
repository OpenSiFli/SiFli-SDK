# 内存管理

SDK 内核的内存管理分为两大类，分别面向**变长动态分配**与**定长固定块分配**场景：

- **动态内存堆（Heap）**：支持按需申请任意大小的内存块，分配器内部完成块切分与相邻空闲块合并。涵盖统一系统主堆（`rt_malloc` 系列）及多实例独立堆（`rt_memheap_*` / `rt_tlsf_*`），底层可在 `Small Memory`（默认）、`SLAB`、`Memheap`、`TLSF` 四种堆分配器之间按需选择。
- **静态内存池（`rt_mempool`）**：将一块内存预先切分为大小相等的固定块，无外部碎片，且支持在无空闲块时挂起线程等待。

```mermaid
flowchart TD
    App["应用代码 / 中间件"]
    Heap["动态内存堆 (变长分配)"]
    Pool["静态内存池 (定长分配 / 阻塞等待)"]

    SmallSlab["Small Memory (默认) / SLAB"]
    Memheap["Memheap (rt_memheap)"]
    Tlsf["TLSF (rt_tlsf)"]
    Mempool["Mempool (rt_mempool)"]

    App -->|"rt_malloc / 多实例堆"| Heap
    App -->|"rt_mp_*"| Pool

    Heap -->|"仅系统主堆"| SmallSlab
    Heap -->|"多实例 / 系统主堆"| Memheap
    Heap -->|"多实例 / 系统主堆"| Tlsf
    Pool --> Mempool

    classDef default fill:transparent,stroke:#888888,stroke-width:1.5px;
    linkStyle default stroke:#888888,stroke-width:1.5px;
```

---

## 配置与组件选型

在 `menuconfig` 中进入 `RT-Thread Kernel -> Memory Management` 配置内存管理功能：

| Kconfig 配置宏 | 默认值 | 功能与开销特点 | 适用场景与文档 |
| :--- | :---: | :--- | :--- |
| `RT_USING_SMALL_MEM` | `y` | 默认系统主堆；32 位下基础块头 `16 B`（开启 `RT_USING_MEMTRACE` 后增至 `24 ~ 28 B`），静态开销极小；仅支持单段连续内存。 | 常规中小容量单段 RAM 主堆。详见 [Small Memory 与 SLAB](heap/small_mem_slab.md)。 |
| `RT_USING_SLAB` | `n` | 系统主堆按 `4 KB` 页与固定档位 Zone 预留分配；仅支持单段连续内存。 | 大容量（通常 `>= 1 MB`）连续内存下的高频同尺寸分配。详见 [Small Memory 与 SLAB](heap/small_mem_slab.md)。 |
| `RT_USING_MEMHEAP` | `n` | 启用多实例 `struct rt_memheap`（`rt_memheap_*` 接口）；32 位下默认每块基础头部 `28 B`（开启 `RT_USING_MEMTRACE` 后 `36 B`），可选 `RT_USING_MEMHEAP2` 精简块头顺序扫描实现（基础头部 `20 B`）。 | 基于 `rt_memheap` 的既有模块或独立子系统内存堆。详见 [Memheap 内存堆](heap/memheap.md)。 |
| `RT_USING_MEMHEAP_AS_HEAP` | `n` | 依赖 `RT_USING_MEMHEAP`（与 `RT_USING_MEMHEAP2` 互斥，不可同时开启），将已挂载的 `rt_memheap` 实例串联作为系统主堆。 | 需要将多段不连续 RAM 通过 `rt_memheap` 组合为主堆的工程。详见 [Memheap 内存堆](heap/memheap.md)。 |
| `RT_USING_TLSF` | `n` | 系统主堆使用 TLSF（自动开启 `RT_USING_TLSF_HEAP`）；空闲块查找、切分与合并核心操作为 `O(1)` 固定耗时，每块头部 `4 B`，首池控制表约 `0.95 ~ 2.7 KB`；支持追加多段非连续内存（仅支持 HCPU，LCPU 工程因系统主堆符号固化在 ROM 内不可选）。 | 高频变长分配、GUI / PSRAM 大池、对分配延迟敏感的工程。详见 [TLSF 内存分配器](heap/tlsf.md)。 |
| `RT_USING_TLSF_HEAP` | `n` | 启用多实例 `struct rt_tlsf_heap`（`rt_tlsf_*` 接口），不改变系统默认主堆；建议单个池容量 `>= 16 KB`。 | 保持系统默认主堆不变，单独管理 PSRAM、渲染或解码内存池。详见 [TLSF 内存分配器](heap/tlsf.md)。 |
| `RT_USING_MEMPOOL` | `y` | 启用静态定长内存池（`rt_mp_*` 接口）；每块仅占 `4 B` 内部链表指针，支持线程阻塞等待。 | 固定大小的消息包、通信帧或描述符池。详见 [静态内存池](mempool.md)。 |
| `RT_USING_NOHEAP` | `n` | 禁用系统动态主堆。 | 纯静态内存分配工程。 |
| `RT_USING_MEMTRACE` | `n` | 开启内存追踪调试，记录块魔数、调用点返回地址与申请 Tick；在 `Small Memory` / `TLSF` 主堆下导出 `memcheck` 与逐块 `memtrace` 命令，在 `SLAB` 主堆下导出页/Zone 级 `memtrace` 命令（`Memheap` 不导出该命令）。 | 开发调试阶段排查内存越界踩踏与内存泄漏。 |

---

## 章节导航

```{toctree}
:maxdepth: 2
:titlesonly:

heap/index
mempool
```

---

## 内存状态查看与调试

### FinSH / MSH 串口命令

| 控制台命令 | 启用条件 | 用途 |
| :--- | :--- | :--- |
| `list_mem` | 启用系统主堆 + `RT_USING_FINSH` | 查看默认系统主堆总容量（`total`）、当前已用（`used`）与历史最高水位（`maximum allocated`）；使用 `TLSF` 或 `Memheap` 主堆时还会额外显示不含块头的净载荷（`actual used`），但不含通过 `*_add_to_sys()` 挂接的后备堆（后备堆请使用 `list_tlsf` / `list_memheap` 查看）。 |
| `list_tlsf` | `RT_USING_TLSF_HEAP`（或 `RT_USING_TLSF`）+ `RT_USING_FINSH` | 查看所有已注册 `struct rt_tlsf_heap` 实例的池大小、可用总量、当前已用、历史峰值与剩余字节数。 |
| `list_memheap` | `RT_USING_MEMHEAP` + `RT_USING_FINSH` | 查看所有已注册 `struct rt_memheap` 实例的 `pool size`、`max used size` 与 `available size`。 |
| `list_mempool` | `RT_USING_MEMPOOL` + `RT_USING_FINSH` | 查看所有定长内存池的单块大小、总块数、空闲块数及当前挂起等待的线程。 |
| `memcheck` | `Small Memory` 或 `TLSF` 主堆 + `RT_USING_MEMTRACE` + `RT_USING_FINSH` | 校验系统主堆各内存块的魔数与链表/位图一致性，排查写越界（`SLAB` / `Memheap` 未导出）。 |
| `memtrace` | `Small Memory` / `TLSF` / `SLAB` 主堆 + `RT_USING_MEMTRACE` + `RT_USING_FINSH` | 在 `Small Memory` / `TLSF` 下打印主堆所有内存块的地址、大小、申请处返回地址（`ret_addr`）与申请 Tick（魔数损坏块标记 `: ***`，配合 `arm-none-eabi-addr2line -e main.elf -f -p <ret_addr>` 定位代码位置）；在 `SLAB` 下仅输出页与 Zone 统计信息（`Memheap` 未导出）。 |

### 低功耗休眠与死机转储说明

- **低功耗睡眠保持（`USING_CONTEXT_BACKUP`）**：在 HCPU 上，位于非保持（Non-retention）HCPU SRAM 或 ITCM 区间内的系统主堆（`Small Memory` / `TLSF` / `Memheap`，不含 `SLAB`）及已注册的 `rt_tlsf_heap` / `rt_memheap` 内存池，会在进入掉电休眠前自动备份至保持 RAM（Retention RAM）缓冲区并在唤醒后原址恢复，应用无需在唤醒后重新分配内存（注意：`rt_tlsf_heap` 在内存池横跨 SRAM 与保持型 PSRAM/RETM 时支持按池粒度过滤，而 `rt_memheap` 按 `start_addr` 过滤，且备份数据总量须在预留的保持缓冲区容量范围内）。
- **死机现场转储（`USING_COREDUMP`）**：当 `COREDUMP_HCPU_HEAP_DATA_ENABLED`（默认开启）启用且触发完整转储（Full Coredump）时，系统按起始地址通过 `HCPU_IS_SRAM_ADDR()` 分两阶段导出：先导出 HCPU 片内 SRAM 中的堆，再在开启 `BSP_USING_PSRAM` 且非 SRAM 区域（如外部 PSRAM）可访问时导出非 SRAM 堆；覆盖系统主堆（`Small Memory` / `TLSF` / `Memheap`，不含 `SLAB`）及已注册多实例堆的元数据与活跃分配块（受转储存储容量限制，且每个堆/池应完整位于同一受支持内存区间；最小转储 `COREDUMP_MINIDUMP_ENABLED` 不导出堆数据）。
