# Small Memory 与 SLAB

`Small Memory` 与 `SLAB` 是 RT-Thread 内核内置的两套**系统主堆专用分配器**，二者均不提供独立多实例 API，启用后直接通过 [动态内存堆](index.md) 中的 `rt_malloc` / `rt_calloc` / `rt_realloc` / `rt_free` / `rt_malloc_align` 等标准接口使用。

---

## Small Memory（`RT_USING_SMALL_MEM`，默认）

`Small Memory` 是 SDK 默认启用的系统主堆算法，设计目标是极小的静态控制开销与简单可靠的实现，适合中小容量单段连续 RAM 场景。

### 工作机制与特点

- **单段连续堆 + 顺序查找**：将单段连续内存划分为带块头的双向链表，分配时从低地址空闲指针 `lfree` 起顺序查找首个满足大小的空闲块（First-Fit），释放时与前后物理相邻空闲块自动合并。
- **元数据开销**：无全局位图或分档表，32 位下每块基础头部 `16 B`（开启 `RT_USING_MEMTRACE` 后增至 `24 ~ 28 B`），单块最小有效数据区按 `12 B` 对齐提升。
- **完整 SDK 特性支持**：支持 `rt_mem_size()`、`rt_mem_available_size()`、`rt_mem_is_sysheap()`、分配/释放钩子（`RT_USING_HOOK`）、`memcheck` / 逐块 `memtrace`、`USING_CONTEXT_BACKUP` 低功耗掉电休眠保持以及 `USING_COREDUMP` 死机堆转储。
- **局限**：仅支持单段连续内存；在长期高频变长分配导致碎片较多时，查找空闲块的耗时随链表长度线性增长（`O(N)`）。

### Kconfig 配置

`RT_USING_SMALL_MEM` 默认开启；若需显式指定，可在 _proj.conf_ 中配置：

```ini
CONFIG_RT_USING_SMALL_MEM=y
```

---

## SLAB（`RT_USING_SLAB`）

`SLAB` 面向**大容量连续内存**（通常 `>= 1 MB`）上的高频同尺寸对象分配，采用页分配器 + 固定档位 Zone 的两层架构。

### 工作机制与特点

- **页与 Zone 分档**：底层以 `4 KB` 页为粒度管理整段连续内存；对小尺寸分配维护 `72` 个固定尺寸档位（最小块 `8 B` 起步，每个 Zone 大小 `32 ~ 128 KB`，单次申请不超过 `zone_limit`、上限 `16 KB` 时走 Zone 快速分配，超出上限或为整页倍数时直接走页分配器）。
- **元数据与空间特征**：同尺寸高频分配和释放速度极快，最坏内部碎片有界；但由于每个被用到的尺寸档位都需要预留整个 Zone（至少 `32 KB`），在中小容量片内 SRAM 中会显著增加常驻预留开销。
- **仅支持单段连续内存**：与 `Small Memory` 相同，不支持动态追加多段非连续内存池。

### 功能限制

> **注意**：选择 `RT_USING_SLAB` 时，以下接口和 SDK 特性**不受支持**：
>
> 1. **未实现的查询 API**：`rt_mem_size()`、`rt_mem_available_size()`、`rt_mem_is_sysheap()` 未定义。
> 2. **调试命令差异**：开启 `RT_USING_MEMTRACE` 时仅导出页/Zone 统计级 `memtrace`，不导出 `memcheck`。
> 3. **低功耗与死机转储**：`USING_CONTEXT_BACKUP` 睡眠保持与 `USING_COREDUMP` 死机堆转储均不支持 `SLAB` 主堆。

### Kconfig 配置

在 _proj.conf_ 中将系统主堆切换为 `SLAB`：

```ini
CONFIG_RT_USING_SLAB=y
```

---

## 对比与切换建议

| 特性 | Small Memory（默认） | SLAB |
| :--- | :--- | :--- |
| 静态/预留开销 | 极低（无分档表） | 较高（按需按 Zone 预留，每 Zone `32 ~ 128 KB`） |
| 单块头部开销（32 位） | `16 B`（开启 `MEMTRACE` 为 `24 ~ 28 B`） | Zone 内无逐块头（按 Zone 页头管理） |
| 分配复杂度 | `O(N)` 顺序扫描 | Zone 命中接近常数时间 |
| 多段非连续内存 | 不支持 | 不支持 |
| 休眠保持 / 死机堆转储 | 支持 | 不支持 |

若工程需要**多段非连续内存扩展**、**独立多实例堆**或**大池下更优的 `O(1)` 分配确定性与 `4 B` 块头**，请改用同级的 [TLSF 内存分配器](tlsf.md) 或 [Memheap 内存堆](memheap.md)。
