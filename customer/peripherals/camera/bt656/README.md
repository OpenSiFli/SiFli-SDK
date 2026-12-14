# BT.656 视频输入驱动（ARK7128 / SF32LB57x）

本目录提供两层：

- **通用 BT.656 层**（`bt656.c` / `bt656.h`）：DCMI 配置、DMA、多缓冲借还、
  cache 维护、超时恢复。**应用只依赖这一层**，不出现任何解码芯片名字。
- **ARK7128 芯片适配层**（`ark7128.c` / `ark7128_cfg.c` / `ark7128_i2c.c`）：
  I2C 分页寄存器、寄存器表、格式几何、模拟输入通道、引脚，通过
  `bt656_decoder_ops` 注册到通用层。以后换一颗 BT.656 解码芯片，只需要
  新写一个 ops 实现，应用与 `bt656.c` 都不用改。

驱动只输出原始 YUV422(UYVY)，不做像素格式转换：显示侧由 EPIC 硬件完成
YUV422 → RGB565，**没有 CPU 回退**（EPIC 不可用或失败时保留上一帧并报错）；
采集与缓冲里始终是完整帧，1:1 裁剪只发生在显示侧（例程见
[`example/rt_device/bt656`](../../../../example/rt_device/bt656/README.md)）。

## 文件结构

| 文件 | 作用 |
|---|---|
| `bt656.h` | **应用头文件**：`bt656_init/start/get/release/stop/stats` 等 |
| `bt656_decoder.h` | 驱动内部头：`bt656_decoder_ops`、注册函数，应用不要包含 |
| `bt656.c` | 通用层：HAL_DCMI/HAL_DMA、缓冲池、借还、cache、恢复、IRQ |
| `ark7128.h` | 芯片适配层内部头（`ark7128_mode_t`、注册函数） |
| `ark7128.c` | 芯片适配：I2C、引脚、软复位/锁定、ops 注册 |
| `ark7128_cfg.c/.h` | 各输入格式的寄存器表、几何、传输模式（`xfer`）与缓冲池规格 |
| `ark7128_i2c.c/.h` | 分页寄存器读写、芯片 ID、锁定检测 |
| `Kconfig` | `Board Peripherals → Camera → BT.656 Camera` 菜单、`Decoder chip` 选择与 `Video input format` 选项 |

## 板级连接（由板级 pinmux 配置）

引脚在板级 `customer/boards/sf32lb57-dpi-hdk_base/bsp_pinmux.c` 的
`BSP_USING_BT656` 块中配置；驱动不再调用 `HAL_PIN_Set`。I2C 总线名由
Kconfig `ARK7128_I2C_BUS_NAME` 选择（默认 `"i2c1"`）。

| 功能 | 引脚 / 参数 |
|---|---|
| I2C 总线名 | Kconfig `ARK7128_I2C_BUS_NAME`（默认 `"i2c1"`） |
| I2C1 SCL | `PA23`（上拉） |
| I2C1 SDA | `PA22`（上拉） |
| 从机地址 | `0x58`（`0xB0 >> 1`） |
| 模拟输入 | 默认 VIN2，由 Kconfig `ARK7128_INPUT_SEL` 选择（page `0x10` / reg `0x0B` = `0x11`） |
| 模块复位 | 无（模块自带 RC 上电复位） |
| DCMI CLK | `PA03` |
| DCMI D0..D7 | `PA04 / PA08 / PA09 / PA05 / PA10 / PA07 / PA36 / PA35` |

## 配置

`menuconfig` → `Board Peripherals` → `Camera` → `BT.656 Camera` →
`Decoder chip` → `ARK7128` → `Video input format`（以及同级菜单里的
`Default analog input channel`）：

| 选项 | 符号 | 几何 | 完成判据 |
|---|---|---|---|
| CVBS NTSC（默认） | `ARK7128_VIDEO_CVBS_NTSC` | 720×240 单场 | 循环 DMA 的 HT/TC，各表示一场 |
| CVBS PAL | `ARK7128_VIDEO_CVBS_PAL` | 720×288 单场 | GPDMA 传输完成 |
| AHD 720P 25fps | `ARK7128_VIDEO_AHD_720P_25` | 1280×720 整帧 | 循环 DMA 的 HT/TC，各表示一帧 |
| AHD 720P 30fps | `ARK7128_VIDEO_AHD_720P_30` | 1280×720 整帧 | 循环 DMA 的 HT/TC，各表示一帧 |

驱动在 `bt656_init()` 时按格式的 `xfer` 字段和缓冲池（块数 / `buffer_stride`）
确定传输模式；运行期只按该模式走统一流程，不再区分摄像头型号。

`proj.conf`：

```conf
CONFIG_BSP_USING_BT656=y        # generic BT.656 capture layer
CONFIG_BSP_USING_ARK7128=y      # decoder chip
# 视频格式由 menuconfig 的 Video input format 选择
```

换输入通道时再加一行（不写则用默认值 1 = VIN2）：

```conf
CONFIG_ARK7128_INPUT_SEL=1      # 0=VIN1 1=VIN2 2=VIN3 3=VIN4
```

I2C 控制总线由 `ARK7128_I2C_BUS_NAME`（string，默认 `"i2c1"`）选择；所选总线
需要在 `Board Peripherals → I2C` 里使能，引脚在板级 `bsp_pinmux.c` 配置。

模拟输入通道由 `ARK7128_INPUT_SEL`（int，`range 0 3`，默认 `1` 即 VIN2）选择，
不再需要在 `ark7128_i2c.h` 里改宏。该值是"下载寄存器表之后选用的通道"，驱动
在每次 `ark7128_i2c_config()` 结束时重新应用它；需要运行期切换的应用仍可调用
`bt656_set_source()`，驱动会记住最后一次选择的通道。

> 通用层自己提供 `DCMI_IRQHandler`，因此 `CONFIG_BSP_USING_DCMI` 必须关闭
> （Kconfig 已做成互斥）。DCMI 由 HAL 直接驱动，不经过 RT-Thread 的
> `"dcmi"` 设备。

## 应用 API

```c
#include "bt656.h"

int  bt656_init(void);
int  bt656_start(void);
int  bt656_stop(void);
int  bt656_deinit(void);

int  bt656_get(struct bt656_frame *frame, rt_int32_t timeout_ms);
void bt656_release(struct bt656_frame *frame);
void bt656_stats(rt_uint32_t *frames, rt_uint32_t *dropped, rt_uint32_t *errors);

int  bt656_set_source(rt_uint8_t source);
const struct bt656_format *bt656_get_format(void);
rt_uint16_t bt656_detect(void);
rt_uint8_t  bt656_signal_locked(void);
```

只有连续采集一种模型；`camera snapshot` 这类"取一帧"的用法是
`bt656_start()` → `bt656_get()` → `bt656_release()` → `bt656_stop()`。

### 帧所有权

- `bt656_get()` 借出一帧，`frame->data` 指向驱动内部缓冲，已做 cache 无效化；
- `frame->token` 是借还令牌，原样传回 `bt656_release()`；
- 循环 DMA（AHD / CVBS NTSC）：只有两块缓冲组成的循环 DMA，`get` 永远返回
  **最新完成的帧/场**，消费者慢时正在读的那块可能已被 DMA 覆盖（撕裂帧）。
  `frame->seq` 变化后 `bt656_release()` 会忽略这个旧令牌，不会错误地释放新帧；
- 逐场 DMA（CVBS PAL）：从 `get` 成功到 `release` 之间，这块缓冲不会被 DMA
  重新写入；
- 忘记 `release` 不会泄漏内存；逐场格式会逐块减少可用缓冲，循环 DMA 下一个
  边界直接覆盖旧槽（计入 `dropped`）；
- `bt656_stop()` 之后，尚未归还的帧立即失效（缓冲会被下一次 `start` 复用）；
  不得再使用旧句柄；
- **只支持一个消费线程**：通知信号量和就绪槽按“一帧在途”设计，多个线程
  并发调用 `get` 会互相抢走唤醒。

### 背压

缓冲池固定（AHD / CVBS NTSC 2 块 / CVBS PAL 3 块），最多保留一帧待取："丢旧保新"；
内存占用恒定，延迟不会随运行时间增长。

- 循环 DMA（AHD / CVBS NTSC）：DMA 永不停，每到一个 HT/TC 边界就发布当前槽并把
  另一槽置为“正在写”：该槽里若还有上一帧（`READY` 未被取走）或正被消费者读
  （`READING`），这一帧就被覆盖并计入 `dropped`；
- 逐场 DMA（CVBS PAL）：没有 `FREE` 槽时，优先回收最旧的 `READY` 槽（已完成但
  尚未被 `get` 取走），把该 buffer 交给 DMA，并发布刚完成的帧；只有其余槽全部是
  `READING`（应用正持有）时，才丢弃新帧并计入 `dropped`。这样旧 `READY` 帧
  不会长期压住更新的帧。

```c
bt656_init();
bt656_start();
while (running) {
    struct bt656_frame f;
    if (bt656_get(&f, 500) == RT_EOK) {
        /* f.data / f.width / f.height / f.stride / f.bytes / f.seq */
        bt656_release(&f);
    }
}
bt656_stop();
```

## 采集流程

```
bt656_init()
  └ ops->init()                        // I2C + 读 ID + 首次下发寄存器表
    HAL_DMA_Init + 链接 DCMI 句柄 + NVIC
    （循环 DMA：DMA_CIRCULAR + 注册 HT/TC 回调；逐场：DMA_NORMAL + 只注册 TC）

bt656_start()
  └ ops->configure()                   // 解码器软复位 + 重下整表
    ops->wait_ready(800)               // 连续 5 次锁定，超时固定 800 ms
    清空缓冲池 / cache
    DCMI 门控复位 + HAL_DCMI_Init()     // 嵌入式同步、码组、CM、IE 等
    HAL_DCMI_Start_DMA(第 0 块)

循环 DMA（AHD / CVBS NTSC）
  HAL_DCMI_Init                        // 只有同步码/掩码（ESCR/ESUR）决定"帧"= 有效行
                                       // 不设 CWSTRT/CWSIZE、不置 CR.CROP
  HAL_DCMI_Start_DMA(块 0, 2 * frame_bytes)   // 只装一次，硬件自动回绕
  FRAME 中断（帧边界，消隐行）
  -> 中断内 HAL_DCMI_Stop + 重新 Start_DMA     // 不进线程，避免调度把重启推出 VBI
  HT 中断（块 0 完成）-> 槽 0 READY，槽 1 置“正在写”
  TC 中断（块 1 完成）-> 槽 1 READY，槽 0 置“正在写”
  HT/TC 中断里不重装 DMA、不做 cache、不打日志

逐场（CVBS PAL）
  TC 中断 -> 发布当前场，HAL_DCMI_Start_DMA(下一块)，CAPTURE 保持常开
```

循环 DMA 格式不再在帧末停 DMA、不再清 `CR.CAPTURE`：帧边界由固定的 HT/TC 字节
位置决定，DMA 从不停，因此不存在“每帧重新对齐”造成的上下滚动。启动时在
FRAME 中断里把 CAPTURE 放到 VBI 里重启一次，保证第一行有效数据就是帧首行
（否则 `stop`→`start` 后画面会随机上下偏移）；启动后的第一个边界由驱动丢弃。
重启放在中断里而不是等待线程里，线程调度再忙也只会晚几个 µs，不会把重启推出
VBI、落进有效图像区。

> 循环 DMA 路径要求两块缓冲连续（`buffer_stride == frame_bytes`，块数 ≥ 2），
> 否则 `bt656_init()` 直接返回 `-RT_EINVAL`，不会带着错误布局起流。因此
> `ARK7128_CFG_STREAM_STRIDE` 必须等于所选格式的 `frame_bytes`：
> AHD 为 1280×720×2，CVBS NTSC 为 1440×240，不能再用 PAL 的 1440×288 共用。

> 循环 DMA 的帧边界完全由固定 HT/TC 字节位置决定，一旦 DCMI 丢字（OVR/FSM/PACK）
> 或掉信号重锁，边界就可能错位。错误回调只置标志，消费者线程在 `bt656_get()`
> 里处理，且**必须区分“已经有帧在流”与“还没锁上”**：
> - 自上次 arm 后还没有发布过帧（典型是启动/重锁瞬间的 FSM 错误）：只限频打印
>   `dcmi error 0x<x>, waiting for a valid frame`，**不复位 DCMI**，
>   否则每次重装都会立刻再报同一个错误，形成复位死循环。该请求不会被丢弃，
>   而是记入 `s_resync_pending`，等帧真正流起来后按下面的限频规则补做（补做本身
>   同样会丢掉重同步后的第一个边界）；
> - 已经有帧发布过（说明是运行中丢字）：复位 DCMI、重装循环 DMA，并丢弃重同步
>   后的第一个边界（`s_first`），日志为 `dcmi error 0x<x>, re-sync capture`。
>   距上次恢复不足 1 s 时不重启、也不打印错误行，请求保留到后续 `bt656_get()`
>   轮询里补做，所以错位最多持续约 1 秒加一个帧周期就会自愈；
> - 无论是错误触发的重同步，还是超时路径里的 `restart capture`，只要重新 arm
>   成功，都会清掉挂起请求并重置这 1 s 限频窗口；arm 期间 `s_running` 为假，
>   错误中断被忽略，所以这段窗口不会吞掉新请求。
>
> 错误码为 HAL 的 `ErrorCode`：`0x1`=OVR、`0x2`=FSM/同步错误、`0x4`=pack
> size、`0x40`=DMA 错误。

带超时的 `bt656_get(frame, timeout_ms > 0)` 在等待期间一直没有帧时返回
`-RT_ETIMEOUT`，并按信号状态分别处理：

- 解码器报“无信号”：只打印限频日志 `no frame in N ms, no signal, waiting for
  source`（约每秒最多一次），不复位 DCMI，等信号恢复；
- 有信号却收不到帧：打印 `no frame in N ms, restart capture`，随后复位 DCMI
  模块并重新起流（循环 DMA 只重装一次 2 帧/2 场 DMA）。

### 热插拔与掉信号后的重新对齐

热插拔不一定伴随 DCMI 错误，也不一定出现“收不到帧”：DCMI 往往继续出帧，只是固定
HT/TC 边界落到了恢复后码流的任意偏移上，画面从此固定错位。此时错误路径（需要错误
标志）和无帧超时路径（需要真的没有帧）都不会被触发，所以 `bt656_get()` 每次轮询会
以 250 ms 的节奏读一次解码器锁定状态（`bt656_decoder_ops::signal_locked`，未实现则
跳过轮询）：

- 读到“未锁定”只记录状态，**不复位 DCMI**（避免拔线期间每秒重建）；两个边沿都要求
  **连续两次**采样一致才算数，因为解码器在状态读失败时也会报“未锁定”，单次 I2C
  抖动不能当成热插拔。代价是**短于约 250~500 ms 的瞬断可能落在两次采样之间而漏检**，
  这类瞬断只能靠下一次链路事件、错误或 `bt656_start()` 恢复；
- 由“未锁定”恢复为“锁定”时置 `s_align_pending`，随后做一次真正的重同步：线程负责
  `stop + 重新起流`，相位的纠正由 `HAL_DCMI_FrameEventCallback()` 在垂直消隐里
  Stop/Start DMA 完成（与正常 arm 相同），日志为 `realign capture after link recovery`；
- 重试有退避、没有总次数上限：1 s → 2 s → 4 s → 8 s，之后固定 8 s 一次，直到某次
  arm 真正拿到 FRAME 事件（此时 `s_align_pending` 被清除、计数归零）。每次链路事件
  只在第一次尝试时打印一条日志；
- 链路 0→1 变化、错误触发的重同步成功、`bt656_start()` 都会把重试计数复位；错误请求
  走的是自己的重启路径，它成功清掉 `s_align_pending` 后才会顺带复位计数；
- 重同步只在**阻塞调用**（`timeout_ms > 0`）里由链路检测触发；`timeout_ms <= 0` 的取帧
  不做链路恢复（但 DCMI 错误路径仍可能在非阻塞调用里重启）；
- 该机制只用于**循环 DMA（RING，AHD/CVBS NTSC）**。PER_FRAME（CVBS PAL）没有固定
  字节相位，不参与自动重对齐，掉信号由无帧超时路径处理；
- 解码器未实现 `signal_locked` 时无法感知链路变化（也没有 0→1 事件来提前复位计数），
  但 arm 没拿到 FRAME 事件（`no DCMI frame event, capture phase may be misaligned`）
  仍会记入 `s_align_pending`，并按上面的退避一直重试，直到某次 arm 真正对齐。

另外，“有信号但收不到帧”的超时恢复也限到最多每秒一次：短 timeout 下不再每次调用都
复位 DCMI，也不会把同一次 `bt656_get()` 里刚完成的重新 arm 再打断一次。

代价是每次掉信号/热插拔多一次重同步：丢弃一个边界（约一帧）；阻塞取帧的调用可能
因此延长最多约一个 arm 周期（约 100 ms）。

### 同步码

BT.656 的 SAV/EAV 码字由协议规定，内置在 `bt656.c`：

| | FSC / LSC / LEC / FEC | 掩码 |
|---|---|---|
| 隔行（CVBS） | `AB / 80 / 9D / B6` | `FF / FF / D4 / FF` |
| 逐行（AHD） | `EC / C7 / DA / F1` | `FF / FF / D4 / FF` |

芯片适配层不提供同步码；只有遇到输出码组不标准的解码器时才需要扩展
`bt656_decoder_ops`。

## 传输模式切换（BT656_XFER_RING / BT656_XFER_PER_FRAME）

驱动在 `bt656_init()` 里只依据两个地方决定采集模型：格式表的 `.xfer`，以及
`ark7128_cfg.h` 的缓冲池（`SLOTS` / `STRIDE`）。两者相互独立，没有编译期
一致性检查，切换时必须一起确认。

| 格式 | `.xfer` | 缓冲池 | 说明 |
|---|---|---|---|
| CVBS NTSC（当前） | `BT656_XFER_RING` | 2 × 345,600 B | 循环 DMA，HT/TC 各一场 |
| CVBS PAL（当前） | `BT656_XFER_PER_FRAME` | 3 × 414,720 B | 每场一次 DMA，TC 重装 |
| AHD 720P（当前） | `BT656_XFER_RING` | 2 × 1,843,200 B | 循环 DMA，HT/TC 各一帧 |

模型约束（见 `bt656_select_capture()`）：

- RING：`buffer_count >= 2` 且 `buffer_stride` **精确等于** `frame_bytes`；
  驱动内部固定只用 2 个槽（一次循环 DMA 只有 HT/TC 两个边界），池里多出的
  块不会使用。RING 还会注册 DCMI FRAME 事件用于启动对齐。
- PER_FRAME：`buffer_stride >= frame_bytes`，槽数等于 `buffer_count`
  （2~32），DMA_NORMAL，每个 TC 中断重装下一块。

### 切换示例

**CVBS NTSC 改回逐场（PER_FRAME）**：

1. 把 `ark7128_cfg.c` 里 `ark7128_fmt_ntsc.info.xfer` 改成
   `BT656_XFER_PER_FRAME`；
2. 只想保持 2 块时 `ark7128_cfg.h` 不用改：2 × 345,600 B 满足
   `stride >= frame_bytes`，`bt656_init()` 会接受；
3. 想要原来 3 块的缓冲余量，把 NTSC 分支的 `ARK7128_CFG_STREAM_SLOTS`
   改成 3。`STRIDE` 可以继续保持 `1440 * 240`（3 × 345,600 B），不必恢复
   `1440 * 288`，PER_FRAME 只要求 `>=`。

**CVBS PAL 改成循环（RING）**：

1. 把 `ark7128_fmt_pal.info.xfer` 改成 `BT656_XFER_RING`；
2. PAL 分支的 `SLOTS` 改成 2，`STRIDE` 保持 `1440 * 288`（必须等于 PAL 的
   `frame_bytes`），否则 `bt656_init()` 返回 `-RT_EINVAL`。

**AHD 改成逐场（PER_FRAME）**：只改 `.xfer` 也能启动
（2 × 1,843,200 B 满足 `>=`），但会退化成 2 块 PER_FRAME，且每帧都要在
中断里重装一次 1.84 MB 的 DMA，一般不建议。

> 只改 `.xfer` 不改池，只有在目标模型恰好接受现有池时才合法。改完记得同步
> 格式表/池旁边的注释和本文档，重新编译并上板确认；Kconfig 不需要改。

## 内存

| 缓冲 | CVBS NTSC | CVBS PAL | AHD 720P | 位置 |
|---|---|---|---|---|
| `ark7128_stream_buf` | 2 × 345,600 B | 3 × 414,720 B | 2 × 1,843,200 B | PSRAM1 |
| 显示画布（例程） | 1,228,800 B | 同左 | 同左 | PSRAM2（`frambuf`） |

`ARK7128_CFG_STREAM_IN_PSRAM2` 当前对 AHD 也为 `0`，AHD 流缓冲使用
`L2_NON_RET_BSS_SECT(ark7128_stream, ...)` 落在 PSRAM1；这样 PSRAM2 留给
LCD 显示缓冲（原生 `show_fb` 和 LVGL 整屏 framebuffer）。PSRAM1 用约 3.7 MB，
PSRAM2 用约 2.4 MB。

## 新增一颗 BT.656 解码芯片

1. 新建 `<chip>.c`，实现 `struct bt656_decoder_ops`（`init/deinit/configure/`
   `wait_ready/set_source/detect/signal_locked/format`，以及缓冲池地址/块数/stride）；
2. 在 `INIT_BOARD_EXPORT` 阶段调用 `bt656_register_decoder(&ops)`；
3. 应用无需修改。

同一时刻只支持一颗芯片（`bt656_register_decoder()` 重复注册返回 `-RT_EBUSY`）。

## 修改指引

| 想改什么 | 改哪里 |
|---|---|
| 换输入格式 | `ark7128_cfg.c` 的 `ark7128_fmt_*`（含 `.xfer`）+ `ark7128_cfg.h` 的池规格 + `Kconfig` |
| 换解码器寄存器 | `ark7128_tbl_*`（主表）/ `ark7128_extra_*`（附加） |
| 换输入通道 | Kconfig 的 `ARK7128_INPUT_SEL`（默认 1 = VIN2） |
| 换 DCMI 引脚 | 板级 `customer/boards/sf32lb57-dpi-hdk_base/bsp_pinmux.c` |
| 换 I2C 引脚 | 板级 `customer/boards/sf32lb57-dpi-hdk_base/bsp_pinmux.c` |
| 换 I2C 总线 | Kconfig 的 `ARK7128_I2C_BUS_NAME` |
| 调 ITU 输出相位 | `ark7128_cfg.c` 的 `0x08/0xF5` 附加寄存器 |
| 调显示位置/尺寸 | 例程的 `bt656_show.c` |
| 换缓冲块数/位置 | `ark7128_cfg.h` 的 `ARK7128_CFG_STREAM_SLOTS` / `ARK7128_CFG_STREAM_STRIDE` / `ARK7128_CFG_STREAM_IN_PSRAM2`；循环 DMA 格式的 `STRIDE` 必须等于 `frame_bytes` |

## 注意

- `bt656_init()` 是幂等的，重复调用直接返回 `RT_EOK`；运行期间不要调用
  `bt656_deinit()`，它会停流并复位缓冲池。每次 stop→start 都会重新做解码器锁相。
- `frame->seq` 单调递增，跨 `start`/`stop` 也不回绕到 0；旧会话借出的帧靠
  “槽的 seq 不再匹配”失效。`bt656_stats()` 的三个计数在每次 `bt656_start()` 时
  清零；超时恢复（`bt656_capture_restart()`）保留累计值。
- 采集等待必须是阻塞式的（`rt_sem_take` / `rt_thread_mdelay`），忙等会饿死显示线程。
- CVBS NTSC 与 AHD 一样走循环 DMA：2 × 345,600 B，HT/TC 各对应一个 240 行的场，
  两槽交替发布。它没有 PAL 的第三块周转缓冲，从 `get` 到 `release` 期间被读的槽
  可能被下一个边界覆盖，上层需在一个场周期内完成读取/EPIC 提交；上板验证时重点
  看固定上下偏移、场序和 `dropped` 计数。
- **连续采集若出现固定横向/纵向偏移**：先核对 `ESCR`/`ESUR` 的码值与掩码（帧定界错
  就是固定偏移），不要用 `CWSTRT.VST`/`HOFFCNT` 补偿。
- 驱动不再包含 bring-up 调试接口。
