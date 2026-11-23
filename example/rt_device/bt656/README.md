# BT.656 例程（dpi-hdk-lb57e）

源码路径: example/rt_device/bt656

演示 `customer/peripherals/camera/bt656` 的通用 BT.656 接口（`bt656.h`）：
单帧（snapshot）、逐帧（frame）和连续流（stream）三种用法都建立在同一条
连续采集路径上，画面显示到 1024×600 DPI 屏。

## 用法

下面的小节只列必要步骤；SDK 配置、构建与烧录的完整步骤见
[SiFli-SDK 快速入门](https://docs.sifli.com/projects/sdk/latest/sf32lb52x/quickstart/index.html)。

### 编译与运行

在已加载 SDK 环境的 shell 里执行：

```bash
cd example/rt_device/bt656/project
scons --board=dpi-hdk_lb57eybbn6_n16_qspi -j8
```

烧写到板子后，串口为 `uart1`、波特率 1000000（`CONFIG_CONSOLE_UART1=y`、
`CONFIG_RT_SERIAL_DEFAULT_BAUDRATE=1000000`）。

## 支持的开发板

- `dpi-hdk_lb57eybbn6_n16_qspi`（板卡代号 dpi-hdk-lb57e，SF32LB57x HCPU）

### 硬件需求

- `camera init` 打印 `ready: AHD 720P25/30` 或 `CVBS NTSC/PAL`，并带 `signal locked`；
- `camera stream` 后画面铺满显示区，AHD 为 1024×576 居中等比留边；
- 串口每 2 秒打印 `[camera] xx.x fps, yy ms/frame, fail=0, cpu z.z%`；
- `camera_lvgl start` 后画面作为 LVGL 图片显示，左上角出现 `FPS xx.x` 标签。

## 2. 两种预览模式

| | `camera frame` / `camera stream` | `camera_lvgl start` |
|---|---|---|
| 显示方式 | 原生 EPIC 合成到 `show_fb` 画布 | LVGL 图片控件，EPIC 合成到 LVGL 画布 |
| 依赖 | 只需要 EPIC，不需要 LVGL | 需要 LVGL v8 |
| 额外 UI | 无 | 可以叠加 label、图片等控件 |
| 建议用途 | 最低开销的实时预览、取流调试 | 需要 UI 叠加、界面集成的场景 |

默认显示策略：AHD 1280×720 → 1024×576 等比留边（native 为白边，LVGL 为黑边，
LVGL 图片控件为 1020×574）；CVBS 720×240 1:1 居中。把
`bt656_show.c` 的 `SHOW_SCALE_TO_FIT` 设为 `0` 可改为 1:1 居中裁剪。

两种模式互斥：它们都占用 LCDC 和两块全屏画布，不能同时运行。启动
`camera_lvgl` 前先 `camera stop`；`camera_lvgl` 运行时执行 `camera snapshot`
会直接返回 busy。

## 3. 数据流

### 3.1 采集侧

```text
BT.656 ── DCMI ── 帧缓冲（YUV422/UYVY）
                              │
                              └─ bt656_get() 借一帧
                                   │
                                   └─ bt656_release() 归还
```

- CVBS NTSC：每场 720×240，驱动用“一块连续内存装两场 + 循环 DMA”，HT/TC 各表示
  一场完成；
- CVBS PAL：每场 720×288，驱动用 3 块缓冲轮转；
- AHD：每帧 1280×720，驱动用“一块连续内存装两帧 + 循环 DMA”，HT/TC 各表示
  一帧完成；
- 显示慢时驱动直接丢弃新帧（计入 `dropped`），内存不会堆积，因此预览只需要
  一个采集/显示线程；
- 采集始终保留完整 1280×720（或 720×240），裁剪和缩放都在显示侧完成。

### 3.2 显示总体思路：AB 画布 + EPIC 完成标志

这是当前例程稳定回显的核心：

```text
                 ┌─────────────── 面板持续扫描 ───────────────┐
                 │                                             │
              front canvas                                  back canvas
                 ▲                                             │
                 │                                             ▼
              LCDC/PTC 扫描                              EPIC 3×2 分块写入
                 ▲                                             │
                 │                                             ▼
                 └──── set_window + draw_rect ◄── 完成标志 ◄── epic_cplt_callback
                                                     最后一块
```

- **A/B 两块全屏 RGB565 画布**：一块被 LCDC 扫描（front），另一块由 EPIC
  合成（back）。下一帧交换角色，画布之间不拷贝；
- **完成标志来自 EPIC 最后一块**：`epic_cplt_callback()` 在最后一块完成时执行
  `gpu_unlock()` 和 `drv_gpu_release()`，把 `epic_sema` 从 0 放回 1，然后调用
  用户回调（如果有）；
- **等整图再切基址**：只有确认整帧完成，才把 LCDC 的层基址切到 back canvas；
  切过去的一定是完整的一帧；
- **不要按块计数**：中间块只负责启动下一块，不释放信号量；应用等一次
  `epic_sema` 就等价于等完整图；
- **不要用固定延时猜完成**：`epic_cplt_callback` 才是真实完成点，延时不保证
  整图已经写完。

两块画布在两种模式下的分工：

| 模式 | front（被扫描） | back（被合成） |
|---|---|---|
| `camera stream` | `show_fb` | LVGL 的 `buf1_1`（LVGL 未运行时借用） |
| `camera_lvgl` | `buf1_1` | `show_fb` |

未编译 LVGL demo 时没有第二块画布，`camera stream` 只有 `show_fb`，保持单画布
原地更新。

### 3.3 `camera stream` 的数据流

```text
bt656_get() 借一帧
  └─ show_render() → show_blit()
       └─ EPIC：YUV422 → RGB565，写入 back canvas（show_back）
            ├─ 1:1 裁剪：手动按 504×504 分块，逐块 drv_epic_blend()
            └─ 缩放：整窗一次 drv_epic_blend()，驱动内部按 505 分块
  └─ 每块完成后 show_epic_done() 释放 show_epic_sem
  └─ 整帧完成后 show_swap_target()
       └─ show_lcd_send(back canvas)：set_window + draw_rect()
            └─ LCDC 基址切到 back canvas
  └─ front/back 交换；下一帧写另一块
  └─ bt656_release() 归还帧
```

- `show_epic_blend_window()` 提交后等 `show_epic_sem`，所以 `show_render()`
  返回时整帧已经完成；
- `show_swap_target()` 只在 `show_render()` 成功后才调用；
- `show_lcd_send()` 只负责 `set_window` 和 `draw_rect`（切基址），不做像素拷贝；
  EPIC 写完后由 `show_epic_report()` invalidate 对应行，初始化时
  `show_canvas_fill()` 负责把白色画布写回 PSRAM；
- 没有第二块画布时（例如未编译 LVGL），`show_back == show_front`，
  `show_swap_target()` 是空操作，预览退回单画布原地更新。

### 3.4 `camera_lvgl` 的数据流

```text
bt656_get() 借一帧
  └─ 填 lv_img_dsc_t（浅拷贝，指向 YUV 帧）
       └─ lv_img_set_src()
            └─ LVGL draw_img() → EPIC YUV→RGB565
                 └─ 写入 LVGL 的 back canvas（show_fb）
  └─ lv_refr：draw_buf_flush()
       └─ draw_ctx->wait_for_finish()
            └─ my_gpu_wait() → drv_gpu_check_done()
                 └─ 等 epic_sema（最后一块完成）
  └─ cam_lcd_flush()
       └─ cam_lcd_send()：clean + set_window + draw_rect(back canvas)
  └─ lv_disp_flush_ready()
  └─ buf_act 交换；下一帧画另一块
```

- `draw_buf_flush()` 在调用 `flush_cb` **之前**等 `epic_sema`，所以
  `cam_lcd_flush()` 拿到的 `color_p` 一定是完整帧；
- `cam_lcd_flush()` 切基址，`lv_disp_flush_ready()` 之后 LVGL 才交换
  `buf_act`、开始画下一帧；
- `direct_mode = 1` 让 LVGL 按屏幕绝对坐标画进整屏画布；`full_refresh = 0`
  时只画脏区；
- 图像每帧由 `lv_img_set_src()` 整块失效，所以 back canvas 的图像区域总是完整的；
- FPS 标签是 CPU 软件绘制，必须在 EPIC 完成后画，并在切基址前把它的 cache
  写回。当前实现每帧 clean 整屏；CPU 敏感时推荐只清 label 覆盖的区域，但不要
  漏掉 CPU 真正写过的像素。

## 4. 配置

### 4.1 支持的开发板

`dpi-hdk_lb57eybbn6_n16_qspi`（板卡代号 dpi-hdk-lb57e，SF32LB57x HCPU）。

### 4.2 硬件

- ARK7128 视频解码模块，接本板 I2C1（SCL `PA23` / SDA `PA22`）和 DCMI PINMAP0；
- 模拟视频源：CVBS（NTSC/PAL）或 AHD 720P（25/30 fps），接模块 VIN2；
- 1024×600 DPI 屏（本板自带）。

### 软件需求

- 已加载 SDK 环境（`export.ps1` / `export.sh`），`scons` 与 `sdk.py` 可执行；
- 可选：LVGL v8（`CONFIG_PKG_USING_LITTLEVGL2RTT=y`）及其应用配置，
  只有 `camera_lvgl` 预览需要，见“LVGL 集成示例”。

### 配置项目

| 项 | 位置 |
|---|---|
| 视频输入格式（NTSC / PAL / AHD 25 / AHD 30） | `menuconfig` → `Board Peripherals` → `Camera` → `BT.656 Camera` → `Decoder chip` → `ARK7128` → `Video input format` |
| LVGL 预览（可选） | 顶层选项 `BT.656 + LVGL preview demo`（依赖 `CONFIG_PKG_USING_LITTLEVGL2RTT=y`） |
| LCD 型号 / 背光 | `project/proj.conf` |
| I2C / DCMI 引脚 | 板级 `bsp_pinmux.c` 配置（`BSP_USING_BT656` 块） |

```bash
cd example/rt_device/bt656/project
sdk.py menuconfig --board=dpi-hdk_lb57eybbn6_n16_qspi
```

## 示例输出

`main()` 打印横幅和用法，采集不会自动开始（下面只摘录这两部分，前面还有
其它组件的启动日志）：

```
===== BT.656 camera demo (dpi-hdk-lb57e) =====
usage:
  camera snapshot [loops] [timeout_ms]  capture & show N frames (default 1, 1000 ms)
  camera frame [interval_ms]            continuous frame mode (default 0 ms)
  camera stream [interval_ms]           continuous stream mode (default 0 ms)
  camera init                           initialize decoder
  camera stop                           stop continuous display
  camera cpu                            print CPU usage (last ~2 s window)
  camera info                           print camera status
msh >
```

`camera init` 之后确认解码器（`camera info` 会打印读到的芯片 ID）。下面只摘录
`[camera]` 开头的行。驱动自身还会打印 `[I/bt656]`、`[I/ark7128.*]` 这类
`LOG_I/LOG_W` 日志：默认配置 `RT_DEBUG=y`（`rtos/rtthread/src/Kconfig`）时
它们经 rtdbg 直接输出；若在 menuconfig 关闭 `RT_DEBUG`，这些行会被编译掉，
只剩 `[camera]` 的 `rt_kprintf` 输出。打开 `CONFIG_RT_USING_ULOG=y` 后改由
ulog 输出。

> 下面的输出以 CVBS 配置为例；选用 AHD 时会打印 `AHD 720P25/30` 和
> `progressive`。

```
msh /> camera init
[camera] ready: CVBS NTSC, signal locked
```

### 命令与交互

相机功能由一条 `camera` 命令提供，LVGL 预览另有 `camera_lvgl`：

| 命令 | 说明 |
|---|---|
| `camera snapshot [loops] [timeout_ms]` | 起流取 N 帧再停流，默认 1 帧 / 1000 ms |
| `camera frame [interval_ms]` | 连续预览（与 stream 同一条采集路径） |
| `camera stream [interval_ms]` | 连续预览（与 frame 同一条采集路径） |
| `camera init` | 初始化采集层，打印格式与锁定状态 |
| `camera stop` | 停止连续显示 |
| `camera cpu` | 打印 CPU 占用率（最近约 2 s 窗口） |
| `camera info` | 打印格式、锁定状态、预览状态、CPU 信息 |
| `camera help` | 打印用法（不带子命令时同样打印） |
| `camera_lvgl start` / `stop` | LVGL 图像控件预览（需在 menuconfig 里打开 `BT.656 + LVGL preview demo`） |

`interval_ms` 是两帧之间的最小间隔，`0`（默认）表示全速。`frame` 与 `stream`
目前完全等价：都走同一条连续采集路径，只有 `camera info` 打印的模式名不同。

示例：

```
msh /> camera snapshot             # 采一帧
msh /> camera snapshot 10          # 起流取 10 帧
msh /> camera frame                # 连续预览，约 27~30 fps
msh /> camera stream 100           # 连续预览，每帧至少间隔 100 ms
msh /> camera info
[camera] format : CVBS NTSC (720x240, stride 1440, interlaced field)
[camera] signal : locked (chip id 0x7128)
[camera] stats  : captured=120, dropped=0, errors=0
[camera] preview: running, mode=frame, captured=120, failed=0
[camera] cpu    : 45.2% (last ~2 s window)
msh /> camera stop
```

运行中每 2 秒打印一行统计（fps 为预览启动以来的累计平均值）：

```
[camera] 29.1 fps, 34 ms/frame, fail=0, cpu 45.2%
```

## 示例解析（可选）

### 上电行为

1. `bt656_init()`：调用 ARK7128 芯片适配层的 `init()`（配置 I2C1、
   读 ID、下发当前格式寄存器表），再初始化 DMA、链接 DCMI 句柄并打开
   DCMI 中断（`HAL_DCMI_Init()` 在 `bt656_start()` 里执行）；
2. 显示不会自动开始，需要执行 `camera stream` / `camera frame` /
   `camera snapshot`（内部调用 `bt656_start()`，一次完成重锁相、DCMI 初始化
   和开流）。

> 驱动在 2026-11 做了两层拆分：应用只包含 `bt656.h`，使用
> `bt656_start/get/release/stop`；具体解码芯片通过 `bt656_decoder_ops`
> 注册，换芯片不需要改应用。前后对照见
> [`customer/peripherals/camera/bt656/docs/接口改造说明.md`](../../../customer/peripherals/camera/bt656/docs/接口改造说明.md)。

### 三种命令的实际行为

| | snapshot | frame | stream |
|---|---|---|---|
| 触发 | `camera snapshot` | `camera frame` | `camera stream` |
| DCMI | `bt656_start()` 一次 | 同左 | 同左 |
| 完成判据 | CVBS: GPDMA 传输完成；AHD: 循环 DMA 的 HT/TC | 同左 | 同左 |
| 结束 | 取够帧数后 `bt656_stop()` | `camera stop` | `camera stop` |
| 适用 | 抓图/调试 | 连续预览 | 连续预览 |

三种命令都走同一条采集路径：`bt656_get()` 借一帧 → 渲染 →
`bt656_release()` 归还。缓冲由驱动固定分配，显示慢时直接丢弃新帧（计入
`dropped`），内存不会堆积，因此预览只需要一个线程。

> AHD 现在用"一块连续内存装两帧 + 循环 DMA"，HT/TC 各表示一帧完成，DMA 不再
> 逐帧停/重装，画面上下滚动应消失；`camera snapshot` 也复用这条循环流
> （启动后丢弃第一个边界），不再依赖"某一次 DMA 正好搬满一帧"。

> 连续采集若出现**固定**的横向/纵向偏移，先按 [docs/bt656_ahd.md](docs/bt656_ahd.md)
> 第 4.1.1 节核对 `ESCR`/`ESUR` 的码值与掩码（帧定界错了就是固定偏移）；**不要**用
> `CWSTRT.VST`/`HOFFCNT` 或显示侧补偏移把它写死。

### 显示链路

```
DCMI 采集（YUV422/UYVY，始终是完整 1280×720 / stride 2560）
  └─ 预览线程：bt656_get() 借一帧
       └─ EPIC 硬件 YUV→RGB565（src total_width=1280）
            └─ show_fb（1024×600；AHD 默认缩放为 1024×576 居中，源小于屏时四周留白）
                 └─ 面板由 LCDC/PTC 连续自扫描 show_fb
       └─ bt656_release() 归还
```

- **只走 EPIC 硬件**（`drv_epic_blend`）：CPU YUV→RGB565 转换和 dirty/flush
  回写路径已删除；EPIC 起不来或超时时本帧计为失败、保留上一帧并限频打印错误，
  不会回退 CPU；
- **默认缩放适配屏幕**：`bt656_show.c` 顶部的 `SHOW_SCALE_TO_FIT` 宏控制显示策略，
  默认 `1`：源比屏幕大时用 EPIC 的 video layer 把整帧等比缩小到屏幕内
  （AHD 1280×720 → 1024×576，上下各留 12 行白边），因此能看到完整画面；改成
  `0` 则回到 **1:1 居中裁剪**（源 `total_width=1280`、可见 `width=1024`，
  `scale_x/scale_y` 保持 NONE）。采集永远是完整 1280×720 / 1,843,200 B；
- 57x 的 EPIC 单次坐标上限是 505；1:1 裁剪路径在 `bt656_show.c` 里按 **504×504**
  手动分块（504 是偶数，保证每块的源地址是 4 字节的 YUV422 色度对齐；用 505
  会让第二块从半个色度对开始，整块红蓝互换），逐块调用 `drv_epic_blend()`；
  缩放路径只调用一次 `drv_epic_blend()`，由驱动自己按 505 分条，HAL 再把每条
  换算回对应的源窗口（变换按画布坐标计算，源 x 起点再对齐到偶数），因此各条
  的缩放相位一致；是否真的 1 px 无缝需上板确认；
- 打包 YUV 的输入格式：DCMI 输出（`ESS_SWAP` 之后）逐行与隔行都是 **UYVY**，
  显示侧两种格式都按 `EPIC_INPUT_YUV422_PACKED_UYVY` 直接读，不做字节偏移；
- 这块屏是 RAMLESS DPI + line-buffer bypass：`draw_rect` 只能整屏，且 PTC
  状态机会一直扫描第一次下发的缓冲。因此只在首次把扫描起点指到 `show_fb`，
  之后每帧只更新画布；
- 必须先 `RTGRAPHIC_CTRL_SET_BUF_FORMAT(RGB565)`，否则图层格式断言。

### LVGL 集成示例（可选）

`src/bt656_lvgl.c` 把摄像头画面作为一张图片嵌入 LVGL 界面：

```c
/* lv_timer 回调，在 LVGL 线程里执行 */
if (bt656_get(&f, 0) == RT_EOK) {           /* 非阻塞 */
    dsc.header.cf = LV_IMG_CF_YUV422_PACKED_UYVY;
    dsc.data      = f.data;
    dsc.data_size = (uint32_t)f.stride * f.height;
    lv_img_set_src(cam_img, &dsc);
    if (prev_held_valid) {                   /* 归还上一帧 */
        bt656_release(&prev_held);
    }
    prev_held = f;
    prev_held_valid = RT_TRUE;
}
```

LVGL v8 的 YUV422 图片格式由 SDK 的 LVGL GPU 驱动交给 EPIC 合成，
不需要 CPU 转换，也不需要 `show_fb`。CVBS 单场和 AHD 整帧都支持；两者在内存里
都是 UYVY，直接交给 `LV_IMG_CF_YUV422_PACKED_UYVY`。源比屏幕大时
（AHD 1280×720 → 1024×600）用 LVGL 的 `lv_img_set_zoom()` 等比缩小，缩放同样
由 EPIC 硬件完成；源比屏幕小时 1:1 居中显示。（示例依赖 LVGL v8 的
`lv_img_dsc_t` / `lv_timer_create` API，v9 不适用。）

- 每帧要先调用 `lv_img_cache_invalidate_src(&dsc)`：缓冲地址不变、内容变了，
  不失效会被 LVGL 的图片缓存命中，显示不更新；
- 不能在 `lv_img_set_src()` 之后立即 `bt656_release()`：EPIC 是异步 DMA，
  要等下一帧更新时才归还上一帧。

启用步骤（`project/proj.conf` 已包含下面这组配置）：

```conf
CONFIG_PKG_USING_LITTLEVGL2RTT=y
CONFIG_LVGL_V8=y
CONFIG_RT_USING_MEMHEAP=y
# CONFIG_LV_USING_EXT_RESOURCE_MANAGER is not set
# SDK 的 LVSF 默认主题会引用这些字号（1024x600 时）
CONFIG_LV_FONT_MONTSERRAT_16=y
CONFIG_LV_FONT_MONTSERRAT_20=y
CONFIG_LV_FONT_MONTSERRAT_24=y
CONFIG_LV_FONT_MONTSERRAT_28=y
CONFIG_LV_FONT_MONTSERRAT_36=y
CONFIG_LV_FONT_DEFAULT_MONTSERRAT_16=y
# 单块整屏 PSRAM framebuffer + 32 行渲染缓冲（HCPU 只有 512 KB SRAM）
CONFIG_LCD_FB_USING_ONE_UNCOMPRESSED=y
CONFIG_LV_FB_LINE_NUM=32
CONFIG_BT656_DEMO_USING_LVGL=y
```

> 实测：只加 `CONFIG_PKG_USING_LITTLEVGL2RTT=y` 时 SDK 的 LVGL middleware
> 会先因 `RT_USING_MEMHEAP` 未开、`lang_pack.h` 缺失而失败；补齐后再因
> `lv_font_montserrat_*` 未声明失败。上面的组合覆盖了这三类问题。
> 不设置 `CONFIG_LVGL_V8=y` 时 Kconfig 的默认版本可能不是 v8，示例会因
> `LVGL_VERSION_MAJOR != 8` 在编译期报错。

```bash
msh /> camera_lvgl start    # 居中显示；AHD 等比缩小到屏内
msh /> camera_lvgl stop
```

限制：

- 只支持 packed YUV422 且 `stride == 2 * width` 的帧（CVBS 与当前 AHD
  配置都满足）；`lv_img_dsc_t` 没有 stride 字段，行距不等于 `2*width`
  的格式需要驱动侧重排；
- 本示例自己创建 LVGL 宿主线程，工程里已有 LVGL 线程时请把 timer 那段搬过去；
- 不要与 `camera stream` 同时运行（两者独占 `lcd` 设备）。

### CPU 占用率测量

参照 `example/system/cpu_usage_profiler` 接入 SDK 自带的 CPU Usage Profiler，
`project/proj.conf` 已默认打开：

```conf
CONFIG_USING_CPU_USAGE_PROFILER=y
CONFIG_CPU_USAGE_METRICS_ENABLED=y
CONFIG_CPU_USAGE_METRICS_PRINT_DIRECTLY=y
CONFIG_CPU_USAGE_METRICS_PRINT_PERIOD=10
```

- `camera cpu`：打印最近约 2 s 的 CPU 占用率；
- `camera info`：末尾附带 CPU 占用率；
- `camera frame` / `camera stream` 的运行统计行会附带 `cpu xx.x%`；
- 启用 ULOG 后，系统每 10 s 打印一次各线程负载（`CPU Usage Metrics`）。
  **注意**：该表格和 SDK 的 `cpu` 命令通过 `LOG_I` 输出，需要
  `CONFIG_RT_USING_ULOG=y`；当前 `proj.conf` 没有启用 ULOG，因此这两项
  在本工程里没有输出，而 `camera cpu` / `camera info` / 统计行使用
  `rt_kprintf`，不受影响。启用 ULOG 后的示例（数值仅示例）：

```
============================
CPU Usage:   36.20/  50.01 (  72.39%)
========================================================
thread      run_time(s)    load(%)
--------------------------------------------------------
[ark_prev]:   24.10   48.19%
[tidle   ]:   13.81   27.61%
[tshell  ]:    0.05    0.10%
```

- SDK 还提供 shell 命令：`cpu`（立即打印统计）、`cpu_prof_reset`（清零）、
  `cpu_prof_deinit` / `cpu_prof_init`（关/开采集钩子）；其中 `cpu` 的输出依赖
  ULOG（原因同上）；
- Metrics 依赖 `thread->user_data` 记录线程运行时间，因此要求
  `RT_USING_PTHREADS` 关闭（当前工程满足）；
- `cpu_get_usage()` 返回最近一个约 2 s 统计区间的占用率，不是瞬时采样；
- 不想测量时把上面 4 行配置去掉再重编译即可，代码会自动走
  "未启用 profiler" 的打印分支。

### 内存（PSRAM）

| 用途 | CVBS | AHD | 位置 |
|---|---|---|---|
| 流缓冲 | NTSC 2 × 345,600 B / PAL 3 × 414,720 B | 2 × 1,843,200 B | PSRAM1 |
| `show_fb` | 1,228,800 B | 同左 | PSRAM2（`frambuf`） |
| LVGL `buf1_1` | 1,228,800 B | 同左 | PSRAM2（`frambuf`） |

CVBS 的流缓冲每块按最大的 CVBS 格式（PAL 1440×288）预留：NTSC 一场只有
345,600 B 有效数据，缓冲仍是 414,720 B。CVBS 的流缓冲加画布共约 2.4 MB，
都在 PSRAM1。AHD 的流缓冲使用 `frambuf` 段，放到 PSRAM2（链接脚本的
`l2_non_ret_bss_frambuf*` 规则；本板需确认第二片 PSRAM 可用）。

## 异常诊断

> 下面两条 `[W/bt656]` 是驱动的 `LOG_W`：默认 `RT_DEBUG=y` 时可见，关闭
> `RT_DEBUG` 后会被编译掉。不依赖日志时，用 `camera info` 的 `signal` 与
> `stats`（`errors` 是否增长）以及预览线程的 `[camera] N captures failed
> (ret=...)` 判断：`ret=-2`（`-RT_ETIMEOUT`）表示一直取不到帧，
> `ret=-8`（`-RT_EIO`）表示采集已停止。

- `camera info` 打印 `format not configured`：还没有成功执行 `bt656_init()`
  （先执行 `camera init`；它失败时会打印 `decoder init failed`）；`chip id 0x0000`
  表示 I2C 读不到芯片，检查模块供电与 I2C1（`PA22`/`PA23`）接线。
- `signal` 为 `no lock`：确认模拟源接在 VIN2、制式与 `Video input format` 一致。
- 连续取帧超时时，驱动按信号状态分别处理：
  - 有信号但收不到帧：打印 `[W/bt656] no frame in N ms, restart capture`
    （AHD/CVBS 相同），随后复位 DCMI 重新起流；
  - 无信号：打印 `[W/bt656] no frame in N ms, no signal, waiting for source`
    （约每秒最多一次），不复位 DCMI，等信号恢复。

- `camera stream` 和 `camera_lvgl` 共用两块画布，必须互斥运行；
- AHD 和 CVBS NTSC 只有 2 块流缓冲，显示慢时驱动会覆盖/丢帧，这是设计上接受的代价；
- EPIC 单次输出上限 505；1:1 路径用 504 分块，缩放路径由驱动按 505 分块，
  缩放接缝是否像素级无缝需上板确认；
- 切基址在 flush 内完成，不在 VBI；极端情况下可能出现切基址黑边，需要
  VBI/行中断才能彻底消除；
- LVGL 路径只支持 packed YUV422 且 `stride == 2 * width` 的帧
  （CVBS 和当前 AHD 配置都满足）；`lv_img_dsc_t` 没有 stride 字段；
- PCLK 信号完整性不足会导致偶发丢码（颜色错乱、漏码），属于硬件问题。

### AHD 720P 适配说明

AHD 720P（1280×720）比屏幕（1024×600）大，显示侧默认按 **等比缩放** 到
1024×576 居中显示（上下各 12 行白边），完整画面可见；把 `bt656_show.c` 里的
`SHOW_SCALE_TO_FIT` 改成 `0` 则回到 **1:1 居中裁剪** 到 1024×600、不缩放。
采集侧用一块连续内存装两帧 + 循环 DMA：HT/TC 各表示一帧完成，DMA 在
帧之间不停，帧边界由固定字节位置决定，因此不会再出现“每帧重新对齐”导致的
上下滚动。显示侧缩放走 EPIC 的 video layer（`scale_x/scale_y`），裁剪走
EPIC 的源窗口（`total_width=1280`、可见 `1024×600`），两者都不再有 CPU 颜色转换。

AHD 通过 menuconfig 的 `Video input format` 选择：25 fps 源选
`AHD 720P 25fps`，30 fps 源选 `AHD 720P 30fps`，保存后重新编译。

首次上板建议按下面顺序确认：

1. `camera init`，确认 `signal` 为 `locked`，格式打印为 `AHD 720P30/25`；
2. `camera snapshot`，确认能返回一帧且画面内容正确（不是纯色/斜纹）；
3. `camera stream`，观察 `[camera] ... fps` 与 `dropped`；AHD 只有 2 块缓冲，
   显示慢时会丢帧/覆盖，这是设计上接受的代价；
4. 反复 `camera stop` / `camera stream`，确认画面**没有固定滚屏或偏移**（这一项
   直接反映 ESCR/ESUR 的帧定界是否正确，见 [docs/bt656_ahd.md](docs/bt656_ahd.md)）。

若反复出现 `no frame in 500 ms, restart capture`，先确认信号与制式：`camera info`
的 `signal` 为 `locked` 说明解码器已锁；锁上仍取不到帧，检查 DCMI 模式与
`frame_bytes` 是否与格式表一致。

驱动会限频（最多每秒一次）打印 DCMI 错误码：`dcmi error 0x1 ...` 为 OVR、
`0x2` 为 FSM/同步错误、`0x4` 为 pack size、`0x40` 为 DMA 错误。若还是
`waiting for a valid frame`（尚未锁上，不复位），检查信号/PCLK；若是
`re-sync capture`（已有帧在流，驱动复位 DCMI 并丢弃重同步后的第一个边界），
频繁出现说明链路不稳，优先查 PCLK 与信号完整性。

### 已知限制

- AHD 缓冲使用 PSRAM2；本板需确认第二片 PSRAM 可用（链接脚本已按 4 MB 分区预留）；
- 默认缩放显示的采样/带宽代价：每帧要读完整 1280×720（约 1.8 MB）再缩小写出，
  PSRAM 带宽占用比 1:1 裁剪略高；把 `SHOW_SCALE_TO_FIT` 设为 `0` 可省下这部分；
- 面板自扫描与 CPU 写缓冲之间没有双缓冲翻转，快速运动画面可能撕裂；
- PCLK 信号完整性不足时会出现偶发丢码（颜色错乱、漏码），属于硬件问题。

## 参考文档

- 驱动与板级连接说明：[`customer/peripherals/camera/bt656/README.md`](../../../customer/peripherals/camera/bt656/README.md)
- 接口演进与缓冲所有权：[`customer/peripherals/camera/bt656/docs/接口改造说明.md`](../../../customer/peripherals/camera/bt656/docs/接口改造说明.md)
- CPU 占用率：[`example/system/cpu_usage_profiler`](../system/cpu_usage_profiler/README.md)
