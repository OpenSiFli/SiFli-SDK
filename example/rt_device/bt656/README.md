# BT.656 例程（dpi-hdk-lb57e）

源码路径：`example/rt_device/bt656`

本示例演示 `customer/peripherals/camera/bt656` 的通用 BT.656 接口：从 ARK7128
解码模块取 CVBS / AHD 720P 的 YUV422 帧，经 EPIC 硬件转成 RGB565，显示到
1024×600 DPI 屏。提供两种预览方式：

- `camera stream`：原生预览，不依赖 LVGL；
- `camera_lvgl start`：把摄像头画面作为 LVGL 图片控件显示，可叠加 UI。

## 1. 快速开始

### 1.1 编译

在已加载 SDK 环境的 shell 里执行：

```bash
cd example/rt_device/bt656/project
scons --board=dpi-hdk_lb57eybbn6_n16_qspi -j8
```

### 1.2 烧录与串口

把 `project/build_dpi-hdk_lb57eybbn6_n16_qspi_hcpu/` 下的产物烧到板子。
串口为 `uart1`，波特率 `1000000`。

### 1.3 最短验证

```text
msh /> camera stream
...
msh /> camera stop
msh /> camera_lvgl start
...
msh /> camera_lvgl stop
```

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

### 4.3 软件

- 已加载 SDK 环境（`export.ps1` / `export.sh`）；
- `camera_lvgl` 需要 LVGL v8：`CONFIG_PKG_USING_LITTLEVGL2RTT=y`、
  `CONFIG_LVGL_V8=y`、`CONFIG_RT_USING_MEMHEAP=y` 及 Montserrat 字体；
- 工程 `project/proj.conf` 已包含上述配置。

### 4.4 menuconfig

| 项 | 位置 |
|---|---|
| 视频输入格式 | `Board Peripherals` → `Camera` → `BT.656 Camera` → `Decoder chip` → `ARK7128` → `Video input format` |
| LVGL 预览 | 顶层 `BT.656 + LVGL preview demo` |
| LCD / 背光 | `project/proj.conf` |
| I2C / DCMI 引脚 | 板级 `bsp_pinmux.c` 的 `BSP_USING_BT656` 块 |

```bash
cd example/rt_device/bt656/project
sdk.py menuconfig --board=dpi-hdk_lb57eybbn6_n16_qspi
```

## 5. 命令与输出

启动横幅：

```text
===== BT.656 camera demo (dpi-hdk-lb57e) =====
usage:
  camera snapshot [loops] [timeout_ms]  capture & show N frames (default 1, 1000 ms)
  camera stream [interval_ms]           continuous stream mode (default 0 ms)
  camera init                           initialize decoder
  camera stop                           stop continuous display
  camera cpu                            print CPU usage (last ~2 s window)
  camera info                           print camera status
```

<<<<<<< HEAD   (0cd56a fix(board/eh-lb520): use project level ptab for 1MB SiP NOR)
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

=======
>>>>>>> CHANGE (350f5c feat(example/rt_device/bt656): add LVGL preview mode for UI )
| 命令 | 说明 |
|---|---|
| `camera init` | 初始化解码器，打印格式和锁定状态 |
| `camera snapshot [loops] [timeout_ms]` | 起流取 N 帧再停流 |
| `camera stream [interval_ms]` | 连续预览 |
| `camera stop` | 停止连续预览 |
| `camera cpu` | 打印最近约 2 s 的 CPU 占用率 |
| `camera info` | 打印格式、信号、预览状态和 CPU |
| `camera_lvgl start` / `stop` | LVGL 图片控件预览（需启用 LVGL demo） |

示例：

```text
msh /> camera init
[camera] ready: CVBS NTSC, signal locked

msh /> camera info
[camera] format : CVBS NTSC (720x240, stride 1440, interlaced field)
[camera] signal : locked (chip id 0x7128)
[camera] stats  : captured=120, dropped=0, errors=0
[camera] preview: running, mode=frame, captured=120, failed=0
[camera] cpu    : 45.2% (last ~2 s window)

msh /> camera stop
[camera] stopped

msh /> camera stream
[camera] 29.9 fps, 33 ms/frame, fail=0, cpu 3.6%
```

AHD 时 `format` 为 `AHD 720P25/30 (1280x720, stride 2560, progressive)`。

## 6. 注意事项

### 6.1 推荐做法

- 先 `camera init` 确认 `signal locked`，再启动预览；
- 连续预览用 `camera stream`；需要 UI 时用 `camera_lvgl`；
- 切换模式前先停当前模式：`camera stop` 或 `camera_lvgl stop`；
- 等 EPIC 整图完成后再切 LCDC 基址；完成标志用 `epic_sema`（或用户回调），
  不要按块计数、不要用固定延时；
- 1:1 裁剪时保持 504 分块（偶数），保证 YUV422 色度对齐；
- 切基址尽量放在 VBI/行中断；当前例程在 flush 完成点切，若出现切基址黑边，
  应改用 VBI/行中断，不要用开环延时猜消隐；
- LVGL 路径每帧有整屏 clean；CPU 敏感时推荐只清 FPS label 区域，图像区域
  交给 EPIC 的 `gpu_lock`，但不要漏掉 CPU 写过的像素。

### 6.2 不要这样做

- 不要在 EPIC 还没完成时切基址，否则会切到写了一半的画布；
- 不要在中断里等 `epic_sema`；等待放在线程里；
- 不要在两块画布之间 memcpy，拷贝到正在扫描的画布等于没有双缓冲；
- 不要在 `camera_lvgl` 运行时执行 `camera snapshot` 或 `camera stream`；
- 不要把 AHD 先转成 RGB 中间图再显示，零拷贝描述符直接交给 EPIC 即可；
- 不要把 1:1 YUV 的切块从 504 改成 505，否则第二块从半个色度对开始，整块
  红蓝互换；
- 不要在扫描中的画布上直接写像素；写 back canvas，完成后切基址。

## 7. CPU 与内存

<<<<<<< HEAD   (0cd56a fix(board/eh-lb520): use project level ptab for 1MB SiP NOR)
| | snapshot | frame | stream |
|---|---|---|---|
| 触发 | `camera snapshot` | `camera frame` | `camera stream` |
| DCMI | `bt656_start()` 一次 | 同左 | 同左 |
| 完成判据 | CVBS: GPDMA 传输完成；AHD: 循环 DMA 的 HT/TC | 同左 | 同左 |
| 结束 | 取够帧数后 `bt656_stop()` | `camera stop` | `camera stop` |
| 适用 | 抓图/调试 | 连续预览 | 连续预览 |
=======
### 7.1 CPU 占用率
>>>>>>> CHANGE (350f5c feat(example/rt_device/bt656): add LVGL preview mode for UI )

<<<<<<< HEAD   (0cd56a fix(board/eh-lb520): use project level ptab for 1MB SiP NOR)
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
=======
`project/proj.conf` 默认打开：
>>>>>>> CHANGE (350f5c feat(example/rt_device/bt656): add LVGL preview mode for UI )

```conf
CONFIG_USING_CPU_USAGE_PROFILER=y
CONFIG_CPU_USAGE_METRICS_ENABLED=y
CONFIG_CPU_USAGE_METRICS_PRINT_DIRECTLY=y
```

- `camera cpu`：最近约 2 s 的 CPU 占用率；
- `camera info`：末尾附带 CPU；
- `camera frame` / `camera stream` 的统计行附带 `cpu xx.x%`。

CPU 敏感时，优先减少 LVGL 路径的整屏 cache clean；EPIC 路径的主要开销在
YUV→RGB 合成和每帧一次层切换。

### 7.2 内存

| 用途 | CVBS | AHD | 位置 |
|---|---|---|---|
| 流缓冲 | NTSC 2 × 345,600 B / PAL 3 × 414,720 B | 2 × 1,843,200 B | PSRAM1 |
| `show_fb` | 1,228,800 B | 同左 | PSRAM2（`frambuf`） |
| LVGL `buf1_1` | 1,228,800 B | 同左 | PSRAM2（`frambuf`） |

PSRAM2 只放两块全屏画布，共约 2.4 MB；不启用 `LV_FB_TWO_*`，不分配
`buf1_2`。`camera stream` 在 LVGL 未运行时借用 `buf1_1` 作为 back canvas。

## 8. 异常诊断

- `camera info` 打印 `format not configured`：还没有成功执行 `bt656_init()`，
  先 `camera init`；
- `chip id 0x0000`：I2C 读不到 ARK7128，检查模块供电和 I2C1（`PA22`/`PA23`）；
- `signal: no lock`：确认模拟源接 VIN2，制式与 `Video input format` 一致；
- 连续取帧超时：驱动会按信号状态打印 `no frame in N ms, restart capture` 或
  `no frame in N ms, no signal, waiting for source`；
- 预览线程连续 50 次失败会打印 `[camera] 50 captures failed (ret=-2), check signal`，
  线程不会退出；
- 固定横向/纵向偏移：先核对 `ESCR`/`ESUR` 的码值和掩码，不要用
  `CWSTRT.VST`/`HOFFCNT` 或显示侧偏移把它写死；
- `dcmi error 0x1/0x2/0x4/0x40`：分别对应 OVR、FSM/同步、pack size、DMA 错误，
  优先检查信号、PCLK 和 DCMI 配置。

<<<<<<< HEAD   (0cd56a fix(board/eh-lb520): use project level ptab for 1MB SiP NOR)
- `camera info` 打印 `format not configured`：还没有成功执行 `bt656_init()`
  （先执行 `camera init`；它失败时会打印 `decoder init failed`）；`chip id 0x0000`
  表示 I2C 读不到芯片，检查模块供电与 I2C1（`PA22`/`PA23`）接线。
- `signal` 为 `no lock`：确认模拟源接在 VIN2、制式与 `Video input format` 一致。
- 连续取帧超时时，驱动按信号状态分别处理：
  - 有信号但收不到帧：打印 `[W/bt656] no frame in N ms, restart capture`
    （AHD/CVBS 相同），随后复位 DCMI 重新起流；
  - 无信号：打印 `[W/bt656] no frame in N ms, no signal, waiting for source`
    （约每秒最多一次），不复位 DCMI，等信号恢复。
=======
## 9. 已知限制
>>>>>>> CHANGE (350f5c feat(example/rt_device/bt656): add LVGL preview mode for UI )

<<<<<<< PATCH SET (cb46fa feat(example/rt_device/bt656): add LVGL preview mode for UI )
<<<<<<< HEAD   (0cd56a fix(board/eh-lb520): use project level ptab for 1MB SiP NOR)
  预览线程连续 50 次失败后打印
  `[camera] 50 captures failed (ret=-2), check signal`（`-2` 即
  `-RT_ETIMEOUT`），之后每 50 次再打印一次，线程不退出。
=======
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
>>>>>>> BASE      (8d7bbc feat(example/rt_device/bt656): add AHD 720P support with sca)

### 已知限制

- AHD 缓冲使用 PSRAM2；本板需确认第二片 PSRAM 可用（链接脚本已按 4 MB 分区预留）；
- 默认缩放显示的采样/带宽代价：每帧要读完整 1280×720（约 1.8 MB）再缩小写出，
  PSRAM 带宽占用比 1:1 裁剪略高；把 `SHOW_SCALE_TO_FIT` 设为 `0` 可省下这部分；
- 面板自扫描与 CPU 写缓冲之间没有双缓冲翻转，快速运动画面可能撕裂；
- PCLK 信号完整性不足时会出现偶发丢码（颜色错乱、漏码），属于硬件问题。

## 参考文档

- 驱动与板级连接说明：[`customer/peripherals/camera/bt656/README.md`](../../../customer/peripherals/camera/bt656/README.md)
- 接口演进与缓冲所有权：[`customer/peripherals/camera/bt656/docs/接口改造说明.md`](../../../customer/peripherals/camera/bt656/docs/接口改造说明.md)
=======
- `camera stream` 和 `camera_lvgl` 共用两块画布，必须互斥运行；
- AHD 和 CVBS NTSC 只有 2 块流缓冲，显示慢时驱动会覆盖/丢帧，这是设计上接受的代价；
- EPIC 单次输出上限 505；1:1 路径用 504 分块，缩放路径由驱动按 505 分块，
  缩放接缝是否像素级无缝需上板确认；
- 切基址在 flush 内完成，不在 VBI；极端情况下可能出现切基址黑边，需要
  VBI/行中断才能彻底消除；
- LVGL 路径只支持 packed YUV422 且 `stride == 2 * width` 的帧
  （CVBS 和当前 AHD 配置都满足）；`lv_img_dsc_t` 没有 stride 字段；
- PCLK 信号完整性不足会导致偶发丢码（颜色错乱、漏码），属于硬件问题。

## 10. 参考文档

- BT.656 驱动与板级连接：[`customer/peripherals/camera/bt656/README.md`](../../../customer/peripherals/camera/bt656/README.md)
>>>>>>> CHANGE (350f5c feat(example/rt_device/bt656): add LVGL preview mode for UI )
- CPU 占用率：[`example/system/cpu_usage_profiler`](../system/cpu_usage_profiler/README.md)
