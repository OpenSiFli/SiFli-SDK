# BT.656 例程（dpi-hdk-lb57e）

源码路径：`example/rt_device/bt656`

本示例演示 `customer/peripherals/camera/bt656` 的通用 BT.656 接口：从 ARK7128
解码模块取 CVBS / AHD 720P 的 YUV422 帧，经 EPIC 硬件转成 RGB565，显示到
1024×600 DPI 屏。提供两种使用方式：

- `camera stream`：原生预览，不依赖 LVGL（调试/取流用）；
- LVGL 视频叠加库：给客户工程用的两个接口 `bt656_video_open()` /
  `bt656_video_close()`，调用后全屏播放视频、关闭后回到调用前的界面。
  示例应用（仪表界面 + 串口命令）在 `bt656_lvgl_switch.c` 里。

LVGL 版本为 **v9**（`CONFIG_LVGL_V9=y`）。客户集成请直接看
**[BT656_LVGL_API.md](BT656_LVGL_API.md)**；本文件的第 3 章是内部实现说明。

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
msh /> camera stream          # 原生预览（不依赖 LVGL）
...
msh /> camera stop

msh /> video ui               # 建 LVGL 宿主线程 + 显示仪表界面
msh /> video open             # bt656_video_open()：全屏播放视频
...
msh /> video close            # bt656_video_close()：回到仪表界面
msh /> video deinit           # 结束界面 + 停 LVGL 宿主线程
```

- `camera init` 打印 `ready: AHD 720P25/30` 或 `CVBS NTSC/PAL`，并带 `signal locked`；
- `camera stream` 后画面铺满显示区，AHD 为 1024×576 居中等比留边；
- 串口每 2 秒打印 `[camera] xx.x fps, yy ms/frame, fail=0, cpu z.z%`；
- `video open` 后全屏显示摄像头画面，左上角有 `FPS xx.x`；`video close` 回到三色方块
  仪表界面。

## 2. 两种使用方式

| | `camera frame` / `camera stream` | LVGL 视频叠加（`bt656_video_open/close`） |
|---|---|---|
| 显示方式 | 原生 EPIC 合成到 `show_fb` 画布 | LVGL 里的 `lv_obj` 控件，绘制回调调 `camera_epic_blit()`（同为 EPIC 一步合成） |
| 依赖 | 只需要 EPIC，不需要 LVGL | 需要 LVGL v9 |
| 额外 UI | 无（调试用） | 客户自己的界面 + 全屏视频 |
| 接口 | 串口命令 | 两个 C 接口，详见 [BT656_LVGL_API.md](BT656_LVGL_API.md) |
| 建议用途 | 最低开销的实时预览、取流调试 | 量产 UI 集成 |

LVGL 侧的完整用法（接口语义、显示策略、集成步骤、常见问题）见
**[BT656_LVGL_API.md](BT656_LVGL_API.md)**；本节以下只讲实现细节。

默认显示策略：AHD 1280×720 → 1024×576 等比留边（native 为白边，LVGL 为黑边）；
CVBS 720×240 1:1 居中。把 `bt656_show.c` 的 `SHOW_SCALE_TO_FIT` 设为 `0` 可改为
1:1 居中裁剪。

LVGL 视频的画面尺寸由 `bt656_lvgl.h` 的两个宏决定（可自由设置，支持非等比缩放）：

```c
#define BT656_VIDEO_DISP_W  0   /* 0 = 屏幕宽（默认：全屏） */
#define BT656_VIDEO_DISP_H  0   /* 0 = 屏幕高 */
```

- `0` 表示"该轴占满屏幕"：运行时读面板分辨率（本板 1024×600）再缩放，所以默认就是
  **全屏**；只设一个轴时另一个轴占满；
- 设成具体像素则按该 W×H 缩放（EPIC 的 X/Y 缩放因子相互独立，可以非等比）。想保持
  AHD 不变形就设 `1024` / `576`；CVBS NTSC（场 720×240，3:1）想占满宽度不变形则设
  `0` / `340`；想要半屏就 `800` / `450`；
- LVGL 用定点缩放（256 = 1:1），屏上实际尺寸是 `源尺寸 × 因子 / 256`，与设定值最多
  差 1 像素；超过屏幕会被夹到屏幕分辨率；
- 直接改 `bt656_lvgl.h` 里的默认值（`scons` 没有 `--D` 传宏的入口）。

视频有两条绘制路径，由 `bt656_lvgl.h` 的 `BT656_VIDEO_FAST_PATH` 切换，默认走 LVGL 控件：

```c
#define BT656_VIDEO_FAST_PATH  0   /* 0 = lv_image + 两次 EPIC（默认）；1 = 一次 EPIC */
```

| | `0`（默认） | `1` |
|---|---|---|
| 画面控件 | 真正的 `lv_image` | 普通 `lv_obj` + `LV_EVENT_DRAW_MAIN` 回调 |
| 每帧 EPIC | ①原地 UYVY→RGB565 ②缩放合成 | 一次：读 YUV422 → 缩放 → 转 RGB565 → 画布 |
| 帧缓冲内容 | 被改写成 RGB565 | 不动 |
| 能用 `lv_image` 特性 | 有（旋转、`lv_image_set_*`、截图…） | 无 |
| 帧率 | 略低（两次提交） | 与 `camera stream` 同量级 |

`1` 走的就是原生预览那条 `camera_epic_blit()` → EPIC 一次 blend 的通路。

**为什么不能"UYVY 直接喂 `lv_image`"（一次 EPIC + 图像控件）**：这份 LVGL 的 YUV
图像通路没接通 —— `lv_color_format_get_bpp(LV_COLOR_FORMAT_UYVY)` 没有分支返回 0
（`img_draw_core()` 里 `stride / get_size(cf)` 除零）；就算补上，输出层来自
`lv_epic_setup_bg_and_output_layer()` 的 `lv_img_2_epic_cf(layer->color_format)`，
对 YUV 也没配置，实测 `output cf=0x0` → `wait_gpu_done timeout` 断言。两处都要改
LVGL 源码，本示例不改 SDK。

两种方式互斥：它们都占用 LCDC；视频打开期间还占用两块全屏画布，不能同时运行。
启动 `video open` 前先 `camera stop`；LVGL 应用运行时执行 `camera snapshot` /
`camera stream` 会直接返回 busy。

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
| `bt656_video_open()` | `buf1_1` | `show_fb` |

注意：A/B 画布**只在视频打开期间**生效。视频关闭后显示恢复成 SDK 原来的单缓冲
PARTIAL 模式（见 3.4），所以客户界面不会被这套机制影响。未编译 LVGL demo 时没有
第二块画布，`camera stream` 只有 `show_fb`，保持单画布原地更新。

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

### 3.4 LVGL 视频叠加的数据流（`bt656_video_open` / `_close`）

```text
bt656_get() 借一帧（UYVY，内容不动）
  └─ 记下描述符，lv_obj_invalidate()（控件大小 = BT656_VIDEO_DISP_W/H）
       └─ lv_refr → 控件的 LV_EVENT_DRAW_MAIN
            └─ video_draw_cb() → camera_epic_blit(canvas, bw, bh, frame, x, y, w, h)
                 └─ drv_epic_blend(fg = UYVY 源, out = 画布该窗口)
                      EPIC 一次：按 scale 重采样（X/Y 独立）+ 转 RGB565
                      └─ 直接写 LVGL 的 back canvas（show_fb）
  └─ lv_refr 结束 → draw_buf_flush()：EPIC 已同步完成
       └─ ab_lcd_flush()（flushing_last 时）
            └─ clean 整块 canvas + set_window + draw_rect(back canvas)
     └─ lv_display_flush_ready() → buf_act 交换，下一帧画另一块
  └─ 下一帧到来时归还上一帧 bt656_release()
```

这条链路和原生 `camera stream` 是同一个 EPIC 通路：一次提交同时完成格式转换和缩放，
不开额外缓冲、不修改帧内容。

v9 与 v8 的关键差别（也是这次死机/黑屏的根因）：

1. **`littlevgl2rtt_init()` 只能调用一次**。它最终进入 `lv_lcd_init()`，里面有
   `rt_sem_init(&lcd_sema, "lv_lcd")`；第二次调用会让 `rt_object_init()` 命中
   `RT_ASSERT(obj != object)`，就是日志里 `Assertion failed at function:
   rt_object_init, line number:285`。现在由 `camera_lvgl_display_init()` 统一负责，
   用 `s_lvgl_core_inited` 保证只跑一次。
2. **YUV422 不能走 `lv_image`**。这份 LVGL 里 `lv_color_format_get_bpp(LV_COLOR_FORMAT_UYVY)`
   没有分支返回 0，`img_draw_core()` 里 `header.stride / lv_color_format_get_size(cf)`
   除零；即使补上这一行，`lv_epic_setup_bg_and_output_layer()` 的输出层是
   `lv_img_2_epic_cf(layer->color_format)`，对 YUV 也没配置，实测打出
   `output cf=0x0` 然后 `wait_gpu_done timeout` 断言。两处都要改 LVGL 源码，本示例
   不碰 SDK，所以视频控件是 `lv_obj` + 绘制回调，把 YUV 帧直接交给
   `camera_epic_blit()`，由 EPIC 一步完成转换+缩放。
3. **A/B 画布 + DIRECT 模式只在视频期间生效**。`bt656_video_open()` 里保存
   `disp` 的 buf_1/buf_2/buf_act/render_mode/flush_cb/flush_wait_cb/stride_is_auto，
   换成两块整屏画布 + DIRECT + `ab_lcd_flush()`；`bt656_video_close()` 原样恢复。
   客户界面（仪表）完全不受影响，仍用 SDK 原来的单缓冲 PARTIAL 逻辑。
4. **必须双缓冲**（见 3.2）。单画布时 EPIC/CPU 会直接写正在被 LCDC 扫描的
   PSRAM，行缓冲欠载，画面上会出现一层层向下滚动的黑色横带（“黑色瀑布拖影”）。
   `ab_lcd_flush()` 在整屏画完后才切 LCDC 基址，和 `camera stream` 一致。
5. **LVGL 调用不能在 shell 线程里做**。`bt656_video_open/close` 用
   `bt656_lvgl_call()` 把界面切换投递到跑 `lv_timer_handler()` 的宿主线程执行；
   v9 下跨线程调用 lv_*() 会破坏 LVGL 内部链表。
6. **绘制回调里要自己算地址**。`LV_EVENT_DRAW_MAIN` 拿到的 `layer->draw_buf` 是
   当前后台画布，`layer->buf_area` 是它的坐标系；控件 coords 减去 `buf_area`
   得到偏移，再把 `canvas / canvas_w / frame / 窗口` 交给 `camera_epic_blit()`。
   不要假设 `buf_area` 从 (0,0) 开始。

`ab_lcd_flush()` 切基址前会 `clean` 整块 canvas：`refr_sync_areas()` 把上一帧
改动过的区域用 CPU 拷贝到 back canvas，这些像素只存在于 D-cache；FPS 标签也是
CPU 软件绘制。CPU 敏感时可以只清 label 区域 + sync 区域，但不要漏掉 CPU 真正
写过的像素。

关于开销：这条链路每帧只有一次 EPIC 提交（读 UYVY、缩放、转 RGB565、写画布），
和 `camera stream` 同一量级；不开额外缓冲，帧缓冲内容也不会被修改。

### 3.5 库 / 应用分层

```text
bt656_lvgl.c    库：LVGL 初始化、宿主线程、A/B 显示模式、视频控件、
                    采集启停、bt656_video_open() / bt656_video_close()
                        ▲
                        │  只调这两个接口
bt656_lvgl_switch.c 应用：自己的仪表界面 + 串口命令（video open/close）
```

- 库记下打开视频前 `lv_screen_active()` 的那块屏，`bt656_video_close()` 直接
  `lv_screen_load()` 回去 —— 库不需要知道客户的界面长什么样；
- 采集的启停放在调用者线程（不碰 LVGL，`bt656_start()` 等锁可能耗时几百毫秒），
  界面切换投递到 LVGL 宿主线程；
- 定时器回调里 `bt656_get()` 非阻塞取帧 → 记录帧描述符 + `lv_obj_invalidate()` →
  归还上一帧（真正绘制发生在 `LV_EVENT_DRAW_MAIN` 里）；
- `close` 的顺序是：停定时器 → 解引用帧 → 删视频屏 → 恢复显示模式 → 载回原屏 →
  `bt656_stop()`，避免驱动停流后还有人在读帧。

客户集成说明见 [BT656_LVGL_API.md](BT656_LVGL_API.md)。

## 4. 配置

### 4.1 支持的开发板

`dpi-hdk_lb57eybbn6_n16_qspi`（板卡代号 dpi-hdk-lb57e，SF32LB57x HCPU）。

### 4.2 硬件

- ARK7128 视频解码模块，接本板 I2C1（SCL `PA23` / SDA `PA22`）和 DCMI PINMAP0；
- 模拟视频源：CVBS（NTSC/PAL）或 AHD 720P（25/30 fps），接模块 VIN2；
- 1024×600 DPI 屏（本板自带）。

### 4.3 软件

- 已加载 SDK 环境（`export.ps1` / `export.sh`）；
- LVGL 视频叠加需要 LVGL v9：`CONFIG_PKG_USING_LITTLEVGL2RTT=y`、
  `CONFIG_LVGL_V9=y`、`CONFIG_RT_USING_MEMHEAP=y`、`CONFIG_LCD_FB_USING_NONE=y`、
  `CONFIG_LV_FB_LINE_NUM=600`（必须等于屏高，DIRECT 模式要求整屏缓冲）及
  Montserrat 字体；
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

| 命令 | 说明 |
|---|---|
| `camera init` | 初始化解码器，打印格式和锁定状态 |
| `camera snapshot [loops] [timeout_ms]` | 起流取 N 帧再停流 |
| `camera stream [interval_ms]` | 连续预览 |
| `camera stop` | 停止连续预览 |
| `camera cpu` | 打印最近约 2 s 的 CPU 占用率 |
| `camera info` | 打印格式、信号、预览状态和 CPU |
| `video ui` / `open` / `close` / `deinit` | **客户接口**：显示界面 / 全屏视频 / 回界面 / 结束 |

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
- 连续预览用 `camera stream`；需要 UI 时用 `bt656_video_open()` / `bt656_video_close()`
  （串口里是 `video open` / `video close`）；
- 切换模式前先停当前模式：`camera stop` 或 `video close`；
- 等 EPIC 整图完成后再切 LCDC 基址；完成标志用 `epic_sema`（或用户回调），
  不要按块计数、不要用固定延时；
- 1:1 裁剪时保持 504 分块（偶数），保证 YUV422 色度对齐；
- 切基址尽量放在 VBI/行中断；当前例程在 flush 完成点切，若出现切基址黑边，
  应改用 VBI/行中断，不要用开环延时猜消隐；
- LVGL 路径每帧有整屏 clean；CPU 敏感时推荐只清 FPS label 区域和
  `refr_sync_areas()` 拷贝过的区域，图像区域交给 EPIC 的 `gpu_lock`，但不要
  漏掉 CPU 写过的像素；
- 所有 lv_*() 调用都放到跑 `lv_timer_handler()` 的线程里，其它线程用
  `bt656_lvgl_call()` 投递。

### 6.2 不要这样做

- 不要在 EPIC 还没完成时切基址，否则会切到写了一半的画布；
- 不要在中断里等 `epic_sema`；等待放在线程里；
- 不要在两块画布之间 memcpy，拷贝到正在扫描的画布等于没有双缓冲；
- 不要在 LVGL 应用运行时执行 `camera snapshot` 或 `camera stream`；
- 不要把 AHD 先转成 RGB 中间图再显示，零拷贝描述符直接交给 EPIC 即可；
- 不要把 1:1 YUV 的切块从 504 改成 505，否则第二块从半个色度对开始，整块
  红蓝互换；
- 不要在扫描中的画布上直接写像素；写 back canvas，完成后切基址。单画布原地
  更新会表现为一层层向下滚的黑色横带；
- 不要重复调用 `littlevgl2rtt_init()` / `lv_ex_data_pool_init()`（会断言死机）；
- 不要把 `LV_COLOR_FORMAT_I422` 之类的平面格式当成 packed UYVY 用；也不要指望
  `lv_image` 能吃 packed UYVY —— 本 SDK 的 LVGL 没有实现它的 `get_bpp()`，EPIC 的
  输出层也没为 YUV 配置（见 3.4）。

## 7. CPU 与内存

### 7.1 CPU 占用率

`project/proj.conf` 默认打开：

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

## 9. 已知限制

- `camera stream` 与 LVGL 视频叠加共用 LCDC / 两块画布，必须互斥运行；
- AHD 和 CVBS NTSC 只有 2 块流缓冲，显示慢时驱动会覆盖/丢帧，这是设计上接受的代价；
- EPIC 单次输出上限 505；1:1 路径用 504 分块，缩放路径由驱动按 505 分块，
  缩放接缝是否像素级无缝需上板确认；
- 切基址在 flush 内完成，不在 VBI；极端情况下可能出现切基址黑边，需要
  VBI/行中断才能彻底消除；
- 视频控件不是 `lv_image`，而是 `lv_obj` + `LV_EVENT_DRAW_MAIN` 回调：这份 LVGL 的
  YUV 图像通路不通（`get_bpp(UYVY)=0`、EPIC 输出层对 YUV 未配置），要改 LVGL 源码才能
  用 `lv_image`，本示例不碰 SDK（见 3.4）；
- 若 `show_fb` 不可用（例如未编译原生预览或尺寸不够），视频会退回单画布，此时
  画面上会出现滚动黑色横带；
- 屏上画面尺寸由 `BT656_VIDEO_DISP_W/H` 直接给定（像素），由 EPIC 完成缩放；
- PCLK 信号完整性不足会导致偶发丢码（颜色错乱、漏码），属于硬件问题。

## 10. 参考文档

- 客户集成：[BT656_LVGL_API.md](BT656_LVGL_API.md)
- BT.656 驱动与板级连接：[`customer/peripherals/camera/bt656/README.md`](../../../customer/peripherals/camera/bt656/README.md)
- CPU 占用率：[`example/system/cpu_usage_profiler`](../system/cpu_usage_profiler/README.md)
