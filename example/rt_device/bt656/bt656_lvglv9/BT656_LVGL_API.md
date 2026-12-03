# BT656 视频叠加库（LVGL v9）使用说明

- 源码：`example/rt_device/bt656/src/bt656_lvgl.c`
- 头文件：`example/rt_device/bt656/src/bt656_lvgl.h`
- 示例应用：`example/rt_device/bt656/src/bt656_lvgl_switch.c`（一个仪表界面 + 串口命令）

---

## 1. 两个接口

```c
#include "bt656_lvgl.h"

/* 打开视频：LCD 全屏显示摄像头画面 */
int bt656_video_open(void);

/* 关闭视频：回到调用 open 时正在显示的那个界面 */
int bt656_video_close(void);

/* 查询状态（可选） */
rt_bool_t bt656_video_is_open(void);
```

典型用法：

```c
case BTN_VIDEO:
    if (bt656_video_open() != RT_EOK)
    {
        /* 起流失败：没有信号、被 camera stream 占用、内存不足……见第 6 节 */
    }
    break;

case BTN_BACK:
    bt656_video_close();
    break;
```

要点：

| | 说明 |
|---|---|
| 谁来恢复界面 | 库在 open 时记下当前 `lv_screen_active()`，close 时自己 `lv_screen_load()` 回去。**不需要**告诉库"仪表界面是哪个屏"，也不需要在 close 后手动切屏。 |
| 何时能调 | 任何线程。open 内部会把界面切换投递到 LVGL 宿主线程，不会跨线程调 lv_*()。 |
| 重复调用 | 已打开时再 open 直接返回 `RT_EOK`；没打开时 close 也返回 `RT_EOK`，不会报错。 |
| 返回值 | 失败时返回负的 errno（`-RT_EBUSY` / `-RT_ENOSYS` / `-RT_ETIMEOUT` 等），可直接打日志。 |

`bt656_video_close()` 一定会停止采集、把借出去的帧还给驱动，所以调用返回后
DCMI 是空闲的，可以再做别的事情。

---

## 2. 集成步骤

### 2.1 三种集成方式，选一种

**A. 工程里没有 LVGL 主循环** —— 让库来跑（最简单，示例就是这种）：

```c
#include "bt656_lvgl.h"

int main(void)
{
    /* 启动 LVGL 宿主线程 + 初始化显示（幂等，重复调用无害） */
    if (bt656_lvgl_init() != RT_EOK)
    {
        return -1;
    }

    /* 自己的界面：LVGL 不是线程安全的，所以用 bt656_lvgl_call() 投递 */
    bt656_lvgl_call(create_dashboard, RT_NULL, 1000);

    while (1)
    {
        rt_thread_mdelay(1000);
    }
}
```

**B. 工程里已经有 LVGL 主循环/线程** —— 先声明"我自己跑循环"，不要库再起线程：

```c
bt656_lvgl_set_external_loop(RT_TRUE);   /* 在第一次 init/open 之前调用一次 */

/* 你自己的 LVGL 线程 */
while (1)
{
    bt656_lvgl_poll_calls();     /* 需要：让库的界面切换请求能被执行 */
    lv_timer_handler();
    rt_thread_mdelay(5);
}
```

这样 `bt656_video_open()` / `bt656_video_close()` 就可以从任意线程调用（库会把切换
投递到那个跑 `poll_calls()` 的线程）。

**C. 就在 LVGL 线程里调用** —— 也可以：`bt656_lvgl_call()` 检测到当前线程就是
LVGL 线程时会直接执行回调，不会自锁。

### 2.2 配置要求

`proj.conf`：

```conf
CONFIG_BT656_DEMO_USING_LVGL=y      # 本库的开关
CONFIG_PKG_USING_LITTLEVGL2RTT=y
CONFIG_LVGL_V9=y
CONFIG_LV_FB_LINE_NUM=600           # 必须等于屏高（整屏缓冲，见第 5 节）
CONFIG_LCD_FB_USING_NONE=y
CONFIG_RT_USING_MEMHEAP=y
CONFIG_LV_FONT_MONTSERRAT_20=y      # 示例界面用的字体
CONFIG_LV_FONT_MONTSERRAT_24=y
```

不需要改 `middleware/lvgl/lv_conf_sifli.h`，也不需要改 LVGL 源码。

### 2.3 显示尺寸（可选）

`bt656_lvgl.h`：

```c
#define BT656_VIDEO_DISP_W  0   /* 0 = 屏幕宽（默认：全屏） */
#define BT656_VIDEO_DISP_H  0   /* 0 = 屏幕高 */
```

- **`0` = 该轴占满屏幕**：运行时读面板分辨率（本板 1024×600）后再缩放，所以默认就是
  **全屏显示**；只设一个轴时另一个轴自动占满。
- 填像素值则按该 **W×H** 缩放，X/Y 互相独立，可以非等比拉伸。例：
  - `1024` / `576`：AHD 1280×720 不变形、上下留一点黑边；
  - `800` / `450`：半屏大小；
  - `1024` / `600`：铺满（AHD 会有约 2.5% 纵向拉伸）。
- 直接改 `bt656_lvgl.h` 里的默认值即可（`scons` 不提供 `--D` 传宏的入口；如要
  不改文件，就在自己的工程里给这个头文件加编译宏）。
- 两条绘制路径的切换宏 `BT656_VIDEO_FAST_PATH` 也在这个头文件里，见 2.4。
- 超过屏幕分辨率会被夹住。
- 注意**缩放比例**：CVBS NTSC 的场是 720×240（3:1），铺满 1024×600 会横向放大
  1.42×、纵向 2.5×，画面会被拉长。想"占满宽度又不变形"，用
  `BT656_VIDEO_DISP_W=0`（=屏宽 1024）+ `BT656_VIDEO_DISP_H=340`；AHD 720p 同理用
  `1024` / `576`。

### 2.4 绘制路径（`BT656_VIDEO_FAST_PATH`）

`bt656_lvgl.h`：

```c
#define BT656_VIDEO_FAST_PATH  0   /* 0 = lv_image + 两次 EPIC（默认）；1 = 一次 EPIC */
```

| | `0`（默认） | `1` |
|---|---|---|
| 画面控件 | 真正的 `lv_image` | 普通 `lv_obj` + `LV_EVENT_DRAW_MAIN` |
| 每帧 EPIC | ①原地 UYVY→RGB565 ②缩放合成 | 一次：读 YUV422 → 缩放 → 转 RGB565 → 画布 |
| 帧缓冲内容 | 被改写成 RGB565 | 不动 |
| `lv_image` 特性 | 有 | 无 |
| 帧率 | 略低 | 与 `camera stream` 同量级 |

- `0`（默认）：先把帧在原地转成 RGB565（两种格式都是 2 字节/像素，不需要额外 buffer），
  再交给 `lv_image`，由 LVGL 的 EPIC 绘制单元完成缩放。
- `1`：控件是 `lv_obj`，在 `LV_EVENT_DRAW_MAIN` 里调 `camera_epic_blit()`，EPIC 一次
  blend 完成缩放+转色，和原生 `camera stream` 同一条通路。

两条路径都受 `BT656_VIDEO_DISP_W/H` 控制，都只改 `bt656_lvgl.h` 即可切换
（`scons` 没有 `--D` 传宏的入口）。

**为什么不能"UYVY 直接喂 `lv_image`"（一次 EPIC + 图像控件）**：这份 LVGL 的 YUV 图像
通路没接通 —— `lv_color_format_get_bpp(LV_COLOR_FORMAT_UYVY)` 没有分支返回 0
（`img_draw_core()` 里 `stride / get_size(cf)` 除零）；即使补上，输出层来自
`lv_epic_setup_bg_and_output_layer()` 的 `lv_img_2_epic_cf(layer->color_format)`，
对 YUV 也没有配置，实测会打出 `output cf=0x0` 并触发 `wait_gpu_done timeout` 断言。
两处都需要改 LVGL 源码，本示例不改 SDK。

---

## 3. 打开视频时发生了什么

```
bt656_video_open()
  ├─ bt656_lvgl_init()                    起 LVGL 宿主线程（第一次调用时）
  ├─ 保存当前显示模式                       buf_1/buf_2/buf_act/render_mode/
  │                                          flush_cb/flush_wait_cb
  ├─ 记住当前屏幕                           lv_screen_active() -> s_prev_screen
  ├─ bt656_init() / bt656_start()          起流、等信号锁定
  ├─ 切到视频显示模式（LVGL 线程）            两块整屏画布 + DIRECT + 自己的 flush
  ├─ 建视频屏 + 视频控件（lv_obj）+ FPS 标签
  └─ 定时器每 16 ms：取帧 -> 记录帧 + lv_obj_invalidate -> 归还上一帧
     （真正绘制在控件的 LV_EVENT_DRAW_MAIN 里：camera_epic_blit 交给 EPIC）
```

```
bt656_video_close()
  ├─ 停定时器、归还当前帧
  ├─ 删视频屏（含视频控件）
  ├─ 恢复保存的显示模式（单缓冲 + PARTIAL + SDK 的 flush）
  ├─ lv_screen_load(s_prev_screen) + 整屏重画
  └─ bt656_stop()
```

关键点：**A/B 画布和 DIRECT 模式只在视频打开期间存在**。视频关闭后显示栈完全
回到 SDK 原来的样子，客户的界面代码不需要知道这套机制。

---

## 4. 常见问题

| 现象 | 原因 / 处理 |
|---|---|
| `bt656_video_open()` 返回 `-RT_EBUSY` | 正在跑 `camera stream`（原生预览）。先 `camera stop`。 |
| 返回 `-RT_ENOSYS` | LVGL 的画布不是整屏的：`CONFIG_LV_FB_LINE_NUM` 必须等于屏高（600）。 |
| 返回 `-RT_EBUSY`（快速） | 上一次 `bt656_lvgl_call()` 还没执行完；等一会再试，或确认宿主线程在跑 `bt656_lvgl_poll_calls()`。 |
| 返回 `-RT_ETIMEOUT` | LVGL 宿主线程没响应：检查 `lv_timer_handler()` 是否在跑、是否被长阻塞操作卡住。 |
| 打开后黑屏、串口有 `no lock` | 摄像头没信号：先 `camera init` 看 `signal locked`。 |
| 画面比例不对 | 默认（`0`/`0`）是**铺满全屏**，AHD 1280×720 → 1024×600 会有约 2.5% 纵向拉伸；要不变形就设 `BT656_VIDEO_DISP_W=1024`、`BT656_VIDEO_DISP_H=576`（上下各 12 行黑边）。 |
| 画面有黑色横带滚动 | 只有一块画布可用（`show_fb` 被占用/未编译原生预览）。检查 `show_fb` 是否被别的模块占用。 |
| 帧率明显低于 `camera stream` | 本示例和原生预览走同一条 EPIC 通路，帧率应与之接近；若明显偏低，先看 `BT656_VIDEO_DISP_W/H` 是否把画面放大到整屏（写入量随之变大），再看 EPIC 是否被其它模块占用。 |
| `video close` 后界面没回来 | 确认 close 是在 `bt656_video_open()` 成功之后调的；close 会恢复 open 时记下的屏幕。 |

调试命令（示例应用绑定的，一条命令四个子命令）：

```text
msh /> video ui       # 建 LVGL 宿主 + 显示仪表界面
msh /> video open     # 全屏视频（bt656_video_open）
msh /> video close    # 回仪表界面（bt656_video_close）
msh /> video deinit   # 关视频、删界面、停 LVGL 宿主
```

---

## 5. 实现说明

### 5.1 为什么视频控件不是 lv_image

v9 里 packed UYVY 是 `LV_COLOR_FORMAT_UYVY`，但这份 LVGL 的 YUV 图像通路有两处缺口：

1. `lv_color_format_get_bpp(LV_COLOR_FORMAT_UYVY)` 没有 case，返回 0 →
   `img_draw_core()` 的 `header.stride / lv_color_format_get_size(cf)` 除零，
   EPIC 拿到 `total_width = 0`（现象：黑屏但串口帧率正常）；
2. 即使补上 bpp，`lv_epic_setup_bg_and_output_layer()` 的输出层来自
   `lv_img_2_epic_cf(layer->color_format)`，对 YUV 没有配置，实测 EPIC 收到
   `output cf=0x0`、`data_size=0`，GPU 不启动，最后
   `Assertion failed at function:wait_gpu_done`。

两处都要改 LVGL 源码，本示例不改 SDK，所以视频控件用 `lv_obj` +
`LV_EVENT_DRAW_MAIN`，在回调里直接调 `camera_epic_blit()`：

```
UYVY 帧 ──camera_epic_blit()──► EPIC 一次 blend：重采样 + 转 RGB565 ──► 画布窗口
```

和 `camera stream` 是同一条硬件通路：一次提交、不开额外缓冲、帧内容不被改写。
控件本身仍是普通 LVGL 对象，布局/脏区/绘制时机/双缓冲切换都由 LVGL 负责。

### 5.2 为什么视频期间必须双缓冲

屏是 RAMLESS DPI，PTC 持续扫描 PSRAM 里的一块整屏画布。如果往正在被扫描的
那块写像素，行缓冲会欠载，画面上出现一层层向下滚动的黑色横带。

所以视频期间用两块画布（LVGL 自己的 `buf1_1` + 原生预览的 `show_fb`）：
画到后台那块，整帧画完再切 LCDC 基址。这也是 `camera stream` 的做法。

### 5.3 为什么显示模式要保存/恢复

客户的仪表界面用 SDK 原来的显示配置（单缓冲、`PARTIAL` 模式、`lv_lcd.c` 的
flush 回调）就够了，改成 DIRECT + 双缓冲反而会改变它的重绘行为。所以：

- open：把 `disp` 的 `buf_1/buf_2/buf_act/render_mode/flush_cb/flush_wait_cb/
  stride_is_auto` 存到 `s_ui_disp`，换成 A/B；
- close：原样写回，再整屏失效一次，让 SDK 的 flush 把屏重画回仪表界面。

（读 `lv_display_t` 的私有字段是因为 v9 没有 flush 回调的 getter，
`middleware/lvgl/lv_drivers_v9/lv_lcd.c` 也是同样的做法。）

### 5.4 线程模型

| 线程 | 做什么 |
|---|---|
| LVGL 宿主线程（`bt656_lvgl`，库创建） | `bt656_lvgl_poll_calls()` → `lv_timer_handler()` → 5 ms；帧定时器回调也在这里 |
| 调用者线程（shell / 按键） | `bt656_video_open/close()`：起停流（慢操作）+ 用 `bt656_lvgl_call()` 投递界面切换 |

LVGL 不是线程安全的，任何 lv_*() 都必须在宿主线程执行。

---

## 6. 接口速查

```c
/* 客户接口 */
int  bt656_video_open(void);
int  bt656_video_close(void);
rt_bool_t bt656_video_is_open(void);

/* 集成接口（没有自己的 LVGL 主循环时才需要） */
int  bt656_lvgl_init(void);
void bt656_lvgl_deinit(void);
void bt656_lvgl_set_external_loop(rt_bool_t external);
int  bt656_lvgl_call(void (*fn)(void *arg), void *arg, rt_int32_t timeout_ms);
void bt656_lvgl_poll_calls(void);
rt_bool_t bt656_lvgl_active(void);
```

串口（示例应用，一条 `video` 命令，四个子命令）：

| 命令 | 等价 C 调用 |
|---|---|
| `video ui` | `bt656_lvgl_init()` + 建仪表界面 |
| `video open` | `bt656_video_open()`（界面没建时先自动建） |
| `video close` | `bt656_video_close()` |
| `video deinit` | `bt656_video_close()` + `bt656_lvgl_deinit()` |
