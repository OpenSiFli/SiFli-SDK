# 软件渲染基线报告（Baseline SW）

本目录是 LVGL v8 静态页面测试工程的**软件渲染参考基线**（`lv_draw_sw`），
用于后续改动（LVGL 配置、页面实现）或不同硬件渲染路径与**软件路径**的截图 / 性能对比。

> 本目录为只读历史参考。请按[采集说明](../README.md)把新结果写到 `tools/`，不要就地覆盖基线。

## 采集信息

| 项 | 值 |
|---|---|
| 采集日期 | 2026-11-06（单轮报告 15:49） |
| 板卡 | `sf32lb58-lcd_a128r32n1_qspi_hcpu` |
| 屏幕 | 390 x 450 |
| 固件 | `output/main.bin`，1,551,568 B（2026-11-06 15:28 构建） |
| SDK 提交 | `c5bcb4dc1`（工作区含 `lvgl_v8_test` 未提交改动） |
| 字体 | FreeType（DroidSansFallback_Simplified） |
| 关键配置 | `CONFIG_FT_CACHE_SIZE=1000000`、`CONFIG_IMAGE_CACHE_IN_PSRAM_SIZE=1100000`、`CONFIG_LCD_FB_USING_TWO_UNCOMPRESSED=y`、`CONFIG_LV_FB_LINE_NUM=50` |
| 临时改动（仅本基线） | `lv_conf_sifli.h` 置 `LV_USE_GPU_SIFLI_EPIC=0`；`proj.conf` 关闭 `CONFIG_DRV_EPIC_NEW_API`。其它 LVGL 配置（含 `LV_DRAW_COMPLEX=1`）保持原样 |

## 采集时的软硬件配置差异

| 开关 | 当时的硬件绘制 | 软件绘制 `baseline_sw/` |
|---|---|---|
| `LV_USE_GPU_SIFLI_EPIC` | 1 | 0 |
| `LV_USE_GPU` / `LV_USE_DRAW_EPIC` | 1 | 0（派生） |
| `DRV_EPIC_NEW_API` | y | 未设置 |
| `CONFIG_BSP_USING_EPIC` | y | y（LCD driver 未重写，仅 LVGL 绘制走软件路径） |
| `LV_LAYER_SIMPLE_BUF_SIZE` | 24,576 B | 24,576 B（同） |
| `LV_COLOR_SCREEN_TRANSP` | 0 | 0（同，**导致**半透明 / transform 图层被丢弃，见下） |

## 目录内容

| 文件 | 说明 |
|---|---|
| `report.html` | 单轮全量采集报告（14 页，含 FPS / LCD FPS / CPU / heap / memheap / 截图），文件名对齐硬件基线 |
| `snaps/page_N.png` | 14 张 390 × 450 截图，报告均标记 `CRC OK`（16 位像素累加和校验通过） |

在 `tools/` 运行 `python _snap_diff.py`，可用两份报告引用的有效截图生成 `report_sw_diff.html` 和 `_diff/` 下的差异图。
缺图时不取旧图。红色表示差值超过 8/255，灰色表示微小差异。

## 2026-11-06 历史对照（单轮，390 × 450）

**下表保留当时的对照数据。** [现存硬件基线](../baseline/README.md) 已于 2026-11-27 更新，例如第 0 页从表中的 53 FPS 变为 60 FPS。
原硬件报告和截图未随本目录保存，现有文件无法复现原表。跨日期对比还包含版本差异，不能把变化都归因于绘制方式。

FPS 为每秒整屏重绘帧数，CPU 为处理器占用率，heap used 为系统堆已用量，AA 指抗锯齿。差异占比为不同像素数占全部像素的比例，仅供参考。

| id | 页面 | FPS（硬 / 软） | CPU（硬 / 软） | heap used（硬 / 软） | 对比差异占比 |
|---|---|---|---|---|---|
| 0 | obj/style | 53 / 60 | 91.9% / 85.3% | 56 KB / 51 KB | 14.71%（控件缺失+渐变色差） |
| 1 | label/span | 60 / 30 | 78.5% / 72.0% | 60 KB / 52 KB | 0.06%（AA 微差） |
| 2 | image/canvas | 60 / 60 | 32.5% / 89.5% | 60 KB / 50 KB | 2.52%（颜色/变换差） |
| 3 | chart/meter | 38 / 20 | 100.0% / 86.0% | 75 KB / 50 KB | 2.99%（控件缺失+AA） |
| 4 | table/list | 28 / 24 | 100.0% / 84.1% | 58 KB / 56 KB | 0.41%（AA 微差） |
| 5 | input | 18 / 15 | 100.0% / 85.4% | 105 KB / 53 KB | 3.03%（尺寸差异+AA） |
| 6 | containers | 60 / 59 | 65.9% / 93.9% | 75 KB / 58 KB | 0.78%（填充差异） |
| 7 | calendar/msgbox | 30 / 20 | 100.0% / 70.2% | 84 KB / 53 KB | 0.25%（AA 微差） |
| 8 | layout/anim | 60 / 30 | 99.0% / 49.9% | 66 KB / 56 KB | 0.16%（AA 微差） |
| 9 | menu/honeycomb | 60 / 60 | 41.6% / 41.9% | 66 KB / 53 KB | 42.59%（缺图 EZIP） |
| 10 | clock/rotate_bg | 56 / 4 | 21.7% / 99.7% | 306 KB / 300 KB | 60.52%（采样微差，视觉一致） |
| 11 | clock/simple | 60 / 60 | 25.4% / 71.2% | 55 KB / 49 KB | 85.68%（缺图 EZIP + transform 控件缺失） |
| 12 | clock/dial | 60 / 30 | 26.6% / 91.8% | 55 KB / 49 KB | 82.66%（缺图 EZIP） |
| 13 | msg/dropdown | 60 / 20 | 90.2% / 96.7% | 76 KB / 54 KB | 1.53%（AA 微差） |

页 2 / 10 / 12 软件 CPU 显著偏高（页 10 99.7%）是预期：旋转背景的软件插值 / 颜色混合都在 CPU 上跑。
页 9、11、12 有压缩图片（EZIP）未绘制，两种路径的工作量不同，不能只看帧率。

## 关键差异根因

### 1. EZIP 压缩图缺失（page 9 / 11 / 12）

EZIP 解码器仅在 `LV_USE_GPU` 下注册（见 `lvsf_img_decoder.c` 第 31、487–501 行）。
关闭 EPIC 后 `LV_IMG_CF_RAW` 没有软件解码器，所有 EZIP 压缩图都变成透明 / 空白：

- page 9：19 个菜单图标全部消失，只剩标题
- page 11 / 12：大表盘背景（数字 / 刻度 / 品牌 logo / 图标）全部消失，只剩指针

**修复方向**：为 `LV_IMG_CF_RAW` 增加软件 fallback 解码器（解压 EZIP 到 `LV_IMG_CF_TRUE_COLOR_ALPHA`），或在 `COMPATIBLE_WITH_SIFLI_EPIC_FILL=1` 的前提下保留一个简化的软件 EZIP 解码器。

### 2. opa / transform 图层被整块丢弃（page 0 / 3 / 11）

`lv_obj_style.c:840-842` 判定以下对象走 `LV_LAYER_TYPE_SIMPLE` / `LV_LAYER_TYPE_TRANSFORM`：

```c
if(lv_obj_get_style_transform_angle(obj, 0) != 0) return LV_LAYER_TYPE_TRANSFORM;
if(lv_obj_get_style_transform_zoom(obj, 0) != 256) return LV_LAYER_TYPE_TRANSFORM;
if(lv_obj_get_style_opa(obj, 0) != LV_OPA_COVER) return LV_LAYER_TYPE_SIMPLE;
```

走到 `refr_obj()`（`lv_refr.c:1238-1262`）后调用 `lv_draw_layer_create()`，软件绘制器的
`lv_draw_sw_layer.c:46-49` 直接拒绝带 alpha 的图层（本工程 `LV_COLOR_SCREEN_TRANSP=0`）：

```c
if(LV_COLOR_SCREEN_TRANSP == 0 && (flags & LV_DRAW_LAYER_FLAG_HAS_ALPHA)) {
    LV_LOG_WARN("Rendering this widget needs LV_COLOR_SCREEN_TRANSP 1");
    return NULL;
}
```

`refr_obj()` 收到 NULL 就直接 `return`，于是半透明卡片、旋转方块、旋转指针整块消失。
硬件 EPIC 的 `epic_layer_init()` 没有这个 `LV_COLOR_SCREEN_TRANSP` 限制，所以基准里这些控件都在。

**修复方向**：开 `CONFIG_LV_COLOR_SCREEN_TRANSP=y`（会影响内存占用，需评估）；或在软件绘制器里为
`HAS_ALPHA && !CAN_SUBDIVIDE` 分支分配 `LV_IMG_CF_TRUE_COLOR_ALPHA` 缓冲不依赖 `screen_transp` 全局开关。

### 3. 其余差异（均为绘制精度）

- 渐变插值 / 抖动：gradient 卡片、rotate_bg 背景（page 0 / 10）
- arc 弧宽 / bar 填充长度：`lv_draw_sw_arc.c` 与 `lv_draw_epic_arc.c` 在边界处理上不同（page 5 / 6）
- img recolor：软件 `lv_draw_sw_blend` 与 EPIC fill 的颜色混合公式不同（page 2）
- 字形 / 圆角抗锯齿：字体 glyph 边缘、圆角边缘 1px 差（page 1 / 4 / 7 / 8 / 13）

这些不影响画面结构，属预期的软件 vs 硬件精度差异。

## 回退（恢复硬件渲染）

若按历史配置临时切换到软件绘制，请将
`middleware/lvgl/lv_conf_sifli.h` 中的 `LV_USE_GPU_SIFLI_EPIC` 恢复为 `1`，并在
`middleware/lvgl/lvgl_v8_test/project/proj.conf` 中恢复 `CONFIG_DRV_EPIC_NEW_API=y`。
不要用 `git checkout --` 恢复整份文件，以免丢失其他未提交修改。

```powershell
# 从 SDK 根目录运行
. .\export.ps1

# 确认只回退了上述两个配置项，保留其他改动
git diff -- middleware/lvgl/lv_conf_sifli.h middleware/lvgl/lvgl_v8_test/project/proj.conf

# 重新构建
cd middleware/lvgl/lvgl_v8_test/project
scons --board=sf32lb58-lcd_a128r32n1_qspi_hcpu -j8
```

回退后 `baseline_sw/` 目录不受影响，可随时拿来做软件渲染回归对照。
