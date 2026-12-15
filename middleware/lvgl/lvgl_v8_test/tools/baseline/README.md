# 性能基准报告（Baseline）

本目录是 LVGL v8 静态页面测试工程的**性能基准（reference baseline）**，
用于后续改动（驱动、LVGL 配置、页面实现）后的回归对比。

> 本目录为只读历史参考。下方命令把新结果写入上级 `tools/` 目录。更新基线时应一并更新报告、截图和说明，并记录原因与差异。

## 采集信息

| 项 | 值 |
|---|---|
| 采集日期 | 2026-11-27（单轮报告 22:10，压测报告 23:48） |
| 板卡 | `sf32lb58-lcd_a128r32n1_qspi_hcpu` |
| 屏幕 | 390 x 450 |
| 固件 | `output/main.bin`，1,597,648 B（2026-11-27 22:04 构建） |
| SDK 提交 | `8701cb24a`（worktree modified） |
| 字体 | FreeType（DroidSansFallback_Simplified） |
| 关键配置 | `CONFIG_FT_CACHE_SIZE=1000000`、`CONFIG_IMAGE_CACHE_IN_PSRAM_SIZE=1100000`、`CONFIG_LCD_FB_USING_TWO_UNCOMPRESSED=y`、`CONFIG_LV_FB_LINE_NUM=50` |

## 目录内容

| 文件 | 说明 |
|---|---|
| `report.html` | 单轮全量采集报告（14 页，含 FPS / LCD FPS / CPU / heap / memheap / 截图） |
| `snaps/page_N.png` | 14 张 390 × 450 截图，报告均标记 `CRC OK`（16 位像素累加和校验通过） |
| `stress.html` | 计划 50 轮 × 14 页，14 页均为部分成功（`PARTIAL`） |

### 如何读旧压测报告

第 0、1 页为 `49/51`，第 4、5 页为 `48/49`，表示成功次数 / 实际尝试次数。分母不同与扣除预热无关。
没有一页完整通过，旧报告顶部的平均帧率 `0.0` 和处理器占用率 `0.0%` 表示没有可汇总的页面，不能当作实测零值。

仓库未保存当时的逐轮记录 `stress.stress.json`，无法还原缺测位置、解释尝试次数差异或按现规则重算连续样本。
旧报告的 0 个泄漏页仅是当时的判定。重新采集能生成新序列，不能复现原始记录。

## 基准数据（单轮，390x450）

FPS 为 6 秒内的整屏重绘帧率，LCD FPS 为屏幕驱动最后一个 2 秒窗口的送屏帧率，CPU 为处理器占用率。

| id | 页面 | FPS | LCD FPS | CPU | heap used | app_ft_m | app_imag |
|---|---|---|---|---|---|---|---|
| 0 | obj/style | 60 | 61 | 88.5% | 56 KB / 1808 KB | 104 KB / 976 KB | 60 KB / 1.0 MB |
| 1 | label/span | 60 | 61 | 78.4% | 61 KB / 1808 KB | 144 KB / 976 KB | 0 |
| 2 | image/canvas | 60 | 61 | 32.0% | 60 KB / 1808 KB | 144 KB / 976 KB | 0 |
| 3 | chart/meter | 35 | 37 | 100.0% | 78 KB / 1808 KB | 146 KB / 976 KB | 0 |
| 4 | table/list | 32 | 33 | 100.0% | 95 KB / 1808 KB | 147 KB / 976 KB | 0 |
| 5 | input | 10 | 11 | 100.0% | 55 KB / 1808 KB | 148 KB / 976 KB | 0 |
| 6 | containers | 60 | 61 | 61.4% | 75 KB / 1808 KB | 148 KB / 976 KB | 1 KB / 1.0 MB |
| 7 | calendar/msgbox | 34 | 36 | 100.0% | 85 KB / 1808 KB | 157 KB / 976 KB | 0 |
| 8 | layout/anim | 60 | 61 | 76.5% | 74 KB / 1808 KB | 157 KB / 976 KB | 0 |
| 9 | menu/honeycomb | 60 | 61 | 40.2% | 67 KB / 1808 KB | 157 KB / 976 KB | 0 |
| 10 | clock/rotate_bg | 56 | 57 | 21.8% | 306 KB / 1808 KB | 158 KB / 976 KB | 0 |
| 11 | clock/simple | 60 | 61 | 25.9% | 55 KB / 1808 KB | 158 KB / 976 KB | 0 |
| 12 | clock/dial | 60 | 61 | 26.9% | 55 KB / 1808 KB | 158 KB / 976 KB | 0 |
| 13 | msg/dropdown | 53 | 54 | 100.0% | 79 KB / 1808 KB | 290 KB / 976 KB | 0 |
| - | **平均** | **50.0** | **51.1** | - | - | - | - |

页 10 的 heap 偏高（306 KB）是因为 rotate 页把 359x359 背景拷进 RAM 后旋转，属预期行为。
页 0 的 `app_imag` 60 KB 来自该页图片的解码缓存，页 6 的 1 KB 来自 tabview 图标。
页 13 保留中文文案（`msgs[]` 里的 CJK 字形是字库负载的一部分），因此该页 `app_ft_m`
升到 290 KB 属于预期。

## 相关基线

[软件绘制基线](../baseline_sw/README.md) 采于 2026-11-06。运行 `python _snap_diff.py` 可对比现存两套截图，无法重建当时的软硬件对照表。

## 如何与基准对比

从 SDK 根目录运行：

```powershell
. .\export.ps1
cd middleware/lvgl/lvgl_v8_test/tools
python lvgl_v8_collect.py --out report.html
python _gen_compare_html.py
python lvgl_v8_collect.py --stress --rounds 50 --out stress.html
```

在 `report_compare.html` 中逐页核对帧率、处理器占用、内存和截图。缺少有效截图时，不能拿 `snaps/` 中的同名旧图替代。
查看 `stress.html` 时先核对成功次数和各内存区域的连续样本数，再看泄漏判定。详见[采集与统计规则](../README.md)。
