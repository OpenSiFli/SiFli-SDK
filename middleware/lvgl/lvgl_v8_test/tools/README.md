# LVGL v8 测试脚本说明

`middleware/lvgl/lvgl_v8_test/tools/` 下的采集 / 压测脚本。

## 硬件配置：hw_config.py

测试固定使用下列开发板（390 × 450）。[固件](../src/main.c)编译时要求 RGB565（`LV_COLOR_DEPTH=16`）并启用 `LV_USE_SNAPSHOT` 和同步 ulog。换测试机时可在 `hw_config.py` 调整连接参数。

```python
BOARD = "sf32lb58-lcd_a128r32n1_qspi_hcpu"   # 编译用板名，同时用于定位 build_<BOARD>/output/main.bin
CHIP = "SF32LB58X"

SERIAL_PORT = "COM21"     # 板端 console 串口
SERIAL_BAUD = 1000000

RELAY_PORT = "COM3"       # 串口继电器
RELAY_BAUD = 9600
RELAY_CHANNEL = 1         # 接板子电源的通道，pulse = 断电复位
```

脚本的 `--port` / `--baud` / `--relay` / `--relay-channel` 命令行参数可临时覆盖这里的值。

## 报告中的测试环境说明

`lvgl_v8_collect.py` 生成的单轮 / 压测报告，以及 `_gen_compare_html.py` 生成的对比报告，
开头都带一个 **Test environment** 区块，分 Hardware / Software 两组：

| 组 | 字段 | 来源 |
|---|---|---|
| Hardware | Board / SoC | `hw_config.BOARD` / `hw_config.CHIP` |
| Hardware | Display | 固件 `@@LVB READY` 上报的运行时分辨率 |
| Hardware | Console UART / Reset relay | 命令行覆盖后实际使用的串口、波特率和继电器通道，`--no-reset` 时继电器显示 `disabled` |
| Hardware | Host / Host Python | 采集主机的系统、架构、Python 与 pyserial 版本 |
| Software | LVGL | `external/lvgl_v8/lvgl.h` 的版本宏 |
| Software | Render path | `BSP_USING_EPIC` 和 `DRV_EPIC_NEW_API` 均开启时显示硬件绘制，前者明确关闭时显示软件绘制，其余情况显示 `-` |
| Software | Color depth / LCD framebuffer / FreeType / Image cache | build `.config` 的对应配置项 |
| Software | Firmware / Build .config | `build_<BOARD>/output/main.bin` 的大小与构建时间、`.config` 时间 |
| Software | SDK commit | `git rev-parse`，工作区有已跟踪改动时标注 `worktree modified` |
| Software | Collector | 采集模式、轮数、页面范围、生成时间 |

配置项一律读 build `.config`（`proj.conf` > `board.conf` > Kconfig 默认值的最终结果），
不读 `proj.conf`，避免报告与真实编译结果不一致。取不到的字段显示 `-`，不会编造。

环境数据同时以 `<script type="application/json" id="lvbench-env">` 内嵌在报告里，
对比报告据此渲染 baseline / current 两列。旧 baseline 报告没有该区块时按 `-` 显示。

## 脚本一览

| 脚本 | 作用 |
|---|---|
| `hw_config.py` | 设置板卡、串口和继电器 |
| `lvgl_v8_collect.py` | 采集性能和截图，或连续压测内存，生成网页报告 |
| `_compare_baseline.py` / `_gen_compare_html.py` | 将 `report.html` 与 `baseline/report.html` 对比，分别输出到终端和 `report_compare.html` |
| `_snap_diff.py` | 对比两套历史基线报告引用的截图，生成 `report_sw_diff.html` 和 `_diff/` 下的差异图 |

## 自动化专项测试

[lvgl_v8.fps](../testcase.yaml) 位于默认扫描目录 `example/` 之外。在 SDK 根目录用 `-T` 指定工程，框架默认选择 `sf32lb58-lcd_a128r32n1_qspi`。
[pytest 用例](../test_lvgl_v8.py) 通过框架串口检查 14 页的性能数据、截图头和结束字节数。逐像素对比需用下文的独立采集脚本。

```powershell
. .\export.ps1
sdk.py test plan -T middleware/lvgl/lvgl_v8_test  # 只查看计划
sdk.py test run -T middleware/lvgl/lvgl_v8_test   # 在已配置的实板上运行
```

## 历史基线

以下两套参考数据来自同一板型（390 × 450），**采集日期不同**：

- [硬件绘制](baseline/README.md)：2026-11-27，使用图形加速器 EPIC，含单轮报告、14 张截图和计划 50 轮的压测报告。
- [软件绘制](baseline_sw/README.md)：2026-11-06，使用 `lv_draw_sw`，含单轮报告和 14 张截图。原对照表中的硬件数据早于现存硬件基线。

保留这两个目录作为只读参考。下面的命令从 SDK 根目录开始，后续命令均在 `tools/` 中运行。

## 用法

### 1. 单轮采集 + 出报告（最常用）

```powershell
. .\export.ps1
cd middleware/lvgl/lvgl_v8_test/tools
python lvgl_v8_collect.py --out report.html
```

默认采集第 0～13 页。用 `--pages 5,8` 选页，重复页号仅保留首次出现的位置。`--rounds N` 须为正整数。普通模式每轮开始前复位，
`--no-reset` 跳过复位。采集前会创建报告和截图所需的目录。`report.html` 的截图默认写入同级的 `snaps/`，
其他报告使用各自的 `<报告文件名>.snaps/`，例如 `report_sw.html.snaps/`。单轮截图名为 `page_N.png`，多轮为 `page_N_rR.png`（N 为页号，R 为轮号）。
`--snap-dir` 可指定同盘目录。重复使用同一报告路径或显式指定相同截图目录时，同名图片会被覆盖。
报告、截图目录和压测 JSON 均不能写入 `baseline/` 或 `baseline_sw/`。

- **FPS** 是固件在 6 秒内测得的整屏重绘帧率（每秒帧数），**CPU** 是处理器占用率。多轮取成功轮次的平均值，FPS 另列最小值和最大值。
- **LCD FPS** 是屏幕驱动统计的送屏帧率。每次取最后一个约 2 秒的统计窗口，多轮将有效值升序排列后取中间值（偶数取靠后的一个）。
- **截图与性能分开判定**。脚本检查分辨率、数据长度、结束标记和校验和。协议字段 `crc` 和报告中的 `CRC OK` 沿用旧名，实际将 RGB565（每像素 16 位）像素值相加，取低 16 位，并非循环冗余校验。390 × 450 的原始图像应有 351,000 字节。
- 校验失败默认只重传截图，最多重试 2 次（`--snap-retries`）。仅校验通过才写 PNG 图片。报告展示本次该页最后一张有效图，多轮时注明来源轮号，并列出失败轮次。截图失败仍保留已测得的性能数据。

### 2. 压力测试（内存泄漏检测）

```powershell
# 每轮依次测完 14 页，共计划 50 轮
python lvgl_v8_collect.py --stress --rounds 50 --out stress.html

# 只测第 5、8 页
python lvgl_v8_collect.py --stress --rounds 100 --pages 5,8 --out stress.html
```

压测默认只在开始时复位一次，全程保持串口打开，不传截图。首次测量可从任意正序号开始。此后每页测量的序号都须比上一次加 1。回复无效、超时或序号跳变时，脚本停止压测，只保存此前通过校验的记录，避免将设备重启前后的样本拼接成一段。除网页报告外，脚本还保存逐轮记录
`<报告名>.stress.json`（上例为 `stress.stress.json`）。

- **轮次**：状态栏的分数是成功次数 / 实际尝试次数。部分成功（`PARTIAL`）的页面保留实测值。整体平均值只计入计划轮次全部成功的页面；没有这样的页面时，平均值不可用。
- **样本**：每页的系统堆（heap）和各内存池（memheap）分别按轮号取最长连续有效段。缺测会断开序列，某个池漏报只影响该池。为排除缓存预热，段首最多跳过 2 次，尽量保留 2 次。`samples` 是实际参与判定的读数个数，少于 2 个显示 `insufficient samples`（样本不足）。
- **判定**：末值减首值超过 1,024 字节且上升次数超过下降次数的 3 倍，标为 `LEAK`（疑似泄漏）。净变化在 ±128 字节内为 `clean`，其余正增长为 `drift`，负增长为 `trend`。任一堆或池触发 `LEAK`，页面结论就列出泄漏来源。压测 JSON 中 `verdict` 是页面结论，`heap_verdict` 仅代表系统堆。

### 3. 离线对比

```powershell
python _compare_baseline.py
python _gen_compare_html.py
python _snap_diff.py
```

前两条命令要求 `report.html` 和 `baseline/report.html` 各有至少一页有效 FPS，否则报错退出。多轮 FPS 差值用本次平均值减去基线平均值。
HTML 对比表中，`heap used / total` 和 `heap peak` 分行显示基线值、当前值和差值。新报告以整数 KB 记录各内存池的用量和容量，`0 KB` 参与比较。容量变化或用量增减超过 10 KB 时标红。旧报告中的 MB 值已舍入，标为 `rounded`。仅跳过已舍入或缺测的字段，同一内存池的另一项仍可比较。

第三条命令对比两套历史基线的截图。任一报告缺失、没有可解析页面或两侧没有可比截图时，命令报错退出。差异像素数来自本次计算，分类和备注仅供回顾 2026-11-06 的对比结果。

对比只用报告中标有 `CRC OK` 且缩略图和大图指向同一文件的有效截图。缺图时显示 `Missing valid snapshot`，
不从目录找同名旧图补齐。只有差异像素数为 0 才算完全一致，百分比取整不影响判定。
与仓库中的历史截图比较时，第 2 页的色条和第 3 页的仪表指针使用了修正后的 RGB565 颜色，这两个区域可能出现预期差异。

## 固件侧协议

每页按以下顺序发送命令，**先关闭屏幕帧率统计，再请求截图**，避免日志混入二进制数据：

```text
lcd_ctrl fps 1
lvbench stat <id>
lcd_ctrl fps 0
lvbench snap
```

压测省略最后一步。固件仍支持 `lvbench measure <id>`，采集脚本采用上面的分步命令。
脚本检查 `@@LVB` 回复中的页号（`PAGE`）、帧率、处理器占用、系统堆和结束标记（`END`）。

固件在 `stat` 的 `PAGE` 行后和独立 `snap` 的 `SNAP` 行前输出 `@@LVB CONTEXT <实际页号> <测量序号>`。序号在启动时为 0，每次执行 `stat` 递增一次。首次使用新版采集器时请同步更新测试固件。旧固件不提供 `CONTEXT`，采集器会提示更新并停止。旧版报告仍可离线对比。

普通采集遇到不完整的测量回复时，按请求页记一次失败，发送 `lvbench ready` 重新同步。每次截图和重传都必须与本次测量的页号和序号一致。若上下文不匹配或夹杂启动、切页信息，采集器会保留实测指标，丢弃截图并停止采集。
重新同步不增加轮数。串口异常、启动时未收到 `READY 14 390x450` 或重新同步失败都会中断采集。
按 Ctrl+C 中断采集会保留已完成的测量。关闭帧率统计时断线，已收齐的本页指标也会保留，并跳过截图。
普通采集和压测在中断或没有有效测量时均返回 `1`。已有记录会写入报告，压测 JSON 另用 `interrupted` 标明中断状态。没有记录时不写报告。
