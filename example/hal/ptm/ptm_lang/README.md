# PTM Language Example

源码路径: example/hal/ptm/ptm_lang

## 概述

本例程由 HCPU 在并行任务机（PTM）上依次运行四个 [PTM 语言](/hal/ptm_lang.md)程序。`src/SConscript` 对每个程序调用一次 `env.PtmProgram()`，`src/main.c` 调用生成的装载函数，再通过 HAL 读回结果。

## 用法

按[快速入门](/quickstart/get-started.md)安装 SDK。在 SDK 根目录下，Linux 或 macOS 执行 `source ./export.sh`，Windows PowerShell 执行 `. .\export.ps1`。

## 支持的开发板

本例程适用于 SF32LB57x 的 HCPU。

- `sf32lb57-lcd_n16r16_dpi`（已上板验证）
- `sf32lb57-lcd_n16r16_qspi`、`sf32lb57-lcd_n16r8_dpi`（仅验证编译）

### 硬件需求

通过 USB 串口连接开发板。程序只使用 PTM 寄存器和 HPSYS 片上 RAM，无需外接器件。使用 PTM HAL 时请保持 DPI 无显存屏驱动关闭。

### 配置项目

例程使用默认配置即可。如需查看配置，在 `example/hal/ptm/ptm_lang/project` 下执行 `sdk.py menuconfig --board=sf32lb57-lcd_n16r16_dpi`。

### 编译和烧录

从 SDK 根目录开始，执行以下命令编译和烧录。请将 `COM5` 替换为实际串口。

```bash
cd example/hal/ptm/ptm_lang/project
scons --board=sf32lb57-lcd_n16r16_dpi -j8
sdk.py flash -d build_sf32lb57-lcd_n16r16_dpi_hcpu -p COM5
```

Windows 下也可运行 `build_sf32lb57-lcd_n16r16_dpi_hcpu\uart_download.bat` 并选择串口。

每个程序的 `.ptm.c`、`.ptm.h` 和指令清单 `.ptm.lst` 都在 `build_sf32lb57-lcd_n16r16_dpi_hcpu/src/ptmc/` 下。修改 `.ptm` 文件后，先执行一次普通编译再生成 IDE 工程。

## 示例输出

打开串口终端并复位开发板。RAM 编号和每圈实测拍数可能不同，请确认输出中包含 `at least` 且以下四项结果一致。

```text
PTM example: programs written in the PTM language

[1] count.ptm: a counting loop on any core
    completed: total = 130

[2] pace.ptm: a count down at a fixed pace on core 1
    completed: left = 0, rounds = 5

[3] steps.ptm: wide constants, a comparison and repeat on any core
    completed: value = 899780, hits = 6

[4] checksum.ptm: a checksum again every round, from RAM on any core
    from RAM0, a round takes 244 cycles: at least the 130 of the listing
    stopped: sum = 0x2000

done
```

## 示例解析

| 源文件 | 观察要点 |
| --- | --- |
| `src/count.ptm` | `total` 初值为 100，循环调用 `bump` 10 次，每次加 3。 |
| `src/pace.ptm` | 核 1 从 5 倒数，每圈 6 拍，包含 `static_assert` 之后的回跳。 |
| `src/steps.ptm` | `repeat` 从 5000 开始累加 12 次 `0x12345`，其中 6 次结果超过 `0x80000`。 |
| `src/checksum.ptm` | 每圈累加 8 个字并保存结果的低 16 位。清单显示 TCM 占 4 个字，RAM 占 21 个字，每圈至少 130 拍。 |

前三个程序会自行结束，主程序用 `HAL_PTM_CoreWaitDone()` 等待完成。校验和程序在 RAM 中持续运行，应先调用 `HAL_PTM_CoreStop()` 再调用 `HAL_PTM_CoreDeInit()`，否则可能影响整个 PTM 从 RAM 取指。

如只需检查源文件或查看指令，在 `example/hal/ptm/ptm_lang` 下执行以下命令即可。

```bash
sdk.py ptm check src/pace.ptm
sdk.py ptm build src/count.ptm -o out
```

配置好自动测试环境后，可在 SDK 根目录执行以下命令进行示例上板验证。

```bash
sdk.py test run -T example/hal/ptm/ptm_lang -p sf32lb57-lcd_n16r16_dpi -t ptm_lang.boot
```

### 硬件探针工程（`probe/`）

同级 `probe/` 目录包含独立的硬件探针工程，用于实测 SF32LB57x PTM 指令拍数、ALU 与半寄存器行为、FIFO 阈值以及 RAM 取指特性，以校核 `ptmc` 机器模型。手动编译命令如下：

```bash
cd example/hal/ptm/ptm_lang/probe/project
scons --board=sf32lb57-lcd_n16r16_dpi -j8
```

探针串口输出由 `sdk.py test run -T example/hal/ptm/ptm_lang -p sf32lb57-lcd_n16r16_dpi -t ptm_lang.probe` 自动校验。

## 异常诊断

| 串口输出 | 排查方法 |
| --- | --- |
| `CoreInit failed` | 为 `pace.ptm` 释放核 1，或去掉 `on core 1`。 |
| `load failed` | 检查核是否仍在运行、TCM 窗口是否重叠、缓冲区是否在 HPSYS 片上 RAM 内。 |
| `the task did not complete` | 检查核是否报错、循环能否在 1000 ms 内退出。 |
| `total = 30` | 在装载后、启动前调用 `HAL_PTM_CoreSetReg()` 写入初值。 |
| `fewer than` | 核对 `main.c` 中的 `CHECKSUM_ROUND_CYCLES` 与 `checksum.ptm.lst` 中的拍数下界。 |
| `no round` | 检查表地址和核状态。若曾在 RAM 程序运行时直接复位 PTM 核，请复位芯片。 |

## 参考文档

- [PTM 语言](/hal/ptm_lang.md)
- [PTM HAL](/hal/ptm.md)
- UM5701 第 18 章（PTM）
