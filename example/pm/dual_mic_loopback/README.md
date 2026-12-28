# 双 MIC ADC → DAC 功耗测试示例

源码路径: example/pm/dual_mic_loopback

### 支持的开发板

此示例可在以下开发板上运行：

- sf32lb57-core_n1

## 概述

本例通过串口控制双麦克风音频回环，对比普通 WFI 和 DeepWFI 下音频关闭（`idle`）与运行（`run`）时的整板电流。

两路 ADC 以 16 kHz、16 bit 同步采集，默认增益为 +30 dB。DMA 搬运帧数据。缓冲区预填完成后，CPU 对两路对应采样点取平均，送至单声道 DAC 输出，DAC 增益为 −9 dB。


## 硬件连接

**请断电接线，断开喇叭和功放。** 本例没有外接喇叭听音，仅使用示波器观察 DAC 输出。

### 麦克风和 DAC 引脚连线配置

| 信号 | 开发板接口 | 连接说明 |
|:---|:---|:---|
| ADC1P（PA55） | J2-12 | 接 MIC1 OUT |
| ADC2P（PA10） | J2-18 | 接 MIC2 OUT |
| DACP | J2-14 | 接示波器第一路探头 |
| DACN | J2-15 | 接示波器第二路探头 |

两个探头的地夹均接开发板 GND，使用示波器观察 DAC 输出。

![57x 接线](assets/57x.png)


### 编译和烧录

在例程 `project` 目录下执行编译命令：

```shell
scons --board=sf32lb57-core_n1 -j8
```

编译完成后，执行对应板的下载脚本：

```powershell
build_sf32lb57-core_n1_hcpu\uart_download.bat
```

按提示输入串口号即可：

```text
please input the serial port num:x
```

## 例程输出结果

上电后初始化音频设备，关闭音频 PLL 和音频模块时钟，进入 `idle` 状态，等待串口命令。

### log打印

上电后查询默认麦克风增益，串口输出示例如下：

```text
msh />audio_pm gain
MIC target: 30 dB
```

### 串口命令

| 命令 | 行为 |
|---|---|
| `audio_pm run` | 恢复音频资源并开启回环；预填后进入 `run` |
| `audio_pm off` | 停止收发并释放音频 PLL、模块时钟，回到 `idle` |
| `audio_pm gain` | 查询双麦采集增益设定值，不读取硬件 |
| `audio_pm gain 12` | 两路设为 +12 dB；接受 −60 至 +30 的整数，例如 `audio_pm gain -10` |
| `freq_scale 1` | 开启自动降频，满足条件时进入 DeepWFI |
| `freq_scale 0` | 关闭自动降频，恢复普通 WFI |

## 功耗测试步骤

1. 上电后保持普通 WFI，用 PPK2 观测记录 `idle` 电流。
2. 执行 `audio_pm run`，对着 mic 制造声音，用示波器观察 DAC 输出确认通路正常。用 PPK2 观测记录 `run` 电流。
3. 保持回环运行，执行 `freq_scale 1`，记录开启自动降频后的 `run` 电流。
4. 执行 `audio_pm off`，记录开启自动降频后的 `idle` 电流。执行 `freq_scale 0` 恢复普通 WFI。

CPU 处理任务时使用 240 MHz 运行档；进入 DeepWFI 时，HCLK 目标频率在 `idle` 下为 4 MHz，在 `run` 下为 48 MHz。

## 异常诊断

- 串口无响应：检查串口号、波特率、TX/RX 接线和共地情况。
- DAC 无输出：确认已执行 `audio_pm run`，检查两颗麦克风的供电、信号线及示波器差分设置。