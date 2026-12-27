# ppk 与 la 命令行工具

`sdk.py ppk` 与 `sdk.py la` 用于在脱离 pytest 测试用例的情况下，直接从命令行
控制 Nordic PPK2 功耗仪与兼容 sigrok 的逻辑分析仪。两者沿用与
[`sdk.py debug`](debug.md) 相同的双后端模型：

- **本地模式（默认）**：直连本机 USB 硬件，无需配置 binding 或启动 Lab Agent。
- **远程模式（`--agent-url`）**：经 Lab Agent 路由操作共享机台上的仪表，与
  `sdk.py debug` 共用同一份 debug lease 租约（`~/.sifli/debug-leases.json`）
  与 URL 安全策略，避免与自动化测试争用硬件。

退出码沿用 `sdk.py` 约定：`0` 成功，`2` 用法错误或硬件/运行时失败，`10` 其他致命错误。

## 1. 通用远程选项

远程命令接受以下选项（`info` 不获取租约，因此不含 `--ttl` 与
`--accept-firmware-change`；离线子命令 `ppk convert`、`la analyze`
不接受任何远程选项）：

| 选项 | 作用 |
| --- | --- |
| `--agent-url URL` | Lab Agent 基础 URL |
| `-p, --platform NAME` | 选择匹配 `NAME` 的空闲 testbed（与 `--testbed-id` 互斥） |
| `--testbed-id ID` | 精确指定 testbed ID（与 `--platform` 互斥） |
| `--ttl SECONDS` | debug lease 租期秒数（默认 `1800`） |
| `--accept-firmware-change` | 接受租用板卡上的固件变化 |
| `--allow-remote-debug` | 允许使用非回环地址的 `--agent-url` |

远程专属选项在本地模式下会被拒绝，本地专属选项（`--port`、`--driver`、`--conn`、
`--sigrok-cli`、`--firmware-dir`、`--allow-kingstvis`）在使用 `--agent-url`
时同样会被拒绝。

## 2. `sdk.py ppk`

| 子命令 | 作用 |
| --- | --- |
| `info` | 探测 PPK2 端口与能力（远程模式不获取租约） |
| `status` | 查看供电状态与当前电压 |
| `on [--voltage MV]` | 可选设压（`800`–`5000` mV）并开启供电 |
| `off` | 关闭供电 |
| `voltage MV` | 设置源电压（`800`–`5000` mV） |
| `cycle [--off S] [--voltage MV]` | 断电重启 DUT（默认断电 `1.0` s，上限 `30` s） |
| `measure [options]` | 采集电流、输出统计并可选导出文件 |
| `convert CSV OUT_PPK2` | 离线将 `time_s,current_ua[,D0..D7]` CSV 转为 `.ppk2` |

在本地模式下，`on`、`voltage`、`cycle`、`measure` 退出时只关闭串口句柄，
**不会**自动断电；只有显式执行 `sdk.py ppk off` 才会关闭供电。由于 PPK2 串口
元数据不返回当前供电开关状态，本地 `info` 与 `status` 将 `powered` 报告为
`unknown`（`--json` 中为 `null`）。

### `sdk.py ppk measure`

```bash
# 本地采集 5 秒，导出 CSV（含 D0..D7）与 Power Profiler 会话
sdk.py ppk measure --seconds 5 --voltage 3300 --power-on \
    --csv idle.csv --include-logic --ppk2 idle.ppk2

# 远程采集 Lab Agent 机台上的电流
sdk.py ppk measure --agent-url http://127.0.0.1:8760 -p sf32lb52-lcd_n16r8 \
    --seconds 3 --json
```

常用选项：`--seconds`（默认 `5.0`）、`--voltage`、`--power-on`、`--name`、
`--csv`、`--csv-period`（默认 `0.001` s）、`--include-logic`、`--ppk2`、
`--raw`（小端 float32 微安数组）、`--port`（本地，默认 `auto`）、`--json`。

统计指标包含 `mean_ua`、`min_ua`、`max_ua`、`p50_ua`、`p95_ua`（本地）、
`p99_ua`、`rms_ua`、`charge_uah`、`energy_uwh` 与 `dropped`。

## 3. `sdk.py la`

| 子命令 | 作用 |
| --- | --- |
| `info` | 扫描 sigrok 设备、固件状态、通道与采样率（远程不获取租约，并输出 `wiring`） |
| `capture [options]` | 启动抓包、等待结束，可选解码、分析并导出 |
| `analyze NPZ [options]` | 离线分析 `capture.npz`（不依赖 `numpy`），可选导出 `.kvdat` / `.sr` |

### `sdk.py la capture`

```bash
# 本地抓取 PWM 并分析、导出 Kingst VIS 文件
sdk.py la capture --channels CH0,CH1 --rate 48M --time 0.1 \
    --trigger CH0=rising --analyze --kvdat pwm.kvdat --name CH0=PWM

# 远程抓取并做 UART 解码
sdk.py la capture --agent-url http://127.0.0.1:8760 --testbed-id tb_01 \
    --channels CH0 --rate 1M --samples 50000 \
    --decode uart:rx=CH0,baudrate=115200 --sr uart.sr
```

常用选项：

- `--channels`（必填，支持逗号分隔或重复传入）；
- `--rate`（支持 `48M`、`1MHz`、`500k`、`1000000`，默认 `48M`）；
- `--time SECONDS` 或 `--samples COUNT`（互斥，二选一）；
- `--trigger CH=rising|falling|low|high`（可重复）；
- `--decode DECODER[:k=v,...]`（可重复）；
- `--timeout SECONDS`；
- `--analyze`（边沿数、初始电平、频率、最小/中位/最大周期、占空比）；
- `--kvdat PATH`、`--sr PATH`、`--npz PATH`、`--vcd PATH`；
- `--name CH=SIGNAL`（通道标签覆盖；远程模式下会叠加在 binding 的 `wiring` 之上）；
- 本地专属：`--driver`（默认 `kingst-la2016`）、`--conn`、`--sigrok-cli`、
  `--firmware-dir`、`--allow-kingstvis`。

### `sdk.py la analyze`

```bash
sdk.py la analyze capture.npz --channel CH0 --kvdat out.kvdat --sr out.sr --json
```

占空比计算严格根据 `initial_level` 推导 `high_first`（`0` 表示首段边沿区间为高电平，
`1` 表示低电平）。若存档缺少 `levels` 字段，`duty_cycle` 返回 `null`（文本输出为 `n/a`），
不会猜测初始电平。
