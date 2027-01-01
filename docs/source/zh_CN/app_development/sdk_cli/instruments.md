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
`--accept-firmware-change`；离线子命令 `ppk convert`、`ppk analyze`、
`ppk plot`、`ppk compare`、`la analyze` 不接受任何远程选项）：

| 选项 | 作用 |
| --- | --- |
| `--agent-url URL` | Lab Agent 基础 URL |
| `-p, --platform NAME` | 选择匹配 `NAME` 的空闲 testbed（与 `--testbed-id` 互斥） |
| `--testbed-id ID` | 精确指定 testbed ID（与 `--platform` 互斥） |
| `--ttl SECONDS` | debug lease 租期秒数（默认 `1800`） |
| `--accept-firmware-change` | 接受租用板卡上的固件变化 |
| `--allow-remote-debug` | 允许使用非回环地址的 `--agent-url` |

远程专属选项在本地模式下会被拒绝，本地专属选项（`--port`、`--session`、
`--driver`、`--conn`、`--sigrok-cli`、`--firmware-dir`、`--allow-kingstvis`）
在使用 `--agent-url` 时同样会被拒绝（`off --close` 亦仅适用于本地，与
`--agent-url` 同用会被拒绝）。

## 2. `sdk.py ppk`

### 持久化会话（仅本地）

| 子命令 | 作用 |
| --- | --- |
| `session open [options]` | 启动本地后台持久化 PPK2 会话守护进程 |
| `session list [--json]` | 列出本地记录的 PPK2 会话 |
| `session status [--session ID]` | 查询会话状态、供电状态与当前录制信息 |
| `session close [--session ID] [--power-off \| --keep-power]` | 关闭本地会话守护进程 |

`session open` 支持 `--port`、`--voltage`、`--power-on`、
`--on-exit [power-off|keep]`（默认 `power-off`）、`--idle-timeout`（默认
`1800` s）、`--name` 与 `--json`。

本地 `on` 与 `off` 采用保活生命周期：

- 当前无活动会话时运行 `sdk.py ppk on`，会自动拉起**隐式**后台会话
  （`origin="implicit"`），供后续命令复用已打开的串口句柄与供电状态。隐式会话
  固定使用 `on_exit="power-off"` 与默认 `1800` s 空闲超时，无请求且未录制满
  30 分钟会自动关闭并**给 DUT 断电**；如需持续供电，请先用显式会话开启：
  `sdk.py ppk session open --voltage 3300 --power-on --on-exit keep`。
- 运行 `sdk.py ppk off` 会断电**并自动关闭**隐式会话；通过 `session open`
  打开的**显式**会话在 `ppk off` 后保持开启，除非传入 `--close`（或执行
  `session close`）。
- 若当前无活动会话，由于 PPK2 串口元数据不返回供电开关状态，本地 `info` 与
  `status` 将 `powered` 报告为 `unknown`（`--json` 中为 `null`）。

> **安全提示（Windows / 共享主机）：** 本地会话目录
> （`SIFLI_PPK_SESSION_DIR`，默认 `~/.sifli/ppk-sessions`）保存回环 IPC bearer
> token，远程捕获状态文件（`SIFLI_PPK_REMOTE_STATE`，默认
> `~/.sifli/ppk-remote-captures.json`）保存远程 capture token。请将两者保持在
> 当前用户私有目录下；切勿指向 Windows 多用户共享目录（POSIX `0700`/`0600`
> 权限位不会强制施加 NTFS ACL）。

### 供电、探针与采集

| 子命令 | 作用 |
| --- | --- |
| `info` | 探测 PPK2 端口与能力（远程模式不获取租约） |
| `status` | 查看供电状态、当前电压与录制状态 |
| `on [--voltage MV]` | 可选设压（`800`–`5000` mV）并开启供电 |
| `off [--close]` | 关闭供电（`--close` 可同时关闭显式本地会话） |
| `voltage MV` | 设置源电压（`800`–`5000` mV） |
| `cycle [--off S] [--voltage MV]` | 断电重启 DUT（默认断电 `1.0` s，上限 `30` s） |
| `probe [options]` | 运行短时负载/活动自检（`--strict` 在非 `ok` 时退出码 `2`） |
| `measure [options]` | 采集电流、输出统计并可选导出文件 |
| `start [--name NAME] [--max-seconds S]` | 启动手动分段采集；`--name` 指定保存文件名前缀 |
| `mark --name LABEL [--note TEXT]` | 在当前采集上记录带时间戳的标注 |
| `stop [--save DIR] [options]` | 停止当前采集（**不切换供电**）；传入 `--save` 时导出 `<DIR>/<name>.*`，否则仅返回统计并丢弃样本 |

### 离线分析、绘图与对比

| 子命令 | 作用 |
| --- | --- |
| `convert CSV_PATH OUT_PATH` | 离线将 `time_s,current_ua[,D0..D7]` CSV 转为 `.ppk2` |
| `analyze TRACE_PATH [options]` | 离线分析 `.ppk2`、`.csv` 或 `.raw`（统计、事件、毛刺、标注） |
| `plot TRACE_PATH [options]` | 离线将 `.ppk2`、`.csv` 或 `.raw` 渲染为 PNG 或图包（Pillow + numpy） |
| `compare FILES... [options]` | 离线对比两个及以上汇总 `.json`、`.ppk2` 或 `.csv`（不支持 `.raw`） |

### `sdk.py ppk probe`

```bash
sdk.py ppk probe --seconds 3 --min-ua 2 --strict --json
```

选项：`--seconds`（默认 `3.0`）、`--min-ua`、`--max-ua`、`--threshold-ua`
（默认 `100`）、`--merge-gap-ms`（默认 `1.0`）、`--expect-pulses`、`--strict`、
`--port`、`--session`、`--json` 及通用远程选项。

### `sdk.py ppk measure`

```bash
# 本地采集 5 秒，带 settle、skip-first 与默认导出包
sdk.py ppk measure --name idle --seconds 5 --voltage 3300 --power-on \
    --settle 0.5 --skip-first 0.5 --save ./captures --raw-export

# 显式路径导出（本地有/无活动会话均可使用）
sdk.py ppk measure --seconds 5 --csv idle.csv --include-logic --ppk2 idle.ppk2

# 数字通道 D0 边沿触发采集
sdk.py ppk measure --trigger D0 --edge rising \
    --pre-trigger-ms 5 --post-trigger-ms 20 --trigger-timeout 10 --repeat 1

# 远程采集 Lab Agent 机台上的电流
sdk.py ppk measure --agent-url http://127.0.0.1:8760 -p sf32lb52-lcd_n16r8 \
    --seconds 3 --json
```

常用选项：

- 采集控制：`--seconds`（默认 `5.0`）、`--voltage`、`--power-on`、`--name`、
  `--settle`、`--skip-first`（仅从有效统计中剔除，导出文件保留全部样本；不可与
  触发选项同用）；
- 导出：`--save DIR`（写入 `<name>.ppk2`、`<name>.json`、`<name>.csv`；加
  `--raw-export` / `--raw-flag` 追加 `<name>.raw`；与 `--csv`、`--ppk2`、
  `--raw PATH` 互斥）、`--formats`（默认 `ppk2,json,csv`）、`--csv`、
  `--csv-period`（默认 `0.001` s）、`--include-logic`、`--ppk2`、
  `--raw PATH`、`--meta-kv KEY=VALUE`（可重复）；
- 触发：`--trigger-current-ua`、`--trigger D0..D7`（互斥）、
  `--edge [rising|falling|both]`（默认 `rising`）、
  `--trigger-hysteresis-ua`（默认 `0`；`> 0` 仅本地支持）、`--pre-trigger-ms`（默认
  `5.0`）、`--post-trigger-ms`（默认 `20.0`）、`--trigger-timeout`（默认
  `10.0`）、`--repeat`（默认 `1`）。本地模式报告
  `trigger_mode: "host_streaming"`；远程模式报告
  `trigger_mode: "offline_window"`（采集完成后离线截窗）；
- 目标与输出：`--port`（本地，默认 `auto`）、`--session`（本地）、`--json`
  及通用远程选项。

统计指标包含 `mean_ua`、`min_ua`、`max_ua`、`p50_ua`、`p95_ua`（普通远程采集不含）、
`p99_ua`、`rms_ua`、`charge_uc`（普通远程采集不含）、`charge_uah`、`energy_uj`
（普通远程采集不含）、`energy_uwh` 与 `dropped`。

### 分段采集（`start` / `mark` / `stop`）

```bash
sdk.py ppk session open --voltage 3300 --power-on
sdk.py ppk start --name gpio_adv --max-seconds 600
sdk.py ppk mark --name connected --note "BLE link up"
sdk.py ppk stop --save ./captures --raw --json
sdk.py ppk session close --power-off
```

- `start --name NAME` 指定输出文件名前缀（默认 `measure`）；`--max-seconds`
  设置安全上限（本地默认 `600`，远程省略时默认取机台 `max_capture_s`
  且不超过 `600`；机台侧 `max_capture_s` 上限为 `3600` s，配合分块异步
  落盘及 `max_spool_mb`/`max_artifact_mb` 配额）。本地与远程摘要统计在
  超过 2,000,000 样本时，分位数均自动切换至有符号对数直方图（`|x| >= 10 uA`
  时相对误差 `< 0.05%`），100 kHz 原始/`logic`/`.ppk2` 导出保持无损。
  本地模式下需先有活动会话（`session open` 或 `ppk on`）。
- `mark` 必填 `--name LABEL`，可选 `--note TEXT`。
- `stop` 仅停止采样、**不改变供电状态**。传入 `--save DIR` 时使用 `start`
  指定的名称导出到 `DIR`（默认 `<name>.ppk2`、`<name>.json`、`<name>.csv`，
  加 `--raw` 追加 `<name>.raw`）；省略 `--save DIR` 时仅返回统计并立即清理
  采集数据，后续无法再补存。还支持 `--formats`、`--csv-period`、
  `--include-logic`、`--meta-kv`、`--session`、`--json` 及通用远程选项。
- 注意：`measure` 中 `--raw PATH` 接收文件路径，配合 `--save DIR` 导出 `.raw`
  需用 `--raw-export`（别名 `--raw-flag`）；`stop` 中 `--raw` 为布尔开关。

### 离线 `analyze`、`plot` 与 `compare`

```bash
sdk.py ppk analyze ./captures/gpio_adv.ppk2 --events --detect-spikes \
    --filter-spikes --events-csv events.csv --label-channel D0=gpio --json

sdk.py ppk plot ./captures/gpio_adv.ppk2 --output gpio_adv.png \
    --events --digital D0 --yscale log --width 1400 --height 600

sdk.py ppk compare ./captures/idle.json ./captures/gpio_adv.json \
    --output compare.csv --ref-voltage 3300
```

- `analyze` 选项：`--from`、`--to`、`--voltage`、`--ref-voltage`、
  `--sample-rate`（`.raw` 必填）、`--dtype`（默认 `f32`）、`--unit`
  （`na`/`ua`/`ma`/`a`，默认 `ua`）、`--meta`（默认读取同目录 `<stem>.json`）、
  `--events`、`--threshold-ua`（默认 `100`）、`--low-threshold-ua`、
  `--merge-gap-ms`（默认 `1.0`）、`--min-width-ms`（默认 `0`）、
  `--adaptive-offset-ua`、`--events-csv`、`--detect-spikes`、
  `--spike-threshold-ma`（默认 `100`）、`--filter-spikes`、`--label-channel`
  （可重复，如 `D0=gpio`）、`--json`。当电压未知时，`voltage_known` 为 `false`，
  `energy_uj`/`energy_uwh` 为 `null`。
- `plot` 选项：`--output PNG` 或 `--bundle DIR`（至少指定其一）、`--from`、
  `--to`、`--voltage`、`--sample-rate`、`--dtype`、`--unit`、`--meta`、
  `--events`、`--threshold-ua`、`--merge-gap-ms`、`--yscale [linear|log]`、
  `--digital D0,D1`、`--width`（默认 `1400`，上限 `8192`）、`--height`（默认
  `600`，上限 `8192`）、`--json`。
- `compare` 选项：`--output CSV`、`--ref-voltage`、`--json`。接受 `.json`、
  `.ppk2` 或 `.csv` 输入（`.raw` 请先用 `analyze` 处理）。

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
