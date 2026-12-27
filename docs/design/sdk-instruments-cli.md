# `sdk.py ppk` 与 `sdk.py la` 命令行工具设计

状态：已实现
日期：2026-12-27
范围：`tools/sdk_py_actions/{ppk_ext.py,la_ext.py,instruments/}`、`tests/sdk_env/test_{ppk,la}_ext.py`、`docs/source/{en,zh_CN}/app_development/sdk_cli/instruments.md`

## 1. 背景与目标

目前 PPK2（供电与功耗测量）与逻辑分析仪（抓包、协议解码、数值分析与文件导出）
只能在自动化测试框架的 pytest 用例里使用。开发与调试阶段常常需要脱离用例、
直接从命令行控制仪表：

- 用 `sdk.py ppk` 开关供电、调压、断电重启、限时测流并导出 `.csv` / `.ppk2` / `.raw`，或离线把 CSV 转为 `.ppk2`；
- 用 `sdk.py la` 探测设备、按通道/采样率/触发抓包、运行 sigrok 解码器、导出 `.kvdat` / `.sr` / `.npz` / `.vcd`，或离线分析已有 `capture.npz`。

两个命令组均同时支持两种模式：

- **本地模式（默认）**：直连本机 USB 串口/sigrok-cli，无需编写 binding 或启动 Lab Agent；
- **远程模式（`--agent-url`）**：经 Lab Agent 的 `/testbed/{id}/ppk2/*` 与 `/la/*` 路由操作共享机台上的仪表，与 `sdk.py debug` 共用同一份 debug lease 租约，避免和自动化测试冲突。

## 2. 分层与复用策略

在接入 CLI 之前，已先将分散在 `tools/lab/runner/instruments/`、
`tools/lab/agent/{ppk2,logic_analyzer}/`、`tools/lab/runner/{ppk2,ppk2_file,logic_analyzer,la_file}.py`
与 `tools/lab/la_analysis/` 的仪表代码统一收敛至平级共享包
`tools/lab/instruments/{peers,ppk2,logic_analyzer}`（提交 `0c91982db`、
`cbaf1aa46`、`7947ae985`）。`sdk.py` 扩展层只做薄 CLI 封装与双后端编排，
不改动 `tools/lab/agent/` 既有协议：

```text
tools/sdk_py_actions/
  ppk_ext.py              # sdk.py ppk CLI 入口（薄层，惰性导入）
  la_ext.py               # sdk.py la  CLI 入口（薄层，惰性导入）
  instruments/
    __init__.py           # 空包说明（零运行时导入）
    errors.py             # InstrumentCliError（映射为 exit_code=2）
    remote.py             # 跨模式参数校验、免租约 info 探测、共享 debug lease 与心跳
    ppk.py                # LocalPpkBackend / RemotePpkBackend / 统计 / 导出 / 格式化
    la.py                 # 参数解析 / LocalLaBackend / RemoteLaBackend / 分析 / 格式化
```

- **惰性导入硬约束**：`ppk_ext.py` 与 `la_ext.py` 在 `sdk.py` 每次启动时都会被加载。模块顶层不得导入 `numpy`、`pyserial` 或任何重型硬件驱动，以免可选依赖缺失拖垮整个 `sdk.py`；仅在命令真正执行时于函数内按需导入。
- **共享实现复用**（`tools/lab/instruments/`）：
  - PPK2：`lab.instruments.ppk2.backend.SerialPpk2Backend`、`lab.instruments.ppk2.base.Ppk2Options`、`lab.instruments.ppk2.file.{save_ppk2,convert_csv_to_ppk2}`、`lab.instruments.ppk2.client.Ppk2`；
  - 逻辑分析仪：`lab.instruments.logic_analyzer.base.LaOptions`、`lab.instruments.logic_analyzer.sigrok.SigrokBackend`、`lab.instruments.logic_analyzer.service.LogicAnalyzerService`、`lab.instruments.logic_analyzer.analysis.{CaptureData,capture_from_npz}`、`lab.instruments.logic_analyzer.file.{save_kvdat,save_srzip}`、`lab.instruments.logic_analyzer.client.LogicAnalyzer`；
  - Peer 仪表（供后续 `sdk.py peer` 复用）：`lab.instruments.peers`。
- **远程租约与传输复用**：
  - 租约与 URL 策略：`sdk_py_actions.debug.remote.{make_client,prepare_target,LeaseHeartbeat}` 与 `sdk_py_actions.debug.state.holder_name()`（共用 `~/.sifli/debug-leases.json`）；
  - HTTP 客户端：`lab.runner.agent_client.LabAgentClient`。
  - Lab Agent 的 `_host_gate_locked` 与 `_cleanup_locked` 已原生允许有效 debug lease 访问 `/testbed/{id}/ppk2/*` 与 `/la/*`，因此无需改动 `tools/lab/agent/` 服务端代码。

## 3. 关键行为与安全约束

1. **本地供电保持与状态诚实性**：`sdk.py ppk on|voltage|cycle|measure` 结束时只调用 `backend.close()` 释放串口，**不**调用 `power_off()`，确保 DUT 维持供电；仅 `sdk.py ppk off` 主动断电。由于 PPK2 串口 `GET_METADATA` 不返回当前开关状态，本地 `info` / `status` 将 `powered` 报告为 `unknown`（JSON 为 `null`），不虚报 `off`。
2. **远程会话与 token 清理**：
   - `info` 走免租约 `GET /testbeds` + `capabilities`；
   - 其余远程命令通过 `prepare_target` 获取/续租 debug lease（与 `sdk.py debug` 共享同一块板的固件基线检查）；
   - `measure` 走 `Ppk2.measure_for(...)` 由服务端按首帧锚定定时，不与 `_limit_watch` 竞争；
   - `measure` / `capture` 在长等待期间挂 `LeaseHeartbeat`，并在 `finally` 中调用 `close()` 释放捕获 token（主流程已有异常时只告警，不覆盖原异常）。
3. **安全与参数互斥**：
   - `--agent-url` 沿用回环地址策略，非回环地址必须显式传 `--allow-remote-debug`；
   - 远程专属参数（`--platform`、`--testbed-id`、`--ttl`、`--accept-firmware-change`、`--allow-remote-debug`）不得在本地模式静默忽略；
   - 本地专属参数（`--port`、`--driver`、`--conn`、`--sigrok-cli`、`--firmware-dir`、`--allow-kingstvis`）不得在远程模式静默忽略；
   - `--platform` 与 `--testbed-id` 互斥。
4. **初始电平严禁猜测**：`la analyze` 及 `la capture --analyze` 仅在 `capture.initial_level(ch)` 为 `0` 或 `1` 时推导 `high_first`（`0 -> True`，`1 -> False`，因为首个边沿前的电平为低时第一段区间为高电平）；缺失 `levels` 时 `duty_cycle` 返回 `None`。
5. **退出码**：沿用 `sdk.py` 约定——`0` 成功，`2` 用法错误或硬件/运行时失败（`InstrumentCliError`/`DebugError`/`LabAgentError`/`Ppk2Error`/`LogicAnalyzerError`/`LaAnalysisError`/`SdkTestError`），`10` 其他致命错误。

## 4. CLI 命令契约

### 4.1 `sdk.py ppk`

| 子命令 | 主要参数 | 说明 |
| --- | --- | --- |
| `info` | `[--port auto] [--agent-url ...] [--platform/--testbed-id] [--json]` | 探测可用端口与后端能力；远程模式免租约，本地 `powered` 报 `unknown`/`null` |
| `status` | `[--port auto] [--agent-url ...] [--json]` | 查询当前供电状态与电压；本地 `powered` 报 `unknown`/`null` |
| `on` | `[--voltage MV] [--port auto] [--agent-url ...] [--json]` | 设压（可选）并开启供电；本地退出不关电 |
| `off` | `[--port auto] [--agent-url ...] [--json]` | 关闭供电 |
| `voltage` | `MV [--port auto] [--agent-url ...] [--json]` | 设置源电压（800–5000 mV） |
| `cycle` | `[--off SECONDS] [--voltage MV] [--port auto] [--agent-url ...] [--json]` | 断电重启（默认 `off=1.0s`，上限 `30s`） |
| `measure` | `[--seconds N] [--voltage MV] [--power-on] [--name STR] [--csv PATH] [--csv-period S] [--include-logic] [--ppk2 PATH] [--raw PATH] [--json]` | 限时测流（默认 `5.0s`），输出统计与可选导出 |
| `convert` | `CSV_PATH OUT_PPK2 [--json]` | 离线将 `time_s,current_ua[,D0..D7]` CSV 转为 `.ppk2` |

### 4.2 `sdk.py la`

| 子命令 | 主要参数 | 说明 |
| --- | --- | --- |
| `info` | `[--driver kingst-la2016] [--conn STR] [--sigrok-cli PATH] [--firmware-dir PATH] [--agent-url ...] [--platform/--testbed-id] [--json]` | 扫描设备、固件状态、通道与采样率；远程模式免租约并返回 `wiring` |
| `capture` | `[--channels CH0,CH1...] [--rate 48M] [--time S \| --samples N] [--trigger CH0=rising]... [--decode uart[:k=v,...]]... [--timeout S] [--analyze] [--kvdat PATH] [--sr PATH] [--npz PATH] [--vcd PATH] [--name CH0=SIG]... [--json]` | 抓包、可选解码/分析与导出（远程自动合并 `wiring` 与 `--name` 覆盖） |
| `analyze` | `NPZ_PATH [--channel CH]... [--kvdat PATH] [--sr PATH] [--name CH0=SIG]... [--json]` | 离线纯标准库分析 `capture.npz`，可选导出 `.kvdat`/`.sr` |

## 5. 验证与反向验证

- **宿主机单元测试**（零硬件依赖，使用 fake backend 与本地回环 stub HTTP server）：
  - `tests/sdk_env/test_ppk_ext.py`
  - `tests/sdk_env/test_la_ext.py`
  - 隔离进程 `python -I` 探针验证 `ppk_ext` / `la_ext` 在屏蔽 `numpy`（以及 `ppk_ext` 屏蔽 `serial`）时仍可正常导入。
- **反向验证**（必须确认变红并恢复）：
  1. `LocalPpkBackend.power_on` 退出时误调 `power_off()`；
  2. `RemotePpkBackend.measure` 移除 `finally` 中的 `ppk.close()`；
  3. `la.analyze_capture_data` 反转 `high_first` 推导；
  4. `RemoteLaBackend.capture` 移除 `finally` 中的 `analyzer.close()`；
  5. `ppk_ext.py` 顶层加入 `import numpy`；
  6. `RemoteLaBackend.capture` 移除 `effective_names.update(analyzer.wiring())`；
  7. `LocalPpkBackend.status` 将 `powered` 改回 `False`；
  8. `RemotePpkBackend.measure` 恢复本地 `sleep` + `/stop` 竞争路径。
- **CLI 冒烟**：`sdk.py --help`、`sdk.py ppk --help/cycle --help/info`、`sdk.py la --help/info`。

## 6. 后续演进

`tools/lab/instruments/{peers,ppk2,logic_analyzer}` 的目录收敛已完成。后续可在此基础上按相同的本地/远程双后端模式新增 `sdk.py peer`，复用 `lab.instruments.peers` 手动控制 `bt_peer` / `wifi_peer` 陪测板。
