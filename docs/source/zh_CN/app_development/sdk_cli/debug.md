# debug 命令行工具

`sdk.py debug` 把实验台上临时编写的脚本固化下来：抓一段串口日志、列出串口、
确认 J-Link 探针能否连接、检查 binding 文件的接线。它不需要 testcase、不需要构建、
不需要烧录。默认直接操作本机硬件；带 `--agent-url` 时交给 Lab Agent 执行，并在板上
持有调试租约。

```bash
sdk.py debug --help
sdk.py debug <command> --help
```

## 1. 命令概览

| 命令 | 作用 | 是否操作硬件 |
| --- | --- | --- |
| `ports` | 列出串口，可逐路尝试打开 | 只读；`--open-check` 会短暂打开端口 |
| `console` | 采集一路 console，可发送命令 | 会；`--send` 会写入目标 |
| `probe` | 列出 J-Link 探针、连接并执行检查命令 | 会；`--halt`/`--reset` 改变目标状态 |
| `binding` | 列出 binding（或 agent）的 console，可检查能否打开 | 只读；`--open` 会短暂打开端口 |
| `status` | 显示已记录的调试租约与 agent 报告的固件 | 只读 |
| `release` | 交还调试租约 | 会；释放板子 |

退出码与 `sdk.py` 其余命令一致：`0` 成功，`2` 用法错误或硬件/运行失败（端口被占用、
找不到探针、板子不可用、固件不匹配），`10` 为其他致命错误。

## 2. `sdk.py debug ports`

```bash
sdk.py debug ports [--open-check] [--baud 1000000] [--json]
```

列出每个串口的 `device`、`description`、`hwid`（VID/PID/序列号）。
`--open-check` 逐个打开再关闭，报告 busy 或权限错误；某个端口失败不会中断其余端口，
但只要有失败，打印完报告后以退出码 2 结束（`--json` 仍会完整打印且保持可解析）。
`--json` 输出：

```json
{"ports": [{"device": "COM7", "description": "...", "hwid": "...",
            "open": true, "error": null}]}
```

未带 `--open-check` 时 `open` 与 `error` 为 `null`。

带 `--agent-url` 时列出 agent 机器的串口。此时 `--open-check` 没有 agent 级含义：
需要 `--platform` 或 `--testbed-id`，先取租约再调 `/debug/open-check`，打开所选板子的
console 端口。其 `--json` 输出 testbed 与各路 console：

```json
{"agent_url": "...", "testbed": "bench_01",
 "consoles": [{"console": "dut", "port": "COM6", "ok": true,
               "error": null, "already_open": false}]}
```

## 3. `sdk.py debug console`

```bash
sdk.py debug console COM7 [--baud 1000000] [--seconds 20] [--timestamp]
                          [--out FILE] [--raw] [--dtr/--no-dtr] [--rts/--no-rts]
                          [--send TEXT --delay SECONDS]...
```

打开 `PORT` 并采集 `--seconds` 秒，或按 Ctrl-C 结束；退出时一定关闭端口。
默认按 UTF-8 文本输出，非法字节以替换符显示；`--raw` 原样写出收到的字节；
`--timestamp` 给每行加上相对采集起点的秒数；`--out FILE` 同时把显示的内容写入文件。

`--send` 可重复。每条命令后跟 CRLF 发送，然后继续采集 `--delay` 秒（默认 `1.0`）
再发下一条。若 `--seconds` 到期时仍有命令未发送，命令会提示未发送的数量并以退出码 2
结束，不把不完整的交互当作成功。便于在一次调用里完成一问一答：

```bash
sdk.py debug console COM6 --send "version" --send "help" --delay 1.5 --seconds 10
```

DTR/RTS 默认不显式驱动；需要时用 `--dtr`、`--no-dtr`、`--rts`、`--no-rts` 指定。
打开端口时驱动自身的默认状态仍然生效。端口打不开时错误信息包含端口名、波特率和
底层原因，退出码为 2。

带 `--agent-url` 时 `PORT` 是 console 名字（`dut`、`lcpu` 等），不是设备名：
端口和波特率由 agent 从板子的 binding 读取。因此 `--raw`、`--dtr/--rts` 和非默认
`--baud` 在远程模式会被拒绝。`--send` 会写入目标，需要 `--allow-destructive`
（agent 侧也要打开）。退出时总会关闭流；若上一次客户端被强杀未关闭，第一次读取可能
重放 agent 仍保留的旧日志。

## 4. `sdk.py debug probe`

```bash
sdk.py debug probe [--list] [--connect] [--device SF32LB58X] [--speed 4000]
                   [--serial SN] [--jlink-exe PATH]
                   [--halt] [--regs] [--read ADDR:LEN]... [--reset]
                   [--script FILE]
```

- `--list` 打印 J-Link commander 报告的探针列表（`ShowEmuList`），不需要 `--device`。
- `--connect` 建立连接并打印 J-Link 报告的核信息。
- `--regs` 打印核寄存器。
- `--read ADDR:LEN` 读取 `ADDR` 处的内存；`LEN` 为字节数（生成 `mem32` 时向上取整为
  32 位字）。地址与长度默认十进制，十六进制需加 `0x` 前缀。可重复。单次最多读取
  1 MiB，且 `ADDR + LEN` 不得越过 `0x100000000`；超出的请求按用法错误拒绝，避免
  误输入让探针执行一次极耗时的读取。
- `--script FILE` 原样执行一份 `.jlink` 命令文件。脚本可能复位、暂停或烧写目标，属于
  会改变状态的逃生通道，不能与 `--connect`、`--halt`、`--regs`、`--read`、`--reset`
  组合。

`--halt` 与 `--reset` 会改变目标状态，绝不隐含：只带 `--connect` 或 `--read` 时只做观测。
`--reset` 复位后让内核继续运行；本地同时给出 `--halt` 时复位后保持暂停（远程不支持该
组合，见下文）。读取使用 J-Link 的
`mem32`，内核保持运行；需要一致的快照时请加 `--halt`。探针默认从 `PATH`/常见 SEGGER
安装目录查找，可用 `--jlink-exe` 指定；多探针时用 `--serial` 选择。

找不到探针或连接失败时，打印 J-Link 输出的尾部并以退出码 2 退出。

`--jlink-exe`、`--serial` 与 `--script` 仅本地可用。带 `--agent-url` 时 `--list`
不需要租约，`connect`/`regs`/`read` 需要租约；`--halt`/`--reset` 还需要
`--allow-destructive`。远程 `--script` 会被明确拒绝而不是假装执行：脚本文件必须
存在于 agent 机器上。远程 `--serial` 同样会被拒绝：agent 只驱动其板子 `jlink`
块声明的那支探针，客户端没有可选择的余地。远程 `--reset` 一律让内核继续运行；`--halt --reset` 在远程会被拒绝，因为 agent 的
reset 以 `g` 结束，复位后暂停的现场无法保留。该组合请在本地执行。
`--read` 在本地和远程打印相同的地址/字布局。

## 5. `sdk.py debug binding`

```bash
sdk.py debug binding --file PATH [--open] [--json]
```

用与 Lab Agent 相同的 `parse_binding` 解析 lab/binding 文件，列出每个 testbed 的
主 console（`dut`）和 `consoles:` 条目（name、port、baud）。`--open` 逐路打开/关闭
console 端口并报告失败。它不联系 Lab Agent、不分配任何资源，用于快速回答
“这个文件的接线对吗”。

第一阶段只支持**字面** COM/设备名（`COM7`、`/dev/ttyACM0`）。CH342 的 `serial-A`
这类串口描述符会明确报错而不是猜测；请使用 `sdk.py debug ports` 列出的字面端口。

`--json` 输出：

```json
{"file": "...", "ok": true, "errors": [],
 "testbeds": [{"id": "...", "platform": "...",
               "consoles": [{"name": "dut", "port": "COM6", "baud": 1000000,
                             "literal": true}]}]}
```

端口是描述符或打开失败时，命令以退出码 2 结束。

带 `--agent-url` 时 `binding` 改为查询 agent 的 `/testbeds`，打印每块板子的 id、
platform、console、busy/holder、调试租约和最近烧录的固件。`--file` 与 `--agent-url`
互斥。`--open` 会对选中的 testbed（或唯一列出的那块）取租约并调用 agent 的
open-check。

## 6. 远程模式（Lab Agent）

```bash
sdk.py debug <command> --agent-url http://127.0.0.1:8760 \
                       [--platform NAME | --testbed-id ID] \
                       [--ttl SECONDS] [--allow-destructive] \
                       [--allow-remote-debug] [--accept-firmware-change]
```

远程命令让 Lab Agent 操作硬件：串口和探针都在 agent 机器上，CLI 只负责选择、租约与
输出。

### 选择 testbed

- `--testbed-id ID` 精确指定板子。
- `--platform NAME` 逐字匹配 platform（与 `sdk.py test run -p` 同一规则），取第一块
  空闲板。若本 holder 在该 agent 上已有租约记录，则优先选记录过的那块空闲板，这样重复
  的 `--platform` 命令不会漂到另一块板、在那里重建固件基线。
- 两者互斥：一个按名字选，一个精确钉板。
- 被测试占用（`busy`）或被其他调试客户端的租约占用的板子绝不会被拿走；没有空闲板时
  命令失败，并列出每个候选及其持有者。
- 逐板命令通常必须给 `--testbed-id` 或 `--platform`；agent 只列出一块板时，
  `binding --open` 可以两者都不给。`ports`（列表）和 `probe --list` 是 agent 级
  操作，不需要。

### 调试租约与状态文件

逐板命令先取**调试租约**（`POST /debug/lease`），每条逐板命令续期
（`POST /debug/renew`）。租约有效期间：

- 测试运行无法分配或烧录该板，第二个调试客户端也拿不到（agent 返回 409，并给出
  持有者与剩余时间）；
- 租约在 `--ttl` 秒（默认 1800，agent 上限 8 小时）后自动过期，忘记释放不会永久占板；
- 采集时长超过 TTL 时由后台心跳续期，初始 TTL 也会自动覆盖 `--seconds`。

暂无 `debug hold` 命令：长时间暂停时，在 TTL 到期前执行会获取/续租该板租约的逐板命令
（`console`、逐板 `probe` 操作、`binding --open`、`ports --open-check`）即可续期；
`status`、普通 `ports` 列表和 `probe --list` 不会续租。也可以直接给更大的 `--ttl`。

CLI 在 `~/.sifli/debug-leases.json`（Windows `%USERPROFILE%\.sifli\debug-leases.json`）
记录 `(agent_url, testbed, holder, expected_program, expires_at)`。holder 为
`user@host`，跨进程稳定（可用 `SIFLI_DEBUG_HOLDER` 覆盖），这样下一条命令能续上自己的
租约，而不是和状态文件里的旧记录冲突。

文件里任一非法记录都会报错而不是被跳过。需要读取租约状态的命令——逐板命令、
`binding --open`、`status`、`release`——都会失败，并给出文件路径、记录 key 和原因，
直到修复或删除该文件；本地命令、普通 `ports` 列表和 `probe --list` 从不读取该文件。
删除文件会丢弃已记录的固件基线。

正常退出时租约保留：`sdk.py debug` 退出后租约保留到 TTL，便于暂停后回来继续；
`sdk.py debug release` 才显式交还板子。例外是固件不匹配被拒绝时：此时会尽力尝试
释放租约，避免一个不会继续执行的会话一直占着板子。

### 固件身份校验

`/testbeds` 报告 agent 最近一次烧录的固件
（`program: {token, sha256, time, source}`，未知时为 `null`）。首次取租约时把它记为
期望镜像，后续命令比对**租约响应**里的镜像（而不是可能过期的早期列表）：

- 两侧都有内容哈希时比哈希，否则两侧都有 token 时比 token——继续；
- 不同——**拒绝执行**并打印当前/期望；`--accept-firmware-change` 接受现状并更新期望；
- 记录既无哈希也无 token，或两侧身份种类不同（一侧哈希、一侧 token）无法比较——警告并
  以已知一侧（或当前记录）作为新基线，不声称相同；
- 未知（`null`）——警告但继续，不假装确定。

`--reflash <build_dir>`（按保存的镜像重新烧录并再次校验）属于后续阶段，暂未实现。

### 远程安全

- agent 默认只对 loopback 客户端开放 `/debug/*`（`agent.debug.allow_remote`，兼容旧键名
  `runner.debug.allow_remote`）；CLI 对非 loopback 的 `--agent-url` 也要求
  `--allow-remote-debug`。
- `--halt`、`--reset` 与 `console --send` 会改变目标状态。远程执行需要
  `--allow-destructive` **且** agent 配置 `agent.debug.allow_destructive`（兼容旧键名
  `runner.debug.allow_destructive`）；任一方
  拒绝都不执行。远程 `--script` 一律拒绝（见上），不属于此类。
- `/debug/*` 返回 404 分两种：agent 不认识该路由时表示版本过旧，CLI 会明确提示而不是
  静默降级；agent 认识该路由、但板上没有对应的 testbed 或 console 时，保留 agent 自己
  的错误消息。403/409 同样保留 agent 的消息（策略拒绝，或租约持有者与剩余时间）。

本阶段远程不支持：`--raw`、`--dtr/--rts`、`--script`、`--jlink-exe`，以及
`--reflash`（按保存的镜像重新烧录属于后续阶段）。

## 7. `debug status` 与 `debug release`

```bash
sdk.py debug status  [--agent-url URL] [--allow-remote-debug]
sdk.py debug release [--agent-url URL] --testbed-id ID
sdk.py debug release [--agent-url URL] --all
```

`status` 打印所有已记录的租约：holder、期望固件、过期时间，以及 agent 当前报告的
（当前固件、租约是否仍有效）。它不会续期或释放任何东西。

`release` 用记录的 holder 调用 `/debug/release`。`--testbed-id` 释放一块板；
`--all` 释放所选 agent（未给 `--agent-url` 时是所有 agent）的全部租约。本地记录按
agent 的回答处理：

- **已释放 / 本无有效租约** — 删除记录，并报告属于哪一种；
- **404（agent 没有该 testbed）** — 删除记录，继续处理剩余选择；
- **不可达、非 JSON 响应或连接中断** — **保留记录**，因为无法确认 agent 是否仍持有
  租约；命令以退出码 2 结束，提示 agent 恢复后重试；
- **403/409** — 保留记录并报告 agent 的拒绝。

## 8. 与自动化测试框架的关系

| | `sdk.py test` | `sdk.py debug` |
| --- | --- | --- |
| 前提 | testcase、构建、烧录、testbed | 无 |
| 是否分配板子 | 是 | 否 |
| 是否产出报告 | 是 | 否 |
| 典型用途 | 断言、回归 | 接线检查、临时看日志、查探针 |

两者共用 binding 解析与串口/J-Link 传输层，一处修复两边受益。`debug` 不是
`test` 的子命令。

## 9. 安全说明

- 一切动作都是显式的：不带对应开关就不会烧录、复位或暂停内核。例外是显式
  `--script`：脚本内容会原样执行，可能复位、暂停或烧录目标。
- 串口和探针是独占资源；测试或 Lab Agent 正在使用时，预期得到 busy 错误而不是自动重试。
- 不读取、不打印任何密钥或凭据。`debug status` 与远程错误信息会显示 holder，它是
  `user@host`（可用 `SIFLI_DEBUG_HOLDER` 覆盖）。
