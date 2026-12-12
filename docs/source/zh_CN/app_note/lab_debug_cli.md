# debug 命令行工具

`sdk.py debug` 把实验台上临时编写的脚本固化下来：抓一段串口日志、列出本机串口、
确认 J-Link 探针能否连接、检查 binding 文件的接线。它不需要 testcase、不需要构建、
不需要烧录，也不启动 Lab Agent——只和运行它的这台机器上的硬件打交道。

```bash
sdk.py debug --help
sdk.py debug <command> --help
```

第一阶段只支持**本地直连**。通过 Lab Agent 的远程模式（`--agent-url`、`/debug/*`
路由、debug lease）属于后续阶段，暂不提供。

## 1. 命令概览

| 命令 | 作用 | 是否操作硬件 |
| --- | --- | --- |
| `ports` | 列出本机串口，可逐路尝试打开 | 只读；`--open-check` 会短暂打开端口 |
| `console` | 采集一路串口，可发送命令 | 会；`--send` 会写入目标 |
| `probe` | 列出 J-Link 探针、连接并执行检查命令 | 会；`--halt`/`--reset` 改变目标状态 |
| `binding` | 读取 binding/runner 文件并检查 console 接线 | 只读；`--open` 会短暂打开端口 |

退出码与 `sdk.py` 其余命令一致：`0` 成功，`2` 用法错误或硬件/运行失败（端口被占用、
找不到探针、命令无法满足的 binding），`10` 为其他致命错误。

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
`--reset` 复位后让内核继续运行；同时给出 `--halt` 时复位后保持暂停。读取使用 J-Link 的
`mem32`，内核保持运行；需要一致的快照时请加 `--halt`。探针默认从 `PATH`/常见 SEGGER
安装目录查找，可用 `--jlink-exe` 指定；多探针时用 `--serial` 选择。

找不到探针或连接失败时，打印 J-Link 输出的尾部并以退出码 2 退出。

## 5. `sdk.py debug binding`

```bash
sdk.py debug binding --file PATH [--open] [--json]
```

用与 Lab Agent 相同的 `parse_binding` 解析 binding/runner 文件，列出每个 testbed 的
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

## 6. 与自动化测试框架的关系

| | `sdk.py test` | `sdk.py debug` |
| --- | --- | --- |
| 前提 | testcase、构建、烧录、testbed | 无 |
| 是否分配板子 | 是 | 否 |
| 是否产出报告 | 是 | 否 |
| 典型用途 | 断言、回归 | 接线检查、临时看日志、查探针 |

两者共用 binding 解析与串口/J-Link 传输层，一处修复两边受益。`debug` 不是
`test` 的子命令。

## 7. 安全说明

- 一切动作都是显式的：不带对应开关就不会烧录、复位或暂停内核。例外是显式
  `--script`：脚本内容会原样执行，可能复位、暂停或烧录目标。
- 串口和探针是独占资源；测试或 Lab Agent 正在使用时，预期得到 busy 错误而不是自动重试。
- 不读取、不打印任何账号或密钥。
