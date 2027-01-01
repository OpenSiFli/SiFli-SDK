# 自动化测试框架使用指南

> 设计背景、分层模型与决策记录见仓库内 `tools/lab/runner/DESIGN.md`（不随文档站发布）。
> 本文只讲**怎么用**。

> **可以照着跑的示例现在有了**：`example/test/unit_test/`（板上 Unity 单测）与
> `example/get-started/hello_world/`（console 与 pytest 两个 harness）。
>
> 第 4 节的 QEMU 载体（`customer/boards/qemu_*`、`rtos/rtthread/bsp/sifli/drivers_qemu/`、
> `tools/qemu/`、`example/qemu/`）已在树里，板上单测可以在上面跑。
> **哪些工程还没进树、哪些用例现在还红着，只记在第 11 节**——这里不复述，免得两处各自过时。
> 设计边界见 `tools/lab/runner/DESIGN.md` 开头那张表。

---

## 1. 它由哪两半组成

```
+-- SDK 侧（tools/lab/runner/，不绑定硬件） -------------------------+
| testcase.yaml -> 发现 -> 匹配 -> 构建 -> 执行 -> 日志 + 报告       |
| （用例，平台）-> 交给 Lab Agent                                    |
+--------------------------------------------------------------------+
                                   | 本机 HTTP
                                   v
                  +--------------------------------+
                  | Lab Agent（机器侧）            |  持有 binding 与板子：串口 / 探针 / 继电器
                  | tools/lab/agent/               |  一次只发放一个 testbed
                  +--------------------------------+
                                   |
                             真实板卡
```

**分工只有一句话**：测试用例只声明**能力**（需要什么 fixture、什么外设），
永远不出现端口号、探针序列号、mux 通道。物理现实全在 Lab Agent 那侧的 binding 文件里。

---

## 2. 快速上手（不需要硬件）

> **本节可以直接照着敲。** 树内有 `example/get-started/hello_world/`（console 与 pytest）、
> `example/test/unit_test/`（板上 Unity 单测）和 `example/qemu/` 三个示例用例工程可列、可规划。

```bash
. .\export.ps1                    # Windows；Linux/macOS 用 source ./export.sh
```

```bash
# 看看有哪些用例
sdk.py test list -T example
sdk.py test list -T example --json          # CI 生成矩阵用
sdk.py test info                            # 本 build 支持哪些 harness / backend

# 干跑：只算计划，不构建、不烧录
sdk.py test plan -T example/get-started/hello_world \
    -p sf32lb52-lcd_a128r16
```

跑框架自己的测试（不需要硬件，也不需要 Lab Agent）：

```bash
python -m unittest discover -s tools/lab/runner/tests -p "test_*.py"
python -m unittest discover -s tools/lab/agent/tests -p "test_*.py"
python -m unittest discover -s tools/lab/instruments/tests -p "test_*.py"
# 也可以用 pytest 收集，两者兼容
python -m pytest tools/lab/runner/tests -v
```

---

### 2.1 跑完之后：日志和报告在哪

`test run` **默认就产出**产物（对齐 twister），不用加参数。跑完终端会打印：

```
[outdir] E:\...\test-out\2026-10-03T17-09-22     ← 开跑前就打，可以照着 tail device.log
[plan]  3 test(s) to run:                        ← 先列清楚要跑哪些，看进度用
        1/3  rtt/hello_world.console    (sf32lb52-lcd_a128r16, console)
        2/3  rtt/pytest/hello_world.pytest  (sf32lb52-lcd_a128r16, pytest)
        3/3  no-os/hello_world.noos     (sf32lb52-lcd_a128r16, console)

------- [1/3] rtt/hello_world.console  (sf32lb52-lcd_a128r16, console) -------
[build] rtt/hello_world.console for sf32lb52-lcd_a128r16
[run]   rtt/hello_world.console via board
[PASS ] rtt/hello_world.console on sf32lb52-lcd_a128r16_01  (25.5s)

------- [2/3] rtt/pytest/hello_world.pytest  (sf32lb52-lcd_a128r16, pytest) -------
...
[log]    E:\...\test-out\2026-10-03T17-09-22\runner.log
[report] E:\...\test-out\2026-10-03T17-09-22\sifli.json
[report] E:\...\test-out\2026-10-03T17-09-22\sifli.xml

================= rtt  (2 test(s): 2 passed) =================                 ← 结尾按 testcase 分组
[PASS ] rtt/hello_world.console on sf32lb52-lcd_a128r16_01  (25.5s)
[PASS ] rtt/pytest/hello_world.pytest on sf32lb52-lcd_a128r16_01  (21.9s)

================ no-os  (1 test(s): 1 passed) ================
[PASS ] no-os/hello_world.noos on sf32lb52-lcd_a128r16_01  (22.3s)

3 test(s): 3 passed, 0 failed, 0 errored, 0 skipped  in 69.8s
artifacts: E:\...\test-out\2026-10-03T17-09-22
```

**开跑前先列清单、每条用例之间有分隔线、跑完立刻给裁决**——这三点都是为了"看进度"：
长跑里唯一会问的问题是"还剩几条"，而结尾的汇总回答不了它。
结尾的汇总再**按 `testcase.yaml` 分组**（一个目录一个文件、通常也就是一份固件），
每组一行小结，失败的详情直接缩进在它那行下面，不用来回找。

**每次 run 一个时间戳目录**，所以上一次的日志不会被这次覆盖——通过用例的日志正是排查 flaky 时的基线。
时间戳是本地时间、`2026-10-03T17-09-22` 这个格式，**按字典序排就是按时间排**，`ls` 出来最新的在最后。
同一秒内起的两次 run 会自动加 `-2`、`-3` 后缀，不会并到一棵树里。

```
test-out/                        ← --outdir，默认落在你执行 sdk.py 的目录下（已 gitignore）
  2026-10-03T17-09-22/
    runner.log                   run 级：这次跑成什么样、跑在什么之上
    sifli.json                   主文档
    sifli.xml                    JUnit，从 JSON 派生
    sf32lb52-lcd_a128r16/
      ble_central_and_peripheral.peer/
        build.log                编译器原文（--no-build 时没有这个文件）
        device.log               设备原文，含启动 banner
        bt_peer-ble.log          用例驱动的仪表原文（仅在用例打开过时）
        runner.log               该实例的记录
    qemu_sf32lb52x/
      hal_mock.spi_flash_status/
        build.log                编译器原文（--no-build 时没有这个文件）
        device.log               设备原文，含启动 banner
        runner.log               该实例的记录
  2026-10-03T16-40-05/           ← 上一次，还在
    ...
```

**报告和日志是两条独立路径**：报告可以用 `--report-dir` 钉到一个固定目录（CI 要固定路径收 junit），
日志仍然按 run 分目录。不指定时报告也落在这次的时间戳目录里。

**编译器输出不在控制台刷屏，落在 `build.log` 里。** 一次 `scons` 几百行、绝大多数是噪音，
而真想看它的时刻（构建失败）恰恰是它已经滚过去的时候。所以默认只打一行
`[build] <id> for <board>`，全文进文件。

这些文件各管什么、什么时候看哪个：

| 文件 | 回答的问题 |
|---|---|
| `build.log` | **编译器说了什么**。构建失败时唯一有答案的地方——退出码 2 看不出是缺头文件还是类型错 |
| `device.log` | **设备到底说了什么**。逐字节原文，无表头无分隔线，能 `diff`、能 `grep`、能原样贴工单 |
| `<fixture>.log` | **仪表说了什么**（`bt_peer-ble.log`）。另一个射频的原文，和 device.log 同目录；用例没声明仪表时没有这个文件 |
| 实例 `runner.log` | **harness 据此怎么判的**：裁决、逐条用例表、harness 原文，外加"串口保留了多少、有没有被截断" |
| run 级 `runner.log` | **这次跑成什么样**：发现/运行数、过滤掉哪些及原因、时间与环境 |

排查时的一句话规则：harness 报"我什么都没看到"时，**只有 `device.log` 能区分"设备没输出"和"设备输出了但 harness 没读到"**。

失败时终端直接给清单，不用去翻文件：

```
[FAIL ] hal_mock.spi_flash_status  (4.0s)  at run
        1 of 3 Unity test(s) failed: status_returned_as_reported
        FAIL  status_returned_as_reported (spi_flash:170): Expected 3 Was -559038737
        logs: <上面那个目录>
```

`at run` 是**失败阶段**：`plan` / `build` / `open` / `run` / `close`。`at build` 说明这次根本没走到运行，
问题在编译而不是用例——这是 `ERROR` 那一堆里最值得一眼分清的区别。加 `-i` 会把 `logs:` 那行换成串口全文。

**保留策略**：什么都不删——通过用例的日志留着，上一次 run 的也留着（twister 两样都删）。
要清理就按目录删：`test-out/` 下的时间戳目录彼此独立，删掉哪个都不影响别次。

---

## 3. 跑真机

两个终端。

**终端 A** —— 在插着板子的机器上起 Lab Agent：

```bash
cp tools/lab/agent/examples/lab.local.yaml lab.yaml   # 照着注释改
python tools/lab/agent/cli.py -c lab.yaml --check     # 先校验配置
python tools/lab/agent/cli.py -c lab.yaml --list      # 看识别到哪些 testbed
python tools/lab/agent/cli.py -c lab.yaml             # 起服务
```

**终端 B** —— 跑用例。**你只要说清"跑在哪个平台上"，以及 agent 在哪**：

```bash
sdk.py test plan -T example -p sf32lb52-lcd_a128r16     # 先看计划（不碰硬件）
sdk.py test run  -T example -p sf32lb52-lcd_a128r16     # 由 agent 分配一块空闲的板
```

`--agent-url` 默认就是 `http://127.0.0.1:8760`，agent 和你在同一台机器上时可以省。

退出码：`0` 全过，`1` 有用例失败，`2` 请求本身不可用。

**SDK 侧手里根本没有这个 lab 的清单。** 一次运行就是 (用例, 平台, 后端, 构建目录)，
再细没有了：具体落到那个平台的**哪块板**，这里既不决定、也决定不了——申请硬件那一刻
由 agent 从自己的配置里分配。所以你只要说清平台；硬件映射根本不进这一侧（那个文件
属于硬件团队，见第 8 节）。

**`-p` 会覆盖用例自己的 `integration_platforms`**——选项优先。所以整棵树会被拉到
你指定的那块平台上跑，包括那些本来钉死在别的平台上的用例。这正是"我就要在这块板上
跑一遍"想要的行为，但它绕过了用例自己的声明，看到跨平台的用例被拉过来时别意外。

**想跑多个平台**：现在命令行只能给一个 `-p`。让整棵树在两个平台上各跑一遍，得在
用例里写 `integration_platforms:`，或者跑两次。

常用参数：

| 参数 | 作用 |
|---|---|
| `-T/--testsuite-root` | 从哪个目录递归找 `testcase.yaml`（默认 SDK 的 `example/`） |
| `-t/--testcase` | 只跑指定 id（可重复）。支持全 id，也支持只写 tests 键 |
| `--tag` | 按 tag 选（并集） |
| `-p/--platform` | 指定要构建的板名；除非每条用例都自己写了 `integration_platforms`，否则必须给 |
| `--no-build` | 跳过构建，直接用 `build_<board>/` 里现成的 |
| `-j/--jobs` | 并行构建任务数 |
| `--timeout` | 覆盖所有用例的超时 |
| `--outdir` | 产物根目录，默认 `test-out/`。**每次 run 在它下面建一个时间戳目录**，本次的 run 级 `runner.log`、每实例 `device.log`/`runner.log`、报告都在那里 |
| `-i/--inline-logs` | 失败时把串口日志**打进终端**，而不是只给路径 |
| `--report-dir` | 报告落点，默认等于 `--outdir` |
| `--report-name` | 报告文件名主干，默认 `sifli`（产出 `<name>.json` 与 `<name>.xml`） |
| `--report-suffix` | 加到报告文件名后，CI 里区分 build 号（→ `sifli_ci123.xml`） |
| `--report` | **兼容别名**：钉住 JUnit 的目录与文件名（会剥掉扩展名，JSON 落在同主干下）。现在报告默认就产出，一般不需要它 |
| `--fail-fast` | 首个失败即停（默认继续跑完，nightly 更需要全景） |
| `--no-confirm` | 中途不再停下来问。只影响 `reset.method: manual` 的板子（见第 8 节）。给了它就**没人回答**"板子起来了没"，于是"先写后读"的 harness 会被拒——也就是**没开 `autorun` 的 `unity`**；`console`、`pytest`，以及开了自动运行的 unity，都不受影响 |

### 3.1 编译产物怎么送到板子那边

**打成一个包发过去，不要求两边共享文件系统。** 构建在本机做完，SDK 侧把
`build_<board>/` 里的**两份清单**（`download.jlink`、`sftool_param.json`）和它们点名
的镜像打成一个 tar，POST 给 agent；agent 解到自己的临时目录，**从那里烧**。整个
`build_<board>/`（上万个 `.o`）不传——这块板实测整包 420 KB。

所以 agent 可以跑在**另一台机器**上，它不需要能看见你的构建目录。同一份 build 重复
上传也没关系：agent 按内容摘要给包命名，同一份只解一次。包在 testbed 释放时清掉。

包里带 `platform`，**agent 会核对**：这块固件是给谁编的，只有构建那一侧知道；不核对
的话，A 板的镜像烧进 B 板会一路成功，然后报出一个谁也解释不了的结果。包里还带
**探针要的 device 名**（`SF32LB52X_NAND` 这种）—— 它不在 `download.jlink` 里，不带的话
远端 agent 只能从自己那份 checkout 的板子文件读，而那份可能是另一个版本。

### 3.2 agent 与你的 SDK 不是同一份代码怎么办

agent 是**长期运行的进程**，可能几天前从另一份 checkout 起的，而你这边的 SDK 一直在
变。分两层：

- **协议版本**：对不上**直接拒**，报错里写清两边各是什么。它只在接口真的不兼容时才
  会变——也就是"我发的字段你读不懂"那种，靠版本号猜不出来。
- **两侧 revision**：**只记录，不检查**。脏 worktree 是正常工作状态，拿它当门槛会在
  最需要它工作的时候（正在改这个框架）全线误拒。`sifli.xml` 的 `<properties>` 里有
  `sdk_revision`、`agent_revision`、`sdk_protocol`，事后问"这次结果到底是哪两份代码
  跑出来的"，看这里。两个 revision 不一样本身不是错误，但它是长驻 agent 拿着旧代码
  这个最常见事故的唯一线索。

---

## 4. 没有硬件也能跑：QEMU 载体

> **这一节要的东西现在都在树里**：框架侧的 `backends/qemu.py`、板子
> （`customer/boards/qemu_*`）、BSP（`rtos/rtthread/bsp/sifli/drivers_qemu/`）
> 和示例（`example/qemu/`），下面这些命令可以直接跑。

真板卡不是唯一的载体。`qemu_sf32lb52x` 在 SDK 里就是一个普通板名，
所以**同一套用例、同一套 harness，可以完全不用硬件跑**——不需要 Lab Agent，
不需要 binding 文件，不需要接线。

```bash
sdk.py test run -T example/qemu                      # console harness
sdk.py test run -T example/test/unit_test --no-build -t unit_test.qemu
```

后一条跑的是**板上那套 Unity 单测**（同一个镜像里的三个 suite），只是换了载体。
用例自己声明跑在哪：

```yaml
  - id: unit_test.qemu
    harness: unity
    timeout: 120
    integration_platforms: [qemu_sf32lb52x]   # 有它就不需要 binding
    harness_config:
      autorun: true
```

需要本机装了 QEMU；不在 PATH 上时用 `SIFLI_QEMU_ROOT` 指向 **QEMU 安装根目录**
（如 `E:\Tools\qemu-sifli-windows-x86_64-fixed`，自动解析 `<根目录>/bin/qemu-system-arm(.exe)`；
也兼容指向 `bin` 目录或可执行文件本身）。

### 4.1 带芯片身份的 QEMU 板

五块 QEMU 板**每一块都选一颗芯片**，没有不选芯片的载体：要碰芯片相关的东西
（`bf0_hal.h`、寄存器映射、任何 `#ifdef SOC_SF32LB5xx` 的代码），挑一块对上系列的板就行。

| 板名 | 芯片身份 |
|---|---|
| `qemu_sf32lb52x` | SF32LB52X |
| `qemu_sf32lb55x` | SF32LB55X |
| `qemu_sf32lb56x` | SF32LB56X |
| `qemu_sf32lb57x` | SF32LB57X |
| `qemu_sf32lb58x` | SF32LB58X |

同一个 QEMU 机器（mps2-an505）、同一份 `link.lds`，**只有芯片身份不同**——也正是
这个身份必须写在板名里：`--board=<name>` 解析到 `customer/boards/<name>/hcpu`，
testcase 又用板名指平台，所以"仿真的是哪颗芯片"只能在这一层读。

> 曾经还有一块谁都不选、只当"伪 SoC"用的 `qemu_cortex_m33`，**已删除**：
> 要碰 `bf0_hal.h` 的用例（CMock 打桩、HAL 单测、`unit_test`）在它上面根本编不过，
> 而编得过的那些用例换到带芯片的板上一样跑。

> 下面 `hal_mock` 的命令所用的工程尚未进树（见 7.1），这里只说明形态，不是可运行的命令。

```bash
scons --board=qemu_sf32lb52x -j8            # 直接构建
sdk.py test run -T example/test/hal_mock               # 用例自己声明平台
sdk.py test run -T example/test/hal_mock --no-build -p qemu_sf32lb55x   # 换系列跑
```

**它替你做了什么**：板子的 `Kconfig.board` 里 `select SOC_SF32LB5<nnn>X` 与
`select SOC_QEMU`（后者是无 prompt 的纯 `bool`，只由载体板 select，构建侧只看它，
并不告诉你仿的是哪颗芯片）；
载体侧（`rtos/rtthread/bsp/sifli/drivers_qemu/SConscript`）据此加上芯片的
include 路径与 `SF32LB<nnn>X` / `SOC_BF0_HCPU` / `USE_HAL_DRIVER` 三个宏，
**并且保证 include 顺序**——`bf0_hal.h` 按名字 `#include "register.h"`，
芯片那份必须压过载体自己的 `drivers_qemu/register.h`。

**所以测试工程里不要再写这些**。自己注入 `-DSF32LB52X` 有两个坑：
编译器宏**不等于** Kconfig 符号（`drv_spi_flash.c` 的 `#ifndef SOC_SF32LB55X`
就满足不了），而且 include 顺序你控制不住——报出来的是"缺寄存器映射"或
"未知类型名"，跟根因看着毫无关系。`example/test/cmock_unit/` 和
`example/test/hal_mock/` 都按这个规矩写（两者尚未进树），落地后可以照着抄。

**注意**：这些板子只存在于 `--board=` 走的 KCONFIG_V2 流程里，不带 `--board=` 的
旧版 `sdk.py menuconfig` 看不到它们（v1 的芯片是 choice，与 `SOC_QEMU` 互斥）。

**为什么 QEMU 重要**：`SOC_QEMU` 和 `pc` 模拟器一样会让 `drivers/SConscript`
**整树跳过 `drivers/`**。也就是说镜像里没有任何 HAL 实现，
一个 CMock 生成的 mock 就是它替换掉的那个符号的**唯一定义**——
这正是需求 3（打桩）需要的前提。详见 `middleware/test_fwk/mocks/README.md`。
（跳过是默认：工程声明 `QEMU_HAL_DRIVER_ENABLED` 就能把整棵树要回去（`cmsis/` 除外），见 7.2——
正是实跑 HAL 的用例走的那条路。）

**几个坑（都是静默失败）**：

- **命令写入必须逐字符限速**（后端默认 20 ms/字符）。整行一次写进去会丢字符，
  现象是命令回显正常、却始终不执行——因为丢的正好是结尾的回车换行。
- **行结尾要用 CRLF**。只发 `\r` 会被丢掉。
- 会话不会在 QEMU 启动后立刻交出去，而是**等设备启动完并且安静下来**才交接；
  否则命令发在一个 UART 还没使能的时刻，整条被丢掉，
  表现为等满超时后报 "no Unity summary line found"。
- 控制台**没有走中断**，是轮询的（已实测：使能 UART 接收中断并放开全部
  NVIC 线，没有任何设备中断产生）。所以别指望它反映真实的中断行为。
- `tools/qemu/` 下的 `qemu_run.*` 与 `qemu_smoke_test.py` 与后端一致：同一组
  `-display none -monitor none -serial stdio`，QEMU 不在 PATH 上时由 `SIFLI_QEMU_ROOT`
  （QEMU 安装根目录，脚本自动拼 `bin/qemu-system-arm(.exe)`）指路。
  想在 `sdk.py test` 之外单跑一个镜像时用它们。

### 4.2 全芯片 QEMU：在仿真器上跑真实板卡固件（显示 / 触摸）

除伪 SoC 载体外，同一个 `SIFLI_QEMU_ROOT`（指向含 SiFli 机器的 `qemu-system-arm` 安装根目录）
还可以配 `--backend qemu_system` 跑**真实板卡构建出来的同一份 `main.elf`**：QEMU 的
`sf32lb52x/56x/57x/58x` 机器模拟真实的存储窗口、LCDC/EPIC 面板和 ft6146 触摸控制器。
平台名仍写真实板名（不新增 testcase 字段）；不带 `--backend qemu_system` 时同样的平台名
照旧走 `board` 后端（Lab Agent 真板）。

```bash
# 构建 + 在 QEMU 上跑 LVGL 例程（52x / 56x / 57x / 58x 真实板名均可）
sdk.py test run -T example/multimedia/lvgl/lvgl_v8_baselabel --backend qemu_system
sdk.py test run -T example/multimedia/lvgl/lvgl_v8_examples --backend qemu_system -p sf32lb52-lcd_a128r16
```

命令行不需要手写：后端在构建后读 `build_<board>_hcpu/rtconfig.h`、板级 `ptab` 与 `main.elf`，
推导出机器参数（`flash-base`/`flash-size`/`psram-size`/`psram2-size`/`exec-base`/`mpi1-psram`/`ezip-tool`）
以及设备参数：QSPI 面板挂 `sifli-lcd-panel`（宽高来自 Kconfig，控制器 ID 来自已知面板档案表，
目前只有 CO5300；其它面板使用 QEMU 默认 ID），
固件同时启用 `BSP_USING_TOUCHD` 并选 `TSC_USING_FT6146` 时挂 `ft6146`（总线来自 `TOUCH_DEVICE_NAME`，中断脚为
`TOUCH_IRQ_PIN`，`irqchip=gpio1`）；DPI/DSI/EPD 不挂面板设备。
调试时可设 `SIFLI_QEMU_DISPLAY=sdl` 开窗口、`SIFLI_QEMU_EXTRA_ARGS` 追加参数（自动化默认无头，
用 QMP `screendump` 取屏、`qom-set` 注入触摸）。

`harness: pytest` 用例有两个层次的 fixture：

- **跨载体通用：`ui` fixture**（推荐）。同一份脚本在真板和 `qemu_system` 上都能跑：
  - 截图：`.screenshot(save_as=...)`、`.snapshot(roi=None, save_as=...)`（`roi` 为 `Widget` 或
    `(x, y, w, h)`）、`.wait_for(predicate, ...)`、`.wait_stable(...)`、`.wait_ready()`、`.size`。
  - 触摸：`.tap(x, y)` / `.tap(widget)`、`.double_tap(...)`、`.long_press(...)`、
    `.swipe(x1, y1, x2, y2, ..., hold_ms=...)`。
  - 固件控制台：`.get_ui_tree()`、`.find_widgets(...)`、`.find_widget(...)`、
    `.get_render_stats(sample_ms=...)`、`.get_active_app()`、`.get_memory_info()`、
    `.run_cmd(cmd)`、`.press_key(key)`、`.rotate_encoder(steps)`、`.check_health()`，以及
    `.last_screen_size` / `.last_rotation` 属性。`ui_tree` / `ui_stats` / `ui_input` 命令需要
    固件开启 `CONFIG_LVGL_USING_AUTOTEST=y`（用例用 `extra_configs: [CONFIG_LVGL_USING_AUTOTEST=y]`
    打开；固件回 `command not found` 时错误信息会提示该配置项）；`run_cmd`、`get_active_app`、
    `get_memory_info` 只需要 MSH 串口控制台。`Widget`、`LvglCrashError`、`fnv1a_utf8` 也从
    `lab.runner.suite_helpers.ui` 重导出，脚本可以只从一个模块导入。

  真板侧走后端固件里的 `lv_autotest` agent（`ui_snap` / `ui_input`）。QEMU 侧截图走仿真面板
  （`screendump`）、触摸走 ft6146 触摸模型，上述固件控制台能力经 DUT 串口会话；板级物理键
  （`"KEY1"` / `"KEY2"`，大小写不敏感，引脚取自 `BSP_USING_KEY*` / `BSP_KEY*_PIN` /
  `BSP_KEY*_ACTIVE_HIGH`）和旋转编码器（`ENCODER_USING_DK05E01TF412`、`ENCODE_INPUT_PIN_A/B`）
  走仿真 GPIO 输入线（qtest `set_irq_in`），不走 `ui_input`。`ui.press_key("KEY1")` /
  `ui.press_key("KEY2")` 仅在 `qemu_system` 上走 GPIO；真板上 `press_key` 使用 LVGL 逻辑键名 /
  数字键码（`ui_input key`），QEMU 上其它键名/键码也仍回退到 `ui_input key`。超出芯片 GPIO 建模范围的按键/编码器引脚会在 `/sim/info` 的
  `input.reason` 中说明；不可用的物理键调用时明确报错，没有 GPIO 编码器时回退到固件
  `ui_input enc`。QEMU 上 `.wait_ready()` 还会等到截图分辨率达到板卡
  配置的显示分辨率（EPD / DSI / ramless 屏在固件配置控制器前是 QEMU 默认尺寸）；板卡带 ft6146
  触摸时还会等固件打印 `ft6146 ... id_L=`（固件须编译进日志能力：`RT_USING_ULOG`、`RT_DEBUG`
  或 `DBG_ENABLE`，否则无法判断就绪并给出明确报错）。两个载体都会轮询串口控制台里的
  崩溃/断言横幅：`.check_health()` 命中立即抛 `LvglCrashError`，`screenshot` / 触摸输入 /
  `wait_ready` 入口都会先检查（因此 `wait_for` / `wait_stable` 在固件崩溃时立即失败，而不是
  等到超时）。两边返回的图像类型一致，比较逻辑（`lvgl_image` 的
  `region_diff` / `image_similarity` 等）完全相同。可选环境变量 `SIFLI_TEST_UI`：`firmware`（强制执行
  固件 `ui_snap`/`ui_input` 路径，用于和真板抓同一份 LVGL 帧缓冲做逐像素对比）或 `qemu`（强制
  仿真面板/ft6146 路径）；不设置时，有 QEMU host 会话走 `qemu`，真板走 `firmware`。
- **仅 QEMU 全芯片模式的低层 fixture**（用于验证仿真面板/触摸器件本身）：
  - `display`：`.size`、`.screenshot(save_as=...)`、`.wait_for(...)`；显式传入 `save_as`
    时保存 PNG，相对路径以 `SIFLI_TEST_OUT_DIR`（即实例日志目录）为基准。
  - `touch`：`.wait_ready()`（等固件打印 `ft6146 ... id_L=`；要求固件开启日志：
    `RT_USING_ULOG`、`RT_DEBUG` 或 `DBG_ENABLE`）、`.tap` / `.down` / `.up` / `.swipe(..., hold_ms=...)`；
    固件未选 ft6146（如 GT911 的 56x DPI / 58x DSI 板）时 fixture 直接失败。

**标记在 qemu_system 上运行的用例**：给 testcase 加 `qemu_system` tag（如
`tags: [lvgl, touch, qemu_system]`），然后 `sdk.py test run --tag qemu_system --backend qemu_system`
即可只挑这些用例在仿真器上跑（真板上耗时较长的用例适合这样标）。同一用例不加
`--backend qemu_system` 时仍按平台名走 Lab Agent 真板。

现成用例：`example/multimedia/lvgl/lvgl_v8_baselabel`（帧渲染 + 定时刷新）与
`example/multimedia/lvgl/lvgl_v8_examples`（触摸滑动），两者都用 `ui` fixture，真板和 QEMU 通用。

## 5. 写一个 `testcase.yaml`

**动手之前先记住两条，后面每一节都会用到：**

1. **期望字符串不要从源码推导**：从实际输出里抄（`test-out/<时间戳>/<board>/<用例>/device.log`），
   固化进 `testcase.yaml`，之后跟真实日志对齐——源码里那句 `rt_kprintf` 的格式串和你实际收到的
   字节流不是一回事（换行、缓冲拆行、前缀都会变）。
2. **不要给参与板级 bring-up 的依赖打桩**（时钟、UART、MPI、整个 HAL）：不编它板子起不来。
   这类用例放 QEMU 载体，或把该依赖抽到可替换的接口后面；其他可隔离的依赖在真板上打桩，见 7.3 节。

放在被测算例的目录里。**id 由"相对路径 + tests 键"自动生成**，所以不要自己拼。

```yaml
tests:
  - id: my_case
    description: 一句话说明这个用例验什么
    harness: console          # console | unity | pytest（shell 未实现）
    tags: [smoke]
    timeout: 60
    harness_config:
      ...
```

字段全集以 `tools/lab/runner/schema/testcase.schema.json` 为准，**它是唯一真源**：
写错字段名会被直接拒绝，不会静默忽略。

**两种写法都支持。** `tests:` 可以是列表（每条自带 `id`），也可以是映射（**键就是 id**）：

```yaml
tests:
  my_case:                   # 键即 id，不必再写一行 id:
    harness: console
    harness_config:
      record: ["Hello world!"]
  my_other_case: ~           # 空条目 = 只有 id，其余全走默认
```

**顶层还有 `common:`**：写在那里的一组值会合并进 `tests:` 的**每一条**，
而**每条自己的同名键优先**：

```yaml
common:
  tags: [smoke]
  timeout: 60
tests:
  - id: my_case              # 继承上面的 tags 和 timeout
    harness: console
```

其它可用字段：`platform_allow` / `platform_exclude` / `integration_platforms` /
`depends_on`（匹配板子 `features.yaml` 声明的实例类型，见第 8 节）/ `extra_args`（透传给 scons）/
`extra_configs`（给这次测试临时加减的 Kconfig 配置项）/
`skip` / `build_only` / `project_dir` / `consoles`（pytest 套件要读的板载额外 console，
见第 6 节「同一 DUT 的第二路 console」）。

**这些字段的现状并不一样**，写之前值得知道——有几项 schema 接受、但没有代码读：

| 字段 | 现状 |
|---|---|
| `depends_on` | 生效。匹配板子 `features.yaml`，在**构建之前**过滤（阶段一）。不写就完全不读那个文件。 |
| `integration_platforms` | 生效，而且是**整个列表**：写三个就跑三次。它不是"首选平台"。 |
| `platform_allow` / `platform_exclude` | 生效；显式给了 `--platform` 时也仍然生效。 |
| `extra_args` | 生效，但透传给的是 **scons 构建**，不是运行。 |
| `extra_configs` | 生效。给这次测试构建临时打开或关掉几个 Kconfig 开关（如 `CONFIG_FOO=y` 或 `'# CONFIG_FOO is not set'`，YAML 列表里带 `#` 需加引号），叠加在例程自己的 `proj.conf` 之后，不用为了跑测试去改例程配置。可写在 `common:` 里，成对用例也支持。 |
| `build_only` / `skip` | 生效。`skip` 在**构建之前**判断，所以能省掉一次构建。 |
| `dut` / `start_order` / `platform_sets` | 对测用例生效：一条用例声明多个 role，各自有自己的工程与平台。只允许 `harness: pytest`，见下文「成对用例」。 |
| `min_flash` / `min_ram` / `slow` / `type` / `dut_client` | **已移除**：schema 不再接受，写了会被直接拒绝。它们曾经是"被解析、但没有代码读"的字段。删掉的理由、以及它们原本要做什么（资源上限、慢用例标记），记在 `tools/lab/runner/DESIGN.md` 的 TODO 一节 |
| `harness: shell` | schema 合法但**未实现**，选中会报错，不会静默通过。 |

### `project_dir`：testcase 与工程不在同一层

`testcase.yaml` 通常挨着工程、而不是在工程里。默认会按约定找
"`testcase.yaml` 所在目录" 或 "它的 `project/` 子目录"；
都不匹配时会在下面两层的范围内找唯一一个，找到多个会**报错而不是猜**。
要指别处就写 `project_dir`（相对 testcase 文件）：

```yaml
    project_dir: ../project     # example/get-started/hello_world/rtt/pytest/ 用这个
```

### 成对用例：一条用例、两块互连的板

有些特性只在**两块板之间**存在——i2c 主从、can 收发。用 `dut:` 列表代替单实例字段来表达；
用例只说自己每一端需要什么，**哪两块板接在一起是实验室的事实、写在 binding 的 `pairs:` 里**
（第 8 节），因为用例不能点名它无从知道的硬件。

```yaml
tests:
  - id: i2c_pair.exchange
    harness: pytest            # 唯一能驱动多块设备的 harness
    timeout: 240
    dut:
      - role: master
        project_dir: ../master/project
        platform_allow: [sf32lb52-lcd_52d, sf32lb52-lcd_a128r16]
        integration_platforms: [sf32lb52-lcd_52d]
      - role: slave
        project_dir: ../slave/project
        platform_allow: [sf32lb52-lcd_52d, sf32lb52-lcd_a128r16]
        integration_platforms: [sf32lb52-lcd_a128r16]
    start_order: [slave, master]
    harness_config:
      pytest_root: pytest
```

- `role` 是套件取用的键（`dut["master"]`），用例内唯一，同时也是这一端日志文件的名字。
- 每个 role 的 `integration_platforms` **恰好一项**，表示这条用例验证过的组合；只有用例没有 `platform_sets` 时才
  使用它，`-p` 会覆盖两者之一。要覆盖多个组合，就把**所有** role 的 `integration_platforms` **替换**成
  `platform_sets:`——两处同时写会被 discovery 拒绝，因为不能两处都声称"验证过哪些组合"。每行必须写全所有 role、
  且平台要落在该 role 的允许范围内；上面的用例因此变成：

  ```yaml
      dut:
        - role: master
          project_dir: ../master/project
          platform_allow: [sf32lb52-lcd_52d, sf32lb57-lcd_n16r16_dpi]
        - role: slave
          project_dir: ../slave/project
          platform_allow: [sf32lb52-lcd_a128r16, sf32lb52-lcd_n16r8]
      platform_sets:
        - {master: sf32lb52-lcd_52d, slave: sf32lb52-lcd_a128r16}
        - {master: sf32lb57-lcd_n16r16_dpi, slave: sf32lb52-lcd_n16r8}
  ```

- `start_order` 分**三个阶段**给 role 排序：backend 先上传全部 role，再烧录全部 role（`prepare(reset=False)`），
  最后打开全部 role 的 console——不是"做完一端的上传、烧录、开 console 再轮到下一端"。每个 role 恰好一次；
  不写就按声明顺序。框架对所有 role 都不做复位，也**不会**把这个顺序告诉套件——哪一端就绪由套件自己判断：
  从设备自己重复输出的内容，或在支持主动复位的台架（`jlink` 或 `sftool`）上调 `dut["slave"].reset()`；`auto`/`manual` 台架上该调用是
  空操作（只把这端的游标推到新的观察窗口），所以套件改为等下一次会重复出现的输出。在 reset 是下载
  （`reset: {method: auto}`）的台架上，先烧的那块会立刻运行，而它的 console 要等最后一个 role 烧完才打开，
  只在启动期出现一次的输出可能错过——请等设备会重复输出的内容；`Dut.reset()` 找不回这些输出，因为只有主动
  复位（`jlink` 或 `sftool`）才会真正复位板卡，`auto`/`manual` 台架需要带外的断电重启。
- 成对用例不能声明仪表 fixture：`harness_config.fixture`（包括从 `common:` 继承）会被 discovery 拒绝——
  同一份 fixture 列表会发给每个 role，而 role 还不能各自挂仪表。需要仪表的用例请用单 DUT 用例。
- `-p` 的语义不变（覆盖用例自己的平台），对**所有** role 生效；因此需要两块不同板的成对用例不加 `-p` 运行。
- 单实例字段（`project_dir`、`platform_allow`、`platform_exclude`、`integration_platforms`）不能与
  `dut:` 同时出现。`common:` 可以带 `dut` 列表，让多条用例共用一份声明。

套件里 `dut` 是 role 到设备的映射：每一端有自己的 console 和只前进的游标，失败消息带 role 前缀
（`slave: expected ...`）。每一端的 transcript 落在 `device.log` 旁边（`master.log`、`slave.log`），
报告里的 `duts` 是 role → `{testbed, platform}`。单板的那组平坦变量（`SIFLI_TEST_TESTBED_ID`、
`SIFLI_TEST_PLATFORM`、`SIFLI_TEST_BUILD_DIR`）在配对运行中**不会设置**：它们没有唯一的值可填，
每个 role 的坐标放在 `SIFLI_TEST_DUTS_FILE` 里；外层运行遗留的值也会在套件启动前被清掉。

---

## 6. 三种 harness 怎么写

### `console` —— 设备不写测试代码，宿主匹配串口输出

```yaml
  - id: hello_world.console
    harness: console
    timeout: 60
    harness_config:
      record:
        - "- SiFli Corporation"     # 正则，按声明顺序匹配
        - "Hello world!"
        - "msh />"
```

- 匹配是**在累积缓冲上做的**，不是按行。`RT_CONSOLEBUF_SIZE=128` 会把长行拆开，
  且没有全局 console 锁，所以行间会插噪声——不用管，正常写就行。
- 各条目默认**按顺序**匹配（共用一个游标）。想把某个串降级成"出现在任意位置"，
  写 `ordered: false`。
- 重复 N 次：`{regex: "tick", repeat: 3}`；缺了会报 `(2/3)` 而不是只说"缺"。
- 跨行匹配：`{regex: "Hello world!", type: "multi_line"}`（换行会被折叠成空格，
  可用 `separator` 换别的）。
- 失败信息会点名**缺哪一条**，并附上设备实际输出了什么。

**什么时候用它**：断言是"若干串按序出现"。三行 YAML 就够，不需要任何依赖。

### `unity` —— 板上跑 Unity，宿主解析它自己的汇总

一条用例就长这样：

```yaml
  - id: unit_test.board
    harness: unity
    timeout: 120
    harness_config:
      autorun: true       # 固件上电自己把所有 suite 跑完，宿主只读串口
      # suite: lz4        # 可省。写了就只认领 lz4 的结果，见下
```

**一条用例 = 一次构建 + 一次烧录 + 一次启动。** 工程在 `main()` 里调了一次
`sifli_unity_autorun()`（`CONFIG_TEST_FWK_AUTORUN`，测试工程的 `proj.conf` 里已经
打开），所以板子一上电就把注册表里**每个** suite 跑一遍，结果全打在同一份转录里，
宿主只读串口——**你不用发任何命令，也不用操心发在什么时刻**。

**所以不要按 suite 拆条目。** 一个镜像里有哪几个 suite 是**构建事实**：
`src/SConscript` 已经把实际编译的 `test_*.c` 扫成了 `unity_suites_gen.json`。在这里
再列一遍就是同一个事实写两处；而拆成多条只会变成多烧几次、多启动几次。

#### 多条用例共用一个镜像时：`suite` 用来认领

一次自动运行把**所有** suite 的结果打进同一份转录，所以一条用例可能要声明自己是
**谁**：

```yaml
      suite: lz4          # 可省。写了就只认领 lz4 的结果
```

宿主按结果行 `<file>:<line>:<suite.case>:PASS|FAIL` 里 case 名前那段 suite 名分派。不写 `suite`
的用例对整份转录负责——**一个工程一条用例时就是这么写的**（真板例子见下）。

两条要记住的：

- **自己那个 suite 一条结果都没出现 → 失败。** 一份转录只有一行汇总
  （`<n> Tests <n> Failures <n> Ignored`——一把 `UnityBegin`/`UnityEnd` 包住整个
  循环，所以那一行属于**固件**，不属于任何单个 suite）。把固件那句整体 `OK` 交给
  一个什么都没跑的 suite，就是一个什么都证明不了的绿灯。
- **别的 suite 失败了不影响自己。** 真板上的实际形态就是这样：同一份转录里
  cjson 和 circular_buf 判 PASS、lz4 判 FAIL，互不牵连。

**两道防"空转"的闸**：没看到汇总行 → 失败；汇总说 0 个用例 → 失败。
（后者是最危险的假绿：链接了 Unity 但一个用例都没注册，会打印干净的 `OK`。）

> **为什么不让宿主发 `unity_run`**：没有可靠的时刻可发——启动 banner 只打印一次、
> 且在提示符之前；提示符的文本又跟着构建设置走。命令发早了就丢，症状是报
> `no Unity summary line found`，看起来像固件坏了。把决定交给固件，这个时机问题就
> 不存在了。完整论证见 `tools/lab/runner/DESIGN.md`。

#### 固件等命令时才需要 `prompt` / `cmd`

把 `CONFIG_TEST_FWK_AUTORUN` 关掉（`proj.conf` 里改成 `n`），板子就停在 shell 等
命令，宿主才需要那两个字段。手动单跑某个 suite 走的也是这条路：烧一次，然后敲
`unity_run lz4`。

**反过来也成立**：`autorun: true` 时再写 `cmd` 或 `prompt` 会被**当面拒收**——那条
路根本不读这两个键，而写了不生效的键在本框架里一律报错，不静默忽略。

```yaml
    harness_config:
      prompt: "msh />"    # 可省，默认认 msh 的提示符（msh [^>\n]*>，两种拼法都收）。
                          # 发命令前先在串口输出里等它出现；写自己的字符串是替换它，不是叠加
      # cmd: unity_run    # 可省，默认 unity_run。等到之后要发出去的命令本身
```

`prompt` 回答**什么时候可以发**，`cmd` 回答**发什么**。两者都是**替换**语义：写了
自己的字符串，默认值就不再被用——不是"先等默认的、再等你写的"。要同时接受多个
标志，把正则或起来，例如 `prompt: "msh />|READY"`，语义是"出现任意一个就放行"，
也不是按先后。

`prompt` 这一步是承重的，不是保险：在手动复位的板子上，console 是在**下载刚写完、
板子还在启动**的时候就打开的，此时把命令发出去，板子根本收不到。两个默认值是配套
的——`cmd` 默认发 `unity_run`，而它是一条 **msh 命令**，能执行的前提就是 msh 已经在跑；
所以 `prompt` 默认等 msh 的提示符（`msh [^>\n]*>`，两种拼法都收），等的正是这个前提。
换成别的 shell，就把 `prompt` 改成固件自己打印的就绪标志。

等不到提示符**不算失败**：命令照发，由原有的检查去判。

`harness: unity` 不接受 `record`——判定权归 Unity，硬要写会报错并提示改用 `console`。
`autorun` 反过来是 unity 专属：`console` 和 `pytest` 从不读它，收到会报错。

#### 怎么在真板上跑

`example/test/unit_test/` 是现成的工程。一个 `testcase.yaml` **两条用例**——一条跑
真板、一条钉在 QEMU 上——共用同一份固件，而那份固件里有三个 suite（lz4、cjson、
circular_buf）。

**一条用例 = 一次构建 + 一次烧录 + 一次启动**，整个镜像的 suite 都在这一次里跑完。
所以不按 suite 拆条目：拆了就是三次烧录、三次启动。

```powershell
# 干跑：先确认规划出什么（不碰硬件）
sdk.py test plan -T example/test/unit_test -t unit_test.board -p sf32lb52-lcd_a128r16

# 真板。这块板的 reset.method 是 auto —— 下载自己会把板子带起来，不需要任何
# 额外动作。自动运行的结果从板子启动的第一个字节就开始了，所以那次启动必须发
# 生在串口打开之后，否则那份转录没人看见。
sdk.py test run  -T example/test/unit_test -t unit_test.board `
    -p sf32lb52-lcd_a128r16
```

**`unit_test.qemu` 那条钉在 `qemu_sf32lb52x` 上**，这个 lab 没有 QEMU 平台，于是
`test plan` 会**整体中止**（它是严格的），`test run` 则把它记为 ERROR 后继续。所以
用 `-t unit_test.board` 挑出真板那条。

**通过时长这样**（一条用例，九个 case）：

```
=================== unit_test  (1 test(s): 1 passed) ====================
[PASS ] unit_test.board on sf32lb52-lcd_a128r16_01  (19.0s)
```

> 上面是全绿时的形态。当前树里这条用例还有一条红（`lz4.boundaries`），
> 状态与原因只记在第 11 节，本节不重复。

失败时终端直接给出**哪条子用例**红了，不用翻日志——**下面这条是当前的真实输出**：

```
[FAIL ] unit_test.board on sf32lb52-lcd_a128r16_01  (19.0s)  at run
        1 of 9 Unity test(s) failed: lz4.boundaries
        FAIL  lz4.boundaries (test_lz4.c:129): Expected 1024 to be less than 0
```

报告里每条 case 的标识是 **`suite.case`**（例如 `lz4.boundaries`）：case 名在 suite
之间会重复（cjson 和 lz4 都有 `boundaries`），不带 suite 就没法区分——这也正是
`unity_run` 接受的过滤语法。括号里是真实源文件和断言触发的那一行，读起来就是
一个 `file:line` 位置。

### `pytest` —— 用例目录自带 Python，需要控制流时用它

```
example/get-started/hello_world/rtt/pytest/
  testcase.yaml
  test_hello_world.py
```

```yaml
  - id: hello_world.pytest
    harness: pytest
    timeout: 180
    project_dir: ../project
    harness_config:
      pytest_root: .              # 相对 testcase 文件
      # pytest_args: [-x, -k, "smoke"]
```

```python
def test_the_console_is_bidirectional(dut):
    dut.send_line("")                      # 先问
    assert dut.expect(r"msh />", timeout=10), "the shell did not answer"
```

`dut` fixture 由框架自动加载（无需 `conftest.py`），它接到的是
**runner 已经申请好的那个 testbed**，不是新申请一块板子。

框架会通过 `SIFLI_TEST_OUT_DIR` 把本次运行中该实例的产物目录传给 pytest 进程。
用例可以把自己生成的文件放在这里，和该实例的 `device.log` 保存在一起。runner 会在套件结束后创建这个目录，
因此写文件前需要由用例先创建目录：

```python
import os

out_dir = os.environ["SIFLI_TEST_OUT_DIR"]
os.makedirs(out_dir, exist_ok=True)
with open(os.path.join(out_dir, "capture.bin"), "wb") as artifact:
    artifact.write(frame)
```

该变量由 `sdk.py test run` 设置；手动启动 pytest 套件时可能没有这个变量。

可用方法：`expect(regex, timeout)`、`send_line()`、`write()`、`read()`、`drain()`、
`reset()`、`expect_unity_test_output(timeout)`、`symbol(name)`、`read_memory(address, length)`、
`stream(name)`（同一块板的另一路 console，见下文「同一 DUT 的第二路 console」），
以及 `dut.testbed_id` / `dut.platform` / `dut.build_dir`。

其中两个方法越过串口。`dut.read_memory(address, length)` 向实验台的探针读取目标 RAM 的字节，
因此要求 binding 里声明探针（`jlink:` 或探针烧录/复位）；没有探针的实验台会直接报错，
而不是静默跳过证据。`dut.symbol(name)` 从本次构建产物 ELF 解析地址，只需要构建目录（由 `sdk.py test run` 提供）。
普通符号只需要符号表；结构体成员（`dut.symbol("drv_lcd.debug_cnt1")`）通过 DWARF 解析，
因此还要求 ELF 保留调试信息——没有 `-g` 的构建或被 strip 的 ELF，成员形式会抛 `SymbolError`。

**`expect` 的两条语义**（都是承重的，写用例时要记着）：

- **游标只前进，跨用例延续。** `dut` 是 session 作用域的，所以"设备说了 X"
  指的是**从这条用例往后**说的。启动时留下的提示符**不会**满足后一条用例的
  `expect`——那是一个什么都证明不了的绿灯。想要新提示符就先 `send_line`。
- **同一次串口读取可能同时带来本条和下一条期望的文本。** 匹配是在累积缓冲上、
  从游标往后搜的，所以前一条不会把后一条的内容一起吃掉。别写成一条 `expect`
  只读一次就返回的实现——那是之前的一个真 bug：后一条会等满整个超时，
  报出来却是"设备什么都没说"，指向完全错误的方向。

**什么时候用**：断言依赖"先问再答"、要协调多块板、要驱动仪器、要重试。
纯断言场景用它只会更啰嗦，还要多装 pytest。

> `pytest` 不是框架的硬依赖：`console` 和 `unity` 以及框架自身的测试都是纯标准库。
> 装了 `install.ps1` 才会有 pytest（它已在 `tools/locks/default` 里）。

#### 用参考图检查相机采集结果（可选）

`tests/drivers/camera/camera_framework` 中的 `camera_framework.capture` 每次采集一帧。可以用以下两种方式指定参考图。

**通过 YAML 配置。** 在 `testcase.yaml` 的 `camera_framework.capture` 条目中，已有以下默认配置，与 `harness` 同级。`reference_images` 必须是非空路径列表，相对路径以 `testcase.yaml` 所在目录为基准。

```yaml
image_check:
  reference_images: ["../bt656/imgcheck/imgcheck.png"]
```

默认路径与 `bt656_driver.capture` 共用。请保留已有基准图。采集源、场景或分辨率不同时，请为当前用例单独指定路径，例如 `imgcheck/ov2640.png`，并在复测时将参考图放到该路径。

**仅在脚本中指定。** 可以删除该 YAML 配置，在 `pytest/test_camera_capture.py` 中将原有的 `prepare_image_check` 调用替换为以下代码。脚本中的相对路径以当前工作目录为基准，这里用 `__file__` 定位同一张参考图。

```python
reference = Path(__file__).resolve().parents[2] / "bt656" / "imgcheck" / "imgcheck.png"
references = prepare_image_check((raw_path, png_path, report_path), reference_images=reference)
```

显式传入的 `str`、`Path` 或非空路径列表或元组优先。若保留 YAML 配置，它仍须通过发现阶段校验。省略 `reference_images` 或传 `None` 时，函数读取运行器通过 `SIFLI_TEST_IMAGE_CHECK` 传入的配置。两处都未配置时，函数返回 `None`，脚本仍执行采集断言，本次不生成检测报告。

**先检查路径，再写文件。** 将原始帧、PNG 和 JSON 的全部输出路径传给 `prepare_image_check`。空列表、空白路径或输出与参考图指向同一文件（包括符号链接和硬链接）会触发 `ValueError`。保存 PNG 后，若 `references` 不为 `None`，脚本调用 `run_image_check(png_path, references, report_path)`。

**用第二帧复测。** 初始化 SDK 环境并配置好 lab agent 后，在 SDK 根目录运行以下命令。部署参考图后，运行 pytest 的 Python 环境需要安装 Pillow、`camera-health` 和 `vision-anomaly`。

```shell
python tools/sdk.py test run -T tests/drivers/camera/camera_framework -t camera_framework.capture -p sf32lb57-lcd_n16r16_dpi
```

1. 使用上面的示例路径，首次运行时让 `imgcheck` 目录为空或不存在。在 `SIFLI_TEST_OUT_DIR` 中查看 `camera_frame.rgb565`、`camera_frame.png` 和 `image_check.json`。此时检测结果应为 `SKIP`。
2. 确认首帧正常后，创建所需目录，将首帧 PNG 复制为 `tests/drivers/camera/bt656/imgcheck/imgcheck.png`。保持场景不变，重新运行同一命令采集第二帧。不要用待测帧作为自身的参考图。单张参考图适合验证流程，画质验收应使用多张独立采集且已确认正常的参考图。
3. 查看本次 `image_check.json` 的 `verdict`。`PASS` 表示两阶段均通过。`FAIL` 表示 `camera-health` 未通过（跳过第二阶段）或 `vision-anomaly` 判定异常。仅当所有参考图的父目录均不存在或为空时才记录 `SKIP`，此时只验证采集。目录已有内容却缺图、解码失败或检测异常会得到 `ERROR`。脚本的检测断言只接受 `PASS` 和 `SKIP`。

### 对端仪表：把第二块板子当对端（BLE / Wi-Fi）{#peer-instrument}

有些用例需要第二个射频：连接、服务发现、读写、通知（蓝牙），或者需要一个自己控制的
热点、一台能回显的服务器（Wi-Fi）。框架把那块板建模成**仪表**，而不是第二个 `dut`：

- 它不是 testbed——框架既不编译它、也不烧录它、也不复位它；
- 它跑一份**固定固件**，由实验室烧一次；
- 它在 binding 里和 DUT 一起声明；
- 测试通过它自己的控制台、按一套**行协议**驱动它。

**固件用哪个工程编。** 每个仪表一个工程，随仓库提供的有两个：BLE 的
`example/test/bt_peer/`、Wi-Fi SoftAP 的 `example/test/wifi_peer/`（自带 DHCP 与 echo 服务）。
同一份固件可以扮演多种角色，用**能力**表达；pytest fixture 以固件命名，能力作为它的参数——
这里用 `bt_peer:ble` 表示 BLE 对端。作为实验室的固定设备**烧一次**即可；用例既不编译也不烧录它。
**它也是代码**：改了仪表固件就要重新烧，命令集与它自己的用法记在各自的 `README.md` 里。

**协议。** 宿主与固件之间是一套行协议（`peer info`、`peer req <id> <op> ...`；设备回
`@info` / `@ok` / `@err` / `@evt`），响应按请求 id 配对，不再靠抓 ulog 文本。宿主实现位于
`tools/lab/instruments/peers/`；命令集、规则与宿主 API 见
[`tools/lab/runner/BT_PEER_DESIGN.md`](../../../../tools/lab/runner/BT_PEER_DESIGN.md)。
Wi-Fi 一侧共用同一套线上格式，操作是 `ap.start`（`ssid=` / `key=` / `mac=` / `ch=`）、
`ap.stop`、`ap.status`、`state.reset`。两套命令都靠同一份宿主层解析，所以换的是一个工程，
不是一套新机制。

**binding。** 仪表是 DUT 所在 testbed 上的一条 connection，带自己的串口：

```yaml
testbed:
  - id: sf32lb52-lcd_a128r16_01
    platform: sf32lb52-lcd_a128r16
    console: {port: COM5, baud: 1000000}
    connections:
      - fixture: bt_peer:ble
        console: {port: COM9, baud: 1000000}   # 仪表自己的 UART
```

仪表的端口只写在这里，用例仍然只写 `bt_peer:ble`。

**testcase。** 像其它 fixture 一样声明需求，并单独占一个条目，这样没有仪表的实验室仍能跑其它用例：

```yaml
  - id: ble_central_and_peripheral.peer
    harness: pytest
    tags: [pytest, ble, peer]
    harness_config:
      fixture: bt_peer:ble
      pytest_root: pytest_peer
```

这样分配只会在提供 `bt_peer:ble` 的 testbed 上成功；实验室没有仪表时，这一条在 open 阶段记为错误，其余用例照跑。

`fixture:` 的写法是 `name[@实例][:能力,能力]`：

- `bt_peer:ble`——要求具备 `ble` 能力的那台；实验室接的是 `bt_peer:ble,classic`
  也会满足它（能力按**子集**匹配，不会因为多了 `classic` 就分配不到）。
- `bt_peer:ble,classic`——两项都要有。
- `bt_peer@peer1:ble`——钉住名为 `peer1` 的那台（它的 `connections` 里也写 `bt_peer@peer1`），
  同时要求 `ble`。一台 testbed 接多台同名仪表时用它消歧；接错比不跑更糟。

**套件。** `bt_peer` fixture 返回一个 `BtPeer`；BLE 能力是 `bt_peer.ble`（`BleInstrument`）。
连接放在 session 作用域的 fixture 里而不是一条测试里，这样任何需要链路
的用例都能单独跑（`pytest -k gatt`）：

```python
@pytest.fixture(scope="session")
def connected_link(dut, bt_peer):
    ble = bt_peer.ble                              # 确认固件确实提供 `ble` 能力
    ble.reset()
    link = ble.connect(ble.strongest(ble.scan()))  # 扫描，RSSI 最强在前
    dut.expect(r"connected", timeout=30)           # DUT 连接成功后打印的那句
    return link

def test_gatt(bt_peer, connected_link):
    service = bt_peer.ble.discover(connected_link, service_uuid)   # UUID 从 DUT 侧读
    handle = service.value_handle()
    bt_peer.ble.write(connected_link, handle, b"\x22\x00\x00\x00")
    assert bt_peer.ble.read(connected_link, handle) == b"\x22\x00\x00\x00"
```

`scan / strongest / connect / discover / read / write / subscribe / wait_notification` 每条对应一个协议操作；
解析都在仪表层里完成，BLE 用例不必各写一遍。对端是 **session** fixture，它的游标和 `dut` 一样只前进。

随仓库的 `example/ble/central_and_peripheral/pytest_peer/` 套件则是按顺序写成一串测试、并在文件开头声明了这一点——
一条线性场景这样读更顺。上面 `connected_link` 的写法是"某条用例必须能单独跑"时才需要的。

**经典（BR/EDR）半边。** 带经典栈的镜像在 `@info` 里声明 `ble,classic`，并在经典半边的 init 成功后追加
`btc=1`（事件回调与 IPC 对象都就位；init 失败的镜像不发，SPP 用例的显式
`btc=1` 断言会在第一条 `btc.*` 之前抓到）。
`btc=1` 仍不代表栈已就绪，栈是否可用由第一次 `btc.*` op 回答；`bt_peer.classic` 随后交出
`BtClassicInstrument`（inquiry、connect/disconnect、SPP 收发），用的是同一条 console 流，所以双模用例
声明 `fixture: bt_peer:ble,classic` 并同时使用两个子 API。在只有 BLE 的镜像上访问 `.classic` 会在能力门
报错，而不是等到第一条 `btc.*` 命令才失败。带经典能力的镜像是同一份固件的 58X 构建；完整示例见
`example/bt/spp/pytest/`，`btc.*` 命令表（UUID 字节序、link 命名空间、行预算；含 `btc.pair`——
SPP 连接前必须先配对）在 `example/test/bt_peer/README.md`。

用例用了 `bt_peer` 却没有在 testcase 里声明 `fixture: bt_peer:ble` 时，fixture 会 **skip** 并说明原因——
那是漏声明，不是测试失败。

> **已知陷阱，尚未修复：** harness 以 pytest 子进程的退出码作为判据，而 skip 的退出码是 0，
> 所以上面的运行会被记为 **PASS**。一条从未真正执行断言的用例也可能显示为绿。计划中的修复
> （严格模式：框架驱动的运行中任何 skip 都转成失败；手工跑 pytest 仍可 skip）是
> [`tools/lab/runner/DESIGN.md`](../../../../tools/lab/runner/DESIGN.md) 里“TODO：pytest 的 skip 不是 PASS”
> 一节。在修复前，不要用 `skip` 表示“未验证”。

**仪表的日志也会留下。** 用例结束时，runner 会在释放 testbed 之前把测试打开过的每个仪表控制台读回来，
和 `device.log` 写在同一个目录，文件名为 `<fixture>.log`（这里是 `bt_peer-ble.log`；spec 里的 `:` 在文件名中
不可移植，会被规整掉）。这样双射频的问题
可以两边对照着看，而不是只读一边对另一边的转述。用例没打开过的流不产生文件——空文件会被读成"仪表没说话"。

**需要知道的约束：**

- 仪表控制台在 **agent 那台机器**上打开（端口写在 binding 里），所以 agent 可以远程。
- 用例按 **RSSI 最强**选广播，因为 agent 不知道 DUT 的蓝牙地址。请把仪表放在 DUT 旁边；
  一旦连到别的板，失败会出现在 DUT 侧的 `connected` 断言上，而不是静默通过。
- 一条 `bt_peer:ble` connection 必须唯一对应一台仪表；fixture 就打开那一个实例。同一用例声明两次是错误，
  不会随便挑一个。
- 框架不复位仪表。两次运行之间的恢复是实验室的事（断电重上），或者靠 DUT 自己复位把链路断掉。
- **两块同型号板出厂 MAC 常常相同。** 让第二块板当 AP 时，必须给它换一个地址
  （`rt_wlan_dev_set_mac()`，要在起 AP **之前**调），否则 AP 的 BSSID 就是 DUT 自己的地址，
  认证会被对端以"不允许自己认证自己"拒掉。改完还有一步：同步 lwIP 那份 `netif->hwaddr`
  （`netif_find("<接口名>")` 后 `rt_memcpy`），因为主机侧的帧用那份地址盖源 MAC——不同步的
  现象是"关联成功、DHCP 拿不到地址、ping 全丢"，而扫描、关联、握手全都是好的。这类用例
  建议显式断言对端确实跑在你指定的地址上。

### USB 主机侧观测（`usb_host`） {#usb-host}

设备类例程只靠 DUT 控制台只能证明一半，另一半是**主机**看到的证据：板子作为 USB 设备枚举后，Windows 看到的
PnP 身份、CDC COM 口、挂载的卷、HID usage。`usb_host` 是 **testbed 级能力**，不是仪表：由 Lab Agent 所在的
机器观测 DUT 的 USB 口，因此 runner 与 agent 可以不在同一台机器上。它没有要烧的固件，也没有行协议，
用例只写 `usb_host`。

**binding。** 在 DUT 所在 testbed 上声明成一条 connection，`usb:` 选项挂在这条 connection 下面：

```yaml
connections:
  - fixture: usb_host          # 裸写，不带 :能力
    usb:
      backend: auto
      exclude_ports: []          # 只追加端口；控制台/仪表/下载口会自动保留
      allow_fixed_drives: false
      max_file_bytes: 4194304
      serial_baud: 115200
```

必须写 **`usb_host`，不要写 `usb_host:xxx`**：`fixture:` 的语法会把 `:` 后面的部分当成能力/总线校验，
所以后缀是接线错误，不是参数。`usb:` 块必须挂在 connection 下——写在 testbed 级会在 binding 加载时被拒绝。
DUT 控制台、仪表控制台和下载口会自动保留；`exclude_ports` 只是在此外再追加端口。

**testcase。** 在 `harness_config.fixture` 里声明需求；同时还要用仪表时写成列表：

```yaml
harness_config:
  fixture: usb_host
  # 或带仪表：fixture: [usb_host, bt_peer:ble]
  pytest_root: pytest
```

**套件。** `usb_host` fixture 返回一个 `UsbHost` 客户端；每次调用都走 agent 的 HTTP API。

```python
def test_cdc_frame(usb_host):
    dev = usb_host.wait_for(vid=0x38F4, pid=0xFFFF,
                            serial="2022123456", require_com=True, timeout=30)
    with usb_host.serial(dev) as port:
        port.set_dtr(True)
        frame = port.read_exact(2048, timeout=5)
    assert frame[:10] == b"1234567890"

def test_msc_readme(usb_host):
    dev = usb_host.wait_for(volume_label="SiFli MSC", timeout=30)
    volume = usb_host.volume(dev, timeout=20)
    text = volume.read_text("README.TXT")
```

**按 VID/PID + `iSerialNumber` 匹配，不要按产品名匹配。** Windows 给这类设备绑定类驱动，所以 PnP 里的
产品串是 INF 描述（"USB Serial Device"），不是固件里的 iProduct。`class` 是 Python 保留字，要用映射形式
传：`match={"class": 10}`。

**失败语义。** fixture 会 **raise，不会 skip**：fixture 未声明、agent 不支持该能力、或 agent 太旧没有这些路由，
都是错误，而不是“没跑”。`port_denied` 是可重试的 `UsbConflict`（操作系统拒绝打开，限时重试即可）；
`forbidden_port` 与 `path_denied` 是永久的 `UsbDenied`。不要用 `skip` 表示“未验证”——上面那个陷阱同样适用。

**实验台约束：烧录或复位不是主机可见的断开。** SoC 重新初始化了 USB 栈，但 D+ 不掉电，Windows 仍用旧地址和
旧配置：PnP 里设备还在、`CreateFile` 也成功，可 `SetCommState` 每次都报 `WinError 31`。所以设备类用例运行前
需要一次主机可见的重枚举。已验证的流程是：先拔掉 DUT 的 USB 数据线，启动 `sdk.py test run`，在枚举等待窗口内
把线插回。自动重枚举（提权重启设备、可控 hub/VBUS、`--reuse` 模式）仍是 TODO，见 `tools/lab/runner/DESIGN.md`
的“TODO：烧录/复位后的主机可见重枚举”一节。

**完整契约。** HTTP 端点、错误码、客户端 API 与每个例程的检查点见
[`docs/design/usb-host-observation.md`](../../../design/usb-host-observation.md)。该文件是仓库内的设计记录，
不随文档站发布——与 `BT_PEER_DESIGN.md` 的安排相同。

### 同一 DUT 的第二路 console：`consoles:` 与 `dut.stream()` {#named-consoles}

有些用例必须同时看**同一块板**的两路 UART：多核芯片上 HCPU 走主 console，LCPU（或 ACPU）
在另一路说话。这既不是第二个 `dut`，也不是仪表——它是被测板自己的又一路 console，所以在
binding 的 testbed 上声明，用已有的 `dut` 去读。

**binding。** 这路 console 按它服务的**角色**命名（`lcpu`、`acpu`），不要按 UART 实例命名。
一个物理端口只挂一路 stream（主 `console:` 也算），而 58X 上 LCPU 与 ACPU 的 console 共用
UART4——所以那个端口只能命名成其中一个角色，要测另一个角色得换一份 binding 或换一块板：

```yaml
testbed:
  - id: sf32lb58-lcd_n16r32n1_qspi_01
    platform: sf32lb58-lcd_n16r32n1_qspi
    console: {port: COM6, baud: 1000000}        # 主 console（HCPU UART1）
    consoles:
      - {name: lcpu, port: COM7, baud: 1000000}  # LCPU UART4
```

名字在 testbed 内唯一，且不能叫 `dut`（主 console 保留的 stream 名）。命名 console 用了主
console 或另一路命名 console 已占的端口时，binding 加载就会拒绝：两个读者抢一个串口会拆包
或丢字节，所以这是错误，不是竞态。
`python tools/lab/agent/cli.py -c <文件> --list` 会把它显示为
`consoles   : lcpu=COM7@1000000`。

**testcase。** 声明用例需要什么。它是**需求**，不是接线，所以只写角色、永远不写端口：

```yaml
tests:
  - id: data_service.pytest
    harness: pytest
    project_dir: project/hcpu
    consoles: [lcpu]
    harness_config:
      pytest_root: pytest
```

`sdk.py test plan` 与 `sdk.py test run` 会在**构建之前**拿它与 agent 的 `/testbeds` 比对：
平台上没有 testbed 声明 `lcpu` 时直接拒绝，并把各 testbed 实际声明的 console 列出来。
`test plan` 会拒绝整份计划（逐条列出这些用例）；`test run` 把它们记为 plan 阶段的错误，
其余用例照常构建和运行，所以一个拼错的 console 名字不会连累其他用例。这条用例不会被构建
或烧板。这是“存在性”检查：同一 platform 有多台 testbed 时，只要有一台声明即可，分配可能选中另一台；
那次运行会在打开 console 时（构建之后、复位之前）明确失败。不写这个字段就是旧行为：
runner 只打开主 console，套件调用 `dut.stream("lcpu")` 时会在运行期明确告诉它用例没有声明。
以随仓库的用例为例，预检命令是
`sdk.py test plan -T example/multicore -t data_service.pytest -p sf32lb58-lcd_n16r32n1_qspi`。

**套件。** `dut.stream(name)` 返回一个与 `dut` 同 API 的视图（`expect`、`read`、`drain`、
`send_line`……），有自己的缓冲和只前进的游标，读一个核不会消费另一个核的内容。
断言失败的消息带名字前缀（`lcpu: ...`）：

```python
def test_trigger_from_lcpu_console(dut):
    lcpu = dut.stream("lcpu")
    lcpu.send_line("trigger")
    dut.expect(r"data ntf:\d+", timeout=10)
```

只能寻址用例声明过的名字。`harness_config.fixture` 仍然只表示仪表，可以和 `consoles:`
同时出现。`consoles:` 只对 `pytest` 用例有效：`console` 与 `unity` 按设计只读一路 console，
discovery 会直接拒绝它们声明 `consoles:`，而不是静默忽略。完整示例是
`example/multicore/data_service/`（在 LCPU shell 敲 `trigger`，在 HCPU console 上断言）。

**打开顺序与日志。** backend 在主 console 之后、**复位之前**打开声明的命名 console，
所以在走探针复位的台架（`reset: jlink`）上，套件开始运行时另一个核的启动输出已经在 agent
的缓冲里。`auto` 台架则是在任何 console 打开之前镜像就已启动，启动期输出可能看不到——
主 console 也是同样情况。主 console 仍是 `device.log`；每一路命名 console 在旁边写成
`<name>.log`（这里是 `lcpu.log`），并走同一套脱敏。

**兼容性。** 协议不升（仍为 4）：`consoles` 是 `/testbeds` 的加法字段。旧 SDK 会忽略它；
新 SDK 配旧 agent 时看不到 console，声明了的用例在 plan/run 预检阶段就被拒绝，而不是
在套件里失败。

**只支持单 DUT。** 成对用例（`dut:` role）不能声明 `consoles:`——命名 console 属于某一块板，
而两个 role 目前还没有各自可寻址的 console；discovery 会拒绝这个组合。

### PPK2 供电与电流测量（`ppk2`） {#ppk2}

有些实验台用 Nordic Power Profiler Kit II 代替 DUT 的电池。`ppk2` 就是这类实验台的 testbed 级能力：
agent 用 PPK2 给板子供电，并能测量它的电流。供电是**基础设施**——agent 在 allocation 时按 binding
的电压上电，所以 console、unity、烧录等 run 都不需要声明；测量或改电压是**可选动作**，要写
`fixture: ppk2`。

**接线要求。** PPK2 的 VOUT/GND 接电池端子；DUT 的 USB VBUS 不得与同一根电源轨并联，否则读数
包含 USB 供电，两个电源还会互顶。

**binding。** 作为 DUT testbed 的一条连接声明，`ppk2:` 选项挂在该连接下：

```yaml
connections:
  - fixture: ppk2               # 裸写，不带 :能力
    ppk2:
      port: COM7                # 只接一台 PPK2 时可用 auto
      voltage_mv: 3300          # 必填：这块板的电池电压，800-5000
      max_capture_s: 30         # 可选：1-3600（默认 30）
      retention_days: 7         # 可选：正整数（默认 7）
      max_spool_mb: 512         # 可选：16-4096（默认 512）
      max_artifact_mb: 2048     # 可选：32-65536（默认 2048）
```

`ppk2:` 块写在 testbed 上、缺 `voltage_mv`、电压越界、或出现未知键，都会在加载 binding 时被拒绝。

后端支持分块流式采集时，Lab Agent 会把 100 kHz 原始帧异步落盘到该 token 私有的临时 `spool/`
目录（受 `max_spool_mb` 限制，默认 512 MB，约对应 400 KB/s 下 22.4 分钟；如需跑满 3600 s
请相应调高该值），停采时逐块解码并顺序写出 `raw.f32`/`logic.u8`，在发布终态前自动清理
`spool/`。不支持分块回调或无可用校准信息（`current_calibration()`）的后端回退到内存路径，上限仍为
120 s。每个 testbed 的产物总大小受 `max_artifact_mb`（默认 2048 MB）限制：超限时按 `mtime`
对非活跃产物执行 LRU 淘汰并保留活跃（未关闭）的 token；若活跃产物已占满配额则拒绝新采集并
返回 `Ppk2TooLarge`（`retain_samples=True` 时临时 spool 上限还会按 `1.25x` 膨胀系数钳制在剩余
产物配额内）。摘要分位数在 2,000,000 样本
（100 kHz 下 20 s）以内精确计算；更长采集自动切换至确定性 32,768 桶有符号对数直方图
（约 256 KB 内存，`|x| >= 10 uA` 时相对误差 `< 0.05%`）。落盘的 `raw.f32`、`logic.u8` 与
`.ppk2` 仍保持 100 kHz 无损数据。

**套件。** 先声明 fixture，再把要测的动作包在一次采集里；数字在块结束后读：

```python
def test_advertising_current(dut, ppk2):
    with ppk2.measure("advertising", timeout=10.0) as m:
        dut.send_line("ble adv on")
        time.sleep(2)
    assert m.mean_ua < 500
    assert m.p99_ua < 2000, m
```

`ppk2.measure_for(10)` 测固定时长；`ppk2.voltage(3800)` 在块内改电压、退出时恢复；
`ppk2.cycle()` 给 DUT 断电再上电。`m.load_samples()` 取回原始 float32 微安序列，
`m.save_csv(path)` 写出 1 ms 均值。

`m.save_ppk2(path)` 把全速采样写成 Nordic Power Profiler 的 `.ppk2` 会话文件，可直接在
App 里打开波形。已经存成 CSV 的采集可以用 `lab.instruments.ppk2.file` 里的
`convert_csv_to_ppk2(src, dst)` 转成会话文件；由于 `save_csv` 写的是 1 ms 均值，转出的
会话是 1 kS/s，而不是全速波形。CSV 的采样周期必须对应 App 支持的采样率
（1/10/100/1k/10k/100k S/s）；`save_csv` 默认的 1 ms 得到 1 kS/s。

**数字通道。** PPK2 在测电流的同时采样 8 路数字输入，每次采集都会带上，不需要额外声明或
命令。把 DUT 的 GPIO 接到 PPK2 的数字输入（0–5 V 逻辑电平），再通过测量对象读回：

```python
with ppk2.measure("wake", timeout=10.0) as m:
    time.sleep(0.5)
    dut.send_line("gpio wake")          # DUT 拉高 D1
rises = m.digital_edges("D1", edge="rising")
assert len(rises) == 1, m
start_s, end_s = m.window_around(rises[0], before_s=0.01, after_s=0.05)
assert m.mean_between(start_s, end_s) > 3 * m.mean_ua
```

`m.channel_bits("D0")` 是电平序列；`m.digital_edges(ch)` 返回电平变化的样本下标
（`edge="rising"`/`"falling"`/`"both"`，以第一个样本为基准），`m.digital_edge_times(ch)`
给出对应的秒数。`m.current_crossings(threshold_ua)` 找电流越过某个值的样本（不做插值），
`m.window_around(index, ...)` 把样本下标变成钳制在采集范围内的 `(start_s, end_s)`。
`m.save_csv(path, include_logic=True)` 会在电流列后追加 `D0`..`D7`，取每个周期**末尾样本**
的电平；`m.save_ppk2(path)` 与 `convert_csv_to_ppk2` 会把通道写进会话文件，App 会在电流
下方画出这些通道。用 `retain_samples=False` 保存的采集、或无法解码数字输入的 backend
没有这些通道：此时 `m.digital_channels` 为 `0`，通道方法抛 `Ppk2Capability`，而不是返回
全低。

**生命周期。** allocation 时重新设定 `voltage_mv` 并上电；release 时断电。agent 在两次 run 之间
保留 PPK2 的串口（关掉会让设备重新枚举），所以要在 Nordic Power Profiler 里手动测之前先停 agent。
采集武装期间改电压或开关电会被拒绝（`409 busy`）。

**失败语义。** fixture 会 raise，不会 skip。样本数低于墙钟期望的 95%，或高于 105% 再加 60 ms 尾量，
都会以 `Ppk2CaptureError` 失败，而不是返回错误读数；电压越界是 `Ppk2Capability`。采样率固定
100 kHz，30 s 原始 float32 约 12 MB。agent 侧需要 numpy（已在 SDK 的 Python lock 里）；更新
checkout 后先重新执行 `export.ps1` / `export.sh`，再重启 agent。

**完整契约。** 路由、错误码、客户端 API 与后端边界见随实现保留的 PPK2 设计记录
`docs/design/wip/ppk2-fixture.md`（工作文档，不随文档站发布）。

### LVGL 界面自动化（`lvgl`）{#lvgl-autotest}

> 同一套 UI 脚本要同时跑真板和 `qemu_system` 时，优先用 4.2 节的跨载体 `ui` fixture；下面的 `lvgl` fixture 是直接驱动固件 `lv_autotest` agent 的低层接口（真板 / 强制 `SIFLI_TEST_UI=firmware` 时底层仍由它实现）。

测界面例程光看串口日志不够：你得能点屏幕、滑列表，能知道当前画面上摆了哪些控件和文字，必要时还得把屏幕画面截回来，确认没有黑屏、白屏或花屏。

在 `testcase.yaml` 里用 `extra_configs` 打开 `CONFIG_LVGL_USING_AUTOTEST=y`（适用于使用 SDK `PKG_USING_LITTLEVGL2RTT` 适配层的 LVGL v8 与 v9 工程，正常编译默认关闭），再在 `pytest` 里直接取 `lvgl` fixture 就能写测试，不用改例程源码和它自己的 `proj.conf`。

```yaml
tests:
  - id: lvgl_example.ui
    harness: pytest
    timeout: 120
    project_dir: ../project
    extra_configs:
      - CONFIG_LVGL_USING_AUTOTEST=y
    harness_config:
      pytest_root: .
```

`lvgl` fixture 由框架自动加载（无需 `conftest.py`）。一条典型的界面用例就是“等首帧出来 → 找控件并操作 → 核对界面文字或局部画面变化”：

```python
import os
from lab.runner.suite_helpers.lvgl_image import is_blank_or_solid, region_diff

def test_button_switches_page(lvgl):
    lvgl.wait_ready(timeout=15)

    before = lvgl.snapshot()
    assert not is_blank_or_solid(before), "initial screen is blank"

    # LVGL 按钮的文字在子节点 label 上，直接点该标签即可命中按钮中心
    next_label = lvgl.find_widget(type="label", text="Next")
    lvgl.tap(next_label)

    # 页面即时切换后查找新标题（若界面带延迟动画，可循环查询等待它出现）
    label = lvgl.find_widget(type="label", text_contains="Page 2")
    out_dir = os.environ.get("SIFLI_TEST_OUT_DIR", ".")
    after = lvgl.snapshot(save_as=os.path.join(out_dir, "page2.png"))
    assert region_diff(before, after, roi=label) > 0.02
```

除了上面的单击和截图，它还能覆盖界面测试里常见的几类操作（具体参数直接看 `tools/lab/runner/suite_helpers/lvgl.py` 与 `lvgl_image.py`）：

- **输入不止能点按钮**：除了单击，还支持双击、长按、按设定时长和步数滑屏拖拽，以及模拟实体按键和旋钮正反转。点按时可以直接把刚查出来的控件传进去（自动点它的可见中心），不必手写死坐标。
- **查控件只看真正露在屏幕上的部分**：可以按控件类型、文字、选中或焦点状态来找；列表里滚出屏幕外的项会自动剔除，浮在顶层的弹窗和键盘也能一起查到。
- **画面可以截全屏，也可以只截某块区域**：截回来就是普通的图片对象，既能存成 PNG 留档，也能直接判断是不是纯色空屏、对比操作前后某一块区域有没有变化，或者和留存的基准图算相似度。此外还能读累计刷帧数与实时帧率、当前活动页面、剩余堆内存，或顺手调例程自带的串口命令。

**写用例时留意三点：**

- **不用自己算屏幕旋转**：查出来的控件位置和点按坐标一律按正方向屏幕看，横竖屏转换由固件内部处理；当控件文本超过 32 字节行内回传上限时，`text="..."` 精确匹配仍能通过长度与哈希核对完整全文，子串或正则筛选则只看行内前缀。
- **固件一崩当场停**：运行中串口只要打出断言失败、硬件异常或看门狗复位，用例立刻判败退出，不用等满超时再去翻日志。
- **专测休眠的用例要先松开唤醒锁**：为了防止板子空闲睡着后关掉串口、导致后续测试命令发不进去，开启测试开关后默认会挡住深睡；如果用例本身就是要测休眠，先发一句 `lvgl.run_cmd("ui_input pm 0")` 放开即可。（两块板成对测试时没有单一的 `lvgl` fixture，从 `lab.runner.suite_helpers.lvgl` 导入 `LvglSession`，对目标角色单独构造 `LvglSession(dut["<role>"])` 即可。）

### 逻辑分析仪（`logic_analyzer`） {#logic-analyzer}

接在 DUT 上的逻辑分析仪也是 testbed 级的主机侧能力：分析仪归 agent 所有，由 agent 调
`sigrok-cli`，套件只发采集请求。套件自己绝不启动 `sigrok-cli`，因此 runner 可以在另一台机器上。

**接线。** 把探针接到待测信号。使用 Kingst LA2016 时，agent 占用设备期间要关掉 KingstVIS：
厂商工具在运行时，`arm` 会返回 `409 busy`（除非设了 `allow_kingstvis`）。agent 需要
`sigrok-cli` 0.8.0-git 或更新版本（0.7.x 没有 `kingst-la2016` 驱动）与 libsigrok 0.6.0-git。

**固件。** libsigrok 从目录加载设备的 FX2LP 固件与 FPGA 位流。agent 按以下顺序查找：

1. `la:` 块里的 `firmware_dir`；
2. 环境变量 `SIGROK_FIRMWARE_DIR`；
3. `%LOCALAPPDATA%\sigrok-firmware`，再 `%APPDATA%\sigrok-firmware`（Windows）。

LA2016 需要 `kingst-la-01a2.fw` 与 `kingst-la2016-fpga.bitstream`。用 sigrok-util 的
`sigrok-fwextract-kingst-la2016` 从 Linux 版 KingstVIS 包里一次性提取，放到 agent 可读的目录。

*Windows 注意：* 从 Claude 桌面应用启动的工具看到的是私有的 `%LOCALAPPDATA%`，它在
`AppData` 下创建的目录在资源管理器里不可见，且会随应用卸载消失。把固件放在普通路径
（例如 `C:\Users\<你>\sigrok-firmware`），并用 `firmware_dir` 指向它；不要依赖 `AppData` 兜底。

**binding。** 作为 DUT testbed 的一条连接声明：

```yaml
connections:
  - fixture: logic_analyzer     # 裸写，不带 :能力
    la:
      driver: kingst-la2016
      conn: "2.5"               # sigrok-cli --scan 报告的 bus/address
      firmware_dir: C:\Users\me\sigrok-firmware
      samplerate: 48000000      # 默认值；采集可以覆盖
```

`la:` 块写在 testbed 上、出现未知键、或通道名不是标识符，都会在加载 binding 时被拒绝。
接了多台分析仪时用 `conn` 指定一台。

**套件。** 先声明 fixture，再把要测的动作包在一次采集里；结果在块结束后读：

```python
def test_pwm_output(logic_analyzer):
    with logic_analyzer.capture(channels=["CH0"], samplerate=1_000_000,
                                trigger={"CH0": "rising"}, time_s=0.01) as cap:
        pass
    assert cap.channels["CH0"].edges > 10, cap.summary
```

`capture()` 在进入时武装、退出时等待；块内抛异常会先停止采集再原样抛出。动作需要在块外
发生时可改用 `arm()` / `wait()` / `stop()`。`decode=`（或
`logic_analyzer.decode(capture, stack)`）跑 sigrok 协议解码；
`cap.read_artifact("npz")` / `cap.save_artifact(name, path)` 取回保存的采集，runner 侧不物化
采样数组。

**用波形软件打开采集。** 两种文件，因为常用的两个软件各读各的，互不认对方的格式：

```python
cap.save_kvdat("pwm.kvdat")   # Kingst VIS：其"打开"对话框只列 *.kvdat/*.kvset
cap.save_srzip("pwm.sr")      # PulseView：sigrok 的 srzip 会话文件
```

两个文件都在 runner 侧由采集的边沿和每通道的起始电平写出，波形、时序与起始相位都不丢。
`.kvdat` 直接由边沿写出；srzip 每采样每通道一位，写出时会分配这块缓冲（14M 采样 ×
12 通道约 28 MB），耗时是秒级。通道名取自 binding 的 `la.channels`（`CH0: USB_DP`，由
agent 随 capabilities 上报），软件里显示的就是探到的信号名；binding 没命名的通道保留
`CH<n>`。这张表在 DUT 自己连接的 `la:` 块里，写的是 DUT 的信号名而非实验室的设备清单，
runner 侧不持有板卡分配。两个文件的时间零点都是采样 0，即 sigrok 采集的起点。

`save_kvdat` 把电平写进每个通道块，`save_srzip` 每采样每通道一位（超过 8 通道时 `unitsize`
增大）。两者都不是有损副本：读回任一文件都能完整重现采集的边沿与电平；`.kvdat` 的数据段
（文件头与各通道块）已与 Kingst VIS 自己保存的文件逐字节核对。

**触发语义。** `trigger={"CH0": "rising"}` 会传给分析仪，但 `cap.trigger_armed` 只表示
请求里带了触发：无论触发是否真的发生，sigrok-cli 与 Kingst 驱动的输出都一样。需要确认事件
真的发生的套件，必须自己检查采集到的波形。

**失败语义。** fixture 会 raise，不会 skip。没有设备、缺固件或 agent 版本过旧是
`LogicAnalyzerUnavailable`；设备不支持的通道或采样率是 `LogicAnalyzerCapability`；已有采集
武装时再武装是 `LogicAnalyzerBusy`；等待超时是 `LogicAnalyzerTimeout`。agent 按
`retention_days`（默认 7 天）保留产物。

**完整契约。** 路由、错误码、客户端 API 与后端边界见随实现保留的逻辑分析仪设计记录
`docs/design/wip/logic-analyzer-fixture.md`（工作文档，不随文档站发布）。

### 负向验证：提交前必做

一个过于宽松的用例，在正常设备上同样会 PASS，所以“上板跑绿”不能证明断言是对的。
提交前必须做一次反向验证，并回答一个问题：**什么坏行为还能让这条用例通过？**
答得出来，就说明断言还不够强。

`console` 用例可以完全离线做，不必占板子：把合成转录喂给真实的 `ConsoleMatcher`，
确认该失败的情形确实失败。四种残缺都要过一遍（首份、中间份、末份缺内容，顺序打乱）。

**多 occurrence 的陷阱**：`ordered` 不绑定“同一次 occurrence”。后面的条目只要求在
游标之后能找到文本，所以前一份缺内容时，它会借用下一份的——例如把一份报告拆成
`CPU Usage:` + `run_time` + `tidle` 三组，第一份只打印标题、第二份完整时，
`run_time`/`tidle` 会从第二份取到，用例仍然通过。要断言“某一份是完整的”，
必须把这一份锚定在一次匹配里（如以启动横幅为唯一锚点，并用 `(?!...).` 禁止跨越下一个
标题），或者改用 `pytest` 按标题切分、逐块断言——后者通常更好读。

`pytest` / `unity` 用例至少手动改坏一次期望（或让命令失败），确认会 `FAIL`，再改回。

提交前检查：

- [ ] 正常路径已在真板（或对应载体）上 PASS
- [ ] 已构造至少一种“功能坏掉”的输入，用例确实 FAIL
- [ ] 多 occurrence 断言过了首/中/尾残缺与乱序矩阵
- [ ] 期望串来自实际 `device.log`，不是从源码或 README 推导
- [ ] 能回答：什么坏行为还能让它通过？

---

## 7. 写板上 Unity 单测

工程模板看 `example/test/unit_test/`。

```c
/* 一个用例就是一个函数 */
void test_lz4_roundtrip(void)
{
    TEST_ASSERT_EQUAL_INT(orig_len, LZ4_compress_default(src, dst, orig_len, cap));
}

/* 断言的写法见 Unity 文档；失败会带 file:line */
```

**注册表是生成的，不用手写。** `src/SConscript` 用 `test_registry.action(...)`
读这个工程**实际参与编译的** `test_*.c`，产出 `unity_suites_gen.c`
（`sifli_unity_cases[]` 数组——普通数组不是链接段，所以不需要改任何链接脚本）
和一份同名 `.json` manifest。

于是一个用例只声明一次：它的定义。suite 名和 case 名按下面的规则推出来，
只有想要的名字和推出来的不一样时才需要多写一行提示：

| 想要 | 怎么写 |
|---|---|
| suite 名 | 文件名取 `test_<suite>.c`；文件名不合适时在文件里写一行 `suite: <name>` |
| case 名 | 函数名去掉 `test_<suite>_`（`test_lz4_roundtrip` → `roundtrip`）；想要别的名字时，在函数上方的注释块里写一行 `case: <name>` |

```c
/* Malformed input has no partial success: the parser must report NULL.
 *
 * case: malformed
 */
void test_cjson_malformed_returns_null(void)
```

提示必须**独占一行**（写成 `/* case: malformed */` 也行），这样散文里出现的
"case:" 不会被当成提示，而且它只作用于紧跟在下面的那个函数。

**平台门控也是自动的**：某个 suite 的模块在这个载体上编不了，就在 `src/SConscript`
里 `SrcRemove` 掉它，它随之从注册表消失——不再需要在注册表里写一遍 `#if`。

`proj.conf` 里开：

```
CONFIG_RT_USING_UNITY=y
CONFIG_USING_TEST_FWK=y
```

设备侧命令：`unity_run [suite|case|suite.case]`、`unity_list`。

**注意 EOL**：`rt_kprintf` 会把 `\n` 展开成 `\r\n`，`middleware/test_fwk` 已处理，
宿主解析器也同时容忍 LF 和 CRLF。

### 7.1 打桩：CMock

> CMock 本身与 `mock_*.c/h` 生成物在更早的提交里入库；下面这两个示例工程**还没进树**，
> 这些命令跑不起来——**进树进度只记在第 11 节**。工程落地前，生成方式与现有 mock 见
> `middleware/test_fwk/mocks/README.md`。表格记录的是预期的形态。

要测的分支在台架上复现不出来时（"擦除失败""写超时""ID 不匹配"），把那个依赖换成
CMock 生成的 mock。两个示例工程（尚未进树）可以用来参照形态：

| 工程 | 打什么 | 用例数 |
|---|---|---|
| `example/test/cmock_unit/` | 中间件函数（`circular_buf_*`、`ipc_hw_*`） | 5 |
| `example/test/hal_mock/` | **HAL 函数**（`HAL_QSPI_GET_SR`） | 3 |

```bash
# 尚未实现——仅记录预期形态
sdk.py test run -T example/test/cmock_unit
sdk.py test run -T example/test/hal_mock
```

两条都要用**带芯片身份的板子**（见 4.1），因为被测模块会 include `bf0_hal.h`。

**机制是"不编译被 mock 的实现"，不是拦截**：`SOC_QEMU` 让
`drivers/SConscript` 整树跳过 `drivers/`，镜像里没有任何 HAL 实现，
所以 mock 就是那个符号的唯一定义——不重复、不靠 weak、不碰 ROM 表。
（跳过是默认：工程声明 `QEMU_HAL_DRIVER_ENABLED` 就能把整棵树要回去（`cmsis/` 除外），见 7.2；
`hal_mock` 没有声明它，上面说的正是它的情形。）

三个实际会咬人的点：

1. **mock 的体积**。CMock 没有"只生成某几个函数"的开关，只能整头文件生成。
   `bf0_hal_mpi_ex.h` 声明了 593 个 API，生成物 588 KB，而用例只用 1 个。
   这是刻意的取舍（生成物入库、从不手改），但要心里有数。
2. **`GlobalExpectCount` / `GlobalVerifyOrder` 要测试工程自己定义**。开了
   `:enforce_strict_ordering` 后，生成的 mock 只 `extern` 声明并赋值它们、从不定义。
   链接错误只说符号名，很容易误判成缺库。
3. **`_CallCount()` 不是调用次数**，是 callback 调用计数，普通 `_ExpectAndReturn` 下恒为 0。
   要证明"被调用过"，靠 `_Verify()` 消费期望（tearDown 里调），加上
   `:fail_on_unexpected_calls`。

**写完一定要做反向验证**：故意让 mock 的期望不匹配，用例必须 FAIL。
不做这一步就证明不了 mock 真被链接进去——如果链进去的是真实实现，改 mock 不会有任何反应。

细节（生成器怎么跑、`:strippables` 怎么写、芯片身份为什么必须来自板子、
链接期闭包为什么只有 2 个符号）见 `middleware/test_fwk/mocks/README.md`。

### 7.2 实跑 HAL：把寄存器落到 RAM

7.1 把 HAL 的某个**函数**换成 mock，量的是调用它的人；这一节反过来，把 HAL 的**实现**编进镜像
执行。前者回答"HAL 报出这种状态时，驱动怎么做"，后者回答"驱动写给外设的那些字对不对"。
两件事互不覆盖：后者的断言粒度——写出去的确切字、通道落到的确切位置——台架上取不到。

**机制**：SiFli 的 HAL 是 STM32 式的——句柄里的 `Instance` 就是寄存器基址，驱动里每处访问都写成
`hptc->Instance->FIELD`。测试于是自己声明一块寄存器，把地址交出去：

```c
static PTC_TypeDef g_ptc_regs;
g_ptc.Instance = &g_ptc_regs;
HAL_PTC_Enable(&g_ptc, 1);
TEST_ASSERT_EQUAL_HEX32(expected, g_ptc_regs.IER);
```

驱动写进去的每个字都落在这个变量上。**不需要改链接脚本、不占保留内存、不做地址重映射**：
那块寄存器就是个普通变量，地址由链接器定，载体自己在 `0x40200000` 上的控制台离它很远。

**把 HAL 编进镜像**：`SOC_QEMU` 让 `drivers/SConscript` 整树跳过 `drivers/`，所以要在载体
的镜像里跑真实 HAL，得让工程把这个跳过收窄。做法是工程在自己的 `Kconfig.proj` 里声明一个开关：

```kconfig
config QEMU_HAL_DRIVER_ENABLED
    bool
    depends on SOC_QEMU
    default y
```

`drivers/SConscript` 读到它，就把整棵树按 SDK 自己的走法编回来（`cmsis/` 是唯一的例外：它那份芯片
bring-up 在载体上编不过，`startup_bf0_hcpu.S` 还会和载体自己的凑成两个 `Reset_Handler`）——**工程侧
一个文件都不用列**，产物自己落在 `build_qemu_sf32lb52x_hcpu/sifli_sdk/drivers/<子目录>/` 下，和其他
SDK 模块同一条规则。`example/test/hal_real/project/Kconfig.proj` 里就是这三行。

**为什么这个开关由工程声明，而不是由驱动层提供**：它必须是 promptless 的，否则就会出现在
`menuconfig` 里，而它不该被人手动打开；可是 promptless 符号**不能**在配置文件里赋值——
`tools/kconfig/kconfig.py` 的 `check_no_promptless_assign`（由 `tools/build/building.py:3185`
带 `--handwritten-input-configs` 调用）会让构建当场失败，报

```
is assigned in a configuration file, but is not directly user-configurable (has no prompt)
```

两条同时满足只剩一条路：值只能来自 `default`，于是由想要它的工程自己声明——
`example/lcpu_rom/Kconfig.proj:6-8` 的 `ROM_ATTR` 就是这个安排。代价是每个测 HAL 的工程都要
再抄一遍这几行；好处是不声明的工程**根本看不到这个符号**，`example/test/hal_mock` 正是靠这一点
保证镜像里没有任何 HAL 实现，它的 CMock mock 才继续是那个符号的唯一定义（见 7.1）。

**这条路要付什么**：开关带回来的是整棵 `drivers/hal`，不是用例碰到的那两个模块——在
`qemu_sf32lb52x` 上是 76 个 `.c` 里的 68 个（另外 8 个被既有的芯片分支排除），68 个全部零警告
编过，链接没有未定义符号；代价是构建时间，`-j8` 干净构建从 ~18–21 s 变成 ~28–31 s。这也并不
意味着整棵都会进镜像：gcc 按函数分段（`-ffunction-sections`）、链接丢掉没人到达的部分
（`--gc-sections`），68 个里真正留下代码的只有 3 个，共 1,118 B。另外三件不实际量过不会猜到：

- **镜像反而小约 4 KB**（`.text` 33,453 → 29,501 B）：`bf0_hal.c:56` 定义了
  `__WEAK __aeabi_unwind_cpp_pr0`，libgcc 的 unwind 目标文件（`libunwind.o` + `pr-support.o` +
  `unwind-arm.o`，4,039 B）原本就是为这个引用才被拉进来的，`bf0_hal.o` 进了链接它就不用了。
  这不是这个工程要来的好处——真板子上 `bf0_hal.o` 一直在链接里。
- **`drivers/hal` 一条 init 入口都没有**（整个目录里没有 `INIT_*_EXPORT`），所以"被 `KEEP` 的
  init 表把东西拖进来"这个常被担心的情况在这里不成立。
- **真正起作用的是向量表**：`bf0_hal.c:575` 定义的是**强** `NMI_Handler`，而
  `drivers_qemu/startup_qemu.S:112` 把它声明成 weak，于是这块载体上 HAL 的那份占住了这个槽。
  这是一次真实的行为变化，用例看不见它——mps2-an505 下 NMI 从不触发。

**限制**：只有**从调用方接 `Instance`** 的入口能这么驱动。某个 HAL 文件里直接取全局 `hwp_*`
指针（RCC、pinmux、AON 那些），没有句柄可以指，得另换一套机制。

```bash
sdk.py test run -T example/test/hal_real     # 不要硬件、不要 Lab Agent、不要 binding
```

工程里两个 suite（`ptc`、`crc`）共用一个镜像，宿主按 suite 名分派——和 6 节的规矩一样。

**它证明了什么**：驱动的判断逻辑和它的寄存器编排——一个值摆到哪几位、通道落到哪一块、表里的
常数对不对、轮询那一轮写出去的是哪个字。写进去的值之后读得回来，所以用例断言的是**确切的字**，
不必从行为反推。

**它没证明什么**（这几条比上面重要，用例自己的头注释里也逐条写着）：

- **时序、握手、中断、DMA 完成，一律没有。** 轮询路径之所以能测，只是因为测试能**先把状态位
  写进去**：`test_crc.c` 对 `CRC_SR_DONE` 就是这么做的，`HAL_CRC_Accumulate` 的等待循环读到的
  正是测试摆在那里的值。反过来，驱动**轮询了错的位、或者根本不退出**，这里看不出来。
- **RAM 分不出"写 1 清零"寄存器和普通寄存器。** `ICR |= 1 << channel` 在硅片上清中断标志，
  在 RAM 里只是置了个位。所以那条用例钉住的是**这次 store**本身，不是它的效果。

**第一次跑撞出来的三件事**（都花掉了时间）：

1. **`setUp`/`tearDown` 是镜像级一份，不是每个 suite 一份。** Unity 由 `UnityDefaultTestRun()`
   按名字够到这一对，而 `middleware/test_fwk/sifli_unity_runner.c` 把它定义成 `RT_WEAK` 供工程
   顶掉——一个镜像里两个 suite 各定义一份，就是两份强定义，链接停在这里：

   ```
   test_ptc.c:100: multiple definition of `setUp';
   test_crc.c:56: first defined here
   ```

   所以这一对放在 `src/unity_main.c`（它本来就管着另一个镜像级的东西——autorun），由它依次调用
   各 suite 自己导出的 `*_fixture_reset()`，寄存器仍留在各自文件里。

2. **不调 `HAL_PTC_Init()` 就 `HAL_PTC_Enable()`，写出去的是地址 0，而且一声不响。**
   `Chn` 只由 `Init` 算出来（`(PTC_ChnTypeDef *)&Instance->TCR1 + Channel`），`Enable` 从不自己
   推；少了 Init，句柄里还是 `setUp` memset 进去的 NULL，那句 `hptc->Chn->TCR = ...` 就落在 0 上
   ——而这个载体上 0 是**真内存**（`0x0` 与 `0x10000000` 是同一块的 alias），不是 fault。于是断言
   从一个没人写过的寄存器里读出 0，用例可以**空过**：一边断言"RCR 保持 0"，一边被测驱动正把值
   写到 0 去。arrange 那一步本身就是测试的一部分。

3. **这个载体的 shell 提示符没有斜杠，宿主默认匹配不上，每个实例白烧掉一整个 `timeout`。**
   `finsh` 拼提示符是 `"msh " + cwd + ">"`，cwd 只在 `RT_USING_DFS && DFS_USING_WORKDIR`
   打开时才出现——QEMU 板的 `board.conf` 把它关了，所以打印出来的是 `msh >`，而默认写死的
   是带 cwd 的那种拼法，永远匹配不上。症状读起来像"设备慢"：命令直到超时才发出去，不像模式
   没匹配上。本工程实测 132.5 s/实例 → 13.8 s/实例，整轮 265 s → 27 s。修在框架里、不在用例里：
   `tools/lab/runner/harness/unity.py` 的 `DEFAULT_PROMPT` 现在认 `msh [^>\n]*>`，两种拼法都对
   （光有 `msh `、或日志里更远处的 `>` 不算），因此这个工程不需要写 `harness_config.prompt`
   ——那是某个载体的特征，不该落到用例文件里。

顺带一件与本节机制无关、但值得知道的事：`HAL_PTC_GetData` 曾经在 `drivers/Include/bf0_hal_ptc.h`
里写成 `(*(hptc->Chn->TDR))`，而 `PTC_ChnTypeDef.TDR` 是普通的 `__IO uint32_t`，所以它**编不过**。
SDK 里没有任何代码展开过它，一直没露头；`hal_real` 是第一个展开它的工程——正是 `test_ptc.c` 最后
那个读寄存器的用例把它翻出来，头文件随后就修了（多余的 `*` 去掉，注释里记了发现它的工程）。
那个用例留着：它是全文件唯一**从 HAL 读**寄存器（而不是写）的用例，宏再坏掉就会重新打红它。

机制与边界的完整说明在工程自己那几份文件的头注释里：`testcase.yaml`（整件事的想法）、
`project/Kconfig.proj`（开关为什么由工程声明）、`src/test_ptc.c` 与 `src/test_crc.c`
（各自证明了什么、没证明什么）。

### 7.3 单元测试实践指南

测 A 时把 B 换成 mock，在这个 SDK 里最容易卡住的地方不是 CMock，而是构建：A 和 B 在
Kconfig/SConscript 里往往由**同一个开关**同时决定"B 的头文件在 include 路径里"和
"B 的 .c 参与编译"。打开开关，B 被编进镜像、mock 没有立足之地；关掉开关，B 的头文件
也找不到了。

**原则是把三件事拆开，交给测试工程显式声明**，不要再用 B 的 Kconfig 间接决定测试构建：

| 测试构建需要 | 谁决定 | 用什么 |
|---|---|---|
| 看得到哪些头文件 | 测试工程 | `DefineGroup(..., src=[], CPPPATH=[...])` |
| 编哪些实现 | 测试工程 | 显式列 A 的 `.c` 和 mock，不列 B 的 `.c` |
| 哪些配置宏可见 | 测试工程 / 载体 | 只补头文件真正需要的宏；否则用 `STUB_<B>` |

`DefineGroup()` 在 `src=[]` 时也会把 `CPPPATH` 加进共享环境（`tools/build/building.py`），
所以"只加头文件路径、不编任何实现"是现成能力，不需要改 B。

#### 测试工程的骨架

```
example/test/<A>/
  project/
    proj.conf          # B 的 Kconfig 保持关闭（HAL 等载体依赖除外）
    Kconfig.proj       # 需要时声明无 prompt 的 STUB_<B>
  src/
    SConscript
    test_a.c
  mocks/               # 生成一次、入库、不手改
    mock_b.c
    mock_b.h
    cmock_config.yml
```

```python
# example/test/<A>/src/SConscript
import os
from building import *

cwd = GetCurrentDir()
SIFLI_SDK = os.getenv('SIFLI_SDK')

src = [
    os.path.join(SIFLI_SDK, 'middleware/<A>/<a>.c'),  # A：显式点名
    'test_a.c',
    os.path.join(cwd, '../mocks/mock_b.c'),           # mock
    # 不列 B 的 .c
]

CPPPATH = [
    cwd,
    os.path.join(SIFLI_SDK, 'middleware/<A>/include'),
    os.path.join(SIFLI_SDK, 'middleware/<B>/include'),  # 与 B 是否使能无关
    os.path.join(cwd, '../mocks'),
]

group = DefineGroup('test_<A>', src, depend=['USING_TEST_FWK'], CPPPATH=CPPPATH)
```

#### 按 B 的形态套用

| B 的形态 | 做法 | 要改 B 吗 |
|---|---|---|
| 独立 middleware，public header 自包含 | 测试工程加 B 的 `CPPPATH`，B 的 Kconfig 关闭 | 否 |
| A、B 在同一个 SConscript/目录（如 `middleware/ipc_queue/common`） | 不调用那个 SConscript；测试工程直接点名 A 的 `.c`，加该目录的 include，B 的 `.c` 不列 | 否 |
| B 的 public header 依赖 `USING_<B>` 宏 | B 使能，但它的 SConscript 在 `GetDepend('STUB_<B>')` 时把 `src` 清空、只留 `CPPPATH`；测试工程在 `Kconfig.proj` 里声明 `config STUB_<B>` / `default y` | 是（一行） |
| HAL / 整棵子系统 | 用 QEMU 载体：`SOC_QEMU` 让整树不编，载体补 include 与芯片宏（见 4.1、7.1），mock 是符号的唯一定义 | 否 |
| 真板 + B 是 bring-up（时钟/UART/MPI） | **不能打桩**：不编 B 板子起不来。用例放 QEMU，或把 B 抽到可替换的接口后面（见第 11 节） | 架构调整 |

同一个 SConscript 组里的情况，**不要用 `SrcRemove` 去改别人的组**：组是全局的，别的
SConscript 可能又把它加回来；测试工程只编自己点名的源文件，最可控。

`STUB_<B>` 必须是无 prompt 符号：promptless 符号不能在 `proj.conf` 里赋值，否则构建
在 `check_no_promptless_assign` 处报错；值只能来自 `default`，所以每个想要它的测试工程
都要自己声明一遍。`example/test/hal_real/project/Kconfig.proj` 的
`QEMU_HAL_DRIVER_ENABLED` 就是这个安排。

#### mock 放哪

- **默认放测试工程自己的 `mocks/`**：mock 里的期望是"A 的测试认为 B 会怎么被调用"，
  不是 B 的契约；放进 B 的 group 还会在 B 使能时被编进生产固件。
- **多个测试工程共用时**，再提升到 `middleware/test_fwk/mocks/`——仓库现有的
  `mock_circular_buf`、`mock_ipc_hw`、`mock_bf0_hal_*` 就放在那里。
- 生成物入库、从不手改；`cmock_config.yml` 与生成命令一起提交。生成方式、`:strippables`、
  体积取舍见 `middleware/test_fwk/mocks/README.md`。
- `setUp()` 调 `mock_b_Init()`，`tearDown()` 调 `mock_b_Verify()` / `mock_b_Destroy()`；
  开了 `:enforce_strict_ordering` 时，`GlobalExpectCount` / `GlobalVerifyOrder` 由测试工程定义
  （生成的 mock 只 `extern` 声明），`_CallCount()` 不是调用次数——见 7.1。

#### 验证：确认 B 真的没被链接进去

构建后直接查符号：

```bash
arm-none-eabi-nm -C build_<board>/main.elf | grep -E ' <b_symbol>| mock_b'
```

期望是 B 的真实函数一个都没有，mock 的符号是唯一定义。再做一次反向验证：故意改错一条
期望，用例必须 `FAIL`——如果链接进去的是真实实现，改 mock 不会有任何反应。反向验证的
一般要求见第 6 节末尾。

如果 B 还被别的组或依赖拉进全局构建，"关掉 B 的 Kconfig"就不够了：此时只能用
`STUB_<B>` 让它不编源文件，或用载体的整树跳过；`nm` 是最终判据。

#### 长期约定

要让"都有可能"以后不再是问题，把模块边界定成这样：

1. 每个模块暴露独立的 `include/`，public header 不依赖模块自身的 Kconfig；
2. SConscript 按模块拆组，避免 `depend=[]` 把 A、B 绑在同一个组里
   （`middleware/ipc_queue/common` 就是反例：`ipc_queue.c` 与 `circular_buf.c` 同组且 `depend=[]`）；
3. 测试工程永远用显式源文件列表，不通过"打开 B 的 Kconfig 再想办法摘掉"来配置测试构建。

这样绝大多数模块都会落进第一行，只有 HAL/平台相关的那一小部分需要载体或 `STUB_<B>`。

---

## 8. binding 文件：描述一个 lab（硬件团队的）

**这个文件通常不是你写的。** 它描述那台机器上插了哪些板、各自的串口和接线——那是
维护实验室的人的活。使用者只需要知道两件事：它的存在，以及**里面 `platform` 的名字
要和 `-p` 给的一致**；不想碰它，就用 `-p` 直接跑（见第 3 节）。

```yaml
testbed:
  - id: sf32lb52-lcd_n16r8_01
    platform: sf32lb52-lcd_n16r8      # 必须对应 customer/boards/<name>
    runner: local                     # 由哪台 Lab Agent 持有
    console:
      port: COM13
      # baud 默认 1000000，即 SDK console 的波特率
    connections:                       # 对应 testcase 的 harness_config.fixture
      - fixture: spi_nor_flash:spi1
        pinmap:
          - {pin: PA00, signal: CS}
      - fixture: bt_peer:ble           # 仪表，不是 testbed：见第 6 节
        console: {port: COM9, baud: 1000000}
```

**两块互相接线的板写在顶层 `pairs:` 列表里。** 配对是硬件事实，所以写在这里而不是 testcase；它无序——
agent 按平台把成员匹配到用例的 role——`link` 只是给人看的记录（没有代码据此驱动硬件）：

```yaml
pairs:
  - id: i2c_pair_01
    members: [sf32lb52-lcd_52d_01, sf32lb52-lcd_a128r16_01]
    link: {bus: i2c, signals: [SCL: PA41, SDA: PA42, GND]}
```

一个组恰好两个成员，必须在同一台 runner 上，一块板只能属于一个组。

**板子能做什么不写在这里。** `depends_on` 匹配的是**板子自己的声明**——
`customer/boards/<board>/<core>/features.yaml`，那里写这块板有哪些总线实例
（`spi1`、`i2c2`；空列表也是合法声明，QEMU 载体就是空的）。binding 只说
**接了什么东西**。同一个事实写两处，正是它们会互相矛盾的来由。

```yaml
# testcase.yaml：要什么
    depends_on: [spi]                  # “要有 spi”——不指定是哪条总线
    harness_config:
      fixture: spi_nor_flash           # “板上挂了 NOR flash”——不指定接在哪条
```

用例写**类型名**，板子写**实例名**，类型匹配接受该类型的任一实例；写成实例名
（`depends_on: [spi2]`、`fixture: spi_nor_flash:spi2`）就是精确锚定。
两条轴用的是同一条规则——因为哪条总线接了什么，是板子的事，用例自己的代码
（`BSP_USING_SPI1` 之类）已经解决过了。

**同名 fixture = 等价**：若干 testbed 提供同一个 fixture 时，用例落到哪块都必须得出同样结论。
如果两块板不满足这一点，它们就不该声明同一个 fixture。

Lab Agent 自己的设置（探针序列号、烧录方式）也写在这个文件里，
整个文件都由 agent 读，没有哪一部分流到 SDK 侧：

```yaml
    jlink:
      # device: SF32LB52X_NOR     # 不写则从 customer/boards/<platform>/hcpu/rtconfig.py 读
      serial: "59605049"          # 多探针时用 -SelectEmuBySN 选
      # wdt_script: tools/segger/halt_all_cpu_and_disable_all_wdt_56x.jlink
    flash:
      method: jlink               # jlink（探针）| sftool（UART）
    reset:
      method: jlink               # jlink（探针，默认）| sftool（UART 复位）| auto（下载自己带起来）| manual（可能要人按）
```

### 8.1 字段速查

**如果你就是要写这个文件（比如你就是硬件团队），必须写对的只有两个**：`id` 和
`platform`。其余要么是 agent 自己的，要么读了也不影响行为——表里都标了，照着抄不会
写错。

**使用者的对应关系只有一条**：你 `-p` 给的那个名字，要等于某个 testbed 的
`platform`。

| 键 | 谁读 | 说明 |
|---|---|---|
| `testbed[].id` | agent | 这个 testbed 在本次运行里的标识。同一个文件里不能重复 |
| `testbed[].platform` | **agent** | **决定这条用例能不能落在这块板**。必须与 `-p` 的值**逐字相同**，框架不会在这里补核后缀。约定两边都写板名本身、不带核后缀（`-p sf32lb52-lcd_a128r16`）——只有 build 目录会自动补 `_hcpu`。确实要带后缀时就两边都带（`-p <board>_hcpu` 与 `platform: <board>_hcpu`） |
| `testbed[].console` | **agent** | `{port, baud, dtr, rts}`。`port` 支持 Windows 的 `COM*`、macOS 的 `/dev/cu.*`、Linux 的 `/dev/tty*`，或直接填串口芯片的 USB 序列号；`baud` 默认 1000000（SDK console 固定 1 Mbaud）；`dtr` 和 `rts` 默认都是 `false`，避免只插一根 USB 线的板子在打开串口时被误触发复位或进下载模式 |
| `testbed[].consoles[]` | **agent** | `{name, port, baud}`：同一 DUT 的额外 console，按角色（`lcpu`、`acpu`）命名，不按 UART 实例。`dut` 是保留名，一个物理端口只挂一路 stream。pytest 用例用 `consoles:` 申请、用 `dut.stream(name)` 读取；见第 6 节 |
| `testbed[].connections[].fixture` | agent | **只当用例写了 `harness_config.fixture` 时才会被查**。写 `name`，或 `name:param`（`spi_nor_flash:spi2`）精确锚定 |
| `testbed[].connections[].pinmap` | 无 | 记录怎么接的线（哪个脚是 CS/CLK）。**目前没有代码消费**，写它是给硬件团队对线用的 |
| `testbed[].connections[].mux` | agent（仅校验） | 形如 `mux_01.channel.3`；只用于检查它引用的 mux 确实在 `muxes:` 里声明过 |
| `testbed[].muxes[]` | agent（仅 `id`） | 带外开关（relay 等）的声明。只有 `id` 被读（供 `connections[].mux` 引用）；`type` / `channel_num` / `runner` 目前没有代码读，留给以后驱动 relay 的 fixture driver |
| `testbed[].runner` | agent（仅上报） | 这个 testbed 由哪台 Lab Agent 持有。会在 `/testbeds` 里报出去，**但不参与分配决策** |
| `testbed[].jlink` / `flash` / `reset` | **只有 agent** | 探针、烧录、复位。SDK 侧根本看不到这个文件——**所以 binding 里出现探针序列号不是失误**，它就是 agent 自己的配置 |
| `pairs[]` | **agent** | `{id, members, link}`。恰好两个成员，都必须在 `testbed:` 里声明、在同一台 runner 上；一块板只能属于一个组。`link` 只记录；分配时把成员匹配到成对用例的 role |
| `agent:`（顶层） | **只有 agent** | 机器级设置（监听地址、轮询间隔、缓冲上限、探针路径；不填 `jlink_exe` 时会按 Windows / macOS / Linux 默认安装目录与 `PATH` 自动查找）；兼容旧键名 `runner:`。**SDK 侧从不读它们** |

> **一份文件一个读者**：`python tools/lab/agent/cli.py -c <f>` 读它的全部——
> `testbed:` 那部分和机器级的 `agent:` 块（或旧的 `runner:` 块）都读。所以同一份文件既是这个 lab 的硬件
> 映射、也是那台机器的 Lab Agent 配置。**真实的 COM 口不要提交进仓库。**

`jlink:` / `flash:` / `reset:` 各有哪些子键，见带注释的模板
`tools/lab/agent/examples/lab.local.yaml`——那份就是给人照着抄的。

### 四种复位模式：`jlink` / `sftool` / `auto` / `manual`

`reset:` 说的不只是"谁去按复位"，还有**这次启动有没有人担保**：

| `reset.method` | 谁复位 | 停下来问人 | 没开 `autorun` 的 `unity` |
|---|---|---|---|
| `jlink`（默认） | 探针 | 不 | ✅ |
| `sftool` | `sftool`（通过串口线复位） | 不 | ✅ |
| `auto` | 没有人——也不需要：下载结束跑起新镜像，那就是那次复位 | 不 | ✅ |
| `manual` | 没有人，**也不保证**（可能要人按按钮） | 要（有终端时） | ❌ 在下载**之前**就拒绝 |

`sftool` 用于只插一根 USB 串口线（带自动进入下载模式的 DTR/RTS 复位控制线）、没接 J-Link 的板子：Lab Agent 会调用 `sftool` 通过串口复位板卡；即使复位和看日志共用同一个串口，agent 也会自动借用并在复位后重开，之前收到的日志和读取位置不会丢。

`auto` 和 `manual` 在框架这一侧都是 no-op，区别只在承诺：**启动是不是必然发生**。
而这一条恰好就是"要不要问人"和"写型 harness 放不放行"的全部依据。

```yaml
    flash:
      method: sftool    # 无探针台架改走串口下载
    reset:
      method: sftool    # 单 USB 串口台架（无 J-Link）：由 sftool 经 UART 主动复位
      # method: auto    # 下载可靠地会把板子带起来（UART 下载结束时 ROM 跳到新镜像）
      # method: manual  # 不能保证，靠人按
```

**`auto` 与 `sftool` 一样什么也不打印。** `[reset]` 那行是在**对操作员说话**（"按复位，然后回车"），
它们都没有操作员可交代——`jlink` 同样一声不吭。

#### `manual`：有终端时会停下来确认一次

```powershell
sdk.py test run ...        # 在终端里跑
```

console 打开后：

```
[reset] sf32lb52-lcd_a128r16_01 (sf32lb52-lcd_a128r16) has no probe.
        Press the board's RESET button if it has not already booted,
        then press Enter to run the test.
  continue? [Y/n]
```

**多半不用按。** UART 下载（`flash.method: sftool`）结束时 ROM 会直接跳到新镜像，
板子其实已经启动过一次了；所以通常敲个回车就行，这句话只是兜底。
**如果每次下载完都能可靠跑起来，就把 `reset.method` 写成 `auto`；如果希望开好串口后再主动复位一次，就写成 `sftool`**——
都不用再停下来问人。

回答 `n`（或 Ctrl-D）这个用例记为 **skipped**，不是 failed——用例根本没跑，
说它坏了是没有依据的断言。

这一次回车不只是礼节：`manual` 板上**没有别的东西能让板子起来**，
所以那次按键就是复位本身。这也正是"有人守着"能让写型 harness 在此跑起来的原因。

#### `manual` 且没人可问（`--no-confirm`，或无终端）

不阻塞，只打一行提示，窗口是用例自己的 `timeout`（默认 60s）：

```
[reset] sf32lb52-lcd_a128r16_01 (sf32lb52-lcd_a128r16) has no probe -
waiting for the board to boot; press its RESET button if nothing appears (60s)
```

这时"先写后读"的 harness 会被拒——也就是**没开 `autorun` 的 `unity`**，
拒绝发生在**下载之前**。

#### `unity` 为什么能在这块板上跑

**因为它不写命令了。** 没开 `autorun` 时，`unity_run` 只在 shell 起来之后才有效，
发早了就丢——症状是耗完超时后报 `no Unity summary line found`，**看起来像固件坏了**。
自动运行之后固件自己把结果打完，宿主只读，这个时机问题就不存在了。

**这块板上真正要防的是另一件事**：自动运行的结果从**板子启动的第一个字节**就开始，
所以那次启动必须发生在**串口打开之后**。而 console 是烧录完成后才打开的，默认也不会在开串口时把板子再复位一次：如果启动输出在开串口前就已经打完了，可以把 `reset.method` 设为 `sftool` 让它在开好串口后主动复位一次（注意单口共用时复位期间会短暂释放并重开串口，若固件刚出复位瞬间就打完汇总仍可能漏掉首段输出），或者留着上面那道"需要的话按
复位，然后回车"来兜底。

（关掉 `autorun`、回到发命令那条路时，宿主会先在串口输出里等 shell 提示符
（默认 `msh [^>\n]*>`，`msh >` 与 `msh />` 都收）——那是"可以发了吗"的正向信号。
**不是"等串口安静"**：板子还没开始启动时也是安静的，我们试过，"静默"被当成
"已经说完"，命令照样发丢。等不到提示符不算失败，命令照发，由原有的检查去判。）

#### 三条要注意的

- **无终端时，通过不代表有人按过**。绿灯只说明"console 打开后串口上出现了期望的内容"——
  这次启动可能来自下载、来自开端口（仅在显式开启了 `dtr`/`rts` 时）、也可能来自人。框架区分不了，也没假装能区分。
  有终端时那个回车至少表示有人看过。
- **跑不了 `wdt_script`**：看门狗不会被关。用例超时长的话板子可能被看门狗中途复位。
- **按晚了会污染下一个用例**：在上一个用例 `release` 之后才按，启动日志会落在
  下一个用例刚打开的缓冲里——探针复位不会有这个问题。

模板：`tools/lab/runner/examples/binding.local.yaml`（硬件映射）
和 `tools/lab/agent/examples/lab.local.yaml`（机器侧，多了 `agent:` 全局块；兼容旧键名 `runner:`）。
**真实的 COM 口不要提交。**

---

## 9. 接进 CI

报告默认产出，所以脚本里不用再写 `--report`；日志和报告都在本次 run 的时间戳目录里，
而每次失败要看的 `device.log` / `runner.log` 作为普通 artifact 一起收（`when: always`，否则失败时反而拿不到）。
`test list --json` 可以用来生成矩阵（避免把板子名写死在 CI 配置里）。

**CI 里要用 `--report-dir` 把报告钉到固定路径**——目录带时间戳之后 `test-out/sifli.xml` 这个路径就不存在了。
日志仍然按 run 分目录（artifact 的 glob 是递归的，不受影响）：

```yaml
test:
  script:
    - sdk.py test run -T example -p $PLATFORM --outdir test-out --report-dir test-out/reports
  artifacts:
    when: always
    reports:
      junit: test-out/reports/sifli.xml
    paths:
      - test-out/**/*.log
      - test-out/**/device.log
```

`--report-suffix` 是给并行/多次运行区分报告文件名用的（twister 同款）；
不带它时报告每次覆盖 `test-out/reports/` 下的同名文件——那是有意的，CI 只关心最后一次。
`test-out/` 已在 `.gitignore` 里。

（本次只留了钩子，没有启用 CI stage。）

---

## 10. 测试数据与凭据

**测试代码与被测代码同仓库**（同一次 review 要能一起看）；**大向量与凭据留在仓库外**。
这里有两套机制，状态不同，不要混用：

| 链 | 放什么 | 存放在哪 | 状态 |
|---|---|---|---|
| 凭据链 | AP 的 ssid/密码、token 等非接线参数 | runner 侧 `params.yaml`（仓库外） | **P1 已实现，可用** |
| 资产链 | golden / 采样 / 波形等大文件 | 仓库内清单 + 外部内容存储 | **P2 设计态，未实现** |

两条链共用一个原则：**用例只写逻辑名**（fixture spec、参数键名），值和路径由框架解析。

### 10.1 凭据链（P1，已实现）

三处数据，三种职责：

| 数据 | 写在哪 | 谁写 | 是否秘密 |
|---|---|---|---|
| 这个 lab 有什么能力 | binding（仓库外） | 实验室 | 否 |
| fixture 类型有哪些选项、从哪取 | `tools/lab/runner/fixture_types.yaml` | 框架维护者（随代码评审） | 否 |
| 实际的 AP 参数与秘密值 | `params.yaml`（仓库外） | 实验室 / 使用者 | `psk` 等标了 `secret` 的值 |

目前只有 `wifi_ap` 是参数化的类型（`ssid` 必填；`security` 取 `open`/`wpa2`/`wpa3`，默认 `wpa2`；
`psk` 在 `security != open` 时必填，且是秘密）。
另一个 Wi-Fi 类型 `wifi_peer` 故意没有选项：它对应跑 `example/test/wifi_peer/` 的那块板，
SSID 与密码由用例自己给定（`ap.start ssid=... key=...`），不从 `params.yaml` 取。

**binding 只声明能力，不写 ssid/psk**：

```yaml
# E:\code2\lab\sifli-lab.yaml（仓库外）
testbed:
  - id: tb-52-wifi
    platform: sf32lb52-wlan-core_n16r16   # 必须与 sdk.py test run -p 逐字一致
    console: {port: COM8, baud: 1000000}
    connections:
      - fixture: wifi_ap:5g
```

把 `ssid`/`psk` 写进 binding 会被 `binding check` 判为错误；契约没提到的 driver 私有键只会告警。
参数化 fixture 的 **spec 是身份**：用例请求 `wifi_ap:5g` 时，binding 的连接 spec 必须与它完全相等，
不做能力子集匹配。协议已 bump 到 `PROTOCOL = 4`：`/allocate` 收 `roles`、返回按 role 键的 `duts`，
`/release` 收组名——新旧 SDK/agent 混跑时分配请求会被拒绝。

**最小示例**：

```yaml
# example/<name>/testcase.yaml
tests:
  sta_connect:
    harness: pytest
    harness_config:
      fixture: wifi_ap:5g
    params:                                  # 不依附 fixture 的值才写在这里
      cloud.token: {required: true, secret: true}
      upload.timeout_s: 30                   # 标量就是默认值
    timeout: 120
```

```yaml
# E:\code2\lab\params.yaml —— 仓库外，永不提交
fixtures:
  "wifi_ap:5g":                              # 键就是用例请求的 spec 原文，带 : 必须加引号
    ssid: SiFli-Test-5G
    security: wpa2
    psk:
      value: "..."
      secret: true

params:                                      # 与 testcase 的声明同名，不加 params. 前缀
  cloud.token:
    value: "..."
    secret: true
```

`fixtures` 段各键的 `secret` 由契约决定，文件里不必重复标；`params` 段没有契约，`secret` 由文件自己声明。
CI 用环境变量供值时，`secret: true` 也必须写在 testcase 的声明里，否则该值既不脱敏，也不触发回环守卫。

pytest 侧：

```python
def test_connect(dut):
    ap = dut.fixture_options("wifi_ap:5g")     # 只返回本实例需要的选项
    if ap["security"] == "open":
        dut.send_line(f'wifi join "{ap["ssid"]}"')
    else:
        dut.send_line(f'wifi join "{ap["ssid"]}" "{ap["psk"]}"')


def test_upload(dut, params):
    timeout = params["upload.timeout_s"]       # 声明过的 params，键名即声明名
```

`security: open` 时 `psk` 不在返回的映射里（条件必填不成立）；拼错的 spec 报“未知 fixture”，
拼错的选项是 `KeyError`，不会悄悄返回 `None`。

**文件发现顺序**（只取第一个存在的文件）：

1. `--params-file <path>`
2. `SIFLI_TEST_PARAMS_FILE`
3. `%USERPROFILE%\.sifli\test-params.yaml`（Windows）/ `~/.sifli/test-params.yaml`（POSIX）

**单键覆盖优先级**（高到低）：

1. `--param KEY=VALUE`（调试用；会进 shell 历史）
2. `SIFLI_TEST_PARAM_<KEY>`（大写，非字母数字转 `_`）
3. `params.yaml`
4. testcase 或契约里的默认值

键名先扁平化：`fixtures.wifi_ap:5g.psk` → `SIFLI_TEST_PARAM_FIXTURES_WIFI_AP_5G_PSK`。
`:` 也会变成 `_`，所以 `wifi_ap:5g` 与 `wifi_ap_5g` 会撞名；撞名直接报错，不做猜测。

建议把文件位置写进自己的 shell profile，**不要**写进仓库里的 `export.ps1`：

```powershell
$env:SIFLI_TEST_PARAMS_FILE = 'E:\code2\lab\params.yaml'
```

**命令（都不连 agent）**：

```bash
# 构建之前判断配置齐不齐：只打印键名与来源，不打印值
sdk.py test params check -T example --params-file E:/code2/lab/params.yaml
sdk.py test params check -T example --case <id> --unused --json
# 检查 binding 有没有把 params 来源的键写进去
sdk.py test binding check --file E:/code2/lab/sifli-lab.yaml
# 规划和运行使用同一套解析与回环判定
sdk.py test plan -T example -p sf32lb52-wlan-core_n16r16 --params-file E:/code2/lab/params.yaml
```

- `params check` 与 `test plan` 都接受 `--agent-url` / `--params-file` / `--param`；`--agent-url`
  **只用于回环判定**，`params check` 和 `test plan` 都不联系 Lab Agent。
  `binding check` 的路径来自 `--file` 或 `SIFLI_TEST_BINDING`，没有默认搜索。
- `params check` 缺 `required` 键时以非零码（10）结束，并列出缺失的键、搜索过的文件和可用的逐键覆盖；**不 skip**。
- `test list --json` 里每个实例有 `params` 数组，只有键名（fixture 选项按契约展开），不看值——
  没有凭据的机器也能跑。

**脱敏与已知泄露面**：

host 侧产物（`device.log`、`runner.log`、`<fixture>.log`、`sifli.json`、`sifli.xml`）在内存里统一脱敏，
失败路径也覆盖。解析到任何 `secret` 值时，如果 agent URL 的主机不是回环地址
（`127.0.0.1` / `::1` / `localhost`），plan 阶段直接失败；只有显式设置
`SIFLI_TEST_ALLOW_REMOTE_SECRETS=1` 才放行。

但这**不代表密码不会出现在任何地方**。P1 有三条已知泄露面：

1. 测试用 `wifi join` 把 psk 经 `POST /testbed/{id}/console/write` 写进 DUT，psk 以明文经过**无认证**的 agent HTTP；
2. psk 留在 agent 的 4 MB 内存控制台缓冲里，直到被新输出顶掉或 agent 重启；
3. DUT 的 wlan 驱动在 debug 级别打印密码，密码因此进入 DUT 侧日志和 agent 转发的 transcript；
   host 侧的转发副本会脱敏，DUT 自己的其它日志后端不会。

因此 P1 只适用于本机或可信实验室网络。彻底消除 1/2 需要 P3（agent 侧组装命令），
消除 3 中 DUT 自身的日志需要固件侧关掉该日志，或由 agent 在源头脱敏。

**fixture 词汇怎么查、怎么预检**：

- **类型目录**在仓库里（`tools/lab/runner/fixture_types.yaml`），回答"能写哪些名字、能力 token 有哪些"：

  ```bash
  sdk.py test fixtures types
  ```

  目录条目只有描述、能力词表和选项契约，**不含**"某个 lab 有几台设备"——库存属于 binding。
- **这个 lab 实际提供什么**（参数化类型的 spec 必须逐字相等，所以这里的报价才是权威）：

  ```bash
  sdk.py test fixtures list --agent-url http://127.0.0.1:8760
  sdk.py test fixtures list --file E:/code2/lab/sifli-lab.yaml
  ```
- **构建前确认用例与 lab 对得上**：

  ```bash
  sdk.py test plan -T example -p sf32lb52-wlan-core_n16r16 --check-fixtures
  ```

  `harness_config.fixture` 是列表时表示"全部都要"，必须有一个 testbed 同时提供全部；
  `skip` / `build_only` 的用例不参与预检。agent 不可达或响应不完整是错误，不会被当成"没有 fixture"。
- 用例写了目录里没有的类型只会告警（实验室可以自定义类型）；`SIFLI_TEST_STRICT_FIXTURES=1`
  时升级为错误。已知类型的未知能力 token 同样只告警不阻断。

### 10.2 资产链（P2，设计态，未实现）

> 大向量（golden / 采样 / 波形）的设计是：**仓库只放清单，字节放外部内容存储**，
> 本地按 `sha256` 内容寻址的目录既是缓存也是校验基准。fixture 只表达能力（这块板接了什么），
> 不承载数据。
>
> **P2 尚未实现**：`testcase.yaml` 的 `assets:`、`tools/lab/runner/assets.yaml`、pytest 的
> `asset("name")`、`sdk.py test assets list|fetch|verify|add` 目前都不可用（`assets:` 会被 schema 拒绝）。
> 存储布局、敏感向量与校验规则见
> [`docs/design/test_data_and_secrets.md`](../../../../docs/design/test_data_and_secrets.md) §8。
> 目前所有验收用例都不需要向量。

**不要往 git 里提交大向量**：git 历史只增不减，一个 200 MB 的文件提交一次，
就永久留在**每一个** clone 里，之后删掉也没用。

---

## 11. 已知边界与排错

**未实现**

| 项 | 状态 |
|---|---|
| `harness: shell` | 会明确报错，不会静默空转 |
| `backends/pc_sim.py` | stub（`pc` 模拟器仍是设计态） |
| 多设备调度（需求 4） | schema 与插件接口已支持，实际调度未做 |
| 继电器 / 电源控制 | `transport/relay.py` 只有接口，会抛 `RelayNotAvailable` |
| `backends/qemu.py` | **已实现**：QEMU 载体可跑 console/unity/pytest，见第 4 节 |
| CMock 打桩用例 | **后续分支已交付；当前树未包含**，命令跑不起来——见第 7.1 节与 `middleware/test_fwk/mocks/README.md` |
| 实跑 HAL 的用例 | **已交付**：`example/test/hal_real/` 两条实例（`hal_real.ptc`、`hal_real.crc`），`sdk.py test run -T example/test/hal_real`，见第 7.2 节 |
| 每实例 `build.log` | **已实现**：编译器输出落盘，不再刷控制台 |
| 测试参数与凭据链（`params:` / fixture 契约 / `params.yaml`） | **已实现（P1）**：`params check`、`binding check`、pytest 的 `params` 与 `dut.fixture_options`，见第 10 节 |
| 资产链（`assets:` / `assets.yaml` / `asset()` / `test assets`） | **未实现（P2）**：设计见 [`docs/design/test_data_and_secrets.md`](../../../../docs/design/test_data_and_secrets.md) §8 |
| agent 侧执行秘密、agent 认证 | **未实现（P3）**：P1 的 psk 仍以明文经过无认证的 agent HTTP，见第 10 节 |

**排错**

- `Cannot reach the Lab Agent` → 终端 A 没起，或 `--agent-url` 不对。
- `every testbed matching the request is busy` → 有人占着；Lab Agent 自己的
  `python tools/lab/agent/cli.py -c <cfg> --list` 会标出哪些 testbed 正忙。
- `missing fixture(s) [...] (testbed offers: ...)` → 用例要的能力这个 lab 没有，
  信息里两侧都列了，直接对。
- 构建失败被记为该用例的 ERROR，**不会**中断整轮——所以一轮跑完能一次看到所有问题。
  **`at build` 就是它**：终端与产物的 `stage` 字段直接告诉你失败在哪个阶段（`plan`/`build`/`open`/`run`/`close`），
  不用猜。编译器的原话在同目录的 **`build.log`** 里（失败信息也会指向它）。
- 串口打不开：Lab Agent 侧报端口被占用——检查是不是有别的终端工具连着同一块板子。
- 日志里看到 `console: N bytes retained, M trimmed from the head` → 串口原文超过了后端 4 MB 的
  保留窗口，**头部被裁掉了**。这条只在实例 `runner.log` 的表头里，别把被裁过的 `device.log` 当全量。

**两条必须记住的**

写在**第 5 节开头**，这里只留一句提醒：期望串从实际输出抄、不要从源码推导；
参与板级 bring-up 的依赖不要打桩（时钟、UART、MPI、整个 HAL），否则板子起不来。
