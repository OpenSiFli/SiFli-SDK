# sdk.py 命令行

`sdk.py` 是 SiFli-SDK 的统一命令行入口，覆盖日常开发中的配置、编译、烧录、运行、测试与工具管理。本文只介绍最常用的命令；各命令的完整参数和专题用法见对应文档或 `sdk.py <子命令> --help`。

## 1. 环境准备

运行任何 `sdk.py` 命令前，先在仓库根目录激活 SDK 环境：

```powershell
# Windows PowerShell（请勿在 Git Bash / MSYS 中运行 sdk.py）
. .\export.ps1
```

```bash
# Linux / macOS
source ./export.sh
```

请在工程目录下（包含 `SConstruct` 的目录）执行命令；如果在工程外执行，把 `-C <工程目录>` 写在子命令之前。全局选项、退出码与 `@file` 参数展开见 [配置与构建命令](build.md)，快速查看参数可运行 `sdk.py --help` 或 `sdk.py <子命令> --help`。

## 2. 常用命令

### 配置（`set-target`、`menuconfig`）

- `set-target`：将默认目标板及可选连线配置写入工作区 `.sifli/config.toml`（已被 `.gitignore` 忽略），同工作区所有工程共享、多 worktree 互不干扰；加 `--local` 可写入工程级 `.project.toml`。
- `menuconfig`：打开交互式 Kconfig 配置界面。

```powershell
sdk.py set-target sf32lb52-lcd_a128r16
sdk.py menuconfig
```

详见 [配置与构建命令](build.md)、[配置与编译](../build_and_configuration.md) 和 [menuconfig](../../app_note/menuconfig.md)。

### 编译（`build`、`fullclean`）

- `build`：调用 `scons` 编译工程，产物输出到 `build_<board>_hcpu`（或带核后缀时的 `build_<board>`）。若只需编译单个 `scons` 目标，可使用 `build-target`。
- `fullclean`：删除当前配置（`.project.toml` 优先，其次 `.sifli/config.toml`）中目标板对应的构建目录（需先执行 `set-target`）。

```powershell
sdk.py build
sdk.py fullclean
```

详见 [配置与构建命令](build.md)、[构建与下载](../../quickstart/build.md) 和 [配置与编译](../build_and_configuration.md)。

### 烧录（`flash`）

将已编译好的固件烧录到直连开发板（不会自动编译），默认使用 UART（`sftool`），也支持 J-Link。已配置 `.sifli/config.toml` 或 `~/.sifli/lab/lab.yaml` 时可省略 `-t`/`-p`/`-b`。

```powershell
sdk.py flash -p COM8                            # UART 烧录（默认）
sdk.py flash -d sf32lb56-lcd_n16r12n1 -t jlink  # J-Link 烧录
```

完整参数与目录解析规则见 [sdk.py flash](flash.md)，烧录流程见 [构建与下载](../../quickstart/build.md)。

### 运行（`run`）

用同一条命令运行真板固件（烧录并启动，可选开串口监控）或 QEMU 仿真：自动识别 `qemu_*` 虚拟板，也可以通过 `--qemu` 把真板固件跑在全芯片 QEMU 上。

```powershell
sdk.py run -p COM8 -m                                          # 真板烧录并开串口监控（Ctrl+] 退出）
sdk.py run -d sf32lb52-lcd_a128r16 --qemu                      # 真板固件跑全芯片 QEMU（Ctrl+C 退出）
sdk.py -C example/test/hal_real/project run -d qemu_sf32lb52x  # 伪 SoC 虚拟板 QEMU
```

详细的模式判定、全部参数、环境变量和退出码见 [sdk.py run](run.md)。

## 3. 其他专题命令

除上述核心命令外，其余 `sdk.py` 顶级子命令分别由各自专题文档说明：

| 命令 | 作用 | 文档 |
| --- | --- | --- |
| `test` | 自动化测试框架：发现、构建、运行 | [自动化测试指南](../../app_note/autotest_guide.md) |
| `debug` | 本地或经 Lab Agent 的串口、console 和探针诊断 | [sdk.py debug](debug.md) |
| `ppk` | Nordic PPK2 供电控制与电流测量 | [sdk.py ppk](instruments.md) |
| `la` | 逻辑分析仪抓包、解码、分析与导出 | [sdk.py la](instruments.md) |
| `crash-dump` | 抓取并分析 crash dump | [crash-dump 命令行工具](../../app_note/crash_dump_cli.md)、[死机分析指南](../../app_note/crash_analysis.md) |
| `ptab` | 导出与检查 PTAB v3 分区表 | [分区表命令](ptab.md)、[分区表 v3](../../middleware/partition_table_v3.md) |
| `ftab-dump` | 解析 `ftab.bin` 内容 | [分区表命令](ptab.md)、[分区表](../../middleware/partition_table.md) |
| `ptm` | 检查、编译、汇编 PTM 程序及反汇编指令字 | [PTM 语言指南](../../hal/ptm_lang.md)、[PTM 汇编器指南](../../hal/ptm_asm.md) |
| `rt-pkg` | RT-Thread 软件包管理 | [RT-PKG](../../app_note/rt-pkg.md) |
| `sf-pkg` | SiFli 软件包管理 | [SiFli 组件注册表](../../sf_pkg/index.md) |
| `new-board` | 通过交互或 JSON 创建板卡 | [sdk.py new-board](new_board.md)、[创建板子](../create_board.md) |
| `build-target` | 构建单个 `scons` target | [配置与构建命令](build.md) |
| `export-codebase` | 导出源码与头文件索引 | [配置与构建命令](build.md)、[配置与编译](../build_and_configuration.md) |
| `python-deps` | 管理 Python 依赖锁 | [sdk.py python-deps](python_deps.md) |

```{toctree}
:hidden:

build
flash
run
debug
instruments
ptab
new_board
python_deps
```
