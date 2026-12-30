# sdk.py 命令行

`sdk.py` 是配置、构建、烧录和测试 SiFli-SDK 工程的入口。本页是命令索引：
每个命令以各自的文档（或 `--help`）为准，`sdk.py --help` / `sdk.py <命令>
--help` 始终对应当前安装的版本。

## 构建与配置

| 命令 | 作用 | 文档 |
| --- | --- | --- |
| `build` | 使用 scons 构建工程 | [构建与下载](../../quickstart/build.md)、[配置与编译](../build_and_configuration.md) |
| `build-target` | 构建单个 scons target | `sdk.py build-target --help` |
| `menuconfig` | 编辑 Kconfig 配置 | [menuconfig](../../app_note/menuconfig.md)、[配置与编译](../build_and_configuration.md) |
| `set-target` | 选择并保存目标板 | [配置与编译](../build_and_configuration.md) |
| `fullclean` | 删除构建目录 | `sdk.py fullclean --help` |
| `export-codebase` | 导出源码/头文件索引 | [配置与编译](../build_and_configuration.md) |

## 烧录与镜像

| 命令 | 作用 | 文档 |
| --- | --- | --- |
| `flash` | 通过 UART 或 J-Link 烧录固件 | `sdk.py flash --help`、[构建与下载](../../quickstart/build.md) |
| `run` | 在真板（烧录并启动，可选串口监控）或 QEMU 中运行固件 | `sdk.py run --help` |
| `ptab` | 导出与检查 PTAB v3 分区表 | `sdk.py ptab --help`、[分区表 v3](../../middleware/partition_table_v3.md) |
| `ftab-dump` | 解析 `ftab.bin` 内容 | [分区表](../../middleware/partition_table.md) |

## 测试与调试

| 命令 | 作用 | 文档 |
| --- | --- | --- |
| `test` | 自动化测试框架：发现、构建、运行 | [自动化测试指南](../../app_note/autotest_guide.md) |
| `debug` | 本地或经 Lab Agent 的串口/console/探针诊断，不需要 testcase | [sdk.py debug](debug.md) |
| `ppk` | Nordic PPK2 供电控制与电流测量（本地或 `--agent-url`） | [sdk.py ppk](instruments.md) |
| `la` | 逻辑分析仪抓包、解码、分析与导出（本地或 `--agent-url`） | [sdk.py la](instruments.md) |
| `crash-dump` | 抓取并分析 crash dump | [crash-dump 命令行工具](../../app_note/crash_dump_cli.md)、[死机分析指南](../../app_note/crash_analysis.md) |

## 包与板卡

| 命令 | 作用 | 文档 |
| --- | --- | --- |
| `rt-pkg` | RT-Thread 软件包管理 | [RT-PKG](../../app_note/rt-pkg.md) |
| `sf-pkg` | SiFli 软件包管理 | [SiFli 组件注册表](../../sf_pkg/index.md) |
| `python-deps` | 管理 Python 依赖锁 | `sdk.py python-deps --help` |
| `new-board` | 通过交互或 JSON 创建板卡 | `sdk.py new-board --help`；[创建板子](../create_board.md)（手工流程） |

```{toctree}
:hidden:

debug
instruments
```
