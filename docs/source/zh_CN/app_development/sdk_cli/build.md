# sdk.py 配置与构建命令

本文说明 `sdk.py` 的全局选项、通用退出码、目标板解析规则，以及配置和构建相关的 6 个子命令：`set-target`、`menuconfig`、`build`、`build-target`、`fullclean`、`export-codebase`。

## 1. 全局选项与通用约定

命令格式：

```text
sdk.py [全局选项] <子命令> [子命令选项]
```

> **注意**：全局选项必须写在**子命令之前**，例如 `sdk.py -C example/get-started/hello_world/rtt/project build`。

| 全局选项 | 含义 |
| --- | --- |
| `-C, --project-dir PATH` | 指定工程目录。省略时从当前目录向上逐级查找 `.project.toml`，找不到则使用当前目录。 |
| `-B, --build-dir PATH` | 显式指定构建目录，覆盖默认构建目录（由 `.project.toml` 推导的 `build_<board>_hcpu`，无 `.project.toml` 时为 `build`；仅对 `_hcpu` 后缀免拼接，`_lcpu`/`_acpu` 请显式传 `-B` 或 `-d`；不能与工程目录相同）。目前仅在 `flash`（未传 `-d` 时）和 `run`（未传 `--build` 且未传 `-d` 时）直接生效；`run --build` 仅在标准构建目录不存在且 `-B` 目录已存在、目录名匹配 `build_<board>` 或 `build_<board>_hcpu` 时才会复用。 |
| `-v, --verbose` | 开启详细日志输出（预留给后续环境检查与调试输出）。 |
| `--no-hints` | 关闭出错时的排查提示（当前仅旧工具路径读取，v2 子命令暂无差异）。 |
| `--strict-extensions` | 外部扩展（`SIFLI_SDK_EXTRA_ACTIONS_PATH` 下的 `*_ext.py`）或工程级 `sdk_ext.py` 加载失败时直接报错退出（默认仅打印警告并跳过）。 |
| `--version` | 显示当前 SiFli-SDK 版本并退出。 |
| `--help` | 查看总帮助；写在子命令后（`sdk.py <子命令> --help`）查看该子命令参数说明。 |

- **从文件展开参数**：任意以 `@` 开头的参数（如 `sdk.py @args.txt`）会按空白或换行读取文件内容并展开为命令行参数；支持递归展开并检测循环引用。
- **通用退出码**：

| 退出码 | 含义 |
| --- | --- |
| `0` | 执行成功 |
| `1` | 操作被中止（Abort） |
| `2` | 用法或参数错误 |
| `3` | 环境或文件缺失（如未编译、找不到构建目录或 QEMU） |
| `4` | 外部命令执行失败（如 `scons`、`sftool`、QEMU 返回非零） |
| `5` | 认证错误 |
| `10` | 其他致命错误 |

## 2. 目标板解析顺序

对于 `menuconfig`、`build`、`build-target` 和 `export-codebase`：

- **目标板**：按命令行 `--board` → 环境变量 `MENUCONFIG_BOARD` → `.project.toml` 的 `board` 顺序确定。
- **板卡搜索路径**：按命令行 `--board-search-path` / `--board_search_path` → 环境变量 `MENUCONFIG_BOARD_SEARCH_PATH` → `.project.toml` 的 `board_search_path` 顺序确定。

以下三个命令有例外，请注意区分：

- `set-target` 不读取环境变量 `MENUCONFIG_BOARD_SEARCH_PATH`。
- `menuconfig` 允许省略目标板（例如在板卡目录下直接修改 `board.conf`）。
- `fullclean` 只读取 `.project.toml` 中的 `board`，不接受 `--board`，也不读取环境变量。

## 3. 各命令详解

### `sdk.py set-target <BOARD>`

将默认目标板写入工程根目录的 `.project.toml`，后续 `build`、`menuconfig`、`flash`、`run` 均可省略板名。

| 参数 | 含义 |
| --- | --- |
| `BOARD`（必填） | 目标板名，如 `sf32lb52-lcd_a128r16`。 |
| `--board-search-path, --board_search_path TEXT` | 自定义板卡搜索路径，也会一并写入 `.project.toml`。 |

### `sdk.py menuconfig`

调用 `tools/kconfig/menuconfig.py` 打开交互式 Kconfig 配置界面。

| 参数 | 含义 |
| --- | --- |
| `--board TEXT` | 目标板名；也可通过 `MENUCONFIG_BOARD` 或 `.project.toml` 提供（均可省略）。 |
| `--board-search-path, --board_search_path TEXT` | 自定义板卡搜索路径；也可通过 `MENUCONFIG_BOARD_SEARCH_PATH` 或 `.project.toml` 提供。 |

### `sdk.py build`

调用 `scons --board=<board> -j<jobs>` 编译整个工程。产物默认输出到工程下的 `build_<board>_hcpu`（板名已带核后缀时为 `build_<board>`）。

| 参数 | 含义 |
| --- | --- |
| `--board TEXT` | 目标板名；也可通过 `MENUCONFIG_BOARD` 或 `.project.toml` 提供。 |
| `--board-search-path, --board_search_path TEXT` | 自定义板卡搜索路径；也可通过 `MENUCONFIG_BOARD_SEARCH_PATH` 或 `.project.toml` 提供。 |
| `-j, --jobs INTEGER` | 并行编译任务数；省略或传 `0` 时使用 CPU 核心数。 |

### `sdk.py build-target <TARGET>`

仅编译单个指定的 `scons` target（例如别名目标 `cdb` 用于生成 `compile_commands.json`，或指定单个 `.o`/输出文件）。

| 参数 | 含义 |
| --- | --- |
| `TARGET`（必填） | 要构建的 `scons` target 名称。 |
| `--board TEXT` | 同 `build`。 |
| `--board-search-path, --board_search_path TEXT` | 同 `build`。 |
| `-j, --jobs INTEGER` | 同 `build`。 |

### `sdk.py fullclean`

删除 `.project.toml` 当前所配置板卡对应的 `build_<board>` 和 `build_<board>_*` 目录（仅删除位于工程目录内的目录）。无额外参数，需先执行 `sdk.py set-target <board>`。

### `sdk.py export-codebase`

执行 `scons --board=<board> --target=json -s`，导出当前板卡的源码与头文件索引，供 IDE 或代码分析工具使用。

| 参数 | 含义 |
| --- | --- |
| `--board TEXT` | 同 `build`。 |
| `--board-search-path, --board_search_path TEXT` | 同 `build`。 |

## 4. 示例

```powershell
# 1. 绑定默认目标板并配置 Kconfig
sdk.py set-target sf32lb52-lcd_a128r16
sdk.py menuconfig

# 2. 全量编译（使用 8 线程）
sdk.py build -j 8

# 3. 只构建单个 scons target（例如生成 compile_commands.json）
sdk.py build-target cdb

# 4. 导出源码/头文件索引或清理构建目录
sdk.py export-codebase
sdk.py fullclean

# 5. 在工程外通过 -C 指定工程目录
sdk.py -C example/get-started/hello_world/rtt/project build --board sf32lb52-lcd_a128r16
```

延伸阅读：[配置与编译](../build_and_configuration.md)、[menuconfig](../../app_note/menuconfig.md)、[构建与下载](../../quickstart/build.md)。
