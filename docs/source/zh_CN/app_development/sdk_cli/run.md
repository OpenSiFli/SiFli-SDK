# sdk.py run

`sdk.py run` 用同一条命令运行**真板固件**（本机烧录并启动，可选开串口监控）或 **QEMU 仿真**（自动识别 `qemu_*` 虚拟板，也可用 `--qemu` 把真板固件跑在全芯片 QEMU 上）。

```text
sdk.py [-C <工程目录>] [-B <构建目录>] run [选项]
```

> **注意**：全局选项 `-C`/`-B` 必须写在 `run` **之前**。`-B` 不能与工程目录相同；当未传 `--build` 且未传 `-d` 时直接生效，而 `run --build` 仅在标准构建目录不存在且 `-B` 目录已存在、目录名匹配 `build_<board>` 或 `build_<board>_hcpu` 时才会复用。

## 1. 运行模式判定

| 情况 | 实际运行模式 | 说明 |
| --- | --- | --- |
| `qemu_*` 虚拟板，或 `rtconfig.h` 定义了 `SOC_QEMU` | `qemu`（`mps2-an505`） | 加不加 `--qemu` 都走此模式；固定 `-display none -serial stdio`。 |
| 真板，未传 `--qemu` | 真板（`board`） | 本机执行 `uart` 或 `jlink` 烧录并启动；传 `-m` 时烧完再开串口监控。 |
| 真板，传了 `--qemu` | `qemu_system`（全芯片 QEMU） | 根据构建产物推导机器、Flash/PSRAM、LCD 与触摸配置，直接连接当前终端交互。 |

> **提示**：真板模式下传入 QEMU 专属参数（`--qemu-root`/`--display`/`--qemu-arg`），或 QEMU 模式下**在命令行显式传入**真板参数（`-t`/`-p`/`-b`/`-m`），都会直接报用法错误，避免参数被静默忽略。`.project.toml`、`.sifli/config.toml` 和 `lab.yaml` 中的真板连线不会灌入 QEMU 校验，因此不影响 `run --qemu` 或 `qemu_*` 虚拟板。`lab.yaml` 匹配与切板隔离规则同 [sdk.py flash](flash.md)。

## 2. 参数说明

### 目标与编译

| 参数 | 含义 |
| --- | --- |
| `-d, --device, --board TEXT` | 板名（如 `sf32lb52-lcd_a128r16`、`qemu_sf32lb52x`）或构建目录名/路径；省略时使用全局 `-B`，或按 `.project.toml` → `.sifli/config.toml` → `MENUCONFIG_BOARD` 推导（未配时回退 `build`；配合 `--build` 时按同一顺序解析目标板）。传板名时优先匹配 `build_<板名>`，未带核后缀时回退匹配 `build_<板名>_hcpu`。 |
| `--qemu` | 将真板固件跑在 SiFli 全芯片 QEMU（`qemu_system`）上（目前支持 `SF32LB52X`、`SF32LB56X`、`SF32LB57X`、`SF32LB58X`，不含 `SF32LB55X`，且所装 SiFli QEMU 须包含对应机器模型）；对 `qemu_*` 虚拟板无副作用。交互模式不启动 `-qtest` 上拉初始化，低有效按键可能读为持续按下。 |
| `--build` | 运行前先执行 `scons --board=<board>` 编译（默认不编译）。搭配 `-d` 时须传板名（或已存在的 `build_<board>` 目录名），不支持路径。 |
| `-j, --jobs INTEGER` | 并行编译任务数，仅可配合 `--build` 使用；省略或 `0` 时使用 CPU 核心数。 |
| `--board-search-path, --board_search_path TEXT` | 配合 `--build` 的自定义板卡搜索路径；优先级：命令行 → `.project.toml` → `.sifli/config.toml` → `MENUCONFIG_BOARD_SEARCH_PATH`。 |

### 真板烧录与串口监控（仅真板模式）

| 参数 | 含义 |
| --- | --- |
| `-t, -u, --transport, --protocol [uart\|jlink]` | 烧录方式；未传时按工程/工作区配置 → `lab.yaml`（省略 `flash.method` 时默认 `jlink`）→ `uart` 回退。推荐 `-t`/`--transport`；保留 `-u`/`--protocol` 兼容。 |
| `-p, --port TEXT` | 串口号（Windows 下纯数字如 `8` 自动补为 `COM8`）；未传时从工程/工作区配置或 `lab.yaml` 读取。`lab.yaml` 中若同时配置 `flash.port` 与 `console.port`，烧录和 `-m` 监控会分别使用各自串口。`uart` 烧录必填；启用 `-m`/`--monitor` 时，无论 `uart` 还是 `jlink` 都必须解析到控制台串口（`console.port`、配置中的 `port` 或显式 `-p`）。 |
| `-b, --baud INTEGER` | UART 烧录和 `--monitor` 使用的波特率（须为正整数）；未传时按工程/工作区配置 → `lab.yaml` → `1000000` 回退。 |
| `-m, --monitor` | 烧录完成后在当前终端拉起 `pyserial` `miniterm` 串口监控（自动置 `--dtr 0 --rts 0`，防止 CH343P 等单 USB 板卡被误复位进下载模式）。按 `Ctrl+]` 退出。 |

### QEMU 选项（仅 `qemu` / `qemu_system` 模式）

| 参数 | 含义 |
| --- | --- |
| `--qemu-root TEXT` | 显式指定 QEMU 安装根目录（自动查找 `bin/qemu-system-arm(.exe)`，也兼容直接传可执行文件）。查找优先级：`--qemu-root` → `SIFLI_QEMU_ROOT` → `PATH` → Windows 默认安装目录。 |
| `--display TEXT` | 覆盖 QEMU `-display` 参数（如 `sdl`、`none`）。`qemu_system` 模式下优先取 `--display`，其次 `SIFLI_QEMU_DISPLAY`；两者都未设时，有 LCD 的工程自动省略 `-display` 使用平台默认图形窗口，无 LCD 或不支持时用 `-display none`。`qemu`（`mps2-an505`）模式只支持 `none`。 |
| `--qemu-arg TEXT` | 额外透传给 QEMU 的命令行参数，可重复传递（如 `--qemu-arg -s --qemu-arg -S`），会追加在 `SIFLI_QEMU_EXTRA_ARGS` 之后。 |

## 3. 相关环境变量

| 环境变量 | 作用 |
| --- | --- |
| `SIFLI_QEMU_ROOT` | QEMU 安装根目录（如 `E:\Tools\qemu-sifli-windows-x86_64`）。 |
| `SIFLI_QEMU_DISPLAY` | `qemu_system` 模式默认 `-display` 值，会被 `--display` 覆盖。 |
| `SIFLI_QEMU_EXTRA_ARGS` | 默认附加给 QEMU 的额外参数（按 shell 规则拆分）。 |
| `MENUCONFIG_BOARD` | 目标板名（优先级低于命令行、`.project.toml` 和 `.sifli/config.toml`）。 |
| `MENUCONFIG_BOARD_SEARCH_PATH` | 自定义板卡搜索路径（配合 `--build` 使用；优先级低于命令行、`.project.toml` 和 `.sifli/config.toml`）。 |

## 4. 退出方式与退出码

- **QEMU 模式**：QEMU 直接接管当前终端的 stdio，按 `Ctrl+C` 即可终止并正常退出（退出码 `0`）。
- **真板串口监控**：在 `miniterm` 中按 `Ctrl+]` 退出监控。

下表为 `sdk.py` 通用退出码（其中 `5` 认证错误不会由 `run` 触发）：

| 退出码 | 含义 |
| --- | --- |
| `0` | 执行成功 |
| `1` | 操作被中止（Abort） |
| `2` | 用法或参数错误 |
| `3` | 环境或文件缺失（如未编译、找不到构建目录或 QEMU） |
| `4` | 外部命令执行失败（如 `scons`、`sftool`、QEMU 返回非零） |
| `5` | 认证错误 |
| `10` | 其他致命错误 |

## 5. 示例

```powershell
# 真板 UART 烧录并立即打开串口监控
sdk.py run -d sf32lb52-lcd_a128r16 -p COM8 -m

# 真板 J-Link 烧录并打开串口监控（仅烧录时可省略 -p 和 -m）
sdk.py run -d sf32lb56-lcd_n16r12n1 -t jlink -p COM22 -m

# 真板先编译再烧录运行
sdk.py run -d sf32lb52-lcd_a128r16 --build -j 8 -p COM8 -m

# 真板固件跑全芯片 QEMU（有 LCD 时默认开图形窗口；加 --display none 无头运行）
sdk.py run -d sf32lb52-lcd_a128r16 --qemu
sdk.py run -d sf32lb52-lcd_a128r16 --qemu --display none

# 伪 SoC 虚拟板（自动走 mps2-an505，无需加 --qemu）
sdk.py -C example/test/hal_real/project run -d qemu_sf32lb52x
```
