# sdk.py flash

`sdk.py flash` 将本机**已编译好的**固件烧录到直连开发板（**不会**自动编译）。

```text
sdk.py [-C <工程目录>] [-B <构建目录>] flash [选项]
```

> **注意**：全局选项 `-C` 和 `-B` 必须写在 `flash` **之前**。如果希望先编译、或烧完立即打开串口监控，请改用 [sdk.py run](run.md)。

## 1. 参数说明

| 参数 | 含义 |
| --- | --- |
| `-t, -u, --transport, --protocol [uart\|jlink]` | 下载方式，默认 `uart`。推荐使用 `-t`/`--transport`；保留 `-u`/`--protocol` 向后兼容。 |
| `-p, --port TEXT` | UART 烧录串口号（如 `COM8`、`/dev/ttyUSB0`）。`uart` 方式必填；在 Windows 下纯数字（如 `8`）会自动补全为 `COM8`，小写 `com8` 会规范化为 `COM8`。 |
| `-b, --baud INTEGER` | UART 烧录波特率，默认 `1000000`。 |
| `-d, --device, --board TEXT` | 指定目标板或构建目录，优先级高于全局 `-B` 和 `.project.toml`；传空字符串会报用法错误。 |

## 2. 构建目录解析与烧录方式

### 构建目录解析

- **传入 `-d` 时**，按以下顺序查找并取第一个已存在的目录：
  1. 绝对路径（目录已存在）；
  2. `<工程目录>/<d>`（例如 `build_sf32lb52-lcd_a128r16_hcpu`）；
  3. `<工程目录>/build_<d>`；
  4. 当 `<d>` 未带 `_hcpu`、`_lcpu`、`_acpu` 后缀时，回退查找 `<工程目录>/build_<d>_hcpu`。
- **省略 `-d` 时**，使用全局 `-B` 指定的目录；未传 `-B` 时使用由 `.project.toml` 推导的默认构建目录。

### 烧录后端

- **`uart`（默认）**：读取构建目录中的 `sftool_param.json`（`chip`、`memory`，默认为 `nor`，以及 `write_flash.files`），组装并调用 `sftool -p <port> -b <baud> -c <chip> -m <memory> write_flash <file[@addr]>...`。
- **`jlink`**：在构建目录下执行 `download.bat`（Windows）或 `download.sh`（Linux/macOS）。

## 3. 示例

```powershell
# UART 烧录（默认 -t uart，-b 默认 1000000）
sdk.py flash -p COM8

# Windows 下可直接传串口数字，并省略 _hcpu 后缀
sdk.py flash -d sf32lb52-lcd_a128r16 -p 8 -b 1000000

# J-Link 烧录
sdk.py flash -d sf32lb56-lcd_n16r12n1 -t jlink

# 在工程外通过 -C 指定工程目录
sdk.py -C example/get-started/hello_world/rtt/project flash -d sf32lb52-lcd_a128r16 -p COM8
```

延伸阅读：[sdk.py run](run.md)、[构建与下载](../../quickstart/build.md)。
