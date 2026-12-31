# sdk.py flash

`sdk.py flash` programs an **already-built** firmware image to a locally attached board (**does not** build automatically).

```text
sdk.py [-C <project_dir>] [-B <build_dir>] flash [OPTIONS]
```

> **Note**: Global options `-C` and `-B` must appear **before** `flash`. Use [sdk.py run](run.md) if you also want to build first or open a serial monitor right after flashing.

## 1. Options

| Option | Meaning |
| --- | --- |
| `-t, -u, --transport, --protocol [uart\|jlink]` | Download transport; falls back to project/workspace config → `lab.yaml` (`jlink` when `flash.method` is omitted) → `uart`. Prefer `-t`/`--transport`; `-u`/`--protocol` remain for backward compatibility. |
| `-p, --port TEXT` | Serial port for UART flashing (for example `COM8` or `/dev/ttyUSB0`); defaults to project/workspace config or `lab.yaml`. Required for `uart`; on Windows, bare digits (e.g., `8`) expand to `COM8` and lowercase `com8` normalizes to `COM8`. |
| `-b, --baud INTEGER` | Baud rate for UART flashing (positive integer); falls back to project/workspace config → `lab.yaml` → `1000000`. |
| `-d, --device, --board TEXT` | Target board or build directory, taking precedence over global `-B`, `.project.toml`, and `.sifli/config.toml`; an empty string raises a usage error. |

## 2. Build Directory Resolution and Flash Backends

### Build Directory Resolution

- **When `-d` is passed**, the first existing directory wins in this order:
  1. Absolute path (if the directory exists);
  2. `<project_dir>/<d>` (for example, `build_sf32lb52-lcd_a128r16_hcpu`);
  3. `<project_dir>/build_<d>`;
  4. If `<d>` does not end with `_hcpu`, `_lcpu`, or `_acpu`, `<project_dir>/build_<d>_hcpu`.
- **When `-d` is omitted**, `sdk.py` uses global `-B`, or the default build directory derived from `.project.toml` → `.sifli/config.toml` → `MENUCONFIG_BOARD`.
- **Board-switch isolation**: When the effective base board (ignoring core suffix) differs from the configured board (via `-d`, a `build_<board>` `-B` directory, or a project `.project.toml` overriding `board`), stale `testbed`/`transport`/`port`/`baud` values from the old board are ignored and `lab.yaml` is matched dynamically against the new board.
- **`lab.yaml` mapping**: Matches `~/.sifli/lab/lab.yaml` (overridable via `lab_config`) by `testbed` id or `platform` (including comma-separated multi-platform entries). `flash.method` maps `sftool` → `uart` and `jlink` → `jlink` (defaulting to `jlink` when omitted, matching Lab Agent); `uartburn` requires an explicit `-t`. Flash port uses `flash.port`, falling back to `console.port`.

### Flash Backends

- **`uart` (default)**: Reads `sftool_param.json` in the build directory (`chip`, `memory` defaulting to `nor`, and `write_flash.files`), then runs `sftool -p <port> -b <baud> -c <chip> -m <memory> write_flash <file[@addr]>...`.
- **`jlink`**: Runs `download.bat` (Windows) or `download.sh` (Linux/macOS) in the build directory.

## 3. Examples

```powershell
# UART flash (default -t uart, -b defaults to 1000000)
sdk.py flash -p COM8

# On Windows, pass bare port digits and omit the _hcpu suffix
sdk.py flash -d sf32lb52-lcd_a128r16 -p 8 -b 1000000

# J-Link flash
sdk.py flash -d sf32lb56-lcd_n16r12n1 -t jlink

# Specify a project directory from outside the project
sdk.py -C example/get-started/hello_world/rtt/project flash -d sf32lb52-lcd_a128r16 -p COM8
```

Further reading: [sdk.py run](run.md), [Build and Download](../../quickstart/build.md).
