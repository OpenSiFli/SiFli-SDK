# sdk.py run

`sdk.py run` runs **real-board firmware** (local flash and boot, optional serial monitor) or **QEMU** (auto-detecting pseudo-SoC `qemu_*` boards, or running real-board firmware on full-chip QEMU with `--qemu`) through one command.

```text
sdk.py [-C <project_dir>] [-B <build_dir>] run [OPTIONS]
```

> **Note**: Global options `-C` and `-B` must appear **before** `run`. `-B` cannot equal the project directory; it applies directly when neither `--build` nor `-d` is passed, while `run --build` reuses it only when the default build directory is missing and the `-B` directory exists with a name matching `build_<board>` or `build_<board>_hcpu`.

## 1. Mode Selection

| Condition | Execution mode | Notes |
| --- | --- | --- |
| `qemu_*` virtual board, or `SOC_QEMU` defined in `rtconfig.h` | `qemu` (`mps2-an505`) | Always used regardless of `--qemu`; fixed `-display none -serial stdio`. |
| Real board without `--qemu` | Real board (`board`) | Flashes locally via `uart` or `jlink` and boots; `-m` opens a serial monitor afterwards. |
| Real board with `--qemu` | `qemu_system` (full-chip QEMU) | Derives machine, flash/PSRAM, LCD, and touch settings from build outputs and attaches directly to the terminal. |

> **Note**: Passing QEMU-only flags (`--qemu-root`, `--display`, `--qemu-arg`) on a real-board run, or **explicitly passing** board flags (`-t`, `-p`, `-b`, `-m`) on the command line for a QEMU run, fails immediately with a usage error instead of ignoring them silently. Real-board wiring in `.project.toml`, `.sifli/config.toml`, or `lab.yaml` is never fed into QEMU validation, so `run --qemu` and `qemu_*` boards remain unaffected. `lab.yaml` matching and board-switch isolation rules are the same as [sdk.py flash](flash.md).

## 2. Options

### Target and Build

| Option | Meaning |
| --- | --- |
| `-d, --device, --board TEXT` | Board name (e.g., `sf32lb52-lcd_a128r16`, `qemu_sf32lb52x`) or build directory name/path; defaults to global `-B`, or resolves via `.project.toml` → `.sifli/config.toml` → `MENUCONFIG_BOARD` (falling back to `build` when unset; `--build` uses the same order for the board name). Checks `build_<board>` first and falls back to `build_<board>_hcpu` when no core suffix is present. |
| `--qemu` | Run a real-board build on SiFli full-chip QEMU (`qemu_system`, currently supporting `SF32LB52X`, `SF32LB56X`, `SF32LB57X`, and `SF32LB58X`, not `SF32LB55X`, provided the installed SiFli QEMU includes the matching machine model); ignored for `qemu_*` boards. Interactive runs skip `-qtest` pull-up initialization, so active-low keys may read as pressed. |
| `--build` | Build with `scons --board=<board>` before running (off by default). With `-d`, pass a board name (or an existing `build_<board>` directory name), not a path. |
| `-j, --jobs INTEGER` | Parallel build jobs; valid only with `--build`. Omitted or `0` uses the CPU count. |
| `--board-search-path, --board_search_path TEXT` | Custom board search path for `--build`. Precedence: CLI → `.project.toml` → `.sifli/config.toml` → `MENUCONFIG_BOARD_SEARCH_PATH`. |

### Real-Board Flashing and Monitor (board mode only)

| Option | Meaning |
| --- | --- |
| `-t, -u, --transport, --protocol [uart\|jlink]` | Flash transport; falls back to project/workspace config → `lab.yaml` (`jlink` when `flash.method` is omitted) → `uart`. Prefer `-t`/`--transport`; `-u`/`--protocol` remain for compatibility. |
| `-p, --port TEXT` | Serial port (on Windows, digits such as `8` expand to `COM8`); defaults to project/workspace config or `lab.yaml`. When `lab.yaml` defines separate `flash.port` and `console.port`, flashing and `-m` monitor use their respective ports. Required for `uart` flashing; when `-m`/`--monitor` is enabled, both `uart` and `jlink` require a resolved console port (`console.port`, configured `port`, or explicit `-p`). |
| `-b, --baud INTEGER` | Baud rate for UART flashing and `--monitor` (positive integer); falls back to project/workspace config → `lab.yaml` → `1000000`. |
| `-m, --monitor` | Launch `pyserial`'s `miniterm` in the current terminal after flashing (sets `--dtr 0 --rts 0` to keep CH343P single-USB boards from resetting into download mode). Press `Ctrl+]` to exit. |

### QEMU Options (`qemu` and `qemu_system` modes only)

| Option | Meaning |
| --- | --- |
| `--qemu-root TEXT` | Explicit QEMU install root (resolving `bin/qemu-system-arm(.exe)` or accepting an executable path directly). Lookup order: `--qemu-root` → `SIFLI_QEMU_ROOT` → `PATH` → standard Windows install paths. |
| `--display TEXT` | Override QEMU `-display` (for example `sdl` or `none`). In `qemu_system` mode, `--display` overrides `SIFLI_QEMU_DISPLAY`; when neither is set, builds with an LCD omit `-display` (using QEMU's default GUI) and headless/unsupported builds pass `-display none`. `qemu` (`mps2-an505`) mode supports only `none`. |
| `--qemu-arg TEXT` | Extra argument forwarded to QEMU; repeatable (e.g., `--qemu-arg -s --qemu-arg -S`) and appended after `SIFLI_QEMU_EXTRA_ARGS`. |

## 3. Environment Variables

| Variable | Purpose |
| --- | --- |
| `SIFLI_QEMU_ROOT` | QEMU install root directory (e.g., `E:\Tools\qemu-sifli-windows-x86_64`). |
| `SIFLI_QEMU_DISPLAY` | Default `-display` value for `qemu_system` mode (overridden by `--display`). |
| `SIFLI_QEMU_EXTRA_ARGS` | Default extra arguments appended to QEMU invocations (shell-split). |
| `MENUCONFIG_BOARD` | Target board name (lower precedence than CLI, `.project.toml`, and `.sifli/config.toml`). |
| `MENUCONFIG_BOARD_SEARCH_PATH` | Custom board search path for `--build` (lower precedence than CLI, `.project.toml`, and `.sifli/config.toml`). |

## 4. Exiting and Exit Codes

- **QEMU modes**: QEMU inherits the terminal's stdio directly; press `Ctrl+C` to terminate it cleanly (exit code `0`).
- **Real-board serial monitor**: Press `Ctrl+]` to exit `miniterm`.

The table below lists common `sdk.py` exit codes (`5` is not triggered by `run`):

| Exit code | Meaning |
| --- | --- |
| `0` | Success |
| `1` | Aborted |
| `2` | Usage or option error |
| `3` | Missing environment or file (for example, unbuilt project, missing build dir, or missing QEMU) |
| `4` | External command failed (non-zero exit from `scons`, `sftool`, or QEMU) |
| `5` | Authentication error |
| `10` | Other fatal error |

## 5. Examples

```powershell
# Flash over UART and open the serial monitor
sdk.py run -d sf32lb52-lcd_a128r16 -p COM8 -m

# Flash over J-Link and open the serial monitor (omit -p and -m to flash only)
sdk.py run -d sf32lb56-lcd_n16r12n1 -t jlink -p COM22 -m

# Build first, then flash and monitor on a real board
sdk.py run -d sf32lb52-lcd_a128r16 --build -j 8 -p COM8 -m

# Run a real-board build on full-chip QEMU (GUI by default when LCD is enabled; add --display none for headless)
sdk.py run -d sf32lb52-lcd_a128r16 --qemu
sdk.py run -d sf32lb52-lcd_a128r16 --qemu --display none

# Run a pseudo-SoC virtual board (uses mps2-an505 automatically)
sdk.py -C example/test/hal_real/project run -d qemu_sf32lb52x
```
