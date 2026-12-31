# sdk.py Configuration and Build Commands

This page documents `sdk.py`'s global options, common exit codes, target board resolution rules, and the six configuration and build subcommands: `set-target`, `menuconfig`, `build`, `build-target`, `fullclean`, and `export-codebase`.

## 1. Global Options and General Conventions

Syntax:

```text
sdk.py [GLOBAL_OPTIONS] <command> [COMMAND_OPTIONS]
```

> **Note**: Global options must appear **before** the subcommand, for example: `sdk.py -C example/get-started/hello_world/rtt/project build`.

| Global option | Meaning |
| --- | --- |
| `-C, --project-dir PATH` | Project directory. If omitted, `sdk.py` walks up from the current directory looking for `.project.toml`, falling back to the current directory if none is found. |
| `-B, --build-dir PATH` | Explicitly select a build directory, overriding the default build directory (derived from `.project.toml` → `.sifli/config.toml` → `MENUCONFIG_BOARD`; appends `_hcpu` when no `_hcpu`/`_lcpu`/`_acpu` suffix is present; falls back to `build` when unset; cannot equal the project directory). Currently applies directly only to `flash` (when `-d` is omitted) and `run` (when neither `--build` nor `-d` is passed); `run --build` reuses it only when the default build directory is missing and the `-B` directory exists with a name matching `build_<board>` or `build_<board>_hcpu`. |
| `-v, --verbose` | Enable verbose logging (currently reserved for future environment check and debug log output). |
| `--no-hints` | Disable troubleshooting hints on errors (currently read only by legacy tool helpers; v2 subcommands do not consume it). |
| `--strict-extensions` | Abort if an external extension (`*_ext.py` under `SIFLI_SDK_EXTRA_ACTIONS_PATH`) or a project-level `sdk_ext.py` fails to load (by default it logs a warning and skips it). |
| `--version` | Show the SiFli-SDK version and exit. |
| `--help` | Show top-level help; pass after a subcommand (`sdk.py <command> --help`) to inspect that command's options. |

- **Argument files**: Any argument starting with `@` (such as `sdk.py @args.txt`) is expanded from the file's whitespace- or newline-separated tokens, supporting recursive expansion with cycle detection.
- **Common exit codes**:

| Exit code | Meaning |
| --- | --- |
| `0` | Success |
| `1` | Aborted |
| `2` | Usage or option error |
| `3` | Missing environment or file (for example, unbuilt project, missing build dir, or missing QEMU) |
| `4` | External command failed (non-zero exit from `scons`, `sftool`, or QEMU) |
| `5` | Authentication error |
| `10` | Other fatal error |

## 2. Target Board Resolution and Workspace Config

For `menuconfig`, `build`, `build-target`, and `export-codebase`, resolution follows this **strict precedence** (uses no additional environment variables, and does not read `SIFLI_TEST_BINDING`):

- **Target board**: CLI `--board` → project `.project.toml` → workspace `.sifli/config.toml` → `MENUCONFIG_BOARD` env var.
- **Board search path**: CLI `--board-search-path` / `--board_search_path` → project `.project.toml` → workspace `.sifli/config.toml` → `MENUCONFIG_BOARD_SEARCH_PATH` env var.
- **Lab config file** (per-board physical wiring reuse): project `.project.toml` `lab_config` → workspace `.sifli/config.toml` `lab_config` → default `~/.sifli/lab/lab.yaml`. `lab_config` accepts an absolute path, `~/...`, a directory (appends `lab.yaml`), a relative path (resolved against the project dir or `.sifli/`), or a bare filename (falls back to `~/.sifli/lab/<filename>` when not found in the base dir).

Three commands differ:

- `set-target` does **not** read `MENUCONFIG_BOARD_SEARCH_PATH` (except `--show`).
- `menuconfig` allows omitting the board (for example, when editing `board.conf` inside a board directory).
- `fullclean` reads `board` only from `.project.toml` → `.sifli/config.toml`; it accepts no `--board` option and ignores environment variables.

> **Workspace / worktree isolation**: `.sifli/` is listed in the repository root `.gitignore`. Running `sdk.py set-target` inside any example under the SDK writes `<SDK_ROOT>/.sifli/config.toml`; external projects without `.git` fall back to `<SDK_ROOT>/.sifli/config.toml` when `SIFLI_SDK_PATH` is set (or `<project_dir>/.sifli/config.toml` otherwise), and never write to `~/.sifli/config.toml`.

## 3. Command Reference

### `sdk.py set-target [BOARD]`

Save target configuration to workspace `.sifli/config.toml` by default (or project `.project.toml` with `--local`), supporting partial updates. Switching to a different base board (ignoring core suffix) automatically clears stale `testbed`, `transport`, `port`, and `baud` (unless explicitly provided in the same command), while keeping `board_search_path` and `lab_config`.

| Argument / Option | Meaning |
| --- | --- |
| `BOARD` (optional) | Target board name, such as `sf32lb52-lcd_a128r16`. |
| `--board-search-path, --board_search_path TEXT` | Custom board search path. |
| `--testbed TEXT` | Testbed `id` in `lab.yaml` when multiple testbeds match the board. |
| `--lab-config TEXT` | Path or filename overriding `~/.sifli/lab/lab.yaml`. |
| `-t, -u, --transport, --protocol [uart\|jlink]` | Default flash transport for real boards. |
| `-p, --port TEXT` | Default serial port for UART flash or serial monitor. |
| `-b, --baud INTEGER` | Default baud rate (positive integer). |
| `--local` | Write to or clear project `.project.toml` (cannot be combined with `--show`). |
| `--show` | Show the effective merged config, source files, and matched Lab testbed. |
| `--clear` | Remove workspace `.sifli/config.toml` (or project `.project.toml` with `--local`). |

### `sdk.py menuconfig`

Invoke `tools/kconfig/menuconfig.py` to launch the interactive Kconfig menu.

| Option | Meaning |
| --- | --- |
| `--board TEXT` | Target board name; falls back to `.project.toml` → `.sifli/config.toml` → `MENUCONFIG_BOARD` (all optional). |
| `--board-search-path, --board_search_path TEXT` | Custom board search path; falls back to `.project.toml` → `.sifli/config.toml` → `MENUCONFIG_BOARD_SEARCH_PATH`. |

### `sdk.py build`

Run `scons --board=<board> -j<jobs>` to build the whole project. Outputs default to `build_<board>_hcpu` (or `build_<board>` when a core suffix is already present).

| Option | Meaning |
| --- | --- |
| `--board TEXT` | Target board name; falls back to `.project.toml` → `.sifli/config.toml` → `MENUCONFIG_BOARD`. |
| `--board-search-path, --board_search_path TEXT` | Custom board search path; falls back to `.project.toml` → `.sifli/config.toml` → `MENUCONFIG_BOARD_SEARCH_PATH`. |
| `-j, --jobs INTEGER` | Number of parallel build jobs; omitting it or passing `0` uses the CPU count. |

### `sdk.py build-target <TARGET>`

Build a single `scons` target (for example, the `cdb` alias to generate `compile_commands.json`, or a specific `.o` / output file).

| Argument / Option | Meaning |
| --- | --- |
| `TARGET` (required) | Name of the `scons` target to build. |
| `--board TEXT` | Same as `build`. |
| `--board-search-path, --board_search_path TEXT` | Same as `build`. |
| `-j, --jobs INTEGER` | Same as `build`. |

### `sdk.py fullclean`

Delete `build_<board>` and `build_<board>_*` directories inside the project directory for the board configured in `.project.toml` → `.sifli/config.toml` (ignores `MENUCONFIG_BOARD`). Takes no extra options and requires running `sdk.py set-target <board>` first.

### `sdk.py export-codebase`

Run `scons --board=<board> --target=json -s` to export source and header file indexes for IDEs or code indexing tools.

| Option | Meaning |
| --- | --- |
| `--board TEXT` | Same as `build`. |
| `--board-search-path, --board_search_path TEXT` | Same as `build`. |

## 4. Examples

```powershell
# 1. Save default target board to .sifli/config.toml and inspect it
sdk.py set-target sf32lb52-lcd_a128r16
sdk.py set-target --show
sdk.py menuconfig

# 2. Full build (8 parallel jobs)
sdk.py build -j 8

# 3. Build a single scons target (e.g., generate compile_commands.json)
sdk.py build-target cdb

# 4. Export source/header index or clean build directories
sdk.py export-codebase
sdk.py fullclean

# 5. Specify a project directory from outside the project
sdk.py -C example/get-started/hello_world/rtt/project build --board sf32lb52-lcd_a128r16
```

Further reading: [Build and Configuration](../build_and_configuration.md), [menuconfig](../../app_note/menuconfig.md), [Build and Download](../../quickstart/build.md).
