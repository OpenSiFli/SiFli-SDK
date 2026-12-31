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
| `-B, --build-dir PATH` | Explicitly select a build directory, overriding the default build directory (`build_<board>_hcpu` derived from `.project.toml`, or `build` when `.project.toml` is absent; only `_hcpu` skips suffixing—pass `-B` or `-d` explicitly for `_lcpu`/`_acpu`; cannot equal the project directory). Currently applies directly only to `flash` (when `-d` is omitted) and `run` (when neither `--build` nor `-d` is passed); `run --build` reuses it only when the default build directory is missing and the `-B` directory exists with a name matching `build_<board>` or `build_<board>_hcpu`. |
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

## 2. Target Board Resolution

For `menuconfig`, `build`, `build-target`, and `export-codebase`:

- **Target board**: resolved in order `--board` → `MENUCONFIG_BOARD` environment variable → `board` in `.project.toml`.
- **Board search path**: resolved in order `--board-search-path` / `--board_search_path` → `MENUCONFIG_BOARD_SEARCH_PATH` environment variable → `board_search_path` in `.project.toml`.

Three commands differ:

- `set-target` does **not** read `MENUCONFIG_BOARD_SEARCH_PATH`.
- `menuconfig` allows omitting the board (for example, when editing `board.conf` inside a board directory).
- `fullclean` reads **only** `board` from `.project.toml`; it accepts no `--board` option and does not read environment variables.

## 3. Command Reference

### `sdk.py set-target <BOARD>`

Save the default target board to `.project.toml` so later `build`, `menuconfig`, `flash`, and `run` calls can omit it.

| Argument / Option | Meaning |
| --- | --- |
| `BOARD` (required) | Target board name, such as `sf32lb52-lcd_a128r16`. |
| `--board-search-path, --board_search_path TEXT` | Custom board search path; also persisted to `.project.toml`. |

### `sdk.py menuconfig`

Invoke `tools/kconfig/menuconfig.py` to launch the interactive Kconfig menu.

| Option | Meaning |
| --- | --- |
| `--board TEXT` | Target board name; also reads `MENUCONFIG_BOARD` or `.project.toml` (all optional). |
| `--board-search-path, --board_search_path TEXT` | Custom board search path; also reads `MENUCONFIG_BOARD_SEARCH_PATH` or `.project.toml`. |

### `sdk.py build`

Run `scons --board=<board> -j<jobs>` to build the whole project. Outputs default to `build_<board>_hcpu` (or `build_<board>` when a core suffix is already present).

| Option | Meaning |
| --- | --- |
| `--board TEXT` | Target board name; also reads `MENUCONFIG_BOARD` or `.project.toml`. |
| `--board-search-path, --board_search_path TEXT` | Custom board search path; also reads `MENUCONFIG_BOARD_SEARCH_PATH` or `.project.toml`. |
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

Delete `build_<board>` and `build_<board>_*` directories inside the project directory for the board saved in `.project.toml`. Takes no extra options and requires running `sdk.py set-target <board>` first.

### `sdk.py export-codebase`

Run `scons --board=<board> --target=json -s` to export source and header file indexes for IDEs or code indexing tools.

| Option | Meaning |
| --- | --- |
| `--board TEXT` | Same as `build`. |
| `--board-search-path, --board_search_path TEXT` | Same as `build`. |

## 4. Examples

```powershell
# 1. Save default target board and configure Kconfig
sdk.py set-target sf32lb52-lcd_a128r16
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
