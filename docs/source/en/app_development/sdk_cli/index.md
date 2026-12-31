# sdk.py Command Line

`sdk.py` is the unified command-line entry point for SiFli-SDK, covering configuration, building, flashing, running, testing, and tooling. This page introduces only the most common commands; full options and specialized commands live in their topic guides or `sdk.py <command> --help`.

## 1. Environment Setup

Activate the SDK environment from the repository root before running any `sdk.py` command:

```powershell
# Windows PowerShell (do not run sdk.py inside Git Bash / MSYS)
. .\export.ps1
```

```bash
# Linux / macOS
source ./export.sh
```

Run commands inside a project directory (containing `SConstruct`); when running from elsewhere, pass `-C <project_dir>` before the subcommand. See [Configuration and Build Commands](build.md) for global options, exit codes, and `@file` expansion, or run `sdk.py --help` / `sdk.py <command> --help` for quick option lookup.

## 2. Common Commands

### Configuration (`set-target`, `menuconfig`)

- `set-target`: Save the default board and optional wiring settings to workspace `.sifli/config.toml` (git-ignored), shared across all projects in the workspace and isolated per worktree; pass `--local` to write to project `.project.toml`.
- `menuconfig`: Launch the interactive Kconfig configuration menu.

```powershell
sdk.py set-target sf32lb52-lcd_a128r16
sdk.py menuconfig
```

See [Configuration and Build Commands](build.md), [Build and Configuration](../build_and_configuration.md), and [menuconfig](../../app_note/menuconfig.md) for details.

### Build (`build`, `fullclean`)

- `build`: Build the project with `scons`, writing outputs to `build_<board>_hcpu` (or `build_<board>` when a core suffix is specified). Use `build-target` when you only need a single `scons` target.
- `fullclean`: Remove the build directories for the configured board (`.project.toml`, falling back to `.sifli/config.toml`; requires `set-target` first).

```powershell
sdk.py build
sdk.py fullclean
```

See [Configuration and Build Commands](build.md), [Build and Download](../../quickstart/build.md), and [Build and Configuration](../build_and_configuration.md) for details.

### Flash (`flash`)

Program an already-built firmware image to a locally attached board (does not build automatically). UART (`sftool`) is used by default; J-Link is also supported. `-t`/`-p`/`-b` can be omitted when configured in `.sifli/config.toml` or `~/.sifli/lab/lab.yaml`.

```powershell
sdk.py flash -p COM8                            # UART flash (default)
sdk.py flash -d sf32lb56-lcd_n16r12n1 -t jlink  # J-Link flash
```

See [sdk.py flash](flash.md) for all options and directory resolution rules, and [Build and Download](../../quickstart/build.md) for the full flashing flow.

### Run (`run`)

Run firmware on a real board (flash and boot, with optional serial monitor) or under QEMU through one command. Pseudo-SoC `qemu_*` boards are detected automatically, and real-board firmware can run on full-chip QEMU with `--qemu`.

```powershell
sdk.py run -p COM8 -m                                          # Real board: flash and monitor (Ctrl+] to exit)
sdk.py run -d sf32lb52-lcd_a128r16 --qemu                      # Real-board firmware on full-chip QEMU (Ctrl+C to exit)
sdk.py -C example/test/hal_real/project run -d qemu_sf32lb52x  # Pseudo-SoC virtual board on QEMU
```

See [sdk.py run](run.md) for mode selection, all options, environment variables, and exit codes.

## 3. Other Commands and Guides

Beyond the core workflow above, the remaining top-level `sdk.py` subcommands are covered by their dedicated topic guides:

| Command | Purpose | Documentation |
| --- | --- | --- |
| `test` | Automated test framework: discover, build, run | [Automated Test Guide](../../app_note/autotest_guide.md) |
| `debug` | Serial, console, and probe diagnostics locally or via Lab Agent | [sdk.py debug](debug.md) |
| `ppk` | Nordic PPK2 power control and current measurement | [sdk.py ppk](instruments.md) |
| `la` | Logic-analyzer capture, decode, analysis, and export | [sdk.py la](instruments.md) |
| `crash-dump` | Capture and analyze crash dumps | [Crash Dump CLI](../../app_note/crash_dump_cli.md), [Crash Analysis](../../app_note/crash_analysis.md) |
| `ptab` | Export and inspect a PTAB v3 partition table | [Partition Table Commands](ptab.md), [Partition Table v3](../../middleware/partition_table_v3.md) |
| `ftab-dump` | Dump the contents of `ftab.bin` | [Partition Table Commands](ptab.md), [Partition Table](../../middleware/partition_table.md) |
| `ptm` | Check, compile, and assemble PTM programs, disassemble PTM words | [PTM Language Guide](../../hal/ptm_lang.md), [PTM Assembler Guide](../../hal/ptm_asm.md) |
| `rt-pkg` | RT-Thread package management | [RT-PKG](../../app_note/rt-pkg.md) |
| `sf-pkg` | SiFli package management | [SiFli Package Registry](../../sf_pkg/index.md) |
| `new-board` | Create a board from prompts or JSON | [sdk.py new-board](new_board.md), [Creating a Board](../create_board.md) |
| `build-target` | Build a single `scons` target | [Configuration and Build Commands](build.md) |
| `export-codebase` | Export source and header file indexes | [Configuration and Build Commands](build.md), [Build and Configuration](../build_and_configuration.md) |
| `python-deps` | Manage Python dependency locks | [sdk.py python-deps](python_deps.md) |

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
