# sdk.py Command Line

`sdk.py` is the entry point for configuring, building, flashing and testing a
SiFli-SDK project. This page is an index: each command keeps its own page (or
its `--help`) as the source of truth, and `sdk.py --help` / `sdk.py <command>
--help` always describe the revision actually installed.

## Build and Configuration

| Command | Purpose | Documentation |
| --- | --- | --- |
| `build` | Build the project with scons | [Build and Download](../../quickstart/build.md), [Build and Configuration](../build_and_configuration.md) |
| `build-target` | Build one scons target | `sdk.py build-target --help` |
| `menuconfig` | Edit the Kconfig configuration | [menuconfig](../../app_note/menuconfig.md), [Build and Configuration](../build_and_configuration.md) |
| `set-target` | Select the board and save it | [Build and Configuration](../build_and_configuration.md) |
| `fullclean` | Remove the build directories | `sdk.py fullclean --help` |
| `export-codebase` | Export the source/header index | [Build and Configuration](../build_and_configuration.md) |

## Flash and Images

| Command | Purpose | Documentation |
| --- | --- | --- |
| `flash` | Flash firmware over UART or J-Link | `sdk.py flash --help`, [Build and Download](../../quickstart/build.md) |
| `run` | Run firmware on a real board (flash and boot, optional serial monitor) or under QEMU | `sdk.py run --help` |
| `ptab` | Export and inspect a PTAB v3 partition table | `sdk.py ptab --help`, [Partition Table v3](../../middleware/partition_table_v3.md) |
| `ftab-dump` | Dump the contents of `ftab.bin` | [Partition Table](../../middleware/partition_table.md) |

## Test and Debug

| Command | Purpose | Documentation |
| --- | --- | --- |
| `test` | Automated test framework: discover, build, run | [Automated Test Guide](../../app_note/autotest_guide.md) |
| `debug` | Serial/console/probe diagnostics, locally or through a Lab Agent, without a test case | [sdk.py debug](debug.md) |
| `ppk` | Nordic PPK2 power control and current measurement (local or `--agent-url`) | [sdk.py ppk](instruments.md) |
| `la` | Logic-analyzer capture, decode, analysis, and export (local or `--agent-url`) | [sdk.py la](instruments.md) |
| `crash-dump` | Capture and analyze crash dumps | [Crash Dump CLI](../../app_note/crash_dump_cli.md), [Crash Analysis](../../app_note/crash_analysis.md) |

## Packages and Boards

| Command | Purpose | Documentation |
| --- | --- | --- |
| `rt-pkg` | RT-Thread package management | [RT-PKG](../../app_note/rt-pkg.md) |
| `sf-pkg` | SiFli package management | [SiFli Package Registry](../../sf_pkg/index.md) |
| `python-deps` | Manage the Python dependency locks | `sdk.py python-deps --help` |
| `new-board` | Create a board from prompts or JSON | `sdk.py new-board --help`; [Creating a Board](../create_board.md) (manual flow) |

```{toctree}
:hidden:

debug
instruments
```
