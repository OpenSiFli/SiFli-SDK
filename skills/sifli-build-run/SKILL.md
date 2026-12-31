---
name: sifli-build-run
description: Configure, build, flash, and run SiFli SDK firmware on real boards or QEMU via `sdk.py` (`build`, `flash`, `run`, `menuconfig`, `fullclean`). Use when asked to compile/build an example or project, flash/download firmware, run on a board, run on full-chip QEMU (`--qemu`) or pseudo-SoC `qemu_*` virtual boards, clean build outputs, or asks "编译", "烧录", "下载固件", "运行例程", "用板子xxx编译/运行", "QEMU 运行".
---

# SiFli Build, Flash, and Run

Workflow and agent traps for building, flashing, and running SiFli SDK firmware across Windows, Linux, and macOS.

**CLI reference (source of truth):** `sdk.py <cmd> --help` and:
- `docs/source/en/app_development/sdk_cli/build.md` (`set-target`, `menuconfig`, `build`, `fullclean`, global options, exit codes)
- `docs/source/en/app_development/sdk_cli/flash.md` (`flash`, directory resolution, `lab.yaml` mapping)
- `docs/source/en/app_development/sdk_cli/run.md` (`run`, board vs `qemu_system` vs `qemu` modes, env vars)

This skill does not restate full option tables; check those docs or `--help` for exact flags and defaults.

## 1. Environment Setup

Run `sdk.py` inside the initialized SDK environment from `AGENTS.md` (Environment Setup): `.\export.ps1` on Windows PowerShell, `source ./export.sh` on Linux/macOS. When invoking from Git Bash on Windows, follow `AGENTS.md` to run via PowerShell and clear `MSYSTEM` before `sdk.py`.

## 2. Target, Project, and Config Discipline

- **Find valid boards**: list `customer/boards/`. Board names may include `_hcpu` / `_lcpu` / `_acpu` suffixes.
- **Find project root**: locate the directory containing `SConstruct` (commonly `example/<category>/<name>/project/`). For **dual-core** projects (`project/{hcpu,lcpu}/`), build only from `project/hcpu/` — `AddChildProj` builds LCPU automatically.
- **Global options first**: `-C <project_dir>` and `-B <build_dir>` must appear **before** the subcommand.
- **Do not mutate `.sifli/config.toml` unasked**: pass `--board <board>` / `-d <board>` explicitly instead of running `sdk.py set-target`. `set-target` writes worktree-shared `.sifli/config.toml` (or `.project.toml` with `--local`); only run it when the user explicitly asks to set, switch, or clear the default target. If the user omits a board, check `sdk.py set-target --show` first or ask.

## 3. Core Workflow

| Goal | Command | Notes |
| --- | --- | --- |
| Build | `sdk.py -C <dir> build --board <board> [-j <n>]` | Defaults to `build_<board>_hcpu` (or `build_<board>` if core suffix is already present) |
| Flash only | `sdk.py -C <dir> flash -d <board> [-t uart\|jlink] [-p <port>]` | Does **not** build automatically; falls back to `.project.toml` / `.sifli/config.toml` / `~/.sifli/lab/lab.yaml` |
| Build + run (real board) | `sdk.py -C <dir> run -d <board> --build [-t uart\|jlink] [-p <port>]` | Omit `--build` when already built |
| Run on full-chip QEMU | `sdk.py -C <dir> run -d <board> --qemu --display none` | Add `--build` to compile first |
| Run pseudo-SoC `qemu_*` | `sdk.py -C <dir> run -d qemu_<soc>` | Uses `mps2-an505` automatically (`--display none` only) |
| Configure Kconfig | `sdk.py -C <dir> menuconfig --board <board>` | Interactive TUI; user must drive it directly |
| Clean board build dirs | `sdk.py -C <dir> fullclean` | Takes no `--board`; requires `board` in `.project.toml` or `.sifli/config.toml` |

## 4. Agent Traps (Non-Interactive & QEMU)

- **`sdk.py run -m` hangs non-interactive shells**: `-m`/`--monitor` launches `pyserial`'s `miniterm` (exits on `Ctrl+]`). For agent log capture, run `sdk.py flash ...` followed by `sdk.py debug console <PORT> --no-dtr --no-rts --seconds <n>` (see `sifli-board-debug`).
- **`sdk.py run --qemu` defaults to a GUI window when LCD is enabled**: always pass `--display none` for headless/agent runs, and bound runtime (timeout or background process) because interactive QEMU runs until `Ctrl+C`.
- **Full-chip QEMU SoC support**: `--qemu` (`qemu_system`) supports `SF32LB52X`, `SF32LB56X`, `SF32LB57X`, and `SF32LB58X` — **not** `SF32LB55X` — and requires a matching SiFli QEMU build (`--qemu-root` or `SIFLI_QEMU_ROOT`).
- **Active-low keys on interactive `--qemu`**: interactive runs skip `-qtest` pull-up initialization, so active-low keys may read as pressed.
- **No mixed board/QEMU flags**: passing `-t`, `-p`, `-b`, or `-m` explicitly on a QEMU run, or `--qemu-root`, `--display`, or `--qemu-arg` on a real-board run, fails immediately with exit code `2`.
- **Switching boards ignores stale wiring**: when `-d` targets a different base board than the configured target, stale `testbed`/`transport`/`port`/`baud` are ignored and `lab.yaml` is re-matched.

## 5. Build Outputs and Failure Triage

Artifacts land in `<project_dir>/build_<board>_hcpu/` (or `build_<board>/` with core suffix):
- `main.elf` — ELF executable (for symbols / disassembly / crash analysis)
- `ftab.bin` — flash partition table (inspect with `sdk.py ftab-dump`, see `sifli-ptab`)
- `sftool_param.json` — inputs for UART flashing (`sftool`)
- `download.bat` / `download.sh` — script invoked by `-t jlink`

Common failures (exit codes in `build.md` / `run.md`):
- **Exit `2` (usage error)**: misplaced global `-C`/`-B` (must precede subcommand), mixed board/QEMU flags, or empty `-d`.
- **Exit `3` (missing env/file)**: unbuilt project when running `flash`/`run` without `--build`, missing `sftool_param.json`, or missing QEMU binary (`SIFLI_QEMU_ROOT` / `--qemu-root`).
- **Exit `4` (external command failed)**: `scons` compile error, busy COM port, or `sftool` failure. For deep-sleep UART timeout (`Failed to download stub: Timeout`), busy `Sifli_Trace` ports, or J-Link attach errors, switch to `sifli-board-debug`.
- **Dirty worktree warning**: non-blocking during builds.
