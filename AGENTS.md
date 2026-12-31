# SiFli-SDK

This file provides guidance to agents when working with code in this repository.

## Overview

SiFli SDK is an embedded firmware development framework built on RT-Thread RTOS, targeting SiFli Technologies' SoC family. The SDK supports five chip families: SF32LB52X, SF32LB55X, SF32LB56X, SF32LB57X, and SF32LB58X, with some supporting multi-core configurations (HCPU, LCPU and ACPU).

## Environment Setup

`export.ps1` / `export.sh` must be loaded into the current shell. It initializes the build toolchain, selects the SDK Python environment (`tools/locks/default/uv.lock`), and puts its interpreter on `PATH`. Run **any** SDK Python entry point (`sdk.py`, `tools/**/*.py`, the test harness) inside that environment because the system Python lacks `pyyaml`, `pytest`, `pyserial` and `jsonschema`. To add SDK Python dependencies, use `sdk.py python-deps add` (see `docs/source/en/app_development/sdk_cli/python_deps.md`) rather than editing `tools/locks/*/uv.lock` by hand.

### Windows PowerShell

```powershell
.\export.ps1          # do not dot-source: sets process $Env:* and global:sdk.py; exit in script would close caller shell
```

From Git Bash / MSYS, invoke PowerShell instead of `source ./export.sh` (Windows-form `PATH` breaks `python` and `tail`) or calling `tools/locks/default/.venv/Scripts/python.exe` (bypasses the profile lock `~/.sifli/envs/<profile>/<hash>`, `SIFLI_SDK`, and toolchain `PATH`). Clear inherited `MSYSTEM` (`Remove-Item Env:MSYSTEM -ErrorAction SilentlyContinue`) before `sdk.py`, keep the SDK path in single quotes, and escape `\$` for outer Bash double quotes:

```bash
powershell.exe -NoProfile -ExecutionPolicy Bypass -Command "cd 'E:\path\to\SiFli-SDK'; .\export.ps1 > \$null; if (-not \$?) { exit 1 }; python -m unittest discover -s tools/lab/agent/tests -p 'test_*.py'"
```

### Linux/macOS

```bash
source ./export.sh
```

## Build System

The build system uses **SCons** with **Kconfig** for configuration. All builds must run inside the initialized environment above.

`sdk.py` is the unified CLI for build, flash, run (board/QEMU), debug, instruments (`ppk`/`la`), partition tables (`ptab`/`ftab-dump`), board scaffolding (`new-board`), and crash dumps; see [sdk_cli/index.md](docs/source/en/app_development/sdk_cli/index.md) or `sdk.py --help`. Global options (`-C <project_dir>`, `-B <build_dir>`) must precede the subcommand; pass `--board`/`-d` directly instead of mutating workspace `.sifli/config.toml` via `set-target` unless the user asks.

### Building and Configuring

From an example project directory containing `SConstruct` and `proj.conf`:

```bash
scons --board=<board_name> -j8          # outputs under build_<board_name>
sdk.py menuconfig --board=<board_name>  # interactive configuration menu
```

Example HCPU board names: `eh-lb551_hcpu`, `eh-lb563_hcpu`, `ec-lb583_hcpu`, `sf32lb52-lcd_n16r8_hcpu`.

To configure a board core directly, run `sdk.py menuconfig` inside its board directory containing `board.conf` (separate `hcpu` / `lcpu` folders, e.g., `customer/boards/sf32lb52-lcd_a128r16/hcpu` or `lcpu`).

### Project Structure

- `SConscript` / `SConstruct` — SCons build definitions
- `Kconfig` / `Kconfig.proj` — configuration options
- `proj.conf` — default configuration values
- `rtconfig.py` — toolchain/compiler settings
- `<board_name>/ptab.json` or `<board_name>/ptab.yaml` — board-specific partition table

**Dual-Core Projects**: Projects with a user-defined LCPU firmware use `example/<name>/project/{hcpu,lcpu}/`. Build only from `hcpu/` (suffix `_hcpu` may be omitted); `AddChildProj` in `SConstruct` builds LCPU automatically.

### Configuration System

Kconfig priority: `proj.conf` > `board.conf` > Kconfig defaults. The final `.config` and `rtconfig.h` are generated in `project/build_*/`. See [build_and_configuration](docs/source/en/app_development/build_and_configuration.md).

## Automated Tests

The automated test framework lives in `tools/lab/runner/` (discovery, build, run, reporting), `tools/lab/agent/` (machine side, holds real boards), and `tools/lab/instruments/` (shared peer, PPK2, and logic-analyzer modules including `analysis.py`), driven by `sdk.py test` (`list` / `plan` / `run` / `info`) rather than bare `scons`.

Host self-tests need no hardware, but must run in the SDK Python environment from **Environment Setup**:

```bash
python -m unittest discover -s tools/lab/runner/tests -p "test_*.py"
python -m unittest discover -s tools/lab/agent/tests -p "test_*.py"
python -m unittest discover -s tools/lab/instruments/tests -p "test_*.py"
```

On hardware, run `sdk.py test run -T <example dir> -p <board>` inside the initialized environment.

A testcase is declared by `<example dir>/testcase.yaml` with `harness: pytest|console|unity` (plus `project_dir` when `SConstruct` is not at `<example dir>` or `project/`); a pytest suite lives in `harness_config.pytest_root` (conventionally `pytest/`, or a sibling such as `pytest_peer/`). Usage: `docs/source/en/app_note/autotest_guide.md`; design: `tools/lab/runner/DESIGN.md`.

**Negative verification is mandatory** before submitting a new testcase: deliberately break the feature and confirm the case goes red.

## Repository Structure

```
customer/         Board Support Package (board configs, peripheral drivers)
  boards/         Per-board configuration and initialization files (board.h, pin assignments)
  peripherals/    Board-level peripheral drivers

drivers/
  cmsis/          Chip register headers, startup files, linker scripts (per-SoC, e.g. sf32lb52x/)
  hal/            HAL implementation (OS-independent)
  Include/        Public HAL headers
  ll/             Low-level utilities

docs/             SDK Documentation

rtos/
  rtthread/       RT-Thread core + components (finsh shell, ulog, etc.)
    bsp/sifli/    RT-Thread device driver adapters (wraps HAL for OS use)
  os_adaptor/     OS abstraction layer (used by middleware)

middleware/       In-house components (bluetooth, audio, dfu, boot, crypto, etc.)
external/         Third-party libraries (LVGL v8/v9, mbedTLS, CherryUSB, FFmpeg, etc.)
example/          Example projects organized by feature category
tools/            Build tools, flash utilities, image tools, autotest scripts
tests/            Python unit tests for build tooling (flash table generation, etc.)
```

## Architecture Layers

```
Application / Example
        ↓
Middleware (bluetooth stack, audio, DFU, app_fwk, crypto...)
        ↓
RT-Thread RTOS (Device Drivers + Components)
        ↓
HAL (drivers/hal/ — no OS dependency)
        ↓
CMSIS / SoC registers (drivers/cmsis/<soc>/)
        ↓
Hardware (Cortex-M33 HCPU, optional low-power LCPU co-processor)
```

**HAL vs RT-Thread Device Drivers**: HAL is OS-independent and manages interrupts directly. RT-Thread device drivers wrap HAL, expose `rt_device_t`, and manage ISR registration through RT-Thread. Applications should prefer device drivers unless writing OS-independent code.

## Coding Style

- `.clang-format` for C code.
- C comments follow [Coding Style](docs/source/en/contribute/coding_style.md): English only, doxygen style for functions (`/** ... */` with `@brief`, `@param`, `@return`) and struct/enum members (`/**< ... */`).
- Beyond doxygen headings, comment only non-obvious constraints (timing, ordering, alignment, hardware errata), formulas, register/protocol references, or block design summaries — never line-by-line paraphrases or authoring/debugging history (history belongs in the commit message). Apply the cover-the-comment test: delete any statement comment if the code alone tells a maintainer how to change it safely.

## Gerrit AI Review Triage

Gerrit AI review (`sifli-sdk-ai-review`) rescans the whole diff on every new patchset.
Chasing every comment to a zero-comment state turns into an endless patchset loop and keeps
invalidating Verified+1. Treat its comments as input to verify, not as orders:

- Triage each thread against the code: **real defect**, **false positive**, or **ignorable**
  (theoretical edge case with no reachable caller, unsupported usage, wording/style with no
  functional impact). Security, memory-safety, or race findings must not be dismissed as
  ignorable; verify them individually.
- Fix only real defects that affect normal use, correctness, security, or data integrity.
  Do not push a new patchset just to clear false positives or ignorable findings. Once the
  user has confirmed the triage, reply once with the evidence/reason and resolve the thread;
  do not post or resolve without that confirmation.
- Batch Gerrit replies and resolutions into a single `gerrit review` request so a group of
  comments produces one notification round.
- This section governs Gerrit AI review threads; local Reviewer verdicts still follow the
  Review gate below.

## Multi-Agent Collaboration (Orchestrator)

You are the **Orchestrator**: you own planning, integration, quality gates, and final acceptance.
Role prompts live in `.claude/agents/*.md` (harness-neutral bodies; `tools:` frontmatter is Claude
Code only). Separate roles requiring **context isolation** from **working standards / on-demand
subagents**.

### Roles

- **Mandatory isolated subagents** (fresh context; strong model in dual-model mode):
  - `Reviewer` (`.claude/agents/reviewer.md`): every non-trivial diff and every edit to
    agent-loaded files (`AGENTS.md`, `.claude/CLAUDE.md`, `.agents/`, `.claude/agents/`, `skills/`,
    `.dsh/skills/`).
  - `Security Reviewer` (`.claude/agents/security-reviewer.md`): TrustZone/PSA, keys/flash,
    OTA/DFU, network, or external input parsing.
- **Working standards & on-demand subagents** (the main session may execute directly following each
  role's standard; dispatch a subagent when needing context isolation, parallel worktrees, or an
  independent perspective): `Researcher` (`.claude/agents/researcher.md`), `Architect`
  (`.claude/agents/architect.md`), `Developer` (`.claude/agents/developer.md`), `Tester`
  (`.claude/agents/tester.md`), `Documentation Engineer`
  (`.claude/agents/documentation-engineer.md`).

### Harness adapter

| Capability | Claude Code | DSH | Antigravity |
|---|---|---|---|
| Dispatch / continue | `Agent(subagent_type, prompt)` (auto-registered; never inline) / `SendMessage` | `subagent(description, prompt=<body + task>)` / `send_message` | `invoke_subagent(TypeName="self"\|"research", Role, Prompt=<body + task>)` / `send_message` |
| Prompts & review skill | Auto-registered roles; `Skill("sifli-code-review")` | Inline body (no frontmatter); read `skills/sifli-code-review/SKILL.md` (not `.dsh/skills/` shell) | Inline body (no frontmatter); read `skills/sifli-code-review/SKILL.md` |
| Dual-model & isolation | `tools:` enforced; parallel `isolation: "worktree"` | Prompt + diff check; serialize writes | Run `Reviewer`/`Security Reviewer`/`Architect` on strong model (Plan mode `Model="inherit"` or Execute `Model="pro"`, never executor `inherit`). `research` is read-only (no shell); use `self` + diff check when shell/git needed; parallel `Workspace="share"\|"branch"` |

Unlisted harnesses: auto-registered if supported, else inline body sans frontmatter. Large fan-out
(`Workflow`/`workflow`/`run_workflow`) requires user opt-in. Role edits take effect next session
(Claude Code) or next dispatch (DSH / Antigravity).

### Three hard gates

1. **Upstream gate — Plan by risk & uncertainty** (no fixed line-count cutoff; highest matching
   tier wins: `Design Doc` > `Brief Plan` > `Direct`):
   - **Direct**: Clear-scope change with no public contract change (public API/CLI/config/on-flash
     format) and no architectural trade-offs. Execute directly.
   - **Brief Plan**: Medium or multi-file change with minor scope, compatibility, or commit-split
     decisions. State scope, compatibility, and an atomic **Commit Plan** in chat before writing;
     proceed if unambiguous, or confirm if trade-offs exist.
   - **Design Doc (`docs/design/wip/<topic>.md`)**: Cross-layer or >= 3-module change, public
     contract change, new subsystem/example/test suite, or competing options. Follow
     `.claude/agents/architect.md` (including an atomic Commit Plan separating refactors from new
     features and independent features from each other), edit only the git-ignored draft until the
     user explicitly confirms (or explicitly waives) it (the Orchestrator cannot self-waive), then
     execute and verify commit by commit. Re-evaluate tier if scope grows mid-task. Delete the
     `wip` draft after final commit/review — or if the user asks to keep it (`(keep)`), move to
     `docs/design/<topic>.md`, review via Step 3b & Step 5, `git add` (not `git mv`), and commit.

2. **Verification gate — Mandatory regardless of who executes it**:
   - The main session decides whether to run verification directly (following
     `.claude/agents/tester.md`) or dispatch `Tester`, but the gate is never optional.
   - Run what the change admits before the first review and after every fix (host suites,
     cross-build, QEMU, or board; docs-only records `no test`). Check the initialized environment,
     probes/lab config, and existing suites before claiming no runnable environment; report missing
     resources in the unverified list and ask the user.
   - **Reverse verification (sabotage)** is mandatory for new/modified test assets
     (`testcase.yaml`, `pytest/`, `tests/`): break the feature, confirm failure, restore, confirm
     pass. Supply raw commands, outputs, and sabotage evidence to the Reviewer.

3. **Downstream gate — Independent review & atomic commit**:
   - **Who reviews**: Fresh strong-model `Reviewer` for every non-trivial diff and every edit to
     agent-loaded files (listed above); trivial single-file, low-risk edits may be `self-checked`.
     Add `Security Reviewer` on security triggers. Re-checks after fixes return to the **same**
     Reviewer.
   - **Commit message first**: Draft the exact commit message outside the worktree before review
     (`SKILL.md` Step 5.2: WHY paragraph, then HOW paragraph), review it with the diff, and commit
     with `git commit -F <path>`. Stage explicit paths only; re-review if the diff changes after
     review.
   - **Review contract & verdict**: Apply `skills/sifli-code-review/SKILL.md` (Step 1 routing,
     Step 5.5 atomicity, Step 6.3 reverse-verification check, Step 7 severities) and
     `.claude/agents/reviewer.md`; check public-contract changes against the accepted design doc
     (or user-confirmed contract in chat when waived).
     Every review must include mechanical checks run/not run, `verdict`, 4-element findings
     (`path:line`, trigger, consequence, minimal fix; Security Critical/High -> `严重`, Medium ->
     `问题`, Low -> `建议`), and `待确认` items when applicable.
     - `block` (any `严重`): never waived or committed.
     - `comment` (only `问题`): fix, or commit only after explicit user acceptance noted in the
       commit body.
     - `approve`: ready to commit; never substitutes for human sign-off on security, concurrency,
       public-contract, or persistence changes.
   - **Subagent discipline & convergence checkpoint**: Pass a self-contained prompt (`## 任务`,
     `## 上下文`, `## 验收`, `## 边界`) with execution evidence, batch independent read-only calls,
     never parallelize writes to the same file without workspace isolation, and verify child output
     against `git status`/`git diff`, logs, and `path:line`. If **2 fix rounds** do not converge
     (or scope drifts), pause and report the latest verdict to the user.

### Acceptance before reporting

- Confirm diff scope (task-only changes, public compatibility, updated docs for user-visible
  changes) and no leftover draft in `docs/design/wip/`.
- Report concisely: what changed and files, key decisions, executed build/test commands and
  results, honest unverified list (with reasons), and Reviewer `verdict` (plus open `问题`/`待确认`
  needing user input).

### If you are a subagent

If you were started as a subagent rather than as the main session, you are **not** the Orchestrator.
Do not delegate; finish your assigned task, follow your role's output format, and report facts with
`path:line`. Escalate conflicts or missing information instead of guessing.
