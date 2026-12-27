# SiFli-SDK

This file provides guidance to agents when working with code in this repository.

## Overview

SiFli SDK is an embedded firmware development framework built on RT-Thread RTOS, targeting SiFli Technologies' SoC family. The SDK supports five chip families: SF32LB52X, SF32LB55X, SF32LB56X, SF32LB57X, and SF32LB58X, with some supporting multi-core configurations (HCPU, LCPU and ACPU).

## Environment Setup

`export.ps1` / `export.sh` must be loaded into the current shell. It initializes the build toolchain, selects the SDK Python environment (`tools/locks/default/uv.lock`), and puts its interpreter on `PATH`. Run **any** SDK Python entry point (`sdk.py`, `tools/**/*.py`, the test harness) inside that environment because the system Python lacks `pyyaml`, `pytest`, `pyserial` and `jsonschema`.

### Windows PowerShell

```powershell
. .\export.ps1        # dot-source, so the environment persists in this shell
```

Use PowerShell on Windows even when your shell is Git Bash / MSYS: the generated helper writes `PATH` in Windows form (backslashes, `;`), so `python` and `tail` do not resolve in a POSIX shell. A PowerShell started from Git Bash inherits `MSYSTEM`, which `sdk.py` rejects; clear it with `Remove-Item Env:MSYSTEM` before running it.

### Windows: running from a Bash tool (Git Bash)

When the shell is Git Bash on Windows, start PowerShell from Bash and dot-source `export.ps1` in the same invocation. Do **not** `source ./export.sh` in Git Bash (Windows-form `PATH` breaks `python` and `tail`), and do **not** call `tools/locks/default/.venv/Scripts/python.exe` (it bypasses the profile lock `~/.sifli/envs/<profile>/<hash>`, `SIFLI_SDK`, and toolchain `PATH`).

```bash
powershell.exe -NoProfile -ExecutionPolicy Bypass -Command "cd 'E:\path\to\SiFli-SDK'; . .\export.ps1 > \$null; python -m unittest discover -s tools/lab/agent/tests -p 'test_*.py'"
```

Keep the SDK path in single quotes and escape `\$` for the outer Bash double quotes. When running `sdk.py`, clear `MSYSTEM` first (`Remove-Item Env:MSYSTEM -ErrorAction SilentlyContinue`).

### Linux/macOS

```bash
source ./export.sh
```

## Build System

The build system uses **SCons** with **Kconfig** for configuration. All builds must run inside the initialized environment above.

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

You are the **Orchestrator** of an engineering team: you own planning, dispatch, integration and final acceptance; subagents own execution. Role prompts live in `.claude/agents/*.md` with harness-neutral bodies (`tools:` frontmatter is Claude Code only).

### Roles

| Role | Use when | Prompt file |
|---|---|---|
| Researcher | Locate implementation, trace call chains, confirm root cause (read-only) | `.claude/agents/researcher.md` |
| Developer | Implement embedded C or build/tooling changes | `.claude/agents/developer.md` |
| Reviewer | Independent review of any non-`direct:` diff and rule-file edits (read-only, fresh context) | `.claude/agents/reviewer.md` |
| Architect | Cross-module/cross-layer design, public API or format changes | `.claude/agents/architect.md` |
| Tester | Test design/execution, honest "executed vs not executed" reporting | `.claude/agents/tester.md` |
| Security Reviewer | TrustZone/PSA, keys/flash, OTA/DFU, network or external input parsing | `.claude/agents/security-reviewer.md` |
| Documentation Engineer | Public API/Kconfig/CLI/example changes needing docs | `.claude/agents/documentation-engineer.md` |

### Harness adapter

| Capability | Claude Code | DSH | Antigravity |
|---|---|---|---|
| Start a subagent | `Agent(subagent_type="<role>", prompt=<task>)` | `subagent(description="<role>: <task>", prompt=<role body> + <task>)` (`description` required) | `invoke_subagent(TypeName="self"\|"research", Role="<role>", Prompt=<role body> + <task>)` |
| Role source | Auto-registered from `.claude/agents/*.md`; never inline | Not registered; inline body without YAML frontmatter | Not registered; inline body without YAML frontmatter |
| Inherit context | `Agent(subagent_type="fork")` | `subagent_fork` | Default fresh; pass prior context in prompt |
| Continue same agent | `SendMessage(agentId, ...)` | `send_message` | `send_message(Recipient=<conversationId>, ...)` |
| Model selection | Default (`inherit`) | Default | **Dual-model (Orchestrator) mode**: dispatch read-only `Reviewer`, `Security Reviewer`, and `Architect` on the strong model — preferably from Plan mode (`enter_plan_mode` after tests and commit-message draft, then `Model="inherit"`), or with explicit `Model="pro"` from Execute mode. Never run `Reviewer`, `Security Reviewer`, or `Architect` on the lightweight executor model via `inherit`. |
| Large fan-out | `Workflow` (user opt-in) | `workflow` (ask user first) | `run_workflow` (ask user first) |
| Review rules skill | `Skill("sifli-code-review")` | `skill("sifli-code-review")` returns `.dsh/skills/` shell; read `skills/sifli-code-review/SKILL.md` | Auto-discovered via `.agents/skills.json`; read `skills/sifli-code-review/SKILL.md` |
| Read-only enforcement | `tools:` enforced | Prompt + diff check | `research` read-only (no shell; e.g. Architect); `self` for roles needing shell/git (e.g. Reviewer, prompt + diff check) |
| Parallel writes | `Agent(..., isolation: "worktree")` | None; serialize | `Workspace="share"\|"branch"` (or serialize) |
| Role edits take effect | Next session | Next dispatch | Next dispatch |

For any unlisted harness: use the Claude Code style if the role is auto-registered; otherwise inline the role body.

### Dispatch rules

0. **Classify before writing (hard gate).** Before the first write of any kind (`Write`/`Edit`,
   shell redirection, or script), state in your next user message:
   `direct: <paths>; estimated <n files, +a/-b lines>; public contract: none` or
   `design: docs/design/wip/<topic>.md` (append `(keep)` if the user asked to keep it). `paths`
   lists every file added, changed, or regenerated in the repo for commit; verify estimates against
   the actual diffstat at re-judgment and acceptance.
   - `direct:` covers only: (a) a single existing file <= ~20 lines with no new file and no public
     contract change (public header API/enum/typedef/macro, CLI, config schema, or
     on-flash/protocol format), or (b) a single existing `.md` doc or existing rule file at any
     size. Exempt from the design gate.
   - `design:` covers everything else (new file, > ~20 code lines, multi-file, public contract
     change, new example/test asset). Edit nothing in the repo except `docs/design/wip/<topic>.md`
     until the user explicitly confirms it (the Orchestrator cannot accept its own design; detailed
     user constraints do not waive this gate). Re-run classification if scope grows mid-task. Keep
     sketches outside the worktree (any file written into the repo counts as implementation).
     `docs/design/wip/` is git-ignored: delete the draft after the final commit and review (when
     `(keep)` applies — close-out of the same task, no re-classification — move it to
     `docs/design/<topic>.md`, review it with Step 3b and Step 5, then `git add` — `git mv`
     rejects an untracked source — and commit once no `严重` finding remains). Long-lived user docs
     belong in `docs/source/{en,zh_CN}/` or a component `DESIGN.md`.
1. **Research, design & specialists.** Use Researcher when the codebase is unfamiliar or root cause
   is unclear; for any `design:` task (whether dispatching an Architect subagent — recommended when
   spanning >= 3 modules, crossing layers, or changing a public contract — or authoring
   `docs/design/wip/<topic>.md` directly), follow `.claude/agents/architect.md`, including an
   explicit Commit Plan with atomic commit boundaries and per-commit verification, and
   execute/verify commit by commit; Tester whenever tests can run or test design is needed (failure
   modes, seams, unverified list);
   Security Reviewer on security triggers; Documentation Engineer on user-visible contract changes.
2. **Test before the first review.** Run what the change admits (`tests/`, `tools/lab/runner/tests`,
   `tools/lab/agent/tests`, `tools/lab/instruments/tests`, cross-build, QEMU, or board); docs-only changes record "no test"
   instead of skipping silently. Establish "no runnable environment" by checking
   `export.ps1`/`export.sh`, probes/lab config, and existing suites; list missing resources in
   `待确认` and the unverified list, and ask the user.
3. **Who reviews.** Every diff and commit message is reviewed to the same rules. Use a **fresh
   Reviewer** for any non-`direct:` diff and any edit to agent-loaded files (`AGENTS.md`,
   `.claude/CLAUDE.md`, `.agents/`, `.claude/agents/`, `skills/`, `.dsh/skills/`); review other
   `direct:` edits in the current context (`self-checked`). Re-checks after a fix return to the
   **same** Reviewer (or re-run `self-checked`).
4. **Parallelism.** Batch independent delegations in one message. Use workflow scripts only for
   large homogeneous fan-out with user agreement. Never parallelize writes to the same file without
   harness isolation.

### Dispatch protocol

1. Compose a self-contained prompt (`## 任务`, `## 上下文`, `## 验收`, `## 边界`). Include execution
   evidence (commands + outputs + Tester seam/reverse-verification results) once run, or clues
   before run; include the git-ignored `docs/design/wip/<topic>.md` path when an Architect ran.
2. Deliver per Harness adapter (never inline auto-registered roles; start Researcher and Reviewer
   in a fresh context rather than inheriting session history, and continue the same Reviewer on
   fix re-checks).
3. Verify child output directly against `git status`/`git diff`, build/test output, and cited
   `path:line`.
4. Fix loop: Developer -> build & test -> Reviewer -> fix (with fresh build/test output) -> same
   Reviewer re-checks. **Max 2 fix rounds** per commit diff (first review is not a round; same cap
   for `self-checked`). At the cap, report the last verdict without resetting the count; the user
   may accept open `问题` (`comment`), authorize a new round, or change scope (re-entering Rule 0).

### Review gate & commit checklist

1. **Draft the commit message before review** in a temp file outside the worktree (apply `SKILL.md`
   Step 5.2: problem paragraph first, resolution paragraph second, no hunk-by-hunk tour), review
   that exact file with the diff, and commit with `git commit -F <path>`.
2. **Apply `skills/sifli-code-review/SKILL.md`** (default target Step 0c local uncommitted
   changes): Step 1-2, the matching step (Step 4 `example/` code, Step 3 example READMEs, Step 3b
   `docs/` and agent docs — check both `en` and `zh_CN` for bilingual docs, Step 6 test assets),
   Step 5 (including Step 5.5 atomicity) on the exact commit message file (or `git log -1 --format=%B <rev>`), and Step 7
   severities. For public-contract changes, check against the accepted design doc.
3. **Acceptable review**: states mandatory `verdict` (`block` for any `严重` — never waived or
   committed; `comment` when only `问题` remain — commit only after explicit user acceptance of
   findings and verdict named in the commit body; `approve` otherwise), lists findings
   (`严重`/`问题`/`建议`/`OK`, `path:line`, trigger, consequence, minimal fix), records mechanical
   checks run (command + output) and not run (a verdict resting on recollection is not a review),
   and puts unproven items in `待确认` (Step 6.3 overrides for test assets: missing
   reverse-verification is a `问题`). Security Reviewer maps Critical/High -> `严重`, Medium ->
   `问题`, Low -> `建议`. `approve` is not a substitute for human sign-off on security, concurrency,
   public-contract or persistence changes.
4. **Before committing**: if the diff changes after review, re-review before committing; stage
   explicit paths so `git status` shows only task files.

### Acceptance before reporting

- Verify diff scope (task-only changes; public API/Kconfig/format compatibility; docs updated when
  user-visible behavior changed) and confirm no task draft remains under `docs/design/wip/`.
- Report: what changed, files, key decisions, executed build/test commands and results, honest
  unverified list (with reasons), and process evidence (dispatch path, design doc path or `N/A`,
  `direct:` diffstat/contract check, review verdict, steps checked, fresh Reviewer vs
  `self-checked`, and any accepted `问题` / round restart / scope change).

### If you are a subagent

If you were started as a subagent rather than as the main session, you are **not** the Orchestrator.
Do not delegate; finish your assigned task, follow your role's output format, and report facts with
`path:line`. Escalate conflicts or missing information instead of guessing.
