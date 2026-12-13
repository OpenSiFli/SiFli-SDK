# SiFli-SDK

This file provides guidance to agents when working with code in this repository.

## Overview

SiFli SDK is an embedded firmware development framework built on RT-Thread RTOS, targeting SiFli Technologies' SoC family. The SDK supports five chip families: SF32LB52X, SF32LB55X, SF32LB56X, SF32LB57X, and SF32LB58X, with some supporting multi-core configurations (HCPU, LCPU and ACPU).

## Environment Setup

`export.ps1` / `export.sh` must be loaded into the current shell. It initializes more than the build
toolchain: it also selects the SDK Python environment (the `uv`-locked profile in
`tools/locks/default/uv.lock`) and puts its interpreter on `PATH`. Run **any** SDK Python entry point
in that environment — `sdk.py`, `tools/**/*.py`, the test harness — because the system Python lacks
`pyyaml`, `pytest`, `pyserial` and `jsonschema`.

### Windows PowerShell

```powershell
. .\export.ps1        # dot-source, so the environment persists in this shell
```

Use PowerShell on Windows even when your shell is Git Bash / MSYS. On Windows, the generated helper
writes `PATH` in Windows form (backslashes, `;`), so no entry resolves in a POSIX shell: `python` and
`tail` are not found. A PowerShell started from Git Bash inherits `MSYSTEM`, which `sdk.py` rejects;
clear it with `Remove-Item Env:MSYSTEM` before running it.

### Windows: running from a Bash tool (Git Bash)

This section is Windows-only. On Linux/macOS, use `source ./export.sh` below.

When the shell is Git Bash but the command must run in the SDK environment, start PowerShell from
Bash and dot-source `export.ps1` in the same invocation. Do **not** `source ./export.sh` in Git Bash:
as above, the generated `PATH` is Windows-form, so `python` and `tail` disappear. Do **not** call
`tools/locks/default/.venv/Scripts/python.exe` either: that project environment is not part of the
SDK setup, and it bypasses the environment the profile lock selects
(`~/.sifli/envs/<profile>/<hash>`) plus the `SIFLI_SDK` and toolchain `PATH` that `export.ps1`
exports.

```bash
powershell.exe -NoProfile -ExecutionPolicy Bypass -Command "cd 'E:\path\to\SiFli-SDK'; . .\export.ps1 > \$null; python -m unittest discover -s tools/lab_agent/tests -p 'test_*.py'"
```

`\$null` is escaped because the outer shell is Bash. Keep the SDK path in single quotes so
PowerShell does not expand `$` inside it; Bash still expands `$` inside the outer double quotes, so
escape it for Bash (`\$`) as well. If the command runs `sdk.py`, clear the inherited `MSYSTEM`
first (`Remove-Item Env:MSYSTEM -ErrorAction SilentlyContinue`), as noted above.

### Linux/macOS

```bash
source ./export.sh
```

## Build System

The build system uses **SCons** with **Kconfig** for configuration. All builds must run inside the
environment set up above.

### Building a Project

Navigate to an example's project directory which contains file `SConstruct` and `proj.conf`, then:

#### Build for a specific board
```
scons --board=<board_name> -j8
```
The artifacts are generated under directory `build_<board_name>`. 

#### Interactive configuration menu

```bash
sdk.py menuconfig --board=<board_name>
```

Example board names: `eh-lb551_hcpu`, `eh-lb563_hcpu`, `ec-lb583_hcpu`, `sf32lb52-lcd_n16r8_hcpu` for HCPU core.


### Configure a Board
Navigate to a board directory which contains file `board.conf` (`HCPU` and `LCPU` have separate folders), then type

```
sdk.py menuconfig
```

E.g., enter `customer/boards/sf32lb52-lcd_a128r16/hcpu` and execute `sdk.py menuconfig` to configure core `HCPU` of board `sf32lb52-lcd_a128r16`,
enter `customer/boards/sf32lb52-lcd_a128r16/lcpu` and execute `sdk.py menuconfig` to configure core `LCPU` of board `sf32lb52-lcd_a128r16`,


### Project Structure

Each example project contains:
- `SConscript` / `SConstruct` — SCons build definitions
- `Kconfig` / `Kconfig.proj` — configuration options
- `proj.conf` — default configuration values
- `rtconfig.py` — toolchain/compiler settings
- `<board_name>/ptab.json` or `<board_name>/ptab.yaml` — board-specific partition table

#### Dual-Core Projects

Some projects has user-defined LCPU firmware project, project structure lo like below

```
example/<name>/project/hcpu/   ← HCPU firmware project
example/<name>/project/lcpu/   ← LCPU firmware project
```

There's no need to build LCPU firmware separately. Just enter hcpu directory and run build command with HCPU board name, e.g. `sf32lb56-lcd_n16r12n1_hcpu` (suffix `_hcpu` could be omitted), it would build LCPU firmware automatically as LCPU is added as child project (by command `AddChildProj` in `SConstruct`).



### Configuration System

SDK uses Kconfig for configuration (Linux kernel style):
- Default values from Kconfig files
- Board-specific overrides in `board.conf`
- Project-specific overrides in `proj.conf`
- Final `.config` and `rtconfig.h` generated in `project/build_*/` during compilation

Configuration priority: `proj.conf` > `board.conf` > Kconfig defaults

For details read [build_and_configuration](docs\source\en\app_development\build_and_configuration.md)

## Automated Tests

The automated test framework lives in `tools/sdk_test/` (discovery, build, run, reporting) and `tools/lab_agent/` (machine side, holds the real boards). It is driven by `sdk.py test` (list / plan / run / info), not by a bare `scons`.

Framework self-tests need no hardware, but they must run in the SDK Python environment set up in
**Environment Setup**: the system Python lacks `pyyaml`, `pytest`, `pyserial` and `jsonschema`, and
the suite then fails at import with `pyyaml is required to read feature files` (or
`No module named 'pytest'`). That is the environment, not the code. The same applies to `sdk.py
test ...`, not only to the self-tests.

```bash
python -m unittest discover -s tools/sdk_test/tests -p "test_*.py"
python -m unittest discover -s tools/lab_agent/tests -p "test_*.py"
```

On hardware, run a case with `sdk.py test run -T <example dir> -p <board>`, in an environment initialized via `export.ps1` / `export.sh`.

A testcase is declared by `<example dir>/testcase.yaml` with `harness: pytest|console|unity` (plus `project_dir` when the `SConstruct` is not at the example root or its `project/` child); a pytest suite lives in the directory `harness_config.pytest_root` names (conventionally `<example dir>/pytest/`, or a sibling such as `pytest_peer/` when one example has several cases). Usage is in `docs/source/en/app_note/autotest_guide.md`, design intent in `tools/sdk_test/DESIGN.md`.

**Negative verification is mandatory** before submitting a new testcase: deliberately break the feature and confirm the case goes red, because a green run on a working board does not prove the assertions are right. See "Negative verification" in the autotest guide.

## Repository Structure

```
customer/         Board Support Package (board configs, peripheral drivers)
  boards/         Per-board configuration and initialization files (board.h, pin assignments)
  peripherals/    Board-level peripheral drivers

drivers/
  cmsis/          Chip register headers, startup files, linker scripts
    sf32lb52x/    Per-SoC: startup_<chip>.c, <chip>.h register maps, *.sct/*.ld
    sf32lb55x/    (same pattern for each supported SoC)
    ...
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
RT-Thread RTOS
  ├── RT-Thread Device Drivers
  └── RT-Thread Components
        ↓
HAL (drivers/hal/ — no OS dependency)
        ↓
CMSIS / SoC registers (drivers/cmsis/<soc>/)
        ↓
Hardware (Cortex-M33 HCPU, optional low-power LCPU co-processor)
```

**HAL vs RT-Thread Device Drivers**: HAL is OS-independent and manages interrupts directly. RT-Thread device drivers sit on top of HAL, expose a standard `rt_device_t` interface, and manage ISR registration through RT-Thread. Applications should prefer device drivers unless writing OS-independent code.

## Coding Style
- `.clang-format` for C code
- C comments follow [Coding Style](docs/source/en/contribute/coding_style.md): English only, doxygen style
  for functions (`/** ... */` with `@brief`, `@param`, `@return`) and for struct members / enum values
  (`/**< ... */`)
- Beyond the doxygen headings above, a comment states only what a maintainer needs to know to
  change the code safely and cannot infer from it: non-obvious constraints (timing, ordering,
  alignment, hardware errata), formulas, register/protocol references, or the design summary of a
  non-trivial block. This narrows the linked Coding Style: a comment explains intent and design,
  not a line-by-line account of what the next statement does. Never record the authoring or
  debugging process, or earlier versions and alternatives; the history of a change belongs in the
  commit message, while a constraint that still governs the code stays in the comment. Apply the
  cover-the-comment test to statement comments: hide the comment, and delete it if what remains
  still tells a maintainer, at a glance, how to change that code correctly.

## Multi-Agent Collaboration (Orchestrator)

You are the **Orchestrator** of a small engineering team: you own planning, dispatch, integration and
final acceptance; subagents own execution. Full design: `.agents/orchestrator-architecture.md`.
Role prompts: `.claude/agents/*.md`. Their bodies are harness-neutral: they say what each role must
do, never which tool to use. The frontmatter `tools:` list is for Claude Code's registration only;
DSH ignores it. How a role reaches a subagent differs by harness — see "Harness adapter".

### Roles

| Role | Use when | Prompt file |
|---|---|---|
| Researcher | Locate implementation, trace call chains, confirm root cause (read-only) | `.claude/agents/researcher.md` |
| Developer | Implement embedded C or build/tooling changes | `.claude/agents/developer.md` |
| Reviewer | Independent review of any non-`direct:` diff and of rule-file edits (read-only, fresh context) | `.claude/agents/reviewer.md` |
| Architect | Cross-module/cross-layer design, public API or format changes | `.claude/agents/architect.md` |
| Tester | Test design/execution, honest "executed vs not executed" reporting | `.claude/agents/tester.md` |
| Security Reviewer | TrustZone/PSA, keys/flash, OTA/DFU, network or external input parsing | `.claude/agents/security-reviewer.md` |
| Documentation Engineer | Public API/Kconfig/CLI/example changes needing docs | `.claude/agents/documentation-engineer.md` |

### Harness adapter

The sections below are harness-neutral. These are the mechanics, which are not:

| Capability | Claude Code | DSH |
|---|---|---|
| Start a subagent | `Agent(subagent_type="<role>", prompt=<task>)` | `subagent(description="<role>: <task>", prompt=<role body> + <task>)` — `description` is required |
| Role source | Auto-registered from `.claude/agents/*.md`; do not inline | Not registered; read the file and inline the body |
| Inherit context | `Agent(subagent_type="fork")` | `subagent_fork` |
| Continue the same agent | `SendMessage(agentId, ...)` | `send_message` |
| Large fan-out | `Workflow`, only when the user asks for it or agrees | `workflow`; ask the user first (only Claude Code enforces it) |
| Load review rules by name | `Skill("sifli-code-review")` | `skill("sifli-code-review")` returns only the entry shell `.dsh/skills/sifli-code-review/SKILL.md`; the rules still come from `skills/sifli-code-review/SKILL.md` |
| Read-only enforcement | `tools:` frontmatter is enforced | Not enforced; prompt + diff check |
| Isolated parallel writes | `Agent(..., isolation: "worktree")` | none; serialize |
| Role edits take effect | definitions are loaded at session start; if an edit seems ignored, start a new session | next dispatch (read each time) |

When a harness is not listed, decide by whether the role is available as a registered agent type:
if it is, use the Claude Code column; if not, inline the role file.

### Dispatch rules

0. **Classify before writing (hard gate).** Before the first write of any kind (a `Write`/`Edit`
   tool, shell redirection, or a script), state the classification in the message to the user
   you are about to send: `direct: <paths>; estimated <n files, +a/-b lines>; public contract: none`
   or `design: docs/design/wip/<topic>.md`. The line carries the facts the choice rests on, not
   only the choice: `paths` lists every file the deliverable adds or changes, including files the
   change generates or regenerates in the repository for commit, and `public contract` is `none`
   or names what changes. The file and line counts can only be an estimate before the first
   write; check them against the actual diffstat when the scope is re-judged and at acceptance.
   Anything that is not a `direct:` edit needs a design document: a new file, a code change past
   ~20 lines, a change across files, a public header/CLI/config/format change (a new or renamed
   enum member, typedef or macro in a public header counts), or a new example/test asset.
   For a `design:` task, until that design document exists and the user has accepted it, edit
   nothing in the repository except `docs/design/wip/<topic>.md`. A `direct:` task is exempt from
   this gate; rule 1 still defines what counts as a `direct:` edit. "Accepted" means the user
   explicitly confirmed the design; the Orchestrator cannot accept its own design. Detailed
   constraints from the user narrow the design space; they do not waive this gate. If the scope
   grows mid-task (new layer, new file, new test asset, new public interface, a file the change
   now regenerates), re-run this step before continuing and re-judge the full deliverable rather
   than inherit the earlier classification. Sketches and draft code belong outside the repository
   worktree (e.g. the session's temporary directory); a file written into the repository is
   implementation, whatever it is called. Working design documents live in `docs/design/wip/`,
   which is git-ignored; `docs/design/` holds design records that are committed. A `direct:`
   task writes no design document, so the rules below about the working document apply to
   `design:` tasks only. Unless the user asked to keep the document (say so in the
   classification line, `design: docs/design/wip/<topic>.md (keep)`), delete
   `docs/design/wip/<topic>.md` at close-out, after the task's last implementation commit and
   the final review; it is never committed. Keeping it is a close-out step of that same
   task, not a new task to classify: move the file to `docs/design/<topic>.md`, review it as a
   normal `docs/` change together with its commit message (Step 3b and Step 5), then, only once
   the review closes with no unresolved 严重 (blocking) finding, `git add` it (`git mv` rejects
   an untracked source) and commit it; run the close-out check after that. The directory being
   ignored also means a forgotten draft does not show up in `git status` — at task close it must
   hold no document this task wrote. User-facing documentation that must outlive the task belongs
   in `docs/source/{en,zh_CN}/` or a component's `DESIGN.md`.
1. **Direct edits: do them yourself, then get them reviewed.** Single existing file, ≤ ~20 lines,
   no new file, no public contract change (rule 0 lists what counts). An existing documentation
   file (`.md`) and an existing rule file are `direct:` edits at any size. A `direct:` edit needs
   no design document; it is reviewed in the current context, except a rule-file edit, which
   rule 4 sends to a fresh Reviewer. Either way the commit message is reviewed.
2. Research before implementation when the codebase is unfamiliar or the root cause is unclear.
3. Design first (Architect) when the change spans ≥3 modules or crosses layers, or changes a public
   contract (header API, CLI, config schema, on-flash/protocol format).
4. The review always happens; this rule decides only **who** performs it. Two kinds of diff get a
   **fresh Reviewer**: one that is not a `direct:` edit, and one that touches a file loaded into a
   later agent session — instructions, role or skill (`AGENTS.md`, `.claude/CLAUDE.md`, `.agents/`,
   `.claude/agents/`, `skills/`, `.dsh/skills/`) — so an existing rule file always does. Every
   other diff is reviewed in the current context, by the same rules and to the same verdict. A
   re-check after a fix goes back to the same Reviewer (continue that agent; do not start a new
   one), or is re-run in the current context.
5. Test the change before the first review, and let the change decide how: the SDK's own suites
   (`tests/`, `tools/sdk_test/tests`, `tools/lab_agent/tests`), a cross-build, the QEMU carrier, or
   the board. A change that admits no test (docs only) records that instead of skipping silently.
   "No runnable environment" is a conclusion to establish, not a default: check what `export.ps1` /
   `export.sh` provides (compiler and SDK Python environment), whether a board is reachable through
   the probe or the lab-runner config, and which suites exist; when a resource you need is missing,
   name it in 待确认 and the report's unverified list (what was not run or not confirmed), and ask
   the user. Add Tester when tests can actually run **or when the change needs test design**
   (failure modes, seams, what cannot be executed); with no runnable environment the Tester still
   delivers the test plan and fills in the unverified list. Add Security Reviewer when a security
   trigger is hit; add Documentation Engineer when a user-visible contract changed.
6. Batch independent delegations in one message and keep working. Use a workflow script only for
   large, homogeneous fan-out, and only when the user asks for one or agrees to it — Claude Code's
   tool contract requires that opt-in and DSH's does not, so asking first is the safe rule on both.
   A handful of independent jobs belongs in one message with several subagent calls. Do not parallelize tasks
   that write the same files unless the harness can isolate them (see "Harness adapter").

### Dispatch protocol (do this every time)

1. Compose the task prompt. It must be self-contained, because the child does not see this
   conversation unless it inherits context: `## 任务` (goal + verifiable done criteria), `## 上下文`
   (paths, prior findings, board, constraints), `## 验收` (how you will check), `## 边界` (do not
   delegate; stop and report when out of scope). A dispatch made once the change has been built or
   run carries the execution evidence: the commands run and what came back (build, host tests, QEMU
   or board), plus the Tester's level/seam table and reverse-verification results when a Tester
   ran; without that evidence the Reviewer sees only the diff and cannot tell "not done" from "not
   written". A dispatch made before the change has been built or run — the first Researcher pass —
   carries the clues instead: the question, the observed behavior, the paths and the scope, and
   says why nothing has been run. When an Architect has run, include the accepted design document
   path in `## 上下文`; a Reviewer of a public-contract change needs it to check the implementation
   against the design. The working document is git-ignored, so pass it by path: `git status` will
   not surface it.
2. Deliver it the way the harness expects:
   - Roles auto-registered (Claude Code): `Agent(subagent_type="<role>", prompt=<task prompt>)`.
   - Roles not registered (DSH): prepend the role file body verbatim (without the YAML frontmatter)
     to the task prompt and call `subagent`.

   Never inline the body in a harness that already registers it — the definition is duplicated, and
   falling back to a generic agent to make it work silently drops the role's `tools:` restriction.
3. Use a fresh context for Researcher/Reviewer — independence matters. Inherit context only when the
   child genuinely needs this conversation's history.
4. Do not trust a child's summary: check `git status`/`git diff`, build output, and cited
   `path:line` before accepting.
5. Fix loop: Developer → compile and test → Reviewer → fix → same Reviewer re-checks (continue that
   agent with the new diff; open a fresh Reviewer only for final high-risk sign-off). A fix changes
   behavior, so the re-check is given the fix's own build and test results rather than the ones from
   before it. A fix round is one fix plus its re-check; the first review is not a round, and the
   budget is per reviewed diff (one commit's change set), not per task. **Max 2 fix rounds** either
   way — a review in the current context is capped the same as a Reviewer loop. The Orchestrator
   never resets the count on its own: at the cap it reports the last verdict. With `comment` the
   user may accept the open 问题 and commit; with `block` or `comment` the user may also authorize a
   new round of fixes and restart the count, or change the scope, which re-enters rule 0 as a new
   task with a fresh budget while the earlier rounds stay on record. An `approve` commits as usual.

### Review gate

A review is the same act whoever performs it: apply Step 1–Step 2, the step that matches the diff,
and Step 5 to the commit message, then state a `verdict` — `block` for any 严重 finding (a 严重
is never waived), `comment` when only 问题 remain, `approve` otherwise — and list the findings and
待确认 items under the same headings either way. Rule 4 decides who performs it. A review run in
the current context is recorded as `self-checked` together with its verdict — it is not an
independent review, because the same context wrote the diff and the message.

Running out of rounds never turns into an approval: the last verdict stands unchanged. A diff with
any 严重 finding is never committed, whatever the round count; when only 问题 remain, it is
committed only after the user explicitly accepts them, and the commit body names the accepted
findings and the verdict — so `git log` distinguishes "reviewed and approved" from "committed with
accepted findings".

The rules live in one file: `skills/sifli-code-review/SKILL.md` (single source; this
workspace does not split `references/`). In DSH, `skill("sifli-code-review")` returns only the entry
shell under `.dsh/skills/`, so the rules themselves still come from that file. Its default target is
Step 0c — the local uncommitted changes — and that needs no checkout. Read Step 1–Step 2, then the
step that matches the change: Step 4 for `example/` code, Step 3 for example READMEs, Step 3b for
`docs/` (also `.agents/` and `AGENTS.md`-style agent docs), Step 5 for commit messages, Step 6 for
test assets (`pytest/`, `testcase.yaml`, `tools/sdk_test/tests/**`, `tools/lab_agent/tests/**`,
`tests/**`), Step 7 for the severity labels. The report skeleton is the role file's own output
format for a Reviewer; a review in the current context uses those same headings. A `verdict` line
is mandatory either way. The skill is named `sifli-code-review` in both harnesses.

A review is acceptable only when it states a `verdict` (`block`/`comment`/`approve`), its
findings carry the skill's severity label (严重/问题/建议/OK), `path:line`, trigger, consequence
and minimal fix; items that cannot be verified go to "待确认" and are not counted as findings
(they never need acceptance; the report lists them).
For test assets Step 6.3 overrides that: missing reverse-verification evidence is a finding
(问题), not 待确认. It also states the mechanical checks it ran — the command and its output —
and names the checks it did not run; for the commit message, it measures the exact text
`git commit -F` will read (before the commit) or `git log -1 --format=%B <rev>` returns (after
it), not a paraphrase or a re-wrapped copy. A verdict that rests on
recollection is not a review. `approve` means "no blocking issue found", not "proven correct"; security,
concurrency-model, public-contract and persistence changes still need a human decision. The
Security Reviewer maps its own labels onto the same scale: Critical/High → 严重 (`block`),
Medium → 问题 (`comment`), Low → 建议, unproven paths → 待确认.

For a public-contract change, give the Reviewer the accepted design document and the acceptance
criteria together with the diff; the Reviewer checks the implementation against the design, not
the diff in isolation.

### Acceptance before reporting

- Build/test actually executed, with command and result recorded; the unverified list names what was
  not run or not confirmed, and why.
- Diff contains only task-related changes (no drive-by formatting/renames).
- Public API/Kconfig/format compatibility checked; docs updated when user-visible behavior changed.
- Process evidence: the dispatch path taken (`direct` / `research → design → dev → review`),
  the accepted design document path (N/A for a `direct:` task), and the review record — verdict,
  the steps checked (the diff's own step plus Step 5 on the commit message), whether a fresh
  Reviewer or `self-checked`, plus any user acceptance of open 问题 (named in the commit body),
  authorization to restart the round count, or scope change re-entering rule 0 as a new task with
  the earlier rounds on record.
- For a `direct:` task, the classification line still describes the change: its `paths` and its
  file/line estimate are checked against the actual diffstat, and its `public contract` against
  the diff (rule 0); a difference is explained in the final report, and a `design:` line records
  N/A.
- Final report: what changed, files, key decisions, build/test evidence, the unverified list,
  review verdict.
- No document this task wrote is left under `docs/design/wip/`; a kept one is committed under
  `docs/design/`.

### Before each commit (Orchestrator)

The review gate above already names the steps; these are the ones that are
easy to skip. Do them in this order:

1. Draft the commit message **before** the review — the Reviewer's, or your own
   for a `direct:` diff — in a message file outside the worktree (the session's
   temp directory), commit with `git commit -F <that path>`, and review that file
   with the diff, so Step 5 covers the text that will actually be committed. Do
   not write the message after the review.
   Apply Step 5.2 of the review skill while drafting: the first body sentence
   names the point — the problem when there is one, otherwise the decision; keep
   the problem and the resolution in separate paragraphs, problem first; name a
   file or function only where the reader needs it to follow that point; length
   is fine as long as every paragraph carries something the diff cannot show; a
   body that tours the diff hunk by hunk is a 问题.
2. A diff that touches `docs/` is reviewed with Step 3b; for a bilingual doc,
   check `en` and `zh_CN` in the same pass.
3. If the diff changed after the review, send it back to the same reviewer — the
   fresh Reviewer, or a re-run of your own check; do not commit a diff the
   verdict predates.
4. Stage explicit paths; `git status` must show only task files (no drive-by
   submodule or untracked changes).
5. Record the executed test/board evidence and the review record — verdict, the
   steps checked (the diff's own step plus Step 5), fresh Reviewer vs
   `self-checked` — in the report; a commit carrying accepted 问题 names them and
   the verdict in its own body. "Not executed" stays "not executed".

### If you are a subagent

If you were started as a subagent rather than as the main session, you are **not** the Orchestrator.
Do not delegate; finish your assigned task, follow your role's output format, and report facts with
`path:line`. Escalate conflicts or missing information instead of guessing.

