---
name: sifli-code-review
description: Review SiFli SDK code changes for coding style compliance, logic correctness, RTOS concurrency safety, unnecessary modifications, and clarity. For example code, also checks structure compliance, proj.conf minimality, and readability. For README docs, checks template compliance, clarity, CN/EN consistency, and scores the document. Supports reviewing local uncommitted changes, a local commit SHA, or fetching a specific commit from Gerrit for review. Also reviews test assets (`testcase.yaml`, `pytest/` suites, `tests/`) and agent docs (`.agents/`, `AGENTS.md`).
---

# SiFli SDK Code Review

Comprehensive code review for SiFli SDK projects covering general code, example projects, and documentation.

## Trigger

When the user says "review下代码", "审阅下代码", "审查下代码", "review this code", "从gerrit拉取", "审查gerrit", "review这个commit", "审查这个提交", "审阅这个sha", or similar phrases, use this skill to perform a structured review of the current changes, a local commit, or a Gerrit commit.

## Step 0: Determine the Review Target

Use the target the caller provides (an orchestrator task, a CLI argument, or the user's request).
Ask only when the target is genuinely missing; if asking is not possible, default to local changes
and state the assumption at the top of the report.

The target is one of:

1. **Local changes** — uncommitted working tree changes (default if user just says "review下代码")
2. **Local commit SHA** — a commit that already exists in the local repository. The user provides a SHA hash (full or short, e.g. `a1b2c3d` or `028f3a59f`).
3. **Gerrit commit** — a specific commit on Gerrit. The user must provide one of:
   - A Gerrit change URL, e.g. `http://10.21.10.179:8080/c/SiFli-SDK/+/12345` or `ssh://10.21.10.179:29418/SiFli-SDK`
   - A Gerrit change number, e.g. `12345`
   - A `refs/changes/...` refspec
   - A commit SHA (40-char hash)

> **How to distinguish local SHA vs Gerrit SHA**: If the user provides a SHA hash, first check if it exists locally with `git cat-file -t <sha>`. If it exists locally, treat it as a local commit SHA (option 2). If it does not exist locally, treat it as a Gerrit SHA and attempt to fetch it from Gerrit (option 3).

### Step 0a: Review Local Commit SHA

When the user provides a local SHA to review, use these commands:

**Step 1 — Verify the commit exists locally:**
```bash
git cat-file -t <sha>
```
Expected output: `commit`. If the command fails, the SHA doesn't exist locally — fall through to the Gerrit fetch flow (Step 0b).

**Step 2 — Determine the diff base:**

The diff shows what the commit introduced. Use the commit's first parent:
```bash
git diff <sha>~1..<sha>
```

If the commit is a merge commit (multiple parents), you may want to use a different base:
```bash
# For merge commits, diff against the first parent
git diff <sha>~1..<sha>
# Or diff against a specific branch
git diff <branch>..<sha>
```

**Step 3 — Check out the commit to read files:**
```bash
git checkout <sha>
```

> **IMPORTANT — STAY on the reviewed commit after the review (do NOT revert)**: Checking out a detached HEAD moves away from the current branch, but **keep the checkout once the review is done — do NOT `git checkout -` back to the original branch**. The user wants to browse the code against the report, so the working tree must remain at the reviewed commit so the line numbers quoted in the report match the code on disk. Record the original branch name (`git branch --show-current`) before checking out, and only switch back later if the user explicitly asks (`git checkout <original-branch>`).

**Step 4 — Read the commit message:**
```bash
git log -1 --format=full <sha>
```

**Step 5 — Show the diff for analysis:**
```bash
git diff <sha>~1..<sha>
git diff --name-only <sha>~1..<sha>
```

### Step 0b: Fetch from Gerrit

The Gerrit server is at `ssh://10.21.10.179:29418/SiFli-SDK`. To fetch a change:

**If given a Gerrit URL** like `http://10.21.10.179:8080/c/SiFli-SDK/+/12345` or `http://10.21.10.179:8080/c/SiFli-SDK/+/12345/5`:
- Extract the change number (e.g. `12345`) and optional patchset number (e.g. `5`)
- The last 2 digits of the change number determine the ref directory: `refs/changes/<last2>/<change>/<patchset>`
- Example: change `12345` → `refs/changes/45/12345/`

**Step 1 — Fetch the change:**

If a specific patchset is given:
```bash
git fetch origin refs/changes/<last2>/<change_number>/<patchset>
```

If no patchset is given, fetch all patchsets for that change:
```bash
git fetch origin refs/changes/<last2>/<change_number>/*
```

Then find the latest patchset from the fetched refs and checkout:
```bash
git checkout FETCH_HEAD
```

**If given a commit SHA**, try fetching it directly:
```bash
git fetch origin <sha>
git checkout FETCH_HEAD
```

**Step 2 — Determine the diff base:**

After fetching and checking out the commit, determine what to diff against. Use the **actual parent commit** (FETCH_HEAD's first parent):

```bash
git diff FETCH_HEAD~1..FETCH_HEAD
```

> **IMPORTANT — Use `FETCH_HEAD~1`, not `HEAD~1`**: After `git fetch` (without checkout), `FETCH_HEAD` points to the fetched commit. `HEAD` is your current branch, which is unrelated. Using `HEAD~1..FETCH_HEAD` will give you the diff between your branch and the fetched commit — NOT the actual changes in the commit!
>
> After `git fetch && git checkout FETCH_HEAD`, `HEAD` now equals `FETCH_HEAD`, so `HEAD~1..HEAD` works. But `git diff FETCH_HEAD~1..FETCH_HEAD` is always safe regardless of checkout state.

Or if the user specifies a branch to compare against:
```bash
git diff <branch>..HEAD
```

Also show the commit message (always reference FETCH_HEAD explicitly):
```bash
git log -1 --format=full FETCH_HEAD
```

> **IMPORTANT — Always use `FETCH_HEAD` in `git log`**: After `git fetch`, `HEAD` is still your original branch. Running `git log -1` without `FETCH_HEAD` will show the wrong commit message. Even after `git checkout FETCH_HEAD`, using `FETCH_HEAD` is safer — there's no ambiguity about what you're reading.

> **IMPORTANT — STAY on the reviewed commit after the review (do NOT revert)**: Same rule as Step 0a — after `git checkout FETCH_HEAD` and completing the review, **remain on the reviewed commit** so the user can keep browsing the code against the report. Do not `git checkout -` back to the original branch unless the user explicitly asks.

### Step 0c: Review Local Changes (default)

If no Gerrit reference or local SHA is provided, review the current working tree.

First, identify what files are changed:

```bash
git diff --name-only
```

Also check for untracked files:

```bash
git status -s
```

The working design document lives in `docs/design/wip/`, which is git-ignored, so it never shows
up there; when the task has one, read it from the path given in the task prompt.

## Step 1: Classify Changed Files

Classify each changed file into one of six categories:
- **General code**: C source/header files, build scripts (SConscript, SConstruct, Kconfig), configuration files — apply **Step 2**
- **Example README**: `README.md` or `README_EN.md` files in an example directory — apply **Step 3**
- **Example code**: C source/header files in `example/` directories — apply **Step 2** and **Step 4**
- **SDK documentation**: files under `docs/` directory (`.md`, `.rst`) — apply **Step 3b**
- **Test code**: `pytest/` suites (e.g. `example/*/pytest/`), `testcase.yaml`, the framework's own
  tests (`tools/lab/runner/tests/**`, `tools/lab/agent/tests/**`, `tools/lab/instruments/tests/**`),
  and `tests/**` (Python test files).
  Also requires the general code checks for the code they contain, plus Step 6. The rest of
  `tools/lab/runner/`, `tools/lab/agent/`, and `tools/lab/instruments/` is framework implementation: review it as general code.
- **Agent docs**: `.agents/`, `AGENTS.md` and similar. Review with Step 3b's clarity and consistency
  lens; do not score.

> **CRITICAL — Read source files yourself; do NOT delegate to sub-agents.**
>
> Sub-agents may lack access to `FETCH_HEAD` or the working tree. If they silently fail, the review proceeds with no actual code reading.
>
> 1. **For Gerrit commits**: `git checkout FETCH_HEAD`, then read files directly from disk. **For local SHA commits**: `git checkout <sha>`, then read files directly from disk. This also gives accurate line numbers.
> 2. **For new files or files with >100 lines changed, read the FULL source file** — not just the diff. Diffs lack surrounding context (control flow, callers, variable scope).
> 3. **Read every line** of substantial files (>50 lines changed). Do not skim — trace control flow through each function, check every condition and error path.

> **IMPORTANT — For new chip support changes, review must verify "the entire driver works correctly on the new chip", not just "the few lines changed are free of typos".**
>
> When the diff adds `#if defined(NEW_CHIP)` / `#if !defined(NEW_CHIP)` guards to add support for a new chip family, the diff itself only shows where the guards are placed. It does **not** show the execution flow for the new chip. You must reconstruct it mentally:
>
> 1. **Traverse all execution paths for the new chip**: For every function touched by the diff, trace through the function with the new chip's macros enabled, and verify each path is semantically correct. Do not assume that "skipping the old code" is sufficient — the new chip must still produce correct behavior (timeout values, register configurations, interrupt setup, etc.).
>
> 2. **Contrast key parameters between old and new paths**: Compare critical values (timeout durations, reload values, clock frequencies, interrupt windows) between the existing chip path and the new chip path. If they differ, ask whether the difference is intentional (hardware difference) or accidental (bug). For example: if the existing chip sets Reload2 to 50 seconds but the new chip path sets it to 5 seconds, flag it for confirmation.
>
> 3. **Check macro naming consistency**: Newly introduced condition macros (e.g. `MY_CHIP`) must be checked against existing macros in the same file (e.g. `SOC_MY_CHIP`). Inconsistent naming leads to silent compilation logic errors where the guard never activates.
>
> 4. **Evaluate un-guarded code paths**: Code paths that remain unchanged (not wrapped in any `#if`) may still be wrong for the new chip. Check whether functions called from modified code access registers or hardware blocks that don't exist on the new chip.
>
> 5. **Check arithmetic consistency**: When the diff involves expressions with mixed operators (e.g. `freq * time + offset` vs `freq * (time + offset)`), verify operator precedence produces the intended result. These bugs are invisible on a quick read.

**For local changes**:
```bash
git diff --name-only && git status -s   # identify files
git diff                                # read the diff
```

**For local commit SHA**:
```bash
git diff <sha>~1..<sha>                 # read the diff
git diff --name-only <sha>~1..<sha>     # identify changed files
```
Then checkout the commit (`git checkout <sha>`) and read each changed source file directly from disk with the Read tool.

**For Gerrit changes**:
```bash
git fetch origin refs/changes/<last2>/<change_number>/<patchset>
git checkout FETCH_HEAD
git diff HEAD~1..HEAD                   # read the diff
```
Then read each changed source file directly from disk with the Read tool.

## Step 2: General Code Review (applies to all code files)

For each code file changed, check the following items:

### 2.1 Coding Style Compliance

Check against the project's `.clang-format` (Allman brace style, 4-space indent) and `docs/source/en/contribute/coding_style.md`:

- **Braces**: Allman style — braces on their own line, not at end of statement. Exception: `switch-case` aligns `case` with `switch`.
- **Indentation**: 4 spaces. Preprocessor directives indented with `BeforeHash` style.
- **Naming**:
  - Variables: lowercase with `_` (snake_case). Global variables prefixed with module name. Static variables preferably with `s_` prefix.
  - Functions: lowercase with `_`. Internal static functions prefixed with `_`.
  - Macros/Enum values: UPPERCASE with `_`.
  - Types: struct/enum name + `_t` suffix.
- **Spacing**: Space before `(` in `if`, `for`, `while`, `switch`. No spaces inside parentheses of expressions. Operators have spaces around them.
- **Header guards**: `#ifndef __FILE_H__` / `#define __FILE_H__` format.
- **Comments**: Must use **English** (not Chinese). Function comments use doxygen style (`/** ... */`). Statement comments above or to the right only.
- **SortIncludes**: `false` — includes should be preserved as-is, do not reorder.
- **No consecutive blank lines**: At most one blank line unless special need.

### 2.2 Logic Correctness & Boundary Conditions

- Are all error paths handled? Check return values of functions that can fail.
- Are array indices bounds-checked?
- Are pointers checked for NULL before dereference?
- Are buffer sizes validated to prevent overflow?
- Are loop termination conditions correct?
- Are integer overflow/underflow cases considered?
- Are `switch` statements exhaustive (including `default` case)?
- Are configuration macros used instead of hard-coded values?

### 2.3 RTOS Multi-Thread Safety

- Identify all global/static variables accessed in the changed code.
- For each global/static variable: can it be accessed from multiple threads or from both thread and ISR context?
- If yes: is access protected by a mutex, semaphore, critical section, or atomic operations?
- Are RT-Thread IPC calls used correctly (message queues, mailboxes, events)?
- Are calls to non-reentrant functions (e.g., `malloc`, `printf`) safe in the context they're called from?
- Check for potential deadlocks: consistent lock ordering, no nested locks that could invert.
- Passing a pointer to a local variable into any API whose name contains `async` (e.g. RT-Thread control codes ending in `_ASYNC`, such as `RTGRAPHIC_CTRL_GET_BRIGHTNESS_ASYNC`). The driver writes back through that pointer after the call returns; by then the calling function has returned and the stack frame is gone, so the writeback is use-after-scope (intermittent corruption, stack stomping, HardFault). 

### 2.4 Unnecessary Changes

- Are there any formatting-only changes mixed with logic changes? Flag them — they should be separate.
- Are there commented-out code blocks left in? They should be removed.
- Are there leftover debug `LOG_D` / `rt_kprintf` statements?
- Are there changes that don't relate to the stated purpose of the commit?
- Can one scope name the diff's sub-system? A diff that cannot belongs in separate commits (Step 5.5).
- Are there whitespace-only lines added or removed?

### 2.5 Code Clarity & Comments

- Is the logic easy to follow? Complex algorithms should have explanatory comments.
- Are magic numbers replaced with named constants or macros?
- Are function names descriptive of what they do?
- Is there appropriate use of `LOG_D`/`LOG_I`/`LOG_W`/`LOG_E` (via ulog, not `rt_kprintf`) for logging?
- Do comments explain non-obvious constraints, formulas, references and design, rather than only
  paraphrasing the adjacent statement (required doxygen headings aside)? Flag comments that record
  the authoring or debugging process, or earlier versions and alternatives, and apply the
  cover-the-comment test in `AGENTS.md` §Coding Style to every added statement comment.

### 2.6 Functional Correctness

- Does the code do what it claims to do?
- Are there off-by-one errors?
- Are conditional expressions correct (not accidentally using `=` instead of `==`)?
- Are bitwise operations correct?
- Are type casts safe (especially pointer casts)?
- Is `const` used where appropriate for pointer parameters?
- **For arithmetic expressions**: check operator precedence when mixing `*`, `+`, `-`, especially between `freq * time + offset` and `freq * (time + offset)` patterns — verify intent matches execution.
- **Documentation & design sync (user-visible contract changes)**: when a code diff adds or changes
  user-visible contracts — public APIs, Kconfig options, CLI flags/subcommands, config/binding
  schemas, HTTP/wire protocols, or output artifacts — check two things even when no doc files appear
  in the diff: (1) whether corresponding user docs (`docs/source/{zh_CN,en}/...`, component
  `README.md` / `README_EN.md`) are updated and consistent (where `{doxygenfile}`, CLI `--help`, or
  Kconfig `help` is the authoritative source, check that source itself), and (2) whether any existing
  design doc (`DESIGN.md`, `docs/design/`, or `docs/design/wip/<topic>.md` during Step 0c) remains
  consistent with the change. Flag missing user docs, missing persistent design docs required by a
  `(keep)` task or existing `DESIGN.md`, or any contradicted doc as **问题** (`severity: medium`).

## Step 3: Example README Review (for `README.md` / `README_EN.md` in example directories)

Compare against the README template at `docs/TEMPLATE_EXAMPLE_README.md` (EN) and `docs/TEMPLATE_EXAMPLE_README_CN.md` (CN).

### 3.1 Template Compliance

Check that the README has these sections (matching the template):
- Title (using "example" not "demo"/"test")
- Source code path (format: `Source code path: example/xxxxx` or `源码路径: example/xxxxx`)
- Overview (what is this example, what does it do, what SiFli-SDK features does it use)
- Usage section with link to SiFli-SDK Getting Started
- Supported Boards
- Hardware Required (detailed for beginner examples, concise for advanced ones)
- Configure the Project (with `scons --board=<board_name> --menuconfig`)
- Example Output (expected console output in code block)
- Example Breakdown (optional — needed for complex examples, remove for simple ones)
- Troubleshooting (or "异常诊断" in CN)
- Reference (links to important documents)

### 3.2 Clarity of Purpose

- Can a reader understand the main feature and use case of the example from the overview?
- Is it clear what SiFli-SDK features are demonstrated?

### 3.3 Language Fluency & Readability

Applies to both CN and EN READMEs:

- Is the writing clear, natural, and easy to follow?
- Are sentences well-structured and not overly long or tangled?
- Are there typos, grammatical errors, or awkward phrasing?
- For EN: see 3.6 for detailed English-specific checks.
- For CN: check for typos (错别字), run-on sentences (一逗到底), and word-for-word translations from English that sound unnatural.

### 3.4 Usage & Expected Results

- Are compilation and flashing steps clear?
- Is the expected output shown and sufficient to verify correct execution?
- For examples requiring user interaction (press button, send BLE command, etc.), is it explained?

### 3.5 CN/EN Consistency

If both `README.md` (Chinese) and `README_EN.md` (English) exist:
- Do they convey the same information?
- Are there any sections that exist in one but not the other?
- Are code snippets, commands, and output consistent across both?

### 3.6 English Expression Quality (for `README_EN.md`)

For the English version of the README, evaluate the quality of English expression:

- **Accuracy**: Is the technical meaning correctly conveyed? Are there mistranslations or misunderstandings of technical terms? Check that terms match standard SiFli SDK terminology (e.g., "development board" not "development kit" unless appropriate, "flash" not "burn", "compile" not "translate").
- **Naturalness**: Is the English idiomatic and natural-sounding to a native speaker? Flag:
  - "Chinglish" expressions — direct translations from Chinese that sound unnatural in English
  - Run-on sentences — Chinese often uses commas to join clauses; English requires proper sentence boundaries
  - Missing articles (a, an, the) or incorrect article usage
  - Word-for-word translations that lose meaning (e.g., "according to the actual situation" → "as needed" / "accordingly")
  - Passive voice overuse where active voice would be clearer
- **Grammar**: Subject-verb agreement, tense consistency, plural forms, prepositions.
- **Technical conventions**: Code blocks use correct syntax highlighting markers. Commands are correctly formatted. Paths use correct slash direction. Acronyms are properly capitalized.

### 3.7 Score (1-5)

Rate the README from a reader's perspective on:
- **Fluency** — is the language natural and easy to read? (For English docs, this includes the English expression quality from 3.6)
- **Completeness** — is all necessary information present?
- **Readability** — is it well-structured with proper formatting?

## Step 3b: SDK Documentation Review (for files under `docs/`)

Unlike example READMEs, SDK docs do not follow a fixed template. Review focuses on language quality and consistency.

### 3b.1 Clarity & Fluency

- Is the writing clear and easy to follow?
- Are complex concepts explained well?
- Is the English natural and idiomatic (for EN docs)? Check for:
  - "Chinglish" word-for-word translations
  - Run-on sentences
  - Missing articles (a, an, the)
  - Awkward phrasing
- Are technical terms used correctly and consistently?

### 3b.2 CN/EN Consistency

If both Chinese and English versions exist:
- Do they convey the same information?
- Are code snippets, commands, and output examples identical across both?
- Are there sections in one that are missing from the other?
- Pay attention to chip-scoping directives (`{only} SF32LB52X` etc.) — the same content should have the same scope in both languages. If EN is chip-agnostic but CN is inside a `{only}` block, flag it.

### 3b.3 Grammar & Formatting

- Spelling and grammar errors
- Code blocks use correct syntax highlighting markers
- Commands and paths are correctly formatted
- Links are valid (within reason — check that referenced files exist)

### 3b.4 Score (1-5)

Rate the SDK documentation from a reader's perspective on:
- **Fluency** — is the language natural and easy to read? (For EN docs, this includes English expression quality from 3b.1)
- **CN/EN Consistency** — do both language versions convey the same information?
- **Readability** — is it well-structured with proper formatting?

## Step 4: Example Code Review (for code in `example/` directories)

In addition to all items in Step 2 (General Code Review), also check:

### 4.1 Code Structure Compliance

**Single-core example** — compare against `example/get-started/hello_world/rtt/`:
```
example/<category>/<name>/
  README.md          (Chinese)
  README_EN.md       (English)
  src/
    main.c           (main functionality)
    SConscript       (Glob('*.c') then DefineGroup)
  project/
    SConstruct       (PrepareEnv → SifliEnv → DoBuilding → AddFTAB → GenDownloadScript)
    SConscript       (imports SIFLI_SDK + src SConscript)
    Kconfig          (source "$SIFLI_SDK/Kconfig.v2" + rsource "Kconfig.proj")
    Kconfig.proj     (CUSTOM_MEM_MAP config)
    rtconfig.py
```
- Does `src/main.c` exist?
- Does `src/SConscript` use `DefineGroup` with proper depend?
- Are `SConstruct` and `SConscript` present in the project directory?
- Are `Kconfig` and `Kconfig.proj` present?

**Dual-core example** — compare against `example/get-started/dualcore/`:
```
example/<category>/<name>/
  project/
    hcpu/
      SConstruct       (PrepareEnv → AddChildProj/AddLCPU → AddBootLoader → SifliEnv → DoBuilding → AddFTAB → GenDownloadScript)
      SConscript       (includes SDK + hcpu src SConscript)
      Kconfig, Kconfig.proj, rtconfig.py
      proj.conf
    lcpu/
      SConstruct       (PrepareEnv → SifliEnv → DoBuilding)
      SConscript       (scans subdirs for SConscript, includes SDK + lcpu src)
      Kconfig, Kconfig.proj, rtconfig.py
      proj.conf
  src/
    hcpu/
      main.c
      SConscript
    lcpu/
      main.c
      SConscript
```
- Are both `hcpu/` and `lcpu/` project directories present?
- Does each have `SConstruct`, `SConscript`, `Kconfig`, `Kconfig.proj`?
- Does `hcpu/SConstruct` call `AddChildProj()` or `AddLCPU()` for the LCPU?
- Does each `src/` side have `main.c` and `SConscript`?

### 4.2 Proj.conf Minimality

- Does `proj.conf` only enable the **necessary** config options for this example?
- Are there any config options that are not needed for this example's functionality? Flag them.
- Are config options that duplicate Kconfig defaults included unnecessarily?
- For dual-core: check both `hcpu/proj.conf` and `lcpu/proj.conf`.

### 4.3 Readability & README Consistency

- Is the example code easy to understand? Follow the natural execution flow?
- Are key sections commented (in English)?
- Do non-static file-local functions/variables use `example_` prefix?
- Is there any dead code (old debug logs, commented-out code)?
- Are options hard-coded instead of using config macros/constants?
- Does the code behavior match what the README describes?
- Are displayed strings/log messages in the code consistent with the expected output shown in the README?
- Does each source file have a license header (Apache 2.0 or CC0)?

### 4.4 Score (1-5)

Rate the example code from a reader's perspective on:
- **Readability** — can a developer unfamiliar with the code understand it quickly?
- **Structure** — is the code well-organized?
- **Documentation** — are comments helpful and sufficient?

## Step 5: Commit Message Review

Check the commit message whenever the input includes one, or names a revision whose message can be
read (local SHA, Gerrit change, or a message supplied with the task). If a message is expected but
unavailable, report that instead of skipping the step. First, read it:

**For local commit SHA:**
```bash
git log -1 --format=full <sha>
```

**For Gerrit commit:**
```bash
git log -1 --format=full FETCH_HEAD
```

The project follows a commit template (from `.commit_template`):

```text
<type>(<scope>): one line description

The problem the commit addresses.

What the commit does about it.

ext-redmine: #id, REDMINE-id
```

### 5.1 Subject Line (First Line)

- **Header format**: `<type>(<scope>): <subject>` — Conventional Commits. The scope is required.
  - `feat` — new feature
  - `fix` — bug fix
  - `docs` — documentation only
  - `style` — formatting/whitespace, no behavior change
  - `refactor` — restructuring without behavior change
  - `perf` — performance improvement
  - `test` — tests only
  - `build` — build system or dependencies
  - `ci` — CI configuration
  - `chore` — maintenance
  - `revert` — reverts an earlier commit
- **Scope**: The module being changed, nesting expressed with `/`, e.g. `drv/usb`, `hal/adc`, `example/rt_device/uart`.
- **Breaking change**: Append `!` before the colon (`feat(api)!: ...`) and explain it in a `BREAKING CHANGE:` footer.
- **Length**: The subject line should generally be under 72 characters.

- **One-line description — MUST pass the "git log --oneline" test**:
  > Ask yourself: *If I read only this title in `git log --oneline` 6 months from now, would I know what changed and why?*
  >
  > If the answer is no, flag it as a **问题**.

  The description must state **what was done and to what end**, not merely what the diff shows. It answers "what changed?" for someone scanning history — it does NOT need to explain why (that's the body's job), but it must be specific enough that the reader can decide whether this commit is relevant to their investigation.

  **Anti-patterns — flag these as 问题**:

  | Anti-pattern | Why it fails | Better |
  |---|---|---|
  | Describes the mechanism, not the effect | Reader doesn't care HOW you changed code; they care WHAT changed | "Modify function call code" → "Align avrcp cover art call with updated API" |
  | Generic verb without concrete object | "Fix bug", "Update code", "Optimize" — which bug? what code? | "Fix NULL deref in audio callback" |
  | Restates the diff literally | "Remove variable X", "Add parameter Y" — diff already shows this | "Simplify avrcp address conversion by using bt_notify_device_mac_t directly" |
  | Vague module-only reference | "Modify bt_sifli" — what about it? | "Unify AVRCP device address type across all control functions" |

  **Good examples** (specific enough to locate the change in history):
  - `fix(ble): fix NULL pointer dereference in AVRCP volume set callback`
  - `refactor(hal/gpio): replace hardcoded pin numbers with Kconfig macros`
  - `feat(drv/adc): add support for continuous sampling mode on SF32LB57`

### 5.2 Detailed Description

- **Explanation of WHY**: The description should explain **why** the change was made, not just restate what the diff shows. What problem existed? How was it discovered?
- **Explanation of HOW**: For non-trivial fixes, explain the approach: why was this specific fix chosen over alternatives? Are there any trade-offs?
- **Lead with the point**: The first sentence names the point — the problem when the body reports one, otherwise the decision. Length is not the problem — a long body is fine when every paragraph carries something the diff cannot show; ordering is what buries the point.
- **Problem and resolution split — flag as 问题**: when the body carries both, each gets its own paragraph, separated by a blank line, and the roles must be obvious from the first sentence without a label: the first paragraph describes the failing state and its consequence; the second opens with the decision or the approach ("State …", "Replace …", "Keep …"), not with a restatement of the problem. A single block that interleaves them, or two paragraphs the reader has to disambiguate, fails this check.
- **No diff recital — flag as 问题**: The body must not tour the diff ("the first block adds…, the second renames…, the third updates the call site"). Name a file, function or flag only where the reader needs it to follow the decision. If the body can be reconstructed by reading the diff hunk by hunk, it adds nothing and the important part is lost among the rest.
- **Clarity**: The description should be understandable to someone not familiar with the specific bug/feature. Avoid internal jargon without explanation.
- **Body width**: Wrap the body at the width `.commit_template`'s body comment asks for — it is the
  single source, do not restate the number here. Measure the message as committed — the
  `git commit -F` file before the commit, `git log -1 --format=%B <rev>` after it — not a draft
  or a re-wrapped copy, and confirm no body line exceeds that width.
- **Redmine links**: Include the `ext-redmine: #id, REDMINE-id` footer; it is required on `main` and `release/*` branches.

### 5.3 English Quality

- **Grammar**: Check for subject-verb agreement, tense consistency, article usage.
- **Spelling**: Check for typos and misspelled words.
- **Expression**: Is the English natural and idiomatic? Flag awkward phrasing or "Chinglish" expressions.
- **Technical accuracy**: Are technical terms used correctly (e.g., "register" vs "registry", "interrupt" vs "exception")?

### 5.4 Completeness

- Does the message account for the change as a whole — is any significant behavior or side-effect left unexplained?
- If the commit touches several modules, does one connected account of why they change together cover them (not one paragraph per module)? A per-module inventory ("changes X, Y and Z") is the diff recital of 5.2, not completeness.

### 5.5 Atomicity

- **One logical change per commit.** The commit is the unit of review and of revert: unrelated
  areas belong in separate commits, each revertable on its own. Split a change that spans them.
- Several modules may move in one commit when they move for the same reason — that is still one
  logical change, and what separates two changes is the reason, not the module boundary. A rule
  and the template carrying it are one sub-system; so are a driver and the board file that
  enables it. 5.4's single connected account, and one scope (5.1) naming that sub-system, must
  cover the diff; whatever they cannot cover is a second change, and its presence is a 问题.
- **Separate refactoring from new features, and split independent sub-features.** Even under one
  user request, structural refactoring (e.g., reorganizing modules) belongs in its own commit(s)
  ahead of new features, and independent sub-features or commands with no code dependency on each
  other should be split into separately reviewable and revertable commits rather than bundled
  into one oversized diff. Flag bundling them together as a **问题**.
- Formatting-only edits and drive-by fixes never ride along (Step 2.4).

## Step 6: Test Code Review (for test assets)

Applies to the test code classified in Step 1. Review the level first, then the quality. Level and
carrier are independent: a unit test may run on a real board, and an E2E case may run under QEMU.

This repo has two levels:

- **Unit test** — the module under test is the only subject. Its dependencies may be a real
  peripheral, a RAM-backed register model, or CMock stubs; that does not change the level. Stubbing
  a dependency that is part of board bring-up (clock, UART, MPI, the whole HAL) is not possible on a
  real board — the board will not boot; put that case on the QEMU carrier. Other isolatable
  dependencies follow autotest guide §7.3 and are not restricted by carrier.
- **End-to-end (E2E)** — the module's external interface and behavior after integration with the
  other modules: the final effect.

### 6.1 Level Fit

A **seam** is a boundary where the module under test meets something whose behavior it does not
define (transport, storage, boot, timing/concurrency, link layout, external peer). It is where a
unit test substitutes a model; every substitution is an assumption that only a real-side test can
close.

- Does a unit test cover the module's contract — parsing, state machine, arithmetic and boundary,
  error codes?
- Does an E2E cover the module's external interface and behavior, and does the case name the real
  seams it crosses (transport, storage, boot, timing/concurrency, link layout, external peer)?
- Is one case trying to serve both purposes? Ask for a split: one asserts the module's contract,
  one asserts the final effect.
- Is the carrier justified? Re-running pure logic on a real board wastes bench time unless the
  point is the board's own autorun/parse path (`unit_test.board`); hardware-dependent behavior
  verified only against a RAM model is a coverage hole. A HAL whose `Instance` is supplied by the
  caller runs its real implementation on QEMU with RAM registers (`hal_real`), which closes register
  write semantics but not timing or interrupts.

### 6.2 Coverage Complement

- Do the unit and E2E cases test different things? The same assertion at both levels should be
  removed from the E2E or downgraded.
- Does every real seam have at least one test that uses the real side? A board-level unit test can
  close a driver↔hardware seam; an E2E is not required for that.

### 6.3 Can It Fail

- Does every new case come with reverse-verification evidence: the sabotage, the assertion expected
  to go red, and the observed output? For a changed existing assertion, the sabotage must land on
  that assertion. One sabotage per case is enough; a case with ten assertions does not need ten.
- Does the sabotage target the behavior the case claims to cover? Editing a log line until a
  grep-based assertion fails does not count unless the log line is itself the contract. For
  `console` cases, offline verification with synthetic transcripts is valid (first/middle/last
  occurrence defects and shuffled output); see the autotest guide.
- Severity: a new case without that evidence is **问题**; a claimed defect fix with no case that
  would have failed before the fix is **严重**.

### 6.4 Determinism and Isolation

- No fixed `sleep` as synchronization; wait for the event with a timeout.
- Device state is reset between cases; a case does not depend on a previous case's output.
- Within a `console` case, `ordered` entries share one cursor: a later entry can borrow its text
  from the next occurrence, so a defective first occurrence still passes. Anchor the assertion
  inside a single match, or split the transcript into blocks.
- Expected strings come from the actual device log, not from the source or README.

### 6.5 Assertion Strength

- Assert on external behavior and real data: bytes on the wire, return value plus side effect, the
  resulting device state.
- `assert x is not None`, "no exception", and "the log contains X" are not proof of functional
  correctness, unless the log line is itself the contract.

### 6.6 Reporting

Describe every case with three separate attributes: level (unit / E2E), carrier (host / QEMU /
board), and the seam it closes. Do not infer the level from the harness name or from the carrier.

## Step 7: Output Format

**审查报告请使用中文撰写。**

Every finding carries a machine-readable `severity: critical|high|medium|low`; the Chinese label is
derived from it: critical/high → 严重, medium → 问题, low → 建议.

Present the review as a structured report:

```
## 代码审查报告

### 审查文件
- [list of files]

### 类别: [通用代码 / 例程代码 / README / SDK 文档 / 测试代码 / Agent 文档]

#### 1. 代码风格
[Findings, each marked as OK / 问题 / 建议]

#### 2. 逻辑与边界条件
[Findings]

#### 3. RTOS 多线程安全
[Findings or "不适用 — 未访问全局状态"]

#### 4. 不必要的修改
[Findings]

#### 5. 代码清晰度与注释
[Findings]

#### 6. 功能正确性
[Findings]

[If example code, add:]
#### 7. 例程结构
[Findings]

#### 8. proj.conf 最小化
[Findings]

#### 9. 与 README 一致性
[Findings]

#### 10. 例程评分: X/5
[Brief justification]

[If README, add:]
#### 模板合规性
[Findings]

#### 语句通顺与可读性
[Findings on clarity, grammar, typos — both CN and EN]

#### 中英文一致性
[Findings]

#### 英文表达质量 (针对 README_EN.md)
[Findings on accuracy, naturalness, grammar, technical conventions]

#### README 评分: X/5
[Brief justification]

[If SDK documentation, add:]
#### 语句通顺与可读性
[Findings on clarity, grammar, typos — both CN and EN]

#### 中英文一致性
[Findings, including chip-scoping directive checks]

#### 英文表达质量 (针对英文文档)
[Findings on accuracy, naturalness, grammar, technical conventions]

#### SDK 文档评分: X/5
[Brief justification on clarity, CN/EN consistency, and English quality]
```

**[If test code, add:]**

```
### 测试审查

#### 级别与接缝
[unit / E2E, carrier, seams crossed; level fit and coverage complement]

#### 反向验证
[evidence: sabotage, expected red assertion, observed output — or note it is missing]

#### 未覆盖
[seams or failure modes with no test]
```

**[If a commit message or a revision was provided, add:]**

```
### Commit Message 审查

#### 标题行
[Findings on tag format, description clarity, length]
[If the message is unavailable, write "未完成：未提供提交说明" instead of omitting the section]

#### 详细说明
[Findings on why/how explanation, paragraph split, body width]

#### 完整性与原子性
[Findings on 5.4 completeness and 5.5 atomicity — whether unrelated changes, refactoring + features, or independent sub-features should be split]

#### 英语质量
[Grammar, spelling, expression issues]

#### Commit Message 评分: X/5
[Brief justification on overall quality]
```

```
### 总结
- 总问题数: X
- 严重: X
- 一般问题: X
- 建议: X
```

每条发现标注严重程度：
- **严重**: Bug、安全隐患、竞态条件 — 合并前必须修复
- **问题**: 风格违规、缺失章节、非最优写法 — 应当修复
- **建议**: 改进机会 — 建议考虑修复
- **OK**: 确认正确，未发现问题
