# Automated Test Framework User Guide

> For the design background, the layering model and the decision record, see
> `tools/lab/runner/DESIGN.md` in the repository (not published with the documentation site).
> This document only covers **how to use** the framework.

> **There are now examples you can actually run**: `example/test/unit_test/` (on-board Unity
> unit tests) and `example/get-started/hello_world/` (the console and pytest harnesses).
>
> The QEMU carrier from section 4 (`customer/boards/qemu_*`,
> `rtos/rtthread/bsp/sifli/drivers_qemu/`, `tools/qemu/`, `example/qemu/`) is in the tree, and
> the on-board unit tests run on it.
> **Which projects are not in the tree yet, and which cases are red right now, is recorded only in
> section 11** — not repeated here, so the two places cannot drift apart.
> For the design boundary, see the table at the top of `tools/lab/runner/DESIGN.md`.

---

## 1. The Two Halves

```
+-- SDK side (tools/lab/runner/, not bound to hardware) -------------------+
| testcase.yaml -> discovery -> matching -> build -> run -> logs + report  |
| (instance, platform) pairs -> the Lab Agent                              |
+--------------------------------------------------------------------------+
                                   | local HTTP
                                   v
                  +--------------------------------+
                  | Lab Agent (machine side)       |  holds the binding and the boards: serial / probe / relay
                  | tools/lab/agent/               |  hands out one testbed at a time
                  +--------------------------------+
                                   |
                              real board
```

**The division of labour is one sentence**: a test case declares only its **needs** (which fixtures, which peripherals it requires) and never contains a port number, a probe serial number or a mux channel. The physical reality all lives in the binding file on the Lab Agent side.

---

## 2. Quick Start (No Hardware Needed)

> **You can type this section out as it stands.** The tree contains three example test case projects
> you can list and plan: `example/get-started/hello_world/` (console and pytest),
> `example/test/unit_test/` (on-board Unity unit tests) and `example/qemu/`.

```bash
. .\export.ps1                    # Windows; on Linux/macOS use source ./export.sh
```

```bash
# See which test cases there are
sdk.py test list -T example
sdk.py test list -T example --json          # for CI to generate a matrix
sdk.py test info                            # which harnesses / backends this build supports

# Dry run: work out the plan only, no build, no flashing
sdk.py test plan -T example/get-started/hello_world \
    -p sf32lb52-lcd_a128r16
```

Run the framework's own tests (no hardware needed, and no Lab Agent either):

```bash
python -m unittest discover -s tools/lab/runner/tests -p "test_*.py"
python -m unittest discover -s tools/lab/agent/tests -p "test_*.py"
python -m unittest discover -s tools/lab/instruments/tests -p "test_*.py"
# You can also collect them with pytest; the two are compatible
python -m pytest tools/lab/runner/tests -v
```

---

### 2.1 After a Run: Where the Logs and Reports Are

`test run` **produces artifacts by default** (aligned with twister), with no extra flags. When it finishes, the terminal prints:

```
[outdir] E:\...\test-out\2026-10-03T17-09-22     ← printed before the run starts; you can tail device.log from it
[plan]  3 test(s) to run:                        ← lists what is about to run, for watching progress
        1/3  rtt/hello_world.console    (sf32lb52-lcd_a128r16, console)
        2/3  rtt/pytest/hello_world.pytest  (sf32lb52-lcd_a128r16, pytest)
        3/3  no-os/hello_world.noos     (sf32lb52-lcd_a128r16, console)

------- [1/3] rtt/hello_world.console  (sf32lb52-lcd_a128r16, console) -------
[build] rtt/hello_world.console for sf32lb52-lcd_a128r16
[run]   rtt/hello_world.console via board
[PASS ] rtt/hello_world.console on sf32lb52-lcd_a128r16_01  (25.5s)

------- [2/3] rtt/pytest/hello_world.pytest  (sf32lb52-lcd_a128r16, pytest) -------
...
[log]    E:\...\test-out\2026-10-03T17-09-22\runner.log
[report] E:\...\test-out\2026-10-03T17-09-22\sifli.json
[report] E:\...\test-out\2026-10-03T17-09-22\sifli.xml

================= rtt  (2 test(s): 2 passed) =================                 ← the tail groups by testcase
[PASS ] rtt/hello_world.console on sf32lb52-lcd_a128r16_01  (25.5s)
[PASS ] rtt/pytest/hello_world.pytest on sf32lb52-lcd_a128r16_01  (21.9s)

================ no-os  (1 test(s): 1 passed) ================
[PASS ] no-os/hello_world.noos on sf32lb52-lcd_a128r16_01  (22.3s)

3 test(s): 3 passed, 0 failed, 0 errored, 0 skipped  in 69.8s
artifacts: E:\...\test-out\2026-10-03T17-09-22
```

**Listing the cases before the run starts, a separator line between cases, and a verdict the moment a case finishes** — all three are there for the sake of "watching progress":
in a long run the only question anyone asks is "how many are left", and the summary at the end cannot answer it.
The summary at the end is in turn **grouped by `testcase.yaml`** (one directory, one file, and usually one firmware),
one summary line per group, with the details of a failure indented directly beneath its line — no hunting back and forth.

**Each run gets its own timestamped directory**, so the previous run's logs are not overwritten — the log of a passing test case is exactly the baseline you want when chasing a flaky one.
The timestamp is local time in the `2026-10-03T17-09-22` format, and **sorting lexicographically sorts by time**, so the newest comes last in an `ls`.
Two runs started within the same second automatically get `-2`, `-3` suffixes instead of being merged into one tree.

```
test-out/                        ← --outdir, defaults to the directory you ran sdk.py from (gitignored)
  2026-10-03T17-09-22/
    runner.log                   run level: what this run did, and what it ran against
    sifli.json                   the main document
    sifli.xml                    JUnit, derived from the JSON
    sf32lb52-lcd_a128r16/
      ble_central_and_peripheral.peer/
        build.log                the compiler verbatim (absent with --no-build)
        device.log               the device verbatim, including the boot banner
        bt_peer-ble.log          the instrument the test drove (only when it opened one)
        runner.log               this instance's record
    qemu_sf32lb52x/
      hal_mock.spi_flash_status/
        build.log                the compiler verbatim (absent with --no-build)
        device.log               the device verbatim, including the boot banner
        runner.log               this instance's record
  2026-10-03T16-40-05/           ← the previous run, still there
    ...
```

**Reports and logs are two independent paths**: a report can be pinned to a fixed directory with `--report-dir` (CI needs a fixed path to collect the junit),
while logs still get a directory per run. When you do not specify it, the report lands in this run's timestamped directory too.

**Compiler output does not scroll through the console; it lands in `build.log`.** One `scons` run is hundreds of lines and the vast majority of it is noise,
and the moment you actually want to look at it (a build failure) is exactly when it has already scrolled past. So by default only one line is printed,
`[build] <id> for <board>`, and the full text goes into the file.

What each of these files is for, and when to look at which:

| File | The question it answers |
|---|---|
| `build.log` | **What the compiler said**. The only place with an answer when a build fails — exit code 2 does not tell you whether a header is missing or a type is wrong |
| `device.log` | **What the device actually said**. Verbatim, byte for byte, no header and no separator lines, so you can `diff` it, `grep` it, or paste it into a ticket as-is |
| `<fixture>.log` | **What an instrument said** (`bt_peer-ble.log`). The other radio's own words, in the same directory; absent when the case declared no instrument |
| instance `runner.log` | **How the harness reached its verdict**: the verdict, the per-case table, the harness's own words, plus how much serial output was retained and whether any of it was trimmed |
| run-level `runner.log` | **What this run did**: how many were discovered and how many ran, which were filtered out and why, the time and the environment |

The one-sentence rule for troubleshooting: when a harness reports "I saw nothing", **only `device.log` can tell "the device produced no output" apart from "the device produced output but the harness did not read it"**.

On failure the terminal gives you the list directly, with no digging through files:

```
[FAIL ] hal_mock.spi_flash_status  (4.0s)  at run
        1 of 3 Unity test(s) failed: status_returned_as_reported
        FAIL  status_returned_as_reported (spi_flash:170): Expected 3 Was -559038737
        logs: <the directory above>
```

`at run` is the **failure stage**: `plan` / `build` / `open` / `run` / `close`. `at build` means this run never got as far as running,
and the problem is in the compilation rather than in the test case — that is the distinction most worth spotting at a glance in the pile of `ERROR`s. Adding `-i` replaces the `logs:` line with the full serial output.

**Retention policy**: nothing is ever deleted — the logs of passing test cases stay, and so do those of the previous run (twister deletes both).
To clean up, delete by directory: the timestamped directories under `test-out/` are independent of one another, so deleting one leaves the others alone.

---

## 3. Running on Real Hardware

Two terminals.

**Terminal A** — start the Lab Agent on the machine with the board plugged in:

```bash
cp tools/lab/agent/examples/lab.local.yaml lab.yaml   # edit it following the comments
python tools/lab/agent/cli.py -c lab.yaml --check     # validate the config first
python tools/lab/agent/cli.py -c lab.yaml --list      # see which testbeds were recognised
python tools/lab/agent/cli.py -c lab.yaml             # start the service
```

**Terminal B** — run the test cases. **The only two things you state are which platform to run on, and where
the agent is**:

```bash
sdk.py test plan -T example -p sf32lb52-lcd_a128r16     # look at the plan first (no hardware touched)
sdk.py test run  -T example -p sf32lb52-lcd_a128r16     # the agent allocates a free board
```

`--agent-url` already defaults to `http://127.0.0.1:8760`, so it can be omitted while the agent is on the
same machine as you.

Exit codes: `0` everything passed, `1` some test case failed, `2` the request itself is not usable.

**The SDK holds no inventory of the lab.** A run is (instance, platform, backend, build dir) and nothing
finer: which *board* of that platform will host it is not decided here and cannot be, because the agent
allocates from its own configuration at the moment hardware is requested. So naming a platform is the
whole of what you say — the hardware map never enters this side at all (it belongs to the hardware team,
see section 8).

**`-p` overrides a case's own `integration_platforms`** — the flag wins. The whole tree is
pulled onto the platform you name, including cases pinned to a different one. That is exactly
what "run everything on this board" wants, but it does bypass the cases' own declarations, so
do not be surprised when a cross-platform case turns up.

**To run on several platforms**: the command line takes only one `-p` today. Running the whole
tree on two platforms means naming them in the cases' `integration_platforms:`, or running twice.

Common flags:

| Flag | What it does |
|---|---|
| `-T/--testsuite-root` | The directory to search recursively for `testcase.yaml` (default: the SDK's `example/`) |
| `-t/--testcase` | Run only the given id (repeatable). Both the full id and just the tests key are supported |
| `--tag` | Select by tag (union) |
| `-p/--platform` | Name a board to build for; needed unless every test case names its own `integration_platforms` |
| `--no-build` | Skip the build and use what is already in `build_<board>/` |
| `-j/--jobs` | Number of parallel build jobs |
| `--timeout` | Override the timeout of every test case |
| `--outdir` | Artifact root, default `test-out/`. **Each run creates a timestamped directory under it**, holding this run's run-level `runner.log`, the per-instance `device.log`/`runner.log`, and the reports |
| `-i/--inline-logs` | On failure, print the serial log **into the terminal** instead of only giving the path |
| `--report-dir` | Where the reports land; defaults to `--outdir` |
| `--report-name` | The report filename stem, default `sifli` (producing `<name>.json` and `<name>.xml`) |
| `--report-suffix` | Appended to the report filename to tell builds apart in CI (→ `sifli_ci123.xml`) |
| `--report` | **Compatibility alias**: pins the JUnit directory and filename (the extension is stripped, and the JSON lands under the same stem). Reports are produced by default now, so you normally do not need it |
| `--fail-fast` | Stop at the first failure (by default the run continues; nightly needs the full picture more) |
| `--no-confirm` | Never stop to ask mid-run. It only affects boards with `reset.method: manual` (see section 8). Giving it means **nobody answers** "has the board booted", so the harnesses that write before they read are refused, that is, **`unity` without `autorun`**; `console`, `pytest` and unity with autorun are all unaffected |

### 3.1 How the build reaches the board

**It is sent as one package, so the two machines need not share a filesystem.** The build happens
here; the SDK side packs the **two manifests** in `build_<board>/` (`download.jlink`,
`sftool_param.json`) together with the images they name into one tar and POSTs it to the agent. The
agent unpacks it into a directory of its own and **flashes from there**. The rest of
`build_<board>/` -- tens of thousands of object files -- is not sent; for this board the whole
package comes to 420 KB.

So the agent can run on **another machine**: it never needs to see your build directory. Uploading
the same build twice is fine -- the agent names a package after its contents, so it unpacks one
copy. A testbed's packages go away when it is released.

The package carries its `platform`, and **the agent checks it**: only the side that built the image
knows which board it was for, and without the check an A-board image programmed into a B board
succeeds all the way to a result nobody can explain. It also carries the **device name the probe
needs** (`SF32LB52X_NAND` and the like) -- that is not in `download.jlink`, and without it a remote
agent can only read the board file in its own checkout, which may be a different revision.

### 3.2 When the agent is not the same code as your SDK

The agent is a **long-running process**, quite possibly started days ago from another checkout,
while your SDK keeps changing. Two layers:

- **The protocol version**: a mismatch is **refused outright**, and the message names both sides.
  It only moves when the interface genuinely stops being compatible -- "a field I send that you
  cannot read" -- which is not something a version number can guess at.
- **The two revisions**: **recorded, never checked**. A dirty worktree is a normal working state,
  and making it a gate would refuse to run exactly when somebody is mid-change. `sifli.xml` carries
  `sdk_revision`, `agent_revision` and `sdk_protocol` in its `<properties>`, which is where "which
  two revisions produced this result" is answered afterwards. Differing revisions are not an error
  by themselves, but they are the only clue to the most common real accident here: a long-running
  agent still holding old code.

---

## 4. Running Without Hardware: the QEMU Carrier

> **Everything this section needs is in the tree now**: the framework side's `backends/qemu.py`,
> the boards (`customer/boards/qemu_*`), the BSP (`rtos/rtthread/bsp/sifli/drivers_qemu/`) and the
> examples (`example/qemu/`), so the commands below run as written.

A real board is not the only carrier. `qemu_sf32lb52x` is an ordinary board name in the SDK,
so **the same test cases, with the same harnesses, can run with no hardware at all** — no Lab Agent,
no binding file, no wiring.

```bash
sdk.py test run -T example/qemu                      # console harness
sdk.py test run -T example/test/unit_test --no-build -t unit_test.qemu
```

The second one runs **the on-board Unity unit tests** (the three suites in the same image), just on a different carrier.
The test case declares where it runs:

```yaml
  - id: unit_test.qemu
    harness: unity
    timeout: 120
    integration_platforms: [qemu_sf32lb52x]   # with this, no binding is needed
    harness_config:
      autorun: true
```

You need QEMU installed locally; when it is not on PATH, point `SIFLI_QEMU_ROOT` at the **QEMU
install root** (for example `E:\Tools\qemu-sifli-windows-x86_64-fixed`; `<root>/bin/qemu-system-arm(.exe)`
is resolved under it, and a `bin` directory or the executable itself are also accepted).

### 4.1 QEMU Boards with a Chip Identity

All five QEMU boards **select a chip** — there is no chipless carrier. To touch anything
chip-related (`bf0_hal.h`, register maps, any code under `#ifdef SOC_SF32LB5xx`), pick the board
whose series matches:

| Board name | Chip identity |
|---|---|
| `qemu_sf32lb52x` | SF32LB52X |
| `qemu_sf32lb55x` | SF32LB55X |
| `qemu_sf32lb56x` | SF32LB56X |
| `qemu_sf32lb57x` | SF32LB57X |
| `qemu_sf32lb58x` | SF32LB58X |

The same QEMU machine (mps2-an505), the same `link.lds`, **only the chip identity differs** — and
that identity has to be in the board name, since `--board=<name>` resolves to
`customer/boards/<name>/hcpu` and a testcase names its platform by board name.

> There used to be a sixth carrier, `qemu_cortex_m33`, that selected no chip and served as a fake
> SoC. It is **gone**: the cases that need `bf0_hal.h` (CMock stubs, the HAL tests, `unit_test`)
> could not compile against it at all, and the rest run just as well on a board that names a chip.

> The `hal_mock` commands below refer to a project that is not in this tree yet (see 7.1); they
> illustrate the shape, not a runnable pair.

```bash
scons --board=qemu_sf32lb52x -j8            # build directly
sdk.py test run -T example/test/hal_mock               # the test cases declare their own platform
sdk.py test run -T example/test/hal_mock --no-build -p qemu_sf32lb55x   # run on another series
```

**What it does for you**: the board's `Kconfig.board` has `select SOC_SF32LB5<nnn>X`,
and the carrier side (`rtos/rtthread/bsp/sifli/drivers_qemu/SConscript`) uses that to add the chip's
include paths and the three macros `SF32LB<nnn>X` / `SOC_BF0_HCPU` / `USE_HAL_DRIVER`,
**and to guarantee the include order** — `bf0_hal.h` does `#include "register.h"` by name,
and the chip's copy has to win over the carrier's own `drivers_qemu/register.h`.

**So do not write any of this in a test project.** Injecting `-DSF32LB52X` yourself has two traps:
a compiler macro is **not the same as** a Kconfig symbol (the `#ifndef SOC_SF32LB55X` in `drv_spi_flash.c`
will not be satisfied), and you do not control the include order — what comes out is "missing register map" or
"unknown type name", which looks nothing like the root cause. `example/test/cmock_unit/` and
`example/test/hal_mock/` both follow this rule (neither is in this tree yet), so copy the shape
when they land.

**Note**: these boards only exist in the KCONFIG_V2 flow that `--board=` goes through; the old
`sdk.py menuconfig` without `--board=` cannot see them (in v1 the chip is a choice, mutually exclusive with `SOC_QEMU`).

**Why QEMU matters**: like the `pc` simulator, `SOC_QEMU` makes `drivers/SConscript`
**skip the whole `drivers/` tree**. That is, the image contains no HAL implementation at all,
and a CMock-generated mock is the **only definition** of the symbol it replaces —
which is exactly the precondition requirement 3 (stubbing) needs. See `middleware/test_fwk/mocks/README.md` for details.
(Skipping is the default: a project that declares `QEMU_HAL_DRIVER_ENABLED` takes the tree back out of
it — all of `drivers/` but `cmsis/`, see 7.2 — that is the route the real-HAL cases take.)

**A few traps (all of them silent failures)**:

- **Writes of a command must be rate-limited character by character** (the backend defaults to 20 ms/character). Writing a whole line at once drops characters,
  and what you see is a command that echoes back fine but never executes — because what got dropped is exactly the trailing carriage return and line feed.
- **Line endings must be CRLF**. Sending only `\r` gets dropped.
- A session is not handed over as soon as QEMU starts; it waits **until the device has finished booting and gone quiet** before handing over,
  otherwise the command is sent at a moment when the UART is not yet enabled, the whole line is dropped,
  and what you see is "no Unity summary line found" after waiting out the full timeout.
- The console **does not go through interrupts**; it is polled (measured: enabling the UART receive interrupt and unmasking
  every NVIC line produces no device interrupt at all). So do not expect it to reflect real interrupt behaviour.
- The `qemu_run.*` and `qemu_smoke_test.py` under `tools/qemu/` match the backend: the same
  `-display none -monitor none -serial stdio`, with `SIFLI_QEMU_ROOT` naming the QEMU install root
  (the scripts resolve `bin/qemu-system-arm(.exe)` under it) when QEMU is not on PATH.
  Use them to run an image outside `sdk.py test`.

### 4.2 Full-Chip QEMU: Real Board Firmware with Display and Touch

The same `SIFLI_QEMU_ROOT` (the install root of a `qemu-system-arm` that has the SiFli machines)
also drives real board builds: with `--backend qemu_system` the backend runs the same `main.elf`
the board build produces on the `sf32lb52x/56x/57x/58x` machines, which model the real memory
windows, the LCDC/EPIC panel path and the ft6146 touch controller. Platform names stay the real
board names (no new testcase field). Without `--backend qemu_system` the same platform names
select the `board` backend (Lab Agent) as before.

```bash
# build and run LVGL examples on QEMU (52x / 56x / 57x / 58x real board names)
sdk.py test run -T example/multimedia/lvgl/lvgl_v8_baselabel --backend qemu_system
sdk.py test run -T example/multimedia/lvgl/lvgl_v8_examples --backend qemu_system -p sf32lb52-lcd_a128r16
```

The QEMU command line is derived automatically: after the build the backend reads
`build_<board>_hcpu/rtconfig.h`, the board `ptab` and `main.elf` to choose the machine properties
(`flash-base`/`flash-size`/`psram-size`/`psram2-size`/`exec-base`/`mpi1-psram`/`ezip-tool`) and
device properties: QSPI panels get `sifli-lcd-panel` (width/height from Kconfig; the controller ID
comes from the known panel profile table, currently CO5300 -- other panels use the QEMU default ID),
firmware that enables `BSP_USING_TOUCHD` and selects `TSC_USING_FT6146` gets `ft6146` (bus from `TOUCH_DEVICE_NAME`, IRQ pin from
`TOUCH_IRQ_PIN`, `irqchip=gpio1`), and DPI/DSI/EPD boards get no panel device.
For debugging, `SIFLI_QEMU_DISPLAY=sdl` opens a window and `SIFLI_QEMU_EXTRA_ARGS` appends arguments;
automation runs headless and grabs frames with QMP `screendump` and injects touch with `qom-set`.

A `harness: pytest` suite has two layers of fixtures:

- **Carrier-independent: the `ui` fixture** (preferred). One script runs on both a real board and
  `qemu_system`:
  - Frame capture: `.screenshot(save_as=...)`, `.snapshot(roi=None, save_as=...)` (`roi` is a
    `Widget` or `(x, y, w, h)`), `.wait_for(predicate, ...)`, `.wait_stable(...)`,
    `.wait_ready()`, `.size`.
  - Touch: `.tap(x, y)` / `.tap(widget)`, `.double_tap(...)`, `.long_press(...)`,
    `.swipe(x1, y1, x2, y2, ..., hold_ms=...)`.
  - Firmware console: `.get_ui_tree()`, `.find_widgets(...)`, `.find_widget(...)`,
    `.get_render_stats(sample_ms=...)`, `.get_active_app()`, `.get_memory_info()`,
    `.run_cmd(cmd)`, `.press_key(key)`, `.rotate_encoder(steps)`, `.check_health()`, plus the
    `.last_screen_size` / `.last_rotation` properties. The `ui_tree` / `ui_stats` / `ui_input`
    commands need the firmware built with `CONFIG_LVGL_USING_AUTOTEST=y` (the testcase enables
    it with `extra_configs: [CONFIG_LVGL_USING_AUTOTEST=y]`; a firmware that answers
    `command not found` produces a hint naming that symbol); `run_cmd`, `get_active_app` and
    `get_memory_info` only need the MSH console. `Widget`, `LvglCrashError` and `fnv1a_utf8`
    are re-exported from `lab.runner.suite_helpers.ui`, so suites can import them from one place.

  On a real board the fixture is backed by the firmware's `lv_autotest` agent (`ui_snap` /
  `ui_input`). On QEMU, frame capture uses the emulated panel (`screendump`) and touch uses the
  ft6146 touch model, while the firmware-console capabilities above go through the DUT serial
  session. Physical keys (`"KEY1"` / `"KEY2"`, case-insensitive, derived from `BSP_USING_KEY*` /
  `BSP_KEY*_PIN` / `BSP_KEY*_ACTIVE_HIGH`) and the rotary encoder (`ENCODER_USING_DK05E01TF412`,
  `ENCODE_INPUT_PIN_A/B`) are driven through the emulated GPIO input lines (qtest `set_irq_in`),
  not through `ui_input`. `ui.press_key("KEY1")` / `ui.press_key("KEY2")` therefore only drive
  GPIO on `qemu_system`; on a real board `press_key` uses LVGL key names / numeric key codes
  (`ui_input key`), which on QEMU also remain the fallback for any other token.
  Keys or encoder pins outside the chip's modelled GPIO range are listed in `/sim/info`
  (`input.reason`); an unavailable physical key fails with a clear error when used, and an
  encoder without GPIO pins falls back to firmware `ui_input enc`. On QEMU, `.wait_ready()` also waits
  until the screenshot reaches the board's configured display resolution (EPD / DSI / ramless
  panels start at QEMU's default size until firmware programs the controller) and, when the
  board has ft6146 touch, until the firmware prints `ft6146 ... id_L=` (the firmware must
  compile in logging via `RT_USING_ULOG`, `RT_DEBUG` or `DBG_ENABLE`, otherwise readiness
  cannot be observed and the call fails with an explicit error). Both carriers poll the console
  for fault/assertion banners: `.check_health()` raises `LvglCrashError` immediately, and
  `screenshot` / touch input / `wait_ready` check on entry (so `wait_for` and `wait_stable`
  fail fast when the firmware crashes instead of waiting out the timeout). Both return the same
  image types, so comparison code (`lab.runner.suite_helpers.lvgl_image`, e.g. `region_diff`) is
  identical. `SIFLI_TEST_UI` selects the implementation: `firmware` (force the firmware
  `ui_snap` / `ui_input` path, e.g. to compare the same LVGL framebuffer data as a real board)
  or `qemu` (force the emulated panel / ft6146 path). When unset, a QEMU host session uses
  `qemu` and a real board uses `firmware`.
- **Low-level fixtures available only on the full-chip QEMU backend** (for checking the emulated
  panel / touch device itself):
  - `display`: `.size`, `.screenshot(save_as=...)`, `.wait_for(...)`; pass `save_as` to
    save a PNG (relative paths resolve under `SIFLI_TEST_OUT_DIR`, the instance log
    directory).
  - `touch`: `.wait_ready()` (waits for the firmware's `ft6146 ... id_L=` log; requires firmware
    logging via `RT_USING_ULOG`, `RT_DEBUG` or `DBG_ENABLE`), `.tap(x, y)`,
    `.down(x, y)` / `.up()`, `.swipe(..., hold_ms=...)`. When the firmware does not select
    ft6146 (for example the GT911-based 56x DPI / 58x DSI boards) the fixture fails with an
    explicit message.

**Marking cases to run on `qemu_system`**: add the `qemu_system` tag to the testcase
(`tags: [lvgl, touch, qemu_system]`) and run `sdk.py test run --tag qemu_system --backend qemu_system`
to select only those cases on the simulator (useful for cases that take long on real boards).
Without `--backend qemu_system` the same case still runs on a real board through the Lab Agent.

Existing cases: `example/multimedia/lvgl/lvgl_v8_baselabel` (render + periodic refresh) and
`example/multimedia/lvgl/lvgl_v8_examples` (touch swipe), both written against the `ui` fixture and
usable on real boards and QEMU.

## 5. Writing a `testcase.yaml`

**Two rules to hold on to before you write the first one; every later section leans on them:**

1. **Do not derive the expected strings from the source code.** Copy them out of the real output
   (`test-out/<timestamp>/<board>/<case>/device.log`) and fix them in `testcase.yaml`, keeping them
   aligned with the log — the format string in that `rt_kprintf` and the bytes that actually arrive
   are not the same thing (newlines, buffer splits and prefixes all change).
2. **Do not stub a dependency that is part of board bring-up** (clock, UART, MPI, the whole HAL):
   without it the board will not boot. Put that case on the QEMU carrier, or move the dependency
   behind a replaceable interface; stubbing other isolatable dependencies on a real board follows
   section 7.3.

Put it in the directory of the test case it measures. **The id is generated from "relative path + tests key"**, so do not assemble it yourself.

```yaml
tests:
  - id: my_case
    description: one sentence on what this case verifies
    harness: console          # console | unity | pytest (shell not implemented)
    tags: [smoke]
    timeout: 60
    harness_config:
      ...
```

The full set of fields is defined by `tools/lab/runner/schema/testcase.schema.json`, which is **the single source of truth**:
a wrong field name is rejected outright rather than silently ignored.

**Both ways of writing it are supported.** `tests:` can be a list (each entry carrying its own `id`), or a
mapping (**the key is the id**):

```yaml
tests:
  my_case:                   # the key is the id, no separate id: line needed
    harness: console
    harness_config:
      record: ["Hello world!"]
  my_other_case: ~           # an empty entry = id only, everything else takes the default
```

**There is also a top-level `common:`**: a set of values written there merges into **every** entry of
`tests:`, and **each entry's own key of the same name wins**:

```yaml
common:
  tags: [smoke]
  timeout: 60
tests:
  - id: my_case              # inherits the tags and timeout above
    harness: console
```

Other usable fields: `platform_allow` / `platform_exclude` / `integration_platforms` /
`depends_on` (matches the instance types declared in the board's `features.yaml`, see section 8) / `extra_args` (passed through to scons) /
`extra_configs` (temporary Kconfig overrides for this test build) /
`skip` / `build_only` / `project_dir` / `consoles` (the board's extra consoles a pytest suite
reads, see "A second console on the same DUT" in section 6).

**These fields are not all in the same state**, and it is worth knowing that before you write them — several are accepted by the schema but read by no code:

| Field | State |
|---|---|
| `depends_on` | Works. Matches the board's `features.yaml` and filters **before the build** (stage one). If it is absent, that file is not read at all. |
| `integration_platforms` | Works, and it is **the whole list**: write three and it runs three times. It is not a "preferred platform". |
| `platform_allow` / `platform_exclude` | Work; they still apply when `--platform` is given explicitly. |
| `extra_args` | Works, but what it is passed through to is the **scons build**, not the run. |
| `extra_configs` | Works. Temporarily turns Kconfig options on or off for this test build (`CONFIG_FOO=y` or `'# CONFIG_FOO is not set'`, quoted in YAML lists), overlaid after the example's own `proj.conf` so you do not have to edit the example just to test it. Can live in `common:` and works on paired cases too. |
| `build_only` / `skip` | Work. `skip` is decided **before the build**, so it saves you a build. |
| `dut` / `start_order` / `platform_sets` | Work for a paired test: several roles, each with its own project and platforms. Requires `harness: pytest`; see "Pairs: one test case, two wired boards" below. |
| `min_flash` / `min_ram` / `slow` / `type` / `dut_client` | **Removed**: the schema no longer accepts them, so writing one is rejected outright. They used to be parsed and read by nothing. Why they went, and what they were for (resource limits, marking slow cases), is recorded in the TODO section of `tools/lab/runner/DESIGN.md`. |
| `harness: shell` | Legal in the schema but **not implemented**; selecting it raises an error rather than passing silently. |

### `project_dir`: the test case and the project are not at the same level

A `testcase.yaml` usually sits next to the project rather than inside it. By default it looks, by convention, for
"the directory `testcase.yaml` is in" or "its `project/` subdirectory";
when neither matches it searches within the two levels below for a unique one, and finding several is an **error rather than a guess**.
To point elsewhere, write `project_dir` (relative to the testcase file):

```yaml
    project_dir: ../project     # used by example/get-started/hello_world/rtt/pytest/
```

### Pairs: one test case, two wired boards

Some features only exist *between* two boards — i2c master/slave, can rx/tx. Express that with a `dut:` list instead of
the single-instance fields. The testcase says what each end needs; **which boards are wired together is the lab's fact
and lives in the binding's `pairs:`** (section 8), because a test case must not name hardware it cannot know.

```yaml
tests:
  - id: i2c_pair.exchange
    harness: pytest            # the only harness that can drive several devices
    timeout: 240
    dut:
      - role: master
        project_dir: ../master/project
        platform_allow: [sf32lb52-lcd_52d, sf32lb52-lcd_a128r16]
        integration_platforms: [sf32lb52-lcd_52d]
      - role: slave
        project_dir: ../slave/project
        platform_allow: [sf32lb52-lcd_52d, sf32lb52-lcd_a128r16]
        integration_platforms: [sf32lb52-lcd_a128r16]
    start_order: [slave, master]
    harness_config:
      pytest_root: pytest
```

- `role` is the key the suite indexes (`dut["master"]`), unique within the case, and also the name of that role's log file.
- Each role's `integration_platforms` holds **exactly one** platform and names the combination this case was verified
  on; it is used only when the case has no `platform_sets`, and `-p` overrides either. To cover more than one
  combination, **replace** every role's `integration_platforms` with `platform_sets:` — discovery refuses a case that
  has both, because two places cannot both say which combinations were verified. Each line names every role, with a
  platform that role is allowed to run on; the case above therefore becomes:

  ```yaml
      dut:
        - role: master
          project_dir: ../master/project
          platform_allow: [sf32lb52-lcd_52d, sf32lb57-lcd_n16r16_dpi]
        - role: slave
          project_dir: ../slave/project
          platform_allow: [sf32lb52-lcd_a128r16, sf32lb52-lcd_n16r8]
      platform_sets:
        - {master: sf32lb52-lcd_52d, slave: sf32lb52-lcd_a128r16}
        - {master: sf32lb57-lcd_n16r16_dpi, slave: sf32lb52-lcd_n16r8}
  ```

- `start_order` orders the roles in **three passes**: the backend uploads every role, then flashes every role
  (`prepare(reset=False)`), then opens every role's console -- it does not upload, flash and open one role before
  starting the next. Every role exactly once, declaration order if omitted. The backend never resets a role, and it
  does not tell the suite this order: which end is ready is the suite's own knowledge, established from the device's
  own repeated output, or with `dut["slave"].reset()` on a bench with an active reset (`jlink` or `sftool`); on an `auto`/`manual` bench that call
  is a no-op (it only advances this side's cursor to a fresh observation window), so the suite has to wait for the
  next repeatable line instead. On a bench whose reset is the download (`reset: {method: auto}`) a board flashed
  early starts running at once, while its console is opened only after the last role is flashed -- boot output that
  appears once can be missed; wait for something the board repeats. `Dut.reset()` cannot bring it back, because only
  an active reset (`jlink` or `sftool`) actually resets the board, and an `auto`/`manual` bench needs an out-of-band power cycle.
- A paired case cannot use instrument fixtures: `harness_config.fixture` -- also when inherited from `common:` -- is
  refused by discovery, because one fixture list is requested for every role and a role cannot hold its own
  instrument yet. A test that needs one is a single-DUT case.
- `-p` keeps its meaning ("override the case's platforms") and applies to **all** roles, so a case that needs two
  different boards is run without `-p`.
- The single-instance fields (`project_dir`, `platform_allow`, `platform_exclude`, `integration_platforms`) are not
  allowed beside `dut:`. `common:` may carry the `dut` list so several cases share one declaration.

In the suite, `dut` is a mapping of role to device: each end has its own console and its own forward-only cursor, and a
failure names the role it came from (`slave: expected ...`). Each role's transcript is written beside `device.log`
(`master.log`, `slave.log`), and the report lists `duts` as role → `{testbed, platform}`. The flat variables for a
single board (`SIFLI_TEST_TESTBED_ID`, `SIFLI_TEST_PLATFORM`, `SIFLI_TEST_BUILD_DIR`) are **not set** for a paired run:
there is no single value to put in them, so each role's coordinates travel in `SIFLI_TEST_DUTS_FILE` instead, and a
value inherited from an outer run is cleared before the suite starts.

---

## 6. Writing Each of the Three Harnesses

### `console` — no test code on the device, the host matches serial output

```yaml
  - id: hello_world.console
    harness: console
    timeout: 60
    harness_config:
      record:
        - "- SiFli Corporation"     # regex, matched in declaration order
        - "Hello world!"
        - "msh />"
```

- Matching is done **on the accumulated buffer**, not line by line. `RT_CONSOLEBUF_SIZE=128` splits long lines apart,
  and there is no global console lock, so noise gets interleaved between lines — ignore it and write normally.
- The entries are matched **in order** by default (sharing one cursor). To demote an entry to "appears anywhere",
  write `ordered: false`.
- Repeat N times: `{regex: "tick", repeat: 3}`; a shortfall is reported as `(2/3)` rather than just "missing".
- Matching across lines: `{regex: "Hello world!", type: "multi_line"}` (line breaks are folded into spaces;
  `separator` lets you use something else).
- The failure message names **which entry is missing** and appends what the device actually output.

**When to use it**: the assertion is "several strings appear in order". Three lines of YAML is enough, and no dependency is needed.

### `unity` — Unity runs on the board, the host parses its own summary

A test case looks like this:

```yaml
  - id: unit_test.board
    harness: unity
    timeout: 120
    harness_config:
      autorun: true       # the firmware runs every suite itself at power-on; the host only reads the port
      # suite: lz4        # optional. Write it and you claim only lz4's results, see below
```

**One test case = one build + one flash + one boot.** The project calls `sifli_unity_autorun()` once in
`main()` (`CONFIG_TEST_FWK_AUTORUN`, already turned on in the test project's `proj.conf`), so the board runs
**every** suite in the registry at power-on, prints all the results into one transcript, and the host just
reads the serial port — **you send no command, and you do not have to worry about what moment to send it at**.

**So do not split entries by suite.** Which suites an image contains is a **build fact**: `src/SConscript`
has already scanned the `test_*.c` actually compiled into `unity_suites_gen.json`. Listing them again here
would write one fact in two places; and splitting them into several entries only turns into several more
flashes and several more boots.

#### When several test cases share one image: `suite` claims results

One autorun writes the results of **all** suites into a single transcript, so a test case may have to
declare **who** it is:

```yaml
      suite: lz4          # optional. Write it and you claim only lz4's results
```

The host dispatches by the suite name in the result line `<file>:<line>:<suite.case>:PASS|FAIL`. A test case
that does not write `suite` is responsible for the whole transcript — **which is how it is written when a
project has one test case** (see the real-hardware example below).

Two things to remember:

- **Not a single result appeared for your own suite → failure.** A transcript has only one summary line
  (`<n> Tests <n> Failures <n> Ignored` — one `UnityBegin`/`UnityEnd` around the whole loop, so that line
  belongs to the **firmware**, not to any single suite). Handing the firmware's overall `OK` to a suite that
  ran nothing is a green light that proves nothing.
- **Another suite failing does not affect you.** That is the actual shape on real hardware: in one
  transcript cjson and circular_buf come out PASS and lz4 comes out FAIL, independent of each other.

**Two gates against a no-op run**: no summary line seen → failure; the summary says 0 test cases → failure.
(The latter is the most dangerous false green: linking Unity but registering no test case at all prints a clean `OK`.)

> **Why the host is not made to send `unity_run`**: there is no reliable moment to send it — the boot banner
> is printed once, and before the prompt; and the prompt's text in turn follows the build configuration.
> Send the command too early and it is lost, and the symptom is `no Unity summary line found`, which looks
> like broken firmware. Handing the decision to the firmware makes that timing problem go away. For the full
> argument, see `tools/lab/runner/DESIGN.md`.

#### `prompt` / `cmd` are needed only when the firmware waits for a command

Turn `CONFIG_TEST_FWK_AUTORUN` off (set it to `n` in `proj.conf`) and the board stops at the shell waiting
for a command; only then does the host need those two fields. Running a single suite by hand goes that way
too: flash once, then type `unity_run lz4`.

**The reverse holds too**: writing `cmd` or `prompt` alongside `autorun: true` is **refused outright** —
that path does not read those two keys, and a key that has no effect is an error in this framework, never
silently ignored.

```yaml
    harness_config:
      prompt: "msh />"    # optional; the default is the msh prompt (msh [^>\n]*>, which
                          # takes both `msh >` and `msh />`). Wait for it to appear in the
                          # console output before sending the command; writing your own
                          # string replaces it, it does not add to it
      # cmd: unity_run    # optional; default unity_run. The command itself, sent once the wait is over
```

`prompt` answers **when it is safe to send**, `cmd` answers **what gets sent**. Both are **replacing**:
write your own string and the default is no longer used — it is not "the default first, then yours". To
accept several markers, alternate them in one regex, e.g. `prompt: "msh />|READY"`, which means "either one
opens the gate" — again not one after the other.

Waiting for `prompt` is load-bearing, not a safety net: on a manual-reset board, the console is opened
while **the download has just finished writing and the board is still booting**, and sending the command
out at that moment means the board never receives it. The two defaults are a matched pair — `cmd` sends
`unity_run` by default, and that is an **msh command**, which can only run if msh is already up; so `prompt`
waits for the msh prompt by default (`msh [^>\n]*>`, which takes both spellings), which is exactly that
precondition. For a different shell, point `prompt` at the readiness marker the firmware itself prints.

Not finding the prompt **is not a failure**: the command is sent anyway and the existing checks decide.

**Two gates against a no-op run**: no summary line seen → failure; the summary says 0 test cases → failure.
(The latter is the most dangerous false green: linking Unity but registering no test case at all prints a clean `OK`.)

`harness: unity` does not accept `record` — the verdict belongs to Unity, and forcing one in raises an error telling you to use `console` instead.
`autorun` is in turn unity-only: `console` and `pytest` never read it, and receiving it raises an error.

#### How to run it on real hardware

`example/test/unit_test/` is a ready-made project. One `testcase.yaml` holds **two test cases** — one for real
hardware, one pinned to QEMU — sharing one firmware, and that firmware contains three suites (lz4, cjson,
circular_buf).

**One test case = one build + one flash + one boot**, and every suite in the image runs within that one boot.
So do not split entries by suite: splitting would mean three flashes and three boots.

```powershell
# Dry run: confirm what gets planned first (no hardware touched)
sdk.py test plan -T example/test/unit_test -t unit_test.board -p sf32lb52-lcd_a128r16

# Real hardware. This bench's reset.method is `auto` — the download brings the board up by
# itself, so the run needs no extra action. Autorun's results start from the first byte the
# board boots, so that boot has to happen after the serial port is open, or nobody sees it.
sdk.py test run  -T example/test/unit_test -t unit_test.board `
    -p sf32lb52-lcd_a128r16
```

**The `unit_test.qemu` one is pinned to `qemu_sf32lb52x`**, a platform this lab does not have, so
`test plan` **aborts as a whole** (it is strict), while `test run` records it as an ERROR and carries on.
So pick the real-hardware one with `-t unit_test.board`.

**With it passing it looks like this** (one test case, nine cases):

```
=================== unit_test  (1 test(s): 1 passed) ====================
[PASS ] unit_test.board on sf32lb52-lcd_a128r16_01  (19.0s)
```

> The above is the shape when everything is green. In this tree that case still has one red
> (`lz4.boundaries`); its state and cause are recorded only in section 11, not repeated here.

On failure the terminal gives you **which sub-case** went red directly, with no digging through logs — **the one below is the actual current output**:

```
[FAIL ] unit_test.board on sf32lb52-lcd_a128r16_01  (19.0s)  at run
        1 of 9 Unity test(s) failed: lz4.boundaries
        FAIL  lz4.boundaries (test_lz4.c:129): Expected 1024 to be less than 0
```

In the report each case is identified as **`suite.case`** (for example `lz4.boundaries`): case names repeat
across suites (cjson and lz4 both have `boundaries`), and without the suite there is no telling them apart
— which is also exactly the filter syntax `unity_run` accepts. The parentheses hold the real source file
and the line the assertion tripped on, so a failure reads as a plain `file:line` location.

### `pytest` — the test case directory brings its own Python; use it when you need control flow

```
example/get-started/hello_world/rtt/pytest/
  testcase.yaml
  test_hello_world.py
```

```yaml
  - id: hello_world.pytest
    harness: pytest
    timeout: 180
    project_dir: ../project
    harness_config:
      pytest_root: .              # relative to the testcase file
      # pytest_args: [-x, -k, "smoke"]
```

```python
def test_the_console_is_bidirectional(dut):
    dut.send_line("")                      # ask first
    assert dut.expect(r"msh />", timeout=10), "the shell did not answer"
```

The `dut` fixture is loaded automatically by the framework (no `conftest.py` needed), and what it receives is
**the testbed the runner has already claimed**, not a new board request.

The framework passes this run's per-instance artifact directory to the pytest process in
`SIFLI_TEST_OUT_DIR`. Use it for files produced by the test suite so they stay beside that instance's
`device.log`. The runner creates the directory after the suite finishes, so create it before writing:

```python
import os

out_dir = os.environ["SIFLI_TEST_OUT_DIR"]
os.makedirs(out_dir, exist_ok=True)
with open(os.path.join(out_dir, "capture.bin"), "wb") as artifact:
    artifact.write(frame)
```

This variable is supplied by `sdk.py test run`; a pytest suite started manually may not have it set.

Available methods: `expect(regex, timeout)`, `send_line()`, `write()`, `read()`, `drain()`,
`reset()`, `expect_unity_test_output(timeout)`, `symbol(name)`, `read_memory(address, length)`,
`stream(name)` (another console of the same board, see "A second console on the same DUT" below),
plus `dut.testbed_id` / `dut.platform` / `dut.build_dir`.

Two of them reach past the console. `dut.read_memory(address, length)` asks the lab's probe for
bytes of target RAM, so it needs a probe declared in the binding (`jlink:` or a probe
flash/reset); a lab without one reports that as an error rather than skipping the evidence.
`dut.symbol(name)` resolves an address from the ELF the build just produced and needs only the
build directory, which `sdk.py test run` provides. A plain symbol needs the symbol table; a struct
member (`dut.symbol("drv_lcd.debug_cnt1")`) is resolved through DWARF and therefore also needs debug
information -- a build without `-g`, or a stripped ELF, raises `SymbolError` for the member form.

**Two semantics of `expect`** (both load-bearing; keep them in mind when writing test cases):

- **The cursor only moves forward, and it carries across cases.** `dut` is session-scoped, so "the device said X"
  means **from this case onward**. A prompt left over from boot does **not** satisfy the next case's
  `expect` — that would be a green light proving nothing. If you want a fresh prompt, `send_line` first.
- **A single serial read may deliver the text this case expects and the next case's text at the same time.** Matching happens on the accumulated buffer,
  searching forward from the cursor, so the earlier one does not swallow the later one's content. Do not write an implementation where one `expect`
  reads once and returns — that was a real bug once: the later one would wait out the entire timeout and then
  report that "the device said nothing", pointing in a completely wrong direction.

**When to use it**: the assertion depends on "ask, then answer", or you need to coordinate several boards, drive instruments, or retry.
For pure assertions it is only more verbose, and it costs you an extra pytest install.

> `pytest` is not a hard dependency of the framework: `console` and `unity`, and the framework's own tests, are pure standard library.
> pytest is only there if you installed it with `install.ps1` (it is already in `tools/locks/default`).

#### Check a camera capture against a reference image (optional)

`camera_framework.capture` in `tests/drivers/camera/camera_framework` captures one frame per run. You can supply references in either of two ways.

**Configure YAML.** In the `camera_framework.capture` entry in `testcase.yaml`, the following default configuration appears at the same level as `harness`. `reference_images` must be a nonempty list of paths. Relative paths start in the directory containing `testcase.yaml`.

```yaml
image_check:
  reference_images: ["../bt656/imgcheck/imgcheck.png"]
```

The default path is shared with `bt656_driver.capture`. Preserve any existing baseline. If the source, scene or resolution differs, configure a separate path such as `imgcheck/ov2640.png` for this case and put the reference there for the second run.

**Use the script alone.** You can remove the YAML block and replace the existing `prepare_image_check` call in `pytest/test_camera_capture.py` with the following code. Relative script paths start in the working directory. This example uses `__file__` to locate the same reference image.

```python
reference = Path(__file__).resolve().parents[2] / "bt656" / "imgcheck" / "imgcheck.png"
references = prepare_image_check((raw_path, png_path, report_path), reference_images=reference)
```

An explicit `str`, `Path`, or nonempty list or tuple of paths takes precedence. Any YAML configuration you keep must still pass discovery validation. If you omit `reference_images` or pass `None`, the function reads the runner configuration from `SIFLI_TEST_IMAGE_CHECK`. With neither source configured, it returns `None`. The script still checks the capture and generates no image report for that run.

**Check paths before writing files.** Pass all raw frame, PNG and JSON output paths to `prepare_image_check`. An empty list, a blank path or an output pointing to a reference file (including through a symlink or hard link) raises `ValueError`. After saving the PNG, the script calls `run_image_check(png_path, references, report_path)` if `references` is not `None`.

**Retest with a second frame.** Initialize the SDK environment, configure the lab agent and run the following command from the SDK root. Once references are in place, the Python environment running pytest needs Pillow, `camera-health` and `vision-anomaly`.

```shell
python tools/sdk.py test run -T tests/drivers/camera/camera_framework -t camera_framework.capture -p sf32lb57-lcd_n16r16_dpi
```

1. Use the example path above and leave `imgcheck` empty or absent for the first run. Look in `SIFLI_TEST_OUT_DIR` for `camera_frame.rgb565`, `camera_frame.png` and `image_check.json`. Expect `SKIP` for the image check.
2. Verify that the first frame looks correct, create the directory if needed and copy the first PNG to `tests/drivers/camera/bt656/imgcheck/imgcheck.png`. Keep the scene unchanged and rerun the same command to capture a second frame. Never compare a frame against itself. A single reference exercises the workflow. For image quality acceptance, use several independent, known-good captures.
3. Read `verdict` in the new `image_check.json`. `PASS` means both stages passed. `FAIL` means `camera-health` failed (skipping stage two) or `vision-anomaly` detected an anomaly. `SKIP` applies only when every reference directory is absent or empty. In that case the script checks only the capture. A missing image in a populated directory, a decode failure or a detector exception yields `ERROR`. The image assertion accepts only `PASS` and `SKIP`.

### The peer instrument: a second board as a peer (BLE / Wi-Fi) {#peer-instrument}

Some tests need a second radio: connect, service discovery, read/write, notify (Bluetooth), or a
hotspot and an echo server of their own that the test controls (Wi-Fi). The framework models that
board as an **instrument**, not as a second `dut`:

- it is not a testbed -- it is never built, flashed or reset by the framework;
- it runs a **fixed firmware**, flashed once by the lab;
- it is declared in the binding, next to the DUT;
- the test drives it over its own console through a line protocol.

**The firmware.** One project per instrument; two ship with the repository: `example/test/bt_peer/`
for BLE, and `example/test/wifi_peer/` for a Wi-Fi SoftAP (it brings its own DHCP server and an echo
service). One firmware can play several roles, exposed as **capabilities**; the pytest fixture is
named after the firmware and takes the capability as its parameter — `bt_peer:ble` for the BLE peer
used here. Build and flash it **once**, when the lab is set up; the suite never builds or flashes it.
**It is code, though**: change the instrument firmware and you have to reflash it — its command set
and usage live in its own `README.md`.

**The protocol.** Host and firmware speak a line protocol (`peer info`, `peer req <id> <op> ...`; the device answers
`@info` / `@ok` / `@err` / `@evt`), so a response is matched by request id rather than by scraping ulog text. The host
side lives in `tools/lab/instruments/peers/`; the command set, the rules and the host API are in
[`tools/lab/runner/BT_PEER_DESIGN.md`](../../../../tools/lab/runner/BT_PEER_DESIGN.md).
The Wi-Fi side shares that wire format; its ops are `ap.start` (`ssid=` / `key=` / `mac=` / `ch=`),
`ap.stop`, `ap.status` and `state.reset`. What changes between instruments is the project, not the mechanism.

**The binding.** The instrument is a connection on the DUT's testbed, with its own console port:

```yaml
testbed:
  - id: sf32lb52-lcd_a128r16_01
    platform: sf32lb52-lcd_a128r16
    console: {port: COM5, baud: 1000000}
    connections:
      - fixture: bt_peer:ble
        console: {port: COM9, baud: 1000000}   # the instrument's UART
```

The instrument's port lives here and nowhere else: a test case still names only `bt_peer:ble`.

**The test case.** Declare the need like any other fixture, and keep it in its own entry so a lab without the instrument
still runs everything else:

```yaml
  - id: ble_central_and_peripheral.peer
    harness: pytest
    tags: [pytest, ble, peer]
    harness_config:
      fixture: bt_peer:ble
      pytest_root: pytest_peer
```

Allocation then only succeeds on a testbed that offers `bt_peer:ble`; a lab that has none reports this entry as an error
at the open stage and runs the rest.

A `fixture:` reference reads `name[@instance][:capability,capability]`:

- `bt_peer:ble` -- any instrument providing `ble`. A lab wired as `bt_peer:ble,classic`
  satisfies it too: capabilities are matched as a **subset**, so an instrument with more
  does not lose cases that ask for less.
- `bt_peer:ble,classic` -- both must be present.
- `bt_peer@peer1:ble` -- the instrument called `peer1` (its `connections` entry says
  `bt_peer@peer1` too), which must also provide `ble`. This is how one testbed with
  several same-named instruments is disambiguated; driving the wrong board is worse
  than not running.

**The suite.** The `bt_peer` fixture returns a `BtPeer`; its BLE capability is `bt_peer.ble`, a `BleInstrument`.
Connecting is a session-scoped fixture rather than a test, so any case that needs the link can be run on its own
(`pytest -k gatt`):

```python
@pytest.fixture(scope="session")
def connected_link(dut, bt_peer):
    ble = bt_peer.ble                              # verifies the firmware advertises `ble`
    ble.reset()
    link = ble.connect(ble.strongest(ble.scan()))  # scan, strongest first
    dut.expect(r"connected", timeout=30)           # whatever the DUT prints on connect
    return link

def test_gatt(bt_peer, connected_link):
    service = bt_peer.ble.discover(connected_link, service_uuid)   # UUID as read from the DUT
    handle = service.value_handle()
    bt_peer.ble.write(connected_link, handle, b"\x22\x00\x00\x00")
    assert bt_peer.ble.read(connected_link, handle) == b"\x22\x00\x00\x00"
```

`scan / strongest / connect / discover / read / write / subscribe / wait_notification` each map to one protocol op;
the parsing lives in the instrument layer, so a BLE suite does not re-invent it. The peer is a *session* fixture: its
cursor moves forward like `dut`'s.

The shipped `example/ble/central_and_peripheral/pytest_peer/` suite instead keeps its steps as ordered tests and says so
at the top -- that reads well for one linear scenario. The `connected_link` pattern above is what a suite needs when a
case must be runnable on its own.

**The Classic (BR/EDR) half.** An image built with the Classic stack advertises `ble,classic` and adds `btc=1` to
`@info` once the Classic half's init has succeeded (event callback and IPC objects in place; an image that failed
there omits it, so the SPP suite's explicit `btc=1` assertion fails before the first `btc.*` command). `btc=1` still
does not say the stack is up -- the first `btc.*` op answers that;
`bt_peer.classic` then hands out a `BtClassicInstrument` (inquiry, connect/disconnect, SPP send and receive)
over the same console stream, so a dual-mode case declares `fixture: bt_peer:ble,classic` and uses both sub-APIs.
Asking for `.classic` on a BLE-only image raises a capability error instead of failing at the first `btc.*` command.
The Classic-capable image is a 58X build of the same firmware; the worked example is `example/bt/spp/pytest/`, and the
`btc.*` command table (UUID byte order, link id namespace, line budget; including `btc.pair` -- SPP must be paired
before it connects) is in `example/test/bt_peer/README.md`.

If a suite uses `bt_peer` without the test case declaring `fixture: bt_peer:ble`, the fixture **skips** and says so --
that is a missing declaration, not a failed test.

> **Known trap, not yet fixed:** the harness records the pytest exit code as the verdict, and a skip exits 0, so the
> run above is reported as **PASS**. A suite that never really ran its assertions can therefore look green. The
> planned fix (strict mode: any skip becomes a failure when the framework drives the run; a manual `pytest` still
> skips) is a TODO in [`tools/lab/runner/DESIGN.md`](../../../../tools/lab/runner/DESIGN.md), section "TODO：pytest 的 skip
> 不是 PASS". Until then, do not use `skip` to mean "not verified".

**The instrument's log is kept too.** When the case ends, the runner reads back every instrument console the test
opened, before releasing the testbed, and writes it next to `device.log` as `<fixture>.log` (here `bt_peer-ble.log`;
the `:` in a spec is not portable in a file name, so it is sanitised).
A two-radio failure is then read from both sides instead of from one side's account of the other. A stream the test
never opened produces no file -- an empty log would read as a silent instrument.

**Constraints worth knowing:**

- The instrument is opened on the **agent's** machine (the binding names its port), so a remote agent works.
- The test picks the **strongest** advertisement, because the DUT's address is not otherwise known to the agent. Keep
  the peer next to its DUT; the DUT-side `connected` assertion is what fails when it latches onto another board.
- A `bt_peer:ble` connection must resolve to exactly one instrument. The fixture opens that instance; declaring the
  fixture more than once is an error, not a guess.
- The instrument has no framework-driven reset. Recovery between runs is the lab's (power-cycle), or the DUT's own
  reset, which drops the link.
- **Two boards of the same model usually ship with the same MAC.** When the second board plays the AP, give it a
  different address (`rt_wlan_dev_set_mac()`, called **before** the AP starts), or the AP's BSSID is the DUT's own
  address and the peer rejects the association as "a station may not authenticate to itself". There is a second step:
  sync lwIP's copy in `netif->hwaddr` (`netif_find("<iface>")` then `rt_memcpy`), because host-side frames are stamped
  with that copy. Skip it and the symptom is "association succeeds, DHCP never lands, every ping is lost" while scan,
  association and the 4-way handshake all look perfect. Assert explicitly that the peer runs at the address you chose.

### USB host-side observation (`usb_host`) {#usb-host}

Device examples are only half-proven on the DUT console: the other half is what the **host** sees when the board
enumerates as a USB device -- the PnP identity, the CDC COM port, the mounted volume, the HID usage. `usb_host` is a
**testbed-level capability**, not an instrument: the Lab Agent's machine observes the DUT's USB port, so the runner
and the agent may live on different machines. There is no firmware to flash and no line protocol; the suite names
only `usb_host`.

**The binding.** Declare it as a connection on the DUT's testbed, with the `usb:` options under that connection:

```yaml
connections:
  - fixture: usb_host          # bare, no :capability
    usb:
      backend: auto
      exclude_ports: []          # extra ports only; the reserved ones are automatic
      allow_fixed_drives: false
      max_file_bytes: 4194304
      serial_baud: 115200
```

Write **`usb_host`, never `usb_host:xxx`**: the `fixture:` grammar reads what follows `:` as a capability/bus
check, so a suffix is a wiring error, not a parameter. The `usb:` block must hang under the connection -- a `usb:`
block at testbed level is refused when the binding loads. The DUT console, the instrument consoles and the
download port are reserved automatically; `exclude_ports` only adds further ports to that set.

**The test case.** Declare the need under `harness_config.fixture`. When an instrument is needed too, use a list:

```yaml
harness_config:
  fixture: usb_host
  # or, with an instrument: fixture: [usb_host, bt_peer:ble]
  pytest_root: pytest
```

**The suite.** The `usb_host` fixture returns a `UsbHost` client; every call goes through the agent's HTTP API.

```python
def test_cdc_frame(usb_host):
    dev = usb_host.wait_for(vid=0x38F4, pid=0xFFFF,
                            serial="2022123456", require_com=True, timeout=30)
    with usb_host.serial(dev) as port:
        port.set_dtr(True)
        frame = port.read_exact(2048, timeout=5)
    assert frame[:10] == b"1234567890"

def test_msc_readme(usb_host):
    dev = usb_host.wait_for(volume_label="SiFli MSC", timeout=30)
    volume = usb_host.volume(dev, timeout=20)
    text = volume.read_text("README.TXT")
```

**Match on VID/PID + `iSerialNumber`, not on the product name.** Windows binds a class driver to these devices, so
the PnP product string is the INF description ("USB Serial Device"), not the firmware's iProduct. `class` is a
Python reserved word: pass it through the mapping form, `match={"class": 10}`.

**Failure semantics.** The fixture **raises**, it never skips: an undeclared fixture, an agent without the
capability, or an agent older than these routes is an error, not "not run". `port_denied` is a retryable
`UsbConflict` (the OS refused the open; retry for a bounded time); `forbidden_port` and `path_denied` are permanent
`UsbDenied`. Do not use `skip` to mean "not verified" -- the trap above applies here too.

**Bench constraint: a flash or reset is not a host-visible disconnect.** The SoC re-initialises its USB stack, but
D+ never drops, so Windows keeps the old address and configuration: PnP still lists the device and `CreateFile`
succeeds, yet `SetCommState` fails with `WinError 31` on every attempt. Device-class cases therefore need one
host-visible re-enumeration before they run. The verified sequence is: unplug the DUT's USB data cable, start
`sdk.py test run`, and plug the cable back during the enumeration wait window. Automatic re-enumeration (an
elevated device restart, a switchable hub/VBUS, a `--reuse` mode) is a TODO; see `tools/lab/runner/DESIGN.md`,
section "TODO：烧录/复位后的主机可见重枚举".

**Full contract.** The HTTP endpoints, error codes, client API and the per-example check points are in
[`docs/design/usb-host-observation.md`](../../../design/usb-host-observation.md). That file is a design record kept
in the repository, not part of the published documentation site -- the same arrangement as `BT_PEER_DESIGN.md`.

### A second console on the same DUT: `consoles:` and `dut.stream()` {#named-consoles}

Some cases have to watch more than one UART of the **same** board: on a multicore part the HCPU
reports on the main console while the LCPU (or ACPU) speaks on another. That is neither a second
`dut` nor an instrument -- it is one more console of the board already under test, so it is
declared on the testbed in the binding and read through the `dut` you already have.

**The binding.** Name the extra console by the role it serves (`lcpu`, `acpu`), never by the UART
instance. One physical port carries one stream, the main `console:` included, and on 58X the LCPU
and ACPU consoles share UART4 -- so that port can be named after only one of the two roles, and
the other role would need a different binding or board:

```yaml
testbed:
  - id: sf32lb58-lcd_n16r32n1_qspi_01
    platform: sf32lb58-lcd_n16r32n1_qspi
    console: {port: COM6, baud: 1000000}        # main console (HCPU UART1)
    consoles:
      - {name: lcpu, port: COM7, baud: 1000000}  # LCPU UART4
```

A name is unique within the testbed and may not be `dut` (the main console's reserved stream
name). A named console on a port already used by the main console or another named console is
refused when the binding loads: two readers on one serial port split or drop bytes, so that is
an error rather than a race.
`python tools/lab/agent/cli.py -c <file> --list` shows the result as
`consoles   : lcpu=COM7@1000000`.

**The test case.** Declare what the suite needs. This is a requirement, not wiring, so it names
the role and never a port:

```yaml
tests:
  - id: data_service.pytest
    harness: pytest
    project_dir: project/hcpu
    consoles: [lcpu]
    harness_config:
      pytest_root: pytest
```

`sdk.py test plan` and `sdk.py test run` check that declaration against the agent's `/testbeds`
**before the build**: a platform whose testbeds do not declare `lcpu` is refused, with the
consoles each of them does declare. `test plan` refuses the selection (listing every such case);
`test run` records each such case as a plan-stage error and still builds and runs the rest, so one
mistyped console name does not cost the other cases their run. Nothing is compiled or flashed
for the case that cannot run. This is an existence check: on a platform with several testbeds,
only one of them has to declare the console, and allocation may pick another one; that run then
fails when the console is opened (after the build, before the reset). Leaving the field out is
the old behaviour: the runner opens only the main console, and a suite that calls
`dut.stream("lcpu")` is told at run time that the case never claimed it.
For the worked example, the pre-check is
`sdk.py test plan -T example/multicore -t data_service.pytest -p sf32lb58-lcd_n16r32n1_qspi`.

**The suite.** `dut.stream(name)` returns a view with the same API as `dut` (`expect`, `read`,
`drain`, `send_line`, ...) and its own buffer and forward-only cursor, so reading one core never
consumes what the other said. A failed expectation is prefixed with the name (`lcpu: ...`):

```python
def test_trigger_from_lcpu_console(dut):
    lcpu = dut.stream("lcpu")
    lcpu.send_line("trigger")
    dut.expect(r"data ntf:\d+", timeout=10)
```

Only a name the test case declared may be addressed. `harness_config.fixture` is still about
instruments and may be combined with `consoles:`. Declare `consoles:` on a `pytest` case: the
`console` and `unity` harnesses read one console by construction, and discovery refuses
`consoles:` on them rather than ignoring it.
`example/multicore/data_service/` is the worked example (typed `trigger` on the LCPU shell,
asserted on the HCPU console).

**Ordering and logs.** The backend opens the declared consoles right after the main one and
**before the reset**, so on a bench that resets through the probe (`reset: jlink`) the other
core's boot output is already in the agent's buffer when the suite starts. On an `auto` bench
the image boots before any console is opened, and boot-time output may be missed -- the same is
true of the main console. The main console is still `device.log`; each named console is written
beside it as `<name>.log` (here `lcpu.log`), and goes through the same redaction.

**Compatibility.** The protocol is not bumped (it stays 4): `consoles` is an additive field in
`/testbeds`. An older SDK ignores it. A newer SDK on an older agent sees no consoles, and a case
that declared one is refused at the plan/run pre-check rather than failing inside the suite.

**One DUT only.** A paired case (`dut:` roles) cannot declare `consoles:` -- a named console
belongs to one board and neither role has one it can address yet; discovery refuses that
combination.

### PPK2 supply and current measurement (`ppk2`) {#ppk2}

Some benches replace the DUT's battery with a Nordic Power Profiler Kit II. `ppk2` is the
testbed-level capability for that bench: the agent powers the board from the PPK2 and can
measure what it draws. Supplying the board is **infrastructure** -- the agent sets the
binding's voltage and powers on at allocation, so console, unity and flash runs need no
declaration. Measuring or changing the supply is **opt-in** and needs `fixture: ppk2`.

**Bench wiring.** PPK2 VOUT/GND go to the battery terminals. Do not tie the DUT's USB VBUS
to the same rail: the reading would include the USB supply and the two sources would fight.

**The binding.** Declare it as a connection on the DUT's testbed, with the `ppk2:` options
under that connection:

```yaml
connections:
  - fixture: ppk2               # bare, no :capability
    ppk2:
      port: COM7                # or auto when exactly one PPK2 is attached
      voltage_mv: 3300          # required: the board's battery voltage, 800-5000
      max_capture_s: 30         # optional: 1-3600 (default 30)
      retention_days: 7         # optional: positive integer (default 7)
      max_spool_mb: 512         # optional: 16-4096 (default 512)
      max_artifact_mb: 2048     # optional: 32-65536 (default 2048)
```

A `ppk2:` block at testbed level, a missing `voltage_mv`, an out-of-range voltage or an
unknown key is refused when the binding loads.

When the backend supports chunked streaming, the Lab Agent spools raw 100 kHz frames to a
temporary per-token `spool/` directory (bounded by `max_spool_mb`, default 512 MB, or
about 22.4 minutes at 400 KB/s; raise it for full 3600 s captures), decodes and writes
`raw.f32`/`logic.u8` sequentially, and deletes `spool/` before marking the capture done or
failed. Backends without chunk-streaming or calibration support (`current_calibration()`)
stay on the in-memory path capped at 120 s. Per-testbed artifacts are capped by
`max_artifact_mb` (default 2048 MB): inactive captures are LRU-evicted by `mtime`, active
(unclosed) capture tokens are preserved, and new captures fail with `Ppk2TooLarge` when
active artifacts fill the quota (when `retain_samples=True`, the spool budget is also
clamped to fit the remaining artifact quota at `1.25x` expansion).
Summary quantiles are exact up to 2,000,000 samples (20 s at 100 kHz); longer captures
switch to a deterministic 32,768-bin signed log histogram (~256 KB RAM, `< 0.05%` relative
error for `|x| >= 10 uA`). Saved `raw.f32`, `logic.u8`, and `.ppk2` files stay lossless
at 100 kHz.

**The suite.** Declare the fixture, then arm a capture around the action to measure. The
numbers are read after the block:

```python
def test_advertising_current(dut, ppk2):
    with ppk2.measure("advertising", timeout=10.0) as m:
        dut.send_line("ble adv on")
        time.sleep(2)
    assert m.mean_ua < 500
    assert m.p99_ua < 2000, m
```

`ppk2.measure_for(10)` measures a fixed window; `ppk2.voltage(3800)` changes the rail for
the block and restores it; `ppk2.cycle()` power-cycles the DUT. `m.load_samples()` pulls the
raw float32 microamp series and `m.save_csv(path)` writes the 1 ms means.

`m.save_ppk2(path)` writes the full-rate capture as a Nordic Power Profiler session file
(the app's `.ppk2` format), so the waveform opens in the app directly. A capture already
saved as CSV can be rewritten with `convert_csv_to_ppk2(src, dst)` from `lab.instruments.ppk2.file`;
because `save_csv` stores 1 ms means, that session is a 1 kS/s capture, not the full-rate
waveform. The CSV's period must map to a rate the app can replay (1/10/100/1k/10k/100k S/s);
`save_csv`'s default 1 ms gives 1 kS/s.

**Digital channels.** The PPK2 samples eight digital inputs alongside the current, and every
capture carries them: no declaration or extra command is needed. Wire the DUT's GPIO to a
PPK2 digital input (0–5 V logic) and read the levels back through the measurement:

```python
with ppk2.measure("wake", timeout=10.0) as m:
    time.sleep(0.5)
    dut.send_line("gpio wake")          # the DUT raises D1
rises = m.digital_edges("D1", edge="rising")
assert len(rises) == 1, m
start_s, end_s = m.window_around(rises[0], before_s=0.01, after_s=0.05)
assert m.mean_between(start_s, end_s) > 3 * m.mean_ua
```

`m.channel_bits("D0")` is the level series, `m.digital_edges(ch)` returns the sample indices
of the changes (`edge="rising"`/`"falling"`/`"both"`, the first sample is the baseline) and
`m.digital_edge_times(ch)` the same in seconds. `m.current_crossings(threshold_ua)` finds
where the current crosses a level without interpolation, and `m.window_around(index, ...)`
turns a sample index into a `(start_s, end_s)` pair clamped to the capture. `m.save_csv(path,
include_logic=True)` appends `D0`..`D7` columns holding the level of the last sample of each
period; `m.save_ppk2(path)` and `convert_csv_to_ppk2` carry the channels into the session
file, where the app draws them under the current. A capture kept with
`retain_samples=False`, or a backend that cannot decode them, has none: `m.digital_channels`
is then `0` and the channel methods raise `Ppk2Capability` rather than answer all-low.

**Lifecycle.** Allocation re-asserts `voltage_mv` and powers the DUT on; release powers it
off. The agent keeps the PPK2's serial port open between runs (closing it makes the device
re-enumerate), so stop the agent before opening the PPK2 in Nordic's Power Profiler.
Changing the voltage or power state while a capture is armed is refused (`409 busy`).

**Failure semantics.** The fixture raises, never skips. A capture whose count is below 95%
of the wall-clock expectation, or above 105% plus a 60 ms tail, fails as `Ppk2CaptureError`
instead of returning a wrong reading; an out-of-range voltage is `Ppk2Capability`. Sampling
is fixed at 100 kHz, so 30 s is about 12 MB of raw float32. The agent side needs numpy (it
is in the SDK's Python lock); after updating a checkout, re-run `export.ps1` / `export.sh`
before restarting the agent.

**Full contract.** The routes, error codes, client API and backend boundary are in the
PPK2 design record kept with the implementation, `docs/design/wip/ppk2-fixture.md` (a
working document, not part of the published docs).

### LVGL UI automation (`lvgl`) {#lvgl-autotest}

> For one UI script that must run on both a real board and `qemu_system`, prefer the
> carrier-independent `ui` fixture from section 4.2. The `lvgl` fixture below is the low-level
> interface that drives the firmware `lv_autotest` agent directly (and still backs `ui` on real
> boards or with `SIFLI_TEST_UI=firmware`).

Testing a UI example takes more than matching serial logs: you need to tap or swipe the screen, see which widgets and text are actually on display, and occasionally grab the rendered screen image to make sure it is not blank or corrupted.

Enable `CONFIG_LVGL_USING_AUTOTEST=y` in `testcase.yaml` through `extra_configs` (works with LVGL v8 and v9 projects using the SDK's `PKG_USING_LITTLEVGL2RTT` adapter, and stays off in normal builds), then request the `lvgl` fixture in `pytest`. Neither the example's C source nor its own `proj.conf` needs to be touched.

```yaml
tests:
  - id: lvgl_example.ui
    harness: pytest
    timeout: 120
    project_dir: ../project
    extra_configs:
      - CONFIG_LVGL_USING_AUTOTEST=y
    harness_config:
      pytest_root: .
```

The `lvgl` fixture is loaded automatically by the framework (no `conftest.py` needed). A typical UI test waits for the first rendered frame, locates a widget and interacts with it, and then checks the updated text or local pixel change:

```python
import os
from lab.runner.suite_helpers.lvgl_image import is_blank_or_solid, region_diff

def test_button_switches_page(lvgl):
    lvgl.wait_ready(timeout=15)

    before = lvgl.snapshot()
    assert not is_blank_or_solid(before), "initial screen is blank"

    # In LVGL, button captions live on a child label node; tap its visible center.
    next_label = lvgl.find_widget(type="label", text="Next")
    lvgl.tap(next_label)

    # Locate the new heading after an immediate switch (for delayed transitions, loop until it appears).
    label = lvgl.find_widget(type="label", text_contains="Page 2")
    out_dir = os.environ.get("SIFLI_TEST_OUT_DIR", ".")
    after = lvgl.snapshot(save_as=os.path.join(out_dir, "page2.png"))
    assert region_diff(before, after, roi=label) > 0.02
```

Beyond tapping a button and taking a screenshot, the helper covers the other everyday UI checks as well (see `tools/lab/runner/suite_helpers/lvgl.py` and `lvgl_image.py` for parameter details):

- **More than single taps**: Double-taps, long-presses, swipes/drags with configurable duration and step count, simulated LVGL keypad events, and rotary-encoder steps are all supported. You can pass a queried widget directly to a tap call (it taps the widget's visible center automatically) instead of hard-coding pixel coordinates.
- **Widget queries only return what is actually on screen**: Filter widgets by type, text, or checked/focused state; items scrolled off-screen in a list are excluded automatically, while popups and keyboards floating on the top layer are included.
- **Full-screen or region screenshots**: Snapshots come back as standard image objects — save them as PNGs, check that the screen is not a solid blank color, verify that a specific region changed after an action, or measure similarity against a reference image. You can also read cumulative frame counts and live FPS, the active page, remaining heap memory, or run any serial command the example itself provides.

**Three things to keep in mind when writing cases:**

- **No manual rotation math**: Widget bounds and touch coordinates always use upright screen coordinates — the firmware handles display rotation internally. When widget text exceeds the 32-byte inline limit, exact `text="..."` lookup still matches the full string via length and hash, whereas substring or regex filters only see the inline prefix.
- **Crashes fail on the spot**: As soon as an assertion failure, hardware fault, or watchdog reset appears on the console, the test fails immediately instead of waiting out the full timeout.
- **Release the wake lock when testing sleep**: To prevent idle sleep from shutting down the UART and timing out subsequent test commands, turning on the test switch blocks deep sleep by default. If a test case specifically verifies sleep behaviour, run `lvgl.run_cmd("ui_input pm 0")` first to release it. (Paired two-board runs have no single `lvgl` fixture; import `LvglSession` from `lab.runner.suite_helpers.lvgl` and wrap the target role with `LvglSession(dut["<role>"])` instead.)

### Logic analyzer (`logic_analyzer`) {#logic-analyzer}

A logic analyzer wired to the DUT is another testbed-level host capability: the agent owns
the analyzer and runs `sigrok-cli`, and the suite only asks for a capture. The suite never
starts `sigrok-cli` itself, so the runner may sit on another machine.

**Bench wiring.** Connect the probe to the signal under test. For the Kingst LA2016, keep
KingstVIS closed while the agent uses the device: a running vendor tool makes `arm` answer
`409 busy` unless `allow_kingstvis` is set. The agent needs `sigrok-cli` 0.8.0-git or newer
(0.7.x has no `kingst-la2016` driver) and libsigrok 0.6.0-git.

**Firmware.** libsigrok loads the device's FX2LP firmware and FPGA bitstream from a directory.
The agent searches, in order:

1. `firmware_dir` in the `la:` block;
2. the `SIGROK_FIRMWARE_DIR` environment variable;
3. `%LOCALAPPDATA%\sigrok-firmware`, then `%APPDATA%\sigrok-firmware` (Windows).

For the LA2016 it needs `kingst-la-01a2.fw` and `kingst-la2016-fpga.bitstream`. Extract them
once from a Linux KingstVIS package with sigrok-util's `sigrok-fwextract-kingst-la2016`, and
put them in a directory the agent can read.

*Windows note:* a tool launched from the Claude desktop app sees a private `%LOCALAPPDATA%`,
so a folder it creates under `AppData` is invisible in Explorer and disappears with the app.
Put the firmware in a normal path (for example `C:\Users\<you>\sigrok-firmware`) and point
the binding at it with `firmware_dir`; do not rely on the `AppData` fallback.

**The binding.** Declare it as a connection on the DUT's testbed:

```yaml
connections:
  - fixture: logic_analyzer     # bare, no :capability
    la:
      driver: kingst-la2016
      conn: "2.5"               # the bus/address sigrok-cli --scan reports
      firmware_dir: C:\Users\me\sigrok-firmware
      samplerate: 48000000      # default; a capture may override it
```

An `la:` block at testbed level, an unknown key, or a channel name that is not an identifier
is refused when the binding loads. `conn` pins one analyzer when several are attached.

**The suite.** Declare the fixture and arm a capture around the action; the result is read
after the block:

```python
def test_pwm_output(logic_analyzer):
    with logic_analyzer.capture(channels=["CH0"], samplerate=1_000_000,
                                trigger={"CH0": "rising"}, time_s=0.01) as cap:
        pass
    assert cap.channels["CH0"].edges > 10, cap.summary
```

`capture()` arms on entry and waits on exit; an exception inside the block stops the capture
and is re-raised unchanged. `arm()` / `wait()` / `stop()` are available when the action must
happen outside the block. `decode=` (or `logic_analyzer.decode(capture, stack)`) runs sigrok
protocol decoders, and `cap.read_artifact("npz")` / `cap.save_artifact(name, path)` fetch the
stored capture without materializing samples in the runner.

**Opening a capture in a waveform viewer.** Two files, because the viewers people use read
different formats and neither reads the other's:

```python
cap.save_kvdat("pwm.kvdat")   # Kingst VIS -- its Open dialog only lists *.kvdat/*.kvset
cap.save_srzip("pwm.sr")      # PulseView -- sigrok's srzip session file
```

Both are written on the runner from the captured edges and the level each channel started at,
so the waveform, its timing and its starting phase are preserved. `.kvdat` comes straight from
the edges; the srzip format is one bit per channel per sample, so writing it allocates that
buffer (about 28 MB for a 14 M-sample, 12-channel capture), which is seconds, not minutes.
Channel labels come from the binding's `la.channels` map (`CH0: USB_DP`), which the agent
reports with the capabilities, so the viewer shows the probed signal name; a channel the
binding does not name keeps its `CH<n>`. That map is inside the `la:` block of the DUT's own
connection -- it names the DUT's signals, not the lab's inventory, and the runner holds no
board assignment. The time axis starts at sample 0 in both files, which is where sigrok's
capture starts.

`save_kvdat` records the levels in the file's per-channel blocks; `save_srzip` packs one bit
per channel per sample (`unitsize` grows past 8 channels). Neither is a lossy copy: reading
either one back reproduces the capture's edges and levels exactly, and the `.kvdat` data
section (header and channel blocks) was checked byte for byte against captures Kingst VIS
itself saved.

**Trigger semantics.** `trigger={"CH0": "rising"}` is passed to the analyzer, but
`cap.trigger_armed` only says the request carried a trigger: sigrok-cli and the Kingst driver
produce the same output whether the trigger fires or never fires. A suite that needs to know
the event happened must check the captured waveform itself.

**Failure semantics.** The fixture raises, never skips. No device, missing firmware or an
older agent is `LogicAnalyzerUnavailable`; a channel or rate the device lacks is
`LogicAnalyzerCapability`; a second capture while one is armed is `LogicAnalyzerBusy`; an
expired wait is `LogicAnalyzerTimeout`. The agent keeps artifacts for `retention_days`
(default 7).

**Full contract.** The routes, error codes, client API and backend boundary are in the
logic-analyzer design record kept with the implementation,
`docs/design/wip/logic-analyzer-fixture.md` (a working document, not part of the published
docs).

### Negative verification: do it before submitting

An over-permissive test case also passes on a working device, so "it is green on
the board" is not evidence that the assertions are right. Before submitting,
verify in the other direction and answer one question: **what broken behaviour
would still let this case pass?** If you can answer, the assertion is too weak.

`console` cases can do this entirely offline, without occupying a board: feed
synthetic transcripts to the real `ConsoleMatcher` and confirm the cases that
should fail do fail. Cover all four defects -- first, middle or last occurrence
missing content, and out-of-order output.

**The multi-occurrence trap**: `ordered` does not bind entries to the *same*
occurrence. A later entry only has to find its text after the cursor, so when an
earlier occurrence is missing content it borrows that text from the next one.
For example, splitting a report into `CPU Usage:` + `run_time` + `tidle` groups
still passes when the first report printed only its title and the second is
complete: `run_time` and `tidle` are taken from the second. To assert that one
occurrence is complete, anchor it inside a single match (e.g. use the boot
banner as the only anchor and `(?!...).` to forbid crossing the next title), or
switch to `pytest` and split the transcript into blocks -- usually more readable.

For `pytest` / `unity` cases, deliberately break one expectation (or make the
command fail) once and confirm the run goes `FAIL`, then put it back.

Before submitting:

- [ ] the normal path passes on a real board (or the intended carrier)
- [ ] at least one "feature is broken" input was tried, and the case did fail
- [ ] multi-occurrence assertions survive the first/middle/last-defect and shuffled matrices
- [ ] expected strings come from the actual `device.log`, not from source or README
- [ ] you can answer: what broken behaviour would still let this pass?

---

## 7. Writing On-Board Unity Unit Tests

For a project template, see `example/test/unit_test/`.

```c
/* One test case is just a function */
void test_lz4_roundtrip(void)
{
    TEST_ASSERT_EQUAL_INT(orig_len, LZ4_compress_default(src, dst, orig_len, cap));
}

/* See the Unity documentation for how assertions are written; a failure carries file:line */
```

**The registry is generated; do not write it by hand.** `src/SConscript` uses `test_registry.action(...)`
to read the `test_*.c` that **actually take part in this project's build**, and produces `unity_suites_gen.c`
(the `sifli_unity_cases[]` array — an ordinary array, not a linker section, so no linker script needs changing)
and a `.json` manifest of the same name.

So a test case declares only one thing: its definition. The suite name and the case name are derived by the rules below,
and you only need an extra line of hinting when the name you want differs from the derived one:

| You want | How to write it |
|---|---|
| suite name | Name the file `test_<suite>.c`; when the filename does not fit, write a line `suite: <name>` in the file |
| case name | The function name minus `test_<suite>_` (`test_lz4_roundtrip` → `roundtrip`); for another name, write a line `case: <name>` in the comment block above the function |

```c
/* Malformed input has no partial success: the parser must report NULL.
 *
 * case: malformed
 */
void test_cjson_malformed_returns_null(void)
```

The hint must be **on a line of its own** (`/* case: malformed */` also works), so that a
"case:" appearing in prose is not taken for a hint, and it applies only to the function directly below it.

**Platform gating is automatic too**: if a suite's module cannot compile on a given carrier, `SrcRemove` it in
`src/SConscript` and it disappears from the registry along with it — no more writing an `#if` in the registry.

Turn these on in `proj.conf`:

```
CONFIG_RT_USING_UNITY=y
CONFIG_USING_TEST_FWK=y
```

Device-side commands: `unity_run [suite|case|suite.case]`, `unity_list`.

**Mind the EOL**: `rt_kprintf` expands `\n` into `\r\n`, `middleware/test_fwk` already handles that,
and the host-side parser tolerates both LF and CRLF.

### 7.1 Stubbing: CMock

> CMock itself and the `mock_*.c/h` generated artifacts came in with an earlier commit. The two
> example projects below are **not in this tree yet**, so the commands do not run — **landing
> progress is recorded only in section 11**. Until they land, see `middleware/test_fwk/mocks/README.md`
> for the generator and the existing mocks; the table records the intended shape.

When the branch you want to test cannot be reproduced on the bench ("erase failure", "write timeout", "ID mismatch"),
replace that dependency with a CMock-generated mock. Two intended example projects (not yet in this
tree) to copy the shape from:

| Project | What it stubs | Cases |
|---|---|---|
| `example/test/cmock_unit/` | middleware functions (`circular_buf_*`, `ipc_hw_*`) | 5 |
| `example/test/hal_mock/` | **HAL functions** (`HAL_QSPI_GET_SR`) | 3 |

```bash
# not implemented yet -- kept for the intended shape
sdk.py test run -T example/test/cmock_unit
sdk.py test run -T example/test/hal_mock
```

Both need a **board with a chip identity** (see 4.1), because the module under test includes `bf0_hal.h`.

**The mechanism is "do not compile the mocked implementation", not interception**: `SOC_QEMU` makes
`drivers/SConscript` skip the whole `drivers/` tree, the image contains no HAL implementation at all,
so the mock is the only definition of that symbol — no duplication, no weak symbols, no touching the ROM table.
(Skipping is the default: a project that declares `QEMU_HAL_DRIVER_ENABLED` takes the tree back out of
it — all of `drivers/` but `cmsis/`, see 7.2 — and `hal_mock` declares no such thing, so the paragraph above is its case.)

Three points that really do bite:

1. **The size of a mock.** CMock has no switch for "generate only these few functions"; it can only generate a whole header.
   `bf0_hal_mpi_ex.h` declares 593 APIs, the generated artifact is 588 KB, and the test case uses 1 of them.
   This is a deliberate trade-off (the generated artifacts are committed and never hand-edited), but be aware of it.
2. **`GlobalExpectCount` / `GlobalVerifyOrder` must be defined by the test project itself.** With
   `:enforce_strict_ordering` turned on, the generated mock only `extern`-declares and assigns them, and never defines them.
   The link error names only the symbol, which is easy to misread as a missing library.
3. **`_CallCount()` is not a call count**, it counts callback invocations, and under an ordinary `_ExpectAndReturn` it is always 0.
   To prove "it was called", rely on `_Verify()` consuming the expectations (call it in tearDown), plus
   `:fail_on_unexpected_calls`.

**Always do the reverse verification after writing one**: deliberately make a mock expectation mismatch, and the test case must FAIL.
Without that step you cannot prove the mock is really linked in — if what got linked is the real implementation, changing the mock would produce no reaction at all.

For the details (how the generator is run, how `:strippables` is written, why the chip identity must come from the board,
why the link-time closure is only 2 symbols), see `middleware/test_fwk/mocks/README.md`.

### 7.2 Running the Real HAL: Registers in RAM

7.1 replaces a HAL **function** with a mock and measures whoever calls it; this one goes the other way, compiling
the HAL **implementation** into the image and executing it. The first answers "what does the driver do when the
HAL reports this state", the second "are the words the driver writes to the peripheral right". Neither covers
the other: the second's assertion grain — the exact word written, the exact place a channel lands — is not
something a bench can give you.

**The mechanism**: SiFli's HAL is STM32-style — the handle's `Instance` is the register base, and every access in
the driver is written `hptc->Instance->FIELD`. So a test can declare a register block of its own and hand over its
address:

```c
static PTC_TypeDef g_ptc_regs;
g_ptc.Instance = &g_ptc_regs;
HAL_PTC_Enable(&g_ptc, 1);
TEST_ASSERT_EQUAL_HEX32(expected, g_ptc_regs.IER);
```

Every word the driver writes lands in that variable. **No linker script change, no reserved memory and no address
remapping** are involved: the block is an ordinary variable whose address the linker chooses, and the carrier's own
console at `0x40200000` is nowhere near it.

**Getting the HAL into the image**: `SOC_QEMU` makes `drivers/SConscript` skip the whole `drivers/` tree,
so running the real HAL in a carrier image means the project has to narrow that skip. It does so by declaring a
switch of its own in `Kconfig.proj`:

```kconfig
config QEMU_HAL_DRIVER_ENABLED
    bool
    depends on SOC_QEMU
    default y
```

`drivers/SConscript` reads it and compiles the tree back out of the skip, by the SDK's own walk — all of
`drivers/` but `cmsis/`, whose chip bring-up does not compile on a carrier and whose `startup_bf0_hcpu.S`
would be a second `Reset_Handler` beside the carrier's own — **the project lists no files at all**, and the
objects land under `build_qemu_sf32lb52x_hcpu/sifli_sdk/drivers/<subdir>/` by the same rule every other SDK
module follows.
`example/test/hal_real/project/Kconfig.proj` holds those three lines.

**Why the project declares that switch, and the driver layer does not offer it**: it has to be promptless,
or it would appear in `menuconfig`, which it must not; but a promptless symbol **cannot** be assigned in a
configuration file — `check_no_promptless_assign` in `tools/kconfig/kconfig.py` (invoked with
`--handwritten-input-configs` from `tools/build/building.py:3185`) fails the build outright with

```
is assigned in a configuration file, but is not directly user-configurable (has no prompt)
```

Satisfying both at once leaves one route: the value has to come from a `default`, and that means the project
that wants it declares it — the arrangement `example/lcpu_rom/Kconfig.proj:6-8` uses for `ROM_ATTR`. The cost
is that every HAL-testing project copies those lines again; the benefit is that a project which does not
declare it **cannot see the symbol at all**, which is how `example/test/hal_mock` keeps its image free of any
HAL implementation so that its CMock mock stays the sole definition of a HAL symbol (see 7.1).

**What that costs**: the switch brings the whole of `drivers/hal` back, not the two modules a case touches — 68
of its 76 `.c` on `qemu_sf32lb52x` (the other 8 are excluded by the existing per-chip logic), all 68 compiling
with zero diagnostics and no unresolved symbol at the link. The cost is build time: a clean `-j8` build goes
from ~18–21 s to ~28–31 s. It does not mean the whole subtree reaches the image either: gcc sections each
function (`-ffunction-sections`) and the link discards what nothing reaches (`--gc-sections`), so 3 of the 68
keep any code at all, 1,118 bytes. Three things you would not guess without measuring:

- **The image comes out about 4 KB *smaller*** (`.text` 33,453 → 29,501 B): `bf0_hal.c:56` defines
  `__WEAK __aeabi_unwind_cpp_pr0`, and libgcc's unwind objects (`libunwind.o` + `pr-support.o` +
  `unwind-arm.o`, 4,039 B) existed only to satisfy that reference, so `bf0_hal.o` on the link line retires
  them. It is not a benefit this project asked for — on a real board `bf0_hal.o` is always linked.
- **`drivers/hal` registers no init entries at all** (no `INIT_*_EXPORT` anywhere in it), so the usual worry
  that "the kept init table drags things in" does not apply here.
- **What does reach in is the vector table**: `bf0_hal.c:575` defines a **strong** `NMI_Handler` while
  `drivers_qemu/startup_qemu.S:112` declares it weak, so on this carrier the HAL's handler takes the slot.
  That is a real behaviour change and the tests cannot see it — NMI never fires under mps2-an505.

**The limit**: only entries that **take `Instance` from the caller** can be driven this way. A HAL file that
reaches for a global `hwp_*` pointer (RCC, pinmux, AON) has no handle to point anywhere, and needs a different
mechanism.

```bash
sdk.py test run -T example/test/hal_real     # no hardware, no Lab Agent, no binding
```

The project's two suites (`ptc`, `crc`) share one image and the host dispatches by suite name — the same rule as
section 6.

**What it establishes**: the driver's decision logic and its register choreography — which bits a value goes to,
which block a channel lands in, whether the table's constants are right, which word a polling pass writes. The
values written are readable afterwards, so a case asserts the **exact word** instead of inferring it from behaviour.

**What it does not establish** (these matter more than the lines above, and each case says so in its own header):

- **Timing, handshakes, interrupts, DMA completion: none of it.** A polling path is testable only because the test
  can **write the status bit beforehand**: that is what `test_crc.c` does with `CRC_SR_DONE`, and the wait loop in
  `HAL_CRC_Accumulate` reads back exactly what the test put there. The other way round, a driver that **polled the
  wrong bit, or never exited**, cannot be caught here.
- **RAM cannot tell a write-1-to-clear register from a plain one.** `ICR |= 1 << channel` clears an interrupt flag
  on silicon and merely sets a bit in RAM. That case therefore pins the **store** itself, not its effect.

**Three things the first run turned up** (they all cost time):

1. **`setUp`/`tearDown` is one pair per image, not one per suite.** Unity reaches the pair by name from
   `UnityDefaultTestRun()`, and `middleware/test_fwk/sifli_unity_runner.c` defines it `RT_WEAK` so a project can
   replace it — two suites in one image each defining it is two strong definitions, and the link stops:

   ```
   test_ptc.c:100: multiple definition of `setUp';
   test_crc.c:56: first defined here
   ```

   So the pair lives in `src/unity_main.c` (which already owns the other image-wide concern, autorun), and it calls
   the `*_fixture_reset()` each suite exports, with the registers staying private to their own file.

2. **`HAL_PTC_Enable()` without `HAL_PTC_Init()` writes to address 0, and says nothing.** `Chn` is derived by `Init`
   alone (`(PTC_ChnTypeDef *)&Instance->TCR1 + Channel`), and `Enable` never derives it; with `Init` left out the
   handle still holds the NULL `setUp` memsets into it, so `hptc->Chn->TCR = ...` lands at 0 — which on this carrier
   is **real memory** (`0x0` is an alias of `0x10000000`), not a fault. The assertion then reads zeros out of a
   register nothing wrote, and a case can pass **vacuously**: asserting "RCR stays 0" while the driver under test is
   writing to 0. The arrange step is part of the test.

3. **This carrier's shell prompt has no slash, so the host default could not match it and every instance
   burned its whole `timeout`.** `finsh` spells the prompt `"msh " + cwd + ">"`, and the cwd only appears
   when `RT_USING_DFS && DFS_USING_WORKDIR` is on — which the QEMU board's `board.conf` turns off, so what
   gets printed is `msh >` while the default was pinned to the cwd spelling and could never match. The symptom
   reads as "a slow device": the command does not go out until the timeout expires, which does not look like a
   pattern that never matched. Measured on this project: 132.5 s per instance → 13.8 s, run total 265 s → 27 s.
   The fix went into the framework, not the test case: `DEFAULT_PROMPT` in `tools/lab/runner/harness/unity.py`
   now accepts `msh [^>\n]*>`, which takes both spellings (`msh ` alone, or a `>` further down the log, does
   not), so this project needs no `harness_config.prompt` at all — that is a property of one carrier and does
   not belong in a test case file.

One thing worth knowing, though it is not about this section's mechanism: `HAL_PTC_GetData` in
`drivers/Include/bf0_hal_ptc.h` used to be spelled `(*(hptc->Chn->TDR))`, while `PTC_ChnTypeDef.TDR` is a plain
`__IO uint32_t`, so expanding it **could not compile**. Nothing in the SDK ever expanded it, which is how it
survived; `hal_real` is the first thing to — the last case in `test_ptc.c`, which reads a register back through
the HAL, is what turned it up, and the header has since been fixed (the stray `*` gone, with a comment naming the
project that found it). The case stays: it is the only one in the file that reads a register **through** the HAL
rather than writing one, and breaking the macro again would take it out.

The full account of the mechanism and its limits is in the project's own file headers: `testcase.yaml` (the whole
idea), `project/Kconfig.proj` (why the switch is the project's to declare), and `src/test_ptc.c` /
`src/test_crc.c` (what each case establishes and what it does not).

### 7.3 Unit Testing Practice Guide

When testing module A with module B replaced by a mock, the hard part in this SDK is usually not CMock but
the build: in Kconfig/SConscript, one switch often decides both "B's headers are on the include path" and
"B's `.c` files are compiled". Turn it on and B is in the image, leaving no room for the mock; turn it off
and B's headers cannot be found either.

**The principle is to separate the three concerns and let the test project declare them explicitly**,
instead of letting B's Kconfig decide the test build indirectly:

| What the test build needs | Decided by | Mechanism |
|---|---|---|
| Which headers are visible | the test project | `DefineGroup(..., src=[], CPPPATH=[...])` |
| Which implementations are compiled | the test project | list A's `.c` and the mock explicitly; never list B's `.c` |
| Which configuration macros are visible | the test project / the carrier | define only the macros the headers need; otherwise use `STUB_<B>` |

`DefineGroup()` appends `CPPPATH` to the shared environment even when `src=[]`
(`tools/build/building.py`), so "headers only, no implementation" is already possible and needs no change to B.

#### Test project skeleton

```
example/test/<A>/
  project/
    proj.conf          # B's Kconfig stays off (except carrier dependencies such as HAL)
    Kconfig.proj       # declare a promptless STUB_<B> when needed
  src/
    SConscript
    test_a.c
  mocks/               # generated once, checked in, never hand-edited
    mock_b.c
    mock_b.h
    cmock_config.yml
```

```python
# example/test/<A>/src/SConscript
import os
from building import *

cwd = GetCurrentDir()
SIFLI_SDK = os.getenv('SIFLI_SDK')

src = [
    os.path.join(SIFLI_SDK, 'middleware/<A>/<a>.c'),  # A: named explicitly
    'test_a.c',
    os.path.join(cwd, '../mocks/mock_b.c'),           # the mock
    # B's .c files are not listed
]

CPPPATH = [
    cwd,
    os.path.join(SIFLI_SDK, 'middleware/<A>/include'),
    os.path.join(SIFLI_SDK, 'middleware/<B>/include'),  # independent of whether B is enabled
    os.path.join(cwd, '../mocks'),
]

group = DefineGroup('test_<A>', src, depend=['USING_TEST_FWK'], CPPPATH=CPPPATH)
```

#### By the shape of B

| Shape of B | What to do | Change B? |
|---|---|---|
| Standalone middleware with self-contained public headers | add B's `CPPPATH` in the test project; keep B's Kconfig off | no |
| A and B in the same SConscript/directory (e.g. `middleware/ipc_queue/common`) | do not invoke that SConscript; name A's `.c` in the test project, add the directory's include, leave B's `.c` out | no |
| B's public header depends on `USING_<B>` macros | keep B enabled, but its SConscript clears `src` and keeps `CPPPATH` under `GetDepend('STUB_<B>')`; the test project declares `config STUB_<B>` / `default y` in `Kconfig.proj` | yes (one line) |
| HAL / a whole subsystem | use the QEMU carrier: `SOC_QEMU` skips the whole tree and the carrier supplies includes and chip macros (see 4.1 and 7.1); the mock is the symbol's only definition | no |
| Real board with B in bring-up (clock/UART/MPI) | **do not stub**: without B the board will not boot. Put the case on QEMU, or move B behind a replaceable interface (see section 11) | architecture change |

For the same-SConscript case, **do not use `SrcRemove` to edit someone else's group**: groups are global, and
another SConscript may add it back; the test project compiling only the sources it names is the controllable
approach.

`STUB_<B>` has to be promptless: a promptless symbol cannot be assigned in `proj.conf`, or the build fails at
`check_no_promptless_assign`; its value can only come from `default`, so every test project that wants it must
declare it. `QEMU_HAL_DRIVER_ENABLED` in `example/test/hal_real/project/Kconfig.proj` is that arrangement.

#### Where the mock lives

- **By default, the test project's own `mocks/`**: the expectations encode "how A's test believes B is called",
  not B's contract; putting it in B's group would also compile it into production firmware when B is enabled.
- **When several test projects share it**, promote it to `middleware/test_fwk/mocks/` — the existing
  `mock_circular_buf`, `mock_ipc_hw` and `mock_bf0_hal_*` live there.
- Generated files are checked in and never hand-edited; commit `cmock_config.yml` and the generation command
  with them. See `middleware/test_fwk/mocks/README.md` for generation, `:strippables` and the size trade-off.
- `setUp()` calls `mock_b_Init()`; `tearDown()` calls `mock_b_Verify()` / `mock_b_Destroy()`. With
  `:enforce_strict_ordering`, the test project defines `GlobalExpectCount` / `GlobalVerifyOrder` (the generated
  mock only declares them `extern`), and `_CallCount()` is not the call count — see 7.1.

#### Verification: prove B is not linked in

Check the symbols after a build:

```bash
arm-none-eabi-nm -C build_<board>/main.elf | grep -E ' <b_symbol>| mock_b'
```

The expectation is that none of B's real functions are present and the mock's symbols are the only definitions.
Then reverse-verify: deliberately break one expectation and the case must `FAIL` — if the real implementation
were linked, changing the mock would have no effect. See the end of section 6 for the general requirement.

If B is still pulled into the global build by another group or dependency, "turn B's Kconfig off" is not enough:
only `STUB_<B>` (so it compiles no sources) or a carrier-wide tree skip will do; `nm` is the final judge.

#### Long-term conventions

So that "any of these shapes" stops being a problem, define the module boundary like this:

1. every module exposes its own `include/`, and its public headers do not depend on its own Kconfig;
2. split SConscript groups by module; do not use `depend=[]` to bind A and B into one group
   (`middleware/ipc_queue/common` is the counterexample: `ipc_queue.c` and `circular_buf.c` are in one group
   with `depend=[]`);
3. test projects always use an explicit source list, never "enable B's Kconfig and then remove it".

Most modules then fall into the first row; only the HAL/platform-related minority needs a carrier or `STUB_<B>`.

---

## 8. The binding File: Describing a Lab (the hardware team's)

**This file is usually not one you write.** It describes which boards are plugged into that machine, with
their serial ports and wiring — that is the job of whoever maintains the lab. A user only needs to know two
things: that it exists, and that **the `platform` names in it have to match what `-p` is given**; if you
would rather not touch it, just run with `-p` (see section 3).

```yaml
testbed:
  - id: sf32lb52-lcd_n16r8_01
    platform: sf32lb52-lcd_n16r8      # must correspond to customer/boards/<name>
    runner: local                     # which Lab Agent holds it
    console:
      port: COM13
      # baud defaults to 1000000, the SDK console's baud rate
    connections:                       # corresponds to the testcase's harness_config.fixture
      - fixture: spi_nor_flash:spi1
        pinmap:
          - {pin: PA00, signal: CS}
      - fixture: bt_peer:ble           # an instrument, not a testbed: see section 6
        console: {port: COM9, baud: 1000000}
```

**Two boards wired to each other are declared in a top-level `pairs:` list.** The pair is a hardware fact, so it lives
here and not in the testcase; it is unordered — the agent matches its members to the case's roles by platform — and
`link` is a note for a human (no code drives hardware from it):

```yaml
pairs:
  - id: i2c_pair_01
    members: [sf32lb52-lcd_52d_01, sf32lb52-lcd_a128r16_01]
    link: {bus: i2c, signals: [SCL: PA41, SDA: PA42, GND]}
```

A pair has exactly two members, both on the same runner, and a board may belong to only one pair.

**What a board can do is not written here.** `depends_on` matches **the board's own declaration** —
`customer/boards/<board>/<core>/features.yaml`, which says which bus instances this board has
(`spi1`, `i2c2`; an empty list is a legal declaration too, which is what the QEMU carrier has). The binding only says
**what is connected to what**. Writing the same fact in two places is exactly how the two come to contradict each other.

```yaml
# testcase.yaml: what it wants
    depends_on: [spi]                  # “there must be an spi” — not which bus
    harness_config:
      fixture: spi_nor_flash           # “a NOR flash is attached to the board” — not where it is attached
```

The test case writes a **type name**, the board writes **instance names**, and a type match accepts any instance of that type;
writing an instance name (`depends_on: [spi2]`, `fixture: spi_nor_flash:spi2`) anchors it exactly.
Both axes use the same rule — because which bus has what attached to it is the board's business, and the test case's own code
(`BSP_USING_SPI1` and the like) has already settled it.

**Same-named fixture = equivalent**: when several testbeds offer the same fixture, a test case must reach the same conclusion whichever of them it lands on.
If two boards do not satisfy that, they should not declare the same fixture.

The Lab Agent's own settings (probe serial numbers, flashing method) are written in this file too;
the agent reads all of it, and no part of it reaches the SDK side:

```yaml
    jlink:
      # device: SF32LB52X_NOR     # if absent, read from customer/boards/<platform>/hcpu/rtconfig.py
      serial: "59605049"          # use -SelectEmuBySN to pick when there are several probes
      # wdt_script: tools/segger/halt_all_cpu_and_disable_all_wdt_56x.jlink
    flash:
      method: jlink               # jlink (probe) | sftool (UART)
    reset:
      method: jlink               # jlink (probe, default) | sftool (UART reset) | auto (the download brings it up) | manual (a person may press the button)
```

### 8.1 Field Quick Reference

**If you are the one writing this file (you are the hardware team, say), only two things must be right**:
`id` and `platform`. The rest is either the agent's own, or makes no difference to behaviour when read — the
table marks which, so copying it will not go wrong.

**A user's only correspondence is one line**: the name you give to `-p` has to equal some testbed's
`platform`.

| Key | Who reads it | Notes |
|---|---|---|
| `testbed[].id` | agent | The testbed's identifier within this run. It must not repeat within one file |
| `testbed[].platform` | **agent** | **Decides whether a test case can land on this board.** Must match the `-p` value **exactly**; the framework never adds a core suffix here. Convention: use the board name without a core suffix in both places (`-p sf32lb52-lcd_a128r16`) — only the build directory gets `_hcpu` appended. If you do include a suffix, include it in both places (`-p <board>_hcpu` and `platform: <board>_hcpu`) |
| `testbed[].console` | **agent** | `{port, baud, dtr, rts}`. `port` accepts Windows `COM*`, macOS `/dev/cu.*`, Linux `/dev/tty*`, or a USB serial number; `baud` defaults to 1000000 (the SDK console is fixed at 1 Mbaud); `dtr` and `rts` both default to `false` so opening a single-USB board's serial port does not accidentally reset it or drop it into download mode |
| `testbed[].consoles[]` | **agent** | `{name, port, baud}`: the same DUT's extra consoles, named by role (`lcpu`, `acpu`), not by UART instance. `dut` is reserved, and one physical port carries one stream. A pytest case asks for one with `consoles:` and reads it through `dut.stream(name)`; see section 6 |
| `testbed[].connections[].fixture` | agent | **Only consulted when a test case writes `harness_config.fixture`**. Write `name`, or `name:param` (`spi_nor_flash:spi2`) to anchor it exactly |
| `testbed[].connections[].pinmap` | none | Records how the wiring is done (which pin is CS/CLK). **No code consumes it yet**; writing it is for the hardware team to check the wiring against |
| `testbed[].connections[].mux` | agent (validation only) | Of the form `mux_01.channel.3`; used only to check that the mux it references really is declared under `muxes:` |
| `testbed[].muxes[]` | agent (`id` only) | Declares out-of-band switches (a relay and the like). Only `id` is read (for `connections[].mux` to reference); `type` / `channel_num` / `runner` are read by no code yet, and are kept for the fixture driver that will drive a relay later |
| `testbed[].runner` | agent (reporting only) | Which Lab Agent holds this testbed. It is reported in `/testbeds`, **but takes no part in the allocation decision** |
| `testbed[].jlink` / `flash` / `reset` | **agent only** | Probe, flashing, reset. The SDK side never sees this file — **so a probe serial number in it is not a mistake**; it is the agent's own configuration |
| `pairs[]` | **agent** | `{id, members, link}`. Exactly two members, both declared in `testbed:`, both on the same runner; a board may be in one pair. `link` is recorded only. Allocation matches the members to a paired case's roles |
| `agent:` (top level) | **agent only** | Machine-level settings (listen address, poll interval, buffer cap, probe path; when `jlink_exe` is omitted, standard SEGGER install locations on Windows, macOS, and Linux are searched alongside `PATH`). The legacy `runner:` key is still accepted. **The SDK side never reads them** |

> **One file, one reader**: `python tools/lab/agent/cli.py -c <f>` reads all of it — both the `testbed:`
> part and the machine-level `agent:` block (or legacy `runner:` block). So one file serves as both the
> lab's hardware map and that machine's Lab Agent config. **Do not commit real COM ports.**

The sub-keys of `jlink:` / `flash:` / `reset:` are in the annotated template
`tools/lab/agent/examples/lab.local.yaml` — that one is written for people to copy from.

### Four reset modes: `jlink` / `sftool` / `auto` / `manual`

`reset:` says more than who presses the button — it also says **whether anything vouches for the boot**:

| `reset.method` | who resets it | does the run stop and ask | `unity` without `autorun` |
|---|---|---|---|
| `jlink` (default) | the probe | no | ✅ |
| `sftool` | `sftool` (over the UART cable) | no | ✅ |
| `auto` | nobody — and nothing needs to: the download runs the new image, and that is the reset | no | ✅ |
| `manual` | nobody, **and nothing guarantees it** (a person may have to press the button) | yes, on a terminal | ❌ refused **before** the download |

`sftool` is for boards plugged in with a single USB serial cable (wired with DTR/RTS auto-download reset control) and no J-Link: Lab Agent calls `sftool` to reset the board over UART. Even when reset and console logs share the same serial port, the agent temporarily hands the port over and reopens it afterwards without losing buffered logs or your current read position.

`auto` and `manual` are both no-ops on the framework's side; the difference is the promise — **whether the
boot is bound to happen**. That promise is the only thing deciding whether an operator is asked and whether
a harness that writes to the device is allowed.

```yaml
    flash:
      method: sftool    # UART download on a probe-less bench
    reset:
      method: sftool    # single-USB UART bench (no J-Link): reset actively over UART via sftool
      # method: auto    # the download reliably brings the board up (a UART download ends by running the new image)
      # method: manual  # not guaranteed; somebody presses the button
```

**`auto` and `sftool` print nothing.** The `[reset]` line is addressed **to an operator** ("press reset, then Enter"),
and neither has an operator to address — `jlink` says nothing either.

#### `manual`: with a terminal it stops once for confirmation

```powershell
sdk.py test run ...        # run it in a terminal
```

After the console opens:

```
[reset] sf32lb52-lcd_a128r16_01 (sf32lb52-lcd_a128r16) has no probe.
        Press the board's RESET button if it has not already booted,
        then press Enter to run the test.
  continue? [Y/n]
```

**You most likely do not need to press it.** When a UART download (`flash.method: sftool`) finishes, the ROM jumps straight to the new image —
the board has already booted once. So pressing Enter is usually all it takes, and this prompt is only a fallback.
**If the board boots reliably after every download, set `reset.method` to `auto`; if you want the framework to reset it actively after the console opens, set it to `sftool`** — either way, nobody has to be asked.

Answering `n` (or Ctrl-D) records this test case as **skipped**, not failed — the case never ran,
and calling it broken would be an assertion with nothing behind it.

That Enter is not a formality: on a `manual` bench **nothing else can bring the board up**, so the press
*is* the reset. That is exactly why somebody standing there is what lets a harness which writes to the
device run here at all.

#### `manual` with nobody to ask (`--no-confirm`, or no terminal)

It does not block; it prints a single line of notice, and the window is the test case's own `timeout`
(60s by default):

```
[reset] sf32lb52-lcd_a128r16_01 (sf32lb52-lcd_a128r16) has no probe -
waiting for the board to boot; press its RESET button if nothing appears (60s)
```

Here the harnesses that write before they read are refused — that is, **`unity` without `autorun`** —
and the refusal lands **before** the download.

#### Why `unity` can run on this board

**Because it no longer writes a command.** With `autorun` off, `unity_run` is only valid once the shell is
up, and sending it too early loses it — the symptom is `no Unity summary line found` after the timeout is
exhausted, **which looks like broken firmware**. With autorun the firmware prints the results itself and the
host only reads, so that timing problem no longer exists.

**What actually has to be guarded against on this board is something else**: an autorun's results start from
**the first byte the board boots**, so that boot must happen **after the serial port is open**. Because the console
opens only after flashing finishes — and does not reset the board again on open by default — early boot output may already be gone by then. Set `reset.method` to `sftool` to trigger a fresh reset once the console is open (note that sharing one UART still briefly releases and reopens the port across `sftool` reset, so lines printed in the first milliseconds after reset can still be missed), or keep that "press reset if needed, then
Enter" confirmation as a fallback.

(With `autorun` off and back on the send-a-command path, the host first waits for the shell prompt in the
console output (default `msh [^>\n]*>`, which takes both `msh >` and `msh />`) — that is the positive signal
for "is it safe to send?". **Not "wait for the serial port to go quiet"**: the board is also quiet before it
has started booting, we tried it, "silence" was taken for "finished talking", and the command was lost just
the same. Not finding the prompt is not a failure: the command is sent anyway and the existing checks decide.)

#### Three things to watch

- **With no terminal, passing does not mean somebody pressed it.** A green light only means "the expected content appeared on the serial port after the console opened" —
  this boot may have come from the download, from opening the port (only when `dtr` or `rts` is explicitly enabled), or from a person. The framework cannot tell them apart, and does not pretend to.
  With a terminal, that Enter at least means somebody looked.
- **`wdt_script` cannot run**: the watchdog will not be disabled. If a test case runs long, the board may be reset by the watchdog partway through.
- **Pressing late pollutes the next test case**: press after the previous case has `release`d and the boot log lands in the buffer
  the next case has just opened — a probe reset does not have this problem.

Templates: `tools/lab/runner/examples/binding.local.yaml` (the hardware map)
and `tools/lab/agent/examples/lab.local.yaml` (the machine side, with an extra global `agent:` block; legacy `runner:` is still accepted).
**Do not commit real COM ports.**

---

## 9. Wiring It Into CI

Reports are produced by default, so there is no need to write `--report` in your script; the logs and the report are both in this run's timestamped directory,
and the `device.log` / `runner.log` you need to look at on every failure are collected along with the ordinary artifacts (`when: always`, otherwise you get nothing precisely when it fails).
`test list --json` can be used to generate the matrix (so board names are not hard-coded in the CI configuration).

**In CI, use `--report-dir` to pin the report to a fixed path** — once the directory carries a timestamp, the path `test-out/sifli.xml` no longer exists.
Logs still get a directory per run (artifact globs are recursive, so they are unaffected):

```yaml
test:
  script:
    - sdk.py test run -T example -p $PLATFORM --outdir test-out --report-dir test-out/reports
  artifacts:
    when: always
    reports:
      junit: test-out/reports/sifli.xml
    paths:
      - test-out/**/*.log
      - test-out/**/device.log
```

`--report-suffix` is for telling report filenames apart across parallel or repeated runs (the same as twister);
without it the report overwrites the file of the same name under `test-out/reports/` every time — that is deliberate, CI only cares about the last one.
`test-out/` is already in `.gitignore`.

(Only the hook is left in this change; no CI stage was enabled.)

---

## 10. Test Data and Credentials

**Test code lives in the same repository as the code under test** (one review has to be able to look at them together);
**test data that does not belong in git, and credentials, stay outside the repository**. There are two mechanisms, in different states -- do not mix them:

| Chain | Holds | Stored where | State |
|---|---|---|---|
| Credentials | AP ssid/password, tokens and other non-wiring values | runner-side `params.yaml` (outside the repo) | **P1 implemented, usable** |
| Assets | golden files, captures, waveforms | in-repo manifest + external content store | **P2 design only, not implemented** |

Both follow one rule: **a test case writes logical names only** (a fixture spec, a parameter key); the framework resolves the values and paths.

### 10.1 The credential chain (P1, implemented)

Three pieces of data, three responsibilities:

| Data | Written in | Written by | Secret |
|---|---|---|---|
| What this lab can offer | binding (outside the repo) | the lab | no |
| Which options a fixture type has, and where each comes from | `tools/lab/runner/fixture_types.yaml` | framework maintainers (reviewed with the code) | no |
| The actual AP parameters and secret values | `params.yaml` (outside the repo) | the lab / the user | `psk` and anything marked `secret` |

Only one type is parameterized today: `wifi_ap` (`ssid` is required; `security` is one of
`open`/`wpa2`/`wpa3`, default `wpa2`; `psk` is required when `security != open`, and is secret).
`wifi_peer` is the other Wi-Fi type, and it deliberately has no options: that instrument is a board
running `example/test/wifi_peer/`, so the test itself chooses the SSID and the passphrase
(`ap.start ssid=... key=...`) and nothing is taken from `params.yaml`.

**A binding declares capability only -- no ssid/psk**:

```yaml
# E:\code2\lab\sifli-lab.yaml (outside the repository)
testbed:
  - id: tb-52-wifi
    platform: sf32lb52-wlan-core_n16r16   # must match `sdk.py test run -p` exactly
    console: {port: COM8, baud: 1000000}
    connections:
      - fixture: wifi_ap:5g
```

Putting `ssid`/`psk` in a binding makes `binding check` fail; driver-private keys the contract does not
mention only warn. For a parameterized fixture, **the spec is an identity**: when a test asks for
`wifi_ap:5g`, the binding's connection spec must equal it exactly -- capability-subset matching is not used.
The protocol is now `PROTOCOL = 4`: `/allocate` takes `roles` and answers with `duts` keyed by role, and
`/release` takes the group name. Mixing a new SDK with an old agent (or the reverse) gets the allocation
request refused.

**Minimal example**:

```yaml
# example/<name>/testcase.yaml
tests:
  sta_connect:
    harness: pytest
    harness_config:
      fixture: wifi_ap:5g
    params:                                  # only values that do not belong to a fixture
      cloud.token: {required: true, secret: true}
      upload.timeout_s: 30                   # a scalar is a default
    timeout: 120
```

```yaml
# E:\code2\lab\params.yaml -- outside the repository, never committed
fixtures:
  "wifi_ap:5g":                              # the key is the spec exactly as the test wrote it; quote it because of the colon
    ssid: SiFli-Test-5G
    security: wpa2
    psk:
      value: "..."
      secret: true

params:                                      # same names as the testcase declaration, no params. prefix
  cloud.token:
    value: "..."
    secret: true
```

The `secret` flag on `fixtures` options is decided by the contract, so the file need not repeat it;
`params` keys have no contract, so the file declares `secret` itself. When CI supplies a value through
the environment, `secret: true` must still be in the testcase declaration -- otherwise the value is
neither redacted nor subject to the loopback guard.

On the pytest side:

```python
def test_connect(dut):
    ap = dut.fixture_options("wifi_ap:5g")     # only the options this instance needs
    if ap["security"] == "open":
        dut.send_line(f'wifi join "{ap["ssid"]}"')
    else:
        dut.send_line(f'wifi join "{ap["ssid"]}" "{ap["psk"]}"')


def test_upload(dut, params):
    timeout = params["upload.timeout_s"]       # declared params keep their declared names
```

When `security: open`, `psk` is absent from the returned mapping (the conditional requirement does not
hold). A misspelled spec raises "unknown fixture"; a misspelled option is a `KeyError`, never a silent `None`.

**File discovery order** (the first file that exists wins):

1. `--params-file <path>`
2. `SIFLI_TEST_PARAMS_FILE`
3. `%USERPROFILE%\.sifli\test-params.yaml` (Windows) / `~/.sifli/test-params.yaml` (POSIX)

**Per-key precedence** (highest first):

1. `--param KEY=VALUE` (for debugging; it lands in shell history)
2. `SIFLI_TEST_PARAM_<KEY>` (upper case, non-alphanumerics become `_`)
3. `params.yaml`
4. the default in the testcase or the contract

Keys are flattened first: `fixtures.wifi_ap:5g.psk` becomes `SIFLI_TEST_PARAM_FIXTURES_WIFI_AP_5G_PSK`.
`:` also becomes `_`, so `wifi_ap:5g` and `wifi_ap_5g` collide; a collision is an error, not a guess.

Put the file's location in your own shell profile, **not** in the repository's `export.ps1`:

```powershell
$env:SIFLI_TEST_PARAMS_FILE = 'E:\code2\lab\params.yaml'
```

**Commands (none of them contact an agent)**:

```bash
# Is the configuration complete? Before any build; prints key names and sources, never values.
sdk.py test params check -T example --params-file E:/code2/lab/params.yaml
sdk.py test params check -T example --case <id> --unused --json
# Has the binding put a params-sourced key into the wiring?
sdk.py test binding check --file E:/code2/lab/sifli-lab.yaml
# Planning uses the same resolution and the same loopback rule as a run.
sdk.py test plan -T example -p sf32lb52-wlan-core_n16r16 --params-file E:/code2/lab/params.yaml
```

- `params check` and `test plan` both accept `--agent-url` / `--params-file` / `--param`; `--agent-url`
  is used **only for the loopback decision**, and neither command contacts a Lab Agent.
  `binding check` takes its path from `--file` or `SIFLI_TEST_BINDING`; there is no default search.
- `params check` exits non-zero (10) on a missing `required` key, listing the missing keys, the files it
  searched and the per-key overrides that would supply them. It does **not** skip.
- `test list --json` gives each instance a `params` array of key names (fixture options expanded from the
  contract) and never a value -- so it works on a machine with no credentials.

**Redaction and known leak surfaces**:

Host-side artifacts (`device.log`, `runner.log`, `<fixture>.log`, `sifli.json`, `sifli.xml`) are redacted
in memory, including the failure path. Whenever any `secret` value is resolved, a plan fails unless the
agent URL's host is a loopback address (`127.0.0.1` / `::1` / `localhost`); only an explicit
`SIFLI_TEST_ALLOW_REMOTE_SECRETS=1` lets it through.

That does **not** mean a password appears nowhere. P1 has three known leak surfaces:

1. The test writes the psk to the DUT through `POST /testbed/{id}/console/write`, so it crosses the
   **unauthenticated** agent HTTP in clear text;
2. The psk stays in the agent's 4 MB in-memory console buffer until new output pushes it out or the agent restarts;
3. The DUT's wlan driver prints the password at debug level, so it enters the DUT-side log and the
   transcript the agent forwards; the forwarded copy on the host is redacted, the DUT's other log
   backends are not.

P1 is therefore intended for a local or trusted lab network only. Removing 1/2 needs P3 (assembling the
command on the agent side); removing the DUT's own logging in 3 needs the firmware to disable that log,
or the agent to redact at the source.

**Discovering fixture vocabulary and pre-checking a lab**:

- **The type catalogue** lives in the repository (`tools/lab/runner/fixture_types.yaml`) and answers
  "which names and capability tokens may I write":

  ```bash
  sdk.py test fixtures types
  ```

  Catalogue entries carry descriptions, capability vocabularies and option contracts only; they do
  **not** say how many devices a lab has -- the inventory belongs to the binding.
- **What this lab actually offers** (a parameterized fixture's spec must match exactly, so this is the
  authoritative answer):

  ```bash
  sdk.py test fixtures list --agent-url http://127.0.0.1:8760
  sdk.py test fixtures list --file E:/code2/lab/sifli-lab.yaml
  ```
- **Check the case against the lab before building**:

  ```bash
  sdk.py test plan -T example -p sf32lb52-wlan-core_n16r16 --check-fixtures
  ```

  A `harness_config.fixture` list means "all of these": one testbed must offer all of them.
  `skip` / `build_only` cases are not pre-checked. An unreachable agent or an incomplete response is
  an error, never "the lab has no such fixture".
- A case naming a type that is not in the catalogue gets a warning (labs may define their own types);
  `SIFLI_TEST_STRICT_FIXTURES=1` upgrades it. Unknown capability tokens of a known type also warn
  without blocking.

### 10.2 The asset chain (P2, design only, not implemented)

> Large vectors (golden files, captures, waveforms) are designed as: **a manifest in the repository, the
> bytes in an external content store**, with a local `sha256`-addressed directory serving as both cache
> and verification basis. A fixture expresses capability only (what is wired on this board); it does not
> carry data.
>
> **P2 is not implemented**: `assets:` in `testcase.yaml`, `tools/lab/runner/assets.yaml`, the pytest
> `asset("name")` fixture and `sdk.py test assets list|fetch|verify|add` are all unavailable today
> (`assets:` is rejected by the schema). Storage layout, sensitive vectors and verification rules are in
> [`docs/design/test_data_and_secrets.md`](../../../../docs/design/test_data_and_secrets.md) section 8.
> No acceptance case needs a vector at present.

**Do not commit large vectors to git**: git history only grows, and a 200 MB file committed once
stays in **every** clone forever, and deleting it afterwards does not help.

---

## 11. Known Limitations and Troubleshooting

**Not implemented**

| Item | State |
|---|---|
| `harness: shell` | raises an explicit error, will not spin silently |
| `backends/pc_sim.py` | stub (the `pc` simulator is still at the design stage) |
| Multi-device scheduling (requirement 4) | the schema and the plugin interface support it; the actual scheduling is not done |
| Relay / power control | `transport/relay.py` has only the interface and raises `RelayNotAvailable` |
| `backends/qemu.py` | **implemented**: the QEMU carrier can run console/unity/pytest, see section 4 |
| CMock stubbing cases | **delivered on a follow-up branch; not in this tree yet**, so the commands do not run — see 7.1 and `middleware/test_fwk/mocks/README.md` |
| Real-HAL cases | **delivered**: `example/test/hal_real/` with two instances (`hal_real.ptc`, `hal_real.crc`), `sdk.py test run -T example/test/hal_real`, see section 7.2 |
| Per-instance `build.log` | **implemented**: compiler output goes to disk instead of flooding the console |
| Test parameters and the credential chain (`params:` / fixture contract / `params.yaml`) | **implemented (P1)**: `params check`, `binding check`, pytest's `params` and `dut.fixture_options`, see section 10 |
| Asset chain (`assets:` / `assets.yaml` / `asset()` / `test assets`) | **not implemented (P2)**: design in [`docs/design/test_data_and_secrets.md`](../../../../docs/design/test_data_and_secrets.md) section 8 |
| Agent-side secret execution, agent authentication | **not implemented (P3)**: P1's psk still crosses unauthenticated agent HTTP in clear text, see section 10 |

**Troubleshooting**

- `Cannot reach the Lab Agent` → terminal A was not started, or `--agent-url` is wrong.
- `every testbed matching the request is busy` → somebody is holding it; the Lab Agent's own
  `python tools/lab/agent/cli.py -c <cfg> --list` marks which testbeds are busy.
- `missing fixture(s) [...] (testbed offers: ...)` → this lab does not have what the test case needs;
  both sides are listed in the message, so compare them directly.
- A build failure is recorded as an ERROR for that test case and does **not** abort the whole round — so one round shows you every problem at once.
  **`at build` is that case**: the `stage` field in the terminal and in the artifacts tells you directly which stage failed (`plan`/`build`/`open`/`run`/`close`),
  with no guessing. The compiler's own words are in **`build.log`** in the same directory (the failure message points at it too).
- The serial port will not open: the Lab Agent side reports the port as occupied — check whether another terminal tool is connected to the same board.
- Seeing `console: N bytes retained, M trimmed from the head` in a log → the serial output exceeded the backend's 4 MB
  retention window and **the head was cut off**. This line appears only in the header of the instance `runner.log`; do not treat a trimmed `device.log` as the whole thing.

**Two things you must remember**

Written at the **start of section 5**; this is just the reminder: copy the expected strings out of
the real output instead of deriving them from the source, and do not stub a dependency that is part
of board bring-up (clock, UART, MPI, the whole HAL) — without it the board will not boot.
