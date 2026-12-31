---
name: sifli-board-debug
description: Debug SiFli SDK firmware on real hardware - capture serial console, flash/reset boards, connect J-Link probes for registers/memory/halt/reset, and run ad-hoc on-board experiments. Use when asked to look at a live board, COM port, SifliTrace/Sifli_Trace, console log, J-Link/SWD probe, read registers or memory, reset the target, or verify a fix on hardware. Not for crash-dump analysis (use sifli-crash-dump-triage).
---

# SiFli Board Debug

Workflow and traps for live-board work.

**CLI reference (source of truth):** `sdk.py debug --help`,
`sdk.py debug <cmd> --help`, and
`docs/source/en/app_development/sdk_cli/debug.md` (zh_CN:
`docs/source/zh_CN/app_development/sdk_cli/debug.md`). That document owns all
command options, defaults, modes and exit codes; this skill only adds workflow
and traps, and does not restate them.

## 1. Find the wiring first

- `sdk.py debug ports` lists serial ports on this machine.
- `sdk.py debug binding --file <lab.yaml>` shows each testbed's console
  port and baud (`--open` checks the port can be opened).
- Local bench config lives in the lab/binding file (default
  `~/.sifli/lab/lab.yaml`): console port/baud, `flash.method`,
  `reset.method`, and any `jlink` block.
- When a Lab Agent owns the bench, prefer `--agent-url`; it owns the port and
  the debug lease. Never hardcode COM port, baud or pin numbers.
- Details for these commands: `debug.md` (`debug ports`, `debug binding`,
  remote mode).

## 2. Pick the tool

| Goal | Tool |
| --- | --- |
| Capture a console | `sdk.py debug console <PORT> --baud <baud> --no-dtr --no-rts --timestamp --out <file> --seconds <n>` |
| Send shell commands | same command with `--send "..."` (`--delay` is time-based, not output-triggered) |
| Flash | build with `sdk.py build --board=<board>`, then follow the bench's `flash.method`: `sdk.py flash -t uart -p <PORT>` (UART) or `sdk.py flash -t jlink` (J-Link) |
| Inspect via J-Link | `sdk.py debug probe` (section 3) |
| Long capture | run the console command in the background, then filter/summarize its output file |

Close your console capture before flashing; only one client can own the port.
The `--baud`, `--dtr` and `--rts` options are local only; with `--agent-url`
the binding supplies the baud and those options are refused.
`sdk.py flash` is also local-only; when a Lab Agent owns the bench, flash
through the agent's workflow (for example `sdk.py test run`) instead of passing
a local port.
Debug console/probe commands keep their lease after exit (`sdk.py ppk` and
`sdk.py la` share the same `~/.sifli/debug-leases.json`; see
`sifli-instruments`); release it with
`sdk.py debug release --agent-url <URL> --testbed-id <ID>` before handing the
bench to a test run.
Command details: `debug.md` (`debug console`, `debug probe`),
`docs/source/en/app_development/sdk_cli/flash.md`,
`docs/source/en/app_development/sdk_cli/run.md`, and `sdk.py flash --help`.

## 3. J-Link probe

- `sdk.py debug probe --list` enumerates probes; it needs no device or lease.
- `sdk.py debug probe --device <JLINK_DEVICE> --connect` connects. `JLINK_DEVICE`
  is the board's `JLINK_DEVICE` from its `rtconfig.py` (e.g. `SF32LB52X_NAND`,
  `SF32LB57X_NOR`, `SF32LB58X`), not always just the SoC series; see `--help`
  for speed, probe serial and J-Link executable selection.
- Read-only inspection: `--connect`, `--regs`, `--read ADDR:LEN`. Use `--halt`
  first when the memory/register snapshot must be consistent.
- `--halt`, `--reset` and `--script FILE` change target state. Confirm with the
  user first on a shared bench; with `--agent-url`, `--halt`/`--reset` also
  require `--allow-destructive`, while `--script` is local-only and always
  refused remotely.
- Local vs remote restrictions (for example remote `--script` and
  `--halt --reset`) are documented in `debug.md` (remote mode section); do not
  retry a rejected combination.
- A target already in deep sleep may refuse both `--connect` and `--reset`;
  see the deep-sleep trap in section 4 rather than retrying the probe.
- Crash dumps and saved register-frame analysis belong to the
  `sifli-crash-dump-triage` skill.

## 4. Board traps

- **Deep sleep blocks both debug paths.** After the app enters PM sleep,
  `sdk.py flash`/`sftool` on a UART-download board can fail with
  `Failed to download stub: Timeout("receiving UART frame")`, UART RX does not
  wake the app, and J-Link (`sdk.py debug probe --connect` / `--reset`) also
  cannot attach to or reset the target. Stop retrying and ask the user to reset
  or power-cycle the board (if powered by a PPK2, `sdk.py ppk cycle` can do
  this; see `sifli-instruments`), then flash or connect the probe.
- **ROM_LOG is replayed by the app.** Bootloader/ROM log lines only reach the
  console after the app initializes its console. Complete silence after a
  flash usually means the app hangs early (for example in board init), not
  that the UART is dead. Verify with a known-good firmware when unsure.
- **DTR/RTS defaults are not neutral.** Pass `--no-dtr --no-rts` (local only)
  to `sdk.py debug console`; some USB-UART bridges hold the target in reset or
  boot mode while the lines are asserted.
- **Console baud** comes from the lab/binding config (`lab.yaml`); do not guess.
- **Port held by `Sifli_Trace` (Windows).** Do not kill `Sifli_Trace.exe` to
  free a local COM port; it supports releasing and reopening a single port over
  its local UDP control socket. See `tools/SifliTrace/doc/SiFli_Trace_UM_EN.md`
  (zh_CN: `tools/SifliTrace/doc/SiFli_Trace_UM.md`), section 4.4, for the port
  and commands. Confirm with the user before disconnecting an active trace
  window and reopen it afterward. If `SifliUsartServer` / `UsartServer` owns
  the COM port instead, release it there.
- **When the CLI is not enough:** write a temporary script outside the repo
  only when you need output-triggered sends or custom parsing. If the need is
  recurring, prefer adding an option to `sdk.py debug console` and updating
  `debug.md`.

## 5. Ad-hoc on-board experiments

- Check example `proj.conf` overrides against the board config before blaming
  the code: for example a project that disables MPI/PSRAM cannot boot on a
  board whose app executes from PSRAM.
- Target timing measurements: use DWT `CYCCNT` (`HAL_DBG_DWT_Init()`), measure
  with the same optimization level as the production code, and subtract an
  empty-call baseline when reporting per-call cycles. Do not use `--delay` or
  console timestamps for sub-millisecond measurements.
