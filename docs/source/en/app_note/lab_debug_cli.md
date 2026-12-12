# debug Command-Line Tool

`sdk.py debug` is the fixed form of the throw-away scripts used to look at a
bench by hand: capture a console, list serial ports, check whether a J-Link
probe connects, or verify a binding file's wiring. It needs no test case, no
build, no flash, and no Lab Agent — it talks to the machine it runs on.

```bash
sdk.py debug --help
sdk.py debug <command> --help
```

Phase 1 is **local direct connect** only. The remote mode that goes through a
Lab Agent (`--agent-url`, `/debug/*` routes, debug leases) is a later phase and
is not available yet.

## 1. Command Overview

| Command | Purpose | Touches hardware |
| --- | --- | --- |
| `ports` | List this machine's serial ports, optionally open each | Read-only unless `--open-check` |
| `console` | Capture one serial console, optionally sending lines | Yes; `--send` writes to the target |
| `probe` | List J-Link probes, connect and run inspection commands | Yes; `--halt`/`--reset` change target state |
| `binding` | Read a binding/runner file and check its console wiring | Read-only unless `--open` |

Exit codes follow the rest of `sdk.py`: `0` success, `2` usage error or a
hardware/runtime failure (a busy port, a missing probe, a binding the command
cannot honour), `10` for other fatal errors.

## 2. `sdk.py debug ports`

```bash
sdk.py debug ports [--open-check] [--baud 1000000] [--json]
```

Lists `device`, `description` and `hwid` (VID/PID/serial) for every serial port.
`--open-check` opens and closes each port in turn and reports busy or permission
errors; a failing port does not stop the rest, but any failure makes the
command exit with code 2 after printing the report (`--json` is still
printed in full and remains parseable). `--json` emits:

```json
{"ports": [{"device": "COM7", "description": "...", "hwid": "...",
            "open": true, "error": null}]}
```

`open` and `error` are `null` when `--open-check` was not given.

## 3. `sdk.py debug console`

```bash
sdk.py debug console COM7 [--baud 1000000] [--seconds 20] [--timestamp]
                          [--out FILE] [--raw] [--dtr/--no-dtr] [--rts/--no-rts]
                          [--send TEXT --delay SECONDS]...
```

Opens `PORT` and captures for `--seconds`, or until Ctrl-C. The port is always
closed afterwards. Output is UTF-8 text with invalid bytes replaced; `--raw`
writes the received bytes untouched. `--timestamp` prefixes each line with
seconds since the capture started. `--out FILE` also writes the shown output to
a file.

`--send` is repeatable. Each line is sent followed by CRLF, then the command
keeps capturing for `--delay` seconds (default `1.0`) before sending the next
one. If `--seconds` expires with lines still queued, the command says how many
were not sent and exits with code 2 instead of reporting a partial exchange as
complete. This makes a request/response exchange readable in one invocation:

```bash
sdk.py debug console COM6 --send "version" --send "help" --delay 1.5 --seconds 10
```

DTR and RTS are not driven explicitly unless `--dtr`, `--no-dtr`, `--rts` or
`--no-rts` says otherwise; whatever state the driver applies when the port
opens still applies. If the port cannot be opened the error names the port, the
baud rate and the underlying reason, and the command exits with code 2.

## 4. `sdk.py debug probe`

```bash
sdk.py debug probe [--list] [--connect] [--device SF32LB58X] [--speed 4000]
                   [--serial SN] [--jlink-exe PATH]
                   [--halt] [--regs] [--read ADDR:LEN]... [--reset]
                   [--script FILE]
```

- `--list` prints the probes the J-Link commander reports (`ShowEmuList`) and
  needs no `--device`.
- `--connect` connects and prints the core information J-Link reports.
- `--regs` prints the core registers.
- `--read ADDR:LEN` reads memory at `ADDR`; `LEN` is a byte count (rounded up
  to 32-bit words for J-Link's `mem32`). Addresses and lengths are decimal
  unless prefixed with `0x`. Repeatable. A single read is capped at 1 MiB, and
  `ADDR + LEN` must stay below `0x100000000`; a larger request is refused as a
  usage error rather than spending minutes in the probe on a typo.
- `--script FILE` runs an existing `.jlink` command file verbatim. A script can
  reset, halt or program the target, so it is a state-changing escape hatch: it
  cannot be combined with `--connect`, `--halt`, `--regs`, `--read` or
  `--reset`.

`--halt` and `--reset` change the target state and are never implied: a plain
`--connect` or `--read` only observes. `--reset` resets the target and resumes
it, unless `--halt` is also given, in which case the core is left halted. Reads
use J-Link's `mem32` while the core keeps running; add `--halt` when a coherent
snapshot matters. The probe is found on `PATH`/the usual SEGGER install
directories unless `--jlink-exe` names one; `--serial` picks between several
attached probes.

If the probe cannot be found or the connection fails, the tail of the J-Link
output is printed and the command exits with code 2.

## 5. `sdk.py debug binding`

```bash
sdk.py debug binding --file PATH [--open] [--json]
```

Parses a binding/runner file with the same `parse_binding` the Lab Agent uses
and lists each testbed's main console (`dut`) and its `consoles:` entries
(name, port, baud). `--open` opens and closes every console port and reports
failures. It contacts no Lab Agent and allocates nothing, so it is the quick
answer to "is the wiring in this file right?".

Phase 1 supports **literal** COM/device names only (`COM7`, `/dev/ttyACM0`).
A USB serial descriptor such as the CH342's `serial-A` is reported as an error
instead of being silently guessed; use the literal port listed by
`sdk.py debug ports`.

`--json` emits:

```json
{"file": "...", "ok": true, "errors": [],
 "testbeds": [{"id": "...", "platform": "...",
               "consoles": [{"name": "dut", "port": "COM6", "baud": 1000000,
                             "literal": true}]}]}
```

The command exits with code 2 when a port is a descriptor or fails to open.

## 6. Relationship to the Automated Test Framework

| | `sdk.py test` | `sdk.py debug` |
| --- | --- | --- |
| Prerequisites | test case, build, flash, testbed | none |
| Allocates a board | yes | no |
| Produces a report | yes | no |
| Typical use | assertions, regression | wiring check, live log, probe check |

Both share binding parsing and the serial/J-Link transports, so a behaviour
fixed in one is fixed in the other. `debug` is not a subcommand of `test`.

## 7. Safety Notes

- Nothing is automatic: no flash, no reset, no halt unless the corresponding
  flag is given. An explicit `--script` file is the exception: its contents run
  as written and may reset, halt or program the target.
- The serial port and the probe are exclusive resources. If a test run or a
  Lab Agent is using them, expect a busy error rather than a retry.
- No account, secret or credential is read or printed.
