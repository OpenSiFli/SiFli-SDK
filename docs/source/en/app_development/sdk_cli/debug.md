# debug Command-Line Tool

`sdk.py debug` is the fixed form of the throw-away scripts used to look at a
bench by hand: capture a console, list serial ports, check whether a J-Link
probe connects, or verify a binding file's wiring. It needs no test case, no
build, and no flash. It talks to this machine's hardware by default; with
`--agent-url` it asks a Lab Agent to do the same, holding a debug lease on the
board.

```bash
sdk.py debug --help
sdk.py debug <command> --help
```

## 1. Command Overview

| Command | Purpose | Touches hardware |
| --- | --- | --- |
| `ports` | List serial ports, optionally open each | Read-only unless `--open-check` |
| `console` | Capture one console, optionally sending lines | Yes; `--send` writes to the target |
| `probe` | List J-Link probes, connect and run inspection commands | Yes; `--halt`/`--reset` change target state |
| `binding` | List a binding's (or an agent's) consoles, optionally check they open | Read-only unless `--open` |
| `status` | Show recorded debug leases and the firmware the agent reports | Read-only |
| `release` | Give a debug lease back | Yes; frees the board |

Exit codes follow the rest of `sdk.py`: `0` success, `2` usage error or a
hardware/runtime failure (a busy port, a missing probe, an unavailable board, a
firmware mismatch), `10` for other fatal errors.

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

With `--agent-url`, `ports` lists the agent machine's ports. `--open-check`
then has no agent-wide meaning: it needs `--platform` or `--testbed-id`, takes a
lease and calls the agent's `/debug/open-check`, which opens the chosen board's
console ports. Its `--json` output names the testbed and its consoles:

```json
{"agent_url": "...", "testbed": "bench_01",
 "consoles": [{"console": "dut", "port": "COM6", "ok": true,
               "error": null, "already_open": false}]}
```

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

With `--agent-url`, `PORT` is a console name (`dut`, `lcpu`, …) rather than a
device: the agent reads the port and baud from the board's binding. `--raw`,
`--dtr/--rts` and a non-default `--baud` are therefore refused remotely.
`--send` writes to the target and needs `--allow-destructive` (and the agent's
own opt-in). The stream is always closed on exit; if a previous client was
killed without closing it, the first read may replay the lines the agent still
retained for that stream.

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
it; locally, adding `--halt` leaves the core halted (that combination is
refused remotely, see below). Reads use J-Link's `mem32` while the core keeps
running; add `--halt` when a coherent snapshot matters. The probe is found on `PATH`/the usual SEGGER install
directories unless `--jlink-exe` names one; `--serial` picks between several
attached probes.

If the probe cannot be found or the connection fails, the tail of the J-Link
output is printed and the command exits with code 2.

`--jlink-exe`, `--serial` and `--script` are local only. With `--agent-url`,
`--list` needs no lease, while `connect`/`regs`/`read` take one; `--halt` and
`--reset` also need `--allow-destructive`. A remote `--script` is refused rather
than run: the file would have to exist on the agent machine. A remote
`--serial` is refused too: the agent drives only the probe serial its board's
`jlink` block declares, so there is nothing for the client to select. A remote
`--reset` always
resumes the core, and `--halt --reset` is refused remotely: the agent's reset
ends with `g`, so the reset-and-halt snapshot cannot be kept. Run that
combination locally instead. `--read` prints the same address/word layout
locally and remotely.

## 5. `sdk.py debug binding`

```bash
sdk.py debug binding --file PATH [--open] [--json]
```

Parses a lab/binding file with the same `parse_binding` the Lab Agent uses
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

With `--agent-url`, `binding` asks the agent's `/testbeds` instead and prints
each board's id, platform, consoles, busy/holder state, debug lease and last
programmed firmware. `--file` and `--agent-url` are mutually exclusive.
`--open` takes a lease on the chosen testbed (or the only listed one) and calls
the agent's open-check.

## 6. Remote Mode (Lab Agent)

```bash
sdk.py debug <command> --agent-url http://127.0.0.1:8760 \
                       [--platform NAME | --testbed-id ID] \
                       [--ttl SECONDS] [--allow-destructive] \
                       [--allow-remote-debug] [--accept-firmware-change]
```

A remote command asks a Lab Agent to drive the hardware. Ports and probes stay
on the agent machine; the CLI only chooses, leases and reports.

### Testbed selection

- `--testbed-id ID` pins the board (exact match).
- `--platform NAME` matches the platform name literally (the same rule
  `sdk.py test run -p` uses) and takes the first free board. A board this
  holder already leased on the agent is preferred among the free ones, so a
  repeated `--platform` command stays on the board that holds its firmware
  baseline.
- The two are mutually exclusive: one chooses by name, the other pins a board.
- A board held by a test run (`busy`) or by another debug client's lease is
  never taken. With no free board the command fails and names every candidate
  and its holder.
- `--testbed-id` and `--platform` are usually required for per-board
  commands; `binding --open` may omit both when the agent lists exactly one
  board. `ports` (listing) and `probe --list` are agent-wide and need neither.

### Debug lease and state file

Per-board commands take a **debug lease** (`POST /debug/lease`), renewed by each
per-board command (`POST /debug/renew`). While the lease is live:

- a test run cannot allocate or flash that board, and a second debug client
  cannot take it (the agent answers 409 with the holder and time left);
- the lease expires on its own after `--ttl` seconds (default 1800, the agent
  caps it at 8 hours), so a forgotten client cannot hold a board forever;
- a capture longer than the TTL is renewed by a heartbeat in the background,
  and the initial TTL is stretched to cover `--seconds`.

There is no `debug hold` command yet: a long pause is kept alive by running a
per-board command that takes or renews the board's lease -- `console`, a
per-board `probe` action, `binding --open` or `ports --open-check` -- before the
TTL runs out. `status`, a plain `ports` listing and `probe --list` do not renew
anything. A larger `--ttl` also helps.

The client records `(agent_url, testbed, holder, expected_program, expires_at)`
in `~/.sifli/debug-leases.json` (`%USERPROFILE%\.sifli\debug-leases.json` on
Windows). The holder is `user@host`, stable across invocations (override with
`SIFLI_DEBUG_HOLDER`), which is what lets the next command renew the same lease
instead of failing against its own record.

An invalid record in this file is an error, not something to skip. Commands
that read the lease state -- per-board commands, `binding --open`, `status` and
`release` -- fail with the file path, the record key and the reason until it is
fixed or the file is deleted. Local commands, a plain `ports` listing and
`probe --list` never load the file. Deleting it discards the recorded firmware
baselines.

The lease is kept on normal exit: after `sdk.py debug` exits it remains until
its TTL, so a paused session can resume, and `sdk.py debug release` gives the
board back explicitly. A firmware-mismatch refusal is the exception: it tries
to release the lease (best effort) so a session that will not run does not
hold the board.

### Firmware identity

`/testbeds` reports the firmware last programmed through the agent
(`program: {token, sha256, time, source}`, or `null` when unknown). The first
lease stores it as the expected image. A later command compares the image in
the **lease response** (not the earlier listing, which may be stale):

- same content hash when both sides have one, otherwise the same token —
  proceed;
- different — **refuse**, printing both sides; pass
  `--accept-firmware-change` to accept the current image and make it the new
  expectation;
- a record with neither a hash nor a token, or two records whose identities
  cannot be compared (one hash, one token) — warn and take the known side (or
  the current record) as the new baseline, without claiming a match;
- unknown (`null`) — warn and continue, without pretending to know.

`--reflash <build_dir>` (reprogramming from a saved image and re-checking) is a
later phase and is not implemented.

### Remote safety

- The agent refuses `/debug/*` to a non-loopback client unless
  `agent.debug.allow_remote` (or legacy `runner.debug.allow_remote`) is set;
  the CLI additionally refuses a non-loopback `--agent-url` unless
  `--allow-remote-debug` is given.
- `--halt`, `--reset` and `console --send` change the target. Remotely they
  need `--allow-destructive` **and** the agent's
  `agent.debug.allow_destructive` (or legacy `runner.debug.allow_destructive`);
  either side saying no is final. A remote
  `--script` is always refused (see above), so it is not one of these.
- A 404 for a `/debug/*` route the agent does not know means it predates these
  routes; the CLI says so instead of falling back silently. A 404 from a known
  route (a testbed or console name this bench does not have) keeps the agent's
  own message. 403/409 keep the agent's message too (policy refusal, or the
  lease's holder and remaining time).

Not supported remotely in this phase: `--raw`, `--dtr/--rts`, `--script`,
`--jlink-exe`, and `--reflash` (reprogramming from a saved image is a later
phase).

## 7. `debug status` and `debug release`

```bash
sdk.py debug status  [--agent-url URL] [--allow-remote-debug]
sdk.py debug release [--agent-url URL] --testbed-id ID
sdk.py debug release [--agent-url URL] --all
```

`status` prints every recorded lease: holder, expected firmware, expiry, and
what the agent currently reports (current firmware and whether the lease is
still live). It never renews or releases anything.

`release` calls `/debug/release` with the recorded holder. `--testbed-id`
releases one board; `--all` releases every recorded lease for the chosen agent
(or for every agent when `--agent-url` is omitted). How the local record is
treated depends on the answer:

- **released / no live lease** — the entry is removed and the command reports
  which of the two happened;
- **404 (the agent has no such testbed)** — the entry is removed and the
  remaining selections continue;
- **unreachable, non-JSON answer or a dropped connection** — the entry is
  **kept**, because whether the agent still holds the lease is unknown; the
  command exits 2 and asks to retry when the agent is reachable;
- **403/409** — the entry is kept and the agent's refusal is reported.

## 8. Relationship to the Automated Test Framework

| | `sdk.py test` | `sdk.py debug` |
| --- | --- | --- |
| Prerequisites | test case, build, flash, testbed | none |
| Allocates a board | yes | no |
| Produces a report | yes | no |
| Typical use | assertions, regression | wiring check, live log, probe check |

Both share binding parsing and the serial/J-Link transports, so a behaviour
fixed in one is fixed in the other. `debug` is not a subcommand of `test`.

## 9. Safety Notes

- Nothing is automatic: no flash, no reset, no halt unless the corresponding
  flag is given. An explicit `--script` file is the exception: its contents run
  as written and may reset, halt or program the target.
- The serial port and the probe are exclusive resources. If a test run or a
  Lab Agent is using them, expect a busy error rather than a retry.
- No secret or credential is read or printed. `debug status` and the remote
  error messages do show the holder, which is `user@host` (overridable with
  `SIFLI_DEBUG_HOLDER`).
