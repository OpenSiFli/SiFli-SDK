---
name: sifli-instruments
description: Operate Nordic PPK2 power profilers (`sdk.py ppk`) and sigrok-compatible logic analyzers (`sdk.py la`) locally or through a Lab Agent. Use when asked to measure power/current consumption, power-cycle or toggle DUT power/voltage, export `.ppk2` or CSV traces, capture digital waveforms, measure PWM frequency/duty cycle, decode UART/SPI/I2C signals, analyze `.npz` archives, or asks "测功耗", "测电流", "PPK2", "上下电", "逻辑分析仪", "抓波形", "占空比", "协议解码".
---

# SiFli Instruments (`sdk.py ppk` / `sdk.py la`)

Workflow, safety constraints, and traps for driving PPK2 and logic analyzers without writing a pytest suite.

**CLI reference (source of truth):** `sdk.py ppk --help`, `sdk.py la --help`, and `docs/source/en/app_development/sdk_cli/instruments.md`. That document owns all options, defaults, JSON fields, and exit codes; check it instead of guessing flags.

## 1. Local vs Remote Mode (Shared Lease Model)

- **Local mode (default)**: talks directly to hardware attached to this machine (`--port`, `--session`, `--driver`, `--conn`, `--sigrok-cli`, `--firmware-dir`, `--allow-kingstvis`; `off --close` is also local-only).
- **Remote mode (`--agent-url`)**: routes through a Lab Agent with `-p/--platform` or `--testbed-id` (mutually exclusive). It shares `~/.sifli/debug-leases.json` and the non-loopback `--allow-remote-debug` guard with `sdk.py debug`.
- **Release leases explicitly**: remote commands keep the debug lease on exit (except `info`, which takes no lease). Release with `sdk.py debug release --agent-url <URL> --testbed-id <ID>` before handing the board back to `sdk.py test run`.
- **No option mixing**: remote-only options are rejected locally, and local-only options are rejected with `--agent-url`. Offline commands (`ppk convert`, `ppk analyze`, `ppk plot`, `ppk compare`, `la analyze`) accept no remote options.

## 2. Nordic PPK2 (`sdk.py ppk`)

1. **Discover first**: run `sdk.py ppk info` (no remote lease) to confirm ports and capabilities.
2. **Voltage safety**: confirm the board's rated supply voltage before running `on --voltage <MV>`, `voltage <MV>`, `cycle --voltage <MV>`, or `session open --voltage <MV>` (`800`–`5000` mV). Never guess a voltage.
3. **Persistent local sessions (explicit session + implicit on/off daemon)**:
   - `sdk.py ppk on` without an active session starts an **implicit** background daemon (`origin="implicit"`), keeping the serial port and tracked power state alive. It always uses `on_exit="power-off"` and automatically closes and powers off the DUT after `1800` s idle with no active recording; use `sdk.py ppk session open --voltage <MV> --power-on --on-exit keep` (with the board's confirmed rated voltage) for sustained unattended power.
   - `sdk.py ppk off` powers down **and closes** an implicit session automatically; an **explicit** session from `sdk.py ppk session open` stays open on `ppk off` unless you pass `--close` (or run `sdk.py ppk session close`).
   - Use `session list` and `session status` to inspect active local daemons. Without an active session, local `info` and `status` report `powered` as `unknown` (`null` in `--json`). Do not assume `unknown` means off.
   - Keep `SIFLI_PPK_SESSION_DIR` and `SIFLI_PPK_REMOTE_STATE` in a private user directory (never a shared multi-user directory on Windows).
4. **Sanity-check load before long captures**: run `sdk.py ppk probe --seconds 3 --min-ua 2 --strict` to catch disconnected/unpowered DUTs (`suspect_no_load`).
5. **Recovering deep-sleeping boards**: when a board powered by PPK2 stops responding to UART/J-Link due to PM sleep, `sdk.py ppk cycle` (default `--off 1.0`, max `30` s) can power-cycle it before flashing or attaching the probe.
6. **Live & segmented captures**:
   - `ppk measure` supports `--settle`, `--skip-first` (mutually exclusive with triggers), `--save DIR` (`<name>.ppk2`/`.json`/`.csv`, add `--raw-export` for `.raw`), explicit `--csv`/`--ppk2`/`--raw PATH` (works with active sessions too), and host-side triggers (`--trigger D0..D7` or `--trigger-current-ua`). Local reports `trigger_mode: "host_streaming"`; remote reports `trigger_mode: "offline_window"` (hysteresis `> 0` is local only).
   - For manual multi-step flows: `ppk start --name <STEM>` -> user action -> `ppk mark --name <LABEL>` -> `ppk stop --save <DIR>` (add `--raw` flag for `.raw`). `stop` uses the name from `start` and **never** toggles DUT power. Locally, `start` requires an active session (`session open` or `ppk on`).
7. **Offline tools**: `ppk convert`, `ppk analyze` (stats, event clustering, spike detection/filtering, channel labels; never fabricates energy when voltage is unknown), `ppk plot` (Pillow + numpy PNG/bundle), and `ppk compare` (`.json`, `.ppk2`, `.csv`; `.raw` rejected).

## 3. Logic Analyzer (`sdk.py la`)

1. **Discover first**: run `sdk.py la info` (no remote lease; in remote mode it also reports binding `wiring` labels).
2. **Required capture parameters**: `la capture` requires `--channels` and **exactly one** of `--time` or `--samples`.
3. **Sample rate & decoding**: pick `--rate` adequately above the signal frequency or UART/SPI/I2C baud rate. Use `--trigger` when capturing sporadic events, `--decode DECODER[:k=v,...]` for protocol decoding, and `--analyze` for edges/frequency/period/duty cycle.
4. **Offline analysis**: `la analyze capture.npz` needs no hardware and no `numpy`, and can export `.kvdat` / `.sr`. If the archive omits `levels`, `duty_cycle` is reported as `null` (`n/a` in text output) rather than guessed — do not fabricate a duty cycle when it is `null`.
