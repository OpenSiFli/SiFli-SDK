---
name: sifli-instruments
description: Operate Nordic PPK2 power profilers (`sdk.py ppk`) and sigrok-compatible logic analyzers (`sdk.py la`) locally or through a Lab Agent. Use when asked to measure power/current consumption, power-cycle or toggle DUT power/voltage, export `.ppk2` or CSV traces, capture digital waveforms, measure PWM frequency/duty cycle, decode UART/SPI/I2C signals, analyze `.npz` archives, or asks "测功耗", "测电流", "PPK2", "上下电", "逻辑分析仪", "抓波形", "占空比", "协议解码".
---

# SiFli Instruments (`sdk.py ppk` / `sdk.py la`)

Workflow, safety constraints, and traps for driving PPK2 and logic analyzers without writing a pytest suite.

**CLI reference (source of truth):** `sdk.py ppk --help`, `sdk.py la --help`, and `docs/source/en/app_development/sdk_cli/instruments.md`. That document owns all options, defaults, JSON fields, and exit codes; check it instead of guessing flags.

## 1. Local vs Remote Mode (Shared Lease Model)

- **Local mode (default)**: talks directly to hardware attached to this machine (`--port`, `--driver`, `--conn`, `--sigrok-cli`, `--firmware-dir`, `--allow-kingstvis`).
- **Remote mode (`--agent-url`)**: routes through a Lab Agent with `-p/--platform` or `--testbed-id` (mutually exclusive). It shares `~/.sifli/debug-leases.json` and the non-loopback `--allow-remote-debug` guard with `sdk.py debug`.
- **Release leases explicitly**: remote commands keep the debug lease on exit (except `info`, which takes no lease). Release with `sdk.py debug release --agent-url <URL> --testbed-id <ID>` before handing the board back to `sdk.py test run`.
- **No option mixing**: remote-only options are rejected locally, and local-only options are rejected with `--agent-url`. Offline commands (`ppk convert`, `la analyze`) accept no remote options.

## 2. Nordic PPK2 (`sdk.py ppk`)

1. **Discover first**: run `sdk.py ppk info` (no remote lease) to confirm ports and capabilities.
2. **Voltage safety**: confirm the board's rated supply voltage before running `on --voltage <MV>`, `voltage <MV>`, or `cycle --voltage <MV>` (`800`–`5000` mV). Never guess a voltage.
3. **Local power persists on exit**: local `on`, `voltage`, `cycle`, and `measure` close only the serial handle and **never** call `power_off()`. Run `sdk.py ppk off` explicitly when you want the DUT powered down.
4. **Local state is unknown across invocations**: PPK2 serial metadata does not report the live switch state, so local `info` and `status` report `powered` as `unknown` (`null` in `--json`). Do not assume `unknown` means off.
5. **Recovering deep-sleeping boards**: when a board powered by PPK2 stops responding to UART/J-Link due to PM sleep, `sdk.py ppk cycle` (default `--off 1.0`, max `30` s) can power-cycle it before flashing or attaching the probe.
6. **Capture & offline conversion**: use `ppk measure` for live current/logic statistics and CSV/RAW/`.ppk2` export; use `ppk convert CSV OUT_PPK2` to convert an existing `time_s,current_ua[,D0..D7]` CSV offline.

## 3. Logic Analyzer (`sdk.py la`)

1. **Discover first**: run `sdk.py la info` (no remote lease; in remote mode it also reports binding `wiring` labels).
2. **Required capture parameters**: `la capture` requires `--channels` and **exactly one** of `--time` or `--samples`.
3. **Sample rate & decoding**: pick `--rate` adequately above the signal frequency or UART/SPI/I2C baud rate. Use `--trigger` when capturing sporadic events, `--decode DECODER[:k=v,...]` for protocol decoding, and `--analyze` for edges/frequency/period/duty cycle.
4. **Offline analysis**: `la analyze capture.npz` needs no hardware and no `numpy`, and can export `.kvdat` / `.sr`. If the archive omits `levels`, `duty_cycle` is reported as `null` (`n/a` in text output) rather than guessed — do not fabricate a duty cycle when it is `null`.
