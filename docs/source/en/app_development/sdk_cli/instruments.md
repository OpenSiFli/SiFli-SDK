# Instrument Command-Line Tools

`sdk.py ppk` lets you drive a Nordic PPK2 power profiler directly from the
command line, without writing a pytest suite. It shares the same dual-mode model
as [`sdk.py debug`](debug.md):

- **Local mode (default)** talks directly to hardware attached to this machine.
- **Remote mode (`--agent-url`)** routes requests through a Lab Agent using the
  same debug lease store (`~/.sifli/debug-leases.json`) and URL policy as
  `sdk.py debug`, so console capture and power control can share one leased
  board without conflicting with automated test runs.

Exit codes follow `sdk.py`: `0` on success, `2` on usage errors or
hardware/runtime failures, and `10` for other fatal errors.

## 1. Common Remote Options

Remote commands accept the options below (`info` takes no lease, so it omits
`--ttl` and `--accept-firmware-change`; offline command `ppk convert` accepts
no remote options):

| Option | Purpose |
| --- | --- |
| `--agent-url URL` | Base URL of the Lab Agent |
| `-p, --platform NAME` | Select a free testbed matching `NAME` (exclusive with `--testbed-id`) |
| `--testbed-id ID` | Pin an exact testbed id (exclusive with `--platform`) |
| `--ttl SECONDS` | Debug lease TTL in seconds (default `1800`) |
| `--accept-firmware-change` | Accept a firmware image change on the leased board |
| `--allow-remote-debug` | Permit a non-loopback `--agent-url` |

Remote-only options are rejected locally, and local-only options (`--port`) are
rejected with `--agent-url`.

## 2. `sdk.py ppk`

| Subcommand | Purpose |
| --- | --- |
| `info` | List PPK2 ports and capabilities (no lease in remote mode) |
| `status` | Show power state and current source voltage |
| `on [--voltage MV]` | Optionally set voltage (`800`–`5000` mV) and turn power on |
| `off` | Turn power off |
| `voltage MV` | Set source voltage (`800`–`5000` mV) |
| `cycle [--off S] [--voltage MV]` | Power-cycle the DUT (default off time `1.0` s, max `30` s) |
| `measure [options]` | Capture current samples, print statistics, and export files |
| `convert CSV OUT_PPK2` | Convert a `time_s,current_ua[,D0..D7]` CSV to `.ppk2` offline |

In local mode, `on`, `voltage`, `cycle`, and `measure` close only the serial
handle on exit and **never** call `power_off()`, so the DUT stays powered until
you run `sdk.py ppk off`. Because PPK2 serial metadata does not report the
current power switch state across CLI invocations, local `info` and `status`
report `powered` as `unknown` (`null` in `--json` output).

### `sdk.py ppk measure`

```bash
# Local 5 s capture with CSV and Nordic Power Profiler export
sdk.py ppk measure --seconds 5 --voltage 3300 --power-on \
    --csv idle.csv --include-logic --ppk2 idle.ppk2

# Remote capture on a Lab Agent bench
sdk.py ppk measure --agent-url http://127.0.0.1:8760 -p sf32lb52-lcd_n16r8 \
    --seconds 3 --json
```

Key options: `--seconds` (default `5.0`), `--voltage`, `--power-on`, `--name`,
`--csv`, `--csv-period` (default `0.001` s), `--include-logic`, `--ppk2`,
`--raw` (little-endian float32 microamps), `--port` (local, default `auto`),
and `--json`.

Summary metrics include `mean_ua`, `min_ua`, `max_ua`, `p50_ua`, `p95_ua`
(local), `p99_ua`, `rms_ua`, `charge_uah`, `energy_uwh`, and `dropped`.
