# ppk and la Command-Line Tools

`sdk.py ppk` and `sdk.py la` let you drive a Nordic PPK2 power profiler or a
sigrok-compatible logic analyzer directly from the command line, without writing
a pytest suite. Both command groups share the same dual-mode model as
[`sdk.py debug`](debug.md):

- **Local mode (default)** talks directly to hardware attached to this machine.
- **Remote mode (`--agent-url`)** routes requests through a Lab Agent using the
  same debug lease store (`~/.sifli/debug-leases.json`) and URL policy as
  `sdk.py debug`, so console capture, power control, and logic-analyzer capture
  can share one leased board without conflicting with automated test runs.

Exit codes follow `sdk.py`: `0` on success, `2` on usage errors or
hardware/runtime failures, and `10` for other fatal errors.

## 1. Common Remote Options

Remote commands accept the options below (`info` takes no lease, so it omits
`--ttl` and `--accept-firmware-change`; offline commands `ppk convert`,
`ppk analyze`, `ppk plot`, `ppk compare`, and `la analyze` accept no remote
options):

| Option | Purpose |
| --- | --- |
| `--agent-url URL` | Base URL of the Lab Agent |
| `-p, --platform NAME` | Select a free testbed matching `NAME` (exclusive with `--testbed-id`) |
| `--testbed-id ID` | Pin an exact testbed id (exclusive with `--platform`) |
| `--ttl SECONDS` | Debug lease TTL in seconds (default `1800`) |
| `--accept-firmware-change` | Accept a firmware image change on the leased board |
| `--allow-remote-debug` | Permit a non-loopback `--agent-url` |

Remote-only options are rejected locally, and local-only options (`--port`,
`--session`, `--driver`, `--conn`, `--sigrok-cli`, `--firmware-dir`,
`--allow-kingstvis`) are rejected with `--agent-url` (`off --close` is also
local-only and is rejected with `--agent-url`).

## 2. `sdk.py ppk`

### Persistent Sessions (Local Only)

| Subcommand | Purpose |
| --- | --- |
| `session open [options]` | Start a persistent background PPK2 session daemon |
| `session list [--json]` | List recorded local PPK2 sessions |
| `session status [--session ID]` | Query status, power state, and active recording of a session |
| `session close [--session ID] [--power-off \| --keep-power]` | Close a local session daemon |

`session open` accepts `--port`, `--voltage`, `--power-on`,
`--on-exit [power-off|keep]` (default `power-off`), `--idle-timeout` (default
`1800` s), `--name`, and `--json`.

Local `on` and `off` follow a keep-alive lifecycle:

- Running `sdk.py ppk on` when no session is active automatically spawns an
  **implicit** session daemon (`origin="implicit"`) so subsequent commands
  share the open serial handle and tracked power state. Implicit sessions use
  `on_exit="power-off"` and the default `1800` s idle timeout, so the daemon
  closes and **powers off the DUT** after 30 minutes without requests or an
  active recording; for sustained power, open an explicit session with
  `sdk.py ppk session open --voltage 3300 --power-on --on-exit keep`.
- Running `sdk.py ppk off` powers down **and automatically closes** an implicit
  session. An **explicit** session opened via `session open` stays open on
  `ppk off` unless you pass `--close` (or call `session close`).
- When no session exists, local `info` and `status` report `powered` as
  `unknown` (`null` in `--json`) because PPK2 serial metadata does not report
  the live switch state.

> **Security note (Windows / shared hosts):** Local session state
> (`SIFLI_PPK_SESSION_DIR`, default `~/.sifli/ppk-sessions`) stores loopback IPC
> bearer tokens, and `SIFLI_PPK_REMOTE_STATE` (default
> `~/.sifli/ppk-remote-captures.json`) stores remote capture tokens. Keep both
> paths inside a private user directory; do not point them at shared multi-user
> directories on Windows where POSIX `0700`/`0600` modes do not enforce NTFS
> ACLs.

### Supply, Probe, and Capture

| Subcommand | Purpose |
| --- | --- |
| `info` | List PPK2 ports and capabilities (no lease in remote mode) |
| `status` | Show power state, voltage, and active recording status |
| `on [--voltage MV]` | Optionally set voltage (`800`–`5000` mV) and turn power on |
| `off [--close]` | Turn power off (`--close` also closes an explicit local session) |
| `voltage MV` | Set source voltage (`800`–`5000` mV) |
| `cycle [--off S] [--voltage MV]` | Power-cycle the DUT (default off time `1.0` s, max `30` s) |
| `probe [options]` | Run a short load/activity sanity check (`--strict` exits `2` unless `ok`) |
| `measure [options]` | Capture current samples, print statistics, and export files |
| `start [--name NAME] [--max-seconds S]` | Start a manual segmented capture; `--name` sets the output file stem |
| `mark --name LABEL [--note TEXT]` | Record a timestamped annotation on the active capture |
| `stop [--save DIR] [options]` | Stop the active capture **without toggling power**; export `<DIR>/<name>.*` when `--save` is given (else discard samples) |

### Offline Analysis, Plotting, and Comparison

| Subcommand | Purpose |
| --- | --- |
| `convert CSV_PATH OUT_PATH` | Convert a `time_s,current_ua[,D0..D7]` CSV to `.ppk2` |
| `analyze TRACE_PATH [options]` | Analyze a `.ppk2`, `.csv`, or `.raw` trace (stats, events, spikes, marks) |
| `plot TRACE_PATH [options]` | Render a `.ppk2`, `.csv`, or `.raw` trace to PNG or plot bundle (Pillow + numpy) |
| `compare FILES... [options]` | Compare two or more summary `.json`, `.ppk2`, or `.csv` files (`.raw` rejected) |

### `sdk.py ppk probe`

```bash
sdk.py ppk probe --seconds 3 --min-ua 2 --strict --json
```

Options: `--seconds` (default `3.0`), `--min-ua`, `--max-ua`, `--threshold-ua`
(default `100`), `--merge-gap-ms` (default `1.0`), `--expect-pulses`,
`--strict`, `--port`, `--session`, `--json`, and common remote options.

### `sdk.py ppk measure`

```bash
# Local 5 s capture with settle, skip-first, and default bundle export
sdk.py ppk measure --name idle --seconds 5 --voltage 3300 --power-on \
    --settle 0.5 --skip-first 0.5 --save ./captures --raw-export

# Explicit file export (works with or without an active local session)
sdk.py ppk measure --seconds 5 --csv idle.csv --include-logic --ppk2 idle.ppk2

# Triggered capture on digital channel D0
sdk.py ppk measure --trigger D0 --edge rising \
    --pre-trigger-ms 5 --post-trigger-ms 20 --trigger-timeout 10 --repeat 1

# Remote capture on a Lab Agent bench
sdk.py ppk measure --agent-url http://127.0.0.1:8760 -p sf32lb52-lcd_n16r8 \
    --seconds 3 --json
```

Key options:

- Capture: `--seconds` (default `5.0`), `--voltage`, `--power-on`, `--name`,
  `--settle`, `--skip-first` (excluded from effective stats; exported files keep
  all samples; cannot be combined with triggers);
- Export: `--save DIR` (writes `<name>.ppk2`, `<name>.json`, `<name>.csv`;
  add `--raw-export` / `--raw-flag` for `<name>.raw`; mutually exclusive with
  `--csv`, `--ppk2`, `--raw PATH`), `--formats` (default `ppk2,json,csv`),
  `--csv`, `--csv-period` (default `0.001` s), `--include-logic`, `--ppk2`,
  `--raw PATH`, `--meta-kv KEY=VALUE` (repeatable);
- Triggers: `--trigger-current-ua`, `--trigger D0..D7` (mutually exclusive),
  `--edge [rising|falling|both]` (default `rising`),
  `--trigger-hysteresis-ua` (default `0`; `> 0` is local only), `--pre-trigger-ms`
  (default `5.0`), `--post-trigger-ms` (default `20.0`), `--trigger-timeout`
  (default `10.0`), `--repeat` (default `1`). Local captures report
  `trigger_mode: "host_streaming"`; remote captures report
  `trigger_mode: "offline_window"` (sliced post-capture from the completed
  measurement);
- Targeting/output: `--port` (local, default `auto`), `--session` (local),
  `--json`, and common remote options.

Summary metrics include `mean_ua`, `min_ua`, `max_ua`, `p50_ua`, `p95_ua`
(omitted on plain remote measure), `p99_ua`, `rms_ua`, `charge_uc` (omitted on
plain remote measure), `charge_uah`, `energy_uj` (omitted on plain remote
measure), `energy_uwh`, and `dropped`.

### Segmented Capture (`start` / `mark` / `stop`)

```bash
sdk.py ppk session open --voltage 3300 --power-on
sdk.py ppk start --name gpio_adv --max-seconds 600
sdk.py ppk mark --name connected --note "BLE link up"
sdk.py ppk stop --save ./captures --raw --json
sdk.py ppk session close --power-off
```

- `start --name NAME` sets the output file stem (default `measure`);
  `--max-seconds` caps recording duration (default `600` locally, or the
  bench's `max_capture_s` capped at `600` when omitted remotely; the bench
  ceiling is `3600` s with chunked disk spooling and
  `max_spool_mb`/`max_artifact_mb` quotas). For both local and remote
  summaries, quantiles switch to a signed log histogram (`< 0.05%` relative
  error for `|x| >= 10 uA`) above 2,000,000 samples without affecting
  lossless 100 kHz raw/logic/`.ppk2` exports. In local mode, `start`
  requires an active session (`session open` or `ppk on`).
- `mark` requires `--name LABEL` and accepts optional `--note TEXT`.
- `stop` stops sampling **without changing DUT power**. When `--save DIR` is
  passed, it exports to `DIR` using the name recorded at `start`
  (`<name>.ppk2`, `<name>.json`, `<name>.csv`, plus `<name>.raw` when `--raw`
  is passed). Omitting `--save DIR` returns only the summary and immediately
  cleans up/discards the captured samples (they cannot be exported later). It
  also accepts `--formats`, `--csv-period`, `--include-logic`, `--meta-kv`,
  `--session`, `--json`, and common remote options.
- Note that `measure` uses `--raw PATH` for a single raw file and
  `--raw-export` (alias `--raw-flag`) with `--save DIR`, whereas `stop` uses
  `--raw` as a boolean flag with `--save DIR`.

### Offline `analyze`, `plot`, and `compare`

```bash
sdk.py ppk analyze ./captures/gpio_adv.ppk2 --events --detect-spikes \
    --filter-spikes --events-csv events.csv --label-channel D0=gpio --json

sdk.py ppk plot ./captures/gpio_adv.ppk2 --output gpio_adv.png \
    --events --digital D0 --yscale log --width 1400 --height 600

sdk.py ppk compare ./captures/idle.json ./captures/gpio_adv.json \
    --output compare.csv --ref-voltage 3300
```

- `analyze` options: `--from`, `--to`, `--voltage`, `--ref-voltage`,
  `--sample-rate` (required for `.raw`), `--dtype` (default `f32`), `--unit`
  (`na`/`ua`/`ma`/`a`, default `ua`), `--meta` (defaults to sibling
  `<stem>.json`), `--events`, `--threshold-ua` (default `100`),
  `--low-threshold-ua`, `--merge-gap-ms` (default `1.0`), `--min-width-ms`
  (default `0`), `--adaptive-offset-ua`, `--events-csv`, `--detect-spikes`,
  `--spike-threshold-ma` (default `100`), `--filter-spikes`, `--label-channel`
  (repeatable, e.g. `D0=gpio`), `--json`. When voltage is unknown,
  `voltage_known` is `false` and `energy_uj`/`energy_uwh` are `null`.
- `plot` options: `--output PNG` or `--bundle DIR` (at least one required), `--from`,
  `--to`, `--voltage`, `--sample-rate`, `--dtype`, `--unit`, `--meta`,
  `--events`, `--threshold-ua`, `--merge-gap-ms`, `--yscale [linear|log]`,
  `--digital D0,D1`, `--width` (default `1400`, max `8192`), `--height`
  (default `600`, max `8192`), `--json`.
- `compare` options: `--output CSV`, `--ref-voltage`, `--json`. Accepts
  `.json`, `.ppk2`, or `.csv` inputs (pass `.raw` via `analyze` first).

## 3. `sdk.py la`

| Subcommand | Purpose |
| --- | --- |
| `info` | Scan sigrok devices, firmware status, channels, and sample rates (no lease remotely; shows `wiring`) |
| `capture [options]` | Arm a capture, wait for completion, optionally decode, analyze, and export |
| `analyze NPZ [options]` | Analyze a `capture.npz` archive offline (no `numpy` required) and optionally export `.kvdat` / `.sr` |

### `sdk.py la capture`

```bash
# Local PWM capture with edge analysis and Kingst VIS export
sdk.py la capture --channels CH0,CH1 --rate 48M --time 0.1 \
    --trigger CH0=rising --analyze --kvdat pwm.kvdat --name CH0=PWM

# Remote UART capture with protocol decoding
sdk.py la capture --agent-url http://127.0.0.1:8760 --testbed-id tb_01 \
    --channels CH0 --rate 1M --samples 50000 \
    --decode uart:rx=CH0,baudrate=115200 --sr uart.sr
```

Key options:

- `--channels` (required, comma-separated or repeatable);
- `--rate` (e.g. `48M`, `1MHz`, `500k`, `1000000`; default `48M`);
- `--time SECONDS` or `--samples COUNT` (mutually exclusive, one required);
- `--trigger CH=rising|falling|low|high` (repeatable);
- `--decode DECODER[:k=v,...]` (repeatable);
- `--timeout SECONDS`;
- `--analyze` (edges, initial level, frequency, period min/median/max, duty cycle);
- `--kvdat PATH`, `--sr PATH`, `--npz PATH`, `--vcd PATH`;
- `--name CH=SIGNAL` (label override; remotely merges over binding `wiring`);
- Local-only: `--driver` (default `kingst-la2016`), `--conn`, `--sigrok-cli`,
  `--firmware-dir`, `--allow-kingstvis`.

### `sdk.py la analyze`

```bash
sdk.py la analyze capture.npz --channel CH0 --kvdat out.kvdat --sr out.sr --json
```

Duty cycle derives `high_first` strictly from `initial_level` (`0` means the
first inter-edge interval is high, `1` means low). When a capture archive omits
`levels`, `duty_cycle` is reported as `null` (`n/a` in text output) rather than
guessed.
