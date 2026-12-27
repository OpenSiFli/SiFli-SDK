# SiFli SDK Lab Infrastructure (`tools/lab/`)

Host-side lab infrastructure backing `sdk.py test`, `sdk.py debug`, and future
`sdk.py` instrument commands. Board-side Unity glue remains in
[`middleware/test_fwk/`](../../middleware/test_fwk/).

## Subpackages

| Directory | Package | Responsibility |
| --- | --- | --- |
| [`runner/`](runner/README.md) | `lab.runner` | SDK-side test discovery, capability matching, build/run orchestration (`engine.py`), harnesses, pytest plugin, suite helpers, and reporting (no direct hardware ownership). |
| [`agent/`](agent/README.md) | `lab.agent` | Machine-side hardware proxy that owns real boards, serial ports, probes, and instruments, serving leased testbeds over local HTTP. |
| `instruments/` | `lab.instruments` | Shared instrument packages (`peers/` for peer-board line-protocol instruments, `ppk2/` for Nordic PPK2 driver/service/client/exporter, and shared `constants.py`). |
| `la_analysis/` | `lab.la_analysis` | Numerical analysis for logic-analyzer `capture.npz` archives (importable without `numpy`). |

`tools/lab/__init__.py` stays intentionally empty of runtime imports so
importing lightweight subpackages never pulls in unrelated dependencies. Every
entry point only needs `tools/` on `sys.path` / `PYTHONPATH`.

Future instrument CLI integration (`sdk.py ppk2`, `sdk.py la` in local and
remote modes) can promote shared drivers, clients, analysis, and exporters into
a sibling `tools/lab/instruments/` package.

## Entry Points

```bash
# SDK-side test CLI
sdk.py test list
sdk.py test plan -T <example dir> -p <board>
sdk.py test run  -T <example dir> -p <board>
sdk.py test info

# Lab Agent service (direct script; bootstraps tools/ onto sys.path)
python tools/lab/agent/cli.py --config <yaml>
python tools/lab/agent/cli.py -c <yaml> --check
python tools/lab/agent/cli.py -c <yaml> --list

# Lab Agent service (module form; requires tools/ on PYTHONPATH)
PYTHONPATH=tools python -m lab.agent --config <yaml>
```

On Windows PowerShell, set `$env:PYTHONPATH='tools'` before running
`python -m lab.agent`.

## Host Self-Tests

Run inside the initialized SDK Python environment (`. .\export.ps1` on Windows
PowerShell, `source ./export.sh` on Linux/macOS):

```bash
python -m unittest discover -s tools/lab/runner/tests -p "test_*.py"
python -m unittest discover -s tools/lab/agent/tests -p "test_*.py"
python -m unittest discover -s tools/lab/instruments/tests -p "test_*.py"
python -m unittest discover -s tools/lab/la_analysis/tests -p "test_*.py"
python -m unittest discover -s tests/sdk_env -p "test_debug_ext.py"
```

## Documentation

- Architecture & design: [`runner/DESIGN.md`](runner/DESIGN.md)
- SDK-side guide: [`runner/README.md`](runner/README.md)
- Lab Agent guide: [`agent/README.md`](agent/README.md)
- User guide: [English](../../docs/source/en/app_note/autotest_guide.md) | [中文](../../docs/source/zh_CN/app_note/autotest_guide.md)

## Legacy Notice

`tools/autotest/*.bat` holds the legacy Jenkins batch workflow and is
superseded by this framework. Do not extend it.
