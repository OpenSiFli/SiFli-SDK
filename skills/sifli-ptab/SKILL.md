---
name: sifli-ptab
description: Inspect and export PTAB v3 partition tables (`sdk.py ptab usage`, `sdk.py ptab export`) and dump compiled `ftab.bin` images (`sdk.py ftab-dump`). Use when asked to check flash/PSRAM partition layout, space usage, free gaps, overlaps, merged overlay YAML, or compiled flash table entries, or asks "分区表", "ptab", "ftab", "空间占用", "分区重叠", "导出分区表".
---

# SiFli Partition Table Tools (`sdk.py ptab` / `sdk.py ftab-dump`)

Workflow and traps for checking source-level PTAB v3 definitions and compiled `ftab.bin` artifacts.

**CLI reference (source of truth):** `sdk.py ptab --help`, `sdk.py ftab-dump --help`, and:
- `docs/source/en/app_development/sdk_cli/ptab.md`
- `docs/source/en/middleware/partition_table_v3.md`
- `docs/source/en/middleware/partition_table.md`

## 1. Pick the Right Command

| Goal | Command | Needs build? |
| --- | --- | --- |
| Check storage/RAM layout, usage, free gaps, overlaps | `sdk.py -C <dir> ptab usage --board <board> [-f layout\|table\|json] [--strict]` | No (PTAB v3 sources) |
| Merge base `ptab.yaml` + chip/board `ptab.overlay.yaml` and validate | `sdk.py -C <dir> ptab export --board <board> -o <out.yaml> [--strict]` | No (PTAB v3 sources) |
| Inspect compiled flash table (`ftab.bin`) | `sdk.py -C <dir> ftab-dump [-p <path/to/ftab.bin>] [-f table\|json]` | Yes (`build_*/ftab.bin`) |

## 2. Traps and Conventions

- **PTAB v3 only for `sdk.py ptab`**: `ptab usage` and `ptab export` support PTAB v3 projects only (not legacy `ptab.json`). For legacy projects, inspect the compiled `ftab.bin` with `sdk.py ftab-dump` instead.
- **`MENUCONFIG_BOARD` is ignored**: `sdk.py ptab` falls back to `.project.toml` -> `.sifli/config.toml` and does **not** read `MENUCONFIG_BOARD`. Pass `--board <board>` explicitly (and place global `-C <project_dir>` **before** `ptab` or `ftab-dump`).
- **Avoid mixed stdout/stderr**: `ptab export` writes the effective YAML to stdout and overlay summary / validation counts to stderr. Pass `-o <file>` when saving the merged YAML.
- **Structured & strict checks**: use `-f json` when parsing output programmatically, and add `--strict` when validating overlay edits so warnings fail the check.
- **Explicit path when multiple builds exist or using `-f json`**: when `-p` is omitted, `ftab-dump` searches `build_*/ftab.bin` under the project directory and prints `Using: <path>` to stdout before the output (which breaks JSON parsing under `-f json`). Pass `-p <build_dir>/ftab.bin` explicitly whenever parsing JSON or when more than one board build exists.
