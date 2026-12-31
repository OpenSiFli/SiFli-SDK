# Partition Table Commands (ptab / ftab-dump)

This page covers the `sdk.py` commands for partition tables and flash tables: `sdk.py ptab` (PTAB v3 export and memory usage inspection) and `sdk.py ftab-dump` (inspecting the compiled `ftab.bin`).

## 1. `sdk.py ptab export`

Merge base `ptab.yaml` with the project's chip (`<chip>/ptab.overlay.yaml`) and board (`<board>/ptab.overlay.yaml`) overlays, validate the result, and export the effective PTAB v3 YAML (supports PTAB v3 projects only).

```text
sdk.py [-C <project_dir>] ptab export [OPTIONS]
```

| Option | Meaning |
| --- | --- |
| `--board TEXT` | Target board name; falls back to `.project.toml` → `.sifli/config.toml` when omitted (does **not** read `MENUCONFIG_BOARD`). |
| `--board-search-path, --board_search_path TEXT` | Additional board search path; falls back to `.project.toml` → `.sifli/config.toml` when omitted. |
| `-o, --output FILE` | Write the effective YAML to a file; defaults to stdout while the overlay summary and validation counts go to stderr. |
| `-s, --strict` | Treat validation warnings as errors. |

> **Compatibility alias**: The hidden alias `sdk.py ptab-export` accepts the exact same options as `sdk.py ptab export`.

## 2. `sdk.py ptab usage`

Inspect effective PTAB v3 storage and execution memory usage, free gaps, and overlaps (supports PTAB v3 projects only).

```text
sdk.py [-C <project_dir>] ptab usage [OPTIONS]
```

| Option | Meaning |
| --- | --- |
| `--board TEXT` | Target board name; falls back to `.project.toml` → `.sifli/config.toml` when omitted (does **not** read `MENUCONFIG_BOARD`). |
| `--board-search-path, --board_search_path TEXT` | Additional board search path; falls back to `.project.toml` → `.sifli/config.toml` when omitted. |
| `-f, --format [layout\|table\|json]` | Output format: `layout` (default, with ASCII usage bars and tables), `table` (tables only), or `json`. |
| `-s, --strict` | Treat validation warnings as errors. |

## 3. `sdk.py ftab-dump`

Parse a compiled `ftab.bin` into readable **Partition Table Entries**, **Image Description Table**, and **Image Index Table**.

```text
sdk.py [-C <project_dir>] ftab-dump [OPTIONS]
```

| Option | Meaning |
| --- | --- |
| `-p, --path PATH` | Path to `ftab.bin`; when omitted, searches `build_*/ftab.bin` under the project directory. |
| `-f, --format [table\|json]` | Output format: `table` (default) or `json`. |

## 4. Examples

```powershell
# Export the effective PTAB v3 YAML (treating warnings as errors)
sdk.py ptab export --board sf32lb52-lcd_n16r8_hcpu -o ptab.effective.yaml --strict

# Inspect partition usage layout or emit JSON
sdk.py ptab usage
sdk.py ptab usage -f json

# Dump ftab.bin from the build directory
sdk.py ftab-dump
sdk.py ftab-dump -p build_sf32lb52-lcd_a128r16_hcpu/ftab.bin -f json
```

Further reading: [Partition Table v3](../../middleware/partition_table_v3.md), [Partition Table](../../middleware/partition_table.md).
