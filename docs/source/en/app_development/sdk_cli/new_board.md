# sdk.py new-board

`sdk.py new-board` scaffolds a new board directory (and an optional `<board_name>_base` directory) from **interactive prompts** (requires `questionary`) or a **JSON config file**.

```text
sdk.py new-board [OPTIONS]
```

## 1. Options

| Option | Meaning |
| --- | --- |
| `-c, --config FILE` | Path to a JSON config file for non-interactive board creation (must exist). If omitted, interactive prompts run. |
| `-o, --output-dir DIRECTORY` | Root directory where the board and optional base directories are created. Defaults to the current working directory. |

> **Safety**: The command refuses to overwrite any existing target file and will not write outside the board/base directories.

## 2. JSON Configuration Fields

Config files must conform to `tools/sdk_py_actions/new_board/schema/new-board.schema.json`. Key top-level fields:

| Field | Required | Description |
| --- | --- | --- |
| `chip_series` | Yes | Chip series: `"52"`, `"56"`, `"57"`, or `"58"`. |
| `chip_model` | Yes | Exact chip part number (matching an entry under `tools/SiliconSchema/chips/`). |
| `app_storage` | Yes | Object with required `type` (`nor`/`nand`/`sdmmc`) and `port` (`mpi1`–`mpi5`, `sdmmc1`–`sdmmc2`); `size_mb` (≥1) must be omitted for internal SiP storage and is required for external storage; `block_size_kb` (`128` or `256`) is for `nand` only; `pinmux_type` (`type0`/`type1`) is supported and required only for 58-series external `mpi4`/`sdmmc1`. |
| `board_name` | Yes | Board name matching `^[a-z0-9][a-z0-9_-]*$`. |
| `generate_base` | Yes | Boolean. `true` generates `<board_name>_base`; `false` requires `base_name` to reuse an existing base board. |
| `base_name` | Conditional | Required when `generate_base` is `false`; names the existing base board to reuse. |
| `external_storage` | No | Array of external storage objects, each with required `type`, `port`, and `size_mb` (≥1), plus optional `block_size_kb` (`nand` only) and `pinmux_type` (58-series `mpi4`/`sdmmc1` only, optional). |
| `with_acpu` | No | Boolean. Supported on series `57` only and requires SiP PSRAM; with internal app storage, the device must fit the full normal fixed partition layout including the `0x40000`-byte `acpu` partition (e.g., ≥ `0x00EE8000` bytes for series `57` NOR). |

## 3. Examples

```powershell
# Interactive prompts (writes into the current directory)
sdk.py new-board

# Non-interactive creation from JSON under customer/boards
sdk.py new-board -c board.json -o customer/boards
```

Minimal `board.json` example (replace `chip_model` and storage fields to match your hardware):

```json
{
  "chip_series": "52",
  "chip_model": "SF32LB52GUC6",
  "app_storage": {
    "type": "nor",
    "port": "mpi2",
    "size_mb": 16
  },
  "board_name": "my-52-board",
  "generate_base": true
}
```

For manual board creation or follow-up edits, see [Creating a Board](../create_board.md).
