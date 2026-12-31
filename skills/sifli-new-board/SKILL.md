---
name: sifli-new-board
description: Scaffold a new SiFli SDK board directory (and optional `_base` directory) non-interactively via `sdk.py new-board -c <config.json> -o customer/boards`. Use when asked to create/add a new board or asks "新建板子", "添加开发板", "创建板级目录", "new-board". Not for adding a new SF32LB57X chip part number (use `sf32lb57-add-part-number`).
---

# SiFli New Board (`sdk.py new-board`)

Workflow and schema constraints for creating a new board directory from an agent shell.

**CLI reference (source of truth):**
- `docs/source/en/app_development/sdk_cli/new_board.md`
- `tools/sdk_py_actions/new_board/schema/new-board.schema.json`
- `docs/source/en/app_development/create_board.md` (follow-up pinmux/peripheral customization)

## 1. Always Use Non-Interactive JSON Mode

Do **not** run bare `sdk.py new-board` in an agent shell: it launches interactive `questionary` prompts. Write the config JSON to a temporary path outside the repo and run:

```powershell
sdk.py new-board -c <path/to/board.json> -o customer/boards
```

The command refuses to overwrite any existing file and will not write outside the generated board/base directories.

## 2. Gather Hardware Facts First (Do Not Guess)

Ask the user for any missing value and cross-check against `tools/SiliconSchema/chips/` and `tools/sdk_py_actions/new_board/schema/new-board.schema.json` before writing JSON:

- `chip_series`: `"52"`, `"56"`, `"57"`, or `"58"`.
- `chip_model`: exact part number matching an entry under `tools/SiliconSchema/chips/`.
- `board_name`: must match `^[a-z0-9][a-z0-9_-]*$`.
- `generate_base`: `true` creates `<board_name>_base`; `false` requires `base_name` pointing to an existing base board.
- `app_storage` (required) and `external_storage` (optional array):
  - `size_mb` (`>= 1`): **must be omitted** for internal SiP storage; **required** for external storage.
  - `block_size_kb` (`128` or `256`): `nand` only.
  - `pinmux_type` (`type0` / `type1`): 58-series external `mpi4` / `sdmmc1` only (required in `app_storage`, optional in `external_storage`).
- `with_acpu`: series `57` only; requires SiP PSRAM, and with internal app storage the flash must fit the fixed partition layout including the `0x40000`-byte `acpu` partition.

## 3. After Scaffolding

1. Remove the temporary JSON file if it was created only for this run.
2. Complete board-specific pinmux and peripheral setup per `docs/source/en/app_development/create_board.md`.
3. Verify the new board builds with `sdk.py -C <example_project> build --board <board_name>` (and check `sdk.py -C <example_project> ptab usage --board <board_name>` for PTAB v3 projects).
