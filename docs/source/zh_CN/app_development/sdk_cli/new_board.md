# sdk.py new-board

`sdk.py new-board` 用于快速生成新板卡目录（及可选的 `<board_name>_base` 基础目录），支持**交互式问答**（需安装 `questionary`）和 **JSON 配置文件**两种方式。

```text
sdk.py new-board [选项]
```

## 1. 参数说明

| 参数 | 含义 |
| --- | --- |
| `-c, --config FILE` | JSON 配置文件路径，用于非交互式创建板卡（文件必须存在）。省略时进入交互模式。 |
| `-o, --output-dir DIRECTORY` | 输出根目录（板卡目录和可选的 base 目录会创建在该目录下）。默认是当前终端目录。 |

> **安全约束**：命令拒绝覆盖任何已存在的目标文件，也不会向板卡/base 目录之外写入文件。

## 2. JSON 配置字段

配置文件需符合 `tools/sdk_py_actions/new_board/schema/new-board.schema.json`。主要顶层字段如下：

| 字段 | 必填 | 说明 |
| --- | --- | --- |
| `chip_series` | 是 | 芯片系列：`"52"`、`"56"`、`"57"`、`"58"`。 |
| `chip_model` | 是 | 具体芯片料号（需与 `tools/SiliconSchema/chips/` 中的型号匹配）。 |
| `app_storage` | 是 | 应用存储配置对象，含必填的 `type`（`nor`/`nand`/`sdmmc`）与 `port`（`mpi1`–`mpi5`、`sdmmc1`–`sdmmc2`）；`size_mb`（≥1）在内部 SiP 存储上必须省略、外部存储上必填；`block_size_kb`（`128` 或 `256`）仅限 `nand`；`pinmux_type`（`type0`/`type1`）仅 58 系列外部 `mpi4`/`sdmmc1` 支持且必填。 |
| `board_name` | 是 | 板卡名称，须匹配 `^[a-z0-9][a-z0-9_-]*$`。 |
| `generate_base` | 是 | 布尔值。为 `true` 时同时生成 `<board_name>_base`；为 `false` 时须指定 `base_name` 复用已有 base 目录。 |
| `base_name` | 条件 | 当 `generate_base` 为 `false` 时必填，指定复用的基础板名。 |
| `external_storage` | 否 | 外部存储数组，每项含必填的 `type`、`port`、`size_mb`（≥1）；可选 `block_size_kb`（仅限 `nand`）和 `pinmux_type`（仅 58 系列 `mpi4`/`sdmmc1` 支持，非必填）。 |
| `with_acpu` | 否 | 布尔值。仅支持 `57` 系列，且要求芯片具备 SiP PSRAM；若使用内部存储，须能容纳含 `0x40000` 字节 `acpu` 分区在内的完整正常固定分区布局（例如 `57` 系列 NOR 需 ≥ `0x00EE8000` 字节）。 |

## 3. 示例

```powershell
# 交互式创建（在当前目录输出）
sdk.py new-board

# 使用 JSON 配置在 customer/boards 下非交互式创建
sdk.py new-board -c board.json -o customer/boards
```

最小 `board.json` 示例（实际 `chip_model` 和存储参数请按硬件选型填写）：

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

手工创建或二次调整板卡目录请参考 [创建板子](../create_board.md)。
