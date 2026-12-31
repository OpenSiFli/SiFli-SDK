# 分区表命令（ptab / ftab-dump）

本页介绍 `sdk.py` 中与分区表和 Flash Table 相关的命令行工具：`sdk.py ptab`（PTAB v3 导出与空间占用检查）和 `sdk.py ftab-dump`（解析编译产物 `ftab.bin`）。

## 1. `sdk.py ptab export`

将基础 `ptab.yaml` 与工程内的芯片级（`<chip>/ptab.overlay.yaml`）及板卡级（`<board>/ptab.overlay.yaml`）overlay 合并，执行校验并导出最终生效的 PTAB v3 YAML（仅支持 PTAB v3 工程）。

```text
sdk.py [-C <工程目录>] ptab export [选项]
```

| 参数 | 含义 |
| --- | --- |
| `--board TEXT` | 目标板名；省略时按 `.project.toml` → `.sifli/config.toml` 回退（不读取 `MENUCONFIG_BOARD`）。 |
| `--board-search-path, --board_search_path TEXT` | 额外板卡搜索路径；省略时按 `.project.toml` → `.sifli/config.toml` 回退。 |
| `-o, --output FILE` | 将最终生效的 YAML 写入指定文件；省略时输出到 stdout，overlay 摘要与校验结果始终输出到 stderr。 |
| `-s, --strict` | 将校验警告视为错误。 |

> **兼容别名**：保留隐藏别名 `sdk.py ptab-export`，参数与 `sdk.py ptab export` 相同。

## 2. `sdk.py ptab usage`

展示 PTAB v3 最终生效的存储区和执行区占用、空闲间隙与重叠情况（仅支持 PTAB v3 工程）。

```text
sdk.py [-C <工程目录>] ptab usage [选项]
```

| 参数 | 含义 |
| --- | --- |
| `--board TEXT` | 目标板名；省略时按 `.project.toml` → `.sifli/config.toml` 回退（不读取 `MENUCONFIG_BOARD`）。 |
| `--board-search-path, --board_search_path TEXT` | 额外板卡搜索路径；省略时按 `.project.toml` → `.sifli/config.toml` 回退。 |
| `-f, --format [layout\|table\|json]` | 输出格式：`layout`（默认，含字符进度条与明细表）、`table`（仅表格）或 `json`。 |
| `-s, --strict` | 将校验警告视为错误。 |

## 3. `sdk.py ftab-dump`

解析编译后生成的 `ftab.bin`，可读地展示 **Partition Table Entries**（分区表项）、**Image Description Table**（镜像描述表）和 **Image Index Table**（镜像索引表）。

```text
sdk.py [-C <工程目录>] ftab-dump [选项]
```

| 参数 | 含义 |
| --- | --- |
| `-p, --path PATH` | `ftab.bin` 文件路径；省略时在工程目录下查找 `build_*/ftab.bin`。 |
| `-f, --format [table\|json]` | 输出格式：`table`（默认）或 `json`。 |

## 4. 示例

```powershell
# 导出最终生效的 PTAB v3 YAML（并将警告视为错误）
sdk.py ptab export --board sf32lb52-lcd_n16r8_hcpu -o ptab.effective.yaml --strict

# 查看分区占用布局或输出 JSON
sdk.py ptab usage
sdk.py ptab usage -f json

# 解析构建目录中的 ftab.bin
sdk.py ftab-dump
sdk.py ftab-dump -p build_sf32lb52-lcd_a128r16_hcpu/ftab.bin -f json
```

延伸阅读：[分区表 v3](../../middleware/partition_table_v3.md)、[分区表](../../middleware/partition_table.md)。
