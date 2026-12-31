# sdk.py python-deps

`sdk.py python-deps` 用于维护 SDK 的 Python 依赖锁文件（`tools/locks/<profile>/pyproject.toml` 和 `uv.lock`）。当前提供 `add` 子命令。

## 1. `sdk.py python-deps add`

向指定 profile 的 `pyproject.toml` 添加一个或多个新的 Python 依赖，并重新生成对应的 `uv.lock`。

```text
sdk.py python-deps add [--profile PROFILE] REQUIREMENTS...
```

| 参数 | 含义 |
| --- | --- |
| `--profile TEXT` | 目标 SDK profile 名称，默认 `default`。 |
| `REQUIREMENTS...`（必填） | 一个或多个 PEP 508 依赖声明（如 `tabulate>=0.9`），可一次传多个。 |

### 行为与回滚

- **仅支持新增依赖**：若同一条命令内出现重复包名，或该包已存在于目标 profile 的 `pyproject.toml` 中，命令会直接报用法错误并拒绝写入。
- **锁定命令**：写入 `tools/locks/<profile>/pyproject.toml` 后，调用 `uv lock --project tools/locks/<profile> --default-index https://pypi.org/simple --index-strategy first-index` 更新 `uv.lock`。
- **失败自动回滚**：若 `uv lock` 或更新过程中出错，会自动将 `pyproject.toml` 和 `uv.lock` 恢复到修改前的内容。
- **生效方式**：更新完成后，需重新执行 `.\install.ps1 --profile <profile>`（Windows）或 `./install.sh --profile <profile>`（Linux/macOS），并再次激活环境（`export.ps1` / `export.sh`）。

## 2. 示例

```powershell
# 向默认 profile 添加依赖
sdk.py python-deps add "tabulate>=0.9"

# 向自定义 profile 一次添加多个依赖（假设已存在 tools/locks/dev）
sdk.py python-deps add --profile dev "pytest>=8.0" "ruff>=0.6"

# 使新依赖在当前 SDK 环境中生效（Windows PowerShell）
.\install.ps1 --profile default
. .\export.ps1
```
