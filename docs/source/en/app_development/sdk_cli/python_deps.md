# sdk.py python-deps

`sdk.py python-deps` maintains the SDK's Python dependency lock files (`tools/locks/<profile>/pyproject.toml` and `uv.lock`). It currently provides the `add` subcommand.

## 1. `sdk.py python-deps add`

Add one or more new Python dependencies to a profile's `pyproject.toml` and regenerate its `uv.lock`.

```text
sdk.py python-deps add [--profile PROFILE] REQUIREMENTS...
```

| Option / Argument | Meaning |
| --- | --- |
| `--profile TEXT` | Target SDK profile name, default `default`. |
| `REQUIREMENTS...` (required) | One or more PEP 508 requirement specifications (for example, `tabulate>=0.9`). |

### Behavior and Rollback

- **New dependencies only**: Rejects duplicate package names in the same invocation or packages already listed in the profile's `pyproject.toml` with a usage error.
- **Lock command**: After updating `tools/locks/<profile>/pyproject.toml`, runs `uv lock --project tools/locks/<profile> --default-index https://pypi.org/simple --index-strategy first-index` to refresh `uv.lock`.
- **Automatic rollback**: If updating or `uv lock` fails, both `pyproject.toml` and `uv.lock` are restored to their previous contents.
- **Activating changes**: Re-run `.\install.ps1 --profile <profile>` (Windows) or `./install.sh --profile <profile>` (Linux/macOS) and re-export the environment (`export.ps1` / `export.sh`) to install the new packages.

## 2. Examples

```powershell
# Add a dependency to the default profile
sdk.py python-deps add "tabulate>=0.9"

# Add multiple dependencies to a custom profile (assuming tools/locks/dev exists)
sdk.py python-deps add --profile dev "pytest>=8.0" "ruff>=0.6"

# Apply the updated lock to the active SDK environment (Windows PowerShell)
.\install.ps1 --profile default
. .\export.ps1
```
