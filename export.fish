# This script should be sourced, not executed.

if not status --is-interactive
    echo "This script should be sourced, not executed:"
    echo "source $(status --current-filename)"
    exit 1
end

set -l sdk_path (cd (dirname (status --current-filename)); and pwd -P)
set -gx SIFLI_SDK_PATH $sdk_path

function show_help
    echo "usage: source $(status --current-filename) [--profile PROFILE] [-t TOOLCHAIN]"
    echo ""
    echo "Activate the installed SiFli-SDK environment in the current fish shell."
    echo ""
    echo "options:"
    echo "  --profile PROFILE      profile to export, defaults to \"default\""
    echo "  -t, --toolchain TOOLCHAIN"
    echo "                         toolchain to export: gcc (default); Keil is Windows-only"
    echo "  -h, --help             show this help message and exit"
end

for arg in $argv
    if test "$arg" = "-h" -o "$arg" = "--help"
        show_help
        return 0
    end
end

set -l mirror_china (string lower -- $SIFLI_SDK_MIRROR_CHINA)
switch $mirror_china
    case 1 true yes on
        set -gx SIFLI_SDK_GITHUB_ASSETS "https://downloads.sifli.com/github_assets"
        set -gx SIFLI_SDK_PYPI_DEFAULT_INDEX "https://mirrors.ustc.edu.cn/pypi/simple"
        set -gx UV_PYTHON_DOWNLOADS_JSON_URL "https://uv.agentsmirror.com/metadata/python-downloads.json"
end

if not command -q uv
    echo "ERROR: uv was not found in PATH. Please install uv before running export.fish." >&2
    return 1
end

set -l export_output (uv run --with rich --with tomli_w --python 3.13 --no-project "$sdk_path/tools/sdk_env.py" export --shell fish $argv)
if test $status -ne 0
    return 1
end

set -l script_path $export_output[-1]
if not test -f "$script_path"
    echo "ERROR: export helper did not return a valid script path." >&2
    return 1
end

source "$script_path"
