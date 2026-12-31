# SPDX-FileCopyrightText: 2022-2024 Espressif Systems (Shanghai) CO LTD
# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0

from __future__ import annotations

import glob
import multiprocessing
import os
import shutil
import sys
from typing import Dict
from typing import Mapping
from typing import Optional
from typing import Tuple

import click

from sdk_py_actions import target_config
from sdk_py_actions.cli.context import SdkContext
from sdk_py_actions.cli.registry import CommandRegistry
from sdk_py_actions.errors import EnvironmentError as SdkEnvironmentError
from sdk_py_actions.errors import FatalError
from sdk_py_actions.errors import UsageError

EXTENSION_ID = "core"
EXTENSION_VERSION = "2.2.0"
EXTENSION_API_VERSION = 2
MIN_SDK_VERSION = None


def _read_project_config(project_dir: str) -> Dict[str, Optional[str]]:
    return target_config.read_project_config(project_dir, strict=True)


def _write_project_config(project_dir: str, board: Optional[str], board_search_path: Optional[str]) -> None:
    target_config.write_project_config(project_dir, board=board, board_search_path=board_search_path)


def resolve_board_options(
    project_dir: str,
    board: Optional[str],
    board_search_path: Optional[str],
    require_board: bool,
    *,
    env: Optional[Mapping[str, str]] = None,
    allow_env: bool = True,
) -> Tuple[Optional[str], Optional[str]]:
    return target_config.resolve_board_options(
        project_dir,
        board=board,
        board_search_path=board_search_path,
        env=env,
        require_board=require_board,
        allow_env=allow_env,
    )


def _format_port_baud_source(port_source: Optional[str], baud_source: str) -> str:
    if port_source and port_source == baud_source:
        return f"  [{port_source}]"
    if port_source:
        return f"  [port: {port_source}; baud: {baud_source}]"
    return f"  [baud: {baud_source}]"


def _print_target_config(sdk_ctx: SdkContext) -> None:
    cfg = target_config.load_target_config(sdk_ctx.project_dir, sdk_ctx.env, strict=True)
    effective_board, effective_search = resolve_board_options(
        sdk_ctx.project_dir,
        board=None,
        board_search_path=None,
        require_board=False,
        env=sdk_ctx.env,
        allow_env=True,
    )
    board_source = cfg.board_source or (
        "env:MENUCONFIG_BOARD"
        if effective_board and sdk_ctx.env.get("MENUCONFIG_BOARD")
        else None
    )
    search_source = cfg.board_search_path_source or (
        "env:MENUCONFIG_BOARD_SEARCH_PATH"
        if effective_search and sdk_ctx.env.get("MENUCONFIG_BOARD_SEARCH_PATH")
        else None
    )

    click.echo(f"Workspace config : {cfg.workspace_config_path or '(not set)'}")
    click.echo(f"Project config   : {cfg.project_config_path or '(not set)'}")
    click.echo(f"Board            : {effective_board or '(not set)'}" + (f"  [{board_source}]" if board_source else ""))
    if effective_search:
        click.echo(f"Board search path: {effective_search}" + (f"  [{search_source}]" if search_source else ""))
    if cfg.testbed:
        click.echo(f"Testbed          : {cfg.testbed}  [{cfg.testbed_source}]")
    if cfg.lab_config:
        click.echo(f"Lab config       : {cfg.lab_config}  [{cfg.lab_config_source}]")

    if effective_board:
        try:
            hw = target_config.resolve_hardware(
                sdk_ctx.project_dir,
                sdk_ctx.env,
                board_name=effective_board,
                switched_board=False,
                cfg=cfg,
            )
            if hw.lab_config_path:
                click.echo(f"Lab match        : {hw.testbed_id}  [{hw.lab_config_path}]")
            click.echo(f"Transport        : {hw.transport}  [{hw.transport_source}]")
            click.echo(
                f"Flash port/baud  : {hw.flash_port or '(not set)'} @ {hw.flash_baud}"
                + _format_port_baud_source(hw.flash_port_source, hw.flash_baud_source)
            )
            click.echo(
                f"Console port/baud: {hw.console_port or '(not set)'} @ {hw.console_baud}"
                + _format_port_baud_source(hw.console_port_source, hw.console_baud_source)
            )
        except (UsageError, SdkEnvironmentError, FatalError) as exc:
            click.echo(f"Lab/hardware err : {exc}")


def set_target_callback(
    sdk_ctx: SdkContext,
    board: Optional[str] = None,
    board_search_path: Optional[str] = None,
    testbed: Optional[str] = None,
    lab_config: Optional[str] = None,
    protocol: Optional[str] = None,
    port: Optional[str] = None,
    baud: Optional[int] = None,
    local: bool = False,
    show: bool = False,
    clear: bool = False,
) -> None:
    if board is not None:
        board = board.strip()
        if not board:
            raise UsageError("Board name cannot be empty.")

    if baud is not None and baud <= 0:
        raise UsageError("--baud/-b must be a positive integer.")

    updates: Dict[str, object] = {}
    if board is not None:
        updates["board"] = board
    if board_search_path is not None:
        updates["board_search_path"] = board_search_path
    if testbed is not None:
        updates["testbed"] = testbed.strip()
    if lab_config is not None:
        updates["lab_config"] = lab_config.strip()
    if protocol is not None:
        updates["transport"] = protocol.lower()
    if port is not None:
        updates["port"] = port.strip()
    if baud is not None:
        updates["baud"] = baud

    if show and clear:
        raise UsageError("--show and --clear cannot be used together.")
    if show and local:
        raise UsageError("--show displays merged effective config and cannot be combined with --local.")
    if (show or clear) and updates:
        raise UsageError("--show/--clear cannot be combined with target configuration values.")

    if show:
        _print_target_config(sdk_ctx)
        return

    config_path = (
        os.path.join(os.path.realpath(sdk_ctx.project_dir), target_config.PROJECT_CONFIG_FILENAME)
        if local
        else target_config.resolve_workspace_write_path(sdk_ctx.project_dir, sdk_ctx.env)
    )
    scope_label = "project" if local else "workspace"

    if clear:
        removed = target_config.clear_target_config(config_path)
        if removed:
            print(f"Cleared {scope_label} target config: {config_path}")
        else:
            print(f"No {scope_label} target config found at: {config_path}")
        return

    if not updates:
        raise UsageError(
            "Provide a board name or at least one setting "
            "(e.g. --port, --transport, --baud, --testbed, --lab-config), "
            "or pass --show / --clear."
        )

    remove_keys: tuple[str, ...] = ()
    if board is not None:
        existing = target_config.read_toml_file(config_path, strict=True)
        old_board = existing.get("board")
        board_changed = (
            isinstance(old_board, str)
            and old_board.strip()
            and target_config.normalize_board_base(old_board) != target_config.normalize_board_base(board)
        )
        if board_changed:
            remove_keys = tuple(
                key
                for key in ("testbed", "transport", "port", "baud")
                if key in existing and key not in updates
            )

    target_config.save_target_config(config_path, updates, remove_keys=remove_keys)
    print(f"Saved {scope_label} target config: {config_path}")
    for key, value in updates.items():
        print(f"  {key} = {value}")
    if remove_keys:
        print(f"  (cleared stale {', '.join(remove_keys)})")


def menuconfig_callback(
    sdk_ctx: SdkContext,
    board: Optional[str] = None,
    board_search_path: Optional[str] = None,
) -> None:
    board, board_search_path = resolve_board_options(
        sdk_ctx.project_dir,
        board=board,
        board_search_path=board_search_path,
        require_board=False,
        env=sdk_ctx.env,
    )

    menuconfig_path = os.path.join(os.environ["SIFLI_SDK_PATH"], "tools", "kconfig", "menuconfig.py")
    cmd = [sys.executable, menuconfig_path]
    if board:
        cmd.extend(["--board", board])
    if board_search_path:
        cmd.extend(["--board_search_path", board_search_path])

    sdk_ctx.runner.run(cmd, cwd=sdk_ctx.project_dir)


def _resolve_jobs(jobs: Optional[int]) -> int:
    if jobs not in (None, 0):
        return jobs

    try:
        return multiprocessing.cpu_count()
    except NotImplementedError:
        return 1


def build_command(
    board: str,
    board_search_path: Optional[str],
    jobs: Optional[int],
    target: Optional[str],
) -> list[str]:
    cmd = ["scons", f"--board={board}"]
    if board_search_path:
        cmd.append(f"--board_search_path={board_search_path}")
    if target:
        cmd.append(target)
    cmd.append(f"-j{_resolve_jobs(jobs)}")
    return cmd


def build_callback(
    sdk_ctx: SdkContext,
    board: Optional[str] = None,
    board_search_path: Optional[str] = None,
    jobs: Optional[int] = None,
) -> None:
    board, board_search_path = resolve_board_options(
        sdk_ctx.project_dir,
        board=board,
        board_search_path=board_search_path,
        require_board=True,
        env=sdk_ctx.env,
    )

    if not board:
        raise UsageError('Board name is required. Use "--board" or run "sdk.py set-target <board>".')

    sdk_ctx.runner.run(build_command(board, board_search_path, jobs, target=None), cwd=sdk_ctx.project_dir)


def build_target_callback(
    sdk_ctx: SdkContext,
    target: str,
    board: Optional[str] = None,
    board_search_path: Optional[str] = None,
    jobs: Optional[int] = None,
) -> None:
    if not target:
        raise UsageError("Build target is required")

    board, board_search_path = resolve_board_options(
        sdk_ctx.project_dir,
        board=board,
        board_search_path=board_search_path,
        require_board=True,
        env=sdk_ctx.env,
    )

    if not board:
        raise UsageError('Board name is required. Use "--board" or run "sdk.py set-target <board>".')

    sdk_ctx.runner.run(build_command(board, board_search_path, jobs, target=target), cwd=sdk_ctx.project_dir)


def export_codebase_callback(
    sdk_ctx: SdkContext,
    board: Optional[str] = None,
    board_search_path: Optional[str] = None,
) -> None:
    board, board_search_path = resolve_board_options(
        sdk_ctx.project_dir,
        board=board,
        board_search_path=board_search_path,
        require_board=True,
        env=sdk_ctx.env,
    )

    if not board:
        raise UsageError('Board name is required. Use "--board" or run "sdk.py set-target <board>".')

    cmd = ["scons", f"--board={board}"]
    if board_search_path:
        cmd.append(f"--board_search_path={board_search_path}")
    cmd.extend(["--target=json", "-s"])

    sdk_ctx.runner.run(cmd, cwd=sdk_ctx.project_dir)


def fullclean_callback(sdk_ctx: SdkContext) -> None:
    board, _ = resolve_board_options(
        sdk_ctx.project_dir,
        board=None,
        board_search_path=None,
        require_board=False,
        env=sdk_ctx.env,
        allow_env=False,
    )
    if not board:
        raise UsageError('No board configured. Please run "sdk.py set-target <board>" first.')

    patterns = [
        os.path.join(sdk_ctx.project_dir, f"build_{board}"),
        os.path.join(sdk_ctx.project_dir, f"build_{board}_*"),
    ]

    removed_dirs = []
    project_root = os.path.realpath(sdk_ctx.project_dir)
    for pattern in patterns:
        for path in glob.glob(pattern):
            if not os.path.isdir(path):
                continue

            abs_path = os.path.realpath(path)
            if os.path.commonpath([project_root, abs_path]) != project_root:
                continue
            if abs_path == project_root:
                continue

            shutil.rmtree(abs_path)
            removed_dirs.append(abs_path)
            print(f"Removed {abs_path}")

    if not removed_dirs:
        print(f'No build directories matching "build_{board}_*" found in {sdk_ctx.project_dir}')


def register(registry: CommandRegistry) -> None:
    # Do not pass envvar= to Click: project/workspace configs must take precedence
    # over MENUCONFIG_BOARD / MENUCONFIG_BOARD_SEARCH_PATH.
    board_options = [
        {
            "names": ["--board"],
            "help": "Board name. Fallback order: .project.toml, .sifli/config.toml, MENUCONFIG_BOARD.",
            "default": None,
        },
        {
            "names": ["--board-search-path", "--board_search_path"],
            "help": "Board search path. Fallback order: .project.toml, .sifli/config.toml, MENUCONFIG_BOARD_SEARCH_PATH.",
            "default": None,
        },
    ]

    jobs_option = {
        "names": ["-j", "--jobs"],
        "help": "Number of parallel jobs for scons. If omitted, CPU count is used.",
        "type": int,
        "default": None,
    }

    registry.command(
        path="set-target",
        callback=set_target_callback,
        help="Set target configuration in workspace .sifli/config.toml (or project .project.toml with --local).",
        arguments=[{"names": ["board"], "required": False, "default": None}],
        options=[
            {
                "names": ["--board-search-path", "--board_search_path"],
                "help": "Board search path.",
                "default": None,
            },
            {
                "names": ["--testbed"],
                "help": "Testbed ID in lab.yaml when multiple testbeds match the board.",
                "default": None,
            },
            {
                "names": ["--lab-config"],
                "help": "Path or filename of lab.yaml (defaults to ~/.sifli/lab/lab.yaml).",
                "default": None,
            },
            {
                "names": ["-t", "--transport", "-u", "--protocol", "protocol"],
                "help": "Default flash transport for real boards. Aliases: -u, --protocol.",
                "type": click.Choice(["uart", "jlink"], case_sensitive=False),
                "default": None,
            },
            {
                "names": ["-p", "--port"],
                "help": "Default serial port for UART flash or serial monitor.",
                "default": None,
            },
            {
                "names": ["-b", "--baud"],
                "help": "Default baud rate for UART flash and serial monitor.",
                "type": int,
                "default": None,
            },
            {
                "names": ["--local"],
                "help": "Write to or clear project .project.toml instead of workspace .sifli/config.toml.",
                "is_flag": True,
                "default": False,
            },
            {
                "names": ["--show"],
                "help": "Show effective merged target configuration and sources.",
                "is_flag": True,
                "default": False,
            },
            {
                "names": ["--clear"],
                "help": "Remove workspace .sifli/config.toml (or project .project.toml with --local).",
                "is_flag": True,
                "default": False,
            },
        ],
    )

    registry.command(
        path="menuconfig",
        callback=menuconfig_callback,
        help='Run "menuconfig" project configuration tool.',
        options=board_options,
    )

    registry.command(
        path="build",
        callback=build_callback,
        help="Build project with scons.",
        options=board_options + [jobs_option],
    )

    registry.command(
        path="build-target",
        callback=build_target_callback,
        help="Build a specific scons target.",
        arguments=[{"names": ["target"], "required": True}],
        options=board_options + [jobs_option],
    )

    registry.command(
        path="export-codebase",
        callback=export_codebase_callback,
        help="Export the source and header file index for the configured board.",
        options=board_options,
    )

    registry.command(
        path="fullclean",
        callback=fullclean_callback,
        help="Remove build directories for the configured board.",
    )
