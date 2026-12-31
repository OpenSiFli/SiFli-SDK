# -*- coding:utf-8 -*-
# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""``sdk.py run`` -- run firmware on a local board or under QEMU.

Dispatches directly to three concrete execution paths:

* **board** (real board without ``--qemu``): flash locally via
  :mod:`sdk_py_actions.flash_ext` (``uart`` or ``jlink``) and optionally open
  an interactive ``pyserial`` miniterm console (``--monitor``).
* **qemu** (``qemu_*`` boards or ``SOC_QEMU`` builds): run on ``mps2-an505``
  with ``-display none -serial stdio``.
* **qemu_system** (real board with ``--qemu``): derive the SiFli full-chip
  QEMU command via :mod:`lab.runner.backends.qemu_board` and run it directly
  attached to the user's terminal (without QMP or qtest automation hooks;
  active-low keys may therefore read as pressed).
"""

from __future__ import annotations

import os
import shlex
import subprocess
import sys
from typing import List
from typing import Optional
from typing import Sequence
from typing import Tuple

import click

# `sdk.py` puts tools/sdk_py_actions on sys.path; the sibling packages reused
# here (lab.runner.backends.*) live under tools/.
_TOOLS_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

from lab.runner.backends import select_backend_name  # noqa: E402
from lab.runner.backends.qemu import ELF_NAME  # noqa: E402
from lab.runner.backends.qemu import build_qemu_command  # noqa: E402
from lab.runner.backends.qemu import find_qemu  # noqa: E402
from lab.runner.backends.qemu_board import build_command as build_qemu_system_command  # noqa: E402
from lab.runner.backends.qemu_board import derive_board_config  # noqa: E402
from lab.runner.backends.qemu_board import parse_rtconfig_h  # noqa: E402
from lab.runner.backends.qemu_system import ensure_machine_supported  # noqa: E402
from lab.runner.errors import BackendError  # noqa: E402
from sdk_py_actions import core_ext  # noqa: E402
from sdk_py_actions import flash_ext  # noqa: E402
from sdk_py_actions import target_config  # noqa: E402
from sdk_py_actions.cli.context import SdkContext  # noqa: E402
from sdk_py_actions.cli.registry import CommandRegistry  # noqa: E402
from sdk_py_actions.errors import CommandExecutionError  # noqa: E402
from sdk_py_actions.errors import EnvironmentError as SdkEnvironmentError  # noqa: E402
from sdk_py_actions.errors import UsageError  # noqa: E402

EXTENSION_ID = "run"
EXTENSION_VERSION = "1.0.0"
EXTENSION_API_VERSION = 2
MIN_SDK_VERSION = None

_CORE_SUFFIXES = target_config.CORE_SUFFIXES
_BUILD_PREFIX = "build_"


def _board_name_from_build_dir(build_dir: str) -> Optional[str]:
    base = os.path.basename(os.path.normpath(build_dir))
    if base.startswith(_BUILD_PREFIX) and len(base) > len(_BUILD_PREFIX):
        return base[len(_BUILD_PREFIX) :]
    return None


def _is_path_like(value: str) -> bool:
    return (
        os.path.isabs(value)
        or os.sep in value
        or (os.altsep is not None and os.altsep in value)
    )


def _is_soc_qemu_build(build_dir: str) -> bool:
    rtconfig_path = os.path.join(build_dir, "rtconfig.h")
    if not os.path.isfile(rtconfig_path):
        return False
    try:
        defines = parse_rtconfig_h(rtconfig_path)
    except BackendError:
        return False
    value = defines.get("SOC_QEMU")
    if value is None:
        return False
    return value.strip().strip("()") not in ("", "0", "n", "N")


def _find_board_build_dir(project_dir: str, board_name: str) -> Optional[str]:
    candidates = [os.path.join(project_dir, f"{_BUILD_PREFIX}{board_name}")]
    if not board_name.endswith(_CORE_SUFFIXES):
        candidates.append(
            os.path.join(project_dir, f"{_BUILD_PREFIX}{board_name}_hcpu")
        )
    for candidate in candidates:
        if os.path.isdir(candidate):
            return os.path.realpath(candidate)
    return None


def _determine_mode(
    board_name: Optional[str],
    build_dir: Optional[str],
    use_qemu: bool,
) -> str:
    if build_dir is not None and _is_soc_qemu_build(build_dir):
        return "qemu"
    if board_name and select_backend_name(board_name) == "qemu":
        return "qemu"
    if use_qemu:
        return "qemu_system"
    return "board"


def _validate_mode_options(
    mode: str,
    *,
    protocol: Optional[str],
    port: Optional[str],
    baud: Optional[int],
    monitor: bool,
    qemu_root: Optional[str],
    display: Optional[str],
    qemu_arg: Sequence[str],
) -> None:
    if mode in ("qemu", "qemu_system"):
        if protocol is not None:
            raise UsageError(
                f"--transport/-t (--protocol/-u) is only valid for real board runs, not {mode}"
            )
        if port is not None:
            raise UsageError(f"--port/-p is only valid for real board runs, not {mode}")
        if baud is not None:
            raise UsageError(f"--baud/-b is only valid for real board runs, not {mode}")
        if monitor:
            raise UsageError(f"--monitor/-m is only valid for real board runs, not {mode}")
        if display is not None and not display.strip():
            raise UsageError("--display cannot be empty")
        if mode == "qemu" and display is not None and display.strip().lower() != "none":
            raise UsageError(
                f'--display "{display}" is not supported for mps2-an505 qemu mode; '
                'only "none" is supported'
            )
        return

    if qemu_root is not None:
        raise UsageError("--qemu-root requires a QEMU run (qemu_* board or --qemu)")
    if display is not None:
        raise UsageError("--display requires a QEMU run (qemu_* board or --qemu)")
    if qemu_arg:
        raise UsageError("--qemu-arg requires a QEMU run (qemu_* board or --qemu)")
    if baud is not None and baud <= 0:
        raise UsageError("--baud/-b must be a positive integer")


def _resolve_board_hardware(
    sdk_ctx: SdkContext,
    *,
    device: Optional[str],
    board_name: Optional[str],
    protocol: Optional[str],
    port: Optional[str],
    baud: Optional[int],
    monitor: bool,
) -> target_config.ResolvedBoardHardware:
    cfg = target_config.load_target_config(sdk_ctx.project_dir, sdk_ctx.env, strict=True)
    effective_board = board_name or cfg.board
    switched_board = (
        cfg.board is not None
        and effective_board is not None
        and target_config.normalize_board_base(effective_board)
        != target_config.normalize_board_base(cfg.board)
    )
    hw = target_config.resolve_hardware(
        sdk_ctx.project_dir,
        sdk_ctx.env,
        board_name=effective_board,
        switched_board=switched_board,
        transport=protocol,
        port=port,
        baud=baud,
        cfg=cfg,
        check_console_port=monitor,
    )
    if hw.transport not in ("uart", "jlink"):
        raise UsageError(f"Unsupported protocol: {hw.transport}")
    if hw.transport == "uart" and not hw.flash_port:
        raise UsageError("--port/-p is required when protocol is uart")
    if monitor and not hw.console_port:
        raise UsageError(
            "--port/-p (or console.port in lab.yaml) is required when using --monitor/-m"
        )
    return hw


def _extra_qemu_args(qemu_arg: Sequence[str]) -> List[str]:
    extra: List[str] = []
    raw_extra = os.environ.get("SIFLI_QEMU_EXTRA_ARGS", "")
    if raw_extra.strip():
        try:
            tokens = shlex.split(raw_extra, posix=(os.name != "nt"))
        except ValueError as exc:
            raise UsageError(f"Invalid SIFLI_QEMU_EXTRA_ARGS: {exc}") from exc
        if os.name == "nt":
            tokens = [
                token[1:-1]
                if len(token) >= 2
                and token[0] == token[-1]
                and token[0] in "\"'"
                else token
                for token in tokens
            ]
        extra.extend(tokens)
    extra.extend(str(item) for item in qemu_arg)
    return extra


def _resolve_build_target(
    project_dir: str,
    device: Optional[str],
    board_search_path: Optional[str],
    *,
    env: Optional[dict] = None,
) -> Tuple[str, Optional[str]]:
    if device is not None:
        cleaned = device.strip()
        if not cleaned:
            raise UsageError("--device/--board cannot be empty")
        if _is_path_like(cleaned):
            raise UsageError(
                "--build requires a board name for -d/--board, not a directory path"
            )
        direct_path = os.path.join(project_dir, cleaned)
        if os.path.isdir(direct_path):
            inferred = _board_name_from_build_dir(direct_path)
            if not inferred:
                raise UsageError(
                    f'--build cannot infer a board name from directory "{cleaned}"; '
                    "pass a board name instead"
                )
            board_name = inferred
        else:
            board_name = cleaned
        _, resolved_search_path = core_ext.resolve_board_options(
            project_dir,
            board=board_name,
            board_search_path=board_search_path,
            require_board=True,
            env=env,
        )
        return board_name, resolved_search_path

    board_name, resolved_search_path = core_ext.resolve_board_options(
        project_dir,
        board=None,
        board_search_path=board_search_path,
        require_board=True,
        env=env,
    )
    if not board_name:
        raise UsageError(
            'Board name is required for --build. Use "-d/--board" or run '
            '"sdk.py set-target <board>".'
        )
    return board_name, resolved_search_path


def _resolve_existing_target(
    sdk_ctx: SdkContext,
    device: Optional[str],
) -> Tuple[Optional[str], str]:
    project_dir = sdk_ctx.project_dir
    if device is not None:
        cleaned = device.strip()
        if not cleaned:
            raise UsageError("--device/--board cannot be empty")

        if os.path.isabs(cleaned) and os.path.isdir(cleaned):
            build_dir = os.path.realpath(cleaned)
            return _board_name_from_build_dir(build_dir), build_dir

        direct_path = os.path.join(project_dir, cleaned)
        if os.path.isdir(direct_path):
            build_dir = os.path.realpath(direct_path)
            return _board_name_from_build_dir(build_dir), build_dir

        if _is_path_like(cleaned):
            raise SdkEnvironmentError(f'Build directory does not exist: "{cleaned}"')

        build_dir = _find_board_build_dir(project_dir, cleaned)
        if build_dir is not None:
            return cleaned, build_dir

        raise SdkEnvironmentError(
            f'Cannot find build directory for board "{cleaned}" in "{project_dir}". '
            "Run build first or pass --build."
        )

    candidate = os.path.realpath(sdk_ctx.build_dir)
    if not os.path.isdir(candidate):
        raise SdkEnvironmentError(
            f'Configured build directory does not exist: "{candidate}". '
            "Please run build first, pass --build, use sdk.py set-target to "
            "update the target board, or pass -B/--build-dir or -d/--board."
        )

    board_name = _board_name_from_build_dir(candidate)
    if board_name is None:
        board_name, _ = core_ext.resolve_board_options(
            project_dir,
            board=None,
            board_search_path=None,
            require_board=False,
            env=sdk_ctx.env,
        )
    return board_name, candidate


def _format_command(command: Sequence[str]) -> str:
    return subprocess.list2cmdline(list(command)) if os.name == "nt" else shlex.join(command)


def _run_interactive(command: Sequence[str], cwd: str) -> None:
    cmd = list(command)
    try:
        process = subprocess.Popen(cmd, cwd=cwd)
    except FileNotFoundError as exc:
        raise SdkEnvironmentError(f"Executable not found: {cmd[0]}") from exc
    except OSError as exc:
        raise CommandExecutionError(
            f"Failed to start command {_format_command(cmd)}: {exc}"
        ) from exc

    try:
        returncode = process.wait()
    except KeyboardInterrupt:
        if process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                process.kill()
                try:
                    process.wait(timeout=5.0)
                except subprocess.TimeoutExpired:
                    pass
        return

    if returncode != 0:
        raise CommandExecutionError(
            f"Command failed with exit code {returncode}: {_format_command(cmd)}"
        )


def _run_board(
    sdk_ctx: SdkContext,
    build_dir: str,
    *,
    protocol: Optional[str],
    flash_port: Optional[str],
    flash_baud: int,
    console_port: Optional[str],
    console_baud: int,
    monitor: bool,
) -> None:
    effective_protocol = (protocol or "uart").lower()
    if effective_protocol == "uart":
        assert flash_port is not None
        flash_ext.flash_uart(
            sdk_ctx,
            build_dir=build_dir,
            port=flash_port,
            baud=flash_baud,
        )
    else:
        flash_ext.flash_jlink(sdk_ctx, build_dir=build_dir)

    if monitor:
        assert console_port is not None
        normalized_port = flash_ext.normalize_uart_port(console_port)
        click.echo(
            f"Opening serial monitor on {normalized_port} at {console_baud} baud "
            "(press Ctrl+] to exit)..."
        )
        # Hold DTR/RTS inactive so CH343P-style single-USB boards do not reset
        # back into ROM download mode when the monitor opens the port.
        _run_interactive(
            [
                sys.executable,
                "-m",
                "serial.tools.miniterm",
                normalized_port,
                str(console_baud),
                "--dtr",
                "0",
                "--rts",
                "0",
            ],
            cwd=build_dir,
        )


def _require_elf(build_dir: str, board_name: Optional[str]) -> str:
    elf = os.path.abspath(os.path.join(build_dir, ELF_NAME))
    if not os.path.isfile(elf):
        hint = (
            f"Build it with `scons --board={board_name}` or pass --build."
            if board_name
            else "Build it first or pass --build."
        )
        raise SdkEnvironmentError(f'No {ELF_NAME} in "{build_dir}". {hint}')
    return elf


def _run_qemu(
    build_dir: str,
    board_name: Optional[str],
    *,
    qemu_root: Optional[str],
    qemu_arg: Sequence[str],
) -> None:
    elf = _require_elf(build_dir, board_name)
    try:
        qemu_exe = find_qemu(qemu_root)
    except BackendError as exc:
        raise SdkEnvironmentError(str(exc)) from exc
    command = build_qemu_command(
        qemu_exe,
        elf,
        extra=_extra_qemu_args(qemu_arg),
    )
    click.echo(f"Using build directory: {build_dir}")
    click.echo(f"Running QEMU: {_format_command(command)}")
    _run_interactive(command, cwd=build_dir)


def _resolve_qemu_system_display(
    display: Optional[str],
    display_kind: str,
) -> Optional[str]:
    if display is not None:
        return display.strip()
    env_display = os.environ.get("SIFLI_QEMU_DISPLAY", "").strip()
    if env_display:
        return env_display
    if display_kind not in ("none", "unsupported"):
        return None
    return "none"


def _run_qemu_system(
    build_dir: str,
    board_name: Optional[str],
    *,
    qemu_root: Optional[str],
    display: Optional[str],
    qemu_arg: Sequence[str],
) -> None:
    if not board_name:
        raise UsageError(
            "Cannot infer board name from build directory for --qemu; "
            "pass -d/--board <board>."
        )
    elf = _require_elf(build_dir, board_name)
    try:
        cfg = derive_board_config(build_dir, board_name)
        qemu_exe = find_qemu(qemu_root)
        ensure_machine_supported(qemu_exe, cfg.machine)
    except BackendError as exc:
        raise SdkEnvironmentError(str(exc)) from exc

    resolved_display = _resolve_qemu_system_display(display, cfg.display_kind)
    command = build_qemu_system_command(
        cfg,
        qemu_exe,
        elf,
        qmp_port=None,
        display=resolved_display,
        extra=_extra_qemu_args(qemu_arg),
    )
    click.echo(f"Using build directory: {build_dir}")
    click.echo(f"Running full-chip QEMU: {_format_command(command)}")
    _run_interactive(command, cwd=build_dir)


def run_callback(
    sdk_ctx: SdkContext,
    device: Optional[str] = None,
    qemu: bool = False,
    build: bool = False,
    jobs: Optional[int] = None,
    board_search_path: Optional[str] = None,
    protocol: Optional[str] = None,
    port: Optional[str] = None,
    baud: Optional[int] = None,
    monitor: bool = False,
    qemu_root: Optional[str] = None,
    display: Optional[str] = None,
    qemu_arg: Tuple[str, ...] = (),
) -> None:
    if jobs is not None and not build:
        raise UsageError("--jobs/-j requires --build")
    if jobs is not None and jobs < 0:
        raise UsageError("--jobs/-j must be non-negative")

    if build:
        board_name, resolved_search_path = _resolve_build_target(
            sdk_ctx.project_dir, device, board_search_path, env=sdk_ctx.env
        )
        # Validate mode-specific flags before spending time compiling.
        pre_mode = _determine_mode(board_name, None, qemu)
        _validate_mode_options(
            pre_mode,
            protocol=protocol,
            port=port,
            baud=baud,
            monitor=monitor,
            qemu_root=qemu_root,
            display=display,
            qemu_arg=qemu_arg,
        )
        if pre_mode == "board":
            _resolve_board_hardware(
                sdk_ctx,
                device=device,
                board_name=board_name,
                protocol=protocol,
                port=port,
                baud=baud,
                monitor=monitor,
            )
        sdk_ctx.runner.run(
            core_ext.build_command(board_name, resolved_search_path, jobs, target=None),
            cwd=sdk_ctx.project_dir,
        )
        build_dir = _find_board_build_dir(sdk_ctx.project_dir, board_name)
        if build_dir is None:
            candidate = os.path.realpath(sdk_ctx.build_dir)
            candidate_board = _board_name_from_build_dir(candidate)
            if (
                os.path.isdir(candidate)
                and candidate_board in (board_name, f"{board_name}_hcpu")
            ):
                build_dir = candidate
            else:
                raise SdkEnvironmentError(
                    f'Build succeeded, but no build directory was found for "{board_name}" '
                    f'in "{sdk_ctx.project_dir}".'
                )
    else:
        board_name, build_dir = _resolve_existing_target(sdk_ctx, device)

    mode = _determine_mode(board_name, build_dir, qemu)
    _validate_mode_options(
        mode,
        protocol=protocol,
        port=port,
        baud=baud,
        monitor=monitor,
        qemu_root=qemu_root,
        display=display,
        qemu_arg=qemu_arg,
    )

    if mode == "qemu":
        _run_qemu(build_dir, board_name, qemu_root=qemu_root, qemu_arg=qemu_arg)
    elif mode == "qemu_system":
        _run_qemu_system(
            build_dir,
            board_name,
            qemu_root=qemu_root,
            display=display,
            qemu_arg=qemu_arg,
        )
    else:
        hw = _resolve_board_hardware(
            sdk_ctx,
            device=device,
            board_name=board_name,
            protocol=protocol,
            port=port,
            baud=baud,
            monitor=monitor,
        )
        _run_board(
            sdk_ctx,
            build_dir,
            protocol=hw.transport,
            flash_port=hw.flash_port,
            flash_baud=hw.flash_baud,
            console_port=hw.console_port,
            console_baud=hw.console_baud,
            monitor=monitor,
        )


def register(registry: CommandRegistry) -> None:
    registry.command(
        path="run",
        callback=run_callback,
        help="Run firmware on a local board (flash and boot) or under QEMU.",
        options=[
            {
                "names": ["-d", "--device", "--board"],
                "help": "Board name or build directory name/path. Defaults to resolved --build-dir.",
                "type": str,
                "default": None,
            },
            {
                "names": ["--qemu"],
                "help": (
                    "Run a real board build on full-chip QEMU (qemu_system); "
                    "no qtest pull-up init (active-low keys may read pressed). "
                    "Ignored for qemu_* boards."
                ),
                "is_flag": True,
                "default": False,
            },
            {
                "names": ["--build"],
                "help": "Build the project with scons before running.",
                "is_flag": True,
                "default": False,
            },
            {
                "names": ["-j", "--jobs"],
                "help": "Number of parallel jobs for --build. If omitted, CPU count is used.",
                "type": int,
                "default": None,
            },
            {
                "names": ["--board-search-path", "--board_search_path"],
                "help": "Board search path for --build. Fallback order: .project.toml, .sifli/config.toml, MENUCONFIG_BOARD_SEARCH_PATH.",
                "type": str,
                "default": None,
            },
            {
                "names": ["-t", "--transport", "-u", "--protocol", "protocol"],
                "help": "Flash transport for real board runs (default: from target/lab config, else uart). Aliases: -u, --protocol.",
                "type": click.Choice(["uart", "jlink"], case_sensitive=False),
                "default": None,
            },
            {
                "names": ["-p", "--port"],
                "help": "Serial port for UART flash or --monitor on real boards. Defaults to target/lab config.",
                "type": str,
                "default": None,
            },
            {
                "names": ["-b", "--baud"],
                "help": "Baud rate for UART flash and --monitor (default: from target/lab config, else 1000000).",
                "type": int,
                "default": None,
            },
            {
                "names": ["-m", "--monitor"],
                "help": "Open an interactive pyserial miniterm console after flashing a real board.",
                "is_flag": True,
                "default": False,
            },
            {
                "names": ["--qemu-root"],
                "help": "QEMU install root (or executable) overriding SIFLI_QEMU_ROOT and PATH.",
                "type": str,
                "default": None,
            },
            {
                "names": ["--display"],
                "help": "Override QEMU -display backend (e.g. sdl, none).",
                "type": str,
                "default": None,
            },
            {
                "names": ["--qemu-arg"],
                "help": "Extra argument passed through to QEMU (repeatable).",
                "type": str,
                "multiple": True,
            },
        ],
    )
