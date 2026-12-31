# -*- coding:utf-8 -*-
# SPDX-FileCopyrightText: 2026 SiFli
# SPDX-License-Identifier: Apache-2.0

from __future__ import annotations

import json
import os
import platform
from typing import List
from typing import Optional

import click

from sdk_py_actions import target_config
from sdk_py_actions.cli.context import SdkContext
from sdk_py_actions.cli.registry import CommandRegistry
from sdk_py_actions.errors import EnvironmentError as SdkEnvironmentError
from sdk_py_actions.errors import UsageError

EXTENSION_ID = "flash"
EXTENSION_VERSION = "2.2.0"
EXTENSION_API_VERSION = 2
MIN_SDK_VERSION = None
_CORE_SUFFIXES = target_config.CORE_SUFFIXES
_BUILD_PREFIX = "build_"


def _board_name_from_build_dir(build_dir: str) -> Optional[str]:
    base = os.path.basename(os.path.normpath(build_dir))
    if base.startswith(_BUILD_PREFIX) and len(base) > len(_BUILD_PREFIX):
        return base[len(_BUILD_PREFIX) :]
    return None


def _resolve_build_dir(sdk_ctx: SdkContext, device: Optional[str]) -> str:
    project_dir = sdk_ctx.project_dir

    if device is not None:
        device = device.strip()
        if not device:
            raise UsageError("--device cannot be empty")

        if os.path.isabs(device) and os.path.isdir(device):
            return os.path.realpath(device)

        # backward compatibility: allow either full build dir name or board name
        direct_path = os.path.realpath(os.path.join(project_dir, device))
        if os.path.isdir(direct_path):
            return direct_path

        prefixed_path = os.path.realpath(os.path.join(project_dir, f"build_{device}"))
        if os.path.isdir(prefixed_path):
            return prefixed_path

        if not device.endswith(_CORE_SUFFIXES):
            hcpu_path = os.path.realpath(os.path.join(project_dir, f"build_{device}_hcpu"))
            if os.path.isdir(hcpu_path):
                return hcpu_path

        raise SdkEnvironmentError(
            f"Cannot find build directory for device '{device}'. "
            "Please pass a valid build directory path/name or build board name."
        )

    candidate = os.path.realpath(sdk_ctx.build_dir)
    if os.path.isdir(candidate):
        return candidate

    raise SdkEnvironmentError(
        f'Configured build directory does not exist: "{candidate}". '
        "Please run build first, use sdk.py set-target to update the target board, "
        "or pass -B/--build-dir or --device/-d explicitly."
    )


def find_sftool_param(build_dir: str) -> str:
    json_path = os.path.join(build_dir, "sftool_param.json")
    if not os.path.exists(json_path):
        raise SdkEnvironmentError(f"sftool_param.json not found in {build_dir}. Please build the project first.")
    return json_path


def find_download_script(build_dir: str) -> str:
    script_name = "download.bat" if platform.system() == "Windows" else "download.sh"
    script_path = os.path.join(build_dir, script_name)
    if not os.path.exists(script_path):
        raise SdkEnvironmentError(f"Download script not found: {script_path}. Please build the project first.")
    return script_path


def normalize_uart_port(port: str) -> str:
    if platform.system() != "Windows":
        return port

    port_upper = port.upper()
    if not port_upper.startswith("COM") and port.isdigit():
        return f"COM{port}"
    if port != port_upper and port_upper.startswith("COM"):
        return port_upper
    return port


def _collect_flash_files(build_dir: str, files: List[dict]) -> List[str]:
    flash_args: List[str] = []

    for file_info in files:
        file_path = file_info.get("path", "")
        address = file_info.get("address", None)
        if not file_path:
            continue

        if not os.path.isabs(file_path):
            file_path = os.path.join(build_dir, file_path)

        if not os.path.exists(file_path):
            raise SdkEnvironmentError(f"Flash image file not found: {file_path}")

        flash_args.append(f"{file_path}@{address}" if address else file_path)

    if not flash_args:
        raise SdkEnvironmentError("No valid files to flash found in sftool_param.json")

    return flash_args


def flash_uart(sdk_ctx: SdkContext, build_dir: str, port: str, baud: int) -> None:
    json_path = find_sftool_param(build_dir)

    with open(json_path, "r", encoding="utf-8") as f:
        config = json.load(f)

    chip = config.get("chip", "")
    memory = str(config.get("memory", "NOR")).lower()
    write_flash = config.get("write_flash", {})
    files = write_flash.get("files", [])

    if not isinstance(files, list):
        raise SdkEnvironmentError("Invalid sftool_param.json: write_flash.files must be a list")

    flash_files = _collect_flash_files(build_dir, files)
    normalized_port = normalize_uart_port(port)

    cmd = ["sftool", "-p", normalized_port, "-b", str(baud), "-c", chip, "-m", memory, "write_flash"] + flash_files
    print(f"Using build directory: {build_dir}")
    print(f"Flashing via UART on port {normalized_port} at {baud} baud...")
    sdk_ctx.runner.run(cmd, cwd=build_dir)
    print("Flash completed successfully!")


def flash_jlink(sdk_ctx: SdkContext, build_dir: str) -> None:
    script_path = find_download_script(build_dir)

    print(f"Using build directory: {build_dir}")
    print(f"Flashing via JLink using script: {script_path}")

    if platform.system() == "Windows":
        sdk_ctx.runner.run(["cmd", "/c", script_path], cwd=build_dir)
    else:
        sdk_ctx.runner.run(["bash", script_path], cwd=build_dir)

    print("Flash completed successfully!")


def flash_callback(
    sdk_ctx: SdkContext,
    protocol: Optional[str] = None,
    port: Optional[str] = None,
    baud: Optional[int] = None,
    device: Optional[str] = None,
) -> None:
    if baud is not None and baud <= 0:
        raise UsageError("--baud/-b must be a positive integer")

    build_dir = _resolve_build_dir(sdk_ctx, device=device)
    cfg = target_config.load_target_config(sdk_ctx.project_dir, sdk_ctx.env, strict=True)
    effective_board = _board_name_from_build_dir(build_dir)
    if effective_board is None:
        effective_board = cfg.board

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
        check_console_port=False,
    )

    selected_protocol = hw.transport.lower()
    if selected_protocol == "uart":
        if not hw.flash_port:
            raise UsageError("--port/-p is required when protocol is uart")
        flash_uart(sdk_ctx, build_dir=build_dir, port=hw.flash_port, baud=hw.flash_baud)
        return

    if selected_protocol == "jlink":
        flash_jlink(sdk_ctx, build_dir=build_dir)
        return

    raise UsageError(f"Unsupported protocol: {hw.transport}")


def register(registry: CommandRegistry) -> None:
    registry.command(
        path="flash",
        callback=flash_callback,
        help="Flash firmware to device.",
        options=[
            {
                "names": ["-t", "--transport", "-u", "--protocol", "protocol"],
                "help": "Flash transport (default: from target/lab config, else uart). Aliases: -u, --protocol.",
                "type": click.Choice(["uart", "jlink"], case_sensitive=False),
                "default": None,
            },
            {
                "names": ["-p", "--port"],
                "help": "Serial port for UART flash (e.g. COM3, /dev/ttyUSB0). Defaults to target/lab config.",
                "type": str,
                "default": None,
            },
            {
                "names": ["-b", "--baud"],
                "help": "Baud rate for UART flash (default: from target/lab config, else 1000000).",
                "type": int,
                "default": None,
            },
            {
                "names": ["-d", "--device", "--board"],
                "help": "Optional board/device name (or build directory name/path). If omitted, use resolved --build-dir.",
                "type": str,
                "default": None,
            },
        ],
    )
