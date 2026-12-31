# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Shared reading, merging, Lab reuse, and atomic writing for CLI target configs.

Configuration precedence (highest to lowest):

* Board and board search path:
  ``CLI > <project>/.project.toml > <workspace>/.sifli/config.toml > env``
  (``MENUCONFIG_BOARD`` / ``MENUCONFIG_BOARD_SEARCH_PATH``).
* Lab config file (no environment variables):
  ``<project>/.project.toml lab_config > <workspace>/.sifli/config.toml lab_config
  > ~/.sifli/lab/lab.yaml``.
* Real-board hardware wiring (``transport`` / ``flash_port`` / ``flash_baud`` /
  ``console_port`` / ``console_baud``):
  - When board matches the configured target:
    ``CLI > project > workspace > Lab config > built-in (uart / 1000000)``.
  - When explicitly switched to another board via ``-d/--board``:
    ``CLI > Lab config (matched by new board) > built-in (uart / 1000000)``.
"""

from __future__ import annotations

import os
import shutil
import sys
import tempfile
import tomllib
from dataclasses import dataclass
from typing import Any
from typing import Dict
from typing import List
from typing import Mapping
from typing import Optional
from typing import Sequence
from typing import Tuple

import tomli_w

from sdk_py_actions.errors import EnvironmentError as SdkEnvironmentError
from sdk_py_actions.errors import FatalError
from sdk_py_actions.errors import UsageError

PROJECT_CONFIG_FILENAME = ".project.toml"
WORKSPACE_DIR_NAME = ".sifli"
WORKSPACE_CONFIG_FILENAME = "config.toml"
DEFAULT_LAB_FILENAME = "lab.yaml"
CORE_SUFFIXES = ("_hcpu", "_lcpu", "_acpu")
DEFAULT_TRANSPORT = "uart"
DEFAULT_BAUD = 1000000
SUPPORTED_TRANSPORTS = ("uart", "jlink")

_TOOLS_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


@dataclass
class TargetConfig:
    """Merged project + workspace target settings with source metadata."""

    board: Optional[str] = None
    board_search_path: Optional[str] = None
    testbed: Optional[str] = None
    lab_config: Optional[str] = None
    transport: Optional[str] = None
    port: Optional[str] = None
    baud: Optional[int] = None

    project_config_path: Optional[str] = None
    workspace_config_path: Optional[str] = None
    project_board: Optional[str] = None
    workspace_board: Optional[str] = None

    board_source: Optional[str] = None
    board_search_path_source: Optional[str] = None
    testbed_source: Optional[str] = None
    lab_config_source: Optional[str] = None
    lab_config_base_dir: Optional[str] = None
    transport_source: Optional[str] = None
    port_source: Optional[str] = None
    baud_source: Optional[str] = None


@dataclass
class ResolvedBoardHardware:
    """Resolved transport, flash port/baud, and console port/baud for a board."""

    transport: str
    flash_port: Optional[str]
    flash_baud: int
    console_port: Optional[str]
    console_baud: int
    lab_config_path: Optional[str] = None
    testbed_id: Optional[str] = None
    transport_source: str = "default"
    flash_port_source: Optional[str] = None
    flash_baud_source: str = "default"
    console_port_source: Optional[str] = None
    console_baud_source: str = "default"


def _effective_env(env: Optional[Mapping[str, str]]) -> Mapping[str, str]:
    return os.environ if env is None else env


def _home_dir(env: Optional[Mapping[str, str]]) -> Optional[str]:
    effective = _effective_env(env)
    home = effective.get("HOME") or effective.get("USERPROFILE")
    if isinstance(home, str) and home.strip():
        return os.path.realpath(home.strip())
    return None


def _sdk_root(env: Optional[Mapping[str, str]]) -> Optional[str]:
    effective = _effective_env(env)
    root = effective.get("SIFLI_SDK_PATH")
    if isinstance(root, str) and root.strip():
        return os.path.realpath(root.strip())
    return None


def _is_within(path: str, root: str) -> bool:
    try:
        return os.path.commonpath([os.path.realpath(path), os.path.realpath(root)]) == os.path.realpath(root)
    except ValueError:
        return False


def _clean_str(value: Any, *, field: str, path: str, strict: bool) -> Optional[str]:
    if value is None:
        return None
    if not isinstance(value, str):
        if strict:
            raise FatalError(f'Invalid "{field}" in {path}: expected string')
        return None
    stripped = value.strip()
    return stripped or None


def _clean_transport(value: Any, *, path: str, strict: bool) -> Optional[str]:
    cleaned = _clean_str(value, field="transport", path=path, strict=strict)
    if cleaned is None:
        return None
    lowered = cleaned.lower()
    if lowered not in SUPPORTED_TRANSPORTS:
        if strict:
            raise FatalError(
                f'Invalid "transport" in {path}: "{cleaned}" (expected uart or jlink)'
            )
        return None
    return lowered


def _clean_baud(value: Any, *, path: str, strict: bool) -> Optional[int]:
    if value is None:
        return None
    if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
        if strict:
            raise FatalError(f'Invalid "baud" in {path}: expected positive integer')
        return None
    return value


def _expand_user(raw: str, env: Optional[Mapping[str, str]]) -> str:
    if raw == "~" or raw.startswith("~/") or raw.startswith("~\\"):
        home = _home_dir(env)
        if home:
            rest = raw[2:] if len(raw) > 2 else ""
            return os.path.join(home, rest) if rest else home
    return os.path.expanduser(raw)


def normalize_board_base(board: str) -> str:
    """Strip a trailing core suffix (``_hcpu``, ``_lcpu``, ``_acpu``)."""
    stripped = board.strip()
    for suffix in CORE_SUFFIXES:
        if stripped.endswith(suffix):
            return stripped[: -len(suffix)]
    return stripped


def read_toml_file(path: str, *, strict: bool = False) -> Dict[str, Any]:
    """Read a TOML file, returning an empty dict when it does not exist."""
    if not os.path.exists(path):
        return {}
    try:
        with open(path, "rb") as handle:
            data = tomllib.load(handle)
    except Exception as exc:
        if strict:
            raise FatalError(f"Failed to read {path}: {exc}") from exc
        return {}
    return data if isinstance(data, dict) else {}


def write_toml_atomic(path: str, data: Mapping[str, Any]) -> None:
    """Write ``data`` as TOML using a same-directory temp file and replace."""
    directory = os.path.dirname(os.path.abspath(path))
    os.makedirs(directory, exist_ok=True)
    fd, tmp_path = tempfile.mkstemp(prefix=".tmp-", dir=directory)
    try:
        try:
            handle = os.fdopen(fd, "wb")
        except Exception:
            os.close(fd)
            raise
        with handle:
            tomli_w.dump(dict(data), handle)
        if os.path.exists(path):
            try:
                shutil.copymode(path, tmp_path)
            except OSError:
                pass
        os.replace(tmp_path, path)
    except Exception:
        try:
            os.unlink(tmp_path)
        except OSError:
            pass
        raise


def save_target_config(
    path: str,
    updates: Mapping[str, Any],
    *,
    remove_keys: Sequence[str] = (),
) -> None:
    """Update keys in a target TOML file atomically, preserving other keys."""
    config = read_toml_file(path, strict=True)
    for key in remove_keys:
        config.pop(key, None)
    for key, value in updates.items():
        if value is not None:
            config[key] = value
    write_toml_atomic(path, config)


def clear_target_config(path: str) -> bool:
    """Delete a target TOML file if it exists; return whether it was removed."""
    if not os.path.exists(path):
        return False
    os.unlink(path)
    return True


def read_project_config(
    project_dir: str,
    *,
    strict: bool = False,
) -> Dict[str, Optional[str]]:
    """Read ``board`` and ``board_search_path`` from ``.project.toml``."""
    config_path = os.path.join(project_dir, PROJECT_CONFIG_FILENAME)
    data = read_toml_file(config_path, strict=strict)
    return {
        "board": data.get("board"),
        "board_search_path": data.get("board_search_path"),
    }


def write_project_config(
    project_dir: str,
    board: Optional[str],
    board_search_path: Optional[str],
) -> None:
    """Update ``board`` / ``board_search_path`` in ``.project.toml``."""
    config_path = os.path.join(project_dir, PROJECT_CONFIG_FILENAME)
    save_target_config(
        config_path,
        {"board": board, "board_search_path": board_search_path},
    )


def find_workspace_config_path(
    project_dir: str,
    env: Optional[Mapping[str, str]] = None,
) -> Optional[str]:
    """Locate an existing ``.sifli/config.toml`` for ``project_dir``."""
    real_project = os.path.realpath(project_dir)
    sdk_root = _sdk_root(env)
    home = _home_dir(env)
    stop_at_sdk = bool(sdk_root and _is_within(real_project, sdk_root))

    current = real_project
    while True:
        if home is None or current != home:
            candidate = os.path.join(current, WORKSPACE_DIR_NAME, WORKSPACE_CONFIG_FILENAME)
            if os.path.isfile(candidate):
                return candidate
        if stop_at_sdk and current == sdk_root:
            return None
        parent = os.path.dirname(current)
        if parent == current:
            break
        current = parent

    if sdk_root:
        candidate = os.path.join(sdk_root, WORKSPACE_DIR_NAME, WORKSPACE_CONFIG_FILENAME)
        if os.path.isfile(candidate):
            return candidate
    return None


def resolve_workspace_write_path(
    project_dir: str,
    env: Optional[Mapping[str, str]] = None,
) -> str:
    """Determine where ``sdk.py set-target`` writes ``.sifli/config.toml``."""
    real_project = os.path.realpath(project_dir)
    sdk_root = _sdk_root(env)
    home = _home_dir(env)
    if sdk_root and _is_within(real_project, sdk_root):
        return os.path.join(sdk_root, WORKSPACE_DIR_NAME, WORKSPACE_CONFIG_FILENAME)

    current = real_project
    while True:
        if home is None or current != home:
            ws_cfg = os.path.join(current, WORKSPACE_DIR_NAME, WORKSPACE_CONFIG_FILENAME)
            if os.path.isfile(ws_cfg) or os.path.exists(os.path.join(current, ".git")):
                return ws_cfg
        parent = os.path.dirname(current)
        if parent == current:
            break
        current = parent

    if sdk_root:
        return os.path.join(sdk_root, WORKSPACE_DIR_NAME, WORKSPACE_CONFIG_FILENAME)
    return os.path.join(real_project, WORKSPACE_DIR_NAME, WORKSPACE_CONFIG_FILENAME)


def _parse_layer(path: str, *, strict: bool) -> Dict[str, Any]:
    raw = read_toml_file(path, strict=strict)
    if not raw:
        return {}
    return {
        "board": _clean_str(raw.get("board"), field="board", path=path, strict=strict),
        "board_search_path": _clean_str(
            raw.get("board_search_path"),
            field="board_search_path",
            path=path,
            strict=strict,
        ),
        "testbed": _clean_str(raw.get("testbed"), field="testbed", path=path, strict=strict),
        "lab_config": _clean_str(raw.get("lab_config"), field="lab_config", path=path, strict=strict),
        "transport": _clean_transport(raw.get("transport"), path=path, strict=strict),
        "port": _clean_str(raw.get("port"), field="port", path=path, strict=strict),
        "baud": _clean_baud(raw.get("baud"), path=path, strict=strict),
    }


def load_target_config(
    project_dir: str,
    env: Optional[Mapping[str, str]] = None,
    *,
    strict: bool = True,
) -> TargetConfig:
    """Load and merge workspace ``.sifli/config.toml`` with ``.project.toml``."""
    real_project = os.path.realpath(project_dir)
    project_path = os.path.join(real_project, PROJECT_CONFIG_FILENAME)
    project_exists = os.path.isfile(project_path)
    workspace_path = find_workspace_config_path(real_project, env)

    ws_data = _parse_layer(workspace_path, strict=strict) if workspace_path else {}
    proj_data = _parse_layer(project_path, strict=strict) if project_exists else {}

    cfg = TargetConfig(
        project_config_path=project_path if project_exists else None,
        workspace_config_path=workspace_path,
        project_board=proj_data.get("board"),
        workspace_board=ws_data.get("board"),
    )

    project_switches_board = (
        proj_data.get("board") is not None
        and ws_data.get("board") is not None
        and normalize_board_base(proj_data["board"]) != normalize_board_base(ws_data["board"])
    )
    board_scoped_keys = ("testbed", "transport", "port", "baud")

    for key in ("board", "board_search_path", "testbed", "lab_config", "transport", "port", "baud"):
        if proj_data.get(key) is not None:
            setattr(cfg, key, proj_data[key])
            setattr(cfg, f"{key}_source", project_path)
            if key == "lab_config":
                cfg.lab_config_base_dir = real_project
        elif ws_data.get(key) is not None and not (project_switches_board and key in board_scoped_keys):
            setattr(cfg, key, ws_data[key])
            setattr(cfg, f"{key}_source", workspace_path)
            if key == "lab_config" and workspace_path:
                cfg.lab_config_base_dir = os.path.dirname(workspace_path)

    return cfg


def resolve_board_options(
    project_dir: str,
    *,
    board: Optional[str] = None,
    board_search_path: Optional[str] = None,
    env: Optional[Mapping[str, str]] = None,
    require_board: bool = False,
    allow_env: bool = True,
) -> Tuple[Optional[str], Optional[str]]:
    """Resolve ``board`` and ``board_search_path``: CLI > project > workspace > env."""
    effective = _effective_env(env)
    cfg = load_target_config(project_dir, effective, strict=True)

    resolved_board = board.strip() if isinstance(board, str) else None
    if not resolved_board:
        resolved_board = cfg.board
    if not resolved_board and allow_env:
        env_board = effective.get("MENUCONFIG_BOARD")
        if isinstance(env_board, str) and env_board.strip():
            resolved_board = env_board.strip()

    resolved_search = board_search_path.strip() if isinstance(board_search_path, str) else None
    if not resolved_search:
        resolved_search = cfg.board_search_path
    if not resolved_search and allow_env:
        env_search = effective.get("MENUCONFIG_BOARD_SEARCH_PATH")
        if isinstance(env_search, str) and env_search.strip():
            resolved_search = env_search.strip()

    if require_board and not resolved_board:
        raise UsageError('Board name is required. Use "--board" or run "sdk.py set-target <board>".')

    return resolved_board, resolved_search


def infer_default_build_dir(
    project_dir: str,
    env: Optional[Mapping[str, str]] = None,
) -> str:
    """Infer the default build dir from project > workspace > env board config."""
    effective = _effective_env(env)
    default_build_dir = os.path.join(project_dir, "build")
    cfg = load_target_config(project_dir, effective, strict=False)
    board = cfg.board
    if not board:
        env_board = effective.get("MENUCONFIG_BOARD")
        if isinstance(env_board, str) and env_board.strip():
            board = env_board.strip()
    if board:
        board_dir = board if board.endswith(CORE_SUFFIXES) else f"{board}_hcpu"
        return os.path.join(project_dir, f"build_{board_dir}")
    return default_build_dir


def resolve_lab_config_path(
    project_dir: str,
    cfg: TargetConfig,
    env: Optional[Mapping[str, str]] = None,
) -> Tuple[Optional[str], bool]:
    """Resolve ``lab.yaml`` path without reading any environment variable.

    Precedence: project ``lab_config`` > workspace ``lab_config`` >
    ``~/.sifli/lab/lab.yaml``.

    Returns ``(path, explicit)``; when ``explicit`` is ``True`` the caller must
    report a missing file rather than silently ignoring it.
    """
    home = _home_dir(env)
    if cfg.lab_config:
        raw = cfg.lab_config
        base_dir = cfg.lab_config_base_dir or os.path.realpath(project_dir)
        expanded = _expand_user(raw, env)

        if os.path.isabs(expanded):
            if os.path.isdir(expanded):
                return os.path.join(expanded, DEFAULT_LAB_FILENAME), True
            return expanded, True

        drive, _rest = os.path.splitdrive(expanded)
        if drive:
            raise UsageError(
                f'Drive-relative lab_config path "{raw}" is not supported; '
                "use a full path, a relative path, or a filename."
            )

        is_bare = (
            os.sep not in raw
            and (os.altsep is None or os.altsep not in raw)
            and "/" not in raw
            and "\\" not in raw
        )
        if is_bare:
            in_base = os.path.join(base_dir, raw)
            if os.path.isfile(in_base):
                return in_base, True
            if os.path.isdir(in_base):
                return os.path.join(in_base, DEFAULT_LAB_FILENAME), True
            if home:
                in_home = os.path.join(home, WORKSPACE_DIR_NAME, "lab", raw)
                if os.path.isdir(in_home):
                    return os.path.join(in_home, DEFAULT_LAB_FILENAME), True
                return in_home, True
            return in_base, True

        candidate = os.path.normpath(os.path.join(base_dir, expanded))
        if os.path.isdir(candidate):
            return os.path.join(candidate, DEFAULT_LAB_FILENAME), True
        return candidate, True

    if home:
        default_path = os.path.join(home, WORKSPACE_DIR_NAME, "lab", DEFAULT_LAB_FILENAME)
        if os.path.isfile(default_path):
            return default_path, False
    return None, False


def _load_binding_helpers():
    if _TOOLS_DIR not in sys.path:
        sys.path.insert(0, _TOOLS_DIR)
    from lab.runner.errors import BindingError
    from sdk_py_actions.debug.binding import is_literal_port
    from sdk_py_actions.debug.binding import load_testbeds

    return BindingError, is_literal_port, load_testbeds


def lookup_lab_testbed(
    lab_path: str,
    *,
    board_name: Optional[str],
    testbed_id: Optional[str],
):
    """Look up one testbed in ``lab.yaml`` by explicit ``id`` or ``board_name``."""
    binding_error_cls, _is_literal_port, load_testbeds = _load_binding_helpers()
    try:
        testbeds = load_testbeds(lab_path)
    except binding_error_cls as exc:
        raise FatalError(str(exc)) from exc

    if testbed_id:
        for tb in testbeds:
            if tb.id == testbed_id:
                return tb
        available = ", ".join(tb.id for tb in testbeds) or "none"
        raise SdkEnvironmentError(
            f'Testbed "{testbed_id}" not found in {lab_path} (available: {available})'
        )

    if not board_name:
        return None

    def _platforms_of(tb) -> Tuple[str, ...]:
        supported = getattr(tb, "supported_platforms", None)
        if supported:
            return tuple(str(p) for p in supported)
        return (str(tb.platform),)

    exact = [tb for tb in testbeds if board_name in _platforms_of(tb)]
    if exact:
        matches = exact
    else:
        base = normalize_board_base(board_name)
        matches = [tb for tb in testbeds if base in _platforms_of(tb)]

    if not matches:
        return None
    if len(matches) > 1:
        ids = ", ".join(tb.id for tb in matches)
        raise UsageError(
            f'Multiple testbeds match board "{board_name}" in {lab_path}: {ids}. '
            "Select one with `sdk.py set-target --testbed <id>`."
        )
    return matches[0]


def _extract_lab_hardware(
    testbed,
    lab_path: str,
    *,
    transport_overridden: bool,
) -> Tuple[Optional[str], Optional[str], Optional[int], Optional[str], Optional[int]]:
    flash_cfg = testbed.raw.get("flash")
    if flash_cfg is None:
        flash_cfg = {}
    elif not isinstance(flash_cfg, dict):
        raise FatalError(f'testbed "{testbed.id}" in {lab_path}: "flash" must be a mapping')

    lab_transport: Optional[str] = None
    raw_method = flash_cfg.get("method")
    if raw_method is None:
        # Match Lab Agent default (tools/lab/agent/testbed.py: flash_method).
        lab_transport = "jlink"
    else:
        method = str(raw_method).strip().lower()
        if method == "sftool":
            lab_transport = "uart"
        elif method == "jlink":
            lab_transport = "jlink"
        elif method == "uartburn":
            if not transport_overridden:
                raise UsageError(
                    f'testbed "{testbed.id}" in {lab_path} uses flash.method "uartburn", '
                    "which is not supported directly by local `sdk.py flash`/`run`. "
                    "Pass -t uart/jlink explicitly or use Lab Agent."
                )
        else:
            raise FatalError(
                f'testbed "{testbed.id}" in {lab_path}: unsupported flash.method "{raw_method}"'
            )

    lab_console_port = str(testbed.console.port).strip() if testbed.console is not None else None
    lab_console_baud = int(testbed.console.baud) if testbed.console is not None else None

    raw_flash_port = flash_cfg.get("port")
    lab_flash_port = str(raw_flash_port).strip() if raw_flash_port is not None else lab_console_port

    raw_flash_baud = flash_cfg.get("baud")
    if raw_flash_baud is not None:
        if isinstance(raw_flash_baud, bool) or not isinstance(raw_flash_baud, int) or raw_flash_baud <= 0:
            raise FatalError(
                f'testbed "{testbed.id}" in {lab_path}: flash.baud must be a positive integer'
            )
        lab_flash_baud: Optional[int] = raw_flash_baud
    else:
        lab_flash_baud = lab_console_baud

    return lab_transport, lab_flash_port, lab_flash_baud, lab_console_port, lab_console_baud


def _check_literal_lab_port(port: str, *, testbed_id: str, lab_path: str, role: str) -> None:
    _binding_error_cls, is_literal_port, _load_testbeds = _load_binding_helpers()
    if not is_literal_port(port):
        raise UsageError(
            f'testbed "{testbed_id}" in {lab_path} defines {role} port "{port}" as a '
            "descriptor; local `sdk.py flash`/`run` requires a literal COM/device path "
            "or an explicit -p/--port."
        )


def resolve_hardware(
    project_dir: str,
    env: Optional[Mapping[str, str]] = None,
    *,
    board_name: Optional[str],
    switched_board: bool,
    transport: Optional[str] = None,
    port: Optional[str] = None,
    baud: Optional[int] = None,
    cfg: Optional[TargetConfig] = None,
    check_console_port: bool = True,
) -> ResolvedBoardHardware:
    """Resolve real-board transport, flash port/baud, and console port/baud."""
    effective = _effective_env(env)
    target_cfg = cfg if cfg is not None else load_target_config(project_dir, effective, strict=True)

    cli_transport = transport.strip().lower() if isinstance(transport, str) and transport.strip() else None
    cli_port = port.strip() if isinstance(port, str) and port.strip() else None

    cfg_transport = None if switched_board else target_cfg.transport
    cfg_port = None if switched_board else target_cfg.port
    cfg_baud = None if switched_board else target_cfg.baud
    cfg_testbed = None if switched_board else target_cfg.testbed

    lab_path, explicit_lab = resolve_lab_config_path(project_dir, target_cfg, effective)
    lab_testbed = None
    lab_transport: Optional[str] = None
    lab_flash_port: Optional[str] = None
    lab_flash_baud: Optional[int] = None
    lab_console_port: Optional[str] = None
    lab_console_baud: Optional[int] = None

    if lab_path:
        if not os.path.isfile(lab_path):
            if explicit_lab:
                raise SdkEnvironmentError(f"Configured lab_config file not found: {lab_path}")
        else:
            lab_testbed = lookup_lab_testbed(
                lab_path,
                board_name=board_name,
                testbed_id=cfg_testbed,
            )
            if lab_testbed is not None:
                (
                    lab_transport,
                    lab_flash_port,
                    lab_flash_baud,
                    lab_console_port,
                    lab_console_baud,
                ) = _extract_lab_hardware(
                    lab_testbed,
                    lab_path,
                    transport_overridden=(cli_transport is not None or cfg_transport is not None),
                )

    # Transport
    if cli_transport is not None:
        resolved_transport, transport_source = cli_transport, "cli"
    elif cfg_transport is not None:
        resolved_transport, transport_source = cfg_transport, target_cfg.transport_source or "config"
    elif lab_transport is not None:
        resolved_transport, transport_source = lab_transport, lab_path or "lab"
    else:
        resolved_transport, transport_source = DEFAULT_TRANSPORT, "default"

    # Flash port
    if cli_port is not None:
        flash_port, flash_port_source = cli_port, "cli"
    elif cfg_port is not None:
        flash_port, flash_port_source = cfg_port, target_cfg.port_source or "config"
    elif lab_flash_port is not None:
        if lab_testbed is not None and lab_path is not None and resolved_transport == "uart":
            _check_literal_lab_port(lab_flash_port, testbed_id=lab_testbed.id, lab_path=lab_path, role="flash")
        flash_port, flash_port_source = lab_flash_port, lab_path
    else:
        flash_port, flash_port_source = None, None

    # Console port
    if cli_port is not None:
        console_port, console_port_source = cli_port, "cli"
    elif cfg_port is not None:
        console_port, console_port_source = cfg_port, target_cfg.port_source or "config"
    elif lab_console_port is not None:
        if check_console_port and lab_testbed is not None and lab_path is not None:
            _check_literal_lab_port(lab_console_port, testbed_id=lab_testbed.id, lab_path=lab_path, role="console")
        console_port, console_port_source = lab_console_port, lab_path
    else:
        console_port, console_port_source = None, None

    # Flash baud
    if baud is not None:
        flash_baud, flash_baud_source = baud, "cli"
    elif cfg_baud is not None:
        flash_baud, flash_baud_source = cfg_baud, target_cfg.baud_source or "config"
    elif lab_flash_baud is not None:
        flash_baud, flash_baud_source = lab_flash_baud, lab_path or "lab"
    else:
        flash_baud, flash_baud_source = DEFAULT_BAUD, "default"

    # Console baud
    if baud is not None:
        console_baud, console_baud_source = baud, "cli"
    elif cfg_baud is not None:
        console_baud, console_baud_source = cfg_baud, target_cfg.baud_source or "config"
    elif lab_console_baud is not None:
        console_baud, console_baud_source = lab_console_baud, lab_path or "lab"
    else:
        console_baud, console_baud_source = DEFAULT_BAUD, "default"

    return ResolvedBoardHardware(
        transport=resolved_transport,
        flash_port=flash_port,
        flash_baud=flash_baud,
        console_port=console_port,
        console_baud=console_baud,
        lab_config_path=lab_path if lab_testbed is not None else None,
        testbed_id=lab_testbed.id if lab_testbed is not None else None,
        transport_source=transport_source,
        flash_port_source=flash_port_source,
        flash_baud_source=flash_baud_source,
        console_port_source=console_port_source,
        console_baud_source=console_baud_source,
    )
