# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Shared reading and atomic writing for SDK CLI project target configs."""

from __future__ import annotations

import os
import shutil
import tempfile
import tomllib
from typing import Any
from typing import Dict
from typing import Mapping
from typing import Optional

import tomli_w

from sdk_py_actions.errors import FatalError

PROJECT_CONFIG_FILENAME = ".project.toml"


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
    config = read_toml_file(config_path, strict=True)
    if board is not None:
        config["board"] = board
    if board_search_path is not None:
        config["board_search_path"] = board_search_path
    write_toml_atomic(config_path, config)


def infer_default_build_dir(project_dir: str) -> str:
    """Infer the default build directory from ``.project.toml``."""
    default_build_dir = os.path.join(project_dir, "build")
    data = read_toml_file(
        os.path.join(project_dir, PROJECT_CONFIG_FILENAME),
        strict=False,
    )
    board = data.get("board")
    if isinstance(board, str):
        board = board.strip()
        if board:
            board_dir = board if board.endswith("_hcpu") else f"{board}_hcpu"
            return os.path.join(project_dir, f"build_{board_dir}")
    return default_build_dir
