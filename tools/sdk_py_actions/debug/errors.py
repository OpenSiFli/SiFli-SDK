# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Errors raised by the ``debug`` command group."""

from __future__ import annotations

from sdk_py_actions.errors import FatalError


class DebugError(FatalError):
    """A hardware or runtime failure, reported with the CLI's exit code 2.

    ``sdk.py debug`` is a diagnostic tool: a port that cannot be opened, a
    probe that cannot be found, or a binding that cannot be resolved is the
    answer it was asked for, not an unexpected fault. Exit code 2 keeps the
    shell scripts built on it simple without pretending the request was
    malformed (``UsageError`` is for that).
    """

    exit_code = 2
