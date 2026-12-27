# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""CLI-facing error class for ``sdk.py ppk`` and ``sdk.py la``."""


class InstrumentCliError(Exception):
    """A runtime or hardware failure reported by ``sdk.py ppk`` / ``sdk.py la``."""
