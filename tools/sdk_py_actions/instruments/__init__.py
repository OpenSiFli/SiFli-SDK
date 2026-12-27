# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Shared helpers behind ``sdk.py ppk`` and ``sdk.py la``.

Kept free of hardware and optional-dependency imports at module import time:
``sdk.py`` loads every builtin extension on startup, so importing this package
must never pull in ``numpy``, ``pyserial``, or ``sigrok-cli``.
"""
