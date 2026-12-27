# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Shared helpers for the ``lab.instruments`` self-tests.

Importing this module puts ``tools/`` on ``sys.path`` so tests run identically
under ``python -m unittest discover`` and ``pytest``.
"""

from __future__ import annotations

import os
import sys
import tempfile
import textwrap
import unittest

#: ``tools/`` -- the directory that holds the ``lab`` package.
TOOLS_DIR = os.path.dirname(
    os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
)

if TOOLS_DIR not in sys.path:
    sys.path.insert(0, TOOLS_DIR)


class InstrumentTestCase(unittest.TestCase):
    """Base class handing each test a throwaway tree and file helpers."""

    def setUp(self) -> None:
        self._tmpdir = tempfile.TemporaryDirectory(prefix="lab_instruments_")
        self.addCleanup(self._tmpdir.cleanup)
        self.root = self._tmpdir.name
        # Reset the process-wide PPK2 port registry only if it was already
        # imported so pure-stdlib tests never trigger optional imports.
        registry = sys.modules.get("lab.instruments.ppk2.registry")
        if registry is not None and hasattr(registry, "reset"):
            registry.reset()

    def write(self, relative_path: str, content: str) -> str:
        """Write ``content`` (dedented) to ``relative_path`` under ``self.root``."""
        path = os.path.join(self.root, relative_path.replace("/", os.sep))
        parent = os.path.dirname(path)
        if parent:
            os.makedirs(parent, exist_ok=True)
        with open(path, "w", encoding="utf-8") as handle:
            handle.write(textwrap.dedent(content).lstrip("\n"))
        return path

    def mkdir(self, relative_path: str) -> str:
        path = os.path.join(self.root, relative_path.replace("/", os.sep))
        os.makedirs(path, exist_ok=True)
        return path


SdkTestCase = InstrumentTestCase
LabTestCase = InstrumentTestCase

__all__ = ["InstrumentTestCase", "LabTestCase", "SdkTestCase", "TOOLS_DIR"]
