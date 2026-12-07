# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""``sdk.py ptm``: disassemble PTM instruction words.

A word ``dis`` cannot read is a :class:`UsageError` (exit code 2).  ``dis``
lists a word that is no instruction as ``.word`` and fails with
:class:`FatalError` (exit code 10) after the listing.
"""

from __future__ import annotations

import os
import re
import sys
from typing import List
from typing import Sequence

import click

from sdk_py_actions.cli.context import SdkContext
from sdk_py_actions.cli.registry import CommandRegistry
from sdk_py_actions.errors import FatalError
from sdk_py_actions.errors import UsageError

EXTENSION_ID = "ptm"
EXTENSION_VERSION = "1.0.0"
EXTENSION_API_VERSION = 2
MIN_SDK_VERSION = None

_TOOLS_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_WORD = re.compile(r"(?:0[xX])?([0-9A-Fa-f]{1,8})[uU]?")


def _ptmc():
    """The modules of ptmc this extension uses, imported when a command runs."""
    if _TOOLS_DIR not in sys.path:
        sys.path.append(_TOOLS_DIR)
    from ptmc.machine import disasm
    from ptmc.machine import isa
    return disasm, isa


def parse_words(texts: Sequence[str]) -> List[int]:
    """Instruction words written in hexadecimal: ``362F03E7``, ``0x362F03E7``, ``0x362F03E7U``."""
    words = []
    for text in texts:
        match = _WORD.fullmatch(text)
        if match is None:
            raise UsageError(f"{text!r} is no instruction word: write it in hexadecimal, at most 8 digits, "
                             "as 362F03E7, 0x362F03E7 or 0x362F03E7U")
        words.append(int(match.group(1), 16))
    return words


def ptm_dis_callback(sdk_ctx: SdkContext, words: Sequence[str]) -> None:
    disasm, isa = _ptmc()
    bad = 0
    for address, word in enumerate(parse_words(words)):
        try:
            text = disasm.disassemble(word)
        except isa.DecodeError as error:
            text = f".word 0x{word:08X}  ; no instruction: {error.reason}"
            bad += 1
        click.echo(f"{address:4d}  {word:08X}  {text}")
    if bad:
        raise FatalError(f"{bad} of {len(words)} words {'is' if bad == 1 else 'are'} no instruction")


def register(registry: CommandRegistry) -> None:
    registry.group(path="ptm", help="Disassemble PTM instruction words.")
    registry.command(
        path="ptm/dis",
        callback=ptm_dis_callback,
        help="Disassemble PTM instruction words given in hexadecimal, the first at address 0.",
        arguments=[{"names": ["words"], "required": True, "nargs": -1}],
    )
