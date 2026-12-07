# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""``sdk.py ptm``: assemble a PTM program and disassemble PTM instruction words.

``asm`` takes one ``.pasm`` file and writes ``<name>.c``, ``<name>.h`` and
``<name>.lst`` into the current directory unless ``--out-dir`` names another.
Errors in the source go to stderr and make the command fail with
:class:`FatalError` (exit code 10); a bad file name or a word ``dis`` cannot
read is a :class:`UsageError` (exit code 2).  ``dis`` lists a word that is no
instruction as ``.word`` and fails with :class:`FatalError` after the listing.
"""

from __future__ import annotations

import os
import re
import sys
from typing import List
from typing import Optional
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
    from ptmc import asm
    from ptmc import files
    from ptmc.machine import disasm
    from ptmc.machine import isa
    return asm, files, disasm, isa


def ptm_asm_callback(sdk_ctx: SdkContext, source: str, out_dir: Optional[str] = None) -> None:
    asm, files, _disasm, _isa = _ptmc()
    try:
        files.stem(source)
    except ValueError as error:
        raise UsageError(str(error)) from None
    try:
        text = files.read_source(source)
    except (OSError, UnicodeDecodeError) as error:
        raise FatalError(files.unreadable(source, error)) from None
    try:
        program = asm.assemble(text)
    except asm.AsmError as error:
        count = len(error.diagnostics)
        raise FatalError(f"{asm.render(error, text, source)}\n"
                         f"{os.path.basename(source)}: {count} error{'s' if count > 1 else ''}") from None
    generated = files.generate(program, source)
    directory = out_dir or ""
    try:
        if directory:
            os.makedirs(directory, exist_ok=True)
        written = files.write_files(generated, directory)
    except OSError as error:
        raise FatalError(f"cannot write the generated files to {directory or os.curdir}: {error}") from None
    for path in written:
        click.echo(f"wrote {path}")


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
    _asm, _files, disasm, isa = _ptmc()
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
    registry.group(path="ptm", help="Assemble PTM programs and disassemble PTM instruction words.")
    registry.command(
        path="ptm/asm",
        callback=ptm_asm_callback,
        help="Assemble a PTM source file <name>.pasm into <name>.pasm.c, <name>.pasm.h and <name>.pasm.lst.",
        options=[
            {
                "names": ["--out-dir", "-o", "out_dir"],
                "help": "Directory of the generated files. Defaults to the current directory.",
                "type": click.Path(file_okay=False),
                "default": None,
            },
        ],
        arguments=[{"names": ["source"], "type": click.Path(exists=True, dir_okay=False)}],
    )
    registry.command(
        path="ptm/dis",
        callback=ptm_dis_callback,
        help="Disassemble PTM instruction words given in hexadecimal, the first at address 0.",
        arguments=[{"names": ["words"], "required": True, "nargs": -1}],
    )
