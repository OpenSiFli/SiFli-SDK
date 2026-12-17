# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""``sdk.py ptm``: check and compile PTM programs with ptmc, assemble them, and disassemble instruction words.

``check`` and ``build`` take one ``.ptm`` file.  ``asm`` takes one ``.pasm`` file.
``build`` and ``asm`` write to the current directory unless ``--out-dir`` names
another directory.  Diagnostics go to stderr and make
the command fail with :class:`FatalError` (exit code 10); a bad file name or a
word ``dis`` cannot read is a :class:`UsageError` (exit code 2).  ``dis`` lists
a word that is no instruction as ``.word`` and fails with :class:`FatalError`
after the listing.
"""

from __future__ import annotations

import os
import re
import sys
from typing import Dict
from typing import List
from typing import Optional
from typing import Sequence
from typing import Tuple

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
    """The modules of ptmc that ``check``, ``build`` and ``dis`` use, imported when one of them runs."""
    if _TOOLS_DIR not in sys.path:
        sys.path.append(_TOOLS_DIR)
    from ptmc import diag
    from ptmc import driver
    from ptmc.machine import disasm
    from ptmc.machine import isa
    return diag, driver, disasm, isa


def _assembler():
    """The modules of the assembler, imported when ``asm`` runs."""
    if _TOOLS_DIR not in sys.path:
        sys.path.append(_TOOLS_DIR)
    from ptmc import asm
    from ptmc import files
    return asm, files


def _compile(source: str, dynamic: bool, files: bool) -> Tuple[str, Optional[Dict[str, str]]]:
    """The base name of ``source`` and, if ``files``, its generated files; errors are a :class:`FatalError`.

    When the files are made, a program that runs from RAM prints the line of
    ``ptmc.driver.build_source`` that says so.
    """
    diag, driver, _disasm, _isa = _ptmc()
    try:
        driver.stem(source)
    except ValueError as error:
        raise UsageError(str(error)) from None
    try:
        text = driver.read_source(source)
    except (OSError, UnicodeDecodeError) as error:
        raise FatalError(driver.unreadable(source, error)) from None
    name = os.path.basename(source)
    try:
        if not files:
            driver.check_source(text, source, dynamic=dynamic)
            return name, None
        generated, placed = driver.build_source(text, source, dynamic=dynamic)
    except diag.PtmcError as error:
        count = len(error.diagnostics)
        raise FatalError(f"{driver.render_error(error, text, source)}\n\n"
                         f"{name}: {count} error{'s' if count > 1 else ''}") from None
    except diag.InternalError as error:
        raise FatalError(f"internal error of ptmc, a defect of the compiler and not of {name}: {error}") from None
    if placed is not None:
        click.echo(placed)
    return name, generated


def ptm_check_callback(sdk_ctx: SdkContext, source: str, dynamic: bool = False) -> None:
    name, _files = _compile(source, dynamic, files=False)
    click.echo(f"{name}: no errors")


def ptm_build_callback(sdk_ctx: SdkContext, source: str, out_dir: Optional[str] = None,
                       dynamic: bool = False) -> None:
    _diag, driver, _disasm, _isa = _ptmc()
    _name, files = _compile(source, dynamic, files=True)
    directory = out_dir or os.getcwd()
    try:
        os.makedirs(directory, exist_ok=True)
        written = driver.write_files(files, directory)
    except OSError as error:
        raise FatalError(f"cannot write the generated files to {directory}: {error}") from None
    for path in written:
        click.echo(f"wrote {path}")


def ptm_asm_callback(sdk_ctx: SdkContext, source: str, out_dir: Optional[str] = None) -> None:
    asm, files = _assembler()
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
    _diag, _driver, disasm, isa = _ptmc()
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


def _dynamic_option() -> dict:
    return {
        "names": ["--dynamic"],
        "help": "Also run the two interpreters of ptmc side by side on generated scenarios.",
        "is_flag": True,
        "default": False,
    }


def _out_dir_option() -> dict:
    return {
        "names": ["--out-dir", "-o", "out_dir"],
        "help": "Directory of the generated files. Defaults to the current directory.",
        "type": click.Path(file_okay=False),
        "default": None,
    }


def _source_argument() -> dict:
    return {"names": ["source"], "type": click.Path(exists=True, dir_okay=False)}


def register(registry: CommandRegistry) -> None:
    registry.group(path="ptm", help="Check, compile and assemble PTM programs, disassemble PTM instruction words.")
    registry.command(
        path="ptm/check",
        callback=ptm_check_callback,
        help="Check a PTM source file and report its diagnostics; write nothing.",
        options=[_dynamic_option()],
        arguments=[_source_argument()],
    )
    registry.command(
        path="ptm/build",
        callback=ptm_build_callback,
        help="Compile a PTM source file into <stem>.ptm.c, <stem>.ptm.h and <stem>.ptm.lst.",
        options=[_out_dir_option(), _dynamic_option()],
        arguments=[_source_argument()],
    )
    registry.command(
        path="ptm/asm",
        callback=ptm_asm_callback,
        help="Assemble a PTM source file <name>.pasm into <name>.pasm.c, <name>.pasm.h and <name>.pasm.lst.",
        options=[_out_dir_option()],
        arguments=[_source_argument()],
    )
    registry.command(
        path="ptm/dis",
        callback=ptm_dis_callback,
        help="Disassemble PTM instruction words given in hexadecimal, the first at address 0.",
        arguments=[{"names": ["words"], "required": True, "nargs": -1}],
    )
