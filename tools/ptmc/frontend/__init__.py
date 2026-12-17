# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""The front end translates a PTM source file into a unit of kernel IR.

* :mod:`ptmc.frontend.lexer` -- tokens;
* :mod:`ptmc.frontend.parser` -- the syntax of the language, and its grammar;
* :mod:`ptmc.frontend.syntax` -- the syntax tree;
* :mod:`ptmc.frontend.expand` -- compile time evaluation, inlining of functions, resolution of names
  and resources, down to :mod:`ptmc.kernel.ir`;
* :mod:`ptmc.frontend.allocate` -- the registers of the variables, and where each binding starts and
  ends;
* ``std.ptm`` -- the standard library, written in the language and visible to every file.

:func:`lower` runs them, :func:`translate` gives the unit alone and
:func:`expanded` stops before the allocation.  The kernel checks the
allocation runs on its own result are part of it, and so is the check of
every statement the expansion wrote as instructions
(:mod:`ptmc.verify.selection`).  The kernel checks the expanded unit first,
and a diagnostic of the program from them reaches the user before any of
those checks runs; the other diagnostics of the kernel are reported by
:func:`ptmc.pipeline.build`, which takes the unit.
"""

from __future__ import annotations

import os
from dataclasses import dataclass
from typing import Dict
from typing import Tuple

from ..diag import InternalError
from ..diag import PtmcError
from ..kernel import ir
from ..kernel import place
from ..kernel import rules
from ..machine.params import Params
from ..verify import selection
from . import allocate
from . import expand
from . import parser
from . import syntax
from .allocate import Placed

#: File name the positions of the standard library carry.
STD_FILE = "ptmc/std.ptm"

_STD_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "std.ptm")
_std_tree = None


def std_source() -> str:
    """Text of the standard library."""
    with open(_STD_PATH, encoding="utf-8") as stream:
        return stream.read()


def _std() -> syntax.File:
    global _std_tree
    if _std_tree is None:
        tree, found = parser.parse(std_source(), STD_FILE)
        if found:
            raise InternalError(f"the standard library does not parse: {found[0]}")
        _std_tree = tree
    return _std_tree


def sources(text: str, file: str) -> Dict[str, str]:
    """The texts a diagnostic of :func:`translate` can point into, by file name, for :mod:`ptmc.render`."""
    return {STD_FILE: std_source(), file: text}


def expanded(text: str, file: str, params: Params = Params()) -> expand.Expanded:
    """The source ``text`` of the file ``file`` expanded, every variable declared where its ``let`` stands.

    :raises PtmcError: the source has errors.  When it has lexical or syntax
        errors, they are all reported and nothing is expanded; otherwise every
        error of the expansion is reported.
    """
    tree, found = parser.parse(text, file)
    if found:
        raise PtmcError(found)
    done = expand.unit(tree, _std(), params)
    proc = done.unit.proc
    try:
        # the words decide the place, and the assertions of the signatures take none
        ram = proc.place == "ram" or (proc.place is None and rules.shape(proc).words > place.TCM_WINDOW)
    except PtmcError:
        # the kernel reports the program as it is
        return done
    return expand.unit(tree, _std(), params, timed=True) if ram else done


@dataclass(frozen=True)
class Lowered:
    """What :func:`lower` makes of a source file."""

    #: The unit with every binding in a register.
    unit: ir.Unit
    #: Every variable and its register, in the order they are declared.
    placed: Tuple[Placed, ...]
    #: The unit before the allocation, with the claims of its expanded statements.
    expanded: expand.Expanded


def _check_params(params: Params) -> None:
    """Reject machine parameter combinations that contradict the PTM language lowering."""
    unsupported = [
        name for name, required in (
            ("compare_signed", False),
            ("compare_rn_first", True),
            ("dec_when_not_taken", True),
            ("half_write_keeps_other_half", True),
        )
        if getattr(params, name) is not required
    ]
    if unsupported:
        names = ", ".join(f"{name}={getattr(params, name)!r}" for name in unsupported)
        raise ValueError(f"unsupported machine params for PTM compilation: {names}")


def lower(text: str, file: str, params: Params = Params()) -> Lowered:
    """The unit of kernel IR the source ``text`` of the file ``file`` stands for, and the register of each variable.

    :param params: the answers to the open points of the machine model the
        effect signatures of functions and the expanded statements are
        checked with, as :func:`ptmc.pipeline.build` takes them
    :raises PtmcError: the errors of :func:`expanded`, or else those the kernel finds in the expanded unit,
        or else those of the allocation (E0820, E0822)
    :raises ValueError: ``params`` sets a hardware assumption that contradicts the PTM language semantics
    :raises InternalError: the allocation is refused by its own checks, or an expanded statement does not
        mean what its source does (:class:`~ptmc.diag.TranslationError`), a defect of ptmc
    """
    _check_params(params)
    done = expanded(text, file, params)
    allocation = allocate.allocate(done.unit, done.variables, params)
    selection.check(done.unit, done.claims, {each.variable.name: each.place for each in allocation.placed}, params)
    return Lowered(allocation.unit, allocation.placed, done)


def translate(text: str, file: str, params: Params = Params()) -> ir.Unit:
    """The unit of :func:`lower`."""
    return lower(text, file, params).unit
