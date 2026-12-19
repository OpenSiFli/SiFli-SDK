# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Source programs as the front end tests write them.

:func:`program` puts a body into a proc with a fixed set of parameters and
an instance that binds them, so that a test writes only the statements it is
about.  The body starts on line :data:`BODY_LINE`.  :func:`unit` translates,
:func:`expanded` stops before the allocation of the registers, :func:`refused`
returns the error, :func:`codes` its numbers.
"""

from __future__ import annotations

import os
import sys
from typing import Tuple

import ptmc_sources

sys.path.insert(0, os.path.join(ptmc_sources.ROOT, "tools"))

from ptmc import frontend  # noqa: E402
from ptmc.diag import PtmcError  # noqa: E402
from ptmc.kernel import ir  # noqa: E402

FILE = "test.ptm"
PTM_DIR = os.path.join(os.path.dirname(os.path.realpath(__file__)), "ptm")

#: Parameters of :func:`program`: pins, groups, both shift channels and two events.
PARAMS = ("p: In<1>, r: In<1>, d: In<8>, q: Out<4>, sck: Out<1>, cs: Out<1>, "
          "rx: ShiftIn<dir = Right, push_every = 32, block = false>, "
          "tx: ShiftOut<dir = Left, pop_every = 8, block = true>, e: Event, ev: Event")
BIND = "p = CH0, r = CH1, d = CH[2..10], q = CH[4..8], sck = CH8, cs = CH9, e = EVT2, ev = EVT3"
#: Line of the first statement of the body of :func:`program`.
BODY_LINE = 2


def program(body: str, before: str = "", params: str = PARAMS, bind: str = BIND, core: str = " on core 0",
            place: str = "") -> str:
    """A source file: ``before`` (items, at its own lines first), then ``proc t`` with ``body`` and its instance.

    When ``before`` is given, the body starts that many lines later.  ``place`` is ``tcm`` or ``ram`` to
    write the proc ``in`` it.
    """
    head = before + "\n" if before else ""
    where = f" in {place}" if place else ""
    return f"{head}proc t({params}){where} {{\n{body}\n}}\ninstance main = t({bind}){core}\n"


def read(name: str) -> str:
    with open(os.path.join(PTM_DIR, name), encoding="utf-8") as stream:
        return stream.read()


def unit(text: str, file: str = FILE) -> ir.Unit:
    return frontend.translate(text, file)


def expanded(text: str, file: str = FILE) -> ir.Unit:
    """The unit before the allocation: every variable declared at its ``let``, never dropped."""
    return frontend.expanded(text, file).unit


def lexical(text: str, **kwargs) -> Tuple[ir.Stmt, ...]:
    """Statements of the proc of :func:`program` with ``text`` as its body, before the allocation."""
    return expanded(program(text, **kwargs)).proc.body


def body(text: str, **kwargs) -> Tuple[ir.Stmt, ...]:
    """Statements of the proc of :func:`program` with ``text`` as its body."""
    return unit(program(text, **kwargs)).proc.body


def refused(text: str, file: str = FILE) -> PtmcError:
    try:
        frontend.translate(text, file)
    except PtmcError as error:
        return error
    raise AssertionError(f"the front end accepted:\n{text}")


def codes(text: str) -> Tuple[str, ...]:
    return refused(text).codes
