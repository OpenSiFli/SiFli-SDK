# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""What a statement means, next to the kernel statements the expansion wrote for it.

:mod:`ptmc.frontend.expand` writes an assignment, a condition or a
``repeat`` as one or more kernel statements, and records with them a claim:
the meaning of the source statement, written from the source alone, and
the statements that are to have it.  :mod:`ptmc.verify.selection` checks
every claim against the machine model.  This module is data only; it is the
one thing the expansion and its check share besides the kernel IR.

A claim names kernel statements by identity, in the unit the expansion
returns, before the allocation adds its declarations and drops.  A binding
is named as in that unit.

**Values.**  A value is computed in unsigned integers.  Every
:class:`Apply` is one step of the source expression, and its result is cut
to the width of the destination: ``v = (w >> 4) >> 4`` with a 16 bit ``v``
keeps 16 bits after each shift, as the instructions that compute it in
``v`` do.

**Conditions.**  Comparisons are unsigned.  ``n-- == r`` and ``n-- != r``
compare the value of ``n`` before the decrement and leave ``n - 1`` (mod
2**16).  ``&&`` and ``||`` evaluate their parts from the left and stop as
soon as the result is known.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional
from typing import Tuple
from typing import Union

from ..diag import Loc
from ..kernel import ir

# ---- values -------------------------------------------------------------------


@dataclass(frozen=True)
class Var:
    """The value a binding holds when the statement starts."""

    name: str


@dataclass(frozen=True)
class Word:
    """The word the statement loads from ``mem[base + offset]``, or ``mem[offset]`` when ``base`` is None."""

    base: Optional[str]
    offset: int


@dataclass(frozen=True)
class Const:
    value: int


@dataclass(frozen=True)
class Apply:
    """``left op right``: ``op`` is one of ``+ - ^ | & << >> * / %``; the result is cut to the destination width."""

    op: str
    left: "Value"
    right: "Value"


Value = Union[Var, Word, Const, Apply]

# ---- assignments --------------------------------------------------------------


@dataclass(frozen=True)
class Assign:
    """After ``ticks``, run one after another, the binding ``dst`` of ``width`` bits holds ``value``.

    No register other than that of ``dst`` changes, but that of ``via``, a binding the statement borrows.
    """

    dst: str
    width: int
    value: Value
    ticks: Tuple[ir.Tick, ...]
    loc: Loc
    via: Optional[str] = None


@dataclass(frozen=True)
class Store:
    """``ticks`` store ``value``, cut to 32 bits, to ``mem[base + offset]``; the last of them is the store.

    The ticks before it may change the binding ``via``, which the statement borrows, and no other register.
    """

    base: Optional[str]
    offset: int
    value: Value
    via: Optional[str]
    ticks: Tuple[ir.Tick, ...]
    loc: Loc


# ---- conditions ---------------------------------------------------------------


@dataclass(frozen=True)
class Compare:
    """``lhs op rhs`` with ``op`` one of ``== != < > <= >=``; ``decrement`` for ``lhs-- op rhs``."""

    lhs: str
    op: str
    rhs: Union[Var, Const]
    decrement: bool = False


@dataclass(frozen=True)
class Level:
    """A pin or an event is at ``level``."""

    signal: ir.Signal
    level: int


@dataclass(frozen=True)
class All:
    """``parts[0] && parts[1] && ...``."""

    parts: Tuple["Cond", ...]


@dataclass(frozen=True)
class AnyOf:
    """``parts[0] || parts[1] || ...``."""

    parts: Tuple["Cond", ...]


Cond = Union[Compare, Level, All, AnyOf]

# ---- where control goes -------------------------------------------------------


@dataclass(frozen=True)
class Hole:
    """The statements ``start .. stop - 1`` of block ``arm`` of ``owner``: a block of the source statement.

    ``arm`` numbers the blocks of ``owner`` as :func:`ptmc.kernel.ir.blocks` does.  ``stmts`` are the
    statements the expansion wrote for that block of the source, which have to be those statements, by
    identity: where the hole is comes from the choice of the instructions, what it holds from the source.
    """

    owner: ir.Stmt
    arm: int
    start: int
    stop: int
    stmts: Tuple[ir.Stmt, ...]


#: Control leaves the statements of the claim at their end, or by a ``break`` or a ``continue`` of a loop
#: around them.
AFTER = "after"
BREAK = "break"
CONTINUE = "continue"

Outcome = Union[Hole, str]


@dataclass(frozen=True)
class Branch:
    """``region``, a run of statements, goes to ``then`` when ``cond`` holds and to ``orelse`` when not."""

    cond: Cond
    region: Tuple[ir.Stmt, ...]
    then: Outcome
    orelse: Outcome
    loc: Loc


@dataclass(frozen=True)
class While:
    """``region`` runs ``body``; each time ``body`` ends or continues, it runs it again while ``cond`` holds.

    A ``break`` in ``body`` leaves the region.
    """

    cond: Cond
    region: Tuple[ir.Stmt, ...]
    body: Hole
    loc: Loc


@dataclass(frozen=True)
class Repeat:
    """``region`` runs ``body`` ``count`` times, unless a ``break`` in ``body`` leaves the region first.

    ``count`` is a constant or the value a binding holds when the region
    starts; ``counter`` is the binding the region counts with, which the
    body does not use.  ``loop`` is the loop that carries
    :attr:`~ptmc.kernel.ir.Loop.rounds` for a constant count.
    """

    count: Union[Const, Var]
    counter: str
    region: Tuple[ir.Stmt, ...]
    body: Hole
    loop: ir.Loop
    loc: Loc


Claim = Union[Assign, Store, Branch, While, Repeat]
