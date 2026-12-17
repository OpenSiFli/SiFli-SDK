# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Syntax tree of a PTM source file, as :mod:`ptmc.frontend.parser` reads it.

The tree is what is written, before any name is resolved: whether ``x`` in
``x = y + 1`` is a register, a FIFO or a constant is for the expansion
(:mod:`ptmc.frontend.expand`) to say.  So an expression is one node type for
everything an operand, a predicate or a compile time value can be, and an
effect is one of the two statement forms :class:`Assign` and
:class:`CallStmt`.

Every node carries the :class:`~ptmc.diag.Loc` of its first token, without
calls.  A binary expression also has the position of its operator, where an
error of the operation is reported.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional
from typing import Tuple
from typing import Union

from ..diag import Loc

# ---- expressions --------------------------------------------------------------


@dataclass(frozen=True)
class Number:
    """A number as written: ``value`` and its suffix, ``""`` or ``"cyc"``."""

    value: int
    suffix: str
    text: str
    loc: Loc


@dataclass(frozen=True)
class Bool:
    value: bool
    loc: Loc


@dataclass(frozen=True)
class Name:
    """A name; also the keywords ``trigger`` and ``pad``, which name a set of signals."""

    name: str
    loc: Loc


@dataclass(frozen=True)
class Now:
    loc: Loc


@dataclass(frozen=True)
class Unary:
    op: str
    operand: "Expr"
    loc: Loc


@dataclass(frozen=True)
class Binary:
    """``left op right``; ``loc`` is that of ``left``, ``op_loc`` that of the operator."""

    op: str
    left: "Expr"
    right: "Expr"
    loc: Loc
    op_loc: Loc


@dataclass(frozen=True)
class Index:
    """``base[index]``."""

    base: "Expr"
    index: "Expr"
    loc: Loc


@dataclass(frozen=True)
class Member:
    """``base.name``."""

    base: "Expr"
    name: str
    loc: Loc
    name_loc: Loc


@dataclass(frozen=True)
class Call:
    """``callee(args)``; ``loc`` is that of the callee, the position a call of a function is recorded at."""

    callee: "Expr"
    args: Tuple["Expr", ...]
    loc: Loc


@dataclass(frozen=True)
class Decrement:
    """``operand--`` in a predicate: compare, then decrement."""

    operand: "Expr"
    loc: Loc


@dataclass(frozen=True)
class Group:
    """``(a, b, ...)``, two or more expressions."""

    items: Tuple["Expr", ...]
    loc: Loc


@dataclass(frozen=True)
class Mem:
    """``mem[address]``."""

    address: "Expr"
    loc: Loc


Expr = Union[Number, Bool, Name, Now, Unary, Binary, Index, Member, Call, Decrement, Group, Mem]

# ---- types --------------------------------------------------------------------


@dataclass(frozen=True)
class TypeArg:
    """``name = value`` of a type, or a bare ``value`` when ``name`` is None."""

    name: Optional[str]
    value: Expr
    loc: Loc


@dataclass(frozen=True)
class TypeRef:
    """``name`` or ``name<args>``; ``args`` is None without angle brackets."""

    name: str
    args: Optional[Tuple[TypeArg, ...]]
    loc: Loc


@dataclass(frozen=True)
class Param:
    name: str
    type: TypeRef
    loc: Loc


# ---- statements ---------------------------------------------------------------


@dataclass(frozen=True)
class VarDecl:
    """``[pub] let name: type [in place] [= value]``: a variable; ``place`` is None without ``in``."""

    name: str
    name_loc: Loc
    type: str
    type_loc: Loc
    place: Optional[str]
    place_loc: Optional[Loc]
    pub: bool
    value: Optional["Expr"]
    loc: Loc


@dataclass(frozen=True)
class Loop:
    body: "Block"
    cond: Optional[Expr]
    loc: Loc


@dataclass(frozen=True)
class Repeat:
    """``repeat count { body }``."""

    count: Expr
    body: "Block"
    loc: Loc


@dataclass(frozen=True)
class If:
    """``if cond { then } else { orelse }``; ``else if`` is an ``orelse`` that holds one :class:`If`."""

    cond: Expr
    then: "Block"
    orelse: Optional["Block"]
    loc: Loc


@dataclass(frozen=True)
class Break:
    loc: Loc


@dataclass(frozen=True)
class Continue:
    loc: Loc


@dataclass(frozen=True)
class Wait:
    """``wait until hold d``; ``loc`` is that of the statement, ``wait_loc`` that of the keyword."""

    until: Expr
    hold: Optional[Expr]
    loc: Loc
    wait_loc: Loc


@dataclass(frozen=True)
class Let:
    """``let name = value`` without a type, an instant: ``value`` is :class:`Now`, :class:`Wait` or :class:`Call`;
    the expansion refuses any other expression (E0813)."""

    name: str
    name_loc: Loc
    value: Union[Expr, Wait]
    loc: Loc


@dataclass(frozen=True)
class StaticAssert:
    """``static_assert(now - since relation bound)``."""

    since: str
    since_loc: Loc
    relation: str
    bound: Expr
    loc: Loc


@dataclass(frozen=True)
class Idle:
    cycles: Expr
    loc: Loc


@dataclass(frozen=True)
class Assign:
    """``target op value``: ``op`` is ``=``, or one of ``+= -= ^= &= |= <<= >>= *= /= %=``."""

    target: Expr
    op: str
    value: Expr
    loc: Loc


@dataclass(frozen=True)
class CallStmt:
    """A call as a statement: an effect such as ``rx.clear()``, or a call of a function."""

    call: Call
    loc: Loc


Effect = Union[Assign, CallStmt]


@dataclass(frozen=True)
class Tick:
    effects: Tuple[Effect, ...]
    hold: Optional[Expr]
    loc: Loc


@dataclass(frozen=True)
class ComptimeFor:
    """``comptime for var in lo..hi { body }``; ``end`` is the closing brace of the body."""

    var: str
    var_loc: Loc
    lo: Expr
    hi: Expr
    body: "Block"
    loc: Loc
    end: Loc


@dataclass(frozen=True)
class ComptimeIf:
    """``comptime if cond { then } else { orelse }``; ``else comptime if`` nests in ``orelse``."""

    cond: Expr
    then: "Block"
    orelse: Optional["Block"]
    loc: Loc


Stmt = Union[VarDecl, Loop, Repeat, If, Break, Continue, Wait, Let, StaticAssert, Idle, Assign, CallStmt, Tick,
             ComptimeFor, ComptimeIf]


@dataclass(frozen=True)
class Block:
    stmts: Tuple[Stmt, ...]
    loc: Loc
    #: The closing brace.
    end: Loc


# ---- items --------------------------------------------------------------------


@dataclass(frozen=True)
class Const:
    name: str
    name_loc: Loc
    value: Expr
    loc: Loc


@dataclass(frozen=True)
class TimeSpan:
    """``lo``, ``lo..`` or ``lo..hi``: ``open`` is set for ``lo..``."""

    lo: Expr
    hi: Optional[Expr]
    open: bool
    loc: Loc


@dataclass(frozen=True)
class Effects:
    """``! { time: ..., words: ..., regs: [...] }`` of a function; an item not written is None."""

    time: Optional[TimeSpan]
    words: Optional[Expr]
    regs: Optional[Tuple[Name, ...]]
    loc: Loc
    #: Position of each item written, by its name.
    item_locs: Tuple[Tuple[str, Loc], ...]


@dataclass(frozen=True)
class Fn:
    name: str
    name_loc: Loc
    params: Tuple[Param, ...]
    returns: Optional[TypeRef]
    effects: Optional[Effects]
    body: Block
    loc: Loc


#: Where a proc can be written to run.
PLACES = ("tcm", "ram")


@dataclass(frozen=True)
class Proc:
    name: str
    name_loc: Loc
    params: Tuple[Param, ...]
    psc: Optional[Expr]
    body: Block
    loc: Loc
    #: ``tcm`` or ``ram`` as written after ``in``; None when the size of the proc decides.
    place: Optional[str] = None


@dataclass(frozen=True)
class Channels:
    """``CH[lo..hi]``: channels ``lo`` to ``hi - 1``, pin 0 on ``lo``."""

    lo: Expr
    hi: Expr
    loc: Loc


@dataclass(frozen=True)
class Numbered:
    """``CHn`` or ``EVTn``: ``kind`` is ``"CH"`` or ``"EVT"``."""

    kind: str
    number: int
    loc: Loc


@dataclass(frozen=True)
class Binding:
    param: str
    param_loc: Loc
    value: Union[Channels, Numbered]


@dataclass(frozen=True)
class Instance:
    name: str
    name_loc: Loc
    proc: str
    proc_loc: Loc
    bindings: Tuple[Binding, ...]
    core: Optional[Expr]
    loc: Loc


Item = Union[Const, Fn, Proc, Instance]


@dataclass(frozen=True)
class File:
    name: str
    items: Tuple[Item, ...]
