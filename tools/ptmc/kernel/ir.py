# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Kernel IR: the abstract syntax of the kernel language.

The kernel is the language after expansion: no functions and no compile time
computation are left, only what becomes instructions and what is checked
about it.  A :class:`Unit` is what the back end compiles: a :class:`Proc`,
which is kernel statements over resource parameters, and an
:class:`Instance`, which binds the parameters to physical channels and
events and names the core.

The three syntactic classes of the language are three groups of node types,
and no node belongs to two of them:

* effects, what one instruction does: :class:`RegUpdate`, :class:`Clear`,
  :class:`SetEvents`, :class:`Sample`, :class:`Emit`, :class:`PinAct`,
  :class:`Load`, :class:`Store`;
* testable predicates, what one JMP decides: :class:`Compare`,
  :class:`LevelIs`;
* waitable predicates, what one WAIT waits for: :class:`Until`.

``idle d`` is not a node.  :func:`idle` writes it as the empty tick that
holds ``d - 1`` cycles, and ``idle 0`` as :class:`Skip`, a statement that
produces no instruction.

**Who uses which register.**  A node never names a machine register, except
:class:`RegDecl`, which gives one a name.  Every use is one of:

* :class:`Named` -- the register of the ``reg`` binding of that name;
* :class:`Half` -- one half of the register of a 32 bit ``reg`` binding, as
  the operand of a :class:`RegUpdate`.  It is a use of that binding;
* the shift register of a channel, which no operand names: a
  :class:`ShiftIn` parameter owns Y and a :class:`ShiftOut` parameter owns
  X.  :class:`Sample` shifts into, and :class:`Clear` rewrites, the register
  of the channel it names; :class:`Emit` shifts out of it;
* :class:`Fifo` -- the FIFO of a channel as the operand of a
  :class:`RegUpdate`: the destination pushes to the IFIFO, the source pops
  the OFIFO.  It is no register and nobody owns it;
* :class:`Const` -- ``ZERO`` and ``ALL1``, which are read only and owned by
  nobody;
* :class:`SetEvents` -- a register update whose destination is the event
  flags.  It writes no register.

**Names.**  ``reg`` bindings and captured instants share one name space, and
a name is declared once in a proc: the expansion renames what it inlines.  A
name is visible from its declaration to the end of the block that holds the
declaration.  Parameters are named by the node types that refer to them
(:class:`PinRef`, :class:`EventRef`, the ``channel`` and ``group`` fields), so
they form a name space of their own.

**Positions.**  Every statement, effect, predicate and parameter carries the
:class:`~ptmc.diag.Loc` it comes from.  Two nodes can share a position, so a
statement is identified by its :data:`Path` instead.
"""

from __future__ import annotations

import enum
from dataclasses import dataclass
from dataclasses import field
from typing import Iterator
from typing import Optional
from typing import Tuple
from typing import Union

from ..diag import Loc
from ..machine.isa import Cond
from ..machine.isa import Op
from ..machine.isa import OutAct
from ..machine.isa import Reg

#: Registers a ``reg`` binding can sit in.
PLACES = (Reg.X, Reg.XH, Reg.XL, Reg.Y, Reg.YH, Reg.YL, Reg.A, Reg.B)

# ---- operands -----------------------------------------------------------------


class Const(enum.Enum):
    """Read only operand that is no register of the program."""

    ZERO = "ZERO"
    ALL1 = "ALL1"


@dataclass(frozen=True)
class Named:
    """The register of the ``reg`` binding ``name``."""

    name: str


@dataclass(frozen=True)
class Half:
    """Bits 31..16 (``high``) or 15..0 of the register of the 32 bit ``reg`` binding ``name``.

    It is XH / XL when the binding sits in X and YH / YL when it sits in Y.
    Each half acts as a 16-bit register.  A write preserves the other half.
    The binding counts as written once both halves have been written.
    """

    name: str
    high: bool


@dataclass(frozen=True)
class Fifo:
    """The FIFO of the shift channel ``channel`` as an operand of :class:`RegUpdate`."""

    channel: str


RegOperand = Union[Named, Half, Fifo, Const]


@dataclass(frozen=True)
class PinRef:
    """Pin ``index`` of the :class:`In` or :class:`Out` parameter ``param``."""

    param: str
    index: int = 0


@dataclass(frozen=True)
class EventRef:
    """The event of the :class:`Event` parameter ``param``."""

    param: str


@dataclass(frozen=True)
class Trigger:
    """Trigger source ``source`` of the chip, ``1..127``; source 0 is no input, it always reads 0."""

    source: int


@dataclass(frozen=True)
class Pad:
    """Pad ``PAnn``."""

    pad: int


class Flag(enum.Enum):
    """Status of a FIFO."""

    EMPTY = "EMPTY"
    FULL = "FULL"


@dataclass(frozen=True)
class FifoFlag:
    """Status flag of the FIFO of the shift channel ``channel``."""

    channel: str
    flag: Flag


Signal = Union[PinRef, EventRef, Trigger, Pad, FifoFlag]

# ---- effects ------------------------------------------------------------------


@dataclass(frozen=True)
class RegUpdate:
    """``dst := src op imm`` (SET); ``imm`` is the 16 bit pattern of the instruction."""

    dst: RegOperand
    src: RegOperand
    op: Op
    imm: int
    loc: Loc


@dataclass(frozen=True)
class Clear:
    """``rx.clear()``: the shift register of the input channel ``channel`` becomes 0 (SET).

    It is the one way a program writes that register besides :class:`Sample`.
    """

    channel: str
    loc: Loc


@dataclass(frozen=True)
class SetEvents:
    """Set the events of the :class:`Event` parameters ``events`` (one SET with the destination EVTS)."""

    events: Tuple[str, ...]
    loc: Loc


@dataclass(frozen=True)
class Sample:
    """``rx.sample(d)``: shift the pins of the :class:`In` parameter ``group`` into the channel (IO)."""

    channel: str
    group: str
    loc: Loc


@dataclass(frozen=True)
class Emit:
    """``tx.emit(q)``: shift bits of the channel out to the pins of the :class:`Out` parameter ``group`` (IO)."""

    channel: str
    group: str
    loc: Loc


@dataclass(frozen=True)
class PinAct:
    """Single output action on a pin of an :class:`Out` parameter (IO).

    ``OutAct.H`` and ``OutAct.L`` are ``pin := high`` and ``pin := low``;
    ``OutAct.R`` is ``pin := toggle`` under the working assumption of P9.
    """

    pin: PinRef
    act: OutAct
    loc: Loc


@dataclass(frozen=True)
class Load:
    """``dst := mem[offset]``, or ``dst := mem[base + offset]`` when ``base`` is given (LDM / LDR)."""

    dst: Named
    base: Optional[Named]
    offset: int
    loc: Loc


@dataclass(frozen=True)
class Store:
    """``mem[offset] := src``, or ``mem[base + offset] := src`` when ``base`` is given (STM / STR)."""

    src: Named
    base: Optional[Named]
    offset: int
    loc: Loc


Effect = Union[RegUpdate, Clear, SetEvents, Sample, Emit, PinAct, Load, Store]
EFFECTS = (RegUpdate, Clear, SetEvents, Sample, Emit, PinAct, Load, Store)

# ---- predicates ---------------------------------------------------------------

#: Conditions of :class:`Compare`.
COMPARISONS = (Cond.EQ, Cond.NEQ, Cond.GT, Cond.LT, Cond.EQDEC, Cond.NEQDEC)


@dataclass(frozen=True)
class Compare:
    """Testable: ``lhs cond rhs`` with ``cond`` one of :data:`COMPARISONS`; EQDEC / NEQDEC also decrement ``lhs``."""

    lhs: Named
    cond: Cond
    rhs: Union[Named, Const]
    loc: Loc


@dataclass(frozen=True)
class LevelIs:
    """Testable: a pin or an event is at ``level``, 0 or 1 (the operands ZERO and ALL1 of the JMP)."""

    signal: Union[PinRef, EventRef]
    level: int
    loc: Loc


@dataclass(frozen=True)
class Until:
    """Waitable: ``signal`` is at ``level``, 0 or 1."""

    signal: Signal
    level: int
    loc: Loc


Test = Union[Compare, LevelIs]
TESTS = (Compare, LevelIs)

# ---- statements ---------------------------------------------------------------


@dataclass(frozen=True)
class Tick:
    """``tick { effects } hold d``: exactly one instruction; its effects take place in one cycle, then it holds."""

    effects: Tuple[Effect, ...]
    hold: int
    loc: Loc


@dataclass(frozen=True)
class Wait:
    """``wait w hold d``: exactly one WAIT.

    With ``bind`` it is ``let bind = wait w hold d``: the name stands for
    the cycle in which the condition was seen to hold.
    """

    until: Until
    hold: int
    loc: Loc
    bind: Optional[str] = None


@dataclass(frozen=True)
class If:
    """``if cond { then } else { orelse }``; an ``if`` without ``else`` has an empty ``orelse``."""

    cond: Test
    then: "Block"
    orelse: "Block"
    loc: Loc


@dataclass(frozen=True)
class Loop:
    """``loop { body } while cond``: the body runs, then the condition decides; ``cond`` None loops forever.

    ``rounds`` is set on the loop of ``repeat k``: the body runs ``k`` times
    unless it leaves the loop by ``break``.  It is a fact about the counter
    the instructions of the loop keep, which :mod:`ptmc.verify.selection`
    checks; no pass derives an instruction from it.
    """

    body: "Block"
    cond: Optional[Test]
    loc: Loc
    rounds: Optional[int] = None


@dataclass(frozen=True)
class Break:
    loc: Loc


@dataclass(frozen=True)
class Continue:
    loc: Loc


@dataclass(frozen=True)
class LetNow:
    """``let name = now``."""

    name: str
    loc: Loc


@dataclass(frozen=True)
class Drop:
    """``drop name``: end the ``reg`` binding ``name``."""

    name: str
    loc: Loc


class Relation(enum.Enum):
    """Comparison of a time assertion."""

    EQ = "=="
    GE = ">="
    LE = "<="


@dataclass(frozen=True)
class StaticAssert:
    """``static_assert(now - since relation cycles)``."""

    since: str
    relation: Relation
    cycles: int
    loc: Loc


@dataclass(frozen=True)
class RegDecl:
    """``reg name in place``, or ``pub reg`` when ``pub``; ``place`` is one of :data:`PLACES`."""

    name: str
    place: Reg
    pub: bool
    loc: Loc


@dataclass(frozen=True)
class Skip:
    """``idle 0``: no instruction."""

    loc: Loc


Stmt = Union[Tick, Wait, If, Loop, Break, Continue, LetNow, Drop, StaticAssert, RegDecl, Skip]
STMTS = (Tick, Wait, If, Loop, Break, Continue, LetNow, Drop, StaticAssert, RegDecl, Skip)
#: Statements in sequence, ``s ; s``.
Block = Tuple[Stmt, ...]


def idle(cycles: int, loc: Loc) -> Stmt:
    """``idle cycles``: nothing for ``cycles`` cycles.

    One cycle and more is the empty tick that holds one cycle less, which is
    one WAIT; whether that many cycles fit its delay field is for the
    capacity check to say.
    """
    if type(cycles) is not int or cycles < 0:
        raise ValueError(f"idle {cycles!r}: expected a number of cycles")
    return Skip(loc) if cycles == 0 else Tick((), cycles - 1, loc)


# ---- procs and instances ------------------------------------------------------


@dataclass(frozen=True)
class In:
    """``name: In<width>``: ``width`` input pins, pin 0 first."""

    name: str
    width: int
    loc: Loc


@dataclass(frozen=True)
class Out:
    """``name: Out<width>``: ``width`` output pins, pin 0 first."""

    name: str
    width: int
    loc: Loc


@dataclass(frozen=True)
class ShiftIn:
    """``name: ShiftIn<...>``: the input shift path of the core, pins -> Y -> IFIFO.

    The channel owns Y.  Every ``push_every`` bits (``1..32``) Y goes to
    the IFIFO by itself, moved a further ``extra_shift`` bits in the
    direction of the shift; ``block`` makes the core wait for room in the
    IFIFO instead of losing the word.
    """

    name: str
    right: bool
    push_every: int
    block: bool
    extra_shift: int
    loc: Loc


@dataclass(frozen=True)
class ShiftOut:
    """``name: ShiftOut<...>``: the output shift path of the core, OFIFO -> X -> pins.

    The channel owns X.  Every ``pop_every`` bits (``1..32``) X is loaded
    from the OFIFO by itself, the word moved ``extra_shift`` bits in the
    direction of the shift; ``block`` makes the core wait for a word instead
    of shifting out zeros.
    """

    name: str
    right: bool
    pop_every: int
    block: bool
    extra_shift: int
    loc: Loc


@dataclass(frozen=True)
class Event:
    """``name: Event``: one of the event flags of the PTM."""

    name: str
    loc: Loc


Param = Union[In, Out, ShiftIn, ShiftOut, Event]
PARAMS = (In, Out, ShiftIn, ShiftOut, Event)


@dataclass(frozen=True)
class Proc:
    """A procedure: kernel statements over resource parameters.

    ``end`` is the position of the closing brace, which the end marker of
    the proc is attributed to.  ``psc`` is the prescaler of the core clock,
    ``hclk / (psc + 1)``.

    ``place`` is the place written on the proc, ``"tcm"`` or ``"ram"``, None
    when the compiler decides (:mod:`ptmc.kernel.place`).  ``entry`` is the
    register, X or Y, the entry of a proc placed in RAM jumps through; it is
    None for a proc in the TCM.
    """

    name: str
    params: Tuple[Param, ...]
    body: Block
    loc: Loc
    end: Loc
    psc: int = 0
    place: Optional[str] = None
    entry: Optional[Reg] = None
    #: Position of the name of the proc, None when it has none of its own; a position for diagnostics only.
    name_loc: Optional[Loc] = field(default=None, compare=False)


@dataclass(frozen=True)
class Instance:
    """``instance name = proc(...) on core N``.

    ``pins`` gives every :class:`In` and :class:`Out` parameter its
    physical channels ``CH[n]``, pin 0 first; ``events`` gives every
    :class:`Event` parameter its event number.  ``core`` is None when the
    instance does not name a core.
    """

    name: str
    proc: str
    pins: Tuple[Tuple[str, Tuple[int, ...]], ...]
    events: Tuple[Tuple[str, int], ...]
    core: Optional[int]
    loc: Loc


@dataclass(frozen=True)
class Unit:
    """A compilation unit: a proc and the instance that binds it."""

    proc: Proc
    instance: Instance


# ---- paths --------------------------------------------------------------------

#: Identity of a statement in a proc: indexes that alternate between a
#: statement of a block and a block of that statement, from the body of the
#: proc down.  ``(2,)`` is the third statement of the body, ``(2, 1, 0)``
#: the first statement of its ``else`` arm.  The empty path is the proc.
Path = Tuple[int, ...]


def blocks(stmt: Stmt) -> Tuple[Block, ...]:
    """Blocks of a statement, in the order :data:`Path` numbers them: ``then`` and ``else``, or the loop body."""
    if isinstance(stmt, If):
        return (stmt.then, stmt.orelse)
    if isinstance(stmt, Loop):
        return (stmt.body,)
    return ()


def walk(block: Block, path: Path = ()) -> Iterator[Tuple[Path, Stmt]]:
    """Every statement of ``block`` with its path, a statement before the statements inside it."""
    for index, stmt in enumerate(block):
        here = path + (index,)
        yield here, stmt
        for number, inner in enumerate(blocks(stmt)):
            yield from walk(inner, here + (number,))


def stmt_at(block: Block, path: Path) -> Stmt:
    """The statement ``path`` names in ``block``."""
    stmt = block[path[0]]
    for number, index in zip(path[1::2], path[2::2]):
        stmt = blocks(stmt)[number][index]
    return stmt
