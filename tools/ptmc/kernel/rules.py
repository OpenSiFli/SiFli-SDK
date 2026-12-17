# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Cost and procedure rules of the kernel language.

How many words a construct takes, which jumps it consists of and how a proc
ends are part of the language: a program can be read for them without being
laid out.  Every function here takes source statements and returns facts
about them; none computes an address.  The type checker, an interpreter of
the source language and the back end call the same functions, and what the
back end lays out has to agree with them.

**Zero word statements.**  ``let x = now``, ``drop``, ``static_assert``,
``reg`` and ``idle 0`` produce no instruction (:data:`ZERO_WORD`).  Every
rule that decides a word or the configuration is stated on the program
without them: the functions below reach statements through
:func:`emitting`, or look for ``break`` / ``continue`` and for control
reaching the end of a block, which a zero word statement cannot change.  So
adding or removing one never changes a word.  :func:`check` alone looks at
them where they stand: a statement that cannot execute is an error whatever
it is.

**Words of a construct** (:func:`words`):

=============================================== ==============================
tick, wait, ``break``, ``continue``             1
``if c { break }``, ``if c { continue }``       1
``if`` whose ``then`` arm has no word           1 + W(else)
``if`` without ``else`` words, c negatable      1 + W(then)
any other ``if``                                1 + W(then) + W(else), and 1
                                                for the jump over the arm
                                                placed second, unless the arm
                                                placed first cannot reach its
                                                own end
``loop { s }``                                  W(s) + 1, or W(s) when s
                                                cannot reach its own end
``loop { s } while c``                          W(s) + 1
=============================================== ==============================

:func:`if_form` says which arm of an ``if`` is placed first and which
predicate its JMP tests.

**How a proc ends** (:func:`shape`), decided in three steps:

1. *Wrap.*  The only statement of the body that produces instructions is a
   forever loop without a ``break`` of its own, its body takes two words or
   more and ends in a tick or a wait.  The back edge is then the restart of
   the core, ``CCR.END0`` on the last word with ``REP`` = 255, and takes no
   word.
2. *No end.*  Otherwise, when no path reaches the end of the proc, there is
   no end address (``END0`` = 0).
3. *End.*  Otherwise ``END0`` is the last word when the proc takes two
   words or more and ends in a tick or a wait; if not, an end marker, one
   empty tick, is appended and ``END0`` is its address.  A proc whose end is
   reachable and that has no instruction at all is an error: the marker
   would sit at address 0, which is never an end address.

"Ends in" always means the last statement that produces instructions.
"""

from __future__ import annotations

import enum
from dataclasses import dataclass
from typing import List
from typing import Optional
from typing import Tuple
from typing import Union

from ..diag import Diagnostic
from ..diag import Note
from ..diag import PtmcError
from ..diag import error
from ..machine.isa import Cond
from . import ir

#: Statements that produce no instruction.
ZERO_WORD = (ir.LetNow, ir.Drop, ir.StaticAssert, ir.RegDecl, ir.Skip)

#: ``CCR.REP`` of a proc whose outermost loop is the restart of the core.
REP_FOREVER = 255


def emitting(block: ir.Block) -> Tuple[Tuple[int, ir.Stmt], ...]:
    """The statements of ``block`` that produce instructions, each with its index in the block."""
    return tuple((index, stmt) for index, stmt in enumerate(block) if not isinstance(stmt, ZERO_WORD))


def last_emitting(block: ir.Block) -> Optional[ir.Stmt]:
    """The last statement of ``block`` that produces instructions."""
    live = emitting(block)
    return live[-1][1] if live else None


# ---- predicates ---------------------------------------------------------------

_OPPOSITE = {Cond.EQ: Cond.NEQ, Cond.NEQ: Cond.EQ}


def negation(cond: ir.Test) -> Optional[ir.Test]:
    """The predicate that holds exactly when ``cond`` does not, if one JMP can test it.

    ``==`` and ``!=`` negate each other, and so do the two levels of a pin
    or an event.  ``>``, ``<`` and the comparisons that decrement have no
    such negation.
    """
    if isinstance(cond, ir.LevelIs):
        return ir.LevelIs(cond.signal, 1 - cond.level, cond.loc)
    if cond.cond in _OPPOSITE:
        return ir.Compare(cond.lhs, _OPPOSITE[cond.cond], cond.rhs, cond.loc)
    return None


# ---- control ------------------------------------------------------------------


def _leaves(block: ir.Block, how: type) -> bool:
    for stmt in block:
        if isinstance(stmt, how):
            return True
        if isinstance(stmt, ir.If) and (_leaves(stmt.then, how) or _leaves(stmt.orelse, how)):
            return True
    return False


def breaks(body: ir.Block) -> bool:
    """Whether the loop with this body has a ``break`` of its own, one that is not inside a loop within."""
    return _leaves(body, ir.Break)


def continues(body: ir.Block) -> bool:
    """Whether the loop with this body has a ``continue`` of its own."""
    return _leaves(body, ir.Continue)


def condition_reached(loop: ir.Loop) -> bool:
    """Whether a path reaches the condition of ``loop``: the end of its body, or a ``continue`` of its own."""
    return falls(loop.body) or continues(loop.body)


def completes(stmt: ir.Stmt) -> bool:
    """Whether control can go on to the statement after ``stmt``."""
    if isinstance(stmt, (ir.Break, ir.Continue)):
        return False
    if isinstance(stmt, ir.If):
        return falls(stmt.then) or falls(stmt.orelse)
    if isinstance(stmt, ir.Loop):
        return breaks(stmt.body) or (stmt.cond is not None and condition_reached(stmt))
    return True


def falls(block: ir.Block) -> bool:
    """Whether control can reach the end of ``block``."""
    return all(completes(stmt) for stmt in block)


# ---- the form of an if and of a loop ------------------------------------------


@dataclass(frozen=True)
class IfForm:
    """The instructions an ``if`` is made of, besides those of its arms.

    The statement starts with a JMP on ``test``.  When ``jump`` is set that
    is all of it: the JMP goes where the ``break`` or ``continue`` goes.
    Otherwise the arm ``first`` follows the JMP and the JMP goes to the
    other arm; with ``skip`` an unconditional JMP at the end of the first arm
    passes over the second.
    """

    jump: Optional[Union[ir.Break, ir.Continue]]
    #: The condition of the statement or its negation.
    test: ir.Test
    negated: bool
    #: 0 for ``then``, 1 for ``else``, as :func:`ptmc.kernel.ir.blocks` numbers them.
    first: int
    skip: bool

    @property
    def words(self) -> int:
        """Words of the JMPs of the statement itself."""
        return 2 if self.skip else 1


def if_form(stmt: ir.If) -> IfForm:
    """How ``stmt`` becomes instructions.

    The ``then`` arm is placed first when the condition has a negation one
    JMP can test.  A ``then`` arm without words needs none: the condition
    itself jumps over the ``else`` arm.  No JMP is spent on passing over an
    arm without words, nor at the end of an arm control cannot reach.
    """
    then_live = emitting(stmt.then)
    if len(then_live) == 1 and isinstance(then_live[0][1], (ir.Break, ir.Continue)) and words(stmt.orelse) == 0:
        return IfForm(then_live[0][1], stmt.cond, False, 0, False)
    negated = negation(stmt.cond)
    if words(stmt.then) == 0:
        return IfForm(None, stmt.cond, False, 1, False)
    if negated is not None:
        return IfForm(None, negated, True, 0, falls(stmt.then) and words(stmt.orelse) > 0)
    return IfForm(None, stmt.cond, False, 1, falls(stmt.orelse))


def loop_jump(loop: ir.Loop) -> bool:
    """Whether a loop that is not the wrap of its proc ends in a JMP of its own.

    That is the test of its condition, or the jump back of a forever loop.
    A forever loop whose body cannot reach its own end has none.
    """
    return loop.cond is not None or falls(loop.body)


class Role(enum.Enum):
    """Which instruction of its statement a word is."""

    STEP = "step"  #: the instruction of a tick or of a wait
    TEST = "test"  #: the JMP that tests the condition of an ``if``
    SKIP = "skip"  #: the JMP at the end of the first arm of an ``if``, over the second
    BACK = "back"  #: the JMP back to the head of a forever loop
    WHILE = "while"  #: the JMP that tests the condition of a loop
    BREAK = "break"
    CONTINUE = "continue"
    END = "end"  #: the end marker of the proc; in the TCM, the end word of a proc in RAM
    ENTRY = "entry"  #: the three words in the TCM that jump to a proc in RAM
    LEAVE = "leave"  #: the jump in RAM back to the end word in the TCM
    ENTER = "enter"  #: the jump in RAM to a fragment kept in the TCM
    RETURN = "return"  #: the three words in the TCM after a fragment that jump back to RAM


# ---- words --------------------------------------------------------------------


def stmt_words(stmt: ir.Stmt) -> int:
    """W of one statement."""
    if isinstance(stmt, ZERO_WORD):
        return 0
    if isinstance(stmt, ir.If):
        form = if_form(stmt)
        if form.jump is not None:
            return 1
        return form.words + words(stmt.then) + words(stmt.orelse)
    if isinstance(stmt, ir.Loop):
        return words(stmt.body) + (1 if loop_jump(stmt) else 0)
    return 1


def words(block: ir.Block) -> int:
    """W of a block: the words its statements take, from the statements alone."""
    return sum(stmt_words(stmt) for stmt in block)


# ---- the proc -----------------------------------------------------------------


class Ending(enum.Enum):
    """How a proc ends, the outcome of the three steps."""

    WRAP = "wrap"  #: step 1: the outermost loop restarts through END0 and REP
    NEVER = "never"  #: step 2: no path reaches the end, no end address
    LAST = "last"  #: step 3: END0 is the last instruction of the proc
    MARKER = "marker"  #: step 3: END0 is an end marker appended to the proc


@dataclass(frozen=True)
class Shape:
    """A proc as a whole: how it ends and how many words it takes."""

    ending: Ending
    #: Words of the proc, an end marker included.
    words: int
    #: Path of the loop of :attr:`Ending.WRAP`.
    wrapped: Optional[ir.Path] = None

    @property
    def rep(self) -> int:
        """``CCR.REP``."""
        return REP_FOREVER if self.ending is Ending.WRAP else 0

    @property
    def end0(self) -> int:
        """``CCR.END0``: the last word of the proc, or 0 for no end address."""
        return 0 if self.ending is Ending.NEVER else self.words - 1


def shape(proc: ir.Proc) -> Shape:
    """The three steps for ``proc``.

    :raises PtmcError: the end of the proc is reachable and it has no instruction.
    """
    body = proc.body
    live = emitting(body)
    if len(live) == 1 and isinstance(live[0][1], ir.Loop) and live[0][1].cond is None:
        index, loop = live[0]
        inner = words(loop.body)
        if not breaks(loop.body) and inner >= 2 and isinstance(last_emitting(loop.body), (ir.Tick, ir.Wait)):
            return Shape(Ending.WRAP, inner, (index,))
    total = words(body)
    if not falls(body):
        return Shape(Ending.NEVER, total)
    if total == 0:
        raise error(
            "E0303", f"proc `{proc.name}` ends without having executed an instruction", proc.loc,
            notes=[Note("a task ends after the instruction at CCR.END0, and address 0 is never an end address: "
                        "the core would go on into what the program before it left in the TCM")],
            hint="give the proc an instruction, for example `idle 1`")
    if total >= 2 and isinstance(last_emitting(body), (ir.Tick, ir.Wait)):
        return Shape(Ending.LAST, total)
    return Shape(Ending.MARKER, total + 1)


@dataclass(frozen=True)
class Share:
    """Words of the instructions that belong to one statement itself; the empty path is the end marker."""

    path: ir.Path
    words: int
    what: str


def _own(stmt: ir.Stmt, wrapped: bool) -> Tuple[int, str]:
    if isinstance(stmt, ir.If):
        form = if_form(stmt)
        if form.jump is not None:
            return 1, "conditional `break`" if isinstance(form.jump, ir.Break) else "conditional `continue`"
        return form.words, "test of the `if`" + (" and the jump over its other arm" if form.skip else "")
    if isinstance(stmt, ir.Loop):
        if wrapped or not loop_jump(stmt):
            return 0, ""
        return 1, "jump back of the `loop`" if stmt.cond is None else "condition of the `loop`"
    names = {ir.Tick: "tick", ir.Wait: "wait", ir.Break: "`break`", ir.Continue: "`continue`"}
    return (1, names[type(stmt)]) if type(stmt) in names else (0, "")


def breakdown(proc: ir.Proc) -> Tuple[Share, ...]:
    """The words of ``proc`` statement by statement, in source order; they add up to ``shape(proc).words``."""
    form = shape(proc)
    shares: List[Share] = []
    skipped: Optional[ir.Path] = None
    for path, stmt in ir.walk(proc.body):
        # the `break` or `continue` of a conditional jump is the JMP of its `if`
        if skipped is not None and path[:len(skipped)] == skipped:
            continue
        count, what = _own(stmt, path == form.wrapped)
        if count:
            shares.append(Share(path, count, what))
        if isinstance(stmt, ir.If) and if_form(stmt).jump is not None:
            skipped = path
    if form.ending is Ending.MARKER:
        shares.append(Share((), 1, "end marker"))
    return tuple(shares)


def check_size(proc: ir.Proc, window: int) -> None:
    """Raise :class:`~ptmc.diag.PtmcError` when ``proc`` takes more than ``window`` words."""
    total = shape(proc).words
    if total <= window:
        return
    notes = [Note(f"{share.words} word{'s' if share.words > 1 else ''}: {share.what}",
                  ir.stmt_at(proc.body, share.path).loc if share.path else proc.end)
             for share in breakdown(proc)]
    hint = None
    if proc.place == "tcm":
        notes.append(Note("the proc is written `in tcm`"))
        hint = "without `in tcm` a proc that does not fit the TCM is placed in RAM"
    raise error("E0401", f"proc `{proc.name}` takes {total} words, the TCM window of a core holds {window}",
                proc.loc, notes=notes, hint=hint)


# ---- statements that cannot execute -------------------------------------------


def _why(stmt: ir.Stmt) -> str:
    if isinstance(stmt, ir.Break):
        return "control leaves the loop here"
    if isinstance(stmt, ir.Continue):
        return "control goes on with the next round of the loop here"
    if isinstance(stmt, ir.If):
        return "neither arm of this `if` reaches its end"
    if stmt.cond is None:
        return "this loop has no `break`, so it never ends"
    return "no path leaves this loop"


def _unreachable(block: ir.Block, found: List[Diagnostic]) -> None:
    for index, stmt in enumerate(block):
        for inner in ir.blocks(stmt):
            _unreachable(inner, found)
        if isinstance(stmt, ir.Loop) and stmt.cond is not None and not condition_reached(stmt):
            found.append(Diagnostic(
                "E0302", "no path reaches the condition of this loop", stmt.cond.loc,
                (Note("its body never reaches its own end and has no `continue`", stmt.loc),),
                "write the loop without `while`"))
        if not completes(stmt) and index + 1 < len(block):
            found.append(Diagnostic(
                "E0301", "this statement can never execute", block[index + 1].loc, (Note(_why(stmt), stmt.loc),),
                "remove it, or let the statement before it complete"))
            return


def check(proc: ir.Proc) -> None:
    """Raise :class:`~ptmc.diag.PtmcError` when ``proc`` breaks a rule that needs no layout.

    A statement that follows one control never gets past, a loop condition
    no path reaches, and a proc that would end without an instruction.
    """
    found: List[Diagnostic] = []
    _unreachable(proc.body, found)
    if not found:
        try:
            shape(proc)
        except PtmcError as empty:
            found.extend(empty.diagnostics)
    if found:
        raise PtmcError(found)
