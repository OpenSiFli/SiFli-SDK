# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Where a proc runs: the TCM window of its core, or a buffer in RAM.

A proc written ``in tcm`` or ``in ram`` is placed there.  Other procs run in
the TCM if they fit in one window, and in RAM otherwise.
The proc's statements determine its word count (:mod:`ptmc.kernel.rules`),
so placement is known before register allocation.

A proc in RAM keeps these parts in the TCM, in this order:

* the entry, three words: ``SET rL``, ``SET rH`` with the halves of the
  address the program continues at, and ``JMP r``, ``r`` being
  :attr:`ptmc.kernel.ir.Proc.entry`;
* every fragment (:class:`Fragment`), followed by three words like the entry
  that go back to RAM after it;
* the end word, an empty tick at ``END0``, unless no path reaches the end of
  the proc: the machine compares ``END0`` with addresses of the TCM only, so
  a proc that ends jumps to it from RAM, and a proc whose outermost loop
  wraps goes round through it and the entry.

A fragment is the statements from the capture of an instant to a time
assertion ``==`` or ``<=`` on it, and the source statement right after the
assertion when that is ticks and waits only (:func:`_after`): all its
instructions, the first starting at the instant the assertion is about.  A
statement with an ``if``, a loop, ``break`` or ``continue`` stays out, and
nothing is added when the block ends at the assertion: the instant asserted
is then where the way back to RAM starts.  An assertion inside an ``if`` or a loop of the block of
the capture adds nothing after that statement.  Each step in RAM may stall,
so the assertion holds only on steps that stay in the TCM.

A fragment is entered from RAM by ``JMP_TCMn`` before its first statement
and left by the three words after its last one and the drops right after
that.  It is statements in sequence in one block that control enters at the
first and leaves after the last: no ``break`` or ``continue`` of a loop
around leaves it, and its end is reachable.

Nothing here computes an address; the layout places the parts as said.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict
from typing import List
from typing import Optional
from typing import Tuple

from ..diag import CallSite
from ..diag import Loc
from ..diag import Note
from ..diag import error
from ..machine.chips import sf32lb57x as chip
from . import ir
from . import rules
from .rules import Role

#: Words a TCM window holds, which decides the place of a proc.
TCM_WINDOW = chip.TCM_WORDS_PER_CORE
#: Words of the entry, and of the way back to RAM after a fragment.
ENTRY_WORDS = 3
#: Why a proc that does not say where it runs is in RAM.
TOO_LARGE = f"the program does not fit the {TCM_WINDOW} words of a TCM window"
#: Why a proc written ``in ram`` is there.
WRITTEN = "the proc is written `in ram`"


@dataclass(frozen=True)
class Fragment:
    """Statements ``first`` to ``last`` of the block ``block`` kept in the TCM of a proc in RAM."""

    #: The block: ``()`` for the body of the proc, else the path of a statement and the number of its block.
    block: ir.Path
    first: int
    last: int
    #: Index in the block the way back to RAM comes before: past ``last`` and the drops right after it.
    back: int
    words: int
    #: The time assertion that keeps it in the TCM, the first one when there are several.
    loc: Loc

    @property
    def path(self) -> ir.Path:
        """Path of the first statement, which the jump into the fragment and the way back are named by."""
        return self.block + (self.first,)

    def holds(self, path: ir.Path) -> bool:
        """Whether the statement ``path`` is in the fragment, or inside one of its statements."""
        size = len(self.block)
        return len(path) > size and path[:size] == self.block and self.first <= path[size] <= self.last


@dataclass(frozen=True)
class Placement:
    """Where a proc runs and how many words it keeps in each place."""

    ram: bool
    #: Why it is in RAM; empty for a proc in the TCM.
    why: str
    shape: rules.Shape
    fragments: Tuple[Fragment, ...]
    #: Words in the TCM window.
    tcm: int
    #: Words in the buffer in RAM; 0 for a proc in the TCM.
    ram_words: int

    @property
    def end(self) -> bool:
        """Whether a proc in RAM has the end word."""
        return self.ram and self.shape.ending is not rules.Ending.NEVER

    @property
    def rep(self) -> int:
        """``CCR.REP``."""
        return self.shape.rep

    @property
    def end0(self) -> int:
        """``CCR.END0``: the end word of a proc in RAM, else as :class:`ptmc.kernel.rules.Shape` says."""
        if not self.ram:
            return self.shape.end0
        return self.tcm - 1 if self.end else 0

    def in_ram(self, path: ir.Path, role: Role) -> bool:
        """Whether the instruction ``role`` of the statement ``path`` is fetched from RAM."""
        if not self.ram or role in (Role.ENTRY, Role.RETURN, Role.END):
            return False
        if role in (Role.LEAVE, Role.ENTER):
            return True
        return not any(fragment.holds(path) for fragment in self.fragments)

    def entering(self) -> Dict[ir.Path, Fragment]:
        """Path of the first statement of each fragment -> the fragment."""
        return {fragment.path: fragment for fragment in self.fragments}

    def returning(self) -> Dict[ir.Path, Fragment]:
        """``block + (back,)`` of each fragment, a statement or the end of its block -> the fragment."""
        return {fragment.block + (fragment.back,): fragment for fragment in self.fragments}


def _block(body: ir.Block, path: ir.Path) -> ir.Block:
    return body if not path else ir.blocks(ir.stmt_at(body, path[:-1]))[path[-1]]


def _escape(stmts: ir.Block) -> Optional[ir.Stmt]:
    """A ``break`` or ``continue`` in ``stmts`` that leaves a loop around them."""
    for stmt in stmts:
        if isinstance(stmt, (ir.Break, ir.Continue)):
            return stmt
        if isinstance(stmt, ir.If):
            found = _escape(stmt.then) or _escape(stmt.orelse)
            if found is not None:
                return found
    return None


def _found(proc: ir.Proc) -> List[List]:
    """``[block, first, last, loc]`` of the statements each assertion ``==`` / ``<=`` needs in the TCM."""
    body = proc.body
    captures: Dict[str, Tuple[ir.Path, int]] = {}
    for path, stmt in ir.walk(body):
        name = stmt.name if isinstance(stmt, ir.LetNow) else stmt.bind if isinstance(stmt, ir.Wait) else None
        if name is not None:
            captures[name] = (path[:-1], path[-1])
    found = []
    for path, stmt in ir.walk(body):
        if not isinstance(stmt, ir.StaticAssert) or stmt.relation is ir.Relation.GE or stmt.since not in captures:
            continue
        block, first = captures[stmt.since]
        size = len(block)
        # an assertion out of the scope of its instant is the validation's to report
        if len(path) <= size or path[:size] != block or path[size] < first:
            continue
        last = path[size]
        if len(path) == size + 1:
            last = _after(_block(body, block), last)
        found.append([block, first, last, stmt.loc])
    return found


def _position(loc: Loc, calls: Tuple[CallSite, ...], depth: int) -> Optional[Tuple[int, int]]:
    """Line and column of ``loc`` in the body ``calls[:depth]`` stands for: the proc, or an inlined function.

    A node of a call written there is at that call.  None when ``loc`` is outside that body.
    """
    if loc.calls[:depth] != calls[:depth]:
        return None
    if len(loc.calls) > depth:
        return loc.calls[depth].line, loc.calls[depth].col
    return loc.line, loc.col


def _round(loc: Loc, depth: int) -> Tuple[Tuple[int, int, int, int], ...]:
    """The rounds of the ``comptime for`` loops around ``loc`` written in the bodies down to ``depth``."""
    return tuple(each for each in loc.rounds if each[0] <= depth)


def _after(stmts: ir.Block, last: int) -> int:
    """``last``, the index of an assertion, moved to the end of the source statement right after it.

    It stays where it is when that statement has an ``if``, a loop,
    ``break`` or ``continue``, or when the block ends first.

    The IR does not mark where a source statement ends; the positions of
    the statements tell.  Those of one source statement are inside its text,
    and its last one is at its own position, which is the least of them: a
    store or a condition starts with the instructions of its value.  So the
    statement is the shortest run of instructions after the assertion that
    ends at the least position of the run and is followed only by positions
    past all of its own: the operands of ``&&`` and ``||`` each come at
    their own position, rising, before the jump at the ``if``.
    Positions are taken in the body the assertion and the run are written
    in, the proc or a function.  Each round of a ``comptime for`` is
    statements of its own: the run keeps to the round of its first
    instruction (:attr:`ptmc.diag.Loc.rounds`), and a call in one round
    is not the call of another, though both are at one call site.  A
    position not past the assertion ends the run as well, such as the test
    a ``<=`` or ``>=`` loop adds at the end of its body at the head of the
    loop; but not when the run starts in another round of a loop around
    the assertion, where the positions start over.
    """
    words = [index for index in range(last + 1, len(stmts)) if not isinstance(stmts[index], rules.ZERO_WORD)]
    if not words:
        return last
    calls = stmts[last].loc.calls
    first = stmts[words[0]].loc.calls
    depth = 0
    while (depth < min(len(calls), len(first)) and calls[depth] == first[depth]
           and _round(stmts[last].loc, depth) == _round(stmts[words[0]].loc, depth)):
        depth += 1
    rounds = _round(stmts[words[0]].loc, depth)
    asserted = _position(stmts[last].loc, calls, depth)
    mine = _round(stmts[last].loc, depth)
    behind = rounds[:len(mine)] == mine or mine[:len(rounds)] == rounds
    keys = []
    for index in words:
        key = _position(stmts[index].loc, calls, depth)
        if key is None or _round(stmts[index].loc, depth) != rounds or (behind and key <= asserted):
            break
        keys.append(key)
    for count, key in enumerate(keys, 1):
        if key == min(keys[:count]) and (count == len(keys) or max(keys[:count]) < min(keys[count:])):
            statement = words[:count]
            break
    else:
        return last
    if not all(isinstance(stmts[index], (ir.Tick, ir.Wait)) for index in statement):
        return last
    return statement[-1]


def _settle(body: ir.Block, found: List[List]) -> List[List]:
    """Ranges joined where they meet in one block, and dropped where they lie inside another."""
    while True:
        found.sort(key=lambda item: (item[0], item[1]))
        joined: List[List] = []
        for item in found:
            if joined and joined[-1][0] == item[0]:
                prev = joined[-1]
                stmts = _block(body, item[0])
                between = [stmt for stmt in stmts[prev[2] + 1:item[1]] if not isinstance(stmt, rules.ZERO_WORD)]
                if not between:
                    prev[2] = max(prev[2], item[2])
                    continue
            joined.append(list(item))
        kept = []
        for item in joined:
            block = item[0]
            inside = any(other is not item and len(block) > len(other[0]) and block[:len(other[0])] == other[0]
                         and other[1] <= block[len(other[0])] <= other[2] for other in joined)
            if not inside:
                kept.append(item)
        if len(kept) == len(found):
            return kept
        found = kept


def fragments(proc: ir.Proc) -> Tuple[Fragment, ...]:
    """The fragments of ``proc`` were it in RAM, in source order.

    :raises PtmcError: E0403, the statements of an assertion are not a fragment
    """
    body = proc.body
    out = []
    for block, first, last, loc in _settle(body, _found(proc)):
        stmts = _block(body, block)
        part = stmts[first:last + 1]
        words = rules.words(part)
        if words == 0:
            continue
        leaves = _escape(part)
        if leaves is not None:
            raise error("E0403", "the statements of this time assertion cannot stay in the TCM: control can leave "
                        "them in the middle", loc,
                        notes=[Note(f"`{'break' if isinstance(leaves, ir.Break) else 'continue'}` leaves them here",
                                    leaves.loc),
                               Note("the proc runs from RAM, and only the steps in the TCM have an exact time")],
                        hint="capture the instant and assert within one loop, or place the proc `in tcm`")
        if not rules.falls(part):
            raise error("E0403", "the statements of this time assertion cannot stay in the TCM: control never "
                        "gets past them", loc,
                        notes=[Note("the proc runs from RAM, and only the steps in the TCM have an exact time")],
                        hint="assert on statements that complete, or place the proc `in tcm`")
        back = last + 1
        while back < len(stmts) and isinstance(stmts[back], ir.Drop):
            back += 1
        out.append(Fragment(block, first, last, back, words, loc))
    return tuple(sorted(out, key=lambda fragment: fragment.path))


def placement(proc: ir.Proc) -> Placement:
    """Where ``proc`` runs.

    :raises PtmcError: E0303 as :func:`ptmc.kernel.rules.shape` raises it; for a proc in RAM, E0403
        (:func:`fragments`) and E0401, its parts in the TCM take more than a window
    """
    form = rules.shape(proc)
    if proc.place == "tcm" or (proc.place is None and form.words <= TCM_WINDOW):
        return Placement(False, "", form, (), form.words, 0)
    found = fragments(proc)
    end = 0 if form.ending is rules.Ending.NEVER else 1
    tcm = ENTRY_WORDS + sum(fragment.words + ENTRY_WORDS for fragment in found) + end
    if tcm > TCM_WINDOW:
        notes = [Note(f"the proc runs from RAM ({WRITTEN if proc.place == 'ram' else TOO_LARGE}), and these parts "
                      "of it stay in the TCM"),
                 Note(f"{ENTRY_WORDS} words: the entry, which jumps to RAM", proc.loc)]
        notes += [Note(f"{fragment.words + ENTRY_WORDS} words: the {fragment.words} this time assertion keeps in the "
                       f"TCM and {ENTRY_WORDS} that go back to RAM", fragment.loc) for fragment in found]
        if end:
            what = "where the loop wraps" if form.ending is rules.Ending.WRAP else "the end of the task"
            notes.append(Note(f"1 word: {what}, which the machine only finds in the TCM", proc.end))
        raise error("E0401", f"proc `{proc.name}` keeps {tcm} words in the TCM, the TCM window of a core holds "
                    f"{TCM_WINDOW}", proc.loc, notes=notes,
                    hint="assert exact times on fewer statements, or turn an assertion into `>=`")
    words = form.words if form.ending is rules.Ending.WRAP else rules.words(proc.body)
    ram_words = words - sum(fragment.words for fragment in found) + len(found) + end
    return Placement(True, WRITTEN if proc.place == "ram" else TOO_LARGE, form, found, tcm, ram_words)
