# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Forward analysis of a proc along its control flow, the frame of the type rules.

Timing and register analysis both merge an edge only at its destination.

* After an ``if``: the ends of the arms that reach their end.  An arm that
  ends in ``break`` or ``continue`` takes no part.
* The head of a loop: the entry, the end of the body and every
  ``continue`` (:meth:`Flow.head`; the end of the body and the
  ``continue`` edges reach the head through the condition when there is
  one).
* The condition of a loop: the end of the body and every ``continue``.
* After a loop: every ``break`` and the condition when it does not hold.

A name leaves the state where the block that declares it ends, so every
merge keeps the names in scope at the statement that merges.

A subclass gives the state and what each statement does to it.  The cycles
an edge takes come from :mod:`ptmc.kernel.cycles`; :meth:`Flow.spend` is
where a state that counts cycles sees them, and :meth:`Flow.stall` where it
sees the least cycles of an edge that can take more.

A proc in RAM (:mod:`ptmc.kernel.place`) is walked with the instructions
its place adds: the entry before the body, the jump into each fragment
before its first statement and the way back to RAM after it, and the jump
to the end word and the end word where the proc ends or its outermost loop
wraps; the wrap also passes the entry again.  An instruction fetched from
RAM takes at least :func:`ptmc.kernel.cycles.ram_cycles` and may take more,
including jumps from RAM back into the TCM (``ENTER``, ``LEAVE``); jumps
from the TCM to RAM (``ENTRY``, ``RETURN``) are fetched from the TCM and
take at least ``jmp_taken_cycles`` while still marked unbounded because
control enters RAM.  A loop is analysed until its
head no longer changes; only the last pass over a statement records and
reports (:attr:`Flow.final`), so a statement is reported once.
"""

from __future__ import annotations

import abc
from dataclasses import dataclass
from dataclasses import field
from typing import Generic
from typing import List
from typing import Optional
from typing import Tuple
from typing import TypeVar

from ..machine.params import Params
from ..diag import Loc
from . import cycles
from . import ir
from . import place
from . import rules
from .rules import Role

S = TypeVar("S")

#: Names in scope at a statement, in the order they are declared.
Visible = Tuple[str, ...]


def declares(stmt: ir.Stmt) -> Optional[str]:
    """The name ``stmt`` declares: a ``reg`` binding or an instant."""
    if isinstance(stmt, (ir.RegDecl, ir.LetNow)):
        return stmt.name
    if isinstance(stmt, ir.Wait):
        return stmt.bind
    return None


@dataclass
class _Exits(Generic[S]):
    """States that leave the body of the innermost loop by ``break`` and by ``continue``."""

    breaks: List[S] = field(default_factory=list)
    continues: List[S] = field(default_factory=list)


class Flow(abc.ABC, Generic[S]):
    """One pass of an analysis over ``proc``; :meth:`run` walks it."""

    def __init__(self, proc: ir.Proc, params: Params) -> None:
        self.proc = proc
        self.params = params
        self.shape = rules.shape(proc)
        self.place = place.placement(proc)
        self._enters = self.place.entering()
        self._returns = self.place.returning()
        #: Whether this pass over the statement at hand is the last one: only then record and report.
        self.final = True
        self._loops: List[_Exits[S]] = []

    # ---- what a subclass gives -------------------------------------------------

    @abc.abstractmethod
    def start(self) -> S:
        """State at the start of the proc."""

    @abc.abstractmethod
    def restrict(self, state: S, visible: Visible) -> S:
        """``state`` with only the names of ``visible``."""

    @abc.abstractmethod
    def merge(self, states: List[S], at: ir.Stmt) -> S:
        """The states of the edges that meet after or inside ``at``; ``states`` is not empty."""

    @abc.abstractmethod
    def head(self, entry: S, back: Optional[S], loop: ir.Loop) -> S:
        """State at the head of ``loop`` from its entry and the merge of the edges back to it, if any."""

    def spend(self, state: S, count: int) -> S:
        """``state`` after an edge that takes ``count`` cycles."""
        return state

    def stall(self, state: S, count: int, why: Tuple[Loc, str]) -> S:
        """``state`` after an edge that takes ``count`` cycles or more, for the reason ``why``."""
        return self.spend(state, count)

    def same(self, one: S, other: S) -> bool:
        """Whether two heads of a loop are the same, so that the analysis of the loop is done."""
        return one == other

    @abc.abstractmethod
    def simple(self, state: S, path: ir.Path, stmt: ir.Stmt) -> S:
        """``state`` after a tick, a wait or a zero word statement."""

    def test(self, state: S, cond: ir.Test, path: ir.Path) -> S:
        """``state`` after the condition of the ``if`` or the loop ``path`` is evaluated."""
        return state

    def at(self, state: S, path: ir.Path, role: Role) -> None:
        """An instruction of the statement ``path`` starts in ``state``."""

    def before(self, state: S, path: ir.Path) -> None:
        """Control reaches the statement ``path`` in ``state``."""

    # ---- the cost of an instruction -------------------------------------------------

    def cost(self, state: S, path: ir.Path, role: Role, count: int) -> S:
        """``state`` after the instruction ``role`` of the statement ``path``, which takes ``count`` cycles."""
        if not self.place.in_ram(path, role):
            return self.spend(state, count)
        loc = ir.stmt_at(self.proc.body, path).loc if path else self.proc.loc
        return self.stall(state, cycles.ram_cycles(count, self.params, self.proc.psc),
                          (loc, "this instruction is fetched from RAM, which can take longer"))

    def _switch(self, state: S, loc: Loc, in_ram: bool = False) -> S:
        least = cycles.ram_cycles(self.params.jmp_taken_cycles, self.params, self.proc.psc) if in_ram \
            else self.params.jmp_taken_cycles
        return self.stall(state, least,
                          (loc, "control moves between the TCM and RAM here, through a fetch from RAM"))

    def entry(self, state: S) -> S:
        """The entry of a proc in RAM: two SETs and the jump to RAM."""
        self.at(state, (), Role.ENTRY)
        return self._switch(self.spend(state, 2), self.proc.loc)

    def enter(self, state: S, fragment: place.Fragment) -> S:
        """The jump from RAM into ``fragment``."""
        self.at(state, fragment.path, Role.ENTER)
        return self._switch(state, fragment.loc, in_ram=True)

    def resume(self, state: S, fragment: place.Fragment) -> S:
        """The way back to RAM after ``fragment``: two SETs and the jump."""
        self.at(state, fragment.path, Role.RETURN)
        return self._switch(self.spend(state, 2), fragment.loc)

    def finish(self, state: S) -> S:
        """The jump from RAM to the end word of a proc in RAM, and the end word."""
        self.at(state, (), Role.LEAVE)
        state = self._switch(state, self.proc.end, in_ram=True)
        self.at(state, (), Role.END)
        return self.spend(state, self.params.wait_cycles)

    # ---- the walk -----------------------------------------------------------------

    def run(self) -> Optional[S]:
        """Walk the proc; the state at its end, None when no path reaches it."""
        state = self.start()
        if self.place.ram:
            state = self.entry(state)
        end = self.block(self.proc.body, (), state, (), None)
        if end is not None and self.place.ram:
            self.finish(end)
        elif end is not None and self.shape.ending is rules.Ending.MARKER:
            self.at(end, (), Role.END)
        return end

    def block(self, stmts: ir.Block, path: ir.Path, state: Optional[S], visible: Visible,
              jump: Optional[ir.Path]) -> Optional[S]:
        """``jump`` is the path of the ``break`` or ``continue`` that is the JMP of the ``if`` around."""
        for index, stmt in enumerate(stmts):
            if state is None:
                return None
            here = path + (index,)
            if here in self._returns:
                state = self.resume(state, self._returns[here])
            if here in self._enters:
                state = self.enter(state, self._enters[here])
            self.before(state, here)
            state = self.stmt(stmt, here, state, visible, jump)
            name = declares(stmt)
            if name is not None:
                visible = visible + (name,)
        end = path + (len(stmts),)
        if state is not None and end in self._returns:
            state = self.resume(state, self._returns[end])
        return state

    def stmt(self, stmt: ir.Stmt, path: ir.Path, state: S, visible: Visible,
             jump: Optional[ir.Path]) -> Optional[S]:
        if isinstance(stmt, ir.If):
            return self.branch(stmt, path, state, visible)
        if isinstance(stmt, ir.Loop):
            return self.loop(stmt, path, state, visible)
        if isinstance(stmt, (ir.Break, ir.Continue)):
            leaves = isinstance(stmt, ir.Break)
            if path != jump:
                role = Role.BREAK if leaves else Role.CONTINUE
                self.at(state, path, role)
                state = self.cost(state, path, role, cycles.jump_cycles(self.params))
            exits = self._loops[-1]
            (exits.breaks if leaves else exits.continues).append(state)
            return None
        if isinstance(stmt, (ir.Tick, ir.Wait)):
            self.at(state, path, Role.STEP)
        return self.simple(state, path, stmt)

    def branch(self, stmt: ir.If, path: ir.Path, state: S, visible: Visible) -> Optional[S]:
        form = rules.if_form(stmt)
        self.at(state, path, Role.TEST)
        state = self.test(state, stmt.cond, path)
        costs = cycles.if_cycles(stmt, self.params)
        jump = path + (0, rules.emitting(stmt.then)[0][0]) if form.jump is not None else None
        ends: List[S] = []
        for arm, stmts in enumerate(ir.blocks(stmt)):
            end = self.block(stmts, path + (arm,), self.cost(state, path, Role.TEST, costs.enter[arm]), visible,
                             jump if arm == 0 else None)
            if end is None:
                continue
            end = self.restrict(end, visible)
            if arm == form.first and form.skip:
                self.at(end, path, Role.SKIP)
                ends.append(self.cost(end, path, Role.SKIP, costs.leave[arm]))
            else:
                ends.append(self.spend(end, costs.leave[arm]))
        return self.merge(ends, stmt) if ends else None

    def loop(self, stmt: ir.Loop, path: ir.Path, state: S, visible: Visible) -> Optional[S]:
        costs = cycles.loop_cycles(stmt, self.params, path == self.shape.wrapped)
        head = self.head(state, None, stmt)
        final, self.final = self.final, False
        while True:
            back, _exits = self.round(stmt, path, head, visible, costs)
            again = self.head(state, back, stmt)
            if self.same(again, head):
                break
            head = again
        self.final = final
        _back, exits = self.round(stmt, path, head, visible, costs)
        return self.merge(exits, stmt) if exits else None

    def round(self, stmt: ir.Loop, path: ir.Path, head: S, visible: Visible,
              costs: cycles.LoopCycles) -> Tuple[Optional[S], List[S]]:
        """One pass over the body from ``head``: the merge of the edges back to the head, and the exits."""
        exits: _Exits[S] = _Exits()
        self._loops.append(exits)
        end = self.block(stmt.body, path + (0,), head, visible, None)
        self._loops.pop()
        if end is not None:
            end = self.restrict(end, visible)
        continues = [self.restrict(each, visible) for each in exits.continues]
        out = [self.restrict(each, visible) for each in exits.breaks]
        back: List[S] = []
        if stmt.cond is None:
            if end is not None:
                if path != self.shape.wrapped:
                    self.at(end, path, Role.BACK)
                    back.append(self.cost(end, path, Role.BACK, costs.back))
                elif self.place.ram:
                    # through the end word, the restart and the entry back to the head in RAM
                    back.append(self.entry(self.spend(self.finish(end), costs.back)))
                else:
                    back.append(self.spend(end, costs.back))
            back += continues
        else:
            reach = ([end] if end is not None else []) + continues
            if reach:
                test = self.merge(reach, stmt)
                self.at(test, path, Role.WHILE)
                test = self.test(test, stmt.cond, path)
                back.append(self.cost(test, path, Role.WHILE, costs.again))
                out.append(self.cost(test, path, Role.WHILE, costs.leave))
        return (self.merge(back, stmt) if back else None), out
