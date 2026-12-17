# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""The time state of a proc, the time record of its listing and the time assertions it has to satisfy.

``now`` is the boundary at which the next instruction can start.
For every instant ``t`` in scope, ``Δ(t) = [lo, hi]`` gives the cycles
from ``t`` to ``now``.  The upper bound ``hi`` may be unbounded.

* ``let t = now`` makes ``Δ(t) = [0, 0]``;
* a timed tick adds its cycles to both ends, a tick that may stall and a
  wait add them to ``lo`` and make ``hi`` unbounded
  (:mod:`ptmc.kernel.cycles`);
* in a proc in RAM (:mod:`ptmc.kernel.place`) every instruction fetched from
  RAM, and every jump between the TCM and RAM, adds its least cycles
  (:func:`ptmc.kernel.cycles.ram_cycles`) to ``lo`` and makes ``hi``
  unbounded; so does a wait there from the tick it sees its condition in;
* ``let t = wait ...`` captures the tick the wait sees its condition in:
  ``Δ(t)`` is the cycles from there to the next instruction, both ends;
* where edges meet, ``Δ`` is the union of theirs, and an instant captured
  on one of them only has left its scope;
* a loop whose rounds are known (:func:`counted`) runs exactly that many:
  after it ``Δ`` grows by the cycles of all of them, in its body by those of
  up to one round less.  In the body of any other loop an instant captured
  outside keeps the ``lo`` of the entry and has no ``hi``.  An instant
  captured in the body does not outlive the round.

``static_assert(now - t == k)`` needs ``Δ(t) = [k, k]``, ``>= k`` looks at
``lo`` only and ``<= k`` at ``hi`` only.  When one does not hold, the
diagnostic gives ``Δ(t)`` and the first statement after the capture that
made it vary: a merge of paths of different lengths, a wait, a tick that may
stall, or a loop.

The same walk computes the listing's time record.

* the *gap* of an action (:func:`acts`) is ``Δ`` of an instant every action
  captures again, where the action takes place: the start of its
  instruction, or a cycle from there on for a wait (the cycle it sees its
  condition) and for a tick that may stall (the cycle it completes).
  An action no other action comes before on any path has none;
* the *round* of a forever loop is ``Δ`` of an instant captured at its head,
  where control gets back there.

Composing a loop of known rounds needs, besides ``Δ`` after one round of an
instant captured at its head, the part of that round no action passes
(``@free``): an instant every action captures again (``@action``) keeps
its value from before the loop only along those paths.  The state carries
both as instants of names no program can declare.

The result, :class:`Timing`, gives ``Δ`` of every instant in scope where
each instruction of the proc starts and where each statement is reached.  An
instant is in scope of the statements that follow its capture in its block
and of everything inside them; the jumps an ``if`` or a loop ends with
belong to that statement, so an instant captured inside an arm or a body is
not in scope there.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict
from typing import List
from typing import Mapping
from typing import Optional
from typing import Tuple

from ..diag import Diagnostic
from ..diag import Loc
from ..diag import Note
from ..machine.params import Params
from . import cycles
from . import ir
from . import rules
from .flow import Flow
from .flow import Visible
from .rules import Role


@dataclass(frozen=True)
class Span:
    """Cycles from an instant to ``now``: ``lo`` to ``hi``, ``hi`` None when there is no bound."""

    lo: int
    hi: Optional[int]

    def holds(self, relation: ir.Relation, count: int) -> bool:
        """Whether ``now - t relation count`` holds for every value of the span."""
        if relation is ir.Relation.EQ:
            return self.lo == count and self.hi == count
        if relation is ir.Relation.GE:
            return self.lo >= count
        return self.hi is not None and self.hi <= count

    def record(self) -> str:
        """The span as the listing records it: ``== k``, ``lo..hi`` or ``>= k``."""
        if self.hi is None:
            return f">= {self.lo}"
        return f"== {self.lo}" if self.lo == self.hi else f"{self.lo}..{self.hi}"

    def __str__(self) -> str:
        if self.hi is None:
            return f"{self.lo}.."
        return str(self.lo) if self.lo == self.hi else f"{self.lo}..{self.hi}"


#: Instants in scope at a point, in the order they were captured, with their spans.
Instants = Tuple[Tuple[str, Span], ...]


@dataclass(frozen=True)
class Timing:
    """``Δ`` of the instants in scope where each instruction starts and each statement is reached, and the record."""

    #: ``(path, role)`` of an instruction (see :class:`ptmc.kernel.rules.Role`) -> the instants in
    #: scope where it starts.  The end marker is ``((), Role.END)``.
    starts: Mapping[Tuple[ir.Path, Role], Instants]
    #: Path of a statement -> the instants in scope where control reaches it.
    before: Mapping[ir.Path, Instants]
    #: ``(path, Role.STEP)`` of the instruction of an action -> its gap; an action no other action
    #: comes before has none.
    gaps: Mapping[Tuple[ir.Path, Role], Span]
    #: Path of a forever loop -> the cycles of a round; a loop control never gets back around has none.
    rounds: Mapping[ir.Path, Span]

    def at(self, path: ir.Path, role: Role) -> Dict[str, Span]:
        """The instants in scope where the instruction ``role`` of the statement ``path`` starts."""
        return dict(self.starts[(path, role)])


def acts(stmt: ir.Stmt) -> bool:
    """Whether ``stmt`` is a wait or a tick with an effect outside the registers.

    Those effects drive or sample pins, shift, set events, move a FIFO word
    or access the bus.  A tick that only writes registers, a jump and an
    empty tick are no action.
    """
    if isinstance(stmt, ir.Wait):
        return True
    if not isinstance(stmt, ir.Tick):
        return False
    for effect in stmt.effects:
        if isinstance(effect, (ir.Sample, ir.Emit, ir.PinAct, ir.SetEvents, ir.Load, ir.Store)):
            return True
        if isinstance(effect, ir.RegUpdate) and (isinstance(effect.dst, ir.Fifo) or isinstance(effect.src, ir.Fifo)):
            return True
    return False


def counted(loop: ir.Loop) -> bool:
    """Whether the rounds of ``loop`` are known: those of ``repeat k`` without a ``break`` of its own."""
    return loop.rounds is not None and not rules.breaks(loop.body)


@dataclass(frozen=True)
class _Delta:
    lo: int
    hi: Optional[int]
    #: Where the instant is captured.
    since: Loc
    #: The first statement after the capture that made the span vary, and how.
    why: Optional[Tuple[Loc, str]]

    @property
    def span(self) -> Span:
        return Span(self.lo, self.hi)


_State = Dict[str, _Delta]

#: The instant every action captures again.
_ACTION = "@action"
#: Prefix of the instant captured at the head of a loop and dropped by every action: ``Δ`` of the
#: paths from the head that pass no action.
_FREE = "@free:"
#: Prefix of the instant captured at the head of a loop of known rounds for one round of it.
_CLOCK = "@clock:"
#: Prefix of the instant captured at the head of a forever loop for its round.
_ROUND = "@round:"

_THING = {ir.Sample: "room in the IFIFO", ir.Emit: "a word in the OFIFO", ir.Load: "the bus (P8)",
          ir.Store: "the bus (P8)"}

#: A bound of cycles, ``(lo, hi)``, ``hi`` None when unbounded.
_Bound = Tuple[int, Optional[int]]


def _key(prefix: str, path: ir.Path) -> str:
    return prefix + ".".join(map(str, path))


def _plus(one: Optional[_Bound], other: Optional[_Bound]) -> Optional[_Bound]:
    if one is None or other is None:
        return None
    return one[0] + other[0], None if one[1] is None or other[1] is None else one[1] + other[1]


def _times(bound: _Bound, count: int) -> _Bound:
    """``count`` times ``bound``."""
    return bound[0] * count, None if bound[1] is None else bound[1] * count


def _upto(bound: Optional[_Bound], count: int) -> _Bound:
    """The union of ``n`` times ``bound`` for ``n`` from 0 to ``count``; none at all is 0 only."""
    if bound is None or count == 0:
        return 0, 0
    return 0, None if bound[1] is None else bound[1] * count


def _hull(bounds: List[Optional[_Bound]]) -> Optional[_Bound]:
    present = [bound for bound in bounds if bound is not None]
    if not present:
        return None
    return min(bound[0] for bound in present), (
        None if any(bound[1] is None for bound in present) else max(bound[1] for bound in present))


def _bound(delta: Optional[_Delta]) -> Optional[_Bound]:
    return None if delta is None else (delta.lo, delta.hi)


def _waits_for(effect: ir.Effect) -> str:
    if isinstance(effect, ir.RegUpdate):
        return "room in the IFIFO" if isinstance(effect.dst, ir.Fifo) else "a word in the OFIFO"
    return _THING[type(effect)]


def _cycles(count: int) -> str:
    return f"{count} cycle{'' if count == 1 else 's'}"


def _span(span: Span) -> str:
    if span.hi is None:
        return f"at least {_cycles(span.lo)}"
    if span.lo == span.hi:
        return f"exactly {_cycles(span.lo)}"
    return f"between {span.lo} and {_cycles(span.hi)}"


class _Time(Flow[_State]):
    def __init__(self, proc: ir.Proc, params: Params) -> None:
        super().__init__(proc, params)
        self.channels = {param.name: param for param in proc.params}
        self.starts: Dict[Tuple[ir.Path, Role], Instants] = {}
        self.reached: Dict[ir.Path, Instants] = {}
        self.gaps: Dict[Tuple[ir.Path, Role], Span] = {}
        self.rounds: Dict[ir.Path, Span] = {}
        self.found: List[Diagnostic] = []
        #: The instant :data:`_FREE` of each loop of unknown rounds being walked, innermost last.
        self._free: List[str] = []

    def start(self) -> _State:
        return {}

    def restrict(self, state: _State, visible: Visible) -> _State:
        return {name: delta for name, delta in state.items() if name.startswith("@") or name in visible}

    def merge(self, states: List[_State], at: ir.Stmt) -> _State:
        # an instant of the program is in every edge, restricted to the names in scope where it arrives;
        # the instants of the record are missing on the paths that dropped them or never captured them
        out: _State = {}
        names = list(dict.fromkeys(name for state in states for name in state))
        for name in names:
            deltas = [state[name] for state in states if name in state]
            lo = min(delta.lo for delta in deltas)
            hi = None if any(delta.hi is None for delta in deltas) else max(delta.hi for delta in deltas)
            why = None
            if not name.startswith((_ACTION, _FREE)):
                why = next((delta.why for delta in deltas if delta.why is not None), None)
                spans = list(dict.fromkeys(str(delta.span) for delta in deltas))
                if why is None and len(spans) > 1:
                    what = "`if`" if isinstance(at, ir.If) else "loop"
                    why = (at.loc, f"the paths through this {what} take {' and '.join(spans)} cycles")
            out[name] = _Delta(lo, hi, deltas[0].since, why)
        return out

    def head(self, entry: _State, back: Optional[_State], loop: ir.Loop) -> _State:
        """The head of a loop whose rounds are not known, from its entry and the edges back after a round.

        The round was walked with the instant :data:`_FREE` of the loop captured at its head
        (:attr:`_free`); ``back`` holds it when a round can pass no action.  A loop that never gets back
        to its head runs one round.
        """
        if back is None:
            return dict(entry)
        free = self._free[-1] in back
        reason = (loop.loc, "this loop can run any number of rounds")
        out: _State = {}
        for name, delta in entry.items():
            if name == _ACTION:
                continue
            if name.startswith(_FREE) and not free:
                out[name] = delta
            else:
                out[name] = delta if delta.hi is None else _Delta(delta.lo, None, delta.since, delta.why or reason)
        # an action in the round captures it again; with a round that passes none, any number of them
        joined = _hull([_bound(entry.get(_ACTION)), _bound(back.get(_ACTION))])
        if joined is not None:
            out[_ACTION] = _Delta(joined[0], None if free else joined[1], loop.loc, None)
        return out

    def spend(self, state: _State, count: int) -> _State:
        return {name: _Delta(delta.lo + count, None if delta.hi is None else delta.hi + count, delta.since,
                             delta.why) for name, delta in state.items()}

    def unbounded(self, state: _State, least: int, why: Tuple[Loc, str]) -> _State:
        return {name: _Delta(delta.lo + least, None, delta.since, delta.why or why) for name, delta in state.items()}

    def stall(self, state: _State, count: int, why: Tuple[Loc, str]) -> _State:
        return self.unbounded(state, count, why)

    def simple(self, state: _State, path: ir.Path, stmt: ir.Stmt) -> _State:
        if isinstance(stmt, ir.Tick):
            spent = cycles.tick_cycles(stmt, self.channels, self.params)
            ram = self.place.in_ram(path, Role.STEP)
            least = cycles.ram_cycles(spent.least, self.params, self.proc.psc) if ram else spent.least
            if acts(stmt):
                state = self.act(state, path, stmt, spent.timed)
            if not spent.timed:
                state = self.unbounded(state, least, (
                    spent.stall.loc, f"this tick can wait for {_waits_for(spent.stall)} for any number of cycles"))
                if ram:
                    # The fetch may finish during the stall, before the action takes effect.
                    state[_ACTION] = _Delta(spent.least, None, stmt.loc, None)
                return state
            if ram:
                return self.unbounded(state, least, (stmt.loc, "this tick is fetched from RAM, which can take longer"))
            return self.spend(state, least)
        if isinstance(stmt, ir.Wait):
            count = cycles.wait_cycles(stmt, self.params)
            # in RAM the next instruction is fetched after the wait sees its condition, which can take longer
            after = None if self.place.in_ram(path, Role.STEP) else count
            state = self.act(state, path, stmt, False)
            state = self.unbounded(state, count, (stmt.loc, "this wait can last any number of cycles"))
            state[_ACTION] = _Delta(count, after, stmt.loc, None)
            if stmt.bind is not None:
                state[stmt.bind] = _Delta(count, after, stmt.loc, None)
            return state
        if isinstance(stmt, ir.LetNow):
            return {**state, stmt.name: _Delta(0, 0, stmt.loc, None)}
        if isinstance(stmt, ir.StaticAssert) and self.final:
            self.assertion(stmt, state[stmt.since])
        return state

    def act(self, state: _State, path: ir.Path, stmt: ir.Stmt, timed: bool) -> _State:
        """Record the gap of an action and capture :data:`_ACTION` at its start; the caller adds its cycles.

        A wait or a tick that may stall has no upper bound on its incoming gap.
        The caller accounts for the cycles remaining when the action takes effect.
        """
        last = state.get(_ACTION)
        if last is not None and self.final:
            self.gaps[(path, Role.STEP)] = Span(last.lo, last.hi if timed else None)
        out = {name: delta for name, delta in state.items() if not name.startswith(_FREE)}
        out[_ACTION] = _Delta(0, 0, stmt.loc, None)
        return out

    def assertion(self, stmt: ir.StaticAssert, delta: _Delta) -> None:
        span = delta.span
        if span.holds(stmt.relation, stmt.cycles):
            return
        wanted = {ir.Relation.EQ: "exactly", ir.Relation.GE: "at least", ir.Relation.LE: "at most"}[stmt.relation]
        notes = []
        # what made the span vary explains an exact or an upper bound, not a lower one
        if delta.why is not None and stmt.relation is not ir.Relation.GE:
            notes.append(Note(delta.why[1], delta.why[0]))
        notes.append(Note(f"`{stmt.since}` is captured here", delta.since))
        hint = None
        if stmt.relation is ir.Relation.EQ and span.hi != span.lo:
            hint = (f"capture `{stmt.since}` after the statement that makes the time vary, or assert a bound "
                    "with `>=` or `<=`")
        self.found.append(Diagnostic(
            "E0601", f"time assertion does not hold: now - `{stmt.since}` is {_span(span)} here, the assertion "
            f"needs {wanted} {_cycles(stmt.cycles)}", stmt.loc, tuple(notes), hint))

    def at(self, state: _State, path: ir.Path, role: Role) -> None:
        if self.final:
            self.starts[(path, role)] = tuple((name, delta.span) for name, delta in state.items()
                                              if not name.startswith("@"))

    def before(self, state: _State, path: ir.Path) -> None:
        if self.final:
            self.reached[path] = tuple((name, delta.span) for name, delta in state.items()
                                       if not name.startswith("@"))

    # ---- loops ----------------------------------------------------------------------

    def loop(self, stmt: ir.Loop, path: ir.Path, state: _State, visible: Visible) -> Optional[_State]:
        costs = cycles.loop_cycles(stmt, self.params, path == self.shape.wrapped)
        if counted(stmt):
            return self.known(stmt, path, state, visible, costs)
        free = _key(_FREE, path)
        forever = stmt.cond is None
        final, self.final = self.final, False
        self._free.append(free)
        head = {**state, free: _Delta(0, 0, stmt.loc, None)}
        while True:
            back, _exits = self.round(stmt, path, head, visible, costs)
            again = {**self.head(state, back, stmt), free: _Delta(0, 0, stmt.loc, None)}
            if self.same(again, head):
                break
            head = again
        self.final = final
        self._free.pop()
        mark = _key(_ROUND, path)
        if final and forever:
            head = {**head, mark: _Delta(0, 0, stmt.loc, None)}
        back, exits = self.round(stmt, path, head, visible, costs)
        if final and forever and back is not None:
            self.rounds[path] = back[mark].span
        exits = [{name: delta for name, delta in each.items() if name not in (free, mark)} for each in exits]
        return self.merge(exits, stmt) if exits else None

    def known(self, stmt: ir.Loop, path: ir.Path, state: _State, visible: Visible,
              costs: cycles.LoopCycles) -> Optional[_State]:
        """A loop of known rounds: one round from its head, then the rounds composed.

        The round is walked with nothing captured but the two instants of the loop, so what it gives
        relates the head to the edge back and to the exit whatever came before.
        """
        clock, free = _key(_CLOCK, path), _key(_FREE, path)
        final, self.final = self.final, False
        seed = {clock: _Delta(0, 0, stmt.loc, None), free: _Delta(0, 0, stmt.loc, None)}
        back, exits = self.round(stmt, path, seed, visible, costs)
        self.final = final
        leave = self.merge(exits, stmt) if exits else None
        if final:
            self.round(stmt, path, self.rounds_up(state, back, stmt, clock, free), visible, costs)
        if leave is None:
            return None
        return self.after(state, back, leave, stmt, clock, free)

    def rounds_up(self, entry: _State, back: Optional[_State], loop: ir.Loop, clock: str, free: str) -> _State:
        """The head of a loop of ``loop.rounds`` rounds: the union of its state at the start of each."""
        count = loop.rounds
        back = back or {}
        step, quiet, again = _bound(back.get(clock)), _bound(back.get(free)), _bound(back.get(_ACTION))
        out: _State = {}
        for name, delta in entry.items():
            if name == _ACTION:
                continue
            grows = _upto(quiet if name.startswith(_FREE) else step, count - 1)
            bound = _plus((delta.lo, delta.hi), grows)
            why = delta.why
            if why is None and bound[0] != bound[1] and not name.startswith(_FREE):
                why = (back[clock].why if clock in back else None) or (loop.loc, f"this loop runs {count} rounds")
            out[name] = _Delta(bound[0], bound[1], delta.since, why)
        parts = [_plus(_bound(entry.get(_ACTION)), _upto(quiet, count - 1))]
        if count >= 2:
            parts.append(_plus(again, _upto(quiet, count - 2)))
        joined = _hull(parts)
        if joined is not None:
            out[_ACTION] = _Delta(joined[0], joined[1], loop.loc, None)
        return out

    def after(self, entry: _State, back: Optional[_State], leave: _State, loop: ir.Loop, clock: str,
              free: str) -> _State:
        """The state after all ``loop.rounds`` rounds of a loop: every round but the last goes back."""
        count = loop.rounds
        back = back or {}
        quiet, again = _bound(back.get(free)), _bound(back.get(_ACTION))
        out: _State = {}
        for name, delta in entry.items():
            if name == _ACTION:
                continue
            kind = free if name.startswith(_FREE) else clock
            step = _bound(back.get(kind))
            rounds = (0, 0) if count == 1 else None if step is None else _times(step, count - 1)
            bound = _plus(_plus((delta.lo, delta.hi), rounds), _bound(leave.get(kind)))
            if bound is None:
                continue
            why = delta.why
            if why is None and kind == clock:
                why = leave[clock].why or (back[clock].why if clock in back else None)
            out[name] = _Delta(bound[0], bound[1], delta.since, why)
        last = _bound(entry.get(_ACTION))
        if count >= 2:
            last = _hull([_plus(last, None if quiet is None else _times(quiet, count - 1)),
                          _plus(again, _upto(quiet, count - 2))])
        joined = _hull([_plus(last, _bound(leave.get(free))), _bound(leave.get(_ACTION))])
        if joined is not None:
            out[_ACTION] = _Delta(joined[0], joined[1], loop.loc, None)
        return out


def analyse(proc: ir.Proc, params: Params = Params()) -> Tuple[Timing, List[Diagnostic]]:
    """The timing of ``proc``, its record and the time assertions that do not hold.

    The proc has to pass the checks before the type rules
    (:func:`ptmc.kernel.rules.check`, :func:`ptmc.kernel.atom.check`).
    """
    time = _Time(proc, params)
    time.run()
    return Timing(time.starts, time.reached, time.gaps, time.rounds), time.found
