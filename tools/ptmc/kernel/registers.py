# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Who holds each register, and whether a register is written before it is read.

A construct must hold a register to read or write it.

* A ``ShiftIn`` parameter holds Y and a ``ShiftOut`` parameter holds X for
  the whole proc; nothing can drop them.  A ``reg`` binding cannot sit in
  them, so ``sample``, ``clear()`` and ``emit``, which use the register of
  their channel, always hold it.
* A ``pub reg`` holds its register for the whole proc, from its start: the
  CPU can read it at any time.  It cannot be dropped.
* Any other ``reg`` holds its register from its declaration until the end
  of the block that declares it, or until ``drop``.  At a merge a binding
  holds only when it holds on every edge that arrives (:mod:`ptmc.kernel.flow`):
  a binding that one edge dropped can no longer be used, and its register
  is free.

X overlaps XH and XL, Y overlaps YH and YL: a binding cannot sit in a
register that overlaps one held by another binding or by a channel.

The entry of a proc in RAM writes :attr:`~ptmc.kernel.ir.Proc.entry` (X or
Y) where the proc starts and wherever its outermost loop goes round, and the
way back to RAM after a fragment writes it again (:mod:`ptmc.kernel.place`).
No channel and no exported binding can sit in it, and no binding can hold a
value in it across those points: one that is held there and written on every
path, so that its value can be read after them.

A binding that is not exported has to be written on every path before it is
read; the merges are the same.  A write of one half of a 32 bit binding
(:class:`~ptmc.kernel.ir.Half`) writes that half: a read of the half needs it
or the whole binding written, and the binding counts as written once both
halves are.  Its value at the entry of the proc is
whatever the program before left in the register.  A ``pub reg`` is exempt,
its entry value is an input of the program, and so is the register of a
shift channel, whose entry state is part of the entry state of the program.

:func:`clobbers` checks the registers bindings share without the scopes:
from the reads and writes alone, no write may land on a value another
binding still reads.  :func:`ptmc.frontend.allocate` gives it the unit with
every variable a binding of its own, where the scopes are its own guess.
"""

from __future__ import annotations

import dataclasses
from dataclasses import dataclass
from typing import Dict
from typing import FrozenSet
from typing import List
from typing import Optional
from typing import Sequence
from typing import Tuple
from typing import Union

from ..diag import Diagnostic
from ..diag import Loc
from ..diag import Note
from ..machine.isa import Op
from ..machine.isa import Reg
from ..machine.params import Params
from . import ir
from .flow import Flow
from .flow import Visible
from .rules import Role

_WHOLE = {Reg.X: Reg.X, Reg.XH: Reg.X, Reg.XL: Reg.X, Reg.Y: Reg.Y, Reg.YH: Reg.Y, Reg.YL: Reg.Y,
          Reg.A: Reg.A, Reg.B: Reg.B}


def overlap(one: Reg, other: Reg) -> bool:
    """Whether two places of a binding share bits: a register and its halves do, the two halves do not."""
    return _WHOLE[one] is _WHOLE[other] and (one is other or one is _WHOLE[one] or other is _WHOLE[other])


@dataclass(frozen=True)
class _State:
    #: Bindings in scope, not exported, that hold their register on every path here.
    live: FrozenSet[str]
    #: Bindings in scope, not exported, written on every path here, and :func:`_half` of each half written.
    written: FrozenSet[str]
    #: Bindings in scope that a path here has dropped, with the path and the position of the drop.
    ended: Tuple[Tuple[str, ir.Path, Loc], ...]

    def end_of(self, name: str) -> Optional[Tuple[ir.Path, Loc]]:
        return next(((path, loc) for each, path, loc in self.ended if each == name), None)


class _Registers(Flow[_State]):
    def __init__(self, proc: ir.Proc, params: Params) -> None:
        super().__init__(proc, params)
        self.decls: Dict[str, ir.RegDecl] = {
            stmt.name: stmt for _path, stmt in ir.walk(proc.body) if isinstance(stmt, ir.RegDecl)}
        #: Registers no binding can take: those of the shift channels and of the exported bindings.
        self.held: List[Tuple[Reg, str]] = []
        for param in proc.params:
            if isinstance(param, ir.ShiftIn):
                self.held.append((Reg.Y, f"the shift channel `{param.name}`"))
            elif isinstance(param, ir.ShiftOut):
                self.held.append((Reg.X, f"the shift channel `{param.name}`"))
        self.found: List[Diagnostic] = []
        self.pubs()

    def report(self, code: str, message: str, loc: Loc, notes: Sequence[Note] = (),
               hint: Optional[str] = None) -> None:
        if self.final:
            self.found.append(Diagnostic(code, message, loc, tuple(notes), hint))

    def taken(self, decl: ir.RegDecl, holders: Sequence[Tuple[Reg, str]]) -> None:
        for place, holder in holders:
            if overlap(place, decl.place):
                what = decl.place.name if place is decl.place else f"{decl.place.name}, which overlaps {place.name}"
                self.report("E0605", f"`{decl.name}` cannot sit in {what}: {holder} holds {place.name}", decl.loc,
                            hint="give the binding a register nobody holds here, or drop the binding that holds it")
                return

    def pubs(self) -> None:
        """Check the exported bindings, which hold their registers from the start of the proc."""
        for decl in self.decls.values():
            if decl.pub:
                self.taken(decl, self.held)
                self.held.append((decl.place, f"`pub reg {decl.name}`"))
        entry = self.proc.entry
        if entry is None:
            return
        for place, holder in self.held:
            if overlap(place, entry):
                self.report("E0605", f"the entry to RAM writes {entry.name}, which {holder} holds", self.proc.loc,
                            hint="enter RAM through the other of X and Y")
                return

    def at(self, state: _State, path: ir.Path, role: Role) -> None:
        entry = self.proc.entry
        if entry is None or role not in (Role.ENTRY, Role.RETURN):
            return
        for name in sorted(state.live):
            decl = self.decls[name]
            written = name in state.written or any(_half(ir.Half(name, high)) in state.written
                                                   for high in (True, False))
            if written and overlap(decl.place, entry):
                where = "the way back to RAM after the statements at" if role is Role.RETURN else "the entry to RAM at"
                loc = ir.stmt_at(self.proc.body, path).loc if path else self.proc.loc
                self.report("E0605", f"`{name}` holds a value in {decl.place.name} across {where} {loc}, which writes "
                            f"{entry.name}", decl.loc, [Note("the instruction that writes it is here", loc)],
                            hint="give the binding a register the entry does not use")
                return

    # ---- the state ----------------------------------------------------------------

    def start(self) -> _State:
        return _State(frozenset(), frozenset(), ())

    def restrict(self, state: _State, visible: Visible) -> _State:
        keep = set(visible)
        halves = {_half(ir.Half(name, high)) for name in keep for high in (True, False)}
        return _State(state.live & keep, state.written & (keep | halves),
                      tuple(each for each in state.ended if each[0] in keep))

    def merge(self, states: List[_State], at: ir.Stmt) -> _State:
        live = frozenset.intersection(*(state.live for state in states))
        written = frozenset.intersection(*(state.written for state in states))
        ended: List[Tuple[str, ir.Path, Loc]] = []
        for state in states:
            ended += [each for each in state.ended if each[0] not in {name for name, _p, _l in ended}]
        return _State(live, written, tuple(ended))

    def head(self, entry: _State, back: Optional[_State], loop: ir.Loop) -> _State:
        return entry if back is None else self.merge([entry, back], loop)

    def same(self, one: _State, other: _State) -> bool:
        # where a binding ended is for the diagnostic and need not settle; which bindings did is enough
        return (one.live, one.written, {each[0] for each in one.ended}) == \
            (other.live, other.written, {each[0] for each in other.ended})

    # ---- statements -----------------------------------------------------------

    def use(self, state: _State, name: str, path: ir.Path, loc: Loc, read: bool) -> _State:
        """Check one use of the binding ``name``: it holds its register and, for a read, it was written.

        After a use is reported the binding counts as held and written on
        that path, so that one fault gives one diagnostic and not one per
        use that follows.
        """
        decl = self.decls[name]
        if decl.pub:
            return state
        if name not in state.live:
            notes = [Note("declared here", decl.loc)]
            ended = state.end_of(name)
            if ended is not None:
                # only an edge back to the head of a loop carries a drop to a statement before it
                when = "the round before" if ended[0] > path else "a path that reaches this point"
                notes.insert(0, Note(f"{when} ends `{name}` here", ended[1]))
            self.report("E0604", f"`{name}` may have ended here", loc, notes,
                        "a binding ends at `drop` and at the end of its block, on every path that reaches a use")
            return _State(state.live | {name}, state.written | {name},
                          tuple(each for each in state.ended if each[0] != name))
        if read and name not in state.written:
            self.report("E0607", f"`{name}` may be read here before it is written", loc,
                        [Note("declared here", decl.loc)],
                        "write it on every path before this point, or declare it `pub let` when the CPU gives "
                        "its value")
            return _State(state.live, state.written | {name}, state.ended)
        return state

    def uses(self, state: _State, path: ir.Path, loc: Loc,
             reads: Sequence[_Operand], writes: Sequence[_Operand]) -> _State:
        """``state`` after an instruction that reads ``reads`` and then writes ``writes``, in one cycle."""
        # a read of a half is a read of the binding once that half is written
        read = [operand.name for operand in reads
                if not (isinstance(operand, ir.Half) and _half(operand) in state.written)]
        for name in dict.fromkeys([operand.name for operand in reads] + [operand.name for operand in writes]):
            state = self.use(state, name, path, loc, read=name in read)
        written = set(state.written)
        for operand in writes:
            if isinstance(operand, ir.Half):
                written.add(_half(operand))
                if _half(ir.Half(operand.name, not operand.high)) in written:
                    written.add(operand.name)
            else:
                written.add(operand.name)
        return _State(state.live, frozenset(written), state.ended)

    def simple(self, state: _State, path: ir.Path, stmt: ir.Stmt) -> _State:
        if isinstance(stmt, ir.Tick):
            for effect in stmt.effects:
                reads, writes = _operands(effect)
                state = self.uses(state, path, effect.loc, reads, writes)
            return state
        if isinstance(stmt, ir.RegDecl):
            if stmt.pub:
                return state
            self.taken(stmt, self.held + [(self.decls[name].place, f"`{name}`") for name in sorted(state.live)])
            # a name is declared once per proc and leaves the state with its block, so it is new here
            return _State(state.live | {stmt.name}, state.written, state.ended)
        if isinstance(stmt, ir.Drop):
            decl = self.decls[stmt.name]
            if decl.pub:
                self.report("E0606", f"`{stmt.name}` is a `pub reg`, which holds its register for the whole proc "
                            "and cannot be dropped", stmt.loc, [Note("declared here", decl.loc)])
                return state
            state = self.use(state, stmt.name, path, stmt.loc, read=False)
            ended = tuple(each for each in state.ended if each[0] != stmt.name) + ((stmt.name, path, stmt.loc),)
            return _State(state.live - {stmt.name}, state.written, ended)
        return state

    def test(self, state: _State, cond: ir.Test, path: ir.Path) -> _State:
        if not isinstance(cond, ir.Compare):
            return state
        # EQDEC / NEQDEC also write their left operand, after reading it, which already needs it written
        reads = [cond.lhs] + ([cond.rhs] if isinstance(cond.rhs, ir.Named) else [])
        return self.uses(state, path, cond.loc, reads, [])


_Operand = Union[ir.Named, ir.Half]


def _half(operand: ir.Half) -> str:
    """The entry of :attr:`_State.written` for a half; no binding name holds a space."""
    return f"{operand.name} {'high' if operand.high else 'low'}"


def _operands(effect: ir.Effect) -> Tuple[List[_Operand], List[_Operand]]:
    """The bindings and halves an effect reads and the ones it writes.

    ACCUM adds its source to its destination, so it reads the destination too.
    """
    reads: List[_Operand] = []
    writes: List[_Operand] = []
    if isinstance(effect, ir.RegUpdate):
        reads = [effect.src] if isinstance(effect.src, (ir.Named, ir.Half)) else []
        writes = [effect.dst] if isinstance(effect.dst, (ir.Named, ir.Half)) else []
        if effect.op is Op.ACCUM:
            reads += writes
    elif isinstance(effect, ir.Load):
        reads = [effect.base] if effect.base is not None else []
        writes = [effect.dst]
    elif isinstance(effect, ir.Store):
        reads = [effect.src] + ([effect.base] if effect.base is not None else [])
    return reads, writes


def analyse(proc: ir.Proc, params: Params = Params()) -> List[Diagnostic]:
    """Every use of a register in ``proc`` that breaks ownership or writes before reads."""
    registers = _Registers(proc, params)
    registers.run()
    return registers.found


# ---- values still to be read ----------------------------------------------------

#: A binding, or one half of a 32 bit binding: ``(name, True)`` bits 31..16, ``(name, False)`` bits 15..0,
#: ``(name, None)`` a binding of 16 bits.
_Part = Tuple[str, Optional[bool]]
_HALVES = {Reg.X: (Reg.XH, Reg.XL), Reg.Y: (Reg.YH, Reg.YL)}


class _Clobbers:
    """Where a write lands on a register whose value another binding still reads (:func:`clobbers`).

    A part of a binding is *live* at a point when some path from there reads it before writing it all.
    Liveness is computed backwards over the statements from their reads and writes alone, without the
    declarations and drops: those say where the allocation thought a value ends, which is what this
    checks.  An exported binding is live everywhere, the CPU reads it at any time.
    """

    def __init__(self, proc: ir.Proc) -> None:
        decls = [stmt for _path, stmt in ir.walk(proc.body) if isinstance(stmt, ir.RegDecl)]
        self.places = {decl.name: decl.place for decl in decls}
        self.pub = frozenset(part for decl in decls if decl.pub for part in self.whole(decl.name))
        self.found: List[str] = []

    def whole(self, name: str) -> FrozenSet[_Part]:
        if self.places[name] in _HALVES:
            return frozenset(((name, True), (name, False)))
        return frozenset(((name, None),))

    def reg(self, part: _Part) -> Reg:
        name, high = part
        return self.places[name] if high is None else _HALVES[self.places[name]][0 if high else 1]

    def parts(self, operand: object) -> FrozenSet[_Part]:
        if isinstance(operand, ir.Named) and operand.name in self.places:
            return self.whole(operand.name)
        if isinstance(operand, ir.Half) and operand.name in self.places:
            return frozenset(((operand.name, operand.high),))
        return frozenset()

    def written(self, parts: FrozenSet[_Part], live: FrozenSet[_Part], loc: Loc) -> None:
        """``parts`` are written by an instruction after which ``live`` is still to be read."""
        for name in sorted({part[0] for part in parts}):
            mine = {part for part in parts if part[0] == name}
            # the register as the binding names it when the write covers all of it, else the half
            where = self.places[name] if mine == self.whole(name) else self.reg(next(iter(mine)))
            held = sorted({other[0] for other in live | self.pub
                           if other[0] != name and any(overlap(self.reg(part), self.reg(other)) for part in mine)})
            for other in held:
                text = (f"`{name}` is written in {where.name} at {loc} while `{other}`, in "
                        f"{self.places[other].name}, is still to be read")
                if text not in self.found:
                    self.found.append(text)

    def tick(self, tick: ir.Tick, after: FrozenSet[_Part]) -> FrozenSet[_Part]:
        # one instruction: every read happens before every write
        reads: FrozenSet[_Part] = frozenset()
        writes: FrozenSet[_Part] = frozenset()
        for effect in tick.effects:
            read, write = _operands(effect)
            reads = reads.union(*(self.parts(each) for each in read))
            writes = writes.union(*(self.parts(each) for each in write))
        self.written(writes, after, tick.loc)
        return (after - writes) | reads

    def test(self, cond: Optional[ir.Test], after: FrozenSet[_Part]) -> FrozenSet[_Part]:
        if not isinstance(cond, ir.Compare):
            return after
        reads = self.parts(cond.lhs) | self.parts(cond.rhs)
        if cond.cond.name.endswith("DEC"):
            self.written(self.parts(cond.lhs), after, cond.loc)
        return after | reads

    def block(self, stmts: ir.Block, after: FrozenSet[_Part],
              exits: Tuple[FrozenSet[_Part], FrozenSet[_Part]]) -> FrozenSet[_Part]:
        live = after
        for stmt in reversed(stmts):
            live = self.stmt(stmt, live, exits)
        return live

    def stmt(self, stmt: ir.Stmt, after: FrozenSet[_Part],
             exits: Tuple[FrozenSet[_Part], FrozenSet[_Part]]) -> FrozenSet[_Part]:
        if isinstance(stmt, ir.Tick):
            return self.tick(stmt, after)
        if isinstance(stmt, ir.If):
            arms = self.block(stmt.then, after, exits) | self.block(stmt.orelse, after, exits)
            return self.test(stmt.cond, arms)
        if isinstance(stmt, ir.Loop):
            # the head of the loop, from nothing up to where it no longer grows
            head: FrozenSet[_Part] = frozenset()
            while True:
                again = head if stmt.cond is None else self.test(stmt.cond, head | after)
                found = head | self.block(stmt.body, again, (after, again))
                if found == head:
                    return head
                head = found
        if isinstance(stmt, ir.Break):
            return exits[0]
        if isinstance(stmt, ir.Continue):
            return exits[1]
        return after


def clobbers(proc: ir.Proc) -> List[str]:
    """Every write in ``proc`` to a register that shares bits with one whose binding still reads its value.

    Two bindings may share a register only where their values do not meet: the first is read for the last
    time before the instruction that writes the second, or by that instruction itself, which reads before
    it writes.  This is decided from the reads and the writes of the statements, not from the declarations
    and drops of the unit.  The registers of the shift channels and the entry to RAM are
    :func:`analyse`'s.

    :return: one line for each write, empty when there is none
    """
    found = _Clobbers(proc)
    none: FrozenSet[_Part] = frozenset()
    found.block(proc.body, none, (none, none))
    return found.found


def steps(proc: ir.Proc, places: bool) -> Tuple[object, ...]:
    """The statements of ``proc`` without its declarations and drops, each operand by its binding.

    With ``places``, an operand is the register its binding is declared in rather than its name: two procs
    with the same steps run the same instructions on the same registers.
    """
    regs = {stmt.name: stmt.place for _path, stmt in ir.walk(proc.body) if isinstance(stmt, ir.RegDecl)}

    def form(node: object) -> object:
        if isinstance(node, ir.Named):
            return ("reg", regs.get(node.name)) if places else node
        if isinstance(node, ir.Half):
            return ("half", regs.get(node.name), node.high) if places else node
        if isinstance(node, tuple):
            return tuple(form(each) for each in node if not isinstance(each, (ir.RegDecl, ir.Drop)))
        if dataclasses.is_dataclass(node) and not isinstance(node, type):
            return (type(node),) + tuple(form(getattr(node, each.name)) for each in dataclasses.fields(node)
                                         if each.compare)
        return node

    return form(proc.body)
