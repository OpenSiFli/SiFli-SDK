# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Registers of the variables: the step between the expansion and the kernel.

:mod:`ptmc.frontend.expand` declares every variable where its ``let``
stands and leaves the register of a variable without ``in`` open.  This
module picks those registers and writes the unit the kernel takes: every
``reg`` binding in a register, declared just before its value is first in
use and dropped just after it is last in use.  It adds no instruction and
changes none: a ``reg`` and a ``drop`` take no word.

**How long a variable holds its register.**  A variable is *in use* from
the first statement that reads or writes it to the last one, both included,
taken in the innermost block that holds all of them.  So a value read again
in the next round of a loop holds its register through the whole loop: the
loop is one statement of that block.  When that last statement is an
``if``, the hold ends inside each arm, after the last statement of the arm
that uses the variable, or where the arm starts when it does not use it.  A
variable that is never read or written takes no register.  A ``pub let``
holds its register for the whole proc, and so does a shift channel: X for an
output channel, Y for an input channel.  Two variables whose holds overlap
are in two registers that share no bit.  The one exception is the
instruction where a variable is last read and another of the same width is
first written, and not read, in the same block.  An instruction reads before
it writes, so the second may take the register of the first, and the kernel
sees the two as one binding.

**Which register.**  A ``u32`` lives in Y or X, a ``u16`` in A or B, tried
in that order; a half register only when written with ``in``.  A variable
written ``in`` a register is in it.  The exported variables are placed
first, in the order they are declared, against the channels and each other
only: adding or removing a variable that is not exported, or an exported
one declared after it, never moves one of them, and a variable written
``in`` the register of one is refused.  The rest are placed by an exact
search: a program is refused with E0820 only when no choice of registers
for them holds all of its variables.

**The entry of a proc in RAM.**  The entry and the way back to RAM after
each fragment (:mod:`ptmc.kernel.place`) write X or Y, the entry register of
the proc.  It is neither the register of a shift channel nor that of an
exported variable, nor that of a variable held across one of those words:
at the outermost loop when it wraps, which passes the entry every round, or
where a fragment goes back to RAM.  It is X when X is free with the
registers picked as above, else Y; when neither is, the variables are
placed again together with it by the same exact search, and the proc is
refused with E0822 only when no choice holds them all.

**What checks the result.**  None of the reasoning above is trusted.  The
unit is checked by :mod:`ptmc.kernel.validate`, :mod:`ptmc.kernel.rules` and
the ownership check of :mod:`ptmc.kernel.registers`, and every binding is in
a register as wide as its type.  The unit with every variable a binding of
its own has to hold the statements of the expansion and run the
instructions of the unit, and :func:`ptmc.kernel.registers.clobbers` checks
it from its reads and writes alone, none of the holds above: no variable is
written in a register while another one there is still to be read.  So the
first of two variables that became one binding is read no later than the
instruction that writes the second.  A refusal there is a defect of this
module, raised as :class:`~ptmc.diag.InternalError`, never a diagnostic of
the program.

**What is the program's.**  Whether a name is declared twice, a statement
can never execute or a variable is read before it is written, like the other
rules of the kernel, is a question about the program, and the placement
assumes the answer.  So the unit is first checked as the expansion wrote it,
every variable a binding of its own: a unit the kernel refuses there is not
placed, and its diagnostics are raised as they are, before any register is
picked.  Two variables of one name would otherwise be placed as one
binding, and a value read before it is written could be handed the register
of another.
"""

from __future__ import annotations

import dataclasses
from dataclasses import dataclass
from typing import Dict
from typing import FrozenSet
from typing import List
from typing import Optional
from typing import Sequence
from typing import Set
from typing import Tuple

from ..diag import Diagnostic
from ..diag import InternalError
from ..diag import Loc
from ..diag import Note
from ..diag import PtmcError
from ..kernel import ir
from ..kernel import place as placing
from ..kernel import registers
from ..kernel import rules
from ..kernel import validate
from ..machine.isa import Op
from ..machine.isa import Reg
from ..machine.params import Params

#: Bits of each register a variable can sit in.
WIDTH: Dict[Reg, int] = {Reg.X: 32, Reg.Y: 32, Reg.XH: 16, Reg.XL: 16, Reg.YH: 16, Reg.YL: 16, Reg.A: 16,
                         Reg.B: 16}
#: Registers a variable of each width without ``in`` can take, in the order they are tried.
CANDIDATES: Dict[int, Tuple[Reg, ...]] = {32: (Reg.Y, Reg.X), 16: (Reg.A, Reg.B)}
_TYPE = {32: "u32", 16: "u16"}
_HINT = "a value holds its register from its first write to its last read; end the use of one before this one starts"
#: Name of the entry register among the variables, which no name of the source can be.
ENTRY = "@entry"
#: The entry registers, in the order they are tried.
_ENTRY_PLACES = (Reg.X, Reg.Y)


def placeholder(bits: int) -> Reg:
    """The register the expansion declares a variable without ``in`` in, until :func:`allocate` replaces it."""
    return CANDIDATES[bits][0]


@dataclass(frozen=True)
class Borrow:
    """Why a statement borrows a register, as E0820 says it when none is free."""

    #: What the register holds: ``the value this store passes through``.
    holds: str
    #: The fact of the machine that makes the statement borrow it.
    why: str


@dataclass(frozen=True)
class Variable:
    """A variable of the expanded proc, as the expansion found it."""

    #: Name of its binding in the IR.
    name: str
    #: 32 or 16.
    bits: int
    #: The register written with ``in``; None when the allocation picks it.
    place: Optional[Reg]
    pub: bool
    #: The ``let`` statement, or the statement that borrows the variable.
    loc: Loc
    #: The name in the ``let``, where a diagnostic about the variable points.
    name_loc: Loc
    #: Set for a register a statement borrows (:mod:`ptmc.frontend.expand`, "Borrowing").
    borrowed: Optional[Borrow] = None
    #: Most instructions one source statement takes to write it; 0 when no statement writes it.
    updates: int = 0


@dataclass(frozen=True)
class Placed:
    """A variable and its register; ``place`` is None for a variable that is never used."""

    variable: Variable
    place: Optional[Reg]


@dataclass(frozen=True)
class Allocation:
    """The unit with every binding in a register, and the register of every variable."""

    unit: ir.Unit
    #: In the order the variables are declared.
    placed: Tuple[Placed, ...]


def overlap(one: Reg, other: Reg) -> bool:
    """Whether two registers share bits."""
    return registers.overlap(one, other)


# ---- uses ---------------------------------------------------------------------

#: A point between statements: the block, by the path of the statement that holds it and the number of the
#: block (``()`` for the body of the proc), and the index of the statement it comes before.
Point = Tuple[ir.Path, int]


@dataclass(frozen=True)
class _Use:
    """A statement that reads or writes a variable: a tick, or the condition of an ``if`` or a loop."""

    path: ir.Path
    reads: bool
    writes: bool
    loc: Loc


def _operands(effect: ir.Effect) -> Tuple[List[str], List[str]]:
    """Names an effect reads and names it writes."""
    if isinstance(effect, ir.RegUpdate):
        bindings = (ir.Named, ir.Half)
        written = [effect.dst.name] if isinstance(effect.dst, bindings) else []
        # ACCUM adds its source to its destination; a half write keeps the other half
        keeps = effect.op is Op.ACCUM or isinstance(effect.dst, ir.Half)
        return ([effect.src.name] if isinstance(effect.src, bindings) else []) + (written if keeps else []), written
    if isinstance(effect, ir.Load):
        return ([effect.base.name] if effect.base is not None else []), [effect.dst.name]
    if isinstance(effect, ir.Store):
        return [effect.src.name] + ([effect.base.name] if effect.base is not None else []), []
    return [], []


def _uses(body: ir.Block) -> Dict[str, List[_Use]]:
    """Every use of every name, in the order :func:`ptmc.kernel.ir.walk` reaches the statements."""
    found: Dict[str, List[_Use]] = {}

    def add(name: str, path: ir.Path, reads: bool, writes: bool, loc: Loc) -> None:
        found.setdefault(name, []).append(_Use(path, reads, writes, loc))

    for path, stmt in ir.walk(body):
        if isinstance(stmt, ir.Tick):
            read: List[str] = []
            written: List[str] = []
            for effect in stmt.effects:
                reads, writes = _operands(effect)
                read += reads
                written += writes
            for name in dict.fromkeys(read + written):
                add(name, path, name in read, name in written, stmt.loc)
        elif isinstance(stmt, (ir.If, ir.Loop)) and isinstance(stmt.cond, ir.Compare):
            cond = stmt.cond
            decrements = cond.cond.name.endswith("DEC")
            add(cond.lhs.name, path, True, decrements, cond.loc)
            if isinstance(cond.rhs, ir.Named) and cond.rhs.name != cond.lhs.name:
                add(cond.rhs.name, path, True, False, cond.loc)
    return found


def _block(body: ir.Block, path: ir.Path) -> ir.Block:
    if not path:
        return body
    return ir.blocks(ir.stmt_at(body, path[:-1]))[path[-1]]


# ---- where each binding starts and ends ---------------------------------------


@dataclass(frozen=True)
class _Span:
    """Where a variable in use is declared and dropped (see the module documentation)."""

    #: The innermost block that holds every use, and the first and the last statement of it that use it.
    block: ir.Path
    first: int
    last: int
    drops: Tuple[Point, ...]


def _span(body: ir.Block, uses: Sequence[_Use]) -> _Span:
    paths = [use.path for use in uses]
    common = paths[0]
    for path in paths[1:]:
        size = 0
        while size < min(len(common), len(path)) and common[size] == path[size]:
            size += 1
        common = common[:size]
    block = common[:len(common) - len(common) % 2]
    indexes = [path[len(block)] for path in paths]
    touched = {path[:size] for path in paths for size in range(1, len(path) + 1, 2)}

    def ends(at: ir.Path, last: int, own: bool) -> List[Point]:
        stmts = _block(body, at)
        stmt = stmts[last]
        if isinstance(stmt, ir.If):
            out: List[Point] = []
            for number, arm in enumerate(ir.blocks(stmt)):
                inside = at + (last, number)
                used = [index for index in range(len(arm)) if inside + (index,) in touched]
                if used:
                    out += ends(inside, used[-1], False)
                elif rules.falls(arm):
                    out.append((inside, 0))
            return out
        # the end of its own block ends a binding anyway
        if rules.completes(stmt) and not (own and last + 1 == len(stmts)):
            return [(at, last + 1)]
        return []

    first, last = min(indexes), max(indexes)
    return _Span(block, first, last, tuple(ends(block, last, True)))


# ---- the unit with the bindings placed ----------------------------------------


class _Layout:
    """Where every binding of the proc is declared and dropped, and the unit that says so."""

    def __init__(self, unit: ir.Unit, variables: Sequence[Variable]) -> None:
        self.unit = unit
        self.body = unit.proc.body
        #: Whether the proc is in RAM, so that it needs an entry register; set by :meth:`conflicts`.
        self.ram = False
        self.variables = {variable.name: variable for variable in variables}
        self.uses = _uses(self.body)
        #: The variables in use that are not exported, in the order they are declared.
        self.spans: Dict[str, _Span] = {}
        for variable in variables:
            if not variable.pub and variable.name in self.uses:
                self.spans[variable.name] = _span(self.body, self.uses[variable.name])

    def start(self, name: str) -> Point:
        span = self.spans[name]
        return span.block, span.first

    def build(self, places: Dict[str, Reg], merged: Dict[str, str]) -> ir.Unit:
        """The unit with the bindings in ``places``; a name of ``merged`` is one binding with its value there."""
        decls: Dict[Point, List[str]] = {}
        drops: Dict[Point, List[str]] = {}
        continued = set(merged.values())
        for name, span in self.spans.items():
            if name not in merged:
                decls.setdefault((span.block, span.first), []).append(name)
            if name not in continued:
                for point in span.drops:
                    drops.setdefault(point, []).append(name)

        def root(name: str) -> str:
            while name in merged:
                name = merged[name]
            return name

        def named(operand):
            if isinstance(operand, ir.Half):
                return ir.Half(root(operand.name), operand.high)
            return ir.Named(root(operand.name)) if isinstance(operand, ir.Named) else operand

        def effect(made: ir.Effect) -> ir.Effect:
            if isinstance(made, ir.RegUpdate):
                return dataclasses.replace(made, dst=named(made.dst), src=named(made.src))
            if isinstance(made, ir.Load):
                return dataclasses.replace(made, dst=named(made.dst), base=named(made.base))
            if isinstance(made, ir.Store):
                return dataclasses.replace(made, src=named(made.src), base=named(made.base))
            return made

        def cond(test: Optional[ir.Test]) -> Optional[ir.Test]:
            if isinstance(test, ir.Compare):
                return dataclasses.replace(test, lhs=named(test.lhs), rhs=named(test.rhs))
            return test

        def block(stmts: ir.Block, at: ir.Path) -> ir.Block:
            out: List[ir.Stmt] = []
            for index in range(len(stmts) + 1):
                for name in drops.get((at, index), ()):
                    out.append(ir.Drop(root(name), self.variables[name].loc))
                for name in decls.get((at, index), ()):
                    out.append(ir.RegDecl(name, places[name], False, self.variables[name].loc))
                if index == len(stmts):
                    break
                stmt = stmts[index]
                here = at + (index,)
                if isinstance(stmt, ir.RegDecl):
                    if stmt.pub:
                        out.append(dataclasses.replace(stmt, place=places.get(stmt.name, stmt.place)))
                    continue
                if isinstance(stmt, ir.Tick):
                    stmt = dataclasses.replace(stmt, effects=tuple(effect(each) for each in stmt.effects))
                elif isinstance(stmt, ir.If):
                    stmt = dataclasses.replace(stmt, cond=cond(stmt.cond), then=block(stmt.then, here + (0,)),
                                               orelse=block(stmt.orelse, here + (1,)))
                elif isinstance(stmt, ir.Loop):
                    stmt = dataclasses.replace(stmt, body=block(stmt.body, here + (0,)), cond=cond(stmt.cond))
                out.append(stmt)
            return tuple(out)

        return dataclasses.replace(self.unit, proc=dataclasses.replace(self.unit.proc, body=block(self.body, ())))

    def conflicts(self) -> Tuple[Set[FrozenSet[str]], List[Tuple[str, str]]]:
        """Pairs of variables in use whose holds overlap, and the pairs where one hands its register over.

        A hand over ``(v, w)``: ``w`` is declared just before the tick that last reads ``v`` and first writes
        ``w`` without reading it, both in the same block.  For a proc in RAM, a variable held across a word that writes the
        entry register meets :data:`ENTRY`.
        """
        unit = self.build({name: placeholder(self.variables[name].bits) for name in self.spans}, {})
        pairs: Set[FrozenSet[str]] = set()
        handed: List[Tuple[str, str]] = []
        try:
            where = placing.placement(unit.proc)
        except PtmcError:
            # refused before the registers are picked (ptmc.frontend.lower)
            where = None
        #: Points ``block + (index,)`` where a word writes the entry register before the statement ``index``.
        writes = set(where.returning()) if where is not None and where.ram else set()
        wrapped = rules.shape(unit.proc).wrapped if where is not None and where.ram else None

        def entry(held: FrozenSet[str]) -> None:
            pairs.update(frozenset((ENTRY, name)) for name in held)

        def hands(held: str, name: str) -> bool:
            if self.variables[held].bits != self.variables[name].bits:
                return False
            one, other = self.spans[held], self.spans[name]
            if (one.block, one.last) != (other.block, other.first):
                return False
            tick = _block(self.body, other.block)[other.first]
            if not isinstance(tick, ir.Tick):
                return False
            uses = {use.path: use for use in self.uses[held]}
            path = other.block + (other.first,)
            written = {use.path: use for use in self.uses[name]}
            # a tick that also reads `name` would read the value of `held` there
            return uses[path].reads and written[path].writes and not written[path].reads

        def walk(stmts: ir.Block, held: FrozenSet[str], path: ir.Path) -> Optional[FrozenSet[str]]:
            for index, stmt in enumerate(stmts):
                if path + (index,) in writes:
                    entry(held)
                if path + (index,) == wrapped:
                    entry(held)
                if isinstance(stmt, ir.RegDecl) and not stmt.pub:
                    for other in sorted(held):
                        if hands(other, stmt.name):
                            handed.append((other, stmt.name))
                        else:
                            pairs.add(frozenset((other, stmt.name)))
                    held = held | {stmt.name}
                elif isinstance(stmt, ir.Drop):
                    held = held - {stmt.name}
                elif isinstance(stmt, ir.If):
                    ends = [end for end in (walk(stmt.then, held, path + (index, 0)),
                                            walk(stmt.orelse, held, path + (index, 1))) if end is not None]
                    if not ends:
                        return None
                    held = frozenset.intersection(held, *ends)
                elif isinstance(stmt, ir.Loop):
                    walk(stmt.body, held, path + (index, 0))
                    if not rules.completes(stmt):
                        return None
                elif isinstance(stmt, (ir.Break, ir.Continue)):
                    return None
            if path + (len(stmts),) in writes:
                entry(held)
            return held

        walk(unit.proc.body, frozenset(), ())
        self.ram = where is not None and where.ram
        return pairs, handed


# ---- picking the registers ----------------------------------------------------


@dataclass(frozen=True)
class _Holder:
    """Who holds a register, for a diagnostic."""

    place: Reg
    what: str
    loc: Loc
    #: Held for the whole proc: a shift channel or an exported variable.
    lasting: bool = False


class _Picker:
    def __init__(self, unit: ir.Unit, variables: Sequence[Variable], layout: _Layout) -> None:
        self.layout = layout
        self.variables = list(variables)
        self.by_name = {variable.name: variable for variable in variables}
        self.pairs, self.handed = layout.conflicts()
        #: Registers held for the whole proc by the shift channels.
        self.channels: List[_Holder] = []
        for param in unit.proc.params:
            if isinstance(param, ir.ShiftIn):
                self.channels.append(_Holder(Reg.Y, f"the shift channel `{param.name}`", param.loc, True))
            elif isinstance(param, ir.ShiftOut):
                self.channels.append(_Holder(Reg.X, f"the shift channel `{param.name}`", param.loc, True))
        self.places: Dict[str, Reg] = {}
        self.found: List[Diagnostic] = []
        self.proc = unit.proc

    # ---- who holds what ---------------------------------------------------------

    def in_use(self, variable: Variable) -> bool:
        return variable.pub or variable.name in self.layout.spans

    def meet(self, one: Variable, other: Variable) -> bool:
        """Whether the holds of two variables in use overlap."""
        if one.name == other.name:
            return False
        return one.pub or other.pub or frozenset((one.name, other.name)) in self.pairs

    def holder(self, variable: Variable, place: Reg, against: Variable) -> _Holder:
        name = variable.name
        if name == ENTRY:
            return _Holder(place, "the entry to RAM", variable.name_loc)
        if variable.pub:
            return _Holder(place, f"`pub let {name}`", variable.name_loc, True)
        if variable.borrowed:
            what = f"the register the statement at {_line(variable.loc)} borrows"
            return _Holder(place, what, variable.loc)
        else:
            what = f"`{name}`"
            if not against.pub and against.name in self.layout.spans:
                start = self.layout.start(against.name)
                later = [use for use in self.layout.uses[name] if use.path > start[0] + (start[1],)]
                if later:
                    verb = "read" if later[0].reads else "written"
                    what += f", which is {verb} again at {_line(later[0].loc)}"
        return _Holder(place, what, variable.name_loc)

    def taken(self, variable: Variable, place: Reg, among: Sequence[Variable]) -> Optional[_Holder]:
        """The first channel or variable of ``among`` with a register in ``places`` that holds ``place``."""
        for channel in self.channels:
            if overlap(channel.place, place):
                return channel
        for other in among:
            held = self.places.get(other.name)
            if held is not None and overlap(held, place) and self.meet(variable, other):
                return self.holder(other, held, variable)
        return None

    def refuse(self, variable: Variable, holders: Sequence[Tuple[Reg, _Holder]]) -> None:
        kind = _TYPE[variable.bits]
        if variable.borrowed is not None:
            message = f"no register is free for {variable.borrowed.holds} ({kind})"
            notes = [Note(variable.borrowed.why)]
        elif variable.place is not None:
            message = f"no register is free for `{variable.name}` ({kind} in {variable.place.name})"
            notes = [Note(f"`{variable.name}` is written `in {variable.place.name}`")]
        else:
            message = f"no register is free for `{variable.name}` ({kind})"
            places = sorted(place.name for place in CANDIDATES[variable.bits])
            notes = [Note(f"a {kind} lives in {' or '.join(places)}")]
        for place, held in holders:
            what = held.what if held.place is place else f"{held.place.name}, which overlaps it, by {held.what}"
            notes.append(Note(f"{place.name} is held by {what}", held.loc))
        self.found.append(Diagnostic("E0820", message, variable.name_loc, tuple(notes), _HINT))

    # ---- the steps --------------------------------------------------------------

    def fixed(self, pub: bool) -> None:
        """Variables written ``in`` a register, exported or not, against the channels and those placed so far."""
        placed = [variable for variable in self.variables if variable.name in self.places]
        for variable in self.variables:
            if variable.place is None or variable.pub is not pub or not self.in_use(variable):
                continue
            held = self.taken(variable, variable.place, placed)
            if held is not None:
                self.refuse(variable, [(variable.place, held)])
            self.places[variable.name] = variable.place
            placed.append(variable)

    def exported(self) -> None:
        """Exported variables without ``in``: against the channels and the exported variables placed so far."""
        placed = [variable for variable in self.variables if variable.name in self.places]
        for variable in self.variables:
            if not variable.pub or variable.name in self.places:
                continue
            holders: List[Tuple[Reg, _Holder]] = []
            for place in CANDIDATES[variable.bits]:
                held = self.taken(variable, place, placed)
                if held is None:
                    self.places[variable.name] = place
                    placed.append(variable)
                    break
                holders.append((place, held))
            else:
                self.refuse(variable, holders)
                return

    def options(self, free: Sequence[Variable], settled: Sequence[Variable], places: Dict[str, Sequence[Reg]]
                ) -> Tuple[Dict[str, List[Reg]], Dict[str, List[Tuple[Reg, _Holder]]]]:
        """For each variable of ``free``, the registers of ``places`` the channels and ``settled`` leave it."""
        options: Dict[str, List[Reg]] = {}
        refused: Dict[str, List[Tuple[Reg, _Holder]]] = {}
        for variable in free:
            options[variable.name] = []
            refused[variable.name] = []
            for place in places.get(variable.name, CANDIDATES[variable.bits]):
                held = self.taken(variable, place, settled)
                if held is None:
                    options[variable.name].append(place)
                else:
                    refused[variable.name].append((place, held))
        return options, refused

    def rest(self) -> None:
        """The other variables in use, each group that meets placed together by an exact search."""
        settled = [variable for variable in self.variables if variable.name in self.places]
        free = [self.by_name[name] for name in _by_start(self.layout) if self.by_name[name].place is None]
        options, refused = self.options(free, settled, {})
        done: Set[str] = set()
        for variable in free:
            if variable.name in done:
                continue
            group = self.group(variable, free)
            done.update(member.name for member in group)
            failure = self.search(group, options, refused)
            if failure is not None:
                self.refuse(*failure)
                return

    def entry(self) -> None:
        """The entry register of a proc in RAM, as the module documentation says."""
        if not self.layout.ram:
            return
        proc = self.proc
        entry = Variable(ENTRY, 32, None, False, proc.loc, proc.name_loc or proc.loc)
        placed = [variable for variable in self.variables if variable.name in self.places]
        holders = [(place, self.taken(entry, place, placed)) for place in _ENTRY_PLACES]
        free = next((place for place, held in holders if held is None), None)
        if free is not None:
            self.places[ENTRY] = free
            return
        settled = [variable for variable in placed if variable.place is not None or variable.pub]
        loose = [self.by_name[name] for name in _by_start(self.layout) if self.by_name[name].place is None]
        options, refused = self.options(loose + [entry], settled, {ENTRY: _ENTRY_PLACES})
        group = self.group(entry, loose + [entry])
        if self.search(group, options, refused) is None:
            return
        where = WRITTEN_IN_RAM if proc.place == "ram" else TOO_LARGE
        words = rules.shape(proc).words
        held = ", ".join(f"{place.name} {holder.what}" if holder.place is place else
                         f"{place.name} {holder.what} in {holder.place.name}" for place, holder in holders)
        notes = [Note("it is written `in ram`") if proc.place == "ram" else
                 Note(f"it takes {words} words, and a TCM window holds {placing.TCM_WINDOW}"),
                 Note(f"entering RAM goes through X or Y, and both hold a value across the entry: {held}")]
        if all(holder.lasting for _place, holder in holders):
            hint = f"keep the proc within the {placing.TCM_WINDOW} words of a TCM window"
        else:
            hint = "end the use of a value before the outermost loop wraps or before a time assertion ends"
        self.found.append(Diagnostic("E0822", f"`{proc.name}` {where}", entry.name_loc, tuple(notes), hint))

    def group(self, first: Variable, free: Sequence[Variable]) -> List[Variable]:
        """The variables of ``free`` that meet ``first`` through a chain of variables of its width, in the order
        each is first reached: every one after the first meets one before it."""
        out = [first]
        index = 0
        while index < len(out):
            for other in free:
                if other.bits == first.bits and other not in out and self.meet(out[index], other):
                    out.append(other)
            index += 1
        return out

    def search(self, group: Sequence[Variable], options: Dict[str, List[Reg]],
               refused: Dict[str, List[Tuple[Reg, _Holder]]]
               ) -> Optional[Tuple[Variable, List[Tuple[Reg, _Holder]]]]:
        """Place ``group``; the first variable it fails at, and the registers it tried, when no choice holds it."""
        # Two registers per width: once the first variable of the group has one, each later variable meets
        # one placed before it, so it has at most one choice.  Trying the choices of the first is exact.
        first_failure: Optional[Tuple[Variable, List[Tuple[Reg, _Holder]]]] = None
        for start in options[group[0].name] or [None]:
            chosen: Dict[str, Reg] = {}
            failure = None
            for variable in group:
                tried = list(refused[variable.name])
                pick = None
                for place in options[variable.name]:
                    if variable is group[0] and place is not start:
                        continue
                    clash = next((other for other in group if other.name in chosen
                                  and overlap(chosen[other.name], place) and self.meet(variable, other)), None)
                    if clash is None:
                        pick = place
                        break
                    tried.append((place, self.holder(clash, chosen[clash.name], variable)))
                if pick is None:
                    failure = (variable, sorted(tried, key=lambda each: CANDIDATES[variable.bits].index(each[0])))
                    break
                chosen[variable.name] = pick
            if failure is None:
                self.places.update(chosen)
                return None
            if first_failure is None:
                first_failure = failure
        return first_failure


#: Why a proc too large for the TCM cannot run from RAM either, E0822.
TOO_LARGE = "does not fit a TCM window and cannot be placed in RAM"
#: The same for a proc written ``in ram``.
WRITTEN_IN_RAM = "cannot be placed in RAM"


def _by_start(layout: _Layout) -> List[str]:
    """Names of the variables in use that are not exported, by where they start holding a register."""
    return sorted(layout.spans, key=lambda name: layout.start(name)[0] + (layout.start(name)[1],))


def _line(loc: Loc) -> str:
    file, line, _col = loc.origin
    return f"{file}:{line}"


def _assign(unit: ir.Unit, variables: Sequence[Variable], layout: _Layout) -> Tuple[Dict[str, Reg],
                                                                                  List[Tuple[str, str]]]:
    """The register of every variable in use, and the hand overs between variables in one register.

    The entry register of a proc in RAM is under :data:`ENTRY`.

    :raises PtmcError: E0820, no choice of registers holds the variables; E0822, none leaves an entry register.
    """
    picker = _Picker(unit, variables, layout)
    for step in (lambda: picker.fixed(True), picker.exported, lambda: picker.fixed(False), picker.rest,
                 picker.entry):
        if picker.found:
            break
        step()
    if picker.found:
        raise PtmcError(picker.found)
    return picker.places, [(one, other) for one, other in picker.handed
                           if picker.places[one] is picker.places[other]]


# ---- the checks ---------------------------------------------------------------


def _refuse(unit: ir.Unit, params: Params) -> None:
    """Raise the diagnostics of the program the kernel gives for the unit as the expansion wrote it.

    Those are the checks the placement relies on: the structure, the rules, the place, and that a variable
    is written before it is read on every path (E0607).  The registers are placeholders here, so what the
    ownership check says of them is not the program's, and the entry register of a proc in RAM is not
    picked yet.

    :raises PtmcError: the kernel refuses the unit
    """
    validate.check(unit, entry=False)
    rules.check(unit.proc)
    placing.placement(unit.proc)
    found = [diagnostic for diagnostic in registers.analyse(unit.proc, params) if diagnostic.code == "E0607"]
    if found:
        raise PtmcError(found)


def _defect(proc: ir.Proc, check: str, detail: object) -> InternalError:
    return InternalError(f"the registers allocated to `{proc.name}` are refused by {check}: {detail}")


def _verify(expanded: ir.Unit, placed: ir.Unit, apart: ir.Unit, widths: Dict[str, int], params: Params) -> None:
    """Check the allocation as the module documentation says; ``apart`` is ``placed`` without hand overs."""
    proc = placed.proc
    for _path, stmt in ir.walk(proc.body):
        if isinstance(stmt, ir.RegDecl) and WIDTH.get(stmt.place) != widths[stmt.name]:
            raise _defect(proc, "the width check", f"`{stmt.name}` holds {widths[stmt.name]} bits and sits in "
                          f"{stmt.place.name}")
    try:
        validate.check(placed)
        rules.check(proc)
    except PtmcError as refused:
        raise _defect(proc, "the kernel checks", refused.diagnostics[0]) from None
    found = registers.analyse(proc, params)
    if found:
        raise _defect(proc, "the ownership check", found[0])
    if apart is not placed:
        found = [each for each in registers.analyse(apart.proc, params) if each.code != "E0605"]
        if found:
            raise _defect(proc, "the ownership check of the variables apart", found[0])
    if registers.steps(apart.proc, False) != registers.steps(expanded.proc, False):
        raise _defect(proc, "the check of the variables apart", "their statements are not those of the expansion")
    if registers.steps(apart.proc, True) != registers.steps(proc, True):
        raise _defect(proc, "the check of the variables apart", "their instructions are not those of the unit")
    clobbered = registers.clobbers(apart.proc)
    if clobbered:
        raise _defect(proc, "the check of the registers shared", clobbered[0])


def allocate(unit: ir.Unit, variables: Sequence[Variable], params: Params = Params()) -> Allocation:
    """Place the variables of the expanded ``unit`` in registers.

    :param variables: every variable of the proc, as :class:`ptmc.frontend.expand.Expanded` lists them
    :raises PtmcError: the kernel refuses ``unit`` as it is (:func:`_refuse`); E0820, no choice of registers
        holds the variables; E0822, the proc is in RAM and none leaves an entry register
    :raises InternalError: the allocation is refused by its checks, a defect of ptmc
    """
    _refuse(unit, params)
    layout = _Layout(unit, variables)
    places, merges = _assign(unit, variables, layout)
    entry = places.pop(ENTRY, None)
    merged = {other: one for one, other in merges}

    def built(merged: Dict[str, str]) -> ir.Unit:
        made = layout.build(places, merged)
        return dataclasses.replace(made, proc=dataclasses.replace(made.proc, entry=entry))

    placed = built(merged)
    apart = built({}) if merged else placed
    _verify(unit, placed, apart, {variable.name: variable.bits for variable in variables}, params)
    return Allocation(placed, tuple(Placed(variable, places.get(variable.name)) for variable in variables))
