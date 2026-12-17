# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Layout and emission: a unit as the instruction words and the configuration of a core.

:func:`lay_out` walks the statements of a proc in source order and places
one instruction per tick and per wait, and the jumps of every ``if`` and
loop as :func:`ptmc.kernel.rules.if_form` and
:func:`ptmc.kernel.rules.loop_jump` say.  What it adds is what a source
program does not have: addresses, the offset of every jump and the numbers
a core gives its inputs and outputs (``IN[n] = CH[(n + IBASE) % 16]``).

Every jump is relative to its own address.  A target further than a
relative jump reaches is an error; no other jump form is used in its place.

Every word of an :class:`Image` has an :class:`Origin`: the statement it
comes from, which of the instructions of that statement it is, and the
position to show for it.  The end marker belongs to the proc, at its closing
brace.  ``origins`` is also the table from an instruction address back to
the source operation.

A proc in RAM (:mod:`ptmc.kernel.place`) is laid out in two parts: the
words of the TCM window and the words of the buffer in RAM, each addressed
from 0.  The TCM holds the entry, the fragments each followed by the way
back to RAM, and the end word; RAM holds the rest, the jumps into the
fragments (``JMP_TCMn``) and the jump to the end word.  A relative jump stays
within its part.  The entry and each way back are ``SET rL``, ``SET rH`` and
``JMP r``; the address they jump to is known once the buffer is linked, so
their immediates are 0 here and :attr:`Image.patches` says which word of the
buffer each pair of halves names, for the load to fill in.  The words of
the buffer hold no address.

The result is checked against the cost rules: a layout whose word count is
not the one of :func:`ptmc.kernel.place.placement` is an
:class:`~ptmc.diag.InternalError`.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict
from typing import List
from typing import Optional
from typing import Tuple
from typing import Union

from ..diag import InternalError
from ..diag import Loc
from ..diag import error
from ..kernel import atom
from ..kernel import fifo
from ..kernel import ir
from ..kernel import place as placing
from ..kernel import rules
from ..kernel.rules import Role
from ..kernel.timing import Timing
from ..machine import isa
from ..machine import step
from ..machine.chips import sf32lb57x as chip
from ..machine.isa import Cond
from ..machine.isa import Reg
from . import config


@dataclass(frozen=True)
class Origin:
    """Where a word comes from; ``path`` is empty for the end marker."""

    path: ir.Path
    role: Role
    loc: Loc


@dataclass(frozen=True)
class Patch:
    """An immediate of the TCM the load fills: half of the bus address of a word of the buffer in RAM."""

    #: Address in the TCM of the SET whose immediate it is.
    address: int
    #: The upper half of the address, else the lower one.
    high: bool
    #: The word of the buffer.
    target: int


@dataclass(frozen=True)
class Image:
    """What is loaded into a core for one unit."""

    #: Name of the instance.
    name: str
    proc: str
    #: Core the instance names, None when it names none.
    core: Optional[int]
    #: Instruction words, from address 0 of the TCM window of the core.
    words: Tuple[int, ...]
    instructions: Tuple[isa.Instruction, ...]
    #: ``origins[address]``: the source operation of the word at that address.
    origins: Tuple[Origin, ...]
    shape: rules.Shape
    config: config.Config
    #: Exported registers, ``pub reg`` name and register, in source order.
    pub: Tuple[Tuple[str, Reg], ...]
    #: Layout of the IFIFO words, None when the proc samples nothing.
    fifo: Optional[fifo.Layout]
    #: Instants in scope where each word starts, keyed by the path and the role of :attr:`origins`;
    #: None when the image was laid out without the type rules.
    timing: Optional[Timing] = None
    #: Where the proc runs; the words, instructions and origins above are those of the TCM.
    placement: Optional[placing.Placement] = None
    #: Words of the buffer in RAM, from its word 0, their instructions and their origins.
    ram: Tuple[int, ...] = ()
    ram_instructions: Tuple[isa.Instruction, ...] = ()
    ram_origins: Tuple[Origin, ...] = ()
    #: The immediates of the TCM that take the address of the buffer.
    patches: Tuple[Patch, ...] = ()
    #: Register the entry and the ways back to RAM jump through, None for a proc in the TCM.
    entry: Optional[Reg] = None

    @property
    def every_word(self) -> Tuple[int, ...]:
        """The words of the TCM, then those of the buffer: address ``len(words) + n`` is word ``n`` of the buffer."""
        return self.words + self.ram

    @property
    def every_instruction(self) -> Tuple[isa.Instruction, ...]:
        return self.instructions + self.ram_instructions

    @property
    def every_origin(self) -> Tuple[Origin, ...]:
        return self.origins + self.ram_origins


#: Predicate of a JMP: a test on resolved operands, or None for the jump that is always taken.
_Test = Optional[Union[step.Compare, atom.LevelTest]]


@dataclass(frozen=True)
class _Jump:
    test: _Test
    label: int


@dataclass(frozen=True)
class _Back:
    """``JMP_TCMn`` from RAM to the label of a word in the TCM."""

    label: int


#: The two parts of a proc in RAM; a proc in the TCM is laid out in the first.
_TCM, _RAM = 0, 1


@dataclass(frozen=True)
class _Loop:
    """Labels of the innermost loop: where ``break`` and ``continue`` go."""

    exit: int
    next: int


def _number(channel: int, base: int) -> int:
    """Number the core gives ``channel`` as an input or an output."""
    return (channel - base) % isa.CHANNELS


def _shift(direction: isa.ShiftDir, channels: Tuple[int, ...], base: int) -> isa.Shift:
    if any(_number(channel, base) != pin for pin, channel in enumerate(channels)):
        raise InternalError(f"a shift of channels {channels} with the base {base}")
    return isa.Shift(direction, len(channels))


def _source(signal: step.Signal, base: config.Bases) -> isa.WaitSrc:
    if isinstance(signal, step.Pin):
        return isa.WaitSrc[f"IN{_number(signal.channel, base.ibase)}"]
    if isinstance(signal, step.Event):
        return isa.WaitSrc[f"EVT{signal.event}"]
    if isinstance(signal, step.Trigger):
        return isa.WaitSrc[f"TRIG{signal.source}"]
    if isinstance(signal, step.Pad):
        return isa.WaitSrc[f"PA{signal.pad:02d}"]
    return isa.WaitSrc[signal.name]


def _tick(stmt: ir.Tick, names: atom.Scope, base: config.Bases) -> isa.Instruction:
    todo = atom.step_of(stmt, names)
    if todo is None:
        return isa.Wait(isa.WaitSrc.TRIG0, 0, stmt.hold)
    if isinstance(todo, step.RegUpdate):
        return isa.Set(todo.rd, todo.rn, todo.op, todo.imm)
    if isinstance(todo, step.Load):
        return isa.Ldm(todo.rd, todo.offset) if todo.base is None else isa.Ldr(todo.rd, todo.base, todo.offset)
    if isinstance(todo, step.Store):
        return isa.Stm(todo.rn, todo.offset) if todo.base is None else isa.Str(todo.rn, todo.base, todo.offset)
    shift = isa.NO_SHIFT
    if isinstance(todo.shift, step.ShiftIn):
        shift = _shift(isa.ShiftDir.PULL, todo.shift.channels, base.ibase)
    elif isinstance(todo.shift, step.ShiftOut):
        shift = _shift(isa.ShiftDir.PUSH, todo.shift.channels, base.obase)
    # the single output fields are filled in the order the tick lists its pin actions
    outs: List[Optional[isa.Out]] = [isa.Out(_number(pin.channel, base.obase), pin.act) for pin in todo.pins]
    outs += [None, None]
    return isa.Io(shift, outs[0], outs[1], stmt.hold)


def _jmp(test: _Test, offset: int, base: config.Bases) -> isa.Jmp:
    target = isa.Rel(offset)
    if test is None:
        return isa.Jmp(target, Reg.ZERO, Cond.EQ, Reg.ZERO)
    if isinstance(test, step.Compare):
        return isa.Jmp(target, test.rn, test.cond, test.rm)
    level = Reg.ALL1 if test.level else Reg.ZERO
    if isinstance(test.signal, step.Pin):
        return isa.Jmp(target, _number(test.signal.channel, base.ibase), Cond.EQCH, level)
    return isa.Jmp(target, test.signal.event, Cond.EQEVT, level)


_Item = Union[isa.Instruction, _Jump, _Back]


class _Layout:
    def __init__(self, proc: ir.Proc, names: atom.Scope, base: config.Bases, where: placing.Placement) -> None:
        self.proc = proc
        self.names = names
        self.base = base
        self.wrapped = where.shape.wrapped
        self.where = where
        self.enters = where.entering()
        self.returns = where.returning()
        #: The items and the origins of each part.
        self.items: Tuple[List[_Item], List[_Item]] = ([], [])
        self.origins: Tuple[List[Origin], List[Origin]] = ([], [])
        #: The part the next item goes to.
        self.part = _TCM
        #: label -> (part, address)
        self.at: Dict[int, Tuple[int, int]] = {}
        self.labels = 0
        self.patches: List[Patch] = []

    def label(self) -> int:
        self.labels += 1
        return self.labels

    def place(self, label: int) -> None:
        self.at[label] = (self.part, len(self.items[self.part]))

    def emit(self, item: _Item, path: ir.Path, role: Role, loc: Loc) -> None:
        self.items[self.part].append(item)
        self.origins[self.part].append(Origin(path, role, loc))

    def to_ram(self, path: ir.Path, role: Role, loc: Loc) -> None:
        """``SET rL``, ``SET rH``, ``JMP r`` in the TCM, to the next word of RAM."""
        reg = self.proc.entry
        halves = (Reg.XL, Reg.XH) if reg is Reg.X else (Reg.YL, Reg.YH)
        target = len(self.items[_RAM])
        for high, half in enumerate(halves):
            self.patches.append(Patch(len(self.items[_TCM]), bool(high), target))
            self.emit(isa.Set(half, Reg.ZERO, isa.Op.ADD, 0), path, role, loc)
        self.emit(isa.Jmp(isa.Via(reg), Reg.ZERO, Cond.EQ, Reg.ZERO), path, role, loc)
        self.part = _RAM

    def block(self, stmts: ir.Block, path: ir.Path, loop: Optional[_Loop]) -> None:
        for index, stmt in enumerate(stmts):
            here = path + (index,)
            if here in self.returns:
                self.resume(self.returns[here])
            if here in self.enters:
                fragment = self.enters[here]
                start = self.label()
                self.emit(_Back(start), here, Role.ENTER, ir.stmt_at(self.proc.body, here).loc)
                self.part = _TCM
                self.place(start)
            self.stmt(stmt, here, loop)
        end = path + (len(stmts),)
        if end in self.returns:
            self.resume(self.returns[end])

    def resume(self, fragment: placing.Fragment) -> None:
        self.to_ram(fragment.path, Role.RETURN, ir.stmt_at(self.proc.body, fragment.path).loc)

    def stmt(self, stmt: ir.Stmt, path: ir.Path, loop: Optional[_Loop]) -> None:
        if isinstance(stmt, ir.Tick):
            self.emit(_tick(stmt, self.names, self.base), path, Role.STEP, stmt.loc)
        elif isinstance(stmt, ir.Wait):
            signal, level = atom.wait_of(stmt, self.names)
            self.emit(isa.Wait(_source(signal, self.base), level, stmt.hold), path, Role.STEP, stmt.loc)
        elif isinstance(stmt, ir.If):
            self.branch(stmt, path, loop)
        elif isinstance(stmt, ir.Loop):
            self.loop(stmt, path)
        elif isinstance(stmt, ir.Break):
            self.emit(_Jump(None, loop.exit), path, Role.BREAK, stmt.loc)
        elif isinstance(stmt, ir.Continue):
            self.emit(_Jump(None, loop.next), path, Role.CONTINUE, stmt.loc)

    def branch(self, stmt: ir.If, path: ir.Path, loop: Optional[_Loop]) -> None:
        form = rules.if_form(stmt)
        test = atom.test_of(form.test, self.names)
        if form.jump is not None:
            target = loop.exit if isinstance(form.jump, ir.Break) else loop.next
            self.emit(_Jump(test, target), path, Role.TEST, stmt.loc)
            return
        second, end = self.label(), self.label()
        arms = ir.blocks(stmt)
        self.emit(_Jump(test, second), path, Role.TEST, stmt.loc)
        self.block(arms[form.first], path + (form.first,), loop)
        if form.skip:
            self.emit(_Jump(None, end), path, Role.SKIP, stmt.loc)
        self.place(second)
        self.block(arms[1 - form.first], path + (1 - form.first,), loop)
        self.place(end)

    def loop(self, stmt: ir.Loop, path: ir.Path) -> None:
        head, exit_ = self.label(), self.label()
        # `continue` goes to the head of a forever loop and to the condition of the others
        test = None if stmt.cond is None else self.label()
        self.place(head)
        self.block(stmt.body, path + (0,), _Loop(exit_, head if test is None else test))
        if stmt.cond is not None:
            self.place(test)
            self.emit(_Jump(atom.test_of(stmt.cond, self.names), head), path, Role.WHILE, stmt.cond.loc)
        elif path != self.wrapped and rules.loop_jump(stmt):
            self.emit(_Jump(None, head), path, Role.BACK, stmt.loc)
        self.place(exit_)

    def instructions(self, part: int) -> Tuple[isa.Instruction, ...]:
        """The items of ``part`` with every jump resolved: to the offset from its own address, or to the TCM."""
        resolved = []
        items = self.items[part]
        for address, (item, origin) in enumerate(zip(items, self.origins[part])):
            if isinstance(item, _Back):
                item = isa.Jmp(isa.Tcm(self.at[item.label][1]), Reg.ZERO, Cond.EQ, Reg.ZERO)
            elif isinstance(item, _Jump):
                into, target = self.at[item.label]
                if into != part or target >= len(items):
                    raise InternalError(f"the {origin.role.value} jump at address {address} leaves the program")
                offset = target - address
                if abs(offset) > isa.MAX_REL_JUMP:
                    raise error(
                        "E0402", f"this jump is {abs(offset)} words long, and a relative JMP reaches "
                        f"{isa.MAX_REL_JUMP} words either way", origin.loc,
                        hint="bring its target closer; no other jump form is used, the ones there are need a "
                             "register or an address that depends on where the program is loaded")
                item = _jmp(item.test, offset, self.base)
            resolved.append(item)
        return tuple(resolved)


def lay_out(unit: ir.Unit, window: int = chip.TCM_WORDS_PER_CORE) -> Image:
    """Lay out ``unit`` for a core whose TCM window holds ``window`` words.

    The unit has to be well formed (:func:`ptmc.kernel.validate.check`) and
    free of statements that cannot execute (:func:`ptmc.kernel.rules.check`).

    :raises PtmcError: a step is not one instruction, the proc does not fit
        the window, a jump does not reach its target, the pin bindings have
        no channel base, or the FIFO words have no layout.
    """
    proc = unit.proc
    where = placing.placement(proc)
    form = where.shape
    if not where.ram:
        rules.check_size(proc, window)
    names = atom.scope(unit)
    base = config.bases(unit, names)
    out = _Layout(proc, names, base, where)
    if where.ram:
        out.to_ram((), Role.ENTRY, proc.loc)
    out.block(proc.body, (), None)
    if where.end:
        end = out.label()
        out.emit(_Back(end), (), Role.LEAVE, proc.end)
        out.part = _TCM
        out.place(end)
        out.emit(isa.Wait(isa.WaitSrc.TRIG0, 0, 0), (), Role.END, proc.end)
    elif form.ending is rules.Ending.MARKER:
        out.emit(isa.Wait(isa.WaitSrc.TRIG0, 0, 0), (), Role.END, proc.end)
    instructions = out.instructions(_TCM)
    ram = out.instructions(_RAM)
    if (len(instructions), len(ram)) != (where.tcm, where.ram_words):
        raise InternalError(f"proc `{proc.name}` was laid out in {len(instructions)} words of the TCM and "
                            f"{len(ram)} of RAM, the cost rules give it {where.tcm} and {where.ram_words}")
    pub = tuple((stmt.name, stmt.place) for stmt in proc.body if isinstance(stmt, ir.RegDecl) and stmt.pub)
    return Image(
        name=unit.instance.name, proc=proc.name, core=unit.instance.core,
        words=tuple(isa.encode(instruction) for instruction in instructions),
        instructions=instructions, origins=tuple(out.origins[_TCM]), shape=form,
        config=config.derive(unit, form, base, where), pub=pub, fifo=fifo.layout(proc), placement=where,
        ram=tuple(isa.encode(instruction) for instruction in ram), ram_instructions=ram,
        ram_origins=tuple(out.origins[_RAM]), patches=tuple(out.patches), entry=proc.entry,
    )
