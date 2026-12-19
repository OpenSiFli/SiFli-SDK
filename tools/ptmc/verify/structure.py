# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Structure check: the instruction words of an image against the statements of its unit.

The check decodes the words and follows jump offsets in step with the
statements of the proc.

* every tick and every wait is one instruction that does the same thing.  The
  channels an instruction names are left to the configuration check, which
  knows ``IBASE`` / ``OBASE``: the check records them (:class:`PinUse`);
* every condition is a JMP that tests it, or its negation with the two
  successors exchanged: a JMP whose truth the machine model evaluates to the
  opposite of the condition's in every case it is tried on (:func:`_negates`),
  not one a table of opposites names.  A loop goes back to its head through a JMP, or
  through the end address and ``REP`` when it is the loop that wraps;
  ``break`` goes to the statement after the loop, ``continue`` to its head or
  its condition;
* the image takes the words and the cycles of the cost rules
  (:mod:`ptmc.kernel.rules`): as many words, the arm placed first is the one
  the JMP of an ``if`` falls through to, a jump the rules leave out is not
  there;
* every word is the instruction of exactly one source operation;
* every time assertion holds when the cycles are counted again along the
  paths of the image (:mod:`ptmc.verify.paths`).  A loop runs the rounds its
  ``repeat`` gives (:attr:`ptmc.kernel.ir.Loop.rounds`, which the check of the
  expansion proves) when only its condition leads out of it; every other
  loop runs any number.

The control followed is that of the words, ``END0`` and ``REP``: after the
instruction at ``END0`` the task stops (``REP`` 0) or starts again at address 0
(``REP`` 255).  ``END1`` is not followed; that it is 0, as a v1 image has it,
is for the configuration check.

An image of a proc in RAM is checked as one program whose addresses are those
of the TCM, then those of the buffer (``len(words) + n`` for word ``n`` of
the buffer), with the words its place adds (:mod:`ptmc.kernel.place`): the
entry at address 0, ``SET rL``, ``SET rH`` and ``JMP r`` through the entry
register of the proc, whose target is the word of the buffer that
``Image.patches`` gives the two immediates, as the load fills them; a
``JMP_TCMn`` into each fragment, and the same three words after it; the
``JMP_TCMn`` to the end word, an empty tick at ``END0``.  ``END0`` is
compared with addresses of the TCM only.  Every instruction has to be in the
part its statement is placed in.  An arc that leaves an instruction in RAM,
or that crosses between the TCM and RAM, takes its cycles or more: the least
fetch time from RAM, ``Params.fetch_hclk`` cycles of hclk, for every
instruction there but a WAIT on a condition, which counts from the tick it
sees it.  A jump between the parts takes at least its own cycles.

The result is :class:`Correspondence`, the table from an address to its
source operation, which ``Image.origins`` has to match, and the control flow
graph the cycles are counted on.
"""

from __future__ import annotations

import functools
import itertools
import re
import types
from dataclasses import dataclass
from dataclasses import field as dataclass_field
from typing import Any
from typing import Dict
from typing import List
from typing import Mapping
from typing import Optional
from typing import Sequence
from typing import Set
from typing import Tuple
from typing import Union

from ..diag import TranslationError
from ..kernel import atom
from ..kernel import ir
from ..kernel import place
from ..kernel import rules
from ..kernel.rules import Role
from ..machine import disasm
from ..machine import isa
from ..machine import step
from ..machine.chips import sf32lb57x as chip
from ..machine.isa import Cond
from ..machine.isa import Reg
from ..machine.params import Params
from ..machine.params import Unmodelled
from ..machine.state import Core
from . import paths

#: Nodes of the control flow of an image that are no address.
ENTRY = "entry"  #: the start of the task, before address 0
RESTART = "restart"  #: the end address when the task starts again; address 0 follows
FINISH = "finish"  #: the end address when the task stops

Node = Union[int, str]
#: An edge of the control flow: from, kind, to.  The kind tells the cycles: ``next`` after an
#: instruction that is no JMP, ``taken`` and ``fall`` after a JMP, ``end`` after the instruction at
#: the end address, ``wrap`` from the restart to address 0, ``entry`` into address 0.
Edge = Tuple[Node, str, Node]

#: A source operation: the path of a statement and the role of its instruction.
Operation = Tuple[ir.Path, Role]

_ARM = ("`then`", "`else`")


@dataclass(frozen=True)
class PinUse:
    """A channel an instruction names, as the core numbers it, and the channel the instance binds there."""

    address: int
    operand: str
    #: ``I`` for a core input, numbered from ``IBASE``; ``O`` for a core output, from ``OBASE``.
    side: str
    number: int
    channel: int


@dataclass(frozen=True)
class Correspondence:
    """What the structure check established about an image."""

    #: ``operations[address]``: the source operation of the word at that address.
    operations: Tuple[Operation, ...]
    pins: Tuple[PinUse, ...]
    #: The control flow of the image, through the statements that take no word, with the cycles of each arc.
    graph: paths.Graph
    #: Path of each loop -> the loop in :attr:`graph`.
    loops: Mapping[ir.Path, paths.Loop]
    #: Words of the TCM; the addresses from it on are those of the buffer in RAM.
    tcm: int = 0
    #: RAM instruction address -> minimum cycles after a FIFO or bus stall, including any delay.
    after_stall: Mapping[int, int] = dataclass_field(default_factory=dict)


def describe(operation: Operation) -> str:
    path, role = operation
    if role is Role.END:
        return "the end marker"
    if role in (Role.ENTRY, Role.LEAVE):
        return f"the {role.value} of the proc"
    return f"the {role.value} of the statement {list(path)}"


def field(value: int, table: Dict[str, chip.BitField], name: str) -> int:
    """Field ``name`` of the register value ``value``."""
    bits = table[name]
    return (value & bits.mask) >> bits.lo


def _test(test: Union[step.Compare, atom.LevelTest]) -> str:
    if isinstance(test, step.Compare):
        return f"{test.rn.name} {test.cond.name} {test.rm.name}"
    what = f"CH{test.signal.channel}" if isinstance(test.signal, step.Pin) else f"EVT{test.signal.event}"
    return f"{what} == {test.level}"


def _unconditional(ins: isa.Jmp) -> bool:
    return (ins.rn, ins.cond, ins.rm) == (Reg.ZERO, Cond.EQ, Reg.ZERO)


#: Values a register takes where :func:`_negates` evaluates two comparisons: around 0 and the tops of 15, 16,
#: 31 and 32 bits, so that two registers are below, equal to and above each other, signed or not, and words
#: whose two halves are equal.
_PROBES = (0, 1, 2, 0x7FFF, 0x8000, 0x8001, 0xFFFF, 0x10000, 0x10001, 0x7FFFFFFF, 0x80000000, 0x80008000,
           0xFFFFFFFE, 0xFFFFFFFF)
#: The member of the core state each register is read from.
_HOLDER = {Reg.X: "x", Reg.XH: "x", Reg.XL: "x", Reg.Y: "y", Reg.YH: "y", Reg.YL: "y", Reg.A: "a", Reg.B: "b"}


@functools.lru_cache(maxsize=None)
def _negates(one: step.Compare, other: step.Compare, params: Params) -> bool:
    """Whether ``one`` holds exactly where ``other`` does not and leaves the registers as ``other`` does.

    Both are evaluated by the machine model (:func:`ptmc.machine.step.compare`) on every combination of
    :data:`_PROBES` in the registers they read, the decrement included.  No table of which condition negates
    which is consulted: the layout chooses the JMP from such a table, and this is what checks that choice.
    """
    holders = sorted({_HOLDER[reg] for reg in (one.rn, one.rm, other.rn, other.rm) if reg in _HOLDER})
    for values in itertools.product(_PROBES, repeat=len(holders)):
        start = {holder: value & (0xFFFF if holder in ("a", "b") else 0xFFFFFFFF)
                 for holder, value in zip(holders, values)}
        results = []
        for test in (one, other):
            core = Core(**start)
            try:
                holds = step.compare(types.SimpleNamespace(core=core, params=params), test)
            except Unmodelled:
                return False
            results.append((holds, core.x, core.y, core.a, core.b))
        if results[0][0] == results[1][0] or results[0][1:] != results[1][1:]:
            return False
    return True


#: A node of the graph the time assertions are counted on: an address, :data:`ENTRY`,
#: :data:`RESTART`, :data:`FINISH`, ``("point", path)`` for a statement that takes no word,
#: ``("head", path)`` for the head of a loop and ``("again", address)`` for a word of the entry of a proc
#: in RAM when the outermost loop wraps through it.
Vertex = Union[Node, Tuple[str, ir.Path]]
#: Arcs that still lack the node they go to: where each comes from, and the edge of the image
#: whose cycles it takes (None: it takes none).
Frontier = Tuple[Tuple[Vertex, Optional[Edge]], ...]
#: Where control is: the address (or the end of the task) it goes to, and the arcs that take it there.
#: A statement that takes no word is a node of its own on the way, so the instants it captures and the
#: assertions it makes keep the order control passes them in.
Point = Tuple[Node, Frontier]

Span = paths.Span


def _follow(edge: Edge) -> Point:
    return edge[2], ((edge[0], edge),)


def _join(points: Sequence[Point]) -> Frontier:
    return tuple(arc for point in points for arc in point[1])


class _Loop:
    """Where the ``break`` and ``continue`` of the innermost loop take control."""

    def __init__(self) -> None:
        self.breaks: List[Point] = []
        self.continues: List[Point] = []


_SOURCE = re.compile(r"(TRIG|PA|IN|EVT)(\d+)")


class _Walk:
    def __init__(self, unit: ir.Unit, ins: Sequence[isa.Instruction], tcm: int, patches: Sequence[Any], ccr: int,
                 icr: int, ocr: int, params: Params) -> None:
        self.proc = unit.proc
        self.names = atom.scope(unit)
        self.ins = ins
        self.params = params
        #: Words of the TCM; the buffer in RAM follows.
        self.tcm = tcm
        self.where = place.placement(unit.proc)
        self.enters = self.where.entering()
        self.returns = self.where.returning()
        #: ``(address, high)`` of a SET of the TCM -> the word of the buffer the load puts the half of in it.
        self.patches = {(patch.address, patch.high): patch.target for patch in patches}
        self.end0 = field(ccr, chip.CCR, "END0")
        self.rep = field(ccr, chip.CCR, "REP")
        # Round down for a lower bound in core ticks at any prescaler.
        self.fetch = params.fetch_hclk // (field(ccr, chip.CCR, "PSC") + 1)
        self.after_stall: Dict[int, int] = {}
        # What may keep a SET or an IO waiting for a FIFO, as the configuration of the image says
        # (ptmc.machine.step): a full IFIFO with IBLOCK, an empty OFIFO with OBLOCK; a shift only
        # meets its FIFO through the automatic transfer.
        self.set_in_waits = bool(field(icr, chip.ICR, "IBLOCK"))
        self.set_out_waits = bool(field(ocr, chip.OCR, "OBLOCK"))
        self.shift_in_waits = bool(field(icr, chip.ICR, "IAUTO")) and self.set_in_waits
        self.shift_out_waits = bool(field(ocr, chip.OCR, "OAUTO")) and self.set_out_waits
        self.wrapped = rules.shape(unit.proc).wrapped
        self.ops: Dict[int, Operation] = {}
        self.pins: List[PinUse] = []
        #: The control flow of the image, through the statements that take no word: from, to, edge.
        self.arcs: List[Tuple[Vertex, Vertex, Optional[Edge]]] = []
        #: Statement that takes no word -> its node.
        self.points: Dict[ir.Path, Vertex] = {}
        #: ``let x = wait`` -> the address of its WAIT.
        self.binds: Dict[ir.Path, int] = {}

    def fail(self, item: str, where: str, expected: object, actual: object) -> TranslationError:
        return TranslationError("structure", item, where, expected, actual)

    # ---- control of the image ---------------------------------------------------

    def target(self, address: int) -> int:
        ins = self.ins[address]
        ram = address >= self.tcm
        if isinstance(ins.tgt, isa.Tcm) and ram:
            if self.params.tcm_index_global:
                raise self.fail("jump", f"address {address}", "a JMP_TCMn that counts from the window (P5)",
                                disasm.format_instruction(ins))
            if not ins.tgt.index < self.tcm:
                raise self.fail("jump", f"address {address}", f"a target among the {self.tcm} words of the TCM",
                                ins.tgt.index)
            return ins.tgt.index
        if isinstance(ins.tgt, isa.Via) and not ram:
            return self.via(address, ins.tgt.reg)
        if not isinstance(ins.tgt, isa.Rel):
            raise self.fail("jump", f"address {address}", "a relative jump", disasm.format_instruction(ins))
        target = address + ins.tgt.off
        low, high = (self.tcm, len(self.ins)) if ram else (0, self.tcm)
        if not low <= target < high:
            raise self.fail("jump", f"address {address}", f"a target among the words {low}..{high - 1}", target)
        return target

    def via(self, address: int, reg: Reg) -> int:
        """Where ``JMP r`` at ``address`` goes: the address the two SETs before it put in ``r``."""
        where = f"address {address}"
        if reg is not self.proc.entry:
            raise self.fail("jump", where, f"a jump through the entry register {self.proc.entry}", reg.name)
        halves = (Reg.XL, Reg.XH) if reg is Reg.X else (Reg.YL, Reg.YH)
        targets = []
        for high, half in enumerate(halves):
            at = address - 2 + high
            if at < 0 or self.ins[at] != isa.Set(half, Reg.ZERO, isa.Op.ADD, 0):
                raise self.fail("jump", where, f"`SET {half.name} = ZERO + <address>` at address {at}",
                                "none" if at < 0 else disasm.format_instruction(self.ins[at]))
            if (at, bool(high)) not in self.patches:
                raise self.fail("jump", where, f"the {'upper' if high else 'lower'} half of an address of the "
                                f"buffer filled in at address {at}", "no such half")
            targets.append(self.patches[(at, bool(high))])
        if targets[0] != targets[1] or not 0 <= targets[0] < len(self.ins) - self.tcm:
            raise self.fail("jump", where, f"the halves of one word of the {len(self.ins) - self.tcm} of the buffer",
                            targets)
        return self.tcm + targets[0]

    def ending(self, address: int) -> Node:
        if self.rep == 0:
            return FINISH
        if self.rep == rules.REP_FOREVER:
            return RESTART
        raise self.fail("end", f"address {address}", f"REP 0 or {rules.REP_FOREVER}", self.rep)

    def out(self, address: int) -> List[Edge]:
        """Edges out of the instruction at ``address``."""
        ins = self.ins[address]
        if isinstance(ins, isa.Jmp):
            taken: List[Edge] = [(address, "taken", self.target(address))]
            return taken if _unconditional(ins) else taken + [(address, "fall", address + 1)]
        if self.end0 and address == self.end0 and address < self.tcm:
            return [(address, "end", self.ending(address))]
        return [(address, "next", address + 1)]

    def cost(self, edge: Edge) -> Tuple[int, Optional[int]]:
        """Cycles from the start of the instruction an edge leaves to the start of the next; None: unbounded."""
        origin, kind, _to = edge
        params = self.params
        if origin == ENTRY:
            return 0, 0
        if origin == RESTART:
            return params.wrap_cycles, params.wrap_cycles
        lo, hi = self.own(edge)
        ins = self.ins[origin]
        ram = origin >= self.tcm
        if isinstance(ins, isa.Jmp) and isinstance(ins.tgt, isa.Via):
            return lo, None
        if not ram:
            return lo, hi
        if isinstance(ins, isa.Wait) and (ins.src, ins.pol) != (isa.WaitSrc.TRIG0, 0):
            return lo, None
        if hi is None:
            self.after_stall[origin] = lo
        return max(lo, self.fetch), None

    def own(self, edge: Edge) -> Tuple[int, Optional[int]]:
        """The cycles of an edge out of an instruction as the TCM runs it."""
        origin, kind, _to = edge
        params = self.params
        ins = self.ins[origin]
        if isinstance(ins, isa.Jmp):
            count = params.jmp_taken_cycles + ins.dly if kind == "taken" else \
                params.jmp_not_taken_cycles + (ins.dly if params.jmp_dly_when_not_taken else 0)
            return count, count
        if isinstance(ins, isa.Wait):
            count = params.wait_cycles + ins.dly
            # source 0 at level 0 always holds (docs/source/zh_CN/hal/ptm.md:190)
            return count, count if (ins.src, ins.pol) == (isa.WaitSrc.TRIG0, 0) else None
        if isinstance(ins, isa.Set):
            stalls = (ins.rd is Reg.FIFO and self.set_in_waits) or (ins.rn is Reg.FIFO and self.set_out_waits)
            return 1, None if stalls else 1
        if isinstance(ins, isa.Io):
            bits = ins.iocnt.bits
            stalls = bits and (self.shift_in_waits if ins.iocnt.dir is isa.ShiftDir.PULL else self.shift_out_waits)
            return 1 + ins.dly, None if stalls else 1 + ins.dly
        return params.mem_cycles, None

    # ---- claiming words ---------------------------------------------------------

    def claim(self, point: Point, path: ir.Path, role: Role) -> int:
        node = point[0]
        where = describe((path, role))
        if node == FINISH or node == RESTART:
            raise self.fail("end", where, "an instruction", f"the {node} of the task after END0")
        if not node < len(self.ins):
            raise self.fail("jump", where, f"an instruction among the {len(self.ins)} words", f"address {node}")
        ram = self.where.in_ram(path, role)
        if (node >= self.tcm) != ram:
            raise self.fail("place", where, f"an instruction in {'RAM' if ram else 'the TCM'}", f"address {node}")
        if node in self.ops:
            raise self.fail("jump", f"address {node}", "the instruction of one source operation",
                            f"{describe(self.ops[node])} and {where}")
        self.ops[node] = (path, role)
        self.link(point[1], node)
        return node

    def link(self, frontier: Frontier, to: Vertex) -> None:
        self.arcs += [(origin, to, edge) for origin, edge in frontier]

    def zero(self, path: ir.Path, frontier: Frontier) -> Frontier:
        """A statement that takes no word, passed on the way to the next instruction."""
        vertex = ("point", path)
        self.link(frontier, vertex)
        self.points[path] = vertex
        return ((vertex, None),)

    def jmp(self, point: Point, path: ir.Path, role: Role, conditional: bool) -> Tuple[int, isa.Jmp]:
        address = self.claim(point, path, role)
        ins = self.ins[address]
        if not isinstance(ins, isa.Jmp):
            raise self.fail("step", f"address {address}", f"the JMP of {describe((path, role))}",
                            disasm.format_instruction(ins))
        if self.end0 and address == self.end0:
            raise self.fail("end", f"address {address}", "an end address that holds no JMP (P6)",
                            disasm.format_instruction(ins))
        if ins.dly:
            raise self.fail("step", f"address {address}", "a JMP without delay, as the cost rules count it",
                            disasm.format_instruction(ins))
        if _unconditional(ins) == conditional:
            raise self.fail("step", f"address {address}", "a conditional JMP" if conditional else "a JMP that is "
                            "always taken", disasm.format_instruction(ins))
        return address, ins

    def after(self, address: int) -> Point:
        (edge,) = self.out(address)
        return _follow(edge)

    def use(self, address: int, operand: str, side: str, number: int, channel: int) -> None:
        self.pins.append(PinUse(address, operand, side, number, channel))

    # ---- one instruction --------------------------------------------------------

    def tick(self, stmt: ir.Tick, address: int) -> None:
        ins = self.ins[address]
        todo = atom.step_of(stmt, self.names)
        if todo is None:
            same = ins == isa.Wait(isa.WaitSrc.TRIG0, 0, stmt.hold)
        elif isinstance(todo, step.RegUpdate):
            same = ins == isa.Set(todo.rd, todo.rn, todo.op, todo.imm)
        elif isinstance(todo, step.Load):
            same = ins == (isa.Ldm(todo.rd, todo.offset) if todo.base is None else
                           isa.Ldr(todo.rd, todo.base, todo.offset))
        elif isinstance(todo, step.Store):
            same = ins == (isa.Stm(todo.rn, todo.offset) if todo.base is None else
                           isa.Str(todo.rn, todo.base, todo.offset))
        else:
            same = isinstance(ins, isa.Io) and self.io(todo, ins, stmt.hold, address)
        if not same:
            raise self.fail("step", f"address {address}", f"the instruction of {todo or 'an empty tick'} "
                            f"hold {stmt.hold}", disasm.format_instruction(ins))

    def io(self, todo: step.IoStep, ins: isa.Io, hold: int, address: int) -> bool:
        shift = todo.shift
        if ins.dly != hold:
            return False
        if shift is None:
            # the word of the layout: IO_PUSH0; IO_PULL0 shifts nothing either, but is another word
            if ins.iocnt != isa.NO_SHIFT:
                return False
        else:
            side = "I" if isinstance(shift, step.ShiftIn) else "O"
            if ins.iocnt != isa.Shift(isa.ShiftDir.PULL if side == "I" else isa.ShiftDir.PUSH, len(shift.channels)):
                return False
            for number, channel in enumerate(shift.channels):
                self.use(address, f"shift bit {number}", side, number, channel)
        outs = [(name, out) for name, out in (("om", ins.om), ("on", ins.on)) if out is not None]
        if [out.act for _name, out in outs] != [pin.act for pin in todo.pins]:
            return False
        for (name, out), pin in zip(outs, todo.pins):
            self.use(address, name, "O", out.ch, pin.channel)
        return True

    def wait(self, stmt: ir.Wait, address: int) -> None:
        ins = self.ins[address]
        signal, level = atom.wait_of(stmt, self.names)
        if not (isinstance(ins, isa.Wait) and (ins.pol, ins.dly) == (level, stmt.hold)
                and self.source(ins, signal, address)):
            raise self.fail("step", f"address {address}", f"a WAIT for {signal} == {level} hold {stmt.hold}",
                            disasm.format_instruction(ins))

    def source(self, ins: isa.Wait, signal: step.Signal, address: int) -> bool:
        match = _SOURCE.fullmatch(ins.src.name)
        if isinstance(signal, step.FifoFlag):
            return ins.src.name == signal.name
        if match is None:
            return False
        kind, number = match.group(1), int(match.group(2))
        if isinstance(signal, step.Pin):
            if kind != "IN":
                return False
            self.use(address, "src", "I", number, signal.channel)
            return True
        if isinstance(signal, step.Event):
            return (kind, number) == ("EVT", signal.event)
        if isinstance(signal, step.Trigger):
            return (kind, number) == ("TRIG", signal.source)
        return (kind, number) == ("PA", signal.pad)

    def same_test(self, address: int, ins: isa.Jmp, expected: Union[step.Compare, atom.LevelTest]) -> bool:
        """Whether the JMP tests ``expected``; the channel of a pin test is the configuration check's."""
        if isinstance(expected, step.Compare):
            return (ins.rn, ins.cond, ins.rm) == (expected.rn, expected.cond, expected.rm)
        if ins.rm is not (Reg.ALL1 if expected.level else Reg.ZERO):
            return False
        if isinstance(expected.signal, step.Event):
            return ins.cond is Cond.EQEVT and ins.rn == expected.signal.event
        if ins.cond is not Cond.EQCH:
            return False
        self.use(address, "rn", "I", ins.rn, expected.signal.channel)
        return True

    def opposite_test(self, address: int, ins: isa.Jmp, expected: Union[step.Compare, atom.LevelTest]) -> bool:
        """Whether the JMP holds exactly when ``expected`` does not; the channel of a pin test is the
        configuration check's."""
        if isinstance(expected, step.Compare):
            return (ins.cond not in (Cond.EQCH, Cond.EQEVT)
                    and _negates(step.Compare(ins.rn, ins.cond, ins.rm), expected, self.params))
        # an EQCH / EQEVT jump holds when the level is 1 for ALL1 and 0 for ZERO (ptmc.machine.interp)
        wanted = {Reg.ZERO: 0, Reg.ALL1: 1}.get(ins.rm)
        if wanted is None or any((level == wanted) == (level == expected.level) for level in (0, 1)):
            return False
        if isinstance(expected.signal, step.Event):
            return ins.cond is Cond.EQEVT and ins.rn == expected.signal.event
        if ins.cond is not Cond.EQCH:
            return False
        self.use(address, "rn", "I", ins.rn, expected.signal.channel)
        return True

    # ---- statements -------------------------------------------------------------

    def block(self, stmts: ir.Block, path: ir.Path, point: Optional[Point], loop: Optional[_Loop]) -> Optional[Point]:
        for index, stmt in enumerate(stmts):
            if point is None:
                break
            here = path + (index,)
            if here in self.returns:
                point = self.to_ram(point, self.returns[here].path, Role.RETURN)
            if here in self.enters:
                point = self.switch(point, here, Role.ENTER)
            point = self.stmt(stmt, here, point, loop)
        end = path + (len(stmts),)
        if point is not None and end in self.returns:
            point = self.to_ram(point, self.returns[end].path, Role.RETURN)
        return point

    # ---- the words of the place -------------------------------------------------

    def to_ram(self, point: Point, path: ir.Path, role: Role) -> Point:
        """``SET rL``, ``SET rH``, ``JMP r``: the entry, or the way back after a fragment."""
        for _half in range(2):
            address = self.claim(point, path, role)
            if not isinstance(self.ins[address], isa.Set):
                raise self.fail("step", f"address {address}", f"a SET of {describe((path, role))}",
                                disasm.format_instruction(self.ins[address]))
            point = self.after(address)
        address, ins = self.jmp(point, path, role, conditional=False)
        if not isinstance(ins.tgt, isa.Via):
            raise self.fail("jump", f"address {address}", "a jump through X or Y", disasm.format_instruction(ins))
        return _follow((address, "taken", self.target(address)))

    def switch(self, point: Point, path: ir.Path, role: Role) -> Point:
        """``JMP_TCMn`` from RAM: into a fragment, or to the end word."""
        address, ins = self.jmp(point, path, role, conditional=False)
        if not isinstance(ins.tgt, isa.Tcm):
            raise self.fail("jump", f"address {address}", "a JMP_TCMn", disasm.format_instruction(ins))
        return _follow((address, "taken", self.target(address)))

    def end_word(self, point: Point) -> Point:
        """The jump from RAM to the end word, and the end word, whose edge ends the task."""
        point = self.switch(point, (), Role.LEAVE)
        address = self.claim(point, (), Role.END)
        if self.ins[address] != isa.Wait(isa.WaitSrc.TRIG0, 0, 0) or address != self.end0:
            raise self.fail("end", f"address {address}", f"the end word, an empty tick at END0 = {self.end0}",
                            disasm.format_instruction(self.ins[address]))
        return self.after(address)

    def stmt(self, stmt: ir.Stmt, path: ir.Path, point: Point, loop: Optional[_Loop]) -> Optional[Point]:
        if isinstance(stmt, rules.ZERO_WORD):
            return point[0], self.zero(path, point[1])
        if isinstance(stmt, (ir.Tick, ir.Wait)):
            address = self.claim(point, path, Role.STEP)
            if isinstance(stmt, ir.Tick):
                self.tick(stmt, address)
            else:
                self.wait(stmt, address)
                if stmt.bind is not None:
                    self.binds[path] = address
            return self.after(address)
        if isinstance(stmt, ir.If):
            return self.branch(stmt, path, point, loop)
        if isinstance(stmt, ir.Loop):
            return self.loop(stmt, path, point)
        leaves = isinstance(stmt, ir.Break)
        address, _ins = self.jmp(point, path, Role.BREAK if leaves else Role.CONTINUE, conditional=False)
        (loop.breaks if leaves else loop.continues).append(_follow((address, "taken", self.target(address))))
        return None

    def branch(self, stmt: ir.If, path: ir.Path, point: Point, loop: Optional[_Loop]) -> Optional[Point]:
        form = rules.if_form(stmt)
        address, ins = self.jmp(point, path, Role.TEST, conditional=True)
        taken: Edge = (address, "taken", self.target(address))
        fall: Edge = (address, "fall", address + 1)
        expected = atom.test_of(stmt.cond, self.names)
        if self.same_test(address, ins, expected):
            arms = (taken, fall)
        elif self.opposite_test(address, ins, expected):
            arms = (fall, taken)
        else:
            raise self.fail("test", f"address {address}", f"a JMP on {_test(expected)} or on its negation",
                            disasm.format_instruction(ins))
        blocks = ir.blocks(stmt)
        if form.jump is not None:
            if arms[0] != taken:
                raise self.fail("form", f"address {address}", "a JMP taken where the condition sends control away",
                                "a JMP that falls through to it")
            # the arm is the JMP: what it holds besides the jump takes no word and lies on the edge taken
            frontier: Frontier = ((address, taken),)
            for index, inner in enumerate(blocks[0]):
                if isinstance(inner, rules.ZERO_WORD):
                    frontier = self.zero(path + (0, index), frontier)
                else:
                    (loop.breaks if isinstance(inner, ir.Break) else loop.continues).append((taken[2], frontier))
                    break
            return self.block(blocks[1], path + (1,), _follow(fall), loop)
        first = 0 if arms[0] == fall else 1
        if first != form.first:
            raise self.fail("form", f"address {address}", f"the {_ARM[form.first]} arm after the JMP",
                            f"the {_ARM[first]} arm")
        end = self.block(blocks[first], path + (first,), _follow(arms[first]), loop)
        if end is not None and form.skip:
            skip, _ins = self.jmp(end, path, Role.SKIP, conditional=False)
            end = _follow((skip, "taken", self.target(skip)))
        other = self.block(blocks[1 - first], path + (1 - first,), _follow(arms[1 - first]), loop)
        ends = [each for each in (end, other) if each is not None]
        if not ends:
            return None
        nodes = {each[0] for each in ends}
        if len(nodes) > 1:
            raise self.fail("jump", f"address {address}", "both arms of the `if` going on at one address",
                            sorted(map(str, nodes)))
        return nodes.pop(), _join(ends)

    def loop(self, stmt: ir.Loop, path: ir.Path, point: Point) -> Optional[Point]:
        head = point[0]
        if not isinstance(head, int):
            raise self.fail("end", describe((path, Role.BACK)), "the head of a loop", f"the {head} of the task")
        anchor = ("head", path)
        self.link(point[1], anchor)
        inner = _Loop()
        end = self.block(stmt.body, path + (0,), (head, ((anchor, None),)), inner)
        exits = list(inner.breaks)
        back = list(inner.continues) if stmt.cond is None else []
        if stmt.cond is None and end is not None:
            if path == self.wrapped and self.where.ram:
                # through the end word and the restart to the entry, which jumps to the head again
                end = self.end_word(end)
                if end[0] != RESTART or head != self.tcm:
                    raise self.fail("form", describe((path, Role.BACK)), "the restart of the core after END0, then "
                                    "the entry to the head of the loop", end[0] if end[0] == FINISH else head)
                self.link(end[1], RESTART)
                # the entry again, as vertices of its own: the first pass reaches the head through what
                # comes before the loop
                frontier: Frontier = ((RESTART, (RESTART, "wrap", 0)),)
                for address in range(place.ENTRY_WORDS):
                    self.link(frontier, ("again", address))
                    frontier = ((("again", address), self.out(address)[0]),)
                back.append((head, frontier))
            elif path == self.wrapped:
                if end[0] != RESTART:
                    raise self.fail("form", describe((path, Role.BACK)), "the restart of the core after END0",
                                    end[0] if end[0] == FINISH else f"address {end[0]}")
                if head != 0:
                    raise self.fail("end", describe((path, Role.BACK)), "the loop that wraps at address 0", head)
                self.link(end[1], RESTART)
                back.append(_follow((RESTART, "wrap", 0)))
            else:
                jump, _ins = self.jmp(end, path, Role.BACK, conditional=False)
                back.append(_follow((jump, "taken", self.target(jump))))
        elif stmt.cond is not None:
            reach = ([end] if end is not None else []) + inner.continues
            nodes = {each[0] for each in reach}
            if len(nodes) > 1:
                raise self.fail("jump", describe((path, Role.WHILE)), "one address for the condition",
                                sorted(map(str, nodes)))
            address, ins = self.jmp((nodes.pop(), _join(reach)), path, Role.WHILE, conditional=True)
            expected = atom.test_of(stmt.cond, self.names)
            if not self.same_test(address, ins, expected):
                raise self.fail("test", f"address {address}", f"a JMP on {_test(expected)}",
                                disasm.format_instruction(ins))
            back.append(_follow((address, "taken", self.target(address))))
            exits.append(_follow((address, "fall", address + 1)))
        for node, frontier in back:
            if node != head:
                raise self.fail("jump", f"address {frontier[0][0]}", f"the head of the loop at address {head}",
                                f"address {node}")
            self.link(frontier, anchor)
        if not exits:
            return None
        targets = {each[0] for each in exits}
        if len(targets) > 1:
            raise self.fail("jump", describe((path, Role.BREAK)), "one address after the loop",
                            sorted(map(str, targets)))
        return targets.pop(), _join(exits)

    def whole(self) -> None:
        start: Point = (0, ((ENTRY, (ENTRY, "entry", 0)),))
        if self.where.ram:
            start = self.to_ram(start, (), Role.ENTRY)
        end = self.block(self.proc.body, (), start, None)
        if end is not None and self.where.ram:
            end = self.end_word(end)
        elif end is not None and rules.shape(self.proc).ending is rules.Ending.MARKER:
            address = self.claim(end, (), Role.END)
            if self.ins[address] != isa.Wait(isa.WaitSrc.TRIG0, 0, 0):
                raise self.fail("step", f"address {address}", "the end marker, an empty tick",
                                disasm.format_instruction(self.ins[address]))
            end = self.after(address)
        if end is not None:
            if end[0] != FINISH:
                raise self.fail("end", "the end of the proc", "the end of the task after END0",
                                end[0] if end[0] == RESTART else f"address {end[0]}")
            self.link(end[1], FINISH)

    # ---- time -------------------------------------------------------------------

    def within(self, vertex: Vertex, path: ir.Path) -> bool:
        """Whether ``vertex`` is inside the loop ``path``: its body, its own jump, or the restart it wraps by."""
        inner = path + (0,)
        if isinstance(vertex, int):
            at, role = self.ops[vertex]
            if path == self.wrapped and role in (Role.LEAVE, Role.END, Role.ENTRY):
                return True
            return at[:len(inner)] == inner or (at == path and role in (Role.BACK, Role.WHILE))
        if vertex == RESTART:
            return path == self.wrapped
        if isinstance(vertex, tuple) and vertex[0] == "again":
            return path == self.wrapped
        return isinstance(vertex, tuple) and vertex[1][:len(inner)] == inner

    def graph(self) -> Tuple[paths.Graph, Dict[ir.Path, paths.Loop]]:
        """The control flow with the cycles of each arc, and the loops.

        The rounds of a loop are known when its ``repeat`` gives them and every arc out of it leaves from
        the JMP of its condition: a ``break`` would end it early.
        """
        arcs = tuple((origin, to, self.cost(edge) if edge is not None else (0, 0)) for origin, to, edge in self.arcs)
        vertices = {vertex for origin, to, _cycles in arcs for vertex in (origin, to)}
        loops: Dict[ir.Path, paths.Loop] = {}
        for path, stmt in ir.walk(self.proc.body):
            anchor = ("head", path)
            if not isinstance(stmt, ir.Loop) or anchor not in vertices:
                continue
            members = frozenset(vertex for vertex in vertices if self.within(vertex, path))
            rounds = None
            if stmt.rounds is not None and stmt.cond is not None:
                leaving = {origin for origin, to, _cycles in arcs
                           if (origin in members or origin == anchor) and to not in members and to != anchor}
                if all(isinstance(origin, int) and self.ops[origin] == (path, Role.WHILE) for origin in leaving):
                    rounds = stmt.rounds
            loops[path] = paths.Loop(anchor, members, rounds)
        return paths.Graph(arcs, tuple(loops.values())), loops

    def free(self, captured: Vertex) -> Set[Vertex]:
        """The nodes control reaches from the start of the task without passing ``captured``."""
        out: Dict[Vertex, List[Vertex]] = {}
        for origin, to, _edge in self.arcs:
            out.setdefault(origin, []).append(to)
        seen: Set[Vertex] = set()
        todo: List[Vertex] = [ENTRY]
        while todo:
            vertex = todo.pop()
            if vertex in seen:
                continue
            seen.add(vertex)
            if vertex != captured:
                todo += out.get(vertex, [])
        return seen

    def timing(self, lengths: paths.Paths) -> None:
        # the capture of each name: a name is declared once in a proc
        captures: Dict[str, Tuple[Vertex, Span, bool]] = {}
        for path, stmt in ir.walk(self.proc.body):
            if isinstance(stmt, ir.LetNow) and path in self.points:
                captures[stmt.name] = (self.points[path], (0, 0), False)
            elif isinstance(stmt, ir.Wait) and stmt.bind is not None and path in self.binds:
                address = self.binds[path]
                count = self.params.wait_cycles + self.ins[address].dly
                # in RAM the next fetch can take longer than the wait from the tick it sees its condition
                captures[stmt.bind] = (address, (count, None if address >= self.tcm else count), True)
        found: Dict[str, Tuple[Dict[Vertex, Span], Set[Vertex]]] = {}
        for path, stmt in ir.walk(self.proc.body):
            if not isinstance(stmt, ir.StaticAssert) or path not in self.points:
                continue
            name = stmt.since
            vertex = self.points[path]
            if name not in captures:
                raise self.fail("timing", str(stmt.loc), f"`{name}` captured on every path here", "no capture")
            if name not in found:
                source, start, leaving = captures[name]
                try:
                    values = lengths.lengths(source, start, leaving)
                except paths.PathError as refused:
                    raise self.fail("timing", str(stmt.loc), "loops entered at their head", str(refused)) from None
                found[name] = values, self.free(source)
            values, free = found[name]
            if vertex in free or vertex not in values:
                raise self.fail("timing", str(stmt.loc), f"`{name}` captured on every path here",
                                "a path that does not capture it")
            lo, hi = values[vertex]
            relation = stmt.relation
            holds = (lo == hi == stmt.cycles if relation is ir.Relation.EQ else
                     lo >= stmt.cycles if relation is ir.Relation.GE else hi is not None and hi <= stmt.cycles)
            if not holds:
                span = f"{lo}.." if hi is None else f"{lo}..{hi}"
                raise self.fail("timing", str(stmt.loc), f"now - `{name}` {relation.value} {stmt.cycles}",
                                f"{span} cycles along the paths of the image")


def check(image: Any, unit: ir.Unit, params: Params = Params()) -> Correspondence:
    """Check the instruction words of ``image`` against ``unit``.

    :param image: a :class:`ptmc.backend.layout.Image`; what is read of it is
        its words, ``CCR``, ``ICR`` / ``OCR`` for what may stall, and, to
        compare them, its decoded instructions and its origins
    :param params: the answers to the open points the time assertions are counted with
    :raises TranslationError: the image does not do what the unit says
    """
    words = tuple(image.every_word)
    ins: List[isa.Instruction] = []
    for address, word in enumerate(words):
        try:
            ins.append(isa.decode(word))
        except isa.DecodeError as refused:
            raise TranslationError("structure", "decode", f"address {address}", "an instruction",
                                   refused.reason) from None
    given = tuple(image.every_instruction)
    for address, (decoded, one) in enumerate(zip(ins, given)):
        if decoded != one:
            raise TranslationError("structure", "instructions", f"address {address}",
                                   disasm.format_instruction(decoded), one)
    if len(given) != len(words):
        raise TranslationError("structure", "instructions", "the image", f"{len(words)} instructions", len(given))
    where = place.placement(unit.proc)
    if (len(image.words), len(image.ram)) != (where.tcm, where.ram_words):
        raise TranslationError("structure", "words", "the image", f"{where.tcm} words in the TCM and "
                               f"{where.ram_words} in RAM, as the cost rules count them",
                               (len(image.words), len(image.ram)))
    if image.entry is not unit.proc.entry:
        raise TranslationError("structure", "entry", "the image", unit.proc.entry, image.entry)
    config = image.config
    walk = _Walk(unit, ins, len(image.words), image.patches, config.ccr_value, config.icr_value, config.ocr_value,
                 params)
    walk.whole()
    unclaimed = [address for address in range(len(words)) if address not in walk.ops]
    if unclaimed:
        raise TranslationError("structure", "words", f"address {unclaimed[0]}", "the instruction of a source "
                               "operation", "a word no source operation reaches")
    operations = tuple(walk.ops[address] for address in range(len(words)))
    _origins(image.every_origin, operations, unit.proc)
    graph, loops = walk.graph()
    walk.timing(paths.Paths(graph))
    return Correspondence(operations, tuple(walk.pins), graph, loops, len(image.words), walk.after_stall)


def _origins(origins: Sequence[Any], operations: Sequence[Operation], proc: ir.Proc) -> None:
    """``Image.origins`` against the operations the walk found, with the position each one shows."""
    if len(origins) != len(operations):
        raise TranslationError("structure", "origins", "the image", f"{len(operations)} origins", len(origins))
    for address, (origin, (path, role)) in enumerate(zip(origins, operations)):
        if role in (Role.END, Role.LEAVE):
            loc = proc.end
        elif role is Role.ENTRY:
            loc = proc.loc
        else:
            stmt = ir.stmt_at(proc.body, path)
            loc = stmt.cond.loc if role is Role.WHILE else stmt.loc
        if (origin.path, origin.role, origin.loc) != (path, role, loc):
            raise TranslationError("structure", "origins", f"address {address}", f"{describe((path, role))} at {loc}",
                                   f"{describe((origin.path, origin.role))} at {origin.loc}")
