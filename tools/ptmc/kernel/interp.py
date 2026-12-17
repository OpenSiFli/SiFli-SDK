# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Source level interpreter: executes the kernel IR of a unit, tick by tick.

The interpreter runs a unit as written, before layout.  Its state consists
of the machine state (:class:`ptmc.machine.env.Timeline`)
and the source operation being executed.  There is no address, no program
counter, no instruction word and no value of ``CCR`` / ``ICR`` / ``OCR``.

What it shares with the instruction level interpreter
(:mod:`ptmc.machine.interp`) is the effect of an atomic step
(:mod:`ptmc.machine.step`), and the rules stated on the source program:
which step a tick is (:mod:`ptmc.kernel.atom`), the cycles of every
construct (:mod:`ptmc.kernel.cycles`) and how a proc ends
(:func:`ptmc.kernel.rules.shape`).  Control, the counting of ticks, the end of
the task and the restart are its own.

Operands are physical channels.  The shift paths are set up from the types of
the ``ShiftIn`` / ``ShiftOut`` parameters (:func:`io_config`), not from a
configuration register, so a configuration derived wrongly makes the two
interpreters differ.

**Source operations.**  Every instruction a unit becomes is one source
operation: a statement and the role of the instruction in it, the pair
:data:`Place`, the same ``(path, role)`` the type rules and the layout name
words by.  An ``if c { break }`` is one operation, the test; a ``break``
alone is another.  The end marker is ``((), Role.END)``.  The result of a run
names places where the instruction level interpreter names addresses:

* ``RunResult.starts`` holds ``(tick, place)`` of every operation started;
* ``Faulted.at`` is the place of the memory access that failed;
* ``NotModelled.at`` is the place being executed when the model stopped,
  the next one when the environment stopped it in the first tick of that
  operation.

**A proc in RAM** (:mod:`ptmc.kernel.place`) runs the operations its place
adds where the layout puts them: the entry ``((), Role.ENTRY)``, three
operations, at the start and wherever the outermost loop goes round; the
jump ``(path, Role.ENTER)`` into a fragment before its first statement and
the three operations ``(path, Role.RETURN)`` back to RAM after it; the jump
``((), Role.LEAVE)`` to the end word ``((), Role.END)``.  They change no
register a statement can see: the register they write holds no value across
them (:mod:`ptmc.kernel.registers`).

**Ticks.**  An operation starts in a tick, does what it observes and changes
in it (a wait or a stall repeats it), and then occupies as many further
ticks as its cycles say.  An operation fetched from RAM occupies at least
``Params.fetch_hclk`` cycles of hclk from the tick it starts in, rounded up
to ticks, as the instruction level interpreter counts it.  The next tick is opened only when the next
operation starts, as the instruction level interpreter opens it after the
instruction before; so the environment sees the same history either way.
"""

from __future__ import annotations

from typing import List
from typing import Optional
from typing import Tuple
from typing import Union

from ..machine import step
from ..machine.env import Environment
from ..machine.env import Faulted
from ..machine.env import Finished
from ..machine.env import NotModelled
from ..machine.env import Outcome
from ..machine.env import RunResult
from ..machine.env import Timeline
from ..machine.env import Unfinished
from ..machine.env import WindowClosed
from ..machine.params import Params
from ..machine.params import Unmodelled
from ..machine.state import EntryState
from ..machine.state import IoConfig
from ..machine.state import ShiftChannel
from . import atom
from . import cycles
from . import ir
from . import place as placement
from . import rules
from .rules import Role

#: A source operation: the path of a statement and the role of the instruction in it.
Place = Tuple[ir.Path, Role]


def shift_channel(param: Optional[Union[ir.ShiftIn, ir.ShiftOut]], auto: bool = True) -> ShiftChannel:
    """The shift path a channel type declares; a proc without the channel leaves the path off.

    Declaring a shift channel enables its FIFO.  The channel transfers words
    between the FIFO and the shift register automatically unless ``auto``
    disables the transfer.
    """
    if param is None:
        return ShiftChannel()
    every = param.push_every if isinstance(param, ir.ShiftIn) else param.pop_every
    return ShiftChannel(fifo=True, auto=auto, right=param.right, block=param.block, threshold=every,
                        extra_shift=param.extra_shift)


def io_config(proc: ir.Proc) -> IoConfig:
    """The two shift paths of the core ``proc`` runs on, from the types of its parameters.

    The output channel pops by itself only when the proc emits through it:
    the automatic pop takes a word whenever no bit is left in X (P20), and a
    proc that does not emit takes its words with a SET.
    """
    inp = next((param for param in proc.params if isinstance(param, ir.ShiftIn)), None)
    out = next((param for param in proc.params if isinstance(param, ir.ShiftOut)), None)
    emits = any(isinstance(effect, ir.Emit) for _path, stmt in ir.walk(proc.body) if isinstance(stmt, ir.Tick)
                for effect in stmt.effects)
    return IoConfig(shift_channel(inp), shift_channel(out, emits))


class _Break(Exception):
    """Control leaves the innermost loop."""


class _Continue(Exception):
    """Control goes on with the next round of the innermost loop."""


class _Fault(Exception):
    """A bus access failed and the core stopped."""


class _Interpreter:
    def __init__(self, unit: ir.Unit, tl: Timeline, params: Params, core: int, evtauto: bool) -> None:
        self.proc = unit.proc
        self.names = atom.scope(unit)
        self.channels = {param.name: param for param in unit.proc.params}
        self.tl = tl
        self.params = params
        self.core = core
        self.evtauto = evtauto
        self.place: Optional[Place] = None
        self.starts: List[Tuple[int, Place]] = []
        self.where = placement.placement(unit.proc)
        self.enters = self.where.entering()
        self.returns = self.where.returning()
        #: Ticks of a fetch from RAM, and the tick the operation started began in and whether it is in RAM.
        self.fetch = -(-params.fetch_hclk // (unit.proc.psc + 1))
        self.started = 0
        self.ram = False

    # ---- operations -------------------------------------------------------------

    def begin(self, place: Place) -> None:
        """Start the operation ``place`` in a tick of its own."""
        self.place = place
        self.tl.advance()
        self.started = self.tl.tick
        self.ram = self.where.in_ram(*place)
        self.starts.append((self.tl.tick, place))

    def occupy(self, ticks: int) -> None:
        """The operation started takes ``ticks`` ticks in all; the open tick is the first of them."""
        if self.ram:
            ticks = max(ticks, self.started + self.fetch - self.tl.tick)
        self.tl.advance(ticks - 1)

    def added(self, place: Place, sets: int) -> None:
        """Operations of the place of the proc: ``sets`` SETs, then a jump."""
        for _ in range(sets):
            self.begin(place)
            self.occupy(1)
        self.begin(place)
        self.occupy(self.params.jmp_taken_cycles)

    def finish(self) -> None:
        """The jump from RAM to the end word, and the end word."""
        self.added(((), Role.LEAVE), 0)
        self.begin(((), Role.END))
        self.occupy(self.params.wait_cycles)

    def holds(self, cond: ir.Test) -> bool:
        """Evaluate a testable predicate in the open tick; a comparison that decrements does so."""
        test = atom.test_of(cond, self.names)
        if isinstance(test, step.Compare):
            return step.compare(self.tl, test)
        return step.level(self.tl, test.signal) == test.level

    def jump(self, place: Place, cond: Optional[ir.Test], taken: int, not_taken: int) -> bool:
        """A jump: unconditional when ``cond`` is None.  Whether it is taken."""
        self.begin(place)
        went = True if cond is None else self.holds(cond)
        self.occupy(taken if went else not_taken)
        return went

    # ---- statements -------------------------------------------------------------

    def block(self, stmts: ir.Block, path: ir.Path) -> None:
        for index, stmt in enumerate(stmts):
            here = path + (index,)
            if here in self.returns:
                self.added((self.returns[here].path, Role.RETURN), 2)
            if here in self.enters:
                self.added((here, Role.ENTER), 0)
            self.stmt(stmt, here)
        end = path + (len(stmts),)
        if end in self.returns:
            self.added((self.returns[end].path, Role.RETURN), 2)

    def stmt(self, stmt: ir.Stmt, path: ir.Path) -> None:
        if isinstance(stmt, ir.Tick):
            self.tick(stmt, path)
        elif isinstance(stmt, ir.Wait):
            self.wait(stmt, path)
        elif isinstance(stmt, ir.If):
            self.branch(stmt, path)
        elif isinstance(stmt, ir.Loop):
            self.loop(stmt, path)
        elif isinstance(stmt, (ir.Break, ir.Continue)):
            self.jump((path, Role.BREAK if isinstance(stmt, ir.Break) else Role.CONTINUE), None,
                      cycles.jump_cycles(self.params), cycles.jump_cycles(self.params))
            raise _Break() if isinstance(stmt, ir.Break) else _Continue()
        # the zero word statements do nothing at run time

    def tick(self, stmt: ir.Tick, path: ir.Path) -> None:
        self.begin((path, Role.STEP))
        todo = atom.step_of(stmt, self.names)
        if todo is not None:
            resumed = False
            while True:
                progress = step.apply(self.tl, todo, resumed)
                if progress is step.Progress.DONE:
                    break
                if progress is step.Progress.FAULT:
                    raise _Fault()
                self.tl.advance()
                resumed = True
        self.occupy(cycles.tick_cycles(stmt, self.channels, self.params).least)

    def wait(self, stmt: ir.Wait, path: ir.Path) -> None:
        self.begin((path, Role.STEP))
        signal, level = atom.wait_of(stmt, self.names)
        while step.level(self.tl, signal) != level:
            self.tl.advance()
        self.occupy(cycles.wait_cycles(stmt, self.params))

    def branch(self, stmt: ir.If, path: ir.Path) -> None:
        """The JMP of the ``if`` decides on the condition as written; which arm it falls through to is the form's."""
        form = rules.if_form(stmt)
        costs = cycles.if_cycles(stmt, self.params)
        self.begin((path, Role.TEST))
        arm = 0 if self.holds(stmt.cond) else 1
        self.occupy(costs.enter[arm])
        if form.jump is not None and arm == 0:
            raise _Break() if isinstance(form.jump, ir.Break) else _Continue()
        self.block(ir.blocks(stmt)[arm], path + (arm,))
        if arm == form.first and form.skip:
            self.jump((path, Role.SKIP), None, costs.leave[arm], costs.leave[arm])

    def loop(self, stmt: ir.Loop, path: ir.Path) -> None:
        costs = cycles.loop_cycles(stmt, self.params, wrapped=False)
        while True:
            try:
                self.block(stmt.body, path + (0,))
            except _Break:
                return
            except _Continue:
                pass
            else:
                if stmt.cond is None:
                    self.jump((path, Role.BACK), None, costs.back, costs.back)
                    continue
            if stmt.cond is not None and not self.jump((path, Role.WHILE), stmt.cond, costs.again, costs.leave):
                return

    # ---- the proc ---------------------------------------------------------------

    def run(self) -> Outcome:
        """Run the proc with the ending and repetition count from :func:`ptmc.kernel.rules.shape`."""
        form = rules.shape(self.proc)
        if form.ending is rules.Ending.WRAP:
            body, path = ir.stmt_at(self.proc.body, form.wrapped).body, form.wrapped + (0,)
        else:
            body, path = self.proc.body, ()
        rep = form.rep
        if self.where.ram:
            self.added(((), Role.ENTRY), 2)
        while True:
            try:
                self.block(body, path)
            except _Continue:
                # only the loop that wraps leaves its round this way: a jump to its head, no restart
                continue
            if self.where.ram:
                self.finish()
            elif form.ending is rules.Ending.MARKER:
                marker = ir.Tick((), 0, self.proc.end)
                self.begin(((), Role.END))
                self.occupy(cycles.tick_cycles(marker, self.channels, self.params).least)
            # the end address of the task: it stops when no repetition is left, else starts again
            if rep == 0:
                if self.evtauto:
                    self.tl.core.evt |= 1 << self.core
                    self.tl.log.events_set |= 1 << self.core
                self.tl.close()
                return Finished(self.tl.tick + 1)
            if rep != rules.REP_FOREVER:
                rep -= 1
            self.tl.advance(self.params.wrap_cycles)
            if self.where.ram:
                self.added(((), Role.ENTRY), 2)


def run(unit: ir.Unit, entry: EntryState, env: Environment, limit: int, params: Params = Params(), *,
        core: Optional[int] = None, evtauto: bool = False) -> RunResult:
    """Execute ``unit`` for at most ``limit`` ticks.

    The unit has to pass the checks of :func:`ptmc.pipeline.build`.  The
    trace records the ``pub reg`` bindings of the proc, in source order.

    :param core: the core the unit runs on, which names the event of
        ``evtauto``; by default the core of the instance, or 0 when it names none
    :param evtauto: ``IER.EVTAUTOn`` of the core
    :return: the trace and the outcome; places name the source operations, see the module
    """
    pub = [stmt.place for stmt in unit.proc.body if isinstance(stmt, ir.RegDecl) and stmt.pub]
    if core is None:
        core = unit.instance.core or 0
    tl = Timeline(entry, io_config(unit.proc), env, limit, params, pub)
    machine = _Interpreter(unit, tl, params, core, evtauto)
    try:
        outcome: Outcome = machine.run()
    except WindowClosed:
        outcome = Unfinished(limit)
    except _Fault:
        tl.close()
        outcome = Faulted(tl.tick, machine.place)
    except Unmodelled as stop:
        outcome = NotModelled(tl.tick, machine.place, stop.item, stop.what)
    return tl.result(outcome, machine.starts)
