# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""A core and its environment, tick by tick.

The environment is everything a core meets and does not define: the pins, the
trigger sources, the CPU or DMA at the other end of the FIFOs, the other cores
(through the event flags) and the bus.  A run is a sequence of ticks of the
core clock ``hclk / (PSC + 1)``; the prescaler does not show in a trace that
is counted in ticks.

Every tick goes the same way (:class:`Timeline`):

1. the environment gives its :class:`Inputs` for the tick, and its FIFO
   accesses and event writes are applied;
2. the core samples and executes; a bus access is a request the environment
   answers within the tick;
3. the shift paths move words between their registers and FIFOs by
   themselves (:meth:`Timeline.transfer`);
4. the tick is published as a :class:`TickObs`.

Step 3 also runs once before tick 0, on the entry state.

What the environment can base its inputs for tick ``k`` on is the :class:`History`
it is handed: the ticks published before ``k``.  The record of tick ``k`` does
not exist yet when the inputs are asked for, so a word the core queues in tick
``k`` cannot decide a pin level of tick ``k``.  A bus reply may depend on the
address and the data of its own request, which the environment is given.

The bus of the environment is the rest of the chip.  An access of the core to
the PTM itself, or one that is not word aligned, is not modelled: the run
stops there and the environment is not asked (:meth:`Timeline.bus`).

Every input belongs to the environment, also one that mirrors what the PTM
does itself: a pin that reads back the level a channel drives, or one of the
trigger sources ``PTM1_EVTn``.  The model does not connect them; an
environment that wants them to follow the core does so from the history, one
tick late.

The observables of a run are its trace and its :data:`Outcome`.  Register
values are not observable, except the ones the caller names as exported; the
program counter never is.
"""

from __future__ import annotations

import abc
from collections.abc import Sequence as SequenceABC
from dataclasses import dataclass
from typing import Any
from typing import Callable
from typing import Iterable
from typing import List
from typing import Mapping
from typing import Optional
from typing import Sequence
from typing import Tuple
from typing import Union

from .chips import sf32lb57x as chip
from .isa import CHANNELS
from .isa import EVENTS
from .isa import Reg
from .params import Params
from .params import Unmodelled
from .state import Core
from .state import EntryState
from .state import IoConfig
from .state import MASK32
from .state import REG_WIDTH
from .state import ShiftChannel

#: Trigger sources ``TRIG0..TRIG127`` of WAIT.
TRIGGERS = 128
#: Pads ``PA00..PA79`` of WAIT.
PADS = 80


def _is_mask(value: Any, bits: int) -> bool:
    return type(value) is int and 0 <= value < (1 << bits)


def _is_word(value: Any) -> bool:
    return type(value) is int and 0 <= value <= MASK32


# ---- what crosses between the two sides ---------------------------------------


@dataclass(frozen=True)
class Inputs:
    """What the environment does in one tick, before the core samples and executes."""

    #: Level of CH0..CH15 as the core samples it in this tick, bit n for CH[n].
    pins: int = 0
    #: Level of the trigger sources, bit n for source n.  Bit 0 stays 0: source 0 always reads 0
    #: (docs/source/zh_CN/hal/ptm.md:190).
    triggers: int = 0
    #: Level of the pads PA00..PA79, bit n for PAnn.
    pads: int = 0
    #: Words the CPU or the DMA reads from the IFIFO.
    ififo_take: int = 0
    #: Words the CPU or the DMA writes to the OFIFO, in this order.
    ofifo_put: Tuple[int, ...] = ()
    #: Events the CPU clears, bit n for EVTn.
    clear_events: int = 0
    #: Events other cores set.
    set_events: int = 0

    def __post_init__(self) -> None:
        for name, bits in (("pins", CHANNELS), ("triggers", TRIGGERS), ("pads", PADS),
                           ("clear_events", EVENTS), ("set_events", EVENTS)):
            if not _is_mask(getattr(self, name), bits):
                raise ValueError(f"{name} = {getattr(self, name)!r}: expected a mask of {bits} bits")
        if self.triggers & 1:
            raise ValueError("trigger source 0 is not an input, it always reads 0")
        if type(self.ififo_take) is not int or self.ififo_take < 0:
            raise ValueError(f"ififo_take = {self.ififo_take!r}: expected a number of words")
        if type(self.ofifo_put) is not tuple or not all(_is_word(word) for word in self.ofifo_put):
            raise ValueError(f"ofifo_put = {self.ofifo_put!r}: expected a tuple of 32 bit words")


@dataclass(frozen=True)
class BusRequest:
    """Bus access of a core: a write of ``data`` to ``addr``, or a read when ``data`` is ``None``."""

    addr: int
    data: Optional[int] = None


@dataclass(frozen=True)
class BusReply:
    """Answer of the environment: the word read (ignored for a write), or a bus error."""

    data: int = 0
    error: bool = False

    def __post_init__(self) -> None:
        if not _is_word(self.data) or type(self.error) is not bool:
            raise ValueError(f"not a bus reply: data {self.data!r}, error {self.error!r}")


@dataclass(frozen=True)
class BusAccess:
    """A bus access as it shows in the trace."""

    addr: int
    write: bool
    #: The word written, or the word read; ``None`` for a read that ended in a bus error.
    data: Optional[int]
    error: bool


@dataclass(frozen=True)
class TickObs:
    """One tick of a trace."""

    tick: int
    inputs: Inputs  #: what the environment did in this tick
    do: int  #: output value of the channels after the tick, bit n for CH[n]
    doe: int  #: output enable of the channels after the tick
    events: int  #: event flags after the tick
    events_set: int  #: events the core set in this tick, by a SET of EVTS or by ending its task
    ififo_pushed: Optional[int]  #: word the core queued in the IFIFO
    ififo_dropped: Optional[int]  #: word the core lost to a full IFIFO (``ICRx.IOF``)
    ofifo_popped: Optional[int]  #: word the core took from the OFIFO
    ififo_taken: Tuple[int, ...]  #: what the IFIFO reads of the environment returned
    ififo_level: int  #: words in the IFIFO after the tick
    ofifo_level: int  #: words in the OFIFO after the tick
    bus: Optional[BusAccess]
    pub: Tuple[int, ...]  #: values of the exported registers after the tick, in the order of the run


class History(SequenceABC):
    """The ticks published so far: ``past[t]`` is tick ``t``.

    The length is fixed when the view is made, so a view an environment keeps
    does not grow into later ticks.
    """

    __slots__ = ("_ticks", "_length")

    def __init__(self, ticks: List[TickObs], length: int) -> None:
        self._ticks = ticks
        self._length = length

    def __len__(self) -> int:
        return self._length

    def __getitem__(self, index: Any) -> Any:
        if isinstance(index, slice):
            return tuple(self._ticks[i] for i in range(*index.indices(self._length)))
        tick = index + self._length if index < 0 else index
        if not 0 <= tick < self._length:
            raise IndexError(f"tick {index} is not among the {self._length} ticks published so far")
        return self._ticks[tick]


class Environment(abc.ABC):
    """What a run needs from its environment."""

    @abc.abstractmethod
    def inputs(self, tick: int, past: History) -> Inputs:
        """Inputs of ``tick``; ``past`` holds the ticks before it."""

    @abc.abstractmethod
    def bus(self, tick: int, request: BusRequest, past: History) -> BusReply:
        """Answer to a bus access the core makes in ``tick``.

        The address is a multiple of 4 and lies outside the PTM
        (:func:`ptmc.machine.chips.sf32lb57x.is_ptm_addr`): a run stops before
        it makes any other request.
        """


# ---- how a run ended ----------------------------------------------------------
# The tick an outcome names, with n the number of ticks in the trace:
#
#   Finished.tick     n      the first tick the core no longer occupies
#   Unfinished.ticks  n      the length of the observation window
#   NotModelled.tick  n      the tick the model could not complete; it is not published
#   Faulted.tick      n - 1  the tick of the access that failed, the last one of the trace


@dataclass(frozen=True)
class Finished:
    """The task ended.  ``tick`` is the first tick the core no longer occupies; the trace holds the ticks before it."""

    tick: int


@dataclass(frozen=True)
class Faulted:
    """A bus access failed and the core stopped.

    ``tick`` is the tick of the access, the last one of the trace.  ``at``
    says which memory operation it was, in the terms of the interpreter: the
    instruction level interpreter gives the address of the instruction.
    """

    tick: int
    at: Any


@dataclass(frozen=True)
class Unfinished:
    """The observation window of ``ticks`` ticks ended first: the core was still running or waiting."""

    ticks: int


@dataclass(frozen=True)
class NotModelled:
    """The run reached behaviour the model does not define (:class:`ptmc.machine.params.Unmodelled`).

    The trace holds the ticks before ``tick``; ``item`` is the P or U number.
    """

    tick: int
    at: Any
    item: str
    what: str


Outcome = Union[Finished, Faulted, Unfinished, NotModelled]


@dataclass(frozen=True)
class RunResult:
    """Trace and outcome of a run."""

    trace: Tuple[TickObs, ...]
    outcome: Outcome
    #: State the core is left in, as the entry state of a run that follows without a reset.
    #: Not an observable.  Its bit counts are those of the model, which only counts while the
    #: automatic transfer of a path is on (see the fixed readings of :mod:`ptmc.machine.params`).
    final: EntryState
    #: ``(tick, location)`` of every step the interpreter started, the location in its own terms.
    #: A debugging aid, not an observable.
    starts: Tuple[Tuple[int, Any], ...] = ()


# ---- the ticks of a run -------------------------------------------------------


def extra_shift(word: int, path: ShiftChannel, arithmetic: bool) -> int:
    """``word`` moved by ``extra_shift`` in the direction of the path (SVD, ``ICRx.ISHIFT`` / ``OCRx.OSHIFT``).

    ``arithmetic`` copies bit 31 into the bits a right shift frees (P19).
    """
    if not path.right:
        return (word << path.extra_shift) & MASK32
    if arithmetic and word & 0x80000000:
        word -= 1 << 32
    return (word >> path.extra_shift) & MASK32


class WindowClosed(Exception):
    """The observation window ended."""


class TickLog:
    """What the core did in the tick that is open; :mod:`ptmc.machine.step` fills it."""

    __slots__ = ("events_set", "ififo_pushed", "ififo_dropped", "ofifo_popped", "ififo_taken", "bus")

    def __init__(self) -> None:
        self.events_set = 0
        self.ififo_pushed: Optional[int] = None
        self.ififo_dropped: Optional[int] = None
        self.ofifo_popped: Optional[int] = None
        self.ififo_taken: List[int] = []
        self.bus: Optional[BusAccess] = None


class Timeline:
    """The ticks of one run.

    An interpreter moves from tick to tick with :meth:`advance` and applies
    effects to the tick that is open: ``core`` is the state, ``inputs`` what
    the environment did in this tick, ``log`` what the core does in it.  How
    many ticks a step takes is the business of the interpreter.

    No tick is open at first; the first :meth:`advance` opens tick 0.
    """

    def __init__(self, entry: EntryState, io: IoConfig, env: Environment, limit: int,
                 params: Params = Params(), pub: Sequence[Reg] = ()) -> None:
        """
        :param limit: ticks of the observation window; tick ``limit`` is never opened.
        :param pub: exported registers, among X .. YH; every tick records their values.
        """
        if type(limit) is not int or limit < 0:
            raise ValueError(f"limit = {limit!r}: expected a number of ticks")
        for name, words, depth in (("IFIFO", entry.ififo, io.ififo_depth), ("OFIFO", entry.ofifo, io.ofifo_depth)):
            if len(words) > depth:
                raise ValueError(f"the entry state holds {len(words)} words in an {name} of depth {depth}")
        for reg in pub:
            if reg not in REG_WIDTH:
                raise ValueError(f"{reg!r} is not a register that can be exported")
        self.core = Core.from_entry(entry)
        self.io = io
        self.params = params
        self.tick = -1
        self.inputs = Inputs()
        self.log = TickLog()
        self._env = env
        self._limit = limit
        self._pub = tuple(pub)
        self._trace: List[TickObs] = []
        self._open = False
        # Measured: a word the CPU writes between the load, which ends in a core reset, and the
        # start is in X before the start (``P20 1 word(s) before the start``, ``P20 2 word(s)
        # before the start``), on a core never started since the chip reset as well (``P20 cold,
        # loaded, never started, 1 word``).  A write before the OCR is written, the OFIFO not
        # enabled, is dropped (``P20 cold, CoreInit only, OCR not written, 1 word``); no entry
        # state describes that.  What this transfer logs belongs to no tick.
        self.transfer()
        self.log = TickLog()

    def advance(self, ticks: int = 1) -> None:
        """Publish the open tick and open the next one, ``ticks`` times.

        :raises WindowClosed: the next tick lies outside the observation window.
        :raises Unmodelled: the environment did something the model does not define.
        """
        for _ in range(ticks):
            self.close()
            if self.tick + 1 >= self._limit:
                raise WindowClosed()
            self.tick += 1
            self._begin()

    def close(self) -> None:
        """Publish the open tick without opening another one."""
        if not self._open:
            return
        self.transfer()
        core, log = self.core, self.log
        self._trace.append(TickObs(
            tick=self.tick, inputs=self.inputs, do=core.do, doe=core.doe,
            events=core.evt, events_set=log.events_set,
            ififo_pushed=log.ififo_pushed, ififo_dropped=log.ififo_dropped,
            ofifo_popped=log.ofifo_popped, ififo_taken=tuple(log.ififo_taken),
            ififo_level=len(core.ififo), ofifo_level=len(core.ofifo),
            bus=log.bus, pub=tuple(core.read(reg) for reg in self._pub),
        ))
        self._open = False

    def transfer(self) -> None:
        """The automatic transfers of the two shift paths, after what the core did in the tick.

        Both are level conditions, not effects of an instruction (P20, P21,
        see the fixed readings of :mod:`ptmc.machine.params`):

        * input, ``IAUTO``: while the count of input bits has reached the
          threshold and the IFIFO has room, Y is pushed with the extra shift
          and the count cleared (SVD, ``ICRx.ILIMIT`` / ``ICRx.ISHIFT``).  On a
          full IFIFO the word stays in Y;
        * output, ``OAUTO``: while no output bit is left and the OFIFO holds a
          word, the word is popped into X with the extra shift and the count
          set to the threshold (SVD, ``OCRx.OLIMIT`` / ``OCRx.OSHIFT``).

        :raises Unmodelled: a SET already moved a word through the same FIFO in this tick.
        """
        core, io, log = self.core, self.io, self.log
        arithmetic = self.params.extra_right_shift_arithmetic
        inp, out = io.inp, io.out
        if inp.auto and inp.fifo and core.y_cnt >= inp.threshold and len(core.ififo) < io.ififo_depth:
            if log.ififo_pushed is not None:
                raise Unmodelled("U3", "a SET and the automatic push both queue a word in the IFIFO in one tick")
            word = extra_shift(core.y, inp, arithmetic)
            core.ififo.append(word)
            log.ififo_pushed = word
            core.y_cnt = 0
        if out.auto and out.fifo and core.x_cnt == 0 and core.ofifo:
            if log.ofifo_popped is not None:
                raise Unmodelled("U3", "a SET and the automatic pop both take a word from the OFIFO in one tick")
            word = core.ofifo.pop(0)
            log.ofifo_popped = word
            core.x = extra_shift(word, out, arithmetic)
            core.x_cnt = out.threshold

    def bus(self, request: BusRequest) -> BusReply:
        """Bus access of the core in the open tick.

        :raises Unmodelled: the address is not word aligned, or it belongs to
            the PTM itself; the environment is not asked and the tick records
            no access.
        """
        if self.log.bus is not None:
            raise RuntimeError("a core makes one bus access per tick")
        if request.addr % 4:
            raise Unmodelled("U7", f"bus access at {request.addr:#010x}")
        if chip.is_ptm_addr(request.addr):
            raise Unmodelled("P8", f"bus access at {request.addr:#010x}, an address of the PTM itself")
        reply = self._env.bus(self.tick, request, self._past())
        if not isinstance(reply, BusReply):
            raise TypeError(f"the environment answered a bus access with {reply!r}")
        write = request.data is not None
        data = request.data if write else (None if reply.error else reply.data)
        self.log.bus = BusAccess(request.addr, write, data, reply.error)
        return reply

    def result(self, outcome: Outcome, starts: Iterable[Tuple[int, Any]] = ()) -> RunResult:
        """Result of the run.  A tick that is still open is not part of the trace."""
        return RunResult(tuple(self._trace), outcome, self.core.snapshot(), tuple(starts))

    def _past(self) -> History:
        return History(self._trace, len(self._trace))

    def _begin(self) -> None:
        inputs = self._env.inputs(self.tick, self._past())
        if not isinstance(inputs, Inputs):
            raise TypeError(f"the environment gave {inputs!r} as the inputs of tick {self.tick}")
        self.inputs = inputs
        self.log = TickLog()
        self._open = True
        core = self.core
        if inputs.set_events & inputs.clear_events:
            raise Unmodelled("P17", f"events {inputs.set_events & inputs.clear_events:#06x} set and cleared at once")
        core.evt = (core.evt & ~inputs.clear_events) | inputs.set_events
        if inputs.ififo_take and not self.io.inp.fifo:
            raise Unmodelled("U3", "the environment reads the IFIFO, which is not enabled")
        for _ in range(inputs.ififo_take):
            # SVD, IFIFOn.DAT: "Read this entry to pop IFIFO. Return 0 if IFIFO empty."
            self.log.ififo_taken.append(core.ififo.pop(0) if core.ififo else 0)
        if inputs.ofifo_put and not self.io.out.fifo:
            raise Unmodelled("U3", "the environment writes the OFIFO, which is not enabled")
        for word in inputs.ofifo_put:
            if len(core.ofifo) >= self.io.ofifo_depth:
                # docs/source/zh_CN/hal/ptm.md:213: writing a full FIFO has no defined behaviour
                raise Unmodelled("U4", f"the environment writes {word:#010x} to the full OFIFO")
            core.ofifo.append(word)


# ---- an environment that follows a script -------------------------------------

#: A level per tick: one mask for all ticks, a function of the tick, or a sequence indexed by the
#: tick whose last element also stands for the ticks after it.
Wave = Union[int, Callable[[int], int], Sequence[int]]


def _wave(wave: Wave, tick: int) -> int:
    if callable(wave):
        return wave(tick)
    if isinstance(wave, int):
        return wave
    return wave[min(tick, len(wave) - 1)]


class ScriptedEnv(Environment):
    """Environment that does what it was told for each tick, whatever the core does.

    The memory behind the bus is the only thing that depends on the run: a
    read returns the last word the core stored at the address, or else the
    initial content, or else 0.  It is looked up in the history of the run, so
    the object keeps no state and can serve any number of runs.
    """

    def __init__(self, *, pins: Wave = 0, triggers: Wave = 0, pads: Wave = 0,
                 ififo_take: Optional[Mapping[int, int]] = None,
                 ofifo_put: Optional[Mapping[int, Sequence[int]]] = None,
                 clear_events: Optional[Mapping[int, int]] = None,
                 set_events: Optional[Mapping[int, int]] = None,
                 memory: Optional[Mapping[int, int]] = None,
                 bus_errors: Iterable[int] = ()) -> None:
        """
        :param ififo_take: tick -> number of words read from the IFIFO in that tick
        :param ofifo_put: tick -> words written to the OFIFO in that tick
        :param clear_events: tick -> events the CPU clears in that tick
        :param set_events: tick -> events other cores set in that tick
        :param memory: address -> word, the initial content of the memory
        :param bus_errors: addresses that answer a read or a write with a bus error
        """
        self._pins = pins
        self._triggers = triggers
        self._pads = pads
        self._ififo_take = dict(ififo_take or {})
        self._ofifo_put = {tick: tuple(words) for tick, words in (ofifo_put or {}).items()}
        self._clear_events = dict(clear_events or {})
        self._set_events = dict(set_events or {})
        self._memory = dict(memory or {})
        self._bus_errors = frozenset(bus_errors)

    def inputs(self, tick: int, past: History) -> Inputs:
        return Inputs(
            pins=_wave(self._pins, tick), triggers=_wave(self._triggers, tick), pads=_wave(self._pads, tick),
            ififo_take=self._ififo_take.get(tick, 0), ofifo_put=self._ofifo_put.get(tick, ()),
            clear_events=self._clear_events.get(tick, 0), set_events=self._set_events.get(tick, 0),
        )

    def bus(self, tick: int, request: BusRequest, past: History) -> BusReply:
        if request.addr in self._bus_errors:
            return BusReply(error=True)
        if request.data is not None:
            return BusReply()
        for obs in reversed(past):
            access = obs.bus
            if access is not None and access.write and not access.error and access.addr == request.addr:
                return BusReply(access.data)
        return BusReply(self._memory.get(request.addr, 0))
