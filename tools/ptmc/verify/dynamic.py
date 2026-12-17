# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Dynamic checks run the two interpreters side by side.

The source interpreter (:mod:`ptmc.kernel.interp`) runs the unit.
The instruction interpreter (:mod:`ptmc.machine.interp`) runs the image
with the same entry state and environment.  They have to give
the same trace, tick by tick, and the same outcome.  An outcome that names
where it happened names an address on one side and a source operation on the
other; the address is taken back to its operation through the table of the
structure check.  So is the instruction started in every tick: it has to be
the operation the source starts in that tick.

The words of a proc in RAM run as the load leaves them: the buffer at
:data:`RAM_BASE`, and the TCM with its address filled in
(:func:`patched`).  An address of the buffer is taken back
to the address of the structure check, which counts the words of the buffer
after those of the TCM.

:func:`scenarios` generates the environments and entry states a build checks
with.  Between them they let a program end, stop on a bus error and wait for
ever, and they start from exported registers, a shift register and a count
of bits that are not 0.  Random registers almost never equal each other or a
constant, which is where a comparison decides; :func:`edges` adds entry
states where they do.
"""

from __future__ import annotations

import dataclasses
import random
from dataclasses import dataclass
from typing import Any
from typing import Dict
from typing import List
from typing import Optional
from typing import Tuple

from ..diag import TranslationError
from ..kernel import interp as source_interp
from ..kernel import ir
from ..machine import interp as machine_interp
from ..machine.chips import sf32lb57x as chip
from ..machine.env import BusReply
from ..machine.env import BusRequest
from ..machine.env import Environment
from ..machine.env import Faulted
from ..machine.env import History
from ..machine.env import Inputs
from ..machine.env import NotModelled
from ..machine.env import PADS
from ..machine.env import RunResult
from ..machine.env import TRIGGERS
from ..machine.isa import CHANNELS
from ..machine.isa import EVENTS
from ..machine.isa import Op
from ..machine.params import Params
from ..machine.state import EntryState
from ..machine.state import MAX_THRESHOLD
from .structure import Correspondence

#: Ticks a generated scenario observes.
LIMIT = 160
#: Scenarios a build checks with when the dynamic check is on, besides :func:`edges`.
COUNT = 6
#: Constants of comparisons :func:`edges` starts registers at, with the values next to each.
EDGE_CONSTANTS = 3
_KINDS = ("quiet", "busy", "faulty", "high", "busy", "busy")
#: Where the buffer of a proc in RAM is put for the run: a word of HPSYS RAM that is not its first, so the
#: halves of its address are both other than 0.
RAM_BASE = chip.HPSYS_RAM0_BASE + 0x1234


@dataclass(frozen=True)
class Scenario:
    """An entry state and an environment to run both interpreters in."""

    what: str
    entry: EntryState
    env: Environment
    limit: int = LIMIT


def patched(image: Any, base: int) -> Tuple[int, ...]:
    """The words of the TCM of ``image`` as the load leaves them with the buffer at ``base``.

    The halves of ``base + 4 * target`` of every patch go into the immediate of its SET, which the layout
    leaves 0.
    """
    words = list(image.words)
    for patch in image.patches:
        address = (base + 4 * patch.target) & 0xFFFFFFFF
        words[patch.address] |= (address >> 16) if patch.high else address & 0xFFFF
    return tuple(words)


def _fail(item: str, where: str, expected: object, actual: object) -> TranslationError:
    return TranslationError("dynamic", item, where, expected, actual)


def compare(image: Any, unit: ir.Unit, correspondence: Correspondence, scenario: Scenario,
            params: Params = Params(), evtauto: bool = False) -> Tuple[RunResult, RunResult]:
    """Run ``unit`` and ``image`` in ``scenario``; the results of the source and of the words.

    :raises TranslationError: the traces, the outcomes or the operations started differ
    """
    config = image.config
    tcm = patched(image, RAM_BASE)
    words = machine_interp.run(tcm, config.ccr_value, config.icr_value, config.ocr_value, scenario.entry,
                               scenario.env, scenario.limit, params, core=image.core or 0, evtauto=evtauto,
                               pub=[place for _name, place in image.pub], ram=image.ram, ram_base=RAM_BASE)
    source = source_interp.run(unit, scenario.entry, scenario.env, scenario.limit, params, evtauto=evtauto)
    operations = correspondence.operations

    def operation(address: Any) -> Any:
        if image.ram and address >= RAM_BASE and (address - RAM_BASE) % 4 == 0:
            address = len(tcm) + (address - RAM_BASE) // 4
        elif address >= len(tcm):
            return f"address {address:#x}"
        return operations[address] if 0 <= address < len(operations) else f"address {address}"

    for tick, (mine, theirs) in enumerate(zip(source.trace, words.trace)):
        if mine != theirs:
            names = [item.name for item in dataclasses.fields(mine) if getattr(mine, item.name) !=
                     getattr(theirs, item.name)]
            raise _fail("trace", f"tick {tick} of {scenario.what}",
                        {name: getattr(mine, name) for name in names}, {name: getattr(theirs, name) for name in names})
    if len(source.trace) != len(words.trace):
        raise _fail("trace", scenario.what, f"{len(source.trace)} ticks", len(words.trace))
    outcome = words.outcome
    if isinstance(outcome, (Faulted, NotModelled)):
        outcome = dataclasses.replace(outcome, at=operation(outcome.at))
    if outcome != source.outcome:
        raise _fail("outcome", scenario.what, source.outcome, outcome)
    started = tuple((tick, operation(address)) for tick, address in words.starts)
    if started != source.starts:
        tick, mine, theirs = next((index, mine, theirs) for index, (mine, theirs)
                                  in enumerate(zip(source.starts + ((None, None),), started + ((None, None),)))
                                  if mine != theirs)
        raise _fail("starts", f"operation {tick} of {scenario.what}", mine, theirs)
    return source, words


# ---- generated scenarios ------------------------------------------------------


class _Env(Environment):
    """Levels held for a few ticks, FIFO traffic within what the FIFOs hold, events, a memory behind the bus.

    It depends on the run only through the history it is handed, so it serves
    any number of runs alike.
    """

    def __init__(self, rng: random.Random, kind: str, limit: int, ififo: bool, ofifo_depth: int,
                 ofifo_entry: int) -> None:
        self.ififo = ififo
        self.ofifo_depth = ofifo_depth
        self.ofifo_entry = ofifo_entry
        self.errors = kind == "faulty"
        self.salt = rng.getrandbits(32)
        self.takes: Dict[int, int] = {}
        self.puts: Dict[int, Tuple[int, ...]] = {}
        self.sets: Dict[int, int] = {}
        self.clears: Dict[int, int] = {}
        if kind == "quiet":
            self.pins = self.triggers = self.pads = [0]
            return
        if kind == "high":
            self.pins, self.triggers, self.pads = [(1 << CHANNELS) - 1], [(1 << TRIGGERS) - 2], [(1 << PADS) - 1]
            self.takes = {tick: 1 for tick in range(limit)}
            self.puts = {tick: (rng.getrandbits(32),) for tick in range(limit)}
            return

        def held(bits: int) -> List[int]:
            levels: List[int] = []
            while len(levels) < limit:
                levels += [rng.getrandbits(bits)] * rng.randrange(1, 10)
            return levels[:limit]

        self.pins = held(CHANNELS)
        self.triggers = [level & ~1 for level in held(TRIGGERS)]
        self.pads = held(PADS)
        for tick in range(limit):
            if rng.random() < 0.3:
                self.takes[tick] = 1
            if rng.random() < 0.15:
                self.puts[tick] = (rng.getrandbits(32),)
            if rng.random() < 0.1:
                self.sets[tick] = rng.getrandbits(EVENTS)
            if rng.random() < 0.1:
                self.clears[tick] = rng.getrandbits(EVENTS) & ~self.sets.get(tick, 0)

    @staticmethod
    def _at(levels: List[int], tick: int) -> int:
        return levels[min(tick, len(levels) - 1)]

    def inputs(self, tick: int, past: History) -> Inputs:
        # a word written to a full OFIFO is not modelled (U4): the level after the tick before tells the room
        level = past[-1].ofifo_level if len(past) else self.ofifo_entry
        return Inputs(
            pins=self._at(self.pins, tick), triggers=self._at(self.triggers, tick), pads=self._at(self.pads, tick),
            ififo_take=self.takes.get(tick, 0) if self.ififo else 0,
            ofifo_put=self.puts.get(tick, ()) if level < self.ofifo_depth else (),
            clear_events=self.clears.get(tick, 0), set_events=self.sets.get(tick, 0))

    def bus(self, tick: int, request: BusRequest, past: History) -> BusReply:
        if self.errors:
            return BusReply(error=True)
        if request.data is not None:
            return BusReply()
        for obs in reversed(past):
            access = obs.bus
            if access is not None and access.write and not access.error and access.addr == request.addr:
                return BusReply(access.data)
        return BusReply((request.addr * 0x9E3779B1 ^ self.salt) & 0xFFFFFFFF)


def _entry(rng: random.Random, inp: Optional[ir.ShiftIn], out: Optional[ir.ShiftOut], depth: int,
           emitted: Optional[int]) -> EntryState:
    def register() -> int:
        # mostly a word aligned address below the peripherals, which a bus access through X or Y can
        # use; otherwise an odd value, whose access the model does not define (U7)
        return rng.randrange(0x20000000, 0x40000000, 4) if rng.random() < 0.75 else rng.getrandbits(32) | 1

    # the counts a run can leave: 0 and the multiples of the one width every emit shifts, up to the
    # pop (E0505); another count is no state of the program, and an emit from it is not modelled (U5)
    left = [0]
    if out is not None and emitted:
        left += list(range(emitted, out.pop_every + 1, emitted))
    return EntryState(
        x=register(), y=register(), a=rng.getrandbits(16) | 1, b=rng.getrandbits(16),
        y_cnt=rng.choice((8, 24, rng.randrange(1, MAX_THRESHOLD + 1))) if rng.random() < 0.8 else 0,
        x_cnt=rng.choice(left) if out is not None else rng.randrange(MAX_THRESHOLD + 1),
        ififo=tuple(rng.getrandbits(32) for _ in range(rng.randrange(depth + 1))) if inp is not None else (),
        ofifo=tuple(rng.getrandbits(32) for _ in range(rng.randrange(depth + 1))) if out is not None else (),
        events=rng.getrandbits(EVENTS), do=rng.getrandbits(CHANNELS), doe=rng.getrandbits(CHANNELS))


def scenarios(unit: ir.Unit, seed: int = 0, count: int = COUNT, limit: int = LIMIT) -> Tuple[Scenario, ...]:
    """``count`` scenarios for ``unit``, the same ones for the same seed.

    They take turns: inputs that stay 0 with no FIFO traffic, random inputs
    and traffic, the same with every bus access failing, and inputs that stay
    1 with the FIFOs served every tick.  Every entry state has registers that
    are not 0, and most have input bits counted already.
    """
    rng = random.Random(seed)
    proc = unit.proc
    inp = next((param for param in proc.params if isinstance(param, ir.ShiftIn)), None)
    out = next((param for param in proc.params if isinstance(param, ir.ShiftOut)), None)
    depth = chip.fifo_depth(inp is not None and out is not None)
    widths = {param.name: param.width for param in proc.params if isinstance(param, ir.Out)}
    emitted = next((widths[effect.group] for _path, stmt in ir.walk(proc.body) if isinstance(stmt, ir.Tick)
                    for effect in stmt.effects if isinstance(effect, ir.Emit)), None)
    made = []
    for number in range(count):
        kind = _KINDS[number % len(_KINDS)]
        entry = _entry(rng, inp, out, depth, emitted)
        env = _Env(rng, kind, limit, inp is not None, depth if out is not None else 0, len(entry.ofifo))
        made.append(Scenario(f"scenario {number} ({kind})", entry, env, limit))
    return tuple(made)


def compared(proc: ir.Proc) -> Tuple[int, ...]:
    """The constants the comparisons of ``proc`` compare with, in the order they first come.

    ``ZERO`` is 0; a register is the value a SET from ``ZERO`` last gave it in the order of the statements,
    one from two SETs when they gave it its two halves.  Another register gives none.
    """
    known: Dict[str, Dict[Optional[bool], int]] = {}
    found: Dict[int, None] = {}
    for _path, stmt in ir.walk(proc.body):
        if isinstance(stmt, ir.Tick):
            for effect in stmt.effects:
                if not isinstance(effect, ir.RegUpdate) or not isinstance(effect.dst, (ir.Named, ir.Half)):
                    continue
                name = effect.dst.name
                if effect.src is not ir.Const.ZERO or effect.op is not Op.ADD:
                    known.pop(name, None)
                elif isinstance(effect.dst, ir.Named):
                    known[name] = {None: effect.imm}
                else:
                    halves = {high: value for high, value in known.get(name, {}).items() if high is not None}
                    known[name] = {**halves, effect.dst.high: effect.imm}
        elif isinstance(stmt, (ir.If, ir.Loop)) and isinstance(stmt.cond, ir.Compare):
            rhs = stmt.cond.rhs
            if rhs is ir.Const.ZERO:
                found[0] = None
                continue
            values = known.get(rhs.name, {}) if isinstance(rhs, ir.Named) else {}
            if None in values:
                found[values[None]] = None
            elif len(values) == 2:
                found[values[True] << 16 | values[False]] = None
    return tuple(found)


def edges(unit: ir.Unit, seed: int = 0, limit: int = LIMIT) -> Tuple[Scenario, ...]:
    """Scenarios whose entry registers sit where comparisons decide, the same ones for the same seed.

    In the first, X, Y, A and B hold one value; in the others they hold one of the first
    :data:`EDGE_CONSTANTS` constants of :func:`compared`, or the value just below or just above it.  The
    rest of the entry state and the environment are generated as the random inputs of :func:`scenarios`.
    """
    rng = random.Random(seed ^ 0x5EED)
    proc = unit.proc
    inp = next((param for param in proc.params if isinstance(param, ir.ShiftIn)), None)
    out = next((param for param in proc.params if isinstance(param, ir.ShiftOut)), None)
    depth = chip.fifo_depth(inp is not None and out is not None)
    widths = {param.name: param.width for param in proc.params if isinstance(param, ir.Out)}
    emitted = next((widths[effect.group] for _path, stmt in ir.walk(proc.body) if isinstance(stmt, ir.Tick)
                    for effect in stmt.effects if isinstance(effect, ir.Emit)), None)
    values: Dict[int, None] = {rng.getrandbits(16): None}
    for constant in compared(proc)[:EDGE_CONSTANTS]:
        values.update({(constant + step) & 0xFFFFFFFF: None for step in (-1, 0, 1)})
    made = []
    for number, value in enumerate(values):
        entry = dataclasses.replace(_entry(rng, inp, out, depth, emitted), x=value, y=value, a=value & 0xFFFF,
                                    b=value & 0xFFFF)
        env = _Env(rng, "busy", limit, inp is not None, depth if out is not None else 0, len(entry.ofifo))
        made.append(Scenario(f"edge {number} (registers at {value:#x})", entry, env, limit))
    return tuple(made)


def check(image: Any, unit: ir.Unit, correspondence: Correspondence, params: Params = Params(),
          seed: int = 0, count: int = COUNT) -> None:
    """Compare the two interpreters on the generated scenarios and on :func:`edges`.

    :raises TranslationError: they differ in one of them
    """
    for scenario in scenarios(unit, seed, count) + edges(unit, seed):
        compare(image, unit, correspondence, scenario, params)
