# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""The type rules of a unit: time, ownership, write before read, and what one tick may do.

:func:`check` runs these rules on a unit that passed
:func:`ptmc.kernel.validate.check`, :func:`ptmc.kernel.rules.check` and
:func:`ptmc.kernel.atom.check`.  It returns the timing of the proc
(:class:`ptmc.kernel.timing.Timing`).

Besides :mod:`ptmc.kernel.timing` and :mod:`ptmc.kernel.registers`, three
rules look at one tick at a time:

* a tick that may stall (:func:`ptmc.kernel.cycles.stall`) has no single pin
  action: the pin changes only in the cycle the wait ends (P15), and when
  that cycle comes depends on when the CPU or the DMA moves the word, with no
  bound;
* no two output effects of a tick write the same channel, as the instance
  binds them: a shift out of ``n`` bits writes the first ``n`` channels of
  its group, a pin action its channel.  Which one the channel shows is open
  (P16);
* ``mem[a]`` with a constant address does not reach the PTM itself, its
  registers or a TCM window: the access would change the state the other
  rules reason about, or the instructions being executed.  An address taken
  from a register is not checked, and is the responsibility of the
  programmer.

One rule looks at the channel types: the emits through an output channel
shift one width, which divides its ``pop_every`` (:func:`ptmc.kernel.fifo.emits`).
"""

from __future__ import annotations

from typing import Dict
from typing import List
from typing import Tuple

from ..diag import Diagnostic
from ..diag import Note
from ..diag import PtmcError
from ..machine.chips import sf32lb57x as chip
from ..machine.params import Params
from . import cycles
from . import fifo
from . import ir
from . import registers
from . import timing


def _stalls_with_pins(tick: ir.Tick, channels: Dict[str, ir.Param]) -> List[Diagnostic]:
    stalled = cycles.stall(tick, channels)
    pins = [effect for effect in tick.effects if isinstance(effect, ir.PinAct)]
    if stalled is None or not pins:
        return []
    channel = channels[stalled.channel]
    queue = "IFIFO" if isinstance(channel, ir.ShiftIn) else "OFIFO"
    return [Diagnostic(
        "E0602", f"this tick can wait for the {queue} of `{channel.name}`, and its pin action takes effect only in "
        "the cycle the wait ends, which the CPU or the DMA decides (P15)", pins[0].loc,
        (Note("the tick can wait here", stalled.loc), Note(f"`{channel.name}` is declared with block = true",
                                                            channel.loc)),
        f"move the pin action to a tick next to this one, or declare `{channel.name}` with block = false")]


def _written(effect: ir.Effect, pins: Dict[str, Tuple[int, ...]]) -> Tuple[int, ...]:
    """Channels an output effect writes, as the instance binds them; a shift moves its whole group."""
    if isinstance(effect, ir.Emit):
        return pins[effect.group]
    if isinstance(effect, ir.PinAct):
        return (pins[effect.pin.param][effect.pin.index],)
    return ()


def _conflicts(tick: ir.Tick, unit: ir.Unit) -> List[Diagnostic]:
    pins = dict(unit.instance.pins)
    found = []
    seen: Dict[int, ir.Effect] = {}
    for effect in tick.effects:
        for channel in _written(effect, pins):
            if channel not in seen:
                seen[channel] = effect
                continue
            found.append(Diagnostic(
                "E0603", f"two effects of this tick write CH{channel}, and which one the channel shows is open (P16)",
                effect.loc, (Note(f"CH{channel} is also written here", seen[channel].loc),),
                "write the channel in one effect, or in two ticks"))
            break
    return found


def _protected(tick: ir.Tick) -> List[Diagnostic]:
    found = []
    for effect in tick.effects:
        if isinstance(effect, (ir.Load, ir.Store)) and effect.base is None and chip.is_ptm_addr(effect.offset):
            found.append(Diagnostic(
                "E0608", f"the address {effect.offset:#010x} belongs to the PTM itself", effect.loc,
                (Note(f"the PTM takes {chip.PTM_BASE:#010x}..{chip.PTM_BASE + chip.PTM_SIZE - 1:#010x}: its "
                      "registers and the TCM windows of its cores"),
                 Note("an access there changes registers, FIFOs or instructions the program does not see change")),
                "reach the PTM state through the instructions that name it"))
    return found


def check(unit: ir.Unit, params: Params = Params()) -> timing.Timing:
    """The timing of ``unit``, which has to satisfy every type rule.

    :param params: the answers to the open points of the machine model the
        cycles are counted with, as the instruction level interpreter takes them.
    :raises PtmcError: a rule does not hold; every finding is reported.
    """
    proc = unit.proc
    channels = {param.name: param for param in proc.params}
    found: List[Diagnostic] = []
    for _path, stmt in ir.walk(proc.body):
        if isinstance(stmt, ir.Tick):
            found += _stalls_with_pins(stmt, channels) + _conflicts(stmt, unit) + _protected(stmt)
    found += fifo.emits(proc)
    found += registers.analyse(proc, params)
    timed, late = timing.analyse(proc, params)
    found += late
    if found:
        raise PtmcError(found)
    return timed
