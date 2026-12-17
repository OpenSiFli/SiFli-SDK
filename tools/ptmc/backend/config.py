# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""The configuration of a core, derived from a unit.

``CCR``: ``PSC`` is declared by the proc, ``REP`` and ``END0`` follow from
how the proc ends (:func:`ptmc.kernel.rules.shape`), ``END1`` is not used.

``ICR`` / ``OCR``: the type of the :class:`~ptmc.kernel.ir.ShiftIn` /
:class:`~ptmc.kernel.ir.ShiftOut` parameter of the proc gives the FIFO
enable, the direction, the blocking, the threshold and the extra shift;
without such a parameter the register is 0.  The automatic transfer
(:func:`transfers`) is on for an input channel, and for an output channel
the proc emits through.

``IBASE`` / ``OBASE`` are solved from the pin bindings (:func:`bases`).  A
core numbers its inputs from the base, ``IN[n] = CH[(n + IBASE) % 16]``,
and a shift of ``k`` bits moves ``IN[0..k-1]`` (SVD, ``ICRx.IBASE``).  So the
pins of a group that is shifted have to follow one another from the base,
and every group shifted through one path has to start at the same channel.
A proc that shifts nothing leaves the base 0.  Pins that are only waited
for, tested or driven one at a time do not constrain it: any channel has a
number.

A field the program does not use is 0.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict
from typing import Mapping
from typing import Optional
from typing import Tuple
from typing import Type
from typing import Union

from ..diag import Note
from ..diag import error
from ..kernel import atom
from ..kernel import ir
from ..kernel import place
from ..kernel import rules
from ..machine import isa
from ..machine import state
from ..machine.chips import sf32lb57x as chip

#: Configuration fields of ``ICR`` and of ``OCR``, without the ``I`` / ``O`` they start with.
_PATH_FIELDS = ("FIFO", "AUTO", "RSH", "BLOCK", "BASE", "SHIFT", "LIMIT")


@dataclass(frozen=True)
class Bases:
    """Channel of core input 0 and of core output 0."""

    ibase: int
    obase: int


def _channels(channels: Tuple[int, ...]) -> str:
    return ", ".join(f"CH{channel}" for channel in channels)


def _base(unit: ir.Unit, names: atom.Scope, shift: Type[Union[ir.Sample, ir.Emit]], field: str) -> int:
    first: Optional[Union[ir.Sample, ir.Emit]] = None
    for _path, stmt in ir.walk(unit.proc.body):
        for effect in stmt.effects if isinstance(stmt, ir.Tick) else ():
            if not isinstance(effect, shift):
                continue
            channels = names.pins[effect.group]
            if any(channel != (channels[0] + pin) % isa.CHANNELS for pin, channel in enumerate(channels)):
                raise error(
                    "E0501", f"`{unit.instance.name}` binds `{effect.group}` to {_channels(channels)}, and a shift "
                    f"moves channels that follow one another: pin n is CH[({field} + n) % {isa.CHANNELS}]",
                    unit.instance.loc, notes=[Note(f"`{effect.group}` is shifted here", effect.loc)],
                    hint="bind the group to consecutive channels, pin 0 first")
            if first is None:
                first = effect
            elif names.pins[first.group][0] != channels[0]:
                raise error(
                    "E0501", f"`{unit.instance.name}` starts `{first.group}` at CH{names.pins[first.group][0]} and "
                    f"`{effect.group}` at CH{channels[0]}, and both are shifted: a core has one {field}",
                    unit.instance.loc,
                    notes=[Note(f"`{first.group}` is shifted here", first.loc),
                           Note(f"`{effect.group}` is shifted here", effect.loc)],
                    hint="bind pin 0 of both groups to the same channel")
    return 0 if first is None else names.pins[first.group][0]


def _emits_and_pops(unit: ir.Unit, channel: ir.ShiftOut) -> Tuple[Optional[ir.Emit], Optional[ir.RegUpdate]]:
    """The first ``emit()`` through ``channel`` and the first read of its FIFO, in source order."""
    emit: Optional[ir.Emit] = None
    pop: Optional[ir.RegUpdate] = None
    for _path, stmt in ir.walk(unit.proc.body):
        for effect in stmt.effects if isinstance(stmt, ir.Tick) else ():
            if emit is None and isinstance(effect, ir.Emit) and effect.channel == channel.name:
                emit = effect
            if pop is None and isinstance(effect, ir.RegUpdate) and effect.src == ir.Fifo(channel.name):
                pop = effect
    return emit, pop


def transfers(unit: ir.Unit) -> Tuple[bool, bool]:
    """``IAUTO`` and ``OAUTO`` of the core ``unit`` runs on.

    The automatic pop takes a word into X whenever no output bit is left and
    the OFIFO holds one, whatever the program does (P20, see
    :mod:`ptmc.machine.params`).  So ``OAUTO`` is set only for an output
    channel the proc emits through, and such a proc cannot read the FIFO of
    that channel itself.  The automatic push needs a count of input bits that
    has reached the threshold, and only a sample counts (P21), so ``IAUTO`` is
    set for every input channel: a proc that only writes ``rx.fifo`` never
    pushes by itself.

    :raises PtmcError: the proc emits through an output channel and reads its FIFO.
    """
    proc = unit.proc
    inp = next((param for param in proc.params if isinstance(param, ir.ShiftIn)), None)
    out = next((param for param in proc.params if isinstance(param, ir.ShiftOut)), None)
    emit, pop = _emits_and_pops(unit, out) if out is not None else (None, None)
    if emit is not None and pop is not None:
        raise error(
            "E0504", f"`{proc.name}` reads `{out.name}.fifo` and emits through `{out.name}`: the automatic pop "
            "of the emits takes every word into X as soon as no output bit is left, before the program can "
            "read it", pop.loc, notes=[Note(f"`{out.name}` is emitted through here", emit.loc)],
            hint=f"take the words of `{out.name}` with emit() only, or split the proc in two, instanced on two "
                 "cores: one that reads its words through `.fifo` and one that emits; each core has an OFIFO of "
                 "its own")
    return inp is not None, emit is not None


def bases(unit: ir.Unit, names: atom.Scope) -> Bases:
    """``IBASE`` and ``OBASE`` for the pin bindings of ``unit``.

    :raises PtmcError: no base makes every shifted group what the shift moves.
    """
    return Bases(_base(unit, names, ir.Sample, "IBASE"), _base(unit, names, ir.Emit, "OBASE"))


@dataclass(frozen=True)
class Config:
    """Value of every configuration field of ``CCR``, ``ICR`` and ``OCR``, by the name the chip gives it."""

    ccr: Mapping[str, int]
    icr: Mapping[str, int]
    ocr: Mapping[str, int]

    @property
    def ccr_value(self) -> int:
        return _pack(self.ccr, chip.CCR)

    @property
    def icr_value(self) -> int:
        return _pack(self.icr, chip.ICR)

    @property
    def ocr_value(self) -> int:
        return _pack(self.ocr, chip.OCR)


def _pack(fields: Mapping[str, int], table: Dict[str, chip.BitField]) -> int:
    value = 0
    for name, bits in fields.items():
        if not 0 <= bits < (1 << table[name].width):
            raise ValueError(f"{name} = {bits} does not fit its {table[name].width} bits")
        value |= bits << table[name].lo
    return value


def _path(side: str, param: Optional[Union[ir.ShiftIn, ir.ShiftOut]], auto: bool, every: int,
          base: int) -> Dict[str, int]:
    """Fields of ``ICR`` (``side`` "I") or ``OCR`` ("O") for the shift channel of the proc, if it has one."""
    if param is None:
        return {side + name: 0 for name in _PATH_FIELDS}
    return {
        side + "FIFO": 1,
        side + "AUTO": int(auto),
        side + "RSH": int(param.right),
        side + "BLOCK": int(param.block),
        side + "BASE": base,
        side + "SHIFT": param.extra_shift,
        # SVD, ICRx.ILIMIT / OCRx.OLIMIT: the 5 bit field holds 32 as 0
        side + "LIMIT": every % state.MAX_THRESHOLD,
    }


def derive(unit: ir.Unit, form: rules.Shape, base: Bases, where: Optional[place.Placement] = None) -> Config:
    """The configuration of the core ``unit`` runs on.

    ``REP`` and ``END0`` are those of ``where`` when it is given, of ``form`` otherwise: the end word of a
    proc in RAM is in the TCM (:mod:`ptmc.kernel.place`).

    :raises PtmcError: see :func:`transfers`.
    """
    proc = unit.proc
    inp = next((param for param in proc.params if isinstance(param, ir.ShiftIn)), None)
    out = next((param for param in proc.params if isinstance(param, ir.ShiftOut)), None)
    iauto, oauto = transfers(unit)
    return Config(
        {"PSC": proc.psc, "REP": form.rep, "END0": form.end0 if where is None else where.end0, "END1": 0},
        _path("I", inp, iauto, inp.push_every if inp else 0, base.ibase),
        _path("O", out, oauto, out.pop_every if out else 0, base.obase),
    )
