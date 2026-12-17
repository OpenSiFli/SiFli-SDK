# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Configuration check: ``CCR``, ``ICR`` and ``OCR`` of an image, its pin operands, its FIFO words and its exports.

The check reads the configuration from the image's register values.
It derives each expected field from the proc, its instance and its channel
types.  Unused fields, including status bits, must be 0.

* ``CCR``: ``PSC`` is declared by the proc, ``REP`` and ``END0`` follow from
  how the proc ends (:func:`ptmc.kernel.rules.shape`) and, for a proc in RAM,
  where its end word is (:mod:`ptmc.kernel.place`); ``END1`` is 0 in v1.
* ``ICR`` / ``OCR``: a ``ShiftIn`` / ``ShiftOut`` parameter turns on its FIFO,
  and its type gives the direction, the blocking, the threshold (32 held as
  0, SVD ``ICRx.ILIMIT``) and the extra shift.  The automatic transfer is on
  for the input channel, and for the output channel only when the proc emits
  through it: the automatic pop moves a word into X whenever no output bit is
  left (P20), so with it on a FIFO the proc reads itself loses its words.  The
  base is the channel the instance binds to pin 0 of the groups the proc
  shifts, 0 when it shifts none.
* Pins: every channel an instruction names
  (:class:`~ptmc.verify.structure.PinUse`), numbered from the bases of the
  image, is the channel the instance binds there.
* FIFO words: each bit of a complete window is shifted in on its own by the
  machine model, configured with the ``ICR`` of the image; where it lands in
  the word pushed has to be where the channel type puts it
  (:func:`ptmc.kernel.fifo.window`) and where the image says it is.  With
  the automatic pop on, the IO words of the image that shift out move one
  width, which divides the threshold of ``OCR`` (E0505): a run never shifts
  more bits than are left before the next pop.
* Exports: the ``pub reg`` bindings and their registers, the instance, the
  proc and the core.
"""

from __future__ import annotations

from typing import Any
from typing import Dict
from typing import List
from typing import Optional
from typing import Tuple
from typing import Type
from typing import Union

from ..diag import TranslationError
from ..kernel import fifo
from ..kernel import ir
from ..kernel import place
from ..machine import interp
from ..machine import isa
from ..machine import step
from ..machine.chips import sf32lb57x as chip
from ..machine.env import ScriptedEnv
from ..machine.env import Timeline
from ..machine.params import Unmodelled
from ..machine.state import EntryState
from ..machine.state import IoConfig
from ..machine.state import MAX_THRESHOLD
from .structure import Correspondence
from .structure import field

_REGISTERS = (("CCR", chip.CCR, "ccr"), ("ICR", chip.ICR, "icr"), ("OCR", chip.OCR, "ocr"))


def _fail(item: str, where: str, expected: object, actual: object) -> TranslationError:
    return TranslationError("configuration", item, where, expected, actual)


def _shifts(unit: ir.Unit, shift: Type[Union[ir.Sample, ir.Emit]]) -> List[Union[ir.Sample, ir.Emit]]:
    return [effect for _path, stmt in ir.walk(unit.proc.body) if isinstance(stmt, ir.Tick)
            for effect in stmt.effects if isinstance(effect, shift)]


def _base(unit: ir.Unit, shift: Type[Union[ir.Sample, ir.Emit]], name: str) -> int:
    pins = dict(unit.instance.pins)
    starts = sorted({pins[effect.group][0] for effect in _shifts(unit, shift)})
    if len(starts) > 1:
        raise _fail(name, name, "one channel bound to pin 0 of every group shifted", starts)
    return starts[0] if starts else 0


def _path(prefix: str, param: Optional[Union[ir.ShiftIn, ir.ShiftOut]], base: int, shifted: bool) -> Dict[str, int]:
    if param is None:
        return {}
    every = param.push_every if isinstance(param, ir.ShiftIn) else param.pop_every
    auto = isinstance(param, ir.ShiftIn) or shifted
    return {prefix + "FIFO": 1, prefix + "AUTO": int(auto), prefix + "RSH": int(param.right),
            prefix + "BLOCK": int(param.block), prefix + "BASE": base, prefix + "SHIFT": param.extra_shift,
            prefix + "LIMIT": 0 if every == MAX_THRESHOLD else every}


def expected(unit: ir.Unit) -> Dict[str, Dict[str, int]]:
    """Register -> field -> value, for the fields that are not 0."""
    proc = unit.proc
    form = place.placement(proc)
    inp = next((param for param in proc.params if isinstance(param, ir.ShiftIn)), None)
    out = next((param for param in proc.params if isinstance(param, ir.ShiftOut)), None)
    return {
        "CCR": {"PSC": proc.psc, "REP": form.rep, "END0": form.end0},
        "ICR": _path("I", inp, _base(unit, ir.Sample, "IBASE"), True),
        "OCR": _path("O", out, _base(unit, ir.Emit, "OBASE"), bool(_shifts(unit, ir.Emit))),
    }


def _registers(config: Any, wanted: Dict[str, Dict[str, int]]) -> Dict[str, Dict[str, int]]:
    """Every field of the three registers of ``config``, checked; register -> field -> value."""
    found: Dict[str, Dict[str, int]] = {}
    for register, table, name in _REGISTERS:
        value = getattr(config, name + "_value")
        fields = dict(getattr(config, name))
        known = sum(bits.mask for bits in table.values())
        if value & ~known:
            raise _fail(register, register, "no bit outside its fields", f"{value & ~known:#010x}")
        unknown = sorted(set(fields) - set(table))
        if unknown:
            raise _fail(register, register, f"the fields of {register}", unknown)
        found[register] = {}
        for each in table:
            held = field(value, table, each)
            if held != wanted[register].get(each, 0):
                raise _fail(each, register, wanted[register].get(each, 0), held)
            if fields.get(each, 0) != held:
                raise _fail(each, f"the fields of {register}, against its value {value:#010x}", held,
                            fields.get(each, 0))
            found[register][each] = held
    return found


def _pins(correspondence: Correspondence, registers: Dict[str, Dict[str, int]]) -> None:
    bases = {"I": registers["ICR"]["IBASE"], "O": registers["OCR"]["OBASE"]}
    for use in correspondence.pins:
        channel = (use.number + bases[use.side]) % isa.CHANNELS
        if channel != use.channel:
            raise _fail("pin", f"address {use.address}, {use.operand}", f"CH{use.channel}",
                        f"CH{channel} ({'IN' if use.side == 'I' else 'OUT'}{use.number})")


def _machine_window(io: IoConfig, bits: int) -> fifo.Window:
    """The complete window as the machine model shifts it, one sample bit at a time."""
    def first_push(levels: List[int]) -> Optional[Tuple[int, int]]:
        """Samples until the first push from a complete window, and the word pushed."""
        tl = Timeline(EntryState(), io, ScriptedEnv(pins=levels + [0]), MAX_THRESHOLD + 1)
        for count in range(1, MAX_THRESHOLD + 1):
            tl.advance()
            step.apply(tl, step.IoStep(step.ShiftIn(tuple(range(bits)))))
            tl.close()
            if tl.core.ififo:
                return count, tl.core.ififo[0]
        return None

    try:
        empty = first_push([])
        if empty is None:
            raise _fail("fifo", "ICR", f"a push to the IFIFO within {MAX_THRESHOLD} samples", "none")
        samples = empty[0]
        positions = []
        for sample in range(samples):
            row = []
            for pin in range(bits):
                levels = [0] * samples
                levels[sample] = 1 << pin
                _count, word = first_push(levels)
                if word == 0 or word & (word - 1):
                    raise _fail("fifo", "ICR", f"pin {pin} of sample {sample} in one bit of the word pushed",
                                f"{word:#010x}")
                row.append(word.bit_length() - 1)
            positions.append(tuple(row))
    except Unmodelled as stop:
        raise _fail("fifo", "ICR", "a shift the machine model defines", str(stop)) from None
    return fifo.Window(bits, samples, tuple(positions))


def _fifo(image: Any, unit: ir.Unit, icr_value: int) -> None:
    proc = unit.proc
    channel = next((param for param in proc.params if isinstance(param, ir.ShiftIn)), None)
    widths = {param.name: param.width for param in proc.params if isinstance(param, ir.In)}
    sampled = sorted({widths[effect.group] for _path, stmt in ir.walk(proc.body) if isinstance(stmt, ir.Tick)
                      for effect in stmt.effects if isinstance(effect, ir.Sample)})
    clears = tuple(effect.loc for _path, stmt in ir.walk(proc.body) if isinstance(stmt, ir.Tick)
                   for effect in stmt.effects if isinstance(effect, ir.Clear))
    exported = image.fifo
    if channel is None or not sampled:
        if exported is not None:
            raise _fail("fifo", "the image", "no layout of IFIFO words: the proc samples nothing", exported)
        return
    if len(sampled) > 1 or exported is None:
        raise _fail("fifo", "the image", f"the layout of samples of {sampled[0]} bits", exported)
    try:
        declared = fifo.window(channel.right, sampled[0], channel.push_every, channel.extra_shift)
    except fifo.BitsLost as lost:
        raise _fail("fifo", f"`{channel.name}`", "a layout that keeps every sample bit", str(lost)) from None
    machine = _machine_window(interp.decode_config(0, icr_value, 0).io, sampled[0])
    if machine != declared:
        raise _fail("fifo", "the IFIFO words of the image", declared, machine)
    if exported.window != declared or exported.window.mask != machine.mask:
        raise _fail("fifo", "the exported layout", declared, exported.window)
    if (exported.channel, exported.clears) != (channel.name, clears):
        raise _fail("fifo", "the exported layout", (channel.name, clears), (exported.channel, exported.clears))


def _shifts_out(image: Any) -> None:
    out = interp.decode_config(0, 0, image.config.ocr_value).io.out
    if not out.auto:
        return
    widths = sorted({ins.iocnt.bits for ins in image.every_instruction
                     if isinstance(ins, isa.Io) and ins.iocnt.dir is isa.ShiftDir.PUSH and ins.iocnt.bits})
    if len(widths) > 1 or any(out.threshold % width for width in widths):
        raise _fail("fifo", "the shifts out of the image", f"one width that divides the {out.threshold} bits of a "
                    "word", widths)


def check(image: Any, unit: ir.Unit, correspondence: Correspondence) -> None:
    """Check the configuration and the exports of ``image`` against ``unit``.

    :param image: a :class:`ptmc.backend.layout.Image`
    :param correspondence: what :func:`ptmc.verify.structure.check` found for the image
    :raises TranslationError: a field, a pin, the FIFO word layout or an export is not what the unit asks for
    """
    registers = _registers(image.config, expected(unit))
    _pins(correspondence, registers)
    _fifo(image, unit, image.config.icr_value)
    _shifts_out(image)
    pub = tuple((stmt.name, stmt.place) for stmt in unit.proc.body if isinstance(stmt, ir.RegDecl) and stmt.pub)
    if tuple(image.pub) != pub:
        raise _fail("pub", "the image", pub, tuple(image.pub))
    instance = unit.instance
    if (image.name, image.proc, image.core) != (instance.name, unit.proc.name, instance.core):
        raise _fail("instance", "the image", (instance.name, unit.proc.name, instance.core),
                    (image.name, image.proc, image.core))
