# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""How the samples of an input channel lie in a FIFO word.

A *window* is the samples between two automatic pushes of the channel.  The
layout is defined for a *complete* window only, one that

1. starts with no bit counted towards the next push, and
2. keeps all its sample bits in the shift register until the push, which is
   to say that no ``clear()`` of the channel runs inside it.

A FIFO word does not tell whether its window was complete, so both are
conditions of use for whoever unpacks the words; what the proc contributes
is whether and where it clears the channel (:attr:`Layout.clears`).  As
measured, ``clear()`` also clears the count of bits towards the next push
(P12, ``Params.set_resets_bit_count``): a window that a ``clear()`` runs
inside is never pushed, and the window after it meets condition 1, so a
``clear()`` off a window boundary costs the samples taken since the last push
and no word holds an incomplete window.  Condition 2 holds the other reading,
in which the count goes on and the next word mixes zeros with samples.

A complete window holds ``ceil(threshold / bits)`` samples of ``bits`` bits.
Where they end up follows from the shift alone (SVD, ``ICRx.IRSH``,
``ILIMIT`` and ``ISHIFT``): a right shift moves Y down by ``bits`` and puts
``IN[j]`` at ``Y[31 - j]``, a left shift moves Y up and puts ``IN[j]`` at
``Y[j]``; the word pushed is Y moved a further ``extra_shift`` bits the same
way.  A sample bit that has left the 32 bits by then is in no FIFO word,
and a channel with such a window is an error.

The output channel has no layout to export, but the same kind of rule
(:func:`emits`): every ``emit`` through it shifts one width, which divides
``pop_every``.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict
from typing import List
from typing import Optional
from typing import Tuple

from ..diag import Diagnostic
from ..diag import Loc
from ..diag import Note
from ..diag import error
from . import ir

WORD_BITS = 32


@dataclass(frozen=True)
class Window:
    """A complete window: ``samples`` samples of ``bits`` bits and where each bit lies in the FIFO word.

    ``positions[i][j]`` is the bit of the word that holds pin ``j`` of
    sample ``i``; sample 0 is the oldest.
    """

    bits: int
    samples: int
    positions: Tuple[Tuple[int, ...], ...]

    @property
    def mask(self) -> int:
        """The bits of the FIFO word that hold samples of the window; the others are not specified."""
        return sum(1 << position for sample in self.positions for position in sample)

    def lsb(self, sample: int) -> int:
        """Lowest bit of the FIFO word that belongs to sample ``sample``."""
        return min(self.positions[sample])


class BitsLost(ValueError):
    """Sample bits of a complete window are in no FIFO word; ``lost`` holds them as (sample, pin)."""

    def __init__(self, samples: int, bits: int, lost: Tuple[Tuple[int, int], ...]) -> None:
        super().__init__(f"{len(lost)} of the {samples * bits} sample bits of a window never reach the FIFO word")
        self.samples = samples
        self.bits = bits
        self.lost = lost


def window(right: bool, bits: int, threshold: int, extra_shift: int) -> Window:
    """The complete window of a channel that takes ``bits`` bits per sample.

    :param right: the direction of the shift
    :param threshold: counted bits that push the word, ``1..32``
    :param extra_shift: further shift of the word pushed
    :raises BitsLost: a sample bit leaves the shift register before the push or the word with the extra shift.
    """
    samples = -(-threshold // bits)
    #: (sample, pin) -> bit of Y; a bit that has left Y is dropped from the table
    held: Dict[Tuple[int, int], int] = {}

    def move(distance: int) -> None:
        for key in list(held):
            held[key] += -distance if right else distance
            if not 0 <= held[key] < WORD_BITS:
                del held[key]

    for sample in range(samples):
        move(bits)
        for pin in range(bits):
            held[(sample, pin)] = WORD_BITS - 1 - pin if right else pin
    move(extra_shift)
    lost = tuple((sample, pin) for sample in range(samples) for pin in range(bits) if (sample, pin) not in held)
    if lost:
        raise BitsLost(samples, bits, lost)
    return Window(bits, samples, tuple(tuple(held[(sample, pin)] for pin in range(bits)) for sample in range(samples)))


@dataclass(frozen=True)
class Layout:
    """FIFO words of the input channel of a proc."""

    channel: str
    window: Window
    #: Every ``clear()`` of the channel in the proc, in source order.  Empty: condition 2 always holds.
    clears: Tuple[Loc, ...]


def layout(proc: ir.Proc) -> Optional[Layout]:
    """Layout of the IFIFO words of ``proc``; None when the proc has no input channel or never samples.

    :raises PtmcError: sample bits of a complete window never reach the FIFO word, or the proc samples
        groups of different widths, which leaves no single layout.
    """
    channel = next((param for param in proc.params if isinstance(param, ir.ShiftIn)), None)
    if channel is None:
        return None
    width = {param.name: param.width for param in proc.params if isinstance(param, ir.In)}
    sampled: Dict[int, Loc] = {}
    clears = []
    for _path, stmt in ir.walk(proc.body):
        for effect in stmt.effects if isinstance(stmt, ir.Tick) else ():
            if isinstance(effect, ir.Sample):
                sampled.setdefault(width[effect.group], effect.loc)
            elif isinstance(effect, ir.Clear):
                clears.append(effect.loc)
    if not sampled:
        return None
    if len(sampled) > 1:
        (first, first_loc), (second, second_loc) = list(sampled.items())[:2]
        raise error("E0503", f"`{channel.name}` takes samples of {first} and of {second} bits: its FIFO words "
                    "have no single layout", second_loc, notes=[Note(f"a sample of {first} bits", first_loc)],
                    hint="sample groups of one width through a channel")
    bits, sample_loc = next(iter(sampled.items()))
    try:
        complete = window(channel.right, bits, channel.push_every, channel.extra_shift)
    except BitsLost as gone:
        total = gone.samples * gone.bits
        raise error(
            "E0502", f"a complete window of `{channel.name}` is {gone.samples} samples of {gone.bits} bits, and "
            f"{len(gone.lost)} of those {total} bits are shifted out of Y before the word reaches the IFIFO",
            channel.loc, notes=[Note(f"sampled {gone.bits} bits at a time here", sample_loc)],
            hint="push after a number of bits that is a multiple of the sample width and at most 32, and keep "
                 "the extra shift within the bits the samples leave free") from None
    return Layout(channel.name, complete, tuple(clears))


def emits(proc: ir.Proc) -> List[Diagnostic]:
    """E0505: every ``emit`` through the output channel of ``proc`` shifts one width, which divides ``pop_every``.

    A proc that emits runs with the automatic pop on (P20,
    :func:`ptmc.backend.config.transfers`): X takes a word with the count of
    output bits at ``pop_every``, and every ``emit`` takes its width off the
    count; an output shift of more bits than are left before the next pop is
    not modelled (U5), and needs no data to happen.  With one width ``w``
    that divides ``pop_every`` the count stays a multiple of ``w``: the core
    reset leaves 0 (P18), a pop ``pop_every``, an ``emit`` the count less
    ``w``, and a SET of X the count or ``pop_every`` (P12).  A proc that does
    not emit runs with the automatic pop off, and its count is not checked by
    the machine.
    """
    channel = next((param for param in proc.params if isinstance(param, ir.ShiftOut)), None)
    if channel is None:
        return []
    width = {param.name: param.width for param in proc.params if isinstance(param, ir.Out)}
    first: Optional[ir.Emit] = None
    for _path, stmt in ir.walk(proc.body):
        for effect in stmt.effects if isinstance(stmt, ir.Tick) else ():
            if not isinstance(effect, ir.Emit) or effect.channel != channel.name:
                continue
            if first is None:
                first = effect
            elif width[effect.group] != width[first.group]:
                return [Diagnostic(
                    "E0505", f"`{channel.name}` shifts out {width[first.group]} bits at one emit and "
                    f"{width[effect.group]} at another: an emit can find fewer bits left in X than it shifts, "
                    f"before the next pop of a word every {channel.pop_every} bits", channel.loc,
                    (Note(f"{width[first.group]} bits are emitted here", first.loc),
                     Note(f"{width[effect.group]} bits here", effect.loc)),
                    f"emit groups of one width through `{channel.name}`, and declare it with a pop_every that "
                    "is a multiple of that width")]
    if first is None:
        return []
    bits, every = width[first.group], channel.pop_every
    left = every % bits
    if left:
        multiple = max(bits, every // bits * bits)
        return [Diagnostic(
            "E0505", f"`{channel.name}` pops a word every {every} bits, and an emit shifts {bits}: {every} is no "
            f"multiple of {bits}, so an emit finds {left} bit{'s' if left > 1 else ''} left in X", channel.loc,
            (Note(f"{bits} bits are emitted here", first.loc),),
            f"declare `{channel.name}` with a pop_every that is a multiple of {bits}, such as {multiple}")]
    return []
