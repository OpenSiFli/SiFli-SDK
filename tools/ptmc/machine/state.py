# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""State of one PTM core and of what it shares with the rest of the chip.

* :class:`ShiftChannel` and :class:`IoConfig` -- how the two shift paths of a
  core are set up, as explicit parameters;
* :class:`EntryState` -- the state a run starts from;
* :class:`Core` -- the same state while a run changes it.

None of them holds a program counter, an instruction word or the value of a
configuration register: the atomic steps of :mod:`ptmc.machine.step` act on
this state, and an interpreter that has no instruction words uses them too.
The control state of the instruction level interpreter (PC, repetitions left,
``CCR`` / ``ICR`` / ``OCR``) lives in :mod:`ptmc.machine.interp`.

The event flags and the output value and output enable of the 16 channels are
shared by all cores of the chip.  They are part of this state because a run
models one core; whatever the other cores and the CPU do to them comes from
the environment.
"""

from __future__ import annotations

from dataclasses import dataclass
from dataclasses import field
from typing import Any
from typing import Dict
from typing import List
from typing import Optional
from typing import Tuple

from .chips import sf32lb57x as chip
from .isa import CHANNELS
from .isa import EVENTS
from .isa import Reg
from .params import Params

MASK16 = 0xFFFF
MASK32 = 0xFFFFFFFF

#: Most bits a shift path counts before it moves a word (``ILIMIT`` / ``OLIMIT`` read 0 as 32).
MAX_THRESHOLD = 32

#: Width in bits of the registers that hold a value.
REG_WIDTH: Dict[Reg, int] = {
    Reg.X: 32, Reg.Y: 32, Reg.A: 16, Reg.B: 16,
    Reg.XL: 16, Reg.XH: 16, Reg.YL: 16, Reg.YH: 16,
}

_WHOLE = {Reg.X: "x", Reg.Y: "y", Reg.A: "a", Reg.B: "b"}
#: Half registers as (attribute, lowest bit): bits 31..16 of X are XH, bits 15..0 are XL (SVD, ``Xn.VAL``).
_HALF = {Reg.XL: ("x", 0), Reg.XH: ("x", 16), Reg.YL: ("y", 0), Reg.YH: ("y", 16)}


def _require(condition: bool, name: str, value: Any, expected: str) -> None:
    if not condition:
        raise ValueError(f"{name} = {value!r}: expected {expected}")


def _is_uint(value: Any, bits: int) -> bool:
    return type(value) is int and 0 <= value < (1 << bits)


@dataclass(frozen=True)
class ShiftChannel:
    """One shift path of a core: the input path through Y and IFIFO, or the output path through OFIFO and X.

    The fields are those of ``ICRx`` / ``OCRx`` without the channel offset
    (``IBASE`` / ``OBASE``): an atomic step names the channels it shifts.
    """

    fifo: bool = False  #: the FIFO of the path is enabled (``IFIFO`` / ``OFIFO``)
    auto: bool = False  #: words move between the shift register and the FIFO by themselves (``IAUTO`` / ``OAUTO``)
    right: bool = False  #: the register shifts right (``IRSH`` / ``ORSH``)
    block: bool = False  #: the core waits for the FIFO instead of losing data (``IBLOCK`` / ``OBLOCK``)
    threshold: int = MAX_THRESHOLD  #: bits per automatic transfer, 1..32 (``ILIMIT`` / ``OLIMIT``, 0 standing for 32)
    extra_shift: int = 0  #: additional shift of the word that is transferred, 0..31 (``ISHIFT`` / ``OSHIFT``)

    def __post_init__(self) -> None:
        for name in ("fifo", "auto", "right", "block"):
            _require(type(getattr(self, name)) is bool, name, getattr(self, name), "a bool")
        _require(type(self.threshold) is int and 1 <= self.threshold <= MAX_THRESHOLD,
                 "threshold", self.threshold, f"1..{MAX_THRESHOLD}")
        _require(type(self.extra_shift) is int and 0 <= self.extra_shift < 32,
                 "extra_shift", self.extra_shift, "0..31")


@dataclass(frozen=True)
class IoConfig:
    """The two shift paths of a core."""

    inp: ShiftChannel = ShiftChannel()
    out: ShiftChannel = ShiftChannel()

    @property
    def ififo_depth(self) -> int:
        """Words the IFIFO holds, 0 when it is disabled."""
        return chip.fifo_depth(self.out.fifo) if self.inp.fifo else 0

    @property
    def ofifo_depth(self) -> int:
        """Words the OFIFO holds, 0 when it is disabled."""
        return chip.fifo_depth(self.inp.fifo) if self.out.fifo else 0


@dataclass(frozen=True)
class EntryState:
    """State a run starts from.

    The CPU can write X, Y, A and B before it starts a core, and starting does
    not clear them (``PTM_StartCores`` in drivers/hal/bf0_hal_ptm.c prepares
    the event of the core and ``IER`` and then writes ``CER``), so their
    values are inputs of the program.  The state of a shift path is here for
    the same reason: the register it shifts and the number of bits it has
    counted decide what the first FIFO word is.
    """

    x: int = 0
    y: int = 0
    a: int = 0
    b: int = 0
    #: Input bits counted towards the next automatic push (``Y_CNT`` of the SVD).
    y_cnt: int = 0
    #: Output bits left before the next automatic pop (``X_CNT`` of the SVD); 0 makes the next output shift pop first.
    x_cnt: int = 0
    ififo: Tuple[int, ...] = ()  #: words in the IFIFO, oldest first
    ofifo: Tuple[int, ...] = ()  #: words in the OFIFO, oldest first
    events: int = 0  #: event flags, bit n is EVTn
    do: int = 0  #: output value of the channels, bit n is CH[n] (``DOR``)
    doe: int = 0  #: output enable of the channels (``DOER``)

    def __post_init__(self) -> None:
        for name in ("x", "y"):
            _require(_is_uint(getattr(self, name), 32), name, getattr(self, name), "a 32 bit value")
        for name in ("a", "b"):
            _require(_is_uint(getattr(self, name), 16), name, getattr(self, name), "a 16 bit value")
        for name in ("y_cnt", "x_cnt"):
            value = getattr(self, name)
            _require(type(value) is int and 0 <= value <= MAX_THRESHOLD, name, value, f"0..{MAX_THRESHOLD}")
        for name in ("ififo", "ofifo"):
            words = getattr(self, name)
            _require(type(words) is tuple and all(_is_uint(word, 32) for word in words),
                     name, words, "a tuple of 32 bit words")
        _require(_is_uint(self.events, EVENTS), "events", self.events, f"a mask of {EVENTS} events")
        for name in ("do", "doe"):
            _require(_is_uint(getattr(self, name), CHANNELS), name, getattr(self, name),
                     f"a mask of {CHANNELS} channels")

    @classmethod
    def after_reset(cls, params: Params = Params(), before: Optional["EntryState"] = None) -> "EntryState":
        """State a core reset (``CER.RSTn``) leaves when the core was in ``before``.

        The reset clears X, Y, A, B and both FIFOs of the core (SVD,
        ``CER.RST0``).  The event flags and the channel outputs belong to the
        whole PTM and stay.  The two bit counts are cleared or kept as
        ``params.reset_clears_bit_counts`` says (P18).
        """
        before = cls() if before is None else before
        keep = not params.reset_clears_bit_counts
        return cls(
            y_cnt=before.y_cnt if keep else 0,
            x_cnt=before.x_cnt if keep else 0,
            events=before.events, do=before.do, doe=before.doe,
        )


@dataclass
class Core:
    """The state of :class:`EntryState` while a run changes it."""

    x: int = 0
    y: int = 0
    a: int = 0
    b: int = 0
    y_cnt: int = 0
    x_cnt: int = 0
    ififo: List[int] = field(default_factory=list)
    ofifo: List[int] = field(default_factory=list)
    evt: int = 0
    do: int = 0
    doe: int = 0

    @classmethod
    def from_entry(cls, entry: EntryState) -> "Core":
        return cls(entry.x, entry.y, entry.a, entry.b, entry.y_cnt, entry.x_cnt,
                   list(entry.ififo), list(entry.ofifo), entry.events, entry.do, entry.doe)

    def snapshot(self) -> EntryState:
        """The state as the entry state of a run that follows without a reset."""
        return EntryState(self.x, self.y, self.a, self.b, self.y_cnt, self.x_cnt,
                          tuple(self.ififo), tuple(self.ofifo), self.evt, self.do, self.doe)

    def read(self, reg: Reg) -> int:
        """Value of X .. YH."""
        if reg in _WHOLE:
            return getattr(self, _WHOLE[reg])
        name, lo = _HALF[reg]
        return (getattr(self, name) >> lo) & MASK16

    def write(self, reg: Reg, value: int, keep_other_half: bool = True) -> None:
        """Write X .. YH; ``value`` is cut to the width of the register.

        ``keep_other_half`` says what a write to XL / XH / YL / YH does to the
        other half of the 32 bit register: keep it, or leave it 0.
        """
        value &= (1 << REG_WIDTH[reg]) - 1
        if reg in _WHOLE:
            setattr(self, _WHOLE[reg], value)
            return
        name, lo = _HALF[reg]
        other = getattr(self, name) & ~(MASK16 << lo) & MASK32 if keep_other_half else 0
        setattr(self, name, other | (value << lo))
