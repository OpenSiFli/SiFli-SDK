# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""PTM instruction set: operands, the eight instruction formats, encode and decode.

:data:`FORMATS` is the single description of an instruction word: which bits
are fixed, where every operand field sits and which values the field may hold.
:func:`encode` and :func:`decode` are both driven by it, so a field position or
a value domain is stated once and holds in both directions.

The table restates the ``PTM_SET`` .. ``PTM_IO`` macros and the operand groups
of ``drivers/Include/ptm_ins.h``.  It is narrower than the macros on purpose:
they mask every argument to the width of its field, so an operand that does not
fit silently becomes another instruction.  Here such an operand is an
:class:`EncodeError`, and a word whose field holds a code the header does not
define is a :class:`DecodeError`.  ``tests/ptmc`` compares the table with the
header.
"""

from __future__ import annotations

import dataclasses
import enum
from dataclasses import dataclass
from typing import Any
from typing import Dict
from typing import Iterator
from typing import Mapping
from typing import Optional
from typing import Tuple
from typing import Union

WORD_MASK = 0xFFFFFFFF

#: Core inputs ``IN0..IN15`` and outputs ``OUT0..OUT15`` of one core.
CHANNELS = 16
#: Event flags ``EVT0..EVT15``.
EVENTS = 16
#: Widest parallel shift of one IO instruction (``IO_PUSH16`` / ``IO_PULL16``).
MAX_SHIFT_BITS = 16
#: Reach of a relative jump, in instruction words either way.
MAX_REL_JUMP = 127
#: Highest absolute jump target ``JMP_TCM127``.
MAX_TCM_INDEX = 127


class EncodeError(ValueError):
    """An operand lies outside the domain of its field."""

    def __init__(self, mnemonic: str, field: str, value: Any, reason: str) -> None:
        super().__init__(f"{mnemonic}.{field} = {value!r}: {reason}")
        self.mnemonic = mnemonic
        self.field = field
        self.value = value
        self.reason = reason


class DecodeError(ValueError):
    """A word is not a legal instruction."""

    def __init__(self, word: int, reason: str) -> None:
        super().__init__(f"{word:#010x}: {reason}")
        self.word = word
        self.reason = reason


# ---- operands -----------------------------------------------------------------


class Reg(enum.Enum):
    """Register operand, ``PTM_X`` .. ``PTM_ZERO``."""

    X = 0
    Y = 1
    A = 2
    B = 3
    XL = 4
    XH = 5
    YL = 6
    YH = 7
    OS = 8
    OC = 9
    OEREV = 10
    IN = 11
    FIFO = 12
    EVTS = 13
    EVTC = 14
    #: Same code as ``EVTC``: the header names code 14 twice, ``PTM_EVTC`` for
    #: the destination that clears events and ``PTM_ALL1`` for the source.
    ALL1 = 14
    ZERO = 15


class Op(enum.Enum):
    """Operation of SET, ``OP_NOP`` .. ``OP_REV8``."""

    NOP = 0
    XOR = 1
    AND = 2
    OR = 3
    LSL = 4
    LSR = 5
    ADD = 6
    ACCUM = 7
    REV32 = 8
    REV16 = 9
    REV8 = 10


class Cond(enum.Enum):
    """Condition of JMP, ``JMP_EQ`` .. ``JMP_LT``."""

    EQ = 0
    NEQ = 1
    EQCH = 2
    EQEVT = 3
    EQDEC = 4
    NEQDEC = 5
    GT = 6
    LT = 7


def _wait_sources() -> Iterator[Tuple[str, int]]:
    # Codes 0..127 are the trigger sources of the chip (``PTM_TRIG_*`` in the
    # CMSIS ``ptm.h``, named per chip in ptmc.machine.chips); the rest is the
    # PTM_WAIT_SRC group of ptm_ins.h.  208..215 and 220..223 are not defined.
    for n in range(128):
        yield f"TRIG{n}", n
    for n in range(80):
        yield f"PA{n:02d}", 128 + n
    for n, name in enumerate(("OEMPTY", "OFULL", "IEMPTY", "IFULL")):
        yield name, 216 + n
    for n in range(CHANNELS):
        yield f"IN{n}", 224 + n
    for n in range(EVENTS):
        yield f"EVT{n}", 240 + n


WaitSrc = enum.Enum("WaitSrc", list(_wait_sources()), module=__name__)
WaitSrc.__doc__ = """Source of WAIT: ``TRIGn`` trigger source n, ``PAnn`` pad,
``OEMPTY`` .. ``IFULL`` FIFO flags, ``INn`` core input, ``EVTn`` event flag."""


class ShiftDir(enum.Enum):
    """Direction of the parallel shift of IO; the value is the ``iocnt`` code of a 0 bit shift."""

    PUSH = 0  #: ``IO_PUSHn``: X to the output channels
    PULL = 32  #: ``IO_PULLn``: the input channels to Y


class OutAct(enum.Enum):
    """Action of a single output of IO, named by the suffix of ``IO_OUTn_R`` / ``_L`` / ``_H``.

    The value is the ``om`` / ``on`` code of that action on output 0.
    """

    R = 16
    L = 32
    H = 48


@dataclass(frozen=True)
class Rel:
    """Jump target relative to the address of the JMP itself, ``-127..127`` words."""

    off: int


@dataclass(frozen=True)
class Tcm:
    """Absolute jump target ``JMP_TCMn``, ``0..127``."""

    index: int


@dataclass(frozen=True)
class Via:
    """Jump target held in ``Reg.X`` or ``Reg.Y`` (``JMP_X`` / ``JMP_Y``)."""

    reg: Reg


Target = Union[Rel, Tcm, Via]


@dataclass(frozen=True)
class Shift:
    """Parallel shift of ``bits`` channels, ``0..16``.  ``Shift(ShiftDir.PUSH, 0)`` shifts nothing."""

    dir: ShiftDir
    bits: int


NO_SHIFT = Shift(ShiftDir.PUSH, 0)


@dataclass(frozen=True)
class Out:
    """Single output action on core output ``ch``, ``0..15``."""

    ch: int
    act: OutAct


# ---- instructions -------------------------------------------------------------
# Operands are listed in the order of the parameters of the matching macro.


@dataclass(frozen=True)
class Set:
    """``rd = rn op imm``.  ``imm`` is the 16 bit pattern ``0..0xFFFF``; ADD reads it as signed."""

    rd: Reg
    rn: Reg
    op: Op
    imm: int


@dataclass(frozen=True)
class Jmp:
    """Go to ``tgt`` and hold ``dly`` cycles if ``rn`` and ``rm`` match ``cond``.

    ``rn`` is a :class:`Reg`, except that it is the number of a core input
    (``PTM_INn``) for ``Cond.EQCH`` and of an event (``PTM_EVTn``) for
    ``Cond.EQEVT``.
    """

    tgt: Target
    rn: Union[Reg, int]
    cond: Cond
    rm: Reg
    dly: int = 0


@dataclass(frozen=True)
class Wait:
    """Wait until ``src == pol``, then hold ``dly`` cycles."""

    src: WaitSrc
    pol: int
    dly: int = 0


@dataclass(frozen=True)
class Ldm:
    """``rd = [addr]``, ``rd`` being X or Y.

    ``addr`` is a byte address.  The word holds it as a 29 bit word address, so
    it has to be a multiple of 4 below ``0x80000000``.
    """

    rd: Reg
    addr: int


@dataclass(frozen=True)
class Stm:
    """``[addr] = rn``, ``rn`` being X or Y; ``addr`` as for :class:`Ldm`."""

    rn: Reg
    addr: int


@dataclass(frozen=True)
class Ldr:
    """``rd = [base + off]``: ``rd`` one of X .. YH, ``base`` X or Y, ``off`` signed 16 bit."""

    rd: Reg
    base: Reg
    off: int


@dataclass(frozen=True)
class Str:
    """``[base + off] = rn``: ``rn`` one of X .. YH, ``base`` X or Y, ``off`` signed 16 bit."""

    rn: Reg
    base: Reg
    off: int


@dataclass(frozen=True)
class Io:
    """Parallel shift ``iocnt`` and single outputs ``om`` and ``on``, with a delay of ``dly`` cycles."""

    iocnt: Shift = NO_SHIFT
    om: Optional[Out] = None
    on: Optional[Out] = None
    dly: int = 0


Instruction = Union[Wait, Jmp, Set, Io, Ldr, Str, Ldm, Stm]


# ---- value domains of the fields ----------------------------------------------
# A domain maps the operand values a field accepts to the bits of the field and
# back.  Both directions reject what lies outside by raising _Reject.


class _Reject(Exception):
    """A value or a bit pattern lies outside a domain; the message says what the domain is."""


def _is_int(value: Any) -> bool:
    # bool and IntEnum members are int subclasses, but not numbers an operand may hold
    return type(value) is int


class _Unsigned:
    """Integers ``0 .. 2**width - 1``."""

    def to_bits(self, value: Any, width: int) -> int:
        if not _is_int(value) or not 0 <= value < (1 << width):
            raise _Reject(f"expected an integer in 0..{(1 << width) - 1}")
        return value

    def from_bits(self, bits: int, width: int) -> int:
        return bits


class _Signed:
    """Two's complement integers ``-2**(width-1) .. 2**(width-1) - 1``."""

    def to_bits(self, value: Any, width: int) -> int:
        half = 1 << (width - 1)
        if not _is_int(value) or not -half <= value < half:
            raise _Reject(f"expected an integer in {-half}..{half - 1}")
        return value & ((1 << width) - 1)

    def from_bits(self, bits: int, width: int) -> int:
        half = 1 << (width - 1)
        return bits - 2 * half if bits >= half else bits


class _Member:
    """Members of an enumeration whose code fits the field."""

    def __init__(self, members: Any) -> None:
        self.members = members

    def to_bits(self, value: Any, width: int) -> int:
        if not isinstance(value, self.members) or value.value >= (1 << width):
            fitting = [str(m) for m in self.members if m.value < (1 << width)]
            if len(fitting) > 8:
                fitting = fitting[:3] + ["..."] + fitting[-1:]
            raise _Reject("expected one of " + ", ".join(fitting))
        return value.value

    def from_bits(self, bits: int, width: int) -> Any:
        try:
            return self.members(bits)
        except ValueError:
            raise _Reject(f"no {self.members.__name__} has code {bits}") from None


class _JmpTarget:
    """``Rel``, ``Tcm`` or ``Via``.

    Codes of ``tgt`` (PTM_TARGET group and the ``Tgt`` parameter of PTM_JMP):
    ``0..127`` forward offset, ``128..255`` TCM index, ``256`` / ``257`` via X /
    Y, ``0x381..0x3FF`` backward offset ``-127..-1`` in two's complement.
    """

    TCM0 = 128  #: ``JMP_TCM0``
    VIA_X = 256  #: ``JMP_X``; ``JMP_Y`` follows

    def to_bits(self, value: Any, width: int) -> int:
        if isinstance(value, Rel):
            if not _is_int(value.off) or not -MAX_REL_JUMP <= value.off <= MAX_REL_JUMP:
                raise _Reject(f"a relative jump reaches -{MAX_REL_JUMP}..{MAX_REL_JUMP} words")
            return value.off & ((1 << width) - 1)
        if isinstance(value, Tcm):
            if not _is_int(value.index) or not 0 <= value.index <= MAX_TCM_INDEX:
                raise _Reject(f"a TCM index is 0..{MAX_TCM_INDEX}")
            return self.TCM0 + value.index
        if isinstance(value, Via):
            if value.reg not in (Reg.X, Reg.Y):
                raise _Reject("an indirect jump goes through Reg.X or Reg.Y")
            return self.VIA_X + value.reg.value
        raise _Reject("expected Rel, Tcm or Via")

    def from_bits(self, bits: int, width: int) -> Target:
        if bits <= MAX_REL_JUMP:
            return Rel(bits)
        if self.TCM0 <= bits <= self.TCM0 + MAX_TCM_INDEX:
            return Tcm(bits - self.TCM0)
        if bits in (self.VIA_X, self.VIA_X + 1):
            return Via(Reg(bits - self.VIA_X))
        if bits >= (1 << width) - MAX_REL_JUMP:
            return Rel(bits - (1 << width))
        raise _Reject(f"{bits} is not a jump target code")


class _ShiftCount:
    """``Shift``: ``iocnt`` is ``0..16`` to push that many bits, ``32..48`` to pull them."""

    def to_bits(self, value: Any, width: int) -> int:
        if not isinstance(value, Shift) or not isinstance(value.dir, ShiftDir):
            raise _Reject("expected Shift")
        if not _is_int(value.bits) or not 0 <= value.bits <= MAX_SHIFT_BITS:
            raise _Reject(f"an IO instruction shifts 0..{MAX_SHIFT_BITS} bits")
        return value.dir.value + value.bits

    def from_bits(self, bits: int, width: int) -> Shift:
        for direction in ShiftDir:
            if 0 <= bits - direction.value <= MAX_SHIFT_BITS:
                return Shift(direction, bits - direction.value)
        raise _Reject(f"{bits} is not a shift count code")


class _SingleOut:
    """``None`` (``IO_NOP``, code 0) or ``Out``: the action code plus the output number."""

    def to_bits(self, value: Any, width: int) -> int:
        if value is None:
            return 0
        if not isinstance(value, Out) or not isinstance(value.act, OutAct):
            raise _Reject("expected Out or None")
        if not _is_int(value.ch) or not 0 <= value.ch < CHANNELS:
            raise _Reject(f"a core output is 0..{CHANNELS - 1}")
        return value.act.value + value.ch

    def from_bits(self, bits: int, width: int) -> Optional[Out]:
        if bits == 0:
            return None
        try:
            return Out(bits % CHANNELS, OutAct(bits - bits % CHANNELS))
        except ValueError:
            raise _Reject(f"{bits} is not a single output code") from None


class _WordAddress:
    """Byte address held as a word address: the two low bits and the bits above the field are not encoded."""

    def to_bits(self, value: Any, width: int) -> int:
        if not _is_int(value):
            raise _Reject("expected an integer address")
        if not 0 <= value < (4 << width):
            raise _Reject(f"{value:#x} is outside 0..{(4 << width) - 4:#x}")
        if value % 4:
            raise _Reject(f"{value:#x} is not a multiple of 4")
        return value >> 2

    def from_bits(self, bits: int, width: int) -> int:
        return bits << 2


# ---- instruction formats ------------------------------------------------------


@dataclass(frozen=True, eq=False)
class Field:
    """Operand field ``name`` in bits ``hi..lo`` of an instruction word."""

    name: str
    hi: int
    lo: int
    domain: Any
    #: ``(operand, {value: domain})``: the domain that replaces ``domain`` when
    #: the earlier field ``operand`` holds one of the listed values.
    variants: Optional[Tuple[str, Mapping[Any, Any]]] = None

    @property
    def width(self) -> int:
        return self.hi - self.lo + 1

    @property
    def mask(self) -> int:
        return ((1 << self.width) - 1) << self.lo

    def domain_for(self, operands: Mapping[str, Any]) -> Any:
        """Domain of this field given the operands of the fields before it."""
        if self.variants is None:
            return self.domain
        operand, domains = self.variants
        return domains.get(operands[operand], self.domain)


@dataclass(frozen=True, eq=False)
class Format:
    """Layout of one instruction: fixed bits as ``(hi, lo, value)`` and operand fields.

    The fixed bits and the fields together have to assign each of the 32 bits
    exactly once, and the fields have to be the operands of ``cls``.
    """

    cls: type
    fixed: Tuple[Tuple[int, int, int], ...]
    fields: Tuple[Field, ...]
    mask: int = dataclasses.field(init=False)
    value: int = dataclasses.field(init=False)

    def __post_init__(self) -> None:
        mask = value = 0
        for hi, lo, bits in self.fixed:
            span = ((1 << (hi - lo + 1)) - 1) << lo
            if (mask & span) or ((bits << lo) & ~span):
                raise ValueError(f"{self.mnemonic}: bad fixed bits [{hi}:{lo}]")
            mask |= span
            value |= bits << lo
        assigned = mask
        seen = []
        for field in self.fields:
            if assigned & field.mask:
                raise ValueError(f"{self.mnemonic}.{field.name} overlaps other bits")
            if field.variants is not None and field.variants[0] not in seen:
                raise ValueError(f"{self.mnemonic}.{field.name} depends on a later field")
            assigned |= field.mask
            seen.append(field.name)
        if assigned != WORD_MASK:
            raise ValueError(f"{self.mnemonic}: bits {WORD_MASK & ~assigned:#010x} are not assigned")
        if sorted(seen) != sorted(f.name for f in dataclasses.fields(self.cls)):
            raise ValueError(f"{self.mnemonic}: fields are not the operands of {self.cls.__name__}")
        object.__setattr__(self, "mask", mask)
        object.__setattr__(self, "value", value)

    @property
    def mnemonic(self) -> str:
        return self.cls.__name__.upper()


_UINT = _Unsigned()
_SINT = _Signed()
_REG = _Member(Reg)
_ADDR = _WordAddress()
_OUT = _SingleOut()

#: Bit layout of the eight instructions, after the macros at the end of ptm_ins.h.
FORMATS: Tuple[Format, ...] = (
    Format(Wait, ((31, 25, 0),), (
        Field("pol", 24, 24, _UINT),
        Field("src", 23, 16, _Member(WaitSrc)),
        Field("dly", 15, 0, _UINT),
    )),
    Format(Jmp, ((31, 27, 0b00100),), (
        Field("cond", 26, 24, _Member(Cond)),
        Field("rm", 23, 20, _REG),
        Field("rn", 19, 16, _REG, variants=("cond", {Cond.EQCH: _UINT, Cond.EQEVT: _UINT})),
        Field("dly", 15, 10, _UINT),
        Field("tgt", 9, 0, _JmpTarget()),
    )),
    Format(Set, ((31, 28, 0b0011),), (
        Field("op", 27, 24, _Member(Op)),
        Field("rd", 23, 20, _REG),
        Field("rn", 19, 16, _REG),
        Field("imm", 15, 0, _UINT),
    )),
    Format(Io, ((31, 28, 0b0100), (9, 6, 0)), (
        Field("om", 27, 22, _OUT),
        Field("on", 21, 16, _OUT),
        Field("dly", 15, 10, _UINT),
        Field("iocnt", 5, 0, _ShiftCount()),
    )),
    Format(Ldr, ((31, 24, 0x66), (23, 23, 0), (19, 17, 0)), (
        Field("rd", 22, 20, _REG),
        Field("base", 16, 16, _REG),
        Field("off", 15, 0, _SINT),
    )),
    Format(Str, ((31, 24, 0x76), (23, 23, 0), (19, 17, 0)), (
        Field("rn", 22, 20, _REG),
        Field("base", 16, 16, _REG),
        Field("off", 15, 0, _SINT),
    )),
    Format(Ldm, ((31, 30, 0b10),), (
        Field("rd", 29, 29, _REG),
        Field("addr", 28, 0, _ADDR),
    )),
    Format(Stm, ((31, 30, 0b11),), (
        Field("rn", 29, 29, _REG),
        Field("addr", 28, 0, _ADDR),
    )),
)


def format_of(ins: Instruction) -> Format:
    """Return the format of an instruction object."""
    for fmt in FORMATS:
        if type(ins) is fmt.cls:
            return fmt
    raise TypeError(f"not a PTM instruction: {ins!r}")


def encode(ins: Instruction) -> int:
    """Encode an instruction as its 32 bit word.

    :raises EncodeError: an operand lies outside the domain of its field.
    """
    fmt = format_of(ins)
    operands = {field.name: getattr(ins, field.name) for field in fmt.fields}
    word = fmt.value
    for field in fmt.fields:
        try:
            bits = field.domain_for(operands).to_bits(operands[field.name], field.width)
        except _Reject as reject:
            raise EncodeError(fmt.mnemonic, field.name, operands[field.name], str(reject)) from None
        word |= bits << field.lo
    return word


def decode(word: int) -> Instruction:
    """Decode a 32 bit word into the instruction it encodes.

    :raises DecodeError: the word matches no format, or a field holds a code
        outside its domain.
    """
    if not _is_int(word):
        raise TypeError(f"not an instruction word: {word!r}")
    if not 0 <= word <= WORD_MASK:
        raise DecodeError(word, "not a 32 bit word")
    for fmt in FORMATS:
        if word & fmt.mask != fmt.value:
            continue
        operands: Dict[str, Any] = {}
        for field in fmt.fields:
            bits = (word & field.mask) >> field.lo
            try:
                operands[field.name] = field.domain_for(operands).from_bits(bits, field.width)
            except _Reject as reject:
                raise DecodeError(word, f"{fmt.mnemonic}.{field.name}: {reject}") from None
        return fmt.cls(**operands)
    raise DecodeError(word, "the fixed bits match no instruction")
