# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Expand a syntax tree into kernel IR (:mod:`ptmc.kernel.ir`).

What is left after expansion is what becomes instructions: compile time
values are computed, functions are inlined, names are resolved to the
parameters and variables of the proc, and every surface form is written as
the kernel construct it stands for.  The checks of the kernel (capacity,
time, ownership) are not repeated here: they run on the IR.

**Variables.**  ``let v: T [in P] [= e]`` is a ``reg`` binding of the IR,
declared where the ``let`` stands, followed by the tick of ``v = e``.  ``T``
gives the width, 32 or 16 bits, and that is all the expansion needs of it.
The register of a variable without ``in`` is not known here: its
:class:`~ptmc.kernel.ir.RegDecl` holds a placeholder, and the variable is
listed in :class:`Expanded` for :mod:`ptmc.frontend.allocate`, which picks
the register and moves the declaration and the end of each binding to where
its value is in use.  The IR of this module has no ``drop``.

**Names.**  A name is looked up in the block that uses it, then in the
blocks around it, then among the items of the source file, then in the
standard library (``std.ptm``), which an item of the same name shadows.  The
body of a function sees its parameters and the items, not the names of its
caller.  Two items of one file, or two parameters of one list, cannot share
a name, and a variable or an instant declared in the proc itself shares it
with no parameter and no other declaration of the proc, in whatever block
(E0104): an inner block does not shadow a name of the proc.

**Compile time values** are integers, counts of cycles (``3cyc``) and
truth values.  An integer is a signed 64 bit number: an operation whose
result does not fit is an error, and so is a division by zero; ``/``
truncates toward zero and ``%`` takes the sign of the dividend.  Cycles add
to cycles and scale by integers; a ``static_assert`` bound and the ``time``
of a signature are cycles, a ``hold`` or an ``idle`` is an integer or
cycles.  A ``comptime for`` runs at most :data:`MAX_ROUNDS` rounds.

**Effects.**  All effects of a ``tick { }`` must fit in one instruction.  A register
update is ``dst = src op k``, ``dst op= k``, ``dst = k`` (``ZERO + k``),
``dst = src`` (``src + 0``), ``dst += w`` (ACCUM) or ``dst = name(src[, k])``
for the operations without an operator, ``nop``, ``accum``, ``rev32``,
``rev16`` and ``rev8``.  ``src`` is a variable, the FIFO of an output
channel (``tx.fifo``) or the literal ``0``, which is the ZERO operand;
``dst`` is a variable or the FIFO of an input channel (``rx.fifo``).  ``-``
is ADD of the negated constant.  An update that one instruction does not
reach is E0819 in a ``tick { }`` when its constant is what does not fit, and
E0814 otherwise.  For a 16 bit destination every immediate is exact: the
result is cut to 16 bits, so a constant that is a number of 16 bits, signed
or not (``-0x8000..0xffff``), is taken modulo 2**16, and so is the negated
constant of ``-`` (:meth:`_Expander.const16`).  Any other constant is
refused (E0203) with the value written in the source.

**Assignments** outside a ``tick { }`` are computed into their destination,
one step of the source expression after another (:class:`_Chain`).  A step
is a constant operation or ``+ w``.  A step with a 32 bit constant that no
whole register instruction reaches writes the halves the constant changes,
and ``v = k`` writes the high half, then the low half.  The number
of instructions depends only on the statement, never on the registers the
allocation picks.  A form the machine has no instructions for is E0821.

**Conditions** are the tests of JMPs: a comparison of two registers or with
the ZERO operand, ``<=`` and ``>=`` as the opposite test with the arms
swapped, ``n-- == r`` and ``n-- != r`` likewise where the JMP skips the
branch (:meth:`_Expander.skipping`), ``&&`` and ``||`` where the branch
allows them (:meth:`_Expander.condition`).  A constant is loaded into a borrowed
register first: ``k`` or the constant next to it, so that the comparison is
one JMP where the statement uses it (:func:`_constant_test`).

**Borrowing.**  A value that is in no register when a statement needs it in
one goes through a variable of a fresh name, listed as borrowed in
:class:`Expanded`: the value a store passes through, the word a load into a
16 bit variable passes through, the constant of a comparison and the count
of a ``repeat``.  The allocation gives it a register free for the statement,
or for the whole loop of a loop condition or a ``repeat``.

**Claims.**  An assignment, a store, a condition and a ``repeat`` carry a
claim (:mod:`ptmc.verify.claims`): their meaning, from the source alone,
which :mod:`ptmc.verify.selection` checks on every build.  So does an
assignment among the effects of a ``tick { }``, of the one tick.  An update with a
FIFO operand and an operation without an operator are one instruction each
and carry none.

**Functions** are inlined at every call.  A node that comes from the body
of a function carries its position there and the calls it was reached
through, outermost first (:class:`~ptmc.diag.Loc`).  The value of a
function is the instant its last statement observes when that statement is
a ``wait``.  A variable or an instant declared in a function, or in a round
of a ``comptime`` block, gets a name of its own in the proc.  An effect
signature is checked at every call, on the body as it is inlined there: the
words with :func:`ptmc.kernel.rules.words`, the time with
:func:`ptmc.kernel.timing.analyse`, the registers against those the body
uses through a variable written ``in`` a register or through a shift
channel; a register the allocation picks is not known at the call.  The
checks of a signature leave no node in the IR.
"""

from __future__ import annotations

import dataclasses
import difflib
from dataclasses import dataclass
from typing import Any
from typing import Dict
from typing import Iterable
from typing import List
from typing import Optional
from typing import Sequence
from typing import Tuple
from typing import Union

from ..diag import CallSite
from ..diag import Diagnostic
from ..diag import Loc
from ..diag import Note
from ..diag import PtmcError
from ..kernel import ir
from ..kernel import rules
from ..kernel import timing
from ..machine import isa
from ..machine.chips import sf32lb57x as chip
from ..machine.isa import Cond
from ..machine.isa import Op
from ..machine.isa import OutAct
from ..machine.isa import Reg
from ..machine.params import Params
from ..verify import claims
from . import allocate
from . import syntax as s
from .allocate import Variable

#: Rounds a ``comptime for`` may run.
MAX_ROUNDS = 4096
INT_MIN = -(1 << 63)
INT_MAX = (1 << 63) - 1

_PLACES = {place.name: place for place in ir.PLACES}
_WIDTH = allocate.WIDTH
_HALF_OF = {Reg.XH: Reg.X, Reg.XL: Reg.X, Reg.YH: Reg.Y, Reg.YL: Reg.Y}
_REG_TYPES = {"u32": 32, "u16": 16}
#: Name of the variable a statement borrows, numbered as ``borrow#1``, ``borrow#2``: no source names it.
_BORROW = "borrow"
#: Why a statement borrows a register, for E0820.
_STORED = allocate.Borrow("the value this store passes through",
                          "a store of `mem[...]` or of a constant loads the value into X or Y first")
_STORED16 = allocate.Borrow("the value this store passes through",
                            "STM and STR store X or Y: a 16 bit value is copied into one of them first")
_LOADED16 = allocate.Borrow("the word this load passes through",
                            "LDM and LDR load X or Y: a 16 bit variable takes the word from one of them")
_COMPARED = allocate.Borrow("the constant this condition compares with",
                            "a JMP compares two registers, or a register with 0: the constant is loaded into a "
                            "register first")
_COUNTED = allocate.Borrow("the count of this `repeat`",
                           "the count is a register of its own, held from before the loop to its end")
#: Operator of ``src op k`` -> operation of SET.
_SET_OPS = {"+": Op.ADD, "-": Op.ADD, "^": Op.XOR, "&": Op.AND, "|": Op.OR, "<<": Op.LSL, ">>": Op.LSR}
_COMPOUND = {"+=": "+", "-=": "-", "^=": "^", "&=": "&", "|=": "|", "<<=": "<<", ">>=": ">>", "*=": "*", "/=": "/",
             "%=": "%"}
#: Operations of SET that have no operator.
INTRINSICS = {"nop": Op.NOP, "accum": Op.ACCUM, "rev32": Op.REV32, "rev16": Op.REV16, "rev8": Op.REV8}
_PIN_ACTS = {"high": OutAct.H, "low": OutAct.L, "toggle": OutAct.R}
_RELATIONS = {"==": ir.Relation.EQ, ">=": ir.Relation.GE, "<=": ir.Relation.LE}
#: Operators of a value computed into a register, and those whose operands may swap.
_ARITH = ("+", "-", "^", "|", "&", "<<", ">>", "*", "/", "%")
_COMMUTATIVE = ("+", "^", "|", "&", "*")
#: Comparison -> the comparison with its operands swapped.
_MIRROR = {"==": "==", "!=": "!=", "<": ">", ">": "<", "<=": ">=", ">=": "<="}
_CONDS = {"==": Cond.EQ, "!=": Cond.NEQ, "<": Cond.LT, ">": Cond.GT}
#: A comparison that decrements -> the one that holds exactly when it does not.
_DEC_OPPOSITE = {Cond.EQDEC: Cond.NEQDEC, Cond.NEQDEC: Cond.EQDEC}
_TWO_REGISTERS = ("two registers can be added (`a + b`) and compared (`a < b`); no instruction subtracts, masks or "
                  "shifts one register by another")
_PADS = {member.name: member.value - isa.WaitSrc.PA00.value for member in isa.WaitSrc if member.name.startswith("PA")}

# ---- values -------------------------------------------------------------------


@dataclass(frozen=True)
class Num:
    """A compile time number; ``cycles`` when it counts core clock cycles."""

    value: int
    cycles: bool = False


@dataclass(frozen=True)
class Pins:
    """An :class:`~ptmc.kernel.ir.In` or :class:`~ptmc.kernel.ir.Out` parameter, or pin ``index`` of one."""

    param: str
    kind: type
    width: int
    index: Optional[int] = None

    @property
    def single(self) -> bool:
        return self.index is not None or self.width == 1

    def ref(self) -> ir.PinRef:
        return ir.PinRef(self.param, self.index or 0)


@dataclass(frozen=True)
class Chan:
    param: str
    kind: type


@dataclass(frozen=True)
class FifoOf:
    """``chan.fifo``."""

    chan: Chan


@dataclass(frozen=True)
class EventH:
    param: str


@dataclass(frozen=True)
class RegH:
    """A variable."""

    #: Name of the binding in the IR.
    name: str
    #: 32 or 16.
    bits: int


@dataclass(frozen=True)
class InstantH:
    name: str


@dataclass(frozen=True)
class Signal:
    """A waitable only signal: a trigger source, a pad or a FIFO flag; ``what`` names it in a message."""

    signal: Any
    what: str
    fact: str


@dataclass(frozen=True)
class Item:
    """An item of a source file: :class:`~ptmc.frontend.syntax.Const`, ``Fn``, ``Proc`` or ``Instance``."""

    node: Any


class _Poison:
    """Value of something whose definition was in error: its uses report nothing more."""


POISON = _Poison()


def describe(value: Any) -> str:
    if isinstance(value, bool):
        return "the truth value " + ("`true`" if value else "`false`")
    if isinstance(value, Num):
        return f"the number of cycles `{value.value}cyc`" if value.cycles else f"the integer `{value.value}`"
    if isinstance(value, Pins):
        kind = value.kind.__name__
        if value.index is not None:
            return f"pin {value.index} of the {kind} parameter `{value.param}`"
        return f"the {kind}<{value.width}> parameter `{value.param}`"
    if isinstance(value, Chan):
        return f"the {value.kind.__name__} channel `{value.param}`"
    if isinstance(value, FifoOf):
        return f"the FIFO of `{value.chan.param}`"
    if isinstance(value, EventH):
        return f"the event parameter `{value.param}`"
    if isinstance(value, RegH):
        return f"the variable `{value.name}`"
    if isinstance(value, InstantH):
        return f"the instant `{value.name}`"
    if isinstance(value, Signal):
        return value.what
    if isinstance(value, Item):
        kind = {s.Const: "constant", s.Fn: "function", s.Proc: "proc", s.Instance: "instance"}[type(value.node)]
        return f"the {kind} `{value.node.name}`"
    return "nothing a program can use"


class _Abort(Exception):
    """The construct at hand is in error and has been reported; drop it and go on with the next."""


class Env:
    """Names of a block: what each stands for, falling back to the blocks around it."""

    def __init__(self, parent: Optional["Env"] = None) -> None:
        self.parent = parent
        self.names: Dict[str, Any] = {}

    def lookup(self, name: str) -> Any:
        env: Optional[Env] = self
        while env is not None:
            if name in env.names:
                return env.names[name]
            env = env.parent
        return None

    def all_names(self) -> List[str]:
        out: List[str] = []
        env: Optional[Env] = self
        while env is not None:
            out += env.names
            env = env.parent
        return out


@dataclass(frozen=True)
class _Frame:
    """Where an expansion stands: the calls it is inside, and how declared names are named."""

    calls: Tuple[CallSite, ...] = ()
    #: The function inlined innermost, None in the proc itself.
    fn: Optional[str] = None
    #: Loops entered since that function started.
    loops: int = 0
    #: Functions being inlined, outermost first.
    stack: Tuple[str, ...] = ()
    #: Inside the body of a function or of a ``comptime`` block, whose names get a name of their own.
    prefix: str = ""
    comptime: bool = False
    #: :attr:`ptmc.diag.Loc.rounds` of the nodes expanded here.
    rounds: Tuple[Tuple[int, int, int, int], ...] = ()

    def at(self, loc: Loc) -> Loc:
        return Loc(loc.file, loc.line, loc.col, self.calls, self.rounds)


def _written(expr: s.Expr) -> str:
    """Source text of a name, a member or an index, as far as a hint needs it."""
    if isinstance(expr, s.Name):
        return expr.name
    if isinstance(expr, s.Member):
        return f"{_written(expr.base)}.{expr.name}"
    if isinstance(expr, s.Index) and isinstance(expr.index, s.Number):
        return f"{_written(expr.base)}[{expr.index.text}]"
    return "..."


def _text(expr: s.Expr) -> str:
    """Source text of an expression, spaced as written in the documents, for a message."""
    if isinstance(expr, s.Number):
        return expr.text
    if isinstance(expr, s.Bool):
        return "true" if expr.value else "false"
    if isinstance(expr, s.Name):
        return expr.name
    if isinstance(expr, s.Now):
        return "now"
    if isinstance(expr, s.Unary):
        return expr.op + _text(expr.operand)
    if isinstance(expr, s.Binary):
        sides = [f"({_text(side)})" if isinstance(side, s.Binary) else _text(side) for side in (expr.left, expr.right)]
        return f"{sides[0]} {expr.op} {sides[1]}"
    if isinstance(expr, s.Index):
        return f"{_text(expr.base)}[{_text(expr.index)}]"
    if isinstance(expr, s.Member):
        return f"{_text(expr.base)}.{expr.name}"
    if isinstance(expr, s.Call):
        return f"{_text(expr.callee)}({', '.join(_text(arg) for arg in expr.args)})"
    if isinstance(expr, s.Decrement):
        return f"{_text(expr.operand)}--"
    if isinstance(expr, s.Group):
        return f"({', '.join(_text(item) for item in expr.items)})"
    return f"mem[{_text(expr.address)}]"


def _suggest(name: str, names: Iterable[str]) -> Optional[str]:
    close = difflib.get_close_matches(name, sorted(set(names)), n=1)
    return f"did you mean `{close[0]}`?" if close else None


# ---- the constant of a SET with a 32 bit destination ----------------------------
# A register update means its value at the width of its destination, sums wrapping at 2**32.  SET
# has a 16 bit immediate, which the machine model widens for a 32 bit destination: ADD as
# Params.add_sign_extends says (P10), XOR and OR with zeros above it, and AND only changes bits
# 15..0 (P23, ptmc.machine.step._set).  A step is one SET when one of them gives its value for
# every value of the source; otherwise it is written by halves (_Expander.const_op), never rounded.

MASK32 = 0xFFFFFFFF
_UPPER = 0xFFFF0000
#: Smallest and largest constant that names a 32 bit value, as a signed or as an unsigned number.
CONST32_MIN = -(1 << 31)


def _signed32(value: int) -> int:
    return value - (1 << 32) if value >> 31 else value


def _hex(value: int) -> str:
    return f"-{-value:#x}" if value < 0 else f"{value:#x}"


def _add_imm(delta: int, sign_extends: bool) -> Optional[int]:
    """The immediate of the ADD that adds ``delta`` (mod 2**32) to a 32 bit register, None when there is none."""
    if delta <= (0x7FFF if sign_extends else 0xFFFF):
        return delta
    if sign_extends and delta >= 0xFFFF8000:
        return delta & 0xFFFF
    return None


def exact_set(symbol: Optional[str], k32: int, narrow: bool, sign_extends: bool) -> Optional[Tuple[Op, int]]:
    """Operation and immediate of the SET that writes ``src symbol k32`` exactly into a 32 bit register.

    :param symbol: ``+``, ``-``, ``^``, ``&`` or ``|``; None for ``dst = k32``, which ADD or OR from ZERO loads
    :param k32: the constant, 0..0xFFFFFFFF
    :param narrow: the source is ZERO or a 16 bit register, whose bits 31..16 are 0 (P26)
    :param sign_extends: ``Params.add_sign_extends``
    :return: None when no SET gives that value for every value of the source
    """
    if symbol in (None, "+", "-"):
        delta = (-k32) & MASK32 if symbol == "-" else k32
        imm = _add_imm(delta, sign_extends)
        if imm is not None:
            return Op.ADD, imm
        if symbol is None and k32 <= 0xFFFF:
            return Op.OR, k32
        return None
    if symbol in ("^", "|"):
        return (_SET_OPS[symbol], k32) if k32 <= 0xFFFF else None
    if narrow or k32 & _UPPER == _UPPER:
        return Op.AND, k32 & 0xFFFF
    return None


def misread(symbol: Optional[str], k32: int, written: Optional[str], sign_extends: bool) -> str:
    """Message of E0819: how the machine reads the immediate of SET, and where that differs from ``k32``.

    :param written: the destination as written; None for the register a store borrows
    """
    if symbol is None:
        into = "the register the store borrows" if written is None else f"the 32 bit `{written}`"
        if sign_extends:
            return (f"no SET loads {k32:#x} into {into}: from 0, OR gives 0..0xffff, and ADD, which sign extends its "
                    "16 bit immediate (P10), also 0xffff8000..0xffffffff")
        return (f"no SET loads {k32:#x} into {into}: from 0, OR and ADD give 0..0xffff, ADD does not sign extend its "
                "16 bit immediate (P10)")
    if symbol in ("+", "-"):
        delta = _signed32((-k32) & MASK32 if symbol == "-" else k32)
        if sign_extends:
            if 0x8000 <= delta <= 0xFFFF:
                return (f"the immediate {delta:#x} adds {_hex(delta - 0x10000)} to the 32 bit `{written}`, not "
                        f"{delta:#x}: ADD sign extends it (P10), so one SET adds -0x8000..0x7fff")
            return (f"one SET adds -0x8000..0x7fff to the 32 bit `{written}`, and this adds {_hex(delta)}: ADD sign "
                    "extends its 16 bit immediate (P10)")
        if -0x8000 <= delta < 0:
            return (f"the immediate {delta & 0xFFFF:#x} adds {delta & 0xFFFF:#x} to the 32 bit `{written}`, not "
                    f"{_hex(delta)}: ADD does not sign extend it (P10), so one SET adds 0..0xffff")
        return (f"one SET adds 0..0xffff to the 32 bit `{written}`, and this adds {_hex(delta)}: ADD does not sign "
                "extend its 16 bit immediate (P10)")
    if symbol in ("^", "|"):
        name = "XOR" if symbol == "^" else "OR"
        return (f"{name} takes its 16 bit immediate with zeros above it (P23): it leaves bits 31..16 of the 32 bit "
                f"`{written}` as they are, and `{symbol} {k32:#x}` changes some of them")
    return (f"AND only changes bits 15..0 of its 32 bit source (P23): the immediate {k32 & 0xFFFF:#x} ANDs with "
            f"{(k32 & 0xFFFF) | _UPPER:#x}, and `& {k32:#x}` also clears bits above them")


# ---- values computed into a register, and comparisons ---------------------------


@dataclass(frozen=True)
class _Step:
    """One step of a value computed into its destination: ``op const``, or ``+ var``."""

    #: ``+ - ^ | & << >>``; ``* / %`` by a power of two are a shift or a mask by now.
    op: str
    const: int = 0
    var: Optional[ir.Named] = None


@dataclass(frozen=True)
class _Chain:
    """A value as the expansion computes it: from ``base``, or from the constant ``load``, through ``steps``."""

    #: A variable or the OFIFO; None when the value starts from ``load``.
    base: Optional[ir.RegOperand]
    load: Optional[int]
    steps: Tuple[_Step, ...]


@dataclass(frozen=True)
class _Leaf:
    """One comparison of a condition, as the test of a JMP.

    ``negated`` when the JMP tests the opposite of the comparison: ``a <= b``
    is tested as ``a > b``.  ``strict`` and ``equal`` are then the two tests
    whose either one holds when the comparison does, ``a < b`` and ``a == b``.
    """

    test: ir.Test
    negated: bool
    claim: claims.Cond
    strict: Optional[ir.Test] = None
    equal: Optional[ir.Test] = None


@dataclass(frozen=True)
class _Constant:
    """A comparison of ``name`` with the constant ``k``, whose JMP waits for where the condition is used.

    :meth:`_Expander.resolve` picks the constant to load and the test once the statement knows whether
    its JMP tests the comparison or its opposite.
    """

    name: ir.Named
    op: str
    k: int
    decrement: bool
    claim: claims.Compare
    loc: Loc


#: Where a condition is used, which decides what its JMP has to test.  ``SKIP``: an ``if`` without
#: ``else`` jumps over its branch when the condition fails, and so does each part of ``&&``.  ``JUMP``:
#: a loop condition, a branch that is one ``break`` or ``continue``, and each part of ``||`` jump when it
#: holds.  ``EITHER``: an ``if`` with ``else`` swaps its arms as the test needs.
SKIP, JUMP, EITHER = "skip", "jump", "either"


def _constant_test(op: str, k: int, position: str) -> Tuple[str, int]:
    """The comparison a JMP makes for ``register op k``: ``(op, constant)``, ``op`` being ``<=`` or ``>=``
    when the JMP tests the opposite (``> constant`` or ``< constant``), as :meth:`_Expander.compare_leaf`
    reads them.

    There is a JMP for ``==``, ``!=``, ``<`` and ``>``, none for ``<=`` and ``>=`` (rules.negation).  A
    comparison is tested as itself where it jumps when it holds, and as its opposite where it skips:
    ``< k`` as ``< k`` there and as ``> k - 1`` failing here, and so on with the constant next to ``k``.
    ``> 0``, ``>= 1``, ``< 1`` and ``<= 0`` load no constant: where that form would load 1 they are
    ``!= 0`` and ``== 0``.  A comparison that is always true or always false has no constant next to
    ``k`` on one side, and takes the other form there.
    """
    if op in ("==", "!="):
        return op, k
    direct = {"<": ("<", k), ">": (">", k), "<=": ("<", k + 1), ">=": (">", k - 1)}[op]
    opposite = {"<": ("<=", k - 1), ">": (">=", k + 1), "<=": ("<=", k), ">=": (">=", k)}[op]
    first, other = (opposite, direct) if position == SKIP else (direct, opposite)
    zero = {(">", 0): "!=", (">=", 1): "!=", ("<", 1): "==", ("<=", 0): "=="}.get((op, k))
    if zero is not None and first[1] != 0:
        return zero, 0
    return first if 0 <= first[1] <= MASK32 else other


def _own(block: ir.Block, kinds: Any) -> bool:
    """Whether ``block`` holds a statement of ``kinds`` outside the loops nested in it: a jump of its own loop."""
    for stmt in block:
        if isinstance(stmt, kinds):
            return True
        if isinstance(stmt, ir.If) and (_own(stmt.then, kinds) or _own(stmt.orelse, kinds)):
            return True
    return False


# ---- the expansion ------------------------------------------------------------


class _Expander:
    def __init__(self, params: Params, timed: bool = False) -> None:
        self.params = params
        #: Whether the time a signature promises is asserted on every call of the function.
        self.timed = timed
        self.found: List[Diagnostic] = []
        self.top = Env()
        self.consts: Dict[int, Any] = {}
        self.evaluating: List[s.Const] = []
        # state of the proc being expanded
        self.declared: set = set()
        #: Register of each variable written ``in`` one, by its name in the IR.
        self.places: Dict[str, Reg] = {}
        #: Bits of each variable, by its name in the IR.
        self.widths: Dict[str, int] = {}
        self.variables: List[Variable] = []
        #: What each statement the expansion wrote as instructions means, for ptmc.verify.selection.
        self.claims: List[claims.Claim] = []
        #: Most ticks one source statement takes to write each binding, by its name in the IR.
        self.updates: Dict[str, int] = {}
        #: Expanding the effects of a ``tick { }``, which are one instruction.
        self.in_tick = False
        #: The binding, the meaning and the position of each assignment of the ``tick { }`` being expanded,
        #: claimed of the tick once it is made.
        self.tick_meanings: List[Tuple[str, claims.Value, Loc]] = []
        self.ir_params: Tuple[ir.Param, ...] = ()
        #: What each name declared in the proc being expanded itself is, and where it is declared.
        self.proc_names: Dict[str, Tuple[str, Loc]] = {}
        self.reported_fns: set = set()

    # ---- diagnostics ----------------------------------------------------------

    def report(self, code: str, message: str, loc: Loc, notes: Sequence[Note] = (), hint: Optional[str] = None) -> None:
        diagnostic = Diagnostic(code, message, loc, tuple(notes), hint)
        if diagnostic not in self.found:
            self.found.append(diagnostic)

    def error(self, code: str, message: str, loc: Loc, notes: Sequence[Note] = (),
              hint: Optional[str] = None) -> _Abort:
        self.report(code, message, loc, notes, hint)
        return _Abort()

    # ---- items ----------------------------------------------------------------

    def items(self, tree: s.File, shadowing: bool) -> None:
        seen: Dict[str, Loc] = {}
        for item in tree.items:
            if item.name in seen:
                self.report("E0802", f"`{item.name}` is defined twice in {tree.name}", item.name_loc,
                            [Note("first defined here", seen[item.name])])
                self.top.names[item.name] = POISON
                continue
            seen[item.name] = item.name_loc
            if shadowing or item.name not in self.top.names:
                self.top.names[item.name] = Item(item)

    def unit(self, tree: s.File, std: s.File) -> "Expanded":
        self.items(std, shadowing=False)
        self.items(tree, shadowing=True)
        procs: Dict[str, Optional[ir.Proc]] = {}
        variables: Dict[str, Tuple[Variable, ...]] = {}
        made: Dict[str, Tuple[claims.Claim, ...]] = {}
        for item in tree.items:
            if isinstance(item, s.Proc) and getattr(self.top.names.get(item.name), "node", None) is item:
                procs[item.name] = self.proc(item)
                variables[item.name] = tuple(self.variables)
                made[item.name] = tuple(self.claims)
            elif isinstance(item, s.Const):
                self.const(item)
        instances = [item for item in tree.items if isinstance(item, s.Instance)]
        instance = None
        if not instances:
            self.report("E0908", f"{tree.name} has no instance: nothing says which proc to compile, on which pins",
                        Loc(tree.name, 1, 1), hint="add `instance name = proc(param = CH0, ...)`")
        elif len(instances) > 1:
            self.report("E0908", f"{tree.name} has a second instance: a file holds one, the system of several cores "
                        "is v3", instances[1].loc, [Note("the first instance", instances[0].loc)])
        else:
            try:
                instance = self.instance(instances[0], procs)
            except _Abort:
                pass
        if self.found:
            raise PtmcError(self.found)
        assert instance is not None
        return Expanded(ir.Unit(procs[instance.proc], instance), variables[instance.proc], made[instance.proc])

    def const(self, const: s.Const) -> Any:
        key = id(const)
        if key in self.consts:
            return self.consts[key]
        if any(each is const for each in self.evaluating):
            chain = self.evaluating[self.evaluating.index(const):]
            raise self.error("E0808", f"the constant `{const.name}` is defined in terms of itself", const.name_loc,
                             [Note(f"through `{each.name}`", each.name_loc) for each in chain[1:]])
        self.evaluating.append(const)
        try:
            value = self.value(const.value, self.top, _Frame())
            if not isinstance(value, (Num, bool)):
                raise self.error("E0806", f"a constant is a number, a number of cycles or a truth value, "
                                 f"and this is {describe(value)}", const.value.loc)
        except _Abort:
            value = POISON
        finally:
            self.evaluating.pop()
        self.consts[key] = value
        return value

    # ---- compile time values --------------------------------------------------

    def lookup(self, name: str, env: Env, loc: Loc) -> Any:
        value = env.lookup(name)
        if value is None:
            raise self.error("E0801", f"`{name}` is not defined", loc, hint=_suggest(name, env.all_names()))
        if isinstance(value, Item) and isinstance(value.node, s.Const):
            value = self.const(value.node)
        if value is POISON:
            raise _Abort()
        return value

    def checked(self, value: int, loc: Loc, what: str) -> int:
        if not INT_MIN <= value <= INT_MAX:
            raise self.error("E0804", f"{what} does not fit a signed 64 bit integer", loc,
                             notes=[Note("compile time integers are signed 64 bit numbers")])
        return value

    def value(self, expr: s.Expr, env: Env, frame: _Frame) -> Any:
        if isinstance(expr, s.Number):
            return Num(self.checked(expr.value, frame.at(expr.loc), f"`{expr.text}`"), expr.suffix == "cyc")
        if isinstance(expr, s.Bool):
            return expr.value
        if isinstance(expr, s.Name):
            if expr.name in ("trigger", "pad"):
                raise self.error("E0803", f"`{expr.name}` names a set of signals; write `{expr.name}.NAME`",
                                 frame.at(expr.loc))
            return self.lookup(expr.name, env, frame.at(expr.loc))
        if isinstance(expr, s.Now):
            raise self.error("E0806", "`now` is the boundary at which the next instruction starts: it is captured "
                             "with `let t = now` and compared in `static_assert(now - t ...)`", frame.at(expr.loc))
        if isinstance(expr, s.Unary):
            return self.unary(expr, env, frame)
        if isinstance(expr, s.Binary):
            return self.binary(expr, env, frame)
        if isinstance(expr, s.Index):
            base = self.value(expr.base, env, frame)
            if not isinstance(base, Pins) or base.index is not None:
                raise self.error("E0803", f"{describe(base)} has no pins to index", frame.at(expr.loc))
            index = self.integer(expr.index, env, frame)
            if not 0 <= index < base.width:
                raise self.error("E0806", f"`{base.param}` has the pins 0..{base.width - 1}, not {index}",
                                 frame.at(expr.index.loc))
            return Pins(base.param, base.kind, 1, index)
        if isinstance(expr, s.Member):
            return self.member(expr, env, frame)
        if isinstance(expr, s.Call):
            raise self.error("E0806", "a call is no compile time value: a function is called as a statement, or "
                             "as `let t = f(...)` for the instant it returns", frame.at(expr.loc))
        raise self.error("E0806", "this is no value", frame.at(expr.loc))

    def member(self, expr: s.Member, env: Env, frame: _Frame) -> Any:
        loc = frame.at(expr.name_loc)
        if isinstance(expr.base, s.Name) and expr.base.name == "trigger":
            if expr.name not in chip.TRIGGERS:
                raise self.error("E0801", f"the {chip.NAME} has no trigger source `{expr.name}`", loc,
                                 hint=_suggest(expr.name, chip.TRIGGERS))
            return Signal(ir.Trigger(chip.TRIGGERS[expr.name]), f"the trigger source `{expr.name}`",
                          "a trigger source is a WAIT source, and a JMP tests registers, pins and events only")
        if isinstance(expr.base, s.Name) and expr.base.name == "pad":
            if expr.name not in _PADS:
                raise self.error("E0801", f"there is no pad `{expr.name}`: the pads are PA00..PA{len(_PADS) - 1:02d}",
                                 loc, hint=_suggest(expr.name, _PADS))
            return Signal(ir.Pad(_PADS[expr.name]), f"the pad `{expr.name}`",
                          "a pad is a WAIT source, and a JMP tests registers, pins and events only")
        base = self.value(expr.base, env, frame)
        if isinstance(base, Chan) and expr.name == "fifo":
            return FifoOf(base)
        if isinstance(base, Chan) and expr.name in ("full", "empty"):
            fifo = "IFIFO" if base.kind is ir.ShiftIn else "OFIFO"
            return Signal(ir.FifoFlag(base.param, ir.Flag[expr.name.upper()]), f"the {fifo} flag `{base.param}."
                          f"{expr.name}`", f"the status of a FIFO is a WAIT source, and a JMP has no FIFO operand")
        raise self.error("E0803", f"{describe(base)} has no member `{expr.name}`", loc)

    def unary(self, expr: s.Unary, env: Env, frame: _Frame) -> Any:
        operand = self.value(expr.operand, env, frame)
        loc = frame.at(expr.loc)
        if expr.op == "!":
            if not isinstance(operand, bool):
                raise self.error("E0806", f"`!` takes a truth value, and this is {describe(operand)}", loc)
            return not operand
        if not isinstance(operand, Num) or (expr.op == "~" and operand.cycles):
            raise self.error("E0806", f"`{expr.op}` takes {'an integer' if expr.op == '~' else 'a number'}, and "
                             f"this is {describe(operand)}", loc)
        if expr.op == "-":
            return Num(self.checked(-operand.value, loc, "the negation"), operand.cycles)
        return Num(~operand.value, False)

    def binary(self, expr: s.Binary, env: Env, frame: _Frame) -> Any:
        op = expr.op
        left = self.value(expr.left, env, frame)
        right = self.value(expr.right, env, frame)
        loc = frame.at(expr.op_loc)
        if op in ("&&", "||"):
            if not (isinstance(left, bool) and isinstance(right, bool)):
                raise self.error("E0806", f"`{op}` takes truth values, and these are {describe(left)} and "
                                 f"{describe(right)}", loc)
            return (left and right) if op == "&&" else (left or right)
        if op in ("==", "!="):
            if type(left) is not type(right) or not isinstance(left, (Num, bool)) or (
                    isinstance(left, Num) and left.cycles != right.cycles):
                raise self.error("E0806", f"`{op}` compares two values of one kind, and these are {describe(left)} "
                                 f"and {describe(right)}", loc)
            return (left == right) if op == "==" else (left != right)
        if not (isinstance(left, Num) and isinstance(right, Num)):
            bad = left if not isinstance(left, Num) else right
            raise self.error("E0806", f"`{op}` takes numbers, and this is {describe(bad)}", loc,
                             hint="a register is used by an effect, not computed with at compile time"
                             if isinstance(bad, RegH) else None)
        a, b = left.value, right.value
        if op in ("<", ">", "<=", ">="):
            if left.cycles != right.cycles:
                raise self.error("E0806", f"`{op}` compares {describe(left)} with {describe(right)}", loc)
            return {"<": a < b, ">": a > b, "<=": a <= b, ">=": a >= b}[op]
        if op in ("+", "-"):
            if left.cycles != right.cycles:
                raise self.error("E0806", f"`{op}` adds cycles to cycles and integers to integers, and these are "
                                 f"{describe(left)} and {describe(right)}", loc)
            return Num(self.checked(a + b if op == "+" else a - b, loc, "the result"), left.cycles)
        if op == "*":
            if left.cycles and right.cycles:
                raise self.error("E0806", "`*` multiplies cycles by an integer, not by cycles", loc)
            return Num(self.checked(a * b, loc, "the product"), left.cycles or right.cycles)
        if op in ("/", "%"):
            if right.cycles and not left.cycles:
                raise self.error("E0806", f"`{op}` divides by cycles only what counts cycles", loc)
            if b == 0:
                raise self.error("E0805", f"`{op}` by zero", loc)
            quotient = abs(a) // abs(b) * (1 if (a >= 0) == (b >= 0) else -1)
            if op == "/":
                return Num(self.checked(quotient, loc, "the quotient"), left.cycles and not right.cycles)
            return Num(a - quotient * b, left.cycles)
        if left.cycles or right.cycles:
            raise self.error("E0806", f"`{op}` takes integers, and cycles are counted, not bits", loc)
        if op in ("<<", ">>"):
            if not 0 <= b <= 63:
                raise self.error("E0804", f"a shift by {b} bits: a shift of a 64 bit integer is by 0..63", loc)
            return Num(self.checked(a << b, loc, "the shifted value") if op == "<<" else a >> b)
        return Num({"&": a & b, "|": a | b, "^": a ^ b}[op])

    def number(self, expr: s.Expr, env: Env, frame: _Frame, cycles: Optional[bool], what: str) -> Num:
        """A :class:`Num`; ``cycles`` True or False requires that kind, None takes either."""
        value = self.value(expr, env, frame)
        if not isinstance(value, Num) or (cycles is not None and value.cycles != cycles):
            expected = {True: "a number of cycles, such as `3cyc`", False: "an integer",
                        None: "an integer or a number of cycles"}[cycles]
            raise self.error("E0806", f"{what} is {expected}, and this is {describe(value)}", frame.at(expr.loc))
        return value

    def integer(self, expr: s.Expr, env: Env, frame: _Frame, what: str = "an index") -> int:
        return self.number(expr, env, frame, False, what).value

    def truth(self, expr: s.Expr, env: Env, frame: _Frame, what: str) -> bool:
        value = self.value(expr, env, frame)
        if not isinstance(value, bool):
            raise self.error("E0806", f"{what} is `true` or `false`, and this is {describe(value)}", frame.at(expr.loc))
        return value

    # ---- procs and parameters -------------------------------------------------

    def proc(self, proc: s.Proc) -> Optional[ir.Proc]:
        env = Env(self.top)
        frame = _Frame()
        self.declared = set()
        self.places = {}
        self.widths = {}
        self.variables = []
        self.claims = []
        self.updates = {}
        params: List[ir.Param] = []
        seen: Dict[str, Loc] = {}
        for param in proc.params:
            if param.name in seen:
                self.report("E0802", f"the parameter `{param.name}` is declared twice", param.loc,
                            [Note("first declared here", seen[param.name])])
                continue
            seen[param.name] = param.loc
            try:
                made, handle = self.param(param)
            except _Abort:
                env.names[param.name] = POISON
                continue
            params.append(made)
            env.names[param.name] = handle
        self.ir_params = tuple(params)
        self.proc_names = {name: ("a parameter", loc) for name, loc in seen.items()}
        try:
            psc = 0 if proc.psc is None else self.integer(proc.psc, env, frame, "the prescaler")
        except _Abort:
            psc = 0
        body = self.block(proc.body, env, frame)
        self.variables = [dataclasses.replace(variable, updates=self.updates.get(variable.name, 0))
                          for variable in self.variables]
        return ir.Proc(proc.name, tuple(params), tuple(body), proc.loc, proc.body.end, psc, place=proc.place,
                       name_loc=proc.name_loc)

    def type_args(self, ref: s.TypeRef, names: Sequence[str], required: Sequence[str]) -> Dict[str, s.Expr]:
        args: Dict[str, s.Expr] = {}
        for arg in ref.args or ():
            if arg.name is None or arg.name not in names:
                given = "an argument without a name" if arg.name is None else f"`{arg.name}`"
                raise self.error("E0816", f"{ref.name} takes {', '.join(f'`{n}`' for n in names)}, not {given}",
                                 arg.loc)
            if arg.name in args:
                raise self.error("E0816", f"`{arg.name}` is given twice", arg.loc)
            args[arg.name] = arg.value
        missing = [name for name in required if name not in args]
        if missing:
            raise self.error("E0816", f"{ref.name} needs {', '.join(f'`{n}`' for n in missing)}: what the channel "
                             "does is written in its type", ref.loc,
                             hint="for example ShiftIn<dir = Right, push_every = 32, block = false>")
        return args

    def width(self, ref: s.TypeRef) -> int:
        if not ref.args or len(ref.args) != 1 or ref.args[0].name is not None:
            raise self.error("E0816", f"{ref.name} takes its width, as in `{ref.name}<8>`", ref.loc)
        return self.integer(ref.args[0].value, self.top, _Frame(), "a width")

    def param(self, param: s.Param) -> Tuple[ir.Param, Any]:
        ref = param.type
        loc = param.loc
        if ref.name in ("In", "Out"):
            kind = ir.In if ref.name == "In" else ir.Out
            width = self.width(ref)
            return kind(param.name, width, loc), Pins(param.name, kind, width)
        if ref.name in ("ShiftIn", "ShiftOut"):
            every = "push_every" if ref.name == "ShiftIn" else "pop_every"
            args = self.type_args(ref, ("dir", every, "block", "extra_shift"), ("dir", every, "block"))
            direction = args["dir"]
            if not isinstance(direction, s.Name) or direction.name not in ("Left", "Right"):
                raise self.error("E0816", "`dir` is `Left` or `Right`", direction.loc)
            frame = _Frame()
            count = self.integer(args[every], self.top, frame, f"`{every}`")
            block = self.truth(args["block"], self.top, frame, "`block`")
            extra = self.integer(args["extra_shift"], self.top, frame, "`extra_shift`") if "extra_shift" in args else 0
            kind = ir.ShiftIn if ref.name == "ShiftIn" else ir.ShiftOut
            return kind(param.name, direction.name == "Right", count, block, extra, loc), Chan(param.name, kind)
        if ref.name == "Event" and ref.args is None:
            return ir.Event(param.name, loc), EventH(param.name)
        raise self.error("E0816", f"`{ref.name}` is no type of a proc parameter: In<n>, Out<n>, ShiftIn<...>, "
                         "ShiftOut<...> or Event", ref.loc)

    # ---- blocks and names -----------------------------------------------------

    def fresh(self, frame: _Frame, name: str, loc: Loc, pub: bool = False, kind: str = "a variable") -> str:
        """The name in the IR of ``kind``, a variable or an instant the source declares as ``name`` at ``loc``.

        One declared in the proc itself keeps its name, so a name is declared once in the proc, in whatever
        block, and is no parameter (E0104): two variables of one name would be one binding.  One declared in
        a function or in a round of a ``comptime`` block gets a name of its own.
        """
        if pub or (not frame.prefix and not frame.comptime):
            if name in self.proc_names:
                what, first = self.proc_names[name]
                raise self.error("E0104", f"`{name}` is declared twice in the proc", loc,
                                 [Note(f"first declared here, as {what}", first)],
                                 hint="a name stands for one binding in a proc; give this one another name")
            self.proc_names[name] = (kind, loc)
            self.declared.add(name)
            return name
        base = frame.prefix + name
        count = 1 if frame.comptime else 0
        made = f"{base}#{count}" if count else base
        while made in self.declared:
            count += 1
            made = f"{base}#{count}"
        self.declared.add(made)
        return made

    def block(self, block: s.Block, env: Env, frame: _Frame) -> List[ir.Stmt]:
        inner = Env(env)
        out: List[ir.Stmt] = []
        for stmt in block.stmts:
            try:
                out += self.stmt(stmt, inner, frame)
            except _Abort:
                pass
        return out

    def inlined(self, block: s.Block, env: Env, frame: _Frame) -> List[ir.Stmt]:
        """The statements of a block that is no block of the IR: the body of a function or of a ``comptime``.

        Its variables are declared in the block it is inlined into, under names of their own; where each
        of them stops holding its register is for the allocation to say.
        """
        return self.block(block, env, frame)

    def declare(self, env: Env, name: str, value: Any) -> None:
        env.names[name] = value

    # ---- statements -----------------------------------------------------------

    def stmt(self, stmt: s.Stmt, env: Env, frame: _Frame) -> List[ir.Stmt]:
        loc = frame.at(stmt.loc)
        if isinstance(stmt, s.VarDecl):
            try:
                return self.var_decl(stmt, env, frame)
            except _Abort:
                self.declare(env, stmt.name, POISON)
                raise
        if isinstance(stmt, s.Loop):
            return self.loop_stmt(stmt, env, frame)
        if isinstance(stmt, s.Repeat):
            return self.repeat_stmt(stmt, env, frame)
        if isinstance(stmt, s.If):
            return self.if_stmt(stmt, env, frame)
        if isinstance(stmt, (s.Break, s.Continue)):
            word = "break" if isinstance(stmt, s.Break) else "continue"
            if frame.fn is not None and frame.loops == 0:
                raise self.error("E0817", f"`{word}` would leave the function `{frame.fn}`: a function is inlined, "
                                 "and a loop of its caller is no loop of the function", loc,
                                 hint="return to the caller and let it decide")
            return [ir.Break(loc) if isinstance(stmt, s.Break) else ir.Continue(loc)]
        if isinstance(stmt, s.Wait):
            return [self.wait(stmt, env, frame, None)]
        if isinstance(stmt, s.Let):
            try:
                return self.let(stmt, env, frame)
            except _Abort:
                self.declare(env, stmt.name, POISON)
                raise
        if isinstance(stmt, s.StaticAssert):
            since = self.lookup(stmt.since, env, frame.at(stmt.since_loc))
            if not isinstance(since, InstantH):
                raise self.error("E0803", f"`now - {stmt.since}` counts the cycles since an instant, and "
                                 f"`{stmt.since}` is {describe(since)}", frame.at(stmt.since_loc))
            bound = self.number(stmt.bound, env, frame, True, "the bound of a time assertion")
            return [ir.StaticAssert(since.name, _RELATIONS[stmt.relation], bound.value, loc)]
        if isinstance(stmt, s.Idle):
            cycles = self.number(stmt.cycles, env, frame, None, "the length of an idle").value
            if cycles < 0:
                raise self.error("E0806", f"an idle of {cycles} cycles: an idle lasts 0 cycles or more",
                                 frame.at(stmt.cycles.loc))
            return [ir.idle(cycles, loc)]
        if isinstance(stmt, s.Tick):
            effects = []
            failed = False
            self.in_tick = True
            self.tick_meanings = []
            try:
                for effect in stmt.effects:
                    try:
                        effects.append(self.effect(effect, env, frame))
                    except _Abort:
                        failed = True
            finally:
                self.in_tick = False
            hold = self.hold(stmt.hold, env, frame)
            if failed:
                raise _Abort()
            made = [ir.Tick(tuple(effects), hold, loc)]
            for name, meaning, at in self.tick_meanings:
                self.claims.append(claims.Assign(name, self.widths[name], meaning, tuple(made), at))
            self.note(made)
            return made
        if isinstance(stmt, s.ComptimeFor):
            lo = self.integer(stmt.lo, env, frame, "a bound of `comptime for`")
            hi = self.integer(stmt.hi, env, frame, "a bound of `comptime for`")
            if hi - lo > MAX_ROUNDS:
                raise self.error("E0815", f"this `comptime for` runs {hi - lo} rounds, more than the {MAX_ROUNDS} a "
                                 "compile time loop may run", loc)
            out: List[ir.Stmt] = []
            for value in range(lo, hi):
                round_env = Env(env)
                round_env.names[stmt.var] = Num(value)
                this = (len(frame.calls), stmt.loc.line, stmt.loc.col, value - lo)
                inner = dataclasses.replace(frame, comptime=True, rounds=frame.rounds + (this,))
                out += self.inlined(stmt.body, round_env, inner)
            return out
        if isinstance(stmt, s.ComptimeIf):
            chosen = stmt.then if self.truth(stmt.cond, env, frame, "the condition of `comptime if`") else stmt.orelse
            if chosen is None:
                return []
            return self.inlined(chosen, env, dataclasses.replace(frame, comptime=True))
        if isinstance(stmt, s.Assign):
            made = self.assignment(stmt, env, frame)
            self.note(made)
            return made
        if isinstance(stmt, s.CallStmt) and isinstance(stmt.call.callee, s.Name):
            return self.inline(stmt.call, env, frame, want_value=False)[0]
        return [ir.Tick((self.effect(stmt, env, frame),), 0, loc)]

    def var_decl(self, stmt: s.VarDecl, env: Env, frame: _Frame) -> List[ir.Stmt]:
        """The declaration of a variable, and the tick of its initial value when it has one."""
        if stmt.pub and frame.fn is not None:
            raise self.error("E0817", f"`pub let {stmt.name}` is declared in the function `{frame.fn}`: an exported "
                             "variable lives as long as the proc and is declared at its outermost level",
                             frame.at(stmt.loc))
        bits = _REG_TYPES.get(stmt.type)
        if bits is None:
            raise self.error("E0813", f"`{stmt.type}` is no type of a variable: `u32` or `u16`",
                             frame.at(stmt.type_loc))
        place = None
        if stmt.place is not None:
            place = _PLACES.get(stmt.place)
            if place is None:
                raise self.error("E0813", f"`{stmt.place}` is no register a variable can sit in: X, XH, XL, Y, YH, YL, "
                                 "A or B", frame.at(stmt.place_loc))
            if bits != _WIDTH[place]:
                raise self.error("E0813", f"`{stmt.name}` is declared `{stmt.type}`, and {place.name} holds "
                                 f"{_WIDTH[place]} bits", frame.at(stmt.type_loc),
                                 hint=f"declare it `u{_WIDTH[place]}`")
        name = self.fresh(frame, stmt.name, frame.at(stmt.loc), stmt.pub)
        self.widths[name] = bits
        if place is not None:
            self.places[name] = place
        decl = ir.RegDecl(name, allocate.placeholder(bits) if place is None else place, stmt.pub, frame.at(stmt.loc))
        self.variables.append(Variable(name, bits, place, stmt.pub, decl.loc, frame.at(stmt.name_loc)))
        self.declare(env, stmt.name, RegH(name, bits))
        if stmt.value is None:
            return [decl]
        made = self.assignment(s.Assign(s.Name(stmt.name, stmt.name_loc), "=", stmt.value, stmt.loc), env, frame)
        self.note(made)
        return [decl] + made

    def hold(self, expr: Optional[s.Expr], env: Env, frame: _Frame) -> int:
        return 0 if expr is None else self.number(expr, env, frame, None, "a hold").value

    def wait(self, stmt: s.Wait, env: Env, frame: _Frame, bind: Optional[str]) -> ir.Wait:
        until = self.until(stmt.until, env, frame, frame.at(stmt.wait_loc))
        return ir.Wait(until, self.hold(stmt.hold, env, frame), frame.at(stmt.loc), bind)

    def let(self, stmt: s.Let, env: Env, frame: _Frame) -> List[ir.Stmt]:
        loc = frame.at(stmt.loc)
        value = stmt.value
        if isinstance(value, s.Now):
            name = self.fresh(frame, stmt.name, loc, kind="an instant")
            out: List[ir.Stmt] = [ir.LetNow(name, loc)]
        elif isinstance(value, s.Wait):
            wait = self.wait(value, env, frame, None)
            name = self.fresh(frame, stmt.name, loc, kind="an instant")
            out = [dataclasses.replace(wait, bind=name)]
        elif isinstance(value, s.Call) and isinstance(value.callee, s.Name):
            out, index = self.inline(value, env, frame, want_value=True)
            name = self.fresh(frame, stmt.name, loc, kind="an instant")
            out[index] = dataclasses.replace(out[index], bind=name)
        else:
            written = _text(value)
            raise self.error("E0813", "a variable needs a type", frame.at(stmt.name_loc),
                             [Note(f"`let` without a type names an instant (`let t = now`), and `{written}` is not "
                                   "one")],
                             hint=f"`let {stmt.name}: u16 = {written}` puts it in A or B, `let {stmt.name}: u32 = "
                                  f"{written}` in X or Y")
        self.declare(env, stmt.name, InstantH(name))
        return out

    # ---- effects --------------------------------------------------------------

    def operand(self, expr: s.Expr, env: Env, frame: _Frame) -> Optional[ir.RegOperand]:
        """The register operand ``expr`` is, or None when it is none."""
        if isinstance(expr, s.Number) and expr.value == 0 and not expr.suffix:
            return ir.Const.ZERO
        if not isinstance(expr, (s.Name, s.Member)) or (isinstance(expr, s.Name) and expr.name in ("trigger", "pad")):
            return None
        if isinstance(expr, s.Name) and env.lookup(expr.name) is None:
            return None
        value = self.value(expr, env, frame)
        if isinstance(value, RegH):
            return ir.Named(value.name)
        if isinstance(value, FifoOf):
            if value.chan.kind is not ir.ShiftOut:
                raise self.error("E0803", f"a SET reads the OFIFO of an output channel, and `{value.chan.param}` "
                                 "is an input channel", frame.at(expr.loc),
                                 hint="the IFIFO is read by the CPU, not by the core")
            return ir.Fifo(value.chan.param)
        return None

    def imm16(self, value: int, op: Op) -> int:
        """The immediate of a SET with a 16 bit destination: ``-0x8000..-1`` of ADD as its two's complement.

        Anything else is the constant itself, for the capacity check to judge (E0203).
        """
        if op is Op.ADD and -0x8000 <= value < 0:
            value += 0x10000
        return value

    def const16(self, symbol: Optional[str], value: int, at: Loc) -> int:
        """The immediate of the SET that applies ``symbol value`` to a 16 bit destination, ``dst = value`` for
        None: the constant, or its negation for ``-``, modulo 2**16 when one of them is a number of 16 bits.

        Any other constant is left as it is for the capacity check to refuse (E0203) with that value; the
        negation of ``-`` is refused here, so that the message gives the constant of the source.
        """
        imm = -value if symbol == "-" else value
        if -0x8000 <= value <= 0xFFFF or -0x8000 <= imm <= 0xFFFF:
            return imm & 0xFFFF
        if symbol == "-":
            raise self.error("E0203", f"the constant {_hex(value)} does not fit the 16 bits of SET", at)
        return imm

    def const32(self, value: int, at: Loc, written: Optional[str]) -> int:
        """``value`` as the 32 bits it names: a signed or an unsigned number of 32 bits, else E0806."""
        if not CONST32_MIN <= value <= MASK32:
            into = "the register the statement borrows" if written is None else f"`{written}`"
            raise self.error("E0806", f"the constant {_hex(value)} does not fit the 32 bits of {into}", at)
        return value & MASK32

    def address(self, expr: s.Expr, env: Env, frame: _Frame) -> Tuple[Optional[ir.Named], int]:
        """``(base, offset)`` of ``mem[expr]``: a register plus a constant, or a constant address."""
        if isinstance(expr, s.Name):
            base = self.operand(expr, env, frame)
            if isinstance(base, ir.Named):
                return base, 0
        if isinstance(expr, s.Binary) and expr.op in ("+", "-"):
            base = self.operand(expr.left, env, frame) if isinstance(expr.left, s.Name) else None
            if isinstance(base, ir.Named):
                offset = self.integer(expr.right, env, frame, "the offset of a memory access")
                return base, -offset if expr.op == "-" else offset
        return None, self.integer(expr, env, frame, "a memory address")

    def target(self, expr: s.Expr, env: Env, frame: _Frame) -> Any:
        if isinstance(expr, (s.Name, s.Index, s.Member)):
            value = self.value(expr, env, frame)
            if isinstance(value, RegH):
                return ir.Named(value.name)
            if isinstance(value, FifoOf):
                if value.chan.kind is not ir.ShiftIn:
                    raise self.error("E0803", f"a SET pushes to the IFIFO of an input channel, and "
                                     f"`{value.chan.param}` is an output channel", frame.at(expr.loc),
                                     hint="the OFIFO is filled by the CPU, not by the core")
                return ir.Fifo(value.chan.param)
            if isinstance(value, Pins) and value.kind is ir.Out and value.single:
                return value
            if isinstance(value, Pins) and value.kind is ir.Out:
                raise self.error("E0803", f"`{value.param}` is {value.width} pins: drive one of them as "
                                 f"`{value.param}[i]`, or shift them out with `emit`", frame.at(expr.loc))
            raise self.error("E0803", f"{describe(value)} cannot be written", frame.at(expr.loc))
        raise self.form("this cannot be assigned: the left side is a variable, an output pin, `mem[...]` or the "
                        "FIFO of an input channel", frame.at(expr.loc))

    def form(self, message: str, loc: Loc, notes: Sequence[Note] = (), hint: Optional[str] = None) -> _Abort:
        """A statement or a predicate of a form the machine has no instructions for.

        In a ``tick { }``, which is one instruction, that is E0814; elsewhere E0821.
        """
        return self.error("E0814" if self.in_tick else "E0821", message, loc, notes, hint)

    def effect(self, stmt: s.Effect, env: Env, frame: _Frame) -> ir.Effect:
        """The one effect of ``stmt``, an effect of a ``tick { }`` or a statement that is no assignment."""
        loc = frame.at(stmt.loc)
        if isinstance(stmt, s.CallStmt):
            return self.call_effect(stmt.call, env, frame, loc)
        if isinstance(stmt.target, s.Mem):
            if stmt.op != "=":
                raise self.form(f"`mem[...] {stmt.op} ...` is no instruction: STM and STR store a register", loc)
            src = self.operand(stmt.value, env, frame)
            if not isinstance(src, ir.Named):
                raise self.form("STM and STR store a register, and this value is in none: storing it takes two "
                                "instructions, which are no effect of one tick", frame.at(stmt.value.loc),
                                hint="write the store outside `tick { }`, where it borrows a register for the value")
            base, offset = self.address(stmt.target.address, env, frame)
            return ir.Store(src, base, offset, loc)
        dst = self.target(stmt.target, env, frame)
        if isinstance(dst, Pins):
            act = _PIN_ACTS.get(stmt.value.name) if isinstance(stmt.value, s.Name) else None
            if stmt.op != "=" or act is None:
                raise self.form("a pin is driven `high`, `low` or `toggle`", frame.at(stmt.value.loc))
            return ir.PinAct(dst.ref(), act, loc)
        value = stmt.value
        if isinstance(value, s.Mem):
            if stmt.op != "=" or not isinstance(dst, ir.Named):
                raise self.form("LDM and LDR load a variable", loc)
            base, offset = self.address(value.address, env, frame)
            return ir.Load(dst, base, offset, loc)
        intrinsic = self.intrinsic(stmt, dst, env, frame, loc)
        if intrinsic is not None:
            return intrinsic
        chain = self.chain_of(stmt, dst, env, frame)
        effects = self.compute(dst, chain, loc, _written(stmt.target))
        if len(effects) == 1:
            meaning = self.assigned(stmt, dst, chain, env, frame)
            if self.in_tick and meaning is not None:
                self.tick_meanings.append((dst.name, meaning, loc))
            return effects[0]
        outside = f"outside `tick {{ }}` this assignment is {len(effects)} instructions"
        single = chain.base is not None and len(chain.steps) == 1 and chain.steps[0].var is None
        if (chain.load is not None and not chain.steps) or (single and chain.steps[0].op in "+-^|&"):
            symbol = None if chain.load is not None else chain.steps[0].op
            k32 = chain.load if chain.load is not None else chain.steps[0].const
            raise self.error("E0819", misread(symbol, k32 & MASK32, _written(stmt.target),
                                              self.params.add_sign_extends),
                             frame.at(stmt.value.loc), hint=outside)
        raise self.error("E0814", f"this assignment is {len(effects)} instructions, and a tick is one", loc,
                         hint=outside)

    def intrinsic(self, stmt: s.Assign, dst: ir.RegOperand, env: Env, frame: _Frame, loc: Loc
                  ) -> Optional[ir.RegUpdate]:
        """``dst = name(src[, k])`` for an operation without an operator; None for any other assignment."""
        value = stmt.value
        if stmt.op != "=" or not (isinstance(value, s.Call) and isinstance(value.callee, s.Name)
                                  and value.callee.name in INTRINSICS):
            return None
        op = INTRINSICS[value.callee.name]
        src = self.operand(value.args[0], env, frame) if value.args else None
        if src is None or len(value.args) > 2:
            raise self.form(f"`{value.callee.name}(src)` or `{value.callee.name}(src, k)` takes a register operand "
                            "and an optional constant", frame.at(value.loc))
        imm = self.imm16(self.integer(value.args[1], env, frame, "the constant of a register update"), op) \
            if len(value.args) == 2 else 0
        return ir.RegUpdate(dst, src, op, imm, loc)

    def call_effect(self, call: s.Call, env: Env, frame: _Frame, loc: Loc) -> ir.Effect:
        callee = call.callee
        if not isinstance(callee, s.Member):
            raise self.form("a call of a function is no effect of a tick: call it as a statement of its own",
                            frame.at(call.loc))
        name = callee.name
        if name == "set" and isinstance(callee.base, s.Group):
            events = [self.value(item, env, frame) for item in callee.base.items]
        else:
            events = [self.value(callee.base, env, frame)]
        base = events[0]

        def arity(count: int) -> None:
            if len(call.args) != count:
                raise self.error("E0809", f"`{name}` takes {count} argument{'s' if count != 1 else ''}, "
                                 f"{len(call.args)} given", frame.at(call.loc))

        if name == "set":
            arity(0)
            bad = [event for event in events if not isinstance(event, EventH)]
            if bad:
                raise self.error("E0803", f"`set` sets events, and this is {describe(bad[0])}", frame.at(call.loc))
            return ir.SetEvents(tuple(event.param for event in events), loc)
        if isinstance(base, Chan) and base.kind is ir.ShiftIn and name == "clear":
            arity(0)
            return ir.Clear(base.param, loc)
        if isinstance(base, Chan) and name in ("sample", "emit") and (name == "sample") == (base.kind is ir.ShiftIn):
            arity(1)
            group = self.value(call.args[0], env, frame)
            kind = ir.In if name == "sample" else ir.Out
            if not isinstance(group, Pins) or group.kind is not kind or group.index is not None:
                raise self.error("E0803", f"`{name}` shifts a whole {kind.__name__} parameter, and this is "
                                 f"{describe(group)}", frame.at(call.args[0].loc))
            made = ir.Sample if name == "sample" else ir.Emit
            return made(base.param, group.param, loc)
        raise self.error("E0803", f"{describe(base)} has no operation `{name}`", frame.at(callee.name_loc))

    # ---- assignments ----------------------------------------------------------

    def runtime(self, expr: s.Expr, env: Env) -> bool:
        """Whether ``expr`` reads a register, a FIFO or memory, so that it has no value at compile time."""
        if isinstance(expr, s.Name):
            return isinstance(env.lookup(expr.name), RegH)
        if isinstance(expr, s.Member):
            if expr.name == "fifo" and isinstance(expr.base, s.Name) and isinstance(env.lookup(expr.base.name), Chan):
                return True
            return self.runtime(expr.base, env)
        if isinstance(expr, (s.Mem, s.Decrement, s.Call)):
            return True
        if isinstance(expr, s.Unary):
            return self.runtime(expr.operand, env)
        if isinstance(expr, s.Binary):
            return self.runtime(expr.left, env) or self.runtime(expr.right, env)
        if isinstance(expr, s.Index):
            return self.runtime(expr.base, env) or self.runtime(expr.index, env)
        if isinstance(expr, s.Group):
            return any(self.runtime(item, env) for item in expr.items)
        return False

    def registers(self, expr: s.Expr, env: Env) -> List[RegH]:
        """The variables ``expr`` names."""
        if isinstance(expr, s.Name):
            value = env.lookup(expr.name)
            return [value] if isinstance(value, RegH) else []
        if isinstance(expr, s.Unary):
            return self.registers(expr.operand, env)
        if isinstance(expr, s.Binary):
            return self.registers(expr.left, env) + self.registers(expr.right, env)
        return []

    def variable(self, expr: s.Expr, env: Env, frame: _Frame) -> Optional[ir.Named]:
        """The variable ``expr`` names, or None."""
        if isinstance(expr, s.Name) and isinstance(env.lookup(expr.name), RegH):
            return ir.Named(env.lookup(expr.name).name)
        return None

    def chain(self, expr: s.Expr, env: Env, frame: _Frame) -> _Chain:
        """Compute ``expr`` in a register step by step.

        The value starts from a variable, the OFIFO or a constant, and each
        step applies a constant, or adds another variable.  A constant on the
        left of ``+ ^ | & *`` is moved to the right.
        """
        at = frame.at(expr.loc)
        if (isinstance(expr, s.Binary) and expr.op in _SET_OPS and self.operand(expr.left, env, frame) is ir.Const.ZERO
                and not self.runtime(expr.right, env)):
            # the literal 0 is the ZERO operand: `x = 0 ^ 5` is that XOR, not a load of 5;
            # shifts by 32 or more are not valid SET immediates (U2) and fold as constants below
            if expr.op not in ("<<", ">>") or self.integer(expr.right, env, frame, "the constant of a register update") < 32:
                return _Chain(ir.Const.ZERO, None, (self.const_step(expr.op, expr.right, env, frame),))
        if not self.runtime(expr, env):
            return _Chain(None, self.integer(expr, env, frame, "the constant of a register update"), ())
        operand = self.operand(expr, env, frame)
        if operand is not None:
            return _Chain(operand, None, ())
        if isinstance(expr, s.Binary) and expr.op in _ARITH:
            left, right = expr.left, expr.right
            if self.runtime(right, env) and not self.runtime(left, env) and expr.op in _COMMUTATIVE:
                left, right = right, left
            if not self.runtime(right, env):
                inner = self.chain(left, env, frame)
                return dataclasses.replace(inner, steps=inner.steps + (self.const_step(expr.op, right, env, frame),))
            if not self.runtime(left, env):
                raise self.error("E0821", f"`{_text(expr)}` has the register on the right", at,
                                 [Note("SET computes `register op constant`: the constant is on the right")],
                                 hint=f"compute it in a variable `v` as `v = {_text(right)}` and then from `v`")
            if expr.op == "+":
                addend = self.variable(right, env, frame)
                if addend is not None:
                    inner = self.chain(left, env, frame)
                    return dataclasses.replace(inner, steps=inner.steps + (_Step("+", var=addend),))
                if self.variable(left, env, frame) is not None:
                    raise self.error("E0821", f"`{_text(expr)}` adds `{_text(right)}`, which is in no register", at,
                                     [Note("the value is computed in its destination one step after another, and a "
                                           "step adds a variable: the addend on the right has to be one")],
                                     hint=f"write `({_text(right)}) + {_text(left)}`, or compute `{_text(right)}` "
                                          "into a variable first")
                raise self.error("E0821", f"`{_text(expr)}` adds two computed values", at,
                                 [Note("one register is added to another; the result is computed in the destination, "
                                       "so the other addend has to be a variable")],
                                 hint=f"compute `{_text(right)}` into a variable first")
            raise self.combine(expr, at)
        if isinstance(expr, s.Mem):
            raise self.error("E0821", "a load is a statement of its own: LDM and LDR load a variable", at,
                             hint=f"load the word into a variable first: `w = {_text(expr)}`")
        raise self.error("E0821", f"`{_text(expr)}` is no value the machine computes", at,
                         [Note("a value is a variable, a constant, or a variable followed by steps that each apply a "
                               "constant (`+ - ^ | & << >>`, `* / %` by a power of two) or add a variable")])

    def combine(self, expr: s.Binary, at: Loc) -> _Abort:
        """E0821 for ``a op b`` of two registers with ``op`` other than ``+``."""
        a, b = _text(expr.left), _text(expr.right)
        hints = {
            "-": f"a constant is subtracted in one instruction (`{a} - 1`); a difference of two run-time values has "
                 "to come from the CPU, through a `pub let`",
            "&": f"a mask by a constant is one instruction (`{a} & 0x00FF`); a mask by a run-time value has to come "
                 "from the CPU, through a `pub let`",
            "|": f"a constant is ORed in one instruction (`{a} | 0x0100`); a run-time value has to come from the CPU, "
                 "through a `pub let`",
            "^": f"a constant is XORed in one instruction (`{a} ^ 0x0100`); a run-time value has to come from the "
                 "CPU, through a `pub let`",
            "<<": f"a shift by a constant is one instruction (`{a} << 3`)",
            ">>": f"a shift by a constant is one instruction (`{a} >> 3`)",
            "*": f"a product by a power of two is a shift (`{a} * 8`)",
            "/": f"a quotient by a power of two is a shift (`{a} / 8`)",
            "%": f"a remainder by a power of two is a mask (`{a} % 8`)",
        }
        return self.error("E0821", f"`{a} {expr.op} {b}` combines two registers", at, [Note(_TWO_REGISTERS)],
                          hint=hints[expr.op])

    def const_step(self, op: str, expr: s.Expr, env: Env, frame: _Frame) -> _Step:
        """The step ``op k``; ``* / %`` by a power of two become a shift or a mask."""
        k = self.integer(expr, env, frame, "the constant of a register update")
        at = frame.at(expr.loc)
        if op in ("<<", ">>"):
            if k < 0:
                raise self.error("E0806", f"a shift is by 0 bits or more, not {k}", at)
            if k >= 32:
                raise self.error("E0821", f"`{op} {k}` shifts by {k} bits", at,
                                 [Note("SET shifts by 0..31 bits; a shift by 32 or more is not documented (U2)")],
                                 hint="a shift by 32 bits or more leaves 0: assign 0")
            return _Step(op, k)
        if op in ("*", "/", "%"):
            n = k.bit_length() - 1
            if k <= 0 or k & (k - 1) or n >= 32:
                what = {"*": "multiplies", "/": "divides", "%": "takes the remainder"}[op]
                raise self.error("E0821", f"`{op} {k}` {what} by a number that is no power of two below 2**32", at,
                                 [Note("the machine has no multiply or divide; by a power of two they are a shift "
                                       "or a mask")])
            return _Step({"*": "<<", "/": ">>", "%": "&"}[op], k - 1 if op == "%" else n)
        return _Step(op, k)

    def chain_of(self, stmt: s.Assign, dst: ir.RegOperand, env: Env, frame: _Frame) -> _Chain:
        """The chain of ``dst = e`` or of ``dst op= e``, which is ``dst = dst op e``."""
        if stmt.op == "=":
            return self.chain(stmt.value, env, frame)
        symbol = _COMPOUND[stmt.op]
        loc = frame.at(stmt.loc)
        if isinstance(dst, ir.Fifo):
            raise self.form(f"`{stmt.op}` would read the IFIFO, which a SET only writes", loc)
        if not self.runtime(stmt.value, env):
            return _Chain(dst, None, (self.const_step(symbol, stmt.value, env, frame),))
        addend = self.variable(stmt.value, env, frame)
        if symbol == "+" and addend is not None:
            return _Chain(dst, None, (_Step("+", var=addend),))
        target = _written(stmt.target)
        combined = s.Binary(symbol, s.Name(target, stmt.target.loc), stmt.value, stmt.value.loc, stmt.value.loc) \
            if isinstance(stmt.target, s.Name) else None
        if symbol != "+" and addend is not None and combined is not None:
            raise self.combine(combined, frame.at(stmt.value.loc))
        raise self.error("E0821", f"`{target} {stmt.op} {_text(stmt.value)}` updates a variable by a computed value",
                         frame.at(stmt.value.loc),
                         [Note("a variable is updated by a constant, or by adding another variable")],
                         hint=f"compute `{_text(stmt.value)}` into a variable first")

    def half(self, dst: ir.RegOperand, loc: Loc) -> ir.Half:
        """The upper half of the 32 bit ``dst``; E0821 when ``dst`` is the IFIFO, which takes whole words."""
        if isinstance(dst, ir.Fifo):
            raise self.error("E0821", "this word takes two instructions, and a SET pushes a whole word to the IFIFO",
                             loc, hint="build the word in a `u32` variable and push that")
        return ir.Half(dst.name, True)

    def load_const(self, dst: ir.RegOperand, width: int, value: int, loc: Loc, written: Optional[str]
                   ) -> List[ir.RegUpdate]:
        """``dst = value``: one SET when one gives the value, else the upper half and then the lower half."""
        if width == 16:
            return [ir.RegUpdate(dst, ir.Const.ZERO, Op.ADD, self.const16(None, value, loc), loc)]
        k32 = self.const32(value, loc, written)
        exact = exact_set(None, k32, True, self.params.add_sign_extends)
        if exact is not None:
            return [ir.RegUpdate(dst, ir.Const.ZERO, exact[0], exact[1], loc)]
        high = self.half(dst, loc)
        return [ir.RegUpdate(high, ir.Const.ZERO, Op.ADD, k32 >> 16, loc),
                ir.RegUpdate(ir.Half(high.name, False), ir.Const.ZERO, Op.ADD, k32 & 0xFFFF, loc)]

    def const_op(self, dst: ir.RegOperand, width: int, src: ir.RegOperand, op: str, value: int, loc: Loc,
                 written: Optional[str]) -> List[ir.RegUpdate]:
        """Expand ``dst = src op value``.

        One SET when one gives the value for every value of ``src``.  Else,
        for ``+ -``, the low part and then the upper half; for ``^ |``, the
        low half with the whole register and the upper half on its own; for
        ``&``, the same, a half that ANDs with all ones left out.
        """
        if op in ("<<", ">>"):
            return [ir.RegUpdate(dst, src, _SET_OPS[op], value, loc)]
        if width == 16:
            return [ir.RegUpdate(dst, src, _SET_OPS[op], self.const16(op, value, loc), loc)]
        k32 = self.const32(value, loc, written)
        narrow = src is ir.Const.ZERO or (isinstance(src, ir.Named) and self.widths[src.name] == 16)
        sign_extends = self.params.add_sign_extends
        if op in ("+", "-"):
            delta = k32 if op == "+" else (-k32) & MASK32
            imm = _add_imm(delta, sign_extends)
            if imm is not None:
                return [ir.RegUpdate(dst, src, Op.ADD, imm, loc)]
            low = delta & 0xFFFF
            added = low - 0x10000 if sign_extends and low >= 0x8000 else low
            high = self.half(dst, loc)
            return [ir.RegUpdate(dst, src, Op.ADD, low, loc),
                    ir.RegUpdate(high, high, Op.ADD, ((delta - added) >> 16) & 0xFFFF, loc)]
        lo, hi = k32 & 0xFFFF, k32 >> 16
        operation = _SET_OPS[op]
        kept = 0xFFFF if op == "&" else 0
        if hi == kept or (op == "&" and narrow):
            return [ir.RegUpdate(dst, src, operation, lo, loc)]
        high = self.half(dst, loc)
        out = [ir.RegUpdate(dst, src, operation, lo, loc)] if src != dst or lo != kept else []
        return out + [ir.RegUpdate(high, high, operation, hi, loc)]

    def compute(self, dst: ir.RegOperand, chain: _Chain, loc: Loc, written: Optional[str]) -> List[ir.RegUpdate]:
        """The SETs that compute ``chain`` into ``dst``, each step from the result of the one before.

        :raises: E0821 when an addend is ``dst`` after a step overwrote it, or when the OFIFO or the IFIFO is
            an operand of more than one instruction
        """
        width = 32 if isinstance(dst, ir.Fifo) else self.widths[dst.name]
        effects: List[ir.RegUpdate] = []
        src = chain.base
        if chain.load is not None:
            effects += self.load_const(dst, width, chain.load, loc, written)
            src = dst
        for step in chain.steps:
            if step.var is None:
                effects += self.const_op(dst, width, src, step.op, step.const, loc, written)
            elif isinstance(dst, ir.Fifo):
                raise self.error("E0821", "ACCUM adds to the value of its destination, and the IFIFO holds none",
                                 loc, hint="add in a `u32` variable and push that")
            elif src == dst:
                if step.var == dst and effects:
                    raise self.error("E0821", f"`{dst.name}` is added after a step of this statement overwrote it",
                                     loc, [Note(f"the value is computed in `{dst.name}`, step by step")],
                                     hint=f"keep the value of `{dst.name}` in another variable and add that")
                effects.append(ir.RegUpdate(dst, step.var, Op.ACCUM, 0, loc))
            elif step.var == dst:
                effects.append(ir.RegUpdate(dst, src, Op.ACCUM, 0, loc))
            else:
                effects += [ir.RegUpdate(dst, src, Op.ADD, 0, loc), ir.RegUpdate(dst, step.var, Op.ACCUM, 0, loc)]
            src = dst
        if chain.load is None and not chain.steps:
            effects.append(ir.RegUpdate(dst, src, Op.ADD, 0, loc))
        if len(effects) > 1 and isinstance(chain.base, ir.Fifo):
            raise self.error("E0821", f"this value takes {len(effects)} instructions, and the OFIFO is popped by one",
                             loc, hint=f"pop the word into a variable first: `w = {chain.base.channel}.fifo`")
        if len(effects) > 1 and isinstance(dst, ir.Fifo):
            raise self.error("E0821", f"this word takes {len(effects)} instructions, and a SET pushes a whole word "
                             "to the IFIFO", loc, hint="build the word in a `u32` variable and push that")
        return effects

    def meaning(self, expr: s.Expr, env: Env, frame: _Frame) -> Optional[claims.Value]:
        """What ``expr`` means, from the source alone; None when it reads a FIFO."""
        if not self.runtime(expr, env):
            return claims.Const(self.integer(expr, env, frame, "the constant of a register update"))
        if isinstance(expr, s.Name):
            return claims.Var(env.lookup(expr.name).name)
        if isinstance(expr, s.Binary):
            left, right = self.meaning(expr.left, env, frame), self.meaning(expr.right, env, frame)
            if left is None or right is None:
                return None
            return claims.Apply(expr.op, left, right)
        return None

    def borrow(self, bits: int, loc: Loc, why: allocate.Borrow) -> Tuple[ir.Named, ir.RegDecl, Variable]:
        """A variable no source names, for a register a statement borrows."""
        made = self.fresh(_Frame(comptime=True), _BORROW, loc)
        self.widths[made] = bits
        return (ir.Named(made), ir.RegDecl(made, allocate.placeholder(bits), False, loc),
                Variable(made, bits, None, False, loc, loc, borrowed=why))

    def note(self, stmts: Sequence[ir.Stmt]) -> None:
        """Count, for every binding, the ticks of one source statement that write it (:attr:`updates`)."""
        counts: Dict[str, int] = {}
        for stmt in stmts:
            if not isinstance(stmt, ir.Tick):
                continue
            names = set()
            for effect in stmt.effects:
                written = getattr(effect, "dst", None)
                if isinstance(written, (ir.Named, ir.Half)):
                    names.add(written.name)
            for name in names:
                counts[name] = counts.get(name, 0) + 1
        for name, count in counts.items():
            self.updates[name] = max(self.updates.get(name, 0), count)

    def assignment(self, stmt: s.Assign, env: Env, frame: _Frame) -> List[ir.Stmt]:
        """An assignment that is a statement of its own, expanded into the instructions it takes."""
        loc = frame.at(stmt.loc)
        if isinstance(stmt.target, s.Mem):
            return self.store(stmt, env, frame)
        dst = self.target(stmt.target, env, frame)
        if isinstance(dst, Pins):
            return [ir.Tick((self.effect(stmt, env, frame),), 0, loc)]
        value = stmt.value
        if isinstance(value, s.Mem):
            if stmt.op != "=" or isinstance(dst, ir.Fifo):
                raise self.error("E0821", "LDM and LDR load a variable, and a load is a statement of its own", loc,
                                 hint=f"load the word into a variable first: `w = {_text(value)}`")
            base, offset = self.address(value.address, env, frame)
            if self.widths[dst.name] == 32:
                return [ir.Tick((ir.Load(dst, base, offset, loc),), 0, loc)]
            temp, decl, variable = self.borrow(32, loc, _LOADED16)
            self.variables.append(variable)
            ticks = [ir.Tick((ir.Load(temp, base, offset, loc),), 0, loc),
                     ir.Tick((ir.RegUpdate(dst, temp, Op.ADD, 0, loc),), 0, loc)]
            self.claims.append(claims.Assign(dst.name, 16, claims.Word(base and base.name, offset), tuple(ticks), loc,
                                             temp.name))
            return [decl] + ticks
        intrinsic = self.intrinsic(stmt, dst, env, frame, loc)
        if intrinsic is not None:
            return [ir.Tick((intrinsic,), 0, loc)]
        chain = self.chain_of(stmt, dst, env, frame)
        ticks = [ir.Tick((effect,), 0, loc) for effect in self.compute(dst, chain, loc, _written(stmt.target))]
        meaning = self.assigned(stmt, dst, chain, env, frame)
        if meaning is not None:
            self.claims.append(claims.Assign(dst.name, self.widths[dst.name], meaning, tuple(ticks), loc))
        return ticks

    def assigned(self, stmt: s.Assign, dst: ir.RegOperand, chain: _Chain, env: Env, frame: _Frame
                 ) -> Optional[claims.Value]:
        """What the assignment ``stmt`` leaves in ``dst``, from the source alone; None when it carries no claim."""
        if not isinstance(dst, ir.Named) or isinstance(chain.base, ir.Fifo):
            return None
        meaning = self.meaning(stmt.value, env, frame)
        if stmt.op != "=" and meaning is not None:
            meaning = claims.Apply(_COMPOUND[stmt.op], claims.Var(dst.name), meaning)
        return meaning

    def store(self, stmt: s.Assign, env: Env, frame: _Frame) -> List[ir.Stmt]:
        """``mem[a] = e``: a variable of 32 bits is stored as it is; any other value through a borrowed one."""
        loc = frame.at(stmt.loc)
        value = stmt.value
        if stmt.op != "=":
            raise self.error("E0821", f"`mem[...] {stmt.op} ...` is no instruction: STM and STR store a register",
                             loc, hint="load the word into a variable, update it there and store it")
        base, offset = self.address(stmt.target.address, env, frame)
        src = None if isinstance(value, s.Mem) else self.operand(value, env, frame)
        if isinstance(src, ir.Named) and self.widths[src.name] == 32:
            return [ir.Tick((ir.Store(src, base, offset, loc),), 0, loc)]
        meaning: Optional[claims.Value] = None
        if isinstance(value, s.Mem):
            from_base, from_offset = self.address(value.address, env, frame)
            temp, decl, variable = self.borrow(32, loc, _STORED)
            first = [ir.Load(temp, from_base, from_offset, frame.at(value.loc))]
            meaning = claims.Word(from_base and from_base.name, from_offset)
        elif src is not None and src is not ir.Const.ZERO:
            temp, decl, variable = self.borrow(32, loc, _STORED16 if isinstance(src, ir.Named) else _STORED)
            first = [ir.RegUpdate(temp, src, Op.ADD, 0, frame.at(value.loc))]
            if isinstance(src, ir.Named):
                meaning = claims.Var(src.name)
        elif not self.runtime(value, env):
            k = self.integer(value, env, frame, "the value of a store")
            self.const32(k, frame.at(value.loc), None)
            temp, decl, variable = self.borrow(32, loc, _STORED)
            first = self.load_const(temp, 32, k, frame.at(value.loc), None)
            meaning = claims.Const(k)
        else:
            raise self.error("E0821", "STM and STR store a variable, and a store of a computed value is not one of "
                             "the forms the compiler expands", frame.at(value.loc),
                             [Note("a store takes a variable, a constant or `mem[...]`")],
                             hint="compute the value into a `u32` variable and store that")
        self.variables.append(variable)
        ticks = [ir.Tick((effect,), 0, effect.loc) for effect in first] + [
            ir.Tick((ir.Store(temp, base, offset, loc),), 0, loc)]
        if meaning is not None:
            self.claims.append(claims.Store(base and base.name, offset, meaning, temp.name, tuple(ticks), loc))
        return [decl] + ticks

    # ---- conditions -----------------------------------------------------------

    def condition(self, expr: s.Expr, env: Env, frame: _Frame) -> Tuple[str, List[Union[_Leaf, _Constant]]]:
        """A condition as its comparisons: ``("leaf", [one])``, ``("all", parts)`` for ``&&``, ``("any", ...)``.

        A comparison with a constant is a :class:`_Constant`, for :meth:`resolve` once the statement knows
        where the condition is used.
        """
        if isinstance(expr, s.Binary) and expr.op in ("&&", "||"):
            parts: List[s.Expr] = []

            def flatten(node: s.Expr) -> None:
                if isinstance(node, s.Binary) and node.op == expr.op:
                    flatten(node.left)
                    flatten(node.right)
                else:
                    parts.append(node)

            flatten(expr)
            mixed = next((part for part in parts if isinstance(part, s.Binary) and part.op in ("&&", "||")), None)
            if mixed is not None:
                raise self.error("E0821", "`&&` and `||` in one condition", frame.at(mixed.loc),
                                 hint="write nested `if`s")
            return ("all" if expr.op == "&&" else "any"), [self.leaf(part, env, frame) for part in parts]
        return "leaf", [self.leaf(expr, env, frame)]

    def leaf(self, expr: s.Expr, env: Env, frame: _Frame) -> Union[_Leaf, _Constant]:
        loc = frame.at(expr.loc)
        if not isinstance(expr, s.Binary) or expr.op not in _MIRROR:
            raise self.error("E0821", "a condition is a comparison a JMP makes, possibly after loading a constant",
                             loc, [Note("of two variables, of a variable and a constant (`==`, `!=`, `<`, `>`, `<=`, "
                                        "`>=`), of a pin or an event and 0 or 1; `n-- == r` and `n-- != r` decrement "
                                        "a u16")])
        left, right, op = expr.left, expr.right, expr.op
        decrement = isinstance(left, s.Decrement)
        if not decrement and not self.runtime(left, env) and self.runtime(right, env):
            left, right, op = right, left, _MIRROR[op]
        operand = left.operand if decrement else left
        if isinstance(operand, (s.Binary, s.Unary, s.Mem)) and self.runtime(operand, env):
            raise self.error("E0821", f"a JMP compares a register, and `{_text(operand)}` is computed",
                             frame.at(operand.loc), hint="compute it into a variable and compare that")
        subject = self.value(operand, env, frame)
        if isinstance(subject, RegH):
            return self.register_leaf(subject, op, right, decrement, env, frame, loc)
        if decrement:
            raise self.error("E0821", f"only a variable is decremented, and this is {describe(subject)}", loc)
        if isinstance(subject, Signal):
            raise self.error("E0807", f"{subject.what} can be waited for, not tested: {subject.fact}", loc,
                             hint=f"wait for it: `wait {_written(left)} == b`")
        signal = self.level_signal(subject, loc, "tested")
        if op != "==":
            raise self.error("E0821", f"a JMP tests {describe(subject)} for `== 0` or `== 1`", frame.at(expr.op_loc))
        level = self.integer(right, env, frame, "a level")
        test = ir.LevelIs(signal, level, loc)
        return _Leaf(test, False, claims.Level(signal, level))

    def register_leaf(self, subject: RegH, op: str, right: s.Expr, decrement: bool, env: Env, frame: _Frame,
                      loc: Loc) -> Union[_Leaf, _Constant]:
        name = ir.Named(subject.name)
        if decrement:
            if op not in ("==", "!="):
                raise self.error("E0821", "a comparison that decrements is `n-- == r` or `n-- != r`", loc)
            place = self.places.get(subject.name)
            if subject.bits != 16 or place not in (None, Reg.A, Reg.B):
                if subject.bits == 32:
                    what, way = "a u32", "count with a `u16` variable"
                else:
                    what = f"a u16 in {place.name}"
                    way = f"leave out `in {place.name}`, so that `{subject.name}` sits in A or B"
                raise self.error("E0821", f"`{subject.name}--` decrements {what}",
                                 loc, [Note("the jump that compares and decrements only decrements A and B: it "
                                            "compares X, Y and the halves without decrementing them (P29)")],
                                 hint=f"{way}, or write `{subject.name} -= 1` as a statement of its own")
        if not self.runtime(right, env):
            k = self.integer(right, env, frame, "the constant of a comparison")
            if not 0 <= k <= MASK32:
                raise self.error("E0806", f"a comparison is of unsigned values of 32 bits at most, and the constant "
                                 f"is {_hex(k)}", frame.at(right.loc))
            return _Constant(name, op, k, decrement, claims.Compare(subject.name, op, claims.Const(k), decrement),
                             loc)
        found = self.operand(right, env, frame)
        if isinstance(found, ir.Fifo):
            raise self.error("E0821", "a JMP compares registers, not a FIFO", frame.at(right.loc),
                             hint="pop the word into a variable and compare that")
        if not isinstance(found, ir.Named):
            raise self.error("E0821", f"a JMP compares with a register, and `{_text(right)}` is computed",
                             frame.at(right.loc), hint="compute it into a variable and compare with that")
        claim = claims.Compare(subject.name, op, claims.Var(found.name), decrement)
        return self.compare_leaf(name, op, op in ("<=", ">="), found, decrement, loc, claim)

    def compared(self, k: int, loc: Loc, pre: List[ir.Stmt], at: int) -> ir.Named:
        """A register borrowed for the constant ``k`` of a comparison, loaded by statements appended to ``pre``;
        its variable goes at ``at`` in :attr:`variables`."""
        temp, decl, variable = self.borrow(16 if k <= 0xFFFF else 32, loc, _COMPARED)
        self.variables.insert(at, variable)
        pre += [decl] + [ir.Tick((effect,), 0, loc) for effect in self.load_const(temp, self.widths[temp.name],
                                                                                 k, loc, None)]
        return temp

    def resolve(self, leaves: Sequence[Union[_Leaf, _Constant]], position: str, pre: List[ir.Stmt],
                at: int) -> List[_Leaf]:
        """The leaves of a condition used at ``position`` (:data:`SKIP`, :data:`JUMP`, :data:`EITHER`), each
        comparison with a constant one JMP there (:func:`_constant_test`).  The constants are loaded by
        statements appended to ``pre``, and their variables go at ``at`` in :attr:`variables`, in order."""
        out: List[_Leaf] = []
        for leaf in leaves:
            if isinstance(leaf, _Leaf):
                out.append(leaf)
                continue
            op, k = (leaf.op, leaf.k) if leaf.decrement else _constant_test(leaf.op, leaf.k, position)
            if k == 0:
                rhs: ir.RegOperand = ir.Const.ZERO
            else:
                rhs = self.compared(k, leaf.loc, pre, at)
                at += 1
            out.append(self.compare_leaf(leaf.name, op, op in ("<=", ">="), rhs, leaf.decrement, leaf.loc,
                                         leaf.claim))
        return out

    def compare_leaf(self, name: ir.Named, op: str, negated: bool, rhs: ir.RegOperand, decrement: bool, loc: Loc,
                     claim: claims.Compare) -> _Leaf:
        if decrement:
            return _Leaf(ir.Compare(name, Cond.EQDEC if op == "==" else Cond.NEQDEC, rhs, loc), False, claim)
        if negated:
            strict = Cond.LT if op == "<=" else Cond.GT
            test = ir.Compare(name, Cond.GT if op == "<=" else Cond.LT, rhs, loc)
            return _Leaf(test, True, claim, ir.Compare(name, strict, rhs, loc), ir.Compare(name, Cond.EQ, rhs, loc))
        return _Leaf(ir.Compare(name, _CONDS[op], rhs, loc), False, claim)

    def skipping(self, leaf: _Leaf) -> _Leaf:
        """``leaf`` where its JMP skips the branch when the comparison fails.

        ``n-- == r`` and ``n-- != r`` are each tested as the other, with the arms swapped, when EQDEC and
        NEQDEC decrement whether they jump or not (P2, ``Params.dec_when_not_taken``): the opposite test
        leaves ``n`` as the comparison does, and one JMP skips.  Otherwise the comparison is tested as itself.
        """
        test = leaf.test
        if (leaf.negated or not isinstance(test, ir.Compare) or test.cond not in _DEC_OPPOSITE
                or not self.params.dec_when_not_taken):
            return leaf
        return dataclasses.replace(leaf, test=dataclasses.replace(test, cond=_DEC_OPPOSITE[test.cond]), negated=True)

    # ---- branches and loops ---------------------------------------------------

    def if_stmt(self, stmt: s.If, env: Env, frame: _Frame) -> List[ir.Stmt]:
        """Swap the arms of an ``if`` when only the opposite comparison has a JMP.
        ``&&`` nests one ``if`` per part.  ``||`` puts one ``if`` per part before a ``break`` or ``continue``.

        The arms are expanded before the constants of the condition are loaded: where the condition is used
        (:data:`SKIP`, :data:`JUMP`, :data:`EITHER`) depends on them.  The borrowed registers are still listed
        before the variables of the arms."""
        loc = frame.at(stmt.loc)
        pre: List[ir.Stmt] = []
        kind, found = self.condition(stmt.cond, env, frame)
        at = len(self.variables)
        then = tuple(self.block(stmt.then, env, frame))
        orelse = tuple(self.block(stmt.orelse, env, frame)) if stmt.orelse is not None else ()
        live = rules.emitting(then)
        if kind == "any" or (kind == "leaf" and rules.words(orelse) == 0 and len(live) == 1
                             and isinstance(live[0][1], (ir.Break, ir.Continue))):
            position = JUMP
        elif kind == "all" or rules.words(orelse) == 0:
            position = SKIP
        else:
            position = EITHER
        leaves = self.resolve(found, position, pre, at)
        if position == SKIP and rules.words(then) > 0:
            # a branch without words is jumped over by the test as it is (rules.if_form)
            leaves = [self.skipping(leaf) for leaf in leaves]
        cond = leaves[0].claim if kind == "leaf" else (claims.All if kind == "all" else claims.AnyOf)(
            tuple(leaf.claim for leaf in leaves))
        if kind == "leaf":
            leaf = leaves[0]
            node = ir.If(leaf.test, orelse, then, loc) if leaf.negated else ir.If(leaf.test, then, orelse, loc)
            arm = 1 if leaf.negated else 0
            self.claims.append(claims.Branch(cond, tuple(pre) + (node,), claims.Hole(node, arm, 0, len(then), then),
                                             claims.Hole(node, 1 - arm, 0, len(orelse), orelse), loc))
            return pre + [node]
        if kind == "all":
            if stmt.orelse is not None:
                raise self.error("E0821", "`&&` in the condition of an `if` with `else`", frame.at(stmt.cond.loc),
                                 [Note("`&&` is one `if` nested in another, and the `else` would be needed in both")],
                                 hint="write nested `if`s")
            inner: Tuple[ir.Stmt, ...] = then
            hole: Optional[claims.Hole] = None
            for leaf in reversed(leaves):
                node = ir.If(leaf.test, (), inner, loc) if leaf.negated else ir.If(leaf.test, inner, (), loc)
                if hole is None:
                    hole = claims.Hole(node, 1 if leaf.negated else 0, 0, len(then), then)
                inner = (node,)
            self.claims.append(claims.Branch(cond, tuple(pre) + inner, hole, claims.AFTER, loc))
            return pre + list(inner)
        if stmt.orelse is not None or len(then) != 1 or not isinstance(then[0], (ir.Break, ir.Continue)):
            raise self.error("E0821", "`||` in a condition whose branch is not one `break` or `continue`",
                             frame.at(stmt.cond.loc),
                             [Note("`||` is one jump per part, each to where the branch goes")],
                             hint="write one `if` per comparison")
        nodes = [ir.If(leaf.test, (), then, loc) if leaf.negated else ir.If(leaf.test, then, (), loc)
                 for leaf in leaves]
        outcome = claims.BREAK if isinstance(then[0], ir.Break) else claims.CONTINUE
        self.claims.append(claims.Branch(cond, tuple(pre + nodes), outcome, claims.AFTER, loc))
        return pre + nodes

    def loop_stmt(self, stmt: s.Loop, env: Env, frame: _Frame) -> List[ir.Stmt]:
        """``loop { } while c``: a comparison that is no JMP of its own is tested at the end of the body and
        breaks, or, when the body continues, is the two loops of ``<`` and ``==``."""
        loc = frame.at(stmt.loc)
        body = tuple(self.block(stmt.body, env, dataclasses.replace(frame, loops=frame.loops + 1)))
        if stmt.cond is None:
            return [ir.Loop(body, None, loc)]
        pre: List[ir.Stmt] = []
        kind, found = self.condition(stmt.cond, env, frame)
        if kind != "leaf":
            raise self.error("E0821", f"`{'&&' if kind == 'all' else '||'}` in a loop condition",
                             frame.at(stmt.cond.loc), [Note("a loop condition is one comparison")],
                             hint="test the parts in the body: `if c { break }`")
        leaf = self.resolve(found, JUMP, pre, len(self.variables))[0]
        if not leaf.negated:
            node = ir.Loop(body, leaf.test, loc)
            hole = claims.Hole(node, 0, 0, len(body), body)
        elif not _own(body, ir.Continue):
            node = ir.Loop(body + (ir.If(leaf.test, (ir.Break(leaf.test.loc),), (), loc),), None, loc)
            hole = claims.Hole(node, 0, 0, len(body), body)
        elif not _own(body, ir.Break):
            inner = ir.Loop(body, leaf.strict, loc)
            node = ir.Loop((inner,), leaf.equal, loc)
            hole = claims.Hole(inner, 0, 0, len(body), body)
        else:
            raise self.error("E0821", "a `<=` or `>=` loop condition of a body that has both `break` and "
                             "`continue`", frame.at(stmt.cond.loc),
                             [Note("no JMP tests it: it is tested at the end of the body, which `continue` skips, "
                                   "or as `<` and `==` in two loops, which `break` cannot both leave")],
                             hint="write the comparison with `<` or `>`, or test it in the body: `if c { break }`")
        self.claims.append(claims.While(leaf.claim, tuple(pre) + (node,), hole, loc))
        return pre + [node]

    def repeat_stmt(self, stmt: s.Repeat, env: Env, frame: _Frame) -> List[ir.Stmt]:
        """Expand ``repeat n { }`` with a borrowed counter.

        At the start of each round the counter holds the number of rounds after it.
        """
        loc = frame.at(stmt.loc)
        count = stmt.count
        if not self.runtime(count, env):
            rounds: Optional[int] = self.integer(count, env, frame, "the count of `repeat`")
            if not 0 <= rounds <= 1 << 32:
                raise self.error("E0806", f"`repeat` runs 0..2**32 times, and the count is {rounds}",
                                 frame.at(count.loc))
            source = None
        else:
            source = self.variable(count, env, frame)
            if source is None:
                name, number = "count", 1
                while name in self.proc_names or env.lookup(name) is not None:
                    name, number = f"count{number}", number + 1
                bits = max((value.bits for value in self.registers(count, env)), default=32)
                raise self.error("E0821", f"the count of `repeat` is a constant or a variable, and `{_text(count)}` is "
                                 "neither", frame.at(count.loc),
                                 hint=f"assign it to a variable first: `let {name}: u{bits} = {_text(count)}`")
            rounds = None
        variables, made = len(self.variables), len(self.claims)
        body = tuple(self.block(stmt.body, env, dataclasses.replace(frame, loops=frame.loops + 1)))
        if rounds == 0:
            # checked as written, and no instruction
            del self.variables[variables:]
            del self.claims[made:]
            return []
        if rounds == 1 and not _own(body, (ir.Break, ir.Continue)):
            return list(body)
        bits = (16 if rounds <= 0x10000 else 32) if rounds is not None else self.widths[source.name]
        counter, decl, variable = self.borrow(bits, loc, _COUNTED)
        self.variables.insert(variables, variable)

        def ticks(effects: Sequence[ir.RegUpdate]) -> Tuple[ir.Tick, ...]:
            return tuple(ir.Tick((effect,), 0, loc) for effect in effects)

        decrement = ticks(self.const_op(counter, bits, counter, "-", 1, loc, None)) if bits == 32 else ()
        if rounds is not None and bits == 16:
            load = ticks([ir.RegUpdate(counter, ir.Const.ZERO, Op.ADD, rounds - 1, loc)])
            node = ir.Loop(body, ir.Compare(counter, Cond.NEQDEC, ir.Const.ZERO, loc), loc, rounds)
            start = 0
        elif rounds is not None:
            load = ticks(self.load_const(counter, 32, rounds & MASK32, loc, None))
            node = ir.Loop(decrement + body, ir.Compare(counter, Cond.NEQ, ir.Const.ZERO, loc), loc, rounds)
            start = len(decrement)
        else:
            load = ticks([ir.RegUpdate(counter, source, Op.ADD, 0, loc)])
            cond = ir.Compare(counter, Cond.EQDEC if bits == 16 else Cond.EQ, ir.Const.ZERO, loc)
            guard = (ir.If(cond, (ir.Break(loc),), (), loc),) + decrement
            node = ir.Loop(guard + body, None, loc)
            start = len(guard)
        region = (decl,) + load + (node,)
        self.claims.insert(made, claims.Repeat(claims.Const(rounds) if rounds is not None else claims.Var(source.name),
                                               counter.name, region,
                                               claims.Hole(node, 0, start, start + len(body), body), node, loc))
        return list(region)

    def level_signal(self, subject: Any, loc: Loc, use: str) -> Any:
        if isinstance(subject, Pins) and subject.kind is ir.In and subject.single:
            return subject.ref()
        if isinstance(subject, EventH):
            return ir.EventRef(subject.param)
        if isinstance(subject, Pins) and subject.kind is ir.In:
            raise self.error("E0803", f"`{subject.param}` is {subject.width} pins: one of them is {use}, as "
                             f"`{subject.param}[i]`", loc)
        raise self.error("E0803", f"{describe(subject)} cannot be {use}", loc)

    def until(self, expr: s.Expr, env: Env, frame: _Frame, loc: Loc) -> ir.Until:
        if not isinstance(expr, s.Binary) or expr.op not in _MIRROR:
            raise self.error("E0821", "a WAIT waits for one signal to be 0 or 1: `signal == b`", frame.at(expr.loc))
        left = expr.left.operand if isinstance(expr.left, s.Decrement) else expr.left
        subject = self.value(left, env, frame)
        if isinstance(subject, RegH) or isinstance(expr.left, s.Decrement):
            raise self.error("E0807", "a register comparison can be tested, not waited for: a WAIT has no register "
                             "source", frame.at(expr.loc), hint="test it in a loop, as `loop { } while r != r'`")
        if expr.op != "==":
            raise self.error("E0821", f"a WAIT waits for {describe(subject)} to be `== 0` or `== 1`",
                             frame.at(expr.op_loc))
        signal = subject.signal if isinstance(subject, Signal) else self.level_signal(
            subject, frame.at(expr.loc), "waited for")
        level = self.integer(expr.right, env, frame, "a level")
        return ir.Until(signal, level, loc)

    # ---- functions ------------------------------------------------------------

    def argument(self, fn: s.Fn, number: int, param: s.Param, expr: s.Expr, env: Env, frame: _Frame) -> Any:
        ref = param.type
        value = self.value(expr, env, frame)
        if ref.name in ("ShiftIn", "ShiftOut", "Event", "Reg", "int", "cyc", "bool") and ref.args is not None:
            raise self.error("E0816", f"a parameter of a function of type `{ref.name}` takes no arguments: any "
                             f"{ref.name} will do", ref.loc)
        if ref.name in ("In", "Out"):
            kind = ir.In if ref.name == "In" else ir.Out
            width = None if ref.args is None else self.width(ref)
            fits = isinstance(value, Pins) and value.kind is kind and (
                width is None or (1 if value.index is not None else value.width) == width)
            wanted = f"{ref.name}<{width}>" if width is not None else ref.name
        else:
            checks = {
                "ShiftIn": lambda v: isinstance(v, Chan) and v.kind is ir.ShiftIn,
                "ShiftOut": lambda v: isinstance(v, Chan) and v.kind is ir.ShiftOut,
                "Event": lambda v: isinstance(v, EventH),
                "Reg": lambda v: isinstance(v, RegH),
                "int": lambda v: isinstance(v, Num) and not v.cycles,
                "cyc": lambda v: isinstance(v, Num) and v.cycles,
                "bool": lambda v: isinstance(v, bool),
            }
            if ref.name not in checks:
                raise self.error("E0816", f"`{ref.name}` is no type of a function parameter: int, cyc, bool, Reg, "
                                 "In<n>, Out<n>, ShiftIn, ShiftOut or Event", ref.loc)
            fits = checks[ref.name](value)
            wanted = ref.name
        if not fits:
            raise self.error("E0809", f"argument {number} of `{fn.name}` is {describe(value)}, and the parameter "
                             f"`{param.name}` is `{wanted}`", frame.at(expr.loc),
                             [Note(f"`{param.name}` is declared here", param.loc)])
        return value

    def inline(self, call: s.Call, env: Env, frame: _Frame, want_value: bool) -> Tuple[List[ir.Stmt], int]:
        callee = call.callee
        loc = frame.at(call.loc)
        if callee.name in INTRINSICS and env.lookup(callee.name) is None:
            raise self.error("E0821", f"`{callee.name}` is an operation of SET: write `r = {callee.name}(src)`", loc)
        found = self.lookup(callee.name, env, loc)
        if not (isinstance(found, Item) and isinstance(found.node, s.Fn)):
            raise self.error("E0803", f"`{callee.name}` is {describe(found)}, not a function", loc)
        fn: s.Fn = found.node
        if fn.name in frame.stack:
            chain = " -> ".join(frame.stack[frame.stack.index(fn.name):] + (fn.name,))
            raise self.error("E0808", f"`{fn.name}` calls itself ({chain}): a function is inlined, so a call of "
                             "itself never ends", loc, [Note(f"`{fn.name}` is defined here", fn.name_loc)])
        if len(call.args) != len(fn.params):
            raise self.error("E0809", f"`{fn.name}` takes {len(fn.params)} argument"
                             f"{'s' if len(fn.params) != 1 else ''}, {len(call.args)} given", loc,
                             [Note(f"`{fn.name}` is defined here", fn.name_loc)])
        inner_env = Env(self.top)
        failed = False
        for number, (param, arg) in enumerate(zip(fn.params, call.args), 1):
            try:
                inner_env.names[param.name] = self.argument(fn, number, param, arg, env, frame)
            except _Abort:
                failed = True
        if failed:
            raise _Abort()
        site = CallSite(call.loc.file, call.loc.line, call.loc.col, fn.name)
        inner = _Frame(frame.calls + (site,), fn.name, 0, frame.stack + (fn.name,), prefix=f"{fn.name}.",
                       rounds=frame.rounds)
        body = self.inlined(fn.body, inner_env, inner)
        index = self.value_of(body)
        if fn.returns is not None:
            self.returns(fn, index)
        if fn.effects is not None:
            self.check_effects(fn, body, loc)
            bound = self.time_bound(fn.effects.time) if self.timed else None
            if bound is not None and rules.words(tuple(body)) > 0:
                # the time the signature promises, asserted on the body, which keeps it in the TCM of a
                # proc in RAM (ptmc.kernel.place)
                start = self.fresh(inner, "time", loc)
                body = [ir.LetNow(start, loc)] + body + [ir.StaticAssert(start, bound[0], bound[1], loc)]
                index = None if index is None else index + 1
        if want_value and index is None:
            raise self.error("E0810", f"`{fn.name}` has no value: its last statement is no `wait`", loc,
                             [Note(f"`{fn.name}` is defined here", fn.name_loc)],
                             hint="a function returns the instant its last `wait` observes")
        return body, -1 if index is None else index

    def value_of(self, body: List[ir.Stmt]) -> Optional[int]:
        """Index of the wait whose instant is the value of an inlined body."""
        index = len(body) - 1
        if index >= 0 and isinstance(body[index], ir.Wait) and body[index].bind is None:
            return index
        return None

    def returns(self, fn: s.Fn, index: Optional[int]) -> None:
        if fn.name in self.reported_fns:
            return
        if fn.returns.name != "Instant" or fn.returns.args is not None:
            self.reported_fns.add(fn.name)
            self.report("E0816", f"a function returns an `Instant` or nothing, not `{fn.returns.name}`",
                        fn.returns.loc)
        elif index is None:
            self.reported_fns.add(fn.name)
            self.report("E0810", f"`{fn.name}` is declared `-> Instant`, and its last statement is no `wait`",
                        fn.returns.loc, hint="end the function in the `wait` whose instant it returns")

    # ---- effect signatures ----------------------------------------------------

    def check_effects(self, fn: s.Fn, body: List[ir.Stmt], loc: Loc) -> None:
        effects = fn.effects
        item_locs = dict(effects.item_locs)
        frame = _Frame()

        def wrong(item: str, message: str) -> None:
            self.report("E0811", f"`{fn.name}` {message}", loc, [Note(f"the signature declares `{item}` here",
                                                                       item_locs[item])])

        try:
            if effects.words is not None:
                declared = self.integer(effects.words, self.top, frame, "`words`")
                actual = rules.words(tuple(body))
                if actual != declared:
                    wrong("words", f"takes {actual} word{'s' if actual != 1 else ''} here, and its signature "
                          f"declares {declared}")
            if effects.time is not None:
                self.check_time(effects.time, body, wrong)
            if effects.regs is not None:
                self.check_regs(effects.regs, body, wrong)
        except _Abort:
            pass

    def time_bound(self, span: Optional[s.TimeSpan]) -> Optional[Tuple[ir.Relation, int]]:
        """``==`` or ``<=`` and the bound a ``time`` of a signature puts on the cycles; None without an upper end."""
        if span is None or span.open:
            return None
        try:
            frame = _Frame()
            lo = self.number(span.lo, self.top, frame, True, "`time`").value
            hi = lo if span.hi is None else self.number(span.hi, self.top, frame, True, "`time`").value
        except _Abort:
            return None
        return (ir.Relation.EQ, hi) if hi == lo else (ir.Relation.LE, hi)

    def check_time(self, span: s.TimeSpan, body: List[ir.Stmt], wrong: Any) -> None:
        frame = _Frame()
        lo = self.number(span.lo, self.top, frame, True, "`time`").value
        hi = None if span.hi is None else self.number(span.hi, self.top, frame, True, "`time`").value
        if span.hi is None and not span.open:
            hi = lo
        declared = f"{lo}cyc" + (".." if span.open else f"..{hi}cyc" if hi != lo else "")
        actual = self.span(body)
        if actual is False:
            return
        if actual is None:
            wrong("time", f"never returns here, and its signature declares `time: {declared}`")
            return
        if actual.lo >= lo and (hi is None or (actual.hi is not None and actual.hi <= hi)):
            return
        wrong("time", f"takes {actual} cycles here, and its signature declares `time: {declared}`")

    def span(self, body: List[ir.Stmt]) -> Any:
        """Cycles from the start of an inlined body to its end; None when no path ends, False when unknown.

        Unknown is a body the kernel checks reject: they report it when the unit is built.
        """
        if rules.words(tuple(body)) == 0:
            return timing.Span(0, 0)
        start = "entry"
        while start in self.declared:
            start += "'"
        here = Loc("<signature>", 0, 0)
        stmts = (ir.LetNow(start, here),) + tuple(body) + (ir.Skip(here),)
        proc = ir.Proc("signature", self.ir_params, stmts, here, here, place="tcm")
        try:
            timed, _late = timing.analyse(proc, self.params)
        except PtmcError:
            return False
        reached = timed.before.get((len(stmts) - 1,))
        if reached is None:
            return None
        return dict(reached)[start]

    def check_regs(self, names: Tuple[s.Name, ...], body: List[ir.Stmt], wrong: Any) -> None:
        declared = []
        for name in names:
            place = _PLACES.get(name.name)
            if place is None:
                raise self.error("E0813", f"`{name.name}` is no register: X, XH, XL, Y, YH, YL, A or B", name.loc)
            declared.append(place)
        used = self.used(body)
        outside = [place for place in used if not any(place is each or _HALF_OF.get(place) is each
                                                      for each in declared)]
        if outside:
            listed = ", ".join(place.name for place in outside)
            wrong("regs", f"uses {listed} here, which its signature does not declare")

    def used(self, body: List[ir.Stmt]) -> List[Reg]:
        """Registers the statements bind, read or write, in the order they first appear.

        A variable counts when it is written ``in`` a register; the register of any other is not chosen yet.
        """
        found: List[Reg] = []

        def add(place: Optional[Reg]) -> None:
            if place is not None and place not in found:
                found.append(place)

        def operand(value: Any) -> None:
            if isinstance(value, ir.Named):
                add(self.places.get(value.name))
            elif isinstance(value, ir.Half) and value.name in self.places:
                add({(Reg.X, True): Reg.XH, (Reg.X, False): Reg.XL, (Reg.Y, True): Reg.YH,
                     (Reg.Y, False): Reg.YL}[self.places[value.name], value.high])

        for _path, stmt in ir.walk(tuple(body)):
            if isinstance(stmt, ir.RegDecl):
                add(self.places.get(stmt.name))
            if isinstance(stmt, (ir.If, ir.Loop)) and isinstance(stmt.cond, ir.Compare):
                operand(stmt.cond.lhs)
                operand(stmt.cond.rhs)
            if not isinstance(stmt, ir.Tick):
                continue
            for effect in stmt.effects:
                if isinstance(effect, (ir.Sample, ir.Clear)):
                    add(Reg.Y)
                elif isinstance(effect, ir.Emit):
                    add(Reg.X)
                for field in ("dst", "src", "base"):
                    operand(getattr(effect, field, None))
        return found

    # ---- the instance ---------------------------------------------------------

    def instance(self, inst: s.Instance, procs: Dict[str, Optional[ir.Proc]]) -> ir.Instance:
        found = self.top.lookup(inst.proc)
        if found is POISON:
            raise _Abort()
        if not (isinstance(found, Item) and isinstance(found.node, s.Proc)):
            what = "not defined" if found is None else describe(found)
            raise self.error("E0901", f"`{inst.name}` is an instance of `{inst.proc}`, which is {what}: an instance "
                             "binds a proc", inst.proc_loc,
                             hint=_suggest(inst.proc, [name for name, value in self.top.names.items()
                                                       if isinstance(value, Item) and isinstance(value.node, s.Proc)]))
        proc = procs.get(inst.proc)
        if proc is None:
            raise _Abort()
        params = {param.name: param for param in proc.params}
        bound: Dict[str, Any] = {}
        where: Dict[str, Loc] = {}
        taken: Dict[Tuple[str, int], Tuple[str, Loc]] = {}
        frame = _Frame()
        for binding in inst.bindings:
            param = params.get(binding.param)
            if param is None or binding.param in bound:
                if param is None:
                    message = f"`{inst.proc}` has no parameter `{binding.param}`"
                    notes = []
                else:
                    message = f"`{binding.param}` is bound twice"
                    notes = [Note("first bound here", where[binding.param])]
                self.report("E0902", message, binding.param_loc, notes,
                            _suggest(binding.param, params) if param is None else None)
                continue
            where[binding.param] = binding.param_loc
            try:
                bound[binding.param] = self.bind(inst, param, binding, taken, frame)
            except _Abort:
                bound[binding.param] = None
        for param in proc.params:
            if isinstance(param, (ir.In, ir.Out, ir.Event)) and param.name not in bound:
                self.report("E0906", f"`{inst.name}` does not bind the parameter `{param.name}`", inst.loc,
                            [Note("declared here", param.loc)],
                            hint=f"bind it in the instance: `{param.name} = "
                                 f"{'EVTn' if isinstance(param, ir.Event) else 'CHn'}`")
        core = None
        if inst.core is not None:
            try:
                core = self.integer(inst.core, self.top, frame, "the core")
                if not 0 <= core < chip.CORE_COUNT:
                    self.report("E0907", f"core {core} does not exist: the {chip.NAME} has the cores "
                                f"0..{chip.CORE_COUNT - 1}", inst.core.loc)
            except _Abort:
                pass
        if any(value is None for value in bound.values()):
            raise _Abort()
        pins = tuple((param.name, bound[param.name]) for param in proc.params
                     if isinstance(param, (ir.In, ir.Out)) and param.name in bound)
        events = tuple((param.name, bound[param.name]) for param in proc.params
                       if isinstance(param, ir.Event) and param.name in bound)
        return ir.Instance(inst.name, inst.proc, pins, events, core, inst.loc)

    def bind(self, inst: s.Instance, param: ir.Param, binding: s.Binding, taken: Dict[Tuple[str, int], Tuple[str, Loc]],
             frame: _Frame) -> Any:
        value = binding.value
        if isinstance(param, (ir.ShiftIn, ir.ShiftOut)):
            raise self.error("E0902", f"`{param.name}` is a shift channel and takes no binding: it shifts the pins "
                             "of the parameter it is given", binding.param_loc)
        if isinstance(param, ir.Event):
            if not (isinstance(value, s.Numbered) and value.kind == "EVT"):
                raise self.error("E0902", f"`{param.name}` is an event parameter, bound to `EVTn`", value.loc)
            if not 0 <= value.number < isa.EVENTS:
                raise self.error("E0903", f"EVT{value.number} does not exist: the events are EVT0..EVT{isa.EVENTS - 1}",
                                 value.loc)
            self.claim(taken, ("event", value.number), f"EVT{value.number}", param.name, value.loc)
            return value.number
        kind = type(param).__name__
        if isinstance(value, s.Numbered) and value.kind == "CH":
            channels = range(value.number, value.number + 1)
        elif isinstance(value, s.Channels):
            lo = self.integer(value.lo, self.top, frame, "a channel")
            hi = self.integer(value.hi, self.top, frame, "a channel")
            channels = range(lo, hi)
        else:
            raise self.error("E0902", f"`{param.name}` is an {kind} parameter, bound to channels: `CHn` or "
                             "`CH[a..b]`", value.loc)
        # The bounds are checked on the range itself: `CH[0..1 << 40]` is never made a list.
        if channels and not (0 <= channels[0] and channels[-1] < isa.CHANNELS):
            first = channels[0] if not 0 <= channels[0] < isa.CHANNELS else isa.CHANNELS
            raise self.error("E0903", f"CH{first} does not exist: a core has the channels CH0..CH{isa.CHANNELS - 1}",
                             value.loc)
        channels = list(channels)
        if len(channels) != param.width:
            raise self.error("E0904", f"`{param.name}` is {kind}<{param.width}>, and it is bound to "
                             f"{len(channels)} channel{'s' if len(channels) != 1 else ''}", value.loc,
                             [Note("declared here", param.loc)])
        for channel in channels:
            self.claim(taken, (kind, channel), f"CH{channel}", param.name, value.loc)
        return tuple(channels)

    def claim(self, taken: Dict[Tuple[str, int], Tuple[str, Loc]], key: Tuple[str, int], what: str, param: str,
              loc: Loc) -> None:
        if key in taken:
            other, other_loc = taken[key]
            direction = {"In": "an input of ", "Out": "an output of ", "event": ""}[key[0]]
            raise self.error("E0905", f"{what} is bound to `{param}` and to `{other}`: a channel or an event is "
                             f"{direction}one pin", loc, [Note(f"bound to `{other}` here", other_loc)])
        taken[key] = (param, loc)


# ---- entry --------------------------------------------------------------------


@dataclass(frozen=True)
class Expanded:
    """The unit of a source file before its registers are allocated, and the variables of its proc."""

    unit: ir.Unit
    #: Every variable of the proc, borrowed ones included, in the order they are declared.
    variables: Tuple[Variable, ...]
    #: What the statements written as instructions mean, naming the statements of ``unit``.
    claims: Tuple[claims.Claim, ...] = ()


def unit(tree: s.File, std: s.File, params: Params = Params(), timed: bool = False) -> Expanded:
    """The unit of a syntax tree without syntax errors, the standard library ``std`` visible to it.

    :param timed: assert the time of a signature with an upper end (``time: 3cyc``, ``time: 2cyc..5cyc``)
        on every call: ``let`` of an instant before the body, ``static_assert`` of ``==`` or ``<=`` after
        it.  A proc in RAM keeps the statements of such an assertion in the TCM (:mod:`ptmc.kernel.place`),
        so the time holds there as well; nothing else depends on it.
    :raises PtmcError: the expansion found errors; all of them are reported.
    """
    return _Expander(params, timed).unit(tree, std)
