# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""The instructions the expansion chose for a statement have the meaning of the statement.

:mod:`ptmc.frontend.expand` writes an assignment, a condition or a
``repeat`` as kernel statements and records a claim
(:mod:`ptmc.verify.claims`) next to them.  :func:`check` judges every claim
on the unit before the allocation, with the registers the allocation chose,
and raises :class:`~ptmc.diag.TranslationError` when one does not hold.  It
runs on every build.

**What is shared with the expansion.**  Nothing but the claims and the
kernel IR: this module does not import :mod:`ptmc.frontend`.  What an
instruction does comes from :func:`ptmc.machine.step.apply` and
:func:`ptmc.machine.step.compare` under the :class:`~ptmc.machine.params.Params`
of the build, on operands resolved by :mod:`ptmc.kernel.atom`; so a
parameter that changes what an instruction does changes the verdict.  A
hole of a claim is where the expansion put a block of the source, which arm
or which loop; the statements it holds are those the expansion wrote for
that block, and the check finds them there before it judges where control
goes, so reaching a hole is reaching the block of the source.  Which arm the
condition selects, and whether its JMP tests it or its negation, is never
read from the expansion: the check evaluates the condition of the claim and
runs the JMPs.

**Exact, not sampled.**  The registers hold symbolic values: each bit is a
binary decision diagram (:class:`_Bdd`) over the bits the statement starts
from, so every comparison of two results is a comparison of functions, for
every value of every input at once.  The step functions run unchanged on
those values (:class:`Sym`).  A test whose outcome depends on the inputs
splits the run: :func:`_explore` runs the statements once for each path,
with the condition of the path as a decision diagram, so every outcome of
every comparison is judged, the boundary of a constant comparison included.
A loop is judged one round at a time: from the start of its body, with the
registers the body may change replaced by new symbols, the next round must
start, or the loop end, exactly as the claim says.  The rounds of a
``repeat`` follow by induction: its counter holds the number of rounds still
to come at the start of each round.

**What is not judged here.**  Whether a borrowed register is free, the
widths of the registers and the ownership of each are checked by
:mod:`ptmc.frontend.allocate` and :mod:`ptmc.kernel.registers`.  A claim
whose instructions the machine model refuses (:mod:`ptmc.kernel.atom`) is
skipped: the kernel checks refuse the program with that diagnostic.
"""

from __future__ import annotations

import dataclasses
import types
from typing import Callable
from typing import Dict
from typing import List
from typing import Optional
from typing import Sequence
from typing import Set
from typing import Tuple
from typing import Union

from ..diag import PtmcError
from ..diag import TranslationError
from ..kernel import atom
from ..kernel import ir
from ..machine import step
from ..machine.isa import Reg
from ..machine.params import Params
from ..machine.params import Unmodelled
from ..machine.state import REG_WIDTH
from ..machine.state import Core
from ..machine.state import IoConfig
from . import claims

#: Bits of a symbolic value: enough for a 64 bit constant shifted by 31 and for any sum of them.
_BITS = 136
#: Symbolic inputs one check may use; bit ``i`` of input ``n`` is variable ``i * _SLOTS + n``.
_SLOTS = 32
#: Paths one run of a claim may take before the check gives up, which a defect would cause.
_MOST_PATHS = 512
_WHOLE = (Reg.X, Reg.Y, Reg.A, Reg.B)
_HALF = {Reg.XH: (Reg.X, 16), Reg.XL: (Reg.X, 0), Reg.YH: (Reg.Y, 16), Reg.YL: (Reg.Y, 0)}


def _fail(item: str, where: str, expected: object, actual: object) -> TranslationError:
    return TranslationError("selection", item, where, expected, actual)


# ---- decision diagrams ----------------------------------------------------------


class _Bdd:
    """Reduced ordered binary decision diagrams; node 0 is false, node 1 true."""

    def __init__(self) -> None:
        self.nodes: List[Tuple[int, int, int]] = [(1 << 30, 0, 0), (1 << 30, 1, 1)]
        self.unique: Dict[Tuple[int, int, int], int] = {}
        self.memo: Dict[Tuple[int, int, int], int] = {}
        self.oracle: Optional[_Oracle] = None

    def node(self, var: int, low: int, high: int) -> int:
        if low == high:
            return low
        key = (var, low, high)
        found = self.unique.get(key)
        if found is None:
            found = len(self.nodes)
            self.nodes.append(key)
            self.unique[key] = found
        return found

    def var(self, var: int) -> int:
        return self.node(var, 0, 1)

    def ite(self, f: int, g: int, h: int) -> int:
        if f == 1:
            return g
        if f == 0:
            return h
        if g == h:
            return g
        if g == 1 and h == 0:
            return f
        key = (f, g, h)
        found = self.memo.get(key)
        if found is not None:
            return found
        top = min(self.nodes[f][0], self.nodes[g][0], self.nodes[h][0])
        parts = []
        for side in (1, 2):
            parts.append(self.ite(*(self.nodes[n][side] if self.nodes[n][0] == top else n for n in (f, g, h))))
        found = self.node(top, parts[0], parts[1])
        self.memo[key] = found
        return found

    def not_(self, f: int) -> int:
        return self.ite(f, 0, 1)

    def and_(self, f: int, g: int) -> int:
        return self.ite(f, g, 0)

    def or_(self, f: int, g: int) -> int:
        return self.ite(f, 1, g)

    def xor(self, f: int, g: int) -> int:
        return self.ite(f, self.not_(g), g)


class SymBool:
    """A truth value that depends on the inputs; making it a ``bool`` asks the path being run (:func:`_explore`)."""

    def __init__(self, bdd: _Bdd, node: int) -> None:
        self.bdd = bdd
        self.node = node
        self.decided: Optional[bool] = None

    def __bool__(self) -> bool:
        if self.node in (0, 1):
            return self.node == 1
        if self.decided is None:
            if self.bdd.oracle is None:
                raise _fail("path", "a symbolic comparison", "an active path", "none")
            self.decided = self.bdd.oracle.decide(self.node)
        return self.decided


class Sym:
    """An integer whose bits are decision diagrams: two's complement on :data:`_BITS` bits, as Python's ints.

    It takes the operators :mod:`ptmc.machine.step` and :mod:`ptmc.machine.state`
    apply to register values, with another :class:`Sym` or an ``int``.
    """

    __hash__ = object.__hash__

    def __init__(self, bdd: _Bdd, bits: Sequence[int]) -> None:
        self.bdd = bdd
        self.bits = tuple(bits)

    @classmethod
    def const(cls, bdd: _Bdd, value: int) -> "Sym":
        if not -(1 << (_BITS - 2)) <= value < 1 << (_BITS - 2):
            raise ValueError(f"{value} does not fit a symbolic value")
        return cls(bdd, [(value >> i) & 1 for i in range(_BITS)])

    def _of(self, other: Union["Sym", int]) -> "Sym":
        return other if isinstance(other, Sym) else Sym.const(self.bdd, other)

    def _bitwise(self, other: Union["Sym", int], op: Callable[[int, int], int]) -> "Sym":
        other = self._of(other)
        return Sym(self.bdd, [op(a, b) for a, b in zip(self.bits, other.bits)])

    def __and__(self, other):
        return self._bitwise(other, self.bdd.and_)

    def __or__(self, other):
        return self._bitwise(other, self.bdd.or_)

    def __xor__(self, other):
        return self._bitwise(other, self.bdd.xor)

    __rand__ = __and__
    __ror__ = __or__
    __rxor__ = __xor__

    def __invert__(self):
        return Sym(self.bdd, [self.bdd.not_(bit) for bit in self.bits])

    def _sum(self, other: "Sym", carry: int) -> "Sym":
        bdd = self.bdd
        out = []
        for a, b in zip(self.bits, other.bits):
            half = bdd.xor(a, b)
            out.append(bdd.xor(half, carry))
            carry = bdd.or_(bdd.and_(a, b), bdd.and_(carry, half))
        return Sym(bdd, out)

    def __add__(self, other):
        return self._sum(self._of(other), 0)

    __radd__ = __add__

    def __sub__(self, other):
        return self._sum(~self._of(other), 1)

    def __rsub__(self, other):
        return self._of(other)._sum(~self, 1)

    def __neg__(self):
        return Sym.const(self.bdd, 0) - self

    def __lshift__(self, count: int):
        if type(count) is not int or count < 0:
            raise TypeError(f"a symbolic value is shifted by a constant, not {count!r}")
        return Sym(self.bdd, ([0] * count + list(self.bits))[:_BITS])

    def __rshift__(self, count: int):
        if type(count) is not int or count < 0:
            raise TypeError(f"a symbolic value is shifted by a constant, not {count!r}")
        return Sym(self.bdd, list(self.bits[count:]) + [self.bits[-1]] * min(count, _BITS))

    def __mul__(self, factor: int):
        if type(factor) is not int:
            raise TypeError(f"a symbolic value is multiplied by a constant, not {factor!r}")
        total = Sym.const(self.bdd, 0)
        for shift in range(abs(factor).bit_length()):
            if abs(factor) >> shift & 1:
                total = total + (self << shift)
        return -total if factor < 0 else total

    __rmul__ = __mul__

    def same(self, other: Union["Sym", int]) -> int:
        """The decision diagram of ``self == other``."""
        other = self._of(other)
        node = 1
        for a, b in zip(self.bits, other.bits):
            node = self.bdd.and_(node, self.bdd.not_(self.bdd.xor(a, b)))
        return node

    def __eq__(self, other):
        return SymBool(self.bdd, self.same(other))

    def __ne__(self, other):
        return SymBool(self.bdd, self.bdd.not_(self.same(other)))

    def __lt__(self, other):
        # the operands are far from the ends of the range, so the difference does not overflow
        return SymBool(self.bdd, (self - self._of(other)).bits[-1])

    def __gt__(self, other):
        return SymBool(self.bdd, (self._of(other) - self).bits[-1])

    def __le__(self, other):
        return SymBool(self.bdd, self.bdd.not_((self > other).node))

    def __ge__(self, other):
        return SymBool(self.bdd, self.bdd.not_((self < other).node))

    def __bool__(self):
        raise TypeError("a symbolic value has no truth value")


def _node(value: Union[SymBool, bool]) -> int:
    if isinstance(value, SymBool):
        return value.node
    return 1 if value else 0


def _mux(bdd: _Bdd, select: int, one: Union[Sym, int], other: Union[Sym, int]) -> Sym:
    one = one if isinstance(one, Sym) else Sym.const(bdd, one)
    other = other if isinstance(other, Sym) else Sym.const(bdd, other)
    return Sym(bdd, [bdd.ite(select, a, b) for a, b in zip(one.bits, other.bits)])


class _Inputs:
    """The symbolic values a check starts from."""

    def __init__(self, bdd: _Bdd) -> None:
        self.bdd = bdd
        self.used = 0

    def fresh(self, width: int) -> Sym:
        slot = self.used
        if slot >= _SLOTS:
            raise _fail("inputs", "a claim", f"at most {_SLOTS} symbolic inputs", "more")
        self.used += 1
        bits = [self.bdd.var(i * _SLOTS + slot) for i in range(width)]
        return Sym(self.bdd, bits + [0] * (_BITS - width))


# ---- runs along every path --------------------------------------------------------


class _Oracle:
    """The decisions of one run: replayed from ``prefix``, then false first, with the other side left to run."""

    def __init__(self, bdd: _Bdd, prefix: Sequence[bool]) -> None:
        self.bdd = bdd
        self.prefix = list(prefix)
        self.taken: List[bool] = []
        self.pending: List[List[bool]] = []
        self.path = 1

    def decide(self, node: int) -> bool:
        bdd = self.bdd
        can = (bdd.and_(self.path, node) != 0, bdd.and_(self.path, bdd.not_(node)) != 0)
        if all(can):
            index = len(self.taken)
            if index < len(self.prefix):
                choice = self.prefix[index]
            else:
                choice = False
                self.pending.append(self.taken + [True])
            self.taken.append(choice)
        else:
            choice = can[0]
        self.path = bdd.and_(self.path, node if choice else bdd.not_(node))
        return choice


def _explore(bdd: _Bdd, run: Callable[[], object], what: str) -> List[Tuple[int, object]]:
    """``run()`` once along every path its decisions can take: the condition of each path and what it returned."""
    stack: List[List[bool]] = [[]]
    found: List[Tuple[int, object]] = []
    while stack:
        oracle = _Oracle(bdd, stack.pop())
        previous = bdd.oracle
        bdd.oracle = oracle
        try:
            result = run()
        finally:
            bdd.oracle = previous
        found.append((oracle.path, result))
        stack.extend(oracle.pending)
        if len(found) > _MOST_PATHS:
            raise _fail("paths", what, f"at most {_MOST_PATHS}", "more")
    return found


def _timeline(core: Core, params: Params, pins: Union[Sym, int]) -> types.SimpleNamespace:
    """What :func:`ptmc.machine.step.apply`, ``compare`` and ``level`` read of a run, without the environment."""
    log = types.SimpleNamespace(events_set=0, ififo_pushed=None, ififo_dropped=None, ofifo_popped=None)
    return types.SimpleNamespace(core=core, params=params, io=IoConfig(), log=log,
                                 inputs=types.SimpleNamespace(pins=pins, triggers=0, pads=0))


def _read(core: Core, reg: Reg) -> Union[Sym, int]:
    return core.read(reg)


# ---- walking a region ---------------------------------------------------------------


@dataclasses.dataclass
class _Frame:
    """A block being run: the statements, the next one, and what holds the block."""

    block: Tuple[ir.Stmt, ...]
    index: int
    #: ``region``, ``arm`` of an ``if`` or ``body`` of a loop.
    kind: str
    owner: Optional[ir.Stmt]
    arm: int


@dataclasses.dataclass
class _Stop:
    """Where a run of a region ended: a hole, its end (``after``), or a ``break`` / ``continue`` out of it."""

    kind: str
    hole: Optional[claims.Hole] = None
    frames: Tuple[_Frame, ...] = ()


class _Walk:
    """Runs the statements of a region on a core, up to the first hole it enters."""

    def __init__(self, names: atom.Scope, holes: Sequence[claims.Hole], tl: types.SimpleNamespace, where: str) -> None:
        self.names = names
        self.holes = {(id(hole.owner), hole.arm): hole for hole in holes}
        self.tl = tl
        self.where = where

    def test(self, cond: ir.Test) -> Union[SymBool, bool]:
        made = atom.test_of(cond, self.names)
        if isinstance(made, atom.LevelTest):
            return step.level(self.tl, made.signal) == made.level
        return step.compare(self.tl, made)

    def run(self, frames: List[_Frame], resumed: bool = False, jump: Optional[str] = None) -> _Stop:
        if jump is not None:
            stop = self.leave(frames, jump)
            if stop is not None:
                return stop
            resumed = False
        while True:
            top = frames[-1]
            hole = self.holes.get((id(top.owner), top.arm))
            if hole is not None and top.index == hole.start and not resumed:
                return _Stop("hole", hole, tuple(dataclasses.replace(frame) for frame in frames))
            resumed = False
            if top.index >= len(top.block):
                stop = self.end(frames)
                if stop is not None:
                    return stop
                continue
            stmt = top.block[top.index]
            if isinstance(stmt, ir.Tick):
                made = atom.step_of(stmt, self.names)
                if made is not None and step.apply(self.tl, made) is not step.Progress.DONE:
                    raise _fail("step", self.where, "a step that completes", made)
                top.index += 1
            elif isinstance(stmt, ir.If):
                arm = 0 if self.test(stmt.cond) else 1
                frames.append(_Frame(ir.blocks(stmt)[arm], 0, "arm", stmt, arm))
            elif isinstance(stmt, ir.Loop):
                frames.append(_Frame(stmt.body, 0, "body", stmt, 0))
            elif isinstance(stmt, (ir.Break, ir.Continue)):
                stop = self.leave(frames, "break" if isinstance(stmt, ir.Break) else "continue")
                if stop is not None:
                    return stop
            elif isinstance(stmt, (ir.RegDecl, ir.Drop)):
                top.index += 1
            else:
                raise _fail("statement", self.where, "a tick, an if, a loop or a jump", type(stmt).__name__)

    def end(self, frames: List[_Frame]) -> Optional[_Stop]:
        """The end of the block on top: of the region, of an arm, or of a round of a loop."""
        top = frames.pop()
        if top.kind == "region":
            return _Stop("after")
        if top.kind == "body" and (top.owner.cond is None or self.test(top.owner.cond)):
            frames.append(_Frame(top.block, 0, "body", top.owner, 0))
            return None
        frames[-1].index += 1
        return None

    def leave(self, frames: List[_Frame], jump: str) -> Optional[_Stop]:
        """``break`` or ``continue`` from the block on top."""
        while frames[-1].kind != "body":
            if frames[-1].kind == "region":
                return _Stop(jump)
            frames.pop()
        if jump == "continue":
            frames[-1].index = len(frames[-1].block)
            return None
        frames.pop()
        frames[-1].index += 1
        return None


# ---- the check ----------------------------------------------------------------------


class _Check:
    def __init__(self, unit: ir.Unit, places: Dict[str, Reg], params: Params) -> None:
        self.unit = unit
        self.params = params
        regs = dict(places)
        for _path, stmt in ir.walk(unit.proc.body):
            if isinstance(stmt, ir.RegDecl) and stmt.name not in regs:
                regs[stmt.name] = stmt.place
        self.names = atom.Scope({param.name: param for param in unit.proc.params}, regs,
                                dict(unit.instance.pins), dict(unit.instance.events))

    # ---- shared pieces -------------------------------------------------------------

    def start(self, bdd: _Bdd, inputs: _Inputs) -> Dict[Reg, Sym]:
        return {reg: inputs.fresh(REG_WIDTH[reg]) for reg in _WHOLE}

    def core(self, start: Dict[Reg, Union[Sym, int]]) -> Core:
        return Core(x=start[Reg.X], y=start[Reg.Y], a=start[Reg.A], b=start[Reg.B], evt=start.get("evt", 0))

    def place(self, name: str) -> Reg:
        return self.names.regs[name]

    def value_of(self, core: Core, name: str) -> Union[Sym, int]:
        return core.read(self.place(name))

    def equal(self, bdd: _Bdd, path: int, one: Union[Sym, int], other: Union[Sym, int], width: int) -> bool:
        one = one if isinstance(one, Sym) else Sym.const(bdd, one)
        other = other if isinstance(other, Sym) else Sym.const(bdd, other)
        return all(bdd.and_(path, bdd.xor(a, b)) == 0 for a, b in zip(one.bits[:width], other.bits[:width]))

    def kept(self, bdd: _Bdd, path: int, core: Core, start: Core, free: Set[Reg], where: str) -> None:
        """Every register that shares no bit with one of ``free`` holds what it held at the start, on ``path``."""
        for reg in (Reg.X, Reg.Y, Reg.A, Reg.B, Reg.XH, Reg.XL, Reg.YH, Reg.YL):
            if any(_overlap(reg, each) for each in free):
                continue
            if not self.equal(bdd, path, core.read(reg), start.read(reg), REG_WIDTH[reg]):
                raise _fail("register", where, f"{reg.name} as it was", f"{reg.name} changed")

    def steps(self, ticks: Sequence[ir.Tick]) -> Optional[List[Optional[step.Step]]]:
        """The step of every tick, or None when the machine model refuses one (the kernel reports it)."""
        try:
            return [atom.step_of(tick, self.names) for tick in ticks]
        except PtmcError:
            return None

    def evaluate(self, value: claims.Value, width: int, core: Core, words: Dict[claims.Word, Sym]) -> Union[Sym, int]:
        """``value`` of the claim, every step cut to ``width`` bits, on the registers of ``core``."""
        mask = (1 << width) - 1
        if isinstance(value, claims.Const):
            return value.value
        if isinstance(value, claims.Var):
            return self.value_of(core, value.name)
        if isinstance(value, claims.Word):
            return words[value]
        left = self.evaluate(value.left, width, core, words)
        right = self.evaluate(value.right, width, core, words)
        if value.op == "*" and isinstance(left, int):
            # a product commutes: `8 * w` is `w * 8`
            left, right = right, left
        if not isinstance(right, int) and value.op not in ("+", "-", "^", "|", "&"):
            raise _fail("claim", "a value", "a constant on the right", value)
        op = value.op
        if op in ("/", "%"):
            if right <= 0 or right & (right - 1):
                raise _fail("claim", "a value", "a power of two", right)
            result = left >> (right.bit_length() - 1) if op == "/" else left & (right - 1)
        else:
            result = {"+": lambda: left + right, "-": lambda: left - right, "^": lambda: left ^ right,
                      "|": lambda: left | right, "&": lambda: left & right, "<<": lambda: left << right,
                      ">>": lambda: left >> right, "*": lambda: left * right}[op]()
        return result & mask

    # ---- assignments and stores ----------------------------------------------------

    def assign(self, claim: Union[claims.Assign, claims.Store]) -> None:
        where = f"the statement at {claim.loc}"
        made = self.steps(claim.ticks)
        if made is None:
            return
        bdd = _Bdd()
        inputs = _Inputs(bdd)
        start = self.core(self.start(bdd, inputs))
        core = self.core({reg: start.read(reg) for reg in _WHOLE})
        tl = _timeline(core, self.params, 0)
        words: Dict[claims.Word, Sym] = {}
        stored = None
        for number, (tick, done) in enumerate(zip(claim.ticks, made)):
            if isinstance(done, step.RegUpdate):
                if step.apply(tl, done) is not step.Progress.DONE:
                    raise _fail("step", where, "a SET that completes", done)
                continue
            effect = tick.effects[0]
            if isinstance(done, step.Load):
                word = self.word(effect, claim, start, bdd, where)
                if word not in words:
                    words[word] = inputs.fresh(32)
                core.write(done.rd, words[word])
            elif isinstance(done, step.Store) and isinstance(claim, claims.Store) and number == len(made) - 1:
                stored = (done, effect)
            else:
                raise _fail("tick", where, "a SET, a load into a borrowed register or the store", done)
        if isinstance(claim, claims.Assign):
            width = claim.width
            expected = self.evaluate(claim.value, width, start, words)
            if not self.equal(bdd, 1, self.value_of(core, claim.dst), expected, width):
                raise _fail("value", where, f"`{claim.dst}` = {claims_text(claim.value)}", "another value")
            free = {self.place(claim.dst)} | ({self.place(claim.via)} if claim.via else set())
        else:
            if stored is None:
                raise _fail("store", where, "a store last", "none")
            done, effect = stored
            expected = self.evaluate(claim.value, 32, start, words)
            if not self.equal(bdd, 1, core.read(done.rn), expected, 32):
                raise _fail("value", where, f"the word {claims_text(claim.value)}", "another word")
            self.address(done.base, done.offset, claim.base, claim.offset, core, start, bdd, where)
            free = {self.place(claim.via)} if claim.via else set()
        self.kept(bdd, 1, core, start, free, where)

    def word(self, effect: ir.Load, claim: Union[claims.Assign, claims.Store], start: Core, bdd: _Bdd,
             where: str) -> claims.Word:
        """The word of the claim the load ``effect`` reads, at the same address."""
        value = claim.value
        if not isinstance(value, claims.Word):
            raise _fail("load", where, "a claim of a loaded word", claims_text(value))
        base = None if effect.base is None else self.names.regs[effect.base.name]
        self.address(base, effect.offset, value.base, value.offset, start, start, bdd, where)
        return value

    def address(self, base: Optional[Reg], offset: int, claimed: Optional[str], claimed_offset: int, core: Core,
                start: Core, bdd: _Bdd, where: str) -> None:
        if (base is None) != (claimed is None):
            raise _fail("address", where, "the base of the statement", base)
        if base is None:
            if offset != claimed_offset:
                raise _fail("address", where, hex(claimed_offset), hex(offset))
            return
        actual = (core.read(base) + offset) & 0xFFFFFFFF
        expected = (self.value_of(start, claimed) + claimed_offset) & 0xFFFFFFFF
        if not self.equal(bdd, 1, actual, expected, 32):
            raise _fail("address", where, f"`{claimed}` + {claimed_offset}", "another address")

    # ---- conditions -------------------------------------------------------------------

    def truth(self, cond: claims.Cond, values: Dict[str, Union[Sym, int]], guard: int, bdd: _Bdd,
              tl: types.SimpleNamespace) -> int:
        """The decision diagram of ``cond`` on ``values``; a decrement it evaluates under ``guard`` updates them."""
        if isinstance(cond, claims.Level):
            signal = self.level_signal(cond.signal)
            return _node(step.level(tl, signal) == cond.level)
        if isinstance(cond, claims.Compare):
            lhs = values[cond.lhs]
            rhs = cond.rhs.value if isinstance(cond.rhs, claims.Const) else values[cond.rhs.name]
            lhs_s = lhs if isinstance(lhs, Sym) else Sym.const(bdd, lhs)
            node = _node({"==": lhs_s == rhs, "!=": lhs_s != rhs, "<": lhs_s < rhs, ">": lhs_s > rhs,
                          "<=": lhs_s <= rhs, ">=": lhs_s >= rhs}[cond.op])
            if cond.decrement:
                values[cond.lhs] = _mux(bdd, guard, (lhs_s - 1) & 0xFFFF, lhs_s)
            return node
        result = 1 if isinstance(cond, claims.All) else 0
        for part in cond.parts:
            if isinstance(cond, claims.All):
                result = bdd.and_(result, self.truth(part, values, bdd.and_(guard, result), bdd, tl))
            else:
                result = bdd.or_(result, self.truth(part, values, bdd.and_(guard, bdd.not_(result)), bdd, tl))
        return result

    def level_signal(self, signal: ir.Signal) -> Union[step.Pin, step.Event]:
        if isinstance(signal, ir.PinRef):
            return step.Pin(self.names.pins[signal.param][signal.index])
        return step.Event(self.names.events[signal.param])

    def bindings(self, cond: claims.Cond) -> List[str]:
        if isinstance(cond, claims.Compare):
            return [cond.lhs] + ([cond.rhs.name] if isinstance(cond.rhs, claims.Var) else [])
        if isinstance(cond, claims.Level):
            return []
        return [name for part in cond.parts for name in self.bindings(part)]

    def borrowed(self, region: Sequence[ir.Stmt]) -> Set[Reg]:
        return {self.place(stmt.name) for stmt in region if isinstance(stmt, ir.RegDecl)}

    def state(self, bdd: _Bdd, inputs: _Inputs) -> Tuple[Dict, Sym]:
        start: Dict = dict(self.start(bdd, inputs))
        start["evt"] = inputs.fresh(16)
        return start, inputs.fresh(32)

    def held(self, hole: claims.Hole, where: str) -> None:
        """``hole`` holds the statements of its block of the source: reaching it is reaching that block."""
        blocks = ir.blocks(hole.owner)
        found = blocks[hole.arm][hole.start:hole.stop] if 0 <= hole.arm < len(blocks) else ()
        if len(found) != len(hole.stmts) or any(one is not other for one, other in zip(found, hole.stmts)):
            raise _fail("hole", where, "the statements of the block of the source", "other statements")

    def judge(self, bdd: _Bdd, path: int, truth: int, stop: _Stop, then: claims.Outcome, orelse: claims.Outcome,
              where: str) -> None:
        """``stop`` is where control goes when the condition is ``truth``, on ``path``."""
        def reached(outcome: claims.Outcome) -> bool:
            if isinstance(outcome, claims.Hole):
                return stop.kind == "hole" and stop.hole is outcome
            return stop.kind == outcome

        if reached(then) and (reached(orelse) or bdd.and_(path, bdd.not_(truth)) == 0):
            return
        if reached(orelse) and bdd.and_(path, truth) == 0:
            return
        if stop.kind == "hole":
            went = "the true branch" if reached(then) else "the false branch" if reached(orelse) else "another block"
        else:
            went = "the end of the statement" if stop.kind == "after" else f"`{stop.kind}`"
        raise _fail("control", where, "the branch the condition selects", f"{went} for some value of the inputs")

    def after(self, bdd: _Bdd, path: int, cond: claims.Cond, values: Dict, core: Core, start: Core,
              free: Set[Reg], where: str) -> None:
        """The registers on ``path``: a decrement as the claim says, the borrowed ones free, the rest kept."""
        for name in dict.fromkeys(self.bindings(cond)):
            place = self.place(name)
            if not self.equal(bdd, path, core.read(place), values[name], REG_WIDTH[place]):
                raise _fail("register", where, f"`{name}` as the condition leaves it", "another value")
        self.kept(bdd, path, core, start, free | {self.place(name) for name in self.bindings(cond)}, where)

    def branch(self, claim: claims.Branch) -> None:
        where = f"the condition at {claim.loc}"
        bdd = _Bdd()
        inputs = _Inputs(bdd)
        start_values, pins = self.state(bdd, inputs)
        holes = [outcome for outcome in (claim.then, claim.orelse) if isinstance(outcome, claims.Hole)]
        for hole in holes:
            self.held(hole, where)
        free = self.borrowed(claim.region)

        def run() -> object:
            start = self.core(start_values)
            core = self.core(start_values)
            tl = _timeline(core, self.params, pins)
            stop = _Walk(self.names, holes, tl, where).run([_Frame(claim.region, 0, "region", None, 0)])
            return stop, core, start, tl

        for path, (stop, core, start, tl) in self.paths(bdd, run, where):
            values = {name: self.value_of(start, name) for name in self.bindings(claim.cond)}
            truth = self.truth(claim.cond, values, 1, bdd, tl)
            self.judge(bdd, path, truth, stop, claim.then, claim.orelse, where)
            self.after(bdd, path, claim.cond, values, core, start, free, where)

    def paths(self, bdd: _Bdd, run: Callable[[], object], where: str) -> List:
        try:
            return [(path, result) for path, result in _explore(bdd, run, where)]
        except (PtmcError, Unmodelled):
            return []

    def body_entry(self, claim: Union[claims.While, claims.Repeat], where: str, bdd: _Bdd, start_values: Dict,
                   pins: Sym) -> List[Tuple[int, _Stop, Core, Core]]:
        def run() -> object:
            start = self.core(start_values)
            core = self.core(start_values)
            tl = _timeline(core, self.params, pins)
            stop = _Walk(self.names, [claim.body], tl, where).run([_Frame(claim.region, 0, "region", None, 0)])
            return stop, core, start

        return [(path, *result) for path, result in self.paths(bdd, run, where)]

    def rounds(self, claim: Union[claims.While, claims.Repeat], frames: Tuple[_Frame, ...], start_values: Dict,
               pins: Sym, where: str, bdd: _Bdd) -> Dict[str, List]:
        """From the start of the body, with the registers in ``start_values``: where the end of the body, and
        each ``continue`` and ``break`` the body has of its own, go."""
        out: Dict[str, List] = {}
        body = ir.blocks(claim.body.owner)[claim.body.arm][claim.body.start:claim.body.stop]
        for jump in (None,) + tuple(sorted(_jumps(body))):
            def run(jump=jump) -> object:
                start = self.core(start_values)
                core = self.core(start_values)
                tl = _timeline(core, self.params, pins)
                resumed = [dataclasses.replace(frame) for frame in frames]
                if jump is None:
                    resumed[-1].index = claim.body.stop
                stop = _Walk(self.names, [claim.body], tl, where).run(resumed, resumed=jump is None, jump=jump)
                return stop, core, start, tl

            out[jump or "end"] = self.paths(bdd, run, where)
        return out

    def loop(self, claim: claims.While) -> None:
        where = f"the loop at {claim.loc}"
        self.held(claim.body, where)
        bdd = _Bdd()
        inputs = _Inputs(bdd)
        start_values, pins = self.state(bdd, inputs)
        free = self.borrowed(claim.region)
        for path, stop, core, start in self.body_entry(claim, where, bdd, start_values, pins):
            if stop.kind != "hole":
                raise _fail("control", where, "the body first", stop.kind)
            self.kept(bdd, path, core, start, free, where)
            # the body may change any register but those the loop borrows
            later = {reg: (core.read(reg) if reg in free else inputs.fresh(REG_WIDTH[reg])) for reg in _WHOLE}
            later["evt"] = inputs.fresh(16)
            for jump, found in self.rounds(claim, stop.frames, later, pins, where, bdd).items():
                for each, (after, core2, start2, tl) in found:
                    each = bdd.and_(each, path)
                    values = {name: self.value_of(start2, name) for name in self.bindings(claim.cond)}
                    if jump == "break":
                        if after.kind != "after":
                            raise _fail("control", where, "a break out of the loop", after.kind)
                        self.kept(bdd, each, core2, start2, set(), where)
                        continue
                    truth = self.truth(claim.cond, values, 1, bdd, tl)
                    self.judge(bdd, each, truth, after, claim.body, claims.AFTER, where)
                    self.after(bdd, each, claim.cond, values, core2, start2, free, where)

    def repeat(self, claim: claims.Repeat) -> None:
        where = f"the repeat at {claim.loc}"
        if claim.body.owner is not claim.loop or claim.loop not in claim.region:
            raise _fail("loop", where, "the body in the loop of the region", "elsewhere")
        self.held(claim.body, where)
        rounds = claim.count.value if isinstance(claim.count, claims.Const) else None
        if claim.loop.rounds != rounds:
            raise _fail("rounds", where, rounds, claim.loop.rounds)
        body = ir.blocks(claim.body.owner)[claim.body.arm][claim.body.start:claim.body.stop]
        if claim.counter in _names(body):
            raise _fail("counter", where, "a body that does not use the counter", "a use of it")
        counter = self.place(claim.counter)
        width = REG_WIDTH[counter]
        bdd = _Bdd()
        inputs = _Inputs(bdd)
        start_values, pins = self.state(bdd, inputs)
        for path, stop, core, start in self.body_entry(claim, where, bdd, start_values, pins):
            count = rounds if rounds is not None else self.value_of(start, claim.count.name)
            count_s = count if isinstance(count, Sym) else Sym.const(bdd, count)
            none = count_s.same(0)
            if stop.kind == "after":
                if bdd.and_(path, bdd.not_(none)) != 0:
                    raise _fail("rounds", where, "no round only for a count of 0", "none")
                self.kept(bdd, path, core, start, {counter}, where)
                continue
            if stop.kind != "hole" or bdd.and_(path, none) != 0:
                raise _fail("rounds", where, "a first round for a count above 0", stop.kind)
            if not self.equal(bdd, path, core.read(counter), (count_s - 1) & ((1 << width) - 1), width):
                raise _fail("counter", where, "the count less one at the first round", "another value")
            self.kept(bdd, path, core, start, {counter}, where)
            later = {reg: inputs.fresh(REG_WIDTH[reg]) for reg in _WHOLE}
            later["evt"] = inputs.fresh(16)
            for jump, found in self.rounds(claim, stop.frames, later, pins, where, bdd).items():
                for each, (after, core2, start2, _tl) in found:
                    each = bdd.and_(each, path)
                    left = start2.read(counter)
                    last = left.same(0) if isinstance(left, Sym) else int(left == 0)
                    self.kept(bdd, each, core2, start2, {counter}, where)
                    if jump == "break":
                        if after.kind != "after":
                            raise _fail("control", where, "a break out of the loop", after.kind)
                        continue
                    if after.kind == "after" and bdd.and_(each, bdd.not_(last)) == 0:
                        continue
                    if (after.kind == "hole" and after.hole is claim.body and bdd.and_(each, last) == 0
                            and self.equal(bdd, each, core2.read(counter), (left - 1) & ((1 << width) - 1), width)):
                        continue
                    raise _fail("rounds", where, "another round while the counter is above 0, each one less",
                                after.kind)

    def check(self, claim: claims.Claim) -> None:
        if isinstance(claim, (claims.Assign, claims.Store)):
            self.assign(claim)
        elif isinstance(claim, claims.Branch):
            self.branch(claim)
        elif isinstance(claim, claims.While):
            self.loop(claim)
        else:
            self.repeat(claim)


def _jumps(stmts: Sequence[ir.Stmt]) -> Set[str]:
    """``break`` and ``continue`` among ``stmts`` that leave or restart the loop around them."""
    found: Set[str] = set()
    for stmt in stmts:
        if isinstance(stmt, ir.Break):
            found.add("break")
        elif isinstance(stmt, ir.Continue):
            found.add("continue")
        elif isinstance(stmt, ir.If):
            found |= _jumps(stmt.then) | _jumps(stmt.orelse)
    return found


def _overlap(one: Reg, other: Reg) -> bool:
    """Whether two registers share bits: a register and its halves do, the two halves do not."""
    whole = _HALF.get(one, (one,))[0], _HALF.get(other, (other,))[0]
    return whole[0] is whole[1] and (one is other or one is whole[0] or other is whole[1])


def _names(stmts: Sequence[ir.Stmt]) -> Set[str]:
    """Every binding the statements name."""
    found: Set[str] = set()

    def operand(value: object) -> None:
        if isinstance(value, (ir.Named, ir.Half)):
            found.add(value.name)

    for _path, stmt in ir.walk(tuple(stmts)):
        if isinstance(stmt, (ir.RegDecl, ir.Drop)):
            found.add(stmt.name)
        if isinstance(stmt, (ir.If, ir.Loop)) and isinstance(stmt.cond, ir.Compare):
            operand(stmt.cond.lhs)
            operand(stmt.cond.rhs)
        if isinstance(stmt, ir.Tick):
            for effect in stmt.effects:
                for field in ("dst", "src", "base"):
                    operand(getattr(effect, field, None))
    return found


def claims_text(value: claims.Value) -> str:
    if isinstance(value, claims.Const):
        return hex(value.value)
    if isinstance(value, claims.Var):
        return value.name
    if isinstance(value, claims.Word):
        return f"mem[{value.base + ' + ' if value.base else ''}{value.offset:#x}]"
    return f"({claims_text(value.left)} {value.op} {claims_text(value.right)})"


def check(unit: ir.Unit, made: Sequence[claims.Claim], places: Dict[str, Optional[Reg]],
          params: Params = Params()) -> None:
    """Judge every claim of the expanded ``unit`` with the registers in ``places``.

    :param places: the register of every variable, as the allocation chose it
    :raises TranslationError: a claim does not hold, a defect of ptmc
    """
    known = {name: place for name, place in places.items() if place is not None}
    checker = _Check(unit, known, params)
    for claim in made:
        checker.check(claim)
