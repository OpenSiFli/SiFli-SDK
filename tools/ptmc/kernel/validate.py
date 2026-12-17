# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Whether a kernel IR is well formed.

:func:`check` is meant to run after every pass that builds or rewrites a
:class:`~ptmc.kernel.ir.Unit`.  It looks at structure only:

* every node is of a type its place allows, and carries a position;
* ``break`` and ``continue`` are inside a loop;
* every name resolves: a ``reg`` binding or an instant is declared once in
  the proc and is used inside the block that declares it, after the
  declaration; a parameter exists and is of the kind its use needs;
* ``pub reg`` is at the outermost level of the proc;
* a value lies in the domain the language gives it: a hold or an assertion
  is not negative, a level is 0 or 1, a width, a threshold, a channel, an
  event, a core, a trigger source or a pad exists;
* the instance binds every :class:`~ptmc.kernel.ir.In`,
  :class:`~ptmc.kernel.ir.Out` and :class:`~ptmc.kernel.ir.Event` parameter
  of the proc once, with as many channels as the parameter is wide.

What an instruction can hold (:mod:`ptmc.kernel.atom`) and the rules of a
proc (:mod:`ptmc.kernel.rules`) are not checked here; they take a unit that
passed this check.
"""

from __future__ import annotations

from typing import Any
from typing import Dict
from typing import List
from typing import Optional
from typing import Sequence
from typing import Tuple

from ..diag import Diagnostic
from ..diag import Loc
from ..diag import Note
from ..diag import PtmcError
from ..machine import env
from ..machine import isa
from ..machine import state
from ..machine.chips import sf32lb57x as chip
from ..machine.isa import Reg
from . import ir
from . import place

#: Position of a node that has none of its own and no node around it that has one.
NOWHERE = Loc("<kernel ir>", 0, 0)

_KIND = {ir.In: "an In parameter", ir.Out: "an Out parameter", ir.ShiftIn: "a ShiftIn channel",
         ir.ShiftOut: "a ShiftOut channel", ir.Event: "an Event parameter"}


def _is_int(value: Any) -> bool:
    return type(value) is int


def _is_name(value: Any) -> bool:
    return type(value) is str and value != ""


def _kinds(kinds: Sequence[type]) -> str:
    return " or ".join(_KIND[kind] for kind in kinds)


def _article(kind: str) -> str:
    """``kind``, a word of the kinds of names, after ``a`` or ``an``: ``an instant``, ``a register``."""
    return f"{'an' if kind[0] in 'aeiou' else 'a'} {kind}"


class _Validator:
    def __init__(self) -> None:
        self.found: List[Diagnostic] = []
        self.params: Dict[str, ir.Param] = {}
        #: Every ``reg`` binding and instant declared so far in the proc: name -> (kind, position).
        self.declared: Dict[str, Tuple[str, Loc]] = {}
        #: Register of every ``reg`` binding declared so far.
        self.places: Dict[str, Any] = {}

    def report(self, code: str, message: str, loc: Loc, notes: Sequence[Note] = (),
               hint: Optional[str] = None) -> None:
        self.found.append(Diagnostic(code, message, loc, tuple(notes), hint))

    def malformed(self, message: str, loc: Loc) -> None:
        self.report("E0101", message, loc)

    def loc_of(self, node: Any, fallback: Loc) -> Loc:
        """Position of ``node``, or ``fallback`` and a diagnostic when it has none."""
        loc = getattr(node, "loc", None)
        if (isinstance(loc, Loc) and type(loc.file) is str and _is_int(loc.line) and _is_int(loc.col)
                and type(loc.calls) is tuple):
            return loc
        self.malformed(f"{type(node).__name__} without a position", fallback)
        return fallback

    def domain(self, ok: bool, what: str, value: Any, expected: str, loc: Loc) -> bool:
        if not ok:
            self.report("E0105", f"{what} is {value!r}: expected {expected}", loc)
        return ok

    # ---- unit, proc, parameters ----------------------------------------------

    def unit(self, unit: Any) -> None:
        if not isinstance(unit, ir.Unit) or not isinstance(unit.proc, ir.Proc):
            self.malformed("expected a Unit that holds a Proc", NOWHERE)
            return
        self.proc(unit.proc)
        if isinstance(unit.instance, ir.Instance):
            self.instance(unit.proc, unit.instance)
        else:
            self.malformed("expected an Instance", self.loc_of(unit.proc, NOWHERE))

    def proc(self, proc: ir.Proc) -> None:
        loc = self.loc_of(proc, NOWHERE)
        if not _is_name(proc.name):
            self.malformed(f"the name of a proc is {proc.name!r}", loc)
        if not isinstance(proc.end, Loc):
            self.malformed("proc without the position of its closing brace", loc)
        psc = chip.CCR["PSC"]
        self.domain(_is_int(proc.psc) and 0 <= proc.psc < (1 << psc.width), "the prescaler", proc.psc,
                    f"0..{(1 << psc.width) - 1}, the width of CCR.PSC", loc)
        if type(proc.params) is not tuple:
            self.malformed("the parameters of a proc are a tuple", loc)
        else:
            for param in proc.params:
                self.param(param, loc)
        self.domain(proc.place in (None, "tcm", "ram"), "the place of a proc", proc.place, '"tcm", "ram" or None',
                    loc)
        self.domain(proc.entry in (None, Reg.X, Reg.Y), "the entry register of a proc", proc.entry,
                    "X, Y or None", loc)
        self.block(proc.body, {}, in_loop=False, top=True, fallback=loc)

    def entry(self, proc: ir.Proc) -> None:
        """The entry register against the place of a well formed proc."""
        try:
            where = place.placement(proc)
        except PtmcError:
            # the rules and the type checker report it with the program
            return
        if where.ram and proc.entry is None:
            self.report("E0822", f"`{proc.name}` runs from RAM ({where.why}) and names no register for its entry",
                        proc.loc, [Note("the entry to RAM jumps through X or Y, which the allocation of the "
                                        "variables chooses")])
        elif not where.ram and proc.entry is not None:
            self.report("E0105", f"`{proc.name}` runs from the TCM and names the entry register {proc.entry.name}",
                        proc.loc)

    def param(self, param: Any, fallback: Loc) -> None:
        if not isinstance(param, ir.PARAMS):
            self.malformed(f"{type(param).__name__} is not a parameter", fallback)
            return
        loc = self.loc_of(param, fallback)
        if not _is_name(param.name):
            self.malformed(f"the name of a parameter is {param.name!r}", loc)
            return
        if param.name in self.params:
            self.report("E0104", f"parameter `{param.name}` is declared twice", loc,
                        [Note("first declared here", self.loc_of(self.params[param.name], fallback))])
            return
        if isinstance(param, (ir.In, ir.Out)):
            self.domain(_is_int(param.width) and 1 <= param.width <= isa.MAX_SHIFT_BITS,
                        f"the width of `{param.name}`", param.width,
                        f"1..{isa.MAX_SHIFT_BITS}, what one IO instruction shifts", loc)
        elif isinstance(param, (ir.ShiftIn, ir.ShiftOut)):
            same = [other for other in self.params.values() if type(other) is type(param)]
            if same:
                path = "input" if isinstance(param, ir.ShiftIn) else "output"
                register = "Y" if isinstance(param, ir.ShiftIn) else "X"
                self.report("E0108", f"`{param.name}` is a second {type(param).__name__} channel: a core has one "
                            f"{path} shift path, through {register}", loc,
                            [Note(f"`{same[0].name}` already is that path", self.loc_of(same[0], fallback))])
            every = param.push_every if isinstance(param, ir.ShiftIn) else param.pop_every
            for name in ("right", "block"):
                if type(getattr(param, name)) is not bool:
                    self.malformed(f"`{name}` of `{param.name}` is {getattr(param, name)!r}, expected a bool", loc)
            self.domain(_is_int(every) and 1 <= every <= state.MAX_THRESHOLD,
                        f"the threshold of `{param.name}`", every,
                        f"1..{state.MAX_THRESHOLD} bits, what a shift register holds", loc)
            self.domain(_is_int(param.extra_shift) and 0 <= param.extra_shift < 32,
                        f"the extra shift of `{param.name}`", param.extra_shift, "0..31 bits", loc)
        self.params[param.name] = param

    def param_of(self, name: Any, kinds: Sequence[type], what: str, loc: Loc) -> Optional[ir.Param]:
        """The parameter ``name`` if it is one of ``kinds``; a diagnostic and None if not."""
        if not _is_name(name):
            self.malformed(f"{what} is {name!r}, expected the name of a parameter", loc)
            return None
        param = self.params.get(name)
        if param is None:
            self.report("E0103", f"`{name}`, {what}, is not a parameter of the proc", loc)
            return None
        if not isinstance(param, tuple(kinds)):
            self.report("E0103", f"`{name}`, {what}, is {_KIND[type(param)]}; expected {_kinds(kinds)}", loc,
                        [Note("declared here", self.loc_of(param, loc))])
            return None
        return param

    # ---- names ----------------------------------------------------------------

    def declare(self, name: Any, kind: str, loc: Loc, visible: Dict[str, str]) -> None:
        if not _is_name(name):
            self.malformed(f"the name of {_article(kind)} is {name!r}", loc)
            return
        if name in self.declared:
            self.report("E0104", f"`{name}` is declared twice in the proc", loc,
                        [Note(f"first declared here, as {_article(self.declared[name][0])}", self.declared[name][1])],
                        hint="a name stands for one binding in a proc; give this one another name")
            return
        self.declared[name] = (kind, loc)
        visible[name] = kind

    def resolve(self, name: Any, kind: str, loc: Loc, visible: Dict[str, str]) -> None:
        if not _is_name(name):
            self.malformed(f"{name!r} is not the name of {_article(kind)}", loc)
        elif visible.get(name) == kind:
            return
        elif name in visible:
            self.report("E0103", f"`{name}` is {_article(visible[name])}, expected {_article(kind)}", loc,
                        [Note("declared here", self.declared[name][1])])
        elif name in self.declared:
            self.report("E0103", f"`{name}` is not in scope here: the block that declares it has ended", loc,
                        [Note("declared here", self.declared[name][1])])
        else:
            self.report("E0103", f"no {kind} named `{name}` is declared before this point", loc)

    # ---- statements -----------------------------------------------------------

    def block(self, stmts: Any, visible: Dict[str, str], in_loop: bool, top: bool, fallback: Loc) -> None:
        if type(stmts) is not tuple:
            self.malformed(f"a block is a tuple of statements, not {type(stmts).__name__}", fallback)
            return
        visible = dict(visible)
        for stmt in stmts:
            if not isinstance(stmt, ir.STMTS):
                self.malformed(f"{type(stmt).__name__} is not a statement", fallback)
                continue
            self.stmt(stmt, visible, in_loop, top, self.loc_of(stmt, fallback))

    def hold(self, hold: Any, loc: Loc) -> None:
        self.domain(_is_int(hold) and hold >= 0, "the hold", hold, "a number of cycles", loc)

    def stmt(self, stmt: ir.Stmt, visible: Dict[str, str], in_loop: bool, top: bool, loc: Loc) -> None:
        if isinstance(stmt, ir.Tick):
            self.hold(stmt.hold, loc)
            if type(stmt.effects) is not tuple:
                self.malformed("the effects of a tick are a tuple", loc)
                return
            for effect in stmt.effects:
                if isinstance(effect, ir.EFFECTS):
                    self.effect(effect, visible, self.loc_of(effect, loc))
                else:
                    self.malformed(f"{type(effect).__name__} is not an effect", loc)
        elif isinstance(stmt, ir.Wait):
            self.hold(stmt.hold, loc)
            if isinstance(stmt.until, ir.Until):
                self.until(stmt.until, self.loc_of(stmt.until, loc))
            else:
                self.malformed(f"a wait takes a waitable predicate, not {type(stmt.until).__name__}", loc)
            if stmt.bind is not None:
                self.declare(stmt.bind, "instant", loc, visible)
        elif isinstance(stmt, ir.If):
            self.test(stmt.cond, visible, loc)
            self.block(stmt.then, visible, in_loop, False, loc)
            self.block(stmt.orelse, visible, in_loop, False, loc)
        elif isinstance(stmt, ir.Loop):
            self.block(stmt.body, visible, True, False, loc)
            if stmt.cond is not None:
                self.test(stmt.cond, visible, loc)
            if stmt.rounds is not None:
                self.domain(_is_int(stmt.rounds) and stmt.rounds >= 0, "the rounds of a loop", stmt.rounds,
                            "a number of rounds, or None", loc)
        elif isinstance(stmt, (ir.Break, ir.Continue)):
            if not in_loop:
                word = "break" if isinstance(stmt, ir.Break) else "continue"
                self.report("E0102", f"`{word}` outside a loop", loc)
        elif isinstance(stmt, ir.LetNow):
            self.declare(stmt.name, "instant", loc, visible)
        elif isinstance(stmt, ir.Drop):
            self.resolve(stmt.name, "register", loc, visible)
        elif isinstance(stmt, ir.StaticAssert):
            self.resolve(stmt.since, "instant", loc, visible)
            if not isinstance(stmt.relation, ir.Relation):
                self.malformed(f"{stmt.relation!r} is not the relation of a time assertion", loc)
            self.domain(_is_int(stmt.cycles) and stmt.cycles >= 0, "the bound of the assertion", stmt.cycles,
                        "a number of cycles", loc)
        elif isinstance(stmt, ir.RegDecl):
            if stmt.place not in ir.PLACES:
                self.malformed(f"a `reg` binding sits in X, XH, XL, Y, YH, YL, A or B, not in {stmt.place!r}", loc)
            if type(stmt.pub) is not bool:
                self.malformed(f"`pub` of `reg {stmt.name}` is {stmt.pub!r}, expected a bool", loc)
            elif stmt.pub and not top:
                self.report("E0106", f"`pub let {stmt.name}` is declared inside a block", loc,
                            hint="the CPU can read an exported register at any time, so it lives as long as "
                                 "the proc: declare it at the outermost level")
            self.declare(stmt.name, "register", loc, visible)
            self.places.setdefault(stmt.name, stmt.place)

    # ---- effects --------------------------------------------------------------

    def named(self, operand: Any, what: str, visible: Dict[str, str], loc: Loc) -> None:
        if isinstance(operand, ir.Named):
            self.resolve(operand.name, "register", loc, visible)
        else:
            self.malformed(f"{what} is {operand!r}, expected a `reg` binding", loc)

    def half(self, operand: ir.Half, what: str, visible: Dict[str, str], loc: Loc) -> None:
        if not (_is_name(operand.name) and type(operand.high) is bool):
            self.malformed(f"{what} is {operand!r}, expected a half of a `reg` binding", loc)
            return
        self.resolve(operand.name, "register", loc, visible)
        place = self.places.get(operand.name)
        if visible.get(operand.name) == "register" and place not in (Reg.X, Reg.Y):
            self.malformed(f"{what} is a half of `{operand.name}`, which sits in the 16 bit "
                           f"{getattr(place, 'name', place)}: only X and Y have halves", loc)

    def reg_operand(self, operand: Any, what: str, visible: Dict[str, str], loc: Loc) -> None:
        if isinstance(operand, ir.Half):
            self.half(operand, what, visible, loc)
        else:
            self.named(operand, what, visible, loc)

    def effect(self, effect: ir.Effect, visible: Dict[str, str], loc: Loc) -> None:
        if isinstance(effect, ir.RegUpdate):
            if isinstance(effect.dst, ir.Fifo):
                self.param_of(effect.dst.channel, (ir.ShiftIn,), "the channel whose FIFO is written", loc)
            else:
                self.reg_operand(effect.dst, "the destination of a register update", visible, loc)
            if isinstance(effect.src, ir.Fifo):
                self.param_of(effect.src.channel, (ir.ShiftOut,), "the channel whose FIFO is read", loc)
            elif not isinstance(effect.src, ir.Const):
                self.reg_operand(effect.src, "the source of a register update", visible, loc)
            if not isinstance(effect.op, isa.Op):
                self.malformed(f"{effect.op!r} is not an operation", loc)
            if not _is_int(effect.imm):
                self.malformed(f"the immediate of a register update is {effect.imm!r}", loc)
        elif isinstance(effect, ir.Clear):
            self.param_of(effect.channel, (ir.ShiftIn,), "the channel cleared", loc)
        elif isinstance(effect, ir.SetEvents):
            events = effect.events
            if type(events) is not tuple or not events or any(events.count(event) > 1 for event in events):
                self.malformed(f"the events set are {events!r}, expected one or more different events", loc)
                return
            for event in events:
                self.param_of(event, (ir.Event,), "the event set", loc)
        elif isinstance(effect, ir.Sample):
            self.param_of(effect.channel, (ir.ShiftIn,), "the channel sampled into", loc)
            self.param_of(effect.group, (ir.In,), "the pins sampled", loc)
        elif isinstance(effect, ir.Emit):
            self.param_of(effect.channel, (ir.ShiftOut,), "the channel shifted out", loc)
            self.param_of(effect.group, (ir.Out,), "the pins driven", loc)
        elif isinstance(effect, ir.PinAct):
            self.pin(effect.pin, (ir.Out,), "the pin driven", loc)
            if not isinstance(effect.act, isa.OutAct):
                self.malformed(f"{effect.act!r} is not a pin action", loc)
        else:
            self.named(effect.dst if isinstance(effect, ir.Load) else effect.src,
                       "the register of a memory access", visible, loc)
            if effect.base is not None:
                self.named(effect.base, "the base of a memory access", visible, loc)
            if not _is_int(effect.offset):
                self.malformed(f"the address of a memory access is {effect.offset!r}", loc)

    def pin(self, pin: Any, kinds: Sequence[type], what: str, loc: Loc) -> None:
        if not isinstance(pin, ir.PinRef):
            self.malformed(f"{what} is {pin!r}, expected a pin", loc)
            return
        param = self.param_of(pin.param, kinds, what, loc)
        # a width outside its domain is reported where the parameter is declared
        if param is not None and _is_int(param.width):
            self.domain(_is_int(pin.index) and 0 <= pin.index < param.width, f"the pin of `{pin.param}`", pin.index,
                        f"0..{param.width - 1}, `{pin.param}` being {param.width} wide", loc)

    # ---- predicates -----------------------------------------------------------

    def level(self, level: Any, loc: Loc) -> None:
        self.domain(level in (0, 1) and _is_int(level), "the level", level, "0 or 1", loc)

    def test(self, cond: Any, visible: Dict[str, str], fallback: Loc) -> None:
        if not isinstance(cond, ir.TESTS):
            self.malformed(f"an `if` or a `while` takes a testable predicate, not {type(cond).__name__}", fallback)
            return
        loc = self.loc_of(cond, fallback)
        if isinstance(cond, ir.Compare):
            self.named(cond.lhs, "the left operand of a comparison", visible, loc)
            if not isinstance(cond.rhs, ir.Const):
                self.named(cond.rhs, "the right operand of a comparison", visible, loc)
            if cond.cond not in ir.COMPARISONS:
                self.malformed(f"{cond.cond!r} is not a comparison of two registers", loc)
            return
        self.level(cond.level, loc)
        if isinstance(cond.signal, ir.PinRef):
            self.pin(cond.signal, (ir.In,), "the pin tested", loc)
        elif isinstance(cond.signal, ir.EventRef):
            self.param_of(cond.signal.param, (ir.Event,), "the event tested", loc)
        else:
            self.malformed(f"a JMP tests a pin or an event, not {cond.signal!r}", loc)

    def until(self, until: ir.Until, loc: Loc) -> None:
        self.level(until.level, loc)
        signal = until.signal
        if isinstance(signal, ir.PinRef):
            self.pin(signal, (ir.In,), "the pin waited for", loc)
        elif isinstance(signal, ir.EventRef):
            self.param_of(signal.param, (ir.Event,), "the event waited for", loc)
        elif isinstance(signal, ir.Trigger):
            # source 0 always reads 0: waiting for it to be 0 is the instruction of an empty tick
            self.domain(_is_int(signal.source) and 1 <= signal.source < env.TRIGGERS, "the trigger source",
                        signal.source, f"1..{env.TRIGGERS - 1}", loc)
        elif isinstance(signal, ir.Pad):
            self.domain(_is_int(signal.pad) and 0 <= signal.pad < env.PADS, "the pad", signal.pad,
                        f"0..{env.PADS - 1}", loc)
        elif isinstance(signal, ir.FifoFlag):
            self.param_of(signal.channel, (ir.ShiftIn, ir.ShiftOut), "the channel whose FIFO is waited for", loc)
            if not isinstance(signal.flag, ir.Flag):
                self.malformed(f"{signal.flag!r} is not a FIFO flag", loc)
        else:
            self.malformed(f"a WAIT waits for a pin, an event, a trigger source, a pad or a FIFO flag, "
                           f"not {signal!r}", loc)

    # ---- instance -------------------------------------------------------------

    def instance(self, proc: ir.Proc, instance: ir.Instance) -> None:
        loc = self.loc_of(instance, self.loc_of(proc, NOWHERE))
        if not _is_name(instance.name):
            self.malformed(f"the name of an instance is {instance.name!r}", loc)
        if instance.proc != proc.name:
            self.report("E0107", f"`{instance.name}` is an instance of `{instance.proc}`, the unit holds the proc "
                        f"`{proc.name}`", loc)
        if instance.core is not None:
            self.domain(_is_int(instance.core) and 0 <= instance.core < chip.CORE_COUNT, "the core", instance.core,
                        f"0..{chip.CORE_COUNT - 1}, the cores of the {chip.NAME}", loc)
        bound = set()
        for kinds, pairs, what in (((ir.In, ir.Out), instance.pins, "pins"), ((ir.Event,), instance.events, "events")):
            if type(pairs) is not tuple or not all(type(pair) is tuple and len(pair) == 2 for pair in pairs):
                self.malformed(f"the {what} of an instance are (parameter, value) pairs", loc)
                continue
            for name, value in pairs:
                param = self.params.get(name) if _is_name(name) else None
                if not isinstance(param, kinds):
                    self.report("E0107", f"`{instance.name}` binds {what} to `{name}`, which is not "
                                f"{_kinds(kinds)} of `{proc.name}`", loc)
                    continue
                if name in bound:
                    self.report("E0107", f"`{instance.name}` binds `{name}` twice", loc)
                elif isinstance(param, ir.Event):
                    self.domain(_is_int(value) and 0 <= value < isa.EVENTS, f"the event bound to `{name}`", value,
                                f"0..{isa.EVENTS - 1}", loc)
                else:
                    self.channels(instance, param, value, loc)
                bound.add(name)
        for param in self.params.values():
            if isinstance(param, (ir.In, ir.Out, ir.Event)) and param.name not in bound:
                self.report("E0107", f"`{instance.name}` does not bind the parameter `{param.name}`", loc,
                            [Note("declared here", self.loc_of(param, loc))])

    def channels(self, instance: ir.Instance, param: ir.Param, channels: Any, loc: Loc) -> None:
        if type(channels) is not tuple:
            self.malformed(f"the channels bound to `{param.name}` are {channels!r}, expected a tuple", loc)
            return
        if not self.domain(all(_is_int(channel) and 0 <= channel < isa.CHANNELS for channel in channels),
                           f"the binding of `{param.name}`", channels, f"channels 0..{isa.CHANNELS - 1}", loc):
            return
        if len(channels) != param.width:
            self.report("E0107", f"`{instance.name}` binds {len(channels)} channels to `{param.name}`, which is "
                        f"{param.width} wide", loc, [Note("declared here", self.loc_of(param, loc))])
        elif len(set(channels)) != len(channels):
            self.report("E0107", f"`{instance.name}` binds a channel to two pins of `{param.name}`", loc)


def diagnostics(unit: ir.Unit, entry: bool = True) -> List[Diagnostic]:
    """Everything that is not well formed about ``unit``; empty when it is well formed.

    :param entry: also check the entry register against the place of the proc
        (:mod:`ptmc.kernel.place`); the unit before the allocation has none yet
    """
    validator = _Validator()
    validator.unit(unit)
    if entry and not validator.found:
        validator.entry(unit.proc)
    return validator.found


def check(unit: ir.Unit, entry: bool = True) -> None:
    """Raise :class:`~ptmc.diag.PtmcError` unless ``unit`` is well formed."""
    found = diagnostics(unit, entry)
    if found:
        raise PtmcError(found)
