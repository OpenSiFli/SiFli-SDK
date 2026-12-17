# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Diagnostics of ptmc: source positions, numbered errors and the exception that carries them.

Every error ptmc reports about a program is a :class:`Diagnostic`: a number
of :data:`CODES`, the position it is about, a message that names the fact of
the machine or of the language it rests on, further positions as notes, and a
hint when there is a fix to suggest.  A pass raises :class:`PtmcError` with
all the diagnostics it found.

:data:`CODES` is the one register of the numbers.  A number is ``E`` and four
digits, the first two naming the part of the compiler that reports it:

====== =====================================================================
E01xx  kernel IR that is not well formed (:mod:`ptmc.kernel.validate`)
E02xx  a step that is not one instruction (:mod:`ptmc.kernel.atom`)
E03xx  cost and procedure rules (:mod:`ptmc.kernel.rules`)
E04xx  layout (:mod:`ptmc.kernel.rules` for the size, :mod:`ptmc.backend.layout`)
E05xx  configuration and FIFO word layout (:mod:`ptmc.backend.config`, :mod:`ptmc.kernel.fifo`)
E06xx  type rules: time, ownership, write before read, what one tick may do
       (:mod:`ptmc.kernel.typecheck`)
E07xx  lexical and syntax errors of a source file (:mod:`ptmc.frontend.parser`)
E08xx  names, compile time values, functions, effects, later versions (:mod:`ptmc.frontend.expand`)
E09xx  instances and their bindings (:mod:`ptmc.frontend.expand`)
E10xx  names of the C side of the generated files (:mod:`ptmc.artifacts`)
====== =====================================================================

A number is never reused for another meaning: one that is no longer reported
moves to :data:`RETIRED`.  ``tests/ptmc`` holds a program that triggers each
number of :data:`CODES`.

:class:`InternalError` is not a diagnostic: it says that two parts of the
compiler disagree, which no program can cause.
"""

from __future__ import annotations

from dataclasses import dataclass
from dataclasses import field
from typing import Dict
from typing import Optional
from typing import Sequence
from typing import Tuple

#: Number -> what the diagnostic is about, in a few words.
CODES: Dict[str, str] = {
    "E0101": "malformed kernel IR",
    "E0102": "break or continue outside a loop",
    "E0103": "name that does not resolve",
    "E0104": "name declared twice",
    "E0105": "value outside its domain",
    "E0106": "pub let below the outermost level of a proc",
    "E0107": "instance that does not bind the parameters of its proc",
    "E0108": "second shift channel of one direction",
    "E0201": "effects that do not fit one instruction",
    "E0202": "hold longer than the delay field of the instruction",
    "E0203": "operand that does not fit the instruction",
    "E0204": "operation the machine model does not define",
    "E0301": "statement that can never execute",
    "E0302": "loop condition that no path reaches",
    "E0303": "proc without any instruction",
    "E0401": "proc larger than the TCM window of a core",
    "E0402": "jump target out of reach",
    "E0403": "time assertion whose statements cannot stay in the TCM of a proc in RAM",
    "E0501": "pin binding without a channel base",
    "E0502": "sample bits that never reach the FIFO word",
    "E0503": "samples of different widths through one shift channel",
    "E0504": "read of the FIFO of an output channel the proc emits through",
    "E0505": "emits that do not divide the words of an output channel",
    "E0601": "time assertion that does not hold",
    "E0602": "tick that may stall and has a single pin action",
    "E0603": "two effects of one tick that write the same channel",
    "E0604": "use of a register binding that may have ended",
    "E0605": "register binding in a register held by another",
    "E0606": "drop of a pub reg",
    "E0607": "register read before it is written",
    "E0608": "memory access at an address of the PTM itself",
    "E0701": "character that starts no token",
    "E0702": "malformed number literal",
    "E0703": "unexpected token",
    "E0704": "statements not separated by `;` or a new line",
    "E0801": "name that is not defined",
    "E0802": "name defined twice",
    "E0803": "name of another kind than its use needs",
    "E0804": "compile time arithmetic that overflows",
    "E0805": "compile time division by zero",
    "E0806": "compile time value of the wrong type or outside its domain",
    "E0807": "testable predicate used as waitable, or the other way round",
    "E0808": "function or constant defined in terms of itself",
    "E0809": "call whose arguments do not match the parameters",
    "E0810": "function without a value used as one",
    "E0811": "effect signature that does not hold",
    "E0812": "construct of a later version",
    "E0813": "variable without a type, or whose type or register is not valid",
    "E0814": "effect of a tick that is no single instruction",
    "E0815": "compile time loop with too many rounds",
    "E0816": "parameter type that is not valid",
    "E0817": "statement not allowed in a function",
    "E0819": "register update in a tick whose constant no SET gives exactly",
    "E0820": "variable for which no register is free",
    "E0821": "expression, condition or count the machine cannot compute",
    "E0822": "proc that does not fit a TCM window and cannot be placed in RAM",
    "E0823": "word of the language that it no longer has",
    "E0901": "instance of something that is not a proc",
    "E0902": "binding that does not match a parameter",
    "E0903": "channel or event outside the chip",
    "E0904": "binding as wide as the parameter is not",
    "E0905": "channel or event bound to two pins",
    "E0906": "parameter without a binding",
    "E0907": "core that does not exist",
    "E0908": "file without exactly one instance",
    "E1001": "name that is no C identifier",
    "E1002": "pub let in half a register",
    "E1003": "two names that are one constant of the C side",
}

#: Numbers no longer reported -> what they were about.  None of them is given another meaning.
RETIRED: Dict[str, str] = {
    "E0818": "`using` on a statement that takes no register",
}


@dataclass(frozen=True)
class CallSite:
    """Call of an inlined function: where the call is written and which function it calls."""

    file: str
    line: int
    col: int
    callee: str

    def __str__(self) -> str:
        return f"{self.file}:{self.line}:{self.col}"


@dataclass(frozen=True)
class Loc:
    """Position of a node in the source: file, line and column, both counted from 1.

    ``calls`` is empty for a node written in the proc itself.  A node that
    comes from the body of an inlined function names the position inside
    that function, and ``calls`` holds the calls it was reached through, the
    one written in the proc first.

    ``rounds`` tells the rounds of the ``comptime for`` loops around a node
    apart, which share its position: ``(len(calls), line, col, round)`` of
    each loop, the outermost first, ``len(calls)`` being the depth of the
    calls the loop is written at.  It takes no part in what is printed or
    compared; only :mod:`ptmc.kernel.place` reads it.
    """

    file: str
    line: int
    col: int
    calls: Tuple[CallSite, ...] = ()
    rounds: Tuple[Tuple[int, int, int, int], ...] = field(default=(), compare=False, repr=False)

    @property
    def origin(self) -> Tuple[str, int, int]:
        """``(file, line, col)`` in the proc the node belongs to: the outermost call, or the node itself."""
        if self.calls:
            return self.calls[0].file, self.calls[0].line, self.calls[0].col
        return self.file, self.line, self.col

    def __str__(self) -> str:
        return f"{self.file}:{self.line}:{self.col}"


@dataclass(frozen=True)
class Note:
    """Further information of a diagnostic, with the position it is about when it has one."""

    message: str
    loc: Optional[Loc] = None


@dataclass(frozen=True)
class Diagnostic:
    """One error: number, primary position, message, notes and a suggested fix."""

    code: str
    message: str
    loc: Loc
    notes: Tuple[Note, ...] = ()
    hint: Optional[str] = None

    def __post_init__(self) -> None:
        if self.code not in CODES:
            raise ValueError(f"{self.code!r} is not a registered diagnostic number")

    def __str__(self) -> str:
        lines = [f"error[{self.code}]: {self.message}", f"  --> {self.loc}"]
        for call in reversed(self.loc.calls):
            lines.append(f"  in `{call.callee}` called at {call}")
        for note in self.notes:
            lines.append(f"  note: {note.message}" + (f" ({note.loc})" if note.loc is not None else ""))
        if self.hint is not None:
            lines.append(f"  hint: {self.hint}")
        return "\n".join(lines)


class PtmcError(Exception):
    """The program has errors; ``diagnostics`` holds every one the pass found."""

    def __init__(self, diagnostics: Sequence[Diagnostic]) -> None:
        self.diagnostics: Tuple[Diagnostic, ...] = tuple(diagnostics)
        if not self.diagnostics:
            raise ValueError("a PtmcError carries at least one diagnostic")
        super().__init__("\n".join(str(diagnostic) for diagnostic in self.diagnostics))

    @property
    def codes(self) -> Tuple[str, ...]:
        """Numbers of the diagnostics, in the order they were found."""
        return tuple(diagnostic.code for diagnostic in self.diagnostics)


def error(code: str, message: str, loc: Loc, *, notes: Sequence[Note] = (), hint: Optional[str] = None) -> PtmcError:
    """A :class:`PtmcError` with one diagnostic."""
    return PtmcError([Diagnostic(code, message, loc, tuple(notes), hint)])


class InternalError(Exception):
    """Two parts of the compiler disagree about a program.  It is a defect of ptmc, not of the program."""


class TranslationError(InternalError):
    """Translation validation found a mismatch between the image and its source unit.

    ``check`` is ``structure``, ``record``, ``configuration``, ``dynamic``, ``selection`` or
    ``readback``; ``item`` is what was compared, a field of the configuration by its name; ``where``
    is the address, the field or the tick.
    """

    def __init__(self, check: str, item: str, where: str, expected: object, actual: object) -> None:
        super().__init__(f"{check} check, {item} at {where}: expected {expected}, found {actual}")
        self.check = check
        self.item = item
        self.where = where
        self.expected = expected
        self.actual = actual
