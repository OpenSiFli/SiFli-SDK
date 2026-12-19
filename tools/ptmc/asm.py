# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""PTM assembler: ``.pasm`` source text to instruction words.

One line holds at most one instruction, written as :mod:`ptmc.machine.disasm`
prints it, so every line the disassembler prints assembles back to the same
word.  On top of that the assembler knows labels (``name:``), constants
(``NAME = expression``), comments (``;`` or ``//`` to the end of the line) and
raw words (``.word expression``).  Wherever a number is written, an expression
over numbers, constants and labels may stand instead.

Every line produces one word or none, decided by its first token, so the
address of every label is known before any expression is evaluated: labels and
constants may be used before the line that defines them.

The grammar is the general form behind the short forms of the disassembler:
``JMP loop`` is ``JMP loop if ZERO == ZERO``, ``WAIT`` is
``WAIT TRIG0 == 0 hold 0``, and both spellings are accepted.  Operand values
are checked by :func:`ptmc.machine.isa.encode`; its message is the text of the
diagnostic.  Errors are collected over the whole file and raised together as
one :class:`AsmError`, at most one per line.
"""

from __future__ import annotations

import re
from dataclasses import dataclass
from typing import Any
from typing import Callable
from typing import Dict
from typing import List
from typing import NoReturn
from typing import Optional
from typing import Set
from typing import Tuple

from .machine import disasm
from .machine import isa
from .machine.isa import Cond
from .machine.isa import Op
from .machine.isa import Reg

MNEMONICS = ("SET", "JMP", "WAIT", "IO", "LDR", "STR", "LDM", "STM")
WORD_DIRECTIVE = ".word"

#: Shift counts an expression may use; enough for any 32 bit value and a bound on the size of the numbers.
MAX_SHIFT_COUNT = 63

_KEYWORDS = ("if", "hold", "shift", "in", "out", "TCM")
_SET_OPS = {
    "^": Op.XOR,
    "&": Op.AND,
    "|": Op.OR,
    "<<": Op.LSL,
    ">>": Op.LSR,
    "NOP": Op.NOP,
    "ACCUM": Op.ACCUM,
    "REV32": Op.REV32,
    "REV16": Op.REV16,
    "REV8": Op.REV8,
}
_COMPARE = {"==": Cond.EQ, "!=": Cond.NEQ, ">": Cond.GT, "<": Cond.LT}
_DECREMENT = {Cond.EQ: Cond.EQDEC, Cond.NEQ: Cond.NEQDEC}
_WAIT_SOURCES = "TRIG0..TRIG127, PA00..PA79, OEMPTY, OFULL, IEMPTY, IFULL, IN0..IN15 or EVT0..EVT15"
_TARGETS = "a label, a signed offset (+3, -3), TCM3, TCM(expression), X or Y"

#: Operand names with a number in them; the whole family is reserved, the range is checked when encoding.
_NUMBERED = re.compile(r"(TRIG|PA|IN|EVT|TCM)([0-9]+)|OUT([0-9]+)_([HLR])")

_TOKEN = re.compile(r"""
    (?P<space>\s+)
  | (?P<comment>;|//)
  | (?P<number>[0-9][0-9A-Za-z_]*)
  | (?P<name>[A-Za-z_][A-Za-z0-9_]*)
  | (?P<directive>\.[A-Za-z_][A-Za-z0-9_]*)
  | (?P<op>==|!=|<<|>>|[-+*/%&|^~()\[\],=<>:])
""", re.VERBOSE)
_DECIMAL = re.compile(r"0|[1-9][0-9]*")
_HEX = re.compile(r"0[xX][0-9A-Fa-f]+")
_BINARY = re.compile(r"0[bB][01]+")


# ---- results ------------------------------------------------------------------


@dataclass(frozen=True)
class Diagnostic:
    """An error at columns ``start .. end - 1`` (0 based) of ``line`` (1 based); line 0 is the whole file."""

    line: int
    start: int
    end: int
    message: str


class AsmError(Exception):
    """The source has errors; ``diagnostics`` lists all of them in source order."""

    def __init__(self, diagnostics: List[Diagnostic]) -> None:
        super().__init__("; ".join(d.message for d in diagnostics))
        self.diagnostics = diagnostics


@dataclass(frozen=True)
class Word:
    """One word of the program: its address, value, listing text, source line and the labels naming it."""

    addr: int
    value: int
    text: str
    line: int
    labels: Tuple[str, ...]


@dataclass(frozen=True)
class Label:
    """A label: its name, the address of the word after it and the line that defines it."""

    name: str
    addr: int
    line: int


@dataclass(frozen=True)
class Program:
    """The words of a program, in address order, and its labels, in source order."""

    words: Tuple[Word, ...]
    labels: Tuple[Label, ...]


# ---- tokens -------------------------------------------------------------------


@dataclass(frozen=True)
class _Token:
    kind: str  # "number", "name", "directive" or "op"
    text: str
    start: int
    end: int
    value: int = 0


class _Fail(Exception):
    """Ends the line being assembled; ``diagnostic`` is None when an earlier error already covers it."""

    def __init__(self, diagnostic: Optional[Diagnostic]) -> None:
        super().__init__(diagnostic.message if diagnostic else "")
        self.diagnostic = diagnostic


def _number(text: str) -> Optional[int]:
    try:
        if _DECIMAL.fullmatch(text):
            return int(text)
        if _HEX.fullmatch(text):
            return int(text[2:], 16)
        if _BINARY.fullmatch(text):
            return int(text[2:], 2)
    except ValueError:
        return None
    return None


def _tokenize(text: str, line: int) -> Tuple[List[_Token], Optional[Diagnostic]]:
    """The tokens of one line up to its comment, and the error that stopped the scan early, if any."""
    tokens: List[_Token] = []
    pos = 0
    while pos < len(text):
        match = _TOKEN.match(text, pos)
        if match is None:
            return tokens, Diagnostic(line, pos, pos + 1, f"unexpected character `{text[pos]}`")
        kind = match.lastgroup
        if kind == "comment":
            break
        if kind == "number":
            value = _number(match.group())
            if value is None:
                if re.fullmatch(r"0[0-9]+", match.group()):
                    reason = "a decimal number has no leading 0 (C reads it as octal)"
                elif _DECIMAL.fullmatch(match.group()):
                    reason = "decimal number has too many digits"
                else:
                    reason = "expected a decimal, 0x hexadecimal or 0b binary number"
                shown = match.group() if len(match.group()) <= 32 else match.group()[:32] + "..."
                return tokens, Diagnostic(line, pos, match.end(), f"`{shown}` is not a number: {reason}")
            tokens.append(_Token(kind, match.group(), pos, match.end(), value))
        elif kind != "space":
            tokens.append(_Token(kind, match.group(), pos, match.end()))
        pos = match.end()
    return tokens, None


def _reserved(name: str) -> Optional[str]:
    """What the name means in the language, or None if a label or a constant may take it."""
    if name in MNEMONICS:
        return "a mnemonic"
    if name in Reg.__members__:
        return "a register"
    if name in _SET_OPS:
        return "an operation of SET"
    if name in _KEYWORDS:
        return "a keyword"
    if name in isa.WaitSrc.__members__ or _NUMBERED.fullmatch(name):
        return "an operand name"
    return None


# ---- expressions --------------------------------------------------------------
# A node is a tuple whose last two items are the columns it spans:
# ("num", value, s, e), ("name", text, s, e), ("neg" | "pos" | "inv", node, s, e)
# or (op, left, right, s, e) for a binary operator.

_BINARY_LEVELS = (("|",), ("^",), ("&",), ("<<", ">>"), ("+", "-"), ("*", "/", "%"))
_UNARY = {"-": "neg", "+": "pos", "~": "inv"}

Node = Tuple[Any, ...]


def _span(node: Node) -> Tuple[int, int]:
    return node[-2], node[-1]


def _c_div(left: int, right: int) -> int:
    quotient = abs(left) // abs(right)
    return quotient if (left < 0) == (right < 0) else -quotient


def _shift_count(count: int) -> int:
    if not 0 <= count <= MAX_SHIFT_COUNT:
        raise ValueError(f"shift count {count} is outside 0..{MAX_SHIFT_COUNT}")
    return count


def _divide(left: int, right: int, op: str) -> int:
    if right == 0:
        raise ValueError("division by zero")
    quotient = _c_div(left, right)
    return quotient if op == "/" else left - quotient * right


_APPLY: Dict[str, Callable[[int, int], int]] = {
    "|": lambda a, b: a | b,
    "^": lambda a, b: a ^ b,
    "&": lambda a, b: a & b,
    "<<": lambda a, b: a << _shift_count(b),
    ">>": lambda a, b: a >> _shift_count(b),
    "+": lambda a, b: a + b,
    "-": lambda a, b: a - b,
    "*": lambda a, b: a * b,
    "/": lambda a, b: _divide(a, b, "/"),
    "%": lambda a, b: _divide(a, b, "%"),
}


# ---- one line -----------------------------------------------------------------


class _Line:
    """The tokens of one line and a cursor over them; every error names this line."""

    def __init__(self, number: int, text: str, tokens: List[_Token]) -> None:
        self.number = number
        self.text = text
        self.tokens = tokens
        self.pos = 0

    def fail(self, start: int, end: int, message: str) -> NoReturn:
        raise _Fail(Diagnostic(self.number, start, max(end, start + 1), message))

    def fail_at(self, token: Optional[_Token], message: str) -> NoReturn:
        """Fail at ``token``, or right after the last token of the line when it is None."""
        if token is None:
            end = self.tokens[-1].end if self.tokens else 0
            self.fail(end, end + 1, message)
        self.fail(token.start, token.end, message)

    def peek(self, ahead: int = 0) -> Optional[_Token]:
        index = self.pos + ahead
        return self.tokens[index] if index < len(self.tokens) else None

    def is_next(self, *texts: str) -> bool:
        token = self.peek()
        return token is not None and token.kind in ("op", "name") and token.text in texts

    def take(self) -> _Token:
        token = self.tokens[self.pos]
        self.pos += 1
        return token

    def expect(self, text: str, after: str) -> _Token:
        if not self.is_next(text):
            self.fail_at(self.peek(), f"expected `{text}` after {after}")
        return self.take()

    def expect_end(self, what: str) -> None:
        token = self.peek()
        if token is not None:
            self.fail_at(token, f"unexpected `{token.text}` after {what}")


class _Assembler:
    """Assembles one source text; see :func:`assemble`."""

    def __init__(self, text: str) -> None:
        self.lines = text.split("\n")
        self.diagnostics: List[Diagnostic] = []
        #: name -> (kind "label" | "constant", line, label address or expression)
        self.names: Dict[str, Tuple[str, int, Any]] = {}
        self.values: Dict[str, Optional[int]] = {}
        self.evaluating: Set[str] = set()
        self.labels: List[Label] = []
        #: (address, line) of every word whose line could be read
        self.statements: List[Tuple[int, _Line]] = []
        self._expr_depth = 0

    # -- diagnostics

    def report(self, failure: _Fail) -> None:
        if failure.diagnostic is not None:
            self.diagnostics.append(failure.diagnostic)

    # -- names

    def define(self, line: _Line, token: _Token, kind: str, payload: Any) -> None:
        meaning = _reserved(token.text)
        if meaning is not None:
            line.fail_at(token, f"`{token.text}` is {meaning} and cannot name a {kind}")
        if token.text in self.names:
            other = self.names[token.text]
            line.fail_at(token, f"`{token.text}` is already defined at line {other[1]}")
        self.names[token.text] = (kind, line.number, payload)

    def constant(self, name: str) -> int:
        """The value of a constant, evaluated on first use; a failure is reported once, at the definition."""
        if name in self.values:
            value = self.values[name]
            if value is None:
                raise _Fail(None)
            return value
        _kind, number, (line, node) = self.names[name]
        if name in self.evaluating:
            self.values[name] = None
            raise _Fail(Diagnostic(number, *self._name_span(line), f"`{name}` is defined in terms of itself"))
        self.evaluating.add(name)
        try:
            value = self.evaluate(line, node)
        except _Fail as failure:
            self.values[name] = None
            self.report(failure)
            raise _Fail(None) from None
        finally:
            self.evaluating.discard(name)
        self.values[name] = value
        return value

    @staticmethod
    def _name_span(line: _Line) -> Tuple[int, int]:
        token = line.tokens[0]
        return token.start, token.end

    # -- expressions

    def expression(self, line: _Line, what: str) -> Node:
        if line.peek() is None:
            line.fail_at(None, f"expected an expression after {what}")
        return self._binary(line, 0)

    def _binary(self, line: _Line, level: int) -> Node:
        if level == len(_BINARY_LEVELS):
            return self._unary(line)
        node = self._binary(line, level + 1)
        while line.peek() is not None and line.peek().kind == "op" and line.peek().text in _BINARY_LEVELS[level]:
            op = line.take().text
            right = self._binary(line, level + 1)
            node = (op, node, right, node[-2], right[-1])
        return node

    def _unary(self, line: _Line) -> Node:
        token = line.peek()
        if token is None:
            line.fail_at(None, "expected a number or a name")
        if token.kind == "op" and token.text in _UNARY:
            line.take()
            self._expr_depth += 1
            if self._expr_depth > 64:
                self._expr_depth -= 1
                line.fail_at(token, "expression nesting exceeds the limit of 64")
            try:
                operand = self._unary(line)
            finally:
                self._expr_depth -= 1
            return (_UNARY[token.text], operand, token.start, operand[-1])
        if token.kind == "op" and token.text == "(":
            line.take()
            self._expr_depth += 1
            if self._expr_depth > 64:
                self._expr_depth -= 1
                line.fail_at(token, "expression nesting exceeds the limit of 64")
            try:
                inner = self._binary(line, 0)
            finally:
                self._expr_depth -= 1
            close = line.expect(")", "the expression in parentheses")
            return inner[:-2] + (token.start, close.end)
        if token.kind == "number":
            line.take()
            return ("num", token.value, token.start, token.end)
        if token.kind == "name":
            meaning = _reserved(token.text)
            if meaning is not None:
                line.fail_at(token, f"`{token.text}` is {meaning}, not a number")
            line.take()
            return ("name", token.text, token.start, token.end)
        line.fail_at(token, f"expected a number or a name, not `{token.text}`")

    def evaluate(self, line: _Line, node: Node) -> int:
        kind = node[0]
        if kind == "num":
            return node[1]
        if kind == "name":
            entry = self.names.get(node[1])
            if entry is None:
                line.fail(node[2], node[3], f"`{node[1]}` is not defined")
            return entry[2] if entry[0] == "label" else self.constant(node[1])
        if kind in ("neg", "pos", "inv"):
            value = self.evaluate(line, node[1])
            return {"neg": -value, "pos": value, "inv": ~value}[kind]
        left = self.evaluate(line, node[1])
        right = self.evaluate(line, node[2])
        try:
            return _APPLY[kind](left, right)
        except ValueError as error:
            line.fail(*_span(node), str(error))

    def value(self, line: _Line, what: str) -> Tuple[int, Tuple[int, int]]:
        """Parse and evaluate an expression; its value and span."""
        node = self.expression(line, what)
        return self.evaluate(line, node), _span(node)

    # -- pass 1: lines, labels, constants

    def scan(self) -> None:
        address = 0
        pending: List[Tuple[_Token, _Line]] = []
        for number, text in enumerate(self.lines, start=1):
            tokens, error = _tokenize(text, number)
            line = _Line(number, text, tokens)
            if error is not None:
                self.diagnostics.append(error)
            if len(tokens) >= 2 and tokens[0].kind == "name" and tokens[1].text == ":":
                line.pos = 2
                try:
                    self.define(line, tokens[0], "label", None)
                    pending.append((tokens[0], line))
                except _Fail as failure:
                    self.report(failure)
            head = line.peek()
            if head is None:
                continue
            if head.kind == "name" and line.peek(1) is not None and line.peek(1).text == "=":
                self.definition(line, head, error is not None)
            elif not (head.kind == "directive" and head.text == WORD_DIRECTIVE
                      or head.kind == "name" and head.text in MNEMONICS):
                colon = line.peek(1) is not None and line.peek(1).text == ":"
                self.diagnostics.append(Diagnostic(number, head.start, head.end, self._not_a_statement(head, colon)))
            else:
                for token, label_line in pending:
                    self.names[token.text] = ("label", label_line.number, address)
                    self.labels.append(Label(token.text, address, label_line.number))
                pending = []
                if error is None:
                    self.statements.append((address, line))
                address += 1
                continue
            if pending and pending[-1][1] is line:
                # the line already has an error; the label keeps an address so that its uses raise no more
                token, _line = pending.pop()
                self.names[token.text] = ("label", number, address)
        for token, label_line in pending:
            self.diagnostics.append(Diagnostic(label_line.number, token.start, token.end,
                                               f"label `{token.text}` is not followed by a word"))
            self.names[token.text] = ("label", label_line.number, address)
        self._check_label_macros()

    def definition(self, line: _Line, head: _Token, broken: bool) -> None:
        """``NAME = expression``; a definition that cannot be read leaves the name defined without a value."""
        try:
            self.define(line, head, "constant", (line, None))
        except _Fail as failure:
            self.report(failure)
            return
        try:
            if line.pos:
                line.fail_at(head, "a constant definition cannot follow a label on the same line")
            if broken:
                raise _Fail(None)
            line.pos += 2
            node = self.expression(line, "`=`")
            line.expect_end("the expression")
        except _Fail as failure:
            self.report(failure)
            self.values[head.text] = None
            return
        self.names[head.text] = ("constant", line.number, (line, node))

    @staticmethod
    def _not_a_statement(head: _Token, colon: bool) -> str:
        text = head.text
        if colon and head.kind == "name":
            return f"`{text}:` is a second label: a line holds at most one, put it on a line of its own"
        if text.upper() in MNEMONICS and head.kind == "name":
            return f"`{text}` is not an instruction: mnemonics are upper case, `{text.upper()}`"
        if head.kind == "directive":
            return f"`{text}` is not a directive: the only one is `{WORD_DIRECTIVE}`"
        return (f"`{text}` is not an instruction: a line holds a label `name:`, a constant `NAME = value`, "
                f"`{WORD_DIRECTIVE}` or one of {', '.join(MNEMONICS)}")

    def _check_label_macros(self) -> None:
        """Every label becomes the C macro ``<PREFIX>_<NAME in upper case>``, next to ``<PREFIX>_WORDS``."""
        seen: Dict[str, Label] = {}
        for label in self.labels:
            key = label.name.upper()
            line = self.lines[label.line - 1]
            start = len(line) - len(line.lstrip())
            end = start + len(label.name)
            if key == "WORDS":
                self.diagnostics.append(Diagnostic(label.line, start, end, f"label `{label.name}` would name the "
                                                   "same C macro as the word count, `..._WORDS`"))
            elif key in seen:
                other = seen[key]
                self.diagnostics.append(Diagnostic(label.line, start, end, f"label `{label.name}` differs from "
                                                   f"`{other.name}` (line {other.line}) only in case: both would "
                                                   "name the same C macro"))
            else:
                seen[key] = label

    # -- pass 2: words

    def assemble(self) -> Program:
        self.scan()
        for name, entry in list(self.names.items()):
            if entry[0] == "constant":
                try:
                    self.constant(name)
                except _Fail:
                    pass
        labels_at: Dict[int, List[str]] = {}
        for label in self.labels:
            labels_at.setdefault(label.addr, []).append(label.name)
        words = []
        for address, line in self.statements:
            try:
                value, text = self.statement(address, line)
            except _Fail as failure:
                self.report(failure)
                continue
            words.append(Word(address, value, text, line.number, tuple(labels_at.get(address, ()))))
        if not self.statements and not self.diagnostics:
            self.diagnostics.append(Diagnostic(0, 0, 0, "the program has no instruction words"))
        if self.diagnostics:
            self.diagnostics.sort(key=lambda d: (d.line == 0, d.line, d.start))
            # the first error of a line can cause the others; a file level error has line 0
            first = [d for n, d in enumerate(self.diagnostics)
                     if d.line == 0 or n == 0 or self.diagnostics[n - 1].line != d.line]
            raise AsmError(first)
        return Program(tuple(words), tuple(self.labels))

    def statement(self, address: int, line: _Line) -> Tuple[int, str]:
        head = line.take()
        if head.kind == "directive":
            value, span = self.value(line, WORD_DIRECTIVE)
            line.expect_end("the word")
            if not 0 <= value <= isa.WORD_MASK:
                line.fail(*span, f"{WORD_DIRECTIVE} = {value}: expected an integer in 0..0x{isa.WORD_MASK:X}")
            return value, f"{WORD_DIRECTIVE} 0x{value:08X}"
        operands = _Operands(head.text)
        ins = getattr(self, "_" + head.text.lower())(line, address, operands)
        line.expect_end("the instruction")
        try:
            word = isa.encode(ins)
        except isa.EncodeError as error:
            operands.fail(line, error)
        return word, disasm.format_instruction(ins)

    # -- operands

    def register(self, line: _Line, after: str) -> Tuple[Reg, _Token]:
        token = line.peek()
        if token is not None and token.kind == "name" and token.text in Reg.__members__:
            return Reg[line.take().text], token
        if token is not None and token.kind == "name" and token.text.upper() in Reg.__members__:
            line.fail_at(token, f"`{token.text}` is not a register: register names are upper case, "
                                f"`{token.text.upper()}`")
        line.fail_at(token, f"expected a register after {after}")

    def hold(self, line: _Line, operands: _Operands) -> int:
        if not line.is_next("hold"):
            return 0
        start = line.take().start
        value, (_s, end) = self.value(line, "`hold`")
        operands.note("dly", start, end, str(value))
        return value

    def _set(self, line: _Line, address: int, operands: _Operands) -> isa.Set:
        rd, token = self.register(line, "SET")
        operands.note("rd", token.start, token.end, token.text)
        line.expect("=", token.text)
        rn, token = self.register(line, "`=`")
        operands.note("rn", token.start, token.end, token.text)
        op_token = line.peek()
        if not line.is_next("+", "-", *_SET_OPS):
            line.fail_at(op_token, f"expected an operation after {token.text}: + - ^ & | << >> NOP ACCUM REV32 "
                                   "REV16 REV8")
        line.take()
        value, (_s, end) = self.value(line, f"`{op_token.text}`")
        if op_token.text in ("+", "-"):
            imm = value if op_token.text == "+" else -value
            # ptm_ins.h: the immediate is "considered as a signed value for add operation"
            if not -0x8000 <= imm <= 0x7FFF:
                line.fail(op_token.start, end, f"SET.imm = {imm}: expected an integer in -32768..32767")
            operands.note("imm", op_token.start, end, str(imm))
            return isa.Set(rd, rn, Op.ADD, imm & 0xFFFF)
        operands.note("imm", op_token.start, end, str(value))
        return isa.Set(rd, rn, _SET_OPS[op_token.text], value)

    def _jmp(self, line: _Line, address: int, operands: _Operands) -> isa.Jmp:
        tgt = self.target(line, address, operands)
        rn: Any = Reg.ZERO
        cond = Cond.EQ
        rm = Reg.ZERO
        if line.is_next("if"):
            line.take()
            rn, cond, rm = self.condition(line, operands)
        return isa.Jmp(tgt, rn, cond, rm, self.hold(line, operands))

    def target(self, line: _Line, address: int, operands: _Operands) -> isa.Target:
        token = line.peek()
        if token is None:
            line.fail_at(None, f"expected a jump target after JMP: {_TARGETS}")
        if token.kind == "op" and token.text in ("+", "-"):
            value, (start, end) = self.value(line, "JMP")
            operands.note("tgt", start, end, f"{value:+d}")
            return isa.Rel(value)
        if token.kind != "name":
            line.fail_at(token, f"`{token.text}` is not a jump target: write {_TARGETS}")
        line.take()
        if token.text in ("X", "Y"):
            operands.note("tgt", token.start, token.end, token.text)
            return isa.Via(Reg[token.text])
        if token.text == "TCM":
            line.expect("(", "TCM")
            value, _span_ = self.value(line, "`TCM(`")
            close = line.expect(")", "the TCM index")
            operands.note("tgt", token.start, close.end, f"TCM({value})")
            return isa.Tcm(value)
        number = _numbered(line, token, "TCM")
        if number is not None:
            operands.note("tgt", token.start, token.end, token.text)
            return isa.Tcm(number)
        if _reserved(token.text) is not None:
            line.fail_at(token, f"`{token.text}` is not a jump target: write {_TARGETS}")
        entry = self.names.get(token.text)
        if entry is None:
            line.fail_at(token, f"`{token.text}` is not defined")
        if entry[0] != "label":
            line.fail_at(token, f"`{token.text}` is a constant, not a label: write {_TARGETS}")
        offset = entry[2] - address
        operands.note("tgt", token.start, token.end, f"{offset:+d}", label=token.text)
        return isa.Rel(offset)

    def condition(self, line: _Line, operands: _Operands) -> Tuple[Any, Cond, Reg]:
        token = line.peek()
        channel = None
        if token is not None and token.kind == "name":
            for prefix, cond in (("IN", Cond.EQCH), ("EVT", Cond.EQEVT)):
                number = _numbered(line, token, prefix)
                if number is not None:
                    channel = (number, cond)
        if channel is not None:
            line.take()
            operands.note("rn", token.start, token.end, token.text)
            line.expect("==", f"{token.text}: an input or an event is compared with ==")
            level = line.peek()
            if level is not None and level.kind == "name" and level.text in Reg.__members__:
                line.take()
                operands.note("rm", level.start, level.end, level.text)
                return channel[0], channel[1], Reg[level.text]
            value, (start, end) = self.value(line, "`==`")
            if value not in (0, 1):
                line.fail(start, end, f"JMP.rm = {value}: {token.text} is compared with 0, 1 or a register")
            operands.note("rm", start, end, str(value))
            return channel[0], channel[1], Reg.ALL1 if value else Reg.ZERO
        rn, first = self.register(line, "`if`")
        operands.note("rn", first.start, first.end, first.text)
        decrement = False
        minus, second = line.peek(), line.peek(1)
        if minus is not None and second is not None and minus.text == second.text == "-" \
                and second.start == minus.end:
            line.pos += 2
            decrement = True
        compare = line.peek()
        if compare is None or compare.kind != "op" or compare.text not in _COMPARE:
            line.fail_at(compare, f"expected ==, !=, >, < or -- after {first.text}")
        line.take()
        cond = _COMPARE[compare.text]
        if decrement:
            if cond not in _DECREMENT:
                line.fail(minus.start, compare.end, "`--` goes with == and != only")
            cond = _DECREMENT[cond]
        rm, last = self.register(line, f"`{compare.text}`")
        operands.note("rm", last.start, last.end, last.text)
        return rn, cond, rm

    def _wait(self, line: _Line, address: int, operands: _Operands) -> isa.Wait:
        src = isa.WaitSrc.TRIG0
        pol = 0
        token = line.peek()
        if token is not None and not line.is_next("hold"):
            if token.kind != "name" or token.text not in isa.WaitSrc.__members__:
                line.fail_at(token, f"`{token.text}` is not a wait source: expected {_WAIT_SOURCES}")
            line.take()
            src = isa.WaitSrc[token.text]
            operands.note("src", token.start, token.end, token.text)
            line.expect("==", token.text)
            pol, (start, end) = self.value(line, "`==`")
            operands.note("pol", start, end, str(pol))
        return isa.Wait(src, pol, self.hold(line, operands))

    def _io(self, line: _Line, address: int, operands: _Operands) -> isa.Io:
        shift = isa.NO_SHIFT
        outs: List[Optional[isa.Out]] = []
        first = True
        while line.peek() is not None and not line.is_next("hold"):
            if not first:
                line.expect(",", "an IO operand")
            token = line.peek()
            if token is not None and token.kind == "name" and token.text == "shift":
                if not first:
                    line.fail_at(token, "`shift` comes first, before the outputs")
                line.take()
                direction = line.peek()
                if not line.is_next("in", "out"):
                    line.fail_at(direction, "expected `in` or `out` after shift")
                line.take()
                bits, (_s, end) = self.value(line, f"shift {direction.text}")
                shift = isa.Shift(isa.ShiftDir.PULL if direction.text == "in" else isa.ShiftDir.PUSH, bits)
                operands.note("iocnt", token.start, end, f"shift {direction.text} {bits}")
            else:
                field = ("om", "on")[len(outs)] if len(outs) < 2 else None
                if field is None:
                    line.fail_at(token, "an IO instruction drives at most two single outputs")
                outs.append(self.output(line, field, operands))
            first = False
        outs += [None] * (2 - len(outs))
        return isa.Io(shift, outs[0], outs[1], self.hold(line, operands))

    def output(self, line: _Line, field: str, operands: _Operands) -> Optional[isa.Out]:
        token = line.peek()
        expected = "expected NOP or a single output OUT0_H .. OUT15_R"
        if token is None or token.kind != "name":
            line.fail_at(token, expected)
        line.take()
        operands.note(field, token.start, token.end, token.text)
        if token.text == "NOP":
            return None
        match = _NUMBERED.fullmatch(token.text)
        if match is None or match.group(3) is None:
            line.fail_at(token, f"`{token.text}`: {expected}")
        digits = match.group(3)
        _canonical(line, token, digits)
        if len(digits) > 4:
            line.fail_at(token, f"`{token.text}`: operand number is out of range")
        return isa.Out(int(digits), isa.OutAct[match.group(4)])

    def indexed(self, line: _Line, operands: _Operands, after: str) -> Tuple[Reg, int]:
        line.expect("[", after)
        base, token = self.register(line, "`[`")
        operands.note("base", token.start, token.end, token.text)
        sign = line.peek()
        if not line.is_next("+", "-"):
            line.fail_at(sign, f"expected + or - and an offset after {token.text}: [{token.text} + 0]")
        line.take()
        value, (_s, end) = self.value(line, f"`{sign.text}`")
        off = value if sign.text == "+" else -value
        operands.note("off", sign.start, end, str(off))
        line.expect("]", "the offset")
        return base, off

    def address(self, line: _Line, operands: _Operands, after: str) -> int:
        line.expect("[", after)
        value, (start, end) = self.value(line, "`[`")
        operands.note("addr", start, end, f"0x{value:08X}" if value >= 0 else str(value))
        line.expect("]", "the address")
        return value

    def _ldr(self, line: _Line, address: int, operands: _Operands) -> isa.Ldr:
        rd, token = self.register(line, "LDR")
        operands.note("rd", token.start, token.end, token.text)
        line.expect("=", token.text)
        base, off = self.indexed(line, operands, "`=`")
        return isa.Ldr(rd, base, off)

    def _str(self, line: _Line, address: int, operands: _Operands) -> isa.Str:
        base, off = self.indexed(line, operands, "STR")
        line.expect("=", "`]`")
        rn, token = self.register(line, "`=`")
        operands.note("rn", token.start, token.end, token.text)
        return isa.Str(rn, base, off)

    def _ldm(self, line: _Line, address: int, operands: _Operands) -> isa.Ldm:
        rd, token = self.register(line, "LDM")
        operands.note("rd", token.start, token.end, token.text)
        line.expect("=", token.text)
        return isa.Ldm(rd, self.address(line, operands, "`=`"))

    def _stm(self, line: _Line, address: int, operands: _Operands) -> isa.Stm:
        addr = self.address(line, operands, "STM")
        line.expect("=", "`]`")
        rn, token = self.register(line, "`=`")
        operands.note("rn", token.start, token.end, token.text)
        return isa.Stm(rn, addr)


def _canonical(line: _Line, token: _Token, digits: str) -> None:
    if len(digits) > 1 and digits[0] == "0":
        line.fail_at(token, f"`{token.text}`: the number in an operand name has no leading 0")


def _numbered(line: _Line, token: _Token, prefix: str) -> Optional[int]:
    """The number of ``<prefix>n`` (``IN9``, ``TCM3``), or None if the token is not one."""
    match = _NUMBERED.fullmatch(token.text)
    if match is None or match.group(1) != prefix:
        return None
    digits = match.group(2)
    _canonical(line, token, digits)
    if len(digits) > 4:
        line.fail_at(token, f"`{token.text}`: operand number is out of range")
    return int(digits)


_ENUM_PREFIX = re.compile(r"\b(?:Reg|Op|Cond|WaitSrc)\.")


class _Operands:
    """Where each operand of one instruction is written and how to show its value in a diagnostic."""

    def __init__(self, mnemonic: str) -> None:
        self.mnemonic = mnemonic
        self.spans: Dict[str, Tuple[int, int, str, Optional[str]]] = {}

    def note(self, field: str, start: int, end: int, shown: str, label: Optional[str] = None) -> None:
        self.spans[field] = (start, end, shown, label)

    def fail(self, line: _Line, error: isa.EncodeError) -> NoReturn:
        start, end, shown, label = self.spans.get(error.field, (0, len(line.text), str(error.value), None))
        reason = _ENUM_PREFIX.sub("", error.reason)
        if label is not None:
            line.fail(start, end, f"JMP to `{label}` is {abs(int(shown))} words away: {reason}")
        line.fail(start, end, f"{error.mnemonic}.{error.field} = {shown}: {reason}")


def assemble(text: str) -> Program:
    """Assemble the text of a ``.pasm`` file.

    :raises AsmError: the text has errors; all of them are listed.
    """
    return _Assembler(text).assemble()


def render(error: AsmError, text: str, path: str) -> str:
    """The diagnostics of ``error`` as text: ``path:line:column: error: message``, the line and a marker under it."""
    lines = text.split("\n")
    width = max([5] + [len(str(d.line)) for d in error.diagnostics])
    out = []
    for diag in error.diagnostics:
        if diag.line == 0:
            out.append(f"{path}: error: {diag.message}")
            continue
        source = lines[diag.line - 1].rstrip()
        pad = "".join("\t" if char == "\t" else " " for char in source[:diag.start])
        out.append(f"{path}:{diag.line}:{diag.start + 1}: error: {diag.message}")
        out.append(f"{diag.line:>{width}} | {source}")
        out.append(f"{'':>{width}} | {pad}^{'~' * (diag.end - diag.start - 1)}")
    return "\n".join(out)
