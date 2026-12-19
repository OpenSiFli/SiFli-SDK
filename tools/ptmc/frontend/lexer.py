# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Tokens of a PTM source file.

A token is a name, a number, a punctuator or the end of the file.  Keywords
are names; the parser tells them apart (:data:`KEYWORDS`).  ``//`` starts a
comment that runs to the end of the line.  A new line is no token, but every
token records whether one comes before it: statements are separated by a new
line or ``;``, and a call or an index has to start on the line of what it
follows.

A number is decimal, ``0x`` hexadecimal or ``0b`` binary, with ``_``
anywhere after the first digit.  A decimal or binary number can carry a
suffix.  ``cyc`` counts core clock cycles.  The lexer recognises and
rejects physical units in :data:`LATER_UNITS`.  Any other suffix makes
the number malformed.  A hexadecimal number takes no suffix,
as its letters are digits.  The value of a number is kept whole; whether it
fits is a question of compile time evaluation, except for a decimal number
too long for Python to convert, which is refused here with E0804.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import List
from typing import Tuple

from ..diag import Diagnostic
from ..diag import Loc
from ..diag import Note

#: Names a declaration cannot take.
KEYWORDS = frozenset((
    "const", "fn", "proc", "instance", "pub", "reg", "in", "loop", "while", "if", "else", "break", "continue",
    "wait", "hold", "let", "now", "static_assert", "drop", "idle", "tick", "comptime", "for", "true", "false",
    "mem", "using", "psc", "trigger", "pad", "repeat",
    # constructs of later versions, refused with a diagnostic of their own
    "bind", "call", "asm", "system", "import",
))

#: Suffix of a number that counts core clock cycles.
CYCLES = "cyc"
#: Suffixes of physical units, a construct of v2.
LATER_UNITS = frozenset(("ns", "us", "ms", "s", "hz", "khz", "mhz"))

#: Punctuators, longest first so that the first match is the longest one.
PUNCTUATORS = (
    "<<=", ">>=",
    "..", "->", "==", "!=", "<=", ">=", "&&", "||", "<<", ">>", "+=", "-=", "^=", "&=", "|=", "*=", "/=", "%=",
    "--",
    "+", "-", "*", "/", "%", "^", "&", "|", "!", "~", "<", ">", "=", "(", ")", "[", "]", "{", "}", ",", ";", ":",
    ".",
)

NAME = "name"
NUMBER = "number"
PUNCT = "punct"
EOF = "end of file"


@dataclass(frozen=True)
class Token:
    kind: str
    #: Text of the token as written; empty at the end of the file.
    text: str
    loc: Loc
    #: Whether a new line (or the start of the file) comes before the token.
    newline: bool
    #: Value of a number.
    value: int = 0
    #: Suffix of a number, empty when it has none.
    suffix: str = ""

    def is_(self, text: str) -> bool:
        """Whether the token is the name or punctuator ``text``."""
        return self.kind in (NAME, PUNCT) and self.text == text

    def describe(self) -> str:
        if self.kind == EOF:
            return "the end of the file"
        if self.kind == NAME and self.text in KEYWORDS:
            return f"keyword `{self.text}`"
        return f"`{self.text}`"


def _is_name_start(char: str) -> bool:
    return char.isascii() and (char.isalpha() or char == "_")


def _is_name_char(char: str) -> bool:
    return char.isascii() and (char.isalnum() or char == "_")


def tokens(text: str, file: str) -> Tuple[List[Token], List[Diagnostic]]:
    """The tokens of ``text``, ending in an :data:`EOF` token, and the lexical errors."""
    out: List[Token] = []
    found: List[Diagnostic] = []
    line, col, index = 1, 1, 0
    newline = True
    length = len(text)
    while index < length:
        char = text[index]
        if char == "\n":
            line, col, index, newline = line + 1, 1, index + 1, True
            continue
        if char in " \t\r":
            index, col = index + 1, col + 1
            continue
        if text.startswith("//", index):
            end = text.find("\n", index)
            end = length if end < 0 else end
            col += end - index
            index = end
            continue
        loc = Loc(file, line, col)
        start = index
        if char.isdigit() and char.isascii():
            token, diagnostic = _number(text, index, loc, newline)
            index += len(token.text)
            if diagnostic is not None:
                found.append(diagnostic)
        elif _is_name_start(char):
            while index < length and _is_name_char(text[index]):
                index += 1
            token = Token(NAME, text[start:index], loc, newline)
        else:
            punct = next((each for each in PUNCTUATORS if text.startswith(each, index)), None)
            if punct is None:
                found.append(Diagnostic("E0701", f"{char!r} starts no token of the language", loc))
                index, col = index + 1, col + 1
                continue
            index += len(punct)
            token = Token(PUNCT, punct, loc, newline)
        out.append(token)
        col += index - start
        newline = False
    out.append(Token(EOF, "", Loc(file, line, col), True))
    return out, found


def _number(text: str, index: int, loc: Loc, newline: bool) -> Tuple[Token, "Diagnostic | None"]:
    length = len(text)
    start = index
    base = 10
    if text.startswith(("0x", "0X"), index):
        base, index = 16, index + 2
        digits = "0123456789abcdefABCDEF_"
    elif text.startswith(("0b", "0B"), index):
        base, index = 2, index + 2
        digits = "01_"
    else:
        digits = "0123456789_"
    body_start = index
    while index < length and text[index] in digits:
        index += 1
    body = text[body_start:index].replace("_", "")
    suffix_start = index
    while index < length and _is_name_char(text[index]):
        index += 1
    written = text[start:index]
    suffix = text[suffix_start:index]
    try:
        value = int(body, base) if body else 0
    except ValueError:
        # Python refuses to convert a decimal text longer than sys.get_int_max_str_digits().
        return Token(NUMBER, written, loc, newline, 0, suffix), Diagnostic(
            "E0804", f"`{written[:16]}...` has {len(body)} digits and does not fit a signed 64 bit integer", loc,
            notes=(Note("compile time integers are signed 64 bit numbers"),))
    token = Token(NUMBER, written, loc, newline, value, suffix)
    if not body:
        return token, Diagnostic("E0702", f"`{written}` has no digits", loc)
    if not suffix or suffix == CYCLES:
        return token, None
    if suffix.lower() in LATER_UNITS:
        return token, Diagnostic(
            "E0812", f"`{written}` is a physical time, which a later version of the language (v2) converts to "
            "cycles", loc, hint=f"write the number of core clock cycles, as in `{body}cyc`")
    if base == 16 or suffix[0].isdigit():
        what = {16: "hexadecimal", 2: "binary", 10: "decimal"}[base]
        return token, Diagnostic("E0702", f"`{written}` is not a {what} number", loc,
                                 hint="a hexadecimal number takes no suffix" if base == 16 else None)
    return token, Diagnostic("E0702", f"`{written}` has the suffix `{suffix}`, the only suffix of a number is "
                             f"`{CYCLES}`", loc)
