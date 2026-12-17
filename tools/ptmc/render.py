# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Diagnostics as text for a person: the number, the message, and the source lines they are about.

Diagnostic layout::

    error[E0601]: time assertion does not hold: ...
      --> spi.ptm:14:5
       |
    14 |     static_assert(now - t == 1cyc)
       |     ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
    note: `t` is captured here
      --> spi.ptm:11:5
       |
    11 |     let t = now
       |     ---
       = hint: capture `t` after the statement that makes the time vary, ...

A position inside an inlined function is shown where it is written in the
function, followed by every call it was reached through, innermost first;
this holds for the position of a note as well.  A note with a position gets its own source line, one without a
position becomes an ``= note:`` line.  A position in a file whose text is
not given, or at line 0 (a node of hand built kernel IR), is shown without a
source line.

The position of a diagnostic is a point.  What is underlined from it is the
token there and, when it is a name, the members, indexes and arguments
written after it on the same line: ``rx.clear()``, ``rise(pclk)``,
``static_assert(now - t == 1cyc)``.

The notes of a diagnostic in :data:`TABLES` are one entry each of a list,
such as the words of a proc statement by statement, or part by part for a
proc in RAM (E0401).  A run of them
in one file is a table instead, one row per note: the line in the proc, the
note, the functions it is in, the source text of the line::

    note: where the words go, in spi.ptm
       |
     2 | 1 word: tick  sck = high
     4 | 1 word: wait  rise(clk)  in `rise`
"""

from __future__ import annotations

from typing import List
from typing import Mapping
from typing import Optional
from typing import Sequence
from typing import Tuple

from .diag import Diagnostic
from .diag import Loc
from .diag import Note

_TAB = 4
#: Numbers whose notes with a position are rendered as tables.
TABLES = frozenset({"E0401"})
_OPERATORS = ("<<=", ">>=", "..", "->", "==", "!=", "<=", ">=", "&&", "||", "<<", ">>", "+=", "-=", "^=", "&=", "|=",
              "--")


def _is_name_char(char: str) -> bool:
    return char.isascii() and (char.isalnum() or char == "_")


def _closing(text: str, start: int) -> int:
    """Index after the bracket that closes the one at ``start``, or -1 when the line does not close it."""
    pairs = {"(": ")", "[": "]"}
    stack: List[str] = []
    for index in range(start, len(text)):
        char = text[index]
        if char in pairs:
            stack.append(pairs[char])
        elif stack and char == stack[-1]:
            stack.pop()
            if not stack:
                return index + 1
    return -1


def extent(text: str, col: int) -> int:
    """Number of characters to underline from column ``col`` (counted from 1) of the line ``text``."""
    start = col - 1
    if not 0 <= start < len(text) or text[start].isspace():
        return 1
    end = start
    if _is_name_char(text[start]):
        while end < len(text) and _is_name_char(text[end]):
            end += 1
        if text[start].isdigit():
            return end - start
        while end < len(text):
            if text[end] == "." and end + 1 < len(text) and _is_name_char(text[end + 1]):
                end += 1
                while end < len(text) and _is_name_char(text[end]):
                    end += 1
            elif text[end] in "([":
                closed = _closing(text, end)
                if closed < 0:
                    break
                end = closed
            else:
                break
        return end - start
    for operator in _OPERATORS:
        if text.startswith(operator, start):
            return len(operator)
    return 1


def _line(sources: Mapping[str, str], loc: Loc) -> Optional[str]:
    text = sources.get(loc.file)
    if text is None or loc.line < 1:
        return None
    lines = text.split("\n")
    if loc.line > len(lines):
        return None
    return lines[loc.line - 1].rstrip("\r")


def _expanded(text: str, upto: int) -> int:
    """Width of the first ``upto`` characters of ``text`` once tabs are expanded."""
    return len(text[:upto].expandtabs(_TAB))


def _snippet(sources: Mapping[str, str], loc: Loc, mark: str, gutter: int) -> List[str]:
    line = _line(sources, loc)
    pad = " " * gutter
    out = [f"{pad}--> {loc}"]
    if line is None:
        return out
    start = min(loc.col - 1, len(line))
    width = extent(line, loc.col)
    lead = _expanded(line, start)
    span = max(1, _expanded(line, start + width) - lead)
    underline = " " * lead + mark * span
    out += [f"{pad} |", f"{loc.line:>{gutter}} | {line.expandtabs(_TAB)}".rstrip(), f"{pad} | {underline}"]
    return out


def _calls(loc: Loc) -> List[Tuple[str, Loc]]:
    return [(f"in `{call.callee}`, called here", Loc(call.file, call.line, call.col)) for call in reversed(loc.calls)]


def _table(sources: Mapping[str, str], file: str, notes: Sequence[Note], gutter: int) -> List[str]:
    """Notes at positions in ``file`` (their :attr:`~ptmc.diag.Loc.origin`) as one row each."""
    rows = []
    for note in notes:
        _file, line, _col = note.loc.origin
        text = _line(sources, Loc(file, line, 1))
        inside = ", ".join(f"`{call.callee}`" for call in note.loc.calls)
        rows.append((str(line), note.message, "" if text is None else text.strip(), f"in {inside}" if inside else ""))
    widths = [max(len(row[column]) for row in rows) for column in (1, 2)]
    pad = " " * gutter
    out = [f"note: where the words go, in {file}", f"{pad} |"]
    for line, message, text, inside in rows:
        out.append(f"{line:>{gutter}} | {message:<{widths[0]}}  {text:<{widths[1]}}  {inside}".rstrip())
    return out


def _runs(notes: Sequence[Note]) -> List[Tuple[str, List[Note]]]:
    """The notes with a position, in order, cut into runs of one file."""
    runs: List[Tuple[str, List[Note]]] = []
    for note in notes:
        if note.loc is None:
            continue
        file = note.loc.origin[0]
        if runs and runs[-1][0] == file:
            runs[-1][1].append(note)
        else:
            runs.append((file, [note]))
    return runs


def render(diagnostic: Diagnostic, sources: Mapping[str, str]) -> str:
    """``diagnostic`` as text; ``sources`` gives the text of a file by its name."""
    tabled = diagnostic.code in TABLES
    places: List[Tuple[str, Loc]] = _calls(diagnostic.loc)
    for note in diagnostic.notes:
        if note.loc is not None and not tabled:
            places.append((note.message, note.loc))
            places += _calls(note.loc)
    locs: Sequence[Loc] = [diagnostic.loc] + [loc for _message, loc in places]
    lines = [loc.line for loc in locs]
    if tabled:
        lines += [note.loc.origin[1] for note in diagnostic.notes if note.loc is not None]
    gutter = max(len(str(line)) for line in lines)
    out = [f"error[{diagnostic.code}]: {diagnostic.message}"]
    out += _snippet(sources, diagnostic.loc, "^", gutter)
    for message, loc in places:
        out.append(f"note: {message}")
        out += _snippet(sources, loc, "-", gutter)
    if tabled:
        for file, notes in _runs(diagnostic.notes):
            out += _table(sources, file, notes, gutter)
    pad = " " * gutter
    for note in diagnostic.notes:
        if note.loc is None:
            out.append(f"{pad} = note: {note.message}")
    if diagnostic.hint is not None:
        out.append(f"{pad} = hint: {diagnostic.hint}")
    return "\n".join(out)


def render_all(diagnostics: Sequence[Diagnostic], sources: Mapping[str, str]) -> str:
    """Every diagnostic, in order, a blank line between two."""
    return "\n\n".join(render(diagnostic, sources) for diagnostic in diagnostics)
