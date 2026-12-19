# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Read-back check: what the generated C loads into a core, read from its text, against the image.

This check compares the image with the text of ``<stem>.ptm.c`` and the
constants of ``<stem>.ptm.h`` it uses.  It reads the text the way a
compiler of C would take it, for the lines the load function is made of, and
does not import :mod:`ptmc.artifacts`, which writes them:

* ``s_code``: the instruction words of the TCM, one ``0x........U`` per line,
  as many as its size constant says, and the words of the image;
* ``s_ram_code`` and ``s_ram``, for a proc in RAM: the words of the buffer
  and the size of the buffer;
* every statement that fills in the address of the buffer,
  ``code[i] |= (ram + N) >> 16;`` or ``... & 0xFFFFU;``: the word ``i``, the
  word ``N / 4`` of the buffer and the half, against ``Image.patches``; no
  other statement ORs into ``code``;
* the copies into ``s_ram`` and ``code`` run over the words of each, and
  ``HAL_PTM_CoreLoadCode()`` loads ``code`` for a proc in RAM, else
  ``s_code``, with the number of words of the TCM;
* the initializers of ``s_core_cfg`` and ``s_io_cfg``: every member of
  ``PTM_CoreCfgTypeDef`` and ``PTM_IoFifoInitTypeDef`` once, each the field of
  ``CCR``, ``ICR`` or ``OCR`` that ``bf0_hal_ptm.c`` writes it to
  (``HAL_PTM_CoreConfig()``, ``PTM_PackICR()``, ``PTM_PackOCR()``), with the
  value of the image; and the two are what ``HAL_PTM_CoreConfig()`` and
  ``HAL_PTM_CoreConfigIo()`` are given.

The comments, the listing and the rest of the header are not read: their
text is for people, and the host tests of the generated files keep it.  A
difference raises :class:`~ptmc.diag.TranslationError` with the check
``readback``.
"""

from __future__ import annotations

import re
from typing import Any
from typing import Dict
from typing import List
from typing import Optional
from typing import Tuple

from ..diag import TranslationError

#: Member of ``PTM_CoreCfgTypeDef`` -> the field of ``CCR`` it is written to.
CORE_FIELDS: Dict[str, str] = {"psc": "PSC", "rep": "REP", "end0": "END0", "end1": "END1"}
#: Member of ``PTM_IoFifoInitTypeDef`` -> the field of ``ICR`` or ``OCR`` it is written to.
IO_FIELDS: Dict[str, str] = {
    "ififo_en": "IFIFO", "iauto": "IAUTO", "ibase": "IBASE", "irsh": "IRSH", "iblock": "IBLOCK",
    "ishift": "ISHIFT", "ilimit": "ILIMIT",
    "ofifo_en": "OFIFO", "oauto": "OAUTO", "obase": "OBASE", "orsh": "ORSH", "oblock": "OBLOCK",
    "oshift": "OSHIFT", "olimit": "OLIMIT",
}

_DEFINE = re.compile(r"#define (\w+) +(\d+)U\b")
_WORD = re.compile(r" {4}0x([0-9A-Fa-f]{8})U,(?: /\*.*\*/)?")
_MEMBER = re.compile(r" {4}\.(\w+) *= (\d+)U,")
_FILL = re.compile(r" {4}code\[(\d+)\] \|= \(ram \+ (\d+)U\) (>> 16|& 0xFFFFU);")
_COPY = re.compile(r" {4}for \(i = 0U; i < (\w+); i\+\+\)")
_LOAD = re.compile(r" {4}status = HAL_PTM_CoreLoadCode\(hcore, (\w+), (\w+)\);")


def _fail(item: str, where: str, expected: object, actual: object) -> TranslationError:
    return TranslationError("readback", item, where, expected, actual)


class _Text:
    def __init__(self, text: str, file: str, constants: Dict[str, int]) -> None:
        self.lines = text.split("\n")
        self.file = file
        self.constants = constants

    def where(self, index: int) -> str:
        return f"line {index + 1} of {self.file}"

    def find(self, pattern: str) -> Optional[Tuple[int, re.Match]]:
        """The one line that matches ``pattern`` whole, None when none does."""
        found = [(index, match) for index, match in ((index, re.fullmatch(pattern, line))
                                                    for index, line in enumerate(self.lines)) if match]
        if len(found) > 1:
            raise _fail("text", self.where(found[1][0]), f"one line `{pattern}`", "two")
        return found[0] if found else None

    def size(self, name: str, index: int) -> int:
        if name not in self.constants:
            raise _fail("size", self.where(index), "a constant of the header", name)
        return self.constants[name]

    def block(self, opening: str, pattern: "re.Pattern[str]", what: str) -> Tuple[int, List[re.Match]]:
        """The lines between ``{`` and ``};`` after the line ``opening``, each matched by ``pattern``."""
        found = self.find(opening)
        if found is None:
            raise _fail(what, self.file, f"a line `{opening}`", "none")
        index = found[0] + 1
        if self.lines[index] != "{":
            raise _fail(what, self.where(index), "{", self.lines[index])
        rows = []
        index += 1
        while self.lines[index] != "};":
            match = pattern.fullmatch(self.lines[index])
            if match is None:
                raise _fail(what, self.where(index), "an initializer", self.lines[index])
            rows.append(match)
            index += 1
        return found[0], rows

    def words(self, array: str, what: str) -> Tuple[int, List[int]]:
        """The size constant of ``array`` and its words."""
        index, rows = self.block(rf"static const uint32_t {array}\[(\w+)\] =", _WORD, what)
        name = re.fullmatch(rf"static const uint32_t {array}\[(\w+)\] =", self.lines[index]).group(1)
        words = [int(row.group(1), 16) for row in rows]
        if self.size(name, index) != len(words):
            raise _fail(what, self.where(index), f"{name} = {len(words)}, the words written", self.size(name, index))
        return self.size(name, index), words

    def members(self, struct: str, var: str, table: Dict[str, str], what: str) -> Dict[str, int]:
        """The field of each member of the initializer of ``var``, by the name of the field."""
        index, rows = self.block(rf"static const {struct} {var} =", _MEMBER, what)
        values: Dict[str, int] = {}
        for row in rows:
            member, value = row.group(1), int(row.group(2))
            if member not in table or table[member] in values:
                raise _fail(what, self.where(index), f"each member of {struct} once", f".{member}")
            values[table[member]] = value
        if len(values) != len(table):
            missing = sorted(member for member, field in table.items() if field not in values)
            raise _fail(what, self.where(index), f"every member of {struct}", f"none for {missing}")
        return values

    def copy(self, into: str, source: str, words: int, what: str) -> None:
        """The loop that copies ``source`` into ``into`` runs over ``words`` words."""
        statement = f"        {into}[i] = {source}[i];"
        index = next((index for index, line in enumerate(self.lines) if line == statement), None)
        loop = _COPY.fullmatch(self.lines[index - 2]) if index is not None and index >= 2 else None
        if loop is None or self.lines[index - 1] != "    {":
            raise _fail(what, self.file, f"a loop `{statement.strip()}`", "none")
        if self.size(loop.group(1), index - 2) != words:
            raise _fail(what, self.where(index - 2), f"{words} words", self.size(loop.group(1), index - 2))


def check(source: str, header: str, image: Any, stem: str) -> None:
    """Read the load of ``image`` back from ``source``, the text of ``<stem>.ptm.c``, and ``header``.

    :raises TranslationError: the text loads something else than the image
    """
    constants = {match.group(1): int(match.group(2)) for match in map(_DEFINE.match, header.split("\n")) if match}
    text = _Text(source, f"{stem}.ptm.c", constants)
    tcm_size, tcm = text.words("s_code", "words")
    if tuple(tcm) != tuple(image.words):
        address = next((n for n, (one, other) in enumerate(zip(tcm, image.words)) if one != other), len(tcm))
        raise _fail("words", f"address {address} of s_code", [hex(word) for word in image.words[address:address + 1]],
                    [hex(word) for word in tcm[address:address + 1]] or "no word")
    load = text.find(_LOAD.pattern)
    if load is None:
        raise _fail("load", text.file, "a call of HAL_PTM_CoreLoadCode()", "none")
    loaded = load[1].group(1)
    if loaded != ("code" if image.ram else "s_code") or text.size(load[1].group(2), load[0]) != tcm_size:
        raise _fail("load", text.where(load[0]), f"{'code' if image.ram else 's_code'} of {len(image.words)} words",
                    f"{loaded} of {text.size(load[1].group(2), load[0])}")
    fills = sorted((int(match.group(1)), match.group(3) == ">> 16", int(match.group(2)))
                   for match in map(_FILL.fullmatch, text.lines) if match)
    ored = [index for index, line in enumerate(text.lines) if "|=" in line and not _FILL.fullmatch(line)]
    if ored:
        raise _fail("fill", text.where(ored[0]), "`code[i] |= (ram + N) >> 16;` or `... & 0xFFFFU;`",
                    text.lines[ored[0]].strip())
    if any(offset % 4 for _address, _high, offset in fills):
        raise _fail("fill", text.file, "an address of a word of the buffer", [offset for _a, _h, offset in fills])
    filled = [(address, high, offset // 4) for address, high, offset in fills]
    wanted = sorted((patch.address, patch.high, patch.target) for patch in image.patches)
    if filled != wanted:
        raise _fail("fill", text.file, f"(word, upper half, word of the buffer) {wanted}", filled)
    if image.ram:
        _ram_size, ram = text.words("s_ram_code", "ram")
        if tuple(ram) != tuple(image.ram):
            address = next((n for n, (one, other) in enumerate(zip(ram, image.ram)) if one != other), len(ram))
            raise _fail("ram", f"word {address} of s_ram_code", [hex(word) for word in image.ram[address:address + 1]],
                        [hex(word) for word in ram[address:address + 1]] or "no word")
        buffer = text.find(r"static uint32_t s_ram\[(\w+)\];")
        if buffer is None or text.size(buffer[1].group(1), buffer[0]) != len(image.ram):
            raise _fail("ram", text.file, f"a buffer s_ram of {len(image.ram)} words", buffer and buffer[1].group(0))
        text.copy("s_ram", "s_ram_code", len(image.ram), "ram")
        text.copy("code", "s_code", len(image.words), "load")
    elif text.find(r"static uint32_t s_ram\[(\w+)\];") is not None:
        raise _fail("ram", text.file, "no buffer for a proc in the TCM", "s_ram")
    config = image.config
    core = text.members("PTM_CoreCfgTypeDef", "s_core_cfg", CORE_FIELDS, "ccr")
    if core != dict(config.ccr):
        raise _fail("ccr", "s_core_cfg", dict(config.ccr), core)
    io = text.members("PTM_IoFifoInitTypeDef", "s_io_cfg", IO_FIELDS, "icr/ocr")
    if io != {**config.icr, **config.ocr}:
        raise _fail("icr/ocr", "s_io_cfg", {**config.icr, **config.ocr}, io)
    for call in (r" {4}status = HAL_PTM_CoreConfig\(hcore, &s_core_cfg\);",
                 r" {4}status = HAL_PTM_CoreConfigIo\(hcore, &s_io_cfg\);"):
        if text.find(call) is None:
            raise _fail("config", text.file, call.replace("\\", "").replace(" {4}", ""), "none")
