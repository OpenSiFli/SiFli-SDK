# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Read PTM macro calls from SDK initializers and build register values and DVP input waveforms.

The cross compiler supplies the reference words, including calls the model
refuses. The golden file preserves those words for hosts without a toolchain.
"""

from __future__ import annotations

import hashlib
import json
import os
import re
import sys
from typing import Any
from typing import Callable
from typing import Dict
from typing import List
from typing import Sequence
from typing import Tuple

import ptmc_macros
import ptmc_sources

sys.path.insert(0, os.path.join(ptmc_sources.ROOT, "tools"))

from ptmc.machine.chips import sf32lb57x as chip  # noqa: E402

DCMI_C = os.path.join("rtos", "rtthread", "bsp", "sifli", "drivers", "drv_dcmi.c")
PTM_MACRO_C = os.path.join("example", "hal", "ptm", "ptm_macro", "src", "main.c")
PTM_IO_C = os.path.join("example", "hal", "ptm", "ptm_io", "src", "main.c")
PTM_MULTI_C = os.path.join("example", "hal", "ptm", "ptm_multi", "src", "main.c")
PTM_MD = os.path.join("docs", "source", "zh_CN", "hal", "ptm.md")

GOLDEN = os.path.join(os.path.dirname(__file__), "golden", "ptm_programs.json")

_COMMENT = re.compile(r"/\*.*?\*/|//[^\n]*", re.S)
_CALL = re.compile(r"\b(PTM_(?:SET|JMP|WAIT|IO|LDM|STM|LDR|STR))\s*\(")


def _operand_names() -> Dict[str, int]:
    """Object-like macros of ptm_ins.h that are integer constants: name -> value."""
    names = {}
    for name, body in ptmc_sources.object_macros(ptmc_sources.read_text(ptmc_sources.ptm_ins_h())).items():
        try:
            names[name] = ptmc_sources.c_int(body)
        except ValueError:
            pass
    return names


def _arguments(text: str, start: int) -> Tuple[List[str], int]:
    """Arguments of the call whose ``(`` is just before ``start``, and the index after its ``)``."""
    depth = 1
    args = [""]
    index = start
    while depth:
        char = text[index]
        index += 1
        if char == "(":
            depth += 1
        elif char == ")":
            depth -= 1
            if not depth:
                break
        if char == "," and depth == 1:
            args.append("")
        else:
            args[-1] += char
    return [arg.strip() for arg in args], index


def _value(arg: str, names: Dict[str, int]) -> int:
    if arg.startswith("-"):
        return -_value(arg[1:], names)
    return ptmc_sources.c_int(arg, names)


def initializer(source: str, array: str) -> str:
    """Text between the braces of the initializer of ``array`` of a source, comments removed.

    ``source`` is a path relative to the SDK root; a C fragment in a
    document is read the same way.

    :raises ValueError: there is not exactly one such array, or the
        initializer holds a preprocessor line: its words would depend on how
        the source is configured.
    """
    text = _COMMENT.sub(" ", ptmc_sources.read_text(os.path.join(ptmc_sources.ROOT, source)))
    bodies = re.findall(r"\b" + re.escape(array) + r"\s*\[[^\]]*\]\s*=\s*\{(.*?)\}\s*;", text, flags=re.S)
    if len(bodies) != 1:
        raise ValueError(f"{source}: expected one initialized array {array}, found {len(bodies)}")
    directive = re.search(r"^[ \t]*#.*$", bodies[0], flags=re.M)
    if directive is not None:
        raise ValueError(f"{source}: {array} holds the preprocessor line {directive.group().strip()!r}")
    return bodies[0]


def calls(source: str, array: str) -> List[ptmc_macros.Call]:
    """Macro calls in the initializer of ``array`` of a C source, a path relative to the SDK root.

    :raises ValueError: the initializer is not a comma separated list of
        ``PTM_xxx(...)`` calls: it holds a preprocessor line, a word written
        as a number, a macro of the source itself or an expression around a
        call.
    """
    body = initializer(source, array)
    names = _operand_names()
    found = []
    between = []
    index = 0
    while True:
        match = _CALL.search(body, index)
        if match is None:
            break
        between.append(body[index:match.start()])
        args, index = _arguments(body, match.end())
        found.append((match.group(1), tuple(_value(arg, names) for arg in args)))
    if not found:
        raise ValueError(f"{source}: {array} holds no instruction macro")
    # nothing before the first call, one comma between two calls, at most one after the last
    expected = [""] + [","] * (len(found) - 1)
    after = body[index:].strip()
    if [text.strip() for text in between] != expected or after not in ("", ","):
        extra = next((text.strip() for text, wanted in zip(between, expected) if text.strip() != wanted), after)
        raise ValueError(f"{source}: {array} holds {extra!r} next to its instruction macros")
    return found


def words(source: str, array: str) -> List[int]:
    """Instruction words of the program ``array`` of a C source."""
    return [ptmc_macros.model_word(macro, args) for macro, args in calls(source, array)]


# ---- the words the C compiler builds ------------------------------------------


def compiled_words(source: str, array: str, toolchain: Tuple[str, str]) -> List[int]:
    """Words of the program ``array`` of a source: its initializer as written, built by the cross compiler."""
    return ptmc_macros.compile_words(initializer(source, array), ptmc_sources.ptm_ins_h(), toolchain)


def _sha256(text: str) -> str:
    return hashlib.sha256(text.encode("utf-8")).hexdigest()


def fingerprint(source: str, array: str) -> str:
    """SHA-256 of the initializer of ``array``, comments and the layout of white space left out."""
    return _sha256(" ".join(initializer(source, array).split()))


def header_fingerprint(text: str) -> str:
    """SHA-256 of every ``#define`` of a header: the macros and the operand names an initializer can use."""
    defines = [" ".join(line.split()) for line in ptmc_sources.logical_lines(text)
               if re.match(r"\s*#\s*define\b", line)]
    return _sha256("\n".join(defines))


def _key(source: str, array: str) -> str:
    return f"{source.replace(os.sep, '/')}:{array}"


def load_golden(path: str = GOLDEN) -> Dict[str, Any]:
    """Golden file as ``{"header": sha256, "programs": {"<source>:<array>": (sha256, words)}}``."""
    with open(path, encoding="utf-8") as stream:
        golden = json.load(stream)
    programs = {
        _key(entry["source"], entry["array"]): (entry["fingerprint"], [int(word, 16) for word in entry["words"]])
        for entry in golden["programs"]
    }
    return {"header": golden["header_fingerprint"], "programs": programs}


def golden_words(golden: Dict[str, Any], source: str, array: str) -> List[int]:
    """Words the golden file holds for a program.

    :raises LookupError: the file has no such program, or was compiled from
        another text of its initializer or of ``ptm_ins.h``.
    """
    key = _key(source, array)
    if key not in golden["programs"]:
        raise LookupError(f"{key} is not in the golden file; run tests/ptmc/regen_golden.py")
    recorded, words_ = golden["programs"][key]
    if recorded != fingerprint(source, array):
        raise LookupError(f"the initializer of {key} changed since the golden file was generated; "
                          "run tests/ptmc/regen_golden.py")
    if golden["header"] != header_fingerprint(ptmc_sources.read_text(ptmc_sources.ptm_ins_h())):
        raise LookupError("the definitions of ptm_ins.h changed since the golden file was generated; "
                          "run tests/ptmc/regen_golden.py")
    return words_


def write_golden(path: str, header_text: str, programs: Sequence[Tuple[str, str, Sequence[int]]]) -> None:
    """Write the golden file for ``(source, array, words)`` programs, one program per line."""
    rows = ",\n".join(
        "    " + json.dumps({
            "source": source.replace(os.sep, "/"), "array": array, "fingerprint": fingerprint(source, array),
            "words": [f"{word:08X}" for word in words_],
        })
        for source, array, words_ in programs
    )
    text = (
        "{\n"
        '  "header": "drivers/Include/ptm_ins.h",\n'
        f'  "header_fingerprint": {json.dumps(header_fingerprint(header_text))},\n'
        '  "programs": [\n' + rows + "\n  ]\n"
        "}\n"
    )
    with open(path, "w", encoding="utf-8", newline="\n") as stream:
        stream.write(text)


# ---- register values ----------------------------------------------------------


def _register(table: Dict[str, chip.BitField], fields: Dict[str, int]) -> int:
    value = 0
    for name, bits in fields.items():
        field = table[name.upper()]
        if not 0 <= bits < (1 << field.width):
            raise ValueError(f"{name} = {bits} does not fit its {field.width} bits")
        value |= bits << field.lo
    return value


def ccr(**fields: int) -> int:
    """Value of ``CCRx`` with the named fields, for example ``ccr(rep=255, end0=9)``."""
    return _register(chip.CCR, fields)


def icr(**fields: int) -> int:
    """Value of ``ICRx`` with the named fields, for example ``icr(ififo=1, iauto=1, irsh=1)``."""
    return _register(chip.ICR, fields)


def ocr(**fields: int) -> int:
    """Value of ``OCRx`` with the named fields."""
    return _register(chip.OCR, fields)


# ---- the camera of the DVP driver ---------------------------------------------
# customer/boards/sf32lb57-dpi-hdk_base/bsp_pinmux.c:74-85 puts D7..D0 on CH0..CH7, the pixel clock
# on CH8, HSYNC on CH9 and VSYNC on CH10.

DVP_PCLK = 1 << 8
DVP_HSYNC = 1 << 9
DVP_VSYNC = 1 << 10

#: Ticks of one period of the pixel clock in :func:`dvp_pins`: low in the first half, high in the second.
DVP_PERIOD = 8


def d7_on_ch0(byte: int) -> int:
    """Levels of CH0..CH7 for a data byte: D7 on CH0 down to D0 on CH7."""
    return sum(((byte >> (7 - channel)) & 1) << channel for channel in range(8))


def dvp_slots(*frames: Sequence[int]) -> List[Tuple[int, int, int]]:
    """``(vsync, hsync, data)`` per period of the pixel clock for a camera that sends ``frames``.

    VSYNC is high for one period at first and for two periods after each
    frame; a frame is one line, HSYNC high over its bytes, with one blank
    period before and after it.
    """
    slots = [(1, 0, 0)]
    for frame in frames:
        slots.append((0, 0, 0))
        slots.extend((0, 1, byte) for byte in frame)
        slots.append((0, 0, 0))
        slots.extend([(1, 0, 0)] * 2)
    return slots


def dvp_pins(slots: Sequence[Tuple[int, int, int]]) -> Callable[[int], int]:
    """Pin levels per tick for ``slots``; the last slot lasts forever."""

    def pins(tick: int) -> int:
        vsync, hsync, byte = slots[min(tick // DVP_PERIOD, len(slots) - 1)]
        clock = DVP_PCLK if tick % DVP_PERIOD >= DVP_PERIOD // 2 else 0
        return d7_on_ch0(byte) | clock | (DVP_HSYNC if hsync else 0) | (DVP_VSYNC if vsync else 0)

    return pins
