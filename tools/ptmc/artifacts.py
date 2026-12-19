# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""The generated files of a unit: ``<stem>.ptm.c``, ``<stem>.ptm.h`` and ``<stem>.ptm.lst``.

The C interface exposes one load function ``ptmp_<unit>_load()`` and
constants ``PTMP_<UNIT>_*``.  The instruction words and configuration
are ``static const`` in the ``.c`` file
and reach a core through the load function only.  It checks its argument,
then calls the HAL in this order and returns the status of the first call
that fails:

* ``HAL_PTM_CoreLoadCode()``, ``HAL_PTM_CoreConfig()``,
  ``HAL_PTM_CoreConfigIo()``;
* ``HAL_PTM_CoreReset()`` last, which writes the configuration back after the
  reset (``bf0_hal_ptm.c``) and so leaves the core in reset with it.  A
  running core already makes the load return ``HAL_BUSY``, so a running core
  is never reset.

The load function of a proc in RAM (:mod:`ptmc.kernel.place`) defines the
buffer ``s_ram`` and performs these additional steps in order.

* ``HAL_PTM_CoreStop()`` first: a core reset while it fetches from RAM can
  leave the PTM unable to fetch from RAM until the module is reset (B12);
* the address of the buffer has to be in HPSYS RAM, ``HPSYS_RAM0_BASE`` to
  ``HPSYS_RAM_END`` of ``mem_map.h``, the only memory the core fetches from
  (B4); otherwise it returns ``HAL_ERROR`` and loads nothing;
* the words are copied into the buffer, then ``__DSB()``;
* the words of the TCM are built on the stack with the halves of the address
  the entry and every way back to RAM jump to (``Image.patches``), then the
  four calls above.

A member of ``PTM_CoreCfgTypeDef`` / ``PTM_IoFifoInitTypeDef`` is the field
of ``CCR`` / ``ICR`` / ``OCR`` that ``bf0_hal_ptm.c`` writes it to
(``HAL_PTM_CoreConfig()``, ``PTM_PackICR()``, ``PTM_PackOCR()``).

The text depends on the unit and the image only: no time, no host, no
absolute path, no ``repr`` and no order of a set or a hash.  Lines end in
``\\n``.  Names that cannot become valid C identifiers raise
:class:`~ptmc.diag.PtmcError` (E10xx).
"""

from __future__ import annotations

import hashlib
import ntpath
import posixpath
import re
import textwrap
from dataclasses import dataclass
from typing import Dict
from typing import List
from typing import Mapping
from typing import Optional
from typing import Sequence
from typing import Set
from typing import Tuple

from .backend.layout import Image
from .backend.layout import Origin
from .backend.layout import Patch
from .diag import InternalError
from .diag import Loc
from .diag import Note
from .diag import error
from .frontend.allocate import Placed
from .kernel import ir
from .kernel import place as placing
from .kernel.rules import Role
from .machine import disasm
from .machine import isa
from .machine.isa import Reg
from .machine.params import Params

#: Member of ``PTM_CoreCfgTypeDef`` -> field of ``CCR``, in the order of the struct.
CORE_CFG_MEMBERS: Tuple[Tuple[str, str], ...] = (("psc", "PSC"), ("rep", "REP"), ("end0", "END0"), ("end1", "END1"))
#: Member of ``PTM_IoFifoInitTypeDef`` -> field of ``ICR`` (``I...``) or ``OCR`` (``O...``), in the order of the struct.
IO_CFG_MEMBERS: Tuple[Tuple[str, str], ...] = (
    ("ififo_en", "IFIFO"), ("iauto", "IAUTO"), ("ibase", "IBASE"), ("irsh", "IRSH"), ("iblock", "IBLOCK"),
    ("ishift", "ISHIFT"), ("ilimit", "ILIMIT"),
    ("ofifo_en", "OFIFO"), ("oauto", "OAUTO"), ("obase", "OBASE"), ("orsh", "ORSH"), ("oblock", "OBLOCK"),
    ("oshift", "OSHIFT"), ("olimit", "OLIMIT"),
)

#: ``PTM_RegTypeDef`` value of a register a ``pub let`` can name.  The HAL reads and writes whole
#: registers, so half a register has no selector.
HAL_REGS: Dict[Reg, str] = {Reg.X: "PTM_REG_X", Reg.Y: "PTM_REG_Y", Reg.A: "PTM_REG_A", Reg.B: "PTM_REG_B"}

_IDENTIFIER = re.compile(r"[A-Za-z_][A-Za-z0-9_]*")
#: A unit stem the generated file names and identifiers can carry.
STEM = re.compile(r"[A-Za-z0-9_][A-Za-z0-9_.-]*")
#: Columns of a comment line in the C files.
_WIDTH = 100


# ---- positions ----------------------------------------------------------------


def _check_file(file: str) -> str:
    """``file`` as the generated files show it; a name that would make them depend on the host is refused."""
    if posixpath.isabs(file) or ntpath.isabs(file):
        raise ValueError(f"source file {file!r}: the generated files would hold an absolute path; name sources "
                         "relative to the directory they are built in")
    if "*/" in file or any(ord(char) < 0x20 for char in file):
        raise ValueError(f"source file {file!r} cannot be named in a C comment")
    return file


def where(loc: Loc) -> str:
    """``file:line`` in the proc, and for an inlined node the functions it is in, outermost first.

    ``cam.ptm:19 (rise cam.ptm:3)``: called at line 19, from line 3 of ``rise``.
    """
    file, line, _col = loc.origin
    text = f"{_check_file(file)}:{line}"
    if not loc.calls:
        return text
    inner = [(call.file, call.line) for call in loc.calls[1:]] + [(loc.file, loc.line)]
    chain = []
    for call, (file, line) in zip(loc.calls, inner):
        if not _IDENTIFIER.fullmatch(call.callee):
            raise ValueError(f"function name {call.callee!r} cannot be named in a C comment")
        chain.append(f"{call.callee} {_check_file(file)}:{line}")
    return f"{text} ({', '.join(chain)})"


def _plural(count: int, noun: str) -> str:
    return f"{count} {noun}" if count == 1 else f"{count} {noun}s"


def _wrap(text: str, first: str, rest: str) -> List[str]:
    """``text`` as lines of a C comment no wider than :data:`_WIDTH`, after ``first`` and then ``rest``."""
    return textwrap.wrap(text, _WIDTH, initial_indent=first, subsequent_indent=rest, break_long_words=False,
                         break_on_hyphens=False)


# ---- what the image gives the C side ------------------------------------------


@dataclass(frozen=True)
class _Define:
    name: str
    value: str
    comment: str
    #: ``(i)`` for a macro that takes an argument.
    params: str = ""

    def __str__(self) -> str:
        return f"#define {self.name + self.params:<32} {self.value:<12} /**< {self.comment} */"


@dataclass(frozen=True)
class _Exports:
    """Every name the C side of a unit has, checked."""

    guard: str
    load: str
    core: _Define
    words: _Define
    #: ``PTMP_<UNIT>_RAM_WORDS``, None for a proc in the TCM.
    ram: Optional[_Define]
    regs: Tuple[_Define, ...]
    #: ``PTMP_<UNIT>_OUT_CHANNELS``, None when the program drives no channel.
    out: Optional[_Define]
    #: The FIFO word layout constants, empty when the proc samples nothing.
    window: Tuple[_Define, ...]


class _Names:
    """C names, each checked to be the only one of its spelling."""

    def __init__(self) -> None:
        self.taken: Dict[str, Tuple[str, Loc]] = {}

    def take(self, name: str, what: str, loc: Loc) -> str:
        if name in self.taken:
            first, where_first = self.taken[name]
            raise error("E1003", f"{what} and {first} are both `{name}` in C, where the constants are upper case",
                        loc, notes=[Note(f"{first} is here", where_first)], hint="rename one of them")
        self.taken[name] = (what, loc)
        return name


def _identifier(name: str, what: str, loc: Loc) -> str:
    if not _IDENTIFIER.fullmatch(name):
        raise error("E1001", f"the {what} `{name}` has to be a C identifier to name the C side of the program", loc)
    return name


def _out_channels(image: Image) -> int:
    """Channels the words drive, bit n for ``CH[n]``: the shift out and the single outputs of every IO."""
    obase = image.config.ocr["OBASE"]
    mask = 0
    for word in image.every_word:
        ins = isa.decode(word)
        if not isinstance(ins, isa.Io):
            continue
        outputs = [out.ch for out in (ins.om, ins.on) if out is not None]
        if ins.iocnt.dir is isa.ShiftDir.PUSH:
            outputs += range(ins.iocnt.bits)
        for output in outputs:
            mask |= 1 << ((output + obase) % isa.CHANNELS)
    return mask


def _sample_shift(image: Image) -> str:
    """Body of ``SAMPLE_SHIFT(i)``: the lowest bit of sample ``i``, a base plus or minus ``i`` sample widths.

    A right shift puts later samples above earlier ones.  A left shift puts them below.
    """
    window = image.fifo.window
    step = window.bits if image.config.icr["IRSH"] else -window.bits
    base = window.lsb(0)
    if any(window.lsb(sample) != base + step * sample for sample in range(window.samples)):
        raise InternalError(f"the samples of `{image.fifo.channel}` are not {window.bits} bits apart")
    if step > 0:
        return f"((i) * {step}U)" if base == 0 else f"((i) * {step}U + {base}U)"
    return f"({base}U - (i) * {-step}U)"


def _same(unit: ir.Unit, image: Image) -> None:
    if (image.name, image.proc) != (unit.instance.name, unit.proc.name):
        raise ValueError(f"the image is `{image.name}` of `{image.proc}`, the unit `{unit.instance.name}` of "
                         f"`{unit.proc.name}`")


def _updates(name: str, variables: Sequence[Placed]) -> str:
    """What the comment of ``pub let name`` says of its updates: how many instructions the longest takes."""
    most = next((each.variable.updates for each in variables if each.variable.name == name), None)
    if most is None:
        return ""
    if most == 0:
        return "; the program does not write it"
    if most == 1:
        return "; every update is one instruction"
    return f"; an update takes up to {most} instructions: the CPU may read it half written"


def _exports(unit: ir.Unit, image: Image, stem: str, variables: Sequence[Placed] = ()) -> _Exports:
    """The C names of ``unit`` and their values.

    :param variables: the variables of :func:`ptmc.frontend.lower`; the comment of a ``pub let`` says how
        many instructions an update of it takes when it is among them

    :raises PtmcError: a name of the unit is no C identifier (E1001), a ``pub let`` sits in half a
        register (E1002), or two names are one in C (E1003).
    """
    _same(unit, image)
    instance = unit.instance
    prefix = "PTMP_" + _identifier(instance.name, "instance", instance.loc).upper()
    names = _Names()

    def define(suffix: str, what: str, loc: Loc, value: str, comment: str, params: str = "") -> _Define:
        return _Define(names.take(f"{prefix}_{suffix}", what, loc), value, comment, params)

    # every constant starts with the prefix; the guard and the function cannot be spelt like one
    safe = re.sub(r"[^A-Za-z0-9]", "_", stem).upper()
    if re.search(r"[^A-Za-z0-9_]", stem):
        digest = hashlib.sha256(stem.encode("utf-8")).hexdigest()[:8].upper()
        guard = f"__{safe}_{digest}_PTM_H__"
    else:
        guard = f"__{safe}_PTM_H__"
    load = f"ptmp_{instance.name}_load"
    core = define("CORE", "the core", instance.loc, "PTM_CORE_ANY" if image.core is None else f"{image.core}U",
                  "Core to load into, PTM_CORE_ANY for any")
    if image.ram:
        words = define("TCM_WORDS", "the word count", instance.loc, f"{len(image.words)}U",
                       "Instruction words in the TCM")
        ram = define("RAM_WORDS", "the word count of RAM", instance.loc, f"{len(image.ram)}U",
                     "Instruction words of the buffer in RAM")
    else:
        words = define("TCM_WORDS", "the word count", instance.loc, f"{len(image.words)}U", "Instruction words")
        ram = None
    decls = {stmt.name: stmt.loc for stmt in unit.proc.body if isinstance(stmt, ir.RegDecl) and stmt.pub}
    regs = []
    for name, place in image.pub:
        loc = decls[name]
        _identifier(name, "pub let", loc)
        if place not in HAL_REGS:
            raise error("E1002", f"`pub let {name}` sits in {place.name}, and the HAL reads and writes X, Y, A and B "
                        "whole: no PTM_RegTypeDef selects half a register", loc,
                        hint="put it in X, Y, A or B, or leave out `in` and let the compiler choose")
        regs.append(define(f"REG_{name.upper()}", f"`pub let {name}`", loc, HAL_REGS[place],
                           f"`pub let {name}` ({where(loc)}){_updates(name, variables)}"))
    driven = _out_channels(image)
    out = None
    if driven:
        out = define("OUT_CHANNELS", "the output channel mask", instance.loc, f"0x{driven:04X}U",
                     "Channels the program drives, bit n = CHn")
    window: Tuple[_Define, ...] = ()
    if image.fifo is not None:
        channel = next(param for param in unit.proc.params if param.name == image.fifo.channel)
        upper = _identifier(channel.name, "shift channel", channel.loc).upper()
        layout = image.fifo.window
        window = (
            define(f"{upper}_WINDOW_SAMPLES", f"the window samples of `{channel.name}`", channel.loc,
                   f"{layout.samples}U", "Samples in a complete window"),
            define(f"{upper}_WINDOW_MASK", f"the window mask of `{channel.name}`", channel.loc,
                   f"0x{layout.mask:08X}U", "Bits that hold those samples"),
            define(f"{upper}_SAMPLE_BITS", f"the sample bits of `{channel.name}`", channel.loc,
                   f"{layout.bits}U", "Bits of one sample"),
            define(f"{upper}_SAMPLE_SHIFT", f"the sample shift of `{channel.name}`", channel.loc,
                   _sample_shift(image), "Lowest bit of sample i, 0 = oldest", "(i)"),
        )
    return _Exports(guard, load, core, words, ram, tuple(regs), out, window)


def _window_comment(image: Image, load: str) -> List[str]:
    """Conditions for using the FIFO word layout."""
    layout = image.fifo
    window = layout.window
    channel = layout.channel
    first = (f"starts with no bits accumulated.  The first window after {load}() does: the core reset that "
             "ends the load clears the accumulated bit count (P18)")
    intro = f"IFIFO words of `{channel}`.  The constants below describe a complete window only, one that"
    # generate() does not get the Params of the build; the text follows the measured default.
    if layout.clears and Params().set_resets_bit_count:
        clears = ", ".join(where(loc) for loc in layout.clears)
        lines = _wrap(f"{intro} {first}.  So does the window after every {channel}.clear() ({clears}), which "
                      "clears the accumulated bit count with the shift register (P12): a clear() that does not "
                      f"come after a multiple of {_plural(window.samples, 'sample')} drops the samples taken since "
                      "the last word, and the next word still holds a complete window.", " * ", " * ")
    elif layout.clears:
        clears = ", ".join(where(loc) for loc in layout.clears)
        lines = (_wrap(intro, " * ", " * ") + _wrap(first + ";", " *   1. ", " *      ")
                 + _wrap(f"has no {channel}.clear() inside it: every clear() ({clears}) has to come after a "
                         f"multiple of {_plural(window.samples, 'sample')}.", " *   2. ", " *      "))
    else:
        lines = _wrap(f"{intro} {first}.", " * ", " * ")
    top = window.positions[0][0] == max(window.positions[0])
    blocking = ("A word completed while the IFIFO is full waits in the shift register, and the next sample "
                "waits until it is queued." if image.config.icr["IBLOCK"] else
                "The IFIFO does not block: a word completed while it is full waits in the shift register, and "
                "the next sample drops it unless the IFIFO has room by then.")
    lines += _wrap("A word does not tell whether its window was complete: do not unpack any other word with these "
                   "constants.  Bits outside the mask are unspecified.  Pin 0 of a sample is its "
                   f"{'highest' if top else 'lowest'} bit.  {blocking}", " * ", " * ")
    return ["/*"] + lines + [" */"]


def _either(counts: Sequence[int]) -> str:
    """``8``, ``1 or 4``, ``1, 2 or 4``."""
    texts = [str(count) for count in counts]
    return texts[0] if len(texts) == 1 else f"{', '.join(texts[:-1])} or {texts[-1]}"


def _shift_out_comment(image: Image, channel: ir.ShiftOut, load: str) -> List[str]:
    """How the output shift of ``channel`` takes OFIFO words apart.

    The bit order is that of ``OCRx.ORSH`` (SVD), the pop that of ``OCRx.OLIMIT`` and ``OCRx.OSHIFT`` as
    the machine model reads them (:meth:`ptmc.machine.env.Timeline.transfer`).
    """
    name = _identifier(channel.name, "shift channel", channel.loc)
    ocr = image.config.ocr
    if not ocr["OAUTO"]:
        if ocr["OBLOCK"]:
            blocking = f"While the OFIFO is empty, a read of {name}.fifo waits for a word."
        else:
            blocking = f"The OFIFO does not block: what a read of {name}.fifo gives while it is empty is not defined."
        text = (f"OFIFO words of `{name}`.  The program shifts nothing out through {name}.emit(), so no word "
                f"goes to X by itself: the words are for the program to read through {name}.fifo.  {blocking}")
        return ["/*"] + _wrap(text, " * ", " * ") + [" */"]
    right = bool(ocr["ORSH"])
    # OLIMIT holds 32 as 0 (SVD)
    every = ocr["OLIMIT"] or 32
    widths = sorted({ins.iocnt.bits for ins in map(isa.decode, image.every_word)
                     if isinstance(ins, isa.Io) and ins.iocnt.dir is isa.ShiftDir.PUSH and ins.iocnt.bits})
    if right:
        order = "Shift right: bit k of X goes to pin k of the group, so the lowest bits of a word go out first."
    else:
        order = ("Shift left: bit 31 - k of X goes to pin k of the group, so the highest bits of a word go out "
                 "first.")
    moved = f", moved {ocr['OSHIFT']} bits {'right' if right else 'left'}" if ocr["OSHIFT"] else ""
    pop = (f"Every {_plural(every, 'bit')} shifted out, the next OFIFO word is loaded into X{moved}: as soon "
           "as the last bit is out, or as soon as the word is written if the OFIFO is empty then.  The core "
           f"reset that ends {load}() leaves no bit in X, so the first word written goes to X at once (P18, "
           "P20).")
    emits = f"Each {name}.emit() shifts out {_either(widths)} {'bit' if widths == [1] else 'bits'}."
    if ocr["OBLOCK"]:
        blocking = "While no bit is left in X, an emit() waits for the next word."
    else:
        blocking = ("The OFIFO does not block: write each word before the bits of the one before have gone "
                    "out.  What an emit() with no bit left in X sends is not defined.")
    text = f"OFIFO words of `{name}`.  {order}  {pop}  {emits}  {blocking}"
    return ["/*"] + _wrap(text, " * ", " * ") + [" */"]


def _brief(unit: ir.Unit) -> List[str]:
    return _wrap(f"Generated by ptmc from {_check_file(unit.proc.loc.file)}: instance `{unit.instance.name}` of "
                 f"proc `{unit.proc.name}`.  Do not edit.", " * @brief ", " *        ")


# ---- the C files --------------------------------------------------------------


def header(unit: ir.Unit, image: Image, stem: str, variables: Sequence[Placed] = ()) -> str:
    """Text of ``<stem>.ptm.h``.

    :param variables: see :func:`_exports`
    :raises PtmcError: see :func:`generate`.
    """
    names = _exports(unit, image, stem, variables)
    if image.ram:
        about = (f"The handle has to come from a successful HAL_PTM_CoreInit().  The program runs from a buffer in "
                 f"HPSYS RAM ({image.placement.why}).  HAL_PTM_CoreStop() stops the core, the words are copied "
                 "into the buffer, HAL_PTM_CoreLoadCode() writes the words of the TCM with the address of the "
                 "buffer, HAL_PTM_CoreConfig() and HAL_PTM_CoreConfigIo() write CCR, ICR and OCR, then "
                 "HAL_PTM_CoreReset() resets the core with that configuration, so loading a running instance "
                 "again is safe.  Elsewhere, stop the core with HAL_PTM_CoreStop() before HAL_PTM_CoreReset() or "
                 "HAL_PTM_CoreDeInit(): a core reset while it fetches from RAM can leave the PTM unable to fetch "
                 "from RAM until the module is reset.")
    else:
        about = ("The handle has to come from a successful HAL_PTM_CoreInit().  HAL_PTM_CoreLoadCode(), "
                 "HAL_PTM_CoreConfig() and HAL_PTM_CoreConfigIo() write the words, CCR, ICR and OCR, then "
                 "HAL_PTM_CoreReset() resets the core with that configuration.")
    if names.regs:
        about += "  Write the pub variables after the load and before the start."
    if names.out is not None:
        about += (f"  The load does not touch the output enable of the channels of {names.out.name}.  The "
                  "program turns it on for a channel when it first drives that channel; to drive a channel "
                  "before that, turn it on with HAL_PTM_SetOutputEnable().")
    if image.core is None:
        param = " * @param  hcore Core handle"
        failed = "when hcore is NULL"
    else:
        param = f" * @param  hcore Core handle of core {image.core}"
        failed = f"when hcore is NULL or its core is not {image.core}"
    if image.ram:
        failed += ", or when the buffer is not in HPSYS RAM and nothing is loaded"
    retval = _wrap(f"HAL_OK when the program is loaded; HAL_ERROR {failed}; otherwise the status of the first HAL "
                   "call that fails", " * @retval ", " *         ")
    window = []
    if names.window:
        window = [""] + _window_comment(image, names.load) + [str(define) for define in names.window]
    shift_out = next((param for param in unit.proc.params if isinstance(param, ir.ShiftOut)), None)
    if shift_out is not None:
        window += [""] + _shift_out_comment(image, shift_out, names.load)
    lines = [
        "/**", f" * @file {stem}.ptm.h", *_brief(unit), " */", "",
        f"#ifndef {names.guard}", f"#define {names.guard}", "", '#include "bf0_hal.h"', "",
        "#ifdef __cplusplus", 'extern "C" {', "#endif", "",
        str(names.core), str(names.words), *([] if names.ram is None else [str(names.ram)]),
        *(str(define) for define in names.regs),
        *([] if names.out is None else [str(names.out)]),
        *window,
        "",
        "/**",
        *_wrap(f"Load instance `{unit.instance.name}` into the core of a handle and leave the core in reset.",
               " * @brief  ", " *         "),
        " *",
        *_wrap(about, " * ", " * "),
        " *",
        param,
        *retval,
        " */",
        f"HAL_StatusTypeDef {names.load}(PTM_CoreHandleTypeDef *hcore);",
        "",
        "#ifdef __cplusplus", "}", "#endif", "",
        f"#endif /* {names.guard} */", "",
    ]
    return "\n".join(lines)


def _member_values(fields: Mapping[str, int], members: Sequence[Tuple[str, str]]) -> List[Tuple[str, int]]:
    if set(fields) != {field for _member, field in members}:
        raise InternalError(f"the configuration holds {sorted(fields)}, the HAL structs take "
                            f"{[field for _member, field in members]}")
    return [(member, fields[field]) for member, field in members]


def _initializer(type_name: str, var: str, brief: str, members: List[Tuple[str, int]]) -> List[str]:
    width = max(len(member) for member, _value in members)
    return [f"/** {brief} */", f"static const {type_name} {var} =", "{"] + [
        f"    .{member:<{width}} = {value}U," for member, value in members] + ["};", ""]


def _instruction(image: Image, address: int, word: int) -> str:
    """The disassembly of a word of the TCM; a half the load fills in shows the word of the buffer it names."""
    patch = next((each for each in image.patches if each.address == address), None)
    text = disasm.disassemble(word)
    if patch is None:
        return text
    return text.rsplit("=", 1)[0] + "= " + ("<ram>" if patch.target == 0 else f"<ram+{patch.target}>")


def _code(words: Sequence[int], texts: Sequence[str], origins: Sequence[Origin]) -> List[str]:
    width = max(len(text) for text in texts)
    digits = len(str(len(words) - 1))
    return [f"    0x{word:08X}U, /* {address:>{digits}}: {text:<{width}}  {where(origin.loc)} */"
            for address, (word, text, origin) in enumerate(zip(words, texts, origins))]


def _fill(patch: Patch) -> str:
    """The statement of the load function that fills in ``patch``."""
    half = ">> 16" if patch.high else "& 0xFFFFU"
    return f"    code[{patch.address}] |= (ram + {4 * patch.target}U) {half};"


def source(unit: ir.Unit, image: Image, stem: str) -> str:
    """Text of ``<stem>.ptm.c``, which includes ``<stem>.ptm.h``.

    :raises PtmcError: see :func:`generate`.
    """
    names = _exports(unit, image, stem)
    texts = [_instruction(image, address, word) for address, word in enumerate(image.words)]
    code = _code(image.words, texts, image.origins)
    core_cfg = _member_values(image.config.ccr, CORE_CFG_MEMBERS)
    io_cfg = _member_values({**image.config.icr, **image.config.ocr}, IO_CFG_MEMBERS)
    check = ["    if (hcore == NULL)", "    {", "        return HAL_ERROR;", "    }"]
    if image.core is not None:
        check += ["", f"    if (hcore->core != {names.core.name})", "    {", "        return HAL_ERROR;", "    }"]
    body = []

    def call(text: str) -> List[str]:
        return ["", f"    status = {text};", "    if (status != HAL_OK)", "    {", "        return status;", "    }"]

    ram: List[str] = []
    decls = ["    HAL_StatusTypeDef status;"]
    loaded = "s_code"
    if image.ram:
        ram_texts = [disasm.disassemble(word) for word in image.ram]
        ram = ["/** Instruction words of the buffer in RAM, from its word 0. */",
               f"static const uint32_t s_ram_code[{names.ram.name}] =", "{",
               *_code(image.ram, ram_texts, image.ram_origins), "};", "",
               "/** The buffer the core fetches the program from: it has to be in HPSYS RAM. */",
               f"static uint32_t s_ram[{names.ram.name}];", ""]
        decls += [f"    uint32_t code[{names.words.name}];", "    uint32_t ram;", "    uint32_t i;"]
        loaded = "code"
        body += call("HAL_PTM_CoreStop(hcore)")
        body += ["", "    ram = (uint32_t)(uintptr_t)s_ram;",
                 "    if ((ram < HPSYS_RAM0_BASE) || (ram > (HPSYS_RAM_END + 1U - (uint32_t)sizeof(s_ram))))",
                 "    {", "        return HAL_ERROR;", "    }", "",
                 f"    for (i = 0U; i < {names.ram.name}; i++)", "    {", "        s_ram[i] = s_ram_code[i];", "    }",
                 "    __DSB();", "",
                 f"    for (i = 0U; i < {names.words.name}; i++)", "    {", "        code[i] = s_code[i];", "    }",
                 *(_fill(patch) for patch in image.patches)]
    for text in (f"HAL_PTM_CoreLoadCode(hcore, {loaded}, {names.words.name})", "HAL_PTM_CoreConfig(hcore, &s_core_cfg)",
                 "HAL_PTM_CoreConfigIo(hcore, &s_io_cfg)"):
        body += call(text)
    tcm = ("/** Instruction words, from address 0 of the TCM window of the core. */" if not image.ram else
           "/** Instruction words, from address 0 of the TCM window of the core; the load fills in <ram>. */")
    lines = [
        "/**", f" * @file {stem}.ptm.c", *_brief(unit), " */", "",
        '#include "bf0_hal.h"', "", "#if defined(HAL_PTM_MODULE_ENABLED)", "", f'#include "{stem}.ptm.h"', "",
        *ram,
        tcm,
        f"static const uint32_t s_code[{names.words.name}] =", "{", *code, "};", "",
        *_initializer("PTM_CoreCfgTypeDef", "s_core_cfg", "CCR of the core.", core_cfg),
        *_initializer("PTM_IoFifoInitTypeDef", "s_io_cfg", "ICR and OCR of the core.", io_cfg),
        f"HAL_StatusTypeDef {names.load}(PTM_CoreHandleTypeDef *hcore)", "{", *decls, "",
        *check, *body, "", "    return HAL_PTM_CoreReset(hcore);", "}", "",
        "#endif /* HAL_PTM_MODULE_ENABLED */", "",
    ]
    return "\n".join(lines)


# ---- the listing --------------------------------------------------------------


def _path_summary(side: str, fields: Mapping[str, int], channel: Optional[ir.Param]) -> str:
    """The line of the listing header for the input (``side`` "I") or the output ("O") path."""
    fifo, base = f"{side}FIFO", f"{side}BASE"
    name = channel.name if channel is not None else ("input" if side == "I" else "output")
    if not fields[fifo]:
        return f"; {name}: {fifo} off, {base}={fields[base]}"
    move = "push" if side == "I" else "pop"
    # ILIMIT / OLIMIT hold 32 as 0 (SVD)
    auto = f"auto {move} every {fields[side + 'LIMIT'] or 32} bits" if fields[side + "AUTO"] else f"no auto {move}"
    return (f"; {name}: {fifo} on, shift {'right' if fields[side + 'RSH'] else 'left'}, {auto}, extra shift "
            f"{fields[side + 'SHIFT']}, {'blocking' if fields[side + 'BLOCK'] else 'non blocking'}, "
            f"{base}={fields[base]}")


def _gap(image: Image, origin: Origin) -> str:
    """The gap of the action of a word (:attr:`ptmc.kernel.timing.Timing.gaps`); empty for any other word."""
    if image.timing is None:
        return ""
    gap = image.timing.gaps.get((origin.path, origin.role))
    return "" if gap is None else gap.record()


def _rounds(unit: ir.Unit, image: Image) -> List[str]:
    """The lines of the listing header that give the cycles of a round of each forever loop, in source order."""
    if image.timing is None:
        return []
    return [f"; loop at {where(stmt.loc)}: a round takes {image.timing.rounds[path].record()} cycles"
            for path, stmt in ir.walk(unit.proc.body) if path in image.timing.rounds]


def _line_text(sources: Mapping[str, str], loc: Loc) -> str:
    file, line, _col = loc.origin
    if file not in sources:
        return ""
    lines = sources[file].split("\n")
    if not 1 <= line <= len(lines):
        raise ValueError(f"{file} has {len(lines)} lines, a word comes from line {line}")
    return lines[line - 1].strip()


def _variables(placed: Sequence[Placed], entry: Optional[Reg] = None) -> List[str]:
    """The line of the listing header that gives the register of every variable, none when there is none.

    ``; variables: rounds = Y (pub), st = X; borrowed: X (pacer.ptm:9)``: the variables in the order they
    are declared, then the registers statements borrow, each with its statement, then the entry register
    of a proc in RAM.  A variable that is never used has no register and is left out.  The copies an
    expansion makes of one variable (``st#1``, ``st#2``) are written once as ``st`` when they all have
    the same register, else each with its own name; a borrow repeated by an expansion is written once.
    """
    used = [each for each in placed if not each.variable.borrowed and each.place is not None]
    regs: Dict[str, Set[Tuple[str, bool]]] = {}
    for each in used:
        regs.setdefault(_source_name(each.variable.name), set()).add((each.place.name, each.variable.pub))
    named: List[str] = []
    for each in used:
        base = _source_name(each.variable.name)
        name = base if len(regs[base]) == 1 else each.variable.name
        text = f"{name} = {each.place.name}{' (pub)' if each.variable.pub else ''}"
        if text not in named:
            named.append(text)
    borrowed: List[str] = []
    for each in placed:
        if each.variable.borrowed and each.place is not None:
            text = f"{each.place.name} ({where(each.variable.loc)})"
            if text not in borrowed:
                borrowed.append(text)
    parts = ([f"variables: {', '.join(named)}"] if named else []) + (
        [f"borrowed: {', '.join(borrowed)}"] if borrowed else []) + (
        [f"the entry uses {entry.name}"] if entry is not None else [])
    return [f"; {'; '.join(parts)}"] if parts else []


def _source_name(name: str) -> str:
    """``st`` for ``st#2``, the name an expansion gave a copy of a variable."""
    return name.split("#", 1)[0]


#: What the listing shows for a word a proc in RAM has for its place.
_PLACE_TEXT = {Role.ENTRY: "(entry)", Role.ENTER: "(into the TCM)", Role.RETURN: "(back to RAM)",
               Role.LEAVE: "(to the end)"}


def _row_text(image: Image, origin: Origin, sources: Mapping[str, str]) -> str:
    if origin.role is Role.END and image.ram:
        return "(end: the loop wraps here)" if image.config.ccr["REP"] else "(end: the task ends here)"
    if origin.role is Role.END:
        return "end marker"
    if origin.role in _PLACE_TEXT:
        return _PLACE_TEXT[origin.role]
    return _line_text(sources, origin.loc)


def _placed(image: Image) -> str:
    """``4 words in TCM (entry 3, end 1), 43 words in RAM`` for the first line of the listing."""
    where = image.placement
    parts = [f"entry {placing.ENTRY_WORDS}"] + [f"fragment {fragment.words + placing.ENTRY_WORDS}"
                                                   for fragment in where.fragments]
    if where.end:
        parts.append("end 1")
    return (f"{_plural(len(image.words), 'word')} in TCM ({', '.join(parts)}), "
            f"{_plural(len(image.ram), 'word')} in RAM")


def listing(unit: ir.Unit, image: Image, sources: Optional[Mapping[str, str]] = None,
            variables: Sequence[Placed] = ()) -> str:
    """Text of ``<stem>.ptm.lst``: a header, then one line per word.

    The header gives the configuration, the registers of the variables and the cycles of a round of
    each forever loop; a word gives its address, the word, its disassembly, where it comes from and,
    for an action, its gap.

    :param sources: text of the source files by the names positions give them; a word shows the line
        it comes from when its file is here.
    :param variables: the registers :func:`ptmc.frontend.lower` gave the variables, for the second line of
        the header (:func:`_variables`)
    """
    _same(unit, image)
    config = image.config
    params = unit.proc.params
    on = "any core" if image.core is None else f"core {image.core}"
    size = _placed(image) if image.ram else f"{_plural(len(image.words), 'word')} in TCM"
    head = [
        f"; {image.proc} as `{image.name}` on {on}: {size}, PSC={config.ccr['PSC']}, "
        f"REP={config.ccr['REP']}, END0={config.ccr['END0']}, END1={config.ccr['END1']}",
        *([f"; placed in RAM: {image.placement.why}"] if image.ram else []),
        *_variables(variables, image.entry),
        *_rounds(unit, image),
        _path_summary("I", config.icr, next((param for param in params if isinstance(param, ir.ShiftIn)), None)),
        _path_summary("O", config.ocr, next((param for param in params if isinstance(param, ir.ShiftOut)), None)),
        f"; CCR=0x{config.ccr_value:08X}, ICR=0x{config.icr_value:08X}, OCR=0x{config.ocr_value:08X}",
    ]
    if image.ram:
        rows = [("seg", "addr", "word", "instruction", "source", "", "gap")]
        for address, (word, origin) in enumerate(zip(image.words, image.origins)):
            rows.append(("tcm", f"{address:4d}", f"{word:08X}", _instruction(image, address, word),
                         where(origin.loc), _row_text(image, origin, sources or {}), _gap(image, origin)))
        for address, (word, origin) in enumerate(zip(image.ram, image.ram_origins)):
            rows.append(("ram", f"{address:4d}", f"{word:08X}", disasm.disassemble(word), where(origin.loc),
                         _row_text(image, origin, sources or {}), _gap(image, origin)))
    else:
        rows = [("addr", "word", "instruction", "source", "", "gap")]
        for address, (word, origin) in enumerate(zip(image.words, image.origins)):
            rows.append((f"{address:4d}", f"{word:08X}", disasm.disassemble(word), where(origin.loc),
                         _row_text(image, origin, sources or {}), _gap(image, origin)))
    widths = [max(len(row[column]) for row in rows) for column in range(len(rows[0]) - 1)] + [0]
    body = ["  ".join(cell.ljust(width) for cell, width in zip(row, widths)).rstrip() for row in rows]
    return "\n".join(head + body) + "\n"


def generate(unit: ir.Unit, image: Image, stem: str, sources: Optional[Mapping[str, str]] = None,
             variables: Sequence[Placed] = ()) -> Dict[str, str]:
    """The three generated files of ``unit``, by file name: ``<stem>.ptm.c``, ``.h`` and ``.lst``.

    :param image: what :func:`ptmc.pipeline.build` made of ``unit``
    :param stem: the name the files start with, ``cam`` for ``cam.ptm.c``
    :param sources: see :func:`listing`
    :param variables: see :func:`listing`
    :raises PtmcError: a name of the unit is no C identifier (E1001), a ``pub let`` sits in half a
        register (E1002), or two names of the C side are one once upper case (E1003).
    :raises ValueError: ``stem`` is no file name, the image is not one of ``unit``, or a position
        names a file the generated files cannot show.
    """
    if not STEM.fullmatch(stem):
        raise ValueError(f"{stem!r} cannot start the name of a generated file")
    return {
        f"{stem}.ptm.c": source(unit, image, stem),
        f"{stem}.ptm.h": header(unit, image, stem, variables),
        f"{stem}.ptm.lst": listing(unit, image, sources, variables),
    }
