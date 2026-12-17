# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Rebuild the SDK instruction arrays as kernel IR and read the original HAL or register settings.

The delta of each program lists the permitted differences in configuration.
"""

from __future__ import annotations

import os
import re
import sys
from dataclasses import dataclass
from dataclasses import field
from typing import Dict
from typing import List
from typing import Mapping
from typing import Optional
from typing import Tuple

import ptmc_kernel as k
import ptmc_programs
import ptmc_sources

sys.path.insert(0, os.path.join(ptmc_sources.ROOT, "tools"))

from ptmc.diag import CallSite  # noqa: E402
from ptmc.kernel import ir  # noqa: E402
from ptmc.kernel import rules  # noqa: E402
from ptmc.machine.isa import Cond  # noqa: E402
from ptmc.machine.isa import Op  # noqa: E402
from ptmc.machine.isa import Reg  # noqa: E402

IDENTICAL = "identical"
CONFIG_DELTA = "config-delta"


@dataclass(frozen=True)
class Program:
    name: str
    #: Source that holds the array, relative to the SDK root.
    source: str
    array: str
    unit: ir.Unit
    #: How the proc ends, which says where an end marker of the array comes from.
    ending: rules.Ending
    expect: str = IDENTICAL
    #: Field -> (derived, hand written), for every field that differs.
    delta: Mapping[str, Tuple[int, int]] = field(default_factory=dict)


# ---- the programs -------------------------------------------------------------


def _cam(line: int, col: int = 1, *calls: CallSite):
    return k.at(line, col, *calls, file="cam.ptm")


def _edge(pin: str, first: int, callee: str, lines: Tuple[int, int], call: CallSite, bind: Optional[str] = None):
    """The two waits of ``rise`` / ``fall`` of cam.ptm, inlined at ``call``."""
    return (
        k.wait(pin, first, loc=_cam(lines[0], 5, call)),
        k.wait(pin, 1 - first, bind=bind, loc=_cam(lines[1], 5, call)),
    )


def dvp() -> ir.Unit:
    """Reference kernel IR with source locations in cam.ptm."""
    fall = _edge("vsync", 1, "fall", (7, 8), CallSite("cam.ptm", 17, 9, "fall"))
    rise = _edge("pclk", 0, "rise", (2, 3), CallSite("cam.ptm", 19, 21, "rise"), bind="t")
    body = (
        k.reg("frames", Reg.X, pub=True, loc=_cam(14, 5)),
        k.loop(
            k.tick(k.clear("rx", _cam(16, 9)), loc=_cam(16, 9)),
            *fall,
            k.loop(
                *rise,
                k.if_(k.level("vsync", 1, _cam(20, 16)), [k.brk(_cam(20, 29))], loc=_cam(20, 13)),
                k.if_(k.level("hsync", 0, _cam(21, 16)), [k.cont(_cam(21, 29))], loc=_cam(21, 13)),
                k.static_assert("t", 3, loc=_cam(22, 13)),
                k.tick(k.sample("d", "rx", _cam(23, 13)), loc=_cam(23, 13)),
                loc=_cam(18, 9),
            ),
            k.tick(k.add("frames", 1, _cam(25, 9)), loc=_cam(25, 9)),
            loc=_cam(15, 5),
        ),
    )
    params = (
        k.in_("d", 8, _cam(11, 11)), k.in_("pclk", 1, _cam(11, 21)), k.in_("hsync", 1, _cam(11, 34)),
        k.in_("vsync", 1, _cam(11, 48)), k.shift_in("rx", right=True, push_every=32, block=False, loc=_cam(12, 11)),
    )
    made = k.proc(*body, params=params, name="dvp8", loc=_cam(11, 1), end=_cam(27, 1))
    bind = {"d": range(8), "pclk": 8, "hsync": 9, "vsync": 10}
    return ir.Unit(made, k.instance(made, bind, core=1, name="cam", loc=_cam(29, 1)))


def _straight() -> ir.Unit:
    return k.unit(
        k.reg("x", Reg.X), k.reg("y", Reg.Y),
        k.tick(k.assign("x", 0x1234)),
        k.tick(k.update("y", "x", Op.ADD, 1)),
        name="straight")


def _counting() -> ir.Unit:
    return k.unit(
        k.reg("n", Reg.B), k.reg("x", Reg.X, pub=True),
        k.tick(k.assign("n", 5)),
        k.loop(k.tick(k.add("x", 3)), while_=k.compare("n", Cond.NEQDEC, k.ZERO)),
        name="counting")


def _delay() -> ir.Unit:
    return k.unit(k.loop(k.idle(101)), name="delay")


def _sample() -> ir.Unit:
    return k.unit(
        k.tick(k.sample("d", "rx")),
        params=[k.in_("d", 8), k.shift_in("rx", right=True, push_every=8)], name="sample")


def _master() -> ir.Unit:
    return k.unit(
        k.reg("x", Reg.X),
        k.tick(k.assign("x", 0x22)),
        k.wait(ir.EventRef("helper"), 1),
        k.idle(1),
        params=[k.event("helper")], bind={"helper": 1}, core=0, name="master")


def _helper() -> ir.Unit:
    return k.unit(
        k.reg("x", Reg.X), k.reg("y", Reg.Y, pub=True),
        k.loop(
            k.tick(k.set_events("helper")),
            k.tick(k.assign("x", 1)),
            k.tick(k.add("y", 1)),
        ),
        params=[k.event("helper")], bind={"helper": 1}, core=1, name="helper")


def _fault() -> ir.Unit:
    # PTM_LDM(PTM_X, 0xDEADBEEFU): the macro keeps bits 30..2 of the address, which is this one
    return k.unit(k.reg("x", Reg.X), k.tick(k.load("x", 0x5EADBEEC)), name="fault")


def _recovery() -> ir.Unit:
    return k.unit(k.reg("x", Reg.X), k.tick(k.assign("x", 0x22)), name="recovery")


def _doc_counting() -> ir.Unit:
    return k.unit(
        k.reg("x", Reg.X, pub=True),
        k.tick(k.assign("x", 0)),
        k.loop(k.tick(k.add("x", 1))),
        psc=255, name="doc_counting")


CORPUS: Tuple[Program, ...] = (
    # drv_dcmi.c:91-102, CCR1 and ICR1 at 109-116
    Program("DVP capture", ptmc_programs.DCMI_C, "core_code", dvp(), rules.Ending.WRAP),
    # ptm_macro/src/main.c:44-48, cfg at 63-66
    Program("straight line", ptmc_programs.PTM_MACRO_C, "program_straight", _straight(), rules.Ending.LAST),
    # ptm_macro/src/main.c:110-116, cfg at 131-134; the PTM_WAIT(0, 0, 0) of the array is the end marker
    Program("counting loop", ptmc_programs.PTM_MACRO_C, "program_loop", _counting(), rules.Ending.MARKER),
    # ptm_io/src/main.c:107-111, io at 133-135 and cfg at 138-141.  The array loops through its own
    # JMP, so the proc has no end address; its author also restarts it through END0 and REP, and
    # enables the OFIFO the CPU side of the example fills.
    Program("delay loop", ptmc_programs.PTM_IO_C, "program_loop", _delay(), rules.Ending.NEVER, CONFIG_DELTA,
            {"REP": (0, 255), "END0": (0, 1), "OFIFO": (0, 1)}),
    # ptm_io/src/main.c:195-199, io at 226-230 and cfg at 233-236
    Program("sample", ptmc_programs.PTM_IO_C, "program_sample", _sample(), rules.Ending.MARKER),
    # ptm_multi/src/main.c:50-55, cfg at 152-155; the end marker is written out, as the wait before it
    # would otherwise end the proc
    Program("master", ptmc_programs.PTM_MULTI_C, "program_master", _master(), rules.Ending.LAST),
    # ptm_multi/src/main.c:60-65, cfg at 152-159
    Program("helper", ptmc_programs.PTM_MULTI_C, "program_helper", _helper(), rules.Ending.WRAP),
    # ptm_multi/src/main.c:73-77, cfg at 224-227
    Program("fault", ptmc_programs.PTM_MULTI_C, "program_fault", _fault(), rules.Ending.MARKER),
    # ptm_multi/src/main.c:80-84, cfg at 224-227 and 260
    Program("recovery", ptmc_programs.PTM_MULTI_C, "program_ok", _recovery(), rules.Ending.MARKER),
    # docs/source/zh_CN/hal/ptm.md:42-47, cfg at 70-73
    Program("document counting", ptmc_programs.PTM_MD, "ptm_code", _doc_counting(), rules.Ending.NEVER),
)


# ---- the configuration written by hand ----------------------------------------

CCR_FIELDS = ("PSC", "REP", "END0", "END1")
ICR_FIELDS = ("IFIFO", "IAUTO", "IRSH", "IBLOCK", "IBASE", "ISHIFT", "ILIMIT")
OCR_FIELDS = ("OFIFO", "OAUTO", "ORSH", "OBLOCK", "OBASE", "OSHIFT", "OLIMIT")


@dataclass(frozen=True)
class Hand:
    """What a source configures for the core it loads a program into."""

    core: Optional[int]
    #: Value of every field of CCR, ICR and OCR.
    fields: Dict[str, int]
    #: Field -> line of the source that writes it; a field the source does not write is 0 and has no line.
    lines: Dict[str, int]


_COMMENT = re.compile(r"/\*.*?\*/|//[^\n]*", re.S)


def _code(source: str) -> str:
    """Text of a source with every comment blanked, so that an offset still gives its line."""
    text = ptmc_sources.read_text(os.path.join(ptmc_sources.ROOT, source))
    return _COMMENT.sub(lambda comment: re.sub(r"[^\n]", " ", comment.group()), text)


def _line(text: str, offset: int) -> int:
    return text.count("\n", 0, offset) + 1


def _hand(core: Optional[int], written: Mapping[str, Tuple[int, int]]) -> Hand:
    fields = dict.fromkeys(CCR_FIELDS + ICR_FIELDS + OCR_FIELDS, 0)
    unknown = sorted(set(written) - set(fields))
    if unknown:
        raise ValueError(f"{unknown} are no configuration fields")
    fields.update({name: value for name, (value, _line_number) in written.items()})
    return Hand(core, fields, {name: line for name, (_value, line) in written.items()})


_HAL = re.compile(
    r"\bPTM_(?:CoreCfg|IoFifoInit)TypeDef\s+(?P<declared>\w+)\s*=\s*\{\s*0\s*\}\s*;"
    r"|\b(?P<var>\w+)\.(?P<member>\w+)\s*=\s*(?P<value>\w+)\s*;"
    r"|\bHAL_PTM_(?P<call>CoreInit|CoreConfigIo|CoreConfig|CoreLoadCode|CoreStart_IT|CoreStartMask|CoreStart)"
    r"\s*\(\s*&?(?P<first>\w+)\s*(?:,\s*&?(?P<second>\w+))?"
)


def _hal_configs(source: str) -> Dict[str, Hand]:
    """Array -> configuration of the core it is loaded into, for a source that uses the HAL.

    The statements are followed in the order they are written, which is the
    order they run in for the straight line functions of the examples:

    * a ``PTM_CoreCfgTypeDef`` / ``PTM_IoFifoInitTypeDef`` variable starts
      as ``{0}`` and collects the members assigned to it;
    * ``HAL_PTM_CoreInit()`` clears what the handle holds
      (drivers/hal/bf0_hal_ptm.c: ``memset`` of ``Init`` and ``IoInit``, then
      the reset of the core), ``HAL_PTM_CoreConfig()`` and
      ``HAL_PTM_CoreConfigIo()`` give it the variable as it is then;
    * the configuration of an array is what its handle holds from
      ``HAL_PTM_CoreLoadCode()`` to the start of the core.

    A member is the register field of the same name, ``ififo_en`` and
    ``ofifo_en`` being ``IFIFO`` and ``OFIFO`` (``PTM_PackICR()``,
    ``PTM_PackOCR()``).
    """
    text = _code(source)
    structs: Dict[str, Dict[str, Tuple[int, int]]] = {}
    cores: Dict[str, Optional[int]] = {}
    #: handle -> [loaded array, CCR members, ICR and OCR members]
    handles: Dict[str, List] = {}
    found: Dict[str, Hand] = {}

    def record(handle: str) -> None:
        array, cfg, io = handles[handle]
        if array is not None:
            found[array] = _hand(cores.get(handle), {**cfg, **io})

    for match in _HAL.finditer(text):
        line = _line(text, match.start())
        if match.group("declared"):
            structs[match.group("declared")] = {}
        elif match.group("var"):
            var, member = match.group("var"), match.group("member")
            if var in structs:
                name = member.upper().replace("_EN", "")
                structs[var][name] = (ptmc_sources.c_int(match.group("value")), line)
            elif member == "core":
                try:
                    cores[var] = ptmc_sources.c_int(match.group("value"))
                except ValueError:  # PTM_CORE_ANY
                    cores[var] = None
        else:
            call, handle = match.group("call"), match.group("first")
            if call == "CoreInit":
                handles[handle] = [None, {}, {}]
            elif call == "CoreStartMask":
                for state in handles.values():
                    state[0] = None
            elif handle in handles:
                state = handles[handle]
                if call == "CoreConfig":
                    state[1] = dict(structs[match.group("second")])
                elif call == "CoreConfigIo":
                    state[2] = dict(structs[match.group("second")])
                elif call == "CoreLoadCode":
                    state[0] = match.group("second")
                else:
                    state[0] = None
                record(handle)
    return found


_WRITE = re.compile(r"\bhwp_ptm1->(?P<register>CCR|ICR|OCR)(?P<core>\d)\s*=(?P<value>[^;]*);")
_TERM = re.compile(r"^\(\s*(?P<value>.+?)\s*<<\s*PTM_(?P<register>CCR|ICR|OCR)(?P<core>\d)_(?P<field>\w+)_Pos\s*\)$")
_LAST_WORD = re.compile(r"^\(\s*sizeof\s*\(\s*(\w+)\s*\)\s*/\s*4\s*-\s*1\s*\)$")


def _register_configs(source: str, array: str, words: int) -> Hand:
    """Configuration of the core ``array`` is copied to, for a source that writes the registers itself.

    The core is the one of the ``memcpy(PTM1_COREn_TCM, array, ...)``; a
    register is ``(value << PTM_<register><n>_<field>_Pos) | ...``, where a
    value can be ``sizeof(array) / 4 - 1``, the address of the last of the
    ``words`` words.  A register the source leaves alone is 0 after the
    ``CER.RSTn`` it starts with.
    """
    text = _code(source)
    copies = re.findall(r"\bmemcpy\s*\(\s*PTM1_CORE(\d)_TCM\s*,\s*" + re.escape(array) + r"\s*,", text)
    if len(copies) != 1:
        raise ValueError(f"{source}: expected one memcpy of {array} into a TCM window, found {len(copies)}")
    core = int(copies[0])
    written: Dict[str, Tuple[int, int]] = {}
    for write in _WRITE.finditer(text):
        if int(write.group("core")) != core:
            continue
        offset = write.start("value")
        for term_text in write.group("value").split("|"):
            term = _TERM.match(term_text.strip())
            if term is None or (term.group("register"), term.group("core")) != (write.group("register"), str(core)):
                raise ValueError(f"{source}: {term_text.strip()!r} is not a field of {write.group('register')}{core}")
            last = _LAST_WORD.match(term.group("value"))
            if last is not None and last.group(1) == array:
                value = words - 1
            else:
                value = ptmc_sources.c_int(term.group("value"))
            indent = len(term_text) - len(term_text.lstrip())
            written[term.group("field")] = (value, _line(text, offset + indent))
            offset += len(term_text) + 1
    return _hand(core, written)


def hand_config(program: Program, words: int) -> Hand:
    """The configuration the tree holds for ``program``, whose array has ``words`` words."""
    if program.source == ptmc_programs.DCMI_C:
        return _register_configs(program.source, program.array, words)
    found = _hal_configs(program.source)
    if program.array not in found:
        raise ValueError(f"{program.source}: no HAL_PTM_CoreLoadCode() of {program.array}")
    return found[program.array]
