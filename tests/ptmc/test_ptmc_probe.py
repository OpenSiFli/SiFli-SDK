#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Compare PTM model readings with the probe's console assertions.

The host simulates CPU actions and reads the probe programs and configuration
from the example. Clock, pin and bus observations outside the model stay on
the board. Memory and instruction fetch durations use the board readings.
"""

from __future__ import annotations

import ast
import dataclasses
import os
import re
import sys
import unittest
from typing import Callable
from typing import Dict
from typing import List
from typing import Optional
from typing import Sequence
from typing import Tuple

HERE = os.path.dirname(os.path.realpath(__file__))
ROOT = os.path.realpath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "tools"))
sys.path.insert(0, HERE)

import ptmc_macros  # noqa: E402
import ptmc_sources  # noqa: E402

from ptmc import artifacts  # noqa: E402
from ptmc import driver  # noqa: E402
from ptmc import frontend  # noqa: E402
from ptmc import pipeline  # noqa: E402
from ptmc.kernel import interp as source_interp  # noqa: E402
from ptmc.machine import interp as machine_interp  # noqa: E402
from ptmc.machine.chips import sf32lb57x as chip  # noqa: E402
from ptmc.machine.env import Finished  # noqa: E402
from ptmc.machine.env import NotModelled  # noqa: E402
from ptmc.machine.env import RunResult  # noqa: E402
from ptmc.machine.env import ScriptedEnv  # noqa: E402
from ptmc.machine.env import Timeline  # noqa: E402
from ptmc.machine.env import Unfinished  # noqa: E402
from ptmc.machine.isa import Reg  # noqa: E402
from ptmc.machine.params import Params  # noqa: E402
from ptmc.machine.state import EntryState  # noqa: E402
from ptmc.machine.state import IoConfig  # noqa: E402

EXAMPLE = os.path.join(ROOT, "example", "hal", "ptm", "ptm_lang")
SRC = os.path.join(EXAMPLE, "probe", "src")
TESTCASE = os.path.join(EXAMPLE, "testcase.yaml")
#: The C sources of the probe project.
C_FILES = ("probe_cold.c", "probe_time.c", "probe_value.c", "probe_fifo.c", "probe_ofifo.c",
           "probe_alu.c", "probe_ram.c")

#: Ticks of 1 us: hclk is 240 MHz (record ``C0 clock``) and every probe that waits runs at PSC = 0.
US = 240
#: Ticks a program has to end in.
LIMIT = 100000
#: Ticks a timing loop runs for; the slowest loop (L9) takes 253 ticks a round.
TIMING_LIMIT = 4096
#: Word ``PROBE_MEM_ADDR`` stands for.  The address is known at link time only; the model needs a
#: word that is not an address of the PTM, and does not tell the RAMs apart.
MEM_WORD = 0x20000000
#: P8: an access to HPSYS RAM took 8 hclk cycles at every prescaler, 8 / (PSC + 1) ticks; the timing
#: loops with an LDM or an STM run with those ticks as ``Params.mem_cycles``.
P8_HCLK = 8


# ---- testcase.yaml ------------------------------------------------------------


def records() -> List[str]:
    """The ``record`` patterns of ``ptm_lang.probe``, in order, as the YAML single quoted scalars hold them."""
    text = ptmc_sources.read_text(TESTCASE)
    block = text[text.index("- id: ptm_lang.probe"):]
    block = block[block.index("record:"):]
    found = []
    for line in block.split("\n")[1:]:
        item = re.fullmatch(r"\s*- '(.*)'\s*", line)
        if item is None:
            break
        found.append(item.group(1).replace("''", "'"))
    return found


_HEADING = "a heading of the output, no reading"

#: Records the model is not checked against, and why.
NOT_CHECKED: Dict[str, str] = {
    r'PTM probes: the open points of the machine model, on core 2\b': _HEADING,
    r'\[0\] OFIFO writes to core 3, never started since the chip reset\b': _HEADING,
    r'P20 cold, CoreInit only, OCR not written, 1 word: OEMPTY = 1, OFULL = 0, OUF = 0, X = 0x00000000\b':
        "CoreInit() leaves OCR at its reset value, the OFIFO not enabled; the model does not define a "
        "write to a disabled OFIFO (U3)",
    r'P20 cold, CoreInit only, OCR not written, more words until OFULL: 9, OFULL = 0, OEMPTY = 1\b':
        "CoreInit() leaves OCR at its reset value, the OFIFO not enabled; the model does not define a "
        "write to a disabled OFIFO (U3)",
    r'\[1\] timing: rounds of a loop in a window of hclk cycles\b': _HEADING,
    r'C0 clock: hclk = 240000000 Hz, windows of 1048576 and 4194304 hclk cycles\b':
        "the clock of the board; the model counts ticks of the core clock",
    r'\[2\] values: registers and outputs after one run\b': _HEADING,
    r'P25 shift CH4, high CH5, low CH6, DO = 0x0050, DOE = 0x0000 before: DO = 0x0020, DOE = 0x0070\b':
        "drive.ptm emits with no bit left in X and without OBLOCK, which the model does not define (U5)",
    r'U2 lsl X / lsr Y by 32, both 0x12345678 before: X = 0x00000000, Y = 0x00000000\b':
        "a shift by 32 bits or more, which the model does not define (U2)",
    r'U2 lsl X / lsr Y by 33, both 0x12345678 before: X = 0x00000000, Y = 0x00000000\b':
        "a shift by 32 bits or more, which the model does not define (U2)",
    r'\[3\] FIFOs, bit counts and stalls\b': _HEADING,
    r'P21 input of CH0\.\.7 driven with 0x11, 0x22, 0x33, 0x44: IFIFO word = 0x00000000\b':
        "the levels the pads of the board carry, which an environment gives the model",
    r'P22 steps to the first push, IAUTO = 0 before: 1\b':
        "ICR changes between a stop and a start without a reset; the model counts the bits of a path "
        "only while its automatic transfer is on, so its count after IAUTO = 0 is not the chip's (P22)",
    r'P20 gate word 5, OAUTO = 1, no bit left in X: A = \d+, X = 0x00000005, OEMPTY = 1\b':
        "the automatic pop takes the word into X, and the SET of the next tick pops the emptied OFIFO "
        "without OBLOCK, which the model does not define (U3)",
    r'P16 shift 0 to CH10 and 1 to CH11, high CH10, low CH11: DO = 0x0c00\b':
        "two effects of one instruction that write the same channel, which the model does not define (P16)",
    r'\[4\] the output path: OFIFO, X and their counts\b': _HEADING,
    r'\[5\] operations: half registers, 16 bits next to 32, NOP, ACCUM, REV\b': _HEADING,
    r'\[6\] fetch from a bus address\b': _HEADING,
    r'\bdone\b': _HEADING,
}

_BUS_FETCH = ("a fetch from memory the model holds no words of: PSRAM, flash, the TCM through its bus address, an "
              "address with no memory, or the place the linker gives a buffer")
_CPU = "a stop, start or reset of a running core by the CPU, which the model does not do"
_TWO_CORES = "two cores that fetch from memory at once, while the model runs one core"
_OTHER_WINDOW = "a jump into the TCM window of another core, which the model of one core does not hold (U6)"
_BUS_PC = "a bus access of the core to its own PC, which the model does not define (P8)"
_CPU_PC = "the PC the CPU reads while the core runs, at instants the model does not tie to its ticks"
_ALONE = ("core 1 alone, read as the reference of the two lines after it, which need two cores at once; on its own "
          "it repeats B1 on core 1")
_STEP = "single steps of the core, which the model does not take"
_REWRITE = "words the CPU rewrites while the core runs, which the model does not do"
_STALL = ("a core the CPU reads, stops and starts while a blocking shift stalls it, in the TCM and in RAM0, which the "
          "model does not do")
_DMA = "a DMA channel that copies in the RAM the core fetches from, which the model does not hold"
_HCPU = "the HCPU that copies in the RAM the core fetches from, which the model does not hold"

#: Records of the [6] group (probe_ram.c) read on the board only, and why the model is not checked against them.
#: The other records of the group are in :data:`BUS_CHECKED`.
BOARD_ONLY: Dict[str, str] = {
    r'P5 JMP_TCM20 on core 2, 0x11 at TCM\[20\], 0x33 at TCM\[52\], 0x22 at its word 4: B = 0x0033, PC = 21, error 0, tcm 0\b':
        _OTHER_WINDOW,
    r'P5 JMP_TCM52 on core 2, 0x11 at TCM\[20\], 0x33 at TCM\[52\], 0x22 at its word 4: B = 0x0011, PC = 53, error 0, tcm 0\b':
        _OTHER_WINDOW,
    r'B5 JMP_X with X = 20 on core 2, the same marks: B = 0x0033, PC = 21, error 0, tcm 0\b':
        _OTHER_WINDOW,
    r'B5 JMP_X with X = 52 on core 2, the same marks: B = 0x0011, PC = 53, error 0, tcm 0\b':
        _OTHER_WINDOW,
    r'B5 PC of core 2 in the TCM after the load and after 1, 2, 3 steps: 0 0 1 2, X = 1\b':
        _STEP,
    r'B5 LDM of PC2 at TCM word 1, then a loop on word 2: X = 1, PC = 2\b':
        _BUS_PC,
    r'B6 a RAM program ending in JMP_TCMn to END0: ended, A = 0x005a, error 0\b':
        _BUS_PC,
    r'B5 LDM of PC2 at RAM word 1: Y = word 0 \+4, X = word 0 \+0, PC at the end = 3\b':
        _BUS_PC,
    r'B5 PC the CPU reads during a RAM loop of 2 words: word 0 \+0 \.\. word 0 \+4\b':
        _CPU_PC,
    r'B1 RAM0 loop SET; JMP_X while the HCPU copies in RAM0: period (?:15999|1600[01])m \.\. (?:15999|1600[01])m\b':
        _HCPU,
    r'B14 RAM0 loop SET; JMP_X while a DMA channel copies in RAM0: period (?:15999|1600[01])m \.\. (?:15999|1600[01])m\b':
        _DMA,
    r'B14 DMA in RAM0, loop in RAM0: [1-9]\d{2,} copies of 4096 words in the windows, [1-9]\d{2,}m hclk a word, alone [1-9]\d{2,}m, right 1\b':
        _DMA,
    r'B2 core 1 RAM loop SET; JMP_X, core 2 not running: period (?:15999|1600[01])m\b':
        _ALONE,
    r'B2 core 1 RAM loop SET; JMP_X, core 2 in a long WAIT in RAM: period (?:15999|1600[01])m\b':
        _TWO_CORES,
    r'B2 core 1 RAM loop SET; JMP_X, core 2 in a RAM loop: period (?:15999|1600[01])m\b':
        _TWO_CORES,
    r'B13 IBLOCK, PULL8 loop in the TCM, 20 us after the start: B = 10, running 1, PC = 1\b':
        _STALL,
    r'B13 IBLOCK, PULL8 loop in the TCM, stop: running 0, PC = 1; start: B = 10, PC = 1\b':
        _STALL,
    r'B13 IBLOCK, PULL8 loop in the TCM, a read, another read: B = 12 14; stop, read until empty: 5 words, IOF 0\b':
        _STALL,
    r'B13 IBLOCK, PULL8 loop in RAM0, 20 us after the start: B = 10, running 1, PC = word 0 \+4\b':
        _STALL,
    r'B13 IBLOCK, PULL8 loop in RAM0, stop: running 0, PC = word 0 \+4; start: B = 10, PC = word 0 \+4\b':
        _STALL,
    r'B13 IBLOCK, PULL8 loop in RAM0, a read, another read: B = 12 14; stop, read until empty: 5 words, IOF 0\b':
        _STALL,
    r'B13 OBLOCK, PUSH8 loop in the TCM, 20 us after the start: B = 0, running 1, PC = 1\b':
        _STALL,
    r'B13 OBLOCK, PUSH8 loop in the TCM, stop: running 0, PC = 1; start: B = 0, PC = 1\b':
        _STALL,
    r'B13 OBLOCK, PUSH8 loop in the TCM, a word each: B = 1 2 3, DO = 0xa500 0x3c00 0x9600, X = 0x00ccddee\b':
        _STALL,
    r'B13 OBLOCK, PUSH8 loop in RAM0, 20 us after the start: B = 0, running 1, PC = word 0 \+4\b':
        _STALL,
    r'B13 OBLOCK, PUSH8 loop in RAM0, stop: running 0, PC = word 0 \+4; start: B = 0, PC = word 0 \+4\b':
        _STALL,
    r'B13 OBLOCK, PUSH8 loop in RAM0, a word each: B = 1 2 3, DO = 0xa500 0x3c00 0x9600, X = 0x00ccddee\b':
        _STALL,
    r'B12 RAM words 1\.\.3 rewritten during a stall on word 0: ended, A = 0x0222\b':
        _REWRITE,
    r'B12 TCM words 1\.\.3 rewritten during a stall on word 0: ended, A = 0x0222\b':
        _REWRITE,
    r'B12 the last two TCM words through their bus address, SET A = 0x5a and the return: ended, A = 0x005a, error 0\b':
        _BUS_FETCH,
    r'B9 a static uint32_t array is in RAM0, a static const one in flash\b':
        _BUS_FETCH,
    r'B9 fetch from RAM0: ended, A = 0x005a, error 0\b':
        _BUS_PC,
    r'B9 fetch from RAM1: ended, A = 0x005a, error 0\b':
        _BUS_PC,
    r'B14 RAM1 loop SET; JMP_X while a DMA channel copies in RAM1: period (?:11999|1200[01])m \.\. (?:11999|1200[01])m\b':
        _DMA,
    r'B14 DMA in RAM1, loop in RAM1: [1-9]\d{2,} copies of 4096 words in the windows, [1-9]\d{2,}m hclk a word, alone [1-9]\d{2,}m, right 1\b':
        _DMA,
    r'B14 RAM1 loop SET; JMP_X while a DMA channel copies in RAM0: period (?:11999|1200[01])m \.\. (?:11999|1200[01])m\b':
        _DMA,
    r'B14 DMA in RAM0, loop in RAM1: [1-9]\d{2,} copies of 4096 words in the windows, [1-9]\d{2,}m hclk a word, alone [1-9]\d{2,}m, right 1\b':
        _DMA,
    r'B9 fetch from RAM2: ended, A = 0x005a, error 0\b':
        _BUS_PC,
    r'B9 fetch from PSRAM after a clean of the D-cache: aborted, A = 0x0000, error 1\b':
        _BUS_FETCH,
    r'B11 fetch from flash \(XIP\): aborted, A = 0x0000, error 1\b':
        _BUS_FETCH,
    r'B9 fetch from the own TCM through its bus address: ended, A = 0x005a, error 0\b':
        _BUS_FETCH,
    r'B7 JMP_X to 0x20100000, no memory: PC after it 0x00000002, after a step 0x20100000, error 1\b':
        _BUS_FETCH,
    r'B15 load of reload\.ptm while it runs from RAM, then a start, 256 times: PC in RAM 256, load failed 0, '
    r'no count after it 0\b':
        _CPU,
    r'B10 stop in a RAM loop: PC = word 0 \+[04], the same while stopped 1; start again: Y counts on 1\b':
        _CPU,
    r'B10 CoreReset in a RAM loop: running 0, PC = 0, X = 0, Y = 0\b':
        _CPU,
    r'B10 stop and start, 256 trials from a module reset: no count after the start in 0\b':
        _CPU,
    r'B10 stop, CoreReset and start, 256 trials from a module reset: no count after the start in 0\b':
        _CPU,
    r'B10 CoreReset while running and start, 16 trials from a module reset: no count after the start in (?:[1-9]|1[0-6])\b':
        _CPU,
}

#: Records of the [6] group the model is checked against (:meth:`Probes.ram`).
BUS_CHECKED: Tuple[str, ...] = (
    r'B6 END0 = bits 9\.\.2 of the address of RAM word 1: timeout, A = 3\b',
    r'B6 END0 = bits 7\.\.0 of the address of RAM word 1: timeout, A = 3\b',
    r'B6 REP = 2, the RAM program adds 1 to B: ended, B = 3\b',
    r'B1 RAM0 loop SET; JMP_X, PSC = 0: period (?:15999|1600[01])m\b',
    r'B1 RAM0 loop SET; JMP_X, PSC = 1: period (?:7999|800[01])m\b',
    r'B1 RAM0 loop SET; JMP_X, PSC = 3: period (?:3999|400[01])m\b',
    r'B1 RAM0 loop SET; SET; JMP_X: period (?:23999|2400[01])m\b',
    r'B1 RAM0 loop SET; JMP -1: period (?:15999|1600[01])m\b',
    r'B2 RAM0 loop SET; WAIT dly 20; JMP_X: period (?:36999|3700[01])m\b',
    r'B3 round of SET, JMP_X in the TCM and JMP_TCM2 in RAM0: period (?:9999|1000[01])m\b',
    r'B7 JMP_X to the address of RAM word 0 \+ 2: ended, A = 0x005a, error 0\b',
    r'B7 eight zero words, then SET A = 0x5a and the return: ended, A = 0x005a, error 0\b',
    r'B8 SET A = FIFO in RAM, OBLOCK, OFIFO empty: running 1 at word 0 \+0; a word 0x1234: ended, A = 0x1234\b',
    r'B12 B \|= 0x77 after JMP_X in the TCM, B \|= 0x100 after JMP_TCMn in RAM: ended, A = 0x0001, B = 0x0000\b',
    r'B9 RAM1 loop SET; JMP_X: period (?:11999|1200[01])m\b',
    r'B9 RAM2 loop SET; JMP_X: period (?:11999|1200[01])m\b',
)

#: B1, B9: the hclk cycles a fetch took from each RAM, ``Params.fetch_hclk`` in the probes of that RAM.
FETCH_HCLK = {"RAM0": 8, "RAM1": 6, "RAM2": 6}

#: Probes that stop on behaviour the model does not define: label -> the item they stop at.
STOPS: Dict[str, str] = {
    "P25 shift CH4, high CH5, low CH6": "U5",
    "U2 by 32": "U2",
    "U2 by 33": "U2",
    "P20 gate word 5, OAUTO = 1": "U3",
    "P16": "P16",
}


# ---- the C sources ------------------------------------------------------------

_COMMENT = re.compile(r'"(?:\\.|[^"\\\n])*"|/\*.*?\*/|//[^\n]*', re.S)
_INT = re.compile(r"\b(0[xX][0-9a-fA-F]+|\d+)[uUlL]*\b")
_CAST = re.compile(r"\(\s*u?int(?:8|16|32)_t\s*\)")
_ARRAY = re.compile(r"\bconst\s+uint32_t\s+(\w+)\s*(\[\s*\])?\s*=\s*(\{.*?\}|[^;{}]+?)\s*;", re.S)
_STRUCT = re.compile(r"\bconst\s+(PTM_CoreCfgTypeDef|PTM_IoFifoInitTypeDef)\s+(\w+)\s*(\[\s*\])?\s*=\s*\{(.*?)\}\s*;",
                     re.S)
_CALL = re.compile(r"(PTM_[A-Z]+)\s*\((.*)\)", re.S)


class ProbeError(Exception):
    """A probe has no reading: the firmware prints "no reading" in its place, or the model stops."""

    def __init__(self, what: str, item: Optional[str] = None) -> None:
        super().__init__(what)
        self.item = item


def strip_comments(text: str) -> str:
    return _COMMENT.sub(lambda match: match.group(0) if match.group(0).startswith('"') else " ", text)


def split_top(text: str) -> List[str]:
    """The items of a comma separated list, commas inside parentheses and braces not splitting."""
    items: List[str] = []
    depth = 0
    quoted = False
    current: List[str] = []
    for index, char in enumerate(text):
        if char == '"' and text[index - 1:index] != "\\":
            quoted = not quoted
        if not quoted:
            depth += char in "({"
            depth -= char in ")}"
        if char == "," and depth == 0 and not quoted:
            items.append("".join(current).strip())
            current = []
        else:
            current.append(char)
    if "".join(current).strip():
        items.append("".join(current).strip())
    return items


def c_value(expr: str, name: Callable[[str], int]) -> int:
    """Value of a C integer constant expression; ``name`` gives the value of an identifier."""
    text = _INT.sub(r"\1", _CAST.sub("", expr)).strip()

    def value(node: ast.AST) -> int:
        if isinstance(node, ast.Constant) and type(node.value) is int:
            return node.value
        if isinstance(node, ast.Name):
            return name(node.id)
        if isinstance(node, ast.UnaryOp) and isinstance(node.op, (ast.USub, ast.UAdd)):
            return -value(node.operand) if isinstance(node.op, ast.USub) else value(node.operand)
        if isinstance(node, ast.BinOp):
            left, right = value(node.left), value(node.right)
            ops = {ast.Add: left + right, ast.Sub: left - right, ast.Mult: left * right,
                   ast.LShift: left << right if right >= 0 else None, ast.BitOr: left | right}
            if type(node.op) in ops and ops[type(node.op)] is not None:
                return ops[type(node.op)]
        raise ValueError(f"not a constant expression this test evaluates: {expr!r}")

    return value(ast.parse(text, mode="eval").body)


class CSource:
    """The definitions of one C source of the probe project that the probes take from it.

    Names resolve in the source, then in ``probe.h``, then in ``ptm_ins.h``;
    ``PROBE_MEM_ADDR`` is :data:`MEM_WORD`.
    """

    def __init__(self, name: str, outer: Sequence[Dict[str, str]]) -> None:
        self.name = name
        self.text = strip_comments(ptmc_sources.read_text(os.path.join(SRC, name)))
        self.defines = ptmc_sources.object_macros(self.text)
        self._scopes = [self.defines, *outer]
        self.code: Dict[str, Tuple[str, ...]] = {}
        self.data: Dict[str, Tuple[str, ...]] = {}
        self.scalars: Dict[str, str] = {}
        for match in _ARRAY.finditer(self.text):
            name_, array, body = match.group(1), match.group(2), match.group(3)
            if not array:
                self.scalars[name_] = body
                continue
            items = tuple(split_top(body.strip()[1:-1]))
            calls = [bool(_CALL.fullmatch(item)) for item in items]
            if all(calls):
                self.code[name_] = items
            elif not any(calls):
                self.data[name_] = items
            else:
                raise ValueError(f"{name}: {name_} mixes macro calls with other words")
        self.structs: Dict[str, Tuple[str, bool, str]] = {
            match.group(2): (match.group(1), bool(match.group(3)), match.group(4))
            for match in _STRUCT.finditer(self.text)
        }

    def value(self, expr: str) -> int:
        def name(identifier: str) -> int:
            if identifier == "PROBE_MEM_ADDR":
                return MEM_WORD
            for scope in self._scopes:
                if identifier in scope:
                    return self.value(scope[identifier])
            raise ValueError(f"{self.name}: {identifier} is not defined")

        return c_value(expr, name)

    def calls(self, array: str) -> List[Tuple[str, Tuple[int, ...]]]:
        """The macro calls of a code array, their arguments evaluated."""
        out = []
        for item in self.code[array]:
            macro, args = _CALL.fullmatch(item).groups()
            out.append((macro, tuple(self.value(arg) for arg in split_top(args))))
        return out

    def words(self, array: str) -> Tuple[int, ...]:
        """The instruction words of a code array, as ``ptmc.machine.isa`` encodes its macro calls."""
        return tuple(ptmc_macros.model_word(macro, args) for macro, args in self.calls(array))

    def numbers(self, array: str) -> Tuple[int, ...]:
        return tuple(self.value(item) for item in self.data[array])

    def scalar(self, name: str) -> int:
        return self.value(self.scalars[name])

    def _members(self, ref: str, kind: str) -> Dict[str, int]:
        name, index = re.fullmatch(r"(\w+)(?:\[(\d+)\])?", ref).groups()
        typedef, array, body = self.structs[name]
        if typedef != kind or array != (index is not None):
            raise ValueError(f"{self.name}: {ref} is not a {kind}")
        if array:
            body = split_top(body)[int(index)].strip()[1:-1]
        members: Dict[str, int] = {}
        for item in split_top(body):
            if item == "0":
                continue
            member, expr = re.fullmatch(r"\.(\w+)\s*=\s*(.+)", item, re.S).groups()
            members[member] = self.value(expr)
        return members

    def ccr(self, ref: str) -> int:
        return pack(self._members(ref, "PTM_CoreCfgTypeDef"), artifacts.CORE_CFG_MEMBERS, chip.CCR)

    def psc(self, ref: str) -> int:
        return self._members(ref, "PTM_CoreCfgTypeDef").get("psc", 0)

    def io(self, ref: str) -> Tuple[int, int]:
        """``(ICR, OCR)`` of a ``PTM_IoFifoInitTypeDef``."""
        members = self._members(ref, "PTM_IoFifoInitTypeDef")
        fields = dict(artifacts.IO_CFG_MEMBERS)
        unknown = set(members) - set(fields)
        if unknown:
            raise ValueError(f"{self.name}: {ref} sets {sorted(unknown)}")
        icr = pack({m: v for m, v in members.items() if fields[m].startswith("I")}, artifacts.IO_CFG_MEMBERS,
                   chip.ICR)
        ocr = pack({m: v for m, v in members.items() if fields[m].startswith("O")}, artifacts.IO_CFG_MEMBERS,
                   chip.OCR)
        return icr, ocr

    def function(self, name: str) -> str:
        """The body of a function, braces included."""
        head = re.search(rf"^[A-Za-z_][\w \t\*]*\b{name}\s*\([^;{{]*\)\s*\{{", self.text, re.M)
        if head is None:
            raise ValueError(f"{self.name} defines no function {name}")
        depth, index = 0, head.end() - 1
        while True:
            depth += {"{": 1, "}": -1}.get(self.text[index], 0)
            if depth == 0:
                return self.text[head.end() - 1:index + 1]
            index += 1


def pack(members: Dict[str, int], table: Sequence[Tuple[str, str]], register: Dict[str, chip.BitField]) -> int:
    """The value of a register from the members of a HAL struct that hold its fields."""
    fields = dict(table)
    value = 0
    for member, held in members.items():
        bits = register[fields[member]]
        if not 0 <= held < 1 << bits.width:
            raise ValueError(f".{member} = {held} does not fit {fields[member]}")
        value |= held << bits.lo
    return value


def sources() -> Dict[str, CSource]:
    header = ptmc_sources.object_macros(strip_comments(ptmc_sources.read_text(ptmc_sources.ptm_ins_h())))
    probe_h = CSource("probe.h", [header])
    return {name: CSource(name, [probe_h.defines, header]) for name in C_FILES}


# ---- running a program --------------------------------------------------------

#: ``runner(entry, env, limit, params)``: one interpreter running one program.
Runner = Callable[[EntryState, ScriptedEnv, int, Params], RunResult]


@dataclasses.dataclass(frozen=True)
class Program:
    """A program as loaded into the probe core, and the interpreters that run it."""

    name: str
    io: IoConfig
    runners: Tuple[Runner, ...]


def words_program(src: CSource, code: str, cfg: str, io: str, pub: Sequence[Reg] = (Reg.X,),
                  core: Optional[int] = None) -> Program:
    """A hand written program of ``src`` on ``core``, ``PROBE_CORE`` by default; the machine interpreter runs it."""
    words = src.words(code)
    ccr = src.ccr(cfg)
    icr, ocr = src.io(io)
    core = src.value("PROBE_CORE") if core is None else core

    def run(entry: EntryState, env: ScriptedEnv, limit: int, params: Params) -> RunResult:
        return machine_interp.run(words, ccr, icr, ocr, entry, env, limit, params, core=core, pub=tuple(pub))

    return Program(code, machine_interp.decode_config(ccr, icr, ocr).io, (run,))


_BUILT: Dict[str, Tuple[Program, object]] = {}


def ptm_program(stem: str) -> Program:
    """A ``.ptm`` probe, compiled as the build does, on the instruction level and on the source level interpreter."""
    if stem not in _BUILT:
        text = ptmc_sources.read_text(os.path.join(SRC, stem + driver.SUFFIX))
        unit = frontend.translate(text, stem + driver.SUFFIX)
        image = pipeline.build(unit)
        config = image.config
        pub = tuple(place for _name, place in image.pub)

        def machine(entry: EntryState, env: ScriptedEnv, limit: int, params: Params) -> RunResult:
            return machine_interp.run(image.words, config.ccr_value, config.icr_value, config.ocr_value, entry, env,
                                      limit, params, core=image.core or 0, pub=pub)

        def source(entry: EntryState, env: ScriptedEnv, limit: int, params: Params) -> RunResult:
            return source_interp.run(unit, entry, env, limit, params)

        io = machine_interp.decode_config(config.ccr_value, config.icr_value, config.ocr_value).io
        _BUILT[stem] = (Program(stem, io, (machine, source)), image)
    return _BUILT[stem][0]


def same(program: Program, read: Callable[[Runner], List[str]]) -> List[str]:
    """The lines ``read`` prints with each interpreter of ``program``, which have to agree."""
    printed = [read(runner) for runner in program.runners]
    for other in printed[1:]:
        if other != printed[0]:
            raise AssertionError(f"the interpreters disagree on {program.name}: {printed[0]} and {other}")
    return printed[0]


def finish(runner: Runner, entry: EntryState, params: Params = Params(), **script) -> RunResult:
    """A run to the end of the task."""
    run = runner(entry, ScriptedEnv(**script), LIMIT, params)
    if isinstance(run.outcome, NotModelled):
        raise ProbeError(run.outcome.what, run.outcome.item)
    if not isinstance(run.outcome, Finished):
        raise ProbeError(f"the task did not complete: {run.outcome}")
    return run


def period(runner: Runner, params: Params) -> int:
    """Ticks of one round of a timing loop: the steady distance between two changes of X in the trace."""
    run = runner(EntryState.after_reset(params), ScriptedEnv(), TIMING_LIMIT, params)
    if not isinstance(run.outcome, Unfinished):
        raise ProbeError(f"the loop stopped: {run.outcome}")
    changes = [obs.tick for before, obs in zip(run.trace, run.trace[1:]) if obs.pub[0] != before.pub[0]]
    gaps = {after - before for before, after in zip(changes[-6:], changes[-5:])}
    if len(changes) < 6 or len(gaps) != 1:
        raise ProbeError(f"no steady period: X changes at {changes[-6:]}")
    return gaps.pop()


class Bench:
    """The CPU side of a FIFO probe, as the script of a ``ScriptedEnv``.

    The CPU acts at the start of the tick after :attr:`now` and reads the
    state after :attr:`now`.  Each reading runs the program again from tick 0
    with the script so far: the model is deterministic and a script only
    grows after the tick it was read at, so the run repeats the earlier ones.
    """

    def __init__(self, program: Program, runner: Runner, entry: EntryState, params: Params = Params()) -> None:
        self.program = program
        self.runner = runner
        self.entry = entry
        self.params = params
        self.now = -1
        self._puts: Dict[int, List[int]] = {}
        self._takes: Dict[int, int] = {}
        #: Ticks by which the core has to have taken the gate word written before.
        self._gates: List[int] = []

    def run(self, ticks: int = 0) -> RunResult:
        run = self.runner(self.entry, ScriptedEnv(ofifo_put=self._puts, ififo_take=self._takes), self.now + 1 + ticks,
                          self.params)
        if isinstance(run.outcome, NotModelled):
            raise ProbeError(run.outcome.what, run.outcome.item)
        for tick in self._gates:
            if tick < len(run.trace) and run.trace[tick].ofifo_level:
                raise ProbeError("the core did not take the gate word")
        return run

    def wait(self, ticks: int) -> None:
        self.now += ticks

    def put(self, word: int) -> None:
        self._puts.setdefault(self.now + 1, []).append(word)
        self.now += 1

    def take(self) -> None:
        self._takes[self.now + 1] = self._takes.get(self.now + 1, 0) + 1
        self.now += 1

    def levels(self) -> Tuple[int, int]:
        """Words in the IFIFO and in the OFIFO."""
        if self.now < 0:
            return len(self.entry.ififo), len(self.entry.ofifo)
        obs = self.run().trace[self.now]
        return obs.ififo_level, obs.ofifo_level

    def iempty(self) -> int:
        return int(self.levels()[0] == 0)

    def ifull(self) -> int:
        return int(self.levels()[0] == self.program.io.ififo_depth)

    def oempty(self) -> int:
        return int(self.levels()[1] == 0)

    def ofull(self) -> int:
        return int(self.levels()[1] == self.program.io.ofifo_depth)

    def iof(self) -> int:
        """``ICRx.IOF``: a word was lost to the full IFIFO since the start."""
        return int(any(obs.ififo_dropped is not None for obs in self.run().trace[:self.now + 1]))

    def state(self) -> EntryState:
        return self.run().final

    def finish(self) -> EntryState:
        """The state once the task has ended, with no more writes or reads."""
        run = self.run(LIMIT)
        if not isinstance(run.outcome, Finished):
            raise ProbeError(f"the task did not complete: {run.outcome}")
        return run.final

    # gate_try(), gate_step() and the other helpers of probe_fifo.c

    #: gate_try(): the CPU polls OEMPTY every 1 us and waits 1 us more once it holds.
    GATE = 2 * US

    def gate_try(self, word: int = 0) -> bool:
        if self.ofull():
            raise ProbeError("the gate OFIFO is full")
        self.put(word)
        self.wait(self.GATE - 1)
        return bool(self.oempty())

    def gate_step(self, word: int = 0) -> None:
        self.put(word)
        self.wait(self.GATE - 1)
        self._gates.append(self.now)

    def gate_samples(self, steps: int) -> None:
        for _ in range(steps):
            self.gate_step()

    def gate_steps_to_push(self, most: int) -> int:
        for steps in range(1, most + 1):
            self.gate_step()
            if not self.iempty():
                return steps
        return 0

    def drain(self, most: int) -> int:
        """ififo_drain(): read until the IFIFO is empty, 1 us after each read."""
        words = 0
        while words < most and not self.iempty():
            self.take()
            self.wait(US - 1)
            words += 1
        return words


# ---- the probes ---------------------------------------------------------------


class Probes:
    """The lines the firmware prints, computed on the model; ``stops`` records the probes that have none."""

    def __init__(self, params: Params = Params()) -> None:
        self.params = params
        self.c = sources()
        self.stops: Dict[str, str] = {}

    def attempt(self, label: str, read: Callable[[], List[str]]) -> List[str]:
        try:
            return read()
        except ProbeError as stop:
            self.stops[label] = stop.item or str(stop)
            return []

    def lines(self) -> List[str]:
        return self.cold() + self.timing() + self.values() + self.fifo() + self.ofifo() + self.alu() + self.ram()

    def stopped_writes(self, io: IoConfig, entry: EntryState, words: Sequence[int]) -> EntryState:
        """The state after the CPU writes ``words`` to the OFIFO of a loaded core that is not running.

        Each write is an entry state followed by the transfer that ends a load
        (:class:`Timeline`), as for a word written before the start.
        """
        for word in words:
            if len(entry.ofifo) >= io.ofifo_depth:
                raise ProbeError("a write to the full OFIFO")
            entry = Timeline(dataclasses.replace(entry, ofifo=entry.ofifo + (word,)), io, ScriptedEnv(), 1,
                             self.params).core.snapshot()
        return entry

    # [0] probe_cold.c

    def cold(self) -> List[str]:
        src = self.c["probe_cold.c"]
        core = src.value("COLD_CORE")
        word = src.value("COLD_WORD")
        most = src.value("COLD_MOST_WORDS")
        channels = src.value("COLD_CHANNELS")
        shifter = words_program(src, "s_cold_shift_code", "s_cold_cfg", "s_cold_io", core=core)
        out: List[str] = []

        def written(state: str, entry: EntryState) -> List[str]:
            """cold_write() on a core that a load has just reset."""
            io = shifter.io
            entry = self.stopped_writes(io, entry, (word,))
            # OUF: nothing shifts, so the model has no underflow to flag
            first = (f"P20 {state}, 1 word: OEMPTY = {int(not entry.ofifo)}, "
                     f"OFULL = {int(len(entry.ofifo) == io.ofifo_depth)}, OUF = 0, X = 0x{entry.x:08x}")
            more = 0
            while more < most and len(entry.ofifo) < io.ofifo_depth:
                entry = self.stopped_writes(io, entry, (word,))
                more += 1
            return [first, f"P20 {state}, more words until OFULL: {more}, "
                           f"OFULL = {int(len(entry.ofifo) == io.ofifo_depth)}, OEMPTY = {int(not entry.ofifo)}"]

        def started() -> List[str]:
            program = words_program(src, "s_cold_shift_code", "s_cold_cfg", "s_cold_block_io", core=core)
            bench = Bench(program, program.runners[0], EntryState.after_reset(self.params), self.params)
            bench.wait(10 * US)
            bench.put(word)
            final = bench.finish()
            return [f"P20 cold, started on a blocking shift of 8, then 1 word: done = 1, "
                    f"DO = 0x{final.do & channels:04x}, X = 0x{final.x:08x}"]

        def after_one_run() -> List[str]:
            ender = words_program(src, "s_cold_end_code", "s_cold_cfg", "s_cold_io", core=core)
            final = finish(ender.runners[0], EntryState.after_reset(self.params), self.params).final
            return written("after one run, reloaded", EntryState.after_reset(self.params, final))

        out += self.attempt("P20 cold, loaded", lambda: written("cold, loaded, never started",
                                                                EntryState.after_reset(self.params)))
        out += self.attempt("P20 cold, started", started)
        out += self.attempt("P20 after one run", after_one_run)
        return out

    # [1] probe_time.c

    def timing(self) -> List[str]:
        src = self.c["probe_time.c"]
        body = src.function("probe_time")
        statics = {
            match.group(1): match.groups()[1:]
            for match in re.finditer(r"probe_words_t (\w+) =\s*\{\s*(\w+), sizeof\(\w+\) / sizeof\(\w+\[0\]\), "
                                     r"&(\w+(?:\[\d+\])?), &(\w+)\s*\}", body)
        }
        periods: Dict[str, Optional[int]] = {}
        out: List[str] = []

        def measure(loop: str, label: str, read: Callable[[], int]) -> None:
            try:
                periods[loop] = read()
            except ProbeError as stop:
                self.stops[label] = stop.item or str(stop)
                periods[loop] = None
                return
            out.append(f"{label}: period {periods[loop] * 1000}m +- 0m")

        def words_loop(code: str, cfg: str, io: str, mem: bool = False) -> Callable[[], int]:
            params = self.params
            if mem:
                ticks = P8_HCLK // (src.psc(cfg) + 1)
                if self.params.mem_cycles > ticks:
                    raise AssertionError(f"Params.mem_cycles = {self.params.mem_cycles} is above the {ticks} tick(s) "
                                         f"an access to HPSYS RAM took at PSC = {src.psc(cfg)} (P8): it is no longer "
                                         "a lower bound")
                params = dataclasses.replace(self.params, mem_cycles=ticks)
            elif any(macro in ("PTM_LDM", "PTM_STM") for macro, _args in src.calls(code)):
                raise AssertionError(f"{code} accesses memory outside loop_mem(), which the P8 ticks do not cover")
            program = words_program(src, code, cfg, io)
            return lambda: period(program.runners[0], params)

        def ptm_loop(stem: str) -> Callable[[], int]:
            program = ptm_program(stem)

            def read() -> int:
                found = {period(runner, self.params) for runner in program.runners}
                if len(found) != 1:
                    raise AssertionError(f"the interpreters disagree on the period of {stem}: {found}")
                return found.pop()

            return read

        calls = re.finditer(r'loop_ptm\((L_\w+), "([^"]+)", ptmp_(\w+)_load\);'
                            r'|loop_words\((L_\w+), "([^"]+)", &(\w+)\);'
                            r'|loop_mem\(&(\w+\[\d+\]), (L_\w+), "([^"]+)", (L_\w+), "([^"]+)"\);', body)
        for call in calls:
            ptm_loop_, ptm_label, stem, words_loop_, words_label, prog, cfg, ldm, ldm_label, stm, stm_label = \
                call.groups()
            if stem:
                measure(ptm_loop_, ptm_label, ptm_loop(stem))
            elif prog:
                code, cfg_ref, io = statics[prog]
                measure(words_loop_, words_label, words_loop(code, cfg_ref, io))
            else:
                measure(ldm, ldm_label, words_loop("loop_ldm", cfg, "s_loop_io", mem=True))
                measure(stm, stm_label, words_loop("loop_stm", cfg, "s_loop_io", mem=True))
        terms = {
            match.group(1): [(int(coef), loop) for coef, loop in re.findall(r"\{(-?\d+), (L_\w+)\}", match.group(2))]
            for match in re.finditer(r"static const term_t (\w+)\[\] = \{(.*?)\};", body)
        }
        for label, formula, name in re.findall(r'print_cycles\("([^"]+)", "([^"]+)", (\w+), \d+U\);', body):
            if any(periods[loop] is None for _coef, loop in terms[name]):
                continue
            value_m = sum(coef * periods[loop] * 1000 for coef, loop in terms[name])
            rounded = (value_m + 500) // 1000 if value_m >= 0 else -((500 - value_m) // 1000)
            out.append(f"{label}: {rounded} cycle(s)  [{formula} = {value_m}m +- 0m]")
        return out

    # [2] probe_value.c

    def values(self) -> List[str]:
        src = self.c["probe_value.c"]
        after_reset = EntryState.after_reset(self.params)
        out: List[str] = []

        def written(**regs: str) -> EntryState:
            return dataclasses.replace(after_reset, **{reg: src.value(define) for reg, define in regs.items()})

        def ptm(stem: str, entry: EntryState, show: Callable[[EntryState], List[str]]) -> List[str]:
            program = ptm_program(stem)
            return self.attempt(stem, lambda: same(program, lambda run: show(finish(run, entry, self.params).final)))

        out += ptm("dec", after_reset, lambda f: [f"P2 eqdec not taken, A = 5: A = 0x{f.a:04x}",
                                                  f"P2 neqdec not taken, B = 0: B = 0x{f.b:04x}"])
        out += ptm("compare", after_reset, lambda f: [f"P3 gt/lt taken bits: X = 0x{f.x:x}"])
        out += ptm("add", after_reset, lambda f: [f"P10 add 0xffff to X = 0: X = 0x{f.x:08x}"])
        entry = written(y="LOGIC_Y_ENTRY")
        out += ptm("logic", entry, lambda f: [f"P23 xor 0x8000 into X = 0: X = 0x{f.x:08x}",
                                              f"P23 and 0x8000 into Y = 0x{entry.y:08x}: Y = 0x{f.y:08x}"])
        entry2 = written(y="LOGIC2_Y_ENTRY")
        out += ptm("logic2", entry2, lambda f: [f"P23 or 0x8000 into X = 0: X = 0x{f.x:08x}",
                                                f"P23 and 0x0f0f into Y = 0x{entry2.y:08x}: Y = 0x{f.y:08x}"])
        for code, reg, source, before, label in re.findall(
                r'probe_logic_source\((\w+), PTM_REG_(\w), (\w+), (\w+), "([^"]+)"\);', src.function("probe_value")):
            if len(src.code[code]) != 2:
                raise AssertionError(f"probe_logic_source() loads 2 words, {code} has {len(src.code[code])}")
            program = words_program(src, code, "s_one_cfg", "s_no_io")
            entry_ = dataclasses.replace(after_reset, **{reg.lower(): src.value(source), "y": src.value(before)})
            out += self.attempt(label, lambda: [
                f"{label}, Y = 0x{entry_.y:08x} before: Y = 0x{finish(program.runners[0], entry_, self.params).final.y:08x}"
            ])
        entry = written(x="WIDEN_X_ENTRY", y="WIDEN_Y_ENTRY")
        out += ptm("widen", entry, lambda f: [
            f"P26 set X = A = 0xffff, X = 0x{entry.x:08x} before: X = 0x{f.x:08x}",
            f"P26 A == Y taken bits, Y = 0x0000ffff then 0xffffffff: B = 0x{f.b:04x}"])
        entry3 = written(x="HALVES_X_ENTRY", y="HALVES_Y_ENTRY")
        out += ptm("halves", entry3, lambda f: [
            f"P10 write XL = 0xabcd, X = 0x{entry3.x:08x} before: X = 0x{f.x:08x}",
            f"P10 write YH = 0xabcd, Y = 0x{entry3.y:08x} before: Y = 0x{f.y:08x}"])
        for stem, value, enable, word, label in re.findall(
                r'probe_outputs\(ptmp_(\w+)_load, PTMP_\w+_OUT_CHANNELS, (\w+), (\w+), (NULL|&\w+),\s*"([^"]+)"\);',
                src.function("probe_value")):
            do, doe = src.value(value), src.value(enable)
            pushed = () if word == "NULL" else (src.scalar(word[1:]),)
            entry_ = dataclasses.replace(after_reset, do=do, doe=doe, ofifo=pushed)
            program = ptm_program(stem)
            out += self.attempt(label, lambda: same(program, lambda run: [
                f"{label}, DO = 0x{do:04x}, DOE = 0x{doe:04x} before: DO = 0x{f.do:04x}, DOE = 0x{f.doe:04x}"
                for f in [finish(run, entry_, self.params).final]]))
            # read before the start, so it is a reading of the model even where the run stops
            loaded = Timeline(entry_, program.io, ScriptedEnv(), 1, self.params).core
            out.append(f"    [read back before the start: DO = 0x{loaded.do:04x}, DOE = 0x{loaded.doe:04x}]")
        program = words_program(src, "s_end_jmp_code", "s_end_jmp_cfg", "s_no_io")
        out += self.attempt("P6", lambda: [
            f"P6 jmp taken at END0 while X counts to A = 3: X = "
            f"{finish(program.runners[0], after_reset, self.params).final.x}"])
        for code, amount in re.findall(r"probe_wide_shift\((\w+), (\d+)U\);", src.function("probe_value")):
            program = words_program(src, code, "s_shift_cfg", "s_no_io")
            entry_ = dataclasses.replace(after_reset, x=src.value("SHIFT_X_ENTRY"), y=src.value("SHIFT_Y_ENTRY"))
            out += self.attempt(f"U2 by {amount}", lambda: [
                f"U2 lsl X / lsr Y by {amount}, both 0x{entry_.x:08x} before: X = 0x{f.x:08x}, Y = 0x{f.y:08x}"
                for f in [finish(program.runners[0], entry_, self.params).final]])
        return out

    # [3] probe_fifo.c

    def gate(self, io: str, code: str = "s_gate_clear_code") -> Bench:
        program = words_program(self.c["probe_fifo.c"], code, "s_gate_cfg", io)
        return Bench(program, program.runners[0], EntryState.after_reset(self.params), self.params)

    def fifo(self) -> List[str]:
        src = self.c["probe_fifo.c"]
        most = src.value("GATE_MOST_STEPS")
        drain_most = src.value("IFIFO_MOST_WORDS")
        loss = src.value("GATE_LOSS_STEPS")
        out: List[str] = []

        def count_after(label: str, use_reset: bool) -> List[str]:
            bench = self.gate("s_gate32_io")
            bench.gate_samples(3)
            empty = bench.iempty()
            if use_reset:
                bench = Bench(bench.program, bench.runner, EntryState.after_reset(self.params, bench.state()),
                              self.params)
            else:
                bench.gate_step(1)
            return [f"{label}: {bench.gate_steps_to_push(most)}", f"    [IFIFO empty after the first 24 bits: {empty}]"]

        def count_after_half(label: str, code: str) -> List[str]:
            if len(src.code[code]) != 7:
                raise AssertionError(f"probe_count_after_half() loads 7 words, {code} has {len(src.code[code])}")
            bench = self.gate("s_gate32_io", code)
            bench.gate_samples(3)
            bench.gate_step(1)
            return [f"{label}: {bench.gate_steps_to_push(most)}"]

        def lost_word() -> List[str]:
            bench = self.gate("s_gate16_io")
            bench.gate_samples(8)
            full = bench.ifull()
            bench.gate_samples(2)
            overflow = bench.iof()
            bench.take()
            bench.wait(US - 1)
            refilled = bench.ifull()
            bench.gate_step()
            words = bench.drain(drain_most)
            return [f"P21 words in the IFIFO after 10 steps, a read and one step: {words}",
                    f"    [IFULL after 8 steps: {full}, IOF after 10: {overflow}, IFULL after the read: {refilled}]"]

        def held_words() -> List[str]:
            bench = self.gate("s_gate16_io")
            bench.gate_samples(loss)
            overflow = bench.iof()
            return [f"P21 words read back after 12 steps, 6 words made: {bench.drain(drain_most)}",
                    f"    [IOF after 12 steps: {overflow}]"]

        def after_loss(label: str, steps: int, extra: bool) -> List[str]:
            bench = self.gate("s_gate16_io")
            bench.gate_samples(steps)
            if extra:
                bench.gate_step()
            drained = bench.drain(drain_most)
            bench.gate_step()
            return [f"{label}: {bench.drain(drain_most)} word(s)", f"    [read until empty: {drained} word(s)]"]

        def overflow_flag() -> List[str]:
            bench = self.gate("s_gate16_io")
            bench.gate_samples(loss - 1)
            return [f"P21 IOF after 11 steps: {bench.iof()}"]

        def blocked_step() -> List[str]:
            bench = self.gate("s_gate16b_io")
            for step in range(1, src.value("GATE_BLOCK_STEPS") + 1):
                if not bench.gate_try():
                    return [f"P21 block = true, the first gate word not taken: step {step}",
                            f"    [IFULL {bench.ifull()}, IOF {bench.iof()}]"]
            raise ProbeError("every gate word was taken")

        def count_without_auto(label: str, first: str) -> List[str]:
            bench = self.gate(first, "s_gate_code")
            bench.gate_samples(3)
            # a stop and a start: the core goes on from the state it stopped in, with the ICR written between
            then = self.gate("s_gate_io_auto", "s_gate_code")
            then = Bench(then.program, then.runner, bench.state(), self.params)
            return [f"{label}: {then.gate_steps_to_push(most)}"]

        def pop_tick() -> List[str]:
            program = ptm_program("fill")
            words = src.numbers("s_fill_words")

            def read(runner: Runner) -> List[str]:
                bench = Bench(program, runner, EntryState.after_reset(self.params), self.params)
                written = 0
                while written < len(words) and not bench.ofull():
                    bench.put(words[written])
                    written += 1
                    bench.wait(US - 1)
                final = bench.finish()
                return [f"P20 words written until OFULL: {written}", f"P20 X after one 8 bit shift: X = 0x{final.x:08x}",
                        f"    [DO = 0x{final.do:04x}]"]

            return same(program, read)

        def gate_word_reading(bench: Bench, label: str) -> List[str]:
            bench.put(src.value("GATE_RACE_WORD"))
            bench.wait(10 * US)
            final = bench.state()
            return [f"{label}: A = {final.a}, X = 0x{final.x:08x}, OEMPTY = {bench.oempty()}"]

        def gate_race() -> List[str]:
            return gate_word_reading(self.gate("s_gate_race_io"), "P20 gate word 5, OAUTO = 1, no bit left in X")

        def gate_derived() -> List[str]:
            program = ptm_program("gate32")
            return same(program, lambda runner: gate_word_reading(
                Bench(program, runner, EntryState.after_reset(self.params), self.params),
                "P20 gate word 5 to gate32.ptm, OAUTO = 0 as ptmc derives it"))

        def stall() -> List[str]:
            program = words_program(src, "s_stall_code", "s_stall_cfg", "s_stall_io")
            entry = dataclasses.replace(EntryState.after_reset(self.params), do=src.value("STALL_DO_ENTRY"), doe=0)
            bench = Bench(program, program.runners[0], entry, self.params)
            bench.wait(10 * US)
            run = bench.run()
            during, running, pc = run.final.do, int(isinstance(run.outcome, Unfinished)), run.starts[-1][1]
            bench.put(src.value("STALL_WORD"))
            after = bench.finish().do
            return [f"P15 stalled IO with OUT1_L on CH9, DO = 0x{entry.do:04x} before: during 0x{during:04x}, "
                    f"after 0x{after:04x}", f"    [running during the stall: {running}, pc {pc}]"]

        def overlap() -> List[str]:
            program = words_program(src, "s_overlap_code", "s_overlap_cfg", "s_overlap_io")
            final = finish(program.runners[0], EntryState.after_reset(self.params), self.params).final
            return [f"P16 shift 0 to CH10 and 1 to CH11, high CH10, low CH11: DO = 0x{final.do:04x}"]

        body = src.function("probe_fifo")
        order = re.findall(r"^\s*(probe_\w+)\((.*)\);", body, re.M)
        for name, args in order:
            label = (re.findall(r'"([^"]+)"', args) or [""])[0]
            if name == "probe_count_after":
                out += self.attempt(label, lambda: count_after(label, args.rstrip().endswith("1")))
            elif name == "probe_count_after_half":
                out += self.attempt(label, lambda: count_after_half(label, split_top(args)[1]))
            elif name == "probe_input_source":
                continue
            elif name == "probe_lost_word":
                out += self.attempt("P21 lost word", lost_word)
            elif name == "probe_held_words":
                out += self.attempt("P21 held words", held_words)
            elif name == "probe_after_loss":
                steps = src.value(split_top(args)[1])
                extra = bool(src.value(split_top(args)[2]))
                out += self.attempt(label, lambda: after_loss(label, steps, extra))
            elif name == "probe_overflow_flag":
                out += self.attempt("P21 IOF", overflow_flag)
            elif name == "probe_blocked_step":
                out += self.attempt("P21 block", blocked_step)
            elif name == "probe_count_without_auto":
                first = split_top(args)[1].lstrip("&")
                if first == "s_gate_io_manual":
                    continue
                out += self.attempt(label, lambda: count_without_auto(label, first))
            elif name == "probe_pop_tick":
                out += self.attempt("P20 fill", pop_tick)
            elif name == "probe_gate_race":
                out += self.attempt("P20 gate word 5, OAUTO = 1", gate_race)
            elif name == "probe_gate_derived":
                out += self.attempt("P20 gate word 5 to gate32.ptm", gate_derived)
            elif name == "probe_stall":
                out += self.attempt("P15", stall)
            elif name == "probe_overlap":
                out += self.attempt("P16", overlap)
            else:
                raise AssertionError(f"probe_fifo() calls {name}(), which this test does not know")
        return out

    # [4] probe_ofifo.c

    def ofifo(self) -> List[str]:
        src = self.c["probe_ofifo.c"]
        after_reset = EntryState.after_reset(self.params)
        words = src.numbers("s_words")
        channels = src.value("XFER_CHANNELS")
        out: List[str] = []

        def bench(code: str, cfg: str, io: str, entry: EntryState = after_reset) -> Bench:
            program = words_program(src, code, cfg, io)
            return Bench(program, program.runners[0], entry, self.params)

        def capacity(io: str, label: str) -> List[str]:
            b = bench("s_idle_code", "s_idle_cfg", io)
            written = 0
            while written < src.value("XFER_MOST_WORDS") and not b.ofull():
                b.put(words[written % 3])
                written += 1
                b.wait(US - 1)
            return [f"{label}: {written}"]

        def word_at_rest(io: str, label: str) -> List[str]:
            b = bench("s_idle_code", "s_idle_cfg", io)
            b.put(words[0])
            b.wait(10 * US)
            return [f"{label}: OEMPTY = {b.oempty()}, X = 0x{b.state().x:08x}"]

        def word_after_empty() -> List[str]:
            b = bench("s_emptied_code", "s_emptied_cfg", "s_auto8_io")
            b.put(words[0])
            b.wait(30 * US)
            before = b.state().x
            b.put(words[1])
            b.wait(10 * US)
            return [f"P20 count emptied on an empty OFIFO, then a word: X = 0x{before:08x} before it, "
                    f"0x{b.state().x:08x} after, OEMPTY = {b.oempty()}"]

        def before_start(n: int) -> List[str]:
            program = words_program(src, "s_first_shift_code", "s_first_shift_cfg", "s_auto8_io")
            entry = dataclasses.replace(after_reset, ofifo=tuple(words[:n]))
            loaded = Timeline(entry, program.io, ScriptedEnv(), 1, self.params).core
            final = finish(program.runners[0], entry, self.params).final
            # OUF: the model has no underflow to flag; an output shift with no word stops it (U5)
            return [f"P20 {n} word(s) before the start: OEMPTY = {int(not loaded.ofifo)}, X = 0x{loaded.x:08x}",
                    f"P20 then a first shift of 8: DO = 0x{final.do & channels:04x}, X = 0x{final.x:08x}, "
                    f"OEMPTY = {int(not final.ofifo)}, OUF = 0"]

        def run_x(code: str, cfg: str, io: str, push: Sequence[int], label: str) -> List[str]:
            b = bench(code, cfg, io)
            for word in push:
                b.put(word)
            return [f"{label}: X = 0x{b.finish().x:08x}"]

        body = src.function("probe_ofifo")
        for call in re.finditer(r'probe_capacity\(&(\w+), "([^"]+)"\);'
                                r'|probe_word_at_rest\(&(\w+), "([^"]+)"\);'
                                r'|(probe_word_after_empty)\(\);'
                                r'|probe_before_start\((\d+)U\);'
                                r'|xfer_run_x\((\w+), sizeof\(\w+\) / sizeof\(\w+\[0\]\), &(\w+), &(\w+),\s*'
                                r'(&?\w+), (\d+)U,\s*"([^"]+)"\);', body):
            (cap_io, cap_label, rest_io, rest_label, after_empty, before, code, cfg, io, push, n,
             label) = call.groups()
            if cap_io:
                out += self.attempt(cap_label, lambda: capacity(cap_io, cap_label))
            elif rest_io:
                out += self.attempt(rest_label, lambda: word_at_rest(rest_io, rest_label))
            elif after_empty:
                out += self.attempt("P20 after empty", word_after_empty)
            elif before:
                out += self.attempt(f"P20 {before} before", lambda: before_start(int(before)))
            else:
                pushed = (src.scalar(push[1:]),) if push.startswith("&") else src.numbers(push)
                out += self.attempt(label, lambda: run_x(code, cfg, io, pushed[:int(n)], label))
        return out

    # [5] probe_alu.c

    def alu(self) -> List[str]:
        src = self.c["probe_alu.c"]
        one, end = src.words("s_one_code"), src.words("s_end_code")
        core = src.value("PROBE_CORE")
        icr, ocr = src.io("s_alu_io")
        out: List[str] = []

        def read(words: Tuple[int, ...], regs: Sequence[str], label: str) -> List[str]:
            entry = dataclasses.replace(EntryState.after_reset(self.params),
                                        **{name: src.value(value) for name, value in zip("xyab", regs)})
            # the label names the entry values the probe depends on; the others are 0
            named = dict(re.findall(r"\b([XYAB]) = 0x([0-9a-f]+)\b", label.split(", ", 1)[1]))
            for name in "XYAB":
                value = getattr(entry, name.lower())
                if int(named.get(name, "0"), 16) != value or (value and name not in named):
                    raise AssertionError(f"probe_alu.c: `{label}` does not name the entry {name} = {value:#x}")
            ccr = src.ccr(f"s_alu_cfg[{len(words) - 2}]")
            run = machine_interp.run(words, ccr, icr, ocr, entry, ScriptedEnv(), LIMIT, self.params, core=core,
                                     pub=(Reg.X,))
            if isinstance(run.outcome, NotModelled):
                raise ProbeError(run.outcome.what, run.outcome.item)
            if not isinstance(run.outcome, Finished):
                raise ProbeError(f"the task did not complete: {run.outcome}")
            f = run.final
            return [f"{label}: X = 0x{f.x:08x}, Y = 0x{f.y:08x}, A = 0x{f.a:04x}, B = 0x{f.b:04x}"]

        body = src.function("probe_alu")
        for call in re.finditer(r'alu_one\((\w+), (\w+), (\w+), (\w+), (\w+), "([^"]+)"\);'
                                r'|alu_run\((\w+), sizeof\(\w+\) / sizeof\(\w+\[0\]\), (\w+), (\w+), (\w+), (\w+),'
                                r'\s*"([^"]+)"\);', body):
            index, *one_regs, one_label = call.groups()[:6]
            code, *run_regs, run_label = call.groups()[6:]
            if index:
                words = (one[src.value(index)], end[0])
                out += self.attempt(one_label, lambda: read(words, one_regs, one_label))
            else:
                out += self.attempt(run_label, lambda: read(src.words(code), run_regs, run_label))
        return out

    # [6] probe_ram.c, the probes of BUS_CHECKED

    def ram(self) -> List[str]:
        """A program in a buffer of RAM0, RAM1 or RAM2, behind the TCM entry ``SET XL; SET XH; JMP_X``.

        The model stands for the buffers by addresses of each RAM; the readings depend on the address
        only in B6, which picks the word of the buffer the way the firmware does.  B4 read
        ``JMP_TCMn`` as counted from the window, so ``ram_put()`` leaves the returns as they are.
        """
        src = self.c["probe_ram.c"]
        core = src.value("PROBE_CORE")
        ram0 = chip.HPSYS_RAM0_BASE
        how = {Finished: "ended", Unfinished: "timeout"}

        def entry(code: str, addr: int) -> List[int]:
            words = list(src.words(code))
            words[0] |= addr & 0xFFFF
            words[1] |= addr >> 16
            return words

        def runner(tcm: Sequence[int], ram: Sequence[int], base: int, cfg: str, io: str = "s_ram_io") -> Runner:
            icr, ocr = src.io(io)

            def run(entry_: EntryState, env: ScriptedEnv, limit: int, params: Params) -> RunResult:
                return machine_interp.run(tcm, src.ccr(cfg), icr, ocr, entry_, env, limit, params, core=core,
                                          pub=(Reg.Y,), ram=ram, ram_base=base)
            return run

        def params(region: str) -> Params:
            return dataclasses.replace(self.params, fetch_hclk=FETCH_HCLK[region])

        def loop(label: str, code: str, cfg: str, region: str = "RAM0", base: int = ram0,
                 tcm: Optional[Sequence[int]] = None) -> List[str]:
            ticks = period(runner(entry("s_ram_entry", base) if tcm is None else tcm, src.words(code), base, cfg),
                           params(region))
            return [f"{label}: period {ticks * 1000}m"]

        def ended(code: str, addr: int, cfg: str, ram: Sequence[int], base: int, **script) -> RunResult:
            run = runner(entry(code, addr), ram, base, cfg)(EntryState.after_reset(self.params),
                                                             ScriptedEnv(**script), LIMIT, params("RAM0"))
            if isinstance(run.outcome, NotModelled):
                raise ProbeError(run.outcome.what, run.outcome.item)
            if type(run.outcome) not in how:
                raise ProbeError(f"the task stopped: {run.outcome}")
            return run

        def ccr_with_end0(end0: int) -> int:
            return chip.CCR["END0"].mask & (end0 << chip.CCR["END0"].lo)

        def b6() -> List[str]:
            off = next(off for off in range(src.value("RAM_WORDS") - 8)
                       for w1 in (ram0 + 4 * (off + 1),)
                       if (w1 >> 2) & 0xFF > 3 and w1 & 0xFF > 3 and (w1 >> 2) & 0xFF != w1 & 0xFF)
            addr = ram0 + 4 * off
            out = []
            for bits, end0 in (("9..2", ((addr + 4) >> 2) & 0xFF), ("7..0", (addr + 4) & 0xFF)):
                code = entry("s_ram_entry", addr)
                icr, ocr = src.io("s_ram_io")
                run = machine_interp.run(code, ccr_with_end0(end0), icr, ocr, EntryState.after_reset(self.params),
                                         ScriptedEnv(), LIMIT, params("RAM0"), core=core, ram=src.words("s_ram_end"),
                                         ram_base=addr)
                out.append(f"B6 END0 = bits {bits} of the address of RAM word 1: {how[type(run.outcome)]}, "
                           f"A = {run.final.a}")
            run = ended("s_ram_entry", ram0, "s_ram_rep_cfg", src.words("s_ram_rep"), ram0)
            out.append(f"B6 REP = 2, the RAM program adds 1 to B: {how[type(run.outcome)]}, B = {run.final.b}")
            return out

        def b7() -> List[str]:
            guard = src.words("s_ram_guard")
            out = []
            for label, addr, ram in (("B7 JMP_X to the address of RAM word 0 + 2", ram0 + 2, guard),
                                     ("B7 eight zero words, then SET A = 0x5a and the return", ram0,
                                      (0,) * 8 + guard)):
                run = ended("s_ram_entry", addr, "s_ram_cfg[0]", ram, ram0)
                out.append(f"{label}: {how[type(run.outcome)]}, A = 0x{run.final.a:04x}, error 0")
            return out

        def b8() -> List[str]:
            spin = src.value("RAM_SPIN_US") * US
            icr, ocr = src.io("s_ram_fifo_io")
            run = machine_interp.run(entry("s_ram_entry", ram0), src.ccr("s_ram_cfg[0]"), icr, ocr,
                                     EntryState.after_reset(self.params), ScriptedEnv(ofifo_put={spin: (0x1234,)}),
                                     LIMIT, params("RAM0"), core=core, ram=src.words("s_ram_fifo"), ram_base=ram0)
            if not isinstance(run.outcome, Finished):
                raise ProbeError(f"the task did not complete: {run.outcome}")
            at = max((tick, address) for tick, address in run.starts if tick < spin)[1]
            return [f"B8 SET A = FIFO in RAM, OBLOCK, OFIFO empty: running 1 at word 0 {at - ram0:+d}; a word 0x1234: "
                    f"ended, A = 0x{run.final.a:04x}"]

        def b12() -> List[str]:
            run = ended("s_ram_entry_slot", ram0, "s_ram_slot_cfg", src.words("s_ram_slot"), ram0)
            return [f"B12 B |= 0x77 after JMP_X in the TCM, B |= 0x100 after JMP_TCMn in RAM: "
                    f"{how[type(run.outcome)]}, A = 0x{run.final.a:04x}, B = 0x{run.final.b:04x}"]

        def b9(region: str) -> List[str]:
            base = src.value(f"RAM_{region}_ADDR")
            return loop(f"B9 {region} loop SET; JMP_X", "s_ram_loop", "s_ram_loop_cfg[0]", region, base)

        out = self.attempt("B6", b6)
        for psc in range(3):
            label = f"B1 RAM0 loop SET; JMP_X, PSC = {src.psc(f's_ram_loop_cfg[{psc}]')}"
            out += self.attempt(label, lambda: loop(label, "s_ram_loop", f"s_ram_loop_cfg[{psc}]"))
        out += self.attempt("B1", lambda: loop("B1 RAM0 loop SET; SET; JMP_X", "s_ram_loop_set", "s_ram_loop_cfg[0]"))
        out += self.attempt("B1", lambda: loop("B1 RAM0 loop SET; JMP -1", "s_ram_loop_rel", "s_ram_loop_cfg[0]"))
        out += self.attempt("B2", lambda: loop("B2 RAM0 loop SET; WAIT dly 20; JMP_X", "s_ram_loop_wait",
                                               "s_ram_loop_cfg[0]"))
        out += self.attempt("B3", lambda: loop("B3 round of SET, JMP_X in the TCM and JMP_TCM2 in RAM0",
                                               "s_ram_switch_ram", "s_ram_loop_cfg[0]",
                                               tcm=entry("s_ram_switch_tcm", ram0)))
        out += self.attempt("B7", b7)
        out += self.attempt("B8", b8)
        out += self.attempt("B12", b12)
        out += self.attempt("B9 RAM1", lambda: b9("RAM1"))
        out += self.attempt("B9 RAM2", lambda: b9("RAM2"))
        return out


class RecordTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.found = records()
        cls.probes = Probes()
        cls.printed = cls.probes.lines()

    def test_the_board_only_records_are_the_readings_of_the_bus_fetch_group(self):
        # between the heading of [6] and the end line, every record and nothing else
        start = self.found.index(r'\[6\] fetch from a bus address\b')
        end = self.found.index(r'\bdone\b')
        group = self.found[start + 1:end]
        self.assertEqual([pattern for pattern in group if pattern not in BUS_CHECKED], list(BOARD_ONLY))
        self.assertEqual([pattern for pattern in group if pattern in BUS_CHECKED], list(BUS_CHECKED))
        # B1 .. B15, and the two lines of B4 that are the reading of P5
        self.assertTrue(all(re.match(r"B\d+ |P5 JMP_TCM", pattern) for pattern in BOARD_ONLY))

    def test_the_fetch_of_the_type_rules_is_a_lower_bound_of_every_ram(self):
        self.assertLessEqual(Params().fetch_hclk, min(FETCH_HCLK.values()))

    def test_the_model_prints_every_checked_record(self):
        patterns = [pattern for pattern in self.found if pattern not in NOT_CHECKED and pattern not in BOARD_ONLY]
        self.assertEqual(len(patterns), len(self.printed))
        for pattern, line in zip(patterns, self.printed):
            self.assertRegex(line, pattern)

    def test_the_probes_left_out_stop_where_the_list_says(self):
        self.assertEqual(self.probes.stops, STOPS)


class ExtractionTest(unittest.TestCase):
    """The hand written probes as the test reads them from the C sources."""

    @classmethod
    def setUpClass(cls):
        cls.c = sources()

    def test_the_words_are_those_the_compiler_makes_of_the_macro_calls(self):
        toolchain = ptmc_macros.find_toolchain()
        if toolchain is None:
            self.skipTest("arm-none-eabi-gcc / arm-none-eabi-objcopy are not on PATH: the words were not "
                          "compared with what the compiler makes of the macro calls")
        for name, src in self.c.items():
            defines = [line for line in ptmc_sources.logical_lines(src.text)
                       if re.match(r"\s*#\s*define\s+\w+\s", line) and "PROBE_MEM_ADDR" not in line]
            calls = [call for items in src.code.values() for call in items]
            if not calls:
                continue
            initializer = "\n".join([f"#define PROBE_MEM_ADDR {MEM_WORD:#x}U", *defines, ",\n".join(calls)])
            compiled = ptmc_macros.compile_words(initializer, ptmc_sources.ptm_ins_h(), toolchain)
            self.assertEqual(len(compiled), len(calls), name)
            offset = 0
            for array, items in src.code.items():
                end = offset + len(items)
                self.assertEqual(tuple(compiled[offset:end]), src.words(array), f"{name}: {array}")
                offset = end

    def test_the_gated_program_is_the_code_of_gate32(self):
        # probe_fifo.c: "It is the code ptmc makes of gate32.ptm."
        ptm_program("gate32")
        _program, image = _BUILT["gate32"]
        self.assertEqual(self.c["probe_fifo.c"].words("s_gate_clear_code"), image.words)

    def test_the_timing_twins_are_the_ptm_loops_they_name(self):
        # probe_time.c: L4 is "L1 (loop_jmp.ptm) with a delay on its taken JMP", L5 "L3 (loop_skip.ptm) with
        # a delay on the JMP that is not taken", L12 and L15 "L1 (loop_jmp.ptm) with a prescaler", L10 and
        # L11 "L7 (loop_wait.ptm) with an LDM or an STM in place of the WAIT".
        src = self.c["probe_time.c"]
        psc = chip.CCR["PSC"].lo

        def image(stem: str):
            ptm_program(stem)
            return _BUILT[stem][1]

        def without_delay(array: str, index: int) -> Tuple[int, ...]:
            calls = src.calls(array)
            macro, args = calls[index]
            self.assertEqual((macro, args[-1]), ("PTM_JMP", src.value("PROBE_JMP_DLY")), f"{array}[{index}]")
            calls[index] = (macro, args[:-1] + (0,))
            return tuple(ptmc_macros.model_word(m, a) for m, a in calls)

        def config(cfg: str, stem: str) -> None:
            ptm = image(stem).config
            self.assertEqual(src.ccr(cfg), ptm.ccr_value | src.psc(cfg) << psc, cfg)
            self.assertEqual(src.io("s_loop_io"), (ptm.icr_value, ptm.ocr_value), cfg)

        self.assertEqual(without_delay("s_loop_jmp_dly", 2), image("loop_jmp").words)
        config("s_loop_jmp_dly_cfg", "loop_jmp")
        self.assertEqual(without_delay("s_loop_skip_dly", 3), image("loop_skip").words)
        config("s_loop_skip_dly_cfg", "loop_skip")
        self.assertEqual(src.words("s_loop_jmp"), image("loop_jmp").words)
        for index in range(2):
            config(f"s_loop_jmp_cfg[{index}]", "loop_jmp")
        wait = image("loop_wait").words
        self.assertEqual(wait[2], ptmc_macros.model_word("PTM_WAIT", (0, 0, 0)))
        for array, macro in (("loop_ldm", "PTM_LDM"), ("loop_stm", "PTM_STM")):
            self.assertEqual(src.calls(array)[2][0], macro)
            self.assertEqual(src.words(array)[:2] + src.words(array)[3:], wait[:2] + wait[3:], array)
        for index in range(3):
            config(f"s_loop_mem_cfg[{index}]", "loop_wait")

    def test_a_configuration_reads_into_its_fields(self):
        src = self.c["probe_fifo.c"]
        icr, ocr = src.io("s_gate16b_io")
        config = machine_interp.decode_config(src.ccr("s_gate_cfg"), icr, ocr)
        self.assertEqual((config.io.inp.fifo, config.io.inp.auto, config.io.inp.right, config.io.inp.block,
                          config.io.inp.threshold), (True, True, True, True, 16))
        self.assertEqual((config.io.out.fifo, config.io.out.auto), (True, False))
        self.assertEqual(self.c["probe_time.c"].psc("s_loop_mem_cfg[2]"), 3)
        self.assertEqual(self.c["probe_time.c"].ccr("s_loop_jmp_cfg[1]"), 3 | 3 << 16)


if __name__ == "__main__":
    unittest.main()
