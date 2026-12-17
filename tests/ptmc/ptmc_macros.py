# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Translate PTM macro calls into model instructions and compare against compiled words and golden vectors.

A call is a pair of the macro name and its integer arguments.
"""

from __future__ import annotations

import json
import os
import random
import shutil
import struct
import subprocess
import sys
import tempfile
from typing import Any
from typing import Dict
from typing import Iterable
from typing import List
from typing import Optional
from typing import Sequence
from typing import Tuple

import ptmc_sources

sys.path.insert(0, os.path.join(ptmc_sources.ROOT, "tools"))

from ptmc.machine import isa  # noqa: E402

Call = Tuple[str, Tuple[int, ...]]

GOLDEN = os.path.join(os.path.dirname(__file__), "golden", "ptm_ins_vectors.json")

#: Parameters of the instruction macros, as ptm_ins.h declares them.
SIGNATURES: Dict[str, Tuple[str, ...]] = {
    "PTM_SET": ("Rd", "Rn", "Op", "Imm"),
    "PTM_JMP": ("Tgt", "Rn", "Cond", "Rm", "Dly"),
    "PTM_WAIT": ("Src", "Pol", "Dly"),
    "PTM_LDM": ("Rd", "Addr"),
    "PTM_STM": ("Rn", "Addr"),
    "PTM_LDR": ("Rd", "Rn", "Off"),
    "PTM_STR": ("Rn", "Rd", "Off"),
    "PTM_IO": ("Iocnt", "Om", "On", "Dly"),
}

_REG = (range(16),)
_XY = (range(2),)
_X_TO_YH = (range(8),)
_DLY6 = (range(64),)
_SINGLE_OUT = (range(1), range(16, 64))
_ADDR = (range(0, 0x80000000, 4),)
_OFF = (range(-0x8000, 0x8000),)

#: Arguments ptm_ins.h documents for each parameter, as ranges: the operand
#: groups, the parameter comments of the macros, and for ``Addr`` the bits the
#: macro keeps.  Same order as :data:`SIGNATURES`.
DOMAINS: Dict[str, Tuple[Tuple[range, ...], ...]] = {
    "PTM_SET": (_REG, _REG, (range(11),), (range(-0x8000, 0x10000),)),
    "PTM_JMP": ((range(-127, 128), range(128, 256), range(256, 258)), _REG, (range(8),), _REG, _DLY6),
    "PTM_WAIT": ((range(208), range(216, 220), range(224, 256)), (range(2),), (range(0x10000),)),
    "PTM_LDM": (_XY, _ADDR),
    "PTM_STM": (_XY, _ADDR),
    "PTM_LDR": (_X_TO_YH, _XY, _OFF),
    "PTM_STR": (_X_TO_YH, _XY, _OFF),
    "PTM_IO": ((range(17), range(32, 49)), _SINGLE_OUT, _SINGLE_OUT, _DLY6),
}

#: Calls with an argument outside :data:`DOMAINS`.  The macro takes it without
#: a diagnostic and masks what does not fit the field; :func:`instruction`
#: builds an instruction from the call, and the model has to refuse to encode it.
REJECTED_CALLS: Tuple[Call, ...] = (
    ("PTM_LDM", (0, 0xDEADBEEF)),  # example/hal/ptm/ptm_multi/src/main.c
    ("PTM_LDM", (0, 0x20000002)),
    ("PTM_LDM", (2, 0x20000000)),
    ("PTM_STM", (1, 0x80000000)),
    ("PTM_STM", (1, 0x20000001)),
    ("PTM_STM", (15, 0x20000000)),
    ("PTM_SET", (0, 0, 6, 0x12345)),
    ("PTM_SET", (0, 0, 6, -0x8001)),
    ("PTM_JMP", (-128, 15, 0, 15, 0)),
    ("PTM_JMP", (-200, 15, 0, 15, 0)),
    ("PTM_JMP", (258, 15, 0, 15, 0)),
    ("PTM_JMP", (0x380, 15, 0, 15, 0)),
    ("PTM_JMP", (1024, 15, 0, 15, 0)),
    ("PTM_JMP", (0, 15, 0, 15, 64)),
    ("PTM_WAIT", (0, 2, 0)),
    ("PTM_WAIT", (0, 0, 0x10000)),
    ("PTM_LDR", (8, 0, 0)),
    ("PTM_LDR", (0, 2, 0)),
    ("PTM_LDR", (0, 0, 0x8000)),
    ("PTM_LDR", (0, 0, -0x8001)),
    ("PTM_STR", (12, 1, 0)),
    ("PTM_STR", (0, 3, 0)),
    ("PTM_STR", (0, 0, 0x10000)),
    ("PTM_IO", (17, 0, 0, 0)),
    ("PTM_IO", (31, 0, 0, 0)),
    ("PTM_IO", (49, 0, 0, 0)),
    ("PTM_IO", (64, 0, 0, 0)),
    ("PTM_IO", (0, 0, 0, 64)),
)

#: Calls with an argument that is the code of no operand: there is no register
#: 16, no operation 11, no condition 8, no WAIT source 208, no single output 1.
#: The macro masks or encodes the code all the same; :func:`instruction` finds
#: no operand of the model to build an instruction from (:class:`NoOperand`).
UNDEFINED_CALLS: Tuple[Call, ...] = (
    ("PTM_SET", (16, 0, 6, 0)),
    ("PTM_SET", (0, 16, 6, 0)),
    ("PTM_SET", (0, 0, 11, 0)),
    ("PTM_SET", (0, 0, 16, 0)),
    ("PTM_JMP", (0, 16, 0, 15, 0)),
    ("PTM_JMP", (0, 15, 8, 15, 0)),
    ("PTM_JMP", (0, 15, 0, 16, 0)),
    ("PTM_WAIT", (208, 0, 0)),
    ("PTM_WAIT", (223, 0, 0)),
    ("PTM_WAIT", (256, 0, 0)),
    ("PTM_IO", (0, 1, 0, 0)),
    ("PTM_IO", (0, 0, 15, 0)),
    ("PTM_IO", (0, 64, 0, 0)),
)

#: Seed and size of the random part of the golden vectors.
GOLDEN_SEED = 0x50544D31
GOLDEN_RANDOM_PER_MACRO = 48


# ---- calls --------------------------------------------------------------------


def boundary_calls() -> List[Call]:
    """One parameter at a time at each end of each of its ranges, then all of them at the top."""
    calls: List[Call] = []
    for macro, domains in DOMAINS.items():
        low = tuple(domain[0][0] for domain in domains)
        calls.append((macro, low))
        for index, domain in enumerate(domains):
            for span in domain:
                for value in (span[0], span[-1]):
                    calls.append((macro, low[:index] + (value,) + low[index + 1:]))
        calls.append((macro, tuple(domain[-1][-1] for domain in domains)))
    return list(dict.fromkeys(calls))


def random_calls(seed: int, per_macro: int) -> List[Call]:
    """``per_macro`` calls of every macro drawn from :data:`DOMAINS`, the ends of the ranges favoured."""
    rng = random.Random(seed)

    def draw(domain: Tuple[range, ...]) -> int:
        span = rng.choice(domain)
        if rng.random() < 0.25:
            return rng.choice((span[0], span[-1]))
        return span[rng.randrange(len(span))]

    return [
        (macro, tuple(draw(domain) for domain in domains))
        for macro, domains in DOMAINS.items()
        for _ in range(per_macro)
    ]


def golden_calls() -> List[Call]:
    """The calls the golden vectors are made of."""
    return list(dict.fromkeys(boundary_calls() + random_calls(GOLDEN_SEED, GOLDEN_RANDOM_PER_MACRO)))


def unaccepted_calls() -> List[Call]:
    """The calls the golden file records under ``rejected``, each with the word the macro gives it."""
    return list(REJECTED_CALLS + UNDEFINED_CALLS)


# ---- from a call to the model -------------------------------------------------


class NoOperand(ValueError):
    """An argument of a call is the code of no operand of the model."""


def _member(members: Any, code: int) -> Any:
    try:
        return members(code)
    except ValueError:
        raise NoOperand(f"no {members.__name__} has code {code}") from None


def _imm(imm: int) -> int:
    # "Considered as a signed value for add operation", example -30: a negative
    # argument stands for its 16 bit two's complement pattern.
    return imm + 0x10000 if -0x8000 <= imm < 0 else imm


def _target(tgt: int) -> isa.Target:
    # "Target selected from PTM target macros, or 8-bit signed offset from -127 to 127":
    # JMP_TCMn is 128 + n, JMP_X 256, JMP_Y 257, and what is none of these is an offset.
    if 128 <= tgt < 256:
        return isa.Tcm(tgt - 128)
    if tgt in (256, 257):
        return isa.Via(isa.Reg(tgt - 256))
    return isa.Rel(tgt)


def _shift(iocnt: int) -> isa.Shift:
    # IO_PUSHn is n, IO_PULLn is 32 + n.
    direction = isa.ShiftDir.PULL if iocnt >= 32 else isa.ShiftDir.PUSH
    return isa.Shift(direction, iocnt - direction.value)


def _out(code: int) -> Optional[isa.Out]:
    # IO_NOP is 0; IO_OUTn_R, _L and _H are 16 + n, 32 + n and 48 + n.
    if code == 0:
        return None
    return isa.Out(code % 16, _member(isa.OutAct, code - code % 16))


def instruction(macro: str, args: Sequence[int]) -> isa.Instruction:
    """Model instruction a call stands for.

    :raises NoOperand: an argument is the code of no operand of the model.
        Other arguments outside :data:`DOMAINS` give an instruction the model
        refuses to encode.
    """
    if macro == "PTM_SET":
        rd, rn, op, imm = args
        return isa.Set(_member(isa.Reg, rd), _member(isa.Reg, rn), _member(isa.Op, op), _imm(imm))
    if macro == "PTM_JMP":
        tgt, rn, cond_code, rm, dly = args
        cond = _member(isa.Cond, cond_code)
        # "Rn: register ..., or certain IO input ..., or certain event": PTM_INn and PTM_EVTn are n.
        tests_number = cond in (isa.Cond.EQCH, isa.Cond.EQEVT)
        return isa.Jmp(_target(tgt), rn if tests_number else _member(isa.Reg, rn), cond, _member(isa.Reg, rm), dly)
    if macro == "PTM_WAIT":
        src, pol, dly = args
        return isa.Wait(_member(isa.WaitSrc, src), pol, dly)
    if macro == "PTM_LDM":
        rd, addr = args
        return isa.Ldm(_member(isa.Reg, rd), addr)
    if macro == "PTM_STM":
        rn, addr = args
        return isa.Stm(_member(isa.Reg, rn), addr)
    if macro == "PTM_LDR":
        rd, base, off = args
        return isa.Ldr(_member(isa.Reg, rd), _member(isa.Reg, base), off)
    if macro == "PTM_STR":
        rn, base, off = args
        return isa.Str(_member(isa.Reg, rn), _member(isa.Reg, base), off)
    if macro == "PTM_IO":
        iocnt, om, on, dly = args
        return isa.Io(_shift(iocnt), _out(om), _out(on), dly)
    raise ValueError(f"unknown macro {macro}")


def model_word(macro: str, args: Sequence[int]) -> int:
    """Word the model gives a call."""
    return isa.encode(instruction(macro, args))


def model_mismatches(vectors: Iterable[Sequence[Any]]) -> List[str]:
    """``(macro, arguments, word of the C macro)`` vectors the model does not reproduce, one line each."""
    lines = []
    for macro, args, word in vectors:
        try:
            got = f"{model_word(macro, args):08X}"
        except ValueError as error:
            got = f"refused ({error})"
        if got != f"{word:08X}":
            lines.append(f"{call_text(macro, args)}: macro {word:08X}, model {got}")
    return lines


# ---- from a call to the word of the C macro -----------------------------------


def call_text(macro: str, args: Sequence[int]) -> str:
    """C text of a call."""
    return f"{macro}({', '.join(f'{a:#x}U' if a > 0x7FFFFFFF else str(a) for a in args)})"


def find_toolchain() -> Optional[Tuple[str, str]]:
    """``(arm-none-eabi-gcc, arm-none-eabi-objcopy)`` from ``PATH``, or ``None`` when either is missing."""
    gcc = shutil.which("arm-none-eabi-gcc")
    objcopy = shutil.which("arm-none-eabi-objcopy")
    return (gcc, objcopy) if gcc and objcopy else None


def evaluate(calls: Sequence[Call], header: str, toolchain: Tuple[str, str]) -> List[int]:
    """Words the macros of ``header`` give ``calls``, computed by the cross compiler."""
    words = compile_words("\n".join(f"    {call_text(macro, args)}," for macro, args in calls), header, toolchain)
    if len(words) != len(calls):
        raise RuntimeError(f".rodata holds {len(words)} words, expected {len(calls)}")
    return words


def compile_words(initializer: str, header: str, toolchain: Tuple[str, str]) -> List[int]:
    """Words of ``const uint32_t v[] = { initializer };``, computed by the cross compiler.

    The array is compiled with ``header`` included, to an object file, and
    read back from its ``.rodata`` section.
    """
    gcc, objcopy = toolchain
    source = "\n".join(
        ["#include <stdint.h>", f'#include "{os.path.basename(header)}"', "const uint32_t v[] = {", initializer,
         "};", ""]
    )
    with tempfile.TemporaryDirectory(prefix="ptmc_macros_") as work:
        with open(os.path.join(work, "v.c"), "w", encoding="utf-8") as stream:
            stream.write(source)
        # WIN32 keeps ptm_ins.h from including register.h; the header is empty without PTM1_BASE.
        _run([gcc, "-c", "-std=gnu11", "-DWIN32", "-DPTM1_BASE=0x50000000u",
              "-I", os.path.dirname(os.path.abspath(header)), "v.c", "-o", "v.o"], work)
        _run([objcopy, "-O", "binary", "-j", ".rodata", "v.o", "v.bin"], work)
        with open(os.path.join(work, "v.bin"), "rb") as stream:
            data = stream.read()
    if len(data) % 4:
        raise RuntimeError(f".rodata holds {len(data)} bytes, which is not a number of words")
    return list(struct.unpack(f"<{len(data) // 4}I", data))


def _run(command: List[str], cwd: str) -> None:
    result = subprocess.run(command, cwd=cwd, capture_output=True, text=True)
    if result.returncode != 0:
        raise RuntimeError(f"{' '.join(command)} failed:\n{result.stderr}")


# ---- golden vectors -----------------------------------------------------------


def load_golden(path: str = GOLDEN) -> Dict[str, Any]:
    """Golden file as ``{"fingerprints": {macro: sha256}, "vectors": [...], "rejected": [...]}``.

    A vector is ``(macro, arguments, word)`` with the word as an integer.
    """
    with open(path, encoding="utf-8") as stream:
        golden = json.load(stream)
    for key in ("vectors", "rejected"):
        golden[key] = [(macro, tuple(args), int(word, 16)) for macro, args, word in golden[key]]
    return golden


def write_golden(path: str, fingerprints: Dict[str, str], vectors: Sequence[Tuple[str, Sequence[int], int]],
                 rejected: Sequence[Tuple[str, Sequence[int], int]]) -> None:
    """Write the golden file, one vector per line so that a diff reads well."""

    def rows(entries: Sequence[Tuple[str, Sequence[int], int]]) -> str:
        return ",\n".join(
            f"    {json.dumps([macro, list(args), f'{word:08X}'])}" for macro, args, word in entries
        )

    text = (
        "{\n"
        '  "header": "drivers/Include/ptm_ins.h",\n'
        '  "fingerprints": {\n'
        + ",\n".join(f"    {json.dumps(name)}: {json.dumps(digest)}" for name, digest in sorted(fingerprints.items()))
        + "\n  },\n"
        '  "vectors": [\n' + rows(vectors) + "\n  ],\n"
        '  "rejected": [\n' + rows(rejected) + "\n  ]\n"
        "}\n"
    )
    with open(path, "w", encoding="utf-8", newline="\n") as stream:
        stream.write(text)


def stale_fingerprints(header_text: str, golden: Dict[str, Any]) -> List[str]:
    """Macros whose source text is not the one the golden vectors were taken from.

    Covers a macro that changed, one that disappeared and one that is new.
    """
    current = ptmc_sources.macro_fingerprints(header_text)
    recorded = golden["fingerprints"]
    return sorted(name for name in set(current) | set(recorded) if current.get(name) != recorded.get(name))
