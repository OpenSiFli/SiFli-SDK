# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Run generated C with a host compiler, the SDK's bf0_hal_ptm.h and HAL stubs.

The stub header skips the CMSIS dependencies. The RAM harness includes
the generated C to inspect its buffer at the barrier and after loading.
"""

from __future__ import annotations

import os
import re
import shutil
import subprocess
import tempfile
from dataclasses import dataclass
from typing import Dict
from typing import List
from typing import Mapping
from typing import Optional
from typing import Sequence
from typing import Tuple

import ptmc_sources

HAL_DEF_H = os.path.join(ptmc_sources.ROOT, "drivers", "Include", "bf0_hal_def.h")
INCLUDE = os.path.join(ptmc_sources.ROOT, "drivers", "Include")
CC_ENV = "PTMC_TEST_CC"

#: Flags the generated C has to compile with and give no warning.
CFLAGS = ("-std=c99", "-Wall", "-Wextra", "-Werror")

NO_CC = (f"no host C compiler: neither ${CC_ENV} nor `cc` is found on PATH, so the generated C is not "
         "compiled; the text of the generated files is still checked")


def find_cc() -> Optional[str]:
    """The host C compiler: ``$PTMC_TEST_CC``, else ``cc`` from ``PATH``; None when there is none."""
    given = os.environ.get(CC_ENV)
    return shutil.which(given) if given else shutil.which("cc")


def _guard(path: str) -> str:
    match = re.search(r"^\s*#\s*ifndef\s+(\w+)", ptmc_sources.read_text(path), re.M)
    if match is None:
        raise ValueError(f"{path} has no include guard")
    return match.group(1)


def hal_status() -> Dict[str, int]:
    """``HAL_StatusTypeDef`` of ``bf0_hal_def.h``: enumerator -> value."""
    text = ptmc_sources.read_text(HAL_DEF_H)
    body = re.search(r"typedef\s+enum\s*\{(?P<body>[^}]*)\}\s*HAL_StatusTypeDef\s*;", text)
    if body is None:
        raise ValueError(f"{HAL_DEF_H} does not define HAL_StatusTypeDef")
    body_text = re.sub(r"/\*.*?\*/|//[^\n]*", "", body.group("body"), flags=re.S)
    return {name: int(value, 0) for name, value in re.findall(r"(\w+)\s*=\s*(0[xX][0-9a-fA-F]+|\d+)", body_text)}


def struct_members(type_name: str) -> List[str]:
    """Members of the struct ``type_name`` of ``bf0_hal_ptm.h``, in order."""
    text = re.sub(r"/\*.*?\*/|//[^\n]*", "", ptmc_sources.read_text(ptmc_sources.HAL_PTM_H), flags=re.S)
    body = re.search(r"typedef\s+struct\s*\{(?P<body>[^}]*)\}\s*" + type_name + r"\s*;", text)
    if body is None:
        raise ValueError(f"bf0_hal_ptm.h does not define {type_name}")
    return re.findall(r"\b\w+\s+(\w+)\s*;", body.group("body"))


def stub_header() -> str:
    """Text of the stand-in ``bf0_hal.h``."""
    status = ",\n".join(f"    {name} = {value}" for name, value in hal_status().items())
    return "\n".join([
        "#ifndef PTMC_TEST_BF0_HAL_H",
        "#define PTMC_TEST_BF0_HAL_H",
        "#include <stddef.h>",
        "#include <stdint.h>",
        f"#define {_guard(HAL_DEF_H)}",
        f"#define {_guard(ptmc_sources.TREE_PTM_INS_H)}",
        "#ifndef PTMC_TEST_NO_PTM",
        "#define HAL_PTM_MODULE_ENABLED",
        "#endif",
        "typedef enum", "{", status, "} HAL_StatusTypeDef;",
        "typedef struct PTM_TypeDef PTM_TypeDef;",
        "extern uint32_t stub_ram_base;",
        "extern uint32_t stub_ram_end;",
        "#define HPSYS_RAM0_BASE stub_ram_base",
        "#define HPSYS_RAM_END stub_ram_end",
        "void stub_dsb(void);",
        "#define __DSB() stub_dsb()",
        '#include "bf0_hal_ptm.h"',
        "#endif",
        "",
    ])


def stub_source() -> str:
    """Text of the HAL stubs that print each call."""

    def members(var: str, type_name: str) -> List[str]:
        return [f'    printf("member {member} %u\\n", (unsigned){var}->{member});'
                for member in struct_members(type_name)]

    return "\n".join([
        "#include <stdio.h>",
        "#include <string.h>",
        '#include "bf0_hal.h"',
        "",
        'const char *stub_fail = "";',
        "HAL_StatusTypeDef stub_status = HAL_OK;",
        "PTM_CoreHandleTypeDef *stub_handle = NULL;",
        "uint32_t stub_ram_base = 0U;",
        "uint32_t stub_ram_end = 0U;",
        "void (*stub_on_dsb)(void) = NULL;",
        "",
        "static HAL_StatusTypeDef finish(const char *call)",
        "{",
        "    return (strcmp(call, stub_fail) == 0) ? stub_status : HAL_OK;",
        "}",
        "",
        "HAL_StatusTypeDef HAL_PTM_CoreLoadCode(PTM_CoreHandleTypeDef *hcore, const uint32_t *code, uint32_t words)",
        "{",
        "    uint32_t i;",
        '    printf("call load %d %lu\\n", hcore == stub_handle, (unsigned long)words);',
        "    for (i = 0U; i < words; i++)",
        "    {",
        '        printf("word %lu\\n", (unsigned long)code[i]);',
        "    }",
        '    return finish("load");',
        "}",
        "",
        "HAL_StatusTypeDef HAL_PTM_CoreConfig(PTM_CoreHandleTypeDef *hcore, const PTM_CoreCfgTypeDef *cfg)",
        "{",
        '    printf("call config %d\\n", hcore == stub_handle);',
        *members("cfg", "PTM_CoreCfgTypeDef"),
        '    return finish("config");',
        "}",
        "",
        "HAL_StatusTypeDef HAL_PTM_CoreConfigIo(PTM_CoreHandleTypeDef *hcore, const PTM_IoFifoInitTypeDef *cfg)",
        "{",
        '    printf("call io %d\\n", hcore == stub_handle);',
        *members("cfg", "PTM_IoFifoInitTypeDef"),
        '    return finish("io");',
        "}",
        "",
        "HAL_StatusTypeDef HAL_PTM_CoreStop(PTM_CoreHandleTypeDef *hcore)",
        "{",
        '    printf("call stop %d\\n", hcore == stub_handle);',
        '    return finish("stop");',
        "}",
        "",
        "void stub_dsb(void)",
        "{",
        '    printf("call dsb 1\\n");',
        "    if (stub_on_dsb != NULL)",
        "    {",
        "        stub_on_dsb();",
        "    }",
        "}",
        "",
        "HAL_StatusTypeDef HAL_PTM_CoreReset(PTM_CoreHandleTypeDef *hcore)",
        "{",
        '    printf("call reset %d\\n", hcore == stub_handle);',
        '    return finish("reset");',
        "}",
        "",
    ])


def _main(unit: str, stem: str, regs: Sequence[str], channel: Optional[str]) -> str:
    """The test program for instance ``unit``, whose header names ``regs`` and, if given, ``channel``."""
    prefix = f"PTMP_{unit.upper()}"
    consts = [
        f'    printf("core %lu\\n", (unsigned long){prefix}_CORE);',
        f'    printf("core_any %d\\n", (int)({prefix}_CORE == PTM_CORE_ANY));',
        f'    printf("words %lu\\n", (unsigned long){prefix}_TCM_WORDS);',
        *(f'    printf("enum {name} %d\\n", (int)PTM_REG_{name});' for name in ("X", "Y", "A", "B")),
        *(f'    printf("reg {reg} %d\\n", (int){prefix}_REG_{reg.upper()});' for reg in regs),
        f"#ifdef {prefix}_OUT_CHANNELS",
        f'    printf("out %lu\\n", (unsigned long){prefix}_OUT_CHANNELS);',
        "#else",
        '    printf("out none\\n");',
        "#endif",
    ]
    unpack = ['    printf("window none\\n");']
    if channel is not None:
        window = f"{prefix}_{channel.upper()}"
        consts += [
            f"#ifdef {window}_WINDOW_SAMPLES",
            f'    printf("samples %lu\\n", (unsigned long){window}_WINDOW_SAMPLES);',
            f'    printf("mask %lu\\n", (unsigned long){window}_WINDOW_MASK);',
            f'    printf("bits %lu\\n", (unsigned long){window}_SAMPLE_BITS);',
            "    {",
            "        unsigned long i;",
            f"        for (i = 0UL; i < {window}_WINDOW_SAMPLES; i++)",
            "        {",
            f'            printf("shift %lu\\n", (unsigned long){window}_SAMPLE_SHIFT(i));',
            "        }",
            "    }",
            "#else",
            '    printf("window none\\n");',
            "#endif",
        ]
        unpack = [
            "    unsigned long word = strtoul(argv[2], NULL, 0);",
            "    unsigned long i;",
            f"    for (i = 0UL; i < {window}_WINDOW_SAMPLES; i++)",
            "    {",
            f'        printf("sample %lu\\n", (word >> {window}_SAMPLE_SHIFT(i))',
            f"               & ((1UL << {window}_SAMPLE_BITS) - 1UL));",
            "    }",
        ]
    return "\n".join([
        "#include <stdio.h>",
        "#include <stdlib.h>",
        "#include <string.h>",
        f'#include "{stem}.ptm.h"',
        "",
        "extern const char *stub_fail;",
        "extern HAL_StatusTypeDef stub_status;",
        "extern PTM_CoreHandleTypeDef *stub_handle;",
        "",
        "static PTM_CoreHandleTypeDef s_handle;",
        "",
        "static void load(char **argv)",
        "{",
        "    s_handle.core = (uint32_t)strtoul(argv[2], NULL, 0);",
        "    stub_fail = argv[3];",
        "    stub_status = (HAL_StatusTypeDef)atoi(argv[4]);",
        "    stub_handle = &s_handle;",
        f'    printf("return %d\\n", (int)ptmp_{unit}_load((strcmp(argv[5], "null") == 0) ? NULL : &s_handle));',
        "}",
        "",
        "static void consts(void)",
        "{",
        *consts,
        "}",
        "",
        "static void unpack(char **argv)",
        "{",
        *(unpack if channel is not None else ["    (void)argv;", *unpack]),
        "}",
        "",
        "int main(int argc, char **argv)",
        "{",
        '    if ((argc == 6) && (strcmp(argv[1], "load") == 0))',
        "    {",
        "        load(argv);",
        "    }",
        '    else if ((argc == 2) && (strcmp(argv[1], "consts") == 0))',
        "    {",
        "        consts();",
        "    }",
        '    else if ((argc == 3) && (strcmp(argv[1], "unpack") == 0))',
        "    {",
        "        unpack(argv);",
        "    }",
        "    else",
        "    {",
        "        return 2;",
        "    }",
        "    return 0;",
        "}",
        "",
    ])


def _ram_main(unit: str, stem: str) -> str:
    """The test program of a program in RAM: ``load <core> <fail> <status> <where>``.

    ``where`` puts HPSYS RAM around the buffer: ``inside``, ``exact`` (from its first byte to its last),
    ``below`` (starting one word after the buffer) or ``above`` (ending one byte before its end).
    """
    return "\n".join([
        "#include <stdio.h>",
        "#include <stdlib.h>",
        "#include <string.h>",
        f'#include "{stem}.ptm.c"',
        "",
        "extern const char *stub_fail;",
        "extern HAL_StatusTypeDef stub_status;",
        "extern PTM_CoreHandleTypeDef *stub_handle;",
        "extern void (*stub_on_dsb)(void);",
        "",
        "static PTM_CoreHandleTypeDef s_handle;",
        "",
        "static void print_ram(const char *what)",
        "{",
        "    uint32_t i;",
        f"    for (i = 0U; i < PTMP_{unit.upper()}_RAM_WORDS; i++)",
        "    {",
        '        printf("%s %lu\\n", what, (unsigned long)s_ram[i]);',
        "    }",
        "}",
        "",
        "static void on_dsb(void)",
        "{",
        '    print_ram("dsbram");',
        "}",
        "",
        "int main(int argc, char **argv)",
        "{",
        "    uint32_t address = (uint32_t)(uintptr_t)s_ram;",
        "    uint32_t last = address + (uint32_t)sizeof(s_ram) - 1U;",
        '    if ((argc != 6) || (strcmp(argv[1], "load") != 0))',
        "    {",
        "        return 2;",
        "    }",
        "    s_handle.core = (uint32_t)strtoul(argv[2], NULL, 0);",
        "    stub_fail = argv[3];",
        "    stub_status = (HAL_StatusTypeDef)atoi(argv[4]);",
        "    stub_handle = &s_handle;",
        "    stub_on_dsb = on_dsb;",
        "    stub_ram_base = (address >= 64U) ? address - 64U : 0U;",
        "    stub_ram_end = last + 64U;",
        '    if (strcmp(argv[5], "exact") == 0)',
        "    {",
        "        stub_ram_base = address;",
        "        stub_ram_end = last;",
        "    }",
        '    else if (strcmp(argv[5], "below") == 0)',
        "    {",
        "        stub_ram_base = address + 4U;",
        "    }",
        '    else if (strcmp(argv[5], "above") == 0)',
        "    {",
        "        stub_ram_end = last - 1U;",
        "    }",
        '    printf("address %lu\\n", (unsigned long)address);',
        f'    printf("return %d\\n", (int)ptmp_{unit}_load(&s_handle));',
        '    print_ram("ram");',
        "    return 0;",
        "}",
        "",
    ])


class CompileError(AssertionError):
    """The host compiler refused the generated C, or warned about it."""


@dataclass(frozen=True)
class Load:
    """What one call of the load function did."""

    #: The HAL functions called, in order: ``load``, ``config``, ``io``, ``reset``.
    calls: Tuple[str, ...]
    #: Whether every call got the handle the load function was given.
    same_handle: bool
    #: The ``words`` argument of ``HAL_PTM_CoreLoadCode()`` and the words it was given.
    count: Optional[int]
    words: Tuple[int, ...]
    #: Member -> value, of the structs given to ``HAL_PTM_CoreConfig()`` and ``HAL_PTM_CoreConfigIo()``.
    core_cfg: Dict[str, int]
    io_cfg: Dict[str, int]
    returned: int


@dataclass(frozen=True)
class RamLoad:
    """What one call of the load function of a program in RAM did."""

    #: The HAL functions called and ``__DSB()``, in order: ``stop``, ``dsb``, ``load``, ``config``, ``io``,
    #: ``reset``.
    calls: Tuple[str, ...]
    same_handle: bool
    #: The words given to ``HAL_PTM_CoreLoadCode()``.
    words: Tuple[int, ...]
    #: The buffer when ``__DSB()`` was called, empty when it was not, and after the load.
    at_dsb: Tuple[int, ...]
    ram: Tuple[int, ...]
    #: The address of the buffer, as the load function reads it.
    address: int
    returned: int


class Program:
    """The generated files of one unit, built with the stubs and a test program.

    With ``ram``, the program of a unit in RAM (:meth:`load_ram`).
    """

    def __init__(self, cc: str, files: Mapping[str, str], unit: str, stem: str, regs: Sequence[str] = (),
                 channel: Optional[str] = None, ram: bool = False) -> None:
        self._dir = tempfile.TemporaryDirectory(prefix="ptmc_host_c_")
        self.work = self._dir.name
        self.cc = cc
        self.stem = stem
        main = _ram_main(unit, stem) if ram else _main(unit, stem, regs, channel)
        sources = {**files, "bf0_hal.h": stub_header(), "hal_stub.c": stub_source(), "main.c": main}
        for name, text in sources.items():
            with open(os.path.join(self.work, name), "w", encoding="utf-8", newline="\n") as stream:
                stream.write(text)
        self.exe = os.path.join(self.work, "program")
        # the program of a unit in RAM includes the generated .c
        units = ("main.c", "hal_stub.c") if ram else ("main.c", f"{stem}.ptm.c", "hal_stub.c")
        self.compile("-o", self.exe, *units)

    def close(self) -> None:
        self._dir.cleanup()

    def compile(self, *args: str) -> str:
        """Run the compiler with :data:`CFLAGS` in the build directory; its output on success."""
        done = subprocess.run([self.cc, *CFLAGS, "-I", self.work, "-I", INCLUDE, *args], cwd=self.work,
                              capture_output=True, text=True)
        if done.returncode != 0 or done.stderr.strip():
            raise CompileError(f"{self.cc} {' '.join(args)}:\n{done.stderr}")
        return done.stdout

    def run(self, *args: str) -> List[str]:
        done = subprocess.run([self.exe, *args], capture_output=True, text=True, check=True)
        return done.stdout.splitlines()

    def load(self, core: int, fail: str = "-", status: int = 0, null: bool = False) -> Load:
        """Call the load function with a handle of ``core`` (or NULL); the call named ``fail`` returns ``status``."""
        calls: List[str] = []
        same = True
        count = None
        words: List[int] = []
        configs: Dict[str, Dict[str, int]] = {"config": {}, "io": {}}
        returned = None
        for line in self.run("load", str(core), fail, str(status), "null" if null else "handle"):
            what, *rest = line.split()
            if what == "call":
                calls.append(rest[0])
                same = same and rest[1] == "1"
                if rest[0] == "load":
                    count = int(rest[2])
            elif what == "word":
                words.append(int(rest[0]))
            elif what == "member":
                configs[calls[-1]][rest[0]] = int(rest[1])
            elif what == "return":
                returned = int(rest[0])
        return Load(tuple(calls), same, count, tuple(words), configs["config"], configs["io"], returned)

    def load_ram(self, core: int, where: str = "inside", fail: str = "-", status: int = 0) -> RamLoad:
        """Call the load function of a unit in RAM with HPSYS RAM put ``where`` (see :func:`_ram_main`)."""
        found: Dict[str, List[int]] = {"word": [], "dsbram": [], "ram": [], "address": [], "return": []}
        calls: List[str] = []
        same = True
        for line in self.run("load", str(core), fail, str(status), where):
            what, *rest = line.split()
            if what == "call":
                calls.append(rest[0])
                same = same and rest[1] == "1"
            elif what in found:
                found[what].append(int(rest[0]))
        return RamLoad(tuple(calls), same, tuple(found["word"]), tuple(found["dsbram"]), tuple(found["ram"]),
                       found["address"][0], found["return"][0])

    def consts(self) -> Dict[str, List[str]]:
        """What ``consts`` prints: the first word of each line -> the rest of the lines that start with it."""
        found: Dict[str, List[str]] = {}
        for line in self.run("consts"):
            key, _sep, value = line.partition(" ")
            found.setdefault(key, []).append(value)
        return found

    def unpack(self, word: int) -> List[int]:
        """The samples of FIFO word ``word``, taken apart with the constants of the header alone."""
        return [int(line.split()[1]) for line in self.run("unpack", f"0x{word:08X}")]
