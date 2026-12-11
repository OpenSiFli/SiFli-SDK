# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""The files generated from a ``.pasm`` file, and reading and writing them.

``blink.pasm`` gives ``blink.pasm.c`` (the array of instruction words),
``blink.pasm.h`` (the word count, the address of every label and the
declaration of the array) and ``blink.pasm.lst`` (the listing).  The stem
``blink`` goes into the C names ``PTMA_BLINK_*`` and ``ptma_blink_code``.

The content of the three files depends on the source text and the file name
only: no time stamp, no directory, ``\\n`` line ends on every host.
"""

from __future__ import annotations

import os
import re
from typing import Dict
from typing import List

from .asm import Program

SUFFIX = ".pasm"
GENERATED = (".c", ".h", ".lst")

_STEM = re.compile(r"[a-z][a-z0-9_]*")


def stem(path: str) -> str:
    """The stem of a source file name: ``blink`` for ``src/blink.pasm``.

    :raises ValueError: the name does not end in ``.pasm``, or the stem is no
        part of a C name.
    """
    name = os.path.basename(path)
    if not name.endswith(SUFFIX):
        raise ValueError(f"{name}: the name of a PTM assembly source file is <stem>{SUFFIX}")
    base = name[:-len(SUFFIX)]
    if not _STEM.fullmatch(base):
        raise ValueError(f"{name}: the stem `{base}` goes into C names, so it has to start with a lowercase letter "
                         "and hold only lowercase letters, digits and underscores")
    return base


def read_source(path: str) -> str:
    """The text of a source file: UTF-8, with or without a byte order mark, any line ends.

    :raises OSError: the file cannot be read.
    :raises UnicodeDecodeError: the file is not UTF-8 text.
    """
    with open(path, "rb") as source:
        data = source.read()
    return data.decode("utf-8-sig").replace("\r\n", "\n").replace("\r", "\n")


def unreadable(path: str, error: Exception) -> str:
    """One line that says why ``read_source(path)`` failed with ``error``."""
    if isinstance(error, UnicodeDecodeError):
        line = error.object[:error.start].count(b"\n") + 1
        return f"{path}:{line}: error: not UTF-8 text (byte 0x{error.object[error.start]:02X})"
    if isinstance(error, OSError) and error.strerror:
        return f"{path}: error: cannot read the file: {error.strerror}"
    return f"{path}: error: cannot read the file: {error}"


def _c_file(program: Program, name: str, base: str) -> str:
    addr_width = len(str(len(program.words) - 1))
    text_width = max(len(word.text) for word in program.words)
    rows = [f"    0x{word.value:08X}U,  /* {word.addr:>{addr_width}}: {word.text:<{text_width}}  {name}:{word.line} */"
            for word in program.words]
    return "\n".join([
        "/**",
        f" * @file {name}.c",
        f" * @brief Instruction words of the PTM program {name}",
        " *",
        f" * Generated from {name} by the PTM assembler (tools/ptmc); do not edit.",
        " */",
        "",
        f'#include "{name}.h"',
        "",
        f"const uint32_t ptma_{base}_code[PTMA_{base.upper()}_WORDS] =",
        "{",
        *rows,
        "};",
        "",
    ])


def _h_file(program: Program, name: str, base: str) -> str:
    prefix = f"PTMA_{base.upper()}_"
    defines = [(prefix + "WORDS", f"{len(program.words)}U", "Instruction words")]
    defines += [(prefix + label.name.upper(), f"{label.addr}U", f"Address of `{label.name}` ({name}:{label.line})")
                for label in program.labels]
    name_width = max(len(define[0]) for define in defines) + 4
    value_width = max(len(define[1]) for define in defines)
    guard = "__" + re.sub(r"[^A-Z0-9]", "_", name.upper()) + "_H__"
    return "\n".join([
        "/**",
        f" * @file {name}.h",
        f" * @brief Word count, label addresses and instruction words of the PTM program {name}",
        " *",
        f" * Generated from {name} by the PTM assembler (tools/ptmc); do not edit.",
        " * An address is the index of a word in the program, the first word being 0.",
        " */",
        "",
        f"#ifndef {guard}",
        f"#define {guard}",
        "",
        "#include <stdint.h>",
        "",
        "#ifdef __cplusplus",
        'extern "C" {',
        "#endif",
        "",
        *[f"#define {macro:<{name_width}}{value:>{value_width}}  /**< {doc} */" for macro, value, doc in defines],
        "",
        f"extern const uint32_t ptma_{base}_code[{prefix}WORDS];",
        "",
        "#ifdef __cplusplus",
        "}",
        "#endif",
        "",
        f"#endif /* {guard} */",
        "",
    ])


def _lst_file(program: Program, name: str) -> str:
    count = len(program.words)
    text_width = max([len("instruction")] + [len(word.text) for word in program.words])
    sources = [f"{name}:{word.line}" for word in program.words]
    source_width = max(len(source) for source in sources)
    rows = [f"; {name}: {count} word{'' if count == 1 else 's'}",
            f"addr  word      {'instruction':<{text_width}}  source"]
    for word, source in zip(program.words, sources):
        labels = " ".join(label + ":" for label in word.labels)
        rows.append(f"{word.addr:4d}  {word.value:08X}  {word.text:<{text_width}}  {source:<{source_width}}  "
                    f"{labels}".rstrip())
    return "\n".join(rows + [""])


def generate(program: Program, path: str) -> Dict[str, str]:
    """The generated files of the program assembled from ``path``: file name to text, ``.c``, ``.h``, ``.lst``.

    :raises ValueError: the file name has no valid stem, see :func:`stem`.
    """
    base = stem(path)
    name = os.path.basename(path)
    return {
        name + ".c": _c_file(program, name, base),
        name + ".h": _h_file(program, name, base),
        name + ".lst": _lst_file(program, name),
    }


def write_files(files: Dict[str, str], directory: str) -> List[str]:
    """Write the generated files into ``directory``, which has to exist; the paths written, in order.

    :raises OSError: a file cannot be written.
    """
    written = []
    for name, text in files.items():
        path = os.path.join(directory, name)
        with open(path, "w", encoding="utf-8", newline="\n") as out:
            out.write(text)
        written.append(path)
    return written
