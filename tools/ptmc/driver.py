# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""One source file through the whole compiler: what the build and the command line call.

Each ``.ptm`` file is one compilation unit.
:func:`compile_source` runs :func:`ptmc.frontend.lower`,
:func:`ptmc.pipeline.build` (translation validation included) and
:func:`ptmc.artifacts.generate`, reads the load back from the generated C
(:mod:`ptmc.verify.readback`), and returns the text of the three generated
files; :func:`check_source` stops before the files.  Either raises
:class:`~ptmc.diag.PtmcError` with every diagnostic of the pass that found
errors, and :func:`render_error` makes them text with their source lines.

Positions name the source by its base name, ``cam.ptm`` for
``/work/src/cam.ptm``: the generated files hold no path of the host, and a
diagnostic reads the same wherever the build runs.  The generated files are
``<stem>.ptm.c``, ``<stem>.ptm.h`` and ``<stem>.ptm.lst``, the stem being the
base name without ``.ptm``.

:func:`read_source` and :func:`write_files` fix the bytes on the disk: the
source is UTF-8 with any line ending and an optional byte order mark, a
generated file is UTF-8 with ``\\n``.
"""

from __future__ import annotations

import os
from typing import Dict
from typing import List
from typing import Optional
from typing import Tuple

from . import artifacts
from . import frontend
from . import pipeline
from . import render
from .diag import PtmcError
from .machine.params import Params
from .verify import readback

SUFFIX = ".ptm"


def stem(file: str) -> str:
    """The name the generated files of the source ``file`` start with: ``cam`` for ``src/cam.ptm``.

    :raises ValueError: the file does not end in ``.ptm``, or its stem cannot start a file name of
        :func:`ptmc.artifacts.generate`.
    """
    name = os.path.basename(file)
    if not name.endswith(SUFFIX) or name == SUFFIX:
        raise ValueError(f"{file}: a PTM source file is named <stem>{SUFFIX}")
    base = name[:-len(SUFFIX)]
    if not artifacts.STEM.fullmatch(base):
        raise ValueError(f"{file}: the stem {base!r} cannot start the name of a generated file: a stem is made of "
                         "the ASCII letters and digits, `_`, `.` and `-`, and starts with a letter, a digit or `_`")
    return base


def build_source(text: str, file: str, dynamic: bool = False, params: Params = Params()
                 ) -> Tuple[Dict[str, str], Optional[str]]:
    """The generated files of :func:`compile_source`, and the line a build prints about where the program runs.

    The line is None for a program in the TCM; for one in RAM it says so, how many words each place takes
    and why: ``scan.ptm: `s`: 4 words in TCM, 43 words in RAM (the program does not fit the 16 words of a
    TCM window)``.

    :raises: as :func:`compile_source`
    """
    name = os.path.basename(file)
    base = stem(name)
    lowered = frontend.lower(text, name, params)
    image = pipeline.build(lowered.unit, params=params, dynamic=dynamic)
    files = artifacts.generate(lowered.unit, image, base, frontend.sources(text, name), lowered.placed)
    readback.check(files[f"{base}.ptm.c"], files[f"{base}.ptm.h"], image, base)
    line = None
    if image.ram:
        line = (f"{name}: `{image.name}`: {len(image.words)} words in TCM, {len(image.ram)} words in RAM "
                f"({image.placement.why})")
    return files, line


def compile_source(text: str, file: str, dynamic: bool = False, params: Params = Params()) -> Dict[str, str]:
    """The three generated files of the source ``text`` of ``file``, by file name, ``.c``, ``.h``, ``.lst``.

    :param file: the source file; only its base name is used
    :param dynamic: also compare the two interpreters on generated scenarios
    :param params: the answers to the open points of the machine model
    :raises PtmcError: the source has errors.
    :raises ValueError: ``file`` is no name of a PTM source file (:func:`stem`), or ``params`` sets an
        unsupported compiler target assumption.
    :raises InternalError: two parts of ptmc disagree about the program, a defect of ptmc.
    """
    return build_source(text, file, dynamic, params)[0]


def check_source(text: str, file: str, dynamic: bool = False, params: Params = Params()) -> None:
    """Check the source ``text`` of ``file`` as :func:`compile_source` does, and write nothing.

    The names the generated files give the C side are checked too (E10xx): a source that passes
    the check compiles.

    :raises PtmcError: the source has errors.
    :raises ValueError: see :func:`compile_source`.
    """
    compile_source(text, file, dynamic, params)


def render_error(error: PtmcError, text: str, file: str) -> str:
    """Every diagnostic of ``error`` as text, with the lines of the source ``text`` of ``file`` they are about."""
    return render.render_all(error.diagnostics, frontend.sources(text, os.path.basename(file)))


def read_source(path: str) -> str:
    """Text of the source file ``path``: UTF-8 with or without a byte order mark, every line ending read as ``\\n``."""
    with open(path, encoding="utf-8-sig") as stream:
        return stream.read()


def unreadable(path: str, error: Exception) -> str:
    """One line on why :func:`read_source` failed on ``path``; it names the encoding when that is the reason."""
    hint = "; a PTM source file is UTF-8" if isinstance(error, UnicodeDecodeError) else ""
    return f"cannot read {path}: {error}{hint}"


def write_files(files: Dict[str, str], directory: str) -> List[str]:
    """Write ``files`` (name -> text) into ``directory`` as UTF-8 with ``\\n``; the paths written, in order."""
    written = []
    for name, text in files.items():
        path = os.path.join(directory, name)
        with open(path, "wb") as stream:
            stream.write(text.encode("utf-8"))
        written.append(path)
    return written
