#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Regenerate the golden files of ``tests/ptmc/golden``.

``ptm_ins_vectors.json`` holds the words the instruction macros of
``drivers/Include/ptm_ins.h`` give a fixed list of calls, and the fingerprint
of the source text of each macro.  ``ptm_programs.json`` holds the words of
the hand written programs of the regression corpus (``ptmc_corpus.CORPUS``),
with the fingerprint of the initializer each was compiled from and of the
definitions of the header.  Regenerate them after a deliberate change to the
macros or to one of those programs, in the SDK environment (``export.sh`` /
``export.ps1``), and review the diff::

    python tests/ptmc/regen_golden.py

The words come from ``arm-none-eabi-gcc``, never from the model or from the
compiler under test: a model that disagrees with the new words then fails
``test_ptmc_macros.py``, and a corpus program that no longer lays out to
them fails ``test_ptmc_regression.py``.
"""

from __future__ import annotations

import sys

import ptmc_corpus
import ptmc_macros
import ptmc_programs
import ptmc_sources


def main() -> int:
    toolchain = ptmc_macros.find_toolchain()
    if toolchain is None:
        print("arm-none-eabi-gcc and arm-none-eabi-objcopy are not on PATH; load the SDK environment first",
              file=sys.stderr)
        return 1
    # Always read the committed in-tree header (ignoring PTMC_TEST_PTM_INS_H) so
    # a stray test override cannot corrupt the checked-in golden vectors.
    header = ptmc_sources.TREE_PTM_INS_H
    calls = ptmc_macros.golden_calls()
    rejected = ptmc_macros.unaccepted_calls()
    words = ptmc_macros.evaluate(calls + rejected, header, toolchain)
    vectors = [(macro, args, word) for (macro, args), word in zip(calls + rejected, words)]
    ptmc_macros.write_golden(
        ptmc_macros.GOLDEN,
        ptmc_sources.macro_fingerprints(ptmc_sources.read_text(header)),
        vectors[:len(calls)],
        vectors[len(calls):],
    )
    print(f"{ptmc_macros.GOLDEN}: {len(calls)} vectors, {len(rejected)} rejected calls, from {header}")
    programs = [
        (program.source, program.array, ptmc_programs.compiled_words(program.source, program.array, toolchain))
        for program in ptmc_corpus.CORPUS
    ]
    ptmc_programs.write_golden(ptmc_programs.GOLDEN, ptmc_sources.read_text(header), programs)
    print(f"{ptmc_programs.GOLDEN}: {len(programs)} programs")
    return 0


if __name__ == "__main__":
    sys.exit(main())
