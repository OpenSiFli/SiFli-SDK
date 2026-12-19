# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""ptmc: compiler for the PTM language of the SF32LB57x Parallel Task Machine, and assembler for its instructions.

* :mod:`ptmc.driver` -- the compiler, a ``.ptm`` source file to its generated files;
* :mod:`ptmc.asm` -- the assembler, ``.pasm`` source text to instruction words;
* :mod:`ptmc.files` -- the files generated from a ``.pasm`` file: ``.c``, ``.h`` and ``.lst``;
* :mod:`ptmc.machine` -- the machine model, the instruction set and the disassembler included.

The package depends on the Python standard library only.  It does not import
SCons or click and never reads the SDK C headers at run time: what it knows
about the hardware is restated in :mod:`ptmc.machine` and kept in step with
``drivers/Include/ptm_ins.h`` and ``drivers/cmsis/sf32lb57x/ptm.h`` by the
tests under ``tests/ptmc``.  ``sdk.py ptm`` (``tools/sdk_py_actions/ptm_ext.py``)
and ``env.PtmProgram()`` / ``env.PtmAsm()`` (``tools/build/ptm.py``) are its
front ends.  The assembler uses :mod:`ptmc.machine.isa` and
:mod:`ptmc.machine.disasm` only, so it runs without importing the compiler.
"""
