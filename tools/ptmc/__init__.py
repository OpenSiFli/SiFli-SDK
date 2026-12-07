# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""ptmc: tools for the instruction words of the SF32LB57x Parallel Task Machine (PTM).

* :mod:`ptmc.machine` -- the instruction set and the disassembler;
* :mod:`ptmc.asm` -- the assembler, ``.pasm`` source text to instruction words;
* :mod:`ptmc.files` -- the files generated from a ``.pasm`` file: ``.c``, ``.h`` and ``.lst``.

The package depends on the Python standard library only.  It does not import
SCons or click and never reads the SDK C headers at run time: what it knows
about the hardware is restated in :mod:`ptmc.machine.isa` after
``drivers/Include/ptm_ins.h``.  ``sdk.py ptm`` (``tools/sdk_py_actions/ptm_ext.py``)
and ``env.PtmAsm()`` (``tools/build/ptm.py``) are its two front ends.
"""
