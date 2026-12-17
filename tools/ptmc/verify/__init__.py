# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Translation validation checks the generated image against its source unit.

* :mod:`ptmc.verify.structure` -- the instruction words, decoded and followed
  along their own jumps, against the statements; the table from an address
  to its source operation; the time assertions counted again on the image;
* :mod:`ptmc.verify.configuration` -- every field of ``CCR``, ``ICR`` and
  ``OCR``, the channel of every pin operand, the FIFO word layout and the
  exported registers, against the instance and the channel types;
* :mod:`ptmc.verify.dynamic` -- the source level and the instruction level
  interpreter run side by side;
* :mod:`ptmc.verify.readback` -- what the generated C loads into a core, read
  back from its text, against the image.

The value of a check lies in what it does not share with the code it checks.
None of these modules imports :mod:`ptmc.backend`: an image is read through
its words and its configuration, and what a unit asks for is derived again
from the unit.  They share with the compiler only the encoding
(:mod:`ptmc.machine.isa`), the effect of an atomic step
(:mod:`ptmc.machine.step`) and the rules stated on the source program
(:mod:`ptmc.kernel.rules`, :mod:`ptmc.kernel.atom`, :mod:`ptmc.kernel.place`,
:mod:`ptmc.kernel.fifo`).  A failed check raises
:class:`~ptmc.diag.TranslationError` to report a defect in ptmc.
"""
