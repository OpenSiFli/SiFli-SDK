# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Back end: a unit of kernel IR as what is loaded into a core.

* :mod:`ptmc.backend.config` -- the values of ``CCR``, ``ICR`` and ``OCR``, and the channel bases
  the pin bindings ask for;
* :mod:`ptmc.backend.layout` -- addresses, jumps, instruction words and where each word comes from.

The back end decides nothing about a program: how many words a construct
takes and how a proc ends is :mod:`ptmc.kernel.rules`, and which instruction
a step is :mod:`ptmc.kernel.atom`.
"""
