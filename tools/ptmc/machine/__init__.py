# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Machine model of the PTM.

* :mod:`ptmc.machine.isa` -- operands, instruction formats, encode and decode;
* :mod:`ptmc.machine.disasm` -- instruction words as text;
* :mod:`ptmc.machine.chips` -- per chip parameters;
* :mod:`ptmc.machine.params` -- the open points of the model: its parameters and what it does not model;
* :mod:`ptmc.machine.state` -- the state of a core and the entry state of a run;
* :mod:`ptmc.machine.env` -- the environment of a core, the ticks of a run, its trace and its outcome;
* :mod:`ptmc.machine.step` -- the effect of one instruction, on resolved operands;
* :mod:`ptmc.machine.interp` -- the instruction level interpreter.
"""
