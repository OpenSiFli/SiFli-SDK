# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""The kernel language: its abstract syntax and the rules that are stated on a source program.

Nothing in this package computes an address.  What it defines holds for a
program as written, so the type checker, an interpreter of the source
language and the back end all call the same functions:

* :mod:`ptmc.kernel.ir` -- the abstract syntax: statements, effects, predicates, procs and instances;
* :mod:`ptmc.kernel.validate` -- whether an IR is well formed, to be run after every pass;
* :mod:`ptmc.kernel.rules` -- the cost of every construct and the rules of a proc: words, the
  statements layout does not see, what replaces the back edge and the end of a proc;
* :mod:`ptmc.kernel.atom` -- a tick, a wait and a test as the one instruction each of them is,
  on physical channels;
* :mod:`ptmc.kernel.cycles` -- the cycles of every construct along each of its paths;
* :mod:`ptmc.kernel.fifo` -- how the samples of a window lie in a FIFO word;
* :mod:`ptmc.kernel.typecheck` -- the type rules: time (:mod:`ptmc.kernel.timing`), ownership and
  write before read (:mod:`ptmc.kernel.registers`), and what one tick may do.  Both analyses follow
  control the same way, :mod:`ptmc.kernel.flow`;
* :mod:`ptmc.kernel.interp` -- the source level interpreter, which runs a unit as written.
"""
