# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Record check: the time record of an image counted again on its words.

The listing records the gap of every action and the round of every forever
loop.  The type checker derives these from the statements of the proc
(:mod:`ptmc.kernel.timing`).  This check recomputes them from the decoded
instructions and their control flow graph (:mod:`ptmc.verify.structure`,
:mod:`ptmc.verify.paths`).

* an action is an instruction with an effect outside the registers: a WAIT
  that waits for something, an IO that shifts or drives a pin, a SET that
  moves a FIFO word or sets or clears events, a bus access;
* its gap is the shortest and the longest path to it from the actions that
  can come right before it.  An action whose instruction may take longer
  than its cycles (a WAIT, an instruction that waits for a FIFO or the bus)
  takes place in a cycle from its start on, so its gap has no upper bound;
  a WAIT takes place in the cycle it sees its condition in, which its delay
  follows.  A RAM fetch can extend an instruction without bound or finish
  while it waits for a FIFO or the bus.
* the round of a forever loop is the shortest and the longest path from its
  head back to it.

The cycles of an instruction come from the arcs of the graph, which the
structure check gives from the machine model's ``Params`` and the
configuration of the image.  The rounds of a loop come from
:attr:`ptmc.kernel.ir.Loop.rounds`.  A record that differs is a
:class:`~ptmc.diag.TranslationError`.
"""

from __future__ import annotations

from typing import Any
from typing import Dict
from typing import Optional
from typing import Set

from ..diag import TranslationError
from ..kernel import ir
from ..machine import isa
from ..machine.isa import Reg
from . import paths

#: Registers whose write is seen outside the core.
_OUTSIDE = (Reg.FIFO, Reg.EVTS, Reg.EVTC, Reg.OS, Reg.OC, Reg.OEREV)


def acts(ins: isa.Instruction) -> bool:
    """Whether the instruction ``ins`` is an action."""
    if isinstance(ins, isa.Wait):
        # source 0 at level 0 always holds (docs/source/zh_CN/hal/ptm.md:190): an empty tick
        return (ins.src, ins.pol) != (isa.WaitSrc.TRIG0, 0)
    if isinstance(ins, isa.Set):
        return ins.rd in _OUTSIDE or ins.rn is Reg.FIFO
    if isinstance(ins, isa.Io):
        return bool(ins.iocnt.bits) or ins.om is not None or ins.on is not None
    return not isinstance(ins, isa.Jmp)


def _text(span: Optional[paths.Span]) -> str:
    if span is None:
        return "none"
    lo, hi = span
    return f">= {lo}" if hi is None else f"== {lo}" if lo == hi else f"{lo}..{hi}"


def check(image: Any, unit: ir.Unit, correspondence: Any) -> None:
    """Check the record of ``image`` against the one its words give.

    :param image: a :class:`ptmc.backend.layout.Image`; what is read of it is its words and its timing.
        An image laid out without the type rules has no record, and nothing is checked
    :param correspondence: what the structure check gave for ``image``
    :raises TranslationError: a gap or a round differs
    """
    timing = image.timing
    if timing is None:
        return
    graph = correspondence.graph
    operations = correspondence.operations
    lengths = paths.Paths(graph)
    ins = [isa.decode(word) for word in image.every_word]
    cycles: Dict[int, paths.Span] = {origin: span for origin, _to, span in graph.arcs if isinstance(origin, int)}
    acting = [address for address in range(len(ins)) if acts(ins[address])]
    stops = frozenset(acting)
    found: Dict[int, paths.Span] = {}
    try:
        for source in acting:
            lo, hi = cycles[source]
            lo = correspondence.after_stall.get(source, lo)
            # the arc out of a WAIT in RAM holds the fetch after it, which can take longer
            start = (lo, lo) if isinstance(ins[source], isa.Wait) and source < correspondence.tcm else (lo, hi)
            reached = lengths.lengths(source, start, True, stops)
            for address in acting:
                if address in reached:
                    found[address] = paths.hull(found.get(address), reached[address])
        rounds: Dict[ir.Path, paths.Span] = {}
        for path, loop in correspondence.loops.items():
            if ir.stmt_at(unit.proc.body, path).cond is not None:
                continue
            reached = lengths.lengths(loop.anchor, (0, 0), False)
            round_ = paths.through(reached, paths.back_arcs(graph, loop))
            if round_ is not None:
                rounds[path] = round_
    except paths.PathError as refused:
        raise TranslationError("record", "graph", "the image", "loops entered at their head", str(refused)) from None
    for address, span in found.items():
        if cycles[address][1] is None:
            found[address] = (span[0], None)
    recorded = {operation: (gap.lo, gap.hi) for operation, gap in timing.gaps.items()}
    seen: Set[Any] = set()
    for address, operation in enumerate(operations):
        seen.add(operation)
        if found.get(address) != recorded.get(operation):
            raise TranslationError("record", "gap", f"address {address}", _text(found.get(address)),
                                   _text(recorded.get(operation)))
    extra = [operation for operation in recorded if operation not in seen]
    if extra:
        raise TranslationError("record", "gap", f"the statement {list(extra[0][0])}", "no word", "a gap")
    counted = {path: (span.lo, span.hi) for path, span in timing.rounds.items()}
    for path in sorted(set(rounds) | set(counted)):
        if rounds.get(path) != counted.get(path):
            raise TranslationError("record", "round", f"the loop {list(path)}", _text(rounds.get(path)),
                                   _text(counted.get(path)))
