# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Cycles a construct takes along each of its paths.

Like :mod:`ptmc.kernel.rules`, these functions operate on source statements
before layout.  The type checker and source interpreter use the same counts.

A cycle count is in ticks of the core clock.  The counts that are open on
hardware come from :class:`~ptmc.machine.params.Params`, the same object the
instruction level interpreter takes, so that a program and its image are
counted alike under every answer the model implements:

============================== ===============================================
tick without effects           ``wait_cycles + hold``: it is a WAIT of source 0
tick with a register update    1 (SET has no delay field)
tick with a shift or pin       ``1 + hold``
tick with a memory access      ``mem_cycles`` (P8; no delay field)
wait                           ``wait_cycles + hold`` from the tick it sees its
                               condition, which is any tick from its first on
JMP taken / not taken          ``jmp_taken_cycles`` / ``jmp_not_taken_cycles``
                               (P1); the JMPs of a program have no delay
back edge of the loop that     ``wrap_cycles`` (P14)
wraps
============================== ===============================================

A tick is *timed* when it takes exactly its count, and *may stall* when it
takes its count or more (:func:`stall`): a FIFO that is full or empty, or a
bus access whose duration P8 leaves open, can keep it waiting for ever.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Mapping
from typing import Optional
from typing import Tuple

from ..machine.params import Params
from . import atom
from . import ir
from . import rules


def stall(tick: ir.Tick, channels: Mapping[str, ir.Param]) -> Optional[ir.Effect]:
    """The effect that can keep ``tick`` waiting, None when the tick is timed.

    ``channels`` gives the parameters of the proc by name.  A channel declared
    with ``block = true`` makes its shifts and its FIFO operands wait: a
    sample while a complete word waits in Y for room in the IFIFO (P21), an
    emit while no bit is left in X and no word has come (P20), a push to a
    full IFIFO, a pop of an empty OFIFO.  A memory access may stall until P8
    gives the bus a fixed number of cycles.
    """
    for effect in tick.effects:
        if isinstance(effect, (ir.Load, ir.Store)):
            return effect
        if isinstance(effect, (ir.Sample, ir.Emit)) and channels[effect.channel].block:
            return effect
        if isinstance(effect, ir.RegUpdate) and any(
                isinstance(operand, ir.Fifo) and channels[operand.channel].block
                for operand in (effect.dst, effect.src)):
            return effect
    return None


@dataclass(frozen=True)
class TickCycles:
    """Cycles of a tick: exactly ``least``, or ``least`` and more when ``stall`` is set."""

    least: int
    #: The effect that can keep the tick waiting, see :func:`stall`.
    stall: Optional[ir.Effect]

    @property
    def timed(self) -> bool:
        return self.stall is None


def tick_cycles(tick: ir.Tick, channels: Mapping[str, ir.Param], params: Params) -> TickCycles:
    """Cycles from the start of ``tick`` to the start of the next instruction.

    The tick has to be one instruction (:func:`ptmc.kernel.atom.kind`).
    """
    what = atom.kind(tick)
    if what is atom.Kind.NOP:
        least = params.wait_cycles + tick.hold
    elif what is atom.Kind.MEM:
        least = params.mem_cycles + tick.hold
    else:
        least = 1 + tick.hold
    return TickCycles(least, stall(tick, channels))


def wait_cycles(wait: ir.Wait, params: Params) -> int:
    """Cycles from the tick ``wait`` sees its condition to the start of the next instruction.

    The tick it sees the condition in is the instant ``let x = wait ...``
    captures; it can be the first tick of the wait or any later one.
    """
    return params.wait_cycles + wait.hold


def jump_cycles(params: Params) -> int:
    """Cycles of a ``break`` or ``continue`` that is a JMP of its own.

    The ``break`` or ``continue`` of a conditional jump
    (:attr:`ptmc.kernel.rules.IfForm.jump`) is the JMP of its ``if`` and
    takes no cycle of its own: :func:`if_cycles` counts it.
    """
    return params.jmp_taken_cycles


@dataclass(frozen=True)
class IfCycles:
    """Cycles an ``if`` adds to the paths through its arms; index 0 is ``then``, 1 is ``else``."""

    #: From the start of the ``if`` to the start of each arm.
    enter: Tuple[int, int]
    #: From the end of each arm to the statement after the ``if``.
    leave: Tuple[int, int]


def if_cycles(stmt: ir.If, params: Params) -> IfCycles:
    """The jumps of ``stmt`` (:func:`ptmc.kernel.rules.if_form`) along each arm.

    The JMP that tests the condition falls through to the arm placed first
    and is taken to the other one.  A conditional jump is taken into the
    ``then`` arm, which is the ``break`` or ``continue`` and the zero word
    statements before it.  The arm placed first ends in the jump over the
    second when the form has one.
    """
    form = rules.if_form(stmt)
    taken, not_taken = params.jmp_taken_cycles, params.jmp_not_taken_cycles
    if form.jump is not None:
        return IfCycles((taken, not_taken), (0, 0))
    enter = [0, 0]
    leave = [0, 0]
    enter[form.first] = not_taken
    enter[1 - form.first] = taken
    leave[form.first] = taken if form.skip else 0
    return IfCycles((enter[0], enter[1]), (leave[0], leave[1]))


@dataclass(frozen=True)
class LoopCycles:
    """Cycles of the edges a loop adds after its body.

    A ``continue`` reaches the head of a forever loop and the condition of
    the others with no cycle besides its own (:func:`jump_cycles`).  A
    ``break`` reaches the statement after the loop the same way.
    """

    #: From the end of the body to the head: the jump back of a forever loop, or the restart of
    #: the core when the loop wraps.  None for a loop with a condition, and for a forever loop
    #: whose body cannot reach its own end.
    back: Optional[int]
    #: From the condition to the head when it holds; None for a forever loop.
    again: Optional[int]
    #: From the condition to the statement after the loop when it does not hold; None for a
    #: forever loop.
    leave: Optional[int]


def loop_cycles(loop: ir.Loop, params: Params, wrapped: bool) -> LoopCycles:
    """The edges of ``loop``; ``wrapped`` says it is the loop of :attr:`ptmc.kernel.rules.Ending.WRAP`."""
    if loop.cond is not None:
        return LoopCycles(None, params.jmp_taken_cycles, params.jmp_not_taken_cycles)
    if not rules.falls(loop.body):
        return LoopCycles(None, None, None)
    return LoopCycles(params.wrap_cycles if wrapped else params.jmp_taken_cycles, None, None)


def fetch_cycles(params: Params, psc: int) -> int:
    """The least cycles a fetch from RAM takes at the prescaler ``psc``.

    A fetch takes ``Params.fetch_hclk`` cycles of hclk at any prescaler.
    Round down when converting to core ticks to keep a lower bound.
    """
    return params.fetch_hclk // (psc + 1)


def ram_cycles(count: int, params: Params, psc: int) -> int:
    """The least cycles an instruction of ``count`` cycles takes when it is fetched from RAM.

    It occupies its fetch time at least, from its start (B1; a delay overlaps the fetch, B2).  A wait
    is not counted here: it counts from the tick it sees its condition in, which can be after its
    fetch (:mod:`ptmc.kernel.timing`).  A jump from RAM back into the TCM (``JMP_TCMn``) is
    fetched from RAM and takes ``ram_cycles``, while a jump from the TCM to RAM (``JMP X`` /
    ``JMP Y``) is fetched from the TCM and takes ``jmp_taken_cycles`` (B3).
    """
    return max(count, fetch_cycles(params, psc))
