# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Instruction level interpreter: executes the instruction words of one core.

:func:`run` takes what is loaded into a core -- the words of its TCM window
and the values of ``CCR``, ``ICR`` and ``OCR`` -- together with an entry
state and an environment, and gives the trace and the outcome of the run.

What is decided here is control: which instruction is next, how many ticks an
instruction takes, and when the task ends or starts another pass.  What an
instruction does to the state is :mod:`ptmc.machine.step`; this module turns
the operands of an instruction into the resolved operands of a step, a core
input or output ``n`` being channel ``CH[(n + IBASE) % 16]`` or
``CH[(n + OBASE) % 16]`` (SVD, ``ICRx.IBASE`` / ``OCRx.OBASE``).

Timing.  An instruction occupies whole ticks from the one it starts in, and
what it observes and does is in that first tick (docs/source/zh_CN/hal/ptm.md:5:
one basic instruction per clock).  A WAIT samples its source once per tick; an
instruction that waits for a FIFO tries again every tick.  The delay field of
an instruction adds ticks after it.  The counts that are not confirmed on
hardware come from :class:`~ptmc.machine.params.Params`.

A program can also run from a buffer in memory.
``JMP_X`` / ``JMP_Y`` to a value below 64 lands on
that index of the TCM, as ``JMP_TCMn`` does (B5), and to the byte address of a
word of the buffer runs it from there, the low two bits of the address ignored
(B7).  In memory the PC is a byte address, a relative jump counts words, and
``JMP_TCMn`` goes back to the window.  An instruction fetched from memory
occupies at least its fetch time from its start, ``Params.fetch_hclk`` cycles
of hclk rounded up to ticks: a delay or a wait that ends before overlaps the
fetch (B1, B2), and a switch between the TCM and memory costs nothing more (B3).

End of the task (SVD, ``CCRx``; docs/source/zh_CN/hal/ptm.md:219 and :224).
After the instruction at address ``END0`` or ``END1`` has run, delay
included, the core stops if no repetition is left and otherwise starts again
at address 0; ``REP`` = 255 repeats forever.  An end address of 0 is no end
address, and only an address of the TCM is compared with them (B6).  A pass
does not clear any register.  With ``IER.EVTAUTOn`` set,
event ``n`` of core ``n`` is set once, when the task ends, in the last tick
the task occupies.
"""

from __future__ import annotations

import re
from dataclasses import dataclass
from typing import Any
from typing import Dict
from typing import List
from typing import Sequence
from typing import Tuple

from . import isa
from . import step
from .chips import sf32lb57x as chip
from .env import Environment
from .env import Faulted
from .env import Finished
from .env import NotModelled
from .env import Outcome
from .env import RunResult
from .env import Timeline
from .env import Unfinished
from .env import WindowClosed
from .isa import CHANNELS
from .isa import Cond
from .isa import Reg
from .params import Params
from .params import Unmodelled
from .state import EntryState
from .state import IoConfig
from .state import MASK32
from .state import MAX_THRESHOLD
from .state import ShiftChannel

#: ``CCRx.REP`` value that repeats forever.
REP_FOREVER = 255

_ICR_CONFIG = ("IFIFO", "IAUTO", "IRSH", "IBLOCK", "IBASE", "ISHIFT", "ILIMIT")
_OCR_CONFIG = ("OFIFO", "OAUTO", "ORSH", "OBLOCK", "OBASE", "OSHIFT", "OLIMIT")


@dataclass(frozen=True)
class CoreConfig:
    """``CCR``, ``ICR`` and ``OCR`` of a core, decoded."""

    psc: int
    rep: int
    end0: int
    end1: int
    io: IoConfig
    ibase: int
    obase: int


def _fields(name: str, value: int, table: Dict[str, chip.BitField], config: Sequence[str]) -> Dict[str, int]:
    if type(value) is not int or not 0 <= value <= MASK32:
        raise ValueError(f"{name} = {value!r}: expected a 32 bit register value")
    mask = sum(table[field].mask for field in config)
    if value & ~mask:
        raise ValueError(f"{name} = {value:#010x}: bits {value & ~mask:#010x} are not configuration")
    return {field: (value & table[field].mask) >> table[field].lo for field in config}


def _path(fields: Dict[str, int], prefix: str) -> ShiftChannel:
    # SVD, ICRx.ILIMIT / OCRx.OLIMIT: 0 stands for 32
    return ShiftChannel(
        fifo=bool(fields[prefix + "FIFO"]), auto=bool(fields[prefix + "AUTO"]),
        right=bool(fields[prefix + "RSH"]), block=bool(fields[prefix + "BLOCK"]),
        threshold=fields[prefix + "LIMIT"] or MAX_THRESHOLD, extra_shift=fields[prefix + "SHIFT"],
    )


def decode_config(ccr: int, icr: int, ocr: int) -> CoreConfig:
    """Decode the configuration registers of a core.

    ``CCR.PSC`` sets the length of a tick, and so the ticks of a fetch from memory.  The status
    bits of ``ICR`` / ``OCR`` are not configuration and have to be 0.
    """
    control = _fields("CCR", ccr, chip.CCR, tuple(chip.CCR))
    inp = _fields("ICR", icr, chip.ICR, _ICR_CONFIG)
    out = _fields("OCR", ocr, chip.OCR, _OCR_CONFIG)
    return CoreConfig(control["PSC"], control["REP"], control["END0"], control["END1"],
                      IoConfig(_path(inp, "I"), _path(out, "O")), inp["IBASE"], out["OBASE"])


# ---- operands of an instruction to operands of a step -------------------------


def _channel(number: int, base: int) -> int:
    return (number + base) % CHANNELS


_SOURCE = re.compile(r"(TRIG|PA|IN|EVT)(\d+)")


def _signal(src: isa.WaitSrc, config: CoreConfig) -> step.Signal:
    match = _SOURCE.fullmatch(src.name)
    if match is None:
        return step.FifoFlag[src.name]
    number = int(match.group(2))
    if match.group(1) == "TRIG":
        return step.Trigger(number)
    if match.group(1) == "PA":
        return step.Pad(number)
    if match.group(1) == "IN":
        return step.Pin(_channel(number, config.ibase))
    return step.Event(number)


def _io_step(ins: isa.Io, config: CoreConfig) -> step.IoStep:
    shift = None
    if ins.iocnt.bits:
        if ins.iocnt.dir is isa.ShiftDir.PULL:
            shift = step.ShiftIn(tuple(_channel(n, config.ibase) for n in range(ins.iocnt.bits)))
        else:
            shift = step.ShiftOut(tuple(_channel(n, config.obase) for n in range(ins.iocnt.bits)))
    pins = tuple(step.PinAct(_channel(out.ch, config.obase), out.act) for out in (ins.om, ins.on) if out is not None)
    return step.IoStep(shift, pins)


def _mem_step(ins: Any) -> step.Step:
    if isinstance(ins, isa.Ldm):
        return step.Load(ins.rd, None, ins.addr)
    if isinstance(ins, isa.Stm):
        return step.Store(ins.rn, None, ins.addr)
    if isinstance(ins, isa.Ldr):
        return step.Load(ins.rd, ins.base, ins.off)
    return step.Store(ins.rn, ins.base, ins.off)


def _jump_holds(tl: Timeline, ins: isa.Jmp, config: CoreConfig) -> bool:
    if ins.cond not in (Cond.EQCH, Cond.EQEVT):
        return step.compare(tl, step.Compare(ins.rn, ins.cond, ins.rm))
    # the level is written as ZERO or ALL1 (rtos/rtthread/bsp/sifli/drivers/drv_dcmi.c:98-99)
    if ins.rm is Reg.ZERO:
        wanted = 0
    elif ins.rm is Reg.ALL1:
        wanted = 1
    else:
        raise Unmodelled("P4", f"{ins.cond.name} compared with {ins.rm.name}")
    if ins.cond is Cond.EQCH:
        return step.level(tl, step.Pin(_channel(ins.rn, config.ibase))) == wanted
    return step.level(tl, step.Event(ins.rn)) == wanted


#: Values of X / Y below this are an index of the TCM to ``JMP_X`` / ``JMP_Y``.
_TCM_INDEXES = chip.TCM_WORDS


def _tcm(index: int, core: int, params: Params) -> int:
    return index - core * chip.TCM_WORDS_PER_CORE if params.tcm_index_global else index


def _target(tl: Timeline, ins: isa.Jmp, pc: int, in_ram: bool, core: int, params: Params) -> int:
    tgt = ins.tgt
    if isinstance(tgt, isa.Rel):
        # relative to the JMP itself (docs/source/zh_CN/hal/ptm.md:197), in words
        return pc + 4 * tgt.off if in_ram else pc + tgt.off
    if isinstance(tgt, isa.Tcm):
        return _tcm(tgt.index, core, params)
    value = tl.core.read(tgt.reg)
    return _tcm(value, core, params) if value < _TCM_INDEXES else value & ~3


# ---- the run ------------------------------------------------------------------


def run(words: Sequence[int], ccr: int, icr: int, ocr: int, entry: EntryState, env: Environment, limit: int,
        params: Params = Params(), *, core: int = 0, evtauto: bool = False, pub: Sequence[Reg] = (),
        ram: Sequence[int] = (), ram_base: int = chip.HPSYS_RAM0_BASE) -> RunResult:
    """Execute the program of one core for at most ``limit`` ticks.

    :param words: instruction words of the TCM window of the core, from its address 0
    :param ram: instruction words of the buffer in memory the program jumps to; none when it has none
    :param ram_base: byte address of the first word of ``ram``, a multiple of 4
    :param ccr: value of ``CCRx``; ``icr`` and ``ocr`` likewise
    :param core: number of the core.  It names the event of ``evtauto`` and,
        with ``params.tcm_index_global``, the place of the window in the TCM.
    :param evtauto: ``IER.EVTAUTOn`` of the core
    :param pub: registers whose values the trace records
    :return: the trace and the outcome; ``starts`` holds ``(tick, address)``
        of every instruction executed, the address of a word in memory being
        its byte address.  A fault names the address of the
        instruction that made the bus access, and so does a run that stopped
        on behaviour the model does not define.
    """
    words = tuple(words)
    if not 1 <= len(words) <= chip.TCM_WORDS_PER_CORE:
        raise ValueError(f"a TCM window holds 1..{chip.TCM_WORDS_PER_CORE} words, not {len(words)}")
    if type(core) is not int or not 0 <= core < chip.CORE_COUNT:
        raise ValueError(f"core {core!r} does not exist")
    ram = tuple(ram)
    if ram and (type(ram_base) is not int or ram_base % 4 or ram_base < _TCM_INDEXES
                or ram_base + 4 * len(ram) > MASK32 + 1):
        raise ValueError(f"a buffer of {len(ram)} words cannot start at {ram_base!r}")
    config = decode_config(ccr, icr, ocr)
    tl = Timeline(entry, config.io, env, limit, params, pub)
    starts: List[Tuple[int, int]] = []
    try:
        outcome = _execute(tl, _Program(words, ram, ram_base), config, params, core, evtauto, starts)
    except WindowClosed:
        outcome = Unfinished(limit)
    return tl.result(outcome, starts)


@dataclass(frozen=True)
class _Program:
    """The words of the TCM window and of the buffer in memory."""

    tcm: Tuple[int, ...]
    ram: Tuple[int, ...]
    base: int

    def word(self, pc: int) -> Tuple[int, bool]:
        """The word at ``pc`` and whether it is in memory."""
        if 0 <= pc < len(self.tcm):
            return self.tcm[pc], False
        if self.ram and self.base <= pc < self.base + 4 * len(self.ram):
            return self.ram[(pc - self.base) // 4], True
        # a jump to an address that does not exist is no fault (docs/source/zh_CN/hal/ptm.md:228);
        # what the core finds there is not part of the program
        if pc < _TCM_INDEXES:
            raise Unmodelled("U6", f"address {pc} is outside the {len(self.tcm)} words of the program")
        raise Unmodelled("U6", f"address {pc:#x} is outside the program")


def fetch_ticks(params: Params, psc: int) -> int:
    """Ticks a fetch from memory takes at ``psc``: ``Params.fetch_hclk`` cycles of hclk, rounded up."""
    return -(-params.fetch_hclk // (psc + 1))


def _execute(tl: Timeline, program: _Program, config: CoreConfig, params: Params, core: int,
             evtauto: bool, starts: List[Tuple[int, int]]) -> Outcome:
    pc = 0
    rep = config.rep
    fetch = fetch_ticks(params, config.psc)
    try:
        tl.advance()
        while True:
            word, in_ram = program.word(pc)
            try:
                ins = isa.decode(word)
            except isa.DecodeError as error:
                raise Unmodelled("U6", f"address {pc} holds {error}") from None
            start = tl.tick
            starts.append((start, pc))
            after = pc + 4 if in_ram else pc + 1
            taken = False
            if isinstance(ins, isa.Wait):
                signal = _signal(ins.src, config)
                while step.level(tl, signal) != ins.pol:
                    tl.advance()
                ticks = params.wait_cycles + ins.dly
            elif isinstance(ins, isa.Jmp):
                taken = _jump_holds(tl, ins, config)
                if taken:
                    after = _target(tl, ins, pc, in_ram, core, params)
                    ticks = params.jmp_taken_cycles + ins.dly
                else:
                    ticks = params.jmp_not_taken_cycles + (ins.dly if params.jmp_dly_when_not_taken else 0)
            elif isinstance(ins, (isa.Set, isa.Io)):
                if isinstance(ins, isa.Set):
                    todo: step.Step = step.RegUpdate(ins.rd, ins.rn, ins.op, ins.imm)
                    ticks = 1
                else:
                    todo = _io_step(ins, config)
                    ticks = 1 + ins.dly
                resumed = False
                while step.apply(tl, todo, resumed) is step.Progress.STALLED:
                    tl.advance()
                    resumed = True
            else:
                if step.apply(tl, _mem_step(ins)) is step.Progress.FAULT:
                    tl.close()
                    return Faulted(tl.tick, pc)
                ticks = params.mem_cycles
            if in_ram:
                ticks = max(ticks, start + fetch - tl.tick)
            # the open tick becomes the last one the instruction occupies
            tl.advance(ticks - 1)
            ends = not in_ram and pc != 0 and pc in (config.end0, config.end1)
            if ends and (params.end_on_taken_jmp or not taken):
                if rep == 0:
                    if evtauto:
                        tl.core.evt |= 1 << core
                        tl.log.events_set |= 1 << core
                    tl.close()
                    return Finished(tl.tick + 1)
                if rep != REP_FOREVER:
                    rep -= 1
                after = 0
                tl.advance(params.wrap_cycles)
            pc = after
            tl.advance()
    except Unmodelled as stop:
        return NotModelled(tl.tick, pc, stop.item, stop.what)
