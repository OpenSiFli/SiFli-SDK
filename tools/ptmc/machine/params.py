# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Open points of the PTM machine model.

The model labels questions left open by the headers, SVD and HAL
documentation P1..P29, skipping P11.  Each point that affects interpreter
behaviour falls into one of three categories.

* it is a field of :class:`Params`.  Every value of the field is implemented;
  the default is the reading measured on a board where there is one, else the
  working assumption, and the comment of the field says which and where it
  comes from;
* it is not modelled.  Execution that reaches it raises :class:`Unmodelled`
  with the number of the point, see :data:`NOT_MODELLED`;
* its reading is fixed without a parameter.  These readings are listed at the
  end of this text.

:data:`UNDOCUMENTED` lists behaviour that has no P number and that the sources
do not describe far enough to model.  The model stops there in the same way.

"Measured" below means read on the board sf32lb57-lcd_n16r16_dpi by the probe
project example/hal/ptm/ptm_lang/probe, at ``PSC`` = 0; the line of its output
that gives the reading is named in backquotes, such as ``P1 jmp taken``.

Three readings the model takes from the sources have no line of the probes.
The inputs are numbered from ``IBASE`` as the SVD says, ``IN[n]`` being
``CH[(n + IBASE) % 16]``: every probe samples with ``IBASE`` = 0, while the
outputs are measured with ``OBASE`` = 8.  An IO that shifts in 0 bits
(``IO_PULL0``) shifts nothing, like ``IO_PUSH0``, the only one of the two the
compiler emits.  And a tick is one cycle of the core clock at every ``PSC``:
with ``PSC`` = 1 and 3 only a round of ``SET; JMP`` and the memory accesses
are measured (``L12 set; jmp, PSC = 1``, ``L15 set; jmp, PSC = 3``, P8).

P7 also names the delay of the input synchronisers.  It is not a parameter:
the levels an environment gives for a tick are by definition the ones the core
samples in that tick (:class:`ptmc.machine.env.Inputs`), so a synchroniser is
an environment that shows every level some ticks late.  P17, the order of a
core and its environment inside one tick, is fixed by the tick protocol of
:class:`ptmc.machine.env.Timeline`; only the case the protocol does not order
is in :data:`NOT_MODELLED`.

The operations of SET that no source describes are measured and fixed without
a parameter (P10): NOP copies the source, ACCUM adds the source to the
destination, REV32 / REV16 / REV8 reverse the order of the bits in each group
of 32, 16 or 8 bits, and none of the four reads its immediate.  Measured:
``P10 set X = Y nop 0x3333, X = 0x11111111, Y = 0x22222222`` gives
0x22222222; ``P10 set X = Y accum 0x0001, X = 0x00010000, Y = 0x00000100``
gives 0x00010100 with the immediate 1, 0 and 0xffff, and ``P10 set X = Y
accum 0x0001 twice, X = 0x00010000, Y = 0x00000100`` 0x00010200, so ACCUM
keeps no state of its own; ``P10 set X = Y rev32 0, Y = 0x12345678`` gives
0x1e6a2c48 with the immediate 0 and 0xffff, ``P10 set X = Y rev16 0, Y =
0x12345678`` 0x2c481e6a and ``P10 set X = Y rev8 0, Y = 0x12345678``
0x482c6a1e.  Their operands follow P27 and P28, as the other operations do:
``P10 set X = A accum 0, X = 0xffff0000, A = 0xffff`` gives 0xffffffff, ``P10
set A = X accum 0, X = 0x0001ffff, A = 0x0001`` 0, ``P10 set XL = YL accum 0,
X = 0x1234ffff, Y = 0x00000001`` 0x12340000, ``P10 set A = B rev32 0, B =
0x1234`` 0.  ACCUM into FIFO or EVTS, which hold no value to add to, is not
modelled.

The readings fixed without a parameter follow the wording of the sources where
there is one.  P20, P21, P22, P23, P25, P26, P27, P28 and P29 are measured;
P24 is not, and is the first thing to check against the chip manual or a
board.  The automatic transfers of P20 and P21 are level conditions that
:meth:`ptmc.machine.env.Timeline.transfer` evaluates at the end of every tick,
after the instruction, and once before tick 0:

* P20: while ``OAUTO`` is set, no output bit is left and the OFIFO holds a word,
  the word goes to X; it does not wait for the next output shift.  Measured:
  with a pop every 8 bits and a full OFIFO, X holds the second word after one
  shift of 8 (``P20 X after one 8 bit shift``), and the CPU fits 9 words, the
  depth of 8 and X (``P20 words written until OFULL``; ``P20 words written
  until OFULL, OAUTO = 0, IFIFO off`` and ``P20 words written until OFULL,
  OAUTO = 0, IFIFO on`` give the depths, 8 and 4); a
  word written to a core that has no bit left goes to X at once, whether the
  count was emptied by shifts (``P20 count emptied on an empty OFIFO, then a
  word``) or is 0 after the reset (``P20 one word, OAUTO = 1, OLIMIT = 8, no
  shift``, ``P20 1 word(s) before the start``), also on a loaded core never
  started since the chip reset (``P20 cold, loaded, never started, 1 word``);
  ``OLIMIT`` = 0 counts 32 bits (``P20 OLIMIT = 0, after 3 shifts of 8``,
  ``P20 OLIMIT = 0, after 4 shifts of 8``).  A write to a core whose OCR has
  not been written since ``CoreInit()``, the OFIFO not enabled, is dropped
  (``P20 cold, CoreInit only, OCR not written, 1 word``); the model does not
  describe that state.  A program that pops the same OFIFO with a SET races
  the transfer: ``WAIT OEMPTY == 0`` held, and the SET of the next tick found
  the OFIFO empty (``P20 gate word 5, OAUTO = 1, no bit left in X``).  An
  output shift that finds no bit left waits with ``OBLOCK`` and is not
  modelled without it (U5);
* P21: while ``IAUTO`` is set, the count of input bits has reached the
  threshold and the IFIFO has room, Y is pushed.  A word completed into a full
  IFIFO stays in Y with the count at the threshold, and is pushed as soon as
  there is room; the next input shift waits for that with ``IBLOCK``, and
  without it loses the word (``ICRx.IOF``) and counts its own bits from 0.
  Measured with a push every 16 bits, 8 bits per step and an IFIFO of 4
  words: after 10 steps IOF is 0 and a read leaves the IFIFO full again (``P21
  words in the IFIFO after 10 steps, a read and one step``); step 11 sets IOF
  and leaves 8 bits counted (``P21 IOF after 11 steps``, ``P21 11 steps, then
  read until empty, 8 bits``); 12 steps leave 5 words to read (``P21 words
  read back after 12 steps, 6 words made``, ``P21 12 steps, then read until
  empty, 8 bits``, ``P21 12 steps, then 8 bits, read until empty, 8 bits``);
  with ``IBLOCK`` the core stops in the shift of step 11 (``P21 block = true,
  the first gate word not taken``);
* P22: the bit counts run whatever ``IAUTO`` / ``OAUTO`` say.  Measured for the
  count of input bits: 24 bits sampled with ``IAUTO`` = 0, a stop, ``IAUTO`` =
  1 and a start, and the next 8 bit sample pushes (``P22 steps to the first
  push, IAUTO = 0 before``).  The model counts only while the automatic
  transfer of a path is on.  No run can tell the two apart: the configuration
  does not change during a run, and a load ends in a core reset, which clears
  the counts (P18).  The bit counts of ``RunResult.final``
  (:class:`ptmc.machine.env.RunResult`) after a run with a transfer off are
  those of the model, not of the chip;
* P23: XOR and OR take the 16 bit immediate with zeros above it, and AND only
  changes bits 15..0.  Measured on a 32 bit register that is source and
  destination: XOR and OR of 0x8000 into 0 give 0x00008000, AND of 0x8000 and
  of 0x0f0f into 0xffffffff give 0xffff8000 and 0xffff0f0f (``P23 xor 0x8000
  into X = 0``, ``P23 or 0x8000 into X = 0``, ``P23 and 0x8000 into Y =
  0xffffffff``, ``P23 and 0x0f0f into Y = 0xffffffff``).  With a source other
  than the destination, bits 31..16 come from the source, 0 for a 16 bit one
  (``P23 set Y = X & 0x0f0f, X = 0x12345678, Y = 0xffffffff before``, ``P23
  set Y = A & 0x0f0f, A = 0xffff, Y = 0xffffffff before``, ``P23 set Y = X |
  0x8000, X = 0x12345678, Y = 0x00000000 before``);
* P24: the automatic event of a core is set in the last tick its task occupies;
* P25: an action that writes the output value of a channel also sets its output
  enable: a shift, ``_H``, ``_L``, and ``_R`` read as a toggle (P9).
  Measured with CH4..CH7 disabled: a shift to CH4, ``_H`` on CH5 and ``_L`` on
  CH6 leave DOE = 0x0070 (``P25 shift CH4, high CH5, low CH6, DO = 0x0050, DOE
  = 0x0000 before``), and ``_R`` on CH7 inverts its value and enables it
  (``P25 out_r on CH7, DO = 0x0080, DOE = 0x0000 before``);
* P26: a 16 bit register that meets 32 bits is extended with zeros: as the
  source of a SET with a 32 bit destination (``P26 set X = A = 0xffff, X =
  0x12345678 before``), and as an operand of a JMP condition next to a 32 bit
  register (``P26 A == Y taken bits, Y = 0x0000ffff then 0xffffffff``).  A
  signed GT / LT of such a pair is not modelled (:data:`NOT_MODELLED`, P3);
* P27: a half register is a 16 bit register of its own.  As a source it is
  its 16 bits, XH and YH moved down, extended with zeros next to 32 bits; as
  a destination it takes bits 15..0 of the result and keeps the other half
  (P10).  An operation on a half is done on those 16 bits: no carry, borrow
  or shifted bit crosses into the other half, and the immediate is used as
  for a 16 bit register.  Measured: ``P27 set XL = XL + 0x0001, X =
  0x1234ffff`` gives 0x12340000, ``P27 set XL = XL + 0xffff, X = 0x12340000``
  0x1234ffff, ``P27 set XH = XH & 0x0f0f, X = 0x12345678`` 0x02045678, ``P27
  set XL = XL >> 4, X = 0x12345678`` 0x12340567, ``P27 set X = XH + 0xffff, X
  = 0x12345678`` 0x00001233, ``P27 set XH = X + 0x0001, X = 0x1234ffff``
  0x0000ffff, and the other ``P27`` lines;
* P28: a 32 bit value written to A or B is the result of the operation on 32
  bits cut to bits 15..0: ``P28 set A = X >> 16, X = 0x12345678`` gives
  0x1234, ``P28 set B = Y >> 4, Y = 0x12345678`` 0x4567;
* P29: a JMP compares a half as the 16 bit value of P27, unsigned (``P29
  equal bits, X = 0x12341234, Y = 0x00001234, A = 0x1234``, ``P29 equal bits,
  X = 0x56781234, Y = 0x00005678, A = 0x1234``, ``P29 bits not taken, X =
  0xffff0001, Y = 0x00010000, A = 0x0002``).  Whether EQDEC / NEQDEC decrement
  X, Y and the halves is :attr:`Params.dec_wide_registers`.
"""

from __future__ import annotations

import enum
from dataclasses import dataclass
from typing import Dict


class OutR(enum.Enum):
    """Meaning of the single output action ``IO_OUTn_R`` (P9).

    The board shows TOGGLE (``P9 out_r on CH7, DO = 0x0080, DOE = 0x0080
    before``, ``P25 out_r on CH7, DO = 0x0080, DOE = 0x0000 before``); RELEASE
    is the reading those probes rule out.
    """

    TOGGLE = "toggle"  #: the output value of the channel is inverted, and its output enable set (P25)
    RELEASE = "release"  #: the output enable of the channel is cleared


class StallEffects(enum.Enum):
    """Tick in which an IO that waits for a FIFO does what needs no FIFO (P15).

    That is its single output actions and the sampling of its input shift.
    The FIFO transfer, the count of input bits that decides it, and the output
    shift that needs the popped word always happen in the tick the instruction
    completes.
    """

    ON_ENTRY = "entry"  #: the tick the instruction starts, before it waits
    ON_COMPLETION = "completion"  #: the tick the instruction completes, together with the transfer


@dataclass(frozen=True)
class Params:
    """One answer to every open point the model implements both ways.

    A cycle count is in ticks of the core clock ``hclk / (PSC + 1)``, except
    ``fetch_hclk``.
    """

    #: P1.  Ticks of a JMP whose condition holds, before its ``dly``.  Measured: one
    #: (``P1 jmp taken``).
    jmp_taken_cycles: int = 1
    #: P1.  Ticks of a JMP whose condition does not hold.  Measured: one (``P1 jmp not taken``).
    jmp_not_taken_cycles: int = 1
    #: P1.  Whether a JMP also spends its ``dly`` when the condition does not hold.  Measured: no, a
    #: ``dly`` of 20 adds 20 ticks to a JMP that is taken and none to one that is not (``P1 dly 20
    #: on a taken jmp``, ``P1 dly 20 on a jmp not taken``), as the header gives the delay to the
    #: taken side only: "PC = Tgt, delay Dly / else PC = PC + 1" (drivers/Include/ptm_ins.h:548-551).
    jmp_dly_when_not_taken: bool = False
    #: P2.  Whether EQDEC / NEQDEC decrement ``rn`` when they do not jump.  Measured: yes, an EQDEC
    #: that does not jump takes A = 5 to 4 and a NEQDEC takes B = 0 to 0xffff (``P2 eqdec not
    #: taken, A = 5``, ``P2 neqdec not taken, B = 0``).  Either way the value compared is the one
    #: before the decrement (example/hal/ptm/ptm_macro/src/main.c:104-106 with the X = 18 of its
    #: testcase.yaml:28).
    dec_when_not_taken: bool = True
    #: P29.  Whether EQDEC / NEQDEC also decrement ``rn`` when it is X, Y or a half.  Measured: no,
    #: they compare it and leave it: ``P29 jmp XL != ZERO with decrement, else B = 1, X =
    #: 0x12340005`` jumps and leaves X, ``P29 jmp X != ZERO with decrement, else B = 1, X =
    #: 0x00010000`` and ``P29 jmp Y == ZERO with decrement, else B = 1, Y = 0x00000000`` likewise.
    #: Only A and B count down (P2).  True decrements every register, a half within its 16 bits.
    dec_wide_registers: bool = False
    #: P3.  Whether GT / LT compare two's complement numbers.  Measured: no, with A = 0xffff and
    #: B = 1 ``A > B`` holds and ``A < B`` does not (``P3 gt/lt taken bits``).  True reads two
    #: registers of one width, or a register and ZERO, as signed numbers of that width; a 16 bit
    #: register against a 32 bit one is not modelled then.
    compare_signed: bool = False
    #: P3.  Whether GT / LT have ``rn`` on the left: ``rn > rm`` and ``rn < rm``.  Measured: yes,
    #: ``JMP if A > B`` is taken with A = 2 and B = 1 (``P3 gt/lt taken bits``); the header only
    #: says "if Rm and Rn match Cond" (drivers/Include/ptm_ins.h:548).  False reads ``rm > rn`` and
    #: ``rm < rn``.
    compare_rn_first: bool = True
    #: P5.  Whether ``JMP_TCMn`` counts from ``TCM[0]`` of the chip, so that address ``a`` of core
    #: ``c`` is index ``16 * c + a``.  Measured: no, it counts from address 0 of the core, as
    #: ``CCRx.END0`` does, although docs/source/zh_CN/hal/ptm.md:197 calls it the absolute TCM
    #: index.  On core 2, whose window is TCM[32..47], ``JMP_TCM20`` lands on TCM[52] and
    #: ``JMP_TCM52`` on TCM[20], the index taken modulo the 64 words of the TCM (``P5 JMP_TCM20
    #: on core 2, 0x11 at TCM[20], 0x33 at TCM[52]`` reads B = 0x0033, ``P5 JMP_TCM52 on core 2``
    #: B = 0x0011), and PCx counts the same way.  The model holds the 16 words of one core, so an
    #: index past them is U6.  True counts from ``TCM[0]``.
    tcm_index_global: bool = False
    #: P6.  Whether the end test also follows a JMP that is taken at the end address.  Measured:
    #: yes, a loop whose JMP back sits at END0 runs once (``P6 jmp taken at END0 while X counts to A
    #: = 3``), as the SVD makes no exception ("After executes this instruction, current core will
    #: stop execution if REP=0, or restart from index 0", ``CCRx.END0``).  False lets the jump win:
    #: the core continues at the target and that pass is not counted.
    end_on_taken_jmp: bool = True
    #: P7.  Ticks from the one in which a WAIT observes its condition to the start of the next
    #: instruction, before ``dly``.  Measured: one, for a trigger source and for an event that
    #: already hold (``P7 wait on TRIG0 that holds``, ``P7 wait on EVT4 that is set``).
    wait_cycles: int = 1
    #: P8.  Ticks of LDM / STM / LDR / STR, the least an access takes.  Measured for a word of
    #: HPSYS RAM, the only target probed: 8 hclk cycles whatever the prescaler, so ``8 / (PSC +
    #: 1)`` ticks; 8 at PSC = 0, 4 at PSC = 1 and 2 at PSC = 3, for LDM and for STM (``P8 ldm from
    #: HPSYS RAM``, ``P8 stm to HPSYS RAM`` and the two lines of each with ``PSC = 1`` and ``PSC =
    #: 3``).  The count depends on what the access reaches and on the prescaler, so no one number
    #: holds for every program.  The type rules take an access as at least ``mem_cycles`` ticks
    #: that may stall, so the default has to be a lower bound: one, as for a basic instruction.
    #: The other half of P8, what an access to an address of the PTM itself reads or changes, is
    #: not modelled.
    mem_cycles: int = 1
    #: P13.  Cycles of hclk a core takes to fetch a word from memory after a jump through X or Y,
    #: which an instruction there occupies at least from its start.  Measured: 8 from RAM0 and 6
    #: from RAM1 and RAM2, whatever the prescaler, so ``8 / (PSC + 1)`` ticks from RAM0 (``B1 RAM0
    #: loop SET; JMP_X, PSC = 0`` and the lines with ``PSC = 1`` and ``3``, ``B9 RAM1 loop SET;
    #: JMP_X``, ``B9 RAM2 loop SET; JMP_X``).  The default is the least of them: the type rules
    #: count a step in memory as at least this, and the buffer may be linked into any of the three.
    #: One DMA channel copying memory to memory in the on-chip RAM leaves the fetch as it is (B14);
    #: more channels at once and the DMA of a peripheral are not measured, nor is anything but the
    #: on-chip RAM, which PSRAM and flash are not (B9, B11: ``ERRx``).
    fetch_hclk: int = 6
    #: P9.  What ``IO_OUTn_R`` does.  Measured: it inverts the output value (``P9 out_r on CH7, DO =
    #: 0x0080, DOE = 0x0080 before``, see :class:`OutR`).
    out_r: OutR = OutR.TOGGLE
    #: P10.  Whether ADD sign extends its immediate for a 32 bit destination.  Measured: yes, ADD
    #: of 0xffff to X = 0 gives 0xffffffff (``P10 add 0xffff to X = 0``), as "Imm ... considered
    #: as a signed value for add operation" (drivers/Include/ptm_ins.h:535).  False adds the 16 bit
    #: pattern as an unsigned number.
    add_sign_extends: bool = True
    #: P10.  Whether a write to XL / XH / YL / YH keeps the other half of the register.  Measured:
    #: yes (``P10 write XL = 0xabcd, X = 0x12345678 before``, ``P10 write YH = 0xabcd, Y =
    #: 0x12345678 before``), as drivers/hal/bf0_hal_lcdc_aux.c:344-346 builds X from two such
    #: writes.  False writes the whole register, the other half reading 0.
    half_write_keeps_other_half: bool = True
    #: P12.  Whether a SET of Y clears the count of input bits, and a SET of X reloads the count
    #: of output bits left with the threshold.  Measured: yes.  After 24 bits and a SET of Y = 0,
    #: the fourth 8 bit sample is the first to push (``P12 steps to the first push after set Y =
    #: 0``); with a pop every 16 bits, a shift of 8, a SET of X = 0x1234 and another shift of 8
    #: leave X = 0x00000012, where 8 bits left would have reloaded X (``P12 set X = 0x1234 between
    #: two shifts of 8, pop every 16``).  Not measured: a SET of Y while a complete word waits in Y
    #: for room in a full IFIFO (P21).  The model reads it as for any other SET of Y: the count is
    #: cleared, the word is gone without being pushed or flagged in ``IOF``, and the SET does not
    #: wait, ``IBLOCK`` or not.  Nor what a load into X or Y (LDM, LDR) does to the counts; the
    #: model leaves them.  False leaves the counts to the shifts.
    set_resets_bit_count: bool = True
    #: P12.  Whether a SET of XL / XH / YL / YH does to the bit counts what a SET of X / Y does,
    #: when ``set_resets_bit_count`` is set.  Measured: yes, either half of Y clears the count of
    #: input bits (``P12 steps to the first push after set YL = 0``, ``P12 steps to the first push
    #: after set YH = 0``) and either half of X reloads the count of output bits (``P12 set XL =
    #: 0x1234 between two shifts of 8, pop every 16``, ``P12 set XH = 0x1234 between two shifts of
    #: 8, pop every 16``).  False leaves the counts on a write to a half.
    set_half_resets_bit_count: bool = True
    #: P14.  Ticks between the end of the instruction at the end address and the start of
    #: address 0 when the core starts another pass.  Measured: none (``P14 wrap from END0 to 0``).
    wrap_cycles: int = 0
    #: P15.  See :class:`StallEffects`.  Measured: ON_COMPLETION, an IO that shifts to CH8 and
    #: drives CH9 low leaves CH9 high while it waits for the OFIFO, and low once it completes
    #: (``P15 stalled IO with OUT1_L on CH9, DO = 0x0200 before``).
    stall_effects: StallEffects = StallEffects.ON_COMPLETION
    #: P18.  Whether ``CER.RSTn`` clears the two bit counts.  Measured: yes, as the SVD says it "will
    #: reset all status and registers including X/Y/A/B/PC/FIFO" (``CER.RST0``).  After 24 bits and
    #: a reset the fourth 8 bit sample is the first to push (``P18 steps to the first push after a
    #: core reset``), and after a load, which ends in a reset, the first word written goes to X at
    #: once, which it does only when no output bit is left (``P20 1 word(s) before the start``).
    reset_clears_bit_counts: bool = True
    #: P19.  Whether the extra right shift of ``ISHIFT`` / ``OSHIFT`` copies bit 31 into the bits
    #: it frees.  Measured for ``OSHIFT``: no, 0x80000000 popped with a right shift of 4 and then
    #: shifted out by 1 leaves X = 0x04000000 (``P19 pop 0x80000000 with OSHIFT = 4, then a shift
    #: of 1``).  ``ISHIFT`` is not probed and is taken to do the same.
    extra_right_shift_arithmetic: bool = False

    def __post_init__(self) -> None:
        for name, least in (("jmp_taken_cycles", 1), ("jmp_not_taken_cycles", 1), ("wait_cycles", 1),
                            ("mem_cycles", 1), ("wrap_cycles", 0), ("fetch_hclk", 1)):
            value = getattr(self, name)
            if type(value) is not int or value < least:
                raise ValueError(f"{name} = {value!r}: expected an integer of at least {least}")
        for name in ("jmp_dly_when_not_taken", "dec_when_not_taken", "dec_wide_registers", "compare_signed",
                     "compare_rn_first", "tcm_index_global", "end_on_taken_jmp", "add_sign_extends",
                     "half_write_keeps_other_half", "set_resets_bit_count", "set_half_resets_bit_count",
                     "reset_clears_bit_counts", "extra_right_shift_arithmetic"):
            if type(getattr(self, name)) is not bool:
                raise ValueError(f"{name} = {getattr(self, name)!r}: expected a bool")
        if not isinstance(self.out_r, OutR):
            raise ValueError(f"out_r = {self.out_r!r}: expected an OutR")
        if not isinstance(self.stall_effects, StallEffects):
            raise ValueError(f"stall_effects = {self.stall_effects!r}: expected a StallEffects")


#: Open points the model does not implement, by number.
NOT_MODELLED: Dict[str, str] = {
    "P3": "a signed GT / LT between a 16 bit and a 32 bit register",
    "P4": "EQCH / EQEVT compared with a register other than ZERO or ALL1",
    "P8": "a bus access of the core to the PTM itself, its registers or the TCM",
    "P10": "SET or JMP with OS, OC, OEREV or IN as an operand, or ACCUM into FIFO or EVTS",
    # The one reading on the board: a shift of 0 to CH10 and of 1 to CH11 in the IO that drives
    # CH10 high and CH11 low leaves both channels at 1 (``P16 shift 0 to CH10 and 1 to CH11, high
    # CH10, low CH11``), as if a 1 won over a 0.  One reading does not make that a rule.
    "P16": "two effects of one instruction that write the same channel",
    "P17": "an event the environment sets and clears in the same tick",
}

#: Behaviour that has no P number and that the sources do not describe far enough to model.
UNDOCUMENTED: Dict[str, str] = {
    "U1": "a register operand where no source gives it a meaning: ALL1 or EVTS read as a value, EVTC or "
          "ZERO written, FIFO read and written by one SET or read by a JMP, a 16 bit register in LDR / STR",
    # LSL and LSR by 32 and by 33 gave 0 on the board (``U2 lsl X / lsr Y by 32``, ``U2 lsl X / lsr Y
    # by 33``).  The immediate reaches 65535 and no source says how much of it counts, so two
    # readings do not make a rule for the others.
    "U2": "LSL / LSR by 32 bits or more",
    "U3": "use of a FIFO that is not enabled, a SET that pops the empty OFIFO without OBLOCK, or a SET "
          "and the automatic transfer that move a word through one FIFO in the same tick",
    "U4": "a word written to a full OFIFO from the CPU side",
    "U5": "an output shift of more bits than are left before the next automatic pop, or with no bit left "
          "without OBLOCK",
    # An illegal instruction sets ISR.ERRx and stops the core (docs/source/zh_CN/hal/ptm.md:228; SVD,
    # ISR.ERR0: "bus error or illegal instruction flag"), but no source says which words are illegal.
    "U6": "execution outside the instruction words of the program, or of a word the instruction set "
          "does not name",
    "U7": "a bus access at an address that is not a multiple of 4, which LDR / STR can compute",
}


class Unmodelled(Exception):
    """Execution reached behaviour the model does not define.

    ``item`` is a key of :data:`NOT_MODELLED` or :data:`UNDOCUMENTED`.
    """

    def __init__(self, item: str, what: str) -> None:
        if item not in NOT_MODELLED and item not in UNDOCUMENTED:
            raise ValueError(f"{item!r} is not an item of NOT_MODELLED or UNDOCUMENTED")
        super().__init__(f"{item}: {what}")
        self.item = item
        self.what = what
