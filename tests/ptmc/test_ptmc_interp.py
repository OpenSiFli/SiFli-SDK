#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Machine-level execution, stalls, jumps, register effects and memory accesses."""

from __future__ import annotations

import os
import sys
import unittest
from typing import List
from typing import Optional
from typing import Sequence
from typing import Tuple

HERE = os.path.dirname(os.path.realpath(__file__))
ROOT = os.path.realpath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "tools"))
sys.path.insert(0, HERE)

import ptmc_programs  # noqa: E402
from ptmc_programs import ccr  # noqa: E402
from ptmc_programs import d7_on_ch0  # noqa: E402
from ptmc_programs import icr  # noqa: E402
from ptmc_programs import ocr  # noqa: E402

from ptmc.machine import interp  # noqa: E402
from ptmc.machine import isa  # noqa: E402
from ptmc.machine.chips import sf32lb57x as chip  # noqa: E402
from ptmc.machine.env import BusAccess  # noqa: E402
from ptmc.machine.env import Faulted  # noqa: E402
from ptmc.machine.env import Finished  # noqa: E402
from ptmc.machine.env import NotModelled  # noqa: E402
from ptmc.machine.env import RunResult  # noqa: E402
from ptmc.machine.env import ScriptedEnv  # noqa: E402
from ptmc.machine.env import Unfinished  # noqa: E402
from ptmc.machine.isa import Cond  # noqa: E402
from ptmc.machine.isa import Op  # noqa: E402
from ptmc.machine.isa import Out  # noqa: E402
from ptmc.machine.isa import OutAct  # noqa: E402
from ptmc.machine.isa import Reg  # noqa: E402
from ptmc.machine.isa import Rel  # noqa: E402
from ptmc.machine.isa import Shift  # noqa: E402
from ptmc.machine.isa import ShiftDir  # noqa: E402
from ptmc.machine.isa import Tcm  # noqa: E402
from ptmc.machine.isa import Via  # noqa: E402
from ptmc.machine.isa import WaitSrc  # noqa: E402
from ptmc.machine.params import OutR  # noqa: E402
from ptmc.machine.params import Params  # noqa: E402
from ptmc.machine.params import StallEffects  # noqa: E402
from ptmc.machine.state import EntryState  # noqa: E402

#: The end marker of the examples: a WAIT that holds at once and takes one tick.
END = isa.Wait(WaitSrc.TRIG0, 0)
PULL8 = isa.Io(Shift(ShiftDir.PULL, 8))
PUSH8 = isa.Io(Shift(ShiftDir.PUSH, 8))
PULL16 = isa.Io(Shift(ShiftDir.PULL, 16))
PUSH16 = isa.Io(Shift(ShiftDir.PUSH, 16))


def words(*instructions: isa.Instruction) -> List[int]:
    return [isa.encode(instruction) for instruction in instructions]


def out(channel: int, act: OutAct = OutAct.H) -> isa.Io:
    """IO that does one single output action on core output ``channel``."""
    return isa.Io(om=Out(channel, act))


def jmp(target: isa.Target, rn=Reg.ZERO, cond: Cond = Cond.EQ, rm: Reg = Reg.ZERO, dly: int = 0) -> isa.Jmp:
    """JMP; without a condition it compares ZERO with ZERO and is always taken."""
    return isa.Jmp(target, rn, cond, rm, dly)


def run(program: Sequence[int], *, ccr: int = 0, icr: int = 0, ocr: int = 0, entry: EntryState = EntryState(),
        limit: int = 64, params: Params = Params(), core: int = 0, evtauto: bool = False,
        pub: Sequence[Reg] = (), env=None, ram: Sequence[int] = (), ram_base: int = chip.HPSYS_RAM0_BASE,
        **script) -> RunResult:
    """Run ``program``; ``script`` goes to :class:`ScriptedEnv` unless ``env`` is given."""
    env = ScriptedEnv(**script) if env is None else env
    return interp.run(program, ccr, icr, ocr, entry, env, limit, params, core=core, evtauto=evtauto, pub=pub,
                      ram=ram, ram_base=ram_base)


def levels(result: RunResult) -> List[int]:
    return [obs.do for obs in result.trace]


def pushes(result: RunResult) -> List[Tuple[int, int]]:
    return [(obs.tick, obs.ififo_pushed) for obs in result.trace if obs.ififo_pushed is not None]


def rise(result: RunResult, channel: int = 0) -> Optional[int]:
    """First tick after which the output value of ``channel`` is 1."""
    for obs in result.trace:
        if (obs.do >> channel) & 1:
            return obs.tick
    return None


def starts_of(result: RunResult, address: int) -> List[int]:
    return [tick for tick, at in result.starts if at == address]


class DvpCaptureTest(unittest.TestCase):
    """The capture program of rtos/rtthread/bsp/sifli/drivers/drv_dcmi.c:93-102.

    The camera sends one byte per period of 8 ticks, the clock low in ticks
    0..3 of a period and high in 4..7 (``ptmc_programs.dvp_pins``).  For the
    frames 11 22 33 44 and A1 A2 A3 A4, period by period::

        0 VSYNC   1 blank   2..5 11 22 33 44   6 blank   7..8 VSYNC
        9 blank   10..13 A1 A2 A3 A4   14 blank   15.. VSYNC

    The program, tick by tick (address: instruction):

    ===== ===================================================================
    0     0: Y = 0
    1     1: WAIT VSYNC == 1, holds
    2     2: WAIT VSYNC == 0, holds in tick 8, the first of period 1
    9     3: WAIT clock == 0, holds
    10    4: WAIT clock == 1, holds in tick 12
    13    5: VSYNC is low, no jump
    14    6: HSYNC is low, back to 3
    15    3: WAIT clock == 0, holds in tick 16, the first of period 2
    17    4: WAIT clock == 1, holds in tick 20
    21    5: no jump
    22    6: HSYNC is high, no jump
    23    7: IO samples 11, three ticks after the clock was seen high
    24    8: back to 3
    25    3, then the same 8 ticks per byte: samples in 31, 39 and 47
    48    8: back to 3; 49: 3; 50: 4, holds in tick 52; 53: 5; 54: 6 jumps
    55    3: holds in tick 56, the first of period 7
    57    4: holds in tick 60
    61    5: VSYNC is high, to 9
    62    9: X = X + 1; address 9 is END0, REP = 255: again from address 0
    63    0: Y = 0, and the second frame like the first, 64 ticks later
    ===== ===================================================================
    """

    WORDS = ptmc_programs.words(ptmc_programs.DCMI_C, "core_code")
    # drv_dcmi.c:109-116: END0 on the last word, REP = 255; IFIFO, IAUTO and IRSH set, IBLOCK and IBASE 0
    CCR = ccr(rep=255, end0=9)
    ICR = icr(ififo=1, iauto=1, irsh=1)
    FRAMES = ((0x11, 0x22, 0x33, 0x44), (0xA1, 0xA2, 0xA3, 0xA4))
    TICKS = 17 * ptmc_programs.DVP_PERIOD
    SAMPLES = [23, 31, 39, 47, 87, 95, 103, 111]

    def capture(self, frames=FRAMES, pins=None, **arguments) -> RunResult:
        pins = ptmc_programs.dvp_pins(ptmc_programs.dvp_slots(*frames)) if pins is None else pins
        return run(self.WORDS, ccr=self.CCR, icr=self.ICR, limit=self.TICKS, pins=pins, **arguments)

    def test_two_frames_of_four_bytes(self):
        # D7 is IN0 and goes to Y[31]: a byte enters at Y[31:24] as it is, the first of four ends lowest
        result = self.capture()
        self.assertEqual(pushes(result), [(47, 0x44332211), (111, 0xA4A3A2A1)])
        self.assertEqual([result.trace[tick].ififo_level for tick in (46, 47, 110, 111)], [0, 1, 1, 2])
        self.assertEqual(result.outcome, Unfinished(self.TICKS))
        self.assertEqual(len(result.trace), self.TICKS)

    def test_the_frame_counter_goes_on_from_its_entry_value(self):
        result = self.capture(entry=EntryState(x=7), pub=(Reg.X,))
        counter = [obs.pub[0] for obs in result.trace]
        self.assertEqual(counter, [7] * 62 + [8] * 64 + [9] * 10)
        self.assertEqual(result.final.x, 9)

    def test_the_first_line_instruction_by_instruction(self):
        result = self.capture()
        self.assertEqual(list(result.starts[:19]),
                         [(0, 0), (1, 1), (2, 2), (9, 3), (10, 4), (13, 5), (14, 6), (15, 3), (17, 4), (21, 5),
                          (22, 6), (23, 7), (24, 8), (25, 3), (26, 4), (29, 5), (30, 6), (31, 7), (32, 8)])
        self.assertEqual([entry for entry in result.starts if 48 <= entry[0] <= 63],
                         [(48, 8), (49, 3), (50, 4), (53, 5), (54, 6), (55, 3), (57, 4), (61, 5), (62, 9), (63, 0)])

    def test_a_byte_is_sampled_three_ticks_after_the_clock_was_seen_high(self):
        pins = ptmc_programs.dvp_pins(ptmc_programs.dvp_slots(*self.FRAMES))
        result = self.capture()
        self.assertEqual(starts_of(result, 7), self.SAMPLES)
        for sample in self.SAMPLES:
            with self.subTest(sample=sample):
                # the WAIT for the high clock already ran in the tick before it saw the clock high
                seen = sample - 3
                self.assertTrue(pins(seen) & ptmc_programs.DVP_PCLK)
                self.assertFalse(pins(seen - 1) & ptmc_programs.DVP_PCLK)
                self.assertLess(max(tick for tick in starts_of(result, 4) if tick <= seen), seen)
                # and the next instruction started two ticks before the sample
                self.assertIn(sample - 2, starts_of(result, 5))

    def test_the_levels_of_the_sampling_tick_are_what_is_shifted_in(self):
        # the data lines carry the number of the tick: the words tell which ticks were sampled
        camera = ptmc_programs.dvp_pins(ptmc_programs.dvp_slots(*self.FRAMES))
        result = self.capture(pins=lambda tick: (camera(tick) & ~0xFF) | d7_on_ch0(tick & 0xFF))
        # 23, 31, 39, 47 and 87, 95, 103, 111 in hexadecimal, the first sample lowest
        self.assertEqual(pushes(result), [(47, 0x2F271F17), (111, 0x6F675F57)])

    def test_frames_of_three_and_four_bytes(self):
        # the clear of Y at the start of a frame also clears the count (P12): a frame of 3 bytes pushes
        # nothing and the next frame is a window of its own
        result = self.capture(frames=((0x11, 0x22, 0x33), (0xA1, 0xA2, 0xA3, 0xA4)), pub=(Reg.Y,))
        self.assertEqual([word for _tick, word in pushes(result)], [0xA4A3A2A1])
        self.assertEqual((result.final.y, result.final.y_cnt), (0, 0))

    def test_p12_a_clear_that_leaves_the_count_does_not_realign_the_frames(self):
        # 24 bits are counted when the first frame ends: A1 completes the window and is pushed over the
        # cleared Y, A2 A3 A4 stay in Y
        result = self.capture(frames=((0x11, 0x22, 0x33), (0xA1, 0xA2, 0xA3, 0xA4)), pub=(Reg.Y,),
                              params=Params(set_resets_bit_count=False))
        self.assertEqual([word for _tick, word in pushes(result)], [0xA1000000])
        # A4 is in period 12 and sampled in its last tick; the next pass clears Y and leaves the count
        self.assertEqual(result.trace[12 * ptmc_programs.DVP_PERIOD + 7].pub, (0xA4A3A2A1,))
        self.assertEqual((result.final.y, result.final.y_cnt), (0, 24))

    def test_the_cpu_reads_the_words(self):
        # SVD IFIFOn.DAT: "Read this entry to pop IFIFO. Return 0 if IFIFO empty."
        result = self.capture(ififo_take={60: 1, 120: 1, 130: 1})
        self.assertEqual([result.trace[tick].ififo_taken for tick in (59, 60, 120, 130)],
                         [(), (0x44332211,), (0xA4A3A2A1,), (0,)])
        self.assertEqual([result.trace[tick].ififo_level for tick in (59, 60, 111, 120)], [1, 0, 1, 0])


class SampleProgramTest(unittest.TestCase):
    """``program_sample`` of example/hal/ptm/ptm_io/src/main.c:197-198: sample 8 channels, end marker."""

    WORDS = ptmc_programs.words(ptmc_programs.PTM_IO_C, "program_sample")
    # main.c:226-236: IFIFO, IAUTO and IRSH set, ILIMIT = 8; REP = 0, END0 = 1
    CCR = ccr(rep=0, end0=1)
    ICR = icr(ififo=1, iauto=1, irsh=1, ilimit=8)

    def test_the_first_word_holds_what_y_held(self):
        # Y moves right by 8 and the 8 levels, all low, enter at the top; the whole of Y is pushed
        for entry_y, word in ((0x00000000, 0x00000000), (0x0000FF00, 0x000000FF)):
            with self.subTest(entry_y=entry_y):
                result = run(self.WORDS, ccr=self.CCR, icr=self.ICR, entry=EntryState(y=entry_y))
                self.assertEqual(pushes(result), [(0, word)])
                self.assertEqual(result.outcome, Finished(2))

    def test_the_levels_enter_at_the_top_of_y(self):
        result = run(self.WORDS, ccr=self.CCR, icr=self.ICR, entry=EntryState(y=0x0000FF00), pins=0b00000101)
        self.assertEqual(pushes(result), [(0, 0xA00000FF)])

    def test_a_threshold_of_32_pushes_when_the_entry_count_is_24(self):
        # ILIMIT = 0 stands for 32 (SVD ICRx.ILIMIT)
        whole_word = icr(ififo=1, iauto=1, irsh=1)
        fresh = run(self.WORDS, ccr=self.CCR, icr=whole_word, entry=EntryState(y_cnt=0), pins=d7_on_ch0(0xB1))
        self.assertEqual((pushes(fresh), fresh.final.y_cnt, fresh.final.ififo), ([], 8, ()))
        partial = run(self.WORDS, ccr=self.CCR, icr=whole_word, entry=EntryState(y_cnt=24), pins=d7_on_ch0(0xB1))
        self.assertEqual((pushes(partial), partial.final.y_cnt, partial.final.ififo),
                         ([(0, 0xB1000000)], 0, (0xB1000000,)))

    def sample(self, entry: EntryState, byte: int) -> RunResult:
        return run(self.WORDS, ccr=self.CCR, icr=icr(ififo=1, iauto=1, irsh=1), entry=entry, pins=d7_on_ch0(byte))

    def test_a_run_goes_on_where_the_one_before_stopped(self):
        # started again without a reset the core keeps Y and the count: the fourth byte fills the word
        state = EntryState()
        for byte in (0x11, 0x22, 0x33):
            result = self.sample(state, byte)
            self.assertEqual(pushes(result), [])
            state = result.final
        self.assertEqual((state.y, state.y_cnt), (0x33221100, 24))
        self.assertEqual(pushes(self.sample(state, 0x44)), [(0, 0x44332211)])

    def test_p18_the_first_word_after_a_core_reset(self):
        # 24 bits are counted, the core is reset, then B1 B2 B3 B4 come in one per run
        counted = EntryState()
        for byte in (0x11, 0x22, 0x33):
            counted = self.sample(counted, byte).final
        for params, expected in ((Params(), [[], [], [], [(0, 0xB4B3B2B1)]]),
                                 (Params(reset_clears_bit_counts=False), [[(0, 0xB1000000)], [], [], []])):
            with self.subTest(params=params):
                state = EntryState.after_reset(params, before=counted)
                seen = []
                for byte in (0xB1, 0xB2, 0xB3, 0xB4):
                    result = self.sample(state, byte)
                    seen.append(pushes(result))
                    state = result.final
                self.assertEqual(seen, expected)


class FifoStallTest(unittest.TestCase):
    """A core that waits for a FIFO (SVD ``ICRx.IBLOCK`` / ``OCRx.OBLOCK``)."""

    FULL = tuple(range(1, 9))  # the IFIFO holds 8 words while the OFIFO is disabled

    #: 0: sample 8 channels, which fills the threshold; 1: CH0 high; 2: end marker
    SAMPLE = words(PULL8, out(0), END)
    #: 0 and 1: sample 8 channels each; 2: CH0 high; 3: end marker
    SAMPLE2 = words(PULL8, PULL8, out(0), END)

    def sample(self, block: int, held: Tuple[int, ...], program=SAMPLE, **arguments) -> RunResult:
        return run(program, ccr=ccr(end0=len(program) - 1),
                   icr=icr(ififo=1, iauto=1, irsh=1, iblock=block, ilimit=8),
                   entry=EntryState(ififo=held), pins=lambda tick: d7_on_ch0(0x10 + tick), **arguments)

    def test_with_room_in_the_ififo_nothing_waits(self):
        result = self.sample(1, self.FULL[:7])
        self.assertEqual((pushes(result), levels(result), result.outcome), ([(0, 0x10000000)], [0, 1, 1], Finished(3)))

    def test_a_complete_word_does_not_hold_the_shift_that_completes_it(self):
        # P21: the word of tick 0 waits in Y for room, and the run goes on
        result = self.sample(1, self.FULL, ififo_take={5: 1})
        self.assertEqual((levels(result), result.outcome), ([0, 1, 1], Finished(3)))
        self.assertEqual(pushes(result), [])
        self.assertEqual((result.final.y, result.final.y_cnt), (0x10000000, 8))

    def test_what_follows_is_as_late_as_the_cpu_reads(self):
        # the word of tick 0 waits in Y; the second sample waits for its push, which is made at the end of
        # the tick of the read, and completes in the tick after
        for late in (1, 4, 9):
            with self.subTest(late=late):
                result = self.sample(1, self.FULL, self.SAMPLE2, ififo_take={late: 1})
                self.assertEqual(rise(result), 2 + late)
                self.assertEqual(result.outcome, Finished(4 + late))
                self.assertEqual(pushes(result), [(late, 0x10000000)])
                # P15 default: the levels sampled are those of the tick the instruction completes in
                self.assertEqual(result.final.y, ((0x11 + late) << 24) | 0x00100000)
                self.assertEqual(starts_of(result, 2), [2 + late])

    def test_a_read_in_the_tick_of_the_push_makes_room_in_time(self):
        result = self.sample(1, self.FULL, ififo_take={0: 1})
        self.assertEqual((pushes(result), result.outcome), ([(0, 0x10000000)], Finished(3)))

    def test_p15_the_levels_of_the_tick_the_instruction_started_in(self):
        # the second sample enters Y in tick 1, before it waits, and moves the word that waits there
        result = self.sample(1, self.FULL, self.SAMPLE2, ififo_take={4: 1},
                             params=Params(stall_effects=StallEffects.ON_ENTRY))
        self.assertEqual((pushes(result), result.outcome), ([(4, 0x11100000)], Finished(8)))

    def test_a_cpu_that_never_reads_leaves_the_task_unfinished(self):
        result = self.sample(1, self.FULL, self.SAMPLE2, limit=20)
        self.assertEqual(result.outcome, Unfinished(20))
        self.assertEqual((pushes(result), rise(result)), ([], None))
        self.assertEqual({obs.ififo_level for obs in result.trace}, {8})
        self.assertEqual(result.starts, ((0, 0), (1, 1)))

    def test_a_core_that_waits_until_the_window_ends_is_unfinished(self):
        # 24 bits counted and the IFIFO full: the first 16 bits complete the word, which waits in Y with the
        # count held at 32, and the next 16 wait.  Whichever tick that sample is taken in (P15), the run
        # ends as any other that waits.  With room from tick 3 on, the word is pushed at the end of tick 3
        # and the IO completes in tick 4.
        program = words(PULL16, PULL16, END)
        for effects in StallEffects:
            for take, outcome, counted in (({}, Unfinished(6), 32), ({3: 1}, Finished(6), 16)):
                with self.subTest(effects=effects, take=take):
                    result = run(program, ccr=ccr(end0=2), icr=icr(ififo=1, iauto=1, irsh=1, iblock=1),
                                 entry=EntryState(y_cnt=24, ififo=self.FULL), pins=0xFFFF, limit=6,
                                 params=Params(stall_effects=effects), ififo_take=take)
                    self.assertEqual((result.outcome, result.final.y_cnt), (outcome, counted))

    def test_the_delay_of_an_io_that_waited_comes_after_the_tick_it_completed_in(self):
        # 0: sample 8 channels; 1: sample 8 channels and hold 3 ticks; 2: CH0 high; 3: end marker.  The
        # word of tick 0 is pushed at the end of tick 4: the IO completes in tick 5, holds the ticks 6..8,
        # and CH0 goes high in tick 9
        program = words(PULL8, isa.Io(Shift(ShiftDir.PULL, 8), dly=3), out(0), END)
        for effects in StallEffects:
            with self.subTest(effects=effects):
                result = run(program, ccr=ccr(end0=3), icr=icr(ififo=1, iauto=1, irsh=1, iblock=1, ilimit=8),
                             entry=EntryState(ififo=self.FULL), ififo_take={4: 1},
                             params=Params(stall_effects=effects))
                self.assertEqual((rise(result), result.outcome), (9, Finished(11)))
                # without the wait it is tick 5
                result = run(program, ccr=ccr(end0=3), icr=icr(ififo=1, iauto=1, irsh=1, iblock=1, ilimit=8),
                             params=Params(stall_effects=effects))
                self.assertEqual((rise(result), result.outcome), (5, Finished(7)))
        # the output side: the OFIFO gets its word in tick 2, X at the end of it, CH9 goes high in tick
        # 3 + 1 + 3
        program = words(isa.Io(Shift(ShiftDir.PUSH, 8), dly=3), out(9), END)
        result = self.shift(1, program, end0=2, ofifo_put={2: (0x000000C1,)})
        self.assertEqual((rise(result, 9), result.outcome), (7, Finished(9)))

    def test_without_iblock_the_word_is_lost_and_no_tick_with_it(self):
        # the word of tick 0 waits in Y and the sample of tick 1 drops it (P21)
        result = self.sample(0, self.FULL, self.SAMPLE2)
        self.assertEqual((levels(result), result.outcome), ([0, 0, 1, 1], Finished(4)))
        self.assertEqual([(obs.ififo_pushed, obs.ififo_dropped) for obs in result.trace[:2]],
                         [(None, None), (None, 0x10000000)])
        self.assertEqual((result.final.ififo, result.final.y_cnt), (self.FULL, 8))

    #: 0: shift 8 bits of X out; 1: end marker
    SHIFT = words(PUSH8, END)

    def shift(self, block: int, program=SHIFT, end0: int = 1, **arguments) -> RunResult:
        return run(program, ccr=ccr(end0=end0), ocr=ocr(ofifo=1, oauto=1, orsh=1, oblock=block, olimit=8), **arguments)

    def test_an_empty_ofifo_holds_the_core_until_the_cpu_writes(self):
        # the word of tick 3 goes to X at the end of it (P20) and is shifted out in tick 4
        result = self.shift(1, ofifo_put={3: (0x000000C1,)})
        self.assertEqual(levels(result), [0, 0, 0, 0, 0xC1, 0xC1])
        self.assertEqual([obs.ofifo_popped for obs in result.trace], [None, None, None, 0xC1, None, None])
        self.assertEqual(result.outcome, Finished(6))

    def test_an_ofifo_that_stays_empty_leaves_the_task_unfinished(self):
        result = self.shift(1, limit=12)
        self.assertEqual((result.outcome, set(levels(result))), (Unfinished(12), {0}))

    def test_without_oblock_a_shift_with_no_bit_left_is_not_modelled(self):
        result = self.shift(0, entry=EntryState(x=0xFFFFFFFF, do=0x00FF))
        self.assertEqual((result.trace, result.outcome.tick, result.outcome.item), ((), 0, "U5"))

    def test_p15_the_single_output_of_an_io_that_waits(self):
        # one IO shifts 8 bits out and pulls CH9 low; CH9 is high at entry and the OFIFO empty until tick 2
        program = words(isa.Io(Shift(ShiftDir.PUSH, 8), om=Out(9, OutAct.L)), END)
        for effects, expected in ((StallEffects.ON_COMPLETION, [0x200, 0x200, 0x200, 0x0C1, 0x0C1]),
                                  (StallEffects.ON_ENTRY, [0x000, 0x000, 0x000, 0x0C1, 0x0C1])):
            with self.subTest(effects=effects):
                result = self.shift(1, program, entry=EntryState(do=0x200), ofifo_put={2: (0x000000C1,)},
                                    params=Params(stall_effects=effects))
                self.assertEqual((levels(result), result.outcome), (expected, Finished(5)))

    def test_a_set_that_pops_waits_too(self):
        # SVD OCRx.OBLOCK: "Related instruction are PTM_IO and PTM_SET"
        program = words(isa.Set(Reg.X, Reg.FIFO, Op.ADD, 1), out(0), END)
        result = run(program, ccr=ccr(end0=2), ocr=ocr(ofifo=1, oblock=1), ofifo_put={5: (0x40,)}, pub=(Reg.X,))
        self.assertEqual((rise(result), result.outcome), (6, Finished(8)))
        self.assertEqual([obs.pub[0] for obs in result.trace[4:6]], [0, 0x41])


class MemoryTest(unittest.TestCase):
    #: X = [0x20000000]; [0x20000004] = X; Y = [X - 4]; [X + 8] = Y; end marker
    PROGRAM = words(isa.Ldm(Reg.X, 0x20000000), isa.Stm(Reg.X, 0x20000004), isa.Ldr(Reg.Y, Reg.X, -4),
                    isa.Str(Reg.Y, Reg.X, 8), END)

    def test_every_access_is_in_the_trace_with_address_and_data(self):
        result = run(self.PROGRAM, ccr=ccr(end0=4), memory={0x20000000: 0x20001000, 0x20000FFC: 0x55AA55AA})
        self.assertEqual([obs.bus for obs in result.trace],
                         [BusAccess(0x20000000, False, 0x20001000, False),
                          BusAccess(0x20000004, True, 0x20001000, False),
                          # the 16 bit offset is signed (ptm_ins.h:612): 0x20001000 - 4
                          BusAccess(0x20000FFC, False, 0x55AA55AA, False),
                          BusAccess(0x20001008, True, 0x55AA55AA, False),
                          None])
        self.assertEqual(result.outcome, Finished(5))
        self.assertEqual((result.final.x, result.final.y), (0x20001000, 0x55AA55AA))

    def test_a_word_stored_is_the_word_loaded_later(self):
        program = words(isa.Set(Reg.X, Reg.ZERO, Op.ADD, 0x22), isa.Stm(Reg.X, 0x20000010),
                        isa.Ldm(Reg.Y, 0x20000010), END)
        result = run(program, ccr=ccr(end0=3), memory={0x20000010: 0xFFFFFFFF})
        self.assertEqual(result.final.y, 0x22)

    def test_the_fault_program_of_the_example(self):
        # example/hal/ptm/ptm_multi/src/main.c:73-77, PTM_LDM(PTM_X, 0xDEADBEEFU): the macro keeps bits
        # 30..2 of the address, (0xDEADBEEF >> 2) & 0x1FFFFFFF = 0x17AB6FBB, under the opcode 0x80000000.
        # The core reads 0x17AB6FBB << 2.
        result = run([0x97AB6FBB, isa.encode(END)], ccr=ccr(end0=1), bus_errors=[0x5EADBEEC], evtauto=True)
        # the address is far from the PTM itself (PTM1_BASE 0x500a1000): the access is made and fails
        self.assertFalse(chip.is_ptm_addr(0x5EADBEEC))
        self.assertEqual(result.outcome, Faulted(tick=0, at=0))
        self.assertEqual([obs.bus for obs in result.trace], [BusAccess(0x5EADBEEC, False, None, True)])
        # a task that is aborted has not ended: no automatic event
        self.assertEqual((result.trace[0].events_set, result.final.events), (0, 0))

    def test_a_fault_names_the_instruction_and_stops_the_core_there(self):
        for bad in (isa.Ldm(Reg.X, 0x40000000), isa.Stm(Reg.Y, 0x40000000), isa.Ldr(Reg.X, Reg.Y, 0x100),
                    isa.Str(Reg.X, Reg.Y, 0x100)):
            with self.subTest(bad=bad):
                program = words(isa.Set(Reg.X, Reg.ZERO, Op.ADD, 0x22), out(1), bad, out(0), END)
                result = run(program, ccr=ccr(end0=4), entry=EntryState(y=0x3FFFFF00), bus_errors=[0x40000000])
                self.assertEqual(result.outcome, Faulted(tick=2, at=2))
                self.assertEqual(levels(result), [0, 2, 2])
                self.assertEqual(result.final.x, 0x22)
                self.assertTrue(result.trace[2].bus.error)
                self.assertEqual(result.trace[2].bus.addr, 0x40000000)

    def test_p8_the_ticks_of_a_memory_access(self):
        program = words(isa.Ldm(Reg.X, 0x20000000), out(0), END)
        for cycles in (1, 2, 3):
            with self.subTest(cycles=cycles):
                result = run(program, ccr=ccr(end0=2), params=Params(mem_cycles=cycles))
                self.assertEqual((rise(result), result.outcome), (cycles, Finished(cycles + 2)))
                # the access is made in the first tick of the instruction
                self.assertEqual([obs.bus is not None for obs in result.trace], [True] + [False] * (cycles + 1))


class EndAndRepeatTest(unittest.TestCase):
    """``CCRx.REP`` / ``END0`` / ``END1`` and the automatic event (SVD; docs/source/zh_CN/hal/ptm.md:219, :224)."""

    #: 0: CH0 high; 1: CH0 low
    BLINK = [0x4C000000, 0x48000000]

    def test_rep_255_repeats_forever(self):
        result = run(self.BLINK, ccr=ccr(rep=255, end0=1), limit=7)
        self.assertEqual((levels(result), result.outcome), ([1, 0, 1, 0, 1, 0, 1], Unfinished(7)))
        # and is no count: 256 passes would be over after 512 ticks
        self.assertEqual(run(self.BLINK, ccr=ccr(rep=255, end0=1), limit=600).outcome, Unfinished(600))

    def test_rep_0_runs_once(self):
        result = run(self.BLINK, ccr=ccr(rep=0, end0=1))
        self.assertEqual((levels(result), result.outcome), ([1, 0], Finished(2)))

    def test_rep_n_runs_n_plus_1_passes(self):
        # docs/source/zh_CN/hal/ptm.md:219: "REP = 2" runs the program 3 times
        for rep in (1, 2, 5):
            with self.subTest(rep=rep):
                result = run(self.BLINK, ccr=ccr(rep=rep, end0=1))
                self.assertEqual((levels(result), result.outcome), ([1, 0] * (rep + 1), Finished(2 * rep + 2)))

    def test_rep_254_is_a_number_of_repetitions(self):
        result = run(self.BLINK, ccr=ccr(rep=254, end0=1), limit=600)
        self.assertEqual(result.outcome, Finished(510))

    def test_end1_ends_like_end0(self):
        program = words(out(0), out(1), out(2), out(3))
        for end0, end1, ticks in ((0, 2, 3), (3, 1, 2), (2, 2, 3), (3, 0, 4)):
            with self.subTest(end0=end0, end1=end1):
                self.assertEqual(run(program, ccr=ccr(end0=end0, end1=end1)).outcome, Finished(ticks))

    def test_the_delay_of_the_last_instruction_belongs_to_the_task(self):
        # ptm.md:224: the delay of an idle instruction used as the end marker takes effect
        result = run(words(out(0), isa.Wait(WaitSrc.TRIG0, 0, 5)), ccr=ccr(end0=1))
        self.assertEqual(result.outcome, Finished(7))
        result = run(words(out(0), isa.Io(om=Out(1, OutAct.H), dly=3)), ccr=ccr(end0=1))
        self.assertEqual((levels(result), result.outcome), ([1, 3, 3, 3, 3], Finished(5)))

    def test_address_0_is_never_the_end(self):
        # END0 = END1 = 0 means no end address: the task does not end after the instruction at address 0
        program = self.BLINK + words(jmp(Rel(-2)))
        result = run(program, ccr=ccr(rep=0, end0=0, end1=0), limit=9)
        self.assertEqual((levels(result), result.outcome), ([1, 0, 0, 1, 0, 0, 1, 0, 0], Unfinished(9)))

    def test_a_pass_keeps_the_registers(self):
        # ptm_multi/src/main.c:60-65: the helper counts its passes in Y
        helper = ptmc_programs.words(ptmc_programs.PTM_MULTI_C, "program_helper")
        result = run(helper, ccr=ccr(rep=255, end0=2), limit=9, pub=(Reg.Y,), core=1)
        self.assertEqual([obs.pub[0] for obs in result.trace], [0, 0, 1, 1, 1, 2, 2, 2, 3])

    def test_the_counting_loop_of_ptm_macro(self):
        # example/hal/ptm/ptm_macro/src/main.c:112-115 with END0 = 3 and REP = 0 (:132-133).
        # tick 0: B = 5.  Ticks 1..12: six times "X += 3" and the JMP, which is taken while B is 5, 4,
        # 3, 2, 1 and not when B is 0.  Tick 13: end marker.  testcase.yaml:28 expects "X = 18".
        program = ptmc_programs.words(ptmc_programs.PTM_MACRO_C, "program_loop")
        result = run(program, ccr=ccr(rep=0, end0=3), pub=(Reg.X,))
        self.assertEqual(result.outcome, Finished(14))
        self.assertEqual(result.final.x, 18)
        self.assertEqual(starts_of(result, 1), [1, 3, 5, 7, 9, 11])
        self.assertEqual([obs.pub[0] for obs in result.trace], [0, 3, 3, 6, 6, 9, 9, 12, 12, 15, 15, 18, 18, 18])

    def test_p2_the_counter_after_the_loop(self):
        program = ptmc_programs.words(ptmc_programs.PTM_MACRO_C, "program_loop")
        self.assertEqual(run(program, ccr=ccr(end0=3)).final.b, 0xFFFF)
        only_taken = run(program, ccr=ccr(end0=3), params=Params(dec_when_not_taken=False))
        self.assertEqual((only_taken.final.b, only_taken.final.x), (0, 18))

    #: example/hal/ptm/ptm_io/src/main.c:108-109: 0: 101 ticks of delay; 1: back to 0
    DELAY_LOOP = ptmc_programs.words(ptmc_programs.PTM_IO_C, "program_loop")
    LOOP_STARTS = ((0, 0), (101, 1), (102, 0), (203, 1), (204, 0), (305, 1), (306, 0))

    def test_the_delay_loop_wraps_like_it_jumps(self):
        # as written (main.c:138-141) the pass ends on the JMP; with END0 = 0 only the JMP closes the loop
        hand = run(self.DELAY_LOOP, ccr=ccr(rep=255, end0=1), limit=310)
        derived = run(self.DELAY_LOOP, ccr=ccr(rep=0, end0=0), limit=310)
        self.assertEqual(hand.starts, self.LOOP_STARTS)
        self.assertEqual(derived.starts, self.LOOP_STARTS)
        self.assertEqual(hand.trace, derived.trace)
        self.assertEqual((hand.outcome, derived.outcome), (Unfinished(310), Unfinished(310)))

    def test_p14_a_wrap_that_takes_a_tick_makes_the_two_differ(self):
        slow = Params(wrap_cycles=1)
        hand = run(self.DELAY_LOOP, ccr=ccr(rep=255, end0=1), limit=310, params=slow)
        derived = run(self.DELAY_LOOP, ccr=ccr(rep=0, end0=0), limit=310, params=slow)
        self.assertEqual(hand.starts, ((0, 0), (101, 1), (103, 0), (204, 1), (206, 0), (307, 1), (309, 0)))
        self.assertEqual(derived.starts, self.LOOP_STARTS)

    def test_p14_the_ticks_of_a_wrap(self):
        for cycles, expected in ((0, [1, 0, 1, 0, 1, 0]), (1, [1, 0, 0, 1, 0, 0, 1, 0]),
                                 (2, [1, 0, 0, 0, 1, 0, 0, 0, 1, 0])):
            with self.subTest(cycles=cycles):
                result = run(self.BLINK, ccr=ccr(rep=2, end0=1), params=Params(wrap_cycles=cycles))
                # the end of the task is not a wrap
                self.assertEqual((levels(result), result.outcome), (expected, Finished(len(expected))))

    def test_p6_a_taken_jump_at_the_end_address(self):
        # 0: CH0 high; 1: to 3 (END0); 2: CH1 high; 3: CH2 high; 4: end marker (END1)
        program = words(out(0), jmp(Rel(2)), out(1), out(2), END)
        ends = run(program, ccr=ccr(end0=1, end1=4))
        self.assertEqual((levels(ends), ends.outcome), ([1, 1], Finished(2)))
        jumps = run(program, ccr=ccr(end0=1, end1=4), params=Params(end_on_taken_jmp=False))
        self.assertEqual((levels(jumps), jumps.outcome), ([1, 1, 5, 5], Finished(4)))

    def test_p6_a_jump_that_is_not_taken_ends_the_task_either_way(self):
        program = words(out(0), jmp(Rel(2), Reg.X, Cond.NEQ, Reg.X), out(1), out(2), END)
        for params in (Params(), Params(end_on_taken_jmp=False)):
            with self.subTest(params=params):
                self.assertEqual(run(program, ccr=ccr(end0=1, end1=4), params=params).outcome, Finished(2))

    def test_p6_the_delay_loop_with_one_pass(self):
        ends = run(self.DELAY_LOOP, ccr=ccr(rep=0, end0=1), limit=310)
        self.assertEqual(ends.outcome, Finished(102))
        jumps = run(self.DELAY_LOOP, ccr=ccr(rep=0, end0=1), limit=310, params=Params(end_on_taken_jmp=False))
        self.assertEqual((jumps.outcome, jumps.starts), (Unfinished(310), self.LOOP_STARTS))

    def test_p6_a_jump_that_wins_does_not_wrap(self):
        params = Params(end_on_taken_jmp=False, wrap_cycles=1)
        result = run(self.DELAY_LOOP, ccr=ccr(rep=255, end0=1), limit=310, params=params)
        self.assertEqual(result.starts, self.LOOP_STARTS)

    def test_the_automatic_event_is_set_once_when_the_task_ends(self):
        # SVD IER.EVTAUTOn: event n is set "when core n execution done (repetition done)"
        result = run(self.BLINK, ccr=ccr(rep=2, end0=1), core=2, evtauto=True)
        self.assertEqual([obs.events_set for obs in result.trace], [0, 0, 0, 0, 0, 4])
        self.assertEqual([obs.events for obs in result.trace], [0, 0, 0, 0, 0, 4])
        self.assertEqual(result.outcome, Finished(6))

    def test_no_automatic_event_without_evtauto_or_without_an_end(self):
        silent = run(self.BLINK, ccr=ccr(rep=2, end0=1), core=2)
        self.assertEqual((silent.final.events, silent.outcome), (0, Finished(6)))
        endless = run(self.BLINK, ccr=ccr(rep=255, end0=1), core=2, evtauto=True, limit=40)
        self.assertEqual({obs.events_set for obs in endless.trace}, {0})


class WaitTest(unittest.TestCase):
    """WAIT: "wait until Src == Pol, then delay Dly" (drivers/Include/ptm_ins.h:570-575).

    Every test runs ``0: the WAIT; 1: CH0 high; 2: end marker``.  A WAIT that
    sees its condition in tick ``t`` lets the IO start in ``t + 1 + dly``.
    """

    def wait(self, src: WaitSrc, pol: int, dly: int = 0, **arguments) -> RunResult:
        return run(words(isa.Wait(src, pol, dly), out(0), END), ccr=ccr(end0=2), **arguments)

    def test_a_pure_delay_takes_1_plus_dly_ticks(self):
        # docs/source/zh_CN/hal/ptm.md:190: source 0 with polarity 0 always holds
        for dly in (0, 1, 100, 0xFFFF):
            with self.subTest(dly=dly):
                result = self.wait(WaitSrc.TRIG0, 0, dly, limit=dly + 8)
                self.assertEqual((rise(result), result.outcome), (1 + dly, Finished(3 + dly)))

    def test_a_pin_is_sampled_in_every_tick(self):
        # IN3 is CH7 with IBASE = 4, and high in tick 5 only; CH3 is high all the time
        pins = lambda tick: 0x0008 | (0x0080 if tick == 5 else 0)  # noqa: E731
        result = self.wait(WaitSrc.IN3, 1, 2, icr=icr(ibase=4), pins=pins)
        self.assertEqual((rise(result), result.outcome), (8, Finished(10)))
        self.assertEqual(result.starts, ((0, 0), (8, 1), (9, 2)))

    def test_a_pin_that_is_awaited_low(self):
        result = self.wait(WaitSrc.IN0, 0, pins=lambda tick: 1 if tick < 4 else 0)
        self.assertEqual(rise(result), 5)

    def test_a_condition_that_holds_at_once(self):
        result = self.wait(WaitSrc.IN0, 1, 3, pins=1)
        self.assertEqual(rise(result), 4)

    def test_a_condition_that_never_holds_leaves_the_task_unfinished(self):
        for src, pol in ((WaitSrc.IN0, 1), (WaitSrc.TRIG0, 1), (WaitSrc.EVT3, 1), (WaitSrc.PA00, 1)):
            with self.subTest(src=src):
                result = self.wait(src, pol, limit=30)
                self.assertEqual((result.outcome, rise(result), result.starts), (Unfinished(30), None, ((0, 0),)))

    def test_a_trigger_source(self):
        result = self.wait(WaitSrc.TRIG24, 1, triggers=lambda tick: (1 << 24) if tick >= 3 else 0)
        self.assertEqual(rise(result), 4)
        other = self.wait(WaitSrc.TRIG24, 1, triggers=(1 << 23) | (1 << 25), limit=20)
        self.assertEqual(other.outcome, Unfinished(20))

    def test_a_pad(self):
        result = self.wait(WaitSrc.PA35, 0, pads=lambda tick: (1 << 35) if tick < 7 else 0)
        self.assertEqual(rise(result), 8)

    def test_an_event(self):
        result = self.wait(WaitSrc.EVT5, 1, set_events={4: 1 << 5})
        self.assertEqual(rise(result), 5)
        result = self.wait(WaitSrc.EVT5, 0, entry=EntryState(events=0x0020), clear_events={2: 0x0020})
        self.assertEqual(rise(result), 3)

    def test_the_flags_of_the_fifos(self):
        both = dict(icr=icr(ififo=1), ocr=ocr(ofifo=1))  # 4 words each
        result = self.wait(WaitSrc.IEMPTY, 1, entry=EntryState(ififo=(9,)), ififo_take={6: 1}, **both)
        self.assertEqual(rise(result), 7)
        result = self.wait(WaitSrc.IFULL, 0, entry=EntryState(ififo=(1, 2, 3, 4)), ififo_take={3: 1}, **both)
        self.assertEqual(rise(result), 4)
        result = self.wait(WaitSrc.OEMPTY, 0, ofifo_put={2: (5,)}, **both)
        self.assertEqual(rise(result), 3)
        result = self.wait(WaitSrc.OFULL, 1, entry=EntryState(ofifo=(1, 2, 3)), ofifo_put={8: (4,)}, **both)
        self.assertEqual(rise(result), 9)

    def test_p7_the_ticks_of_a_wait(self):
        for cycles in (1, 2, 3):
            with self.subTest(cycles=cycles):
                result = self.wait(WaitSrc.IN0, 1, 3, pins=lambda tick: int(tick >= 5),
                                   params=Params(wait_cycles=cycles))
                # seen in tick 5; the end marker is a WAIT as well
                first = 5 + cycles + 3
                self.assertEqual((rise(result), result.outcome), (first, Finished(first + 1 + cycles)))


class JumpTest(unittest.TestCase):
    """JMP: "if Rm and Rn match Cond: PC = Tgt, delay Dly, else PC = PC + 1" (drivers/Include/ptm_ins.h:547-559)."""

    def skips(self, jump: isa.Jmp, **arguments) -> bool:
        """Run ``0: jump to 2; 1: CH0 high; 2: end marker`` and say whether the jump was taken."""
        result = run(words(jump, out(0), END), ccr=ccr(end0=2), **arguments)
        self.assertIn((levels(result), result.outcome), (([0, 0], Finished(2)), ([0, 1, 1], Finished(3))))
        return result.outcome == Finished(2)

    def test_a_relative_jump_counts_from_the_jump_itself(self):
        # docs/source/zh_CN/hal/ptm.md:197.  0: CH0 high; 1: to 1 + 2; 2: CH1 high; 3: CH2 high; 4: end marker
        forward = run(words(out(0), jmp(Rel(2)), out(1), out(2), END), ccr=ccr(end0=4))
        self.assertEqual((levels(forward), forward.outcome), ([1, 1, 5, 5], Finished(4)))
        # 0: to 3; 1: CH1 high; 2: end marker; 3: CH0 high; 4: to 4 - 3
        backward = run(words(jmp(Rel(3)), out(1), END, out(0), jmp(Rel(-3))), ccr=ccr(end0=2))
        self.assertEqual((levels(backward), backward.outcome), ([0, 1, 1, 3, 3], Finished(5)))
        self.assertEqual(backward.starts, ((0, 0), (1, 3), (2, 4), (3, 1), (4, 2)))

    @staticmethod
    def to_address_3(index: int):
        """``0: CH0 high; 1: to TCM index; 2: CH1 high; 3: CH2 high; 4: end marker``."""
        return words(out(0), jmp(Tcm(index)), out(1), out(2), END)

    def test_p5_a_tcm_index_that_counts_from_tcm_0(self):
        # core c holds TCM[16 c .. 16 c + 15]: its address 3 is TCM[16 c + 3]
        chip_wide = Params(tcm_index_global=True)
        for core in (0, 1, 3):
            with self.subTest(core=core):
                result = run(self.to_address_3(16 * core + 3), ccr=ccr(end0=4), core=core, params=chip_wide)
                self.assertEqual((levels(result), result.outcome), ([1, 1, 5, 5], Finished(4)))
        # TCM[3] belongs to core 0: for core 1 it is no address of the program
        result = run(self.to_address_3(3), ccr=ccr(end0=4), core=1, params=chip_wide)
        self.assertEqual((result.outcome.item, result.outcome.at), ("U6", 3 - 16))

    def test_a_tcm_index_counts_from_the_core(self):
        # "P5 JMP_TCM20 on core 2, ...": the index counts from address 0 of the core
        for core in (0, 1, 3):
            with self.subTest(core=core):
                result = run(self.to_address_3(3), ccr=ccr(end0=4), core=core)
                self.assertEqual((levels(result), result.outcome), ([1, 1, 5, 5], Finished(4)))
        result = run(self.to_address_3(19), ccr=ccr(end0=4), core=1)
        self.assertEqual((result.outcome.item, result.outcome.at), ("U6", 19))

    def test_the_delay_of_a_jump_that_is_taken(self):
        # 0: to 2 and hold 3 ticks; 1: CH1 high; 2: CH0 high; 3: end marker
        result = run(words(jmp(Rel(2), dly=3), out(1), out(0), END), ccr=ccr(end0=3))
        self.assertEqual((levels(result), result.outcome), ([0, 0, 0, 0, 1, 1], Finished(6)))

    #: 0: never taken, with a delay of 3; 1: CH1 high; 2: CH0 high; 3: end marker
    NOT_TAKEN = words(jmp(Rel(2), Reg.X, Cond.NEQ, Reg.X, dly=3), out(1), out(0), END)

    def test_a_jump_that_is_not_taken_does_not_wait(self):
        result = run(self.NOT_TAKEN, ccr=ccr(end0=3))
        self.assertEqual((levels(result), result.outcome), ([0, 2, 3, 3], Finished(4)))

    def test_p1_the_ticks_of_a_jump(self):
        taken = words(jmp(Rel(2), dly=3), out(1), out(0), END)
        for params, program, ticks in ((Params(jmp_taken_cycles=2), taken, 7),
                                       (Params(jmp_taken_cycles=2), self.NOT_TAKEN, 4),
                                       (Params(jmp_not_taken_cycles=2), taken, 6),
                                       (Params(jmp_not_taken_cycles=2), self.NOT_TAKEN, 5),
                                       (Params(jmp_dly_when_not_taken=True), taken, 6),
                                       (Params(jmp_dly_when_not_taken=True), self.NOT_TAKEN, 7),
                                       (Params(jmp_not_taken_cycles=3, jmp_dly_when_not_taken=True),
                                        self.NOT_TAKEN, 9)):
            with self.subTest(params=params, taken=program is taken):
                result = run(program, ccr=ccr(end0=3), params=params)
                self.assertEqual(result.outcome, Finished(ticks))
                # CH0 goes high in the last tick but one
                self.assertEqual(rise(result), ticks - 2)

    def test_the_register_conditions(self):
        entry = EntryState(x=5, y=5, a=6, b=0)
        for rn, cond, rm, taken in ((Reg.X, Cond.EQ, Reg.Y, True), (Reg.X, Cond.EQ, Reg.A, False),
                                    (Reg.X, Cond.NEQ, Reg.Y, False), (Reg.X, Cond.NEQ, Reg.A, True),
                                    (Reg.A, Cond.GT, Reg.X, True), (Reg.X, Cond.GT, Reg.A, False),
                                    (Reg.X, Cond.GT, Reg.Y, False), (Reg.X, Cond.LT, Reg.A, True),
                                    (Reg.A, Cond.LT, Reg.X, False), (Reg.X, Cond.LT, Reg.Y, False),
                                    (Reg.B, Cond.EQDEC, Reg.ZERO, True), (Reg.A, Cond.EQDEC, Reg.ZERO, False),
                                    (Reg.A, Cond.NEQDEC, Reg.ZERO, True), (Reg.B, Cond.NEQDEC, Reg.ZERO, False)):
            with self.subTest(rn=rn, cond=cond, rm=rm):
                self.assertIs(self.skips(jmp(Rel(2), rn, cond, rm), entry=entry), taken)

    def test_eqdec_and_neqdec_decrement_a_and_b(self):
        program = words(jmp(Rel(2), Reg.A, Cond.NEQDEC, Reg.ZERO), out(0), END)
        self.assertEqual(run(program, ccr=ccr(end0=2), entry=EntryState(a=6)).final.a, 5)
        # P29: X is compared and left as it is
        program = words(jmp(Rel(2), Reg.X, Cond.EQDEC, Reg.ZERO), out(0), END)
        result = run(program, ccr=ccr(end0=2), entry=EntryState(x=0))
        self.assertEqual((result.final.x, rise(result)), (0, None))
        wide = run(program, ccr=ccr(end0=2), entry=EntryState(x=0), params=Params(dec_wide_registers=True))
        self.assertEqual((wide.final.x, rise(wide)), (0xFFFFFFFF, None))

    def test_p3_a_number_with_its_top_bit_set(self):
        # 0: X = 0 + (-1); 1: to 3 if X > 0; 2: CH0 high; 3: end marker
        program = words(isa.Set(Reg.X, Reg.ZERO, Op.ADD, 0xFFFF), jmp(Rel(2), Reg.X, Cond.GT, Reg.ZERO), out(0), END)
        unsigned = run(program, ccr=ccr(end0=3))
        self.assertEqual((unsigned.final.x, unsigned.outcome, rise(unsigned)), (0xFFFFFFFF, Finished(3), None))
        signed = run(program, ccr=ccr(end0=3), params=Params(compare_signed=True))
        self.assertEqual((signed.outcome, rise(signed)), (Finished(4), 2))

    def test_p3_which_operand_is_on_the_left(self):
        entry = EntryState(a=6, b=5)
        self.assertIs(self.skips(jmp(Rel(2), Reg.A, Cond.GT, Reg.B), entry=entry), True)
        rm_first = Params(compare_rn_first=False)
        self.assertIs(self.skips(jmp(Rel(2), Reg.A, Cond.GT, Reg.B), entry=entry, params=rm_first), False)
        self.assertIs(self.skips(jmp(Rel(2), Reg.A, Cond.LT, Reg.B), entry=entry, params=rm_first), True)

    def test_eqch_tests_the_level_of_a_core_input(self):
        # drv_dcmi.c:98-99: the level is written PTM_ALL1 or PTM_ZERO.  IN3 is CH7 with IBASE = 4.
        base = dict(icr=icr(ibase=4))
        self.assertIs(self.skips(jmp(Rel(2), 3, Cond.EQCH, Reg.ALL1), pins=0x0080, **base), True)
        self.assertIs(self.skips(jmp(Rel(2), 3, Cond.EQCH, Reg.ALL1), pins=0xFF7F, **base), False)
        self.assertIs(self.skips(jmp(Rel(2), 3, Cond.EQCH, Reg.ZERO), pins=0xFF7F, **base), True)
        self.assertIs(self.skips(jmp(Rel(2), 3, Cond.EQCH, Reg.ZERO), pins=0x0080, **base), False)
        # the level is the one of the tick the JMP runs in
        self.assertIs(self.skips(jmp(Rel(2), 3, Cond.EQCH, Reg.ALL1), pins=[0x0000, 0x0080], **base), False)

    def test_eqevt_tests_an_event(self):
        self.assertIs(self.skips(jmp(Rel(2), 6, Cond.EQEVT, Reg.ALL1), entry=EntryState(events=0x0040)), True)
        self.assertIs(self.skips(jmp(Rel(2), 6, Cond.EQEVT, Reg.ALL1), entry=EntryState(events=0xFFBF)), False)
        self.assertIs(self.skips(jmp(Rel(2), 6, Cond.EQEVT, Reg.ZERO), entry=EntryState(events=0xFFBF)), True)
        self.assertIs(self.skips(jmp(Rel(2), 6, Cond.EQEVT, Reg.ZERO), set_events={0: 0x0040}), False)

    def test_p4_a_level_compared_with_a_register_is_not_modelled(self):
        for cond in (Cond.EQCH, Cond.EQEVT):
            for rm in (Reg.X, Reg.A, Reg.YH):
                with self.subTest(cond=cond, rm=rm):
                    result = run(words(out(0), jmp(Rel(2), 3, cond, rm), out(1), END), ccr=ccr(end0=3))
                    self.assertEqual((result.outcome.tick, result.outcome.at, result.outcome.item), (1, 1, "P4"))

    def test_a_jump_through_a_register_below_64_lands_in_the_tcm(self):
        # B5: JMP_X with X = 20 lands where JMP_TCM20 does
        for reg, entry in ((Reg.X, EntryState(x=2)), (Reg.Y, EntryState(y=2))):
            with self.subTest(reg=reg):
                result = run(words(jmp(Via(reg)), out(0), END), ccr=ccr(end0=2), entry=entry)
                self.assertEqual(result.starts, ((0, 0), (1, 2)))
                self.assertEqual(levels(result), [0, 0])

    def test_a_jump_out_of_the_program_is_no_fault(self):
        # docs/source/zh_CN/hal/ptm.md:228: a JMP to an address that does not exist raises no error;
        # what the core executes there is not in the program
        result = run(words(out(0), jmp(Rel(9))), ccr=ccr(end0=5))
        self.assertEqual(result.outcome, NotModelled(2, 10, "U6", "address 10 is outside the 2 words of the program"))
        self.assertEqual(levels(result), [1, 1])
        back = run(words(jmp(Rel(-1))), ccr=ccr(end0=5))
        self.assertEqual((back.outcome.item, back.outcome.at), ("U6", -1))


class EventTest(unittest.TestCase):
    """Event flags: set by a core, cleared by the CPU (docs/source/zh_CN/hal/ptm.md:122-123)."""

    #: example/hal/ptm/ptm_multi/src/main.c:50-55 and :60-65
    MASTER = ptmc_programs.words(ptmc_programs.PTM_MULTI_C, "program_master")
    HELPER = ptmc_programs.words(ptmc_programs.PTM_MULTI_C, "program_helper")

    def test_the_helper_sets_its_event_in_every_pass(self):
        # 0: set EVT1; 1: X = 1; 2: Y++, END0 = 2 and REP = 255 (main.c:158-160).  The CPU clears EVT1 in tick 1.
        result = run(self.HELPER, ccr=ccr(rep=255, end0=2), core=1, limit=7, clear_events={1: 0x0002})
        self.assertEqual([obs.events_set for obs in result.trace], [2, 0, 0, 2, 0, 0, 2])
        self.assertEqual([obs.events for obs in result.trace], [2, 0, 0, 2, 2, 2, 2])
        self.assertEqual(result.trace[1].inputs.clear_events, 0x0002)

    def test_the_master_waits_for_the_helper(self):
        # 0: X = 0x22; 1: WAIT EVT1 == 1; 2: end marker, END0 = 2 and REP = 0 (main.c:152-156).  The helper
        # is another core: it is the environment here, and sets EVT1 in tick 5.  The HAL starts the master
        # with its automatic event enabled.
        result = run(self.MASTER, ccr=ccr(rep=0, end0=2), core=0, evtauto=True, set_events={5: 0x0002})
        self.assertEqual(result.outcome, Finished(7))
        self.assertEqual([obs.events for obs in result.trace], [0, 0, 0, 0, 0, 2, 3])
        self.assertEqual([obs.events_set for obs in result.trace], [0, 0, 0, 0, 0, 0, 1])
        self.assertEqual(result.final.x, 0x22)

    def test_without_the_helper_the_master_does_not_end(self):
        result = run(self.MASTER, ccr=ccr(rep=0, end0=2), core=0, evtauto=True, limit=50)
        self.assertEqual((result.outcome, result.final.events), (Unfinished(50), 0))

    def test_an_event_set_and_cleared_in_one_tick_is_not_modelled(self):
        # P17: the core sets EVT1 in the tick the CPU clears it; the model has the environment first
        result = run(self.HELPER, ccr=ccr(rep=255, end0=2), core=1, limit=4, clear_events={0: 0x0002, 3: 0x0002})
        self.assertEqual([obs.events for obs in result.trace], [2, 2, 2, 2])
        # the environment itself setting and clearing one event has no order at all
        result = run(self.MASTER, ccr=ccr(end0=2), limit=9, set_events={3: 0x0006}, clear_events={3: 0x0004})
        self.assertEqual((result.outcome.tick, result.outcome.item, len(result.trace)), (3, "P17", 3))


class ChannelBaseTest(unittest.TestCase):
    """``IBASE`` / ``OBASE``: core input or output n is ``CH[(n + base) % 16]`` (SVD ``ICRx.IBASE``, ``OCRx.OBASE``)."""

    def test_the_inputs_of_a_shift_wrap_around(self):
        # IBASE = 12: IN0..IN3 are CH12..CH15 and IN4..IN7 are CH0..CH3.  Left shift: IN[k] to Y[k].
        result = run(words(PULL8, END), ccr=ccr(end0=1), icr=icr(ibase=12), pins=(1 << 12) | (1 << 1) | (1 << 4))
        self.assertEqual(result.final.y, 0b00100001)

    def test_the_outputs_of_a_shift_and_of_a_single_action_wrap_around(self):
        # OBASE = 14, right shift: X[k] to OUT[k], which are CH14, CH15, CH0, CH1; OUT5 is CH3
        program = words(isa.Io(Shift(ShiftDir.PUSH, 4), om=Out(5, OutAct.H)), END)
        result = run(program, ccr=ccr(end0=1), ocr=ocr(orsh=1, obase=14), entry=EntryState(x=0b1011))
        self.assertEqual(levels(result), [0xC00A, 0xC00A])

    def test_the_two_bases_are_independent(self):
        program = words(isa.Io(Shift(ShiftDir.PULL, 2), om=Out(0, OutAct.H)), END)
        result = run(program, ccr=ccr(end0=1), icr=icr(ibase=3), ocr=ocr(obase=9), pins=1 << 4)
        self.assertEqual((result.final.y, result.final.do), (0b10, 1 << 9))

    def test_p9_the_r_action_on_a_channel_of_the_core(self):
        program = words(out(2, OutAct.R), out(2, OutAct.R), END)
        toggles = run(program, ccr=ccr(end0=2), ocr=ocr(obase=1), entry=EntryState(doe=0xFFFF))
        self.assertEqual([(obs.do, obs.doe) for obs in toggles.trace], [(8, 0xFFFF), (0, 0xFFFF), (0, 0xFFFF)])
        releases = run(program, ccr=ccr(end0=2), ocr=ocr(obase=1), entry=EntryState(do=8, doe=0xFFFF),
                       params=Params(out_r=OutR.RELEASE))
        self.assertEqual([(obs.do, obs.doe) for obs in releases.trace], [(8, 0xFFF7)] * 3)


class OperandNumberTest(unittest.TestCase):
    """Every number an operand can take reaches its own signal, channel or address, and no other."""

    def passes(self, src: WaitSrc, **arguments) -> bool:
        """Run ``0: WAIT src == 1; 1: end marker`` for 4 ticks and say whether the WAIT let the core go on."""
        result = run(words(isa.Wait(src, 1), END), ccr=ccr(end0=1), limit=4, **arguments)
        self.assertIn(result.outcome, (Finished(2), Unfinished(4)))
        return result.outcome == Finished(2)

    def jumps(self, number: int, cond: Cond, **arguments) -> bool:
        """Run ``0: to 2 if number is high; 1: CH0 high; 2: end marker`` and say whether the jump was taken."""
        result = run(words(jmp(Rel(2), number, cond, Reg.ALL1), out(0), END), ccr=ccr(end0=2), **arguments)
        self.assertIn((result.final.do, result.outcome), ((0, Finished(2)), (1, Finished(3))))
        return result.outcome == Finished(2)

    def test_wait_on_every_trigger_source(self):
        others = (1 << 128) - 2  # source 0 is no input
        for n in range(1, 128):
            with self.subTest(source=n):
                src = WaitSrc[f"TRIG{n}"]
                self.assertTrue(self.passes(src, triggers=1 << n))
                self.assertFalse(self.passes(src, triggers=others ^ (1 << n)))

    def test_wait_on_every_pad(self):
        others = (1 << 80) - 1
        for n in range(80):
            with self.subTest(pad=n):
                src = WaitSrc[f"PA{n:02d}"]
                self.assertTrue(self.passes(src, pads=1 << n))
                self.assertFalse(self.passes(src, pads=others ^ (1 << n)))

    def test_wait_and_jmp_on_every_core_input(self):
        # IN[n] is CH[(n + IBASE) % 16]
        for base in (0, 5):
            for n in range(16):
                with self.subTest(ibase=base, input=n):
                    only = 1 << ((n + base) % 16)
                    self.assertTrue(self.passes(WaitSrc[f"IN{n}"], icr=icr(ibase=base), pins=only))
                    self.assertFalse(self.passes(WaitSrc[f"IN{n}"], icr=icr(ibase=base), pins=0xFFFF ^ only))
                    self.assertTrue(self.jumps(n, Cond.EQCH, icr=icr(ibase=base), pins=only))
                    self.assertFalse(self.jumps(n, Cond.EQCH, icr=icr(ibase=base), pins=0xFFFF ^ only))

    def test_wait_and_jmp_on_every_event(self):
        for n in range(16):
            with self.subTest(event=n):
                only, others = EntryState(events=1 << n), EntryState(events=0xFFFF ^ (1 << n))
                self.assertTrue(self.passes(WaitSrc[f"EVT{n}"], entry=only))
                self.assertFalse(self.passes(WaitSrc[f"EVT{n}"], entry=others))
                self.assertTrue(self.jumps(n, Cond.EQEVT, entry=only))
                self.assertFalse(self.jumps(n, Cond.EQEVT, entry=others))

    def test_a_single_output_on_every_core_output(self):
        # OUT[n] is CH[(n + OBASE) % 16]; both single output fields of an IO
        for base in (0, 5):
            for n in range(16):
                with self.subTest(obase=base, output=n):
                    only = 1 << ((n + base) % 16)
                    for single in (dict(om=Out(n, OutAct.H)), dict(on=Out(n, OutAct.H))):
                        result = run(words(isa.Io(**single), END), ccr=ccr(end0=1), ocr=ocr(obase=base))
                        self.assertEqual(result.final.do, only)
                    result = run(words(out(n, OutAct.L), END), ccr=ccr(end0=1), ocr=ocr(obase=base),
                                 entry=EntryState(do=0xFFFF))
                    self.assertEqual(result.final.do, 0xFFFF ^ only)
                    result = run(words(out(n, OutAct.R), END), ccr=ccr(end0=1), ocr=ocr(obase=base))
                    self.assertEqual(result.final.do, only)

    def test_every_address_of_the_window_can_be_the_end(self):
        program = [0x4C000000] * chip.TCM_WORDS_PER_CORE
        for address in range(1, chip.TCM_WORDS_PER_CORE):
            for field in ("end0", "end1"):
                with self.subTest(**{field: address}):
                    # the instructions at 0 .. address run, one tick each
                    result = run(program, ccr=ccr(**{field: address}))
                    self.assertEqual(result.outcome, Finished(address + 1))
                    self.assertEqual([at for _tick, at in result.starts], list(range(address + 1)))

    def test_a_shift_of_every_width_moves_and_counts_that_many_bits(self):
        for bits in range(1, 17):
            with self.subTest(bits=bits):
                moved = (1 << bits) - 1
                # in, left shift: IN[k] to Y[k], all channels high
                result = run(words(isa.Io(Shift(ShiftDir.PULL, bits)), END), ccr=ccr(end0=1),
                             icr=icr(ififo=1, iauto=1), pins=0xFFFF)
                self.assertEqual((result.final.y, result.final.y_cnt), (moved, bits))
                # out, right shift: X[k] to OUT[k], the count runs down from OLIMIT = 16
                result = run(words(isa.Io(Shift(ShiftDir.PUSH, bits)), END), ccr=ccr(end0=1),
                             ocr=ocr(ofifo=1, oauto=1, orsh=1, olimit=16), entry=EntryState(ofifo=(0xFFFFFFFF,)))
                self.assertEqual((result.final.do, result.final.x, result.final.x_cnt),
                                 (moved, 0xFFFFFFFF >> bits, 16 - bits))

    def test_every_channel_of_a_16_bit_shift(self):
        for base in (0, 5):
            for k in range(16):
                with self.subTest(base=base, bit=k):
                    only = 1 << ((k + base) % 16)
                    result = run(words(PULL16, END), ccr=ccr(end0=1), icr=icr(ibase=base), pins=only)
                    self.assertEqual(result.final.y, 1 << k)
                    result = run(words(PUSH16, END), ccr=ccr(end0=1), ocr=ocr(orsh=1, obase=base),
                                 entry=EntryState(x=1 << k))
                    self.assertEqual(result.final.do, only)


BUS = chip.HPSYS_RAM0_BASE + 0x100


def entry_to(reg: Reg, address: int) -> List[isa.Instruction]:
    """The entry of a program in memory: the two halves of ``reg`` and the jump through it."""
    low, high = (Reg.XL, Reg.XH) if reg is Reg.X else (Reg.YL, Reg.YH)
    return [isa.Set(low, Reg.ZERO, Op.ADD, address & 0xFFFF), isa.Set(high, Reg.ZERO, Op.ADD, address >> 16),
            jmp(Via(reg))]


class BusFetchTest(unittest.TestCase):
    """Instructions fetched over the memory bus."""

    def test_a_word_in_memory_takes_its_fetch_time(self):
        # B1: a round of SET; JMP_X from RAM0 takes 16, 8, 4 ticks at PSC 0, 1, 3; B9: 12 from RAM1 and RAM2
        loop = words(isa.Set(Reg.Y, Reg.Y, Op.ADD, 1), jmp(Via(Reg.X)))
        tcm = words(*entry_to(Reg.X, BUS), END)
        for fetch, psc, period in ((8, 0, 16), (8, 1, 8), (8, 3, 4), (6, 0, 12)):
            with self.subTest(fetch=fetch, psc=psc):
                result = run(tcm, ccr=ccr(psc=psc), ram=loop, ram_base=BUS, limit=200, params=Params(fetch_hclk=fetch))
                ticks = starts_of(result, BUS)
                self.assertEqual({b - a for a, b in zip(ticks, ticks[1:])}, {period})
                self.assertEqual(starts_of(result, BUS + 4)[0] - ticks[0], period // 2)

    def test_a_delay_overlaps_the_fetch(self):
        # B2: SET; WAIT dly 20; JMP_X in RAM0 is 37 ticks a round
        loop = words(isa.Set(Reg.Y, Reg.Y, Op.ADD, 1), isa.Wait(WaitSrc.TRIG0, 0, 20), jmp(Via(Reg.X)))
        result = run(words(*entry_to(Reg.X, BUS), END), ram=loop, ram_base=BUS, limit=200,
                     params=Params(fetch_hclk=8))
        ticks = starts_of(result, BUS)
        self.assertEqual({b - a for a, b in zip(ticks, ticks[1:])}, {37})

    def test_a_switch_between_the_tcm_and_memory_costs_nothing_more(self):
        # B3: SET and JMP_X in the TCM, JMP_TCM2 in RAM0, 10 ticks a round
        tcm = words(isa.Set(Reg.XL, Reg.ZERO, Op.ADD, BUS & 0xFFFF), isa.Set(Reg.XH, Reg.ZERO, Op.ADD, BUS >> 16),
                    isa.Set(Reg.Y, Reg.Y, Op.ADD, 1), jmp(Via(Reg.X)))
        result = run(tcm, ram=words(jmp(Tcm(2))), ram_base=BUS, limit=100, params=Params(fetch_hclk=8))
        ticks = starts_of(result, 2)
        self.assertEqual({b - a for a, b in zip(ticks, ticks[1:])}, {10})

    def test_the_end_is_only_an_address_of_the_tcm(self):
        # B6: a program in memory ends by a jump back to END0; REP repeats the entry
        ram = words(isa.Set(Reg.B, Reg.B, Op.ADD, 1), jmp(Tcm(3)))
        result = run(words(*entry_to(Reg.X, BUS), END), ccr=ccr(rep=2, end0=3), ram=ram, ram_base=BUS, limit=200)
        self.assertIsInstance(result.outcome, Finished)
        self.assertEqual(result.final.b, 3)
        # END0 = 4 is not compared with the address of word 1 of the buffer, whose bits 9..2 are 4
        base = chip.HPSYS_RAM0_BASE + 0xC
        ram = words(isa.Set(Reg.A, Reg.ZERO, Op.ADD, 1), isa.Set(Reg.A, Reg.ZERO, Op.ADD, 2), jmp(Rel(0)))
        result = run(words(*entry_to(Reg.X, base), END), ccr=ccr(end0=4), ram=ram, ram_base=base, limit=100)
        self.assertIsInstance(result.outcome, Unfinished)
        self.assertEqual(result.final.a, 2)

    def test_a_relative_jump_counts_words_and_the_low_bits_are_ignored(self):
        # B1: JMP -1 in memory; B7: JMP_X to the address of word 0 + 2
        ram = words(isa.Set(Reg.A, Reg.ZERO, Op.ADD, 0x5A), jmp(Rel(2)), out(0), jmp(Tcm(3)))
        result = run(words(*entry_to(Reg.X, BUS + 2), END), ccr=ccr(end0=3), ram=ram, ram_base=BUS, limit=100)
        self.assertIsInstance(result.outcome, Finished)
        self.assertEqual([at for _, at in result.starts], [0, 1, 2, BUS, BUS + 4, BUS + 12, 3])
        self.assertEqual((result.final.a, result.final.do), (0x5A, 0))

    def test_an_address_outside_the_buffer_is_not_modelled(self):
        result = run(words(*entry_to(Reg.Y, BUS + 8), END), ccr=ccr(end0=3), ram=words(END, END), ram_base=BUS)
        self.assertEqual((result.outcome.item, result.outcome.at), ("U6", BUS + 8))
        result = run(words(*entry_to(Reg.Y, BUS), END), ccr=ccr(end0=3), ram=words(jmp(Rel(-1))), ram_base=BUS)
        self.assertEqual((result.outcome.item, result.outcome.at), ("U6", BUS - 4))

    def test_a_stall_in_memory_holds_the_core(self):
        # B8: SET A = FIFO in memory waits for a word of the OFIFO
        ram = words(isa.Set(Reg.A, Reg.FIFO, Op.ADD, 0), jmp(Tcm(3)))
        result = run(words(*entry_to(Reg.X, BUS), END), ccr=ccr(end0=3), ocr=ocr(ofifo=1, oblock=1), ram=ram,
                     ram_base=BUS, limit=100, ofifo_put={30: (0x1234,)})
        self.assertIsInstance(result.outcome, Finished)
        self.assertEqual(result.final.a, 0x1234)
        self.assertGreater(starts_of(result, BUS + 4)[0], 30)


class ConfigTest(unittest.TestCase):
    def test_the_fields_of_the_three_registers(self):
        config = interp.decode_config(ccr(psc=3, rep=7, end0=9, end1=12),
                                      icr(ififo=1, irsh=1, ibase=5, ishift=24, ilimit=8),
                                      ocr(oauto=1, oblock=1, obase=11, oshift=3, olimit=16))
        self.assertEqual((config.rep, config.end0, config.end1, config.ibase, config.obase), (7, 9, 12, 5, 11))
        inp, outp = config.io.inp, config.io.out
        self.assertEqual((inp.fifo, inp.auto, inp.right, inp.block, inp.threshold, inp.extra_shift),
                         (True, False, True, False, 8, 24))
        self.assertEqual((outp.fifo, outp.auto, outp.right, outp.block, outp.threshold, outp.extra_shift),
                         (False, True, False, True, 16, 3))

    def test_a_limit_of_0_is_32(self):
        # SVD ICRx.ILIMIT / OCRx.OLIMIT
        config = interp.decode_config(0, 0, 0)
        self.assertEqual((config.io.inp.threshold, config.io.out.threshold), (32, 32))
        config = interp.decode_config(0, icr(ilimit=31), ocr(olimit=1))
        self.assertEqual((config.io.inp.threshold, config.io.out.threshold), (31, 1))

    def test_the_extra_shift_of_icr_reaches_the_pushed_word(self):
        program = words(PULL8, END)
        result = run(program, ccr=ccr(end0=1), icr=icr(ififo=1, iauto=1, irsh=1, ilimit=8, ishift=24),
                     pins=d7_on_ch0(0xA5))
        self.assertEqual(pushes(result), [(0, 0x000000A5)])
        result = run(program, ccr=ccr(end0=1), icr=icr(ififo=1, iauto=1, irsh=0, ilimit=8, ishift=24), pins=0xA5)
        self.assertEqual(pushes(result), [(0, 0xA5000000)])

    def test_the_prescaler_does_not_show_in_ticks(self):
        blink = [0x4C000000, 0x48000000]
        self.assertEqual(run(blink, ccr=ccr(psc=0, rep=3, end0=1)), run(blink, ccr=ccr(psc=200, rep=3, end0=1)))

    def test_status_and_reserved_bits_are_refused(self):
        for name, value in (("icr", icr(iof=1)), ("icr", icr(iempty=1)), ("icr", icr(ifull=1)),
                            ("ocr", ocr(ouf=1)), ("ocr", ocr(oempty=1)), ("ocr", ocr(ofull=1)),
                            ("icr", 1 << 4), ("ocr", 1 << 4), ("ccr", 1 << 32), ("ccr", -1)):
            with self.subTest(register=name, value=value), self.assertRaises(ValueError):
                run([0x4C000000], **{name: value})

    def test_the_program_fits_one_tcm_window(self):
        for count in (0, 17):
            with self.subTest(count=count), self.assertRaises(ValueError):
                run([0x4C000000] * count)
        self.assertEqual(run([0x4C000000] * 16, ccr=ccr(end0=15)).outcome, Finished(16))
        for core in (-1, 4, True):
            with self.subTest(core=core), self.assertRaises(ValueError):
                run([0x4C000000], core=core)


class RegisterValueTest(unittest.TestCase):
    """The register values the tests of this file are run with (``ptmc_programs.ccr`` / ``icr`` / ``ocr``)."""

    def test_the_values_of_the_dvp_driver(self):
        # drv_dcmi.c:109-116: END0 = 9 in bits 23..16 and REP = 255 in bits 15..8; IRSH, IAUTO and IFIFO are
        # bits 2, 1 and 0
        self.assertEqual(ccr(rep=255, end0=9), 0x0009FF00)
        self.assertEqual(icr(ififo=1, iauto=1, irsh=1), 0x00000007)

    def test_the_other_fields(self):
        self.assertEqual(ccr(psc=0x12, end1=0x34), 0x34000012)
        self.assertEqual(icr(iblock=1, ibase=0xA, ishift=0x15, ilimit=0x1F), 0x1F150A08)
        self.assertEqual(ocr(ofifo=1, oauto=1, orsh=1, oblock=1, obase=0xA, oshift=0x15, olimit=0x1F), 0x1F150A0F)

    def test_a_value_that_does_not_fit_its_field_is_refused(self):
        for make in (lambda: ccr(end0=256), lambda: icr(ilimit=32), lambda: ocr(obase=16), lambda: icr(ififo=2),
                     lambda: ccr(rep=-1)):
            with self.assertRaises(ValueError):
                make()


class NotModelledTest(unittest.TestCase):
    """A run that reaches what the model does not define stops and names the point."""

    def stops(self, program: Sequence[int], item: str, tick: int, at: int, **arguments) -> RunResult:
        result = run(program, **arguments)
        self.assertIsInstance(result.outcome, NotModelled)
        self.assertEqual((result.outcome.item, result.outcome.tick, result.outcome.at), (item, tick, at))
        # the tick it stopped in is not published
        self.assertEqual(len(result.trace), tick)
        return result

    def test_p10_accum_into_a_register_without_a_value(self):
        for rd in (Reg.FIFO, Reg.EVTS):
            with self.subTest(rd=rd):
                result = self.stops(words(out(0), isa.Set(rd, Reg.Y, Op.ACCUM, 0), END), "P10", 1, 1,
                                    ccr=ccr(end0=2), entry=EntryState(y=4), icr=icr(ififo=1))
                self.assertEqual(levels(result), [1])

    def test_p10_operands_of_set(self):
        for reg in (Reg.OS, Reg.OC, Reg.OEREV, Reg.IN):
            with self.subTest(reg=reg):
                self.stops(words(isa.Set(reg, Reg.ZERO, Op.ADD, 1)), "P10", 0, 0)
                self.stops(words(isa.Set(Reg.X, reg, Op.ADD, 1)), "P10", 0, 0)

    def test_p16_one_io_that_writes_a_channel_twice(self):
        twice = isa.Io(om=Out(3, OutAct.H), on=Out(3, OutAct.L))
        self.stops(words(out(0), twice), "P16", 1, 1)
        in_group = isa.Io(Shift(ShiftDir.PUSH, 4), om=Out(2, OutAct.H))
        self.stops(words(in_group), "P16", 0, 0)
        # OBASE moves the group and the single output together
        self.stops(words(in_group), "P16", 0, 0, ocr=ocr(obase=7))

    def test_operands_no_source_describes(self):
        self.stops(words(isa.Set(Reg.EVTC, Reg.ZERO, Op.OR, 1)), "U1", 0, 0)
        self.stops(words(jmp(Rel(1), Reg.X, Cond.EQ, Reg.ALL1)), "U1", 0, 0)
        self.stops(words(isa.Ldr(Reg.XL, Reg.X, 0)), "U1", 0, 0)
        self.stops(words(isa.Set(Reg.X, Reg.X, Op.LSL, 40)), "U2", 0, 0)

    def test_p8_an_access_to_the_ptm_itself(self):
        # drivers/hal/bf0_hal_lcdc_aux.c:233 loads the PC of core 0, PTM_LDM(PTM_X, &hwp_ptm1->PC0):
        # 0x500a1000 + 0x30 + 0x1c.  The environment is not asked, whatever it holds there.
        result = self.stops(words(out(0), isa.Ldm(Reg.X, 0x500A104C), END), "P8", 1, 1, ccr=ccr(end0=2),
                            entry=EntryState(x=3), memory={0x500A104C: 9})
        self.assertEqual((result.final.x, [obs.bus for obs in result.trace]), (3, [None]))
        # Y of core 0, and word 0 of the TCM through a base register
        self.stops(words(isa.Stm(Reg.Y, 0x500A1040)), "P8", 0, 0)
        self.stops(words(isa.Str(Reg.X, Reg.Y, 0x200)), "P8", 0, 0, entry=EntryState(y=0x500A1000))
        self.stops(words(isa.Ldr(Reg.X, Reg.Y, -4)), "P8", 0, 0, entry=EntryState(y=0x500A2000))

    def test_u7_a_based_access_that_is_not_word_aligned(self):
        result = self.stops(words(out(0), isa.Ldr(Reg.X, Reg.Y, 2), END), "U7", 1, 1,
                            entry=EntryState(x=3, y=0x20000000))
        self.assertEqual((result.final.x, [obs.bus for obs in result.trace]), (3, [None]))
        self.stops(words(isa.Str(Reg.X, Reg.Y, -1)), "U7", 0, 0, entry=EntryState(y=0x20000000))

    def test_p3_a_signed_gt_or_lt_of_two_widths(self):
        signed = Params(compare_signed=True)
        for cond in (Cond.GT, Cond.LT):
            with self.subTest(cond=cond):
                self.stops(words(out(0), jmp(Rel(1), Reg.A, cond, Reg.X)), "P3", 1, 1, params=signed)
                self.assertEqual(run(words(jmp(Rel(1), Reg.A, cond, Reg.X), END), ccr=ccr(end0=1)).outcome,
                                 Finished(2))

    def test_a_fifo_that_is_not_enabled(self):
        self.stops(words(isa.Wait(WaitSrc.IEMPTY, 1)), "U3", 0, 0)
        self.stops(words(PUSH8), "U3", 0, 0, ocr=ocr(oauto=1, olimit=8))
        self.stops(words(out(0), out(1)), "U3", 1, 1, ififo_take={1: 1})
        self.stops(words(out(0), out(1)), "U3", 1, 1, ofifo_put={1: (1,)})

    def test_a_word_written_to_the_full_ofifo(self):
        # docs/source/zh_CN/hal/ptm.md:213: the result of writing a full FIFO is not defined
        program = words(isa.Wait(WaitSrc.TRIG0, 0, 9), END)
        self.stops(program, "U4", 4, 0, ccr=ccr(end0=1), ocr=ocr(ofifo=1),
                   entry=EntryState(ofifo=(1, 2, 3, 4, 5, 6, 7)), ofifo_put={2: (8,), 4: (9,)})

    def test_running_past_the_last_word(self):
        self.stops(words(out(0), out(1)), "U6", 2, 2)

    def test_a_word_that_is_no_instruction(self):
        # WAIT with source 208, which ptm_ins.h does not define
        self.stops(words(out(0)) + [0x00D00000], "U6", 1, 1)


if __name__ == "__main__":
    unittest.main()
