#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Atomic machine steps on resolved operands and a timeline of physical channel levels."""

from __future__ import annotations

import os
import sys
import unittest
from typing import List
from typing import Tuple

HERE = os.path.dirname(os.path.realpath(__file__))
ROOT = os.path.realpath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "tools"))
sys.path.insert(0, HERE)

from ptmc_programs import d7_on_ch0  # noqa: E402

from ptmc.machine import step  # noqa: E402
from ptmc.machine.env import Inputs  # noqa: E402
from ptmc.machine.env import ScriptedEnv  # noqa: E402
from ptmc.machine.env import Timeline  # noqa: E402
from ptmc.machine.env import Unfinished  # noqa: E402
from ptmc.machine.isa import Cond  # noqa: E402
from ptmc.machine.isa import Op  # noqa: E402
from ptmc.machine.isa import OutAct  # noqa: E402
from ptmc.machine.isa import Reg  # noqa: E402
from ptmc.machine.params import OutR  # noqa: E402
from ptmc.machine.params import Params  # noqa: E402
from ptmc.machine.params import StallEffects  # noqa: E402
from ptmc.machine.params import Unmodelled  # noqa: E402
from ptmc.machine.state import EntryState  # noqa: E402
from ptmc.machine.state import IoConfig  # noqa: E402
from ptmc.machine.state import ShiftChannel  # noqa: E402
from ptmc.machine.step import Progress  # noqa: E402

MASK32 = 0xFFFFFFFF

#: Channels of an 8 bit group that starts at CH0: ``IN[k]`` / ``OUT[k]`` is ``CH[k]``.
CH0_7 = tuple(range(8))


def open_timeline(entry: EntryState = EntryState(), inp: ShiftChannel = ShiftChannel(),
                  out: ShiftChannel = ShiftChannel(), params: Params = Params(), limit: int = 64,
                  **script) -> Timeline:
    """A timeline with tick 0 open; ``script`` goes to :class:`ScriptedEnv`."""
    tl = Timeline(entry, IoConfig(inp, out), ScriptedEnv(**script), limit, params)
    tl.advance()
    return tl


def trace(tl: Timeline):
    """The ticks of a timeline, the open one included."""
    tl.close()
    return tl.result(Unfinished(0)).trace


class StepCase(unittest.TestCase):
    def run_step(self, tl: Timeline, todo: step.Step) -> int:
        """Apply one step, tick after tick while it waits, then open the next tick.

        Returns the number of ticks the step waited.
        """
        waited = 0
        while True:
            progress = step.apply(tl, todo, resumed=waited > 0)
            if progress is not Progress.STALLED:
                break
            tl.advance()
            waited += 1
        self.assertIs(progress, Progress.DONE)
        tl.advance()
        return waited

    def assert_unmodelled(self, item: str, tl: Timeline, todo: step.Step) -> None:
        with self.assertRaises(Unmodelled) as raised:
            step.apply(tl, todo)
        self.assertEqual(raised.exception.item, item, raised.exception)

    def sample_bytes(self, tl: Timeline, count: int) -> None:
        for _ in range(count):
            self.run_step(tl, step.IoStep(step.ShiftIn(CH0_7)))


def pushed(tl: Timeline) -> List[int]:
    return [obs.ififo_pushed for obs in trace(tl) if obs.ififo_pushed is not None]


#: The input path of the DVP driver: IFIFO on, automatic push, right shift, threshold 32
#: (rtos/rtthread/bsp/sifli/drivers/drv_dcmi.c:112-116, ILIMIT left 0).
DVP_PATH = ShiftChannel(fifo=True, auto=True, right=True)


def byte_pins(*data: int) -> List[int]:
    return [d7_on_ch0(byte) for byte in data]


class ShiftInTest(StepCase):
    def test_a_right_shift_puts_in0_at_bit_31(self):
        # SVD ICRx.IRSH = 1: "Y will be right shifted by 8, and CORE_IN[0]->Y[31] ... CORE_IN[7]->Y[24]"
        tl = open_timeline(EntryState(y=0x0000FF00), inp=ShiftChannel(right=True), pins=[0b00000101])
        self.run_step(tl, step.IoStep(step.ShiftIn(CH0_7)))
        # 0x0000FF00 >> 8 = 0x000000FF; IN0 = 1 -> bit 31, IN2 = 1 -> bit 29
        self.assertEqual(tl.core.y, 0xA00000FF)

    def test_a_left_shift_puts_in0_at_bit_0(self):
        # SVD ICRx.IRSH = 0: "Y will be left shifted by 8, and CORE_IN[0]->Y[0] ... CORE_IN[7]->Y[7]"
        tl = open_timeline(EntryState(y=0x00FF0000), inp=ShiftChannel(right=False), pins=[0b00000101])
        self.run_step(tl, step.IoStep(step.ShiftIn(CH0_7)))
        self.assertEqual(tl.core.y, 0xFF000005)

    def test_the_channels_of_a_shift_are_the_core_inputs_in_order(self):
        # IN[k] is channels[k]: CH5 high is IN0, CH12 high is IN7
        channels = tuple(range(5, 13))
        tl = open_timeline(inp=ShiftChannel(right=True), pins=[(1 << 5) | (1 << 12)])
        self.run_step(tl, step.IoStep(step.ShiftIn(channels)))
        self.assertEqual(tl.core.y, 0x81000000)

    def test_four_bytes_fill_a_word_with_the_first_byte_lowest(self):
        # each sample moves Y right by 8 and enters at bits 31..24; after four the first is at 7..0
        tl = open_timeline(inp=DVP_PATH, pins=byte_pins(0x11, 0x22, 0x33, 0xA1))
        self.sample_bytes(tl, 4)
        self.assertEqual([(obs.tick, obs.ififo_pushed) for obs in trace(tl) if obs.ififo_pushed is not None],
                         [(3, 0xA1332211)])
        self.assertEqual(tl.core.y_cnt, 0)

    def test_the_bits_counted_at_entry_decide_when_the_first_word_is_pushed(self):
        # threshold 32: 0 + 8 bits do not reach it, 24 + 8 do
        fresh = open_timeline(EntryState(y=0x00AABBCC, y_cnt=0), inp=DVP_PATH, pins=byte_pins(0xB1))
        self.sample_bytes(fresh, 1)
        self.assertEqual(fresh.core.y_cnt, 8)
        self.assertEqual(pushed(fresh), [])
        partial = open_timeline(EntryState(y=0x00AABBCC, y_cnt=24), inp=DVP_PATH, pins=byte_pins(0xB1))
        self.sample_bytes(partial, 1)
        # only the top byte is the sample of this run, the rest is the entry value moved right by 8
        self.assertEqual(pushed(partial), [0xB100AABB])
        self.assertEqual(partial.core.y_cnt, 0)

    def test_a_count_that_exceeds_the_threshold_pushes_and_is_cleared(self):
        # SVD ICRx.ILIMIT: "reaches or exceeds input threshold ... counter is cleared to 0"
        path = ShiftChannel(fifo=True, auto=True, right=True, threshold=12)
        tl = open_timeline(EntryState(y_cnt=8), inp=path, pins=byte_pins(0xFF))
        self.sample_bytes(tl, 1)
        self.assertEqual(pushed(tl), [0xFF000000])
        self.assertEqual(tl.core.y_cnt, 0)

    def test_without_automatic_push_nothing_is_queued(self):
        tl = open_timeline(EntryState(y_cnt=32), inp=ShiftChannel(fifo=True, auto=False, right=True),
                           pins=byte_pins(1, 2, 3, 4, 5))
        self.sample_bytes(tl, 5)
        self.assertEqual(pushed(tl), [])
        self.assertEqual(tl.core.y, 0x05040302)
        # the count is that of the automatic push: it stays what it was
        self.assertEqual(tl.core.y_cnt, 32)

    def test_p12_without_the_reset_clearing_y_does_not_start_a_new_window(self):
        # 11 22 33, clear, A1: the count is 24 at the clear and the next byte reaches 32
        clear = step.RegUpdate(Reg.Y, Reg.ZERO, Op.ADD, 0)
        tl = open_timeline(inp=DVP_PATH, params=Params(set_resets_bit_count=False),
                           pins=byte_pins(0x11, 0x22, 0x33, 0, 0xA1))
        self.sample_bytes(tl, 3)
        self.run_step(tl, clear)
        self.sample_bytes(tl, 1)
        self.assertEqual(pushed(tl), [0xA1000000])

    def test_clearing_y_on_a_window_boundary_keeps_both_windows_complete(self):
        clear = step.RegUpdate(Reg.Y, Reg.ZERO, Op.ADD, 0)
        tl = open_timeline(inp=DVP_PATH, pins=byte_pins(0x11, 0x22, 0x33, 0x44, 0, 0xA1, 0xA2, 0xA3, 0xA4))
        self.sample_bytes(tl, 4)
        self.run_step(tl, clear)
        self.sample_bytes(tl, 4)
        self.assertEqual(pushed(tl), [0x44332211, 0xA4A3A2A1])

    def test_p12_a_set_of_y_clears_the_count_and_starts_a_new_window(self):
        clear = step.RegUpdate(Reg.Y, Reg.ZERO, Op.ADD, 0)
        tl = open_timeline(inp=DVP_PATH, pins=byte_pins(0x11, 0x22, 0x33, 0, 0xA1, 0xA2, 0xA3, 0xA4))
        self.sample_bytes(tl, 3)
        self.run_step(tl, clear)
        self.assertEqual(tl.core.y_cnt, 0)
        self.sample_bytes(tl, 1)
        self.assertEqual((tl.core.y, tl.core.y_cnt), (0xA1000000, 8))
        self.sample_bytes(tl, 3)
        self.assertEqual(pushed(tl), [0xA4A3A2A1])

    def test_a_shift_of_16_channels(self):
        tl = open_timeline(inp=ShiftChannel(right=False), pins=[0x8001])
        self.run_step(tl, step.IoStep(step.ShiftIn(tuple(range(16)))))
        self.assertEqual(tl.core.y, 0x00008001)

    def test_every_channel_of_a_16_bit_shift_reaches_its_bit(self):
        # IN[k] is CH[k] here: it goes to Y[k] with a left shift and to Y[31 - k] with a right shift
        every = step.IoStep(step.ShiftIn(tuple(range(16))))
        for k in range(16):
            for right, bit in ((False, k), (True, 31 - k)):
                with self.subTest(channel=k, right=right):
                    tl = open_timeline(inp=ShiftChannel(right=right), pins=[1 << k])
                    self.run_step(tl, every)
                    self.assertEqual(tl.core.y, 1 << bit)

    def test_a_shift_counts_every_bit_it_moves(self):
        for bits in range(1, 17):
            with self.subTest(bits=bits):
                tl = open_timeline(EntryState(y_cnt=3), inp=ShiftChannel(fifo=True, auto=True))
                self.run_step(tl, step.IoStep(step.ShiftIn(tuple(range(bits)))))
                self.assertEqual(tl.core.y_cnt, 3 + bits)


class WindowLayoutTest(StepCase):
    def test_right_shift_threshold_8(self):
        path = ShiftChannel(fifo=True, auto=True, right=True, threshold=8)
        tl = open_timeline(EntryState(y=0x12345678), inp=path, pins=byte_pins(0x11, 0x22))
        self.sample_bytes(tl, 2)
        self.assertEqual(pushed(tl), [0x11123456, 0x22111234])

    def test_left_shift_threshold_8(self):
        path = ShiftChannel(fifo=True, auto=True, right=False, threshold=8)
        tl = open_timeline(EntryState(y=0x12345678), inp=path, pins=[0x11, 0x22])
        self.sample_bytes(tl, 2)
        self.assertEqual(pushed(tl), [0x34567811, 0x56781122])

    def test_the_extra_shift_does_not_change_y(self):
        # SVD ICRx.ISHIFT: "Data pushed into IFIFO is Y ... shifted", Y itself is what the next sample moves
        path = ShiftChannel(fifo=True, auto=True, right=True, threshold=8, extra_shift=24)
        tl = open_timeline(inp=path, pins=byte_pins(0x12, 0x34))
        self.sample_bytes(tl, 2)
        self.assertEqual(tl.core.y, 0x34120000)

    def test_p19_the_extra_right_shift_fills_with_zeros_or_with_bit_31(self):
        path = ShiftChannel(fifo=True, auto=True, right=True, threshold=8, extra_shift=24)
        logical = open_timeline(inp=path, pins=byte_pins(0x80))
        self.sample_bytes(logical, 1)
        self.assertEqual(pushed(logical), [0x00000080])
        arithmetic = open_timeline(inp=path, pins=byte_pins(0x80), params=Params(extra_right_shift_arithmetic=True))
        self.sample_bytes(arithmetic, 1)
        self.assertEqual(pushed(arithmetic), [0xFFFFFF80])


class InputFifoTest(StepCase):
    """IFIFO full: the core waits (IBLOCK = 1) or loses the word (IBLOCK = 0), SVD ``ICRx.IBLOCK``."""

    FULL = tuple(range(1, 9))  # 8 words: the depth of an IFIFO whose OFIFO is disabled

    def path(self, block: bool) -> ShiftChannel:
        return ShiftChannel(fifo=True, auto=True, right=True, block=block, threshold=8)

    def test_a_word_completed_into_a_full_ififo_waits_in_y_until_there_is_room(self):
        # P21: the shift that completes the word does not wait; the push is made at the end of the tick
        # the environment reads in
        tl = open_timeline(EntryState(ififo=self.FULL), inp=self.path(False), pins=byte_pins(0x11),
                           ififo_take={3: 1})
        self.assertEqual(self.run_step(tl, step.IoStep(step.ShiftIn(CH0_7))), 0)
        self.assertEqual((tl.core.y, tl.core.y_cnt), (0x11000000, 8))
        tl.advance(2)
        ticks = trace(tl)
        self.assertEqual([obs.ififo_pushed for obs in ticks], [None, None, None, 0x11000000])
        self.assertEqual([obs.ififo_level for obs in ticks], [8, 8, 8, 8])
        self.assertEqual(tl.core.y_cnt, 0)

    def test_a_blocking_shift_after_a_complete_word_waits_until_it_is_queued(self):
        # tick 0 completes 0x11 into the full IFIFO; the shift of tick 1 waits; the environment reads in
        # tick 2 and the word is pushed at its end; the shift completes in tick 3 with the level of tick 3
        tl = open_timeline(EntryState(ififo=self.FULL), inp=self.path(True),
                           pins=byte_pins(0x11, 0x22, 0x33, 0x44), ififo_take={2: 1})
        self.assertEqual(self.run_step(tl, step.IoStep(step.ShiftIn(CH0_7))), 0)
        self.assertIs(step.apply(tl, step.IoStep(step.ShiftIn(CH0_7))), Progress.STALLED)
        # P15 default: an instruction that waits has done nothing yet
        self.assertEqual((tl.core.y, tl.core.y_cnt), (0x11000000, 8))
        tl.advance()
        self.assertIs(step.apply(tl, step.IoStep(step.ShiftIn(CH0_7)), resumed=True), Progress.STALLED)
        tl.advance()
        self.assertIs(step.apply(tl, step.IoStep(step.ShiftIn(CH0_7)), resumed=True), Progress.DONE)
        ticks = trace(tl)
        self.assertEqual([obs.ififo_pushed for obs in ticks[:4]], [None, None, 0x11000000, None])
        self.assertEqual(ticks[2].ififo_taken, (1,))
        self.assertEqual([obs.ififo_level for obs in ticks[:4]], [8, 8, 8, 8])
        self.assertEqual((tl.core.y, tl.core.y_cnt), (0x44110000, 8))

    def test_a_full_ififo_holds_only_a_shift_after_a_complete_word(self):
        path = ShiftChannel(fifo=True, auto=True, right=True, block=True, threshold=32)
        for effects in StallEffects:
            with self.subTest(effects=effects):
                tl = open_timeline(EntryState(y_cnt=8, ififo=self.FULL), inp=path,
                                   pins=byte_pins(0x11, 0x22, 0x33, 0x44), params=Params(stall_effects=effects))
                # 16, 24 and 32 bits: the third shift completes the word, the fourth waits
                for _ in range(3):
                    self.assertIs(step.apply(tl, step.IoStep(step.ShiftIn(CH0_7))), Progress.DONE)
                    tl.advance()
                self.assertIs(step.apply(tl, step.IoStep(step.ShiftIn(CH0_7))), Progress.STALLED)

    def test_p15_on_entry_samples_before_it_waits(self):
        tl = open_timeline(EntryState(y=0x000000AB, y_cnt=8, ififo=self.FULL), inp=self.path(True),
                           params=Params(stall_effects=StallEffects.ON_ENTRY),
                           pins=byte_pins(0x11, 0x22, 0x33), ififo_take={2: 1})
        self.assertIs(step.apply(tl, step.IoStep(step.ShiftIn(CH0_7))), Progress.STALLED)
        # Y holds the sample; its bits are counted when the instruction completes
        self.assertEqual((tl.core.y, tl.core.y_cnt), (0x11000000, 8))
        # the levels of the ticks it waits in are not sampled again
        tl.advance()
        self.assertIs(step.apply(tl, step.IoStep(step.ShiftIn(CH0_7)), resumed=True), Progress.STALLED)
        self.assertEqual((tl.core.y, tl.core.y_cnt), (0x11000000, 8))
        self.assertEqual(pushed(tl), [])

    def test_a_count_past_the_threshold_is_held_at_it(self):
        # 24 bits counted and 16 more: the count stops at 32, which an entry state can hold, and the
        # word waits in Y until the IFIFO has room in tick 2
        path = ShiftChannel(fifo=True, auto=True, right=True, block=True)
        wide = step.IoStep(step.ShiftIn(tuple(range(16))))
        tl = open_timeline(EntryState(y_cnt=24, ififo=self.FULL), inp=path, pins=0xFFFF, ififo_take={2: 1})
        self.assertIs(step.apply(tl, wide), Progress.DONE)
        self.assertEqual(tl.result(Unfinished(0)).final.y_cnt, 32)
        tl.advance(2)
        self.assertEqual((pushed(tl), tl.core.y, tl.core.y_cnt), ([0xFFFF0000], 0xFFFF0000, 0))

    def test_p15_on_entry_pushes_the_sample_of_the_entry_tick(self):
        tl = open_timeline(EntryState(y_cnt=8, ififo=self.FULL), inp=self.path(True),
                           params=Params(stall_effects=StallEffects.ON_ENTRY),
                           pins=byte_pins(0x11, 0x22, 0x33), ififo_take={2: 1})
        self.assertEqual(self.run_step(tl, step.IoStep(step.ShiftIn(CH0_7))), 3)
        self.assertEqual([obs.ififo_pushed for obs in trace(tl)[:4]], [None, None, 0x11000000, None])

    def test_a_non_blocking_shift_loses_the_word_that_waits_in_y(self):
        # ICRx.IOF; the count starts again from the 8 bits of this shift, which complete a word again
        tl = open_timeline(EntryState(y=0x12345678, y_cnt=8, ififo=self.FULL), inp=self.path(False),
                           pins=byte_pins(0x11))
        self.assertEqual(self.run_step(tl, step.IoStep(step.ShiftIn(CH0_7))), 0)
        first = trace(tl)[0]
        self.assertEqual((first.ififo_pushed, first.ififo_dropped, first.ififo_level), (None, 0x12345678, 8))
        self.assertEqual(tl.core.ififo, list(self.FULL))
        self.assertEqual((tl.core.y, tl.core.y_cnt), (0x11123456, 8))

    def test_p21_the_shift_after_a_lost_word_counts_from_its_own_bits(self):
        # a push every 16 bits: the word waiting in Y is lost to the next 8 bits, and 8 more complete
        # the next word, as on the board (``P21 11 steps, then read until empty, 8 bits``)
        path = ShiftChannel(fifo=True, auto=True, right=True, threshold=16)
        tl = open_timeline(EntryState(y_cnt=16, ififo=self.FULL), inp=path, pins=byte_pins(0x11, 0x22),
                           ififo_take={1: 8})
        self.sample_bytes(tl, 2)
        ticks = trace(tl)
        self.assertEqual([obs.ififo_dropped is not None for obs in ticks[:2]], [True, False])
        self.assertEqual([obs.ififo_pushed for obs in ticks[:2]], [None, 0x22110000])

    def test_the_ififo_holds_8_words_alone_and_4_next_to_the_ofifo(self):
        # SVD ICRx.IFIFO: "IFIFO depth will be 4 if OFIFO also enabled, and be 8 if OFIFO disabled".  A
        # complete word waits in Y at entry; it goes to the IFIFO before tick 0 if there is room.
        for other, held, expected in ((False, 7, Progress.DONE), (False, 8, Progress.STALLED),
                                      (True, 3, Progress.DONE), (True, 4, Progress.STALLED)):
            with self.subTest(ofifo=other, held=held):
                tl = open_timeline(EntryState(y_cnt=8, ififo=tuple(range(held))), inp=self.path(True),
                                   out=ShiftChannel(fifo=other))
                self.assertIs(step.apply(tl, step.IoStep(step.ShiftIn(CH0_7))), expected)

    def test_set_pushes_y_and_waits_like_io(self):
        # SVD ICRx.IAUTO = 0: "PTM_SET instruction can push IFIFO instead"; IBLOCK: "PTM_IO and PTM_SET"
        push = step.RegUpdate(Reg.FIFO, Reg.Y, Op.ADD, 0)
        free = open_timeline(EntryState(y=0x12345678), inp=ShiftChannel(fifo=True))
        self.assertEqual(self.run_step(free, push), 0)
        self.assertEqual(pushed(free), [0x12345678])
        full = open_timeline(EntryState(y=0x12345678, ififo=self.FULL), inp=ShiftChannel(fifo=True, block=True),
                             ififo_take={3: 1})
        self.assertEqual(self.run_step(full, push), 3)
        self.assertEqual([obs.ififo_pushed for obs in trace(full)[:4]], [None, None, None, 0x12345678])
        lossy = open_timeline(EntryState(y=0x12345678, ififo=self.FULL), inp=ShiftChannel(fifo=True))
        self.assertEqual(self.run_step(lossy, push), 0)
        self.assertEqual(trace(lossy)[0].ififo_dropped, 0x12345678)

    def test_a_push_by_set_has_no_extra_shift_and_leaves_the_count(self):
        # SVD ICRx.ISHIFT: "Only valid for automatic IFIFO push of PTM_IO instruction"
        path = ShiftChannel(fifo=True, auto=True, right=True, threshold=8, extra_shift=24)
        tl = open_timeline(EntryState(y=0x12345678, y_cnt=4), inp=path)
        self.run_step(tl, step.RegUpdate(Reg.FIFO, Reg.Y, Op.ADD, 0))
        self.assertEqual((pushed(tl), tl.core.y_cnt), ([0x12345678], 4))

    def test_a_push_without_ififo_is_not_modelled(self):
        self.assert_unmodelled("U3", open_timeline(), step.RegUpdate(Reg.FIFO, Reg.Y, Op.ADD, 0))
        # with automatic push the shift stops before it samples, whether this one fills the threshold or not
        for threshold in (8, 32):
            with self.subTest(threshold=threshold):
                tl = open_timeline(inp=ShiftChannel(fifo=False, auto=True, threshold=threshold), pins=[0xFF])
                self.assert_unmodelled("U3", tl, step.IoStep(step.ShiftIn(CH0_7)))
                self.assertEqual((tl.core.y, tl.core.y_cnt), (0, 0))


class ShiftOutTest(StepCase):
    def path(self, **fields) -> ShiftChannel:
        return ShiftChannel(fifo=True, auto=True, threshold=8, **fields)

    def test_a_right_shift_sends_x0_to_out0(self):
        # SVD OCRx.ORSH = 1: "X[0] ->CORE_OUT[0] ... X[7] ->CORE_OUT[7], and X will be right shifted by 8"
        tl = open_timeline(EntryState(x=0x123456C1), out=ShiftChannel(right=True))
        self.run_step(tl, step.IoStep(step.ShiftOut(CH0_7)))
        self.assertEqual((tl.core.do, tl.core.x), (0xC1, 0x00123456))

    def test_a_left_shift_sends_x31_to_out0(self):
        # SVD OCRx.ORSH = 0: "X[31] ->CORE_OUT[0], X[30] ->CORE_OUT[1] ... X[24] ->CORE_OUT[7]", X left by 8.
        # 0xC1 = 1100 0001: OUT0 = OUT1 = 1, OUT7 = 1
        tl = open_timeline(EntryState(x=0xC1123456), out=ShiftChannel(right=False))
        self.run_step(tl, step.IoStep(step.ShiftOut(CH0_7)))
        self.assertEqual((tl.core.do, tl.core.x), (0x83, 0x12345600))

    def test_the_channels_of_a_shift_are_the_core_outputs_in_order(self):
        tl = open_timeline(EntryState(x=0x000000C1, do=0xFFFF), out=ShiftChannel(right=True))
        self.run_step(tl, step.IoStep(step.ShiftOut(tuple(range(4, 12)))))
        # OUT[k] is CH[4 + k]; the other channels keep their level
        self.assertEqual(tl.core.do, 0xF00F | (0xC1 << 4))

    def test_a_word_goes_to_x_as_soon_as_no_bit_is_left(self):
        # SVD OCRx.OLIMIT: when the count of bits left reaches 0 the OFIFO is popped into X and the count
        # is set back to the threshold; P20: at the end of the tick it reaches 0, and before tick 0
        tl = open_timeline(EntryState(x=0xFFFFFFFF, ofifo=(0x000000C1, 0x00000007)), out=self.path(right=True))
        self.assertEqual((tl.core.x, tl.core.x_cnt, tl.core.ofifo), (0x000000C1, 8, [0x00000007]))
        self.run_step(tl, step.IoStep(step.ShiftOut(CH0_7)))
        self.assertEqual((tl.core.do, tl.core.x, tl.core.x_cnt, tl.core.ofifo), (0xC1, 0x00000007, 8, []))
        self.run_step(tl, step.IoStep(step.ShiftOut(CH0_7)))
        self.assertEqual((tl.core.do, tl.core.x_cnt), (0x07, 0))
        self.assertEqual([obs.ofifo_popped for obs in trace(tl)[:2]], [0x00000007, None])

    def test_a_word_that_comes_when_no_bit_is_left_goes_to_x_at_once(self):
        # P20: the count was emptied while the OFIFO was empty; the word of tick 3 is in X after it
        tl = open_timeline(EntryState(x=0x000000C1, x_cnt=8), out=self.path(right=True),
                           ofifo_put={3: (0x88776655,)})
        self.run_step(tl, step.IoStep(step.ShiftOut(CH0_7)))
        tl.advance(2)
        ticks = trace(tl)
        self.assertEqual([obs.ofifo_popped for obs in ticks], [None, None, None, 0x88776655])
        self.assertEqual([obs.ofifo_level for obs in ticks], [0, 0, 0, 0])
        self.assertEqual((tl.core.x, tl.core.x_cnt), (0x88776655, 8))

    def test_bits_left_at_entry_are_shifted_before_the_next_pop(self):
        path = ShiftChannel(fifo=True, auto=True, right=True, threshold=16)
        tl = open_timeline(EntryState(x=0x0000A5C1, x_cnt=16, ofifo=(0x00000007,)), out=path)
        self.run_step(tl, step.IoStep(step.ShiftOut(CH0_7)))
        self.assertEqual((tl.core.do, tl.core.x_cnt, len(tl.core.ofifo)), (0xC1, 8, 1))
        self.run_step(tl, step.IoStep(step.ShiftOut(CH0_7)))
        self.assertEqual((tl.core.do, tl.core.x_cnt, len(tl.core.ofifo)), (0xA5, 16, 0))
        self.run_step(tl, step.IoStep(step.ShiftOut(CH0_7)))
        self.assertEqual((tl.core.do, tl.core.x_cnt, len(tl.core.ofifo)), (0x07, 8, 0))

    def test_the_extra_shift_moves_the_popped_word(self):
        # SVD OCRx.OSHIFT: the word popped "is left shifted by OSHIFT if ORSH=0, or right shifted ... if ORSH=1"
        right = open_timeline(EntryState(ofifo=(0x4100FFFF,)), out=self.path(right=True, extra_shift=24))
        self.run_step(right, step.IoStep(step.ShiftOut(CH0_7)))
        self.assertEqual(right.core.do, 0x41)
        left = open_timeline(EntryState(ofifo=(0xFFFF00C1,)), out=self.path(right=False, extra_shift=24))
        self.run_step(left, step.IoStep(step.ShiftOut(CH0_7)))
        self.assertEqual(left.core.do, 0x83)

    def test_p19_the_extra_right_shift_of_the_popped_word(self):
        logical = open_timeline(EntryState(ofifo=(0xC1000000,)), out=self.path(right=True, extra_shift=24))
        self.run_step(logical, step.IoStep(step.ShiftOut(CH0_7)))
        self.assertEqual(logical.core.x, 0x00000000)
        arithmetic = open_timeline(EntryState(ofifo=(0xC1000000,)), out=self.path(right=True, extra_shift=24),
                                   params=Params(extra_right_shift_arithmetic=True))
        self.run_step(arithmetic, step.IoStep(step.ShiftOut(CH0_7)))
        # 0xFFFFFFC1 after the pop, 0x00FFFFFF after 8 bits went out
        self.assertEqual((arithmetic.core.do, arithmetic.core.x), (0xC1, 0x00FFFFFF))

    def test_a_blocking_shift_waits_until_a_word_is_in_x(self):
        # SVD OCRx.OBLOCK = 1: "Core execution is blocked if a new data is to be poped from OFIFO but OFIFO is
        # empty".  The word written in tick 2 goes to X at the end of that tick, and the shift is made in
        # tick 3.
        tl = open_timeline(out=self.path(right=True, block=True), ofifo_put={2: (0x000000C1,)})
        self.assertEqual(self.run_step(tl, step.IoStep(step.ShiftOut(CH0_7))), 3)
        ticks = trace(tl)
        self.assertEqual([obs.do for obs in ticks[:4]], [0, 0, 0, 0xC1])
        self.assertEqual([obs.ofifo_popped for obs in ticks[:4]], [None, None, 0x000000C1, None])

    def test_a_non_blocking_shift_with_no_bit_left_is_not_modelled(self):
        # the SVD reads 0 then (OCRx.OUF: "Poped data will be 0"); the board was not probed there
        tl = open_timeline(EntryState(x=0xFFFFFFFF, do=0x00FF), out=self.path(right=True, block=False))
        self.assert_unmodelled("U5", tl, step.IoStep(step.ShiftOut(CH0_7)))
        self.assertEqual((tl.core.do, tl.core.x), (0x00FF, 0xFFFFFFFF))

    def test_set_pops_the_ofifo_and_waits_like_io(self):
        # SVD OCRx.OAUTO = 0: "PTM_SET instruction can pop OFIFO instead"
        pop = step.RegUpdate(Reg.X, Reg.FIFO, Op.ADD, 0)
        ready = open_timeline(EntryState(ofifo=(0x89ABCDEF,)), out=ShiftChannel(fifo=True))
        self.assertEqual(self.run_step(ready, pop), 0)
        self.assertEqual((ready.core.x, ready.core.ofifo), (0x89ABCDEF, []))
        empty = open_timeline(out=ShiftChannel(fifo=True, block=True), ofifo_put={4: (0x89ABCDEF,)})
        self.assertEqual(self.run_step(empty, pop), 4)
        self.assertEqual(empty.core.x, 0x89ABCDEF)
        # without OBLOCK the SVD reads 0 (OCRx.OUF); the board read something else (``P20 gate word 5 to
        # gate32.ptm``)
        self.assert_unmodelled("U3", open_timeline(EntryState(x=5), out=ShiftChannel(fifo=True)), pop)

    def test_a_pop_by_set_has_no_extra_shift_and_leaves_the_count(self):
        # SVD OCRx.OSHIFT: "Only valid for automatic OFIFO pop of PTM_IO instruction"
        tl = open_timeline(EntryState(x_cnt=3, ofifo=(0x89ABCDEF,)), out=self.path(right=True, extra_shift=24))
        self.run_step(tl, step.RegUpdate(Reg.A, Reg.FIFO, Op.ADD, 0))
        self.assertEqual((tl.core.a, tl.core.x_cnt), (0xCDEF, 3))

    def test_without_automatic_pop_the_shift_takes_what_x_holds(self):
        for left in (0, 20):
            with self.subTest(left=left):
                tl = open_timeline(EntryState(x=0x0000A5C1, x_cnt=left, ofifo=(0x77,)),
                                   out=ShiftChannel(fifo=True, right=True, threshold=8))
                self.run_step(tl, step.IoStep(step.ShiftOut(CH0_7)))
                self.run_step(tl, step.IoStep(step.ShiftOut(CH0_7)))
                self.run_step(tl, step.IoStep(step.ShiftOut(CH0_7)))
                self.assertEqual([obs.do for obs in trace(tl)[:3]], [0xC1, 0xA5, 0x00])
                # the count is that of the automatic pop: it stays what it was
                self.assertEqual((tl.core.ofifo, tl.core.x_cnt), ([0x77], left))

    def test_without_automatic_pop_no_count_limits_a_shift(self):
        # OLIMIT counts towards the automatic pop only: 16 bits go out past a threshold of 8, whatever is left
        for left in (0, 4, 8):
            with self.subTest(left=left):
                tl = open_timeline(EntryState(x=0x1234A5C1, x_cnt=left),
                                   out=ShiftChannel(fifo=True, right=True, threshold=8))
                self.run_step(tl, step.IoStep(step.ShiftOut(tuple(range(16)))))
                self.assertEqual((tl.core.do, tl.core.x, tl.core.x_cnt), (0xA5C1, 0x00001234, left))

    def test_every_channel_of_a_16_bit_shift_gets_its_bit(self):
        # OUT[k] is CH[k] here: it gets X[k] with a right shift and X[31 - k] with a left shift
        every = step.IoStep(step.ShiftOut(tuple(range(16))))
        for k in range(16):
            for right, bit in ((True, k), (False, 31 - k)):
                with self.subTest(channel=k, right=right):
                    tl = open_timeline(EntryState(x=1 << bit), out=ShiftChannel(right=right))
                    self.run_step(tl, every)
                    self.assertEqual((tl.core.do, tl.core.x), (1 << k, 0))
                    # and a 0 among ones
                    tl = open_timeline(EntryState(x=MASK32 ^ (1 << bit)), out=ShiftChannel(right=right))
                    self.run_step(tl, every)
                    self.assertEqual(tl.core.do, 0xFFFF ^ (1 << k))

    def test_the_ofifo_holds_8_words_alone_and_4_next_to_the_ififo(self):
        # SVD OCRx.OFIFO: "OFIFO depth will be 4 if IFIFO also enabled, and be 8 if IFIFO disabled"
        for other, depth in ((False, 8), (True, 4)):
            with self.subTest(ififo=other):
                tl = open_timeline(inp=ShiftChannel(fifo=other), out=ShiftChannel(fifo=True),
                                   ofifo_put={0: tuple(range(depth - 1)), 1: (0xAA,)})
                self.assertEqual(step.level(tl, step.FifoFlag.OFULL), 0)
                tl.advance()
                self.assertEqual(step.level(tl, step.FifoFlag.OFULL), 1)

    def test_a_shift_past_the_bits_left_is_not_modelled(self):
        tl = open_timeline(EntryState(ofifo=(1,)), out=self.path(right=True))
        self.assert_unmodelled("U5", tl, step.IoStep(step.ShiftOut(tuple(range(16)))))
        partly = open_timeline(EntryState(x_cnt=4), out=ShiftChannel(fifo=True, auto=True, threshold=16))
        self.assert_unmodelled("U5", partly, step.IoStep(step.ShiftOut(CH0_7)))

    def test_a_pop_without_ofifo_is_not_modelled(self):
        self.assert_unmodelled("U3", open_timeline(), step.RegUpdate(Reg.X, Reg.FIFO, Op.ADD, 0))
        # with automatic pop the shift stops before it drives, whether this one needs a word or not
        for left in (0, 8):
            with self.subTest(left=left):
                tl = open_timeline(EntryState(x=0xFF, x_cnt=left), out=ShiftChannel(fifo=False, auto=True, threshold=8))
                self.assert_unmodelled("U3", tl, step.IoStep(step.ShiftOut(CH0_7)))
                self.assertEqual((tl.core.do, tl.core.x), (0, 0xFF))


class SingleOutputTest(StepCase):
    def test_h_and_l_write_the_output_value_and_enable_their_channels(self):
        tl = open_timeline(EntryState(do=0x0002, doe=0x0100))
        self.run_step(tl, step.IoStep(pins=(step.PinAct(0, OutAct.H), step.PinAct(1, OutAct.L))))
        self.assertEqual((tl.core.do, tl.core.doe), (0x0001, 0x0103))

    def test_p25_a_shift_and_the_single_outputs_enable_the_channels_they_drive(self):
        # the probe P25 on the board: with CH4..CH7 disabled, a shift to CH4, CH5 high and CH6 low leave
        # DOE = 0x0070, and _R on CH7 inverts it and enables it; no action disables a channel
        for doe in (0x0000, 0xFFFF, 0x5A5A):
            with self.subTest(doe=hex(doe)):
                tl = open_timeline(EntryState(x=0x000000C1, doe=doe), out=ShiftChannel(right=True))
                self.run_step(tl, step.IoStep(step.ShiftOut((4, 5, 6, 7, 8, 9, 10, 11))))
                self.run_step(tl, step.IoStep(pins=(step.PinAct(0, OutAct.H), step.PinAct(13, OutAct.L))))
                self.run_step(tl, step.IoStep(step.ShiftIn(CH0_7), (step.PinAct(15, OutAct.R),)))
                # 0xc1 shifted out to CH4..CH11, CH0 high, CH13 low, CH15 inverted
                self.assertEqual([(obs.do, obs.doe) for obs in trace(tl)[:3]],
                                 [(0x0C10, doe | 0x0FF0), (0x0C11, doe | 0x2FF1), (0x8C11, doe | 0xAFF1)])

    def test_p25_the_reading_of_the_probe(self):
        # DO = 0x0050, DOE = 0 before; bit 0 of X, 0, goes to CH4, CH5 high, CH6 low; then _R on CH7
        tl = open_timeline(EntryState(do=0x0050), out=ShiftChannel(right=True))
        self.run_step(tl, step.IoStep(step.ShiftOut((4,)), (step.PinAct(5, OutAct.H), step.PinAct(6, OutAct.L))))
        self.assertEqual((tl.core.do, tl.core.doe), (0x0020, 0x0070))
        tl = open_timeline(EntryState(do=0x0080))
        self.run_step(tl, step.IoStep(pins=(step.PinAct(7, OutAct.R),)))
        self.assertEqual((tl.core.do, tl.core.doe), (0x0000, 0x0080))

    def test_p9_r_inverts_the_output_value(self):
        tl = open_timeline(EntryState(do=0x0020, doe=0xFFFF))
        toggle = step.IoStep(pins=(step.PinAct(5, OutAct.R),))
        self.run_step(tl, toggle)
        self.assertEqual((tl.core.do, tl.core.doe), (0x0000, 0xFFFF))
        self.run_step(tl, toggle)
        self.assertEqual((tl.core.do, tl.core.doe), (0x0020, 0xFFFF))

    def test_p9_r_releases_the_channel(self):
        # the reading the board rules out, kept as the other value of the parameter
        tl = open_timeline(EntryState(do=0x0020, doe=0xFFFF), params=Params(out_r=OutR.RELEASE))
        self.run_step(tl, step.IoStep(pins=(step.PinAct(5, OutAct.R),)))
        self.assertEqual((tl.core.do, tl.core.doe), (0x0020, 0xFFDF))

    def test_p15_an_io_that_does_not_wait_acts_once_either_way(self):
        for effects in StallEffects:
            with self.subTest(effects=effects):
                tl = open_timeline(EntryState(do=0x0001), params=Params(stall_effects=effects))
                self.run_step(tl, step.IoStep(pins=(step.PinAct(5, OutAct.R), step.PinAct(0, OutAct.R))))
                self.assertEqual(tl.core.do, 0x0020)

    def test_p16_two_writes_of_one_channel_are_not_modelled(self):
        both = step.IoStep(pins=(step.PinAct(3, OutAct.H), step.PinAct(3, OutAct.L)))
        self.assert_unmodelled("P16", open_timeline(), both)
        in_group = step.IoStep(step.ShiftOut((0, 1, 2, 3)), (step.PinAct(2, OutAct.H),))
        self.assert_unmodelled("P16", open_timeline(), in_group)

    def test_a_single_output_next_to_the_shift_group_is_no_conflict(self):
        beside = step.IoStep(step.ShiftOut((0, 1, 2, 3)), (step.PinAct(4, OutAct.H), step.PinAct(9, OutAct.H)))
        tl = open_timeline(EntryState(x=0x00000005), out=ShiftChannel(right=True))
        self.run_step(tl, beside)
        self.assertEqual(tl.core.do, 0x0215)
        # a channel that is sampled and driven by one instruction is written once
        sampled = step.IoStep(step.ShiftIn((0, 1, 2, 3)), (step.PinAct(2, OutAct.H),))
        tl = open_timeline(pins=[0b1010])
        self.run_step(tl, sampled)
        self.assertEqual((tl.core.y, tl.core.do), (0b1010, 0b0100))

    def test_p15_the_single_output_of_a_waiting_io(self):
        # one IO shifts out 8 bits and pulls CH9 low; the OFIFO is empty until tick 2, X has the word from
        # tick 3 on
        both = step.IoStep(step.ShiftOut(CH0_7), (step.PinAct(9, OutAct.L),))
        path = ShiftChannel(fifo=True, auto=True, right=True, block=True, threshold=8)
        for effects, levels in ((StallEffects.ON_COMPLETION, [0x200, 0x200, 0x200, 0x0C1]),
                                (StallEffects.ON_ENTRY, [0x000, 0x000, 0x000, 0x0C1])):
            with self.subTest(effects=effects):
                tl = open_timeline(EntryState(do=0x200), out=path, params=Params(stall_effects=effects),
                                   ofifo_put={2: (0x000000C1,)})
                self.assertEqual(self.run_step(tl, both), 3)
                self.assertEqual([obs.do for obs in trace(tl)[:4]], levels)

    def test_an_io_step_takes_what_one_instruction_holds(self):
        pin = step.PinAct(0, OutAct.H)
        with self.assertRaises(ValueError):
            step.IoStep(pins=(pin, step.PinAct(1, OutAct.H), step.PinAct(2, OutAct.H)))
        for channels in ((), tuple(range(17)), (0, 0), (16,), (-1,)):
            with self.subTest(channels=channels), self.assertRaises(ValueError):
                step.ShiftIn(channels)
        with self.assertRaises(ValueError):
            step.PinAct(16, OutAct.H)


class RegUpdateTest(StepCase):
    def update(self, entry: EntryState, rd: Reg, rn: Reg, op: Op, imm: int, params: Params = Params()) -> Timeline:
        tl = open_timeline(entry, params=params)
        self.run_step(tl, step.RegUpdate(rd, rn, op, imm))
        return tl

    def test_the_straight_line_example(self):
        # example/hal/ptm/ptm_macro/src/main.c:46-47: X = 0x1234, Y = X + 1; testcase.yaml:26 expects
        # "X = 0x1234, Y = 0x1235"
        tl = open_timeline(EntryState(x=0xFFFFFFFF, y=0xFFFFFFFF))
        self.run_step(tl, step.RegUpdate(Reg.X, Reg.ZERO, Op.ADD, 0x1234))
        self.run_step(tl, step.RegUpdate(Reg.Y, Reg.X, Op.ADD, 1))
        self.assertEqual((tl.core.x, tl.core.y), (0x1234, 0x1235))

    def test_the_operations(self):
        entry = EntryState(x=0xF0F01234)
        for op, imm, result in ((Op.XOR, 0xFFFF, 0xF0F0EDCB), (Op.AND, 0x0FF0, 0xF0F00230),
                                (Op.OR, 0x000F, 0xF0F0123F), (Op.LSL, 4, 0x0F012340), (Op.LSR, 4, 0x0F0F0123),
                                (Op.ADD, 0x0010, 0xF0F01244)):
            with self.subTest(op=op):
                self.assertEqual(self.update(entry, Reg.X, Reg.X, op, imm).core.x, result)

    def test_the_result_is_cut_to_the_destination(self):
        entry = EntryState(x=0xF0F01234, a=0xFFFF)
        self.assertEqual(self.update(entry, Reg.A, Reg.X, Op.LSR, 16).core.a, 0xF0F0)
        self.assertEqual(self.update(entry, Reg.B, Reg.X, Op.ADD, 0).core.b, 0x1234)
        self.assertEqual(self.update(entry, Reg.X, Reg.A, Op.LSL, 20).core.x, 0xFFF00000)
        self.assertEqual(self.update(entry, Reg.A, Reg.A, Op.ADD, 1).core.a, 0x0000)

    def test_the_half_registers(self):
        # SVD Xn.VAL: "Bit 31 to 16 is XH register. Bit 15 to 0 is XL register."
        entry = EntryState(x=0x11112222, y=0x33334444)
        self.assertEqual(self.update(entry, Reg.A, Reg.XH, Op.ADD, 0).core.a, 0x1111)
        self.assertEqual(self.update(entry, Reg.A, Reg.YL, Op.ADD, 0).core.a, 0x4444)
        self.assertEqual(self.update(entry, Reg.XH, Reg.ZERO, Op.ADD, 0xABCD).core.x, 0xABCD2222)
        self.assertEqual(self.update(entry, Reg.YL, Reg.ZERO, Op.ADD, 0xABCD).core.y, 0x3333ABCD)

    def test_a_32_bit_value_is_built_from_two_half_writes(self):
        # drivers/hal/bf0_hal_lcdc_aux.c:344-345: XL = low half, XH = high half, then X is used whole
        tl = open_timeline(EntryState(x=0xFFFFFFFF))
        self.run_step(tl, step.RegUpdate(Reg.XL, Reg.ZERO, Op.ADD, 0xBEEC))
        self.run_step(tl, step.RegUpdate(Reg.XH, Reg.ZERO, Op.ADD, 0x2000))
        self.assertEqual(tl.core.x, 0x2000BEEC)

    def test_p10_a_half_write_that_does_not_keep_the_other_half(self):
        entry = EntryState(x=0x11112222)
        clears = Params(half_write_keeps_other_half=False)
        self.assertEqual(self.update(entry, Reg.XH, Reg.ZERO, Op.ADD, 0xABCD, clears).core.x, 0xABCD0000)
        self.assertEqual(self.update(entry, Reg.XL, Reg.ZERO, Op.ADD, 0xABCD, clears).core.x, 0x0000ABCD)

    def test_p10_add_takes_the_immediate_as_signed(self):
        # ptm_ins.h:535, example value -30
        entry = EntryState(x=100, a=100)
        self.assertEqual(self.update(entry, Reg.X, Reg.X, Op.ADD, 0x10000 - 30).core.x, 70)
        self.assertEqual(self.update(EntryState(x=0), Reg.X, Reg.X, Op.ADD, 0xFFFF).core.x, 0xFFFFFFFF)
        unsigned = Params(add_sign_extends=False)
        self.assertEqual(self.update(entry, Reg.X, Reg.X, Op.ADD, 0x10000 - 30, unsigned).core.x, 100 + 0xFFE2)
        # 16 bits wide the two readings give the same sum
        self.assertEqual(self.update(entry, Reg.A, Reg.A, Op.ADD, 0x10000 - 30).core.a, 70)
        self.assertEqual(self.update(entry, Reg.A, Reg.A, Op.ADD, 0x10000 - 30, unsigned).core.a, 70)

    def test_p10_the_sign_of_the_immediate_changes_at_0x8000(self):
        # 16 bit two's complement: 0x7fff is 32767 and 0x8000 is -32768
        entry = EntryState(x=0x00010000)
        for imm, signed, unsigned in ((0x7FFF, 0x00017FFF, 0x00017FFF), (0x8000, 0x00008000, 0x00018000),
                                      (0x8001, 0x00008001, 0x00018001), (0xFFFF, 0x0000FFFF, 0x0001FFFF)):
            with self.subTest(imm=hex(imm)):
                self.assertEqual(self.update(entry, Reg.X, Reg.X, Op.ADD, imm).core.x, signed)
                pattern = Params(add_sign_extends=False)
                self.assertEqual(self.update(entry, Reg.X, Reg.X, Op.ADD, imm, pattern).core.x, unsigned)

    def test_p26_a_16_bit_source_has_zeros_above_it_in_a_32_bit_destination(self):
        entry = EntryState(x=0xFFFFFFFF, y=0x8001FFFF, a=0x8001, b=0xFFFF)
        for rn, op, imm, result in ((Reg.A, Op.ADD, 0, 0x00008001), (Reg.B, Op.OR, 0, 0x0000FFFF),
                                    (Reg.YH, Op.ADD, 0, 0x00008001), (Reg.YL, Op.XOR, 0, 0x0000FFFF),
                                    (Reg.A, Op.LSL, 4, 0x00080010), (Reg.B, Op.ADD, 1, 0x00010000),
                                    (Reg.A, Op.ADD, 0xFFFF, 0x00008000)):
            with self.subTest(rn=rn, op=op):
                self.assertEqual(self.update(entry, Reg.X, rn, op, imm).core.x, result)

    def test_p23_the_readings_of_the_probe(self):
        # XOR and OR see zeros above the immediate, AND only changes bits 15..0
        for rd, op, imm, before, after in ((Reg.X, Op.XOR, 0x8000, 0, 0x00008000),
                                           (Reg.X, Op.OR, 0x8000, 0, 0x00008000),
                                           (Reg.Y, Op.AND, 0x8000, 0xFFFFFFFF, 0xFFFF8000),
                                           (Reg.Y, Op.AND, 0x0F0F, 0xFFFFFFFF, 0xFFFF0F0F)):
            with self.subTest(op=op, imm=hex(imm)):
                tl = self.update(EntryState(x=before, y=before), rd, rd, op, imm)
                self.assertEqual(tl.core.read(rd), after)

    def test_p23_and_takes_bits_31_to_16_from_its_source(self):
        # the probes have the source as the destination; the source is the model's reading
        entry = EntryState(x=0x12345678, y=0xABCDEF01, a=0xFFFF, b=0x00F0)
        self.assertEqual(self.update(entry, Reg.X, Reg.Y, Op.AND, 0x00FF).core.x, 0xABCD0001)
        # a 16 bit source has zeros above it (P26), so the result has them too
        self.assertEqual(self.update(entry, Reg.X, Reg.A, Op.AND, 0x0FF0).core.x, 0x00000FF0)
        # a 16 bit destination does not see bits 31..16
        self.assertEqual(self.update(entry, Reg.B, Reg.X, Op.AND, 0xFF00).core.b, 0x5600)
        self.assertEqual(self.update(entry, Reg.A, Reg.A, Op.AND, 0x0F0F).core.a, 0x0F0F)

    def test_evts_sets_events(self):
        # docs/source/zh_CN/hal/ptm.md:122: PTM_SET(PTM_EVTS, PTM_ZERO, OP_OR, 1 << 0) sets EVT0
        tl = open_timeline(EntryState(events=0x8000))
        self.run_step(tl, step.RegUpdate(Reg.EVTS, Reg.ZERO, Op.OR, 0x0003))
        first = trace(tl)[0]
        self.assertEqual((first.events, first.events_set), (0x8003, 0x0003))

    def test_evts_takes_the_16_events_of_a_wider_result(self):
        tl = open_timeline(EntryState(x=0xABCD1204))
        self.run_step(tl, step.RegUpdate(Reg.EVTS, Reg.X, Op.OR, 0x0001))
        first = trace(tl)[0]
        self.assertEqual((first.events, first.events_set), (0x1205, 0x1205))

    def test_p12_a_set_of_x_or_y_and_the_bit_counts(self):
        entry = EntryState(y_cnt=24, x_cnt=3)
        out = ShiftChannel(fifo=True, auto=True, threshold=16)
        for reg in (Reg.X, Reg.Y, Reg.XL, Reg.A):
            with self.subTest(reg=reg, resets=False):
                tl = open_timeline(entry, out=out, params=Params(set_resets_bit_count=False))
                self.run_step(tl, step.RegUpdate(reg, Reg.ZERO, Op.ADD, 0))
                self.assertEqual((tl.core.y_cnt, tl.core.x_cnt), (24, 3))
        # a half resets the count of its register as the whole register does; another register leaves them
        for reg, counts in ((Reg.Y, (0, 3)), (Reg.X, (24, 16)), (Reg.XL, (24, 16)), (Reg.XH, (24, 16)),
                            (Reg.YL, (0, 3)), (Reg.YH, (0, 3)), (Reg.A, (24, 3))):
            with self.subTest(reg=reg, resets=True):
                tl = open_timeline(entry, out=out)
                self.run_step(tl, step.RegUpdate(reg, Reg.ZERO, Op.ADD, 0))
                self.assertEqual((tl.core.y_cnt, tl.core.x_cnt), counts)
        whole_only = Params(set_half_resets_bit_count=False)
        for reg, counts in ((Reg.Y, (0, 3)), (Reg.X, (24, 16)), (Reg.XL, (24, 3)), (Reg.YH, (24, 3))):
            with self.subTest(reg=reg, halves=False):
                tl = open_timeline(entry, out=out, params=whole_only)
                self.run_step(tl, step.RegUpdate(reg, Reg.ZERO, Op.ADD, 0))
                self.assertEqual((tl.core.y_cnt, tl.core.x_cnt), counts)

    def test_p10_nop_copies_its_source_and_ignores_the_immediate(self):
        entry = EntryState(x=0x11111111, y=0x22222222, a=0x3333)
        self.assertEqual(self.update(entry, Reg.X, Reg.Y, Op.NOP, 0x5555).core.x, 0x22222222)
        self.assertEqual(self.update(entry, Reg.A, Reg.Y, Op.NOP, 0xFFFF).core.a, 0x2222)

    def test_p10_accum_adds_its_source_to_the_destination(self):
        # "P10 set X = X accum ..." and the other ACCUM lines of probe_alu.c
        for entry, rd, rn, imm, result in ((EntryState(x=0x100, y=0x00010000), Reg.X, Reg.Y, 0xFFFF, 0x00010100),
                                           (EntryState(x=5), Reg.X, Reg.X, 0, 10),
                                           (EntryState(x=0xFFFFFFFF, y=2), Reg.X, Reg.Y, 0, 1),
                                           (EntryState(x=0xFFFF0000, a=0xFFFF), Reg.X, Reg.A, 0, 0xFFFFFFFF),
                                           (EntryState(x=0x0001FFFF, a=1), Reg.A, Reg.X, 0, 0),
                                           (EntryState(x=0x1234FFFF, y=1), Reg.XL, Reg.YL, 0, 0x12340000),
                                           (EntryState(x=7), Reg.X, Reg.ZERO, 0x100, 7)):
            with self.subTest(rd=rd, rn=rn):
                self.assertEqual(self.update(entry, rd, rn, Op.ACCUM, imm).core.read(
                    Reg.X if rd in (Reg.XL, Reg.XH) else rd), result)

    def test_p10_rev_reverses_the_bits_of_32_16_or_8_bit_groups(self):
        entry = EntryState(x=0x12345678, b=0x1234)
        for rd, rn, op, result in ((Reg.X, Reg.X, Op.REV32, 0x1E6A2C48), (Reg.X, Reg.X, Op.REV16, 0x2C481E6A),
                                   (Reg.X, Reg.X, Op.REV8, 0x482C6A1E), (Reg.A, Reg.B, Op.REV16, 0x2C48),
                                   (Reg.A, Reg.B, Op.REV8, 0x482C), (Reg.A, Reg.B, Op.REV32, 0x0000)):
            with self.subTest(rd=rd, op=op):
                self.assertEqual(self.update(entry, rd, rn, op, 0xFFFF).core.read(rd), result)

    def test_p10_accum_into_a_register_without_a_value(self):
        for rd in (Reg.FIFO, Reg.EVTS):
            with self.subTest(rd=rd):
                self.assert_unmodelled("P10", open_timeline(), step.RegUpdate(rd, Reg.X, Op.ACCUM, 0))

    def test_p10_operands_without_a_documented_meaning(self):
        for reg in (Reg.OS, Reg.OC, Reg.OEREV, Reg.IN):
            with self.subTest(reg=reg):
                self.assert_unmodelled("P10", open_timeline(), step.RegUpdate(reg, Reg.X, Op.ADD, 0))
                self.assert_unmodelled("P10", open_timeline(), step.RegUpdate(Reg.X, reg, Op.ADD, 0))

    def test_operands_no_source_describes(self):
        for rd, rn in ((Reg.EVTC, Reg.ZERO), (Reg.ZERO, Reg.X), (Reg.X, Reg.ALL1), (Reg.X, Reg.EVTS),
                       (Reg.FIFO, Reg.FIFO)):
            with self.subTest(rd=rd, rn=rn):
                tl = open_timeline(inp=ShiftChannel(fifo=True), out=ShiftChannel(fifo=True))
                self.assert_unmodelled("U1", tl, step.RegUpdate(rd, rn, Op.ADD, 0))

    def test_a_shift_by_32_or_more_is_not_modelled(self):
        self.assertEqual(self.update(EntryState(x=0x80000001), Reg.X, Reg.X, Op.LSR, 31).core.x, 1)
        for op in (Op.LSL, Op.LSR):
            with self.subTest(op=op):
                self.assert_unmodelled("U2", open_timeline(), step.RegUpdate(Reg.X, Reg.X, op, 32))

    def test_what_is_no_step_is_refused(self):
        for imm in (-1, 0x10000, 1.0):
            with self.subTest(imm=imm), self.assertRaises(ValueError):
                step.RegUpdate(Reg.X, Reg.X, Op.ADD, imm)
        for other in (None, 0x4C000000, step.ShiftIn(CH0_7), step.PinAct(0, OutAct.H)):
            with self.subTest(other=other), self.assertRaises(TypeError):
                step.apply(open_timeline(), other)

    def test_a_step_that_is_not_modelled_changes_nothing(self):
        tl = open_timeline(EntryState(x=1, ofifo=(7,)), out=ShiftChannel(fifo=True))
        self.assert_unmodelled("U2", tl, step.RegUpdate(Reg.X, Reg.FIFO, Op.LSL, 32))
        self.assertEqual((tl.core.x, tl.core.ofifo), (1, [7]))


class MemoryTest(StepCase):
    def test_a_load_and_a_store_at_an_address(self):
        tl = open_timeline(EntryState(y=0x11223344), memory={0x20000000: 0xCAFE0001})
        self.assertIs(step.apply(tl, step.Load(Reg.X, None, 0x20000000)), Progress.DONE)
        tl.advance()
        self.assertIs(step.apply(tl, step.Store(Reg.Y, None, 0x20000004)), Progress.DONE)
        ticks = trace(tl)
        self.assertEqual(tl.core.x, 0xCAFE0001)
        self.assertEqual([(obs.bus.addr, obs.bus.write, obs.bus.data, obs.bus.error) for obs in ticks],
                         [(0x20000000, False, 0xCAFE0001, False), (0x20000004, True, 0x11223344, False)])

    def test_the_offset_of_a_based_access_is_signed_and_wraps(self):
        # ptm_ins.h:612: "Off 16-bit signed address offset"
        tl = open_timeline(EntryState(x=0x20001000, y=0x00000002), memory={0x20000FFC: 0x60000100})
        self.assertIs(step.apply(tl, step.Load(Reg.Y, Reg.X, -4)), Progress.DONE)
        self.assertEqual((tl.log.bus.addr, tl.core.y), (0x20000FFC, 0x60000100))
        tl.advance()
        self.assertIs(step.apply(tl, step.Store(Reg.X, Reg.Y, 8)), Progress.DONE)
        self.assertEqual((tl.log.bus.addr, tl.log.bus.data), (0x60000108, 0x20001000))
        low = open_timeline(EntryState(x=0x00000000))
        self.assertIs(step.apply(low, step.Load(Reg.Y, Reg.X, -4)), Progress.DONE)
        self.assertEqual(low.log.bus.addr, 0xFFFFFFFC)
        high = open_timeline(EntryState(x=0xFFFFFFFC))
        self.assertIs(step.apply(high, step.Load(Reg.Y, Reg.X, 8)), Progress.DONE)
        self.assertEqual(high.log.bus.addr, 0x00000004)

    def test_u7_a_based_access_that_is_not_word_aligned_is_not_modelled(self):
        for x, offset in ((0x20000001, 0), (0x20000000, 2), (0x20000002, 1), (0x00000002, -4)):
            with self.subTest(x=hex(x), offset=offset):
                tl = open_timeline(EntryState(x=x, y=0x77))
                self.assert_unmodelled("U7", tl, step.Load(Reg.Y, Reg.X, offset))
                self.assertEqual((tl.core.y, tl.log.bus), (0x77, None))
                self.assert_unmodelled("U7", open_timeline(EntryState(x=x)), step.Store(Reg.Y, Reg.X, offset))
        # the low bits of the base and of the offset can add up to a word address
        tl = open_timeline(EntryState(x=0x20000001))
        self.assertIs(step.apply(tl, step.Load(Reg.Y, Reg.X, 3)), Progress.DONE)
        self.assertEqual(tl.log.bus.addr, 0x20000004)

    def test_p8_an_access_to_the_ptm_itself_is_not_modelled(self):
        # 0x500a104c is PC0, which drivers/hal/bf0_hal_lcdc_aux.c:233 loads; 0x500a1040 is Y0; 0x500a1204
        # is word 1 of the TCM
        tl = open_timeline(EntryState(x=5), memory={0x500A104C: 9})
        self.assert_unmodelled("P8", tl, step.Load(Reg.X, None, 0x500A104C))
        self.assertEqual((tl.core.x, tl.log.bus), (5, None))
        self.assert_unmodelled("P8", open_timeline(), step.Store(Reg.X, None, 0x500A1040))
        self.assert_unmodelled("P8", open_timeline(EntryState(y=0x500A1200)), step.Load(Reg.X, Reg.Y, 4))
        self.assert_unmodelled("P8", open_timeline(EntryState(y=0x500A2000)), step.Store(Reg.X, Reg.Y, -4))

    def test_a_bus_error_is_a_fault_and_loads_nothing(self):
        tl = open_timeline(EntryState(x=0x12345678), bus_errors=[0x5EADBEEC])
        self.assertIs(step.apply(tl, step.Load(Reg.X, None, 0x5EADBEEC)), Progress.FAULT)
        self.assertEqual(tl.core.x, 0x12345678)
        bus = trace(tl)[0].bus
        self.assertEqual((bus.addr, bus.write, bus.data, bus.error), (0x5EADBEEC, False, None, True))
        tl = open_timeline(EntryState(x=0x12345678), bus_errors=[0x5EADBEEC])
        self.assertIs(step.apply(tl, step.Store(Reg.X, None, 0x5EADBEEC)), Progress.FAULT)
        bus = trace(tl)[0].bus
        self.assertEqual((bus.addr, bus.write, bus.data, bus.error), (0x5EADBEEC, True, 0x12345678, True))

    def test_the_base_of_an_access_is_x_or_y(self):
        # ptm_ins.h:611 and :625: the base is "selected between PTM_X and PTM_Y"
        for base in (Reg.A, Reg.XL, Reg.ZERO):
            with self.subTest(base=base), self.assertRaises(ValueError):
                step.apply(open_timeline(), step.Load(Reg.X, base, 0))
            with self.subTest(base=base), self.assertRaises(ValueError):
                step.apply(open_timeline(), step.Store(Reg.X, base, 0))

    def test_a_16_bit_register_in_a_memory_access_is_not_modelled(self):
        for reg in (Reg.A, Reg.B, Reg.XL, Reg.XH, Reg.YL, Reg.YH):
            with self.subTest(reg=reg):
                self.assert_unmodelled("U1", open_timeline(), step.Load(reg, Reg.X, 0))
                self.assert_unmodelled("U1", open_timeline(), step.Store(reg, Reg.X, 0))


class CompareTest(StepCase):
    def holds(self, entry: EntryState, rn: Reg, cond: Cond, rm: Reg,
              params: Params = Params()) -> Tuple[bool, Timeline]:
        tl = open_timeline(entry, params=params)
        return step.compare(tl, step.Compare(rn, cond, rm)), tl

    def test_eq_and_neq(self):
        entry = EntryState(x=0x00001234, y=0x00001235, a=0x1234)
        for rn, cond, rm, expected in ((Reg.X, Cond.EQ, Reg.A, True), (Reg.X, Cond.EQ, Reg.Y, False),
                                       (Reg.X, Cond.NEQ, Reg.Y, True), (Reg.X, Cond.NEQ, Reg.A, False),
                                       (Reg.B, Cond.EQ, Reg.ZERO, True), (Reg.ZERO, Cond.EQ, Reg.ZERO, True),
                                       (Reg.XL, Cond.EQ, Reg.A, True), (Reg.XH, Cond.NEQ, Reg.ZERO, False)):
            with self.subTest(rn=rn, cond=cond, rm=rm):
                self.assertIs(self.holds(entry, rn, cond, rm)[0], expected)

    def test_gt_and_lt_have_rn_on_the_left(self):
        entry = EntryState(x=7, y=5)
        self.assertIs(self.holds(entry, Reg.X, Cond.GT, Reg.Y)[0], True)
        self.assertIs(self.holds(entry, Reg.Y, Cond.GT, Reg.X)[0], False)
        self.assertIs(self.holds(entry, Reg.X, Cond.LT, Reg.Y)[0], False)
        self.assertIs(self.holds(entry, Reg.Y, Cond.LT, Reg.X)[0], True)
        self.assertIs(self.holds(entry, Reg.X, Cond.GT, Reg.X)[0], False)
        self.assertIs(self.holds(entry, Reg.X, Cond.LT, Reg.X)[0], False)

    def test_p3_gt_and_lt_unsigned_or_signed(self):
        # 0xFFFFFFFF is the largest number unsigned and -1 signed; 0x8000 in A is 32768 or -32768
        entry = EntryState(x=0xFFFFFFFF, a=0x8000, b=0x0001)
        signed = Params(compare_signed=True)
        for rn, cond, rm, unsigned_holds in ((Reg.X, Cond.GT, Reg.ZERO, True), (Reg.X, Cond.LT, Reg.ZERO, False),
                                             (Reg.A, Cond.GT, Reg.B, True), (Reg.A, Cond.LT, Reg.B, False),
                                             # the number with its top bit set on the right
                                             (Reg.ZERO, Cond.GT, Reg.X, False), (Reg.ZERO, Cond.LT, Reg.X, True),
                                             (Reg.B, Cond.GT, Reg.A, False), (Reg.B, Cond.LT, Reg.A, True)):
            with self.subTest(rn=rn, cond=cond):
                self.assertIs(self.holds(entry, rn, cond, rm)[0], unsigned_holds)
                self.assertIs(self.holds(entry, rn, cond, rm, signed)[0], not unsigned_holds)
        # a positive number compares the same either way
        self.assertIs(self.holds(EntryState(x=7, y=5), Reg.X, Cond.GT, Reg.Y, signed)[0], True)

    def test_p26_a_16_bit_operand_next_to_a_32_bit_one_has_zeros_above_it(self):
        entry = EntryState(x=0x0000FFFF, y=0xFFFFFFFF, a=0xFFFF, b=0x8000)
        for rn, cond, rm, expected in ((Reg.A, Cond.EQ, Reg.X, True), (Reg.X, Cond.EQ, Reg.A, True),
                                       (Reg.A, Cond.EQ, Reg.Y, False), (Reg.A, Cond.NEQ, Reg.Y, True),
                                       (Reg.A, Cond.NEQ, Reg.X, False), (Reg.YH, Cond.EQ, Reg.X, True),
                                       (Reg.YL, Cond.EQ, Reg.Y, False), (Reg.A, Cond.LT, Reg.Y, True),
                                       (Reg.A, Cond.GT, Reg.Y, False), (Reg.Y, Cond.GT, Reg.A, True),
                                       (Reg.B, Cond.LT, Reg.X, True), (Reg.X, Cond.GT, Reg.B, True)):
            with self.subTest(rn=rn, cond=cond, rm=rm):
                self.assertIs(self.holds(entry, rn, cond, rm)[0], expected)
        holds, tl = self.holds(entry, Reg.A, Cond.EQDEC, Reg.X)
        self.assertEqual((holds, tl.core.a), (True, 0xFFFE))
        holds, tl = self.holds(entry, Reg.A, Cond.NEQDEC, Reg.Y)
        self.assertEqual((holds, tl.core.a), (True, 0xFFFE))

    def test_p3_a_signed_gt_or_lt_of_two_widths_is_not_modelled(self):
        signed = Params(compare_signed=True)
        entry = EntryState(x=0xFFFFFFFF, a=0xFFFF, b=0x0001)
        for rn, rm in ((Reg.A, Reg.X), (Reg.X, Reg.A), (Reg.XL, Reg.Y), (Reg.Y, Reg.B)):
            for cond in (Cond.GT, Cond.LT):
                with self.subTest(rn=rn, cond=cond, rm=rm), self.assertRaises(Unmodelled) as raised:
                    step.compare(open_timeline(entry, params=signed), step.Compare(rn, cond, rm))
                self.assertEqual(raised.exception.item, "P3")
        # two registers of one width and a register next to ZERO have a sign to compare; A, XH and X are -1
        for rn, cond, rm in ((Reg.A, Cond.LT, Reg.B), (Reg.XH, Cond.LT, Reg.B), (Reg.B, Cond.GT, Reg.XL),
                             (Reg.A, Cond.LT, Reg.ZERO), (Reg.X, Cond.LT, Reg.ZERO), (Reg.ZERO, Cond.GT, Reg.A)):
            with self.subTest(rn=rn, cond=cond, rm=rm):
                self.assertIs(self.holds(entry, rn, cond, rm, signed)[0], True)
        # the conditions without an order take the widths as before
        self.assertIs(self.holds(entry, Reg.A, Cond.EQ, Reg.X, signed)[0], False)
        self.assertIs(self.holds(entry, Reg.A, Cond.NEQ, Reg.X, signed)[0], True)
        # unsigned, the two widths compare
        self.assertIs(self.holds(entry, Reg.A, Cond.LT, Reg.X)[0], True)

    def test_p3_gt_and_lt_with_rm_on_the_left(self):
        entry = EntryState(x=7, y=5)
        rm_first = Params(compare_rn_first=False)
        self.assertIs(self.holds(entry, Reg.X, Cond.GT, Reg.Y, rm_first)[0], False)
        self.assertIs(self.holds(entry, Reg.X, Cond.LT, Reg.Y, rm_first)[0], True)
        self.assertIs(self.holds(entry, Reg.Y, Cond.GT, Reg.X, rm_first)[0], True)
        # with the sign as well: 0xFFFFFFFF in X is -1, and 0 > -1
        both = Params(compare_rn_first=False, compare_signed=True)
        self.assertIs(self.holds(EntryState(x=0xFFFFFFFF), Reg.X, Cond.GT, Reg.ZERO, both)[0], True)
        self.assertIs(self.holds(EntryState(x=0xFFFFFFFF), Reg.X, Cond.GT, Reg.ZERO, rm_first)[0], False)
        # the other conditions have no left and right, and the register decremented is rn
        self.assertIs(self.holds(entry, Reg.X, Cond.NEQ, Reg.Y, rm_first)[0], True)
        holds, tl = self.holds(EntryState(a=7, b=5), Reg.A, Cond.NEQDEC, Reg.B, rm_first)
        self.assertEqual((holds, tl.core.a, tl.core.b), (True, 6, 5))

    def test_neqdec_compares_before_it_decrements(self):
        # example/hal/ptm/ptm_macro/src/main.c:104-106: "JMP_NEQDEC jumps while B != 0 and decrements it"
        holds, tl = self.holds(EntryState(b=1), Reg.B, Cond.NEQDEC, Reg.ZERO)
        self.assertEqual((holds, tl.core.b), (True, 0))
        holds, tl = self.holds(EntryState(b=5), Reg.B, Cond.EQDEC, Reg.ZERO)
        self.assertIs(holds, False)

    def test_p29_eqdec_and_neqdec_leave_x_y_and_the_halves(self):
        # "P29 jmp X != ZERO with decrement, else B = 1, X = 0x00010000: X = 0x00010000", and so for XL, YH and Y
        for reg, before in ((Reg.X, 0x00000001), (Reg.Y, 0x00000000), (Reg.XL, 0x00050000),
                            (Reg.XH, 0x00050003), (Reg.YL, 0x00000001), (Reg.YH, 0x00010000)):
            for cond in (Cond.EQDEC, Cond.NEQDEC):
                with self.subTest(reg=reg, cond=cond):
                    name = "x" if reg in (Reg.X, Reg.XL, Reg.XH) else "y"
                    tl = self.holds(EntryState(**{name: before}), reg, cond, Reg.ZERO)[1]
                    self.assertEqual(getattr(tl.core, name), before)
        wide = Params(dec_wide_registers=True)
        holds, tl = self.holds(EntryState(x=0), Reg.X, Cond.EQDEC, Reg.ZERO, wide)
        self.assertEqual((holds, tl.core.x), (True, 0xFFFFFFFF))

    def test_the_decrement_borrows_through_the_whole_register(self):
        wide = Params(dec_wide_registers=True)
        for reg, before, after in ((Reg.X, 0x00010000, 0x0000FFFF), (Reg.X, 0x80000000, 0x7FFFFFFF),
                                   (Reg.Y, 0x00000001, 0x00000000), (Reg.Y, 0x00000000, 0xFFFFFFFF),
                                   (Reg.A, 0x0000, 0xFFFF), (Reg.B, 0x8000, 0x7FFF)):
            with self.subTest(reg=reg, before=hex(before)):
                tl = self.holds(EntryState(**{reg.name.lower(): before}), reg, Cond.NEQDEC, Reg.ZERO, wide)[1]
                self.assertEqual(tl.core.read(reg), after)

    def test_p2_the_decrement_of_a_test_that_does_not_hold(self):
        always, only_taken = Params(), Params(dec_when_not_taken=False)
        self.assertEqual(self.holds(EntryState(b=0), Reg.B, Cond.NEQDEC, Reg.ZERO, always)[1].core.b, 0xFFFF)
        self.assertEqual(self.holds(EntryState(b=0), Reg.B, Cond.NEQDEC, Reg.ZERO, only_taken)[1].core.b, 0)
        self.assertEqual(self.holds(EntryState(b=3), Reg.B, Cond.EQDEC, Reg.ZERO, always)[1].core.b, 2)
        self.assertEqual(self.holds(EntryState(b=3), Reg.B, Cond.EQDEC, Reg.ZERO, only_taken)[1].core.b, 3)
        # a test that holds decrements either way
        self.assertEqual(self.holds(EntryState(b=3), Reg.B, Cond.NEQDEC, Reg.ZERO, only_taken)[1].core.b, 2)

    def test_the_decrement_of_a_half_register(self):
        wide = Params(dec_wide_registers=True)
        holds, tl = self.holds(EntryState(x=0x00050000), Reg.XH, Cond.NEQDEC, Reg.ZERO, wide)
        self.assertEqual((holds, tl.core.x), (True, 0x00040000))
        holds, tl = self.holds(EntryState(x=0x00050000), Reg.XL, Cond.EQDEC, Reg.ZERO, wide)
        self.assertEqual((holds, tl.core.x), (True, 0x0005FFFF))

    def test_p10_the_decrement_of_a_half_register_that_does_not_keep_the_other_half(self):
        clears = Params(half_write_keeps_other_half=False, dec_wide_registers=True)
        holds, tl = self.holds(EntryState(x=0x00050003), Reg.XH, Cond.NEQDEC, Reg.ZERO, clears)
        self.assertEqual((holds, tl.core.x), (True, 0x00040000))

    def test_other_tests_leave_the_registers(self):
        for cond in (Cond.EQ, Cond.NEQ, Cond.GT, Cond.LT):
            with self.subTest(cond=cond):
                tl = self.holds(EntryState(x=3, y=3), Reg.X, cond, Reg.Y)[1]
                self.assertEqual((tl.core.x, tl.core.y), (3, 3))

    def test_operands_that_are_not_modelled(self):
        for rn, rm, item in ((Reg.X, Reg.ALL1, "U1"), (Reg.FIFO, Reg.ZERO, "U1"), (Reg.EVTS, Reg.ZERO, "U1"),
                             (Reg.X, Reg.OS, "P10"), (Reg.IN, Reg.ZERO, "P10")):
            with self.subTest(rn=rn, rm=rm), self.assertRaises(Unmodelled) as raised:
                step.compare(open_timeline(), step.Compare(rn, Cond.EQ, rm))
            self.assertEqual(raised.exception.item, item)
        with self.assertRaises(Unmodelled) as raised:
            step.compare(open_timeline(), step.Compare(Reg.ZERO, Cond.EQDEC, Reg.ZERO))
        self.assertEqual(raised.exception.item, "U1")
        with self.assertRaises(ValueError):
            step.Compare(3, Cond.EQCH, Reg.ZERO)


class LevelTest(StepCase):
    def test_pins_triggers_pads_and_events(self):
        tl = open_timeline(EntryState(events=0x0004), pins=[0x0200], triggers=[1 << 24], pads=[1 << 35])
        for signal, expected in ((step.Pin(9), 1), (step.Pin(8), 0), (step.Trigger(24), 1), (step.Trigger(25), 0),
                                 (step.Pad(35), 1), (step.Pad(36), 0), (step.Event(2), 1), (step.Event(3), 0)):
            with self.subTest(signal=signal):
                self.assertEqual(step.level(tl, signal), expected)

    def test_trigger_source_0_always_reads_0(self):
        # docs/source/zh_CN/hal/ptm.md:190: waiting for source 0 to be 0 always holds
        tl = open_timeline(triggers=[(1 << 128) - 2])
        self.assertEqual(step.level(tl, step.Trigger(0)), 0)
        with self.assertRaises(ValueError):
            Inputs(triggers=1)

    def test_the_levels_are_those_of_the_open_tick(self):
        tl = open_timeline(pins=[0, 1, 0], set_events={1: 0x10}, clear_events={2: 0x10})
        seen = []
        for _ in range(3):
            seen.append((step.level(tl, step.Pin(0)), step.level(tl, step.Event(4))))
            tl.advance()
        self.assertEqual(seen, [(0, 0), (1, 1), (0, 0)])

    def test_the_fifo_flags(self):
        both = dict(inp=ShiftChannel(fifo=True), out=ShiftChannel(fifo=True))
        for entry, flags in ((EntryState(), "OEMPTY IEMPTY"), (EntryState(ififo=(1,), ofifo=(1,)), ""),
                             (EntryState(ififo=(1, 2, 3, 4)), "OEMPTY IFULL"),
                             (EntryState(ofifo=(1, 2, 3, 4)), "OFULL IEMPTY")):
            with self.subTest(entry=entry):
                tl = open_timeline(entry, **both)
                self.assertEqual(" ".join(flag.name for flag in step.FifoFlag if step.level(tl, flag)), flags)

    def test_the_flags_follow_the_environment_within_the_tick(self):
        # the read of the environment in tick 1 is in before the core samples IFULL
        tl = open_timeline(EntryState(ififo=tuple(range(8))), inp=ShiftChannel(fifo=True), ififo_take={1: 1})
        self.assertEqual(step.level(tl, step.FifoFlag.IFULL), 1)
        tl.advance()
        self.assertEqual(step.level(tl, step.FifoFlag.IFULL), 0)

    def test_the_flag_of_a_disabled_fifo_is_not_modelled(self):
        for flag in step.FifoFlag:
            with self.subTest(flag=flag), self.assertRaises(Unmodelled) as raised:
                step.level(open_timeline(), flag)
            self.assertEqual(raised.exception.item, "U3")

    def test_signals_outside_the_chip_are_refused(self):
        for make in (lambda: step.Pin(16), lambda: step.Event(16), lambda: step.Trigger(128), lambda: step.Pad(80)):
            with self.assertRaises(ValueError):
                make()
        with self.assertRaises(TypeError):
            step.level(open_timeline(), 3)


if __name__ == "__main__":
    unittest.main()
