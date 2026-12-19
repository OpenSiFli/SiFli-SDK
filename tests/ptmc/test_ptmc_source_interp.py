# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Compare source and instruction behavior on fixed programs and scripted inputs."""

from __future__ import annotations

import os
import random
import sys
import unittest
from typing import List
from typing import Optional
from typing import Tuple

import ptmc_corpus
import ptmc_kernel as k
import ptmc_programs
import ptmc_sources

sys.path.insert(0, os.path.join(ptmc_sources.ROOT, "tools"))

from ptmc import pipeline  # noqa: E402
from ptmc.backend.layout import Image  # noqa: E402
from ptmc.kernel import interp as source_interp  # noqa: E402
from ptmc.kernel import ir  # noqa: E402
from ptmc.kernel.rules import Role  # noqa: E402
from ptmc.machine.env import Finished  # noqa: E402
from ptmc.machine.env import RunResult  # noqa: E402
from ptmc.machine.env import ScriptedEnv  # noqa: E402
from ptmc.machine.env import Unfinished  # noqa: E402
from ptmc.machine.isa import Reg  # noqa: E402
from ptmc.machine.params import Params  # noqa: E402
from ptmc.machine.state import EntryState  # noqa: E402
from ptmc.machine.state import IoConfig  # noqa: E402
from ptmc.machine.state import ShiftChannel  # noqa: E402
from ptmc.verify import dynamic  # noqa: E402
from ptmc.verify import structure  # noqa: E402

SEED = 9401
DVP_TICKS = 17 * ptmc_programs.DVP_PERIOD


def both(unit: ir.Unit, limit: int = 64, entry: EntryState = EntryState(), params: Params = Params(),
         image: Optional[Image] = None, evtauto: bool = False, **script) -> Tuple[RunResult, RunResult]:
    """The results of the source and of the words, which agree; ``script`` goes to :class:`ScriptedEnv`."""
    image = pipeline.build(unit, params=params) if image is None else image
    correspondence = structure.check(image, unit, params)
    scenario = dynamic.Scenario("the script", entry, ScriptedEnv(**script), limit)
    return dynamic.compare(image, unit, correspondence, scenario, params, evtauto)


def pushes(result: RunResult) -> List[Tuple[int, int]]:
    return [(obs.tick, obs.ififo_pushed) for obs in result.trace if obs.ififo_pushed is not None]


def dvp_pins(*frames):
    return ptmc_programs.dvp_pins(ptmc_programs.dvp_slots(*frames))


def sampler(push_every: int, extra_shift: int = 0, *body: ir.Stmt) -> ir.Unit:
    """Samples 8 channels each tick, shifting right; ``body`` is the proc, one sample by default."""
    return k.unit(*(body or (k.tick(k.sample("d", "rx")),)),
                  params=[k.in_("d", 8), k.shift_in("rx", right=True, push_every=push_every, extra_shift=extra_shift)])


class ChannelTypeTest(unittest.TestCase):
    """The shift paths of the source level interpreter come from the channel types."""

    def test_a_shift_channel_turns_on_its_fifo_and_the_automatic_transfer(self):
        unit = sampler(8, 24)
        self.assertEqual(source_interp.io_config(unit.proc), IoConfig(
            ShiftChannel(fifo=True, auto=True, right=True, block=False, threshold=8, extra_shift=24), ShiftChannel()))
        out = k.unit(k.tick(k.emit("q", "tx")), params=[k.out("q", 2), k.shift_out("tx", right=False, pop_every=32,
                                                                                    block=True)])
        self.assertEqual(source_interp.io_config(out.proc), IoConfig(
            ShiftChannel(), ShiftChannel(fifo=True, auto=True, right=False, block=True, threshold=32)))


class InterpreterTest(unittest.TestCase):
    def test_dvp_counts_the_first_frame_from_7_to_8(self):
        source, words = both(ptmc_corpus.dvp(), DVP_TICKS, EntryState(x=7),
                             pins=dvp_pins((0x11, 0x22, 0x33, 0x44), (0xA1, 0xA2, 0xA3, 0xA4)))
        for result in (source, words):
            self.assertEqual([result.trace[tick].pub for tick in (61, 62, 126)], [(7,), (8,), (9,)])

    def test_the_sample_program_of_ptm_io(self):
        unit = next(program.unit for program in ptmc_corpus.CORPUS if program.name == "sample")
        image = pipeline.build(unit)
        self.assertEqual(image.fifo.window.mask, 0xFF000000)
        for entry_y, word in ((0x00000000, 0x00000000), (0x0000FF00, 0x000000FF)):
            with self.subTest(entry_y=entry_y):
                source, words = both(unit, entry=EntryState(y=entry_y), image=image)
                for result in (source, words):
                    self.assertEqual(pushes(result), [(0, word)])
                    self.assertEqual(result.outcome, Finished(2))

    def test_a_threshold_of_32_pushes_only_when_24_bits_were_counted(self):
        unit = sampler(32)
        for counted, pushed in ((0, []), (24, [(0, 0xB1000000)])):
            with self.subTest(y_cnt=counted):
                source, words = both(unit, entry=EntryState(y_cnt=counted), pins=ptmc_programs.d7_on_ch0(0xB1))
                for result in (source, words):
                    self.assertEqual(pushes(result), pushed)
                    self.assertEqual(result.final.y_cnt, (counted + 8) % 32)

    def test_the_sample_masks_and_the_bits_under_them(self):
        rng = random.Random(SEED)
        for push_every, extra_shift, mask in ((32, 0, 0xFFFFFFFF), (8, 0, 0xFF000000), (8, 24, 0x000000FF)):
            unit = sampler(push_every, extra_shift, k.loop(k.tick(k.sample("d", "rx"))))
            image = pipeline.build(unit)
            window = image.fifo.window
            self.assertEqual(window.mask, mask)
            for run in range(2):
                with self.subTest(mask=hex(mask), run=run):
                    # a loop of one sample is the IO and the JMP back: a sample every other tick
                    ticks = 2 * window.samples
                    levels = [rng.getrandbits(8) for _ in range(ticks)]
                    entry = EntryState(x=rng.getrandbits(32), y=rng.getrandbits(32), a=rng.getrandbits(16),
                                       b=rng.getrandbits(16), events=rng.getrandbits(16))
                    source, words = both(unit, ticks, entry, image=image, pins=levels)
                    sampled = [tick for tick, (_path, role) in source.starts if role is Role.STEP]
                    tick, word = pushes(source)[0]
                    self.assertEqual(tick, sampled[window.samples - 1])
                    expected = 0
                    for sample in range(window.samples):
                        for pin in range(8):
                            expected |= (levels[sampled[sample]] >> pin & 1) << window.positions[sample][pin]
                    self.assertEqual(word & mask, expected)
                    self.assertEqual(pushes(words)[0], (tick, word))

    def test_dvp_two_frames_of_four_bytes(self):
        source, words = both(ptmc_corpus.dvp(), DVP_TICKS,
                             pins=dvp_pins((0x11, 0x22, 0x33, 0x44), (0xA1, 0xA2, 0xA3, 0xA4)))
        for result in (source, words):
            self.assertEqual(pushes(result), [(47, 0x44332211), (111, 0xA4A3A2A1)])
            self.assertEqual(result.outcome, Unfinished(DVP_TICKS))

    def test_dvp_frames_of_three_and_four_bytes(self):
        # the clear at the start of a frame clears the count of input bits as well (P12)
        source, words = both(ptmc_corpus.dvp(), DVP_TICKS, pins=dvp_pins((0x11, 0x22, 0x33), (0xA1, 0xA2, 0xA3, 0xA4)))
        for result in (source, words):
            self.assertEqual([word for _tick, word in pushes(result)], [0xA4A3A2A1])


class ControlTest(unittest.TestCase):
    def test_a_delay_loop_left_by_a_break_ends_in_the_same_tick(self):
        unit = k.unit(k.loop(k.if_(k.level("p", 1), [k.brk()]), k.idle(101)), params=[k.in_("p")])
        source, words = both(unit, 400, pins=lambda tick: 1 if tick >= 150 else 0)
        self.assertEqual((source.outcome, words.outcome), (Finished(208), Finished(208)))
        self.assertEqual(source.starts[-1], (207, ((), Role.END)))
        quiet = both(unit, 400)
        self.assertEqual([result.outcome for result in quiet], [Unfinished(400)] * 2)

    def test_an_idle_0_in_the_body_is_removed_and_the_proc_ends(self):
        unit = k.unit(k.reg("x", Reg.X, pub=True), k.idle(0), k.tick(k.assign("x", 5)), k.idle(0))
        image = pipeline.build(unit)
        without = k.with_body(unit, unit.proc.body[0:1] + unit.proc.body[2:3])
        self.assertEqual(image.words, pipeline.build(without).words)
        source, words = both(unit, 8, image=image)
        self.assertEqual((source.outcome, words.outcome), (Finished(len(image.words)),) * 2)
        self.assertEqual(source.trace[0].pub, (5,))

    def test_the_loop_that_wraps_with_and_without_its_assertion(self):
        clock = [k.tick(k.high("sck")), k.tick(k.low("sck"))]
        asserted = k.unit(k.loop(k.let("t"), *clock, k.static_assert("t", 2)), params=[k.out("sck")])
        plain = k.unit(k.loop(*clock), params=[k.out("sck")])
        runs = []
        for unit in (asserted, plain):
            image = pipeline.build(unit)
            self.assertEqual(k.hex_words(image), "4C000000 48000000")
            runs += both(unit, 12, image=image)
        self.assertEqual([obs.do & 1 for obs in runs[0].trace], [1, 0] * 6)
        for result in runs[1:]:
            self.assertEqual(result.trace, runs[0].trace)

    def test_a_sample_that_waits_for_room_in_a_full_ififo(self):
        unit = k.unit(k.tick(k.sample("d")), k.tick(k.high("cs")),
                      params=[k.in_("d", 8), k.out("cs"), k.shift_in("rx", push_every=8, block=True)])
        # a complete word waits in Y for room in the full IFIFO, and the sample waits until it is pushed at
        # the end of the tick of the read (P21)
        full = EntryState(y_cnt=8, ififo=(0,) * 8)

        def rise_of_cs(**script) -> Tuple[Optional[int], ...]:
            return tuple(next((obs.tick for obs in result.trace if obs.do & 1), None)
                         for result in both(unit, 64, full, **script))

        self.assertEqual(rise_of_cs(ififo_take={0: 1}), (2, 2))
        self.assertEqual(rise_of_cs(ififo_take={9: 1}), (11, 11))
        never = both(unit, 64, full)
        for result in never:
            self.assertEqual(result.outcome, Unfinished(64))
            self.assertTrue(all(not obs.do for obs in result.trace))

    def test_a_bound_wait_whose_input_stays_low(self):
        unit = k.unit(k.wait("p", 1, bind="t"), params=[k.in_("p")])
        self.assertEqual([result.outcome for result in both(unit, 64)], [Unfinished(64)] * 2)
        self.assertEqual([result.outcome for result in both(unit, 64, pins=[0, 0, 1])], [Finished(4)] * 2)


class OutcomeTest(unittest.TestCase):
    """Where the source level interpreter names a source operation, and the event a task sets when it ends."""

    def test_the_operations_started(self):
        unit = next(program.unit for program in ptmc_corpus.CORPUS if program.name == "counting loop")
        source, _words = both(unit, 32)
        self.assertEqual(source.starts[:4], ((0, ((2,), Role.STEP)), (1, ((3, 0, 0), Role.STEP)),
                                             (2, ((3,), Role.WHILE)), (3, ((3, 0, 0), Role.STEP))))
        self.assertEqual(source.starts[-1][1], ((), Role.END))

    def test_the_event_of_the_core_when_the_task_ends(self):
        unit = k.unit(k.reg("x", Reg.X), k.tick(k.assign("x", 1)), core=2)
        for evtauto in (False, True):
            with self.subTest(evtauto=evtauto):
                for result in both(unit, 8, evtauto=evtauto):
                    self.assertEqual(result.final.events >> 2 & 1, int(evtauto))
                    self.assertEqual(result.trace[-1].events_set >> 2 & 1, int(evtauto))

    def test_a_stop_the_model_does_not_define(self):
        # a load through an odd X: both stop on the access, on the same operation (U7)
        unit = k.unit(k.reg("x", Reg.X, pub=True), k.reg("y", Reg.Y), k.tick(k.load("y", 0, base="x")))
        source, words = both(unit, 8, EntryState(x=3))
        self.assertEqual((source.outcome.item, source.outcome.at), ("U7", ((2,), Role.STEP)))
        self.assertEqual(words.outcome.at, 0)


if __name__ == "__main__":
    unittest.main()
