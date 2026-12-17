#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Core configuration and FIFO sample positions for bound pins and shift channels."""

from __future__ import annotations

import os
import random
import sys
import unittest
from typing import List

HERE = os.path.dirname(os.path.realpath(__file__))
ROOT = os.path.realpath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "tools"))
sys.path.insert(0, HERE)

import ptmc_corpus  # noqa: E402
import ptmc_kernel as k  # noqa: E402
import ptmc_programs  # noqa: E402

from ptmc import pipeline  # noqa: E402
from ptmc.backend import layout  # noqa: E402
from ptmc.backend.layout import Image  # noqa: E402
from ptmc.diag import PtmcError  # noqa: E402
from ptmc.kernel import fifo  # noqa: E402
from ptmc.kernel import ir  # noqa: E402
from ptmc.machine import isa  # noqa: E402
from ptmc.machine.isa import Cond  # noqa: E402
from ptmc.machine.isa import Op  # noqa: E402
from ptmc.machine.isa import Out  # noqa: E402
from ptmc.machine.isa import OutAct  # noqa: E402
from ptmc.machine.isa import Reg  # noqa: E402
from ptmc.machine.isa import Rel  # noqa: E402
from ptmc.machine.isa import Shift  # noqa: E402
from ptmc.machine.isa import ShiftDir  # noqa: E402
from ptmc.machine.isa import WaitSrc  # noqa: E402
from ptmc.machine.state import EntryState  # noqa: E402

ICR_ZERO = {"IFIFO": 0, "IAUTO": 0, "IRSH": 0, "IBLOCK": 0, "IBASE": 0, "ISHIFT": 0, "ILIMIT": 0}
OCR_ZERO = {"OFIFO": 0, "OAUTO": 0, "ORSH": 0, "OBLOCK": 0, "OBASE": 0, "OSHIFT": 0, "OLIMIT": 0}


def sampler(channel: ir.ShiftIn, width: int = 8, first: int = 0, forever: bool = False) -> Image:
    """A proc that samples ``d``, ``width`` pins from channel ``first``: twice, or every second tick for ever."""
    take = k.tick(k.sample("d", channel.name))
    body = [k.loop(take, k.idle(1))] if forever else [take, take]
    unit = k.unit(*body, params=[k.in_("d", width), channel], bind={"d": [(first + pin) % 16 for pin in range(width)]})
    return pipeline.build(unit)


def emitter(channel: ir.ShiftOut, width: int = 4, first: int = 0) -> Image:
    unit = k.unit(k.tick(k.emit("q", channel.name)), k.idle(1), params=[k.out("q", width), channel],
                  bind={"q": [(first + pin) % 16 for pin in range(width)]})
    return pipeline.build(unit)


def refusal(unit: ir.Unit):
    with unittest.TestCase().assertRaises(PtmcError) as raised:
        pipeline.build(unit)
    return raised.exception.diagnostics[0]


class CcrTest(unittest.TestCase):
    def test_the_end_follows_from_the_proc_and_the_prescaler_is_declared(self):
        cases = [
            (k.unit(k.loop(k.tick(), k.tick(), k.tick()), psc=3), {"PSC": 3, "REP": 255, "END0": 2, "END1": 0}),
            (k.unit(k.loop(k.idle(101)), psc=255), {"PSC": 255, "REP": 0, "END0": 0, "END1": 0}),
            (k.unit(k.tick(), k.tick(), k.tick()), {"PSC": 0, "REP": 0, "END0": 2, "END1": 0}),
            (k.unit(k.tick()), {"PSC": 0, "REP": 0, "END0": 1, "END1": 0}),
        ]
        for unit, expected in cases:
            self.assertEqual(pipeline.build(unit).config.ccr, expected)

    def test_the_register_values_hold_the_fields_at_their_places(self):
        image = pipeline.build(k.unit(k.loop(k.tick(k.sample()), k.tick(k.emit())), psc=5,
                                      params=[k.in_("d", 8), k.out("q", 1), k.shift_in(push_every=24, extra_shift=3),
                                              k.shift_out(right=False, pop_every=7, block=True)],
                                      bind={"d": range(6, 14), "q": (9,)}))
        config = image.config
        self.assertEqual(config.ccr_value, ptmc_programs.ccr(psc=5, rep=255, end0=1))
        self.assertEqual(config.icr_value,
                         ptmc_programs.icr(ififo=1, iauto=1, irsh=1, ibase=6, ishift=3, ilimit=24))
        self.assertEqual(config.ocr_value, ptmc_programs.ocr(ofifo=1, oauto=1, oblock=1, obase=9, olimit=7))


class IcrOcrTest(unittest.TestCase):
    def test_a_proc_without_a_shift_channel_leaves_both_registers_0(self):
        unit = k.unit(k.wait("p", 1), k.tick(k.high("q")), params=[k.in_("p"), k.out("q")], bind={"p": 7, "q": 9})
        config = pipeline.build(unit).config
        self.assertEqual((config.icr, config.ocr), (ICR_ZERO, OCR_ZERO))
        self.assertEqual((config.icr_value, config.ocr_value), (0, 0))

    def test_the_type_of_an_input_channel_gives_the_fields_of_icr(self):
        on = {"IFIFO": 1, "IAUTO": 1}
        cases = [
            (k.shift_in(right=True, push_every=32), {**on, "IRSH": 1}),
            (k.shift_in(right=False, push_every=32), on),
            (k.shift_in(right=False, push_every=8), {**on, "ILIMIT": 8}),
            (k.shift_in(right=True, push_every=24, block=True), {**on, "IRSH": 1, "IBLOCK": 1, "ILIMIT": 24}),
            (k.shift_in(right=True, push_every=8, extra_shift=24), {**on, "IRSH": 1, "ISHIFT": 24, "ILIMIT": 8}),
            (k.shift_in(right=True, push_every=31), {**on, "IRSH": 1, "ILIMIT": 31}),
        ]
        for channel, fields in cases:
            config = sampler(channel).config
            self.assertEqual(config.icr, {**ICR_ZERO, **fields}, channel)
            self.assertEqual(config.ocr, OCR_ZERO, channel)

    def test_the_type_of_an_output_channel_gives_the_fields_of_ocr(self):
        on = {"OFIFO": 1, "OAUTO": 1}
        cases = [
            (k.shift_out(right=True, pop_every=32), {**on, "ORSH": 1}),
            (k.shift_out(right=False, pop_every=16), {**on, "OLIMIT": 16}),
            (k.shift_out(right=False, pop_every=4, block=True, extra_shift=28),
             {**on, "OBLOCK": 1, "OSHIFT": 28, "OLIMIT": 4}),
        ]
        for channel, fields in cases:
            config = emitter(channel).config
            self.assertEqual(config.ocr, {**OCR_ZERO, **fields}, channel)
            self.assertEqual(config.icr, ICR_ZERO, channel)

    def test_a_channel_the_proc_does_not_shift_through_is_still_configured(self):
        # an input channel pushes by itself only once a sample has counted to the threshold (P21), so IAUTO
        # is harmless to a proc that writes `rx.fifo` only
        unit = k.unit(k.wait(ir.FifoFlag("rx", ir.Flag.FULL), 1), k.idle(1), params=[k.shift_in(push_every=16)])
        self.assertEqual(pipeline.build(unit).config.icr, {**ICR_ZERO, "IFIFO": 1, "IAUTO": 1, "IRSH": 1, "ILIMIT": 16})

    def test_an_output_channel_pops_by_itself_only_when_the_proc_emits(self):
        # P20: the automatic pop takes a word into X whenever no bit is left, so a proc that reads `tx.fifo`
        # itself has it off
        reads = k.unit(k.reg("a", Reg.A), k.wait(ir.FifoFlag("tx", ir.Flag.EMPTY), 0),
                       k.tick(k.update("a", ir.Fifo("tx"), Op.ADD, 0)), params=[k.shift_out(pop_every=16)])
        self.assertEqual(pipeline.build(reads).config.ocr, {**OCR_ZERO, "OFIFO": 1, "ORSH": 1, "OLIMIT": 16})
        waits = k.unit(k.wait(ir.FifoFlag("tx", ir.Flag.FULL), 1), k.idle(1), params=[k.shift_out()])
        self.assertEqual(pipeline.build(waits).config.ocr, {**OCR_ZERO, "OFIFO": 1, "ORSH": 1})

    def test_a_proc_that_emits_and_reads_the_fifo_of_one_channel_is_refused(self):
        unit = k.unit(k.reg("a", Reg.A), k.tick(k.emit("q", loc=k.at(3, 5))),
                      k.tick(k.update("a", ir.Fifo("tx"), Op.ADD, 0, k.at(4, 9))),
                      params=[k.out("q", 8), k.shift_out()])
        found = refusal(unit)
        self.assertEqual((found.code, found.loc, found.notes[0].loc), ("E0504", k.at(4, 9), k.at(3, 5)))
        self.assertIn("automatic pop", found.message)
        # a proc has one output channel, so the hint cannot send the reads to another channel of it
        self.assertEqual(found.hint, "take the words of `tx` with emit() only, or split the proc in two, instanced "
                                     "on two cores: one that reads its words through `.fifo` and one that emits; "
                                     "each core has an OFIFO of its own")


class BaseTest(unittest.TestCase):
    """IBASE and OBASE: the channel of pin 0 of the group that is shifted."""

    def test_the_base_is_the_first_channel_of_the_group_sampled(self):
        for first in (0, 3, 8, 15):
            image = sampler(k.shift_in(), first=first)
            self.assertEqual(image.config.icr["IBASE"], first)
            self.assertEqual(image.instructions[0], isa.Io(Shift(ShiftDir.PULL, 8)))
        # CH14, CH15, CH0, CH1: the channels of a core go round
        self.assertEqual(sampler(k.shift_in(), width=4, first=14).config.icr["IBASE"], 14)

    def test_the_other_inputs_are_numbered_from_the_base(self):
        unit = k.unit(
            k.wait("vsync", 1), k.tick(k.sample()), k.if_(k.level("hsync", 0), [k.tick()]), k.wait("late", 0),
            params=[k.in_("d", 8), k.in_("vsync"), k.in_("hsync"), k.in_("late"), k.shift_in()],
            bind={"d": range(4, 12), "vsync": 2, "hsync": 12, "late": 3})
        image = pipeline.build(unit)
        self.assertEqual(image.config.icr["IBASE"], 4)
        self.assertEqual(list(image.instructions), [
            isa.Wait(WaitSrc.IN14, 1, 0),
            isa.Io(Shift(ShiftDir.PULL, 8)),
            isa.Jmp(Rel(2), 8, Cond.EQCH, Reg.ALL1),
            isa.Wait(WaitSrc.TRIG0, 0, 0),
            isa.Wait(WaitSrc.IN15, 0, 0),
        ])

    def test_the_base_of_the_outputs_and_the_single_pins(self):
        unit = k.unit(
            k.tick(k.emit(), k.low("cs")), k.tick(k.high("cs"), k.toggle("q", 3)),
            params=[k.out("q", 4), k.out("cs"), k.shift_out()], bind={"q": range(8, 12), "cs": 3})
        image = pipeline.build(unit)
        self.assertEqual(image.config.ocr["OBASE"], 8)
        self.assertEqual(image.config.icr, ICR_ZERO)
        self.assertEqual(list(image.instructions), [
            isa.Io(Shift(ShiftDir.PUSH, 4), Out(11, OutAct.L)),
            isa.Io(om=Out(11, OutAct.H), on=Out(3, OutAct.R)),
        ])

    def test_inputs_and_outputs_have_a_base_each(self):
        unit = k.unit(k.tick(k.sample()), k.tick(k.emit()),
                      params=[k.in_("d", 2), k.out("q", 2), k.shift_in(), k.shift_out()],
                      bind={"d": (5, 6), "q": (12, 13)})
        config = pipeline.build(unit).config
        self.assertEqual((config.icr["IBASE"], config.ocr["OBASE"]), (5, 12))

    def test_a_group_that_is_shifted_has_to_follow_from_its_first_channel(self):
        for channels in ((0, 1, 2, 4), (3, 2, 1, 0), (4, 5, 6, 8), (14, 15, 1, 2)):
            unit = k.unit(k.tick(k.sample(loc=k.at(6))), params=[k.in_("d", 4), k.shift_in(push_every=4)],
                          bind={"d": channels})
            found = refusal(unit)
            self.assertEqual(found.code, "E0501", channels)
            self.assertEqual([note.loc.line for note in found.notes], [6])
        unit = k.unit(k.tick(k.emit()), k.idle(1), params=[k.out("q", 2), k.shift_out()], bind={"q": (7, 9)})
        self.assertEqual(refusal(unit).code, "E0501")

    def test_groups_shifted_through_one_path_start_at_one_channel(self):
        params = [k.out("q", 4), k.out("r", 4), k.shift_out()]
        body = (k.tick(k.emit("q", loc=k.at(3))), k.tick(k.emit("r", loc=k.at(4))))
        found = refusal(k.unit(*body, params=params, bind={"q": range(4), "r": range(4, 8)}))
        self.assertEqual(found.code, "E0501")
        self.assertEqual([note.loc.line for note in found.notes], [3, 4])
        self.assertIn("OBASE", found.message)
        image = pipeline.build(k.unit(*body, params=params, bind={"q": range(6, 10), "r": range(6, 10)}))
        self.assertEqual(image.config.ocr["OBASE"], 6)
        self.assertEqual(list(image.instructions), [isa.Io(Shift(ShiftDir.PUSH, 4)), isa.Io(Shift(ShiftDir.PUSH, 4))])

    def test_pins_that_are_not_shifted_can_be_anywhere(self):
        unit = k.unit(k.wait(ir.PinRef("d", 3), 1), k.tick(k.high("q", 1)), params=[k.in_("d", 4), k.out("q", 2)],
                      bind={"d": (9, 2, 15, 6), "q": (13, 1)})
        image = pipeline.build(unit)
        self.assertEqual(list(image.instructions), [isa.Wait(WaitSrc.IN6, 1, 0), isa.Io(om=Out(1, OutAct.H))])


class FifoWordTest(unittest.TestCase):
    """Where the samples of a complete window lie in the FIFO word."""

    def test_right_shift_of_8_bits(self):
        # IN[j] enters at Y[31 - j] and each later sample moves it down by 8: the oldest sample is lowest
        full = fifo.window(right=True, bits=8, threshold=32, extra_shift=0)
        self.assertEqual((full.samples, full.bits, full.mask), (4, 8, 0xFFFFFFFF))
        self.assertEqual(full.positions[0], (7, 6, 5, 4, 3, 2, 1, 0))
        self.assertEqual(full.positions[3], (31, 30, 29, 28, 27, 26, 25, 24))
        self.assertEqual([full.lsb(sample) for sample in range(4)], [0, 8, 16, 24])
        one = fifo.window(right=True, bits=8, threshold=8, extra_shift=0)
        self.assertEqual((one.samples, one.mask, one.positions), (1, 0xFF000000, ((31, 30, 29, 28, 27, 26, 25, 24),)))
        moved = fifo.window(right=True, bits=8, threshold=8, extra_shift=24)
        self.assertEqual((moved.samples, moved.mask, moved.positions), (1, 0x000000FF, ((7, 6, 5, 4, 3, 2, 1, 0),)))

    def test_left_shift_of_8_bits(self):
        # IN[j] enters at Y[j] and each later sample moves it up by 8: the oldest sample is highest
        full = fifo.window(right=False, bits=8, threshold=32, extra_shift=0)
        self.assertEqual((full.samples, full.mask), (4, 0xFFFFFFFF))
        self.assertEqual(full.positions[0], (24, 25, 26, 27, 28, 29, 30, 31))
        self.assertEqual(full.positions[3], (0, 1, 2, 3, 4, 5, 6, 7))
        self.assertEqual([full.lsb(sample) for sample in range(4)], [24, 16, 8, 0])
        one = fifo.window(right=False, bits=8, threshold=8, extra_shift=0)
        self.assertEqual((one.mask, one.positions), (0x000000FF, ((0, 1, 2, 3, 4, 5, 6, 7),)))
        moved = fifo.window(right=False, bits=8, threshold=8, extra_shift=24)
        self.assertEqual((moved.mask, moved.positions), (0xFF000000, ((24, 25, 26, 27, 28, 29, 30, 31),)))

    def test_a_window_is_as_many_samples_as_reach_the_threshold(self):
        # 3 samples of 8 bits count 24, the first count that is not below 20
        window = fifo.window(right=True, bits=8, threshold=20, extra_shift=0)
        self.assertEqual((window.samples, window.mask), (3, 0xFFFFFF00))
        window = fifo.window(right=False, bits=3, threshold=7, extra_shift=2)
        self.assertEqual((window.samples, window.mask), (3, 0x1FF << 2))
        self.assertEqual(window.positions, ((8, 9, 10), (5, 6, 7), (2, 3, 4)))
        window = fifo.window(right=True, bits=1, threshold=32, extra_shift=0)
        self.assertEqual((window.samples, window.positions[0], window.positions[31]), (32, (0,), (31,)))
        window = fifo.window(right=True, bits=16, threshold=32, extra_shift=0)
        self.assertEqual((window.samples, window.positions[1][0], window.positions[1][15]), (2, 31, 16))

    def test_sample_bits_that_never_reach_the_word(self):
        # 7 samples of 5 bits are 35 bits: the 3 lowest of the oldest sample have left Y
        with self.assertRaises(fifo.BitsLost) as raised:
            fifo.window(right=True, bits=5, threshold=32, extra_shift=0)
        self.assertEqual((raised.exception.samples, raised.exception.bits), (7, 5))
        self.assertEqual(raised.exception.lost, ((0, 2), (0, 3), (0, 4)))
        with self.assertRaises(fifo.BitsLost) as raised:
            fifo.window(right=False, bits=5, threshold=32, extra_shift=0)
        self.assertEqual(raised.exception.lost, ((0, 2), (0, 3), (0, 4)))
        # the extra shift moves 8 of the 32 sample bits out
        with self.assertRaises(fifo.BitsLost) as raised:
            fifo.window(right=True, bits=8, threshold=32, extra_shift=8)
        self.assertEqual(raised.exception.lost, tuple((0, pin) for pin in range(8)))
        with self.assertRaises(fifo.BitsLost):
            fifo.window(right=False, bits=8, threshold=8, extra_shift=25)
        fifo.window(right=True, bits=8, threshold=24, extra_shift=8)

    def test_the_layout_of_a_proc(self):
        dvp = pipeline.build(ptmc_corpus.dvp()).fifo
        self.assertEqual((dvp.channel, dvp.window.samples, dvp.window.mask), ("rx", 4, 0xFFFFFFFF))
        self.assertEqual([(loc.file, loc.line, loc.col) for loc in dvp.clears], [("cam.ptm", 16, 9)])
        sample = sampler(k.shift_in(push_every=8)).fifo
        self.assertEqual((sample.window.samples, sample.window.mask, sample.clears), (1, 0xFF000000, ()))
        self.assertEqual(sampler(k.shift_in(push_every=8, extra_shift=24)).fifo.window.mask, 0x000000FF)
        self.assertEqual(sampler(k.shift_in(right=False, push_every=16)).fifo.window.mask, 0x0000FFFF)
        clears = k.unit(k.tick(k.clear(loc=k.at(2))), k.tick(k.sample()), k.loop(k.tick(k.clear(loc=k.at(5)))),
                        params=[k.in_("d", 8), k.shift_in()])
        self.assertEqual([loc.line for loc in pipeline.build(clears).fifo.clears], [2, 5])

    def test_a_proc_that_samples_nothing_has_no_layout(self):
        self.assertIsNone(pipeline.build(k.unit(k.tick())).fifo)
        self.assertIsNone(emitter(k.shift_out()).fifo)
        waits = k.unit(k.tick(k.clear()), k.idle(1), params=[k.in_("d", 8), k.shift_in()])
        self.assertIsNone(pipeline.build(waits).fifo)

    def test_a_channel_whose_sample_bits_are_lost_is_an_error(self):
        unit = k.unit(k.tick(k.sample(loc=k.at(4))), params=[k.in_("d", 5), k.shift_in(push_every=32, loc=k.at(2))])
        found = refusal(unit)
        self.assertEqual((found.code, found.loc.line), ("E0502", 2))
        self.assertIn("7 samples of 5 bits", found.message)
        self.assertIn("3 of those 35 bits", found.message)
        self.assertEqual([note.loc.line for note in found.notes], [4])
        pipeline.build(k.unit(k.tick(k.sample()), params=[k.in_("d", 5), k.shift_in(push_every=30)]))
        lost = k.unit(k.tick(k.sample()), params=[k.in_("d", 8), k.shift_in(push_every=32, extra_shift=1)])
        self.assertEqual(refusal(lost).code, "E0502")

    def test_samples_of_two_widths_have_no_layout(self):
        params = [k.in_("d", 8), k.in_("low", 4), k.in_("again", 8), k.shift_in()]
        mixed = k.unit(k.tick(k.sample("d", loc=k.at(3))), k.tick(k.sample("low", loc=k.at(4))), params=params,
                       bind={"d": range(8), "low": range(4), "again": range(8)})
        found = refusal(mixed)
        self.assertEqual((found.code, found.loc.line), ("E0503", 4))
        self.assertEqual([note.loc.line for note in found.notes], [3])
        same = k.unit(k.tick(k.sample("d")), k.tick(k.sample("again")), params=params,
                      bind={"d": range(8), "low": range(4), "again": range(8)})
        self.assertEqual(pipeline.build(same).fifo.window.samples, 4)

    def test_emits_of_a_width_that_divides_the_pop(self):
        def emits(*widths: int, pop_every: int = 32) -> ir.Unit:
            groups = [k.out(f"q{number}", width) for number, width in enumerate(widths)]
            return k.unit(*[k.tick(k.emit(group.name, loc=k.at(3 + number))) for number, group in enumerate(groups)],
                          params=[*groups, k.shift_out(pop_every=pop_every, block=True, loc=k.at(2))],
                          bind={group.name: range(group.width) for group in groups})

        self.assertEqual(pipeline.build(emits(3, pop_every=24)).config.ocr["OLIMIT"], 24)
        pipeline.build(emits(4, 4, pop_every=8))
        found = refusal(emits(3, pop_every=8))
        self.assertEqual((found.code, found.loc.line, [note.loc.line for note in found.notes]), ("E0505", 2, [3]))
        self.assertEqual(found.message, "`tx` pops a word every 8 bits, and an emit shifts 3: 8 is no multiple of 3, "
                                        "so an emit finds 2 bits left in X")
        self.assertEqual(found.hint, "declare `tx` with a pop_every that is a multiple of 3, such as 6")
        self.assertEqual(refusal(emits(5, pop_every=4)).hint,
                         "declare `tx` with a pop_every that is a multiple of 5, such as 5")
        mixed = refusal(emits(4, 2, pop_every=8))
        self.assertEqual((mixed.code, mixed.loc.line, [note.loc.line for note in mixed.notes]), ("E0505", 2, [3, 4]))
        self.assertIn("shifts out 4 bits at one emit and 2 at another", mixed.message)
        # a proc that reads the FIFO of the channel and never emits runs with OAUTO = 0: no width to divide
        reads = k.unit(k.reg("a", Reg.A), k.tick(k.update("a", ir.Fifo("tx"), Op.ADD, 0)),
                       params=[k.shift_out(pop_every=7)])
        self.assertEqual(pipeline.build(reads).config.ocr["OAUTO"], 0)

    def test_no_accepted_output_channel_shifts_more_bits_than_are_left(self):
        # every width and pop: an accepted channel, fed words, never reaches U5; a refused one does
        for bits in range(1, 17):
            for every in range(1, 33):
                right, extra = (bits + every) % 2 == 0, (0, 1, 8, 31)[(bits * every) % 4]
                unit = k.unit(k.loop(k.tick(k.emit("q")), k.idle(1)),
                              params=[k.out("q", bits), k.shift_out(right=right, pop_every=every, block=True,
                                                                    extra_shift=extra)])
                full = EntryState(ofifo=tuple(range(1, 9)))
                with self.subTest(bits=bits, every=every):
                    try:
                        image = pipeline.build(unit)
                    except PtmcError as refused:
                        self.assertEqual((refused.codes, every % bits != 0), (("E0505",), True))
                        image = layout.lay_out(unit)
                        self.assertEqual(getattr(k.run(image, 160, full).outcome, "item", None), "U5")
                        continue
                    self.assertEqual(every % bits, 0)
                    result = k.run(image, 160, full)
                    self.assertGreaterEqual(sum(obs.ofifo_popped is not None for obs in result.trace), 2)
                    self.assertEqual(type(result.outcome).__name__, "Unfinished")

    def test_the_machine_puts_each_sample_where_the_layout_says(self):
        rng = random.Random(0x50544D33)
        channels = [
            k.shift_in(right=True, push_every=32), k.shift_in(right=True, push_every=8),
            k.shift_in(right=True, push_every=8, extra_shift=24), k.shift_in(right=True, push_every=20),
            k.shift_in(right=False, push_every=32), k.shift_in(right=False, push_every=8),
            k.shift_in(right=False, push_every=8, extra_shift=24),
            k.shift_in(right=False, push_every=16, extra_shift=5),
        ]
        for channel in channels:
            for width, first in ((8, 0), (8, 5), (4, 14), (1, 9)):
                window = fifo.window(channel.right, width, channel.push_every, channel.extra_shift)
                image = sampler(channel, width, first, forever=True)
                self.assertEqual(image.fifo.window, window)
                levels = [rng.getrandbits(16) for _ in range(window.samples)]
                # a sample in every even tick, for one window; Y holds something else before the first
                result = k.run(image, limit=2 * window.samples, entry=EntryState(y=rng.getrandbits(32)),
                               pins=lambda tick: levels[tick // 2])
                pushed = [obs.ififo_pushed for obs in result.trace if obs.ififo_pushed is not None]
                self.assertEqual(len(pushed), 1, (channel, width))
                for sample, mask in enumerate(levels):
                    for pin in range(width):
                        expected = (mask >> ((first + pin) % 16)) & 1
                        got = (pushed[0] >> window.positions[sample][pin]) & 1
                        self.assertEqual(got, expected, (channel, width, first, sample, pin))

    def test_the_dvp_words_come_apart_as_the_layout_says(self):
        # drv_dcmi.c samples D7..D0 on CH0..CH7: 0x44332211 holds the bytes 11 22 33 44, the oldest lowest
        window = pipeline.build(ptmc_corpus.dvp()).fifo.window
        word = 0x44332211
        samples: List[int] = [(word >> window.lsb(sample)) & 0xFF for sample in range(window.samples)]
        self.assertEqual(samples, [0x11, 0x22, 0x33, 0x44])
        # pin 0 of the group is D7
        self.assertEqual([(word >> window.positions[1][pin]) & 1 for pin in range(8)], [0, 0, 1, 0, 0, 0, 1, 0])


if __name__ == "__main__":
    unittest.main()
