# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Reject corrupted images and compare source and instruction traces in TCM and RAM."""

from __future__ import annotations

import dataclasses
import os
import random
import sys
import unittest
from typing import List
from typing import Sequence
from unittest import mock

import ptmc_corpus
import ptmc_generate
import ptmc_kernel as k
import ptmc_programs
import ptmc_sources

sys.path.insert(0, os.path.join(ptmc_sources.ROOT, "tools"))

from ptmc import pipeline  # noqa: E402
from ptmc.backend import layout  # noqa: E402
from ptmc.backend.config import Config  # noqa: E402
from ptmc.backend.layout import Image  # noqa: E402
from ptmc.diag import InternalError  # noqa: E402
from ptmc.diag import TranslationError  # noqa: E402
from ptmc.kernel import interp as source_interp  # noqa: E402
from ptmc.kernel import ir  # noqa: E402
from ptmc.kernel import rules  # noqa: E402
from ptmc.kernel.timing import Span  # noqa: E402
from ptmc.kernel.rules import Role  # noqa: E402
from ptmc.machine import isa  # noqa: E402
from ptmc.machine import step  # noqa: E402
from ptmc.machine.chips import sf32lb57x as chip  # noqa: E402
from ptmc.machine.env import Faulted  # noqa: E402
from ptmc.machine.env import ScriptedEnv  # noqa: E402
from ptmc.machine.isa import Cond  # noqa: E402
from ptmc.machine.isa import Reg  # noqa: E402
from ptmc.machine.params import Params  # noqa: E402
from ptmc.machine.state import EntryState  # noqa: E402
from ptmc.verify import configuration  # noqa: E402
from ptmc.verify import dynamic  # noqa: E402
from ptmc.verify import record  # noqa: E402
from ptmc.verify import structure  # noqa: E402

SEED = 20261204
PROGRAMS = 24
#: Generated programs in RAM.
RAM_PROGRAMS = 16
WINDOW = chip.TCM_WORDS_PER_CORE
#: The answers to the open points the property tests also run under.
OTHER = Params(jmp_not_taken_cycles=2, wait_cycles=2, wrap_cycles=1, dec_when_not_taken=False)

_REGISTERS = {"ccr": chip.CCR, "icr": chip.ICR, "ocr": chip.OCR}


def _corpus(name: str) -> ir.Unit:
    return next(program.unit for program in ptmc_corpus.CORPUS if program.name == name)


def serial() -> ir.Unit:
    """Bits out through an output shift channel, with a select pin and a clock pin, on core 1."""
    return k.unit(
        k.reg("n", Reg.B, pub=True), k.tick(k.assign("n", 3)),
        k.loop(k.tick(k.emit("q", "tx")), k.tick(k.high("cs")), k.tick(k.low("cs"), k.toggle("sck")),
               while_=k.compare("n", Cond.NEQDEC)),
        params=[k.out("q", 2), k.out("cs"), k.out("sck"),
                k.shift_out("tx", right=False, pop_every=8, block=True, extra_shift=4)],
        bind={"q": (5, 6), "cs": 2, "sck": 9}, core=1)


def with_config(image: Image, **fields: int) -> Image:
    """``image`` with configuration fields changed, by the name the chip gives them."""
    registers = {name: dict(getattr(image.config, name)) for name in _REGISTERS}
    for field, value in fields.items():
        register = next(name for name, table in _REGISTERS.items() if field in table)
        registers[register][field] = value
    return dataclasses.replace(image, config=Config(**registers))


def with_words(image: Image, words: Sequence[int]) -> Image:
    """``image`` with other words, and the instructions they decode to."""
    return dataclasses.replace(image, words=tuple(words), instructions=tuple(isa.decode(word) for word in words))


def with_instruction(image: Image, address: int, ins: isa.Instruction) -> Image:
    words = list(image.words)
    words[address] = isa.encode(ins)
    return with_words(image, words)


def verify(image: Image, unit: ir.Unit, params: Params = Params()) -> structure.Correspondence:
    """The three checks a build makes by default."""
    correspondence = structure.check(image, unit, params)
    record.check(image, unit, correspondence)
    configuration.check(image, unit, correspondence)
    return correspondence


class _Checks(unittest.TestCase):
    def refused(self, check: str, item: str, image: Image, unit: ir.Unit, params: Params = Params(),
                correspondence: structure.Correspondence = None) -> TranslationError:
        """``image`` is refused by ``check`` for ``item``; the configuration check alone when ``correspondence``."""
        with self.assertRaises(TranslationError) as raised:
            if correspondence is not None:
                configuration.check(image, unit, correspondence)
            else:
                verify(image, unit, params)
        self.assertEqual((raised.exception.check, raised.exception.item), (check, item), str(raised.exception))
        self.assertIsInstance(raised.exception, InternalError)
        return raised.exception


class DesignTamperTest(_Checks):
    """The configuration and dynamic checks must both detect a changed DVP field."""

    def setUp(self):
        self.unit = ptmc_corpus.dvp()
        self.image = pipeline.build(self.unit)

    def test_each_of_the_four_fields_is_refused_by_the_configuration_check(self):
        for field, value in (("IBASE", 1), ("IRSH", 0), ("END1", 1), ("IAUTO", 0)):
            with self.subTest(field=field):
                tampered = with_config(self.image, **{field: value})
                self.assertEqual(tampered.words, self.image.words)
                found = self.refused("configuration", field, tampered, self.unit)
                self.assertEqual((found.expected, found.actual), (self.image.config.icr.get(
                    field, self.image.config.ccr.get(field)), value))

    def test_the_dynamic_check_sees_each_of_them_too(self):
        # A camera that sends two frames: the generated scenarios rarely hold VSYNC low over the four
        # samples of a word, now that the clear at the start of a frame clears the count (P12)
        camera = ptmc_programs.dvp_pins(ptmc_programs.dvp_slots((0x11, 0x22, 0x33, 0x44), (0xA1, 0xA2, 0xA3, 0xA4)))
        scenario = dynamic.Scenario("two frames", EntryState(), ScriptedEnv(pins=camera), 17 * ptmc_programs.DVP_PERIOD)
        correspondence = structure.check(self.image, self.unit)
        dynamic.compare(self.image, self.unit, correspondence, scenario)
        for field, value in (("IBASE", 1), ("IRSH", 0), ("END1", 1), ("IAUTO", 0)):
            with self.subTest(field=field):
                with self.assertRaises(TranslationError) as raised:
                    dynamic.compare(with_config(self.image, **{field: value}), self.unit, correspondence, scenario)
                self.assertEqual(raised.exception.check, "dynamic")


class ConfigurationTest(_Checks):
    """Every field, every pin operand, the FIFO word layout and the exports."""

    def images(self) -> List[ir.Unit]:
        return [ptmc_corpus.dvp(), _corpus("sample"), _corpus("counting loop"), _corpus("document counting"), serial()]

    def test_oauto_follows_the_emits_of_the_proc(self):
        # P20: a proc that takes the words of its output channel with a SET runs with OAUTO = 0, and one
        # that emits with OAUTO = 1; the image with the other value is refused
        reads = k.unit(k.reg("a", Reg.A), k.wait(ir.FifoFlag("tx", ir.Flag.EMPTY), 0),
                       k.tick(k.update("a", ir.Fifo("tx"), isa.Op.ADD, 0)), params=[k.shift_out()])
        emits = k.unit(k.tick(k.emit("q")), params=[k.out("q", 8), k.shift_out()])
        for unit, held in ((reads, 0), (emits, 1)):
            with self.subTest(oauto=held):
                image = pipeline.build(unit)
                self.assertEqual(image.config.ocr["OAUTO"], held)
                found = self.refused("configuration", "OAUTO", with_config(image, OAUTO=1 - held), unit)
                self.assertEqual((found.expected, found.actual), (held, 1 - held))

    def test_no_field_goes_unchecked(self):
        for unit in self.images():
            image = pipeline.build(unit)
            correspondence = structure.check(image, unit)
            for register, table in _REGISTERS.items():
                for field, bits in table.items():
                    held = getattr(image.config, register).get(field, 0)
                    with self.subTest(proc=unit.proc.name, field=field):
                        tampered = with_config(image, **{field: (held + 1) % (1 << bits.width)})
                        self.refused("configuration", field, tampered, unit, correspondence=correspondence)

    def test_a_bit_outside_the_fields(self):
        unit = _corpus("sample")
        image = pipeline.build(unit)
        # ICR bits 4..7 belong to no field
        self.assertFalse(sum(bits.mask for bits in chip.ICR.values()) & 0x10)
        stray = mock.Mock(ccr=image.config.ccr, icr=image.config.icr, ocr=image.config.ocr,
                          ccr_value=image.config.ccr_value, icr_value=image.config.icr_value | 0x10,
                          ocr_value=image.config.ocr_value)
        self.refused("configuration", "ICR", dataclasses.replace(image, config=stray), unit,
                     correspondence=structure.check(image, unit))

    def test_an_input_pin_operand(self):
        # address 4 of the DVP image waits for the pixel clock, CH8 = IN8 with IBASE 0
        unit = ptmc_corpus.dvp()
        image = pipeline.build(unit)
        self.assertEqual(image.instructions[4], isa.Wait(isa.WaitSrc.IN8, 1, 0))
        found = self.refused("configuration", "pin", with_instruction(image, 4, isa.Wait(isa.WaitSrc.IN9, 1, 0)),
                             unit)
        self.assertEqual((found.where, found.expected), ("address 4, src", "CH8"))
        # the JMP of `if hsync == 0 { continue }` tests CH9
        self.assertEqual(image.instructions[6].rn, 9)
        moved = with_instruction(image, 6, dataclasses.replace(image.instructions[6], rn=10))
        self.assertEqual(self.refused("configuration", "pin", moved, unit).where, "address 6, rn")

    def test_the_bits_shifted_in(self):
        # every bit of the shift is numbered from IBASE, the channel of pin 0 of the sampled group
        unit = _corpus("sample")
        moved = ir.Unit(unit.proc, dataclasses.replace(unit.instance, pins=(("d", tuple(range(3, 11))),)))
        image = pipeline.build(moved)
        self.assertEqual(image.config.icr["IBASE"], 3)
        correspondence = verify(image, moved)
        self.assertEqual([(use.operand, use.number, use.channel) for use in correspondence.pins],
                         [(f"shift bit {bit}", bit, 3 + bit) for bit in range(8)])
        pins = (dataclasses.replace(correspondence.pins[0], channel=2),) + correspondence.pins[1:]
        found = self.refused("configuration", "pin", image, moved,
                             correspondence=dataclasses.replace(correspondence, pins=pins))
        self.assertEqual((found.where, found.expected, found.actual), ("address 0, shift bit 0", "CH2", "CH3 (IN0)"))

    def test_an_output_pin_operand(self):
        unit = serial()
        image = pipeline.build(unit)
        # OBASE 5: cs, CH2, is OUT13
        self.assertEqual(image.config.ocr["OBASE"], 5)
        self.assertEqual(image.instructions[2].om, isa.Out(13, isa.OutAct.H))
        moved = with_instruction(image, 2, dataclasses.replace(image.instructions[2], om=isa.Out(12, isa.OutAct.H)))
        self.assertEqual(self.refused("configuration", "pin", moved, unit).where, "address 2, om")

    def test_the_exported_fifo_layout(self):
        unit = _corpus("sample")
        image = pipeline.build(unit)
        self.assertEqual(image.fifo.window.mask, 0xFF000000)
        wrong = dataclasses.replace(image.fifo.window, positions=(tuple(range(16, 24)),))
        self.refused("configuration", "fifo", dataclasses.replace(image, fifo=dataclasses.replace(
            image.fifo, window=wrong)), unit)
        self.refused("configuration", "fifo", dataclasses.replace(image, fifo=dataclasses.replace(
            image.fifo, clears=(k.HERE,))), unit)
        self.refused("configuration", "fifo", dataclasses.replace(image, fifo=None), unit)
        plain = _corpus("counting loop")
        self.refused("configuration", "fifo", dataclasses.replace(pipeline.build(plain), fifo=image.fifo), plain)

    def test_the_words_the_machine_pushes_against_the_layout_of_the_channel_type(self):
        # the channel type puts the samples elsewhere than the machine, configured with the ICR of the image
        unit = _corpus("sample")
        image = pipeline.build(unit)
        correspondence = structure.check(image, unit)
        right = image.fifo.window
        moved = dataclasses.replace(right, positions=(tuple(range(16, 24)),))
        with mock.patch.object(configuration.fifo, "window", lambda *args: moved):
            found = self.refused("configuration", "fifo", image, unit, correspondence=correspondence)
        self.assertEqual((found.where, found.expected, found.actual), ("the IFIFO words of the image", moved, right))

    def test_a_layout_exported_for_another_channel_type(self):
        # the fields agree with the declared type; the exported layout is the one of the image
        unit = _corpus("sample")
        image = pipeline.build(unit)
        param = unit.proc.params[1]
        for changed in (dict(right=False), dict(push_every=16), dict(extra_shift=8)):
            with self.subTest(**changed):
                other = dataclasses.replace(param, **changed)
                declared = ir.Unit(dataclasses.replace(unit.proc, params=(unit.proc.params[0], other)), unit.instance)
                rebuilt = pipeline.build(declared)
                # the fields of the declared type, the words and the exported layout of the image
                image_like = dataclasses.replace(image, config=rebuilt.config)
                found = self.refused("configuration", "fifo", image_like, declared,
                                     correspondence=structure.check(image, unit))
                self.assertEqual(found.where, "the exported layout")

    def test_shifts_out_that_do_not_divide_the_pop(self):
        # the kernel refuses both (E0505); laid out regardless, the image is a defect the check names
        for widths, every in (((3,), 8), ((4, 2), 8)):
            groups = [k.out(f"q{number}", width) for number, width in enumerate(widths)]
            unit = k.unit(*[k.tick(k.emit(group.name)) for group in groups],
                          params=[*groups, k.shift_out(pop_every=every, block=True)],
                          bind={group.name: range(group.width) for group in groups})
            with self.subTest(widths=widths):
                found = self.refused("configuration", "fifo", layout.lay_out(unit), unit)
                self.assertEqual((found.where, found.actual), ("the shifts out of the image", sorted(set(widths))))

    def test_the_exported_registers_and_the_instance(self):
        unit = _corpus("counting loop")
        image = pipeline.build(unit)
        self.assertEqual(image.pub, (("x", Reg.X),))
        self.refused("configuration", "pub", dataclasses.replace(image, pub=(("x", Reg.Y),)), unit)
        self.refused("configuration", "pub", dataclasses.replace(image, pub=()), unit)
        self.refused("configuration", "instance", dataclasses.replace(image, core=1), unit)
        self.refused("configuration", "instance", dataclasses.replace(image, name="other"), unit)


class StructureTest(_Checks):
    """The words against the statements, and the table from an address to its source operation."""

    def setUp(self):
        self.unit = ptmc_corpus.dvp()
        self.image = pipeline.build(self.unit)

    def test_the_table_from_an_address_to_its_source_operation(self):
        correspondence = verify(self.image, self.unit)
        self.assertEqual(correspondence.operations, tuple((origin.path, origin.role) for origin in self.image.origins))
        self.assertEqual(correspondence.operations[5:9], (
            ((1, 0, 3, 0, 2), Role.TEST), ((1, 0, 3, 0, 3), Role.TEST), ((1, 0, 3, 0, 5), Role.STEP),
            ((1, 0, 3), Role.BACK)))
        counting = _corpus("counting loop")
        self.assertEqual(verify(pipeline.build(counting), counting).operations[2:], (
            ((3,), Role.WHILE), ((), Role.END)))

    def test_a_jump_offset_one_off(self):
        for address, ins in enumerate(self.image.instructions):
            if not isinstance(ins, isa.Jmp):
                continue
            for delta in (-1, 1):
                with self.subTest(address=address, delta=delta):
                    moved = dataclasses.replace(ins, tgt=isa.Rel(ins.tgt.off + delta))
                    with self.assertRaises(TranslationError) as raised:
                        verify(with_instruction(self.image, address, moved), self.unit)
                    self.assertEqual(raised.exception.check, "structure")

    def test_two_instructions_exchanged(self):
        for address in range(len(self.image.words) - 1):
            words = list(self.image.words)
            words[address], words[address + 1] = words[address + 1], words[address]
            with self.subTest(address=address):
                with self.assertRaises(TranslationError) as raised:
                    verify(with_words(self.image, words), self.unit)
                # the channel an instruction names is the configuration check's: two waits that differ in it
                # only are told apart there
                found = raised.exception
                self.assertIn((found.check, found.item if found.check == "configuration" else "any"),
                              (("structure", "any"), ("configuration", "pin")))

    def test_a_word_more_or_less(self):
        self.refused("structure", "words", with_words(self.image, self.image.words[:-1]), self.unit)
        jump = isa.encode(isa.Jmp(isa.Rel(0), Reg.ZERO, Cond.EQ, Reg.ZERO))
        self.refused("structure", "words", with_words(self.image, self.image.words + (jump,)), self.unit)

    def test_a_word_no_statement_reaches(self):
        # the tick after the break: the rules refuse the unit, the layout still places the word
        unit = k.unit(k.reg("x", Reg.X), k.loop(k.tick(k.assign("x", 1)), k.brk(), k.tick(k.assign("x", 2))),
                      k.tick(k.assign("x", 3)))
        found = self.refused("structure", "words", layout.lay_out(unit), unit)
        self.assertEqual(found.where, "address 2")

    def test_a_pin_action_alone_is_the_io_that_pushes_0_bits(self):
        # IO_PULL0 shifts nothing either (iocnt 32, bit 5 of the word), but it is not the word of the layout
        unit = serial()
        image = pipeline.build(unit)
        ins = image.instructions[2]
        self.assertEqual((ins.iocnt, ins.om), (isa.NO_SHIFT, isa.Out(13, isa.OutAct.H)))
        pulled = with_instruction(image, 2, dataclasses.replace(ins, iocnt=isa.Shift(isa.ShiftDir.PULL, 0)))
        self.assertEqual(pulled.words[2], image.words[2] | 1 << 5)
        self.refused("structure", "step", pulled, unit)

    def test_an_end_marker_that_is_a_jump(self):
        counting = _corpus("counting loop")
        image = pipeline.build(counting)
        jump = isa.Jmp(isa.Rel(-3), Reg.ZERO, Cond.EQ, Reg.ZERO)
        self.refused("structure", "step", with_instruction(image, 3, jump), counting)

    def test_a_hold_that_differs(self):
        self.refused("structure", "step", with_instruction(self.image, 4, isa.Wait(isa.WaitSrc.IN8, 1, 1)), self.unit)
        self.refused("structure", "step", with_instruction(self.image, 7, dataclasses.replace(
            self.image.instructions[7], dly=1)), self.unit)

    def test_a_negated_predicate_with_the_successors_kept(self):
        # `if vsync == 1 { break }`: the JMP leaves the loop when the condition holds
        ins = self.image.instructions[5]
        self.assertEqual((ins.cond, ins.rm), (Cond.EQCH, Reg.ALL1))
        negated = dataclasses.replace(ins, rm=Reg.ZERO)
        self.refused("structure", "form", with_instruction(self.image, 5, negated), self.unit)
        self.refused("structure", "test", with_instruction(self.image, 5, dataclasses.replace(ins, cond=Cond.EQEVT)),
                     self.unit)

    def test_a_negated_predicate_with_the_successors_exchanged(self):
        # whichever of `p == 1` and `p == 0` the JMP tests, the arm it falls through to is the one the cost
        # rules place first; the other predicate puts the other arm there
        unit = k.unit(k.reg("x", Reg.X), k.if_(k.level("p", 1), [k.tick(k.assign("x", 1))], [k.tick(k.assign("x", 2))]),
                      params=[k.in_("p")])
        image = pipeline.build(unit)
        verify(image, unit)
        test = image.instructions[0]
        exchanged = dataclasses.replace(test, rm=Reg.ALL1 if test.rm is Reg.ZERO else Reg.ZERO)
        self.refused("structure", "form", with_instruction(image, 0, exchanged), unit)

    def test_a_negation_the_machine_model_does_not_give(self):
        # `if a > b { ... }` laid out with `a < b` as the opposite, which both are false when a == b; the cost
        # rules the check counts the words with take the same table
        unit = k.unit(k.reg("a", Reg.A, pub=True), k.reg("b", Reg.B, pub=True), k.reg("r", Reg.X, pub=True),
                      k.if_(k.compare("a", Cond.GT, "b"), [k.tick(k.add("r", 1))]))
        verify(pipeline.build(unit), unit)
        with mock.patch.dict(rules._OPPOSITE, {Cond.GT: Cond.LT}):
            image = layout.lay_out(unit)
            self.assertEqual(image.instructions[0].cond, Cond.LT)
            found = self.refused("structure", "test", image, unit)
        self.assertEqual(found.where, "address 0")

    def test_which_comparisons_negate_each_other(self):
        def negates(one, other, params=Params()):
            return structure._negates(step.Compare(*one), step.Compare(*other), params)

        self.assertTrue(negates((Reg.A, Cond.NEQ, Reg.B), (Reg.A, Cond.EQ, Reg.B)))
        self.assertTrue(negates((Reg.X, Cond.EQ, Reg.ZERO), (Reg.X, Cond.NEQ, Reg.ZERO)))
        self.assertTrue(negates((Reg.XH, Cond.NEQ, Reg.XL), (Reg.XH, Cond.EQ, Reg.XL)))
        for one, other in (((Reg.A, Cond.LT, Reg.B), (Reg.A, Cond.GT, Reg.B)),
                           ((Reg.B, Cond.GT, Reg.A), (Reg.A, Cond.GT, Reg.B)),
                           ((Reg.A, Cond.NEQ, Reg.B), (Reg.A, Cond.EQDEC, Reg.B)),
                           ((Reg.A, Cond.EQ, Reg.B), (Reg.A, Cond.EQ, Reg.B))):
            with self.subTest(one=one, other=other):
                self.assertFalse(negates(one, other))
        # the two that decrement leave the same counter only when both decrement whatever they decide
        self.assertTrue(negates((Reg.A, Cond.NEQDEC, Reg.B), (Reg.A, Cond.EQDEC, Reg.B)))
        self.assertFalse(negates((Reg.A, Cond.NEQDEC, Reg.B), (Reg.A, Cond.EQDEC, Reg.B),
                                 Params(dec_when_not_taken=False)))

    def test_the_end_address_and_the_repetition(self):
        # END0 one off in either direction, and REP that does not wrap a proc that wraps
        for end0 in (7, 8):
            with self.subTest(END0=end0):
                with self.assertRaises(TranslationError) as raised:
                    structure.check(with_config(self.image, END0=end0), self.unit)
                self.assertEqual((raised.exception.check, raised.exception.item), ("structure", "end"))
        self.refused("structure", "form", with_config(self.image, REP=0), self.unit)
        self.refused("structure", "end", with_config(self.image, REP=3), self.unit)
        counting = _corpus("counting loop")
        self.refused("structure", "end", with_config(pipeline.build(counting), REP=255), counting)

    def test_the_decoded_instructions_and_the_origins_of_the_image(self):
        instructions = list(self.image.instructions)
        instructions[0] = isa.Set(Reg.X, Reg.ZERO, isa.Op.ADD, 0)
        self.refused("structure", "instructions", dataclasses.replace(self.image, instructions=tuple(instructions)),
                     self.unit)
        origins = list(self.image.origins)
        for changed in (dict(role=Role.STEP), dict(path=(1, 0, 3, 0, 3)), dict(loc=k.HERE)):
            with self.subTest(**{name: str(value) for name, value in changed.items()}):
                origins[5] = dataclasses.replace(self.image.origins[5], **changed)
                self.refused("structure", "origins", dataclasses.replace(self.image, origins=tuple(origins)), self.unit)
        self.refused("structure", "origins", dataclasses.replace(self.image, origins=self.image.origins[:-1]),
                     self.unit)

    def test_the_time_assertions_are_counted_again_on_the_image(self):
        # cam.ptm asserts `== 3` from the instant the WAIT saw the clock to the sample
        found = self.refused("structure", "timing", self.image, self.unit, params=Params(wait_cycles=2))
        self.assertEqual(found.where, "cam.ptm:22:13")
        self.assertEqual(found.actual, "4..4 cycles along the paths of the image")

    def test_a_time_assertion_across_a_tick_without_an_upper_bound(self):
        # laid out without the type rules, which refuse every one of these: the image check counts again,
        # and `<=` or `==` across a step that may last any number of cycles does not hold
        def across(body: Sequence[ir.Stmt], relation: ir.Relation, cycles: int, params=(), regs=()) -> ir.Unit:
            return k.unit(*regs, k.let("t"), *body, k.static_assert("t", cycles, relation), params=list(params))

        steps = {
            "a wait for a pin": dict(body=(k.wait("p", 1),), params=(k.in_("p"),)),
            "a blocking sample": dict(body=(k.tick(k.sample()),), params=(k.in_("d", 8), k.shift_in(block=True))),
            "a blocking emit": dict(body=(k.tick(k.emit()),),
                                    params=(k.out("q", 8), k.shift_out(pop_every=8, block=True))),
            "a write of a blocking IFIFO": dict(body=(k.tick(k.update(ir.Fifo("rx"), "a", isa.Op.ADD, 0)),),
                                                params=(k.shift_in(block=True),), regs=(k.reg("a", Reg.A),)),
            "a read of a blocking OFIFO": dict(body=(k.tick(k.update("a", ir.Fifo("tx"), isa.Op.ADD, 0)),),
                                               params=(k.shift_out(block=True),), regs=(k.reg("a", Reg.A),)),
            "a memory access": dict(body=(k.tick(k.load("x", 0x20000000)),), regs=(k.reg("x", Reg.X),)),
        }
        for name, step in steps.items():
            for relation, cycles in ((ir.Relation.LE, 1000), (ir.Relation.EQ, 1)):
                with self.subTest(name, relation=relation.value):
                    unit = across(relation=relation, cycles=cycles, **step)
                    found = self.refused("structure", "timing", layout.lay_out(unit), unit)
                    self.assertEqual(found.actual, "1.. cycles along the paths of the image")
        # captured before a loop and asserted in it: the loop runs any number of rounds
        for relation, cycles in ((ir.Relation.LE, 1000), (ir.Relation.EQ, 1)):
            with self.subTest("a loop", relation=relation.value):
                unit = k.unit(k.let("t"), k.loop(k.idle(1), k.static_assert("t", cycles, relation)))
                found = self.refused("structure", "timing", layout.lay_out(unit), unit)
                self.assertEqual(found.actual, "1.. cycles along the paths of the image")

    def test_a_capture_on_the_way_back_to_a_loop_head(self):
        # the capture at the head and the assertion in the arm lie on the same jump: the assertion comes first
        unit = k.unit(k.loop(k.let("t"), k.idle(3), k.if_(k.level("p", 1), [k.static_assert("t", 4), k.cont()]),
                             k.idle(1)), params=[k.in_("p")])
        image = pipeline.build(unit)
        verify(image, unit)
        found = self.refused("structure", "timing", image, unit, params=Params(jmp_taken_cycles=2))
        self.assertEqual(found.actual, "5..5 cycles along the paths of the image")


def spaced(rounds: int) -> ir.Unit:
    """Two pulse edges with ``repeat rounds { idle 3 }`` between them, a known number of rounds."""
    return k.unit(k.tick(k.high("q")), k.reg("c", Reg.B), k.tick(k.assign("c", rounds - 1)),
                  ir.Loop((k.idle(3),), k.compare("c", Cond.NEQDEC), k.HERE, rounds),
                  k.drop("c"), k.tick(k.low("q")), params=[k.out("q")])


class RecordTest(_Checks):
    """The gaps and the rounds of the listing, counted again on the words."""

    def setUp(self):
        self.unit = ptmc_corpus.dvp()
        self.image = pipeline.build(self.unit)

    def with_timing(self, **changed) -> Image:
        return dataclasses.replace(self.image, timing=dataclasses.replace(self.image.timing, **changed))

    def test_a_gap_one_cycle_short(self):
        # the sample at address 7 comes 3 cycles after the WAIT saw the clock
        gaps = dict(self.image.timing.gaps)
        operation = self.image.origins[7].path, self.image.origins[7].role
        self.assertEqual(gaps[operation], Span(3, 3))
        gaps[operation] = Span(2, 2)
        found = self.refused("record", "gap", self.with_timing(gaps=gaps), self.unit)
        self.assertEqual((found.where, found.expected, found.actual), ("address 7", "== 3", "== 2"))
        gaps[operation] = Span(3, None)
        self.refused("record", "gap", self.with_timing(gaps=gaps), self.unit)

    def test_a_gap_missing_or_on_a_word_that_is_no_action(self):
        gaps = dict(self.image.timing.gaps)
        del gaps[(self.image.origins[7].path, Role.STEP)]
        found = self.refused("record", "gap", self.with_timing(gaps=gaps), self.unit)
        self.assertEqual((found.expected, found.actual), ("== 3", "none"))
        gaps = dict(self.image.timing.gaps)
        gaps[(self.image.origins[0].path, Role.STEP)] = Span(1, 1)
        found = self.refused("record", "gap", self.with_timing(gaps=gaps), self.unit)
        self.assertEqual((found.where, found.expected), ("address 0", "none"))

    def test_a_round_that_differs(self):
        rounds = dict(self.image.timing.rounds)
        self.assertEqual(rounds, {(1,): Span(7, None), (1, 0, 3): Span(4, None)})
        rounds[(1, 0, 3)] = Span(3, None)
        found = self.refused("record", "round", self.with_timing(rounds=rounds), self.unit)
        self.assertEqual((found.where, found.expected, found.actual), ("the loop [1, 0, 3]", ">= 4", ">= 3"))
        del rounds[(1, 0, 3)]
        self.refused("record", "round", self.with_timing(rounds=rounds), self.unit)

    def test_the_record_is_counted_with_the_cycles_of_the_machine_model(self):
        # no time assertion, so only the record sees a jump that takes another number of cycles
        unit = spaced(8)
        image = pipeline.build(unit)
        verify(image, unit)
        self.refused("record", "gap", image, unit, params=Params(jmp_taken_cycles=2))

    def test_a_loop_of_a_known_number_of_rounds(self):
        unit = spaced(8)
        image = pipeline.build(unit)
        # high, the load and 8 rounds of the delay and the jump
        self.assertEqual(image.timing.gaps[(image.origins[-1].path, Role.STEP)], Span(2 + 8 * 4, 2 + 8 * 4))
        # the words run 7 rounds when the unit says so, and any number when it does not say
        loop = unit.proc.body[3]
        for rounds, expected in ((7, "== 30"), (None, ">= 6")):
            with self.subTest(rounds=rounds):
                body = list(unit.proc.body)
                body[3] = dataclasses.replace(loop, rounds=rounds)
                other = ir.Unit(dataclasses.replace(unit.proc, body=tuple(body)), unit.instance)
                found = self.refused("record", "gap", image, other)
                self.assertEqual((found.expected, found.actual), (expected, "== 34"))


class PipelineTest(unittest.TestCase):
    def test_a_build_validates_the_image(self):
        unit = ptmc_corpus.dvp()
        image = pipeline.build(unit)
        tampered = with_config(image, IBASE=1)
        with mock.patch("ptmc.pipeline.layout.lay_out", return_value=tampered):
            with self.assertRaises(TranslationError) as raised:
                pipeline.build(unit)
        self.assertEqual(raised.exception.check, "configuration")
        moved = with_words(image, image.words[1:] + image.words[:1])
        with mock.patch("ptmc.pipeline.layout.lay_out", return_value=moved):
            with self.assertRaises(TranslationError) as raised:
                pipeline.build(unit)
        self.assertEqual(raised.exception.check, "structure")

    def test_a_defect_only_the_dynamic_check_sees(self):
        # the instance binds the samples one channel up: with the IBASE of the image the words shift in
        # other channels than the source does
        unit = _corpus("sample")
        image = pipeline.build(unit)
        moved = ir.Unit(unit.proc, dataclasses.replace(unit.instance, pins=(("d", tuple(range(1, 9))),)))
        correspondence = structure.check(image, unit)
        with self.assertRaises(TranslationError) as raised:
            dynamic.check(image, moved, correspondence)
        self.assertEqual((raised.exception.check, raised.exception.item), ("dynamic", "trace"))


class DynamicTest(unittest.TestCase):
    """The generated scenarios and the comparison of the two results."""

    @staticmethod
    def compared(then: int, constant: int = None) -> ir.Unit:
        """``r += then`` when ``a == b``; ``a`` and ``r`` are exported, and so is ``b`` unless it is loaded with
        ``constant`` first."""
        b = (k.reg("b", Reg.B, pub=True),) if constant is None else (k.reg("b", Reg.B), k.tick(k.assign("b", constant)))
        return k.unit(k.reg("a", Reg.A, pub=True), k.reg("r", Reg.X, pub=True), *b,
                      k.if_(k.compare("a", Cond.EQ, "b"), [k.tick(k.add("r", then))]), k.tick(k.add("r", 0)))

    def test_a_defect_only_equal_registers_show(self):
        # the source adds 2 where the words add 1, in the arm that runs when two registers are equal
        image = pipeline.build(self.compared(1))
        correspondence = structure.check(image, self.compared(1))
        wrong = self.compared(2)
        for scenario in dynamic.scenarios(wrong, SEED, dynamic.COUNT):
            dynamic.compare(image, wrong, correspondence, scenario)
        with self.assertRaises(TranslationError) as raised:
            dynamic.check(image, wrong, correspondence, seed=SEED)
        self.assertEqual((raised.exception.check, raised.exception.item), ("dynamic", "trace"))
        self.assertIn("edge 0", raised.exception.where)

    def test_a_defect_only_a_register_at_a_constant_shows(self):
        unit = self.compared(1, 0x1234)
        image = pipeline.build(unit)
        correspondence = structure.check(image, unit)
        wrong = self.compared(2, 0x1234)
        for scenario in dynamic.scenarios(wrong, SEED, dynamic.COUNT):
            dynamic.compare(image, wrong, correspondence, scenario)
        with self.assertRaises(TranslationError) as raised:
            dynamic.check(image, wrong, correspondence, seed=SEED)
        self.assertIn("registers at 0x1234", raised.exception.where)

    def test_a_bus_error_stops_both_on_the_same_source_operation(self):
        unit = _corpus("fault")
        image = pipeline.build(unit)
        correspondence = verify(image, unit)
        scenario = dynamic.Scenario("bus error", EntryState(), ScriptedEnv(bus_errors=(0x5EADBEEC,)), 16)
        source, words = dynamic.compare(image, unit, correspondence, scenario)
        self.assertEqual(source.outcome, Faulted(0, ((1,), Role.STEP)))
        self.assertEqual(words.outcome, Faulted(0, 0))
        self.assertEqual(correspondence.operations[words.outcome.at], source.outcome.at)

    def test_a_source_operation_that_differs_is_named(self):
        unit = _corpus("counting loop")
        image = pipeline.build(unit)
        correspondence = structure.check(image, unit)
        shifted = dataclasses.replace(correspondence, operations=correspondence.operations[1:2] +
                                      correspondence.operations[:1] + correspondence.operations[2:])
        scenario = dynamic.Scenario("quiet", EntryState(), ScriptedEnv(), 32)
        with self.assertRaises(TranslationError) as raised:
            dynamic.compare(image, unit, shifted, scenario)
        self.assertEqual((raised.exception.item, raised.exception.where), ("starts", "operation 0 of quiet"))

    def test_an_outcome_that_differs_alone(self):
        # the same trace and the same operations started, the fault named on another operation
        unit = _corpus("fault")
        image = pipeline.build(unit)
        correspondence = structure.check(image, unit)
        scenario = dynamic.Scenario("bus error", EntryState(), ScriptedEnv(bus_errors=(0x5EADBEEC,)), 16)
        real = source_interp.run

        def elsewhere(*arguments, **keywords):
            result = real(*arguments, **keywords)
            return dataclasses.replace(result, outcome=dataclasses.replace(result.outcome, at=((), Role.END)))

        with mock.patch("ptmc.verify.dynamic.source_interp.run", elsewhere):
            with self.assertRaises(TranslationError) as raised:
                dynamic.compare(image, unit, correspondence, scenario)
        self.assertEqual((raised.exception.item, raised.exception.where), ("outcome", "bus error"))

    def test_an_outcome_that_differs(self):
        # the words stop after the first instruction when END0 is 1; the source runs its loop
        unit = _corpus("counting loop")
        image = pipeline.build(unit)
        correspondence = structure.check(image, unit)
        scenario = dynamic.Scenario("quiet", EntryState(), ScriptedEnv(), 32)
        with self.assertRaises(TranslationError) as raised:
            dynamic.compare(with_config(image, END0=1), unit, correspondence, scenario)
        self.assertEqual(raised.exception.check, "dynamic")
        self.assertIn(raised.exception.item, ("trace", "outcome"))


class CorpusTest(unittest.TestCase):
    def test_every_program_passes_the_three_checks(self):
        for program in ptmc_corpus.CORPUS:
            with self.subTest(program=program.name):
                image = pipeline.build(program.unit, dynamic=True)
                correspondence = verify(image, program.unit)
                dynamic.check(image, program.unit, correspondence, OTHER, seed=SEED, count=4)


class PropertyTest(unittest.TestCase):
    """Generated programs, with fixed seeds."""

    def test_generated_programs_pass_the_three_checks(self):
        for offset, params in enumerate((Params(), OTHER)):
            for number, unit in enumerate(ptmc_generate.units(SEED + offset, PROGRAMS, WINDOW, params)):
                with self.subTest(params=offset, program=number):
                    image = pipeline.build(unit, WINDOW, params)
                    correspondence = structure.check(image, unit, params)
                    for scenario in dynamic.scenarios(unit, SEED + number, 4):
                        source, words = dynamic.compare(image, unit, correspondence, scenario, params)
                        self.assertEqual(source.trace, words.trace)

    def test_zero_word_statements_change_no_word_and_no_trace(self):
        for offset, params in enumerate((Params(), OTHER)):
            rng = random.Random(SEED + 10 + offset)
            for number, unit in enumerate(ptmc_generate.units(SEED + 20 + offset, PROGRAMS // 2, WINDOW, params)):
                image = pipeline.build(unit, WINDOW, params)
                padded = ptmc_generate.padded(unit, rng, 1.0)
                with self.subTest(params=offset, program=number):
                    other = pipeline.build(padded, WINDOW, params)
                    self.assertEqual((other.words, other.config), (image.words, image.config))
                    for scenario in dynamic.scenarios(unit, SEED + number, 3):
                        plain = source_interp.run(unit, scenario.entry, scenario.env, scenario.limit, params)
                        more = source_interp.run(padded, scenario.entry, scenario.env, scenario.limit, params)
                        self.assertEqual(more.trace, plain.trace)
                        self.assertEqual(type(more.outcome), type(plain.outcome))
                        self.assertEqual([tick for tick, _place in more.starts],
                                         [tick for tick, _place in plain.starts])


class RamPropertyTest(unittest.TestCase):
    """Generated programs written `in ram`, with fixed seeds."""

    @classmethod
    def setUpClass(cls):
        cls.units = list(ptmc_generate.in_ram(SEED + 30, RAM_PROGRAMS))
        cls.images = [pipeline.build(unit) for unit in cls.units]

    def test_the_tcm_holds_the_entry_the_fragments_and_the_end_word(self):
        for number, image in enumerate(self.images):
            with self.subTest(program=number):
                where = image.placement
                tcm = [origin.role for origin in image.origins]
                self.assertEqual(tcm[:3], [Role.ENTRY] * 3)
                self.assertEqual(tcm[-1] is Role.END, where.end)
                self.assertEqual(image.config.ccr["END0"], len(tcm) - 1 if where.end else 0)
                self.assertEqual(tcm.count(Role.RETURN), 3 * len(where.fragments))
                self.assertEqual(len(tcm), 3 + sum(fragment.words + 3 for fragment in where.fragments) + where.end)
                ram = [origin.role for origin in image.ram_origins]
                self.assertFalse({Role.ENTRY, Role.RETURN, Role.END} & set(ram))
                self.assertEqual(ram.count(Role.ENTER), len(where.fragments))
                self.assertEqual(ram.count(Role.LEAVE), int(where.end))
                halves = sorted((patch.address, patch.high) for patch in image.patches)
                sets = [address for address, role in enumerate(tcm) if role in (Role.ENTRY, Role.RETURN)
                        and isinstance(image.instructions[address], isa.Set)]
                self.assertEqual(halves, [(address, high) for address in sets
                                          for high in (False, True) if (address, high) in halves])
                self.assertEqual(len(halves), 2 * (1 + len(where.fragments)))
                self.assertTrue(all(0 <= patch.target < len(image.ram) for patch in image.patches))
                # a step in RAM has no upper bound
                for origin in image.ram_origins:
                    gap = image.timing.gaps.get((origin.path, origin.role))
                    self.assertTrue(gap is None or gap.hi is None, origin)

    def test_the_interpreters_agree(self):
        for number, (unit, image) in enumerate(zip(self.units, self.images)):
            with self.subTest(program=number):
                correspondence = structure.check(image, unit)
                for scenario in dynamic.scenarios(unit, SEED + number, 4):
                    source, words = dynamic.compare(image, unit, correspondence, scenario)
                    self.assertEqual(source.trace, words.trace)


if __name__ == "__main__":
    unittest.main()
