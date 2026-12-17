#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Listing source locations and timing, C names and generated HAL calls."""

from __future__ import annotations

import os
import random
import re
import sys
import unittest
from typing import Dict
from typing import List
from typing import Optional
from typing import Tuple

HERE = os.path.dirname(os.path.realpath(__file__))
ROOT = os.path.realpath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "tools"))
sys.path.insert(0, HERE)

import ptmc_corpus  # noqa: E402
import ptmc_front as front  # noqa: E402
import ptmc_host_c  # noqa: E402
import ptmc_kernel as k  # noqa: E402
import ptmc_programs  # noqa: E402

from ptmc import artifacts  # noqa: E402
from ptmc import frontend  # noqa: E402
from ptmc import pipeline  # noqa: E402
from ptmc.backend import layout  # noqa: E402
from ptmc.backend.layout import Image  # noqa: E402
from ptmc.diag import CallSite  # noqa: E402
from ptmc.diag import Diagnostic  # noqa: E402
from ptmc.diag import PtmcError  # noqa: E402
from ptmc.kernel import ir  # noqa: E402
from ptmc.machine import disasm  # noqa: E402
from ptmc.machine import isa  # noqa: E402
from ptmc.machine.isa import Reg  # noqa: E402
from ptmc.machine.state import EntryState  # noqa: E402

CAM_PTM = front.read("cam.ptm")

#: Address, word, source line and action gap.
CAM_LISTING: Tuple[Tuple[int, str, int, str], ...] = (
    (0, "361F0000", 16, ""),
    (1, "01EA0000", 17, ">= 4"),
    (2, "00EA0000", 17, ">= 1"),
    (3, "00E80000", 19, ">= 1"),
    (4, "01E80000", 19, ">= 1"),
    (5, "22EA0004", 20, ""),
    (6, "22F903FD", 21, ""),
    (7, "40000028", 23, "== 3"),
    (8, "20FF03FB", 18, ""),
    (9, "36000001", 25, ""),
)


def dvp() -> Tuple[ir.Unit, Image]:
    unit = ptmc_corpus.dvp()
    return unit, pipeline.build(unit)


def corpus(name: str) -> ir.Unit:
    return next(program.unit for program in ptmc_corpus.CORPUS if program.name == name)


def named(unit: ir.Unit, name: str, core: Optional[int] = 0) -> ir.Unit:
    """``unit`` with the instance called ``name`` and on ``core``."""
    instance = unit.instance
    return ir.Unit(unit.proc, ir.Instance(name, instance.proc, instance.pins, instance.events, core, instance.loc))


def sampler(name: str, push_every: int, extra_shift: int = 0, right: bool = True, width: int = 8) -> ir.Unit:
    """A proc that samples ``width`` pins on CH0 and up every second tick, for ever."""
    made = k.proc(k.loop(k.tick(k.sample("d", "rx")), k.idle(1)),
                  params=[k.in_("d", width),
                          k.shift_in("rx", right=right, push_every=push_every, extra_shift=extra_shift)],
                  name="sampler")
    return ir.Unit(made, k.instance(made, {"d": range(width)}, core=0, name=name))


def driver() -> ir.Unit:
    """A proc that drives a group of 4 through a shift out and one more pin by itself."""
    made = k.proc(
        k.tick(k.emit("q", "tx")), k.tick(k.high("led")), k.tick(k.low("led")),
        params=[k.out("q", 4), k.out("led"), k.shift_out("tx")], name="driver")
    return ir.Unit(made, k.instance(made, {"q": range(5, 9), "led": 12}, core=2, name="drv"))


def distinct() -> ir.Unit:
    """A proc whose configuration fields take values as different from one another as derivation lets them.

    ``IFIFO`` and ``IAUTO`` (``OFIFO`` and ``OAUTO``) are 1 together in a proc that samples (emits).
    """
    made = k.proc(
        k.tick(k.sample("d", "rx")), k.tick(k.emit("q", "tx")), k.idle(1),
        params=[k.in_("d", 4), k.out("q", 2), k.shift_in("rx", right=False, push_every=12, block=True, extra_shift=4),
                k.shift_out("tx", right=True, pop_every=6, block=False, extra_shift=2)],
        name="distinct", psc=7)
    return ir.Unit(made, k.instance(made, {"d": range(3, 7), "q": (9, 10)}, core=3, name="fields"))


def generate(unit: ir.Unit, stem: str = "cam", sources: Optional[Dict[str, str]] = None) -> Dict[str, str]:
    return artifacts.generate(unit, pipeline.build(unit), stem, sources or {})


# ---- the listing --------------------------------------------------------------


def rows(listing: str) -> List[Dict[str, str]]:
    """The word lines of a listing, by the columns its title line names."""
    lines = listing.split("\n")
    title = next(index for index, line in enumerate(lines) if line.startswith("addr"))
    head = lines[title]
    starts = {name: head.index(name) for name in ("word", "instruction", "source", "gap")}
    found = []
    for line in lines[title + 1:]:
        if not line:
            continue
        location = line[starts["source"]:].split("  ")[0]
        found.append({
            "addr": line[:starts["word"]].strip(),
            "word": line[starts["word"]:starts["instruction"]].strip(),
            "instruction": line[starts["instruction"]:starts["source"]].strip(),
            "location": location,
            "text": line[starts["source"] + len(location):starts["gap"]].strip(),
            "gap": line[starts["gap"]:].strip(),
        })
    return found


class ListingTest(unittest.TestCase):
    def test_dvp_instructions_locations_and_gaps(self):
        unit, image = dvp()
        found = rows(artifacts.listing(unit, image, {"cam.ptm": CAM_PTM}))
        self.assertEqual(len(found), len(CAM_LISTING))
        for row, (address, word, line, gap) in zip(found, CAM_LISTING):
            self.assertEqual((row["addr"], row["word"]), (str(address), word))
            self.assertEqual(row["location"].split(" ")[0], f"cam.ptm:{line}", row)
            self.assertEqual(row["gap"], gap, row)
            self.assertEqual(row["instruction"], disasm.disassemble(int(word, 16)))

    def test_an_inlined_word_shows_the_call_in_the_proc_and_the_line_in_the_function(self):
        unit, image = dvp()
        found = rows(artifacts.listing(unit, image, {"cam.ptm": CAM_PTM}))
        self.assertEqual([row["location"] for row in found[1:5]],
                         ["cam.ptm:17 (fall cam.ptm:7)", "cam.ptm:17 (fall cam.ptm:8)",
                          "cam.ptm:19 (rise cam.ptm:2)", "cam.ptm:19 (rise cam.ptm:3)"])
        nested = k.at(9, 5, CallSite("a.ptm", 4, 1, "outer"), CallSite("a.ptm", 30, 3, "inner"), file="std.ptm")
        self.assertEqual(artifacts.where(nested), "a.ptm:4 (outer a.ptm:30, inner std.ptm:9)")

    def test_a_word_shows_the_text_of_its_line_when_the_source_is_given(self):
        unit, image = dvp()
        found = rows(artifacts.listing(unit, image, {"cam.ptm": CAM_PTM}))
        self.assertEqual([found[address]["text"] for address in (0, 3, 7, 8, 9)],
                         ["rx.clear()", "let t = rise(pclk)", "rx.sample(d)", "loop {", "frames += 1"])
        self.assertEqual({row["text"] for row in rows(artifacts.listing(unit, image))}, {""})

    def test_the_header_of_the_listing(self):
        unit, image = dvp()
        head = artifacts.listing(unit, image).split("\n")[:6]
        self.assertEqual(head, [
            "; dvp8 as `cam` on core 1: 10 words in TCM, PSC=0, REP=255, END0=9, END1=0",
            "; loop at cam.ptm:15: a round takes >= 7 cycles",
            "; loop at cam.ptm:18: a round takes >= 4 cycles",
            "; rx: IFIFO on, shift right, auto push every 32 bits, extra shift 0, non blocking, IBASE=0",
            "; output: OFIFO off, OBASE=0",
            "; CCR=0x0009FF00, ICR=0x00000007, OCR=0x00000000",
        ])
        unit = driver()
        head = artifacts.listing(unit, pipeline.build(unit)).split("\n")[:3]
        self.assertEqual(head[0], "; driver as `drv` on core 2: 3 words in TCM, PSC=0, REP=0, END0=2, END1=0")
        self.assertEqual(head[1:], ["; input: IFIFO off, IBASE=0",
                                    "; tx: OFIFO on, shift right, auto pop every 32 bits, extra shift 0, non blocking, "
                                    "OBASE=5"])

    def test_the_end_marker_has_its_line(self):
        unit = corpus("counting loop")
        image = pipeline.build(unit)
        found = rows(artifacts.listing(unit, image))
        self.assertEqual(len(found), len(image.words))
        self.assertEqual((found[-1]["word"], found[-1]["text"], found[-1]["location"]),
                         (f"{isa.encode(isa.Wait(isa.WaitSrc.TRIG0, 0, 0)):08X}", "end marker", "test.ptm:999"))
        self.assertNotIn("end marker", [row["text"] for row in found[:-1]])

    def test_an_action_shows_its_gap_and_a_forever_loop_its_round(self):
        unit = k.unit(
            k.loop(k.tick(k.high("q")), k.if_(k.level("p", 1), [k.idle(1), k.idle(1)]), k.tick(k.low("q")),
                   k.wait("p", 0), k.idle(2)),
            params=[k.in_("p"), k.out("q")])
        listing = artifacts.listing(unit, pipeline.build(unit))
        self.assertEqual(listing.split("\n")[1], "; loop at test.ptm:1: a round takes >= 6 cycles")
        # high counts from the delay after the WAIT, low from high past the arm or through it
        self.assertEqual([row["gap"] for row in rows(listing)], ["== 3", "", "", "", "2..4", ">= 1", ""])
        # without the time rules there is no record
        bare = artifacts.listing(unit, layout.lay_out(unit))
        self.assertEqual({row["gap"] for row in rows(bare)}, {""})
        self.assertNotIn("; loop at", bare)


# ---- names --------------------------------------------------------------------


def refused(unit: ir.Unit) -> Diagnostic:
    """The one diagnostic generating the files of ``unit`` reports; the unit itself builds."""
    image = pipeline.build(unit)
    try:
        artifacts.generate(unit, image, "x")
    except PtmcError as error:
        if len(error.diagnostics) != 1:
            raise AssertionError(f"more than one diagnostic:\n{error}") from None
        return error.diagnostics[0]
    raise AssertionError("the files were generated")


def source_unit(body: str) -> ir.Unit:
    return frontend.translate(f"proc p() {{\n{body}\n}}\ninstance main = p() on core 0\n", "test.ptm")


class NamesTest(unittest.TestCase):
    def test_two_names_that_are_one_in_upper_case_are_refused(self):
        unit = k.unit(k.reg("a", Reg.X, pub=True, loc=k.at(2)), k.reg("A", Reg.Y, pub=True, loc=k.at(3)),
                      k.tick(k.add("a", 1)), k.tick(k.add("A", 1)), name="p")
        found = refused(unit)
        self.assertEqual((found.code, found.loc.line), ("E1003", 3))
        self.assertIn("PTMP_I_REG_A", found.message)
        self.assertEqual([(note.message, note.loc.line) for note in found.notes], [("`pub let a` is here", 2)])
        # a channel and a pub reg whose constants meet
        made = k.proc(k.reg("rx_window_mask", Reg.X, pub=True), k.tick(k.add("rx_window_mask", 1)),
                      k.tick(k.sample("d", "reg_rx")), params=[k.in_("d", 8), k.shift_in("reg_rx", push_every=8)])
        self.assertIn("PTMP_I_REG_RX_WINDOW_MASK", refused(ir.Unit(made, k.instance(made))).message)

    def test_a_name_that_is_no_c_identifier_is_refused(self):
        found = refused(named(corpus("recovery"), "my-cam"))
        self.assertEqual(found.code, "E1001")
        self.assertIn("`my-cam`", found.message)
        found = refused(k.unit(k.reg("é", Reg.X, pub=True), k.tick(k.add("é", 1))))
        self.assertEqual(found.code, "E1001")
        self.assertIn("pub let `é`", found.message)
        made = k.proc(k.tick(k.emit("q", "tx*/")), params=[k.out("q", 4), k.shift_out("tx*/")])
        self.assertIn("shift channel `tx*/`", refused(ir.Unit(made, k.instance(made))).message)

    def test_a_pub_reg_in_half_a_register_is_refused(self):
        found = refused(k.unit(k.reg("h", Reg.XH, pub=True, loc=k.at(4)), k.tick(k.add("h", 1))))
        self.assertEqual((found.code, found.loc.line), ("E1002", 4))
        self.assertIn("XH", found.message)
        self.assertIsNotNone(found.hint)

    def test_a_program_of_source_text_is_refused_at_its_line(self):
        found = refused(source_unit("pub let a: u32 in X\npub let A: u32 in Y\na += 1\nA += 1"))
        self.assertEqual((str(found.loc), [str(note.loc) for note in found.notes]), ("test.ptm:3:1", ["test.ptm:2:1"]))
        found = refused(source_unit("pub let h: u16 in XH\nh += 1"))
        self.assertEqual(str(found.loc), "test.ptm:2:1")

    def test_a_stem_that_is_no_file_name_and_an_image_of_another_unit_are_refused(self):
        unit, image = dvp()
        for stem in ("", "a/b", "../cam", "c d"):
            with self.assertRaises(ValueError):
                artifacts.generate(unit, image, stem)
        with self.assertRaises(ValueError):
            artifacts.generate(named(unit, "other", 1), image, "cam")

    def test_include_guards_do_not_collide_across_punctuation(self):
        unit, image = dvp()
        guards = {}
        for stem in ("count", "a_b", "a-b", "a.b"):
            text = artifacts.header(unit, image, stem)
            match = re.search(r"^#ifndef (\w+)$", text, re.M)
            self.assertIsNotNone(match, stem)
            guards[stem] = match.group(1)
        self.assertEqual(guards["count"], "__COUNT_PTM_H__")
        self.assertEqual(guards["a_b"], "__A_B_PTM_H__")
        self.assertEqual(len(set(guards.values())), len(guards), guards)


# ---- the generated C ----------------------------------------------------------

_CC = ptmc_host_c.find_cc()


def reversed_bits(value: int, width: int) -> int:
    """``value`` with its ``width`` bits in the other order: bit 0 of the sample on the channel of pin ``width - 1``."""
    return sum(((value >> bit) & 1) << (width - 1 - bit) for bit in range(width))


def fields(members: Dict[str, int]) -> Dict[str, int]:
    """Struct members by the configuration field of their name."""
    return {member.upper().replace("_EN", ""): value for member, value in members.items()}


@unittest.skipIf(_CC is None, ptmc_host_c.NO_CC)
class GeneratedCTest(unittest.TestCase):
    """The generated ``.c`` and ``.h`` of a unit, compiled and run on the host."""

    @classmethod
    def setUpClass(cls) -> None:
        cls.status = ptmc_host_c.hal_status()
        cls.built: Dict[str, Tuple[ir.Unit, Image, ptmc_host_c.Program]] = {}

    @classmethod
    def tearDownClass(cls) -> None:
        for _unit, _image, program in cls.built.values():
            program.close()

    def build(self, key: str, unit: ir.Unit) -> Tuple[Image, ptmc_host_c.Program]:
        if key not in self.built:
            image = pipeline.build(unit)
            stem = unit.instance.name
            channel = next((param.name for param in unit.proc.params if isinstance(param, ir.ShiftIn)), None)
            program = ptmc_host_c.Program(_CC, artifacts.generate(unit, image, stem), unit.instance.name, stem,
                                          [name for name, _place in image.pub], channel)
            self.built[key] = (unit, image, program)
        return self.built[key][1], self.built[key][2]

    def assert_loaded(self, image: Image, done: ptmc_host_c.Load, name: str) -> None:
        self.assertEqual(done.calls, ("load", "config", "io", "reset"), name)
        self.assertTrue(done.same_handle, name)
        self.assertEqual(done.count, len(image.words), name)
        self.assertEqual(done.words, image.words, name)
        self.assertEqual(fields(done.core_cfg), dict(image.config.ccr), name)
        self.assertEqual(fields(done.io_cfg), {**image.config.icr, **image.config.ocr}, name)
        self.assertEqual(done.returned, self.status["HAL_OK"], name)

    def test_every_program_of_the_corpus_loads_its_words_and_configuration(self):
        for number, program in enumerate(ptmc_corpus.CORPUS):
            unit = named(program.unit, f"corpus{number}", program.unit.instance.core)
            image, built = self.build(unit.instance.name, unit)
            self.assert_loaded(image, built.load(image.core), program.name)

    def test_every_field_reaches_the_member_of_its_name(self):
        image, built = self.build("fields", distinct())
        self.assertEqual(image.config.ccr, {"PSC": 7, "REP": 0, "END0": 2, "END1": 0})
        self.assertEqual(image.config.icr, {"IFIFO": 1, "IAUTO": 1, "IRSH": 0, "IBLOCK": 1, "IBASE": 3, "ISHIFT": 4,
                                            "ILIMIT": 12})
        self.assertEqual(image.config.ocr, {"OFIFO": 1, "OAUTO": 1, "ORSH": 1, "OBLOCK": 0, "OBASE": 9, "OSHIFT": 2,
                                            "OLIMIT": 6})
        self.assert_loaded(image, built.load(3), "fields")

    def test_the_constants_of_the_corpus(self):
        for number, program in enumerate(ptmc_corpus.CORPUS):
            unit = named(program.unit, f"corpus{number}", program.unit.instance.core)
            image, built = self.build(unit.instance.name, unit)
            consts = built.consts()
            enum = {line.split()[0]: int(line.split()[1]) for line in consts["enum"]}
            self.assertEqual(consts["core"], [str(image.core)], program.name)
            self.assertEqual(consts["core_any"], ["0"], program.name)
            self.assertEqual(consts["words"], [str(len(image.words))], program.name)
            self.assertEqual(consts.get("reg", []), [f"{name} {enum[place.name]}" for name, place in image.pub])
            self.assertEqual(consts["out"], ["none"], program.name)
            if image.fifo is None:
                self.assertNotIn("samples", consts, program.name)

    def test_a_failing_call_stops_the_load_and_its_status_is_returned(self):
        image, built = self.build("dvp", ptmc_corpus.dvp())
        order = ("load", "config", "io", "reset")
        for index, call in enumerate(order):
            for status in ("HAL_ERROR", "HAL_BUSY"):
                done = built.load(1, call, self.status[status])
                self.assertEqual(done.calls, order[:index + 1], (call, status))
                self.assertEqual(done.returned, self.status[status], (call, status))

    def test_a_handle_of_another_core_or_none_calls_nothing(self):
        image, built = self.build("dvp", ptmc_corpus.dvp())
        for core in (0, 2, 3, 0xFF):
            done = built.load(core)
            self.assertEqual((done.calls, done.returned), ((), self.status["HAL_ERROR"]), core)
        done = built.load(1, null=True)
        self.assertEqual((done.calls, done.returned), ((), self.status["HAL_ERROR"]))
        self.assert_loaded(image, built.load(1), "dvp")

    def test_a_program_without_a_core_loads_into_any(self):
        image, built = self.build("anycore", named(corpus("recovery"), "anycore", core=None))
        self.assertEqual(built.consts()["core_any"], ["1"])
        for core in (0, 3):
            self.assert_loaded(image, built.load(core), f"core {core}")
        done = built.load(0, null=True)
        self.assertEqual((done.calls, done.returned), ((), self.status["HAL_ERROR"]))

    def test_the_output_channels_are_the_channels_bound_to_what_the_program_drives(self):
        unit = driver()
        image, built = self.build("drv", unit)
        pins = dict(unit.instance.pins)
        expected = sum(1 << channel for channel in pins["q"] + pins["led"])
        self.assertEqual(built.consts()["out"], [str(expected)])
        self.assert_loaded(image, built.load(2), "driver")

    def test_the_dvp_constants_take_its_words_apart(self):
        image, built = self.build("dvp", ptmc_corpus.dvp())
        consts = built.consts()
        self.assertEqual((consts["samples"], consts["mask"], consts["bits"]), (["4"], [str(0xFFFFFFFF)], ["8"]))
        self.assertEqual(built.unpack(0x44332211), [0x11, 0x22, 0x33, 0x44])
        frames = ((0x11, 0x22, 0x33, 0x44), (0xA1, 0xA2, 0xA3, 0xA4))
        pins = ptmc_programs.dvp_pins(ptmc_programs.dvp_slots(*frames))
        result = k.run(image, limit=17 * ptmc_programs.DVP_PERIOD, pins=pins)
        pushed = [obs.ififo_pushed for obs in result.trace if obs.ififo_pushed is not None]
        self.assertEqual([built.unpack(word) for word in pushed], [list(frame) for frame in frames])

    def test_the_layouts_of_a_shift_take_apart_what_the_machine_pushes(self):
        rng = random.Random(0x50544D37)
        for name, push_every, extra, right, width, mask in (
                ("w32", 32, 0, True, 8, 0xFFFFFFFF), ("w8", 8, 0, True, 8, 0xFF000000),
                ("w8x24", 8, 24, True, 8, 0x000000FF), ("l16", 16, 0, False, 8, 0x0000FFFF),
                ("n16", 16, 0, False, 4, 0x0000FFFF), ("r12", 12, 0, True, 4, 0xFFF00000)):
            image, built = self.build(name, sampler(name, push_every, extra, right, width))
            consts = built.consts()
            self.assertEqual((consts["mask"], consts["bits"]), ([str(mask)], [str(width)]), name)
            samples = int(consts["samples"][0])
            self.assertEqual(samples, push_every // width, name)
            self.assert_loaded(image, built.load(0), name)
            # a right shift makes pin 0 the highest bit of a sample, so D7 goes on CH0 as the DVP is wired;
            # a left shift makes it the lowest.  Either way the samples come out as they went in.
            wire = (lambda value: reversed_bits(value, width)) if right else (lambda value: value)
            for _round in range(4):
                data = [rng.getrandbits(width) for _ in range(samples)]
                result = k.run(image, limit=2 * samples, entry=EntryState(y=rng.getrandbits(32)),
                               pins=lambda tick: wire(data[tick // 2]))
                pushed = [obs.ififo_pushed for obs in result.trace if obs.ififo_pushed is not None]
                self.assertEqual(len(pushed), 1, name)
                self.assertEqual(built.unpack(pushed[0]), data, name)

    def test_without_the_ptm_module_the_source_is_empty(self):
        _image, built = self.build("dvp", ptmc_corpus.dvp())
        text = built.compile("-DPTMC_TEST_NO_PTM", "-E", "cam.ptm.c")
        self.assertNotIn("ptmp_cam_load", text)
        self.assertNotIn("s_code", text)
        self.assertIn("ptmp_cam_load", built.compile("-E", "cam.ptm.c"))
        built.compile("-DPTMC_TEST_NO_PTM", "-c", "-o", os.devnull, "cam.ptm.c")


if __name__ == "__main__":
    unittest.main()
