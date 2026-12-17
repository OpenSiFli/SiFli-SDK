#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Compare compiler output with handwritten PTM programs and register settings.

Regenerate golden/ptm_programs.json with python tests/ptmc/regen_golden.py
after reviewing changes to the original initializers or ptm_ins.h.
"""

from __future__ import annotations

import os
import sys
import tempfile
import unittest
from typing import Dict
from typing import Tuple

HERE = os.path.dirname(os.path.realpath(__file__))
ROOT = os.path.realpath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "tools"))
sys.path.insert(0, HERE)

import ptmc_corpus  # noqa: E402
import ptmc_kernel as k  # noqa: E402
import ptmc_macros  # noqa: E402
import ptmc_programs  # noqa: E402
import ptmc_sources  # noqa: E402

from ptmc import pipeline  # noqa: E402
from ptmc.kernel.rules import Ending  # noqa: E402
from ptmc.machine import isa  # noqa: E402
from ptmc.machine.env import Unfinished  # noqa: E402
from ptmc.machine.state import EntryState  # noqa: E402

NO_TOOLCHAIN = (
    "arm-none-eabi-gcc / arm-none-eabi-objcopy are not on PATH: the programs were not compiled in this run, "
    "only the golden file was compared"
)


def derived(image) -> Dict[str, int]:
    return {**image.config.ccr, **image.config.icr, **image.config.ocr}


def delta(image, hand: ptmc_corpus.Hand) -> Dict[str, Tuple[int, int]]:
    """Field -> (derived, hand written), for the fields that differ."""
    fields = derived(image)
    return {name: (fields[name], hand.fields[name]) for name in fields if fields[name] != hand.fields[name]}


class RegressionTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.golden = ptmc_programs.load_golden()
        cls.images = {program.name: pipeline.build(program.unit) for program in ptmc_corpus.CORPUS}

    def test_the_corpus_matches_the_golden_file(self):
        keys = [f"{program.source.replace(os.sep, '/')}:{program.array}" for program in ptmc_corpus.CORPUS]
        self.assertEqual(sorted(keys), sorted(self.golden["programs"]))

    def test_every_program_lays_out_to_the_words_of_the_golden_file(self):
        for program in ptmc_corpus.CORPUS:
            expected = ptmc_programs.golden_words(self.golden, program.source, program.array)
            self.assertEqual(list(self.images[program.name].words), expected, program.name)

    def test_every_program_lays_out_to_the_words_the_cross_compiler_builds(self):
        toolchain = ptmc_macros.find_toolchain()
        if toolchain is None:
            self.skipTest(NO_TOOLCHAIN)
        for program in ptmc_corpus.CORPUS:
            compiled = ptmc_programs.compiled_words(program.source, program.array, toolchain)
            self.assertEqual(list(self.images[program.name].words), compiled, program.name)
            self.assertEqual(ptmc_programs.golden_words(self.golden, program.source, program.array), compiled,
                             f"{program.name}: the golden file is not what the compiler builds now")

    def test_the_configuration_is_the_hand_written_one_or_differs_as_recorded(self):
        for program in ptmc_corpus.CORPUS:
            image = self.images[program.name]
            hand = ptmc_corpus.hand_config(program, len(image.words))
            where = {name: f"{program.source}:{line}" for name, line in hand.lines.items()}
            self.assertEqual(delta(image, hand), dict(program.delta), f"{program.name}; hand written at {where}")
            self.assertEqual(program.expect, ptmc_corpus.CONFIG_DELTA if program.delta else ptmc_corpus.IDENTICAL)
            self.assertEqual(image.core, hand.core, program.name)

    def test_the_delay_loop_is_the_one_program_whose_configuration_differs(self):
        differing = {program.name: dict(program.delta) for program in ptmc_corpus.CORPUS if program.delta}
        # derived: no end address, as the JMP of the program is the loop; hand written: END0 on the JMP and
        # REP = 255, and the OFIFO the CPU side of the example fills
        self.assertEqual(differing, {"delay loop": {"REP": (0, 255), "END0": (0, 1), "OFIFO": (0, 1)}})

    def test_every_program_ends_the_way_its_entry_says(self):
        endings = {program.name: self.images[program.name].shape.ending for program in ptmc_corpus.CORPUS}
        self.assertEqual(endings, {program.name: program.ending for program in ptmc_corpus.CORPUS})
        # the PTM_WAIT(0, 0, 0) of these arrays is the end marker the proc gets, not a statement of it
        end_marker = isa.encode(isa.Wait(isa.WaitSrc.TRIG0, 0, 0))
        for name in ("counting loop", "sample", "fault", "recovery"):
            self.assertIs(endings[name], Ending.MARKER)
            self.assertEqual(self.images[name].words[-1], end_marker)
        # the master writes it as `idle 1`: a proc that ends in a wait has no marker
        self.assertIs(endings["master"], Ending.LAST)
        self.assertEqual(self.images["master"].words[-1], end_marker)
        self.assertEqual({name for name, ending in endings.items() if ending is Ending.WRAP}, {"DVP capture", "helper"})

    def test_the_dvp_program(self):
        image = self.images["DVP capture"]
        self.assertEqual(k.hex_words(image),
                         "361F0000 01EA0000 00EA0000 00E80000 01E80000 22EA0004 22F903FD 40000028 20FF03FB 36000001")
        self.assertEqual(image.config.ccr, {"PSC": 0, "REP": 255, "END0": 9, "END1": 0})
        self.assertEqual(image.config.icr,
                         {"IFIFO": 1, "IAUTO": 1, "IRSH": 1, "IBLOCK": 0, "IBASE": 0, "ISHIFT": 0, "ILIMIT": 0})
        self.assertEqual(image.config.ocr_value, 0)
        # two frames of four bytes, as test_ptmc_interp.DvpCaptureTest runs the array of the driver
        pins = ptmc_programs.dvp_pins(ptmc_programs.dvp_slots((0x11, 0x22, 0x33, 0x44), (0xA1, 0xA2, 0xA3, 0xA4)))
        result = k.run(image, limit=17 * ptmc_programs.DVP_PERIOD, entry=EntryState(x=7), pins=pins)
        pushed = [(obs.tick, obs.ififo_pushed) for obs in result.trace if obs.ififo_pushed is not None]
        self.assertEqual(pushed, [(47, 0x44332211), (111, 0xA4A3A2A1)])
        self.assertEqual(result.outcome, Unfinished(17 * ptmc_programs.DVP_PERIOD))
        # `frames` is exported: one frame is counted by tick 62, the second by tick 126
        self.assertEqual([result.trace[tick].pub for tick in (61, 62, 126)], [(7,), (8,), (9,)])


class HandConfigTest(unittest.TestCase):
    """The reader of the configuration a source writes for a program."""

    def hand(self, name: str, words: int) -> ptmc_corpus.Hand:
        program = next(program for program in ptmc_corpus.CORPUS if program.name == name)
        return ptmc_corpus.hand_config(program, words)

    def test_the_members_given_to_the_hal(self):
        # example/hal/ptm/ptm_io/src/main.c: io.ififo_en, iauto, irsh = 1, ibase = 0, ilimit = 8; cfg.end0 = 1
        hand = self.hand("sample", 2)
        written = {name: value for name, value in hand.fields.items() if value}
        self.assertEqual(written, {"IFIFO": 1, "IAUTO": 1, "IRSH": 1, "ILIMIT": 8, "END0": 1})
        self.assertEqual(hand.core, 0)
        self.assertEqual(set(hand.lines), {"IFIFO", "IAUTO", "IRSH", "IBASE", "ILIMIT", "PSC", "REP", "END0", "END1"})

    def test_a_variable_given_to_two_handles_keeps_what_was_assigned_before(self):
        # example/hal/ptm/ptm_multi/src/main.c: cfg goes to the master, then rep and end0 are assigned again
        # and it goes to the helper, on core 1
        master, helper = self.hand("master", 3), self.hand("helper", 3)
        self.assertEqual((master.core, master.fields["REP"], master.fields["END0"]), (0, 0, 2))
        self.assertEqual((helper.core, helper.fields["REP"], helper.fields["END0"]), (1, 255, 2))
        self.assertEqual(helper.lines["PSC"], master.lines["PSC"])
        self.assertGreater(helper.lines["REP"], master.lines["REP"])
        # the program loaded after the fault gets the END0 assigned after it
        self.assertGreater(self.hand("recovery", 2).lines["END0"], self.hand("fault", 2).lines["END0"])

    def test_the_registers_a_driver_writes_itself(self):
        # drv_dcmi.c: END0 is sizeof(core_code) / 4 - 1, the program goes to PTM1_CORE1_TCM
        hand = self.hand("DVP capture", 10)
        written = {name: value for name, value in hand.fields.items() if value}
        self.assertEqual(written, {"END0": 9, "REP": 255, "IRSH": 1, "IAUTO": 1, "IFIFO": 1})
        self.assertEqual(hand.core, 1)
        self.assertEqual(self.hand("DVP capture", 7).fields["END0"], 6)

    def test_core_init_clears_what_the_handle_held(self):
        # drivers/hal/bf0_hal_ptm.c, HAL_PTM_CoreInit(): memset of Init and IoInit.  No source of the tree
        # claims a core a second time without describing its IO again, so the case is written out here.
        text = """
            PTM_CoreCfgTypeDef cfg = {0};
            PTM_IoFifoInitTypeDef io = {0};
            ptm_core.core = 2U;
            HAL_PTM_CoreInit(&ptm_core);
            io.ofifo_en = 1;
            HAL_PTM_CoreConfigIo(&ptm_core, &io);
            cfg.end0 = 3;
            HAL_PTM_CoreConfig(&ptm_core, &cfg);
            HAL_PTM_CoreLoadCode(&ptm_core, first, sizeof(first));
            HAL_PTM_CoreStart(&ptm_core);
            HAL_PTM_CoreInit(&ptm_core);
            cfg.end0 = 1;
            HAL_PTM_CoreConfig(&ptm_core, &cfg);
            HAL_PTM_CoreLoadCode(&ptm_core, second, sizeof(second));
        """
        with tempfile.TemporaryDirectory() as folder:
            source = os.path.join(folder, "main.c")
            with open(source, "w", encoding="utf-8") as stream:
                stream.write(text)
            first, second = (ptmc_corpus.hand_config(ptmc_corpus.Program(array, source, array, None, Ending.LAST), 4)
                             for array in ("first", "second"))
        self.assertEqual((first.core, first.fields["OFIFO"], first.fields["END0"]), (2, 1, 3))
        self.assertEqual((second.core, second.fields["OFIFO"], second.fields["END0"]), (2, 0, 1))
        self.assertEqual(set(second.lines), {"END0"})


class GoldenFileTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.golden = ptmc_programs.load_golden()

    def test_words_compiled_from_another_initializer_are_not_used(self):
        source, array = ptmc_programs.PTM_MACRO_C, "program_loop"
        key = f"{source.replace(os.sep, '/')}:{array}"
        _fingerprint, words = self.golden["programs"][key]
        self.assertEqual(ptmc_programs.golden_words(self.golden, source, array), words)
        stale = {"header": self.golden["header"], "programs": {key: ("0" * 64, words)}}
        with self.assertRaisesRegex(LookupError, "initializer"):
            ptmc_programs.golden_words(stale, source, array)
        with self.assertRaisesRegex(LookupError, "ptm_ins.h"):
            ptmc_programs.golden_words({"header": "0" * 64, "programs": self.golden["programs"]}, source, array)
        with self.assertRaisesRegex(LookupError, "not in the golden file"):
            ptmc_programs.golden_words(self.golden, source, "program_straight_2")

    def test_the_fingerprint_follows_the_code_and_not_its_comments(self):
        text = ptmc_sources.read_text(ptmc_sources.ptm_ins_h())
        self.assertEqual(ptmc_programs.header_fingerprint(text), self.golden["header"])
        self.assertEqual(ptmc_programs.header_fingerprint(text + "\n/* a comment */\n\n"), self.golden["header"])
        changed = text.replace("#define OP_ADD", "#define OP_ADD_RENAMED", 1)
        self.assertNotEqual(changed, text)
        self.assertNotEqual(ptmc_programs.header_fingerprint(changed), self.golden["header"])

    def test_the_compiler_cuts_the_address_the_model_refuses(self):
        # the corpus writes the address the macro makes of 0xDEADBEEF; the model does not encode the original
        fault = next(program for program in ptmc_corpus.CORPUS if program.name == "fault")
        self.assertEqual(k.hex_words(pipeline.build(fault.unit)), "97AB6FBB 00000000")
        with self.assertRaises(ValueError):
            ptmc_programs.words(fault.source, fault.array)


if __name__ == "__main__":
    unittest.main()
