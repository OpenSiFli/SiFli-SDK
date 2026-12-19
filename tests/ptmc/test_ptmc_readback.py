#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Generated C and deliberately altered instructions, fields and RAM patches."""

from __future__ import annotations

import os
import sys
import unittest
from unittest import mock

HERE = os.path.dirname(os.path.realpath(__file__))
ROOT = os.path.realpath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "tools"))
sys.path.insert(0, HERE)

import ptmc_corpus  # noqa: E402

from ptmc import artifacts  # noqa: E402
from ptmc import driver  # noqa: E402
from ptmc import frontend  # noqa: E402
from ptmc import pipeline  # noqa: E402
from ptmc.diag import InternalError  # noqa: E402
from ptmc.diag import PtmcError  # noqa: E402
from ptmc.diag import TranslationError  # noqa: E402
from ptmc.verify import readback  # noqa: E402

#: A proc in RAM: the buffer, its copy and the halves of its address in the entry.
BLINK = "proc blink(q: Out<1>) in ram {\n    loop {\n        q = toggle\n        idle 99\n    }\n}\n\n" \
        "instance b = blink(q = CH0)\n"
#: A proc in the TCM with fields of ICR and OCR other than 0.
SHIFT = ("proc s(d: In<4>, rx: ShiftIn<dir = Right, push_every = 8, block = true>, q: Out<1>) {\n"
         "    pub let n: u16\n    loop {\n        rx.sample(d)\n        n += 1\n        q = toggle\n    }\n}\n\n"
         "instance i = s(d = CH[4..8], q = CH9)\n")


def generated(text: str, file: str):
    """The image of ``text`` and the ``.c`` and ``.h`` the generator makes of it."""
    lowered = frontend.lower(text, file)
    image = pipeline.build(lowered.unit)
    stem = file[:-len(".ptm")]
    files = artifacts.generate(lowered.unit, image, stem, frontend.sources(text, file), lowered.placed)
    return image, files[f"{stem}.ptm.c"], files[f"{stem}.ptm.h"], stem


class ReadbackTest(unittest.TestCase):
    def setUp(self):
        self.ram = generated(BLINK, "blink.ptm")
        self.tcm = generated(SHIFT, "shift.ptm")

    def refused(self, item: str, case, source: str = None, header: str = None) -> TranslationError:
        image, c_text, h_text, stem = case
        with self.assertRaises(TranslationError) as raised:
            readback.check(c_text if source is None else source, h_text if header is None else header, image, stem)
        self.assertEqual((raised.exception.check, raised.exception.item), ("readback", item), str(raised.exception))
        return raised.exception

    def replaced(self, text: str, old: str, new: str) -> str:
        self.assertEqual(text.count(old), 1, old)
        return text.replace(old, new)

    def test_the_generated_files_read_back_as_the_image(self):
        for case in (self.ram, self.tcm):
            image, c_text, h_text, stem = case
            readback.check(c_text, h_text, image, stem)
        self.assertTrue(self.ram[0].patches)
        self.assertTrue(self.tcm[0].config.icr["IFIFO"])
        for number, program in enumerate(ptmc_corpus.CORPUS):
            with self.subTest(program=program.name):
                image = pipeline.build(program.unit)
                files = artifacts.generate(program.unit, image, f"c{number}")
                readback.check(files[f"c{number}.ptm.c"], files[f"c{number}.ptm.h"], image, f"c{number}")

    def test_a_fill_with_the_halves_exchanged_or_one_word_off(self):
        # the defects of the generator itself, as a build meets them
        def halves(patch):
            return f"    code[{patch.address}] |= (ram + {4 * patch.target}U) {'& 0xFFFFU' if patch.high else '>> 16'};"

        def next_word(patch):
            return f"    code[{patch.address}] |= (ram + {4 * patch.target + 4}U) {'>> 16' if patch.high else '& 0xFFFFU'};"

        for fill in (halves, next_word):
            with self.subTest(fill=fill.__name__):
                with mock.patch.object(artifacts, "_fill", fill):
                    with self.assertRaises(InternalError) as raised:
                        driver.compile_source(BLINK, "blink.ptm")
                self.assertNotIsInstance(raised.exception, PtmcError)
                self.assertIn("readback check, fill", str(raised.exception))

    def test_a_fill_of_another_form_or_another_word(self):
        source = self.ram[1]
        self.refused("fill", self.ram, self.replaced(source, "code[1] |= (ram + 0U) >> 16;", "code[1] |= ram >> 16;"))
        self.refused("fill", self.ram, self.replaced(source, "code[1] |= (ram + 0U) >> 16;",
                                                     "code[2] |= (ram + 0U) >> 16;"))
        self.refused("fill", self.ram, self.replaced(source, "    code[1] |= (ram + 0U) >> 16;\n", ""))
        self.refused("fill", self.ram, self.replaced(source, "code[1] |= (ram + 0U) >> 16;",
                                                     "code[1] |= (ram + 2U) >> 16;"))

    def test_a_word_of_the_tcm_or_of_the_buffer(self):
        image, source = self.ram[0], self.ram[1]
        word = f"0x{image.words[2]:08X}U,"
        self.refused("words", self.ram, self.replaced(source, word, f"0x{image.words[2] ^ 1:08X}U,"))
        ram = f"0x{image.ram[1]:08X}U,"
        self.refused("ram", self.ram, self.replaced(source, ram, f"0x{image.ram[1] + 1:08X}U,"))
        # a word left out, the size constant still saying all of them
        line = next(line for line in source.split("\n") if line.startswith(f"    0x{image.words[3]:08X}U,"))
        self.refused("words", self.ram, self.replaced(source, line + "\n", ""))

    def test_the_sizes_the_load_uses(self):
        image, source, header = self.ram[0], self.ram[1], self.ram[2]
        tcm = f"PTMP_B_TCM_WORDS                 {len(image.words)}U"
        self.refused("words", self.ram, header=self.replaced(header, tcm, tcm.replace(f"{len(image.words)}U", "5U")))
        self.refused("load", self.ram, self.replaced(source, "HAL_PTM_CoreLoadCode(hcore, code,",
                                                     "HAL_PTM_CoreLoadCode(hcore, s_code,"))
        self.refused("ram", self.ram, self.replaced(source, "static uint32_t s_ram[PTMP_B_RAM_WORDS];",
                                                    "static uint32_t s_ram[PTMP_B_TCM_WORDS];"))
        self.refused("ram", self.ram, self.replaced(source, "i < PTMP_B_RAM_WORDS; i++",
                                                    "i < PTMP_B_TCM_WORDS; i++"))

    def test_the_configuration(self):
        image, source = self.tcm[0], self.tcm[1]
        ibase = f".ibase    = {image.config.icr['IBASE']}U,"
        self.refused("icr/ocr", self.tcm, self.replaced(source, ibase, ".ibase    = 0U,"))
        # the values of two members exchanged, as a generator that prints each on the member of the other
        ilimit, olimit = image.config.icr["ILIMIT"], image.config.ocr["OLIMIT"]
        self.assertNotEqual(ilimit, olimit)
        swapped = self.replaced(source, f".ilimit   = {ilimit}U,", f".ilimit   = {olimit}U,")
        swapped = self.replaced(swapped, f".olimit   = {olimit}U,", f".olimit   = {ilimit}U,")
        self.refused("icr/ocr", self.tcm, swapped)
        self.refused("icr/ocr", self.tcm, self.replaced(source, ".iblock", ".irsh  "))
        self.refused("ccr", self.tcm, self.replaced(source, f".end0 = {image.config.ccr['END0']}U,", ".end0 = 9U,"))
        self.refused("config", self.tcm, self.replaced(source, "HAL_PTM_CoreConfigIo(hcore, &s_io_cfg)",
                                                       "HAL_PTM_CoreConfigIo(hcore, &s_io_init)"))


if __name__ == "__main__":
    unittest.main()
