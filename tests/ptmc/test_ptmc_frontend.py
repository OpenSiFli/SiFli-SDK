#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Compare compiled examples with reference units and exercise source-level diagnostics."""

from __future__ import annotations

import os
import sys
import unittest

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "tools"))
sys.path.insert(0, HERE)

import ptmc_corpus  # noqa: E402
import ptmc_front as front  # noqa: E402

from ptmc import frontend  # noqa: E402
from ptmc import pipeline  # noqa: E402

#: Source file of each program of ``ptmc_corpus.CORPUS``, in its order.
CORPUS_FILES = ("cam.ptm", "straight.ptm", "counting.ptm", "delay.ptm", "sample.ptm", "master.ptm", "helper.ptm",
                "fault.ptm", "recovery.ptm", "doc_counting.ptm")


def product(image):
    return image.words, image.config, image.core


class CamTest(unittest.TestCase):
    def test_cam_without_its_own_rise_and_fall_takes_them_from_the_standard_library(self):
        text = front.read("cam.ptm")
        own = frontend.translate(text, "cam.ptm")
        std = frontend.translate("\n" * 10 + text[text.index("proc dvp8"):], "cam.ptm")
        self.assertEqual(product(pipeline.build(std)), product(pipeline.build(own)))
        self.assertEqual(std.proc.body[1].body[1].loc.file, frontend.STD_FILE)


class CorpusTest(unittest.TestCase):
    def test_the_ten_programs_as_source_files(self):
        self.assertEqual(len(CORPUS_FILES), len(ptmc_corpus.CORPUS))
        for name, program in zip(CORPUS_FILES, ptmc_corpus.CORPUS):
            unit = frontend.translate(front.read(name), name)
            self.assertEqual(product(pipeline.build(unit)), product(pipeline.build(program.unit)), name)


class DiagnosticTest(unittest.TestCase):
    def test_every_error_of_a_file_is_reported_at_once(self):
        text = front.program("idle nothing\nlet x: u16 in X\nif rx.full == 1 { idle 1 }",
                             bind=front.BIND.replace("p = CH0", "p = CH16"))
        self.assertEqual(front.codes(text), ("E0801", "E0813", "E0807", "E0903"))


if __name__ == "__main__":
    unittest.main()
