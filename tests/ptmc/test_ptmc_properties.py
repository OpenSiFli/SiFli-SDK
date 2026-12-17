#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Check reachability and instruction counts on programs with deep nests and long jumps."""

from __future__ import annotations

import collections
import os
import sys
import unittest
from typing import Set

HERE = os.path.dirname(os.path.realpath(__file__))
ROOT = os.path.realpath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "tools"))
sys.path.insert(0, HERE)

import ptmc_generate  # noqa: E402

from ptmc import pipeline  # noqa: E402
from ptmc.kernel import rules  # noqa: E402
from ptmc.kernel.rules import Ending  # noqa: E402
from ptmc.machine import isa  # noqa: E402
from ptmc.machine.isa import Cond  # noqa: E402
from ptmc.machine.isa import Reg  # noqa: E402

SEED = 0x50544D35
PROGRAMS = 40
#: Words a generated proc can take: more than a core holds, so that long jumps and deep nests occur.
WINDOW = 48


def is_unconditional(jump: isa.Jmp) -> bool:
    return (jump.rn, jump.cond, jump.rm) == (Reg.ZERO, Cond.EQ, Reg.ZERO)


class LayoutPropertyTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.units = list(ptmc_generate.units(SEED, PROGRAMS, WINDOW))
        cls.images = [pipeline.build(unit, WINDOW) for unit in cls.units]

    def each(self):
        for number, (unit, image) in enumerate(zip(self.units, self.images)):
            with self.subTest(program=number):
                yield unit, image

    def test_the_layout_takes_the_words_the_cost_rules_count(self):
        for unit, image in self.each():
            form = rules.shape(unit.proc)
            self.assertEqual(len(image.words), form.words)
            self.assertEqual(len(image.words), len(image.origins))
            self.assertEqual(image.shape, form)
            shares = {share.path: share.words for share in rules.breakdown(unit.proc)}
            self.assertEqual(dict(collections.Counter(origin.path for origin in image.origins)), shares)
            if form.ending is not Ending.WRAP:
                self.assertEqual(form.words, rules.words(unit.proc.body) + (form.ending is Ending.MARKER))

    def test_every_instruction_is_reached_and_control_leaves_at_the_end_address_only(self):
        for _unit, image in self.each():
            count = len(image.words)
            ending = image.shape.ending
            end0 = image.config.ccr["END0"]
            self.assertEqual(end0, 0 if ending is Ending.NEVER else count - 1)
            self.assertEqual(image.config.ccr["REP"], 255 if ending is Ending.WRAP else 0)
            reached: Set[int] = set()
            todo = [0]
            while todo:
                address = todo.pop()
                if address in reached:
                    continue
                self.assertTrue(0 <= address < count, f"control reaches address {address} of {count}")
                reached.add(address)
                ins = isa.decode(image.words[address])
                if ending is not Ending.NEVER and address == end0:
                    # the task ends after this instruction, or starts again
                    self.assertNotIsInstance(ins, isa.Jmp)
                    todo += [0] if ending is Ending.WRAP else []
                elif isinstance(ins, isa.Jmp):
                    todo.append(address + ins.tgt.off)
                    if not is_unconditional(ins):
                        todo.append(address + 1)
                else:
                    todo.append(address + 1)
            self.assertEqual(reached, set(range(count)))


if __name__ == "__main__":
    unittest.main()
