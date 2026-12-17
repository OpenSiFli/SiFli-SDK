#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Diagnostics as text (``ptmc.render``): snapshots of the front end's and the kernel's diagnostics."""

from __future__ import annotations

import dataclasses
import os
import sys
import textwrap
import unittest

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "tools"))
sys.path.insert(0, HERE)

import ptmc_front as front  # noqa: E402

from ptmc import frontend  # noqa: E402
from ptmc import pipeline  # noqa: E402
from ptmc import render  # noqa: E402
from ptmc.diag import Diagnostic  # noqa: E402
from ptmc.diag import Loc  # noqa: E402
from ptmc.diag import Note  # noqa: E402
from ptmc.diag import PtmcError  # noqa: E402


def rendered(text: str) -> str:
    """Every diagnostic of translating and building ``text``, as text."""
    try:
        pipeline.build(frontend.translate(text, front.FILE))
    except PtmcError as error:
        return render.render_all(error.diagnostics, frontend.sources(text, front.FILE))
    raise AssertionError(f"accepted:\n{text}")


def snapshot(text: str) -> str:
    return textwrap.dedent(text).strip("\n")


class RenderTest(unittest.TestCase):
    def test_a_diagnostic_with_a_hint(self):
        self.assertEqual(rendered(front.program("if rx.full == 1 { idle 1 }")), snapshot("""
            error[E0807]: the IFIFO flag `rx.full` can be waited for, not tested: the status of a FIFO is a WAIT source, and a JMP has no FIFO operand
             --> test.ptm:2:4
              |
            2 | if rx.full == 1 { idle 1 }
              |    ^^^^^^^
              = hint: wait for it: `wait rx.full == b`
            """))

    def test_every_call_an_inlined_position_was_reached_through(self):
        text = front.program("two(p)",
                             before="fn two(p: In<1>) {\n  inner(p)\n}\nfn inner(p: In<1>) {\n  wait x == p\n}")
        self.assertEqual(rendered(text), snapshot("""
            error[E0801]: `x` is not defined
             --> test.ptm:5:8
              |
            5 |   wait x == p
              |        ^
            note: in `inner`, called here
             --> test.ptm:2:3
              |
            2 |   inner(p)
              |   --------
            note: in `two`, called here
             --> test.ptm:8:1
              |
            8 | two(p)
              | ------
            """))

    def test_several_diagnostics_and_a_tab(self):
        self.assertEqual(rendered(front.program("x = = 1\n\tidle 1 $")), snapshot("""
            error[E0703]: expected an expression, found `=`
             --> test.ptm:2:5
              |
            2 | x = = 1
              |     ^

            error[E0701]: '$' starts no token of the language
             --> test.ptm:3:9
              |
            3 |     idle 1 $
              |            ^
            """))

    def test_the_gutter_is_as_wide_as_the_largest_line_number(self):
        text = front.program("\n" * 8 + "idle nothin", before="const nothing = 1")
        self.assertEqual(rendered(text), snapshot("""
            error[E0801]: `nothin` is not defined
              --> test.ptm:11:6
               |
            11 | idle nothin
               |      ^^^^^^
               = hint: did you mean `nothing`?
            """))

    def test_the_words_of_a_proc_too_large_are_a_table(self):
        body = "\n".join(["idle 1"] * 13) + "\nlet t = rise(p)\nif p == 1 { idle 1 }"
        output = rendered(front.program(body, params="p: In<1>", bind="p = CH0", place="tcm"))
        self.assertIn("error[E0401]", output)
        self.assertIn("note: where the words go, in test.ptm", output)
        self.assertEqual(output.count("let t = rise(p)       in `rise`"), 2)
        self.assertIn("17 | 1 word: end marker", output)

    def test_a_table_for_each_run_of_one_file_and_the_other_notes_as_they_are(self):
        notes = (Note("1 word: tick", Loc("a.ptm", 2, 1)), Note("1 word: tick", Loc("b.ptm", 9, 1)),
                 Note("plain", None), Note("1 word: end marker", Loc("b.ptm", 12, 1)))
        found = Diagnostic("E0401", "too large", Loc("a.ptm", 1, 1), notes)
        self.assertEqual(render.render(found, {"b.ptm": "x\n" * 8 + "  idle 1\n"}), snapshot("""
            error[E0401]: too large
              --> a.ptm:1:1
            note: where the words go, in a.ptm
               |
             2 | 1 word: tick
            note: where the words go, in b.ptm
               |
             9 | 1 word: tick        idle 1
            12 | 1 word: end marker
               = note: plain
            """))
        # another number keeps a note with a position as a source excerpt
        self.assertNotIn("where the words go", render.render(dataclasses.replace(found, code="E0101"), {}))

    def test_a_position_without_source_text(self):
        found = Diagnostic("E0101", "no source", Loc("gone.ptm", 3, 4), (Note("plain", None),), "try it")
        self.assertEqual(render.render(found, {}), snapshot("""
            error[E0101]: no source
             --> gone.ptm:3:4
              = note: plain
              = hint: try it
            """))
        found = Diagnostic("E0101", "hand built", Loc("gone.ptm", 0, 0))
        self.assertEqual(render.render(found, {"gone.ptm": "idle 1\n"}), "error[E0101]: hand built\n --> gone.ptm:0:0")


class ExtentTest(unittest.TestCase):
    def test_what_is_underlined(self):
        cases = [("rx.clear() + 1", 1, 10), ("rise(pclk[0]) x", 1, 13), ("a.b.c d", 1, 5), ("x <<= 1", 3, 3),
                 ("0x1F + 2", 1, 4), ("f(a", 1, 1), ("a  b", 2, 1), ("a", 5, 1), ("+ 1", 1, 1), ("x--", 2, 2)]
        for line, col, width in cases:
            self.assertEqual(render.extent(line, col), width, (line, col))


if __name__ == "__main__":
    unittest.main()
