#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Compiler output, diagnostic locations and file encodings."""

from __future__ import annotations

import io
import os
import sys
import tempfile
import types
import unittest
from unittest import mock

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "tools"))
sys.path.insert(0, HERE)

import ptmc_front as front  # noqa: E402

from ptmc import asm  # noqa: E402
from ptmc import driver  # noqa: E402
from ptmc import frontend  # noqa: E402
from ptmc import pipeline  # noqa: E402
from ptmc.diag import PtmcError  # noqa: E402
from ptmc.kernel import interp as source_interp  # noqa: E402
from ptmc.machine import interp as machine_interp  # noqa: E402
from ptmc.machine.env import Finished  # noqa: E402
from ptmc.machine.env import ScriptedEnv  # noqa: E402
from ptmc.machine.params import Params  # noqa: E402
from ptmc.machine.state import EntryState  # noqa: E402

CAM = front.read("cam.ptm")
#: A source whose two pub variables are one constant in C (E1003), with a character outside ASCII in a comment.
CLASH = "proc p() {\n    pub let a: u32 in X\n    pub let A: u32 in Y\n    a += 1  // é\n    A += 1\n}\n" \
        "instance main = p() on core 0\n"


def refused(text: str, file: str = "test.ptm") -> PtmcError:
    try:
        driver.compile_source(text, file)
    except PtmcError as error:
        return error
    raise AssertionError(f"compiled:\n{text}")


class CompileTest(unittest.TestCase):
    def test_output_files_and_listing_source_column(self):
        files = driver.compile_source(CAM, "cam.ptm")
        self.assertIn("\n; variables: frames = X (pub)\n", files["cam.ptm.lst"])
        self.assertEqual(list(files), ["cam.ptm.c", "cam.ptm.h", "cam.ptm.lst"])
        self.assertIn("rx.sample(d)", files["cam.ptm.lst"])


class CheckTest(unittest.TestCase):
    def test_a_good_source_passes_and_a_bad_one_reports_every_error(self):
        driver.check_source(CAM, "cam.ptm")
        text = front.program("idle nothing\nlet x: u16 in X")
        with self.assertRaises(PtmcError) as raised:
            driver.check_source(text, "test.ptm")
        self.assertEqual(raised.exception.codes, ("E0801", "E0813"))

    def test_the_check_includes_the_names_of_the_c_side(self):
        with self.assertRaises(PtmcError) as raised:
            driver.check_source(CLASH, "clash.ptm")
        self.assertEqual(raised.exception.codes, ("E1003",))


class RenderTest(unittest.TestCase):
    def test_a_diagnostic_of_the_generated_files_shows_its_source_lines(self):
        error = refused(CLASH, "/work/clash.ptm")
        rendered = driver.render_error(error, CLASH, "/work/clash.ptm")
        self.assertIn("clash.ptm:3:5", rendered)
        self.assertIn("pub let A: u32 in Y", rendered)
        self.assertIn("clash.ptm:2:5", rendered)

    def test_a_diagnostic_inside_the_standard_library_shows_its_line(self):
        text = front.program("let t = rise(p)\nstatic_assert(now - t == 3cyc)", params="p: In<1>", bind="p = CH3")
        rendered = driver.render_error(refused(text), text, "test.ptm")
        self.assertIn(" --> ptmc/std.ptm:7:5", rendered)
        self.assertIn("    wait p == 1", rendered)


class FilesTest(unittest.TestCase):
    def test_any_line_ending_reads_as_the_same_source(self):
        with tempfile.TemporaryDirectory() as work:
            paths = []
            for ending in ("\n", "\r\n"):
                path = os.path.join(work, f"{len(ending)}.ptm")
                with open(path, "wb") as stream:
                    stream.write(CAM.replace("\n", ending).encode("utf-8"))
                paths.append(path)
            texts = [driver.read_source(path) for path in paths]
        self.assertEqual(texts, [CAM, CAM])

    def test_a_byte_order_mark_is_no_part_of_the_source(self):
        with tempfile.TemporaryDirectory() as work:
            path = os.path.join(work, "cam.ptm")
            with open(path, "wb") as stream:
                stream.write(b"\xef\xbb\xbf" + CAM.replace("\n", "\r\n").encode("utf-8"))
            text = driver.read_source(path)
        self.assertEqual(text, CAM)
        self.assertEqual(driver.compile_source(text, path), driver.compile_source(CAM, "cam.ptm"))


class ReviewRegressionTest(unittest.TestCase):
    def test_builtin_set_intrinsics_compile_and_match_interpreters(self):
        expected = {
            "nop": 0x12345678,
            "rev32": 0x1E6A2C48,
            "rev16": 0x2C481E6A,
            "rev8": 0x482C6A1E,
            "accum": 0x12345678 + 0x00000100,
        }
        for op, want in expected.items():
            with self.subTest(op=op):
                src = (
                    "proc p() {\n"
                    "    pub let x: u32 in X\n"
                    "    pub let y: u32 in Y\n"
                    f"    y = {op}(x)\n"
                    "}\n"
                    "instance i = p()\n"
                )
                unit = frontend.translate(src, f"{op}.ptm")
                image = pipeline.build(unit, dynamic=True)
                entry = EntryState(x=0x12345678, y=0x00000100)
                cfg = image.config
                m = machine_interp.run(image.words, cfg.ccr_value, cfg.icr_value, cfg.ocr_value,
                                       entry, ScriptedEnv(), 32)
                s = source_interp.run(unit, entry, ScriptedEnv(), 32)
                self.assertIsInstance(m.outcome, Finished)
                self.assertEqual(m.final.y, want)
                self.assertEqual(s.final.y, want)

    def test_unsupported_compiler_params_raise_value_error_not_internal_error(self):
        cases = [
            (Params(compare_signed=True),
             "proc p() {\n  pub let a: u32 in X\n  pub let b: u32 in Y\n  pub let x: u16 in A\n"
             "  x = 0\n  if a < b { x = 1 }\n}\ninstance i = p()\n"),
            (Params(compare_rn_first=False),
             "proc p() {\n  pub let a: u32 in X\n  pub let b: u32 in Y\n  pub let x: u16 in A\n"
             "  x = 0\n  if a < b { x = 1 }\n}\ninstance i = p()\n"),
            (Params(dec_when_not_taken=False),
             "proc p() {\n  pub let n: u16 in B\n  pub let x: u32 in X\n  x = 0\n"
             "  if n-- != 0 { x = 1 }\n}\ninstance i = p()\n"),
            (Params(half_write_keeps_other_half=False),
             "proc p() {\n  pub let x: u32 in X\n  x = 0x12345678\n}\ninstance i = p()\n"),
            (Params(tcm_index_global=True),
             "proc p() in ram {\n  pub let x: u32 in X\n  x = 1\n}\ninstance i = p()\n"),
        ]
        for params, src in cases:
            with self.subTest(params=params):
                with self.assertRaises(ValueError):
                    driver.compile_source(src, "p.ptm", params=params)

    def test_ram_enter_switch_jump_counts_ram_fetch_lower_bound(self):
        # At PSC=0 and fetch_hclk=6, ENTER (JMP_TCMn in RAM) takes at least 6 cycles,
        # plus 1 cycle for `x = 1` in TCM = 7 cycles lower bound.
        src = (
            "proc p() in ram {\n"
            "    pub let x: u32 in X\n"
            "    let t = now\n"
            "    let f = now\n"
            "    x = 1\n"
            "    static_assert(now - f == 1cyc)\n"
            "    static_assert(now - t >= 7cyc)\n"
            "    x = 2\n"
            "}\n"
            "instance i = p()\n"
        )
        driver.compile_source(src, "enter.ptm", dynamic=True)
        too_high = src.replace(">= 7cyc", ">= 8cyc")
        with self.assertRaises(PtmcError) as raised:
            driver.compile_source(too_high, "enter.ptm")
        self.assertEqual(raised.exception.codes, ("E0601",))

    def test_asm_deep_nesting_and_overlong_operand_report_asm_error(self):
        cases = (
            f"K = {'(' * 200}1{')' * 200}\nSET X = ZERO + K\n",
            f"K = {'-' * 200}1\nSET X = ZERO + K\n",
            f"JMP +0 if IN{'9' * 5000} == 1\n",
            f"JMP TCM{'9' * 5000}\n",
            f"IO OUT{'9' * 5000}_H\n",
            f"SET X = ZERO + {'9' * 5000}\n",
            f"K = {'9' * 5000}\nSET X = ZERO + K\n",
        )
        for text in cases:
            with self.subTest(text=text[:24]):
                with self.assertRaises(asm.AsmError):
                    asm.assemble(text)

    def test_scons_actions_catch_write_oserror(self):
        from build import ptm as scons_ptm

        with tempfile.TemporaryDirectory() as work:
            ptm_src = os.path.join(work, "a.ptm")
            pasm_src = os.path.join(work, "b.pasm")
            with open(ptm_src, "w", encoding="utf-8") as stream:
                stream.write("proc p() { pub let x: u32 in X\n x = 1 }\ninstance i = p()\n")
            with open(pasm_src, "w", encoding="utf-8") as stream:
                stream.write("SET X = ZERO + 1\n")
            out_ptm = types.SimpleNamespace(abspath=os.path.join(work, "a.ptm.c"))
            out_pasm = types.SimpleNamespace(abspath=os.path.join(work, "b.pasm.c"))
            src_ptm = types.SimpleNamespace(abspath=ptm_src)
            src_pasm = types.SimpleNamespace(abspath=pasm_src)

            err_buf = io.StringIO()
            with mock.patch.object(driver, "write_files", side_effect=OSError("disk full")), \
                    mock.patch.object(sys, "stderr", err_buf):
                rc = scons_ptm._generate([out_ptm], [src_ptm], None)
            self.assertEqual(rc, 1)
            self.assertIn("disk full", err_buf.getvalue())

            from ptmc import files as asm_files

            err_buf = io.StringIO()
            with mock.patch.object(asm_files, "write_files", side_effect=OSError("read-only")), \
                    mock.patch.object(sys, "stderr", err_buf):
                rc = scons_ptm._assemble([out_pasm], [src_pasm], None)
            self.assertEqual(rc, 1)
            self.assertIn("read-only", err_buf.getvalue())


if __name__ == "__main__":
    unittest.main()
