#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Compare the machine model with ptm_ins.h and its golden vectors.

PTMC_TEST_PTM_INS_H selects a different header. Regenerate reviewed vectors
with python tests/ptmc/regen_golden.py in the SDK environment.
"""

from __future__ import annotations

import dataclasses
import os
import shutil
import sys
import tempfile
import unittest
from unittest import mock

HERE = os.path.dirname(os.path.realpath(__file__))
ROOT = os.path.realpath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "tools"))
sys.path.insert(0, HERE)

from ptmc.machine import disasm  # noqa: E402
from ptmc.machine import isa  # noqa: E402

import ptmc_macros  # noqa: E402
import ptmc_sources  # noqa: E402

#: Seed and size of the calls only the cross compiler layer sees.
CROSS_SEED = 0x50544D34
CROSS_RANDOM_PER_MACRO = 32

NO_TOOLCHAIN = (
    "arm-none-eabi-gcc / arm-none-eabi-objcopy are not on PATH: the macros were not evaluated by a "
    "compiler in this run, only the golden vectors were compared"
)


def swap_fields(cls: type, first: str, second: str):
    """A copy of ``isa.FORMATS`` with the bit positions of two fields of one instruction exchanged."""
    formats = []
    for fmt in isa.FORMATS:
        if fmt.cls is cls:
            place = {field.name: (field.hi, field.lo) for field in fmt.fields}
            place[first], place[second] = place[second], place[first]
            fields = tuple(
                dataclasses.replace(field, hi=place[field.name][0], lo=place[field.name][1])
                for field in fmt.fields
            )
            fmt = isa.Format(fmt.cls, fmt.fixed, fields)
        formats.append(fmt)
    return tuple(formats)


def edited_copy(directory: str, source: str, old: str, new: str) -> str:
    """Copy a header into ``directory`` with one occurrence of ``old`` replaced; returns the path."""
    text = ptmc_sources.read_text(source)
    if text.count(old) != 1:
        raise ValueError(f"{old!r} occurs {text.count(old)} times in {source}")
    path = os.path.join(directory, os.path.basename(source))
    with open(path, "w", encoding="utf-8") as stream:
        stream.write(text.replace(old, new))
    return path


class GoldenVectorTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.golden = ptmc_macros.load_golden()
        cls.header = ptmc_sources.read_text(ptmc_sources.ptm_ins_h())

    def test_the_header_has_the_eight_macros_with_their_parameters(self):
        declared = {name: params for name, (params, _source) in ptmc_sources.function_macros(self.header).items()}
        self.assertEqual(declared, ptmc_macros.SIGNATURES)

    def test_the_macros_are_the_ones_the_vectors_were_taken_from(self):
        self.assertEqual(
            ptmc_macros.stale_fingerprints(self.header, self.golden), [],
            "these macros of ptm_ins.h changed since the golden vectors were generated; "
            "update the model, then run tests/ptmc/regen_golden.py",
        )

    def test_the_vectors_cover_the_ends_of_every_parameter_of_every_macro(self):
        calls = {(macro, args) for macro, args, _word in self.golden["vectors"]}
        self.assertEqual(set(ptmc_macros.boundary_calls()) - calls, set())
        self.assertEqual({macro for macro, _args in calls}, set(ptmc_macros.SIGNATURES))

    def test_the_model_gives_the_word_of_every_vector(self):
        self.assertEqual(ptmc_macros.model_mismatches(self.golden["vectors"]), [])

    def test_the_word_of_every_vector_decodes_to_its_instruction(self):
        for macro, args, word in self.golden["vectors"]:
            self.assertEqual(isa.decode(word), ptmc_macros.instruction(macro, args),
                             ptmc_macros.call_text(macro, args))

    def test_the_golden_file_records_every_call_the_model_does_not_take(self):
        recorded = [(macro, args) for macro, args, _word in self.golden["rejected"]]
        self.assertEqual(recorded, ptmc_macros.unaccepted_calls())

    def test_the_model_refuses_to_encode_arguments_outside_the_documented_ranges(self):
        for macro, args in ptmc_macros.REJECTED_CALLS:
            # built outside assertRaises: an error of the bridge is not the model refusing
            ins = ptmc_macros.instruction(macro, args)
            with self.assertRaises(isa.EncodeError, msg=ptmc_macros.call_text(macro, args)):
                isa.encode(ins)

    def test_the_model_has_no_operand_for_the_codes_the_header_does_not_define(self):
        for macro, args in ptmc_macros.UNDEFINED_CALLS:
            with self.assertRaises(ptmc_macros.NoOperand, msg=ptmc_macros.call_text(macro, args)):
                ptmc_macros.instruction(macro, args)

    def test_the_fault_example_shows_the_truncation(self):
        # PTM_LDM(PTM_X, 0xDEADBEEFU), example/hal/ptm/ptm_multi/src/main.c
        words = {(macro, args): word for macro, args, word in self.golden["rejected"]}
        word = words[("PTM_LDM", (0, 0xDEADBEEF))]
        self.assertEqual(word, 0x97AB6FBB)
        self.assertEqual(disasm.disassemble(word), "LDM  X = [0x5EADBEEC]")


class CrossCompilerTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.toolchain = ptmc_macros.find_toolchain()
        if cls.toolchain is None:
            # a skip reason only shows with -v; this layer not having run has to be visible without it
            print(f"\nSKIPPED {cls.__name__}: {NO_TOOLCHAIN}", file=sys.stderr)
            raise unittest.SkipTest(NO_TOOLCHAIN)
        cls.golden = ptmc_macros.load_golden()

    def test_the_model_gives_the_words_of_the_compiled_macros(self):
        golden = self.golden["vectors"]
        calls = [(macro, args) for macro, args, _word in golden]
        calls += ptmc_macros.random_calls(CROSS_SEED, CROSS_RANDOM_PER_MACRO)
        words = ptmc_macros.evaluate(calls, ptmc_sources.ptm_ins_h(), self.toolchain)
        vectors = [(macro, args, word) for (macro, args), word in zip(calls, words)]
        self.assertEqual(ptmc_macros.model_mismatches(vectors), [])
        self.assertEqual(vectors[:len(golden)], golden, "the golden vectors are not what the macros give now")

    def test_the_macros_give_the_recorded_words_of_the_calls_the_model_does_not_take(self):
        rejected = self.golden["rejected"]
        calls = [(macro, args) for macro, args, _word in rejected]
        words = ptmc_macros.evaluate(calls, ptmc_sources.ptm_ins_h(), self.toolchain)
        self.assertEqual([(macro, args, word) for (macro, args), word in zip(calls, words)], rejected)


class ReverseVerificationTest(unittest.TestCase):
    """Each test plants one defect and expects the comparison of the tests above to report it."""

    @classmethod
    def setUpClass(cls):
        cls.golden = ptmc_macros.load_golden()

    def setUp(self):
        self.work = tempfile.mkdtemp(prefix="ptmc_reverse_")
        self.addCleanup(shutil.rmtree, self.work, ignore_errors=True)

    def test_a_field_at_the_wrong_position_fails_the_golden_comparison(self):
        # SET.rd and SET.rn have the same width, so the table stays consistent
        # with itself: only the comparison with the macros can tell.
        vectors = self.golden["vectors"]
        with mock.patch.object(isa, "FORMATS", swap_fields(isa.Set, "rd", "rn")):
            mismatches = ptmc_macros.model_mismatches(vectors)
            for macro, args, _word in vectors:
                ins = ptmc_macros.instruction(macro, args)
                self.assertEqual(isa.decode(isa.encode(ins)), ins)
        self.assertTrue(mismatches)
        self.assertTrue(all(line.startswith("PTM_SET(") for line in mismatches), mismatches[:3])
        self.assertIn("PTM_SET(15, 0, 0, -32768): macro 30F08000, model 300F8000", mismatches)

    def test_a_changed_macro_fails_the_fingerprint(self):
        header = edited_copy(self.work, ptmc_sources.TREE_PTM_INS_H,
                             "(((uint32_t)( Op)&0x0000000f)<<24)", "(((uint32_t)( Op)&0x0000000f)<<25)")
        self.assertEqual(ptmc_macros.stale_fingerprints(ptmc_sources.read_text(header), self.golden), ["PTM_SET"])

    def test_a_macro_defined_a_second_time_fails_the_fingerprint(self):
        # which of two definitions the compiler takes is not something a comparison of texts can tell
        text = ptmc_sources.read_text(ptmc_sources.TREE_PTM_INS_H) + "\n#define PTM_SET(Rd,Rn,Op,Imm) 0\n"
        with self.assertRaisesRegex(ValueError, "PTM_SET is defined twice"):
            ptmc_macros.stale_fingerprints(text, self.golden)

    def test_line_endings_and_indentation_do_not_fail_the_fingerprint(self):
        text = ptmc_sources.read_text(ptmc_sources.TREE_PTM_INS_H)
        reformatted = text.replace(" \\\n", "    \\\n").replace("\n", "\r\n")
        self.assertNotEqual(reformatted.replace("\r\n", "\n"), text)
        self.assertEqual(ptmc_macros.stale_fingerprints(reformatted, self.golden), [])

    def test_a_changed_macro_fails_the_cross_compiler_comparison(self):
        toolchain = ptmc_macros.find_toolchain()
        if toolchain is None:
            self.skipTest(NO_TOOLCHAIN)
        header = edited_copy(self.work, ptmc_sources.TREE_PTM_INS_H,
                             "(((uint32_t)( Op)&0x0000000f)<<24)", "(((uint32_t)( Op)&0x0000000f)<<25)")
        calls = [(macro, args) for macro, args, _word in self.golden["vectors"]]
        words = ptmc_macros.evaluate(calls, header, toolchain)
        mismatches = ptmc_macros.model_mismatches(
            [(macro, args, word) for (macro, args), word in zip(calls, words)])
        self.assertTrue(mismatches)
        self.assertTrue(all(line.startswith("PTM_SET(") for line in mismatches), mismatches[:3])


if __name__ == "__main__":
    unittest.main()
