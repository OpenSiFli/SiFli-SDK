#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Tokens of a PTM source file (``ptmc.frontend.lexer``)."""

from __future__ import annotations

import os
import sys
import unittest

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "tools"))

from ptmc.frontend import lexer  # noqa: E402


def lex(text):
    toks, found = lexer.tokens(text, "t.ptm")
    return toks, [diagnostic.code for diagnostic in found]


def texts(text):
    toks, found = lex(text)
    assert not found, found
    return [tok.text for tok in toks[:-1]]


class LexerTest(unittest.TestCase):
    def test_numbers_in_three_bases_with_separators(self):
        toks, found = lex("12 0x1F 0b101 1_000 0xDEAD_BEEF 0")
        self.assertEqual(found, [])
        self.assertEqual([tok.value for tok in toks[:-1]], [12, 31, 5, 1000, 0xDEADBEEF, 0])
        self.assertTrue(all(tok.kind == lexer.NUMBER and tok.suffix == "" for tok in toks[:-1]))

    def test_a_cycle_count_carries_its_suffix(self):
        toks, found = lex("3cyc 0b11cyc")
        self.assertEqual(found, [])
        self.assertEqual([(tok.value, tok.suffix) for tok in toks[:-1]], [(3, "cyc"), (3, "cyc")])

    def test_a_range_is_two_numbers_and_dots(self):
        self.assertEqual(texts("0..8"), ["0", "..", "8"])
        self.assertEqual(texts("2cyc..5cyc"), ["2cyc", "..", "5cyc"])

    def test_malformed_numbers(self):
        for text in ("12abc", "0x", "0b102", "0x1cyc"):
            self.assertEqual(lex(text)[1], ["E0702"], text)

    @unittest.skipUnless(getattr(sys, "get_int_max_str_digits", lambda: 0)(),
                         "this Python converts a decimal text of any length")
    def test_a_decimal_number_too_long_for_python_is_a_diagnostic(self):
        digits = sys.get_int_max_str_digits() + 1
        toks, found = lexer.tokens(f"a = {'1' * digits}\nb", "t.ptm")
        self.assertEqual([(each.code, each.loc.line, each.loc.col) for each in found], [("E0804", 1, 5)])
        self.assertEqual(found[0].message, f"`{'1' * 16}...` has {digits} digits and does not fit a signed 64 bit "
                         "integer")
        self.assertEqual([(tok.kind, tok.text[:1]) for tok in toks],
                         [(lexer.NAME, "a"), (lexer.PUNCT, "="), (lexer.NUMBER, "1"), (lexer.NAME, "b"),
                          (lexer.EOF, "")])
        # bases that are powers of two have no such limit
        self.assertEqual(lex("0x" + "F" * digits)[1], [])
        self.assertEqual(lex("0b" + "1" * digits)[1], [])

    def test_a_physical_time_is_a_later_version(self):
        for text in ("10us", "5ns", "1ms", "2s", "100khz"):
            self.assertEqual(lex(text)[1], ["E0812"], text)

    def test_punctuators_take_the_longest_match(self):
        self.assertEqual(texts("a<<=b>>=c..d->e==f!=g<=h>=i&&j||k<<l>>m+=n-=o^=p&=q|=r--"),
                         ["a", "<<=", "b", ">>=", "c", "..", "d", "->", "e", "==", "f", "!=", "g", "<=", "h", ">=",
                          "i", "&&", "j", "||", "k", "<<", "l", ">>", "m", "+=", "n", "-=", "o", "^=", "p", "&=",
                          "q", "|=", "r", "--"])

    def test_positions_count_from_one_and_comments_are_skipped(self):
        toks, _found = lex("a // b c\n  bb\tc")
        self.assertEqual([(tok.text, tok.loc.line, tok.loc.col) for tok in toks],
                         [("a", 1, 1), ("bb", 2, 3), ("c", 2, 6), ("", 2, 7)])
        # the end of a file that ends in a comment is after the comment
        self.assertEqual(lex("a // b")[0][-1].loc.col, 7)

    def test_a_token_records_a_new_line_before_it(self):
        toks, _found = lex("a b\nc ; d")
        self.assertEqual([tok.newline for tok in toks[:-1]], [True, False, True, False, False])

    def test_a_character_outside_the_language(self):
        toks, found = lex("a $ b @")
        self.assertEqual(found, ["E0701", "E0701"])
        self.assertEqual([tok.text for tok in toks[:-1]], ["a", "b"])

    def test_keywords_are_names(self):
        toks, _found = lex("loop frames")
        self.assertEqual([tok.kind for tok in toks[:-1]], [lexer.NAME, lexer.NAME])
        self.assertIn("loop", lexer.KEYWORDS)
        self.assertNotIn("frames", lexer.KEYWORDS)
        self.assertEqual(toks[0].describe(), "keyword `loop`")
        self.assertEqual(toks[-1].describe(), "the end of the file")


if __name__ == "__main__":
    unittest.main()
