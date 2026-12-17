#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""The syntax of a PTM source file (``ptmc.frontend.parser``).

Every statement and expression form has a program it reads into the tree it
stands for; the operators have their precedence and associativity; and an
error is reported once, after which the statements that follow are still
read.
"""

from __future__ import annotations

import os
import sys
import unittest

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "tools"))
sys.path.insert(0, HERE)

from ptmc.frontend import parser  # noqa: E402
from ptmc.frontend import syntax as s  # noqa: E402


def parse(text):
    tree, found = parser.parse(text, "t.ptm")
    return tree, [(d.code, d.loc.line, d.loc.col) for d in found]


def stmts(body):
    tree, found = parse("proc t() {\n" + body + "\n}\n")
    assert not found, found
    return tree.items[0].body.stmts


def expr(text):
    tree, found = parse(f"const C = {text}\n")
    assert not found, found
    return tree.items[0].value


def shape(node):
    """An expression as nested tuples: ``(op, left, right)``, numbers and names as themselves."""
    if isinstance(node, s.Binary):
        return (node.op, shape(node.left), shape(node.right))
    if isinstance(node, s.Unary):
        return (node.op, shape(node.operand))
    if isinstance(node, s.Number):
        return node.value
    if isinstance(node, s.Name):
        return node.name
    if isinstance(node, s.Bool):
        return node.value
    if isinstance(node, s.Member):
        return (".", shape(node.base), node.name)
    if isinstance(node, s.Index):
        return ("[]", shape(node.base), shape(node.index))
    if isinstance(node, s.Call):
        return ("call", shape(node.callee)) + tuple(shape(arg) for arg in node.args)
    if isinstance(node, s.Decrement):
        return ("--", shape(node.operand))
    if isinstance(node, s.Group):
        return ("group",) + tuple(shape(item) for item in node.items)
    if isinstance(node, s.Mem):
        return ("mem", shape(node.address))
    if isinstance(node, s.Now):
        return "now"
    raise TypeError(node)


class ExpressionTest(unittest.TestCase):
    def test_precedence_from_loosest_to_tightest(self):
        self.assertEqual(shape(expr("a || b && c")), ("||", "a", ("&&", "b", "c")))
        self.assertEqual(shape(expr("a && b == c")), ("&&", "a", ("==", "b", "c")))
        self.assertEqual(shape(expr("a == b | c")), ("==", "a", ("|", "b", "c")))
        self.assertEqual(shape(expr("a | b ^ c")), ("|", "a", ("^", "b", "c")))
        self.assertEqual(shape(expr("a ^ b & c")), ("^", "a", ("&", "b", "c")))
        self.assertEqual(shape(expr("a & b << c")), ("&", "a", ("<<", "b", "c")))
        self.assertEqual(shape(expr("a << b + c")), ("<<", "a", ("+", "b", "c")))
        self.assertEqual(shape(expr("a + b * c")), ("+", "a", ("*", "b", "c")))
        self.assertEqual(shape(expr("-a * b")), ("*", ("-", "a"), "b"))
        self.assertEqual(shape(expr("!a && ~b")), ("&&", ("!", "a"), ("~", "b")))

    def test_a_level_associates_to_the_left(self):
        self.assertEqual(shape(expr("a - b - c")), ("-", ("-", "a", "b"), "c"))
        self.assertEqual(shape(expr("a / b * c % d")), ("%", ("*", ("/", "a", "b"), "c"), "d"))
        self.assertEqual(shape(expr("a << b >> c")), (">>", ("<<", "a", "b"), "c"))
        self.assertEqual(shape(expr("a | b | c")), ("|", ("|", "a", "b"), "c"))

    def test_parentheses_group_and_a_comma_makes_a_group(self):
        self.assertEqual(shape(expr("(a + b) * c")), ("*", ("+", "a", "b"), "c"))
        self.assertEqual(shape(expr("(a, b)")), ("group", "a", "b"))
        self.assertEqual(shape(expr("(a,)")), ("group", "a"))

    def test_postfix_forms(self):
        self.assertEqual(shape(expr("d[i + 1]")), ("[]", "d", ("+", "i", 1)))
        self.assertEqual(shape(expr("rx.sample(d)")), ("call", (".", "rx", "sample"), "d"))
        self.assertEqual(shape(expr("f(1, 2,)")), ("call", "f", 1, 2))
        self.assertEqual(shape(expr("n-- != 0")), ("!=", ("--", "n"), 0))
        self.assertEqual(shape(expr("mem[b + 4]")), ("mem", ("+", "b", 4)))
        self.assertEqual(shape(expr("trigger.GPTIM1_UPDATE")), (".", "trigger", "GPTIM1_UPDATE"))
        self.assertEqual(shape(expr("true")), True)

    def test_a_comparison_does_not_chain(self):
        self.assertEqual(parse("const C = 1 < 2 < 3\n")[1], [("E0703", 1, 17)])

    def test_a_call_starts_on_the_line_of_its_callee(self):
        found = stmts("x = a\n(e, f).set()")
        self.assertEqual(len(found), 2)
        self.assertEqual(shape(found[0].value), "a")
        self.assertEqual(shape(found[1].call.callee), (".", ("group", "e", "f"), "set"))

    def test_a_statement_goes_on_where_the_next_line_continues_it(self):
        found = stmts("x = a\n+ b\n* c\nloop { }\nwhile a\n!= 0\nwait p == 1\nhold 3\n"
                      "if p == 1 { }\nelse { idle 1 }\nlet n: u32\nin X\n= a")
        self.assertEqual([type(stmt).__name__ for stmt in found], ["Assign", "Loop", "Wait", "If", "VarDecl"])
        self.assertEqual(shape(found[0].value), ("+", "a", ("*", "b", "c")))
        self.assertEqual(shape(found[1].cond), ("!=", "a", 0))
        self.assertEqual(shape(found[2].hold), 3)
        self.assertEqual(len(found[3].orelse.stmts), 1)
        self.assertEqual((found[4].place, shape(found[4].value)), ("X", "a"))

    def test_the_operator_position_of_a_binary(self):
        node = expr("a  +  b")
        self.assertEqual((node.loc.col, node.op_loc.col), (11, 14))


class StatementTest(unittest.TestCase):
    def test_every_statement(self):
        body = stmts(
            "pub let x: u32 in X\n"
            "let a: u16 in A\n"
            "loop { break }\n"
            "loop { continue } while a != 0\n"
            "if p == 1 { idle 1 } else if r == 0 { idle 2 } else { idle 3 }\n"
            "wait p == 1 hold 3\n"
            "let t = now\n"
            "let u = wait p == 0\n"
            "let v = rise(p)\n"
            "static_assert(now - t >= 2cyc)\n"
            "let n: u32 = a + 1\n"
            "idle 5\n"
            "tick { sck = high; tx.emit(q) } hold 1\n"
            "comptime for i in 0..4 { idle i }\n"
            "comptime if N > 1 { idle 1 } else comptime if N > 0 { idle 2 } else { idle 3 }\n"
            "x += 1\n"
            "mem[0x100] = mem[0x200]\n"
            "fall(p)")
        kinds = [type(stmt).__name__ for stmt in body]
        self.assertEqual(kinds, ["VarDecl", "VarDecl", "Loop", "Loop", "If", "Wait", "Let", "Let", "Let",
                                 "StaticAssert", "VarDecl", "Idle", "Tick", "ComptimeFor", "ComptimeIf", "Assign",
                                 "Assign", "CallStmt"])
        pub, reg = body[0], body[1]
        self.assertEqual((pub.pub, pub.name, pub.type, pub.place, pub.value, pub.loc.col),
                         (True, "x", "u32", "X", None, 1))
        self.assertEqual((reg.pub, reg.type, reg.place), (False, "u16", "A"))
        self.assertIsNone(body[2].cond)
        self.assertEqual(shape(body[3].cond), ("!=", "a", 0))
        nested = body[4].orelse.stmts[0]
        self.assertIsInstance(nested, s.If)
        self.assertEqual(len(nested.orelse.stmts), 1)
        self.assertEqual((shape(body[5].hold), body[5].wait_loc.col), (3, 1))
        self.assertIsInstance(body[6].value, s.Now)
        self.assertEqual((body[7].value.wait_loc.col, body[7].loc.col), (9, 1))
        self.assertEqual(shape(body[8].value), ("call", "rise", "p"))
        self.assertEqual((body[9].since, body[9].relation, shape(body[9].bound)), ("t", ">=", 2))
        self.assertEqual(body[9].bound.suffix, "cyc")
        self.assertEqual((body[10].pub, body[10].name, body[10].type, body[10].place, shape(body[10].value)),
                         (False, "n", "u32", None, ("+", "a", 1)))
        self.assertEqual(len(body[12].effects), 2)
        self.assertEqual(shape(body[12].hold), 1)
        self.assertEqual((body[13].var, shape(body[13].lo), shape(body[13].hi)), ("i", 0, 4))
        self.assertIsInstance(body[14].orelse.stmts[0], s.ComptimeIf)
        self.assertEqual((body[15].op, shape(body[15].value)), ("+=", 1))
        self.assertEqual(shape(body[16].value), ("mem", 0x200))

    def test_every_assignment_operator(self):
        ops = ["=", "+=", "-=", "^=", "&=", "|=", "<<=", ">>="]
        found = stmts("\n".join(f"x {op} 1" for op in ops))
        self.assertEqual([stmt.op for stmt in found], ops)

    def test_statements_on_one_line_are_separated_by_semicolons(self):
        self.assertEqual(len(stmts("idle 1; idle 2;; idle 3")), 3)

    def test_a_proc_its_parameters_and_its_prescaler(self):
        tree, found = parse("proc p(a: In<8>, rx: ShiftIn<dir = Right, push_every = 32, block = false>, e: Event,)"
                            " psc 3 { idle 1 }\n")
        self.assertEqual(found, [])
        proc = tree.items[0]
        self.assertEqual([param.name for param in proc.params], ["a", "rx", "e"])
        self.assertEqual([(arg.name, shape(arg.value)) for arg in proc.params[1].type.args],
                         [("dir", "Right"), ("push_every", 32), ("block", False)])
        self.assertEqual(shape(proc.params[0].type.args[0].value), 8)
        self.assertIsNone(proc.params[2].type.args)
        self.assertEqual(shape(proc.psc), 3)
        self.assertEqual(proc.body.end.col, len("proc p(a: In<8>, rx: ShiftIn<dir = Right, push_every = 32, "
                                                 "block = false>, e: Event,) psc 3 { idle 1 }"))

    def test_a_function_and_its_signature(self):
        tree, found = parse("fn f(p: In<1>, n: int) -> Instant ! { time: 2cyc..5cyc, words: 2, regs: [X, A] } "
                            "{ wait p == 1 }\nfn g() ! { time: 1cyc.. } { idle 1 }\nfn h() ! { time: 1cyc } "
                            "{ idle 1 }\n")
        self.assertEqual(found, [])
        f, g, h = tree.items
        self.assertEqual(f.returns.name, "Instant")
        self.assertEqual((shape(f.effects.time.lo), shape(f.effects.time.hi), f.effects.time.open), (2, 5, False))
        self.assertEqual(shape(f.effects.words), 2)
        self.assertEqual([reg.name for reg in f.effects.regs], ["X", "A"])
        self.assertEqual((g.effects.time.hi, g.effects.time.open), (None, True))
        self.assertEqual((h.effects.time.hi, h.effects.time.open), (None, False))

    def test_an_instance_and_its_bindings(self):
        tree, found = parse("instance cam = dvp8(d = CH[0..8], pclk = CH8, e = EVT3) on core 1\n"
                            "instance two = p()\n")
        self.assertEqual(found, [])
        cam, two = tree.items
        self.assertEqual((cam.name, cam.proc, shape(cam.core)), ("cam", "dvp8", 1))
        channels = cam.bindings[0].value
        self.assertEqual((shape(channels.lo), shape(channels.hi)), (0, 8))
        self.assertEqual([(b.value.kind, b.value.number) for b in cam.bindings[1:]], [("CH", 8), ("EVT", 3)])
        self.assertIsNone(two.core)

    def test_const_and_comments(self):
        tree, found = parse("// a comment\nconst N = 4 // another\n")
        self.assertEqual(found, [])
        self.assertEqual((tree.items[0].name, shape(tree.items[0].value)), ("N", 4))


class SyntaxErrorTest(unittest.TestCase):
    def test_an_error_skips_its_statement_only(self):
        # one error per broken statement; the statements between them are read
        tree, found = parse("proc t() {\n  x = = 1\n  idle 1\n  loop { y = 2 z = 3 }\n  idle (2\n  idle 3\n}\n")
        self.assertEqual(found, [("E0703", 2, 7), ("E0704", 4, 16), ("E0703", 6, 3)])
        kinds = [type(stmt).__name__ for stmt in tree.items[0].body.stmts]
        self.assertEqual(kinds, ["Idle", "Loop"])

    def test_an_error_in_a_head_skips_to_the_next_item(self):
        tree, found = parse("proc t( { idle 1 }\nconst A = 1\nfn f(,) { }\nconst B = 2\n")
        self.assertEqual([code for code, _line, _col in found], ["E0703", "E0703"])
        self.assertEqual([item.name for item in tree.items], ["A", "B"])

    def test_an_unclosed_brace_is_reported_once(self):
        tree, found = parse("proc t() {\n  loop {\n    idle 1\n")
        self.assertEqual([code for code, _line, _col in found], ["E0703"])
        _tree, diagnostics = parser.parse("proc t() {\n  loop {\n    idle 1\n", "t.ptm")
        self.assertEqual([note.loc.line for note in diagnostics[0].notes], [2])

    def test_an_error_inside_a_tick_does_not_end_the_block(self):
        tree, found = parse("proc t() {\n  tick { x = ; sck = high }\n  idle 1\n}\n")
        self.assertEqual(found, [("E0703", 2, 14)])
        self.assertEqual([type(stmt).__name__ for stmt in tree.items[0].body.stmts], ["Tick", "Idle"])

    def test_diagnostics_are_in_source_order(self):
        _tree, found = parse("proc t() {\n  x = = 1\n  idle 1 $\n}\n")
        self.assertEqual(found, [("E0703", 2, 7), ("E0701", 3, 10)])

    def test_specific_messages(self):
        cases = {
            "proc t() {\n hold 1\n}\n": "`hold` belongs to",
            "proc t() {\n let loop: u32 in X\n}\n": "found keyword `loop`",
            "proc t() {\n static_assert(t - now == 1cyc)\n}\n": "`now - t`",
            "proc t() {\n comptime if A { } else if B { }\n}\n": "`else` of a `comptime if`",
            "proc t() {\n x == 1\n}\n": "an assignment or a call",
            "instance i = p(a = 3)\n": "`CH[a..b]`, `CHn` or `EVTn`",
            "loop { }\n": "an item",
        }
        for text, message in cases.items():
            _tree, found = parser.parse(text, "t.ptm")
            self.assertEqual(len(found), 1, text)
            self.assertIn(message, found[0].message, text)

    def test_words_the_language_no_longer_has(self):
        cases = {
            "pub reg frames: u32 in X": ("`reg` is not a keyword of this version of the language", 6,
                                         "declare a variable with `let`: `pub let frames: u32`; add `in X` only to "
                                         "fix its register"),
            "reg n: u16": ("`reg` is not a keyword of this version of the language", 2,
                           "declare a variable with `let`: `let n: u16`"),
            "drop n": ("`drop` is not a keyword of this version of the language", 2,
                       "remove it: a variable gives up its register after its last use"),
            "mem[0] = mem[4] using X": ("`using` is not a keyword of this version of the language", 18,
                                        "remove `using X`: the compiler borrows the register a store needs"),
        }
        for line, (message, col, hint) in cases.items():
            _tree, found = parser.parse(f"proc t() {{\n {line}\n}}\n", "t.ptm")
            self.assertEqual([(each.code, each.message, each.loc.line, each.loc.col, each.hint) for each in found],
                             [("E0823", message, 2, col, hint)], line)

    def test_constructs_of_later_versions_are_named(self):
        cases = ["proc t(bind n: u16) { idle 1 }\n", "proc t() {\n call wait_dma\n}\n",
                 "proc t() {\n asm { nop }\n}\n",
                 "system s { }\n", "import other\n"]
        for text in cases:
            _tree, found = parse(text)
            self.assertEqual([code for code, _line, _col in found], ["E0812"], text)

    def test_deep_nesting_reports_syntax_error_instead_of_recursion_error(self):
        deep_parens = f"const K = {'(' * 120}1{')' * 120}\n"
        deep_unary = f"const K = {'-' * 120}1\n"
        deep_if = "proc t(p: In<1>) {\n" + "if p == 1 { " * 80 + "idle 1" + " }" * 80 + "\n}\n"
        deep_elif = "proc t(p: In<1>) {\n" + "if p == 1 { idle 1 } " + "else if p == 1 { idle 1 } " * 80 + "\n}\n"
        for text in (deep_parens, deep_unary, deep_if, deep_elif):
            _tree, found = parser.parse(text, "deep.ptm")
            self.assertTrue(found, text[:40])
            self.assertIn("E0703", [d.code for d in found], text[:40])

    def test_overlong_channel_or_event_number_reports_diagnostic(self):
        for prefix in ("CH", "EVT"):
            text = f"instance i = p(a = {prefix}{'9' * 5000})\n"
            _tree, found = parser.parse(text, "long.ptm")
            self.assertEqual([d.code for d in found], ["E0903"], prefix)
            self.assertIn("...", found[0].message)
        _tree, short_out = parser.parse("instance i = p(a = CH12345)\n", "short.ptm")
        self.assertEqual([d.code for d in short_out], ["E0903"])
        self.assertNotIn("...", short_out[0].message)
        tree, zeros = parser.parse(f"instance i = p(a = CH{'0' * 5000}1)\n", "zeros.ptm")
        self.assertEqual(zeros, [])
        self.assertEqual(tree.items[0].bindings[0].value.number, 1)


if __name__ == "__main__":
    unittest.main()
