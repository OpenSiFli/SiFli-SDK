#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Register lifetimes, fixed assignments and errors for unsatisfiable allocations."""

from __future__ import annotations

import itertools
import os
import random
import sys
import unittest
from typing import Dict
from typing import List
from typing import Optional
from typing import Tuple
from unittest import mock

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "tools"))
sys.path.insert(0, HERE)

from ptmc import driver  # noqa: E402
from ptmc import frontend  # noqa: E402
from ptmc import pipeline  # noqa: E402
from ptmc.diag import InternalError  # noqa: E402
from ptmc.diag import PtmcError  # noqa: E402
from ptmc.frontend import allocate  # noqa: E402
from ptmc.kernel import ir  # noqa: E402
from ptmc.machine.isa import Reg  # noqa: E402

FILE = "t.ptm"
ADDRESSES = "const SRC = 0x50001000\nconst DST = 0x50001004\nconst LEN = 0x50001008\n"


def proc(body: str, params: str = "", before: str = ADDRESSES) -> str:
    lines = "".join(f"    {line}\n" for line in body.split("\n"))
    return f"{before}proc t({params}) {{\n{lines}}}\ninstance main = t() on core 0\n"


def places(text: str) -> Dict[str, Optional[Reg]]:
    return {each.variable.name: each.place for each in frontend.lower(text, FILE).placed}


def refused(text: str) -> PtmcError:
    try:
        driver.compile_source(text, FILE)
    except PtmcError as error:
        return error
    raise AssertionError(f"compiled:\n{text}")


# ---- random programs -----------------------------------------------------------

_KINDS = {"u32": (Reg.X, Reg.Y), "u16": (Reg.A, Reg.B)}
#: The order an exported variable takes the registers of its type in.
_FIRST = {"u32": (Reg.Y, Reg.X), "u16": (Reg.A, Reg.B)}


class _Program:
    """A random program of writes and reads of variables, straight or ending in a loop, and its own model of
    which variables are in use at once: from the first write to the last read, the whole loop for a variable
    used before the loop and in it, the whole proc for a ``pub let``."""

    def __init__(self, rng: random.Random) -> None:
        count = rng.randint(1, 5)
        self.kinds = [rng.choice(("u32", "u16")) for _ in range(count)]
        self.pub = [rng.random() < 0.2 for _ in range(count)]
        self.fixed: List[Optional[Reg]] = [rng.choice(_KINDS[kind]) if not pub and rng.random() < 0.2 else None
                                           for kind, pub in zip(self.kinds, self.pub)]
        events: List[List[Tuple[int, str]]] = []
        for index in range(count):
            if self.pub[index]:
                events.append([(index, "update")] if rng.random() < 0.5 else [])
            else:
                events.append([(index, "write")] + [(index, "read")] * rng.randint(0, 1))
        order: List[Tuple[int, str]] = []
        while any(events):
            pick = rng.choice([each for each in events if each])
            order.append(pick.pop(0))
        self.stmts = order
        self.split = rng.randint(0, len(order))

    def text(self) -> str:
        names = [f"v{index}" for index in range(len(self.kinds))]
        decls = []
        for name, kind, pub, fixed in zip(names, self.kinds, self.pub, self.fixed):
            place = f" in {fixed.name}" if fixed is not None else ""
            decls.append(f"{'pub ' if pub else ''}let {name}: {kind}{place}")
        forms = {"write": "{} = 1", "read": "if {} != 0 {{ idle 1 }}", "update": "{} += 1"}
        stmts = [forms[what].format(names[index]) for index, what in self.stmts]
        head, tail = stmts[:self.split], stmts[self.split:]
        body = decls + head
        if tail:
            body += ["loop {"] + [f"    {stmt}" for stmt in tail] + ["}"]
        if not head and not tail:
            body.append("idle 1")
        return proc("\n".join(body), before="")

    def spans(self) -> Dict[int, Tuple[int, int]]:
        """Statements each variable that is not exported holds a register over, both included."""
        out: Dict[int, Tuple[int, int]] = {}
        end = len(self.stmts) - 1
        for index in range(len(self.kinds)):
            if self.pub[index]:
                continue
            at = [number for number, (owner, _what) in enumerate(self.stmts) if owner == index]
            first, last = at[0], at[-1]
            if first < self.split <= last:
                last = end
            out[index] = (first, last)
        return out

    def feasible(self) -> bool:
        """Whether some choice of registers keeps apart every two variables in use at once.

        An exported variable takes the first register of Y, X (A, B for a ``u16``) that no exported variable
        declared before it holds, whatever the others need: that is what keeps it in place.
        """
        spans = self.spans()
        used = [index for index in range(len(self.kinds)) if self.pub[index] or index in spans]
        exported: Dict[int, Reg] = {}
        for index in used:
            if self.pub[index]:
                free = [place for place in _FIRST[self.kinds[index]] if place not in exported.values()]
                if not free:
                    return False
                exported[index] = free[0]
        options = [(exported[index],) if index in exported else (self.fixed[index],)
                   if self.fixed[index] is not None else _KINDS[self.kinds[index]] for index in used]
        for choice in itertools.product(*options):
            chosen = dict(zip(used, choice))
            if all(not self.meet(one, other, spans) or chosen[one] is not chosen[other]
                   for one, other in itertools.combinations(used, 2)):
                return True
        return False

    def meet(self, one: int, other: int, spans: Dict[int, Tuple[int, int]]) -> bool:
        if self.pub[one] or self.pub[other]:
            return True
        (lo, hi), (lo2, hi2) = spans[one], spans[other]
        return lo <= hi2 and lo2 <= hi


class RandomTest(unittest.TestCase):
    def test_a_program_is_accepted_when_some_choice_of_registers_holds_its_variables(self):
        rng = random.Random(20261206)
        for _ in range(48):
            program = _Program(rng)
            text = program.text()
            expected = program.feasible()
            try:
                driver.compile_source(text, FILE)
            except PtmcError as error:
                self.assertFalse(expected, f"{error}\n{text}")
                self.assertEqual(set(error.codes), {"E0820"}, text)
                continue
            self.assertTrue(expected, text)


class OccupancyTest(unittest.TestCase):
    def test_widening_a_half_register_avoids_its_parent(self):
        text = proc("let a: u16 in YL = 1\nlet b: u32 = a\nmem[DST] = b")
        self.assertEqual(places(text), {"a": Reg.YL, "b": Reg.X})
        self.assertEqual(refused(text.replace("u32 =", "u32 in Y =")).codes, ("E0820",))

    def test_variables_whose_uses_do_not_overlap_share_a_register(self):
        text = proc("let a: u32 = mem[SRC]\nmem[DST] = a\nlet b: u32 = mem[LEN]\nmem[DST] = b")
        self.assertEqual(places(text), {"a": Reg.Y, "b": Reg.Y})

    def test_an_instruction_that_reads_one_and_writes_the_other_hands_the_register_over(self):
        text = proc("let a: u32 = mem[SRC]\nlet b: u32 = a + 1\nmem[DST] = b")
        self.assertEqual(places(text), {"a": Reg.Y, "b": Reg.Y})
        files = driver.compile_source(text, FILE)
        self.assertIn("SET  Y = Y + 1", files[f"{FILE}.lst"])

    def test_a_value_read_in_the_next_round_holds_its_register_through_the_loop(self):
        text = proc("let n: u32 = 0\nloop {\n    let t: u32 = mem[SRC]\n    mem[DST] = t\n"
                    "    let u: u32 = mem[LEN]\n    mem[DST] = u\n    n += 1\n}")
        self.assertEqual(places(text), {"n": Reg.Y, "t": Reg.X, "u": Reg.X})

    def test_a_value_written_again_before_its_read_in_each_round_is_not_carried(self):
        text = proc("loop {\n    let n: u32 = mem[SRC]\n    mem[DST] = n\n    let t: u32 = mem[LEN]\n"
                    "    mem[DST] = t\n}")
        self.assertEqual(places(text), {"n": Reg.Y, "t": Reg.Y})

    def test_three_values_in_use_at_once(self):
        error = refused(proc("let a: u32 = mem[SRC]\nlet b: u32 = mem[LEN]\nlet c: u32 = mem[DST]\n"
                             "mem[DST] = a\nmem[DST] = b\nmem[DST] = c"))
        self.assertEqual(error.codes, ("E0820",))
        found = error.diagnostics[0]
        self.assertEqual(found.message, "no register is free for `c` (u32)")
        self.assertEqual((found.loc.line, found.loc.col), (7, 9))
        self.assertEqual([(note.message, note.loc and note.loc.line) for note in found.notes],
                         [("a u32 lives in X or Y", None),
                          ("Y is held by `a`, which is read again at t.ptm:8", 5),
                          ("X is held by `b`, which is read again at t.ptm:9", 6)])

    def test_an_exported_variable_and_a_value_kept_across_a_comparison(self):
        text = ("const SRC = 0x50001000\nconst REF = 0x50001004\n\nproc cmp() {\n    pub let hits: u32\n"
                "    loop {\n        let a: u32 = mem[SRC]\n        let b: u32 = mem[REF]\n"
                "        if a == b { hits += 1 }\n    }\n}\ninstance main = cmp() on core 0\n")
        try:
            driver.compile_source(text, "cmp.ptm")
        except PtmcError as error:
            rendered = driver.render_error(error, text, "cmp.ptm")
        else:
            raise AssertionError("compiled")
        self.assertIn("error[E0820]: no register is free for `b` (u32)\n --> cmp.ptm:8:13", rendered)
        self.assertIn("note: Y is held by `pub let hits`\n --> cmp.ptm:5:13", rendered)
        self.assertIn("note: X is held by `a`, which is read again at cmp.ptm:9\n --> cmp.ptm:7:13", rendered)

    def test_two_variables_written_in_one_register(self):
        error = refused(proc("let a: u32 in X = mem[SRC]\nlet b: u32 in X = mem[LEN]\nmem[DST] = a\nmem[DST] = b"))
        self.assertEqual(error.codes, ("E0820",))
        found = error.diagnostics[0]
        self.assertEqual(found.message, "no register is free for `b` (u32 in X)")
        self.assertEqual([note.message for note in found.notes],
                         ["`b` is written `in X`", "X is held by `a`, which is read again at t.ptm:7"])

    def test_a_shift_channel_holds_its_register(self):
        params = "tx: ShiftOut<dir = Left, pop_every = 8, block = true>"
        self.assertEqual(places(proc("let a: u32 = mem[SRC]\nmem[DST] = a", params)), {"a": Reg.Y})
        error = refused(proc("let a: u32 in X = mem[SRC]\nmem[DST] = a", params))
        self.assertEqual(error.diagnostics[0].notes[1].message, "X is held by the shift channel `tx`")

    def test_a_value_read_before_it_is_written(self):
        # asked of the program by the kernel, before the allocation
        error = refused(proc("let v: u32\nmem[DST] = v"))
        self.assertEqual(error.codes, ("E0607",))
        error = refused(proc("pub let h: u16\nlet v: u32\nif h == 0 { v = 1 }\nmem[DST] = v"))
        self.assertEqual(error.codes, ("E0607",))


class ExportedTest(unittest.TestCase):
    def test_an_exported_variable_does_not_move_when_another_variable_comes(self):
        base = ["pub let h: u32", "let a: u32 = mem[SRC]", "mem[DST] = a", "h += 1"]
        added = (["let b: u32 = mem[LEN]", "mem[DST] = b"], ["let d: u16 in A = 1"], ["pub let k: u16", "k += 1"],
                 ["mem[DST] = mem[LEN]"])
        reference = places(proc("\n".join(base)))
        self.assertEqual(reference, {"h": Reg.Y, "a": Reg.X})
        for extra in added:
            with self.subTest(extra=extra):
                self.assertEqual(places(proc("\n".join(base + extra)))["h"], Reg.Y)
        # a variable written in the register of `h` is refused; it does not push `h` away
        error = refused(proc("\n".join(base + ["let c: u32 in Y = 1", "mem[DST] = c"])))
        self.assertEqual(error.codes, ("E0820",))
        self.assertEqual(error.diagnostics[0].notes[1].message, "Y is held by `pub let h`")

    def test_the_header_and_the_listing_give_the_registers_allocated(self):
        text = proc("pub let frames: u32\npub let n: u16\nlet t: u16 = 1\nmem[DST] = 7\nframes += 1\nn = t")
        lowered = frontend.lower(text, FILE)
        chosen = {each.variable.name: each.place for each in lowered.placed if not each.variable.borrowed}
        self.assertEqual(chosen, {"frames": Reg.Y, "n": Reg.A, "t": Reg.B})
        files = driver.compile_source(text, FILE)
        header = files[f"{FILE}.h"]
        for name in ("frames", "n"):
            line = next(line for line in header.splitlines() if f"PTMP_MAIN_REG_{name.upper()} " in line)
            self.assertIn(f"PTM_REG_{chosen[name].name} ", line)
        self.assertEqual(files[f"{FILE}.lst"].splitlines()[1],
                         "; variables: frames = Y (pub), n = A (pub), t = B; borrowed: X (t.ptm:8)")
        self.assertEqual(pipeline.build(lowered.unit).pub, (("frames", Reg.Y), ("n", Reg.A)))

    def test_a_listing_without_variables_has_no_line_for_them(self):
        files = driver.compile_source(proc("idle 1"), FILE)
        self.assertFalse(files[f"{FILE}.lst"].splitlines()[1].startswith("; variables"))
        lst = driver.compile_source(proc("mem[DST] = mem[SRC]"), FILE)[f"{FILE}.lst"]
        self.assertEqual(lst.splitlines()[1], "; borrowed: Y (t.ptm:5)")
        lst = driver.compile_source(proc("let unused: u32\nidle 1"), FILE)[f"{FILE}.lst"]
        self.assertNotIn("unused", lst)


class DeclarationTest(unittest.TestCase):
    def test_a_variable_needs_a_type(self):
        for value in ("0", "mem[SRC]"):
            error = refused(proc(f"let n = {value}\nidle 1"))
            self.assertEqual(error.codes, ("E0813",), value)
            found = error.diagnostics[0]
            self.assertEqual((found.message, found.loc.line, found.loc.col), ("a variable needs a type", 5, 9))
            self.assertEqual([note.message for note in found.notes],
                             [f"`let` without a type names an instant (`let t = now`), and `{value}` is not one"])
            self.assertEqual(found.hint, f"`let n: u16 = {value}` puts it in A or B, `let n: u32 = {value}` in X or Y")

    def test_an_instant_takes_no_register(self):
        text = proc("let t = now\nlet u = wait p == 1\nidle 1\nstatic_assert(now - t >= 2cyc)", "p: In<1>")
        text = text.replace("t() on core 0", "t(p = CH0) on core 0")
        lowered = frontend.lower(text, FILE)
        self.assertEqual(lowered.placed, ())
        self.assertNotIn(ir.RegDecl, [type(stmt) for stmt in lowered.unit.proc.body])
        self.assertFalse(driver.compile_source(text, FILE)[f"{FILE}.lst"].splitlines()[1].startswith("; variables"))

    def test_pub_goes_with_a_variable(self):
        error = refused(proc("pub let t = now\nidle 1"))
        self.assertEqual(error.codes, ("E0813",))
        self.assertEqual(error.diagnostics[0].message, "`pub` goes with a variable, and a variable has a type")

    def test_the_words_of_the_first_version(self):
        cases = {"pub reg n: u32 in X\nn += 1": "declare a variable with `let`: `pub let n: u32`; add `in X` only "
                                                 "to fix its register",
                 "let n: u32 = 1\ndrop n": "remove it: a variable gives up its register after its last use",
                 "mem[DST] = 1 using X": "remove `using X`: the compiler borrows the register a store needs"}
        for body, hint in cases.items():
            error = refused(proc(body))
            self.assertEqual(error.codes, ("E0823",), body)
            self.assertEqual(error.diagnostics[0].hint, hint, body)


class NameTwiceTest(unittest.TestCase):
    """A name is declared once in a proc (E0104), in whatever block each declaration stands."""

    HINT = "a name stands for one binding in a proc; give this one another name"

    def assert_twice(self, text: str, second: int, first: int, kind: str = "a variable") -> None:
        error = refused(text)
        self.assertEqual(error.codes, ("E0104",), text)
        found = error.diagnostics[0]
        self.assertEqual(found.message, "`t` is declared twice in the proc")
        self.assertEqual(found.loc.line, second)
        self.assertEqual([(note.message, note.loc.line) for note in found.notes],
                         [(f"first declared here, as {kind}", first)])
        self.assertEqual(found.hint, self.HINT)

    def test_in_one_block(self):
        self.assert_twice(proc("let t: u32 = 5\nlet t: u32 = 7\nmem[DST] = t"), 6, 5)

    def test_in_a_block_inside(self):
        # the inner `t` would otherwise be placed as the outer one and overwrite it
        self.assert_twice(proc("pub let a: u16\nlet t: u32 = 5\nif a == 2 {\n    let t: u32 = 7\n"
                               "    mem[DST] = t\n}\nmem[LEN] = t"), 8, 6)

    def test_in_two_arms(self):
        self.assert_twice(proc("pub let a: u16\nif a == 2 {\n    let t: u32 = 5\n    mem[DST] = t\n} else {\n"
                               "    let t: u32 = 7\n    mem[LEN] = t\n}"), 10, 7)

    def test_an_exported_variable_and_a_parameter(self):
        self.assert_twice(proc("pub let t: u32\nlet t: u32 = 7\nmem[DST] = t"), 6, 5)
        text = proc("let t: u32 = 7\nmem[DST] = t", "t: Out<1>").replace("t() on core 0", "t(t = CH0) on core 0")
        self.assert_twice(text, 5, 4, "a parameter")

    def test_the_rounds_of_a_comptime_for_are_apart(self):
        text = proc("comptime for k in 0..3 {\n    let t: u32 = k\n    mem[DST] = t\n}")
        self.assertEqual(places(text), {"t#1": Reg.Y, "t#2": Reg.Y, "t#3": Reg.Y})
        self.assertEqual(driver.compile_source(text, FILE)[f"{FILE}.lst"].count("STM  [0x50001004] = Y"), 3)


class DiagnosticTest(unittest.TestCase):
    def test_a_statement_after_a_forever_loop(self):
        text = proc("loop { o = high }\nlet v: u16 = 1\nif v == 3 { o = low }", "o: Out<1>")
        error = refused(text.replace("t() on core 0", "t(o = CH0) on core 0"))
        self.assertEqual(error.codes, ("E0301",))
        self.assertEqual(error.diagnostics[0].loc.line, 6)

    def test_a_statement_after_a_break(self):
        text = proc("loop {\n    o = high\n    break\n    let v: u16 = 1\n    if v == 3 { o = low }\n}", "o: Out<1>")
        error = refused(text.replace("t() on core 0", "t(o = CH0) on core 0"))
        self.assertEqual(error.codes, ("E0301",))
        self.assertEqual(error.diagnostics[0].loc.line, 8)

    def test_an_update_that_reads_a_variable_not_yet_written(self):
        # `v += u` reads `v`: it is no hand over of the register of `u`, whose last read it is
        error = refused(proc("let u: u16 = 1\nlet v: u16\nv += u\nmem[DST] = v"))
        self.assertEqual(error.codes, ("E0607",))
        self.assertEqual(error.diagnostics[0].message, "`v` may be read here before it is written")


# ---- the checks of the allocation ----------------------------------------------


class DefectTest(unittest.TestCase):
    """A placement that breaks a rule is a defect of ptmc: the build stops with an InternalError."""

    TEXT = proc("let a: u32 = mem[SRC]\nlet b: u32 = mem[LEN]\nmem[DST] = a\nmem[DST] = b")

    def assert_defect(self, broken, handed=None, text=TEXT):
        original = allocate._assign

        def assign(unit, variables, layout):
            chosen, made = original(unit, variables, layout)
            return broken(dict(chosen)), made if handed is None else handed

        with mock.patch.object(allocate, "_assign", assign):
            with self.assertRaises(InternalError) as raised:
                driver.compile_source(text, FILE)
        self.assertNotIsInstance(raised.exception, PtmcError)
        return str(raised.exception)

    def assert_built_wrong(self, build, text):
        """``build(original, places, merged)`` stands for ``_Layout.build``; the build has to stop."""
        original = allocate._Layout.build
        with mock.patch.object(allocate._Layout, "build",
                               lambda layout, places, merged: build(lambda *args: original(layout, *args), places,
                                                                    merged)):
            with self.assertRaises(InternalError) as raised:
                driver.compile_source(text, FILE)
        self.assertNotIsInstance(raised.exception, PtmcError)
        return str(raised.exception)

    def test_two_values_in_use_at_once_in_one_register(self):
        message = self.assert_defect(lambda chosen: {**chosen, "b": chosen["a"]})
        self.assertIn("the ownership check", message)

    def test_a_u32_in_a_16_bit_register(self):
        message = self.assert_defect(lambda chosen: {**chosen, "a": Reg.A})
        self.assertIn("the width check", message)

    def test_a_hand_over_while_the_first_is_still_read(self):
        # the two become one binding, which the ownership check of the unit cannot see; the variables apart,
        # judged from their reads and writes, can
        message = self.assert_defect(lambda chosen: {**chosen, "b": chosen["a"]}, [("a", "b")])
        self.assertIn("the check of the registers shared: `b` is written in Y at t.ptm:6:5 while `a`, in Y, is "
                      "still to be read", message)
        text = proc("let a: u16 = 3\nlet b: u16 = 5\npub let out: u32\nout += a\nout += b")
        message = self.assert_defect(lambda chosen: {**chosen, "b": chosen["a"]}, [("a", "b")], text)
        self.assertIn("`b` is written in A", message)

    def test_the_variables_apart_run_what_the_unit_and_the_expansion_run(self):
        text = proc("let a: u32 = mem[SRC]\nlet b: u32 = a + 1\nmem[DST] = b")
        # the binding the two became is put in another register than the variables apart
        message = self.assert_built_wrong(
            lambda build, places, merged: build({**places, "a": Reg.X} if merged else places, merged), text)
        self.assertIn("their instructions are not those of the unit", message)

        def drop_last(build, places, merged):
            made = build(places, merged)
            proc = made.proc
            return ir.Unit(ir.Proc(proc.name, proc.params, proc.body[:-1], proc.loc, proc.end, proc.psc, proc.place,
                                   proc.entry), made.instance)

        message = self.assert_built_wrong(drop_last, self.TEXT)
        self.assertIn("their statements are not those of the expansion", message)


if __name__ == "__main__":
    unittest.main()
