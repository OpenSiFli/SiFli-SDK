# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""TCM and RAM placement, exact timing fragments and generated RAM loads."""

from __future__ import annotations

import itertools
import os
import re
import sys
import unittest
from typing import Dict
from typing import List

HERE = os.path.dirname(os.path.realpath(__file__))
ROOT = os.path.realpath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "tools"))
sys.path.insert(0, HERE)

import ptmc_host_c  # noqa: E402

from ptmc import artifacts  # noqa: E402
from ptmc import driver  # noqa: E402
from ptmc import frontend  # noqa: E402
from ptmc import pipeline  # noqa: E402
from ptmc.backend.layout import Image  # noqa: E402
from ptmc.diag import PtmcError  # noqa: E402
from ptmc.kernel import ir  # noqa: E402
from ptmc.kernel.rules import Role  # noqa: E402
from ptmc.machine.env import Unfinished  # noqa: E402
from ptmc.machine.isa import Reg  # noqa: E402
from ptmc.verify import dynamic  # noqa: E402
from ptmc.verify import structure  # noqa: E402

SCAN = """const MUX    = 0x50001000
const START  = 0x50001004
const STATUS = 0x50001008
const RESULT = 0x5000100C

proc scan(alarm: Out<1>{params}) {{
    pub let rounds: u32
    loop {{
        comptime for ch in 0..4 {{
            mem[MUX] = ch
            mem[START] = 1
            let st: u32
            loop {{ st = mem[STATUS] }} while st != 0
            let v: u32 = mem[RESULT]
            if v > 3000 {{ alarm = high }}
        }}
        rounds += 1
        alarm = low
{tail}    }}
}}

instance s = scan(alarm = CH0{bind})
"""
#: A four-cycle pulse at the end of every round.
PULSE = """        let t = now
        sync = high
        idle 3
        static_assert(now - t == 4cyc)
        sync = low
"""

PACER = """const CTRL   = 0x50001000
const STATUS = 0x50001004

proc pacer(ready: In<1>, done: Out<1>){place} {{
    pub let rounds: u32
    loop {{
        wait ready == 1
        repeat 1000 {{
            mem[CTRL] = 0x00010003
            let st: u32
            loop {{ st = mem[STATUS] }} while st != 0
        }}
        done = high
        rounds += 1
        done = low
{more}    }}
}}

instance p = pacer(ready = CH0, done = CH1)
"""


def scan(pulse: bool = False) -> str:
    if pulse:
        return SCAN.format(params=", sync: Out<1>", tail=PULSE, bind=", sync = CH1")
    return SCAN.format(params="", tail="", bind="")


def built(text: str, name: str = "scan.ptm"):
    lowered = frontend.lower(text, name)
    return lowered, pipeline.build(lowered.unit, dynamic=True)


def refused(text: str, name: str = "test.ptm") -> PtmcError:
    with unittest.TestCase().assertRaises(PtmcError) as raised:
        built(text, name)
    return raised.exception


def rows(listing: str) -> List[Dict[str, str]]:
    """The rows of a listing after its header, by the label of each column; ``source`` holds the line too."""
    lines = listing.splitlines()
    start = next(index for index, line in enumerate(lines) if not line.startswith(";"))
    labels = [(match.group(), match.start()) for match in re.finditer(r"\S+", lines[start])]
    ends = [at for _label, at in labels[1:]] + [None]
    return [{label: line[at:end].strip() for (label, at), end in zip(labels, ends)} for line in lines[start + 1:]]


class ScanTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.text = scan()
        cls.lowered, cls.image = built(cls.text)
        cls.files, cls.line = driver.build_source(cls.text, "scan.ptm")

    def test_it_runs_from_ram_and_the_build_says_so(self):
        image = self.image
        self.assertTrue(image.placement.ram)
        self.assertEqual((len(image.words), len(image.ram)), (4, 43))
        self.assertEqual(self.line, "scan.ptm: `s`: 4 words in TCM, 43 words in RAM (the program does not fit "
                                    "the 16 words of a TCM window)")
        self.assertIsNone(driver.build_source(PACER.format(place="", more=""), "pacer.ptm")[1])

    def test_the_tcm_holds_the_entry_and_the_end_word(self):
        image = self.image
        self.assertEqual([origin.role for origin in image.origins], [Role.ENTRY] * 3 + [Role.END])
        self.assertEqual((image.config.ccr["END0"], image.config.ccr["REP"]), (3, 255))
        self.assertEqual(image.entry, Reg.X)
        self.assertEqual(self.lowered.unit.proc.entry, Reg.X)
        self.assertEqual(image.ram_origins[-1].role, Role.LEAVE)

    def test_the_header_exports_the_words_of_the_buffer(self):
        header = self.files["scan.ptm.h"]
        self.assertRegex(header, r"#define PTMP_S_TCM_WORDS\s+4U")
        self.assertRegex(header, r"#define PTMP_S_RAM_WORDS\s+43U")
        text = " ".join(line.strip(" *") for line in header.splitlines())
        self.assertIn("stop the core with HAL_PTM_CoreStop() before HAL_PTM_CoreReset() or HAL_PTM_CoreDeInit()",
                      text)
        self.assertIn("HAL_ERROR when hcore is NULL, or when the buffer is not in HPSYS RAM", text)

    def test_the_listing_has_two_segments(self):
        listing = self.files["scan.ptm.lst"]
        head = [line for line in listing.splitlines() if line.startswith(";")]
        self.assertEqual(head[0], "; scan as `s` on any core: 4 words in TCM (entry 3, end 1), 43 words in RAM, "
                                  "PSC=0, REP=255, END0=3, END1=0")
        self.assertEqual(head[1], "; placed in RAM: the program does not fit the 16 words of a TCM window")
        self.assertEqual(head[2], "; variables: rounds = Y (pub), st = X, v = X; borrowed: X (scan.ptm:10), "
                                  "X (scan.ptm:11), A (scan.ptm:15); the entry uses X")
        table = rows(listing)
        self.assertEqual([row["seg"] for row in table], ["tcm"] * 4 + ["ram"] * 43)
        self.assertEqual([row["addr"] for row in table], [str(n) for n in range(4)] + [str(n) for n in range(43)])
        self.assertEqual([row["instruction"] for row in table[:4]],
                         ["SET  XL = <ram>", "SET  XH = <ram>", "JMP  X", "WAIT"])
        self.assertEqual([row["source"] for row in table[:4]], ["scan.ptm:6   (entry)"] * 3 +
                         ["scan.ptm:20  (end: the loop wraps here)"])
        self.assertEqual(table[-1]["instruction"], "JMP  TCM3")
        self.assertEqual(table[-1]["source"], "scan.ptm:20  (to the end)")

    def test_every_gap_in_ram_is_a_lower_bound(self):
        gaps = [self.image.timing.gaps.get((origin.path, origin.role)) for origin in self.image.ram_origins]
        self.assertTrue(any(gap is not None for gap in gaps))
        self.assertTrue(all(gap is None or gap.hi is None for gap in gaps))
        self.assertIsNone(self.image.timing.rounds[(1,)].hi)

    def test_the_interpreters_agree(self):
        unit = self.lowered.unit
        correspondence = structure.check(self.image, unit)
        self.assertEqual(correspondence.tcm, 4)
        outcomes = set()
        for scenario in dynamic.scenarios(unit, 7, 12):
            source, words = dynamic.compare(self.image, unit, correspondence, scenario)
            outcomes.add(type(source.outcome))
            # the instruction level interpreter fetched from the buffer: an address of HPSYS RAM started
            self.assertTrue(any(address >= dynamic.RAM_BASE for _tick, address in words.starts))
        self.assertIn(Unfinished, outcomes)


class FragmentTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.text = scan(pulse=True)
        cls.lowered, cls.image = built(cls.text)
        cls.files = artifacts.generate(cls.lowered.unit, cls.image, "scan", frontend.sources(cls.text, "scan.ptm"),
                                       cls.lowered.placed)

    def test_the_three_instructions_of_the_pulse_are_in_the_tcm(self):
        image = self.image
        (fragment,) = image.placement.fragments
        self.assertEqual(fragment.words, 3)
        steps = [(origin.loc.line, origin.role) for origin in image.origins if origin.role is Role.STEP]
        self.assertEqual(steps, [(20, Role.STEP), (21, Role.STEP), (23, Role.STEP)])
        self.assertEqual(len(image.words), 3 + 3 + 3 + 1)
        self.assertEqual([origin.role for origin in image.origins][6:9], [Role.RETURN] * 3)
        self.assertEqual(sum(origin.role is Role.ENTER for origin in image.ram_origins), 1)

    def test_the_pulse_is_exactly_4_cycles(self):
        table = rows(self.files["scan.ptm.lst"])
        low = next(row for row in table if row["seg"] == "tcm" and row["source"].endswith("sync = low"))
        self.assertEqual(low["gap"], "== 4")
        high = next(row for row in table if row["seg"] == "tcm" and row["source"].endswith("sync = high"))
        self.assertTrue(high["gap"].startswith(">= "), high)

    def test_an_exact_time_of_a_signature_stays_in_the_tcm(self):
        text = PACER.format(place=" in ram", more="        pulse()\n").replace(
            "proc pacer(ready: In<1>, done: Out<1>)", "fn pulse() ! { time: 3cyc } {\n    idle 3\n}\n\n"
            "proc pacer(ready: In<1>, done: Out<1>)")
        _lowered, image = built(text, "pacer.ptm")
        (fragment,) = image.placement.fragments
        self.assertEqual(fragment.words, 1)
        # in the TCM the same proc has no assertion of the signature
        tcm = frontend.lower(text.replace(" in ram", ""), "pacer.ptm").unit
        self.assertFalse(any(isinstance(stmt, ir.StaticAssert) for _path, stmt in ir.walk(tcm.proc.body)))


#: A pulse of exactly 2 cycles in a proc in RAM, ``after`` the statements right after the assertion.
AFTER = """const CTRL = 0x50001000

fn both(q: Out<1>) {{
    q = low
    mem[CTRL] = 0x00010003
}}

proc after(p: In<1>, q: Out<1>, r: Out<1>) in ram {{
    let n: u32 = 0
    loop {{
        n += 1
        let t = now
        q = high
        idle 1
        static_assert(now - t == 2cyc)
{after}    }}
}}

instance a = after(p = CH0, q = CH1, r = CH2)
"""


def after(statements: str) -> str:
    return AFTER.format(after="".join(f"        {line}\n" for line in statements.splitlines()))


class AfterTheAssertionTest(unittest.TestCase):
    def lines_in_tcm(self, image: Image) -> List[int]:
        """Lines of the source statements the words of the TCM come from, but those of the place."""
        placed = (Role.ENTRY, Role.RETURN, Role.END)
        return [origin.loc.origin[1] for origin in image.origins if origin.role not in placed]

    def test_a_statement_of_several_instructions_joins_whole(self):
        for statements, words in (("mem[CTRL] = 0x00010003\nq = low", 5), ("both(q)\nmem[CTRL] = 5", 6)):
            with self.subTest(statements=statements):
                _lowered, image = built(after(statements), "after.ptm")
                (fragment,) = image.placement.fragments
                self.assertEqual(fragment.words, words)
                self.assertEqual(self.lines_in_tcm(image), [13, 14] + [16] * (words - 2))
                # its first instruction starts at the instant asserted
                first = next(origin for origin in image.origins if origin.loc.origin[1] == 16)
                self.assertEqual(str(image.timing.at(first.path, Role.STEP)["t"]), "2")
                self.assertFalse(any(origin.loc.origin[1] == 17 and origin.role is Role.STEP
                                     for origin in image.origins))

    def test_a_whole_statement_that_does_not_fit_is_E0401(self):
        text = after("mem[CTRL] = 0x00010003\nn += 1\nlet u = now\nq = high\nidle 1\n"
                     "static_assert(now - u == 2cyc)\nmem[CTRL] = 0x00010003")
        error = refused(text, "after.ptm")
        self.assertEqual(error.codes, ("E0401",))
        found = error.diagnostics[0]
        # the proc does not wrap at its loop, so there is no end word
        self.assertEqual(found.message, "proc `after` keeps 19 words in the TCM, the TCM window of a core holds 16")
        self.assertEqual([note.message for note in found.notes][2:4], [
            "8 words: the 5 this time assertion keeps in the TCM and 3 that go back to RAM"] * 2)

    def test_an_assertion_inside_an_if_keeps_nothing_after_the_if(self):
        text = after("if p == 1 {\n    idle 1\n    static_assert(now - t == 4cyc)\n    q = low\n}\nr = toggle")
        _lowered, image = built(text, "after.ptm")
        (fragment,) = image.placement.fragments
        # q = high, idle 1, the jump of the if, idle 1 and q = low; not r = toggle after the if
        self.assertEqual(fragment.words, 5)
        self.assertEqual(self.lines_in_tcm(image), [13, 14, 16, 17, 19])

    def test_a_statement_with_a_branch_or_a_loop_stays_out(self):
        for statements, line in (("if p == 1 {\n    r = toggle\n}\nq = low", 16),
                                 ("repeat 3 { r = toggle }\nq = low", 16)):
            with self.subTest(statements=statements):
                lowered, image = built(after(statements), "after.ptm")
                (fragment,) = image.placement.fragments
                self.assertEqual(fragment.words, 2)
                self.assertNotIn(line, self.lines_in_tcm(image))
        text = after("if p == 1 {\n    r = toggle\n}\nq = low")
        lowered, image = built(text, "after.ptm")
        table = rows(artifacts.generate(lowered.unit, image, "after", frontend.sources(text, "after.ptm"))
                     ["after.ptm.lst"])
        # it starts after the way back to RAM: the instant asserted is where that starts
        low = next(row for row in table if row["source"].endswith("q = low"))
        self.assertEqual((low["seg"], low["gap"]), ("ram", ">= 6"))
        branch = next(row for row in table if row["source"].endswith("if p == 1 {"))
        self.assertEqual(branch["seg"], "ram")

    def test_an_if_of_two_comparisons_stays_out_whole(self):
        # each operand of `&&` and `||` loads its constant before the jump at the `if`
        def indent(text: str) -> str:
            return "".join(f"    {line}\n" for line in text.splitlines())

        text = ("proc both(q: Out<1>, r: Out<1>) in ram {{\n    pub let a: u16\n    pub let w: u32\n    loop {{\n"
                "{body}    }}\n}}\n\ninstance i = both(q = CH1, r = CH2)\n")
        pulse = "let t = now\nq = high\nidle 1\nstatic_assert(now - t == 2cyc)\n"
        nested = "loop {\n" + indent(pulse + "if a > 3000 || w > 100000 { break }\nq = low") + "}\nr = toggle"
        for body, lines in ((pulse + "if w > 100000 && a > 3000 { r = toggle }\nq = low", [6, 7]),
                            (pulse + "if a > 3000 && w > 100000 { r = toggle }\nq = low", [6, 7]),
                            (nested, [7, 8])):
            with self.subTest(body=body):
                _lowered, image = built(text.format(body=indent(indent(body))), "both.ptm")
                self.assertEqual([fragment.words for fragment in image.placement.fragments], [2])
                self.assertEqual(self.lines_in_tcm(image), lines)

    def test_an_assertion_at_the_end_of_a_block_keeps_nothing_after_it(self):
        text = after("loop {\n    let u = now\n    q = high\n    idle 1\n    static_assert(now - u == 2cyc)\n"
                     "} while p == 1\nq = low")
        _lowered, image = built(text, "after.ptm")
        self.assertEqual([fragment.words for fragment in image.placement.fragments], [2, 2])

    def test_each_round_of_a_comptime_for_is_a_statement_of_its_own(self):
        # right after the assertion: the first round only
        lowered, image = built(after("comptime for i in 0..8 { r = toggle }"), "after.ptm")
        (fragment,) = image.placement.fragments
        self.assertEqual(fragment.words, 3)
        self.assertEqual(self.lines_in_tcm(image), [13, 14, 16])
        self.assertEqual(len(image.words), 3 + 3 + 3)

    def test_the_next_round_of_a_comptime_for_joins_the_fragment(self):
        # the assertion ends the body: the first statement of the next round starts at the instant asserted,
        # so the rounds make one fragment and the gaps between them are exact
        text = ("proc tail(q: Out<1>, r: Out<1>) in ram {\n    pub let n: u32\n    loop {\n"
                "        mem[0x50001000] = n\n        comptime for i in 0..4 {\n            r = toggle\n"
                "            let t = now\n            q = high\n            static_assert(now - t == 1cyc)\n"
                "        }\n        q = low\n        n += 1\n    }\n}\n\ninstance a = tail(q = CH1, r = CH2)\n")
        lowered, image = built(text, "tail.ptm")
        (fragment,) = image.placement.fragments
        self.assertEqual((fragment.words, len(image.words)), (8, 15))
        files = artifacts.generate(lowered.unit, image, "tail", frontend.sources(text, "tail.ptm"))
        table = [row for row in rows(files["tail.ptm.lst"]) if row["seg"] == "tcm" and row["gap"]]
        self.assertEqual([row["gap"] for row in table][-7:], ["== 1"] * 7)

    def test_a_call_in_the_next_round_is_a_call_of_its_own(self):
        # one call site in two rounds is two calls: the fragment is that of the call written twice
        text = ("fn mark(q: Out<1>, r: Out<1>) {{\n    r = toggle\n    r = toggle\n    let t = now\n    q = high\n"
                "{idle}    q = low\n    static_assert(now - t == {time}cyc)\n}}\n\n"
                "fn twice(q: Out<1>, r: Out<1>) {{\n    comptime for i in 0..2 {{ mark(q, r) }}\n}}\n\n"
                "proc calls(q: Out<1>, r: Out<1>) in ram {{\n    pub let n: u32\n    loop {{\n{body}    }}\n}}\n\n"
                "instance a = calls(q = CH1, r = CH2)\n")
        cases = (("", 2, "mem[0x50001000] = n\n{calls}n += 1\n", 7, 14),
                 ("    idle 1\n", 3, "n += 1\nmem[0x50001000] = n\n{calls}", 8, 15))
        for idle, time, body, words, tcm in cases:
            images = {}
            for calls in ("mark(q, r)\nmark(q, r)\n", "comptime for i in 0..2 { mark(q, r) }\n", "twice(q, r)\n"):
                lines = "".join(f"        {line}\n" for line in body.format(calls=calls).splitlines())
                with self.subTest(idle=idle, calls=calls):
                    _lowered, image = built(text.format(idle=idle, time=time, body=lines), "calls.ptm")
                    self.assertEqual([fragment.words for fragment in image.placement.fragments], [words])
                    self.assertEqual(len(image.words), tcm)
                    images[calls] = image.words
            self.assertEqual(len(set(images.values())), 1)

    def test_the_test_at_the_end_of_a_loop_body_ends_the_statement_after_the_last_round(self):
        # a `<=` or `>=` loop tests its condition at the end of its body, at the position of the loop
        text = ("proc tail(q: Out<1>, r: Out<1>) in ram {{\n    pub let a: u16\n    pub let b: u16\n    loop {{\n"
                "        a += 1\n{rounds}        q = low\n{rest}    }} while a {test} b\n}}\n\n"
                "instance i = tail(q = CH1, r = CH2)\n")
        pulse = "let t{n} = now\nq = high\nstatic_assert(now - t{n} == 1cyc)\n"
        looped = "comptime for i in 0..2 {\n" + "".join(f"    {line}\n" for line in pulse.splitlines()) + "}\n"
        written = pulse.format(n=0) + pulse.format(n=1)
        for test, rest in itertools.product(("<=", ">=", "<"), ("", "r = toggle\n")):
            with self.subTest(test=test, rest=rest):
                images = []
                for rounds in (looped.replace("{n}", ""), written):
                    lines = "".join(f"        {line}\n" for line in rounds.splitlines())
                    source = text.format(rounds=lines, rest=rest and "        " + rest, test=test)
                    _lowered, image = built(source, "tail.ptm")
                    # `q = low` joins the fragment of the last round
                    self.assertIn(source[:source.index("q = low")].count("\n") + 1, self.lines_in_tcm(image))
                    images.append(image.words)
                self.assertEqual(images[0], images[1])


class WrittenPlaceTest(unittest.TestCase):
    def test_a_proc_in_tcm_of_17_words_is_an_error(self):
        more = "        idle 1\n" * 6
        self.assertEqual(len(built(PACER.format(place=" in tcm", more=more[:-15]), "pacer.ptm")[1].words), 16)
        error = refused(PACER.format(place=" in tcm", more=more), "pacer.ptm")
        self.assertEqual(error.codes, ("E0401",))
        found = error.diagnostics[0]
        self.assertIn("takes 17 words", found.message)
        self.assertIn("the proc is written `in tcm`", [note.message for note in found.notes])
        # without `in tcm` it goes to RAM
        self.assertTrue(built(PACER.format(place="", more=more), "pacer.ptm")[1].placement.ram)

    def test_a_short_proc_in_ram_runs_from_ram(self):
        lowered, image = built(PACER.format(place=" in ram", more=""), "pacer.ptm")
        self.assertTrue(image.placement.ram)
        self.assertEqual(image.placement.why, "the proc is written `in ram`")
        self.assertEqual(len(image.words), 4)
        self.assertEqual(len(image.ram), 11 + 1)
        listing = artifacts.generate(lowered.unit, image, "pacer")["pacer.ptm.lst"]
        self.assertIn("; placed in RAM: the proc is written `in ram`", listing)

    def test_another_place_is_a_syntax_error(self):
        error = refused(PACER.format(place=" in flash", more=""))
        self.assertEqual(error.codes, ("E0703",))
        self.assertIn("`tcm` or `ram`", error.diagnostics[0].message)

    def test_a_program_in_the_tcm_keeps_its_listing(self):
        lowered, image = built(PACER.format(place="", more=""), "pacer.ptm")
        listing = artifacts.generate(lowered.unit, image, "pacer")["pacer.ptm.lst"]
        self.assertFalse(image.placement.ram)
        self.assertTrue(listing.splitlines()[0].startswith("; pacer as `p` on any core: 11 words in TCM, PSC=0"))
        self.assertTrue(re.search(r"^addr\s+word\s+instruction", listing, re.M))
        self.assertNotIn("seg", listing)


class RefusedTest(unittest.TestCase):
    """What cannot run from RAM, and why."""

    def test_both_shift_channels_leave_no_entry(self):
        text = ("proc bridge(rx: ShiftIn<dir = Right, push_every = 8, block = true>, d: In<1>,\n"
                "            tx: ShiftOut<dir = Right, pop_every = 8, block = true>, q: Out<1>) {\n"
                + "    rx.sample(d)\n    tx.emit(q)\n" * 9 + "}\n"
                "instance b = bridge(d = CH0, q = CH1)\n")
        error = refused(text, "bridge.ptm")
        self.assertEqual(error.codes, ("E0822",))
        found = error.diagnostics[0]
        self.assertEqual(found.message, "`bridge` does not fit a TCM window and cannot be placed in RAM")
        self.assertEqual((found.loc.line, found.loc.col), (1, 6))
        self.assertEqual([note.message for note in found.notes], [
            "it takes 18 words, and a TCM window holds 16",
            "entering RAM goes through X or Y, and both hold a value across the entry: X the shift channel `tx`, "
            "Y the shift channel `rx`"])

    def test_one_shift_channel_takes_the_other_register(self):
        for param, call, entry in (("tx: ShiftOut<dir = Right, pop_every = 8, block = true>", "tx.emit(q)", Reg.Y),
                                   ("rx: ShiftIn<dir = Right, push_every = 8, block = true>", "rx.sample(d)", Reg.X)):
            text = (f"proc one({param}, d: In<1>, q: Out<1>) {{\n" + f"    {call}\n    q = toggle\n" * 9 + "}\n"
                    "instance o = one(d = CH0, q = CH1)\n")
            with self.subTest(param=param):
                lowered, image = built(text, "one.ptm")
                self.assertEqual(image.entry, entry)

    def test_a_value_held_across_the_way_back_to_ram_is_not_in_the_entry_register(self):
        body = ("    let v: u32 = mem[A]\n{second}    let t = now\n    q = high\n    idle 2\n"
                "    static_assert(now - t == 3cyc)\n    q = low\n    mem[A] = v\n{third}")
        head = "const A = 0x50001000\nconst B = 0x50001004\nproc held(q: Out<1>) in ram {\n"
        tail = "}\ninstance h = held(q = CH0)\n"
        lowered, image = built(head + body.format(second="", third="") + tail, "held.ptm")
        (variable,) = [each for each in lowered.placed if each.variable.name == "v"]
        self.assertIsNot(variable.place, image.entry)
        error = refused(head + body.format(second="    let w: u32 = mem[B]\n", third="    mem[B] = w\n") + tail,
                        "held.ptm")
        self.assertEqual(error.codes, ("E0822",))
        found = error.diagnostics[0]
        self.assertEqual(found.message, "`held` cannot be placed in RAM")
        self.assertEqual(found.notes[-1].message,
                         "entering RAM goes through X or Y, and both hold a value across the entry: X `w`, Y `v`")

    def test_the_parts_in_the_tcm_take_more_than_a_window(self):
        pulse = "    let t{n} = now\n    q = high\n    idle 2\n    static_assert(now - t{n} == 3cyc)\n    q = low\n" \
                "    mem[0x50001000] = 1\n"
        text = "proc many(q: Out<1>) {\n" + "".join(pulse.format(n=n) for n in range(4)) + "}\n" \
               "instance m = many(q = CH0)\n"
        error = refused(text, "many.ptm")
        self.assertEqual(error.codes, ("E0401",))
        found = error.diagnostics[0]
        self.assertEqual(found.message, "proc `many` keeps 28 words in the TCM, the TCM window of a core holds 16")
        self.assertEqual([note.message for note in found.notes], [
            "the proc runs from RAM (the program does not fit the 16 words of a TCM window), and these parts of it "
            "stay in the TCM",
            "3 words: the entry, which jumps to RAM"] + [
            "6 words: the 3 this time assertion keeps in the TCM and 3 that go back to RAM"] * 4 + [
            "1 word: the end of the task, which the machine only finds in the TCM"])

    def test_an_assertion_that_control_leaves_in_the_middle(self):
        text = ("proc leave(p: In<1>, q: Out<1>) in ram {\n    loop {\n        let t = now\n"
                "        if p == 1 { break }\n        q = toggle\n        static_assert(now - t <= 5cyc)\n    }\n"
                "    q = low\n}\ninstance l = leave(p = CH0, q = CH1)\n")
        error = refused(text, "leave.ptm")
        self.assertEqual(error.codes, ("E0403",))
        self.assertEqual(error.diagnostics[0].loc.line, 6)

    def test_a_jump_in_ram_reaches_127_words(self):
        # the break jumps over the toggles and the jump back of the loop
        for count, refused_ in ((125, False), (126, True)):
            text = ("proc far(p: In<1>, q: Out<1>) {\n    loop {\n        if p == 1 { break }\n"
                    + "        q = toggle\n" * count + "    }\n}\ninstance f = far(p = CH0, q = CH1)\n")
            with self.subTest(count=count):
                if refused_:
                    self.assertEqual(refused(text, "far.ptm").codes, ("E0402",))
                else:
                    self.assertTrue(built(text, "far.ptm")[1].placement.ram)


_CC = ptmc_host_c.find_cc()


@unittest.skipIf(_CC is None, ptmc_host_c.NO_CC)
class LoadTest(unittest.TestCase):
    """The load function of a program in RAM, compiled on the host against stubs of the HAL."""

    @classmethod
    def setUpClass(cls) -> None:
        cls.status = ptmc_host_c.hal_status()
        text = scan(pulse=True)
        cls.lowered, cls.image = built(text)
        files = artifacts.generate(cls.lowered.unit, cls.image, "scan")
        cls.program = ptmc_host_c.Program(_CC, files, "s", "scan", ram=True)

    @classmethod
    def tearDownClass(cls) -> None:
        cls.program.close()

    def test_it_stops_the_core_copies_the_words_and_loads_the_entry(self):
        for where in ("inside", "exact"):
            with self.subTest(where=where):
                done = self.program.load_ram(0, where)
                self.assertEqual(done.calls, ("stop", "dsb", "load", "config", "io", "reset"))
                self.assertTrue(done.same_handle)
                self.assertEqual(done.returned, self.status["HAL_OK"])
                self.assertEqual(done.at_dsb, self.image.ram)
                self.assertEqual(done.ram, self.image.ram)
                self.assertEqual(done.words, dynamic.patched(self.image, done.address))

    def test_the_tcm_names_the_buffer(self):
        done = self.program.load_ram(0)
        image = self.image
        # the entry: the halves of the address of word 0; the way back: of the word after the fragment
        self.assertEqual(done.words[0] & 0xFFFF, done.address & 0xFFFF)
        self.assertEqual(done.words[1] & 0xFFFF, done.address >> 16)
        back = next(patch.target for patch in image.patches if patch.address == 6)
        self.assertEqual(image.ram_origins[back].role, Role.LEAVE)
        self.assertEqual(done.words[6] & 0xFFFF, (done.address + 4 * back) & 0xFFFF)
        self.assertEqual(done.words[7] & 0xFFFF, (done.address + 4 * back) >> 16)

    def test_a_buffer_out_of_hpsys_ram_loads_nothing(self):
        for where in ("below", "above"):
            with self.subTest(where=where):
                done = self.program.load_ram(0, where)
                self.assertEqual(done.calls, ("stop",))
                self.assertEqual(done.returned, self.status["HAL_ERROR"])
                self.assertEqual(done.ram, (0,) * len(self.image.ram))
                self.assertEqual(done.words, ())

    def test_a_failing_call_ends_the_load(self):
        error = self.status["HAL_BUSY"]
        for fail, calls in (("stop", ("stop",)), ("load", ("stop", "dsb", "load")),
                            ("reset", ("stop", "dsb", "load", "config", "io", "reset"))):
            with self.subTest(fail=fail):
                done = self.program.load_ram(0, fail=fail, status=error)
                self.assertEqual(done.calls, calls)
                self.assertEqual(done.returned, error)


if __name__ == "__main__":
    unittest.main()
