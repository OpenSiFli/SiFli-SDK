#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Kernel IR validation, diagnostic locations and call chains."""

from __future__ import annotations

import dataclasses
import os
import sys
import unittest
from typing import List

HERE = os.path.dirname(os.path.realpath(__file__))
ROOT = os.path.realpath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "tools"))
sys.path.insert(0, HERE)

import ptmc_corpus  # noqa: E402
import ptmc_kernel as k  # noqa: E402

from ptmc import diag  # noqa: E402
from ptmc import pipeline  # noqa: E402
from ptmc.diag import CallSite  # noqa: E402
from ptmc.diag import Loc  # noqa: E402
from ptmc.diag import PtmcError  # noqa: E402
from ptmc.kernel import ir  # noqa: E402
from ptmc.kernel import validate  # noqa: E402
from ptmc.machine.isa import Cond  # noqa: E402
from ptmc.machine.isa import Op  # noqa: E402
from ptmc.machine.isa import Reg  # noqa: E402

PIN = k.in_("p")
OUT = k.out("q")
RX = k.shift_in("rx")
TX = k.shift_out("tx")
EVT = k.event("e")
DATA = k.in_("d", 8)
PARAMS = (PIN, OUT, RX, TX, EVT, DATA)
X = k.reg("x", Reg.X)


def codes(unit: ir.Unit) -> List[str]:
    return [found.code for found in validate.diagnostics(unit)]


def body_codes(*body: ir.Stmt) -> List[str]:
    """Numbers the validator reports for a proc with ``body`` and one parameter of every kind."""
    return codes(k.unit(*body, params=PARAMS))


class IrTest(unittest.TestCase):
    def test_idle_is_an_empty_tick_that_holds_one_cycle_less(self):
        self.assertEqual(ir.idle(1, k.HERE), ir.Tick((), 0, k.HERE))
        self.assertEqual(ir.idle(101, k.HERE), ir.Tick((), 100, k.HERE))
        self.assertEqual(ir.idle(0, k.HERE), ir.Skip(k.HERE))
        for cycles in (-1, 1.0, True):
            with self.assertRaises(ValueError):
                ir.idle(cycles, k.HERE)

    def test_a_path_names_a_statement(self):
        inner = k.tick(loc=k.at(5))
        other = k.idle(0, loc=k.at(6))
        branch = k.if_(k.level("p", 1), [k.brk()], [other, inner], loc=k.at(4))
        body = (k.tick(loc=k.at(2)), k.loop(k.tick(loc=k.at(3)), branch))
        paths = [path for path, _stmt in ir.walk(body)]
        self.assertEqual(paths, [(0,), (1,), (1, 0, 0), (1, 0, 1), (1, 0, 1, 0, 0), (1, 0, 1, 1, 0), (1, 0, 1, 1, 1)])
        for path, stmt in ir.walk(body):
            self.assertIs(ir.stmt_at(body, path), stmt)
        self.assertIs(ir.stmt_at(body, (1, 0, 1, 1, 1)), inner)
        self.assertEqual(ir.blocks(branch), (branch.then, branch.orelse))

    def test_the_origin_of_an_inlined_node_is_its_outermost_call(self):
        outer = CallSite("cam.ptm", 17, 9, "fall")
        inner = CallSite("lib.ptm", 4, 5, "level")
        self.assertEqual(Loc("lib.ptm", 8, 3, (outer, inner)).origin, ("cam.ptm", 17, 9))
        self.assertEqual(Loc("cam.ptm", 16, 9).origin, ("cam.ptm", 16, 9))

    def test_a_diagnostic_shows_its_position_the_calls_the_notes_and_the_hint(self):
        loc = Loc("lib.ptm", 8, 3, (CallSite("cam.ptm", 17, 9, "fall"), CallSite("lib.ptm", 4, 5, "level")))
        found = diag.Diagnostic("E0202", "too long", loc, (diag.Note("declared here", k.at(3, 7)), diag.Note("why")),
                                "shorten it")
        self.assertEqual(str(found).splitlines(), [
            "error[E0202]: too long",
            "  --> lib.ptm:8:3",
            "  in `level` called at lib.ptm:4:5",
            "  in `fall` called at cam.ptm:17:9",
            "  note: declared here (test.ptm:3:7)",
            "  note: why",
            "  hint: shorten it",
        ])
        self.assertEqual(diag.error("E0202", "too long", loc).codes, ("E0202",))

    def test_a_diagnostic_takes_a_registered_number_only(self):
        with self.assertRaises(ValueError):
            diag.Diagnostic("E9999", "no such number", k.HERE)
        with self.assertRaises(ValueError):
            PtmcError([])


class ValidateTest(unittest.TestCase):
    def test_the_programs_of_the_corpus_are_well_formed(self):
        for program in ptmc_corpus.CORPUS:
            self.assertEqual(validate.diagnostics(program.unit), [], program.name)

    def test_every_construct_of_the_language_is_accepted(self):
        body = (
            X, k.reg("a", Reg.A), k.reg("y", Reg.YH, pub=True),
            k.let("t0"),
            k.tick(k.update("x", "a", Op.XOR, 3)),
            k.tick(k.update(ir.Fifo("rx"), "x", Op.ADD, 0)),
            k.tick(k.update("x", ir.Fifo("tx"), Op.ADD, 0)),
            k.tick(k.assign("x", 1), hold=0),
            k.tick(k.clear("rx")), k.tick(k.set_events("e")),
            k.tick(k.sample("d", "rx"), k.high("q"), k.toggle("q"), hold=63),
            k.tick(k.emit("q", "tx")),
            k.tick(k.load("x", 0x20000000)), k.tick(k.store("x", 8, base="x")),
            k.wait("p", 1, hold=4, bind="t1"),
            k.wait(ir.EventRef("e"), 0), k.wait(ir.Trigger(127), 1), k.wait(ir.Pad(79), 0),
            k.wait(ir.FifoFlag("rx", ir.Flag.FULL), 1), k.wait(ir.FifoFlag("tx", ir.Flag.EMPTY), 0),
            k.loop(
                k.if_(k.level("p", 1), [k.brk()], [k.cont()]),
                while_=k.compare("x", Cond.NEQDEC, "a")),
            k.loop(k.if_(k.level(ir.EventRef("e"), 0), [k.reg("b", Reg.B), k.drop("b"), k.brk()])),
            k.if_(k.compare("x", Cond.GT, k.ALL1), [k.static_assert("t1", 0, ir.Relation.GE)]),
            k.static_assert("t0", 7, ir.Relation.LE),
            k.drop("x"), k.idle(0),
        )
        self.assertEqual(body_codes(*body), [])

    def test_break_and_continue_belong_to_a_loop(self):
        self.assertEqual(body_codes(k.brk()), ["E0102"])
        self.assertEqual(body_codes(k.if_(k.level("p", 1), [k.cont()])), ["E0102"])
        self.assertEqual(body_codes(k.loop(k.tick()), k.brk()), ["E0102"])
        self.assertEqual(body_codes(k.loop(k.if_(k.level("p", 1), [k.brk()], [k.cont()]))), [])

    def test_a_name_resolves_to_a_declaration_before_it_in_a_block_around_it(self):
        use = k.tick(k.assign("x", 1))
        self.assertEqual(body_codes(X, use), [])
        self.assertEqual(body_codes(use), ["E0103"])
        self.assertEqual(body_codes(use, X), ["E0103"])
        self.assertEqual(body_codes(X, k.loop(k.if_(k.level("p", 1), [use]))), [])
        # the block that declares it has ended
        self.assertEqual(body_codes(k.loop(X, k.brk()), use), ["E0103"])
        self.assertEqual(body_codes(k.if_(k.level("p", 1), [X]), k.drop("x")), ["E0103"])
        # a register is no instant, and an instant no register
        self.assertEqual(body_codes(X, k.static_assert("x", 1)), ["E0103"])
        self.assertEqual(body_codes(k.let("t"), k.tick(k.assign("t", 1))), ["E0103"])
        self.assertEqual(body_codes(k.wait("p", 1, bind="t"), k.static_assert("t", 1)), [])
        self.assertEqual(body_codes(k.static_assert("t", 1), k.let("t")), ["E0103"])
        for stmt in (k.tick(k.load("x", 0, base="b")), k.tick(k.store("b", 0)),
                     k.if_(k.compare("x", Cond.EQ, "b")), k.loop(while_=k.compare("b", Cond.EQ, "x"))):
            self.assertEqual(body_codes(X, stmt), ["E0103"], stmt)

    def test_a_parameter_is_used_as_what_it_is(self):
        for effect in (k.sample("q", "rx"), k.sample("d", "tx"), k.emit("d", "tx"), k.emit("q", "rx"),
                       k.clear("tx"), k.set_events("p"), k.high("p"), k.sample("nobody", "rx"),
                       k.update(ir.Fifo("tx"), "x", Op.ADD, 0), k.update("x", ir.Fifo("rx"), Op.ADD, 0)):
            self.assertEqual(body_codes(X, k.tick(effect)), ["E0103"], effect)
        for stmt in (k.wait("q", 1), k.wait(ir.EventRef("p"), 1), k.wait(ir.FifoFlag("d", ir.Flag.FULL), 1),
                     k.if_(k.level("q", 1)), k.if_(k.level(ir.EventRef("rx"), 1))):
            self.assertEqual(body_codes(stmt), ["E0103"], stmt)

    def test_a_name_is_declared_once(self):
        self.assertEqual(body_codes(X, k.reg("x", Reg.Y)), ["E0104"])
        self.assertEqual(body_codes(X, k.loop(k.let("x"), k.brk())), ["E0104"])
        self.assertEqual(body_codes(k.let("t"), k.wait("p", 1, bind="t")), ["E0104"])
        self.assertEqual(body_codes(k.if_(k.level("p", 1), [X], [k.reg("x", Reg.X)])), ["E0104"])
        self.assertEqual(codes(k.unit(k.tick(), params=[k.shift_in("s"), k.shift_out("s")])), ["E0104"])
        # parameters are a name space of their own
        self.assertEqual(body_codes(k.reg("p", Reg.X), k.tick()), [])

    def test_a_diagnostic_names_the_kind_of_a_name_with_its_article(self):
        def notes(*body: ir.Stmt) -> List[str]:
            (found,) = validate.diagnostics(k.unit(*body, params=PARAMS))
            return [found.message] + [note.message for note in found.notes]

        self.assertEqual(notes(k.let("t"), k.reg("t", Reg.X)),
                         ["`t` is declared twice in the proc", "first declared here, as an instant"])
        self.assertEqual(notes(X, k.let("x")),
                         ["`x` is declared twice in the proc", "first declared here, as a register"])
        self.assertEqual(notes(k.let("t"), k.tick(k.assign("t", 1)))[0], "`t` is an instant, expected a register")
        self.assertEqual(notes(X, k.static_assert("x", 1))[0], "`x` is a register, expected an instant")

    def test_a_value_lies_in_its_domain(self):
        refused = {
            "hold of a tick": k.tick(hold=-1),
            "hold of a wait": k.wait("p", 1, hold=-1),
            "level waited for": k.wait("p", 2),
            "level tested": k.if_(k.level("p", -1)),
            "trigger source 0": k.wait(ir.Trigger(0), 1),
            "trigger source 128": k.wait(ir.Trigger(128), 1),
            "pad 80": k.wait(ir.Pad(80), 1),
            "pin 8 of 8": k.wait(ir.PinRef("d", 8), 1),
            "pin 1 of 1": k.tick(k.high("q", 1)),
            "negative bound": k.static_assert("t", -1),
            "negative rounds": dataclasses.replace(k.loop(k.tick()), rounds=-1),
        }
        for what, stmt in refused.items():
            self.assertEqual(body_codes(k.let("t"), stmt), ["E0105"], what)
        self.assertEqual(body_codes(k.wait(ir.PinRef("d", 7), 0), k.wait(ir.Trigger(1), 1), k.wait(ir.Pad(0), 1)), [])

        params = {
            "width 0": k.in_("w", 0), "width 17": k.out("w", 17),
            "threshold 0": k.shift_in(push_every=0), "threshold 33": k.shift_out(pop_every=33),
            "extra shift 32": k.shift_in(extra_shift=32), "extra shift -1": k.shift_out(extra_shift=-1),
        }
        for what, param in params.items():
            # the channels of a pin group are bound by hand: the group itself is what is refused
            unit = k.unit(k.tick(), params=[param], bind={"w": ()} if what.startswith("width") else None)
            self.assertEqual(codes(unit)[:1], ["E0105"], what)
            self.assertIn(what.split()[-1], validate.diagnostics(unit)[0].message)
        # a pin of a group whose width is no number is not measured against it
        unit = k.unit(k.wait(ir.PinRef("w", 3), 1), params=[k.in_("w", "8")], bind={"w": ()})
        self.assertEqual(codes(unit).count("E0105"), 1)
        accepted = [k.in_("w", 16), k.shift_in(push_every=1, extra_shift=31), k.shift_out(pop_every=32)]
        self.assertEqual(codes(k.unit(k.tick(), params=accepted)), [])

        self.assertEqual(codes(k.unit(k.tick(), psc=256)), ["E0105"])
        self.assertEqual(codes(k.unit(k.tick(), psc=255, core=3)), [])
        self.assertEqual(codes(k.unit(k.tick(), core=4)), ["E0105"])
        self.assertEqual(codes(k.unit(k.tick(), core=None)), [])
        self.assertEqual(codes(k.unit(k.tick(), params=[PIN], bind={"p": 16})), ["E0105"])
        self.assertEqual(codes(k.unit(k.tick(), params=[PIN], bind={"p": 15})), [])
        self.assertEqual(codes(k.unit(k.tick(), params=[EVT], bind={"e": 16})), ["E0105"])
        self.assertEqual(codes(k.unit(k.tick(), params=[EVT], bind={"e": 15})), [])

    def test_an_exported_register_is_declared_at_the_outermost_level(self):
        pub = k.reg("frames", Reg.X, pub=True)
        self.assertEqual(body_codes(pub, k.tick()), [])
        self.assertEqual(body_codes(k.loop(pub, k.tick())), ["E0106"])
        self.assertEqual(body_codes(k.if_(k.level("p", 1), [pub])), ["E0106"])
        self.assertEqual(body_codes(k.loop(k.reg("local", Reg.X), k.tick())), [])

    def test_an_instance_binds_every_pin_and_event_of_its_proc_once(self):
        proc = k.proc(k.tick(), params=[DATA, PIN, EVT])

        def bound(pins, events=(("e", 1),), of="p"):
            return codes(ir.Unit(proc, ir.Instance("i", of, tuple(pins), tuple(events), 0, k.HERE)))

        data = ("d", tuple(range(8)))
        self.assertEqual(bound([data, ("p", (8,))]), [])
        self.assertEqual(bound([data, ("p", (8,))], of="other"), ["E0107"])
        self.assertEqual(bound([data]), ["E0107"])
        self.assertEqual(bound([data, ("p", (8,))], events=()), ["E0107"])
        self.assertEqual(bound([data, ("p", (8,)), ("p", (9,))]), ["E0107"])
        self.assertEqual(bound([data, ("p", (8, 9))]), ["E0107"])
        self.assertEqual(bound([("d", (0, 1, 2, 3, 4, 5, 6, 6)), ("p", (8,))]), ["E0107"])
        self.assertEqual(bound([data, ("p", (8,)), ("e", (9,))]), ["E0107"])
        self.assertEqual(bound([data, ("p", (8,)), ("nobody", (9,))]), ["E0107"])
        # a shift channel is the path of the core and is bound to nothing
        self.assertEqual(codes(k.unit(k.tick(), params=[RX, TX])), [])

    def test_a_core_has_one_shift_channel_of_each_direction(self):
        self.assertEqual(codes(k.unit(k.tick(), params=[RX, TX])), [])
        self.assertEqual(codes(k.unit(k.tick(), params=[RX, k.shift_in("rx2")])), ["E0108"])
        self.assertEqual(codes(k.unit(k.tick(), params=[TX, RX, k.shift_out("tx2")])), ["E0108"])

    def test_a_node_stands_where_its_class_is_allowed(self):
        until = ir.Until(ir.PinRef("p"), 1, k.HERE)
        malformed = {
            "an effect as a statement": (k.high("q"),),
            "a waitable predicate in an if": (ir.If(until, (), (), k.HERE),),
            "a waitable predicate in a while": (ir.Loop((), until, k.HERE),),
            "a testable predicate in a wait": (ir.Wait(k.level("p", 1), 0, k.HERE),),
            "a comparison in a wait": (X, ir.Wait(ir.Until(k.compare("x", Cond.EQ), 1, k.HERE), 0, k.HERE)),
            "a FIFO flag in an if": (k.if_(ir.LevelIs(ir.FifoFlag("rx", ir.Flag.FULL), 1, k.HERE)),),
            "a pad in an if": (k.if_(ir.LevelIs(ir.Pad(3), 1, k.HERE)),),
            "a statement as an effect": (ir.Tick((k.brk(),), 0, k.HERE),),
            "a constant as a destination": (k.tick(k.update(k.ZERO, k.ZERO, Op.ADD, 0)),),
            "a pin condition as a comparison": (X, k.if_(k.compare("x", Cond.EQCH))),
            "a register that is no place": (k.reg("z", Reg.ZERO),),
            "a list as a block": (ir.Loop([k.tick()], None, k.HERE),),
            "a statement without a position": (ir.Tick((), 0, None),),
            "an empty event set": (k.tick(k.set_events()),),
            "an event set twice": (k.tick(k.set_events("e", "e")),),
            "an event that is no name": (k.tick(ir.SetEvents((["e"],), k.HERE)),),
            "a half of a 16 bit register": (k.reg("n", Reg.A), k.tick(k.update(ir.Half("n", True), k.ZERO, Op.ADD, 1))),
            "a half that is no truth value": (X, k.tick(k.update(ir.Half("x", 1), k.ZERO, Op.ADD, 1))),
        }
        for what, body in malformed.items():
            self.assertEqual(body_codes(*body), ["E0101"], what)
        self.assertEqual(codes(ir.Unit(k.proc(k.tick()), None)), ["E0101"])
        self.assertEqual(codes(k.proc(k.tick())), ["E0101"])

    def test_every_finding_is_reported_with_its_position(self):
        unit = k.unit(k.brk(loc=k.at(3, 5)), k.tick(k.assign("x", 1, k.at(4, 9)), loc=k.at(4, 5)),
                      k.tick(hold=-2, loc=k.at(5)))
        found = validate.diagnostics(unit)
        self.assertEqual([(each.code, str(each.loc)) for each in found],
                         [("E0102", "test.ptm:3:5"), ("E0103", "test.ptm:4:9"), ("E0105", "test.ptm:5:1")])
        with self.assertRaises(PtmcError) as raised:
            validate.check(unit)
        self.assertEqual(raised.exception.diagnostics, tuple(found))
        validate.check(k.unit(k.tick()))

    def test_a_second_declaration_points_at_the_first(self):
        found = validate.diagnostics(k.unit(k.reg("x", Reg.X, loc=k.at(2)), k.reg("x", Reg.Y, loc=k.at(7)), k.tick()))
        self.assertEqual(str(found[0].loc), "test.ptm:7:1")
        self.assertEqual([str(note.loc) for note in found[0].notes], ["test.ptm:2:1"])
        self.assertIsNotNone(found[0].hint)


class PipelineTest(unittest.TestCase):
    def test_a_pass_that_finds_errors_stops_the_pipeline(self):
        # the break is outside a loop and the tick does not fit an instruction: only the first is reported
        unit = k.unit(X, k.brk(), k.tick(k.assign("x", 1), hold=1))
        with self.assertRaises(PtmcError) as raised:
            pipeline.build(unit)
        self.assertEqual(raised.exception.codes, ("E0102",))


if __name__ == "__main__":
    unittest.main()
