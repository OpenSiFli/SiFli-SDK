#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""An instance and its bindings: from ``instance`` to :class:`ptmc.kernel.ir.Instance`.

A group is bound pin 0 first; each binding is checked against the chip (the
channels and events that exist, the cores), against its parameter (kind and
width), and against the other bindings (a channel or an event is one pin).
"""

from __future__ import annotations

import os
import sys
import unittest

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "tools"))
sys.path.insert(0, HERE)

import ptmc_front as front  # noqa: E402
import ptmc_kernel as k  # noqa: E402

PARAMS = "d: In<8>, p: In<1>, q: Out<2>, e: Event, rx: ShiftIn<dir = Right, push_every = 8, block = false>"
BIND = "d = CH[0..8], p = CH8, q = CH[0..2], e = EVT5"


def instance(bind: str = BIND, core: str = " on core 3", params: str = PARAMS):
    return front.unit(front.program("idle 1", params=params, bind=bind, core=core)).instance


def codes(bind: str = BIND, core: str = " on core 3", params: str = PARAMS):
    return front.codes(front.program("idle 1", params=params, bind=bind, core=core))


class InstanceTest(unittest.TestCase):
    def test_bindings_in_the_order_of_the_parameters(self):
        made = instance("e = EVT5, q = CH[0..2], p = CH8, d = CH[0..8]")
        self.assertEqual(made.pins, (("d", tuple(range(8))), ("p", (8,)), ("q", (0, 1))))
        self.assertEqual(made.events, (("e", 5),))
        self.assertEqual((made.name, made.proc, made.core, made.loc), ("main", "t", 3, k.at(4)))

    def test_a_group_is_bound_pin_0_first_from_the_lower_bound(self):
        self.assertEqual(instance("d = CH[4..12], p = CH0, q = CH[14..16], e = EVT0").pins,
                         (("d", (4, 5, 6, 7, 8, 9, 10, 11)), ("p", (0,)), ("q", (14, 15))))
        self.assertEqual(instance(f"d = CH[{3} + 1..12], p = CH0, q = CH[14..16], e = EVT0").pins[0][1][0], 4)

    def test_without_a_core(self):
        self.assertIsNone(instance(core="").core)
        self.assertEqual(instance(core=" on core 0").core, 0)

    def test_inputs_and_outputs_are_two_directions(self):
        made = instance("d = CH[0..8], p = CH8, q = CH[7..9], e = EVT0")
        self.assertEqual(made.pins[2], ("q", (7, 8)))

    def test_an_instance_of_something_that_is_no_proc(self):
        text = front.program("idle 1", params="", bind="").replace("instance main = t(", "instance main = rise(")
        self.assertEqual(front.codes(text), ("E0901",))
        text = front.program("idle 1", params="", bind="").replace("instance main = t(", "instance main = tt(")
        error = front.refused(text)
        self.assertEqual(error.codes, ("E0901",))
        self.assertEqual(error.diagnostics[0].hint, "did you mean `t`?")

    def test_a_binding_that_matches_no_parameter(self):
        cases = ["d = CH[0..8], p = CH8, q = CH[0..2], e = EVT5, z = CH9",
                 "d = CH[0..8], p = CH8, p = CH9, q = CH[0..2], e = EVT5",
                 "d = CH[0..8], p = EVT1, q = CH[0..2], e = EVT5",
                 "d = CH[0..8], p = CH8, q = CH[0..2], e = CH5",
                 "d = CH[0..8], p = CH8, q = CH[0..2], e = EVT5, rx = CH9"]
        for bind in cases:
            self.assertEqual(codes(bind), ("E0902",), bind)

    def test_a_channel_or_event_outside_the_chip(self):
        for bind in ("d = CH[0..8], p = CH16, q = CH[0..2], e = EVT5",
                     "d = CH[10..18], p = CH8, q = CH[0..2], e = EVT5",
                     "d = CH[0..8], p = CH8, q = CH[0..2], e = EVT16"):
            self.assertEqual(codes(bind), ("E0903",), bind)

    def test_a_binding_as_wide_as_its_parameter_is_not(self):
        for bind in ("d = CH[0..9], p = CH8, q = CH[0..2], e = EVT5",
                     "d = CH[0..7], p = CH8, q = CH[0..2], e = EVT5",
                     "d = CH3, p = CH8, q = CH[0..2], e = EVT5",
                     "d = CH[0..8], p = CH[8..8], q = CH[0..2], e = EVT5",
                     "d = CH[0..8], p = CH[9..8], q = CH[0..2], e = EVT5"):
            self.assertEqual(codes(bind), ("E0904",), bind)
        error = front.refused(front.program("idle 1", params=PARAMS, bind="d = CH[0..9], p = CH9, q = CH[0..2], "
                                            "e = EVT5"))
        found = error.diagnostics[0]
        self.assertEqual((found.loc.line, found.loc.col), (4, 23))
        self.assertIn("In<8>", found.message)
        self.assertEqual([(note.loc.line, note.loc.col) for note in found.notes], [(1, 8)])

    def test_a_channel_or_event_bound_to_two_pins(self):
        cases = {"d = CH[0..8], p = CH7, q = CH[0..2], e = EVT5": "CH7",
                 "d = CH[0..8], p = CH8, q = CH[0..2], e = EVT5, f = EVT5": "EVT5",
                 "d = CH[0..8], p = CH8, q = CH[0..2], o = CH1, e = EVT5": "CH1"}
        for bind, what in cases.items():
            params = PARAMS + ", f: Event" if "f =" in bind else PARAMS + ", o: Out<1>" if "o =" in bind else PARAMS
            error = front.refused(front.program("idle 1", params=params, bind=bind, core=""))
            self.assertEqual(error.codes, ("E0905",), bind)
            self.assertIn(what, error.diagnostics[0].message)
            self.assertEqual(len(error.diagnostics[0].notes), 1)

    def test_a_parameter_without_a_binding(self):
        error = front.refused(front.program("idle 1", params=PARAMS, bind="d = CH[0..8], q = CH[0..2]"))
        self.assertEqual(error.codes, ("E0906", "E0906"))
        self.assertEqual([each.notes[0].loc.col for each in error.diagnostics], [18, 39])

    def test_a_core_that_does_not_exist(self):
        self.assertEqual(codes(core=" on core 4"), ("E0907",))
        self.assertEqual(codes(core=" on core -1"), ("E0907",))
        self.assertEqual(instance(core=" on core 2 + 1").core, 3)

    def test_a_file_holds_one_instance(self):
        self.assertEqual(front.codes("proc t() {\n  idle 1\n}\n"), ("E0908",))
        text = front.program("idle 1", params="", bind="") + "instance other = t()\n"
        error = front.refused(text)
        self.assertEqual(error.codes, ("E0908",))
        self.assertEqual(error.diagnostics[0].loc.line, 5)

    def test_independent_errors_of_one_instance(self):
        self.assertEqual(codes("d = CH[0..9], p = CH16, z = CH1", core=" on core 7"),
                         ("E0904", "E0903", "E0902", "E0906", "E0906", "E0907"))


if __name__ == "__main__":
    unittest.main()
