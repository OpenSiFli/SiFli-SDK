#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Compare the example’s final registers and RAM writes with the board harness expectations."""

from __future__ import annotations

import dataclasses
import os
import re
import sys
import unittest
from typing import Dict
from typing import List
from typing import Tuple

HERE = os.path.dirname(os.path.realpath(__file__))
ROOT = os.path.realpath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "tools"))

from ptmc import driver  # noqa: E402
from ptmc import frontend  # noqa: E402
from ptmc import pipeline  # noqa: E402
from ptmc.kernel import interp as source_interp  # noqa: E402
from ptmc.machine import interp as machine_interp  # noqa: E402
from ptmc.machine.chips import sf32lb57x as chip  # noqa: E402
from ptmc.machine.env import Finished  # noqa: E402
from ptmc.machine.env import ScriptedEnv  # noqa: E402
from ptmc.machine.env import Unfinished  # noqa: E402
from ptmc.machine.isa import Reg  # noqa: E402
from ptmc.machine.state import EntryState  # noqa: E402
from ptmc.verify import dynamic  # noqa: E402

EXAMPLE = os.path.join(ROOT, "example", "hal", "ptm", "ptm_lang")
SRC = os.path.join(EXAMPLE, "src")
#: Ticks a program of the example has to finish in.
LIMIT = 100000
#: The program of the example that runs from RAM; the others run from the TCM and end.
IN_RAM = "checksum"
#: Ticks the program in RAM runs on the interpreters, some ten rounds.
RAM_LIMIT = 2000
#: Byte address of the table of the program in RAM on the interpreters, past its buffer at ``dynamic.RAM_BASE``.
TABLE_BASE = chip.HPSYS_RAM0_BASE + 0x2000
_FIELDS = {Reg.X: "x", Reg.Y: "y", Reg.A: "a", Reg.B: "b"}


def read(path: str) -> str:
    with open(path, encoding="utf-8") as stream:
        return stream.read()


def records() -> List[str]:
    """The ``record`` patterns of ``testcase.yaml``, in order, as the YAML single quoted scalars hold them."""
    text = read(os.path.join(EXAMPLE, "testcase.yaml"))
    block = text[text.index("record:"):]
    return [item.replace("''", "'") for item in re.findall(r"^\s*- '(.*)'\s*$", block, re.M)]


def asserted(stem: str) -> Dict[str, int]:
    """Pub reg -> value, from the ``completed:`` record that follows the record naming ``<stem>.ptm``."""
    found = records()
    named = [index for index, pattern in enumerate(found) if re.search(rf"\b{re.escape(stem)}\\\.ptm\b", pattern)]
    if len(named) != 1:
        raise AssertionError(f"testcase.yaml names {stem}.ptm in {len(named)} records")
    line = found[named[0] + 1]
    if not line.startswith("completed: "):
        raise AssertionError(f"the record after the one of {stem}.ptm is {line!r}")
    return {name: int(value) for name, value in re.findall(r"(\w+) = (\d+)", line)}


def entries(stem: str) -> Dict[str, int]:
    """Pub reg -> entry value, from the ``#define <STEM>_<REG>_ENTRY <n>U`` lines of ``main.c``."""
    prefix = stem.upper() + "_"
    return {name[len(prefix):].lower(): int(value, 0)
            for name, value in re.findall(r"^#define (\w+)_ENTRY\s+(\w+?)U\b", read(os.path.join(SRC, "main.c")), re.M)
            if name.startswith(prefix)}


def programs() -> List[str]:
    return sorted(name[:-len(driver.SUFFIX)] for name in os.listdir(SRC) if name.endswith(driver.SUFFIX))


def ending() -> List[str]:
    """The programs of the example that run from the TCM and end."""
    return [stem for stem in programs() if stem != IN_RAM]


def table() -> List[int]:
    """The words of ``checksum_table`` in ``main.c``: the table, then the word the sum goes to."""
    found = re.search(r"\bchecksum_table\[\]\s*=\s*\{([^}]*)\}", read(os.path.join(SRC, "main.c")))
    if found is None:
        raise AssertionError("main.c defines no checksum_table[] with an initializer")
    return [int(word.strip().rstrip("uU"), 0) for word in found.group(1).split(",") if word.strip()]


def define(name: str) -> int:
    """The value of ``#define <name> <n>U`` in ``main.c``."""
    found = re.search(rf"^#define {name}\s+(\w+?)U\b", read(os.path.join(SRC, "main.c")), re.M)
    if found is None:
        raise AssertionError(f"main.c does not define {name}")
    return int(found.group(1), 0)


class ExampleTest(unittest.TestCase):
    def run_both(self, stem: str) -> Tuple[Dict[str, int], Dict[str, int]]:
        """Pub reg -> value at the end of the run, for the instruction level and the source level interpreter."""
        text = read(os.path.join(SRC, stem + ".ptm"))
        unit = frontend.translate(text, stem + ".ptm")
        image = pipeline.build(unit)
        pub = dict(image.pub)
        given = entries(stem)
        self.assertLessEqual(set(given), set(pub), stem)
        # the load ends with a core reset, then main.c writes the entry values
        entry = dataclasses.replace(EntryState.after_reset(), **{_FIELDS[pub[name]]: value
                                                                for name, value in given.items()})
        config = image.config
        machine = machine_interp.run(image.words, config.ccr_value, config.icr_value, config.ocr_value, entry,
                                     ScriptedEnv(), LIMIT, core=image.core or 0)
        source = source_interp.run(unit, entry, ScriptedEnv(), LIMIT)
        values = []
        for result in (machine, source):
            self.assertIsInstance(result.outcome, Finished, stem)
            values.append({name: getattr(result.final, _FIELDS[place]) for name, place in image.pub})
        return values[0], values[1]

    def test_the_values_testcase_yaml_asserts_are_those_of_the_interpreters(self):
        for stem in ending():
            machine, source = self.run_both(stem)
            self.assertEqual(machine, source, stem)
            self.assertEqual(asserted(stem), machine, stem)

    def test_the_sum_testcase_yaml_asserts_is_the_one_the_program_in_ram_writes_on_both_interpreters(self):
        text = read(os.path.join(SRC, IN_RAM + ".ptm"))
        unit = frontend.translate(text, IN_RAM + ".ptm")
        image = pipeline.build(unit)
        words = table()
        memory = {TABLE_BASE + 4 * index: word for index, word in enumerate(words)}
        pub = dict(image.pub)
        entry = dataclasses.replace(EntryState.after_reset(), **{_FIELDS[pub["table"]]: TABLE_BASE})
        config = image.config
        machine = machine_interp.run(dynamic.patched(image, dynamic.RAM_BASE), config.ccr_value, config.icr_value,
                                     config.ocr_value, entry, ScriptedEnv(memory=memory), RAM_LIMIT,
                                     core=image.core or 0, pub=[place for _name, place in image.pub], ram=image.ram,
                                     ram_base=dynamic.RAM_BASE)
        source = source_interp.run(unit, entry, ScriptedEnv(memory=memory), RAM_LIMIT)
        self.assertIsInstance(machine.outcome, Unfinished)
        self.assertEqual(machine.outcome, source.outcome)
        self.assertEqual(machine.trace, source.trace)
        writes = [tick.bus for tick in machine.trace if tick.bus is not None and tick.bus.write]
        self.assertGreaterEqual(len(writes), 2, "the program has to write its sum in more than one round")
        self.assertEqual({access.addr for access in writes}, {TABLE_BASE + 4 * (len(words) - 1)},
                         "the program writes the word after the table of main.c, and only it")
        self.assertEqual(len({access.data for access in writes}), 1, "every round writes the same sum")
        # `rounds` counts a round after its write
        self.assertIn(getattr(machine.final, _FIELDS[pub["rounds"]]), (len(writes) - 1, len(writes)))

        found = records()
        named = [index for index, pattern in enumerate(found) if re.search(rf"\b{IN_RAM}\\\.ptm\b", pattern)]
        self.assertEqual(len(named), 1)
        self.assertTrue(found[named[0] + 1].startswith("from RAM"), found[named[0] + 1])
        line = found[named[0] + 2]
        sums = re.findall(r"^stopped: sum = 0x([0-9a-f]+)\\b$", line)
        self.assertEqual(len(sums), 1, line)
        self.assertEqual(int(sums[0], 16), writes[0].data)

    def test_main_c_compares_the_rounds_with_the_bound_of_the_listing(self):
        listing = driver.compile_source(read(os.path.join(SRC, IN_RAM + ".ptm")), IN_RAM + ".ptm")[
            IN_RAM + ".ptm.lst"]
        bounds = re.findall(r"^; loop at \S+: a round takes >= (\d+) cycles$", listing, re.M)
        self.assertEqual(len(bounds), 1, listing)
        self.assertEqual(define("CHECKSUM_ROUND_CYCLES"), int(bounds[0]))
        self.assertIn("PSC=0,", listing.splitlines()[0], "main.c counts the cycles of a round in hclk")


if __name__ == "__main__":
    unittest.main()
