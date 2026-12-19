# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""From a unit of kernel IR to the image of a core: the passes, in the order they run."""

from __future__ import annotations

import dataclasses

from .backend import layout
from .kernel import atom
from .kernel import ir
from .kernel import place
from .kernel import rules
from .kernel import typecheck
from .kernel import validate
from .machine.chips import sf32lb57x as chip
from .machine.params import Params
from .verify import configuration
from .verify import dynamic as dynamic_check
from .verify import record
from .verify import structure


def build(unit: ir.Unit, window: int = chip.TCM_WORDS_PER_CORE, params: Params = Params(),
          dynamic: bool = False) -> layout.Image:
    """Check ``unit``, lay it out for a core whose TCM window holds ``window`` words and validate the image.

    :param params: the answers to the open points of the machine model the
        time rules count cycles with (:mod:`ptmc.kernel.cycles`), and the
        interpreters run with
    :param dynamic: also run the two interpreters side by side on generated
        scenarios (:mod:`ptmc.verify.dynamic`), a program in RAM with its
        buffer in HPSYS RAM
    :return: the image, with the timing of the proc and its record
    :raises PtmcError: the unit has errors; a pass reports all it finds, and
        the passes after it do not run.
    :raises ValueError: ``params.tcm_index_global`` is set for a program placed in RAM
    :raises TranslationError: the image is not what the unit says, a defect of ptmc
    """
    validate.check(unit)
    rules.check(unit.proc)
    where = place.placement(unit.proc)
    if where.ram and params.tcm_index_global:
        raise ValueError("unsupported machine params for RAM program layout: tcm_index_global=True")
    atom.check(unit)
    timing = typecheck.check(unit, params)
    image = dataclasses.replace(layout.lay_out(unit, window), timing=timing)
    correspondence = structure.check(image, unit, params)
    record.check(image, unit, correspondence)
    configuration.check(image, unit, correspondence)
    if dynamic:
        dynamic_check.check(image, unit, correspondence, params)
    return image
