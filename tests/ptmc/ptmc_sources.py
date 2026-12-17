# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Readers of the SDK sources the PTM machine model is compared with.

The tests read the files of this SDK tree.  Two environment variables point
them at another copy of a header instead, which is how a change to a header is
tried out without touching the tree::

    PTMC_TEST_PTM_INS_H   replaces drivers/Include/ptm_ins.h
    PTMC_TEST_PTM_H       replaces drivers/cmsis/sf32lb57x/ptm.h

A run that reads such a copy warns about it.
"""

from __future__ import annotations

import ast
import hashlib
import os
import re
import warnings
import xml.etree.ElementTree as ElementTree
from typing import Dict
from typing import List
from typing import Mapping
from typing import Optional
from typing import Set
from typing import Tuple

ROOT = os.path.realpath(os.path.join(os.path.dirname(__file__), "..", ".."))

#: Bit fields of a register: field -> (lowest bit, mask).
Fields = Dict[str, Tuple[int, int]]

PTM_INS_H_ENV = "PTMC_TEST_PTM_INS_H"
PTM_H_ENV = "PTMC_TEST_PTM_H"

TREE_PTM_INS_H = os.path.join(ROOT, "drivers", "Include", "ptm_ins.h")
TREE_PTM_H = os.path.join(ROOT, "drivers", "cmsis", "sf32lb57x", "ptm.h")
HAL_PTM_H = os.path.join(ROOT, "drivers", "Include", "bf0_hal_ptm.h")
REGISTER_H = os.path.join(ROOT, "drivers", "cmsis", "sf32lb57x", "register.h")
SVD = os.path.join(ROOT, "tools", "svd_external", "SF32LB57X", "SF32LB57x.svd")


#: Overrides already warned about.
_reported: Set[str] = set()


def _under_test(env: str, tree: str) -> str:
    path = os.environ.get(env)
    if not path:
        return tree
    if env not in _reported:
        # a variable left over in the shell makes a green run a comparison with the copy
        _reported.add(env)
        warnings.warn(f"{env} is set: {os.path.relpath(tree, ROOT)} is replaced by {path}", stacklevel=3)
    return path


def ptm_ins_h() -> str:
    """Path of the instruction macro header under test."""
    return _under_test(PTM_INS_H_ENV, TREE_PTM_INS_H)


def ptm_h() -> str:
    """Path of the CMSIS register header under test."""
    return _under_test(PTM_H_ENV, TREE_PTM_H)


def read_text(path: str) -> str:
    with open(path, encoding="utf-8") as stream:
        return stream.read()


# ---- C preprocessor text ------------------------------------------------------

_INT_LITERAL = re.compile(r"\b(0[xX][0-9a-fA-F]+|\d+)[uUlL]*\b")
_DEFINE = re.compile(r"^\s*#\s*define\s+(\w+)(\(([^)]*)\))?\s*(.*?)\s*$")


def c_int(expr: str, names: Optional[Mapping[str, int]] = None) -> int:
    """Value of a C integer constant expression.

    Understands what the PTM headers use: integer literals with ``U`` / ``L``
    suffixes, names found in ``names``, ``+``, ``<<`` and parentheses.
    """

    def value(node: ast.AST) -> int:
        if isinstance(node, ast.Constant) and type(node.value) is int:
            return node.value
        if isinstance(node, ast.Name) and names is not None and node.id in names:
            return names[node.id]
        if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Add):
            return value(node.left) + value(node.right)
        if isinstance(node, ast.BinOp) and isinstance(node.op, ast.LShift):
            return value(node.left) << value(node.right)
        raise ValueError(f"not a supported integer constant expression: {expr!r}")

    try:
        tree = ast.parse(_INT_LITERAL.sub(r"\1", expr.strip()), mode="eval")
    except SyntaxError:
        raise ValueError(f"not a supported integer constant expression: {expr!r}") from None
    return value(tree.body)


def logical_lines(text: str) -> List[str]:
    """Lines of a C source with backslash continuations joined."""
    return re.sub(r"\\[ \t\r]*\n", " ", text).splitlines()


def object_macros(text: str) -> Dict[str, str]:
    """``#define NAME body`` of a header: name -> body text; a name defined twice is an error."""
    macros: Dict[str, str] = {}
    for line in logical_lines(text):
        match = _DEFINE.match(line)
        if match and match.group(2) is None:
            if match.group(1) in macros:
                raise ValueError(f"{match.group(1)} is defined twice")
            macros[match.group(1)] = match.group(4)
    return macros


def define_value(text: str, name: str) -> int:
    """Value of the one ``#define <name> <integer>`` of a header, a trailing comment allowed."""
    bodies = [
        match.group(4)
        for match in map(_DEFINE.match, logical_lines(text))
        if match and match.group(1) == name and match.group(2) is None
    ]
    if len(bodies) != 1:
        raise ValueError(f"expected one definition of {name}, found {len(bodies)}")
    return c_int(re.sub(r"/\*.*?\*/|//.*", "", bodies[0]))


def function_macros(text: str) -> Dict[str, Tuple[Tuple[str, ...], str]]:
    """``#define NAME(params) body`` of a header: name -> (params, the whole definition).

    The definition is returned with continuations joined and every run of white
    space reduced to one blank, so line endings and indentation do not show.
    A name defined twice is an error.
    """
    macros: Dict[str, Tuple[Tuple[str, ...], str]] = {}
    for line in logical_lines(text):
        match = _DEFINE.match(line)
        if match and match.group(2) is not None:
            if match.group(1) in macros:
                raise ValueError(f"{match.group(1)} is defined twice")
            params = tuple(p.strip() for p in match.group(3).split(",") if p.strip())
            macros[match.group(1)] = (params, " ".join(line.split()))
    return macros


def macro_fingerprints(text: str) -> Dict[str, str]:
    """SHA-256 of the source text of every function-like macro of a header."""
    return {
        name: hashlib.sha256(source.encode("utf-8")).hexdigest()
        for name, (_params, source) in function_macros(text).items()
    }


#: Key of :func:`doxygen_groups` for the macros that sit in no group; not a name a group can have.
UNGROUPED = "(no group)"


def doxygen_groups(text: str) -> Dict[str, Dict[str, str]]:
    """Object-like macros of a header by the innermost ``@defgroup`` they sit in: group -> name -> body.

    The macros outside every group are under :data:`UNGROUPED`.
    """
    groups: Dict[str, Dict[str, str]] = {}
    open_groups: List[str] = []
    announced = None
    for line in logical_lines(text):
        group = re.search(r"@defgroup\s+(\w+)", line)
        if group:
            announced = group.group(1)
        elif "@{" in line:
            if announced is None:
                raise ValueError("'@{' without a preceding @defgroup")
            open_groups.append(announced)
            announced = None
        elif "@}" in line:
            if not open_groups:
                raise ValueError("'@}' without an open group")
            open_groups.pop()
        else:
            match = _DEFINE.match(line)
            if match and match.group(2) is None:
                members = groups.setdefault(open_groups[-1] if open_groups else UNGROUPED, {})
                if match.group(1) in members:
                    raise ValueError(f"{match.group(1)} is defined twice")
                members[match.group(1)] = match.group(4)
    return groups


# ---- ptm_ins.h ----------------------------------------------------------------


def tcm_window_offsets(text: str) -> Dict[int, int]:
    """``PTM1_COREn_TCM`` of ptm_ins.h: core -> offset of its TCM window from ``PTM1_BASE``."""
    pattern = re.compile(r"^PTM1_CORE(\d+)_TCM$")
    body = re.compile(r"^\(uint32_t \*\)\(PTM1_BASE \+ (\w+)\)$")
    offsets = {}
    for name, text_body in object_macros(text).items():
        core = pattern.match(name)
        if core:
            offset = body.match(text_body)
            if offset is None:
                raise ValueError(f"{name}: unexpected definition {text_body!r}")
            offsets[int(core.group(1))] = c_int(offset.group(1))
    return offsets


# ---- ptm.h --------------------------------------------------------------------


def trigger_sources(text: str) -> Dict[str, int]:
    """``PTM_TRIG_<name>`` of ptm.h: name -> number."""
    return {
        name[len("PTM_TRIG_"):]: c_int(body)
        for name, body in object_macros(text).items()
        if name.startswith("PTM_TRIG_")
    }


def register_fields(text: str, register: str, core: int) -> Fields:
    """``PTM_<register><core>_<field>_Pos`` / ``_Msk`` of ptm.h."""
    macros = object_macros(text)
    prefix = f"PTM_{register}{core}_"
    fields = {}
    for name, body in macros.items():
        if name.startswith(prefix) and name.endswith("_Pos"):
            pos = c_int(body)
            mask = c_int(macros[name[:-len("_Pos")] + "_Msk"], {name: pos})
            fields[name[len(prefix):-len("_Pos")]] = (pos, mask)
    return fields


def struct_offsets(text: str, typedef: str) -> Dict[str, int]:
    """Byte offset of every member of ``typedef struct { ... } <typedef>;`` made of ``uint32_t`` only."""
    body = re.search(r"typedef\s+struct\s*\{([^}]*)\}\s*" + re.escape(typedef) + r"\s*;", text)
    if body is None:
        raise ValueError(f"no typedef struct {typedef}")
    offsets = {}
    offset = 0
    for line in body.group(1).splitlines():
        line = re.sub(r"/\*.*?\*/", "", line).strip()
        if not line:
            continue
        member = re.match(r"^__IO\s+uint32_t\s+(\w+)(?:\[(\d+)\])?;$", line)
        if member is None:
            raise ValueError(f"{typedef}: unexpected member {line!r}")
        offsets[member.group(1)] = offset
        offset += 4 * int(member.group(2) or 1)
    return offsets


# ---- SVD ----------------------------------------------------------------------


def _svd_int(text: str) -> int:
    text = text.strip()
    return int(text, 16) if text.lower().startswith("0x") else int(text, 10)


def svd_peripheral(path: str, name: str) -> Tuple[int, Dict[str, Tuple[int, Fields]]]:
    """A peripheral of an SVD file: (base address, register -> (offset, fields)).

    Reserved fields (``RSVD*``) are left out.
    """
    for peripheral in ElementTree.parse(path).getroot().iter("peripheral"):
        if peripheral.findtext("name") != name:
            continue
        registers = {}
        for register in peripheral.iter("register"):
            fields = {}
            for field in register.iter("field"):
                field_name = field.findtext("name")
                if field_name.startswith("RSVD"):
                    continue
                lo = _svd_int(field.findtext("bitOffset"))
                width = _svd_int(field.findtext("bitWidth"))
                fields[field_name] = (lo, ((1 << width) - 1) << lo)
            registers[register.findtext("name")] = (_svd_int(register.findtext("addressOffset")), fields)
        return _svd_int(peripheral.findtext("baseAddress")), registers
    raise ValueError(f"{path}: no peripheral {name}")
