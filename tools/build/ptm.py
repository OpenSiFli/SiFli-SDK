# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""SCons tool: PTM programs generated during the build.

* ``env.PtmProgram('cam.ptm')`` compiles a PTM source file with ptmc;
* ``env.PtmAsm('blink.pasm')`` assembles a PTM assembly source file.

Both builders run in the SCons process.
``PtmProgram`` writes ``cam.ptm.c``, ``cam.ptm.h`` and ``cam.ptm.lst`` into
``ptmc/``, ``PtmAsm`` writes ``blink.pasm.c``, ``blink.pasm.h`` and
``blink.pasm.lst`` into ``ptma/``, each under the variant directory of the
calling SConscript, which has to lie in the build directory, so nothing is
generated in the source tree.  The subdirectory keeps the files out of
``Glob('*.c')`` of that SConscript, which would find the ``.c`` there once it
exists and list it a second time.  Each method returns the ``.c`` node, in a
list, for the sources of a group and appends its directory to ``CPPPATH``, so
``#include "cam.ptm.h"`` and ``#include "blink.pasm.h"`` find the headers.

The files are generated again when the source or any file of ``tools/ptmc``
changes.  A source with errors fails the build with the diagnostics as ptmc or
the assembler renders them; a source that cannot be read as UTF-8, or a defect
of ptmc, fails it with one line that says so, as ``sdk.py ptm`` does.  A
program that runs from RAM prints one line that says so
(``ptmc.driver.build_source``).

ptmc is imported when a program is declared or built, not when the tool is
loaded: a project that declares no PTM program and no ``.pasm`` file never
imports it, and one that declares only ``.pasm`` files imports the assembler
and not the compiler.
"""

import os
import sys

_TOOLS_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_PTMC_DIR = os.path.join(_TOOLS_DIR, "ptmc")


def _driver():
    if _TOOLS_DIR not in sys.path:
        sys.path.append(_TOOLS_DIR)
    from ptmc import driver
    return driver


def _assembler():
    if _TOOLS_DIR not in sys.path:
        sys.path.append(_TOOLS_DIR)
    from ptmc import asm
    from ptmc import files
    return asm, files


def _ptmc_files():
    """Every file of the ptmc package, in a fixed order; compiled bytecode is no part of it."""
    files = []
    for root, dirs, names in os.walk(_PTMC_DIR):
        dirs[:] = sorted(name for name in dirs if name != "__pycache__")
        files += [os.path.join(root, name) for name in sorted(names) if not name.endswith(".pyc")]
    return files


def _inside(path, directory):
    try:
        return os.path.commonpath([directory, path]) == directory
    except ValueError:
        # paths on two drives
        return False


def _shown(path):
    """The path of a source as diagnostics show it: relative to the working directory when it can be."""
    try:
        return os.path.relpath(path)
    except ValueError:
        # paths on two drives
        return path


def _generate(target, source, env):
    driver = _driver()
    from ptmc.diag import InternalError
    from ptmc.diag import PtmcError

    path = source[0].abspath
    try:
        text = driver.read_source(path)
    except (OSError, UnicodeDecodeError) as error:
        sys.stderr.write(driver.unreadable(path, error) + "\n")
        return 1
    try:
        files, placed = driver.build_source(text, path)
    except PtmcError as error:
        sys.stderr.write(driver.render_error(error, text, path) + "\n")
        return 1
    except InternalError as error:
        sys.stderr.write(f"internal error of ptmc, a defect of the compiler and not of {os.path.basename(path)}: "
                         f"{error}\n")
        return 1
    out_dir = os.path.dirname(target[0].abspath)
    try:
        driver.write_files(files, out_dir)
    except OSError as error:
        sys.stderr.write(f"cannot write the generated files to {out_dir}: {error}\n")
        return 1
    if placed is not None:
        sys.stdout.write(placed + "\n")
    return 0


def _assemble(target, source, env):
    asm, files = _assembler()
    path = source[0].abspath
    shown = _shown(path)
    try:
        text = files.read_source(path)
    except (OSError, UnicodeDecodeError) as error:
        sys.stderr.write(files.unreadable(shown, error) + "\n")
        return 1
    try:
        program = asm.assemble(text)
    except asm.AsmError as error:
        count = len(error.diagnostics)
        sys.stderr.write(f"{asm.render(error, text, shown)}\n"
                         f"{os.path.basename(path)}: {count} error{'s' if count > 1 else ''}\n")
        return 1
    out_dir = os.path.dirname(target[0].abspath)
    try:
        files.write_files(files.generate(program, path), out_dir)
    except OSError as error:
        sys.stderr.write(f"cannot write the generated files to {out_dir}: {error}\n")
        return 1
    return 0


def _ptm_program(env, source):
    """Declare the generated files of the PTM source ``source``; the ``.c`` node, in a list."""
    from SCons.Action import Action
    from SCons.Errors import UserError

    driver = _driver()
    node = env.File(source)
    if "BUILD_DIR_FULL_PATH" not in env:
        raise UserError(f"PtmProgram('{source}'): the build directory is not known yet; call it from a SConscript "
                        "that PrepareBuilding() reads")
    build_dir = os.path.abspath(env["BUILD_DIR_FULL_PATH"])
    out_dir = node.dir.Dir("ptmc")
    if not _inside(out_dir.abspath, build_dir):
        raise UserError(f"PtmProgram('{source}'): the files would be generated in {out_dir.abspath}, outside the "
                        f"build directory {build_dir}; call it from a SConscript read with a variant_dir in the "
                        "build directory")
    try:
        stem = driver.stem(node.name)
    except ValueError as error:
        raise UserError(f"PtmProgram('{source}'): {error}") from None
    targets = [out_dir.File(stem + suffix) for suffix in (".ptm.c", ".ptm.h", ".ptm.lst")]
    sources = [node.srcnode()] + [env.File(path) for path in _ptmc_files()]
    env.Command(targets, sources, Action(_generate, "PTMC $TARGET"))
    env.AppendUnique(CPPPATH=[out_dir.abspath])
    return targets[:1]


def _ptm_asm(env, source):
    """Declare the generated files of the PTM assembly source ``source``; the ``.c`` node, in a list."""
    from SCons.Action import Action
    from SCons.Errors import UserError

    _asm, files = _assembler()
    node = env.File(source)
    if "BUILD_DIR_FULL_PATH" not in env:
        raise UserError(f"PtmAsm('{source}'): the build directory is not known yet; call it from a SConscript "
                        "that PrepareBuilding() reads")
    build_dir = os.path.abspath(env["BUILD_DIR_FULL_PATH"])
    out_dir = node.dir.Dir("ptma")
    if not _inside(out_dir.abspath, build_dir):
        raise UserError(f"PtmAsm('{source}'): the files would be generated in {out_dir.abspath}, outside the "
                        f"build directory {build_dir}; call it from a SConscript read with a variant_dir in the "
                        "build directory")
    try:
        files.stem(node.name)
    except ValueError as error:
        raise UserError(f"PtmAsm('{source}'): {error}") from None
    targets = [out_dir.File(node.name + suffix) for suffix in files.GENERATED]
    sources = [node.srcnode()] + [env.File(path) for path in _ptmc_files()]
    env.Command(targets, sources, Action(_assemble, "PTMA $TARGET"))
    env.AppendUnique(CPPPATH=[out_dir.abspath])
    return targets[:1]


def generate(env):
    env.AddMethod(_ptm_program, "PtmProgram")
    env.AddMethod(_ptm_asm, "PtmAsm")


def exists(env):
    return True
