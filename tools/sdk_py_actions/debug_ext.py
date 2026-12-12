# -*- coding:utf-8 -*-
# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""``sdk.py debug`` -- direct, local access to the bench hardware.

Unlike ``sdk.py test`` this needs no test case, no build, no flash, and no Lab
Agent. It is the fixed form of the throw-away scripts (``capture_com7.py``,
``jlink_connect.jlink``) used to check wiring, watch a console, or ask whether
a probe connects.

The command group is deliberately thin: option parsing and printing here,
behaviour in :mod:`sdk_py_actions.debug`, hardware in
:mod:`lab_agent.transport`. Phase 1 is local only; the ``--agent-url`` remote
mode and its debug leases are a later phase.
"""

from __future__ import annotations

import json
import os
import sys
from typing import List
from typing import Optional

import click

# `sdk.py` puts tools/sdk_py_actions on sys.path; the sibling packages this
# command reuses (sdk_test, lab_agent) live under tools/. `test_ext` does the
# same thing for the same reason.
_TOOLS_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

from sdk_py_actions.cli.context import SdkContext  # noqa: E402
from sdk_py_actions.cli.registry import CommandRegistry  # noqa: E402
from sdk_py_actions.debug import probe as debug_probe  # noqa: E402
from sdk_py_actions.debug import transport as debug_transport  # noqa: E402
from sdk_py_actions.debug.console import run_console  # noqa: E402
from sdk_py_actions.debug.errors import DebugError  # noqa: E402
from sdk_py_actions.debug.ports import (  # noqa: E402
    check_ports_open,
    describe_ports,
)
from sdk_py_actions.errors import UsageError  # noqa: E402

EXTENSION_ID = "debug"
EXTENSION_VERSION = "0.1.0"
EXTENSION_API_VERSION = 2
MIN_SDK_VERSION = None

DEFAULT_BAUD = 1000000


def _print_json(payload: object) -> None:
    click.echo(json.dumps(payload, indent=2))


# -- ports -------------------------------------------------------------------


def ports_callback(
    _sdk_ctx: SdkContext,
    open_check: bool = False,
    baud: int = DEFAULT_BAUD,
    json_output: bool = False,
) -> None:
    ports = describe_ports()
    checks = {}
    if open_check:
        # One physical port is one entry in the report's check map, so ask
        # about each device once. pyserial can return several records for one
        # device (an alternate description, a duplicate interface), and opening
        # it twice would report the same result twice or, with a busier driver,
        # let the later failure hide behind an earlier success.
        devices = list(dict.fromkeys(port.device for port in ports))
        checks = {
            result.device: result
            for result in check_ports_open(devices, baud=baud)
        }
    failed = [result for result in checks.values() if not result.ok]

    if json_output:
        _print_json(
            {
                "ports": [
                    {
                        "device": port.device,
                        "description": port.description,
                        "hwid": port.hwid,
                        "open": (
                            checks[port.device].ok
                            if port.device in checks
                            else None
                        ),
                        "error": (
                            checks[port.device].error
                            if port.device in checks
                            else None
                        ),
                    }
                    for port in ports
                ]
            }
        )
    elif not ports:
        click.echo("no serial ports found")
    else:
        for port in ports:
            line = f"{port.device:<10} {port.description}".rstrip()
            if port.hwid:
                line += f"  [{port.hwid}]"
            if open_check:
                checked = checks.get(port.device)
                if checked is None:
                    line += "  [not checked]"
                elif checked.ok:
                    line += "  [ok]"
                else:
                    line += f"  [FAILED: {checked.error}]"
            click.echo(line)

    if failed:
        # The report has been printed first (and --json stays parseable); the
        # non-zero exit is what a wiring check in a script needs to see.
        raise DebugError(f"{len(failed)} serial port(s) could not be opened")


# -- console -----------------------------------------------------------------


def console_callback(
    _sdk_ctx: SdkContext,
    port: str,
    baud: int = DEFAULT_BAUD,
    seconds: int = 20,
    timestamp: bool = False,
    out: Optional[str] = None,
    raw: bool = False,
    dtr: Optional[bool] = None,
    rts: Optional[bool] = None,
    send: Optional[List[str]] = None,
    delay: float = 1.0,
) -> None:
    run_console(
        port,
        baud=baud,
        seconds=seconds,
        sends=list(send) if send else [],
        delay=delay,
        timestamp=timestamp,
        out=out,
        raw=raw,
        dtr=dtr,
        rts=rts,
    )


# -- probe -------------------------------------------------------------------


def probe_callback(
    _sdk_ctx: SdkContext,
    list_probes: bool = False,
    connect: bool = False,
    device: Optional[str] = None,
    speed: int = 4000,
    serial: Optional[str] = None,
    jlink_exe: Optional[str] = None,
    halt: bool = False,
    regs: bool = False,
    reads: Optional[List[str]] = None,
    reset: bool = False,
    script: Optional[str] = None,
) -> None:
    actions = bool(connect or halt or regs or reads or reset or script)
    if not list_probes and not actions:
        raise UsageError(
            "give at least one of --list, --connect, --halt, --regs, "
            "--read, --reset, --script"
        )
    if list_probes and actions:
        raise UsageError(
            "--list only enumerates probes; it cannot be combined with a "
            "connection or an action"
        )

    if list_probes:
        exe = debug_transport.resolve_jlink(jlink_exe)
        click.echo(debug_transport.list_emulators(exe).rstrip())
        return

    if not device:
        raise UsageError("--device is required unless --list is given")
    if script and (connect or halt or regs or reads or reset):
        raise UsageError(
            "--script runs a file verbatim; do not combine it with "
            "--connect/--halt/--regs/--read/--reset"
        )
    if speed <= 0:
        raise UsageError("--speed must be positive")

    # Validate the pure parts (the --read specs) before looking for a probe:
    # a typo must not start a J-Link process first.
    commands = debug_probe.build_probe_commands(
        halt=halt, regs=regs, reads=list(reads) if reads else [], reset=reset
    )
    exe = debug_transport.resolve_jlink(jlink_exe)
    output = debug_probe.run_probe(
        device,
        jlink_exe=exe,
        speed=speed,
        serial=serial,
        commands=commands,
        script_path=script,
    )
    click.echo(output.rstrip())


# -- binding -----------------------------------------------------------------


def binding_callback(
    _sdk_ctx: SdkContext,
    file: str,
    open_ports: bool = False,
    json_output: bool = False,
) -> None:
    # Imported here rather than at module load: the binding parser pulls in the
    # sdk_test model, and `debug` is loaded on every sdk.py invocation whether
    # or not this command is used.
    from sdk_py_actions.debug import binding as debug_binding
    from sdk_test.errors import SdkTestError

    try:
        testbeds = debug_binding.load_testbeds(file)
    except SdkTestError as exc:
        # Same hardware/runtime family as every other failure in this group:
        # the file could not be read as a binding, so exit 2.
        raise DebugError(str(exc)) from exc

    report = debug_binding.binding_report(
        file, testbeds, open_ports=open_ports
    )

    if json_output:
        _print_json(report)
    else:
        click.echo(f"binding: {file} ({len(testbeds)} testbed(s))")
        for testbed in report["testbeds"]:
            click.echo(f'  {testbed["id"]} [{testbed["platform"]}]')
            for console in testbed["consoles"]:
                line = (
                    f'    {console["name"]:<8} {console["port"]:<12} '
                    f'{console["baud"]}'
                )
                if console.get("opened") is True:
                    line += "  [ok]"
                elif console.get("opened") is False:
                    line += f'  [FAILED: {console.get("error")}]'
                elif not console["literal"]:
                    line += "  [descriptor: not supported in phase 1]"
                click.echo(line)
        for error in report["errors"]:
            click.echo(f"  error: {error}")

    if not report["ok"]:
        raise DebugError(f'binding check: {len(report["errors"])} problem(s) in {file}')


# -- registration ------------------------------------------------------------


def register(registry: CommandRegistry) -> None:
    registry.group(
        path="debug",
        help=(
            "Local hardware debugging without a test case or Lab Agent: serial "
            "ports, console capture, J-Link probes, binding wiring."
        ),
    )

    registry.command(
        path="debug/ports",
        callback=ports_callback,
        help="List this machine's serial ports.",
        options=[
            {
                "names": ["--open-check"],
                "help": "Open and close each port, reporting busy or permission errors.",
                "is_flag": True,
                "default": False,
            },
            {
                "names": ["--baud"],
                "help": "Baud rate used by --open-check.",
                "type": int,
                "default": DEFAULT_BAUD,
            },
            {
                "names": ["--json", "json_output"],
                "help": "Emit machine-readable JSON.",
                "is_flag": True,
                "default": False,
            },
        ],
    )

    registry.command(
        path="debug/console",
        callback=console_callback,
        help="Capture a serial console for --seconds, optionally sending lines.",
        arguments=[{"names": ["port"], "required": True}],
        options=[
            {
                "names": ["--baud"],
                "help": "Baud rate.",
                "type": int,
                "default": DEFAULT_BAUD,
            },
            {
                "names": ["--seconds"],
                "help": "How long to capture before exiting.",
                "type": click.IntRange(min=1),
                "default": 20,
            },
            {
                "names": ["--timestamp"],
                "help": "Prefix each captured line with seconds since start.",
                "is_flag": True,
                "default": False,
            },
            {
                "names": ["--out"],
                "help": "Also write the captured output to this file.",
                "type": click.Path(dir_okay=False),
                "default": None,
            },
            {
                "names": ["--raw"],
                "help": "Write received bytes untouched instead of text lines.",
                "is_flag": True,
                "default": False,
            },
            {
                "names": ["--dtr/--no-dtr", "dtr"],
                "help": "Set the DTR line after opening (default: leave it as is).",
                "is_flag": True,
                "default": None,
            },
            {
                "names": ["--rts/--no-rts", "rts"],
                "help": "Set the RTS line after opening (default: leave it as is).",
                "is_flag": True,
                "default": None,
            },
            {
                "names": ["--send", "send"],
                "help": (
                    "Send TEXT followed by CRLF. Changes target state. "
                    "Repeatable; use --delay to pace the lines."
                ),
                "type": str,
                "multiple": True,
                "default": None,
            },
            {
                "names": ["--delay"],
                "help": "Seconds to keep capturing after each --send line.",
                "type": float,
                "default": 1.0,
            },
        ],
    )

    registry.command(
        path="debug/probe",
        callback=probe_callback,
        help="List or connect a J-Link probe and run inspection commands.",
        options=[
            {
                "names": ["--list", "list_probes"],
                "help": "List attached J-Link probes (ShowEmuList). Needs no --device.",
                "is_flag": True,
                "default": False,
            },
            {
                "names": ["--connect"],
                "help": "Connect and print the core information.",
                "is_flag": True,
                "default": False,
            },
            {
                "names": ["--device"],
                "help": "J-Link device name, e.g. SF32LB58X. Required unless --list.",
                "type": str,
                "default": None,
            },
            {
                "names": ["--speed"],
                "help": "Probe speed in kHz.",
                "type": int,
                "default": 4000,
            },
            {
                "names": ["--serial"],
                "help": "Select the probe by serial number when several are attached.",
                "type": str,
                "default": None,
            },
            {
                "names": ["--jlink-exe"],
                "help": "Path to the J-Link commander. Defaults to PATH/usual installs.",
                "type": str,
                "default": None,
            },
            {
                "names": ["--halt"],
                "help": "Halt the CPU. Changes target state.",
                "is_flag": True,
                "default": False,
            },
            {
                "names": ["--regs"],
                "help": "Print the core registers. Read-only.",
                "is_flag": True,
                "default": False,
            },
            {
                "names": ["--read", "reads"],
                "help": (
                    "Read memory as ADDR:LEN (LEN in bytes, rounded up to "
                    "32-bit words; addresses are decimal unless prefixed with "
                    "0x). Repeatable. Read-only."
                ),
                "type": str,
                "multiple": True,
                "default": None,
            },
            {
                "names": ["--reset"],
                "help": (
                    "Reset the target; it stays halted when --halt is also "
                    "given, otherwise the core is resumed. Changes target state."
                ),
                "is_flag": True,
                "default": False,
            },
            {
                "names": ["--script"],
                "help": (
                    "Run an existing .jlink command file verbatim. It may "
                    "reset, halt or program the target, so it cannot be "
                    "combined with --connect/--halt/--regs/--read/--reset."
                ),
                "type": click.Path(exists=True, dir_okay=False),
                "default": None,
            },
        ],
    )

    registry.command(
        path="debug/binding",
        callback=binding_callback,
        help="List the consoles a binding file declares and check they open.",
        options=[
            {
                "names": ["--file"],
                "help": "Binding/runner file to read (normally outside the repository).",
                "type": click.Path(exists=True, dir_okay=False),
                "required": True,
            },
            {
                "names": ["--open", "open_ports"],
                "help": "Open and close each console port, reporting failures.",
                "is_flag": True,
                "default": False,
            },
            {
                "names": ["--json", "json_output"],
                "help": "Emit machine-readable JSON.",
                "is_flag": True,
                "default": False,
            },
        ],
    )
