# -*- coding:utf-8 -*-
# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""``sdk.py debug`` -- look at a bench without a test case or a build.

Two execution modes share one command surface:

* **local** (default) talks to this machine's serial ports and J-Link,
  reusing :mod:`lab.agent.transport`;
* **remote** (``--agent-url``) asks a Lab Agent to do the same, holding a
  TTL'd debug lease so a test run and a debug session cannot drive one board at
  the same time.

The command group stays thin: option parsing and printing here, behaviour in
:mod:`sdk_py_actions.debug`, hardware in :mod:`lab.agent.transport` (local) or
on the agent (remote).
"""

from __future__ import annotations

import base64
import binascii
import json
import os
import sys
from typing import Any
from typing import Dict
from typing import List
from typing import Optional

import click

# `sdk.py` puts tools/sdk_py_actions on sys.path; the sibling packages this
# command reuses (lab.runner, lab.agent) live under tools/. `test_ext` does the
# same thing for the same reason.
_TOOLS_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

from sdk_py_actions.cli.context import SdkContext  # noqa: E402
from sdk_py_actions.cli.registry import CommandRegistry  # noqa: E402
from sdk_py_actions.debug import probe as debug_probe  # noqa: E402
from sdk_py_actions.debug import remote as debug_remote  # noqa: E402
from sdk_py_actions.debug import state as debug_state  # noqa: E402
from sdk_py_actions.debug.backends import AgentDebugBackend  # noqa: E402
from sdk_py_actions.debug.backends import LocalDebugBackend  # noqa: E402
from sdk_py_actions.debug.agent import AgentError  # noqa: E402
from sdk_py_actions.debug.errors import DebugError  # noqa: E402
from sdk_py_actions.debug.ports import PortInfo  # noqa: E402
from sdk_py_actions.errors import UsageError  # noqa: E402

EXTENSION_ID = "debug"
EXTENSION_VERSION = "0.2.0"
EXTENSION_API_VERSION = 2
MIN_SDK_VERSION = None

DEFAULT_BAUD = 1000000
DEFAULT_TTL = debug_remote.DEFAULT_TTL


def _print_json(payload: object) -> None:
    click.echo(json.dumps(payload, indent=2))


def _warn(message: str) -> None:
    click.echo(message, err=True)


def _check_selector(platform: Optional[str], testbed_id: Optional[str]) -> None:
    """Refuse two testbed selectors before any request is made."""
    if platform and testbed_id:
        raise UsageError(
            "give --platform or --testbed-id, not both: one selects by name, "
            "the other pins an exact board"
        )


def _remote_only_options(
    agent_url: Optional[str],
    *,
    platform: Optional[str] = None,
    testbed_id: Optional[str] = None,
    ttl: int = DEFAULT_TTL,
    allow_destructive: bool = False,
    allow_remote_debug: bool = False,
    accept_firmware_change: bool = False,
) -> None:
    """Refuse remote-only options in local mode instead of ignoring them.

    A silently ignored ``--testbed-id`` reads as "it went to the board I named"
    while the command drove a bare local port; saying no is cheaper.
    """
    if agent_url:
        return
    if platform:
        raise UsageError("--platform requires --agent-url")
    if testbed_id:
        raise UsageError("--testbed-id requires --agent-url")
    if accept_firmware_change:
        raise UsageError("--accept-firmware-change requires --agent-url")
    if allow_remote_debug:
        raise UsageError("--allow-remote-debug requires --agent-url")
    if allow_destructive:
        raise UsageError("--allow-destructive requires --agent-url")
    if ttl != DEFAULT_TTL:
        raise UsageError("--ttl requires --agent-url")


def _print_ports(
    ports: List[PortInfo],
    checks: Dict[str, Any],
    json_output: bool,
    open_check: bool,
) -> None:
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
        return

    if not ports:
        click.echo("no serial ports found")
        return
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


# -- ports -------------------------------------------------------------------


def ports_callback(
    _sdk_ctx: SdkContext,
    open_check: bool = False,
    baud: int = DEFAULT_BAUD,
    json_output: bool = False,
    agent_url: Optional[str] = None,
    platform: Optional[str] = None,
    testbed_id: Optional[str] = None,
    ttl: int = DEFAULT_TTL,
    allow_destructive: bool = False,
    allow_remote_debug: bool = False,
    accept_firmware_change: bool = False,
) -> None:
    if agent_url:
        _remote_ports(
            agent_url,
            open_check=open_check,
            baud=baud,
            json_output=json_output,
            platform=platform,
            testbed_id=testbed_id,
            ttl=ttl,
            allow_remote_debug=allow_remote_debug,
            accept_firmware_change=accept_firmware_change,
        )
        return

    _remote_only_options(
        agent_url,
        platform=platform,
        testbed_id=testbed_id,
        ttl=ttl,
        allow_destructive=allow_destructive,
        allow_remote_debug=allow_remote_debug,
        accept_firmware_change=accept_firmware_change,
    )
    ports = LocalDebugBackend().list_ports()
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
            for result in LocalDebugBackend().open_check(devices, baud=baud)
        }
    _print_ports(ports, checks, json_output, open_check)

    failed = [result for result in checks.values() if not result.ok]
    if failed:
        # The report has been printed first (and --json stays parseable); the
        # non-zero exit is what a wiring check in a script needs to see.
        raise DebugError(f"{len(failed)} serial port(s) could not be opened")


def _remote_ports(
    agent_url: str,
    *,
    open_check: bool,
    baud: int,
    json_output: bool,
    platform: Optional[str],
    testbed_id: Optional[str],
    ttl: int,
    allow_remote_debug: bool,
    accept_firmware_change: bool,
) -> None:
    if baud != DEFAULT_BAUD:
        raise UsageError(
            "--baud is set by the agent from the board's binding; do not pass "
            "it with --agent-url"
        )
    _check_selector(platform, testbed_id)
    backend = AgentDebugBackend(agent_url, allow_remote=allow_remote_debug)

    if not open_check:
        _print_ports(backend.list_ports(), {}, json_output, open_check=False)
        return

    # There is no agent-wide open-check: opening a port is a per-board action,
    # so it needs a chosen testbed and a lease.
    if not platform and not testbed_id:
        raise UsageError(
            "--open-check with --agent-url needs --platform or --testbed-id; "
            "the agent opens a board's consoles, not a bare port"
        )

    target = backend.prepare(
        platform, testbed_id, ttl, accept_firmware_change, _warn
    )
    payload = backend.open_check(target)
    consoles = []
    for raw in payload.get("consoles", []):
        if not isinstance(raw, dict):
            continue
        # Keep the JSON shape identical to the local report: a field that only
        # appears on failure makes a consumer branch on presence instead of on
        # value.
        entry = dict(raw)
        entry.setdefault("error", None)
        entry.setdefault("already_open", False)
        consoles.append(entry)
    failed = [entry for entry in consoles if not entry.get("ok", True)]

    if json_output:
        _print_json(
            {
                "agent_url": target.agent_url,
                "testbed": target.testbed_id,
                "consoles": consoles,
            }
        )
    else:
        click.echo(f'open-check: {target.testbed_id} via {target.agent_url}')
        for entry in consoles:
            line = (
                f'  {str(entry.get("console", "?")):<8} '
                f'{str(entry.get("port", "?")):<12}'
            )
            line += "  [ok]" if entry.get("ok", True) else f'  [FAILED: {entry.get("error")}]'
            if entry.get("already_open"):
                line += "  [already open]"
            click.echo(line)

    if failed:
        raise DebugError(
            f'{len(failed)} console(s) on "{target.testbed_id}" could not be '
            "opened"
        )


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
    agent_url: Optional[str] = None,
    platform: Optional[str] = None,
    testbed_id: Optional[str] = None,
    ttl: int = DEFAULT_TTL,
    allow_destructive: bool = False,
    allow_remote_debug: bool = False,
    accept_firmware_change: bool = False,
) -> None:
    if agent_url:
        _remote_console(
            agent_url,
            port,
            baud=baud,
            seconds=seconds,
            timestamp=timestamp,
            out=out,
            raw=raw,
            dtr=dtr,
            rts=rts,
            send=send,
            delay=delay,
            platform=platform,
            testbed_id=testbed_id,
            ttl=ttl,
            allow_destructive=allow_destructive,
            allow_remote_debug=allow_remote_debug,
            accept_firmware_change=accept_firmware_change,
        )
        return

    _remote_only_options(
        agent_url,
        platform=platform,
        testbed_id=testbed_id,
        ttl=ttl,
        allow_destructive=allow_destructive,
        allow_remote_debug=allow_remote_debug,
        accept_firmware_change=accept_firmware_change,
    )
    LocalDebugBackend().capture(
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


def _remote_console(
    agent_url: str,
    console_name: str,
    *,
    baud: int,
    seconds: int,
    timestamp: bool,
    out: Optional[str],
    raw: bool,
    dtr: Optional[bool],
    rts: Optional[bool],
    send: Optional[List[str]],
    delay: float,
    platform: Optional[str],
    testbed_id: Optional[str],
    ttl: int,
    allow_destructive: bool,
    allow_remote_debug: bool,
    accept_firmware_change: bool,
) -> None:
    if raw:
        raise UsageError("--raw is not supported with --agent-url; the agent streams text")
    if dtr is not None or rts is not None:
        raise UsageError(
            "--dtr/--rts are not supported with --agent-url; the agent owns the port"
        )
    if baud != DEFAULT_BAUD:
        raise UsageError(
            "--baud is set by the agent from the board's binding; do not pass "
            "it with --agent-url"
        )
    if send and not allow_destructive:
        raise UsageError(
            "--send writes to the target; pass --allow-destructive to permit "
            "it with --agent-url (the agent must also enable "
            "runner.debug.allow_destructive)"
        )
    _check_selector(platform, testbed_id)

    effective_ttl = debug_remote.effective_ttl(ttl, seconds)
    backend = AgentDebugBackend(agent_url, allow_remote=allow_remote_debug)
    target = backend.prepare(
        platform, testbed_id, effective_ttl, accept_firmware_change, _warn
    )
    backend.capture(
        target,
        console_name,
        seconds=seconds,
        sends=list(send) if send else [],
        delay=delay,
        timestamp=timestamp,
        out=out,
        ttl=effective_ttl,
        warn=_warn,
    )


# -- probe -------------------------------------------------------------------


def probe_callback(
    _sdk_ctx: SdkContext,
    list_probes: bool = False,
    connect: bool = False,
    device: Optional[str] = None,
    speed: Optional[int] = None,
    serial: Optional[str] = None,
    jlink_exe: Optional[str] = None,
    halt: bool = False,
    regs: bool = False,
    reads: Optional[List[str]] = None,
    reset: bool = False,
    script: Optional[str] = None,
    agent_url: Optional[str] = None,
    platform: Optional[str] = None,
    testbed_id: Optional[str] = None,
    ttl: int = DEFAULT_TTL,
    allow_destructive: bool = False,
    allow_remote_debug: bool = False,
    accept_firmware_change: bool = False,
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
    if script and (connect or halt or regs or reads or reset):
        raise UsageError(
            "--script runs a file verbatim; do not combine it with "
            "--connect/--halt/--regs/--read/--reset"
        )
    if speed is not None and speed <= 0:
        raise UsageError("--speed must be positive")

    # Validate the pure parts before looking for a probe or an agent: a typo
    # must not start a J-Link process or a network request first.
    read_list = list(reads) if reads else []
    for spec in read_list:
        debug_probe.parse_read_spec(spec)

    if agent_url:
        _remote_probe(
            agent_url,
            list_probes=list_probes,
            connect=connect,
            device=device,
            speed=speed,
            serial=serial,
            jlink_exe=jlink_exe,
            halt=halt,
            regs=regs,
            reads=read_list,
            reset=reset,
            script=script,
            platform=platform,
            testbed_id=testbed_id,
            ttl=ttl,
            allow_destructive=allow_destructive,
            allow_remote_debug=allow_remote_debug,
            accept_firmware_change=accept_firmware_change,
        )
        return

    _remote_only_options(
        agent_url,
        platform=platform,
        testbed_id=testbed_id,
        ttl=ttl,
        allow_destructive=allow_destructive,
        allow_remote_debug=allow_remote_debug,
        accept_firmware_change=accept_firmware_change,
    )

    backend = LocalDebugBackend()
    if list_probes:
        click.echo(backend.probe_list(jlink_exe).rstrip())
        return

    if not device:
        raise UsageError("--device is required unless --list is given")

    output = backend.probe(
        device,
        jlink_exe=jlink_exe,
        speed=speed,
        serial=serial,
        halt=halt,
        regs=regs,
        reads=read_list,
        reset=reset,
        script=script,
    )
    click.echo(output.rstrip())


def _remote_probe(
    agent_url: str,
    *,
    list_probes: bool,
    connect: bool,
    device: Optional[str],
    speed: Optional[int],
    serial: Optional[str],
    jlink_exe: Optional[str],
    halt: bool,
    regs: bool,
    reads: List[str],
    reset: bool,
    script: Optional[str],
    platform: Optional[str],
    testbed_id: Optional[str],
    ttl: int,
    allow_destructive: bool,
    allow_remote_debug: bool,
    accept_firmware_change: bool,
) -> None:
    if jlink_exe:
        raise UsageError(
            "--jlink-exe selects a probe on this machine; the agent owns its "
            "probe, so do not pass it with --agent-url"
        )
    if serial:
        raise UsageError(
            "--serial selects a probe on this machine; the agent drives only "
            "the probe serial its board's jlink block declares, so do not pass "
            "it with --agent-url"
        )
    if script:
        raise UsageError(
            "--script is not supported with --agent-url: the file would have "
            "to exist on the agent machine. Run `sdk.py debug probe --script "
            "<path>` without --agent-url on the machine that has the file."
        )
    if halt and reset:
        # The agent's reset ends with `g` (the test-framework contract), so the
        # core is running again before a second halt could stop it: the
        # reset-and-halt snapshot is already gone. Refuse rather than report a
        # halted session that is running.
        raise UsageError(
            "--halt --reset is not supported with --agent-url: the agent's "
            "reset resumes the core, so the reset-and-halt snapshot cannot be "
            "kept. Run `sdk.py debug probe --halt --reset` locally, on the "
            "machine with the probe."
        )

    backend = AgentDebugBackend(agent_url, allow_remote=allow_remote_debug)
    if list_probes:
        click.echo(backend.probe_list().rstrip())
        return

    destructive = halt or reset
    if destructive and not allow_destructive:
        raise UsageError(
            "--halt/--reset change the target state; pass --allow-destructive "
            "to permit them with --agent-url (the agent must also enable "
            "runner.debug.allow_destructive)"
        )
    _check_selector(platform, testbed_id)

    target = backend.prepare(
        platform, testbed_id, ttl, accept_firmware_change, _warn
    )

    # The probe sequence is several requests and the agent re-checks the lease
    # on every one; with a short --ttl a slow first action could expire it and
    # the next request would be refused. Same shape as AgentDebugBackend.capture:
    # renew in the background for as long as the sequence runs.
    heartbeat = debug_remote.LeaseHeartbeat(
        backend.client, target, ttl, warn=_warn
    ).start()
    try:
        for action in ("connect", "halt", "regs"):
            enabled = {"connect": connect, "halt": halt, "regs": regs}[action]
            if not enabled:
                continue
            payload = backend.probe(
                target, action, device=device, speed=speed, serial=serial
            )
            _print_probe_payload(payload)

        for spec in reads:
            payload = backend.probe(
                target,
                "read",
                device=device,
                speed=speed,
                serial=serial,
                read=spec,
            )
            _print_probe_payload(payload)

        if reset:
            payload = backend.probe(
                target, "reset", device=device, speed=speed, serial=serial
            )
            _print_probe_payload(payload)
    finally:
        heartbeat.stop()


def _print_probe_payload(payload: Dict[str, Any]) -> None:
    encoded = payload.get("data_base64")
    if isinstance(encoded, str):
        try:
            data = base64.b64decode(encoded, validate=True)
        except (binascii.Error, ValueError) as exc:
            raise DebugError(
                f"the Lab Agent returned undecodable memory data: {exc}"
            ) from exc
        address = payload.get("address", 0)
        click.echo(debug_remote.format_memory(int(address), data))
        return
    click.echo(str(payload.get("output", "")).rstrip())


# -- binding -----------------------------------------------------------------


def binding_callback(
    _sdk_ctx: SdkContext,
    file: Optional[str] = None,
    open_ports: bool = False,
    json_output: bool = False,
    agent_url: Optional[str] = None,
    platform: Optional[str] = None,
    testbed_id: Optional[str] = None,
    ttl: int = DEFAULT_TTL,
    allow_destructive: bool = False,
    allow_remote_debug: bool = False,
    accept_firmware_change: bool = False,
) -> None:
    if agent_url and file:
        raise UsageError(
            "--file reads a binding from this machine; --agent-url asks the "
            "agent what it has. Give one, not both."
        )

    if agent_url:
        _remote_binding(
            agent_url,
            open_ports=open_ports,
            json_output=json_output,
            platform=platform,
            testbed_id=testbed_id,
            ttl=ttl,
            allow_remote_debug=allow_remote_debug,
            accept_firmware_change=accept_firmware_change,
        )
        return

    if not file:
        raise UsageError("--file is required without --agent-url")
    _remote_only_options(
        agent_url,
        platform=platform,
        testbed_id=testbed_id,
        ttl=ttl,
        allow_destructive=allow_destructive,
        allow_remote_debug=allow_remote_debug,
        accept_firmware_change=accept_firmware_change,
    )

    # Imported here rather than at module load: the binding parser pulls in the
    # lab.runner model, and `debug` is loaded on every sdk.py invocation whether
    # or not this command is used.
    from sdk_py_actions.debug import binding as debug_binding
    from lab.runner.errors import SdkTestError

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
                    line += "  [descriptor: not supported]"
                click.echo(line)
        for error in report["errors"]:
            click.echo(f"  error: {error}")

    if not report["ok"]:
        raise DebugError(f'binding check: {len(report["errors"])} problem(s) in {file}')


def _remote_binding(
    agent_url: str,
    *,
    open_ports: bool,
    json_output: bool,
    platform: Optional[str],
    testbed_id: Optional[str],
    ttl: int,
    allow_remote_debug: bool,
    accept_firmware_change: bool,
) -> None:
    _check_selector(platform, testbed_id)
    backend = AgentDebugBackend(agent_url, allow_remote=allow_remote_debug)
    testbeds = backend.testbeds()

    selected = [
        entry
        for entry in testbeds
        if (not platform or str(entry.get("platform", "")) == platform)
        and (not testbed_id or str(entry.get("id", "")) == testbed_id)
    ]

    report: Dict[str, Any] = {
        "agent_url": backend.agent_url,
        "testbeds": [
            {
                "id": str(entry.get("id", "")),
                "platform": str(entry.get("platform", "")),
                "busy": bool(entry.get("busy")),
                "holder": entry.get("holder"),
                "debug_lease": entry.get("debug_lease"),
                "program": entry.get("program"),
                "consoles": _consoles_of(entry),
            }
            for entry in selected
        ],
        "ok": True,
        "errors": [],
    }

    if open_ports:
        # The same preference as the per-board commands: a board recorded for
        # this holder is kept when several on the platform are free.
        leases = debug_state.load_state()
        preferred_ids = [
            record.testbed
            for record in leases.values()
            if record.holder == backend.holder
            and record.agent_url
            == debug_state.normalize_agent_url(backend.agent_url)
        ]
        entry = debug_remote.choose_listed_testbed(
            selected,
            platform,
            testbed_id,
            backend.holder,
            preferred_ids=preferred_ids,
        )
        testbed = str(entry.get("id", ""))
        target = backend.prepare(
            None,
            testbed,
            ttl,
            accept_firmware_change,
            _warn,
        )
        payload = backend.open_check(target)
        results = {
            str(item.get("console")): item
            for item in payload.get("consoles", [])
            if isinstance(item, dict)
        }
        for testbed_entry in report["testbeds"]:
            if testbed_entry["id"] != testbed:
                continue
            for console in testbed_entry["consoles"]:
                result = results.get(console["name"])
                if result is None:
                    continue
                console["opened"] = bool(result.get("ok", True))
                if "error" in result:
                    console["error"] = result["error"]
                    report["errors"].append(
                        f'testbed "{testbed}" console "{console["name"]}" '
                        f'({console["port"]}): {result["error"]}'
                    )
                if result.get("already_open"):
                    console["already_open"] = True

    report["ok"] = not report["errors"]

    if json_output:
        _print_json(report)
    else:
        click.echo(
            f"binding: {agent_url} ({len(report['testbeds'])} testbed(s))"
        )
        for testbed in report["testbeds"]:
            state = "busy" if testbed["busy"] else "free"
            lease = testbed.get("debug_lease")
            if isinstance(lease, dict) and lease.get("holder"):
                state += f', debug lease by {lease["holder"]}'
            click.echo(f'  {testbed["id"]} [{testbed["platform"]}] {state}')
            if testbed.get("program"):
                click.echo(
                    f'    firmware: {debug_remote.describe_program(testbed["program"])}'
                )
            for console in testbed["consoles"]:
                line = (
                    f'    {console["name"]:<8} {console["port"]:<12} '
                    f'{console["baud"]}'
                )
                if console.get("opened") is True:
                    line += "  [ok]"
                elif console.get("opened") is False:
                    line += f'  [FAILED: {console.get("error")}]'
                click.echo(line)
        for error in report["errors"]:
            click.echo(f"  error: {error}")

    if not report["ok"]:
        raise DebugError(
            f"binding check: {len(report['errors'])} problem(s) on {agent_url}"
        )


def _consoles_of(entry: Dict[str, Any]) -> List[Dict[str, Any]]:
    consoles: List[Dict[str, Any]] = []
    console = entry.get("console")
    if isinstance(console, dict) and console.get("port"):
        consoles.append(
            {
                "name": "dut",
                "port": str(console.get("port")),
                "baud": int(console.get("baud", DEFAULT_BAUD)),
            }
        )
    for named in entry.get("consoles") or []:
        if not isinstance(named, dict) or not named.get("port"):
            continue
        consoles.append(
            {
                "name": str(named.get("name", "")),
                "port": str(named.get("port")),
                "baud": int(named.get("baud", DEFAULT_BAUD)),
            }
        )
    return consoles


# -- status / release --------------------------------------------------------


def status_callback(
    _sdk_ctx: SdkContext,
    agent_url: Optional[str] = None,
    allow_remote_debug: bool = False,
) -> None:
    leases = debug_state.load_state()
    normalized = debug_state.normalize_agent_url(agent_url) if agent_url else None
    records = [
        record
        for record in leases.values()
        if normalized is None or record.agent_url == normalized
    ]
    if not records:
        click.echo("no debug leases recorded")
        return

    for record in sorted(records, key=lambda item: (item.agent_url, item.testbed)):
        click.echo(f"{record.agent_url}  {record.testbed}")
        click.echo(f"  holder:   {record.holder}")
        click.echo(
            "  expected: " + debug_remote.describe_program(record.expected_program)
        )
        if record.expires_at is not None:
            click.echo(f"  expires:  {record.expires_at:.0f} (local clock)")
        try:
            client = debug_remote.make_client(
                record.agent_url, allow_remote=allow_remote_debug
            )
            entry = next(
                (
                    item
                    for item in client.testbeds()
                    if str(item.get("id", "")) == record.testbed
                ),
                None,
            )
        except UsageError as exc:
            # A recorded non-loopback agent without --allow-remote-debug must
            # not abort the listing of the other records.
            click.echo(f"  agent:    needs --allow-remote-debug ({exc})")
            continue
        except DebugError as exc:
            click.echo(f"  agent:    unreachable ({exc})")
            continue
        if entry is None:
            click.echo("  agent:    this agent no longer lists that testbed")
            continue
        click.echo(
            "  current:  " + debug_remote.describe_program(entry.get("program"))
        )
        lease = entry.get("debug_lease")
        if isinstance(lease, dict) and lease.get("holder"):
            remaining = lease.get("expires_in")
            suffix = (
                f", {float(remaining):.0f}s left"
                if isinstance(remaining, (int, float))
                else ""
            )
            click.echo(f'  lease:    held by {lease["holder"]}{suffix}')
        else:
            click.echo("  lease:    not held on the agent")


def release_callback(
    _sdk_ctx: SdkContext,
    agent_url: Optional[str] = None,
    testbed_id: Optional[str] = None,
    all_leases: bool = False,
    allow_remote_debug: bool = False,
) -> None:
    if all_leases and testbed_id:
        raise UsageError("--all and --testbed-id are mutually exclusive")
    if not all_leases and not testbed_id:
        raise UsageError("give --testbed-id <id> or --all to release a lease")

    leases = debug_state.load_state()
    normalized = debug_state.normalize_agent_url(agent_url) if agent_url else None
    targets = [
        record
        for record in leases.values()
        if (normalized is None or record.agent_url == normalized)
        and (testbed_id is None or record.testbed == testbed_id)
    ]
    if not targets:
        raise DebugError("no recorded debug lease matches that selection")

    for record in sorted(targets, key=lambda item: (item.agent_url, item.testbed)):
        backend = AgentDebugBackend(
            record.agent_url,
            allow_remote=allow_remote_debug,
            holder=record.holder,
        )
        try:
            payload = backend.release(record.testbed)
        except AgentError as exc:
            if exc.status == 404:
                # The agent no longer knows this testbed: there is nothing to
                # release, so the local record can go.
                _warn(
                    f"no lease to release on {record.testbed} "
                    f"({record.agent_url}): {exc}; clearing local state"
                )
                debug_state.discard_lease(record.agent_url, record.testbed)
                continue
            if exc.status is None:
                # Unreachable, a non-JSON answer or a dead connection: whether
                # the agent still holds the lease is unknown, so keep the
                # record and let the operator retry.
                raise DebugError(
                    f"could not confirm the release of {record.testbed} on "
                    f"{record.agent_url}; the local record is kept, retry when "
                    f"the agent is reachable: {exc}"
                ) from exc
            # 403/409 and other answered refusals are real: the record stays.
            raise
        debug_state.discard_lease(record.agent_url, record.testbed)
        released = bool(payload.get("released"))
        if released:
            click.echo(f"released {record.testbed} on {record.agent_url}")
        else:
            click.echo(
                f"no live lease on {record.testbed} ({record.agent_url}); "
                "state cleared"
            )


# -- registration ------------------------------------------------------------

_AGENT_URL_OPTION = {
    "names": ["--agent-url"],
    "help": (
        "Run against a Lab Agent instead of this machine. Loopback by default; "
        "a remote host needs --allow-remote-debug and the agent's opt-in."
    ),
    "type": str,
    "default": None,
}

_PLATFORM_OPTION = {
    "names": ["-p", "--platform"],
    "help": "With --agent-url: choose a free testbed on this platform (exact name).",
    "type": str,
    "default": None,
}

_TESTBED_ID_OPTION = {
    "names": ["--testbed-id"],
    "help": "With --agent-url: pin this testbed instead of choosing by platform.",
    "type": str,
    "default": None,
}

_TTL_OPTION = {
    "names": ["--ttl"],
    "help": "With --agent-url: lease lifetime in seconds. Default 1800.",
    "type": click.IntRange(min=1),
    "default": DEFAULT_TTL,
}

_ALLOW_DESTRUCTIVE_OPTION = {
    "names": ["--allow-destructive"],
    "help": (
        "With --agent-url: permit halt/reset/--send. The agent must also set "
        "runner.debug.allow_destructive."
    ),
    "is_flag": True,
    "default": False,
}

_ALLOW_REMOTE_OPTION = {
    "names": ["--allow-remote-debug"],
    "help": (
        "Permit --agent-url on a non-loopback host. The agent must also set "
        "runner.debug.allow_remote."
    ),
    "is_flag": True,
    "default": False,
}

_ACCEPT_PROGRAM_OPTION = {
    "names": ["--accept-firmware-change"],
    "help": (
        "With --agent-url: accept the firmware now on the board as the new "
        "expectation when it differs from the recorded one."
    ),
    "is_flag": True,
    "default": False,
}


def register(registry: CommandRegistry) -> None:
    registry.group(
        path="debug",
        help=(
            "Bench diagnostics without a test case or build: serial ports, "
            "console capture, J-Link probes, binding wiring. Local by default; "
            "--agent-url drives a Lab Agent under a debug lease."
        ),
    )

    registry.command(
        path="debug/ports",
        callback=ports_callback,
        help="List serial ports (this machine, or the agent's with --agent-url).",
        options=[
            {
                "names": ["--open-check"],
                "help": "Open and close each port, reporting busy or permission errors.",
                "is_flag": True,
                "default": False,
            },
            {
                "names": ["--baud"],
                "help": "Baud rate used by local --open-check.",
                "type": int,
                "default": DEFAULT_BAUD,
            },
            {
                "names": ["--json", "json_output"],
                "help": "Emit machine-readable JSON.",
                "is_flag": True,
                "default": False,
            },
            _AGENT_URL_OPTION,
            _PLATFORM_OPTION,
            _TESTBED_ID_OPTION,
            _TTL_OPTION,
            _ACCEPT_PROGRAM_OPTION,
            _ALLOW_REMOTE_OPTION,
        ],
    )

    registry.command(
        path="debug/console",
        callback=console_callback,
        help=(
            "Capture a console for --seconds, optionally sending lines. "
            "PORT is a device locally and a console name (dut, lcpu) with --agent-url."
        ),
        arguments=[{"names": ["port"], "required": True}],
        options=[
            {
                "names": ["--baud"],
                "help": "Baud rate (local only; the agent reads it from the binding).",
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
                "help": "Local only: write received bytes untouched instead of text lines.",
                "is_flag": True,
                "default": False,
            },
            {
                "names": ["--dtr/--no-dtr", "dtr"],
                "help": "Local only: set the DTR line after opening.",
                "is_flag": True,
                "default": None,
            },
            {
                "names": ["--rts/--no-rts", "rts"],
                "help": "Local only: set the RTS line after opening.",
                "is_flag": True,
                "default": None,
            },
            {
                "names": ["--send", "send"],
                "help": (
                    "Send TEXT followed by CRLF. Changes target state; with "
                    "--agent-url it needs --allow-destructive. Repeatable."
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
            _AGENT_URL_OPTION,
            _PLATFORM_OPTION,
            _TESTBED_ID_OPTION,
            _TTL_OPTION,
            _ACCEPT_PROGRAM_OPTION,
            _ALLOW_DESTRUCTIVE_OPTION,
            _ALLOW_REMOTE_OPTION,
        ],
    )

    registry.command(
        path="debug/probe",
        callback=probe_callback,
        help="List or connect a J-Link probe and run inspection commands.",
        options=[
            {
                "names": ["--list", "list_probes"],
                "help": "List attached probes (ShowEmuList). Needs no --device or lease.",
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
                "help": "J-Link device name, e.g. SF32LB58X. Required locally unless --list.",
                "type": str,
                "default": None,
            },
            {
                "names": ["--speed"],
                "help": (
                    "Probe speed in kHz. Locally defaults to 4000; with "
                    "--agent-url the agent's configured speed is used unless given."
                ),
                "type": int,
                "default": None,
            },
            {
                "names": ["--serial"],
                "help": (
                    "Local only: select the probe by serial number when "
                    "several are attached."
                ),
                "type": str,
                "default": None,
            },
            {
                "names": ["--jlink-exe"],
                "help": "Local only: path to the J-Link commander.",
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
                    "Read memory as ADDR:LEN (LEN in bytes; addresses are "
                    "decimal unless prefixed with 0x). Repeatable. Read-only."
                ),
                "type": str,
                "multiple": True,
                "default": None,
            },
            {
                "names": ["--reset"],
                "help": (
                    "Reset the target and resume it (locally, --halt keeps it "
                    "halted; not supported together with --agent-url). "
                    "Changes target state."
                ),
                "is_flag": True,
                "default": False,
            },
            {
                "names": ["--script"],
                "help": (
                    "Local only: run an existing .jlink command file verbatim. "
                    "It cannot be combined with --connect/--halt/--regs/--read/--reset."
                ),
                "type": click.Path(exists=True, dir_okay=False),
                "default": None,
            },
            _AGENT_URL_OPTION,
            _PLATFORM_OPTION,
            _TESTBED_ID_OPTION,
            _TTL_OPTION,
            _ACCEPT_PROGRAM_OPTION,
            _ALLOW_DESTRUCTIVE_OPTION,
            _ALLOW_REMOTE_OPTION,
        ],
    )

    registry.command(
        path="debug/binding",
        callback=binding_callback,
        help="List a binding's (or an agent's) consoles and check they open.",
        options=[
            {
                "names": ["--file"],
                "help": "Local binding/runner file. Mutually exclusive with --agent-url.",
                "type": click.Path(exists=True, dir_okay=False),
                "default": None,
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
            _AGENT_URL_OPTION,
            _PLATFORM_OPTION,
            _TESTBED_ID_OPTION,
            _TTL_OPTION,
            _ACCEPT_PROGRAM_OPTION,
            _ALLOW_REMOTE_OPTION,
        ],
    )

    registry.command(
        path="debug/status",
        callback=status_callback,
        help="Show recorded debug leases and whether the agent still has them.",
        options=[
            _AGENT_URL_OPTION,
            _ALLOW_REMOTE_OPTION,
        ],
    )

    registry.command(
        path="debug/release",
        callback=release_callback,
        help="Give a debug lease back, so a test run can use the board.",
        options=[
            _AGENT_URL_OPTION,
            {
                "names": ["--testbed-id"],
                "help": "Release the recorded lease on this testbed.",
                "type": str,
                "default": None,
            },
            {
                "names": ["--all", "all_leases"],
                "help": "Release every recorded lease (for the given agent, or all).",
                "is_flag": True,
                "default": False,
            },
            _ALLOW_REMOTE_OPTION,
        ],
    )
