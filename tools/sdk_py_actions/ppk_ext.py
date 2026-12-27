# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""``sdk.py ppk`` -- control a Nordic PPK2 supply and current meter.

Two execution modes share one command surface:

* **local** (default) talks to a PPK2 attached to this machine, lazily reusing
  :class:`lab.instruments.ppk2.backend.SerialPpk2Backend`;
* **remote** (``--agent-url``) drives a Lab Agent's PPK2 under the same debug
  lease as ``sdk.py debug``.

Keep hardware and ``numpy`` imports inside command callbacks so loading this
extension never breaks ``sdk.py`` in a minimal environment.
"""

from __future__ import annotations

import functools
import json
import os
import sys
from typing import Any
from typing import Callable
from typing import Optional

import click

# `sdk.py` puts tools/sdk_py_actions on sys.path; sibling packages live in tools/.
_TOOLS_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

from sdk_py_actions.cli.context import SdkContext  # noqa: E402
from sdk_py_actions.cli.registry import CommandRegistry  # noqa: E402
from sdk_py_actions.errors import FatalError  # noqa: E402
from sdk_py_actions.errors import UsageError  # noqa: E402
from sdk_py_actions.instruments import ppk as ppk_impl  # noqa: E402
from sdk_py_actions.instruments.errors import InstrumentCliError  # noqa: E402
from sdk_py_actions.instruments.remote import DEFAULT_TTL  # noqa: E402
from sdk_py_actions.instruments.remote import check_remote_local_options  # noqa: E402

EXTENSION_ID = "ppk"
EXTENSION_VERSION = "0.1.0"
EXTENSION_API_VERSION = 2
MIN_SDK_VERSION = None


def _print_json(payload: object) -> None:
    click.echo(json.dumps(payload, indent=2))


def _warn(message: str) -> None:
    click.echo(message, err=True)


def _guard(callback: Callable[..., Any]) -> Callable[..., Any]:
    """Translate instrument, debug, and Lab Agent errors into exit code 2."""

    @functools.wraps(callback)
    def wrapper(*args: Any, **kwargs: Any) -> Any:
        try:
            return callback(*args, **kwargs)
        except (UsageError, FatalError, click.ClickException):
            raise
        except Exception as exc:  # noqa: BLE001 - filtered by exception family below
            from lab.agent.errors import LabAgentError as AgentSideError
            from lab.runner.errors import SdkTestError
            from sdk_py_actions.debug.errors import DebugError

            if isinstance(
                exc, (InstrumentCliError, DebugError, SdkTestError, AgentSideError)
            ):
                raise FatalError(str(exc), exit_code=2) from exc
            raise

    return wrapper


def _validate_mode(
    agent_url: Optional[str],
    *,
    port: Optional[str] = None,
    platform: Optional[str] = None,
    testbed_id: Optional[str] = None,
    ttl: int = DEFAULT_TTL,
    accept_firmware_change: bool = False,
    allow_remote_debug: bool = False,
) -> None:
    check_remote_local_options(
        agent_url,
        local_flags={"--port": port},
        remote_flags={
            "--platform": platform,
            "--testbed-id": testbed_id,
            "--ttl": ttl != DEFAULT_TTL,
            "--accept-firmware-change": accept_firmware_change,
            "--allow-remote-debug": allow_remote_debug,
        },
    )


# -- callbacks ---------------------------------------------------------------


@_guard
def info_callback(
    _sdk_ctx: SdkContext,
    port: Optional[str] = None,
    json_output: bool = False,
    agent_url: Optional[str] = None,
    platform: Optional[str] = None,
    testbed_id: Optional[str] = None,
    allow_remote_debug: bool = False,
) -> None:
    _validate_mode(
        agent_url,
        port=port,
        platform=platform,
        testbed_id=testbed_id,
        allow_remote_debug=allow_remote_debug,
    )
    if agent_url:
        payload = ppk_impl.RemotePpkBackend().info(
            agent_url,
            platform=platform,
            testbed_id=testbed_id,
            allow_remote=allow_remote_debug,
        )
    else:
        payload = ppk_impl.LocalPpkBackend().info(port=port or "auto")
    if json_output:
        _print_json(payload)
    else:
        click.echo(ppk_impl.format_info(payload))


@_guard
def status_callback(
    _sdk_ctx: SdkContext,
    port: Optional[str] = None,
    json_output: bool = False,
    agent_url: Optional[str] = None,
    platform: Optional[str] = None,
    testbed_id: Optional[str] = None,
    ttl: int = DEFAULT_TTL,
    accept_firmware_change: bool = False,
    allow_remote_debug: bool = False,
) -> None:
    _validate_mode(
        agent_url,
        port=port,
        platform=platform,
        testbed_id=testbed_id,
        ttl=ttl,
        accept_firmware_change=accept_firmware_change,
        allow_remote_debug=allow_remote_debug,
    )
    if agent_url:
        payload = ppk_impl.RemotePpkBackend().status(
            agent_url,
            platform=platform,
            testbed_id=testbed_id,
            ttl=ttl,
            accept_firmware_change=accept_firmware_change,
            allow_remote=allow_remote_debug,
            warn=_warn,
        )
    else:
        payload = ppk_impl.LocalPpkBackend().status(port=port or "auto")
    if json_output:
        _print_json(payload)
    else:
        click.echo(ppk_impl.format_status(payload))


@_guard
def on_callback(
    _sdk_ctx: SdkContext,
    voltage: Optional[int] = None,
    port: Optional[str] = None,
    json_output: bool = False,
    agent_url: Optional[str] = None,
    platform: Optional[str] = None,
    testbed_id: Optional[str] = None,
    ttl: int = DEFAULT_TTL,
    accept_firmware_change: bool = False,
    allow_remote_debug: bool = False,
) -> None:
    _validate_mode(
        agent_url,
        port=port,
        platform=platform,
        testbed_id=testbed_id,
        ttl=ttl,
        accept_firmware_change=accept_firmware_change,
        allow_remote_debug=allow_remote_debug,
    )
    if agent_url:
        payload = ppk_impl.RemotePpkBackend().power_on(
            agent_url,
            platform=platform,
            testbed_id=testbed_id,
            voltage_mv=voltage,
            ttl=ttl,
            accept_firmware_change=accept_firmware_change,
            allow_remote=allow_remote_debug,
            warn=_warn,
        )
    else:
        payload = ppk_impl.LocalPpkBackend().power_on(
            port=port or "auto", voltage_mv=voltage
        )
    if json_output:
        _print_json(payload)
    else:
        mv = payload.get("voltage_mv")
        suffix = f" at {mv} mV" if mv is not None else ""
        click.echo(f"PPK2 power on{suffix}")


@_guard
def off_callback(
    _sdk_ctx: SdkContext,
    port: Optional[str] = None,
    json_output: bool = False,
    agent_url: Optional[str] = None,
    platform: Optional[str] = None,
    testbed_id: Optional[str] = None,
    ttl: int = DEFAULT_TTL,
    accept_firmware_change: bool = False,
    allow_remote_debug: bool = False,
) -> None:
    _validate_mode(
        agent_url,
        port=port,
        platform=platform,
        testbed_id=testbed_id,
        ttl=ttl,
        accept_firmware_change=accept_firmware_change,
        allow_remote_debug=allow_remote_debug,
    )
    if agent_url:
        payload = ppk_impl.RemotePpkBackend().power_off(
            agent_url,
            platform=platform,
            testbed_id=testbed_id,
            ttl=ttl,
            accept_firmware_change=accept_firmware_change,
            allow_remote=allow_remote_debug,
            warn=_warn,
        )
    else:
        payload = ppk_impl.LocalPpkBackend().power_off(port=port or "auto")
    if json_output:
        _print_json(payload)
    else:
        click.echo("PPK2 power off")


@_guard
def voltage_callback(
    _sdk_ctx: SdkContext,
    mv: int,
    port: Optional[str] = None,
    json_output: bool = False,
    agent_url: Optional[str] = None,
    platform: Optional[str] = None,
    testbed_id: Optional[str] = None,
    ttl: int = DEFAULT_TTL,
    accept_firmware_change: bool = False,
    allow_remote_debug: bool = False,
) -> None:
    _validate_mode(
        agent_url,
        port=port,
        platform=platform,
        testbed_id=testbed_id,
        ttl=ttl,
        accept_firmware_change=accept_firmware_change,
        allow_remote_debug=allow_remote_debug,
    )
    if agent_url:
        payload = ppk_impl.RemotePpkBackend().set_voltage(
            mv,
            agent_url,
            platform=platform,
            testbed_id=testbed_id,
            ttl=ttl,
            accept_firmware_change=accept_firmware_change,
            allow_remote=allow_remote_debug,
            warn=_warn,
        )
    else:
        payload = ppk_impl.LocalPpkBackend().set_voltage(mv, port=port or "auto")
    if json_output:
        _print_json(payload)
    else:
        click.echo(f"PPK2 voltage set to {payload['voltage_mv']} mV")


@_guard
def cycle_callback(
    _sdk_ctx: SdkContext,
    off_s: float = 1.0,
    voltage: Optional[int] = None,
    port: Optional[str] = None,
    json_output: bool = False,
    agent_url: Optional[str] = None,
    platform: Optional[str] = None,
    testbed_id: Optional[str] = None,
    ttl: int = DEFAULT_TTL,
    accept_firmware_change: bool = False,
    allow_remote_debug: bool = False,
) -> None:
    _validate_mode(
        agent_url,
        port=port,
        platform=platform,
        testbed_id=testbed_id,
        ttl=ttl,
        accept_firmware_change=accept_firmware_change,
        allow_remote_debug=allow_remote_debug,
    )
    if agent_url:
        payload = ppk_impl.RemotePpkBackend().cycle(
            agent_url,
            platform=platform,
            testbed_id=testbed_id,
            off_s=off_s,
            voltage_mv=voltage,
            ttl=ttl,
            accept_firmware_change=accept_firmware_change,
            allow_remote=allow_remote_debug,
            warn=_warn,
        )
    else:
        payload = ppk_impl.LocalPpkBackend().cycle(
            off_s=off_s, voltage_mv=voltage, port=port or "auto"
        )
    if json_output:
        _print_json(payload)
    else:
        click.echo(f"PPK2 power cycled (off {off_s:g} s)")


@_guard
def measure_callback(
    _sdk_ctx: SdkContext,
    seconds: float = 5.0,
    voltage: Optional[int] = None,
    power_on: bool = False,
    name: str = "measure",
    csv_path: Optional[str] = None,
    csv_period: float = 0.001,
    include_logic: bool = False,
    ppk2_path: Optional[str] = None,
    raw_path: Optional[str] = None,
    port: Optional[str] = None,
    json_output: bool = False,
    agent_url: Optional[str] = None,
    platform: Optional[str] = None,
    testbed_id: Optional[str] = None,
    ttl: int = DEFAULT_TTL,
    accept_firmware_change: bool = False,
    allow_remote_debug: bool = False,
) -> None:
    _validate_mode(
        agent_url,
        port=port,
        platform=platform,
        testbed_id=testbed_id,
        ttl=ttl,
        accept_firmware_change=accept_firmware_change,
        allow_remote_debug=allow_remote_debug,
    )
    if include_logic and not csv_path:
        raise UsageError("--include-logic requires --csv")
    if agent_url:
        payload = ppk_impl.RemotePpkBackend().measure(
            agent_url,
            platform=platform,
            testbed_id=testbed_id,
            seconds=seconds,
            voltage_mv=voltage,
            power_on=power_on,
            name=name,
            csv_path=csv_path,
            csv_period=csv_period,
            include_logic=include_logic,
            ppk2_path=ppk2_path,
            raw_path=raw_path,
            ttl=ttl,
            accept_firmware_change=accept_firmware_change,
            allow_remote=allow_remote_debug,
            warn=_warn,
        )
    else:
        payload = ppk_impl.LocalPpkBackend().measure(
            seconds=seconds,
            port=port or "auto",
            voltage_mv=voltage,
            power_on=power_on,
            name=name,
            csv_path=csv_path,
            csv_period=csv_period,
            include_logic=include_logic,
            ppk2_path=ppk2_path,
            raw_path=raw_path,
        )
    if json_output:
        _print_json(payload)
    else:
        click.echo(ppk_impl.format_measure(payload))


@_guard
def convert_callback(
    _sdk_ctx: SdkContext,
    csv_path: str,
    out_path: str,
    json_output: bool = False,
) -> None:
    payload = ppk_impl.convert_csv(csv_path, out_path)
    if json_output:
        _print_json(payload)
    else:
        click.echo(f"converted {csv_path} -> {out_path}")


# -- registration ------------------------------------------------------------

_PORT_OPTION = {
    "names": ["--port"],
    "help": "Local only: PPK2 serial port, or 'auto' (default).",
    "type": str,
    "default": None,
}
_JSON_OPTION = {
    "names": ["--json", "json_output"],
    "help": "Emit machine-readable JSON.",
    "is_flag": True,
    "default": False,
}
_AGENT_URL_OPTION = {
    "names": ["--agent-url"],
    "help": "Base URL of a Lab Agent (shares debug leases with `sdk.py debug`).",
    "type": str,
    "default": None,
}
_PLATFORM_OPTION = {
    "names": ["-p", "--platform"],
    "help": "Remote only: choose a free testbed on this platform.",
    "type": str,
    "default": None,
}
_TESTBED_ID_OPTION = {
    "names": ["--testbed-id"],
    "help": "Remote only: choose this exact testbed id.",
    "type": str,
    "default": None,
}
_TTL_OPTION = {
    "names": ["--ttl"],
    "help": f"Remote only: debug lease TTL in seconds (default {DEFAULT_TTL}).",
    "type": int,
    "default": DEFAULT_TTL,
}
_ACCEPT_PROGRAM_OPTION = {
    "names": ["--accept-firmware-change"],
    "help": "Remote only: accept a firmware change on the leased board.",
    "is_flag": True,
    "default": False,
}
_ALLOW_REMOTE_OPTION = {
    "names": ["--allow-remote-debug"],
    "help": "Remote only: permit a non-loopback --agent-url.",
    "is_flag": True,
    "default": False,
}
_VOLTAGE_OPTION = {
    "names": ["--voltage"],
    "help": "Source voltage in mV (800-5000).",
    "type": int,
    "default": None,
}

_LEASE_OPTIONS = [
    _PORT_OPTION,
    _JSON_OPTION,
    _AGENT_URL_OPTION,
    _PLATFORM_OPTION,
    _TESTBED_ID_OPTION,
    _TTL_OPTION,
    _ACCEPT_PROGRAM_OPTION,
    _ALLOW_REMOTE_OPTION,
]


def register(registry: CommandRegistry) -> None:
    registry.group(
        path="ppk",
        help="Nordic PPK2 supply control and current measurement (local or --agent-url).",
    )

    registry.command(
        path="ppk/info",
        callback=info_callback,
        help="Report PPK2 ports and capabilities (takes no lease remotely).",
        options=[
            _PORT_OPTION,
            _JSON_OPTION,
            _AGENT_URL_OPTION,
            _PLATFORM_OPTION,
            _TESTBED_ID_OPTION,
            _ALLOW_REMOTE_OPTION,
        ],
    )

    registry.command(
        path="ppk/status",
        callback=status_callback,
        help="Show current PPK2 power state and voltage.",
        options=_LEASE_OPTIONS,
    )

    registry.command(
        path="ppk/on",
        callback=on_callback,
        help="Turn PPK2 DUT power on (leaves power on when exiting locally).",
        options=[_VOLTAGE_OPTION] + _LEASE_OPTIONS,
    )

    registry.command(
        path="ppk/off",
        callback=off_callback,
        help="Turn PPK2 DUT power off.",
        options=_LEASE_OPTIONS,
    )

    registry.command(
        path="ppk/voltage",
        callback=voltage_callback,
        help="Set the PPK2 source voltage (800-5000 mV).",
        arguments=[{"names": ["mv"], "type": int, "required": True}],
        options=_LEASE_OPTIONS,
    )

    registry.command(
        path="ppk/cycle",
        callback=cycle_callback,
        help="Power-cycle the DUT via PPK2.",
        options=[
            {
                "names": ["--off", "off_s"],
                "help": "Time to stay powered off in seconds (default 1.0, max 30).",
                "type": float,
                "default": 1.0,
            },
            _VOLTAGE_OPTION,
        ]
        + _LEASE_OPTIONS,
    )

    registry.command(
        path="ppk/measure",
        callback=measure_callback,
        help="Capture current samples and print summary statistics.",
        options=[
            {
                "names": ["--seconds"],
                "help": "Capture duration in seconds (default 5.0).",
                "type": float,
                "default": 5.0,
            },
            _VOLTAGE_OPTION,
            {
                "names": ["--power-on"],
                "help": "Turn power on before starting the capture.",
                "is_flag": True,
                "default": False,
            },
            {
                "names": ["--name"],
                "help": "Label recorded in the summary.",
                "type": str,
                "default": "measure",
            },
            {
                "names": ["--csv", "csv_path"],
                "help": "Export averaged current CSV (time_s,current_ua[,D0..D7]).",
                "type": str,
                "default": None,
            },
            {
                "names": ["--csv-period"],
                "help": "CSV averaging window in seconds (default 0.001).",
                "type": float,
                "default": 0.001,
            },
            {
                "names": ["--include-logic"],
                "help": "Include D0..D7 columns in --csv output.",
                "is_flag": True,
                "default": False,
            },
            {
                "names": ["--ppk2", "ppk2_path"],
                "help": "Export a Nordic Power Profiler .ppk2 session archive.",
                "type": str,
                "default": None,
            },
            {
                "names": ["--raw", "raw_path"],
                "help": "Export raw little-endian float32 current samples (uA).",
                "type": str,
                "default": None,
            },
        ]
        + _LEASE_OPTIONS,
    )

    registry.command(
        path="ppk/convert",
        callback=convert_callback,
        help="Convert a time_s,current_ua[,D0..D7] CSV file to .ppk2 offline.",
        arguments=[
            {
                "names": ["csv_path"],
                "type": click.Path(exists=True, dir_okay=False),
                "required": True,
            },
            {"names": ["out_path"], "type": str, "required": True},
        ],
        options=[_JSON_OPTION],
    )
