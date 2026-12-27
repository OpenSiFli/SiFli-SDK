# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""``sdk.py la`` -- logic-analyzer capture, decode, analysis, and export.

Two execution modes share one command surface:

* **local** (default) runs ``sigrok-cli`` directly through
  :class:`lab.instruments.logic_analyzer.sigrok.SigrokBackend` and
  :class:`lab.instruments.logic_analyzer.service.LogicAnalyzerService`;
* **remote** (``--agent-url``) drives a Lab Agent's logic analyzer under the
  same debug lease as ``sdk.py debug``.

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
from typing import Tuple

import click

# `sdk.py` puts tools/sdk_py_actions on sys.path; sibling packages live in tools/.
_TOOLS_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

from sdk_py_actions.cli.context import SdkContext  # noqa: E402
from sdk_py_actions.cli.registry import CommandRegistry  # noqa: E402
from sdk_py_actions.errors import FatalError  # noqa: E402
from sdk_py_actions.errors import UsageError  # noqa: E402
from sdk_py_actions.instruments import la as la_impl  # noqa: E402
from sdk_py_actions.instruments.errors import InstrumentCliError  # noqa: E402
from sdk_py_actions.instruments.remote import DEFAULT_TTL  # noqa: E402
from sdk_py_actions.instruments.remote import check_remote_local_options  # noqa: E402

EXTENSION_ID = "la"
EXTENSION_VERSION = "0.1.0"
EXTENSION_API_VERSION = 2
MIN_SDK_VERSION = None


def _print_json(payload: object) -> None:
    click.echo(json.dumps(payload, indent=2))


def _warn(message: str) -> None:
    click.echo(message, err=True)


def _guard(callback: Callable[..., Any]) -> Callable[..., Any]:
    """Translate analyzer, debug, and Lab Agent errors into exit code 2."""

    @functools.wraps(callback)
    def wrapper(*args: Any, **kwargs: Any) -> Any:
        try:
            return callback(*args, **kwargs)
        except (UsageError, FatalError, click.ClickException):
            raise
        except Exception as exc:  # noqa: BLE001 - filtered by exception family below
            from lab.agent.errors import LabAgentError as AgentSideError
            from lab.instruments.logic_analyzer.analysis import LaAnalysisError
            from lab.runner.errors import SdkTestError
            from sdk_py_actions.debug.errors import DebugError

            if isinstance(
                exc,
                (
                    InstrumentCliError,
                    DebugError,
                    SdkTestError,
                    AgentSideError,
                    LaAnalysisError,
                ),
            ):
                raise FatalError(str(exc), exit_code=2) from exc
            raise

    return wrapper


def _validate_mode(
    agent_url: Optional[str],
    *,
    driver: Optional[str] = None,
    conn: Optional[str] = None,
    sigrok_cli: Optional[str] = None,
    firmware_dir: Optional[str] = None,
    allow_kingstvis: bool = False,
    platform: Optional[str] = None,
    testbed_id: Optional[str] = None,
    ttl: int = DEFAULT_TTL,
    accept_firmware_change: bool = False,
    allow_remote_debug: bool = False,
) -> None:
    check_remote_local_options(
        agent_url,
        local_flags={
            "--driver": driver,
            "--conn": conn,
            "--sigrok-cli": sigrok_cli,
            "--firmware-dir": firmware_dir,
            "--allow-kingstvis": allow_kingstvis,
        },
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
    driver: Optional[str] = None,
    conn: Optional[str] = None,
    sigrok_cli: Optional[str] = None,
    firmware_dir: Optional[str] = None,
    allow_kingstvis: bool = False,
    json_output: bool = False,
    agent_url: Optional[str] = None,
    platform: Optional[str] = None,
    testbed_id: Optional[str] = None,
    allow_remote_debug: bool = False,
) -> None:
    _validate_mode(
        agent_url,
        driver=driver,
        conn=conn,
        sigrok_cli=sigrok_cli,
        firmware_dir=firmware_dir,
        allow_kingstvis=allow_kingstvis,
        platform=platform,
        testbed_id=testbed_id,
        allow_remote_debug=allow_remote_debug,
    )
    if agent_url:
        payload = la_impl.RemoteLaBackend().info(
            agent_url,
            platform=platform,
            testbed_id=testbed_id,
            allow_remote=allow_remote_debug,
        )
    else:
        payload = la_impl.LocalLaBackend().info(
            driver=driver or la_impl.DEFAULT_DRIVER,
            conn=conn,
            sigrok_cli=sigrok_cli,
            firmware_dir=firmware_dir,
            allow_kingstvis=allow_kingstvis,
        )
    if json_output:
        _print_json(payload)
    else:
        click.echo(la_impl.format_info(payload))


@_guard
def capture_callback(
    _sdk_ctx: SdkContext,
    channels: Tuple[str, ...] = (),
    rate: str = "48M",
    time_s: Optional[float] = None,
    samples: Optional[int] = None,
    triggers: Tuple[str, ...] = (),
    decoders: Tuple[str, ...] = (),
    timeout: Optional[float] = None,
    analyze: bool = False,
    kvdat_path: Optional[str] = None,
    sr_path: Optional[str] = None,
    npz_path: Optional[str] = None,
    vcd_path: Optional[str] = None,
    names: Tuple[str, ...] = (),
    driver: Optional[str] = None,
    conn: Optional[str] = None,
    sigrok_cli: Optional[str] = None,
    firmware_dir: Optional[str] = None,
    allow_kingstvis: bool = False,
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
        driver=driver,
        conn=conn,
        sigrok_cli=sigrok_cli,
        firmware_dir=firmware_dir,
        allow_kingstvis=allow_kingstvis,
        platform=platform,
        testbed_id=testbed_id,
        ttl=ttl,
        accept_firmware_change=accept_firmware_change,
        allow_remote_debug=allow_remote_debug,
    )
    parsed_channels = la_impl.parse_channels(channels)
    if not parsed_channels:
        raise UsageError("--channels is required (e.g. --channels CH0,CH1)")
    parsed_rate = la_impl.parse_rate(rate)
    parsed_triggers = la_impl.parse_triggers(triggers)
    parsed_decoders = la_impl.parse_decoders(decoders)
    parsed_names = la_impl.parse_names(names)
    if agent_url:
        payload = la_impl.RemoteLaBackend().capture(
            agent_url,
            platform=platform,
            testbed_id=testbed_id,
            channels=parsed_channels,
            samplerate=parsed_rate,
            time_s=time_s,
            samples=samples,
            triggers=parsed_triggers,
            decode=parsed_decoders,
            timeout=timeout,
            analyze=analyze,
            kvdat_path=kvdat_path,
            sr_path=sr_path,
            npz_path=npz_path,
            vcd_path=vcd_path,
            names=parsed_names,
            ttl=ttl,
            accept_firmware_change=accept_firmware_change,
            allow_remote=allow_remote_debug,
            warn=_warn,
        )
    else:
        payload = la_impl.LocalLaBackend().capture(
            channels=parsed_channels,
            samplerate=parsed_rate,
            time_s=time_s,
            samples=samples,
            triggers=parsed_triggers,
            decode=parsed_decoders,
            timeout=timeout,
            analyze=analyze,
            kvdat_path=kvdat_path,
            sr_path=sr_path,
            npz_path=npz_path,
            vcd_path=vcd_path,
            names=parsed_names,
            driver=driver or la_impl.DEFAULT_DRIVER,
            conn=conn,
            sigrok_cli=sigrok_cli,
            firmware_dir=firmware_dir,
            allow_kingstvis=allow_kingstvis,
        )
    if json_output:
        _print_json(payload)
    else:
        click.echo(la_impl.format_capture(payload))
    details = payload.get("details")
    decode_error = details.get("decode_error") if isinstance(details, dict) else None
    if decode_error:
        raise InstrumentCliError(f"protocol decode failed: {decode_error}")


@_guard
def analyze_callback(
    _sdk_ctx: SdkContext,
    npz_path: str,
    channels: Tuple[str, ...] = (),
    kvdat_path: Optional[str] = None,
    sr_path: Optional[str] = None,
    names: Tuple[str, ...] = (),
    json_output: bool = False,
) -> None:
    parsed_channels = la_impl.parse_channels(channels) if channels else None
    parsed_names = la_impl.parse_names(names)
    payload = la_impl.analyze_npz_file(
        npz_path,
        channels=parsed_channels,
        kvdat_path=kvdat_path,
        sr_path=sr_path,
        names=parsed_names,
    )
    if json_output:
        _print_json(payload)
    else:
        click.echo(la_impl.format_analysis(payload))
        for kind, path in (payload.get("exported") or {}).items():
            click.echo(f"saved {kind:<5}: {path}")


# -- registration ------------------------------------------------------------

_DRIVER_OPTION = {
    "names": ["--driver"],
    "help": f"Local only: sigrok driver id (default {la_impl.DEFAULT_DRIVER}).",
    "type": str,
    "default": None,
}
_CONN_OPTION = {
    "names": ["--conn"],
    "help": "Local only: sigrok conn selector (e.g. 2.5).",
    "type": str,
    "default": None,
}
_SIGROK_OPTION = {
    "names": ["--sigrok-cli"],
    "help": "Local only: path to sigrok-cli executable.",
    "type": str,
    "default": None,
}
_FIRMWARE_OPTION = {
    "names": ["--firmware-dir"],
    "help": "Local only: directory containing sigrok/KingstVIS firmware files.",
    "type": str,
    "default": None,
}
_ALLOW_KINGSTVIS_OPTION = {
    "names": ["--allow-kingstvis"],
    "help": "Local only: proceed even if KingstVIS is running.",
    "is_flag": True,
    "default": False,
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
_NAME_OPTION = {
    "names": ["--name", "names"],
    "help": "Label override as CH0=SIGNAL (repeatable).",
    "type": str,
    "multiple": True,
    "default": (),
}
_KVDAT_OPTION = {
    "names": ["--kvdat", "kvdat_path"],
    "help": "Export a Kingst VIS .kvdat file.",
    "type": str,
    "default": None,
}
_SR_OPTION = {
    "names": ["--sr", "sr_path"],
    "help": "Export a PulseView/sigrok .sr archive.",
    "type": str,
    "default": None,
}


def register(registry: CommandRegistry) -> None:
    registry.group(
        path="la",
        help="Logic-analyzer capture, decode, analysis, and export (local or --agent-url).",
    )

    registry.command(
        path="la/info",
        callback=info_callback,
        help="Scan logic-analyzer devices and capabilities (takes no lease remotely).",
        options=[
            _DRIVER_OPTION,
            _CONN_OPTION,
            _SIGROK_OPTION,
            _FIRMWARE_OPTION,
            _ALLOW_KINGSTVIS_OPTION,
            _JSON_OPTION,
            _AGENT_URL_OPTION,
            _PLATFORM_OPTION,
            _TESTBED_ID_OPTION,
            _ALLOW_REMOTE_OPTION,
        ],
    )

    registry.command(
        path="la/capture",
        callback=capture_callback,
        help="Arm a capture, optionally decode/analyze, and export files.",
        options=[
            {
                "names": ["--channels"],
                "help": "Channels to capture, e.g. CH0,CH1 (repeatable).",
                "type": str,
                "multiple": True,
                "default": (),
            },
            {
                "names": ["--rate"],
                "help": "Sample rate (e.g. 48M, 1MHz, 500k, 1000000; default 48M).",
                "type": str,
                "default": "48M",
            },
            {
                "names": ["--time", "time_s"],
                "help": "Capture duration in seconds (exclusive with --samples).",
                "type": float,
                "default": None,
            },
            {
                "names": ["--samples"],
                "help": "Number of samples to capture (exclusive with --time).",
                "type": int,
                "default": None,
            },
            {
                "names": ["--trigger", "triggers"],
                "help": "Trigger spec CH=rising|falling|low|high (repeatable).",
                "type": str,
                "multiple": True,
                "default": (),
            },
            {
                "names": ["--decode", "decoders"],
                "help": "Protocol decoder, e.g. uart or uart:rx=CH0,baudrate=115200 (repeatable).",
                "type": str,
                "multiple": True,
                "default": (),
            },
            {
                "names": ["--timeout"],
                "help": "Wait timeout in seconds.",
                "type": float,
                "default": None,
            },
            {
                "names": ["--analyze"],
                "help": "Compute edge, frequency, period, and duty-cycle metrics.",
                "is_flag": True,
                "default": False,
            },
            _KVDAT_OPTION,
            _SR_OPTION,
            {
                "names": ["--npz", "npz_path"],
                "help": "Save the derived capture.npz archive.",
                "type": str,
                "default": None,
            },
            {
                "names": ["--vcd", "vcd_path"],
                "help": "Save the raw VCD file.",
                "type": str,
                "default": None,
            },
            _NAME_OPTION,
            _DRIVER_OPTION,
            _CONN_OPTION,
            _SIGROK_OPTION,
            _FIRMWARE_OPTION,
            _ALLOW_KINGSTVIS_OPTION,
            _JSON_OPTION,
            _AGENT_URL_OPTION,
            _PLATFORM_OPTION,
            _TESTBED_ID_OPTION,
            _TTL_OPTION,
            _ACCEPT_PROGRAM_OPTION,
            _ALLOW_REMOTE_OPTION,
        ],
    )

    registry.command(
        path="la/analyze",
        callback=analyze_callback,
        help="Analyze a capture.npz archive offline (no numpy required).",
        arguments=[
            {
                "names": ["npz_path"],
                "type": click.Path(exists=True, dir_okay=False),
                "required": True,
            }
        ],
        options=[
            {
                "names": ["--channel", "channels"],
                "help": "Channel(s) to analyze (repeatable or comma-separated).",
                "type": str,
                "multiple": True,
                "default": (),
            },
            _KVDAT_OPTION,
            _SR_OPTION,
            _NAME_OPTION,
            _JSON_OPTION,
        ],
    )
