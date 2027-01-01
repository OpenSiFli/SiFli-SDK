# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""``sdk.py ppk`` -- control a Nordic PPK2 supply, sessions, and offline analysis.

Two live execution modes share one command surface:

* **local** (default) drives a PPK2 attached to this machine via a persistent
  local session daemon (``session open`` / implicit ``ppk on``) or direct handle;
* **remote** (``--agent-url``) drives a Lab Agent's PPK2 under the same debug
  lease as ``sdk.py debug``.

Keep hardware, ``numpy``, and ``PIL`` imports inside command callbacks so
loading this extension never breaks ``sdk.py`` in a minimal environment.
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
from sdk_py_actions.instruments import ppk as ppk_impl  # noqa: E402
from sdk_py_actions.instruments.errors import InstrumentCliError  # noqa: E402
from sdk_py_actions.instruments.remote import DEFAULT_TTL  # noqa: E402
from sdk_py_actions.instruments.remote import check_remote_local_options  # noqa: E402

EXTENSION_ID = "ppk"
EXTENSION_VERSION = "0.2.0"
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
            from lab.instruments.ppk2.errors import Ppk2Error
            from lab.runner.errors import SdkTestError
            from sdk_py_actions.debug.errors import DebugError

            if isinstance(
                exc,
                (InstrumentCliError, DebugError, SdkTestError, AgentSideError, Ppk2Error),
            ):
                raise FatalError(ppk_impl.redact_tokens(str(exc)), exit_code=2) from exc
            raise

    return wrapper


def _validate_mode(
    agent_url: Optional[str],
    *,
    port: Optional[str] = None,
    session: Optional[str] = None,
    close_session: bool = False,
    platform: Optional[str] = None,
    testbed_id: Optional[str] = None,
    ttl: int = DEFAULT_TTL,
    accept_firmware_change: bool = False,
    allow_remote_debug: bool = False,
) -> None:
    check_remote_local_options(
        agent_url,
        local_flags={
            "--port": port,
            "--session": session,
            "--close": close_session or None,
        },
        remote_flags={
            "--platform": platform,
            "--testbed-id": testbed_id,
            "--ttl": ttl != DEFAULT_TTL,
            "--accept-firmware-change": accept_firmware_change,
            "--allow-remote-debug": allow_remote_debug,
        },
    )


# -- callbacks: session ------------------------------------------------------


@_guard
def session_open_callback(
    _sdk_ctx: SdkContext,
    port: Optional[str] = None,
    voltage: Optional[int] = None,
    power_on: bool = False,
    on_exit: str = "power-off",
    idle_timeout: float = ppk_impl.DEFAULT_IDLE_TIMEOUT_S,
    name: str = "default",
    json_output: bool = False,
) -> None:
    payload = ppk_impl.LocalPpkBackend().session_open(
        port=port or "auto",
        voltage_mv=voltage,
        power_on=power_on,
        on_exit=on_exit,
        idle_timeout_s=idle_timeout,
        label=name,
    )
    if json_output:
        _print_json(payload)
    else:
        click.echo(ppk_impl.format_status(payload))


@_guard
def session_list_callback(_sdk_ctx: SdkContext, json_output: bool = False) -> None:
    payload = ppk_impl.LocalPpkBackend().session_list()
    if json_output:
        _print_json(payload)
    else:
        click.echo(ppk_impl.format_session_list(payload))


@_guard
def session_status_callback(
    _sdk_ctx: SdkContext,
    session: Optional[str] = None,
    json_output: bool = False,
) -> None:
    payload = ppk_impl.LocalPpkBackend().session_status(session_id=session)
    if json_output:
        _print_json(payload)
    else:
        click.echo(ppk_impl.format_status(payload))


@_guard
def session_close_callback(
    _sdk_ctx: SdkContext,
    session: Optional[str] = None,
    power_off: bool = False,
    keep_power: bool = False,
    json_output: bool = False,
) -> None:
    if power_off and keep_power:
        raise UsageError("give --power-off or --keep-power, not both")
    override: Optional[bool] = True if power_off else (False if keep_power else None)
    payload = ppk_impl.LocalPpkBackend().session_close(
        session_id=session, power_off=override
    )
    if json_output:
        _print_json(payload)
    else:
        click.echo(
            f"closed session {payload['session_id']} "
            f"(powered={ppk_impl._format_powered(payload.get('powered'))})"
        )


# -- callbacks: discovery & supply ------------------------------------------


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
    session: Optional[str] = None,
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
        session=session,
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
        payload = ppk_impl.LocalPpkBackend().status(
            port=port or "auto", session_id=session
        )
    if json_output:
        _print_json(payload)
    else:
        click.echo(ppk_impl.format_status(payload))


@_guard
def on_callback(
    _sdk_ctx: SdkContext,
    voltage: Optional[int] = None,
    port: Optional[str] = None,
    session: Optional[str] = None,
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
        session=session,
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
            port=port or "auto", voltage_mv=voltage, session_id=session
        )
    if json_output:
        _print_json(payload)
    else:
        mv = payload.get("voltage_mv")
        suffix = f" at {mv} mV" if mv is not None else ""
        sess_note = f" (session {payload['session_id']})" if payload.get("session_id") else ""
        click.echo(f"PPK2 power on{suffix}{sess_note}")


@_guard
def off_callback(
    _sdk_ctx: SdkContext,
    port: Optional[str] = None,
    session: Optional[str] = None,
    close_session: bool = False,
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
        session=session,
        close_session=close_session,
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
        payload = ppk_impl.LocalPpkBackend().power_off(
            port=port or "auto", session_id=session, close_session=close_session
        )
    if json_output:
        _print_json(payload)
    else:
        click.echo("PPK2 power off")


@_guard
def voltage_callback(
    _sdk_ctx: SdkContext,
    mv: int,
    port: Optional[str] = None,
    session: Optional[str] = None,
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
        session=session,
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
        payload = ppk_impl.LocalPpkBackend().set_voltage(
            mv, port=port or "auto", session_id=session
        )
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
    session: Optional[str] = None,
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
        session=session,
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
            off_s=off_s, voltage_mv=voltage, port=port or "auto", session_id=session
        )
    if json_output:
        _print_json(payload)
    else:
        click.echo(f"PPK2 power cycled (off {off_s:g} s)")


# -- callbacks: probe, measure, start/mark/stop ------------------------------


@_guard
def probe_callback(
    _sdk_ctx: SdkContext,
    seconds: float = 3.0,
    min_ua: Optional[float] = None,
    max_ua: Optional[float] = None,
    threshold_ua: float = 100.0,
    merge_gap_ms: float = 1.0,
    expect_pulses: Optional[int] = None,
    strict: bool = False,
    port: Optional[str] = None,
    session: Optional[str] = None,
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
        session=session,
        platform=platform,
        testbed_id=testbed_id,
        ttl=ttl,
        accept_firmware_change=accept_firmware_change,
        allow_remote_debug=allow_remote_debug,
    )
    if agent_url:
        payload = ppk_impl.RemotePpkBackend().probe(
            agent_url,
            platform=platform,
            testbed_id=testbed_id,
            seconds=seconds,
            threshold_ua=threshold_ua,
            merge_gap_ms=merge_gap_ms,
            min_ua=min_ua,
            max_ua=max_ua,
            expect_pulses=expect_pulses,
            ttl=ttl,
            accept_firmware_change=accept_firmware_change,
            allow_remote=allow_remote_debug,
            warn=_warn,
        )
    else:
        payload = ppk_impl.LocalPpkBackend().probe(
            seconds=seconds,
            port=port or "auto",
            session_id=session,
            threshold_ua=threshold_ua,
            merge_gap_ms=merge_gap_ms,
            min_ua=min_ua,
            max_ua=max_ua,
            expect_pulses=expect_pulses,
        )
    if json_output:
        _print_json(payload)
    else:
        click.echo(ppk_impl.format_probe(payload))
    if strict and payload.get("verdict") != "ok":
        raise FatalError(f"probe verdict: {payload.get('verdict')}", exit_code=2)


@_guard
def measure_callback(
    _sdk_ctx: SdkContext,
    seconds: float = 5.0,
    voltage: Optional[int] = None,
    power_on: bool = False,
    name: str = "measure",
    settle_s: float = 0.0,
    skip_first_s: float = 0.0,
    save_dir: Optional[str] = None,
    formats: Optional[str] = None,
    raw_flag: bool = False,
    csv_path: Optional[str] = None,
    csv_period: float = 0.001,
    include_logic: bool = False,
    ppk2_path: Optional[str] = None,
    raw_path: Optional[str] = None,
    trigger_current_ua: Optional[float] = None,
    trigger_digital: Optional[str] = None,
    edge: str = "rising",
    trigger_hysteresis_ua: float = 0.0,
    pre_trigger_ms: float = 5.0,
    post_trigger_ms: float = 20.0,
    trigger_timeout: float = 10.0,
    repeat: int = 1,
    meta_kv: Tuple[str, ...] = (),
    port: Optional[str] = None,
    session: Optional[str] = None,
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
        session=session,
        platform=platform,
        testbed_id=testbed_id,
        ttl=ttl,
        accept_firmware_change=accept_firmware_change,
        allow_remote_debug=allow_remote_debug,
    )
    if save_dir and (csv_path or ppk2_path or raw_path):
        raise UsageError("--save cannot be combined with --csv, --ppk2, or --raw")
    if (formats is not None or raw_flag) and not save_dir:
        raise UsageError("--formats and --raw-export require --save")
    if include_logic and not csv_path and not save_dir:
        raise UsageError("--include-logic requires --csv or --save")
    parsed_formats = ppk_impl.parse_formats(formats, raw_flag=raw_flag)
    parsed_meta = ppk_impl.parse_kv_pairs(meta_kv, "--meta-kv")
    trigger_cfg = ppk_impl.build_trigger_config(
        trigger_current_ua=trigger_current_ua,
        trigger_digital=trigger_digital,
        edge=edge,
        hysteresis_ua=trigger_hysteresis_ua,
        pre_trigger_ms=pre_trigger_ms,
        post_trigger_ms=post_trigger_ms,
        timeout_s=trigger_timeout,
        repeat=repeat,
    )
    if agent_url:
        payload = ppk_impl.RemotePpkBackend().measure(
            agent_url,
            platform=platform,
            testbed_id=testbed_id,
            seconds=seconds,
            voltage_mv=voltage,
            power_on=power_on,
            name=name,
            settle_s=settle_s,
            skip_first_s=skip_first_s,
            save_dir=save_dir,
            formats=parsed_formats,
            csv_path=csv_path,
            csv_period=csv_period,
            include_logic=include_logic,
            ppk2_path=ppk2_path,
            raw_path=raw_path,
            trigger_config=trigger_cfg,
            meta_kv=parsed_meta,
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
            settle_s=settle_s,
            skip_first_s=skip_first_s,
            save_dir=save_dir,
            formats=parsed_formats,
            csv_path=csv_path,
            csv_period=csv_period,
            include_logic=include_logic,
            ppk2_path=ppk2_path,
            raw_path=raw_path,
            trigger_config=trigger_cfg,
            meta_kv=parsed_meta,
            session_id=session,
        )
    if json_output:
        _print_json(payload)
    else:
        click.echo(ppk_impl.format_measure(payload))


@_guard
def start_callback(
    _sdk_ctx: SdkContext,
    name: str = "measure",
    max_seconds: Optional[float] = None,
    session: Optional[str] = None,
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
        session=session,
        platform=platform,
        testbed_id=testbed_id,
        ttl=ttl,
        accept_firmware_change=accept_firmware_change,
        allow_remote_debug=allow_remote_debug,
    )
    if agent_url:
        payload = ppk_impl.RemotePpkBackend().start(
            agent_url,
            platform=platform,
            testbed_id=testbed_id,
            name=name,
            max_seconds=max_seconds,
            ttl=ttl,
            accept_firmware_change=accept_firmware_change,
            allow_remote=allow_remote_debug,
            warn=_warn,
        )
    else:
        local_max = (
            max_seconds
            if max_seconds is not None
            else ppk_impl.DEFAULT_MAX_RECORD_S
        )
        payload = ppk_impl.LocalPpkBackend().start(
            name=name, max_seconds=local_max, session_id=session
        )
    if json_output:
        _print_json(payload)
    else:
        click.echo(f"PPK2 recording started: {payload['name']} (max {payload['max_seconds']:g} s)")


@_guard
def mark_callback(
    _sdk_ctx: SdkContext,
    name: str,
    note: Optional[str] = None,
    session: Optional[str] = None,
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
        session=session,
        platform=platform,
        testbed_id=testbed_id,
        ttl=ttl,
        accept_firmware_change=accept_firmware_change,
        allow_remote_debug=allow_remote_debug,
    )
    if agent_url:
        payload = ppk_impl.RemotePpkBackend().mark(
            agent_url,
            platform=platform,
            testbed_id=testbed_id,
            name=name,
            note=note,
            ttl=ttl,
            accept_firmware_change=accept_firmware_change,
            allow_remote=allow_remote_debug,
            warn=_warn,
        )
    else:
        payload = ppk_impl.LocalPpkBackend().mark(
            name=name, note=note, session_id=session
        )
    if json_output:
        _print_json(payload)
    else:
        click.echo(f"mark '{payload['name']}' @ {payload['time_s']:.3f} s")


@_guard
def stop_callback(
    _sdk_ctx: SdkContext,
    save_dir: Optional[str] = None,
    formats: Optional[str] = None,
    raw_flag: bool = False,
    csv_period: float = 0.001,
    include_logic: bool = False,
    meta_kv: Tuple[str, ...] = (),
    session: Optional[str] = None,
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
        session=session,
        platform=platform,
        testbed_id=testbed_id,
        ttl=ttl,
        accept_firmware_change=accept_firmware_change,
        allow_remote_debug=allow_remote_debug,
    )
    if (formats is not None or raw_flag) and not save_dir:
        raise UsageError("--formats and --raw require --save")
    parsed_formats = ppk_impl.parse_formats(formats, raw_flag=raw_flag)
    parsed_meta = ppk_impl.parse_kv_pairs(meta_kv, "--meta-kv")
    if agent_url:
        payload = ppk_impl.RemotePpkBackend().stop(
            agent_url,
            platform=platform,
            testbed_id=testbed_id,
            save_dir=save_dir,
            formats=parsed_formats,
            csv_period=csv_period,
            include_logic=include_logic,
            meta_kv=parsed_meta,
            ttl=ttl,
            accept_firmware_change=accept_firmware_change,
            allow_remote=allow_remote_debug,
            warn=_warn,
        )
    else:
        payload = ppk_impl.LocalPpkBackend().stop(
            save_dir=save_dir,
            formats=parsed_formats,
            csv_period=csv_period,
            include_logic=include_logic,
            meta_kv=parsed_meta,
            session_id=session,
        )
    if json_output:
        _print_json(payload)
    else:
        click.echo(ppk_impl.format_measure(payload))


# -- callbacks: offline ------------------------------------------------------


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


@_guard
def analyze_callback(
    _sdk_ctx: SdkContext,
    trace_path: str,
    from_s: Optional[float] = None,
    to_s: Optional[float] = None,
    voltage: Optional[int] = None,
    ref_voltage: Optional[int] = None,
    sample_rate: Optional[int] = None,
    dtype: str = "f32",
    unit: str = "ua",
    meta_path: Optional[str] = None,
    events: bool = False,
    threshold_ua: float = 100.0,
    low_threshold_ua: Optional[float] = None,
    merge_gap_ms: float = 1.0,
    min_width_ms: float = 0.0,
    adaptive_offset_ua: Optional[float] = None,
    events_csv: Optional[str] = None,
    detect_spikes: bool = False,
    spike_threshold_ma: float = 100.0,
    filter_spikes: bool = False,
    label_channel: Tuple[str, ...] = (),
    json_output: bool = False,
) -> None:
    ch_labels = ppk_impl.parse_kv_pairs(label_channel, "--label-channel")
    payload = ppk_impl.analyze_file(
        trace_path,
        from_s=from_s,
        to_s=to_s,
        voltage_mv=voltage,
        ref_voltage_mv=ref_voltage,
        sample_rate_hz=sample_rate,
        dtype=dtype,
        unit=unit,
        meta_path=meta_path,
        detect_events=events,
        threshold_ua=threshold_ua,
        low_threshold_ua=low_threshold_ua,
        merge_gap_ms=merge_gap_ms,
        min_width_ms=min_width_ms,
        adaptive_offset_ua=adaptive_offset_ua,
        events_csv=events_csv,
        detect_spikes=detect_spikes,
        spike_threshold_ma=spike_threshold_ma,
        filter_spikes=filter_spikes,
        channel_labels=ch_labels or None,
    )
    if json_output:
        _print_json(payload)
    else:
        click.echo(ppk_impl.format_analyze(payload))


@_guard
def plot_callback(
    _sdk_ctx: SdkContext,
    trace_path: str,
    output_path: Optional[str] = None,
    bundle_dir: Optional[str] = None,
    from_s: Optional[float] = None,
    to_s: Optional[float] = None,
    voltage: Optional[int] = None,
    sample_rate: Optional[int] = None,
    dtype: str = "f32",
    unit: str = "ua",
    meta_path: Optional[str] = None,
    events: bool = False,
    threshold_ua: float = 100.0,
    merge_gap_ms: float = 1.0,
    yscale: str = "linear",
    digital: Optional[str] = None,
    width: int = 1400,
    height: int = 600,
    json_output: bool = False,
) -> None:
    channels = ppk_impl.parse_digital_list(digital)
    payload = ppk_impl.plot_file(
        trace_path,
        output_path=output_path,
        bundle_dir=bundle_dir,
        from_s=from_s,
        to_s=to_s,
        voltage_mv=voltage,
        sample_rate_hz=sample_rate,
        dtype=dtype,
        unit=unit,
        meta_path=meta_path,
        detect_events=events,
        threshold_ua=threshold_ua,
        merge_gap_ms=merge_gap_ms,
        yscale=yscale,
        digital_channels=channels,
        width=width,
        height=height,
    )
    if json_output:
        _print_json(payload)
    else:
        if payload.get("output"):
            click.echo(f"saved png : {payload['output']}")
        if payload.get("bundle"):
            click.echo(f"saved dir : {payload['bundle']['bundle_dir']}")


@_guard
def compare_callback(
    _sdk_ctx: SdkContext,
    files: Tuple[str, ...],
    output_csv: Optional[str] = None,
    ref_voltage: Optional[int] = None,
    json_output: bool = False,
) -> None:
    payload = ppk_impl.compare_files(
        files, output_csv=output_csv, ref_voltage_mv=ref_voltage
    )
    if json_output:
        _print_json(payload)
    else:
        click.echo(ppk_impl.format_compare(payload))


# -- registration ------------------------------------------------------------

_PORT_OPTION = {
    "names": ["--port"],
    "help": "Local only: PPK2 serial port, or 'auto' (default).",
    "type": str,
    "default": None,
}
_SESSION_OPTION = {
    "names": ["--session"],
    "help": "Local only: select a persistent PPK2 session id.",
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
_MEASURE_SAVE_DIR_OPTION = {
    "names": ["--save", "save_dir"],
    "help": "Save <name>.ppk2, <name>.json, and <name>.csv (plus .raw with --raw-export) in DIR.",
    "type": str,
    "default": None,
}
_STOP_SAVE_DIR_OPTION = {
    "names": ["--save", "save_dir"],
    "help": "Save <name>.ppk2, <name>.json, and <name>.csv (plus .raw with --raw) in DIR.",
    "type": str,
    "default": None,
}
_FORMATS_OPTION = {
    "names": ["--formats"],
    "help": "Comma-separated formats for --save (default: ppk2,json,csv).",
    "type": str,
    "default": None,
}
_RAW_FLAG_OPTION = {
    "names": ["--raw-export", "--raw-flag", "raw_flag"],
    "help": "Include <name>.raw (little-endian float32 uA) in --save output.",
    "is_flag": True,
    "default": False,
}
_META_KV_OPTION = {
    "names": ["--meta-kv"],
    "help": "Extra metadata key=value pair stored in exported JSON (repeatable).",
    "type": str,
    "multiple": True,
}

_LEASE_OPTIONS = [
    _PORT_OPTION,
    _SESSION_OPTION,
    _JSON_OPTION,
    _AGENT_URL_OPTION,
    _PLATFORM_OPTION,
    _TESTBED_ID_OPTION,
    _TTL_OPTION,
    _ACCEPT_PROGRAM_OPTION,
    _ALLOW_REMOTE_OPTION,
]

_REMOTE_SESSION_OPTIONS = [
    _SESSION_OPTION,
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
        help="Nordic PPK2 supply control, persistent sessions, capture, and offline analysis.",
    )

    # Local persistent sessions
    registry.group(
        path="ppk/session",
        help="Local only: manage persistent background PPK2 sessions.",
    )
    registry.command(
        path="ppk/session/open",
        callback=session_open_callback,
        help="Open a persistent local PPK2 session daemon.",
        options=[
            _PORT_OPTION,
            _VOLTAGE_OPTION,
            {"names": ["--power-on"], "help": "Turn DUT power on when opening.", "is_flag": True, "default": False},
            {
                "names": ["--on-exit"],
                "help": "Power policy on idle expiry or close (default: power-off).",
                "type": click.Choice(["power-off", "keep"]),
                "default": "power-off",
            },
            {
                "names": ["--idle-timeout"],
                "help": f"Idle timeout in seconds (default {ppk_impl.DEFAULT_IDLE_TIMEOUT_S:g}).",
                "type": float,
                "default": ppk_impl.DEFAULT_IDLE_TIMEOUT_S,
            },
            {"names": ["--name"], "help": "Session label.", "type": str, "default": "default"},
            _JSON_OPTION,
        ],
    )
    registry.command(
        path="ppk/session/list",
        callback=session_list_callback,
        help="List recorded local PPK2 sessions.",
        options=[_JSON_OPTION],
    )
    registry.command(
        path="ppk/session/status",
        callback=session_status_callback,
        help="Query status of the active local PPK2 session.",
        options=[_SESSION_OPTION, _JSON_OPTION],
    )
    registry.command(
        path="ppk/session/close",
        callback=session_close_callback,
        help="Close the active local PPK2 session daemon.",
        options=[
            _SESSION_OPTION,
            {"names": ["--power-off"], "help": "Force power off before exiting.", "is_flag": True, "default": False},
            {"names": ["--keep-power"], "help": "Override on-exit policy to keep power on.", "is_flag": True, "default": False},
            _JSON_OPTION,
        ],
    )

    # Discovery & supply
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
        help="Show current PPK2 power state, voltage, and recording status.",
        options=_LEASE_OPTIONS,
    )
    registry.command(
        path="ppk/on",
        callback=on_callback,
        help="Turn PPK2 DUT power on (starts an implicit local session when idle).",
        options=[_VOLTAGE_OPTION] + _LEASE_OPTIONS,
    )
    registry.command(
        path="ppk/off",
        callback=off_callback,
        help="Turn PPK2 DUT power off (closes implicit local sessions automatically).",
        options=[
            {"names": ["--close", "close_session"], "help": "Local only: also close an explicit session.", "is_flag": True, "default": False}
        ]
        + _LEASE_OPTIONS,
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

    # Probe & captures
    registry.command(
        path="ppk/probe",
        callback=probe_callback,
        help="Run a short load/activity sanity check on the PPK2.",
        options=[
            {"names": ["--seconds"], "help": "Probe duration in seconds (default 3.0).", "type": float, "default": 3.0},
            {"names": ["--min-ua"], "help": "Expected minimum mean current in uA.", "type": float, "default": None},
            {"names": ["--max-ua"], "help": "Expected maximum mean current in uA.", "type": float, "default": None},
            {"names": ["--threshold-ua"], "help": "Pulse threshold in uA (default 100).", "type": float, "default": 100.0},
            {"names": ["--merge-gap-ms"], "help": "Pulse merge gap in ms (default 1.0).", "type": float, "default": 1.0},
            {"names": ["--expect-pulses"], "help": "Minimum expected pulse count.", "type": int, "default": None},
            {"names": ["--strict"], "help": "Exit code 2 if verdict is not ok.", "is_flag": True, "default": False},
        ]
        + _LEASE_OPTIONS,
    )
    registry.command(
        path="ppk/measure",
        callback=measure_callback,
        help="Capture current samples and print summary statistics.",
        options=[
            {"names": ["--seconds"], "help": "Capture duration in seconds (default 5.0).", "type": float, "default": 5.0},
            _VOLTAGE_OPTION,
            {"names": ["--power-on"], "help": "Turn power on before starting the capture.", "is_flag": True, "default": False},
            {"names": ["--name"], "help": "Label and file stem recorded in outputs.", "type": str, "default": "measure"},
            {"names": ["--settle", "settle_s"], "help": "Wait seconds after power-on/voltage before capturing.", "type": float, "default": 0.0},
            {"names": ["--skip-first", "skip_first_s"], "help": "Exclude initial seconds from effective stats (raw file keeps all).", "type": float, "default": 0.0},
            _MEASURE_SAVE_DIR_OPTION,
            _FORMATS_OPTION,
            _RAW_FLAG_OPTION,
            {"names": ["--csv", "csv_path"], "help": "Export averaged current CSV (time_s,current_ua[,D0..D7]).", "type": str, "default": None},
            {"names": ["--csv-period"], "help": "CSV averaging window in seconds (default 0.001).", "type": float, "default": 0.001},
            {"names": ["--include-logic"], "help": "Include D0..D7 columns in CSV output.", "is_flag": True, "default": False},
            {"names": ["--ppk2", "ppk2_path"], "help": "Export a Nordic Power Profiler .ppk2 session archive.", "type": str, "default": None},
            {"names": ["--raw", "raw_path"], "help": "Export raw little-endian float32 current samples (uA).", "type": str, "default": None},
            {"names": ["--trigger-current-ua"], "help": "Trigger on current threshold crossing (uA).", "type": float, "default": None},
            {"names": ["--trigger", "trigger_digital"], "help": "Trigger on digital channel edge (D0..D7).", "type": str, "default": None},
            {"names": ["--edge"], "help": "Trigger edge: rising, falling, or both (default rising).", "type": click.Choice(["rising", "falling", "both"]), "default": "rising"},
            {"names": ["--trigger-hysteresis-ua"], "help": "Current trigger hysteresis in uA (default 0).", "type": float, "default": 0.0},
            {"names": ["--pre-trigger-ms"], "help": "Pre-trigger window in ms (default 5.0).", "type": float, "default": 5.0},
            {"names": ["--post-trigger-ms"], "help": "Post-trigger window in ms (default 20.0).", "type": float, "default": 20.0},
            {"names": ["--trigger-timeout"], "help": "Trigger wait timeout in seconds (default 10.0).", "type": float, "default": 10.0},
            {"names": ["--repeat"], "help": "Number of trigger windows to capture (default 1).", "type": int, "default": 1},
            _META_KV_OPTION,
        ]
        + _LEASE_OPTIONS,
    )
    registry.command(
        path="ppk/start",
        callback=start_callback,
        help="Start a manual segmented capture; --name sets the saved file stem.",
        options=[
            {"names": ["--name"], "help": "Capture label and output file stem (default: measure).", "type": str, "default": "measure"},
            {"names": ["--max-seconds"], "help": "Safety cap in seconds (default 600 locally, or bench max_capture_s remotely).", "type": float, "default": None},
        ]
        + _REMOTE_SESSION_OPTIONS,
    )
    registry.command(
        path="ppk/mark",
        callback=mark_callback,
        help="Record a timestamped annotation on the active capture.",
        options=[
            {"names": ["--name"], "help": "Annotation label.", "type": str, "required": True},
            {"names": ["--note"], "help": "Optional note text.", "type": str, "default": None},
        ]
        + _REMOTE_SESSION_OPTIONS,
    )
    registry.command(
        path="ppk/stop",
        callback=stop_callback,
        help="Stop the active capture without changing power; --save writes <DIR>/<name>.*.",
        options=[
            _STOP_SAVE_DIR_OPTION,
            _FORMATS_OPTION,
            {"names": ["--raw", "raw_flag"], "help": "Also save <name>.raw (little-endian float32 uA).", "is_flag": True, "default": False},
            {"names": ["--csv-period"], "help": "CSV averaging window in seconds (default 0.001).", "type": float, "default": 0.001},
            {"names": ["--include-logic"], "help": "Include D0..D7 columns in CSV output.", "is_flag": True, "default": False},
            _META_KV_OPTION,
        ]
        + _REMOTE_SESSION_OPTIONS,
    )

    # Offline commands
    registry.command(
        path="ppk/convert",
        callback=convert_callback,
        help="Convert a time_s,current_ua[,D0..D7] CSV file to .ppk2 offline.",
        arguments=[
            {"names": ["csv_path"], "type": click.Path(exists=True, dir_okay=False), "required": True},
            {"names": ["out_path"], "type": str, "required": True},
        ],
        options=[_JSON_OPTION],
    )
    registry.command(
        path="ppk/analyze",
        callback=analyze_callback,
        help="Analyze an existing .ppk2, .csv, or .raw file offline.",
        arguments=[
            {"names": ["trace_path"], "type": click.Path(exists=True, dir_okay=False), "required": True},
        ],
        options=[
            {"names": ["--from", "from_s"], "help": "Window start in seconds.", "type": float, "default": None},
            {"names": ["--to", "to_s"], "help": "Window end in seconds.", "type": float, "default": None},
            _VOLTAGE_OPTION,
            {"names": ["--ref-voltage"], "help": "Reference voltage in mV for equal-power equivalent current.", "type": int, "default": None},
            {"names": ["--sample-rate"], "help": "Sample rate in Hz (required for .raw).", "type": int, "default": None},
            {"names": ["--dtype"], "help": "Raw binary dtype (default: f32).", "type": str, "default": "f32"},
            {"names": ["--unit"], "help": "Raw current unit: na, ua, ma, a (default: ua).", "type": str, "default": "ua"},
            {"names": ["--meta", "meta_path"], "help": "Metadata JSON path (defaults to sibling <stem>.json if present).", "type": click.Path(exists=True, dir_okay=False), "default": None},
            {"names": ["--events"], "help": "Detect and cluster periodic wakeup events.", "is_flag": True, "default": False},
            {"names": ["--threshold-ua"], "help": "Event threshold in uA (default 100).", "type": float, "default": 100.0},
            {"names": ["--low-threshold-ua"], "help": "Optional hysteresis release threshold in uA.", "type": float, "default": None},
            {"names": ["--merge-gap-ms"], "help": "Merge gap in ms (default 1.0).", "type": float, "default": 1.0},
            {"names": ["--min-width-ms"], "help": "Minimum event width in ms (default 0).", "type": float, "default": 0.0},
            {"names": ["--adaptive-offset-ua"], "help": "Adaptive threshold offset above baseline p25 (uA).", "type": float, "default": None},
            {"names": ["--events-csv"], "help": "Export per-event rows to CSV.", "type": str, "default": None},
            {"names": ["--detect-spikes"], "help": "Report transient current spikes without deleting them.", "is_flag": True, "default": False},
            {"names": ["--spike-threshold-ma"], "help": "Spike threshold in mA (default 100).", "type": float, "default": 100.0},
            {"names": ["--filter-spikes"], "help": "Report side-by-side filtered stats alongside raw stats.", "is_flag": True, "default": False},
            {"names": ["--label-channel"], "help": "Correlate digital channel to name, e.g. D0=gpio (repeatable).", "type": str, "multiple": True},
            _JSON_OPTION,
        ],
    )
    registry.command(
        path="ppk/plot",
        callback=plot_callback,
        help="Render an existing trace to PNG or a plot bundle offline.",
        arguments=[
            {"names": ["trace_path"], "type": click.Path(exists=True, dir_okay=False), "required": True},
        ],
        options=[
            {"names": ["--output", "output_path"], "help": "Output PNG path.", "type": str, "default": None},
            {"names": ["--bundle", "bundle_dir"], "help": "Output directory for overview, cycle, clusters, and events.csv.", "type": str, "default": None},
            {"names": ["--from", "from_s"], "help": "Window start in seconds.", "type": float, "default": None},
            {"names": ["--to", "to_s"], "help": "Window end in seconds.", "type": float, "default": None},
            _VOLTAGE_OPTION,
            {"names": ["--sample-rate"], "help": "Sample rate in Hz (required for .raw).", "type": int, "default": None},
            {"names": ["--dtype"], "help": "Raw binary dtype (default: f32).", "type": str, "default": "f32"},
            {"names": ["--unit"], "help": "Raw current unit (default: ua).", "type": str, "default": "ua"},
            {"names": ["--meta", "meta_path"], "help": "Metadata JSON path.", "type": click.Path(exists=True, dir_okay=False), "default": None},
            {"names": ["--events"], "help": "Overlay detected event bands and threshold.", "is_flag": True, "default": False},
            {"names": ["--threshold-ua"], "help": "Event threshold in uA (default 100).", "type": float, "default": 100.0},
            {"names": ["--merge-gap-ms"], "help": "Event merge gap in ms (default 1.0).", "type": float, "default": 1.0},
            {"names": ["--yscale"], "help": "Y-axis scale: linear or log (default: linear).", "type": click.Choice(["linear", "log"]), "default": "linear"},
            {"names": ["--digital"], "help": "Comma-separated digital channels to draw, e.g. D0,D1.", "type": str, "default": None},
            {"names": ["--width"], "help": "Image width in pixels (default 1400).", "type": int, "default": 1400},
            {"names": ["--height"], "help": "Image height in pixels (default 600).", "type": int, "default": 600},
            _JSON_OPTION,
        ],
    )
    registry.command(
        path="ppk/compare",
        callback=compare_callback,
        help="Compare two or more summary JSON, .ppk2, or .csv files offline.",
        arguments=[
            {"names": ["files"], "type": click.Path(exists=True, dir_okay=False), "nargs": -1, "required": True},
        ],
        options=[
            {"names": ["--output", "output_csv"], "help": "Optional comparison CSV output path.", "type": str, "default": None},
            {"names": ["--ref-voltage"], "help": "Reference voltage in mV for equal-power comparison.", "type": int, "default": None},
            _JSON_OPTION,
        ],
    )
