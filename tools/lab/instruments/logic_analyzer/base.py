# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""The logic-analyzer capability's options, request model and backend contract.

Everything here is backend independent: the self-tests run the service over a
fake backend, and the sigrok backend implements the same Protocol. Keeping the
model and the protocol out of ``sigrok.py`` is what lets the capability be
exercised without hardware.
"""

from __future__ import annotations

import math
import re
from dataclasses import dataclass
from dataclasses import field
from typing import Any
from typing import Dict
from typing import Mapping
from typing import Optional
from typing import Protocol
from typing import Tuple

from lab.agent.errors import ConfigError
from .errors import LogicAnalyzerBadRequest
from .errors import LogicAnalyzerCapability
from lab.runner.model import TestBed


#: The fixture name a binding/testcase uses for this capability.
LA_FIXTURE = "logic_analyzer"

DEFAULT_DRIVER = "kingst-la2016"
DEFAULT_SAMPLERATE = 48_000_000
DEFAULT_RETENTION_DAYS = 7
MAX_ANNOTATIONS = 200

TRIGGER_MODES = ("rising", "falling", "low", "high")

#: The options a ``la:`` block may carry.
LA_OPTION_KEYS = (
    "driver",
    "conn",
    "channels",
    "samplerate",
    "trigger",
    "sigrok_cli",
    "firmware_dir",
    "allow_kingstvis",
    "retention_days",
)

#: Sigrok channel ids: the LA2016 driver reports ``CH0``..``CH15``, ``PWM1``
#: and ``PWM2``; other drivers use their own names. The backend validates the
#: list against the device; this only keeps an obviously malformed key out.
_CHANNEL = re.compile(r"^[A-Za-z][A-Za-z0-9_]*\Z")
_DECODER_ID = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_-]*\Z")


@dataclass(frozen=True)
class LaOptions:
    """The ``la:`` block of a testbed's ``logic_analyzer`` connection."""

    driver: str = DEFAULT_DRIVER
    conn: Optional[str] = None
    channels: Mapping[str, str] = field(default_factory=dict)
    samplerate: int = DEFAULT_SAMPLERATE
    trigger: Mapping[str, str] = field(default_factory=dict)
    sigrok_cli: Optional[str] = None
    firmware_dir: Optional[str] = None
    allow_kingstvis: bool = False
    retention_days: int = DEFAULT_RETENTION_DAYS


def _positive_int(value: Any, where: str) -> int:
    if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
        raise ConfigError(f"{where} must be a positive integer")
    return value


def _trigger_map(
    value: Any, where: str, error_cls: Any = ConfigError
) -> Mapping[str, str]:
    """Validate a trigger mapping, raising ``error_cls`` on a malformed one.

    A ``la:`` block read at configuration time and a request body read by the
    server need different exception classes: the former is a ``ConfigError``,
    the latter a 400 the client can act on, never a 500.
    """
    if value is None:
        return {}
    if not isinstance(value, dict):
        raise error_cls(f"{where} must be a mapping of Dn to a trigger mode")
    trigger: Dict[str, str] = {}
    for key, mode in value.items():
        if not _CHANNEL.match(str(key)):
            raise error_cls(f'{where}: "{key}" is not a channel name (CH0, ...)')
        if str(mode) not in TRIGGER_MODES:
            raise error_cls(
                f'{where}.{key} must be one of {", ".join(TRIGGER_MODES)}'
            )
        trigger[str(key)] = str(mode)
    return trigger


def parse_la_options(value: Any, where: str = '"la"') -> LaOptions:
    """Validate a ``la:`` mapping, or say which key is wrong."""
    if not isinstance(value, dict):
        raise ConfigError(f"{where} must be a mapping")

    unknown = set(value) - set(LA_OPTION_KEYS)
    if unknown:
        raise ConfigError(
            f"{where}: unknown option(s): {', '.join(sorted(unknown))} "
            f"(known: {', '.join(LA_OPTION_KEYS)})"
        )

    driver = value.get("driver", DEFAULT_DRIVER)
    if not isinstance(driver, str) or not driver.strip():
        raise ConfigError(f"{where}.driver must be a sigrok driver id")
    driver = driver.strip()

    conn = value.get("conn")
    if conn is not None and (not isinstance(conn, str) or not conn.strip()):
        raise ConfigError(f"{where}.conn must be a string or null")

    channels = value.get("channels", {})
    if not isinstance(channels, dict):
        raise ConfigError(f"{where}.channels must be a mapping")
    wiring: Dict[str, str] = {}
    for key, signal in channels.items():
        if not _CHANNEL.match(str(key)):
            raise ConfigError(f'{where}.channels: "{key}" is not a channel name')
        if not isinstance(signal, str) or not signal.strip():
            raise ConfigError(f"{where}.channels.{key} must be a signal name")
        wiring[str(key)] = signal.strip()

    samplerate = _positive_int(
        value.get("samplerate", DEFAULT_SAMPLERATE), f"{where}.samplerate"
    )
    trigger = _trigger_map(value.get("trigger"), f"{where}.trigger")

    sigrok_cli = value.get("sigrok_cli")
    if sigrok_cli is not None and (
        not isinstance(sigrok_cli, str) or not sigrok_cli.strip()
    ):
        raise ConfigError(f"{where}.sigrok_cli must be a path or null")
    firmware_dir = value.get("firmware_dir")
    if firmware_dir is not None and (
        not isinstance(firmware_dir, str) or not firmware_dir.strip()
    ):
        raise ConfigError(f"{where}.firmware_dir must be a path or null")

    allow_kingstvis = value.get("allow_kingstvis", False)
    if not isinstance(allow_kingstvis, bool):
        raise ConfigError(f"{where}.allow_kingstvis must be true or false")

    retention_days = _positive_int(
        value.get("retention_days", DEFAULT_RETENTION_DAYS),
        f"{where}.retention_days",
    )

    return LaOptions(
        driver=driver,
        conn=None if conn is None else str(conn).strip(),
        channels=wiring,
        samplerate=samplerate,
        trigger=trigger,
        sigrok_cli=None if sigrok_cli is None else str(sigrok_cli).strip(),
        firmware_dir=None if firmware_dir is None else str(firmware_dir).strip(),
        allow_kingstvis=allow_kingstvis,
        retention_days=retention_days,
    )


@dataclass(frozen=True)
class DecoderSpec:
    """One decoder in an arm/decode stack."""

    id: str
    options: Mapping[str, str] = field(default_factory=dict)


@dataclass(frozen=True)
class ArmRequest:
    """One capture's parameters, already validated against capabilities."""

    channels: Tuple[str, ...]
    samplerate: int
    time_s: Optional[float]
    samples: Optional[int]
    trigger: Mapping[str, str]
    decode: Tuple[DecoderSpec, ...]


def parse_decoder_stack(value: Any, where: str = "decode") -> Tuple[DecoderSpec, ...]:
    if value is None:
        return ()
    if isinstance(value, str):
        value = [{"id": value}]
    if not isinstance(value, list):
        raise LogicAnalyzerBadRequest(f'"{where}" must be a list of decoders')
    stack = []
    for entry in value:
        if isinstance(entry, str):
            entry = {"id": entry}
        if not isinstance(entry, dict):
            raise LogicAnalyzerBadRequest(
                f'each "{where}" entry needs an "id"'
            )
        raw_id = entry.get("id")
        if not isinstance(raw_id, str) or not _DECODER_ID.match(raw_id):
            raise LogicAnalyzerBadRequest(
                f'each "{where}" entry needs a valid "id"'
            )
        options = entry.get("options") or {}
        if not isinstance(options, dict):
            raise LogicAnalyzerBadRequest(
                f'"{where}" options must be a mapping'
            )
        parsed_options: Dict[str, str] = {}
        for k, v in options.items():
            key = str(k)
            val = str(v)
            if not key or ":" in key or "=" in key:
                raise LogicAnalyzerBadRequest(
                    f'"{where}" option key "{key}" must not be empty or contain ":" or "="'
                )
            if ":" in val:
                raise LogicAnalyzerBadRequest(
                    f'"{where}" option "{key}" value must not contain ":"'
                )
            parsed_options[key] = val
        stack.append(
            DecoderSpec(
                id=raw_id,
                options=parsed_options,
            )
        )
    return tuple(stack)


def parse_arm_request(
    body: Any, options: LaOptions, capabilities: Mapping[str, Any]
) -> ArmRequest:
    """Validate an arm body against the binding and the device's limits."""
    if not isinstance(body, dict):
        raise LogicAnalyzerBadRequest("the arm body must be an object")

    raw_channels = body.get("channels")
    if raw_channels is None:
        raw_channels = list(options.channels)
    if not isinstance(raw_channels, (list, tuple)) or not raw_channels:
        raise LogicAnalyzerBadRequest('"channels" must be a non-empty list')
    channels: Tuple[str, ...] = tuple(str(entry) for entry in raw_channels)
    if len(set(channels)) != len(channels):
        raise LogicAnalyzerBadRequest('"channels" names a channel twice')

    samplerate = body.get("samplerate", options.samplerate)
    if isinstance(samplerate, bool) or not isinstance(samplerate, int):
        raise LogicAnalyzerBadRequest('"samplerate" must be an integer')
    if samplerate <= 0:
        raise LogicAnalyzerBadRequest('"samplerate" must be positive')
    maximum = capabilities.get("max_samplerate")
    if isinstance(maximum, int) and samplerate > maximum:
        raise LogicAnalyzerCapability(
            f"samplerate {samplerate} exceeds this device's {maximum}"
        )

    time_s = body.get("time_s")
    samples = body.get("samples")
    if (time_s is None) == (samples is None):
        raise LogicAnalyzerBadRequest(
            'exactly one of "time_s" and "samples" is required'
        )
    if time_s is not None:
        if isinstance(time_s, bool):
            raise LogicAnalyzerBadRequest('"time_s" must be a number')
        try:
            time_s = float(time_s)
        except (TypeError, ValueError) as exc:
            raise LogicAnalyzerBadRequest('"time_s" must be a number') from exc
        if not math.isfinite(time_s):
            raise LogicAnalyzerBadRequest('"time_s" must be finite')
        if time_s <= 0:
            raise LogicAnalyzerBadRequest('"time_s" must be positive')
    if samples is not None:
        if isinstance(samples, bool) or not isinstance(samples, int):
            raise LogicAnalyzerBadRequest('"samples" must be an integer')
        if samples <= 0:
            raise LogicAnalyzerBadRequest('"samples" must be positive')

    trigger = _trigger_map(
        body.get("trigger", options.trigger),
        '"trigger"',
        LogicAnalyzerBadRequest,
    )
    missing_trigger = [ch for ch in trigger if ch not in channels]
    if missing_trigger:
        raise LogicAnalyzerBadRequest(
            f'"trigger" channel(s) {", ".join(missing_trigger)} must be in "channels"'
        )
    decode = parse_decoder_stack(body.get("decode"))

    return ArmRequest(
        channels=channels,
        samplerate=samplerate,
        time_s=time_s,
        samples=samples,
        trigger=trigger,
        decode=decode,
    )


class LogicAnalyzerBackend(Protocol):
    """What a logic-analyzer backend must provide."""

    name: str
    supported: bool

    def capabilities(self) -> Dict[str, Any]:
        ...

    def start(self, request: ArmRequest, directory: str):
        ...

    def poll(self, handle) -> Optional[int]:
        ...

    def stop(self, handle) -> None:
        ...

    def derive(self, handle) -> Dict[str, Any]:
        ...

    def decode(self, handle, stack) -> Dict[str, Any]:
        ...

    def close(self, handle) -> None:
        ...


def expected_samples(request: ArmRequest) -> int:
    """Sample count implied by ``request``, at least 1."""
    if request.samples is not None:
        return int(request.samples)
    return max(1, int(round(float(request.time_s or 0.0) * request.samplerate)))


def la_connection(testbed: TestBed):
    """The testbed's ``logic_analyzer`` connection, if the binding declares one."""
    for connection in testbed.connections:
        if connection.fixture.name == LA_FIXTURE:
            return connection
    return None


__all__ = [
    "ArmRequest",
    "DecoderSpec",
    "LA_FIXTURE",
    "LA_OPTION_KEYS",
    "LaOptions",
    "LogicAnalyzerBackend",
    "MAX_ANNOTATIONS",
    "TRIGGER_MODES",
    "expected_samples",
    "la_connection",
    "parse_arm_request",
    "parse_decoder_stack",
    "parse_la_options",
]
