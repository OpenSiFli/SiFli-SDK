# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""The PPK2 capability's data model, options and backend contract.

Everything here is backend independent: a fake backend in the self-tests yields
the same :class:`Capture` a serial backend does, and the HTTP layer serialises
the same summary. Keeping the model and the Protocol out of ``backend.py`` is
what lets the capability be exercised on a machine with no PPK2, and what makes
the self-implemented backend replaceable by one built on ``ppk2-api``.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING
from typing import Any
from typing import Dict
from typing import Mapping
from typing import Optional
from typing import Protocol
from typing import Tuple

from lab.agent.errors import ConfigError
from lab.runner.model import TestBed

if TYPE_CHECKING:  # pragma: no cover - typing only
    import numpy as np


#: The fixture name a binding/testcase uses for this capability.
PPK2_FIXTURE = "ppk2"

#: The PPK2's fixed sample rate and frame size (guide section 2.5).
SAMPLE_RATE_HZ = 100_000
SAMPLE_BYTES = 4

#: Digital inputs the frame carries (D0..D7, bit 0 of the logic byte is D0).
DIGITAL_CHANNELS = 8

#: Source voltage limits; outside them the device clamps without saying so.
SOURCE_MIN_MV = 800
SOURCE_MAX_MV = 5000

#: Serial and discovery timings.
READ_TIMEOUT_S = 0.05
WRITE_TIMEOUT_S = 1.0
METADATA_TIMEOUT_S = 2.0
APPEAR_TIMEOUT_S = 15.0
APPEAR_POLL_S = 0.5

#: How many samples are used to find where whole frames start.
ALIGN_SAMPLES = 1000
#: A stream outside this share of the wall-clock expectation was not faithful.
MIN_SAMPLE_RATIO = 0.95
MAX_SAMPLE_RATIO = 1.05
#: The reader's final blocking read can deliver up to one read timeout of data
#: after the clock stopped. That tail is real signal, so the upper bound allows
#: this many seconds' worth instead of failing a short capture.
MAX_TAIL_S = 0.06
#: Longest single wait in the capture watchdog, so cancellation is noticed
#: promptly and a huge timeout cannot overflow the condition wait.
WAIT_SLICE_S = 0.5

#: A large step down drops the PPK2 off USB; small ones do not.
VOLTAGE_STEP_DOWN_MV = 50
VOLTAGE_STEP_S = 0.05

#: Capture and artifact defaults.
DEFAULT_MAX_CAPTURE_S = 30
#: Ceiling on a bench's ``max_capture_s``: a 3600 s capture is ~360M samples
#: (~1.44 GB raw frames), spooled to disk in chunks instead of buffered in RAM.
MAX_CAPTURE_S = 3600
DEFAULT_RETENTION_DAYS = 7
DEFAULT_MAX_SPOOL_MB = 512
MIN_MAX_SPOOL_MB = 16
MAX_MAX_SPOOL_MB = 4096
DEFAULT_MAX_ARTIFACT_MB = 2048
MIN_MAX_ARTIFACT_MB = 32
MAX_MAX_ARTIFACT_MB = 65536

#: The options a ``ppk2:`` block may carry.
PPK2_OPTION_KEYS = (
    "port",
    "voltage_mv",
    "backend",
    "max_capture_s",
    "retention_days",
    "max_spool_mb",
    "max_artifact_mb",
)


@dataclass(frozen=True)
class Ppk2Options:
    """The ``ppk2:`` block of a testbed's ``ppk2`` connection.

    ``port`` and ``voltage_mv`` are required: the port is the bench's wiring and
    the voltage is the board's battery rail. There is deliberately no default
    voltage -- a guessed one would silently run the DUT at the wrong level.
    """

    port: str
    voltage_mv: int
    backend: str = "auto"
    max_capture_s: int = DEFAULT_MAX_CAPTURE_S
    retention_days: int = DEFAULT_RETENTION_DAYS
    max_spool_mb: int = DEFAULT_MAX_SPOOL_MB
    max_artifact_mb: int = DEFAULT_MAX_ARTIFACT_MB


def parse_ppk2_options(value: Any, where: str = '"ppk2"') -> Ppk2Options:
    """Validate a ``ppk2:`` mapping, or say which key is wrong.

    Called when the runner config is loaded, so a typo or an out-of-range
    voltage is refused at startup rather than by the first capture.
    """
    if not isinstance(value, dict):
        raise ConfigError(
            f'{where} must be a mapping with "port" and "voltage_mv"'
        )

    unknown = set(value) - set(PPK2_OPTION_KEYS)
    if unknown:
        raise ConfigError(
            f"{where}: unknown option(s): "
            f"{', '.join(sorted(str(key) for key in unknown))} "
            f"(known: {', '.join(PPK2_OPTION_KEYS)})"
        )

    port = value.get("port")
    if not isinstance(port, str) or not port.strip():
        raise ConfigError(
            f'{where}.port must be a COM port, a device path, or "auto"'
        )
    port = port.strip()

    voltage_mv = value.get("voltage_mv")
    if isinstance(voltage_mv, bool) or not isinstance(voltage_mv, int):
        raise ConfigError(f"{where}.voltage_mv must be an integer")
    if not SOURCE_MIN_MV <= voltage_mv <= SOURCE_MAX_MV:
        raise ConfigError(
            f"{where}.voltage_mv must be between {SOURCE_MIN_MV} and "
            f"{SOURCE_MAX_MV}, not {voltage_mv}"
        )

    # Unquoted ``backend: null`` in YAML arrives as Python ``None``; like
    # usb_host, that names the null backend rather than the default.
    raw_backend = value.get("backend", "auto")
    backend = "null" if raw_backend is None else str(raw_backend).lower()
    if backend not in ("auto", "null"):
        raise ConfigError(
            f'{where}.backend must be "auto" or "null"; an upstream adapter '
            "would add its own value here together with a _build_backend branch"
        )

    max_capture_s = value.get("max_capture_s", DEFAULT_MAX_CAPTURE_S)
    if (
        isinstance(max_capture_s, bool)
        or not isinstance(max_capture_s, int)
        or not 1 <= max_capture_s <= MAX_CAPTURE_S
    ):
        raise ConfigError(
            f"{where}.max_capture_s must be an integer between 1 and "
            f"{MAX_CAPTURE_S}, not {max_capture_s!r}"
        )

    retention_days = value.get("retention_days", DEFAULT_RETENTION_DAYS)
    if (
        isinstance(retention_days, bool)
        or not isinstance(retention_days, int)
        or retention_days <= 0
    ):
        raise ConfigError(f"{where}.retention_days must be a positive integer")

    max_spool_mb = value.get("max_spool_mb", DEFAULT_MAX_SPOOL_MB)
    if (
        isinstance(max_spool_mb, bool)
        or not isinstance(max_spool_mb, int)
        or not MIN_MAX_SPOOL_MB <= max_spool_mb <= MAX_MAX_SPOOL_MB
    ):
        raise ConfigError(
            f"{where}.max_spool_mb must be an integer between "
            f"{MIN_MAX_SPOOL_MB} and {MAX_MAX_SPOOL_MB}, not {max_spool_mb!r}"
        )

    max_artifact_mb = value.get("max_artifact_mb", DEFAULT_MAX_ARTIFACT_MB)
    if (
        isinstance(max_artifact_mb, bool)
        or not isinstance(max_artifact_mb, int)
        or not MIN_MAX_ARTIFACT_MB <= max_artifact_mb <= MAX_MAX_ARTIFACT_MB
    ):
        raise ConfigError(
            f"{where}.max_artifact_mb must be an integer between "
            f"{MIN_MAX_ARTIFACT_MB} and {MAX_MAX_ARTIFACT_MB}, not "
            f"{max_artifact_mb!r}"
        )

    return Ppk2Options(
        port=port,
        voltage_mv=voltage_mv,
        backend=backend,
        max_capture_s=max_capture_s,
        retention_days=retention_days,
        max_spool_mb=max_spool_mb,
        max_artifact_mb=max_artifact_mb,
    )


@dataclass(frozen=True)
class Capture:
    """One finished capture, as the backend hands it to the service.

    ``samples`` is already calibrated (and smoothed the way that backend does
    it); the service computes every public number from this one series, so two
    backends differ at most in the samples, never in the summary's definition.

    ``logic`` is one byte per sample, bit n being channel Dn, taken from the
    same frames as ``samples``. A backend that cannot decode the digital
    inputs reports ``None`` instead of a byte of zeros: the two cases differ
    to a suite (no channel vs. a channel that stayed low), and the service
    must not write an artifact that pretends otherwise.

    ``dropped`` is tri-state. ``False`` means no counter jump was detected,
    ``True`` that the counter skipped (frames were lost between the device and
    the host), and ``None`` that the firmware carries no counter, so nothing
    can be said about continuity. The counter is 6 bits and wraps every 64
    frames, so ``False`` cannot rule out a loss that is a multiple of 64
    frames. A bool default would claim the last case never dropped anything.
    """

    samples: "np.ndarray"
    elapsed_s: float
    sample_rate_hz: int
    meta: Mapping[str, Any]
    logic: Optional["np.ndarray"] = None
    dropped: Optional[bool] = None


class Ppk2Backend(Protocol):
    """What a PPK2 backend must provide. No HTTP or testbed state lives here."""

    #: Reported in ``capabilities`` so a run's report says which path ran.
    name: str
    supported: bool

    def capabilities(self) -> Dict[str, Any]:
        ...

    def open(self) -> None:
        ...

    def close(self) -> None:
        ...

    def power_on(self) -> None:
        ...

    def power_off(self) -> None:
        ...

    def set_voltage(self, voltage_mv: int) -> int:
        ...

    def start_capture(self, limit_s: Optional[float] = None) -> None:
        ...

    def sampling_started(self) -> Optional[float]:
        """Monotonic time the first sample of the armed capture arrived.

        ``None`` until a sample arrives. The service anchors the capture's
        sampling window to it, because the first write after power-on can take
        a few hundred milliseconds before the device streams.
        """
        ...

    def wait_for_sampling(self, timeout: float) -> Optional[float]:
        """Wait up to ``timeout`` seconds for the first sample; its timestamp.

        Returns the same monotonic time :meth:`sampling_started` reports, or
        ``None`` if no sample arrived within ``timeout``. A backend that
        streams immediately returns at once; one with no source of samples
        returns ``None``.
        """
        ...

    def attempted_ports(self) -> Tuple[str, ...]:
        """Ports the last ``open()`` attempt probed, in order.

        The service intersects these with the ports already owned by another
        testbed, so an open failure is reported as a conflict only when this
        attempt actually tried the occupied device.
        """
        ...

    def stop_capture(self) -> Capture:
        ...


def ppk2_connection(testbed: TestBed):
    """The testbed's ``ppk2`` connection, if the binding declares one."""
    for connection in testbed.connections:
        if connection.fixture.name == PPK2_FIXTURE:
            return connection
    return None


def ppk2_declared_ports(testbed: TestBed) -> Tuple[str, ...]:
    """Ports an explicit ``port:`` names, so usb_host can reserve them.

    ``auto`` names no port until the device is discovered; the runtime adds the
    resolved ports once the service has opened.
    """
    connection = ppk2_connection(testbed)
    if connection is None:
        return ()
    options = connection.options.get("ppk2")
    if not isinstance(options, dict):
        return ()
    port = options.get("port")
    if not port or str(port).strip().lower() == "auto":
        return ()
    return (str(port).strip(),)


__all__ = [
    "MAX_CAPTURE_S",
    "PPK2_FIXTURE",
    "PPK2_OPTION_KEYS",
    "Capture",
    "Ppk2Backend",
    "Ppk2Options",
    "parse_ppk2_options",
    "ppk2_connection",
    "ppk2_declared_ports",
]
