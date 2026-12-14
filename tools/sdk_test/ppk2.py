# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""PPK2 supply and current measurement for the ``ppk2`` fixture.

The PPK2 is plugged into the machine the Lab Agent runs on and usually replaces
the DUT's battery, so both "power it on" and "measure what it draws" are
questions for that machine. The suite therefore never opens a serial port: it
asks this client, which asks the agent.

The wire contract lives in ``tools/lab_agent/server.py`` and
``tools/lab_agent/ppk2/service.py``. Only
:meth:`Measurement.load_samples`, :meth:`Measurement.save_csv` and
:meth:`Measurement.save_ppk2` need numpy, and it is imported there rather than
at module import, so the client itself stays usable from a minimal runner.
"""

from __future__ import annotations

import base64
import binascii
import math
import numbers
import time
from dataclasses import dataclass
from dataclasses import field
from typing import Any
from typing import Dict
from typing import List
from typing import Mapping
from typing import Optional
from typing import Tuple

from .agent_client import LabAgentClient
from .agent_client import TRANSPORT_ERROR_CODE
from .errors import LabAgentError
from .errors import SdkTestError

#: One artifact read. The agent caps a request at 64 MiB; a 30 s capture is
#: 12 MB, so this is several round trips without being chatty.
CHUNK_BYTES = 4 * 1024 * 1024

#: How many times a close is retried while the agent reports the capture still
#: stopping, and how long to wait between attempts. A decoder that outlived
#: the agent's stop timeout settles on its own; anything longer is reported.
CLOSE_ATTEMPTS = 3
CLOSE_RETRY_DELAY_S = 1.0

#: Longest single wait request the agent accepts. A longer budget is split
#: into segments of at most this many seconds.
MAX_WAIT_S = 60.0


# -- errors ------------------------------------------------------------------


class Ppk2Error(SdkTestError):
    """Base class for every failure of the ``ppk2`` capability."""


class Ppk2Unavailable(Ppk2Error):
    """The agent has no PPK2 backend, no device answers, or it is too old."""


class Ppk2Timeout(Ppk2Error, TimeoutError):
    """The capture did not finish within the budget the caller gave."""


class Ppk2Conflict(Ppk2Error):
    """The request contradicts the supply's current state."""


class Ppk2NotFound(Ppk2Error, LookupError):
    """The capture token does not exist (closed, or released with the run)."""


class Ppk2Capability(Ppk2Error):
    """The request asks for something this PPK2 cannot do."""


class Ppk2CaptureError(Ppk2Error):
    """Samples were dropped, or the capture could not be decoded."""


def translate_error(error: LabAgentError) -> Ppk2Error:
    """Map one agent error onto the exception a suite should see.

    The ``code`` wins over the status wherever the two disagree: the agent
    answers 404 both for "no such route" (an old agent) and for "no such
    token", and 503 both for "no device" and for "the samples were dropped".
    """
    code = error.code
    status = error.status
    if status is None and code == TRANSPORT_ERROR_CODE:
        return Ppk2Unavailable(str(error))
    if code == "capture_failed":
        return Ppk2CaptureError(str(error))
    if code == "capability":
        return Ppk2Capability(str(error))
    if code == "token_not_found":
        return Ppk2NotFound(str(error))
    if code in ("unavailable", "ppk2_unsupported"):
        return Ppk2Unavailable(str(error))
    if status == 408:
        return Ppk2Timeout(str(error))
    if status in (501, 503):
        return Ppk2Unavailable(str(error))
    if status == 409:
        return Ppk2Conflict(str(error))
    if status == 404:
        return Ppk2NotFound(str(error)) if code else Ppk2Unavailable(str(error))
    return Ppk2Error(str(error))


# -- data model --------------------------------------------------------------


@dataclass(frozen=True)
class PortInfo:
    """One COM port the agent will consider for the supply."""

    port: str
    description: Optional[str] = None

    @classmethod
    def from_json(cls, payload: Mapping[str, Any]) -> "PortInfo":
        return cls(
            port=str(payload.get("port", "")),
            description=payload.get("description"),
        )


@dataclass(frozen=True)
class Ppk2Capabilities:
    """What the agent's PPK2 backend can do on this bench."""

    supported: bool
    reason: Optional[str] = None
    backend: Optional[str] = None
    port: Optional[str] = None
    ports: Tuple[PortInfo, ...] = field(default_factory=tuple)
    voltage_range_mv: Tuple[int, int] = (800, 5000)
    sample_rate_hz: int = 100000
    sample_bytes: int = 4
    calibrated: Optional[bool] = None
    max_capture_s: Optional[int] = None
    artifact_retention_days: Optional[int] = None
    powered: bool = False

    @classmethod
    def from_json(cls, payload: Mapping[str, Any]) -> "Ppk2Capabilities":
        ports = tuple(
            PortInfo.from_json(entry)
            for entry in _sequence(payload.get("ports"))
            if isinstance(entry, Mapping)
        )
        low, high = _pair(payload.get("voltage_range_mv"), (800, 5000))
        calibrated = payload.get("calibrated")
        return cls(
            supported=bool(payload.get("supported", False)),
            reason=payload.get("reason"),
            backend=payload.get("backend"),
            port=payload.get("port"),
            ports=ports,
            voltage_range_mv=(low, high),
            sample_rate_hz=_int(payload.get("sample_rate_hz"), 100000),
            sample_bytes=_int(payload.get("sample_bytes"), 4),
            # The agent reports a bool when the device's text is unambiguous;
            # any other text (an unfamiliar firmware string) is not silently
            # turned into True, which is the answer that hides a broken
            # calibration.
            calibrated=calibrated if isinstance(calibrated, bool) else None,
            max_capture_s=_optional_int(payload.get("max_capture_s")),
            artifact_retention_days=_optional_int(
                payload.get("artifact_retention_days")
            ),
            powered=bool(payload.get("powered", False)),
        )


@dataclass(frozen=True)
class Ppk2Status:
    """The supply's current state, as the agent reports it."""

    port: Optional[str]
    powered: bool
    voltage_mv: Optional[int]
    measuring: bool
    measurement: Optional[Mapping[str, Any]] = None
    since: Optional[str] = None

    @classmethod
    def from_json(cls, payload: Mapping[str, Any]) -> "Ppk2Status":
        measurement = payload.get("measurement")
        return cls(
            port=payload.get("port"),
            powered=bool(payload.get("powered", False)),
            voltage_mv=_optional_int(payload.get("voltage_mv")),
            measuring=bool(payload.get("measuring", False)),
            measurement=dict(measurement)
            if isinstance(measurement, Mapping)
            else None,
            since=payload.get("since"),
        )


class Measurement:
    """One finished capture and the numbers a suite asserts on.

    ``dropped`` is tri-state: ``True``/``False`` come from the device's frame
    counter, ``None`` means the firmware carries none (or an older agent
    omitted the field), which is a different answer from "no samples lost".

    The raw samples are pulled lazily: most tests only read the summary, and
    pulling a 12 MB waveform for every capture would make the common case pay
    for the rare one. ``load_samples`` caches what it fetched.
    """

    def __init__(
        self,
        payload: Mapping[str, Any],
        *,
        token: str,
        client: LabAgentClient,
        testbed_id: str,
    ) -> None:
        self.token = token
        self._client = client
        self._testbed_id = testbed_id
        self._artifacts: Dict[str, Dict[str, Any]] = {
            str(name): dict(entry)
            for name, entry in (payload.get("artifacts") or {}).items()
            if isinstance(entry, Mapping)
        }
        self._samples = None

        summary = payload.get("summary")
        if not isinstance(summary, Mapping):
            raise Ppk2CaptureError(
                f'capture "{token}" finished without a summary'
            )
        for field_name in ("mean_ua", "samples", "sample_rate_hz"):
            value = summary.get(field_name)
            if isinstance(value, bool) or not isinstance(value, numbers.Real):
                raise Ppk2CaptureError(
                    f'capture "{token}" summary has no numeric '
                    f'"{field_name}"'
                )
        data = dict(summary)
        self.name = str(data.get("name", ""))
        self.voltage_mv = _int(data.get("voltage_mv"))
        self.sample_rate_hz = _int(data.get("sample_rate_hz"), 100000)
        self.samples = _int(data.get("samples"))
        self.expected_samples = _int(data.get("expected_samples"))
        self.elapsed_s = _float(data.get("elapsed_s"))
        self.duration_s = _float(data.get("duration_s"))
        dropped = data.get("dropped")
        self.dropped: Optional[bool] = (
            dropped if isinstance(dropped, bool) else None
        )
        self.mean_ua = _float(data.get("mean_ua"))
        self.min_ua = _float(data.get("min_ua"))
        self.max_ua = _float(data.get("max_ua"))
        self.p50_ua = _float(data.get("p50_ua"))
        self.p99_ua = _float(data.get("p99_ua"))
        self.rms_ua = _float(data.get("rms_ua"))
        self.charge_uah = _float(data.get("charge_uah"))
        self.energy_uwh = _float(data.get("energy_uwh"))

    # -- raw samples ---------------------------------------------------------

    @property
    def has_samples(self) -> bool:
        return "raw" in self._artifacts

    def _artifact_chunk(
        self, name: str, offset: int, length: int
    ) -> bytes:
        """Fetch one artifact chunk, translating the agent's error."""
        try:
            return self._client.ppk2_artifact(
                self._testbed_id, self.token, name, offset, length
            )
        except LabAgentError as exc:
            raise translate_error(exc) from exc

    def load_samples(self):
        """Return the capture as a float32 ``numpy`` array of microamps.

        The artifact is fetched in bounded chunks and concatenated once; the
        result is cached on this object.
        """
        if self._samples is not None:
            return self._samples
        entry = self._artifacts.get("raw")
        if entry is None:
            raise Ppk2Error(
                f'capture "{self.name}" was stored without raw samples'
            )
        size = _int(entry.get("size"))
        chunks: List[bytes] = []
        offset = 0
        while offset < size:
            length = min(CHUNK_BYTES, size - offset)
            chunks.append(self._artifact_chunk("raw", offset, length))
            offset += length
        import numpy as np

        data = b"".join(chunks)
        if len(data) != size:
            raise Ppk2Error(
                f'capture "{self.name}" artifact is {len(data)} bytes, '
                f"expected {size}"
            )
        self._samples = np.frombuffer(data, dtype="<f4").copy()
        return self._samples

    def save_csv(self, path: str, *, period_s: float = 0.001) -> None:
        """Write the 1 ms (by default) mean current, one row per period.

        The columns match the PebbleOS power logs: ``time_s,current_ua``.
        A trailing window shorter than one period is kept and averaged over
        the samples it actually holds.
        """
        import numpy as np

        samples = self.load_samples()
        if period_s <= 0:
            raise ValueError("period_s must be positive")
        step = max(1, int(round(period_s * self.sample_rate_hz)))
        total = samples.size
        full = (total // step) * step
        rows = list(
            samples[:full].reshape(-1, step).mean(axis=1, dtype=np.float64)
        )
        if full < total:
            rows.append(float(samples[full:].mean(dtype=np.float64)))
        with open(path, "w", encoding="utf-8", newline="\n") as handle:
            handle.write("time_s,current_ua\n")
            for index, value in enumerate(rows):
                start = index * step
                handle.write(
                    f"{start / self.sample_rate_hz:.6f},{value:.3f}\n"
                )

    def save_ppk2(self, path: str) -> None:
        """Write the full-rate samples as a Nordic Power Profiler session.

        The app opens the result directly. Digital channels are all low: this
        SDK does not decode the PPK2's digital inputs yet. For a capture that
        was already saved as CSV, use
        :func:`sdk_test.ppk2_file.convert_csv_to_ppk2` instead.
        """
        from .ppk2_file import save_ppk2

        save_ppk2(path, self.load_samples(), self.sample_rate_hz, logic=None)

    def mean_between(self, start_s: float, end_s: float) -> float:
        """The mean current over ``[start_s, end_s)``, in microamps.

        A boundary lands on the first sample whose time is not earlier than it:
        sample ``i`` covers ``[i/rate, (i+1)/rate)``, so the window is
        ``[ceil(start_s * rate), ceil(end_s * rate))``. The product is rounded
        to nine decimals first: a binary float such as ``0.017 * 100000`` is a
        hair above 1700 and would otherwise push a boundary-aligned window one
        sample late.
        """
        samples = self.load_samples()
        rate = float(self.sample_rate_hz)
        start = max(0, math.ceil(round(float(start_s) * rate, 9)))
        end = min(samples.size, math.ceil(round(float(end_s) * rate, 9)))
        if end <= start:
            raise ValueError(
                f"empty window [{start_s}, {end_s}) for a "
                f"{self.duration_s:.3f}s capture"
            )
        return float(samples[start:end].astype("float64").mean())

    def __repr__(self) -> str:  # pragma: no cover - diagnostics only
        return (
            f"Measurement(name={self.name!r}, mean_ua={self.mean_ua:.2f}, "
            f"samples={self.samples})"
        )


# -- client ------------------------------------------------------------------


class Ppk2:
    """The PPK2 view of one allocated testbed.

    Session-scoped in practice: the fixture yields one per suite and closes its
    capture tokens when the suite ends. Nothing here allocates hardware -- the
    testbed is already allocated by the time this class is used.
    """

    def __init__(self, client: LabAgentClient, testbed_id: str) -> None:
        self._client = client
        self.testbed_id = testbed_id
        self._tokens: List[str] = []

    # -- capabilities and status --------------------------------------------

    def capabilities(self) -> Ppk2Capabilities:
        payload = self._call(self._client.ppk2_capabilities, self.testbed_id)
        return Ppk2Capabilities.from_json(payload)

    def require_supported(self) -> None:
        capabilities = self.capabilities()
        if not capabilities.supported:
            reason = capabilities.reason or "the agent reported no reason"
            raise Ppk2Unavailable(
                f"the Lab Agent cannot drive a PPK2 on this bench: {reason}"
            )

    def status(self) -> Ppk2Status:
        return Ppk2Status.from_json(
            self._call(self._client.ppk2_status, self.testbed_id)
        )

    # -- supply --------------------------------------------------------------

    def on(self) -> None:
        self._call(self._client.ppk2_on, self.testbed_id)

    def off(self) -> None:
        self._call(self._client.ppk2_off, self.testbed_id)

    def cycle(self, off_s: float = 1.0) -> None:
        self._call(self._client.ppk2_cycle, self.testbed_id, off_s)

    def set_voltage(self, voltage_mv: int) -> None:
        self._call(self._client.ppk2_voltage, self.testbed_id, int(voltage_mv))

    def voltage(self, voltage_mv: int) -> "_VoltageContext":
        """Set the source voltage for the block, restoring it on exit."""
        return _VoltageContext(self, int(voltage_mv))

    # -- captures ------------------------------------------------------------

    def measure(
        self,
        name: str = "measure",
        *,
        seconds: Optional[float] = None,
        retain_samples: bool = True,
        timeout: float = 30.0,
    ) -> "_MeasureContext":
        """Arm a capture for the block; stop and wait when it exits.

        The returned object is the measurement once the block finishes:
        ``with ppk2.measure() as m: ...`` then read ``m.mean_ua``. Reading a
        number before then is an error rather than a zero.
        """
        return _MeasureContext(self, name, seconds, retain_samples, timeout)

    def measure_for(
        self,
        seconds: float,
        name: str = "measure",
        *,
        timeout: Optional[float] = None,
        retain_samples: bool = True,
    ) -> Measurement:
        """Measure for exactly ``seconds`` and return the finished capture."""
        checked = None if timeout is None else _check_timeout(timeout)
        payload = self._start(name, seconds, retain_samples)
        token = str(payload["token"])
        self._track(token)
        budget = float(seconds) + 30.0 if checked is None else checked
        try:
            return self._wait(token, budget)
        except Ppk2Timeout:
            # The caller is giving up on a capture that is still armed;
            # release it so the backend is not left occupied by a token this
            # client will never wait on again. A close that failed leaves the
            # token tracked, so a later close() can still retry it.
            try:
                self._close_one(token)
            except Ppk2NotFound:
                self._untrack(token)
            except Ppk2Error:
                pass
            else:
                self._untrack(token)
            raise

    def close(self) -> None:
        """Close every capture token this client opened. Idempotent.

        The agent answers ``{"closed": false, "state": "stopping"}`` while a
        decoder that overran its own stop timeout still owns the backend.
        That is not a failure, so the close is retried a bounded number of
        times; a token that never settles is reported. A token whose close
        failed stays tracked so a later call can retry it.
        """
        first: Optional[Ppk2Error] = None
        for token in list(self._tokens):
            try:
                self._close_one(token)
            except Ppk2NotFound:
                pass
            except Ppk2Error as exc:
                first = first or exc
                continue
            self._untrack(token)
        if first is not None:
            raise first

    def _close_one(self, token: str) -> None:
        payload: Mapping[str, Any] = {}
        for attempt in range(CLOSE_ATTEMPTS):
            payload = self._call(
                self._client.ppk2_measure_close, self.testbed_id, token
            )
            if payload.get("closed", True):
                return
            if attempt + 1 < CLOSE_ATTEMPTS:
                time.sleep(CLOSE_RETRY_DELAY_S)
        state = payload.get("state") or "stopping"
        raise Ppk2Conflict(
            f"capture {token} is still {state} after {CLOSE_ATTEMPTS} close "
            "attempts"
        )

    # -- internals -----------------------------------------------------------

    def _start(
        self, name: str, seconds: Optional[float], retain_samples: bool
    ) -> Mapping[str, Any]:
        payload = self._call(
            self._client.ppk2_measure_start,
            self.testbed_id,
            str(name),
            None if seconds is None else float(seconds),
            bool(retain_samples),
        )
        if not payload.get("token"):
            raise Ppk2Error(
                f"the Lab Agent armed no capture: {payload!r}"
            )
        return payload

    def _stop(self, token: str) -> None:
        try:
            self._call(self._client.ppk2_measure_stop, self.testbed_id, token)
        except Ppk2NotFound:
            raise
        except Ppk2Conflict:
            # Already stopping or done; wait() is the authority.
            return

    def _wait(self, token: str, timeout: float) -> Measurement:
        """Wait within ``timeout`` seconds, one agent request at a time.

        The agent refuses a single wait longer than :data:`MAX_WAIT_S`, so a
        longer budget is spent in segments of at most that many seconds until
        the capture finishes or the caller's budget is exhausted.
        """
        remaining = _check_timeout(timeout)
        while True:
            segment = min(MAX_WAIT_S, remaining)
            try:
                payload = self._call(
                    self._client.ppk2_measure_wait,
                    self.testbed_id,
                    token,
                    float(segment),
                )
            except Ppk2Timeout:
                remaining -= segment
                if remaining <= 0:
                    raise
                continue
            if not isinstance(payload, Mapping):
                raise Ppk2CaptureError(
                    f"the Lab Agent returned {type(payload).__name__} as the "
                    f"wait answer for capture {token}"
                )
            state = payload.get("state")
            if state != "done":
                raise Ppk2CaptureError(
                    f'capture {token} ended in state {state!r}, not "done"'
                )
            return Measurement(
                payload, token=token, client=self._client,
                testbed_id=self.testbed_id,
            )

    def _track(self, token: str) -> None:
        if token not in self._tokens:
            self._tokens.append(token)

    def _untrack(self, token: str) -> None:
        if token in self._tokens:
            self._tokens.remove(token)

    def _call(self, function, *args):
        try:
            return function(*args)
        except LabAgentError as exc:
            raise translate_error(exc) from exc


class _MeasureContext:
    """Arm on enter, stop and wait on exit; the result is filled in place."""

    def __init__(
        self,
        supply: Ppk2,
        name: str,
        seconds: Optional[float],
        retain_samples: bool,
        timeout: float,
    ) -> None:
        self._supply = supply
        self._name = name
        self._seconds = seconds
        self._retain = retain_samples
        self._timeout = timeout
        self.token: Optional[str] = None
        self.result: Optional[Measurement] = None

    def __enter__(self) -> "_MeasureContext":
        self.token = None
        self.result = None
        _check_timeout(self._timeout)
        payload = self._supply._start(self._name, self._seconds, self._retain)
        self.token = str(payload["token"])
        self._supply._track(self.token)
        return self

    def __exit__(self, exc_type, exc, traceback) -> bool:
        failure: Optional[Exception] = None
        if self.token is not None:
            try:
                self._supply._stop(self.token)
                self.result = self._supply._wait(self.token, self._timeout)
            except (Ppk2Error, ValueError) as error:
                # A failed capture must not replace the suite's own failure;
                # when the block itself succeeded, it is the answer.
                failure = error
        if exc_type is not None:
            return False
        if failure is not None:
            raise failure
        return False

    def __getattr__(self, item: str) -> Any:
        # Only called for attributes this object does not define, so it cannot
        # shadow token/result. Reading a number before the block ends is a
        # mistake worth naming, not a silent zero.
        result = self.__dict__.get("result")
        if result is None:
            raise RuntimeError(
                "the capture has not finished; read its numbers after the "
                "with block"
            )
        return getattr(result, item)


class _VoltageContext:
    """Set a voltage for the block and restore the previous one on exit."""

    def __init__(self, supply: Ppk2, voltage_mv: int) -> None:
        self._supply = supply
        self._voltage_mv = voltage_mv
        self._previous: Optional[int] = None

    def __enter__(self) -> "_VoltageContext":
        previous = self._supply.status().voltage_mv
        if previous is None:
            raise Ppk2Unavailable(
                "the PPK2 reported no current voltage, so the block could "
                "not restore it on exit"
            )
        self._previous = previous
        self._supply.set_voltage(self._voltage_mv)
        return self

    def __exit__(self, exc_type, exc, traceback) -> bool:
        failure: Optional[Ppk2Error] = None
        if self._previous is not None:
            try:
                self._supply.set_voltage(self._previous)
            except Ppk2Error as error:
                failure = error
        if exc_type is not None:
            return False
        if failure is not None:
            raise failure
        return False


# -- helpers -----------------------------------------------------------------


def _check_timeout(value: Any) -> float:
    """Return ``value`` as a finite non-negative timeout, or raise ValueError."""
    timeout = float(value)
    if not math.isfinite(timeout) or timeout < 0:
        raise ValueError(
            f"timeout must be a finite non-negative number, not {value!r}"
        )
    return timeout


def _int(value: Any, default: int = 0) -> int:
    try:
        return int(value)
    except (TypeError, ValueError):
        return default


def _optional_int(value: Any) -> Optional[int]:
    if value is None:
        return None
    try:
        return int(value)
    except (TypeError, ValueError):
        return None


def _float(value: Any, default: float = 0.0) -> float:
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def _sequence(value: Any) -> Tuple[Any, ...]:
    if isinstance(value, (list, tuple)):
        return tuple(value)
    return ()


def _pair(value: Any, default: Tuple[int, int]) -> Tuple[int, int]:
    values = _sequence(value)
    if len(values) == 2:
        try:
            return int(values[0]), int(values[1])
        except (TypeError, ValueError):
            return default
    return default


__all__ = [
    "CHUNK_BYTES",
    "Measurement",
    "Ppk2",
    "Ppk2Capabilities",
    "Ppk2CaptureError",
    "Ppk2Capability",
    "Ppk2Conflict",
    "Ppk2Error",
    "Ppk2NotFound",
    "Ppk2Status",
    "Ppk2Timeout",
    "Ppk2Unavailable",
    "PortInfo",
    "translate_error",
]
