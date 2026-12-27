# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Local and remote backends, summary stats, and exporters for ``sdk.py ppk``.

Hardware backends (``lab.instruments.ppk2.backend.SerialPpk2Backend``) and ``numpy``
are imported lazily inside methods so loading ``ppk_ext`` never fails on a
minimal Python environment.
"""

from __future__ import annotations

import math
import time
from typing import Any
from typing import Callable
from typing import Dict
from typing import List
from typing import Mapping
from typing import Optional
from typing import Tuple

from sdk_py_actions.errors import UsageError

from .errors import InstrumentCliError
from .remote import DEFAULT_TTL
from .remote import lease_heartbeat
from .remote import open_leased_target
from .remote import resolve_info_testbed

SOURCE_MIN_MV = 800
SOURCE_MAX_MV = 5000
MAX_CYCLE_OFF_S = 30.0
SAMPLE_RATE_HZ = 100_000
FIRST_SAMPLE_TIMEOUT_S = 2.0
PPK2_FIXTURE = "ppk2"


def validate_voltage(voltage_mv: int) -> int:
    if isinstance(voltage_mv, bool) or not SOURCE_MIN_MV <= int(voltage_mv) <= SOURCE_MAX_MV:
        raise UsageError(
            f"--voltage must be between {SOURCE_MIN_MV} and {SOURCE_MAX_MV} mV, "
            f"got {voltage_mv!r}"
        )
    return int(voltage_mv)


def _validate_positive(value: float, name: str) -> float:
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise UsageError(f"{name} must be a positive finite number, got {value!r}")
    return number


def _validate_cycle_off(off_s: float) -> float:
    number = float(off_s)
    if not math.isfinite(number) or not 0.0 <= number <= MAX_CYCLE_OFF_S:
        raise UsageError(
            f"--off must be between 0 and {MAX_CYCLE_OFF_S:g} s, got {off_s!r}"
        )
    return number


def summarize_samples(
    samples_ua: Any,
    sample_rate_hz: int,
    *,
    voltage_mv: Optional[int],
    name: str,
    elapsed_s: Optional[float] = None,
    dropped: Optional[bool] = None,
    logic: Any = None,
) -> Dict[str, Any]:
    """Compute summary metrics from a calibrated microamp sample series."""
    import numpy as np

    arr = np.asarray(samples_ua, dtype=np.float64)
    count = int(arr.size)
    rate = int(sample_rate_hz)
    duration_s = count / float(rate) if rate > 0 else 0.0
    if count == 0:
        raise InstrumentCliError("PPK2 returned zero samples")
    if elapsed_s is not None:
        from lab.instruments.ppk2.base import MAX_SAMPLE_RATIO
        from lab.instruments.ppk2.base import MAX_TAIL_S
        from lab.instruments.ppk2.base import MIN_SAMPLE_RATIO

        elapsed = max(0.0, float(elapsed_s))
        if math.isfinite(elapsed):
            expected = int(round(elapsed * rate))
            if expected > 0 and not (
                MIN_SAMPLE_RATIO * expected
                <= count
                <= MAX_SAMPLE_RATIO * expected + MAX_TAIL_S * rate
            ):
                raise InstrumentCliError(
                    f"PPK2 returned {count} samples in {elapsed:.2f} s, expected "
                    f"about {expected}: samples were dropped or duplicated"
                )
    if not np.isfinite(arr).all():
        raise InstrumentCliError("PPK2 returned non-finite sample values")

    mean_ua = float(arr.mean())
    min_ua = float(arr.min())
    max_ua = float(arr.max())
    p50_ua = float(np.percentile(arr, 50))
    p95_ua = float(np.percentile(arr, 95))
    p99_ua = float(np.percentile(arr, 99))
    rms_ua = float(np.sqrt(np.mean(arr * arr)))
    charge_uah = mean_ua * duration_s / 3600.0
    energy_uwh = (
        charge_uah * (float(voltage_mv) / 1000.0)
        if voltage_mv is not None
        else None
    )
    return {
        "name": name,
        "voltage_mv": voltage_mv,
        "sample_rate_hz": rate,
        "samples": count,
        "duration_s": duration_s,
        "elapsed_s": float(elapsed_s) if elapsed_s is not None else duration_s,
        "dropped": dropped,
        "mean_ua": mean_ua,
        "min_ua": min_ua,
        "max_ua": max_ua,
        "p50_ua": p50_ua,
        "p95_ua": p95_ua,
        "p99_ua": p99_ua,
        "rms_ua": rms_ua,
        "charge_uah": charge_uah,
        "energy_uwh": energy_uwh,
        "digital_channels": 8 if logic is not None else 0,
    }


def write_csv(
    path: str,
    samples_ua: Any,
    sample_rate_hz: int,
    *,
    period_s: float = 0.001,
    logic: Any = None,
) -> str:
    """Write ``time_s,current_ua[,D0..D7]`` averaged over ``period_s`` windows."""
    import numpy as np

    period = _validate_positive(period_s, "--csv-period")
    samples = np.asarray(samples_ua, dtype=np.float32)
    if logic is not None and len(logic) != samples.size:
        raise InstrumentCliError(
            f"digital channel length ({len(logic)}) does not match samples ({samples.size})"
        )
    step = max(1, int(round(period * int(sample_rate_hz))))
    total = samples.size
    full = (total // step) * step
    rows = list(samples[:full].reshape(-1, step).mean(axis=1, dtype=np.float64)) if full else []
    if full < total:
        rows.append(float(samples[full:].mean(dtype=np.float64)))
    headers = ["time_s", "current_ua"] + [f"D{ch}" for ch in range(8)]
    try:
        with open(path, "w", encoding="utf-8", newline="\n") as handle:
            handle.write(",".join(headers if logic is not None else headers[:2]) + "\n")
            for index, value in enumerate(rows):
                start = index * step
                end = min(start + step, total)
                handle.write(f"{start / float(sample_rate_hz):.6f},{value:.3f}")
                if logic is not None:
                    levels = int(logic[end - 1])
                    for ch in range(8):
                        handle.write(f",{(levels >> ch) & 1}")
                handle.write("\n")
    except OSError as exc:
        raise InstrumentCliError(f"cannot write CSV {path}: {exc}") from exc
    return path


def write_ppk2(
    path: str,
    samples_ua: Any,
    sample_rate_hz: int,
    *,
    logic: Any = None,
) -> str:
    """Write a Nordic Power Profiler ``.ppk2`` session archive."""
    from lab.instruments.ppk2.file import save_ppk2

    try:
        save_ppk2(path, samples_ua, int(sample_rate_hz), logic=logic)
    except (ValueError, OSError) as exc:
        raise InstrumentCliError(f"cannot write PPK2 archive {path}: {exc}") from exc
    return path


def write_raw(path: str, samples_ua: Any) -> str:
    """Write calibrated microamp samples as little-endian float32 bytes."""
    import numpy as np

    arr = np.asarray(samples_ua, dtype="<f4")
    try:
        with open(path, "wb") as handle:
            handle.write(arr.tobytes())
    except OSError as exc:
        raise InstrumentCliError(f"cannot write raw samples {path}: {exc}") from exc
    return path


def convert_csv(csv_path: str, out_path: str) -> Dict[str, Any]:
    """Convert a ``time_s,current_ua[,D0..D7]`` CSV file to ``.ppk2``."""
    from lab.instruments.ppk2.file import convert_csv_to_ppk2

    try:
        convert_csv_to_ppk2(csv_path, out_path)
    except (ValueError, OSError) as exc:
        raise InstrumentCliError(
            f"cannot convert {csv_path} to {out_path}: {exc}"
        ) from exc
    return {"input": csv_path, "output": out_path}


def _default_ppk2_backend(port: str, voltage_mv: Optional[int] = None) -> Any:
    from lab.instruments.ppk2.backend import SerialPpk2Backend
    from lab.instruments.ppk2.base import Ppk2Options

    # Ppk2Options requires an int voltage_mv; SerialPpk2Backend.open() never
    # changes the rail on its own, and we only call set_voltage() when the
    # caller explicitly passes --voltage.
    options = Ppk2Options(
        port=port,
        voltage_mv=int(voltage_mv) if voltage_mv is not None else 3300,
    )
    return SerialPpk2Backend(options)


def _export_files(
    samples_ua: Any,
    sample_rate_hz: int,
    logic: Any,
    *,
    csv_path: Optional[str],
    csv_period: float,
    include_logic: bool,
    ppk2_path: Optional[str],
    raw_path: Optional[str],
) -> Dict[str, str]:
    exported: Dict[str, str] = {}
    if include_logic and logic is None:
        raise InstrumentCliError(
            "this capture has no digital channels; cannot export --include-logic"
        )
    if csv_path:
        exported["csv"] = write_csv(
            csv_path,
            samples_ua,
            sample_rate_hz,
            period_s=csv_period,
            logic=logic if include_logic else None,
        )
    if ppk2_path:
        exported["ppk2"] = write_ppk2(
            ppk2_path, samples_ua, sample_rate_hz, logic=logic
        )
    if raw_path:
        exported["raw"] = write_raw(raw_path, samples_ua)
    return exported


class LocalPpkBackend:
    """Drive a PPK2 plugged directly into this machine.

    Closing a local session only closes the serial handle; ``power_off()`` is
    never called implicitly so ``ppk on|voltage|cycle|measure`` leave the DUT
    powered until the user explicitly runs ``ppk off``.
    """

    def __init__(
        self,
        backend_factory: Optional[Callable[..., Any]] = None,
        sleeper: Callable[[float], None] = time.sleep,
    ) -> None:
        self._backend_factory = backend_factory or _default_ppk2_backend
        self._sleeper = sleeper

    def _build(self, port: str, voltage_mv: Optional[int] = None) -> Any:
        return self._backend_factory(port, voltage_mv)

    def info(self, port: str = "auto") -> Dict[str, Any]:
        backend = self._build(port)
        payload = dict(backend.capabilities())
        payload.setdefault("voltage_range_mv", [SOURCE_MIN_MV, SOURCE_MAX_MV])
        payload.setdefault("sample_rate_hz", SAMPLE_RATE_HZ)
        # PPK2 serial GET_METADATA does not expose the current switch state
        # across separate CLI invocations.
        payload["powered"] = None
        payload["mode"] = "local"
        return payload

    def status(self, port: str = "auto") -> Dict[str, Any]:
        backend = self._build(port)
        backend.open()
        try:
            caps = dict(backend.capabilities())
            voltage_mv = getattr(backend, "_voltage_mv", None)
            return {
                "mode": "local",
                "port": caps.get("port"),
                "calibrated": caps.get("calibrated"),
                # SerialPpk2Backend.open() resets _powered to False because
                # GET_METADATA has no switch-state field.
                "powered": None,
                "voltage_mv": voltage_mv,
                "digital_channels": int(caps.get("digital_channels", 0) or 0),
            }
        finally:
            backend.close()

    def power_on(
        self, port: str = "auto", voltage_mv: Optional[int] = None
    ) -> Dict[str, Any]:
        target_mv = validate_voltage(voltage_mv) if voltage_mv is not None else None
        backend = self._build(port, target_mv)
        backend.open()
        try:
            if target_mv is not None:
                backend.set_voltage(target_mv)
            backend.power_on()
            return {
                "mode": "local",
                "powered": True,
                "voltage_mv": (
                    target_mv
                    if target_mv is not None
                    else getattr(backend, "_voltage_mv", None)
                ),
            }
        finally:
            backend.close()

    def power_off(self, port: str = "auto") -> Dict[str, Any]:
        backend = self._build(port)
        backend.open()
        try:
            backend.power_off()
            return {"mode": "local", "powered": False}
        finally:
            backend.close()

    def set_voltage(self, voltage_mv: int, port: str = "auto") -> Dict[str, Any]:
        target_mv = validate_voltage(voltage_mv)
        backend = self._build(port, target_mv)
        backend.open()
        try:
            steps = backend.set_voltage(target_mv)
            return {
                "mode": "local",
                "voltage_mv": target_mv,
                "steps": steps,
            }
        finally:
            backend.close()

    def cycle(
        self,
        off_s: float = 1.0,
        voltage_mv: Optional[int] = None,
        port: str = "auto",
    ) -> Dict[str, Any]:
        duration = _validate_cycle_off(off_s)
        target_mv = validate_voltage(voltage_mv) if voltage_mv is not None else None
        backend = self._build(port, target_mv)
        backend.open()
        try:
            started = time.monotonic()
            backend.power_off()
            if duration > 0:
                self._sleeper(duration)
            if target_mv is not None:
                backend.set_voltage(target_mv)
            backend.power_on()
            return {
                "mode": "local",
                "powered": True,
                "cycle_s": time.monotonic() - started,
                "voltage_mv": (
                    target_mv
                    if target_mv is not None
                    else getattr(backend, "_voltage_mv", None)
                ),
            }
        finally:
            backend.close()

    def measure(
        self,
        seconds: float = 5.0,
        *,
        port: str = "auto",
        voltage_mv: Optional[int] = None,
        power_on: bool = False,
        name: str = "measure",
        csv_path: Optional[str] = None,
        csv_period: float = 0.001,
        include_logic: bool = False,
        ppk2_path: Optional[str] = None,
        raw_path: Optional[str] = None,
    ) -> Dict[str, Any]:
        duration = _validate_positive(seconds, "--seconds")
        target_mv = validate_voltage(voltage_mv) if voltage_mv is not None else None
        if include_logic and not csv_path:
            raise UsageError("--include-logic requires --csv")
        if csv_path:
            _validate_positive(csv_period, "--csv-period")
        backend = self._build(port, target_mv)
        backend.open()
        try:
            if target_mv is not None:
                backend.set_voltage(target_mv)
            if power_on:
                backend.power_on()
            effective_mv = (
                target_mv
                if target_mv is not None
                else getattr(backend, "_voltage_mv", None)
            )
            backend.start_capture(limit_s=duration)
            stop_attempted = False
            try:
                wait_for_sampling = getattr(backend, "wait_for_sampling", None)
                if callable(wait_for_sampling):
                    first_at = wait_for_sampling(FIRST_SAMPLE_TIMEOUT_S)
                    if first_at is None:
                        raise InstrumentCliError(
                            f"PPK2 produced no samples within {FIRST_SAMPLE_TIMEOUT_S:g} s"
                        )
                try:
                    self._sleeper(duration)
                except KeyboardInterrupt:
                    pass
                stop_attempted = True
                capture = backend.stop_capture()
            finally:
                if not stop_attempted:
                    try:
                        backend.stop_capture()
                    except Exception:  # noqa: BLE001 - preserve primary error
                        pass
            summary = summarize_samples(
                capture.samples,
                capture.sample_rate_hz,
                voltage_mv=effective_mv,
                name=name,
                elapsed_s=capture.elapsed_s,
                dropped=capture.dropped,
                logic=capture.logic,
            )
            exported = _export_files(
                capture.samples,
                capture.sample_rate_hz,
                capture.logic,
                csv_path=csv_path,
                csv_period=csv_period,
                include_logic=include_logic,
                ppk2_path=ppk2_path,
                raw_path=raw_path,
            )
            summary["mode"] = "local"
            summary["exported"] = exported
            return summary
        finally:
            backend.close()


class RemotePpkBackend:
    """Drive a PPK2 attached to a Lab Agent under the shared debug lease."""

    def __init__(
        self,
        *,
        debug_client_factory: Optional[Callable[..., Any]] = None,
        lab_client_factory: Optional[Callable[..., Any]] = None,
    ) -> None:
        self._debug_client_factory = debug_client_factory
        self._lab_client_factory = lab_client_factory

    def _ppk(self, lab_client: Any, testbed_id: str) -> Any:
        from lab.instruments.ppk2.client import Ppk2

        return Ppk2(lab_client, testbed_id)

    def info(
        self,
        agent_url: str,
        platform: Optional[str] = None,
        testbed_id: Optional[str] = None,
        *,
        allow_remote: bool = False,
    ) -> Dict[str, Any]:
        from lab.runner.agent_client import LabAgentClient

        chosen_id, entry = resolve_info_testbed(
            agent_url,
            PPK2_FIXTURE,
            platform=platform,
            testbed_id=testbed_id,
            allow_remote=allow_remote,
            debug_client_factory=self._debug_client_factory,
        )
        lab_client = (
            self._lab_client_factory(agent_url, timeout=60.0)
            if self._lab_client_factory is not None
            else LabAgentClient(agent_url, timeout=60.0)
        )
        caps = self._ppk(lab_client, chosen_id).capabilities()
        return {
            "mode": "remote",
            "agent_url": agent_url,
            "testbed_id": chosen_id,
            "platform": entry.get("platform"),
            "supported": caps.supported,
            "reason": caps.reason,
            "backend": caps.backend,
            "port": caps.port,
            "ports": [{"port": p.port, "description": p.description} for p in caps.ports],
            "voltage_range_mv": list(caps.voltage_range_mv),
            "sample_rate_hz": caps.sample_rate_hz,
            "digital_channels": caps.digital_channels,
            "calibrated": caps.calibrated,
            "powered": caps.powered,
            "max_capture_s": caps.max_capture_s,
        }

    def _lease(
        self,
        agent_url: str,
        platform: Optional[str],
        testbed_id: Optional[str],
        *,
        ttl: int,
        accept_firmware_change: bool,
        allow_remote: bool,
        warn: Optional[Callable[[str], None]],
    ) -> Tuple[Any, Any, Any]:
        return open_leased_target(
            agent_url,
            platform,
            testbed_id,
            ttl=ttl,
            accept_firmware_change=accept_firmware_change,
            allow_remote=allow_remote,
            warn=warn,
            debug_client_factory=self._debug_client_factory,
            lab_client_factory=self._lab_client_factory,
        )

    def status(
        self,
        agent_url: str,
        platform: Optional[str] = None,
        testbed_id: Optional[str] = None,
        *,
        ttl: int = DEFAULT_TTL,
        accept_firmware_change: bool = False,
        allow_remote: bool = False,
        warn: Optional[Callable[[str], None]] = None,
    ) -> Dict[str, Any]:
        _dc, target, lab_client = self._lease(
            agent_url, platform, testbed_id,
            ttl=ttl, accept_firmware_change=accept_firmware_change,
            allow_remote=allow_remote, warn=warn,
        )
        st = self._ppk(lab_client, target.testbed_id).status()
        return {
            "mode": "remote",
            "agent_url": agent_url,
            "testbed_id": target.testbed_id,
            "port": st.port,
            "powered": st.powered,
            "voltage_mv": st.voltage_mv,
            "measuring": st.measuring,
            "since": st.since,
        }

    def power_on(
        self,
        agent_url: str,
        platform: Optional[str] = None,
        testbed_id: Optional[str] = None,
        *,
        voltage_mv: Optional[int] = None,
        ttl: int = DEFAULT_TTL,
        accept_firmware_change: bool = False,
        allow_remote: bool = False,
        warn: Optional[Callable[[str], None]] = None,
    ) -> Dict[str, Any]:
        target_mv = validate_voltage(voltage_mv) if voltage_mv is not None else None
        _dc, target, lab_client = self._lease(
            agent_url, platform, testbed_id,
            ttl=ttl, accept_firmware_change=accept_firmware_change,
            allow_remote=allow_remote, warn=warn,
        )
        ppk = self._ppk(lab_client, target.testbed_id)
        if target_mv is not None:
            ppk.set_voltage(target_mv)
        ppk.on()
        return {
            "mode": "remote",
            "testbed_id": target.testbed_id,
            "powered": True,
            "voltage_mv": target_mv,
        }

    def power_off(
        self,
        agent_url: str,
        platform: Optional[str] = None,
        testbed_id: Optional[str] = None,
        *,
        ttl: int = DEFAULT_TTL,
        accept_firmware_change: bool = False,
        allow_remote: bool = False,
        warn: Optional[Callable[[str], None]] = None,
    ) -> Dict[str, Any]:
        _dc, target, lab_client = self._lease(
            agent_url, platform, testbed_id,
            ttl=ttl, accept_firmware_change=accept_firmware_change,
            allow_remote=allow_remote, warn=warn,
        )
        self._ppk(lab_client, target.testbed_id).off()
        return {
            "mode": "remote",
            "testbed_id": target.testbed_id,
            "powered": False,
        }

    def set_voltage(
        self,
        voltage_mv: int,
        agent_url: str,
        platform: Optional[str] = None,
        testbed_id: Optional[str] = None,
        *,
        ttl: int = DEFAULT_TTL,
        accept_firmware_change: bool = False,
        allow_remote: bool = False,
        warn: Optional[Callable[[str], None]] = None,
    ) -> Dict[str, Any]:
        target_mv = validate_voltage(voltage_mv)
        _dc, target, lab_client = self._lease(
            agent_url, platform, testbed_id,
            ttl=ttl, accept_firmware_change=accept_firmware_change,
            allow_remote=allow_remote, warn=warn,
        )
        self._ppk(lab_client, target.testbed_id).set_voltage(target_mv)
        return {
            "mode": "remote",
            "testbed_id": target.testbed_id,
            "voltage_mv": target_mv,
        }

    def cycle(
        self,
        agent_url: str,
        platform: Optional[str] = None,
        testbed_id: Optional[str] = None,
        *,
        off_s: float = 1.0,
        voltage_mv: Optional[int] = None,
        ttl: int = DEFAULT_TTL,
        accept_firmware_change: bool = False,
        allow_remote: bool = False,
        warn: Optional[Callable[[str], None]] = None,
    ) -> Dict[str, Any]:
        duration = _validate_cycle_off(off_s)
        target_mv = validate_voltage(voltage_mv) if voltage_mv is not None else None
        _dc, target, lab_client = self._lease(
            agent_url, platform, testbed_id,
            ttl=ttl, accept_firmware_change=accept_firmware_change,
            allow_remote=allow_remote, warn=warn,
        )
        ppk = self._ppk(lab_client, target.testbed_id)
        if target_mv is not None:
            # Cut power before changing the rail so the DUT is never exposed
            # to a live voltage step (matches LocalPpkBackend.cycle()).
            ppk.off()
            ppk.set_voltage(target_mv)
        ppk.cycle(duration)
        return {
            "mode": "remote",
            "testbed_id": target.testbed_id,
            "powered": True,
            "cycle_s": duration,
            "voltage_mv": target_mv,
        }

    def measure(
        self,
        agent_url: str,
        platform: Optional[str] = None,
        testbed_id: Optional[str] = None,
        *,
        seconds: float = 5.0,
        voltage_mv: Optional[int] = None,
        power_on: bool = False,
        name: str = "measure",
        csv_path: Optional[str] = None,
        csv_period: float = 0.001,
        include_logic: bool = False,
        ppk2_path: Optional[str] = None,
        raw_path: Optional[str] = None,
        ttl: int = DEFAULT_TTL,
        accept_firmware_change: bool = False,
        allow_remote: bool = False,
        warn: Optional[Callable[[str], None]] = None,
    ) -> Dict[str, Any]:
        duration = _validate_positive(seconds, "--seconds")
        target_mv = validate_voltage(voltage_mv) if voltage_mv is not None else None
        want_samples = bool(csv_path or ppk2_path or raw_path)
        if include_logic and not csv_path:
            raise UsageError("--include-logic requires --csv")
        if csv_path:
            _validate_positive(csv_period, "--csv-period")
        debug_client, target, lab_client = self._lease(
            agent_url, platform, testbed_id,
            ttl=ttl, accept_firmware_change=accept_firmware_change,
            allow_remote=allow_remote, warn=warn,
        )
        ppk = self._ppk(lab_client, target.testbed_id)
        failed = False
        try:
            if target_mv is not None:
                ppk.set_voltage(target_mv)
            if power_on:
                ppk.on()
            with lease_heartbeat(debug_client, target, ttl, warn=warn):
                timeout = max(30.0, duration + 30.0)
                # Let the agent's _limit_watch anchor the duration at the
                # first sample instead of racing it with a client-side stop.
                measurement = ppk.measure_for(
                    duration,
                    name=name,
                    retain_samples=want_samples,
                    timeout=timeout,
                )
                exported: Dict[str, str] = {}
                if want_samples:
                    samples = measurement.load_samples()
                    logic = measurement.load_logic()
                    exported = _export_files(
                        samples,
                        measurement.sample_rate_hz,
                        logic,
                        csv_path=csv_path,
                        csv_period=csv_period,
                        include_logic=include_logic,
                        ppk2_path=ppk2_path,
                        raw_path=raw_path,
                    )
            return {
                "mode": "remote",
                "testbed_id": target.testbed_id,
                "name": measurement.name,
                "voltage_mv": measurement.voltage_mv,
                "sample_rate_hz": measurement.sample_rate_hz,
                "samples": measurement.samples,
                "duration_s": measurement.duration_s,
                "elapsed_s": measurement.elapsed_s,
                "dropped": measurement.dropped,
                "mean_ua": measurement.mean_ua,
                "min_ua": measurement.min_ua,
                "max_ua": measurement.max_ua,
                "p50_ua": measurement.p50_ua,
                "p99_ua": measurement.p99_ua,
                "rms_ua": measurement.rms_ua,
                "charge_uah": measurement.charge_uah,
                "energy_uwh": measurement.energy_uwh,
                "digital_channels": measurement.digital_channels,
                "exported": exported,
            }
        except BaseException:
            failed = True
            raise
        finally:
            try:
                ppk.close()
            except Exception as close_exc:  # noqa: BLE001 - preserve primary error
                if not failed:
                    raise
                if warn is not None:
                    warn(f"warning: failed to close capture token: {close_exc}")


# -- text formatters ---------------------------------------------------------


def _format_powered(value: Any) -> str:
    if value is None:
        return "unknown"
    return "on" if value else "off"


def _format_calibrated(value: Any) -> str:
    if value is True:
        return "yes"
    if value is False:
        return "no"
    return str(value)


def format_info(payload: Mapping[str, Any]) -> str:
    lines: List[str] = []
    if payload.get("testbed_id"):
        lines.append(
            f"testbed   : {payload['testbed_id']} ({payload.get('platform') or '?'})"
        )
    supported = "yes" if payload.get("supported") else "no"
    lines.append(f"supported : {supported}")
    if payload.get("reason"):
        lines.append(f"reason    : {payload['reason']}")
    lines.append(f"backend   : {payload.get('backend') or '?'}")
    lines.append(f"port      : {payload.get('port') or 'none'}")
    vrange = payload.get("voltage_range_mv")
    if vrange:
        lines.append(f"voltage   : {vrange[0]}-{vrange[1]} mV")
    if payload.get("sample_rate_hz"):
        lines.append(f"rate      : {payload['sample_rate_hz']} Hz")
    lines.append(f"digital   : {payload.get('digital_channels', 0)} ch")
    if payload.get("calibrated") is not None:
        lines.append(f"calibrated: {_format_calibrated(payload['calibrated'])}")
    lines.append(f"powered   : {_format_powered(payload.get('powered'))}")
    return "\n".join(lines)


def format_status(payload: Mapping[str, Any]) -> str:
    lines: List[str] = []
    if payload.get("testbed_id"):
        lines.append(f"testbed   : {payload['testbed_id']}")
    lines.append(f"port      : {payload.get('port') or 'none'}")
    lines.append(f"powered   : {_format_powered(payload.get('powered'))}")
    mv = payload.get("voltage_mv")
    lines.append(f"voltage   : {mv} mV" if mv is not None else "voltage   : unknown")
    if payload.get("calibrated") is not None:
        lines.append(f"calibrated: {_format_calibrated(payload['calibrated'])}")
    return "\n".join(lines)


def format_measure(payload: Mapping[str, Any]) -> str:
    lines = [
        f"name      : {payload.get('name', 'measure')}",
        f"samples   : {payload['samples']} @ {payload['sample_rate_hz']} Hz ({payload['duration_s']:.3f} s)",
    ]
    if payload.get("voltage_mv") is not None:
        lines.append(f"voltage   : {payload['voltage_mv']} mV")
    lines.extend(
        [
            f"mean      : {payload['mean_ua']:.2f} uA",
            f"min / max : {payload['min_ua']:.2f} / {payload['max_ua']:.2f} uA",
            f"p50 / p99 : {payload['p50_ua']:.2f} / {payload['p99_ua']:.2f} uA",
            f"rms       : {payload['rms_ua']:.2f} uA",
            f"charge    : {payload['charge_uah']:.4f} uAh",
        ]
    )
    if payload.get("energy_uwh") is not None:
        lines.append(f"energy    : {payload['energy_uwh']:.4f} uWh")
    if payload.get("dropped") is True:
        lines.append("warning   : dropped samples detected")
    for kind, path in (payload.get("exported") or {}).items():
        lines.append(f"saved {kind:<4}: {path}")
    return "\n".join(lines)
