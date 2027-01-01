# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Local, persistent-session, remote, and offline logic for ``sdk.py ppk``.

Hardware backends (``lab.instruments.ppk2.backend.SerialPpk2Backend``),
``numpy``, and ``PIL`` are imported lazily inside functions/methods so loading
``ppk_ext`` never fails on a minimal Python environment.
"""

from __future__ import annotations

from contextlib import contextmanager
from datetime import datetime
from datetime import timezone
import json
import math
import os
import re
import shutil
import tempfile
import time
from typing import Any
from typing import Callable
from typing import Dict
from typing import Iterator
from typing import List
from typing import Mapping
from typing import Optional
from typing import Sequence
from typing import Tuple
from urllib.parse import urlsplit
from urllib.parse import urlunsplit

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
DEFAULT_IDLE_TIMEOUT_S = 1800.0
DEFAULT_MAX_RECORD_S = 600.0
DEFAULT_SAVE_FORMATS = ("ppk2", "json", "csv")
PPK2_FIXTURE = "ppk2"
MAX_META_KV_PAIRS = 64
MAX_META_KEY_LEN = 128
MAX_META_VALUE_LEN = 1024
MAX_MARK_NAME_LEN = 256
MAX_MARK_NOTE_LEN = 1024
MAX_STATE_JSON_BYTES = 1 * 1024 * 1024
MAX_PLOT_DIM = 8192

_MEASURE_TOKEN_URL_RE = re.compile(
    r"(/ppk2/measure/)(?!start(?=[/?#\s'\"<>]|$))[^/?#\s'\"<>]+"
)
_TOKEN_KV_RE = re.compile(
    r"(\btoken\s*[:=]\s*['\"]?|\btoken\s+['\"])([A-Za-z0-9._-]+)", re.IGNORECASE
)
_CAPTURE_QUOTED_RE = re.compile(
    r"(\bcapture\s+['\"])([A-Za-z0-9._-]{4,})(['\"])", re.IGNORECASE
)
_WAIT_CAPTURE_RE = re.compile(
    r"(\bwait answer for capture\s+)([A-Za-z0-9._-]+)", re.IGNORECASE
)
_CAPTURE_STATE_RE = re.compile(
    r"(\bcapture\s+)([A-Za-z0-9._-]+)(?=\s+(?:is still stopping|ended in state|finished without))",
    re.IGNORECASE,
)


def redact_tokens(text: str, extra_tokens: Sequence[str] = ()) -> str:
    """Redact remote capture tokens from error and warning text."""
    out = str(text)
    for tok in extra_tokens:
        if tok and len(str(tok)) >= 4:
            out = out.replace(str(tok), "<redacted>")
    out = _MEASURE_TOKEN_URL_RE.sub(r"\1<redacted>", out)
    out = _TOKEN_KV_RE.sub(r"\1<redacted>", out)
    out = _CAPTURE_QUOTED_RE.sub(r"\1<redacted>\3", out)
    out = _WAIT_CAPTURE_RE.sub(r"\1<redacted>", out)
    out = _CAPTURE_STATE_RE.sub(r"\1<redacted>", out)
    return out


def _reraise_redacted_remote_error(
    exc: BaseException, extra_tokens: Sequence[str] = ()
) -> None:
    from lab.agent.errors import LabAgentError as AgentSideError
    from lab.instruments.ppk2.errors import Ppk2Error

    if isinstance(exc, (Ppk2Error, AgentSideError)):
        raise InstrumentCliError(redact_tokens(str(exc), extra_tokens)) from exc
    raise exc


def _sanitize_agent_url(agent_url: str) -> str:
    """Strip URL userinfo and lowercase scheme/host for keys, storage, and output."""
    raw = str(agent_url).strip().rstrip("/")
    parts = urlsplit(raw)
    if not parts.scheme or not parts.netloc:
        return raw
    host = parts.hostname or ""
    if ":" in host and not host.startswith("["):
        host = f"[{host}]"
    netloc = host.lower()
    if parts.port is not None:
        netloc = f"{netloc}:{parts.port}"
    return urlunsplit((parts.scheme.lower(), netloc, parts.path.rstrip("/"), parts.query, ""))


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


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


def _validate_non_negative(value: float, name: str) -> float:
    number = float(value)
    if not math.isfinite(number) or number < 0:
        raise UsageError(f"{name} must be a non-negative finite number, got {value!r}")
    return number


def _validate_cycle_off(off_s: float) -> float:
    number = float(off_s)
    if not math.isfinite(number) or not 0.0 <= number <= MAX_CYCLE_OFF_S:
        raise UsageError(
            f"--off must be between 0 and {MAX_CYCLE_OFF_S:g} s, got {off_s!r}"
        )
    return number


def _validate_name(name: str) -> str:
    from lab.instruments.ppk2.daemon import validate_capture_name

    try:
        return validate_capture_name(name)
    except ValueError as exc:
        raise UsageError(str(exc)) from exc


def parse_formats(
    formats_str: Optional[str], *, raw_flag: bool = False
) -> Tuple[str, ...]:
    """Parse comma-separated export formats and optionally append ``raw``."""
    raw_items = (
        [item.strip().lower() for item in formats_str.split(",") if item.strip()]
        if formats_str
        else list(DEFAULT_SAVE_FORMATS)
    )
    if raw_flag and "raw" not in raw_items:
        raw_items.append("raw")
    allowed = {"ppk2", "json", "csv", "raw"}
    unknown = sorted(set(raw_items) - allowed)
    if unknown:
        raise UsageError(
            f"unsupported export format(s): {', '.join(unknown)} "
            f"(expected subset of: {', '.join(sorted(allowed))})"
        )
    if not raw_items:
        raise UsageError("--formats must specify at least one format")
    return tuple(raw_items)


def parse_kv_pairs(pairs: Sequence[str], flag_name: str) -> Dict[str, str]:
    """Parse repeatable ``key=value`` CLI options into a dictionary."""
    result: Dict[str, str] = {}
    for entry in pairs:
        if "=" not in entry:
            raise UsageError(f"{flag_name} expects KEY=VALUE, got {entry!r}")
        key, val = entry.split("=", 1)
        key = key.strip()
        val = val.strip()
        if not key:
            raise UsageError(f"{flag_name} key must not be empty in {entry!r}")
        if len(key) > MAX_META_KEY_LEN:
            raise UsageError(
                f"{flag_name} key length exceeds {MAX_META_KEY_LEN}: {key[:32]!r}..."
            )
        if len(val) > MAX_META_VALUE_LEN:
            raise UsageError(
                f"{flag_name} value for {key!r} exceeds {MAX_META_VALUE_LEN} chars"
            )
        result[key] = val
        if len(result) > MAX_META_KV_PAIRS:
            raise UsageError(
                f"{flag_name} accepts at most {MAX_META_KV_PAIRS} key=value pairs"
            )
    return result


def _validate_probe_params(
    *,
    seconds: float,
    threshold_ua: float,
    merge_gap_ms: float,
    min_ua: Optional[float],
    max_ua: Optional[float],
    expect_pulses: Optional[int],
) -> float:
    duration = _validate_positive(seconds, "--seconds")
    if not math.isfinite(float(threshold_ua)) or float(threshold_ua) < 0:
        raise UsageError(
            f"--threshold-ua must be a non-negative finite number, got {threshold_ua!r}"
        )
    _validate_non_negative(merge_gap_ms, "--merge-gap-ms")
    if min_ua is not None and not math.isfinite(float(min_ua)):
        raise UsageError(f"--min-ua must be finite, got {min_ua!r}")
    if max_ua is not None and not math.isfinite(float(max_ua)):
        raise UsageError(f"--max-ua must be finite, got {max_ua!r}")
    if min_ua is not None and max_ua is not None and float(min_ua) > float(max_ua):
        raise UsageError("--min-ua must not exceed --max-ua")
    if expect_pulses is not None and (isinstance(expect_pulses, bool) or int(expect_pulses) < 0):
        raise UsageError(f"--expect-pulses must be >= 0, got {expect_pulses!r}")
    return duration


def _validate_mark_fields(name: str, note: Optional[str]) -> Tuple[str, Optional[str]]:
    clean_name = str(name).strip()
    if not clean_name:
        raise UsageError("mark --name must not be empty")
    if len(clean_name) > MAX_MARK_NAME_LEN:
        raise UsageError(f"mark --name exceeds {MAX_MARK_NAME_LEN} chars")
    clean_note = str(note) if note is not None else None
    if clean_note is not None and len(clean_note) > MAX_MARK_NOTE_LEN:
        raise UsageError(f"mark --note exceeds {MAX_MARK_NOTE_LEN} chars")
    return clean_name, clean_note


def parse_digital_list(raw: Optional[str]) -> Tuple[str, ...]:
    """Parse comma-separated digital channels (``D0,D1`` or ``0,1``)."""
    if not raw:
        return ()
    out: List[str] = []
    for item in raw.split(","):
        token = item.strip().upper()
        if not token:
            continue
        idx_str = token[1:] if token.startswith("D") else token
        try:
            idx = int(idx_str)
        except ValueError as exc:
            raise UsageError(f"invalid digital channel {item!r} (expected D0..D7)") from exc
        if not 0 <= idx <= 7:
            raise UsageError(f"digital channel out of range D0..D7: {item!r}")
        name = f"D{idx}"
        if name not in out:
            out.append(name)
    return tuple(out)


def build_trigger_config(
    *,
    trigger_current_ua: Optional[float] = None,
    trigger_digital: Optional[str] = None,
    edge: str = "rising",
    hysteresis_ua: float = 0.0,
    pre_trigger_ms: float = 5.0,
    post_trigger_ms: float = 20.0,
    timeout_s: float = 10.0,
    repeat: int = 1,
) -> Optional[Dict[str, Any]]:
    """Validate and assemble trigger configuration, or return ``None``."""
    if trigger_current_ua is not None and trigger_digital is not None:
        raise UsageError(
            "give --trigger-current-ua or --trigger, not both"
        )
    if trigger_current_ua is None and trigger_digital is None:
        return None
    _validate_non_negative(pre_trigger_ms, "--pre-trigger-ms")
    _validate_positive(post_trigger_ms, "--post-trigger-ms")
    _validate_positive(timeout_s, "--trigger-timeout")
    _validate_non_negative(hysteresis_ua, "--trigger-hysteresis-ua")
    if repeat < 1:
        raise UsageError(f"--repeat must be >= 1, got {repeat!r}")
    norm_edge = str(edge).strip().lower()
    if norm_edge not in ("rising", "falling", "both"):
        raise UsageError(f"--edge must be rising, falling, or both, got {edge!r}")
    cfg: Dict[str, Any] = {
        "edge": norm_edge,
        "pre_trigger_ms": float(pre_trigger_ms),
        "post_trigger_ms": float(post_trigger_ms),
        "timeout_s": float(timeout_s),
        "repeat": int(repeat),
    }
    if trigger_current_ua is not None:
        if not math.isfinite(float(trigger_current_ua)):
            raise UsageError(
                f"--trigger-current-ua must be finite, got {trigger_current_ua!r}"
            )
        cfg["kind"] = "current"
        cfg["threshold_ua"] = float(trigger_current_ua)
        cfg["hysteresis_ua"] = float(hysteresis_ua)
    else:
        parsed = parse_digital_list(trigger_digital)
        if len(parsed) != 1:
            raise UsageError(
                f"--trigger expects a single channel (D0..D7), got {trigger_digital!r}"
            )
        cfg["kind"] = "digital"
        cfg["channel"] = int(parsed[0][1:])
    return cfg


def _wrap_daemon_error(exc: BaseException) -> InstrumentCliError:
    return InstrumentCliError(str(exc))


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
    charge_uc = float(arr.sum()) / float(rate) if rate > 0 else 0.0
    charge_uah = mean_ua * duration_s / 3600.0
    energy_uj = (
        charge_uc * (float(voltage_mv) / 1000.0)
        if voltage_mv is not None
        else None
    )
    energy_uwh = (
        charge_uah * (float(voltage_mv) / 1000.0)
        if voltage_mv is not None
        else None
    )
    return {
        "name": name,
        "voltage_mv": voltage_mv,
        "voltage_known": voltage_mv is not None,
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
        "charge_uc": charge_uc,
        "charge_uah": charge_uah,
        "energy_uj": energy_uj,
        "energy_uwh": energy_uwh,
        "digital_channels": 8 if logic is not None else 0,
    }


def _atomic_write_bytes(path: str, write_fn: Callable[[Any], None], *, mode: str = "wb") -> str:
    from lab.instruments.ppk2.daemon import PpkDaemonError
    from lab.instruments.ppk2.daemon import _check_no_redirect_chain
    from lab.instruments.ppk2.daemon import _reject_windows_unc_or_device

    abs_path = os.path.abspath(path)
    parent = os.path.dirname(abs_path) or "."
    try:
        _reject_windows_unc_or_device(abs_path)
        _check_no_redirect_chain(abs_path)
    except (PpkDaemonError, ValueError, OSError) as exc:
        raise InstrumentCliError(f"unsafe output path {path}: {exc}") from exc
    if not os.path.isdir(parent):
        raise InstrumentCliError(f"parent directory does not exist: {parent}")
    fd, tmp = tempfile.mkstemp(prefix=".ppk-out-", suffix=".tmp", dir=parent)
    try:
        open_kwargs: Dict[str, Any] = {}
        if "b" not in mode:
            open_kwargs["encoding"] = "utf-8"
            open_kwargs["newline"] = "\n"
        with os.fdopen(fd, mode, **open_kwargs) as handle:
            write_fn(handle)
        os.replace(tmp, abs_path)
    except BaseException:
        try:
            os.remove(tmp)
        except OSError:
            pass
        raise
    return path


def _validate_output_target(path: str) -> str:
    from lab.instruments.ppk2.daemon import PpkDaemonError
    from lab.instruments.ppk2.daemon import _check_no_redirect_chain
    from lab.instruments.ppk2.daemon import _reject_windows_unc_or_device

    abs_path = os.path.abspath(path)
    try:
        _reject_windows_unc_or_device(abs_path)
        _check_no_redirect_chain(abs_path)
    except (PpkDaemonError, ValueError, OSError) as exc:
        raise InstrumentCliError(f"unsafe output path {path}: {exc}") from exc
    return abs_path


def _atomic_copy_file(src: str, dst: str) -> str:
    def _copy(out_handle: Any) -> None:
        with open(src, "rb") as in_handle:
            shutil.copyfileobj(in_handle, out_handle)

    try:
        return _atomic_write_bytes(dst, _copy, mode="wb")
    except OSError as exc:
        raise InstrumentCliError(f"cannot write {dst}: {exc}") from exc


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

    def _emit(handle: Any) -> None:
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

    try:
        return _atomic_write_bytes(path, _emit, mode="w")
    except OSError as exc:
        raise InstrumentCliError(f"cannot write CSV {path}: {exc}") from exc


def write_ppk2(
    path: str,
    samples_ua: Any,
    sample_rate_hz: int,
    *,
    logic: Any = None,
) -> str:
    """Write a Nordic Power Profiler ``.ppk2`` session archive."""
    from lab.instruments.ppk2.file import save_ppk2

    _validate_output_target(path)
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
        return _atomic_write_bytes(path, lambda h: h.write(arr.tobytes()), mode="wb")
    except OSError as exc:
        raise InstrumentCliError(f"cannot write raw samples {path}: {exc}") from exc


def convert_csv(csv_path: str, out_path: str) -> Dict[str, Any]:
    """Convert a ``time_s,current_ua[,D0..D7]`` CSV file to ``.ppk2``."""
    from lab.instruments.ppk2.file import convert_csv_to_ppk2

    _validate_output_target(out_path)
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


# -- remote capture state ----------------------------------------------------


def _remote_state_path() -> str:
    override = os.environ.get("SIFLI_PPK_REMOTE_STATE")
    if override and override.strip():
        return os.path.abspath(override.strip())
    return os.path.join(os.path.expanduser("~"), ".sifli", "ppk-remote-captures.json")


def _remote_key(agent_url: str, testbed_id: str) -> str:
    return f"{_sanitize_agent_url(agent_url)}|{testbed_id}"


def _read_json_file_bounded(path: str, *, max_bytes: int = MAX_STATE_JSON_BYTES, base: Optional[str] = None) -> Any:
    from lab.instruments.ppk2.daemon import _check_no_redirect_chain
    from lab.instruments.ppk2.daemon import _open_no_redirect

    _check_no_redirect_chain(path, base=base)
    fd = _open_no_redirect(path, os.O_RDONLY)
    with os.fdopen(fd, "rb") as handle:
        raw = handle.read(max_bytes + 1)
    if len(raw) > max_bytes:
        raise InstrumentCliError(f"JSON file exceeds size limit ({max_bytes} bytes): {path}")
    return json.loads(raw.decode("utf-8"))


@contextmanager
def _locked_remote_captures(
    *, create_if_missing: bool = True
) -> Iterator[Dict[str, Dict[str, Any]]]:
    from lab.instruments.ppk2.daemon import PpkDaemonError
    from lab.instruments.ppk2.daemon import _check_no_redirect_chain
    from lab.instruments.ppk2.daemon import _ensure_safe_dir
    from lab.instruments.ppk2.daemon import _open_no_redirect
    from lab.instruments.ppk2.daemon import _reject_windows_unc_or_device

    path = _remote_state_path()
    try:
        _reject_windows_unc_or_device(path)
    except ValueError as exc:
        raise InstrumentCliError(str(exc)) from exc
    if not create_if_missing and not os.path.lexists(path):
        yield {}
        return
    directory = os.path.dirname(path) or "."
    try:
        _check_no_redirect_chain(path)
        directory = _ensure_safe_dir(directory, mode=0o700)
        lock_path = path + ".lock"
        _check_no_redirect_chain(lock_path, base=directory)
        lock_fd = _open_no_redirect(
            lock_path,
            os.O_RDWR | os.O_CREAT | getattr(os, "O_BINARY", 0),
            mode=0o600,
        )
    except (PpkDaemonError, ValueError, OSError) as exc:
        raise InstrumentCliError(f"cannot access remote capture state: {exc}") from exc

    with os.fdopen(lock_fd, "r+b") as lock_handle:
        if os.name == "nt":
            import msvcrt

            lock_handle.seek(0)
            if os.fstat(lock_handle.fileno()).st_size == 0:
                lock_handle.write(b"\0")
                lock_handle.flush()
            lock_handle.seek(0)
            msvcrt.locking(lock_handle.fileno(), msvcrt.LK_LOCK, 1)
        else:
            import fcntl

            fcntl.flock(lock_handle.fileno(), fcntl.LOCK_EX)
        try:
            file_existed = False
            try:
                doc = _read_json_file_bounded(path, base=directory)
                file_existed = True
            except FileNotFoundError:
                doc = {"version": 1, "captures": {}}
            except (PpkDaemonError, ValueError, OSError) as exc:
                raise InstrumentCliError(
                    f"cannot read remote capture state {path}: {exc}"
                ) from exc
            if not isinstance(doc, dict):
                raise InstrumentCliError(
                    f"remote capture state {path} must contain a JSON object"
                )
            raw_captures = doc.get("captures")
            if raw_captures is None:
                captures: Dict[str, Dict[str, Any]] = {}
            elif isinstance(raw_captures, dict):
                captures = dict(raw_captures)
            else:
                raise InstrumentCliError(
                    f"remote capture state {path} has invalid 'captures' field"
                )
            before_json = json.dumps(
                {"version": 1, "captures": captures}, indent=2, sort_keys=True
            )
            yield captures
            after_json = json.dumps(
                {"version": 1, "captures": captures}, indent=2, sort_keys=True
            )
            if after_json == before_json and (file_existed or not captures):
                return
            fd, tmp = tempfile.mkstemp(prefix=".ppk-rem-", suffix=".tmp", dir=directory)
            try:
                with os.fdopen(fd, "w", encoding="utf-8") as handle:
                    if os.name != "nt":
                        os.fchmod(handle.fileno(), 0o600)
                    handle.write(after_json)
                    handle.write("\n")
                os.replace(tmp, path)
            except BaseException:
                try:
                    os.remove(tmp)
                except OSError:
                    pass
                raise
        finally:
            if os.name == "nt":
                import msvcrt

                lock_handle.seek(0)
                msvcrt.locking(lock_handle.fileno(), msvcrt.LK_UNLCK, 1)
            else:
                import fcntl

                fcntl.flock(lock_handle.fileno(), fcntl.LOCK_UN)


# -- local backend (Option A: explicit session + implicit on/off daemon) -----


class LocalPpkBackend:
    """Drive a PPK2 plugged directly into this machine (direct or via daemon)."""

    def __init__(
        self,
        backend_factory: Optional[Callable[..., Any]] = None,
        sleeper: Callable[[float], None] = time.sleep,
        *,
        session_dir: Optional[str] = None,
        use_daemon: Optional[bool] = None,
    ) -> None:
        self._backend_factory = backend_factory or _default_ppk2_backend
        self._sleeper = sleeper
        self._session_dir = session_dir
        self._use_daemon = (backend_factory is None) if use_daemon is None else bool(use_daemon)

    def _build(self, port: str, voltage_mv: Optional[int] = None) -> Any:
        return self._backend_factory(port, voltage_mv)

    def _resolve_active(
        self,
        session_id: Optional[str] = None,
        *,
        port: Optional[str] = None,
    ) -> Optional[Dict[str, Any]]:
        if not self._use_daemon and not session_id:
            return None
        from lab.instruments.ppk2.daemon import PpkDaemonError
        from lab.instruments.ppk2.daemon import list_sessions
        from lab.instruments.ppk2.daemon import resolve_session
        from lab.instruments.ppk2.registry import normalize_port

        explicit_port = (
            port.strip()
            if isinstance(port, str) and port.strip() and port.strip().lower() != "auto"
            else None
        )
        if session_id is None and explicit_port is not None:
            want = normalize_port(explicit_port)
            try:
                sessions = list_sessions(
                    session_dir=self._session_dir,
                    prune_stale=True,
                    include_secret=True,
                )
            except PpkDaemonError as exc:
                raise _wrap_daemon_error(exc) from exc
            matches = [
                s for s in sessions
                if s.get("port") and normalize_port(str(s["port"])) == want
            ]
            if not matches:
                return None
            if len(matches) > 1:
                raise UsageError(
                    f"multiple active PPK2 sessions match port {explicit_port!r}; "
                    "pass --session to select one"
                )
            return matches[0]
        try:
            rec = resolve_session(session_id=session_id, session_dir=self._session_dir)
        except PpkDaemonError as exc:
            raise _wrap_daemon_error(exc) from exc
        if rec is None or explicit_port is None:
            return rec
        rec_port = rec.get("port")
        if rec_port and normalize_port(str(rec_port)) != normalize_port(explicit_port):
            raise UsageError(
                f"session {rec.get('session_id')!r} is bound to port "
                f"{rec_port!r}, not {explicit_port!r}"
            )
        return rec

    def _daemon_request(
        self,
        record: Mapping[str, Any],
        op: str,
        *,
        timeout: float = 30.0,
        **args: Any,
    ) -> Dict[str, Any]:
        from lab.instruments.ppk2.daemon import PpkDaemonClient
        from lab.instruments.ppk2.daemon import PpkDaemonError

        try:
            return PpkDaemonClient(record).request(op, timeout=timeout, **args)
        except PpkDaemonError as exc:
            raise _wrap_daemon_error(exc) from exc

    # -- session management --------------------------------------------------

    def session_open(
        self,
        *,
        port: str = "auto",
        voltage_mv: Optional[int] = None,
        power_on: bool = False,
        on_exit: str = "power-off",
        idle_timeout_s: float = DEFAULT_IDLE_TIMEOUT_S,
        label: str = "default",
    ) -> Dict[str, Any]:
        target_mv = validate_voltage(voltage_mv) if voltage_mv is not None else None
        _validate_positive(idle_timeout_s, "--idle-timeout")
        from lab.instruments.ppk2.daemon import PpkDaemonError
        from lab.instruments.ppk2.daemon import spawn_daemon

        try:
            st = spawn_daemon(
                port=port,
                voltage_mv=target_mv,
                power_on=power_on,
                label=label,
                origin="explicit",
                on_exit=on_exit,
                idle_timeout_s=idle_timeout_s,
                session_dir=self._session_dir,
            )
        except PpkDaemonError as exc:
            raise _wrap_daemon_error(exc) from exc
        st["mode"] = "local-session"
        return st

    def session_list(self) -> Dict[str, Any]:
        from lab.instruments.ppk2.daemon import list_sessions

        return {
            "mode": "local",
            "sessions": list_sessions(self._session_dir, prune_stale=False),
        }

    def session_status(self, *, session_id: Optional[str] = None) -> Dict[str, Any]:
        rec = self._resolve_active(session_id)
        if rec is None:
            raise InstrumentCliError("no active PPK2 session")
        st = self._daemon_request(rec, "status")
        st["mode"] = "local-session"
        return st

    def session_close(
        self,
        *,
        session_id: Optional[str] = None,
        power_off: Optional[bool] = None,
    ) -> Dict[str, Any]:
        rec = self._resolve_active(session_id)
        if rec is None:
            raise InstrumentCliError("no active PPK2 session")
        res = self._daemon_request(rec, "close", power_off=power_off)
        res["mode"] = "local-session"
        return res

    # -- supply verbs --------------------------------------------------------

    def info(self, port: str = "auto") -> Dict[str, Any]:
        backend = self._build(port)
        payload = dict(backend.capabilities())
        payload.setdefault("voltage_range_mv", [SOURCE_MIN_MV, SOURCE_MAX_MV])
        payload.setdefault("sample_rate_hz", SAMPLE_RATE_HZ)
        payload["powered"] = None
        payload["mode"] = "local"
        return payload

    def status(
        self, port: str = "auto", *, session_id: Optional[str] = None
    ) -> Dict[str, Any]:
        rec = self._resolve_active(session_id)
        if rec is not None:
            st = self._daemon_request(rec, "status")
            st["mode"] = "local-session"
            return st
        backend = self._build(port)
        backend.open()
        try:
            caps = dict(backend.capabilities())
            voltage_mv = getattr(backend, "_voltage_mv", None)
            return {
                "mode": "local",
                "port": caps.get("port"),
                "serial_number": caps.get("serial_number"),
                "calibrated": caps.get("calibrated"),
                "powered": None,
                "voltage_mv": voltage_mv,
                "digital_channels": int(caps.get("digital_channels", 0) or 0),
            }
        finally:
            backend.close()

    def power_on(
        self,
        port: str = "auto",
        voltage_mv: Optional[int] = None,
        *,
        session_id: Optional[str] = None,
    ) -> Dict[str, Any]:
        target_mv = validate_voltage(voltage_mv) if voltage_mv is not None else None
        rec = self._resolve_active(session_id, port=port)
        if rec is not None:
            st = self._daemon_request(rec, "on", voltage_mv=target_mv)
            st["mode"] = "local-session"
            return st
        if self._use_daemon:
            from lab.instruments.ppk2.daemon import PpkDaemonError
            from lab.instruments.ppk2.daemon import spawn_daemon

            try:
                st = spawn_daemon(
                    port=port,
                    voltage_mv=target_mv,
                    power_on=True,
                    label="implicit",
                    origin="implicit",
                    on_exit="power-off",
                    idle_timeout_s=DEFAULT_IDLE_TIMEOUT_S,
                    session_dir=self._session_dir,
                )
            except PpkDaemonError as exc:
                raise _wrap_daemon_error(exc) from exc
            st["mode"] = "local-session"
            return st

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

    def power_off(
        self,
        port: str = "auto",
        *,
        session_id: Optional[str] = None,
        close_session: bool = False,
    ) -> Dict[str, Any]:
        rec = self._resolve_active(session_id, port=port)
        if rec is not None:
            if close_session or rec.get("origin") == "implicit":
                res = self._daemon_request(rec, "close", power_off=True)
            else:
                res = self._daemon_request(rec, "off")
            res["mode"] = "local-session"
            return res
        backend = self._build(port)
        backend.open()
        try:
            backend.power_off()
            return {"mode": "local", "powered": False}
        finally:
            backend.close()

    def set_voltage(
        self,
        voltage_mv: int,
        port: str = "auto",
        *,
        session_id: Optional[str] = None,
    ) -> Dict[str, Any]:
        target_mv = validate_voltage(voltage_mv)
        rec = self._resolve_active(session_id, port=port)
        if rec is not None:
            res = self._daemon_request(rec, "voltage", voltage_mv=target_mv)
            res["mode"] = "local-session"
            return res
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
        *,
        session_id: Optional[str] = None,
    ) -> Dict[str, Any]:
        duration = _validate_cycle_off(off_s)
        target_mv = validate_voltage(voltage_mv) if voltage_mv is not None else None
        rec = self._resolve_active(session_id, port=port)
        if rec is not None:
            res = self._daemon_request(
                rec,
                "cycle",
                timeout=max(30.0, duration + 30.0),
                off_s=duration,
                voltage_mv=target_mv,
            )
            res["mode"] = "local-session"
            return res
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

    # -- probe, measure, start/mark/stop -------------------------------------

    def probe(
        self,
        *,
        seconds: float = 3.0,
        port: str = "auto",
        session_id: Optional[str] = None,
        threshold_ua: float = 100.0,
        merge_gap_ms: float = 1.0,
        min_ua: Optional[float] = None,
        max_ua: Optional[float] = None,
        expect_pulses: Optional[int] = None,
    ) -> Dict[str, Any]:
        duration = _validate_probe_params(
            seconds=seconds,
            threshold_ua=threshold_ua,
            merge_gap_ms=merge_gap_ms,
            min_ua=min_ua,
            max_ua=max_ua,
            expect_pulses=expect_pulses,
        )
        rec = self._resolve_active(session_id, port=port)
        if rec is not None:
            res = self._daemon_request(
                rec,
                "probe",
                timeout=max(30.0, duration + 30.0),
                seconds=duration,
                threshold_ua=threshold_ua,
                merge_gap_ms=merge_gap_ms,
                min_ua=min_ua,
                max_ua=max_ua,
                expect_pulses=expect_pulses,
            )
            res["mode"] = "local-session"
            return res

        from lab.instruments.ppk2.analysis import probe_trace

        backend = self._build(port)
        backend.open()
        try:
            backend.start_capture(limit_s=duration)
            stop_attempted = False
            try:
                wait_fn = getattr(backend, "wait_for_sampling", None)
                if callable(wait_fn) and wait_fn(FIRST_SAMPLE_TIMEOUT_S) is None:
                    raise InstrumentCliError(
                        f"PPK2 produced no samples within {FIRST_SAMPLE_TIMEOUT_S:g} s"
                    )
                self._sleeper(duration)
                stop_attempted = True
                capture = backend.stop_capture()
            finally:
                if not stop_attempted:
                    try:
                        backend.stop_capture()
                    except Exception:  # noqa: BLE001 - preserve primary error
                        pass
            try:
                res = probe_trace(
                    capture.samples,
                    capture.sample_rate_hz,
                    elapsed_s=capture.elapsed_s,
                    dropped=capture.dropped,
                    threshold_ua=threshold_ua,
                    merge_gap_ms=merge_gap_ms,
                    min_ua=min_ua,
                    max_ua=max_ua,
                    expect_pulses=expect_pulses,
                )
            except ValueError as exc:
                raise InstrumentCliError(str(exc)) from exc
            res["mode"] = "local"
            return res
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
        settle_s: float = 0.0,
        skip_first_s: float = 0.0,
        save_dir: Optional[str] = None,
        formats: Sequence[str] = DEFAULT_SAVE_FORMATS,
        csv_path: Optional[str] = None,
        csv_period: float = 0.001,
        include_logic: bool = False,
        ppk2_path: Optional[str] = None,
        raw_path: Optional[str] = None,
        trigger_config: Optional[Mapping[str, Any]] = None,
        meta_kv: Optional[Mapping[str, str]] = None,
        session_id: Optional[str] = None,
    ) -> Dict[str, Any]:
        duration = _validate_positive(seconds, "--seconds")
        _validate_non_negative(settle_s, "--settle")
        _validate_non_negative(skip_first_s, "--skip-first")
        target_mv = validate_voltage(voltage_mv) if voltage_mv is not None else None
        if save_dir and (csv_path or ppk2_path or raw_path):
            raise UsageError("--save cannot be combined with --csv, --ppk2, or --raw")
        if include_logic and not csv_path and not save_dir:
            raise UsageError("--include-logic requires --csv or --save")
        if trigger_config is not None and skip_first_s > 0:
            raise UsageError("--skip-first cannot be combined with trigger options")
        if csv_path or save_dir:
            _validate_positive(csv_period, "--csv-period")
        if save_dir:
            _validate_name(name)

        rec = self._resolve_active(session_id, port=port)
        if rec is not None:
            needed_map = [
                ("csv", csv_path),
                ("ppk2", ppk2_path),
                ("raw", raw_path),
            ]
            needed = [fmt for fmt, target in needed_map if target]
            for _fmt, target in needed_map:
                if target:
                    _validate_output_target(target)
            timeout_budget = (
                settle_s
                + (
                    float(trigger_config["timeout_s"])
                    if trigger_config is not None
                    else duration
                )
                + 60.0
            )
            if needed:
                tmp_dir = tempfile.mkdtemp(prefix="sifli_ppk_meas_")
                try:
                    res = self._daemon_request(
                        rec,
                        "measure",
                        timeout=max(30.0, timeout_budget),
                        seconds=duration,
                        voltage_mv=target_mv,
                        power_on=power_on,
                        name="export",
                        settle_s=settle_s,
                        skip_first_s=skip_first_s,
                        save_dir=tmp_dir,
                        formats=needed,
                        csv_period=csv_period,
                        include_logic=include_logic,
                        trigger=dict(trigger_config) if trigger_config is not None else None,
                        meta_kv=dict(meta_kv or {}),
                    )
                    raw_exported = res.get("exported") or {}
                    final_exported: Dict[str, str] = {}
                    for fmt, dst in needed_map:
                        if not dst:
                            continue
                        src = raw_exported.get(fmt)
                        if not src or not os.path.isfile(src):
                            raise InstrumentCliError(
                                f"session daemon did not produce requested {fmt} export"
                            )
                        final_exported[fmt] = _atomic_copy_file(src, dst)
                    res["name"] = name
                    res["exported"] = final_exported
                finally:
                    shutil.rmtree(tmp_dir, ignore_errors=True)
            else:
                res = self._daemon_request(
                    rec,
                    "measure",
                    timeout=max(30.0, timeout_budget),
                    seconds=duration,
                    voltage_mv=target_mv,
                    power_on=power_on,
                    name=name,
                    settle_s=settle_s,
                    skip_first_s=skip_first_s,
                    save_dir=os.path.abspath(save_dir) if save_dir else None,
                    formats=list(formats),
                    csv_period=csv_period,
                    include_logic=include_logic,
                    trigger=dict(trigger_config) if trigger_config is not None else None,
                    meta_kv=dict(meta_kv or {}),
                )
            res["mode"] = "local-session"
            return res

        backend = self._build(port, target_mv)
        backend.open()
        try:
            if target_mv is not None:
                backend.set_voltage(target_mv)
            if power_on:
                backend.power_on()
            if settle_s > 0:
                self._sleeper(settle_s)
            effective_mv = (
                target_mv
                if target_mv is not None
                else getattr(backend, "_voltage_mv", None)
            )
            if trigger_config is not None:
                from lab.instruments.ppk2.daemon import PpkDaemonError
                from lab.instruments.ppk2.daemon import run_streaming_trigger

                try:
                    trig = run_streaming_trigger(backend, trigger_config)
                except (PpkDaemonError, ValueError) as exc:
                    raise InstrumentCliError(str(exc)) from exc
                samples = trig["samples_ua"]
                logic = trig["logic"]
                rate = int(trig["sample_rate_hz"])
                summary = summarize_samples(
                    samples,
                    rate,
                    voltage_mv=effective_mv,
                    name=name,
                    logic=logic,
                )
                summary["trigger_mode"] = trig["trigger_mode"]
                summary["trigger_config"] = trig["trigger_config"]
                summary["triggers"] = trig["triggers"]
            else:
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
                samples = capture.samples
                logic = capture.logic
                rate = int(capture.sample_rate_hz)
                full_summary = summarize_samples(
                    samples,
                    rate,
                    voltage_mv=effective_mv,
                    name=name,
                    elapsed_s=capture.elapsed_s,
                    dropped=capture.dropped,
                    logic=logic,
                )
                if skip_first_s > 0:
                    skip_n = int(round(skip_first_s * rate))
                    if skip_n >= len(samples):
                        raise UsageError(
                            f"--skip-first ({skip_first_s}) >= capture duration "
                            f"({len(samples) / float(rate):.3f} s)"
                        )
                    summary = summarize_samples(
                        samples[skip_n:],
                        rate,
                        voltage_mv=effective_mv,
                        name=name,
                        dropped=capture.dropped,
                        logic=logic[skip_n:] if logic is not None else None,
                    )
                    summary["skip_first_s"] = skip_first_s
                    summary["full_window"] = full_summary
                else:
                    summary = full_summary

            if save_dir:
                from lab.instruments.ppk2.daemon import PpkDaemonError
                from lab.instruments.ppk2.daemon import export_capture_bundle

                summary["metadata"] = {"custom": dict(meta_kv or {})}
                try:
                    exported = export_capture_bundle(
                        save_dir,
                        name,
                        samples,
                        rate,
                        summary,
                        logic=logic,
                        formats=formats,
                        csv_period=csv_period,
                        include_logic=include_logic,
                    )
                except (PpkDaemonError, ValueError, OSError) as exc:
                    raise InstrumentCliError(str(exc)) from exc
            else:
                exported = _export_files(
                    samples,
                    rate,
                    logic,
                    csv_path=csv_path,
                    csv_period=csv_period,
                    include_logic=include_logic,
                    ppk2_path=ppk2_path,
                    raw_path=raw_path,
                )
            summary["mode"] = "local"
            summary["settle_s"] = settle_s
            summary["exported"] = exported
            return summary
        finally:
            backend.close()

    def start(
        self,
        *,
        name: str = "measure",
        max_seconds: float = DEFAULT_MAX_RECORD_S,
        session_id: Optional[str] = None,
    ) -> Dict[str, Any]:
        safe_name = _validate_name(name)
        _validate_positive(max_seconds, "--max-seconds")
        rec = self._resolve_active(session_id)
        if rec is None:
            raise InstrumentCliError(
                "no active PPK2 session; run 'sdk.py ppk session open' or 'sdk.py ppk on' first"
            )
        res = self._daemon_request(
            rec, "start", name=safe_name, max_seconds=float(max_seconds)
        )
        res["mode"] = "local-session"
        return res

    def mark(
        self,
        *,
        name: str,
        note: Optional[str] = None,
        session_id: Optional[str] = None,
    ) -> Dict[str, Any]:
        clean_name, clean_note = _validate_mark_fields(name, note)
        rec = self._resolve_active(session_id)
        if rec is None:
            raise InstrumentCliError("no active PPK2 session")
        res = self._daemon_request(rec, "mark", name=clean_name, note=clean_note)
        res["mode"] = "local-session"
        return res

    def stop(
        self,
        *,
        save_dir: Optional[str] = None,
        formats: Sequence[str] = DEFAULT_SAVE_FORMATS,
        csv_period: float = 0.001,
        include_logic: bool = False,
        meta_kv: Optional[Mapping[str, str]] = None,
        session_id: Optional[str] = None,
    ) -> Dict[str, Any]:
        if save_dir:
            _validate_positive(csv_period, "--csv-period")
        elif include_logic:
            raise UsageError("--include-logic requires --save")
        rec = self._resolve_active(session_id)
        if rec is None:
            raise InstrumentCliError("no active PPK2 session")
        res = self._daemon_request(
            rec,
            "stop",
            timeout=120.0,
            save_dir=os.path.abspath(save_dir) if save_dir else None,
            formats=list(formats),
            csv_period=float(csv_period),
            include_logic=bool(include_logic),
            meta_kv=dict(meta_kv or {}),
        )
        res["mode"] = "local-session"
        return res


# -- remote backend ----------------------------------------------------------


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
            "agent_url": _sanitize_agent_url(agent_url),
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
            "agent_url": _sanitize_agent_url(agent_url),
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

    def probe(
        self,
        agent_url: str,
        platform: Optional[str] = None,
        testbed_id: Optional[str] = None,
        *,
        seconds: float = 3.0,
        threshold_ua: float = 100.0,
        merge_gap_ms: float = 1.0,
        min_ua: Optional[float] = None,
        max_ua: Optional[float] = None,
        expect_pulses: Optional[int] = None,
        ttl: int = DEFAULT_TTL,
        accept_firmware_change: bool = False,
        allow_remote: bool = False,
        warn: Optional[Callable[[str], None]] = None,
    ) -> Dict[str, Any]:
        from lab.instruments.ppk2.analysis import probe_trace

        duration = _validate_probe_params(
            seconds=seconds,
            threshold_ua=threshold_ua,
            merge_gap_ms=merge_gap_ms,
            min_ua=min_ua,
            max_ua=max_ua,
            expect_pulses=expect_pulses,
        )
        debug_client, target, lab_client = self._lease(
            agent_url, platform, testbed_id,
            ttl=ttl, accept_firmware_change=accept_firmware_change,
            allow_remote=allow_remote, warn=warn,
        )
        ppk = self._ppk(lab_client, target.testbed_id)
        failed = False
        try:
            with lease_heartbeat(debug_client, target, ttl, warn=warn):
                measurement = ppk.measure_for(
                    duration,
                    name="probe",
                    retain_samples=True,
                    timeout=max(30.0, duration + 30.0),
                )
                samples = measurement.load_samples()
                try:
                    res = probe_trace(
                        samples,
                        measurement.sample_rate_hz,
                        elapsed_s=measurement.elapsed_s,
                        dropped=measurement.dropped,
                        threshold_ua=threshold_ua,
                        merge_gap_ms=merge_gap_ms,
                        min_ua=min_ua,
                        max_ua=max_ua,
                        expect_pulses=expect_pulses,
                    )
                except ValueError as exc:
                    raise InstrumentCliError(str(exc)) from exc
            res["mode"] = "remote"
            res["testbed_id"] = target.testbed_id
            return res
        except BaseException as exc:
            failed = True
            _reraise_redacted_remote_error(exc, getattr(ppk, "_tokens", ()))
            raise
        finally:
            try:
                ppk.close()
            except Exception as close_exc:  # noqa: BLE001
                if not failed:
                    raise
                if warn is not None:
                    warn(
                        "warning: failed to close capture token: "
                        f"{redact_tokens(str(close_exc), getattr(ppk, '_tokens', ()))}"
                    )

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
        settle_s: float = 0.0,
        skip_first_s: float = 0.0,
        save_dir: Optional[str] = None,
        formats: Sequence[str] = DEFAULT_SAVE_FORMATS,
        csv_path: Optional[str] = None,
        csv_period: float = 0.001,
        include_logic: bool = False,
        ppk2_path: Optional[str] = None,
        raw_path: Optional[str] = None,
        trigger_config: Optional[Mapping[str, Any]] = None,
        meta_kv: Optional[Mapping[str, str]] = None,
        ttl: int = DEFAULT_TTL,
        accept_firmware_change: bool = False,
        allow_remote: bool = False,
        warn: Optional[Callable[[str], None]] = None,
    ) -> Dict[str, Any]:
        duration = _validate_positive(seconds, "--seconds")
        _validate_non_negative(settle_s, "--settle")
        _validate_non_negative(skip_first_s, "--skip-first")
        target_mv = validate_voltage(voltage_mv) if voltage_mv is not None else None
        if save_dir and (csv_path or ppk2_path or raw_path):
            raise UsageError("--save cannot be combined with --csv, --ppk2, or --raw")
        if include_logic and not csv_path and not save_dir:
            raise UsageError("--include-logic requires --csv or --save")
        if trigger_config is not None:
            if skip_first_s > 0:
                raise UsageError("--skip-first cannot be combined with trigger options")
            if (
                trigger_config.get("kind") == "current"
                and float(trigger_config.get("hysteresis_ua", 0.0)) > 0
            ):
                raise UsageError(
                    "--trigger-hysteresis-ua > 0 is not supported for remote offline_window trigger"
                )
        if csv_path or save_dir:
            _validate_positive(csv_period, "--csv-period")
        if save_dir:
            _validate_name(name)
        want_samples = bool(
            csv_path or ppk2_path or raw_path or save_dir or skip_first_s > 0 or trigger_config is not None
        )
        debug_client, target, lab_client = self._lease(
            agent_url, platform, testbed_id,
            ttl=ttl, accept_firmware_change=accept_firmware_change,
            allow_remote=allow_remote, warn=warn,
        )
        ppk = self._ppk(lab_client, target.testbed_id)
        failed = False
        try:
            with lease_heartbeat(debug_client, target, ttl, warn=warn):
                if target_mv is not None:
                    ppk.set_voltage(target_mv)
                if power_on:
                    ppk.on()
                if settle_s > 0:
                    time.sleep(settle_s)
                timeout = max(30.0, duration + 30.0)
                measurement = ppk.measure_for(
                    duration,
                    name=name,
                    retain_samples=want_samples,
                    timeout=timeout,
                )
                result: Dict[str, Any]
                samples = measurement.load_samples() if want_samples else None
                logic = measurement.load_logic() if want_samples else None
                exported: Dict[str, str] = {}
                if trigger_config is not None and samples is not None:
                    rate = int(measurement.sample_rate_hz)
                    if trigger_config["kind"] == "digital":
                        edges = measurement.digital_edges(
                            trigger_config["channel"], edge=trigger_config["edge"]
                        )
                    else:
                        rising = trigger_config["edge"] in ("rising", "both")
                        edges = measurement.current_crossings(
                            trigger_config["threshold_ua"], rising=rising
                        )
                        if trigger_config["edge"] == "both":
                            edges = tuple(
                                sorted(
                                    set(edges)
                                    | set(
                                        measurement.current_crossings(
                                            trigger_config["threshold_ua"], rising=False
                                        )
                                    )
                                )
                            )
                    if not edges:
                        raise InstrumentCliError("offline trigger condition did not occur in capture")
                    chosen = edges[: int(trigger_config.get("repeat", 1))]
                    triggers_meta = []
                    last_s = samples
                    last_l = logic
                    for idx, anchor in enumerate(chosen):
                        w0, w1 = measurement.window_around(
                            anchor,
                            before_s=trigger_config["pre_trigger_ms"] / 1000.0,
                            after_s=trigger_config["post_trigger_ms"] / 1000.0,
                        )
                        i0 = max(0, int(math.floor(round(w0 * rate, 9))))
                        i1 = min(len(samples), int(math.ceil(round(w1 * rate, 9))))
                        last_s = samples[i0:i1]
                        last_l = logic[i0:i1] if logic is not None else None
                        win_sum = summarize_samples(
                            last_s,
                            rate,
                            voltage_mv=measurement.voltage_mv,
                            name=name,
                            logic=last_l,
                        )
                        triggers_meta.append(
                            {
                                "index": idx + 1,
                                "trigger_sample": int(anchor),
                                "trigger_time_s": anchor / float(rate),
                                "samples": win_sum["samples"],
                                "mean_ua": win_sum["mean_ua"],
                                "max_ua": win_sum["max_ua"],
                            }
                        )
                    result = summarize_samples(
                        last_s,
                        rate,
                        voltage_mv=measurement.voltage_mv,
                        name=name,
                        logic=last_l,
                    )
                    result["trigger_mode"] = "offline_window"
                    result["trigger_config"] = dict(trigger_config)
                    result["triggers"] = triggers_meta
                    samples, logic = last_s, last_l
                elif skip_first_s > 0 and samples is not None:
                    rate = int(measurement.sample_rate_hz)
                    skip_n = int(round(skip_first_s * rate))
                    if skip_n >= len(samples):
                        raise UsageError(
                            f"--skip-first ({skip_first_s}) >= capture duration "
                            f"({len(samples) / float(rate):.3f} s)"
                        )
                    result = summarize_samples(
                        samples[skip_n:],
                        rate,
                        voltage_mv=measurement.voltage_mv,
                        name=name,
                        dropped=measurement.dropped,
                        logic=logic[skip_n:] if logic is not None else None,
                    )
                    result["skip_first_s"] = skip_first_s
                    result["full_window"] = {
                        "samples": measurement.samples,
                        "duration_s": measurement.duration_s,
                        "mean_ua": measurement.mean_ua,
                        "max_ua": measurement.max_ua,
                    }
                else:
                    result = {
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
                    }

                if save_dir and samples is not None:
                    from lab.instruments.ppk2.daemon import PpkDaemonError
                    from lab.instruments.ppk2.daemon import export_capture_bundle

                    result["metadata"] = {"custom": dict(meta_kv or {})}
                    try:
                        exported = export_capture_bundle(
                            save_dir,
                            name,
                            samples,
                            measurement.sample_rate_hz,
                            result,
                            logic=logic,
                            formats=formats,
                            csv_period=csv_period,
                            include_logic=include_logic,
                        )
                    except (PpkDaemonError, ValueError, OSError) as exc:
                        raise InstrumentCliError(str(exc)) from exc
                elif want_samples and samples is not None and (csv_path or ppk2_path or raw_path):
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
            result["mode"] = "remote"
            result["testbed_id"] = target.testbed_id
            result["settle_s"] = settle_s
            result["exported"] = exported
            return result
        except BaseException as exc:
            failed = True
            _reraise_redacted_remote_error(exc, getattr(ppk, "_tokens", ()))
            raise
        finally:
            try:
                ppk.close()
            except Exception as close_exc:  # noqa: BLE001 - preserve primary error
                if not failed:
                    raise
                if warn is not None:
                    warn(
                        "warning: failed to close capture token: "
                        f"{redact_tokens(str(close_exc), getattr(ppk, '_tokens', ()))}"
                    )

    def start(
        self,
        agent_url: str,
        platform: Optional[str] = None,
        testbed_id: Optional[str] = None,
        *,
        name: str = "measure",
        max_seconds: Optional[float] = None,
        ttl: int = DEFAULT_TTL,
        accept_firmware_change: bool = False,
        allow_remote: bool = False,
        warn: Optional[Callable[[str], None]] = None,
    ) -> Dict[str, Any]:
        safe_name = _validate_name(name)
        if max_seconds is not None:
            _validate_positive(max_seconds, "--max-seconds")
        _dc, target, lab_client = self._lease(
            agent_url, platform, testbed_id,
            ttl=ttl, accept_firmware_change=accept_firmware_change,
            allow_remote=allow_remote, warn=warn,
        )
        ppk = self._ppk(lab_client, target.testbed_id)
        if max_seconds is not None:
            effective_max = float(max_seconds)
        else:
            caps = ppk.capabilities()
            bench_cap = getattr(caps, "max_capture_s", None)
            if (
                isinstance(bench_cap, (int, float))
                and not isinstance(bench_cap, bool)
                and bench_cap > 0
            ):
                effective_max = min(float(DEFAULT_MAX_RECORD_S), float(bench_cap))
            else:
                effective_max = float(DEFAULT_MAX_RECORD_S)
        payload = ppk._start(safe_name, effective_max, True)
        token = str(payload["token"])
        ppk._track(token)
        clean_url = _sanitize_agent_url(agent_url)
        key = _remote_key(clean_url, target.testbed_id)
        # Wall-clock epoch is required so separate CLI invocations can compute elapsed time.
        record = {
            "agent_url": clean_url,
            "testbed_id": target.testbed_id,
            "token": token,
            "name": safe_name,
            "started_at": _utc_now(),
            "started_epoch_s": time.time(),
            "max_seconds": effective_max,
            "marks": [],
        }
        try:
            with _locked_remote_captures() as captures:
                if key in captures and warn is not None:
                    warn(
                        f"warning: replacing existing unclosed remote capture record "
                        f"on testbed {target.testbed_id!r}"
                    )
                captures[key] = record
        except BaseException:
            try:
                ppk.close()
            except Exception as close_exc:  # noqa: BLE001 - preserve primary error
                if warn is not None:
                    warn(
                        "warning: failed to close capture token after state error: "
                        f"{redact_tokens(str(close_exc), (token,))}"
                    )
            raise
        return {
            "mode": "remote",
            "testbed_id": target.testbed_id,
            "recording": True,
            "name": safe_name,
            "max_seconds": effective_max,
            "started_at": record["started_at"],
        }

    def mark(
        self,
        agent_url: str,
        platform: Optional[str] = None,
        testbed_id: Optional[str] = None,
        *,
        name: str,
        note: Optional[str] = None,
        ttl: int = DEFAULT_TTL,
        accept_firmware_change: bool = False,
        allow_remote: bool = False,
        warn: Optional[Callable[[str], None]] = None,
    ) -> Dict[str, Any]:
        clean_name, clean_note = _validate_mark_fields(name, note)
        _dc, target, _lab_client = self._lease(
            agent_url, platform, testbed_id,
            ttl=ttl, accept_firmware_change=accept_firmware_change,
            allow_remote=allow_remote, warn=warn,
        )
        key = _remote_key(agent_url, target.testbed_id)
        with _locked_remote_captures() as captures:
            rec = captures.get(key)
            if rec is None:
                raise InstrumentCliError(
                    f"no active remote capture on testbed {target.testbed_id!r}"
                )
            if not isinstance(rec, dict):
                raise InstrumentCliError(
                    f"corrupt remote capture record for testbed {target.testbed_id!r}"
                )
            now_epoch = time.time()
            started_epoch = float(rec.get("started_epoch_s", rec.get("started_mono", now_epoch)))
            entry = {
                "name": clean_name,
                "note": clean_note,
                "time_s": max(0.0, now_epoch - started_epoch),
                "timestamp_utc": _utc_now(),
            }
            rec.setdefault("marks", []).append(entry)
        entry["mode"] = "remote"
        entry["testbed_id"] = target.testbed_id
        return entry

    def stop(
        self,
        agent_url: str,
        platform: Optional[str] = None,
        testbed_id: Optional[str] = None,
        *,
        save_dir: Optional[str] = None,
        formats: Sequence[str] = DEFAULT_SAVE_FORMATS,
        csv_period: float = 0.001,
        include_logic: bool = False,
        meta_kv: Optional[Mapping[str, str]] = None,
        ttl: int = DEFAULT_TTL,
        accept_firmware_change: bool = False,
        allow_remote: bool = False,
        warn: Optional[Callable[[str], None]] = None,
    ) -> Dict[str, Any]:
        if save_dir:
            _validate_positive(csv_period, "--csv-period")
        elif include_logic:
            raise UsageError("--include-logic requires --save")
        debug_client, target, lab_client = self._lease(
            agent_url, platform, testbed_id,
            ttl=ttl, accept_firmware_change=accept_firmware_change,
            allow_remote=allow_remote, warn=warn,
        )
        key = _remote_key(agent_url, target.testbed_id)
        with _locked_remote_captures(create_if_missing=False) as captures:
            rec = captures.get(key)
        if rec is None:
            raise InstrumentCliError(
                f"no active remote capture on testbed {target.testbed_id!r}"
            )
        if not isinstance(rec, dict):
            raise InstrumentCliError(
                f"corrupt remote capture record for testbed {target.testbed_id!r}"
            )
        token = rec.get("token")
        name = rec.get("name")
        if not isinstance(token, str) or not token.strip():
            raise InstrumentCliError(
                f"remote capture record on testbed {target.testbed_id!r} is missing token"
            )
        if not isinstance(name, str) or not name.strip():
            raise InstrumentCliError(
                f"remote capture record on testbed {target.testbed_id!r} is missing name"
            )
        marks = list(rec.get("marks") or [])

        # Validate export options BEFORE stopping the remote capture.
        if save_dir:
            from lab.instruments.ppk2.daemon import PpkDaemonError
            from lab.instruments.ppk2.daemon import _validate_export_args

            try:
                _validate_export_args(name, save_dir, formats, csv_period, include_logic)
            except (PpkDaemonError, ValueError) as exc:
                raise InstrumentCliError(str(exc)) from exc

        ppk = self._ppk(lab_client, target.testbed_id)
        ppk._track(token)
        completed = False
        remove_record = False
        try:
            with lease_heartbeat(debug_client, target, ttl, warn=warn):
                try:
                    ppk._stop(token)
                    measurement = ppk._wait(token, 120.0)
                except Exception as exc:
                    from lab.instruments.ppk2.client import Ppk2NotFound

                    if isinstance(exc, Ppk2NotFound) or getattr(exc, "status", None) == 404:
                        remove_record = True
                    _reraise_redacted_remote_error(exc, (token,))
                    raise
                result: Dict[str, Any] = {
                    "mode": "remote",
                    "testbed_id": target.testbed_id,
                    "name": name,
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
                    "marks": marks,
                    "metadata": {"custom": dict(meta_kv or {})},
                }
                exported: Dict[str, str] = {}
                if save_dir:
                    from lab.instruments.ppk2.daemon import PpkDaemonError
                    from lab.instruments.ppk2.daemon import export_capture_bundle

                    try:
                        samples = measurement.load_samples()
                        logic = measurement.load_logic()
                        exported = export_capture_bundle(
                            save_dir,
                            name,
                            samples,
                            measurement.sample_rate_hz,
                            result,
                            logic=logic,
                            formats=formats,
                            csv_period=csv_period,
                            include_logic=include_logic,
                        )
                    except (PpkDaemonError, ValueError, OSError) as exc:
                        raise InstrumentCliError(
                            f"export failed ({redact_tokens(str(exc), (token,))}); "
                            f"remote capture {name!r} was kept so you can retry "
                            "'sdk.py ppk stop --save <dir>'"
                        ) from exc
                result["exported"] = exported
                completed = True
                remove_record = True
                return result
        finally:
            if remove_record:
                with _locked_remote_captures(create_if_missing=False) as captures:
                    cur = captures.get(key)
                    if isinstance(cur, dict) and cur.get("token") == token:
                        captures.pop(key, None)
            if completed:
                try:
                    ppk.close()
                except Exception as close_exc:  # noqa: BLE001
                    if warn is not None:
                        warn(
                            "warning: failed to close capture token: "
                            f"{redact_tokens(str(close_exc), (token,))}"
                        )


# -- offline commands --------------------------------------------------------


def _load_trace_auto(
    path: str,
    *,
    sample_rate_hz: Optional[int] = None,
    dtype: str = "f32",
    unit: str = "ua",
) -> Any:
    from lab.instruments.ppk2.file import load_csv
    from lab.instruments.ppk2.file import load_ppk2
    from lab.instruments.ppk2.file import load_raw

    ext = os.path.splitext(path)[1].lower()
    try:
        if ext == ".ppk2":
            return load_ppk2(path)
        if ext == ".csv":
            return load_csv(path)
        if ext == ".raw":
            if sample_rate_hz is None:
                raise UsageError("--sample-rate is required for .raw files")
            return load_raw(path, sample_rate_hz=sample_rate_hz, dtype=dtype, unit=unit)
        raise UsageError(
            f"unsupported trace file extension {ext!r} for {path} "
            "(expected .ppk2, .csv, or .raw)"
        )
    except (ValueError, OSError) as exc:
        raise InstrumentCliError(str(exc)) from exc


def _load_meta_for_trace(path: str, meta_path: Optional[str] = None) -> Dict[str, Any]:
    from lab.instruments.ppk2.daemon import PpkDaemonError

    target = meta_path
    if target is None:
        sibling = os.path.splitext(path)[0] + ".json"
        if os.path.isfile(sibling):
            target = sibling
    if not target:
        return {}
    try:
        data = _read_json_file_bounded(target, max_bytes=MAX_STATE_JSON_BYTES)
        return data if isinstance(data, dict) else {}
    except (PpkDaemonError, OSError, ValueError) as exc:
        raise InstrumentCliError(f"cannot read metadata {target}: {exc}") from exc


def _extract_meta_voltage_mv(meta: Mapping[str, Any]) -> Optional[int]:
    val = meta.get("voltage_mv")
    if isinstance(val, (int, float)) and not isinstance(val, bool) and math.isfinite(float(val)):
        return int(val)
    return None


def analyze_file(
    path: str,
    *,
    from_s: Optional[float] = None,
    to_s: Optional[float] = None,
    voltage_mv: Optional[int] = None,
    ref_voltage_mv: Optional[int] = None,
    sample_rate_hz: Optional[int] = None,
    dtype: str = "f32",
    unit: str = "ua",
    meta_path: Optional[str] = None,
    detect_events: bool = False,
    threshold_ua: float = 100.0,
    low_threshold_ua: Optional[float] = None,
    merge_gap_ms: float = 1.0,
    min_width_ms: float = 0.0,
    adaptive_offset_ua: Optional[float] = None,
    events_csv: Optional[str] = None,
    detect_spikes: bool = False,
    spike_threshold_ma: float = 100.0,
    filter_spikes: bool = False,
    channel_labels: Optional[Mapping[str, str]] = None,
) -> Dict[str, Any]:
    """Analyze an existing ``.ppk2``, ``.csv``, or ``.raw`` trace offline."""
    from lab.instruments.ppk2.analysis import analyze_trace
    from lab.instruments.ppk2.analysis import export_events_csv

    trace = _load_trace_auto(
        path, sample_rate_hz=sample_rate_hz, dtype=dtype, unit=unit
    )
    meta = _load_meta_for_trace(path, meta_path)
    effective_mv = voltage_mv if voltage_mv is not None else _extract_meta_voltage_mv(meta)
    marks = meta.get("marks") if isinstance(meta.get("marks"), list) else ()
    try:
        res = analyze_trace(
            trace,
            from_s=from_s,
            to_s=to_s,
            voltage_mv=effective_mv,
            ref_voltage_mv=ref_voltage_mv,
            detect_events=bool(detect_events or events_csv),
            threshold_ua=threshold_ua,
            low_threshold_ua=low_threshold_ua,
            merge_gap_ms=merge_gap_ms,
            min_width_ms=min_width_ms,
            adaptive_offset_ua=adaptive_offset_ua,
            detect_spikes=detect_spikes,
            spike_threshold_ma=spike_threshold_ma,
            filter_spikes=filter_spikes,
            marks=marks,
            channel_labels=channel_labels,
        )
    except ValueError as exc:
        raise InstrumentCliError(str(exc)) from exc
    if events_csv:
        _validate_output_target(events_csv)
        try:
            export_events_csv(res.get("events") or [], events_csv)
            res["events_csv"] = events_csv
        except OSError as exc:
            raise InstrumentCliError(f"cannot write events CSV {events_csv}: {exc}") from exc
    if meta:
        res["metadata"] = meta.get("metadata", {})
    return res


def plot_file(
    path: str,
    *,
    output_path: Optional[str] = None,
    bundle_dir: Optional[str] = None,
    from_s: Optional[float] = None,
    to_s: Optional[float] = None,
    voltage_mv: Optional[int] = None,
    sample_rate_hz: Optional[int] = None,
    dtype: str = "f32",
    unit: str = "ua",
    meta_path: Optional[str] = None,
    detect_events: bool = False,
    threshold_ua: float = 100.0,
    merge_gap_ms: float = 1.0,
    yscale: str = "linear",
    digital_channels: Sequence[str] = (),
    width: int = 1400,
    height: int = 600,
) -> Dict[str, Any]:
    """Plot an existing trace to PNG or generate a full plot bundle."""
    if not output_path and not bundle_dir:
        raise UsageError("specify --output FILE or --bundle DIR")
    if isinstance(width, bool) or not 1 <= int(width) <= MAX_PLOT_DIM:
        raise UsageError(f"--width must be between 1 and {MAX_PLOT_DIM}, got {width!r}")
    if isinstance(height, bool) or not 1 <= int(height) <= MAX_PLOT_DIM:
        raise UsageError(f"--height must be between 1 and {MAX_PLOT_DIM}, got {height!r}")
    from lab.instruments.ppk2.analysis import analyze_trace
    from lab.instruments.ppk2.plot import render_plot_bundle
    from lab.instruments.ppk2.plot import render_waveform_png

    if output_path:
        _validate_output_target(output_path)
    if bundle_dir:
        _validate_output_target(bundle_dir)
    trace = _load_trace_auto(
        path, sample_rate_hz=sample_rate_hz, dtype=dtype, unit=unit
    )
    meta = _load_meta_for_trace(path, meta_path)
    effective_mv = voltage_mv if voltage_mv is not None else _extract_meta_voltage_mv(meta)
    marks = meta.get("marks") if isinstance(meta.get("marks"), list) else ()
    analysis = None
    try:
        if detect_events or bundle_dir:
            analysis = analyze_trace(
                trace,
                from_s=from_s,
                to_s=to_s,
                voltage_mv=effective_mv,
                detect_events=bool(detect_events or bundle_dir),
                threshold_ua=threshold_ua,
                merge_gap_ms=merge_gap_ms,
                marks=marks,
            )
        out: Dict[str, Any] = {}
        if output_path:
            out.update(
                render_waveform_png(
                    trace,
                    output_path,
                    from_s=from_s,
                    to_s=to_s,
                    voltage_mv=effective_mv,
                    analysis=analysis,
                    marks=marks,
                    digital_channels=digital_channels,
                    yscale=yscale,
                    width=width,
                    height=height,
                )
            )
        if bundle_dir:
            out["bundle"] = render_plot_bundle(
                trace,
                bundle_dir,
                analysis or {},
                voltage_mv=effective_mv,
                marks=marks,
                digital_channels=digital_channels,
                yscale=yscale,
            )
        return out
    except (ValueError, OSError) as exc:
        raise InstrumentCliError(str(exc)) from exc


def compare_files(
    paths: Sequence[str],
    *,
    output_csv: Optional[str] = None,
    ref_voltage_mv: Optional[int] = None,
) -> Dict[str, Any]:
    """Compare two or more ``.json`` summaries or trace files."""
    from lab.instruments.ppk2.analysis import compare_results
    from lab.instruments.ppk2.analysis import export_comparison_csv

    from lab.instruments.ppk2.daemon import PpkDaemonError

    if len(paths) < 2:
        raise UsageError("ppk compare requires at least two input files")
    items: List[Dict[str, Any]] = []
    for path in paths:
        ext = os.path.splitext(path)[1].lower()
        if ext == ".raw":
            raise UsageError(
                f"ppk compare does not accept .raw files directly ({path}); "
                "pass .json, .ppk2, or .csv"
            )
        if ext == ".json":
            try:
                doc = _read_json_file_bounded(path, max_bytes=MAX_STATE_JSON_BYTES)
                if not isinstance(doc, dict):
                    raise InstrumentCliError(f"{path}: expected JSON object")
                doc.setdefault("name", os.path.basename(path))
                items.append(doc)
            except (PpkDaemonError, OSError, ValueError) as exc:
                raise InstrumentCliError(f"cannot read {path}: {exc}") from exc
        else:
            items.append(analyze_file(path, detect_events=False))
    try:
        comp = compare_results(items, ref_voltage_mv=ref_voltage_mv)
    except ValueError as exc:
        raise InstrumentCliError(str(exc)) from exc
    if output_csv:
        _validate_output_target(output_csv)
        try:
            export_comparison_csv(comp, output_csv)
            comp["output_csv"] = output_csv
        except OSError as exc:
            raise InstrumentCliError(f"cannot write {output_csv}: {exc}") from exc
    return comp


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
    if payload.get("serial_number"):
        lines.append(f"serial    : {payload['serial_number']}")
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
    if payload.get("session_id"):
        lines.append(
            f"session   : {payload['session_id']} ({payload.get('origin', 'explicit')}, "
            f"on-exit={payload.get('on_exit', '?')})"
        )
    if payload.get("testbed_id"):
        lines.append(f"testbed   : {payload['testbed_id']}")
    lines.append(f"port      : {payload.get('port') or 'none'}")
    if payload.get("serial_number"):
        lines.append(f"serial    : {payload['serial_number']}")
    lines.append(f"powered   : {_format_powered(payload.get('powered'))}")
    if payload.get("last_power_cmd"):
        lines.append(
            f"last cmd  : {payload['last_power_cmd']} @ {payload.get('last_power_cmd_at') or '?'}"
        )
    mv = payload.get("voltage_mv")
    lines.append(f"voltage   : {mv} mV" if mv is not None else "voltage   : unknown")
    if payload.get("calibrated") is not None:
        lines.append(f"calibrated: {_format_calibrated(payload['calibrated'])}")
    if payload.get("idle_remaining_s") is not None:
        lines.append(f"idle left : {payload['idle_remaining_s']:.0f} s")
    rec = payload.get("recording")
    if isinstance(rec, Mapping):
        lines.append(
            f"recording : {rec.get('name')} ({rec.get('elapsed_s', 0.0):.1f} s, "
            f"chunks={rec.get('chunk_count', 0)}, marks={rec.get('mark_count', 0)})"
        )
    probe = payload.get("last_probe")
    if isinstance(probe, Mapping):
        lines.append(
            f"last probe: {probe.get('verdict')} (mean {probe.get('mean_ua')} uA, "
            f"pulses={probe.get('pulse_count')})"
        )
    return "\n".join(lines)


def format_session_list(payload: Mapping[str, Any]) -> str:
    sessions = payload.get("sessions") or []
    if not sessions:
        return "no active PPK2 sessions"
    lines: List[str] = []
    for item in sessions:
        state = "alive" if item.get("alive") else "stale"
        lines.append(
            f"{item.get('session_id')}  [{state}]  origin={item.get('origin')}  "
            f"port={item.get('port')}  sn={item.get('serial_number') or '-'}  "
            f"pid={item.get('pid')}"
        )
    return "\n".join(lines)


def format_probe(payload: Mapping[str, Any]) -> str:
    lines = [
        f"verdict   : {payload.get('verdict')}",
        f"mean      : {payload['mean_ua']:.3f} uA" if payload.get("mean_ua") is not None else "mean      : n/a",
        f"median    : {payload['median_ua']:.3f} uA" if payload.get("median_ua") is not None else "median    : n/a",
        f"pulses    : {payload.get('pulse_count', 0)}",
    ]
    if payload.get("median_period_ms") is not None:
        lines.append(f"period    : {payload['median_period_ms']:.2f} ms")
    for note in payload.get("notes") or []:
        lines.append(f"note      : {note}")
    return "\n".join(lines)


def format_measure(payload: Mapping[str, Any]) -> str:
    lines = [
        f"name      : {payload.get('name', 'measure')}",
        f"samples   : {payload['samples']} @ {payload['sample_rate_hz']} Hz ({payload['duration_s']:.3f} s)",
    ]
    if payload.get("voltage_mv") is not None:
        lines.append(f"voltage   : {payload['voltage_mv']} mV")
    if payload.get("trigger_mode"):
        lines.append(
            f"trigger   : {payload['trigger_mode']} ({len(payload.get('triggers') or [])} hit)"
        )
    if payload.get("skip_first_s"):
        lines.append(f"skip first: {payload['skip_first_s']:.3f} s")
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


def format_analyze(payload: Mapping[str, Any]) -> str:
    lines = [
        f"source    : {payload.get('source_path')} ({payload.get('source_format')}, {payload.get('sample_rate_hz')} Hz)",
        f"window    : [{payload['from_s']:.4f}, {payload['to_s']:.4f}] s (valid {payload['valid_duration_s']:.4f} s)",
        f"voltage   : {payload['voltage_mv']} mV" if payload.get("voltage_known") else "voltage   : unknown",
        f"mean      : {payload['mean_ua']:.2f} uA (min {payload['min_ua']:.2f}, max {payload['max_ua']:.2f})",
        f"charge    : {payload['charge_uc']:.3f} uC ({payload['charge_uah']:.5f} uAh)",
    ]
    if payload.get("energy_uj") is not None:
        lines.append(f"energy    : {payload['energy_uj']:.3f} uJ ({payload['energy_uwh']:.5f} uWh)")
    if payload.get("equiv_current_ua_at_ref") is not None:
        lines.append(
            f"equiv @ref: {payload['equiv_current_ua_at_ref']:.2f} uA "
            f"(ref {payload.get('ref_voltage_mv')} mV)"
        )
    if "event_count" in payload:
        lines.append(
            f"base      : {payload['base_mean_ua']:.2f} uA | "
            f"events={payload['event_count']} (trunc={payload.get('truncated_event_count', 0)}, "
            f"ov={payload.get('overlapped_event_count', 0)})"
        )
        for cl in payload.get("clusters") or []:
            p_str = (
                f"{cl['period_median_ms']:.2f} ms"
                if cl.get("period_median_ms") is not None
                else "n/a"
            )
            lines.append(
                f"  {cl['cluster']:<10} n={cl['count']:<4} period={p_str:<11} "
                f"width={cl['duration_mean_ms']:.2f} ms  q={cl['charge_mean_uc']:.2f} uC  "
                f"contrib={cl['contribution_ua']:.2f} uA"
            )
    if "spike_count" in payload:
        lines.append(f"spikes    : {payload['spike_count']}")
    filt = payload.get("filtered")
    if isinstance(filt, Mapping):
        raw_mean = payload.get("mean_ua")
        filt_mean = filt.get("mean_ua")
        removed = filt.get("affected_samples")
        if isinstance(raw_mean, (int, float)) and isinstance(filt_mean, (int, float)):
            lines.append(
                f"filtered  : {filt_mean:.2f} uA (raw {raw_mean:.2f} uA, affected={removed})"
            )
        else:
            lines.append(f"filtered  : affected={removed}")
    for note in payload.get("provenance_notes") or []:
        lines.append(f"note      : {note}")
    for warn in (payload.get("quality") or {}).get("warnings") or []:
        lines.append(f"warning   : {warn}")
    if payload.get("events_csv"):
        lines.append(f"saved csv : {payload['events_csv']}")
    return "\n".join(lines)


def format_compare(payload: Mapping[str, Any]) -> str:
    lines: List[str] = []
    for idx, row in enumerate(payload.get("rows") or []):
        if row.get("delta_ua_vs_first") is not None:
            delta = f"{row['delta_ua_vs_first']:+.2f} uA"
        elif idx == 0:
            delta = "baseline"
        else:
            delta = "n/a"
        v_str = f"{row['voltage_mv']} mV" if row.get("voltage_mv") is not None else "?"
        mean_str = f"{row['mean_ua']:.2f} uA" if isinstance(row.get("mean_ua"), (int, float)) else "n/a"
        lines.append(f"{row['label']:<24} {v_str:<8} {mean_str:<12} {delta}")
    for warn in payload.get("warnings") or []:
        lines.append(f"warning   : {warn}")
    if payload.get("output_csv"):
        lines.append(f"saved csv : {payload['output_csv']}")
    return "\n".join(lines)
