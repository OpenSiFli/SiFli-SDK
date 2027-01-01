# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Cross-platform persistent local PPK2 session daemon and streaming trigger.

Keeping the PPK2 serial handle open inside a background process lets separate
``sdk.py ppk`` invocations share power state across manual steps (for example
``start --name X`` -> press button -> ``mark`` -> ``stop --save DIR``).

IPC uses a loopback-only TCP socket (``127.0.0.1:0``) with a per-session random
bearer token verified via ``hmac.compare_digest`` on UTF-8 bytes, avoiding
POSIX-only ``AF_UNIX`` sockets and ``fcntl`` locks so the same code runs on
Windows, Linux, and macOS.
"""

from __future__ import annotations

import argparse
from collections import deque
from datetime import datetime
from datetime import timezone
import hashlib
import hmac
import ipaddress
import json
import math
import os
import queue
import re
import secrets
import shutil
import socket
import socketserver
import stat
import subprocess
import sys
import tempfile
import threading
import time
from typing import Any
from typing import Callable
from typing import Deque
from typing import Dict
from typing import List
from typing import Mapping
from typing import Optional
from typing import Sequence
from typing import Tuple

from . import protocol
from .analysis import evaluate_quality
from .analysis import probe_trace
from .base import SAMPLE_BYTES
from .base import SAMPLE_RATE_HZ
from .base import SOURCE_MAX_MV
from .base import SOURCE_MIN_MV
from .errors import Ppk2Error
from .file import save_ppk2
from .registry import normalize_port

SESSION_VERSION = 1
DEFAULT_IDLE_TIMEOUT_S = 1800.0
DEFAULT_MAX_RECORD_S = 600.0
MAX_RECORD_S = 3600.0
MAX_MEASURE_S = 600.0
MAX_SETTLE_S = 300.0
MAX_SPOOL_BYTES = 512 * 1024 * 1024
MAX_PRE_TRIGGER_MS = 10_000.0
MAX_POST_TRIGGER_MS = 60_000.0
MAX_TRIGGER_TIMEOUT_S = 600.0
MAX_TRIGGER_REPEAT = 100
DEFAULT_CHUNK_FLUSH_BYTES = 4 * 1024 * 1024
MAX_REQUEST_BYTES = 65536
MAX_RESPONSE_BYTES = 16 * 1024 * 1024
MAX_TCP_CONNECTIONS = 16
REQUEST_TIMEOUT_S = 5.0
START_TIMEOUT_S = 15.0
CLIENT_TIMEOUT_S = 30.0
FIRST_SAMPLE_TIMEOUT_S = 2.0
_ALIGN_PROBE_BYTES = 400
_POLL_S = 0.05
_SPOOL_QUEUE_MAX = 64

_CAPTURE_NAME_RE = re.compile(r"[A-Za-z0-9][A-Za-z0-9._-]{0,127}")
_SESSION_ID_RE = re.compile(r"[A-Za-z0-9][A-Za-z0-9_-]{0,63}")
_WINDOWS_RESERVED = {
    "CON",
    "PRN",
    "AUX",
    "NUL",
    "COM1",
    "COM2",
    "COM3",
    "COM4",
    "COM5",
    "COM6",
    "COM7",
    "COM8",
    "COM9",
    "LPT1",
    "LPT2",
    "LPT3",
    "LPT4",
    "LPT5",
    "LPT6",
    "LPT7",
    "LPT8",
    "LPT9",
}


class PpkDaemonError(Ppk2Error):
    """Base error for local persistent PPK2 sessions."""


class PpkDaemonAuthError(PpkDaemonError):
    """The IPC request carried a missing or invalid session token."""


class PpkDaemonBusyError(PpkDaemonError):
    """The device or session is busy with another operation or recording."""


class PpkSessionLostError(PpkDaemonError):
    """The recorded session daemon is no longer running or reachable."""


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _strict_int(value: Any, name: str) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise ValueError(f"{name} must be an integer, got {value!r}")
    return value


def _validate_meta_kv(raw: Any) -> Dict[str, Any]:
    if raw is None:
        return {}
    if not isinstance(raw, Mapping):
        raise ValueError("meta_kv must be a JSON object")
    out: Dict[str, Any] = {}
    for key, val in raw.items():
        if not isinstance(key, str) or not key.strip() or len(key) > 128:
            raise ValueError(f"invalid meta_kv key {key!r}")
        if val is not None and not isinstance(val, (str, int, float, bool)):
            raise ValueError(f"invalid meta_kv value type for {key!r}")
        if isinstance(val, str) and len(val) > 1024:
            raise ValueError(f"meta_kv value too long for {key!r}")
        out[key] = val
    return out


def validate_capture_name(name: str) -> str:
    """Validate a safe filename stem (no paths, ``..``, or reserved names)."""
    if not isinstance(name, str):
        raise ValueError("capture name must be a string")
    text = name.strip()
    if not text or _CAPTURE_NAME_RE.fullmatch(text) is None:
        raise ValueError(
            f"invalid capture name {name!r}: use 1-128 characters from "
            "[A-Za-z0-9._-], starting with a letter or digit"
        )
    if ".." in text or "/" in text or "\\" in text:
        raise ValueError(f"invalid capture name {name!r}: path traversal forbidden")
    stem = text.split(".", 1)[0].upper()
    if stem in _WINDOWS_RESERVED:
        raise ValueError(f"invalid capture name {name!r}: reserved device name")
    return text


def _is_loopback_host(host: str) -> bool:
    text = str(host).strip().lower()
    if text == "localhost":
        return True
    try:
        return ipaddress.ip_address(text).is_loopback
    except ValueError:
        return False


def _is_redirect(path: str) -> bool:
    """Fail-closed symlink/reparse-point check (False only when missing)."""
    try:
        if os.path.islink(path):
            return True
        st = os.lstat(path)
    except FileNotFoundError:
        return False
    except OSError as exc:
        raise PpkDaemonError(f"cannot inspect path {path}: {exc}") from exc
    try:
        attrs = st.st_file_attributes
    except AttributeError:
        return False
    return bool(attrs & getattr(stat, "FILE_ATTRIBUTE_REPARSE_POINT", 0))


def _is_macos_system_alias(cur: str) -> bool:
    return (
        sys.platform == "darwin"
        and cur in ("/tmp", "/var", "/etc")
        and os.path.realpath(cur) == "/private" + cur
    )


def _check_no_redirect_chain(path: str, *, base: Optional[str] = None) -> None:
    """Reject symlinks/reparse points along ``path`` and all existing ancestors.

    Only macOS top-level system aliases (``/tmp``, ``/var``, ``/etc`` pointing
    to ``/private/*``) are exempted.
    """
    norm = os.path.normpath(os.path.abspath(path))
    if base is None:
        drive, tail = os.path.splitdrive(norm)
        cur = drive + os.sep if tail.startswith(os.sep) else (drive or os.curdir)
        if os.path.lexists(cur) and _is_redirect(cur) and not _is_macos_system_alias(cur):
            raise PpkDaemonError(
                f"refusing to use redirected path (symlink/reparse point): {cur}"
            )
        for part in tail.split(os.sep):
            if not part or part == os.curdir:
                continue
            cur = os.path.join(cur, part)
            if not os.path.lexists(cur):
                break
            if _is_redirect(cur) and not _is_macos_system_alias(cur):
                raise PpkDaemonError(
                    f"refusing to use redirected path (symlink/reparse point): {cur}"
                )
        return
    base_norm = os.path.normpath(os.path.abspath(base))
    _check_no_redirect_chain(base_norm, base=None)
    try:
        rel = os.path.relpath(norm, base_norm)
    except ValueError:
        _check_no_redirect_chain(norm, base=None)
        return
    if rel == ".":
        return
    if rel == ".." or rel.startswith(".." + os.sep):
        _check_no_redirect_chain(norm, base=None)
        return
    cur = base_norm
    for part in rel.split(os.sep):
        if not part or part == os.curdir:
            continue
        cur = os.path.join(cur, part)
        if not os.path.lexists(cur):
            break
        if _is_redirect(cur):
            raise PpkDaemonError(
                f"refusing to use redirected path (symlink/reparse point): {cur}"
            )


def _is_win_drive_extended(s: str) -> bool:
    return (
        s.startswith("\\\\?\\")
        and len(s) >= 6
        and s[4].isascii()
        and s[4].isalpha()
        and s[5] == ":"
    )


def _reject_windows_unc_or_device(path: str) -> None:
    if os.name == "nt":
        raw = str(path).replace("/", "\\")
        # Allow local extended-length paths (\\?\C:\...) while rejecting UNC/device shares.
        if _is_win_drive_extended(raw):
            return
        if raw.startswith("\\\\"):
            raise ValueError(f"UNC or device paths are not allowed: {path!r}")
        drive = os.path.splitdrive(os.path.abspath(path))[0]
        if drive.startswith("\\\\") and not _is_win_drive_extended(drive):
            raise ValueError(f"UNC or device paths are not allowed: {path!r}")


def _ensure_safe_dir(
    path: str, *, mode: int = 0o700, base: Optional[str] = None
) -> str:
    _reject_windows_unc_or_device(path)
    norm = os.path.normpath(os.path.abspath(path))
    _check_no_redirect_chain(norm, base=base)
    os.makedirs(norm, mode=mode, exist_ok=True)
    _check_no_redirect_chain(norm, base=base)
    if os.name != "nt" and mode == 0o700:
        st = os.lstat(norm)
        if st.st_uid != os.getuid():
            raise PpkDaemonError(
                f"private directory {norm} is not owned by current user"
            )
        if stat.S_IMODE(st.st_mode) & 0o077:
            try:
                os.chmod(norm, 0o700)
            except OSError as exc:
                raise PpkDaemonError(
                    f"cannot restrict permissions on {norm} to 0700: {exc}"
                ) from exc
    return norm


def _open_no_redirect(path: str, flags: int, *, mode: int = 0o600) -> Any:
    """Open a file without following symlinks or reparse points."""
    if os.path.lexists(path) and _is_redirect(path):
        raise PpkDaemonError(f"refusing to open redirected file: {path}")
    nofollow = getattr(os, "O_NOFOLLOW", 0)
    return os.open(path, flags | nofollow, mode)


def default_session_dir() -> str:
    """Directory holding session metadata, lock files, logs, and temp spools."""
    override = os.environ.get("SIFLI_PPK_SESSION_DIR")
    if override and override.strip():
        return os.path.abspath(override.strip())
    return os.path.join(os.path.expanduser("~"), ".sifli", "ppk-sessions")


def _session_path(session_id: str, session_dir: Optional[str] = None) -> str:
    if not isinstance(session_id, str) or _SESSION_ID_RE.fullmatch(session_id) is None:
        raise ValueError(f"invalid session id {session_id!r}")
    root = session_dir or default_session_dir()
    return os.path.join(root, f"{session_id}.json")


def _atomic_write_json(
    path: str, payload: Mapping[str, Any], *, private: bool = True
) -> None:
    parent = os.path.dirname(os.path.abspath(path)) or "."
    _ensure_safe_dir(parent, mode=0o700 if private else 0o755)
    fd, tmp_path = tempfile.mkstemp(prefix=".ppk-sess-", suffix=".tmp", dir=parent)
    try:
        if private and os.name != "nt":
            os.fchmod(fd, 0o600)
        with os.fdopen(fd, "w", encoding="utf-8") as handle:
            json.dump(payload, handle, indent=2, sort_keys=True)
            handle.write("\n")
        os.replace(tmp_path, path)
    except BaseException:
        try:
            os.remove(tmp_path)
        except OSError:
            pass
        raise


def _pid_alive(pid: Any) -> bool:
    if isinstance(pid, bool) or not isinstance(pid, int) or pid <= 0:
        return False
    if os.name == "nt":
        try:
            import ctypes

            kernel32 = ctypes.windll.kernel32
            process_query_limited = 0x1000
            handle = kernel32.OpenProcess(process_query_limited, False, pid)
            if not handle:
                return False
            try:
                code = ctypes.c_ulong()
                if kernel32.GetExitCodeProcess(handle, ctypes.byref(code)):
                    return code.value == 259  # STILL_ACTIVE
                return True
            finally:
                kernel32.CloseHandle(handle)
        except Exception:  # noqa: BLE001 - conservative fallback
            return False
    try:
        os.kill(pid, 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True


def device_identity_key(port: str, serial_number: Optional[str] = None) -> str:
    """Stable device lock key: prefer USB serial number, else normalized port."""
    if serial_number and str(serial_number).strip():
        return f"sn:{str(serial_number).strip()}"
    return f"port:{normalize_port(str(port).strip())}"


def _lock_file_path(device_key: str, session_dir: Optional[str] = None) -> str:
    root = _ensure_safe_dir(session_dir or default_session_dir())
    locks_dir = _ensure_safe_dir(os.path.join(root, "locks"), base=root)
    digest = hashlib.sha256(device_key.encode("utf-8")).hexdigest()[:16]
    return os.path.join(locks_dir, f"{digest}.lock")


class DeviceLock:
    """Cross-process non-blocking exclusive lock for one physical PPK2."""

    def __init__(self, device_key: str, session_dir: Optional[str] = None) -> None:
        self.device_key = device_key
        self.path = _lock_file_path(device_key, session_dir)
        self._handle: Optional[Any] = None

    def acquire(self) -> None:
        if self._handle is not None:
            return
        fd = _open_no_redirect(
            self.path,
            os.O_RDWR | os.O_CREAT | getattr(os, "O_BINARY", 0),
            mode=0o600,
        )
        handle = os.fdopen(fd, "r+b")
        try:
            if os.name == "nt":
                import msvcrt

                handle.seek(0)
                if os.fstat(handle.fileno()).st_size == 0:
                    handle.write(b"\0")
                    handle.flush()
                handle.seek(0)
                msvcrt.locking(handle.fileno(), msvcrt.LK_NBLCK, 1)
            else:
                import fcntl

                fcntl.flock(handle.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError as exc:
            handle.close()
            raise PpkDaemonBusyError(
                f"PPK2 device ({self.device_key}) is already locked by another session"
            ) from exc
        self._handle = handle

    def release(self) -> None:
        handle, self._handle = self._handle, None
        if handle is None:
            return
        try:
            if os.name == "nt":
                import msvcrt

                handle.seek(0)
                msvcrt.locking(handle.fileno(), msvcrt.LK_UNLCK, 1)
            else:
                import fcntl

                fcntl.flock(handle.fileno(), fcntl.LOCK_UN)
        except OSError:
            pass
        finally:
            handle.close()

    def __enter__(self) -> "DeviceLock":
        self.acquire()
        return self

    def __exit__(self, *_exc: Any) -> None:
        self.release()


# -- session registry --------------------------------------------------------


def _strip_secret(record: Mapping[str, Any]) -> Dict[str, Any]:
    return {k: v for k, v in record.items() if k not in ("token", "spawn_digest")}


def load_session(session_id: str, session_dir: Optional[str] = None) -> Dict[str, Any]:
    path = _session_path(session_id, session_dir)
    _check_no_redirect_chain(path, base=session_dir or default_session_dir())
    fd = _open_no_redirect(path, os.O_RDONLY)
    with os.fdopen(fd, "r", encoding="utf-8") as handle:
        data = json.load(handle)
    if not isinstance(data, dict):
        raise PpkDaemonError(f"invalid session record: {path}")
    return data


def remove_session(session_id: str, session_dir: Optional[str] = None) -> None:
    try:
        os.remove(_session_path(session_id, session_dir))
    except OSError:
        pass


def list_sessions(
    session_dir: Optional[str] = None,
    *,
    prune_stale: bool = False,
    include_secret: bool = False,
) -> List[Dict[str, Any]]:
    root = session_dir or default_session_dir()
    if not os.path.isdir(root):
        return []
    result: List[Dict[str, Any]] = []
    for entry in sorted(os.listdir(root)):
        if not entry.endswith(".json"):
            continue
        path = os.path.join(root, entry)
        try:
            fd = _open_no_redirect(path, os.O_RDONLY)
            with os.fdopen(fd, "r", encoding="utf-8") as handle:
                data = json.load(handle)
        except (OSError, ValueError, PpkDaemonError):
            continue
        if not isinstance(data, dict) or not data.get("session_id"):
            continue
        alive = _pid_alive(data.get("pid"))
        if not alive and prune_stale:
            try:
                os.remove(path)
            except OSError:
                pass
            continue
        item = dict(data) if include_secret else _strip_secret(data)
        item["alive"] = alive
        result.append(item)
    return result


def resolve_session(
    session_id: Optional[str] = None,
    *,
    session_dir: Optional[str] = None,
) -> Optional[Dict[str, Any]]:
    """Resolve one active session record (with secret token), or ``None``."""
    root = session_dir or default_session_dir()
    if session_id:
        try:
            data = load_session(session_id, root)
        except FileNotFoundError:
            raise PpkSessionLostError(f"no session found with id {session_id!r}") from None
        if not _pid_alive(data.get("pid")):
            remove_session(session_id, root)
            raise PpkSessionLostError(
                f"PPK2 session {session_id!r} (pid {data.get('pid')}) exited "
                "unexpectedly; output power state is unknown"
            )
        return data

    sessions = list_sessions(root, prune_stale=False, include_secret=True)
    live: List[Dict[str, Any]] = []
    stale: List[Dict[str, Any]] = []
    for item in sessions:
        if item.get("alive"):
            live.append(item)
        else:
            stale.append(item)
            remove_session(str(item["session_id"]), root)
    if len(live) == 1:
        return live[0]
    if len(live) > 1:
        ids = ", ".join(str(item["session_id"]) for item in live)
        raise PpkDaemonError(
            f"multiple active PPK2 sessions ({ids}); specify --session ID"
        )
    if stale:
        sid = stale[-1].get("session_id")
        raise PpkSessionLostError(
            f"previous PPK2 session {sid!r} exited unexpectedly; "
            "output power state is unknown (not automatically re-powered)"
        )
    return None


# -- export helpers ----------------------------------------------------------


def _write_csv_file(
    path: str,
    samples_ua: Any,
    sample_rate_hz: int,
    *,
    period_s: float = 0.001,
    logic: Any = None,
) -> str:
    import numpy as np

    if period_s <= 0 or not math.isfinite(float(period_s)):
        raise ValueError(f"csv_period must be positive finite, got {period_s!r}")
    samples = np.asarray(samples_ua, dtype=np.float32)
    step = max(1, int(round(float(period_s) * int(sample_rate_hz))))
    total = int(samples.size)
    full = (total // step) * step
    rows = (
        list(samples[:full].reshape(-1, step).mean(axis=1, dtype=np.float64))
        if full
        else []
    )
    if full < total:
        rows.append(float(samples[full:].mean(dtype=np.float64)))
    headers = ["time_s", "current_ua"] + [f"D{ch}" for ch in range(8)]
    parent = os.path.dirname(os.path.abspath(path)) or "."
    _ensure_safe_dir(parent, mode=0o755)
    fd, tmp_path = tempfile.mkstemp(prefix=".ppk-csv-", suffix=".tmp", dir=parent)
    try:
        with os.fdopen(fd, "w", encoding="utf-8", newline="\n") as handle:
            handle.write(",".join(headers if logic is not None else headers[:2]) + "\n")
            for idx, val in enumerate(rows):
                start = idx * step
                end = min(start + step, total)
                handle.write(f"{start / float(sample_rate_hz):.6f},{val:.3f}")
                if logic is not None:
                    levels = int(logic[end - 1])
                    for ch in range(8):
                        handle.write(f",{(levels >> ch) & 1}")
                handle.write("\n")
        os.replace(tmp_path, path)
    except BaseException:
        try:
            os.remove(tmp_path)
        except OSError:
            pass
        raise
    return path


def _write_raw_file(path: str, samples_ua: Any) -> str:
    import numpy as np

    arr = np.asarray(samples_ua, dtype="<f4")
    parent = os.path.dirname(os.path.abspath(path)) or "."
    _ensure_safe_dir(parent, mode=0o755)
    fd, tmp_path = tempfile.mkstemp(prefix=".ppk-raw-", suffix=".tmp", dir=parent)
    try:
        with os.fdopen(fd, "wb") as handle:
            handle.write(arr.tobytes())
        os.replace(tmp_path, path)
    except BaseException:
        try:
            os.remove(tmp_path)
        except OSError:
            pass
        raise
    return path


def _validate_export_args(
    name: str,
    save_dir: Optional[str],
    formats: Sequence[str],
    csv_period: float,
    include_logic: bool,
    *,
    has_logic: Optional[bool] = None,
) -> Tuple[str, List[str]]:
    safe_name = validate_capture_name(name)
    norm_formats = [str(fmt).strip().lower() for fmt in formats if str(fmt).strip()]
    if not norm_formats:
        raise ValueError("formats must specify at least one export format")
    allowed = {"ppk2", "json", "csv", "raw"}
    unknown = sorted(set(norm_formats) - allowed)
    if unknown:
        raise ValueError(f"unsupported export format(s): {', '.join(unknown)}")
    if not math.isfinite(float(csv_period)) or float(csv_period) <= 0:
        raise ValueError(f"csv_period must be positive finite, got {csv_period!r}")
    if save_dir is not None:
        _reject_windows_unc_or_device(save_dir)
        _check_no_redirect_chain(save_dir)
    if include_logic and has_logic is False:
        raise ValueError("capture has no digital channels; cannot export --include-logic")
    return safe_name, norm_formats


def export_capture_bundle(
    save_dir: str,
    name: str,
    samples_ua: Any,
    sample_rate_hz: int,
    summary: Mapping[str, Any],
    *,
    logic: Any = None,
    formats: Sequence[str] = ("ppk2", "json", "csv"),
    csv_period: float = 0.001,
    include_logic: bool = False,
) -> Dict[str, str]:
    """Write ``<save_dir>/<name>.{ppk2,json,csv[,raw]}`` atomically."""
    safe_name, norm_formats = _validate_export_args(
        name,
        save_dir,
        formats,
        csv_period,
        include_logic,
        has_logic=(logic is not None),
    )
    out_dir = _ensure_safe_dir(save_dir, mode=0o755)
    exported: Dict[str, str] = {}
    if "ppk2" in norm_formats:
        ppk2_path = os.path.join(out_dir, f"{safe_name}.ppk2")
        save_ppk2(ppk2_path, samples_ua, int(sample_rate_hz), logic=logic)
        exported["ppk2"] = ppk2_path
    if "csv" in norm_formats:
        csv_path = os.path.join(out_dir, f"{safe_name}.csv")
        _write_csv_file(
            csv_path,
            samples_ua,
            int(sample_rate_hz),
            period_s=csv_period,
            logic=logic if include_logic else None,
        )
        exported["csv"] = csv_path
    if "raw" in norm_formats:
        raw_path = os.path.join(out_dir, f"{safe_name}.raw")
        _write_raw_file(raw_path, samples_ua)
        exported["raw"] = raw_path
    if "json" in norm_formats:
        json_path = os.path.join(out_dir, f"{safe_name}.json")
        exported["json"] = json_path
        doc = dict(summary)
        doc["exported"] = dict(exported)
        _atomic_write_json(json_path, doc, private=False)
    return exported


# -- chunked async disk spooling ---------------------------------------------


class _ChunkSpooler:
    """Spool raw PPK2 bytes to disk chunks via a background writer thread."""

    def __init__(
        self,
        spool_root: str,
        spool_dir: str,
        *,
        flush_bytes: int = DEFAULT_CHUNK_FLUSH_BYTES,
        max_total_bytes: int = MAX_SPOOL_BYTES,
    ) -> None:
        self.spool_root = _ensure_safe_dir(spool_root, mode=0o700)
        self.spool_dir = _ensure_safe_dir(spool_dir, mode=0o700, base=self.spool_root)
        self.flush_bytes = max(1, int(flush_bytes))
        self.max_total_bytes = max(1, int(max_total_bytes))
        self._lock = threading.Lock()
        self._buf = bytearray()
        self._buf_started_at: Optional[float] = None
        self._write_q: "queue.Queue[Optional[Tuple[int, bytes, Optional[float], float]]]" = (
            queue.Queue(maxsize=_SPOOL_QUEUE_MAX)
        )
        self._write_error: Optional[BaseException] = None
        self._next_idx = 0
        self.chunks: List[Dict[str, Any]] = []
        self.total_bytes = 0
        self.first_at: Optional[float] = None
        self._writer = threading.Thread(
            target=self._writer_loop, name="ppk2-spool-writer", daemon=True
        )
        self._writer.start()

    def _writer_loop(self) -> None:
        while True:
            item = self._write_q.get()
            if item is None:
                return
            idx, raw, started_at, ended_at = item
            try:
                path = os.path.join(self.spool_dir, f"chunk_{idx:06d}.bin")
                fd = _open_no_redirect(
                    path,
                    os.O_WRONLY | os.O_CREAT | os.O_TRUNC | getattr(os, "O_BINARY", 0),
                    mode=0o600,
                )
                with os.fdopen(fd, "wb") as handle:
                    handle.write(raw)
                with self._lock:
                    self.chunks.append(
                        {
                            "index": idx,
                            "path": path,
                            "raw_bytes": len(raw),
                            "started_at": started_at,
                            "ended_at": ended_at,
                        }
                    )
            except BaseException as exc:  # noqa: BLE001
                with self._lock:
                    if self._write_error is None:
                        self._write_error = exc

    def chunk_count(self) -> int:
        with self._lock:
            return len(self.chunks)

    def _take_buf_locked(
        self, ended_at: float
    ) -> Optional[Tuple[int, bytes, Optional[float], float]]:
        if not self._buf:
            return None
        idx = self._next_idx
        self._next_idx += 1
        raw = bytes(self._buf)
        started_at = self._buf_started_at
        self._buf.clear()
        self._buf_started_at = None
        return (idx, raw, started_at, ended_at)

    def on_chunk(self, data: bytes) -> bool:
        # Assumes a single producer thread (SampleReader) delivers chunks in order.
        if not data:
            return True
        now = time.monotonic()
        pending: Optional[Tuple[int, bytes, Optional[float], float]] = None
        with self._lock:
            if self._write_error is not None:
                raise PpkDaemonError(f"spool write failed: {self._write_error}")
            if self.total_bytes + len(data) > self.max_total_bytes:
                raise PpkDaemonError(
                    f"recording exceeded spool byte limit ({self.max_total_bytes} bytes)"
                )
            if self.first_at is None:
                self.first_at = now
            if self._buf_started_at is None:
                self._buf_started_at = now
            self._buf.extend(data)
            self.total_bytes += len(data)
            if len(self._buf) >= self.flush_bytes:
                pending = self._take_buf_locked(now)
        # Put outside self._lock so _writer_loop can acquire self._lock to drain.
        if pending is not None:
            self._write_q.put(pending, timeout=5.0)
        return True

    def _drain(self) -> None:
        with self._lock:
            pending = self._take_buf_locked(time.monotonic())
        if pending is not None:
            self._write_q.put(pending, timeout=5.0)
        if self._writer.is_alive():
            self._write_q.put(None, timeout=5.0)
            self._writer.join(timeout=15.0)
            if self._writer.is_alive():
                raise PpkDaemonError(
                    "spool writer thread did not finish within 15 s"
                )
        with self._lock:
            if self._write_error is not None:
                raise PpkDaemonError(f"spool write failed: {self._write_error}")

    def finalize_and_decode(
        self, calibration: protocol.Calibration
    ) -> Tuple[Any, Any, Dict[str, Any]]:
        """Flush tail chunk, stream-decode chunk by chunk, track counter gaps."""
        import numpy as np

        self._drain()
        with self._lock:
            chunk_records = sorted(self.chunks, key=lambda c: c["index"])

        if not chunk_records:
            return (
                np.zeros(0, dtype=np.float32),
                np.zeros(0, dtype=np.uint8),
                {
                    "chunk_count": 0,
                    "raw_bytes": 0,
                    "dropped": None,
                    "gap_count": 0,
                    "chunks": [],
                },
            )

        # Determine initial alignment from the first chunk (read at most 4096 B).
        fd0 = _open_no_redirect(chunk_records[0]["path"], os.O_RDONLY | getattr(os, "O_BINARY", 0))
        with os.fdopen(fd0, "rb") as handle:
            probe = handle.read(4096)
        alignment = protocol.align(probe)
        align_offset = int(alignment.offset)
        use_counter = bool(alignment.counter)

        smoother = protocol._Smoother()
        remainder = bytearray()
        samples_parts: List[Any] = []
        logic_parts: List[Any] = []
        manifest_out: List[Dict[str, Any]] = []
        prev_ctr: Optional[int] = None
        total_gaps = 0
        total_raw = 0
        first_chunk = True

        for rec in chunk_records:
            fdi = _open_no_redirect(rec["path"], os.O_RDONLY | getattr(os, "O_BINARY", 0))
            with os.fdopen(fdi, "rb") as handle:
                blob = handle.read()
            total_raw += len(blob)
            if first_chunk:
                blob = blob[align_offset:]
                first_chunk = False
            remainder.extend(blob)
            usable = (len(remainder) // SAMPLE_BYTES) * SAMPLE_BYTES
            chunk_gaps = 0
            if usable > 0:
                frame_bytes = bytes(remainder[:usable])
                del remainder[:usable]
                words = np.frombuffer(frame_bytes, dtype="<u4")
                ranges, raw_ua = protocol._decode_chunk(words, calibration)
                cur_s = smoother.apply(raw_ua, ranges)
                cur_l = ((words >> 24) & 0xFF).astype(np.uint8)
                samples_parts.append(cur_s)
                logic_parts.append(cur_l)
                if use_counter and words.size > 0:
                    ctrs = (words >> 18) & 0x3F
                    if prev_ctr is not None:
                        if int((int(ctrs[0]) - prev_ctr) & 0x3F) != 1:
                            chunk_gaps += 1
                    if ctrs.size >= 2:
                        chunk_gaps += int(
                            np.sum(((ctrs[1:] - ctrs[:-1]) & 0x3F) != 1)
                        )
                    prev_ctr = int(ctrs[-1])
            total_gaps += chunk_gaps
            manifest_out.append(
                {
                    "index": rec["index"],
                    "raw_bytes": rec["raw_bytes"],
                    "started_at": rec["started_at"],
                    "ended_at": rec["ended_at"],
                    "gap_count": chunk_gaps,
                }
            )

        if samples_parts:
            samples = np.concatenate(samples_parts)
            logic = np.concatenate(logic_parts)
        else:
            samples = np.zeros(0, dtype=np.float32)
            logic = np.zeros(0, dtype=np.uint8)
        dropped: Optional[bool] = (total_gaps > 0) if use_counter else None
        return (
            samples,
            logic,
            {
                "chunk_count": len(manifest_out),
                "raw_bytes": total_raw,
                "dropped": dropped,
                "gap_count": total_gaps,
                "align_offset": align_offset,
                "counter": use_counter,
                "chunks": manifest_out,
            },
        )

    def cleanup(self) -> None:
        try:
            self._drain()
        except Exception:  # noqa: BLE001 - best effort drain on abort
            pass
        if self._writer.is_alive():
            return
        try:
            real_root = os.path.realpath(self.spool_root)
            real_dir = os.path.realpath(self.spool_dir)
            if (
                not _is_redirect(self.spool_dir)
                and os.path.commonpath([real_root, real_dir]) == real_root
                and real_dir != real_root
            ):
                shutil.rmtree(self.spool_dir)
        except (OSError, ValueError, PpkDaemonError):
            pass


# -- host-side streaming ring-buffer trigger ---------------------------------


def _validate_trigger_config(cfg: Mapping[str, Any]) -> Dict[str, Any]:
    kind = str(cfg.get("kind", "")).strip().lower()
    if kind not in ("current", "digital"):
        raise ValueError(f"trigger kind must be 'current' or 'digital', got {kind!r}")
    pre_ms = float(cfg.get("pre_trigger_ms", 5.0))
    post_ms = float(cfg.get("post_trigger_ms", 20.0))
    timeout_s = float(cfg.get("timeout_s", 10.0))
    repeat = _strict_int(cfg.get("repeat", 1), "repeat")
    if not math.isfinite(pre_ms) or not 0.0 <= pre_ms <= MAX_PRE_TRIGGER_MS:
        raise ValueError(f"pre_trigger_ms must be in [0, {MAX_PRE_TRIGGER_MS:g}]")
    if not math.isfinite(post_ms) or not 0.0 < post_ms <= MAX_POST_TRIGGER_MS:
        raise ValueError(f"post_trigger_ms must be in (0, {MAX_POST_TRIGGER_MS:g}]")
    if not math.isfinite(timeout_s) or not 0.0 < timeout_s <= MAX_TRIGGER_TIMEOUT_S:
        raise ValueError(f"timeout_s must be in (0, {MAX_TRIGGER_TIMEOUT_S:g}]")
    if not 1 <= repeat <= MAX_TRIGGER_REPEAT:
        raise ValueError(f"repeat must be in [1, {MAX_TRIGGER_REPEAT}]")
    edge = str(cfg.get("edge", "rising")).strip().lower()
    if edge not in ("rising", "falling", "both"):
        raise ValueError(f"edge must be rising/falling/both, got {edge!r}")
    out: Dict[str, Any] = {
        "kind": kind,
        "edge": edge,
        "pre_trigger_ms": pre_ms,
        "post_trigger_ms": post_ms,
        "timeout_s": timeout_s,
        "repeat": repeat,
    }
    if kind == "current":
        thr = float(cfg["threshold_ua"])
        hyst = float(cfg.get("hysteresis_ua", 0.0))
        if not math.isfinite(thr):
            raise ValueError("threshold_ua must be finite")
        if not math.isfinite(hyst) or hyst < 0:
            raise ValueError("hysteresis_ua must be non-negative finite")
        out["threshold_ua"] = thr
        out["hysteresis_ua"] = hyst
    else:
        raw_ch = cfg.get("channel", 0)
        if isinstance(raw_ch, str):
            text = raw_ch.strip().upper()
            ch = int(text[1:] if text.startswith("D") else text)
        else:
            ch = _strict_int(raw_ch, "channel")
        if not 0 <= ch <= 7:
            raise ValueError(f"digital trigger channel must be 0..7, got {raw_ch!r}")
        out["channel"] = ch
    return out


def run_streaming_trigger(
    backend: Any,
    trigger_config: Mapping[str, Any],
    *,
    sample_rate_hz: int = SAMPLE_RATE_HZ,
) -> Dict[str, Any]:
    """Capture pre/post-trigger windows from live PPK2 bytes using a ring buffer.

    Aligns frame offset from the initial stream prefix, carries a persistent
    ``_Smoother`` across chunks, updates hysteresis/edge history on every sample
    (including inside active capture windows), and explicitly reports
    ``trigger_mode="host_streaming"``.
    """
    import numpy as np

    cfg = _validate_trigger_config(trigger_config)
    cal = (
        backend.current_calibration()
        if hasattr(backend, "current_calibration")
        else None
    )
    if cal is None:
        cal = protocol.Calibration(
            vdd_mv=int(getattr(backend, "_voltage_mv", 3300) or 3300)
        )

    rate = int(sample_rate_hz)
    pre_n = max(0, int(round((cfg["pre_trigger_ms"] / 1000.0) * rate)))
    post_n = max(1, int(round((cfg["post_trigger_ms"] / 1000.0) * rate)))
    lock = threading.Lock()
    done_ev = threading.Event()
    aligned = False
    use_counter = False
    smoother = protocol._Smoother()
    prev_ctr: Optional[int] = None
    gap_count = 0
    probe_buf = bytearray()
    remainder = bytearray()
    ring_i: Deque[float] = deque(maxlen=max(1, pre_n)) if pre_n > 0 else deque(maxlen=1)
    ring_l: Deque[int] = deque(maxlen=max(1, pre_n)) if pre_n > 0 else deque(maxlen=1)

    total_samples = 0
    prev_sample: Optional[float] = None
    prev_logic: Optional[int] = None
    armed_high = True
    armed_low = True
    active_win: Optional[Tuple[int, List[float], List[int], int]] = None
    captured_windows: List[Tuple[int, Any, Any]] = []

    def _edge_hit(cur_i: float, cur_l: int) -> bool:
        nonlocal prev_sample, prev_logic, armed_high, armed_low
        hit = False
        if cfg["kind"] == "current":
            thr = cfg["threshold_ua"]
            hyst = cfg["hysteresis_ua"]
            if prev_sample is not None:
                if cfg["edge"] in ("rising", "both"):
                    if armed_high and prev_sample < thr <= cur_i:
                        hit = True
                        armed_high = False
                    elif not armed_high and cur_i <= (thr - hyst):
                        armed_high = True
                if cfg["edge"] in ("falling", "both"):
                    if armed_low and prev_sample > thr >= cur_i:
                        hit = True
                        armed_low = False
                    elif not armed_low and cur_i >= (thr + hyst):
                        armed_low = True
        else:
            ch = cfg["channel"]
            cur_b = (cur_l >> ch) & 1
            if prev_logic is not None:
                prev_b = (prev_logic >> ch) & 1
                if cfg["edge"] == "rising" and prev_b == 0 and cur_b == 1:
                    hit = True
                elif cfg["edge"] == "falling" and prev_b == 1 and cur_b == 0:
                    hit = True
                elif cfg["edge"] == "both" and prev_b != cur_b:
                    hit = True
        prev_sample = cur_i
        prev_logic = cur_l
        return hit

    def _process_bytes(raw: bytes) -> bool:
        nonlocal total_samples, active_win, prev_ctr, gap_count
        remainder.extend(raw)
        usable = (len(remainder) // SAMPLE_BYTES) * SAMPLE_BYTES
        if usable <= 0:
            return True
        blob = bytes(remainder[:usable])
        del remainder[:usable]
        words = np.frombuffer(blob, dtype="<u4")
        if use_counter and words.size > 0:
            ctrs = (words >> 18) & 0x3F
            if prev_ctr is not None and int((int(ctrs[0]) - prev_ctr) & 0x3F) != 1:
                gap_count += 1
            if ctrs.size >= 2:
                gap_count += int(np.sum(((ctrs[1:] - ctrs[:-1]) & 0x3F) != 1))
            prev_ctr = int(ctrs[-1])
        ranges, raw_ua = protocol._decode_chunk(words, cal)
        samples = smoother.apply(raw_ua, ranges)
        logic = ((words >> 24) & 0xFF).astype(np.uint8)

        for idx in range(int(samples.size)):
            cur_i = float(samples[idx])
            cur_l = int(logic[idx])
            # Always update edge/hysteresis history so active windows never leave stale state.
            hit = _edge_hit(cur_i, cur_l)
            if active_win is not None:
                trig_idx, wi, wl, actual_pre = active_win
                wi.append(cur_i)
                wl.append(cur_l)
                if len(wi) - actual_pre >= post_n:
                    captured_windows.append(
                        (
                            trig_idx,
                            np.asarray(wi, dtype=np.float32),
                            np.asarray(wl, dtype=np.uint8),
                        )
                    )
                    active_win = None
                    if len(captured_windows) >= cfg["repeat"]:
                        done_ev.set()
                        return False
            elif hit:
                pre_i = list(ring_i) if pre_n > 0 else []
                pre_l = list(ring_l) if pre_n > 0 else []
                actual_pre = len(pre_i)
                pre_i.append(cur_i)
                pre_l.append(cur_l)
                active_win = (total_samples, pre_i, pre_l, actual_pre)
                if post_n <= 1:
                    captured_windows.append(
                        (
                            total_samples,
                            np.asarray(pre_i, dtype=np.float32),
                            np.asarray(pre_l, dtype=np.uint8),
                        )
                    )
                    active_win = None
                    if len(captured_windows) >= cfg["repeat"]:
                        done_ev.set()
                        return False
            if pre_n > 0:
                ring_i.append(cur_i)
                ring_l.append(cur_l)
            total_samples += 1
        return True

    def on_chunk(data: bytes) -> bool:
        nonlocal aligned, use_counter
        with lock:
            if len(captured_windows) >= cfg["repeat"]:
                done_ev.set()
                return False
            if not aligned:
                probe_buf.extend(data)
                if len(probe_buf) < _ALIGN_PROBE_BYTES:
                    return True
                alignment = protocol.align(bytes(probe_buf))
                use_counter = bool(alignment.counter)
                aligned = True
                start = int(alignment.offset)
                initial = bytes(probe_buf[start:])
                probe_buf.clear()
                return _process_bytes(initial)
            return _process_bytes(data)

    limit_s = (
        cfg["timeout_s"]
        + (cfg["post_trigger_ms"] / 1000.0) * cfg["repeat"]
        + 1.0
    )
    backend.start_capture(limit_s=limit_s, on_chunk=on_chunk, retain_chunks=False)
    deadline = time.monotonic() + cfg["timeout_s"]
    grace_added = False
    try:
        while not done_ev.is_set():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                with lock:
                    if active_win is not None and not grace_added:
                        deadline = time.monotonic() + (cfg["post_trigger_ms"] / 1000.0) + 0.25
                        grace_added = True
                        continue
                    if not aligned and probe_buf:
                        alignment = protocol.align(bytes(probe_buf))
                        use_counter = bool(alignment.counter)
                        aligned = True
                        initial = bytes(probe_buf[int(alignment.offset) :])
                        probe_buf.clear()
                        _process_bytes(initial)
                        if active_win is not None and not grace_added:
                            deadline = time.monotonic() + (cfg["post_trigger_ms"] / 1000.0) + 0.25
                            grace_added = True
                            continue
                break
            done_ev.wait(min(_POLL_S, remaining))
    finally:
        backend.stop_capture()

    if not captured_windows:
        raise PpkDaemonError(
            f"trigger did not fire within {cfg['timeout_s']:g} s"
        )

    triggers_meta: List[Dict[str, Any]] = []
    for idx, (trig_sample, w_i, _w_l) in enumerate(captured_windows):
        vals = w_i.astype(np.float64)
        triggers_meta.append(
            {
                "index": idx + 1,
                "trigger_sample": int(trig_sample),
                "trigger_time_s": trig_sample / float(rate),
                "pre_trigger_ms": cfg["pre_trigger_ms"],
                "post_trigger_ms": cfg["post_trigger_ms"],
                "samples": int(vals.size),
                "mean_ua": float(np.mean(vals)),
                "max_ua": float(np.max(vals)),
                "min_ua": float(np.min(vals)),
            }
        )

    return {
        "trigger_mode": "host_streaming",
        "trigger_config": cfg,
        "triggers": triggers_meta,
        "samples_ua": captured_windows[-1][1],
        "logic": captured_windows[-1][2],
        "sample_rate_hz": rate,
        "dropped": (gap_count > 0) if use_counter else None,
        "gap_count": gap_count,
    }


# -- daemon server -----------------------------------------------------------


def _summarize_array(
    samples_ua: Any,
    sample_rate_hz: int,
    *,
    voltage_mv: Optional[int],
    name: str,
    elapsed_s: Optional[float] = None,
    dropped: Optional[bool] = None,
    gaps: Sequence[Tuple[float, float]] = (),
    gap_count_override: Optional[int] = None,
    logic: Any = None,
) -> Dict[str, Any]:
    import numpy as np

    arr = np.asarray(samples_ua, dtype=np.float64)
    count = int(arr.size)
    rate = int(sample_rate_hz)
    if count == 0:
        raise PpkDaemonError("PPK2 returned zero samples")
    if not np.isfinite(arr).all():
        raise PpkDaemonError("PPK2 returned non-finite sample values")
    duration_s = count / float(rate) if rate > 0 else 0.0
    mean_ua = float(arr.mean())
    p50, p95, p99 = (float(v) for v in np.percentile(arr, [50, 95, 99]))
    charge_uc = float(arr.sum()) / float(rate) if rate > 0 else 0.0
    charge_uah = charge_uc / 3600.0
    energy_uj = (
        charge_uc * (float(voltage_mv) / 1000.0)
        if voltage_mv is not None
        else None
    )
    energy_uwh = (energy_uj / 3600.0) if energy_uj is not None else None
    quality = evaluate_quality(
        arr, rate, elapsed_s=elapsed_s, dropped=dropped, gaps=gaps
    )
    if gap_count_override is not None and gap_count_override > quality["gap_count"]:
        quality["gap_count"] = int(gap_count_override)
        quality["quality_ok"] = False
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
        "min_ua": float(arr.min()),
        "max_ua": float(arr.max()),
        "p50_ua": p50,
        "p95_ua": p95,
        "p99_ua": p99,
        "rms_ua": float(np.sqrt(np.mean(arr * arr))),
        "charge_uc": charge_uc,
        "charge_uah": charge_uah,
        "energy_uj": energy_uj,
        "energy_uwh": energy_uwh,
        "digital_channels": 8 if logic is not None else 0,
        "quality": quality,
    }


class _PpkDaemon:
    """In-process state machine serving one PPK2 over loopback TCP."""

    def __init__(
        self,
        backend: Any,
        *,
        session_id: str,
        token: str,
        label: str = "default",
        origin: str = "explicit",
        on_exit: str = "power-off",
        idle_timeout_s: float = DEFAULT_IDLE_TIMEOUT_S,
        session_dir: Optional[str] = None,
        chunk_flush_bytes: int = DEFAULT_CHUNK_FLUSH_BYTES,
        sleeper: Callable[[float], None] = time.sleep,
    ) -> None:
        if _SESSION_ID_RE.fullmatch(str(session_id)) is None:
            raise ValueError(f"invalid session id {session_id!r}")
        if on_exit not in ("power-off", "keep"):
            raise ValueError(f"on_exit must be 'power-off' or 'keep', got {on_exit!r}")
        self.backend = backend
        self.session_id = session_id
        self._token = token
        self.label = label
        self.origin = origin
        self.on_exit = on_exit
        self.idle_timeout_s = max(1.0, float(idle_timeout_s))
        self.session_dir = session_dir or default_session_dir()
        self.chunk_flush_bytes = int(chunk_flush_bytes)
        self._sleeper = sleeper

        self._action_lock = threading.Lock()
        self._state_lock = threading.Lock()
        self.stopping = threading.Event()
        self._closed = False
        self.started_at = _utc_now()
        self._last_activity = time.monotonic()

        caps = dict(backend.capabilities())
        self._port = caps.get("port")
        self._serial_number = caps.get("serial_number")
        self._calibrated = caps.get("calibrated")
        cap_powered = caps.get("powered")
        self._powered: Optional[bool] = (
            bool(cap_powered) if isinstance(cap_powered, bool) else None
        )
        self._voltage_mv: Optional[int] = getattr(backend, "_voltage_mv", None)
        self._last_power_cmd: Optional[str] = None
        self._last_power_cmd_at: Optional[str] = None
        self._last_probe: Optional[Dict[str, Any]] = None
        self._recording: Optional[Dict[str, Any]] = None

    def verify_token(self, token: Any) -> bool:
        if not isinstance(token, str):
            return False
        try:
            candidate = token.encode("utf-8")
        except UnicodeEncodeError:
            return False
        return hmac.compare_digest(candidate, self._token.encode("utf-8"))

    def touch(self) -> None:
        with self._state_lock:
            self._last_activity = time.monotonic()

    def status(self) -> Dict[str, Any]:
        with self._state_lock:
            idle_used = max(0.0, time.monotonic() - self._last_activity)
            rec = None
            if self._recording is not None:
                elapsed = max(0.0, time.monotonic() - self._recording["started_mono"])
                rec = {
                    "name": self._recording["name"],
                    "started_at": self._recording["started_at"],
                    "elapsed_s": elapsed,
                    "max_seconds": self._recording["max_seconds"],
                    "mark_count": len(self._recording["marks"]),
                    "chunk_count": self._recording["spooler"].chunk_count(),
                }
            return {
                "session_id": self.session_id,
                "label": self.label,
                "origin": self.origin,
                "on_exit": self.on_exit,
                "pid": os.getpid(),
                "port": self._port,
                "serial_number": self._serial_number,
                "calibrated": self._calibrated,
                "powered": self._powered,
                "last_power_cmd": self._last_power_cmd,
                "last_power_cmd_at": self._last_power_cmd_at,
                "voltage_mv": self._voltage_mv,
                "last_probe": self._last_probe,
                "recording": rec,
                "idle_timeout_s": self.idle_timeout_s,
                "idle_remaining_s": max(0.0, self.idle_timeout_s - idle_used),
                "started_at": self.started_at,
            }

    def check_idle_expired(self) -> bool:
        with self._state_lock:
            if self._closed or self._recording is not None:
                return False
            return (time.monotonic() - self._last_activity) >= self.idle_timeout_s

    def close_if_idle(self) -> bool:
        """Close atomically only if still idle while holding ``_action_lock``."""
        with self._action_lock:
            if not self.check_idle_expired():
                return False
            self._op_close({})
            return True

    def handle(self, op: str, args: Mapping[str, Any]) -> Dict[str, Any]:
        if op == "status":
            with self._state_lock:
                if self._closed:
                    raise PpkDaemonError("session is closing")
            self.touch()
            return self.status()
        with self._action_lock:
            with self._state_lock:
                if self._closed:
                    raise PpkDaemonError("session is closing")
            self.touch()
            try:
                if op == "on":
                    return self._op_on(args)
                if op == "off":
                    return self._op_off()
                if op == "voltage":
                    return self._op_voltage(args)
                if op == "cycle":
                    return self._op_cycle(args)
                if op == "probe":
                    return self._op_probe(args)
                if op == "measure":
                    return self._op_measure(args)
                if op == "start":
                    return self._op_start(args)
                if op == "mark":
                    return self._op_mark(args)
                if op == "stop":
                    return self._op_stop(args)
                if op == "close":
                    return self._op_close(args)
                raise PpkDaemonError(f"unknown daemon op {op!r}")
            finally:
                self.touch()

    def _require_not_recording(self, op: str) -> None:
        with self._state_lock:
            if self._recording is not None:
                raise PpkDaemonBusyError(
                    f"cannot run '{op}' while recording {self._recording['name']!r} "
                    "is active; stop it first"
                )

    def _set_voltage_locked(self, mv: Any) -> int:
        val = _strict_int(mv, "voltage_mv")
        if not SOURCE_MIN_MV <= val <= SOURCE_MAX_MV:
            raise ValueError(f"voltage_mv must be integer in {SOURCE_MIN_MV}-{SOURCE_MAX_MV}")
        steps = self.backend.set_voltage(val)
        with self._state_lock:
            self._voltage_mv = val
        return int(steps)

    def _op_on(self, args: Mapping[str, Any]) -> Dict[str, Any]:
        self._require_not_recording("on")
        if args.get("voltage_mv") is not None:
            self._set_voltage_locked(args["voltage_mv"])
        self.backend.power_on()
        with self._state_lock:
            self._powered = True
            self._last_power_cmd = "on"
            self._last_power_cmd_at = _utc_now()
        return self.status()

    def _op_off(self) -> Dict[str, Any]:
        self._require_not_recording("off")
        self.backend.power_off()
        with self._state_lock:
            self._powered = False
            self._last_power_cmd = "off"
            self._last_power_cmd_at = _utc_now()
        return self.status()

    def _op_voltage(self, args: Mapping[str, Any]) -> Dict[str, Any]:
        self._require_not_recording("voltage")
        steps = self._set_voltage_locked(args.get("voltage_mv"))
        st = self.status()
        st["steps"] = steps
        return st

    def _op_cycle(self, args: Mapping[str, Any]) -> Dict[str, Any]:
        self._require_not_recording("cycle")
        off_s = float(args.get("off_s", 1.0))
        if not math.isfinite(off_s) or not 0.0 <= off_s <= 30.0:
            raise ValueError(f"off_s must be in [0, 30], got {off_s!r}")
        started = time.monotonic()
        self.backend.power_off()
        with self._state_lock:
            self._powered = False
            self._last_power_cmd = "cycle_off"
            self._last_power_cmd_at = _utc_now()
        if off_s > 0:
            self._sleeper(off_s)
        if args.get("voltage_mv") is not None:
            self._set_voltage_locked(args["voltage_mv"])
        self.backend.power_on()
        with self._state_lock:
            self._powered = True
            self._last_power_cmd = "cycle_on"
            self._last_power_cmd_at = _utc_now()
        st = self.status()
        st["cycle_s"] = time.monotonic() - started
        return st

    def _capture_fixed(self, seconds: float) -> Tuple[Any, Any, int, float, Optional[bool]]:
        self.backend.start_capture(limit_s=seconds)
        stopped = False
        try:
            wait_fn = getattr(self.backend, "wait_for_sampling", None)
            if callable(wait_fn):
                first_at = wait_fn(FIRST_SAMPLE_TIMEOUT_S)
                if first_at is None:
                    raise PpkDaemonError(
                        f"PPK2 produced no samples within {FIRST_SAMPLE_TIMEOUT_S:g} s"
                    )
            self._sleeper(seconds)
            stopped = True
            cap = self.backend.stop_capture()
        finally:
            if not stopped:
                try:
                    self.backend.stop_capture()
                except Exception:  # noqa: BLE001 - preserve primary error
                    pass
        return (
            cap.samples,
            cap.logic,
            int(cap.sample_rate_hz),
            float(cap.elapsed_s),
            cap.dropped,
        )

    def _op_probe(self, args: Mapping[str, Any]) -> Dict[str, Any]:
        self._require_not_recording("probe")
        seconds = float(args.get("seconds", 3.0))
        if not math.isfinite(seconds) or not 0.0 < seconds <= MAX_MEASURE_S:
            raise ValueError(f"seconds must be in (0, {MAX_MEASURE_S:g}], got {seconds!r}")
        samples, _logic, rate, elapsed_s, dropped = self._capture_fixed(seconds)
        result = probe_trace(
            samples,
            rate,
            elapsed_s=elapsed_s,
            dropped=dropped,
            threshold_ua=float(args.get("threshold_ua", 100.0)),
            merge_gap_ms=float(args.get("merge_gap_ms", 1.0)),
            min_ua=args.get("min_ua"),
            max_ua=args.get("max_ua"),
            expect_pulses=args.get("expect_pulses"),
        )
        result["timestamp_utc"] = _utc_now()
        result["powered"] = self._powered
        result["voltage_mv"] = self._voltage_mv
        with self._state_lock:
            self._last_probe = result
        return result

    def _op_measure(self, args: Mapping[str, Any]) -> Dict[str, Any]:
        self._require_not_recording("measure")
        name = validate_capture_name(str(args.get("name", "measure")))
        settle_s = float(args.get("settle_s", 0.0) or 0.0)
        skip_first_s = float(args.get("skip_first_s", 0.0) or 0.0)
        meta_kv = _validate_meta_kv(args.get("meta_kv"))
        if not math.isfinite(settle_s) or not 0.0 <= settle_s <= MAX_SETTLE_S:
            raise ValueError(f"settle_s must be in [0, {MAX_SETTLE_S:g}]")
        if not math.isfinite(skip_first_s) or skip_first_s < 0:
            raise ValueError("skip_first_s must be non-negative finite")
        trigger_cfg = args.get("trigger")
        seconds = float(args.get("seconds", 5.0))
        if trigger_cfg is None:
            if not math.isfinite(seconds) or not 0.0 < seconds <= MAX_MEASURE_S:
                raise ValueError(f"seconds must be in (0, {MAX_MEASURE_S:g}]")
            if skip_first_s >= seconds:
                raise ValueError(
                    f"skip_first_s ({skip_first_s}) must be < seconds ({seconds})"
                )
        save_dir = args.get("save_dir")
        formats = args.get("formats") or ("ppk2", "json", "csv")
        csv_period = float(args.get("csv_period", 0.001))
        include_logic = bool(args.get("include_logic", False))
        if save_dir:
            _validate_export_args(name, save_dir, formats, csv_period, include_logic)

        if args.get("voltage_mv") is not None:
            self._set_voltage_locked(args["voltage_mv"])
        if args.get("power_on"):
            self.backend.power_on()
            with self._state_lock:
                self._powered = True
                self._last_power_cmd = "on"
                self._last_power_cmd_at = _utc_now()
        if settle_s > 0:
            self._sleeper(settle_s)

        if trigger_cfg is not None:
            trig = run_streaming_trigger(self.backend, trigger_cfg)
            samples = trig["samples_ua"]
            logic = trig["logic"]
            rate = int(trig["sample_rate_hz"])
            summary = _summarize_array(
                samples,
                rate,
                voltage_mv=self._voltage_mv,
                name=name,
                dropped=trig.get("dropped"),
                gap_count_override=trig.get("gap_count", 0),
                logic=logic,
            )
            summary["trigger_mode"] = trig["trigger_mode"]
            summary["trigger_config"] = trig["trigger_config"]
            summary["triggers"] = trig["triggers"]
        else:
            samples, logic, rate, elapsed_s, dropped = self._capture_fixed(seconds)
            full_summary = _summarize_array(
                samples,
                rate,
                voltage_mv=self._voltage_mv,
                name=name,
                elapsed_s=elapsed_s,
                dropped=dropped,
                logic=logic,
            )
            if skip_first_s > 0:
                skip_n = int(round(skip_first_s * rate))
                if skip_n >= len(samples):
                    raise ValueError(
                        f"skip_first_s ({skip_first_s}) >= capture duration "
                        f"({len(samples) / float(rate):.3f} s)"
                    )
                eff_logic = logic[skip_n:] if logic is not None else None
                summary = _summarize_array(
                    samples[skip_n:],
                    rate,
                    voltage_mv=self._voltage_mv,
                    name=name,
                    dropped=dropped,
                    logic=eff_logic,
                )
                summary["skip_first_s"] = skip_first_s
                summary["full_window"] = full_summary
            else:
                summary = full_summary

        summary["session_id"] = self.session_id
        summary["settle_s"] = settle_s
        summary["metadata"] = {
            "session_id": self.session_id,
            "port": self._port,
            "serial_number": self._serial_number,
            "calibrated": self._calibrated,
            "powered": self._powered,
            "voltage_mv": self._voltage_mv,
            "last_power_cmd": self._last_power_cmd,
            "last_power_cmd_at": self._last_power_cmd_at,
            "custom": meta_kv,
        }
        exported: Dict[str, str] = {}
        if save_dir:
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
        summary["exported"] = exported
        return summary

    def _op_start(self, args: Mapping[str, Any]) -> Dict[str, Any]:
        self._require_not_recording("start")
        name = validate_capture_name(str(args.get("name", "")))
        max_seconds = float(args.get("max_seconds", DEFAULT_MAX_RECORD_S))
        if not math.isfinite(max_seconds) or not 0.0 < max_seconds <= MAX_RECORD_S:
            raise ValueError(f"max_seconds must be in (0, {MAX_RECORD_S:g}]")

        spool_root = _ensure_safe_dir(
            os.path.join(self.session_dir, "spool"), base=self.session_dir
        )
        spool_dir = os.path.join(spool_root, f"{self.session_id}-{secrets.token_hex(6)}")
        spooler = _ChunkSpooler(
            spool_root, spool_dir, flush_bytes=self.chunk_flush_bytes
        )
        try:
            self.backend.start_capture(
                limit_s=max_seconds,
                on_chunk=spooler.on_chunk,
                retain_chunks=False,
            )
        except BaseException:
            spooler.cleanup()
            raise
        rec: Dict[str, Any] = {
            "name": name,
            "started_at": _utc_now(),
            "started_mono": time.monotonic(),
            "max_seconds": max_seconds,
            "spooler": spooler,
            "marks": [],
            "auto_stopped": False,
            "stopped_cap": None,
            "auto_stop_error": None,
            "elapsed_s": None,
            "timer": None,
        }

        def _auto_stop() -> None:
            with self._action_lock:
                with self._state_lock:
                    if self._closed or self._recording is not rec or rec["auto_stopped"]:
                        return
                try:
                    cap = self.backend.stop_capture()
                    elapsed = max(0.0, time.monotonic() - rec["started_mono"])
                    with self._state_lock:
                        rec["stopped_cap"] = cap
                        rec["elapsed_s"] = elapsed
                        rec["auto_stopped"] = True
                except Exception as exc:  # noqa: BLE001 - surfaced by stop
                    if getattr(exc, "link_lost", False):
                        with self._state_lock:
                            self._powered = None
                    with self._state_lock:
                        rec["auto_stop_error"] = exc
                        rec["elapsed_s"] = max(
                            0.0, time.monotonic() - rec["started_mono"]
                        )
                        rec["auto_stopped"] = True

        timer = threading.Timer(max_seconds, _auto_stop)
        timer.daemon = True
        rec["timer"] = timer
        with self._state_lock:
            self._recording = rec
        timer.start()
        return {
            "recording": True,
            "name": name,
            "started_at": rec["started_at"],
            "max_seconds": max_seconds,
            "session_id": self.session_id,
            "powered": self._powered,
            "voltage_mv": self._voltage_mv,
        }

    def _op_mark(self, args: Mapping[str, Any]) -> Dict[str, Any]:
        mark_name = str(args.get("name", "")).strip()
        if not mark_name:
            raise ValueError("mark name must not be empty")
        note = args.get("note")
        with self._state_lock:
            if self._recording is None:
                raise PpkDaemonError("no active recording to mark")
            rel_s = max(0.0, time.monotonic() - self._recording["started_mono"])
            entry = {
                "name": mark_name,
                "note": str(note) if note is not None else None,
                "time_s": rel_s,
                "timestamp_utc": _utc_now(),
            }
            self._recording["marks"].append(entry)
        return entry

    def _op_stop(self, args: Mapping[str, Any]) -> Dict[str, Any]:
        with self._state_lock:
            rec = self._recording
            if rec is None:
                raise PpkDaemonError("no active recording to stop")
            name = rec["name"]
        save_dir = args.get("save_dir")
        formats = args.get("formats") or ("ppk2", "json", "csv")
        csv_period = float(args.get("csv_period", 0.001))
        include_logic = bool(args.get("include_logic", False))
        meta_kv = _validate_meta_kv(args.get("meta_kv"))
        # Validate export arguments BEFORE stopping or popping recording state.
        if save_dir:
            _validate_export_args(name, save_dir, formats, csv_period, include_logic)

        with self._state_lock:
            rec = self._recording
            if rec is None:
                raise PpkDaemonError("no active recording to stop")
            self._recording = None
        timer = rec.get("timer")
        if timer is not None:
            timer.cancel()
        spooler: _ChunkSpooler = rec["spooler"]
        marks = list(rec["marks"])
        elapsed_s = (
            float(rec["elapsed_s"])
            if rec.get("elapsed_s") is not None
            else max(0.0, time.monotonic() - rec["started_mono"])
        )
        succeeded = False
        try:
            # Stop sampling ONLY -- never toggle DUT power.
            if rec.get("auto_stopped"):
                if rec.get("auto_stop_error") is not None:
                    raise PpkDaemonError(
                        f"{rec['auto_stop_error']} "
                        f"(raw spool preserved at {spooler.spool_dir})"
                    ) from rec["auto_stop_error"]
                cap = rec["stopped_cap"]
            else:
                try:
                    cap = self.backend.stop_capture()
                except Exception as exc:
                    if getattr(exc, "link_lost", False):
                        with self._state_lock:
                            self._powered = None
                    raise PpkDaemonError(
                        f"{exc} (raw spool preserved at {spooler.spool_dir})"
                    ) from exc

            cal = (
                self.backend.current_calibration()
                if hasattr(self.backend, "current_calibration")
                else None
            )
            if cal is None:
                cal = protocol.Calibration(vdd_mv=int(self._voltage_mv or 3300))

            if spooler.total_bytes > 0:
                samples, logic, spool_info = spooler.finalize_and_decode(cal)
                rate = SAMPLE_RATE_HZ
                dropped = spool_info["dropped"]
                gap_count = int(spool_info.get("gap_count", 0))
            else:
                # Empty stream fallback: surface capture directly.
                samples = cap.samples
                logic = cap.logic
                rate = int(cap.sample_rate_hz)
                dropped = cap.dropped
                gap_count = 0
                spool_info = {
                    "chunk_count": 0,
                    "raw_bytes": 0,
                    "dropped": dropped,
                    "gap_count": 0,
                    "chunks": [],
                }

            summary = _summarize_array(
                samples,
                rate,
                voltage_mv=self._voltage_mv,
                name=name,
                elapsed_s=elapsed_s,
                dropped=dropped,
                gap_count_override=gap_count,
                logic=logic,
            )
            summary["session_id"] = self.session_id
            summary["started_at"] = rec["started_at"]
            summary["finished_at"] = _utc_now()
            summary["marks"] = marks
            summary["spool"] = spool_info
            summary["metadata"] = {
                "session_id": self.session_id,
                "port": self._port,
                "serial_number": self._serial_number,
                "calibrated": self._calibrated,
                "powered": self._powered,
                "voltage_mv": self._voltage_mv,
                "last_power_cmd": self._last_power_cmd,
                "last_power_cmd_at": self._last_power_cmd_at,
                "custom": meta_kv,
            }

            exported: Dict[str, str] = {}
            if save_dir:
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
            summary["exported"] = exported
            succeeded = True
            return summary
        except PpkDaemonError as exc:
            msg = str(exc)
            if spooler.spool_dir not in msg:
                raise PpkDaemonError(
                    f"{msg} (raw spool preserved at {spooler.spool_dir})"
                ) from exc
            raise
        except Exception as exc:
            raise PpkDaemonError(
                f"{exc} (raw spool preserved at {spooler.spool_dir})"
            ) from exc
        finally:
            if succeeded:
                spooler.cleanup()
            else:
                try:
                    spooler._drain()
                except Exception:  # noqa: BLE001 - preserve primary error and spool
                    pass

    def _op_close(self, args: Mapping[str, Any]) -> Dict[str, Any]:
        with self._state_lock:
            rec = self._recording
            self._recording = None
        if rec is not None:
            timer = rec.get("timer")
            if timer is not None:
                timer.cancel()
            if not rec.get("auto_stopped"):
                try:
                    self.backend.stop_capture()
                except Exception:  # noqa: BLE001 - best effort during close
                    pass
            rec["spooler"].cleanup()

        override = args.get("power_off")
        should_power_off = (
            bool(override) if override is not None else (self.on_exit == "power-off")
        )
        power_off_error: Optional[str] = None
        if should_power_off:
            try:
                self.backend.power_off()
                with self._state_lock:
                    self._powered = False
                    self._last_power_cmd = "off"
                    self._last_power_cmd_at = _utc_now()
            except Exception as exc:  # noqa: BLE001 - report honestly
                with self._state_lock:
                    self._powered = None
                power_off_error = str(exc)

        with self._state_lock:
            self._closed = True
        self.stopping.set()
        return {
            "closed": True,
            "session_id": self.session_id,
            "powered": self._powered,
            "power_off_requested": should_power_off,
            "power_off_error": power_off_error,
        }


class _LoopbackTcpServer(socketserver.ThreadingTCPServer):
    allow_reuse_address = False
    daemon_threads = True
    request_queue_size = MAX_TCP_CONNECTIONS

    def __init__(self, daemon: _PpkDaemon) -> None:
        self.ppk_daemon = daemon
        self._conn_sem = threading.BoundedSemaphore(MAX_TCP_CONNECTIONS)
        super().__init__(("127.0.0.1", 0), _RequestHandler)

    def process_request(self, request: Any, client_address: Any) -> None:
        if not self._conn_sem.acquire(blocking=False):
            try:
                request.settimeout(0.2)
                request.sendall(b'{"ok":false,"error":"too many connections","code":"busy"}\n')
            except OSError:
                pass
            self.shutdown_request(request)
            return
        try:
            super().process_request(request, client_address)
        except BaseException:
            self._conn_sem.release()
            raise

    def process_request_thread(self, request: Any, client_address: Any) -> None:
        try:
            super().process_request_thread(request, client_address)
        finally:
            self._conn_sem.release()


class _RequestHandler(socketserver.StreamRequestHandler):
    timeout = REQUEST_TIMEOUT_S

    def handle(self) -> None:
        try:
            raw = self.rfile.readline(MAX_REQUEST_BYTES + 1)
        except (socket.timeout, TimeoutError, OSError):
            return
        if not raw:
            return
        if len(raw) > MAX_REQUEST_BYTES:
            reply: Dict[str, Any] = {"ok": False, "error": "request too large"}
        else:
            try:
                req = json.loads(raw.decode("utf-8"))
                if not isinstance(req, dict):
                    raise ValueError("invalid request")
            except (UnicodeDecodeError, ValueError, RecursionError):
                reply = {"ok": False, "error": "invalid request"}
            else:
                token = req.pop("token", None)
                if not self.server.ppk_daemon.verify_token(token):  # type: ignore[attr-defined]
                    reply = {"ok": False, "error": "unauthorized", "code": "unauthorized"}
                else:
                    try:
                        op = req.pop("op", "")
                        if not isinstance(op, str) or not op:
                            raise ValueError("missing op")
                        res = self.server.ppk_daemon.handle(op, req)  # type: ignore[attr-defined]
                        reply = {"ok": True, **res}
                    except PpkDaemonBusyError as exc:
                        reply = {"ok": False, "error": str(exc), "code": "busy"}
                    except Exception as exc:  # noqa: BLE001 - serialize every error
                        reply = {"ok": False, "error": str(exc)}
        try:
            self.wfile.write((json.dumps(reply) + "\n").encode("utf-8"))
            self.wfile.flush()
        except OSError:
            pass


# -- client & subprocess launcher --------------------------------------------


class PpkDaemonClient:
    """Thin client talking to one running local PPK2 session daemon."""

    def __init__(self, record: Mapping[str, Any]) -> None:
        self.session_id = str(record["session_id"])
        host = str(record.get("host", "127.0.0.1"))
        if not _is_loopback_host(host):
            raise PpkDaemonError(
                f"refusing to connect to non-loopback session host {host!r}"
            )
        self.host = host
        self.tcp_port = int(record["tcp_port"])
        self._token = str(record["token"])
        self.pid = record.get("pid")

    def request(
        self,
        op: str,
        *,
        timeout: float = CLIENT_TIMEOUT_S,
        **args: Any,
    ) -> Dict[str, Any]:
        payload = {**args, "op": op, "token": self._token}
        encoded = (json.dumps(payload) + "\n").encode("utf-8")
        try:
            sock = socket.create_connection((self.host, self.tcp_port), timeout=5.0)
        except OSError as exc:
            raise PpkSessionLostError(
                f"cannot connect to PPK2 session {self.session_id!r}: {exc}; "
                "output power state is unknown"
            ) from exc
        try:
            sock.settimeout(timeout)
            sock.sendall(encoded)
            chunks: List[bytes] = []
            received = 0
            while True:
                buf = sock.recv(65536)
                if not buf:
                    break
                received += len(buf)
                if received > MAX_RESPONSE_BYTES:
                    raise PpkDaemonError("daemon response exceeded maximum size")
                chunks.append(buf)
                if b"\n" in buf:
                    break
        except OSError as exc:
            raise PpkSessionLostError(
                f"lost connection to PPK2 session {self.session_id!r}: {exc}; "
                "output power state is unknown"
            ) from exc
        finally:
            sock.close()
        line = b"".join(chunks).split(b"\n", 1)[0]
        if not line:
            raise PpkSessionLostError(
                f"PPK2 session {self.session_id!r} closed connection unexpectedly"
            )
        try:
            reply = json.loads(line.decode("utf-8"))
        except (UnicodeDecodeError, ValueError) as exc:
            raise PpkDaemonError(f"malformed daemon reply: {exc}") from exc
        if not isinstance(reply, dict):
            raise PpkDaemonError("malformed daemon reply: expected JSON object")
        if not reply.pop("ok", False):
            err = reply.get("error", "daemon request failed")
            code = reply.get("code")
            if code == "unauthorized":
                raise PpkDaemonAuthError(str(err))
            if code == "busy":
                raise PpkDaemonBusyError(str(err))
            raise PpkDaemonError(str(err))
        return reply


def spawn_daemon(
    *,
    port: str = "auto",
    voltage_mv: Optional[int] = None,
    power_on: bool = False,
    label: str = "default",
    origin: str = "explicit",
    on_exit: str = "power-off",
    idle_timeout_s: float = DEFAULT_IDLE_TIMEOUT_S,
    session_dir: Optional[str] = None,
) -> Dict[str, Any]:
    """Spawn a detached local daemon process and wait until it accepts IPC."""
    root = _ensure_safe_dir(session_dir or default_session_dir())
    session_id = f"ppk-{secrets.token_hex(4)}"
    log_path = os.path.join(root, f"{session_id}.log")
    tools_dir = os.path.dirname(
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    )
    spawn_nonce = secrets.token_hex(16)
    expected_digest = hashlib.sha256(spawn_nonce.encode("ascii")).hexdigest()
    cmd = [
        sys.executable,
        "-m",
        "lab.instruments.ppk2.daemon",
        f"--session-id={session_id}",
        f"--port={port}",
        f"--label={label}",
        f"--origin={origin}",
        f"--on-exit={on_exit}",
        f"--idle-timeout={float(idle_timeout_s)}",
        f"--session-dir={root}",
        "--expect-spawn-nonce",
    ]
    if voltage_mv is not None:
        cmd.append(f"--voltage={_strict_int(voltage_mv, 'voltage_mv')}")
    if power_on:
        cmd.append("--power-on")

    env = dict(os.environ)
    existing_pp = env.get("PYTHONPATH")
    env["PYTHONPATH"] = os.pathsep.join(
        [tools_dir] + ([existing_pp] if existing_pp else [])
    )

    kwargs: Dict[str, Any] = {
        "stdin": subprocess.PIPE,
        "stderr": subprocess.STDOUT,
        "env": env,
    }
    if os.name == "nt":
        kwargs["creationflags"] = (
            getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0x00000200)
            | getattr(subprocess, "CREATE_NO_WINDOW", 0x08000000)
        )
    else:
        kwargs["start_new_session"] = True

    log_fd = _open_no_redirect(
        log_path, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, mode=0o600
    )
    with os.fdopen(log_fd, "w", encoding="utf-8") as log_handle:
        proc = subprocess.Popen(cmd, stdout=log_handle, **kwargs)
    if proc.stdin is not None:
        try:
            proc.stdin.write(f"{spawn_nonce}\n".encode("ascii"))
            proc.stdin.flush()
        except (BrokenPipeError, OSError):
            pass
        finally:
            try:
                proc.stdin.close()
            except OSError:
                pass

    deadline = time.monotonic() + START_TIMEOUT_S
    sess_file = _session_path(session_id, root)
    while time.monotonic() < deadline:
        if os.path.isfile(sess_file):
            try:
                rec = load_session(session_id, root)
            except (FileNotFoundError, json.JSONDecodeError, PermissionError):
                rec = None
            if rec is not None:
                rec_digest = rec.get("spawn_digest")
                if not isinstance(rec_digest, str) or not hmac.compare_digest(
                    rec_digest.encode("utf-8"), expected_digest.encode("utf-8")
                ):
                    try:
                        proc.kill()
                    except OSError:
                        pass
                    raise PpkDaemonError("session record does not match spawned daemon")
                rec_pid = rec.get("pid")
                if os.name != "nt":
                    if rec_pid != proc.pid:
                        try:
                            proc.kill()
                        except OSError:
                            pass
                        raise PpkDaemonError(
                            "session record pid does not match spawned daemon"
                        )
                elif not isinstance(rec_pid, int) or isinstance(rec_pid, bool) or not _pid_alive(rec_pid):
                    raise PpkDaemonError("spawned daemon pid is not alive")
                client = PpkDaemonClient(rec)
                try:
                    return client.request("status", timeout=5.0)
                except (OSError, PpkSessionLostError):
                    pass
        if proc.poll() is not None:
            detail = ""
            try:
                log_fd = _open_no_redirect(log_path, os.O_RDONLY)
                with os.fdopen(log_fd, "r", encoding="utf-8") as handle:
                    lines = handle.read().strip().splitlines()
                detail = lines[-1] if lines else ""
            except (OSError, PpkDaemonError):
                pass
            raise PpkDaemonError(
                detail or f"PPK2 daemon exited with code {proc.returncode}"
            )
        time.sleep(_POLL_S)

    if os.path.isfile(sess_file):
        try:
            rec = load_session(session_id, root)
            rec_digest = rec.get("spawn_digest")
            if isinstance(rec_digest, str) and hmac.compare_digest(
                rec_digest.encode("utf-8"), expected_digest.encode("utf-8")
            ):
                closed_ok = False
                try:
                    PpkDaemonClient(rec).request("close", timeout=2.0)
                    closed_ok = True
                except (OSError, ValueError, PpkDaemonError):
                    pass
                rec_pid = rec.get("pid")
                if closed_ok or not (
                    isinstance(rec_pid, int)
                    and not isinstance(rec_pid, bool)
                    and _pid_alive(rec_pid)
                ):
                    remove_session(session_id, root)
        except (OSError, ValueError, PpkDaemonError):
            pass
    try:
        proc.kill()
    except OSError:
        pass
    raise PpkDaemonError(f"PPK2 daemon did not start within {START_TIMEOUT_S:g} s")


def _run_idle_watchdog(daemon: _PpkDaemon) -> None:
    while not daemon.stopping.wait(1.0):
        try:
            if daemon.close_if_idle():
                return
        except Exception:  # noqa: BLE001 - shutting down
            daemon.stopping.set()
            return


def serve_daemon(
    daemon: _PpkDaemon,
    *,
    session_dir: Optional[str] = None,
    write_session_file: bool = True,
    spawn_digest: Optional[str] = None,
) -> Dict[str, Any]:
    """Start loopback TCP server, optionally publish session JSON, run until stop."""
    root = _ensure_safe_dir(session_dir or daemon.session_dir)
    server = _LoopbackTcpServer(daemon)
    host, tcp_port = server.server_address
    record = {
        "version": SESSION_VERSION,
        "session_id": daemon.session_id,
        "label": daemon.label,
        "pid": os.getpid(),
        "host": str(host),
        "tcp_port": int(tcp_port),
        "token": daemon._token,
        "port": daemon._port,
        "serial_number": daemon._serial_number,
        "device_key": device_identity_key(
            str(daemon._port or "auto"), daemon._serial_number
        ),
        "origin": daemon.origin,
        "on_exit": daemon.on_exit,
        "idle_timeout_s": daemon.idle_timeout_s,
        "started_at": daemon.started_at,
    }
    if spawn_digest is not None:
        record["spawn_digest"] = spawn_digest
    if write_session_file:
        _atomic_write_json(_session_path(daemon.session_id, root), record)

    srv_thread = threading.Thread(
        target=server.serve_forever, name="ppk2-daemon-tcp", daemon=True
    )
    srv_thread.start()
    wd_thread = threading.Thread(
        target=_run_idle_watchdog,
        args=(daemon,),
        name="ppk2-daemon-idle",
        daemon=True,
    )
    wd_thread.start()
    try:
        daemon.stopping.wait()
    finally:
        server.shutdown()
        server.server_close()
        srv_thread.join(timeout=5.0)
        if write_session_file:
            remove_session(daemon.session_id, root)
    return record


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(prog="python -m lab.instruments.ppk2.daemon")
    parser.add_argument("--session-id", required=True)
    parser.add_argument("--port", default="auto")
    parser.add_argument("--voltage", type=int, default=None)
    parser.add_argument("--power-on", action="store_true")
    parser.add_argument("--label", default="default")
    parser.add_argument("--origin", choices=("explicit", "implicit"), default="explicit")
    parser.add_argument("--on-exit", choices=("power-off", "keep"), default="power-off")
    parser.add_argument("--idle-timeout", type=float, default=DEFAULT_IDLE_TIMEOUT_S)
    parser.add_argument("--session-dir", default=None)
    parser.add_argument("--expect-spawn-nonce", action="store_true")
    args = parser.parse_args(argv)

    from .backend import SerialPpk2Backend
    from .base import Ppk2Options

    spawn_digest: Optional[str] = None
    if args.expect_spawn_nonce:
        try:
            raw_nonce = sys.stdin.readline().strip()
            if not raw_nonce:
                print("error: missing spawn nonce on stdin", flush=True)
                return 1
            spawn_digest = hashlib.sha256(raw_nonce.encode("ascii")).hexdigest()
        except (OSError, UnicodeEncodeError) as exc:
            print(f"error: invalid spawn nonce: {exc}", flush=True)
            return 1

    try:
        root = _ensure_safe_dir(args.session_dir or default_session_dir())
        _session_path(args.session_id, root)
    except Exception as exc:  # noqa: BLE001 - reject invalid args before touching HW
        print(f"error: {exc}", flush=True)
        return 1

    options = Ppk2Options(
        port=args.port,
        voltage_mv=int(args.voltage) if args.voltage is not None else 3300,
    )
    backend = SerialPpk2Backend(options)
    pre_caps = backend.capabilities()
    dev_key = device_identity_key(
        str(pre_caps.get("port") or args.port), pre_caps.get("serial_number")
    )
    lock = DeviceLock(dev_key, root)
    lock.acquire()
    try:
        backend.open()
        try:
            open_caps = backend.capabilities()
            real_key = device_identity_key(
                str(open_caps.get("port") or args.port),
                open_caps.get("serial_number"),
            )
            extra_lock: Optional[DeviceLock] = None
            if real_key != dev_key:
                extra_lock = DeviceLock(real_key, root)
                extra_lock.acquire()
            try:
                if args.voltage is not None:
                    backend.set_voltage(int(args.voltage))
                if args.power_on:
                    backend.power_on()
                daemon = _PpkDaemon(
                    backend,
                    session_id=args.session_id,
                    token=secrets.token_hex(24),
                    label=args.label,
                    origin=args.origin,
                    on_exit=args.on_exit,
                    idle_timeout_s=args.idle_timeout,
                    session_dir=root,
                )
                if args.power_on:
                    daemon._powered = True
                    daemon._last_power_cmd = "on"
                    daemon._last_power_cmd_at = _utc_now()
                serve_daemon(
                    daemon,
                    session_dir=root,
                    write_session_file=True,
                    spawn_digest=spawn_digest,
                )
            finally:
                if extra_lock is not None:
                    extra_lock.release()
        finally:
            backend.close()
    except Exception as exc:  # noqa: BLE001 - written to daemon log for parent
        print(f"error: {exc}", flush=True)
        return 1
    finally:
        lock.release()
    return 0


__all__ = [
    "DEFAULT_CHUNK_FLUSH_BYTES",
    "DEFAULT_IDLE_TIMEOUT_S",
    "DEFAULT_MAX_RECORD_S",
    "DeviceLock",
    "MAX_MEASURE_S",
    "MAX_RECORD_S",
    "PpkDaemonAuthError",
    "PpkDaemonBusyError",
    "PpkDaemonClient",
    "PpkDaemonError",
    "PpkSessionLostError",
    "default_session_dir",
    "device_identity_key",
    "export_capture_bundle",
    "list_sessions",
    "load_session",
    "main",
    "remove_session",
    "resolve_session",
    "run_streaming_trigger",
    "serve_daemon",
    "spawn_daemon",
    "validate_capture_name",
]


if __name__ == "__main__":
    raise SystemExit(main())
