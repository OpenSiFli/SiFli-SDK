# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Shared chunked disk spooling, safe-path guards, and streaming statistics.

Both the persistent local CLI daemon (:mod:`lab.instruments.ppk2.daemon`) and
the Lab Agent service (:mod:`lab.instruments.ppk2.service`) stream raw 100 kHz
PPK2 frames to disk in bounded chunks and compute summary statistics without
retaining the full capture in memory.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import os
import queue
import shutil
import stat
import sys
import threading
import time
from typing import Any
from typing import Callable
from typing import Dict
from typing import Iterator
from typing import List
from typing import Optional
from typing import Sequence
from typing import Tuple
from typing import Type

from . import protocol
from .base import ALIGN_SAMPLES
from .base import MAX_SAMPLE_RATIO
from .base import MAX_TAIL_S
from .base import MIN_SAMPLE_RATIO
from .base import SAMPLE_BYTES
from .errors import Ppk2CaptureFailed

DEFAULT_CHUNK_FLUSH_BYTES = 256 * 1024
MAX_SPOOL_BYTES = 512 * 1024 * 1024
_SPOOL_QUEUE_MAX = 32

#: Exact percentile buffering cutoff (2M float32 samples = 8 MB, 20 s @ 100 kHz).
DEFAULT_EXACT_QUANTILE_LIMIT = 2_000_000
#: Signed log-histogram covering [-2 A, +2 A] with < 0.05% relative error for |x| >= 10 uA.
_HIST_BINS = 32_768
_HIST_MAX_UA = 2_000_000.0
_HIST_PHI_MAX = math.log1p(_HIST_MAX_UA)


class SpoolError(Ppk2CaptureFailed):
    """Host-side disk spooling or quota failure (the serial link is intact)."""

    def __init__(self, message: str, *, details: Optional[Dict[str, Any]] = None) -> None:
        super().__init__(message, details=details, link_lost=False)


# -- safe filesystem helpers -------------------------------------------------


def is_redirect(path: str, *, error_cls: Type[Exception] = SpoolError) -> bool:
    """Fail-closed symlink/reparse-point check (False only when missing)."""
    try:
        if os.path.islink(path):
            return True
        st = os.lstat(path)
    except FileNotFoundError:
        return False
    except OSError as exc:
        raise error_cls(f"cannot inspect path {path}: {exc}") from exc
    try:
        attrs = st.st_file_attributes
    except AttributeError:
        return False
    return bool(attrs & getattr(stat, "FILE_ATTRIBUTE_REPARSE_POINT", 0))


def is_macos_system_alias(cur: str) -> bool:
    return (
        sys.platform == "darwin"
        and cur in ("/tmp", "/var", "/etc")
        and os.path.realpath(cur) == "/private" + cur
    )


def check_no_redirect_chain(
    path: str,
    *,
    base: Optional[str] = None,
    check_ancestors: bool = True,
    error_cls: Type[Exception] = SpoolError,
    is_redirect_fn: Optional[Callable[[str], bool]] = None,
) -> None:
    """Reject symlinks/reparse points along ``path`` and all existing ancestors.

    Only macOS top-level system aliases (``/tmp``, ``/var``, ``/etc`` pointing
    to ``/private/*``) are exempted. When ``base`` is provided and
    ``check_ancestors`` is ``False``, checking starts at ``base`` itself and
    walks down to ``path`` without flagging symlinks above ``base``.
    """
    check_redir = is_redirect_fn or (lambda p: is_redirect(p, error_cls=error_cls))
    norm = os.path.normpath(os.path.abspath(path))
    if base is None:
        drive, tail = os.path.splitdrive(norm)
        cur = drive + os.sep if tail.startswith(os.sep) else (drive or os.curdir)
        if os.path.lexists(cur) and check_redir(cur) and not is_macos_system_alias(cur):
            raise error_cls(
                f"refusing to use redirected path (symlink/reparse point): {cur}"
            )
        for part in tail.split(os.sep):
            if not part or part == os.curdir:
                continue
            cur = os.path.join(cur, part)
            if not os.path.lexists(cur):
                break
            if check_redir(cur) and not is_macos_system_alias(cur):
                raise error_cls(
                    f"refusing to use redirected path (symlink/reparse point): {cur}"
                )
        return
    base_norm = os.path.normpath(os.path.abspath(base))
    if check_ancestors:
        check_no_redirect_chain(
            base_norm, base=None, error_cls=error_cls, is_redirect_fn=check_redir
        )
    elif os.path.lexists(base_norm) and check_redir(base_norm):
        raise error_cls(
            f"refusing to use redirected path (symlink/reparse point): {base_norm}"
        )
    try:
        rel = os.path.relpath(norm, base_norm)
    except ValueError:
        check_no_redirect_chain(
            norm, base=None, error_cls=error_cls, is_redirect_fn=check_redir
        )
        return
    if rel == ".":
        return
    if rel == ".." or rel.startswith(".." + os.sep):
        check_no_redirect_chain(
            norm, base=None, error_cls=error_cls, is_redirect_fn=check_redir
        )
        return
    cur = base_norm
    for part in rel.split(os.sep):
        if not part or part == os.curdir:
            continue
        cur = os.path.join(cur, part)
        if not os.path.lexists(cur):
            break
        if check_redir(cur):
            raise error_cls(
                f"refusing to use redirected path (symlink/reparse point): {cur}"
            )


def is_win_drive_extended(s: str) -> bool:
    return (
        s.startswith("\\\\?\\")
        and len(s) >= 7
        and s[4].isascii()
        and s[4].isalpha()
        and s[5] == ":"
        and s[6] == "\\"
    )


def reject_windows_unc_or_device(path: str) -> None:
    if os.name == "nt":
        raw = str(path).replace("/", "\\")
        if is_win_drive_extended(raw):
            return
        if raw.startswith("\\\\"):
            raise ValueError(f"UNC or device paths are not allowed: {path!r}")
        drive = os.path.splitdrive(os.path.abspath(path))[0]
        if drive.startswith("\\\\") and not is_win_drive_extended(drive):
            raise ValueError(f"UNC or device paths are not allowed: {path!r}")


def ensure_safe_dir(
    path: str,
    *,
    mode: int = 0o700,
    base: Optional[str] = None,
    check_ancestors: bool = True,
    error_cls: Type[Exception] = SpoolError,
    is_redirect_fn: Optional[Callable[[str], bool]] = None,
) -> str:
    reject_windows_unc_or_device(path)
    norm = os.path.normpath(os.path.abspath(path))
    check_no_redirect_chain(
        norm,
        base=base,
        check_ancestors=check_ancestors,
        error_cls=error_cls,
        is_redirect_fn=is_redirect_fn,
    )
    os.makedirs(norm, mode=mode, exist_ok=True)
    check_no_redirect_chain(
        norm,
        base=base,
        check_ancestors=check_ancestors,
        error_cls=error_cls,
        is_redirect_fn=is_redirect_fn,
    )
    if os.name != "nt" and mode == 0o700:
        st = os.lstat(norm)
        if st.st_uid != os.getuid():
            raise error_cls(
                f"private directory {norm} is not owned by current user"
            )
        if stat.S_IMODE(st.st_mode) & 0o077:
            try:
                os.chmod(norm, 0o700)
            except OSError as exc:
                raise error_cls(
                    f"cannot restrict permissions on {norm} to 0700: {exc}"
                ) from exc
    return norm


def open_no_redirect(
    path: str,
    flags: int,
    *,
    mode: int = 0o600,
    error_cls: Type[Exception] = SpoolError,
    is_redirect_fn: Optional[Callable[[str], bool]] = None,
) -> Any:
    """Open a file without following symlinks or reparse points."""
    check_redir = is_redirect_fn or (lambda p: is_redirect(p, error_cls=error_cls))
    if os.path.lexists(path) and check_redir(path):
        raise error_cls(f"refusing to open redirected file: {path}")
    nofollow = getattr(os, "O_NOFOLLOW", 0)
    return os.open(path, flags | nofollow, mode)


# -- chunked async disk spooling ---------------------------------------------


@dataclass(frozen=True)
class DecodedChunk:
    """One decoded spool chunk produced by :meth:`ChunkSpooler.iter_decoded_chunks`."""

    index: int
    samples_ua: Any
    logic: Any
    raw_bytes: int
    started_at: Optional[float]
    ended_at: float
    gap_count: int
    align_offset: int
    use_counter: bool


class ChunkSpooler:
    """Spool raw PPK2 bytes to disk chunks via a background writer thread."""

    def __init__(
        self,
        spool_root: str,
        spool_dir: str,
        *,
        flush_bytes: int = DEFAULT_CHUNK_FLUSH_BYTES,
        max_total_bytes: int = MAX_SPOOL_BYTES,
        queue_max: int = _SPOOL_QUEUE_MAX,
        base: Optional[str] = None,
        check_ancestors: bool = True,
    ) -> None:
        self._base = base
        self._check_ancestors = bool(check_ancestors)
        self.spool_root = ensure_safe_dir(
            spool_root,
            mode=0o700,
            base=base,
            check_ancestors=self._check_ancestors,
        )
        real_root = os.path.realpath(self.spool_root)
        norm_dir = os.path.normpath(os.path.abspath(spool_dir))
        real_dir = os.path.realpath(norm_dir)
        try:
            inside = (
                os.path.commonpath([real_root, real_dir]) == real_root
                and real_dir != real_root
            )
        except ValueError:
            inside = False
        if not inside:
            raise SpoolError(
                f"spool_dir {spool_dir!r} must be a strict subdirectory of {spool_root!r}"
            )
        self._real_root = real_root
        self.spool_dir = ensure_safe_dir(
            norm_dir,
            mode=0o700,
            base=self.spool_root,
            check_ancestors=self._check_ancestors,
        )
        self.flush_bytes = max(1, int(flush_bytes))
        self.max_total_bytes = max(1, int(max_total_bytes))
        self._lock = threading.Lock()
        self._buf = bytearray()
        self._buf_started_at: Optional[float] = None
        self._write_q: "queue.Queue[Optional[Tuple[int, bytes, Optional[float], float]]]" = (
            queue.Queue(maxsize=max(1, int(queue_max)))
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
                fd = open_no_redirect(
                    path,
                    os.O_WRONLY | os.O_CREAT | os.O_EXCL | getattr(os, "O_BINARY", 0),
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
                raise SpoolError(f"spool write failed: {self._write_error}")
            if self.total_bytes + len(data) > self.max_total_bytes:
                raise SpoolError(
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

    def drain(self) -> None:
        with self._lock:
            pending = self._take_buf_locked(time.monotonic())
        if pending is not None:
            self._write_q.put(pending, timeout=5.0)
        if self._writer.is_alive():
            self._write_q.put(None, timeout=5.0)
            self._writer.join(timeout=15.0)
            if self._writer.is_alive():
                raise SpoolError(
                    "spool writer thread did not finish within 15 s"
                )
        with self._lock:
            if self._write_error is not None:
                raise SpoolError(f"spool write failed: {self._write_error}")

    def _drain(self) -> None:
        self.drain()

    def _read_chunk(self, path: str) -> bytes:
        fd = open_no_redirect(path, os.O_RDONLY | getattr(os, "O_BINARY", 0))
        with os.fdopen(fd, "rb") as handle:
            return handle.read()

    def iter_decoded_chunks(
        self, calibration: protocol.Calibration
    ) -> Iterator[DecodedChunk]:
        """Flush tail chunk and yield decoded frames chunk by chunk (O(1) RAM)."""
        import numpy as np

        self.drain()
        with self._lock:
            chunk_records = sorted(self.chunks, key=lambda c: c["index"])

        if not chunk_records:
            return

        # Accumulate leading chunks until ALIGN_SAMPLES frames or EOF.
        probe_target = ALIGN_SAMPLES * SAMPLE_BYTES
        probe_buf = bytearray()
        leading: List[Tuple[Dict[str, Any], bytes]] = []
        rec_idx = 0
        while rec_idx < len(chunk_records) and len(probe_buf) < probe_target:
            rec = chunk_records[rec_idx]
            rec_idx += 1
            blob = self._read_chunk(rec["path"])
            leading.append((rec, blob))
            need = probe_target - len(probe_buf)
            probe_buf.extend(blob[:need])

        alignment = protocol.align(bytes(probe_buf))
        align_offset = int(alignment.offset)
        use_counter = bool(alignment.counter)

        smoother = protocol._Smoother()
        remainder = bytearray()
        prev_ctr: Optional[int] = None
        skip_remaining = align_offset

        def _decode_one(rec: Dict[str, Any], blob: bytes) -> DecodedChunk:
            nonlocal prev_ctr, skip_remaining
            if skip_remaining > 0:
                drop = min(skip_remaining, len(blob))
                cur_blob = blob[drop:]
                skip_remaining -= drop
            else:
                cur_blob = blob
            remainder.extend(cur_blob)
            usable = (len(remainder) // SAMPLE_BYTES) * SAMPLE_BYTES
            chunk_gaps = 0
            if usable > 0:
                frame_bytes = bytes(remainder[:usable])
                del remainder[:usable]
                words = np.frombuffer(frame_bytes, dtype="<u4")
                ranges, raw_ua = protocol._decode_chunk(words, calibration)
                cur_s = smoother.apply(raw_ua, ranges)
                cur_l = ((words >> 24) & 0xFF).astype(np.uint8)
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
            else:
                cur_s = np.zeros(0, dtype=np.float32)
                cur_l = np.zeros(0, dtype=np.uint8)
            return DecodedChunk(
                index=rec["index"],
                samples_ua=cur_s,
                logic=cur_l,
                raw_bytes=len(blob),
                started_at=rec["started_at"],
                ended_at=rec["ended_at"],
                gap_count=chunk_gaps,
                align_offset=align_offset,
                use_counter=use_counter,
            )

        for rec, blob in leading:
            yield _decode_one(rec, blob)
        leading.clear()
        while rec_idx < len(chunk_records):
            rec = chunk_records[rec_idx]
            rec_idx += 1
            blob = self._read_chunk(rec["path"])
            yield _decode_one(rec, blob)

    def finalize_and_decode(
        self, calibration: protocol.Calibration
    ) -> Tuple[Any, Any, Dict[str, Any]]:
        """Flush tail chunk, decode all chunks, and return arrays plus manifest."""
        import numpy as np

        samples_parts: List[Any] = []
        logic_parts: List[Any] = []
        manifest_out: List[Dict[str, Any]] = []
        total_gaps = 0
        total_raw = 0
        align_offset = 0
        use_counter = False
        had_chunk = False

        for chunk in self.iter_decoded_chunks(calibration):
            had_chunk = True
            align_offset = chunk.align_offset
            use_counter = chunk.use_counter
            total_raw += chunk.raw_bytes
            total_gaps += chunk.gap_count
            if chunk.samples_ua.size > 0:
                samples_parts.append(chunk.samples_ua)
                logic_parts.append(chunk.logic)
            manifest_out.append(
                {
                    "index": chunk.index,
                    "raw_bytes": chunk.raw_bytes,
                    "started_at": chunk.started_at,
                    "ended_at": chunk.ended_at,
                    "gap_count": chunk.gap_count,
                }
            )

        if not had_chunk:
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
            self.drain()
        except Exception:  # noqa: BLE001 - best effort drain on abort
            pass
        if self._writer.is_alive():
            return
        try:
            check_no_redirect_chain(
                self.spool_dir,
                base=self.spool_root if self._base is None else self._base,
                check_ancestors=self._check_ancestors,
            )
            real_root = os.path.realpath(self.spool_root)
            real_dir = os.path.realpath(self.spool_dir)
            if (
                real_root == self._real_root
                and os.path.commonpath([self._real_root, real_dir]) == self._real_root
                and real_dir != self._real_root
            ):
                shutil.rmtree(self.spool_dir)
        except (OSError, ValueError, SpoolError):
            pass


# -- shared streaming summary statistics -------------------------------------


def _phi_to_ua(phi: float) -> float:
    return math.copysign(math.expm1(abs(phi)), phi)


def _bin_values(values: Any, np: Any) -> Any:
    phi = np.sign(values) * np.log1p(np.abs(values))
    scaled = (phi + _HIST_PHI_MAX) * (_HIST_BINS / (2.0 * _HIST_PHI_MAX))
    idx = np.clip(scaled.astype(np.int64), 0, _HIST_BINS - 1)
    return np.bincount(idx, minlength=_HIST_BINS).astype(np.uint64, copy=False)


class StreamingStats:
    """Single-pass summary accumulator with hybrid exact/log-histogram quantiles.

    Buffers ``float32`` chunks up to ``exact_limit`` samples (default 2M = 8 MB)
    for bit-exact ``np.percentile``. Past that limit, it switches seamlessly to
    a 32,768-bin signed log histogram (~256 KB RAM, ``< 0.05%`` relative error
    for ``|x| >= 10 uA``) and releases the buffered samples immediately.
    """

    def __init__(
        self,
        sample_rate_hz: int,
        *,
        exact_limit: int = DEFAULT_EXACT_QUANTILE_LIMIT,
    ) -> None:
        self.sample_rate_hz = int(sample_rate_hz)
        self.exact_limit = max(0, int(exact_limit))
        self.count = 0
        self._sum_x = 0.0
        self._sum_x2 = 0.0
        self._min_ua: Optional[float] = None
        self._max_ua: Optional[float] = None
        self._exact_parts: Optional[List[Any]] = [] if self.exact_limit > 0 else None
        self._hist: Optional[Any] = None

    def _switch_to_histogram(self, np: Any) -> None:
        if self._hist is None:
            self._hist = np.zeros(_HIST_BINS, dtype=np.uint64)
        if self._exact_parts:
            for part in self._exact_parts:
                self._hist += _bin_values(part.astype(np.float64, copy=False), np)
        self._exact_parts = None

    def update(self, samples_ua: Any) -> None:
        import numpy as np

        raw = np.asarray(samples_ua)
        if raw.size == 0:
            return
        keep_f32 = raw.dtype == np.float32
        vals = raw if raw.dtype == np.float64 else raw.astype(np.float64)
        if not np.isfinite(vals).all():
            raise ValueError("non-finite sample values")
        self.count += int(vals.size)
        self._sum_x += float(vals.sum())
        with np.errstate(over="ignore"):
            sq_sum = float(np.sum(vals * vals))
        if not math.isfinite(sq_sum):
            sq_sum = float("inf")
        self._sum_x2 += sq_sum
        cur_min = float(vals.min())
        cur_max = float(vals.max())
        self._min_ua = cur_min if self._min_ua is None else min(self._min_ua, cur_min)
        self._max_ua = cur_max if self._max_ua is None else max(self._max_ua, cur_max)

        if self._exact_parts is not None and self.count <= self.exact_limit:
            self._exact_parts.append(raw.copy() if keep_f32 else vals.copy())
        else:
            if self._exact_parts is not None:
                self._switch_to_histogram(np)
            if self._hist is None:
                self._hist = np.zeros(_HIST_BINS, dtype=np.uint64)
            self._hist += _bin_values(vals, np)

    def _histogram_percentile(self, q: float, np: Any) -> float:
        assert self._hist is not None
        assert self._min_ua is not None and self._max_ua is not None
        if self.count == 1 or self._min_ua == self._max_ua:
            return self._min_ua
        target = (float(q) / 100.0) * float(self.count - 1)
        cdf = np.cumsum(self._hist, dtype=np.uint64)
        bin_w = (2.0 * _HIST_PHI_MAX) / float(_HIST_BINS)

        def _val_at_rank(rank: int) -> float:
            idx = int(np.searchsorted(cdf, rank, side="right"))
            idx = min(max(idx, 0), _HIST_BINS - 1)
            phi_mid = -_HIST_PHI_MAX + (idx + 0.5) * bin_w
            return min(max(_phi_to_ua(phi_mid), self._min_ua), self._max_ua)

        lo_r = int(math.floor(target))
        hi_r = int(math.ceil(target))
        lo_v = _val_at_rank(lo_r)
        if hi_r == lo_r:
            return lo_v
        hi_v = _val_at_rank(hi_r)
        return lo_v + (hi_v - lo_v) * (target - float(lo_r))

    def finalize(
        self,
        *,
        percentiles: Sequence[float] = (50, 95, 99),
        voltage_mv: Optional[int] = None,
        elapsed_s: Optional[float] = None,
        check_ratio: bool = False,
    ) -> Dict[str, Any]:
        import numpy as np

        count = self.count
        rate = self.sample_rate_hz
        if count <= 0:
            raise ValueError("zero samples")
        for q in percentiles:
            if isinstance(q, bool) or not math.isfinite(float(q)) or not 0.0 <= float(q) <= 100.0:
                raise ValueError(f"percentile must be finite in [0, 100], got {q!r}")
        expected: Optional[int] = None
        if elapsed_s is not None and math.isfinite(float(elapsed_s)):
            elapsed_val = max(0.0, float(elapsed_s))
            try:
                expected = int(round(elapsed_val * rate))
            except OverflowError as exc:
                raise ValueError(f"elapsed_s out of range: {elapsed_s!r}") from exc
            if check_ratio and expected > 0 and not (
                MIN_SAMPLE_RATIO * expected
                <= count
                <= MAX_SAMPLE_RATIO * expected + MAX_TAIL_S * rate
            ):
                raise ValueError(
                    f"ratio mismatch: {count} samples in {elapsed_val:.2f} s, "
                    f"expected about {expected}"
                )
        else:
            elapsed_val = count / float(rate) if rate > 0 else 0.0

        assert self._min_ua is not None and self._max_ua is not None
        mean_ua = self._sum_x / float(count)
        rms_ua = math.sqrt(max(0.0, self._sum_x2 / float(count)))
        duration_s = count / float(rate) if rate > 0 else 0.0
        charge_uc = self._sum_x / float(rate) if rate > 0 else 0.0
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

        if self._exact_parts is not None:
            combined = (
                self._exact_parts[0]
                if len(self._exact_parts) == 1
                else np.concatenate(self._exact_parts)
            )
            q_vals = [float(v) for v in np.percentile(combined.astype(np.float64, copy=False), list(percentiles))]
            quantile_mode = "exact"
        else:
            q_vals = [self._histogram_percentile(q, np) for q in percentiles]
            quantile_mode = "streaming_histogram"

        pct_map = {float(q): v for q, v in zip(percentiles, q_vals)}
        return {
            "sample_rate_hz": rate,
            "samples": count,
            "expected_samples": expected,
            "elapsed_s": elapsed_val,
            "duration_s": duration_s,
            "mean_ua": mean_ua,
            "min_ua": self._min_ua,
            "max_ua": self._max_ua,
            "rms_ua": rms_ua,
            "charge_uc": charge_uc,
            "charge_uah": charge_uah,
            "energy_uj": energy_uj,
            "energy_uwh": energy_uwh,
            "percentiles": pct_map,
            "quantile_mode": quantile_mode,
        }


def summarize_samples_core(
    samples_ua: Any,
    sample_rate_hz: int,
    *,
    voltage_mv: Optional[int] = None,
    elapsed_s: Optional[float] = None,
    check_ratio: bool = False,
    percentiles: Sequence[float] = (50, 95, 99),
    exact_limit: int = DEFAULT_EXACT_QUANTILE_LIMIT,
) -> Dict[str, Any]:
    """Compute core summary metrics using :class:`StreamingStats`."""
    import numpy as np

    stats = StreamingStats(sample_rate_hz, exact_limit=exact_limit)
    raw = np.asarray(samples_ua)
    chunk_len = 250_000
    if raw.ndim == 1 and raw.size > chunk_len:
        for pos in range(0, raw.size, chunk_len):
            stats.update(raw[pos : pos + chunk_len])
    else:
        stats.update(raw)
    return stats.finalize(
        percentiles=percentiles,
        voltage_mv=voltage_mv,
        elapsed_s=elapsed_s,
        check_ratio=check_ratio,
    )


__all__ = [
    "ChunkSpooler",
    "DEFAULT_CHUNK_FLUSH_BYTES",
    "DEFAULT_EXACT_QUANTILE_LIMIT",
    "DecodedChunk",
    "MAX_SPOOL_BYTES",
    "SpoolError",
    "StreamingStats",
    "check_no_redirect_chain",
    "ensure_safe_dir",
    "is_macos_system_alias",
    "is_redirect",
    "is_win_drive_extended",
    "open_no_redirect",
    "reject_windows_unc_or_device",
    "summarize_samples_core",
]
