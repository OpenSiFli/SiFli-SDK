# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Read and write ``.ppk2`` session files for Nordic's Power Profiler app.

A ``.ppk2`` file is a ZIP of three members:

- ``session.raw``: one six-byte frame per sample -- the current in uA as a
  little-endian float32, then a big-endian uint16 holding the eight digital
  channels as bit pairs (``01`` low, ``10`` high, D0 in the lowest pair);
- ``minimap.raw``: the min/max envelope of the trace in at most 10,000 points,
  current in nA and time in us;
- ``metadata.json``: the sample rate and the format version, 2.

The layout is Nordic's, not this SDK's. A name ending in ``.ppk2`` opens in the
app's chart, so a capture made by a suite can be inspected there.

:func:`save_ppk2` writes a capture a suite already pulled from the Lab Agent;
when it has the digital channels, they go into the frames beside the current,
and without them all eight are written low.
:func:`convert_csv_to_ppk2` rewrites the ``time_s,current_ua`` CSV that
:meth:`lab.instruments.ppk2.client.Measurement.save_csv` wrote; a CSV with ``D0``..``D7``
columns carries its levels into the session. That series is a 1 ms mean, so the
session becomes a 1 kS/s capture, not the full-rate waveform.
:func:`load_ppk2`, :func:`load_raw`, and :func:`load_csv` return a
:class:`LoadedTrace` for offline analysis and plotting without touching hardware.

Nothing here imports numpy at module scope: writers work with any sequence of
floats, and readers import numpy lazily so the module stays importable and
testable on a runner without it.
"""

from __future__ import annotations

import csv
from dataclasses import dataclass
import json
import math
import os
import struct
import sys
import tempfile
import zipfile
import zlib
from itertools import chain
from typing import Any
from typing import Dict
from typing import Iterator
from typing import List
from typing import Optional
from typing import Sequence
from typing import Tuple

#: Sample rates the app can replay.
PPK2_SAMPLE_RATES = (1, 10, 100, 1_000, 10_000, 100_000)

#: The app's overview strip holds at most this many min/max points.
PPK2_MINIMAP_POINTS = 10_000

#: The app floors its overview here, for a logarithmic axis.
_MINIMAP_FLOOR_NA = 200.0

#: A reading below this is written as zero, which is how the app reads it.
_MIN_SAMPLE_UA = 0.2

#: A lost sample is recorded as this current, the app's own convention.
LOST_SAMPLE_UA = 0.2

_FORMAT_VERSION = 2
_FRAME_SIZE = 6
_FRAME = struct.Struct("<fH")
#: Rows read ahead to find the sample period: enough to hold two neighbouring
#: samples even where some were lost.
_ROWS_FOR_RATE = 64
#: Frames buffered before one write to the scratch file.
_CHUNK_FRAMES = 16_384
#: A gap longer than this between CSV rows is a damaged time axis, not a loss.
_MAX_GAP_S = 1.0
#: Maximum missing slots materialized as NaN when reading a gapped CSV trace.
_MAX_CSV_GAP_SLOTS = 10_000_000
#: Supported raw binary dtype aliases mapped to explicit endianness.
_RAW_DTYPES = {
    "f32": "<f4",
    "float32": "<f4",
    "<f4": "<f4",
    ">f4": ">f4",
    "f64": "<f8",
    "float64": "<f8",
    "<f8": "<f8",
    ">f8": ">f8",
}
#: Raw sample current unit multipliers to microamps (uA).
_UNIT_SCALE_UA = {
    "na": 1e-3,
    "ua": 1.0,
    "ma": 1e3,
    "a": 1e6,
}
#: PPK2 hardware full sample rate, used to distinguish binned traces.
_FULL_SAMPLE_RATE_HZ = 100_000


@dataclass(frozen=True)
class LoadedTrace:
    """Offline trace returned by :func:`load_ppk2`, :func:`load_raw`, or :func:`load_csv`."""

    samples_ua: Any
    sample_rate_hz: int
    logic: Optional[Any]
    source_format: str
    source_path: str
    is_binned: bool = False
    bin_period_s: Optional[float] = None
    gaps: Tuple[Tuple[float, float], ...] = ()
    provenance_notes: Tuple[str, ...] = ()

    @property
    def duration_s(self) -> float:
        """Total trace duration in seconds, including any NaN gap slots."""
        rate = int(self.sample_rate_hz)
        if rate <= 0:
            return 0.0
        return len(self.samples_ua) / float(rate)


def _bit_pairs(logic: int) -> int:
    """Spread eight logic bits over sixteen: ``01`` low, ``10`` high."""
    return sum(
        1 << (2 * channel + ((logic >> channel) & 1))
        for channel in range(8)
    )


# The pairs are big-endian on disk while ``_FRAME`` packs little-endian, so
# the table stores each value byte-swapped for that pack.
_PAIR_TABLE = tuple(
    int.from_bytes(_bit_pairs(bits).to_bytes(2, "big"), "little")
    for bits in range(256)
)


class _Minimap:
    """Min/max envelope that halves its resolution whenever it fills up.

    It keeps the same books as the app's own overview buffer, so a session
    file written here draws the same strip the app would have drawn for the
    same samples.
    """

    def __init__(self) -> None:
        self._low: List[List[float]] = []  # [time in us, current in nA]
        self._high: List[List[float]] = []
        self._per_point = 1  # samples folded into each point
        self._in_last = 0  # samples in the newest point so far

    def add(self, current_ua: float, t_us: float) -> None:
        if self._in_last == 0:
            self._low.append([t_us, sys.float_info.max])
            self._high.append([t_us, -sys.float_info.max])
        low, high = self._low[-1], self._high[-1]

        self._in_last += 1
        weight = 1.0 / self._in_last
        low[0] = high[0] = t_us * weight + low[0] * (1.0 - weight)

        na = current_ua * 1000.0
        if na < _MINIMAP_FLOOR_NA:
            na = _MINIMAP_FLOOR_NA
        if not math.isnan(na):  # a lost sample has no value to fold in
            low[1] = min(low[1], na)
            high[1] = max(high[1], na)

        if self._in_last == self._per_point:
            self._in_last = 0
            if len(self._low) == PPK2_MINIMAP_POINTS:
                self._fold()

    def _fold(self) -> None:
        """Merge neighbouring points pairwise."""
        self._per_point *= 2
        self._low = [
            [(a[0] + b[0]) / 2, min(a[1], b[1])]
            for a, b in zip(self._low[::2], self._low[1::2])
        ]
        self._high = [
            [(a[0] + b[0]) / 2, max(a[1], b[1])]
            for a, b in zip(self._high[::2], self._high[1::2])
        ]

    def to_json(self) -> Dict[str, Any]:
        return {
            "lastElementFoldCount": self._in_last,
            "data": {
                "length": len(self._low),
                "min": [{"x": x, "y": y} for x, y in self._low],
                "max": [{"x": x, "y": y} for x, y in self._high],
            },
            "maxNumberOfElements": PPK2_MINIMAP_POINTS,
            "numberOfTimesToFold": self._per_point,
        }


class _SessionWriter:
    """Collect frames in a scratch file, then zip them into place.

    The frames go to a scratch file first because the ZIP member needs its
    size up front and a 30 s capture is 18 MB; the finished archive replaces
    any earlier file of the same name in one step, so a failure leaves the
    earlier one intact.
    """

    def __init__(self, path: str, sample_rate_hz: int) -> None:
        self.path = path
        self.rate = sample_rate_hz
        self.count = 0
        self._minimap = _Minimap()
        self._chunk = bytearray(_CHUNK_FRAMES * _FRAME_SIZE)
        self._chunk_used = 0
        self._closed = False

        parent = os.path.dirname(os.path.abspath(path)) or "."
        handle, self._frames_path = tempfile.mkstemp(
            prefix=".ppk2-", suffix=".frames", dir=parent
        )
        os.close(handle)
        self._raw = open(self._frames_path, "wb")

    def add(self, current_ua: float, logic: int = 0) -> None:
        """Append one sample; a reading below 0.2 uA is stored as zero."""
        current = float(current_ua)
        if current < _MIN_SAMPLE_UA:
            current = 0.0
        _FRAME.pack_into(
            self._chunk,
            self._chunk_used * _FRAME_SIZE,
            current,
            _PAIR_TABLE[logic & 0xFF],
        )
        self._chunk_used += 1
        self._minimap.add(current, self.count * 1e6 / self.rate)
        self.count += 1
        if self._chunk_used == _CHUNK_FRAMES:
            self._flush()

    def close(self) -> None:
        """Zip the three members, move the archive into place, drop scratch."""
        if self._closed:
            return
        self._closed = True
        parent = os.path.dirname(os.path.abspath(self.path)) or "."
        try:
            self._flush()
            self._raw.close()
            if self.count == 0:
                return
            metadata = {
                "metadata": {"samplesPerSecond": self.rate},
                "formatVersion": _FORMAT_VERSION,
            }
            handle, partial = tempfile.mkstemp(
                prefix=".ppk2-", suffix=".part", dir=parent
            )
            os.close(handle)
            try:
                with zipfile.ZipFile(
                    partial, "w", zipfile.ZIP_DEFLATED, compresslevel=6
                ) as archive:
                    archive.write(self._frames_path, "session.raw")
                    archive.writestr(
                        "minimap.raw", json.dumps(self._minimap.to_json())
                    )
                    archive.writestr("metadata.json", json.dumps(metadata))
                os.replace(partial, self.path)
            except BaseException:
                _remove(partial)
                raise
        finally:
            # Closing again is harmless; doing it here is what lets the scratch
            # file be removed when the write above is what failed.
            try:
                self._raw.close()
            except OSError:
                pass
            _remove(self._frames_path)

    def discard(self) -> None:
        """Give up without writing an archive."""
        if self._closed:
            return
        self._closed = True
        try:
            self._raw.close()
        except OSError:
            pass
        _remove(self._frames_path)

    def _flush(self) -> None:
        if self._chunk_used:
            self._raw.write(bytes(self._chunk[: self._chunk_used * _FRAME_SIZE]))
            self._chunk_used = 0


def save_ppk2(
    path: str,
    samples: Sequence[float],
    sample_rate_hz: int,
    *,
    logic: Optional[Sequence[int]] = None,
) -> None:
    """Write ``samples`` (uA) as a session file the Power Profiler app opens.

    ``logic`` is the per-sample digital-channel byte, bit n being channel Dn;
    ``None`` writes all eight channels low. An empty capture writes no file
    and leaves an earlier one of the same name alone. An unsupported sample
    rate raises ``ValueError``, because the app cannot replay it and a ``.ppk2``
    has no timestamps to correct it with.
    """
    rate = _checked_rate(sample_rate_hz)
    count = len(samples)
    if logic is not None and len(logic) != count:
        raise ValueError(
            f"{count} samples but {len(logic)} logic values: both are needed "
            "for every sample"
        )
    if count == 0:
        return

    writer = _SessionWriter(path, rate)
    try:
        if logic is None:
            for value in samples:
                writer.add(value)
        else:
            for value, channels in zip(samples, logic):
                writer.add(value, _checked_logic(channels))
        writer.close()
    except BaseException:
        writer.discard()
        raise


def convert_csv_to_ppk2(src: str, dst: str) -> Tuple[int, int]:
    """Rewrite the SDK's ``time_s,current_ua`` CSV as a session file.

    The sample rate is the smallest step between the first timestamps; the CSV
    that :meth:`lab.instruments.ppk2.client.Measurement.save_csv` writes is a 1 ms mean, so
    this is normally a 1 kS/s capture. A ``.ppk2`` has no timestamps, so a
    missing row is filled with one frame of :data:`LOST_SAMPLE_UA` to keep the
    rest of the trace where it was in time.

    A CSV written with ``include_logic`` carries ``D0``..``D7``; those levels
    go into the session's digital channels. Without them every channel is low.

    Returns ``(samples, sample_rate_hz)``. A file with no samples, a rate the
    app cannot replay, a time axis that goes back or jumps by more than a
    second, or a malformed row raises ``ValueError``; on any error nothing is
    written and an earlier ``dst`` is kept.
    """
    with open(src, "r", encoding="utf-8", newline="") as handle:
        reader = csv.reader(handle)
        header = next(reader, None)
        if header is None:
            raise ValueError(f"{src}: the file is empty")
        columns = [name.strip() for name in header]
        try:
            i_time = columns.index("time_s")
            i_current = columns.index("current_ua")
        except ValueError:
            raise ValueError(
                f"{src}: needs the time_s and current_ua columns"
            ) from None
        logic_columns = _logic_columns(columns, src)

        rows = _non_empty_rows(reader)
        head: List[Tuple[List[str], int]] = []
        for row in rows:
            head.append(row)
            if len(head) == _ROWS_FOR_RATE:
                break
        if not head:
            raise ValueError(f"{src}: no samples")
        times = [
            _fields(src, row, line, i_time, i_current)[0]
            for row, line in head
        ]
        if len(times) < 2:
            raise ValueError(
                f"{src}: needs at least two samples to infer the sample rate"
            )
        steps = [b - a for a, b in zip(times, times[1:]) if b > a]
        if not steps:
            raise ValueError(f"{src}: the timestamps do not advance")
        step = min(steps)
        try:
            rate = _checked_rate(round(1.0 / step))
        except ValueError:
            raise ValueError(
                f"{src}: {step:g} s between samples is not a rate the app "
                f"supports ({_rate_list()})"
            ) from None
        # CSV timestamps carry 1 us precision (:.6f). Allow that rounding
        # jitter plus a small relative slack, but refuse unsupported periods
        # such as 0.105 s whose rounded reciprocal hits a supported rate.
        tol = max(1e-2, 2e-6 * rate)
        if abs(step * rate - 1.0) > tol:
            raise ValueError(
                f"{src}: {step:g} s between samples is not a rate the app "
                f"supports ({_rate_list()})"
            )
        origin = times[0]

        writer = _SessionWriter(dst, rate)
        try:
            for row, line in chain(head, rows):
                timestamp, current = _fields(
                    src, row, line, i_time, i_current
                )
                logic = _row_logic(src, row, line, logic_columns)
                exact = (timestamp - origin) * rate
                slot = round(exact)
                if slot < writer.count:
                    raise ValueError(
                        f"{src}: the timestamps do not advance by a full "
                        f"sample at line {line}"
                    )
                if abs(exact - slot) > tol:
                    raise ValueError(
                        f"{src}: timestamp {timestamp:g} s at line {line} "
                        f"does not fall on the {rate} Hz grid"
                    )
                if slot - writer.count > rate * _MAX_GAP_S:
                    raise ValueError(
                        f"{src}: the timestamps jump by over "
                        f"{_MAX_GAP_S:g} s at line {line}"
                    )
                # A filled row has no reading of its own; its channels stay
                # low, the same convention that keeps the level of a lost
                # sample.
                while writer.count < slot:
                    writer.add(LOST_SAMPLE_UA)
                writer.add(current, logic)
            writer.close()
        except BaseException:
            writer.discard()
            raise
    return writer.count, rate


def load_ppk2(path: str) -> LoadedTrace:
    """Load a Nordic Power Profiler ``.ppk2`` session archive for offline analysis.

    Validates ``formatVersion == 2``, the sample rate, and 6-byte frame alignment
    in ``session.raw``. When all digital channel pairs are ``00``, ``logic`` is
    returned as ``None`` because ``00`` denotes absent channel readings rather
    than low levels (``01``).
    """
    import numpy as np

    try:
        archive = zipfile.ZipFile(path, "r")
    except zipfile.BadZipFile as exc:
        raise ValueError(f"{path}: invalid .ppk2 ZIP archive: {exc}") from exc
    with archive:
        names = set(archive.namelist())
        for member in ("metadata.json", "session.raw"):
            if member not in names:
                raise ValueError(f"{path}: missing {member} in .ppk2 archive")
        try:
            metadata_raw = archive.read("metadata.json")
            raw = archive.read("session.raw")
        except (zipfile.BadZipFile, zlib.error, EOFError, RuntimeError) as exc:
            raise ValueError(f"{path}: invalid .ppk2 ZIP archive: {exc}") from exc
        try:
            metadata_doc = json.loads(metadata_raw.decode("utf-8"))
        except (UnicodeDecodeError, ValueError) as exc:
            raise ValueError(f"{path}: invalid metadata.json: {exc}") from exc
        if not isinstance(metadata_doc, dict):
            raise ValueError(f"{path}: metadata.json must be a JSON object")
        version = metadata_doc.get("formatVersion")
        if isinstance(version, bool) or version != _FORMAT_VERSION:
            raise ValueError(
                f"{path}: unsupported .ppk2 formatVersion {version!r} "
                f"(expected {_FORMAT_VERSION})"
            )
        meta = metadata_doc.get("metadata")
        if not isinstance(meta, dict):
            raise ValueError(f"{path}: metadata.json missing 'metadata' object")
        rate = _checked_rate(meta.get("samplesPerSecond"))

        if not raw:
            raise ValueError(f"{path}: session.raw is empty")
        if len(raw) % _FRAME_SIZE != 0:
            raise ValueError(
                f"{path}: session.raw length {len(raw)} is not a multiple of "
                f"{_FRAME_SIZE} bytes"
            )

    frame_dtype = np.dtype([("current", "<f4"), ("pairs", ">u2")])
    frames = np.frombuffer(raw, dtype=frame_dtype)
    samples = frames["current"].astype(np.float32, copy=True)
    pairs = frames["pairs"]

    if bool(np.all(pairs == 0)):
        logic: Optional[Any] = None
    else:
        logic = np.zeros(pairs.size, dtype=np.uint8)
        for channel in range(8):
            high = ((pairs >> (2 * channel)) & 0x3) == 0b10
            logic |= high.astype(np.uint8) << channel

    is_binned = rate < _FULL_SAMPLE_RATE_HZ
    bin_period_s = (1.0 / float(rate)) if is_binned else None
    notes = ["Nordic .ppk2 format floors samples below 0.2 uA to 0.0 uA"]
    if is_binned:
        notes.append(
            f"Sample rate is {rate} Hz ({bin_period_s * 1000.0:g} ms per sample), "
            f"lower than {_FULL_SAMPLE_RATE_HZ} Hz full-rate capture"
        )
    return LoadedTrace(
        samples_ua=samples,
        sample_rate_hz=rate,
        logic=logic,
        source_format="ppk2",
        source_path=path,
        is_binned=is_binned,
        bin_period_s=bin_period_s,
        gaps=(),
        provenance_notes=tuple(notes),
    )


def load_raw(
    path: str,
    *,
    sample_rate_hz: int,
    dtype: str = "<f4",
    unit: str = "ua",
) -> LoadedTrace:
    """Load a raw binary current trace into microamps (``float32``)."""
    import numpy as np

    if isinstance(sample_rate_hz, bool) or not isinstance(sample_rate_hz, int):
        raise ValueError(
            f"sample_rate_hz must be a positive integer, got {sample_rate_hz!r}"
        )
    if sample_rate_hz <= 0:
        raise ValueError(
            f"sample_rate_hz must be positive, got {sample_rate_hz}"
        )
    dtype_key = str(dtype).strip().lower()
    if dtype_key not in _RAW_DTYPES:
        supported = ", ".join(sorted(_RAW_DTYPES))
        raise ValueError(
            f"unsupported raw dtype {dtype!r} (expected one of: {supported})"
        )
    unit_key = str(unit).strip().lower()
    if unit_key not in _UNIT_SCALE_UA:
        supported = ", ".join(sorted(_UNIT_SCALE_UA))
        raise ValueError(
            f"unsupported current unit {unit!r} (expected one of: {supported})"
        )

    dt = np.dtype(_RAW_DTYPES[dtype_key])
    with open(path, "rb") as handle:
        data = handle.read()
    if not data:
        raise ValueError(f"{path}: raw file is empty")
    if len(data) % dt.itemsize != 0:
        raise ValueError(
            f"{path}: file size {len(data)} is not a multiple of "
            f"{dt.itemsize} bytes for dtype {dtype!r}"
        )

    if unit_key == "ua":
        samples = np.frombuffer(data, dtype=dt).astype(np.float32, copy=True)
    else:
        values = np.frombuffer(data, dtype=dt).astype(np.float64, copy=False)
        samples = (values * _UNIT_SCALE_UA[unit_key]).astype(np.float32)
    is_binned = sample_rate_hz < _FULL_SAMPLE_RATE_HZ
    bin_period_s = (1.0 / float(sample_rate_hz)) if is_binned else None
    notes: List[str] = []
    if unit_key != "ua":
        notes.append(f"Converted raw samples from {unit_key} to uA")
    if is_binned:
        notes.append(
            f"Sample rate is {sample_rate_hz} Hz ({bin_period_s * 1000.0:g} ms per sample), "
            f"lower than {_FULL_SAMPLE_RATE_HZ} Hz full-rate capture"
        )
    return LoadedTrace(
        samples_ua=samples,
        sample_rate_hz=sample_rate_hz,
        logic=None,
        source_format="raw",
        source_path=path,
        is_binned=is_binned,
        bin_period_s=bin_period_s,
        gaps=(),
        provenance_notes=tuple(notes),
    )


def load_csv(path: str) -> LoadedTrace:
    """Load a ``time_s,current_ua[,D0..D7]`` CSV trace, preserving time gaps as NaN.

    When digital columns ``D0..D7`` are present, missing gap slots hold ``0`` in
    ``logic`` because ``uint8`` has no NaN; callers should mask edges with
    ``gaps`` or ``np.isnan(samples_ua)``.
    """
    import numpy as np

    with open(path, "r", encoding="utf-8", newline="") as handle:
        reader = csv.reader(handle)
        header = next(reader, None)
        if header is None:
            raise ValueError(f"{path}: the file is empty")
        columns = [name.strip() for name in header]
        try:
            i_time = columns.index("time_s")
            i_current = columns.index("current_ua")
        except ValueError:
            raise ValueError(
                f"{path}: needs the time_s and current_ua columns"
            ) from None
        logic_columns = _logic_columns(columns, path)

        rows = _non_empty_rows(reader)
        head: List[Tuple[List[str], int]] = []
        for row in rows:
            head.append(row)
            if len(head) == _ROWS_FOR_RATE:
                break
        if not head:
            raise ValueError(f"{path}: no samples")
        times = [
            _fields(path, row, line, i_time, i_current)[0]
            for row, line in head
        ]
        if len(times) < 2:
            raise ValueError(
                f"{path}: needs at least two samples to infer the sample rate"
            )
        steps = [b - a for a, b in zip(times, times[1:]) if b > a]
        if not steps:
            raise ValueError(f"{path}: the timestamps do not advance")
        step = min(steps)
        try:
            inv_step = 1.0 / step
        except (ZeroDivisionError, OverflowError):
            raise ValueError(
                f"{path}: {step:g} s between samples is not a valid sample period"
            ) from None
        if not math.isfinite(inv_step):
            raise ValueError(
                f"{path}: {step:g} s between samples is not a valid sample period"
            )
        rate = int(round(inv_step))
        if rate < 1 or rate > _FULL_SAMPLE_RATE_HZ:
            raise ValueError(
                f"{path}: inferred sample rate {rate} Hz from step {step:g} s "
                f"is outside 1..{_FULL_SAMPLE_RATE_HZ} Hz"
            )
        tol = max(2e-2, 2e-6 * rate)
        if tol >= 0.5 or abs(step * rate - 1.0) > tol:
            raise ValueError(
                f"{path}: {step:g} s between samples does not match an integer "
                "sample rate"
            )

        origin = times[0]
        samples_list: List[float] = []
        logic_list: Optional[List[int]] = [] if logic_columns is not None else None
        gaps: List[Tuple[float, float]] = []
        total_gap_slots = 0
        for row, line in chain(head, rows):
            timestamp, current = _fields(path, row, line, i_time, i_current)
            level = _row_logic(path, row, line, logic_columns)
            exact = (timestamp - origin) * rate
            slot = round(exact)
            next_slot = len(samples_list)
            if slot < next_slot:
                raise ValueError(
                    f"{path}: the timestamps do not advance by a full sample "
                    f"at line {line}"
                )
            if abs(exact - slot) > tol:
                raise ValueError(
                    f"{path}: timestamp {timestamp:g} s at line {line} does "
                    f"not fall on the {rate} Hz grid"
                )
            gap_slots = slot - next_slot
            if gap_slots > 0:
                if total_gap_slots + gap_slots > _MAX_CSV_GAP_SLOTS:
                    raise ValueError(
                        f"{path}: cumulative timestamp gaps of "
                        f"{total_gap_slots + gap_slots} samples at line {line} "
                        f"exceed {_MAX_CSV_GAP_SLOTS} slots"
                    )
                total_gap_slots += gap_slots
                gaps.append((next_slot / float(rate), gap_slots / float(rate)))
                samples_list.extend([math.nan] * gap_slots)
                if logic_list is not None:
                    logic_list.extend([0] * gap_slots)
            samples_list.append(current)
            if logic_list is not None:
                logic_list.append(level)

    samples = np.asarray(samples_list, dtype=np.float32)
    logic = (
        np.asarray(logic_list, dtype=np.uint8)
        if logic_list is not None
        else None
    )
    is_binned = rate < _FULL_SAMPLE_RATE_HZ
    bin_period_s = (1.0 / float(rate)) if is_binned else None
    notes: List[str] = []
    if is_binned:
        notes.append(
            f"CSV trace is sampled at {rate} Hz ({bin_period_s * 1000.0:g} ms "
            f"per row); do not treat binned means as {_FULL_SAMPLE_RATE_HZ} Hz "
            "raw samples"
        )
    if gaps:
        gap_note = (
            f"Preserved {len(gaps)} timestamp gap(s) as NaN current slots "
            "(not zero-filled)"
        )
        if logic is not None:
            gap_note += "; logic gap slots are 0 and should be masked with gaps"
        notes.append(gap_note)
    return LoadedTrace(
        samples_ua=samples,
        sample_rate_hz=rate,
        logic=logic,
        source_format="csv",
        source_path=path,
        is_binned=is_binned,
        bin_period_s=bin_period_s,
        gaps=tuple(gaps),
        provenance_notes=tuple(notes),
    )


# -- helpers -----------------------------------------------------------------


def _checked_rate(value: Any) -> int:
    """The rate as an int the app can replay, or ``ValueError``."""
    if isinstance(value, bool) or value not in PPK2_SAMPLE_RATES:
        raise ValueError(
            f"a .ppk2 session replays at one of {_rate_list()}, not {value!r}"
        )
    return int(value)


def _rate_list() -> str:
    return ", ".join(str(rate) for rate in PPK2_SAMPLE_RATES)


def _checked_logic(value: Any) -> int:
    if isinstance(value, bool):
        raise ValueError("a logic value is a byte of digital channels, not a bool")
    try:
        logic = int(value)
    except (TypeError, ValueError):
        raise ValueError(f"logic value {value!r} is not an integer") from None
    if not 0 <= logic <= 0xFF:
        raise ValueError(f"logic value {logic} does not fit in eight channels")
    return logic


def _non_empty_rows(reader: Iterator[List[str]]) -> Iterator[Tuple[List[str], int]]:
    for row in reader:
        if row and any(field.strip() for field in row):
            yield row, reader.line_num


def _logic_columns(columns: List[str], src: str) -> Optional[List[int]]:
    """Column indices for ``D0``..``D7``, or ``None`` when the CSV has none.

    A file that carries only some of the eight is refused rather than read as
    if the rest were low: a missing column is a different capture, not a low
    channel.
    """
    indices = {}
    for channel in range(8):
        name = f"D{channel}"
        if name in columns:
            indices[channel] = columns.index(name)
    if not indices:
        return None
    if len(indices) != 8:
        missing = ", ".join(f"D{c}" for c in range(8) if c not in indices)
        raise ValueError(
            f"{src}: digital channels are incomplete; missing {missing}"
        )
    return [indices[channel] for channel in range(8)]


def _row_logic(
    src: str,
    row: List[str],
    line: int,
    columns: Optional[List[int]],
) -> int:
    """One row's eight levels as a byte, bit n being Dn."""
    if columns is None:
        return 0
    try:
        levels = [int(row[index].strip()) for index in columns]
    except (IndexError, ValueError):
        raise ValueError(f"{src}: malformed digital channel at line {line}") from None
    if any(level not in (0, 1) for level in levels):
        raise ValueError(
            f"{src}: digital channels must be 0 or 1 at line {line}"
        )
    return sum(level << channel for channel, level in enumerate(levels))


def _fields(
    src: str, row: List[str], line: int, i_time: int, i_current: int
) -> Tuple[float, float]:
    try:
        timestamp = float(row[i_time])
        current = float(row[i_current])
    except (IndexError, ValueError):
        raise ValueError(f"{src}: malformed row at line {line}") from None
    if not math.isfinite(timestamp) or not math.isfinite(current):
        raise ValueError(f"{src}: malformed row at line {line}")
    return timestamp, current


def _remove(path: str) -> None:
    # Cleanup must not replace the failure that caused it: on Windows a scratch
    # file can stay locked for a moment after its handle was closed.
    try:
        os.remove(path)
    except OSError:
        pass


__all__ = [
    "LOST_SAMPLE_UA",
    "PPK2_MINIMAP_POINTS",
    "PPK2_SAMPLE_RATES",
    "LoadedTrace",
    "convert_csv_to_ppk2",
    "load_csv",
    "load_ppk2",
    "load_raw",
    "save_ppk2",
]
