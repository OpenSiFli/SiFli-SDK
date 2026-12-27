# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Write ``.ppk2`` session files for Nordic's Power Profiler app.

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

Nothing here imports numpy: a capture is any sequence of floats, which keeps
the module importable and testable on a runner without it.
"""

from __future__ import annotations

import csv
import json
import math
import os
import struct
import sys
import tempfile
import zipfile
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
    "convert_csv_to_ppk2",
    "save_ppk2",
]
