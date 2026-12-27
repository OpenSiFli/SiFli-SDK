# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""The PPK2 serial protocol: command bytes, calibration, alignment, decoding.

Nothing here knows about ports, threads or the HTTP layer. The command bytes
and the frame layout follow the device's behaviour; the decoder reproduces
the vendor tool's spike and range-change filtering sample by sample, because
the filtered series is what the summaries are defined on -- dropping the
filter biases fast transients high. The open-source ``ppk2-api`` 0.9.2 was
read as a behavioural reference for that filter; no code or comments were
copied from it, and it is not a dependency (GPLv2).

The calibration is read from the device and never guessed: a device whose
metadata does not reach ``END`` is not a PPK2 data port.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from dataclasses import replace
from typing import TYPE_CHECKING
from typing import Any
from typing import Dict
from typing import Optional
from typing import Tuple
from typing import Union

from .base import ALIGN_SAMPLES
from .base import METADATA_TIMEOUT_S
from .base import SAMPLE_BYTES
from .base import SOURCE_MAX_MV
from .base import SOURCE_MIN_MV
from .errors import Ppk2Capability
from .errors import Ppk2CaptureFailed
from .errors import Ppk2Unavailable

if TYPE_CHECKING:  # pragma: no cover - typing only
    import numpy as np

# -- command bytes -----------------------------------------------------------

#: Put the device in source-meter mode (``11 02``). Must precede a capture.
USE_SOURCE_METER = b"\x11\x02"
#: DUT power on/off (``0c 01`` / ``0c 00``).
POWER_ON = b"\x0c\x01"
POWER_OFF = b"\x0c\x00"
#: Start/stop continuous sampling (``06`` / ``07``).
START_MEASURING = b"\x06"
STOP_MEASURING = b"\x07"
#: Ask for the metadata block, terminated by a line containing ``END``.
GET_METADATA = b"\x19"

_SET_REGULATOR = 0x0D
_VOLTAGE_BASE_BYTE = 3
_VOLTAGE_OFFSET = 32

# -- calibration -------------------------------------------------------------

#: Sample resistors of an uncalibrated PPK2, ohms per range.
DEFAULT_RESISTANCE: Tuple[float, ...] = (1031.64, 101.65, 10.15, 0.94, 0.043)
_UNIT = (1.0, 1.0, 1.0, 1.0, 1.0)
_ZERO = (0.0, 0.0, 0.0, 0.0, 0.0)

_CALIBRATED_TRUE = ("1", "true", "yes", "on")
_CALIBRATED_FALSE = ("0", "false", "no", "off")

#: Indexed metadata keys: ``R0``..``R4``, ``GS0``..``GS4`` and so on.
_INDEXED_KEYS = ("UG", "GS", "GI", "R", "S", "I", "O")


@dataclass(frozen=True)
class Calibration:
    """Calibration and per-range constants needed to turn a frame into amps.

    ``calibrated`` keeps the device's own text: PPK2 firmware has been seen to
    report ``Calibrated: True``, ``1`` and nothing at all, so interpreting it
    too early would hide what the device actually said.
    """

    vdd_mv: int = 0
    r: Tuple[float, ...] = DEFAULT_RESISTANCE
    gs: Tuple[float, ...] = _UNIT
    gi: Tuple[float, ...] = _UNIT
    zero: Tuple[float, ...] = _ZERO
    s: Tuple[float, ...] = _ZERO
    i: Tuple[float, ...] = _ZERO
    ug: Tuple[float, ...] = _UNIT
    calibrated: Optional[str] = None
    hardware: Optional[str] = None
    internal: Optional[str] = None

    def calibrated_flag(self) -> Optional[Union[bool, str]]:
        """``True``/``False`` when the text is unambiguous, else the text.

        ``None`` means the device did not report it (for example before the
        port has been opened).
        """
        if self.calibrated is None:
            return None
        text = self.calibrated.strip()
        lowered = text.lower()
        if lowered in _CALIBRATED_TRUE:
            return True
        if lowered in _CALIBRATED_FALSE:
            return False
        return text

    def at_voltage(self, voltage_mv: int) -> "Calibration":
        """The same calibration with the rail this session actually drives.

        The ``S``/``I`` compensation terms are functions of the source
        voltage, and metadata reports whatever voltage was set before the port
        was opened -- not the one the service is about to set.
        """
        return replace(self, vdd_mv=int(voltage_mv))


def _parse_float(text: str) -> Optional[float]:
    try:
        return float(text)
    except (TypeError, ValueError):
        return None


def parse_metadata(text: str) -> Calibration:
    """Turn the ``KEY: VALUE`` block into :class:`Calibration`.

    The block must carry ``VDD`` within the source range and at least one
    resistance range, every calibration value present must be a finite number,
    and resistances must be positive. Absent optional keys keep the library
    defaults. A block that fails these checks raises
    :class:`Ppk2Unavailable` so discovery moves on to the next candidate port
    instead of decoding with a broken calibration.
    """
    fields: Dict[str, str] = {}
    for raw_line in text.splitlines():
        line = raw_line.strip()
        if not line or line.upper() == "END":
            continue
        key, separator, value = line.partition(":")
        if not separator:
            continue
        fields[key.strip()] = value.strip()

    tables = {
        "R": list(DEFAULT_RESISTANCE),
        "GS": list(_UNIT),
        "GI": list(_UNIT),
        "O": list(_ZERO),
        "S": list(_ZERO),
        "I": list(_ZERO),
        "UG": list(_UNIT),
    }
    resistance_ranges = 0
    for base in _INDEXED_KEYS:
        table = tables[base]
        for index in range(len(table)):
            key = f"{base}{index}"
            raw = fields.get(key)
            if raw is None:
                continue
            value = _parse_float(raw)
            if value is None or not math.isfinite(value):
                raise Ppk2Unavailable(
                    f"PPK2 metadata {key} is not a finite number: {raw!r}"
                )
            if base == "R":
                if value <= 0:
                    raise Ppk2Unavailable(
                        f"PPK2 metadata {key} must be positive: {raw!r}"
                    )
                resistance_ranges += 1
            table[index] = value
    if resistance_ranges == 0:
        raise Ppk2Unavailable(
            "PPK2 metadata carries no resistance range (R0..R4)"
        )

    if "VDD" not in fields:
        raise Ppk2Unavailable("PPK2 metadata carries no VDD field")
    vdd = _parse_float(fields["VDD"])
    if vdd is None or not math.isfinite(vdd):
        raise Ppk2Unavailable(
            f"PPK2 metadata VDD is not a finite number: {fields['VDD']!r}"
        )
    if not SOURCE_MIN_MV <= vdd <= SOURCE_MAX_MV:
        raise Ppk2Unavailable(
            f"PPK2 metadata VDD {vdd:g} mV is outside the source range "
            f"{SOURCE_MIN_MV}-{SOURCE_MAX_MV} mV"
        )
    return Calibration(
        vdd_mv=int(vdd),
        r=tuple(tables["R"]),
        gs=tuple(tables["GS"]),
        gi=tuple(tables["GI"]),
        zero=tuple(tables["O"]),
        s=tuple(tables["S"]),
        i=tuple(tables["I"]),
        ug=tuple(tables["UG"]),
        calibrated=fields.get("Calibrated"),
        hardware=fields.get("HW"),
        internal=fields.get("IA"),
    )


# -- commands ----------------------------------------------------------------


def encode_voltage(voltage_mv: int) -> bytes:
    """The ``0d b1 b2`` command for a source voltage, or a capability error.

    The device silently clamps out-of-range values, so a caller that thinks it
    set 7400 mV would otherwise test at 5000 mV without noticing.
    """
    if (
        isinstance(voltage_mv, bool)
        or not isinstance(voltage_mv, int)
        or not SOURCE_MIN_MV <= voltage_mv <= SOURCE_MAX_MV
    ):
        raise Ppk2Capability(
            f"a PPK2 sources {SOURCE_MIN_MV}-{SOURCE_MAX_MV} mV, not "
            f"{voltage_mv!r}"
        )
    difference = voltage_mv - SOURCE_MIN_MV + _VOLTAGE_OFFSET
    high = _VOLTAGE_BASE_BYTE + difference // 256
    return bytes((_SET_REGULATOR, high, difference % 256))


def _metadata_ended(payload: bytes) -> bool:
    """Whether the metadata block contains a completed line that is just ``END``.

    Only lines terminated by a newline count, so a read truncated in the middle
    of a value (for example at the ``END`` prefix of an ``ENDPOINT:`` line)
    cannot be mistaken for the terminator.
    """
    lines = payload.split(b"\n")
    complete = lines if payload.endswith(b"\n") else lines[:-1]
    for line in complete:
        if line.strip().upper() == b"END":
            return True
    return False


def read_metadata(
    port: Any, *, timeout: Optional[float] = None
) -> str:
    """Ask for metadata and read until a standalone ``END`` line or the timeout.

    Reading the block completely matters: a partial read loses calibration
    entries and biases every later sample. ``END`` inside a value is not the
    terminator.
    """
    budget = METADATA_TIMEOUT_S if timeout is None else timeout
    try:
        port.reset_input_buffer()
        port.write(GET_METADATA)
    except Exception as exc:  # noqa: BLE001 - any failure means "wrong port"
        raise Ppk2Unavailable(
            f"requesting PPK2 metadata failed: {exc}"
        ) from exc

    payload = bytearray()
    deadline = time.monotonic() + budget
    while not _metadata_ended(payload):
        if time.monotonic() >= deadline:
            break
        try:
            waiting = int(getattr(port, "in_waiting", 0) or 0)
            chunk = port.read(max(1, waiting))
        except Exception as exc:  # noqa: BLE001 - as above
            raise Ppk2Unavailable(
                f"reading PPK2 metadata failed: {exc}"
            ) from exc
        if chunk:
            payload.extend(chunk)
    if not _metadata_ended(payload):
        raise Ppk2Unavailable(
            f"no PPK2 metadata answered within {budget:g} s"
        )
    return payload.decode("utf-8", errors="replace")


# -- frames ------------------------------------------------------------------

_ADC_MASK = 0x3FFF
_RANGE_MASK = 0x7
_RANGE_SHIFT = 14
_COUNTER_SHIFT = 18
_COUNTER_MASK = 0x3F
_LOGIC_SHIFT = 24
_LOGIC_MASK = 0xFF
_ADC_MULTIPLIER = 1.8 / 163840.0
_ADC_BITS = 4

#: Filter constants of the vendor tool's range-change handling.
SMOOTH_ALPHA = 0.18
SMOOTH_ALPHA4 = 0.06
SPIKE_SAMPLES = 3
#: A correct offset scores near 1.0; below this the firmware has no counter.
COUNTER_MIN_SCORE = 0.9

#: The range whose filtered value is the special slow average.
_TOP_RANGE = 4


@dataclass(frozen=True)
class Alignment:
    """Where whole frames start, and whether the counter field is usable."""

    offset: int
    score: float
    counter: bool


#: Up to this many equally sized windows across the stream are scored, so a
#: lossy prefix cannot hide a continuous tail.
_ALIGN_WINDOWS = 8


def _counter_score(data: bytes, offset: int) -> float:
    """The share of counter steps equal to +1, accumulated over the stream."""
    import numpy as np

    count = (len(data) - offset) // SAMPLE_BYTES
    if count < 2:
        return 0.0
    words = np.frombuffer(data, dtype="<u4", count=count, offset=offset)
    counters = ((words >> _COUNTER_SHIFT) & _COUNTER_MASK).astype(np.int32)
    windows = min(_ALIGN_WINDOWS, count // 2)
    hits = 0
    total = 0
    for index in range(windows):
        start = index * count // windows
        end = (index + 1) * count // windows
        chunk = counters[start:end]
        steps = ((chunk[1:] - chunk[:-1]) & _COUNTER_MASK) == 1
        hits += int(np.count_nonzero(steps))
        total += int(steps.size)
    return hits / total if total else 0.0


def _adc_values(data: bytes, offset: int) -> "np.ndarray":
    """The ADC fields of up to :data:`ALIGN_SAMPLES` frames at ``offset``."""
    import numpy as np

    count = min((len(data) - offset) // SAMPLE_BYTES, ALIGN_SAMPLES)
    if count <= 0:
        return np.zeros(0, dtype=np.uint32)
    words = np.frombuffer(data, dtype="<u4", count=count, offset=offset)
    return words & _ADC_MASK


def align(data: bytes) -> Alignment:
    """Find the byte offset at which frames are whole, using the counter.

    The stream may start in the middle of a frame after a restart. Each of the
    four offsets is scored by how often the 6-bit counter advances by one,
    accumulated over up to eight equally sized windows spread across the whole
    stream so a lossy prefix cannot hide a continuous tail. A score below
    :data:`COUNTER_MIN_SCORE` means the firmware does not populate it, and
    offset 0 is the only defensible choice.

    A misaligned offset can turn an uncounted ADC ramp into a convincing
    pseudo-counter, decoding a constant-zero ADC where offset 0's ADC varies.
    When a non-zero offset wins while offset 0 scores low and that condition
    holds, offset 0 without a counter is returned instead. This catches the
    common ramp; it does not guarantee recognising every contrived
    pseudo-counter stream.
    """
    import numpy as np

    scores = [0.0] * SAMPLE_BYTES
    best_offset = 0
    best_score = 0.0
    for offset in range(SAMPLE_BYTES):
        score = _counter_score(data, offset)
        scores[offset] = score
        if score > best_score:
            best_offset, best_score = offset, score
    if best_score < COUNTER_MIN_SCORE:
        return Alignment(offset=0, score=best_score, counter=False)
    if best_offset != 0 and scores[0] < COUNTER_MIN_SCORE:
        candidate_adc = _adc_values(data, best_offset)
        origin_adc = _adc_values(data, 0)
        candidate_zero = candidate_adc.size > 0 and not np.any(candidate_adc)
        origin_varies = (
            origin_adc.size > 1
            and int(origin_adc.min()) != int(origin_adc.max())
        )
        if candidate_zero and origin_varies:
            return Alignment(offset=0, score=scores[0], counter=False)
    return Alignment(offset=best_offset, score=best_score, counter=True)


#: Frames compared per pass when checking counter continuity. The full stream
#: is checked, but the working set stays bounded like the decoder's.
_COUNTER_CHUNK = 1_000_000


def counter_continuous(data: bytes, *, offset: int = 0) -> Optional[bool]:
    """Whether every frame's counter advances by exactly one.

    ``None`` when the stream is too short to judge, otherwise ``True`` when
    every step is +1 modulo the 6-bit counter and ``False`` on the first jump.
    Only meaningful when :func:`align` found the counter usable; frames are
    compared after ``offset``, which must be the alignment's.
    """
    import numpy as np

    start = max(0, int(offset))
    count = (len(data) - start) // SAMPLE_BYTES
    if count < 2:
        return None
    words = np.frombuffer(data, dtype="<u4", count=count, offset=start)
    previous: Optional[int] = None
    for begin in range(0, count, _COUNTER_CHUNK):
        chunk = words[begin : begin + _COUNTER_CHUNK]
        counters = ((chunk >> _COUNTER_SHIFT) & _COUNTER_MASK).astype(np.int32)
        if previous is not None:
            if ((int(counters[0]) - previous) & _COUNTER_MASK) != 1:
                return False
        steps = (counters[1:] - counters[:-1]) & _COUNTER_MASK
        if not bool(np.all(steps == 1)):
            return False
        previous = int(counters[-1])
    return True


class _Smoother:
    """The vendor tool's spike/range filter, carrying state across chunks.

    Processing in fixed-size chunks keeps the Python object lists bounded: a
    30 s capture is 3M samples, and converting all of them to lists at once
    costs hundreds of megabytes for a result that is 12 MB.
    """

    CHUNK = 200_000

    def __init__(self) -> None:
        self.rolling: Optional[float] = None
        self.rolling4: Optional[float] = None
        self.prev_range: Optional[int] = None
        self.consecutive = 0
        self.after_spike = 0

    def apply(
        self,
        values: "np.ndarray",
        ranges: "np.ndarray",
        chunk_size: Optional[int] = None,
    ) -> "np.ndarray":
        import numpy as np

        values = np.asarray(values, dtype=np.float64)
        ranges = np.asarray(ranges, dtype=np.intp)
        out = np.empty(values.size, dtype=np.float32)
        size = chunk_size or self.CHUNK
        for start in range(0, values.size, size):
            end = min(start + size, values.size)
            chunk_values = values[start:end].tolist()
            chunk_ranges = ranges[start:end].tolist()
            for offset, (value, rng) in enumerate(
                zip(chunk_values, chunk_ranges)
            ):
                index = start + offset
                previous_avg, previous_avg4 = self.rolling, self.rolling4
                if self.rolling is None:
                    self.rolling = value
                else:
                    self.rolling = (
                        SMOOTH_ALPHA * value
                        + (1.0 - SMOOTH_ALPHA) * self.rolling
                    )
                if self.rolling4 is None:
                    self.rolling4 = value
                else:
                    self.rolling4 = (
                        SMOOTH_ALPHA4 * value
                        + (1.0 - SMOOTH_ALPHA4) * self.rolling4
                    )

                if self.prev_range is None:
                    self.prev_range = rng

                out[index] = value
                if self.prev_range != rng or self.after_spike > 0:
                    if self.prev_range != rng:
                        self.consecutive = 0
                        self.after_spike = SPIKE_SAMPLES
                    else:
                        self.consecutive += 1
                    if rng == _TOP_RANGE:
                        if self.consecutive < 2:
                            self.rolling = previous_avg
                            self.rolling4 = previous_avg4
                        out[index] = self.rolling4
                    else:
                        out[index] = self.rolling
                    self.after_spike -= 1
                self.prev_range = rng
        return out


def _decode_chunk(words: "np.ndarray", calibration: Calibration):
    """Decode one bounded chunk into ``(ranges, microamps)``."""
    import numpy as np

    ranges = ((words >> _RANGE_SHIFT) & _RANGE_MASK).astype(np.intp)
    if ranges.size and int(ranges.max()) > _TOP_RANGE:
        bad = sorted(int(value) for value in np.unique(ranges))
        bad = [value for value in bad if value > _TOP_RANGE]
        raise Ppk2CaptureFailed(
            f"PPK2 frame carries undefined range(s) {bad}; valid ranges are "
            f"0-{_TOP_RANGE}",
            details={"ranges": bad},
        )
    adc = ((words & _ADC_MASK) * _ADC_BITS).astype(np.float64)

    resistance = np.asarray(calibration.r, dtype=np.float64)
    zero = np.asarray(calibration.zero, dtype=np.float64)
    gain = np.asarray(calibration.gs, dtype=np.float64)
    intercept = np.asarray(calibration.gi, dtype=np.float64)
    voltage_term = np.asarray(calibration.s, dtype=np.float64) * (
        calibration.vdd_mv / 1000.0
    )
    current_term = np.asarray(calibration.i, dtype=np.float64)
    user_gain = np.asarray(calibration.ug, dtype=np.float64)

    x = (adc - zero[ranges]) * _ADC_MULTIPLIER / resistance[ranges]
    amperes = user_gain[ranges] * (
        x * (gain[ranges] * x + intercept[ranges])
        + voltage_term[ranges]
        + current_term[ranges]
    )
    return ranges, amperes * 1e6


def decode_words(
    words: "np.ndarray",
    calibration: Calibration,
    *,
    chunk_size: int = 200_000,
) -> Tuple["np.ndarray", "np.ndarray"]:
    """Decode little-endian 32-bit frames into ``(microamps, logic)``.

    Both the vectorised calibration and the sequential filter run a bounded
    chunk at a time, so memory does not grow with the capture length.

    ``logic`` is one byte per sample, bit n being channel Dn. It is taken from
    the same aligned words as the current, so the two arrays always have the
    same length; the range-change filter applies to the current only.
    """
    import numpy as np

    raw = np.asarray(words, dtype=np.uint32)
    if (
        isinstance(chunk_size, bool)
        or not isinstance(chunk_size, int)
        or chunk_size <= 0
    ):
        raise ValueError(
            f"chunk_size must be a positive integer, not {chunk_size!r}"
        )
    if raw.size == 0:
        return np.zeros(0, dtype=np.float32), np.zeros(0, dtype=np.uint8)
    out = np.empty(raw.size, dtype=np.float32)
    logic_out = np.empty(raw.size, dtype=np.uint8)
    smoother = _Smoother()
    for start in range(0, raw.size, chunk_size):
        chunk = raw[start : start + chunk_size]
        ranges, microamps = _decode_chunk(chunk, calibration)
        out[start : start + chunk.size] = smoother.apply(microamps, ranges)
        logic_out[start : start + chunk.size] = (
            (chunk >> _LOGIC_SHIFT) & _LOGIC_MASK
        ).astype(np.uint8)
    return out, logic_out


def decode(
    data: bytes, calibration: Calibration, *, offset: int = 0
) -> Tuple["np.ndarray", "np.ndarray"]:
    """Decode ``data`` from ``offset``, ignoring a trailing partial frame."""
    import numpy as np

    start = max(0, int(offset))
    count = (len(data) - start) // SAMPLE_BYTES
    if count <= 0:
        return (
            np.zeros(0, dtype=np.float32),
            np.zeros(0, dtype=np.uint8),
        )
    words = np.frombuffer(data, dtype="<u4", count=count, offset=start)
    return decode_words(words, calibration)


__all__ = [
    "Alignment",
    "Calibration",
    "COUNTER_MIN_SCORE",
    "DEFAULT_RESISTANCE",
    "GET_METADATA",
    "POWER_OFF",
    "POWER_ON",
    "SMOOTH_ALPHA",
    "SMOOTH_ALPHA4",
    "SPIKE_SAMPLES",
    "START_MEASURING",
    "STOP_MEASURING",
    "USE_SOURCE_METER",
    "align",
    "counter_continuous",
    "decode",
    "decode_words",
    "encode_voltage",
    "parse_metadata",
    "read_metadata",
]
