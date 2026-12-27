# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Numerical analysis of a logic-analyzer capture.

A suite that needs a number rather than a picture reads the ``capture.npz`` the
agent derived from its sigrok capture, and asks this module for it: edge
intervals, periods, frequency and duty cycle. The archive carries edge sample
positions and, since the export work, the level each channel started at; the
edge positions alone cannot say which phase a signal began in, so a method that
must know which one is high either reads :attr:`CaptureData.levels` or takes
that from the caller.

numpy is imported inside the loaders rather than at module level: the package
must stay importable, and its own tests runnable, on a machine that does not
have numpy installed. :func:`capture_from_npz` reads the same archive with the
standard library alone, which is the path the file exporters use.

When the edges do not support an answer, the methods return an empty tuple,
``0.0`` or ``None``; they never extrapolate one.
"""

from __future__ import annotations

import json
import statistics
import zipfile
import zlib
from dataclasses import dataclass
from dataclasses import field
from typing import Any
from typing import Dict
from typing import Mapping
from typing import Optional
from typing import Tuple

#: Prefix the agent gives the per-channel edge arrays in the NPZ.
_EDGE_PREFIX = "pos_"

#: The suffix ``np.save``/``np.savez`` give each array inside the archive.
_NPY_SUFFIX = ".npy"


class LaAnalysisError(Exception):
    """A capture file is unreadable, or a channel has no edge array in it."""


def _edge_positions(
    channel: str, values: Any, path: str
) -> Tuple[int, ...]:
    """Convert one ``pos_<channel>`` array to plain ints, checking its order.

    ``derive()`` writes a 1-D uint64 array of strictly increasing sample
    positions. Anything else is a damaged or forged archive: a float array
    would be truncated by ``int()``, a numeric string array would be accepted,
    and negative or repeated positions would produce negative intervals, so
    all of them are refused here once instead of surfacing as nonsense in
    every calculation.
    """
    # A plain ZIP member named ``pos_<channel>`` is read back as bytes, not an
    # array: refuse it here rather than letting an AttributeError escape.
    if (
        getattr(values, "ndim", None) != 1
        or getattr(getattr(values, "dtype", None), "kind", "") not in tuple("iu")
    ):
        raise LaAnalysisError(
            f"channel {channel!r} edge positions are not a 1-D integer array: "
            f"{path}"
        )
    return _checked_positions(channel, tuple(int(value) for value in values), path)


def _levels(value: Any, path: str) -> Dict[str, int]:
    """Decode ``meta["levels"]``: channel name -> the level it started at.

    A capture written before that key existed has no ``levels``; that is an
    older file rather than a damaged one, so it yields an empty map. A present
    but malformed map is refused: a level of ``2`` or ``"high"`` would make
    every replay of the edges meaningless.
    """
    if value is None:
        return {}
    if not isinstance(value, dict):
        raise LaAnalysisError(
            f"capture metadata has a non-object levels map: {path}"
        )
    levels: Dict[str, int] = {}
    for channel, level in value.items():
        if isinstance(level, bool) or not isinstance(level, int):
            raise LaAnalysisError(
                f"channel {channel!r} has a non-integer starting level "
                f"{level!r}: {path}"
            )
        if level not in (0, 1):
            raise LaAnalysisError(
                f"channel {channel!r} has a starting level {level}, "
                f"not 0 or 1: {path}"
            )
        levels[str(channel)] = level
    return levels


def _meta_int(meta: Mapping[str, Any], key: str, path: str) -> int:
    """One integer field of the capture metadata, validated strictly.

    ``int()`` would truncate ``1.9`` to ``1``, read ``True`` as ``1`` and raise
    ``OverflowError`` on the infinity ``json.loads`` makes of ``1e309``, so a
    damaged file could pass the range checks with a wrong value or escape the
    ``LaAnalysisError`` contract. Only a real integer is accepted.
    """
    try:
        value = meta[key]
    except KeyError:
        raise LaAnalysisError(
            f"capture metadata lacks {key}: {path}"
        ) from None
    if isinstance(value, bool) or not isinstance(value, int):
        raise LaAnalysisError(
            f"capture metadata has an unusable {key} {value!r}: {path}"
        )
    return value


@dataclass(frozen=True)
class CaptureData:
    """Edges and metadata of one logic-analyzer capture."""

    #: Sample rate of the capture, in samples per second.
    samplerate: int
    #: Number of samples the capture holds.
    samples: int
    #: The decoded ``meta`` JSON object (``samplerate``, ``samples``,
    #: ``channels``, ``trigger``, ``levels``), kept whole for suites that need
    #: the rest.
    meta: Mapping[str, Any]
    #: Channel name -> edge sample positions, in capture order. Channels the
    #: capture has no ``pos_*`` array for are absent.
    edges: Mapping[str, Tuple[int, ...]]
    #: Channel name -> the level it started at, from ``meta["levels"]``.
    #: A capture written before that key existed has none, and then this is
    #: empty rather than a fabricated level 0 for every channel.
    levels: Mapping[str, int] = field(default_factory=dict)

    @classmethod
    def load(cls, path: str) -> "CaptureData":
        """Read the ``capture.npz`` at ``path``.

        Raises :class:`LaAnalysisError` when the file is not an NPZ, its
        ``meta`` is not a JSON object, a required metadata field is missing or
        unusable, the sample rate is not positive, the sample count is
        negative, or a channel's edge positions are not strictly increasing.
        """
        import numpy as np  # Local import: see the module docstring.

        try:
            # Open the file ourselves: when ``np.load`` raises on a damaged
            # archive it may already hold the handle, and on Windows a leaked
            # handle blocks the caller's cleanup.
            with open(path, "rb") as handle:
                with np.load(handle, allow_pickle=False) as archive:
                    meta_array = archive["meta"]
                    if not isinstance(meta_array, np.ndarray) or meta_array.ndim != 0:
                        raise LaAnalysisError(
                            f"capture meta is not a 0-d array: {path}"
                        )
                    meta_text = meta_array.item()
                    edges = {}
                    for name in archive.files:
                        if not name.startswith(_EDGE_PREFIX):
                            continue
                        channel = name[len(_EDGE_PREFIX):]
                        edges[channel] = _edge_positions(
                            channel, archive[name], path
                        )
        except (
            EOFError,
            KeyError,
            OSError,
            TypeError,
            ValueError,
            zipfile.BadZipFile,
        ) as exc:
            raise LaAnalysisError(
                f"not a readable logic-analyzer capture: {path}: {exc}"
            ) from exc

        try:
            meta = json.loads(meta_text)
        except (TypeError, ValueError) as exc:
            raise LaAnalysisError(
                f"capture metadata is not JSON: {path}: {exc}"
            ) from exc
        if not isinstance(meta, dict):
            raise LaAnalysisError(
                f"capture metadata is not a JSON object: {path}"
            )
        samplerate = _meta_int(meta, "samplerate", path)
        samples = _meta_int(meta, "samples", path)
        if samplerate <= 0:
            raise LaAnalysisError(
                f"capture sample rate must be positive: {path}: {samplerate}"
            )
        if samples < 0:
            raise LaAnalysisError(
                f"capture sample count must not be negative: {path}: {samples}"
            )
        return cls(
            samplerate=samplerate,
            samples=samples,
            meta=meta,
            edges=edges,
            levels=_levels(meta.get("levels"), path),
        )

    def initial_level(
        self, channel: str, *, default: Optional[int] = None
    ) -> Optional[int]:
        """The level ``channel`` started at, or ``default`` when unknown.

        ``None`` (absent a ``default``) when the capture does not record it:
        an edge list with no first level cannot be replayed, and guessing 0
        would silently invert every waveform that started high. A channel the
        capture has no edge array for is unknown in the same way.
        """
        if channel not in self.edges:
            return default
        return self.levels.get(channel, default)

    @property
    def duration_s(self) -> float:
        """Length of the capture in seconds."""
        return self.samples / float(self.samplerate)

    def edges_for(self, channel: str) -> Tuple[int, ...]:
        """Edge sample positions of ``channel``.

        Raises :class:`LaAnalysisError` when the capture has no edge array for
        that channel; a present but empty array returns ``()``.
        """
        try:
            return self.edges[channel]
        except KeyError:
            available = ", ".join(sorted(self.edges)) or "none"
            raise LaAnalysisError(
                f"channel {channel!r} has no edge array in the capture "
                f"(available: {available})"
            ) from None

    def intervals(self, channel: str) -> Tuple[int, ...]:
        """Samples between consecutive edges of ``channel``."""
        edges = self.edges_for(channel)
        return tuple(
            edge - previous for previous, edge in zip(edges, edges[1:])
        )

    def intervals_s(self, channel: str) -> Tuple[float, ...]:
        """Edge intervals of ``channel`` in seconds."""
        return tuple(
            interval / float(self.samplerate)
            for interval in self.intervals(channel)
        )

    def periods_s(self, channel: str) -> Tuple[float, ...]:
        """Periods of ``channel`` in seconds, one per high/low interval pair.

        A signal with an odd number of intervals ends on a half period; that
        last interval cannot form a period and is dropped.
        """
        intervals = self.intervals(channel)
        return tuple(
            (intervals[index] + intervals[index + 1]) / float(self.samplerate)
            for index in range(0, len(intervals) - 1, 2)
        )

    def frequency_hz(self, channel: str) -> float:
        """Frequency of ``channel``, from the median period.

        Returns ``0.0`` when there is no period, or when the median period is
        zero -- a capture whose edges never move carries no frequency.
        """
        periods = self.periods_s(channel)
        if not periods:
            return 0.0
        median = statistics.median(periods)
        if median <= 0:
            return 0.0
        return 1.0 / median

    def duty_cycle(
        self, channel: str, *, high_first: bool = True
    ) -> Optional[float]:
        """Fraction of the complete periods that ``channel`` spends high.

        ``high_first`` says which phase the first interval is: ``True`` for
        high, ``False`` for low. Only complete high/low pairs count, so a
        trailing half period is ignored; ``None`` when the capture has no pair,
        or when the paired intervals span no samples at all.
        """
        intervals = self.intervals_s(channel)
        pairs = len(intervals) // 2
        if pairs == 0:
            return None
        paired = intervals[: pairs * 2]
        total = sum(paired)
        if total == 0:
            return None
        high = paired[0::2] if high_first else paired[1::2]
        return sum(high) / total


# -- reading a capture without numpy -----------------------------------------


def capture_from_npz(data: bytes) -> CaptureData:
    """Read a ``capture.npz`` from its bytes, using only the standard library.

    The file exporters (``tools/lab/instruments/logic_analyzer/file.py``) run on a runner that may
    have no numpy, so this walks the archive itself rather than loading it. An
    NPZ is a ZIP whose members are ``.npy`` files, and the two shapes the agent
    writes -- a 0-d string array for ``meta`` and a 1-D integer array per
    ``pos_<channel>`` -- are readable in a few lines. Any other shape is
    refused instead of guessed at, as on every other path into this module.

    Raises :class:`LaAnalysisError` for the same reasons
    :meth:`CaptureData.load` does.
    """
    import io

    try:
        archive = zipfile.ZipFile(io.BytesIO(data))
    except (OSError, zipfile.BadZipFile) as exc:
        raise LaAnalysisError(f"not a readable capture archive: {exc}") from exc

    # Every failure of the reader is a LaAnalysisError, including the ones the
    # standard library raises on its own: a damaged deflate stream is a
    # zlib.error, a bad CRC a BadZipFile, both raised from read() rather than
    # from ZipFile(), and the caller catches only this class.
    try:
        with archive:
            members = archive.namelist()
            if f"meta{_NPY_SUFFIX}" not in members:
                raise LaAnalysisError("the capture archive has no meta array")
            meta_text = _npy_text(archive.read(f"meta{_NPY_SUFFIX}"))
            edges: Dict[str, Tuple[int, ...]] = {}
            for name in members:
                if not name.startswith(_EDGE_PREFIX):
                    continue
                if not name.endswith(_NPY_SUFFIX):
                    continue
                channel = name[len(_EDGE_PREFIX):-len(_NPY_SUFFIX)]
                edges[channel] = _npy_positions(archive.read(name), channel)
    except (OSError, zipfile.BadZipFile, zlib.error) as exc:
        raise LaAnalysisError(f"not a readable capture archive: {exc}") from exc

    try:
        meta = json.loads(meta_text)
    except (TypeError, ValueError) as exc:
        raise LaAnalysisError(f"capture metadata is not JSON: {exc}") from exc
    if not isinstance(meta, dict):
        raise LaAnalysisError("capture metadata is not a JSON object")
    samplerate = _meta_int(meta, "samplerate", "archive")
    samples = _meta_int(meta, "samples", "archive")
    if samplerate <= 0:
        raise LaAnalysisError(f"capture sample rate must be positive: {samplerate}")
    if samples < 0:
        raise LaAnalysisError(
            f"capture sample count must not be negative: {samples}"
        )
    return CaptureData(
        samplerate=samplerate,
        samples=samples,
        meta=meta,
        edges=edges,
        levels=_levels(meta.get("levels"), "archive"),
    )


def _npy_text(blob: bytes) -> str:
    """The string held by the 0-d ``<U…`` array ``np.savez`` writes for ``meta``."""
    shape, dtype, body = _npy_array(blob)
    if dtype.letter != "U" or shape != ():
        raise LaAnalysisError(
            f"capture metadata is not a string array: {dtype} {shape}"
        )
    if len(body) != dtype.itemsize:
        raise LaAnalysisError("capture metadata array is truncated")
    # np.asarray(str) stores one fixed-width UTF-32-LE string.
    return body.decode("utf-32-le", errors="replace").rstrip("\x00")


def _npy_positions(blob: bytes, channel: str) -> Tuple[int, ...]:
    """The plain ints of one ``pos_<channel>`` array, order checked."""
    shape, dtype, body = _npy_array(blob)
    if dtype.letter not in "iu" or len(shape) != 1:
        raise LaAnalysisError(
            f"channel {channel!r} edge positions are not a 1-D integer array "
            f"in the archive: {dtype} {shape}"
        )
    if len(body) != shape[0] * dtype.itemsize:
        raise LaAnalysisError(
            f"channel {channel!r} edge array is truncated in the archive"
        )
    return _checked_positions(
        channel,
        tuple(
            int.from_bytes(
                body[start: start + dtype.itemsize],
                "little",
                signed=dtype.letter == "i",
            )
            for start in range(0, len(body), dtype.itemsize)
        ),
        "archive",
    )


@dataclass(frozen=True)
class _DType:
    """The slice of a numpy dtype descriptor this reader needs."""

    descr: str

    def __str__(self) -> str:
        return self.descr

    @property
    def itemsize(self) -> int:
        """Bytes per element: a ``U`` string is UTF-32, everything else is as written."""
        digits = self.descr.lstrip("<>=|")[1:]
        try:
            width = int(digits)
        except ValueError:
            raise LaAnalysisError(
                f"capture array dtype {self.descr!r} has no element width"
            ) from None
        # A ``U`` descriptor counts characters; numpy stores four bytes each.
        return 4 * width if self.letter == "U" else width

    @property
    def letter(self) -> str:
        """``"u"``, ``"i"`` or ``"U"``; anything else is refused."""
        letter = self.descr.lstrip("<>=|")[0]
        if letter not in "uiU":
            raise LaAnalysisError(
                f"unsupported capture array dtype {self.descr!r}"
            )
        return letter


def _npy_array(blob: bytes) -> Tuple[Tuple[int, ...], "_DType", bytes]:
    """Split one ``.npy`` member into shape, dtype and body bytes.

    numpy fixes the preamble: the magic, a major version that says whether the
    header length is two or four bytes, then the header as a Python dict
    literal. It is parsed as data (``ast.literal_eval``), never evaluated,
    because the archive came from another machine.
    """
    import ast

    if blob[:6] != b"\x93NUMPY":
        raise LaAnalysisError("a capture array is not a .npy file")
    if len(blob) < 10:
        raise LaAnalysisError("a capture array is shorter than its preamble")
    major = blob[6]
    if major == 1:
        length, start = int.from_bytes(blob[8:10], "little"), 10
    elif major in (2, 3):
        length, start = int.from_bytes(blob[8:12], "little"), 12
    else:
        raise LaAnalysisError(f"unsupported .npy version {major}")
    try:
        header = ast.literal_eval(blob[start: start + length].decode("latin-1"))
    except (SyntaxError, ValueError) as exc:
        raise LaAnalysisError(
            f"a capture array has an unreadable header: {exc}"
        ) from exc
    if not isinstance(header, dict):
        raise LaAnalysisError("a capture array header is not a mapping")
    descr = header.get("descr")
    shape = header.get("shape")
    if not isinstance(descr, str) or not isinstance(shape, tuple):
        raise LaAnalysisError(
            "a capture array header lacks a plain descr or shape"
        )
    dtype = _DType(descr)
    dtype.letter  # Refuse an unsupported letter before the caller indexes it.
    if dtype.descr.startswith(">"):
        # The agent writes native little-endian arrays; a big-endian one means
        # someone re-encoded the archive, and half-reading it would be worse.
        raise LaAnalysisError(
            f"big-endian capture array dtype {descr!r} is not what the agent writes"
        )
    return tuple(shape), dtype, blob[start + length:]


def _checked_positions(
    channel: str, positions: Tuple[int, ...], where: str
) -> Tuple[int, ...]:
    """Refuse negative or non-increasing positions, wherever they were read."""
    previous = -1
    for position in positions:
        if position < 0:
            raise LaAnalysisError(
                f"channel {channel!r} has a negative edge position "
                f"{position}: {where}"
            )
        if position <= previous:
            raise LaAnalysisError(
                f"channel {channel!r} edge positions are not strictly "
                f"increasing at {position}: {where}"
            )
        previous = position
    return positions
