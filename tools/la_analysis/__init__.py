# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Numerical analysis of a logic-analyzer capture.

A suite that needs a number rather than a picture reads the ``capture.npz`` the
agent derived from its sigrok capture, and asks this module for it: edge
intervals, periods, frequency and duty cycle. The archive carries edge sample
positions only, never the level the signal started at, so a method that must
know which phase is high takes that from the caller.

numpy is imported inside :meth:`CaptureData.load` rather than at module level:
the package must stay importable, and its own tests runnable, on a machine that
does not have numpy installed.

When the edges do not support an answer, the methods return an empty tuple,
``0.0`` or ``None``; they never extrapolate one.
"""

from __future__ import annotations

import json
import statistics
import zipfile
from dataclasses import dataclass
from typing import Any
from typing import Mapping
from typing import Optional
from typing import Tuple

#: Prefix the agent gives the per-channel edge arrays in the NPZ.
_EDGE_PREFIX = "pos_"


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
    positions = tuple(int(value) for value in values)
    previous = -1
    for position in positions:
        if position < 0:
            raise LaAnalysisError(
                f"channel {channel!r} has a negative edge position "
                f"{position}: {path}"
            )
        if position <= previous:
            raise LaAnalysisError(
                f"channel {channel!r} edge positions are not strictly "
                f"increasing at {position}: {path}"
            )
        previous = position
    return positions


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
    #: ``channels``, ``trigger``), kept whole for suites that need the rest.
    meta: Mapping[str, Any]
    #: Channel name -> edge sample positions, in capture order. Channels the
    #: capture has no ``pos_*`` array for are absent.
    edges: Mapping[str, Tuple[int, ...]]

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
        )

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
