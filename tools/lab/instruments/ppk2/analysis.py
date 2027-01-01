# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Offline PPK2 waveform analysis, event clustering, spike inspection, and comparison.

Everything here is hardware-independent and keeps ``numpy`` inside functions so
importing this module never fails on a minimal Python installation.
"""

from __future__ import annotations

import csv
import math
from typing import Any
from typing import Dict
from typing import List
from typing import Mapping
from typing import Optional
from typing import Sequence
from typing import Tuple

from .base import MAX_SAMPLE_RATIO
from .base import MAX_TAIL_S
from .base import MIN_SAMPLE_RATIO

DEFAULT_SATURATION_UA = 1_000_000.0
_MAX_CLUSTERS = 6
_SILHOUETTE_SPLIT_MIN = 0.40
_OVERLAP_CLUSTER_RATIO = 0.08
_OVERLAP_CHARGE_FACTOR = 1.45
_OVERLAP_WIDTH_FACTOR = 1.15
_OUTLIER_Z_MAX = 3.5
_PERIOD_FUNDAMENTAL_LOW = 0.75
_PERIOD_FUNDAMENTAL_HIGH = 1.25
_DIGITAL_CORRELATION_MIN = 0.70

_EVENTS_CSV_FIELDS = (
    "event_id",
    "cluster",
    "candidate",
    "start_s",
    "end_s",
    "duration_ms",
    "period_ms",
    "mean_ua",
    "peak_ua",
    "charge_uc",
    "incremental_charge_uc",
    "energy_uj",
    "truncated",
    "overlapped",
    "start_sample",
    "end_sample",
)


def _validate_finite_positive(value: float, name: str) -> float:
    num = float(value)
    if not math.isfinite(num) or num <= 0:
        raise ValueError(f"{name} must be a positive finite number, got {value!r}")
    return num


def _validate_finite_non_negative(value: float, name: str) -> float:
    num = float(value)
    if not math.isfinite(num) or num < 0:
        raise ValueError(
            f"{name} must be a non-negative finite number, got {value!r}"
        )
    return num


def _validate_voltage_mv(voltage_mv: Optional[int]) -> Optional[int]:
    if voltage_mv is None:
        return None
    if isinstance(voltage_mv, bool) or not isinstance(voltage_mv, (int, float)):
        raise ValueError(f"voltage_mv must be a number in mV, got {voltage_mv!r}")
    val = float(voltage_mv)
    if not math.isfinite(val) or val <= 0:
        raise ValueError(f"voltage_mv must be positive, got {voltage_mv!r}")
    rounded = int(round(val))
    if rounded <= 0:
        raise ValueError(
            f"voltage_mv must round to a positive integer mV, got {voltage_mv!r}"
        )
    return rounded


def _slice_bounds(
    n_samples: int,
    sample_rate_hz: int,
    from_s: Optional[float],
    to_s: Optional[float],
) -> Tuple[int, int]:
    rate = float(sample_rate_hz)
    total_s = n_samples / rate if rate > 0 else 0.0
    start_s = 0.0 if from_s is None else float(from_s)
    end_s = total_s if to_s is None else float(to_s)
    if not math.isfinite(start_s) or not math.isfinite(end_s):
        raise ValueError("from_s and to_s must be finite numbers")
    if start_s < 0:
        raise ValueError(f"from_s must not be negative, got {from_s!r}")
    if end_s <= start_s:
        raise ValueError(f"to_s ({end_s}) must be > from_s ({start_s})")
    if start_s > total_s:
        raise ValueError(
            f"from_s ({start_s}) exceeds trace duration ({total_s:.6f} s)"
        )
    start_idx = max(0, min(n_samples, int(math.floor(round(start_s * rate, 9)))))
    end_idx = max(start_idx, min(n_samples, int(math.ceil(round(end_s * rate, 9)))))
    if end_idx <= start_idx:
        raise ValueError(
            f"empty analysis window [{start_s}, {end_s}] for {total_s:.6f} s trace"
        )
    return start_idx, end_idx


def _find_contiguous_runs(mask: Any) -> List[Tuple[int, int]]:
    """Return half-open ``[start, end)`` index ranges where boolean ``mask`` is True."""
    import numpy as np

    if mask.size == 0:
        return []
    padded = np.empty(mask.size + 2, dtype=np.int8)
    padded[0] = 0
    padded[1:-1] = mask.astype(np.int8, copy=False)
    padded[-1] = 0
    diff = np.diff(padded)
    starts = np.flatnonzero(diff == 1)
    ends = np.flatnonzero(diff == -1)
    return [(int(s), int(e)) for s, e in zip(starts, ends)]


def _segment_events(
    seg: Any,
    valid: Any,
    sample_rate_hz: int,
    *,
    high_threshold_ua: float,
    low_threshold_ua: Optional[float],
    merge_gap_ms: float,
    min_width_ms: float,
) -> List[Tuple[int, int]]:
    """Detect above-threshold event windows without merging across NaN gaps."""
    import numpy as np

    if low_threshold_ua is None or low_threshold_ua >= high_threshold_ua:
        runs = _find_contiguous_runs(valid & (seg >= high_threshold_ua))
    else:
        lo_runs = _find_contiguous_runs(valid & (seg >= low_threshold_ua))
        runs = []
        for s, e in lo_runs:
            hi_rel = np.flatnonzero(seg[s:e] >= high_threshold_ua)
            if hi_rel.size > 0:
                runs.append((s + int(hi_rel[0]), e))

    if not runs:
        return []

    merge_gap_samples = int(round((merge_gap_ms / 1000.0) * sample_rate_hz))
    merged: List[Tuple[int, int]] = [runs[0]]
    for s, e in runs[1:]:
        prev_s, prev_e = merged[-1]
        gap = s - prev_e
        if gap <= merge_gap_samples and bool(np.all(valid[prev_e:s])):
            merged[-1] = (prev_s, e)
        else:
            merged.append((s, e))

    min_samples = int(
        math.ceil(round((min_width_ms / 1000.0) * sample_rate_hz, 9))
    )
    if min_samples > 0:
        merged = [(s, e) for s, e in merged if (e - s) >= min_samples]
    return merged


def _farthest_point_init(x: Any, k: int) -> Any:
    """Deterministic K-means++ style farthest-point initialization."""
    import numpy as np

    n = x.shape[0]
    center = x.mean(axis=0)
    first = int(np.argmax(np.sum((x - center) ** 2, axis=1)))
    chosen = [first]
    min_dist = np.sum((x - x[first]) ** 2, axis=1)
    for _ in range(1, k):
        next_idx = int(np.argmax(min_dist))
        chosen.append(next_idx)
        d = np.sum((x - x[next_idx]) ** 2, axis=1)
        min_dist = np.minimum(min_dist, d)
    return x[chosen].copy()


def _kmeans(x: Any, k: int, max_iter: int = 50) -> Tuple[Any, Any]:
    """Deterministic K-means clustering using pure numpy."""
    import numpy as np

    centroids = _farthest_point_init(x, k)
    labels = np.zeros(x.shape[0], dtype=np.int32)
    for _ in range(max_iter):
        dists = np.sum((x[:, None, :] - centroids[None, :, :]) ** 2, axis=2)
        new_labels = np.argmin(dists, axis=1).astype(np.int32)
        if np.array_equal(new_labels, labels):
            break
        labels = new_labels
        for idx in range(k):
            members = x[labels == idx]
            if members.size > 0:
                centroids[idx] = members.mean(axis=0)
    return labels, centroids


def _silhouette_score(x: Any, labels: Any, k: int) -> float:
    """Mean silhouette coefficient in [-1, 1] for clustering quality selection."""
    import numpy as np

    n = x.shape[0]
    if k <= 1 or n <= k:
        return -1.0
    if n > 2000:
        # Stratified sampling keeps every cluster represented on periodic traces.
        unique_labels = np.unique(labels)
        if unique_labels.size < 2:
            return -1.0
        per_cluster = max(2, 2000 // int(unique_labels.size))
        kept = []
        for lbl in unique_labels:
            idxs = np.flatnonzero(labels == lbl)
            if idxs.size > per_cluster:
                pick = np.linspace(0, idxs.size - 1, per_cluster, dtype=np.int64)
                idxs = idxs[pick]
            kept.append(idxs)
        sel = np.sort(np.concatenate(kept))
        x = x[sel]
        labels = labels[sel]
        n = x.shape[0]
    if np.unique(labels).size < 2:
        return -1.0
    sq_norms = np.sum(x * x, axis=1)
    dist_sq = sq_norms[:, None] + sq_norms[None, :] - 2.0 * (x @ x.T)
    dist = np.sqrt(np.maximum(dist_sq, 0.0))
    scores = np.zeros(n, dtype=np.float64)
    for i in range(n):
        c = labels[i]
        same = labels == c
        same_count = int(np.sum(same))
        if same_count <= 1:
            scores[i] = 0.0
            continue
        a = float(np.sum(dist[i, same]) / (same_count - 1))
        b = math.inf
        for other in range(k):
            if other == c:
                continue
            mask = labels == other
            if np.any(mask):
                b = min(b, float(np.mean(dist[i, mask])))
        if not math.isfinite(b):
            scores[i] = 0.0
            continue
        denom = max(a, b)
        scores[i] = (b - a) / denom if denom > 0 else 0.0
    mean_score = float(np.mean(scores))
    return mean_score if math.isfinite(mean_score) else -1.0


def _feature_matrix(events: Sequence[Mapping[str, Any]]) -> Any:
    """Standardized log-space feature matrix for event clustering."""
    import numpy as np

    raw = np.asarray(
        [
            [
                math.log1p(max(0.0, float(ev["duration_ms"]))),
                math.log1p(max(0.0, float(ev["mean_ua"]))),
                math.log1p(max(0.0, float(ev["charge_uc"]))),
                math.log1p(max(0.0, float(ev["peak_ua"]))),
            ]
            for ev in events
        ],
        dtype=np.float64,
    )
    mean = raw.mean(axis=0)
    std = raw.std(axis=0)
    std = np.where(std > 1e-9, std, 1.0)
    return (raw - mean) / std


def _cluster_feature_set(
    events: Sequence[Mapping[str, Any]],
) -> Tuple[Any, int, float, Any]:
    """Select best K via silhouette score and return ``(labels, k, score, x)``."""
    import numpy as np

    n = len(events)
    if n == 0:
        return np.zeros(0, dtype=np.int32), 0, 0.0, np.zeros((0, 4))
    x = _feature_matrix(events)
    max_k = min(_MAX_CLUSTERS, max(1, n // 3))
    if max_k < 2 or n < 4:
        return np.zeros(n, dtype=np.int32), 1, 0.0, x

    best_k = 1
    best_score = -1.0
    best_labels = np.zeros(n, dtype=np.int32)
    for k in range(2, max_k + 1):
        labels, _centroids = _kmeans(x, k)
        unique = np.unique(labels)
        if unique.size < k:
            continue
        score = _silhouette_score(x, labels, k)
        if score > best_score:
            best_score = score
            best_k = k
            best_labels = labels
    if best_score < _SILHOUETTE_SPLIT_MIN:
        return np.zeros(n, dtype=np.int32), 1, max(0.0, best_score), x
    return best_labels, best_k, best_score, x


def _cluster_id(index: int) -> str:
    """Map 0 -> 'A', 1 -> 'B', ..., 25 -> 'Z', 26 -> 'C26'."""
    if 0 <= index < 26:
        return chr(ord("A") + index)
    return f"C{index}"


def _classify_events(
    events: List[Dict[str, Any]],
) -> Tuple[List[Dict[str, Any]], Dict[str, Any]]:
    """Deterministically group non-truncated events and flag overlaps/outliers."""
    import numpy as np

    clean_indices = [i for i, ev in enumerate(events) if not ev["truncated"]]
    if not clean_indices:
        return [], {"silhouette": 0.0, "cluster_count": 0}

    if len(clean_indices) < 3:
        for i in clean_indices:
            events[i]["cluster"] = "A"
            events[i]["candidate"] = "candidate_A"
            events[i]["label_source"] = "waveform_candidate"
            events[i]["confidence"] = 0.5
            events[i]["contribution_bucket"] = "A"
        return [events[i] for i in clean_indices], {
            "silhouette": 0.0,
            "cluster_count": 1,
        }

    # First pass: separate obvious multi-event overlap clusters or outliers.
    sub_events = [events[i] for i in clean_indices]
    labels, k, _score, x = _cluster_feature_set(sub_events)
    n_total = len(clean_indices)
    small_limit = max(2, int(_OVERLAP_CLUSTER_RATIO * n_total))

    counts = {int(c): int(np.sum(labels == c)) for c in np.unique(labels)}
    major_charges = [
        float(
            np.median(
                [sub_events[j]["charge_uc"] for j in range(n_total) if labels[j] == c]
            )
        )
        for c, cnt in counts.items()
        if cnt > small_limit
    ]
    max_major_charge = max(major_charges) if major_charges else None

    flagged_overlap = set()
    flagged_unknown = set()
    for c, cnt in counts.items():
        members = [j for j in range(n_total) if labels[j] == c]
        if (
            max_major_charge is not None
            and cnt <= small_limit
            and float(np.median([sub_events[j]["charge_uc"] for j in members]))
            > _OVERLAP_CHARGE_FACTOR * max_major_charge
        ):
            for j in members:
                flagged_overlap.add(clean_indices[j])
            continue
        med_charge = float(np.median([sub_events[j]["charge_uc"] for j in members]))
        med_width = float(np.median([sub_events[j]["duration_ms"] for j in members]))
        centroid = x[members].mean(axis=0)
        dists = np.sqrt(np.sum((x[members] - centroid) ** 2, axis=1))
        for j, dist in zip(members, dists):
            ev = sub_events[j]
            if (
                med_charge > 0
                and ev["charge_uc"] > _OVERLAP_CHARGE_FACTOR * med_charge
                and ev["duration_ms"] > _OVERLAP_WIDTH_FACTOR * med_width
            ):
                flagged_overlap.add(clean_indices[j])
            elif float(dist) > _OUTLIER_Z_MAX:
                flagged_unknown.add(clean_indices[j])

    for i in flagged_overlap:
        events[i]["overlapped"] = True
        events[i]["cluster"] = "overlapped"
        events[i]["candidate"] = "overlapped"
        events[i]["label_source"] = "overlap_detector"
        events[i]["confidence"] = 0.0
        events[i]["contribution_bucket"] = "overlapped"
    for i in flagged_unknown:
        events[i]["cluster"] = "unknown"
        events[i]["candidate"] = "unknown"
        events[i]["label_source"] = "outlier_detector"
        events[i]["confidence"] = 0.0
        events[i]["contribution_bucket"] = "unknown"

    core_indices = [
        i
        for i in clean_indices
        if i not in flagged_overlap and i not in flagged_unknown
    ]
    if not core_indices:
        return [], {"silhouette": 0.0, "cluster_count": 0}

    core_events = [events[i] for i in core_indices]
    core_labels, core_k, core_score, core_x = _cluster_feature_set(core_events)

    # Order clusters deterministically: count descending, then median charge descending.
    cluster_order = []
    for c in range(max(1, core_k)):
        members = [j for j in range(len(core_indices)) if core_labels[j] == c]
        if not members:
            continue
        med_q = float(np.median([core_events[j]["charge_uc"] for j in members]))
        cluster_order.append((c, len(members), med_q, members))
    cluster_order.sort(key=lambda item: (-item[1], -item[2]))

    # Compute cluster centroids for simple confidence estimation.
    centroids = {
        raw_c: core_x[members].mean(axis=0)
        for raw_c, _cnt, _q, members in cluster_order
    }
    ordered_events: List[Dict[str, Any]] = []
    for new_idx, (raw_c, _cnt, _q, members) in enumerate(cluster_order):
        cid = _cluster_id(new_idx)
        for j in members:
            ev = core_events[j]
            ev["cluster"] = cid
            ev["candidate"] = f"candidate_{cid}"
            ev["label_source"] = "waveform_candidate"
            ev["contribution_bucket"] = cid
            own_d = float(np.linalg.norm(core_x[j] - centroids[raw_c]))
            other_ds = [
                float(np.linalg.norm(core_x[j] - centroids[oc]))
                for oc in centroids
                if oc != raw_c
            ]
            if other_ds:
                min_other = min(other_ds)
                denom = own_d + min_other
                conf = (min_other / denom) if denom > 0 else 1.0
            else:
                conf = max(0.0, min(1.0, 1.0 - own_d / (_OUTLIER_Z_MAX * 2.0)))
            ev["confidence"] = round(max(0.0, min(1.0, conf)), 3)
            ordered_events.append(ev)

    return ordered_events, {
        "silhouette": round(float(core_score), 4),
        "cluster_count": len(cluster_order),
    }


def _compute_period_stats(starts_s: Sequence[float]) -> Dict[str, Any]:
    """Compute fundamental period statistics, excluding multi-period gaps."""
    import numpy as np

    if len(starts_s) < 2:
        return {
            "raw_intervals": 0,
            "complete_periods": 0,
            "period_mean_ms": None,
            "period_median_ms": None,
            "period_p05_ms": None,
            "period_p95_ms": None,
            "period_jitter_std_ms": None,
        }
    diffs_ms = np.diff(np.asarray(starts_s, dtype=np.float64)) * 1000.0
    raw_med = float(np.median(diffs_ms))
    fundamental = diffs_ms[
        (diffs_ms >= _PERIOD_FUNDAMENTAL_LOW * raw_med)
        & (diffs_ms <= _PERIOD_FUNDAMENTAL_HIGH * raw_med)
    ]
    if fundamental.size == 0:
        fundamental = diffs_ms
    return {
        "raw_intervals": int(diffs_ms.size),
        "complete_periods": int(fundamental.size),
        "period_mean_ms": float(np.mean(fundamental)),
        "period_median_ms": float(np.median(fundamental)),
        "period_p05_ms": float(np.percentile(fundamental, 5)),
        "period_p95_ms": float(np.percentile(fundamental, 95)),
        "period_jitter_std_ms": float(np.std(fundamental)),
    }


def evaluate_quality(
    samples_ua: Any,
    sample_rate_hz: int,
    *,
    elapsed_s: Optional[float] = None,
    dropped: Optional[bool] = None,
    gaps: Sequence[Tuple[float, float]] = (),
    saturation_ua: float = DEFAULT_SATURATION_UA,
) -> Dict[str, Any]:
    """Evaluate sample completeness, non-finite values, gaps, and saturation."""
    import numpy as np

    arr = np.asarray(samples_ua, dtype=np.float64)
    rate = int(sample_rate_hz)
    total = int(arr.size)
    finite_mask = np.isfinite(arr)
    valid = int(np.sum(finite_mask))
    non_finite = total - valid
    saturated = (
        int(np.sum(arr[finite_mask] >= float(saturation_ua))) if valid > 0 else 0
    )
    gap_count = len(gaps)
    gap_duration_s = float(sum(float(d) for _s, d in gaps))
    warnings: List[str] = []

    sample_ratio: Optional[float] = None
    expected_samples: Optional[int] = None
    if elapsed_s is not None and rate > 0:
        el = max(0.0, float(elapsed_s))
        if math.isfinite(el) and el > 0:
            expected_samples = int(round(el * rate))
            if expected_samples > 0:
                sample_ratio = valid / float(expected_samples)
                if not (
                    MIN_SAMPLE_RATIO * expected_samples
                    <= valid
                    <= MAX_SAMPLE_RATIO * expected_samples + MAX_TAIL_S * rate
                ):
                    warnings.append(
                        f"sample count {valid} outside expected range around "
                        f"{expected_samples} for {el:.3f} s"
                    )

    if dropped is True:
        warnings.append("frame counter reported dropped samples")
    if non_finite > 0:
        warnings.append(
            f"{non_finite} non-finite sample(s) excluded from statistics"
        )
    if gap_count > 0:
        warnings.append(
            f"{gap_count} timestamp gap(s) totaling {gap_duration_s:.6f} s "
            "(not zero-filled)"
        )
    if saturated > 0:
        warnings.append(
            f"{saturated} sample(s) reached saturation threshold "
            f"{saturation_ua:g} uA"
        )
    if valid == 0:
        warnings.append("no finite samples available")

    quality_ok = (
        valid > 0
        and non_finite == 0
        and dropped is not True
        and gap_count == 0
        and saturated == 0
        and (
            sample_ratio is None
            or (
                expected_samples is not None
                and MIN_SAMPLE_RATIO * expected_samples
                <= valid
                <= MAX_SAMPLE_RATIO * expected_samples
                + MAX_TAIL_S * rate
            )
        )
    )
    return {
        "quality_ok": quality_ok,
        "total_samples": total,
        "valid_samples": valid,
        "non_finite_samples": non_finite,
        "saturated_samples": saturated,
        "saturation_ua": float(saturation_ua),
        "dropped": dropped,
        "gap_count": gap_count,
        "gap_duration_s": gap_duration_s,
        "expected_samples": expected_samples,
        "sample_ratio": sample_ratio,
        "warnings": warnings,
    }


def analyze_trace(
    trace: Any,
    *,
    from_s: Optional[float] = None,
    to_s: Optional[float] = None,
    voltage_mv: Optional[int] = None,
    ref_voltage_mv: Optional[int] = None,
    detect_events: bool = False,
    threshold_ua: float = 100.0,
    low_threshold_ua: Optional[float] = None,
    merge_gap_ms: float = 1.0,
    min_width_ms: float = 0.0,
    adaptive_offset_ua: Optional[float] = None,
    detect_spikes: bool = False,
    spike_threshold_ma: float = 100.0,
    filter_spikes: bool = False,
    marks: Sequence[Mapping[str, Any]] = (),
    channel_labels: Optional[Mapping[str, str]] = None,
) -> Dict[str, Any]:
    """Compute unified statistics, optional events/clusters, and spike reports."""
    import numpy as np

    rate = int(trace.sample_rate_hz)
    if rate <= 0:
        raise ValueError(f"sample_rate_hz must be positive, got {rate!r}")
    all_samples = np.asarray(trace.samples_ua, dtype=np.float64)
    n_total = int(all_samples.size)
    if n_total == 0:
        raise ValueError("trace contains zero samples")

    start_idx, end_idx = _slice_bounds(n_total, rate, from_s, to_s)
    seg = all_samples[start_idx:end_idx]
    seg_logic = (
        np.asarray(trace.logic, dtype=np.uint8)[start_idx:end_idx]
        if getattr(trace, "logic", None) is not None
        else None
    )
    v_mv = _validate_voltage_mv(voltage_mv)
    ref_mv = _validate_voltage_mv(ref_voltage_mv)
    _validate_finite_non_negative(merge_gap_ms, "merge_gap_ms")
    _validate_finite_non_negative(min_width_ms, "min_width_ms")
    if not math.isfinite(float(threshold_ua)):
        raise ValueError(f"threshold_ua must be finite, got {threshold_ua!r}")
    if adaptive_offset_ua is not None and not math.isfinite(float(adaptive_offset_ua)):
        raise ValueError(
            f"adaptive_offset_ua must be finite, got {adaptive_offset_ua!r}"
        )
    if low_threshold_ua is not None and not math.isfinite(float(low_threshold_ua)):
        raise ValueError(
            f"low_threshold_ua must be finite, got {low_threshold_ua!r}"
        )
    try:
        spike_thr_ma_val = _validate_finite_positive(
            spike_threshold_ma, "spike_threshold_ma"
        )
    except TypeError as exc:
        raise ValueError(
            f"spike_threshold_ma must be positive finite, got {spike_threshold_ma!r}"
        ) from exc

    valid = np.isfinite(seg)
    valid_vals = seg[valid]
    valid_count = int(valid_vals.size)
    if valid_count == 0:
        raise ValueError("analysis window contains no finite samples")

    t0_s = start_idx / float(rate)
    t1_s = end_idx / float(rate)
    total_duration_s = (end_idx - start_idx) / float(rate)
    valid_duration_s = valid_count / float(rate)

    # Filter trace gaps overlapping [t0_s, t1_s].
    clipped_gaps: List[Tuple[float, float]] = []
    for gs, gd in getattr(trace, "gaps", ()):
        ge = float(gs) + float(gd)
        ov_s = max(t0_s, float(gs))
        ov_e = min(t1_s, ge)
        if ov_e > ov_s:
            clipped_gaps.append((ov_s, ov_e - ov_s))

    quality = evaluate_quality(seg, rate, gaps=clipped_gaps)

    total_sum_ua = float(np.sum(valid_vals))
    mean_ua = total_sum_ua / float(valid_count)
    min_ua = float(np.min(valid_vals))
    max_ua = float(np.max(valid_vals))
    p50_ua, p95_ua, p99_ua = (
        float(v) for v in np.percentile(valid_vals, [50, 95, 99])
    )
    rms_ua = float(np.sqrt(np.mean(valid_vals * valid_vals)))
    charge_uc = total_sum_ua / float(rate)
    charge_uah = charge_uc / 3600.0
    voltage_v = (v_mv / 1000.0) if v_mv is not None else None
    energy_uj = (voltage_v * charge_uc) if voltage_v is not None else None
    energy_uwh = (energy_uj / 3600.0) if energy_uj is not None else None
    mean_power_uw = (voltage_v * mean_ua) if voltage_v is not None else None
    equiv_current_ua_at_ref = (
        (mean_ua * float(v_mv) / float(ref_mv))
        if (v_mv is not None and ref_mv is not None)
        else None
    )

    result: Dict[str, Any] = {
        "source_format": getattr(trace, "source_format", "unknown"),
        "source_path": getattr(trace, "source_path", ""),
        "sample_rate_hz": rate,
        "is_binned": bool(getattr(trace, "is_binned", False)),
        "bin_period_s": getattr(trace, "bin_period_s", None),
        "provenance_notes": list(getattr(trace, "provenance_notes", ())),
        "from_s": t0_s,
        "to_s": t1_s,
        "samples": int(seg.size),
        "valid_samples": valid_count,
        "total_duration_s": total_duration_s,
        "valid_duration_s": valid_duration_s,
        "voltage_mv": v_mv,
        "voltage_known": v_mv is not None,
        "ref_voltage_mv": ref_mv,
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
        "mean_power_uw": mean_power_uw,
        "equiv_current_ua_at_ref": equiv_current_ua_at_ref,
        "quality": quality,
        "analysis_params": {
            "from_s": from_s,
            "to_s": to_s,
            "threshold_ua": float(threshold_ua),
            "low_threshold_ua": (
                float(low_threshold_ua) if low_threshold_ua is not None else None
            ),
            "merge_gap_ms": float(merge_gap_ms),
            "min_width_ms": float(min_width_ms),
            "adaptive_offset_ua": (
                float(adaptive_offset_ua)
                if adaptive_offset_ua is not None
                else None
            ),
            "detect_events": bool(detect_events),
            "detect_spikes": bool(detect_spikes),
            "spike_threshold_ma": spike_thr_ma_val,
            "filter_spikes": bool(filter_spikes),
        },
    }

    if detect_events:
        high_thr = float(threshold_ua)
        if adaptive_offset_ua is not None:
            baseline_est = float(np.percentile(valid_vals, 25))
            high_thr = baseline_est + float(adaptive_offset_ua)
        low_thr = float(low_threshold_ua) if low_threshold_ua is not None else None
        if low_thr is not None and low_thr > high_thr:
            raise ValueError(
                f"low_threshold_ua ({low_thr}) must be <= effective "
                f"threshold_ua ({high_thr})"
            )
        result["analysis_params"]["effective_threshold_ua"] = high_thr

        windows = _segment_events(
            seg,
            valid,
            rate,
            high_threshold_ua=high_thr,
            low_threshold_ua=low_thr,
            merge_gap_ms=float(merge_gap_ms),
            min_width_ms=float(min_width_ms),
        )
        event_mask = np.zeros(seg.size, dtype=bool)
        for s, e in windows:
            event_mask[s:e] = True

        base_vals = seg[valid & (~event_mask)]
        if base_vals.size > 0:
            base_mean_ua = float(np.mean(base_vals))
            base_p50_ua, base_p95_ua, base_p99_ua = (
                float(v) for v in np.percentile(base_vals, [50, 95, 99])
            )
            base_duration_s = float(base_vals.size) / float(rate)
            non_event_contrib_ua = float(np.sum(base_vals)) / float(valid_count)
        else:
            base_mean_ua = 0.0
            base_p50_ua = 0.0
            base_p95_ua = 0.0
            base_p99_ua = 0.0
            base_duration_s = 0.0
            non_event_contrib_ua = 0.0

        norm_labels: Dict[int, str] = {}
        if channel_labels:
            for key, label in channel_labels.items():
                text = str(key).strip().upper()
                try:
                    ch_idx = int(text[1:]) if text.startswith("D") else int(text)
                except ValueError as exc:
                    raise ValueError(
                        f"invalid digital channel label key {key!r} (expected D0..D7 or 0..7)"
                    ) from exc
                if not 0 <= ch_idx <= 7:
                    raise ValueError(
                        f"digital channel label key {key!r} out of range D0..D7"
                    )
                norm_labels[ch_idx] = str(label)

        events: List[Dict[str, Any]] = []
        for idx, (s, e) in enumerate(windows):
            ev_slice = seg[s:e]
            ev_sum = float(np.sum(ev_slice))
            ev_n = e - s
            ev_dur_s = ev_n / float(rate)
            ev_dur_ms = ev_dur_s * 1000.0
            ev_mean = ev_sum / float(ev_n)
            ev_peak = float(np.max(ev_slice))
            ev_q_uc = ev_sum / float(rate)
            ev_inc_q_uc = (ev_sum - base_mean_ua * ev_n) / float(rate)
            ev_e_uj = (voltage_v * ev_q_uc) if voltage_v is not None else None
            trunc_s = (s == 0) or (not bool(valid[s - 1]))
            trunc_e = (e == seg.size) or (not bool(valid[e]))
            truncated = trunc_s or trunc_e
            digital_edges: List[str] = []
            if seg_logic is not None:
                lo_i = max(0, s - 1)
                hi_i = min(seg.size, e + 1)
                win_logic = seg_logic[lo_i:hi_i]
                if win_logic.size >= 2:
                    changed = int(
                        np.bitwise_or.reduce(win_logic[1:] ^ win_logic[:-1])
                    )
                    for ch in range(8):
                        if (changed >> ch) & 1:
                            digital_edges.append(f"D{ch}")
            ev_t0 = (start_idx + s) / float(rate)
            ev_t1 = (start_idx + e) / float(rate)
            nearby_marks = [
                str(m.get("name", ""))
                for m in marks
                if isinstance(m.get("time_s"), (int, float))
                and not isinstance(m.get("time_s"), bool)
                and ev_t0 - 0.05 <= float(m["time_s"]) <= ev_t1 + 0.05
            ]
            events.append(
                {
                    "event_id": idx + 1,
                    "start_s": ev_t0,
                    "end_s": ev_t1,
                    "duration_ms": ev_dur_ms,
                    "period_ms": None,
                    "mean_ua": ev_mean,
                    "peak_ua": ev_peak,
                    "charge_uc": ev_q_uc,
                    "incremental_charge_uc": ev_inc_q_uc,
                    "energy_uj": ev_e_uj,
                    "truncated_start": trunc_s,
                    "truncated_end": trunc_e,
                    "truncated": truncated,
                    "overlapped": False,
                    "cluster": "truncated" if truncated else "unknown",
                    "candidate": "truncated" if truncated else "unknown",
                    "label_source": "truncated" if truncated else "unknown",
                    "confidence": 0.0,
                    "start_sample": start_idx + s,
                    "end_sample": start_idx + e,
                    "digital_edges": digital_edges,
                    "nearby_marks": nearby_marks,
                    "contribution_bucket": "truncated" if truncated else "unknown",
                    "_sum_ua": ev_sum,
                }
            )

        _classify_events(events)

        # Assign cluster stats and per-event inter-start period_ms.
        by_cluster: Dict[str, List[Dict[str, Any]]] = {}
        for ev in events:
            if not ev["truncated"]:
                by_cluster.setdefault(ev["cluster"], []).append(ev)

        clusters_out: List[Dict[str, Any]] = []
        bucket_sum_ua: Dict[str, float] = {}
        for ev in events:
            b = ev.pop("contribution_bucket")
            s_ua = ev.pop("_sum_ua")
            bucket_sum_ua[b] = bucket_sum_ua.get(b, 0.0) + s_ua

        # Correlate digital channel labels with clusters when >= 70% match.
        for cname in sorted(by_cluster):
            evs = by_cluster[cname]
            evs.sort(key=lambda item: item["start_s"])
            for prev_ev, cur_ev in zip(evs, evs[1:]):
                cur_ev["period_ms"] = (
                    (cur_ev["start_s"] - prev_ev["start_s"]) * 1000.0
                )

            label_name = cname
            label_source = evs[0]["label_source"]
            # Pick the highest-hit-rate digital channel (tie-break by channel index).
            if cname not in ("overlapped", "unknown") and norm_labels:
                best_match: Optional[Tuple[float, int, str]] = None
                for ch_idx in sorted(norm_labels):
                    ch_tag = f"D{ch_idx}"
                    hits = sum(1 for item in evs if ch_tag in item["digital_edges"])
                    ratio = hits / float(len(evs))
                    if ratio >= _DIGITAL_CORRELATION_MIN:
                        if best_match is None or ratio > best_match[0]:
                            best_match = (ratio, ch_idx, norm_labels[ch_idx])
                if best_match is not None:
                    _ratio, ch_idx, label_name = best_match
                    label_source = f"digital:D{ch_idx}"
                    for item in evs:
                        item["candidate"] = label_name
                        item["label_source"] = label_source

            widths = [item["duration_ms"] for item in evs]
            means = [item["mean_ua"] for item in evs]
            peaks = [item["peak_ua"] for item in evs]
            charges = [item["charge_uc"] for item in evs]
            inc_charges = [item["incremental_charge_uc"] for item in evs]
            p_stats = _compute_period_stats([item["start_s"] for item in evs])
            contrib_ua = bucket_sum_ua.get(cname, 0.0) / float(valid_count)
            clusters_out.append(
                {
                    "cluster": cname,
                    "candidate": (
                        f"candidate_{cname}"
                        if label_source == "waveform_candidate"
                        else label_name
                    ),
                    "label_source": label_source,
                    "count": len(evs),
                    "duration_mean_ms": float(np.mean(widths)),
                    "duration_median_ms": float(np.median(widths)),
                    "mean_ua": float(np.mean(means)),
                    "peak_ua": float(np.mean(peaks)),
                    "charge_mean_uc": float(np.mean(charges)),
                    "charge_median_uc": float(np.median(charges)),
                    "incremental_charge_mean_uc": float(np.mean(inc_charges)),
                    "total_charge_uc": float(sum(charges)),
                    "energy_mean_uj": (
                        (voltage_v * float(np.mean(charges)))
                        if voltage_v is not None
                        else None
                    ),
                    "contribution_ua": contrib_ua,
                    **p_stats,
                }
            )

        reconciled_mean_ua = non_event_contrib_ua + sum(
            val / float(valid_count) for val in bucket_sum_ua.values()
        )
        truncated_count = sum(1 for ev in events if ev["truncated"])
        overlapped_count = sum(1 for ev in events if ev["overlapped"])
        result["base_mean_ua"] = base_mean_ua
        result["base_p50_ua"] = base_p50_ua
        result["base_p95_ua"] = base_p95_ua
        result["base_p99_ua"] = base_p99_ua
        result["base_duration_s"] = base_duration_s
        result["base_share"] = (
            base_duration_s / valid_duration_s if valid_duration_s > 0 else 0.0
        )
        result["non_event_contribution_ua"] = non_event_contrib_ua
        result["event_count"] = len(events)
        result["truncated_event_count"] = truncated_count
        result["overlapped_event_count"] = overlapped_count
        result["truncated_contribution_ua"] = (
            bucket_sum_ua.get("truncated", 0.0) / float(valid_count)
        )
        result["clusters"] = clusters_out
        result["events"] = events
        result["reconciled_mean_ua"] = reconciled_mean_ua
        result["reconciliation_error_ua"] = abs(reconciled_mean_ua - mean_ua)

    if detect_spikes or filter_spikes:
        spike_thr_ua = float(spike_threshold_ma) * 1000.0
        spike_mask = valid & (seg >= spike_thr_ua)
        spike_runs = _find_contiguous_runs(spike_mask)
        spikes: List[Dict[str, Any]] = []
        for s, e in spike_runs:
            sl = seg[s:e]
            rel_peak = int(np.argmax(sl))
            spk_sum = float(np.sum(sl))
            spikes.append(
                {
                    "start_s": (start_idx + s) / float(rate),
                    "end_s": (start_idx + e) / float(rate),
                    "peak_s": (start_idx + s + rel_peak) / float(rate),
                    "duration_ms": ((e - s) / float(rate)) * 1000.0,
                    "samples": int(e - s),
                    "peak_ma": float(sl[rel_peak]) / 1000.0,
                    "charge_uc": spk_sum / float(rate),
                    "contribution_ua": spk_sum / float(valid_count),
                    "start_sample": start_idx + s,
                    "end_sample": start_idx + e,
                }
            )
        result["spikes"] = spikes
        result["spike_count"] = len(spikes)
        if filter_spikes:
            kept_mask = valid & (~spike_mask)
            kept_vals = seg[kept_mask]
            affected = int(np.sum(spike_mask))
            if kept_vals.size > 0:
                filt_mean = float(np.mean(kept_vals))
                filt_max = float(np.max(kept_vals))
                filt_q = float(np.sum(kept_vals)) / float(rate)
                filt_e = (voltage_v * filt_q) if voltage_v is not None else None
            else:
                filt_mean = None
                filt_max = None
                filt_q = None
                filt_e = None
            result["filtered"] = {
                "rule": f"exclude samples >= {spike_thr_ma_val:g} mA",
                "affected_samples": affected,
                "affected_ratio": affected / float(valid_count),
                "duration_s": float(kept_vals.size) / float(rate),
                "mean_ua": filt_mean,
                "max_ua": filt_max,
                "charge_uc": filt_q,
                "energy_uj": filt_e,
            }

    return result


def export_events_csv(events: Sequence[Mapping[str, Any]], path: str) -> str:
    """Export detected event windows to CSV with raw sample indices."""
    with open(path, "w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(
            handle,
            fieldnames=_EVENTS_CSV_FIELDS,
            extrasaction="ignore",
            lineterminator="\n",
        )
        writer.writeheader()
        for ev in events:
            row = {key: ev.get(key) for key in _EVENTS_CSV_FIELDS}
            writer.writerow(row)
    return path


def probe_trace(
    samples_ua: Any,
    sample_rate_hz: int,
    *,
    elapsed_s: Optional[float] = None,
    dropped: Optional[bool] = None,
    threshold_ua: float = 100.0,
    merge_gap_ms: float = 1.0,
    min_ua: Optional[float] = None,
    max_ua: Optional[float] = None,
    expect_pulses: Optional[int] = None,
) -> Dict[str, Any]:
    """Run a quick load/activity sanity check without blaming firmware."""
    import numpy as np

    arr = np.asarray(samples_ua, dtype=np.float64)
    rate = int(sample_rate_hz)
    if rate <= 0:
        raise ValueError(f"sample_rate_hz must be positive, got {sample_rate_hz!r}")
    if not math.isfinite(float(threshold_ua)):
        raise ValueError(f"threshold_ua must be finite, got {threshold_ua!r}")
    _validate_finite_non_negative(merge_gap_ms, "merge_gap_ms")
    valid = np.isfinite(arr)
    vals = arr[valid]
    quality = evaluate_quality(arr, rate, elapsed_s=elapsed_s, dropped=dropped)
    if vals.size == 0:
        return {
            "verdict": "quality_warning",
            "mean_ua": None,
            "median_ua": None,
            "min_ua": None,
            "max_ua": None,
            "pulse_count": 0,
            "median_period_ms": None,
            "quality": quality,
            "notes": ["no finite samples received during probe"],
        }

    mean_ua = float(np.mean(vals))
    median_ua = float(np.median(vals))
    min_val = float(np.min(vals))
    max_val = float(np.max(vals))
    runs = _segment_events(
        arr,
        valid,
        rate,
        high_threshold_ua=float(threshold_ua),
        low_threshold_ua=None,
        merge_gap_ms=float(merge_gap_ms),
        min_width_ms=0.0,
    )
    starts_s = [s / float(rate) for s, _e in runs]
    p_stats = _compute_period_stats(starts_s)
    notes: List[str] = []
    verdict = "ok"

    if not quality["quality_ok"]:
        verdict = "quality_warning"
        notes.extend(quality["warnings"])
    if min_ua is not None and mean_ua < float(min_ua):
        if verdict == "ok":
            verdict = "suspect_no_load"
        notes.append(
            f"mean current {mean_ua:.3f} uA is below expected minimum "
            f"{float(min_ua):g} uA (possible open load or supply issue)"
        )
    if max_ua is not None and mean_ua > float(max_ua):
        if verdict == "ok":
            verdict = "out_of_range"
        notes.append(
            f"mean current {mean_ua:.3f} uA exceeds expected maximum "
            f"{float(max_ua):g} uA"
        )
    if expect_pulses is not None and len(runs) < int(expect_pulses):
        if verdict == "ok":
            verdict = "out_of_range"
        notes.append(
            f"detected {len(runs)} pulse(s) above {float(threshold_ua):g} uA, "
            f"fewer than expected {int(expect_pulses)}"
        )

    return {
        "verdict": verdict,
        "mean_ua": mean_ua,
        "median_ua": median_ua,
        "min_ua": min_val,
        "max_ua": max_val,
        "pulse_count": len(runs),
        "median_period_ms": p_stats["period_median_ms"],
        "sample_rate_hz": rate,
        "samples": int(arr.size),
        "duration_s": float(vals.size) / float(rate) if rate > 0 else 0.0,
        "quality": quality,
        "notes": notes,
    }


def _extract_condition(item: Mapping[str, Any], key: str) -> Any:
    if key in item:
        return item.get(key)
    meta = item.get("metadata")
    if isinstance(meta, Mapping) and key in meta:
        return meta.get(key)
    quality = item.get("quality")
    if isinstance(quality, Mapping) and key in quality:
        return quality.get(key)
    params = item.get("analysis_params")
    if isinstance(params, Mapping) and key in params:
        return params.get(key)
    return None


def _is_real_number(val: Any) -> bool:
    return (
        isinstance(val, (int, float))
        and not isinstance(val, bool)
        and (not isinstance(val, float) or math.isfinite(val))
    )


def _norm_condition_value(val: Any) -> Any:
    if isinstance(val, bool) or val is None:
        return val
    if isinstance(val, (int, float)):
        return float(val)
    return repr(val)


def compare_results(
    items: Sequence[Mapping[str, Any]],
    *,
    ref_voltage_mv: Optional[int] = None,
) -> Dict[str, Any]:
    """Compare multiple measurement/analysis summaries and warn on mismatches."""
    if not items:
        raise ValueError("compare_results requires at least one item")
    ref_mv = _validate_voltage_mv(ref_voltage_mv)
    base_mean = items[0].get("mean_ua")
    condition_keys = (
        "voltage_mv",
        "sample_rate_hz",
        "is_binned",
        "board",
        "sleep_mode",
        "supply_node",
        "calibrated",
        "dropped",
        "quality_ok",
        "threshold_ua",
        "effective_threshold_ua",
        "low_threshold_ua",
        "merge_gap_ms",
        "min_width_ms",
        "adaptive_offset_ua",
        "filter_spikes",
        "spike_threshold_ma",
    )

    mismatches: List[Dict[str, Any]] = []
    warnings: List[str] = []
    for key in condition_keys:
        values = [_extract_condition(item, key) for item in items]
        normalized = [_norm_condition_value(v) for v in values]
        if len(set(normalized)) > 1:
            mismatches.append({"condition": key, "values": values})
            warnings.append(f"condition mismatch on {key}: {values}")

    rows: List[Dict[str, Any]] = []
    for idx, item in enumerate(items):
        mean_ua = item.get("mean_ua")
        v_mv = _extract_condition(item, "voltage_mv")
        delta_ua = None
        delta_pct = None
        if (
            idx > 0
            and _is_real_number(mean_ua)
            and _is_real_number(base_mean)
        ):
            delta_ua = float(mean_ua) - float(base_mean)
            if base_mean != 0:
                delta_pct = (delta_ua / float(base_mean)) * 100.0
        equiv_ua = None
        if (
            ref_mv is not None
            and _is_real_number(mean_ua)
            and _is_real_number(v_mv)
            and float(v_mv) > 0
        ):
            equiv_ua = float(mean_ua) * float(v_mv) / float(ref_mv)
        charge_uc = item.get("charge_uc")
        if charge_uc is None and _is_real_number(item.get("charge_uah")):
            # Convert microamp-hours to microcoulombs (1 uAh = 3600 uC).
            charge_uc = float(item["charge_uah"]) * 3600.0
        energy_uj = item.get("energy_uj")
        if energy_uj is None and _is_real_number(item.get("energy_uwh")):
            # Convert microwatt-hours to microjoules (1 uWh = 3600 uJ).
            energy_uj = float(item["energy_uwh"]) * 3600.0
        rows.append(
            {
                "label": str(
                    item.get("name")
                    or item.get("source_path")
                    or f"item_{idx + 1}"
                ),
                "voltage_mv": v_mv,
                "sample_rate_hz": _extract_condition(item, "sample_rate_hz"),
                "is_binned": _extract_condition(item, "is_binned"),
                "mean_ua": mean_ua,
                "base_mean_ua": item.get("base_mean_ua"),
                "p99_ua": item.get("p99_ua"),
                "max_ua": item.get("max_ua"),
                "charge_uc": charge_uc,
                "energy_uj": energy_uj,
                "equiv_current_ua_at_ref": equiv_ua,
                "delta_ua_vs_first": delta_ua,
                "delta_pct_vs_first": delta_pct,
                "event_count": item.get("event_count"),
                "quality_ok": _extract_condition(item, "quality_ok"),
            }
        )

    return {
        "ref_voltage_mv": ref_mv,
        "count": len(rows),
        "rows": rows,
        "mismatches": mismatches,
        "warnings": warnings,
    }


def export_comparison_csv(comparison: Mapping[str, Any], path: str) -> str:
    """Export :func:`compare_results` rows to a CSV file."""
    rows = comparison.get("rows") or []
    fieldnames = (
        "label",
        "voltage_mv",
        "sample_rate_hz",
        "is_binned",
        "mean_ua",
        "base_mean_ua",
        "p99_ua",
        "max_ua",
        "charge_uc",
        "energy_uj",
        "equiv_current_ua_at_ref",
        "delta_ua_vs_first",
        "delta_pct_vs_first",
        "event_count",
        "quality_ok",
    )
    with open(path, "w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(
            handle,
            fieldnames=fieldnames,
            extrasaction="ignore",
            lineterminator="\n",
        )
        writer.writeheader()
        for row in rows:
            writer.writerow({key: row.get(key) for key in fieldnames})
    return path


__all__ = [
    "DEFAULT_SATURATION_UA",
    "analyze_trace",
    "compare_results",
    "evaluate_quality",
    "export_comparison_csv",
    "export_events_csv",
    "probe_trace",
]
