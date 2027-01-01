# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Tests for :mod:`lab.instruments.ppk2.analysis` using synthetic waveforms."""

from __future__ import annotations

import csv
import math
import os
import unittest

import numpy as np

from _support import InstrumentTestCase
from lab.instruments.ppk2.analysis import analyze_trace
from lab.instruments.ppk2.analysis import compare_results
from lab.instruments.ppk2.analysis import evaluate_quality
from lab.instruments.ppk2.analysis import export_comparison_csv
from lab.instruments.ppk2.analysis import export_events_csv
from lab.instruments.ppk2.analysis import probe_trace
from lab.instruments.ppk2.file import LoadedTrace


def _add_pulses(buf, rate, start_s, period_s, count, width_ms, amp_ua):
    width_n = int(round((width_ms / 1000.0) * rate))
    for i in range(count):
        s = int(round((start_s + i * period_s) * rate))
        e = min(buf.size, s + width_n)
        if s < buf.size and e > s:
            buf[s:e] += amp_ua - 4.0


class TestAnalysisEvents(InstrumentTestCase):
    def test_three_event_drifting_waveform_acceptance(self):
        rate = 100_000
        duration_s = 60.82
        n = int(round(duration_s * rate))
        samples = np.full(n, 4.0, dtype=np.float32)

        # Match the real-board reference scenario from the proposal:
        # 61x GPIO (4.04 ms, 2.01 mA, 1003.92 ms period)
        # 60x BLE  (7.12 ms, 1.00 mA, 1000.01 ms period)
        # 28x unk  (6.16 ms, 0.50 mA, 2200.35 ms period)
        _add_pulses(samples, rate, 0.15, 1.00392, 61, 4.04, 2010.0)
        _add_pulses(samples, rate, 0.45, 1.00001, 60, 7.12, 1000.0)
        _add_pulses(samples, rate, 0.80, 2.20035, 28, 6.16, 500.0)

        trace = LoadedTrace(
            samples_ua=samples,
            sample_rate_hz=rate,
            logic=None,
            source_format="raw",
            source_path="synth.raw",
        )
        res = analyze_trace(
            trace,
            voltage_mv=3800,
            detect_events=True,
            threshold_ua=100.0,
            merge_gap_ms=1.0,
        )

        self.assertTrue(res["quality"]["quality_ok"])
        self.assertAlmostEqual(res["base_mean_ua"], 4.0, places=2)
        self.assertLess(res["reconciliation_error_ua"], 1e-4)
        self.assertTrue(res["voltage_known"])
        self.assertIsNotNone(res["energy_uj"])

        clusters = {
            c["cluster"]: c
            for c in res["clusters"]
            if c["cluster"] not in ("overlapped", "unknown")
        }
        self.assertEqual(len(clusters), 3, res["clusters"])
        self.assertEqual(sorted(clusters.keys()), ["A", "B", "C"])

        # Match clusters by mean amplitude rather than assuming sort tiebreaks.
        by_amp = sorted(clusters.values(), key=lambda c: c["mean_ua"], reverse=True)
        gpio, ble, unk = by_amp
        self.assertGreaterEqual(gpio["count"], 58)
        self.assertAlmostEqual(gpio["period_median_ms"], 1003.92, delta=1.5)
        self.assertAlmostEqual(gpio["duration_mean_ms"], 4.04, delta=0.1)
        self.assertAlmostEqual(gpio["charge_mean_uc"], 8.12, delta=0.2)

        self.assertGreaterEqual(ble["count"], 57)
        self.assertAlmostEqual(ble["period_median_ms"], 1000.01, delta=1.5)
        self.assertAlmostEqual(ble["duration_mean_ms"], 7.12, delta=0.1)
        self.assertAlmostEqual(ble["charge_mean_uc"], 7.12, delta=0.2)

        self.assertGreaterEqual(unk["count"], 25)
        self.assertAlmostEqual(unk["period_median_ms"], 2200.35, delta=2.0)
        self.assertAlmostEqual(unk["duration_mean_ms"], 6.16, delta=0.1)
        self.assertAlmostEqual(unk["charge_mean_uc"], 3.08, delta=0.15)

        csv_path = os.path.join(self.root, "events.csv")
        export_events_csv(res["events"], csv_path)
        with open(csv_path, "r", encoding="utf-8") as handle:
            rows = list(csv.DictReader(handle))
        self.assertEqual(len(rows), res["event_count"])
        first_idx = int(rows[0]["start_sample"])
        self.assertGreaterEqual(float(samples[first_idx]), 100.0)

    def test_overlap_detection_and_truncated_events(self):
        rate = 10_000
        samples = np.full(50_000, 5.0, dtype=np.float32)  # 5 s
        # Truncated event at start and end.
        samples[:20] = 500.0
        samples[-20:] = 500.0
        # 10 clean events of 5 ms @ 1000 uA.
        for i in range(10):
            s = 3000 + i * 4000
            samples[s : s + 50] = 1000.0
        # One overlapped double-wide high-charge event.
        samples[25000:25120] = 1200.0
        trace = LoadedTrace(samples, rate, None, "raw", "ov.raw")
        res = analyze_trace(
            trace, detect_events=True, threshold_ua=100.0, merge_gap_ms=1.0
        )
        self.assertEqual(res["truncated_event_count"], 2)
        self.assertEqual(res["overlapped_event_count"], 1)
        self.assertLess(res["reconciliation_error_ua"], 1e-4)

    def test_digital_channel_correlation_and_hysteresis(self):
        rate = 10_000
        samples = np.full(10_000, 10.0, dtype=np.float32)
        logic = np.zeros(10_000, dtype=np.uint8)
        for i in range(5):
            s = 1000 + i * 1500
            samples[s : s + 20] = 500.0
            samples[s + 20 : s + 40] = 80.0  # stays above low threshold 50 uA
            logic[s : s + 40] = 0x01
        trace = LoadedTrace(samples, rate, logic, "raw", "dig.raw")
        res = analyze_trace(
            trace,
            detect_events=True,
            threshold_ua=200.0,
            low_threshold_ua=50.0,
            merge_gap_ms=0.0,
            channel_labels={"D0": "gpio_irq"},
        )
        self.assertEqual(res["event_count"], 5)
        self.assertAlmostEqual(res["events"][0]["duration_ms"], 4.0, places=2)
        self.assertEqual(res["clusters"][0]["candidate"], "gpio_irq")
        self.assertEqual(res["clusters"][0]["label_source"], "digital:D0")


class TestSpikesQualityAndVoltage(InstrumentTestCase):
    def test_spike_detection_never_deletes_by_default(self):
        rate = 100_000
        samples = np.full(100_000, 10.0, dtype=np.float32)
        samples[19696:19699] = 515_760.0  # 515.76 mA spike
        trace = LoadedTrace(samples, rate, None, "raw", "spk.raw")
        res = analyze_trace(
            trace,
            voltage_mv=3800,
            detect_spikes=True,
            spike_threshold_ma=100.0,
            filter_spikes=True,
        )
        self.assertEqual(res["spike_count"], 1)
        spk = res["spikes"][0]
        self.assertAlmostEqual(spk["peak_ma"], 515.76, places=2)
        self.assertEqual(spk["samples"], 3)
        # Raw stats still include the spike.
        self.assertAlmostEqual(res["max_ua"], 515_760.0, places=1)
        self.assertGreater(res["mean_ua"], 20.0)
        # Filtered stats are reported side-by-side.
        filt = res["filtered"]
        self.assertEqual(filt["affected_samples"], 3)
        self.assertAlmostEqual(filt["mean_ua"], 10.0, places=3)
        self.assertAlmostEqual(filt["max_ua"], 10.0, places=3)

    def test_missing_voltage_keeps_power_and_energy_none(self):
        samples = np.full(1_000, 100.0, dtype=np.float32)
        trace = LoadedTrace(samples, 1_000, None, "raw", "nov.raw")
        res = analyze_trace(trace, voltage_mv=None, ref_voltage_mv=3300)
        self.assertFalse(res["voltage_known"])
        self.assertIsNone(res["energy_uj"])
        self.assertIsNone(res["energy_uwh"])
        self.assertIsNone(res["mean_power_uw"])
        self.assertIsNone(res["equiv_current_ua_at_ref"])

    def test_nan_gap_does_not_dilute_mean_or_merge_events(self):
        rate = 1_000
        samples = np.full(100, 100.0, dtype=np.float32)
        samples[20:25] = 500.0
        samples[25:27] = math.nan  # 2 ms gap
        samples[27:32] = 500.0
        trace = LoadedTrace(
            samples,
            rate,
            None,
            "csv",
            "gap.csv",
            is_binned=True,
            bin_period_s=0.001,
            gaps=((0.025, 0.002),),
        )
        res = analyze_trace(
            trace,
            detect_events=True,
            threshold_ua=200.0,
            merge_gap_ms=5.0,  # wide enough to merge if gap weren't guarded
        )
        self.assertFalse(res["quality"]["quality_ok"])
        self.assertEqual(res["valid_samples"], 98)
        self.assertAlmostEqual(res["valid_duration_s"], 0.098, places=6)
        self.assertEqual(res["event_count"], 2)
        expected_mean = (88 * 100.0 + 10 * 500.0) / 98.0
        self.assertAlmostEqual(res["mean_ua"], expected_mean, places=3)

    def test_evaluate_quality_flags_drop_and_saturation(self):
        q = evaluate_quality(
            [10.0, 1_500_000.0], 1_000, elapsed_s=1.0, dropped=True
        )
        self.assertFalse(q["quality_ok"])
        self.assertEqual(q["saturated_samples"], 1)
        self.assertGreaterEqual(len(q["warnings"]), 2)

        q_nan = evaluate_quality([10.0, math.nan], 1_000)
        self.assertFalse(q_nan["quality_ok"])
        q_inf = evaluate_quality([10.0, math.inf], 1_000)
        self.assertFalse(q_inf["quality_ok"])

    def test_min_width_ms_exact_sample_boundary(self):
        rate = 100_000
        samples = np.full(1_000, 10.0, dtype=np.float32)
        # Exactly 2.1 ms = 210 samples (float (2.1/1000)*100000 > 210.0).
        samples[200:410] = 500.0
        trace = LoadedTrace(samples, rate, None, "raw", "mw.raw")
        res = analyze_trace(
            trace, detect_events=True, threshold_ua=100.0, min_width_ms=2.1
        )
        self.assertEqual(res["event_count"], 1)

    def test_sub_half_mv_voltage_rejected(self):
        trace = LoadedTrace(
            np.full(10, 10.0, dtype=np.float32), 1_000, None, "raw", "v.raw"
        )
        with self.assertRaises(ValueError):
            analyze_trace(trace, voltage_mv=0.4)
        with self.assertRaises(ValueError):
            analyze_trace(trace, voltage_mv=3800, ref_voltage_mv=0.4)

    def test_zero_duration_window_off_sample_boundary_rejected(self):
        trace = LoadedTrace(
            np.full(10, 10.0, dtype=np.float32), 1_000, None, "raw", "z.raw"
        )
        with self.assertRaises(ValueError):
            analyze_trace(trace, from_s=0.0005, to_s=0.0005)

    def test_silhouette_stratified_sampling_alternating_clusters(self):
        from lab.instruments.ppk2.analysis import _silhouette_score

        n = 4000
        labels = np.array([i % 2 for i in range(n)], dtype=np.int64)
        x = np.column_stack(
            [np.where(labels == 0, 0.0, 10.0), np.where(labels == 0, 0.0, 10.0)]
        )
        score = _silhouette_score(x, labels, 2)
        self.assertTrue(math.isfinite(score))
        self.assertGreater(score, 0.99)


class TestProbeAndCompare(InstrumentTestCase):
    def test_probe_empty_load_and_deep_sleep(self):
        empty = probe_trace(
            np.full(1_000, 0.1, dtype=np.float32),
            1_000,
            min_ua=2.0,
            max_ua=100.0,
        )
        self.assertEqual(empty["verdict"], "suspect_no_load")

        sleep = probe_trace(
            np.full(1_000, 2.0, dtype=np.float32),
            1_000,
            min_ua=0.5,
            max_ua=20.0,
        )
        self.assertEqual(sleep["verdict"], "ok")
        self.assertEqual(sleep["pulse_count"], 0)

        missing_pulse = probe_trace(
            np.full(1_000, 5.0, dtype=np.float32),
            1_000,
            expect_pulses=1,
        )
        self.assertEqual(missing_pulse["verdict"], "out_of_range")

        with self.assertRaises(ValueError):
            probe_trace([500.0], 0)

        nan_probe = probe_trace(
            np.asarray([0.1, math.nan], dtype=np.float32), 1_000, min_ua=2.0
        )
        self.assertEqual(nan_probe["verdict"], "quality_warning")

    def test_compare_warns_on_condition_mismatches_and_exports_csv(self):
        a = {
            "name": "standby_3v8",
            "voltage_mv": 3800,
            "sample_rate_hz": 100_000,
            "is_binned": False,
            "mean_ua": 20.0,
            "charge_uc": 200.0,
            "energy_uj": 760.0,
            "quality": {"quality_ok": True},
        }
        b = {
            "name": "deep_3v3_csv",
            "voltage_mv": 3300,
            "sample_rate_hz": 1_000,
            "is_binned": True,
            "mean_ua": 10.0,
            "charge_uc": 100.0,
            "energy_uj": 330.0,
            "quality": {"quality_ok": True},
        }
        comp = compare_results([a, b], ref_voltage_mv=3800)
        mismatched = {m["condition"] for m in comp["mismatches"]}
        self.assertTrue(
            {"voltage_mv", "sample_rate_hz", "is_binned"} <= mismatched
        )
        self.assertAlmostEqual(comp["rows"][1]["delta_ua_vs_first"], -10.0)
        self.assertAlmostEqual(
            comp["rows"][1]["equiv_current_ua_at_ref"],
            10.0 * 3300.0 / 3800.0,
            places=3,
        )
        csv_path = os.path.join(self.root, "compare.csv")
        export_comparison_csv(comp, csv_path)
        with open(csv_path, "r", encoding="utf-8") as handle:
            rows = list(csv.DictReader(handle))
        self.assertEqual(len(rows), 2)
        self.assertEqual(rows[0]["label"], "standby_3v8")

        # int vs float voltage must not be flagged as a mismatch.
        same_v = compare_results(
            [
                {"name": "a", "voltage_mv": 3800, "mean_ua": 10.0},
                {"name": "b", "voltage_mv": 3800.0, "mean_ua": 11.0},
            ]
        )
        self.assertEqual(same_v["mismatches"], [])

        # Differing effective threshold must be flagged.
        diff_thr = compare_results(
            [
                {"name": "a", "analysis_params": {"effective_threshold_ua": 54.0}},
                {"name": "b", "analysis_params": {"effective_threshold_ua": 100.0}},
            ]
        )
        self.assertEqual(
            {m["condition"] for m in diff_thr["mismatches"]},
            {"effective_threshold_ua"},
        )

    def test_compare_converts_live_charge_uah_and_energy_uwh(self):
        live = {
            "name": "live_measure",
            "voltage_mv": 3300,
            "mean_ua": 100.0,
            "charge_uah": 0.5,
            "energy_uwh": 1.65,
        }
        offline = {
            "name": "offline_analysis",
            "voltage_mv": 3300,
            "mean_ua": 100.0,
            "charge_uc": 1800.0,
            "energy_uj": 5940.0,
            "charge_uah": 99.0,  # charge_uc takes precedence
            "energy_uwh": 99.0,  # energy_uj takes precedence
        }
        no_voltage = {
            "name": "no_v",
            "mean_ua": 50.0,
            "charge_uah": None,
            "energy_uwh": None,
        }
        zero_offline = {
            "name": "zero_offline",
            "voltage_mv": 3300,
            "mean_ua": 0.0,
            "charge_uc": 0.0,
            "energy_uj": 0.0,
            "charge_uah": 99.0,
            "energy_uwh": 99.0,
        }
        invalid_live = {
            "name": "invalid_live",
            "mean_ua": 10.0,
            "charge_uah": float("nan"),
            "energy_uwh": float("inf"),
        }
        bool_live = {
            "name": "bool_live",
            "mean_ua": 10.0,
            "charge_uah": True,
            "energy_uwh": False,
        }
        comp = compare_results(
            [live, offline, no_voltage, zero_offline, invalid_live, bool_live]
        )
        self.assertAlmostEqual(comp["rows"][0]["charge_uc"], 1800.0)
        self.assertAlmostEqual(comp["rows"][0]["energy_uj"], 5940.0)
        self.assertAlmostEqual(comp["rows"][1]["charge_uc"], 1800.0)
        self.assertAlmostEqual(comp["rows"][1]["energy_uj"], 5940.0)
        self.assertIsNone(comp["rows"][2]["charge_uc"])
        self.assertIsNone(comp["rows"][2]["energy_uj"])
        self.assertEqual(comp["rows"][3]["charge_uc"], 0.0)
        self.assertEqual(comp["rows"][3]["energy_uj"], 0.0)
        self.assertIsNone(comp["rows"][4]["charge_uc"])
        self.assertIsNone(comp["rows"][4]["energy_uj"])
        self.assertIsNone(comp["rows"][5]["charge_uc"])
        self.assertIsNone(comp["rows"][5]["energy_uj"])


if __name__ == "__main__":
    unittest.main()
