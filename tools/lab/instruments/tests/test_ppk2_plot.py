# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Tests for :mod:`lab.instruments.ppk2.plot` (Pillow + numpy waveform renderer)."""

from __future__ import annotations

import math
import os
import unittest

import numpy as np
from PIL import Image

from _support import InstrumentTestCase
from lab.instruments.ppk2.analysis import analyze_trace
from lab.instruments.ppk2.file import LoadedTrace
from lab.instruments.ppk2.plot import render_plot_bundle
from lab.instruments.ppk2.plot import render_waveform_png


class TestPlot(InstrumentTestCase):
    def _make_trace(self):
        rate = 100_000
        samples = np.full(100_000, 10.0, dtype=np.float32)  # 1.0 s
        logic = np.zeros(100_000, dtype=np.uint8)
        for i in range(4):
            s = 10_000 + i * 20_000
            samples[s : s + 500] = 2000.0
            logic[s : s + 500] = 0x03
        return LoadedTrace(samples, rate, logic, "raw", "test.raw")

    def test_overview_png_dimensions_and_envelope(self):
        trace = self._make_trace()
        out = os.path.join(self.root, "overview.png")
        meta = render_waveform_png(
            trace, out, voltage_mv=3800, width=1000, height=500
        )
        self.assertEqual(meta["width"], 1000)
        self.assertEqual(meta["height"], 500)
        self.assertGreater(meta["bin_width_ms"], 0.0)
        self.assertTrue(os.path.isfile(out))
        with Image.open(out) as img:
            self.assertEqual(img.format, "PNG")
            self.assertEqual(img.size, (1000, 500))
            px = np.asarray(img)
            # Confirm actual blue waveform line pixels were drawn inside the panel.
            blue_mask = (px[:, :, 2] > 180) & (px[:, :, 0] < 80)
            self.assertGreater(int(blue_mask.sum()), 50)

    def test_constant_positive_current_not_clamped_to_top(self):
        trace = LoadedTrace(
            np.full(500, 10.0, dtype=np.float32), 1_000, None, "raw", "flat.raw"
        )
        out = os.path.join(self.root, "flat.png")
        render_waveform_png(trace, out, width=640, height=320)
        with Image.open(out) as img:
            px = np.asarray(img)
        blue_ys = np.where((px[:, :, 2] > 180) & (px[:, :, 0] < 80))[0]
        self.assertGreater(blue_ys.size, 50)
        # Top border of plot panel is at y=58; constant 10 uA must not sit on top.
        self.assertGreater(float(np.median(blue_ys)), 75.0)

    def test_narrow_digital_pulse_preserved_when_downsampled(self):
        rate = 100_000
        samples = np.full(100_000, 10.0, dtype=np.float32)
        logic = np.zeros(100_000, dtype=np.uint8)
        logic[50_000:50_010] = 0x01  # 10-sample pulse inside a multi-sample column
        trace = LoadedTrace(samples, rate, logic, "raw", "narrow.raw")
        out = os.path.join(self.root, "narrow.png")
        render_waveform_png(
            trace, out, digital_channels=["D0"], width=800, height=400
        )
        with Image.open(out) as img:
            px = np.asarray(img)
        # Digital strip sits near bottom; teal high-edge pixels span multiple rows.
        strip = px[300:350, 104:772]
        teal_y = np.where((strip[:, :, 1] > 90) & (strip[:, :, 2] > 90) & (strip[:, :, 0] < 50))[0]
        self.assertGreater(int(teal_y.max() - teal_y.min()), 8)

    def test_log_tick_formatting_distinguishes_sub_ma_decades(self):
        from lab.instruments.ppk2.plot import _format_log_current

        self.assertNotEqual(_format_log_current(0.1), _format_log_current(1.0))
        self.assertEqual(_format_log_current(1000.0), "1 mA")
        self.assertEqual(_format_log_current(0.1), "0.1 uA")

    def test_zoom_log_scale_events_marks_and_digital(self):
        trace = self._make_trace()
        analysis = analyze_trace(
            trace, voltage_mv=3800, detect_events=True, threshold_ua=100.0
        )
        out = os.path.join(self.root, "zoom_log.png")
        meta = render_waveform_png(
            trace,
            out,
            from_s=0.05,
            to_s=0.4,
            voltage_mv=3800,
            analysis=analysis,
            marks=[{"name": "connected", "time_s": 0.25}],
            digital_channels=["D0", "D1"],
            yscale="log",
            width=900,
            height=520,
        )
        self.assertEqual(meta["yscale"], "log")
        self.assertEqual(meta["digital_channels"], ["D0", "D1"])
        with Image.open(out) as img:
            self.assertEqual(img.size, (900, 520))

    def test_nan_gap_trace_renders_cleanly(self):
        samples = np.full(200, 20.0, dtype=np.float32)
        samples[80:100] = math.nan
        samples[120:140] = 500.0
        trace = LoadedTrace(
            samples, 1_000, None, "csv", "gap.csv", gaps=((0.08, 0.02),)
        )
        out = os.path.join(self.root, "gap.png")
        render_waveform_png(trace, out, width=640, height=320)
        with Image.open(out) as img:
            px = np.asarray(img)
        # Middle of the NaN gap [80..100] / 200 sits around x=45% of plot width;
        # no blue waveform pixels should bridge across the gap column.
        plot_x0, plot_x1 = 104, 612
        gap_mid = plot_x0 + int(0.45 * (plot_x1 - plot_x0))
        left_band = px[60:262, plot_x0 + 20 : plot_x0 + 80]
        self.assertGreater(
            int(((left_band[:, :, 2] > 180) & (left_band[:, :, 0] < 80)).sum()), 10
        )
        gap_band = px[60:262, gap_mid - 6 : gap_mid + 6]
        blue_in_gap = (gap_band[:, :, 2] > 180) & (gap_band[:, :, 0] < 80)
        self.assertEqual(int(blue_in_gap.sum()), 0)

    def test_render_plot_bundle_creates_expected_files(self):
        import csv

        trace = self._make_trace()
        analysis = analyze_trace(
            trace, voltage_mv=3800, detect_events=True, threshold_ua=100.0
        )
        bundle_dir = os.path.join(self.root, "bundle")
        artifacts = render_plot_bundle(
            trace, bundle_dir, analysis, voltage_mv=3800
        )
        for key in ("overview", "cycle", "events_csv"):
            self.assertTrue(os.path.isfile(artifacts[key]), key)
        with open(artifacts["events_csv"], "r", encoding="utf-8") as handle:
            rows = list(csv.DictReader(handle))
        self.assertEqual(len(rows), analysis["event_count"])
        self.assertIn("A", artifacts["clusters"])
        self.assertTrue(os.path.isfile(artifacts["clusters"]["A"]))
        with Image.open(artifacts["clusters"]["A"]) as img:
            self.assertEqual(img.format, "PNG")

    def test_invalid_parameters_raise_value_error(self):
        trace = self._make_trace()
        out = os.path.join(self.root, "bad.png")
        with self.assertRaisesRegex(ValueError, "yscale"):
            render_waveform_png(trace, out, yscale="symlog")
        with self.assertRaisesRegex(ValueError, "D0..D7"):
            render_waveform_png(trace, out, digital_channels=[8])
        with self.assertRaisesRegex(ValueError, "sequence"):
            render_waveform_png(trace, out, digital_channels="D0")
        with self.assertRaisesRegex(ValueError, "int or"):
            render_waveform_png(trace, out, digital_channels=[1.5])
        with self.assertRaisesRegex(ValueError, "too small"):
            render_waveform_png(
                trace, out, digital_channels=list(range(8)), height=200
            )
        with self.assertRaisesRegex(ValueError, "to_s"):
            render_waveform_png(trace, out, from_s=0.5, to_s=0.2)
        self.assertFalse(os.path.exists(out))

    def test_log_scale_with_zero_and_positive_keeps_dynamic_range(self):
        samples = np.tile(np.array([0.0, 1000.0], dtype=np.float32), 200)
        trace = LoadedTrace(samples, 10_000, None, "raw", "zero_pos.raw")
        out = os.path.join(self.root, "log_zero.png")
        render_waveform_png(trace, out, yscale="log", width=640, height=320)
        with Image.open(out) as img:
            arr = np.asarray(img)
        # Inspect plot interior (inside paddings: l=104, r=28, t=58, b=58).
        interior = arr[70:250, 120:600]
        # Waveform trace color has high green/blue relative to background.
        ys = np.where((interior[:, :, 1].astype(int) - interior[:, :, 0].astype(int)) > 40)[0]
        self.assertGreater(ys.size, 0)
        self.assertGreater(int(ys.max()) - int(ys.min()), 60)

    def test_digital_channel_breaks_across_nan_gap(self):
        samples = np.full(600, 100.0, dtype=np.float32)
        logic = np.ones(600, dtype=np.uint8)
        # Missing gap holds placeholder logic=0 and current=NaN.
        samples[200:400] = np.nan
        logic[200:400] = 0
        trace = LoadedTrace(samples, 1_000, logic, "csv", "gap.csv")
        out = os.path.join(self.root, "dig_gap.png")
        render_waveform_png(trace, out, digital_channels=["D0"], width=640, height=320)
        with Image.open(out) as img:
            arr = np.asarray(img)
        # Digital strip is near the bottom (above 58 px bottom pad); _DIG_COLOR is teal (15, 118, 110).
        def _teal_count(region: np.ndarray) -> int:
            r = region[:, :, 0].astype(int)
            g = region[:, :, 1].astype(int)
            b = region[:, :, 2].astype(int)
            return int(np.sum(((g - r) > 30) & ((b - r) > 25)))

        strip_y0 = 320 - 58 - 40
        strip_y1 = 320 - 58
        self.assertGreater(_teal_count(arr[strip_y0:strip_y1, 140:220]), 0)
        self.assertGreater(_teal_count(arr[strip_y0:strip_y1, 470:560]), 0)
        self.assertEqual(_teal_count(arr[strip_y0:strip_y1, 290:420]), 0)


if __name__ == "__main__":
    unittest.main()
