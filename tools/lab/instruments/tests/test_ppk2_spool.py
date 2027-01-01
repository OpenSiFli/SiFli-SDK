# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Tests for :mod:`lab.instruments.ppk2.spool` (no real hardware required)."""

from __future__ import annotations

import os
import struct
import subprocess
import unittest
from unittest import mock

import numpy as np

from _support import InstrumentTestCase
from lab.instruments.ppk2 import protocol
from lab.instruments.ppk2 import spool as spool_mod
from lab.instruments.ppk2.base import SAMPLE_RATE_HZ
from lab.instruments.ppk2.spool import ChunkSpooler
from lab.instruments.ppk2.spool import SpoolError
from lab.instruments.ppk2.spool import StreamingStats
from lab.instruments.ppk2.spool import summarize_samples_core


def _make_dir_link(target: str, link: str, test_case: unittest.TestCase) -> None:
    try:
        os.symlink(target, link, target_is_directory=True)
        return
    except (OSError, NotImplementedError):
        if os.name != "nt":
            raise
    result = subprocess.run(
        ["cmd", "/c", "mklink", "/J", link, target],
        capture_output=True,
        text=True,
    )
    if result.returncode != 0:
        test_case.skipTest(f"cannot create directory redirect: {result.stderr}")


def _make_raw_frames(
    count: int,
    *,
    adc: int = 200,
    rng: int = 0,
    logic_fn=None,
    skip_at: int | None = None,
) -> bytes:
    words = []
    ctr = 0
    for idx in range(count):
        if skip_at is not None and idx == skip_at:
            ctr = (ctr + 3) & 0x3F
        logic = int(logic_fn(idx)) if callable(logic_fn) else 0
        word = (adc & 0x3FFF) | ((rng & 0x7) << 14) | (ctr << 18) | ((logic & 0xFF) << 24)
        words.append(word)
        ctr = (ctr + 1) & 0x3F
    return struct.pack(f"<{len(words)}I", *words)


class TestChunkSpooler(InstrumentTestCase):
    def test_iter_decoded_chunks_multichunk_align_and_gap(self):
        # 1200 frames = 4800 B (> 4000 B align probe) with 1 leading garbage byte
        # and a counter jump at frame 600, flushed in tiny 64 B chunks.
        raw = b"\xAA" + _make_raw_frames(
            1200,
            adc=300,
            logic_fn=lambda i: (i & 0xFF),
            skip_at=600,
        )
        spool_root = os.path.join(self.root, "spools")
        spool_dir = os.path.join(spool_root, "cap1")
        cal = protocol.Calibration(vdd_mv=3300).at_voltage(3300)
        spooler = ChunkSpooler(spool_root, spool_dir, flush_bytes=64)
        probe_lengths = []
        real_align = protocol.align

        def _spy_align(buf):
            probe_lengths.append(len(buf))
            return real_align(buf)

        try:
            for pos in range(0, len(raw), 50):
                spooler.on_chunk(raw[pos : pos + 50])
            with mock.patch.object(protocol, "align", side_effect=_spy_align):
                chunks = list(spooler.iter_decoded_chunks(cal))
            self.assertEqual(probe_lengths, [4000])
            self.assertGreater(len(chunks), 40)
            self.assertEqual(chunks[0].align_offset, 1)
            self.assertTrue(chunks[0].use_counter)
            total_samples = sum(int(c.samples_ua.size) for c in chunks)
            total_gaps = sum(c.gap_count for c in chunks)
            self.assertEqual(total_samples, 1200)
            self.assertEqual(total_gaps, 1)

            samples, logic, manifest = spooler.finalize_and_decode(cal)
            self.assertEqual(samples.size, 1200)
            self.assertEqual(logic.size, 1200)
            self.assertIs(manifest["dropped"], True)
            self.assertEqual(manifest["gap_count"], 1)
            self.assertEqual(manifest["align_offset"], 1)
        finally:
            spooler.cleanup()
        self.assertFalse(os.path.exists(spool_dir))

    def test_spool_byte_limit_raises_spool_error_without_link_lost(self):
        spool_root = os.path.join(self.root, "spools")
        spool_dir = os.path.join(spool_root, "cap_quota")
        spooler = ChunkSpooler(
            spool_root, spool_dir, flush_bytes=64, max_total_bytes=128
        )
        try:
            spooler.on_chunk(b"\x00" * 100)
            with self.assertRaises(SpoolError) as ctx:
                spooler.on_chunk(b"\x00" * 50)
            self.assertFalse(ctx.exception.link_lost)
        finally:
            spooler.cleanup()

    def test_iter_decoded_chunks_short_first_chunk_and_range_switch(self):
        # 2-byte garbage prefix with 1-byte chunk_0 forces skip_remaining across chunks;
        # range jump tests _Smoother continuity and exact parity with protocol.decode.
        words = []
        ctr = 0
        for idx in range(1200):
            rng = 0 if idx < 500 else (1 if idx < 900 else 0)
            adc = 200 if idx < 500 else (4000 if idx < 900 else 300)
            logic = 0x55 if (idx % 2 == 0) else 0xAA
            words.append((adc & 0x3FFF) | (rng << 14) | (ctr << 18) | (logic << 24))
            ctr = (ctr + 1) & 0x3F
        raw = b"\xAA\xBB" + struct.pack(f"<{len(words)}I", *words)
        cal = protocol.Calibration(vdd_mv=3300).at_voltage(3300)
        exp_s, exp_l = protocol.decode(raw, cal, offset=2)

        spool_root = os.path.join(self.root, "spools")
        spool_dir = os.path.join(spool_root, "cap_short0")
        spooler = ChunkSpooler(spool_root, spool_dir, flush_bytes=1)
        try:
            # Feed 1-byte chunk_0 (flushes immediately at flush_bytes=1), then rest at 300 B.
            spooler.on_chunk(raw[:1])
            spooler.flush_bytes = 300
            for pos in range(1, len(raw), 300):
                spooler.on_chunk(raw[pos : pos + 300])
            chunks = list(spooler.iter_decoded_chunks(cal))
            got_s = np.concatenate([c.samples_ua for c in chunks if c.samples_ua.size > 0])
            got_l = np.concatenate([c.logic for c in chunks if c.logic.size > 0])
            total_gaps = sum(c.gap_count for c in chunks)
            self.assertEqual(chunks[0].align_offset, 2)
            self.assertEqual(total_gaps, 0)
            np.testing.assert_allclose(got_s, exp_s, rtol=0, atol=0)
            np.testing.assert_array_equal(got_l, exp_l)
        finally:
            spooler.cleanup()

    def test_cleanup_refuses_redirected_spool_dir(self):
        spool_root = os.path.join(self.root, "spools")
        spool_dir = os.path.join(spool_root, "cap_redir")
        spooler = ChunkSpooler(spool_root, spool_dir, flush_bytes=64)
        spooler.on_chunk(b"\x00" * 16)
        spooler.drain()
        with mock.patch.object(spool_mod, "is_redirect", return_value=True):
            spooler.cleanup()
        self.assertTrue(os.path.isdir(spool_dir))
        # Also refuse cleanup if spool_root realpath shifts between init and cleanup.
        with mock.patch.object(spool_mod.os.path, "realpath", return_value=os.path.join(self.root, "other")):
            spooler.cleanup()
        self.assertTrue(os.path.isdir(spool_dir))
        spooler.cleanup()
        self.assertFalse(os.path.exists(spool_dir))

        # Reject spool_dir outside or equal to spool_root.
        with self.assertRaises(SpoolError):
            ChunkSpooler(spool_root, spool_root)
        with self.assertRaises(SpoolError):
            ChunkSpooler(spool_root, os.path.join(self.root, "outside"))

    def test_scoped_base_allows_ancestor_redirect_and_rejects_child(self):
        real_parent = os.path.join(self.root, "real_parent")
        os.makedirs(real_parent)
        alias = os.path.join(self.root, "alias_parent")
        _make_dir_link(real_parent, alias, self)
        base = os.path.join(alias, "artifacts")
        spool_root = os.path.join(base, "ppk2")
        spool_dir = os.path.join(spool_root, "tok", "spool")

        spooler = ChunkSpooler(
            spool_root,
            spool_dir,
            base=base,
            check_ancestors=False,
        )
        self.assertTrue(os.path.isdir(spool_dir))
        spooler.cleanup()
        self.assertFalse(os.path.exists(spool_dir))

        # Redirect directly at ``base`` itself is still rejected.
        outside = os.path.join(self.root, "outside_base")
        os.makedirs(outside)
        linked_base = os.path.join(self.root, "linked_base")
        _make_dir_link(outside, linked_base, self)
        with self.assertRaises(SpoolError):
            ChunkSpooler(
                os.path.join(linked_base, "ppk2"),
                os.path.join(linked_base, "ppk2", "tok", "spool"),
                base=linked_base,
                check_ancestors=False,
            )


class TestStreamingStats(unittest.TestCase):
    def test_exact_mode_matches_numpy(self):
        rng = np.random.default_rng(7)
        data = rng.uniform(5.0, 2000.0, size=5000).astype(np.float32)
        stats = StreamingStats(SAMPLE_RATE_HZ, exact_limit=10_000)
        stats.update(data[:2000])
        stats.update(data[2000:])
        res = stats.finalize(percentiles=(50, 95, 99), voltage_mv=3300)
        self.assertEqual(res["quantile_mode"], "exact")
        self.assertEqual(res["samples"], 5000)
        vals = data.astype(np.float64)
        self.assertAlmostEqual(res["mean_ua"], float(vals.mean()), places=5)
        self.assertAlmostEqual(res["min_ua"], float(vals.min()), places=5)
        self.assertAlmostEqual(res["max_ua"], float(vals.max()), places=5)
        self.assertAlmostEqual(res["percentiles"][50.0], float(np.percentile(vals, 50)), places=5)
        self.assertAlmostEqual(res["percentiles"][99.0], float(np.percentile(vals, 99)), places=5)

        # Preserve float64 precision (no premature float32 truncation).
        hi_prec = np.array([100.123456789, 100.123456789], dtype=np.float64)
        res_f64 = summarize_samples_core(hi_prec, SAMPLE_RATE_HZ)
        self.assertAlmostEqual(res_f64["mean_ua"], 100.123456789, places=9)

    def test_streaming_histogram_transition_accuracy(self):
        rng = np.random.default_rng(42)
        # Bimodal + negative noise + high current pulse.
        part_low = rng.normal(loc=25.0, scale=3.0, size=80_000)
        part_high = rng.normal(loc=15_000.0, scale=500.0, size=20_000)
        part_neg = rng.uniform(-50.0, -10.0, size=5_000)
        data = np.concatenate([part_low, part_high, part_neg]).astype(np.float32)
        rng.shuffle(data)

        # Force transition past exact_limit mid-stream.
        stats = StreamingStats(SAMPLE_RATE_HZ, exact_limit=40_000)
        for pos in range(0, data.size, 25_000):
            stats.update(data[pos : pos + 25_000])
        res = stats.finalize(percentiles=(50, 95, 99), voltage_mv=3800)
        self.assertEqual(res["quantile_mode"], "streaming_histogram")
        self.assertIsNone(stats._exact_parts)
        vals = data.astype(np.float64)
        self.assertAlmostEqual(res["mean_ua"], float(vals.mean()), places=4)
        self.assertAlmostEqual(res["rms_ua"], float(np.sqrt(np.mean(vals * vals))), places=4)
        for q in (50.0, 95.0, 99.0):
            exact = float(np.percentile(vals, q))
            est = res["percentiles"][q]
            rel_err = abs(est - exact) / max(abs(exact), 1.0)
            self.assertLess(rel_err, 0.0005, f"q={q} exact={exact} est={est} rel={rel_err}")

    def test_rejects_non_finite_and_ratio_mismatch(self):
        bad = np.array([1.0, float("nan"), 2.0], dtype=np.float32)
        with self.assertRaisesRegex(ValueError, "non-finite"):
            summarize_samples_core(bad, SAMPLE_RATE_HZ)

        good = np.full(100, 10.0, dtype=np.float32)
        with self.assertRaisesRegex(ValueError, "ratio mismatch"):
            summarize_samples_core(
                good, SAMPLE_RATE_HZ, elapsed_s=1.0, check_ratio=True
            )
        with self.assertRaisesRegex(ValueError, "zero samples"):
            summarize_samples_core(np.zeros(0, dtype=np.float32), SAMPLE_RATE_HZ)
        with self.assertRaisesRegex(ValueError, "non-finite"):
            summarize_samples_core(np.array([1.0, float("inf")], dtype=np.float32), SAMPLE_RATE_HZ)
        with self.assertRaisesRegex(ValueError, "percentile"):
            summarize_samples_core(good, SAMPLE_RATE_HZ, percentiles=(float("nan"),))

    def test_histogram_percentile_linear_interpolation_between_levels(self):
        stats = StreamingStats(SAMPLE_RATE_HZ, exact_limit=1500)
        stats.update(np.full(1001, 10.0, dtype=np.float32))
        stats.update(np.full(1001, 1000.0, dtype=np.float32))
        res = stats.finalize(percentiles=(50,), voltage_mv=3300)
        self.assertEqual(res["quantile_mode"], "streaming_histogram")
        self.assertAlmostEqual(res["percentiles"][50.0], 505.0, delta=1.0)

    def test_summarize_samples_core_slices_large_arrays(self):
        big = np.full(600_000, 12.0, dtype=np.float32)
        seen_sizes = []
        orig_update = StreamingStats.update

        def _spy_update(self_s, arr):
            seen_sizes.append(int(np.asarray(arr).size))
            return orig_update(self_s, arr)

        with mock.patch.object(StreamingStats, "update", _spy_update):
            res = summarize_samples_core(big, SAMPLE_RATE_HZ, exact_limit=300_000)
        self.assertEqual(res["samples"], 600_000)
        self.assertTrue(len(seen_sizes) >= 3)
        self.assertLessEqual(max(seen_sizes), 250_000)

    def test_first_chunk_exceeding_exact_limit_switches_cleanly(self):
        rng = np.random.default_rng(123)
        data = rng.uniform(50.0, 5000.0, size=1000).astype(np.float32)

        stats = StreamingStats(SAMPLE_RATE_HZ, exact_limit=200)
        stats.update(data)
        res = stats.finalize(percentiles=(50, 99), voltage_mv=3300)
        self.assertEqual(res["quantile_mode"], "streaming_histogram")
        self.assertIsNone(stats._exact_parts)
        self.assertEqual(res["samples"], 1000)

        res_core = summarize_samples_core(
            data,
            SAMPLE_RATE_HZ,
            percentiles=(50, 99),
            voltage_mv=3300,
            exact_limit=200,
        )
        self.assertEqual(res_core["quantile_mode"], "streaming_histogram")
        self.assertAlmostEqual(
            res_core["percentiles"][50.0],
            float(np.percentile(data.astype(np.float64), 50)),
            delta=max(1.0, abs(res_core["mean_ua"]) * 0.005),
        )


if __name__ == "__main__":
    unittest.main()
