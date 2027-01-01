# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Tests for :mod:`lab.instruments.ppk2.file`, the Nordic session-file writer.

What is pinned here is the layout the Power Profiler app reads -- the three ZIP
members, six-byte frames, the big-endian digital pair of each frame -- and the
overview envelope's folding, plus the refusals: a rate the app cannot replay, a
CSV whose time axis does not make sense, and a write that fails after an earlier
file of the same name existed. Those bytes are the contract with the app; the
summary numbers a suite asserts on are pinned in ``test_ppk2_client``.
"""

from __future__ import annotations

import json
import math
import os
import struct
import unittest
import zipfile
from unittest import mock

from _support import SdkTestCase

from lab.instruments.ppk2.file import LOST_SAMPLE_UA
from lab.instruments.ppk2.file import PPK2_MINIMAP_POINTS
from lab.instruments.ppk2.file import LoadedTrace
from lab.instruments.ppk2.file import _SessionWriter
from lab.instruments.ppk2.file import convert_csv_to_ppk2
from lab.instruments.ppk2.file import load_csv
from lab.instruments.ppk2.file import load_ppk2
from lab.instruments.ppk2.file import load_raw
from lab.instruments.ppk2.file import save_ppk2

#: The float limits the minimap starts from, for a point with no value.
FLOAT_MAX = 1.7976931348623157e308


def _members(path):
    """Every ZIP member of one session file, by name."""
    with zipfile.ZipFile(path) as archive:
        return {name: archive.read(name) for name in archive.namelist()}


def _frames(path):
    """``(current uA, big-endian digital pairs)`` for every frame."""
    raw = _members(path)["session.raw"]
    return [
        (
            struct.unpack_from("<f", raw, offset)[0],
            struct.unpack_from(">H", raw, offset + 4)[0],
        )
        for offset in range(0, len(raw), 6)
    ]


def _metadata(path):
    return json.loads(_members(path)["metadata.json"])


def _minimap(path):
    return json.loads(_members(path)["minimap.raw"])


def _read(path):
    with open(path, "rb") as handle:
        return handle.read()


class _FileTestCase(SdkTestCase):
    """A throwaway tree plus the one path most tests write to."""

    def setUp(self):
        super().setUp()
        self.path = os.path.join(self.root, "capture.ppk2")

    def listing(self):
        return sorted(os.listdir(self.root))


class TestArchiveLayout(_FileTestCase):
    def test_archive_holds_the_three_members_and_metadata(self):
        save_ppk2(self.path, [1.5], 100_000)
        self.assertEqual(
            sorted(_members(self.path)),
            ["metadata.json", "minimap.raw", "session.raw"],
        )
        self.assertEqual(
            _metadata(self.path),
            {
                "metadata": {"samplesPerSecond": 100_000},
                "formatVersion": 2,
            },
        )
        self.assertEqual(self.listing(), ["capture.ppk2"], "scratch file left")

    def test_frame_is_float32_le_then_big_endian_bit_pairs(self):
        # Pair encoding: 01 low, 10 high, D0 in the lowest pair.
        save_ppk2(
            self.path,
            [12.5, 12.5, 12.5, 12.5],
            100_000,
            logic=[0x00, 0xFF, 0x01, 0x80],
        )
        self.assertEqual(
            _frames(self.path),
            [
                (12.5, 0x5555),
                (12.5, 0xAAAA),
                (12.5, 0x5556),  # D0 high
                (12.5, 0x9555),  # D7 high
            ],
        )
        raw = _members(self.path)["session.raw"]
        self.assertEqual(raw[:4], struct.pack("<f", 12.5))
        self.assertEqual(raw[4:6], b"\x55\x55")

    def test_without_logic_every_digital_channel_is_low(self):
        # "low" is the ``01`` pair of every channel, not zero -- ``00`` means
        # the app has no reading for that channel.
        save_ppk2(self.path, [1.0, 2.0, 3.0], 100_000)
        self.assertEqual(
            [pairs for _, pairs in _frames(self.path)], [0x5555, 0x5555, 0x5555]
        )

    def test_below_the_floor_reads_zero_and_nan_is_stored(self):
        save_ppk2(
            self.path, [0.19, -3.0, 0.2, float("nan")], 100_000
        )
        currents = [current for current, _ in _frames(self.path)]
        self.assertEqual(currents[:2], [0.0, 0.0])
        self.assertAlmostEqual(currents[2], 0.2)
        self.assertTrue(math.isnan(currents[3]))


class TestMinimap(_FileTestCase):
    def test_envelope_covers_the_whole_trace_and_folds(self):
        count = 25_000
        samples = [1.0 + index % 100 for index in range(count)]
        save_ppk2(self.path, samples, 100_000)

        minimap = _minimap(self.path)
        low, high = minimap["data"]["min"], minimap["data"]["max"]
        self.assertEqual(minimap["data"]["length"], len(low))
        self.assertEqual(len(low), len(high))
        self.assertLessEqual(len(low), PPK2_MINIMAP_POINTS)
        self.assertEqual(minimap["maxNumberOfElements"], PPK2_MINIMAP_POINTS)
        self.assertEqual(minimap["numberOfTimesToFold"], 4)
        self.assertEqual(min(point["y"] for point in low), 1_000.0)  # nA
        self.assertEqual(max(point["y"] for point in high), 100_000.0)
        self.assertTrue(
            all(a["y"] <= b["y"] for a, b in zip(low, high))
        )
        times = [point["x"] for point in low]
        self.assertEqual(times, sorted(times))
        self.assertGreaterEqual(times[0], 0.0)
        self.assertLessEqual(times[-1], (count - 1) * 10.0)  # us at 100 kS/s

    def test_floors_at_200_na_and_skips_a_lost_sample(self):
        save_ppk2(self.path, [0.0, float("nan")], 100_000)
        data = _minimap(self.path)["data"]
        self.assertEqual([point["y"] for point in data["min"]], [200.0, FLOAT_MAX])
        self.assertEqual(
            [point["y"] for point in data["max"]], [200.0, -FLOAT_MAX]
        )

    def test_second_fold_waits_for_a_full_last_bucket(self):
        # At 19,999 samples (per_point=2), the 10,000th point holds only 1
        # sample and must not fold yet. At 20,000 it is full and folds cleanly
        # into 5,000 4-sample buckets with exact mean timestamps.
        save_ppk2(self.path, [1.0] * 19_999, 100_000)
        before = _minimap(self.path)
        self.assertEqual(before["data"]["length"], PPK2_MINIMAP_POINTS)
        self.assertEqual(before["numberOfTimesToFold"], 2)
        self.assertEqual(before["lastElementFoldCount"], 1)

        save_ppk2(self.path, [1.0] * 20_000, 100_000)
        after = _minimap(self.path)
        self.assertEqual(after["data"]["length"], PPK2_MINIMAP_POINTS // 2)
        self.assertEqual(after["numberOfTimesToFold"], 4)
        self.assertEqual(after["lastElementFoldCount"], 0)
        # Last 4 samples are indices 19996..19999 -> mean time 199975.0 us.
        self.assertAlmostEqual(after["data"]["min"][-1]["x"], 199_975.0, places=3)


class TestRefusals(_FileTestCase):
    def test_rejects_a_rate_the_app_cannot_replay(self):
        with self.assertRaises(ValueError):
            save_ppk2(self.path, [1.0], 44_100)
        self.assertEqual(self.listing(), [])

    def test_an_empty_capture_writes_nothing_and_keeps_an_earlier_file(self):
        save_ppk2(self.path, [42.0], 100_000)
        earlier = _read(self.path)

        save_ppk2(self.path, [], 100_000)

        self.assertEqual(_read(self.path), earlier)
        self.assertEqual(self.listing(), ["capture.ppk2"])

    def test_logic_must_match_the_samples(self):
        with self.assertRaises(ValueError):
            save_ppk2(self.path, [1.0, 2.0], 100_000, logic=[0])
        self.assertEqual(self.listing(), [])

    def test_a_logic_value_must_fit_eight_channels(self):
        with self.assertRaises(ValueError):
            save_ppk2(self.path, [1.0], 100_000, logic=[256])

    def test_a_logic_value_is_not_a_bool(self):
        with self.assertRaises(ValueError):
            save_ppk2(self.path, [1.0], 100_000, logic=[True])

    def test_a_failed_archive_keeps_the_earlier_file(self):
        save_ppk2(self.path, [1.0], 100_000)
        earlier = _read(self.path)

        with mock.patch(
            "lab.instruments.ppk2.file.os.replace",
            side_effect=OSError(28, "No space left on device"),
        ):
            with self.assertRaises(OSError):
                save_ppk2(self.path, [2.0, 3.0], 100_000)

        self.assertEqual(_read(self.path), earlier)
        self.assertEqual(self.listing(), ["capture.ppk2"])

    def test_a_failed_flush_leaves_no_scratch_file(self):
        with mock.patch.object(
            _SessionWriter,
            "_flush",
            side_effect=OSError(28, "No space left on device"),
        ):
            with self.assertRaises(OSError):
                save_ppk2(self.path, [1.0], 100_000)
        self.assertEqual(self.listing(), [])

    def test_export_does_not_overwrite_unrelated_dot_part_file(self):
        unrelated = self.path + ".part"
        with open(unrelated, "wb") as handle:
            handle.write(b"keep-me")
        save_ppk2(self.path, [1.0, 2.0], 100_000)
        self.assertEqual(_read(unrelated), b"keep-me")


class TestConvertCsv(_FileTestCase):
    def write_csv(self, lines):
        path = os.path.join(self.root, "wave.csv")
        with open(path, "w", encoding="utf-8", newline="") as handle:
            handle.write(
                "time_s,current_ua\n"
                + "".join(f"{row}\n" for row in lines)
            )
        return path

    def test_infers_the_rate_from_the_timestamps(self):
        src = self.write_csv(
            [
                "0.000000,100.000",
                "0.001000,200.000",
                "0.002000,300.000",
                "0.003000,400.000",
            ]
        )
        count, rate = convert_csv_to_ppk2(src, self.path)

        self.assertEqual((count, rate), (4, 1_000))
        self.assertEqual(
            _metadata(self.path)["metadata"]["samplesPerSecond"], 1_000
        )
        self.assertEqual(
            [round(current, 3) for current, _ in _frames(self.path)],
            [100.0, 200.0, 300.0, 400.0],
        )

    def test_ignores_extra_columns(self):
        src = os.path.join(self.root, "wave.csv")
        with open(src, "w", encoding="utf-8", newline="") as handle:
            handle.write(
                "time_s,current_ua,note\n0.000,10.0,x\n0.001,20.0,y\n"
            )
        count, _ = convert_csv_to_ppk2(src, self.path)
        self.assertEqual(count, 2)

    def test_fills_a_missing_row_with_a_lost_sample(self):
        # Three rows, so the smallest step still names the rate; the third row
        # is four slots on, leaving two samples missing.
        src = self.write_csv(
            ["0.000000,100.000", "0.001000,200.000", "0.004000,500.000"]
        )
        count, _ = convert_csv_to_ppk2(src, self.path)

        self.assertEqual(count, 5)
        self.assertEqual(
            [round(current, 3) for current, _ in _frames(self.path)],
            [100.0, 200.0, LOST_SAMPLE_UA, LOST_SAMPLE_UA, 500.0],
        )

    def test_refuses_a_time_axis_that_goes_back(self):
        src = self.write_csv(
            ["0.000,1.0", "0.001,2.0", "0.0005,3.0"]
        )
        with self.assertRaisesRegex(ValueError, "advance by a full sample"):
            convert_csv_to_ppk2(src, self.path)
        self.assertEqual(self.listing(), ["wave.csv"])

    def test_refuses_a_jump_over_one_second(self):
        src = self.write_csv(
            ["0.000,1.0", "0.001,2.0", "2.000,3.0"]
        )
        with self.assertRaisesRegex(ValueError, "jump"):
            convert_csv_to_ppk2(src, self.path)

    def test_refuses_a_rate_the_app_cannot_replay(self):
        src = self.write_csv(["0.0000,1.0", "0.0005,2.0"])  # 2 kS/s
        with self.assertRaisesRegex(ValueError, "not a rate"):
            convert_csv_to_ppk2(src, self.path)

    def test_refuses_unsupported_period_whose_rounded_rate_is_supported(self):
        # 0.105 s (~9.524 Hz) rounds to 10 Hz, and 0.7 s (~1.43 Hz) rounds to
        # 1 Hz; both must be rejected rather than silently shifted onto a grid.
        for lines in (
            ["0.000000,1.0", "0.105000,2.0", "0.210000,3.0"],
            ["0.000000,1.0", "0.700000,2.0", "1.400000,3.0"],
        ):
            with self.subTest(lines=lines):
                src = self.write_csv(lines)
                with self.assertRaisesRegex(ValueError, "not a rate"):
                    convert_csv_to_ppk2(src, self.path)

    def test_refuses_timestamps_that_drift_off_the_inferred_grid(self):
        src = self.write_csv(
            ["0.000000,1.0", "0.001000,2.0", "0.002300,3.0"]
        )
        with self.assertRaisesRegex(ValueError, "grid"):
            convert_csv_to_ppk2(src, self.path)

    def test_refuses_a_missing_column(self):
        src = os.path.join(self.root, "wave.csv")
        with open(src, "w", encoding="utf-8", newline="") as handle:
            handle.write("time_ms,current_ua\n0,1.0\n1,2.0\n")
        with self.assertRaisesRegex(ValueError, "time_s and current_ua"):
            convert_csv_to_ppk2(src, self.path)

    def test_digital_columns_become_the_session_channels(self):
        src = os.path.join(self.root, "wave.csv")
        with open(src, "w", encoding="utf-8", newline="") as handle:
            handle.write(
                "time_s,current_ua,"
                + ",".join(f"D{c}" for c in range(8))
                + "\n"
                "0.000,10.0,0,0,0,0,0,0,0,0\n"
                "0.001,20.0,1,0,0,0,0,0,0,0\n"
                "0.002,30.0,0,0,0,0,0,0,0,1\n"
            )
        count, _ = convert_csv_to_ppk2(src, self.path)
        self.assertEqual(count, 3)
        self.assertEqual(
            [pairs for _, pairs in _frames(self.path)],
            [0x5555, 0x5556, 0x9555],
        )

    def test_an_incomplete_set_of_digital_columns_is_refused(self):
        src = os.path.join(self.root, "wave.csv")
        with open(src, "w", encoding="utf-8", newline="") as handle:
            handle.write("time_s,current_ua,D0,D1\n0.000,1.0,0,0\n")
        with self.assertRaisesRegex(ValueError, "incomplete"):
            convert_csv_to_ppk2(src, self.path)

    def test_a_digital_level_must_be_zero_or_one(self):
        src = os.path.join(self.root, "wave.csv")
        with open(src, "w", encoding="utf-8", newline="") as handle:
            handle.write(
                "time_s,current_ua,"
                + ",".join(f"D{c}" for c in range(8))
                + "\n0.000,10.0,0,0,0,0,0,0,0,2\n"
                "0.001,20.0,0,0,0,0,0,0,0,0\n"
            )
        with self.assertRaisesRegex(ValueError, "0 or 1"):
            convert_csv_to_ppk2(src, self.path)

    def test_refuses_an_empty_file(self):
        src = os.path.join(self.root, "wave.csv")
        with open(src, "w", encoding="utf-8", newline="") as handle:
            handle.write("time_s,current_ua\n")
        with self.assertRaisesRegex(ValueError, "no samples"):
            convert_csv_to_ppk2(src, self.path)

    def test_refuses_a_single_sample(self):
        src = self.write_csv(["0.000,1.0"])
        with self.assertRaisesRegex(ValueError, "at least two samples"):
            convert_csv_to_ppk2(src, self.path)

    def test_refuses_timestamps_that_never_advance(self):
        src = self.write_csv(["0.000,1.0", "0.000,2.0"])
        with self.assertRaisesRegex(ValueError, "do not advance"):
            convert_csv_to_ppk2(src, self.path)

    def test_reports_the_line_of_a_malformed_row(self):
        src = self.write_csv(["0.000,1.0", "0.001,not-a-number"])
        with self.assertRaisesRegex(ValueError, "line 3"):
            convert_csv_to_ppk2(src, self.path)

    def test_refuses_a_non_finite_reading(self):
        src = self.write_csv(["0.000,1.0", "0.001,nan"])
        with self.assertRaisesRegex(ValueError, "line 3"):
            convert_csv_to_ppk2(src, self.path)

    def test_a_failed_conversion_keeps_the_earlier_file(self):
        src = self.write_csv(
            ["0.000,1.0", "0.001,2.0", "0.0005,3.0"]
        )
        save_ppk2(self.path, [7.0], 100_000)
        earlier = _read(self.path)

        with self.assertRaises(ValueError):
            convert_csv_to_ppk2(src, self.path)

        self.assertEqual(_read(self.path), earlier)


class TestLoadTraces(_FileTestCase):
    def _write_custom_ppk2(self, metadata, raw_bytes):
        with zipfile.ZipFile(self.path, "w") as archive:
            archive.writestr("metadata.json", json.dumps(metadata))
            archive.writestr("session.raw", raw_bytes)
            archive.writestr("minimap.raw", "{}")

    def test_load_ppk2_roundtrip_with_logic(self):
        expected_samples = [0.0, 12.5, 250.25, 0.2]
        expected_logic = [0x00, 0x01, 0x80, 0xFF]
        save_ppk2(
            self.path,
            expected_samples,
            100_000,
            logic=expected_logic,
        )
        trace = load_ppk2(self.path)
        self.assertIsInstance(trace, LoadedTrace)
        self.assertEqual(trace.source_format, "ppk2")
        self.assertEqual(trace.sample_rate_hz, 100_000)
        self.assertFalse(trace.is_binned)
        self.assertIsNone(trace.bin_period_s)
        self.assertAlmostEqual(trace.duration_s, 4 / 100_000.0)
        self.assertEqual(
            [round(float(v), 3) for v in trace.samples_ua], expected_samples
        )
        self.assertIsNotNone(trace.logic)
        self.assertEqual([int(v) for v in trace.logic], expected_logic)
        self.assertTrue(
            any("0.2 uA" in note for note in trace.provenance_notes)
        )

    def test_load_ppk2_all_zero_pairs_returns_none_logic(self):
        raw = struct.pack("<fH", 5.0, 0x0000) + struct.pack("<fH", 6.0, 0x0000)
        self._write_custom_ppk2(
            {"formatVersion": 2, "metadata": {"samplesPerSecond": 1_000}}, raw
        )
        trace = load_ppk2(self.path)
        self.assertIsNone(trace.logic)
        self.assertTrue(trace.is_binned)
        self.assertAlmostEqual(trace.bin_period_s, 0.001)

    def test_load_ppk2_refuses_corrupt_or_invalid_archives(self):
        with open(self.path, "wb") as handle:
            handle.write(b"not-a-zip")
        with self.assertRaisesRegex(ValueError, "invalid .ppk2 ZIP"):
            load_ppk2(self.path)

        with zipfile.ZipFile(self.path, "w") as archive:
            archive.writestr("metadata.json", json.dumps({"formatVersion": 2}))
        with self.assertRaisesRegex(ValueError, "missing session.raw"):
            load_ppk2(self.path)

        self._write_custom_ppk2(
            {"formatVersion": 1, "metadata": {"samplesPerSecond": 100_000}},
            struct.pack("<fH", 1.0, 0x5555),
        )
        with self.assertRaisesRegex(ValueError, "formatVersion"):
            load_ppk2(self.path)

        self._write_custom_ppk2(
            {"formatVersion": 2, "metadata": {"samplesPerSecond": 1234}},
            struct.pack("<fH", 1.0, 0x5555),
        )
        with self.assertRaisesRegex(ValueError, "1234"):
            load_ppk2(self.path)

        self._write_custom_ppk2(
            {"formatVersion": 2, "metadata": {"samplesPerSecond": 100_000}},
            b"",
        )
        with self.assertRaisesRegex(ValueError, "empty"):
            load_ppk2(self.path)

        self._write_custom_ppk2(
            {"formatVersion": 2, "metadata": {"samplesPerSecond": 100_000}},
            b"\x00\x01\x02\x03\x04",
        )
        with self.assertRaisesRegex(ValueError, "multiple of 6"):
            load_ppk2(self.path)

        # Corrupt a byte inside a ZIP_STORED session.raw payload to trigger Bad CRC-32.
        with zipfile.ZipFile(self.path, "w", compression=zipfile.ZIP_STORED) as archive:
            archive.writestr(
                "metadata.json",
                json.dumps(
                    {"formatVersion": 2, "metadata": {"samplesPerSecond": 100_000}}
                ),
            )
            archive.writestr("session.raw", struct.pack("<fH", 10.0, 0x5555))
        blob = bytearray(_read(self.path))
        with zipfile.ZipFile(self.path, "r") as archive:
            info = archive.getinfo("session.raw")
            data_offset = info.header_offset + 30 + len(info.filename) + len(info.extra)
        blob[data_offset] ^= 0xFF
        with open(self.path, "wb") as handle:
            handle.write(blob)
        with self.assertRaisesRegex(ValueError, "invalid .ppk2 ZIP"):
            load_ppk2(self.path)

        # Corrupt a byte inside a ZIP_DEFLATED session.raw payload to trigger zlib.error.
        save_ppk2(self.path, [10.0, 20.0, 30.0, 40.0], 100_000)
        blob = bytearray(_read(self.path))
        with zipfile.ZipFile(self.path, "r") as archive:
            info = archive.getinfo("session.raw")
            data_offset = info.header_offset + 30 + len(info.filename) + len(info.extra)
        blob[data_offset] ^= 0xFF
        with open(self.path, "wb") as handle:
            handle.write(blob)
        with self.assertRaisesRegex(ValueError, "invalid .ppk2 ZIP"):
            load_ppk2(self.path)

    def test_load_raw_dtypes_and_units(self):
        raw_path = os.path.join(self.root, "trace.raw")
        with open(raw_path, "wb") as handle:
            handle.write(struct.pack("<2f", 1.5, 2.5))
        trace = load_raw(raw_path, sample_rate_hz=100_000, dtype="<f4", unit="ma")
        self.assertEqual(trace.source_format, "raw")
        self.assertIsNone(trace.logic)
        self.assertFalse(trace.is_binned)
        self.assertEqual(
            [round(float(v), 3) for v in trace.samples_ua], [1500.0, 2500.0]
        )
        self.assertTrue(any("ma" in n for n in trace.provenance_notes))

        with open(raw_path, "wb") as handle:
            handle.write(struct.pack(">2f", 500.0, 1000.0))
        trace_be = load_raw(raw_path, sample_rate_hz=1_000, dtype=">f4", unit="na")
        self.assertTrue(trace_be.is_binned)
        self.assertEqual(
            [round(float(v), 3) for v in trace_be.samples_ua], [0.5, 1.0]
        )

        with open(raw_path, "wb") as handle:
            handle.write(struct.pack("<2d", 0.001, 0.002))
        trace_f64 = load_raw(raw_path, sample_rate_hz=10_000, dtype="f64", unit="a")
        self.assertEqual(
            [round(float(v), 3) for v in trace_f64.samples_ua], [1000.0, 2000.0]
        )

    def test_load_raw_refusals(self):
        raw_path = os.path.join(self.root, "bad.raw")
        with open(raw_path, "wb") as handle:
            handle.write(b"")
        with self.assertRaisesRegex(ValueError, "empty"):
            load_raw(raw_path, sample_rate_hz=100_000)

        with open(raw_path, "wb") as handle:
            handle.write(b"\x01\x02\x03")
        with self.assertRaisesRegex(ValueError, "multiple of 4"):
            load_raw(raw_path, sample_rate_hz=100_000)

        with self.assertRaisesRegex(ValueError, "positive"):
            load_raw(raw_path, sample_rate_hz=0)
        with self.assertRaisesRegex(ValueError, "dtype"):
            load_raw(raw_path, sample_rate_hz=100_000, dtype="u16")
        with self.assertRaisesRegex(ValueError, "unit"):
            load_raw(raw_path, sample_rate_hz=100_000, unit="ka")

    def test_load_csv_preserves_gaps_as_nan_and_decodes_logic(self):
        src = os.path.join(self.root, "binned.csv")
        with open(src, "w", encoding="utf-8", newline="") as handle:
            handle.write(
                "time_s,current_ua,D0,D1,D2,D3,D4,D5,D6,D7\n"
                "0.000000,10.0,1,0,0,0,0,0,0,0\n"
                "0.001000,20.0,0,0,0,0,0,0,0,0\n"
                "0.004000,50.0,0,0,0,0,0,0,0,1\n"
            )
        trace = load_csv(src)
        self.assertEqual(trace.source_format, "csv")
        self.assertEqual(trace.sample_rate_hz, 1_000)
        self.assertTrue(trace.is_binned)
        self.assertAlmostEqual(trace.bin_period_s, 0.001)
        self.assertEqual(len(trace.samples_ua), 5)
        self.assertAlmostEqual(float(trace.samples_ua[0]), 10.0)
        self.assertAlmostEqual(float(trace.samples_ua[1]), 20.0)
        self.assertTrue(math.isnan(float(trace.samples_ua[2])))
        self.assertTrue(math.isnan(float(trace.samples_ua[3])))
        self.assertAlmostEqual(float(trace.samples_ua[4]), 50.0)
        self.assertEqual(len(trace.gaps), 1)
        self.assertAlmostEqual(trace.gaps[0][0], 0.002)
        self.assertAlmostEqual(trace.gaps[0][1], 0.002)
        self.assertEqual([int(v) for v in trace.logic], [0x01, 0x00, 0x00, 0x00, 0x80])
        self.assertTrue(any("NaN" in n for n in trace.provenance_notes))

    def test_load_csv_refusals(self):
        src = os.path.join(self.root, "back.csv")
        with open(src, "w", encoding="utf-8", newline="") as handle:
            handle.write("time_s,current_ua\n0.000,1.0\n0.001,2.0\n0.0005,3.0\n")
        with self.assertRaisesRegex(ValueError, "advance by a full sample"):
            load_csv(src)

        single = os.path.join(self.root, "one.csv")
        with open(single, "w", encoding="utf-8", newline="") as handle:
            handle.write("time_s,current_ua\n0.000,1.0\n")
        with self.assertRaisesRegex(ValueError, "at least two samples"):
            load_csv(single)

        huge = os.path.join(self.root, "huge.csv")
        with open(huge, "w", encoding="utf-8", newline="") as handle:
            handle.write("time_s,current_ua\n0.000,1.0\n0.001,2.0\n20000.0,3.0\n")
        with self.assertRaisesRegex(ValueError, "exceed"):
            load_csv(huge)

        # Cumulative gaps exceeding _MAX_CSV_GAP_SLOTS across multiple jumps.
        cum = os.path.join(self.root, "cum.csv")
        with open(cum, "w", encoding="utf-8", newline="") as handle:
            handle.write(
                "time_s,current_ua\n"
                "0.000,1.0\n"
                "0.001,2.0\n"
                "6000.001,3.0\n"
                "12000.001,4.0\n"
            )
        with self.assertRaisesRegex(ValueError, "cumulative"):
            load_csv(cum)

        # High-rate non-uniform CSV must be rejected rather than bypassing grid checks.
        high_rate = os.path.join(self.root, "high_rate.csv")
        with open(high_rate, "w", encoding="utf-8", newline="") as handle:
            handle.write(
                "time_s,current_ua\n"
                "0.000000,1.0\n"
                "0.000002,2.0\n"
                "0.000005,3.0\n"
            )
        with self.assertRaisesRegex(ValueError, "outside"):
            load_csv(high_rate)

    def test_load_csv_full_rate_sets_bin_period_none_and_logic_none(self):
        src = os.path.join(self.root, "full.csv")
        with open(src, "w", encoding="utf-8", newline="") as handle:
            handle.write(
                "time_s,current_ua\n"
                "0.000000,10.0\n"
                "0.000010,20.0\n"
                "0.000020,30.0\n"
            )
        trace = load_csv(src)
        self.assertEqual(trace.sample_rate_hz, 100_000)
        self.assertFalse(trace.is_binned)
        self.assertIsNone(trace.bin_period_s)
        self.assertIsNone(trace.logic)

    def test_file_module_imports_without_numpy(self):
        import subprocess
        import sys
        from _support import TOOLS_DIR

        probe = f"""
import sys
sys.path.insert(0, {TOOLS_DIR!r})
class Blocker:
    def find_spec(self, name, path=None, target=None):
        if name.split(".", 1)[0] == "numpy":
            raise ModuleNotFoundError("blocked numpy", name="numpy")
        return None
sys.meta_path.insert(0, Blocker())
import lab.instruments.ppk2.file as mod
assert hasattr(mod, "load_ppk2")
assert hasattr(mod, "load_raw")
assert hasattr(mod, "load_csv")
assert "numpy" not in sys.modules
print("ok")
"""
        completed = subprocess.run(
            [sys.executable, "-I", "-c", probe],
            capture_output=True,
            text=True,
            encoding="utf-8",
            timeout=30,
        )
        self.assertEqual(completed.returncode, 0, completed.stderr)
        self.assertEqual(completed.stdout.strip(), "ok")


if __name__ == "__main__":
    unittest.main()
