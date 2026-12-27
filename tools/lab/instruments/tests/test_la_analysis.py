# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Tests for :mod:`lab.instruments.logic_analyzer.analysis`, the numerical side of a capture.

The archives here are synthesized in the exact shape
``tools/lab/instruments/logic_analyzer/sigrok.py::derive`` writes: a JSON string in a
0-d ``meta`` array plus one ``uint64`` ``pos_<channel>`` array per channel.
What is pinned is the arithmetic a suite relies on -- interval and period
pairing, the phase ``high_first`` names, and the empty answers when the edges
cannot support one -- together with the refusals for a file that is not a
readable capture.

The module must be importable without numpy, because the framework also runs
on a machine that only has the SDK lock's stdlib half. That is checked by
importing it in a subprocess whose import machinery rejects numpy outright, not
by trusting the source to stay as it is.
"""

from __future__ import annotations

import io
import json
import os
import subprocess
import sys
import tempfile
import unittest
import zipfile

try:
    import numpy as np

    HAVE_NUMPY = True
except ImportError:  # pragma: no cover - depends on the machine
    np = None
    HAVE_NUMPY = False

TOOLS_DIR = os.path.dirname(
    os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
)
if TOOLS_DIR not in sys.path:
    sys.path.insert(0, TOOLS_DIR)

from lab.instruments.logic_analyzer import analysis as la_analysis
from lab.instruments.logic_analyzer.analysis import CaptureData
from lab.instruments.logic_analyzer.analysis import capture_from_npz
from lab.instruments.logic_analyzer.analysis import LaAnalysisError


class _TestCase(unittest.TestCase):
    """A throwaway tree and a file writer, without the test framework."""

    def setUp(self) -> None:
        self._tmpdir = tempfile.TemporaryDirectory(prefix="la_analysis_")
        self.addCleanup(self._tmpdir.cleanup)
        self.root = self._tmpdir.name

    def write(self, relative_path: str, content: str) -> str:
        path = os.path.join(self.root, relative_path)
        with open(path, "w", encoding="utf-8") as handle:
            handle.write(content)
        return path

#: Default metadata for a synthetic capture, matching ``derive()``'s fields.
DEFAULT_META = {
    "samplerate": 1_000_000,
    "samples": 10_000,
    "channels": ["CH0"],
    "trigger": {},
}

#: Edges of an asymmetric signal: 800 high, 200 low, repeated.
ASYMMETRIC = (200, 1000, 1200, 2000, 2200, 3000)

#: Edges of a square wave: 2000 samples high, 2000 low, repeated.
SQUARE = (1000, 3000, 5000, 7000)


@unittest.skipUnless(HAVE_NUMPY, "numpy is not installed")
class CaptureDataTest(_TestCase):
    """Arithmetic and validation of :class:`CaptureData`."""

    def save_npz(self, meta=DEFAULT_META, edges=None, extra=None) -> str:
        """Write a capture NPZ; ``meta`` may be a dict or a raw string."""
        path = os.path.join(self.root, "capture.npz")
        payload = {
            "meta": np.asarray(
                meta if isinstance(meta, str) else json.dumps(meta)
            )
        }
        for channel, positions in (edges or {}).items():
            payload[f"pos_{channel}"] = np.asarray(positions, dtype=np.uint64)
        for name, values in (extra or {}).items():
            payload[name] = np.asarray(values)
        np.savez(path, **payload)
        return path

    def load(self, meta=DEFAULT_META, edges=None) -> CaptureData:
        return CaptureData.load(self.save_npz(meta, edges))

    def assert_tuple_almost_equal(self, actual, expected) -> None:
        self.assertEqual(len(actual), len(expected))
        for got, want in zip(actual, expected):
            self.assertAlmostEqual(got, want, places=12)

    # -- reading -----------------------------------------------------------

    def test_load_reads_metadata_and_edges(self) -> None:
        data = self.load(edges={"CH0": ASYMMETRIC, "CH1": (5, 9)})

        self.assertEqual(data.samplerate, 1_000_000)
        self.assertEqual(data.samples, 10_000)
        self.assertEqual(data.meta, DEFAULT_META)
        self.assertEqual(data.edges_for("CH0"), ASYMMETRIC)
        self.assertEqual(data.edges_for("CH1"), (5, 9))

    def test_load_keeps_only_pos_arrays_as_channels(self) -> None:
        data = self.load(edges={"CH0": ASYMMETRIC})

        self.assertEqual(set(data.edges), {"CH0"})

    def test_load_ignores_arrays_that_are_not_edges(self) -> None:
        path = self.save_npz(
            edges={"CH0": ASYMMETRIC},
            extra={
                "decode_uart": (7, 8, 9),
                "summary": "triggered",
            },
        )
        data = CaptureData.load(path)

        self.assertEqual(set(data.edges), {"CH0"})

    def test_edges_are_plain_ints_and_json_serializable(self) -> None:
        data = self.load(edges={"CH0": ASYMMETRIC})

        first = data.edges_for("CH0")[0]
        self.assertIs(type(first), int)
        self.assertEqual(
            json.loads(json.dumps(list(data.edges_for("CH0")))),
            list(ASYMMETRIC),
        )

    def test_duration_seconds(self) -> None:
        self.assertAlmostEqual(self.load().duration_s, 0.01, places=12)

    # -- arithmetic --------------------------------------------------------

    def test_intervals_are_sample_differences(self) -> None:
        data = self.load(edges={"CH0": ASYMMETRIC})

        self.assertEqual(data.intervals("CH0"), (800, 200, 800, 200, 800))
        self.assert_tuple_almost_equal(
            data.intervals_s("CH0"),
            (0.0008, 0.0002, 0.0008, 0.0002, 0.0008),
        )

    def test_periods_consume_intervals_in_pairs(self) -> None:
        data = self.load(edges={"CH0": ASYMMETRIC})

        # 800 + 200 = 1000 samples = 1 ms; the trailing 800 has no partner.
        self.assert_tuple_almost_equal(data.periods_s("CH0"), (0.001, 0.001))

    def test_frequency_is_inverse_median_period(self) -> None:
        data = self.load(edges={"CH0": ASYMMETRIC})

        self.assertAlmostEqual(data.frequency_hz("CH0"), 1000.0, places=9)

    def test_frequency_uses_median_not_mean(self) -> None:
        # Intervals pair up to periods 1000, 1000 and 3000 samples. The mean
        # period (1666.7 samples) would read 600 Hz; the median reads 1000 Hz.
        edges = (0, 500, 1000, 1500, 2000, 3500, 5000)
        data = self.load(edges={"CH0": edges})

        self.assert_tuple_almost_equal(
            data.periods_s("CH0"), (0.001, 0.001, 0.003)
        )
        self.assertAlmostEqual(data.frequency_hz("CH0"), 1000.0, places=9)

    def test_duty_cycle_follows_high_first(self) -> None:
        data = self.load(edges={"CH0": ASYMMETRIC})

        # First interval is low (800 samples), so high is the 200-sample phase.
        self.assertAlmostEqual(data.duty_cycle("CH0", high_first=False), 0.2)
        self.assertAlmostEqual(data.duty_cycle("CH0", high_first=True), 0.8)

    def test_duty_cycle_ignores_trailing_half_period(self) -> None:
        data = self.load(edges={"CH0": ASYMMETRIC})

        # The unpaired trailing 800 samples must stay out of both sums, or the
        # low-first result would be 400 / 2800 instead of 400 / 2000.
        self.assertAlmostEqual(data.duty_cycle("CH0", high_first=False), 0.2)

    def test_square_wave(self) -> None:
        # 2000 samples per half period at 2 MHz is 1 ms; a period is 2 ms.
        meta = dict(DEFAULT_META, samplerate=2_000_000, samples=10_000)
        data = self.load(meta, edges={"CH0": SQUARE})

        self.assertAlmostEqual(data.duration_s, 0.005, places=12)
        self.assert_tuple_almost_equal(data.periods_s("CH0"), (0.002,))
        self.assertAlmostEqual(data.frequency_hz("CH0"), 500.0, places=9)
        self.assertAlmostEqual(data.duty_cycle("CH0"), 0.5)
        self.assertAlmostEqual(
            data.duty_cycle("CH0", high_first=False), 0.5
        )

    # -- not enough edges --------------------------------------------------

    def test_empty_edges_answer_nothing(self) -> None:
        data = self.load(edges={"CH0": ()})

        self.assertEqual(data.edges_for("CH0"), ())
        self.assertEqual(data.intervals("CH0"), ())
        self.assertEqual(data.intervals_s("CH0"), ())
        self.assertEqual(data.periods_s("CH0"), ())
        self.assertEqual(data.frequency_hz("CH0"), 0.0)
        self.assertIsNone(data.duty_cycle("CH0"))

    def test_single_edge_has_no_interval(self) -> None:
        data = self.load(edges={"CH0": (42,)})

        self.assertEqual(data.intervals("CH0"), ())
        self.assertEqual(data.periods_s("CH0"), ())
        self.assertIsNone(data.duty_cycle("CH0"))

    def test_one_interval_has_no_period_or_duty(self) -> None:
        data = self.load(edges={"CH0": (0, 500)})

        self.assertEqual(data.intervals("CH0"), (500,))
        self.assertEqual(data.periods_s("CH0"), ())
        self.assertEqual(data.frequency_hz("CH0"), 0.0)
        self.assertIsNone(data.duty_cycle("CH0"))

    def test_repeated_positions_have_no_duty_cycle(self) -> None:
        # load() rejects repeated positions, but CaptureData can still be
        # built by a caller: zero-length pairs must answer, not divide by zero.
        data = CaptureData(
            samplerate=1_000_000,
            samples=100,
            meta={},
            edges={"CH0": (5, 5, 5, 5)},
        )

        self.assertEqual(data.intervals("CH0"), (0, 0, 0))
        self.assertEqual(data.periods_s("CH0"), (0.0,))
        self.assertEqual(data.frequency_hz("CH0"), 0.0)
        self.assertIsNone(data.duty_cycle("CH0"))

    # -- refusals ----------------------------------------------------------

    def test_missing_channel(self) -> None:
        data = self.load(edges={"CH0": ASYMMETRIC})

        with self.assertRaises(LaAnalysisError) as caught:
            data.edges_for("CH1")
        self.assertIn("CH1", str(caught.exception))
        with self.assertRaises(LaAnalysisError):
            data.intervals("CH1")
        with self.assertRaises(LaAnalysisError):
            data.frequency_hz("CH1")
        with self.assertRaises(LaAnalysisError):
            data.duty_cycle("CH1")

    def test_error_is_independent_of_the_test_framework(self) -> None:
        # Directly Exception: the package must be usable outside lab.runner.
        self.assertEqual(
            LaAnalysisError.__mro__,
            (LaAnalysisError, Exception, BaseException, object),
        )

    def test_not_an_npz(self) -> None:
        path = self.write("capture.npz", "this is plainly not an archive\n")

        with self.assertRaises(LaAnalysisError) as caught:
            CaptureData.load(path)
        self.assertIn(
            "not a readable logic-analyzer capture", str(caught.exception)
        )

    def test_object_array_is_refused(self) -> None:
        path = os.path.join(self.root, "capture.npz")
        np.savez(
            path,
            meta=np.asarray(json.dumps(DEFAULT_META)),
            pos_CH0=np.asarray([1, 2], dtype=object),
        )

        with self.assertRaises(LaAnalysisError) as caught:
            CaptureData.load(path)
        self.assertIn(
            "not a readable logic-analyzer capture", str(caught.exception)
        )

    def test_missing_file(self) -> None:
        with self.assertRaises(LaAnalysisError):
            CaptureData.load(os.path.join(self.root, "absent.npz"))

    def test_meta_is_not_json(self) -> None:
        path = self.save_npz(meta="{this is not json")

        with self.assertRaises(LaAnalysisError):
            CaptureData.load(path)

    def test_meta_is_not_an_object(self) -> None:
        path = self.save_npz(meta=[1, 2, 3])

        with self.assertRaises(LaAnalysisError) as caught:
            CaptureData.load(path)
        self.assertIn("is not a JSON object", str(caught.exception))

    def test_meta_is_missing(self) -> None:
        path = os.path.join(self.root, "capture.npz")
        np.savez(path, pos_CH0=np.asarray((1, 2), dtype=np.uint64))

        with self.assertRaises(LaAnalysisError):
            CaptureData.load(path)

    def test_required_metadata_fields(self) -> None:
        for field in ("samplerate", "samples"):
            other = "samples" if field == "samplerate" else "samplerate"
            with self.subTest(field=field):
                meta = dict(DEFAULT_META)
                del meta[field]
                with self.assertRaises(LaAnalysisError) as caught:
                    CaptureData.load(self.save_npz(meta=meta))
                message = str(caught.exception)
                self.assertIn(field, message)
                self.assertNotIn(other, message)

    def test_non_integer_samplerate(self) -> None:
        meta = dict(DEFAULT_META, samplerate="fast")

        with self.assertRaises(LaAnalysisError):
            CaptureData.load(self.save_npz(meta=meta))

    def test_non_strict_integer_metadata_is_refused(self) -> None:
        # int() would truncate 1.9 and -0.5, read True as 1, and raise
        # OverflowError on the infinity json.loads makes of 1e309.
        for field in ("samplerate", "samples"):
            for raw in ("1.9", "-0.5", "true", "false", "1e309", "null", '"7"'):
                with self.subTest(field=field, raw=raw):
                    base = dict(DEFAULT_META)
                    base[field] = "__RAW__"
                    meta_text = json.dumps(base).replace('"__RAW__"', raw)
                    with self.assertRaises(LaAnalysisError):
                        CaptureData.load(self.save_npz(meta=meta_text))

    def _write_plain_member_zip(self, members) -> str:
        import zipfile

        path = os.path.join(self.root, "capture.npz")
        with zipfile.ZipFile(path, "w") as archive:
            for name, payload in members.items():
                archive.writestr(name, payload)
        return path

    def test_plain_zip_member_named_meta_is_refused(self) -> None:
        path = self._write_plain_member_zip({"meta": json.dumps(DEFAULT_META)})

        with self.assertRaises(LaAnalysisError):
            CaptureData.load(path)

    def test_plain_zip_member_named_like_an_edge_array_is_refused(self) -> None:
        import io

        buffer = io.BytesIO()
        np.save(buffer, np.asarray(json.dumps(DEFAULT_META)))
        path = self._write_plain_member_zip(
            {"meta.npy": buffer.getvalue(), "pos_CH0": "1 2 3"}
        )

        with self.assertRaises(LaAnalysisError):
            CaptureData.load(path)

    def test_zero_samplerate(self) -> None:
        meta = dict(DEFAULT_META, samplerate=0)

        with self.assertRaises(LaAnalysisError):
            CaptureData.load(self.save_npz(meta=meta))

    def test_negative_samplerate(self) -> None:
        meta = dict(DEFAULT_META, samplerate=-1)

        with self.assertRaises(LaAnalysisError):
            CaptureData.load(self.save_npz(meta=meta))

    def test_negative_samples(self) -> None:
        meta = dict(DEFAULT_META, samples=-1)

        with self.assertRaises(LaAnalysisError) as caught:
            CaptureData.load(self.save_npz(meta=meta))
        self.assertIn("must not be negative", str(caught.exception))

    def test_zero_samples_is_allowed(self) -> None:
        meta = dict(DEFAULT_META, samples=0)
        data = self.load(meta, edges={"CH0": ()})

        self.assertEqual(data.samples, 0)
        self.assertEqual(data.duration_s, 0.0)

    def test_decreasing_edges_are_refused(self) -> None:
        path = self.save_npz(edges={"CH0": (10, 20, 15)})

        with self.assertRaises(LaAnalysisError) as caught:
            CaptureData.load(path)
        message = str(caught.exception)
        self.assertIn("CH0", message)
        self.assertIn("15", message)
        self.assertIn("not strictly increasing", message)

    def test_repeated_edges_are_refused(self) -> None:
        path = self.save_npz(edges={"CH0": (10, 10)})

        with self.assertRaises(LaAnalysisError) as caught:
            CaptureData.load(path)
        self.assertIn("not strictly increasing", str(caught.exception))

    def test_negative_edge_position_is_refused(self) -> None:
        # save_npz stores uint64, which cannot hold -5; build the array here.
        path = os.path.join(self.root, "capture.npz")
        np.savez(
            path,
            meta=np.asarray(json.dumps(DEFAULT_META)),
            pos_CH0=np.asarray((-5, 3), dtype=np.int64),
        )

        with self.assertRaises(LaAnalysisError) as caught:
            CaptureData.load(path)
        message = str(caught.exception)
        self.assertIn("CH0", message)
        self.assertIn("-5", message)
        self.assertIn("negative edge position", message)

    def test_truncated_npz_is_refused(self) -> None:
        # A download that stopped mid-file leaves the ZIP magic but no
        # readable archive; zipfile.BadZipFile must become LaAnalysisError.
        path = os.path.join(self.root, "capture.npz")
        with open(path, "wb") as handle:
            handle.write(b"PK\x03\x04" + b"\x00" * 40)

        with self.assertRaises(LaAnalysisError) as caught:
            CaptureData.load(path)
        self.assertIn("not a readable logic-analyzer capture", str(caught.exception))

    def test_float_edge_array_is_refused(self) -> None:
        # int() would truncate 1.9 to 1 and hide a damaged archive.
        path = os.path.join(self.root, "capture.npz")
        np.savez(
            path,
            meta=np.asarray(json.dumps(DEFAULT_META)),
            pos_CH0=np.asarray((1.9, 2.1), dtype=np.float64),
        )

        with self.assertRaises(LaAnalysisError) as caught:
            CaptureData.load(path)
        self.assertIn("not a 1-D integer array", str(caught.exception))

    def test_string_edge_array_is_refused(self) -> None:
        path = os.path.join(self.root, "capture.npz")
        np.savez(
            path,
            meta=np.asarray(json.dumps(DEFAULT_META)),
            pos_CH0=np.asarray(("1", "2")),
        )

        with self.assertRaises(LaAnalysisError) as caught:
            CaptureData.load(path)
        self.assertIn("not a 1-D integer array", str(caught.exception))

    def test_two_dimensional_edge_array_is_refused(self) -> None:
        path = os.path.join(self.root, "capture.npz")
        np.savez(
            path,
            meta=np.asarray(json.dumps(DEFAULT_META)),
            pos_CH0=np.asarray([[1, 2]], dtype=np.uint64),
        )

        with self.assertRaises(LaAnalysisError) as caught:
            CaptureData.load(path)
        self.assertIn("not a 1-D integer array", str(caught.exception))


def _corrupt_member(path: str, offset: int, *, compress: bool = False) -> bytes:
    """Flip one byte inside ``pos_CH0.npy``, leaving the archive readable.

    ``offset`` is into the member's stored data: a few bytes in keeps the
    header and the CRCs structurally intact, while the first bytes of a
    deflated stream are its block header, which decompresses to garbage.
    """
    with open(path, "rb") as handle:
        raw = handle.read()
    source = zipfile.ZipFile(io.BytesIO(raw))
    members = {name: source.read(name) for name in source.namelist()}
    buffer = io.BytesIO()
    with zipfile.ZipFile(
        buffer, "w", zipfile.ZIP_DEFLATED if compress else zipfile.ZIP_STORED
    ) as archive:
        for name, payload in members.items():
            archive.writestr(name, payload)
    data = bytearray(buffer.getvalue())
    info = zipfile.ZipFile(io.BytesIO(bytes(data))).getinfo("pos_CH0.npy")
    data[info.header_offset + 30 + len(info.filename) + offset] ^= 0xFF
    return bytes(data)


def _string_member(text: str) -> bytes:
    """A 0-d ``<U`` ``.npy`` holding ``text``, as ``np.asarray(str)`` writes."""
    header = "{'descr': '<U%d', 'fortran_order': False, 'shape': (), }" % len(text)
    padded = header + " " * ((64 - (10 + len(header) + 1) % 64) % 64) + "\n"
    return (
        b"\x93NUMPY\x01\x00"
        + len(padded).to_bytes(2, "little")
        + padded.encode("latin-1")
        + text.encode("utf-32-le")
    )


class StartingLevelTest(CaptureDataTest):
    """The level each channel began at, and the refusal of a nonsense one."""

    def test_levels_are_read_from_the_metadata(self) -> None:
        meta = dict(DEFAULT_META, levels={"CH0": 1, "CH1": 0})

        data = self.load(meta, edges={"CH0": (1,), "CH1": (2,)})

        self.assertEqual(data.levels, {"CH0": 1, "CH1": 0})
        self.assertEqual(data.initial_level("CH0"), 1)
        self.assertEqual(data.initial_level("CH1"), 0)

    def test_a_capture_without_levels_reports_none(self) -> None:
        # Archives written before the key existed are older, not damaged.
        data = self.load(edges={"CH0": (1,)})

        self.assertEqual(data.levels, {})
        self.assertIsNone(data.initial_level("CH0"))

    def test_a_channel_with_no_edges_has_no_level(self) -> None:
        data = self.load(edges={"CH0": (1,)})

        self.assertIsNone(data.initial_level("CH9"))
        self.assertEqual(data.initial_level("CH9", default=0), 0)

    def test_a_level_other_than_zero_or_one_is_refused(self) -> None:
        for level in (2, -1, "high", True, None):
            with self.subTest(level=level):
                meta = dict(DEFAULT_META, levels={"CH0": level})
                with self.assertRaises(LaAnalysisError):
                    self.load(meta, edges={"CH0": (1,)})

    def test_a_non_object_levels_map_is_refused(self) -> None:
        meta = dict(DEFAULT_META, levels=[1, 0])

        with self.assertRaises(LaAnalysisError):
            self.load(meta, edges={"CH0": (1,)})


class StdlibReaderTest(CaptureDataTest):
    """``capture_from_npz`` reads what numpy wrote, without numpy."""

    def test_it_agrees_with_the_numpy_loader(self) -> None:
        edges = {"CH0": ASYMMETRIC, "CH1": ()}
        path = self.save_npz(
            dict(DEFAULT_META, levels={"CH0": 1}), edges=edges
        )
        with open(path, "rb") as handle:
            data = capture_from_npz(handle.read())
        loaded = CaptureData.load(path)

        self.assertEqual(data.samplerate, loaded.samplerate)
        self.assertEqual(data.samples, loaded.samples)
        self.assertEqual(data.edges, loaded.edges)
        self.assertEqual(data.levels, loaded.levels)

    def test_it_refuses_bytes_that_are_not_an_archive(self) -> None:
        with self.assertRaises(LaAnalysisError):
            capture_from_npz(b"not a zip file")

    def test_it_refuses_an_archive_without_meta(self) -> None:
        path = os.path.join(self.root, "no_meta.npz")
        np.savez(path, pos_CH0=np.asarray((1,), dtype=np.uint64))
        with open(path, "rb") as handle:
            with self.assertRaises(LaAnalysisError) as caught:
                capture_from_npz(handle.read())
        self.assertIn("meta", str(caught.exception))

    def test_it_refuses_edges_that_go_backwards(self) -> None:
        path = self.save_npz(edges={"CH0": (5, 4)})
        with open(path, "rb") as handle:
            with self.assertRaises(LaAnalysisError):
                capture_from_npz(handle.read())

    def test_it_refuses_a_float_edge_array(self) -> None:
        path = os.path.join(self.root, "floats.npz")
        np.savez(
            path,
            meta=np.asarray(json.dumps(DEFAULT_META)),
            pos_CH0=np.asarray((1.5, 2.5)),
        )
        with open(path, "rb") as handle:
            with self.assertRaises(LaAnalysisError):
                capture_from_npz(handle.read())

    def test_it_reads_a_capture_with_no_levels(self) -> None:
        path = self.save_npz(edges={"CH0": (1,)})
        with open(path, "rb") as handle:
            data = capture_from_npz(handle.read())
        self.assertEqual(data.levels, {})

    def test_it_refuses_non_strict_integer_metadata(self) -> None:
        # Same rule as CaptureData.load(): no truncation of 1.9, no True as 1,
        # and no OverflowError escaping for the infinity of 1e309.
        for field in ("samplerate", "samples"):
            for raw in ("1.9", "-0.5", "true", "false", "1e309", "null", '"7"'):
                with self.subTest(field=field, raw=raw):
                    base = dict(DEFAULT_META)
                    base[field] = "__RAW__"
                    meta_text = json.dumps(base).replace('"__RAW__"', raw)
                    path = self.save_npz(meta=meta_text)
                    with open(path, "rb") as handle:
                        with self.assertRaises(LaAnalysisError):
                            capture_from_npz(handle.read())

    def test_a_damaged_archive_is_a_analysis_error(self) -> None:
        # The archive comes from another machine, and the caller only catches
        # LaAnalysisError: a CRC mismatch, a broken deflate stream, a stub .npy
        # and a width-less dtype must all arrive as that class, not as the
        # standard library's own exception.
        stubs = {
            "not a zip": b"\x93NUMPY" + b"\x00" * 32,
            "short npy": b"PK\x05\x06" + b"\x00" * 18,
            "crc": _corrupt_member(self.save_npz(edges={"CH0": (1, 2)}), 20),
            # The first bytes of a deflate stream are the code lengths, so a
            # flip there is zlib.error rather than the CRC check's BadZipFile.
            "deflate": _corrupt_member(
                self.save_npz(edges={"CH0": (1, 2)}), 0, compress=True
            ),
        }
        for name, payload in stubs.items():
            with self.subTest(name=name):
                with self.assertRaises(LaAnalysisError):
                    capture_from_npz(payload)

    def test_a_dtype_without_a_width_is_refused(self) -> None:
        path = os.path.join(self.root, "nowidth.npz")
        # A hand-made member whose header claims descr '<u' (no width).
        header = "{'descr': '<u', 'fortran_order': False, 'shape': (2,), }"
        padded = header + " " * ((64 - (10 + len(header) + 1) % 64) % 64) + "\n"
        member = (
            b"\x93NUMPY\x01\x00"
            + len(padded).to_bytes(2, "little")
            + padded.encode("latin-1")
            + b"\x01\x00"
        )
        with zipfile.ZipFile(path, "w") as archive:
            archive.writestr("meta.npy", _string_member(json.dumps(DEFAULT_META)))
            archive.writestr("pos_CH0.npy", member)
        with open(path, "rb") as handle:
            with self.assertRaises(LaAnalysisError):
                capture_from_npz(handle.read())


class ImportWithoutNumpyTest(unittest.TestCase):
    """The package must import on a machine without numpy."""

    #: Python source run in a subprocess: reject numpy, then import the module.
    PROBE = """\
import sys

sys.path.insert(0, {tools!r})


class NoNumpy:
    def find_spec(self, name, path=None, target=None):
        if name == "numpy" or name.startswith("numpy."):
            raise ImportError("numpy is blocked for this probe")
        return None


sys.meta_path.insert(0, NoNumpy())
import lab.instruments.logic_analyzer.analysis as module

assert "numpy" not in vars(module)
assert "np" not in vars(module)
print("ok")
"""

    def test_numpy_is_not_a_module_global(self) -> None:
        self.assertNotIn("numpy", vars(la_analysis))
        self.assertNotIn("np", vars(la_analysis))

    def test_module_imports_with_numpy_blocked(self) -> None:
        script = self.PROBE.format(tools=TOOLS_DIR)
        result = subprocess.run(
            [sys.executable, "-I", "-c", script],
            capture_output=True,
            text=True,
            encoding="utf-8",
            timeout=120,
        )

        self.assertEqual(
            result.returncode,
            0,
            f"stdout={result.stdout!r} stderr={result.stderr!r}",
        )
        self.assertEqual(result.stdout.strip(), "ok")


if __name__ == "__main__":  # pragma: no cover - manual run
    unittest.main()
