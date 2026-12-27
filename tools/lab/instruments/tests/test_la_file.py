# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Tests for :mod:`lab.instruments.logic_analyzer.file`, the two views people open a capture in.

What is pinned is what those two programs read, not what the writer finds
convenient: the ``.kvdat`` layout Kingst VIS parses (magic, four header
integers, one block per channel, the end marker it stops at) and sigrok's
srzip members, bit order and metadata. Both formats are lossless, so a capture
made here and read back must reproduce its edges sample for sample.

The layout was established against twelve real Kingst VIS captures and against
Kingst VIS 3.6.5 itself; ``lab.instruments.logic_analyzer.file``'s module docstring states it, and
the regression at the bottom re-reads one such capture when the machine has
one, and skips -- visibly -- when it does not.
"""

from __future__ import annotations

import os
import struct
import unittest
import zipfile
from unittest import mock

from _support import SdkTestCase

from lab.instruments.logic_analyzer.analysis import CaptureData
from lab.instruments.logic_analyzer.file import KVDAT_BLOCK_MAGIC
from lab.instruments.logic_analyzer.file import KVDAT_CHANNEL_SLOTS
from lab.instruments.logic_analyzer.file import KVDAT_MAGIC
from lab.instruments.logic_analyzer.file import save_kvdat
from lab.instruments.logic_analyzer.file import save_srzip


def capture(
    edges,
    *,
    samplerate=1_000_000,
    samples=1_000,
    levels=None,
    meta=None,
) -> CaptureData:
    """A capture from ``{channel: edges}``, without going through a file."""
    decoded = {
        "samplerate": samplerate,
        "samples": samples,
        "channels": sorted(edges),
        "trigger": {},
        "levels": dict(levels or {}),
    }
    return CaptureData(
        samplerate=samplerate,
        samples=samples,
        meta=meta if meta is not None else decoded,
        edges={name: tuple(value) for name, value in edges.items()},
        levels=dict(levels or {}),
    )


def kvdat_fields(path):
    """Split a written ``.kvdat`` into its settings text and its data blocks.

    Mirrors what Kingst VIS does: find the magic, read the four header
    integers, then walk the channel blocks by their record counts. Any byte
    left over is a failure of the writer, so the walk returns it too.
    """
    with open(path, "rb") as handle:
        data = handle.read()
    where = data.find(KVDAT_MAGIC)
    if where < 0:
        raise AssertionError("the file has no kvdat magic")
    settings = data[:where].decode("utf-8")
    body = data[where + len(KVDAT_MAGIC):]
    samples, samplerate, trigger, declared = struct.unpack_from("<QQQQ", body, 0)
    offset = 32
    blocks = []
    while offset + 16 <= len(body):
        magic, channel, level, reserved, count = struct.unpack_from(
            "<IBBHQ", body, offset
        )
        offset += 16
        records = [
            struct.unpack_from("<IB", body, offset + index * 5)
            for index in range(count)
        ]
        offset += count * 5
        blocks.append(
            {
                "magic": magic,
                "channel": channel,
                "level": level,
                "reserved": reserved,
                "records": records,
            }
        )
    return {
        "settings": settings,
        "header": (samples, samplerate, trigger, declared),
        "blocks": blocks,
        "trailing": len(body) - offset,
    }


def srzip_members(path):
    with zipfile.ZipFile(path) as archive:
        return {name: archive.read(name) for name in archive.namelist()}


class KvdatTest(SdkTestCase):
    """.kvdat as Kingst VIS reads it."""

    def save(self, capture_data, **kwargs):
        path = os.path.join(self.root, kwargs.pop("name", "capture.kvdat"))
        return save_kvdat(path, capture_data, **kwargs)

    def test_the_header_is_the_four_integers_kingst_reads(self):
        path = self.save(
            capture({"CH0": (10, 20)}, samplerate=48_000_000, samples=99)
        )
        samples, samplerate, trigger, declared = kvdat_fields(path)["header"]
        self.assertEqual(samples, 99)
        self.assertEqual(samplerate, 48_000_000)
        # Sample 0 is the time zero of both exported formats.
        self.assertEqual(trigger, 0)
        # The slot count, not the number of blocks: writing the block count
        # makes Kingst VIS open the file with an empty waveform.
        self.assertEqual(declared, KVDAT_CHANNEL_SLOTS)

    def test_each_channel_block_mirrors_its_edges(self):
        path = self.save(
            capture({"CH0": (10, 20), "CH1": (5,)}), levels={"CH0": 0, "CH1": 1}
        )
        blocks = kvdat_fields(path)["blocks"]
        self.assertEqual([block["channel"] for block in blocks], [0, 1])
        self.assertEqual([block["level"] for block in blocks], [0, 1])
        for block in blocks:
            self.assertEqual(block["magic"], KVDAT_BLOCK_MAGIC)
            self.assertEqual(block["reserved"], 0)
        # One record per edge plus the end marker.
        self.assertEqual(
            [record[0] for record in blocks[0]["records"]], [10, 20, 1000]
        )
        self.assertEqual(
            [record[0] for record in blocks[1]["records"]], [5, 1000]
        )
        self.assertEqual([record[1] for record in blocks[0]["records"]], [0, 0, 0])

    def test_the_end_marker_is_the_sample_count(self):
        # Kingst VIS stops the waveform at the last record; a block that ends
        # on the last edge loses everything after it.
        path = self.save(capture({"CH0": (10,)}, samples=777))
        records = kvdat_fields(path)["blocks"][0]["records"]
        self.assertEqual(records[-1], (777, 0))

    def test_a_capture_with_no_edges_still_ends_the_waveform(self):
        path = self.save(capture({"CH0": (), "CH1": ()}, samples=512))
        for block in kvdat_fields(path)["blocks"]:
            self.assertEqual(block["records"], [(512, 0)])

    def test_channels_are_written_in_device_order(self):
        # CH10 sorts after CH2 as text and before it as a device index.
        path = self.save(capture({"CH10": (1,), "CH2": (2,), "CH0": (3,)}))
        self.assertEqual(
            [block["channel"] for block in kvdat_fields(path)["blocks"]],
            [0, 2, 10],
        )

    def test_the_settings_snapshot_names_the_signals(self):
        path = self.save(
            capture({"CH0": (1,), "CH1": (2,)}, levels={"CH1": 1}),
            names={"CH0": "USB_DP", "CH1": "USB_DM"},
        )
        settings = kvdat_fields(path)["settings"]
        self.assertIn("<chnShowName0>USB_DP</chnShowName0>", settings)
        self.assertIn("<chnShowName1>USB_DM</chnShowName1>", settings)
        self.assertIn("<chnShowIndex>0,1</chnShowIndex>", settings)
        self.assertIn(
            "<chnEnable>1,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0</chnEnable>", settings
        )
        self.assertIn("<smpDepth>1000</smpDepth>", settings)
        self.assertIn("<smpFrequ>1000000</smpFrequ>", settings)

    def test_an_unnamed_channel_keeps_its_device_name(self):
        path = self.save(capture({"CH3": (1,)}))
        self.assertIn(
            "<chnShowName3>CH3</chnShowName3>", kvdat_fields(path)["settings"]
        )

    def test_a_signal_name_cannot_break_the_settings_xml(self):
        path = self.save(
            capture({"CH0": (1,)}), names={"CH0": "D<0> & 'B'"}
        )
        settings = kvdat_fields(path)["settings"]
        # The angle brackets and the ampersand end the element early or start
        # an entity; a quote inside text content is legal XML and stays.
        self.assertIn("<chnShowName0>D&lt;0&gt; &amp; 'B'</chnShowName0>", settings)
        self.assertNotIn("<chnShowName0>D<0>", settings)

    def test_the_level_override_wins_over_the_capture(self):
        path = self.save(
            capture({"CH0": (1,)}), levels={"CH0": 1}
        )
        self.assertEqual(kvdat_fields(path)["blocks"][0]["level"], 1)

    def test_a_capture_without_levels_starts_low(self):
        # An older agent recorded no level; 0 is the only choice, and it is
        # what every real capture happens to be for most channels.
        path = self.save(capture({"CH0": (1,)}))
        self.assertEqual(kvdat_fields(path)["blocks"][0]["level"], 0)

    def test_the_file_holds_nothing_after_the_last_block(self):
        path = self.save(capture({"CH0": (1, 2), "CH1": (3,)}))
        self.assertEqual(kvdat_fields(path)["trailing"], 0)


class SrzipTest(SdkTestCase):
    """.sr as libsigrok reads it."""

    def save(self, capture_data, **kwargs):
        path = os.path.join(self.root, kwargs.pop("name", "capture.sr"))
        return save_srzip(path, capture_data, **kwargs)

    def test_the_archive_has_the_three_members(self):
        members = srzip_members(self.save(capture({"CH0": (1,)})))
        self.assertEqual(set(members), {"version", "metadata", "logic-1-1"})
        self.assertEqual(members["version"], b"2")

    def test_the_metadata_lays_out_the_samples(self):
        members = srzip_members(
            self.save(
                capture({"CH0": (1,), "CH1": (2,)}, samplerate=1_000),
                names={"CH0": "USB_DP"},
            )
        )
        metadata = members["metadata"].decode("utf-8").splitlines()
        self.assertIn("[device 1]", metadata)
        self.assertIn("capturefile=logic-1", metadata)
        self.assertIn("total probes=2", metadata)
        self.assertIn("samplerate=1000", metadata)
        self.assertIn("probe1=USB_DP", metadata)
        self.assertIn("probe2=CH1", metadata)
        self.assertIn("unitsize=1", metadata)

    def test_one_bit_per_channel_in_one_byte(self):
        # CH0 low, CH1 high, CH2 low, CH3 high: the samples read 0b1010.
        path = self.save(
            capture(
                {"CH0": (), "CH1": (), "CH2": (), "CH3": ()},
                samples=3,
                levels={"CH0": 0, "CH1": 1, "CH2": 0, "CH3": 1},
            )
        )
        self.assertEqual(srzip_members(path)["logic-1-1"], b"\x0a\x0a\x0a")

    def test_an_edge_flips_the_channel_from_then_on(self):
        # CH0 starts low and flips at 2: samples 0,1 low; 2,3 high.
        path = self.save(capture({"CH0": (2,)}, samples=4, levels={"CH0": 0}))
        self.assertEqual(
            srzip_members(path)["logic-1-1"], bytes([0b0, 0b0, 0b1, 0b1])
        )

    def test_a_channel_that_starts_high_inverts_the_waveform(self):
        low = self.save(capture({"CH0": (2,)}, samples=4, levels={"CH0": 0}),
                        name="low.sr")
        high = self.save(capture({"CH0": (2,)}, samples=4, levels={"CH0": 1}),
                         name="high.sr")
        self.assertEqual(
            srzip_members(low)["logic-1-1"], bytes([0b0, 0b0, 0b1, 0b1])
        )
        self.assertEqual(
            srzip_members(high)["logic-1-1"], bytes([0b1, 0b1, 0b0, 0b0])
        )

    def test_more_than_eight_channels_use_two_bytes_per_sample(self):
        channels = {f"CH{index}": () for index in range(12)}
        levels = {f"CH{index}": 1 for index in range(12)}
        path = self.save(capture(channels, samples=2, levels=levels))
        members = srzip_members(path)
        self.assertIn(b"unitsize=2", members["metadata"])
        # Twelve ones: byte 0 is channels 0..7, byte 1 is 8..11.
        self.assertEqual(members["logic-1-1"], b"\xff\x0f" * 2)

    def test_the_sample_file_is_samples_times_unitsize(self):
        path = self.save(
            capture(
                {f"CH{index}": () for index in range(9)}, samples=7,
                levels={"CH0": 1},
            )
        )
        # Nine channels no longer fit one byte: unitsize 2, seven samples.
        self.assertIn(b"unitsize=2", srzip_members(path)["metadata"])
        self.assertEqual(len(srzip_members(path)["logic-1-1"]), 7 * 2)

    def test_the_same_capture_writes_the_same_bytes_twice(self):
        data = capture({"CH0": (3,), "CH1": (5,)}, levels={"CH1": 1})
        first = self.save(data, name="first.sr")
        second = self.save(data, name="second.sr")
        with open(first, "rb") as left, open(second, "rb") as right:
            self.assertEqual(left.read(), right.read())


class RoundTripTest(SdkTestCase):
    """Both formats are lossless: the edges and levels survive the file."""

    def test_kvdat_replays_the_edges(self):
        edges = {"CH0": (10, 30, 70), "CH1": (20,)}
        path = os.path.join(self.root, "rt.kvdat")
        save_kvdat(path, capture(edges, samples=100), levels={"CH0": 1})
        blocks = kvdat_fields(path)["blocks"]
        for block in blocks:
            channel = f"CH{block['channel']}"
            self.assertEqual(
                tuple(record[0] for record in block["records"][:-1]),
                edges[channel],
            )
        self.assertEqual(blocks[0]["level"], 1)

    def test_srzip_replays_the_edges(self):
        # Decode the sample bytes back into edges and compare.
        edges = {"CH0": (2, 5), "CH1": (3,)}
        levels = {"CH0": 0, "CH1": 1}
        path = os.path.join(self.root, "rt.sr")
        save_srzip(path, capture(edges, samples=8), levels=levels)
        samples = srzip_members(path)["logic-1-1"]
        for slot, channel in enumerate(("CH0", "CH1")):
            bits = [(byte >> slot) & 1 for byte in samples]
            self.assertEqual(bits[0], levels[channel])
            replayed = tuple(
                index for index in range(1, len(bits)) if bits[index] != bits[index - 1]
            )
            self.assertEqual(replayed, edges[channel])


class RefusalTest(SdkTestCase):
    """A capture that cannot be written is refused, not written wrong."""

    def save(self, capture_data):
        return save_kvdat(os.path.join(self.root, "x.kvdat"), capture_data)

    def test_a_capture_with_no_channel_is_refused(self):
        with self.assertRaises(ValueError):
            self.save(capture({}))

    def test_a_capture_with_no_samples_is_refused(self):
        with self.assertRaises(ValueError):
            self.save(capture({"CH0": ()}, samples=0))

    def test_a_channel_that_is_not_numbered_is_refused(self):
        # PWM1 is a real channel of the device but not a logic one; inventing
        # a slot for it would put the data on the wrong pin.
        with self.assertRaises(ValueError):
            self.save(capture({"PWM1": (1,)}))

    def test_a_channel_past_the_last_slot_is_refused(self):
        with self.assertRaises(ValueError):
            self.save(capture({"CH16": (1,)}))

    def test_a_level_that_is_not_zero_or_one_is_refused(self):
        with self.assertRaises(ValueError):
            save_kvdat(
                os.path.join(self.root, "x.kvdat"),
                capture({"CH0": (1,)}),
                levels={"CH0": 2},
            )

    def test_an_edge_past_the_declared_end_is_refused(self):
        # `--time` used to round a capture to whole milliseconds while the
        # archive's sample count did not, so this is reachable: srzip would
        # index past its buffer and kvdat would write after the end marker.
        capture_data = capture({"CH0": (10, 200)}, samples=100)
        for name, write in (("x.kvdat", save_kvdat), ("x.sr", save_srzip)):
            with self.subTest(name=name):
                path = os.path.join(self.root, name)
                with self.assertRaises(ValueError) as caught:
                    write(path, capture_data)
                self.assertIn("CH0", str(caught.exception))
                self.assertIn("200", str(caught.exception))
                self.assertFalse(os.path.exists(path))

    def test_an_edge_on_the_last_sample_is_still_accepted(self):
        # Positions are sample indices, so the last usable one is samples - 1.
        path = os.path.join(self.root, "last.kvdat")
        save_kvdat(path, capture({"CH0": (99,)}, samples=100))
        self.assertEqual(
            kvdat_fields(path)["blocks"][0]["records"], [(99, 0), (100, 0)]
        )


class AtomicWriteTest(SdkTestCase):
    """A failed write leaves the previous file alone."""

    def test_a_failure_mid_write_keeps_the_old_file(self):
        path = os.path.join(self.root, "keep.kvdat")
        with open(path, "wb") as handle:
            handle.write(b"previous contents")
        with mock.patch(
            "lab.instruments.logic_analyzer.file.os.replace", side_effect=OSError("disk full")
        ):
            with self.assertRaises(OSError):
                save_kvdat(path, capture({"CH0": (1,)}))
        with open(path, "rb") as handle:
            self.assertEqual(handle.read(), b"previous contents")
        self.assertEqual(
            [entry for entry in os.listdir(self.root) if entry.endswith(".part")],
            [],
        )


#: Captures made with Kingst VIS, used to pin the reader against the real tool.
#: They are somebody's bench logs, so they are not in the repository: point
#: ``LA_KVDAT_SAMPLE`` at one, or the regression skips.
SAMPLE_ENV = "LA_KVDAT_SAMPLE"


@unittest.skipUnless(
    os.environ.get(SAMPLE_ENV), f"set {SAMPLE_ENV} to a real .kvdat to run this"
)
class RealCaptureTest(SdkTestCase):
    """A real capture's edges and blocks survive a re-encode unchanged.

    Everything is compared byte for byte except ``trigger_pos``: a real file
    records where its trigger fired, and this writer always says sample 0 so
    the ``.kvdat`` and the srzip share a time zero (sigrok does not report
    where a Kingst trigger landed, so there is no honest value to copy).
    """

    def test_a_real_capture_reencodes_identically(self):
        source = os.environ[SAMPLE_ENV]
        fields = kvdat_fields(source)
        samples, samplerate, _trigger, declared = fields["header"]
        edges = {}
        levels = {}
        for block in fields["blocks"]:
            records = block["records"]
            self.assertEqual(
                records[-1][0], samples,
                f"block {block['channel']} ends at {records[-1][0]}, "
                f"not at the declared {samples} samples",
            )
            edges[f"CH{block['channel']}"] = tuple(
                record[0] for record in records[:-1]
            )
            levels[f"CH{block['channel']}"] = block["level"]

        written = os.path.join(self.root, "again.kvdat")
        save_kvdat(
            written,
            capture(edges, samplerate=samplerate, samples=samples, levels=levels),
        )
        again = kvdat_fields(written)
        self.assertEqual(again["header"], (samples, samplerate, 0, declared))
        self.assertEqual(again["blocks"], fields["blocks"])
        self.assertEqual(again["trailing"], 0)


if __name__ == "__main__":
    unittest.main()
