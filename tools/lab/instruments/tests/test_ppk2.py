# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Self-tests for the self-implemented PPK2 backend.

No PPK2 is involved: the serial port is a fake that answers metadata and
streams synthetic frames, and the port enumeration is a list the test builds.
Everything above those two seams -- voltage encoding, metadata parsing,
alignment, the decoder's state machine, the reader thread and port discovery --
is the production code.
"""

from __future__ import annotations

import os
import sys
import tempfile
import threading
import time
import types
import unittest
from types import SimpleNamespace
from unittest import mock

import numpy as np

from _support import LabTestCase

from lab.instruments.ppk2 import protocol
from lab.instruments.ppk2 import serial_link
from lab.instruments.ppk2.backend import SerialPpk2Backend
from lab.instruments.ppk2.base import DIGITAL_CHANNELS
from lab.instruments.ppk2.base import Ppk2Options
from lab.instruments.ppk2.base import SAMPLE_RATE_HZ
from lab.instruments.ppk2.errors import Ppk2Capability
from lab.instruments.ppk2.errors import Ppk2CaptureFailed
from lab.instruments.ppk2.errors import Ppk2Unavailable
from lab.instruments.ppk2.errors import Ppk2WriteFailed
from lab.instruments.ppk2.protocol import Calibration
from lab.instruments.ppk2.protocol import DEFAULT_RESISTANCE
from lab.instruments.ppk2.serial_link import PortInfo
from lab.instruments.ppk2.serial_link import group_devices
from lab.instruments.ppk2.serial_link import list_ppk2_ports

METADATA = (
    "VDD: 3300\n"
    "R0: 1031.64\n"
    "GS0: 1\n"
    "Calibrated: True\n"
    "HW: 1\n"
    "IA: 190\n"
    "END\n"
)


def a_frame(adc: int, rng: int = 0, counter: int = 0, logic: int = 0) -> int:
    """One 32-bit frame: 14-bit ADC, 3-bit range, 6-bit counter, 8 logic bits."""
    return (
        ((logic & 0xFF) << 24)
        | ((counter & 0x3F) << 18)
        | ((rng & 0x7) << 14)
        | (adc & 0x3FFF)
    )


def a_stream(frames) -> bytes:
    return b"".join(int(frame).to_bytes(4, "little") for frame in frames)


class ChunkedPpk2Port:
    """A pyserial stand-in that returns its metadata in preset chunks."""

    def __init__(self, chunks) -> None:
        self.chunks = list(chunks)
        self.index = 0

    @property
    def in_waiting(self):
        if self.index >= len(self.chunks):
            return 0
        return len(self.chunks[self.index])

    def write(self, data):
        return len(data)

    def read(self, size):
        if self.index >= len(self.chunks):
            time.sleep(0.001)
            return b""
        chunk = self.chunks[self.index]
        self.index += 1
        return chunk

    def reset_input_buffer(self):
        return None


def make_directory_link(target: str, link: str) -> None:
    """Create a directory symlink, or a junction where Windows needs a hand."""
    if os.name == "nt":
        import _winapi

        _winapi.CreateJunction(target, link)
    else:
        os.symlink(target, link, target_is_directory=True)


class SerialTimeoutException(Exception):
    """Stand-in for pyserial's write timeout, matched by class name."""


class FakePpk2Port:
    """A pyserial handle whose metadata and sample bytes the test chooses."""

    def __init__(
        self,
        *,
        metadata: bytes = METADATA.encode(),
        samples: bytes = b"",
        answers_metadata: bool = True,
        start_delay_s: float = 0.0,
        endless: bool = False,
    ) -> None:
        self.metadata = metadata
        self.samples = samples
        self.answers_metadata = answers_metadata
        self.start_delay_s = start_delay_s
        #: Wrap the stream instead of ending it, for a runaway device.
        self.endless = endless
        self._stream_started_at = None
        self.writes = []
        self.closed = 0
        self.is_open = True
        self.baudrate = None
        self.fail_reads = False
        self.fail_writes = False
        #: Exception the next write raises before applying the command.
        self.write_error = None
        #: Report one byte less than ``len(data)`` as written.
        self.short_write = False
        #: Number of ``reset_input_buffer`` calls.
        self.resets = 0
        #: Set to make ``read`` block on ``release_read`` like a stuck driver.
        self.block_reads = threading.Event()
        self.release_read = threading.Event()
        self.failed = threading.Event()
        self.drained = threading.Event()
        self.drained.set()
        self._pending = bytearray()
        self._cursor = 0
        self._measuring = False

    @property
    def in_waiting(self) -> int:
        pending = len(self._pending)
        if self._measuring:
            pending += len(self.samples) - self._cursor
        return pending

    def write(self, data) -> int:
        command = bytes(data)
        self.writes.append(command)
        if self.write_error is not None:
            raise self.write_error
        if self.fail_writes:
            raise OSError("simulated unplug")
        if command == protocol.GET_METADATA:
            if self.answers_metadata:
                self._pending.extend(self.metadata)
        elif command == protocol.START_MEASURING:
            self._measuring = True
            self._cursor = 0
            self._stream_started_at = time.monotonic()
            self.drained.clear()
        elif command == protocol.STOP_MEASURING:
            self._measuring = False
            self.drained.set()
        if self.short_write:
            return len(command) - 1
        return len(command)

    def read(self, size: int) -> bytes:
        if self.fail_reads:
            self.failed.set()
            raise OSError("simulated unplug")
        if self.block_reads.is_set():
            self.release_read.wait(5.0)
            return b""
        if self._pending:
            piece = bytes(self._pending[:size])
            del self._pending[:size]
            return piece
        if self._measuring and (self.endless or self._cursor < len(self.samples)):
            if (
                self.start_delay_s
                and self._stream_started_at is not None
                and time.monotonic() - self._stream_started_at
                < self.start_delay_s
            ):
                time.sleep(0.001)
                return b""
            end = min(len(self.samples), self._cursor + max(1, size))
            piece = self.samples[self._cursor : end]
            self._cursor = end
            if self._cursor >= len(self.samples):
                if self.endless:
                    self._cursor = 0
                else:
                    self.drained.set()
            return piece
        time.sleep(0.001)
        return b""

    def reset_input_buffer(self) -> None:
        self.resets += 1
        self._pending.clear()

    def close(self) -> None:
        self.closed += 1
        self.is_open = False


class FakeSerialFactory:
    """One fake handle per port, so a test can inspect what was opened."""

    def __init__(self, devices) -> None:
        self.devices = dict(devices)
        self.opened = []

    def __call__(self, device, **kwargs):
        self.opened.append(device)
        handle = self.devices[device]
        handle.baudrate = kwargs.get("baudrate")
        return handle


def a_port(device: str, serial_number: str = "SER1") -> SimpleNamespace:
    """A port that both the Windows and the POSIX discovery rules accept."""
    return SimpleNamespace(
        device=device,
        description=f"nRF Connect USB CDC ACM ({device})",
        product="PPK2",
        serial_number=serial_number,
        location=device,
    )


class Ppk2TestCase(LabTestCase):
    def make_backend(self, port="COM7", handles=None, ports=None):
        handles = handles or {"COM7": FakePpk2Port()}
        factory = FakeSerialFactory(handles)
        backend = SerialPpk2Backend(
            Ppk2Options(port=port, voltage_mv=3300),
            serial_factory=factory,
            ports_factory=lambda: list(ports or []),
        )
        return backend, factory

    def open_backend(self, port="COM7", handles=None, ports=None):
        backend, factory = self.make_backend(port, handles, ports)
        backend.open()
        self.addCleanup(backend.close)
        return backend, factory


class TestVoltageEncoding(unittest.TestCase):
    def test_known_voltages_encode_to_the_documented_bytes(self):
        self.assertEqual(protocol.encode_voltage(800), b"\x0d\x03\x20")
        self.assertEqual(protocol.encode_voltage(3300), b"\x0d\x0c\xe4")
        self.assertEqual(protocol.encode_voltage(3800), b"\x0d\x0e\xd8")
        self.assertEqual(protocol.encode_voltage(5000), b"\x0d\x13\x88")

    def test_out_of_range_is_refused_rather_than_clamped(self):
        for voltage in (799, 5001):
            with self.assertRaises(Ppk2Capability):
                protocol.encode_voltage(voltage)


class TestMetadata(unittest.TestCase):
    def test_reads_until_end(self):
        port = FakePpk2Port()
        text = protocol.read_metadata(port)
        self.assertIn("END", text)
        self.assertEqual(port.writes, [protocol.GET_METADATA])

    def test_end_inside_a_value_does_not_end_the_read(self):
        class ChunkedPort:
            def __init__(self):
                self.chunks = [
                    b"VDD: 3300\nHW: END\n",
                    b"R0: 1031.64\nCalibrated: True\nEND\n",
                ]
                self.index = 0

            @property
            def in_waiting(self):
                if self.index >= len(self.chunks):
                    return 0
                return len(self.chunks[self.index])

            def write(self, data):
                return len(data)

            def read(self, size):
                if self.index >= len(self.chunks):
                    time.sleep(0.001)
                    return b""
                chunk = self.chunks[self.index]
                self.index += 1
                return chunk

            def reset_input_buffer(self):
                return None

        port = ChunkedPort()
        text = protocol.read_metadata(port, timeout=1.0)
        self.assertIn("R0: 1031.64", text)
        self.assertEqual(port.index, 2)

    def test_zero_resistance_is_rejected(self):
        with self.assertRaises(Ppk2Unavailable):
            protocol.parse_metadata(
                "VDD: 3300\nR0: 0\nR1: 0\nCalibrated: True\nEND\n"
            )

    def test_missing_optional_fields_keep_the_defaults(self):
        calibration = protocol.parse_metadata(
            "VDD: 3300\nR0: 1031.64\nEND\n"
        )
        self.assertEqual(calibration.r, DEFAULT_RESISTANCE)
        self.assertEqual(calibration.gs, (1.0, 1.0, 1.0, 1.0, 1.0))
        self.assertEqual(calibration.zero, (0.0, 0.0, 0.0, 0.0, 0.0))
        self.assertIsNone(calibration.calibrated_flag())

    def test_a_metadata_block_without_the_required_fields_is_rejected(self):
        for text in (
            "VDD: 3300\nEND\n",  # no resistance range
            "R0: 1031.64\nEND\n",  # no VDD
            "VDD: inf\nR0: 1031.64\nEND\n",
            "VDD: 3300\nR0: inf\nEND\n",
            "VDD: 3300\nR0: nan\nEND\n",
            "VDD: 3300\nR0: 1031.64\nGS0: inf\nEND\n",
            "VDD: 3300\nR0: 1031.64\nGI0: abc\nEND\n",
        ):
            with self.subTest(text=text):
                with self.assertRaises(Ppk2Unavailable):
                    protocol.parse_metadata(text)

    def test_unrecognised_calibration_text_is_kept_verbatim(self):
        calibration = protocol.parse_metadata(
            "VDD: 3300\nR0: 1031.64\nCalibrated: maybe\nEND\n"
        )
        self.assertEqual(calibration.calibrated_flag(), "maybe")

    def test_no_metadata_within_the_budget_is_an_unavailable_port(self):
        port = FakePpk2Port(answers_metadata=False)
        with mock.patch("lab.instruments.ppk2.protocol.METADATA_TIMEOUT_S", 0.02):
            with self.assertRaises(Ppk2Unavailable):
                protocol.read_metadata(port)

    def test_vdd_outside_the_source_range_is_rejected(self):
        for vdd in ("799", "5001", "0", "-100"):
            with self.subTest(vdd=vdd):
                with self.assertRaises(Ppk2Unavailable):
                    protocol.parse_metadata(
                        f"VDD: {vdd}\nR0: 1031.64\nEND\n"
                    )

    def test_vdd_at_the_source_range_limits_is_accepted(self):
        for vdd in (800, 5000):
            with self.subTest(vdd=vdd):
                calibration = protocol.parse_metadata(
                    f"VDD: {vdd}\nR0: 1031.64\nEND\n"
                )
                self.assertEqual(calibration.vdd_mv, vdd)

    def test_only_a_newline_terminated_end_line_ends_metadata(self):
        self.assertFalse(protocol._metadata_ended(b"VDD: 3300\nEND"))
        self.assertFalse(
            protocol._metadata_ended(b"VDD: 3300\nENDPOINT: 1")
        )
        self.assertFalse(protocol._metadata_ended(b"VDD: 3300\nSEND\n"))
        self.assertTrue(protocol._metadata_ended(b"VDD: 3300\nEND\n"))
        self.assertTrue(protocol._metadata_ended(b"VDD: 3300\n  end \r\n"))

    def test_a_truncated_end_prefix_does_not_end_the_read(self):
        port = ChunkedPpk2Port(
            [
                b"VDD: 3300\nR0: 1031.64\nEND",
                b"POINT: 1\nEND\n",
            ]
        )
        text = protocol.read_metadata(port, timeout=1.0)
        self.assertEqual(port.index, 2)
        self.assertIn("R0: 1031.64", text)

    def test_an_end_line_split_across_chunks_finishes_the_read(self):
        port = ChunkedPpk2Port(
            [
                b"VDD: 3300\nR0: 1031.64\nEN",
                b"D\n",
            ]
        )
        text = protocol.read_metadata(port, timeout=1.0)
        self.assertEqual(port.index, 2)
        self.assertIn("R0: 1031.64", text)


class TestDecoding(unittest.TestCase):
    def test_a_known_frame_decodes_to_known_microamps(self):
        samples, _ = protocol.decode_words(
            np.array([a_frame(1000, rng=0)], dtype=np.uint32),
            Calibration(vdd_mv=3300),
        )
        self.assertEqual(samples.dtype, np.float32)
        self.assertAlmostEqual(float(samples[0]), 42.59934, places=3)

    def test_an_empty_stream_decodes_to_an_empty_array(self):
        samples, logic = protocol.decode(b"\x01\x02\x03", Calibration())
        self.assertEqual(samples.size, 0)
        self.assertEqual(samples.dtype, np.float32)
        self.assertEqual(logic.size, 0)

    def test_a_range_change_holds_the_old_value_for_two_samples(self):
        frames = [a_frame(1000, rng=0, counter=i) for i in range(5)]
        frames += [a_frame(9000, rng=4, counter=i) for i in range(5, 8)]
        samples, _ = protocol.decode_words(
            np.array(frames, dtype=np.uint32), Calibration(vdd_mv=3300)
        )
        steady = float(samples[4])
        self.assertAlmostEqual(steady, 42.59934, places=3)
        self.assertAlmostEqual(float(samples[5]), steady, places=3)
        self.assertAlmostEqual(float(samples[6]), steady, places=3)
        self.assertNotAlmostEqual(float(samples[7]), steady, places=3)

    def test_chunked_decoding_matches_the_one_shot_sequence(self):
        # Production decodes 200k samples at a time; the filter state that
        # crosses a chunk boundary must not change a single sample.
        frames = [a_frame(1000 + i, rng=0, counter=i) for i in range(40)]
        frames += [a_frame(9000 + i, rng=4, counter=i) for i in range(40, 90)]
        frames += [a_frame(50 + i, rng=2, counter=i) for i in range(90, 130)]
        words = np.array(frames, dtype=np.uint32)
        calibration = Calibration(vdd_mv=3300)
        whole, whole_logic = protocol.decode_words(words, calibration)
        for size in (1, 2, 3, 7, 64):
            chunked, chunked_logic = protocol.decode_words(
                words, calibration, chunk_size=size
            )
            self.assertTrue(np.array_equal(whole, chunked), f"chunk {size}")
            self.assertTrue(
                np.array_equal(whole_logic, chunked_logic), f"chunk {size}"
            )

    def test_the_digital_channels_come_from_the_same_frames(self):
        frames = [
            a_frame(1000, rng=0, counter=0, logic=0x00),
            a_frame(1000, rng=0, counter=1, logic=0x01),  # D0 high
            a_frame(1000, rng=0, counter=2, logic=0x80),  # D7 high
            a_frame(1000, rng=0, counter=3, logic=0xFF),
        ]
        samples, logic = protocol.decode_words(
            np.array(frames, dtype=np.uint32), Calibration(vdd_mv=3300)
        )
        self.assertEqual(samples.size, logic.size)
        self.assertEqual(logic.dtype, np.uint8)
        self.assertEqual(logic.tolist(), [0x00, 0x01, 0x80, 0xFF])

    def test_the_range_filter_does_not_touch_the_digital_channels(self):
        # The filter rewrites the current around a range change; the digital
        # inputs are a state of the same sample and must pass through.
        frames = [a_frame(1000, rng=0, counter=i, logic=0x01) for i in range(3)]
        frames += [
            a_frame(9000, rng=4, counter=i, logic=0x02) for i in range(3, 6)
        ]
        _, logic = protocol.decode_words(
            np.array(frames, dtype=np.uint32), Calibration(vdd_mv=3300)
        )
        self.assertEqual(logic.tolist(), [0x01, 0x01, 0x01, 0x02, 0x02, 0x02])

    def test_an_undefined_range_fails_the_decode(self):
        calibration = Calibration(vdd_mv=3300)
        for rng in (5, 6, 7):
            with self.subTest(rng=rng):
                with self.assertRaises(Ppk2CaptureFailed) as caught:
                    protocol.decode_words(
                        np.array([a_frame(1000, rng=rng)], dtype=np.uint32),
                        calibration,
                    )
                self.assertEqual(caught.exception.details["ranges"], [rng])

    def test_a_non_positive_chunk_size_is_refused(self):
        calibration = Calibration(vdd_mv=3300)
        words = np.array([a_frame(1000)], dtype=np.uint32)
        for chunk_size in (0, -1, -100):
            with self.subTest(chunk_size=chunk_size):
                with self.assertRaises(ValueError):
                    protocol.decode_words(
                        words, calibration, chunk_size=chunk_size
                    )
        with self.assertRaises(ValueError):
            protocol.decode_words(
                np.zeros(0, dtype=np.uint32), calibration, chunk_size=0
            )


class TestAlignment(unittest.TestCase):
    def test_alignment_finds_where_whole_frames_start(self):
        stream = a_stream(
            [a_frame(1000, rng=0, counter=i) for i in range(100)]
        )
        for junk in (0, 1, 2, 3):
            alignment = protocol.align(b"\xff" * junk + stream)
            self.assertEqual(alignment.offset, junk)
            self.assertTrue(alignment.counter)
            self.assertGreaterEqual(alignment.score, 0.9)

    def test_without_a_counter_field_it_falls_back_to_offset_zero(self):
        stream = a_stream(
            [a_frame(1000, rng=0, counter=0) for _ in range(100)]
        )
        alignment = protocol.align(stream)
        self.assertEqual(alignment.offset, 0)
        self.assertFalse(alignment.counter)

    def test_a_lossy_prefix_does_not_hide_a_continuous_counter(self):
        frames = []
        counter = 0
        for _ in range(1000):
            frames.append(a_frame(1000, rng=0, counter=counter))
            counter = (counter + 2) & 0x3F
        for _ in range(12000):
            counter = (counter + 1) & 0x3F
            frames.append(a_frame(1000, rng=0, counter=counter))
        alignment = protocol.align(a_stream(frames))
        self.assertEqual(alignment.offset, 0)
        self.assertTrue(alignment.counter)
        self.assertGreaterEqual(
            alignment.score, protocol.COUNTER_MIN_SCORE
        )

    def test_an_uncounted_ramp_is_not_mistaken_for_a_counter(self):
        frames = [a_frame(4 * i, rng=0, counter=0) for i in range(300)]
        stream = a_stream(frames)
        alignment = protocol.align(stream)
        self.assertEqual(alignment.offset, 0)
        self.assertFalse(alignment.counter)
        samples, _ = protocol.decode(
            stream, Calibration(vdd_mv=3300), offset=alignment.offset
        )
        self.assertGreater(float(np.max(np.abs(samples))), 0.0)


class TestVoltageCommands(Ppk2TestCase):
    def test_a_large_step_down_is_walked_in_fifty_millivolt_steps(self):
        backend, factory = self.open_backend()
        handle = factory.devices["COM7"]
        self.assertEqual(backend.set_voltage(3300), 1)

        with mock.patch("lab.instruments.ppk2.backend.VOLTAGE_STEP_S", 0.0):
            steps = backend.set_voltage(800)

        regulators = [write for write in handle.writes if write[:1] == b"\x0d"]
        # One command for the first setting, then every command of the walk.
        self.assertEqual(len(regulators), steps + 1)
        self.assertEqual(steps, 50)
        self.assertEqual(regulators[-1], protocol.encode_voltage(800))
        self.assertEqual(regulators[1], protocol.encode_voltage(3250))
        self.assertEqual(regulators[2], protocol.encode_voltage(3200))

    def test_the_first_step_down_starts_from_the_reported_voltage(self):
        handle = FakePpk2Port(metadata=b"VDD: 3800\nR0: 1031.64\nEND\n")
        backend, _ = self.open_backend(handles={"COM7": handle})

        with mock.patch("lab.instruments.ppk2.backend.VOLTAGE_STEP_S", 0.0):
            steps = backend.set_voltage(800)

        regulators = [write for write in handle.writes if write[:1] == b"\x0d"]
        self.assertEqual(steps, 60)
        self.assertEqual(regulators[0], protocol.encode_voltage(3750))
        self.assertEqual(regulators[-1], protocol.encode_voltage(800))

    def test_an_out_of_range_voltage_never_reaches_the_port(self):
        backend, factory = self.open_backend()
        handle = factory.devices["COM7"]
        written = len(handle.writes)
        with self.assertRaises(Ppk2Capability):
            backend.set_voltage(799)
        self.assertEqual(len(handle.writes), written)

    def test_open_takes_the_rail_level_from_the_metadata(self):
        handle = FakePpk2Port(metadata=b"VDD: 3800\nR0: 1031.64\nEND\n")
        backend, _ = self.open_backend(handles={"COM7": handle})
        self.assertEqual(backend._voltage_mv, 3800)

    def test_setting_a_voltage_without_a_known_rail_is_unavailable(self):
        backend, factory = self.open_backend()
        handle = factory.devices["COM7"]
        backend._voltage_mv = None
        written = len(handle.writes)
        with self.assertRaises(Ppk2Unavailable) as caught:
            backend.set_voltage(800)
        self.assertIn("current voltage unknown", str(caught.exception))
        self.assertEqual(len(handle.writes), written)


class TestWriteSemantics(Ppk2TestCase):
    def test_a_write_timeout_is_a_write_failure_not_a_lost_link(self):
        handle = FakePpk2Port()
        backend, _ = self.open_backend(handles={"COM7": handle})
        handle.write_error = SerialTimeoutException("timed out")

        with self.assertRaises(Ppk2WriteFailed) as caught:
            backend.power_on()
        self.assertEqual(caught.exception.code, "write_failed")
        self.assertEqual(caught.exception.status, 503)
        self.assertIsNotNone(backend._link)

        # The handle is still usable for the next command.
        handle.write_error = None
        backend.power_on()
        self.assertIn(protocol.POWER_ON, handle.writes)

    def test_a_pyserial_timeout_type_is_recognised_without_a_top_level_import(
        self,
    ):
        class Timeout(Exception):
            pass

        Timeout.__name__ = "RenamedIoTimeout"
        module = types.ModuleType("serial")
        module.SerialTimeoutException = Timeout
        handle = FakePpk2Port()
        backend, _ = self.open_backend(handles={"COM7": handle})
        handle.write_error = Timeout("timed out")

        with mock.patch.dict(sys.modules, {"serial": module}):
            with self.assertRaises(Ppk2WriteFailed):
                backend.power_on()

    def test_another_write_error_is_still_an_unavailable_link(self):
        handle = FakePpk2Port()
        backend, _ = self.open_backend(handles={"COM7": handle})
        handle.write_error = OSError("simulated unplug")

        with self.assertRaises(Ppk2Unavailable):
            backend.power_on()

    def test_a_short_write_is_a_write_failure(self):
        handle = FakePpk2Port()
        backend, _ = self.open_backend(handles={"COM7": handle})
        handle.short_write = True

        with self.assertRaises(Ppk2WriteFailed) as caught:
            backend.power_on()
        self.assertIn("wrote", str(caught.exception))

    def test_a_write_returning_none_is_a_success(self):
        handle = FakePpk2Port()
        backend, _ = self.open_backend(handles={"COM7": handle})
        with mock.patch.object(handle, "write", return_value=None):
            backend.power_on()
        self.assertTrue(backend._powered)


class TestWaitForSampling(Ppk2TestCase):
    def test_it_returns_the_first_sample_time(self):
        handle = FakePpk2Port(
            samples=a_stream([a_frame(1000)]), start_delay_s=0.05
        )
        backend, _ = self.open_backend(handles={"COM7": handle})
        backend.start_capture()
        started = time.monotonic()
        first_at = backend.wait_for_sampling(1.0)
        self.assertIsNotNone(first_at)
        self.assertGreaterEqual(first_at, started)
        self.assertGreaterEqual(first_at - started, 0.03)
        self.assertEqual(backend.sampling_started(), first_at)

    def test_it_returns_none_when_no_sample_arrives(self):
        handle = FakePpk2Port(samples=b"")
        backend, _ = self.open_backend(handles={"COM7": handle})
        backend.start_capture()
        started = time.monotonic()
        self.assertIsNone(backend.wait_for_sampling(0.05))
        self.assertGreaterEqual(time.monotonic() - started, 0.04)

    def test_it_returns_none_without_an_armed_capture(self):
        backend, _ = self.open_backend()
        self.assertIsNone(backend.wait_for_sampling(0.01))


class TestCapture(Ppk2TestCase):
    def test_every_streamed_frame_reaches_the_capture(self):
        frames = [
            a_frame(1000, rng=0, counter=i, logic=0x01 if i < 250 else 0x02)
            for i in range(500)
        ]
        handle = FakePpk2Port(samples=a_stream(frames))
        backend, _ = self.open_backend(handles={"COM7": handle})

        backend.start_capture()
        self.assertTrue(handle.drained.wait(2.0))
        capture = backend.stop_capture()

        self.assertEqual(capture.samples.size, 500)
        self.assertEqual(capture.samples.dtype, np.float32)
        self.assertEqual(capture.sample_rate_hz, 100000)
        self.assertTrue(capture.meta["counter"])
        self.assertEqual(capture.meta["align_offset"], 0)
        self.assertGreater(capture.meta["decode_s"], 0.0)
        self.assertAlmostEqual(float(capture.samples[0]), 42.59934, places=3)
        # The logic bytes travel with the frames through the reader, the
        # alignment and the decoder: one byte per sample, D0 then D1.
        self.assertIsNotNone(capture.logic)
        self.assertEqual(capture.logic.dtype, np.uint8)
        self.assertEqual(capture.logic.size, 500)
        self.assertEqual(int(capture.logic[0]), 0x01)
        self.assertEqual(int(capture.logic[-1]), 0x02)
        self.assertEqual(capture.meta["logic_channels"], 8)

    def test_the_elapsed_window_starts_at_the_first_sample(self):
        # The first START write after power-on can take a few hundred ms
        # before the device streams; that is not sampling time.
        frames = [a_frame(1000, rng=0, counter=i) for i in range(200)]
        handle = FakePpk2Port(
            samples=a_stream(frames), start_delay_s=0.25
        )
        backend, _ = self.open_backend(handles={"COM7": handle})

        backend.start_capture()
        time.sleep(0.4)
        capture = backend.stop_capture()

        self.assertGreater(capture.samples.size, 0)
        self.assertLess(capture.elapsed_s, 0.35)

    def test_a_reader_failure_is_reported_as_a_capture_failure(self):
        handle = FakePpk2Port(samples=a_stream([a_frame(1000)]))
        backend, _ = self.open_backend(handles={"COM7": handle})

        backend.start_capture()
        self.assertTrue(handle.drained.wait(2.0))
        handle.fail_reads = True
        self.assertTrue(handle.failed.wait(2.0))
        with self.assertRaises(Ppk2CaptureFailed) as caught:
            backend.stop_capture()
        self.assertTrue(caught.exception.link_lost)

    def test_a_stop_that_cannot_be_written_is_a_lost_link(self):
        handle = FakePpk2Port(samples=a_stream([a_frame(1000)]))
        backend, _ = self.open_backend(handles={"COM7": handle})
        backend.start_capture()
        self.assertTrue(handle.drained.wait(2.0))
        handle.fail_writes = True

        with self.assertRaises(Ppk2CaptureFailed) as caught:
            backend.stop_capture()
        self.assertTrue(caught.exception.link_lost)

    def test_a_reader_failure_with_a_failing_stop_is_still_a_lost_link(self):
        handle = FakePpk2Port(samples=a_stream([a_frame(1000)]))
        backend, _ = self.open_backend(handles={"COM7": handle})
        backend.start_capture()
        self.assertTrue(handle.drained.wait(2.0))
        handle.fail_reads = True
        self.assertTrue(handle.failed.wait(2.0))
        handle.fail_writes = True

        with self.assertRaises(Ppk2CaptureFailed) as caught:
            backend.stop_capture()
        self.assertTrue(caught.exception.link_lost)

    def test_a_reader_that_did_not_stop_blocks_the_next_capture(self):
        handle = FakePpk2Port(samples=a_stream([a_frame(1000)]))
        backend, _ = self.open_backend(handles={"COM7": handle})
        backend.start_capture()
        self.assertTrue(handle.drained.wait(2.0))
        handle.block_reads.set()
        self.addCleanup(handle.release_read.set)
        time.sleep(0.02)

        with self.assertRaises(Ppk2CaptureFailed) as caught:
            backend.stop_capture()
        self.assertTrue(caught.exception.link_lost)
        # The stuck reader still owns the port, so a second capture is refused
        # rather than having two threads consume the same stream.
        with self.assertRaises(Ppk2Unavailable):
            backend.start_capture()

    def test_a_stream_past_the_byte_budget_stops_the_reader(self):
        # A device that streams faster than its clock would otherwise be
        # bounded only by the auto-stop timer.
        handle = FakePpk2Port(samples=a_stream([a_frame(1000)]), endless=True)
        backend, _ = self.open_backend(handles={"COM7": handle})
        backend.start_capture(limit_s=0.01)

        deadline = time.monotonic() + 2.0
        while backend._reader.alive and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertFalse(backend._reader.alive)
        with self.assertRaises(Ppk2CaptureFailed) as caught:
            backend.stop_capture()
        self.assertIn("hard limit", str(caught.exception))
        # Running out of budget is not a lost link.
        self.assertFalse(caught.exception.link_lost)

    def test_a_continuous_counter_reports_no_drops(self):
        frames = [a_frame(1000, rng=0, counter=i % 64) for i in range(300)]
        handle = FakePpk2Port(samples=a_stream(frames))
        backend, _ = self.open_backend(handles={"COM7": handle})
        backend.start_capture()
        self.assertTrue(handle.drained.wait(2.0))

        capture = backend.stop_capture()
        self.assertTrue(capture.meta["counter"])
        self.assertIs(capture.dropped, False)

    def test_a_missing_frame_mid_stream_reports_drops(self):
        frames = [a_frame(1000, rng=0, counter=i % 64) for i in range(300)]
        del frames[150]
        handle = FakePpk2Port(samples=a_stream(frames))
        backend, _ = self.open_backend(handles={"COM7": handle})
        backend.start_capture()
        self.assertTrue(handle.drained.wait(2.0))

        self.assertIs(backend.stop_capture().dropped, True)

    def test_a_tampered_range_fails_the_capture(self):
        frames = [a_frame(1000, rng=0, counter=i) for i in range(10)]
        frames[5] = a_frame(1000, rng=5, counter=5)
        handle = FakePpk2Port(samples=a_stream(frames))
        backend, _ = self.open_backend(handles={"COM7": handle})
        backend.start_capture()
        self.assertTrue(handle.drained.wait(2.0))

        with self.assertRaises(Ppk2CaptureFailed) as caught:
            backend.stop_capture()
        self.assertEqual(caught.exception.details["ranges"], [5])

    def test_a_firmware_without_a_counter_reports_unknown(self):
        frames = [a_frame(1000, rng=0, counter=0) for _ in range(300)]
        handle = FakePpk2Port(samples=a_stream(frames))
        backend, _ = self.open_backend(handles={"COM7": handle})
        backend.start_capture()
        self.assertTrue(handle.drained.wait(2.0))

        capture = backend.stop_capture()
        self.assertFalse(capture.meta["counter"])
        self.assertIsNone(capture.dropped)

    def test_a_stop_write_timeout_keeps_the_link(self):
        handle = FakePpk2Port(samples=a_stream([a_frame(1000)]))
        backend, _ = self.open_backend(handles={"COM7": handle})
        backend.start_capture()
        self.assertTrue(handle.drained.wait(2.0))
        handle.write_error = SerialTimeoutException("timed out")

        with self.assertRaises(Ppk2CaptureFailed) as caught:
            backend.stop_capture()
        self.assertFalse(caught.exception.link_lost)
        self.assertIsNotNone(backend._link)
        # The handle still takes a later command, e.g. POWER_OFF on release.
        handle.write_error = None
        backend.power_off()

    def test_a_stuck_reader_blocks_a_capture_before_touching_the_port(self):
        handle = FakePpk2Port(samples=a_stream([a_frame(1000)]))
        backend, _ = self.open_backend(handles={"COM7": handle})
        backend.start_capture()
        self.assertTrue(handle.drained.wait(2.0))
        handle.block_reads.set()
        self.addCleanup(handle.release_read.set)
        time.sleep(0.02)
        with self.assertRaises(Ppk2CaptureFailed):
            backend.stop_capture()

        link = backend._link
        with self.assertRaises(Ppk2Unavailable):
            link.ensure_reader_ready()
        writes = list(handle.writes)
        resets = handle.resets
        with self.assertRaises(Ppk2Unavailable):
            backend.start_capture()
        self.assertEqual(handle.writes, writes)
        self.assertEqual(handle.resets, resets)

    def test_a_failed_reader_start_stops_the_device_and_disarms(self):
        handle = FakePpk2Port()
        backend, _ = self.open_backend(handles={"COM7": handle})
        link = backend._link
        with mock.patch.object(
            link, "start_reader", side_effect=RuntimeError("no reader")
        ):
            with self.assertRaises(RuntimeError):
                backend.start_capture()
        self.assertFalse(backend._armed)
        self.assertIsNone(backend._reader)
        self.assertEqual(handle.writes[-1], protocol.STOP_MEASURING)

    def test_abort_closes_the_link_without_taking_the_backend_lock(self):
        handle = FakePpk2Port()
        backend, _ = self.open_backend(handles={"COM7": handle})
        backend._lock.acquire()
        try:
            worker = threading.Thread(target=backend.abort, daemon=True)
            worker.start()
            worker.join(1.0)
            self.assertFalse(worker.is_alive())
        finally:
            backend._lock.release()
        self.assertIsNone(backend._link)
        self.assertEqual(handle.closed, 1)

    def test_close_stops_a_running_reader(self):
        handle = FakePpk2Port(samples=a_stream([a_frame(1000)]))
        backend, _ = self.open_backend(handles={"COM7": handle})
        backend.start_capture()
        backend.close()
        self.assertEqual(handle.closed, 1)

    def test_capturing_before_opening_is_an_error(self):
        backend, _ = self.make_backend()
        with self.assertRaises(Ppk2Unavailable):
            backend.start_capture()

    def test_on_chunk_callback_error_keeps_link_open(self):
        from lab.instruments.ppk2.spool import SpoolError

        handle = FakePpk2Port(samples=a_stream([a_frame(1000)] * 10))
        backend, _ = self.open_backend(handles={"COM7": handle})
        called = threading.Event()

        def _fail_chunk(_data):
            called.set()
            raise SpoolError("disk quota exceeded")

        backend.start_capture(on_chunk=_fail_chunk, retain_chunks=False)
        self.assertTrue(called.wait(2.0))
        with self.assertRaises(Ppk2CaptureFailed) as ctx:
            backend.stop_capture()
        self.assertFalse(ctx.exception.link_lost)
        self.assertIn("disk quota exceeded", str(ctx.exception))
        self.assertIsNotNone(backend._link)

    def test_retain_chunks_false_skips_empty_decode(self):
        raw = a_stream([a_frame(1000)] * 8)
        handle = FakePpk2Port(samples=raw)
        backend, _ = self.open_backend(handles={"COM7": handle})
        got = []
        done = threading.Event()

        def _collect(data):
            got.append(data)
            if sum(len(x) for x in got) >= len(raw):
                done.set()
            return True

        with mock.patch.object(protocol, "align", side_effect=AssertionError("must not align")):
            backend.start_capture(on_chunk=_collect, retain_chunks=False)
            self.assertTrue(done.wait(2.0))
            capture = backend.stop_capture()
        self.assertTrue(capture.meta["spooled"])
        self.assertEqual(capture.meta["raw_bytes"], len(raw))
        self.assertEqual(capture.samples.size, 0)
        self.assertEqual(capture.samples.dtype, np.float32)
        self.assertEqual(capture.sample_rate_hz, SAMPLE_RATE_HZ)
        self.assertEqual(capture.meta["logic_channels"], DIGITAL_CHANNELS)
        self.assertIsNone(capture.logic)
        self.assertIsNone(capture.dropped)
        self.assertGreaterEqual(capture.elapsed_s, 0.0)

    def test_on_chunk_callback_error_with_write_failure_loses_link(self):
        from lab.instruments.ppk2.spool import SpoolError

        handle = FakePpk2Port(samples=a_stream([a_frame(1000)] * 10))
        backend, _ = self.open_backend(handles={"COM7": handle})
        called = threading.Event()

        def _fail_chunk(_data):
            handle.fail_writes = True
            called.set()
            raise SpoolError("disk quota exceeded")

        backend.start_capture(on_chunk=_fail_chunk, retain_chunks=False)
        self.assertTrue(called.wait(2.0))
        with self.assertRaises(Ppk2CaptureFailed) as ctx:
            backend.stop_capture()
        self.assertTrue(ctx.exception.link_lost)
        self.assertIn("disk quota exceeded", str(ctx.exception))


class TestReaderStartFailure(Ppk2TestCase):
    """A failed reader start leaves nothing armed or half-owned."""

    def test_a_failed_thread_start_leaves_the_reader_stopped(self):
        reader = serial_link.SampleReader(FakePpk2Port())
        with mock.patch.object(
            reader._thread, "start", side_effect=RuntimeError("boom")
        ):
            with self.assertRaises(RuntimeError):
                reader.start()
        self.assertFalse(reader._started)
        self.assertFalse(reader.alive)
        self.assertTrue(reader.stop())

    def test_a_failed_reader_start_leaves_the_link_closable(self):
        handle = FakePpk2Port()
        link = serial_link.SerialLink(
            PortInfo(device="COM7"), handle, Calibration(vdd_mv=3300)
        )
        with mock.patch.object(
            serial_link.SampleReader,
            "start",
            side_effect=RuntimeError("boom"),
        ):
            with self.assertRaises(RuntimeError):
                link.start_reader()
        self.assertIsNone(link._reader)
        link.close()
        self.assertEqual(handle.closed, 1)

    def test_a_failed_reader_start_disarms_the_backend(self):
        handle = FakePpk2Port()
        backend, _ = self.open_backend(handles={"COM7": handle})
        link = backend._link
        with mock.patch.object(
            serial_link.SampleReader,
            "start",
            side_effect=RuntimeError("boom"),
        ):
            with self.assertRaises(RuntimeError):
                backend.start_capture()
        self.assertFalse(backend._armed)
        self.assertIsNone(backend._reader)
        self.assertIsNone(link._reader)
        self.assertEqual(handle.writes[-1], protocol.STOP_MEASURING)


class TestCapabilities(Ppk2TestCase):
    def test_an_unopened_explicit_port_is_reported_without_calibration(self):
        ports = [a_port("COM7"), a_port("COM9")]
        backend, _ = self.make_backend(port="COM7", ports=ports)
        payload = backend.capabilities()
        self.assertTrue(payload["supported"])
        self.assertEqual(payload["port"], "COM7")
        self.assertIsNone(payload["calibrated"])
        self.assertEqual(
            [entry["port"] for entry in payload["ports"]], ["COM7", "COM9"]
        )

    def test_an_open_backend_reports_its_calibration(self):
        ports = [a_port("COM7")]
        backend, _ = self.open_backend(port="COM7", ports=ports)
        payload = backend.capabilities()
        self.assertEqual(payload["port"], "COM7")
        self.assertIs(payload["calibrated"], True)

    def test_capabilities_complete_the_selected_devices_port_pair(self):
        ports = [
            a_port("COM7", serial_number="SER1"),
            SimpleNamespace(
                device="COM9",
                description="USB Serial Device",
                product=None,
                serial_number="SER1",
                location="COM9",
            ),
            a_port("COM11", serial_number="SER2"),
            SimpleNamespace(
                device="COM13",
                description="USB Serial Device",
                product=None,
                serial_number="SER2",
                location="COM13",
            ),
        ]
        backend, _ = self.make_backend(port="COM7", ports=ports)
        payload = backend.capabilities()
        self.assertEqual(
            [entry["port"] for entry in payload["ports"]], ["COM7", "COM9"]
        )

    def test_an_explicit_port_missing_from_the_bus_reserves_nothing(self):
        ports = [
            a_port("COM7", serial_number="SER1"),
            a_port("COM9", serial_number="SER1"),
        ]
        backend, _ = self.make_backend(port="COM8", ports=ports)
        payload = backend.capabilities()
        self.assertEqual(payload["ports"], [])
        self.assertEqual(payload["port"], "COM8")

    def test_auto_with_several_devices_reserves_nothing(self):
        ports = [
            a_port("COM7", serial_number="SER1"),
            a_port("COM9", serial_number="SER1"),
            a_port("COM11", serial_number="SER2"),
            a_port("COM13", serial_number="SER2"),
        ]
        backend, _ = self.make_backend(port="auto", ports=ports)
        payload = backend.capabilities()
        self.assertEqual(payload["ports"], [])
        self.assertFalse(payload["supported"])
        self.assertEqual(payload["reason"], "no matching PPK2 port")

    def test_auto_with_one_device_lists_both_of_its_ports(self):
        ports = [
            a_port("COM7", serial_number="SER1"),
            a_port("COM9", serial_number="SER1"),
        ]
        backend, _ = self.make_backend(port="auto", ports=ports)
        payload = backend.capabilities()
        self.assertEqual(
            [entry["port"] for entry in payload["ports"]], ["COM7", "COM9"]
        )


class TestDiscovery(Ppk2TestCase):
    def test_auto_uses_the_only_device(self):
        ports = [a_port("COM7"), a_port("COM9")]
        handles = {
            "COM7": FakePpk2Port(),
            "COM9": FakePpk2Port(answers_metadata=False),
        }
        backend, factory = self.open_backend(
            port="auto", handles=handles, ports=ports
        )
        self.assertIn("COM7", factory.opened)
        self.assertEqual(backend.capabilities()["port"], "COM7")

    def test_auto_refuses_two_devices_and_lists_them(self):
        ports = [
            a_port("COM7", serial_number="SER1"),
            a_port("COM9", serial_number="SER1"),
            a_port("COM11", serial_number="SER2"),
            a_port("COM13", serial_number="SER2"),
        ]
        handles = {entry.device: FakePpk2Port() for entry in ports}
        backend, _ = self.make_backend(
            port="auto", handles=handles, ports=ports
        )
        with self.assertRaises(Ppk2Capability) as caught:
            backend.open()
        message = str(caught.exception)
        self.assertIn("COM7", message)
        self.assertIn("COM11", message)

    def test_auto_reports_when_no_device_appears(self):
        backend, _ = self.make_backend(port="auto", ports=[])
        with mock.patch("lab.instruments.ppk2.serial_link.APPEAR_TIMEOUT_S", 0.03):
            with mock.patch(
                "lab.instruments.ppk2.serial_link.APPEAR_POLL_S", 0.01
            ):
                with self.assertRaises(Ppk2Unavailable) as caught:
                    backend.open()
        self.assertIn("no PPK2", str(caught.exception))

    def test_an_explicit_port_falls_back_to_its_sibling(self):
        ports = [a_port("COM7", serial_number="SER1"), a_port("COM9")]
        handles = {
            "COM9": FakePpk2Port(answers_metadata=False),
            "COM7": FakePpk2Port(),
        }
        backend, factory = self.open_backend(
            port="COM9", handles=handles, ports=ports
        )
        self.assertEqual(factory.opened, ["COM9", "COM7"])
        self.assertEqual(backend.capabilities()["port"], "COM7")

    def test_malformed_metadata_moves_on_to_the_next_candidate(self):
        ports = [a_port("COM7", serial_number="SER1"), a_port("COM9")]
        handles = {
            "COM7": FakePpk2Port(metadata=b"VDD: 3300\nEND\n"),
            "COM9": FakePpk2Port(),
        }
        backend, factory = self.open_backend(
            port="COM7", handles=handles, ports=ports
        )
        self.assertEqual(factory.opened, ["COM7", "COM9"])
        self.assertEqual(backend.capabilities()["port"], "COM9")

    def test_an_out_of_range_vdd_moves_on_to_the_next_candidate(self):
        ports = [
            a_port("COM7", serial_number="SER1"),
            a_port("COM9", serial_number="SER1"),
        ]
        handles = {
            "COM7": FakePpk2Port(metadata=b"VDD: 5001\nR0: 1031.64\nEND\n"),
            "COM9": FakePpk2Port(),
        }
        backend, factory = self.open_backend(
            port="COM7", handles=handles, ports=ports
        )
        self.assertEqual(factory.opened, ["COM7", "COM9"])
        self.assertEqual(backend.capabilities()["port"], "COM9")

    def test_attempted_ports_lists_the_candidates_probed(self):
        ports = [a_port("COM9", serial_number="SER1"), a_port("COM7")]
        handles = {
            "COM9": FakePpk2Port(answers_metadata=False),
            "COM7": FakePpk2Port(answers_metadata=False),
        }
        backend, _ = self.make_backend(
            port="COM9", handles=handles, ports=ports
        )
        with mock.patch("lab.instruments.ppk2.protocol.METADATA_TIMEOUT_S", 0.01):
            with mock.patch(
                "lab.instruments.ppk2.serial_link.APPEAR_TIMEOUT_S", 0.03
            ):
                with mock.patch(
                    "lab.instruments.ppk2.serial_link.APPEAR_POLL_S", 0.01
                ):
                    with self.assertRaises(Ppk2Unavailable):
                        backend.open()
        self.assertEqual(backend.attempted_ports(), ("COM9", "COM7"))

    def test_a_port_that_never_answers_lists_what_was_tried(self):
        ports = [a_port("COM7", serial_number="SER1"), a_port("COM9")]
        handles = {
            "COM9": FakePpk2Port(answers_metadata=False),
            "COM7": FakePpk2Port(answers_metadata=False),
        }
        backend, _ = self.make_backend(
            port="COM9", handles=handles, ports=ports
        )
        with mock.patch("lab.instruments.ppk2.protocol.METADATA_TIMEOUT_S", 0.01):
            with mock.patch(
                "lab.instruments.ppk2.serial_link.APPEAR_TIMEOUT_S", 0.03
            ):
                with mock.patch(
                    "lab.instruments.ppk2.serial_link.APPEAR_POLL_S", 0.01
                ):
                    with self.assertRaises(Ppk2Unavailable) as caught:
                        backend.open()
        message = str(caught.exception)
        self.assertIn("COM9", message)
        self.assertIn("COM7", message)


class TestPortIdentity(unittest.TestCase):
    def test_interface_suffixes_group_one_device(self):
        left = PortInfo("COM7", location="1-3:1.0")
        right = PortInfo("COM9", location="1-3:1.2")
        self.assertEqual(len(group_devices([left, right])), 1)

    def test_a_downstream_location_is_not_the_parent_device(self):
        parent = PortInfo("COM7", location="1-3")
        child = PortInfo("COM9", location="1-3.20")
        self.assertEqual(len(group_devices([parent, child])), 2)

    def test_case_folding_is_windows_only(self):
        with mock.patch.object(
            serial_link.os, "name", "posix"
        ):
            self.assertIsNone(
                serial_link._same_port([PortInfo("ttyACM0")], "TTYACM0")
            )
        with mock.patch.object(serial_link.os, "name", "nt"):
            matched = serial_link._same_port([PortInfo("COM7")], "com7")
        self.assertIsNotNone(matched)
        self.assertEqual(matched.device, "COM7")

    def test_downstream_port_suffixes_are_distinct_devices(self):
        left = PortInfo("COM7", location="1-3.1")
        right = PortInfo("COM9", location="1-3.2")
        self.assertEqual(len(group_devices([left, right])), 2)

    def test_transitive_evidence_groups_one_device_in_every_order(self):
        import itertools

        first = PortInfo("COM7", serial_number="SER1")
        bridge = PortInfo("COM9", serial_number="SER1", location="1-3")
        third = PortInfo("COM11", location="1-3")
        for order in itertools.permutations((first, bridge, third)):
            with self.subTest(order=[port.device for port in order]):
                groups = group_devices(list(order))
                self.assertEqual(len(groups), 1)
                self.assertEqual(
                    [port.device for port in groups[0]],
                    [port.device for port in order],
                )

    def test_windows_discovery_filters_by_the_nordic_vid_pid(self):
        def entry(device, pid, serial_number):
            return SimpleNamespace(
                device=device,
                description="nRF Connect USB CDC ACM",
                product=None,
                serial_number=serial_number,
                location=device,
                vid=0x1915,
                pid=pid,
            )

        entries = [
            entry("COM7", 0xC00A, "SER1"),
            entry("COM8", 0xC00B, "SER2"),
        ]
        with mock.patch.object(serial_link.os, "name", "nt"):
            ports = list_ppk2_ports(lambda: entries)
        self.assertEqual([port.device for port in ports], ["COM7"])

    def test_windows_discovery_falls_back_to_description_without_vid_pid(
        self,
    ):
        entries = [
            SimpleNamespace(
                device="COM7",
                description="nRF Connect USB CDC ACM",
                product=None,
                serial_number="SER1",
                location="COM7",
            ),
            SimpleNamespace(
                device="COM8",
                description="USB Serial Device",
                product=None,
                serial_number="SER2",
                location="COM8",
            ),
        ]
        with mock.patch.object(serial_link.os, "name", "nt"):
            ports = list_ppk2_ports(lambda: entries)
        self.assertEqual([port.device for port in ports], ["COM7"])

    def test_a_posix_symlink_alias_matches_the_enumerated_port(self):
        with tempfile.TemporaryDirectory() as directory:
            target = os.path.join(directory, "ttyACM0")
            os.mkdir(target)
            alias = os.path.join(directory, "by-id-alias")
            make_directory_link(target, alias)
            with mock.patch.object(serial_link.os, "name", "posix"):
                matched = serial_link._same_port([PortInfo(target)], alias)
                self.assertIsNotNone(matched)
                self.assertEqual(matched.device, target)
                reverse = serial_link._same_port([PortInfo(alias)], target)
                self.assertIsNotNone(reverse)
                self.assertEqual(reverse.device, alias)

    def test_a_posix_alias_resolves_in_candidate_selection(self):
        with tempfile.TemporaryDirectory() as directory:
            target = os.path.join(directory, "ttyACM0")
            os.mkdir(target)
            alias = os.path.join(directory, "by-id-alias")
            make_directory_link(target, alias)
            sibling = os.path.join(directory, "ttyACM1")
            entries = [
                SimpleNamespace(
                    device=target,
                    description="nRF Connect USB CDC ACM",
                    product="PPK2",
                    serial_number="SER1",
                    location=None,
                ),
                SimpleNamespace(
                    device=sibling,
                    description="nRF Connect USB CDC ACM",
                    product="PPK2",
                    serial_number="SER1",
                    location=None,
                ),
            ]
            with mock.patch.object(serial_link.os, "name", "posix"):
                candidates = serial_link._candidates(
                    alias, lambda: entries
                )
            self.assertEqual(
                [candidate.device for candidate in candidates],
                [target, sibling],
            )

    def test_an_enumeration_error_is_unavailable(self):
        def failing_ports():
            raise OSError("enumeration failed")

        with self.assertRaises(Ppk2Unavailable):
            list_ppk2_ports(failing_ports)


if __name__ == "__main__":
    unittest.main()
