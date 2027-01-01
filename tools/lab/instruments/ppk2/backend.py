# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""The self-implemented PPK2 backend.

It is the only layer that knows the device protocol: the service above it sees
``open``/``power``/``set_voltage``/``start_capture``/``stop_capture`` and a
:class:`~lab.instruments.ppk2.base.Capture`. Replacing it with an adapter built on
an upstream library would leave the HTTP contract, the runner client and the
tests untouched.

``pyserial`` is never imported at module scope, so this module -- and therefore
the service factory -- imports on a machine that has no PPK2 support.
"""

from __future__ import annotations

import threading
import time
from typing import Any
from typing import Callable
from typing import Dict
from typing import List
from typing import Optional
from typing import Sequence
from typing import Tuple

import numpy as np

from .base import DIGITAL_CHANNELS
from .base import SAMPLE_RATE_HZ
from .base import SOURCE_MAX_MV
from .base import SOURCE_MIN_MV
from .base import VOLTAGE_STEP_DOWN_MV
from .base import VOLTAGE_STEP_S
from .base import WAIT_SLICE_S
from .base import Capture
from .base import Ppk2Options
from .errors import Ppk2Busy
from .errors import Ppk2Capability
from .errors import Ppk2CaptureFailed
from .errors import Ppk2Error
from .errors import Ppk2Unavailable
from .errors import Ppk2WriteFailed
from . import protocol
from .serial_link import PortInfo
from .serial_link import SerialLink
from .serial_link import _same_port
from .serial_link import capture_byte_budget
from .serial_link import group_devices
from .serial_link import list_ppk2_ports
from .serial_link import open_ppk2

#: How long to wait after ``07`` before discarding whatever still arrives.
STOP_SETTLE_S = 0.05


def _pyserial_available() -> bool:
    try:
        import serial  # noqa: F401 - presence is the whole check
    except ImportError:
        return False
    return True


class SerialPpk2Backend:
    """A PPK2 driven over its serial protocol."""

    name = "ppk2_serial"

    def __init__(
        self,
        options: Ppk2Options,
        *,
        serial_factory: Optional[Callable[..., Any]] = None,
        ports_factory: Optional[Callable[[], Sequence[Any]]] = None,
    ) -> None:
        self.options = options
        self._serial_factory = serial_factory
        self._ports_factory = ports_factory
        self._lock = threading.Lock()
        self._link: Optional[SerialLink] = None
        self._reader = None
        self._armed = False
        self._started_at: Optional[float] = None
        self._powered = False
        self._voltage_mv: Optional[int] = None
        self._attempted: Tuple[str, ...] = ()

    # -- capabilities --------------------------------------------------------

    @property
    def supported(self) -> bool:
        return _pyserial_available()

    def capabilities(self) -> Dict[str, Any]:
        """Ports, calibration and power state, without opening anything."""
        payload: Dict[str, Any] = {
            "supported": True,
            "reason": None,
            "backend": self.name,
            "port": None,
            "ports": [],
            "serial_number": None,
            "calibrated": None,
            "powered": self._powered,
            "digital_channels": DIGITAL_CHANNELS,
        }
        if not self.supported:
            payload["supported"] = False
            payload["reason"] = "pyserial is not installed"
            return payload

        link = self._link
        if link is not None:
            # An open link is the authoritative answer, even if the port
            # enumeration hiccups while the answer is being built.
            payload["port"] = link.device
            payload["serial_number"] = link.info.serial_number
            payload["calibrated"] = link.calibration.calibrated_flag()
            payload["powered"] = self._powered

        try:
            ports = list_ppk2_ports(self._ports_factory)
        except Ppk2Unavailable as exc:
            if link is None:
                payload["supported"] = False
                payload["reason"] = str(exc)
            return payload
        payload["ports"] = [
            {"port": port.device, "description": port.description}
            for port in self._device_ports(ports, link)
        ]
        if link is not None:
            if payload["serial_number"] is None:
                matched = _same_port(ports, link.device)
                if matched is not None:
                    payload["serial_number"] = matched.serial_number
            return payload

        payload["port"] = self._unopened_port(ports)
        payload["serial_number"] = self._unopened_serial_number(ports)
        if payload["port"] is None and self._is_auto():
            payload["supported"] = False
            payload["reason"] = "no matching PPK2 port"
        return payload

    def _device_ports(
        self, ports: Sequence[PortInfo], link: Optional[SerialLink]
    ) -> List[PortInfo]:
        """The ports of the device this service selects, both interfaces.

        The serial number/location grouping keeps one device's two CDC
        interfaces together and leaves another bench's PPK2 out of this
        testbed's reservation. Before the port is resolved the selection is the
        explicit binding port, or the single device ``auto`` found. An explicit
        port with no matching entry reserves nothing, and neither does ``auto``
        with several devices: falling back to the whole bus would reserve
        another bench's PPK2.
        """
        if not ports:
            return []
        groups = group_devices(ports)
        wanted: Optional[str]
        if link is not None:
            wanted = link.device
        elif not self._is_auto():
            wanted = self.options.port.strip()
        else:
            wanted = None
        if wanted is not None:
            matched = _same_port(ports, wanted)
            if matched is None:
                return []
            for group in groups:
                if any(port.device == matched.device for port in group):
                    return list(group)
            return []
        if len(groups) == 1:
            return list(groups[0])
        return []

    def _is_auto(self) -> bool:
        return self.options.port.strip().lower() == "auto"

    def _unopened_port(self, ports: Sequence[PortInfo]) -> Optional[str]:
        if not self._is_auto():
            return self.options.port
        groups = group_devices(ports)
        if len(groups) == 1 and groups[0]:
            return groups[0][0].device
        return None

    def _unopened_serial_number(self, ports: Sequence[PortInfo]) -> Optional[str]:
        if not ports:
            return None
        if not self._is_auto():
            matched = _same_port(ports, self.options.port.strip())
            return matched.serial_number if matched is not None else None
        groups = group_devices(ports)
        if len(groups) == 1:
            for port in groups[0]:
                if port.serial_number:
                    return port.serial_number
        return None

    def current_calibration(self) -> Optional[protocol.Calibration]:
        """Return active calibration adjusted to the current rail voltage."""
        with self._lock:
            link = self._link
            if link is None:
                return None
            if self._voltage_mv is not None:
                return link.calibration.at_voltage(self._voltage_mv)
            return link.calibration

    # -- lifecycle -----------------------------------------------------------

    def open(self) -> None:
        """Find the answering port, read its calibration, use source mode."""
        with self._lock:
            if self._link is not None:
                return
            attempted: list = []
            self._attempted = ()
            try:
                link = open_ppk2(
                    self.options.port,
                    serial_factory=self._serial_factory,
                    ports_factory=self._ports_factory,
                    attempted=attempted,
                )
            finally:
                self._attempted = tuple(attempted)
            try:
                link.write(protocol.USE_SOURCE_METER)
            except Ppk2Error:
                link.close()
                raise
            self._link = link
            self._powered = False
            # The rail may still be at the previous session's level. Metadata
            # reports it (parse_metadata has already checked it is a source
            # voltage), and the step-down walk must start from there or a
            # first 800 mV request could jump straight down and reset the USB
            # connection.
            self._voltage_mv = link.calibration.vdd_mv

    def close(self) -> None:
        with self._lock:
            link, self._link = self._link, None
            self._reader = None
            self._armed = False
            self._started_at = None
            self._powered = False
            self._voltage_mv = None
            if link is not None:
                link.close()

    def abort(self) -> None:
        """Close the link without taking the backend lock.

        ``shutdown`` calls this when a stop or decode has outlived its budget
        while holding ``_lock``; waiting for that lock would hang instead of
        interrupting it. Closing the serial handle makes the blocked read or
        write fail at once.
        """
        link, self._link = self._link, None
        self._reader = None
        self._armed = False
        self._started_at = None
        self._powered = False
        self._voltage_mv = None
        if link is not None:
            link.close()

    def power_on(self) -> None:
        with self._lock:
            self._require_link().write(protocol.POWER_ON)
            self._powered = True

    def power_off(self) -> None:
        with self._lock:
            self._require_link().write(protocol.POWER_OFF)
            self._powered = False

    def set_voltage(self, voltage_mv: int) -> int:
        """Set the source voltage, stepping down slowly; returns commands sent.

        A large jump down drops the PPK2 off USB, so the rail is walked down in
        :data:`~lab.instruments.ppk2.base.VOLTAGE_STEP_DOWN_MV` increments. Raising
        the voltage does not have that failure mode and is done in one command.
        """
        if (
            isinstance(voltage_mv, bool)
            or not isinstance(voltage_mv, int)
            or not SOURCE_MIN_MV <= voltage_mv <= SOURCE_MAX_MV
        ):
            raise Ppk2Capability(
                f"a PPK2 sources {SOURCE_MIN_MV}-{SOURCE_MAX_MV} mV, not "
                f"{voltage_mv!r}"
            )
        with self._lock:
            link = self._require_link()
            if self._voltage_mv is None:
                raise Ppk2Unavailable("current voltage unknown")
            current = self._voltage_mv
            steps = 0
            while current - voltage_mv > VOLTAGE_STEP_DOWN_MV:
                current -= VOLTAGE_STEP_DOWN_MV
                link.write(protocol.encode_voltage(current))
                steps += 1
                time.sleep(VOLTAGE_STEP_S)
            link.write(protocol.encode_voltage(voltage_mv))
            steps += 1
            self._voltage_mv = voltage_mv
            return steps

    # -- capture -------------------------------------------------------------

    def start_capture(
        self,
        limit_s: Optional[float] = None,
        *,
        on_chunk: Optional[Callable[[bytes], Optional[bool]]] = None,
        retain_chunks: bool = True,
    ) -> None:
        with self._lock:
            link = self._require_link()
            if self._armed:
                raise Ppk2Busy("a capture is already armed on this PPK2")
            link.ensure_reader_ready()
            link.reset_input_buffer()
            self._started_at = time.monotonic()
            link.write(protocol.START_MEASURING)
            budget = (
                capture_byte_budget(float(limit_s))
                if limit_s is not None
                else None
            )
            try:
                self._reader = link.start_reader(
                    max_bytes=budget,
                    on_chunk=on_chunk,
                    retain_chunks=retain_chunks,
                )
            except Exception:  # noqa: BLE001 - re-raised after the stop
                self._reader = None
                self._armed = False
                try:
                    link.write(protocol.STOP_MEASURING)
                except Ppk2Error:
                    pass
                raise
            self._armed = True

    def sampling_started(self) -> Optional[float]:
        """Monotonic time of the armed capture's first sample, or ``None``.

        Read without the backend lock: the service polls it while a capture
        runs, and ``stop_capture`` holds that lock through the decode.
        """
        reader = self._reader
        return reader.first_at if reader is not None else None

    def wait_for_sampling(self, timeout: float) -> Optional[float]:
        """Wait up to ``timeout`` seconds for the armed capture's first sample.

        Returns its monotonic timestamp, or ``None`` if none arrived in time.
        The wait is sliced so a huge timeout cannot overflow the condition
        wait.
        """
        reader = self._reader
        if reader is None:
            return None
        deadline = time.monotonic() + max(0.0, float(timeout))
        while True:
            if reader.first_at is not None:
                return reader.first_at
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return reader.first_at
            if reader.first_sample.wait(min(WAIT_SLICE_S, remaining)):
                return reader.first_at

    def attempted_ports(self) -> Tuple[str, ...]:
        """Ports the last ``open()`` attempt probed, in order."""
        return self._attempted

    def stop_capture(self) -> Capture:
        with self._lock:
            if not self._armed or self._reader is None:
                raise Ppk2Busy("no capture is armed on this PPK2")
            link = self._require_link()
            self._armed = False
            # Stop the clock before joining the reader: the join is bookkeeping,
            # not sampling time. A byte that arrives during the final blocking
            # read is still captured, which is why the service allows a small
            # absolute tail above the expected count.
            stopped_at = time.monotonic()
            reader = link.stop_reader()
            reader_stopped = reader is None or not reader.alive
            first_at = reader.first_at if reader is not None else None
            started_at = (
                first_at
                if first_at is not None
                else (self._started_at or 0.0)
            )
            elapsed = max(0.0, stopped_at - started_at)
            reader_error = reader.error if reader is not None else None
            self._reader = None
            link_lost = False
            write_failure: Optional[Ppk2Error] = None
            try:
                link.write(protocol.STOP_MEASURING)
                time.sleep(STOP_SETTLE_S)
                link.reset_input_buffer()
            except Ppk2WriteFailed as exc:
                # The command did not complete on an open port: the handle is
                # kept so the next command (including POWER_OFF on release)
                # can still use it.
                write_failure = exc
            except Ppk2Error as exc:
                # A STOP that cannot be written means the handle is gone. When
                # the reader also failed, that failure is the better report;
                # otherwise this is the only evidence of the lost link.
                write_failure = exc
                link_lost = True
            if (
                write_failure is not None
                and reader_error is None
                and reader_stopped
            ):
                raise Ppk2CaptureFailed(
                    f"stopping the PPK2 on port {link.device} failed: "
                    f"{write_failure}",
                    link_lost=link_lost,
                ) from write_failure
            if not reader_stopped:
                raise Ppk2CaptureFailed(
                    f"the reader on PPK2 port {link.device} did not stop",
                    link_lost=True,
                )
            payload = reader.payload() if reader is not None else b""
            if reader_error is not None:
                raise Ppk2CaptureFailed(
                    f"reading from PPK2 port {link.device} failed: "
                    f"{reader_error}",
                    link_lost=link_lost
                    or not (
                        reader is not None
                        and (reader.overflowed or reader.callback_failed)
                    ),
                )
            if reader is not None and not reader.retain_chunks and reader.has_on_chunk:
                return Capture(
                    samples=np.zeros(0, dtype=np.float32),
                    elapsed_s=elapsed,
                    sample_rate_hz=SAMPLE_RATE_HZ,
                    meta={
                        "spooled": True,
                        "raw_bytes": reader.received,
                        "logic_channels": DIGITAL_CHANNELS,
                    },
                    logic=None,
                    dropped=None,
                )

            calibration = link.calibration
            if self._voltage_mv is not None:
                calibration = calibration.at_voltage(self._voltage_mv)
            started = time.monotonic()
            try:
                alignment = protocol.align(payload)
                samples, logic = protocol.decode(
                    payload, calibration, offset=alignment.offset
                )
            except Ppk2CaptureFailed:
                raise
            except Exception as exc:  # noqa: BLE001 - decode error
                raise Ppk2CaptureFailed(
                    f"decoding {len(payload)} bytes from PPK2 port "
                    f"{link.device} failed: {exc}"
                ) from exc
            decode_s = time.monotonic() - started
            continuous = (
                protocol.counter_continuous(payload, offset=alignment.offset)
                if alignment.counter
                else None
            )
            dropped = None if continuous is None else not continuous
            return Capture(
                samples=np.asarray(samples, dtype=np.float32),
                elapsed_s=elapsed,
                sample_rate_hz=SAMPLE_RATE_HZ,
                meta={
                    "align_offset": alignment.offset,
                    "counter": alignment.counter,
                    "counter_score": alignment.score,
                    "decode_s": decode_s,
                    "raw_bytes": len(payload),
                    "logic_channels": DIGITAL_CHANNELS,
                },
                logic=np.asarray(logic, dtype=np.uint8),
                dropped=dropped,
            )

    # -- internals -----------------------------------------------------------

    def _require_link(self) -> SerialLink:
        link = self._link
        if link is None:
            raise Ppk2Unavailable(
                "the PPK2 is not open; the allocation must claim it first"
            )
        return link


__all__ = ["SerialPpk2Backend"]
