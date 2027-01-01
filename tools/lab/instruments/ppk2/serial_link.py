# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Discovery and the byte-level side of a PPK2 connection.

A PPK2 exposes two CDC ports and only one of them answers metadata. The
binding may name either port, or ``auto``; this module turns that into the one
handle that actually talks to the device, and owns the blocking reader that
keeps the host buffer drained while a capture runs.

``pyserial`` is imported only when a port is enumerated or opened, so a machine
without it can still import the backend and answer ``capabilities``.
"""

from __future__ import annotations

import os
import re
import threading
import time
from dataclasses import dataclass
from typing import Any
from typing import Callable
from typing import Dict
from typing import List
from typing import Optional
from typing import Sequence
from typing import Tuple

from .base import APPEAR_POLL_S
from .base import APPEAR_TIMEOUT_S
from .base import MAX_SAMPLE_RATIO
from .base import MAX_TAIL_S
from .base import READ_TIMEOUT_S
from .base import SAMPLE_BYTES
from .base import SAMPLE_RATE_HZ
from .base import WRITE_TIMEOUT_S
from .errors import Ppk2Capability
from .errors import Ppk2CaptureFailed
from .errors import Ppk2Unavailable
from .errors import Ppk2WriteFailed
from .protocol import Calibration
from .protocol import parse_metadata
from .protocol import read_metadata

#: The PPK2's fixed line speed.
BAUD = 9600
#: How long closing waits for the reader to leave its blocking read.
READER_JOIN_S = 1.0

#: How Windows names both PPK2 interfaces; other systems report the product.
_WINDOWS_DESCRIPTION = "nRF Connect USB CDC ACM"
_LINUX_PRODUCT = "PPK2"
#: Nordic Semiconductor's USB vendor id and the PPK2's product id.
_NORDIC_VID = 0x1915
_NORDIC_PID = 0xC00A


@dataclass(frozen=True)
class PortInfo:
    """The subset of ``serial.tools.list_ports`` a PPK2 needs."""

    device: str
    description: str = ""
    product: Optional[str] = None
    serial_number: Optional[str] = None
    location: Optional[str] = None


def list_ppk2_ports(
    ports_factory: Optional[Callable[[], Sequence[Any]]] = None,
) -> List[PortInfo]:
    """The ports that could belong to a PPK2, in enumeration order."""
    if ports_factory is None:
        try:
            from serial.tools import list_ports
        except ImportError as exc:
            raise Ppk2Unavailable(f"pyserial is not installed: {exc}") from exc
        try:
            entries = list(list_ports.comports())
        except OSError as exc:
            raise Ppk2Unavailable(
                f"enumerating serial ports failed: {exc}"
            ) from exc
    else:
        try:
            entries = list(ports_factory())
        except OSError as exc:
            raise Ppk2Unavailable(
                f"enumerating serial ports failed: {exc}"
            ) from exc

    if os.name == "nt":
        def matches(entry: Any) -> bool:
            vid = getattr(entry, "vid", None)
            pid = getattr(entry, "pid", None)
            if vid is not None and pid is not None:
                return vid == _NORDIC_VID and pid == _NORDIC_PID
            return str(getattr(entry, "description", "")).startswith(
                _WINDOWS_DESCRIPTION
            )
    else:
        def matches(entry: Any) -> bool:
            return getattr(entry, "product", None) == _LINUX_PRODUCT

    matched = [_port_info(entry) for entry in entries if matches(entry)]
    if not matched:
        return []
    # A PPK2 exposes two CDC interfaces and only one answers metadata; a
    # platform's naming rule may match just one of them. Completing the match
    # by serial number or USB location keeps both interfaces of the device in
    # the list, so reservations cover the data port as well.
    result: List[PortInfo] = []
    seen = set()
    for entry in entries:
        info = _port_info(entry)
        if info.device in seen:
            continue
        if any(
            info.device == known.device or _same_device(info, known)
            for known in matched
        ):
            seen.add(info.device)
            result.append(info)
    return result


def _port_info(entry: Any) -> PortInfo:
    return PortInfo(
        device=str(getattr(entry, "device", "")),
        description=str(getattr(entry, "description", "") or ""),
        product=getattr(entry, "product", None),
        serial_number=getattr(entry, "serial_number", None),
        location=getattr(entry, "location", None),
    )


def open_serial(
    device: str, serial_factory: Optional[Callable[..., Any]] = None
) -> Any:
    """Open one PPK2 data port with the timeouts the protocol needs.

    ``exclusive`` keeps a second process from taking the port while the agent
    holds it; the setting is ignored on Windows, where the agent's device
    ownership is the guard instead.
    """
    if serial_factory is not None:
        return serial_factory(
            device,
            baudrate=BAUD,
            timeout=READ_TIMEOUT_S,
            write_timeout=WRITE_TIMEOUT_S,
            exclusive=True,
        )
    try:
        import serial
    except ImportError as exc:
        raise Ppk2Unavailable(f"pyserial is not installed: {exc}") from exc
    return serial.Serial(
        device,
        baudrate=BAUD,
        timeout=READ_TIMEOUT_S,
        write_timeout=WRITE_TIMEOUT_S,
        exclusive=True,
    )


def _close_quietly(handle: Any) -> None:
    try:
        handle.close()
    except Exception:  # noqa: BLE001 - the handle is already unusable
        pass


def _is_write_timeout(exc: BaseException) -> bool:
    """Whether ``exc`` is pyserial's write timeout.

    pyserial is an optional dependency imported only where a port is used, so
    the class name is checked first: that keeps a stand-in exception class
    working on a machine without pyserial. When the module is present, an
    ``isinstance`` check covers a renamed subclass too.
    """
    if any(
        cls.__name__ == "SerialTimeoutException"
        for cls in type(exc).__mro__
    ):
        return True
    try:
        import serial
    except Exception:  # noqa: BLE001 - pyserial is optional
        return False
    timeout_type = getattr(serial, "SerialTimeoutException", None)
    return isinstance(timeout_type, type) and isinstance(exc, timeout_type)


_LOCATION_INTERFACE_SUFFIX = re.compile(r":\w+\.\d+$")


def _location_device(location: Any) -> str:
    """The device part of a USB location, without its interface suffix.

    Linux and Windows append ``:<config>.<interface>`` (``1-3:1.0``,
    ``1-3:x.0``). A bare trailing ``.1`` is a downstream USB port path, not an
    interface, so ``1-3.1`` and ``1-3.2`` are different devices.
    """
    return _LOCATION_INTERFACE_SUFFIX.sub("", str(location))


def _same_device(first: PortInfo, second: PortInfo) -> bool:
    """Whether two interfaces belong to one physical PPK2.

    The serial number is the reliable identity. Windows omits it on some
    drivers, and then the devices' USB location -- both interfaces of one
    device share the same base location -- is the next best evidence.
    """
    if first.serial_number and second.serial_number:
        return first.serial_number == second.serial_number
    if first.location and second.location:
        return _location_device(first.location) == _location_device(
            second.location
        )
    return False


def group_devices(ports: Sequence[PortInfo]) -> List[List[PortInfo]]:
    """Group ports by physical device, keeping enumeration order.

    ``_same_device`` need not be transitive on its own (one interface may
    carry only the serial number and another only the USB location), so the
    groups are its connected components rather than whichever group head
    happens to match first.
    """
    entries = list(ports)
    parent = list(range(len(entries)))

    def find(index: int) -> int:
        while parent[index] != index:
            parent[index] = parent[parent[index]]
            index = parent[index]
        return index

    for first in range(len(entries)):
        for second in range(first + 1, len(entries)):
            if _same_device(entries[first], entries[second]):
                left, right = find(first), find(second)
                if left != right:
                    parent[right] = left
    groups: Dict[int, List[PortInfo]] = {}
    for index, port in enumerate(entries):
        groups.setdefault(find(index), []).append(port)
    return list(groups.values())


def _named(ports: Sequence[PortInfo]) -> str:
    return ", ".join(port.device for port in ports)


def _describe_devices(groups: Sequence[Sequence[PortInfo]]) -> str:
    described = []
    for group in groups:
        text = _named(group)
        if group[0].serial_number:
            text += f" (serial {group[0].serial_number})"
        described.append(text)
    return "; ".join(described)


def _candidates(
    port: str, ports_factory: Optional[Callable[[], Sequence[Any]]]
) -> List[PortInfo]:
    """The ports worth probing for this attempt, in the order to try them."""
    ports = list_ppk2_ports(ports_factory)
    if port.strip().lower() == "auto":
        groups = group_devices(ports)
        if len(groups) > 1:
            raise Ppk2Capability(
                f'port: auto matched {len(groups)} PPK2 devices '
                f"({_describe_devices(groups)}); name the data port explicitly"
            )
        return list(groups[0]) if groups else []

    named = _same_port(ports, port)
    if named is None:
        # The binding may name a port the enumeration does not list (it can
        # appear a moment later); probing it directly is still worthwhile.
        return [PortInfo(device=port)]
    siblings = [
        candidate
        for candidate in ports
        if candidate.device != named.device and _same_device(named, candidate)
    ]
    return [named] + siblings


def _same_port(ports: Sequence[PortInfo], device: str) -> Optional[PortInfo]:
    for port in ports:
        if port.device == device:
            return port
    if os.name == "nt":
        folded = device.upper()
        for port in ports:
            if port.device.upper() == folded:
                return port
        return None
    if not device:
        return None
    try:
        wanted = os.path.realpath(device)
    except (OSError, ValueError):
        return None
    for port in ports:
        if not port.device:
            continue
        try:
            if os.path.realpath(port.device) == wanted:
                return port
        except (OSError, ValueError):
            continue
    return None


def _probe(
    device: str, serial_factory: Optional[Callable[..., Any]]
) -> Tuple[Optional[Any], Optional[Calibration], str]:
    """Open one port and ask for metadata; return the handle or why not."""
    try:
        handle = open_serial(device, serial_factory)
    except Ppk2Unavailable:
        raise
    except Exception as exc:  # noqa: BLE001 - a busy port is not this device
        return None, None, f"cannot open: {exc}"
    try:
        calibration = parse_metadata(read_metadata(handle))
    except Exception as exc:  # noqa: BLE001 - wrong interface, or unplugged
        _close_quietly(handle)
        return None, None, str(exc)
    return handle, calibration, ""


def open_ppk2(
    port: str,
    *,
    serial_factory: Optional[Callable[..., Any]] = None,
    ports_factory: Optional[Callable[[], Sequence[Any]]] = None,
    attempted: Optional[List[str]] = None,
) -> "SerialLink":
    """Open the one PPK2 port that answers, retrying while it enumerates.

    Closing a PPK2 makes it disappear from USB for a few seconds, so a run
    that follows one that closed the port legitimately has to wait for it.
    ``attempted`` records every device probed, in order, for the caller's
    conflict check after the open fails.
    """
    deadline = time.monotonic() + APPEAR_TIMEOUT_S
    attempts: Dict[str, str] = {}
    while True:
        for candidate in _candidates(port, ports_factory):
            if attempted is not None and candidate.device not in attempted:
                attempted.append(candidate.device)
            handle, calibration, error = _probe(
                candidate.device, serial_factory
            )
            if handle is not None and calibration is not None:
                return SerialLink(candidate, handle, calibration)
            attempts[candidate.device] = error
        if time.monotonic() >= deadline:
            raise Ppk2Unavailable(_unavailable_message(port, attempts))
        time.sleep(APPEAR_POLL_S)


def _unavailable_message(port: str, attempts: Dict[str, str]) -> str:
    if not attempts:
        return (
            f'no PPK2 was enumerated within {APPEAR_TIMEOUT_S:g} s '
            f'(binding requested port "{port}"); check its USB connection'
        )
    tried = "; ".join(
        f"{device} ({error or 'no metadata'})"
        for device, error in attempts.items()
    )
    return (
        f"no PPK2 answered metadata on the ports tried: {tried}; a PPK2 "
        "exposes two CDC ports and only one answers, so check the binding's "
        "port"
    )


def capture_byte_budget(limit_s: float) -> int:
    """Bytes one capture of ``limit_s`` may carry before the reader refuses.

    The stream is 100 kHz x 4 bytes; the allowance is the same upper bound
    ``summarize`` puts on the sample count (5% plus one read timeout of tail),
    so the reader only refuses a stream the capture would have rejected
    anyway. This keeps a capture bounded even when the auto-stop timer never
    fires.
    """
    frames = limit_s * SAMPLE_RATE_HZ * MAX_SAMPLE_RATIO
    frames += MAX_TAIL_S * SAMPLE_RATE_HZ
    return int(frames) * SAMPLE_BYTES


class SampleReader:
    """Drain one PPK2 port into memory while a capture runs.

    Reading blocks on :meth:`read`, never ``sleep`` then read: the host buffer
    overflows at 100 kHz otherwise. Decoding is deliberately not done here --
    it would not keep up -- so the reader only appends bytes.
    """

    def __init__(
        self,
        handle: Any,
        *,
        max_bytes: Optional[int] = None,
        on_chunk: Optional[Callable[[bytes], Optional[bool]]] = None,
        retain_chunks: bool = True,
    ) -> None:
        self.handle = handle
        self.chunks: List[bytes] = []
        self.error: Optional[BaseException] = None
        #: The byte budget this reader refuses to exceed, if any.
        self.max_bytes = max_bytes
        self._on_chunk = on_chunk
        #: Whether the reader keeps received chunks in memory for ``payload()``.
        self.retain_chunks = bool(retain_chunks)
        #: Whether a host-side ``on_chunk`` callback was registered.
        self.has_on_chunk = on_chunk is not None
        #: Set when the budget, rather than the handle, ended the capture.
        self.overflowed = False
        #: Set when the host-side ``on_chunk`` callback raised an exception.
        self.callback_failed = False
        #: When the first byte arrived. The capture's sampling window is
        #: measured from here, not from the START command: the first write
        #: after power-on can take a few hundred milliseconds before the
        #: device streams, and counting that as sampling time fails a short
        #: capture's completeness check.
        self.first_at: Optional[float] = None
        #: Bytes received so far, measured against ``max_bytes``.
        self.received = 0
        #: Set once the first chunk of sample data arrived, for the backend's
        #: first-sample wait.
        self.first_sample = threading.Event()
        self._stop = threading.Event()
        self._started = False
        self._thread = threading.Thread(
            target=self._run, name="ppk2-reader", daemon=True
        )

    @property
    def alive(self) -> bool:
        return self._started and self._thread.is_alive()

    def start(self) -> None:
        # Mark started only after the thread is running: a failed start must
        # leave ``stop()`` reporting a reader that never existed.
        self._thread.start()
        self._started = True

    def stop(self, timeout: float = READER_JOIN_S) -> bool:
        """Ask the reader to finish; ``False`` if it did not within timeout."""
        if not self._started:
            return True
        self._stop.set()
        self._thread.join(timeout)
        return not self._thread.is_alive()

    def payload(self) -> bytes:
        return b"".join(self.chunks)

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                waiting = int(getattr(self.handle, "in_waiting", 0) or 0)
                data = self.handle.read(max(1, waiting))
            except Exception as exc:  # noqa: BLE001 - surfaced by stop_capture
                self.error = exc
                return
            if data:
                if self.first_at is None:
                    self.first_at = time.monotonic()
                    self.first_sample.set()
                if self.retain_chunks:
                    self.chunks.append(data)
                self.received += len(data)
                if (
                    self.max_bytes is not None
                    and self.received > self.max_bytes
                ):
                    # The cap is a hard bound on the capture, not a hint:
                    # stopping here keeps a timer that never fired from
                    # turning into unbounded memory.
                    self.overflowed = True
                    self.error = Ppk2CaptureFailed(
                        f"the PPK2 streamed more than {self.max_bytes} bytes, "
                        "past this capture's hard limit"
                    )
                    return
                if self._on_chunk is not None:
                    try:
                        keep_going = self._on_chunk(data)
                    except Exception as exc:  # noqa: BLE001 - surfaced by stop_capture
                        self.callback_failed = True
                        self.error = exc
                        return
                    if keep_going is False:
                        return


class SerialLink:
    """One open PPK2 data port, its calibration and its reader."""

    def __init__(self, info: PortInfo, handle: Any, calibration: Calibration):
        self.info = info
        self.handle = handle
        self.calibration = calibration
        self._reader: Optional[SampleReader] = None
        #: A reader that did not leave its blocking read within the join
        #: timeout. It still owns the handle, so no second reader may start on
        #: this port; closing is the only way out.
        self._stuck_reader: Optional[SampleReader] = None

    @property
    def device(self) -> str:
        return self.info.device

    def write(self, command: bytes) -> None:
        handle = self.handle
        if handle is None:
            raise Ppk2Unavailable(f"PPK2 port {self.device} is closed")
        try:
            written = handle.write(command)
        except Exception as exc:  # noqa: BLE001 - classified below
            if _is_write_timeout(exc):
                raise Ppk2WriteFailed(
                    f"writing to PPK2 port {self.device} timed out: {exc}"
                ) from exc
            raise Ppk2Unavailable(
                f"writing to PPK2 port {self.device} failed: {exc}"
            ) from exc
        if written is not None:
            count = written if isinstance(written, int) else len(written)
            if count < len(command):
                raise Ppk2WriteFailed(
                    f"writing to PPK2 port {self.device} wrote {count} of "
                    f"{len(command)} bytes"
                )

    def reset_input_buffer(self) -> None:
        handle = self.handle
        if handle is None:
            raise Ppk2Unavailable(f"PPK2 port {self.device} is closed")
        try:
            handle.reset_input_buffer()
        except Exception as exc:  # noqa: BLE001 - the link is gone
            raise Ppk2Unavailable(
                f"clearing PPK2 port {self.device} failed: {exc}"
            ) from exc

    def ensure_reader_ready(self) -> None:
        """Refuse a new capture when a stuck reader still owns the port.

        ``start_capture`` calls this before touching the input buffer or the
        device, and ``start_reader`` keeps the check as a last guard.
        """
        if self._stuck_reader is not None:
            raise Ppk2Unavailable(
                f"PPK2 port {self.device} still has a reader stuck in a "
                "blocking read; reopen the port"
            )

    def start_reader(
        self,
        *,
        max_bytes: Optional[int] = None,
        on_chunk: Optional[Callable[[bytes], Optional[bool]]] = None,
        retain_chunks: bool = True,
    ) -> SampleReader:
        self.ensure_reader_ready()
        if self._reader is not None and self._reader.alive:
            raise Ppk2CaptureFailed(
                f"PPK2 port {self.device} already has a reader running"
            )
        reader = SampleReader(
            self.handle,
            max_bytes=max_bytes,
            on_chunk=on_chunk,
            retain_chunks=retain_chunks,
        )
        reader.start()
        self._reader = reader
        return reader

    def stop_reader(self) -> Optional[SampleReader]:
        """Stop the reader and return it, so the caller can inspect it.

        A reader that overran the join timeout is kept as ``_stuck_reader``:
        its thread still reads from the handle, so allowing another capture
        would have two threads consuming the same stream.
        """
        reader, self._reader = self._reader, None
        if reader is not None and not reader.stop():
            self._stuck_reader = reader
        return reader

    def close(self) -> None:
        """Stop the reader and close the port. Idempotent."""
        self.stop_reader()
        stuck, self._stuck_reader = self._stuck_reader, None
        if stuck is not None:
            stuck.stop()
        handle, self.handle = self.handle, None
        if handle is not None:
            _close_quietly(handle)


__all__ = [
    "BAUD",
    "PortInfo",
    "SampleReader",
    "SerialLink",
    "capture_byte_budget",
    "group_devices",
    "list_ppk2_ports",
    "open_ppk2",
    "open_serial",
]
