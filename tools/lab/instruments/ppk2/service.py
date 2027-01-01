# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""The per-testbed facade the HTTP layer talks to.

One :class:`Ppk2Service` exists per testbed. It owns the backend chosen from the
binding, the supply state that survives between requests, the capture tokens and
their artifacts. Every number a suite asserts on is computed here, from whatever
float32 series the backend returns -- so swapping the backend changes the
samples, never the definition of the summary.
"""

from __future__ import annotations

import hashlib
import json
import logging
import math
import os
import secrets
import shutil
import stat
import threading
import time
from dataclasses import dataclass
from dataclasses import field
from datetime import datetime
from datetime import timezone
from typing import TYPE_CHECKING
from typing import Any
from typing import Dict
from typing import Iterable
from typing import List
from typing import Optional
from typing import Set
from typing import Tuple

from .base import DIGITAL_CHANNELS
from .base import PPK2_FIXTURE
from .base import SAMPLE_BYTES
from .base import SAMPLE_RATE_HZ
from .base import SOURCE_MAX_MV
from .base import SOURCE_MIN_MV
from .base import WAIT_SLICE_S
from .base import Capture
from .base import Ppk2Options
from .base import parse_ppk2_options
from .base import ppk2_connection
from .errors import Ppk2BadRequest
from .errors import Ppk2Busy
from .errors import Ppk2Capability
from .errors import Ppk2CaptureFailed
from .errors import Ppk2Error
from .errors import Ppk2Timeout
from .errors import Ppk2TokenNotFound
from .errors import Ppk2TooLarge
from .errors import Ppk2Unavailable
from .errors import Ppk2Unsupported
from .errors import Ppk2WriteFailed
from .null import UnsupportedPpk2
from .registry import arbitration
from .registry import normalize_port
from .registry import open_ports
from .registry import reserve
from .spool import summarize_samples_core

if TYPE_CHECKING:  # pragma: no cover - typing only
    import numpy as np

#: Default artifact chunk callers may read in one request.
DEFAULT_CHUNK_BYTES = 4 * 1024 * 1024
#: Hard ceiling on one artifact request.
MAX_CHUNK_BYTES = 64 * 1024 * 1024
#: How long teardown waits for a capture that is decoding.
STOP_TIMEOUT_S = 15.0
#: Ceiling on a power-cycle's off time. The supply lock is held across it, and
#: the runner's HTTP budget is 60 s, so the cap stays well below both.
MAX_CYCLE_OFF_S = 30.0
#: Ceiling on one ``wait`` request's blocking time.
MAX_WAIT_S = 60.0
#: How long a capture may stay armed before its first sample arrives. The
#: first write after power-on can take a few hundred milliseconds; past this,
#: the device is not streaming and the capture is failed rather than left
#: armed forever.
FIRST_SAMPLE_TIMEOUT_S = 2.0

logger = logging.getLogger(__name__)


def _wait_for_cancel(cancel: threading.Event, timeout: float) -> bool:
    """Wait up to ``timeout`` seconds for ``cancel``; True if it was set.

    The wait is sliced to at most :data:`WAIT_SLICE_S` so an unbounded timeout
    cannot overflow the condition wait and a cancellation is noticed promptly.
    """
    deadline = time.monotonic() + max(0.0, timeout)
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            return cancel.is_set()
        if cancel.wait(min(WAIT_SLICE_S, remaining)):
            return True


def _testbed_dir_name(testbed_id: str) -> str:
    """The artifact directory name of one testbed.

    A fixed prefix plus a short hash of the id: the id reaches the filesystem
    only through a digest, so ``.``, ``..`` and path separators cannot make the
    name leave the PPK2 root. Write and cleanup call this same function.
    """
    digest = hashlib.sha1(str(testbed_id).encode("utf-8")).hexdigest()[:16]
    return "t_" + digest


def _is_within(root: str, path: str) -> bool:
    """Whether ``path`` is properly inside ``root`` after realpath."""
    try:
        return os.path.commonpath([root, path]) == root and path != root
    except ValueError:
        return False


def _is_redirect(path: str) -> bool:
    """Whether ``path`` is a symlink, or a Windows reparse point (a junction).

    ``os.path.islink`` covers POSIX and Windows symlinks; a directory junction
    is a reparse point that it reports as a plain directory, so the attribute
    is checked too. Either kind would send a write or a delete outside the
    artifact root.
    """
    try:
        if os.path.islink(path):
            return True
        attributes = os.lstat(path).st_file_attributes
    except (OSError, AttributeError):
        return False
    return bool(attributes & getattr(stat, "FILE_ATTRIBUTE_REPARSE_POINT", 0))


def _redirected_chain(root: str, components: Iterable[str] = ()) -> Optional[str]:
    """The first existing redirect on the artifact path under ``root``.

    ``root`` and each existing component below it are checked; the ones below a
    missing directory cannot exist either, so the walk stops there. The return
    value names the offending path for the log or the error.
    """
    path = root
    if _is_redirect(path):
        return path
    for component in components:
        path = os.path.join(path, component)
        if _is_redirect(path):
            return path
        if not os.path.lexists(path):
            return None
    return None


def _default_artifact_root() -> str:
    """Where captures are written when the caller does not choose a directory."""
    return os.path.join(os.path.expanduser("~"), ".sifli", "ppk2-artifacts")


def _artifact_chain(
    artifact_dir: Optional[str],
) -> Tuple[str, Tuple[str, ...]]:
    """The first path the redirect check inspects and the components below it.

    A caller-chosen directory is checked from itself down. For the default
    layout the check starts at ``~/.sifli`` so a link there cannot redirect
    every capture made without an explicit directory; anything above it is
    left alone, because a system path such as ``/tmp`` on macOS is a
    legitimate link.
    """
    if artifact_dir:
        return artifact_dir, ()
    home = os.path.expanduser("~")
    return os.path.join(home, ".sifli"), ("ppk2-artifacts",)


#: One physical PPK2 per port, process-wide. Two testbeds whose bindings name
#: the same device would otherwise both drive it; the second claim is refused.
_DEVICE_LOCK = threading.Lock()
_DEVICE_OWNERS: Dict[str, str] = {}


def _device_key(port: str) -> str:
    r"""A port's ownership key, resolved the way the registry names ports.

    On POSIX an alias such as a ``/dev/serial/by-id`` symlink and the
    enumerated device name are one device, so the real path is the key;
    Windows folding and the ``\\.\`` prefix are the registry's rule.
    """
    text = str(port).strip()
    if os.name != "nt" and text:
        try:
            text = os.path.realpath(text) or text
        except (OSError, ValueError):
            pass
    return normalize_port(text)


def _now() -> str:
    return datetime.now(timezone.utc).isoformat()


@dataclass
class Ppk2Measurement:
    """One capture session, from ``start`` to ``close``."""

    token: str
    name: str
    voltage_mv: int
    sample_rate_hz: int
    started_at: str
    retain_samples: bool
    seconds: Optional[float] = None
    #: The hard cap on this capture's sampling window, in seconds. Always set:
    #: an omitted ``seconds`` is capped at the bench's ``max_capture_s``.
    limit_s: Optional[float] = None
    state: str = "running"  # running | stopping | done | failed
    summary: Optional[Dict[str, Any]] = None
    artifacts: Dict[str, Dict[str, Any]] = field(default_factory=dict)
    error: Optional[Ppk2Error] = None
    directory: Optional[str] = None
    #: Artifact name -> the file its bytes are in. A read of any artifact opens
    #: the file that holds that artifact, so this is the only path lookup.
    artifact_paths: Dict[str, str] = field(default_factory=dict)
    capture_meta: Dict[str, Any] = field(default_factory=dict)
    done: threading.Event = field(default_factory=threading.Event)
    finished_at: Optional[str] = None
    #: Set by the limit watchdog when the device never streamed. The decode
    #: thread raises it instead of summarizing whatever it got.
    watchdog_error: Optional[Ppk2Error] = None
    #: Cancels the limit watchdog; setting it releases its wait immediately.
    limit_cancel: threading.Event = field(default_factory=threading.Event)
    #: The watchdog thread; kept so its owner can tell that it has left.
    limit_thread: Optional[threading.Thread] = None


class Ppk2Service:
    """Everything the PPK2 routes of one testbed may do."""

    def __init__(
        self,
        backend,
        options: Optional[Ppk2Options],
        *,
        testbed_id: str = "",
        artifact_dir: Optional[str] = None,
    ) -> None:
        self.backend = backend
        self.options = options
        self.testbed_id = testbed_id
        self._lock = threading.Lock()
        self._measurements: Dict[str, Ppk2Measurement] = {}
        #: Tokens a release has dropped while their decoder still holds the
        #: device: the route side answers 404 for them until they settle.
        self._hidden_tokens: Set[str] = set()
        self._active_token: Optional[str] = None
        self._open = False
        self._powered = False
        self._voltage_mv: Optional[int] = None
        self._claimed_port: Optional[str] = None
        self._since = _now()
        self._root = artifact_dir or _default_artifact_root()
        self._chain_base, self._chain_prefix = _artifact_chain(artifact_dir)
        self._cleanup_artifacts()

    # -- capabilities and status --------------------------------------------

    def capabilities(self) -> Dict[str, Any]:
        """What this backend can do. Always answers, supported or not."""
        payload = dict(self.backend.capabilities())
        payload.setdefault("supported", bool(self.backend.supported))
        payload.setdefault("reason", None)
        payload.setdefault("backend", getattr(self.backend, "name", "unknown"))
        payload["voltage_range_mv"] = [SOURCE_MIN_MV, SOURCE_MAX_MV]
        payload["sample_rate_hz"] = SAMPLE_RATE_HZ
        payload["sample_bytes"] = SAMPLE_BYTES
        # A backend that cannot decode the digital inputs reports none, and so
        # does one that predates the decoder: an unstated count is zero, never
        # an optimistic eight. The backend's own answer is the only source, the
        # same way ``calibrated`` is never invented.
        channels = payload.get("digital_channels")
        payload["digital_channels"] = 0 if channels is None else int(channels)
        if self.options is not None:
            payload["max_capture_s"] = self.options.max_capture_s
            payload["artifact_retention_days"] = self.options.retention_days
        payload["powered"] = self._powered
        return payload

    def ppk2_reserved_ports(self) -> Tuple[str, ...]:
        """Every serial port this testbed's PPK2 occupies.

        The backend reports both CDC interfaces of the selected device; the
        open port is added from the service's own state as well, so a backend
        that does not enumerate still reserves what it actually opened.
        """
        ports: List[str] = []
        if self._claimed_port:
            ports.append(str(self._claimed_port))
        try:
            payload = self.backend.capabilities()
        except Exception:  # noqa: BLE001 - an unavailable backend has no port
            payload = {}
        if isinstance(payload, dict):
            for entry in payload.get("ports") or []:
                port = (
                    entry.get("port") if isinstance(entry, dict) else entry
                )
                if port:
                    ports.append(str(port))
            if payload.get("port"):
                ports.append(str(payload["port"]))
        unique: List[str] = []
        seen = set()
        for port in ports:
            if port not in seen:
                seen.add(port)
                unique.append(port)
        return tuple(unique)

    def status(self) -> Dict[str, Any]:
        with self._lock:
            measurement = None
            if self._active_token:
                active = self._measurements.get(self._active_token)
                if active is not None:
                    measurement = {
                        "name": active.name,
                        "state": active.state,
                        "retain_samples": active.retain_samples,
                        "limit_s": active.limit_s,
                    }
            return {
                "testbed_id": self.testbed_id,
                "port": self._claimed_port,
                "powered": self._powered,
                "voltage_mv": self._voltage_mv,
                "measuring": measurement is not None,
                "measurement": measurement,
                "since": self._since,
            }

    # -- claim and release ---------------------------------------------------

    def claim(self) -> None:
        """Open the device and bring the DUT to a known powered state.

        Called from the allocation, not from a route: the PPK2 is usually the
        board's only supply, so a console or unity run needs it powered too.

        A decoder left over from the previous claim may still be driving the
        same device. Stopping it first is what makes the retry after a failed
        release meaningful, and the check that follows refuses to start a
        second one on top of it: a new allocation must not share the backend
        with the old run's decode thread.
        """
        if self.options is None:
            raise Ppk2Unsupported(
                "this testbed does not wire fixture ppk2 in its binding"
            )
        self._stop_all_and_wait()
        with self._lock:
            if self._active_token is not None:
                raise Ppk2Busy(
                    "the previous capture is still stopping; retry in a moment"
                )
            self._check_declared_port_owner()
            try:
                self._open_or_raise()
            except Ppk2Unavailable:
                # With ``auto`` the port is only known after enumeration. If a
                # PPK2 the agent already drives is on the bus, the OS refused
                # the second open; that is a conflict, not a missing device.
                owner = self._owner_of_an_enumerated_port()
                if owner is not None:
                    raise Ppk2Busy(
                        f'PPK2 on {owner[1]} is already held by testbed '
                        f'"{owner[0]}"'
                    )
                raise
            # Re-assert the binding's voltage on every claim: a previous run may
            # have changed it, and source mode needs a voltage set in this
            # session before it will measure.
            self._call(self.backend.power_off)
            self._powered = False
            steps = self._call(self.backend.set_voltage, self.options.voltage_mv)
            self._voltage_mv = self.options.voltage_mv
            self._call(self.backend.power_on)
            self._powered = True
            self._since = _now()
            return steps

    def release_claim(self) -> None:
        """Power the DUT off, keep the port open for the next allocation.

        Closing the port makes the PPK2 reappear on USB a few seconds later;
        keeping it open and sending the off command avoids that wait on every
        run. ``shutdown`` is the one that closes it.

        A capture still decoding keeps its token and the busy marker: its worker
        is using the backend, and forgetting it here would let the next claim
        start a second decode on the same device. The next claim (or close)
        picks it up. Until then the token is hidden from the route side, which
        answers 404, and an unsettled release raises ``Ppk2Busy`` before
        touching the supply so the runtime keeps the board in its releasing
        state and retries.

        A power-off failure other than a lost link propagates. The runtime keeps
        the board in its releasing state and retries the whole teardown, so
        swallowing the error would leave a board reported as free while the
        supply was never cut.
        """
        settled = self._stop_all_and_wait()
        unsettled = not settled
        with self._lock:
            for token, measurement in list(self._measurements.items()):
                if measurement.state in ("done", "failed"):
                    del self._measurements[token]
                    self._hidden_tokens.discard(token)
                else:
                    self._hidden_tokens.add(token)
                    # A capture that started while this release was waiting
                    # is still running: it must block the release as well.
                    unsettled = True
            active = (
                self._measurements.get(self._active_token)
                if self._active_token is not None
                else None
            )
            if active is None or active.state in ("done", "failed"):
                self._active_token = None
            if unsettled:
                raise Ppk2Busy(
                    "the PPK2 capture is still stopping; retry the release "
                    "in a moment"
                )
            if self._open:
                try:
                    self.backend.power_off()
                except Ppk2Unavailable:
                    # The link is gone; close it so the next allocation
                    # reopens instead of failing on the same dead handle.
                    self._invalidate()
                except Ppk2Error:
                    # The command did not complete on a live link (for
                    # example a write timeout or short write): keep the handle
                    # and propagate so the runtime retries the teardown.
                    raise
                self._powered = False
        self._cleanup_artifacts()

    def shutdown(self) -> None:
        """Power off and close the port. Called when the agent stops."""
        settled = self._stop_all_and_wait()
        if not settled:
            logger.warning(
                'testbed "%s": a PPK2 capture was still stopping at '
                "shutdown; aborting the device handle",
                self.testbed_id,
            )
            abort = getattr(self.backend, "abort", None)
            if callable(abort):
                try:
                    abort()
                except Exception:  # noqa: BLE001 - shutdown still closes
                    logger.warning(
                        'testbed "%s": aborting the PPK2 handle failed',
                        self.testbed_id,
                        exc_info=True,
                    )
        with self._lock:
            self._measurements.clear()
            self._hidden_tokens.clear()
            self._active_token = None
            try:
                if self._open:
                    self.backend.power_off()
            except Exception:
                pass
            self._powered = False
            try:
                self.backend.close()
            finally:
                self._open = False
                self._release_device()
        self._cleanup_artifacts()

    # -- power and voltage ---------------------------------------------------

    def power_on(self) -> Dict[str, Any]:
        with self._lock:
            self._ensure_idle_locked("power_on")
            self._ensure_supply_voltage_locked()
            self._call(self.backend.power_on)
            self._powered = True
            return {"powered": True, "voltage_mv": self._voltage_mv}

    def power_off(self) -> Dict[str, Any]:
        with self._lock:
            self._ensure_idle_locked("power_off")
            self._open_or_raise()
            self._call(self.backend.power_off)
            self._powered = False
            return {"powered": False}

    def cycle(self, off_s: float = 1.0) -> Dict[str, Any]:
        value = _finite(off_s, "off_s")
        if value < 0:
            raise Ppk2BadRequest("off_s must be a non-negative number")
        if value > MAX_CYCLE_OFF_S:
            raise Ppk2Capability(
                f"off_s is at most {MAX_CYCLE_OFF_S:g} s; the supply lock is "
                "held for the whole cycle"
            )
        with self._lock:
            self._ensure_idle_locked("cycle")
            self._ensure_supply_voltage_locked()
            started = time.monotonic()
            self._call(self.backend.power_off)
            self._powered = False
            time.sleep(value)
            self._call(self.backend.power_on)
            self._powered = True
            self._since = _now()
            return {
                "powered": True,
                "cycle_s": time.monotonic() - started,
                "voltage_mv": self._voltage_mv,
            }

    def set_voltage(self, voltage_mv: Any) -> Dict[str, Any]:
        value = _strict_int(voltage_mv, "voltage_mv")
        if not SOURCE_MIN_MV <= value <= SOURCE_MAX_MV:
            raise Ppk2Capability(
                f"a PPK2 sources {SOURCE_MIN_MV}-{SOURCE_MAX_MV} mV, not "
                f"{value} mV"
            )
        with self._lock:
            self._ensure_idle_locked("set_voltage")
            self._open_or_raise()
            steps = self._call(self.backend.set_voltage, value)
            self._voltage_mv = value
            return {"voltage_mv": value, "applied_steps": int(steps)}

    # -- capture -------------------------------------------------------------

    def start_capture(
        self,
        name: Any = "measure",
        seconds: Any = None,
        retain_samples: bool = True,
    ) -> Dict[str, Any]:
        if self.options is None:
            raise Ppk2Unsupported(
                "this testbed does not wire fixture ppk2 in its binding"
            )
        label = str(name or "measure").strip() or "measure"
        duration: Optional[float] = None
        if seconds is not None:
            duration = _finite(seconds, "seconds")
            if duration <= 0:
                raise Ppk2BadRequest("seconds must be positive")
            if duration > self.options.max_capture_s:
                raise Ppk2Capability(
                    f"seconds exceeds this bench's max_capture_s "
                    f"({self.options.max_capture_s:g})"
                )
        self._cleanup_artifacts()
        with self._lock:
            self._ensure_idle_locked("start_capture")
            # An omitted duration is still bounded: the bench's max_capture_s
            # is the hard cap of every manual capture, so a suite that forgets
            # to stop one does not stream until someone notices.
            limit_s = (
                duration
                if duration is not None
                else float(self.options.max_capture_s)
            )
            self._ensure_supply_voltage_locked()
            self._call(self.backend.start_capture, limit_s)
            token = secrets.token_urlsafe(16)
            measurement = Ppk2Measurement(
                token=token,
                name=label,
                voltage_mv=int(self._voltage_mv or self.options.voltage_mv),
                sample_rate_hz=SAMPLE_RATE_HZ,
                started_at=_now(),
                retain_samples=bool(retain_samples),
                seconds=duration,
                limit_s=limit_s,
            )
            self._measurements[token] = measurement
            self._active_token = token
            watchdog = threading.Thread(
                target=self._limit_watch,
                args=(measurement,),
                name=f"ppk2-limit-{token[:8]}",
                daemon=True,
            )
            measurement.limit_thread = watchdog
            watchdog.start()
            return {
                "token": token,
                "name": label,
                "sample_rate_hz": SAMPLE_RATE_HZ,
                "voltage_mv": measurement.voltage_mv,
                "started_at": measurement.started_at,
                "limit_s": limit_s,
            }

    def stop_capture(self, token: str) -> Dict[str, Any]:
        with self._lock:
            measurement = self._measurement_locked(token)
            if measurement.state in ("done", "failed"):
                return self._terminal_locked(measurement)
            if measurement.state == "stopping":
                return {"state": "stopping"}
            self._begin_stop_locked(measurement)
        return {"state": "stopping"}

    def wait_capture(self, token: str, timeout: float = 30.0) -> Dict[str, Any]:
        budget = _finite(timeout, "timeout")
        if budget < 0:
            raise Ppk2BadRequest("timeout must not be negative")
        if budget > MAX_WAIT_S:
            raise Ppk2BadRequest(f"timeout is at most {MAX_WAIT_S:g} s")
        with self._lock:
            measurement = self._measurement_locked(token)
        if not measurement.done.wait(budget):
            raise Ppk2Timeout(
                f"the capture did not finish within {budget:g} s"
            )
        with self._lock:
            # The token may have been closed or released while this request
            # slept; look it up again rather than returning a stale object.
            measurement = self._measurement_locked(token)
            return self._terminal_locked(measurement)

    def close_capture(self, token: str) -> Dict[str, Any]:
        """Stop a capture and forget it, or report that it is still stopping.

        A decoder that did not finish within ``STOP_TIMEOUT_S`` keeps its token
        and the busy marker: its worker still owns the backend, and forgetting
        it would let a new allocation start a second decode on the same device.
        The client retries once the decoder settles; the HTTP status stays 200
        because the request itself was fine.
        """
        with self._lock:
            measurement = self._measurement_locked(token)
            running = measurement.state in ("running", "stopping")
        if running:
            try:
                self.stop_capture(token)
            except Ppk2TokenNotFound:
                pass
            if not measurement.done.wait(STOP_TIMEOUT_S):
                with self._lock:
                    state = measurement.state
                return {"closed": False, "state": state}
        with self._lock:
            self._measurements.pop(token, None)
            if self._active_token == token:
                self._active_token = None
        self._cleanup_artifacts()
        return {"closed": True}

    def close_all(self) -> None:
        """Stop and forget every finished capture, keeping the artifacts.

        Only sessions in the snapshot that reached a terminal state are
        removed. One whose decoder outlived the timeout keeps its token and
        ``_active_token``, and ``Ppk2Busy`` is raised so the caller can retry
        once it settles.
        """
        with self._lock:
            measurements = list(self._measurements.values())
            for measurement in measurements:
                if measurement.state == "running":
                    self._begin_stop_locked(measurement)
        deadline = time.monotonic() + STOP_TIMEOUT_S
        for measurement in measurements:
            measurement.done.wait(max(0.0, deadline - time.monotonic()))
        unsettled = False
        with self._lock:
            for measurement in measurements:
                if measurement.state in ("running", "stopping"):
                    unsettled = True
                    continue
                self._measurements.pop(measurement.token, None)
                self._hidden_tokens.discard(measurement.token)
            active = (
                self._measurements.get(self._active_token)
                if self._active_token is not None
                else None
            )
            if active is None or active.state in ("done", "failed"):
                self._active_token = None
        self._cleanup_artifacts()
        if unsettled:
            raise Ppk2Busy(
                "a PPK2 capture is still stopping; retry in a moment"
            )

    # -- artifacts -----------------------------------------------------------

    def read_artifact(
        self,
        token: str,
        name: str = "raw",
        offset: int = 0,
        length: Optional[int] = None,
    ) -> Dict[str, Any]:
        with self._lock:
            try:
                measurement = self._measurement_locked(token)
            except Ppk2TokenNotFound as exc:
                # Same rule as the errors below: the log line carries the
                # exception, and a capture token is a capability.
                raise Ppk2TokenNotFound(
                    "no capture session has this token (it was closed or "
                    "released)"
                ) from exc
            if measurement.state != "done":
                # The token stays out of this text: the server logs the
                # exception, and a capability the client can replay is not one
                # a log file should carry.
                raise Ppk2BadRequest(
                    "the capture is not finished "
                    f"(state: {measurement.state})"
                )
            entry = measurement.artifacts.get(str(name))
            path = measurement.artifact_paths.get(str(name))
            if entry is None or not path:
                raise Ppk2BadRequest(f'this capture has no artifact "{name}"')
            size = int(entry["size"])
            # Open while the state lock is held so a close/cleanup cannot
            # delete the file between the lookup and the open. Once open, the
            # handle keeps the data readable even if the entry is unlinked,
            # and on Windows an open handle also makes the delete fail.
            try:
                handle = open(path, "rb")
            except FileNotFoundError as exc:
                raise Ppk2BadRequest("artifact is no longer available") from exc
        try:
            if offset < 0:
                raise Ppk2BadRequest("offset must not be negative")
            if size and offset >= size:
                raise Ppk2BadRequest(
                    f"offset {offset} is past the {size}-byte artifact"
                )
            if length is None:
                length = DEFAULT_CHUNK_BYTES
            length = _strict_int(length, "length")
            if length <= 0:
                raise Ppk2BadRequest("length must be positive")
            if length > MAX_CHUNK_BYTES:
                raise Ppk2TooLarge(
                    f"one artifact read is at most {MAX_CHUNK_BYTES} bytes"
                )
            handle.seek(offset)
            data = handle.read(length)
        finally:
            handle.close()
        return {
            "name": str(name),
            "size": size,
            "offset": offset,
            "length": len(data),
            "data": data,
        }

    # -- internals -----------------------------------------------------------

    def _open_or_raise(self) -> None:
        if self._open:
            return
        # Opening the device and publishing the ports it occupies is one
        # decision under the arbitration lock: a usb_host open that got the
        # lock first is visible to the busy check below, and the reservation
        # usb_host must respect is published before this lock is released.
        with arbitration():
            if self._open:
                return
            busy = [
                port
                for port in self._open_candidates()
                if normalize_port(port) in set(open_ports())
            ]
            if busy:
                raise Ppk2Busy(
                    f"PPK2 port {busy[0]} is open in a usb_host serial "
                    "session; close it before claiming the supply"
                )
            self._call(self.backend.open)
            self._open = True
            self._claim_device()
            if self.testbed_id:
                reserve(self.testbed_id, self.ppk2_reserved_ports())

    def _open_candidates(self) -> Tuple[str, ...]:
        """Ports this service could open, as far as they can be known beforehand.

        The backend reports both interfaces of the selected device when it can
        enumerate them; an explicit binding port is added even when it cannot,
        and ``auto`` names nothing until the open resolves it.
        """
        ports: List[str] = []
        if self.options is not None:
            port = self.options.port.strip()
            if port and port.lower() != "auto":
                ports.append(port)
        for port in self.ppk2_reserved_ports():
            if port not in ports:
                ports.append(port)
        return tuple(ports)

    def _ensure_supply_voltage_locked(self) -> None:
        """Open the port and re-apply the binding voltage if this session has
        none. Caller holds ``_lock``.

        A handle reopened after a lost link starts without a voltage --
        ``_invalidate`` forgets it -- and source mode refuses to start a
        capture until one has been set in this session. Powering on without it
        would drive the DUT at whatever the device last held, which is not the
        voltage the binding promised. Re-applying the binding value makes a
        reconnect behave like a fresh claim. A failure leaves the output off:
        the caller only powers on after this returns.
        """
        self._open_or_raise()
        if self._voltage_mv is not None or self.options is None:
            return
        self._call(self.backend.set_voltage, self.options.voltage_mv)
        self._voltage_mv = self.options.voltage_mv

    def _claim_device(self) -> None:
        port = self._resolved_port()
        if not port:
            return
        key = _device_key(port)
        with _DEVICE_LOCK:
            owner = _DEVICE_OWNERS.get(key)
            if owner is not None and owner != self.testbed_id:
                self.backend.close()
                self._open = False
                raise Ppk2Busy(
                    f'PPK2 on {port} is already held by testbed "{owner}"'
                )
            _DEVICE_OWNERS[key] = self.testbed_id
        self._claimed_port = port

    def _release_device(self) -> None:
        port = self._claimed_port
        if not port:
            return
        key = _device_key(port)
        with _DEVICE_LOCK:
            if _DEVICE_OWNERS.get(key) == self.testbed_id:
                del _DEVICE_OWNERS[key]
        self._claimed_port = None

    def _check_declared_port_owner(self) -> None:
        """Refuse a busy PPK2 before opening it.

        With an explicit port the conflict is knowable up front, and letting
        the open fail would turn a ``busy`` answer into a 15 s appearance wait
        followed by ``unavailable``.
        """
        if self.options is None:
            return
        port = self.options.port.strip()
        if port.lower() == "auto":
            return
        with _DEVICE_LOCK:
            owner = _DEVICE_OWNERS.get(_device_key(port))
        if owner is not None and owner != self.testbed_id:
            raise Ppk2Busy(
                f'PPK2 on {port} is already held by testbed "{owner}"'
            )

    def _owner_of_an_enumerated_port(self):
        """``(owner, port)`` when this failed open tried a port another testbed owns.

        The bus may list an occupied PPK2, but that only explains this failure
        when the occupied port was one this attempt probed. Otherwise a board
        holding COM7 would turn a missing explicit COM9 into a ``busy`` answer.
        """
        try:
            attempted = self.backend.attempted_ports()
        except Exception:
            return None
        candidates = {_device_key(port) for port in attempted if port}
        if not candidates:
            return None
        try:
            ports = self.backend.capabilities().get("ports") or []
        except Exception:
            return None
        with _DEVICE_LOCK:
            for entry in ports:
                if not isinstance(entry, dict):
                    continue
                port = entry.get("port")
                if not port or _device_key(port) not in candidates:
                    continue
                owner = _DEVICE_OWNERS.get(_device_key(port))
                if owner is not None and owner != self.testbed_id:
                    return owner, port
        return None

    def _invalidate(self) -> None:
        """Forget a failed link so the next command reopens it.

        A write or read failure means the handle is dead -- the PPK2 was
        unplugged, or it reset and re-enumerated. Keeping ``_open`` true would
        make every later claim fail on the same dead handle until the agent
        restarts, which on a PPK2-powered bench means no run can power its
        board.
        """
        try:
            self.backend.close()
        except Exception:
            pass
        self._open = False
        self._powered = False
        self._voltage_mv = None
        self._release_device()

    def _resolved_port(self) -> Optional[str]:
        try:
            port = self.backend.capabilities().get("port")
        except Exception:
            return None
        return str(port) if port else None

    def _ensure_idle_locked(self, action: str) -> None:
        """Refuse a command that would fight an armed capture. Caller holds
        ``_lock``."""
        if self._active_token is not None:
            raise Ppk2Busy(
                f"{action} is refused while a capture is armed; stop it first"
            )

    def _begin_stop_locked(self, measurement: Ppk2Measurement) -> None:
        """Move one capture to ``stopping`` and start its decoder. Caller holds
        ``_lock``; the worker must not need the lock until it finishes.

        ``_active_token`` stays set until the decoder finishes: a new capture
        must not start while the previous one is still being decoded on the
        same device.
        """
        measurement.limit_cancel.set()
        measurement.state = "stopping"
        worker = threading.Thread(
            target=self._finish_capture,
            args=(measurement,),
            name=f"ppk2-decode-{measurement.token[:8]}",
            daemon=True,
        )
        worker.start()

    def _stop_all_and_wait(self) -> bool:
        """Stop every live capture and wait for their decoders, without holding
        the state lock: ``_finish_capture`` needs it to publish its result.

        Returns whether every capture reached a terminal state before the
        deadline.
        """
        with self._lock:
            running = [
                measurement
                for measurement in self._measurements.values()
                if measurement.state in ("running", "stopping")
            ]
            for measurement in running:
                if measurement.state == "running":
                    self._begin_stop_locked(measurement)
        deadline = time.monotonic() + STOP_TIMEOUT_S
        settled = True
        for measurement in running:
            remaining = max(0.0, deadline - time.monotonic())
            if not measurement.done.wait(remaining):
                settled = False
        return settled

    def _settle_locked(self, measurement: Ppk2Measurement) -> None:
        """Clear the active marker and forget a hidden token. Caller holds
        ``_lock``."""
        if self._active_token == measurement.token:
            self._active_token = None
        if measurement.token in self._hidden_tokens:
            # The release that hid this token is waiting to retry; the slot
            # stays forgotten so the route side keeps answering 404.
            self._hidden_tokens.discard(measurement.token)
            self._measurements.pop(measurement.token, None)

    def _finish_capture(self, measurement: Ppk2Measurement) -> None:
        try:
            try:
                capture = self.backend.stop_capture()
            except Ppk2Unavailable:
                self._invalidate()
                raise
            except Ppk2CaptureFailed as exc:
                # A failure that cost the link closes the handle here, before
                # the error is published, so the next command reopens it.
                if exc.link_lost:
                    self._invalidate()
                raise
            if measurement.watchdog_error is not None:
                raise measurement.watchdog_error
            summary = summarize(
                capture,
                name=measurement.name,
                voltage_mv=measurement.voltage_mv,
            )
            measurement.finished_at = _now()
            artifacts = self._write_artifacts(measurement, capture, summary)
            with self._lock:
                measurement.capture_meta = dict(capture.meta)
                measurement.summary = summary
                measurement.artifacts = artifacts
                measurement.state = "done"
                self._settle_locked(measurement)
        except Ppk2Error as exc:
            with self._lock:
                measurement.error = exc
                measurement.state = "failed"
                measurement.finished_at = _now()
                self._settle_locked(measurement)
        except Exception as exc:  # noqa: BLE001 - a failed capture is an answer
            with self._lock:
                measurement.error = Ppk2CaptureFailed(
                    f"decoding the capture failed: {exc}"
                )
                measurement.state = "failed"
                measurement.finished_at = _now()
                self._settle_locked(measurement)
        finally:
            measurement.done.set()

    def _auto_stop(self, token: str) -> None:
        """Stop a fixed-duration capture; a token closed or already failed in
        the meantime is in the state the timer asked for."""
        try:
            self.stop_capture(token)
        except Ppk2Error:
            # The timer only stops sampling; the outcome belongs to wait().
            pass

    def _limit_watch(self, measurement: Ppk2Measurement) -> None:
        """Stop ``measurement`` ``limit_s`` after its first sample arrives.

        The window is anchored to the backend's first sample, not to the START
        command: the first write after power-on can take a few hundred
        milliseconds before the device streams, and counting that as sampling
        time would shorten every short capture. A device that never streams
        fails the capture instead of leaving it armed forever.
        """
        cancel = measurement.limit_cancel
        deadline = time.monotonic() + FIRST_SAMPLE_TIMEOUT_S
        first_at: Optional[float] = None
        while not cancel.is_set():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                self._expire_unsampled(measurement)
                return
            try:
                first_at = self.backend.wait_for_sampling(
                    min(WAIT_SLICE_S, remaining)
                )
            except Ppk2Error:
                # A backend that cannot answer yet is still worth waiting on;
                # if the link is really gone, the stop below reports it.
                first_at = None
                if _wait_for_cancel(cancel, min(WAIT_SLICE_S, remaining)):
                    return
            if first_at is not None:
                break
        if first_at is None:
            return
        remaining = float(measurement.limit_s or 0.0) - (
            time.monotonic() - first_at
        )
        if remaining > 0 and _wait_for_cancel(cancel, remaining):
            return
        if not cancel.is_set():
            self._auto_stop(measurement.token)

    def _expire_unsampled(self, measurement: Ppk2Measurement) -> None:
        """Fail a capture whose device never produced a first sample.

        The decode thread raises ``watchdog_error`` once the backend is
        stopped, so the failure and the artifact state take the same path as
        every other failed capture.
        """
        with self._lock:
            if measurement.state != "running":
                return
            measurement.watchdog_error = Ppk2CaptureFailed(
                f"the PPK2 produced no samples within "
                f"{FIRST_SAMPLE_TIMEOUT_S:g} s of starting the capture",
                details={"first_sample_timeout_s": FIRST_SAMPLE_TIMEOUT_S},
            )
            self._begin_stop_locked(measurement)

    def _terminal_locked(self, measurement: Ppk2Measurement) -> Dict[str, Any]:
        if measurement.state == "failed":
            assert measurement.error is not None
            raise measurement.error
        return {
            "state": measurement.state,
            "summary": measurement.summary,
            "artifacts": measurement.artifacts,
        }

    def _measurement_locked(self, token: str) -> Ppk2Measurement:
        key = str(token)
        measurement = (
            None
            if key in self._hidden_tokens
            else self._measurements.get(key)
        )
        if measurement is None:
            # A capture token is a capability, so it stays out of the message
            # the server logs and returns.
            raise Ppk2TokenNotFound(
                "no capture session matches this token (it was closed or "
                "released)"
            )
        return measurement

    def _write_artifacts(
        self,
        measurement: Ppk2Measurement,
        capture: Capture,
        summary: Dict[str, Any],
    ) -> Dict[str, Dict[str, Any]]:
        directory = os.path.join(
            self._root,
            "ppk2",
            _testbed_dir_name(self.testbed_id),
            measurement.token,
        )
        # A redirect anywhere on the way would put the capture outside the
        # artifact root, where the retention cleanup cannot see it and the
        # caller did not ask for it. Refusing is a failed capture, not a
        # crash: the samples are gone either way.
        redirect = _redirected_chain(
            self._chain_base,
            self._chain_prefix
            + ("ppk2", _testbed_dir_name(self.testbed_id), measurement.token),
        )
        if redirect is not None:
            raise Ppk2CaptureFailed(
                f"artifact path {redirect} is a symbolic link or reparse "
                "point; refusing to write outside the artifact root"
            )
        import numpy as np

        # The root is private (mode 0o700) because it holds one lab machine's
        # captures; ``makedirs`` applies the mode to the leaf only, so the root
        # is created on its own before the per-capture directory.
        os.makedirs(self._root, mode=0o700, exist_ok=True)
        os.makedirs(directory, mode=0o700, exist_ok=True)
        measurement.directory = directory
        artifacts: Dict[str, Dict[str, Any]] = {}
        if measurement.retain_samples:
            path = os.path.join(directory, "raw.f32")
            samples = np.asarray(capture.samples, dtype="<f4")
            samples.tofile(path)
            measurement.artifact_paths["raw"] = path
            artifacts["raw"] = {
                "name": "raw",
                "size": int(samples.size * SAMPLE_BYTES),
                "dtype": "float32",
                "order": "little",
            }
            if capture.logic is not None:
                logic_path = os.path.join(directory, "logic.u8")
                logic = np.asarray(capture.logic, dtype=np.uint8)
                logic.tofile(logic_path)
                measurement.artifact_paths["logic"] = logic_path
                artifacts["logic"] = {
                    "name": "logic",
                    "size": int(logic.size),
                    "dtype": "uint8",
                    "order": "irrelevant",
                    "channels": DIGITAL_CHANNELS,
                }
        meta = {
            "token": measurement.token,
            "name": measurement.name,
            "testbed_id": self.testbed_id,
            "voltage_mv": measurement.voltage_mv,
            "sample_rate_hz": capture.sample_rate_hz,
            "elapsed_s": capture.elapsed_s,
            "started_at": measurement.started_at,
            "finished_at": measurement.finished_at,
            "backend": getattr(self.backend, "name", "unknown"),
            "summary": summary,
            "capture": dict(capture.meta),
            "logic": (
                {"channels": DIGITAL_CHANNELS}
                if capture.logic is not None
                else {"channels": 0}
            ),
        }
        with open(os.path.join(directory, "meta.json"), "w", encoding="utf-8") as handle:
            json.dump(meta, handle, indent=2, sort_keys=True)
        return artifacts

    def _cleanup_artifacts(self) -> None:
        """Remove this testbed's expired capture directories.

        Maintenance only: a failure to scan or delete is logged and never
        becomes an allocation or release error. Directories of tokens still
        held by this service are skipped, so a running capture cannot lose its
        artifacts. Every path is resolved before use and must stay inside the
        PPK2 root, so a stray entry cannot lead the cleanup elsewhere.
        """
        try:
            self._cleanup_artifacts_impl()
        except Exception:  # noqa: BLE001 - maintenance must not break release
            logger.warning(
                'testbed "%s": cleaning PPK2 artifacts failed',
                self.testbed_id,
                exc_info=True,
            )

    def _cleanup_artifacts_impl(self) -> None:
        days = self.options.retention_days if self.options is not None else 0
        if days <= 0:
            return
        ppk2_path = os.path.join(self._root, "ppk2")
        # Deleting through a redirect would remove a directory outside the
        # artifact root, so a redirected chain is left alone and reported. The
        # realpath check below still guards the entries themselves.
        redirect = _redirected_chain(
            self._chain_base,
            self._chain_prefix
            + ("ppk2", _testbed_dir_name(self.testbed_id)),
        )
        if redirect is not None:
            logger.warning(
                'testbed "%s": skipping PPK2 artifact cleanup: %s is a '
                "symbolic link or reparse point",
                self.testbed_id,
                redirect,
            )
            return
        ppk2_root = os.path.realpath(ppk2_path)
        root = os.path.realpath(
            os.path.join(ppk2_root, _testbed_dir_name(self.testbed_id))
        )
        if not _is_within(ppk2_root, root) or not os.path.isdir(root):
            return
        with self._lock:
            active = {measurement.token for measurement in self._measurements.values()}
        cutoff = time.time() - days * 86400
        try:
            with os.scandir(root) as scan:
                entries = list(scan)
        except OSError:
            logger.warning(
                'testbed "%s": scanning PPK2 artifacts in %s failed',
                self.testbed_id,
                root,
                exc_info=True,
            )
            return
        for entry in entries:
            try:
                if entry.name in active:
                    continue
                if not entry.is_dir(follow_symlinks=False):
                    continue
                path = os.path.realpath(entry.path)
                if not _is_within(ppk2_root, path):
                    logger.warning(
                        'testbed "%s": skipping PPK2 artifact path outside %s: %s',
                        self.testbed_id,
                        ppk2_root,
                        entry.path,
                    )
                    continue
                if entry.stat(follow_symlinks=False).st_mtime < cutoff:
                    shutil.rmtree(path)
            except OSError:
                logger.warning(
                    'testbed "%s": removing PPK2 artifact %s failed',
                    self.testbed_id,
                    entry.path,
                    exc_info=True,
                )
            except Exception:  # noqa: BLE001 - one bad entry, not the cleanup
                logger.warning(
                    'testbed "%s": cleaning PPK2 artifact %s failed',
                    self.testbed_id,
                    entry.path,
                    exc_info=True,
                )

    def _call(self, function, *args):
        """Run one backend command, translating its exception family.

        A backend adapter may raise its own errors for device faults; they are
        all reported as unavailable, because the caller asked the agent, not
        the device library. An unavailable link is closed here, so the next
        command goes through discovery again instead of reusing a dead handle.
        """
        try:
            return function(*args)
        except Ppk2WriteFailed:
            # A timed-out or short write does not prove the port is gone:
            # keep the handle open so the next command can retry on it.
            raise
        except Ppk2Unavailable:
            self._invalidate()
            raise
        except Ppk2Error:
            raise
        except Exception as exc:  # noqa: BLE001 - device faults are unavailable
            self._invalidate()
            raise Ppk2Unavailable(str(exc)) from exc


def summarize(
    capture: Capture,
    *,
    name: str,
    voltage_mv: int,
) -> Dict[str, Any]:
    """Every number a suite asserts on, from one float32 series."""
    elapsed = max(0.0, float(capture.elapsed_s))
    expected = int(round(elapsed * capture.sample_rate_hz))
    try:
        core = summarize_samples_core(
            capture.samples,
            capture.sample_rate_hz,
            voltage_mv=int(voltage_mv),
            elapsed_s=elapsed,
            check_ratio=True,
            percentiles=(50, 99),
        )
    except ValueError as exc:
        msg = str(exc)
        if "zero samples" in msg:
            raise Ppk2CaptureFailed(
                "the PPK2 returned no samples",
                details={"samples": 0, "expected_samples": expected},
            ) from exc
        if "ratio mismatch" in msg:
            count = int(getattr(capture.samples, "size", len(capture.samples)))
            raise Ppk2CaptureFailed(
                f"the PPK2 returned {count} samples in {elapsed:.2f} s, expected "
                f"about {expected}: samples were dropped or duplicated",
                details={
                    "samples": count,
                    "expected_samples": expected,
                    "elapsed_s": elapsed,
                },
            ) from exc
        if "non-finite" in msg:
            count = int(getattr(capture.samples, "size", len(capture.samples)))
            raise Ppk2CaptureFailed(
                "the decoded samples are not finite; the calibration reported by "
                "the device is unusable",
                details={"samples": count},
            ) from exc
        raise Ppk2CaptureFailed(msg) from exc

    pct = core["percentiles"]
    dropped = capture.dropped
    return {
        "name": name,
        "voltage_mv": int(voltage_mv),
        "sample_rate_hz": int(capture.sample_rate_hz),
        "samples": core["samples"],
        "expected_samples": expected,
        "elapsed_s": core["elapsed_s"],
        "duration_s": core["duration_s"],
        # Tri-state: False/True from the device's frame counter, None when the
        # firmware carries none. A backend value of numpy type is normalised
        # so the JSON layer sees a plain bool or null.
        "dropped": None if dropped is None else bool(dropped),
        "mean_ua": core["mean_ua"],
        "min_ua": core["min_ua"],
        "max_ua": core["max_ua"],
        "p50_ua": pct[50.0],
        "p99_ua": pct[99.0],
        "rms_ua": core["rms_ua"],
        "charge_uah": core["charge_uah"],
        "energy_uwh": core["energy_uwh"],
    }


# -- construction ------------------------------------------------------------


def _build_backend(options: Ppk2Options):
    if options.backend == "null":
        return UnsupportedPpk2("backend is null")
    missing: List[str] = []
    try:
        import serial  # noqa: F401 - probe once, before any port is opened
    except ImportError as exc:
        missing.append(f"pyserial is not installed: {exc}")
    try:
        import numpy  # noqa: F401 - the decoder needs it before anything opens
    except ImportError as exc:
        missing.append(f"numpy is not installed: {exc}")
    if missing:
        return UnsupportedPpk2("; ".join(missing))
    from .backend import SerialPpk2Backend

    return SerialPpk2Backend(options)


def create_service(testbed, *, backend=None, artifact_dir: Optional[str] = None):
    """Build the service for one testbed from its binding entry.

    A testbed that does not declare ``ppk2`` still gets a service, so its routes
    answer a protocol error rather than a missing attribute.
    """
    connection = ppk2_connection(testbed)
    if connection is None:
        return Ppk2Service(
            UnsupportedPpk2("this testbed does not wire fixture ppk2"),
            None,
            testbed_id=testbed.id,
            artifact_dir=artifact_dir,
        )
    where = f'testbed "{testbed.id}" fixture "{PPK2_FIXTURE}"'
    options = parse_ppk2_options(connection.options.get("ppk2"), where=where)
    return Ppk2Service(
        backend or _build_backend(options),
        options,
        testbed_id=testbed.id,
        artifact_dir=artifact_dir,
    )


def _finite(value: Any, key: str) -> float:
    """A finite JSON number, rejecting bools, strings and NaN/Infinity."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise Ppk2BadRequest(f"{key} must be a finite number")
    try:
        number = float(value)
    except (OverflowError, TypeError, ValueError) as exc:
        raise Ppk2BadRequest(f"{key} must be a finite number") from exc
    if not math.isfinite(number):
        raise Ppk2BadRequest(f"{key} must be a finite number")
    return number


def _strict_int(value: Any, key: str) -> int:
    """An integer, rejecting bools and floats that would be truncated."""
    if isinstance(value, bool) or not isinstance(value, int):
        raise Ppk2BadRequest(f"{key} must be an integer")
    return value


__all__ = [
    "Ppk2Measurement",
    "Ppk2Service",
    "create_service",
    "summarize",
]
