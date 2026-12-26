# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Logic-analyzer captures for the ``logic_analyzer`` fixture.

The analyzer (and the DUT's wiring to it) lives on the machine the Lab Agent
runs on, so a suite never opens sigrok-cli itself. It arms a capture through
the agent, lets the DUT act, then reads the summary and -- only when it needs
them -- pulls artifacts in bounded chunks. Sampling arrays are never materialised
here: a 0.12 s capture at 48 MHz is 23 MB of VCD, and most tests only assert on
edge counts and decoded annotations.

The wire contract lives in ``docs/design/wip/logic-analyzer-fixture.md``; the
agent-side implementation is ``tools/lab/agent/logic_analyzer/``. Saving a
capture as a file a person can open (Kingst VIS's ``.kvdat``, PulseView's
``.sr``) is :mod:`lab.runner.la_file`, driven by :meth:`Capture.save_kvdat` and
:meth:`Capture.save_srzip`.
"""

from __future__ import annotations

from dataclasses import dataclass
from dataclasses import field
from typing import Any
from typing import Dict
from typing import Iterable
from typing import List
from typing import Mapping
from typing import Optional
from typing import Tuple
from typing import Union

from .agent_client import LabAgentClient
from .agent_client import TRANSPORT_ERROR_CODE
from .errors import LabAgentError
from .errors import SdkTestError

#: One artifact read. The agent caps a request at 64 MiB; a 0.12 s capture at
#: 48 MHz is a couple of megabytes, so this is a few round trips at most.
CHUNK_BYTES = 4 * 1024 * 1024


# -- errors ------------------------------------------------------------------


class LogicAnalyzerError(SdkTestError):
    """Base class for every failure of the ``logic_analyzer`` capability."""


class LogicAnalyzerUnavailable(LogicAnalyzerError):
    """The agent has no sigrok backend, device or firmware, or is too old."""


class LogicAnalyzerTimeout(LogicAnalyzerError, TimeoutError):
    """The capture did not trigger or finish within the budget."""


class LogicAnalyzerNotAllocated(LogicAnalyzerError):
    """The testbed was not allocated to this caller, or did not ask for us."""


class LogicAnalyzerBusy(LogicAnalyzerError):
    """KingstVIS is running, or a capture is already armed."""


class LogicAnalyzerCapability(LogicAnalyzerError):
    """The request asks for a channel, rate or trigger the device lacks."""


class LogicAnalyzerNotFound(LogicAnalyzerError, LookupError):
    """The capture token does not exist (closed, or released with the run)."""


class LogicAnalyzerCaptureError(LogicAnalyzerError):
    """The capture failed, its artifacts are missing, or a decoder was rejected."""


class LogicAnalyzerTooLarge(LogicAnalyzerError):
    """One artifact read is past the agent's per-request limit."""


class LogicAnalyzerBadRequest(LogicAnalyzerError):
    """The request body or a route argument is structurally wrong."""


def translate_error(error: LabAgentError) -> LogicAnalyzerError:
    """Map one agent error onto the exception a suite should see.

    The ``code`` wins over the status wherever the two disagree: ``404`` is
    both "no such route" (an old agent) and "no such token", and ``503`` is
    both "no device" and "the capture failed".
    """
    code = error.code
    status = error.status
    if status is None and code == TRANSPORT_ERROR_CODE:
        return LogicAnalyzerUnavailable(str(error))
    if code == "token_not_found":
        return LogicAnalyzerNotFound(str(error))
    if code in ("not_allocated", "fixture_not_requested"):
        return LogicAnalyzerNotAllocated(str(error))
    if code == "busy":
        return LogicAnalyzerBusy(str(error))
    if code == "capability":
        return LogicAnalyzerCapability(str(error))
    if code == "too_large":
        return LogicAnalyzerTooLarge(str(error))
    if code == "bad_request":
        return LogicAnalyzerBadRequest(str(error))
    if code in ("decoder_error", "capture_failed"):
        return LogicAnalyzerCaptureError(str(error))
    if code == "timeout":
        return LogicAnalyzerTimeout(str(error))
    if code in ("unavailable", "unsupported", "la_unsupported"):
        return LogicAnalyzerUnavailable(str(error))
    if status == 408:
        return LogicAnalyzerTimeout(str(error))
    if status in (501, 503):
        return LogicAnalyzerUnavailable(str(error))
    if status == 409:
        return LogicAnalyzerBusy(str(error))
    if status == 413:
        return LogicAnalyzerTooLarge(str(error))
    if status == 404:
        return (
            LogicAnalyzerNotFound(str(error))
            if code
            else LogicAnalyzerUnavailable(str(error))
        )
    return LogicAnalyzerError(str(error))


# -- data model --------------------------------------------------------------


@dataclass(frozen=True)
class LaDevice:
    """One sigrok device the agent could capture from."""

    driver: str
    conn: Optional[str] = None
    description: Optional[str] = None

    @classmethod
    def from_json(cls, payload: Mapping[str, Any]) -> "LaDevice":
        return cls(
            driver=str(payload.get("driver", "")),
            conn=payload.get("conn"),
            description=payload.get("description"),
        )


@dataclass(frozen=True)
class FirmwareStatus:
    """Where the agent looked for the analyzer's firmware, and what it found."""

    ok: bool = False
    search_paths: Tuple[str, ...] = field(default_factory=tuple)
    files: Tuple[str, ...] = field(default_factory=tuple)

    @classmethod
    def from_json(cls, payload: Any) -> "FirmwareStatus":
        data = payload if isinstance(payload, Mapping) else {}
        return cls(
            ok=bool(data.get("ok", False)),
            search_paths=_strings(data.get("search_paths")),
            files=_strings(data.get("files")),
        )


@dataclass(frozen=True)
class LogicAnalyzerCapabilities:
    """What the agent's logic-analyzer backend can do on this bench."""

    supported: bool
    reason: Optional[str] = None
    driver: Optional[str] = None
    devices: Tuple[LaDevice, ...] = field(default_factory=tuple)
    firmware: FirmwareStatus = field(default_factory=FirmwareStatus)
    channels: Tuple[str, ...] = field(default_factory=tuple)
    max_samplerate: Optional[int] = None
    trigger_modes: Tuple[str, ...] = field(default_factory=tuple)
    kingstvis_running: bool = False
    retention_days: Optional[int] = None
    #: Binding wiring: device channel -> the signal it is probed to. Empty when
    #: the agent predates it or the binding names no channels.
    wiring: Mapping[str, str] = field(default_factory=dict)

    @classmethod
    def from_json(cls, payload: Mapping[str, Any]) -> "LogicAnalyzerCapabilities":
        devices = tuple(
            LaDevice.from_json(entry)
            for entry in _sequence(payload.get("devices"))
            if isinstance(entry, Mapping)
        )
        wiring = payload.get("wiring")
        if not isinstance(wiring, Mapping):
            # An agent of another version may report this differently; every
            # other field here degrades to a default too, and a runner must
            # not fail a capture over a label.
            wiring = {}
        return cls(
            supported=bool(payload.get("supported", False)),
            reason=payload.get("reason"),
            driver=payload.get("driver"),
            devices=devices,
            firmware=FirmwareStatus.from_json(payload.get("firmware")),
            channels=_strings(payload.get("channels")),
            max_samplerate=_optional_int(payload.get("max_samplerate")),
            trigger_modes=_strings(payload.get("trigger_modes")),
            kingstvis_running=bool(payload.get("kingstvis_running", False)),
            retention_days=_optional_int(payload.get("retention_days")),
            wiring={
                str(channel): str(signal)
                for channel, signal in wiring.items()
            },
        )


@dataclass(frozen=True)
class ChannelSummary:
    """Edge count for one captured channel."""

    edges: int = 0

    @classmethod
    def from_json(cls, payload: Any) -> "ChannelSummary":
        data = payload if isinstance(payload, Mapping) else {}
        return cls(edges=_int(data.get("edges")))


@dataclass(frozen=True)
class CaptureSummary:
    """The numbers a suite asserts on, without the samples behind them."""

    samplerate: int = 0
    samples: int = 0
    duration_s: float = 0.0
    trigger_armed: bool = False
    channels: Mapping[str, ChannelSummary] = field(default_factory=dict)

    @classmethod
    def from_json(cls, payload: Any) -> "CaptureSummary":
        data = payload if isinstance(payload, Mapping) else {}
        channels = {
            str(name): ChannelSummary.from_json(entry)
            for name, entry in (data.get("channels") or {}).items()
            if isinstance(entry, Mapping)
        }
        return cls(
            samplerate=_int(data.get("samplerate")),
            samples=_int(data.get("samples")),
            duration_s=_float(data.get("duration_s")),
            trigger_armed=bool(data.get("trigger_armed", False)),
            channels=channels,
        )


@dataclass(frozen=True)
class Annotation:
    """One decoder annotation, with times in seconds from the capture start."""

    start_s: float = 0.0
    end_s: float = 0.0
    text: str = ""

    @classmethod
    def from_json(cls, payload: Mapping[str, Any]) -> "Annotation":
        return cls(
            start_s=_float(payload.get("start_s")),
            end_s=_float(payload.get("end_s")),
            text=str(payload.get("text", "")),
        )


@dataclass(frozen=True)
class CaptureToken:
    """An armed capture, named by the token the agent later addresses."""

    token: str
    expected_samples: int = 0
    samplerate: int = 0

    @classmethod
    def from_json(cls, payload: Mapping[str, Any]) -> "CaptureToken":
        return cls(
            token=str(payload.get("token", "")),
            expected_samples=_int(payload.get("expected_samples")),
            samplerate=_int(payload.get("samplerate")),
        )

    def __str__(self) -> str:
        return self.token


class _Result:
    """Fields shared by a finished capture and a decode answer."""

    def __init__(self, payload: Mapping[str, Any], *, token: str) -> None:
        self.token = token
        summary = payload.get("summary")
        self.summary: Optional[CaptureSummary] = (
            CaptureSummary.from_json(summary) if isinstance(summary, Mapping) else None
        )
        self.artifacts: Mapping[str, Any] = {
            str(name): entry
            for name, entry in (payload.get("artifacts") or {}).items()
        }
        self._annotations: Mapping[str, Any] = {
            str(name): dict(entry)
            for name, entry in (payload.get("annotations") or {}).items()
            if isinstance(entry, Mapping)
        }
        #: Non-fatal product errors the agent reported, e.g. a derive that
        #: failed after the capture was stopped on purpose.
        self.details: Mapping[str, Any] = dict(payload.get("details") or {})

    # -- summary -------------------------------------------------------------

    def _require_summary(self) -> CaptureSummary:
        if self.summary is None:
            raise LogicAnalyzerError(
                f'capture "{self.token}" has no summary; the agent returned '
                "none, so there are no numbers to read"
            )
        return self.summary

    @property
    def samplerate(self) -> int:
        return self._require_summary().samplerate

    @property
    def samples(self) -> int:
        return self._require_summary().samples

    @property
    def duration_s(self) -> float:
        return self._require_summary().duration_s

    @property
    def trigger_armed(self) -> bool:
        """Whether the request asked for a trigger; not whether one fired.

        sigrok-cli reports the same log and exit status for a trigger that
        matched and one that never could, so "did it fire" is not observable
        here. Assert on the captured data instead.
        """
        return self._require_summary().trigger_armed

    @property
    def channels(self) -> Mapping[str, ChannelSummary]:
        return self._require_summary().channels

    # -- annotations ---------------------------------------------------------

    def annotations(self, decoder: str) -> Tuple[Annotation, ...]:
        """The first annotations ``decoder`` produced, oldest first.

        The agent caps each decoder at 200 items to keep the response small;
        ``total_for`` reports the exact count when the two differ.
        """
        entry = self._annotations.get(str(decoder))
        if not isinstance(entry, Mapping):
            return ()
        items = entry.get("items")
        if not isinstance(items, (list, tuple)):
            return ()
        return tuple(
            Annotation.from_json(item)
            for item in items
            if isinstance(item, Mapping)
        )

    def total_for(self, decoder: str) -> int:
        """How many annotations ``decoder`` produced, including the trimmed ones."""
        entry = self._annotations.get(str(decoder))
        if not isinstance(entry, Mapping):
            return 0
        items = entry.get("items")
        visible = len(items) if isinstance(items, (list, tuple)) else 0
        return _int(entry.get("total"), visible)


class Capture(_Result):
    """One finished capture: its state, summary, annotations and artifacts.

    Artifacts stay on the agent. :meth:`read_artifact` and :meth:`save_artifact`
    fetch one in bounded chunks; nothing here turns the samples into an array.
    """

    def __init__(
        self,
        payload: Mapping[str, Any],
        *,
        token: str,
        analyzer: "LogicAnalyzer",
    ) -> None:
        super().__init__(payload, token=token)
        self._analyzer = analyzer
        self.state = str(payload.get("state", ""))

    def read_artifact(self, name: str = "sr") -> bytes:
        """Return one artifact's exact bytes, fetched in :data:`CHUNK_BYTES` chunks."""
        return self._analyzer._read_artifact(self.token, name)

    def save_artifact(self, name: str, path: str) -> str:
        """Write one artifact to ``path`` and return the path written.

        The bytes are the analyzer's own capture, so a suite that needs the
        samples can hand the VCD or NPZ to another tool unchanged.
        """
        data = self.read_artifact(name)
        with open(path, "wb") as handle:
            handle.write(data)
        return path

    # -- files a human can open ----------------------------------------------

    def to_capture(self) -> "CaptureData":
        """Read the stored ``capture.npz`` into edges and starting levels.

        Needs no numpy: the archive is walked by the standard library, so the
        exporters work on a runner that has neither numpy nor access to the
        analyzer's own machine. ``lab.la_analysis`` is imported here rather than at
        module level because it is a sibling package under ``tools/`` that the
        CLI and the runner put on the path, not a module of ``lab.runner``.
        """
        from lab.la_analysis import LaAnalysisError
        from lab.la_analysis import capture_from_npz

        try:
            return capture_from_npz(self.read_artifact("npz"))
        except LaAnalysisError as exc:
            raise LogicAnalyzerCaptureError(
                f'capture "{self.token}" is not a readable archive: {exc}'
            ) from exc

    def save_kvdat(self, path: str) -> str:
        """Write the capture as a Kingst VIS data file, and return the path.

        Kingst VIS opens ``*.kvdat`` and nothing else -- a VCD or an srzip is
        not in its Open dialog -- so this is how a capture reaches the vendor
        tool.
        """
        from .la_file import save_kvdat

        return save_kvdat(path, self.to_capture(), names=self._wiring())

    def save_srzip(self, path: str) -> str:
        """Write the capture as a sigrok session file, and return the path.

        This is what PulseView opens. The runner writes it from the edges
        rather than having sigrok-cli convert the VCD again.
        """
        from .la_file import save_srzip

        return save_srzip(path, self.to_capture(), names=self._wiring())

    def _wiring(self) -> Mapping[str, str]:
        """The binding's ``CH0: USB_DP`` map, so the file labels the signal."""
        return self._analyzer.wiring()

    def __repr__(self) -> str:  # pragma: no cover - diagnostics only
        return (
            f"Capture(token={self.token!r}, state={self.state!r}, "
            f"samples={self.summary.samples if self.summary else 0})"
        )


class Decoded(_Result):
    """The result of decoding an existing capture with an extra decoder stack."""

    def __repr__(self) -> str:  # pragma: no cover - diagnostics only
        return f"Decoded(token={self.token!r}, decoders={list(self._annotations)!r})"


# -- client ------------------------------------------------------------------


class LogicAnalyzer:
    """The logic-analyzer view of one allocated testbed.

    Session-scoped in practice: the fixture yields one per suite and closes its
    capture tokens when the suite ends. Nothing here allocates hardware -- the
    testbed is already allocated by the time this class is used.
    """

    def __init__(self, client: LabAgentClient, testbed_id: str) -> None:
        self._client = client
        self.testbed_id = testbed_id
        self._tokens: List[str] = []
        self._wiring: Optional[Dict[str, str]] = None

    # -- capabilities --------------------------------------------------------

    def capabilities(self) -> LogicAnalyzerCapabilities:
        payload = self._call(self._client.la_capabilities, self.testbed_id)
        return LogicAnalyzerCapabilities.from_json(payload)

    def wiring(self) -> Mapping[str, str]:
        """The binding's device-channel -> signal-name map.

        Asked once per session and remembered: the binding does not change
        while a run is in progress, and a capability probe costs a device
        enumeration on the agent (about ten seconds cold).
        """
        if self._wiring is None:
            self._wiring = dict(self.capabilities().wiring)
        return self._wiring

    def require_supported(self) -> None:
        capabilities = self.capabilities()
        if not capabilities.supported:
            reason = capabilities.reason or "the agent reported no reason"
            raise LogicAnalyzerUnavailable(
                f"the Lab Agent cannot drive a logic analyzer on this bench: {reason}"
            )

    # -- captures ------------------------------------------------------------

    def capture(
        self,
        *,
        channels: Iterable[str],
        samplerate: int,
        time_s: Optional[float] = None,
        samples: Optional[int] = None,
        trigger: Optional[Mapping[str, str]] = None,
        decode: Optional[Any] = None,
        timeout: float = 5.0,
    ) -> "_CaptureContext":
        """Arm a capture for the block and wait for it when the block ends.

        ``__enter__`` arms, the block lets the DUT act, and the normal exit
        waits for the result. An exception inside the block stops the capture
        and is re-raised unchanged, so a failed assertion never leaves a
        capture process running.
        """
        return _CaptureContext(
            self,
            channels=channels,
            samplerate=samplerate,
            time_s=time_s,
            samples=samples,
            trigger=trigger,
            decode=decode,
            timeout=timeout,
        )

    def arm(
        self,
        *,
        channels: Optional[Iterable[str]] = None,
        samplerate: Optional[int] = None,
        time_s: Optional[float] = None,
        samples: Optional[int] = None,
        trigger: Optional[Mapping[str, str]] = None,
        decode: Optional[Any] = None,
    ) -> CaptureToken:
        """Start a capture in the background and return its token."""
        body: Dict[str, Any] = {}
        if channels is not None:
            body["channels"] = [str(channel) for channel in channels]
        if samplerate is not None:
            body["samplerate"] = int(samplerate)
        if time_s is not None:
            body["time_s"] = float(time_s)
        if samples is not None:
            body["samples"] = int(samples)
        if trigger is not None:
            body["trigger"] = {
                str(channel): str(mode) for channel, mode in dict(trigger).items()
            }
        if decode is not None:
            body["decode"] = _decoder_stack(decode)

        payload = self._call(self._client.la_arm, self.testbed_id, body)
        if not payload.get("token"):
            raise LogicAnalyzerError(f"the Lab Agent armed no capture: {payload!r}")
        token = CaptureToken.from_json(payload)
        self._track(token.token)
        return token

    def wait(
        self,
        token: Union[str, CaptureToken, "Capture"],
        timeout: float = 5.0,
    ) -> Capture:
        """Block until the capture ends, or raise once the budget is spent."""
        token_id = _token_of(token)
        payload = self._call(
            self._client.la_wait, self.testbed_id, token_id, float(timeout)
        )
        self._track(token_id)
        return Capture(payload, token=token_id, analyzer=self)

    def stop(
        self, token: Union[str, CaptureToken, "Capture"]
    ) -> Capture:
        """Stop a running capture and return what it produced so far."""
        token_id = _token_of(token)
        payload = self._call(self._client.la_stop, self.testbed_id, token_id)
        self._track(token_id)
        return Capture(payload, token=token_id, analyzer=self)

    def decode(
        self,
        capture: Union[str, CaptureToken, "Capture"],
        stack: Iterable[Any],
    ) -> Decoded:
        """Run an extra decoder stack over a finished capture."""
        token_id = _token_of(capture)
        payload = self._call(
            self._client.la_decode,
            self.testbed_id,
            token_id,
            _decoder_stack(stack),
        )
        return Decoded(payload, token=token_id)

    def close(self) -> None:
        """Close every capture token this client opened. Idempotent."""
        tokens, self._tokens = self._tokens, []
        first: Optional[LogicAnalyzerError] = None
        for token in tokens:
            try:
                self._call(self._client.la_close, self.testbed_id, token)
            except LogicAnalyzerNotFound:
                continue
            except LogicAnalyzerError as exc:
                first = first or exc
        if first is not None:
            raise first

    # -- internals -----------------------------------------------------------

    def _read_artifact(self, token: str, name: str) -> bytes:
        chunks: List[bytes] = []
        offset = 0
        size: Optional[int] = None
        last_chunk_full = False
        while True:
            try:
                payload = self._artifact_chunk(token, name, offset)
            except LogicAnalyzerBadRequest:
                # Without a declared size the only way to learn the end of an
                # artifact whose length is an exact multiple of the chunk is
                # the agent rejecting an offset equal to it. Any other 400 --
                # a bad name, a mid-artifact failure -- still propagates.
                if size is None and offset > 0 and last_chunk_full:
                    break
                raise
            chunk = payload.get("data")
            if not isinstance(chunk, bytes):
                raise LogicAnalyzerError(
                    f"the Lab Agent returned no bytes for artifact {name!r}"
                )
            size = _optional_int(payload.get("size")) if size is None else size
            chunks.append(chunk)
            offset += len(chunk)
            last_chunk_full = len(chunk) == CHUNK_BYTES
            if size is not None:
                if offset >= size:
                    break
            elif not last_chunk_full:
                # No declared size: a short read is the end.
                break
            if not chunk:
                break
        data = b"".join(chunks)
        if size is not None and len(data) != size:
            raise LogicAnalyzerCaptureError(
                f'artifact {name!r} is {len(data)} bytes, expected {size}; '
                "the agent stopped sending before the end"
            )
        return data

    def _artifact_chunk(self, token: str, name: str, offset: int) -> Mapping[str, Any]:
        return self._call(
            self._client.la_artifact,
            self.testbed_id,
            token,
            name,
            offset,
            CHUNK_BYTES,
        )

    def _track(self, token: str) -> None:
        if token not in self._tokens:
            self._tokens.append(token)

    def _call(self, function, *args):
        try:
            return function(*args)
        except LabAgentError as exc:
            raise translate_error(exc) from exc


class _CaptureContext:
    """Arm on enter, wait on a normal exit, stop on a failing one.

    The finished :class:`Capture` is delegated to only after the block ends;
    reading ``cap.trigger_armed`` before then is a mistake worth naming rather
    than a silent zero.
    """

    def __init__(
        self,
        analyzer: LogicAnalyzer,
        *,
        channels: Iterable[str],
        samplerate: int,
        time_s: Optional[float],
        samples: Optional[int],
        trigger: Optional[Mapping[str, str]],
        decode: Optional[Any],
        timeout: float,
    ) -> None:
        self._analyzer = analyzer
        self._request = {
            "channels": channels,
            "samplerate": samplerate,
            "time_s": time_s,
            "samples": samples,
            "trigger": trigger,
            "decode": decode,
        }
        self._timeout = timeout
        self.token: Optional[str] = None
        self.result: Optional[Capture] = None

    def __enter__(self) -> "_CaptureContext":
        token = self._analyzer.arm(**self._request)
        self.token = token.token
        return self

    def __exit__(self, exc_type, exc, traceback) -> bool:
        failure: Optional[LogicAnalyzerError] = None
        if self.token is not None:
            if exc_type is None:
                try:
                    self.result = self._analyzer.wait(self.token, self._timeout)
                except LogicAnalyzerError as error:
                    failure = error
            else:
                # The block's own exception is the answer; stopping is cleanup,
                # so a stop failure must not replace it.
                try:
                    self._analyzer.stop(self.token)
                except LogicAnalyzerError:
                    pass
        if exc_type is not None:
            return False
        if failure is not None:
            raise failure
        return False

    def __getattr__(self, item: str) -> Any:
        # Only called for attributes this object does not define, so it cannot
        # shadow token/result.
        result = self.__dict__.get("result")
        if result is None:
            raise RuntimeError(
                "the capture has not finished; read its numbers after the "
                "with block"
            )
        return getattr(result, item)


# -- helpers -----------------------------------------------------------------


def _decoder_stack(value: Any) -> List[Dict[str, Any]]:
    """Normalise a decoder stack to the ``[{"id": ...}, ...]`` the agent reads."""
    if isinstance(value, str):
        return [{"id": value}]
    if isinstance(value, Mapping):
        return [dict(value)]
    if not isinstance(value, (list, tuple)):
        raise LogicAnalyzerError(
            "decode must be a decoder id, a mapping, or a list of them"
        )
    stack: List[Dict[str, Any]] = []
    for entry in value:
        if isinstance(entry, str):
            stack.append({"id": entry})
        elif isinstance(entry, Mapping):
            stack.append(dict(entry))
        else:
            raise LogicAnalyzerError(
                "each decode entry must be a decoder id or a mapping"
            )
    return stack


def _token_of(value: Union[str, CaptureToken, Capture, "_CaptureContext"]) -> str:
    if isinstance(value, _CaptureContext):
        if value.token is None:
            raise LogicAnalyzerError(
                "the capture has not been armed; enter the with block before "
                "passing it to wait(), stop() or decode()"
            )
        return value.token
    if isinstance(value, (CaptureToken, Capture)):
        return value.token
    return str(value)


def _int(value: Any, default: int = 0) -> int:
    try:
        return int(value)
    except (TypeError, ValueError):
        return default


def _optional_int(value: Any) -> Optional[int]:
    if value is None:
        return None
    try:
        return int(value)
    except (TypeError, ValueError):
        return None


def _float(value: Any, default: float = 0.0) -> float:
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def _sequence(value: Any) -> Tuple[Any, ...]:
    if isinstance(value, (list, tuple)):
        return tuple(value)
    return ()


def _strings(value: Any) -> Tuple[str, ...]:
    return tuple(str(entry) for entry in _sequence(value))


__all__ = [
    "Annotation",
    "CHUNK_BYTES",
    "Capture",
    "CaptureSummary",
    "CaptureToken",
    "ChannelSummary",
    "Decoded",
    "FirmwareStatus",
    "LaDevice",
    "LogicAnalyzer",
    "LogicAnalyzerBadRequest",
    "LogicAnalyzerBusy",
    "LogicAnalyzerCapabilities",
    "LogicAnalyzerCapability",
    "LogicAnalyzerCaptureError",
    "LogicAnalyzerError",
    "LogicAnalyzerNotAllocated",
    "LogicAnalyzerNotFound",
    "LogicAnalyzerTimeout",
    "LogicAnalyzerTooLarge",
    "LogicAnalyzerUnavailable",
    "translate_error",
]
