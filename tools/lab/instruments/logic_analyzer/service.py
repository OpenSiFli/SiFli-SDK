# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""The per-testbed facade the logic-analyzer routes talk to.

One :class:`LogicAnalyzerService` exists per testbed. It owns the backend, the
token sessions, their directories and the artifact reads; the backend owns
sigrok-cli and the device. Every state transition (armed -> done, timed out,
stopped, failed) happens here, so the HTTP contract does not depend on how a
capture was produced.
"""

from __future__ import annotations

import json
import os
import re
import secrets
import shutil
import tempfile
import threading
import time
from dataclasses import dataclass
from dataclasses import field
from datetime import datetime
from datetime import timezone
from typing import Any
from typing import Dict
from typing import Optional
from typing import Tuple

from .base import ArmRequest
from .base import LA_FIXTURE
from .base import LaOptions
from .base import LogicAnalyzerBackend
from .base import MAX_ANNOTATIONS
from .base import expected_samples
from .base import la_connection
from .base import parse_arm_request
from .base import parse_decoder_stack
from .base import parse_la_options
from .errors import LogicAnalyzerBadRequest
from .errors import LogicAnalyzerBusy
from .errors import LogicAnalyzerCapability
from .errors import LogicAnalyzerCaptureFailed
from .errors import LogicAnalyzerError
from .errors import LogicAnalyzerTimeout
from .errors import LogicAnalyzerTokenNotFound
from .errors import LogicAnalyzerTooLarge
from .errors import LogicAnalyzerUnavailable
from .errors import LogicAnalyzerUnsupported
from .null import UnsupportedLogicAnalyzer

#: One artifact read. A 48 MHz 0.12 s capture is about 2 MB of VCD.
DEFAULT_CHUNK_BYTES = 4 * 1024 * 1024
MAX_CHUNK_BYTES = 64 * 1024 * 1024
DEFAULT_WAIT_TIMEOUT = 5.0
MAX_WAIT_TIMEOUT = 300.0
POLL_INTERVAL = 0.02

_SAFE_NAME = re.compile(r"[^A-Za-z0-9_.-]+")


def _now() -> str:
    return datetime.now(timezone.utc).isoformat()


@dataclass
class CaptureSession:
    """One armed capture, from ``arm`` to ``close``."""

    token: str
    request: ArmRequest
    directory: str
    handle: Any
    started_at: str
    state: str = "running"  # running | done | timed_out | stopped | failed
    summary: Optional[Dict[str, Any]] = None
    artifacts: Dict[str, Dict[str, Any]] = field(default_factory=dict)
    annotations: Dict[str, Any] = field(default_factory=dict)
    #: Non-fatal product errors (a derive or decode that did not complete).
    #: They travel with the result so a suite can tell "no artifacts because
    #: the capture was stopped" from "no artifacts because nothing was wired".
    details: Dict[str, Any] = field(default_factory=dict)
    error: Optional[LogicAnalyzerError] = None
    finished_at: Optional[str] = None
    lock: threading.Lock = field(default_factory=threading.Lock)


class LogicAnalyzerService:
    """Everything the analyzer routes of one testbed may do."""

    def __init__(
        self,
        backend: LogicAnalyzerBackend,
        options: Optional[LaOptions],
        *,
        testbed_id: str = "",
        artifact_dir: Optional[str] = None,
    ) -> None:
        self.backend = backend
        self.options = options
        self.testbed_id = testbed_id
        self._lock = threading.Lock()
        self._sessions: Dict[str, CaptureSession] = {}
        self._root = artifact_dir or os.path.join(
            tempfile.gettempdir(), "sifli-lab"
        )
        self._cleanup_artifacts()

    # -- capabilities --------------------------------------------------------

    def capabilities(self) -> Dict[str, Any]:
        with self._lock:
            has_running = any(
                session.state == "running"
                for session in self._sessions.values()
            )
        cached = None
        if has_running:
            cached_fn = getattr(self.backend, "cached_capabilities", None)
            if callable(cached_fn):
                cached = cached_fn()
        payload = dict(cached if cached is not None else self.backend.capabilities())
        payload.setdefault("supported", bool(self.backend.supported))
        payload.setdefault("reason", None)
        if self.options is not None:
            payload["retention_days"] = self.options.retention_days
            # The binding's channel -> signal-name map. A capture that is
            # exported for a human to read should label CH0 as the signal it
            # actually probed, and only the binding knows that.
            payload["wiring"] = dict(self.options.channels)
        return payload

    # -- capture -------------------------------------------------------------

    def arm(self, body: Any) -> Dict[str, Any]:
        if self.options is None:
            raise LogicAnalyzerUnsupported(
                "this testbed does not wire fixture logic_analyzer"
            )
        if not self.backend.supported:
            capabilities = self.capabilities()
            raise LogicAnalyzerUnsupported(
                capabilities.get("reason") or "the analyzer is not supported"
            )
        capabilities = self.capabilities()
        if not capabilities.get("supported"):
            raise LogicAnalyzerUnavailable(
                capabilities.get("reason") or "the analyzer is unavailable"
            )
        if capabilities.get("kingstvis_running") and not self.options.allow_kingstvis:
            raise LogicAnalyzerBusy(
                "KingstVIS is running; close it or set allow_kingstvis"
            )
        request = parse_arm_request(body, self.options, capabilities)
        expected = expected_samples(request)

        known_channels = capabilities.get("channels") or []
        if known_channels:
            missing = [
                channel
                for channel in request.channels
                if channel not in known_channels
            ]
            if missing:
                raise LogicAnalyzerCapability(
                    f"channel(s) {', '.join(missing)} are not on this device "
                    f"(it offers: {', '.join(known_channels)})"
                )
        modes = set(capabilities.get("trigger_modes") or ())
        for channel, mode in request.trigger.items():
            needed = "edge" if mode in ("rising", "falling") else "level"
            if modes and needed not in modes:
                raise LogicAnalyzerCapability(
                    f"trigger {channel}={mode} needs {needed} support"
                )

        with self._lock:
            active = [
                session
                for session in self._sessions.values()
                if session.state == "running"
            ]
            if active:
                raise LogicAnalyzerBusy(
                    "a capture is already armed; stop or close it first"
                )
            token = secrets.token_urlsafe(16)
            directory = os.path.join(
                self._root,
                "la",
                _SAFE_NAME.sub("_", self.testbed_id) or "testbed",
                token,
            )
            os.makedirs(directory, exist_ok=True)
            try:
                handle = self.backend.start(request, directory)
            except Exception:
                shutil.rmtree(directory, ignore_errors=True)
                raise
            session = CaptureSession(
                token=token,
                request=request,
                directory=directory,
                handle=handle,
                started_at=_now(),
            )
            self._sessions[token] = session
            return {
                "token": token,
                "expected_samples": expected,
                "samplerate": request.samplerate,
            }

    def wait(self, token: str, timeout: float = DEFAULT_WAIT_TIMEOUT) -> Dict[str, Any]:
        session = self._session(token)
        timeout = _clamp(timeout, DEFAULT_WAIT_TIMEOUT, 0.0, MAX_WAIT_TIMEOUT)
        with session.lock:
            if session.state != "running":
                return self._result_locked(session)
        deadline = time.monotonic() + timeout
        while True:
            with session.lock:
                if session.state != "running":
                    return self._result_locked(session)
                code = self.backend.poll(session.handle)
                if code is not None:
                    self._finish_locked(
                        session, "done" if code == 0 else "failed", code
                    )
                    return self._result_locked(session)
            if time.monotonic() >= deadline:
                self._stop_and_finish(session, "timed_out")
                raise LogicAnalyzerTimeout(
                    f"capture did not finish within {timeout:g}s",
                    details=self._result(session),
                )
            time.sleep(POLL_INTERVAL)

    def stop(self, token: str) -> Dict[str, Any]:
        session = self._session(token)
        self._stop_and_finish(session, "stopped")
        return self._result(session)

    def decode(self, token: str, stack: Any) -> Dict[str, Any]:
        session = self._session(token)
        decoders = parse_decoder_stack(stack, "stack")
        if not decoders:
            raise LogicAnalyzerBadRequest(
                '"stack" must name at least one decoder'
            )
        with session.lock:
            if session.state == "running":
                raise LogicAnalyzerBusy(
                    "the capture is still running; wait for it first"
                )
            try:
                decoded = self.backend.decode(session.handle, decoders)
            except LogicAnalyzerError:
                raise
            except Exception as exc:  # noqa: BLE001 - the decoder stack failed
                from .errors import LogicAnalyzerDecoderError

                raise LogicAnalyzerDecoderError(str(exc)) from exc
            self._merge_decoded(session, decoded)
            self._write_meta_safe(session)
            result = self._result_locked(session)
        return {
            "summary": result.get("summary"),
            "artifacts": result.get("artifacts"),
            "annotations": result.get("annotations"),
        }

    def close_capture(self, token: str) -> Dict[str, Any]:
        with self._lock:
            session = self._sessions.pop(token, None)
        if session is None:
            raise LogicAnalyzerTokenNotFound("no capture session with that token")
        self._stop_and_finish(session, "stopped", close_handle=True)
        return {"closed": True}

    def close_all(self) -> None:
        with self._lock:
            sessions = list(self._sessions.values())
            self._sessions.clear()
        for session in sessions:
            self._stop_and_finish(session, "stopped", close_handle=True)
        self._cleanup_artifacts()

    def shutdown(self) -> None:
        self.close_all()

    # -- artifacts -----------------------------------------------------------

    def read_artifact(
        self,
        token: str,
        name: str = "sr",
        offset: int = 0,
        length: Optional[int] = None,
    ) -> Dict[str, Any]:
        session = self._session(token)
        with session.lock:
            if session.state == "running":
                raise LogicAnalyzerBadRequest("capture is still running")
            filename = self._artifact_filename(session, str(name))
        if filename is None:
            raise LogicAnalyzerBadRequest(
                f'capture has no artifact "{name}"'
            )
        if isinstance(offset, bool) or not isinstance(offset, int):
            raise LogicAnalyzerBadRequest("offset must be an integer")
        if offset < 0:
            raise LogicAnalyzerBadRequest("offset must not be negative")
        if length is None:
            length = DEFAULT_CHUNK_BYTES
        if isinstance(length, bool) or not isinstance(length, int):
            raise LogicAnalyzerBadRequest("length must be an integer")
        if length <= 0:
            raise LogicAnalyzerBadRequest("length must be positive")
        if length > MAX_CHUNK_BYTES:
            raise LogicAnalyzerTooLarge(
                f"one artifact read is at most {MAX_CHUNK_BYTES} bytes"
            )
        path = os.path.join(session.directory, os.path.basename(filename))
        try:
            size = os.path.getsize(path)
        except OSError as exc:
            raise LogicAnalyzerCaptureFailed(
                f"artifact {filename} is missing: {exc}"
            ) from exc
        if (size == 0 and offset > 0) or (size > 0 and offset >= size):
            raise LogicAnalyzerBadRequest(
                f"offset {offset} is past the {size}-byte artifact"
            )
        with open(path, "rb") as handle:
            handle.seek(offset)
            data = handle.read(length)
        return {
            "name": str(name),
            "size": size,
            "offset": offset,
            "length": len(data),
            "data": data,
        }

    # -- internals -----------------------------------------------------------

    def _session(self, token: str) -> CaptureSession:
        with self._lock:
            session = self._sessions.get(str(token))
        if session is None:
            raise LogicAnalyzerTokenNotFound("no capture session with that token")
        return session

    @staticmethod
    def _artifact_filename(session: CaptureSession, name: str) -> Optional[str]:
        """Resolve an artifact key, or a filename listed under one.

        The map's values are filenames (`sr: capture.sr`) and the decode
        container maps a decoder id to its file, so both the key and the file
        name address the same bytes.
        """
        entry = session.artifacts.get(name)
        if isinstance(entry, str):
            return entry
        if isinstance(entry, dict):
            candidate = entry.get("file") or entry.get("name")
            if isinstance(candidate, str):
                return candidate
        for value in session.artifacts.values():
            if isinstance(value, str) and value == name:
                return name
            if isinstance(value, dict):
                candidate = value.get(name)
                if isinstance(candidate, str):
                    return candidate
                if any(
                    isinstance(nested, str) and nested == name
                    for nested in value.values()
                ):
                    return name
        return None

    def _stop_and_finish(
        self,
        session: CaptureSession,
        state: str,
        *,
        close_handle: bool = False,
    ) -> None:
        with session.lock:
            try:
                if session.state == "running":
                    try:
                        self.backend.stop(session.handle)
                    except Exception as exc:  # noqa: BLE001
                        session.details["stop_error"] = str(exc)
                    self._finish_locked(session, state)
            finally:
                if close_handle:
                    try:
                        self.backend.close(session.handle)
                    except Exception:
                        pass

    def _finish(
        self,
        session: CaptureSession,
        state: str,
        exit_code: Optional[int] = None,
    ) -> None:
        """Derive artifacts and, when requested, annotations."""
        with session.lock:
            self._finish_locked(session, state, exit_code)

    def _finish_locked(
        self,
        session: CaptureSession,
        state: str,
        exit_code: Optional[int] = None,
    ) -> None:
        if session.state != "running":
            return
        final_state = state
        session.finished_at = _now()
        try:
            derived = self.backend.derive(session.handle)
            session.summary = derived.get("summary")
            session.artifacts = dict(derived.get("artifacts") or {})
            if session.request.decode:
                try:
                    decoded = self.backend.decode(
                        session.handle, session.request.decode
                    )
                    self._merge_decoded(session, decoded)
                except Exception as exc:  # noqa: BLE001
                    session.details["decode_error"] = str(exc)
            if final_state == "failed" and session.error is None:
                # The process exited nonzero. It is a failed capture even
                # when the partial products could still be derived; the
                # derived summary travels in the error's details.
                reason = (
                    "the capture process exited with "
                    f"{exit_code if exit_code is not None else 'an error'}"
                )
                session.error = LogicAnalyzerCaptureFailed(
                    reason,
                    details={
                        "summary": session.summary,
                        "artifacts": session.artifacts,
                        "annotations": session.annotations,
                    },
                )
        except Exception as exc:  # noqa: BLE001 - a failed capture is an answer
            if final_state in ("timed_out", "stopped"):
                # The capture was ended on purpose; the suite asked for it
                # to stop. Keep that state and report the missing products
                # instead of turning the answer into a capture failure.
                session.details["derive_error"] = str(exc)
            else:
                final_state = "failed"
                session.error = LogicAnalyzerCaptureFailed(str(exc))
        # Publish the terminal state only after derived products are in place,
        # so readers never observe a finished session with empty artifacts.
        session.state = final_state
        self._write_meta_safe(session)

    def _merge_decoded(self, session: CaptureSession, decoded: Any) -> None:
        if not isinstance(decoded, dict):
            return
        annotations = decoded.get("annotations") or {}
        if isinstance(annotations, dict):
            trimmed = {}
            for decoder, payload in annotations.items():
                if not isinstance(payload, dict):
                    continue
                items = list(payload.get("items") or [])[:MAX_ANNOTATIONS]
                trimmed[str(decoder)] = {
                    "total": int(payload.get("total", len(items))),
                    "items": items,
                }
            session.annotations.update(trimmed)
        artifacts = decoded.get("artifacts") or {}
        if isinstance(artifacts, dict):
            for name, entry in artifacts.items():
                key = str(name)
                if isinstance(entry, dict) and isinstance(
                    session.artifacts.get(key), dict
                ):
                    session.artifacts[key] = {
                        **session.artifacts[key],
                        **entry,
                    }
                elif isinstance(entry, dict):
                    session.artifacts[key] = dict(entry)
                elif isinstance(entry, str):
                    session.artifacts[key] = entry

    def _result(self, session: CaptureSession) -> Dict[str, Any]:
        with session.lock:
            return self._result_locked(session)

    def _result_locked(self, session: CaptureSession) -> Dict[str, Any]:
        if session.state == "failed" and session.error is not None:
            raise session.error
        return {
            "state": session.state,
            "summary": session.summary,
            "artifacts": session.artifacts,
            "annotations": session.annotations,
            "details": session.details,
        }

    def _write_meta_safe(self, session: CaptureSession) -> None:
        try:
            self._write_meta(session)
        except OSError as exc:
            session.details["meta_error"] = str(exc)

    def _write_meta(self, session: CaptureSession) -> None:
        meta = {
            "token": session.token,
            "testbed_id": self.testbed_id,
            "state": session.state,
            "started_at": session.started_at,
            "finished_at": session.finished_at,
            "request": {
                "channels": list(session.request.channels),
                "samplerate": session.request.samplerate,
                "time_s": session.request.time_s,
                "samples": session.request.samples,
                "trigger": dict(session.request.trigger),
                "decode": [decoder.id for decoder in session.request.decode],
            },
            "summary": session.summary,
            "artifacts": session.artifacts,
            "details": session.details,
        }
        path = os.path.join(session.directory, "meta.json")
        with open(path, "w", encoding="utf-8") as handle:
            json.dump(meta, handle, indent=2, sort_keys=True)

    def _cleanup_artifacts(self) -> None:
        days = self.options.retention_days if self.options is not None else 0
        if days <= 0:
            return
        root = os.path.join(
            self._root,
            "la",
            _SAFE_NAME.sub("_", self.testbed_id) or "testbed",
        )
        if not os.path.isdir(root):
            return
        cutoff = time.time() - days * 86400
        for entry in os.scandir(root):
            try:
                if entry.is_dir() and entry.stat().st_mtime < cutoff:
                    shutil.rmtree(entry.path, ignore_errors=True)
            except OSError:
                continue


def _clamp(value: Any, default: float, low: float, high: float) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError):
        return default
    return max(low, min(high, number))


# -- construction ------------------------------------------------------------


def _build_backend(options: LaOptions):
    try:
        from .sigrok import SigrokBackend
    except ImportError as exc:
        return UnsupportedLogicAnalyzer(f"sigrok support is unavailable: {exc}")
    return SigrokBackend(options)


def create_service(
    testbed, *, backend=None, artifact_dir: Optional[str] = None
) -> LogicAnalyzerService:
    """Build the service for one testbed from its binding entry."""
    connection = la_connection(testbed)
    if connection is None:
        return LogicAnalyzerService(
            UnsupportedLogicAnalyzer("this testbed does not wire logic_analyzer"),
            None,
            testbed_id=testbed.id,
            artifact_dir=artifact_dir,
        )
    where = f'testbed "{testbed.id}" fixture "{LA_FIXTURE}"'
    options = parse_la_options(connection.options.get("la"), where=where)
    return LogicAnalyzerService(
        backend or _build_backend(options),
        options,
        testbed_id=testbed.id,
        artifact_dir=artifact_dir,
    )


__all__ = [
    "CaptureSession",
    "LogicAnalyzerService",
    "create_service",
]
