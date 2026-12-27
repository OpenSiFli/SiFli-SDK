# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Parsers, analysis, and local/remote backends for ``sdk.py la``.

All hardware and ``lab.instruments.logic_analyzer.analysis``/``lab.runner`` imports happen lazily inside
functions so loading ``la_ext`` stays cheap and never requires ``numpy``.
"""

from __future__ import annotations

import math
import re
import statistics
import tempfile
from typing import Any
from typing import Callable
from typing import Dict
from typing import List
from typing import Mapping
from typing import Optional
from typing import Sequence
from typing import Tuple

from sdk_py_actions.errors import UsageError

from .errors import InstrumentCliError
from .remote import DEFAULT_TTL
from .remote import lease_heartbeat
from .remote import open_leased_target
from .remote import resolve_info_testbed

LA_FIXTURE = "logic_analyzer"
DEFAULT_DRIVER = "kingst-la2016"
DEFAULT_SAMPLERATE = 48_000_000
VALID_TRIGGERS = frozenset({"rising", "falling", "low", "high"})

_RATE_RE = re.compile(r"^\s*([0-9]+(?:\.[0-9]+)?)\s*([kKmMgG]?)(?:[Hh][Zz])?\s*$")
_RATE_SCALE = {"": 1, "k": 1_000, "m": 1_000_000, "g": 1_000_000_000}


def parse_rate(text: Any) -> int:
    """Parse ``48M``, ``1MHz``, ``500k``, ``1.5M``, or ``1000000`` into Hz."""
    raw = str(text).strip()
    match = _RATE_RE.match(raw)
    if not match:
        raise UsageError(
            f"invalid sample rate {text!r}; expected e.g. 48M, 1MHz, 500k, or 1000000"
        )
    value = float(match.group(1)) * _RATE_SCALE[match.group(2).lower()]
    if not math.isfinite(value) or value <= 0:
        raise UsageError(f"sample rate must be positive, got {text!r}")
    rate = int(round(value))
    if rate <= 0:
        raise UsageError(f"sample rate must be positive, got {text!r}")
    return rate


def parse_channels(values: Sequence[str]) -> Tuple[str, ...]:
    """Split repeated/comma-separated channel lists, preserving order."""
    channels: List[str] = []
    seen = set()
    for item in values:
        for part in str(item).split(","):
            name = part.strip()
            if not name:
                raise UsageError(f"empty channel name in {item!r}")
            if name in seen:
                raise UsageError(f'duplicate channel "{name}"')
            seen.add(name)
            channels.append(name)
    return tuple(channels)


def parse_triggers(values: Sequence[str]) -> Dict[str, str]:
    """Parse ``CH0=rising`` entries into a channel -> mode mapping."""
    triggers: Dict[str, str] = {}
    for item in values:
        ch, sep, mode = str(item).partition("=")
        ch = ch.strip()
        mode = mode.strip().lower()
        if not sep or not ch or not mode:
            raise UsageError(
                f"invalid --trigger {item!r}; expected CHANNEL=MODE (e.g. CH0=rising)"
            )
        if mode not in VALID_TRIGGERS:
            raise UsageError(
                f"invalid trigger mode {mode!r} for {ch}; "
                f"expected one of {', '.join(sorted(VALID_TRIGGERS))}"
            )
        if ch in triggers:
            raise UsageError(f'duplicate trigger for channel "{ch}"')
        triggers[ch] = mode
    return triggers


def parse_decoders(values: Sequence[str]) -> List[Dict[str, Any]]:
    """Parse ``uart`` or ``uart:rx=CH0,baudrate=115200`` decoder specs."""
    stack: List[Dict[str, Any]] = []
    for item in values:
        raw = str(item).strip()
        if not raw:
            raise UsageError("empty --decode specification")
        decoder_id, sep, opts_str = raw.partition(":")
        decoder_id = decoder_id.strip()
        if not decoder_id:
            raise UsageError(f"missing decoder id in {item!r}")
        options: Dict[str, str] = {}
        if sep and opts_str.strip():
            for pair in opts_str.split(","):
                key, eq, val = pair.partition("=")
                key = key.strip()
                val = val.strip()
                if not eq or not key:
                    raise UsageError(
                        f"invalid decoder option {pair!r} in {item!r}; expected KEY=VALUE"
                    )
                options[key] = val
        stack.append({"id": decoder_id, "options": options})
    return stack


def parse_names(values: Sequence[str]) -> Dict[str, str]:
    """Parse ``CH0=SCL`` label mappings."""
    names: Dict[str, str] = {}
    for item in values:
        ch, sep, label = str(item).partition("=")
        ch = ch.strip()
        label = label.strip()
        if not sep or not ch or not label:
            raise UsageError(
                f"invalid --name {item!r}; expected CHANNEL=LABEL (e.g. CH0=SCL)"
            )
        names[ch] = label
    return names


def analyze_capture_data(
    capture_data: Any,
    channels: Optional[Sequence[str]] = None,
) -> Dict[str, Any]:
    """Compute edge, frequency, period, and duty-cycle metrics per channel.

    ``high_first`` is derived strictly from ``capture_data.initial_level(ch)``:
    when the channel starts low (``0``), the first interval between edges is
    high (``high_first=True``); when it starts high (``1``), the first interval
    is low (``high_first=False``); when unknown (``None``), ``duty_cycle`` is
    reported as ``None`` rather than guessed.
    """
    selected = list(channels) if channels else sorted(capture_data.edges)
    out_channels: Dict[str, Dict[str, Any]] = {}
    for ch in selected:
        edges = capture_data.edges_for(ch)
        initial = capture_data.initial_level(ch)
        periods = capture_data.periods_s(ch)
        freq = capture_data.frequency_hz(ch)
        if initial in (0, 1):
            high_first = initial == 0
            duty = capture_data.duty_cycle(ch, high_first=high_first)
        else:
            duty = None
        entry: Dict[str, Any] = {
            "edges": len(edges),
            "initial_level": initial,
            "frequency_hz": freq,
            "duty_cycle": duty,
            "period_min_s": min(periods) if periods else None,
            "period_median_s": statistics.median(periods) if periods else None,
            "period_max_s": max(periods) if periods else None,
        }
        out_channels[ch] = entry
    return {
        "samplerate": capture_data.samplerate,
        "samples": capture_data.samples,
        "duration_s": capture_data.duration_s,
        "channels": out_channels,
    }


def _write_binary_file(path: str, data: bytes, kind: str) -> str:
    try:
        with open(path, "wb") as handle:
            handle.write(data)
    except OSError as exc:
        raise InstrumentCliError(f"cannot write {kind} {path}: {exc}") from exc
    return path


def _export_capture_views(
    capture_data: Any,
    *,
    kvdat_path: Optional[str],
    sr_path: Optional[str],
    names: Optional[Mapping[str, str]],
) -> Dict[str, str]:
    from lab.instruments.logic_analyzer.file import save_kvdat
    from lab.instruments.logic_analyzer.file import save_srzip

    exported: Dict[str, str] = {}
    if kvdat_path:
        try:
            save_kvdat(kvdat_path, capture_data, names=names or {})
        except (ValueError, OSError) as exc:
            raise InstrumentCliError(
                f"cannot write kvdat {kvdat_path}: {exc}"
            ) from exc
        exported["kvdat"] = kvdat_path
    if sr_path:
        try:
            save_srzip(path=sr_path, capture=capture_data, names=names or {})
        except (ValueError, OSError) as exc:
            raise InstrumentCliError(
                f"cannot write srzip {sr_path}: {exc}"
            ) from exc
        exported["sr"] = sr_path
    return exported


def analyze_npz_file(
    npz_path: str,
    *,
    channels: Optional[Sequence[str]] = None,
    kvdat_path: Optional[str] = None,
    sr_path: Optional[str] = None,
    names: Optional[Mapping[str, str]] = None,
) -> Dict[str, Any]:
    """Read a ``capture.npz`` using only the standard library and analyze it."""
    from lab.instruments.logic_analyzer.analysis import capture_from_npz

    try:
        with open(npz_path, "rb") as handle:
            blob = handle.read()
    except OSError as exc:
        raise InstrumentCliError(f"cannot read {npz_path}: {exc}") from exc

    capture_data = capture_from_npz(blob)
    result = analyze_capture_data(capture_data, channels=channels)
    result["input"] = npz_path
    result["exported"] = _export_capture_views(
        capture_data,
        kvdat_path=kvdat_path,
        sr_path=sr_path,
        names=names,
    )
    return result


def _default_la_backend(options: Any) -> Any:
    from lab.instruments.logic_analyzer.sigrok import SigrokBackend

    return SigrokBackend(options)


def _build_la_options(
    *,
    driver: str,
    conn: Optional[str],
    sigrok_cli: Optional[str],
    firmware_dir: Optional[str],
    allow_kingstvis: bool,
    samplerate: int = DEFAULT_SAMPLERATE,
) -> Any:
    from lab.instruments.logic_analyzer.base import LaOptions

    return LaOptions(
        driver=driver,
        conn=conn,
        samplerate=samplerate,
        sigrok_cli=sigrok_cli,
        firmware_dir=firmware_dir,
        allow_kingstvis=allow_kingstvis,
    )


def _build_arm_body(
    *,
    channels: Sequence[str],
    samplerate: int,
    time_s: Optional[float],
    samples: Optional[int],
    triggers: Optional[Mapping[str, str]],
    decode: Optional[Sequence[Mapping[str, Any]]],
) -> Dict[str, Any]:
    if (time_s is None) == (samples is None):
        raise UsageError("specify exactly one of --time or --samples")
    body: Dict[str, Any] = {
        "channels": list(channels),
        "samplerate": int(samplerate),
    }
    if time_s is not None:
        if not math.isfinite(float(time_s)) or float(time_s) <= 0:
            raise UsageError(f"--time must be positive, got {time_s!r}")
        body["time_s"] = float(time_s)
    if samples is not None:
        if int(samples) <= 0:
            raise UsageError(f"--samples must be positive, got {samples!r}")
        body["samples"] = int(samples)
    if triggers:
        body["trigger"] = dict(triggers)
    if decode:
        body["decode"] = list(decode)
    return body


def _resolve_wait_timeout(
    timeout: Optional[float],
    *,
    time_s: Optional[float],
    samples: Optional[int],
    samplerate: int,
) -> float:
    from lab.instruments.logic_analyzer.service import MAX_WAIT_TIMEOUT

    if time_s is not None:
        expected_s = float(time_s)
    elif samples is not None and samplerate > 0:
        expected_s = float(samples) / float(samplerate)
    else:
        expected_s = 1.0
    if expected_s > MAX_WAIT_TIMEOUT:
        raise UsageError(
            f"requested capture duration ({expected_s:g} s) exceeds "
            f"the {MAX_WAIT_TIMEOUT:g} s wait limit"
        )
    if timeout is not None:
        number = float(timeout)
        if not math.isfinite(number) or number <= 0:
            raise UsageError(
                f"--timeout must be a positive finite number, got {timeout!r}"
            )
        if number > MAX_WAIT_TIMEOUT:
            raise UsageError(
                f"--timeout must be at most {MAX_WAIT_TIMEOUT:g} s, got {timeout!r}"
            )
        return number
    return min(MAX_WAIT_TIMEOUT, max(10.0, expected_s + 10.0))


def _read_service_artifact_all(service: Any, token: str, name: str) -> bytes:
    chunks: List[bytes] = []
    offset = 0
    size: Optional[int] = None
    while True:
        part = service.read_artifact(token, name, offset, 4 * 1024 * 1024)
        blob = part["data"]
        if size is None:
            size = int(part["size"])
        chunks.append(blob)
        offset += len(blob)
        if offset >= size or not blob:
            break
    return b"".join(chunks)


class LocalLaBackend:
    """Capture with a logic analyzer directly attached to this machine."""

    def __init__(
        self,
        backend_factory: Optional[Callable[..., Any]] = None,
    ) -> None:
        self._backend_factory = backend_factory or _default_la_backend

    def info(
        self,
        *,
        driver: str = DEFAULT_DRIVER,
        conn: Optional[str] = None,
        sigrok_cli: Optional[str] = None,
        firmware_dir: Optional[str] = None,
        allow_kingstvis: bool = False,
    ) -> Dict[str, Any]:
        options = _build_la_options(
            driver=driver,
            conn=conn,
            sigrok_cli=sigrok_cli,
            firmware_dir=firmware_dir,
            allow_kingstvis=allow_kingstvis,
        )
        payload = dict(self._backend_factory(options).capabilities())
        payload["mode"] = "local"
        return payload

    def capture(
        self,
        *,
        channels: Sequence[str],
        samplerate: int = DEFAULT_SAMPLERATE,
        time_s: Optional[float] = None,
        samples: Optional[int] = None,
        triggers: Optional[Mapping[str, str]] = None,
        decode: Optional[Sequence[Mapping[str, Any]]] = None,
        timeout: Optional[float] = None,
        analyze: bool = False,
        kvdat_path: Optional[str] = None,
        sr_path: Optional[str] = None,
        npz_path: Optional[str] = None,
        vcd_path: Optional[str] = None,
        names: Optional[Mapping[str, str]] = None,
        driver: str = DEFAULT_DRIVER,
        conn: Optional[str] = None,
        sigrok_cli: Optional[str] = None,
        firmware_dir: Optional[str] = None,
        allow_kingstvis: bool = False,
    ) -> Dict[str, Any]:
        from lab.instruments.logic_analyzer.service import LogicAnalyzerService
        from lab.instruments.logic_analyzer.analysis import capture_from_npz

        body = _build_arm_body(
            channels=channels,
            samplerate=samplerate,
            time_s=time_s,
            samples=samples,
            triggers=triggers,
            decode=decode,
        )
        options = _build_la_options(
            driver=driver,
            conn=conn,
            sigrok_cli=sigrok_cli,
            firmware_dir=firmware_dir,
            allow_kingstvis=allow_kingstvis,
            samplerate=samplerate,
        )
        wait_timeout = _resolve_wait_timeout(
            timeout,
            time_s=time_s,
            samples=samples,
            samplerate=int(samplerate),
        )
        with tempfile.TemporaryDirectory(prefix="sifli-la-") as tmpdir:
            backend = self._backend_factory(options)
            service = LogicAnalyzerService(
                backend, options, testbed_id="local", artifact_dir=tmpdir
            )
            token: Optional[str] = None
            try:
                armed = service.arm(body)
                token = str(armed["token"])
                try:
                    result = service.wait(token, wait_timeout)
                except KeyboardInterrupt:
                    result = service.stop(token)
                exported: Dict[str, str] = {}
                analysis: Optional[Dict[str, Any]] = None
                need_npz = bool(analyze or kvdat_path or sr_path or npz_path)
                if need_npz:
                    npz_bytes = _read_service_artifact_all(service, token, "npz")
                    if npz_path:
                        exported["npz"] = _write_binary_file(npz_path, npz_bytes, "npz")
                    if analyze or kvdat_path or sr_path:
                        capture_data = capture_from_npz(npz_bytes)
                        if analyze:
                            analysis = analyze_capture_data(
                                capture_data, channels=channels
                            )
                        exported.update(
                            _export_capture_views(
                                capture_data,
                                kvdat_path=kvdat_path,
                                sr_path=sr_path,
                                names=names,
                            )
                        )
                if vcd_path:
                    vcd_bytes = _read_service_artifact_all(service, token, "vcd")
                    exported["vcd"] = _write_binary_file(vcd_path, vcd_bytes, "vcd")
                return {
                    "mode": "local",
                    "summary": result.get("summary"),
                    "annotations": result.get("annotations") or {},
                    "analysis": analysis,
                    "exported": exported,
                    "details": result.get("details") or {},
                }
            finally:
                service.shutdown()


class RemoteLaBackend:
    """Capture with a logic analyzer attached to a Lab Agent under a debug lease."""

    def __init__(
        self,
        *,
        debug_client_factory: Optional[Callable[..., Any]] = None,
        lab_client_factory: Optional[Callable[..., Any]] = None,
    ) -> None:
        self._debug_client_factory = debug_client_factory
        self._lab_client_factory = lab_client_factory

    def _la(self, lab_client: Any, testbed_id: str) -> Any:
        from lab.instruments.logic_analyzer.client import LogicAnalyzer

        return LogicAnalyzer(lab_client, testbed_id)

    def info(
        self,
        agent_url: str,
        platform: Optional[str] = None,
        testbed_id: Optional[str] = None,
        *,
        allow_remote: bool = False,
    ) -> Dict[str, Any]:
        from lab.runner.agent_client import LabAgentClient

        chosen_id, entry = resolve_info_testbed(
            agent_url,
            LA_FIXTURE,
            platform=platform,
            testbed_id=testbed_id,
            allow_remote=allow_remote,
            debug_client_factory=self._debug_client_factory,
        )
        lab_client = (
            self._lab_client_factory(agent_url, timeout=60.0)
            if self._lab_client_factory is not None
            else LabAgentClient(agent_url, timeout=60.0)
        )
        caps = self._la(lab_client, chosen_id).capabilities()
        return {
            "mode": "remote",
            "agent_url": agent_url,
            "testbed_id": chosen_id,
            "platform": entry.get("platform"),
            "supported": caps.supported,
            "reason": caps.reason,
            "driver": caps.driver,
            "devices": [
                {
                    "driver": d.driver,
                    "conn": d.conn,
                    "description": d.description,
                }
                for d in caps.devices
            ],
            "channels": list(caps.channels),
            "max_samplerate": caps.max_samplerate,
            "trigger_modes": list(caps.trigger_modes),
            "firmware": {
                "ok": caps.firmware.ok,
                "search_paths": list(caps.firmware.search_paths),
                "files": list(caps.firmware.files),
            },
            "kingstvis_running": caps.kingstvis_running,
            "wiring": dict(caps.wiring),
        }

    def capture(
        self,
        agent_url: str,
        platform: Optional[str] = None,
        testbed_id: Optional[str] = None,
        *,
        channels: Sequence[str],
        samplerate: int = DEFAULT_SAMPLERATE,
        time_s: Optional[float] = None,
        samples: Optional[int] = None,
        triggers: Optional[Mapping[str, str]] = None,
        decode: Optional[Sequence[Mapping[str, Any]]] = None,
        timeout: Optional[float] = None,
        analyze: bool = False,
        kvdat_path: Optional[str] = None,
        sr_path: Optional[str] = None,
        npz_path: Optional[str] = None,
        vcd_path: Optional[str] = None,
        names: Optional[Mapping[str, str]] = None,
        ttl: int = DEFAULT_TTL,
        accept_firmware_change: bool = False,
        allow_remote: bool = False,
        warn: Optional[Callable[[str], None]] = None,
    ) -> Dict[str, Any]:
        from lab.instruments.logic_analyzer.analysis import capture_from_npz

        _build_arm_body(
            channels=channels,
            samplerate=samplerate,
            time_s=time_s,
            samples=samples,
            triggers=triggers,
            decode=decode,
        )
        wait_timeout = _resolve_wait_timeout(
            timeout,
            time_s=time_s,
            samples=samples,
            samplerate=int(samplerate),
        )
        debug_client, target, lab_client = open_leased_target(
            agent_url,
            platform,
            testbed_id,
            ttl=ttl,
            accept_firmware_change=accept_firmware_change,
            allow_remote=allow_remote,
            warn=warn,
            debug_client_factory=self._debug_client_factory,
            lab_client_factory=self._lab_client_factory,
        )
        analyzer = self._la(lab_client, target.testbed_id)
        failed = False
        try:
            # Resolve wiring only when exporting human-readable labels.
            effective_names: Dict[str, str] = {}
            if kvdat_path or sr_path:
                effective_names.update(analyzer.wiring())
                if names:
                    effective_names.update(names)

            with lease_heartbeat(debug_client, target, ttl, warn=warn):
                token = analyzer.arm(
                    channels=list(channels),
                    samplerate=int(samplerate),
                    time_s=time_s,
                    samples=samples,
                    trigger=dict(triggers) if triggers else None,
                    decode=list(decode) if decode else None,
                )
                try:
                    capture = analyzer.wait(token, timeout=wait_timeout)
                except KeyboardInterrupt:
                    capture = analyzer.stop(token)

                exported: Dict[str, str] = {}
                analysis: Optional[Dict[str, Any]] = None
                need_npz = bool(analyze or kvdat_path or sr_path or npz_path)
                if need_npz:
                    npz_bytes = capture.read_artifact("npz")
                    if npz_path:
                        exported["npz"] = _write_binary_file(npz_path, npz_bytes, "npz")
                    if analyze or kvdat_path or sr_path:
                        capture_data = capture_from_npz(npz_bytes)
                        if analyze:
                            analysis = analyze_capture_data(
                                capture_data, channels=channels
                            )
                        exported.update(
                            _export_capture_views(
                                capture_data,
                                kvdat_path=kvdat_path,
                                sr_path=sr_path,
                                names=effective_names,
                            )
                        )
                if vcd_path:
                    vcd_bytes = capture.read_artifact("vcd")
                    exported["vcd"] = _write_binary_file(vcd_path, vcd_bytes, "vcd")

            summary_dict = None
            if capture.summary is not None:
                summary_dict = {
                    "samplerate": capture.summary.samplerate,
                    "samples": capture.summary.samples,
                    "duration_s": capture.summary.duration_s,
                    "trigger_armed": capture.summary.trigger_armed,
                    "channels": {
                        ch: {
                            "edges": cs.edges,
                        }
                        for ch, cs in capture.summary.channels.items()
                    },
                }
            annotations = {
                decoder: {
                    "total": capture.total_for(decoder),
                    "items": [
                        {
                            "start_s": item.start_s,
                            "end_s": item.end_s,
                            "text": item.text,
                        }
                        for item in capture.annotations(decoder)
                    ],
                }
                for decoder in capture._annotations
            }
            return {
                "mode": "remote",
                "testbed_id": target.testbed_id,
                "summary": summary_dict,
                "annotations": annotations,
                "analysis": analysis,
                "exported": exported,
                "details": dict(capture.details),
            }
        except BaseException:
            failed = True
            raise
        finally:
            try:
                analyzer.close()
            except Exception as close_exc:  # noqa: BLE001 - preserve primary error
                if not failed:
                    raise
                if warn is not None:
                    warn(f"warning: failed to close capture token: {close_exc}")


# -- text formatters ---------------------------------------------------------


def format_info(payload: Mapping[str, Any]) -> str:
    lines: List[str] = []
    if payload.get("testbed_id"):
        lines.append(
            f"testbed   : {payload['testbed_id']} ({payload.get('platform') or '?'})"
        )
    lines.append(f"supported : {'yes' if payload.get('supported') else 'no'}")
    if payload.get("reason"):
        lines.append(f"reason    : {payload['reason']}")
    devices = payload.get("devices") or []
    for dev in devices:
        conn = f":{dev['conn']}" if dev.get("conn") else ""
        lines.append(f"device    : {dev.get('driver', '?')}{conn} - {dev.get('description', '')}")
    if payload.get("max_samplerate"):
        lines.append(f"max rate  : {payload['max_samplerate']} Hz")
    if payload.get("channels"):
        lines.append(f"channels  : {', '.join(payload['channels'])}")
    firmware = payload.get("firmware")
    if isinstance(firmware, Mapping):
        lines.append(f"firmware  : {'ok' if firmware.get('ok') else 'missing'}")
    if payload.get("kingstvis_running"):
        lines.append("warning   : KingstVIS is running")
    wiring = payload.get("wiring") or {}
    if wiring:
        pairs = ", ".join(f"{k}={v}" for k, v in sorted(wiring.items()))
        lines.append(f"wiring    : {pairs}")
    return "\n".join(lines)


def format_analysis(analysis: Mapping[str, Any]) -> str:
    lines = [
        f"capture   : {analysis['samples']} samples @ {analysis['samplerate']} Hz ({analysis['duration_s']:.6f} s)"
    ]
    for ch, metrics in (analysis.get("channels") or {}).items():
        freq = metrics["frequency_hz"]
        duty = metrics["duty_cycle"]
        duty_text = f"{duty * 100:.2f}%" if duty is not None else "n/a"
        lines.append(
            f"  {ch:<6}: edges={metrics['edges']} init={metrics['initial_level']} "
            f"freq={freq:.3f} Hz duty={duty_text}"
        )
    return "\n".join(lines)


def format_capture(payload: Mapping[str, Any]) -> str:
    lines: List[str] = []
    if payload.get("testbed_id"):
        lines.append(f"testbed   : {payload['testbed_id']}")
    summary = payload.get("summary") or {}
    if summary:
        lines.append(
            f"capture   : {summary.get('samples', 0)} samples @ "
            f"{summary.get('samplerate', 0)} Hz ({summary.get('duration_s', 0.0):.6f} s)"
        )
        for ch, info in (summary.get("channels") or {}).items():
            if isinstance(info, Mapping):
                init = info.get("initial_level")
                suffix = f" init={init}" if init is not None else ""
                lines.append(f"  {ch:<6}: edges={info.get('edges', 0)}{suffix}")
    annotations = payload.get("annotations") or {}
    for decoder, entry in annotations.items():
        items = entry.get("items") or []
        total = entry.get("total", len(items))
        lines.append(f"decode {decoder}: {total} annotation(s)")
        for item in items[:20]:
            lines.append(
                f"  [{item.get('start_s', 0.0):.6f} - {item.get('end_s', 0.0):.6f}] {item.get('text', '')}"
            )
    analysis = payload.get("analysis")
    if analysis:
        lines.append(format_analysis(analysis))
    for kind, path in (payload.get("exported") or {}).items():
        lines.append(f"saved {kind:<5}: {path}")
    details = payload.get("details")
    if isinstance(details, Mapping) and details.get("decode_error"):
        lines.append(f"decode error: {details['decode_error']}")
    return "\n".join(lines)
