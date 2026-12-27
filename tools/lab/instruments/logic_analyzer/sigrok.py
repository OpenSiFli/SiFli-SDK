# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""The sigrok-cli backend.

It is the only layer that starts a subprocess: the service above it sees
``start``/``poll``/``stop``/``derive``/``decode`` and a directory of artifacts.
The command lines here were calibrated against sigrok-cli 0.8.0-git and a
Kingst LA2016: ``-t/--triggers`` plus ``-w`` for triggers, ``--time`` in
milliseconds, and a VCD ``$timescale`` that is parsed rather than assumed.
"""

from __future__ import annotations

import json
import os
import re
import shutil
import subprocess
import threading
import time
from dataclasses import dataclass
from dataclasses import field
from typing import Any
from typing import Dict
from typing import List
from typing import Optional
from typing import Sequence
from typing import Tuple

import numpy as np

from .base import ArmRequest
from .base import DecoderSpec
from .base import LaOptions
from .base import expected_samples
from .errors import LogicAnalyzerBusy
from .errors import LogicAnalyzerCapability
from .errors import LogicAnalyzerCaptureFailed
from .errors import LogicAnalyzerDecoderError
from .errors import LogicAnalyzerUnavailable

#: Where a Windows install usually lands when the executable is not on PATH.
_EXE_CANDIDATES = (
    r"C:\Program Files\sigrok\sigrok-cli\sigrok-cli.exe",
    r"C:\Program Files (x86)\sigrok\sigrok-cli\sigrok-cli.exe",
)

_TRIGGER_CHARS = {"rising": "r", "falling": "f", "low": "0", "high": "1"}

_SCAN = re.compile(
    r"^(?P<driver>[A-Za-z0-9_-]+)(?::conn=(?P<conn>[^ ]+))?\s+-\s+"
    r"(?P<desc>.*?)(?:\s+with\s+\d+\s+channels:\s*(?P<channels>.*))?$"
)
_RATE = re.compile(
    r"^\s*([0-9]+(?:\.[0-9]+)?)\s*([kKmMgG]?)(?:Hz)?"
    r"(?:\s*\(.*\))?\s*$"
)
_TIMESCALE = re.compile(
    r"^\$timescale\s+([0-9]+(?:\.[0-9]+)?)\s*([fpnums]+)\s*\$end"
)
_VAR = re.compile(r"^\$var\s+\w+\s+\d+\s+(\S+)\s+(\S+)(?:\s+\[[^\]]*\])?\s*\$end")

#: The firmware pair the driver's own documentation names. A stray Kingst file
#: (another board's bitstream, an old extraction) must not count as this
#: device being ready.
_REQUIRED_FIRMWARE = {
    "kingst-la2016": (
        "kingst-la2016-fpga.bitstream",
        "kingst-la-01a2.fw",
    ),
}


@dataclass
class CaptureHandle:
    """One sigrok-cli capture process and its output directory."""

    process: subprocess.Popen
    directory: str
    request: ArmRequest
    started_at: float
    log: Any


class SigrokBackend:
    """A logic analyzer driven through sigrok-cli."""

    name = "sigrok"
    supported = True

    def __init__(self, options: LaOptions) -> None:
        self.options = options
        self._probe_lock = threading.Lock()
        self._cached_capabilities: Optional[Dict[str, Any]] = None
        self._cached_at = 0.0

    # -- capabilities --------------------------------------------------------

    def cached_capabilities(self) -> Optional[Dict[str, Any]]:
        with self._probe_lock:
            if self._cached_capabilities is None:
                return None
            return dict(self._cached_capabilities)

    def capabilities(self) -> Dict[str, Any]:
        with self._probe_lock:
            now = time.monotonic()
            if (
                self._cached_capabilities is not None
                and now - self._cached_at <= 2.0
            ):
                return dict(self._cached_capabilities)
            payload = self._probe()
            self._cached_capabilities = payload
            self._cached_at = time.monotonic()
            return dict(payload)

    def _probe(self) -> Dict[str, Any]:
        exe = self._exe()
        base: Dict[str, Any] = {
            "supported": False,
            "reason": None,
            "driver": self.options.driver,
            "devices": [],
            "firmware": self._firmware(),
            "channels": [],
            "max_samplerate": None,
            "trigger_modes": ["edge", "level"],
            "kingstvis_running": self._kingstvis_running(),
        }
        if exe is None:
            base["reason"] = "sigrok-cli not found"
            return base
        try:
            # Scan only the configured driver: a full `--scan` costs about
            # 13 s on this bench, the driver-scoped one about 0.5 s, and
            # `arm` re-probes capabilities on every use (2 s cache).
            scan = self._run(["-d", self._scan_arg(), "--scan"])
        except Exception as exc:  # noqa: BLE001
            base["reason"] = f"sigrok-cli --scan failed: {exc}"
            return base
        if scan.returncode != 0:
            detail = (scan.stderr or scan.stdout or "").strip()[:200]
            base["reason"] = (
                f"sigrok-cli --scan exited with {scan.returncode}"
                + (f": {detail}" if detail else "")
            )
            return base
        devices = self._parse_scan(scan.stdout)
        matching = [
            device
            for device in devices
            if device["driver"] == self.options.driver
            and (
                self.options.conn is None
                or device.get("conn") == self.options.conn
            )
        ]
        base["devices"] = [
            {
                "driver": device["driver"],
                "conn": device.get("conn"),
                "description": device.get("description"),
            }
            for device in matching
        ]
        if not matching:
            base["reason"] = (
                f"no {self.options.driver} device found"
                + (
                    f" (conn={self.options.conn})"
                    if self.options.conn
                    else ""
                )
            )
            return base
        if len(matching) > 1 and self.options.conn is None:
            base["reason"] = (
                f"{len(matching)} {self.options.driver} devices matched; "
                "set la.conn"
            )
            return base
        if not base["firmware"]["ok"]:
            base["reason"] = (
                f"{self.options.driver} firmware is missing; extract it from "
                "the Linux KingstVIS package (see the design record)"
            )
            return base
        device = matching[0]
        try:
            show = self._run(
                ["-d", self._device_arg(device), "--show"]
            )
        except Exception as exc:  # noqa: BLE001
            base["reason"] = f"sigrok-cli --show failed: {exc}"
            return base
        if show.returncode != 0:
            detail = (show.stderr or show.stdout or "").strip()[:200]
            base["reason"] = (
                f"sigrok-cli --show exited with {show.returncode}"
                + (f": {detail}" if detail else "")
            )
            return base
        parsed = self._parse_show(show.stdout)
        base.update(parsed)
        if not parsed["channels"]:
            base["reason"] = "sigrok-cli --show reported no channels"
            return base
        if parsed["max_samplerate"] is None:
            base["reason"] = "sigrok-cli --show reported no samplerates"
            return base
        base["supported"] = True
        return base

    def _parse_scan(self, text: str) -> List[Dict[str, Any]]:
        devices = []
        for line in text.splitlines():
            match = _SCAN.match(line.strip())
            if not match:
                continue
            channels = match.group("channels")
            devices.append(
                {
                    "driver": match.group("driver"),
                    "conn": match.group("conn"),
                    "description": match.group("desc").strip(),
                    "channels": channels.split() if channels else [],
                }
            )
        return devices

    def _parse_show(self, text: str) -> Dict[str, Any]:
        channels: List[str] = []
        rates: List[int] = []
        trigger_modes = []
        in_rates = False
        for line in text.splitlines():
            stripped = line.strip()
            if "with" in stripped and "channels:" in stripped:
                channels = stripped.split("channels:", 1)[1].split()
            if stripped.startswith("Supported triggers:"):
                tokens = stripped.split(":", 1)[1].split()
                if "r" in tokens or "f" in tokens:
                    trigger_modes.append("edge")
                if "0" in tokens or "1" in tokens:
                    trigger_modes.append("level")
            if stripped.startswith("samplerate - supported samplerates:"):
                in_rates = True
                continue
            if in_rates:
                rate = _RATE.match(stripped)
                if rate:
                    rates.append(_rate_value(rate.group(1), rate.group(2)))
                elif stripped and not stripped[0].isdigit():
                    in_rates = False
        return {
            "channels": channels,
            "max_samplerate": max(rates) if rates else None,
            "samplerates": rates,
            "trigger_modes": trigger_modes or ["edge", "level"],
        }

    def _firmware(self) -> Dict[str, Any]:
        paths = self._firmware_paths()
        required = _REQUIRED_FIRMWARE.get(self.options.driver)
        if required is None:
            # Drivers without a declared firmware pair (e.g. ``demo``) do not
            # need Kingst firmware files to run.
            return {
                "ok": True,
                "search_paths": paths,
                "files": [],
            }
        files: List[str] = []
        for path in paths:
            if not os.path.isdir(path):
                continue
            for entry in sorted(os.listdir(path)):
                if entry in required or entry.startswith("kingst-"):
                    files.append(entry)
        ok = all(name in files for name in required)
        return {
            "ok": ok,
            "search_paths": paths,
            "files": files,
        }

    def _firmware_paths(self) -> List[str]:
        paths = []
        if self.options.firmware_dir:
            paths.append(self.options.firmware_dir)
        env = os.environ.get("SIGROK_FIRMWARE_DIR")
        if env:
            paths.append(env)
        local = os.environ.get("LOCALAPPDATA")
        if local:
            paths.append(os.path.join(local, "sigrok-firmware"))
        appdata = os.environ.get("APPDATA")
        if appdata:
            paths.append(os.path.join(appdata, "sigrok-firmware"))
        return paths

    def _kingstvis_running(self) -> bool:
        try:
            if os.name == "nt":
                result = subprocess.run(
                    ["tasklist", "/FI", "IMAGENAME eq KingstVIS.exe"],
                    capture_output=True,
                    text=True,
                    timeout=5,
                    errors="replace",
                )
                return "KingstVIS.exe" in (result.stdout or "")
            result = subprocess.run(
                ["pgrep", "-x", "KingstVIS"],
                capture_output=True,
                text=True,
                timeout=5,
                errors="replace",
            )
            return result.returncode == 0
        except Exception:
            return False

    # -- capture -------------------------------------------------------------

    def start(self, request: ArmRequest, directory: str) -> CaptureHandle:
        capabilities = self.capabilities()
        if not capabilities.get("supported"):
            raise LogicAnalyzerUnavailable(
                capabilities.get("reason") or "the analyzer is unavailable"
            )
        if capabilities.get("kingstvis_running") and not self.options.allow_kingstvis:
            raise LogicAnalyzerBusy(
                "KingstVIS is running; close it or set allow_kingstvis"
            )
        exe = self._exe()
        if exe is None:
            raise LogicAnalyzerUnavailable("sigrok-cli not found")
        devices = capabilities.get("devices") or []
        if not devices:
            raise LogicAnalyzerUnavailable("no sigrok device")
        device = devices[0]
        args = [
            "-d",
            self._device_arg(device),
            "--config",
            f"samplerate={_rate_text(request.samplerate)}",
            "--channels",
            ",".join(request.channels),
            "-O",
            "srzip",
            "-o",
            os.path.join(directory, "capture.sr"),
        ]
        if request.trigger:
            triggers = []
            for channel, mode in request.trigger.items():
                character = _TRIGGER_CHARS.get(mode)
                if character is None:
                    raise LogicAnalyzerCapability(
                        f"unsupported trigger mode {mode!r}"
                    )
                triggers.append(f"{channel}={character}")
            args += ["-t", ",".join(triggers), "-w"]
        if request.samples is not None:
            args += ["--samples", str(request.samples)]
        else:
            # Sampled by count rather than `--time`: that option takes whole
            # milliseconds, so 0.0129 s would capture 13 ms while `meta.samples`
            # says 12900, and an edge in the last 100 samples would then sit
            # past the capture's declared end.
            args += [
                "--samples",
                str(max(1, int(round((request.time_s or 0) * request.samplerate)))),
            ]
        log_path = os.path.join(directory, "capture.log")
        log = open(log_path, "w", encoding="utf-8", errors="replace")
        try:
            process = subprocess.Popen(
                [exe, *args],
                stdout=log,
                stderr=subprocess.STDOUT,
                cwd=directory,
            )
        except Exception as exc:  # noqa: BLE001
            log.close()
            raise LogicAnalyzerCaptureFailed(str(exc)) from exc
        return CaptureHandle(
            process=process,
            directory=directory,
            request=request,
            started_at=time.monotonic(),
            log=log,
        )

    def poll(self, handle: CaptureHandle) -> Optional[int]:
        return handle.process.poll()

    def stop(self, handle: CaptureHandle) -> None:
        if handle.process.poll() is None:
            handle.process.terminate()
            try:
                handle.process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                handle.process.kill()
                handle.process.wait(timeout=2)

    # -- artifacts -----------------------------------------------------------

    def derive(self, handle: CaptureHandle) -> Dict[str, Any]:
        code = handle.process.poll()
        if code is None:
            raise LogicAnalyzerCaptureFailed(
                "the capture process is still running"
            )
        source = os.path.join(handle.directory, "capture.sr")
        if not os.path.isfile(source):
            raise LogicAnalyzerCaptureFailed(
                f"the capture produced no srzip: {self._log_tail(handle)}"
            )
        vcd = os.path.join(handle.directory, "capture.vcd")
        try:
            result = self._run(["-i", source, "-O", "vcd", "-o", vcd])
        except Exception as exc:  # noqa: BLE001
            raise LogicAnalyzerCaptureFailed(
                f"converting the capture to VCD failed: {exc}"
            ) from exc
        if result.returncode != 0 or not os.path.isfile(vcd):
            raise LogicAnalyzerCaptureFailed(
                f"sigrok-cli could not read the capture: {result.stderr}"
            )
        parsed, levels = _parse_vcd(vcd, handle.request)
        samples = expected_samples(handle.request)
        summary = {
            "samplerate": handle.request.samplerate,
            "samples": samples,
            "duration_s": samples / float(handle.request.samplerate),
            # What the request asked for, not what the device did: sigrok-cli
            # 0.8.0-git + kingst-la2016 produce the same log, the same
            # SR_DF_TRIGGER packet, the same "before_trigger: 0" and exit 0
            # whether the trigger matched or never could.
            "trigger_armed": bool(handle.request.trigger),
            "channels": {
                channel: {"edges": len(positions)}
                for channel, positions in parsed.items()
            },
        }
        npz = os.path.join(handle.directory, "capture.npz")
        meta = {
            "samplerate": handle.request.samplerate,
            "samples": samples,
            "channels": list(handle.request.channels),
            "trigger": dict(handle.request.trigger),
            # Needed to replay the edges: an edge array alone says when the
            # level changed, not which phase it started in.
            "levels": levels,
        }
        arrays = {
            f"pos_{channel}": np.asarray(positions, dtype=np.uint64)
            for channel, positions in parsed.items()
        }
        np.savez(
            npz,
            meta=np.asarray(json.dumps(meta)),
            **arrays,
        )
        artifacts = {
            "sr": "capture.sr",
            "vcd": "capture.vcd",
            "npz": "capture.npz",
        }
        return {"summary": summary, "artifacts": artifacts}

    def decode(
        self, handle: CaptureHandle, stack: Sequence[DecoderSpec]
    ) -> Dict[str, Any]:
        exe = self._exe()
        source = os.path.join(handle.directory, "capture.sr")
        if exe is None or not os.path.isfile(source):
            raise LogicAnalyzerDecoderError("the capture is not readable")
        # Every decoder in the stack stays on the command line: a downstream
        # decoder consumes the annotations of the ones before it. Each decoder
        # then gets its own run so ``-A`` can name it alone.
        protocol: List[str] = []
        for decoder in stack:
            spec = decoder.id
            if decoder.options:
                # sigrok separates options with ':', not ','; a comma is read
                # as part of the next option's value.
                spec += ":" + ":".join(
                    f"{key}={value}"
                    for key, value in decoder.options.items()
                )
            protocol += ["-P", spec]

        annotations: Dict[str, Any] = {}
        artifacts: Dict[str, Any] = {}
        for decoder in stack:
            args = [
                "-i",
                source,
                *protocol,
                "-A",
                decoder.id,
                "--protocol-decoder-samplenum",
            ]
            try:
                result = self._run(args)
            except Exception as exc:  # noqa: BLE001
                raise LogicAnalyzerDecoderError(str(exc)) from exc
            if result.returncode != 0:
                raise LogicAnalyzerDecoderError(
                    (
                        result.stderr
                        or result.stdout
                        or "decoder failed"
                    ).strip()
                )
            lines = [
                line
                for line in (result.stdout or "").splitlines()
                if line.strip()
            ]
            if lines:
                name = f"decode-{decoder.id}.txt"
                with open(
                    os.path.join(handle.directory, name),
                    "w",
                    encoding="utf-8",
                ) as output:
                    output.write("\n".join(lines) + "\n")
                artifacts.setdefault("decode", {})[decoder.id] = name
            items = _parse_annotations(
                lines, handle.request.samplerate, decoder.id
            )
            if items:
                annotations[decoder.id] = {
                    "total": len(items),
                    "items": items,
                }
        return {"annotations": annotations, "artifacts": artifacts}

    def close(self, handle: CaptureHandle) -> None:
        try:
            if handle.process.poll() is None:
                self.stop(handle)
        finally:
            try:
                handle.log.close()
            except Exception:
                pass

    # -- internals -----------------------------------------------------------

    def _exe(self) -> Optional[str]:
        if self.options.sigrok_cli:
            return self.options.sigrok_cli
        found = shutil.which("sigrok-cli")
        if found:
            return found
        for candidate in _EXE_CANDIDATES:
            if os.path.isfile(candidate):
                return candidate
        return None

    def _device_arg(self, device: Dict[str, Any]) -> str:
        conn = device.get("conn")
        if conn:
            return f'{device["driver"]}:conn={conn}'
        return str(device["driver"])

    def _scan_arg(self) -> str:
        """The driver argument for ``--scan``, before any device is known."""
        if self.options.conn:
            return f"{self.options.driver}:conn={self.options.conn}"
        return self.options.driver

    def _run(self, args: Sequence[str]) -> subprocess.CompletedProcess:
        exe = self._exe()
        if exe is None:
            raise LogicAnalyzerUnavailable("sigrok-cli not found")
        return subprocess.run(
            [exe, *args],
            capture_output=True,
            text=True,
            errors="replace",
            timeout=120,
        )

    def _log_tail(self, handle: CaptureHandle, limit: int = 400) -> str:
        try:
            handle.log.flush()
            path = os.path.join(handle.directory, "capture.log")
            with open(path, "r", encoding="utf-8", errors="replace") as log:
                text = log.read().strip()
            return text[-limit:] or f"exit code {handle.process.returncode}"
        except Exception:
            return f"exit code {handle.process.returncode}"


def _rate_value(number: str, suffix: str) -> int:
    factor = {"": 1, "k": 1000, "m": 1000000, "g": 1000000000}[
        suffix.lower()
    ]
    return int(round(float(number) * factor))


def _rate_text(rate: int) -> str:
    if rate % 1000000 == 0:
        return f"{rate // 1000000}m"
    if rate % 1000 == 0:
        return f"{rate // 1000}k"
    return str(rate)


_UNIT_SECONDS = {
    "fs": 1e-15,
    "ps": 1e-12,
    "ns": 1e-9,
    "us": 1e-6,
    "ms": 1e-3,
    "s": 1.0,
}


def _parse_vcd(
    path: str, request: ArmRequest
) -> Tuple[Dict[str, List[int]], Dict[str, int]]:
    """Edge sample positions and starting level per channel, from sigrok's VCD.

    The timescale is read from the file: sigrok emits the coarsest unit that
    keeps its timestamps integral (1 us at 1 MHz, 1 ns or 1 ps at higher
    rates), so assuming picoseconds would misplace every edge.

    The starting level is returned with the edges because an edge list alone
    cannot be replayed into a waveform: the same four positions describe one
    signal and its inverse. It is the channel's first value in the file, which
    is what every later edge is relative to. A channel the VCD never mentions
    is absent from both mappings rather than invented as level 0.
    """
    factor = 1e-6
    timescale_seen = False
    ids: Dict[str, str] = {}
    values: Dict[str, str] = {}
    positions: Dict[str, List[int]] = {}
    levels: Dict[str, int] = {}
    now = 0
    in_ignored_block = False
    with open(path, "r", encoding="utf-8", errors="replace") as handle:
        for raw in handle:
            line = raw.strip()
            if not line:
                continue
            if in_ignored_block:
                if "$end" in line:
                    in_ignored_block = False
                continue
            match = _TIMESCALE.match(line)
            if match:
                factor = float(match.group(1)) * _UNIT_SECONDS.get(
                    match.group(2), 1e-6
                )
                timescale_seen = True
                continue
            match = _VAR.match(line)
            if match:
                ids[match.group(1)] = match.group(2)
                positions.setdefault(match.group(2), [])
                continue
            if line.startswith("$"):
                # Header/dump commands ($date, $version, $scope,
                # $enddefinitions, ...) are not value changes. Track multi-line
                # blocks until $end so body text inside $date/$comment is never
                # parsed as a sample.
                if (
                    not line.startswith("$dump")
                    and "$end" not in line
                ):
                    in_ignored_block = True
                continue
            if line.startswith("#"):
                # sigrok writes a timestamp and one or more value changes on
                # one line ("#0  0! 0\""); a bare "#287" only moves time. The
                # changes are whitespace-separated tokens of value+identifier.
                parts = line.split(None, 1)
                try:
                    now = int(parts[0][1:])
                except ValueError:
                    continue
                tokens = parts[1].split() if len(parts) > 1 else []
            else:
                tokens = line.split()
            for token in tokens:
                if len(token) < 2:
                    continue
                value, identifier = token[0], token[1:]
                channel = ids.get(identifier)
                if channel is None or value not in "01":
                    continue
                previous = values.get(channel)
                values[channel] = value
                # The first value establishes the initial level; an edge is a
                # change from a level already observed, not the first sample.
                if previous is None:
                    levels[channel] = int(value)
                elif previous != value:
                    seconds = now * factor
                    positions[channel].append(
                        int(round(seconds * request.samplerate))
                    )
    if not timescale_seen:
        raise LogicAnalyzerCaptureFailed(
            f"the VCD at {path} has no $timescale, so its timestamps cannot "
            "be converted to sample positions"
        )
    return positions, levels


_ANNOTATION = re.compile(r"^(\d+)-(\d+)\s+(.*)$")


def _parse_annotations(
    lines: Sequence[str], samplerate: int, decoder: str = ""
) -> List[Dict[str, Any]]:
    prefix = (
        re.compile(r"^" + re.escape(decoder) + r"-\d+:\s*")
        if decoder
        else None
    )
    items: List[Dict[str, Any]] = []
    for line in lines:
        match = _ANNOTATION.match(line.strip())
        if not match:
            continue
        start, end, text = match.groups()
        if prefix is not None:
            text = prefix.sub("", text)
        items.append(
            {
                "start_s": int(start) / float(samplerate),
                "end_s": int(end) / float(samplerate),
                "text": text,
            }
        )
    return items


__all__ = ["CaptureHandle", "SigrokBackend"]
