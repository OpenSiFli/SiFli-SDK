# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Full-chip QEMU backend: real board firmware on the SiFli SoC machines.

Unlike the ``qemu`` backend (which runs Tier-B unit tests on the pseudo-SoC
``mps2-an505`` carrier), this backend runs the *same* ``main.elf`` a real board
build produces on the SiFli full-chip machine (``sf32lb52x``/``56x``/``57x``/
``58x``).  The machine models the real memory map, LCDC/EPIC and the touch
controller, so the command line is derived from the board's build outputs by
:mod:`lab.runner.backends.qemu_board`.

The console is QEMU's ``-serial stdio`` (reusing :class:`QemuConsole`). Display
and touch are driven through QMP on a loopback TCP port: ``screendump`` grabs
the emulated panel, ``qom-set`` drives the ``ft6146`` touch device, and
``system_reset`` resets the firmware.  A loopback HTTP session server exposes
the same console and controls to a ``harness: pytest`` subprocess.
"""
from __future__ import annotations

import contextlib
import itertools
import json
import os
import shlex
import socket
import subprocess
import tempfile
import threading
import time
from typing import Any
from typing import Dict
from typing import List
from typing import Optional
from typing import Tuple

from ..errors import BackendError
from ..host_session import HostSessionServer
from ..model import TestInstance
from .base import Backend
from .qemu import QemuConsole
from .qemu import find_qemu
from .qemu import wait_until_ready
from .qemu_board import BoardQemuConfig
from .qemu_board import EncoderInputConfig
from .qemu_board import KeyInputConfig
from .qemu_board import build_command
from .qemu_board import derive_board_config

ELF_NAME = "main.elf"

#: Touch QOM path; the device is created with a fixed ``id=touch``.
_TOUCH_QOM_PATH = "/machine/peripheral/touch"

#: Cached ``-M help`` answers: (qemu exe, machine) -> supported.
_MACHINE_CACHE: Dict[tuple, bool] = {}

#: How many times to pick a fresh QMP port when another process takes it.
_QMP_START_ATTEMPTS = 3

_QEMU_NAME_SEQ = itertools.count(1)


def _ensure_machine_supported(qemu_exe: str, machine: str) -> None:
    """Fail early with a useful message when the binary lacks the machine."""
    key = (os.path.abspath(qemu_exe), machine)
    if key not in _MACHINE_CACHE:
        try:
            completed = subprocess.run(
                [qemu_exe, "-M", "help"],
                capture_output=True,
                text=True,
                encoding="utf-8",
                errors="replace",
                timeout=5.0,
                check=False,
            )
        except subprocess.TimeoutExpired as exc:
            raise BackendError(
                f'"{qemu_exe}" did not answer "-M help" within 5s; the QEMU '
                "install may be broken (for example a missing DLL)"
            ) from exc
        except OSError as exc:
            raise BackendError(f'Cannot run "{qemu_exe}": {exc}') from exc
        output = (completed.stdout or "") + (completed.stderr or "")
        names = {
            line.split()[0]
            for line in output.splitlines()
            if line.strip() and not line.startswith(("Supported", "-"))
        }
        _MACHINE_CACHE[key] = machine in names
        if machine not in names:
            sifli = sorted(name for name in names if name.startswith("sf32lb"))
            raise BackendError(
                f'QEMU "{qemu_exe}" does not support machine "{machine}" '
                f"(SiFli machines it lists: {', '.join(sifli) or 'none'}). "
                "Check that SIFLI_QEMU_ROOT points at a SiFli full-chip QEMU build."
            )
    if not _MACHINE_CACHE[key]:
        raise BackendError(
            f'QEMU "{qemu_exe}" does not support machine "{machine}"'
        )


def ensure_machine_supported(qemu_exe: str, machine: str) -> None:
    """Verify that ``qemu_exe`` supports ``machine``."""
    _ensure_machine_supported(qemu_exe, machine)


def _free_loopback_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return int(sock.getsockname()[1])


def _start_qtest_listener() -> Tuple[socket.socket, int]:
    """Listen on a loopback port that QEMU connects to as a qtest client."""
    listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    try:
        listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        listener.bind(("127.0.0.1", 0))
        listener.listen(1)
        return listener, int(listener.getsockname()[1])
    except OSError:
        listener.close()
        raise


def _terminate_process(process: subprocess.Popen) -> None:
    if process.poll() is None:
        process.terminate()
        try:
            process.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            process.kill()
            try:
                process.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                pass
    for stream in (process.stdin, process.stdout):
        try:
            if stream is not None:
                stream.close()
        except OSError:
            pass


class QmpClient:
    """Tiny synchronous QMP client over a loopback TCP socket."""

    def __init__(self, sock: socket.socket) -> None:
        self._sock = sock
        self._reader = sock.makefile("r", encoding="utf-8", newline="\n")
        self._next_id = 0
        self._closed = False
        # The HTTP session server is multi-threaded; one QMP socket must not
        # carry two requests at once or replies get crossed.
        self._lock = threading.Lock()

    @classmethod
    def connect(
        cls,
        host: str,
        port: int,
        timeout: float = 10.0,
        expected_name: Optional[str] = None,
        process: Optional[subprocess.Popen] = None,
    ) -> "QmpClient":
        deadline = time.monotonic() + float(timeout)
        last_error: Optional[BaseException] = None
        sock: Optional[socket.socket] = None
        while True:
            if process is not None:
                returncode = process.poll()
                if returncode is not None:
                    raise BackendError(
                        f"QEMU exited with code {returncode} before exposing "
                        f"QMP on {host}:{port}"
                    )
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise BackendError(
                    f"Cannot connect to QEMU QMP on {host}:{port}: {last_error}"
                )
            try:
                sock = socket.create_connection(
                    (host, int(port)), timeout=min(2.0, remaining)
                )
                break
            except OSError as exc:
                last_error = exc
                time.sleep(0.1)
        if sock is None:  # pragma: no cover - defensive
            raise BackendError(f"Cannot connect to QEMU QMP on {host}:{port}")
        client = cls(sock)
        try:
            greeting = client._read_message(timeout=5.0)
            if not isinstance(greeting, dict) or "QMP" not in greeting:
                raise BackendError(f"Unexpected QMP greeting: {greeting!r}")
            client.execute("qmp_capabilities")
            if expected_name is not None:
                try:
                    named = client.execute("query-name")
                except BackendError as exc:
                    raise BackendError(
                        f"QMP connection does not belong to {expected_name!r}: {exc}"
                    ) from exc
                actual_name = (
                    named.get("name") if isinstance(named, dict) else None
                )
                if actual_name != expected_name:
                    raise BackendError(
                        f"QMP connection does not belong to {expected_name!r} "
                        f"(process name {actual_name!r})"
                    )
        except Exception:
            client.close()
            raise
        return client

    def _read_message(self, timeout: Optional[float] = None) -> Any:
        try:
            self._sock.settimeout(float(timeout) if timeout is not None else 10.0)
            line = self._reader.readline()
        except OSError as exc:
            self._invalidate()
            raise BackendError(f"QEMU QMP read failed: {exc}") from exc
        if not line:
            self._invalidate()
            raise BackendError("QEMU QMP connection closed")
        try:
            return json.loads(line)
        except ValueError as exc:
            self._invalidate()
            raise BackendError(f"Invalid QMP message: {line!r}") from exc

    def execute(self, command: str, **arguments: Any) -> Any:
        with self._lock:
            return self._execute_locked(command, **arguments)

    def _execute_locked(self, command: str, **arguments: Any) -> Any:
        if self._closed:
            raise BackendError("QEMU QMP connection is closed")
        self._next_id += 1
        message_id = self._next_id
        message: Dict[str, Any] = {"execute": command, "id": message_id}
        if arguments:
            message["arguments"] = arguments
        try:
            self._sock.sendall((json.dumps(message) + "\n").encode("utf-8"))
        except OSError as exc:
            self._invalidate()
            raise BackendError(f"QEMU QMP write failed: {exc}") from exc
        deadline = time.monotonic() + 30.0
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                self._invalidate()
                raise BackendError(f'Timed out waiting for QMP reply to "{command}"')
            reply = self._read_message(timeout=remaining)
            if not isinstance(reply, dict):
                continue
            if "event" in reply:
                continue
            if "id" in reply and reply["id"] != message_id:
                continue
            if "error" in reply:
                error = reply.get("error") or {}
                description = (
                    error.get("desc") if isinstance(error, dict) else str(error)
                )
                raise BackendError(
                    f'QEMU QMP "{command}" failed: {description or error}'
                )
            return reply.get("return")

    def _invalidate(self) -> None:
        if self._closed:
            return
        self._closed = True
        try:
            self._reader.close()
        except OSError:
            pass
        try:
            self._sock.close()
        except OSError:
            pass

    def close(self) -> None:
        self._invalidate()


class QtestClient:
    """Tiny synchronous qtest client over the loopback socket QEMU connects to."""

    def __init__(self, sock: socket.socket) -> None:
        self._sock = sock
        self._reader = sock.makefile("r", encoding="utf-8", newline="\n")
        self._lock = threading.Lock()
        self._closed = False

    @classmethod
    def accept(
        cls,
        listener: socket.socket,
        timeout: float = 10.0,
        process: Optional[subprocess.Popen] = None,
    ) -> "QtestClient":
        deadline = time.monotonic() + float(timeout)
        last_error: Optional[BaseException] = None
        while True:
            if process is not None:
                returncode = process.poll()
                if returncode is not None:
                    raise BackendError(
                        f"QEMU exited with code {returncode} before connecting qtest"
                    )
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise BackendError(
                    f"Cannot accept QEMU qtest connection: {last_error or 'timed out'}"
                )
            try:
                listener.settimeout(min(0.2, max(0.001, remaining)))
                conn, _address = listener.accept()
            except socket.timeout:
                continue
            except OSError as exc:
                last_error = exc
                time.sleep(0.05)
                continue
            conn.settimeout(10.0)
            return cls(conn)

    def command(self, text: str) -> str:
        with self._lock:
            if self._closed:
                raise BackendError("QEMU qtest connection is closed")
            try:
                self._sock.sendall((text.rstrip("\n") + "\n").encode("utf-8"))
            except OSError as exc:
                self._invalidate()
                raise BackendError(f"QEMU qtest write failed: {exc}") from exc
            try:
                reply = self._reader.readline()
            except OSError as exc:
                self._invalidate()
                raise BackendError(f"QEMU qtest read failed: {exc}") from exc
            if not reply:
                self._invalidate()
                raise BackendError("QEMU qtest connection closed")
            response = reply.strip()
            if response != "OK":
                raise BackendError(
                    f'QEMU qtest command "{text.strip()}" failed: {response}'
                )
            return response

    def _invalidate(self) -> None:
        if self._closed:
            return
        self._closed = True
        try:
            self._reader.close()
        except OSError:
            pass
        try:
            self._sock.close()
        except OSError:
            pass

    def close(self) -> None:
        self._invalidate()


class QemuControl:
    """Display/touch/GPIO/reset controls for one full-chip QEMU session."""

    def __init__(
        self,
        qmp: QmpClient,
        config: BoardQemuConfig,
        out_dir: Optional[str],
        qtest: Optional[QtestClient] = None,
    ) -> None:
        self._qmp = qmp
        self.config = config
        self._out_dir = out_dir
        self._qtest = qtest
        self._touch_lock = threading.Lock()
        input_config = config.input
        self._input_keys: List[KeyInputConfig] = (
            list(input_config.keys) if input_config is not None else []
        )
        self._input_encoder: Optional[EncoderInputConfig] = (
            input_config.encoder if input_config is not None else None
        )
        self._input_reasons: List[str] = []
        if input_config is not None and input_config.reason:
            self._input_reasons.append(input_config.reason)

    def info(self) -> Dict[str, Any]:
        width, height = self.config.display_size
        touch = self.config.touch
        keys = [
            {
                "name": key.name,
                "pin": key.pin,
                "active_high": bool(key.active_high),
            }
            for key in self._input_keys
        ]
        encoder = None
        if self._input_encoder is not None:
            encoder = {
                "pin_a": self._input_encoder.pin_a,
                "pin_b": self._input_encoder.pin_b,
            }
        return {
            "board": self.config.board,
            "machine": self.config.machine,
            "display": {
                "available": self.config.display_kind not in ("none", "unsupported"),
                "width": width,
                "height": height,
                "kind": self.config.display_kind,
            },
            "touch": {
                "available": touch is not None,
                "max_x": touch.max_x if touch is not None else 0,
                "max_y": touch.max_y if touch is not None else 0,
                "log_ready": bool(touch is not None and touch.logger_enabled),
            },
            "input": {
                "keys": keys,
                "encoder": encoder,
                "reason": "; ".join(self._input_reasons) if self._input_reasons else None,
            },
        }

    def set_gpio(self, pin: int, level: int) -> None:
        """Drive one emulated GPIO input line, addressed by SDK ``rt_pin`` number."""
        if isinstance(pin, bool) or not isinstance(pin, int):
            raise ValueError(f"GPIO pin must be an integer, got {pin!r}")
        if isinstance(level, bool) or not isinstance(level, int) or level not in (0, 1):
            raise ValueError(f"GPIO level must be 0 or 1, got {level!r}")
        if not 0 <= pin <= 159:
            raise ValueError(
                f"rt_pin {pin} is outside the QEMU GPIO input range 0..159"
            )
        if pin < 96:
            path, line = "/machine/gpio1", pin
        else:
            path, line = "/machine/gpio2", pin - 96
        qtest = self._qtest
        if qtest is None:
            raise BackendError("the QEMU qtest channel is not available")
        qtest.command(f"set_irq_in {path} unnamed-gpio-in {line} {int(level)}")

    def apply_initial_inputs(self) -> None:
        """Drive derived input lines to idle levels, dropping pins the model lacks.

        QEMU does not model pull-ups, so an active-low key would read as
        pressed until its line is driven high. A pin the installed QEMU does
        not model (for example ``/machine/gpio2`` before its model exists) must
        not break the whole session: it is removed from the effective input
        list and the reason is reported by :meth:`info`.
        """
        effective_keys: List[KeyInputConfig] = []
        for key in self._input_keys:
            idle = 0 if key.active_high else 1
            try:
                self.set_gpio(key.pin, idle)
            except BackendError as exc:
                self._input_reasons.append(
                    f"{key.name} pin {key.pin} is unavailable on this QEMU build: "
                    f"{exc}"
                )
                continue
            effective_keys.append(key)
        self._input_keys = effective_keys

        if self._input_encoder is not None:
            encoder = self._input_encoder
            failed_pin = encoder.pin_a
            try:
                self.set_gpio(encoder.pin_a, 0)
                failed_pin = encoder.pin_b
                self.set_gpio(encoder.pin_b, 0)
            except BackendError as exc:
                self._input_reasons.append(
                    f"encoder pin {failed_pin} is unavailable on this QEMU build: "
                    f"{exc}"
                )
                self._input_encoder = None

    def close(self) -> None:
        qtest, self._qtest = self._qtest, None
        if qtest is not None:
            qtest.close()

    def screendump(self) -> bytes:
        if self.config.display_kind in ("none", "unsupported"):
            detail = (
                "the build has no LCD"
                if self.config.display_kind == "none"
                else "its LCD controller path is not modelled by the full-chip QEMU"
            )
            raise BackendError(f'"{self.config.board}": no emulated display: {detail}')
        directory = os.path.abspath(self._out_dir or tempfile.gettempdir())
        os.makedirs(directory, exist_ok=True)
        fd, path = tempfile.mkstemp(
            prefix="screendump_", suffix=".ppm", dir=directory
        )
        os.close(fd)
        try:
            self._qmp.execute("screendump", filename=path)
            with open(path, "rb") as handle:
                return handle.read()
        except OSError as exc:
            raise BackendError(f"Cannot read QEMU screendump {path}: {exc}") from exc
        finally:
            try:
                os.remove(path)
            except OSError:
                pass

    def touch_set(self, x: int, y: int, down: bool) -> None:
        if self.config.touch is None:
            raise BackendError(
                f'"{self.config.board}": no emulated touch controller is attached '
                "(the firmware does not use the FT6146 driver)"
            )
        if int(x) < 0 or int(y) < 0:
            raise ValueError("touch coordinates must be non-negative")
        with self._touch_lock:
            self._qmp.execute(
                "qom-set",
                path=_TOUCH_QOM_PATH,
                property="touch-x",
                value=int(x),
            )
            self._qmp.execute(
                "qom-set",
                path=_TOUCH_QOM_PATH,
                property="touch-y",
                value=int(y),
            )
            self._qmp.execute(
                "qom-set",
                path=_TOUCH_QOM_PATH,
                property="touch-down",
                value=bool(down),
            )

    @contextlib.contextmanager
    def reset_held(self):
        """Reset the guest and keep vCPUs paused until the context exits."""
        with self._touch_lock:
            self._qmp.execute("stop")
            try:
                if self.config.touch is not None:
                    try:
                        self._qmp.execute(
                            "qom-set",
                            path=_TOUCH_QOM_PATH,
                            property="touch-down",
                            value=False,
                        )
                    except BackendError:
                        pass
                self._qmp.execute("system_reset")
            except BaseException:
                try:
                    self._qmp.execute("cont")
                except BackendError:
                    pass
                raise
            try:
                yield
            except BaseException:
                try:
                    self._qmp.execute("cont")
                except BackendError:
                    pass
                raise
            else:
                self._qmp.execute("cont")

    def reset(self) -> None:
        with self.reset_held():
            pass


class QemuSystemSession:
    """A running full-chip QEMU process held for the duration of one test."""

    def __init__(
        self,
        process: subprocess.Popen,
        console: QemuConsole,
        qmp: QmpClient,
        control: QemuControl,
        host_server: HostSessionServer,
        config: BoardQemuConfig,
        platform: str,
        elf: str,
    ) -> None:
        self._process = process
        self._qmp = qmp
        self.console = console
        self.control = control
        self._host_server = host_server
        self.config = config
        self.platform = platform
        self.elf = elf
        #: There is no hardware, so there is no testbed to name.
        self.testbed_id: Optional[str] = None
        #: The emulator boots itself, so no operator is ever asked.
        self.manual_reset = False
        self.agent_revision = ""
        #: Loopback HTTP session endpoint for the pytest subprocess.
        self.host_url = host_server.url
        self._closed = False

    @property
    def transcript(self) -> str:
        return self.console.transcript

    @property
    def dropped(self) -> int:
        return self.console.dropped

    def close(self) -> None:
        """Stop QEMU and the session server. Safe to call twice."""
        if self._closed:
            return
        self._closed = True
        try:
            self._host_server.close()
        except Exception:  # noqa: BLE001 - closing must continue
            pass
        try:
            self.control.close()
        except Exception:  # noqa: BLE001 - closing must continue
            pass
        try:
            self._qmp.execute("quit")
        except Exception:  # noqa: BLE001 - process may already be gone
            pass
        self._qmp.close()
        self.console.stop()
        _terminate_process(self._process)


class QemuSystemBackend(Backend):
    """Runs a real board build on the SiFli full-chip QEMU machines."""

    name = "qemu_system"
    requires_lab_agent = False

    def __init__(self, qemu_exe: Optional[str] = None, display: Optional[str] = None) -> None:
        self.qemu_exe = qemu_exe
        self.display = display

    def open(
        self,
        instance: TestInstance,
        platform: str,
        build_dir: Optional[str] = None,
        holder: Optional[str] = None,
        will_confirm_boot: bool = False,
        out_dir: Optional[str] = None,
    ) -> QemuSystemSession:
        if not build_dir:
            raise BackendError(
                f'"{instance.id}": the qemu_system backend needs a build directory'
            )
        elf = os.path.abspath(os.path.join(build_dir, ELF_NAME))
        if not os.path.isfile(elf):
            raise BackendError(
                f'No {ELF_NAME} in "{build_dir}". Build it with '
                f"`scons --board={platform}`, or drop --no-build."
            )

        config = derive_board_config(build_dir, platform)
        qemu_exe = find_qemu(self.qemu_exe)
        _ensure_machine_supported(qemu_exe, config.machine)

        display = self.display or os.environ.get("SIFLI_QEMU_DISPLAY") or "none"
        raw_extra = os.environ.get("SIFLI_QEMU_EXTRA_ARGS", "")
        extra: List[str] = []
        if raw_extra.strip():
            extra = shlex.split(raw_extra, posix=(os.name != "nt"))
            if os.name == "nt":
                extra = [
                    token[1:-1]
                    if len(token) >= 2
                    and token[0] == token[-1]
                    and token[0] in "\"'"
                    else token
                    for token in extra
                ]

        process: Optional[subprocess.Popen] = None
        console: Optional[QemuConsole] = None
        qmp: Optional[QmpClient] = None
        qtest: Optional[QtestClient] = None
        for attempt in range(_QMP_START_ATTEMPTS):
            port = _free_loopback_port()
            try:
                listener, qtest_port = _start_qtest_listener()
            except OSError as exc:
                raise BackendError(
                    f'"{instance.id}": cannot listen for QEMU qtest: {exc}'
                ) from exc
            try:
                qemu_name = f"sdk-test-{os.getpid()}-{next(_QEMU_NAME_SEQ)}"
                command = build_command(
                    config,
                    qemu_exe,
                    elf,
                    port,
                    display=display,
                    extra=extra,
                    name=qemu_name,
                    qtest_port=qtest_port,
                )
                try:
                    process = subprocess.Popen(
                        command,
                        stdin=subprocess.PIPE,
                        stdout=subprocess.PIPE,
                        stderr=subprocess.STDOUT,
                        bufsize=0,
                        cwd=build_dir,
                    )
                except OSError as exc:
                    raise BackendError(f"Cannot start QEMU: {exc}") from exc
                console = QemuConsole(process)
                console.start()
                stage = "qmp"
                try:
                    qmp = QmpClient.connect(
                        "127.0.0.1",
                        port,
                        timeout=10.0,
                        expected_name=qemu_name,
                        process=process,
                    )
                    stage = "qtest"
                    qtest = QtestClient.accept(
                        listener, timeout=10.0, process=process
                    )
                    break
                except BackendError as exc:
                    exited = process.poll() is not None
                    console.stop()
                    tail = console.transcript[-2000:].strip()
                    if qmp is not None:
                        try:
                            qmp.close()
                        except Exception:  # noqa: BLE001 - cleanup must continue
                            pass
                        qmp = None
                    _terminate_process(process)
                    detail = (
                        f"\n--- QEMU output ---\n{tail}\n--------------------"
                        if tail
                        else ""
                    )
                    retryable = attempt + 1 < _QMP_START_ATTEMPTS and (
                        exited or "does not belong" in str(exc)
                    )
                    if retryable:
                        continue
                    if stage == "qtest":
                        raise BackendError(
                            f'"{instance.id}": QEMU did not connect to the qtest '
                            f"channel on port {qtest_port} (the QEMU binary may not "
                            f"support -qtest / SiFli GPIO inputs): {exc}{detail}"
                        ) from exc
                    raise BackendError(
                        f'"{instance.id}": QEMU did not expose QMP on port {port}: '
                        f"{exc}{detail}"
                    ) from exc
            finally:
                try:
                    listener.close()
                except OSError:
                    pass
        else:  # pragma: no cover - every failed attempt raises
            raise BackendError(f'"{instance.id}": QEMU did not expose QMP')
        assert (
            process is not None
            and console is not None
            and qmp is not None
            and qtest is not None
        )

        host_server = None
        control: Optional[QemuControl] = None
        try:
            control = QemuControl(qmp, config, out_dir, qtest)
            control.apply_initial_inputs()
            # The guest is paused by `-S`; resume only after the initial GPIO
            # levels are in place so an active-low key never reads as pressed.
            qmp.execute("cont")
            host_server = HostSessionServer(console, control).start()
            wait_until_ready(console)
        except Exception:
            if host_server is not None:
                try:
                    host_server.close()
                except Exception:  # noqa: BLE001 - cleanup must continue
                    pass
            if control is not None:
                try:
                    control.close()
                except Exception:  # noqa: BLE001 - cleanup must continue
                    pass
            else:
                qtest.close()
            qmp.close()
            console.stop()
            _terminate_process(process)
            raise
        return QemuSystemSession(
            process, console, qmp, control, host_server, config, platform, elf
        )

    def describe(self) -> str:
        return "qemu_system (SiFli full-chip QEMU)"


__all__ = [
    "QemuControl",
    "QemuSystemBackend",
    "QemuSystemSession",
    "QmpClient",
    "QtestClient",
    "ensure_machine_supported",
]
