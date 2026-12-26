# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Serial console transport.

The discipline mirrors ``tools/sdk_py_actions/sifli_uart_dap.py``, which is the
in-tree precedent for talking to a SiFli board over a serial port:

* pyserial is imported lazily, so the Lab Agent starts (and its configuration
  can be validated) on a machine without it;
* :meth:`SerialTransport.open` is idempotent;
* the input buffer is flushed on open, so a previous run's output cannot be
  mistaken for this run's;
* reads return whatever arrived within a short timeout instead of blocking for a
  whole line, because the console has no line discipline to rely on
  (``FINSH_ECHO_DISABLE_DEFAULT=1`` means nothing is echoed back, and
  ``RT_CONSOLEBUF_SIZE`` is 128 bytes, so lines arrive in pieces).

The default baud rate is 1 Mbaud, matching `customer/peripherals/console`.
"""

from __future__ import annotations

import os
import time
from dataclasses import dataclass
from typing import List
from typing import Optional

from ..errors import TransportError

#: The SDK console runs at 1 Mbaud (see drv_usart.c).
DEFAULT_BAUD = 1000000

#: How long a single read waits for bytes before returning what it has.
DEFAULT_READ_TIMEOUT = 0.05


@dataclass(frozen=True)
class SerialPortInfo:
    """One serial port, as the operating system reports it."""

    device: str
    description: str
    hwid: str


def list_ports() -> List[SerialPortInfo]:
    """Enumerate the machine's serial ports.

    pyserial is imported lazily for the same reason :class:`SerialTransport`
    does: the Lab Agent has to start, and its configuration has to be
    validated, on a machine without it.
    """
    try:
        from serial.tools import list_ports as pyserial_list_ports
    except ImportError as exc:
        raise TransportError(
            "pyserial is required to list serial ports; "
            "install it with `pip install pyserial`"
        ) from exc

    return [
        SerialPortInfo(
            device=port.device,
            description=port.description or "",
            hwid=port.hwid or "",
        )
        for port in pyserial_list_ports.comports()
    ]


def _disable_posix_hupcl(handle: object) -> None:
    """Clear ``termios.HUPCL`` on POSIX so closing the port preserves DTR/RTS.

    POSIX TTY drivers enable hang-up-on-close by default, which drops or pulses
    modem control lines when ``close()`` releases a shared console port before
    ``sftool`` or teardown. Best-effort: virtual TTYs without ``termios``
    support are left untouched.
    """
    if os.name != "posix":
        return
    fd = getattr(handle, "fd", None)
    if not isinstance(fd, int):
        return
    try:
        import termios

        attrs = termios.tcgetattr(fd)
        attrs[2] &= ~termios.HUPCL
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
    except Exception:
        pass


class SerialTransport:
    """A serial port, opened lazily and closed best-effort."""

    def __init__(
        self,
        port: str,
        baud: int = DEFAULT_BAUD,
        read_timeout: float = DEFAULT_READ_TIMEOUT,
        write_timeout: float = 3.0,
        dtr: Optional[bool] = None,
        rts: Optional[bool] = None,
    ) -> None:
        self.port = port
        self.baud = baud
        self.read_timeout = read_timeout
        self.write_timeout = write_timeout
        # ``None`` means "do not drive this line from here"; the state the
        # driver applies when the port opens still applies. Testbed consoles
        # pass explicit ``False`` defaults from ``ConsoleConfig`` so single-USB
        # CH343P boards are not pulsed into reset or ROM download mode on open.
        self.dtr = None if dtr is None else bool(dtr)
        self.rts = None if rts is None else bool(rts)
        self._serial = None

    # -- lifecycle -----------------------------------------------------------

    @property
    def is_open(self) -> bool:
        return self._serial is not None

    def open(self, *, flush_input: bool = True) -> None:
        """Open the port. Idempotent."""
        if self._serial is not None:
            return

        try:
            import serial  # lazy: pyserial is optional at import time
        except ImportError as exc:
            raise TransportError(
                "pyserial is required to talk to a board console; "
                "install it with `pip install pyserial`"
            ) from exc

        # Set the requested line states on a closed handle first. pyserial only
        # records them there; opening the port then configures DTR/RTS from
        # those values (Windows sets COMCTL in the DCB while opening), so a
        # line wired to reset or boot mode is never driven by the default state
        # even briefly. Setting them after ``Serial(port)`` would leave that
        # instant unstoppable.
        try:
            handle = serial.Serial(
                baudrate=self.baud,
                timeout=self.read_timeout,
                write_timeout=self.write_timeout,
            )
        except Exception as exc:
            # A busy port is the single most common lab failure; say so plainly
            # rather than surfacing a bare OSError.
            raise TransportError(
                f'Cannot open serial port "{self.port}" at {self.baud} baud: {exc}'
            ) from exc

        if self.dtr is not None or self.rts is not None:
            try:
                if self.dtr is not None:
                    handle.dtr = bool(self.dtr)
                if self.rts is not None:
                    handle.rts = bool(self.rts)
            except Exception as exc:
                raise TransportError(
                    f'Setting DTR/RTS on "{self.port}" failed: {exc}'
                ) from exc

        try:
            handle.port = self.port
            handle.open()
        except Exception as exc:
            raise TransportError(
                f'Cannot open serial port "{self.port}" at {self.baud} baud: {exc}'
            ) from exc

        if self.dtr is not None or self.rts is not None:
            _disable_posix_hupcl(handle)
            # Re-apply desired modem line levels individually after OS
            # open/termios setup in case the USB-UART driver altered them.
            if self.dtr is not None:
                try:
                    handle.dtr = bool(self.dtr)
                except Exception:
                    pass
            if self.rts is not None:
                try:
                    handle.rts = bool(self.rts)
                except Exception:
                    pass
        self._serial = handle

        try:
            if flush_input:
                self._serial.reset_input_buffer()
            self._serial.reset_output_buffer()
        except Exception:
            # Not all drivers implement these; a stale buffer is survivable
            # because reads are cursor-based above this layer.
            pass

    def set_modem_lines(
        self, dtr: Optional[bool] = None, rts: Optional[bool] = None
    ) -> None:
        """Drive the DTR/RTS outputs; only the lines that are given change."""
        handle = self._require_open()
        try:
            if dtr is not None:
                handle.dtr = bool(dtr)
                self.dtr = bool(dtr)
            if rts is not None:
                handle.rts = bool(rts)
                self.rts = bool(rts)
        except Exception as exc:
            raise TransportError(
                f'Setting DTR/RTS on "{self.port}" failed: {exc}'
            ) from exc

    def close(self) -> None:
        """Close the port, ignoring errors (called from teardown paths)."""
        handle, self._serial = self._serial, None
        if handle is None:
            return
        try:
            if self.dtr is not None:
                handle.dtr = bool(self.dtr)
            if self.rts is not None:
                handle.rts = bool(self.rts)
        except Exception:
            pass
        try:
            handle.close()
        except Exception:
            pass

    def __enter__(self) -> "SerialTransport":
        self.open()
        return self

    def __exit__(self, *exc_info: object) -> None:
        self.close()

    # -- io ------------------------------------------------------------------

    def read_bytes(self, timeout: Optional[float] = None) -> bytes:
        """Read whatever is available within ``timeout``; may return ``b""``."""
        handle = self._require_open()
        if timeout is not None and timeout != self.read_timeout:
            handle.timeout = timeout
        try:
            data = handle.read(4096)
        except Exception as exc:
            raise TransportError(f'Read from "{self.port}" failed: {exc}') from exc
        finally:
            if timeout is not None and timeout != self.read_timeout:
                handle.timeout = self.read_timeout

        return data or b""

    def read(self, timeout: Optional[float] = None) -> str:
        """Read whatever is available within ``timeout``; may return ``""``."""
        data = self.read_bytes(timeout)
        if not data:
            return ""
        return data.decode("utf-8", errors="replace")

    def write_bytes(self, data: bytes) -> None:
        """Send raw bytes verbatim; the caller owns any terminator."""
        handle = self._require_open()
        try:
            handle.write(data)
            handle.flush()
        except Exception as exc:
            raise TransportError(f'Write to "{self.port}" failed: {exc}') from exc

    def write(self, text: str) -> None:
        """Send ``text`` verbatim; the caller owns any terminator."""
        self.write_bytes(text.encode("utf-8"))

    def send_line(self, line: str) -> None:
        """Send ``line`` followed by CRLF, as a shell would receive it."""
        self.write(line + "\r\n")

    def drain(self, duration: float = 0.2) -> str:
        """Read for ``duration`` and return everything collected."""
        collected = []
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            chunk = self.read(min(self.read_timeout, max(0.0, deadline - time.monotonic())))
            if chunk:
                collected.append(chunk)
        return "".join(collected)

    def _require_open(self):
        if self._serial is None:
            raise TransportError(
                f'Serial port "{self.port}" is not open; call open() first'
            )
        return self._serial
