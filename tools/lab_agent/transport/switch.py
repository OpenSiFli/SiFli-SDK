# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Serial transport for a multi-channel switch controller."""

from __future__ import annotations

import time
from typing import List, Optional

from ..errors import TransportError

DEFAULT_BAUD = 9600


class SwitchTransport:
    """Controls channels on one serial-connected switch device.

    ON and OFF commands use the controller's four-byte binary frame protocol.
    """

    def __init__(
        self,
        switch_id: str,
        channels: Optional[int] = None,
        port: Optional[str] = None,
        baud: int = DEFAULT_BAUD,
        write_timeout: float = 3.0,
    ) -> None:
        # Keep the historical (id, channels, port) positional form while
        # allowing config-driven callers to omit the optional channel count.
        if channels is not None and (
            isinstance(channels, bool) or not isinstance(channels, int)
        ):
            raise TransportError("Channel count must be an integer")
        if channels is not None and channels <= 0:
            raise TransportError("Channel count must be positive")
        if not port:
            raise TransportError("A serial port is required for switch control")
        self.switch_id = switch_id
        self.channels = channels
        self.port = port
        self.baud = baud
        self.write_timeout = write_timeout
        self._serial = None

    @property
    def available(self) -> bool:
        return True

    @property
    def is_open(self) -> bool:
        return self._serial is not None

    def open(self) -> None:
        """Open the serial port lazily and idempotently."""
        if self._serial is not None:
            return
        try:
            import serial
        except ImportError as exc:
            raise TransportError(
                "pyserial is required to control the switch; install it with "
                "`pip install pyserial`"
            ) from exc
        try:
            self._serial = serial.Serial(
                self.port,
                baudrate=self.baud,
                timeout=0.1,
                write_timeout=self.write_timeout,
            )
        except Exception as exc:
            raise TransportError(
                f'Cannot open switch serial port "{self.port}" at '
                f"{self.baud} baud: {exc}"
            ) from exc

    def close(self) -> None:
        handle, self._serial = self._serial, None
        if handle is not None:
            try:
                handle.close()
            except Exception:
                pass

    def __enter__(self) -> "SwitchTransport":
        self.open()
        return self

    def __exit__(self, *exc_info: object) -> None:
        self.close()

    def switchon(self, channel: int) -> None:
        self._send(channel, 0x01, 0xA2)
        time.sleep(1)

    def switchoff(self, channel: int) -> None:
        self._send(channel, 0x00, 0xA1)
        time.sleep(1)

    def pulse(self, channel: int, duration: float) -> None:
        """Turn on a channel, wait ``duration`` seconds, then turn it off."""
        if duration < 0:
            raise TransportError("Pulse duration must not be negative")
        self.switchon(channel)
        try:
            time.sleep(duration)
        finally:
            self.switchoff(channel)
            time.sleep(1)

    def channels_available(self) -> List[int]:
        if self.channels is None:
            return []
        return list(range(self.channels))

    def _send(self, channel: int, state: int, checksum: int) -> None:
        if isinstance(channel, bool) or not isinstance(channel, int):
            raise TransportError("Channel must be an integer")
        if channel < 0 or channel > 0xFF or (
            self.channels is not None and channel >= self.channels
        ):
            limit = 0xFF if self.channels is None else min(self.channels - 1, 0xFF)
            raise TransportError(
                f"Channel {channel} is out of range; expected 0..{limit}"
            )
        command = bytes((0xA0, channel, state, checksum))
        self.open()
        try:
            self._serial.write(command)
            self._serial.flush()
        except Exception as exc:
            raise TransportError(
                f'Write to switch serial port "{self.port}" failed: {exc}'
            ) from exc
