# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""``sdk.py debug console``: capture a serial console, optionally with sends."""

from __future__ import annotations

import codecs
import sys
import time
from dataclasses import dataclass
from typing import Callable
from typing import Iterable
from typing import List
from typing import Optional
from typing import Tuple

from sdk_py_actions.errors import UsageError

from .errors import DebugError

#: How long one read blocks before the loop re-checks its deadline.
READ_TIMEOUT = 0.05


@dataclass(frozen=True)
class SendStep:
    """One ``--send`` line and how long to keep capturing after it."""

    text: str
    delay: float


def build_send_schedule(
    messages: Optional[Iterable[str]], delay: float
) -> List[SendStep]:
    """Turn repeated ``--send TEXT`` into an ordered schedule.

    ``delay`` is the pause *after* each line, which is what lets a command that
    answers slowly get its answer captured before the next one overwrites it in
    the console scroll.
    """
    if delay < 0:
        raise UsageError("--delay must not be negative")
    return [SendStep(str(message), float(delay)) for message in messages or []]


def _write_text_line(text: str) -> None:
    """Write one line to stdout and flush it.

    ``sdk.py debug console ... | tee capture.log`` puts stdout on a block
    buffer, so without the flush a quiet port's lines sit there until it fills
    or the capture ends -- which defeats watching the device live. The raw
    writer flushes for the same reason. A caller-supplied writer is left to
    decide for itself: it may be a list appender with nothing to flush.
    """
    sys.stdout.write(text)
    sys.stdout.flush()


def run_console(
    port: str,
    baud: int = 1000000,
    seconds: float = 20.0,
    *,
    sends: Optional[Iterable[str]] = None,
    delay: float = 1.0,
    timestamp: bool = False,
    out: Optional[str] = None,
    raw: bool = False,
    dtr: Optional[bool] = None,
    rts: Optional[bool] = None,
    transport_factory: Optional[Callable[..., object]] = None,
    write_text: Optional[Callable[[str], None]] = None,
    write_raw: Optional[Callable[[bytes], None]] = None,
    clock: Callable[[], float] = time.monotonic,
    read_timeout: float = READ_TIMEOUT,
) -> None:
    """Open ``port``, capture for ``seconds``, and close it again.

    The port is opened and closed here, in one place, so every exit path -- the
    deadline, Ctrl-C, a read failure -- leaves it closed for the next tool.

    :raises UsageError: ``--timestamp`` was combined with ``--raw``.
    :raises DebugError: the port could not be opened, the transfer failed, or
        ``--seconds`` expired with ``--send`` lines still queued.
    """
    if raw and timestamp:
        raise UsageError("--timestamp cannot be combined with --raw")
    if seconds <= 0:
        raise UsageError("--seconds must be positive")

    schedule = build_send_schedule(sends, delay)
    if transport_factory is None:
        from .transport import open_serial

        transport_factory = open_serial

    write_text = write_text or _write_text_line
    if write_raw is None:

        def write_raw_default(data: bytes) -> None:
            stream = getattr(sys.stdout, "buffer", None)
            if stream is None:  # a StringIO in a test or an embedded run
                sys.stdout.write(data.decode("utf-8", errors="replace"))
            else:
                stream.write(data)
            sys.stdout.flush()

        write_raw = write_raw_default

    sink = None
    transport = transport_factory(port, baud=baud, dtr=dtr, rts=rts)
    try:
        transport.open()
    except Exception as exc:
        message = _reason(exc)
        # SerialTransport already names the port and rate; a lower-level
        # error (an OSError) does not, so add the context once.
        if port not in message:
            message = f'cannot open serial port "{port}" at {baud} baud: {message}'
        raise DebugError(message) from exc

    unsent = 0
    interrupted = False
    close_error: Optional[DebugError] = None
    try:
        # The sink is opened only after the port, so a bad --out path cannot
        # truncate the file and then fail to capture anything.
        if out:
            try:
                sink = open(out, "wb")
            except OSError as exc:
                raise DebugError(f'cannot write "{out}": {exc}') from exc

        unsent, interrupted = _capture(
            transport=transport,
            seconds=seconds,
            schedule=schedule,
            timestamp=timestamp,
            raw=raw,
            sink=sink,
            write_text=write_text,
            write_raw=write_raw,
            clock=clock,
            read_timeout=read_timeout,
            port=port,
        )
    finally:
        try:
            transport.close()
        except Exception:
            pass
        if sink is not None:
            # A buffered write can fail here rather than above: a full disk or
            # a filesystem error surfaces when the buffer is flushed at close.
            # Turn it into the same DebugError the command reports elsewhere,
            # and only when no earlier failure is already propagating.
            try:
                sink.close()
            except Exception as exc:
                close_error = DebugError(
                    f'cannot finish writing "{out}": {_reason(exc)}'
                )

    if close_error is not None:
        raise close_error

    # Ctrl-C deliberately stops a capture early, so queued lines are expected
    # to be dropped there; only a normal deadline running out is an error.
    if unsent and not interrupted:
        raise DebugError(
            f"{unsent} --send line(s) were not sent before --seconds expired"
        )

    # Ctrl-C deliberately stops a capture early, so queued lines are expected
    # to be dropped there; only a normal deadline running out is an error.
    if unsent and not interrupted:
        raise DebugError(
            f"{unsent} --send line(s) were not sent before --seconds expired"
        )


def _capture(
    *,
    transport: object,
    seconds: float,
    schedule: List[SendStep],
    timestamp: bool,
    raw: bool,
    sink: object,
    write_text: Callable[[str], None],
    write_raw: Callable[[bytes], None],
    clock: Callable[[], float],
    read_timeout: float,
    port: str,
) -> Tuple[int, bool]:
    """Capture until the deadline; return (unsent send steps, interrupted)."""
    start = clock()
    deadline = start + seconds
    next_index = 0
    next_send_at = start
    line_buffer = ""
    decoder = codecs.getincrementaldecoder("utf-8")("replace")

    def emit_text(text: str) -> None:
        write_text(text)
        if sink is not None:
            sink.write(text.encode("utf-8"))

    def emit_line(line: str) -> None:
        if timestamp:
            emit_text(f"[{clock() - start:9.3f}] {line}\n")
        else:
            emit_text(line + "\n")

    def feed(data: bytes) -> None:
        nonlocal line_buffer
        if raw:
            write_raw(data)
            if sink is not None:
                sink.write(data)
            return

        line_buffer += decoder.decode(data, final=False)
        while "\n" in line_buffer:
            line, line_buffer = line_buffer.split("\n", 1)
            if line.endswith("\r"):
                line = line[:-1]
            emit_line(line)

    interrupted = False
    try:
        while True:
            now = clock()
            # Nothing may reach the target once the deadline has passed, even a
            # send that became due while the last read was blocking.
            if now >= deadline:
                break
            while next_index < len(schedule) and now >= next_send_at:
                step = schedule[next_index]
                transport.send_line(step.text)
                next_index += 1
                next_send_at = now + step.delay
                now = clock()
                # send_line can block on a real port. If it carried us past the
                # deadline, the remaining lines stay unsent rather than being
                # typed into a target the user asked us to stop driving.
                if now >= deadline:
                    break

            remaining = deadline - now
            if remaining <= 0:
                break

            data = transport.read_bytes(min(read_timeout, remaining))
            if data:
                feed(data)
    except KeyboardInterrupt:
        # Ctrl-C is the documented way to stop a capture that has no deadline;
        # it is a normal exit, so the port still gets closed by the caller.
        interrupted = True
    except DebugError:
        raise
    except Exception as exc:
        raise DebugError(f'console on "{port}" failed: {_reason(exc)}') from exc

    if not raw:
        tail = decoder.decode(b"", final=True)
        if tail:
            line_buffer += tail
        if line_buffer:
            if line_buffer.endswith("\r"):
                line_buffer = line_buffer[:-1]
            emit_line(line_buffer)

    return max(0, len(schedule) - next_index), interrupted


def _reason(error: BaseException) -> str:
    message = str(error).strip()
    return message or error.__class__.__name__
