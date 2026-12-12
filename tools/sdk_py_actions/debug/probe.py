# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""``sdk.py debug probe``: drive one J-Link probe directly.

Only the command lines are built here. Running them -- temporary script,
process invocation, timeout, output capture -- belongs to
:class:`lab_agent.transport.jlink.JLinkTransport`, so the CLI cannot drift from
the transport the Lab Agent uses.
"""

from __future__ import annotations

from typing import Callable
from typing import Iterable
from typing import List
from typing import Optional
from typing import Tuple

from sdk_py_actions.errors import UsageError

from .errors import DebugError

#: The largest address the 32-bit core this CLI drives can expose, exclusive.
#: A range that ends past it cannot exist; refusing here is clearer than the
#: probe's own failure.
ADDRESS_SPACE_LIMIT = 1 << 32

#: Ceiling on one ``--read``. This is a wiring/heartbeat diagnostic, not a
#: memory-dump tool; a larger request is a typo, and the probe would spend
#: minutes on it (or fault) before saying so.
MAX_READ_LENGTH = 1 << 20


def parse_read_spec(spec: str) -> Tuple[int, int]:
    """Parse ``ADDR:LEN`` into ``(address, length_in_bytes)``.

    The J-Link ``mem32`` command counts 32-bit words, so a length that is not a
    multiple of four is rounded up when the command is built; reporting bytes
    here keeps the CLI's unit the one the user thinks in.

    Both halves are bounded: the word count is built from ``LEN``, so a huge
    length would ask the probe for an enormous read, and a range that runs past
    the top of the 32-bit address space cannot exist on this target. The range
    check uses the rounded-up word span, because that is what ``mem32`` reads.
    """
    address_text, separator, length_text = str(spec).partition(":")
    if not separator:
        raise UsageError(
            f"--read expects ADDR:LEN (for example 0x20000000:16), got {spec!r}"
        )
    try:
        address = int(address_text, 0)
        length = int(length_text, 0)
    except ValueError as exc:
        raise UsageError(
            f"--read expects numeric ADDR:LEN (for example 0x20000000:16), "
            f"got {spec!r}"
        ) from exc
    if address < 0:
        raise UsageError(f"--read address must not be negative, got {spec!r}")
    if length <= 0:
        raise UsageError(f"--read length must be positive, got {spec!r}")
    if address >= ADDRESS_SPACE_LIMIT:
        raise UsageError(
            f"--read address must be below 0x{ADDRESS_SPACE_LIMIT:x}, "
            f"got {spec!r}"
        )
    if length > MAX_READ_LENGTH:
        raise UsageError(
            f"--read length must not exceed {MAX_READ_LENGTH} bytes, "
            f"got {spec!r}"
        )
    span = ((length + 3) // 4) * 4
    if address + span > ADDRESS_SPACE_LIMIT:
        raise UsageError(
            f"--read range 0x{address:x}..0x{address + span:x} runs past "
            f"the address space; got {spec!r}"
        )
    return address, length


def build_probe_commands(
    *,
    halt: bool = False,
    regs: bool = False,
    reads: Optional[Iterable[str]] = None,
    reset: bool = False,
) -> List[str]:
    """Build the J-Link command lines for the requested actions.

    Order is ``halt`` -> ``regs`` -> ``read`` -> ``reset``: observations see
    the state the user asked about, and the reset (if any) happens after them.
    ``--halt`` keeps the core halted after a reset; without it the reset ends
    by letting the core run, the same way the test framework's reset does.
    """
    commands: List[str] = []
    if halt:
        commands.append("h")
    if regs:
        commands.append("regs")
    for spec in reads or []:
        address, length = parse_read_spec(spec)
        words = (length + 3) // 4
        commands.append(f"mem32 0x{address:x} {words}")
    if reset:
        commands.append("r")
        if not halt:
            commands.extend(["Sleep 500", "g"])
    return commands


def run_probe(
    device: str,
    *,
    jlink_exe: str,
    speed: int = 4000,
    serial: Optional[str] = None,
    interface: str = "SWD",
    commands: Iterable[str] = (),
    script_path: Optional[str] = None,
    transport_factory: Optional[Callable[..., object]] = None,
) -> str:
    """Connect and run the probe actions, returning the J-Link transcript.

    ``script_path`` is an escape hatch: it is run verbatim, with no preamble
    prepended, because a hand-written ``.jlink`` file owns its own session.
    """
    if transport_factory is None:
        from .transport import jlink_transport

        transport_factory = jlink_transport

    transport = transport_factory(
        device=device,
        jlink_exe=jlink_exe,
        speed=speed,
        interface=interface,
        serial=serial,
    )

    try:
        if script_path:
            return transport.run_script_file(script_path)
        lines = list(transport.preamble()) + list(commands) + ["exit"]
        return transport.run_script(lines, "probe")
    except DebugError:
        raise
    except Exception as exc:
        # TransportError already ends with the probe's own output, which is the
        # only part worth reading; keep the tail rather than the invocation.
        from .transport import tail

        raise DebugError(tail(_reason(exc))) from exc


def _reason(error: BaseException) -> str:
    message = str(error).strip()
    return message or error.__class__.__name__
