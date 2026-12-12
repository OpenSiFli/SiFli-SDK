# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""The remote side of ``sdk.py debug``: selection, leases and firmware identity.

This module is the bridge between the CLI and a Lab Agent's ``/debug/*`` routes.
It owns the decisions that are the client's to make -- which board, whether the
firmware is the one the user expects, and how long the lease must cover the
command -- while the agent owns the hardware.
"""

from __future__ import annotations

import math
import threading
import urllib.parse
from dataclasses import dataclass
from dataclasses import field
from typing import Any
from typing import Callable
from typing import Dict
from typing import Iterable
from typing import List
from typing import Optional

from sdk_py_actions.errors import UsageError

from . import state as lease_state
from .agent import DEFAULT_TIMEOUT
from .agent import AgentDebugClient
from .agent import AgentError
from .errors import DebugError

#: Default lease lifetime. Long enough for a bench session, short enough that a
#: forgotten lease does not hold a board for the rest of the day.
DEFAULT_TTL = 1800

#: How many seconds before a long capture ends the lease should still be valid.
TTL_MARGIN = 60

LOOPBACK_HOSTS = frozenset({"127.0.0.1", "::1", "localhost"})


def make_client(
    agent_url: str,
    allow_remote: bool = False,
    timeout: float = DEFAULT_TIMEOUT,
) -> AgentDebugClient:
    """Validate the URL policy and build the client.

    The non-loopback check is deliberately local: an unauthenticated remote
    control plane is only acceptable when the operator says so, and failing
    before the first request gives a clearer message than the agent's own 403.
    """
    parts = urllib.parse.urlsplit(str(agent_url))
    if parts.scheme not in ("http", "https") or not parts.hostname:
        raise UsageError(
            f"--agent-url must be an http(s) URL (for example "
            f"http://127.0.0.1:8760), got {agent_url!r}"
        )
    if parts.hostname not in LOOPBACK_HOSTS and not allow_remote:
        raise UsageError(
            f"--agent-url points at a non-loopback host ({parts.hostname}); "
            "pass --allow-remote-debug, and enable runner.debug.allow_remote "
            "on the agent, to permit it"
        )
    return AgentDebugClient(str(agent_url), timeout=timeout)


# -- testbed selection -------------------------------------------------------


def _lease_holder(entry: Dict[str, Any]) -> Optional[str]:
    lease = entry.get("debug_lease")
    if isinstance(lease, dict):
        holder = lease.get("holder")
        if isinstance(holder, str) and holder:
            return holder
    return None


def _is_free(entry: Dict[str, Any], holder: str) -> bool:
    if entry.get("busy"):
        return False
    leased_by = _lease_holder(entry)
    return leased_by is None or leased_by == holder


def _blocked_reason(entry: Dict[str, Any]) -> str:
    if entry.get("busy"):
        owner = entry.get("holder") or "another session"
        return f'busy (held by "{owner}")'
    lease = entry.get("debug_lease")
    if isinstance(lease, dict) and lease.get("holder"):
        remaining = lease.get("expires_in")
        suffix = f", {float(remaining):.0f}s left" if isinstance(remaining, (int, float)) else ""
        return f'debug lease held by "{lease["holder"]}"{suffix}'
    return "busy"


def select_testbed(
    testbeds: Iterable[Dict[str, Any]],
    platform: Optional[str],
    testbed_id: Optional[str],
    holder: str,
    *,
    preferred_ids: Optional[Iterable[str]] = None,
) -> Dict[str, Any]:
    """Pick the one board a command will drive, or explain why it cannot.

    ``--testbed-id`` is exact; ``--platform`` matches the name literally (the
    same rule ``sdk.py test run -p`` uses) and takes the first free board. A
    board held by anyone else -- a test run or another debug client -- is never
    taken, and a platform with no free board is an error that names every
    candidate rather than a guess.

    ``preferred_ids`` names boards this holder already used on this agent. A
    free preferred board wins over an earlier free candidate, so a repeated
    ``--platform`` command stays on the board whose firmware baseline it
    recorded instead of drifting to another one. A preferred board that is not
    free is skipped like any other.
    """
    entries = [entry for entry in testbeds if isinstance(entry, dict)]
    known_ids = [str(entry.get("id", "")) for entry in entries]

    if platform and testbed_id:
        raise UsageError(
            "give --platform or --testbed-id, not both: one selects by name, "
            "the other pins an exact board"
        )

    if testbed_id:
        matches = [entry for entry in entries if str(entry.get("id", "")) == testbed_id]
        if not matches:
            raise DebugError(
                f'agent has no testbed "{testbed_id}" '
                f"(it has: {', '.join(filter(None, known_ids)) or 'none'})"
            )
        entry = matches[0]
        if not _is_free(entry, holder):
            raise DebugError(
                f'testbed "{testbed_id}" is not available: {_blocked_reason(entry)}'
            )
        return entry

    if not platform:
        raise UsageError(
            "give --platform <name> or --testbed-id <id> to choose a testbed "
            "on the Lab Agent"
        )

    candidates = [
        entry for entry in entries if str(entry.get("platform", "")) == platform
    ]
    if not candidates:
        platforms = sorted(
            {str(entry.get("platform", "")) for entry in entries if entry.get("platform")}
        )
        raise DebugError(
            f'agent has no testbed on platform "{platform}" '
            f"(it has: {', '.join(platforms) or 'none'})"
        )

    free = [entry for entry in candidates if _is_free(entry, holder)]
    if not free:
        details = "; ".join(
            f'{entry.get("id", "?")}: {_blocked_reason(entry)}' for entry in candidates
        )
        raise DebugError(
            f'all {len(candidates)} testbed(s) on platform "{platform}" are '
            f"unavailable ({details})"
        )
    if preferred_ids is not None:
        free_by_id = {str(entry.get("id", "")): entry for entry in free}
        for preferred in preferred_ids:
            entry = free_by_id.get(str(preferred))
            if entry is not None:
                return entry
    return free[0]


def choose_listed_testbed(
    testbeds: Iterable[Dict[str, Any]],
    platform: Optional[str],
    testbed_id: Optional[str],
    holder: str,
    *,
    preferred_ids: Optional[Iterable[str]] = None,
) -> Dict[str, Any]:
    """Select for ``binding --open``: a filter may still name one board.

    When the listing has exactly one testbed, ``--open`` may use it without a
    selector; with several, the user has to say which one, because opening all
    of them would silently lease and drive the wrong bench. A selector uses the
    same preference rule as the per-board commands, so ``--open`` also stays on
    the board recorded for this holder.
    """
    entries = [entry for entry in testbeds if isinstance(entry, dict)]
    if testbed_id or platform:
        return select_testbed(
            entries,
            platform,
            testbed_id,
            holder,
            preferred_ids=preferred_ids,
        )
    if len(entries) == 1:
        entry = entries[0]
        if not _is_free(entry, holder):
            raise DebugError(
                f'testbed "{entry.get("id", "?")}" is not available: '
                f"{_blocked_reason(entry)}"
            )
        return entry
    ids = ", ".join(str(entry.get("id", "")) for entry in entries) or "none"
    raise UsageError(
        "--open needs --testbed-id or --platform to choose a testbed; the "
        f"agent lists: {ids}"
    )


# -- firmware identity -------------------------------------------------------


def program_identity(program: Any) -> Optional[Any]:
    """The identity kind and value a ``program`` record carries, if any.

    This is a presence test, not the comparison: it answers whether a record
    identifies an image at all. Two records are compared with
    :func:`program_matches`, because a hash and a token are not directly
    comparable.
    """
    if not isinstance(program, dict):
        return None
    sha = program.get("sha256")
    if isinstance(sha, str) and sha:
        return ("sha256", sha.lower())
    token = program.get("token")
    if isinstance(token, str) and token:
        return ("token", token)
    return None


def _identity_value(program: Dict[str, Any], field: str) -> Optional[str]:
    value = program.get(field)
    if isinstance(value, str) and value:
        return value
    return None


def program_matches(expected: Any, current: Any) -> Optional[bool]:
    """Whether two ``program`` records describe the same image.

    Compare by content hash when both sides carry one, otherwise by upload
    token when both do. ``None`` means the answer is unknown: one side has no
    identity (or is not a record at all), so claiming either equality or a
    change would be a guess.
    """
    if not isinstance(expected, dict) or not isinstance(current, dict):
        return None
    expected_sha = _identity_value(expected, "sha256")
    current_sha = _identity_value(current, "sha256")
    if expected_sha is not None and current_sha is not None:
        return expected_sha.lower() == current_sha.lower()
    expected_token = _identity_value(expected, "token")
    current_token = _identity_value(current, "token")
    if expected_token is not None and current_token is not None:
        return expected_token == current_token
    return None


def describe_program(program: Any) -> str:
    if not isinstance(program, dict):
        return "unknown"
    token = str(program.get("token") or "")
    sha = str(program.get("sha256") or "")
    source = str(program.get("source") or "")
    parts = []
    if token:
        parts.append(f"token {token[:12]}")
    if sha:
        parts.append(f"sha256 {sha[:12]}")
    if source:
        parts.append(f"source {source}")
    return ", ".join(parts) or "unknown"


def _compare_program(
    testbed_id: str,
    expected: Optional[Dict[str, Any]],
    current: Any,
    accept_change: bool,
    warnings: List[str],
) -> Optional[Dict[str, Any]]:
    """Return the expected program to remember after this acquisition."""
    if expected is None:
        if current is None:
            warnings.append(
                f'firmware on "{testbed_id}" is unknown (the agent has no '
                "record); continuing without a baseline"
            )
            return None
        return current

    if current is None:
        warnings.append(
            f'firmware on "{testbed_id}" is unknown now; keeping the expected '
            "image for the next comparison"
        )
        return expected

    match = program_matches(expected, current)
    if match is True:
        return expected

    if match is None:
        expected_identity = program_identity(expected)
        current_identity = program_identity(current)
        if expected_identity is None or current_identity is None:
            # At least one record does not identify an image. Treating two
            # anonymous records as equal would silently accept a different
            # firmware as the baseline.
            warnings.append(
                f'firmware identity is missing on "{testbed_id}" (current: '
                f"{describe_program(current)}, expected: "
                f"{describe_program(expected)}); continuing without a baseline"
            )
            if current_identity is None:
                return expected
            return current
        # Both identify an image, but by different kinds (a hash on one side,
        # a token on the other), so there is nothing to compare. The current
        # record becomes the baseline both sides can compare against next time.
        warnings.append(
            f'firmware identities on "{testbed_id}" are not comparable '
            f"(expected {describe_program(expected)}, current "
            f"{describe_program(current)}); taking the current record as the "
            "new baseline"
        )
        return current

    if accept_change:
        warnings.append(
            f'accepted firmware change on "{testbed_id}": now '
            f"{describe_program(current)}, was {describe_program(expected)}"
        )
        return current

    raise DebugError(
        f'firmware on "{testbed_id}" is not the expected image: current is '
        f"{describe_program(current)}, expected {describe_program(expected)}. "
        "Pass --accept-firmware-change to accept the current firmware."
    )


# -- leases ------------------------------------------------------------------


@dataclass
class RemoteTarget:
    """The board a command is about to drive, with its live lease."""

    agent_url: str
    testbed_id: str
    platform: str
    holder: str
    record: lease_state.LeaseRecord
    #: Seconds the agent granted the lease for, as reported by the most recent
    #: lease/renew response. The requested TTL is not a safe substitute: the
    #: agent caps a lease (8 h), so a larger request would renew too late.
    expires_in: Optional[float] = None
    warnings: List[str] = field(default_factory=list)


def prepare_target(
    client: AgentDebugClient,
    platform: Optional[str],
    testbed_id: Optional[str],
    holder: str,
    ttl: int = DEFAULT_TTL,
    accept_firmware_change: bool = False,
    warn: Optional[Callable[[str], None]] = None,
) -> RemoteTarget:
    """Select the board, check its firmware and take/renew the lease.

    Reusing the persisted lease is what makes repeated invocations land on the
    same board: the agent extends it for the holder that already owns it.
    """
    warn = warn or (lambda message: None)
    testbeds = client.testbeds()
    # Load the state before choosing the board: a record for this holder on
    # this agent marks the board a repeated --platform command should keep
    # using, instead of drifting to another board and re-baselining there.
    leases = lease_state.load_state()
    preferred_ids = [
        record.testbed
        for record in leases.values()
        if record.holder == holder
        and record.agent_url == lease_state.normalize_agent_url(client.base_url)
    ]
    entry = select_testbed(
        testbeds, platform, testbed_id, holder, preferred_ids=preferred_ids
    )
    testbed = str(entry.get("id", ""))

    warnings: List[str] = []
    record = leases.get(lease_state.lease_key(client.base_url, testbed))
    if record is not None and record.holder != holder:
        live = entry.get("debug_lease")
        if live is None:
            # The agent has no live lease, so the local record is stale (an old
            # login, or a lease that expired). Re-baseline instead of locking
            # this user out of a free board.
            warnings.append(
                f'ignoring a recorded lease on "{testbed}" held by '
                f'"{record.holder}"; the agent has none, so it is replaced'
            )
            record = None
        else:
            raise DebugError(
                f'local state remembers a debug lease on "{testbed}" held by '
                f'"{record.holder}", not by "{holder}"; run '
                f'`sdk.py debug release --testbed-id "{testbed}"` from that '
                "holder, or wait for the lease to expire"
            )

    payload = _take_or_renew(client, testbed, holder, ttl, renew=record is not None)

    # Compare the firmware under the agent's lock. The listing above may
    # predate the lease, and the board may have changed hands in between, so
    # the lease response is the authoritative current image.
    current = payload["program"] if "program" in payload else entry.get("program")
    try:
        expected = _compare_program(
            testbed,
            record.expected_program if record is not None else None,
            current,
            accept_firmware_change,
            warnings,
        )
    except DebugError:
        # Refusing the firmware must not leave a lease held on that board.
        try:
            client.release(testbed, holder)
        except Exception as exc:  # noqa: BLE001 - best effort; report the mismatch
            warn(
                f'could not release the debug lease on "{testbed}" after '
                f"refusing the firmware: {exc}"
            )
        raise

    new_record = lease_state.LeaseRecord(
        agent_url=client.base_url,
        testbed=testbed,
        holder=holder,
        expires_at=_expires_at(payload),
        expected_program=expected,
    )
    try:
        # Reload under the lock and merge only this record: another command may
        # have recorded a second board in the meantime.
        lease_state.update_lease(new_record)
    except OSError as exc:
        if record is None:
            # This call took a new lease and the record that `debug release`
            # would use to find it was never written. Give it back now, or the
            # board stays held for the whole TTL with no way to return it.
            try:
                client.release(testbed, holder)
            except Exception as release_exc:  # noqa: BLE001 - best effort
                raise DebugError(
                    "the debug lease was taken on the agent, but the local "
                    f"state file could not be written ({exc}); releasing "
                    f'"{testbed}" failed too ({release_exc}), so it stays held '
                    "until the lease expires"
                ) from exc
            raise DebugError(
                "the debug lease was taken on the agent, but the local state "
                f"file could not be written ({exc}); the lease on "
                f'"{testbed}" was released'
            ) from exc
        # A renewed lease belongs to an earlier session and its record is still
        # in the file, so `debug release` can still return it.
        raise DebugError(
            "the debug lease was renewed on the agent, but the local state "
            f"file could not be written: {exc}"
        ) from exc

    for message in warnings:
        warn(message)
    return RemoteTarget(
        agent_url=client.base_url,
        testbed_id=testbed,
        platform=str(entry.get("platform", "")),
        holder=holder,
        record=new_record,
        expires_in=_expires_in(payload),
        warnings=warnings,
    )


def _take_or_renew(
    client: AgentDebugClient,
    testbed: str,
    holder: str,
    ttl: int,
    *,
    renew: bool,
) -> Dict[str, Any]:
    if not renew:
        return client.lease(testbed, holder, ttl)
    try:
        return client.renew(testbed, holder, ttl)
    except AgentError as error:
        # The lease expired (or the agent restarted): acquiring it fresh is
        # exactly what the holder wants, and the 409 says so unambiguously.
        if error.status == 409 and "no debug lease" in str(error):
            return client.lease(testbed, holder, ttl)
        raise


def _expires_at(payload: Dict[str, Any]) -> Optional[float]:
    value = payload.get("expires_at")
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    value = float(value)
    if not math.isfinite(value):
        return None
    return value


def _expires_in(payload: Dict[str, Any]) -> Optional[float]:
    """The lease lifetime the agent actually granted, if it is usable.

    A non-finite or non-positive value is discarded: half of an infinite
    lifetime is an infinite ``Event.wait`` timeout, which raises and silently
    ends the heartbeat thread.
    """
    value = payload.get("expires_in")
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    value = float(value)
    if not math.isfinite(value) or value <= 0:
        return None
    return value


class LeaseHeartbeat:
    """Renew a lease in the background while a long command runs.

    The agent only extends a lease on request, so a capture longer than the TTL
    would otherwise have its board taken over mid-read. One renewal failure is
    reported and ends the heartbeat; the command itself keeps capturing what it
    was asked for.
    """

    def __init__(
        self,
        client: AgentDebugClient,
        target: RemoteTarget,
        ttl: int,
        warn: Optional[Callable[[str], None]] = None,
        interval: Optional[float] = None,
        wait: Optional[Callable[[float], bool]] = None,
    ) -> None:
        self._client = client
        self._target = target
        self._ttl = int(ttl)
        self._warn = warn or (lambda message: None)
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self.error: Optional[BaseException] = None
        # Both are injection seams for a test: production uses the TTL-derived
        # interval and Event.wait; a test needs neither real time nor a thread.
        self._interval = interval
        self._wait = wait or self._stop.wait

    @property
    def interval(self) -> float:
        if self._interval is not None:
            return float(self._interval)
        # The granted lifetime, not the requested TTL: the agent caps a lease,
        # so half of an uncapped request would renew after it already expired.
        if self._target.expires_in is not None:
            return max(2.0, self._target.expires_in / 2.0)
        return max(2.0, self._ttl / 2.0)

    def start(self) -> "LeaseHeartbeat":
        self._thread = threading.Thread(
            target=self._run, name="debug-lease-heartbeat", daemon=True
        )
        self._thread.start()
        return self

    def stop(self) -> None:
        self._stop.set()
        thread = self._thread
        if thread is not None:
            thread.join(timeout=5.0)

    def _tick(self) -> bool:
        """Renew once; return False (after warning) when the lease is lost."""
        try:
            payload = self._client.renew(
                self._target.testbed_id, self._target.holder, self._ttl
            )
        except Exception as exc:  # noqa: BLE001 - reported, then stops
            self.error = exc
            self._warn(
                f"debug lease renewal failed; the agent may take the board "
                f"back: {exc}"
            )
            return False
        self._target.record.expires_at = _expires_at(payload)
        self._target.expires_in = _expires_in(payload)
        return True

    def _run(self) -> None:
        while not self._wait(self.interval):
            if not self._tick():
                return


def effective_ttl(ttl: int, seconds: Optional[float]) -> int:
    """Make the lease cover a capture that runs longer than its TTL."""
    if seconds is None:
        return int(ttl)
    return max(int(ttl), int(seconds) + TTL_MARGIN)


# -- console channel ---------------------------------------------------------


class RemoteConsoleSession:
    """One console on the agent, addressed through the cursor protocol."""

    def __init__(
        self,
        client: AgentDebugClient,
        testbed: str,
        console: str,
        holder: str,
    ) -> None:
        self._client = client
        self.testbed = testbed
        self.console = console
        self.holder = holder
        self.cursor = 0

    def open(self) -> None:
        self._client.console(
            self.testbed, self.console, self.holder, "open"
        )
        # Cursor 0 asks for the retained transcript. A fresh stream has none;
        # if a previous client was killed without closing the stream, the agent
        # still holds it and this first read replays the old lines. The route
        # has no "already open" signal, so there is nothing better to do here.
        self.cursor = 0

    def close(self) -> None:
        self._client.console(self.testbed, self.console, self.holder, "close")

    def read(self, timeout: float) -> str:
        payload = self._client.console(
            self.testbed,
            self.console,
            self.holder,
            "read",
            cursor=self.cursor,
            timeout=timeout,
        )
        data = payload.get("data", "")
        cursor = payload.get("cursor", self.cursor)
        if isinstance(cursor, int) and not isinstance(cursor, bool) and cursor >= 0:
            self.cursor = cursor
        return data if isinstance(data, str) else str(data)

    def send_line(self, line: str) -> None:
        self._client.console(
            self.testbed, self.console, self.holder, "write", data=line + "\r\n"
        )


# -- output ------------------------------------------------------------------


def format_memory(address: int, data: bytes) -> str:
    """Render a memory read in the shape J-Link's ``mem32`` prints.

    The local probe path shows the commander's own output; the remote route
    returns bytes, so this keeps both readable the same way: one line per four
    32-bit words, little-endian, address first.
    """
    lines: List[str] = []
    for offset in range(0, len(data), 16):
        chunk = data[offset : offset + 16]
        words = []
        for start in range(0, len(chunk), 4):
            word = chunk[start : start + 4]
            value = int.from_bytes(word.ljust(4, b"\0"), "little")
            words.append(f"{value:08X}")
        lines.append(f"{address + offset:08X} = {' '.join(words)}")
    return "\n".join(lines)
