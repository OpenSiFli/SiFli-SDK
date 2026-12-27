# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Shared local/remote option guards and Lab Agent lease helpers.

Remote ``sdk.py ppk`` and ``sdk.py la`` commands reuse the exact same debug
lease store and URL policy as ``sdk.py debug``, so one developer can run
``debug console``, ``ppk measure``, and ``la capture`` against the same board
without fighting over ownership.
"""

from __future__ import annotations

from contextlib import contextmanager
from typing import Any
from typing import Callable
from typing import Dict
from typing import Iterator
from typing import Mapping
from typing import Optional
from typing import Tuple

from sdk_py_actions.errors import UsageError

from .errors import InstrumentCliError

DEFAULT_TTL = 1800


def check_remote_local_options(
    agent_url: Optional[str],
    *,
    local_flags: Optional[Mapping[str, Any]] = None,
    remote_flags: Optional[Mapping[str, Any]] = None,
) -> None:
    """Refuse options that belong to the opposite execution mode."""
    if agent_url:
        for flag, value in (local_flags or {}).items():
            if value:
                raise UsageError(f"{flag} is local-only and cannot be used with --agent-url")
        return
    for flag, value in (remote_flags or {}).items():
        if value:
            raise UsageError(f"{flag} requires --agent-url")


def _testbed_wires_fixture(entry: Mapping[str, Any], fixture_name: str) -> bool:
    fixtures = entry.get("fixtures")
    if not isinstance(fixtures, list):
        return False
    for item in fixtures:
        spec = item.get("spec") if isinstance(item, Mapping) else item
        name = str(spec).split(":", 1)[0].strip()
        if name == fixture_name:
            return True
    return False


def resolve_info_testbed(
    agent_url: str,
    fixture_name: str,
    platform: Optional[str] = None,
    testbed_id: Optional[str] = None,
    *,
    allow_remote: bool = False,
    debug_client_factory: Optional[Callable[..., Any]] = None,
) -> Tuple[str, Dict[str, Any]]:
    """Select one testbed for an ungated ``info`` query (takes no lease)."""
    from sdk_py_actions.debug import remote as debug_remote

    if platform and testbed_id:
        raise UsageError(
            "give --platform or --testbed-id, not both: one selects by name, "
            "the other pins an exact board"
        )
    client = (
        debug_client_factory(agent_url, allow_remote=allow_remote)
        if debug_client_factory is not None
        else debug_remote.make_client(agent_url, allow_remote=allow_remote)
    )
    entries = [entry for entry in client.testbeds() if isinstance(entry, dict)]
    if not entries:
        raise InstrumentCliError(f"Lab Agent at {agent_url} reports no testbeds")

    if testbed_id:
        for entry in entries:
            if str(entry.get("id", "")) == testbed_id:
                return testbed_id, entry
        known = ", ".join(str(entry.get("id", "")) for entry in entries)
        raise InstrumentCliError(
            f'agent has no testbed "{testbed_id}" (it has: {known})'
        )

    if platform:
        matches = [
            entry for entry in entries if str(entry.get("platform", "")) == platform
        ]
        if not matches:
            platforms = sorted(
                {str(entry.get("platform", "")) for entry in entries if entry.get("platform")}
            )
            raise InstrumentCliError(
                f'agent has no testbed on platform "{platform}" '
                f"(it has: {', '.join(platforms) or 'none'})"
            )
        wired = [entry for entry in matches if _testbed_wires_fixture(entry, fixture_name)]
        chosen = wired[0] if wired else matches[0]
        return str(chosen.get("id", "")), chosen

    wired = [entry for entry in entries if _testbed_wires_fixture(entry, fixture_name)]
    if len(wired) == 1:
        return str(wired[0].get("id", "")), wired[0]
    if not wired and len(entries) == 1:
        return str(entries[0].get("id", "")), entries[0]

    candidates = wired or entries
    ids = ", ".join(str(entry.get("id", "")) for entry in candidates)
    raise UsageError(
        f"multiple testbeds match; pass --testbed-id or --platform (candidates: {ids})"
    )


def open_leased_target(
    agent_url: str,
    platform: Optional[str],
    testbed_id: Optional[str],
    *,
    ttl: int = DEFAULT_TTL,
    accept_firmware_change: bool = False,
    allow_remote: bool = False,
    warn: Optional[Callable[[str], None]] = None,
    debug_client_factory: Optional[Callable[..., Any]] = None,
    lab_client_factory: Optional[Callable[..., Any]] = None,
    timeout: float = 60.0,
) -> Tuple[Any, Any, Any]:
    """Acquire/renew the shared debug lease and return ``(debug_client, target, lab_client)``."""
    from lab.runner.agent_client import LabAgentClient
    from sdk_py_actions.debug import remote as debug_remote
    from sdk_py_actions.debug import state as debug_state

    if platform and testbed_id:
        raise UsageError(
            "give --platform or --testbed-id, not both: one selects by name, "
            "the other pins an exact board"
        )
    debug_client = (
        debug_client_factory(agent_url, allow_remote=allow_remote)
        if debug_client_factory is not None
        else debug_remote.make_client(agent_url, allow_remote=allow_remote)
    )
    target = debug_remote.prepare_target(
        debug_client,
        platform,
        testbed_id,
        debug_state.holder_name(),
        ttl=ttl,
        accept_firmware_change=accept_firmware_change,
        warn=warn,
    )
    lab_client = (
        lab_client_factory(debug_client.base_url, timeout=timeout)
        if lab_client_factory is not None
        else LabAgentClient(debug_client.base_url, timeout=timeout)
    )
    return debug_client, target, lab_client


@contextmanager
def lease_heartbeat(
    debug_client: Any,
    target: Any,
    ttl: int,
    warn: Optional[Callable[[str], None]] = None,
) -> Iterator[None]:
    """Keep the shared debug lease alive during a blocking capture."""
    from sdk_py_actions.debug.remote import LeaseHeartbeat

    heartbeat = LeaseHeartbeat(debug_client, target, ttl, warn=warn).start()
    try:
        yield
    finally:
        heartbeat.stop()
