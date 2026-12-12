# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""The on-disk record of debug leases.

A debug lease lives on the Lab Agent, but the client has to remember which
board it holds between invocations: ``sdk.py debug`` is a fresh process every
time, and a lease left behind by one run is what lets the next one pick the same
board back up without waiting for the agent's TTL to expire.

The file holds no secret -- the agent has no authentication for debug routes --
so it is plain JSON under ``~/.sifli``. Entries are keyed by agent URL and
testbed id, because two agents may expose the same board name and the two leases
are unrelated.
"""

from __future__ import annotations

import getpass
import json
import os
import socket
import tempfile
from contextlib import contextmanager
from dataclasses import dataclass
from typing import Any
from typing import Dict
from typing import Iterator
from typing import Optional

from .errors import DebugError

STATE_VERSION = 1

STATE_FILENAME = "debug-leases.json"


class StateError(DebugError):
    """The lease state file exists but cannot be understood."""


def state_path() -> str:
    """Where the lease state lives: ``~/.sifli/debug-leases.json``."""
    return os.path.join(os.path.expanduser("~"), ".sifli", STATE_FILENAME)


def _lock_path(path: str) -> str:
    return path + ".lock"


def holder_name() -> str:
    """A stable name for this user on this machine.

    It has to survive process restarts -- the agent keys the lease on it -- so
    it is derived from the login and the host name, not from a pid or a random
    token. ``SIFLI_DEBUG_HOLDER`` overrides it for a shared account or a CI job
    that must be distinguishable.
    """
    override = os.environ.get("SIFLI_DEBUG_HOLDER")
    if override and override.strip():
        return override.strip()

    try:
        user = getpass.getuser()
    except Exception:  # noqa: BLE001 - no passwd entry on some minimal hosts
        user = "unknown"
    try:
        host = socket.gethostname()
    except Exception:  # noqa: BLE001 - hostname can fail in odd containers
        host = "unknown"
    return f"{user}@{host}"


def lease_key(agent_url: str, testbed: str) -> str:
    """The key for one (agent, testbed) pair: the same board name on two
    agents is two leases."""
    return f"{normalize_agent_url(agent_url)}|{testbed}"


def normalize_agent_url(agent_url: str) -> str:
    return str(agent_url).strip().rstrip("/")


@dataclass
class LeaseRecord:
    """What the client remembers about one debug lease."""

    agent_url: str
    testbed: str
    holder: str
    expires_at: Optional[float] = None
    expected_program: Optional[Dict[str, Any]] = None

    def to_mapping(self) -> Dict[str, Any]:
        return {
            "agent_url": self.agent_url,
            "testbed": self.testbed,
            "holder": self.holder,
            "expires_at": self.expires_at,
            "expected_program": self.expected_program,
        }

    @classmethod
    def from_mapping(cls, data: Any) -> Optional["LeaseRecord"]:
        if not isinstance(data, dict):
            return None
        agent_url = data.get("agent_url")
        testbed = data.get("testbed")
        holder = data.get("holder")
        if not isinstance(agent_url, str) or not agent_url.strip():
            return None
        if not isinstance(testbed, str) or not testbed.strip():
            return None
        if not isinstance(holder, str) or not holder.strip():
            return None

        expires_at = data.get("expires_at")
        if isinstance(expires_at, bool) or not isinstance(expires_at, (int, float)):
            expires_at = None

        program = data.get("expected_program")
        expected_program = program if isinstance(program, dict) else None

        return cls(
            agent_url=normalize_agent_url(agent_url),
            testbed=testbed.strip(),
            holder=holder.strip(),
            expires_at=float(expires_at) if expires_at is not None else None,
            expected_program=expected_program,
        )


LeaseMap = Dict[str, LeaseRecord]


def _invalid_record_reason(entry: Any) -> str:
    if not isinstance(entry, dict):
        return f"expected an object, got {type(entry).__name__}"
    for field in ("agent_url", "testbed", "holder"):
        value = entry.get(field)
        if not isinstance(value, str) or not value.strip():
            return f"{field} is missing or empty"
    return "unknown"


def load_state(path: Optional[str] = None) -> LeaseMap:
    """Read the state file; a missing file is an empty state.

    A file that exists but cannot be parsed is **not** treated as empty: doing
    so would silently discard every recorded firmware baseline. It is reported
    instead, with the path, so the operator can fix or delete it. The same
    applies to one invalid record: skipping it on load would let the next save
    rewrite the file without it, losing that board's baseline for good.
    """
    path = path or state_path()
    try:
        with open(path, "r", encoding="utf-8") as handle:
            document = json.load(handle)
    except FileNotFoundError:
        return {}
    except OSError as exc:
        raise StateError(f"cannot read the debug lease state {path}: {exc}") from exc
    except (UnicodeDecodeError, ValueError) as exc:
        raise StateError(
            f"the debug lease state {path} is not valid JSON ({exc}); fix or "
            "delete the file"
        ) from exc

    if not isinstance(document, dict) or not isinstance(document.get("leases"), dict):
        raise StateError(
            f"the debug lease state {path} has no \"leases\" object; fix or "
            "delete the file"
        )

    leases: LeaseMap = {}
    for key, entry in document["leases"].items():
        record = LeaseRecord.from_mapping(entry)
        if record is None:
            raise StateError(
                f"the debug lease state {path} has an invalid record {key!r} "
                f"({_invalid_record_reason(entry)}); fix or delete the file"
            )
        leases[str(key)] = record
    return leases


def save_state(leases: LeaseMap, path: Optional[str] = None) -> None:
    """Write the state atomically, so a crash cannot leave half a JSON file."""
    path = path or state_path()
    directory = os.path.dirname(path) or "."
    os.makedirs(directory, exist_ok=True)

    document = {
        "version": STATE_VERSION,
        "leases": {
            key: record.to_mapping() for key, record in sorted(leases.items())
        },
    }
    # A unique temporary name: two processes may save at once (with the lock
    # held, only one does, but a crashed writer's leftover must not collide).
    descriptor, temporary = tempfile.mkstemp(
        prefix=os.path.basename(path) + ".", suffix=".tmp", dir=directory
    )
    try:
        with os.fdopen(descriptor, "w", encoding="utf-8") as handle:
            json.dump(document, handle, indent=2, sort_keys=True)
            handle.write("\n")
        os.replace(temporary, path)
    except Exception:
        try:
            os.unlink(temporary)
        except OSError:
            pass
        raise


def _acquire_lock(handle) -> None:
    if os.name == "nt":  # pragma: no cover - exercised on Windows CI
        import msvcrt

        handle.seek(0)
        if os.fstat(handle.fileno()).st_size == 0:
            handle.write(b"\0")
            handle.flush()
        handle.seek(0)
        msvcrt.locking(handle.fileno(), msvcrt.LK_LOCK, 1)
    else:
        import fcntl

        fcntl.flock(handle.fileno(), fcntl.LOCK_EX)


def _release_lock(handle) -> None:
    if os.name == "nt":  # pragma: no cover - exercised on Windows CI
        import msvcrt

        handle.seek(0)
        msvcrt.locking(handle.fileno(), msvcrt.LK_UNLCK, 1)
    else:
        import fcntl

        fcntl.flock(handle.fileno(), fcntl.LOCK_UN)


@contextmanager
def locked_state(path: Optional[str] = None) -> Iterator[LeaseMap]:
    """Hold the cross-process lock and yield the state as it is inside it.

    Read-modify-write has to happen under one lock: two ``sdk.py debug``
    invocations otherwise rewrite each other's records from a stale snapshot.
    The lock lives in a sibling ``.lock`` file because the state file itself is
    replaced atomically and a lock on the replaced file would protect nothing.
    """
    path = path or state_path()
    directory = os.path.dirname(path) or "."
    os.makedirs(directory, exist_ok=True)

    with open(_lock_path(path), "a+b") as handle:
        _acquire_lock(handle)
        try:
            yield load_state(path)
        finally:
            _release_lock(handle)


def update_lease(record: LeaseRecord, path: Optional[str] = None) -> None:
    """Merge one record into the state file under the lock.

    Reloading inside the lock is what preserves records another process wrote
    between this command's first read and its save.
    """
    with locked_state(path) as leases:
        upsert(leases, record)
        save_state(leases, path)


def discard_lease(agent_url: str, testbed: str, path: Optional[str] = None) -> bool:
    """Remove one record under the lock, preserving every other record."""
    with locked_state(path) as leases:
        removed = discard(leases, agent_url, testbed)
        if removed:
            save_state(leases, path)
        return removed


def upsert(leases: LeaseMap, record: LeaseRecord) -> LeaseMap:
    leases[lease_key(record.agent_url, record.testbed)] = record
    return leases


def discard(leases: LeaseMap, agent_url: str, testbed: str) -> bool:
    return leases.pop(lease_key(agent_url, testbed), None) is not None
