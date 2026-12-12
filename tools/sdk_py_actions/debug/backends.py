# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""The two execution backends behind ``sdk.py debug``.

``--agent-url`` decides *who* touches the hardware, not what the command means.
Each backend performs the same operations -- enumerate ports, open-check a
board, capture a console, talk to a probe -- over its own channel: this machine
through :mod:`lab_agent.transport`, or a Lab Agent through its ``/debug/*``
routes and a debug lease.

The capture loop and output formatting are not duplicated here; both backends
hand the shared driver in :mod:`sdk_py_actions.debug.console` a read/send pair.
"""

from __future__ import annotations

from typing import Any
from typing import Callable
from typing import Dict
from typing import Iterable
from typing import List
from typing import Optional

from . import probe as debug_probe
from . import remote as debug_remote
from . import state as debug_state
from . import transport as debug_transport
from .console import run_console
from .console import run_remote_console
from .ports import OpenCheck
from .ports import PortInfo
from .ports import check_ports_open
from .ports import describe_ports
from .remote import AgentDebugClient
from .remote import LeaseHeartbeat
from .remote import RemoteConsoleSession
from .remote import RemoteTarget

DEFAULT_BAUD = 1000000


class LocalDebugBackend:
    """Drive this machine's serial ports and J-Link directly."""

    agent_url: Optional[str] = None

    def list_ports(self) -> List[PortInfo]:
        return describe_ports()

    def open_check(
        self, devices: Iterable[str], baud: int = DEFAULT_BAUD
    ) -> List[OpenCheck]:
        return check_ports_open(devices, baud=baud)

    def capture(self, port: str, **options: Any) -> None:
        run_console(port, **options)

    def probe_list(self, jlink_exe: Optional[str] = None) -> str:
        exe = debug_transport.resolve_jlink(jlink_exe)
        return debug_transport.list_emulators(exe)

    def probe(
        self,
        device: str,
        *,
        jlink_exe: Optional[str] = None,
        speed: Optional[int] = None,
        serial: Optional[str] = None,
        halt: bool = False,
        regs: bool = False,
        reads: Iterable[str] = (),
        reset: bool = False,
        script: Optional[str] = None,
    ) -> str:
        # Build the commands first: a bad --read must not start a J-Link.
        commands = debug_probe.build_probe_commands(
            halt=halt, regs=regs, reads=list(reads), reset=reset
        )
        exe = debug_transport.resolve_jlink(jlink_exe)
        return debug_probe.run_probe(
            device,
            jlink_exe=exe,
            speed=speed if speed is not None else 4000,
            serial=serial,
            commands=commands,
            script_path=script,
        )


class AgentDebugBackend:
    """Drive a board through a Lab Agent, under a debug lease."""

    def __init__(
        self,
        agent_url: str,
        allow_remote: bool = False,
        holder: Optional[str] = None,
    ) -> None:
        self.client: AgentDebugClient = debug_remote.make_client(
            agent_url, allow_remote=allow_remote
        )
        self.agent_url: str = self.client.base_url
        self.holder = holder or debug_state.holder_name()

    def testbeds(self) -> List[Dict[str, Any]]:
        return self.client.testbeds()

    def list_ports(self) -> List[PortInfo]:
        return [
            PortInfo(
                device=str(entry.get("device", "")),
                description=str(entry.get("description", "") or ""),
                hwid=str(entry.get("hwid", "") or ""),
            )
            for entry in self.client.debug_ports()
        ]

    def prepare(
        self,
        platform: Optional[str],
        testbed_id: Optional[str],
        ttl: int = debug_remote.DEFAULT_TTL,
        accept_firmware_change: bool = False,
        warn: Optional[Callable[[str], None]] = None,
    ) -> RemoteTarget:
        return debug_remote.prepare_target(
            self.client,
            platform,
            testbed_id,
            self.holder,
            ttl=ttl,
            accept_firmware_change=accept_firmware_change,
            warn=warn,
        )

    def open_check(self, target: RemoteTarget) -> Dict[str, Any]:
        return self.client.open_check(target.testbed_id, target.holder)

    def capture(
        self,
        target: RemoteTarget,
        console: str,
        *,
        seconds: float,
        sends: Iterable[str] = (),
        delay: float = 1.0,
        timestamp: bool = False,
        out: Optional[str] = None,
        ttl: int = debug_remote.DEFAULT_TTL,
        warn: Optional[Callable[[str], None]] = None,
    ) -> None:
        session = RemoteConsoleSession(
            self.client, target.testbed_id, console, target.holder
        )
        heartbeat = LeaseHeartbeat(
            self.client, target, ttl, warn=warn
        ).start()
        try:
            run_remote_console(
                session,
                console,
                target.testbed_id,
                seconds=seconds,
                sends=list(sends),
                delay=delay,
                timestamp=timestamp,
                out=out,
            )
        finally:
            heartbeat.stop()

    def probe_list(self) -> str:
        return str(self.client.probe("list").get("output", ""))

    def probe(
        self, target: RemoteTarget, action: str, **fields: Any
    ) -> Dict[str, Any]:
        fields = {
            key: value for key, value in fields.items() if value is not None
        }
        fields["testbed"] = target.testbed_id
        fields["holder"] = target.holder
        return self.client.probe(action, **fields)

    def release(self, testbed: str) -> Dict[str, Any]:
        return self.client.release(testbed, self.holder)
