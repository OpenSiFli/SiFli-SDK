# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Lab Agent runner configuration.

A runner config describes *one machine*: which testbeds are plugged into it and
where its server listens. It is the same schema as a binding (hardware map),
parsed by the same code (:func:`lab.runner.binding.parse_binding`); the two
describe the same objects, and a second schema would only be a chance for them
to disagree.

The lab config file adds an optional ``agent:`` block (or legacy ``runner:``)
for machine-wide settings; a testbed entry may additionally carry ``jlink:``
and ``flash:`` blocks, which this file reads through
:meth:`lab.runner.model.TestBed.runner_option`. The Lab Agent reads all of it;
the SDK side reads none of it.
"""

from __future__ import annotations

import glob
import os
import re
import shutil
import sys
from dataclasses import dataclass
from dataclasses import field
from typing import Any
from typing import Dict
from typing import List
from typing import Optional
from typing import Tuple

from lab.runner.binding import fixture_contract_issues
from lab.runner.binding import parse_binding
from lab.runner.binding import parse_pairs
from lab.runner.fixtures import wiring_problems
from lab.runner.model import PairGroup
from lab.runner.model import TestBed
from lab.runner.platforms import REPOSITORY_ROOT
from lab.runner.platforms import declared_features

from .errors import ConfigError
from .host_capabilities import connection_options
from .usb_host.base import USB_HOST_FIXTURE

_JLINK_NAMES = ("JLinkExe", "jlink.exe", "JLink.exe", "jlink")


def _host_os() -> str:
    """Detect the current host OS family: ``'windows'``, ``'macos'``, or ``'linux'``."""
    if os.name == "nt":
        return "windows"
    if sys.platform == "darwin":
        return "macos"
    return "linux"


def _jlink_names(host_os: Optional[str] = None) -> Tuple[str, ...]:
    if (host_os or _host_os()) == "windows":
        return ("JLink.exe", "jlink.exe", "JLinkExe", "jlink")
    return _JLINK_NAMES


def _sort_versioned_jlink(paths: List[str]) -> List[str]:
    """Sort ``JLink_V*`` installs newest-first by parsed version digits and revision suffix."""
    def _key(item: str) -> Tuple[int, int, str]:
        match = re.search(r"JLink_V([0-9]+)([a-zA-Z]*)", item, re.IGNORECASE)
        if not match:
            return (0, 0, "")
        digits = match.group(1)
        suffix = match.group(2).lower()
        return (int(digits), len(digits), suffix)

    return sorted(paths, key=_key, reverse=True)


def _jlink_candidates(host_os: Optional[str] = None) -> List[str]:
    """Return standard SEGGER J-Link commander locations for the current host OS."""
    target_os = host_os or _host_os()
    if target_os == "windows":
        candidates: List[str] = [r"C:\Program Files\SEGGER\JLink\JLink.exe"]
        candidates.extend(
            _sort_versioned_jlink(
                glob.glob(r"C:\Program Files\SEGGER\JLink_V*\JLink.exe")
            )
        )
        candidates.append(r"C:\Program Files (x86)\SEGGER\JLink\JLink.exe")
        candidates.extend(
            _sort_versioned_jlink(
                glob.glob(r"C:\Program Files (x86)\SEGGER\JLink_V*\JLink.exe")
            )
        )
        candidates.append(r"C:\Keil_v5\ARM\Segger\JLink.exe")
        return candidates
    if target_os == "macos":
        candidates = ["/Applications/SEGGER/JLink/JLinkExe"]
        candidates.extend(
            _sort_versioned_jlink(
                glob.glob("/Applications/SEGGER/JLink_V*/JLinkExe")
            )
        )
        candidates.extend(
            [
                "/opt/homebrew/bin/JLinkExe",
                "/usr/local/bin/JLinkExe",
            ]
        )
        return candidates
    candidates = ["/opt/SEGGER/JLink/JLinkExe"]
    candidates.extend(
        _sort_versioned_jlink(glob.glob("/opt/SEGGER/JLink_V*/JLinkExe"))
    )
    candidates.extend(
        [
            "/usr/local/bin/JLinkExe",
            "/usr/bin/JLinkExe",
        ]
    )
    return candidates


def find_jlink(explicit: Optional[str] = None) -> str:
    """Locate the J-Link commander, or explain what to install.

    A lab machine may have several J-Link installs and no PATH entry, so an
    explicit path in the runner config always wins.
    """
    if explicit:
        if os.path.isfile(explicit):
            return explicit
        found = shutil.which(explicit)
        if found:
            return found
        raise ConfigError(f'Configured jlink_exe does not exist: "{explicit}"')

    host_os = _host_os()
    for name in _jlink_names(host_os):
        found = shutil.which(name)
        if found:
            return found

    for candidate in _jlink_candidates(host_os):
        if os.path.isfile(candidate):
            return candidate

    raise ConfigError(
        "Cannot find the J-Link commander. Install SEGGER J-Link, put it on "
        'PATH, or set `agent.jlink_exe` in the lab config.'
    )


def _reject_non_string_keys(data: Dict[Any, Any], block: str) -> None:
    """Refuse a block whose keys are not all strings, naming the type found.

    ``sorted()`` over a mapping that mixes key types raises ``TypeError``
    before the unknown-key report can name anything, so the caller would get a
    traceback instead of a config error. An integer key is also unreadable in
    that report; the type is the part that tells a person what to fix.
    """
    for key in data:
        if not isinstance(key, str):
            raise ConfigError(
                f"{block} has a key of type {type(key).__name__} ({key!r}); "
                "block keys must be strings"
            )


@dataclass
class DebugSettings:
    """What the agent's ``/debug/*`` routes are allowed to do.

    Both switches default to refusing. Those routes drive the bench outside a
    test run -- no testcase, no allocation -- and the control plane has no
    authentication, so a client that can reach the port could otherwise halt a
    board or write to its console. A lab that wants either says so here.
    """

    #: Allow actions that change the target: probe halt/reset/script, and
    #: writing to a console. Read-only actions do not need this.
    allow_destructive: bool = False
    #: Allow ``/debug/*`` from a client that is not on this machine.
    allow_remote: bool = False

    @classmethod
    def from_mapping(cls, data: Any, *, block_name: str = "agent") -> "DebugSettings":
        if data is None:
            return cls()
        if not isinstance(data, dict):
            raise ConfigError(f'The "{block_name}.debug" block must be a mapping')

        _reject_non_string_keys(data, f'The "{block_name}.debug" block')
        known = set(cls.__dataclass_fields__)
        unknown = set(data) - known
        if unknown:
            raise ConfigError(
                f'Unknown key(s) in the "{block_name}.debug" block: '
                f'{", ".join(sorted(unknown))} (known: {", ".join(sorted(known))})'
            )

        settings = cls()
        for key, value in data.items():
            # `yes`/`on` are YAML booleans, so a string here is a typo -- and a
            # truthy string must not silently enable a hardware write.
            if not isinstance(value, bool):
                raise ConfigError(f"{block_name}.debug.{key} must be true or false")
            setattr(settings, key, value)
        return settings


@dataclass
class RunnerSettings:
    """Machine-wide settings, from the lab config's ``agent:`` block (or legacy ``runner:``)."""

    name: str = "local"
    host: str = "127.0.0.1"
    port: int = 8760
    #: How long a single console read blocks waiting for new data, in seconds.
    console_poll: float = 0.2
    #: Ceiling on the retained console transcript per testbed, in characters.
    max_buffer: int = 4 * 1024 * 1024
    #: Per-command timeout for the debug probe, in seconds.
    jlink_timeout: float = 60.0
    jlink_exe: Optional[str] = None
    #: Permissions for the ``/debug/*`` routes; see :class:`DebugSettings`.
    debug: DebugSettings = field(default_factory=DebugSettings)

    @classmethod
    def from_mapping(cls, data: Any, *, block_name: str = "agent") -> "RunnerSettings":
        if data is None:
            return cls()
        if not isinstance(data, dict):
            raise ConfigError(f'The "{block_name}" block must be a mapping')

        _reject_non_string_keys(data, f'The "{block_name}" block')
        known = {field_name for field_name in cls.__dataclass_fields__}
        unknown = set(data) - known
        if unknown:
            raise ConfigError(
                f'Unknown key(s) in the "{block_name}" block: {", ".join(sorted(unknown))} '
                f"(known: {', '.join(sorted(known))})"
            )

        settings = cls()
        for key, value in data.items():
            if key == "debug":
                settings.debug = DebugSettings.from_mapping(value, block_name=block_name)
            else:
                setattr(settings, key, value)

        if not isinstance(settings.port, int):
            raise ConfigError(f"{block_name}.port must be an integer")
        if not isinstance(settings.max_buffer, int) or settings.max_buffer < 1024:
            raise ConfigError(f"{block_name}.max_buffer must be an integer >= 1024")
        for key in ("console_poll", "jlink_timeout"):
            value = getattr(settings, key)
            if not isinstance(value, (int, float)) or value <= 0:
                raise ConfigError(f"{block_name}.{key} must be a positive number")
        return settings


@dataclass
class RunnerConfig:
    """Everything one Lab Agent process needs to know about its machine."""

    settings: RunnerSettings = field(default_factory=RunnerSettings)
    testbeds: List[TestBed] = field(default_factory=list)
    switches: Dict[str, Dict[str, Any]] = field(default_factory=dict)
    #: Testbeds wired to each other, from the config's ``pairs:`` block. Only
    #: pairs whose members are all in service are kept; see ``parse_runner_config``.
    pairs: List[PairGroup] = field(default_factory=list)
    path: Optional[str] = None
    #: Testbeds taken out of service at load time because a connection carries
    #: an option that comes from params, with the reasons, one entry per testbed.
    #: Dropping only the offending testbed is deliberate: one bad lab entry must
    #: not take the whole agent -- and every other board on the bench -- down.
    rejected: List[Tuple[str, List[str]]] = field(default_factory=list)
    #: Non-fatal contract findings (an unknown key on a connection).
    contract_warnings: List[str] = field(default_factory=list)

    def by_id(self, testbed_id: str) -> TestBed:
        for testbed in self.testbeds:
            if testbed.id == testbed_id:
                return testbed
        raise ConfigError(
            f'Unknown testbed "{testbed_id}" '
            f"(this runner has: {', '.join(t.id for t in self.testbeds) or 'none'})"
        )

    def check(self) -> List[str]:
        """Report configuration problems that are not fatal but will bite later.

        Called on startup so a mis-wired lab is discovered at boot rather than
        halfway through a nightly run.
        """
        warnings: List[str] = []
        for testbed_id, reasons in self.rejected:
            for reason in reasons:
                warnings.append(f'[disabled] {testbed_id}: {reason}')
        warnings.extend(f"[contract] {item}" for item in self.contract_warnings)
        host_os = _host_os()
        for testbed in self.testbeds:
            if testbed.console is None:
                warnings.append(
                    f'{testbed.id}: no "console" port; console harnesses cannot run on it'
                )
            else:
                port_str = str(testbed.console.port).strip()
                if (
                    host_os == "windows"
                    and "://" not in port_str
                    and not port_str.upper().startswith(("COM", "\\\\.\\COM"))
                ):
                    warnings.append(
                        f'{testbed.id}: console port "{testbed.console.port}" is not a COM port '
                        "(expected on Windows)"
                    )
                elif host_os == "macos" and port_str.startswith("/dev/tty."):
                    warnings.append(
                        f'{testbed.id}: console port "{testbed.console.port}" uses /dev/tty.*, '
                        "which can block on carrier detect on macOS; prefer /dev/cu.*"
                    )
            named_ports: Dict[str, str] = {}
            for name, named in testbed.consoles.items():
                # The binding parser already refuses these; rechecking here
                # covers a config assembled in code, and reports it at startup
                # rather than as an open failing halfway through a run.
                named_port_str = str(named.port).strip()
                if not named_port_str:
                    warnings.append(
                        f'{testbed.id}: console "{name}" has no port'
                    )
                elif testbed.console is not None and _same_port(
                    named.port, testbed.console.port
                ):
                    warnings.append(
                        f'{testbed.id}: console "{name}" is on "{named.port}", '
                        "the same port as the main console; one physical port "
                        "carries one stream"
                    )
                else:
                    if host_os == "macos" and named_port_str.startswith("/dev/tty."):
                        warnings.append(
                            f'{testbed.id}: console "{name}" port "{named.port}" uses /dev/tty.*, '
                            "which can block on carrier detect on macOS; prefer /dev/cu.*"
                        )
                    key = _canonical_port_key(named_port_str)
                    if key in named_ports:
                        warnings.append(
                            f'{testbed.id}: console "{name}" and console '
                            f'"{named_ports[key]}" are both on "{named.port}"; '
                            "one physical port carries one stream"
                        )
                    else:
                        named_ports[key] = name
            if host_os == "macos":
                for connection in testbed.connections:
                    fix_console = connection.options.get("console")
                    fix_port = (
                        str(fix_console.get("port", "")).strip()
                        if isinstance(fix_console, dict)
                        else ""
                    )
                    if fix_port.startswith("/dev/tty."):
                        warnings.append(
                            f'{testbed.id}: fixture "{connection.fixture.spec}" console port '
                            f'"{fix_port}" uses /dev/tty.*, which can block on carrier '
                            "detect on macOS; prefer /dev/cu.*"
                        )
                for opt_name in ("flash", "reset"):
                    opt = testbed.runner_option(opt_name)
                    opt_port = (
                        str(opt.get("port", "")).strip()
                        if isinstance(opt, dict)
                        and (
                            str(opt.get("method", "jlink")).lower() == "sftool"
                            or (opt_name == "flash" and str(opt.get("method", "jlink")).lower() == "uartburn")
                        )
                        else ""
                    )
                    if opt_port.startswith("/dev/tty."):
                        warnings.append(
                            f'{testbed.id}: {opt_name}.port "{opt_port}" uses /dev/tty.*, '
                            "which can block on carrier detect on macOS; prefer /dev/cu.*"
                        )
            if host_os != "windows" and any(
                connection.fixture.name == USB_HOST_FIXTURE
                for connection in testbed.connections
            ):
                # The capability is a Windows backend in this round. Saying so
                # at startup turns "every USB case answers 501" into one line a
                # person reads before the nightly run, not a report full of
                # unexplained failures.
                warnings.append(
                    f'{testbed.id}: fixture "{USB_HOST_FIXTURE}" needs a Windows '
                    "agent; its /usb/* routes will answer 501 on this runner"
                )
        return warnings


#: Host-side capabilities, and the binding block each one owns, for code that
#: wants to look one up. Derived from
#: :func:`~lab.agent.host_capabilities.connection_options`, which reads the block
#: name and parser off :data:`HOST_CAPABILITIES`: a new capability is one row
#: there and its block is validated with no second edit here. The validator calls
#: the function itself rather than reading this snapshot, so a table patched by a
#: test is honoured too.
HOST_CONNECTION_OPTIONS = connection_options()


def validate_host_connections(testbeds: List[TestBed], source: str) -> None:
    """Validate every host capability's block, and refuse one on the wrong
    connection.

    The option names are each agent's contract with the binding file, so a typo
    is caught here -- when the config is loaded -- rather than on the first
    route request. A capability takes no fixture parameters; its block on
    another connection means the file and the reader disagree about which
    fixture provides it.
    """
    options = connection_options()
    for testbed in testbeds:
        for fixture, key, _parse in options:
            if key in testbed.raw:
                raise ConfigError(
                    f'{source}: testbed "{testbed.id}": a "{key}" block belongs '
                    f'on a "{fixture}" connection, not on the testbed'
                )
        seen: Dict[str, int] = {}
        for connection in testbed.connections:
            where = (
                f'{source}: testbed "{testbed.id}" fixture '
                f'"{connection.fixture.spec}"'
            )
            for fixture, key, parse in options:
                if connection.fixture.name == fixture:
                    if connection.fixture.param or connection.fixture.instance:
                        raise ConfigError(
                            f'{where}: fixture "{fixture}" takes no capability '
                            f'or instance parameter; write it as '
                            f'"fixture: {fixture}"'
                        )
                    seen[fixture] = seen.get(fixture, 0) + 1
                    if seen[fixture] > 1:
                        raise ConfigError(
                            f'{source}: testbed "{testbed.id}" declares fixture '
                            f'"{fixture}" more than once; a testbed may have at '
                            f"most one \"{fixture}\" connection"
                        )
                    parse(connection.options.get(key), where=where)
                elif key in connection.options:
                    raise ConfigError(
                        f'{where}: a "{key}" block belongs on a "{fixture}" '
                        "connection"
                    )


def _check_ppk2_port_conflicts(testbeds: List[TestBed], source: str) -> None:
    """Refuse a PPK2 port that a console or sftool download port already uses.

    Runs after console and flash descriptors have been resolved, so a PPK2
    written as ``COM8`` is compared with the concrete port a console descriptor
    resolved to. ``auto`` names no port yet and is left to discovery.
    """
    from lab.instruments.ppk2.base import PPK2_FIXTURE

    for testbed in testbeds:
        for connection in testbed.connections:
            if connection.fixture.name != PPK2_FIXTURE:
                continue
            block = connection.options.get("ppk2")
            if not isinstance(block, dict):
                continue
            port = block.get("port")
            if not isinstance(port, str):
                continue
            port = port.strip()
            if not port or port.lower() == "auto":
                continue
            other: Optional[Tuple[str, str]] = None
            if testbed.console is not None and _same_port(
                testbed.console.port, port
            ):
                other = ("console.port", str(testbed.console.port).strip())
            if other is None:
                for name, console in testbed.consoles.items():
                    if _same_port(console.port, port):
                        other = (f"consoles[{name}].port", str(console.port).strip())
                        break
            if other is None:
                flash = testbed.runner_option("flash")
                if (
                    isinstance(flash, dict)
                    and str(flash.get("method", "jlink")).lower() in ("sftool", "uartburn")
                    and flash.get("port") is not None
                    and _same_port(flash["port"], port)
                ):
                    other = ("flash.port", str(flash["port"]).strip())
            if other is not None:
                raise ConfigError(
                    f'{source}: testbed "{testbed.id}" ppk2.port "{port}" and '
                    f'{other[0]} "{other[1]}" are the same port; one physical '
                    "port carries one device"
                )


def rule_out_contradictions(
    testbeds: List[TestBed], source: str, root: str = REPOSITORY_ROOT
) -> None:
    """Refuse a lab whose wiring contradicts a board's own declaration.

    The two files meet here and nowhere else: the wiring is this machine's, and
    the declaration belongs to the board, in the SDK checkout this agent runs
    from. A connection to ``spi1`` on a board that declares no ``spi`` instance
    means one of the two is wrong, and left alone it surfaces as a test that
    never gets scheduled, for a reason nothing in the report can show.

    A board with *no* declaration is not a contradiction: a missing file is
    silence, while an empty one is a claim, and only a claim can disagree.
    """
    for testbed in testbeds:
        for platform in testbed.supported_platforms:
            features = declared_features(platform, root)
            if features is None:
                continue
            problems = wiring_problems([testbed], features, platform=platform)
            if problems:
                raise ConfigError(f"{source}: " + "; ".join(problems))


def _find_com_port(serial_number, ports, host_os: Optional[str] = None):
    """Find serial device(s) matching a USB serial number."""
    PORT_SUFFIXES = ("-A", "-B", "-C", "-D")
    suffix = next(
        (suffix for suffix in PORT_SUFFIXES if serial_number.endswith(suffix)),
        None,
    )
    expected_serial = (
        serial_number[: -len(suffix)] if suffix is not None else serial_number
    )

    matches = [
        port.device
        for port in ports
        if port.serial_number == expected_serial
        and (suffix is None or suffix in (port.description or ""))
    ]
    if (host_os or _host_os()) == "macos" and matches:
        cu_matches = [dev for dev in matches if str(dev).startswith("/dev/cu.")]
        if cu_matches:
            return cu_matches
    return matches


def _is_direct_serial_port(value: str, host_os: Optional[str] = None) -> bool:
    """Return True when ``value`` names an OS serial device or pyserial URL directly."""
    if "://" in value:
        return True
    target_os = host_os or _host_os()
    if target_os == "windows":
        return value.upper().startswith(("COM", "\\\\.\\COM"))
    return value.startswith("/")


def _canonical_port_key(port: Any) -> str:
    """Normalize equivalent OS spellings of one physical serial port."""
    value = str(port).strip()
    if value.startswith("\\\\.\\") and value[4:].upper().startswith("COM"):
        value = value[4:]
    elif value.startswith("/dev/tty."):
        value = "/dev/cu." + value[len("/dev/tty.") :]
    return value.casefold()


def _resolve_serial_port(port: Any, where: str) -> str:
    """Resolve a configured serial port path or USB serial descriptor."""
    value = str(port).strip()
    host_os = _host_os()
    if _is_direct_serial_port(value, host_os):
        return value

    try:
        from serial.tools import list_ports
    except ImportError as exc:
        raise ConfigError(
            f'{where}: pyserial is required to resolve serial descriptor "{value}"'
        ) from exc

    matches = _find_com_port(value, list_ports.comports(), host_os=host_os)
    if not matches:
        raise ConfigError(
            f'{where}: no COM port found for serial descriptor "{value}"'
        )
    if len(matches) > 1:
        raise ConfigError(
            f'{where}: multiple COM ports found for serial descriptor "{value}": '
            f'{", ".join(matches)}'
        )
    return matches[0]


def _same_port(first: Any, second: Any) -> bool:
    """Port equality as the OS sees it: case-insensitive, trimmed, and device-normalized."""
    return _canonical_port_key(first) == _canonical_port_key(second)


def _check_resolved_console_ports(testbed: TestBed, source: str) -> None:
    """Refuse two streams on one physical port, after descriptors are resolved.

    The binding parser compares the written values, which cannot see that
    ``DUT-SERIAL`` and ``COM7`` are the same device. This runs after resolution,
    where every port is a concrete name.
    """
    seen: Dict[str, str] = {}
    if testbed.console is not None:
        port = str(testbed.console.port).strip()
        if port:
            seen[_canonical_port_key(port)] = "the main console"
    for name, console in testbed.consoles.items():
        port = str(console.port).strip()
        if not port:
            # `check()` reports the missing port; there is nothing to collide.
            continue
        key = _canonical_port_key(port)
        if key in seen:
            raise ConfigError(
                f'{source}: testbed "{testbed.id}" console "{name}" and '
                f'{seen[key]} both resolve to "{port}"; one physical port '
                "carries one stream"
            )
        seen[key] = f'console "{name}"'


def _resolve_testbed_serial_ports(testbeds: List[TestBed], source: str) -> None:
    """Resolve DUT, fixture, flash, and reset serial ports after parsing the binding."""
    for testbed in testbeds:
        if testbed.console is not None:
            where = f'{source}: testbed "{testbed.id}" console.port'
            testbed.console.port = _resolve_serial_port(testbed.console.port, where)
        for name, console in testbed.consoles.items():
            where = f'{source}: testbed "{testbed.id}" consoles[{name}].port'
            console.port = _resolve_serial_port(console.port, where)
        _check_resolved_console_ports(testbed, source)
        flash = testbed.runner_option("flash")
        reset = testbed.runner_option("reset")
        reset_is_sftool = (
            isinstance(reset, dict)
            and str(reset.get("method", "jlink")).lower() == "sftool"
        )
        if (
            isinstance(flash, dict)
            and flash.get("port") is not None
            and (
                str(flash.get("method", "jlink")).lower() in ("sftool", "uartburn")
                or (reset_is_sftool and reset.get("port") is None)
            )
        ):
            where = f'{source}: testbed "{testbed.id}" flash.port'
            flash["port"] = _resolve_serial_port(flash["port"], where)
        if reset_is_sftool and reset.get("port") is not None:
            where = f'{source}: testbed "{testbed.id}" reset.port'
            reset["port"] = _resolve_serial_port(reset["port"], where)
        for connection in testbed.connections:
            console = connection.options.get("console")
            if isinstance(console, dict) and console.get("port"):
                where = (
                    f'{source}: testbed "{testbed.id}" fixture '
                    f'"{connection.fixture.spec}" console.port'
                )
                console["port"] = _resolve_serial_port(console["port"], where)


def parse_runner_config(
    data: Any,
    source: str = "<memory>",
    path: Optional[str] = None,
    sdk_root: Optional[str] = None,
) -> RunnerConfig:
    """Parse an already-loaded runner config document.

    ``sdk_root`` is where the boards' own declarations are looked for, for the
    contradiction check below. It defaults to the checkout this agent runs from,
    which is the one holding the boards it drives.
    """
    if not isinstance(data, dict):
        raise ConfigError(f"{source}: top level must be a mapping")

    if "agent" in data and "runner" in data:
        raise ConfigError(
            f'{source}: specify either "agent" or legacy "runner", not both'
        )
    if "agent" in data:
        settings = RunnerSettings.from_mapping(data["agent"], block_name="agent")
    elif "runner" in data:
        settings = RunnerSettings.from_mapping(data["runner"], block_name="runner")
    else:
        settings = RunnerSettings.from_mapping(None, block_name="agent")
    switches = data.get("switches", {})
    if not isinstance(switches, dict):
        raise ConfigError(f'{source}: "switches" must be a mapping')
    for switch_id, switch_config in switches.items():
        if not isinstance(switch_config, dict):
            raise ConfigError(f'{source}: switch "{switch_id}" must be a mapping')
    # Duplicate testbed ids are already rejected by the shared binding parser.
    testbeds = parse_binding(data, source=source)
    # Pairs are checked against everything the file declares, before any of it
    # is taken out of service: a structural mistake in the pairing is the
    # file's own problem and must not be hidden behind a disabled testbed.
    pairs = parse_pairs(data, testbeds, source=source)
    _resolve_testbed_serial_ports(testbeds, source)

    # Host capability options are validated before the wiring check, so a typo
    # in a ``usb:`` or ``ppk2:`` block is reported as itself rather than as a
    # fixture mismatch.
    validate_host_connections(testbeds, source)
    _check_ppk2_port_conflicts(testbeds, source)

    # A connection that sets an option the fixture contract sources from params
    # has a credential committed in the binding. The testbed is taken out of
    # service rather than the agent refusing to start, so one bad entry cannot
    # disable the rest of the bench. This runs before the wiring check: a
    # testbed already out of service must not abort the whole agent through a
    # contradiction that can no longer affect any run.
    issues = fixture_contract_issues(testbeds)
    errors_by_testbed: Dict[str, List[str]] = {}
    for issue in issues:
        if issue.severity != "error":
            continue
        errors_by_testbed.setdefault(issue.testbed_id, []).append(issue.message)

    kept: List[TestBed] = []
    rejected: List[Tuple[str, List[str]]] = []
    for testbed in testbeds:
        reasons = errors_by_testbed.get(testbed.id)
        if reasons:
            rejected.append((testbed.id, reasons))
        else:
            kept.append(testbed)

    # Then the wiring of what remains is held against the boards' own
    # declarations, which is the only place both files are in hand at once.
    # If that also fails, keep the rejection reasons in the message: otherwise
    # an operator fixes the wiring, restarts, and only then learns that another
    # testbed was disabled.
    try:
        rule_out_contradictions(kept, source, sdk_root or REPOSITORY_ROOT)
    except ConfigError as exc:
        if not rejected:
            raise
        disabled = "; ".join(
            f"[disabled] {testbed_id}: {reason}"
            for testbed_id, reasons in rejected
            for reason in reasons
        )
        raise ConfigError(f"{exc} (also {disabled})") from exc

    contract_warnings = [
        issue.message for issue in issues if issue.severity == "warning"
    ]
    # A pair whose member is out of service is not a group any more. Dropping it
    # keeps the remaining bench usable, and saying so at startup is what stops
    # a paired test from later failing to allocate for an unreadable reason.
    kept_pairs: List[PairGroup] = []
    for pair in pairs:
        disabled = [member for member in pair.members if member in errors_by_testbed]
        if disabled:
            contract_warnings.append(
                f'pair "{pair.id}" is out of service: member(s) '
                f'{", ".join(disabled)} disabled'
            )
        else:
            kept_pairs.append(pair)

    return RunnerConfig(
        settings=settings,
        testbeds=kept,
        switches=switches,
        pairs=kept_pairs,
        path=path,
        rejected=rejected,
        contract_warnings=contract_warnings,
    )


def load_runner_config(path: str) -> RunnerConfig:
    """Load and validate a runner config from disk."""
    try:
        import yaml
    except ImportError as exc:  # pragma: no cover - pyyaml is a core requirement
        raise ConfigError("pyyaml is required to read a runner config") from exc

    if not os.path.isfile(path):
        raise ConfigError(f'Runner config not found: "{path}"')

    try:
        with open(path, "r", encoding="utf-8") as handle:
            data = yaml.safe_load(handle)
    except OSError as exc:
        raise ConfigError(f"Cannot read {path}: {exc}") from exc
    except yaml.YAMLError as exc:
        raise ConfigError(f"{path}: malformed YAML: {exc}") from exc

    if data is None:
        raise ConfigError(f"{path}: file is empty")

    return parse_runner_config(data, source=path, path=os.path.abspath(path))
