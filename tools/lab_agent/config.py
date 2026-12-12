# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Lab Agent runner configuration.

A runner config describes *one machine*: which testbeds are plugged into it and
where its server listens. It is the same schema as a binding (hardware map),
parsed by the same code (:func:`sdk_test.binding.parse_binding`); the two
describe the same objects, and a second schema would only be a chance for them
to disagree.

The runner file adds an optional ``runner:`` block for machine-wide settings; a
testbed entry may additionally carry ``jlink:`` and ``flash:`` blocks, which this
file reads through :meth:`sdk_test.model.TestBed.runner_option`. The Lab Agent
reads all of it; the SDK side reads none of it.
"""

from __future__ import annotations

import os
import shutil
from dataclasses import dataclass
from dataclasses import field
from typing import Any
from typing import Dict
from typing import List
from typing import Optional
from typing import Tuple

from sdk_test.binding import fixture_contract_issues
from sdk_test.binding import parse_binding
from sdk_test.binding import parse_pairs
from sdk_test.fixtures import wiring_problems
from sdk_test.model import PairGroup
from sdk_test.model import TestBed
from sdk_test.platforms import REPOSITORY_ROOT
from sdk_test.platforms import declared_features

from .errors import ConfigError
from .ppk2.base import PPK2_FIXTURE
from .ppk2.base import parse_ppk2_options
from .usb_host.base import USB_HOST_FIXTURE
from .usb_host.base import parse_usb_options

#: Where a J-Link install usually lands when it is not already on PATH.
_JLINK_CANDIDATES = (
    r"C:\Program Files\SEGGER\JLink\JLink.exe",
    r"C:\Program Files (x86)\SEGGER\JLink\JLink.exe",
    r"C:\Keil_v5\ARM\Segger\JLink.exe",
    r"C:\Keil_v5\ARM\Segger\JLink.exe",
)

_JLINK_NAMES = ("JLinkExe", "jlink.exe", "JLink.exe", "jlink")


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

    for name in _JLINK_NAMES:
        found = shutil.which(name)
        if found:
            return found

    for candidate in _JLINK_CANDIDATES:
        if os.path.isfile(candidate):
            return candidate

    raise ConfigError(
        "Cannot find the J-Link commander. Install SEGGER J-Link, put it on "
        'PATH, or set `runner.jlink_exe` in the runner config.'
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
    def from_mapping(cls, data: Any) -> "DebugSettings":
        if data is None:
            return cls()
        if not isinstance(data, dict):
            raise ConfigError('The "runner.debug" block must be a mapping')

        _reject_non_string_keys(data, 'The "runner.debug" block')
        known = set(cls.__dataclass_fields__)
        unknown = set(data) - known
        if unknown:
            raise ConfigError(
                f'Unknown key(s) in the "runner.debug" block: '
                f'{", ".join(sorted(unknown))} (known: {", ".join(sorted(known))})'
            )

        settings = cls()
        for key, value in data.items():
            # `yes`/`on` are YAML booleans, so a string here is a typo -- and a
            # truthy string must not silently enable a hardware write.
            if not isinstance(value, bool):
                raise ConfigError(f"runner.debug.{key} must be true or false")
            setattr(settings, key, value)
        return settings


@dataclass
class RunnerSettings:
    """Machine-wide settings, from the runner config's ``runner:`` block."""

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
    def from_mapping(cls, data: Any) -> "RunnerSettings":
        if data is None:
            return cls()
        if not isinstance(data, dict):
            raise ConfigError('The "runner" block must be a mapping')

        _reject_non_string_keys(data, 'The "runner" block')
        known = {field_name for field_name in cls.__dataclass_fields__}
        unknown = set(data) - known
        if unknown:
            raise ConfigError(
                f'Unknown key(s) in the "runner" block: {", ".join(sorted(unknown))} '
                f"(known: {', '.join(sorted(known))})"
            )

        settings = cls()
        for key, value in data.items():
            if key == "debug":
                settings.debug = DebugSettings.from_mapping(value)
            else:
                setattr(settings, key, value)

        if not isinstance(settings.port, int):
            raise ConfigError('runner.port must be an integer')
        if not isinstance(settings.max_buffer, int) or settings.max_buffer < 1024:
            raise ConfigError('runner.max_buffer must be an integer >= 1024')
        for key in ("console_poll", "jlink_timeout"):
            value = getattr(settings, key)
            if not isinstance(value, (int, float)) or value <= 0:
                raise ConfigError(f"runner.{key} must be a positive number")
        return settings


@dataclass
class RunnerConfig:
    """Everything one Lab Agent process needs to know about its machine."""

    settings: RunnerSettings = field(default_factory=RunnerSettings)
    testbeds: List[TestBed] = field(default_factory=list)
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
        for testbed in self.testbeds:
            if testbed.console is None:
                warnings.append(
                    f'{testbed.id}: no "console" port; console harnesses cannot run on it'
                )
            elif os.name == "nt" and not str(testbed.console.port).upper().startswith("COM"):
                warnings.append(
                    f'{testbed.id}: console port "{testbed.console.port}" is not a COM port '
                    "(expected on Windows)"
                )
            named_ports: Dict[str, str] = {}
            for name, named in testbed.consoles.items():
                # The binding parser already refuses these; rechecking here
                # covers a config assembled in code, and reports it at startup
                # rather than as an open failing halfway through a run.
                if not str(named.port).strip():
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
                    key = str(named.port).strip().casefold()
                    if key in named_ports:
                        warnings.append(
                            f'{testbed.id}: console "{name}" and console '
                            f'"{named_ports[key]}" are both on "{named.port}"; '
                            "one physical port carries one stream"
                        )
                    else:
                        named_ports[key] = name
            if os.name != "nt" and any(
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


#: Host-side capabilities, and the binding block each one owns. Adding one is a
#: row here: the loader then validates its block and refuses it on the wrong
#: connection without a second copy of that rule.
HOST_CONNECTION_OPTIONS = (
    (USB_HOST_FIXTURE, "usb", parse_usb_options),
    (PPK2_FIXTURE, "ppk2", parse_ppk2_options),
)


def validate_host_connections(testbeds: List[TestBed], source: str) -> None:
    """Validate every host capability's block, and refuse one on the wrong
    connection.

    The option names are each agent's contract with the binding file, so a typo
    is caught here -- when the config is loaded -- rather than on the first
    route request. A capability takes no fixture parameters; its block on
    another connection means the file and the reader disagree about which
    fixture provides it.
    """
    for testbed in testbeds:
        for fixture, key, _parse in HOST_CONNECTION_OPTIONS:
            if key in testbed.raw:
                raise ConfigError(
                    f'{source}: testbed "{testbed.id}": a "{key}" block belongs '
                    f'on a "{fixture}" connection, not on the testbed'
                )
        for connection in testbed.connections:
            where = (
                f'{source}: testbed "{testbed.id}" fixture '
                f'"{connection.fixture.spec}"'
            )
            for fixture, key, parse in HOST_CONNECTION_OPTIONS:
                if connection.fixture.name == fixture:
                    parse(connection.options.get(key), where=where)
                elif key in connection.options:
                    raise ConfigError(
                        f'{where}: a "{key}" block belongs on a "{fixture}" '
                        "connection"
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
        features = declared_features(testbed.platform, root)
        if features is None:
            continue
        problems = wiring_problems([testbed], features)
        if problems:
            raise ConfigError(f"{source}: " + "; ".join(problems))


def _find_com_port(serial_number, ports):
    """Find COM port matching a USB serial number."""
    PORT_SUFFIXES = ("-A", "-B", "-C", "-D")
    suffix = next(
        (suffix for suffix in PORT_SUFFIXES if serial_number.endswith(suffix)),
        None,
    )
    expected_serial = (
        serial_number[: -len(suffix)] if suffix is not None else serial_number
    )

    return [
        port.device
        for port in ports
        if  port.serial_number == expected_serial
        and (suffix is None or suffix in (port.description or ""))
    ]

def _resolve_serial_port(port: Any, where: str) -> str:
    """Resolve a configured USB serial descriptor to its current COM port."""
    value = str(port).strip()
    if value.upper().startswith("COM"):
        return value

    try:
        from serial.tools import list_ports
    except ImportError as exc:
        raise ConfigError(
            f'{where}: pyserial is required to resolve serial descriptor "{value}"'
        ) from exc

    matches = _find_com_port(value, list_ports.comports())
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
    """Port equality as the OS sees it: case-insensitive, trimmed."""
    return str(first).strip().casefold() == str(second).strip().casefold()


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
            seen[port.casefold()] = "the main console"
    for name, console in testbed.consoles.items():
        port = str(console.port).strip()
        if not port:
            # `check()` reports the missing port; there is nothing to collide.
            continue
        key = port.casefold()
        if key in seen:
            raise ConfigError(
                f'{source}: testbed "{testbed.id}" console "{name}" and '
                f'{seen[key]} both resolve to "{port}"; one physical port '
                "carries one stream"
            )
        seen[key] = f'console "{name}"'


def _resolve_testbed_serial_ports(testbeds: List[TestBed], source: str) -> None:
    """Resolve DUT, fixture, and flash serial ports after parsing the binding."""
    for testbed in testbeds:
        if testbed.console is not None:
            where = f'{source}: testbed "{testbed.id}" console.port'
            testbed.console.port = _resolve_serial_port(testbed.console.port, where)
        for name, console in testbed.consoles.items():
            where = f'{source}: testbed "{testbed.id}" consoles[{name}].port'
            console.port = _resolve_serial_port(console.port, where)
        _check_resolved_console_ports(testbed, source)
        flash = testbed.runner_option("flash")
        if (
            isinstance(flash, dict)
            and str(flash.get("method", "jlink")).lower() == "sftool"
            and flash.get("port") is not None
        ):
            where = f'{source}: testbed "{testbed.id}" flash.port'
            flash["port"] = _resolve_serial_port(flash["port"], where)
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

    settings = RunnerSettings.from_mapping(data.get("runner"))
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
