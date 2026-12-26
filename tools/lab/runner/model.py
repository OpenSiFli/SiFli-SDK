# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Data model shared by discovery, binding and the runner.

The vocabulary follows ``SDK自动化测试.docx``: a *testbed* is the smallest
allocatable unit (a board plus its wiring), a *fixture* is a capability
descriptor declared by both the test and the testbed, and a *test instance* is
one entry of a ``testcase.yaml`` ``tests:`` list.
"""

from __future__ import annotations

from dataclasses import dataclass
from dataclasses import field
from typing import Any
from typing import Dict
from typing import List
from typing import Optional
from typing import Tuple


@dataclass(frozen=True)
class FixtureRef:
    """What a test needs from a fixture, in one of five shapes.

    ::

        "spi_nor_flash"                 any instance
        "spi_nor_flash:spi2"            the instance wired to bus spi2
        "bt_peer:ble"                   an instrument providing the ble capability
        "bt_peer:ble,classic"           one providing both
        "bt_peer@peer1:ble"             that instance, which must provide ble

    The part after ``:`` is a comma-separated *capability* list; a lab whose
    connection offers more than the test asked for still satisfies it.
    ``@name`` pins one specific instance and is what a lab with several
    same-named instruments uses; it is separate from the capability list
    because one string cannot be both a capability and an instance name.

    A type whose values come from the runner-side params file
    (:mod:`lab.runner.fixture_types`) is the exception: its spec is an *identity*
    rather than a capability set, because the values are looked up under
    ``fixtures.<spec>.…``. ``accepts`` therefore requires the specs to be equal
    for such a type -- a lab connection offering ``wifi_ap:5g,lab_a`` does not
    satisfy a request for ``wifi_ap:5g``, and would otherwise resolve the wrong
    keys.
    """

    name: str
    param: Optional[str] = None
    instance: Optional[str] = None

    @property
    def capabilities(self) -> frozenset:
        """The capabilities this reference requires, from the comma list."""
        if not self.param:
            return frozenset()
        return frozenset(
            entry.strip() for entry in self.param.split(",") if entry.strip()
        )

    @property
    def spec(self) -> str:
        text = self.name
        if self.instance:
            text += f"@{self.instance}"
        if self.param:
            text += f":{self.param}"
        return text

    def accepts(self, available: "FixtureRef") -> bool:
        """True when ``available`` (what a testbed offers) satisfies ``self``."""
        if self.name != available.name:
            return False
        if self.instance is not None and self.instance != available.instance:
            return False
        # Imported here rather than at module scope: the contract loader lives in
        # a sibling module that must stay importable without the model, and the
        # lookup is cached after the first call.
        from .fixture_types import is_parameterized_type

        if is_parameterized_type(self.name) and self.spec != available.spec:
            return False
        return self.capabilities <= available.capabilities

    def __str__(self) -> str:  # pragma: no cover - convenience only
        return self.spec


@dataclass
class ConsoleConfig:
    """Where a testbed's console lands, from the hardware team's point of view."""

    port: str
    baud: int = 1000000
    dtr: bool = False
    rts: bool = False


@dataclass
class Connection:
    """One fixture wired to a testbed, with the pinmap used to wire it."""

    fixture: FixtureRef
    pinmap: List[Dict[str, str]] = field(default_factory=list)
    mux: Optional[str] = None
    options: Dict[str, Any] = field(default_factory=dict)
    """The connection entry's other keys, kept verbatim.

    Same rule as :attr:`TestBed.raw`: which keys a driver needs is the driver's
    business, and parsing them here would be a second schema to keep in step.
    An active fixture such as a peer board keeps its own console here, e.g.
    ``console: {port: COM9, baud: 1000000}``.
    """


@dataclass
class Mux:
    """An out-of-band switch. Never driven through the DUT's own IO."""

    id: str
    type: str = ""
    channel_num: int = 0
    runner: Optional[str] = None


@dataclass
class TestBed:
    """The smallest allocation unit. Exclusive: one test program at a time.

    It states what is *wired to* the board -- its connections, and the console
    and probes that reach it. It deliberately does not state what the board can
    do: that is the platform's own declaration, read from
    ``customer/boards/<board>/<core>/features.yaml`` by
    :mod:`lab.runner.platforms`, and asking the lab to repeat it was how the two
    came to disagree.
    """

    id: str
    platform: str
    runner: Optional[str] = None
    console: Optional[ConsoleConfig] = None
    consoles: Dict[str, ConsoleConfig] = field(default_factory=dict)
    """The DUT's additional consoles, keyed by role (``lcpu``, ``acpu``).

    ``console`` stays the one a console harness reads; an entry here is another
    UART on the same board, addressed as ``dut:<name>``. The name is a role, not
    a UART instance: a board that shares one UART between two cores declares a
    single entry, because one physical port carries one stream.
    """
    connections: List[Connection] = field(default_factory=list)
    muxes: List[Mux] = field(default_factory=list)
    raw: Dict[str, Any] = field(default_factory=dict)
    platforms: List[str] = field(default_factory=list)
    """Keys of the binding entry that parsing leaves untouched.

    The binding file belongs to the Lab Agent, which owns the hardware details
    kept here (which J-Link probe, which flash transport). Preserving them keeps
    one file format for the binding and for the agent's runner config, instead of
    two schemas that can drift apart.
    """

    @property
    def fixtures(self) -> List[FixtureRef]:
        return [connection.fixture for connection in self.connections]

    def offers(self, required: FixtureRef) -> bool:
        return any(required.accepts(fixture) for fixture in self.fixtures)

    def runner_option(self, key: str, default: Any = None) -> Any:
        """Read one Lab-Agent-owned setting out of :attr:`raw`."""
        return self.raw.get(key, default)

    @property
    def supported_platforms(self) -> List[str]:
        """Platform identities this testbed can execute, including its default."""
        return list(dict.fromkeys([self.platform, *self.platforms]))

    def supports_platform(self, platform: str) -> bool:
        return platform in self.supported_platforms


@dataclass(frozen=True)
class DutSpec:
    """One role of a multi-DUT test, as ``testcase.yaml`` declares it.

    A paired test needs several boards, each built from its own project and each
    restricted to the platforms it was actually wired against. ``role`` is the
    name the suite indexes the group by (``dut["master"]``) and the prefix its
    log file gets, so it is unique within one test.
    """

    role: str
    project_dir: Optional[str] = None
    platform_allow: List[str] = field(default_factory=list)
    platform_exclude: List[str] = field(default_factory=list)
    #: At most one entry: for a paired test this field states the combination
    #: that was verified, not a list of candidates. A role that names none is
    #: planned from ``platform_sets`` or the command line.
    integration_platforms: List[str] = field(default_factory=list)

    def allows_platform(self, platform: str) -> bool:
        """Platform gating for this role; same rule as :class:`TestInstance`."""
        if self.platform_exclude and platform in self.platform_exclude:
            return False
        if self.platform_allow:
            return platform in self.platform_allow
        return True


@dataclass(frozen=True)
class DutPlan:
    """One role of a planned multi-DUT run: where its firmware is built.

    The planned counterpart of :class:`DutSpec`: the spec says what the test
    asked for, this says where the build landed and which platform it is for.
    """

    role: str
    platform: str
    build_dir: str
    project_dir: str = ""
    #: Canonical board name, which carries the core suffix; see
    #: ``runner.canonical_board_name``.
    board: str = ""


@dataclass
class PairGroup:
    """A set of testbeds wired to each other, from the binding's ``pairs:``.

    The group is a hardware fact: the lab owns it, and a test case never names
    one. It is unordered -- allocation matches its members against the request's
    roles by trying every permutation -- so a binding does not need to know
    anything about master/slave.
    """

    id: str
    members: List[str]
    #: The wiring as written (``bus``, ``signals``, ...). Recorded and shown;
    #: nothing in the framework drives hardware from it.
    link: Any = None


@dataclass
class TestInstance:
    """One ``tests:`` entry, resolved to a runnable identity."""

    id: str
    testsuite_root: str
    testcase_dir: str
    tests_key: str
    description: str = ""
    tags: List[str] = field(default_factory=list)
    harness: str = "console"
    harness_config: Dict[str, Any] = field(default_factory=dict)
    timeout: int = 60
    platform_allow: List[str] = field(default_factory=list)
    platform_exclude: List[str] = field(default_factory=list)
    integration_platforms: List[str] = field(default_factory=list)
    depends_on: List[str] = field(default_factory=list)
    extra_args: List[str] = field(default_factory=list)
    extra_configs: List[str] = field(default_factory=list)
    build_only: bool = False
    skip: bool = False
    platform: Optional[str] = None
    #: Directory holding the SConstruct to build, relative to the testcase file.
    #: When unset, :mod:`lab.runner.engine` falls back to the convention that the
    #: project is the testcase directory or its ``project`` subdirectory.
    project_dir: Optional[str] = None
    fixtures: List[FixtureRef] = field(default_factory=list)
    consoles: Tuple[str, ...] = ()
    """DUT console names this test needs, from ``testcase.yaml`` ``consoles:``.

    A requirement, never wiring: which consoles exist is the binding's business.
    The runner checks the names against the agent's listing before building, and
    the backend opens only these before reset so their boot output is captured.
    Empty means the test uses the main console only, exactly as before.
    """
    #: Keys this test needs from the runner-side params file, as declared in
    #: ``testcase.yaml``. A scalar is a default value; ``{required: true}``
    #: declares a key that must be supplied. Fixture options are *not* listed
    #: here: their keys are derived from the requested spec and the fixture type
    #: contract, see :mod:`lab.runner.params`.
    params: Dict[str, Any] = field(default_factory=dict)
    #: The roles a paired test needs. Empty means a single-DUT test, which runs
    #: from the instance-level fields above exactly as it always has.
    duts: List[DutSpec] = field(default_factory=list)
    #: Order the suite should bring the roles up in; empty means declaration
    #: order. Only the test can know when one end is ready for the other, so the
    #: framework records the order and leaves the timing to the suite.
    start_order: List[str] = field(default_factory=list)
    #: Explicit role -> platform combinations, one run each. Only meaningful
    #: together with :attr:`duts`, and mutually exclusive with per-role
    #: ``integration_platforms``.
    platform_sets: List[Dict[str, str]] = field(default_factory=list)

    @property
    def multi_dut(self) -> bool:
        return bool(self.duts)
    #: Optional host-side image-content validation configuration.
    image_check: Optional[Dict[str, Any]] = None

    def allows_platform(self, platform: str) -> bool:
        """Platform gating: explicit allow/exclude lists win over everything."""
        if self.platform_exclude and platform in self.platform_exclude:
            return False
        if self.platform_allow:
            return platform in self.platform_allow
        return True

    @property
    def build_dir_name(self) -> Optional[str]:
        """``build_<board>`` convention used across the SDK.

        ``None`` until a platform has been selected, because there is no build
        directory to name before then.
        """
        return f"build_{self.platform}" if self.platform else None
