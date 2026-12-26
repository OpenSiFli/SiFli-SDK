# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Binding (hardware-map) loading.

This is the only file format in the framework that mentions physical reality:
ports, debugger ids, pinmaps and mux channels. The design doc puts it under the
hardware team's ownership and keeps it *out* of test cases entirely, so that a
test only ever states what it needs. The Lab Agent is its only reader in
production: the SDK side plans (instance, platform) pairs and never loads one.

What it does *not* state is what a board can do. That is the board's own
declaration, in ``customer/boards/<board>/<core>/features.yaml``, read by
:mod:`lab.runner.platforms`. A binding says what is wired to the board, and the
two files meeting -- :func:`lab.runner.fixtures.wiring_problems` -- is where a
contradiction between them is caught.

Shape (see ``examples/binding.local.yaml``)::

    testbed:
      - id: sf32lb52-lcd_n16r8_01
        platform: sf32lb52-lcd_n16r8
        runner: local
        console:
          port: /dev/ttyACM0
          baud: 1000000
        # The same board's additional UARTs, named by role. `console:` stays the
        # one a console harness reads; a named one is addressed as `dut:<name>`.
        consoles:
          - {name: lcpu, port: /dev/ttyACM1, baud: 1000000}
        connections:
          - fixture: spi_nor_flash_py25q128:spi1
            pinmap:
              - {pin: PA00, signal: CS}
            mux: mux_01.channel.3
          # An instrument the test drives: a peer board that answers on its own
          # UART. It is not a testbed and is never built or flashed -- the lab
          # keeps its firmware fixed -- but the agent can open its console and
          # the pytest suite can read and write it like the DUT's.
          - fixture: bt_peer:ble
            console:
              port: COM9
              baud: 1000000
        muxes:
          - id: mux_01
            type: relay
            channel_num: 4

    # Two boards wired to each other, for a test that needs both ends. The
    # members are unordered -- allocation matches them against the test's roles
    # by trying every permutation -- and `link` is a note for a human.
    pairs:
      - id: i2c_pair_01
        members: [sf32lb52-lcd_52d_01, sf32lb52-lcd_a128r16_01]
        link: {bus: i2c, signals: [SCL: PB28, SDA: PB29, GND]}

A binding does not state what a board *can do*. That is stated once, by the
board, in ``customer/boards/<board>/<core>/features.yaml``; a binding states only
what is wired to it. Two files stating the same fact is what let them disagree.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any
from typing import Dict
from typing import Iterable
from typing import List
from typing import Optional
from typing import Tuple

from .errors import BindingError
from .fixture_types import FixtureTypes
from .fixture_types import SOURCE_PARAMS
from .fixture_types import default_fixture_types
from .fixtures import parse_fixture_ref
from .model import Connection
from .model import ConsoleConfig
from .model import Mux
from .model import PairGroup
from .model import TestBed

DEFAULT_BAUD = 1000000


def _require_mapping(value: Any, where: str) -> Dict[str, Any]:
    if not isinstance(value, dict):
        raise BindingError(f"{where} must be a mapping, got {type(value).__name__}")
    return value


def _parse_console(value: Any, where: str) -> Optional[ConsoleConfig]:
    if value is None:
        return None
    mapping = _require_mapping(value, where)
    port = mapping.get("port")
    if not port:
        raise BindingError(f'{where} needs a "port" (e.g. COM3, /dev/ttyACM0)')
    try:
        baud = int(mapping.get("baud", DEFAULT_BAUD))
    except (TypeError, ValueError) as exc:
        raise BindingError(f'{where}.baud must be an integer') from exc
    dtr = mapping.get("dtr", False)
    if not isinstance(dtr, bool):
        raise BindingError(f"{where}.dtr must be a boolean")
    rts = mapping.get("rts", False)
    if not isinstance(rts, bool):
        raise BindingError(f"{where}.rts must be a boolean")
    return ConsoleConfig(port=str(port), baud=baud, dtr=dtr, rts=rts)


#: Keys a ``consoles:`` entry may carry. Unlike the testbed entry, whose extra
#: keys belong to the Lab Agent, a named console has exactly these three; a typo
#: such as ``badu`` must not be dropped and leave the console at the default rate.
NAMED_CONSOLE_KEYS = ("name", "port", "baud")


def _port_key(port: Any) -> str:
    """How two port spellings are compared: case-insensitive, trimmed.

    ``COM7`` and ``com7 `` are one port to the OS, and opening both would split
    bytes between two readers; that is the failure this comparison prevents.
    """
    return str(port).strip().casefold()


def _parse_named_consoles(
    value: Any, where: str, main_console: Optional[ConsoleConfig]
) -> Dict[str, ConsoleConfig]:
    """Parse the DUT's additional consoles, keyed by name.

    The rules are the ones a second reader of one board needs: a name that is
    not the reserved ``dut``, and one physical port used once -- including the
    main console's, because two streams on one port split or drop bytes.
    """
    if value is None:
        return {}
    if not isinstance(value, list):
        raise BindingError(
            f'{where} must be a list (e.g. "- {{name: lcpu, port: COM7}}"), '
            f"got {type(value).__name__}"
        )

    consoles: Dict[str, ConsoleConfig] = {}
    owners: Dict[str, str] = {}
    if main_console is not None:
        owners[_port_key(main_console.port)] = "the main console"

    for index, entry in enumerate(value):
        item_where = f"{where}[{index}]"
        mapping = _require_mapping(entry, item_where)

        unknown = set(mapping) - set(NAMED_CONSOLE_KEYS)
        if unknown:
            raise BindingError(
                f"{item_where} has unknown key(s) {', '.join(sorted(unknown))} "
                f"(known: {', '.join(NAMED_CONSOLE_KEYS)})"
            )

        name = mapping.get("name")
        if not isinstance(name, str) or not name.strip():
            raise BindingError(f'{item_where} needs a non-empty "name"')
        name = name.strip()
        if name == "dut":
            raise BindingError(
                f'{item_where}: "dut" is reserved for the main console; name '
                "the second console after its role (e.g. lcpu)"
            )
        if name in consoles:
            raise BindingError(f'{where}: duplicate console name "{name}"')

        console = _parse_console(mapping, item_where)
        owner = owners.get(_port_key(console.port))
        if owner is not None:
            raise BindingError(
                f'{item_where} ("{name}") uses port "{console.port}", already '
                f"used by {owner}; one physical port carries one stream"
            )
        owners[_port_key(console.port)] = f'console "{name}"'
        consoles[name] = console

    return consoles


def _parse_connection(value: Any, where: str) -> Connection:
    mapping = _require_mapping(value, where)
    if "fixture" not in mapping:
        raise BindingError(f'{where} needs a "fixture"')
    pinmap = mapping.get("pinmap") or []
    if not isinstance(pinmap, list):
        raise BindingError(f"{where}.pinmap must be a list")
    return Connection(
        fixture=parse_fixture_ref(mapping["fixture"]),
        pinmap=[dict(entry) for entry in pinmap],
        mux=mapping.get("mux"),
        # Anything else is the fixture driver's own business -- an active
        # fixture such as a peer board keeps its console here. Keeping it
        # verbatim is the same rule as TestBed.raw, and for the same reason:
        # a second schema would be a second place to forget a key.
        options={
            key: entry
            for key, entry in mapping.items()
            if key not in ("fixture", "pinmap", "mux")
        },
    )


def _parse_mux(value: Any, where: str) -> Mux:
    mapping = _require_mapping(value, where)
    mux_id = mapping.get("id")
    if not mux_id:
        raise BindingError(f'{where} needs an "id"')
    try:
        channels = int(mapping.get("channel_num", 0))
    except (TypeError, ValueError) as exc:
        raise BindingError(f"{where}.channel_num must be an integer") from exc
    return Mux(
        id=str(mux_id),
        type=str(mapping.get("type", "")),
        channel_num=channels,
        runner=mapping.get("runner"),
    )


def _parse_testbed(value: Any, index: int) -> TestBed:
    where = f"testbed[{index}]"
    mapping = _require_mapping(value, where)

    testbed_id = mapping.get("id")
    if not testbed_id:
        raise BindingError(f'{where} needs an "id"')
    platform_value = mapping.get("platform")
    if not platform_value:
        raise BindingError(f'{where} ("{testbed_id}") needs a "platform" (board name)')
    platforms = list(dict.fromkeys(
        name.strip() for name in str(platform_value).split(",") if name.strip()
    ))
    if not platforms:
        raise BindingError(f'{where} ("{testbed_id}") needs at least one platform name')

    connections = [
        _parse_connection(entry, f"{where}.connections[{position}]")
        for position, entry in enumerate(mapping.get("connections") or [])
    ]
    muxes = [
        _parse_mux(entry, f"{where}.muxes[{position}]")
        for position, entry in enumerate(mapping.get("muxes") or [])
    ]

    mux_ids = {mux.id for mux in muxes}
    for connection in connections:
        if connection.mux:
            mux_name = connection.mux.split(".", 1)[0]
            if mux_ids and mux_name not in mux_ids:
                raise BindingError(
                    f'{where}: connection references unknown mux "{mux_name}" '
                    f"(known: {sorted(mux_ids)})"
                )

    console = _parse_console(mapping.get("console"), f"{where}.console")
    consoles = _parse_named_consoles(
        mapping.get("consoles"), f"{where}.consoles", console
    )

    return TestBed(
        id=str(testbed_id),
        platform=platforms[0],
        platforms=platforms,
        runner=mapping.get("runner"),
        console=console,
        consoles=consoles,
        connections=connections,
        muxes=muxes,
        # Kept verbatim: the Lab Agent reads its own settings (probe serial,
        # flash transport) from the same entry, and the SDK side must not be
        # the thing that decides which keys those are.
        raw=dict(mapping),
    )


def parse_binding(data: Any, source: str = "<memory>") -> List[TestBed]:
    """Parse an already-loaded binding document."""
    if isinstance(data, list):
        entries = data
    elif isinstance(data, dict):
        entries = data.get("testbed")
        if entries is None:
            raise BindingError(
                f'{source}: expected a top-level "testbed:" list (or a bare list)'
            )
    else:
        raise BindingError(f"{source}: top level must be a mapping or a list")

    if not isinstance(entries, list):
        raise BindingError(f'{source}: "testbed" must be a list')

    testbeds = [_parse_testbed(entry, index) for index, entry in enumerate(entries)]

    seen: set = set()
    for testbed in testbeds:
        if testbed.id in seen:
            raise BindingError(f'{source}: duplicate testbed id "{testbed.id}"')
        seen.add(testbed.id)

    return testbeds


def parse_pairs(
    data: Any, testbeds: List[TestBed], source: str = "<memory>"
) -> List[PairGroup]:
    """Parse the optional top-level ``pairs:`` block.

    A pair is a hardware fact: these boards are wired to each other. It is
    separate from ``testbed`` for the same reason a connection is: a test case
    never names one, and the lab is the only side that knows. The rule stated
    here -- exactly two members, each in at most one group, both on the same
    runner -- is all the framework can check; electrical compatibility is the
    lab's business and is recorded in ``link`` for a human, not driven from it.
    """
    if not isinstance(data, dict):
        return []
    entries = data.get("pairs")
    if entries is None:
        return []
    if not isinstance(entries, list):
        raise BindingError(f'{source}: "pairs" must be a list')

    known = {testbed.id: testbed for testbed in testbeds}
    claimed: Dict[str, str] = {}
    pairs: List[PairGroup] = []
    seen: set = set()

    for index, entry in enumerate(entries):
        where = f"pairs[{index}]"
        mapping = _require_mapping(entry, where)
        pair_id = mapping.get("id")
        if not pair_id:
            raise BindingError(f'{where} needs an "id"')
        pair_id = str(pair_id)
        if pair_id in seen:
            raise BindingError(f'{source}: duplicate pair id "{pair_id}"')
        if pair_id in known:
            # `/release {group}` would otherwise be ambiguous: the same string
            # names one board and one group, and releasing the wrong one is a
            # silent loss of somebody's bench.
            raise BindingError(
                f'{source}: pair id "{pair_id}" is also a testbed id; group and '
                "testbed names have to be distinct"
            )
        seen.add(pair_id)

        members = mapping.get("members")
        if not isinstance(members, list) or len(members) != 2:
            raise BindingError(
                f'{where} ("{pair_id}") needs "members" listing exactly two '
                "testbed ids; pairing is defined for two boards"
            )
        members = [str(member) for member in members]
        if members[0] == members[1]:
            raise BindingError(
                f'{where} ("{pair_id}") lists "{members[0]}" twice; a pair is '
                "two different boards"
            )

        runners = set()
        for member in members:
            testbed = known.get(member)
            if testbed is None:
                raise BindingError(
                    f'{where} ("{pair_id}") names unknown testbed "{member}" '
                    f"(known: {', '.join(known) or 'none'})"
                )
            owner = claimed.get(member)
            if owner is not None:
                raise BindingError(
                    f'{where} ("{pair_id}") uses testbed "{member}", which is '
                    f'already a member of "{owner}"; a board can be wired into '
                    "one pair"
                )
            runners.add(testbed.runner)

        if len(runners) > 1:
            raise BindingError(
                f'{where} ("{pair_id}") mixes runners '
                f'({", ".join(sorted(str(runner) for runner in runners))}); a '
                "pair has to sit on one machine"
            )

        # Only once the whole pair is valid may it reserve its members; a
        # rejected pair must not make a later entry look like a conflict.
        for member in members:
            claimed[member] = pair_id

        pairs.append(
            PairGroup(id=pair_id, members=members, link=mapping.get("link"))
        )

    return pairs


@dataclass(frozen=True)
class ContractIssue:
    """One problem with a connection, attributed to the testbed that carries it.

    The testbed id is kept apart from the text so a caller can drop exactly the
    offending testbed -- the Lab Agent does that at load time -- while still
    printing a message a human can act on.
    """

    testbed_id: str
    severity: str
    message: str


def fixture_contract_issues(
    testbeds: Iterable[TestBed],
    contracts: Optional[FixtureTypes] = None,
) -> List[ContractIssue]:
    """Check a binding against the fixture type catalogue and option contracts.

    The catalogue states which capability tokens a type accepts; the option
    contract states which options exist and which of them come from the
    runner-side params file. Three rules follow, and their severities differ on
    purpose:

    * a capability token the catalogue does not list is a warning. A lab may
      extend a vocabulary (``wifi_ap:6e``) and the framework cannot tell that
      from a typo, so it must not refuse hardware over it.
    * an option the contract sources from params must not appear in a binding.
      The binding belongs to the lab and is committed; a password written there
      is exactly the thing this mechanism exists to prevent. This is an error.
    * an option the contract does not mention is a warning, not an error. Driver
      private keys (an instrument's own ``console:``) are legitimate, and
      refusing them would be the second schema :mod:`lab.runner.binding` warned
      against. The warning names the keys the contract does allow, so a typo is
      still easy to see. This is checked only for a parameterized type -- a
      catalogue entry that merely records a type's name and capabilities says
      nothing about its options.

    Types with no entry are not checked at all, which keeps lab-defined types
    working unchanged.

    :param testbeds: parsed testbeds.
    :param contracts: contracts to consult; defaults to the ones shipped here.
    :return: one :class:`ContractIssue` per problem.
    """
    catalogue = contracts if contracts is not None else default_fixture_types()
    issues: List[ContractIssue] = []

    for testbed in testbeds:
        for connection in testbed.connections:
            ref = connection.fixture
            contract = catalogue.get(ref.name)
            if contract is None:
                continue

            where = f'testbed "{testbed.id}" connection "{ref.spec}"'

            vocabulary = set(contract.capabilities)
            if vocabulary:
                for token in sorted(ref.capabilities - vocabulary):
                    issues.append(
                        ContractIssue(
                            testbed_id=testbed.id,
                            severity="warning",
                            message=(
                                f'{where} requires capability "{token}", '
                                f"which the {contract.name} entry does not "
                                "list; it allows: "
                                f"{', '.join(contract.capabilities)}"
                            ),
                        )
                    )

            # A catalogue entry without a params-sourced option is a name and a
            # capability list, not a statement about connection keys. Checking
            # them would turn an instrument's driver-private `console:` into an
            # "unknown key".
            if not contract.params_option_names:
                continue

            allowed = contract.option_names
            for key in sorted(connection.options):
                if key in contract.params_option_names:
                    issues.append(
                        ContractIssue(
                            testbed_id=testbed.id,
                            severity="error",
                            message=(
                                f'{where} sets "{key}", which the '
                                f"{contract.name} contract declares source: "
                                f"{SOURCE_PARAMS}. Put it in the params file, "
                                "not in the binding."
                            ),
                        )
                    )
                elif key not in allowed:
                    permitted = ", ".join(allowed) or "none"
                    issues.append(
                        ContractIssue(
                            testbed_id=testbed.id,
                            severity="warning",
                            message=(
                                f'{where} has unknown key "{key}"; the '
                                f"{contract.name} contract allows: {permitted}"
                            ),
                        )
                    )
    return issues


def check_fixture_contracts(
    testbeds: Iterable[TestBed],
    contracts: Optional[FixtureTypes] = None,
) -> Tuple[List[str], List[str]]:
    """:func:`fixture_contract_issues` as ``(errors, warnings)`` strings."""
    issues = fixture_contract_issues(testbeds, contracts)
    errors = [issue.message for issue in issues if issue.severity == "error"]
    warnings = [issue.message for issue in issues if issue.severity != "error"]
    return errors, warnings
