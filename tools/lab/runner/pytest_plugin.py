# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""pytest plugin backing the ``pytest`` harness.

A test directory that declares ``harness: pytest`` brings its own ``test_*.py``
and drives the device through the fixtures defined here. The vocabulary is
deliberately the one pytest-embedded uses (``dut``, ``console``), so that anyone
who has written embedded pytest before recognises it.

The runner loads this plugin automatically; a suite does not need a conftest.py.

The DUT is *already allocated* by the time these fixtures run -- the runner
claimed a testbed, flashed it, reset it and opened its console. The fixtures
therefore attach to that existing console (coordinates arrive in the
environment) rather than asking the Lab Agent for hardware of their own. That is
what keeps a pytest test on the same terms as a ``console`` test: one testbed,
one holder, no second allocation to deadlock against.
"""

from __future__ import annotations

import json
import os
import re
import time
from collections.abc import Mapping
from typing import Any
from typing import Dict
from typing import Iterator
from typing import List
from typing import Optional
from typing import Tuple
from typing import Union

import pytest

from .agent_client import LabAgentClient
from .agent_client import RemoteConsole
from .host_instruments import HOST_INSTRUMENTS
from .host_instruments import HOST_FIXTURE_NAMES
from .host_instruments import HostInstrument
from lab.instruments.peers import INSTRUMENTS
from lab.instruments.peers import InstrumentConsole
from lab.instruments.peers.registry import RESERVED_NAMES
from .fixtures import parse_fixture_ref
from .harness.pytest import ENV_AGENT_URL
from .harness.pytest import ENV_BUILD_DIR
from .harness.pytest import ENV_CASE_ID
from .harness.pytest import ENV_CONSOLES
from .harness.pytest import ENV_DATA_FILE
from .harness.pytest import ENV_DUTS_FILE
from .harness.pytest import ENV_FIXTURES
from .harness.pytest import ENV_HOST_URL
from .harness.pytest import ENV_PLATFORM
from .harness.pytest import ENV_TESTBED_ID
from .harness.unity import DEFAULT_CMD
from .harness.unity import UnityResult
from .harness.unity import is_complete
from .harness.unity import parse_unity_output

#: Default budget for a single `expect`, in seconds.
DEFAULT_EXPECT_TIMEOUT = 10.0


class _DutSession:
    """Console state shared by the root DUT and every ``stream()`` view of it.

    A reset has to start a fresh observation window on *every* console the test
    case declared -- the main one and each named one -- because a view left at
    its old cursor can satisfy a post-reset expectation from pre-reset text.
    The reset cursor of each console therefore lives here rather than on an
    individual view, and a view created after a reset starts there instead of
    replaying the retained transcript.
    """

    def __init__(self, console_names: Tuple[str, ...] = ()) -> None:
        #: The named consoles this test case declared (``lcpu``, ``acpu``).
        self.console_names = tuple(console_names)
        #: Every view of this DUT, keyed by the stream it reads: the root under
        #: ``"dut"``, a named view under ``"dut:<name>"``.
        self.views: Dict[str, "Dut"] = {}
        #: Absolute cursor each console was advanced to by the last reset. A
        #: view created afterwards starts here. An entry is absent before the
        #: first reset, when a new view reads the retained boot transcript from
        #: zero as documented.
        self.reset_cursors: Dict[str, int] = {}

    def streams(self) -> List[str]:
        """The stream name of every console a reset must advance."""
        return ["dut"] + [f"dut:{name}" for name in self.console_names]

    def register(self, stream: str, view: "Dut") -> None:
        self.views[stream] = view

    def view(self, name: str) -> Optional["Dut"]:
        """The view for ``name``, or ``None`` if it was never created."""
        return self.views.get(f"dut:{name}")

    def reset(self, client: LabAgentClient, testbed_id: str) -> None:
        """Advance every console of this DUT, then reset the board.

        The consoles are drained before the board is reset so that a view which
        only reads afterwards begins at the reset, not at the transcript the
        reset declared out of scope. The order is load-bearing: resetting first
        would leave the new boot output indistinguishable from what arrived
        before it.
        """
        consoles: Dict[str, Any] = {}
        for stream in self.streams():
            view = self.views.get(stream)
            console = (
                view.console
                if view is not None
                else client.console_for(testbed_id, stream=stream)
            )
            consoles[stream] = console
            self.reset_cursors[stream] = console.skip_to_end()
        for view in self.views.values():
            view._buffer = ""
            view._cursor = 0
        response = client.reset(testbed_id)
        reset_cursor = (
            response.get("reset_cursor") if isinstance(response, dict) else None
        )
        if (
            isinstance(reset_cursor, int)
            and not isinstance(reset_cursor, bool)
            and reset_cursor >= 0
        ):
            # A host session drains pre-reset pipe output while the guest is
            # paused and reports its settled boundary; move every console past
            # whatever arrived between skip_to_end() and the reset.
            for stream, console in consoles.items():
                reposition = getattr(console, "reposition", None)
                if callable(reposition):
                    reposition(reset_cursor)
                    self.reset_cursors[stream] = reset_cursor


class Dut:
    """The device under test, as seen by a pytest suite.

    Everything the suite needs is a method here rather than a raw console handle,
    so a failure message can include what the device actually said -- which is
    the difference between a five-minute fix and an afternoon.
    """

    def __init__(
        self,
        console: RemoteConsole,
        client: Optional[LabAgentClient] = None,
        testbed_id: Optional[str] = None,
        platform: Optional[str] = None,
        build_dir: Optional[str] = None,
        case_id: Optional[str] = None,
        role: str = "dut",
        console_names: Tuple[str, ...] = (),
        session: Optional[_DutSession] = None,
        console_stream: str = "dut",
    ) -> None:
        self.console = console
        self._client = client
        self.testbed_id = testbed_id
        self.platform = platform
        self.build_dir = build_dir
        self.case_id = case_id
        #: The role this board plays in a paired run, or ``"dut"`` for a
        #: single-DUT one. A role other than ``"dut"`` prefixes a failure
        #: message, because two device transcripts read one after the other
        #: otherwise look alike.
        self.role = role
        #: The named consoles this test case declared (``lcpu``, ``acpu``).
        #: :meth:`stream` may only address these; the runner opened each one on
        #: the agent before the reset, so reading them costs no extra setup.
        self.console_names = tuple(console_names)
        #: The console state shared with the root DUT and its views, so a reset
        #: on any of them starts every console over.
        self._session = session or _DutSession(console_names)
        self._session.register(console_stream, self)
        self._sent: List[str] = []
        #: Everything read so far, and how much of it earlier expectations have
        #: already accounted for. One buffer for the whole session, walked by a
        #: cursor that only moves forward -- see `expect` for why.
        self._buffer = ""
        self._cursor = 0

    @property
    def client(self) -> Optional[LabAgentClient]:
        """The Lab Agent client this DUT speaks through, or ``None``.

        Read-only: the connection is part of how the DUT was opened, and a
        suite that replaced it would be talking to a different testbed.
        """
        return self._client

    def stream(self, name: str) -> "Dut":
        """Another console of the same DUT, addressed by the role it serves.

        ``dut.stream("lcpu")`` returns a :class:`Dut` with the same IO and
        assertion methods, attached to a different serial port of the board.
        The runner opened that port before the reset, so boot output the other
        core printed is already in the agent's buffer.

        Only a name the testcase declared in ``consoles:`` may be read: opening
        a port the case did not claim would be a second, invisible requirement
        that no pre-build check could catch. The view shares its client,
        coordinates and reset state with ``dut`` but keeps its own buffer and
        forward-only cursor, so reading one core never consumes what the other
        said. A view first created after a reset starts at that reset instead of
        replaying the retained transcript.
        """
        if name not in self.console_names:
            available = ", ".join(self.console_names) or "none"
            raise RuntimeError(
                f'unknown DUT console "{name}": this test case declared '
                f"{available}. Add it to the testcase's `consoles:` list first; "
                "the runner opens declared consoles before the reset."
            )
        cached = self._session.view(name)
        if cached is not None:
            return cached
        if self._client is None or not self.testbed_id:
            raise RuntimeError(
                f'stream("{name}") needs a Lab Agent connection; this DUT was '
                "built without one"
            )
        stream = f"dut:{name}"
        console = self._client.console_for(self.testbed_id, stream=stream)
        reset_cursor = self._session.reset_cursors.get(stream)
        if reset_cursor is not None:
            console.reposition(reset_cursor)
        view = Dut(
            console=console,
            client=self._client,
            testbed_id=self.testbed_id,
            platform=self.platform,
            build_dir=self.build_dir,
            case_id=self.case_id,
            role=name,
            console_names=self.console_names,
            session=self._session,
            console_stream=stream,
        )
        return view

    # -- io ------------------------------------------------------------------

    def write(self, data: str, request_timeout: Optional[float] = None) -> None:
        """Send ``data`` verbatim."""
        if request_timeout is None:
            self.console.write(data)
        else:
            self.console.write(data, request_timeout=request_timeout)

    def send_line(self, line: str, request_timeout: Optional[float] = None) -> None:
        """Send ``line`` with a CRLF, as the device's shell expects."""
        self._sent.append(line)
        if request_timeout is None:
            self.console.send_line(line)
        else:
            self.console.send_line(line, request_timeout=request_timeout)

    def read(
        self, timeout: float = 1.0, request_timeout: Optional[float] = None
    ) -> str:
        """Return whatever the device said in the next ``timeout`` seconds.

        Kept in the buffer as well, so an ``expect`` later in the suite can
        still see it.
        """
        return self._pull(timeout, request_timeout=request_timeout)

    def _pull(
        self, timeout: float, request_timeout: Optional[float] = None
    ) -> str:
        """Read once, and keep what came back.

        Every read goes through here, because anything that bypassed the buffer
        would be invisible to the next ``expect`` -- which is the bug this
        class used to have.
        """
        if request_timeout is None:
            chunk = self.console.read(timeout)
        else:
            chunk = self.console.read(timeout, request_timeout=request_timeout)
        if chunk:
            self._buffer += chunk
        return chunk

    def drain(self) -> None:
        """Discard anything buffered, e.g. before provoking new output.

        Both halves of it: what the console still holds, and what has been read
        here but not yet accounted for by an expectation.
        """
        self.console.skip_to_end()
        self._buffer = ""
        self._cursor = 0

    # -- assertions ----------------------------------------------------------

    def expect(self, pattern: str, timeout: float = DEFAULT_EXPECT_TIMEOUT) -> str:
        """Wait for ``pattern`` (a regex) and return the text that matched.

        Matching runs over everything read so far, from a cursor that only moves
        forward -- the same model the console harness uses
        (:class:`lab.runner.harness.console.Matcher`), and both halves of it are
        load-bearing:

        * a single read can carry this expectation *and* the next one's text.
          Searching a fresh buffer per call throws the second half away, and the
          next call then waits out its whole timeout for bytes that already
          arrived -- a failure that looks like a silent device.
        * "the device said X" means *from here on*, not "X is somewhere in the
          session". Re-reading from zero would let an earlier test's output
          satisfy this one, which is a pass that proves nothing.

        Chunking is handled here rather than by the caller: the console splits
        long lines (``RT_CONSOLEBUF_SIZE`` is 128 bytes), so a match is searched
        across chunk boundaries rather than line by line.
        """
        try:
            compiled = re.compile(pattern)
        except re.error as exc:
            raise AssertionError(f"invalid regex {pattern!r}: {exc}") from exc

        arriving_from = len(self._buffer)
        deadline = time.monotonic() + timeout
        while True:
            match = compiled.search(self._buffer, self._cursor)
            if match:
                self._cursor = match.end()
                return match.group(0)
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                # The main DUT keeps the message it always had; a paired role or
                # a named console says which stream went quiet.
                prefix = f"{self.role}: " if self.role and self.role != "dut" else ""
                raise AssertionError(
                    f"{prefix}expected /{pattern}/ within {timeout:.0f}s.\n"
                    f"--- device said ---\n"
                    f"{self._buffer[arriving_from:] or '<nothing>'}\n"
                    "-------------------"
                )
            self._pull(min(0.5, remaining))

    def expect_unity_test_output(
        self,
        timeout: float = 30.0,
        command: Optional[str] = None,
    ) -> UnityResult:
        """Ask the device to run Unity and return the parsed result.

        Output buffered before the command is discarded first, so a previous
        run's summary cannot be mistaken for this one's.
        """
        self.drain()
        self.send_line(command or DEFAULT_CMD)

        text = ""
        deadline = time.monotonic() + timeout
        while not is_complete(text):
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            chunk = self.console.read(min(0.5, remaining))
            if chunk:
                text += chunk

        return parse_unity_output(text)

    # -- control -------------------------------------------------------------

    def reset(self) -> None:
        """Ask the Lab Agent to reset the board and start every console over.

        On a bench with a probe this reboots the board; on an ``auto`` or
        ``manual`` bench the agent does nothing, and only this side's cursors
        are advanced to start a fresh observation window. The console stays open
        either way, so boot output after a probe reset is captured rather than
        raced -- but a bench without a probe cannot bring back output that was
        already missed; see the autotest guide.

        The window is reset on *every* console of the DUT -- the main one and
        each name the testcase declared -- not only the view this was called on,
        so no view can satisfy a post-reset expectation from pre-reset text. A
        view created afterwards begins at the same point.
        """
        if self._client is None or not self.testbed_id:
            raise RuntimeError(
                "reset() needs a Lab Agent connection; this DUT was built without one"
            )
        self._session.reset(self._client, self.testbed_id)

    def wake(self) -> None:
        """Wake the board out-of-band through the Lab Agent."""
        if self._client is None or not self.testbed_id:
            raise RuntimeError(
                "wake() needs a Lab Agent connection; this DUT was built without one"
            )
        self._client.wake(self.testbed_id)

    def flush_console(self) -> str:
        """Force a console read and return an empty string (readability alias)."""
        self._pull(0.0)
        return ""

    # -- memory and symbols --------------------------------------------------
    #
    # A console can only see what the firmware prints. When the thing under
    # test is what the firmware *produced* -- a rendered frame, a driver's own
    # transfer counters -- the suite asks the lab's probe to read it, and asks
    # this build's ELF where it lives. Both are named by the suite; neither a
    # probe nor an address is written into the test.

    def read_memory(self, address: int, length: int) -> bytes:
        """Read ``length`` bytes of target RAM through the lab's probe.

        The probe belongs to the lab, not to the suite: the agent halts the
        board, takes the dump and resumes it, so no port or serial number
        reaches the test.
        """
        if self._client is None or not self.testbed_id:
            raise RuntimeError(
                "read_memory() needs a Lab Agent connection; this DUT was "
                "built without one"
            )
        return self._client.read_memory(self.testbed_id, address, length)

    def symbol(self, name: str) -> int:
        """Address of ``name`` in this run's build, or of ``variable.member``.

        Resolved from the ELF the build produced, so a rebuild that moves a
        buffer does not silently turn a test into a reader of the old address.
        A struct member is resolved through DWARF, which is where the compiled
        offset of a driver-internal counter actually lives.
        """
        if not self.build_dir:
            raise RuntimeError(
                "symbol() needs this run's build directory; it is set by the "
                "runner, so the suite must be started by `sdk.py test run`"
            )
        from .symbols import address_of
        from .symbols import find_elf

        return address_of(find_elf(self.build_dir), name)

    # -- runner-side parameters ----------------------------------------------

    def fixture_options(self, spec: str) -> Dict[str, Any]:
        """The options this instance needs for ``spec``, and their values.

        Every option the contract declares *and* the runner resolved is present.
        An optional option whose ``required_if`` condition does not hold is
        absent rather than ``None`` -- an open access point has no ``psk`` key --
        so a suite that indexes it unconditionally fails where the mistake is,
        instead of sending an empty key to the device.

        The values were resolved by the runner from its params file (or a
        ``--param``/environment override) and handed over in a short-lived JSON
        file, so the suite never sees where they came from and never writes them
        down itself.

        :param spec: the fixture spec exactly as the testcase wrote it, e.g.
            ``wifi_ap:5g``.
        :return: option name to value.
        :raises RuntimeError: the case did not declare this fixture, which is a
            typo in the suite rather than an empty answer.
        """
        declared = _declared_fixtures()
        if spec not in declared:
            listing = ", ".join(declared) or "none"
            raise RuntimeError(
                f'unknown fixture "{spec}": this test case declared {listing}. '
                "A suite may only ask for a fixture its testcase declares in "
                "harness_config.fixture."
            )

        fixtures = _resolved_data().get("fixtures") or {}
        if spec not in fixtures:
            raise RuntimeError(
                f'no resolved options for fixture "{spec}"; the runner wrote '
                f"none. Is {ENV_DATA_FILE} stale or hand-edited?"
            )
        # A copy: one test mutating its options must not change what the next
        # test reads.
        return dict(fixtures[spec])


class DutGroup(Mapping[str, Dut]):
    """Every board of a paired run, keyed by role.

    A mapping rather than a list: the role is the name the testcase declared and
    the suite reads (``dut["master"]``), so an index would be a second
    vocabulary for the same board. Each :class:`Dut` owns its own console and
    its own forward-only cursor, so reading one end never consumes what the
    other has said.
    """

    def __init__(self, duts: Dict[str, Dut]) -> None:
        self._duts = dict(duts)

    @property
    def roles(self) -> List[str]:
        """The role names, in the order the testcase declared them."""
        return list(self._duts)

    def __getitem__(self, role: str) -> Dut:
        return self._duts[role]

    def __iter__(self) -> Iterator[str]:
        return iter(self._duts)

    def __len__(self) -> int:
        return len(self._duts)

    def __repr__(self) -> str:  # pragma: no cover - debugging aid
        return f"DutGroup({', '.join(self._duts)})"


def _read_duts_file(path: str) -> List[Dict[str, Any]]:
    """The per-role coordinates the runner wrote, checked before use.

    A malformed file is a runner bug, not a reason to skip: failing here keeps
    the mistake at the seam instead of surfacing as a ``KeyError`` in the first
    test that asks for a role.
    """
    try:
        with open(path, "r", encoding="utf-8") as handle:
            data = json.load(handle)
    except OSError as exc:
        raise RuntimeError(f"cannot read {ENV_DUTS_FILE} ({path}): {exc}") from exc
    except ValueError as exc:
        raise RuntimeError(
            f"{ENV_DUTS_FILE} ({path}) is not valid JSON: {exc}"
        ) from exc
    if not isinstance(data, list) or not data:
        raise RuntimeError(
            f"{ENV_DUTS_FILE} ({path}) must be a non-empty JSON array of roles"
        )

    entries: List[Dict[str, Any]] = []
    seen: set = set()
    for index, entry in enumerate(data):
        if not isinstance(entry, dict):
            raise RuntimeError(
                f"{ENV_DUTS_FILE} ({path}) entry {index} is not an object"
            )
        role = str(entry.get("role") or "")
        testbed_id = str(entry.get("testbed_id") or "")
        if not role or not testbed_id:
            raise RuntimeError(
                f'{ENV_DUTS_FILE} ({path}) entry {index} needs "role" and '
                '"testbed_id"'
            )
        if role in seen:
            raise RuntimeError(
                f'{ENV_DUTS_FILE} ({path}) names role "{role}" twice'
            )
        seen.add(role)
        entries.append(entry)
    return entries


def _dut_group(path: str) -> DutGroup:
    """One :class:`Dut` per role, all on the agent that allocated the group.

    One ``LabAgentClient`` is shared on purpose: it is a stateless HTTP wrapper
    and a console is addressed by testbed id with a cursor the caller owns, so
    there is no per-console session on the client to open or close. Each role
    still gets its own :class:`RemoteConsole` and cursor.
    """
    entries = _read_duts_file(path)
    client = LabAgentClient(_require(ENV_AGENT_URL))
    duts: Dict[str, Dut] = {}
    for entry in entries:
        role = str(entry["role"])
        testbed_id = str(entry["testbed_id"])
        duts[role] = Dut(
            console=client.console_for(testbed_id),
            client=client,
            testbed_id=testbed_id,
            platform=str(entry.get("platform") or "") or None,
            build_dir=str(entry.get("build_dir") or "") or None,
            case_id=str(entry.get("case_id") or "") or None,
            role=role,
        )
    return DutGroup(duts)


def _require(name: str) -> str:
    value = os.environ.get(name)
    if not value:
        pytest.skip(
            f"{name} is not set: this suite must be run through `sdk.py test run` "
            "(or another framework entry point), which allocates a testbed and "
            "opens its console before starting pytest."
        )
    return value


@pytest.fixture(scope="session")
def dut() -> Union[Dut, DutGroup]:
    """The allocated device under test, one for the whole suite.

    Session-scoped so that the console -- and the forward-only cursor over what
    it has said -- survives from one test to the next. A fresh Dut per test
    would put every test back at the start of the session's output, where a
    ``expect`` can be satisfied by something the device said before that test
    began: a pass that proves nothing about the test that just ran.

    A single-DUT case gets one :class:`Dut`. A paired case gets a
    :class:`DutGroup` keyed by the roles its testcase declared, each board with
    its own console and cursor.
    """
    duts_file = os.environ.get(ENV_DUTS_FILE)
    if duts_file:
        return _dut_group(duts_file)

    host_url = os.environ.get(ENV_HOST_URL)
    if host_url:
        from .suite_helpers.simulator import HostSessionClient

        client = HostSessionClient(host_url)
        return Dut(
            console=client.console_for("local"),
            client=client,
            testbed_id="local",
            platform=os.environ.get(ENV_PLATFORM),
            build_dir=os.environ.get(ENV_BUILD_DIR),
            case_id=os.environ.get(ENV_CASE_ID),
            console_names=_declared_consoles(),
        )

    agent_url = _require(ENV_AGENT_URL)
    testbed_id = _require(ENV_TESTBED_ID)

    client = LabAgentClient(agent_url)
    return Dut(
        console=client.console_for(testbed_id),
        client=client,
        testbed_id=testbed_id,
        platform=os.environ.get(ENV_PLATFORM),
        build_dir=os.environ.get(ENV_BUILD_DIR),
        case_id=os.environ.get(ENV_CASE_ID),
        console_names=_declared_consoles(),
    )


@pytest.fixture(scope="session")
def console(dut: Union[Dut, DutGroup]) -> RemoteConsole:
    """The raw console, for suites that want to do their own buffering.

    Session-scoped to match ``dut``: a narrower fixture may not depend on a
    wider one, and it would be the wrong shape anyway -- two tests sharing one
    device must share one view of what it has said.

    Only a single-DUT run has "the" console; a paired run reads each board
    through ``dut["<role>"].console``.
    """
    if isinstance(dut, DutGroup):
        raise RuntimeError(
            "this is a paired run, so there is no single console; read each "
            'board through dut["<role>"].console'
        )
    return dut.console


@pytest.fixture(scope="session")
def lvgl(dut: Union[Dut, DutGroup]):
    """Session-scoped LVGL automated test helper bound to ``dut``.

    Provides touch/key/encoder injection, widget-tree inspection, frame-rate
    and memory queries, and RGB565 screen snapshot decoding over MSH.
    """
    if isinstance(dut, DutGroup):
        raise RuntimeError(
            "this is a paired run, so there is no single lvgl session; wrap "
            'the desired role explicitly with LvglSession(dut["<role>"])'
        )
    from .suite_helpers.lvgl import LvglSession

    return LvglSession(dut)


@pytest.fixture(scope="session")
def ui(dut: Union[Dut, DutGroup]):
    """Unified UI fixture that works on real boards and ``qemu_system``.

    The same script calls ``ui.screenshot()`` / ``ui.snapshot(...)`` /
    ``ui.wait_for(...)`` / ``ui.tap(...)`` / ``ui.swipe(...)`` on either
    carrier: on a real board the firmware's ``lv_autotest`` agent
    (``ui_snap`` / ``ui_input``) backs it (the testcase enables
    ``CONFIG_LVGL_USING_AUTOTEST=y`` via ``extra_configs``); on ``qemu_system``
    the emulated panel and ``ft6146`` touch controller do.

    The firmware-console capabilities -- ``get_ui_tree`` / ``find_widget(s)``,
    ``get_render_stats``, ``get_active_app``, ``get_memory_info``, ``run_cmd``
    and ``check_health`` -- use the DUT serial session on both carriers. On a
    real board ``press_key`` (LVGL key names / numeric codes) and
    ``rotate_encoder`` also go through the firmware's ``ui_input``. On
    ``qemu_system`` the board's physical keys (``"KEY1"`` / ``"KEY2"``) and the
    rotary encoder are driven through emulated GPIO lines; ``press_key`` with an
    LVGL key name/code falls back to ``ui_input key``, and ``rotate_encoder``
    falls back to ``ui_input enc`` only when no GPIO encoder is configured. The
    ``ui_tree`` / ``ui_stats`` / ``ui_input`` commands need the firmware built
    with ``CONFIG_LVGL_USING_AUTOTEST=y``; ``run_cmd`` / ``get_active_app`` /
    ``get_memory_info`` only need the MSH console. The health check polls the
    console so a firmware crash fails the next UI call.
    """
    if isinstance(dut, DutGroup):
        raise RuntimeError(
            "this is a paired run, so there is no single ui target; wrap the "
            'desired role explicitly with open_ui(dut["<role>"])'
        )
    from .suite_helpers.ui import open_ui

    return open_ui(dut)


def _host_simulator_client(fixture_name: str):
    host_url = os.environ.get(ENV_HOST_URL)
    if not host_url:
        pytest.fail(
            f"the {fixture_name} fixture requires a host simulator session: "
            "run with `--backend qemu_system` on a real board platform"
        )
    from .suite_helpers.simulator import HostSessionClient

    return HostSessionClient(host_url)


@pytest.fixture(scope="session")
def display():
    """The emulated panel of a ``qemu_system`` session (QEMU ``screendump``)."""
    client = _host_simulator_client("display")
    info = client.info()
    display_info = info.get("display") or {}
    if not display_info.get("available"):
        kind = display_info.get("kind") or "none"
        pytest.fail(
            f"this build/board has no emulated display (kind={kind}: the build "
            "has no LCD or the full-chip QEMU does not model that LCD path)"
        )
    from .suite_helpers.simulator import Display

    return Display(client)


@pytest.fixture(scope="session")
def touch():
    """The emulated FT6146 touch controller of a ``qemu_system`` session."""
    client = _host_simulator_client("touch")
    info = client.info()
    touch_info = info.get("touch") or {}
    if not touch_info.get("available"):
        pytest.fail(
            "this build/board has no emulated touch controller: the firmware "
            "does not select the FT6146 touch driver"
        )
    from .suite_helpers.simulator import Touch

    return Touch(client)


def _resolved_data() -> Dict[str, Any]:
    """The runner-written params document, read fresh each time it is asked for.

    Encoded as JSON in a file whose path arrives in ``SIFLI_TEST_DATA_FILE``.
    Reading it through the environment path -- rather than caching the values in
    a variable at import -- keeps one definition of the format: the runner writes
    it, this reads it.

    A missing variable is a skip, not a failure: the suite was started by hand
    rather than by ``sdk.py test run``, which is the same situation
    :func:`_require` handles for the DUT's coordinates. A malformed file, on the
    other hand, is a runner bug and raises.
    """
    path = _require(ENV_DATA_FILE)
    try:
        with open(path, "r", encoding="utf-8") as handle:
            data = json.load(handle)
    except OSError as exc:
        raise RuntimeError(f"cannot read {ENV_DATA_FILE} ({path}): {exc}") from exc
    except ValueError as exc:
        raise RuntimeError(f"{ENV_DATA_FILE} ({path}) is not valid JSON: {exc}") from exc
    if not isinstance(data, dict):
        raise RuntimeError(f"{ENV_DATA_FILE} ({path}) must contain a JSON object")
    return data


@pytest.fixture(scope="session")
def task_context() -> Dict[str, Any]:
    """Scheduler duration_seconds, version and .product fields for this run only."""
    if not os.environ.get(ENV_DATA_FILE):
        return {}
    return dict(_resolved_data().get("task_context") or {})


@pytest.fixture(scope="session")
def params() -> Dict[str, Any]:
    """The declared parameters this test case asked for.

    Only the keys the testcase declared in its ``params:`` block are present;
    fixture options are reached through :meth:`Dut.fixture_options` instead,
    because the contract, not the testcase, decides which of those exist.

    A value is never echoed by the framework: this fixture hands over the value,
    and the runner redacts it from every log and report on the way out.
    """
    return dict(_resolved_data().get("params") or {})


def _host_connection(
    name: str, unavailable_cls
) -> Tuple[LabAgentClient, str]:
    """The agent connection a host capability uses.

    Read straight from the environment rather than through ``dut``: a host
    capability needs the agent, not the board, and ``dut`` would skip a suite
    started without coordinates instead of failing it. A paired run has no
    single testbed to attach to, so it is refused here too.
    """
    if os.environ.get(ENV_DUTS_FILE):
        raise unavailable_cls(
            f"{name} belongs to one testbed, and a paired run has several; "
            "ask the role whose board the port is plugged into"
        )
    agent_url = os.environ.get(ENV_AGENT_URL)
    testbed_id = os.environ.get(ENV_TESTBED_ID)
    if not agent_url or not testbed_id:
        missing = [
            variable
            for variable, value in (
                (ENV_AGENT_URL, agent_url),
                (ENV_TESTBED_ID, testbed_id),
            )
            if not value
        ]
        raise unavailable_cls(
            f"{name} needs the Lab Agent connection the runner opens for the "
            f"DUT ({' and '.join(missing)} not set); start the suite with "
            "`sdk.py test run`."
        )
    return LabAgentClient(agent_url), testbed_id


def _host_session(
    name: str, factory, *, unavailable_cls, error_cls, view: str = None
):
    """Open one testbed-level host capability for a suite.

    Every host capability shares these declaration checks and this teardown;
    only the client opened and its error family differ, and both come from
    :class:`~lab.runner.host_instruments.HostInstrument`. The generated fixtures
    stay thin so pytest sees one fixture per name.
    """
    declared = [
        spec
        for spec in _declared_fixtures()
        if parse_fixture_ref(spec).name == name
    ]
    if not declared:
        raise unavailable_cls(
            f"this suite needs the {name} fixture, but the test case did not "
            f'declare it: add "fixture: {name}" under harness_config.'
        )
    if len(declared) > 1:
        raise error_cls(
            f"the test case declares {name} more than once: {declared}. "
            f"There is one host-side {view or name} view per bench."
        )
    reference = parse_fixture_ref(declared[0])
    if reference.param or reference.instance:
        raise error_cls(
            f"{name} takes no capability or instance parameter, got "
            f"{declared[0]!r}; write it as plain `fixture: {name}`."
        )

    client, testbed_id = _host_connection(name, unavailable_cls)

    session = factory(client, testbed_id)
    # Raises the capability's Unavailable when the backend is missing or the
    # agent is older than these routes -- still an error, never a skip.
    session.require_supported()
    try:
        yield session
    finally:
        session.close()


def _make_host_fixture(entry: HostInstrument):
    """Build the session fixture that opens one host capability.

    The body is :func:`_host_session` and nothing else, so the declaration
    checks, the ``require_supported`` call and the close stay in one place: a
    capability named in ``HOST_INSTRUMENTS`` needs no code of its own here.
    """

    def _fixture():
        yield from _host_session(
            entry.name,
            entry.client,
            unavailable_cls=entry.unavailable,
            error_cls=entry.error,
            view=entry.view,
        )

    _fixture.__name__ = entry.name
    _fixture.__doc__ = entry.doc
    return pytest.fixture(scope="session", name=entry.name)(_fixture)


def _declared_fixtures() -> List[str]:
    """The fixture specs this test case declared, from the runner's environment.

    Encoded as a JSON array: a fixture parameter may contain a comma, which any
    delimiter-based format would split. A malformed value is an error rather
    than an empty list -- silently reading it as "no fixtures" would turn a
    misconfigured run into a suite of skips that look like a missing
    declaration.
    """
    raw = os.environ.get(ENV_FIXTURES, "")
    if not raw:
        return []
    try:
        decoded = json.loads(raw)
    except ValueError as exc:
        raise RuntimeError(
            f"{ENV_FIXTURES} is not valid JSON ({raw!r}); the runner writes this "
            "variable, so a hand-rolled value is a mistake"
        ) from exc
    if not isinstance(decoded, list):
        raise RuntimeError(
            f"{ENV_FIXTURES} must be a JSON array of fixture specs, got {raw!r}"
        )
    return [str(entry) for entry in decoded]


def _declared_consoles() -> Tuple[str, ...]:
    """The DUT console names this test case declared, from the environment.

    Same format and the same reasoning as :func:`_declared_fixtures`: a JSON
    array, and a malformed value is an error rather than an empty list, because
    reading it as "no consoles" would turn a runner bug into a suite that cannot
    reach a console the test asked for.
    """
    raw = os.environ.get(ENV_CONSOLES, "")
    if not raw:
        return ()
    try:
        decoded = json.loads(raw)
    except ValueError as exc:
        raise RuntimeError(
            f"{ENV_CONSOLES} is not valid JSON ({raw!r}); the runner writes this "
            "variable, so a hand-rolled value is a mistake"
        ) from exc
    if not isinstance(decoded, list):
        raise RuntimeError(
            f"{ENV_CONSOLES} must be a JSON array of console names, got {raw!r}"
        )
    return tuple(str(entry) for entry in decoded)


def _make_instrument_fixture(name: str, factory):
    """Build one session fixture that opens ``name`` and yields ``factory``.

    The declared spec, not the bare name, is the stream: ``bt_peer@peer1:ble``
    pins one of several same-named instruments, and the agent resolves it with
    `FixtureRef.accepts` (an exact spec wins over a merely-satisfying one). The
    part after the colon is the capability the firmware must advertise, so a
    mis-flashed lab fails at construction rather than at the first command.
    """

    def _fixture(dut: Dut):
        if isinstance(dut, DutGroup):
            pytest.fail(
                f"the {name} instrument belongs to one testbed, and a paired "
                "run has several"
            )
        declared = [
            spec
            for spec in _declared_fixtures()
            if parse_fixture_ref(spec).name == name
        ]
        if not declared:
            pytest.skip(
                f"this suite needs the {name} instrument, but the test case did "
                f'not declare it: add "fixture: {name}:<capability>" under '
                "harness_config."
            )
        if len(declared) > 1:
            pytest.fail(
                f"the test case declares {name} more than once: {declared}. "
                "A fixture resolves to one instrument; pin one spec or split the case."
            )

        # Taken only so the instrument belongs to the same session as the DUT;
        # its coordinates are not used, and nothing is built or flashed for it.
        _ = dut

        client = LabAgentClient(_require(ENV_AGENT_URL))
        testbed_id = _require(ENV_TESTBED_ID)
        spec = declared[0]
        # The capability list, without the instance pin:
        # `bt_peer@peer1:ble,classic` asks the image for `ble` and `classic`,
        # and asks the lab for the instrument called `peer1`.
        capability = parse_fixture_ref(spec).param or ""

        instrument_console = client.console_for(testbed_id, stream=spec)
        instrument_console.open()
        # Deliberately not closing the stream in a teardown: the runner reads
        # every open instrument's retained transcript right before it releases
        # the testbed and writes it next to `device.log` as `<fixture>.log`.
        yield factory(InstrumentConsole(instrument_console), capability=capability)

    _fixture.__name__ = name
    _fixture.__doc__ = (
        f"The {name!r} instrument declared by "
        f"``harness_config.fixture: {name}:<capability>``."
    )
    return pytest.fixture(scope="session", name=name)(_fixture)


def _install_fixture(name: str, factory) -> None:
    """Bind one instrument fixture into this plugin module."""
    _check_fixture_name(name)
    globals()[name] = _make_instrument_fixture(name, factory)


#: Set once pytest has configured this plugin; after that, a registration can
#: still install its fixture, which is what makes a late `register_instrument()`
#: useful instead of a silent no-op.
_configured = False


def pytest_configure(config) -> None:
    """Install a fixture for every host capability and instrument."""
    global _configured
    _configured = True
    # Host capabilities first: their names are the framework's own, and the
    # instrument loop below installs arbitrary registrations.
    for _entry in HOST_INSTRUMENTS.values():
        _install_host_fixture(_entry)
    for _name, _factory in INSTRUMENTS.items():
        _install_fixture(_name, _factory)


def _check_host_fixture_name(name: str) -> None:
    """Refuse a host capability name that cannot be installed.

    The names in ``HOST_FIXTURE_NAMES`` are exactly what this loop installs, so
    they are the one group :func:`_refuse_fixture_name` does not refuse here.
    Everything else is the same rule as for an instrument: an identifier, and
    no collision with a framework fixture, a pytest built-in or a name this
    module imports.
    """
    _refuse_fixture_name(name, own_names=HOST_FIXTURE_NAMES)


def _install_host_fixture(entry: HostInstrument) -> None:
    """Bind one host capability's fixture into this plugin module."""
    _check_host_fixture_name(entry.name)
    globals()[entry.name] = _make_host_fixture(entry)


def register_instrument_fixture(name: str, factory) -> None:
    """Called by the registry for every instrument, including late ones."""
    if _configured:
        _install_fixture(name, factory)


#: Reject a registration that would shadow the framework or cannot be a fixture
#: name. This is checked at import time, where the mistake is cheap to see.
#: Names already bound in this module: assigning a fixture over one of them
#: would silently replace an import the plugin depends on.
_MODULE_NAMES = frozenset(globals())


def _refuse_fixture_name(name: str, *, own_names: frozenset = frozenset()) -> None:
    """Refuse a name that cannot be installed as a fixture in this module.

    One rule for both loops: a name must be a Python identifier, and must not
    shadow a framework fixture or a pytest built-in (``RESERVED_NAMES``), a
    name this plugin imports (``_MODULE_NAMES``), or a host capability the
    plugin installs itself (``HOST_FIXTURE_NAMES``) -- the last of these is
    what keeps a registered instrument from taking a host fixture's name, and
    would otherwise be a suite silently driving a different object.

    ``own_names`` is the group the calling loop installs itself; those it may
    bind. It is passed explicitly so the two loops differ in one argument
    rather than in what they check.
    """
    taken = RESERVED_NAMES | _MODULE_NAMES | (HOST_FIXTURE_NAMES - own_names)
    if not name.isidentifier():
        raise RuntimeError(
            f"fixture name {name!r} cannot be installed: it is not a Python "
            "identifier"
        )
    if name in taken:
        raise RuntimeError(
            f"fixture name {name!r} cannot be installed: it must not shadow a "
            f"framework fixture, a pytest built-in, a host capability or a "
            f"name this plugin imports ({sorted(taken)})"
        )


def _check_fixture_name(name: str) -> None:
    """Refuse an instrument name another table already owns.

    No ``own_names``: an instrument owns nothing, so a host capability's name
    is always a collision.
    """
    _refuse_fixture_name(name)


for _name in INSTRUMENTS:
    _check_fixture_name(_name)
for _name in HOST_FIXTURE_NAMES:
    _check_host_fixture_name(_name)
# The fixtures themselves are installed by `pytest_configure`, so a
# registration made after this module loaded still gets one.
