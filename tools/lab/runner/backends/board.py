# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Tier A: a real board, reached through a Lab Agent.

The ordering in :meth:`BoardBackend.open` is the part worth reading, because
each step exists to prevent a specific and quiet failure:

1. **package and send the build** -- before any hardware is claimed, because a
   build directory missing its manifest is a local mistake. Nothing on this side
   names a path afterwards: the agent flashes what it unpacked itself.
2. **allocate** -- one test program per testbed, so two runs cannot interleave.
3. **flash** -- with the console still *closed*. For a board flashed over UART
   the console port *is* the download port, so the two cannot be open at once.
4. **open the console** -- before the reset, not after. A test that declared
   named DUT consoles (``consoles: [lcpu]``) has each of them opened here too:
   they belong to other cores of the same board, and those cores boot with it.
5. **reset** -- last, so the boot log lands in an already-open console's buffer.

If step 4 came after step 5, the earliest lines of the boot log would race the
serial port being opened, and a ``console`` harness asserting on the banner would
fail intermittently for a reason that has nothing to do with the firmware. That
race is the classic reason an embedded test suite is called flaky.

:meth:`BoardBackend.open_group` follows the same order for a pair of wired
boards, with one deliberate difference: it never resets anything. Which end of a
paired test must be ready first is the test's own knowledge, so the suite brings
the roles up through ``Dut.reset()`` and the framework only guarantees that
every console was open before the suite saw it.
"""

from __future__ import annotations

import base64
import os
from typing import Dict
from typing import List
from typing import Optional

from ..agent_client import LabAgentClient
from ..agent_client import RemoteConsole
from ..agent_client import require_duts
from ..agent_client import require_group
from ..errors import BackendError
from ..errors import LabAgentError
from ..firmware import build_package
from ..fixtures import testbeds_from_descriptions
from ..model import ConsoleConfig
from ..model import DutPlan
from ..model import TestInstance
from ..platforms import jlink_device
from ..report import dut_log_names
from ..version import package_root
from ..version import revision
from .base import Backend
from .base import Session

#: The role name a single-DUT allocation uses. It is a name for the one board,
#: not a concept the test declares: the suite still receives a plain ``Dut``.
SINGLE_ROLE = "dut"


class BoardSession:
    """A board held for the duration of one test."""

    def __init__(
        self,
        client: LabAgentClient,
        testbed_id: str,
        console: RemoteConsole,
        platform: str,
        holder: Optional[str],
        manual_reset: bool = False,
        agent_revision: str = "",
        group: Optional[str] = None,
        consoles: Optional[Dict[str, RemoteConsole]] = None,
    ) -> None:
        self._client = client
        self.testbed_id = testbed_id
        #: The allocation this board was handed out in. For a single-DUT run it
        #: is the testbed's own name, which is what one release call covers both.
        self.group = group or testbed_id
        self.console = console
        #: The DUT's named consoles the runner opened before the reset, keyed by
        #: role (``lcpu``). Their transcripts are written beside ``device.log``,
        #: one file per name.
        self.consoles: Dict[str, RemoteConsole] = dict(consoles or {})
        self.platform = platform
        self.holder = holder
        #: This board has no probe: its reset button is the operator's job.
        self.manual_reset = manual_reset
        #: What the agent says it was built from. Carried on the session so the
        #: run's report can say which two revisions produced the result.
        self.agent_revision = agent_revision
        #: Set only once the group release has succeeded. Until then a caller
        #: may call :meth:`close` again: the agent keeps a group whose member
        #: failed to clean up, and a retry is the only way to free it.
        self._released = False
        self._transcript: Optional[str] = None
        self._dropped = 0

    @property
    def transcript(self) -> str:
        """Everything the device said, as far as the agent still retains it.

        Read once and cached, because the agent drops the whole console stream
        on ``console_close`` -- so this is only answerable while the session is
        open, and the runner asks for it before closing.

        The read uses an explicit cursor of 0 and so does not disturb the cursor
        the harness has been reading through. The agent answers it immediately:
        ``ConsoleStream.read_from`` returns the whole retained buffer as soon as
        anything is buffered, without waiting out the timeout.

        The trimmed-byte count is derived rather than reported -- the agent's
        read response carries no equivalent of ``_dropped``, but reading from 0
        returns the entire retained buffer alongside the absolute end cursor, so
        the difference is exactly what the cap discarded.
        """
        if self._transcript is None:
            try:
                data, end = self.console.read_from(0, 0.0)
            except Exception:
                # No transcript is a degraded result, not a failed test: the
                # harness's own verdict still stands.
                data, end = "", 0
            self._transcript = data
            self._dropped = max(0, int(end) - len(data))
        return self._transcript

    @property
    def dropped(self) -> int:
        """Bytes the agent's buffer cap trimmed off the head; see transcript."""
        if self._transcript is None:
            _ = self.transcript
        return self._dropped

    def instrument_transcript(self, stream: str) -> Optional[str]:
        """What an instrument console said, or ``None`` if it was never opened.

        The same read-from-zero the DUT's transcript uses, on a sibling stream:
        the agent keeps each instrument's console separately, and it closes them
        with the testbed, so this is answerable only while the session is open.

        ``None`` only for the agent's "this console is not open" (409): "the
        test never opened it" must not be written out as an empty log, and it
        must not be confused with a failure to collect evidence either -- that
        is raised, so the caller can record it instead of silently losing the
        transcript.
        """
        try:
            data, _end = self.console.for_stream(stream).read_from(0, 0.0)
        except LabAgentError as exc:
            if exc.status == 409:
                return None
            raise
        return data

    def console_transcript(self, name: str) -> Optional[str]:
        """What one named DUT console said, or ``None`` if it was never opened.

        The same read-from-zero the DUT's transcript uses, on a sibling stream.
        ``None`` covers a console this run did not open (a harness that does not
        use named consoles), so the runner does not write a blank file claiming
        a silent port; an agent failure is raised for the caller to record.
        """
        console = self.consoles.get(name)
        if console is None:
            return None
        try:
            data, _end = console.read_from(0, 0.0)
        except LabAgentError as exc:
            if exc.status == 409:
                return None
            raise
        return data

    def close(self) -> None:
        """Close the console and give the testbed back.

        Both steps are attempted even if the first fails: a stuck console must
        not also cost the lab a board. The session counts as closed only once
        the release succeeded, so a caller that saw it fail can retry.
        """
        if self._released:
            return

        for name in self.consoles:
            try:
                self._client.console_close(
                    self.testbed_id, stream=f"dut:{name}"
                )
            except Exception:
                # Best effort -- `release` below tears the console down anyway.
                pass

        try:
            self._client.console_close(self.testbed_id)
        except Exception:
            # Best effort -- `release` below tears the console down anyway.
            pass

        self._client.release(self.group, self.holder)
        self._released = True


class DutHandle:
    """One board of a group, and the console that reaches it."""

    def __init__(
        self,
        role: str,
        testbed_id: str,
        platform: str,
        reset: str,
        console: RemoteConsole,
    ) -> None:
        self.role = role
        self.testbed_id = testbed_id
        self.platform = platform
        #: How this board is reset: ``jlink``, ``auto`` or ``manual``. The suite
        #: acts on it; the framework only reports what the lab said.
        self.reset = reset
        self.console = console


class GroupBoardSession:
    """Several wired boards held together for the duration of one test.

    The :class:`Session` contract has room for one console, so :attr:`console`
    is the first role's (``start_order``'s first, which is the end a paired test
    usually brings up first). Each board's own stream is in :attr:`duts`, keyed
    by role, with its own cursor; a suite that needs both reads them there.

    Closing releases the whole group: a single released member would leave the
    other board held by a run nobody can see any more.
    """

    def __init__(
        self,
        client: LabAgentClient,
        group: str,
        duts: Dict[str, DutHandle],
        start_order: List[str],
        holder: Optional[str],
        agent_revision: str = "",
    ) -> None:
        self._client = client
        self.group = group
        self.duts = duts
        self.start_order = list(start_order)
        self.holder = holder
        #: No single board to name: the group is what was allocated.
        self.testbed_id: Optional[str] = None
        platforms = {dut.platform for dut in duts.values()}
        #: The platform every role shares, or empty when they differ -- the same
        #: rule the report uses, because there is no single value to claim.
        self.platform = platforms.pop() if len(platforms) == 1 else ""
        self.agent_revision = agent_revision
        self.manual_reset = any(dut.reset == "manual" for dut in duts.values())
        #: Roles whose board may need a person to press its reset button, named
        #: so the one confirmation the runner asks for can say which board.
        self.manual_members = [
            f"{dut.role} ({dut.testbed_id})"
            for dut in duts.values()
            if dut.reset == "manual"
        ]
        #: Set only once the group release has succeeded; a retry after a member
        #: failed to clean up has to be able to send the request again.
        self._released = False
        self._transcripts: Optional[Dict[str, str]] = None
        self._dropped = 0

    @property
    def console(self) -> RemoteConsole:
        """The first role's console; every role's own stream is in ``duts``."""
        first = self.start_order[0] if self.start_order else next(iter(self.duts))
        return self.duts[first].console

    @property
    def transcript(self) -> str:
        """Every role's transcript, each under a header naming its board.

        Read once and cached, while the consoles are still open -- the agent
        drops a stream on ``console_close``. Concatenated rather than kept
        apart so ``device.log`` holds the whole conversation in one place.
        """
        return "".join(
            f"===== role {role}: {self.duts[role].testbed_id} "
            f"({self.duts[role].platform}) =====\n{text}"
            for role, text in self._read_transcripts().items()
        )

    def dut_transcripts(self) -> Dict[str, str]:
        """One transcript per role, for the per-role log files.

        The same reads :attr:`transcript` uses, returned unheaded: each file is
        that board's own words, verbatim.
        """
        return dict(self._read_transcripts())

    def _read_transcripts(self) -> Dict[str, str]:
        if self._transcripts is None:
            transcripts: Dict[str, str] = {}
            dropped = 0
            for role, dut in self.duts.items():
                try:
                    data, end = dut.console.read_from(0, 0.0)
                except Exception:
                    # No transcript is a degraded result, not a failed test.
                    data, end = "", 0
                transcripts[role] = data
                dropped += max(0, int(end) - len(data))
            self._transcripts = transcripts
            self._dropped = dropped
        return self._transcripts

    @property
    def dropped(self) -> int:
        """Bytes the agents' buffer caps trimmed; see transcript."""
        if self._transcripts is None:
            _ = self.transcript
        return self._dropped

    def close(self) -> None:
        """Close every console and give the whole group back.

        Both steps are attempted even if one fails: a stuck console must not
        also cost the lab a pair. The session counts as closed only once the
        release succeeded, so a retry can free a group whose member failed to
        clean up.
        """
        if self._released:
            return

        for dut in self.duts.values():
            try:
                self._client.console_close(dut.testbed_id)
            except Exception:
                # Best effort -- `release` below tears the console down anyway.
                pass

        self._client.release(self.group, self.holder)
        self._released = True


def _save_flash_log(result, out_dir: Optional[str], name: str = "burn.log") -> None:
    if not out_dir or not isinstance(result, dict):
        return
    flash_log = result.get("flash_log")
    if isinstance(flash_log, dict):
        encoded = flash_log.get("data")
        if isinstance(encoded, str):
            try:
                data = base64.b64decode(encoded, validate=True)
            except (ValueError, base64.binascii.Error):
                data = b""
            if data:
                os.makedirs(out_dir, exist_ok=True)
                with open(os.path.join(out_dir, name), "wb") as handle:
                    handle.write(data)


class BoardBackend(Backend):
    """Runs tests on hardware allocated from a Lab Agent."""

    name = "board"
    requires_lab_agent = True

    def __init__(self, client: LabAgentClient) -> None:
        self.client = client

    def _package(
        self, instance: TestInstance, platform: str, build_dir: Optional[str]
    ) -> bytes:
        """The build to send, as one package.

        Built before any hardware is claimed: a build directory that is missing
        the manifest it needs is a local mistake, and discovering it while
        holding somebody's bench is both rude and slow.
        """
        if not build_dir:
            raise BackendError(
                f'"{instance.id}": a board run has to send a build, and none was '
                "planned for this instance"
            )
        metadata = {
            "platform": platform,
            "board": os.path.basename(os.path.normpath(build_dir)),
            # Which checkout built this. Recorded rather than enforced: see
            # lab.runner.version.
            "sdk_commit": revision(package_root()),
        }
        # Only a probe needs this, and which route the lab takes is not known
        # here -- the same reason both manifests travel. Omitted when the board
        # declares none, so the lab falls back to its own checkout instead of
        # being handed an empty name.
        device = jlink_device(platform)
        if device:
            metadata["jlink_device"] = device
        return build_package(build_dir, metadata)

    def open(
        self,
        instance: TestInstance,
        platform: str,
        build_dir: Optional[str] = None,
        holder: Optional[str] = None,
        will_confirm_boot: bool = False,
        out_dir: Optional[str] = None,
    ) -> BoardSession:
        fixtures = [fixture.spec for fixture in instance.fixtures]

        # Local work first, so a broken build directory never costs a bench.
        package = self._package(instance, platform, build_dir)

        allocation = self.client.allocate(
            [{"role": SINGLE_ROLE, "platform": platform, "fixtures": fixtures}],
            holder=holder,
        )
        group = ""
        try:
            group = require_group(allocation)
            entry = require_duts(allocation, [SINGLE_ROLE])[SINGLE_ROLE]
        except Exception as exc:
            # An answer this side cannot read is still an answer that may have
            # claimed a board; give back what can be named.
            if group:
                try:
                    self.client.release(group, holder)
                except Exception:
                    pass
            raise BackendError(
                f'"{instance.id}": the allocation was unusable: {exc}'
            ) from exc

        testbed_id = str(entry["testbed"])
        resolved_platform = str(entry.get("platform") or platform)
        # How the board will be booted, as the agent reported it while handing
        # the testbed over. Read here rather than after the reset, because the
        # one thing that makes a manual reset unusable is a property of the
        # testcase -- known now, and expensive to discover after a flash.
        #
        # Only ``manual`` reaches the gate below. ``auto`` is the same probe-less
        # bench carrying the opposite promise -- its boot is the download's --
        # so it needs no gate and no prompt, and asking the caller to vouch for
        # it per run was always the wrong place for a fact the lab's own config
        # already states.
        manual_reset = str(entry.get("reset", "jlink")).lower() == "manual"
        # A harness that writes before it reads is the one a hand-booted board
        # cannot be gated by. `autorun` takes unity out of that set: the firmware
        # reports by itself, so there is no command to lose.
        autorun = bool(instance.harness_config.get("autorun"))

        #: Named DUT consoles this run opens and must give back on failure. The
        #: main console is tracked separately because its open is the point the
        #: two become independent streams.
        console_opened = False
        named_opened: Dict[str, RemoteConsole] = {}
        attempted_named: List[str] = []

        try:
            if (
                manual_reset
                and instance.harness == "unity"
                and not autorun
                and not will_confirm_boot
            ):
                # Named explicitly rather than "anything but console": the
                # unity harness writes its run command as its very first
                # action, by construction. With something to gate the boot --
                # an operator pressing Enter once they have seen it come up --
                # that stops being a race and unity is as usable here as
                # anywhere. Without a gate it cannot be made to work, and the
                # failure it produces ("no Unity summary line found") reads
                # like a firmware fault. `autorun` removes the premise rather
                # than gating it: nothing is sent, so nothing can be lost.
                #
                # So there are two exits where the caller stands -- an operator
                # who will press the button, or the firmware reporting by itself
                # -- and one where the lab owner does: declaring the bench
                # `auto`, which says the download's own boot is reliable. That
                # last one is a fact about their wiring, and it is the same
                # every run, which is why it is not an argument to this call.
                raise BackendError(
                    f'"{instance.id}": testbed {testbed_id} is booted by hand, '
                    "and the unity harness sends its run command before it "
                    "reads anything. That command does not survive the boot "
                    "which follows, so the run would burn its entire timeout "
                    "and then report a missing Unity summary, which reads as a "
                    "firmware fault rather than this. Either set "
                    "harness_config.autorun, so the firmware reports by itself "
                    "and there is no command to lose, or run it from a terminal "
                    "where the runner stops and an operator confirms the boot, "
                    "or declare this testbed's reset method as 'auto' in the "
                    "lab's runner config, if the download's own boot is what "
                    "resets it. The console harness, and any pytest suite that "
                    "reads before it writes, need none of the three."
                )

            console = self.client.console_for(testbed_id)

            # What the board declares about its extra consoles, checked before
            # a port is touched: the plan refuses this case already, so arriving
            # here with a missing name means the two sides disagree about the
            # lab, and opening the rest of the board first would only make the
            # same mistake harder to read.
            named_configs = self._testbed_consoles(testbed_id, instance)

            # Send the build, then flash from what the agent unpacked. Nothing
            # here names a path on this machine: the two sides need share no
            # filesystem, which is the whole reason the package travels.
            token = str(self.client.upload_firmware(testbed_id, package)["token"])

            # Fixtures and flash, but explicitly NOT the reset: the console has
            # to be open first (see the module docstring).
            prepare_result = self.client.prepare(
                testbed_id,
                firmware=token,
                reset=False,
                board=platform,
            )
            _save_flash_log(prepare_result, out_dir)
            self.client.console_open(testbed_id)
            console_opened = True
            # Named consoles open next, for the same reason the main one does:
            # a core resets together with the board, so anything it prints about
            # its own boot is gone if the port is opened afterwards.
            for name, config in named_configs.items():
                attempted_named.append(name)
                try:
                    self.client.console_open(
                        testbed_id, stream=f"dut:{name}"
                    )
                except Exception as exc:
                    raise BackendError(
                        f'"{instance.id}": opening console "{name}" of testbed '
                        f"{testbed_id} on {config.port} failed: {exc}"
                    ) from exc
                named_opened[name] = self.client.console_for(
                    testbed_id, stream=f"dut:{name}"
                )
            self.client.reset(testbed_id)
        except BackendError:
            # Already says what is wrong; give back the board and every stream
            # this call opened, so a retry starts from a clean testbed.
            self._give_back(
                group, holder, testbed_id, console_opened, attempted_named
            )
            raise
        except Exception as exc:
            # Never leave a testbed allocated behind a failed preparation.
            self._give_back(
                group, holder, testbed_id, console_opened, attempted_named
            )
            raise BackendError(
                f"Preparing testbed {testbed_id} failed: {exc}"
            ) from exc

        return BoardSession(
            client=self.client,
            testbed_id=testbed_id,
            console=console,
            platform=resolved_platform,
            holder=holder,
            manual_reset=manual_reset,
            agent_revision=str(allocation.get("revision") or ""),
            group=group,
            consoles=named_opened,
        )

    def _testbed_consoles(
        self, testbed_id: str, instance: TestInstance
    ) -> Dict[str, ConsoleConfig]:
        """The named consoles of the allocated testbed, for this run in order.

        Read from ``GET /testbeds`` rather than from the allocation: the
        allocation names a board, and which consoles it declares is a property
        of the lab's binding that the SDK side already knows how to parse. This
        is the defence behind the plan's pre-build check; it also supplies the
        port, so an open failure can say which one is busy.

        Only named consoles are opened, and only for the pytest harness -- the
        other harnesses read one console by construction.
        """
        if not instance.consoles or instance.harness != "pytest":
            return {}
        try:
            testbeds = testbeds_from_descriptions(self.client.testbeds())
        except LabAgentError as exc:
            raise BackendError(
                f'"{instance.id}": cannot read the consoles of testbed '
                f"{testbed_id}: {exc}"
            ) from exc
        testbed = next((item for item in testbeds if item.id == testbed_id), None)
        if testbed is None:
            raise BackendError(
                f'"{instance.id}": testbed {testbed_id} is not in the agent\'s '
                "inventory, so its consoles cannot be resolved"
            )
        missing = [
            name for name in instance.consoles if name not in testbed.consoles
        ]
        if missing:
            available = ", ".join(sorted(testbed.consoles)) or "none"
            raise BackendError(
                f'"{instance.id}": testbed {testbed_id} does not declare '
                f'console(s) {", ".join(missing)} (it declares: {available})'
            )
        return {name: testbed.consoles[name] for name in instance.consoles}

    def _give_back(
        self,
        group: str,
        holder: Optional[str],
        testbed_id: str,
        console_opened: bool,
        named: List[str],
    ) -> None:
        """Close every stream this call opened, then release the testbed.

        Best effort throughout: the caller is already raising the failure that
        brought it here, and a cleanup error must not replace it. The agent
        closes whatever is left when the release lands.
        """
        for name in named:
            try:
                self.client.console_close(testbed_id, stream=f"dut:{name}")
            except Exception:
                pass
        if console_opened:
            try:
                self.client.console_close(testbed_id)
            except Exception:
                pass
        try:
            self.client.release(group, holder)
        except Exception:
            pass

    def open_group(
        self,
        instance: TestInstance,
        duts: Dict[str, DutPlan],
        holder: Optional[str] = None,
        out_dir: Optional[str] = None,
    ) -> GroupBoardSession:
        """Prepare every role's board as one allocation. No reset, on purpose.

        Every package is built before hardware is claimed, for the same reason
        the single-board path gives: a broken build is a local mistake, and
        discovering it while holding a pair costs the bench. The boards are then
        uploaded, flashed and given a console in ``start_order``. Nothing is
        reset here, because the order a paired test needs -- one end ready
        before the other speaks -- is known only to the suite.

        The order matters even at this stage on a bench whose reset is the
        download itself: the first board flashed starts running immediately,
        and flashing its peer afterwards can leave it mid-transfer. Bringing up
        the end that must be ready first keeps that from happening.
        """
        roles = [dut.role for dut in instance.duts]
        if not roles or set(roles) != set(duts):
            raise BackendError(
                f'"{instance.id}": the multi-DUT plan and the testcase disagree '
                f'on roles ({", ".join(roles)} vs {", ".join(duts)})'
            )
        order = list(instance.start_order or roles)
        if sorted(order) != sorted(roles):
            raise BackendError(
                f'"{instance.id}": start_order {order} does not order the roles '
                f'{roles}; every role has to appear exactly once'
            )
        fixtures = [fixture.spec for fixture in instance.fixtures]

        packages = {
            role: self._package(instance, duts[role].platform, duts[role].build_dir)
            for role in roles
        }

        allocation = self.client.allocate(
            [
                {
                    "role": role,
                    "platform": duts[role].platform,
                    "fixtures": fixtures,
                }
                for role in roles
            ],
            holder=holder,
        )
        group = ""
        role: Optional[str] = None
        try:
            group = require_group(allocation)
            table = require_duts(allocation, roles)
            # The key set is all the protocol promises, not the platforms: an
            # agent that answered with the two boards swapped would otherwise
            # be flashed as if it were right, and a pair whose ends are
            # symmetric could then pass while testing the wrong board.
            for role in roles:
                reported = table[role].get("platform")
                if reported is not None and str(reported) != duts[role].platform:
                    raise BackendError(
                        f'The Lab Agent put role "{role}" on platform '
                        f'"{reported}", but the plan built it for '
                        f'"{duts[role].platform}"'
                    )

            tokens: Dict[str, str] = {}
            for role in order:
                testbed_id = str(table[role]["testbed"])
                tokens[role] = str(
                    self.client.upload_firmware(testbed_id, packages[role])["token"]
                )
            burn_dir = os.path.join(out_dir, "burn") if out_dir else None
            names = dut_log_names(roles)
            for role in order:
                prepared = self.client.prepare(
                    str(table[role]["testbed"]),
                    firmware=tokens[role],
                    reset=False,
                    board=duts[role].platform,
                )
                _save_flash_log(prepared, burn_dir, names[role])
            for role in order:
                self.client.console_open(str(table[role]["testbed"]))

            # Inside the same guard: building a console handle can fail too, and
            # the group is already claimed by this point.
            handles: Dict[str, DutHandle] = {}
            for role in roles:
                handles[role] = DutHandle(
                    role=role,
                    testbed_id=str(table[role]["testbed"]),
                    platform=str(
                        table[role].get("platform") or duts[role].platform
                    ),
                    reset=str(table[role].get("reset") or "jlink").lower(),
                    console=self.client.console_for(str(table[role]["testbed"])),
                )
        except Exception as exc:
            # All or nothing: a half-prepared pair is given back whole before
            # the error leaves this method.
            if group:
                try:
                    self.client.release(group, holder)
                except Exception:
                    pass
            where = f'role "{role}" of group ' if role else "group "
            raise BackendError(
                f'"{instance.id}": preparing {where}{group or "?"} failed: {exc}'
            ) from exc

        return GroupBoardSession(
            client=self.client,
            group=group,
            duts=handles,
            start_order=list(order),
            holder=holder,
            agent_revision=str(allocation.get("revision") or ""),
        )
