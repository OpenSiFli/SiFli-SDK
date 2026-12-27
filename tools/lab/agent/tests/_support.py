# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Shared helpers and fakes for the Lab Agent self-tests.

These run without hardware. The console and probe are faked at the transport
boundary -- the two injection seams on :class:`~lab.agent.testbed.TestBedRuntime`
-- so everything above them (buffer, cursor arithmetic, allocation, the HTTP
surface) is the real implementation under test.
"""

from __future__ import annotations

import json
import os
import sys
import tempfile
import textwrap
import time
import unittest
from typing import List
from typing import Optional

#: ``tools/`` -- holds the ``lab`` package (``agent``, ``runner``, ``la_analysis``).
TOOLS_DIR = os.path.dirname(
    os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
)

if TOOLS_DIR not in sys.path:
    sys.path.insert(0, TOOLS_DIR)


def serial_port_for_test(index: int) -> str:
    """Return a valid direct serial port name for the active host OS."""
    from lab.agent.config import _host_os

    host = _host_os()
    if host == "windows":
        return f"COM{index}"
    if host == "macos":
        return f"/dev/cu.usbmodem{index}"
    return f"/dev/ttyACM{index}"


class FakeSerialTransport:
    """A console that replays a scripted transcript.

    Output is dripped a character at a time by default, which is the harshest
    realistic chunking: the console has no line discipline
    (``FINSH_ECHO_DISABLE_DEFAULT=1``) and ``RT_CONSOLEBUF_SIZE`` is 128, so
    lines genuinely arrive split.
    """

    def __init__(self, script: str = "", chunk: int = 1) -> None:
        self.script = script
        self.chunk = max(1, chunk)
        self.written: List[str] = []
        self.opened = 0
        self.closed = 0
        self._cursor = 0
        self.fail_reads = False

    def open(self) -> None:
        self.opened += 1

    def close(self) -> None:
        self.closed += 1

    def read(self, timeout: float = 0.05) -> str:
        if self.fail_reads:
            raise OSError("simulated serial failure")
        if self._cursor >= len(self.script):
            # Behave like a real port: block for the timeout, return nothing.
            time.sleep(min(timeout, 0.005))
            return ""
        piece = self.script[self._cursor : self._cursor + self.chunk]
        self._cursor += len(piece)
        return piece

    def write(self, text: str) -> None:
        self.written.append(text)

    @property
    def sent(self) -> str:
        return "".join(self.written)


class FakeJLink:
    """Stands in for a debug probe. Records what it was asked to do."""

    def __init__(self, fail: bool = False) -> None:
        self.fail = fail
        self.resets: List[Optional[str]] = []
        self.flashed: List[str] = []
        self.memory_reads: List[tuple] = []
        #: ``(what, lines)`` for each run_script() call, in order.
        self.scripts: List[tuple] = []
        self.script_files: List[str] = []

    def preamble(self) -> List[str]:
        return ["si SWD", "speed 4000", "connect"]

    def run_script(
        self, lines: List[str], what: str = "script", cwd: Optional[str] = None
    ) -> str:
        if self.fail:
            raise RuntimeError("simulated probe failure")
        self.scripts.append((what, list(lines)))
        return "script ok"

    def reset(self, extra_script: Optional[str] = None) -> str:
        if self.fail:
            raise RuntimeError("simulated probe failure")
        self.resets.append(extra_script)
        return "reset ok"

    def flash(self, build_dir: str) -> str:
        if self.fail:
            raise RuntimeError("simulated probe failure")
        self.flashed.append(build_dir)
        return "flash ok"

    def read_memory(self, address: int, length: int) -> bytes:
        if self.fail:
            raise RuntimeError("simulated probe failure")
        self.memory_reads.append((address, length))
        # Deterministic and address-dependent, so a test can tell a correct
        # read from a shuffled one.
        return bytes((address + offset) & 0xFF for offset in range(length))

    def run_script_file(self, path: str) -> str:
        if self.fail:
            raise RuntimeError("simulated probe failure")
        self.script_files.append(path)
        return "script ok"


#: A minimal but complete runner config, with one 52x-flavoured testbed.
CONFIG_YAML = f"""
runner:
  name: test-runner
  host: 127.0.0.1
  port: 0
  console_poll: 0.01

testbed:
  - id: tb_01
    platform: sf32lb52-lcd_n16r8
    console:
      port: {serial_port_for_test(13)}
    connections:
      - fixture: spi_nor_flash:spi1
      - fixture: i2c_sensor
    jlink:
      serial: "59605049"
    flash:
      method: jlink

  - id: tb_02
    platform: eh-lb563
    console:
      port: {serial_port_for_test(30)}
    connections:
      - fixture: spi_nor_flash:spi1
"""


def allocate_one(manager, role=None, holder=None):
    """Allocate one role named ``dut`` and return the runtime that role got.

    ``role`` is written from a single board's point of view -- ``platform``,
    ``fixtures``, ``testbed_id`` -- and may carry ``holder``, which is a
    property of the allocation rather than of a role; it is moved to where the
    protocol expects it. A single-board allocation is a one-role request, so
    this is the whole of what a single-DUT test has to say.
    """
    from lab.agent.testbed import allocate_request_from_mapping

    body = dict(role or {})
    holder = body.pop("holder", holder)
    body.setdefault("role", "dut")
    request = {"roles": [body]}
    if holder is not None:
        request["holder"] = holder
    allocation = manager.allocate(allocate_request_from_mapping(request))
    return allocation.duts[body["role"]]


class LabTestCase(unittest.TestCase):
    """Base class: temp tree, config helpers, and fake factories."""

    def setUp(self) -> None:
        self._tmpdir = tempfile.TemporaryDirectory(prefix="lab_agent_")
        self.addCleanup(self._tmpdir.cleanup)
        self.root = self._tmpdir.name
        # The PPK2 port registry is process-wide; a runtime a test leaves
        # behind must not reserve ports for the next test.
        from lab.instruments.ppk2 import registry as ppk2_registry

        ppk2_registry.reset()

    def write(self, relative_path: str, content: str) -> str:
        path = os.path.join(self.root, relative_path.replace("/", os.sep))
        parent = os.path.dirname(path)
        if parent:
            os.makedirs(parent, exist_ok=True)
        with open(path, "w", encoding="utf-8") as handle:
            handle.write(textwrap.dedent(content).lstrip("\n"))
        return path

    def mkdir(self, relative_path: str) -> str:
        path = os.path.join(self.root, relative_path.replace("/", os.sep))
        os.makedirs(path, exist_ok=True)
        return path

    def a_firmware_package(
        self,
        platform: str = "sf32lb52-lcd_n16r8",
        images=None,
        suffix: str = "",
        jlink_device: Optional[str] = None,
    ) -> bytes:
        """A package the SDK side would have built, with real images inside.

        Built with the real packer rather than a hand-rolled tar: the agent's
        upload path is only worth testing against something the other side can
        actually produce.
        """
        from lab.runner.firmware import build_package

        build = self.mkdir("built" + suffix)
        for name, content in (images or {"output/main.bin": "an image"}).items():
            self.write(("built" + suffix + "/" + name), content)
        self.write(
            "built" + suffix + "/sftool_param.json",
            json.dumps(
                {
                    "chip": "SF32LB52",
                    "memory": "NAND",
                    "write_flash": {
                        "files": [
                            {"path": name, "address": "0x620A0000"}
                            for name in (images or {"output/main.bin": "an image"})
                        ]
                    },
                }
            ),
        )
        metadata = {"platform": platform, "board": platform + "_hcpu"}
        if jlink_device:
            metadata["jlink_device"] = jlink_device
        return build_package(build, metadata)

    def make_config(self, yaml_text: str = CONFIG_YAML):
        from lab.agent.config import parse_runner_config

        import yaml

        return parse_runner_config(yaml.safe_load(textwrap.dedent(yaml_text)))

    def make_manager(
        self,
        yaml_text: str = CONFIG_YAML,
        script: str = "",
        chunk: int = 1,
        fixture_script: str = "",
        fixture_chunk: int = 1,
        named_script: str = "",
        named_chunk: int = 1,
    ):
        """A LabManager whose consoles and probes are fakes."""
        from lab.agent.testbed import LabManager

        transports = {}

        def console_factory(testbed):
            transport = FakeSerialTransport(script=script, chunk=chunk)
            transports[testbed.id] = transport
            return transport

        jlinks = {}

        def jlink_factory(testbed, settings):
            probe = FakeJLink()
            jlinks[testbed.id] = probe
            return probe

        fixture_transports = {}

        def fixture_console_factory(testbed, connection):
            transport = FakeSerialTransport(script=fixture_script, chunk=fixture_chunk)
            fixture_transports[connection.fixture.spec] = transport
            return transport

        named_transports = {}

        def named_console_factory(testbed, name):
            transport = FakeSerialTransport(script=named_script, chunk=named_chunk)
            named_transports[(testbed.id, name)] = transport
            return transport

        manager = LabManager(
            self.make_config(yaml_text),
            sdk_root=self.root,
            console_factory=console_factory,
            jlink_factory=jlink_factory,
            fixture_console_factory=fixture_console_factory,
            named_console_factory=named_console_factory,
        )
        manager.transports = transports  # type: ignore[attr-defined]
        manager.probes = jlinks  # type: ignore[attr-defined]
        manager.fixture_transports = fixture_transports  # type: ignore[attr-defined]
        manager.named_transports = named_transports  # type: ignore[attr-defined]
        return manager
