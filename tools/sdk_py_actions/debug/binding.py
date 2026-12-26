# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""``sdk.py debug binding``: read a binding file and check its consoles.

Parsing is :func:`lab.runner.binding.parse_binding` -- the same function the Lab
Agent uses -- so the CLI cannot grow a second opinion about what the file says.
"""

from __future__ import annotations

import re
from dataclasses import dataclass
from typing import Any
from typing import Callable
from typing import Dict
from typing import List
from typing import Optional
from typing import Tuple

from lab.runner.binding import parse_binding
from lab.runner.errors import BindingError
from lab.runner.model import TestBed

from .ports import check_ports_open

#: A literal COM port on Windows. Phase 1 deliberately does not resolve USB
#: serial descriptors (``serial-A``): that needs the agent's port table, and a
#: silent wrong guess would open somebody else's port.
_WINDOWS_COM_RE = re.compile(r"^COM\d+$", re.IGNORECASE)


@dataclass(frozen=True)
class ConsoleRef:
    """One console of one testbed, as a command can address it."""

    testbed_id: str
    name: str
    port: str
    baud: int
    literal: bool


def is_literal_port(port: Any) -> bool:
    """Whether ``port`` is a concrete device name rather than a descriptor."""
    value = str(port).strip()
    if not value:
        return False
    if _WINDOWS_COM_RE.match(value):
        return True
    # POSIX device paths (``/dev/ttyACM0``) and Windows raw device names.
    return value.startswith("/") or value.startswith("\\\\.")


def load_testbeds(path: str) -> List[TestBed]:
    """Read and parse a binding/runner file."""
    try:
        import yaml
    except ImportError as exc:  # pragma: no cover - pyyaml is a core requirement
        raise BindingError("pyyaml is required to read a binding file") from exc

    try:
        with open(path, "r", encoding="utf-8") as handle:
            document = yaml.safe_load(handle)
    except OSError as exc:
        raise BindingError(f"Cannot read binding {path}: {exc}") from exc
    except UnicodeDecodeError as exc:
        # A UTF-16 (or otherwise non-UTF-8) file is a user mistake, not a
        # traceback: name the file and say what encoding is expected.
        raise BindingError(
            f"{path}: binding files must be UTF-8 encoded ({exc.reason})"
        ) from exc
    except yaml.YAMLError as exc:
        raise BindingError(f"{path}: malformed YAML: {exc}") from exc

    return parse_binding(document, source=path)


def consoles_of(testbed: TestBed) -> List[ConsoleRef]:
    """The main console (named ``dut``) followed by the named ones."""
    refs: List[ConsoleRef] = []
    if testbed.console is not None:
        refs.append(
            _console_ref(testbed, "dut", testbed.console.port, testbed.console.baud)
        )
    for name, console in testbed.consoles.items():
        refs.append(_console_ref(testbed, name, console.port, console.baud))
    return refs


def _console_ref(testbed: TestBed, name: str, port: Any, baud: Any) -> ConsoleRef:
    return ConsoleRef(
        testbed_id=testbed.id,
        name=name,
        port=str(port),
        baud=int(baud),
        literal=is_literal_port(port),
    )


def binding_report(
    path: str,
    testbeds: List[TestBed],
    *,
    open_ports: bool = False,
    transport_factory: Optional[Callable[..., Any]] = None,
) -> Dict[str, Any]:
    """Describe every console, optionally opening each to check it.

    A descriptor port is reported as an error even without ``--open``: phase 1
    cannot address it, and pretending the listing is complete would leave the
    user to discover that when a capture silently fails.
    """
    errors: List[str] = []
    entries: List[Tuple[TestBed, ConsoleRef, Dict[str, Any]]] = []
    testbeds_out: List[Dict[str, Any]] = []

    for testbed in testbeds:
        consoles_out: List[Dict[str, Any]] = []
        for ref in consoles_of(testbed):
            entry: Dict[str, Any] = {
                "name": ref.name,
                "port": ref.port,
                "baud": ref.baud,
                "literal": ref.literal,
            }
            if not ref.literal:
                message = _descriptor_message(ref)
                entry["error"] = message
                errors.append(message)
            consoles_out.append(entry)
            entries.append((testbed, ref, entry))
        testbeds_out.append(
            {
                "id": testbed.id,
                "platform": testbed.platform,
                "consoles": consoles_out,
            }
        )

    if open_ports:
        for _testbed, ref, entry in entries:
            if not ref.literal:
                continue
            result = check_ports_open(
                [ref.port], baud=ref.baud, transport_factory=transport_factory
            )[0]
            entry["opened"] = result.ok
            if not result.ok:
                message = (
                    f'testbed "{ref.testbed_id}" console "{ref.name}" port '
                    f'"{ref.port}": {result.error}'
                )
                entry["error"] = result.error
                errors.append(message)

    return {
        "file": path,
        "testbeds": testbeds_out,
        "ok": not errors,
        "errors": errors,
    }


def _descriptor_message(ref: ConsoleRef) -> str:
    return (
        f'testbed "{ref.testbed_id}" console "{ref.name}" port "{ref.port}" is '
        "a serial descriptor; phase 1 supports literal COM/device names only. "
        "Use the literal port shown by `sdk.py debug ports`."
    )
