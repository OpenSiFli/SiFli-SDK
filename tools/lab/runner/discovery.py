# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Test-case discovery: walk a tree, turn ``testcase.yaml`` files into instances.

Rules kept from Twister because the design doc reuses its vocabulary:

* the test id is ``<directory relative to the test-suite root>/<tests key>``;
* ``common:`` supplies defaults that every ``tests:`` entry inherits, and a
  per-test key always wins;
* both the list form (``- id: <name>``) and the mapping form
  (``<name>: {..}``) are accepted, because the design doc uses the former and
  Twister users expect the latter.
"""

from __future__ import annotations

import json
import os
import re
from typing import Any
from typing import Dict
from typing import Iterable
from typing import List
from typing import Optional
from typing import Sequence
from typing import Tuple

from .errors import DiscoveryError
from .fixtures import instance_fixtures_from_config
from .model import DutSpec
from .model import TestBed
from .model import TestInstance

TESTCASE_FILENAMES = ("testcase.yaml", "testcase.yml")

#: Fields that belong to a single-DUT entry and have a per-role meaning once a
#: ``dut:`` list is present. Allowing both would leave "whose project is it?"
#: ambiguous, which is exactly why the schema separates the two shapes.
_SINGLE_DUT_ONLY_KEYS = (
    "project_dir",
    "platform_allow",
    "platform_exclude",
    "integration_platforms",
)

#: Fields that only mean anything beside a ``dut:`` list.
_MULTI_DUT_ONLY_KEYS = ("start_order", "platform_sets")

#: A role is a key in the group and a file name for its log, so it has to be
#: usable as both.
_ROLE_PATTERN = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]*$")

#: Directories never descended into: build outputs and repo internals.
_SKIP_DIR_PREFIXES = ("build_", "build", ".")

_SCHEMA_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "schema", "testcase.schema.json")

_SCHEMA_CACHE: Optional[dict] = None


def load_schema() -> dict:
    """Load the JSON schema (cached). The schema is the single source of truth
    for which keys exist, so discovery and documentation cannot drift apart."""
    global _SCHEMA_CACHE
    if _SCHEMA_CACHE is None:
        try:
            with open(_SCHEMA_PATH, "r", encoding="utf-8") as handle:
                _SCHEMA_CACHE = json.load(handle)
        except OSError as exc:
            raise DiscoveryError(f"Cannot read testcase schema: {exc}") from exc
    return _SCHEMA_CACHE


def allowed_test_keys() -> set:
    """Every field accepted inside a ``tests:`` entry.

    The entry schema is a ``oneOf`` of the single- and multi-DUT shapes, so the
    answer is the union of both branches' fields.
    """
    schema = load_schema()
    keys: set = set()
    for branch in schema["$defs"]["testEntry"]["oneOf"]:
        name = branch["$ref"].rsplit("/", 1)[-1]
        keys |= set(schema["$defs"][name]["properties"].keys())
    return keys


def _as_list(value: Any, field: str) -> List[str]:
    if value is None:
        return []
    if isinstance(value, str):
        return [value]
    if isinstance(value, (list, tuple)):
        return [str(item) for item in value]
    raise DiscoveryError(f'Field "{field}" must be a string or a list of strings')


def _console_names(entry: Dict[str, Any], test_id: str) -> Tuple[str, ...]:
    """Read ``consoles:`` -- the DUT consoles this test needs beyond the main one.

    The schema states the same rules, but discovery repeats them so a tree
    without ``jsonschema`` behaves identically: the field is a non-empty list of
    non-empty names, each used once. A bare string is refused rather than read as
    a one-item list -- a misspelled list is easier to see than a silently
    accepted scalar.
    """
    raw = entry.get("consoles")
    if raw is None:
        return ()
    if not isinstance(raw, list) or not raw:
        raise DiscoveryError(
            f'"{test_id}": "consoles" must be a non-empty list of console names'
        )

    names: List[str] = []
    for index, item in enumerate(raw):
        if not isinstance(item, str) or not item.strip():
            raise DiscoveryError(
                f'"{test_id}": consoles[{index}] must be a non-empty string'
            )
        name = item.strip()
        if name in names:
            raise DiscoveryError(
                f'"{test_id}": console "{name}" is listed twice in "consoles"; '
                "each name is one console on the board"
            )
        names.append(name)
    return tuple(names)


def _merged_document(raw: dict) -> dict:
    """``raw`` with ``common:`` folded into every entry, for schema validation.

    Validating the document as written would reject a legal split: ``common:``
    names the roles and a test entry overrides ``start_order``, and the entry
    schema's ``oneOf`` sees one object at a time -- it cannot know the ``dut``
    list came from the merge. The merged form is what actually runs, so it is
    also what the schema should see.

    Only the shape is rebuilt; the entries keep their own values, and a
    non-mapping entry is passed through so the schema still rejects it.

    ``common`` is deliberately not validated on its own: it is a template, and
    a template may carry only keys that make sense once merged (a ``start_order``
    beside a ``dut`` list an entry supplies). What it contains is checked as
    part of each entry that inherits it, which is also the object the run uses.
    """
    if not isinstance(raw, dict) or "tests" not in raw:
        return raw
    common = raw.get("common")
    if common is None:
        common = {}
    elif not isinstance(common, dict):
        # Leave the document as written: `common: false` (or a list, or a
        # string) is an error the schema can point at, and folding it into an
        # empty mapping here would silently drop it.
        return raw

    tests = raw["tests"]
    document = {key: value for key, value in raw.items() if key != "common"}
    if isinstance(tests, list):
        merged_entries = []
        for entry in tests:
            if isinstance(entry, dict):
                merged = dict(common)
                merged.update(entry)
                merged_entries.append(merged)
            else:
                merged_entries.append(entry)
        document["tests"] = merged_entries
    elif isinstance(tests, dict):
        merged_map = {}
        for key, entry in tests.items():
            if entry is None:
                entry = {}
            if not isinstance(entry, dict):
                merged_map[key] = entry
                continue
            merged = dict(common)
            merged.update(entry)
            merged_map[key] = merged
        document["tests"] = merged_map
    return document


def _validate(raw: Any, path: str) -> None:
    """Schema-validate a parsed YAML document, reporting every problem at once."""
    try:
        import jsonschema
    except ImportError:  # pragma: no cover - jsonschema is a core requirement
        return

    validator = jsonschema.Draft202012Validator(load_schema())
    errors = sorted(
        validator.iter_errors(_merged_document(raw)), key=lambda error: list(error.path)
    )
    if not errors:
        return

    lines = [f"{path}: invalid testcase file:"]
    for error in errors[:10]:
        location = "/".join(str(part) for part in error.path) or "<root>"
        lines.append(f"  - {location}: {error.message}")
    if len(errors) > 10:
        lines.append(f"  ... and {len(errors) - 10} more")
    raise DiscoveryError("\n".join(lines))


def _check_params_declarations(params: Dict[str, Any], test_id: str) -> None:
    """Reject a declaration object that declares neither ``required`` nor ``secret``.

    The schema requires at least one key (``minProperties``), but a key set to
    ``false`` says as little as ``{}`` and JSON Schema cannot express "at least
    one of them is true".
    """
    for key, declaration in params.items():
        if not isinstance(declaration, dict):
            continue
        if any(declaration.get(name) is True for name in ("required", "secret")):
            continue
        raise DiscoveryError(
            f'"{test_id}": params "{key}" declares neither required nor secret; '
            "set one of them to true or use a scalar default"
        )


def _check_multi_dut_shape(entry: Dict[str, Any], where: str) -> None:
    """Reject the shapes JSON Schema can only describe, with a message worth reading.

    The schema expresses "single-DUT fields or ``dut``, not both" as a
    ``oneOf``, whose own error ("is not valid under any of the given schemas")
    tells a test author nothing. These are the same rules, checked on the entry
    that results from merging ``common:``, so a mix created by the merge is
    caught too -- the schema only ever sees the two halves separately.
    """
    if "dut" in entry:
        mixed = [key for key in _SINGLE_DUT_ONLY_KEYS if key in entry]
        if mixed:
            raise DiscoveryError(
                f'{where}: "dut" cannot be combined with '
                f'{", ".join(f"`{key}`" for key in mixed)}; a paired test states '
                "the project and platforms per role, inside `dut`"
            )
        harness = entry.get("harness")
        if harness is not None and harness != "pytest":
            raise DiscoveryError(
                f'{where}: a test with "dut" must use harness "pytest", not '
                f'"{harness}": the other harnesses read one console'
            )
        # Before the schema, so a three-role case gets this message rather than
        # the oneOf text ("is not valid under any of the given schemas").
        dut = entry.get("dut")
        if isinstance(dut, list) and len(dut) > 2:
            raise DiscoveryError(
                f'{where}: "dut" lists {len(dut)} roles; a paired test has two '
                "boards (groups larger than a pair are not supported yet)"
            )
        # Only a mapping can be inspected here; anything else is the schema's
        # error to report, and reading it would raise an AttributeError before
        # discovery gets to say what is wrong.
        harness_config = entry.get("harness_config")
        fixtures = (
            instance_fixtures_from_config(harness_config)
            if isinstance(harness_config, dict)
            else []
        )
        if fixtures:
            raise DiscoveryError(
                f'{where}: a test with "dut" cannot declare '
                f'harness_config.fixture '
                f'({", ".join(ref.spec for ref in fixtures)}): one fixture list '
                "is requested for every role, and a paired suite has no "
                "per-role instrument; leave it out until a role can hold its own"
            )
        if entry.get("consoles"):
            raise DiscoveryError(
                f'{where}: a test with "dut" cannot declare "consoles": a named '
                "DUT console belongs to one board, and neither role has one to "
                "address yet. Leave it out until a role can declare its own"
            )
        return

    stray = [key for key in _MULTI_DUT_ONLY_KEYS if key in entry]
    if stray:
        raise DiscoveryError(
            f'{where}: {", ".join(f"`{key}`" for key in stray)} needs a "dut" '
            "list of roles"
        )


def _dut_specs(entry: Dict[str, Any], test_id: str) -> List[DutSpec]:
    """Read and cross-check the ``dut:`` list.

    Structural shape is the schema's job and the pre-check's; what is checked
    here needs the role names, which JSON Schema cannot key on.
    """
    raw_duts = entry.get("dut")
    if raw_duts is None:
        return []
    if not isinstance(raw_duts, list) or not raw_duts:
        raise DiscoveryError(f'"{test_id}": "dut" must be a non-empty list of roles')
    if len(raw_duts) > 2:
        # A pair is two boards; a larger group cannot match any lab pair, and
        # failing here names the configuration instead of failing after a build.
        raise DiscoveryError(
            f'"{test_id}": "dut" lists {len(raw_duts)} roles; a paired test has '
            "two boards (groups larger than a pair are not supported yet)"
        )

    specs: List[DutSpec] = []
    seen: set = set()
    for index, item in enumerate(raw_duts):
        if not isinstance(item, dict):
            raise DiscoveryError(f'"{test_id}": dut[{index}] must be a mapping')
        role = item.get("role")
        if not isinstance(role, str) or not role:
            # Not just truthiness: without jsonschema the type is otherwise
            # never checked, and `role: 123` would become a valid-looking name.
            raise DiscoveryError(
                f'"{test_id}": dut[{index}] needs a "role" string'
            )
        if role in seen:
            raise DiscoveryError(
                f'"{test_id}": duplicate role "{role}" in "dut"; each role names '
                "one board"
            )
        if not _ROLE_PATTERN.match(role):
            raise DiscoveryError(
                f'"{test_id}": role "{role}" must start with a letter or digit '
                "and contain only letters, digits, '_', '.' and '-' -- it is "
                "also the name of that role's log file"
            )
        seen.add(role)
        integration_platforms = _as_list(
            item.get("integration_platforms"), "integration_platforms"
        )
        # Checked here as well as in the schema: discovery has to behave the
        # same when jsonschema is unavailable, and the planner reads this list.
        if len(integration_platforms) > 1:
            raise DiscoveryError(
                f'"{test_id}": role "{role}" declares '
                f'{len(integration_platforms)} "integration_platforms" entries; '
                "a paired test names exactly one combination there -- use "
                "`platform_sets` to list more than one"
            )
        specs.append(
            DutSpec(
                role=role,
                project_dir=item.get("project_dir"),
                platform_allow=_as_list(item.get("platform_allow"), "platform_allow"),
                platform_exclude=_as_list(
                    item.get("platform_exclude"), "platform_exclude"
                ),
                integration_platforms=integration_platforms,
            )
        )
    return specs


def _start_order(entry: Dict[str, Any], test_id: str, roles: List[str]) -> List[str]:
    """Read ``start_order`` and require it to order exactly the declared roles."""
    order = _as_list(entry.get("start_order"), "start_order")
    if not order:
        return []
    duplicated = sorted({role for role in order if order.count(role) > 1})
    if duplicated:
        # The schema says uniqueItems, but discovery must hold the same line
        # when jsonschema is unavailable -- and the backend prepares each role
        # once per entry, so a repeat is not harmless.
        named = ", ".join('"' + role + '"' for role in duplicated)
        raise DiscoveryError(
            f'"{test_id}": start_order lists role(s) {named} more than once; '
            "every role has to appear exactly once"
        )
    unknown = [role for role in order if role not in roles]
    if unknown:
        named = ", ".join('"' + role + '"' for role in unknown)
        raise DiscoveryError(
            f'"{test_id}": start_order names unknown role(s) {named}; declared '
            f"roles: {', '.join(roles)}"
        )
    missing = [role for role in roles if role not in order]
    if missing:
        named = ", ".join('"' + role + '"' for role in missing)
        raise DiscoveryError(
            f'"{test_id}": start_order leaves out role(s) {named}; it has to '
            "order every role, because a role it omits is never brought up"
        )
    return order


def _platform_sets(
    entry: Dict[str, Any], test_id: str, duts: List[DutSpec]
) -> List[Dict[str, str]]:
    """Read ``platform_sets``: role -> platform, one run per set."""
    raw_sets = entry.get("platform_sets")
    if raw_sets is None:
        return []
    if not isinstance(raw_sets, list) or not raw_sets:
        raise DiscoveryError(
            f'"{test_id}": "platform_sets" must be a non-empty list of '
            "role -> platform mappings"
        )

    roles = [dut.role for dut in duts]
    sets: List[Dict[str, str]] = []
    for index, item in enumerate(raw_sets):
        if not isinstance(item, dict):
            raise DiscoveryError(
                f'"{test_id}": platform_sets[{index}] must be a mapping of role '
                "to platform"
            )
        # YAML writes an unquoted numeric key as an int, and a role may legitimately
        # be "1"; normalise once so the key-set check and the lookups agree.
        normalized = {str(key): value for key, value in item.items()}
        if len(normalized) != len(item):
            raise DiscoveryError(
                f'"{test_id}": platform_sets[{index}] has keys that collide once '
                "read as role names (e.g. 1 and \"1\")"
            )
        keys = list(normalized)
        unknown = [key for key in keys if key not in roles]
        missing = [role for role in roles if role not in keys]
        if unknown or missing:
            problems = []
            if missing:
                problems.append(f"leaves out role(s) {', '.join(missing)}")
            if unknown:
                problems.append(f"names unknown role(s) {', '.join(unknown)}")
            raise DiscoveryError(
                f'"{test_id}": platform_sets[{index}] {" and ".join(problems)}; '
                f"declared roles: {', '.join(roles)}"
            )
        for dut in duts:
            platform = str(normalized[dut.role])
            if not dut.allows_platform(platform):
                raise DiscoveryError(
                    f'"{test_id}": platform_sets[{index}] puts role '
                    f'"{dut.role}" on {platform}, which its platform_allow/'
                    f'platform_exclude rejects (allow={dut.platform_allow or "any"}, '
                    f'exclude={dut.platform_exclude or "none"})'
                )
        sets.append({role: str(normalized[role]) for role in roles})

    if sets:
        named = [dut.role for dut in duts if dut.integration_platforms]
        if named:
            raise DiscoveryError(
                f'"{test_id}": role(s) {", ".join(named)} declare '
                "`integration_platforms` while `platform_sets` names the "
                "combinations; two places cannot both say which combinations "
                "were verified -- drop one"
            )
    return sets


_CONFIG_UNSET_RE = re.compile(r"^#\s*CONFIG_[A-Za-z0-9_]+\s+is\s+not\s+set$")
_CONFIG_ASSIGN_RE = re.compile(r"^(CONFIG_)?([A-Za-z0-9_]+)=(.*)$")


def _extra_configs(entry: Dict[str, Any], test_id: str) -> List[str]:
    """Read and normalize ``extra_configs`` Kconfig override lines."""
    raw_items = _as_list(entry.get("extra_configs"), "extra_configs")
    normalized: List[str] = []
    for raw_line in raw_items:
        line = str(raw_line).strip()
        if not line or "\n" in line or "\r" in line:
            raise DiscoveryError(
                f'"{test_id}": extra_configs entries must be single non-empty '
                f"Kconfig lines, got {raw_line!r}"
            )
        if _CONFIG_UNSET_RE.match(line):
            normalized.append(line)
            continue
        match = _CONFIG_ASSIGN_RE.match(line)
        if not match:
            raise DiscoveryError(
                f'"{test_id}": invalid extra_configs entry {raw_line!r}; '
                'expected "CONFIG_SYMBOL=value" or "# CONFIG_SYMBOL is not set"'
            )
        prefix, name, value = match.groups()
        symbol = f"{prefix or 'CONFIG_'}{name}"
        normalized.append(f"{symbol}={value}")
    return normalized


def _build_instance(
    entry: Dict[str, Any],
    tests_key: str,
    testcase_dir: str,
    testsuite_root: str,
) -> TestInstance:
    rel_dir = os.path.relpath(testcase_dir, testsuite_root).replace(os.sep, "/")
    test_id = tests_key if rel_dir == "." else f"{rel_dir}/{tests_key}"

    harness_config = entry.get("harness_config") or {}
    if not isinstance(harness_config, dict):
        raise DiscoveryError(f'"{test_id}": harness_config must be a mapping')

    params = entry.get("params") or {}
    if not isinstance(params, dict):
        raise DiscoveryError(f'"{test_id}": params must be a mapping')
    _check_params_declarations(params, test_id)

    duts = _dut_specs(entry, test_id)
    if duts:
        # The schema allows omitting `harness`, and the default is `console`;
        # say so rather than letting a paired test fall into a harness that
        # cannot reach its second board.
        harness = str(entry.get("harness") or "console")
        if harness != "pytest":
            raise DiscoveryError(
                f'"{test_id}": a test with "dut" must set `harness: pytest` '
                f"(it defaults to \"{harness}\", which reads one console)"
            )
    roles = [dut.role for dut in duts]
    start_order = _start_order(entry, test_id, roles)
    platform_sets = _platform_sets(entry, test_id, duts)

    harness = str(entry.get("harness") or "console")
    consoles = _console_names(entry, test_id)
    if consoles and harness != "pytest":
        # A named console is opened by the pytest harness before the reset; the
        # other harnesses never open one, so accepting the declaration here
        # would be silently ignored.
        raise DiscoveryError(
            f'"{test_id}": "consoles" is only supported by harness "pytest" '
            f'(this test uses "{harness}")'
        )

    image_check = entry.get("image_check")
    if image_check is not None:
        if not isinstance(image_check, dict) or set(image_check) != {"reference_images"}:
            raise DiscoveryError(f'"{test_id}": image_check requires reference_images')
        if harness != "pytest":
            raise DiscoveryError(f'"{test_id}": image_check requires the pytest harness')
        references = image_check["reference_images"]
        if not isinstance(references, list) or not references or not all(
            isinstance(path, str) and path.strip() for path in references
        ):
            raise DiscoveryError(f'"{test_id}": reference_images needs at least one image path')
        image_check = {"reference_images": [
            os.path.abspath(
                path if os.path.isabs(path) else os.path.join(testcase_dir, path)
            ) for path in references
        ]}

    instance = TestInstance(
        id=test_id,
        testsuite_root=testsuite_root,
        testcase_dir=testcase_dir,
        tests_key=tests_key,
        description=str(entry.get("description", "")),
        tags=_as_list(entry.get("tags"), "tags"),
        harness=harness,
        harness_config=dict(harness_config),
        timeout=int(entry.get("timeout", 60)),
        platform_allow=_as_list(entry.get("platform_allow"), "platform_allow"),
        platform_exclude=_as_list(entry.get("platform_exclude"), "platform_exclude"),
        integration_platforms=_as_list(
            entry.get("integration_platforms"), "integration_platforms"
        ),
        depends_on=_as_list(entry.get("depends_on"), "depends_on"),
        extra_args=_as_list(entry.get("extra_args"), "extra_args"),
        extra_configs=_extra_configs(entry, test_id),
        build_only=bool(entry.get("build_only", False)),
        skip=bool(entry.get("skip", False)),
        project_dir=entry.get("project_dir"),
        fixtures=instance_fixtures_from_config(harness_config),
        consoles=consoles,
        params=dict(params),
        duts=duts,
        start_order=start_order,
        platform_sets=platform_sets,
        image_check=image_check,
    )
    return instance


def _iter_entries(raw: dict, path: str) -> Iterable[tuple]:
    """Yield ``(tests_key, entry)`` for both accepted ``tests:`` shapes."""
    tests = raw["tests"]
    if isinstance(tests, list):
        for index, entry in enumerate(tests):
            if not isinstance(entry, dict):
                raise DiscoveryError(f"{path}: tests[{index}] must be a mapping")
            if "id" not in entry:
                # The schema requires an id on a list entry, but `common:` is
                # merged in before that check -- and an id there is rejected
                # below, so this is the entry that has to carry its own.
                raise DiscoveryError(f'{path}: tests[{index}] needs an "id"')
            yield str(entry["id"]), entry
    else:
        for key, entry in tests.items():
            if entry is None:
                entry = {}
            if not isinstance(entry, dict):
                raise DiscoveryError(f'{path}: tests."{key}" must be a mapping')
            yield str(key), entry


def _check_merged_shapes(raw: dict, path: str, common: dict) -> None:
    """Shape-check every ``common:``-merged entry before schema validation.

    Doing it first is what gives a mixed single/multi entry a message a test
    author can act on, instead of the ``oneOf`` failure the schema would report.
    """
    tests = raw.get("tests")
    entries: List[tuple] = []
    if isinstance(tests, list):
        for entry in tests:
            if isinstance(entry, dict):
                entries.append((str(entry.get("id") or "<unnamed>"), entry))
    elif isinstance(tests, dict):
        for key, entry in tests.items():
            entries.append((str(key), entry if isinstance(entry, dict) else {}))
    for key, entry in entries:
        merged = dict(common)
        merged.update(entry)
        _check_multi_dut_shape(merged, f'{path}: test "{key}"')


def parse_testcase_file(path: str, testsuite_root: str) -> List[TestInstance]:
    """Parse one ``testcase.yaml`` into instances, applying ``common:`` defaults."""
    try:
        import yaml
    except ImportError as exc:  # pragma: no cover - pyyaml is a core requirement
        raise DiscoveryError("pyyaml is required to read testcase.yaml files") from exc

    try:
        with open(path, "r", encoding="utf-8") as handle:
            raw = yaml.safe_load(handle)
    except OSError as exc:
        raise DiscoveryError(f"Cannot read {path}: {exc}") from exc
    except yaml.YAMLError as exc:
        raise DiscoveryError(f"{path}: malformed YAML: {exc}") from exc

    if raw is None:
        raise DiscoveryError(f"{path}: file is empty; expected a `tests:` list")
    if not isinstance(raw, dict):
        raise DiscoveryError(f"{path}: top level must be a mapping")

    common = raw.get("common")
    if common is None:
        common = {}
    if not isinstance(common, dict):
        raise DiscoveryError(f'{path}: "common" must be a mapping')
    if "id" in common:
        # Every entry inheriting it would carry the same id, and in the list
        # form it would override the entry's own -- a shared id names nothing.
        raise DiscoveryError(
            f'{path}: "common" must not set "id"; the id names one test, and '
            "every entry that inherits it would collide"
        )
    _check_merged_shapes(raw, path, common)
    _validate(raw, path)

    testcase_dir = os.path.dirname(os.path.abspath(path))

    instances: List[TestInstance] = []
    seen: set = set()
    for tests_key, entry in _iter_entries(raw, path):
        if tests_key in seen:
            raise DiscoveryError(f'{path}: duplicate test id "{tests_key}"')
        seen.add(tests_key)
        merged = dict(common)
        merged.update(entry)
        instances.append(
            _build_instance(merged, tests_key, testcase_dir, testsuite_root)
        )
    return instances


def discover(testsuite_root: str, tags: Optional[Sequence[str]] = None) -> List[TestInstance]:
    """Find every test case under ``testsuite_root``, sorted by id.

    ``tags`` selects the union of the requested tags, matching Twister: a test
    is kept when it carries at least one of them.
    """
    root = os.path.abspath(testsuite_root)
    if not os.path.isdir(root):
        raise DiscoveryError(f'Test-suite root does not exist: "{root}"')

    instances: List[TestInstance] = []
    for current_dir, subdirs, filenames in os.walk(root):
        subdirs[:] = sorted(
            name
            for name in subdirs
            if not name.startswith(_SKIP_DIR_PREFIXES)
        )
        for filename in TESTCASE_FILENAMES:
            if filename in filenames:
                path = os.path.join(current_dir, filename)
                instances.extend(parse_testcase_file(path, root))

    if tags:
        wanted = set(tags)
        instances = [
            instance for instance in instances if wanted & set(instance.tags)
        ]

    instances.sort(key=lambda instance: instance.id)

    ids = [instance.id for instance in instances]
    duplicates = {test_id for test_id in ids if ids.count(test_id) > 1}
    if duplicates:
        raise DiscoveryError(
            "Duplicate test id(s) across the tree: " + ", ".join(sorted(duplicates))
        )
    return instances
