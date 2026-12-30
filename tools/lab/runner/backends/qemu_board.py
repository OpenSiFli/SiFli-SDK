# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Derive the QEMU invocation for a real board build.

The SiFli full-chip QEMU machines (``sf32lb52x``/``56x``/``57x``/``58x``)
model the real memory map, the display path and the touch controller.  What
they need on the command line is therefore a property of the *board* the
firmware was built for: the flash window, PSRAM sizes, which panel is attached
and where the touch controller sits.  Those facts already exist in the build
outputs (``rtconfig.h``, the board's ``ptab``, the linked ELF); this module
reads them and turns them into a :class:`BoardQemuConfig` and argv.  It does
not start QEMU, which keeps the derivation unit-testable.

Everything is read after the build, because ``rtconfig.h`` is the resolved
Kconfig result (project ``proj.conf`` over board ``board.conf`` over defaults)
and the generated linker script takes its addresses from the same ``ptab``.
"""
from __future__ import annotations

import importlib.util
import os
import re
import struct
import sys
from dataclasses import dataclass
from dataclasses import field
from typing import Any
from typing import Dict
from typing import List
from typing import Optional
from typing import Sequence
from typing import Tuple

from ..errors import BackendError
from ..errors import FirmwareError
from ..firmware import load_lines_from_download_script
from ..firmware import portable
from ..firmware import read_sftool_param
from ..platforms import split_platform

#: Repository root (``tools/lab/runner/backends/qemu_board.py`` -> 5 levels up).
REPOSITORY_ROOT = os.path.dirname(
    os.path.dirname(
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    )
)

#: The build produces this ELF name.
ELF_NAME = "main.elf"

#: SoC Kconfig symbol -> QEMU machine name, in series order.
_MACHINE_SERIES = (
    ("SOC_SF32LB52X", "sf32lb52x", "sf32lb52"),
    ("SOC_SF32LB56X", "sf32lb56x", "sf32lb56"),
    ("SOC_SF32LB57X", "sf32lb57x", "sf32lb57"),
    ("SOC_SF32LB58X", "sf32lb58x", "sf32lb58"),
)

#: Panel driver profiles for QSPI panels: Kconfig symbol -> (id, id register).
#:
#: The QEMU panel model answers an ID register read from the firmware's LCD
#: driver.  ``sifli-lcd-panel`` defaults to the CO5300 values, but they are
#: passed explicitly so the command line records them.  A QSPI panel outside
#: this table gets width/height only (the driver's own ID must then match the
#: device default); add an entry here when another panel is exercised.
_PANEL_PROFILES: Dict[str, Tuple[int, int]] = {
    "LCD_USING_TFT_CO5300": (0x331100, 4),
}

#: Default flash window cap for 52x boards that execute from an MPI1 PSRAM copy
#: (the QEMU machine default, matching USAGE.md).
_52X_PSRAM_FLASH_SIZE = 0x2000000

#: 52x MPI1 window bounds (CBUS view).
_52X_MPI1_BASE = 0x10000000
_52X_MPI1_SIZE = 0x2000000

#: Host-side EZIP decoder binary per platform under ``tools/png2ezip``.
_EZIP_TOOLS = {
    "nt": "ezip.exe",
    "posix": "ezip_linux",
    "darwin": "ezip_mac",
}


@dataclass(frozen=True)
class PanelConfig:
    """Properties for ``-device sifli-lcd-panel``."""

    width: int
    height: int
    panel_id: Optional[int] = None
    id_reg: Optional[int] = None


@dataclass(frozen=True)
class TouchConfig:
    """Properties for ``-device ft6146``."""

    bus: str
    irqchip: str
    irq_pin: int
    address: int = 0x38
    max_x: int = 390
    max_y: int = 450
    logger_enabled: bool = True


@dataclass(frozen=True)
class KeyInputConfig:
    """One board key wired to an emulated GPIO input line."""

    name: str  # "KEY1" / "KEY2"
    pin: int  # SDK rt_pin number (BSP_KEY*_PIN)
    active_high: bool


@dataclass(frozen=True)
class EncoderInputConfig:
    """Rotary encoder A/B pins (SDK rt_pin numbers)."""

    pin_a: int
    pin_b: int


@dataclass(frozen=True)
class BoardInputConfig:
    """Physical inputs the full-chip QEMU GPIO models can drive."""

    keys: Tuple[KeyInputConfig, ...] = ()
    encoder: Optional[EncoderInputConfig] = None
    reason: Optional[str] = None


@dataclass(frozen=True)
class LoaderConfig:
    """One flashed image preloaded with QEMU ``-device loader``."""

    name: str  # manifest path, e.g. "output\\main.hcpu_flash2_img.bin"
    file: str  # absolute path under build_dir
    addr: int  # address from the flashing manifest


@dataclass(frozen=True)
class BoardQemuConfig:
    """Everything the full-chip QEMU command line is derived from."""

    board: str
    machine: str
    machine_props: Tuple[Tuple[str, str], ...]
    display_kind: str  # qspi | dpi | dsi | epd | unsupported | none
    display_size: Tuple[int, int]
    panel: Optional[PanelConfig]
    touch: Optional[TouchConfig]
    ezip_tool: Optional[str] = None
    input: BoardInputConfig = field(default_factory=BoardInputConfig)
    kernel: Optional[str] = None  # raw main image; None -> caller's main.elf
    loaders: Tuple[LoaderConfig, ...] = ()


#: GPIO lines modelled by each machine's ``sifli-gpio`` instances:
#: machine -> (gpio1 line count, gpio2 line count; 0 = no gpio2).
_GPIO_MODEL_LINES: Dict[str, Tuple[int, int]] = {
    "sf32lb52x": (64, 32),
    "sf32lb56x": (96, 64),
    "sf32lb57x": (64, 0),
    "sf32lb58x": (96, 64),
}

#: SDK rt_pin layout: 0..95 -> GPIO1, 96..159 -> GPIO2 (line = pin - 96).
_GPIO1_PIN_BASE = 0
_GPIO2_PIN_BASE = 96
_GPIO_PIN_LIMIT = 160


# -- rtconfig.h --------------------------------------------------------------


def parse_rtconfig_h(path: str) -> Dict[str, str]:
    """Parse the generated ``rtconfig.h`` into ``{macro: value}``.

    Kconfig macros carry no ``CONFIG_`` prefix in this header, and a boolean
    that is enabled may be defined either as ``1`` or with no value at all.
    """
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as handle:
            lines = handle.readlines()
    except OSError as exc:
        raise BackendError(f"Cannot read {path}: {exc}") from exc

    defines: Dict[str, str] = {}
    for raw in lines:
        line = raw.strip()
        match = re.match(r"^#\s*define\s+([A-Za-z_][A-Za-z0-9_]*)(?:\s+(.*))?$", line)
        if not match:
            continue
        macro = match.group(1)
        value = (match.group(2) or "1").strip()
        # Drop trailing C comments that share the line.
        for marker in ("/*", "//"):
            idx = value.find(marker)
            if idx >= 0:
                value = value[:idx].strip()
        defines[macro] = value or "1"
    return defines


def _flag(defines: Dict[str, str], name: str) -> bool:
    value = defines.get(name)
    if value is None:
        return False
    text = value.strip().strip("()")
    return text not in ("", "0", "n", "N")


def _int_value(defines: Dict[str, str], name: str) -> Optional[int]:
    value = defines.get(name)
    if value is None:
        return None
    text = value.strip().strip("()").strip()
    if not text:
        return None
    try:
        return int(text, 0)
    except ValueError:
        return None


def _string_value(defines: Dict[str, str], name: str, default: str) -> str:
    value = defines.get(name)
    if value is None:
        return default
    text = value.strip()
    if len(text) >= 2 and text[0] == '"' and text[-1] == '"':
        text = text[1:-1]
    return text or default


# -- ELF ---------------------------------------------------------------------


def elf_load_address(elf_path: str) -> int:
    """Lowest load address of an ELF32 executable.

    Only the 52-byte ELF header and program headers are read.  Used as a
    fallback when no vector-table section is present.
    """
    try:
        with open(elf_path, "rb") as handle:
            data = handle.read(52)
            if len(data) < 52 or data[:4] != b"\x7fELF":
                raise BackendError(f"{elf_path} is not an ELF file")
            if data[4] != 1:
                raise BackendError(f"{elf_path} is not a 32-bit ELF (ARM build expected)")
            endian = "<" if data[5] != 2 else ">"
            e_phoff = struct.unpack_from(endian + "I", data, 28)[0]
            e_phentsize = struct.unpack_from(endian + "H", data, 42)[0]
            e_phnum = struct.unpack_from(endian + "H", data, 44)[0]
            if e_phoff == 0 or e_phnum == 0 or e_phentsize < 32:
                raise BackendError(f"{elf_path} has no program headers")
            handle.seek(e_phoff)
            table = handle.read(e_phentsize * e_phnum)
    except OSError as exc:
        raise BackendError(f"Cannot read {elf_path}: {exc}") from exc

    addresses: List[int] = []
    for index in range(e_phnum):
        base = index * e_phentsize
        if base + 32 > len(table):
            break
        p_type, _p_offset, p_vaddr, p_paddr, p_filesz = struct.unpack_from(
            endian + "IIIII", table, base
        )
        if p_type != 1 or p_filesz == 0:  # PT_LOAD
            continue
        address = p_paddr if p_paddr else p_vaddr
        if address:
            addresses.append(address)
    if not addresses:
        raise BackendError(f"{elf_path} has no PT_LOAD segments")
    return min(addresses)


#: Section names that hold the Cortex-M exception vector table.
_VECTOR_SECTIONS = (".vectors", ".isr_vector", ".vector_table", ".intvec")


def elf_vector_address(elf_path: str) -> int:
    """Address of the firmware's vector table from the ELF section table.

    This is the address ``flash-base`` (52x) and the linker's load address
    name.  Looking up the section instead of taking the lowest ``PT_LOAD``
    matters on 58x: the ELF also has a low ``.retm_bss`` segment at 0x27000,
    while the real vector table is ``.vectors`` at the PSRAM address.
    """
    try:
        with open(elf_path, "rb") as handle:
            header = handle.read(52)
            if len(header) < 52 or header[:4] != b"\x7fELF":
                raise BackendError(f"{elf_path} is not an ELF file")
            if header[4] != 1:
                raise BackendError(f"{elf_path} is not a 32-bit ELF (ARM build expected)")
            endian = "<" if header[5] != 2 else ">"
            e_shoff = struct.unpack_from(endian + "I", header, 32)[0]
            e_shentsize = struct.unpack_from(endian + "H", header, 46)[0]
            e_shnum = struct.unpack_from(endian + "H", header, 48)[0]
            e_shstrndx = struct.unpack_from(endian + "H", header, 50)[0]
            if (
                e_shoff == 0
                or e_shnum == 0
                or e_shentsize < 40
                or e_shstrndx >= e_shnum
            ):
                return elf_load_address(elf_path)
            handle.seek(e_shoff)
            table = handle.read(e_shentsize * e_shnum)
            if len(table) < e_shentsize * e_shnum:
                return elf_load_address(elf_path)
            sections = []
            for index in range(e_shnum):
                base = index * e_shentsize
                name, _type, _flags, addr, offset, size = struct.unpack_from(
                    endian + "IIIIII", table, base
                )
                sections.append((name, addr, offset, size))
            strtab_name, _addr, strtab_offset, strtab_size = sections[e_shstrndx]
            if strtab_size <= 0:
                return elf_load_address(elf_path)
            handle.seek(strtab_offset)
            strtab = handle.read(strtab_size)
    except OSError as exc:
        raise BackendError(f"Cannot read {elf_path}: {exc}") from exc

    for name_offset, addr, _offset, size in sections[1:]:
        if not (0 <= name_offset < len(strtab)):
            continue
        end = strtab.find(b"\x00", name_offset)
        if end < 0:
            end = len(strtab)
        name = strtab[name_offset:end].decode("ascii", errors="replace")
        if name in _VECTOR_SECTIONS and size > 0 and addr:
            return addr
    return elf_load_address(elf_path)


# -- ptab --------------------------------------------------------------------


_PTAB_MODULES: Dict[str, Any] = {}


def _load_ptab_module(root: str) -> Any:
    """Load ``tools/build/ptab.py`` without making ``tools/build`` importable."""
    path = os.path.abspath(os.path.join(root, "tools", "build", "ptab.py"))
    cached = _PTAB_MODULES.get(path)
    if cached is not None:
        return cached
    if not os.path.isfile(path):
        raise BackendError(f"Cannot find the SDK partition-table helper: {path}")
    spec = importlib.util.spec_from_file_location("_sdk_test_build_ptab", path)
    if spec is None or spec.loader is None:
        raise BackendError(f"Cannot load {path}")
    module = importlib.util.module_from_spec(spec)
    try:
        spec.loader.exec_module(module)
    except Exception as exc:  # noqa: BLE001 - surfaced as a backend error
        raise BackendError(f"Cannot load {path}: {exc}") from exc
    _PTAB_MODULES[path] = module
    return module


def _project_ptab(
    root: str, board_dir: str, build_dir: str, chip_name: str
) -> Tuple[Any, Optional[str]]:
    """Resolve the same effective ptab the build used for this project."""
    ptab = _load_ptab_module(root)
    project_root = os.path.dirname(os.path.abspath(build_dir))
    build_name = os.path.basename(os.path.abspath(build_dir))
    if build_name.startswith("build_"):
        board_name = build_name[len("build_") :]
    else:
        board_name = os.path.basename(os.path.abspath(board_dir))
    resolved = ptab.resolve_project_ptab_paths(
        project_root, board_name, chip_name, board_path=board_dir
    )
    candidates = [
        resolved.get("project_full_ptab"),
        resolved.get("project_yaml_ptab"),
        resolved.get("board_base_ptab"),
        resolved.get("board_fallback_ptab"),
    ]
    overlays = resolved.get("overlay_paths") or {}
    if not any(path and os.path.isfile(path) for path in candidates) and not any(
        overlays.values()
    ):
        return None, None
    try:
        prepared = ptab.prepare_project_ptab(
            project_root,
            board_name,
            chip_name,
            board_path=board_dir,
            emit_summary=False,
            validate=False,
        )
    except Exception as exc:  # noqa: BLE001 - project overlay/table problem
        raise BackendError(
            f'Cannot resolve partition table for "{board_dir}": {exc}'
        ) from exc
    return prepared.get("ptab_obj"), prepared.get("effective_path") or prepared.get(
        "path"
    )


def _find_code_partition(partitions: Sequence[Dict[str, Any]]) -> Optional[Dict[str, Any]]:
    for part in partitions:
        if not isinstance(part, dict):
            continue
        if str(part.get("name", "")) == "hcpu_flash_code":
            return part
    for part in partitions:
        if not isinstance(part, dict):
            continue
        if (
            str(part.get("type", "")) == "app"
            and str(part.get("subtype", "")) == "factory"
            and str(part.get("core", "HCPU")).upper() == "HCPU"
        ):
            return part
    return None


def _ptab_memory_entry(
    ptab_obj: Any, region: str
) -> Optional[Dict[str, Any]]:
    for entry in ptab_obj.memory or []:
        if not isinstance(entry, dict):
            continue
        if str(entry.get("mpi", "")).strip().lower() == region:
            return entry
    return None


def _legacy_code_region(mems: Any) -> Optional[Tuple[int, Optional[int]]]:
    """Find ``(base + offset, max_size)`` of the HCPU code region in a v1/v2 table."""
    tagged: List[Tuple[int, Optional[int]]] = []
    fallback: List[Tuple[int, Optional[int]]] = []
    for mem in mems or []:
        if not isinstance(mem, dict):
            continue
        regions = mem.get("regions")
        base = mem.get("base")
        if not isinstance(regions, list) or base is None:
            continue
        try:
            base_int = int(str(base), 0)
        except ValueError:
            continue
        for region in regions:
            if not isinstance(region, dict):
                continue
            tags = {str(tag).upper() for tag in (region.get("tags") or [])}
            types = {str(kind).lower() for kind in (region.get("type") or [])}
            core = str(region.get("core") or "hcpu").lower()
            if core != "hcpu":
                continue
            is_tagged = "HCPU_FLASH_CODE" in tags
            is_code = is_tagged or (
                "app_exec" in types and "app_img" in types
            )
            if not is_code or (not is_tagged and "DFU_FLASH_CODE" in tags):
                continue
            try:
                offset = int(str(region.get("offset", 0)), 0)
            except ValueError:
                continue
            size = region.get("max_size", region.get("size"))
            size_int: Optional[int]
            try:
                size_int = int(str(size), 0) if size is not None else None
            except ValueError:
                size_int = None
            (tagged if is_tagged else fallback).append(
                (base_int + offset, size_int)
            )
    if tagged:
        return tagged[0]
    if fallback:
        return fallback[0]
    return None


def _ptab_props(
    root: str,
    board_dir: str,
    machine: str,
    series: str,
    defines: Dict[str, str],
    elf_path: str,
) -> List[Tuple[str, str]]:
    """Machine properties derived from the effective partition table and ELF."""
    props: List[Tuple[str, str]] = []

    build_dir = os.path.dirname(os.path.abspath(elf_path))
    ptab_obj: Any = None
    ptab_path: Optional[str] = None
    if os.path.isdir(board_dir):
        ptab_obj, ptab_path = _project_ptab(root, board_dir, build_dir, machine)
    code_cbus: Optional[int] = None
    code_sbus: Optional[int] = None
    code_region = ""
    code_region_size: Optional[int] = None
    exec_sbus: Optional[int] = None
    exec_cbus: Optional[int] = None
    if ptab_obj is not None:
        ptab = _load_ptab_module(root)
        if hasattr(ptab_obj, "is_v3") and ptab_obj.is_v3():
            try:
                partitions = ptab_obj.partitions
                chip_config = ptab.load_chip_config(series)
            except Exception as exc:  # noqa: BLE001 - malformed board table
                raise BackendError(
                    f"Cannot read partition table {ptab_path}: {exc}"
                ) from exc
            code = _find_code_partition(partitions)
            if code is not None:
                code_region = str(code.get("region", "")).strip().lower()
                offset = ptab.parse_size(code.get("offset", 0))
                try:
                    code_sbus, code_cbus = ptab.resolve_region_address(
                        code_region, offset, chip_config, core=code.get("core") or "HCPU"
                    )
                except Exception as exc:  # noqa: BLE001
                    raise BackendError(
                        f"Cannot resolve code partition {code_region}+{offset:#x} "
                        f"in {ptab_path}: {exc}"
                    ) from exc
                mem = _ptab_memory_entry(ptab_obj, code_region)
                if mem is not None:
                    size = mem.get("size")
                    if size is not None:
                        code_region_size = ptab.parse_size(size)
                exec_def = code.get("exec")
                if isinstance(exec_def, dict) and exec_def.get("region"):
                    exec_region = str(exec_def.get("region", "")).strip().lower()
                    exec_offset = ptab.parse_size(exec_def.get("offset", 0))
                    try:
                        exec_sbus, exec_cbus = ptab.resolve_region_address(
                            exec_region,
                            exec_offset,
                            chip_config,
                            core=code.get("core") or "HCPU",
                        )
                    except Exception as exc:  # noqa: BLE001
                        raise BackendError(
                            f"Cannot resolve exec region {exec_region}+{exec_offset:#x} "
                            f"in {ptab_path}: {exc}"
                        ) from exc
        else:
            # Legacy v1/v2 JSON table: entries carry a base and a region list.
            try:
                mems = ptab_obj.content_mems()
            except Exception as exc:  # noqa: BLE001
                raise BackendError(
                    f"Cannot read partition table {ptab_path}: {exc}"
                ) from exc
            found = _legacy_code_region(mems)
            if found is not None:
                code_cbus, code_region_size = found

    vector_addr: Optional[int] = None
    if os.path.isfile(elf_path):
        vector_addr = elf_vector_address(elf_path)

    if machine == "sf32lb52x":
        psram1 = _flag(defines, "BSP_USING_PSRAM1")
        # Kconfig emits BSP_QSPI1_MODE alongside BSP_MPI1_MODE_<n> for this
        # series; 0 is NOR, 1 NAND and 2..6 are PSRAM variants.
        mode = _int_value(defines, "BSP_QSPI1_MODE")
        if mode is not None and 2 <= mode <= 6:
            psram1 = True
        if psram1:
            mpi1_psram = True
        elif mode in (0, 1):
            # An explicit NOR/NAND MPI1 mode wins even when no boot address
            # could be derived from the ELF.
            mpi1_psram = False
        else:
            # Without an explicit mode, an MPI1 boot address outside the MPI1
            # window means the code runs from PSRAM.
            flash = code_cbus if code_cbus is not None else vector_addr
            if flash is None:
                raise BackendError(
                    "Cannot determine the 52x MPI1 boot medium: "
                    "BSP_QSPI1_MODE is missing and no boot address was found "
                    f"in {elf_path}"
                )
            mpi1_psram = not (
                _52X_MPI1_BASE <= flash < _52X_MPI1_BASE + _52X_MPI1_SIZE
            )
        props.append(("mpi1-psram", "on" if mpi1_psram else "off"))

        exec_base = vector_addr if vector_addr is not None else code_cbus
        if exec_base is not None:
            props.append(("flash-base", f"0x{exec_base:08x}"))

        if mpi1_psram:
            flash_size = _52X_PSRAM_FLASH_SIZE
        else:
            flash_size = code_region_size or 0
        if flash_size:
            props.append(("flash-size", f"0x{flash_size:x}"))
        return props

    # 56x / 57x / 58x: the boot flash is a QSPI XIP window (MPI3/MPI4).
    if code_cbus is None and vector_addr is not None:
        code_cbus = vector_addr
    if code_cbus is not None:
        props.append(("flash-base", f"0x{code_cbus:08x}"))
    if code_region_size is None:
        # Fall back to the board's configured flash window when ptab did not
        # list the region.
        size_mb = _int_value(defines, "BSP_QSPI3_MEM_SIZE") or _int_value(
            defines, "BSP_QSPI4_MEM_SIZE"
        )
        if size_mb:
            code_region_size = size_mb * 1024 * 1024
    if code_region_size:
        props.append(("flash-size", f"0x{code_region_size:x}"))

    if machine == "sf32lb58x":
        # The 58x machine requires exec-base in the MPI1 PSRAM SBUS view
        # (0x60000000..), while the linker links the image at its CBUS alias.
        # The ptab's exec region resolves to the SBUS side directly.
        exec_base = exec_sbus
        if (
            exec_base is None
            and vector_addr is not None
            and 0x10000000 <= vector_addr < 0x20000000
        ):
            exec_base = vector_addr + 0x50000000
        if exec_base is not None:
            props.append(("exec-base", f"0x{exec_base:08x}"))

    return props


def _psram_props(
    machine: str, defines: Dict[str, str]
) -> List[Tuple[str, str]]:
    props: List[Tuple[str, str]] = []
    # Only an MPI configured as PSRAM has a RAM window to describe; e.g. the
    # 57x EPD board has MPI2 as NOR flash but still carries BSP_QSPI2_MEM_SIZE.
    mode = _int_value(defines, "BSP_QSPI1_MODE")
    if _flag(defines, "BSP_USING_PSRAM1") or (
        mode is not None and 2 <= mode <= 6
    ):
        qspi1 = _int_value(defines, "BSP_QSPI1_MEM_SIZE")
        if qspi1 is not None and qspi1 > 0:
            props.append(("psram-size", f"0x{qspi1 * 1024 * 1024:x}"))
    if machine in ("sf32lb56x", "sf32lb57x", "sf32lb58x"):
        qspi2 = _int_value(defines, "BSP_QSPI2_MEM_SIZE")
        if _flag(defines, "BSP_USING_PSRAM2"):
            if qspi2 is not None and qspi2 > 0:
                props.append(("psram2-size", f"0x{qspi2 * 1024 * 1024:x}"))
        else:
            # MPI2 is NOR flash (e.g. the 57x EPD board): explicitly disable
            # the machine's default PSRAM2 window (4 MiB on 56x/57x, 16 MiB on
            # 58x) so flash-base in MPI2 does not overlap it.
            props.append(("psram2-size", "0"))
    return props


def _find_ezip_tool(root: str) -> Optional[str]:
    override = os.environ.get("SIFLI_EZIP_TOOL")
    if override:
        return override if os.path.isfile(override) else None
    if os.name == "nt":
        key = "nt"
    elif sys.platform == "darwin":
        key = "darwin"
    else:
        key = "posix"
    name = _EZIP_TOOLS[key]
    path = os.path.join(root, "tools", "png2ezip", name)
    return path if os.path.isfile(path) else None


def _display_kind(defines: Dict[str, str]) -> str:
    if not _flag(defines, "BSP_USING_LCD"):
        return "none"
    if _flag(defines, "BSP_LCDC_USING_QADSPI") or _flag(
        defines, "BSP_LCDC_USING_DDR_QADSPI"
    ):
        return "qspi"
    if _flag(defines, "BSP_LCDC_USING_DPI"):
        return "dpi"
    if _flag(defines, "BSP_LCDC_USING_DSI") or _flag(
        defines, "BSP_LCDC_USING_DSI_VIDEO"
    ):
        return "dsi"
    if _flag(defines, "BSP_LCDC_USING_DIRECT_EPD"):
        return "epd"
    return "unsupported"


def _gpio_pin_modelled(machine: str, pin: int) -> bool:
    """Whether the full-chip QEMU GPIO model of ``machine`` has this input line."""
    if not (_GPIO1_PIN_BASE <= pin < _GPIO_PIN_LIMIT):
        return False
    gpio1_lines, gpio2_lines = _GPIO_MODEL_LINES.get(machine, (0, 0))
    if pin < _GPIO2_PIN_BASE:
        return pin < gpio1_lines
    return (pin - _GPIO2_PIN_BASE) < gpio2_lines


def _pin_problem(machine: str, pin: int, label: str) -> Optional[str]:
    if not (_GPIO1_PIN_BASE <= pin < _GPIO_PIN_LIMIT):
        return f"{label} pin {pin} is outside the rt_pin range 0..159"
    if not _gpio_pin_modelled(machine, pin):
        return f"{label} pin {pin} is not modelled by the {machine} QEMU GPIO model"
    return None


def _derive_input_config(
    defines: Dict[str, str], machine: str
) -> BoardInputConfig:
    """Derive the key/encoder GPIO lines from the build's resolved config."""
    keys: List[KeyInputConfig] = []
    reasons: List[str] = []
    for name in ("KEY1", "KEY2"):
        if not _flag(defines, f"BSP_USING_{name}"):
            continue
        pin = _int_value(defines, f"BSP_{name}_PIN")
        if pin is None:
            reasons.append(f"{name} is enabled but BSP_{name}_PIN is missing")
            continue
        problem = _pin_problem(machine, pin, name)
        if problem is not None:
            reasons.append(problem)
            continue
        keys.append(
            KeyInputConfig(
                name=name,
                pin=pin,
                active_high=_flag(defines, f"BSP_{name}_ACTIVE_HIGH"),
            )
        )

    encoder: Optional[EncoderInputConfig] = None
    if _flag(defines, "ENCODER_USING_DK05E01TF412"):
        # Kconfig defaults when the symbols are not emitted by rtconfig.h.
        pin_a = _int_value(defines, "ENCODE_INPUT_PIN_A")
        pin_b = _int_value(defines, "ENCODE_INPUT_PIN_B")
        pin_a = 45 if pin_a is None else pin_a
        pin_b = 41 if pin_b is None else pin_b
        problems = [
            problem
            for problem in (
                _pin_problem(machine, pin_a, "encoder A"),
                _pin_problem(machine, pin_b, "encoder B"),
            )
            if problem is not None
        ]
        if problems:
            reasons.extend(problems)
        else:
            encoder = EncoderInputConfig(pin_a=pin_a, pin_b=pin_b)

    if not keys and encoder is None and not reasons:
        reasons.append("no physical key or encoder is enabled in the build config")
    return BoardInputConfig(
        keys=tuple(keys),
        encoder=encoder,
        reason="; ".join(reasons) if reasons else None,
    )


#: Build outputs that name every flashed image and its address.
_SFTOOL_MANIFEST = "sftool_param.json"
_JLINK_MANIFEST = "download.jlink"

#: Flashed images that are not preloaded by QEMU; the main image boots as
#: ``-kernel`` and the rest are preloaded with ``-device loader``.
_EXCLUDED_MANIFEST_NAMES = ("bootloader.bin", "ftab.bin")
_EXCLUDED_MANIFEST_DIRS = ("bootloader", "ftab")
_KERNEL_MANIFEST_NAMES = ("main.bin", "main.app.bin")


def _manifest_address(value: Any, manifest_path: str, entry_path: str) -> int:
    if isinstance(value, int) and not isinstance(value, bool):
        return value
    try:
        return int(str(value).strip(), 0)
    except (TypeError, ValueError) as exc:
        raise BackendError(
            f'{manifest_path}: image "{entry_path}" has an invalid address {value!r}'
        ) from exc


def _flash_manifest_entries(
    build_dir: str,
) -> Tuple[Optional[str], List[Tuple[str, int]]]:
    """Read ``(manifest_path, entries)`` from the build's flashing manifest.

    ``sftool_param.json`` is preferred; ``download.jlink`` is the fallback when
    only the probe script exists. Both are produced by the build regardless of
    the partition table version.
    """
    sftool_path = os.path.join(build_dir, _SFTOOL_MANIFEST)
    if os.path.isfile(sftool_path):
        try:
            config = read_sftool_param(build_dir)
        except FirmwareError as exc:
            raise BackendError(str(exc)) from exc
        write_flash = config.get("write_flash") or {}
        if not isinstance(write_flash, dict):
            raise BackendError(f"{sftool_path}: write_flash must be an object")
        files = write_flash.get("files") or []
        if not isinstance(files, list):
            raise BackendError(f"{sftool_path}: write_flash.files must be a list")
        entries: List[Tuple[str, int]] = []
        for entry in files:
            if not isinstance(entry, dict) or not entry.get("path"):
                continue
            path = str(entry["path"])
            address = entry.get("address")
            # Hex/ELF images are written without an address; they are not
            # raw flash images QEMU can preload.
            if (
                address is None
                or (isinstance(address, str) and not address.strip())
                or path.lower().endswith((".hex", ".elf"))
            ):
                continue
            entries.append(
                (path, _manifest_address(address, sftool_path, path))
            )
        return sftool_path, entries

    script_path = os.path.join(build_dir, _JLINK_MANIFEST)
    if os.path.isfile(script_path):
        try:
            lines = load_lines_from_download_script(script_path)
        except FirmwareError as exc:
            raise BackendError(str(exc)) from exc
        entries = []
        for line in lines:
            parts = line.split()
            if len(parts) < 3 or parts[0].lower() != "loadbin":
                continue
            path = parts[1].strip('"')
            if path.lower().endswith((".hex", ".elf")):
                continue
            entries.append(
                (path, _manifest_address(parts[2], script_path, path))
            )
        return script_path, entries

    return None, []


def _manifest_image(
    build_dir: str, manifest_path: str, name: str, addr: int
) -> LoaderConfig:
    relative = portable(name)
    parts = [part for part in relative.split("/") if part]
    if (
        not parts
        or relative.startswith("/")
        or re.match(r"^[A-Za-z]:", relative)
        or any(part == ".." for part in parts)
    ):
        raise BackendError(
            f'{manifest_path}: image "{name}" escapes the build directory'
        )
    expected = os.path.abspath(os.path.join(build_dir, *parts))
    if not os.path.isfile(expected):
        raise BackendError(
            f'{manifest_path}: image "{name}" is missing; expected {expected}'
        )
    return LoaderConfig(name=name, file=expected, addr=addr)


def _derive_flash_images(
    build_dir: str,
) -> Tuple[Optional[str], Tuple[LoaderConfig, ...]]:
    """Turn the flashing manifest into the raw kernel and preloaded loaders.

    ``main.elf`` already carries the flash2 PT_LOAD segments, so loading them
    again with ``-device loader`` would overlap the ROM regions. The raw main
    image from the manifest boots as ``-kernel`` and every other flashed image
    is preloaded separately.
    """
    manifest_path, entries = _flash_manifest_entries(build_dir)
    if manifest_path is None:
        return None, ()

    kernel_entry: Optional[Tuple[str, int]] = None
    loader_entries: List[Tuple[str, int]] = []
    for name, addr in entries:
        relative = portable(name)
        parts = [part for part in relative.split("/") if part not in ("", ".")]
        if not parts:
            continue
        base = parts[-1].lower()
        directories = {part.lower() for part in parts[:-1]}
        if base in _EXCLUDED_MANIFEST_NAMES or any(
            directory in _EXCLUDED_MANIFEST_DIRS for directory in directories
        ):
            continue
        if kernel_entry is None and base in _KERNEL_MANIFEST_NAMES:
            kernel_entry = (name, addr)
        else:
            loader_entries.append((name, addr))

    if kernel_entry is None:
        return None, ()
    kernel = _manifest_image(build_dir, manifest_path, *kernel_entry)
    loaders = tuple(
        _manifest_image(build_dir, manifest_path, name, addr)
        for name, addr in loader_entries
    )
    return kernel.file, loaders


def derive_board_config(
    build_dir: str,
    board: str,
    root: str = REPOSITORY_ROOT,
) -> BoardQemuConfig:
    """Read the build's resolved config and return the QEMU board description."""
    rtconfig_path = os.path.join(build_dir, "rtconfig.h")
    if not os.path.isfile(rtconfig_path):
        raise BackendError(
            f'No rtconfig.h in "{build_dir}"; build the project first '
            f"(scons --board={board})."
        )
    board_base, _core = split_platform(board)
    defines = parse_rtconfig_h(rtconfig_path)

    if _flag(defines, "SOC_QEMU"):
        raise BackendError(
            f'"{board}" is a pseudo-SoC QEMU carrier (SOC_QEMU); use the "qemu" '
            "backend for it, not qemu_system"
        )

    machine = ""
    series = ""
    for symbol, machine_name, series_name in _MACHINE_SERIES:
        if _flag(defines, symbol):
            machine, series = machine_name, series_name
            break
    if not machine:
        raise BackendError(
            f'"{board}": rtconfig.h does not select a supported SiFli SoC '
            "(SOC_SF32LB52X/56X/57X/58X); qemu_system cannot run it"
        )

    display_kind = _display_kind(defines)
    width = _int_value(defines, "LCD_HOR_RES_MAX") or 0
    height = _int_value(defines, "LCD_VER_RES_MAX") or 0
    display_size: Tuple[int, int] = (width, height) if width > 0 and height > 0 else (0, 0)

    panel: Optional[PanelConfig] = None
    if display_kind == "qspi":
        if width <= 0 or height <= 0:
            raise BackendError(
                f'"{board}": QSPI display selected but LCD_HOR_RES_MAX/'
                f"LCD_VER_RES_MAX are missing in {rtconfig_path}"
            )
        panel_id = None
        id_reg = None
        for symbol, profile in _PANEL_PROFILES.items():
            if _flag(defines, symbol):
                panel_id, id_reg = profile
                break
        panel = PanelConfig(width, height, panel_id, id_reg)

    touch: Optional[TouchConfig] = None
    if _flag(defines, "BSP_USING_TOUCHD") and _flag(defines, "TSC_USING_FT6146"):
        irq_pin = _int_value(defines, "TOUCH_IRQ_PIN")
        if irq_pin is None:
            raise BackendError(
                f'"{board}": TSC_USING_FT6146 is enabled but TOUCH_IRQ_PIN is '
                f"missing in {rtconfig_path}"
            )
        bus = _string_value(defines, "TOUCH_DEVICE_NAME", "i2c1")
        logger_enabled = any(
            _flag(defines, name)
            for name in ("RT_USING_ULOG", "RT_DEBUG", "DBG_ENABLE")
        )
        touch = TouchConfig(
            bus=bus,
            irqchip="gpio1",
            irq_pin=irq_pin,
            address=0x38,
            max_x=width or 390,
            max_y=height or 450,
            logger_enabled=logger_enabled,
        )

    board_dir = os.path.join(root, "customer", "boards", board_base)
    elf_path = os.path.join(build_dir, ELF_NAME)
    props: List[Tuple[str, str]] = []
    props.extend(_ptab_props(root, board_dir, machine, series, defines, elf_path))
    props.extend(_psram_props(machine, defines))

    ezip_tool = _find_ezip_tool(root) if _flag(defines, "LV_USE_EZIP") else None
    if ezip_tool:
        props.append(("ezip-tool", ezip_tool))

    kernel, loaders = _derive_flash_images(os.path.abspath(build_dir))

    return BoardQemuConfig(
        board=board_base,
        machine=machine,
        machine_props=tuple(props),
        display_kind=display_kind,
        display_size=display_size,
        panel=panel,
        touch=touch,
        ezip_tool=ezip_tool,
        input=_derive_input_config(defines, machine),
        kernel=kernel,
        loaders=loaders,
    )


# -- command line ------------------------------------------------------------


def build_command(
    cfg: BoardQemuConfig,
    qemu_exe: str,
    elf: str,
    qmp_port: Optional[int] = None,
    display: Optional[str] = "none",
    extra: Sequence[str] = (),
    name: Optional[str] = None,
    qtest_port: Optional[int] = None,
) -> List[str]:
    """Build the full-chip QEMU invocation.

    Passing ``qmp_port=None`` omits ``-qmp`` (for interactive runs without
    QMP automation). Passing ``display=None`` omits ``-display`` so QEMU uses
    its platform default display backend (e.g. ``sdl``); pass ``"none"`` for
    headless runs.
    """
    machine = cfg.machine
    if cfg.machine_props:
        # QEMU's -M option list uses ',' as separator; a literal comma in a
        # property value (e.g. an EZIP tool path) is written as a double comma.
        machine += "," + ",".join(
            f"{key}={str(value).replace(',', ',,')}"
            for key, value in cfg.machine_props
        )

    command: List[str] = [qemu_exe, "-M", machine]
    if name:
        command += ["-name", name]
    panel_global: List[str] = []
    if cfg.panel is not None:
        panel = cfg.panel
        parts = [
            "sifli-lcd-panel",
            "id=panel",
            f"width={panel.width}",
            f"height={panel.height}",
        ]
        if panel.id_reg is not None:
            parts.append(f"id-reg={panel.id_reg}")
        # `id` is also the QOM device id option; the panel's controller ID is a
        # property of the same name, so it is set with `-global` instead.
        if panel.panel_id is not None:
            panel_global = ["-global", f"sifli-lcd-panel.id=0x{panel.panel_id:x}"]
        command += panel_global
        command += ["-device", ",".join(parts)]
    if cfg.touch is not None:
        touch = cfg.touch
        command += [
            "-device",
            ",".join(
                [
                    "ft6146",
                    "id=touch",
                    f"bus={touch.bus}",
                    f"irqchip={touch.irqchip}",
                    f"irq-pin={touch.irq_pin}",
                    f"address=0x{touch.address:x}",
                    f"max-x={touch.max_x}",
                    f"max-y={touch.max_y}",
                ]
            ),
        ]
    if display is not None:
        command += ["-display", display]
    command += [
        "-monitor",
        "none",
        "-serial",
        "stdio",
    ]
    if qmp_port is not None:
        command += [
            "-qmp",
            f"tcp:127.0.0.1:{qmp_port},server=on,wait=off",
        ]
    if qtest_port is not None:
        # QEMU connects to our loopback listener as a qtest client; the
        # channel drives emulated GPIO input lines with `set_irq_in`. `-S`
        # keeps the guest paused until those initial levels are applied.
        command += ["-S", "-qtest", f"tcp:127.0.0.1:{int(qtest_port)}"]
    for loader in cfg.loaders:
        command += [
            "-device",
            f"loader,file={str(loader.file).replace(',', ',,')},"
            f"addr=0x{loader.addr:x}",
        ]
    command += [
        "-kernel",
        cfg.kernel or elf,
    ]
    command += [str(item) for item in extra]
    return command


__all__ = [
    "BoardInputConfig",
    "BoardQemuConfig",
    "EncoderInputConfig",
    "KeyInputConfig",
    "LoaderConfig",
    "PanelConfig",
    "TouchConfig",
    "build_command",
    "derive_board_config",
    "elf_load_address",
    "elf_vector_address",
    "parse_rtconfig_h",
]
