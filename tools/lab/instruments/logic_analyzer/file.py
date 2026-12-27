# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Write a logic-analyzer capture as a file a human can open.

Two formats, because the two viewers people use read different ones and
neither reads the other's:

``.kvdat``
    Kingst VIS's own data file, established against the captures Kingst VIS
    itself saved and checked against Kingst VIS 3.6.5. Its Open dialog lists
    only ``*.kvdat`` and ``*.kvset`` -- a VCD, an srzip or a CSV is not opened
    at all, so a capture meant for the vendor tool has no other form. The
    layout, every field of which was confirmed in the vendor tool:

    ```
    [<settings> XML]          channel labels and which channels are shown
    "kvdat" 00 00 00
    u64 n_samples, sample_rate, trigger_pos, declared_channels
    then, in ascending channel order, one block per channel with data:
      u32 0x00442323, u8 channel, u8 initial_level, u16 0,
      u64 record_count, then record_count x (u32 position, u8 flag = 0)
      the last record is (n_samples, 0), the end marker
    ```

    ``declared_channels`` is the device's slot count (16), not the number of
    blocks: writing the block count makes Kingst VIS show an empty waveform.
    The end marker is required too -- without it the tail of the capture is
    lost. ``initial_level`` sets the starting phase; an edge list without it
    cannot be replayed.

``.sr`` (srzip)
    sigrok's session file, which is what PulseView opens. An srzip is one
    bit-packed byte (or more, past eight channels) per sample, so unlike
    ``.kvdat`` it cannot be written from the edges alone: the builder holds
    ``samples * unitsize`` bytes, about 28 MB for a 14 M-sample, 12-channel
    capture, and then a copy of it for the archive. sigrok-cli could convert
    the capture instead, but that is a subprocess re-parsing the whole VCD.
    Channel ``i`` occupies bit ``i % 8`` of byte ``i // 8`` of each sample.

``.kvdat`` is written from the edges plus the level each channel started at,
which is what the capture holds; ``.sr`` needs the same pair plus that flat
sample buffer.

Nothing here imports numpy. The capture is a
:class:`lab.instruments.logic_analyzer.analysis.CaptureData`, which can be read from the archive with the
standard library alone.
"""

from __future__ import annotations

import os
import struct
import zipfile
from typing import Any
from typing import Dict
from typing import Iterable
from typing import Mapping
from typing import Optional
from typing import Tuple
from xml.sax.saxutils import escape

from .analysis import CaptureData

#: The magic Kingst VIS looks for between the XML settings and the data.
KVDAT_MAGIC = b"kvdat\x00\x00\x00"

#: The four-byte marker that starts every channel block.
KVDAT_BLOCK_MAGIC = 0x00442323

#: ``declared_channels`` in the header. Every capture Kingst VIS wrote carries
#: 16, and it is the number of channel slots the device has rather than the
#: number of blocks that follow. Writing the block count instead makes Kingst
#: VIS open the file with an empty waveform.
KVDAT_CHANNEL_SLOTS = 16

#: The device element of the settings snapshot. It only tells Kingst VIS which
#: page of its own settings to fill; the waveform is read from the blocks.
DEFAULT_DEVICE = "LA2016"

#: sigrok's srzip container version. 2 is what libsigrok 0.6 writes and reads.
SRZIP_VERSION = b"2"

_SRZIP_SAMPLES = "logic-1-1"
_SRZIP_METADATA = "metadata"


def save_kvdat(
    path: str,
    capture: CaptureData,
    *,
    names: Mapping[str, str] = None,
    levels: Mapping[str, int] = None,
    device: str = DEFAULT_DEVICE,
) -> str:
    """Write ``capture`` as a Kingst VIS data file and return the path.

    ``names`` maps a channel to the signal name to show on its label, and
    defaults to the capture's own channel names. ``levels`` overrides the
    starting level recorded in the capture; it exists for a caller that knows
    the phase and has an older archive that does not.

    The file is built in memory and moved into place: a capture is small
    (one five-byte record per edge), and a half-written ``.kvdat`` would open
    in Kingst VIS looking like a truncated capture.
    """
    data = _kvdat_bytes(capture, names=names, levels=levels, device=device)
    _write_atomically(path, data)
    return path


def save_srzip(
    path: str,
    capture: CaptureData,
    *,
    names: Mapping[str, str] = None,
    levels: Mapping[str, int] = None,
) -> str:
    """Write ``capture`` as a sigrok session file and return the path."""
    data = _srzip_members(capture, names=names, levels=levels)
    _write_atomically(path, data)
    return path


# -- .kvdat ------------------------------------------------------------------


def _kvdat_bytes(
    capture: CaptureData,
    *,
    names: Optional[Mapping[str, str]],
    levels: Optional[Mapping[str, int]],
    device: str,
) -> bytes:
    """The whole file: settings snapshot, magic, header, one block per channel."""
    channels = _channels(capture, names)
    out = bytearray(_kvdat_settings(capture, channels, device))
    out += KVDAT_MAGIC
    out += struct.pack(
        "<QQQQ",
        capture.samples,
        capture.samplerate,
        0,  # trigger_pos: sample 0, so this file and the srzip share a time zero
        KVDAT_CHANNEL_SLOTS,
    )
    for index, channel, _label in channels:
        edges = capture.edges[channel]
        level = _level(capture, channel, levels)
        out += struct.pack(
            "<IBBHQ",
            KVDAT_BLOCK_MAGIC,
            index,
            level,
            0,
            len(edges) + 1,
        )
        for position in edges:
            out += struct.pack("<IB", position, 0)
        # Kingst VIS stops the waveform at the last record, so the end marker is
        # what tells it where the capture ends; without it the tail is lost.
        out += struct.pack("<IB", capture.samples, 0)
    return bytes(out)


def _kvdat_settings(
    capture: CaptureData,
    channels: Iterable[Tuple[int, str, str]],
    device: str,
) -> str:
    """The settings snapshot Kingst VIS reads beside the waveform.

    Only the fields that change what is displayed are written: the channel
    labels and which channels are on, the sample rate and the depth. The rest
    of a real file (software version, trigger setup, the index of the rate in
    the tool's own menu) configures the next capture or the measurement bar,
    and leaving it out neither hides the waveform nor changes its timing.
    """
    entries = list(channels)
    enabled = {index for index, _channel, _label in entries}
    parts = ['<?xml version="1.0" encoding="UTF-8"?>\r\n', "<settings>\r\n"]
    parts.append("    <global>\r\n")
    parts.append(
        "        <chnShowIndex>%s</chnShowIndex>\r\n"
        % ",".join(str(index) for index, _channel, _label in entries)
    )
    parts.append(
        "        <chnShowMultip>%s</chnShowMultip>\r\n"
        % ",".join("1" for _ in entries)
    )
    for index, _channel, label in entries:
        parts.append(
            "        <chnShowName%d>%s</chnShowName%d>\r\n"
            % (index, escape(label), index)
        )
    parts.append("    </global>\r\n")
    parts.append("    <devices>\r\n")
    parts.append("        <%s>\r\n" % escape(device))
    parts.append(
        "            <chnEnable>%s</chnEnable>\r\n"
        % ",".join(
            "1" if index in enabled else "0" for index in range(KVDAT_CHANNEL_SLOTS)
        )
    )
    parts.append("            <smpDepth>%d</smpDepth>\r\n" % capture.samples)
    parts.append("            <smpFrequ>%d</smpFrequ>\r\n" % capture.samplerate)
    parts.append("        </%s>\r\n" % escape(device))
    parts.append("    </devices>\r\n")
    parts.append("</settings>\r\n")
    return "".join(parts).encode("utf-8")


# -- srzip -------------------------------------------------------------------


def _srzip_members(
    capture: CaptureData,
    *,
    names: Optional[Mapping[str, str]],
    levels: Optional[Mapping[str, int]],
) -> bytes:
    """The archive: a version, a metadata block and the packed samples."""
    channels = _channels(capture, names)
    count = len(channels)
    unitsize = (count + 7) // 8
    # One sample per element, one bit per channel; srzip puts channel i in bit
    # i % 8 of byte i // 8, so a run of one level is a mask ORed across that
    # channel's byte for every sample of the run. This is a Python loop over
    # samples x channels -- about a second for a 5.8 M-sample capture with a
    # few edges, longer when the signal toggles often; a vectorised rewrite
    # would have to OR per byte first, because two channels can share one.
    samples = bytearray(unitsize * capture.samples)
    for slot, (_index, channel, _label) in enumerate(channels):
        mask = 1 << (slot % 8)
        byte = slot // 8
        level = _level(capture, channel, levels)
        start = 0
        for position in list(capture.edges[channel]) + [capture.samples]:
            if level:
                for sample in range(start, position):
                    samples[sample * unitsize + byte] |= mask
            level ^= 1
            start = position
    archive = _BytesZip()
    archive.add("version", SRZIP_VERSION)
    archive.add(_SRZIP_METADATA, _srzip_metadata(capture, channels, unitsize))
    archive.add(_SRZIP_SAMPLES, bytes(samples))
    return archive.close()


def _srzip_metadata(
    capture: CaptureData,
    channels: Iterable[Tuple[int, str, str]],
    unitsize: int,
) -> bytes:
    """``metadata``: what libsigrok needs to lay the sample bytes out."""
    entries = list(channels)
    lines = [
        "[global]",
        "sigrok version=in-tree",
        "",
        "[device 1]",
        "capturefile=logic-1",
        "total probes=%d" % len(entries),
        "samplerate=%d" % capture.samplerate,
        "total analog=0",
    ]
    for slot, (_index, _channel, label) in enumerate(entries, start=1):
        lines.append("probe%d=%s" % (slot, label.replace("\n", " ")))
    lines.append("unitsize=%d" % unitsize)
    return ("\n".join(lines) + "\n").encode("utf-8")


class _BytesZip:
    """A ZIP archive assembled in memory, for the atomic write.

    ``zipfile`` can only append to a seekable file, and the caller wants the
    bytes in hand before touching the destination. Member timestamps are fixed
    so the same capture twice is the same bytes, which is what makes the
    round-trip regression test meaningful.
    """

    _STAMP = (1980, 1, 1, 0, 0, 0)

    def __init__(self) -> None:
        import io

        self._buffer = io.BytesIO()
        self._zip = zipfile.ZipFile(
            self._buffer, "w", compression=zipfile.ZIP_DEFLATED
        )

    def add(self, name: str, payload: bytes) -> None:
        info = zipfile.ZipInfo(name, date_time=self._STAMP)
        info.compress_type = zipfile.ZIP_DEFLATED
        info.external_attr = 0o600 << 16
        self._zip.writestr(info, payload)

    def close(self) -> bytes:
        self._zip.close()
        return self._buffer.getvalue()


# -- shared ------------------------------------------------------------------


def _channels(
    capture: CaptureData, names: Optional[Mapping[str, str]]
) -> Tuple[Tuple[int, str, str], ...]:
    """``(device index, channel, label)`` per channel, in device order.

    A channel is named ``CH<n>`` by the agent; anything else cannot be given a
    position in the device's channel list, and a file that invents one would
    show the data on the wrong pin, so it is refused.
    """
    labels = dict(names or {})
    entries = []
    for channel in sorted(capture.edges, key=_channel_index):
        index = _channel_index(channel)
        label = str(labels.get(channel) or channel).strip() or channel
        edges = capture.edges[channel]
        if edges and edges[-1] >= capture.samples:
            # The last edge would land past the declared end: srzip would
            # index outside its sample buffer, and kvdat would write a record
            # after the end marker, which no reader is expected to survive.
            # Better a named refusal than a file that looks plausible.
            raise ValueError(
                f"channel {channel!r} has an edge at sample {edges[-1]}, but "
                f"the capture declares only {capture.samples} samples"
            )
        entries.append((index, channel, label))
    if not entries:
        raise ValueError("the capture has no channel to export")
    if capture.samples <= 0:
        raise ValueError(
            f"the capture holds {capture.samples} samples, so there is no "
            "waveform to write"
        )
    return tuple(entries)


def _channel_index(channel: str) -> int:
    """``CH3`` -> 3. The agent reports these, so anything else is a bug here."""
    text = str(channel)
    if text[:2].upper() != "CH" or not text[2:].isdigit():
        raise ValueError(
            f"channel {channel!r} is not a numbered logic channel (CH0, CH1, ...)"
        )
    index = int(text[2:])
    if index >= KVDAT_CHANNEL_SLOTS:
        raise ValueError(
            f"channel {channel!r} is past the {KVDAT_CHANNEL_SLOTS} slots a "
            "logic channel occupies"
        )
    return index


def _level(
    capture: CaptureData,
    channel: str,
    override: Optional[Mapping[str, int]],
) -> int:
    """The level ``channel`` starts at: the override, the capture's, else 0."""
    source: Dict[str, Any] = dict(capture.levels)
    source.update(override or {})
    level = source.get(channel, 0)
    if level not in (0, 1):
        raise ValueError(
            f"channel {channel!r} has a starting level {level!r}, not 0 or 1"
        )
    return int(level)


def _write_atomically(path: str, data: bytes) -> None:
    """Write ``data`` to ``path.part``, then rename it over ``path``.

    A failed write leaves the destination as it was; the exporters build the
    whole file in memory, so there is no scratch state to clean up beyond the
    temporary name.
    """
    temporary = path + ".part"
    try:
        with open(temporary, "wb") as handle:
            handle.write(data)
        os.replace(temporary, path)
    except BaseException:
        try:
            os.unlink(temporary)
        except OSError:
            pass
        raise


__all__ = [
    "DEFAULT_DEVICE",
    "KVDAT_BLOCK_MAGIC",
    "KVDAT_CHANNEL_SLOTS",
    "KVDAT_MAGIC",
    "SRZIP_VERSION",
    "save_kvdat",
    "save_srzip",
]
