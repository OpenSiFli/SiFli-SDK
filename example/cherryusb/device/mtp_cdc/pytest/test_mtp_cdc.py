# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""End-to-end check of the CherryUSB MTP + CDC ACM composite example.

One USB connection carries two functions. What Windows saw -- the identity, the
two function interfaces and their classes, the CDC echo -- is asked of the
``usb_host`` fixture, which talks to the Lab Agent that owns the USB port; the
firmware's own console supplies the boot evidence, the configure event and the
contents of the MTP storage.

MTP is not mass storage: the host gets no drive letter, so the usual
"mount the volume and read a file" step is not available here. The MTP side is
checked two ways instead -- the interface descriptor (class 6 / subclass 1 /
protocol 1, the Still Image triplet) from the host, and the backing filesystem
from the device console, which can list what MTP is about to serve.

``usb_host`` has no cursor, so every host-side test re-acquires the device
through :func:`_wait_for_device` instead of carrying state over from the
previous test. That keeps each test runnable on its own. The boot and configure
tests are different: they need the console to have been opened before the board
reset, which the runner arranges, and a direct invocation can deselect them.
"""

from __future__ import annotations

import re
import time

from lab.runner.suite_helpers import cherryusb
from lab.runner.usb_host import UsbConflict
from lab.runner.usb_host import UsbNotFound

#: Identity ``src/mtp_cdc.c`` puts in the device and string descriptors. The
#: serial distinguishes this demo from others sharing its VID/PID. The bench
#: still needs a host-visible disconnect to discard a previous enumeration.
VID = 0x38F4
PID = 0xFFFF
SERIAL = "2026121400"

#: The greeting from ``main``. It is a literal from the source and
#: ``dut.expect`` compiles its pattern as a regex, so it is escaped.
GREETING = "USB MTP + CDC ACM composite demo!"

#: Printed by ``usbd_event_handler`` on ``USBD_EVENT_CONFIGURED``, i.e. once
#: SET_CONFIGURATION has been accepted. It is the device-side proof that
#: enumeration completed, not merely that the host listed a device.
CONFIGURED = "USB configured: MTP + CDC ACM ready"

#: Storage setup failures should never precede a successful configuration.
MOUNT_FAILURES = (
    "mtp: create ram fs failed",
    "mtp: mount ram fs failed",
    "mtp: create demo file failed",
)

#: Interface layout declared by ``config_descriptor_fs``: CDC ACM occupies 0
#: and 1 (the association descriptor covers the pair), MTP is interface 2.
#: ``MTP_DESCRIPTOR_INIT(0x02, ...)`` is where the number comes from.
CDC_INTERFACES = (0, 1)
MTP_INTERFACE = 2
MTP_TRIPLET = (6, 1, 1)  # bInterfaceClass/SubClass/Protocol: Still Image

#: What the demo leaves on the RAM filesystem: ``mtp_simfs_create_demo_file``
#: writes ``MTP_SIMFS_FILE_NAME`` = ``cherryusb.txt`` with this exact content,
#: so its length is also the size the console should report.
DEMO_FILE = "cherryusb.txt"
DEMO_CONTENT = b"CherryUSB MTP test file\r\n"

#: The stand-alone full-speed packet must echo before the next write. The
#: longer write checks that back-to-back packets are not lost during an echo.
FS_BULK_MPS = 64
CDC_PAYLOADS = (b"SiFli\r\n", bytes(range(FS_BULK_MPS)), b"ping\n",
                bytes(range(FS_BULK_MPS * 2 + 7)))

#: Bounded retry for the first open. The port can be reported as enumerated
#: while a handle still holds it, typically a session left over from an earlier
#: run. Only refusals that can clear on their own are retried, and the final one
#: is reported with the port name instead of being read as a firmware failure.
OPEN_TIMEOUT = 30.0
OPEN_INTERVAL = 1.0

#: How long to keep re-reading the retained console transcript for a line the
#: USB events produced. ``wait_for`` has already confirmed the device on the
#: host side, so the wait only covers the console stream catching up.
TRANSCRIPT_TIMEOUT = 10.0
TRANSCRIPT_INTERVAL = 0.5


def _wait_for_device(usb_host, *, require_com=False):
    """Return this example's device, waiting for it to enumerate.

    ``require_com`` is added to the match only when the calling test needs the
    port: the agent compares the key against ``bool(com_ports)``, so leaving it
    out means "do not care", while ``False`` would mean "must have none".
    """
    criteria = {"vid": VID, "pid": PID, "serial": SERIAL}
    if require_com:
        criteria["require_com"] = True
    return usb_host.wait_for(timeout=30, **criteria)


def _open_serial(usb_host, device, *, timeout=OPEN_TIMEOUT, interval=OPEN_INTERVAL):
    """Open the device's CDC port, retrying a refusal that can clear on its own.

    Only two refusals are retried: ``UsbConflict`` (the port is still held, e.g.
    by a session from an earlier run, or the OS refused the handle) and
    ``UsbNotFound`` (the device is re-enumerating). ``UsbDenied``,
    ``UsbHostUnavailable`` and any other ``UsbHostError`` are permanent for this
    run and propagate at once, so a misconfigured bench does not wait out the
    budget. On exhaustion the last refusal is chained onto an error of the same
    kind that names the port.
    """
    ports = ", ".join(entry.port for entry in device.com_ports) or "none"
    deadline = time.monotonic() + timeout
    attempts = 0
    while True:
        attempts += 1
        try:
            return usb_host.serial(device)
        except (UsbConflict, UsbNotFound) as exc:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise type(exc)(
                    f"{device.key}: could not open {ports} within {timeout:.0f}s "
                    f"after {attempts} attempt(s); the last refusal was: {exc}"
                ) from exc
            time.sleep(min(interval, remaining))


def _read_transcript(dut):
    """Return the console's retained output without moving its cursor.

    ``dut.expect`` cannot serve for lines produced by USB events: its cursor
    only moves forward, and such a line can be printed before the shell prompt
    that an earlier test already consumed. Reading from offset 0 re-scans the
    retained stream instead.
    """
    transcript, _ = dut.console.read_from(0, 0.0)
    return transcript


def _expect_in_transcript(
    dut, *patterns, timeout=TRANSCRIPT_TIMEOUT, interval=TRANSCRIPT_INTERVAL
):
    """Wait for every pattern in the console's retained transcript.

    The stream is re-read until every pattern is present because the agent's
    reader may still be catching up with what the device printed.
    """
    deadline = time.monotonic() + timeout
    while True:
        transcript = _read_transcript(dut)
        missing = [
            pattern
            for pattern in patterns
            if re.search(pattern, transcript) is None
        ]
        if not missing:
            return transcript
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise AssertionError(
                f"the console transcript never carried {missing}; "
                f"last transcript tail:\n{transcript[-2000:] or '<empty>'}"
            )
        time.sleep(min(interval, remaining))


def _interface_numbers(device):
    """The interface numbers the host read from the configuration descriptor."""
    return tuple(sorted(entry.number for entry in device.interfaces))


def _interface_at(device, number):
    """Return interface ``number``, or ``None`` when it was not reported."""
    for entry in device.interfaces:
        if entry.number == number:
            return entry
    return None


def test_boots_the_composite_device(dut):
    """The greeting and then the shell prompt.

    ``expect_all`` consumes the patterns in print order because the console
    cursor only moves forward, so a missing greeting fails here even when the
    prompt arrives. This test only proves the firmware started; enumeration is
    the host-side tests' job.
    """
    cherryusb.expect_all(
        dut,
        re.escape(GREETING),
        cherryusb.PROMPT,
        timeout=30,
    )


def test_enumerates_two_functions_on_three_interfaces(usb_host):
    """The host sees the identity, both classes and all three interfaces.

    ``require_com`` makes the port part of the wait, not a separate step:
    Windows binds the CDC function a moment after the device appears.

    The class set is what the composite is for -- an MTP-only build would match
    ``{"mtp"}`` and prove nothing -- and the interface count is what catches a
    dropped function: three interfaces is exactly CDC's control + data pair plus
    MTP, the same budget the cdc_hid_msc example spends on its three functions.
    """
    device = _wait_for_device(usb_host, require_com=True)
    expected = {"cdc", "mtp"}
    missing = expected - set(device.classes)
    assert not missing, (
        f"{device.key} enumerated with classes {device.classes!r}, "
        f"missing {sorted(missing)}"
    )
    numbers = _interface_numbers(device)
    assert numbers == CDC_INTERFACES + (MTP_INTERFACE,), (
        f"{device.key} enumerated with interfaces {numbers!r}, expected "
        f"{CDC_INTERFACES + (MTP_INTERFACE,)}, i.e. CDC control + data and MTP"
    )


def test_reports_usb_configuration(dut, usb_host):
    """The console reports the configure event and no storage failure.

    The line comes from ``usbd_event_handler``, not from ``main``: it can be
    printed before or after the shell prompt, so a forward-only ``dut.expect``
    would miss it once the boot test has consumed the prompt. The retained
    transcript is scanned instead.

    Only ``USB configured: MTP + CDC ACM ready`` is asserted. Board evidence for
    the USB examples of this SDK shows that ``USBD_EVENT_CONNECTED`` is not
    produced on this MUSB port, so a "connected" line never reaches the console;
    its absence is a property of the port, not a firmware regression. The
    configured event is the reliable evidence that enumeration reached
    SET_CONFIGURATION.

    Check the same transcript for storage setup failures: the demo must not
    start USB if the RAM filesystem or the sample file could not be prepared.

    Scanning from offset 0 relies on the console having been opened before the
    board reset (the runner arranges that); in a direct run against an already
    booted board the stream starts after boot and the event was never retained,
    so this test must be deselected there.
    """
    _wait_for_device(usb_host)
    transcript = _expect_in_transcript(dut, re.escape(CONFIGURED))
    failures = [line for line in MOUNT_FAILURES if line in transcript]
    assert not failures, (
        "the MTP storage never came up, the console printed "
        f"{failures!r}:\n{transcript[-2000:]}"
    )


def test_cdc_echoes_every_packet(dut, usb_host):
    """Each host write comes back byte for byte, in order.

    The firmware only echoes while the host has DTR asserted
    (``usbd_cdc_acm_set_dtr``), which is how a real terminal behaves; the
    session is opened with DTR low, so it is raised explicitly before writing.

    Read after each write, so the full-size write must complete without being
    followed by another OUT write. The following short write checks that OUT
    was re-armed after the echo and its zero-length packet.
    """
    device = _wait_for_device(usb_host, require_com=True)
    with _open_serial(usb_host, device) as serial:
        serial.set_dtr(True)
        for payload in CDC_PAYLOADS:
            written = serial.write(payload)
            assert written == len(payload), (
                f"wrote {written} of {len(payload)} bytes to {serial.port}"
            )
            echoed = serial.read_exact(len(payload), timeout=5)
            assert echoed == payload, (
                f"{serial.port} echoed {echoed!r}, expected {payload!r}"
            )


def test_mtp_interface_is_still_image_and_not_a_disk(usb_host):
    """MTP is a Still Image interface, and no volume is mounted for it.

    Two independent halves of the same claim. The interface triplet
    (bInterfaceClass=6, bInterfaceSubClass=1, bInterfaceProtocol=1) is what
    Windows' MTP driver binds to, and it is read from the interface descriptor
    -- ``classes`` alone cannot show it, because the agent names class 6 "mtp"
    whatever the subclass and protocol are.

    The empty volume list is the other half: mass storage would have appeared as
    a drive, and an MTP function that wrongly advertised class 8 would mount one
    while still listing "mtp" among its classes.
    """
    device = _wait_for_device(usb_host)
    interface = _interface_at(device, MTP_INTERFACE)
    assert interface is not None, (
        f"{device.key} exposes interfaces {_interface_numbers(device)!r}, "
        f"none is interface {MTP_INTERFACE}"
    )
    triplet = (interface.interface_class, interface.subclass, interface.protocol)
    assert triplet == MTP_TRIPLET, (
        f"interface {MTP_INTERFACE} of {device.key} declares "
        f"class/subclass/protocol {triplet}, expected {MTP_TRIPLET} "
        "(Still Image / PTP)"
    )
    assert not device.volumes, (
        f"{device.key} has volumes {device.volumes!r} mounted; MTP exposes no "
        "drive letter, a volume here means the interface was bound as mass "
        "storage"
    )


def test_mtp_storage_holds_the_demo_file(dut, usb_host):
    """The filesystem behind MTP carries the demo file with its content's size.

    Checked on the device console, because MTP gives the host no path to read a
    file by. Two RT-Thread dfs commands are used, both shell-style (``msh`` with
    space-separated arguments): ``lsmatch`` lists the files whose name contains
    the given text, and ``dirsize`` walks the mounted filesystem and totals the
    sizes it finds.

    The byte total is what carries the second claim, not the file count: the
    ``dirsize`` summary in ``dfs_file.c`` prints its format string as
    ``"... file_num\n"``, which has no conversion for the count, so the number is
    never on the wire. The size it does print is ``st_size`` summed over the
    files, which is exactly ``len(DEMO_CONTENT)`` while the demo file is the only
    thing there -- and a filesystem that did not mount reports neither line.

    The capacity half is not decoration either: ``usbd_mtp_stat`` answers the
    root directory's block count from ``statfs``, so a root that does not answer
    ``statfs`` would make MTP report a zero-sized storage while everything else
    still looked healthy.

    ``dut.drain`` first, so a direct run that reuses one console stream cannot
    pass on output left by an earlier run.
    """
    _wait_for_device(usb_host)
    dut.drain()

    dut.send_line(f"lsmatch / {DEMO_FILE}")
    listed = dut.expect(
        rf"(?m)^Match file: /{re.escape(DEMO_FILE)}[ \t]+size[ \t]+\d+\r?\n",
        timeout=10,
    )
    size = int(listed.rsplit(None, 1)[1])
    assert size == len(DEMO_CONTENT), (
        f"/{DEMO_FILE} is {size} bytes, expected {len(DEMO_CONTENT)}; the demo "
        f"file is written by mtp_simfs_create_demo_file() with {DEMO_CONTENT!r}"
    )

    dut.send_line("dirsize /")
    walked = dut.expect(
        r"dirsize\(/\): occupy \d+ used_size \d+ file_num", timeout=10
    )
    used = int(re.search(r"used_size (\d+)", walked).group(1))
    assert used == len(DEMO_CONTENT), (
        f"the MTP root holds {used} bytes across its files, expected "
        f"{len(DEMO_CONTENT)}: /{DEMO_FILE} is {len(DEMO_CONTENT)} bytes and the "
        "demo writes nothing else"
    )
    capacity = dut.expect(r"df\(/\): cap \d+", timeout=5)
    assert int(capacity.rsplit(None, 1)[1]) > 0, (
        f"statfs reports {capacity!r} for the MTP root, expected a non-zero "
        "capacity"
    )
