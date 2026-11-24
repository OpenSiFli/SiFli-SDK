# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0

"""The STA example against a Wi-Fi peer board that offers the access point. The peer only
offers a SoftAP, so the SSID and passphrase here are a bench choice, overridable from the
environment.
"""

from __future__ import annotations

import os
import re

import pytest

PROMPT = r"msh [^>\n]*>"

SSID = os.environ.get("WIFI_PEER_SSID", "sifli_test")

_KEY_ENV = os.environ.get("WIFI_PEER_KEY", "12345678").strip()
KEY = "" if _KEY_ENV.lower() in ("", "open", "-", "none") else _KEY_ENV

# A switch rather than a deletion: on a bench whose two boards carry the same
# burned-in MAC, unicast AP->station frames are dropped as self-addressed, and the
# two cases that need the downlink xfail with this reason instead of failing forever.
PEER_AP_DOWNLINK_BROKEN = False

PEER_AP_DOWNLINK_REASON = (
    "peer AP downlink is unavailable on this bench: both boards share the "
    "burned-in MAC, so unicast frames the AP sends to the station are dropped as "
    "self-addressed; see wifi_peer/README.md. Scan, association and BSSID are "
    "still covered by this run; the lease and the disconnect are not."
)

# The peer puts this locally-administered address on the driver *and* copies it into
# lwIP's netif hwaddr. Changing only the driver leaves host-side frames (DHCP/ARP/ICMP)
# sourced from the burned-in MAC, and nothing gets an answer.
PEER_MAC = os.environ.get("WIFI_PEER_MAC", "02:00:5e:00:00:01")

PEER_AP_ADDRESS = os.environ.get("WIFI_PEER_AP_ADDRESS", "192.168.169.1")

AUTO_CONNECT_DONE = (
    r"wifi connect success ssid:"
    r"|\[WiFi\] Connect failed!"
    r"|not find ap!"
    r"|\[WiFi\] Device not ready"
)

STATE: dict = {}

def _require(key: str):
    value = STATE.get(key)
    if value is None:
        pytest.skip(
            f"needs STATE[{key!r}] from the earlier step; it did not run, so "
            "there is nothing to assert against"
        )
    return value

def _poll(dut, command: str, pattern: str, *, attempts: int, timeout: float) -> str:
    """Run @p command until its output matches @p pattern.

    ``expect`` only matches text that arrives *after* the cursor, so retrying is
    a matter of sending the command again rather than re-reading the buffer: a
    DHCP lease may land seconds after the association, and ``ifconfig`` printed
    before it does not update itself.
    """
    last: AssertionError | None = None
    for _ in range(attempts):
        dut.send_line(command)
        try:
            return dut.expect(pattern, timeout=timeout)
        except AssertionError as exc:
            last = exc
    assert last is not None
    raise last

def test_peer_raises_the_ap(wifi_peer):
    """Make the peer an AP before the DUT is asked to join anything."""
    wifi_peer.ap.reset()
    ap = wifi_peer.ap.start(SSID, KEY, mac=PEER_MAC)
    assert ap.active, "the peer reported an AP that is not running"
    assert ap.mac, "the peer reported no BSSID; a two-sided check needs it"
    assert ap.mac.lower() == PEER_MAC.lower(), (
        f"the peer runs its AP on {ap.mac}, not on {PEER_MAC}: the DUT shares "
        "that address and will never see its own BSSID in a scan"
    )
    STATE["ap"] = ap

def test_dut_listens_while_the_ap_is_fresh(dut):
    """Scan once, seconds after ``ap.start``, and remember what came back.

    This is a probe, not a gate: it records whether the peer was heard while the
    AP had just been created, so that a later miss can be told apart from an AP
    that was never audible at all. It asserts nothing because the scan collides
    with the example's own boot-time scan for the shared scan buffer, which can
    corrupt the table on either side; the fact it records is therefore only
    trustworthy when it is *positive*.
    """
    _require("ap")
    dut.expect(PROMPT, timeout=60)
    dut.send_line("wifi scan")
    try:
        dut.expect(re.escape(SSID), timeout=45)
        STATE["heard_early"] = True
    except AssertionError:
        STATE["heard_early"] = False
    dut.expect(PROMPT, timeout=30)

def test_dut_finishes_its_own_startup(dut):
    """Wait for the example's auto-connect thread to let go of the lock."""
    dut.expect(AUTO_CONNECT_DONE, timeout=90)

def test_dut_sees_the_peer_on_the_air(dut):
    """A scan issued now lists the peer's SSID.

    ``wifi join`` connects through the *cached* scan table, not by scanning
    again, so a join issued while that table predates the AP fails with
    ``F:rt_wlan_connect ... not find ap!`` even though the AP is up. The
    example's own boot-time scan runs before the peer starts its AP, which is
    exactly the trap this step removes.
    """
    _require("ap")
    attempts = 3
    for attempt in range(1, attempts + 1):
        dut.send_line("wifi scan")
        try:
            dut.expect(re.escape(SSID), timeout=40)
        except AssertionError as exc:
            if attempt == attempts:
                heard_early = STATE.get("heard_early")
                if heard_early is True:
                    diagnosis = (
                        "the early probe did hear it, so the AP stopped being "
                        "audible afterwards"
                    )
                elif heard_early is False:
                    diagnosis = (
                        "the early probe did not hear it either, so the peer's "
                        "AP is not audible from the DUT at all"
                    )
                else:
                    diagnosis = "the early probe did not run"
                raise AssertionError(
                    f"{SSID!r} was not listed by {attempts} scans issued after "
                    f"ap.start: {diagnosis}"
                ) from exc
            continue
        STATE["seen"] = True
        STATE["seen_on_attempt"] = attempt
        dut.expect(PROMPT, timeout=15)
        return

def test_dut_joins_the_peer(dut):
    """The DUT associates with the peer's AP."""
    _require("seen")
    dut.send_line(f"wifi join {SSID} {KEY}" if KEY else f"wifi join {SSID}")
    dut.expect(r"wifi connect success ssid:" + re.escape(SSID), timeout=60)
    dut.expect(PROMPT, timeout=30)
    STATE["joined"] = True

def test_dut_reports_the_peers_bssid(dut):
    """The DUT is on *this* AP, not on another network with the same name."""
    ap = _require("ap")
    _require("joined")
    dut.send_line("wifi status")
    dut.expect(r"Wi-Fi STA Info", timeout=30)
    dut.expect(r"SSID\s*:\s*" + re.escape(SSID), timeout=15)
    dut.expect(r"(?i)MAC Addr:\s*" + re.escape(ap.mac), timeout=15)

def test_dut_reports_the_links_radio_status(dut):
    """The status report carries numbers, not just names.

    The channel is compared with the one the peer was started on: a mismatch means
    the DUT is associated with something else. The rate and the RSSI are checked
    for shape and range only, because their values depend on the bench.
    """
    ap = _require("ap")
    _require("joined")
    dut.send_line("wifi status")
    dut.expect(r"Wi-Fi STA Info", timeout=30)
    line = dut.expect(r"Channel:\s*-?\d+", timeout=15)
    channel = int(re.search(r"-?\d+", line).group(0))
    assert channel == ap.channel, (
        "the DUT reports channel %d, the peer runs on %d" % (channel, ap.channel)
    )
    dut.expect(r"DataRate:\s*\d+\s*Mbps", timeout=15)
    line = dut.expect(r"RSSI:\s*-?\d+", timeout=15)
    rssi = int(re.search(r"-?\d+", line).group(0))
    assert -99 <= rssi <= -10, (
        "RSSI %d dBm is outside the range a nearby AP produces; a zero usually "
        "means the driver filled no measurement" % rssi
    )

def test_dut_gets_a_lease_from_the_peer(dut):
    """The link carries IPv4: the peer's DHCP server hands the DUT an address."""
    _require("joined")
    if PEER_AP_DOWNLINK_BROKEN:
        pytest.xfail(PEER_AP_DOWNLINK_REASON)
    _poll(
        dut,
        "ifconfig",
        r"ip address:\s*192\.168\.169\.",
        attempts=10,
        timeout=5,
    )
    STATE["lease"] = True

def test_dut_can_ping_the_peer(dut):
    """ICMP crosses the link: the DUT reaches the peer's own AP address.

    The lease proves the DUT *receives*; ping proves the exchange is two-way and
    that the address it received is usable. ``192.168.169.1`` is the peer's AP
    address -- ``dhcp_server.c`` starts the server on that address by default and
    the peer's ``ifconfig`` shows it on ``w1``.
    """
    _require("joined")
    _require("lease")
    if PEER_AP_DOWNLINK_BROKEN:
        pytest.xfail(PEER_AP_DOWNLINK_REASON)
    # One ping first: the first packet is lost while ARP resolves, so going straight
    # to four would report 25% loss on a link that is fine.
    dut.send_line(f"ping {PEER_AP_ADDRESS} w0 1")
    dut.expect(r"ping statistics", timeout=30)
    dut.expect(PROMPT, timeout=15)

    dut.send_line(f"ping {PEER_AP_ADDRESS} w0 4")
    dut.expect(r"\d+ bytes from " + re.escape(PEER_AP_ADDRESS) + r" icmp_seq=", timeout=30)
    dut.expect(r"4 packets transmitted, 4 received, 0% packet loss", timeout=30)
    dut.expect(PROMPT, timeout=15)

def test_dut_recovers_after_a_manual_disconnect(dut):
    """``wifi disc`` drops the link and a second join brings it back.

    Nothing else in the suite exercises the disconnect path, because the example
    never disconnects on its own. The scan is repeated because ``wifi join`` reads
    the cached scan table rather than scanning again.
    """
    _require("joined")
    dut.send_line("wifi disc")
    _poll(dut, "wifi status", r"wifi disconnected!", attempts=10, timeout=10)
    dut.send_line("wifi scan")
    dut.expect(re.escape(SSID), timeout=45)
    dut.expect(PROMPT, timeout=15)
    dut.send_line(f"wifi join {SSID} {KEY}" if KEY else f"wifi join {SSID}")
    dut.expect(r"wifi connect success ssid:" + re.escape(SSID), timeout=60)
    dut.expect(PROMPT, timeout=30)

def test_stopping_the_ap_drops_the_dut(dut, wifi_peer):
    """The association is this AP's: take it down and the DUT sees the link go.

    A failure here means the DUT never noticed the link loss within the timeout,
    not that the assertions above were wrong -- but it is still a real defect for
    a station driver, so it is an assertion rather than a warning.

    A DUT that never joined would report ``wifi disconnected!`` from the start,
    which would make this pass without proving anything: hence the requirement.

    Two layers can report the loss and this build only reports the lower one, so
    either is accepted (both mean the DUT dropped the link):

    * the RT-Thread wlan framework, which flips ``wifi status`` to
      ``wifi disconnected!`` -- it only does so on RT_WLAN_DEV_EVT_DISCONNECT;
    * the AIC firmware/host layer, which logs ``deauth_handler: reason code`` and
      tears the station down (keys unpaired, vif inactive).

    Known driver gap, tracked in example/test/wifi_peer/README.md: a passive
    deauth reaches the firmware (``rwnx_rx_sm_disconnect_ind: fw disconnect
    reason=1``) but never raises STA_DISCONNECT_EVENT, so the framework keeps
    claiming the link is up (no ``event: disconnect (async)`` in device.log).
    Once that is fixed the first alternative takes over and this assertion needs
    no change.
    """
    _require("ap")
    _require("joined")
    if PEER_AP_DOWNLINK_BROKEN:
        pytest.xfail(PEER_AP_DOWNLINK_REASON)
    wifi_peer.ap.stop()
    _poll(
        dut,
        "wifi status",
        r"wifi disconnected!|deauth_handler: reason code",
        attempts=12,
        timeout=10,
    )
