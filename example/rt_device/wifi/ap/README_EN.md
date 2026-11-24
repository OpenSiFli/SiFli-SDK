# Wi-Fi SoftAP Example

Source code path: example/rt_device/wifi/ap

## Overview

This example demonstrates starting a SoftAP hotspot through the standard AP path of the RT-Thread WLAN
framework. After boot, the board starts the AP automatically. A mobile phone or other client can scan for
the hotspot and connect directly; the client obtains an IP address via DHCP and can exchange data with the
TCP Echo server running on the board.

## Supported Boards

The Wi-Fi module, SDIO bus and power/wakeup pins are all decided by the board configuration, so
this example is module-agnostic. The following boards run it out of the box:

* sf32lb52-wlan Series (SWT6621)
* sf32lb56-wlan-core Series (SWT6621)
* sf32lb58-core_n16r32n1_swt6621 (SWT6621)
* sf32lb58-core_n16r32n1_aic8800mc (AIC8800MC)
* sf32lb58-core_n16r32n1_aic8800d40 (AIC8800D40)
* sf32lb55-lcd_n16r4n4 (AIC8800D40-N, u02 firmware)
* sf32lb57-lcd_n16r8 (AIC8800D40-N, u02c firmware)

## Code Execution Logic

**`main()` creates the `ap_auto` thread, which starts the SoftAP automatically after boot:**

* Calls `rt_wlan_set_mode(AP device name, RT_WLAN_AP)` to switch to the AP role:
    * Dual-device drivers (AIC8800D40 / AIC8800D40-N) register a dedicated AP device `wlan1`
      (`RT_WLAN_FLAG_AP_ONLY`).
    * Single-device drivers (AIC8800MC, SWT6621) register only `wlan0` and switch the role there.
    * The example picks the device by checking whether `wlan1` exists.
* After entering AP mode, a locally administered MAC is derived from the chip UID (efuse offset 0,
  128 bit): `02:00:00` plus the low 24 bits of an FNV-1a hash, written into the driver RAM and into
  the AP netif hwaddr. Every AIC module reports the same default MAC `88:00:33:77:69:22`; without the
  derivation it equals the STA board's MAC and the station cannot associate with that BSSID.
  > Note: the MAC must be set after `rt_wlan_set_mode()` — the device lock and the AP netif are
  > created inside that call.
* Calls `rt_wlan_start_ap(ssid, password)` to send the start request:
    * The framework waits for the `AP_START` event (10 s by default).
    * The AIC SoftAP path switches the chip mode and reloads the firmware first, so on a slow boot the
      event may arrive later; the example keeps polling `rt_wlan_ap_is_active()` for 15 s after an
      error instead of treating the late start as a failure.

**After the AP starts, the framework prepares the network stack automatically:**

* Creates netdev/netif in interface registration order (the AP is `w1` for dual-device drivers), brings
  the link up and configures the IP address.
* For the AP role the lwIP DHCP server is started (DHCPD is `select`ed by the driver/board config) so
  clients can obtain an IP address automatically. The board IP is determined by
  `CONFIG_DHCPD_SERVER_IP`, which is 192.168.88.1 in this example.

**Then the TCP Echo server thread is created:**

* Listens on port 8888, receives client data, and echoes it back.
* A mobile phone or other client can connect to the hotspot and test TCP communication.

**Stopping the SoftAP:**

* Use the MSH command `ap_stop` to stop the SoftAP. Internally it sends `CUSTOM_MSG_STOP_AP_REQ` and waits
  for the firmware's `STOP_AP_IND` (converted into the `AP_STOP` event) before returning.

## Usage

For detailed steps on compilation and downloading, please refer to the relevant introduction in
[Getting Started](/quickstart/get-started.md).

Taking sf32lb58-core_n16r32n1_aic8800mc as an example:

### Hardware Requirements

In addition to the development board, this example requires:

1. A supported development board (the Wi-Fi module is decided by the board config: AIC8800MC,
   AIC8800D40-N or SWT6621 all work)
2. A USB data cable capable of data transfer
3. A mobile phone with a network debugging tool installed (Network Kit is recommended on iOS, and a
   network debugging assistant on Android)

### Modifying SSID and Password

You can change the SSID and password in `main.c`:

```c
#define AP_SSID             "SiFli_AP"      /* SoftAP SSID */
#define AP_PASSWORD         "12345678"      /* SoftAP password (at least 8 chars), set to "" for an open network */
```

### Menuconfig Settings

The default configuration already contains the required switches. Board items live in
`customer/boards/<board>/Kconfig.board` (inside `if BOARD_USING_WIFI`); project items live in this
example's `proj.conf`.

1. **Wi-Fi master switch (project)**
    - Macro: `CONFIG_BOARD_USING_WIFI`
    - Purpose: the board selects module, SDIO and pins; single-device drivers (SWT6621/AIC8800MC)
      run the AP on `wlan0`, dual-device drivers (AIC8800D40-N) on `wlan1`

2. **Wi-Fi module (board)**
    - Path: Select board peripherals
    - Macro: `BSP_WIFI_SWT6621` / `AIC_WLAN_AIC8800D40N` + `CHIP_SELECT_AIC8800D40N` (u02) or
      `CHIP_SELECT_AIC8800D40N_U02C` (u02c) / `WIFI_USING_AIC8800MC`
    - Purpose: select the on-board module and its driver/firmware

3. **SDIO bus (board)**
    - Path: On-chip Peripherals → SDIO
    - Macro: `BSP_USING_SDIO` + `BSP_USING_SDMMC1` (52/56-wlan) or `BSP_USING_SDMMC2`
      (55/57-lcd, 58-core) + `SDIO*_CARD_MODE=2`
    - Purpose: select the SDIO controller and card mode (0=SDCARD / 1=EMMC / 2=SDIO)

4. **Power/wakeup/reset pins (board)**
    - Path: Select board peripherals (SWT) / Peripherals → Wi-Fi (AIC)
    - Macro: SWT `WIFI_POWER_PIN` etc.; AIC `AIC_WIRELESS_PWR_GPIO` / `AIC_WIRELESS_CHIP_EN_GPIO` /
      `AIC_DEV_AIC8800_WLAN0_RST_GPIO`
    - Purpose: module power and power-on sequence; `-1` means the pin is not connected

5. **DHCP server (project)**
    - Path: RTOS → RT-Thread Components → Network → light weight TCP/IP stack
    - Macro: `CONFIG_LWIP_USING_DHCPD` + `CONFIG_DHCPD_SERVER_IP="192.168.88.1"`
    - Purpose: lease IP addresses to clients joining the SoftAP (the board IP follows this setting)

6. **lwIP stack (project)**
    - Macro: `RT_USING_LWIP` / `RT_USING_LWIP212`
    - Purpose: network stack, pinned to lwIP 2.1.2

7. **RT-Thread Wi-Fi framework (project)**
    - Macro: `RT_USING_WIFI`
    - Purpose: provides `rt_wlan_set_mode/start_ap`

8. **wpa_supplicant (board, per module)**
    - Macro: `PKG_USING_WPA_SUPPLICANT`
    - Purpose: SWT6621 obtains Wi-Fi status through it; AIC modules use the driver's own WPA

9. **mbedTLS (project)**
    - Macro: `PKG_USING_MBEDTLS`
    - Purpose: SWT6621 boards select the wpa_supplicant package whose port needs mbedTLS headers

```bash
// Run under this example project (the default configuration builds as is)
sdk.py menuconfig --board=sf32lb58-core_n16r32n1_aic8800mc
```

### Build and Download

Follow these steps to build and download:

```bash
scons --board=sf32lb58-core_n16r32n1_aic8800mc -j8
build_sf32lb58-core_n16r32n1_aic8800mc_hcpu\uart_download.bat
```

(For other boards, replace the board name accordingly, for example `sf32lb57-lcd_n16r8`.)

## Test Procedure

* After power-on, the board starts the SoftAP automatically. Open Wi-Fi on your phone; you should see
  `SiFli_AP`. Connect to the hotspot `SiFli_AP` (password `12345678`).
* After connecting, check the Wi-Fi details on the phone to confirm that an IP address has been obtained
  (in the 192.168.88.x subnet).
* Use a network debugging tool as a TCP Client to connect to `IP: 192.168.88.1 port: 8888`. Send any data
  to receive an echo.
* Send `ap_stop` to stop the SoftAP, and the network debugging tool will show a disconnection.

## Sample Output

* **Boot and start the SoftAP as a TCP server**

```log
SoftAP example
 auto start softap : SiFli_AP, echo server port 8888
msh />[AP] auto starting softap on wlan0: ssid=SiFli_AP
[31m[32206] E/NO_TAG: aic8800mc wlan set mode: 0
[0m[31m[32228] E/NO_TAG: aic8800mc wlan set mode: 2
[0m[AP] UID: 2504a1b3..9f6c, hash24: 5d3a17, MAC: 02:00:00:5d:3a:17
>>> rwnx_send_fhcustmsg_start_ap_req()
[32m[32274] I/NO_TAG: softap starting, SSID: SiFli_AP
[0m
>>> rwnx_fhcustmsg_start_ap_ind()
ap_ind: AP started status=0
ip: 192.168.88.1,  gw: 192.168.88.1,  mk: 255.255.255.0
[32m[65494] I/WLAN.mgnt: start ap successs!
[0m[AP] softap is up, connect phone to "SiFli_AP", TCP client -> <host ip>:8888
[AP Echo] server listening on port 8888
[DHCP] dhcpd_start: w0
[DHCP] ip_start: [192.168.88.2]
[DHCP] ip_end: [192.168.88.254]
```

* **Phone connects to the SoftAP**

```log
>>> rwnx_fhcustmsg_assoc_ap_ind()
P2P/AP: STA joined, MAC=5A:0F:B4:9E:FC:A3
[32m[818496] I/WLAN.mgnt: sta associated mac:5a:0f:b4:9e:fc:a3
```

* **TCP data exchange between the phone and the board**

```log
[AP Echo] client connected: 192.168.88.10:61499
[AP Echo] recv(33): Are you ok?
I am fine, thank you!
```

* **Stop the SoftAP (command: ap_stop)**

```log
ap_stop
>>> rwnx_send_fhcustmsg_stop_ap_req()
>>> rwnx_fhcustmsg_disassoc_ap_ind()
P2P/AP: STA left, MAC=5A:0F:B4:9E:FC:A3
>>> rwnx_fhcustmsg_stop_ap_ind()
ap_ind: AP stopped
[AP] softap stopped
```

* **Phone-side configuration and the data to send**

![data_transmission](assets/data_transmission.png)

## Troubleshooting

If the expected output does not appear, check the following:

* Verify that Wi-Fi is powered on.
* Verify that the board `Kconfig.board` binds the right Wi-Fi module and SDIO controller
  (56X only has SDMMC1, never SDMMC2).
* Confirm `CONFIG_LWIP_USING_DHCPD=y` (selected by the driver/board config); otherwise the phone
  cannot obtain an IP address automatically after connecting.
* Confirm that the SSID and password used on the phone match the configuration in `main.c`.
* If the log shows `[AP] set mode AP failed: -5`, the AP device name was not found (a single-device
  driver only has `wlan0`).
* If `rt_wlan_start_ap()` fails or times out, the AIC SoftAP may simply be slow to start: poll
  `rt_wlan_ap_is_active()` for another 10~15 s. Also verify that the module firmware supports SoftAP
  (AIC8800MC: `customer/peripherals/wifi/aic8800mc/host_wb_aic8800mc.bin`; AIC8800D40-N: the u02/u02c
  firmware under `customer/peripherals/wifi/aic8800d40-n`).

## Reference

- [SiFli-SDK Getting Started](https://docs.sifli.com/projects/sdk/latest/sf32lb52x/quickstart/index.html)
- [RT-Thread Wi-Fi Framework](https://www.rt-thread.org/document/site/#/rt-thread-version/rt-thread-standard/programming-manual/device/wlan/wlan)
