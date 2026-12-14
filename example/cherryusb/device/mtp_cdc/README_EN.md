# USB Composite Device Example (MTP + CDC ACM)

Source code path: example/cherryusb/device/mtp_cdc

## Supported Boards
- SF32LB58-LCD_A128R32N1_QSPI

## Overview

This example exposes two functions on a single USB connection:

- **MTP** (Still Image class): browse, copy and delete files in an MTP-capable file manager.
- **CDC ACM** (virtual serial port): open the port and assert DTR to check the echo.

The MTP storage is a 64 KiB static memory pool turned into an in-memory filesystem by `dfs_ramfs_create()`,
mounted on `/` with type name `ram`. No block device and no `dfs_mkfs` are involved, and the content is lost
on power-off.

## Interface and endpoint layout

| Interface | Function | Endpoints |
|:--|:--|:--|
| 0 | CDC ACM control | `0x84` (interrupt, notify) |
| 1 | CDC ACM data | `0x05` OUT / `0x86` IN |
| 2 | MTP | `0x02` OUT / `0x81` IN / `0x83` interrupt |

Three interfaces and six endpoints in total. The device descriptor uses the `0xEF/0x02/0x01`
(Misc / Common / IAD) class triple to indicate that an Interface Association Descriptor groups the
two CDC ACM interfaces. The BOS advertises only the Microsoft OS 2.0 platform capability. Its
descriptor set provides the `MTP` compatible ID for interface 2 so Windows 8.1 and later can bind
the MTP driver.

## How to Use the Example

### Hardware Requirements
+ A supported development board.
+ A USB cable with data transfer capability.
+ A host supporting both MTP and a virtual COM port (Windows ships the MTP driver, Linux needs
  `libmtp` / `gvfs-mtp`).

### menuconfig Configuration
To change the options below, run this from the `project` directory:

```
sdk.py menuconfig --board=sf32lb58-lcd_a128r32n1_qspi
```

This example depends on the following options (already listed in `project/proj.conf`):

+ `CONFIG_PKG_USING_CHERRYUSB=y`
+ `CONFIG_PKG_CHERRYUSB_DEVICE=y`
+ `CONFIG_PKG_CHERRYUSB_DEVICE_MUSB_SIFLI=y`
+ `CONFIG_PKG_CHERRYUSB_DEVICE_MTP=y`
+ `CONFIG_PKG_CHERRYUSB_DEVICE_CDC_ACM=y`
+ `CONFIG_RT_USING_DFS_RAMFS=y`

### Build and Flash
Switch to the example `project` directory and run scons:

> scons --board=sf32lb58-lcd_a128r32n1_qspi -j8

After building, enter `project/build_sf32lb58-lcd_a128r32n1_qspi_hcpu`, run the script for your host,
and select the flashing port when prompted:

- Windows: `.\uart_download.bat`
- Linux: `./uart_download.sh`

See the [SF32LB58 build and flashing guide (Chinese)](https://docs.sifli.com/projects/sdk/latest/sf32lb58x/quickstart/build.html) for details.

## Expected Result

Before resetting the board, open its UART console (1000000 baud, 8N1 by default). These messages appear
on the board console, not on the USB CDC port:

```
USB MTP + CDC ACM composite demo!
USB configured: MTP + CDC ACM ready
```

The first line marks the start of initialization. The second means the host completed `SET_CONFIGURATION`.

- The USB product string is `SiFli MTP CDC DEMO`; the OS may display a driver-provided friendly name.
- An MTP-capable file manager should show `cherryusb.txt` at the storage root. MTP does not get a drive letter.
- Use a separate terminal to open the USB CDC port and assert DTR. On Windows, look for `COMx` in Device
  Manager; on Linux, look for the `/dev/ttyACM*` node created by `cdc_acm`. Compare the ports before and after
  reconnecting the USB data cable to distinguish CDC from the board UART. Check a short message first,
  then send 64 bytes at full speed and read the echo without sending anything else.

## Troubleshooting

- **The old device remains listed, or the CDC port cannot be configured.** After flashing or resetting the board,
  unplug and reconnect the USB data cable, then check enumeration again.
- **The board console reports a storage error.** If it reports `mtp: create ram fs failed`,
  `mtp: mount ram fs failed`, or `mtp: create demo file failed`, the composite device does not start.
  Check storage initialization on the board first.
- **The host cannot see `cherryusb.txt`.** Run `lsmatch / cherryusb.txt` on the board console and confirm that
  `/cherryusb.txt` is 25 bytes. If it is, check the host's MTP driver or client.
- **Writing a file fails.** Try a file that is a few KiB in size and copy it directly to the storage root.
  Check the size and filename limits in Notes.

For technical questions, open an [issue](https://github.com/OpenSiFli/SiFli-SDK/issues) on GitHub.

## Notes

1. **Full speed (FS) is the default test configuration.** High-speed operation and full-speed fallback
   are outside this example's validation scope.
2. **Do not enable the RT-Thread built-in usbdevice stack** (`RT_USING_USB_DEVICE` with CDC/MSC/vcom at the
   same time) — it competes with CherryUSB for the same MUSB controller. The CDC in this example comes from
   CherryUSB's `usbd_cdc_acm`.
3. The MTP storage is a 64 KiB pool (`MTP_SIMFS_POOL_SIZE`) and is lost on
   power-off; the usable capacity is smaller after filesystem metadata and heap
   overhead. A single file must also sit in one contiguous heap block, so a
   64 KiB file never fits, and after repeated writes and deletes even a smaller
   file can fail -- use a few KiB for the first check.
4. **Root-level files only.** Creating subdirectories is not supported, including `Pictures` or `Music`
   folders that some hosts try to create automatically. A filename as received by the device can be at
   most 63 bytes, not 63 characters.
5. Do not create, delete, or rename RAMFS files from the board console while browsing or transferring
   files over MTP.
6. Six endpoints are used (EP1/2/3/4/5/6). When adding more classes to the composite, keep the endpoint
   numbers from colliding.

## Reference Documentation
+ [CherryUSB project](https://github.com/cherry-embedded/CherryUSB)
+ [SiFli-SDK Quick Start for SF32LB58 (Chinese)](https://docs.sifli.com/projects/sdk/latest/sf32lb58x/quickstart/index.html)

## Changelog
| Version | Date    | Notes |
|:---|:---|:---|
| 0.0.1 | 12/2026 | Initial version: MTP + CDC ACM composite example (MTP backed by a 64 KiB RAM filesystem) |
