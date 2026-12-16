# USB MSC OTA Example

Source code path: example/cherryusb/host/msc_ota

This example demonstrates local, direct-overwrite firmware upgrades (OTA) from a USB flash drive (`/update.bin`) on single-NOR Flash platforms.

This example uses the following SiFli-SDK features:
- **CherryUSB Host MSC + RT-Thread DFS (Elm FatFs)**: Automatically mounts FAT32 or exFAT USB flash drives and reads the upgrade package through standard POSIX file APIs.
- **Bootloader DFU Trigger**: The user application writes a `dfu_install_info` flag to the first sector of `DFU_DOWNLOAD_REGION` and reboots; the bootloader then launches the loader in the `dfu` (`DFU_FLASH_CODE`) partition.
- **Hardware CRC-32 (`HAL_CRC`) and NOR Flash Driver (`drv_flash`)**: Validates the package header, Cortex-M vector table, and full payload CRC-32 before erasing Flash, then performs a full read-back CRC-32 check before clearing the trigger flag.

Developers can use this example as a starting point for offline USB maintenance upgrades on industrial controllers, audio devices, or display terminals.

## Usage

The sections below cover only the information specific to this example. For complete instructions on setting up SiFli-SDK and building and flashing projects, see [SiFli-SDK Getting Started](https://docs.sifli.com/projects/sdk/latest/sf32lb52x/quickstart/index.html).

## Supported Boards

This example runs on the following NOR Flash development boards:
- SF32LB57x:
  - `sf32lb57-lcd_n16r8_dpi`
  - `sf32lb57-lcd_n16r16_dpi`
  - `sf32lb57-lcd_n16r16_qspi`
- SF32LB52x:
  - `sf32lb52-lcd_n16r8`
  - `sf32lb52-nano_n16r16`

*(Other SF32LB52x / SF32LB57x NOR XIP boards require `HCPU_FLASH_CODE`, `DFU_FLASH_CODE` (>= 384 KB recommended), and `DFU_DOWNLOAD_REGION` (minimum 4 KB) in the board partition table.)*

### Hardware Required

- One of the supported SF32LB52x or SF32LB57x development boards listed above.
- A USB OTG / Host cable (verify that the board's USB Host port supplies 5 V VBUS power to the flash drive).
- A USB flash drive formatted as **FAT32** or **exFAT** with an MBR partition table.

### Software Required

- Python 2.7 or Python 3.x (standard library only) to run `tools/pack_udisk_ota.py`.

### Configure the Project

This example contains two subprojects:
- **User Application (`app/`)**: Prints the firmware version and provides the `ota_usb` MSH command to enter upgrade mode.
- **Loader (`loader/`)**: Runs from the `dfu` partition with CherryUSB Host MSC, Elm FatFs (with exFAT), and ulog enabled in `loader/project/proj.conf`.

To change the application version or enable optional plug-in auto-detection in the user application, run menuconfig from `app/project`:

```bash
scons --board=<board_name> --menuconfig
```

Under `USB MSC OTA Example Configuration`:
- `EXAMPLE_APP_VERSION`: Firmware version string (default `"1.0.0"`) printed at boot to verify upgrades.
- `EXAMPLE_AUTO_DETECT_UDISK`: Optional switch (default `n`). Enable CherryUSB Host (`PKG_CHERRYUSB_HOST`, `PKG_CHERRYUSB_HOST_MUSB_SIFLI`, `PKG_CHERRYUSB_HOST_MSC`) and FatFs (`RT_USING_DFS_ELMFAT`) in `app` first if you want the user application to scan `/update.bin` on plug-in, compare its CRC-32 against the running NOR Flash image, and trigger OTA automatically.

### Build and Flash

1. **Build and flash the initial firmware (bootloader, `main`, `dfu`, and `ftab`)**

   Switch to `app/project` and build. `SConstruct` automatically builds `loader` as the `dfu` child project via `AddChildProj('dfu', ...)`, so you do not need to build `loader` separately:

   ```bash
   cd app/project
   # Example for SF32LB57x
   scons --board=sf32lb57-lcd_n16r8_dpi -j8
   # Or example for SF32LB52x
   scons --board=sf32lb52-lcd_n16r8 -j8
   ```

   Switch to `app/project/build_<board>_hcpu` and run `uart_download.bat` or `download.bat` to flash all images to the board.

2. **Build a new firmware version and pack `update.bin`**

   Update `CONFIG_EXAMPLE_APP_VERSION` to `"1.0.1"` in `app/project/proj.conf` (or via menuconfig), rebuild, and pack the resulting `main.bin`:

   ```bash
   # SF32LB57x (ptab v2: output is build_<board>_hcpu/main.bin)
   python ../../tools/pack_udisk_ota.py -i build_sf32lb57-lcd_n16r8_dpi_hcpu/main.bin -v 1.0.1 -o update.bin

   # SF32LB52x (ptab v3: output is build_<board>_hcpu/output/main.bin)
   python ../../tools/pack_udisk_ota.py -i build_sf32lb52-lcd_n16r8_hcpu/output/main.bin -v 1.0.1 -o update.bin
   ```

   To verify the generated package on your host machine:

   ```bash
   python ../../tools/pack_udisk_ota.py --verify update.bin
   ```

3. **Copy to USB flash drive and trigger OTA**

   Copy `update.bin` to the root directory of the USB flash drive (`/update.bin`) and insert it into the board's USB Host port. In the serial console (1000000 baud), enter `ota_usb` to reboot into the loader.

## Example Output

1. **Initial boot (user application `1.0.0`) and triggering `ota_usb`**

```text
[I/msc_ota.app] ====================================================
[I/msc_ota.app]   USB MSC OTA Example - User Application
[I/msc_ota.app]   Firmware Version : 1.0.0
[I/msc_ota.app]   Built            : Dec 16 2026 10:00:00
[I/msc_ota.app] ====================================================
[I/msc_ota.app] HCPU_FLASH_CODE : 0x14020000 (size=0x00700000)
[I/msc_ota.app] DFU_FLASH_CODE  : 0x14760000 (size=0x00060000)
[I/msc_ota.app] OTA flag addr   : 0x147c0000
[I/msc_ota.app] Run MSH command 'ota_usb' to enter the USB OTA loader.
msh />ota_usb
[I/msc_ota.app] Setting OTA trigger flag at 0x147c0000...
[I/msc_ota.app] Trigger flag set. Rebooting into USB OTA loader...
```

2. **Rebooting into the standalone loader and overwriting `HCPU_FLASH_CODE`**

```text
[I/msc_ota.loader] ====================================================
[I/msc_ota.loader]   USB MSC OTA Example - Direct-Overwrite Loader
[I/msc_ota.loader] ====================================================
[I/msc_ota.loader] Target HCPU_FLASH_CODE : 0x14020000 (size=0x00700000)
[I/msc_ota.loader] Loader DFU_FLASH_CODE  : 0x14760000 (size=0x00060000)
[I/msc_ota.loader] Boot trigger flag addr : 0x147c0000 (set=1)
[I/msc_ota.loader] USB Host MSC initialized. Waiting for U-disk with '/update.bin'...
udisk: /dev/sda mount successfully
[I/msc_ota.loader] U-disk mounted: dev=/dev/sda mount=/
[I/msc_ota.loader] Opening upgrade package: /update.bin
[I/msc_ota.loader] Header OK: fw_ver='1.0.1' img_size=267492 img_crc=0x97592d7b
[I/msc_ota.loader] Vector table OK: SP=0x20000800 Reset=0x1402b329
[I/msc_ota.loader] Pre-verify PASSED (CRC32=0x97592d7b)
[I/msc_ota.loader] Flashing 267492 bytes -> 0x14020000 (erase_unit=4096)...
[I/msc_ota.loader] Progress: 0% (4096 / 267492 bytes)
...
[I/msc_ota.loader] Progress: 100% (267492 / 267492 bytes)
[I/msc_ota.loader] Flash read-back verify PASSED (CRC32=0x97592d7b)
[I/msc_ota.loader] Upgrade succeeded (fw_ver='1.0.1'). Rebooting to user application...
```

3. **Automatic reboot into the upgraded user application (`1.0.1`)**

```text
[I/msc_ota.app]   Firmware Version : 1.0.1
```

Additional MSH commands available in the loader console:
- `udisk_ota_info`: Print Flash layout, trigger flag state, and USB mount status.
- `udisk_ota_retry [path]`: Retry the upgrade (optionally from a custom path on the USB flash drive).
- `udisk_ota_cancel [--force]`: Clear the trigger flag and reboot back to the user application (refuses if `HCPU_FLASH_CODE` was already erased unless `--force` is specified).

## Example Breakdown

### Directory Layout

```text
msc_ota/
├── README.md
├── README_EN.md
├── common/
│   └── udisk_ota_common.h      # Shared header format, hardware CRC-32, vector check, and trigger flag helpers
├── tools/
│   └── pack_udisk_ota.py       # Packaging and verification script (Python 2.7 / 3.x stdlib)
├── app/                        # User application project
│   ├── src/
│   └── project/
└── loader/                     # USB flash drive OTA loader project
    ├── src/
    └── project/
```

### Package Format

An upgrade package consists of a 64-byte little-endian header followed by raw `main.bin`:

| Offset | Size | Field | Description |
|---|---|---|---|
| `0x00` | 4 B | `magic` | Fixed magic `0x4F554653` (`"SFUO"`) |
| `0x04` | 4 B | `hdr_version` | Header version, fixed to `1` |
| `0x08` | 4 B | `hdr_size` | Header size in bytes, fixed to `64` |
| `0x0C` | 4 B | `img_size` | Raw `main.bin` payload size in bytes |
| `0x10` | 4 B | `img_crc32` | IEEE 802.3 CRC-32 of the raw payload |
| `0x14` | 4 B | `target_addr` | Expected Flash base address (`0` accepts the board's `HCPU_FLASH_CODE_START_ADDR`) |
| `0x18` | 32 B | `fw_version` | Optional null-padded ASCII version string |
| `0x38` | 4 B | `reserved` | Reserved, fixed to `0` |
| `0x3C` | 4 B | `hdr_crc32` | IEEE 802.3 CRC-32 of header bytes `[0..59]` |

### Power-Loss Safety

1. **Verify before erase**: Before erasing `HCPU_FLASH_CODE`, the loader checks the header CRC-32, file length, Cortex-M initial SP and `Reset_Handler` range, and full payload CRC-32.
2. **Deferred flag clearing**: The `dfu_install_info` flag in the first sector of `DFU_DOWNLOAD_REGION` remains active throughout erasing, programming, and read-back verification. If power is lost or the drive is unplugged mid-update, the board re-enters the loader on the next boot to retry.
3. **Minimal flag storage**: Firmware data is streamed directly from the USB flash drive into `HCPU_FLASH_CODE`. Only the first 4 KB sector of `DFU_DOWNLOAD_REGION` is used for the boot flag; custom partition tables may size it down to 4 KB.

### Status and Progress Callback

The loader provides a weak callback `udisk_ota_progress_hook()` (declared in `common/udisk_ota_common.h`, default no-op in `loader/src/main.c`) to report OTA stages and 0–100% progress:

```c
void udisk_ota_progress_hook(udisk_ota_state_t state,
                             uint8_t percent,
                             uint32_t done_bytes,
                             uint32_t total_bytes,
                             int err_code);
```

- `UDISK_OTA_STATE_WAIT_UDISK` (`0%`): Waiting for USB flash drive mount
- `UDISK_OTA_STATE_PREVERIFY` (`0%–10%`): Pre-verifying package header, vectors, and payload CRC-32
- `UDISK_OTA_STATE_FLASHING` (`10%–90%`): Erasing and overwriting `HCPU_FLASH_CODE` sector by sector
- `UDISK_OTA_STATE_VERIFY_FLASH` (`90%–99%`): Reading back NOR Flash for CRC-32 verification
- `UDISK_OTA_STATE_DONE` (`100%`): Verification passed, flag cleared, ready to reboot
- `UDISK_OTA_STATE_ERROR`: Upgrade failed (inspect `err_code`)

Override `udisk_ota_progress_hook()` in `loader/src/` to drive a display progress bar, LED indicator, or status protocol.

## Troubleshooting

- **Console prints `udisk: /dev/sda mount failed`**:
  Confirm that the USB flash drive uses an MBR partition table with **FAT32** or **exFAT** (this example's default `FF_LBA64=0` configuration does not enable GPT partition tables, and FatFs does not support NTFS).
- **Keeping `usb_config.h` isolated when integrating into a custom project**:
  Keep `loader/src/usb_config.h` local to `loader/src/` rather than placing it in a shared include directory searched by the user application, so it cannot shadow the application's own `usb_config.h`.

For any technical queries, please open an [issue](https://github.com/OpenSiFli/SiFli-SDK/issues) on GitHub.

## Reference

- [SiFli-SDK Getting Started](https://docs.sifli.com/projects/sdk/latest/sf32lb52x/quickstart/index.html)
- [SiFli-SDK Development Guide](https://docs.sifli.com/projects/sdk/latest/sf32lb52x/development/index.html)
- [USB MSC Host Example](../msc_host/README_EN.md)
