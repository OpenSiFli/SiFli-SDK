# USB MTP + CDC ACM Micro SD Example

[简体中文](README.md)

Source code path: `example/cherryusb/device/mtp_cdc_sd`

This example provides two functions over a single USB connection. MTP (Media Transfer Protocol) lets the host browse and read files on a Micro SD card, while CDC ACM provides a USB virtual serial port with echo. The board uses SDMMC2 to access the card as `sd1` and mounts it at `/` through RT-Thread DFS using `elm` (FatFs). USB starts only after the mount succeeds. The example does not format the card or create sample files.

Use this example to verify how a host can access device-generated files, such as logs and screenshots, and how the device notifies the host when a file is added or changes size.

## Supported Boards

- `SF32LB58-LCD_A128R32N1_QSPI`

## Usage

### Hardware and Connections

- Insert a FAT32-formatted Micro SD card before powering on or resetting the board. Use a test card and prepare a BMP file to read back and an empty `MTPTEST` directory.
- Connect the board's USB Device port to a host that supports MTP and CDC ACM, such as a Windows 11 PC, using a USB data cable.
- Connect the board UART console for flashing, logs, and RT-Thread shell (MSH) commands. The default console settings on this board are `1000000 baud, 8N1`. This is separate from the USB CDC virtual serial port that appears after enumeration.

### Configure the Project

First set up the SDK environment as described in the [SDK build and download guide](../../../../docs/source/en/quickstart/build.md).

The defaults in [`project/proj.conf`](project/proj.conf) enable SDMMC2, RT-Thread DFS, and `elm` with a 512-byte sector size, as well as the CherryUSB SiFli MUSB, MTP, and CDC ACM device functions. No menu changes are required for the default build. To inspect or adjust the settings, run the following from the example's `project` directory:

```bash
sdk.py menuconfig --board=sf32lb58-lcd_a128r32n1_qspi
```

### Build and Flash

From the example's `project` directory, run:

```bash
scons --board=sf32lb58-lcd_a128r32n1_qspi -j8
```

Open the `build_sf32lb58-lcd_a128r32n1_qspi_hcpu` build directory and run `.\uart_download.bat` on Windows or `./uart_download.sh` on Linux. Select the board's flashing port when prompted. After flashing, reset the board and connect its USB Device port.

## Example Output

The board UART console shows the following messages. The second line confirms that the Micro SD card is mounted. The third confirms that the host has configured the USB device.

```text
USB MTP + CDC ACM composite demo (elm on SD card)!
MTP SD: mounted sd1 at / with elm
USB configured: MTP + CDC ACM ready
```

### MTP File Access

In Windows File Explorer, open the MTP device and its `Micro SD (FatFs)` storage. The USB product string is `SiFli MTP CDC SD DEMO`, although the host may display a different friendly name. MTP storage does not receive a drive letter. Browse the files and copy the test BMP to the host to check that it can be read in full. You can also double-click the BMP, then confirm that the directory is still accessible and that no duplicate was created on the card.

### CDC ACM Echo

Open the new USB CDC virtual serial port in a terminal, assert DTR, turn off local echo, and send a short string. The terminal should receive the same string from the device. To identify the port, compare the port list before and after reconnecting the USB data cable. Do not select the board UART.

### MTP Object Notifications

First open the `MTPTEST` parent directory on the host. Wait for enumeration to finish and for any file transfers to stop, then run the commands below on the board UART. `SAMPLE.LOG` must not already exist; use a new name when repeating the test. Run the first two commands and confirm that the file appears only in `MTPTEST` and is 5 bytes long. Then run the last two commands and query or read back the original object from the host. The expected size is 12 bytes and the expected contents are `first_second`.

```text
echo first /MTPTEST/SAMPLE.LOG
mtp_notify_cmd add /MTPTEST/SAMPLE.LOG
echo _second /MTPTEST/SAMPLE.LOG
mtp_notify_cmd update /MTPTEST/SAMPLE.LOG
```

On success, the board UART prints:

```text
notify add [/MTPTEST/SAMPLE.LOG] ret=0
notify update [/MTPTEST/SAMPLE.LOG] ret=0
```

| Subcommand | Purpose |
| --- | --- |
| `add` | Registers an existing file as an MTP object and sends `ObjectAdded`. |
| `update` | Reports a metadata change to a registered object, such as a size change after an append. It retains the object handle and sends `ObjectInfoChanged`. |
| `remove` | Tells the host that an MTP object was removed and sends `ObjectRemoved`. It does not delete the file from the card. |
| `refresh` | For comparison, runs `remove` and, if that succeeds, waits about 50 ms before running `add`. Use it to check that the parent directory remains accessible after re-registration. It is not File Explorer's F5 command. |

`mtp_notify_cmd` neither writes nor deletes files on the card. Finish writing and close the file before sending a notification. `ret=0` means the device-side API succeeded; it does not mean the host has redrawn its file list. Verify by querying the object again, reading its contents, and checking its parent directory. Automatic refresh in Windows File Explorer is not required.

## Troubleshooting

- **The console reports `sd1 not found` or `mount sd1 failed`:** Check that the card is seated properly and has a supported FAT file system, then reset the board. Neither MTP nor USB CDC starts if the mount fails.
- **The card mounts but the device does not appear on the host:** Check the USB Device port and the data cable, reconnect the cable, and look for `USB configured` in the console.
- **`update` returns a nonzero value:** Check the absolute path and filename. Make sure the file is closed and registered as an MTP object. Use `add` for a newly created file and `update` after appending to a registered file.
- **`update` succeeds but the host still shows the old size:** Reopen the directory or query the object again. The displayed list and the device file state are separate checks.
- **CDC does not echo:** Check that the terminal uses the USB CDC port, not the board UART, and that DTR is asserted.

## Reference and Validation Scope

- [`src/mtp_cdc.c`](src/mtp_cdc.c) defines the USB composite device and CDC echo. [`src/mtp_elmfs.c`](src/mtp_elmfs.c) implements SD mounting, MTP file operations, and the notification commands.
- [MTP interface declarations](../../../../external/cherryusb/class/mtp/usbd_mtp.h). On this board, the default GCC linker rules place the 3 MiB MTP object table in PSRAM2. No extra linker script is required.
- Validation covered the GCC build on this target, MTP file readback on Windows 11, opening a BMP without a device-side duplicate, and notification and object checks for `add`, `update`, and `refresh`. The CDC echo steps are usage instructions. Keil builds, uploads from the host, USB high-speed operation, and concurrent operations were outside this validation scope.
