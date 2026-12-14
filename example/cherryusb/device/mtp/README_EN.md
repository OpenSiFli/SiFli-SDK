# USB MTP Device Example (DFS + RAM filesystem)

Source code path: example/cherryusb/device/mtp

## Supported Platforms
+ sf32lb58-lcd_a128r32n1_qspi
+ sf32lb52-lcd_n16r8_hcpu

## Overview
This example demonstrates a CherryUSB MTP device implementation using RT-Thread DFS and POSIX APIs.
Storage is a 64 KiB static memory pool turned into an in-memory filesystem by `dfs_ramfs_create()`,
mounted on `/` with type name `ram` (`dfs_mount(RT_NULL, "/", "ram", 0, ramfs)`). No block device and no
`dfs_mkfs` are involved, and the content is lost on power-off, matching the original RAM disk semantics.

After connecting to a host PC, the device appears as `CherryUSB MTP DEMO`, and files can be browsed, copied, and deleted from the file manager.
By default, a sample file `cherryusb.txt` is created in the root directory.

## How to Use the Example

### Hardware Requirements
Before running this example, prepare the following:
+ A supported development board.
+ A USB cable with data transfer capability (a stable Type-C data cable is recommended).
+ A host that supports MTP (Windows/Linux/macOS).

### menuconfig Configuration
To change the options below, run this from the `project` directory:

```
sdk.py menuconfig --board=sf32lb58-lcd_a128r32n1_qspi
```

This example depends on the following key options:
+ `CONFIG_PKG_CHERRYUSB_DEVICE=y`
+ `CONFIG_PKG_CHERRYUSB_DEVICE_MTP=y`
+ `CONFIG_RT_USING_DFS_RAMFS=y` (automatically selects `RT_USING_MEMHEAP`)
+ `CONFIG_DFS_FILESYSTEM_TYPES_MAX=3` (devfs + elmfat + ram; the default 2 makes the ram registration fail)

To adjust object count, pathname length, thread stack size, and related options, refer to:
+ `src/usb_config.h`

### Build and Flash
Switch to the example `project` directory and run scons:

> scons --board=sf32lb58-lcd_a128r32n1_qspi -j8

Then switch to `project/build_xx` and run `uart_download.bat`. Select the serial port as prompted:

> .\uart_download.bat

For detailed build and flashing instructions, refer to [Quick Start](quick_start).

## Expected Result
The console should print:

```
cherry USB mtp device demo!
```

That line only means the example started; whether storage works still depends on
`cherryusb.txt` showing up on the host side.

After boot and USB connection, the expected behavior is:
+ The host detects an MTP device (product name: `CherryUSB MTP DEMO`).
+ The sample file `cherryusb.txt` is visible.
+ Basic operations on files in the root directory (browse, read/write, delete) work.

Two storage limits apply:

+ **One flat level of files.** Every `ramfs` entry is a plain file, so creating
  a folder -- including the `Pictures` / `Music` folders a host may create on
  its own -- fails; `usbd_mtp_mkdir()` / `usbd_mtp_rmdir()` log
  `mtp: folder ... the ram fs has no folder support`.
+ **A single file is limited by contiguous memory.** The 64 KiB is the whole
  pool: `dfs_ramfs_create()` takes the filesystem metadata out of it, and
  `dfs_ramfs_write()` needs the file data in one contiguous heap block, so a
  64 KiB file never fits; after repeated writes and deletes even a smaller file
  can fail. Use a few KiB for the first check.

## Troubleshooting
If the host cannot enumerate the device or file operations fail, check:
+ Turning `CONFIG_RT_USING_DFS_RAMFS` off breaks the **build**: that option also
  gates the `dfs_ramfs.h` include path and the implementation, while
  `mtp_simfs.c` includes the header unconditionally, so compilation fails before
  anything like `File system (ram) was not found` can appear.
+ If the serial log shows `[E/DFS] There is no space to register this file system (ram).`, then
  `CONFIG_DFS_FILESYSTEM_TYPES_MAX` is too small (devfs and elmfat already take 2), raise it to 3.
+ `mtp: mount ram fs failed` on the console means the `ram` type is registered
  but mounting `/` failed, usually because the mount point is taken or the mount
  table is full.
+ Whether the USB cable supports data transfer (charge-only cables will fail).
+ Whether MTP/DFS-related errors appear in board serial logs.

If you encounter issues, please submit an [issue](https://github.com/OpenSiFli/SiFli-SDK/issues) on GitHub.

## Reference Documentation
+ [SiFli-SDK Quick Start](https://docs.sifli.com/projects/sdk/latest/sf32lb52x/quickstart/index.html)
+ [SiFli-SDK Development Guide](https://docs.sifli.com/projects/sdk/latest/sf32lb52x/development/index.html)

## Changelog
| Version | Date    | Notes |
|:---|:---|:---|
| 0.0.1 | 06/2026 | Initial version with MTP (DFS + RAM Disk) example description |
| 0.0.2 | 12/2026 | Storage is a private 64 KiB memory pool with `ramfs` (type name `ram`) instead of a RAM block device and elm formatting; an application root volume is no longer reused, paths accept a single leaf name only, and a failed mount can be retried |
