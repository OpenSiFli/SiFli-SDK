# USB 复合设备示例（MTP + CDC ACM）

源码路径：example/cherryusb/device/mtp_cdc

## 支持的开发板
- SF32LB58-LCD_A128R32N1_QSPI

## 概述

本例程在同一个 USB 连接上同时提供两个功能：

- **MTP**（Still Image 类）：主机的 MTP 文件管理器可浏览、拷贝、删除文件。
- **CDC ACM**（虚拟串口）：主机置位 DTR 后，可用串口工具验证回显。

MTP 的存储侧使用 64 KiB 静态内存池，通过 `dfs_ramfs_create()` 建立内存文件系统，以类型名 `ram`
挂载到 `/`。不需要块设备、不需要 `dfs_mkfs`，掉电后内容全部丢失。

## 接口与端点分配

| 接口号 | 功能 | 端点 |
|:--|:--|:--|
| 0 | CDC ACM 控制 | `0x84` (interrupt, notify) |
| 1 | CDC ACM 数据 | `0x05` OUT / `0x86` IN |
| 2 | MTP | `0x02` OUT / `0x81` IN / `0x83` interrupt |

共 3 个接口、6 个端点。设备描述符使用 `0xEF/0x02/0x01`（Misc / Common / IAD），
表示本配置使用接口关联描述符（IAD）将两个 CDC ACM 接口归为一组。BOS 仅声明 Microsoft OS 2.0
平台能力；描述符集为接口 2 提供 `MTP` 兼容 ID，用于 Windows 8.1 及以上版本绑定 MTP 驱动。

## 例程的使用

### 硬件需求
+ 一块本例程支持的开发板。
+ 带数据传输功能的 USB 线。
+ 一台支持 MTP 与虚拟串口的主机（Windows 自带 MTP 驱动，Linux 需 `libmtp` / `gvfs-mtp`）。

### menuconfig配置
如需调整下列配置，在 `project` 目录执行：

```
sdk.py menuconfig --board=sf32lb58-lcd_a128r32n1_qspi
```

本例程依赖以下关键配置（`project/proj.conf` 已包含）：

+ `CONFIG_PKG_USING_CHERRYUSB=y`
+ `CONFIG_PKG_CHERRYUSB_DEVICE=y`
+ `CONFIG_PKG_CHERRYUSB_DEVICE_MUSB_SIFLI=y`
+ `CONFIG_PKG_CHERRYUSB_DEVICE_MTP=y`
+ `CONFIG_PKG_CHERRYUSB_DEVICE_CDC_ACM=y`
+ `CONFIG_RT_USING_DFS_RAMFS=y`

### 编译和烧录
切换到例程 `project` 目录，运行 scons 命令执行编译：

> scons --board=sf32lb58-lcd_a128r32n1_qspi -j8

构建后进入 `project/build_sf32lb58-lcd_a128r32n1_qspi_hcpu`，运行对应脚本，按提示选择烧录串口：

- Windows：`.\uart_download.bat`
- Linux：`./uart_download.sh`

更多细节见 [SF32LB58 SDK 编译下载指南](https://docs.sifli.com/projects/sdk/latest/sf32lb58x/quickstart/build.html)。

## 例程的预期结果

复位前打开板载 UART 控制台（默认 1000000 baud，8N1）。以下日志由板载控制台输出，不经过 USB CDC 串口：

```
USB MTP + CDC ACM composite demo!
USB configured: MTP + CDC ACM ready
```

第一行表示示例开始初始化，第二行表示主机已完成 `SET_CONFIGURATION`。

- 复合设备的 USB 产品字符串是 `SiFli MTP CDC DEMO`；系统界面可能显示驱动提供的友好名称。
- 在支持 MTP 的文件管理器中，存储根目录应显示 `cherryusb.txt`，不会分配盘符。
- 另用串口工具打开 USB CDC 端口并置位 DTR。Windows 上在设备管理器中找 `COMx`；Linux 上找 `cdc_acm` 驱动创建的 `/dev/ttyACM*`。可通过拔插 USB 数据线时新增的端口确认，避免误选板载 UART。先验证短消息，再验证全速下单次发送 64 字节后能直接读回，无需再次发送。

## 异常诊断

- **仍显示旧设备，或 CDC 串口无法设置参数。** 烧录或复位后，重新拔插开发板的 USB 数据线，再检查枚举。
- **板载控制台报告存储错误。** 若报 `mtp: create ram fs failed`、`mtp: mount ram fs failed` 或 `mtp: create demo file failed`，复合设备不会启动。请先排查板端存储初始化。
- **主机看不到 `cherryusb.txt`。** 在板载控制台执行 `lsmatch / cherryusb.txt`，确认 `/cherryusb.txt` 为 25 字节；文件正常时，再排查主机的 MTP 驱动或客户端。
- **写入文件失败。** 先尝试将几 KiB 的文件直接复制到存储根目录，并检查下方“注意事项”中的容量和文件名限制。

如有技术疑问，请在 GitHub 上提交 [issue](https://github.com/OpenSiFli/SiFli-SDK/issues)。

## 注意事项

1. **本例程默认且仅按全速（FS）验证**。高速直连和全速回退不在本例程的验证范围内。
2. **不要同时启用 RT-Thread 自带的 usbdevice 栈**（`RT_USING_USB_DEVICE` 下的 CDC/MSC/vcom 等），
   那套栈与 CherryUSB 会争用同一个 MUSB 控制器。本功能里的 CDC 由 CherryUSB 的 `usbd_cdc_acm` 提供。
3. MTP 存储为 64 KiB 内存池（`MTP_SIMFS_POOL_SIZE`），掉电即丢；容量需扣除文件系统元数据与内存堆开销。
   单个文件还要求数据落在一个连续的堆块里，因此一个 64 KiB 的文件写不进去；反复增删后，
   即使小于主机显示剩余空间的文件也可能失败，首次验证建议用几 KiB 的文件。
4. **仅支持根目录下的文件，不支持创建子目录**（包括主机尝试自动创建的 `Pictures` / `Music`）。
   文件名最多 63 字节，按设备端实际收到的文件名计算，不是 63 个字符。
5. 通过 MTP 浏览或传输文件时，不要同时从板载控制台创建、删除或重命名 RAMFS 文件。
6. 端点占用固定为 6 个（EP1/2/3/4/5/6），再往复合里加 class 时注意端点号不能冲突。

## 参考文档
+ [CherryUSB 项目主页](https://github.com/cherry-embedded/CherryUSB)
+ [SiFli-SDK 快速入门（SF32LB58）](https://docs.sifli.com/projects/sdk/latest/sf32lb58x/quickstart/index.html)

## 更新记录
|版本 |日期   |发布说明 |
|:---|:---|:---|
|0.0.1 |12/2026 |初始版本，MTP + CDC ACM 复合设备示例（MTP 使用 64 KiB 内存文件系统） |
