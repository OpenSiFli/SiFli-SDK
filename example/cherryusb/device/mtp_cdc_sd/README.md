# USB MTP + CDC ACM Micro SD Example

[English](README_EN.md)

源码路径：`example/cherryusb/device/mtp_cdc_sd`

本例程通过同一条 USB 数据线提供两个功能：MTP（媒体传输协议）让主机浏览和读取 Micro SD 卡上的文件，CDC ACM 提供支持回显的 USB 虚拟串口。板端通过 SDMMC2 将 `sd1` 设备以 RT-Thread DFS 的 `elm`（FatFs）文件系统挂载到 `/`，挂载成功后才启动 USB。例程不会自动格式化存储卡，也不会创建样本文件。

本例程可用来验证设备生成的日志、截图等文件如何通过 MTP 提供给主机，以及文件新增或大小变化后如何通知主机。

## 支持的开发板

- `SF32LB58-LCD_A128R32N1_QSPI`

## 例程的使用

### 硬件需求与连接

- 将已格式化为 FAT32 的 Micro SD 卡插入开发板卡槽，再给开发板上电或复位。建议使用测试卡，提前放入一个用于读回的 BMP 文件和一个空的 `MTPTEST` 目录。
- 用支持数据传输的 USB 线将开发板的 USB Device 接口连接到支持 MTP 和 CDC ACM 的主机，例如运行 Windows 11 的电脑。
- 连接板载 UART 控制台，用于烧录、查看日志和执行 RT-Thread Shell（MSH）命令。本板型默认控制台参数为 `1000000 baud, 8N1`。它和枚举后出现的 USB CDC 虚拟串口是两个不同的端口。

### 配置工程

先按 [SDK 编译与下载指南](../../../../docs/source/zh_CN/quickstart/build.md) 加载 SDK 环境。

默认配置见 [`project/proj.conf`](project/proj.conf)，已启用 SDMMC2、RT-Thread DFS 和 `elm`，文件系统扇区大小配置为 512 字节；同时启用 CherryUSB 的 SiFli MUSB、MTP 和 CDC ACM 设备功能。按默认配置构建，无需修改菜单选项。如需查看或修改配置，在例程的 `project` 目录执行：

```bash
sdk.py menuconfig --board=sf32lb58-lcd_a128r32n1_qspi
```

### 编译与烧录

在例程的 `project` 目录执行：

```bash
scons --board=sf32lb58-lcd_a128r32n1_qspi -j8
```

进入构建目录 `build_sf32lb58-lcd_a128r32n1_qspi_hcpu`，Windows 运行 `.\uart_download.bat`，Linux 运行 `./uart_download.sh`，按提示选择开发板的烧录串口。烧录后复位开发板，并连接 USB Device 接口。

## 例程的预期结果

板载 UART 控制台输出如下。第二行表示 Micro SD 挂载成功，第三行表示主机已完成 USB 配置。

```text
USB MTP + CDC ACM composite demo (elm on SD card)!
MTP SD: mounted sd1 at / with elm
USB configured: MTP + CDC ACM ready
```

### MTP 文件访问

在 Windows 资源管理器中打开 MTP 设备及其 `Micro SD (FatFs)` 存储。USB 产品字符串为 `SiFli MTP CDC SD DEMO`，系统也可能显示其他友好名称；MTP 存储不是带盘符的磁盘。浏览文件并将测试 BMP 复制到主机，检查文件可完整读回。也可以直接双击打开 BMP，随后确认目录仍能浏览、卡上没有生成副本。

### CDC ACM 回显

用串口工具打开新增的 USB CDC 虚拟串口，置位 DTR，关闭本地回显，再发送短文本。串口工具应收到设备返回的相同内容。若不确定端口，比较拔插 USB 数据线前后的端口列表，不要误选板载 UART。

### MTP 对象通知

先在主机打开 `MTPTEST` 父目录，等目录枚举完成且没有文件传输后，再用板载 UART 执行以下命令。示例使用尚不存在的 `SAMPLE.LOG`；重复测试请改用新的文件名。先执行前两条，确认文件只出现在 `MTPTEST` 内，大小为 5 字节；再执行后两条，用主机重新查询或读回原对象，预期大小为 12 字节、内容为 `first_second`。

```text
echo first /MTPTEST/SAMPLE.LOG
mtp_notify_cmd add /MTPTEST/SAMPLE.LOG
echo _second /MTPTEST/SAMPLE.LOG
mtp_notify_cmd update /MTPTEST/SAMPLE.LOG
```

通知成功时，板载 UART 输出：

```text
notify add [/MTPTEST/SAMPLE.LOG] ret=0
notify update [/MTPTEST/SAMPLE.LOG] ret=0
```

| 子命令 | 用途 |
| --- | --- |
| `add` | 将已创建的文件登记为 MTP 对象，发送 `ObjectAdded`。 |
| `update` | 通知已登记对象的元数据变化，例如文件追加后的大小变化。保留原句柄并发送 `ObjectInfoChanged`。 |
| `remove` | 通知主机移除该 MTP 对象，发送 `ObjectRemoved`。不会删除卡上的文件。 |
| `refresh` | 对照测试：先 `remove`，成功后等待约 50 ms，再 `add`。可检查重登记后父目录仍可访问；它不是资源管理器的 F5。 |

`mtp_notify_cmd` 不写入或删除卡上的文件。应先完成并关闭文件写入，再发送通知。`ret=0` 表示板端接口调用成功，不表示主机界面已刷新。验证时，以重新查询的对象信息、文件读回内容和目录归属为准，不要求 Windows 资源管理器自动刷新。

## 异常诊断

- **控制台提示 `sd1 not found` 或 `mount sd1 failed`：** 确认测试卡已插到位且为受支持的 FAT 文件系统，再复位。挂载失败时 MTP 和 USB CDC 均不会启动。
- **挂载成功但主机看不到设备：** 确认使用的是 USB Device 接口和支持数据传输的线缆，重新插拔并检查是否出现 `USB configured`。
- **`update` 返回非零：** 检查绝对路径和文件名是否正确、文件是否已关闭并已登记为 MTP 对象。对于新建文件先用 `add`；对已存在并已登记的文件追加后用 `update`。
- **`update` 成功但主机列表仍显示旧大小：** 重新进入目录或重新查询对象，这是主机列表与设备文件状态的两项不同检查。
- **CDC 没有回显：** 确认打开的是 USB CDC 端口而不是板载 UART，并检查 DTR 已置位。

## 参考与验证范围

- [`src/mtp_cdc.c`](src/mtp_cdc.c) 定义 USB 复合设备和 CDC 回显；[`src/mtp_elmfs.c`](src/mtp_elmfs.c) 实现 SD 卡挂载、MTP 文件操作及通知测试命令。
- [MTP 接口声明](../../../../external/cherryusb/class/mtp/usbd_mtp.h)。本板型的默认 GCC 链接规则将 MTP 的 3 MiB 对象表放入 PSRAM2，无需额外链接脚本。
- 已验证该板型的 GCC 构建、Windows 11 下的 MTP 文件读回、BMP 打开后无设备侧副本，以及 `add`、`update` 和 `refresh` 的通知和对象结果。CDC 回显是操作说明；Keil 构建、主机上传、USB 高速和并发操作未纳入本次验收。
