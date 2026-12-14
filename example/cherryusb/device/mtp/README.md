# USB MTP 设备示例（DFS + 内存文件系统）

源码路径：example/cherryusb/device/mtp

## 支持的平台
+ sf32lb58-lcd_a128r32n1_qspi
+ sf32lb52-lcd_n16r8_hcpu

## 概述
本例程演示基于 CherryUSB 的 MTP 设备功能，文件系统侧使用 RT-Thread DFS 与 POSIX API。

存储侧使用 64 KiB 静态内存池，通过 `dfs_ramfs_create()` 建立内存文件系统，再以类型名 `ram`
挂载到根目录 `/`（`dfs_mount(RT_NULL, "/", "ram", 0, ramfs)`）。不需要块设备、不需要 `dfs_mkfs`，
掉电后内容全部丢失，与“RAM DISK”语义一致。

连接到 PC 后，设备会以 `CherryUSB MTP DEMO` 的形式出现，可通过文件管理器进行浏览、拷贝、删除等操作。
默认会在根目录创建示例文件 `cherryusb.txt`。

## 例程的使用

### 硬件需求
运行该例程前，需要准备：
+ 一块本例程支持的开发板。
+ 带数据传输功能的 USB 线（建议使用可稳定传输数据的 Type-C 线）。
+ 一台支持 MTP 的主机（Windows/Linux/macOS）。

### menuconfig配置
如需调整下列配置，在 `project` 目录执行：

```
sdk.py menuconfig --board=sf32lb58-lcd_a128r32n1_qspi
```

本例程依赖以下关键配置：
+ `CONFIG_PKG_CHERRYUSB_DEVICE=y`
+ `CONFIG_PKG_CHERRYUSB_DEVICE_MTP=y`
+ `CONFIG_RT_USING_DFS_RAMFS=y`（自动 select `RT_USING_MEMHEAP`）
+ `CONFIG_DFS_FILESYSTEM_TYPES_MAX=3`（devfs + elmfat + ram，默认 2 会导致 ram 注册失败）

如需调整对象数量、路径长度、线程栈等参数，可参考：
+ `src/usb_config.h`

### 编译和烧录
切换到例程 `project` 目录，运行 scons 命令执行编译：

> scons --board=sf32lb58-lcd_a128r32n1_qspi -j8

切换到例程 `project/build_xx` 目录，运行 `uart_download.bat`，按提示选择串口进行下载：

> .\uart_download.bat

关于编译、下载的详细步骤，请参考[快速上手](quick_start)的相关介绍。

## 例程的预期结果
串口应打印启动日志：

```
cherry USB mtp device demo!
```

这一行只表示示例已经开始初始化，存储是否可用仍以主机侧能否看到 `cherryusb.txt` 为准。

例程启动并连接主机后，预期现象如下：
+ 主机识别到一个 MTP 设备（产品名为 `CherryUSB MTP DEMO`）。
+ 打开设备后可看到示例文件 `cherryusb.txt`。
+ 可对根目录下的文件执行浏览、读写、删除等基础操作。

存储侧有两条限制：

+ **只支持单层文件**。`ramfs` 的每个条目就是一个普通文件，建目录（含主机侧自动创建
  `Pictures` / `Music` 等）会失败，`usbd_mtp_mkdir()` / `usbd_mtp_rmdir()` 打印
  `mtp: folder ... the ram fs has no folder support`。
+ **单个文件受连续内存限制**。64 KiB 是整块内存池，`dfs_ramfs_create()` 先扣除文件系统元数据，
  `dfs_ramfs_write()` 还要求文件数据落在一个连续的堆块里，因此一个 64 KiB 的文件写不进去；
  反复增删后，即使小于主机显示剩余空间的文件也可能失败。首次验证建议用几 KiB 的文件。

## 异常诊断
若主机侧无法正常枚举或文件操作失败，可优先检查：
+ 关闭 `CONFIG_RT_USING_DFS_RAMFS` 会直接**构建失败**：该选项同时控制 `dfs_ramfs.h` 的头文件路径
  与实现是否参与编译，而 `mtp_simfs.c` 无条件包含它，编译阶段就会报找不到头文件，
  不会运行到 `File system (ram) was not found`。
+ 若串口出现 `[E/DFS] There is no space to register this file system (ram).`，说明
  `CONFIG_DFS_FILESYSTEM_TYPES_MAX` 太小（devfs、elmfat 已占满 2 个），需改为 3。
+ 串口出现 `mtp: mount ram fs failed`，说明 `ram` 类型已注册但挂载 `/` 失败，
  通常是挂载点已被占用或挂载表已满。
+ USB 数据线是否支持数据传输（仅充电线会导致设备不可见）。
+ 板端串口日志中是否出现 MTP/DFS 相关报错。

如有问题，请在 GitHub 上提交 [issue](https://github.com/OpenSiFli/SiFli-SDK/issues)。

## 参考文档
+ [SiFli-SDK 快速入门](https://docs.sifli.com/projects/sdk/latest/sf32lb52x/quickstart/index.html)
+ [SiFli-SDK 开发指南](https://docs.sifli.com/projects/sdk/latest/sf32lb52x/development/index.html)

## 更新记录
|版本 |日期   |发布说明 |
|:---|:---|:---|
|0.0.1 |06/2026 |初始版本，补充 MTP(DFS+RAM Disk) 例程说明 |
|0.0.2 |12/2026 |存储改为专用 64 KiB 内存池 + `ramfs`（类型名 `ram`），去掉 RAM 块设备与 elm 格式化；不复用应用根卷，路径只接受单层文件名，挂载失败可重试 |
