# USB MSC OTA Example

源码路径: example/cherryusb/host/msc_ota

本示例演示在单 NOR Flash 平台上，通过 USB Host 读取 U 盘根目录的升级包（`/update.bin`）完成本地原地覆盖固件升级（OTA）的完整流程。

示例复用了以下 SiFli-SDK 功能与机制：
- **CherryUSB Host MSC + RT-Thread DFS (Elm FatFs)**：自动挂载 FAT32 / exFAT 格式 U 盘，并以标准 POSIX 文件接口读取升级包。
- **Bootloader DFU 触发机制**：应用层向 `DFU_DOWNLOAD_REGION` 首扇区写入 `dfu_install_info` 标志后复位，Bootloader 自动引导 `dfu`（`DFU_FLASH_CODE`）分区中的升级加载器。
- **硬件 CRC32（HAL CRC）与 NOR Flash 驱动（`drv_flash`）**：擦写前先整包校验升级包头、Cortex-M 中断向量表与完整载荷 CRC32，擦写后全量回读校验通过再清除触发标志。

基于此示例，开发者可以快速实现工业设备、音频终端、显示面板等产品的离线 U 盘维护升级。

## 用法

下面的小节仅提供本示例所需的关键信息。有关配置 SiFli-SDK 及编译、烧录工程的完整步骤，请参阅 [SiFli-SDK 快速入门](https://docs.sifli.com/projects/sdk/latest/sf32lb52x/quickstart/index.html)。

## 支持的开发板

此示例可在以下 NOR Flash 开发板上运行：
- SF32LB57X：
  - `sf32lb57-lcd_n16r8_dpi`
  - `sf32lb57-lcd_n16r16_dpi`
  - `sf32lb57-lcd_n16r16_qspi`
- SF32LB52X：
  - `sf32lb52-lcd_n16r8`
  - `sf32lb52-nano_n16r16`

*(其他 SF32LB52X / SF32LB57X NOR XIP 开发板需在分区表中定义 `HCPU_FLASH_CODE`、`DFU_FLASH_CODE`（建议 ≥ 384 KB）与 `DFU_DOWNLOAD_REGION`（最小 4 KB）。)*

### 硬件需求

- 一块上述支持的 SF32LB52X 或 SF32LB57X 开发板。
- 一根支持 OTG / Host 模式的 USB 线缆（需确保开发板 USB Host 接口能向 U 盘提供 5 V VBUS 供电）。
- 一个 **FAT32** 或 **exFAT** 格式（MBR 分区表）的 U 盘。

### 软件需求

- Python 2.7 或 Python 3.x（仅使用标准库，用于运行打包脚本 `tools/pack_udisk_ota.py`）。

### 配置项目

本示例分为两个子工程：
- **主应用（`app/`）**：打印固件版本号并提供 MSH 命令 `ota_usb` 进入升级模式。
- **升级加载器（`loader/`）**：运行在 `dfu` 分区，在 `loader/project/proj.conf` 中启用 CherryUSB Host MSC、FatFs（含 exFAT）及 ulog。

如需在主应用中修改版本号或开启“插盘自动检测 + 运行固件 CRC32 比对升级”，可在 `app/project` 目录下打开 menuconfig：

```bash
scons --board=<board_name> --menuconfig
```

在 `USB MSC OTA Example Configuration` 菜单中可配置：
- `EXAMPLE_APP_VERSION`：应用版本号字符串（默认 `"1.0.0"`），用于直观验证升级前后版本变化。
- `EXAMPLE_AUTO_DETECT_UDISK`：可选开关（默认关闭）。若需在主应用侧实现插盘自动升级，需先在主应用中启用 CherryUSB Host（`PKG_CHERRYUSB_HOST`、`PKG_CHERRYUSB_HOST_MUSB_SIFLI`、`PKG_CHERRYUSB_HOST_MSC`）和 FatFs（`RT_USING_DFS_ELMFAT`），再开启此项。

### 编译与烧录

1. **首次编译并烧录基础固件（含 Bootloader、主应用 `main`、升级加载器 `dfu` 与分区表 `ftab`）**

   进入 `app/project` 目录执行编译（`SConstruct` 会通过 `AddChildProj('dfu', ...)` 自动一并构建 `loader`，无需单独编译 `loader`）：

   ```bash
   cd app/project
   # 以 SF32LB57X 为例
   scons --board=sf32lb57-lcd_n16r8_dpi -j8
   # 或以 SF32LB52X 为例
   scons --board=sf32lb52-lcd_n16r8 -j8
   ```

   编译完成后进入对应的 `app/project/build_<board>_hcpu` 目录，运行 `uart_download.bat` 或 `download.bat` 将完整固件烧录到开发板。

2. **编译新版本固件并打包 `update.bin`**

   在 `app/project/proj.conf`（或 menuconfig）中将 `CONFIG_EXAMPLE_APP_VERSION` 修改为 `"1.0.1"` 后重新编译，然后使用打包脚本将新生成的 `main.bin` 打包为 `update.bin`：

   ```bash
   # SF32LB57X（ptab v2，输出在 build_<board>_hcpu/main.bin）
   python ../../tools/pack_udisk_ota.py -i build_sf32lb57-lcd_n16r8_dpi_hcpu/main.bin -v 1.0.1 -o update.bin

   # SF32LB52X（ptab v3，输出在 build_<board>_hcpu/output/main.bin）
   python ../../tools/pack_udisk_ota.py -i build_sf32lb52-lcd_n16r8_hcpu/output/main.bin -v 1.0.1 -o update.bin
   ```

   如需校验已生成的升级包，可执行：

   ```bash
   python ../../tools/pack_udisk_ota.py --verify update.bin
   ```

3. **拷贝到 U 盘并触发升级**

   将 `update.bin` 拷贝到 U 盘根目录（`/update.bin`），插入开发板 USB Host 接口。在串口控制台（波特率 1000000）输入 `ota_usb` 命令触发重启进入升级加载器。

## 示例输出

1. **基础固件启动（主应用 `1.0.0`）并执行 `ota_usb`**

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

2. **重启进入独立升级加载器并自动完成原地刷写**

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

3. **自动重启回到新版本主应用（`1.0.1`）**

```text
[I/msc_ota.app]   Firmware Version : 1.0.1
```

在加载器串口下还提供以下 MSH 调试命令：
- `udisk_ota_info`：查看分区地址、触发标志状态与 U 盘挂载状态。
- `udisk_ota_retry [path]`：手动重试升级（可选指定 U 盘内其他文件路径）。
- `udisk_ota_cancel [--force]`：清除触发标志并重启回主应用（若已开始擦写主应用分区，默认拒绝退出以防无法启动，需加 `--force` 强制退出）。

## 示例解析

### 目录结构

```text
msc_ota/
├── README.md
├── README_EN.md
├── common/
│   └── udisk_ota_common.h      # 共享升级包头、硬件 CRC32、向量表检查与触发标志操作
├── tools/
│   └── pack_udisk_ota.py       # 打包与校验工具（Python 2.7 / 3.x 标准库）
├── app/                        # 主应用工程
│   ├── src/
│   └── project/
└── loader/                     # USB U 盘原地升级加载器工程
    ├── src/
    └── project/
```

### 升级包格式

升级包由 64 字节小端包头与原始 `main.bin` 拼接而成：

| 偏移 | 长度 | 字段 | 说明 |
|---|---|---|---|
| `0x00` | 4 B | `magic` | 固定魔数 `0x4F554653`（`"SFUO"`） |
| `0x04` | 4 B | `hdr_version` | 包头版本，固定 `1` |
| `0x08` | 4 B | `hdr_size` | 包头字节长度，固定 `64` |
| `0x0C` | 4 B | `img_size` | 原始 `main.bin` 字节数 |
| `0x10` | 4 B | `img_crc32` | `main.bin` 的 IEEE 802.3 CRC32 |
| `0x14` | 4 B | `target_addr` | 目标烧录基址（`0` 表示自动适配板载 `HCPU_FLASH_CODE_START_ADDR`） |
| `0x18` | 32 B | `fw_version` | 可选 ASCII 版本字符串（末尾补 `\0`，可留空） |
| `0x38` | 4 B | `reserved` | 保留字段，固定 `0` |
| `0x3C` | 4 B | `hdr_crc32` | 前 60 字节包头的 IEEE 802.3 CRC32 |

### 掉电保护机制

1. **先校验、后擦写**：擦除 `HCPU_FLASH_CODE` 前先校验包头 CRC32、文件长度、Cortex-M 初始栈指针与复位向量范围以及完整载荷 CRC32。
2. **校验通过后再清标志**：擦写及回读校验期间，`DFU_DOWNLOAD_REGION` 首扇区中的 `dfu_install_info` 标志始终保持有效；若中途断电或拔盘，重新上电后仍会进入加载器重试。
3. **标志区占用**：升级包直接从 U 盘流式写入 `HCPU_FLASH_CODE`，仅使用 `DFU_DOWNLOAD_REGION` 首个 4 KB 扇区保存标志位，自定义分区表时该分区最小可设为 4 KB。

### 状态与进度回调接口

加载器提供弱符号回调 `udisk_ota_progress_hook()`（声明见 `common/udisk_ota_common.h`，默认空实现见 `loader/src/main.c`），用于上报各阶段状态与 0~100% 进度：

```c
void udisk_ota_progress_hook(udisk_ota_state_t state,
                             uint8_t percent,
                             uint32_t done_bytes,
                             uint32_t total_bytes,
                             int err_code);
```

- `UDISK_OTA_STATE_WAIT_UDISK`（`0%`）：等待插入 U 盘
- `UDISK_OTA_STATE_PREVERIFY`（`0% ~ 10%`）：升级包头、向量表与载荷 CRC32 预校验
- `UDISK_OTA_STATE_FLASHING`（`10% ~ 90%`）：按扇区原地擦写 `HCPU_FLASH_CODE`
- `UDISK_OTA_STATE_VERIFY_FLASH`（`90% ~ 99%`）：Flash 全量回读 CRC32 校验
- `UDISK_OTA_STATE_DONE`（`100%`）：校验通过、清标志并即将重启
- `UDISK_OTA_STATE_ERROR`：升级出错（错误码见 `err_code`）

可在 `loader/src/` 中重写 `udisk_ota_progress_hook()` 以对接屏幕进度条、LED 指示灯或串口协议上报。

## 异常诊断

- **串口提示 `udisk: /dev/sda mount failed`**：
  请检查 U 盘是否为 MBR 分区表下的 **FAT32** 或 **exFAT** 格式（本示例当前配置 `FF_LBA64=0` 未启用 GPT 分区表，且 FatFs 不支持 NTFS 文件系统）。
- **将 `app/` 与 `loader/` 集成到自定义工程时注意 `usb_config.h` 隔离**：
  请保持 `loader/src/usb_config.h` 独立存放在 `loader/src/` 下，不要放入主应用也会检索的公共头目录，避免覆盖主应用自身的 CherryUSB 配置。

如有任何技术疑问，请在 GitHub 上提出 [issue](https://github.com/OpenSiFli/SiFli-SDK/issues)。

## 参考文档

- [SiFli-SDK 快速入门](https://docs.sifli.com/projects/sdk/latest/sf32lb52x/quickstart/index.html)
- [SiFli-SDK 开发指南](https://docs.sifli.com/projects/sdk/latest/sf32lb52x/development/index.html)
- [USB MSC Host 示例](../msc_host/README.md)
