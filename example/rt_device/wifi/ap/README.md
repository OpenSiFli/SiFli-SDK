# Wi-Fi SoftAP示例

源码路径：example/rt_device/wifi/ap

## 概述

本示例演示了使用 RT-Thread WLAN 框架的标准 AP 路径启动 SoftAP 热点。开机后板端自动起 AP，
手机等客户端扫描到热点后直接连接，客户端可通过 DHCP 自动获取 IP，并与板端的 TCP Echo 服务器
进行数据收发。

## 支持的开发板

Wi-Fi 模块、SDIO 总线与上电/唤醒引脚都由板级配置决定，本示例不区分具体模块。以下开发板可直接运行：

* sf32lb52-wlan系列（SWT6621，单 wlan 设备）
* sf32lb56-wlan系列（SWT6621，单 wlan 设备）
* sf32lb58-core_n16r32n1_swt6621（SWT6621）
* sf32lb58-core_n16r32n1_aic8800mc（AIC8800MC）
* sf32lb58-core_n16r32n1_aic8800d40（AIC8800D40）
* sf32lb55-lcd_n16r4n4（AIC8800D40-N，u02 固件）
* sf32lb57-lcd_n16r8（AIC8800D40-N，u02c 固件）

## 代码执行逻辑

**`main()` 创建 `ap_auto` 线程，由该线程在开机后自动启动 SoftAP：**

* 调用 `rt_wlan_set_mode(AP 设备名, RT_WLAN_AP)` 切换 AP 角色：
    * 双设备驱动（AIC8800D40 / AIC8800D40-N）注册了专用 AP 设备 `wlan1`（`RT_WLAN_FLAG_AP_ONLY`）；
    * 单设备驱动（AIC8800MC、SWT6621）只注册 `wlan0`，AP 角色在同一设备上切换；
    * 例程按“wlan1 是否存在”自动选择设备名。
* 进入 AP 模式后，从芯片 UID（efuse offset 0，128 bit）派生一个本地管理 MAC：
  `02:00:00` + UID 的 FNV-1a 24 位哈希，写入驱动 RAM，并刷新 AP netif 的 hwaddr。
  所有 AIC 模组默认 MAC 都是 `88:00:33:77:69:22`，不派生会与 STA 板 MAC 相同，导致 STA 无法关联该 BSSID。
  > 注意：必须在 `rt_wlan_set_mode()` 之后设置 MAC——设备锁和 AP netif 都是在该接口里创建的。
* 调用 `rt_wlan_start_ap(ssid, password)` 下发启动请求：
    * 框架会等待 `AP_START` 事件（默认最多 10 s）。
    * AIC 驱动的 SoftAP 流程要先切换芯片模式并重载固件，慢启动时事件可能晚于 10 s 到达——
      例程在返回错误后继续用 `rt_wlan_ap_is_active()` 轮询 15 s，避免把“晚到”误判为失败。

**AP 启动成功后，框架会自动准备好网络栈：**

* 按接口注册顺序创建 netdev/netif（双设备驱动下 AP 为 `w1`），拉 link up 并配置 IP。
* AP 角色下会启动 lwIP 的 DHCP server（DHCPD 由驱动/板级配置 `select`），
  客户端才能自动获取 IP。板端 IP 由 `CONFIG_DHCPD_SERVER_IP` 决定，本示例为 192.168.88.1。

**随后创建 TCP Echo 服务器线程：**

* 监听端口 8888，接收客户端数据并原样回传。
* 客户端连接热点后可进行 TCP 通信测试。

**关闭 SoftAP：**

* 通过 MSH 命令 `ap_stop` 关闭 SoftAP，内部下发 `CUSTOM_MSG_STOP_AP_REQ`，
  等待固件的 `STOP_AP_IND`（转成 `AP_STOP` 事件）后返回。

## 示例使用方法

关于编译、下载的详细步骤，请参考[快速入门](/quickstart/get-started.md)的相关介绍。

以 sf32lb58-core_n16r32n1_aic8800mc 为例：

### 硬件需求

本示例除了开发板之外还需要：

1. 一块支持该示例的开发板（Wi-Fi 模块由板级配置决定：AIC8800MC / AIC8800D40-N / SWT6621 均可）
2. 一根具备数据传输能力的 USB 数据线
3. 一部手机，需要安装网络调试助手，苹果推荐使用(Network kit),安卓推荐使用(网络调试助手)

### 修改 SSID 和 Password

可以在 `main.c` 中将 SSID 和 Password 更换成你需要的：

```c
#define AP_SSID             "SiFli_AP"      /* SoftAP SSID */
#define AP_PASSWORD         "12345678"      /* SoftAP password (at least 8 chars), set to "" for an open network */
```

### menuconfig 配置

默认配置已包含所需开关。板级项位于 `customer/boards/<board>/Kconfig.board`（`if BOARD_USING_WIFI` 内），例程项位于本示例 `proj.conf`。

1. **Wi-Fi 总开关（例程）**
    - 宏开关：`CONFIG_BOARD_USING_WIFI`
    - 作用：由板级自动选择模块、SDIO 和引脚；单设备驱动（SWT6621/AIC8800MC）AP 跑在 `wlan0`，双设备驱动（AIC8800D40-N）跑在 `wlan1`

2. **选择 Wi-Fi 模块（板级）**
    - 路径：Select board peripherals
    - 宏开关：`BSP_WIFI_SWT6621` / `AIC_WLAN_AIC8800D40N` + `CHIP_SELECT_AIC8800D40N`（u02）或 `CHIP_SELECT_AIC8800D40N_U02C`（u02c）/ `WIFI_USING_AIC8800MC`
    - 作用：选择板载模块及对应驱动/固件

3. **SDIO 总线（板级）**
    - 路径：On-chip Peripherals → SDIO
    - 宏开关：`BSP_USING_SDIO` + `BSP_USING_SDMMC1`（52/56-wlan）或 `BSP_USING_SDMMC2`（55/57-lcd、58-core）+ `SDIO*_CARD_MODE=2`
    - 作用：指定模组挂载的 SDIO 控制器与卡模式（0=SDCARD / 1=EMMC / 2=SDIO）

4. **上电/唤醒/复位引脚（板级）**
    - 路径：Select board peripherals（SWT）/ Peripherals → Wi-Fi（AIC）
    - 宏开关：SWT `WIFI_POWER_PIN` 等；AIC `AIC_WIRELESS_PWR_GPIO` / `AIC_WIRELESS_CHIP_EN_GPIO` / `AIC_DEV_AIC8800_WLAN0_RST_GPIO`
    - 作用：模组电源与上电时序，`-1` 表示该脚未连接

5. **DHCP 服务器（例程）**
    - 路径：RTOS → RT-Thread Components → Network → light weight TCP/IP stack
    - 宏开关：`CONFIG_LWIP_USING_DHCPD` + `CONFIG_DHCPD_SERVER_IP="192.168.88.1"`
    - 作用：给连上 SoftAP 的客户端分配 IP（板端 IP 以该配置为准）

6. **lwIP 协议栈（例程）**
    - 宏开关：`RT_USING_LWIP` / `RT_USING_LWIP212`
    - 作用：网络协议栈，固定 lwIP 2.1.2

7. **RT-Thread Wi-Fi 框架（例程）**
    - 宏开关：`RT_USING_WIFI`
    - 作用：提供 `rt_wlan_set_mode/start_ap` 等接口

8. **wpa_supplicant（板级按模块选择）**
    - 宏开关：`PKG_USING_WPA_SUPPLICANT`
    - 作用：SWT6621 通过该框架获取 Wi-Fi 状态；AIC 模组使用驱动自带 WPA

9. **mbedTLS（例程）**
    - 宏开关：`PKG_USING_MBEDTLS`
    - 作用：SWT6621 板会 select wpa_supplicant 包，其 port 需要 mbedTLS 头文件

```bash
// 在本示例项目下执行（默认配置即可直接编译）
sdk.py menuconfig --board=sf32lb58-core_n16r32n1_aic8800mc
```

### 编译和下载

按照以下步骤，可以完成编译和下载：

```bash
scons --board=sf32lb58-core_n16r32n1_aic8800mc -j8
build_sf32lb58-core_n16r32n1_aic8800mc_hcpu\uart_download.bat
```

（操作不同的芯片开发板只需要将开发板名称进行更改即可，例如 sf32lb57-lcd_n16r8 开发板，
将上面的板名替换成 `sf32lb57-lcd_n16r8`）

## 测试流程

* 上电启动成功后，板端会自动开启 SoftAP。使用手机打开 Wi-Fi，会看到 `SiFli_AP`，连接到热点
  `SiFli_AP`（密码 `12345678`）。
* 连接成功后，在手机 Wi-Fi 详情中确认已获取到 IP 地址（网段为 192.168.88.x）。
* 使用网络调试工具以 TCP Client 方式连接 `IP：192.168.88.1 port：8888`，发送任意数据即可收到回传。
* 发送 `ap_stop` 关闭 SoftAP，网络调试助手会打印连接断开。

## 示例输出结果展示

* **开机自动启动 SoftAP 并配置为 TCP server**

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

* **手机连接 SoftAP**

```log
>>> rwnx_fhcustmsg_assoc_ap_ind()
P2P/AP: STA joined, MAC=5A:0F:B4:9E:FC:A3
[32m[818496] I/WLAN.mgnt: sta associated mac:5a:0f:b4:9e:fc:a3
```

* **手机与板端进行 TCP 数据收发**

```log
[AP Echo] client connected: 192.168.88.10:61499
[AP Echo] recv(33): Are you ok?
I am fine, thank you!
```

* **关闭 SoftAP（指令：ap_stop）**

```log
ap_stop
>>> rwnx_send_fhcustmsg_stop_ap_req()
>>> rwnx_fhcustmsg_disassoc_ap_ind()
P2P/AP: STA left, MAC=5A:0F:B4:9E:FC:A3
>>> rwnx_fhcustmsg_stop_ap_ind()
ap_ind: AP stopped
[AP] softap stopped
```
* **手机端配置和发送数据内容**
![data_transmission](assets/data_transmission.png)

## 故障排除

如果未能出现预期的日志，可以从以下方面进行故障排查：

* 检查 Wi-Fi 是否已经上电
* 确认板级 `Kconfig.board` 已绑定正确的 Wi-Fi 模块与 SDIO 控制器（56X 只有 SDMMC1，不能选 SDMMC2）
* 确认 `CONFIG_LWIP_USING_DHCPD=y`（由驱动/板级 select），否则手机连上后无法自动获取 IP
* 确认手机端连接的 SSID 和密码与 `main.c` 中配置一致
* 若日志为 `[AP] set mode AP failed: -5`，说明找不到 AP 设备名（单设备驱动只有 `wlan0`）
* 若 `rt_wlan_start_ap()` 返回失败或超时，AIC 驱动的 SoftAP 可能只是慢启动：用
  `rt_wlan_ap_is_active()` 再轮询 10~15 s；同时确认模组固件支持 SoftAP
  （AIC8800MC：`customer/peripherals/wifi/aic8800mc/host_wb_aic8800mc.bin`；
  AIC8800D40-N：`customer/peripherals/wifi/aic8800d40-n` 下对应 u02/u02c 固件）

## 参考文档

- [SiFli-SDK 快速入门](https://docs.sifli.com/projects/sdk/latest/sf32lb52x/quickstart/index.html)
- [RT-Thread Wi-Fi 框架](https://www.rt-thread.org/document/site/#/rt-thread-version/rt-thread-standard/programming-manual/device/wlan/wlan)
