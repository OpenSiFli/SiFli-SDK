# Wi-Fi Station示例
源码路径：example/rt_device/wifi/sta

## 概述

本示例演示了使用wifi联网后进行ping 网站以及获取天气信息等功能。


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

启动时先从芯片 UID（efuse offset 0，128 bit）派生 STA MAC：
* `02:00:00` + UID 的 FNV-1a 24 位哈希，经 `rt_wlan_set_mac()` 写入驱动 RAM，并同步 `w0` 的 hwaddr。
* UID 读取失败或为全 0/全 FF 时保留驱动默认 MAC，只打印告警。

app代码中调用wlan的rt_wlan_scan_sync接口，执行扫描操作
* 扫描成功后输出 SSID、MAC、RSSI、信道等信息。

app代码中调用wlan的调用 rt_wlan_connect(ssid, password)，执行连接操作
* 连接成功后成功后触发 DHCP SUCCESS，获得 IP 地址。

后续测试功能
* 使用 ping 测试连通性（依赖 lwIP 的 ICMP 实现）。
* 使用 weather 命令发起 HTTP 请求（依赖 mbedTLS + lwIP）。

## 示例使用方法

关于编译、下载的详细步骤，请参考[快速入门](/quickstart/get-started.md)的相关介绍。

以 sf32lb52-wlan-core 为例：

### 硬件需求

1. 拥有一块支持该示例的开发板
2. 一根具备数据传输能力的 USB 数据线

### 修改ssid和password
* 可以在main.c中将ssid和password更换成你需要连接AP的
```c
#define WIFI_SSID       "wifi_ssid"     /* WiFi SSID to connect */
#define WIFI_PASSWORD   "wifi_password"         /* WiFi password, set to RT_NULL if open */
```

### menuconfig 配置

默认配置已包含所需开关。板级项位于 `customer/boards/<board>/Kconfig.board`（`if BOARD_USING_WIFI` 内）和板级 `board.conf`，例程项位于本示例 `proj.conf`。

1. **Wi-Fi 总开关（例程）**
    - 宏开关：`CONFIG_BOARD_USING_WIFI`
    - 作用：打开后由板级自动选择 Wi-Fi 模块、SDIO 总线和控制引脚，例程切换板卡不需要改代码

2. **选择 Wi-Fi 模块（板级）**
    - 路径：Select board peripherals
    - 宏开关：`BSP_WIFI_SWT6621`（SWT6621）/ `AIC_WLAN_AIC8800D40N` + `CHIP_SELECT_AIC8800D40N`（u02）或 `CHIP_SELECT_AIC8800D40N_U02C`（u02c）（AIC8800D40-N）/ `WIFI_USING_AIC8800MC`（AIC8800MC）
    - 作用：选择板载模块及对应驱动/固件

3. **SDIO 总线（板级）**
    - 路径：On-chip Peripherals → SDIO
    - 宏开关：`BSP_USING_SDIO` + `BSP_USING_SDMMC1`（52/56-wlan）或 `BSP_USING_SDMMC2`（55/57-lcd、58-core）+ `SDIO*_CARD_MODE=2`
    - 作用：指定模组挂载的 SDIO 控制器与卡模式（0=SDCARD / 1=EMMC / 2=SDIO）

4. **上电/唤醒/复位引脚（板级）**
    - 路径：Select board peripherals（SWT）/ Peripherals → Wi-Fi（AIC）
    - 宏开关：SWT `WIFI_WAKEUP_OUT_PIN` / `WIFI_WAKEUP_IN_PIN` / `WIFI_POWER_PIN`；AIC `AIC_WIRELESS_PWR_GPIO` / `AIC_WIRELESS_CHIP_EN_GPIO` / `AIC_DEV_AIC8800_WLAN0_RST_GPIO`
    - 作用：模组电源与唤醒/复位时序，`-1` 表示该脚未连接

5. **板级 RTC（`board.conf`）**
    - 宏开关：`CONFIG_BSP_USING_ONCHIP_RTC`
    - 作用：wpa_supplicant 的 `gettimeofday()` 依赖 RTC 设备，未打开会在关联阶段断言

6. **lwIP 协议栈（例程）**
    - 路径：RTOS → RT-Thread Components → Network
    - 宏开关：`RT_USING_LWIP` / `RT_USING_LWIP212`
    - 作用：网络协议栈，固定使用 lwIP 2.1.2

7. **RT-Thread Wi-Fi 框架（例程）**
    - 路径：RTOS → RT-Thread Components → Device Drivers → Using WIFI
    - 宏开关：`RT_USING_WIFI`
    - 作用：提供 `rt_wlan_scan/connect` 等接口

8. **wpa_supplicant（板级按模块选择）**
    - 路径：Third party packages
    - 宏开关：`PKG_USING_WPA_SUPPLICANT`
    - 作用：SWT6621 通过该框架获取 Wi-Fi 状态；AIC 模组使用驱动自带 WPA，不需要该包

9. **mbedTLS（例程）**
    - 路径：Third party packages
    - 宏开关：`PKG_USING_MBEDTLS`（weather 还依赖 `PKG_USING_MBEDTLS_USE_ALL_CERTS`、`PKG_USING_MBEDTLS_USER_CERTS`）
    - 作用：HTTPS 证书校验及 wpa_supplicant port

```bash
// 在本示例项目下执行（默认配置即可直接编译）
sdk.py menuconfig --board=sf32lb52-wlan-core_n16r16
```

### 编译和下载

按照以下步骤，可以完成编译和下载：

```bash
scons --board=sf32lb52-wlan-core_n16r16 -j8
build_sf32lb52-wlan-core_n16r16_hcpu\uart_download.bat
```

（操作不同的芯片开发板只需要将开发板名称进行更改即可，例如 sf32lb58-core 开发板，只需将 'sf32lb52-wlan-core_n16r16' 更换成 'sf32lb58-core_n16r32n1'）

## 示例输出结果展示

* **开机日志**

```log
//初始化部分
01-29 15:44:12:972    sdio_scan_card
01-29 15:44:12:973    skw_sdio_probe 591 
01-29 15:44:12:975    SDIO: enabling function 1
01-29 15:44:12:977    SDIO: enabled function successfull
01-29 15:44:12:980    SDIO: enabling IRQ for function 1
01-29 15:44:13:017    skw_sdio_dt_read 480 address=0x40000000 len=16 buf=2002c2c0
01-29 15:44:13:082    fwk maxsize dram: 192492
01-29 15:44:13:084    skw_sdio_dt_write 433 address=0x20200000 maxsize=192492
01-29 15:44:13:679    debug----the address=0x20200000 
01-29 15:44:13:723    fwk maxsize iram: 357024
01-29 15:44:13:724    skw_sdio_dt_write 433 address=0x100000 maxsize=357024
01-29 15:44:14:707    debug----the address=0x100000 
01-29 15:44:14:711    BOOT CP BY SDIO
01-29 15:44:14:989     wifi version:trunk_W23.20.2-rev33829-rev33881-rev33848 20250110-01:39:39, slp=2
01-29 15:44:14:992     
01-29 15:44:14:997    BOOT CP BY SDIO DONE
01-29 15:44:15:000    skw_sdio2_handle_packet 704 WIFIREADY
01-29 15:44:15:001    skw_sdio_dt_read 480 address=0x40000000 len=16 buf=2002c2c0
01-29 15:44:15:002    fwk maxsize calibration: 2372
01-29 15:44:15:115    MAC Address: 00:00:00:00:00:00 
01-29 15:44:15:128    wifi_skw_wpa_supp_dev_init 572 2005bfe0
01-29 15:44:15:129    wpas_init_driver 6531 wpa_s->ifname=m01 drv_priv=20060ca4
01-29 15:44:16:136    l2_packet_init: iface m01 ifindex 2
01-29 15:44:16:153    [supp_if] wifi_skw_wpa_supp_set_default_scan_ies: Default scan ies set successfully
01-29 15:44:16:156    get_wpa_s_handle 123 ifname: m01,dev->num=2
01-29 15:44:16:157    wlan_set_regiontable 1642 
01-29 15:44:16:159    l2_packet_init: iface m01 ifindex 2
//MAC 派生（来自芯片 UID，写入驱动 RAM）
[WiFi] UID: 2504a1b3..9f6c, hash24: 5d3a17, MAC: 02:00:00:5d:3a:17
[WiFi] Driver MAC: 02:00:00:5d:3a:17
//扫描部分
01-29 15:44:30:153    [32m[572402] I/NO_TAG: scan quiet window: fill tail results 1->20
01-29 15:44:30:160    [0m[32m[572450] I/NO_TAG: scan quiet window elapsed, emit SCAN_DONE (total=20)
01-29 15:44:30:161    [0m             SSID                      MAC            security    rssi chn Mbps
01-29 15:44:30:162    ------------------------------- -----------------  -------------- ---- --- ----
01-29 15:44:30:163    sifli-employee                  a2:37:68:8c:73:0a  WPA2_AES_PSK   -55   48    0
01-29 15:44:30:163    sifli-employee-WiFi5            a2:37:68:ec:73:0a  WPA2_AES_PSK   -56   48    0
01-29 15:44:30:164    DIRECT-e0-HP M227f LaserJet     4a:5f:99:d7:0a:e0  WPA2_AES_PSK   -58    6    0
01-29 15:44:30:165    HalfSweet                       04:f8:f8:98:0c:22  WPA2_AES_PSK   -62    1    0
01-29 15:44:30:167    sifli-employee                  a0:37:68:3c:73:0a  WPA2_AES_PSK   -65    6    0
01-29 15:44:30:171    sifli-employee-WiFi5            a2:37:68:6c:73:0a  WPA2_AES_PSK   -65    6    0
01-29 15:44:30:171    hw_manage_9720                  64:3e:8c:bf:97:2b  WPA2_AES_PSK   -69    1    0
01-29 15:44:30:172    hw_manage_23a0                  64:3e:8c:bc:23:ab  WPA2_AES_PSK   -75    1    0
01-29 15:44:30:172    ChinaNet-igF9                   14:57:9f:3a:fc:24  WPA2_AES_PSK   -75   11    0
01-29 15:44:30:173    hw_manage_efc0                  40:ee:dd:30:ef:cb  WPA2_AES_PSK   -78    1    0
01-29 15:44:30:174    hw_manage_49c0                  64:3e:8c:bc:49:cb  WPA2_AES_PSK   -78    1    0
01-29 15:44:30:174    hw_manage_d600                  64:3e:8c:bf:d6:0b  WPA2_AES_PSK   -79    1    0
01-29 15:44:30:175    NJYC-5G                         20:87:ec:8e:a9:58  WPA2_AES_PSK   -79   48    0
01-29 15:44:30:176    hw_manage_d640                  64:3e:8c:bf:d6:4b  WPA2_AES_PSK   -83    1    0
01-29 15:44:30:177    NJYC                            20:87:ec:8e:94:68  WPA2_AES_PSK   -85    6    0
01-29 15:44:30:177    NJYC-5G                         20:87:ec:8e:94:6c  WPA2_AES_PSK   -85   48    0
01-29 15:44:30:178    TY UAV_Wi-Fi5                   48:05:e2:f9:0a:d4  WPA2_AES_PSK   -86    1    0
01-29 15:44:30:178    NJYC                            20:87:ec:8e:a9:54  WPA2_AES_PSK   -90   11    0
01-29 15:44:30:180    hw_manage_0fc0                  40:ee:dd:31:0f:cb  WPA2_AES_PSK   -91   10    0
01-29 15:44:30:180    NJHF                            c2:37:ff:e7:83:c2  WPA2_AES_PSK   -97   11    0
01-29 15:44:30:187    msh />msh />
//连接部分
01-29 15:44:36:790    get_wpa_s_handle 123 ifname: m01,dev->num=2
01-29 15:44:36:794    wpa_drv_freertos_authenticate 888
01-29 15:44:36:797    [supp_if] wifi_skw_wpa_supp_authenticate 1101
01-29 15:44:36:798    [supp_if] wifi_skw_wpa_supp_authenticate 1129 params=2005ea38
01-29 15:44:36:799    found ssid=sifli-employee i=1
01-29 15:44:36:799    wlan_cmd_tx_frame 2384 ssid=sifli-employee sizeof(struct skw_join_param)=25,params=2004e170 size=426
01-29 15:44:36:800    wlan_cmd_tx_frame 2402 len=401
01-29 15:44:36:801    wlan_skw_htinfo 2334 ht_oper->field1=0
01-29 15:44:36:803    ctx: 0, bind
01-29 15:44:36:804    invalid lmac id: 0
01-29 15:44:36:806    [supp_if] wifi_skw_wpa_supp_authenticate 1132 params=2005ea38,params->auth_alg=1,params->auth_data_len=0
01-29 15:44:36:807    [supp_if] wifi_skw_wpa_supp_authenticate:Authentication request sent successfully
01-29 15:44:36:808    wpa_drv_freertos_authenticate 891
01-29 15:44:36:823    sme_event_auth 1660 auth_type=0
01-29 15:44:36:824    sme_associate 2040 params=2004e170
01-29 15:44:36:825    wlan_set_regiontable 1642 
01-29 15:44:36:834    wlan_ops_sta_ioctl: 0x20000
01-29 15:44:36:835    wlan_ops_sta_ioctl: MLAN_IOCTL_BSS
01-29 15:44:36:836    wlan_bss_ioctl 346: sub_command = 131073
01-29 15:44:36:837    wlan_bss_ioctl_start 295 i=1
01-29 15:44:36:837    [supp_if] wifi_skw_wpa_supp_associate: Association request sent successfully
01-29 15:44:37:338    [32m[807843] I/WLAN.mgnt: wifi connect success ssid:sifli-employee
01-29 15:44:37:342    [0mapp_cb: WLAN: authenticated to network
01-29 15:44:40:991    wm_netif_status_callback 562 DHCP SUCCESS
01-29 15:44:40:995    skw_rt_wlan_event_forwarder 309 wifi connect success!
01-29 15:44:40:999    [32m[927587] I/WLAN.mgnt: wifi connect success ssid:sifli-employee
01-29 15:44:40:999    [0m[32m[927615] I/NO_TAG: connected: ssid=sifli-employee channel=6
01-29 15:44:41:000    [0mapp_cb: WLAN: connected to network
01-29 15:44:41:001    Connected to following BSS:
01-29 15:44:41:002    SSID = [sifli-employee]
01-29 15:44:41:003    IPv4 Address: [192.168.2.174]
```

* **测试本地设备与服务器之间的连通性（ping 网站）**

```log
01-29 15:44:53:437 TX:ping www.sifli.com
01-29 15:44:53:491    60 bytes from 58.144.196.181 icmp_seq=0 ttl=48 time=37 ms
01-29 15:44:54:532    60 bytes from 58.144.196.181 icmp_seq=1 ttl=48 time=32 ms
01-29 15:44:55:573    60 bytes from 58.144.196.181 icmp_seq=2 ttl=48 time=32 ms
01-29 15:44:56:614    60 bytes from 58.144.196.181 icmp_seq=3 ttl=48 time=32 ms
01-29 15:44:56:626    msh />msh />
```

* **获取天气信息**

```log
01-29 15:44:59:751 TX:weather
01-29 15:44:59:779    DNS lookup succeeded, IP: 116.62.81.138
01-29 15:44:59:834    id:"WM7B0X53DZW2"
01-29 15:44:59:835    name:"重庆"
01-29 15:44:59:836    country:"CN"
01-29 15:44:59:836    path:"重庆,重庆,中国"
01-29 15:44:59:838    timezone:"Asia/Shanghai"
01-29 15:44:59:839    timezone_offset:"+08:00"
01-29 15:44:59:841    txt:"阴"
01-29 15:44:59:842    code:"9"
01-29 15:44:59:844    temperature:"11"
01-29 15:44:59:846    last_update:"2026-01-29T15:30:20+08:00"
01-29 15:44:59:851    msh />msh />
```

* **断开连接（指令：wifi disc）**

```log
01-29 16:01:47:863 TX:wifi disc
01-29 16:01:47:865    get_wpa_s_handle 123 ifname: m01,dev->num=2
01-29 16:01:47:872    get_wpa_s_handle 123 ifname: m01,dev->num=2
01-29 16:01:47:883    wm_netif_status_callback 562 DHCP FAILURE
01-29 16:01:47:884    wifi_deauthenticate 78 pmpriv->media_connected=0 
01-29 16:01:47:884    app_cb: disconnected
01-29 16:01:47:917    [32m[923535] I/WLAN.mgnt: disconnect success!
01-29 16:01:47:924    [0mmsh />msh />
```

## 故障排除

如果未能出现预期的日志，可以从以下方面进行故障排查：

* 检查 Wi-Fi 是否已经上电
* 确认板级 `Kconfig.board` 已绑定正确的 Wi-Fi 模块与 SDIO 控制器（56X 只有 SDMMC1，不能选 SDMMC2）
* 检查软件 pinmux 配置是否与原理图一致
* 确认板级已打开 `CONFIG_BSP_USING_ONCHIP_RTC=y`，否则 wpa_supplicant 的 `gettimeofday()` 会断言
* 若日志出现 "Chip UID invalid (all 0 / all FF)"，说明该板 efuse UID 未烧录，会退回驱动默认 MAC
* 检查 Host 端与 Wi-Fi 芯片连接的两个 GPIO 的方向是否正确（一个为输入，一个为输出）

## 参考文档

- [SiFli-SDK 快速入门](https://docs.sifli.com/projects/sdk/latest/sf32lb52x/quickstart/index.html)
- [RT-Thread Wi-Fi 框架](https://www.rt-thread.org/document/site/#/rt-thread-version/rt-thread-standard/programming-manual/device/wlan/wlan)
