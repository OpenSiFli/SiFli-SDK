# AICWF_CHANGELOG — AIC8800 RTOS 驱动上游变更记录

> 本文件是随代码保留的供应商上游变更历史快照，记录变更摘要、影响面与**平台侧必做动作**；
> 它不代表 SiFli 集成包的待发布版本状态。当前随本次提交集成的 host 库基线为
> `NV1.1.6 STA AP P2P g653f90d 20261124`，以实际库文件版本串为准。
>
> - 维护规则：**每周汇总更新一次**——把本周客户可见变更按节归类补入「下一版（待出包）」
>   章节（建议周五/周末随周提交汇总一并整理）；出包前将该章节**追加归档为新节**；
>   节内版本串须与包内库一致，可用
>   `strings lib/libaic8800_driver.a | grep NV1.1.6` 核对。
> - 本文件只写客户可见信息；平台工程内部记录（同步台账、平台定制说明）不在此处。
> - 「必做动作」= 不执行会导致**编译/链接失败或功能异常**的项；仅性能/日志类优化不列入。

## 版本对照

| 版本串（包内 `lib/libaic8800_driver.a`） | 日期 | 备注 |
|---|---|---|
| `NV1.1.6 STA AP P2P g653f90d 20261124` | 2026-11-24 | 本次 SiFli 集成基线；此行只标识库版本，不表示下方历史已逐项映射到该版本 |
| `NV1.1.6 STA AP P2P gf5d2aef 20261013` | 2026-10-13 | 上游历史版本，含 **3 项契约变更**，升级必读 |
| `NV1.1.6 STA AP P2P gcb27c2b 20261009` | 2026-10-09 | 含 host 库对平台符号的**新依赖**，升级必读 |
| `NV1.1.6 STA AP P2P g0e6ddbe 20260929` | 2026-09-29 | 本记录起始版本 |

> 交付包文件名后缀日期与上表日期一致（如 `…_20261013.tar.gz`）；版本串中的 `g<hash>` 为驱动源码提交短 hash。

---

## 上游变更记录 — 相对 `20261013`

> 以下为供应商上游变更汇总；不作为当前 SiFli 集成包的待出包清单。对应库版本请以集成包内
> `lib/libaic8800_driver.a` 的实际版本串确认。

### 一、新增可选能力

1. **RT-Thread `rt_wlan` 管理框架接入（可选，默认关）**
   顶层 `Makefile` 新增开关 `AIC8800_USE_RT_WLAN`（默认 `0`，**不声明即不启用**）。置 `1` 时编入
   `platform/wlan/aic8800_rt_wlan_dev.c`（`rt_wlan_dev_ops` 桥接层，文件名带 `_rt_` 标注），App 可用
   `rt_wlan_connect / rt_wlan_scan / rt_wlan_start_ap` 标准 API。
   - 前置条件：`platform_config.mk` 的 `EXT_INC_DIRS` 增 `<sdk>/rt-thread/components/drivers/wlan`；
     `rtconfig.h` 开 `RT_USING_WIFI`；
   - 开启后：netif 归属让给 rt_wlan 框架（**STA+AP+P2P 并发降级为单 STA 或单 AP**）；
     TX 走框架扁平缓冲出口（**TX 零拷贝不生效**，走线性化拷贝）；
   - **双设备模型**：注册 `wlan0`（STA）+ `ap0`（AP）两个框架设备（对齐 rt_wlan 主流用法），
     SoftAP 相关操作/事件走 `ap0`（`rt_wlan_find_device("ap0")`），STA 走 `wlan0`；
   - 扫描 `auth_mode` 完整映射 rt_wlan security（OPEN/WEP/WPA/WPA2/WPA2+WPA3 等，不再统一
     `SECURITY_UNKNOWN`；主流 rt_wlan 无 WPA3 枚举，WPA3 降级报 `WPA2_AES_PSK`）；
   - SoftAP 默认开 `enable_he`（wifi6 能力）、band 按 5G 首信道 36 判定；
   - **默认（0）零回归**：驱动自建 lwIP netif，并发能力完整——不影响既有平台与升级。

2. **SDIO RX 中断丢失软件兜底（可选，默认关）**
   `platform_config.mk` 新增 `AIC_SDIO_RX_RECHECK`（默认 `0`）。置 `1` 后每个 CMD53 读写完成后探测 RX pending
   计数（**非破坏读**），非零补触发 RX 任务——针对芯片在 host CMD 传输期间收到新包、丢失 DAT1 中断断言导致
   **接收通道静默**的场景。
   - 仅 `AIC_RXTASK_INSDIO=0`（独立 RX 任务）且 fw boot 完成后生效；ISR 内 RX / OOB 模式自动跳过；
   - 运行时变量 `aicwifi_sdio_rx_recheck` 可切换（无需重编库）；**默认（0）关，既有中断路径零改动**。

3. **WiFi settings 参数 patch 表机制（可选，总开关默认关）**
   对齐 SDK `rom_patch.c` 的 `patch_tbl_wifisetting` 机制：`platform/fmac/userconfig.[ch]` 以
   `{offset, value}` 表（`aic_wifi_patch_tbl` / `aic_wifi_patch_tbl_num`）描述对 FW `g_wifi_settings`
   参数的覆写项，host 在 patch config 阶段解析该芯片 FW 内 `g_wifi_settings` 基址后一次性
   dbg mem write 写入。**仅 D80N/D80 生效**（DC/DW/D80X2 不套用该机制）。
   - 总开关 `aic_wifi_patch_enable`（默认 0）控制整表生效，置 0 时整表不写；
   - 首个接入项：扫描驻留时长（scan residency）配置；
   - 使用包内 `userconfig.c` 的工程无需改动；自维护该文件的工程按需增删表项即可，
     **新增参数不再需要改 host 代码**。

4. **国家码监管域 API（host 不再内置国家码表）**
   host 删除内置国家码信道表（00/CA/CN/US），改为参数化配置：`wifi_api.h` 新增公开类型
   `aic_wifi_regrule_t`（单段信道规则：起始信道/数量/功率/flags）与 `aic_wifi_regdom_t`
   （国家码 + 规则表，最多 6 段），及设置 API `aic_wifi_regdom_set()`。
   - 语义：2.4G 段（首信道 ≤14）步进 1、5G 段步进 4；flags bit0=禁发射（NO_IR）、
     bit2=DFS 雷达信道；5G 规则在芯片不支持 5G 时自动跳过；
   - 非法入参（NULL/规则数超限/国家码非法）直接拒绝，不清空现有信道表；
   - 新增 `iwpriv regdom [cc]` 命令：无参列出 demo 支持的国家码，带参（2 字符）从
     platform 层 demo 表（00/CA/CN/US）查找并下发，示例数据按目标销售区域自行裁剪；
   - **平台侧**：如需固定国家码，可在驱动初始化完成后自行构造表调用
     `aic_wifi_regdom_set()`，或将自维护 `wifi_port_cmd.c` 中的 demo 表替换为实际销售
     区域码表。

### 二、移植接口契约变更（平台侧必做）

1. **启用 BT 的平台须显式声明 `.bt_support = 1`**
   `port/inc/aic_chip_desc.h` 新增字段 `uint8_t bt_support`（**正向语义：缺省 0 = 不启用**——注意与
   `msg_fc_bypass` 的反向缺省相反）。platform 无 BT 时 `aicbt_init` 调用点与 wifisetting BT 共存项
   （`0x004c`，正常/RFTEST 两路径）均被门控跳过，不再"无条件调用 + 失败绕路"。
   - **自维护 chip_desc 数据表的平台**（未同步本字段）升级后 **BT 不加载**，须在 desc 表对应
     启用 BT 的型号条目显式 `.bt_support = 1`；
   - 使用包内 `platform/fmac/aic_chip_desc_port.c` 的工程无需改动（已按 `AIC_FEATURE_BT`
     派生填值）；
   - desc 未缓存（NULL）时 host 回落原行为（尝试加载，内部仍有型号/固件跳过路径兜底）。

2. **BT 总开关默认改为关闭（`AIC_FEATURE_BT ?= 0`）**
   Make 与 CMake 统一：`AIC_FEATURE_BT` 默认 `0`（此前 Make 侧默认 `1`）。升级后默认不编入
   BT 平台层，**需要 BT 的平台须显式 `AIC_FEATURE_BT=1` 并指定 `AIC_HCI_TRANSPORT=SDIO|UART|USB`**。
   - BT=0 时 `AIC_HCI_TRANSPORT` 固定按 none 处理（不注入任何 `AIC_HCI_OVER_*` 宏，
     固件自动回落非 BT 版本）；此时显式传入 sdio/uart/usb 会告警并强制覆盖为 none；
   - BT=1 且 `AIC_HCI_TRANSPORT=none` 直接编译报错（防"编入了 BT 层却无 HCI 通道"的假启用）。

3. **WiFi 事件通道改为显式注册 API**
   host 事件总线出口统一封装：`wifi_api.h` 新增 `aic_wifi_event_register(cb)` 注册接口
   （host 内部统一经 `aic_wifi_event_ind()` 发射），原 `g_aic_wifi_event_cb` extern 直写的
   用法移除。未注册时事件零开销丢弃。
   - **持自注册事件代码的平台**：改在驱动 init 完成后 `aic_wifi_event_register(...)` 注册，
     deinit 前传 `NULL` 注销；wlan stop 等路径会注销旧回调，重连/模式重启后须重新注册；
   - 使用包内 `platform/wifi/wifi_port.c` 参考实现的工程无需改动（已内置注册/注销时序）。

4. **新增 wpa 状态透传回调；删除 DHCP 重连回调（契约变更）**
   - 新增 `aic_wifi_wpa_state_notify_cb_set()` 与 `WPA_STATE_EVENT`：host 透传 wpa 状态机
     old/new 迁移，平台可订阅做精细处理（`wifi_port.c` 参考实现已组合生成对外事件）；
   - **删除 `fhost_reconnect_dhcp_register / fhost_reconnect_dhcp_callback`**（职责并入状态
     通知通道），平台如有调用须移除，否则链接报 undefined reference。

5. **mbedtls port 层证书符号统一 `aic_` 前缀**
   `platform/mbedtls_v3_6_2/port` 下证书与 TLS 接口公开符号统一加 `aic_` 前缀，修复与
   平台自带 mbedtls 库同名符号重定义（链接冲突）的问题。
   - 使用包内 port 源的工程自动跟随；**曾引用旧符号名的外部代码需同步改名**。

6. **驱动 common 工具层（co_* 系列）文件名/符号/宏统一 `aic_` 前缀**
   `utils/` 下 `co_*` 系列头文件与源文件更名 `aic_co_*`（如 `co_list.h` →
   `aic_co_list.h`），全部函数/类型/struct tag 加 `aic_co_` 前缀（如
   `co_list_push_back()` → `aic_co_list_push_back()`），全部宏加 `AIC_CO_` 前缀
   （如 `CO_BIT` → `AIC_CO_BIT`）。修复与平台 SDK 中同源 RivieraWaves common 层的
   头文件搜索路径命中与链接符号冲突问题。
   - **所有 include `co_*.h` 或使用 `co_`/`CO_` 符号的平台适配代码需同步改名**
     （机械替换：`\bco_` → `aic_co_`、`\bCO_` → `AIC_CO_`，include 文件名随头文件更名）。

7. **芯片复位/总线复位接口契约统一（plat_port.h，平台侧必改）**
   三个总线命名错位接口删除，替换为总线无关契约（USB/SDIO 平台共用）：
   - 删除：`aicwf_sdio_reset()`、`aicwf_sdio_pdn_wifi()`、`aicwf_sdio_reset_wifi()`；
   - 新增：`aicwf_chip_reset()`（原 reset_wifi：芯片 PWR_KEY/LDO_EN 电源循环复位，总线无关）、
     `aicwf_bus_reset()`（原 sdio_reset，返回 0=成功：SDIO=host 控制器重 init + rescan
     ——**仍需平台按自身 SDIO host 栈实现**；USB=等待重枚举回 READY，参考实现已内置）、
     `aicwf_bus_predeinit()`（芯片下电/复位前停 host 总线访问：SDIO 转发
     `aic_sdio_host_predeinit()`，USB 空实现）；
   - 纯下电场景（原 pdn_wifi 语义）直接调用 `aicwf_platform_pwr_wifi_pin_disable()`；
   - 包内 `wifi_port.c` reboot 路径已改用新契约，**自维护 `wifi_port.c`/`plat_port.c`
     副本的工程必须同步改名**；纯 USB 平台树沿用旧版会在链接时报
     `aic_sdio_host_predeinit` 未定义（本版已修复该层次倒挂）；
   - USB 平台 reboot 后经 `aicwf_bus_reset()` 等待 USB 重枚举完成（usb_port_mgr 回
     READY），与 SDIO rescan 语义对齐。

### 三、构建与交付

1. **构建说明文档移位：包根 `BUILD.md` → `docs/AIC8800_WiFi_Driver.md`**
   原 `BUILD.md` 更名并入 `docs/`（内容取最新版，新增「Zephyr west module 构建」与
   「提交前检查 (git 钩子)」两章节）。release/diff 包根**不再有 `BUILD.md`**，构建系统
   与 port 层设计说明改从包内 `docs/AIC8800_WiFi_Driver.md` 获取；如有按包根路径
   取该文档的脚本/习惯，需同步调整路径。

2. **rtos-net 日志独立模块（默认关）**
   RTOS-NET 网络移植层（netif/tcp 适配）日志独立为 `AIC_MOD_RTOSNET` 模块位，不再复用
   OSAL 模块日志位，默认关闭。排查 netif 收发/连接问题时在 `CONFIG_LOG_MODULES` 掩码中
   显式打开。

3. **usb_port.c 清理（净删 ~581 行 + 原语适配层，零行为变更）**
   删除 6 个 `#if 0` 死代码块（5 个 Linux 参考实现 + 1 个旧 stub `drv_register`）及全部
   Linux 对照注释；`rtt_usb_*` 7 个 static 符号改名 `usb_port_*`（实现走 usb_port 抽象、
   不依赖 rt_ 原语，原命名名不副实）。另新增「[PLATFORM] 平台 USB host 栈原语适配层」：
   usb_hcd/usb_hub/URB/pipe 等 14 类平台栈原语集中封装为文件头部 static inline（37 处
   调用点全部改经适配层），移植其他 USB host 栈（如 CherryUSB）时仅需替换该节实现。
   自维护 usb_port.c 副本的工程合并本笔时注意同名改名漂移即可。

4. **死代码与契约漂移清理**：删除无消费方的 `aicwf_usb_flow_ctrl` 整函数（实际流控
   由 Port 层 URB 计数 + 信号量承担）、死变量 `usb_unexcept_test` 与 `msgcfm_poll_en`
   USB 侧定义、零引用常量 `AICWF_USB_TX_HIGH_WATER`；`usb_port.h` 的 Stub 实现/TX URB
   契约注释按现实现改写（URB 数组 + busy 标志 + 计数/信号量，无 tx_free_list 链表）；
   `AIC_RTOS_WAIT_FOREVEVR` typo 全仓替换为 `AIC_RTOS_WAIT_FOREVER`（20 处）。

### 四、功能修复

- **WPA3(SAE)/WPA2-WPA3 混合模式连接完成事件缺失致连接超时**：SAE 认证与 EAPOL 4-way
  全部成功、wpa 状态机进入 COMPLETED 后，`eapol port_cb -> set_supp_port` 链在 SAE 连接
  时序下不上报 CONNECTED 事件，`wpa_supplicant` 侧 enable_network 等待超时拆链（扫描/认证
  全对但最终 +ERR、DHCP 零活动）。修复：`driver_rwnx.c` `set_operstate(1)` 的 STA 兜底通知
  分支（原开放/WEP/WPA-NONE）条件扩展纳入 `SAE`/`FT-SAE`——单一放行只补发
  `FHOST_WPA_CONNECTED` 事件 + MAC 状态回调，不重复下发端口授权命令（此时密钥交换已全部
  完成，`set_supp_port` 若已执行则授权已就绪）。已在真实平台 T33(VELA) 2.4G/5G 双频段
  WPA2/WPA3 混合模式实测闭环。

- **USB start_app 后重枚举等待按启动类型区分**：`aicwf_usb_expect_reconnect` /
  `aicwf_usb_wait_reconnect` 参数改为启动类型（`AIC_USB_STARTAPP_*`，值与固件
  `HOST_START_APP_*` 协议对齐），重枚举决策完全由 platform 层按类型决定、host 不感知
  型号差异。修复点：`DUMMY`（固件原地启动，不软断开——如 D80N 普通模式）场景不再
  武装重连（旧实现会主动 post UNMOUNT 把正常连接打进 LINK_DOWN，等待一个不会发生的
  重枚举，依赖 15s 超时才脱困）；`AUTO/CUSTOM`（固件重跑 boot_main，必然二次枚举——
  如 rftest）保持武装+等待重枚举回 READY。等待超时改由 platform 层内部固定，host 侧
  timeout 参数移除；wait 前 50ms soft-disconnect 时间窗同步下沉到 platform 层实现。**接口签名有变化，直接调用这两个接口的工程需同步传启动类型**。

- **USB `aicwf_usb_func_init()` 返回时 RX URB 池未武装的同步缺口**：func_init 投递
  `MOUNT_SUCC` 事件后异步立即返回，manager（低优先级 task）的 bringup + `rx_arm` 尚未
  执行，init 链路继续往下走（bootrom block-write 等 CFM）时首批 CFM 依赖设备侧缓冲
  兜底，属未定义行为（抢占/多核场景可能丢首批 CFM）。修复：post 事件后补
  `usb_mgr_bringup_sync(5000)` 同步等待 mgr READY（含 RX 武装），与 SDIO `host_init`
  "扫卡+配置完成才返回"的语义对齐；sync 失败（超时/枚举被拔）返回错误中止 init 链路，
  manager 保持存活可经后续 `MOUNT_SUCC` 自愈。

- **SoftAP 启动超时（`gf16fd45` 引入的回归）**：`FHOST_WPA_CONNECTED` 上报点由
  `wpa_rwnx_driver_set_operstate()` 迁到 `wpa_rwnx_driver_set_supp_port()` 后，AP 模式
  因 `wpas_glue.c` 在 `ap_iface` 存在时直接跳过 `set_supp_port`，再也不会收到 CONNECTED，
  `fhost_wpa_start_ap` 只能等到超时（日志表现为 `wlN: ENABLED` 后无
  `WPA enter FHOST_WPA_STATE_CONNECTED`，最终 `WPA network N: connection timeout`）。
  修复：`set_operstate(state=1)` 中判 `vif_init_type == VIF_AP` 时补发 CONNECTED；
  STA 仍保持"固件端口授权成功后再上报"的新时序。

- **开放网络/静态 WEP 连接通知与固件端口授权解耦**：`WPA_KEY_MGMT_NONE`（开放/静态 WEP）
  与 `WPA_KEY_MGMT_WPA_NONE`（legacy 组密钥）网络无 eapol 授权流程，此前借道
  `set_supp_port()` 触发通知——FW 收到一条冗余的 `CFGRWNX_CTRL_PORT_CMD` 端口授权命令，
  且命令失败时连接通知随之丢失（应用层等不到 CONNECTED）。现 host 在 `set_operstate(1)`
  按关联时捕获的协商 key_mgmt 直接双通道通知（事件 + 状态回调），不再下发端口授权命令；
  PSK/WPA/SAE 网络仍保持"固件端口授权成功后通知"的时序，不受影响。

- **`fhost_wpa` 退出与握手路径加固**：① TERMINATE 响应丢失时原实现永久等待（挂死）→
  改 5 秒有限等待兜底，超时先注销事件回调再结束任务，并清理残留 iface（避免旧 STA
  控制面残留导致后续 AP 启动 socket 池满/并发误判）；② 退出信号量补 NULL 守卫；
  ③ `fhost_wpa_start` STARTED 握手的 target 栈变量零初始化、信号量删除后置 NULL——
  防御 SMP 双核下 wait→delete 与 signal 尾部并发导致的对象悬垂（单核行为不变）。

- **RT-Thread 任务栈深按契约换算**：驱动任务栈深契约按 word（32-bit），RT-Thread 创建
  API 按 byte，此前直接透传导致实际栈深仅为预期的 1/4（栈溢出风险）。`rtos_rtt.c`
  创建任务时已按 word×4 换算为 byte。

- **Zephyr netif 契约补齐**：补齐 `aicwf_platform_net_buf_rx_data()` 实现，Zephyr 平台
  net_buf 读取路径恢复正常。

- **platform 公开头注释补全（无行为变化）**：`wifi_api.h` 全量 API 注释补齐，并修正
  `wlan_start_sta` 错误码文档（-7 为扫描超时等语义对齐）。

- **vif 复用场景开放网络连接触发固件 HardFault 修复（host 竞态）**：WPA 连接断开后
  开放网络复用同一 vif 连接时，supplicant 收到关联事件后立即下发的端口控制命令可能
  读到上一次连接残留的站点索引，携带已释放 STA 索引的 `ME_SET_CONTROL_PORT_REQ`
  使固件越界崩溃（开放网络无 4 次握手延迟，竞态窗口内必现）。三层修复：① 关联成功
  状态（站点索引/连接标志等）先于事件上报提交，消除竞态窗口；② vif 添加/删除时将
  站点索引归位哨兵值，消除槽位复用残留；③ 端口控制命令发送前校验连接状态，断链
  竞态中的在途命令被拒绝（对上层表现为常规错误响应，supplicant 不受扰动）。

- **日志过滤分层语义明确 + 运行期模块默认口径统一**：`port/inc/aic_log.h` 头注释明确
  「裁剪定义（编译期，默认全开需裁剪才显式 `-D`，RTOSNET 例外默认关，掩码为整体
  替换）」与「运行期 mask（`plat_port.c` `dbg_env`）」两层过滤的分工；新增
  `DBG_MOD_DEFAULT`（全开去 RTOSNET）使运行期模块默认与编译期兜底同口径，运行期
  级别默认 INF（VRB 已编译但运行期被挡，需 VRB 日志时平台放开 `filter_severity`）。
  注意：编译期 `-DCONFIG_LOG_MODULES=0xFFFFFFFF` 打开 RTOSNET 后，还需同步放开
  运行期 bit15（`plat_port.c` 为平台侧文件）。

- **CONFIG_USB_BUS_PWRCTRL 门控修复（USB 构建链接修复）**：usb_co.c/h、hal_co.h、usb_def.h、
  usb_api.h 共 8 处门控统一改为 `CONFIG_USB_SUPPORT`。原宏从未在任何配置中定义，导致 USB 构建
  pwrctl stub 符号缺失、链接失败；运行时行为不变（仍由 `g_aic_pwrctl_enable` 兜底开关）。
- **RX_NOCOPY ISR 路径 ref 修复**：`aicwf_usb_rx_complete` 从 free list 弹出节点后漏置
  ref=1（CONFIG_RX_NOCOPY），与任务路径 `usb_rx_buf_get` 对齐，消除每次连接必现
  usb buf ref on freed node 告警（UAF 面）。
- **RX URB 错误完成重投递增强**：`aicwf_usb_rx_complete_cb` 对错误完成不再直接丢弃 URB，
  改为重投递并按 URB 计数连续错误（同一 URB 连续 ≥3 次停止重投递并记 ERR 日志），重新
  arm 时复位计数；RX 错误处理责任归 Port 层，CO 层无需感知（契约注释见 usb_port.h）。
- **shut 调试值分支跨总线门控**：wifi CLI shut 命令 222/666/999 调试值写入以
  `CONFIG_SDIO_SUPPORT` 门控，消除 USB 构建对 SDIO 专属符号 `sdio_unexcept_test` 的
  裸引用（非 SDIO 构建这些值走默认分支）。
- **DC/DW 系列固件 FW log 使能路径补齐**：8818/DC 代固件不识别 vendor swconfig
  FWLOG_REDIR_ENABLE_REQ（id=9，D80/D80X2 使用），其 CFG_PRINT 0x13 透传的唯一使能
  开关是 `set_stack_start` 请求的 `fwtrace_redir` 字段（置位后固件内恒开到重载），
  此前表现为 DC/DW 上 `aic_wifi_fw_log_enable()` 无效。补齐：新增 `shut 7`
  （`AIC_DRIVER_REBOOT_FWLOG`）一次性开关切换（模式同 `shut 4` ADP），platform 侧
  置位后贯穿 RESET 掉电重载，下次 `set_stack_start` 携带 `fwtrace_redir=1` 生效，
  action 收尾自动清 0；仅 DC/DW 消费该开关，D80/D80X2 仍走 vendor 通道，其他型号
  行为零变化。
- **USB bootrom 下载/启动可靠性修复（T33 实测反馈）**：①`start_app` 恢复恒同步
  等 CFM（对齐 Linux 基准）：FNCALL（DPD calib/CINIT）场景下固件先回 CFM 再执行
  函数（实测 231ms），此前的 USB 异步使紧随其后的调试内存读与函数执行竞态，读被
  bootrom 丢弃 → cmd_mgr 8s 超时 → 初始化失败；②FW/BT patch 块上传大小按总线区分
  （USB=480/SDIO=1024）：USB bulk 包上限 512 字节，1024 块消息总线总长 1048 字节
  跨 3 个包，bootrom 按单包解析、跨包消息静默丢弃 → 零 CFM 超时；480 块（含 24
  字节消息包装共 504 字节）单包内完整。SDIO 构建行为零变化（CMD53 无包边界限制，
  保持 1024 长期稳定值）。
- **芯片复位后 STA 连接状态残留修复**：ORM 编译配置（STA 路径编译排除）下关闭
  驱动不经 STA 断连清理路径，`wlan_connected` 标志残留导致芯片复位重启后
  `wlan_start_sta` 误判返回 -9；`wlan_reset_env()` 补该标志复位，复位路径
  链路状态归零。
- **BT host 下电时序修复（D126FCR 回流）**：复位/下电分支（REBOOT_PD /
  REBOOT_RESET）中 `aic_bt_host_stop()` 前移至 `aicwf_bus_predeinit()` 与电源
  pin 下电之前执行——nimble 路径 `ble_hs_stop` 的断连/停广播会经总线 mailbox
  发 HCI 命令，芯片掉电后命令不可达，实测触发 CPU Exception NO.1（mepc=0）。
  平台树同款代码已上板验证（三轮冷启动 0 断言 + shut 3 全链路 PASS）。
- **WPS ModelName 与芯片型号解绑**：`aic_get_wps_ModelName()` 不再按
  `CONFIG_AIC8800DW`/`CONFIG_AIC8800D80` 返回 "AIC-8800-DW"/"AIC-8800-D80"，
  统一返回通用字符串 **"AIC-8800D"**（WPS 交互中的设备型号标识与芯片型号无关）；
  同时消除未定义任何型号宏时该符号缺失的链接隐患。若客户 WPS 认证流程依赖
  原型号字符串，需在 platform 层自行覆盖该实现。
- **D80N U02C USB PID 收录（T33 回流）**：`platform/hal/usb_port.c` 新增
  `AIC_PRODUCT_ID_D80N_U02C = 0x8d49`（实测 `vid=0x368b / pid=0x8d49`），并加入
  `aicwf_usb_pid_to_chipid()` 与 USB 设备 ID 表。此前只收录 0x8d45，U02C 批次设备
  枚举后不匹配 → claim 超时 → `platform init FAILED`；两 PID 共用 D80N 驱动与固件族，
  0x8d45 行为不变。**平台侧必做动作**：自维护 PID 表 / `usb_device_id` 表的平台树
  需同步补 0x8d49。
- **WPA ctrl 通路 UDP 粘包 / PING-PONG 缺失 / kick_eloop 滞留修复（D126FCR luban-lite
  回流，共性缺陷）**：三处修复均属 wpa_supplicant ctrl iface UDP 通路，所有使用 ctrl
  iface 的平台都会踩到：
  ① `layer_common/src/aic_sock.c` `_rtos_socket_recv()` 对 `AIC_SOCK_DGRAM` 一次只消费
  一个 msg 节点（保留 UDP 报文边界，不再跨节点拼接；STREAM 保持流式语义），
  `rtos_socket_t` 新增 `type` 字段记录 socket 类型（[BUGFIX] 共性）；
  ② `thirdparty/wpa_supplicant/.../ctrl_iface.c` per-iface
  `wpa_supplicant_ctrl_iface_process()`（CONFIG_RWNX 分支）补 `PING`→`PONG\n` 响应，
  对齐上游 wpa_ctrl 行为（[BUGFIX] 共性）；
  ③ `drv_fhost/fhost_wpa.c` `fhost_wpa_kick_eloop()` drain 改 `AIC_MSG_DONTWAIT`
  循环读空 + select 等待 100ms→3s，消除滞留响应被后续命令误读的竞态（[BUGFIX] 共性）。
  实测缺陷链（修复前）：DISCONNECT 误读 29B PING 滞留 → DISCONNECT+TERMINATE 粘包
  → EXIT 5s 超时强杀 → eap_methods 悬垂 → 二次连接 CPU Exception NO.5；修复后
  ap stop → sta stop → sta conn 连续 3 轮循环全 PASS，sta stop 正常 deinit ~150ms。
  **平台侧无必做动作**：三处改动全部位于 host 内部（编译进 `lib/libaic8800_driver.a`），
  `layer_common/inc/aic_sock.h` 为 host 内部头，**不在 `lib/include/` 公开头交付清单内**，
  平台层与 port 层均不引用 `rtos_socket_t`，故 `type` 字段新增不影响平台接口与 ABI。
  使用随包预编译库即自动生效；**仅自维护 host 源码副本的工程**（自建 `host/` 目录树）
  需同步这三个文件后重编 lib。
- **并发模式机入口收紧（T33 回流）**：`wifi_port.c` 的 `wifi_switch_mode()` 不再允许
  AP→STA 并发放行（单射频无 MCC 仅支持「STA 先连 → AP 后起」）。AP 在线时 `sta conn`
  在模式机入口即返回 -1（日志 `need exit first`），不再先置 APSTA、建拆并发 iface 后再由
  host `wlan_start_sta` 返回 -12。**平台侧必做动作**：自维护 `wifi_switch_mode()` 的平台树
  需同步删除 AP→STA 放行分支，否则仍会在 ap stop 收尾窗口暴露下述 tx 崩溃。
- **ap stop 收尾 tx 空指针崩溃修复（T33 回流）**：`fhost_tx_schedule()` 入队失败分支误把
  `desc->hdr` 当链表头调用 `aic_co_list_pop_front()`，返回 NULL 后
  `fhost_tx_desc_netbuf_free(NULL)` 解引用（MIPS `tlb-load badvaddr=0x38` + watchdog 复位）；
  改为 `aic_co_list_extract()` 摘除节点后释放。触发条件：tx 任务已 deinit（sema==NULL）时
  仍有帧入队（`wifi ap stop` 收尾窗口）。**平台侧必做动作**：更新 `host/` 源码或使用随包
  预编译库，勿保留旧 `lib/libaic8800_driver.a`。
- **P2P/STA/AP 启停循环 net_tx_buf 整池内存泄漏修复（D126FCR Luban-Lite 回流）**：
  `aicwf_net_deinit()` 的释放循环被 `#ifndef CONFIG_DRIVER_ORM` 整体编译剔除（`aic_cfg.h`
  定义了 ORM），而 `aicwf_net_init()` 分配循环（NET_TXBUF_CNT=64）无此保护——每次模式
  启停泄漏整池 64 块（~7.4KB/轮），P2P 循环压测 63~177 轮后堆耗尽崩溃（无 dump 静默/
  CPU Exception）。修复：恢复释放循环与局部声明，与 deinit 其余清理保持对称。
  **平台侧必做动作**：自维护 `platform/netif/netif_port.c` 的平台树需同步本修复（单文件、
  不涉及接口契约）。
- **wpa 停止/重启 sem 释放竞态 UAF 修复（D126FCR Luban-Lite 回流）**：waiter（连接/断开/
  WPS/P2P stop 等）与 WPA task 事件回调存在两类竞态——①waiter 先删 sem、晚到回调对已释放
  句柄 `signal`（`rt_sem_release` 读垃圾等待链表，Exception NO.5）；②回调经回调表继续写
  waiter 已返回的栈上 target（踩死栈槽位复用为 callee-saved 寄存器）。修复：新增
  `fhost_wpa_cb_mutex` 全局回调表锁，`event_process` 持锁快照回调表并调用回调；
  `target->sem` 所有权转移（回调取走并置 NULL，waiter 只删仍持有的）；全部 waiter 收尾
  统一为 `fhost_wpa_wait_event_release()`（持锁注销+按所有权删 sem），删除
  `fhost_wpa_wait_event_unregister()`。新增 `fhost_wpa_cb_lock_init()`（`fhost_init()`
  早期调用，失败降级为无锁等同旧行为）。
- **bus 唤醒失败未拦截（D126FCR 回流）**：`hal_co.c` 总线唤醒 `aicwf_sdio_bus_pwr_stctl()`
  失败时原实现忽略返回值继续走 SDIO 传输（sleep 态访问必败），现检查失败即返回 -1 上抛。
- **空扫描结果空指针取指崩溃修复（D126FCR 回流）**：`fhost.c` 扫描结果解析中
  `me_freq_to_chan_ptr()` 查频表未命中返回 NULL 后直接解引用 `scan->chan->band/freq`
  （崩溃 log `mtval=0`），现丢弃该条非法结果（不打印/不计数/不置 valid_flag）。
- **SAE/FT-SAE CONNECTED 兜底补全（T33 VELA 项补回流）**：`set_operstate(1)` 的开放网络
  通知兜底此前仅覆盖 `WPA_KEY_MGMT_NONE/WPA_NONE`，WPA2/WPA3 混合（SAE/FT-SAE）下 eapol
  `port_cb -> set_supp_port` 链不产生事件导致 `enable_network` 等 CONNECTED 超时拆链；
  现将 SAE/FT-SAE 纳入兜底。
- **首连失败阶段观测日志（D126FCR 回流）**：`driver_rwnx.c` FW 关联失败时 dump 拒绝码
  （`assoc reject status_code/resp_ie_len`）；`fhost_cntrl.c` 打印 `add_if` FW 实际分配
  的 vif 索引与 `external_auth_status` SAE 认证结果，便于区分失败发生在认证阶段还是关联
  阶段。
- **wpa 生命周期锁 + close 条件强杀（D126FCR Luban-Lite 回流，reset 共性）**：
  `fhost_wpa.c` 新增 `fhost_wpa_life_mutex` 生命周期互斥锁，串行化 `fhost_wpa_end()`
  完整执行期（含 TERMINATE/EXIT 5s+5s 等待窗口）与 close/teardown 路径的条件强杀——
  ① `fhost_wpa_end()` 改为加锁封装（锁等待 16s = end 自身 5s+5s+5s 收敛，超时放弃本次
  end 由调用方走 kill 路径，不与锁持有方并发）；② 新增 `fhost_wpa_cond_kill()`（先持锁
  等待在途 end 退出再判杀，wpa task 存活才杀 + 自杀守卫防 self-delete 留幽灵 task），
  `aic_wifi_close_drvier()` 在 `wait_all_task_suspend()` 前调用——消除「end 在途时
  teardown 挂起任务半途、remove_all 释放其引用资源（end/exit sema、cb_mutex）」的
  UAF/双重释放窗口。**平台侧必做动作**：自维护 `fhost_wpa.c` / `wifi_if.c` 的平台树需
  同步本修复；使用随包预编译库自动生效。
- **switch mode 状态预判守卫（D126FCR Luban-Lite 回流，reset 共性）**：`wifi_port.c`
  新增 `wifi_driver_op_allow()` 驱动操作就绪守卫（`chip_online` 掉电态 + `wifi_init_status`
  双条件，任一未就绪即拒绝并打 ERR 日志；RESET 自身恢复路径不受拦截）。调用点覆盖全部
  上层操作入口（与平台树一致）：`wifi_switch_mode()`、`wifi_port_sta.c`
  `app_wlan_sta_start/sta_stop/scan_start`、`wifi_port_ap.c`
  `app_wlan_bss_config/scan_channels_config`（原 `GetWiFiInitStat()` 单条件升级为联合守卫）、
  `wifi_port_p2p.c app_wlan_p2p_stop`（本基准无低功耗 `lp` CLI，该调用点守卫
  随低功耗命令线另行引入；D126FCR/dxx 基准线上已含）——杜绝 reset 闭环
  teardown/reinit 窗口内上层 start/stop/scan/p2p/lp 穿透访问已释放资源，以及 open 失败
  （如 `aic_wifi_open:fdrv fail`）后 wifi_mode 停留垃圾值（实测 `cur=1852403562`）导致
  后续全部 join 报 `switch mode failed` 的链路死锁。**平台侧必做动作**：自维护
  `wifi_switch_mode()` / sta/ap/p2p 操作入口的平台树需同步守卫（实现 + `wifi_port_priv.h`
  声明 + 各入口调用）。
- **wpa_states 枚举偏移修复（D126FCR Luban-Lite 回流）**：`wifi_port.c` 的
  `WPA_STATE_*` 宏表补 `WPA_STATE_INACTIVE=2` 并整体后移，严格对齐 host
  `defs.h::enum wpa_states`——漏项使 ASSOCIATED 之后全部偏移 1，`COMPLETED` 判定落在
  `GROUP_HANDSHAKE`，连接成功事件丢失。
- **TX msg push 失败立即收口（D126FCR Luban-Lite 回流，方案2/reset 共性）**：
  `rwnx_cmds.c` `cmd_mgr_queue()`/`cmd_mgr_llind()` 对 `rwnx_msg_push()` 返回值判错
  （SDIO error 等）——push 失败不再等 CFM，命令立即失败完成：摘链 + 置 `result=-5`，
  阻塞命令 signal 自身 sema（毫秒级返回而非硬等满 8s 超时），NONBLOCK 命令由发送方按
  `result!=0` 释放、defer push 失败时代为释放防泄漏；`push_failed` 时跳过
  WAIT_COMPLETE 快速出队优化防二次 `list_del`。失败经 cmd out 路径
  （`rwnx_msg.c` `aicwf_driver_unexcepted(0x100)`）统一触发复位闭环。

---

## 20261013（`gf5d2aef`）— 相对 `20261009`

### 一、平台侧必做动作

1. **D80N 型号：`msg_fc_bypass` 必须置 1**
   D80N 固件不维护 msg 通道 flow-control credit，若按流控路径发送，boot 序列会卡在首条
   `system_config`（表现为周期性 `msg fc:0` 重试，设备起不来）。
   - `port/inc/aic_chip_desc.h` 新增字段 `uint8_t msg_fc_bypass`（**缺省 0 = 流控 = 原行为**）；
   - 包内参考实现 `platform/fmac/aic_chip_desc_port.c` 已按型号正确填值（仅供 D80N 为 1）；
   - **自维护 chip_desc 数据表的平台**请同步该字段，D80N 条目置 1，其余型号保持 0。

2. **扫描结果结构变更（公开头，需用新头重编平台层）**
   `lib/include/drv_api/inc/wifi_api.h` 中 `wifi_ap_info_t`：
   - `ssid[32]` → `ssid[WIFI_MAX_SSID_LEN + 1]`（恒以 `'\0'` 结尾，修满 32 字节 SSID 拷贝越界 1 字节）；
   - 新增 `ssid_len`（SSID 实际字节数，隐藏 AP = 0）与 `auth_mode`（新枚举 `aic_wifi_auth_mode_e`）。
   → `wifi_ap_list_t` 的布局与 `sizeof` 随之变化；**平台层与自备该结构副本的工程必须用新头重编**
   （混用新旧头会出现内存错位）。

3. **平台层必须提供 `aicwf_dbg_snprintf`**
   host 预编译库直接引用该平台符号（`port/inc/plat_port.h` 声明、`platform/hal/plat_port.c` 实现，
   强符号、无弱符号兜底）。
   - 使用包内 `plat_port.c` 的工程无需改动；
   - **整体替换/重写过 `plat_port.c` 的工程**须保留该函数，否则最终链接报
     `undefined reference to 'aicwf_dbg_snprintf'`。

4. **AT 响应输出通道变化**
   参考实现 `aicwf_ATRESP()` 改经 AIC 调试日志输出（`DBG_APP_INF`，串口抓包只采集 `[AIC][*]`）。
   若平台依赖原控制台输出（如 RT-Thread `rt_kprintf`），请在该函数内自行追加。

5. **GPIO 触发接口改为 id→pin 映射表**
   `aicwf_plat_gpio_trigger()`：`DRV_TRG_*` 逻辑触发 id 与板级引脚（物理概念）解耦，平台只需维护
   映射表并实现 `[PLATFORM]` 标注处的实际输出调用。

6. **SDIO 默认值可覆盖（`port/inc/sdio_port.h`）**
   `CONFIG_RXTASK_INSDIO_DEFAULT` / `CONFIG_RX_POLLING_DEFAULT` 等默认值已加 `#ifndef` 包裹，
   可用 `-D` 正常覆盖。默认值为 **0（独立 RX task；中断驱动）**，轮询模式非必要不启用。

7. **使用 CMake 集成的工程**
   本版将 CMake 清单/门控与 Makefile 对齐并显式化开关：`AIC_FEATURE_PLT`（默认 0）、
   `AIC_FEATURE_P2P`（默认 1）、`AIC_BUILD_MBEDTLS_PORT`（默认 1）、`AIC_FEATURE_BT`（默认 0）、
   `AIC_HOST_BT_DRIVER`（默认 1）、`AIC_MBEDTLS_FWD_EXAMPLE`；同时修复引用模式下 BT 平台层与
   HCI 传输宏缺失、全新 configure 时 P2P 源码被静默丢弃等问题。默认行为与旧版有差异，可按需 `-D` 固定。

### 二、功能修复

- **D80N**：msg 通道免流控（修 boot 卡死）；chipmatch 失败时终止初始化并释放资源，避免后续异常。
- **D80N STA 信息查询**：恢复 `chip_desc` 的 `sta_info_more_info = 1`，`mm_get_sta_info_req`
  变长打包与固件消息格式重新对齐。
- **隐藏 AP 连接**：`max_scan_ssids` 由 1 提升到 3（wpa 仅在 `max_ssids > 1` 时才下发定向 SSID，
  原值使 `scan_ssid` 配置失效，隐藏 AP 永不被发现 → 连接超时）；连接配置追加 `scan_ssid 1`。
- **WEP 连接回退**：`OPEN|SHARED` 组合优先尝试 OPEN，认证被拒（status 13 / 不支持该算法）时正确
  剔除 OPEN 回退到 SHARED；修对端不回 status 13 时卡在 shared 交换、无法回退的连接失败。
- **扫描列表隐藏 SSID 占位**：修首条隐藏 AP 只拷贝 1 字节、以及隐藏标志跨条目粘滞的问题。
- **链路关闭竞态**：`link_close` 关 fd 前清空各 vif 指向该链路的 socket 引用；两处迟到事件断言改为
  丢弃并记日志（修 wep/wps 循环、teardown 竞态下的崩溃）。
- **越界修复**：满 32 字节 SSID 拷贝越界 1 字节；`getscan` 写 `ap_info[64]` 越界；
  AT 扫描输出 `index[32]` 栈越界。
- **日志级别**：无匹配命令的 e2a 消息由 ERR 降为 VRB（扫描结果、survey 等 IND 走此路径属正常）。

### 三、构建与交付

- `docs/aic8800-release-adaptation`：补充 `plat_port.c` 必加依据与 `platform_config.mk` 关键项说明；
  `BUILD.md` 增补 CMake 开关表。

---

## 20261009（`gcb27c2b`）— 相对 `20260929`

### 一、平台侧必做动作

1. **平台层必须提供 `aicwf_dbg_snprintf`（本版起）**
   host 侧格式化输出统一收敛到平台 porting 接口（删除 `#define aicwf_dbg_snprintf snprintf` 宏遮蔽
   与裸 libc 调用），因此 `fhost.o` / `wlan_if.o` / `fhost_cntrl.o` 均引用该平台符号。
   用包内 `plat_port.c` 即可；**整体替换过 `plat_port.c` 的工程须补该实现**，否则链接失败。

2. **模式设置 API 迁移**：platform 层 13 处 `aic_wifi_set_mode()` → 公开 API `aic_wifi_mode_set()`。

3. **版本串锚点**：锚点文件中的 commit 若不可解析，版本串将正确降级为 HEAD（此前不校验存在性）。

4. **`platform_config.mk`（RISC-V）**：补 `CFLAGS_ARCH_RELEASE`；此前该变量为空会编出 rv64 目标库，
   与 SDK 的 rv32 库链接出现 ABI 冲突。

5. **SDIO 默认值**：`port/inc/sdio_port.h` 默认值加 `#ifndef` 包裹（可用 `-D` 覆盖）。

6. **CMake 集成（如使用）**：清单/门控与 Makefile 对齐，详见下方「功能修复」与上一节第 7 条。

### 二、功能修复

- **隐藏网络扫描列表**：修 `wlan_if_getscan` 隐藏 SSID 占位逻辑反置与标志粘滞。
- **WEP / 隐藏网络连接**：WEP `OPEN|SHARED` 优先 OPEN 并支持回退；连接配置追加 `scan_ssid 1`。
- **链路 teardown 竞态**：`link_close` 清理 socket 引用 + 迟到事件断言改丢弃。
- **macif 发送队列**：fire-and-forget 判据通用化（CFM 无人消费即发完即焚），避免固件不回 CFM 时
  命令队列泄漏；`ME_TRAFFIC_IND_REQ` 恢复 `reqcfm` 原始语义。
- **BLE 固件加载**：ext_patch2 灌包判据按表内 id（修第二条 ext patch 漏灌）；新增 `DBG_BT_*` 日志模块。
- **RTOS 端口**：任务状态判据改用 RTOS 原生状态值（修 AP stop 卡死）。

### 三、构建与交付

- 顶层 `AIC_BUILD_MBEDTLS_PORT` 统一默认值并透传到子构建；`lib` 目标接入源清单↔归档自动对账
  （`check-src-coverage`，缺对象即报错）。
- 源-归档对账脚本支持 IAR `iarchive --toc`、`@响应文件`、路径含空格。
- CMake：mbedtls port 源漏列、`wifi_port_plt.c` 门控、`plat_port.c` 口径、引用模式 SDIO-only 声明等
  与 Makefile 对齐；`docs/aic8800-release-adaptation` 同步更新。

---

## 20260929（`g0e6ddbe`）— 记录起点

本版本作为本变更记录的起始基线，内容以该版交付包为准。此后所有版本变更按上文体例追加。
