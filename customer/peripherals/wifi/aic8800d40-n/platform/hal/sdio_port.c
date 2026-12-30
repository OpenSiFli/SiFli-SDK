/*
 * Copyright (C) 2018-2024 AICSemi Ltd.
 *
 * All Rights Reserved
 *
 * SPDX-License-Identifier: Apache-2.0
 */

//-------------------------------------------------------------------
// Driver Header Files
//-------------------------------------------------------------------
// ==========================================================================
// [AIC8800-PORT][SiFli] SDIO/MMC subsystem -> SiFli SDK RT-Thread SDIO framework
//   Baseline targets TI mmcsd_core; SiFli SDK uses RT-Thread SDIO (drivers/sdio.h).
// ==========================================================================
#include <rtthread.h>
#include "mem_section.h"         /* L2_NON_RET_BSS_SECT: SDIO buffer pool in PSRAM */
#include <drivers/sdio.h>        /* rt_sdio_function/rt_sdio_driver + sdio_io_xxx / sdio_register_driver / sdio_enable_func / sdio_attach_irq */
#include <drivers/mmcsd_core.h>  /* MMC/SD core */
#include <drivers/mmcsd_card.h>  /* rt_mmcsd_card + SDIO_MAX_FUNCTIONS */
#include "sdio_api.h"            /* Driver host-API (lib/include/drv_api/inc, already in CPPPATH) */
#include "sys_api.h"             /* Driver host-API */

// ==========================================================================
// [AIC8800-PORT][SiFli] Type shim: TI-mmcsd names -> RT-Thread SDIO names
//   Struct members (func: num/card/manufacturer/product/func_code/max_blk_size/
//   cur_blk_size; card: host/cis/cccr/sdio_function[]/sdio_function_num;
//   driver: name/probe/remove/id) and function names (sdio_register_driver/sdio_enable_func/
//   sdio_io_readb/writeb/sdio_attach_irq/sdio_io_rw_extended_block) are identical,
//   only the top-level type names differ, so macro bridging avoids renaming 47 sites
//   and the regressions that would bring. SDIOM_MAX_FUNCS is 3 in aic_sdio_types.h (driver internal bound); no mapping needed.
// ==========================================================================
#define sdio_func       rt_sdio_function
#define mmcsd_card      rt_mmcsd_card
#define sdio_driver_t   rt_sdio_driver
#define sdio_device_id  rt_sdio_device_id
#define sdio_irq_h_t    rt_sdio_irq_handler_t   /* replaces the line~433 fallback typedef */

/* [AIC8800-PORT][SiFli] aic_sdio_* pass-through wrappers (static inline) are defined in
 * the "Driver functions define" section below, but aicwf_sdio_drv_register /
 * __aicwf_sdio_enable_function call them above; GCC14 errors on implicit decl followed by a static def. */
static inline int aic_sdio_register_driver(struct sdio_driver_t *drv);
static inline int aic_sdio_enable_func(struct sdio_func *func);
// ==========================================================================
// [PLATFORM] The headers below are internal to the AIC project and normally need no changes
// ==========================================================================
#include "sdio_port.h"
#include "plat_port.h"
#include "rtos_port.h"
#include <errno.h>
#include "aic_log.h"
#include "aic_co_math.h"

#ifndef EREMOTEIO
    #define EREMOTEIO 121
#endif

/* hal_co.h depends on host internal headers; only the required functions are declared */
extern void aicwf_hal_func_release_set(int value);
extern uint8_t aicwf_hal_func_release_get(void);
extern void aicwf_hal_flag_tx_set(bool value);
#ifdef CONFIG_OOB
    #include "aic_chip_desc.h" /* aic_chip_desc_chipid_get / AIC_CHIP_ID_xxx (OOB table selection) */
    /* ==========================================================================
    * OOB (Out-Of-Band) interrupt — fully owned by the platform layer; the host layer
    * has no OOB concept (mirrors the Linux aic8800_bsp layering: FW patch table and
    * task/semaphore all live in the platform). State is defined here (used by the
    * aic_sdio_rx_recheck / aicwf_sdio_irq_hdl gates); table/download/task code is in the OOB section at the end.
    * ========================================================================== */
    static uint8_t sdio_oob_enabled;
    /* Whether the OOB FW patch was applied successfully (stage A result flag, stage B criterion) */
    static uint8_t sdio_oob_fw_configured;
    /* OOB holds no separate semaphore/task: the GPIO interrupt reuses the in-band
    * RX consumer (signals sdio_dev.sdio_rx_sema when config_rxtask_insdio=0), so two
    * consumers never compete for the same SDIO FIFO. */
#endif /* CONFIG_OOB */

/* ==========================================================================
 * [PLATFORM] SDIO Bus Abstraction Layer — Platform Porting Notes
 *
 * This file is the SDIO bus bridge between the AIC8800 driver and the target RTOS/SDK.
 * When porting, change only the platform-specific functions and data structures
 * marked [PLATFORM] at the top and leave the host logic above them untouched (host/driver/layer_common/src/sdio_co.c).
 *
 * ---- Standard SDIO card scan / enumeration flow (done by the platform MMC/SDIO core; this file consumes the result) ----
 * The standard sequence for a host to identify an SDIO card is as follows (performed before the platform MMC/SDIO probe):
 *   CMD0  GO_IDLE_STATE       Reset the card to idle
 *   CMD8  SEND_IF_COND        Query voltage/interface conditions, distinguish SD from SDIO
 *   CMD5  IO_SEND_OP_COND     SDIO-specific: query IO capability (voltage/function count/ready),
 *                             equivalent to ACMD41 for SD cards
 *   CMD3  SEND_RELATIVE_ADDR  Get the RCA (relative card address)
 *   CMD7  SELECT_CARD         Select the card by RCA; CMD52/CMD53 on function 0 work afterwards
 *
 * ---- Function mapping after card scan ----
 * An SDIO card has Function 0..7, where:
 *   Function 0 is the mandatory common control function, carrying CCCR + FBR + CIS:
 *     CCCR (Card Common Control Registers): common control area, with I/O capability/interrupt enable (IEN/IENM)
 *     FBR  (Function Basic Registers): per-function interface code/block size/capability
 *     CIS  (Card Information Structure): vendor/product ID (VID/PID)
 *   Function 1..7 are optional I/O functions (AIC8800 usually has WiFi on Function 1; DC/DW have another Function 2)
 * In __aicwf_aic_drv_init() this file maps the platform function list to
 * sdio_function_local[] by func->num, and the host later accesses them via FUNC_0/FUNC_1/FUNC_2.
 *
 * ---- CMD52 / CMD53 ----
 *   CMD52 (IO_RW_DIRECT): single-byte register access, used to read CCCR/FBR, enable I/O and set up interrupts.
 *     Wrapped here as aicwf_sdio_readb_cmd52* / aicwf_sdio_writeb_cmd52*.
 *   CMD53 (IO_RW_EXTENDED): block/byte burst access, used for firmware download and data transfer.
 *     Wrapped here as aicwf_sdio_readsb / aicwf_sdio_writesb / aicwf_sdio_writesb_msg.
 *
 * ---- Interrupt configuration ----
 *   SDIO IRQ is controlled jointly by IENM (Int Enable Master) in CCCR and IEN (Int Enable) of each function.
 *   During probe this file always declares host support for SDIO IRQ (MMCSD_SUP_SDIO_IRQ); at runtime it
 *   is enabled/disabled via aicwf_sdio_isr(en), decoupled from whether RX is polled
 *   (aicwifi_sdio_rxdata_mode).
 *
 * ---- Platform-specific functions (need adaptation when porting) ----
 *   The following functions depend directly on the platform MMC/SDIO subsystem API and are the porting focus:
 *     __aicwf_aic_drv_init / __aicwf_aic_dev_remove (probe/remove callbacks)
 *     aicwf_sdio_drv_register (driver registration)
 *     aicwf_sdio_claim_host / aicwf_sdio_release_host (host mutex)
 *     __aicwf_sdio_enable_function (function enable)
 *     aicwf_mmc_enable_isr (ISR enable)
 *     aic_sdio_io_rw_extended_block / aic_sdio_io_readb / aic_sdio_io_writeb (CMD52/53 low level)
 *     aic_sdio_register_driver / aic_sdio_enable_func (driver/function registration)
 *     aicwf_sdio_claim_irq / aicwf_sdio_release_irq (IRQ registration)
 *     aicwf_sdio_readsb / aicwf_sdio_writesb / aicwf_sdio_writesb_msg (CMD53 bulk transfer)
 *     __aicwf_sdio_get_func0 / __aicwf_sdio_f0_readb / aicwf_sdio_f0_writeb (Function 0 access)
 *   The rest — func_init / interrupt_init / set_block_size etc. — is driver logic on the wrappers above and generally needs no change.
 * ========================================================================== */

/* Runtime chipmatch globals + getter — placed outside CONFIG_SDIO_SUPPORT so that
 * non-SDIO builds (e.g. USB) still link this symbol (AICWF_CHIPID_UNMATCHED = no match).
 * aicwf_get_chipid() in wifi_if.c prefers the runtime match through this interface. */
uint16_t g_runtime_chipid = AICWF_CHIPID_UNMATCHED;
uint16_t g_runtime_vid = 0;
uint16_t g_runtime_pid = 0;

/* [PLATFORM][RAM] SDIO RX/TX buffer pool: placed in PSRAM, not on the SRAM system heap
 *   RX:         40 x 2048B = 80KB (+64B for cache line alignment)
 *   TX aggr:    16 x 1548B = 24KB (+64B)
 * The driver lets the platform provide RX/TX buffers statically (sdio_def.h:
 * rx_buf_pool_mem / tx_aggr_buf_mem); memory attributes are platform-defined and
 * the driver does not free them on deinit. In PSRAM this frees about 105KB of SRAM,
 * avoiding heap-exhaustion failures when starting threads such as fhost wlanrx.
 * Section mapping: .l2_non_ret_bss_* -> .RW_PSRAM_NON_RET (> PSRAM, requires BSP_USING_PSRAM).
 * Must be assigned before aicwf_sdio_host_init(); this chipmatch getter is the only platform callback before host init, later changes are ignored. */
#define AIC_SDIO_RX_BUF_CNT     40
#define AIC_SDIO_TX_AGGR_CNT    16
#define AIC_SDIO_RX_POOL_SIZE   (AIC_SDIO_RX_BUF_CNT * 2048 + 64)
#define AIC_SDIO_TX_POOL_SIZE   ((1500 + 44 + 4) * AIC_SDIO_TX_AGGR_CNT + 64)

L2_NON_RET_BSS_SECT_BEGIN(aic_sdio_pool)
L2_NON_RET_BSS_SECT(aic_sdio_pool, ALIGN(32) static uint8_t aic_sdio_rx_pool[AIC_SDIO_RX_POOL_SIZE]);
L2_NON_RET_BSS_SECT(aic_sdio_pool, ALIGN(32) static uint8_t aic_sdio_tx_pool[AIC_SDIO_TX_POOL_SIZE]);
L2_NON_RET_BSS_SECT_END

uint16_t aicwf_get_runtime_chipid(void)
{
#ifdef CONFIG_SDIO_SUPPORT
    extern struct aic_sdio_dev sdio_dev;   /* defined in the CONFIG_SDIO_SUPPORT section of this file */

    aic_sdio_rx_buf_config(&sdio_dev, AIC_SDIO_RX_BUF_CNT);
    aic_sdio_tx_aggr_config(&sdio_dev, AIC_SDIO_TX_AGGR_CNT);
    sdio_dev.rx_buf_pool_mem  = aic_sdio_rx_pool;
    sdio_dev.rx_buf_pool_size = sizeof(aic_sdio_rx_pool);
    sdio_dev.tx_aggr_buf_mem  = aic_sdio_tx_pool;
    sdio_dev.tx_aggr_buf_size = sizeof(aic_sdio_tx_pool);
#endif
    return g_runtime_chipid;
}

#ifdef CONFIG_SDIO_SUPPORT

uint32_t  SDIO_DEVICEID = 0xc18d;   // 8800DC/DW/DL  // wait for using.

//-------------------------------------------------------------------
// Driver Variables define
//-------------------------------------------------------------------
int msgcfm_poll_en = 1;
uint8_t sdio_unexcept_test = 0;
struct aic_sdio_dev sdio_dev = {0,};

/* Runtime-configurable SDIO behavior flags (see sdio_port.h) */
uint8_t config_rxtask_insdio = CONFIG_RXTASK_INSDIO_DEFAULT;
uint8_t config_irq_sus = CONFIG_IRQ_SUS_DEFAULT;
//sdio rxdata mode
unsigned char aicwifi_sdio_rxdata_mode = CONFIG_RX_POLLING_DEFAULT;
static bool aicwifi_sdio_irq_registered;

// sdio rx recheck (software fallback for lost interrupts): 1 = probe the RX
// pending count after each CMD53 transfer, signal sdio_rx_sema if non-zero (see aic_sdio_rx_recheck)
#ifndef CONFIG_SDIO_RX_RECHECK_DEFAULT
    #define CONFIG_SDIO_RX_RECHECK_DEFAULT 0
#endif
unsigned char aicwifi_sdio_rx_recheck = CONFIG_SDIO_RX_RECHECK_DEFAULT;
// [PLATFORM] sdio_func / SDIOM_MAX_FUNCS are defined by the platform SDIO headers
// TODO: [AIC8800-PORT] verify the platform struct sdio_func member names match
struct sdio_func *sdio_function_local[SDIOM_MAX_FUNCS];

/* Platform ADMA Variables Import */
static void (*host_sdio_irq_cb)(void);


//-------------------------------------------------------------------
// Driver Import functions
//-------------------------------------------------------------------
/* Platform functions */
#define DRV_NAME "AIC8800D"
#define DEVICE_FUNC_CODE    0x07

/* SDIO device ID table — selects the chip family ID based on AIC_CHIP_MODEL
 *
 * Note: sdio_register_driver() in this RT-Thread platform (sdio.c:1360-1386) matches
 * only driver->id[0] once and never walks the whole table; sdio_match_card() (sdio.c:1319)
 * compares id->product with sdio_function[n]->product (MANFID from the function CIS),
 * but AIC8800's MANFID lives in the common CIS, not the function CIS, so that field is 0.
 * The binding product must therefore be 0; the real chip model is resolved at runtime
 * by aicwf_sdio_chipmatch() during probe using card->cis.manufacturer/product, not by this table to tell D40N from D80N. */
static struct sdio_device_id aic_sdio_ids[] =
{
#if defined(CONFIG_AIC8800D80) || defined(CONFIG_AIC8800D80N)
    /* D80 family: D80 / D80N / D80LN / D80WN / D40N / D40LN / D40WN / D80X2 */
    {DEVICE_FUNC_CODE, SDIO_VENDOR_ID_AIC8800D80, 0},
#elif defined(CONFIG_AIC8800DLN)
    /* DL-N (VID 0xc8a1 / PID 0x7081); the binding product stays 0, see the note above */
    {DEVICE_FUNC_CODE, SDIO_VENDOR_ID_AIC8800DLN, 0},
#elif defined(CONFIG_AIC8800DC) || defined(CONFIG_AIC8800DW)
    {DEVICE_FUNC_CODE, SDIO_VENDOR_ID_AIC8800DC,  0},
#elif defined(CONFIG_AIC8800D)
    {DEVICE_FUNC_CODE, SDIO_VENDOR_ID_AIC8801,    0},
#endif
};

// [PLATFORM] sdio_driver_t is defined by the platform SDIO subsystem
// TODO: [AIC8800-PORT] verify the platform struct sdio_driver_t members (.probe/.remove/.name/.id)
struct sdio_drv_priv
{
    struct sdio_driver_t wifi_drv;
    int drv_registered;
};
// [PLATFORM] mmcsd_card is defined by the platform MMC/SD subsystem
// TODO: [AIC8800-PORT] replace with the platform's MMC/SD card abstraction type
static rt_int32_t __aicwf_aic_drv_init(struct mmcsd_card *card);
static rt_int32_t __aicwf_aic_dev_remove(struct mmcsd_card *card);

/* Runtime chipmatch forward declaration — defined at the end of the file, must be
 * visible before __aicwf_aic_drv_init. Unlike the source project (ESP-IDF) which reads VID/PID
 * via the FBR, this platform (TI mmcsd_core) already parses the CIS at probe and fills card->cis.manufacturer/product. */
static int aicwf_sdio_chipmatch(uint16_t vid, uint16_t pid);

/* Forward declaration of the SDIO RX lost-interrupt fallback probe — defined later
 * (Platform SDIO I/O Wrappers section), but the three CMD53 entry points aicwf_sdio_readsb /
 * writesb / writesb_msg call it earlier, so declare it first. Without it the earlier calls
 * create implicit non-static prototypes that conflict with the later static definition;
 * GCC14 treats this as an error (clang too), only old arm-none-eabi gcc warnings let it pass. */
static void aic_sdio_rx_recheck(void);

static struct sdio_drv_priv sdio_drvpriv =
{
    .wifi_drv.probe = __aicwf_aic_drv_init,
    .wifi_drv.remove = __aicwf_aic_dev_remove,
    .wifi_drv.name = (char *)DRV_NAME,
    .wifi_drv.id = aic_sdio_ids,
};

/**
 * @brief SDIO driver probe callback: initialize when an SDIO card is inserted
 *
 * Records each SDIO function's information and decides from the configuration whether to enable SDIO interrupt mode.
 *
 * @param card MMC/SDIO card structure
 * @return 0=success
 */
// [PLATFORM] mmcsd_card and its members (cccr/cis/sdio_function/host/flags) come from platform MMC
// TODO: [AIC8800-PORT] replace with the platform MMC/SDIO hotplug callback and adapt struct member names
//   - card->cccr.sdio_version  -> platform SDIO version
//   - card->cis.manufacturer   -> platform CIS vendor ID
//   - card->sdio_function[i]   -> platform SDIO function array
//   - card->host->flags |= MMCSD_SUP_SDIO_IRQ -> platform SDIO interrupt enable flag
static rt_int32_t __aicwf_aic_drv_init(struct mmcsd_card *card)
{
    uint8_t i, num, func_idx;

    DBG_SDIO_VRB("====>__aicwf_aic_drv_init():sdio_version:%d,manufacturer:0x%04x,product:0x%04x\r\n", card->cccr.sdio_version, card->cis.manufacturer, card->cis.product);

    /* SDIO behavior switch snapshot at probe (runtime values can be overridden by the
     * platform/CLI later; this prints the values in effect when probe runs):
     *   config_rxtask_insdio     = 1: RX runs in the SDIO interrupt context; 0: dedicated RX task
     *   config_irq_sus           = 1: re-enable the SDIO IRQ after each RX round
     *   aicwifi_sdio_rxdata_mode = 1: RX polling mode; 0: interrupt driven */
    DBG_SDIO_INF("sdio cfg: rxtask_insdio=%d, irq_sus=%d, rxdata_mode=%d\r\n",
                 config_rxtask_insdio, config_irq_sus, aicwifi_sdio_rxdata_mode);

    // Initialize the local function list to NULL
    for (i = 0; i < SDIOM_MAX_FUNCS; i++)
        sdio_function_local[i] = NULL;

    /* RT-Thread sdio_function[] layout: [0] is func0 and the real I/O functions are
     * [1..sdio_function_num]; sdio_function_num excludes func0 (consistent with
     * sdio_match_card's while (num <= card->sdio_function_num)). Valid indices are the
     * closed interval 0..num; i < num would drop the last I/O function, leaving
     * sdio_function_local[FUNC_1] NULL and asserting (func != RT_NULL) in later IRQ attach/detach. */
    num = card->sdio_function_num;
    if (num > SDIOM_MAX_FUNCS - 1)
        num = SDIOM_MAX_FUNCS - 1;

    for (i = 0; i <= num; i++)
    {
        struct sdio_func *f = card->sdio_function[i];
        if (f == NULL)
        {
            DBG_SDIO_WRN("__aicwf_aic_drv_init(): function slot %d is NULL, skip\n", i);
            continue;
        }
        func_idx = f->num;
        if (func_idx >= SDIOM_MAX_FUNCS)
        {
            DBG_SDIO_ERR("__aicwf_aic_drv_init(): func->num=%d out of range, skip\n", func_idx);
            continue;
        }
        sdio_function_local[func_idx] = f;
        DBG_SDIO_INF("[%d]:%x %x\n", f->num, f->manufacturer, f->product);
        DBG_SDIO_INF("__aicwf_aic_drv_init():func:%d,maxblksize:%d,curblksize:%d\r\n", f->num, f->max_blk_size, f->cur_blk_size);
    }

    /* SDIO IRQ is a standard capability; always declare support to the platform
     * MMC/SDIO core. Runtime enable/disable is done by aicwf_sdio_isr(), decoupled from polling. */
    card->host->flags |= MMCSD_SUP_SDIO_IRQ;

    /* Runtime chipmatch — the platform already parsed the CIS at probe, so take card->cis.manufacturer/product
     * directly. The source project (ESP-IDF) read the raw CIS via aicwf_sdio_read_fbr_vid_pid(); this
     * platform (TI mmcsd_core) already parsed it, so no FBR re-read is needed; the result goes to g_runtime_chipid for wifi_if.c. */
    {
        uint16_t vid = (uint16_t)card->cis.manufacturer;
        uint16_t pid = (uint16_t)card->cis.product;
        int chipid = aicwf_sdio_chipmatch(vid, pid);
        g_runtime_vid = vid;
        g_runtime_pid = pid;
        /* chipmatch returns -1 on failure; AIC8801 legitimately matches 0, so 0 cannot mean unmatched */
        g_runtime_chipid = (chipid < 0) ? AICWF_CHIPID_UNMATCHED : (uint16_t)chipid;
        DBG_SDIO_INF("[chipmatch] VID=0x%04X, PID=0x%04X -> chipid=%d\n", vid, pid, g_runtime_chipid);
    }

    return 0;
}

/**
 * @brief SDIO driver remove callback: clean up when the SDIO card is removed
 * @param card MMC/SDIO card structure
 * @return 0=success
 */
static rt_int32_t __aicwf_aic_dev_remove(struct mmcsd_card *card)
{
    DBG_SDIO_INF("====>__aicwf_aic_dev_remove()\n");
    return 0;
}

/**
 * @brief Register the AIC SDIO driver with the SDIO subsystem
 * @return registration result, 0=success
 */
int aicwf_sdio_drv_register(void)
{
    int err;

    /* [PLATFORM] One-shot SDIO configuration window — must complete before driver registration / host init.
     * Clear sdio_dev first so the buffer parameters fall back to the driver defaults
     * (rx_buf_count = SDIO_RX_BUF_COUNT_DEFAULT,
     *  max_aggr_txpkt_cnt = MAX_AGGR_TXPKT_CNT).
     *
     * This is the only place sdio_dev is cleared: aic_wifi_open() on the host side no
     * longer memsets (which would wipe the platform configuration written here); on
     * reopen (without re-registering), each deinit nulls the semaphore/buffer pointers,
     * host init reassigns chipid/sdio_reg etc., and the probe callback clears
     * sdio_function_local[]. So the platform configuration only needs writing once here.
     *
     * To customize, assign directly after this block (or call aic_sdio_rx_buf_config /
     * aic_sdio_tx_aggr_config, which are equivalent); static data buffers are also hooked
     * up here (management structures such as nodes need no configuration, the driver allocates them).
     * These parameters take effect only once in aicwf_sdio_buf_init / aicwf_sdio_tx_init; changes after host init are ignored. */
    aicwf_rtos_memset(&sdio_dev, 0, sizeof(sdio_dev));
    /* Platform customization example (baseline keeps defaults, no configuration needed):
     *   sdio_dev.rx_buf_count       = 48;
     *   sdio_dev.max_aggr_txpkt_cnt = 32;
     * Static buffer example (capacity formula in the struct aic_sdio_dev field comments):
     *   static uint8_t rx_pool[48 * 2048 + 64] __attribute__((aligned(64)));
     *   sdio_dev.rx_buf_pool_mem  = rx_pool;
     *   sdio_dev.rx_buf_pool_size = sizeof(rx_pool); */

    err = aic_sdio_register_driver(&sdio_drvpriv.wifi_drv);

    DBG_SDIO_INF("====>aicwf_sdio_drv_register():ret:%d\n", err);

    return err;
}

void aicwf_sdio_claim_host(uint32_t func_num);
void aicwf_sdio_release_host(uint32_t func_num);

/**
 * @brief Enable the specified SDIO function (internal implementation)
 * @param index SDIO function index
 * @return 0=success, -1=failure
 */
static int __aicwf_sdio_enable_function(uint8_t index)
{
    int ret = 0;

    aicwf_sdio_claim_host(index);
    ret = aic_sdio_enable_func(sdio_function_local[index]);
    aicwf_sdio_release_host(index);
    if (ret != 0)
    {
        DBG_SDIO_ERR("aic_sdio_enable_func fail:%d!!\n", ret);
        return -1;
    }

    return 0;
}

/**
 * @brief Enable/disable the MMC SDIO interrupt
 * @param enable 1=enable, 0=disable
 */
// [PLATFORM] func->card->host->ops->enable_sdio_irq is a deep platform MMC layer access
// TODO: [AIC8800-PORT] replace with the platform's SDIO interrupt enable/disable API
static void aicwf_mmc_enable_isr(int32_t enable)
{
    struct sdio_func *func = NULL;
    uint8_t i;

    // Find the first valid function to access card->host
    for (i = 0; i < SDIOM_MAX_FUNCS; i++)
    {
        if (sdio_function_local[i] != NULL)
        {
            func = sdio_function_local[i];
            break;
        }
    }

    if (!func || (enable && aicwifi_sdio_rxdata_mode))
        return;

    func->card->host->ops->enable_sdio_irq(func->card->host, enable);
}


//-------------------------------------------------------------------
// Driver Macros Functions
//-------------------------------------------------------------------
#define SDIO_PRE_OP() {\
    if(!(wifi_chip_status_get()))\
        return -1;\
}

#define SDIO_PRE_OP_B() {\
    if(!(wifi_chip_status_get()))\
        return false;\
}

#define SDIO_PRE_OPV(v) {\
    if(!(wifi_chip_status_get()))\
    {\
        *v=-1;\
        return;\
    }\
}

#define SDIO_PRE_OPVR(v) {\
    if(!(wifi_chip_status_get()))\
    {\
        *v=-1;\
        return 1;\
    }\
}

#define SDIO_WR_FAIL(ret){\
    if(ret) {\
        sdio_dev.wr_fail++;\
    }\
    else\
        sdio_dev.wr_fail = 0;\
    if(sdio_dev.wr_fail > 15)\
    {\
        aicwf_driver_unexcepted(0x04);\
    }\
}


#define SDIO_ANY_ID (~0)


//-------------------------------------------------------------------
// Driver functions define
//-------------------------------------------------------------------
/* ==========================================================================
 * Platform SDIO I/O Wrappers — implemented by the platform
 *
 * The aic_-prefixed functions below wrap platform-specific low-level SDIO operations.
 * When porting to a new RTOS/SDK platform, replace the bodies with calls to the corresponding platform SDIO APIs.
 *
 * The current implementation passes straight through to the platform SDK sdio_* APIs and only serves as a reference example.
 * ========================================================================== */

static inline int aic_sdio_io_rw_extended_block(struct sdio_func *func,
        int write, unsigned int addr, int incr_addr, uint8_t *buf, int blk_cnt)
{
    // TODO: [AIC8800-PORT] replace with the platform SDIO CMD53 block read/write API
    return sdio_io_rw_extended_block(func, write, addr, incr_addr, buf, blk_cnt);
}

static inline uint8_t aic_sdio_io_readb(struct sdio_func *func,
                                        unsigned int addr, int *err_ret)
{
    // TODO: [AIC8800-PORT] replace with the platform SDIO CMD52 byte read API
    /* [AIC8800-PORT][SiFli] SDK sdio_io_readb takes err as rt_int32_t* (=long*), while
     * err_ret is int*; both are 4B wide on ARM32, so cast explicitly to silence the GCC14 incompatible-pointer error */
    return sdio_io_readb(func, addr, (rt_int32_t *)err_ret);
}

static inline int aic_sdio_io_writeb(struct sdio_func *func,
                                     unsigned int addr, uint8_t val)
{
    // TODO: [AIC8800-PORT] replace with the platform SDIO CMD52 byte write API
    return sdio_io_writeb(func, addr, val);
}

static inline int aic_sdio_register_driver(struct sdio_driver_t *drv)
{
    // TODO: [AIC8800-PORT] replace with the platform SDIO driver registration API
    return sdio_register_driver(drv);
}

static inline int aic_sdio_enable_func(struct sdio_func *func)
{
    // TODO: [AIC8800-PORT] replace with the platform SDIO function enable API
    return sdio_enable_func(func);
}

static inline int aic_sdio_attach_irq(struct sdio_func *func,
                                      sdio_irq_h_t handler)
{
    // TODO: [AIC8800-PORT] replace with the platform SDIO interrupt registration API
    return sdio_attach_irq(func, handler);
}

static inline int aic_sdio_detach_irq(struct sdio_func *func)
{
    // TODO: [AIC8800-PORT] replace with the platform SDIO interrupt release API
    return sdio_detach_irq(func);
}

/* AIC driver sdio base functions */
// [PLATFORM] the sdio_irq_h_t type is defined by the platform SDIO subsystem
// TODO: [AIC8800-PORT] if the platform headers already provide this typedef, this line can be removed
// currently kept as a fallback definition, depending on the platform struct sdio_function
/* [AIC8800-PORT][SiFli] fallback typedef disabled: sdio_irq_h_t already comes from the
 * top-level compatibility macro = rt_sdio_irq_handler_t (from SDK mmcsd_card.h); re-typedefing would conflict */
// typedef void (sdio_irq_h_t)(struct sdio_function *);
/**
 * @brief Lock the SDIO host (bus mutex)
 * @param func_num SDIO function number (currently unused)
 */
void aicwf_sdio_claim_host(uint32_t func_num)
{
    (void)func_num;
    //aic sdio wr use onwer thread lock .
    //mmcsd_host_lock(func->card->host);
}

/**
 * @brief Unlock the SDIO host (bus mutex)
 * @param func_num SDIO function number (currently unused)
 */
void aicwf_sdio_release_host(uint32_t func_num)
{
    (void)func_num;
    //mmcsd_host_unlock(func->card->host);
}

/**
 * @brief Register the SDIO interrupt handler
 * @param func    SDIO function
 * @param handler interrupt handler
 * @return return value of aic_sdio_attach_irq()
 */
static int32_t aicwf_sdio_claim_irq(struct sdio_func *func,
                                    sdio_irq_h_t handler)
{
    return aic_sdio_attach_irq(func, handler);
}

/**
 * @brief Release the SDIO interrupt
 * @param func SDIO function
 * @return return value of aic_sdio_detach_irq()
 */
static int32_t aicwf_sdio_release_irq(struct sdio_func *func)
{
    return aic_sdio_detach_irq(func);
}

/**
 * @brief SDIO bulk read (CMD53 extended block read)
 * @param func_num SDIO function number
 * @param dst      destination buffer
 * @param addr     register address
 * @param count    number of bytes to read
 * @return 0=success, non-zero=failure
 */
int aicwf_sdio_readsb(uint32_t func_num, void *dst, unsigned int addr, int count)
{
    int ret;
    struct sdio_func *func = sdio_function_local[func_num];

    SDIO_PRE_OP();

#ifdef CONFIG_SDIO_ADMA
    /* [PLATFORM] The ADMA read branch must be implemented by the platform: single-buffer
     * DMA read + CacheInvalidate afterwards (cache lines written by DMA must be invalidated
     * before the CPU reads them). See the ADMA contract in port/inc/sdio_port.h and the ADMA
     * porting notes under aidoc/memory/. This reference platform does not implement it — trap
     * explicitly so the ADMA count is not treated as a byte count and silently corrupted. */
#error "CONFIG_SDIO_ADMA: implement aicwf_sdio_readsb() ADMA branch for this platform (see port/inc/sdio_port.h ADMA contract)"
#endif

    aicwf_rtos_mutex_lock(sdio_dev.bus_txrx, -1);
    ret = aic_sdio_io_rw_extended_block(func, 0, addr, 0, (uint8_t *)dst, count);
    aicwf_rtos_mutex_unlock(sdio_dev.bus_txrx);

    if (ret)
    {
        DBG_SDIO_INF("%s: %d\n", __func__, ret);
    }
    SDIO_WR_FAIL(ret);
    if (ret == 0)
        aic_sdio_rx_recheck();
    return ret;
}

/**
 * @brief SDIO bulk write (CMD53 extended block write)
 * @param func_num SDIO function number
 * @param addr     register address
 * @param src      source data buffer
 * @param count    number of bytes to write
 * @return 0=success, non-zero=failure
 */
int aicwf_sdio_writesb(uint32_t func_num, unsigned int addr, void *src, int count)
{
    int ret;
    struct sdio_func *func = sdio_function_local[func_num];
    SDIO_PRE_OP();

#ifdef CONFIG_SDIO_ADMA
    /* [PLATFORM] The ADMA write branch must be implemented by the platform: src = const sdio_sg_list *,
     * count = number of segments -> hand over to the platform DMA/descriptor mechanism (e.g. ASR/064:
     * NU_SDIODrv_Write_Memory_sg(addr, sg_list, segcnt)), CacheClean + sync barrier per segment,
     * and use a PROTECT_TX_ADMA-equivalent mechanism so buffers are not reused before TX completes.
     * See the ADMA contract in port/inc/sdio_port.h and the ADMA porting notes under aidoc/memory/. */
#error "CONFIG_SDIO_ADMA: implement aicwf_sdio_writesb() ADMA branch for this platform (see port/inc/sdio_port.h ADMA contract)"
#endif

    aicwf_rtos_mutex_lock(sdio_dev.bus_txrx, -1);
    ret = aic_sdio_io_rw_extended_block(func, 1, addr, 0, (uint8_t *)src, count);
    aicwf_rtos_mutex_unlock(sdio_dev.bus_txrx);

    if (ret)
    {
        DBG_SDIO_INF("%s: %d\n", __func__, ret);
    }
    SDIO_WR_FAIL(ret);
    if (ret == 0)
        aic_sdio_rx_recheck();
    return ret;
}

/**
 * @brief SDIO bulk message write (CMD53 extended block write, message mode)
 *
 * Same function as aicwf_sdio_writesb(), used for message frame transfer.
 *
 * @param func_num SDIO function number
 * @param addr     register address
 * @param src      source data buffer
 * @param count    number of bytes to write
 * @return 0=success, non-zero=failure
 * @note the 4th parameter of aic_sdio_io_rw_extended_block() is the address
 *       increment flag (incr addr); message-mode block transfers always pass 0
 *       (no increment), and platform ports must not change this parameter
 */
int aicwf_sdio_writesb_msg(uint32_t func_num, unsigned int addr, void *src, int count)
{
    int ret;
    struct sdio_func *func = sdio_function_local[func_num];
    SDIO_PRE_OP();

    aicwf_rtos_mutex_lock(sdio_dev.bus_txrx, -1);
    ret = aic_sdio_io_rw_extended_block(func, 1, addr, 0, (uint8_t *)src, count);
    aicwf_rtos_mutex_unlock(sdio_dev.bus_txrx);

    if (ret)
    {
        DBG_SDIO_INF("%s: %d\n", __func__, ret);
    }
    SDIO_WR_FAIL(ret);
    if (ret == 0)
        aic_sdio_rx_recheck();
    return ret;
}

/**
 * @brief Get an SDIO func handle usable for FUNC0 operations
 *
 * Most platform SDIO function lists do not include FUNC0, so sdio_function_local[FUNC_0]
 * is usually NULL. However, CMD52 access to FUNC0 (CCCR) only needs the card->host bus,
 * so any valid func's ->card->host can be used to access the FUNC0 address space.
 *
 * @return the first available struct sdio_func *, NULL=no func available
 */
static struct sdio_func *__aicwf_sdio_get_func0(void)
{
    uint8_t i;

    // Prefer FUNC0
    if (sdio_function_local[FUNC_0] != NULL)
        return sdio_function_local[FUNC_0];

    // fallback: use any valid func to access card->host
    for (i = 1; i < SDIOM_MAX_FUNCS; i++)
    {
        if (sdio_function_local[i] != NULL)
            return sdio_function_local[i];
    }

    return NULL;
}

/**
 * @brief SDIO Function 0 single-byte read
 * @param addr    register address
 * @param err_ret output error code (may be NULL)
 * @return the byte value read
 */
static uint8_t __aicwf_sdio_f0_readb(unsigned int addr, int *err_ret)
{
    int ret;
    uint8_t b = 0;
    // CMD52 to the FUNC0 address space can be issued through any func's card->host
    struct sdio_func *func = __aicwf_sdio_get_func0();

    if (!func)
    {
        if (err_ret)
            *err_ret = -1;
        return 0;
    }

    SDIO_PRE_OPVR(err_ret);

    aicwf_rtos_mutex_lock(sdio_dev.bus_txrx, -1);
    b = aic_sdio_io_readb(func, addr, &ret);
    aicwf_rtos_mutex_unlock(sdio_dev.bus_txrx);

    if (err_ret)
        *err_ret = ret;

    if (ret)
    {
        DBG_SDIO_INF("%s: %d\n", __func__, ret);
    }
    SDIO_WR_FAIL(ret);
    return b;
}

/**
 * @brief SDIO Function 0 single-byte write
 * @param b       byte value to write
 * @param addr    register address
 * @param err_ret output error code (may be NULL)
 */
static void aicwf_sdio_f0_writeb(unsigned char b, unsigned int addr,
                                 int *err_ret)
{
    int ret;
    // CMD52 to the FUNC0 address space can be issued through any func's card->host
    struct sdio_func *func = __aicwf_sdio_get_func0();

    if (!func)
    {
        if (err_ret)
            *err_ret = -1;
        return;
    }

    SDIO_PRE_OPV(err_ret);

    aicwf_rtos_mutex_lock(sdio_dev.bus_txrx, -1);
    ret = aic_sdio_io_writeb(func, addr, b);
    aicwf_rtos_mutex_unlock(sdio_dev.bus_txrx);

    if (err_ret)
        *err_ret = ret;

    if (ret)
    {
        DBG_SDIO_INF("%s: %d\n", __func__, ret);
    }
    SDIO_WR_FAIL(ret);
}

/**
 * @brief Find an SDIO function by vendor ID and device ID
 * @param class  SDIO function class code
 * @param vendor vendor ID (SDIO_ANY_ID matches any)
 * @param device device ID (SDIO_ANY_ID matches any)
 * @return matching SDIO function pointer, NULL=not found
 */
// [PLATFORM] func->func_code/manufacturer/product/num are defined by the platform struct sdio_func
// TODO: [AIC8800-PORT] verify the platform struct sdio_func member names and adapt if needed
static struct sdio_func *__aicwf_sdio_find_func(uint8_t class, uint16_t vendor, uint16_t device)
{
    struct sdio_func *func;
    uint8_t j;


    for (j = 0; j < SDIOM_MAX_FUNCS; j++)
    {
        func = sdio_function_local[j];
        if (func == NULL)
            continue;
        DBG_SDIO_VRB("sdio_func[%d]: class:0x%x, vendor:0x%x, device:0x%x\r\n",
                     j, func->func_code, func->manufacturer, func->product);
        //if (class != (uint8_t)SDIO_ANY_ID && class != func->class)
        //    continue;
        if ((vendor != (uint16_t)SDIO_ANY_ID) && (vendor != func->manufacturer))
            continue;
        if ((device != (uint16_t)SDIO_ANY_ID) && (device != func->product))
            continue;

        DBG_SDIO_INF("sdio find func num:%d\r\n", func->num);
        return func;
    }

    return NULL;
}

/**
 * @brief SDIO CMD52 single-byte read (generic, by function number)
 *
 * Unified wrapper for CMD52 reads on Function 1/2; func_num is never 0.
 *
 * @param func_num SDIO function number (FUNC_1 or FUNC_2)
 * @param addr     register address
 * @param data     output data byte
 * @return true=success, false=failure
 */
bool aicwf_sdio_readb_cmd52_by_num(uint32_t func_num, uint32_t addr, uint8_t *data)
{
    int err;
    uint8_t b;
    struct sdio_func *func = sdio_function_local[func_num];
    SDIO_PRE_OP_B();

    aicwf_rtos_mutex_lock(sdio_dev.bus_txrx, -1);
    b = aic_sdio_io_readb(func, addr, &err);
    aicwf_rtos_mutex_unlock(sdio_dev.bus_txrx);

    SDIO_WR_FAIL(err);
    if (err)
    {
        DBG_SDIO_ERR("__aicwf_sdio_readb_cmd52 fail %d!\n", err);
        return false;
    }
    *data = b;
    return true;
}

/**
 * @brief SDIO CMD52 single-byte write (generic, by function number)
 *
 * Unified wrapper for CMD52 writes on Function 1/2; func_num is never 0.
 *
 * @param func_num SDIO function number (FUNC_1 or FUNC_2)
 * @param addr     register address
 * @param data     data byte to write
 * @return true=success, false=failure
 */
bool aicwf_sdio_writeb_cmd52_by_num(uint32_t func_num, uint32_t addr, uint8_t data)
{
    int err;
    struct sdio_func *func = sdio_function_local[func_num];
    SDIO_PRE_OP_B();

    aicwf_rtos_mutex_lock(sdio_dev.bus_txrx, -1);
    err = aic_sdio_io_writeb(func, addr, data);
    aicwf_rtos_mutex_unlock(sdio_dev.bus_txrx);

    SDIO_WR_FAIL(err);
    if (err)
    {
        DBG_SDIO_ERR("__aicwf_sdio_writeb_cmd52 fail %d!\n", err);
        return false;
    }
    return true;
}

/**
 * @brief SDIO CMD52 single-byte read (Function 1)
 * @param addr register address
 * @param data output data byte
 * @return true=success, false=failure
 */
bool aicwf_sdio_readb_cmd52(uint32_t addr, uint8_t *data)
{
    return aicwf_sdio_readb_cmd52_by_num(FUNC_1, addr, data);
}

/**
 * @brief SDIO CMD52 single-byte read (Function 2)
 * @param addr register address
 * @param data output data byte
 * @return true=success, false=failure
 */
bool aicwf_sdio_readb_cmd52_func2(uint32_t addr, uint8_t *data)
{
    return aicwf_sdio_readb_cmd52_by_num(FUNC_2, addr, data);
}

/* ==========================================================================
 * [PLATFORM] SDIO RX lost-interrupt software fallback (optional, aicwifi_sdio_rx_recheck switch)
 *
 * Background: when a new packet reaches the WiFi chip during a host CMD transfer, the DAT1
 * interrupt assertion may be lost (pending count set but the interrupt never reaches the host),
 * leaving the RX task blocked on the semaphore forever and the receive path silent (cnt still non-zero).
 *
 * Action: after each CMD53 transfer, probe the RX pending count (non-destructive read; the chip
 * clears the count once CMD53 drains the data, the read itself does not clear it). If non-zero,
 * signal sdio_rx_sema once. The RX task wakes on exactly the normal interrupt path to read the
 * count and receive packets; a 0 count (spurious wakeup) takes the existing "Interrupt but no data" path harmlessly.
 *
 * Preconditions: enabled after fw boot completes (set by aicwf_sdio_enable_irq_after_fw_boot);
 * insdio/OOB modes have no semaphore consumer and are skipped automatically.
 * ========================================================================== */
static uint8_t sdio_rx_recheck_ready;

static void aic_sdio_rx_recheck(void)
{
    uint8_t cnt = 0;

    if (!aicwifi_sdio_rx_recheck || !sdio_rx_recheck_ready)
        return;
    if (config_rxtask_insdio)
        return;
#ifdef CONFIG_OOB
    if (sdio_oob_enabled)
        return;
#endif
    if (aicwf_sdio_rx_cnt_read(&cnt) && cnt)
        aicwf_rtos_semaphore_signal(sdio_dev.sdio_rx_sema, false);
}

/**
 * @brief SDIO CMD52 single-byte write (Function 1)
 * @param addr register address
 * @param data data byte to write
 * @return true=success, false=failure
 */
bool aicwf_sdio_writeb_cmd52(uint32_t addr, uint8_t data)
{
    return aicwf_sdio_writeb_cmd52_by_num(FUNC_1, addr, data);
}

/**
 * @brief SDIO CMD52 single-byte write (Function 2)
 * @param addr register address
 * @param data data byte to write
 * @return true=success, false=failure
 */
bool aicwf_sdio_writeb_cmd52_func2(uint32_t addr, uint8_t data)
{
    return aicwf_sdio_writeb_cmd52_by_num(FUNC_2, addr, data);
}

#ifdef CONFIG_OOB
// This interface is from ASR1803-SDK.
void aicwf_sdio_set_irq_handler(void (*cb)(void));
/* in-band interrupt service (defined later in this file), used to restore the callback on OOB teardown/rollback */
static void aicwf_sdio_irq_hdl(void);

/* platform -> host: reuse the generic debug mem write channel to download the OOB FW patch
 * (only the g_rwnx_hw pointer is passed, no host internal headers are pulled in; the local
 * extern style follows the aicwf_hal_* precedent at the top of this file) */
struct rwnx_hw;
extern struct rwnx_hw *g_rwnx_hw;
extern int rwnx_send_dbg_mem_write_req(struct rwnx_hw *rwnx_hw,
                                       uint32_t mem_addr, uint32_t mem_data);
/* host-side "process one SDIO RX" entry (drv_api/sdio_api) */
extern void aic_sdio_rx_task(void *argv);

/* ---- OOB FW register patch table (mirrors Linux aic8800_bsp, owned by the platform) ---- */

/* 8800DC/DW U02/U03 (mirrors Linux aic8800_bsp/aic8800dc_compat.c oobcfg_tbl) */
static const uint32_t oobcfg_tbl_8800dc_sdio_u02[][2] =
{
    {0x40504044, 0x2},//oob_enable
    {0x40500060, 0x03020700},
    {0x40500040, 0},
    {0x40100030, 1},
    {0x40241020, 1},
    {0x402400f0, 0x340022},
};

/* 8800D80/D80N: map data1 isr to gpiob1
 * (mirrors Linux aic8800_bsp/aic8800d80_compat.c gpio_cfg_tbl_8800d40d80;
 *  this table was missing in the RTOS baseline and is added here) */
static const uint32_t gpio_cfg_tbl_8800d40d80[][2] =
{
    {0x40504084, 0x00000006},
    {0x40500040, 0x00000000},
    {0x40100030, 0x00000001},
    {0x40241020, 0x00000001},
    {0x40240030, 0x00000004},
    {0x40240020, 0x03020700},
};

/* Select the OOB patch table by runtime chip model/version and apply it entry by entry */
static int aic_sdio_oob_fw_config_apply(void)
{
    const uint32_t (*tbl)[2];
    int num = 0, ret, cnt;
    uint16_t chipid = aic_chip_desc_chipid_get();
    uint8_t sub_id = aic_get_chip_sub_id();

    if (chipid == AIC_CHIP_ID_8801)
    {
        /* Per Linux: 8801 explicitly does not support OOB */
        DBG_SDIO_ERR("8801 not support OOB\n");
        return -1;
    }
    else if ((chipid == AIC_CHIP_ID_8800DC || chipid == AIC_CHIP_ID_8800DW) &&
             (sub_id == 1 || sub_id == 2))
    {
        tbl = oobcfg_tbl_8800dc_sdio_u02;
        num = sizeof(oobcfg_tbl_8800dc_sdio_u02) / sizeof(uint32_t) / 2;
    }
    else if (chipid == AIC_CHIP_ID_8800D80 || chipid == AIC_CHIP_ID_8800D80N)
    {
        tbl = gpio_cfg_tbl_8800d40d80;
        num = sizeof(gpio_cfg_tbl_8800d40d80) / sizeof(uint32_t) / 2;
    }
    else
    {
        DBG_SDIO_ERR("chip %d sub %d: no OOB cfg table\n", chipid, sub_id);
        return -1;
    }

    if (g_rwnx_hw == NULL)
    {
        DBG_SDIO_ERR("g_rwnx_hw not ready, call after drv init\n");
        return -1;
    }
    for (cnt = 0; cnt < num; cnt++)
    {
        ret = rwnx_send_dbg_mem_write_req(g_rwnx_hw, tbl[cnt][0], tbl[cnt][1]);
        if (ret)
        {
            DBG_SDIO_ERR("%x write fail: %d\n", tbl[cnt][0], ret);
            return ret;
        }
        DBG_SDIO_INF("oob fw patch %x = %x\n", tbl[cnt][0], tbl[cnt][1]);
    }
    return 0;
}

/* ==========================================================================
 * OOB teardown: reclaim OOB state when the driver shuts down (called by host aicwf_sdio_host_deinit)
 *
 * The order is the reverse of enable: unbind the GPIO interrupt first, then restore the in-band
 * interrupt source and callback. Otherwise the GPIO may still fire during the teardown window
 * and signal a released RX channel. Safe to call repeatedly (idempotent).
 * ========================================================================== */
void aicwf_sdio_oob_disable(void)
{
    if (!sdio_oob_enabled && !sdio_oob_fw_configured)
    {
        return;
    }

    /* 1. Unbind the platform GPIO interrupt (a no-op on platforms without OOB) */
    aicwf_platform_oob_gpio_unreg();

    /* 2. Restore in-band interrupts (FUNC_1 main channel; DC/DW restore it too if present) */
    aicwf_sdio_writeb_cmd52(sdio_dev.sdio_reg.intr_config_reg, 0x7);
#if defined(CONFIG_AIC8800DC) || defined(CONFIG_AIC8800DW)
    if (sdio_function_local[FUNC_2] != NULL)
        aicwf_sdio_writeb_cmd52_func2(sdio_dev.sdio_reg.intr_config_reg, 0x7);
#endif

    /* 3. Restore the in-band callback */
    aicwf_sdio_set_irq_handler(aicwf_sdio_irq_hdl);

    sdio_oob_enabled = 0;
    sdio_oob_fw_configured = 0;
    DBG_SDIO_INF("oob disabled, in-band irq restored\n");
}

/* ==========================================================================
 * OOB stage A: download the FW register patch (oob_enable + GPIO interrupt mapping)
 *
 * Timing constraint: must be called before start_app (rwnx_send_dbg_start_app_req) —
 * once the firmware app starts it no longer accepts this configuration and the write
 * blocks until DBG_MEM_WRITE_CFM times out (RWNX_CMD_WAIT_TIMEOUT=8000ms) and fails.
 * Called by the host after patch_config in rwnx_fdrv_init and before start_from_bootrom.
 * ========================================================================== */
void aicwf_sdio_oob_fw_config(void)
{
    int ret;

    /* Fallback for a fresh init: if the previous session never went through disable
     * (crash/platform without teardown), stale flags would make stage B skip and OOB silently degrade to in-band */
    if (sdio_oob_enabled)
    {
        aicwf_sdio_oob_disable();
    }

    if (sdio_oob_fw_configured)
    {
        DBG_SDIO_WRN("oob fw config already done\n");
        return;
    }
    ret = aic_sdio_oob_fw_config_apply();
    if (ret)
    {
        DBG_SDIO_ERR("oob fw config apply fail: %d\n", ret);
        return;
    }
    sdio_oob_fw_configured = 1;
    DBG_SDIO_INF("oob fw config applied\n");
}

/* OOB GPIO interrupt service: reuses the same RX channel as the in-band interrupt, with no
 * separate task/semaphore, so two consumers never compete for the same SDIO FIFO.
 *   config_rxtask_insdio=0: signal the existing sdio_rx_sema, the existing RX task receives;
 *   config_rxtask_insdio=1: same as in-band, process directly in interrupt context. */
static void aicwf_sdio_oob_irq_hdl(void)
{
    if (!sdio_oob_enabled)
        return;

    if (!config_rxtask_insdio)
    {
        /* Do not deliver once the driver is closed (host_deinit nulls the sema), so a
         * stale GPIO interrupt after shutdown cannot access a null handle */
        if (sdio_dev.sdio_rx_sema == NULL)
            return;
        aicwf_plat_gpio_trigger(DRV_TRG_SDIO, 1);
        aicwf_rtos_semaphore_signal(sdio_dev.sdio_rx_sema, true);
        aicwf_plat_gpio_trigger(DRV_TRG_SDIO, 0);
    }
    else
    {
        aic_sdio_rx_task(0);
    }
}

void aicwf_sdio_oob_enable(void)
{
    if (sdio_oob_enabled)
    {
        DBG_SDIO_WRN("oob already enabled\n");
        return;
    }

    /* Stage A incomplete => the chip-side OOB mapping is not active; disabling in-band now
     * would cut RX immediately. Keep the default in-band path working and only warn. */
    if (!sdio_oob_fw_configured)
    {
        DBG_SDIO_ERR("oob fw config not applied, keep in-band irq\n");
        return;
    }

    /* 1. Disable the in-band interrupt source first, then unbind the callback — this order
     *    guarantees the link is untouched on failure. FUNC_1 is the in-band main channel for all models (incl. SDIOv3 D80/D80N). */
    DBG_SDIO_INF("%s: SDIOWIFI_INTR_CONFIG_REG Disable\n", __func__);
    if (!aicwf_sdio_writeb_cmd52(sdio_dev.sdio_reg.intr_config_reg, 0x0))
    {
        DBG_SDIO_ERR("ERR: reg:%d write failed, keep in-band irq\n",
                     sdio_dev.sdio_reg.intr_config_reg);
        return;
    }
    /* DC/DW additionally enabled interrupts on FUNC_2; disable them too (skipped if released/absent) */
#if defined(CONFIG_AIC8800DC) || defined(CONFIG_AIC8800DW)
    if (sdio_function_local[FUNC_2] != NULL)
        aicwf_sdio_writeb_cmd52_func2(sdio_dev.sdio_reg.intr_config_reg, 0x0);
#endif

    /* 2. Unbind the in-band callback to avoid dual consumption by OOB and in-band */
    aicwf_sdio_set_irq_handler(NULL);

    /* 3. Register the platform OOB GPIO interrupt (platform-provided, see port/inc/plat_port.h).
     *    Interrupt polarity: the chip-side output polarity is set by registers in the FW patch table;
     *    the host GPIO trigger edge is aligned at the platform GPIO interrupt registration (matches Linux aicbsp irqf).
     *    On failure => roll back to in-band (restore callback + re-enable interrupts), never leave an interrupt-less RX path. */
    if (!aicwf_platform_oob_gpio_reg(aicwf_sdio_oob_irq_hdl))
    {
        DBG_SDIO_ERR("oob gpio reg failed, rollback to in-band irq\n");
        aicwf_sdio_set_irq_handler(aicwf_sdio_irq_hdl);
        aicwf_sdio_writeb_cmd52(sdio_dev.sdio_reg.intr_config_reg, 0x7);
#if defined(CONFIG_AIC8800DC) || defined(CONFIG_AIC8800DW)
        /* Symmetric to enable: restore the FUNC_2 interrupt disabled above */
        if (sdio_function_local[FUNC_2] != NULL)
            aicwf_sdio_writeb_cmd52_func2(sdio_dev.sdio_reg.intr_config_reg, 0x7);
#endif
        return;
    }

    sdio_oob_enabled = 1;
    DBG_SDIO_INF("oob enabled, in-band irq disabled\n");
}
#endif /* CONFIG_OOB */

#ifndef CONFIG_OOB
void aicwf_sdio_oob_fw_config(void) { }
void aicwf_sdio_oob_enable(void) { }
void aicwf_sdio_oob_disable(void) { }
#endif

/**
 * @brief Low-level SDIO interrupt callback (from the MMC/SDIO layer)
 *
 * Forwards the interrupt to the registered host_sdio_irq_cb handler.
 *
 * @param func SDIO function that triggered the interrupt
 */
// [PLATFORM] struct sdio_function is defined by the platform SDIO subsystem
// TODO: [AIC8800-PORT] replace with the platform SDIO interrupt callback signature
static void aicwf_host_sdio_interrupt(struct sdio_func *func)
{
    if (host_sdio_irq_cb)
        host_sdio_irq_cb();
}

/**
 * @brief Set the SDIO interrupt handler callback
 * @param cb interrupt callback function pointer
 */
void aicwf_sdio_set_irq_handler(void (*cb)(void))
{
    host_sdio_irq_cb = cb;
}

/**
 * @brief Enable/disable the SDIO interrupt
 * @param en 1=enable, 0=disable
 */
void aicwf_sdio_isr(uint8_t en)
{
    if (en && aicwifi_sdio_rxdata_mode)
        return;
    aicwf_mmc_enable_isr(en);
}

/**
 * @brief SDIO host interrupt enable control
 *
 * Enabling only toggles the MMC interrupt switch; disabling releases all registered SDIO interrupts.
 *
 * @param enable true=enable, false=disable
 * @return true
 */
bool aicwf_sdio_host_enable_isr(bool enable)
{
    if (aicwifi_sdio_rxdata_mode && enable)
        return true;

    if (enable && !aicwifi_sdio_irq_registered)
    {
        if (!sdio_function_local[FUNC_1] ||
                aicwf_sdio_claim_irq(sdio_function_local[FUNC_1], aicwf_host_sdio_interrupt) != 0)
            return false;
        aicwifi_sdio_irq_registered = true;
    }

    aicwf_mmc_enable_isr(enable);

    if (!enable && aicwifi_sdio_irq_registered)
    {
        aicwf_rtos_mutex_lock(sdio_dev.bus_txrx, -1);
        aicwf_sdio_claim_host(FUNC_1);
        if (sdio_function_local[FUNC_1])
            aicwf_sdio_release_irq(sdio_function_local[FUNC_1]);
        aicwf_sdio_release_host(FUNC_1);

#if (defined(CONFIG_AIC8800DC) || defined(CONFIG_AIC8800DW))
        aicwf_sdio_claim_host(FUNC_2);
        aicwf_sdio_release_irq(sdio_function_local[FUNC_2]);
        aicwf_sdio_release_host(FUNC_2);
#endif
        aicwf_rtos_mutex_unlock(sdio_dev.bus_txrx);
        aicwifi_sdio_irq_registered = false;
    }
    return true;
}

/**
 * @brief SDIO interrupt handling (internal implementation)
 *
 * In non-OOB mode, wakes the RX task through a semaphore to process received data.
 * In OOB mode it is handled independently by the OOB task.
 */
static void aicwf_sdio_irq_hdl(void)
{
#ifdef CONFIG_OOB
    if (sdio_oob_enabled == false)
#endif
    {
        //sdio_host_enable_isr(false);
        if (!config_rxtask_insdio)
        {
            aicwf_plat_gpio_trigger(DRV_TRG_SDIO, 1);
            if (config_irq_sus)
                aicwf_sdio_isr(false);
            //aicwf_rtos_semaphore_signal(sdio_dev.sdio_rx_sema, false);
            aicwf_rtos_semaphore_signal(sdio_dev.sdio_rx_sema, true);
            aicwf_plat_gpio_trigger(DRV_TRG_SDIO, 0);
        }
        else
        {
            //aicwf_sdio_isr(false);
            aic_sdio_rx_task(0);
            //aicwf_sdio_isr(true);
        }
    }
}

/**
 * @brief Initialize SDIO interrupts
 *
 * Registers the interrupt handler for Function 1 (and Function 2 on DC/DW),
 * and turns off message-confirmation polling mode.
 *
 * @return 0=success
 */
int aicwf_sdio_interrupt_init(void)
{
    aicwf_sdio_set_irq_handler(aicwf_sdio_irq_hdl);

    /* Polling mode deliberately leaves the host IRQ detached so DAT1 cannot
     * retrigger the interrupt path while the RX task polls the device. */
    if (aicwifi_sdio_rxdata_mode)
    {
        msgcfm_poll_en = 0;
        return 0;
    }

    aicwf_rtos_mutex_lock(sdio_dev.bus_txrx, -1);
    aicwf_sdio_claim_host(FUNC_1);
    if (sdio_function_local[FUNC_1] &&
            aicwf_sdio_claim_irq(sdio_function_local[FUNC_1], aicwf_host_sdio_interrupt) == 0)
        aicwifi_sdio_irq_registered = true;
    aicwf_sdio_release_host(FUNC_1);

#if (defined(CONFIG_AIC8800DC) || defined(CONFIG_AIC8800DW))
    aicwf_sdio_claim_host(FUNC_2);
    if (sdio_function_local[FUNC_2])
        aicwf_sdio_claim_irq(sdio_function_local[FUNC_2], aicwf_host_sdio_interrupt);
    aicwf_sdio_release_host(FUNC_2);
#endif
    aicwf_rtos_mutex_unlock(sdio_dev.bus_txrx);

    msgcfm_poll_en = 0;
    return 0;
}

/**
 * @brief Set the SDIO function block size (internal implementation)
 *
 * Programs the block size through the target function's FBR register and reads it back for verification.
 *
 * @param index   index of the target function in sdio_function_local[] (FUNC_1 or FUNC_2)
 * @param addr    FBR block size register address
 * @param blksize target block size (defaults to SDIOWIFI_FUNC_BLOCKSIZE when 0 or >512)
 * @return true=success, false=failure
 */
static bool __aicwf_sdio_set_block_size(uint8_t index, unsigned int addr, unsigned int blksize)
{
    unsigned char blk[2];
    int err = 0;

    struct sdio_func *func = sdio_function_local[index];
    if (!func)
    {
        DBG_SDIO_ERR("%s: sdio_function_local[%d] is NULL\n", __func__, index);
        return false;
    }

    DBG_SDIO_INF("%s: fn=%d, addr=%d, blksize=%d\n", __func__, func->num, addr, blksize);

    if ((blksize == 0) || (blksize > 512))
    {
        blksize = SDIOWIFI_FUNC_BLOCKSIZE;
    }

    /* The block size register lives in the Function 0 (CCCR) address space; use the F0 accessors */
    blk[0] = blksize & 0x0ff;
    blk[1] = (blksize >> 8) & 0x0ff;

    aicwf_sdio_f0_writeb(blk[0], addr, &err);
    if (err)
    {
        DBG_SDIO_ERR("aic_sdio_set_block_size fail 0!\n");
        return false;
    }

    aicwf_sdio_f0_writeb(blk[1], addr + 1, &err);
    if (err)
    {
        DBG_SDIO_ERR("aic_sdio_set_block_size fail 1!\n");
        return false;
    }

    blk[0] = __aicwf_sdio_f0_readb(addr, &err);
    if (err)
    {
        DBG_SDIO_ERR("sdio_readb 0x%d fail 0!\n", addr);
        return false;
    }

    blk[1] = __aicwf_sdio_f0_readb(addr + 1, &err);
    if (err)
    {
        DBG_SDIO_ERR("sdio_readb 0x%x fail 1!\n", addr + 1);
        return false;
    }

    if (((unsigned int)(blk[1] << 8) | blk[0]) != blksize)
    {
        DBG_SDIO_ERR("%s: fail, target=%d, readback=%d!\n", __func__, blksize, ((unsigned int)(blk[1] << 8) | blk[0]));
        return false;
    }

    func->cur_blk_size = blksize;

    return true;
}

/**
 * @brief Release SDIO Function 2 (disable interrupts and release IRQ)
 */
void aicwf_sdio_release_func2(void)
{
    int ret = 0;

    /* DL/DL_H disable release func2 via CONFIG_NO_SDIO_FUNC_RELEASE:
     * aicwf_sdio_func_init already calls aicwf_hal_func_release_set(0) at its end; the runtime
     * check here makes the macro actually take effect (DL reuses the DC library and reports the
     * same runtime chipid, so chipid alone cannot tell them apart — the runtime switch is authoritative) */
    if (!aicwf_hal_func_release_get())
    {
        DBG_SDIO_INF("%s: release func2 disabled, skip.\n", __func__);
        return;
    }

    /* flag_tx_set(false) is tied to release: after func2 is released TX data moves to FUNC_1;
     * keeping it next to release lets the runtime switch above control both uniformly */
    aicwf_hal_flag_tx_set(false);

    DBG_SDIO_INF("%s\n", __func__);
    aicwf_sdio_claim_host(FUNC_2);
    ret = aicwf_sdio_writeb_cmd52_func2(sdio_dev.sdio_reg.intr_config_reg, 0x0);
    if (ret < 0)
    {
        DBG_SDIO_ERR("reg:%d write failed!\n", sdio_dev.sdio_reg.intr_config_reg);
    }

    aicwf_sdio_release_irq(sdio_function_local[FUNC_2]);
    aicwf_sdio_release_host(FUNC_2);
}

/**
 * @brief SDIO function initialization (standard mode)
 *
 * Initializes Function 1 and Function 2: enable the functions, set the block size,
 * disable byte mode and enable SDIO interrupts.
 *
 * @param chipid  chip product ID
 * @param sdiodev SDIO device structure
 * @return 0=success, negative=failure
 */
int aicwf_sdio_func_init(uint16_t chipid, struct aic_sdio_dev *sdiodev)
{
    int32_t ret = 0;
    uint8_t block_bit0 = 0x1;
    uint8_t byte_mode_disable = 0x1;//1: no byte mode
    struct sdio_func *func;

    /* SDIO Function 1 */
    //aicwf_sdio_claim_host(sdio_function[1]);
    if (chipid == PRODUCT_ID_AIC8801)
    {
        /* Enable Function 0 */
        func = __aicwf_sdio_find_func(0x7, SDIO_VENDOR_ID_AIC8801, SDIO_DEVICE_ID_AIC8801);
        if (!func)
        {
            ret = -ENODEV;
            DBG_SDIO_ERR("%s: __aicwf_sdio_find_func func0 failed!!(%d)\n", __func__, ret);
            return ret;
        }

    }
    else if (chipid == PRODUCT_ID_AIC8800DC || chipid == PRODUCT_ID_AIC8800DW)
    {
        /* Enable Function 0 */
        func = __aicwf_sdio_find_func(0x7, SDIO_VENDOR_ID_AIC8800DC, SDIO_DEVICE_ID_AIC8800DC);
        if (!func)
        {
            ret = -ENODEV;
            DBG_SDIO_ERR("%s: __aicwf_sdio_find_func func0 failed!!(%d)\n", __func__, ret);
            return ret;
        }
    }
    ret = __aicwf_sdio_enable_function(sdio_function_local[FUNC_1]->num);
    //aicwf_sdio_release_host(sdio_function_local[1]);

    ret = __aicwf_sdio_set_block_size(FUNC_1, sdiodev->sdio_reg.fun1_blk_size_reg, SDIOWIFI_FUNC_BLOCKSIZE);
    if (ret == false)
    {
        ret = -EREMOTEIO;
        DBG_SDIO_ERR("%s: blksize set failed\n", __func__);
        return ret;
    }

    ret = aicwf_sdio_writeb_cmd52(sdiodev->sdio_reg.register_block, block_bit0);
    if (ret == false)
    {
        ret = -EREMOTEIO;
        DBG_SDIO_ERR("reg:%d write failed!\n", sdiodev->sdio_reg.register_block);
        return ret;
    }

    //1: no byte mode
    ret = aicwf_sdio_writeb_cmd52(sdiodev->sdio_reg.bytemode_enable_reg, byte_mode_disable);
    if (ret == false)
    {
        ret = -EREMOTEIO;
        DBG_SDIO_ERR("reg:%d write failed!\n", sdiodev->sdio_reg.bytemode_enable_reg);
        return ret;
    }

    //enable sdio interrupt
    ret = aicwf_sdio_writeb_cmd52(sdiodev->sdio_reg.intr_config_reg, 0x7);
    if (ret == false)
    {
        ret = -EREMOTEIO;
        DBG_SDIO_ERR("reg:%d write failed!\n", sdiodev->sdio_reg.intr_config_reg);
        return ret;
    }
    DBG_SDIO_INF("aicwf_sdio_host_init:enable fun1 ok!\n");

    /* SDIO Function 2 */
    //aicwf_sdio_claim_host(sdio_function[2]);
    if (chipid == PRODUCT_ID_AIC8800DC || chipid == PRODUCT_ID_AIC8800DW)
    {
        /* Enable Function 2 */
        func = __aicwf_sdio_find_func(0x7, SDIO_VENDOR_ID_AIC8800DC, 0xc18d);
        if (!func)
        {
            ret = -ENODEV;
            DBG_SDIO_ERR("%s: __aicwf_sdio_find_func func2 failed!!(%d)\n", __func__, ret);
            return ret;
        }
    }
    ret = __aicwf_sdio_enable_function(sdio_function_local[FUNC_2]->num);
    //aicwf_sdio_release_host(sdio_function[2]);

    if (chipid == PRODUCT_ID_AIC8800DC || chipid == PRODUCT_ID_AIC8800DW)
    {
        ret = __aicwf_sdio_set_block_size(FUNC_2, sdiodev->sdio_reg.fun2_blk_size_reg, SDIOWIFI_FUNC_BLOCKSIZE);
        if (ret == false)
        {
            ret = -EREMOTEIO;
            DBG_SDIO_ERR("aicwf_sdio_host_init:func2: blksize set failed\n");
            return ret;
        }

        ret = aicwf_sdio_writeb_cmd52_func2(sdiodev->sdio_reg.register_block, block_bit0);
        if (ret < 0)
        {
            DBG_SDIO_ERR("reg:%d write failed!\n", sdiodev->sdio_reg.register_block);
            return ret;
        }

        //1: no byte mode
        ret = aicwf_sdio_writeb_cmd52_func2(sdiodev->sdio_reg.bytemode_enable_reg, byte_mode_disable);
        if (ret < 0)
        {
            DBG_SDIO_ERR("reg:%d write failed!\n", sdiodev->sdio_reg.bytemode_enable_reg);
            return ret;
        }

        //enable sdio interrupt
        ret = aicwf_sdio_writeb_cmd52_func2(sdiodev->sdio_reg.intr_config_reg, 0x7);
        if (ret < 0)
        {
            DBG_SDIO_ERR("reg:%d write failed!\n", sdiodev->sdio_reg.intr_config_reg);
            return ret;
        }
        DBG_SDIO_INF("%s:enable fun2 ok!\n", __func__);
    }

    /* DL models disable release of SDIO function2 (runtime control, host library shared with DC) */
#ifdef CONFIG_NO_SDIO_FUNC_RELEASE
    aicwf_hal_func_release_set(0);
#endif

    return 0;
}

/**
 * @brief SDIO function initialization (SDIOv3 mode, D80 family)
 *
 * SDIOv3 initialization flow for D80-family chips:
 * enable Function 1, set the block size, configure the IO pad, disable byte mode and enable interrupts.
 *
 * @param chipid  chip product ID
 * @param sdiodev SDIO device structure
 * @return 0=success, negative=failure
 */
int aicwf_sdiov3_func_init(uint16_t chipid, struct aic_sdio_dev *sdiodev)
{
    int ret = 0;   /* [AIC8800-PORT][SiFli] was int32_t (=long); aicwf_sdio_f0_writeb takes int*, so int matches the function return type */
    uint8_t byte_mode_disable = 0x1;//1: no byte mode

    /* SDIO Function 1 */
    //aicwf_sdio_claim_host(sdio_function[1]);
    if (chipid == PRODUCT_ID_AIC8800D80 || chipid == PRODUCT_ID_AIC8800D80N)
    {
        /* This platform's function CIS has no CISTPL_MANFID, so func->manufacturer/product
         * are always 0 (probe log [1]:0 0). Do not match again on function-level VID/PID, or
         * __aicwf_sdio_find_func() always returns -ENODEV. The model was already resolved at
         * probe by the common CIS chipmatch, so use sdio_function_local[FUNC_1] directly. */
    }
    ret = __aicwf_sdio_enable_function(sdio_function_local[FUNC_1]->num);
    if (ret)
    {
        DBG_SDIO_ERR("__aicwf_sdio_enable_function failed\n");
    }
    //aicwf_sdio_release_host(sdio_function[1]);

    ret = __aicwf_sdio_set_block_size(FUNC_1, sdiodev->sdio_reg.fun1_blk_size_reg, SDIOWIFI_FUNC_BLOCKSIZE);
    if (ret == false)
    {
        ret = -EREMOTEIO;
        DBG_SDIO_ERR("%s: blksize set failed\n", __func__);
        return ret;
    }
    DBG_SDIO_INF("sdio_host_init:sdio_set_block_size %d\n", SDIOWIFI_FUNC_BLOCKSIZE);

    aicwf_sdio_f0_writeb(0x7F, 0xF2, &ret);
    if (ret)
    {
        DBG_SDIO_ERR("set fn0 0xF2 fail %d\n", ret);
        return ret;
    }

#if 0 //set phase and sample
    {
        val |= SDIOCLK_FREE_RUNNING_BIT;
        aicwf_sdio_f0_writeb(val, 0xF0, &ret);
        if (ret)
        {
            DBG_SDIO_ERR("set iopad ctrl fail %d\n", ret);
            return ret;
        }
        aicwf_sdio_f0_writeb(0x0, 0xF8, &ret);
        if (ret)
        {
            DBG_SDIO_ERR("set iopad delay2 fail %d\n", ret);
            return ret;
        }
        aicwf_sdio_f0_writeb(0x20, 0xF1, &ret);
        if (ret)
        {
            DBG_SDIO_ERR("set iopad delay1 fail %d\n", ret);
            return ret;
        }
        aicwf_rtos_udelay(100);
    }
#endif

    //1: no byte mode
    ret = aicwf_sdio_writeb_cmd52(sdiodev->sdio_reg.bytemode_enable_reg, byte_mode_disable);
    if (ret < 0)
    {
        DBG_SDIO_ERR("reg:%d write failed!\n", sdiodev->sdio_reg.bytemode_enable_reg);
        return ret;
    }

    ret = aicwf_sdio_writeb_cmd52(sdiodev->sdio_reg.intr_config_reg, 0x7);
    if (ret == false)
    {
        ret = -EREMOTEIO;
        DBG_SDIO_ERR("reg:%d write failed!\n", sdiodev->sdio_reg.intr_config_reg);
        return ret;
    }


#if 0
    ret = aicwf_sdio_writeb_cmd52(sdiodev->sdio_reg.wakeup_reg, 0x11);
    if (ret < 0)
    {
        DBG_SDIO_ERR("reg:%d write failed!\n", sdiodev->sdio_reg.wakeup_reg);
        return ret;
    }

#if 1
    aicwf_rtos_udelay(5);
    ret = aicwf_sdio_readb_cmd52(sdiodev->sdio_reg.sleep_reg, &val1);
    if (ret < 0)
    {
        DBG_SDIO_ERR("reg:%d read failed!\n", sdiodev->sdio_reg.sleep_reg);
        return ret;
    }

    if (!(val1 & 0x10))
    {
        DBG_SDIO_ERR("wakeup fail\n");
    }
    else
    {
        DBG_SDIO_INF("sdio ready\n");
    }
#endif
#endif

    return 0;
}

//-------------------------------------------------------------------
// Runtime chipmatch + interrupt enable after firmware load (ref Linux aicsdio.c / source sdio_port.c)
//-------------------------------------------------------------------

/**
 * @brief Match the chipid from the hardware's actual VID/PID (ref Linux aicsdio.c aicwf_sdio_chipmatch)
 *
 * Matching order matches the Linux driver:
 *   - AIC8801:     VID=0x5449, PID=0x0145
 *   - AIC8800DC:   VID=0xc8a1, PID=0xc08d
 *   - AIC8800D80:  VID=0xc8a1, PID=0x0082
 *   - AIC8800D80N/DN: VID=0xc8a1, PID=0x9081/0x9082/0x9084/0x9085
 *   - AIC8800D80WN:   VID=0xc8a1, PID=0x9083/0x9086
 *   - AIC8800D80X2:   VID=0xc8a1, PID=0x2082
 *   - AIC8800DL-N:    VID=0xc8a1, PID=0x7081
 *
 * @param vid hardware vendor ID (from card->cis.manufacturer)
 * @param pid hardware product ID (from card->cis.product)
 * @return PRODUCT_ID_* enum value (AIC8801 is 0), or -1 if unmatched (fallback to the compile-time macro)
 */
static int aicwf_sdio_chipmatch(uint16_t vid, uint16_t pid)
{
    if (vid == SDIO_VENDOR_ID_AIC8801 && pid == SDIO_DEVICE_ID_AIC8801)
    {
        DBG_SDIO_INF("%s: USE AIC8801\n", __func__);
        return PRODUCT_ID_AIC8801;
    }
    else if (vid == SDIO_VENDOR_ID_AIC8800DC && pid == SDIO_DEVICE_ID_AIC8800DC)
    {
        DBG_SDIO_INF("%s: USE AIC8800DC\n", __func__);
        return PRODUCT_ID_AIC8800DC;
    }
    else if (vid == SDIO_VENDOR_ID_AIC8800D80 && pid == SDIO_DEVICE_ID_AIC8800D80)
    {
        DBG_SDIO_INF("%s: USE AIC8800D80\n", __func__);
        return PRODUCT_ID_AIC8800D80;
    }
    else if (vid == SDIO_VENDOR_ID_AIC8800DLN && pid == SDIO_DEVICE_ID_AIC8800DLN)
    {
        DBG_SDIO_INF("%s: USE AIC8800DL-N\n", __func__);
        return PRODUCT_ID_AIC8800DLN;
    }
    else if (vid == SDIO_VENDOR_ID_AIC8800D80N &&
             (pid == SDIO_DEVICE_ID_AIC8800D80N ||
              pid == SDIO_DEVICE_ID_AIC8800D80LN ||
              pid == SDIO_DEVICE_ID_AIC8800D40N ||
              pid == SDIO_DEVICE_ID_AIC8800D40LN))
    {
        DBG_SDIO_INF("%s: USE AIC8800D80N (pid=0x%04X)\n", __func__, pid);
        return PRODUCT_ID_AIC8800D80N;
    }
    else if (vid == SDIO_VENDOR_ID_AIC8800D80N &&
             (pid == SDIO_DEVICE_ID_AIC8800D80WN ||
              pid == SDIO_DEVICE_ID_AIC8800D40WN))
    {
        DBG_SDIO_INF("%s: USE AIC8800D80WN (pid=0x%04X)\n", __func__, pid);
        return PRODUCT_ID_AIC8800D80N; /* shares the init path with D80N */
    }
    else if (vid == SDIO_VENDOR_ID_AIC8800D80X2 && pid == SDIO_DEVICE_ID_AIC8800D80X2)
    {
        DBG_SDIO_INF("%s: USE AIC8800D80X2\n", __func__);
        return PRODUCT_ID_AIC8800D80X2;
    }
    else
    {
        DBG_SDIO_ERR("%s: unknown VID=0x%04X, PID=0x%04X, fallback to compile-time\n",
                     __func__, vid, pid);
        return -1;
    }
}

/**
 * @brief Write intr_config_reg=0x07 again after firmware load to enable WiFi chip-side SDIO interrupts
 *
 * The register may not be ready during the bootrom stage (write fails); call this after
 * start_from_bootrom succeeds. Mirrors the source project aicwf_sdio_enable_irq_after_fw_boot().
 *
 * @return 0=success, -1=failure
 */
int aicwf_sdio_enable_irq_after_fw_boot(void)
{
    int ret;
    struct aic_sdio_dev *sdiodev = &sdio_dev;

    DBG_SDIO_INF("aicwf_sdio_enable_irq_after_fw_boot: retry write intr_config_reg=0x07\n");

    ret = aicwf_sdio_writeb_cmd52(sdiodev->sdio_reg.intr_config_reg, 0x07);
    if (!ret)
    {
        DBG_SDIO_ERR("%s: post-fw-boot write intr_config_reg still failed!\n", __func__);
        return -1;
    }

    DBG_SDIO_INF("aicwf_sdio_enable_irq_after_fw_boot: intr_config_reg=0x07 OK (WiFi IRQ enabled)\n");

    /* RX lost-interrupt software fallback takes effect from here (interrupt path and RX task are ready) */
    sdio_rx_recheck_ready = 1;
    return 0;
}

#endif /* CONFIG_SDIO_SUPPORT */
