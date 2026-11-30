/*
 * Copyright (C) 2018-2024 AICSemi Ltd.
 *
 * All Rights Reserved
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * SDIO port header: ops-dispatch macros.
 */

#ifndef _SDIO_PORT_H_
#define _SDIO_PORT_H_

#include "rtos_port.h"
#include "aic_co_list.h"
#include "aic_sdio_types.h"

/*
 * Runtime-configurable SDIO behavior flags.
 *
 * These were originally compile-time #define macros. However, since host
 * layer code (sdio_co.c) references them via #if directives, changing the
 * macros after the host library (.a) is built had no effect. Converting to
 * runtime variables allows platform code to set them at init time without
 * recompiling the host library.
 *
 * Platform defines and initializes these variables (typically in sdio_port.c).
 * Host code reads them at runtime via the extern declarations below.
 *
 * Default values are provided as _DEFAULT macros for platform convenience.
 */
/*
 * Default policy: RX is handled in a [dedicated task + semaphore] by default (=0, reference implementation, see 2a5bf32
 * "SDIO RX dedicated task mode by default"); switch to 1 only when the platform SDIO driver handles RX directly inside the ISR.
 * The runtime value is determined by the config_* variables below; the compile-time defaults here are only for platform initialization reference.
 * See the aic8800-porting, aic8800-release-adaptation and aic8800-sync SKILL.md files under aidoc/skill/.
 */
/* All three defaults are wrapped in #ifndef: platforms may override them at compile time with -DCONFIG_*_DEFAULT=<v>
 * (previously bare #define, which conflicted with -D and defeated the override - reported back from the goke platform, unconfirmed);
 * runtime overrides go through config_rxtask_insdio / config_irq_sus / aicwifi_sdio_rxdata_mode below. */
#ifndef CONFIG_RXTASK_INSDIO_DEFAULT
    #define CONFIG_RXTASK_INSDIO_DEFAULT    0   /**< RX in SDIO ISR context (1=in-ISR, 0=separate task, see strategy above) */
#endif
#ifndef CONFIG_RX_POLLING_DEFAULT
    #define CONFIG_RX_POLLING_DEFAULT       0   /**< RX data mode (0=interrupt-driven, 1=polling) */
#endif
#ifndef CONFIG_IRQ_SUS_DEFAULT
    #define CONFIG_IRQ_SUS_DEFAULT          0   /**< Re-enable SDIO IRQ after RX (0=no, 1=yes) */
#endif

extern uint8_t config_rxtask_insdio;    /**< runtime flag: CONFIG_RXTASK_INSDIO_DEFAULT */
extern uint8_t config_irq_sus;          /**< runtime flag: CONFIG_IRQ_SUS_DEFAULT */
extern unsigned char aicwifi_sdio_rxdata_mode; /**< runtime flag: CONFIG_RX_POLLING_DEFAULT (0=interrupt, 1=polling) */

/* Export variables (provided by platform or stubs) */
extern int msgcfm_poll_en;
extern uint8_t sdio_unexcept_test;
extern struct aic_sdio_dev sdio_dev;

#ifdef CONFIG_SDIO_ADMA
    extern unsigned char sdio_tx_buf_fill[512];
    extern unsigned char sdio_tx_buf_dummy[SDIO_TX_SLIST_MAX][8];
#endif

/* ---- SDIO abstraction — platform must implement ALL functions ---- */

/* Host control */
void aicwf_sdio_claim_host(uint32_t func_num);
void aicwf_sdio_release_host(uint32_t func_num);

/* ------------------------------------------------------------------
 * Bulk data transfer (CMD53) - ADMA contract between host and platform
 *
 * Non-ADMA (CONFIG_SDIO_ADMA not defined):
 *   src/dst = contiguous buffer, count = byte count; the platform must CacheClean before writes and CacheInvalidate after reads
 *   (or have the platform HAL do it internally).
 *
 * ADMA (CONFIG_SDIO_ADMA defined):
 *   aicwf_sdio_writesb(func, addr, sg_list, segcnt):
 *     src   = const sdio_sg_list *  (host has filled in buf/len for each segment, including the 8B SDIO header segment and the tail fill segment)
 *     count = number of segments (not bytes!)
 *     Platform duty: hand the sg to the platform DMA/descriptor machinery and do CacheClean + a sync barrier for each segment;
 *   aicwf_sdio_readsb(func, addr, dst, count):
 *     Single-buffer read under ADMA (the platform may implement it as one sg entry), the platform must CacheInvalidate;
 *   aicwf_sdio_writesb_msg(): control frames, always contiguous buffer + CacheClean (no ADMA aggregation).
 *
 * The platform must also provide (under CONFIG_SDIO_ADMA, declared below):
 *   sdio_tx_buf_fill[512] / sdio_tx_buf_dummy[SDIO_TX_SLIST_MAX][8] - cache-aligned; the host only fills in contents;
 *   PROTECT_TX_ADMA - ensures buffers are not recycled/rewritten before transmission completes
 *   (reference implementation: poll the DMA completion flag after sending before returning; without protection, host reuse of the aggregate buffer corrupts in-flight data).
 *
 * sdio_sg_list type source: port/inc/aic_sdio_types.h (the platform may use AICWF_SDIO_SG_LIST_EXTERNAL
 * to reuse the platform HAL type). The platform-side ADMA integration checklist and reference implementation are in the ADMA platform porting reference under aidoc/memory/.
 * ------------------------------------------------------------------ */
int  aicwf_sdio_readsb(uint32_t func_num, void *dst, unsigned int addr, int count);
int  aicwf_sdio_writesb(uint32_t func_num, unsigned int addr, void *src, int count);
int  aicwf_sdio_writesb_msg(uint32_t func_num, unsigned int addr, void *src, int count);

/* Register access (CMD52) */
bool aicwf_sdio_readb_cmd52(uint32_t addr, uint8_t *data);
bool aicwf_sdio_writeb_cmd52(uint32_t addr, uint8_t data);
bool aicwf_sdio_readb_cmd52_func2(uint32_t addr, uint8_t *data);
bool aicwf_sdio_writeb_cmd52_func2(uint32_t addr, uint8_t data);

/* Read the RX data pending count register (non-destructive read, sdio_co.c): the chip
 * clears the count automatically once the data is read out via CMD53; reading itself does not clear it. Used for RX interrupt-loss detection. */
bool aicwf_sdio_rx_cnt_read(uint8_t *cnt);

/* Write intr_config_reg after firmware load to enable the WiFi chip-side SDIO interrupt (sdio_port.c) */
int aicwf_sdio_enable_irq_after_fw_boot(void);

/* Initialization */
int  aicwf_sdio_func_init(uint16_t chipid, struct aic_sdio_dev *sdiodev);
int  aicwf_sdiov3_func_init(uint16_t chipid, struct aic_sdio_dev *sdiodev);
void aicwf_sdio_release_func2(void);

/* Interrupt */
bool aicwf_sdio_host_enable_isr(bool enable);
void aicwf_sdio_set_irq_handler(void (*cb)(void));
int  aicwf_sdio_interrupt_init(void);
void aicwf_sdio_isr(uint8_t en);

/* Driver registration */
int  aicwf_sdio_drv_register(void);

/* OOB (out-of-band interrupt) entry - called unconditionally by the host; whether it takes effect is up to the platform:
 * when the platform does not enable CONFIG_OOB it supplies an empty implementation, and the host has no notion of an OOB build switch.
 * Stage A: send the FW register patch (oob_enable + GPIO interrupt mapping)
 *   Timing: must be before start_app - the firmware app no longer accepts this configuration after boot,
 *         and the write blocks until the DBG_MEM_WRITE_CFM timeout (8000ms) and fails.
 *   Called by the host after patch_config and before start_from_bootrom in rwnx_fdrv_init. */
void aicwf_sdio_oob_fw_config(void);
/* Stage B: platform-side switchover (register platform GPIO IRQ + disable in-band IRQ + create OOB task)
 *   Timing: must be after start_app - aicwf_sdio_enable_irq_after_fw_boot() re-enables
 *         the in-band interrupt, and reversing the order lets in-band take OOB back.
 *   Called by the host at the end of rwnx_fdrv_init. */
void aicwf_sdio_oob_enable(void);
/* OOB teardown: unregister the platform GPIO IRQ + restore the in-band interrupt source and callback + clear the state flags.
 *   Called by the host at the start of aicwf_sdio_host_deinit() (repeatable, idempotent).
 *   Ensures stray GPIO interrupts after driver shutdown no longer access released RX channels; on the
 *   next init, stages A/B can take effect fully again. */
void aicwf_sdio_oob_disable(void);

#endif /* _SDIO_PORT_H_ */
