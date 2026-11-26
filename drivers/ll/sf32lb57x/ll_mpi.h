/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef __LL_MPI_H
#define __LL_MPI_H

#include <stdint.h>
#include "register.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @file ll_mpi.h
 * @brief Header-only low-level Memory Parallel Interface (MPI) APIs for SF32LB57x.
 *
 *        MPI is a multi-protocol external memory interface supporting QSPI NOR Flash,
 *        OPI PSRAM, and HyperBus devices. The command path exposes two command
 *        slots (CMDR1/CMDR2): command 2 is issued after command 1 with a TI2
 *        gap when CR.CMD2E is set.
 */

/*==============================================================================
 * Device Type & Control (DCR / CR)
 *============================================================================*/

/** @defgroup LL_MPI_PROTO Protocol Mode */
/** @{ */
#define LL_MPI_PROTO_XCCELA_OPI    (0x0UL)
#define LL_MPI_PROTO_XCCELA_LEGACY (0x1UL)
#define LL_MPI_PROTO_HYPERRAM      (0x2UL)
/** @} */

/** @defgroup LL_MPI_CS Command slot (CMDR1/CMDR2) */
/** @{ */
#define LL_MPI_CS_1 (1UL)
#define LL_MPI_CS_2 (2UL)
/** @} */

/** @defgroup LL_MPI_RB_SIZE Row Boundary Size (DCR.RBSIZE) */
/** @{ */
#define LL_MPI_RB_SIZE_NONE      (0x0UL) /**< No row boundary */
#define LL_MPI_RB_SIZE_16_BYTES  (0x1UL)
#define LL_MPI_RB_SIZE_32_BYTES  (0x2UL)
#define LL_MPI_RB_SIZE_64_BYTES  (0x3UL)
#define LL_MPI_RB_SIZE_128_BYTES (0x4UL)
#define LL_MPI_RB_SIZE_256_BYTES (0x5UL)
/** @} */

/** @defgroup LL_MPI_FIFOCR FIFO clear commands (write 1 to clear) */
/** @{ */
#define LL_MPI_FIFOCR_RX_CLR MPI_FIFOCR_RXCLR /**< Flush RX FIFO (bit 0) */
#define LL_MPI_FIFOCR_TX_CLR MPI_FIFOCR_TXCLR /**< Flush TX FIFO (bit 8) */
/** @} */

/**
 * @brief Abort the current transfer (CR.ABORT = 1).
 * @note The bit is cleared by hardware once the transfer has been cancelled.
 * @param[in] mpi MPI instance pointer.
 */
static inline void ll_mpi_abort(MPI_TypeDef *mpi)
{
    SET_BIT(mpi->CR, MPI_CR_ABORT);
}

/**
 * @brief Enable/disable AHB access to the memory window (CR.AHBDIS).
 * @param[in] mpi MPI instance pointer.
 * @param[in] en  1 = block AHB accesses, 0 = allow them.
 */
static inline void ll_mpi_set_ahb_access_disable(MPI_TypeDef *mpi, uint32_t en)
{
    MODIFY_REG(mpi->CR, MPI_CR_AHBDIS, en ? MPI_CR_AHBDIS : 0UL);
}

/**
 * @brief Set dual-flash mode (CR.DFM).
 * @param[in] mpi MPI instance pointer.
 * @param[in] en Non-zero to enable dual-flash mode, zero to disable.
 */
static inline void ll_mpi_set_dual_flash_mode(MPI_TypeDef *mpi, uint32_t en)
{
    MODIFY_REG(mpi->CR, MPI_CR_DFM, en ? MPI_CR_DFM : 0UL);
}

/**
 * @brief Enable/disable the x16 data mode (CR.MX16).
 * @param[in] mpi MPI instance pointer.
 * @param[in] en  1 = 16 data lines, 0 = 8 data lines.
 */
static inline void ll_mpi_set_x16_mode(MPI_TypeDef *mpi, uint32_t en)
{
    MODIFY_REG(mpi->CR, MPI_CR_MX16, en ? MPI_CR_MX16 : 0UL);
}

/**
 * @brief Enable/disable OPI (octal) mode (CR.OPIE).
 * @param[in] mpi MPI instance pointer.
 * @param[in] en  1 = drive the octal interface, 0 = quad interface.
 */
static inline void ll_mpi_set_opi_mode(MPI_TypeDef *mpi, uint32_t en)
{
    MODIFY_REG(mpi->CR, MPI_CR_OPIE, en ? MPI_CR_OPIE : 0UL);
}

/**
 * @brief Set the memory interface protocol.
 * @param[in] mpi   MPI instance pointer.
 * @param[in] proto Protocol mode: @ref LL_MPI_PROTO_XCCELA_OPI,
 *                  @ref LL_MPI_PROTO_XCCELA_LEGACY or @ref LL_MPI_PROTO_HYPERRAM.
 * @note The three modes map onto DCR.PROT as 0 (Xccela), 1 (Xccela legacy) and 2
 *       (HyperBus); the field also encodes UpSRAM (3), which has no LL mode yet.
 *       All three modes drive the octal interface, so CR.OPIE is enabled; clear it
 *       with ll_mpi_set_opi_mode() when a non-octal device is attached.
 */
static inline void ll_mpi_set_protocol(MPI_TypeDef *mpi, uint32_t proto)
{
    uint32_t dcr_bits = MPI_DCR_PROT_XCCELA;

    if (proto == LL_MPI_PROTO_XCCELA_LEGACY)
    {
        dcr_bits = MPI_DCR_PROT_XCCELA_LEGACY;
    }
    else if (proto == LL_MPI_PROTO_HYPERRAM)
    {
        dcr_bits = MPI_DCR_PROT_HYPER_BUS;
    }

    MODIFY_REG(mpi->DCR, MPI_DCR_PROT, dcr_bits);
    SET_BIT(mpi->CR, MPI_CR_OPIE);
}

/**
 * @brief Set status-match comparison mode (CR.SMM).
 * @param[in] mpi MPI instance pointer.
 * @param[in] mode 0 for AND mode, 1 for OR mode.
 */
static inline void ll_mpi_set_status_match_mode(MPI_TypeDef *mpi, uint32_t mode)
{
    MODIFY_REG(mpi->CR, MPI_CR_SMM, mode ? MPI_CR_SMM : 0UL);
}

/*==============================================================================
 * Command Slot & Protocol Configuration
 *============================================================================*/

/**
 * @brief Enable or disable status-match polling for a command sequence.
 * @param[in] mpi MPI instance pointer.
 * @param[in] cs Command slot, 1 or 2 (CMDR1/CMDR2).
 * @param[in] en Non-zero to enable status-match polling, zero to disable it.
 * @note Maps to CR.SME1 (command 1) or CR.SME2 (command 2). Invalid command slots are
 *       ignored.
 */
static inline void ll_mpi_set_status_match_enable(MPI_TypeDef *mpi, uint32_t cs, uint32_t en)
{
    if (cs == LL_MPI_CS_1)
    {
        MODIFY_REG(mpi->CR, MPI_CR_SME1, en ? MPI_CR_SME1 : 0UL);
    }
    else if (cs == LL_MPI_CS_2)
    {
        MODIFY_REG(mpi->CR, MPI_CR_SME2, en ? MPI_CR_SME2 : 0UL);
    }
}

/**
 * @brief Enable the CMD2 command execution (CR.CMD2E).
 * @param[in] mpi MPI instance pointer.
 */
static inline void ll_mpi_enable_command2(MPI_TypeDef *mpi)
{
    SET_BIT(mpi->CR, MPI_CR_CMD2E);
}

/**
 * @brief Disable the CMD2 command execution (CR.CMD2E).
 * @param[in] mpi MPI instance pointer.
 */
static inline void ll_mpi_disable_command2(MPI_TypeDef *mpi)
{
    CLEAR_BIT(mpi->CR, MPI_CR_CMD2E);
}

/*==============================================================================
 * Interrupt Enable (CR)
 *============================================================================*/

/**
 * @brief Enable the row-boundary interrupt (CR.RBXIE).
 * @param[in] mpi MPI instance pointer.
 */
static inline void ll_mpi_enable_row_boundary_interrupt(MPI_TypeDef *mpi)
{
    SET_BIT(mpi->CR, MPI_CR_RBXIE);
}

/**
 * @brief Disable the row-boundary interrupt (CR.RBXIE = 0).
 * @param[in] mpi MPI instance pointer.
 */
static inline void ll_mpi_disable_row_boundary_interrupt(MPI_TypeDef *mpi)
{
    CLEAR_BIT(mpi->CR, MPI_CR_RBXIE);
}

/**
 * @brief Enable the chip-select violation interrupt (CR.CSVIE).
 * @param[in] mpi MPI instance pointer.
 */
static inline void ll_mpi_enable_cs_violation_interrupt(MPI_TypeDef *mpi)
{
    SET_BIT(mpi->CR, MPI_CR_CSVIE);
}

/**
 * @brief Disable the chip-select violation interrupt (CR.CSVIE = 0).
 * @param[in] mpi MPI instance pointer.
 */
static inline void ll_mpi_disable_cs_violation_interrupt(MPI_TypeDef *mpi)
{
    CLEAR_BIT(mpi->CR, MPI_CR_CSVIE);
}

/**
 * @brief Enable the status match interrupt (CR.SMIE).
 * @param[in] mpi MPI instance pointer.
 */
static inline void ll_mpi_enable_status_match_interrupt(MPI_TypeDef *mpi)
{
    SET_BIT(mpi->CR, MPI_CR_SMIE);
}

/**
 * @brief Disable the status match interrupt (CR.SMIE = 0).
 * @param[in] mpi MPI instance pointer.
 */
static inline void ll_mpi_disable_status_match_interrupt(MPI_TypeDef *mpi)
{
    CLEAR_BIT(mpi->CR, MPI_CR_SMIE);
}

/**
 * @brief Enable the read overflow interrupt (CR.ROIE).
 * @param[in] mpi MPI instance pointer.
 */
static inline void ll_mpi_enable_read_overflow_interrupt(MPI_TypeDef *mpi)
{
    SET_BIT(mpi->CR, MPI_CR_ROIE);
}

/**
 * @brief Disable the read overflow interrupt (CR.ROIE = 0).
 * @param[in] mpi MPI instance pointer.
 */
static inline void ll_mpi_disable_read_overflow_interrupt(MPI_TypeDef *mpi)
{
    CLEAR_BIT(mpi->CR, MPI_CR_ROIE);
}

/**
 * @brief Enable the transfer overflow interrupt (CR.TOIE).
 * @param[in] mpi MPI instance pointer.
 */
static inline void ll_mpi_enable_transfer_overflow_interrupt(MPI_TypeDef *mpi)
{
    SET_BIT(mpi->CR, MPI_CR_TOIE);
}

/**
 * @brief Disable the transfer overflow interrupt (CR.TOIE = 0).
 * @param[in] mpi MPI instance pointer.
 */
static inline void ll_mpi_disable_transfer_overflow_interrupt(MPI_TypeDef *mpi)
{
    CLEAR_BIT(mpi->CR, MPI_CR_TOIE);
}

/**
 * @brief Enable the transfer complete interrupt (CR.TCIE).
 * @param[in] mpi MPI instance pointer.
 */
static inline void ll_mpi_enable_transfer_complete_interrupt(MPI_TypeDef *mpi)
{
    SET_BIT(mpi->CR, MPI_CR_TCIE);
}

/**
 * @brief Disable the transfer complete interrupt (CR.TCIE = 0).
 * @param[in] mpi MPI instance pointer.
 */
static inline void ll_mpi_disable_transfer_complete_interrupt(MPI_TypeDef *mpi)
{
    CLEAR_BIT(mpi->CR, MPI_CR_TCIE);
}

/**
 * @brief Select the continuous-transfer-region (CTR) mode (CR.CTRM).
 * @note The region itself is defined by @ref ll_mpi_set_ctr_addr and @ref
 *       ll_mpi_set_ctr_end_addr.
 * @param[in] mpi  MPI instance pointer.
 * @param[in] mode 1 = enable the CTR mode bit, 0 = clear it.
 */
static inline void ll_mpi_set_ctr_mode(MPI_TypeDef *mpi, uint32_t mode)
{
    MODIFY_REG(mpi->CR, MPI_CR_CTRM, mode ? MPI_CR_CTRM : 0UL);
}

/**
 * @brief Enable/disable the continuous-transfer region (CR.CTRE).
 * @param[in] mpi MPI instance pointer.
 * @param[in] en  1 = enable the CTR feature, 0 = disable it.
 */
static inline void ll_mpi_set_ctr_enable(MPI_TypeDef *mpi, uint32_t en)
{
    MODIFY_REG(mpi->CR, MPI_CR_CTRE, en ? MPI_CR_CTRE : 0UL);
}

/*==============================================================================
 * DMA
 *============================================================================*/

/**
 * @brief Enable the DMA request (CR.DMAE).
 * @param[in] mpi MPI instance pointer.
 */
static inline void ll_mpi_enable_dma(MPI_TypeDef *mpi)
{
    SET_BIT(mpi->CR, MPI_CR_DMAE);
}

/**
 * @brief Disable the DMA request (CR.DMAE = 0).
 * @param[in] mpi MPI instance pointer.
 */
static inline void ll_mpi_disable_dma(MPI_TypeDef *mpi)
{
    CLEAR_BIT(mpi->CR, MPI_CR_DMAE);
}

/**
 * @brief Set the value driven by the bus hold function (CR.HOLD).
 * @param[in] mpi   MPI instance pointer.
 * @param[in] value Hold value, 0 or 1.
 */
static inline void ll_mpi_set_hold_value(MPI_TypeDef *mpi, uint32_t value)
{
    MODIFY_REG(mpi->CR, MPI_CR_HOLD, value ? MPI_CR_HOLD : 0UL);
}

/**
 * @brief Enable/disable the bus hold function (CR.HOLDE).
 * @param[in] mpi MPI instance pointer.
 * @param[in] en  1 = enable the hold function, 0 = disable it.
 */
static inline void ll_mpi_set_hold_enable(MPI_TypeDef *mpi, uint32_t en)
{
    MODIFY_REG(mpi->CR, MPI_CR_HOLDE, en ? MPI_CR_HOLDE : 0UL);
}

/*==============================================================================
 * Write Protection
 *============================================================================*/

/**
 * @brief Clear the write-protect bit so writes are allowed (CR.WP = 0).
 * @param[in] mpi MPI instance pointer.
 */
static inline void ll_mpi_enable_write(MPI_TypeDef *mpi)
{
    CLEAR_BIT(mpi->CR, MPI_CR_WP);
}

/**
 * @brief Set the write-protect bit (CR.WP = 1).
 * @param[in] mpi MPI instance pointer.
 */
static inline void ll_mpi_disable_write(MPI_TypeDef *mpi)
{
    SET_BIT(mpi->CR, MPI_CR_WP);
}

/**
 * @brief Enable/disable write protection (CR.WPE).
 * @param[in] mpi MPI instance pointer.
 * @param[in] en  1 = enable write protection, 0 = disable it.
 */
static inline void ll_mpi_set_write_protect_enable(MPI_TypeDef *mpi, uint32_t en)
{
    MODIFY_REG(mpi->CR, MPI_CR_WPE, en ? MPI_CR_WPE : 0UL);
}

/*==============================================================================
 * Basic Control
 *============================================================================*/

/**
 * @brief Enable the MPI controller (CR.EN = 1).
 * @param[in] mpi MPI instance pointer.
 */
static inline void ll_mpi_enable(MPI_TypeDef *mpi)
{
    SET_BIT(mpi->CR, MPI_CR_EN);
}

/**
 * @brief Disable the MPI controller (CR.EN = 0).
 * @param[in] mpi MPI instance pointer.
 */
static inline void ll_mpi_disable(MPI_TypeDef *mpi)
{
    CLEAR_BIT(mpi->CR, MPI_CR_EN);
}

/**
 * @brief Check whether the MPI controller is enabled (CR.EN).
 * @param[in] mpi MPI instance pointer.
 * @return 1 when the controller is enabled, 0 otherwise.
 */
static inline uint32_t ll_mpi_is_enabled(MPI_TypeDef *mpi)
{
    return READ_BIT(mpi->CR, MPI_CR_EN) ? 1UL : 0UL;
}

/**
 * @brief Read the data register (DR) of an indirect transfer.
 * @param[in] mpi MPI instance pointer.
 * @return Data word received from the device.
 */
static inline uint32_t ll_mpi_read_data(MPI_TypeDef *mpi)
{
    return READ_REG(mpi->DR);
}

/**
 * @brief Write the data register (DR) of an indirect transfer.
 * @param[in] mpi  MPI instance pointer.
 * @param[in] data Data word to push into the transfer FIFO.
 */
static inline void ll_mpi_write_data(MPI_TypeDef *mpi, uint32_t data)
{
    WRITE_REG(mpi->DR, data);
}

/**
 * @brief Set fixed-latency mode (DCR.FIXLAT).
 * @param[in] mpi MPI instance pointer.
 * @param[in] en Non-zero to enable fixed latency, zero otherwise.
 */
/* SF32LB57x removed DCR.FIXLAT; the fixed-latency API is not available. */
/**
 * @brief Configure the chip-select timing in MPI clock cycles (DCR).
 * @param[in] mpi    MPI instance pointer.
 * @param[in] cslmax Maximum CS low time (CSLMAX).
 * @param[in] cslmin Minimum CS low time (CSLMIN).
 * @param[in] cshmin Minimum CS high time (CSHMIN).
 * @param[in] trcmin Minimum time between two read commands (TRCMIN).
 */
static inline void ll_mpi_set_cs_timing(MPI_TypeDef *mpi, uint32_t cslmax, uint32_t cslmin,
                                        uint32_t cshmin, uint32_t trcmin)
{
    MODIFY_REG(mpi->DCR, MPI_DCR_CSLMAX,
               MAKE_REG_VAL(cslmax, MPI_DCR_CSLMAX_Msk, MPI_DCR_CSLMAX_Pos));
    MODIFY_REG(mpi->DCR, MPI_DCR_CSLMIN,
               MAKE_REG_VAL(cslmin, MPI_DCR_CSLMIN_Msk, MPI_DCR_CSLMIN_Pos));
    MODIFY_REG(mpi->DCR, MPI_DCR_CSHMIN,
               MAKE_REG_VAL(cshmin, MPI_DCR_CSHMIN_Msk, MPI_DCR_CSHMIN_Pos));
    MODIFY_REG(mpi->DCR, MPI_DCR_TRCMIN,
               MAKE_REG_VAL(trcmin, MPI_DCR_TRCMIN_Msk, MPI_DCR_TRCMIN_Pos));
}

/**
 * @brief Set the row boundary size (DCR.RBSIZE).
 * @param[in] mpi MPI instance pointer.
 * @param[in] size Row boundary size, one of @ref LL_MPI_RB_SIZE.
 */
static inline void ll_mpi_set_row_boundary_size(MPI_TypeDef *mpi, uint32_t size)
{
    MODIFY_REG(mpi->DCR, MPI_DCR_RBSIZE,
               MAKE_REG_VAL(size, MPI_DCR_RBSIZE_Msk, MPI_DCR_RBSIZE_Pos));
}

/*==============================================================================
 * Clock Configuration
 *============================================================================*/

/**
 * @brief Set MPI clock prescaler divider.
 * @param[in] mpi MPI instance pointer.
 * @param[in] div Divider value; MCLK = FCLK / div (div 0 and 1 select /1).
 * @note FLASH clock = MCLK, PSRAM clock = MCLK / 2.
 */
static inline void ll_mpi_set_clock_div(MPI_TypeDef *mpi, uint8_t div)
{
    MODIFY_REG(mpi->PSCLR, MPI_PSCLR_DIV, div);
}

/*==============================================================================
 * Status & Interrupt
 *============================================================================*/

/**
 * @brief Check whether a transfer is in progress (SR.BUSY).
 * @param[in] mpi MPI instance pointer.
 * @return 1 while the controller is busy, 0 otherwise.
 */
static inline uint32_t ll_mpi_is_busy(MPI_TypeDef *mpi)
{
    return READ_BIT(mpi->SR, MPI_SR_BUSY) ? 1UL : 0UL;
}

/**
 * @brief Check whether the command bus is busy (SR.CMDBUSY).
 * @param[in] mpi MPI instance pointer.
 * @return 1 while a command is being issued, 0 otherwise.
 */
static inline uint32_t ll_mpi_is_cmd_busy(MPI_TypeDef *mpi)
{
    return READ_BIT(mpi->SR, MPI_SR_CMDBUSY) ? 1UL : 0UL;
}

/**
 * @brief Check whether the AHB bus is busy (SR.AHBBUSY).
 * @param[in] mpi MPI instance pointer.
 * @return 1 while an AHB access is in progress, 0 otherwise.
 */
static inline uint32_t ll_mpi_is_ahb_busy(MPI_TypeDef *mpi)
{
    return READ_BIT(mpi->SR, MPI_SR_AHBBUSY) ? 1UL : 0UL;
}

/**
 * @brief Read the idle flag (SR.IDLEF).
 * @param[in] mpi MPI instance pointer.
 * @return 1 when the flag is set, 0 otherwise.
 */
static inline uint32_t ll_mpi_is_idle(MPI_TypeDef *mpi)
{
    return READ_BIT(mpi->SR, MPI_SR_IDLEF) ? 1UL : 0UL;
}

/**
 * @brief Read the row-boundary interrupt flag (SR.RBXF).
 * @param[in] mpi MPI instance pointer.
 * @return 1 when the flag is set, 0 otherwise.
 */
static inline uint32_t ll_mpi_get_row_boundary_flag(MPI_TypeDef *mpi)
{
    return READ_BIT(mpi->SR, MPI_SR_RBXF) ? 1UL : 0UL;
}

/**
 * @brief Read the chip-select violation flag (SR.CSVF).
 * @param[in] mpi MPI instance pointer.
 * @return 1 when the flag is set, 0 otherwise.
 */
static inline uint32_t ll_mpi_get_cs_violation_flag(MPI_TypeDef *mpi)
{
    return READ_BIT(mpi->SR, MPI_SR_CSVF) ? 1UL : 0UL;
}

/**
 * @brief Read the status match flag (SR.SMF).
 * @param[in] mpi MPI instance pointer.
 * @return 1 when the flag is set, 0 otherwise.
 */
static inline uint32_t ll_mpi_get_status_match_flag(MPI_TypeDef *mpi)
{
    return READ_BIT(mpi->SR, MPI_SR_SMF) ? 1UL : 0UL;
}

/**
 * @brief Read the read overflow flag (SR.ROF).
 * @param[in] mpi MPI instance pointer.
 * @return 1 when the flag is set, 0 otherwise.
 */
static inline uint32_t ll_mpi_get_read_overflow_flag(MPI_TypeDef *mpi)
{
    return READ_BIT(mpi->SR, MPI_SR_ROF) ? 1UL : 0UL;
}

/**
 * @brief Read the transfer overflow flag (SR.TOF).
 * @param[in] mpi MPI instance pointer.
 * @return 1 when the flag is set, 0 otherwise.
 */
static inline uint32_t ll_mpi_get_transfer_overflow_flag(MPI_TypeDef *mpi)
{
    return READ_BIT(mpi->SR, MPI_SR_TOF) ? 1UL : 0UL;
}

/**
 * @brief Read the transfer complete flag (SR.TCF).
 * @param[in] mpi MPI instance pointer.
 * @return 1 when the flag is set, 0 otherwise.
 */
static inline uint32_t ll_mpi_get_transfer_complete_flag(MPI_TypeDef *mpi)
{
    return READ_BIT(mpi->SR, MPI_SR_TCF) ? 1UL : 0UL;
}

/**
 * @brief Clear the row-boundary flag (SCR.RBXFC = 1).
 * @param[in] mpi MPI instance pointer.
 */
static inline void ll_mpi_clear_row_boundary_flag(MPI_TypeDef *mpi)
{
    WRITE_REG(mpi->SCR, MPI_SCR_RBXFC);
}

/**
 * @brief Clear the chip-select violation flag (SCR.CSVFC = 1).
 * @param[in] mpi MPI instance pointer.
 */
static inline void ll_mpi_clear_cs_violation_flag(MPI_TypeDef *mpi)
{
    WRITE_REG(mpi->SCR, MPI_SCR_CSVFC);
}

/**
 * @brief Clear the status match flag (SCR.SMFC = 1).
 * @param[in] mpi MPI instance pointer.
 */
static inline void ll_mpi_clear_status_match_flag(MPI_TypeDef *mpi)
{
    WRITE_REG(mpi->SCR, MPI_SCR_SMFC);
}

/**
 * @brief Clear the read overflow flag (SCR.ROFC = 1).
 * @param[in] mpi MPI instance pointer.
 */
static inline void ll_mpi_clear_read_overflow_flag(MPI_TypeDef *mpi)
{
    WRITE_REG(mpi->SCR, MPI_SCR_ROFC);
}

/**
 * @brief Clear the transfer overflow flag (SCR.TOFC = 1).
 * @param[in] mpi MPI instance pointer.
 */
static inline void ll_mpi_clear_transfer_overflow_flag(MPI_TypeDef *mpi)
{
    WRITE_REG(mpi->SCR, MPI_SCR_TOFC);
}

/**
 * @brief Clear the transfer complete flag (SCR.TCFC = 1).
 * @param[in] mpi MPI instance pointer.
 */
static inline void ll_mpi_clear_transfer_complete_flag(MPI_TypeDef *mpi)
{
    WRITE_REG(mpi->SCR, MPI_SCR_TCFC);
}

/*==============================================================================
 * Command Execution (Command slot 1 / 2)
 *============================================================================*/

/**
 * @brief Configure one indirect read/write command slot (CMDRx/ARx/ABRx/DLRx/CCRx).
 * @note Only a write to CMDR1 starts a command sequence. Configuring slot 2
 *       (CMDR2) just loads command 2, which the controller issues after command 1
 *       with a TI2 gap once CR.CMD2E is set; it never starts a transfer on its
 *       own, so a caller waiting for completion after selecting slot 2 waits
 *       forever. Use @ref ll_mpi_enable_command2 and trigger the sequence by
 *       writing CMDR1 (see @ref ll_mpi_set_command_byte).
 * @note DLR.DLEN stores len - 1: the reference manual defines value n as
 *       transferring n + 1 bytes (0 means one byte). Invalid command slots and a
 *       zero length are ignored.
 * @param[in] mpi   MPI instance pointer.
 * @param[in] cs    Command slot, one of @ref LL_MPI_CS_1 / @ref LL_MPI_CS_2
 *                  (CMDR1/CMDR2, not a physical chip select).
 * @param[in] cmd   Command byte written to CMDR.
 * @param[in] addr  Address written to AR.
 * @param[in] alt   Alternate bytes written to ABR.
 * @param[in] dummy Number of dummy cycles (CCR.DCYC).
 * @param[in] len   Transfer length in bytes, 1..2^20.
 */
static inline void ll_mpi_set_command(MPI_TypeDef *mpi, uint32_t cs, uint8_t cmd, uint32_t addr,
                                      uint8_t alt, uint8_t dummy, uint32_t len)
{
    if ((cs != LL_MPI_CS_1) && (cs != LL_MPI_CS_2))
    {
        return;
    }
    if (len == 0U)
    {
        return;
    }
    if (cs == LL_MPI_CS_1)
    {
        WRITE_REG(mpi->AR1, addr);
        WRITE_REG(mpi->ABR1, (uint32_t)alt);
        WRITE_REG(mpi->DLR1, MAKE_REG_VAL(len - 1U, MPI_DLR1_DLEN_Msk, MPI_DLR1_DLEN_Pos));
        MODIFY_REG(mpi->CCR1, MPI_CCR1_DCYC,
                   MAKE_REG_VAL(dummy, MPI_CCR1_DCYC_Msk, MPI_CCR1_DCYC_Pos));
        WRITE_REG(mpi->CMDR1, (uint32_t)cmd);
    }
    else
    {
        WRITE_REG(mpi->AR2, addr);
        WRITE_REG(mpi->ABR2, (uint32_t)alt);
        WRITE_REG(mpi->DLR2, MAKE_REG_VAL(len - 1U, MPI_DLR2_DLEN_Msk, MPI_DLR2_DLEN_Pos));
        MODIFY_REG(mpi->CCR2, MPI_CCR2_DCYC,
                   MAKE_REG_VAL(dummy, MPI_CCR2_DCYC_Msk, MPI_CCR2_DCYC_Pos));
        WRITE_REG(mpi->CMDR2, (uint32_t)cmd);
    }
}

/**
 * @brief Set the command byte for a command slot (CMDRx).
 * @param[in] mpi MPI instance pointer.
 * @param[in] cs  Command slot, 1 or 2 (CMDR1/CMDR2).
 * @param[in] cmd Command byte.
 */
static inline void ll_mpi_set_command_byte(MPI_TypeDef *mpi, uint32_t cs, uint8_t cmd)
{
    if (cs == LL_MPI_CS_1)
    {
        WRITE_REG(mpi->CMDR1, (uint32_t)cmd);
    }
    else if (cs == LL_MPI_CS_2)
    {
        WRITE_REG(mpi->CMDR2, (uint32_t)cmd);
    }
}

/**
 * @brief Set the address for a command slot (ARx).
 * @param[in] mpi  MPI instance pointer.
 * @param[in] cs   Command slot, 1 or 2 (CMDR1/CMDR2).
 * @param[in] addr Address value.
 */
static inline void ll_mpi_set_address(MPI_TypeDef *mpi, uint32_t cs, uint32_t addr)
{
    if (cs == LL_MPI_CS_1)
    {
        WRITE_REG(mpi->AR1, addr);
    }
    else if (cs == LL_MPI_CS_2)
    {
        WRITE_REG(mpi->AR2, addr);
    }
}

/**
 * @brief Set the alternate bytes for a command slot (ABRx).
 * @param[in] mpi MPI instance pointer.
 * @param[in] cs  Command slot, 1 or 2 (CMDR1/CMDR2).
 * @param[in] alt Alternate byte value.
 */
static inline void ll_mpi_set_alt_bytes(MPI_TypeDef *mpi, uint32_t cs, uint32_t alt)
{
    if (cs == LL_MPI_CS_1)
    {
        WRITE_REG(mpi->ABR1, alt);
    }
    else if (cs == LL_MPI_CS_2)
    {
        WRITE_REG(mpi->ABR2, alt);
    }
}

/**
 * @brief Set the data length for a command slot (DLRx.DLEN, stores len-1).
 * @note DLR.DLEN stores len-1: the reference manual defines value n as transferring
 *       n+1 bytes (0 means one byte).
 * @param[in] mpi MPI instance pointer.
 * @param[in] cs  Command slot, 1 or 2 (CMDR1/CMDR2).
 * @param[in] len Data length in bytes (must be > 0).
 */
static inline void ll_mpi_set_data_length(MPI_TypeDef *mpi, uint32_t cs, uint32_t len)
{
    if (cs == LL_MPI_CS_1)
    {
        MODIFY_REG(mpi->DLR1, MPI_DLR1_DLEN,
                   MAKE_REG_VAL(len - 1U, MPI_DLR1_DLEN_Msk, MPI_DLR1_DLEN_Pos));
    }
    else if (cs == LL_MPI_CS_2)
    {
        MODIFY_REG(mpi->DLR2, MPI_DLR2_DLEN,
                   MAKE_REG_VAL(len - 1U, MPI_DLR2_DLEN_Msk, MPI_DLR2_DLEN_Pos));
    }
}

/**
 * @brief Write the raw communication configuration register (CCR) for a chip
 *        select.
 * @param[in] mpi MPI instance pointer.
 * @param[in] cs  Command slot, 1 or 2 (CMDR1/CMDR2).
 * @param[in] ccr Raw CCR value (pre-encoded protocol fields).
 */
static inline void ll_mpi_write_command_config(MPI_TypeDef *mpi, uint32_t cs, uint32_t ccr)
{
    if (cs == LL_MPI_CS_1)
    {
        WRITE_REG(mpi->CCR1, ccr);
    }
    else if (cs == LL_MPI_CS_2)
    {
        WRITE_REG(mpi->CCR2, ccr);
    }
}

/**
 * @brief Configure the communication configuration register (CCR) for a chip
 *        select.
 * @param[in] mpi MPI instance pointer.
 * @param[in] cs Command slot, 1 or 2 (CMDR1/CMDR2).
 * @param[in] imode Instruction mode.
 * @param[in] admode Address mode.
 * @param[in] adsize Address size.
 * @param[in] abmode Alternate byte mode.
 * @param[in] absize Alternate byte size.
 * @param[in] dcyc Dummy cycles.
 * @param[in] dmode Data mode.
 * @param[in] fmode Function mode, 0 for read and 1 for write.
 */
static inline void ll_mpi_set_command_config(MPI_TypeDef *mpi, uint32_t cs, uint32_t imode,
        uint32_t admode, uint32_t adsize, uint32_t abmode,
        uint32_t absize, uint32_t dcyc, uint32_t dmode,
        uint32_t fmode)
{
    if ((cs != LL_MPI_CS_1) && (cs != LL_MPI_CS_2))
    {
        return;
    }
    if (cs == LL_MPI_CS_1)
    {
        WRITE_REG(mpi->CCR1,
                  MAKE_REG_VAL(imode, MPI_CCR1_IMODE_Msk, MPI_CCR1_IMODE_Pos) |
                  MAKE_REG_VAL(admode, MPI_CCR1_ADMODE_Msk, MPI_CCR1_ADMODE_Pos) |
                  MAKE_REG_VAL(adsize, MPI_CCR1_ADSIZE_Msk, MPI_CCR1_ADSIZE_Pos) |
                  MAKE_REG_VAL(abmode, MPI_CCR1_ABMODE_Msk, MPI_CCR1_ABMODE_Pos) |
                  MAKE_REG_VAL(absize, MPI_CCR1_ABSIZE_Msk, MPI_CCR1_ABSIZE_Pos) |
                  MAKE_REG_VAL(dcyc, MPI_CCR1_DCYC_Msk, MPI_CCR1_DCYC_Pos) |
                  MAKE_REG_VAL(dmode, MPI_CCR1_DMODE_Msk, MPI_CCR1_DMODE_Pos) |
                  MAKE_REG_VAL(fmode, MPI_CCR1_FMODE_Msk, MPI_CCR1_FMODE_Pos));
    }
    else
    {
        WRITE_REG(mpi->CCR2,
                  MAKE_REG_VAL(imode, MPI_CCR2_IMODE_Msk, MPI_CCR2_IMODE_Pos) |
                  MAKE_REG_VAL(admode, MPI_CCR2_ADMODE_Msk, MPI_CCR2_ADMODE_Pos) |
                  MAKE_REG_VAL(adsize, MPI_CCR2_ADSIZE_Msk, MPI_CCR2_ADSIZE_Pos) |
                  MAKE_REG_VAL(abmode, MPI_CCR2_ABMODE_Msk, MPI_CCR2_ABMODE_Pos) |
                  MAKE_REG_VAL(absize, MPI_CCR2_ABSIZE_Msk, MPI_CCR2_ABSIZE_Pos) |
                  MAKE_REG_VAL(dcyc, MPI_CCR2_DCYC_Msk, MPI_CCR2_DCYC_Pos) |
                  MAKE_REG_VAL(dmode, MPI_CCR2_DMODE_Msk, MPI_CCR2_DMODE_Pos) |
                  MAKE_REG_VAL(fmode, MPI_CCR2_FMODE_Msk, MPI_CCR2_FMODE_Pos));
    }
}

/**
 * @brief Set the AHB write command (HCMDR.WCMD).
 * @param[in] mpi MPI instance pointer.
 * @param[in] cmd Write command byte.
 */
static inline void ll_mpi_set_ahb_write_command(MPI_TypeDef *mpi, uint8_t cmd)
{
    MODIFY_REG(mpi->HCMDR, MPI_HCMDR_WCMD,
               MAKE_REG_VAL(cmd, MPI_HCMDR_WCMD_Msk, MPI_HCMDR_WCMD_Pos));
}

/**
 * @brief Set the AHB read command (HCMDR.RCMD).
 * @param[in] mpi MPI instance pointer.
 * @param[in] cmd Read command byte.
 */
static inline void ll_mpi_set_ahb_read_command(MPI_TypeDef *mpi, uint8_t cmd)
{
    MODIFY_REG(mpi->HCMDR, MPI_HCMDR_RCMD,
               MAKE_REG_VAL(cmd, MPI_HCMDR_RCMD_Msk, MPI_HCMDR_RCMD_Pos));
}

/**
 * @brief Set the AHB alternate bytes (HRABR).
 * @param[in] mpi MPI instance pointer.
 * @param[in] alt Alternate byte value.
 */
static inline void ll_mpi_set_ahb_alt_bytes(MPI_TypeDef *mpi, uint32_t alt)
{
    WRITE_REG(mpi->HRABR, alt);
}

/*==============================================================================
 * AHB Command Configuration
 *============================================================================*/

/**
 * @brief Set the AHB read command configuration (HRCCR).
 * @param[in] mpi MPI instance pointer.
 * @param[in] ccr Raw HRCCR value.
 */
static inline void ll_mpi_set_ahb_read_config(MPI_TypeDef *mpi, uint32_t ccr)
{
    const uint32_t valid_mask = MPI_HRCCR_DMODE | MPI_HRCCR_DCYC |
                                MPI_HRCCR_ABSIZE | MPI_HRCCR_ABMODE |
                                MPI_HRCCR_ADSIZE | MPI_HRCCR_ADMODE | MPI_HRCCR_IMODE;

    WRITE_REG(mpi->HRCCR, ccr & valid_mask);
}

/**
 * @brief Set the AHB write alternate byte register (HWABR.ABYTE).
 * @param[in] mpi   MPI instance pointer.
 * @param[in] abyte Alternate byte value.
 */
static inline void ll_mpi_set_ahb_write_alt_bytes(MPI_TypeDef *mpi, uint32_t abyte)
{
    WRITE_REG(mpi->HWABR, abyte);
}

/**
 * @brief Set the AHB write command configuration (HWCCR).
 * @param[in] mpi MPI instance pointer.
 * @param[in] ccr Raw HWCCR value.
 */
static inline void ll_mpi_set_ahb_write_config(MPI_TypeDef *mpi, uint32_t ccr)
{
    const uint32_t valid_mask = MPI_HWCCR_DMODE | MPI_HWCCR_DCYC |
                                MPI_HWCCR_ABSIZE | MPI_HWCCR_ABMODE |
                                MPI_HWCCR_ADSIZE | MPI_HWCCR_ADMODE | MPI_HWCCR_IMODE;

    WRITE_REG(mpi->HWCCR, ccr & valid_mask);
}

/*==============================================================================
 * FIFO
 *============================================================================*/

/**
 * @brief Flush both TX and RX FIFOs (FIFOCR.TXCLR, FIFOCR.RXCLR).
 * @note RXCLR (bit 0) and TXCLR (bit 8) are two independent write-1-to-clear
 *       commands. TXSLOTS (bits 14:10) holds the TX FIFO DMA request threshold
 *       and must be preserved, while RXE/TXF (bits 1 and 9) are read-only
 *       status bits and are not written back.
 * @param[in] mpi MPI instance pointer.
 */
static inline void ll_mpi_flush_fifo(MPI_TypeDef *mpi)
{
    uint32_t fifocr = READ_REG(mpi->FIFOCR) & MPI_FIFOCR_TXSLOTS;

    WRITE_REG(mpi->FIFOCR, fifocr | LL_MPI_FIFOCR_RX_CLR | LL_MPI_FIFOCR_TX_CLR);
}

/**
 * @brief Set the FIFO TX slots (FIFOCR.TXSLOTS).
 * @param[in] mpi   MPI instance pointer.
 * @param[in] slots TX slots value.
 */
static inline void ll_mpi_set_fifo_tx_slots(MPI_TypeDef *mpi, uint32_t slots)
{
    MODIFY_REG(mpi->FIFOCR, MPI_FIFOCR_TXSLOTS,
               MAKE_REG_VAL(slots, MPI_FIFOCR_TXSLOTS_Msk, MPI_FIFOCR_TXSLOTS_Pos));
}

/**
 * @brief Check whether the TX FIFO is full (FIFOCR.TXF).
 * @param[in] mpi MPI instance pointer.
 * @return 1 when the TX FIFO is full, 0 otherwise.
 */
static inline uint32_t ll_mpi_is_tx_fifo_full(MPI_TypeDef *mpi)
{
    return READ_BIT(mpi->FIFOCR, MPI_FIFOCR_TXF) ? 1UL : 0UL;
}

/**
 * @brief Check whether the RX FIFO is empty (FIFOCR.RXE).
 * @param[in] mpi MPI instance pointer.
 * @return 1 when the RX FIFO is empty, 0 otherwise.
 */
static inline uint32_t ll_mpi_is_rx_fifo_empty(MPI_TypeDef *mpi)
{
    return READ_BIT(mpi->FIFOCR, MPI_FIFOCR_RXE) ? 1UL : 0UL;
}

/*==============================================================================
 * Clock Signal Control (MISCR)
 *============================================================================*/

/**
 * @brief Set the read-data latency bit (MISCR.LC2DLY).
 * @param[in] mpi MPI instance pointer.
 * @param[in] dly Latency select, 0 or 1.
 */
static inline void ll_mpi_set_lc2dly(MPI_TypeDef *mpi, uint32_t dly)
{
    MODIFY_REG(mpi->MISCR, MPI_MISCR_LC2DLY, dly ? MPI_MISCR_LC2DLY : 0UL);
}

/**
 * @brief Set the SCK clock inversion (MISCR.SCKINV).
 * @param[in] mpi     MPI instance pointer.
 * @param[in] invert Non-zero to invert SCK, zero otherwise.
 */
static inline void ll_mpi_set_sck_invert(MPI_TypeDef *mpi, uint32_t invert)
{
    MODIFY_REG(mpi->MISCR, MPI_MISCR_SCKINV, invert ? MPI_MISCR_SCKINV : 0UL);
}

/**
 * @brief Set the SCK delay (MISCR.SCKDLY).
 * @param[in] mpi MPI instance pointer.
 * @param[in] dly SCK delay value.
 */
static inline void ll_mpi_set_sck_delay(MPI_TypeDef *mpi, uint32_t dly)
{
    MODIFY_REG(mpi->MISCR, MPI_MISCR_SCKDLY,
               MAKE_REG_VAL(dly, MPI_MISCR_SCKDLY_Msk, MPI_MISCR_SCKDLY_Pos));
}

/**
 * @brief Set the DQS delay of the receive path (MISCR.DQSDLY).
 * @param[in] mpi MPI instance pointer.
 * @param[in] dly DQS delay value.
 */
static inline void ll_mpi_set_dqs_delay(MPI_TypeDef *mpi, uint32_t dly)
{
    MODIFY_REG(mpi->MISCR, MPI_MISCR_DQSDLY,
               MAKE_REG_VAL(dly, MPI_MISCR_DQSDLY_Msk, MPI_MISCR_DQSDLY_Pos));
}

/*==============================================================================
 * Calibration
 *============================================================================*/

/**
 * @brief Start MPI delay calibration (CALCR.START).
 * @param[in] mpi MPI instance pointer.
 */
static inline void ll_mpi_calibration_enable(MPI_TypeDef *mpi)
{
    SET_BIT(mpi->CALCR, MPI_CALCR_START);
}

/**
 * @brief Stop MPI delay calibration (CALCR.STOP).
 * @param[in] mpi MPI instance pointer.
 */
static inline void ll_mpi_calibration_disable(MPI_TypeDef *mpi)
{
    SET_BIT(mpi->CALCR, MPI_CALCR_STOP);
}

/**
 * @brief Get the OPI calibration clock phase (CALRR.CSMP).
 * @param[in] mpi MPI instance pointer.
 * @return Calibration clock phase 0 or 1.
 */
static inline uint32_t ll_mpi_get_calibration_clk_phase(MPI_TypeDef *mpi)
{
    return GET_REG_VAL2(mpi->CALRR, MPI_CALRR_CSMP);
}

/**
 * @brief Get the OPI calibration feedback data (CALRR.DSMP).
 * @param[in] mpi MPI instance pointer.
 * @return Calibration data.
 */
static inline uint32_t ll_mpi_get_calibration_data(MPI_TypeDef *mpi)
{
    return GET_REG_VAL2(mpi->CALRR, MPI_CALRR_DSMP);
}

/**
 * @brief Set the CTR starting address (CTRSAR.SA[31:10]).
 * @param[in] mpi  MPI instance pointer.
 * @param[in] addr Starting address (word-aligned; low 10 bits ignored).
 */
static inline void ll_mpi_set_ctr_start_address(MPI_TypeDef *mpi, uint32_t addr)
{
    WRITE_REG(mpi->CTRSAR, addr & MPI_CTRSAR_SA_Msk);
}

/**
 * @brief Set the CTR ending address (CTREAR.EA[31:10]).
 * @param[in] mpi  MPI instance pointer.
 * @param[in] addr Ending address (word-aligned; low 10 bits ignored).
 */
static inline void ll_mpi_set_ctr_end_address(MPI_TypeDef *mpi, uint32_t addr)
{
    WRITE_REG(mpi->CTREAR, addr & MPI_CTREAR_EA_Msk);
}

/**
 * @brief Set the nonce A (NONCEA).
 * @param[in] mpi   MPI instance pointer.
 * @param[in] nonce Nonce A value.
 */
static inline void ll_mpi_set_nonce_a(MPI_TypeDef *mpi, uint32_t nonce)
{
    WRITE_REG(mpi->NONCEA, nonce);
}

/**
 * @brief Set the nonce B (NONCEB).
 * @param[in] mpi   MPI instance pointer.
 * @param[in] nonce Nonce B value.
 */
static inline void ll_mpi_set_nonce_b(MPI_TypeDef *mpi, uint32_t nonce)
{
    WRITE_REG(mpi->NONCEB, nonce);
}

/**
 * @brief Set the address aliasing starting address (AASAR.SA[31:10]).
 * @param[in] mpi  MPI instance pointer.
 * @param[in] addr Starting address of the aliasing area.
 */
static inline void ll_mpi_set_aa_start_address(MPI_TypeDef *mpi, uint32_t addr)
{
    WRITE_REG(mpi->AASAR, addr & MPI_AASAR_SA_Msk);
}

/**
 * @brief Set the address aliasing ending address (AAEAR.EA[31:10]).
 * @param[in] mpi  MPI instance pointer.
 * @param[in] addr Ending address of the aliasing area.
 */
static inline void ll_mpi_set_aa_end_address(MPI_TypeDef *mpi, uint32_t addr)
{
    WRITE_REG(mpi->AAEAR, addr & MPI_AAEAR_EA_Msk);
}

/**
 * @brief Set the address aliasing offset address (AAOAR.OA[31:10]).
 * @param[in] mpi  MPI instance pointer.
 * @param[in] addr Offset applied to addresses inside the aliasing area.
 */
static inline void ll_mpi_set_aa_offset_address(MPI_TypeDef *mpi, uint32_t addr)
{
    WRITE_REG(mpi->AAOAR, addr & MPI_AAOAR_OA_Msk);
}

/**
 * @brief Set the command interval register (CIR).
 * @param[in] mpi MPI instance pointer.
 * @param[in] val Raw CIR value.
 */
static inline void ll_mpi_set_comm_interval(MPI_TypeDef *mpi, uint32_t val)
{
    WRITE_REG(mpi->CIR, val & (MPI_CIR_INTERVAL2 | MPI_CIR_INTERVAL1));
}

/**
 * @brief Set the status match value (SMR).
 * @param[in] mpi   MPI instance pointer.
 * @param[in] value Value compared against the device status word.
 */
static inline void ll_mpi_set_status_match_value(MPI_TypeDef *mpi, uint32_t value)
{
    WRITE_REG(mpi->SMR, value);
}

/**
 * @brief Set the status match mask (SMKR).
 * @param[in] mpi  MPI instance pointer.
 * @param[in] mask Bits set in the mask are compared, cleared bits are ignored.
 */
static inline void ll_mpi_set_status_match_mask(MPI_TypeDef *mpi, uint32_t mask)
{
    WRITE_REG(mpi->SMKR, mask);
}

/**
 * @brief Set the timing register (TIMR).
 * @param[in] mpi MPI instance pointer.
 * @param[in] val Raw TIMR value.
 */
static inline void ll_mpi_set_timing(MPI_TypeDef *mpi, uint32_t val)
{
    WRITE_REG(mpi->TIMR, val);
}

/**
 * @brief Read the watchdog timeout flag (WDTR.TOF).
 * @param[in] mpi MPI instance pointer.
 * @return 1 when the watchdog timed out, 0 otherwise.
 */
static inline uint32_t ll_mpi_get_watchdog_timeout_flag(MPI_TypeDef *mpi)
{
    return READ_BIT(mpi->WDTR, MPI_WDTR_TOF) ? 1UL : 0UL;
}

/*==============================================================================
 * Watchdog
 *============================================================================*/

/**
 * @brief Set the MPI watchdog timer value (WDTR).
 * @param[in] mpi MPI instance pointer.
 * @param[in] val Watchdog timer value.
 */
static inline void ll_mpi_set_watchdog(MPI_TypeDef *mpi, uint32_t val)
{
    WRITE_REG(mpi->WDTR, val & (MPI_WDTR_EN | MPI_WDTR_TIMEOUT));
}

/*==============================================================================
 * Chip Select Configuration (CR2)
 *============================================================================*/

/**
 * @brief Enable the second chip select (CR2.CS2E = 1).
 * @param[in] mpi MPI instance pointer.
 */
static inline void ll_mpi_enable_cs2(MPI_TypeDef *mpi)
{
    SET_BIT(mpi->CR2, MPI_CR2_CS2E);
}

/**
 * @brief Disable the second chip select (CR2.CS2E = 0).
 * @param[in] mpi MPI instance pointer.
 */
static inline void ll_mpi_disable_cs2(MPI_TypeDef *mpi)
{
    CLEAR_BIT(mpi->CR2, MPI_CR2_CS2E);
}

/**
 * @brief Set the chip-select 1 window size field (CR2.CS1SIZE).
 * @param[in] mpi  MPI instance pointer.
 * @param[in] size 3-bit size field value.
 */
static inline void ll_mpi_set_cs1_size(MPI_TypeDef *mpi, uint32_t size)
{
    MODIFY_REG(mpi->CR2, MPI_CR2_CS1SIZE,
               MAKE_REG_VAL(size, MPI_CR2_CS1SIZE_Msk, MPI_CR2_CS1SIZE_Pos));
}

/**
 * @brief Set the loop-command count of the command 2 transfer (CR2.LOOP).
 * @param[in] mpi  MPI instance pointer.
 * @param[in] loop Loop count value.
 */
static inline void ll_mpi_set_loop_command(MPI_TypeDef *mpi, uint32_t loop)
{
    MODIFY_REG(mpi->CR2, MPI_CR2_LOOP,
               MAKE_REG_VAL(loop, MPI_CR2_LOOP_Msk, MPI_CR2_LOOP_Pos));
}

/**
 * @brief Set the command format bit (DCR2.CFMT).
 * @param[in] mpi MPI instance pointer.
 * @param[in] fmt Command format select, 0 or 1.
 */
static inline void ll_mpi_set_cfmt(MPI_TypeDef *mpi, uint32_t fmt)
{
    MODIFY_REG(mpi->DCR2, MPI_DCR2_CFMT, fmt ? MPI_DCR2_CFMT : 0UL);
}

/**
 * @brief Set the bus type bit (DCR2.BTYPE).
 * @param[in] mpi  MPI instance pointer.
 * @param[in] type Bus type select, 0 or 1.
 */
static inline void ll_mpi_set_btype(MPI_TypeDef *mpi, uint32_t type)
{
    MODIFY_REG(mpi->DCR2, MPI_DCR2_BTYPE, type ? MPI_DCR2_BTYPE : 0UL);
}

/**
 * @brief Set the APM32 falling-edge TCPH (DCR2.TCPHW).
 * @param[in] mpi   MPI instance pointer.
 * @param[in] tcphw TCPH falling value (4 bits).
 */
static inline void ll_mpi_set_apm32_tcphw(MPI_TypeDef *mpi, uint32_t tcphw)
{
    MODIFY_REG(mpi->DCR2, MPI_DCR2_TCPHW,
               MAKE_REG_VAL(tcphw, MPI_DCR2_TCPHW_Msk, MPI_DCR2_TCPHW_Pos));
}

/**
 * @brief Set the APM32 rising-edge TCPH (DCR2.TCPHR).
 * @param[in] mpi   MPI instance pointer.
 * @param[in] tcphr TCPH rising value (4 bits).
 */
static inline void ll_mpi_set_apm32_tcphr(MPI_TypeDef *mpi, uint32_t tcphr)
{
    MODIFY_REG(mpi->DCR2, MPI_DCR2_TCPHR,
               MAKE_REG_VAL(tcphr, MPI_DCR2_TCPHR_Msk, MPI_DCR2_TCPHR_Pos));
}

/**
 * @brief Set the command 2 start address (CTRSAR2.SA[31:10]).
 * @note Same encoding as @ref ll_mpi_set_ctr_start_address: the raw address is
 *       masked into the field, so the low 10 bits are dropped (1 KB alignment).
 * @param[in] mpi  MPI instance pointer.
 * @param[in] addr Start address of the command 2 region.
 */
static inline void ll_mpi_set_command2_start_address(MPI_TypeDef *mpi, uint32_t addr)
{
    WRITE_REG(mpi->CTRSAR2, addr & MPI_CTRSAR2_SA_Msk);
}

/**
 * @brief Set the command 2 end address (CTREAR2.EA[31:10]).
 * @note Same encoding as @ref ll_mpi_set_ctr_end_address: the raw address is
 *       masked into the field, so the low 10 bits are dropped (1 KB alignment).
 * @param[in] mpi  MPI instance pointer.
 * @param[in] addr End address of the command 2 region.
 */
static inline void ll_mpi_set_command2_end_address(MPI_TypeDef *mpi, uint32_t addr)
{
    WRITE_REG(mpi->CTREAR2, addr & MPI_CTREAR2_EA_Msk);
}

/**
 * @brief Set the command 2 nonce A (NONCEA2).
 * @param[in] mpi   MPI instance pointer.
 * @param[in] nonce Nonce A value.
 */
static inline void ll_mpi_set_nonce2_a(MPI_TypeDef *mpi, uint32_t nonce)
{
    WRITE_REG(mpi->NONCEA2, nonce);
}

/**
 * @brief Set the command 2 nonce B (NONCEB2).
 * @param[in] mpi   MPI instance pointer.
 * @param[in] nonce Nonce B value.
 */
static inline void ll_mpi_set_nonce2_b(MPI_TypeDef *mpi, uint32_t nonce)
{
    WRITE_REG(mpi->NONCEB2, nonce);
}

/**
 * @brief Select the internal signal exported for debug (DBGR.DBGSEL).
 * @param[in] mpi MPI instance pointer.
 * @param[in] sel Debug signal selection value.
 */
static inline void ll_mpi_set_debug_select(MPI_TypeDef *mpi, uint32_t sel)
{
    MODIFY_REG(mpi->DBGR, MPI_DBGR_DBGSEL,
               MAKE_REG_VAL(sel, MPI_DBGR_DBGSEL_Msk, MPI_DBGR_DBGSEL_Pos));
}

/**
 * @brief Read the PHY state (DBGR.PHY_STATE).
 * @param[in] mpi MPI instance pointer.
 * @return Current PHY state field value.
 */
static inline uint32_t ll_mpi_get_phy_state(MPI_TypeDef *mpi)
{
    return GET_REG_VAL2(mpi->DBGR, MPI_DBGR_PHY_STATE);
}

/**
 * @brief Read the AHB1 master identifier (DBGR.AHB1_MASTER).
 * @param[in] mpi MPI instance pointer.
 * @return AHB1 master field value.
 */
static inline uint32_t ll_mpi_get_ahb1_master(MPI_TypeDef *mpi)
{
    return GET_REG_VAL2(mpi->DBGR, MPI_DBGR_AHB1_MASTER);
}

/**
 * @brief Read the AHB1 bus state (DBGR.AHB1_STATE).
 * @param[in] mpi MPI instance pointer.
 * @return AHB1 state field value.
 */
static inline uint32_t ll_mpi_get_ahb1_state(MPI_TypeDef *mpi)
{
    return GET_REG_VAL2(mpi->DBGR, MPI_DBGR_AHB1_STATE);
}

/**
 * @brief Read the AHB0 master identifier (DBGR.AHB0_MASTER).
 * @param[in] mpi MPI instance pointer.
 * @return AHB0 master field value.
 */
static inline uint32_t ll_mpi_get_ahb0_master(MPI_TypeDef *mpi)
{
    return GET_REG_VAL2(mpi->DBGR, MPI_DBGR_AHB0_MASTER);
}

/**
 * @brief Read the AHB0 bus state (DBGR.AHB0_STATE).
 * @param[in] mpi MPI instance pointer.
 * @return AHB0 state field value.
 */
static inline uint32_t ll_mpi_get_ahb0_state(MPI_TypeDef *mpi)
{
    return GET_REG_VAL2(mpi->DBGR, MPI_DBGR_AHB0_STATE);
}

#ifdef __cplusplus
}
#endif

#endif /* __LL_MPI_H */
