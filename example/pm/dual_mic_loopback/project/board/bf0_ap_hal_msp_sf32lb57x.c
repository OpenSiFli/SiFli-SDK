/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <rtthread.h>
#include <rthw.h>
#include "bf0_hal.h"
#include "system_bf0_ap.h"

#if !defined(BF0_HCPU) || !defined(BSP_USING_NOR_FLASH2) || \
    defined(BSP_ENABLE_MPI1) || defined(BSP_ENABLE_MPI3) || defined(BSP_USING_PSRAM) || \
    defined(BSP_USING_LCD) || defined(BSP_USING_SDMMC1) || defined(BSP_USING_SDMMC2) || \
    defined(BSP_USING_GPIO) || defined(BSP_USING_ACPU) || defined(USING_ACPU_CTRL_FWK)
    #error The N1 audio profile requires MPI2 NOR, unused GPIO1 and ACPU, and no other DLL2 users
#endif

#define LP_REQUESTS (HPSYS_AON_ISSR_HP2LP_REQ | HPSYS_AON_ISSR_LP2HP_REQ)

/** @brief Switch the N1 XIP clock before RT-Thread starts peripheral DMA. */
HAL_RAM_RET_CODE_SECT(HAL_PostMspInit, void HAL_PostMspInit(void))
{
    if (SystemPowerOnModeGet() == PM_STANDBY_BOOT)
        return;

    /* The N1 BSP already configures PA55 (ADC1P). */
    HAL_PIN_Set_Analog(PAD_PA10, 1);
    HAL_RCC_DisableModule(RCC_MOD_USART2);
    HAL_RCC_DisableModule(RCC_MOD_USART3);
    HAL_RCC_DisableModule(RCC_MOD_I2C1);
    HAL_RCC_DisableModule(RCC_MOD_I2C2);
    HAL_RCC_DisableModule(RCC_MOD_I2C3);
    HAL_RCC_DisableModule(RCC_MOD_I2C4);
    HAL_RCC_DisableModule(RCC_MOD_GPTIM1);
    HAL_RCC_DisableModule(RCC_MOD_GPTIM2);
    HAL_RCC_DisableModule(RCC_MOD_BTIM2);
    HAL_RCC_DisableModule(RCC_MOD_ATIM1);
    HAL_RCC_DisableModule(RCC_MOD_MPI1);
    HAL_RCC_DisableModule(RCC_MOD_MPI3);

    /* HAL_PreInit initialized MPI2 at DLL2 / 3. Keep the divider for SYSCLK / 3. */
    if (!(hwp_hpsys_rcc->ENR2 & HPSYS_RCC_ENR2_MPI2) || (hwp_mpi2->CR & MPI_CR_DMAE) ||
            (hwp_mpi2->PSCLR & MPI_PSCLR_DIV) != 3 ||
            HAL_RCC_HCPU_GetClockSrc(RCC_CLK_MOD_SYS) != RCC_SYSCLK_DLL1 ||
            HAL_RCC_HCPU_GetClockSrc(RCC_CLK_MOD_FLASH2) != RCC_CLK_FLASH_DLL2)
        return;

    rt_base_t level = rt_hw_interrupt_disable();
    const uint32_t busy = MPI_SR_BUSY | MPI_SR_CMDBUSY | MPI_SR_AHBBUSY;
    __DSB();
    for (unsigned i = 0; i < 100000; ++i)
    {
        if (hwp_mpi2->SR & busy)
            continue;
        HAL_RCC_HCPU_ClockSelect(RCC_CLK_MOD_FLASH2, RCC_CLK_MPI_SD_SYSCLK);
        __DSB();
        __ISB();
        if (HAL_RCC_HCPU_GetClockSrc(RCC_CLK_MOD_FLASH2) == RCC_CLK_MPI_SD_SYSCLK && !(hwp_mpi2->SR & busy))
            HAL_RCC_HCPU_DisableDLL2();
        else
            HAL_RCC_HCPU_ClockSelect(RCC_CLK_MOD_FLASH2, RCC_CLK_FLASH_DLL2);
        break;
    }
    __DSB();
    __ISB();
    rt_hw_interrupt_enable(level);
}

/** @brief Release resources used during startup after board drivers have initialized. */
void n1_audio_board_init(void)
{
    HAL_RCC_DisableModule(RCC_MOD_EFUSEC);
    HAL_RCC_DisableModule(RCC_MOD_AES);
    HAL_RCC_DisableModule(RCC_MOD_CRC1);
    HAL_RCC_DisableModule(RCC_MOD_TRNG);

    if ((hwp_hpsys_aon->ISSR & (HPSYS_AON_ISSR_LP_ACTIVE | LP_REQUESTS)) == HPSYS_AON_ISSR_LP_ACTIVE &&
            (hwp_lpsys_aon->PMR & LPSYS_AON_PMR_CPUWAIT))
    {
        HAL_LPAON_Sleep();
        __DSB();
        rt_thread_mdelay(100);
    }

    HPSYS_RCC_TypeDef *r = hwp_hpsys_rcc;
    const GPIO1_TypeDef *gpio = (const GPIO1_TypeDef *)GPIO1_BASE;
    rt_base_t level = rt_hw_interrupt_disable();
    if (!(hwp_hpsys_aon->ISSR & LP_REQUESTS))
    {
        if ((r->ENR2 & HPSYS_RCC_ENR2_GPIO1) && !NVIC_GetEnableIRQ(GPIO1_IRQn) &&
                !NVIC_GetPendingIRQ(GPIO1_IRQn) && !(gpio->IER0 | gpio->IER1 | gpio->ISR0 | gpio->ISR1 |
                        gpio->DOER0 | gpio->DOER1))
            HAL_RCC_DisableModule(RCC_MOD_GPIO1);

        if ((r->ENR1 & HPSYS_RCC_ENR1_SECU1) && !NVIC_GetEnableIRQ(SECU1_IRQn) &&
                !NVIC_GetPendingIRQ(SECU1_IRQn) && hwp_secu1->ACPU == SECU1_ACPU_WAIT)
            HAL_RCC_DisableModule(RCC_MOD_SECU1);
    }
    __DSB();
    rt_hw_interrupt_enable(level);
}