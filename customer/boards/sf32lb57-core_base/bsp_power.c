/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "bsp_board.h"
#include "rtconfig.h"

#ifndef BSP_USING_NO_OS
    #if 0 //defined(BSP_USING_PSRAM1) || defined(BSP_USING_PSRAM2)
        uint32_t rt_psram_enter_low_power(char *name);
        uint32_t rt_psram_exit_low_power(char *name);
    #endif

    #if 0// defined(BSP_USING_NOR_FLASH2) || defined(BSP_USING_NOR_FLASH3)
        extern void rt_flash_power_down(uint32_t addr, int pd);
        extern void rt_flash_enable_lock(uint8_t en);
    #endif
#endif
void BSP_GPIO_Set(int pin, int val, int is_porta)
{
    GPIO_TypeDef *gpio = hwp_gpio1;
    GPIO_InitTypeDef GPIO_InitStruct;

    // set sensor pin to output mode
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT;
    GPIO_InitStruct.Pin = pin;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(gpio, &GPIO_InitStruct);

    // set sensor pin to high == power on sensor board
    HAL_GPIO_WritePin(gpio, pin, (GPIO_PinState)val);
}

__WEAK void BSP_PowerDownCustom(int coreid, bool is_deep_sleep)
{

}

__WEAK void BSP_PowerUpCustom(bool is_deep_sleep)
{

}


#if defined(SOC_BF0_HCPU) && !defined(BSP_USING_NO_OS)
static void board_flash_release_dpd(void)
{
#if defined(BSP_USING_NOR_FLASH2)
    FLASH_HandleTypeDef hflash2;

    hflash2.Instance = FLASH2;
    hflash2.cs_ctrl = NULL;
    HAL_FLASH_RELEASE_DPD(&hflash2);
    /* tRES1 is <= 35us on the P25Q family; keep margin before the next access */
    HAL_Delay_us(80);
#endif /* BSP_USING_NOR_FLASH2 */
#if defined(BSP_USING_NOR_FLASH3)
    FLASH_HandleTypeDef hflash3;

    hflash3.Instance = FLASH3;
    hflash3.cs_ctrl = NULL;
    HAL_FLASH_RELEASE_DPD(&hflash3);
    HAL_Delay_us(80);
#endif /* BSP_USING_NOR_FLASH3 */
}
#endif /* SOC_BF0_HCPU && !BSP_USING_NO_OS */

#if defined(SOC_BF0_HCPU) && !defined(BSP_USING_NO_OS)
static uint8_t s_flash_in_dpd;

static void board_flash_enter_dpd(void)
{
#if defined(APP_EXEC_IN_RAM) && !defined(CFG_BOOTLOADER)
    if (s_flash_in_dpd)
    {
        return;
    }
#endif /* APP_EXEC_IN_RAM && !CFG_BOOTLOADER */
#if defined(BSP_USING_NOR_FLASH2)
    FLASH_HandleTypeDef hflash2;

    hflash2.Instance = FLASH2;
    hflash2.cs_ctrl = NULL;
    HAL_FLASH_DEEP_PWRDOWN(&hflash2);
    /* tDP */
    HAL_Delay_us(3);
#endif /* BSP_USING_NOR_FLASH2 */
#if defined(BSP_USING_NOR_FLASH3)
    FLASH_HandleTypeDef hflash3;

    hflash3.Instance = FLASH3;
    hflash3.cs_ctrl = NULL;
    HAL_FLASH_DEEP_PWRDOWN(&hflash3);
    /* tDP */
    HAL_Delay_us(3);
#endif /* BSP_USING_NOR_FLASH3 */

    s_flash_in_dpd = 1;
}
#endif /* SOC_BF0_HCPU && !BSP_USING_NO_OS */


void BSP_Power_Up(bool is_deep_sleep)
{
    BSP_PowerUpCustom(is_deep_sleep);
#ifdef SOC_BF0_HCPU
#if !defined(BSP_USING_NO_OS) && (!defined(APP_EXEC_IN_RAM) || defined(CFG_BOOTLOADER))
    /* Entering DPD is unconditional in BSP_IO_Power_Down, including the path
     * where standby ends up not being entered (WFI returns on a pending
     * interrupt), so pair the release with the flag rather than with the boot
     * mode. A RAM-executing build has no release at all. */
    if (s_flash_in_dpd)
    {
        board_flash_release_dpd();
        s_flash_in_dpd = 0;
    }
#endif /* !BSP_USING_NO_OS && (!APP_EXEC_IN_RAM || CFG_BOOTLOADER) */
#elif defined(SOC_BF0_LCPU)
    {
        ;
    }
#endif

}


void BSP_IO_Power_Down(int coreid, bool is_deep_sleep)
{
    BSP_PowerDownCustom(coreid, is_deep_sleep);
#ifdef SOC_BF0_HCPU
#if !defined(BSP_USING_NO_OS)
    board_flash_enter_dpd();
#endif /* !BSP_USING_NO_OS */
#endif  /* SOC_BF0_HCPU */
}


void BSP_CAMERA_PowerUp(void)
{
    //Disable the USB output, because the camera is using the same pin as the USB output
    hwp_hpsys_cfg->USBCR &= ~(HPSYS_CFG_USBCR_DM_PD | HPSYS_CFG_USBCR_DP_EN | HPSYS_CFG_USBCR_USB_EN);
}

void BSP_CAMERA_PowerDown(void)
{

}