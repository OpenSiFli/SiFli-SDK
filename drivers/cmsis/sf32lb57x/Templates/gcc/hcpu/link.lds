/******************************************************************************
 * @file     gcc_arm.ld
 * @brief    GNU Linker Script for Cortex-M based device
 * @version  V2.0.0
 * @date     21. May 2019
 ******************************************************************************/
#include "rtconfig.h"
#include "mem_map.h"
/*
 * Copyright (c) 2009-2019 Arm Limited. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed under the Apache License, Version 2.0 (the License); you may
 * not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an AS IS BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/*
 *-------- <<< Use Configuration Wizard in Context Menu >>> -------------------
 */

/*---------------------- Flash Configuration ----------------------------------
  <h> Flash Configuration
    <o0> Flash Base Address <0x0-0xFFFFFFFF:8>
    <o1> Flash Size (in Bytes) <0x0-0xFFFFFFFF:8>
  </h>
  -----------------------------------------------------------------------------*/
__ROM_BASE = CODE_START_ADDR;
__ROM_SIZE = CODE_SIZE;

/*--------------------- Embedded RAM Configuration ----------------------------
  <h> RAM Configuration
    <o0> RAM Base Address    <0x0-0xFFFFFFFF:8>
    <o1> RAM Size (in Bytes) <0x0-0xFFFFFFFF:8>
  </h>
 -----------------------------------------------------------------------------*/
__RAM_BASE = HCPU_RAM_DATA_START_ADDR;
__RAM_SIZE = HCPU_RAM_DATA_SIZE;

/*--------------------- Stack / Heap Configuration ----------------------------
  <h> Stack / Heap Configuration
    <o0> Stack Size (in Bytes) <0x0-0xFFFFFFFF:8>
    <o1> Heap Size (in Bytes) <0x0-0xFFFFFFFF:8>
  </h>
  -----------------------------------------------------------------------------*/
__STACK_SIZE = 0x00002000;
__HEAP_SIZE  = 0x00000C00;

__ROM_EX_BASE = HCPU_RO_DATA_START_ADDR;
__ROM_EX_SIZE = HCPU_RO_DATA_SIZE;

__PSRAM_BASE = PSRAM_DATA_START_ADDR;
__PSRAM_SIZE = PSRAM_DATA_SIZE;

#ifdef PSRAM_DATA2_START_ADDR
__PSRAM2_BASE = PSRAM_DATA2_START_ADDR;
__PSRAM2_SIZE = PSRAM_DATA2_SIZE;
#endif

__ROM2_BASE = HCPU_FLASH2_IMG_START_ADDR;
__ROM2_SIZE = HCPU_FLASH2_IMG_SIZE;

__ROM3_BASE = HCPU_FLASH2_FONT_START_ADDR;
__ROM3_SIZE = HCPU_FLASH2_FONT_SIZE;


/*
 *-------------------- <<< end of configuration section >>> -------------------
 */
MEMORY
{
    ROM (rx) : ORIGIN = __ROM_BASE, LENGTH = __ROM_SIZE
#ifdef RT_SMP_SHARED_XIP
    SMP_XIP (rx) : ORIGIN = __ROM_BASE + HPSYS_MPI_MEM_CBUS_2_SBUS_OFFSET, LENGTH = __ROM_SIZE
#endif
    RAM (rw) : ORIGIN = __RAM_BASE, LENGTH = __RAM_SIZE
    ROM_EX(rw):ORIGIN = __ROM_EX_BASE, LENGTH = __ROM_EX_SIZE
    PSRAM(rw): ORIGIN = __PSRAM_BASE, LENGTH = __PSRAM_SIZE
#ifdef PSRAM_DATA2_START_ADDR
    PSRAM2(rw): ORIGIN = __PSRAM2_BASE, LENGTH = __PSRAM2_SIZE
#endif
    ROM2 (rx): ORIGIN = __ROM2_BASE, LENGTH = __ROM2_SIZE
    ROM3 (rx): ORIGIN = __ROM3_BASE, LENGTH = __ROM3_SIZE
}

/* Linker script to place sections and symbol values. Should be used together
 * with other linker script that defines memory regions FLASH and RAM.
 * It references following symbols, which must be defined in code:
 *   Reset_Handler : Entry of reset handler
 *
 * It defines following symbols, which code can use without definition:
 *   __exidx_start
 *   __exidx_end
 *   __copy_table_start__
 *   __copy_table_end__
 *   __zero_table_start__
 *   __zero_table_end__
 *   __etext
 *   __data_start__
 *   __preinit_array_start
 *   __preinit_array_end
 *   __init_array_start
 *   __init_array_end
 *   __fini_array_start
 *   __fini_array_end
 *   __data_end__
 *   __bss_start__
 *   __bss_end__
 *   __end__
 *   end
 *   __HeapLimit
 *   __StackLimit
 *   __StackTop
 *   __stack
 */
ENTRY(Reset_Handler)

SECTIONS
{
#ifndef FLASH_TABLE_ONLY
  .vectors :
  {
    _stext = ABSOLUTE(.);
    KEEP(*(.vectors));
    /* workaround to avoid load address of .retm_data doesn't skip .vectors region */
    . = . + 4;
#ifdef RT_SMP_SHARED_XIP
    . = ALIGN(32);
#endif
  } > ROM

  .stack :
  {
    . = ALIGN(8);
    __StackLimit = .;
    . = . + __STACK_SIZE;
    . = ALIGN(8);
    __StackTop = .;
  } > RAM
  PROVIDE(__stack = __StackTop);

  .heap :
  {
    . = ALIGN(8);
    __end__ = .;
    PROVIDE(end = .);
    . = . + __HEAP_SIZE;
    . = ALIGN(8);
    __HeapLimit = .;
  } > RAM

#ifdef RT_SMP_SHARED_XIP
  /* Both cores use the MPI2 system-bus alias, with one physical image. */
  .smp_xip (__ROM_BASE + SIZEOF(.vectors) + HPSYS_MPI_MEM_CBUS_2_SBUS_OFFSET) :
  {
    __smp_xip_start__ = .;
    *(.smp_text .smp_text.* .smp_rodata .smp_rodata.*)
    *scheduler_smp.o (.text* .rodata*)
    *thread.o (.text* .rodata*)
    *irq.o (.text* .rodata*)
    *clock.o (.text* .rodata*)
    *timer.o (.text* .rodata*)
    *object.o (.text* .rodata*)
    *ipc.o (.text* .rodata*)
    *idle.o (.text* .rodata*)
    *kservice.o (.text* .rodata*)
    *mem.o (.text* .rodata*)
    *memheap.o (.text* .rodata*)
    *memheap2.o (.text* .rodata*)
    *mempool.o (.text* .rodata*)
    *slab.o (.text* .rodata*)
    *smp_sf32lb57.o (.text* .rodata*)
    *context_smp_gcc.o (.text* .rodata*)
    *cpuport.o (.text* .rodata*)
    . = ALIGN(32);
    __smp_xip_end__ = .;
  } > SMP_XIP AT > ROM
  ASSERT(__ROM_BASE >= 0x12000000 && __ROM_BASE + __ROM_SIZE <= 0x14000000,
         "SMP shared XIP requires an MPI2 NOR application partition")
  ASSERT(LOADADDR(.smp_xip) == ADDR(.smp_xip) - HPSYS_MPI_MEM_CBUS_2_SBUS_OFFSET,
         "SMP shared XIP must alias its physical Flash load address")
#endif

  .retm_data :
  {
    . = ALIGN(4);
    __rw_retm_data_start__ = .;
    __RW_IRAM_RET$$RO_start__ = .;

#if defined(RT_USING_SMP) && !defined(RT_SMP_SHARED_XIP)
    /* The SRAM-only port uses the same shared inputs without XIP. */
    *(.smp_text .smp_text.* .smp_rodata .smp_rodata.*)
    *scheduler_smp.o (.text* .rodata*)
    *thread.o (.text* .rodata*)
    *irq.o (.text* .rodata*)
    *clock.o (.text* .rodata*)
    *timer.o (.text* .rodata*)
    *object.o (.text* .rodata*)
    *ipc.o (.text* .rodata*)
    *idle.o (.text* .rodata*)
    *kservice.o (.text* .rodata*)
    *mem.o (.text* .rodata*)
    *memheap.o (.text* .rodata*)
    *memheap2.o (.text* .rodata*)
    *mempool.o (.text* .rodata*)
    *slab.o (.text* .rodata*)
    *smp_sf32lb57.o (.text* .rodata*)
    *context_smp_gcc.o (.text* .rodata*)
    *cpuport.o (.text* .rodata*)
#endif

    * (.*l1_ret_text_*)
    * (.*l1_ret_rodata_*)

    *drv_spi_flash.o     (.text* .rodata*)
    *flash_table.o       (.text* .rodata*)
    *bf0_hal_mpi.o       (.text* .rodata*)
    *bf0_hal_mpi_ex.o    (.text* .rodata*)
    *bf0_hal_mpi_psram.o (.text* .rodata*)
    *flash.o             (.text* .rodata*)
    *drv_psram.o         (.text* .rodata*)

    *context_gcc.o      (.text* .rodata*)
    *drv_common.o       (.text.HAL_GetTick)
    *bf0_hal_rcc.o      (.text* .rodata*)

    *bf0_pm.o           (.text.sifli_light_handler)
    *bf0_pm.o           (.text.sifli_deep_handler)
    *bf0_pm.o           (.text.sifli_standby_handler)
    *bf0_pm.o           (.text.SystemInitFromStandby)
    *.o                 (.text.SystemPowerOnModeGet)

    *bsp_init.o         (.text* .rodata*)
    *bsp_lcd_tp.o       (.text* .rodata*)
    *bsp_pinmux.o       (.text* .rodata*)
    *bsp_power.o        (.text* .rodata*)
    *bf0_hal_gpio.o     (.text* .rodata*)

    *bf0_hal_hpaon.o    (.text* .rodata*)
    *bf0_hal.o          (.text.HAL_Init)
    *.o                 (.text.HAL_Delay_us)
    *.o                 (.text.HAL_Delay_us_)
    *.o                 (.text.HAL_Delay_us2_)
    *.o                 (.text.HAL_MspInit)
    *.o                 (.text.HAL_Delay)
    *bf0_hal_pinmux.o   (.text* .rodata*)
    *bf0_pin_const.o    (.text* .rodata*)
    *drv_common.o       (.text.rt_hw_us_delay)
    *.o                 (.text.rt_memset)
    *rt_memclr*.o       (.text*)
    *memset*.o          (.text*)

#ifdef BSP_QSPI2_DUAL_MODE
    *bf0_hal_dma.o (.text* .rodata*)
    *.o (.text.HAL_GetTick)
    *.o (.text.HAL_AssertFailed)
    *.o (.text.HAL_NVIC_DisableIRQ)
    *bf0_hal_cortex.o (.text* .rodata*)
#endif /* BSP_QSPI2_DUAL_MODE */

    . = ALIGN(4);
    __RW_IRAM_RET$$RO_end__ = .;    
    
    __nor_cfg_db_start__ = .;
    KEEP(*(.nor_cfg_db))
    __nor_cfg_db_end__ = .;

    . = ALIGN(4);
    __RW_IRAM_RET$$RW_start__ = .;

    *.o (.retm_data_*)

    . = ALIGN(4);
    __RW_IRAM_RET$$RW_end__ = .;
    __rw_retm_data_end__ = .;

  } > RAM AT > ROM
#endif /* !FLASH_TABLE_ONLY */

  .text :
  {
#ifdef FLASH_TABLE_ONLY
    KEEP(*ftab.o(.text* .rodata*))
#else
    *(.text*)
    *(.rodata*)

    KEEP(*(.init))
    KEEP(*(.fini))

    /* .ctors */
    /*
    *crtbegin.o(.ctors)
    *crtbegin?.o(.ctors)
    *(EXCLUDE_FILE(*crtend?.o *crtend.o) .ctors)
    *(SORT(.ctors.*))
    *(.ctors)
    */

    /* .dtors */
    /*
    *crtbegin.o(.dtors)
    *crtbegin?.o(.dtors)
    *(EXCLUDE_FILE(*crtend?.o *crtend.o) .dtors)
    *(SORT(.dtors.*))
    *(.dtors)
    */

    /* section information for finsh shell */
    . = ALIGN(4);
    __fsymtab_start = .;
    KEEP(*(FSymTab))
    __fsymtab_end = .;

    . = ALIGN(4);
    __vsymtab_start = .;
    KEEP(*(VSymTab))
    __vsymtab_end = .;

    . = ALIGN(4);
    LcdDriverDescTab_start = .;
    KEEP(*(LcdDriverDescTab))
    LcdDriverDescTab_end = .;

    . = ALIGN(4);
    __rt_utest_tc_tab_start = .;
    KEEP(*(UtestTcTab))
    __rt_utest_tc_tab_end = .;

    /* section information for initial. */
    . = ALIGN(4);
    __rt_init_start = .;
    KEEP(*(SORT(.rti_fn*)))
    __rt_init_end = .;

    . = ALIGN(4);
    BuiltinApp1Tab_start = .;
    KEEP(*(.BuiltinApp1Tab))
    BuiltinApp1Tab_end = .;

    . = ALIGN(4);
    BuiltinApp2Tab_start = .;
    KEEP(*(.BuiltinApp2Tab))
    BuiltinApp2Tab_end = .;

    . = ALIGN(4);
    __switch_anim_start__ = .;
    KEEP(*(.switch_anim))
    __switch_anim_end__ = .;

    . = ALIGN(4);
    __app_font_start__ = .;
    KEEP(*(.app_font))
    __app_font_end__ = .;

    . = ALIGN(4);
    __SerialTranClientExport_start__ = .;
    KEEP(*(SerialTranClientExport))
    __SerialTranClientExport_end__ = .;

    . = ALIGN(4);
    __SerialTranExport_start__ = .;
    KEEP(*(SerialTranExport))
    __SerialTranExport_end__ = .;

    . = ALIGN(4);
    __app_subpage_db_start__ = .;
    KEEP(*(.app_subpage_db))
    __app_subpage_db_end__ = .;

    . = ALIGN(4);
    __sifli_reg_start__ = .;
    KEEP(*(SORT(.sifli_reg*)))
    __sifli_reg_end__ = .;

    . = ALIGN(4);
    __bt_sifli_reg_start__ = .;
    KEEP(*(SORT(.bt_sifli_reg*)))
    __bt_sifli_reg_end__ = .;

    /* section information for modules */
    . = ALIGN(4);
    __rtmsymtab_start = .;
    KEEP(*(RTMSymTab))
    __rtmsymtab_end = .;

    . = ALIGN(4);
    __usbh_class_info_start__ = .;
    KEEP(*(.usbh_class_info))
    __usbh_class_info_end__ = .;

    . = ALIGN(4);
    __nand_cfg_db_start__ = .;
    KEEP(*(.nand_cfg_db))
    __nand_cfg_db_end__ = .;

    KEEP(*(.eh_frame*))
    _etext = ABSOLUTE(.);
#endif
  } > ROM

#ifdef ZBT
#include "zbt_rom.lds"
#endif

#ifdef FLASH_TABLE_ONLY
  /DISCARD/ :
  {
    *(.init)
    *(.fini)
  }
#endif

#ifndef FLASH_TABLE_ONLY
  .rom_ex :
  {

    . = ALIGN(4);
    __rw_rom_ex_start__ = .;
    __ER_IROM1_EX$$RO_start__ = .;
    __ER_IROM1_EX$$RO_load_start__ = LOADADDR(.rom_ex);

    *(.l1_non_ret_text_*)
    *(.l1_non_ret_rodata_*)

    . = ALIGN(4);
    __rw_rom_ex_end__ = .;
    __ER_IROM1_EX$$RO_end__ = .;
    __ER_IROM1_EX$$RO_load_end__ = LOADADDR(.rom_ex) + SIZEOF(.rom_ex);

  } > ROM_EX AT > ROM

  /*
   * SG veneers:
   * All SG veneers are placed in the special output section .gnu.sgstubs. Its start address
   * must be set, either with the command line option `--section-start` or in a linker script,
   * to indicate where to place these veneers in memory.
   */
/*
  .gnu.sgstubs :
  {
    . = ALIGN(32);
  } > ROM
*/
  .ARM.extab :
  {
    *(.ARM.extab* .gnu.linkonce.armextab.*)
  } > ROM

  __exidx_start = .;
  .ARM.exidx :
  {
    *(.ARM.exidx* .gnu.linkonce.armexidx.*)
  } > ROM
  __exidx_end = .;

  .copy.table :
  {
    . = ALIGN(4);
    __copy_table_start__ = .;
    LONG (LOADADDR(.data))
    LONG (ADDR(.data))
    LONG (SIZEOF(.data))

    LONG (LOADADDR(.retm_data))
    LONG (ADDR(.retm_data))
    LONG (SIZEOF(.retm_data))

    LONG (LOADADDR(.rom_ex))
    LONG (ADDR(.rom_ex))
    LONG (SIZEOF(.rom_ex))

    __copy_table_end__ = .;
  } > ROM


  .zero.table :
  {
    . = ALIGN(4);
    __zero_table_start__ = .;
    /* Add each additional bss section here */

    LONG (__bss_start__)
    LONG (__bss_end__ - __bss_start__)

    LONG (ADDR(.retm_bss))
    LONG (SIZEOF(.retm_bss))

    __zero_table_end__ = .;
  } > ROM

  .retm_bss :
  {
    . = ALIGN(4);
    __rw_retm_bss_start__ = .;
    __RW_IRAM_RET$$ZI_start__ = .;
    * (.bss.retm_bss_*)

    . = ALIGN(4);
    __RW_IRAM_RET$$ZI_end__ = .;
  } > RAM

  .RW_IRAM0 :
  {
    *(non_ret)
    *(.*l1_non_ret_data_*)
    *(.*l1_non_ret_bss_*)
#ifndef BSP_USING_PSRAM
    *(.nand_cache)
    *(.*l2_non_ret_data_*)
    *(.*l2_non_ret_bss_*)
    *(.*l2_cache_non_ret_data_*)
    *(.*l2_cache_non_ret_bss_*)
#endif /* BSP_USING_PSRAM */
  } > RAM

  /**
   * Location counter can end up 2byte aligned with narrow Thumb code but
   * __etext is assumed by startup code to be the LMA of a section in RAM
   * which must be 4byte aligned
   */
  __etext = ALIGN (4);

  .data :
  {
    _sdata = ABSOLUTE(.);
    __data_start__ = .;
    __RW_IRAM1_start__ = .;
    *(vtable)
    *(.data)
    *(.data.*)
    *(.l1_ret_data_*)

    . = ALIGN(4);
    /* preinit data */
    PROVIDE_HIDDEN (__preinit_array_start = .);
    KEEP(*(.preinit_array))
    PROVIDE_HIDDEN (__preinit_array_end = .);

    . = ALIGN(4);
    /* init data */
    _sinit = ABSOLUTE(.);
    PROVIDE(__ctors_start__ = .);
    PROVIDE_HIDDEN (__init_array_start = .);
    /* old GCC version uses .ctors */
    KEEP(*(SORT(.ctors.*)))
    KEEP(*(.ctors))
    /* new GCC version uses .init_array */
    KEEP(*(SORT(.init_array.*)))
    KEEP(*(.init_array))
    _einit = ABSOLUTE(.);
    PROVIDE_HIDDEN (__init_array_end = .);
    PROVIDE(__ctors_end__ = .);


    . = ALIGN(4);
    /* finit data */
    PROVIDE(__dtors_start__ = .);
    PROVIDE_HIDDEN (__fini_array_start = .);

    KEEP(*(SORT(.dtors.*)))
    KEEP(*(.dtors))

    KEEP(*(SORT(.fini_array.*)))
    KEEP(*(.fini_array))
    PROVIDE_HIDDEN (__fini_array_end = .);
    PROVIDE(__dtors_end__ = .);

#ifdef ZBT
#include "zbt_data.lds"
#endif

    KEEP(*(.jcr*))
    . = ALIGN(4);
    /* All data end */
    __data_end__ = .;
    __RW_IRAM1_end__ = .;
    _edata = ABSOLUTE(.);
  } > RAM AT > ROM

  /*
   * Secondary data section, optional
   *
   * Remember to add each additional data section
   * to the .copy.table above to asure proper
   * initialization during startup.
   */

  __etext2 = ALIGN (4);

#ifdef BSP_USING_PSRAM

#ifdef PSRAM_DATA2_START_ADDR
  /*
  * PSRAM2 is for l2 frame buffer only.
  */
  .RW_PSRAM2 :
  {
    . = ALIGN(4);
    __rw_psram2_start__ = .;
    *(.*l2_non_ret_bss_frambuf*)
    . = ALIGN(4);
    __rw_psram2_end__ = .;

  } > PSRAM2
#endif

  .RW_PSRAM1 :
  {
    . = ALIGN(4);
    __rw_psram1_start__ = .;
    *(.*l2_ret_data_*)
    *(.*l2_ret_bss_*)
    *(.*l2_cache_ret_data_*)
    *(.*l2_cache_ret_bss_*)
    . = ALIGN(4);
    __rw_psram1_end__ = .;

  } > PSRAM

  .RW_PSRAM_NON_RET :
  {
    /* aligned to cache line size */
    . = ALIGN(32);
    __RW_PSRAM_NON_RET_start__ = .;
    *(.nand_cache)
    *(.*l2_non_ret_data_*)
    *(.*l2_non_ret_bss_*)
    *(.*l2_cache_non_ret_data_*)
    *(.*l2_cache_non_ret_bss_*)
    . = ALIGN(4);
    __RW_PSRAM_NON_RET_end__ = .;

  } > PSRAM
#endif /* BSP_USING_PSRAM */

  .bss :
  {
    _sbss = ABSOLUTE(.);
    . = ALIGN(4);
    __bss_start__ = .;
#ifdef RT_SMP_SRAM_WT_SYNC
    /* Metadata read before taking the cross-core lock must never be cached.
     * Keep the whole static RT-Thread core here, including IRQ/idle stacks,
     * tick, defunct list, startup state and the cache-stale acknowledgements.
     * .data above also stays NC. Dynamic objects use the synchronized heap. */
    *(.smp_nocache .smp_nocache.*)
    *scheduler_smp.o (.bss .bss.* COMMON)
    *smp_sf32lb57.o (.bss .bss.* COMMON)
    *thread.o (.bss .bss.* COMMON)
    *irq.o (.bss .bss.* COMMON)
    *clock.o (.bss .bss.* COMMON)
    *timer.o (.bss .bss.* COMMON)
    *object.o (.bss .bss.* COMMON)
    *ipc.o (.bss .bss.* COMMON)
    *idle.o (.bss .bss.* COMMON)
    *kservice.o (.bss .bss.* COMMON)
    *mem.o (.bss .bss.* COMMON)
    *memheap.o (.bss .bss.* COMMON)
    *memheap2.o (.bss .bss.* COMMON)
    *mempool.o (.bss .bss.* COMMON)
    *slab.o (.bss .bss.* COMMON)
    *cpuport.o (.bss .bss.* COMMON)
    . = ALIGN(32);
    __smp_sram_cache_start__ = .;
#endif
    *(.bss)
    *(.bss.*)
    *(COMMON)
    *(.l1_ret_bss_*)
    . = ALIGN(4);
    __bss_end__ = .;
    __bss_end = .;
    _ebss = ABSOLUTE(.);
    __end__ = .;
    PROVIDE(end = .);
  } > RAM AT > RAM

  /*
   * Secondary bss section, optional
   *
   * Remember to add each additional bss section
   * to the .zero.table above to asure proper
   * initialization during startup.
   */
/*
  .bss2 :
  {
    . = ALIGN(4);
    __bss2_start__ = .;
    *(.bss2)
    *(.bss2.*)
    . = ALIGN(4);
    __bss2_end__ = .;
  } > RAM2 AT > RAM2
*/

  /* Check if data + heap + stack exceeds RAM limit */
  /* ASSERT(__StackLimit >= __HeapLimit, "region RAM overflowed with stack") */

  .rom2 :
  {
    *(.ROM1_IMG)
    *(.ROM3_IMG)
  } > ROM2

  .rom3 :
  {
  } > ROM3
#endif
}
