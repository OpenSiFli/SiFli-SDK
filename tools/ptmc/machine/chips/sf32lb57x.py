# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""PTM parameters of the SF32LB57x (one instance, PTM1).

The values restate ``drivers/cmsis/sf32lb57x/ptm.h``, ``register.h``,
``drivers/Include/bf0_hal_ptm.h`` and ``drivers/Include/ptm_ins.h``;
``tests/ptmc`` compares them with those headers and with
``tools/svd_external/SF32LB57X/SF32LB57x.svd``.

``ptm.h``, ``register.h`` and ``ptm_ins.h`` carry the definitions of an 8 core
PTM (``CCR0..CCR7``, ``PTM1_CORE0_TCM..PTM1_CORE7_TCM``, 8 interrupt lines).
This chip implements cores 0..3 only, which is what the HAL and the SVD
describe and what the counts below say.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict

NAME = "SF32LB57x"

#: Cores of the PTM (``PTM_CORE_NUM``).
CORE_COUNT = 4
#: TCM words owned by one core: address 0 of core N is ``TCM[16 * N]`` (``PTM_TCM_WORDS_PER_CORE``).
TCM_WORDS_PER_CORE = 16
TCM_WORDS = CORE_COUNT * TCM_WORDS_PER_CORE
#: Events that can interrupt the CPU, ``EVT0..EVT3`` (``IER.EVTIE0..EVTIE3``).  The event flags are
#: shared by all cores.  What pairs EVTn with core n is ``IER.EVTAUTOn``, which sets EVTn when core n
#: has finished its repetitions, and the HAL, which handles ``IER.EVTIEn`` as the interrupt enable of
#: core n.
IRQ_EVENT_COUNT = 4

#: ``PTM1_BASE``.
PTM_BASE = 0x500A1000

#: Registers of one core in address order, 4 bytes each (``PTM_CoreRegTypeDef``).
CORE_REGS = ("CCR", "ICR", "OCR", "X", "Y", "A", "B", "PC", "IFIFO", "OFIFO")
#: Offset of the registers of core 0 (``CCR0``) from ``PTM_BASE``.
CORE_REG_OFFSET = 0x30
#: Distance between the registers of two cores; the last 8 bytes of a block are reserved.
CORE_REG_STRIDE = 0x30
#: Offset of ``TCM[0]`` from ``PTM_BASE`` (``PTM1_CORE0_TCM``).
TCM_OFFSET = 0x200


def _check_core(core: int) -> None:
    if not 0 <= core < CORE_COUNT:
        raise ValueError(f"core {core} does not exist, {NAME} has cores 0..{CORE_COUNT - 1}")


def core_reg_addr(core: int, reg: str) -> int:
    """Bus address of register ``reg`` (a name of :data:`CORE_REGS`) of a core."""
    _check_core(core)
    return PTM_BASE + CORE_REG_OFFSET + core * CORE_REG_STRIDE + 4 * CORE_REGS.index(reg)


def tcm_addr(core: int, index: int = 0) -> int:
    """Bus address of word ``index`` of the TCM window of a core."""
    _check_core(core)
    if not 0 <= index < TCM_WORDS_PER_CORE:
        raise ValueError(f"TCM index {index} is outside the window 0..{TCM_WORDS_PER_CORE - 1}")
    return PTM_BASE + TCM_OFFSET + 4 * (core * TCM_WORDS_PER_CORE + index)


@dataclass(frozen=True)
class BitField:
    """Field of a register: ``width`` bits starting at bit ``lo``."""

    lo: int
    width: int

    @property
    def mask(self) -> int:
        return ((1 << self.width) - 1) << self.lo


#: ``CCRx``: prescaler, repetition count and the two end indexes.
CCR: Dict[str, BitField] = {
    "PSC": BitField(0, 8),
    "REP": BitField(8, 8),
    "END0": BitField(16, 8),
    "END1": BitField(24, 8),
}

#: ``ICRx``: input path configuration, IFIFO status in the top bits.
ICR: Dict[str, BitField] = {
    "IFIFO": BitField(0, 1),
    "IAUTO": BitField(1, 1),
    "IRSH": BitField(2, 1),
    "IBLOCK": BitField(3, 1),
    "IBASE": BitField(8, 4),
    "ISHIFT": BitField(16, 5),
    "ILIMIT": BitField(24, 5),
    "IOF": BitField(29, 1),
    "IEMPTY": BitField(30, 1),
    "IFULL": BitField(31, 1),
}

#: ``OCRx``: output path configuration, OFIFO status in the top bits.
OCR: Dict[str, BitField] = {
    "OFIFO": BitField(0, 1),
    "OAUTO": BitField(1, 1),
    "ORSH": BitField(2, 1),
    "OBLOCK": BitField(3, 1),
    "OBASE": BitField(8, 4),
    "OSHIFT": BitField(16, 5),
    "OLIMIT": BitField(24, 5),
    "OUF": BitField(29, 1),
    "OEMPTY": BitField(30, 1),
    "OFULL": BitField(31, 1),
}

#: Trigger sources by name, ``PTM_TRIG_<name>`` of ``ptm.h``; the number is
#: the WAIT source ``isa.WaitSrc.TRIG<number>``.
TRIGGERS: Dict[str, int] = {
    "RSVD_0": 0,
    "HCPU_SLEEPING": 1,
    "GPTIM1_UPDATE": 2,
    "GPTIM1_TRIG": 3,
    "GPTIM1_CH1": 4,
    "GPTIM1_CH2": 5,
    "GPTIM1_CH3": 6,
    "GPTIM1_CH4": 7,
    "GPTIM2_UPDATE": 8,
    "GPTIM2_TRIG": 9,
    "GPTIM2_CH1": 10,
    "GPTIM2_CH2": 11,
    "RSVD_12": 12,
    "RSVD_13": 13,
    "BTIM1_UPDATE": 14,
    "BTIM2_UPDATE": 15,
    "ATIM1_UPDATE": 16,
    "ATIM1_TRIG": 17,
    "ATIM1_CH1": 18,
    "ATIM1_CH2": 19,
    "ATIM1_CH3": 20,
    "ATIM1_CH4": 21,
    "ATIM1_COM": 22,
    "CAN1_BUSY": 23,
    "DMAC1_DONE1": 24,
    "DMAC1_DONE2": 25,
    "DMAC1_DONE3": 26,
    "DMAC1_DONE4": 27,
    "DMAC1_DONE5": 28,
    "DMAC1_DONE6": 29,
    "DMAC1_DONE7": 30,
    "DMAC1_DONE8": 31,
    "DMAC1_HALF1": 32,
    "DMAC1_HALF2": 33,
    "DMAC1_HALF3": 34,
    "DMAC1_HALF4": 35,
    "DMAC1_HALF5": 36,
    "DMAC1_HALF6": 37,
    "DMAC1_HALF7": 38,
    "DMAC1_HALF8": 39,
    "DMAC1_LDONE1": 40,
    "DMAC1_LDONE2": 41,
    "DMAC1_LDONE3": 42,
    "DMAC1_LDONE4": 43,
    "DMAC1_LDONE5": 44,
    "DMAC1_LDONE6": 45,
    "DMAC1_LDONE7": 46,
    "DMAC1_LDONE8": 47,
    "DCMI_VSYNC": 48,
    "DCMI_FRAMESYNC": 49,
    "BT_RX_EN": 50,
    "BT_TX_EN": 51,
    "MAILBOX1_C1IRQ7": 52,
    "MAILBOX1_C2IRQ7": 53,
    "MAILBOX1_C3IRQ7": 54,
    "MAILBOX1_C4IRQ7": 55,
    "PWM1_UPDATE1": 56,
    "PWM1_UPDATE2": 57,
    "PWM1_UPDATE3": 58,
    "PWM1_UPDATE4": 59,
    "PWM1_UPDATE5": 60,
    "ATIM2_UPDATE": 61,
    "ATIM2_TRIG": 62,
    "ATIM2_CH1": 63,
    "BT_ACTIVE": 64,
    "BT_PRIORITY": 65,
    "BT_COLLISION": 66,
    "WLAN_ACTIVE": 67,
    "I2C1_ATDONE": 68,
    "I2C1_DMADONE": 69,
    "I2C1_TXEMPTY": 70,
    "I2C1_RXFULL": 71,
    "I2C2_ATDONE": 72,
    "I2C2_DMADONE": 73,
    "I2C2_TXEMPTY": 74,
    "I2C2_RXFULL": 75,
    "I2C3_ATDONE": 76,
    "I2C3_DMADONE": 77,
    "I2C3_TXEMPTY": 78,
    "I2C3_RXFULL": 79,
    "SPI1_DONE": 80,
    "SPI1_START": 81,
    "SPI2_DONE": 82,
    "SPI2_START": 83,
    "SDMMC1_CMDDONE": 84,
    "SDMMC1_DATDONE": 85,
    "SDMMC2_CMDDONE": 86,
    "SDMMC2_DATDONE": 87,
    "USART1_RXBYTE": 88,
    "USART1_TXBYTE": 89,
    "USART2_RXBYTE": 90,
    "USART2_TXBYTE": 91,
    "I2C4_ATDONE": 92,
    "I2C4_DMADONE": 93,
    "I2C4_TXEMPTY": 94,
    "I2C4_RXFULL": 95,
    "USB_TX": 96,
    "USB_RX": 97,
    "USART3_RXBYTE": 98,
    "USART3_TXBYTE": 99,
    "EZIP1_DONE": 100,
    "EZIP1_ROW": 101,
    "TSEN_DONE": 102,
    "LCDC1_BUSY": 103,
    "LCDC1_DONE": 104,
    "LCDC1_FMARK": 105,
    "LCDC1_LINEHIT": 106,
    "LCDC1_LINE": 107,
    "LCDC1_ERR": 108,
    "JPEGD_INT": 109,
    "EPIC_DONE": 110,
    "EPIC_LINEHIT": 111,
    "HCPU_SLEEPDEEP": 112,
    "TRNG_SEEDGEN": 113,
    "TRNG_RANDGEN": 114,
    "AES_DONE": 115,
    "I2S1_UF": 116,
    "I2S1_OF": 117,
    "I2S2_UF": 118,
    "I2S2_OF": 119,
    "PTM1_EVT0": 120,
    "PTM1_EVT1": 121,
    "PTM1_EVT2": 122,
    "PTM1_EVT3": 123,
    "PTM1_EVT4": 124,
    "PTM1_EVT5": 125,
    "PTM1_EVT6": 126,
    "PTM1_EVT7": 127,
}

#: Words an enabled FIFO of a core holds while the other FIFO of that core is disabled, and while
#: it is enabled as well (``ICRx.IFIFO`` and ``OCRx.OFIFO`` in the SVD; "depth 4 or 8" in the HAL).
FIFO_DEPTH_ALONE = 8
FIFO_DEPTH_SHARED = 4


def fifo_depth(other_enabled: bool) -> int:
    """Words an enabled FIFO of a core holds, given whether the other FIFO of that core is enabled."""
    return FIFO_DEPTH_SHARED if other_enabled else FIFO_DEPTH_ALONE


#: Bytes of bus address space the PTM takes from ``PTM_BASE``: its registers and the TCM
#: (``addressBlock`` of ``PTM1`` in the SVD; ``register.h`` gives the base only).  Every register of
#: ``ptm.h`` and every TCM window of ``ptm_ins.h`` lies inside, those of cores 4..7 included.
PTM_SIZE = 0x1000


def is_ptm_addr(addr: int) -> bool:
    """Whether a bus address belongs to the PTM itself: a register or a TCM word of any core."""
    return PTM_BASE <= addr < PTM_BASE + PTM_SIZE


#: The on-chip RAM of HPSYS, RAM0 to RAM2 in one range, the memory a core fetches from
#: (drivers/cmsis/sf32lb57x/mem_map.h, ``HPSYS_RAM0_BASE`` and ``HPSYS_RAM_SIZE``).
HPSYS_RAM0_BASE = 0x20000000
HPSYS_RAM_SIZE = (128 + 128 + 256) * 1024
