/*
 * SPDX-FileCopyrightText: 2026 HalfSweet
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Probes of a core that fetches its instructions from a bus address, the way
 * the ramless DPI driver runs its program (bf0_hal_lcdc_aux.c): the TCM entry
 * SET XL, SET XH, JMP_X goes to a program in memory, and the program comes
 * back with JMP_TCMn.  The items are numbered B1 .. B15 after the questions
 * they answer; the two lines of B4 carry P5, the open point they measure.
 * B15 runs reload.ptm, which ptmc places in RAM, through its generated load.
 *
 * Safety: every word a core can run is one the CPU wrote itself, in the TCM
 * windows of cores 1, 2 and 3, in the buffers of this file or of reload.ptm.c,
 * or in the heap block it allocates.  The fetches from PSRAM, flash and an
 * address with no memory end in ISR.ERRx before a word runs.  Core 0 and its
 * TCM window are never written and never jumped to: a return to the TCM uses
 * the index that B4 measured, and the probes that need one do not run without
 * that reading.  Cores 1 and 3 are claimed for their TCM windows (B4, B12) and
 * a loop runs on core 1 (B2), but core 3 is never started: the [0] group needs
 * a core 3 that nothing has started (probe_cold.c).  A core that runs in
 * memory is stopped before it is reset or released, but in the B10 trials
 * that measure that reset; each trial ends with a release of every core, which
 * resets the module.  The DMA load of B14 copies one buffer of this file or of
 * the heap block into another, with a channel the HAL hands out
 * (DMA_SUPPORT_DYN_CHANNEL_ALLOC).
 *
 * The words below are templates: the address of a buffer is patched into the
 * immediates of the entry at run time, and the return JMP_TCM3 / JMP_TCM4 is
 * moved to the window of PROBE_CORE when B4 reads the index as global.
 */
#include <stddef.h>
#include <string.h>
#include "rthw.h"
#include "mem_section.h"
#include "probe.h"
#include "reload.ptm.h"

/** Bus address of PC2, the PC of PROBE_CORE. */
#define RAM_PTM_PC2             0x500A10ACU
/** Bus address of TCM word 0. */
#define RAM_TCM_BUS             0x500A1200U
/** Words of each program buffer. */
#define RAM_WORDS               64U
/** Microseconds a free running probe runs before the CPU reads it. */
#define RAM_SPIN_US             20U
/** Bytes the HCPU copies in each pass of its load loop. */
#define RAM_LOAD_BYTES          256U
/** Bytes of the heap block that spans RAM1 and the start of RAM2. */
#define RAM_HEAP_BYTES          0x48000U
/** Addresses in RAM1 and RAM2 that the heap block has to cover. */
#define RAM_RAM1_ADDR           0x20030000U
#define RAM_RAM2_ADDR           0x20048000U
/** An address of the HPSYS bus with no memory behind it: above RAM2, below LPSYS RAM. */
#define RAM_HOLE_ADDR           0x20100000U
/** Timing windows in hclk cycles, as in probe_time.c. */
#define RAM_WINDOW_SHORT        (1UL << 20)
#define RAM_WINDOW_LONG         (1UL << 22)
/** B10: trials of a stop and a start, and of a stop, CoreReset and start, each from a module reset.  The
    generated loads and the release order of the example rely on these never getting stuck; none stuck in
    256 trials bounds the rate below 1.2 % (95 % confidence). */
#define RAM_B10_TRIALS          256U
/** B10: trials of a CoreReset while running, which gets stuck in some of them. */
#define RAM_B10_RESET_TRIALS    16U
/** B15: loads of the running RAM instance, each followed by a start. */
#define RAM_B15_LOADS           256U
/** B14: words of each DMA copy, and where the copies go in RAM1, inside the heap block of B9. */
#define RAM_DMA_WORDS           4096U
#define RAM_DMA_RAM1_SRC        0x20031000U
#define RAM_DMA_RAM1_DST        0x20036000U
/** Loads of ram_window(): none, a copy on the HCPU, a copy by DMA. */
#define RAM_LOAD_NONE           0
#define RAM_LOAD_CPU            1
#define RAM_LOAD_DMA            2
/** B13: channels of the output shift, OBASE = 8, which this board does not route to a pad. */
#define RAM_SHIFT_CHANNELS      0xFF00U
/** B13: words read until the IFIFO is empty, at most. */
#define RAM_DRAIN_MOST          16U
/** Marks a period that has no reading. */
#define RAM_NO_READING          INT32_MIN

_Static_assert(RAM_PTM_PC2 == (PTM1_BASE + offsetof(PTM_TypeDef, PC2)), "RAM_PTM_PC2 is PC2");
_Static_assert(RAM_TCM_BUS == (PTM1_BASE + 0x200U), "RAM_TCM_BUS is PTM1_CORE0_TCM");
_Static_assert((RAM_DMA_RAM1_SRC >= RAM_RAM1_ADDR + 0x100U)
               && (RAM_DMA_RAM1_SRC + 4U * RAM_DMA_WORDS <= RAM_DMA_RAM1_DST)
               && (RAM_DMA_RAM1_DST + 4U * RAM_DMA_WORDS <= HPSYS_RAM2_BASE),
               "B14 copies in RAM1, inside the heap block");

static const PTM_IoFifoInitTypeDef s_ram_io = {0};

/* B8, B12: a SET that pops an empty OFIFO stalls until the CPU writes a word. */
static const PTM_IoFifoInitTypeDef s_ram_fifo_io =
{
    .ofifo_en = 1U,
    .oblock = 1U,
};

/* B13: the blocking input path of P21, a push every 16 bits, the OFIFO on as
   in P21 so that the IFIFO holds 4 words. */
static const PTM_IoFifoInitTypeDef s_ram_in_io =
{
    .ififo_en = 1U,
    .iauto    = 1U,
    .irsh     = 1U,
    .iblock   = 1U,
    .ilimit   = 16U,
    .ofifo_en = 1U,
};

/* B13: the blocking output path, a pop every 8 bits, to CH8..15. */
static const PTM_IoFifoInitTypeDef s_ram_out_io =
{
    .ofifo_en = 1U,
    .oauto    = 1U,
    .obase    = 8U,
    .orsh     = 1U,
    .oblock   = 1U,
    .olimit   = 8U,
};

/* The entry ends the task at word 3, where the program comes back to; PSC 0, 1, 3. */
static const PTM_CoreCfgTypeDef s_ram_cfg[] =
{
    {.psc = 0U, .rep = 0U, .end0 = 3U, .end1 = 0U},
    {.psc = 1U, .rep = 0U, .end0 = 3U, .end1 = 0U},
    {.psc = 3U, .rep = 0U, .end0 = 3U, .end1 = 0U},
};

/* B6: three passes of the entry and the program. */
static const PTM_CoreCfgTypeDef s_ram_rep_cfg = {.psc = 0U, .rep = 2U, .end0 = 3U, .end1 = 0U};

/* B12: the entry with a word after JMP_X; the task ends at word 4. */
static const PTM_CoreCfgTypeDef s_ram_slot_cfg = {.psc = 0U, .rep = 0U, .end0 = 4U, .end1 = 0U};

/* B1 .. B5: programs that never end, PSC 0, 1, 3; END0 = 0 is no end check. */
static const PTM_CoreCfgTypeDef s_ram_loop_cfg[] =
{
    {.psc = 0U, .rep = 0U, .end0 = 0U, .end1 = 0U},
    {.psc = 1U, .rep = 0U, .end0 = 0U, .end1 = 0U},
    {.psc = 3U, .rep = 0U, .end0 = 0U, .end1 = 0U},
};

/* TCM entry: X = the address patched into the two immediates, then JMP_X;
   word 3 is where the program comes back to, and the end of the task. */
static const uint32_t s_ram_entry[] =
{
    PTM_SET(PTM_XL, PTM_ZERO, OP_ADD, 0),
    PTM_SET(PTM_XH, PTM_ZERO, OP_ADD, 0),
    PTM_JMP(JMP_X, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_WAIT(0, 0, 0),
};

/* B13: s_ram_entry through Y, which leaves X and its count of bits to the output shift (P12). */
static const uint32_t s_ram_entry_y[] =
{
    PTM_SET(PTM_YL, PTM_ZERO, OP_ADD, 0),
    PTM_SET(PTM_YH, PTM_ZERO, OP_ADD, 0),
    PTM_JMP(JMP_Y, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_WAIT(0, 0, 0),
};

/* B12: s_ram_entry with a word after JMP_X that the program never jumps to. */
static const uint32_t s_ram_entry_slot[] =
{
    PTM_SET(PTM_XL, PTM_ZERO, OP_ADD, 0),
    PTM_SET(PTM_XH, PTM_ZERO, OP_ADD, 0),
    PTM_JMP(JMP_X, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_SET(PTM_B, PTM_B, OP_OR, 0x0077),
    PTM_WAIT(0, 0, 0),
};

/* The returns a program in memory ends with, to word 3 or 4 of the window of
   core 0; ram_put() moves them to the window of PROBE_CORE when the index is global. */
static const uint32_t s_ram_ret[] =
{
    PTM_JMP(JMP_TCM3, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(JMP_TCM4, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
};

/* B5, B6, B9: a value, a bus read of the own PC, the return. */
static const uint32_t s_ram_basic[] =
{
    PTM_SET(PTM_A, PTM_ZERO, OP_ADD, 0x005A),
    PTM_LDM(PTM_Y, RAM_PTM_PC2),
    PTM_JMP(JMP_TCM3, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
};

/* B11: s_ram_basic without the read, in flash, with either return. */
static const uint32_t s_ram_flash_local[] =
{
    PTM_SET(PTM_A, PTM_ZERO, OP_ADD, 0x005A),
    PTM_JMP(JMP_TCM3, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
};

static const uint32_t s_ram_flash_global[] =
{
    PTM_SET(PTM_A, PTM_ZERO, OP_ADD, 0x005A),
    PTM_JMP(JMP_TCM35, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
};

/* B1, B9, B11: the timing loop, Y counts the rounds and X holds the address of word 0. */
static const uint32_t s_ram_loop[] =
{
    PTM_SET(PTM_Y, PTM_Y, OP_ADD, 1),
    PTM_JMP(JMP_X, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
};

/* B1: one SET more than s_ram_loop. */
static const uint32_t s_ram_loop_set[] =
{
    PTM_SET(PTM_Y, PTM_Y, OP_ADD, 1),
    PTM_SET(PTM_A, PTM_A, OP_ADD, 1),
    PTM_JMP(JMP_X, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
};

/* B1: s_ram_loop with a relative jump. */
static const uint32_t s_ram_loop_rel[] =
{
    PTM_SET(PTM_Y, PTM_Y, OP_ADD, 1),
    PTM_JMP(-1, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
};

/* B2: s_ram_loop with a WAIT of 20 cycles. */
static const uint32_t s_ram_loop_wait[] =
{
    PTM_SET(PTM_Y, PTM_Y, OP_ADD, 1),
    PTM_WAIT(0, 0, 20),
    PTM_JMP(JMP_X, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
};

/* B2: a core that waits in memory, round after round. */
static const uint32_t s_ram_wait_long[] =
{
    PTM_WAIT(0, 0, 0xFFFF),
    PTM_JMP(JMP_X, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
};

/* B3: a round of SET and JMP_X in the TCM and JMP_TCM2 in memory. */
static const uint32_t s_ram_switch_tcm[] =
{
    PTM_SET(PTM_XL, PTM_ZERO, OP_ADD, 0),
    PTM_SET(PTM_XH, PTM_ZERO, OP_ADD, 0),
    PTM_SET(PTM_Y, PTM_Y, OP_ADD, 1),
    PTM_JMP(JMP_X, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
};

static const uint32_t s_ram_switch_ram[] =
{
    PTM_JMP(JMP_TCM2, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
};

/* B6: three values and a loop on itself; END0 is set to bits of the address of word 1. */
static const uint32_t s_ram_end[] =
{
    PTM_SET(PTM_A, PTM_ZERO, OP_ADD, 1),
    PTM_SET(PTM_A, PTM_ZERO, OP_ADD, 2),
    PTM_SET(PTM_A, PTM_ZERO, OP_ADD, 3),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
};

/* B6: one count per pass. */
static const uint32_t s_ram_rep[] =
{
    PTM_SET(PTM_B, PTM_B, OP_ADD, 1),
    PTM_JMP(JMP_TCM3, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
};

/* B8: a pop of the empty OFIFO in memory. */
static const uint32_t s_ram_fifo[] =
{
    PTM_SET(PTM_A, PTM_FIFO, OP_ADD, 0),
    PTM_JMP(JMP_TCM3, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
};

/* B13: a loop on a blocking shift at word 1, the same words in the TCM and in
   RAM; B counts the shifts done.  The jump is relative, as neither X nor Y is
   free to hold an address. */
static const uint32_t s_ram_shift_in[] =
{
    PTM_SET(PTM_A, PTM_A, OP_ADD, 1),
    PTM_IO(IO_PULL8, IO_NOP, IO_NOP, 0),
    PTM_SET(PTM_B, PTM_B, OP_ADD, 1),
    PTM_JMP(-2, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
};

static const uint32_t s_ram_shift_out[] =
{
    PTM_SET(PTM_A, PTM_A, OP_ADD, 1),
    PTM_IO(IO_PUSH8, IO_NOP, IO_NOP, 0),
    PTM_SET(PTM_B, PTM_B, OP_ADD, 1),
    PTM_JMP(-2, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
};

/* B13: the words the CPU writes to the stalled output shift, one at a time;
   each shift moves out the low byte. */
static const uint32_t s_ram_out_words[] =
{
    0x445566A5U, 0x8899AA3CU, 0xCCDDEE96U,
};

/* B12: a stall on the OFIFO, then three words the CPU rewrites during the
   stall with those of s_ram_pf_new.  A = 0x111 when the core had fetched all
   three before the stall, 0x222 when it had fetched none. */
static const uint32_t s_ram_pf[] =
{
    PTM_SET(PTM_B, PTM_FIFO, OP_ADD, 0),
    PTM_SET(PTM_A, PTM_ZERO, OP_ADD, 0x0001),
    PTM_SET(PTM_A, PTM_A, OP_ADD, 0x0010),
    PTM_SET(PTM_A, PTM_A, OP_ADD, 0x0100),
    PTM_JMP(JMP_TCM3, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
};

static const uint32_t s_ram_pf_new[] =
{
    PTM_SET(PTM_A, PTM_ZERO, OP_ADD, 0x0002),
    PTM_SET(PTM_A, PTM_A, OP_ADD, 0x0020),
    PTM_SET(PTM_A, PTM_A, OP_ADD, 0x0200),
};

/* B12: s_ram_pf in the TCM, ending at word 4. */
static const uint32_t s_ram_pf_tcm[] =
{
    PTM_SET(PTM_B, PTM_FIFO, OP_ADD, 0),
    PTM_SET(PTM_A, PTM_ZERO, OP_ADD, 0x0001),
    PTM_SET(PTM_A, PTM_A, OP_ADD, 0x0010),
    PTM_SET(PTM_A, PTM_A, OP_ADD, 0x0100),
    PTM_WAIT(0, 0, 0),
};

/* B12: a word after the return that the program never jumps to. */
static const uint32_t s_ram_slot[] =
{
    PTM_SET(PTM_A, PTM_ZERO, OP_ADD, 0x0001),
    PTM_JMP(JMP_TCM4, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_SET(PTM_B, PTM_B, OP_OR, 0x0100),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
};

/* B4: marks at word 4 of the windows of cores 1 and 3. */
static const uint32_t s_ram_mark1[] =
{
    PTM_WAIT(0, 0, 0),
    PTM_WAIT(0, 0, 0),
    PTM_WAIT(0, 0, 0),
    PTM_WAIT(0, 0, 0),
    PTM_SET(PTM_B, PTM_ZERO, OP_ADD, 0x0011),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
};

static const uint32_t s_ram_mark3[] =
{
    PTM_WAIT(0, 0, 0),
    PTM_WAIT(0, 0, 0),
    PTM_WAIT(0, 0, 0),
    PTM_WAIT(0, 0, 0),
    PTM_SET(PTM_B, PTM_ZERO, OP_ADD, 0x0033),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
};

/* B4: JMP_TCM20 from word 0 of core 2, whose window is TCM[32..47]: global,
   it lands on the mark of core 1 at TCM[20]; relative to the window, on the
   mark of core 3 at TCM[52]; within the window, on 0x22 at word 4.  Every
   other word is a loop on itself. */
static const uint32_t s_ram_b4_20[] =
{
    PTM_JMP(JMP_TCM20, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_SET(PTM_B, PTM_ZERO, OP_ADD, 0x0022),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
};

/* B4: the same with JMP_TCM52: global, the mark of core 3; relative, (32 + 52) % 64 = 20, core 1. */
static const uint32_t s_ram_b4_52[] =
{
    PTM_JMP(JMP_TCM52, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_SET(PTM_B, PTM_ZERO, OP_ADD, 0x0022),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
};

/* B5: a bus read of the own PC in the TCM, then a loop on itself. */
static const uint32_t s_ram_pc_tcm[] =
{
    PTM_SET(PTM_B, PTM_ZERO, OP_ADD, 0x0001),
    PTM_LDM(PTM_X, RAM_PTM_PC2),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
};

/* B5: JMP_X from word 0 of core 2 with X = 20 or 52, in the layout of s_ram_b4_20. */
static const uint32_t s_ram_b5_jx[] =
{
    PTM_JMP(JMP_X, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_SET(PTM_B, PTM_ZERO, OP_ADD, 0x0022),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
};

/* B12: a value and the return at TCM[62] and TCM[63], the last two words of
   the TCM, in the window of core 3; core 2 runs them through their bus
   address.  It is loaded through ram_put(), which moves the return. */
static const uint32_t s_ram_tcm_end[] =
{
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_JMP(0, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
    PTM_SET(PTM_A, PTM_ZERO, OP_ADD, 0x005A),
    PTM_JMP(JMP_TCM3, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
};

/* B7: a word that is not an instruction of the program: a loop on itself after the zeros. */
static const uint32_t s_ram_guard[] =
{
    PTM_SET(PTM_A, PTM_ZERO, OP_ADD, 0x005A),
    PTM_JMP(JMP_TCM3, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),
};

/** Program buffer in .bss; s_ram_code1 is the buffer of core 1. */
static uint32_t s_ram_code[RAM_WORDS] __attribute__((aligned(32)));
static uint32_t s_ram_code1[RAM_WORDS] __attribute__((aligned(32)));
/** Program buffer in PSRAM, cached write back for the HCPU. */
L2_NON_RET_BSS_SECT(ptm_probe, static uint32_t s_ram_psram[RAM_WORDS] __attribute__((aligned(32))));
/** TCM words patched before the load. */
static uint32_t s_ram_tcm[16];
/** Source and destination of the copies of the HCPU load. */
static uint32_t s_ram_load_src[RAM_LOAD_BYTES / 4U];
static uint32_t s_ram_load_dst[RAM_LOAD_BYTES / 4U];
/** B14: source and destination of the DMA copies in RAM0, next to s_ram_code. */
static uint32_t s_ram_dma_src0[RAM_DMA_WORDS];
static uint32_t s_ram_dma_dst0[RAM_DMA_WORDS];

/** B14: the DMA channel, the buffers it copies between, and the copies it ended. */
static DMA_HandleTypeDef s_ram_dma;
static uint32_t *s_ram_dma_src;
static uint32_t *s_ram_dma_dst;
static uint32_t s_ram_dma_copies;
/** B14: hclk cycles of the windows the DMA ran in. */
static uint32_t s_ram_dma_cycles;

/** Handles of cores 1 and 3; the HAL keeps pointers to them. */
static PTM_CoreHandleTypeDef s_ram_side[2];

/** B4: 1 when JMP_TCMn read as relative to the window, 0 global, -1 no reading. */
static int s_ram_local = -1;

static const char *const s_ram_how[] = {"ended", "aborted", "timeout"};

static const char *ram_region(uint32_t addr);

/**
 * @brief  Copy a program to a buffer, moving its returns to the TCM index B4 measured.
 * @param  dst   Buffer
 * @param  src   Template
 * @param  words Words of the template
 */
static void ram_put(uint32_t *dst, const uint32_t *src, uint32_t words)
{
    uint32_t i;

    for (i = 0U; i < words; i++)
    {
        uint32_t w = src[i];

        if (((w == s_ram_ret[0]) || (w == s_ram_ret[1])) && (s_ram_local == 0))
        {
            w += PROBE_CORE * PTM_TCM_WORDS_PER_CORE;
        }
        dst[i] = w;
    }
    __DSB();
}

/**
 * @brief  Claim PROBE_CORE with an entry that jumps to @p addr.
 * @param  entry Template of the entry, its words 0 and 1 take the address
 * @param  words Words of the entry
 * @param  addr  Bus address the entry jumps to
 * @param  cfg   CCRx
 * @param  io    ICRx / OCRx
 * @retval RT_EOK, or -RT_ERROR
 */
static rt_err_t ram_claim(const uint32_t *entry, uint32_t words, uint32_t addr, const PTM_CoreCfgTypeDef *cfg,
                          const PTM_IoFifoInitTypeDef *io)
{
    probe_words_t prog = {s_ram_tcm, words, cfg, io};

    memcpy(s_ram_tcm, entry, words * sizeof(uint32_t));
    s_ram_tcm[0] |= addr & 0xFFFFU;
    s_ram_tcm[1] |= addr >> 16;

    return probe_claim_words(&prog);
}

/**
 * @brief  Claim core 1 or 3 and load a program into it, without starting it.
 * @param  h     Handle
 * @param  core  Core index
 * @param  code  Words
 * @param  words Number of words
 * @param  cfg   CCRx
 * @retval RT_EOK, or -RT_ERROR with the core released
 */
static rt_err_t ram_side_claim(PTM_CoreHandleTypeDef *h, uint32_t core, const uint32_t *code, uint32_t words,
                               const PTM_CoreCfgTypeDef *cfg)
{
    h->core = core;
    if (HAL_PTM_CoreInit(h) != HAL_OK)
    {
        return -RT_ERROR;
    }
    if ((HAL_PTM_CoreLoadCode(h, code, words) != HAL_OK) || (HAL_PTM_CoreConfig(h, cfg) != HAL_OK)
            || (HAL_PTM_CoreConfigIo(h, &s_ram_io) != HAL_OK) || (HAL_PTM_CoreReset(h) != HAL_OK))
    {
        (void)HAL_PTM_CoreDeInit(h);
        return -RT_ERROR;
    }

    return RT_EOK;
}

/**
 * @brief  Wait for the end of the task of PROBE_CORE, and stop it when it did not end.
 * @param  ms Timeout
 * @retval 0 ended, 1 aborted, 2 timeout
 */
static uint32_t ram_finish(uint32_t ms)
{
    HAL_StatusTypeDef r = HAL_PTM_CoreWaitDone(&g_probe_core, ms);

    if (r == HAL_OK)
    {
        return 0U;
    }
    (void)HAL_PTM_CoreStop(&g_probe_core);

    return (r == HAL_ERROR) ? 1U : 2U;
}

/** @brief Register @p reg of PROBE_CORE. */
static uint32_t ram_reg(PTM_RegTypeDef reg)
{
    return HAL_PTM_CoreGetReg(&g_probe_core, reg);
}

/**
 * @brief  Run a program in memory that returns to the end of the entry.
 * @param  addr Address of the program
 * @param  cfg  CCRx
 * @param  io   ICRx / OCRx
 * @param  how  0 ended, 1 aborted, 2 timeout
 * @retval RT_EOK, or -RT_ERROR when the core could not be claimed
 */
static rt_err_t ram_run(uint32_t addr, const PTM_CoreCfgTypeDef *cfg, const PTM_IoFifoInitTypeDef *io,
                        uint32_t *how)
{
    if (ram_claim(s_ram_entry, 4U, addr, cfg, io) != RT_EOK)
    {
        return -RT_ERROR;
    }
    (void)HAL_PTM_CoreStart(&g_probe_core);
    *how = ram_finish(10U);

    return RT_EOK;
}

/**
 * @brief  Run s_ram_basic, or a program already in place, at @p addr and print what it left.
 * @param  label Probe and what it does
 * @param  addr  Address of the program
 */
static void ram_print_basic(const char *label, uint32_t addr)
{
    PTM_CoreStatusTypeDef status;
    uint32_t how;

    if (ram_run(addr, &s_ram_cfg[0], &s_ram_io, &how) != RT_EOK)
    {
        rt_kprintf("%s: no reading\n", label);
        return;
    }
    (void)HAL_PTM_CoreGetStatus(&g_probe_core, &status);
    rt_kprintf("%s: %s, A = 0x%04x, error %u\n", label, s_ram_how[how], (unsigned)ram_reg(PTM_REG_A),
               (unsigned)status.error);
    probe_release();
}

/* ---- B4, B5: the TCM index of JMP_TCMn and the PC ---------------------------- */

/**
 * @brief  B4, B5: run one program of core 2 that jumps from word 0, next to the marks of cores 1 and 3.
 * @param  label Probe
 * @param  code  s_ram_b4_20, s_ram_b4_52 or s_ram_b5_jx
 * @param  x     X at the start
 * @retval B after the run, or 0xFFFFFFFF without a reading
 */
static uint32_t ram_b4_one(const char *label, const uint32_t *code, uint32_t x)
{
    const probe_words_t prog = {code, 16U, &s_ram_loop_cfg[0], &s_ram_io};
    PTM_CoreStatusTypeDef status;
    uint32_t b;

    if (probe_claim_words(&prog) != RT_EOK)
    {
        rt_kprintf("%s: no reading\n", label);
        return 0xFFFFFFFFU;
    }
    (void)HAL_PTM_CoreSetReg(&g_probe_core, PTM_REG_X, x);
    (void)HAL_PTM_CoreStart(&g_probe_core);
    HAL_Delay_us(RAM_SPIN_US);
    (void)HAL_PTM_CoreStop(&g_probe_core);
    (void)HAL_PTM_CoreGetStatus(&g_probe_core, &status);
    b = ram_reg(PTM_REG_B);
    rt_kprintf("%s: B = 0x%04x, PC = %u, error %u, tcm %u\n", label, (unsigned)b, (unsigned)status.pc,
               (unsigned)status.error, (unsigned)status.tcm_conflict);
    probe_release();

    return b;
}

/** @brief B4: JMP_TCM20 and JMP_TCM52 on core 2; B5: JMP_X with X = 20 and 52. */
static void ram_b4(void)
{
    uint32_t b20;
    uint32_t b52;

    if (ram_side_claim(&s_ram_side[0], 1U, s_ram_mark1, 6U, &s_ram_loop_cfg[0]) != RT_EOK)
    {
        rt_kprintf("B4: no reading, core 1 not claimed\n");
        return;
    }
    if (ram_side_claim(&s_ram_side[1], 3U, s_ram_mark3, 6U, &s_ram_loop_cfg[0]) != RT_EOK)
    {
        rt_kprintf("B4: no reading, core 3 not claimed\n");
        (void)HAL_PTM_CoreDeInit(&s_ram_side[0]);
        return;
    }

    b20 = ram_b4_one("P5 JMP_TCM20 on core 2, 0x11 at TCM[20], 0x33 at TCM[52], 0x22 at its word 4", s_ram_b4_20,
                     0U);
    b52 = ram_b4_one("P5 JMP_TCM52 on core 2, 0x11 at TCM[20], 0x33 at TCM[52], 0x22 at its word 4", s_ram_b4_52,
                     0U);
    (void)ram_b4_one("B5 JMP_X with X = 20 on core 2, the same marks", s_ram_b5_jx, 20U);
    (void)ram_b4_one("B5 JMP_X with X = 52 on core 2, the same marks", s_ram_b5_jx, 52U);

    (void)HAL_PTM_CoreDeInit(&s_ram_side[1]);
    (void)HAL_PTM_CoreDeInit(&s_ram_side[0]);

    if ((b20 == 0x11U) && (b52 == 0x33U))
    {
        s_ram_local = 0;
    }
    else if ((b20 == 0x33U) && (b52 == 0x11U))
    {
        s_ram_local = 1;
    }
}

/** @brief B5: the PC of a program in the TCM, stepped and free running, and its bus read. */
static void ram_b5_tcm(void)
{
    const probe_words_t prog = {s_ram_pc_tcm, 3U, &s_ram_loop_cfg[0], &s_ram_io};
    uint32_t pc[4];
    uint32_t x_step;
    uint32_t i;

    if (probe_claim_words(&prog) != RT_EOK)
    {
        rt_kprintf("B5: no reading\n");
        return;
    }
    pc[0] = ram_reg(PTM_REG_PC);
    for (i = 1U; i < 4U; i++)
    {
        (void)HAL_PTM_CoreStep(&g_probe_core);
        HAL_Delay_us(2U);
        pc[i] = ram_reg(PTM_REG_PC);
    }
    x_step = ram_reg(PTM_REG_X);
    rt_kprintf("B5 PC of core 2 in the TCM after the load and after 1, 2, 3 steps: %u %u %u %u, X = %u\n",
               (unsigned)pc[0], (unsigned)pc[1], (unsigned)pc[2], (unsigned)pc[3], (unsigned)x_step);

    (void)HAL_PTM_CoreReset(&g_probe_core);
    (void)HAL_PTM_CoreStart(&g_probe_core);
    HAL_Delay_us(RAM_SPIN_US);
    (void)HAL_PTM_CoreStop(&g_probe_core);
    rt_kprintf("B5 LDM of PC2 at TCM word 1, then a loop on word 2: X = %u, PC = %u\n",
               (unsigned)ram_reg(PTM_REG_X), (unsigned)ram_reg(PTM_REG_PC));
    probe_release();
}

/** @brief B5, B6: a program in RAM that reads its PC and returns; the PC the CPU reads during a RAM loop. */
static void ram_b5_ram(void)
{
    PTM_CoreStatusTypeDef status;
    uint32_t addr = (uint32_t)&s_ram_code[0];
    uint32_t how;
    int32_t lo = INT32_MAX;
    int32_t hi = INT32_MIN;
    uint32_t i;
    uint32_t n;

    ram_put(s_ram_code, s_ram_basic, 3U);
    if (ram_run(addr, &s_ram_cfg[0], &s_ram_io, &how) != RT_EOK)
    {
        rt_kprintf("B5: no reading\n");
        return;
    }
    (void)HAL_PTM_CoreGetStatus(&g_probe_core, &status);
    rt_kprintf("B6 a RAM program ending in JMP_TCMn to END0: %s, A = 0x%04x, error %u\n", s_ram_how[how],
               (unsigned)ram_reg(PTM_REG_A), (unsigned)status.error);
    rt_kprintf("B5 LDM of PC2 at RAM word 1: Y = word 0 %+d, X = word 0 %+d, PC at the end = %u\n",
               (int)(ram_reg(PTM_REG_Y) - addr), (int)(ram_reg(PTM_REG_X) - addr), (unsigned)status.pc);
    probe_release();

    ram_put(s_ram_code, s_ram_loop, 2U);
    if (ram_claim(s_ram_entry, 4U, addr, &s_ram_loop_cfg[0], &s_ram_io) != RT_EOK)
    {
        rt_kprintf("B5: no reading\n");
        return;
    }
    (void)HAL_PTM_CoreStart(&g_probe_core);
    HAL_Delay_us(RAM_SPIN_US);
    for (i = 0U; i < 64U; i++)
    {
        int32_t d = (int32_t)(ram_reg(PTM_REG_PC) - addr);

        lo = (d < lo) ? d : lo;
        hi = (d > hi) ? d : hi;
        /* One NOP more before each read: reads a whole number of 16 hclk
           rounds apart would all see the same word. */
        for (n = 0U; n < i; n++)
        {
            __NOP();
        }
    }
    (void)HAL_PTM_CoreStop(&g_probe_core);
    rt_kprintf("B5 PC the CPU reads during a RAM loop of 2 words: word 0 %+d .. word 0 %+d\n", (int)lo, (int)hi);
    probe_release();
}

/* ---- B6: END0 and REP ----------------------------------------------------------- */

/** @brief B6: END0 set to bits of the address of a RAM word, and REP with a RAM program. */
static void ram_b6(void)
{
    PTM_CoreCfgTypeDef cfg = {.psc = 0U, .rep = 0U, .end0 = 0U, .end1 = 0U};
    uint32_t off = 0U;
    uint32_t addr;
    uint32_t how;

    /* A place where bits 9..2 and bits 7..0 of the address of word 1 are
       neither 0..3, which the entry runs, nor equal. */
    for (off = 0U; off < RAM_WORDS - 8U; off++)
    {
        uint32_t w1 = (uint32_t)&s_ram_code[off + 1U];
        uint32_t e_word = (w1 >> 2) & 0xFFU;
        uint32_t e_byte = w1 & 0xFFU;

        if ((e_word > 3U) && (e_byte > 3U) && (e_word != e_byte))
        {
            break;
        }
    }
    addr = (uint32_t)&s_ram_code[off];
    ram_put(&s_ram_code[off], s_ram_end, 4U);

    cfg.end0 = (uint8_t)(((addr + 4U) >> 2) & 0xFFU);
    if (ram_run(addr, &cfg, &s_ram_io, &how) == RT_EOK)
    {
        rt_kprintf("B6 END0 = bits 9..2 of the address of RAM word 1: %s, A = %u\n", s_ram_how[how],
                   (unsigned)ram_reg(PTM_REG_A));
        probe_release();
    }
    cfg.end0 = (uint8_t)((addr + 4U) & 0xFFU);
    if (ram_run(addr, &cfg, &s_ram_io, &how) == RT_EOK)
    {
        rt_kprintf("B6 END0 = bits 7..0 of the address of RAM word 1: %s, A = %u\n", s_ram_how[how],
                   (unsigned)ram_reg(PTM_REG_A));
        probe_release();
    }

    ram_put(s_ram_code, s_ram_rep, 2U);
    if (ram_run((uint32_t)&s_ram_code[0], &s_ram_rep_cfg, &s_ram_io, &how) == RT_EOK)
    {
        rt_kprintf("B6 REP = 2, the RAM program adds 1 to B: %s, B = %u\n", s_ram_how[how],
                   (unsigned)ram_reg(PTM_REG_B));
        probe_release();
    }
}

/* ---- B1, B2, B3, B14: timing ----------------------------------------------------- */

/**
 * @brief  B14: set up a memory to memory channel that copies @p src to @p dst.
 * @param  src Source, RAM_DMA_WORDS words
 * @param  dst Destination, RAM_DMA_WORDS words
 * @retval RT_EOK, or -RT_ERROR when the HAL refused the channel
 */
static rt_err_t ram_dma_init(uint32_t *src, uint32_t *dst)
{
    uint32_t i;

    memset(&s_ram_dma, 0, sizeof(s_ram_dma));
    s_ram_dma.Instance = DMA1_Channel5;
    /* No request line: the HAL routes none for a memory to memory channel. */
    s_ram_dma.Init.Request = 0U;
    s_ram_dma.Init.Direction = DMA_MEMORY_TO_MEMORY;
    s_ram_dma.Init.PeriphInc = DMA_PINC_ENABLE;
    s_ram_dma.Init.MemInc = DMA_MINC_ENABLE;
    s_ram_dma.Init.PeriphDataAlignment = DMA_PDATAALIGN_WORD;
    s_ram_dma.Init.MemDataAlignment = DMA_MDATAALIGN_WORD;
    s_ram_dma.Init.Mode = DMA_NORMAL;
    s_ram_dma.Init.Priority = DMA_PRIORITY_HIGH;
    if (HAL_DMA_Init(&s_ram_dma) != HAL_OK)
    {
        return -RT_ERROR;
    }
    for (i = 0U; i < RAM_DMA_WORDS; i++)
    {
        src[i] = i * 0x9E3779B9U;
        dst[i] = 0U;
    }
    __DSB();
    s_ram_dma_src = src;
    s_ram_dma_dst = dst;
    s_ram_dma_copies = 0U;
    s_ram_dma_cycles = 0U;

    return RT_EOK;
}

/** @brief B14: start one copy. */
static rt_err_t ram_dma_kick(void)
{
    return (HAL_DMA_Start(&s_ram_dma, (uint32_t)s_ram_dma_src, (uint32_t)s_ram_dma_dst, RAM_DMA_WORDS) == HAL_OK)
           ? RT_EOK : -RT_ERROR;
}

/**
 * @brief  B14: start the next copy when the last one ended.
 *
 * Polled with the interrupts off: a timeout of 0 to HAL_DMA_PollForTransfer()
 * is safe only once the TC flag is set.
 */
static void ram_dma_again(void)
{
    if (__HAL_DMA_GET_FLAG(&s_ram_dma, __HAL_DMA_GET_TC_FLAG_INDEX(&s_ram_dma)) != 0U)
    {
        (void)HAL_DMA_PollForTransfer(&s_ram_dma, HAL_DMA_FULL_TRANSFER, 0U);
        s_ram_dma_copies++;
        (void)ram_dma_kick();
    }
}

/**
 * @brief  B14: wait for the copy in progress to end; s_ram_dma_copies counts only those that end in a window.
 * @retval RT_EOK, or -RT_ERROR when it did not end
 */
static rt_err_t ram_dma_wait(void)
{
    return (HAL_DMA_PollForTransfer(&s_ram_dma, HAL_DMA_FULL_TRANSFER, 100U) == HAL_OK) ? RT_EOK : -RT_ERROR;
}

/**
 * @brief  B14: hclk cycles of one copy with no core running, in thousandths of a cycle per word.
 * @retval Cycles per word, or RAM_NO_READING
 */
static int32_t ram_dma_alone(void)
{
    rt_base_t level;
    uint32_t start;
    uint32_t cycles;

    level = rt_hw_interrupt_disable();
    start = HAL_DBG_DWT_GetCycles();
    if (ram_dma_kick() != RT_EOK)
    {
        rt_hw_interrupt_enable(level);
        return RAM_NO_READING;
    }
    while ((__HAL_DMA_GET_FLAG(&s_ram_dma, __HAL_DMA_GET_TC_FLAG_INDEX(&s_ram_dma)) == 0U)
            && ((HAL_DBG_DWT_GetCycles() - start) < RAM_WINDOW_LONG))
    {
    }
    cycles = HAL_DBG_DWT_GetCycles() - start;
    rt_hw_interrupt_enable(level);
    if (ram_dma_wait() != RT_EOK)
    {
        return RAM_NO_READING;
    }

    return (int32_t)(((uint64_t)cycles * 1000U + RAM_DMA_WORDS / 2U) / RAM_DMA_WORDS);
}

/**
 * @brief  Run the loaded loop of @p h for one window; Y counts the rounds.
 * @param  h      Core
 * @param  target Window, hclk cycles
 * @param  load   RAM_LOAD_NONE, RAM_LOAD_CPU or RAM_LOAD_DMA during the window
 * @param  count  Rounds
 * @param  window Measured window
 * @retval RT_EOK, or -RT_ERROR on a core error or a DMA copy that did not end
 */
static rt_err_t ram_window(PTM_CoreHandleTypeDef *h, uint32_t target, int load, uint32_t *count, uint32_t *window)
{
    PTM_CoreStatusTypeDef status;
    rt_base_t level;
    uint32_t start;

    (void)HAL_PTM_CoreReset(h);
    /* The copy starts before the core, so that the DMA runs all through the window. */
    if ((load == RAM_LOAD_DMA) && (ram_dma_kick() != RT_EOK))
    {
        return -RT_ERROR;
    }
    level = rt_hw_interrupt_disable();
    start = HAL_DBG_DWT_GetCycles();
    (void)HAL_PTM_CoreStart(h);
    while ((HAL_DBG_DWT_GetCycles() - start) < target)
    {
        if (load == RAM_LOAD_CPU)
        {
            memcpy(s_ram_load_dst, s_ram_load_src, RAM_LOAD_BYTES);
            __DSB();
        }
        else if (load == RAM_LOAD_DMA)
        {
            ram_dma_again();
        }
    }
    (void)HAL_PTM_CoreStop(h);
    *window = HAL_DBG_DWT_GetCycles() - start;
    rt_hw_interrupt_enable(level);
    if (load == RAM_LOAD_DMA)
    {
        s_ram_dma_cycles += *window;
        if (ram_dma_wait() != RT_EOK)
        {
            rt_kprintf("    DMA copy did not end\n");
            return -RT_ERROR;
        }
    }

    *count = HAL_PTM_CoreGetReg(h, PTM_REG_Y);
    (void)HAL_PTM_CoreGetStatus(h, &status);
    if ((status.error != 0U) || (status.tcm_conflict != 0U))
    {
        rt_kprintf("    core error: pc = 0x%08x, error = %u, tcm conflict = %u\n", (unsigned)status.pc,
                   (unsigned)status.error, (unsigned)status.tcm_conflict);
        return -RT_ERROR;
    }

    return RT_EOK;
}

/**
 * @brief  Cycles per round of the loaded loop of @p h, in thousandths.
 * @param  h    Core
 * @param  load RAM_LOAD_NONE, RAM_LOAD_CPU or RAM_LOAD_DMA during the windows
 * @retval Period, or RAM_NO_READING
 */
static int32_t ram_period(PTM_CoreHandleTypeDef *h, int load)
{
    uint32_t count[3];
    uint32_t window[3];
    uint64_t span;
    uint64_t rounds;
    uint32_t div = (uint32_t)h->Init.psc + 1U;

    if ((ram_window(h, RAM_WINDOW_SHORT, load, &count[2], &window[2]) != RT_EOK)
            || (ram_window(h, RAM_WINDOW_SHORT, load, &count[0], &window[0]) != RT_EOK)
            || (ram_window(h, RAM_WINDOW_LONG, load, &count[1], &window[1]) != RT_EOK)
            || (count[1] <= count[0]))
    {
        return RAM_NO_READING;
    }
    span = (uint64_t)(window[1] - window[0]);
    rounds = (uint64_t)(count[1] - count[0]) * div;

    return (int32_t)((span * 1000U + rounds / 2U) / rounds);
}

/**
 * @brief  Measure a loop in memory on PROBE_CORE and print its period.
 * @param  label Probe
 * @param  addr  Address of the loop, already in place
 * @param  cfg   CCRx
 * @param  load  RAM_LOAD_NONE, RAM_LOAD_CPU or RAM_LOAD_DMA during the windows
 * @retval Period, or RAM_NO_READING
 */
static int32_t ram_loop(const char *label, uint32_t addr, const PTM_CoreCfgTypeDef *cfg, int load)
{
    int32_t p;

    if (ram_claim(s_ram_entry, 4U, addr, cfg, &s_ram_io) != RT_EOK)
    {
        rt_kprintf("%s: no reading\n", label);
        return RAM_NO_READING;
    }
    p = ram_period(&g_probe_core, load);
    probe_release();
    if (p == RAM_NO_READING)
    {
        rt_kprintf("%s: no reading\n", label);
    }
    else
    {
        rt_kprintf("%s: period %dm\n", label, (int)p);
    }

    return p;
}

/**
 * @brief  B14: periods of the RAM loop at @p addr, PSC 0, while a DMA channel copies @p src to @p dst.
 *
 * Four periods, each from three windows the DMA runs all through; then the
 * copies that ended in the windows and their cycles a word, next to those of
 * one copy alone, which show that the DMA ran and how much the loop slowed it.
 * The cycles in the windows include the restart of each copy.
 * @param  label Probe
 * @param  what  Probe of the line on the DMA: where it copies, where the loop is
 * @param  addr  Address of s_ram_loop, already in place
 * @param  src   Source of the copies, RAM_DMA_WORDS words
 * @param  dst   Destination of the copies, RAM_DMA_WORDS words
 * @param  ram   Region @p what names for both, as ram_region() names it
 */
static void ram_dma_loop(const char *label, const char *what, uint32_t addr, uint32_t *src, uint32_t *dst,
                         const char *ram)
{
    int32_t lo = INT32_MAX;
    int32_t hi = INT32_MIN;
    int32_t alone;
    int32_t p;
    uint32_t loaded = 0U;
    uint32_t i;

    /* The linker places s_ram_dma_src0 and s_ram_dma_dst0: the lines name the region of the buffers. */
    if ((strcmp(ram_region((uint32_t)src), ram) != 0)
            || (strcmp(ram_region((uint32_t)src + 4U * RAM_DMA_WORDS - 1U), ram) != 0)
            || (strcmp(ram_region((uint32_t)dst), ram) != 0)
            || (strcmp(ram_region((uint32_t)dst + 4U * RAM_DMA_WORDS - 1U), ram) != 0))
    {
        rt_kprintf("%s: no reading, the buffers are at 0x%08x and 0x%08x\n", label, (unsigned)(uint32_t)src,
                   (unsigned)(uint32_t)dst);
        rt_kprintf("%s: no reading\n", what);
        return;
    }
    if (ram_dma_init(src, dst) != RT_EOK)
    {
        rt_kprintf("%s: no reading, no DMA channel\n", label);
        return;
    }
    alone = ram_dma_alone();
    for (i = 0U; i < 4U; i++)
    {
        p = ram_loop("    [B14 one period with the DMA copying]", addr, &s_ram_loop_cfg[0], RAM_LOAD_DMA);
        if (p == RAM_NO_READING)
        {
            break;
        }
        lo = (p < lo) ? p : lo;
        hi = (p > hi) ? p : hi;
    }
    if (s_ram_dma_copies != 0U)
    {
        loaded = (uint32_t)(((uint64_t)s_ram_dma_cycles * 1000U) / ((uint64_t)s_ram_dma_copies * RAM_DMA_WORDS));
    }
    if ((i < 4U) || (alone == RAM_NO_READING))
    {
        rt_kprintf("%s: no reading\n", label);
        rt_kprintf("%s: no reading\n", what);
    }
    else
    {
        rt_kprintf("%s: period %dm .. %dm\n", label, (int)lo, (int)hi);
        rt_kprintf("%s: %u copies of %u words in the windows, %um hclk a word, alone %dm, right %u\n", what,
                   (unsigned)s_ram_dma_copies, (unsigned)RAM_DMA_WORDS, (unsigned)loaded, (int)alone,
                   (unsigned)(memcmp(src, dst, RAM_DMA_WORDS * sizeof(uint32_t)) == 0));
    }
    (void)HAL_DMA_DeInit(&s_ram_dma);
}

/** @brief B1, B2, B3, B14: periods of loops in RAM, at PSC 0, 1, 3, with and without load. */
static void ram_timing(void)
{
    uint32_t addr = (uint32_t)&s_ram_code[0];
    int32_t lo = INT32_MAX;
    int32_t hi = INT32_MIN;
    int32_t p;
    uint32_t i;

    ram_put(s_ram_code, s_ram_loop, 2U);
    (void)ram_loop("B1 RAM0 loop SET; JMP_X, PSC = 0", addr, &s_ram_loop_cfg[0], 0);
    (void)ram_loop("B1 RAM0 loop SET; JMP_X, PSC = 1", addr, &s_ram_loop_cfg[1], 0);
    (void)ram_loop("B1 RAM0 loop SET; JMP_X, PSC = 3", addr, &s_ram_loop_cfg[2], 0);
    for (i = 0U; i < 4U; i++)
    {
        p = ram_loop("    [B1 RAM0 loop SET; JMP_X, HCPU copying]", addr, &s_ram_loop_cfg[0], 1);
        lo = (p < lo) ? p : lo;
        hi = (p > hi) ? p : hi;
    }
    rt_kprintf("B1 RAM0 loop SET; JMP_X while the HCPU copies in RAM0: period %dm .. %dm\n", (int)lo, (int)hi);
    ram_dma_loop("B14 RAM0 loop SET; JMP_X while a DMA channel copies in RAM0", "B14 DMA in RAM0, loop in RAM0", addr,
                 s_ram_dma_src0, s_ram_dma_dst0, "RAM0");

    ram_put(s_ram_code, s_ram_loop_set, 3U);
    (void)ram_loop("B1 RAM0 loop SET; SET; JMP_X", addr, &s_ram_loop_cfg[0], 0);
    ram_put(s_ram_code, s_ram_loop_rel, 2U);
    (void)ram_loop("B1 RAM0 loop SET; JMP -1", addr, &s_ram_loop_cfg[0], 0);
    ram_put(s_ram_code, s_ram_loop_wait, 3U);
    (void)ram_loop("B2 RAM0 loop SET; WAIT dly 20; JMP_X", addr, &s_ram_loop_cfg[0], 0);

    /* B3: the TCM half of the round is its own entry: SET XL, SET XH run once. */
    if (s_ram_local >= 0)
    {
        probe_words_t prog = {s_ram_tcm, 4U, &s_ram_loop_cfg[0], &s_ram_io};

        ram_put(s_ram_code, s_ram_switch_ram, 1U);
        if (s_ram_local == 0)
        {
            s_ram_code[0] += PROBE_CORE * PTM_TCM_WORDS_PER_CORE;
        }
        __DSB();
        memcpy(s_ram_tcm, s_ram_switch_tcm, sizeof(s_ram_switch_tcm));
        s_ram_tcm[0] |= addr & 0xFFFFU;
        s_ram_tcm[1] |= addr >> 16;
        if (probe_claim_words(&prog) == RT_EOK)
        {
            p = ram_period(&g_probe_core, 0);
            if (p == RAM_NO_READING)
            {
                rt_kprintf("B3 round of SET, JMP_X in the TCM and JMP_TCM2 in RAM0: no reading\n");
            }
            else
            {
                rt_kprintf("B3 round of SET, JMP_X in the TCM and JMP_TCM2 in RAM0: period %dm\n", (int)p);
            }
            probe_release();
        }
    }
}

/**
 * @brief  B1, B2: period of a RAM loop on core 1 while core 2 does something else in RAM.
 * @param  label Probe
 * @param  other Program of core 2 in s_ram_code, NULL to leave core 2 unclaimed
 * @param  words Words of @p other
 */
static void ram_pair(const char *label, const uint32_t *other, uint32_t words)
{
    uint32_t tcm1[4];
    uint32_t addr1 = (uint32_t)&s_ram_code1[0];
    int32_t p;

    memcpy(tcm1, s_ram_entry, sizeof(tcm1));
    tcm1[0] |= addr1 & 0xFFFFU;
    tcm1[1] |= addr1 >> 16;
    ram_put(s_ram_code1, s_ram_loop, 2U);
    if (ram_side_claim(&s_ram_side[0], 1U, tcm1, 4U, &s_ram_loop_cfg[0]) != RT_EOK)
    {
        rt_kprintf("%s: no reading\n", label);
        return;
    }
    if (other != NULL)
    {
        ram_put(s_ram_code, other, words);
        if (ram_claim(s_ram_entry, 4U, (uint32_t)&s_ram_code[0], &s_ram_loop_cfg[0], &s_ram_io) != RT_EOK)
        {
            rt_kprintf("%s: no reading\n", label);
            (void)HAL_PTM_CoreDeInit(&s_ram_side[0]);
            return;
        }
        (void)HAL_PTM_CoreStart(&g_probe_core);
    }
    p = ram_period(&s_ram_side[0], 0);
    if (other != NULL)
    {
        (void)HAL_PTM_CoreStop(&g_probe_core);
        probe_release();
    }
    (void)HAL_PTM_CoreDeInit(&s_ram_side[0]);
    if (p == RAM_NO_READING)
    {
        rt_kprintf("%s: no reading\n", label);
    }
    else
    {
        rt_kprintf("%s: period %dm\n", label, (int)p);
    }
}

/* ---- B7, B8, B10, B12 ------------------------------------------------------------ */

/** @brief B7: an address that is not a multiple of 4, and zero words. */
static void ram_b7(void)
{
    PTM_CoreStatusTypeDef status;
    uint32_t addr = (uint32_t)&s_ram_code[0];
    uint32_t how;

    ram_put(s_ram_code, s_ram_guard, 2U);
    if (ram_run(addr + 2U, &s_ram_cfg[0], &s_ram_io, &how) == RT_EOK)
    {
        (void)HAL_PTM_CoreGetStatus(&g_probe_core, &status);
        rt_kprintf("B7 JMP_X to the address of RAM word 0 + 2: %s, A = 0x%04x, error %u\n", s_ram_how[how],
                   (unsigned)ram_reg(PTM_REG_A), (unsigned)status.error);
        probe_release();
    }

    memset(s_ram_code, 0, 8U * sizeof(uint32_t));
    ram_put(&s_ram_code[8], s_ram_guard, 2U);
    if (ram_run(addr, &s_ram_cfg[0], &s_ram_io, &how) == RT_EOK)
    {
        (void)HAL_PTM_CoreGetStatus(&g_probe_core, &status);
        rt_kprintf("B7 eight zero words, then SET A = 0x5a and the return: %s, A = 0x%04x, error %u\n",
                   s_ram_how[how], (unsigned)ram_reg(PTM_REG_A), (unsigned)status.error);
        probe_release();
    }
}

/** @brief B7: JMP_X to an address with no memory, by single steps. */
static void ram_b7_hole(void)
{
    PTM_CoreStatusTypeDef status;
    uint32_t pc[2];
    uint32_t i;

    if (ram_claim(s_ram_entry, 4U, RAM_HOLE_ADDR, &s_ram_cfg[0], &s_ram_io) != RT_EOK)
    {
        rt_kprintf("B7: no reading\n");
        return;
    }
    for (i = 0U; i < 3U; i++)
    {
        (void)HAL_PTM_CoreStep(&g_probe_core);
        HAL_Delay_us(2U);
    }
    pc[0] = ram_reg(PTM_REG_PC);
    (void)HAL_PTM_CoreStep(&g_probe_core);
    HAL_Delay_us(2U);
    pc[1] = ram_reg(PTM_REG_PC);
    (void)HAL_PTM_CoreGetStatus(&g_probe_core, &status);
    rt_kprintf("B7 JMP_X to 0x%08x, no memory: PC after it 0x%08x, after a step 0x%08x, error %u\n",
               (unsigned)RAM_HOLE_ADDR, (unsigned)pc[0], (unsigned)pc[1], (unsigned)status.error);
    (void)HAL_PTM_CoreStop(&g_probe_core);
    probe_release();
}

/** @brief B8: a SET that pops the empty OFIFO in RAM. */
static void ram_b8(void)
{
    PTM_CoreStatusTypeDef status;
    uint32_t addr = (uint32_t)&s_ram_code[0];
    uint32_t how;

    ram_put(s_ram_code, s_ram_fifo, 2U);
    if (ram_claim(s_ram_entry, 4U, addr, &s_ram_cfg[0], &s_ram_fifo_io) != RT_EOK)
    {
        rt_kprintf("B8: no reading\n");
        return;
    }
    (void)HAL_PTM_CoreStart(&g_probe_core);
    HAL_Delay_us(RAM_SPIN_US);
    (void)HAL_PTM_CoreGetStatus(&g_probe_core, &status);
    (void)HAL_PTM_CorePushOFifo(&g_probe_core, 0x1234U);
    how = ram_finish(10U);
    rt_kprintf("B8 SET A = FIFO in RAM, OBLOCK, OFIFO empty: running %u at word 0 %+d; a word 0x1234: %s, A = 0x%04x\n",
               (unsigned)status.running, (int)(status.pc - addr), s_ram_how[how], (unsigned)ram_reg(PTM_REG_A));
    probe_release();
}

/**
 * @brief  B13: claim PROBE_CORE with a shift loop in the TCM, or in s_ram_code through @p entry.
 * @param  code  s_ram_shift_in or s_ram_shift_out
 * @param  io    ICRx / OCRx
 * @param  entry NULL for the TCM; s_ram_entry or s_ram_entry_y for RAM
 * @retval RT_EOK, or -RT_ERROR
 */
static rt_err_t ram_b13_claim(const uint32_t *code, const PTM_IoFifoInitTypeDef *io, const uint32_t *entry)
{
    probe_words_t prog = {code, 4U, &s_ram_loop_cfg[0], io};

    if (entry == NULL)
    {
        return probe_claim_words(&prog);
    }
    ram_put(s_ram_code, code, 4U);

    return ram_claim(entry, 4U, (uint32_t)&s_ram_code[0], &s_ram_loop_cfg[0], io);
}

/**
 * @brief  B13: the PC of PROBE_CORE as text: its TCM index, or bytes from word 0 of s_ram_code.
 * @param  buf   Text
 * @param  size  Bytes of @p buf
 * @param  entry NULL for the TCM, else RAM
 * @retval @p buf
 */
static const char *ram_b13_pc(char *buf, rt_size_t size, const uint32_t *entry)
{
    uint32_t pc = ram_reg(PTM_REG_PC);

    if (entry == NULL)
    {
        rt_snprintf(buf, size, "%u", (unsigned)pc);
    }
    else
    {
        rt_snprintf(buf, size, "word 0 %+d", (int)(pc - (uint32_t)&s_ram_code[0]));
    }

    return buf;
}

/**
 * @brief  B13: the stall of the loaded shift loop, and a stop and a start in it.
 *
 * Prints B and the PC 20 us after the start, then the state after a stop,
 * and B and the PC after a start again.  The core is left running.
 * @param  label Probe
 * @param  entry NULL for the TCM, else RAM
 */
static void ram_b13_stall(const char *label, const uint32_t *entry)
{
    char pc[3][24];
    uint32_t run[2];
    uint32_t b[2];

    (void)HAL_PTM_CoreStart(&g_probe_core);
    HAL_Delay_us(RAM_SPIN_US);
    run[0] = HAL_PTM_CoreIsRunning(&g_probe_core);
    b[0] = ram_reg(PTM_REG_B);
    (void)ram_b13_pc(pc[0], sizeof(pc[0]), entry);
    (void)HAL_PTM_CoreStop(&g_probe_core);
    HAL_Delay_us(2U);
    run[1] = HAL_PTM_CoreIsRunning(&g_probe_core);
    (void)ram_b13_pc(pc[1], sizeof(pc[1]), entry);
    (void)HAL_PTM_CoreStart(&g_probe_core);
    HAL_Delay_us(RAM_SPIN_US);
    b[1] = ram_reg(PTM_REG_B);
    (void)ram_b13_pc(pc[2], sizeof(pc[2]), entry);
    rt_kprintf("%s, 20 us after the start: B = %u, running %u, PC = %s\n", label, (unsigned)b[0], (unsigned)run[0],
               pc[0]);
    rt_kprintf("%s, stop: running %u, PC = %s; start: B = %u, PC = %s\n", label, (unsigned)run[1], pc[1],
               (unsigned)b[1], pc[2]);
}

/**
 * @brief  B13: a blocking input shift on the full IFIFO, in the TCM or in RAM.
 *
 * The input reads 0 on this board (P21), so the words do not tell one shift
 * from another; the counts do.  A shift is lost or done twice when B, the
 * shifts done, is not twice the words made, which the CPU reads back.
 * @param  label Probe, and where the loop runs
 * @param  entry NULL for the TCM, s_ram_entry for RAM
 */
static void ram_b13_in(const char *label, const uint32_t *entry)
{
    uint32_t data;
    uint32_t b[2];
    uint32_t flags;
    uint32_t n;

    if (ram_b13_claim(s_ram_shift_in, &s_ram_in_io, entry) != RT_EOK)
    {
        rt_kprintf("%s: no reading\n", label);
        return;
    }
    ram_b13_stall(label, entry);

    (void)HAL_PTM_CorePopIFifo(&g_probe_core, &data);
    HAL_Delay_us(RAM_SPIN_US);
    b[0] = ram_reg(PTM_REG_B);
    (void)HAL_PTM_CorePopIFifo(&g_probe_core, &data);
    HAL_Delay_us(RAM_SPIN_US);
    b[1] = ram_reg(PTM_REG_B);
    (void)HAL_PTM_CoreStop(&g_probe_core);
    flags = HAL_PTM_CoreGetFifoStatus(&g_probe_core);
    /* The 1 us lets a word held back by the full IFIFO move in after a read. */
    for (n = 0U; (n < RAM_DRAIN_MOST) && ((HAL_PTM_CoreGetFifoStatus(&g_probe_core) & PTM_FIFO_FLAG_IFIFO_EMPTY) == 0U);
            n++)
    {
        (void)HAL_PTM_CorePopIFifo(&g_probe_core, &data);
        HAL_Delay_us(1U);
    }
    rt_kprintf("%s, a read, another read: B = %u %u; stop, read until empty: %u words, IOF %u\n", label,
               (unsigned)b[0], (unsigned)b[1], (unsigned)n, ((flags & PTM_FIFO_FLAG_IFIFO_OVF) != 0U) ? 1U : 0U);
    probe_release();
}

/**
 * @brief  B13: a blocking output shift on the empty OFIFO, in the TCM or in RAM.
 *
 * The CPU writes the words of s_ram_out_words one at a time; after each, B,
 * the shifts done, and DO, whose CH8..15 hold the byte shifted out last.
 * @param  label Probe, and where the loop runs
 * @param  entry NULL for the TCM, s_ram_entry_y for RAM
 */
static void ram_b13_out(const char *label, const uint32_t *entry)
{
    PTM_HandleTypeDef *hptm = HAL_PTM_GetHandle();
    uint32_t b[3];
    uint16_t dout[3];
    uint32_t i;

    if (ram_b13_claim(s_ram_shift_out, &s_ram_out_io, entry) != RT_EOK)
    {
        rt_kprintf("%s: no reading\n", label);
        return;
    }
    probe_clear_outputs(RAM_SHIFT_CHANNELS);
    ram_b13_stall(label, entry);

    for (i = 0U; i < 3U; i++)
    {
        (void)HAL_PTM_CorePushOFifo(&g_probe_core, s_ram_out_words[i]);
        HAL_Delay_us(RAM_SPIN_US);
        b[i] = ram_reg(PTM_REG_B);
        dout[i] = HAL_PTM_GetOutput(hptm);
    }
    (void)HAL_PTM_CoreStop(&g_probe_core);
    rt_kprintf("%s, a word each: B = %u %u %u, DO = 0x%04x 0x%04x 0x%04x, X = 0x%08x\n", label, (unsigned)b[0],
               (unsigned)b[1], (unsigned)b[2], (unsigned)dout[0], (unsigned)dout[1], (unsigned)dout[2],
               (unsigned)ram_reg(PTM_REG_X));
    probe_clear_outputs(RAM_SHIFT_CHANNELS);
    probe_release();
}

/** @brief B13: the blocking shifts of both paths, in the TCM and in RAM. */
static void ram_b13(void)
{
    ram_b13_in("B13 IBLOCK, PULL8 loop in the TCM", NULL);
    ram_b13_in("B13 IBLOCK, PULL8 loop in RAM0", s_ram_entry);
    ram_b13_out("B13 OBLOCK, PUSH8 loop in the TCM", NULL);
    ram_b13_out("B13 OBLOCK, PUSH8 loop in RAM0", s_ram_entry_y);
}

/**
 * @brief  B10: one trial of a start after @p action on a core in a RAM loop.
 *
 * The NOPs before the action differ from trial to trial: 1 us is 240 hclk,
 * 15 whole rounds of 16 hclk, so delays in microseconds alone would make every
 * trial act at the same point of the round.
 * @param  action 0 Stop; 1 Stop and CoreReset; 2 CoreReset while it runs
 * @param  phase  NOPs added to the run before the action
 * @param  at     PC read just before the action, in bytes from RAM word 0
 * @retval 1 when the core did not count after the start, 0 when it did, -1 without a reading
 */
static int ram_b10_trial(uint32_t action, uint32_t phase, int32_t *at)
{
    uint32_t addr = (uint32_t)&s_ram_code[0];
    uint32_t y0;
    uint32_t y1;
    uint32_t n;

    if (ram_claim(s_ram_entry, 4U, addr, &s_ram_loop_cfg[0], &s_ram_io) != RT_EOK)
    {
        return -1;
    }
    (void)HAL_PTM_CoreStart(&g_probe_core);
    HAL_Delay_us(RAM_SPIN_US);
    for (n = 0U; n < phase; n++)
    {
        __NOP();
    }
    *at = (int32_t)(ram_reg(PTM_REG_PC) - addr);
    if (action != 2U)
    {
        (void)HAL_PTM_CoreStop(&g_probe_core);
    }
    if (action != 0U)
    {
        (void)HAL_PTM_CoreReset(&g_probe_core);
    }
    y0 = ram_reg(PTM_REG_Y);
    (void)HAL_PTM_CoreStart(&g_probe_core);
    HAL_Delay_us(RAM_SPIN_US);
    (void)HAL_PTM_CoreStop(&g_probe_core);
    y1 = ram_reg(PTM_REG_Y);
    /* The last release resets the module, which the next trial starts from. */
    probe_release();

    return (y1 == y0) ? 1 : 0;
}

/** @brief B10: Stop, Start and CoreReset of a core that runs a RAM loop. */
static void ram_b10(void)
{
    static const char *const name[] = {"stop and start", "stop, CoreReset and start",
                                       "CoreReset while running and start"};
    uint32_t addr = (uint32_t)&s_ram_code[0];
    uint32_t y1;
    uint32_t pc1;
    uint32_t pc1b;
    uint32_t y2;
    uint32_t action;
    uint32_t trial;
    uint32_t stuck;

    ram_put(s_ram_code, s_ram_loop, 2U);
    if (ram_claim(s_ram_entry, 4U, addr, &s_ram_loop_cfg[0], &s_ram_io) != RT_EOK)
    {
        rt_kprintf("B10: no reading\n");
        return;
    }
    (void)HAL_PTM_CoreStart(&g_probe_core);
    HAL_Delay_us(RAM_SPIN_US);
    (void)HAL_PTM_CoreStop(&g_probe_core);
    y1 = ram_reg(PTM_REG_Y);
    pc1 = ram_reg(PTM_REG_PC);
    HAL_Delay_us(RAM_SPIN_US);
    pc1b = ram_reg(PTM_REG_PC);
    (void)HAL_PTM_CoreStart(&g_probe_core);
    HAL_Delay_us(RAM_SPIN_US);
    (void)HAL_PTM_CoreStop(&g_probe_core);
    y2 = ram_reg(PTM_REG_Y);
    rt_kprintf("B10 stop in a RAM loop: PC = word 0 %+d, the same while stopped %u; start again: Y counts on %u\n",
               (int)(pc1 - addr), (unsigned)(pc1b == pc1), (unsigned)(y2 > y1));

    (void)HAL_PTM_CoreStart(&g_probe_core);
    HAL_Delay_us(RAM_SPIN_US);
    (void)HAL_PTM_CoreReset(&g_probe_core);
    rt_kprintf("B10 CoreReset in a RAM loop: running %u, PC = %u, X = %u, Y = %u\n",
               (unsigned)HAL_PTM_CoreIsRunning(&g_probe_core), (unsigned)ram_reg(PTM_REG_PC),
               (unsigned)ram_reg(PTM_REG_X), (unsigned)ram_reg(PTM_REG_Y));
    (void)HAL_PTM_CoreStop(&g_probe_core);
    probe_release();

    for (action = 0U; action < 3U; action++)
    {
        uint32_t trials = (action == 2U) ? RAM_B10_RESET_TRIALS : RAM_B10_TRIALS;
        uint32_t word[3] = {0U, 0U, 0U};

        stuck = 0U;
        for (trial = 0U; trial < trials; trial++)
        {
            int32_t at;
            int r = ram_b10_trial(action, trial % 32U, &at);

            if (r < 0)
            {
                break;
            }
            stuck += (uint32_t)r;
            word[(at == 0) ? 0 : ((at == 4) ? 1 : 2)]++;
        }
        rt_kprintf("B10 %s, %u trials from a module reset: no count after the start in %u\n", name[action],
                   (unsigned)trial, (unsigned)stuck);
        rt_kprintf("    [PC just before the action: word 0 +0 in %u, +4 in %u, elsewhere in %u]\n",
                   (unsigned)word[0], (unsigned)word[1], (unsigned)word[2]);
    }
}

/**
 * @brief  B15: the generated load of reload.ptm called again while the instance runs from RAM, then a start.
 *
 * Nothing stops the core between two loads but the load itself.  A load fails
 * when it does not return HAL_OK, HAL_BUSY from HAL_PTM_CoreLoadCode() right
 * after its stop included.  A start counts nothing when `rounds`, which only
 * a word in RAM adds to, does not move.  The NOPs put each load at another
 * point of the round; the PC read before it tells how many came in RAM.
 */
static void ram_b15(void)
{
    PTM_CoreStatusTypeDef status;
    uint32_t in_ram = 0U;
    uint32_t failed = 0U;
    uint32_t stuck = 0U;
    uint32_t r0;
    uint32_t i;
    uint32_t n;

    if (probe_claim(ptmp_reload_load) != RT_EOK)
    {
        rt_kprintf("B15: no reading\n");
        return;
    }
    (void)HAL_PTM_CoreStart(&g_probe_core);
    HAL_Delay_us(RAM_SPIN_US);
    for (i = 0U; i < RAM_B15_LOADS; i++)
    {
        for (n = 0U; n < (i % 32U); n++)
        {
            __NOP();
        }
        if ((HAL_PTM_CoreGetStatus(&g_probe_core, &status) == HAL_OK) && (status.pc >= HPSYS_RAM0_BASE))
        {
            in_ram++;
        }
        if (ptmp_reload_load(&g_probe_core) != HAL_OK)
        {
            failed++;
        }
        r0 = ram_reg(PTMP_RELOAD_REG_ROUNDS);
        (void)HAL_PTM_CoreStart(&g_probe_core);
        HAL_Delay_us(RAM_SPIN_US);
        if (ram_reg(PTMP_RELOAD_REG_ROUNDS) == r0)
        {
            stuck++;
        }
    }
    (void)HAL_PTM_CoreStop(&g_probe_core);
    probe_release();
    /* rt_kprintf() cuts a line at RT_CONSOLEBUF_SIZE (128): this one fits with every count at 3 digits. */
    rt_kprintf("B15 load of reload.ptm while it runs from RAM, then a start, %u times: PC in RAM %u, load failed %u, "
               "no count after it %u\n", (unsigned)RAM_B15_LOADS, (unsigned)in_ram, (unsigned)failed,
               (unsigned)stuck);
}

/** @brief B12: how far ahead the core fetches during a stall, in RAM and in the TCM, and the word after a jump. */
static void ram_b12(void)
{
    const probe_words_t tprog = {s_ram_pf_tcm, 5U, &s_ram_slot_cfg, &s_ram_fifo_io};
    uint32_t addr = (uint32_t)&s_ram_code[0];
    uint32_t end[16];
    uint32_t *tcm;
    uint32_t how;

    ram_put(s_ram_code, s_ram_pf, 5U);
    if (ram_claim(s_ram_entry, 4U, addr, &s_ram_cfg[0], &s_ram_fifo_io) == RT_EOK)
    {
        (void)HAL_PTM_CoreStart(&g_probe_core);
        HAL_Delay_us(RAM_SPIN_US);
        memcpy(&s_ram_code[1], s_ram_pf_new, sizeof(s_ram_pf_new));
        __DSB();
        (void)HAL_PTM_CorePushOFifo(&g_probe_core, 1U);
        how = ram_finish(10U);
        rt_kprintf("B12 RAM words 1..3 rewritten during a stall on word 0: %s, A = 0x%04x\n", s_ram_how[how],
                   (unsigned)ram_reg(PTM_REG_A));
        probe_release();
    }

    if (probe_claim_words(&tprog) == RT_EOK)
    {
        tcm = HAL_PTM_CoreGetTcmPtr(&g_probe_core);
        (void)HAL_PTM_CoreStart(&g_probe_core);
        HAL_Delay_us(RAM_SPIN_US);
        memcpy(&tcm[1], s_ram_pf_new, sizeof(s_ram_pf_new));
        __DSB();
        (void)HAL_PTM_CorePushOFifo(&g_probe_core, 1U);
        how = ram_finish(10U);
        rt_kprintf("B12 TCM words 1..3 rewritten during a stall on word 0: %s, A = 0x%04x\n", s_ram_how[how],
                   (unsigned)ram_reg(PTM_REG_A));
        probe_release();
    }

    ram_put(end, s_ram_tcm_end, 16U);
    if (ram_side_claim(&s_ram_side[1], 3U, end, 16U, &s_ram_loop_cfg[0]) == RT_EOK)
    {
        PTM_CoreStatusTypeDef status;

        if (ram_run(RAM_TCM_BUS + 4U * (PTM_TCM_WORDS - 2U), &s_ram_cfg[0], &s_ram_io, &how) == RT_EOK)
        {
            (void)HAL_PTM_CoreGetStatus(&g_probe_core, &status);
            rt_kprintf("B12 the last two TCM words through their bus address, SET A = 0x5a and the return: %s, "
                       "A = 0x%04x, error %u\n", s_ram_how[how], (unsigned)ram_reg(PTM_REG_A),
                       (unsigned)status.error);
            probe_release();
        }
        (void)HAL_PTM_CoreDeInit(&s_ram_side[1]);
    }

    ram_put(s_ram_code, s_ram_slot, 4U);
    if (ram_claim(s_ram_entry_slot, 5U, addr, &s_ram_slot_cfg, &s_ram_io) == RT_EOK)
    {
        (void)HAL_PTM_CoreStart(&g_probe_core);
        how = ram_finish(10U);
        rt_kprintf("B12 B |= 0x77 after JMP_X in the TCM, B |= 0x100 after JMP_TCMn in RAM: %s, A = 0x%04x, "
                   "B = 0x%04x\n", s_ram_how[how], (unsigned)ram_reg(PTM_REG_A), (unsigned)ram_reg(PTM_REG_B));
        probe_release();
    }
}

/* ---- B9, B11: regions ------------------------------------------------------------ */

/**
 * @brief  Name of the region an address is in.
 * @param  addr Address
 * @retval Name
 */
static const char *ram_region(uint32_t addr)
{
    if ((addr >= HPSYS_RAM0_BASE) && (addr < HPSYS_RAM1_BASE))
    {
        return "RAM0";
    }
    if ((addr >= HPSYS_RAM1_BASE) && (addr < HPSYS_RAM2_BASE))
    {
        return "RAM1";
    }
    if ((addr >= HPSYS_RAM2_BASE) && (addr < (HPSYS_RAM2_BASE + HPSYS_RAM2_SIZE)))
    {
        return "RAM2";
    }
    if ((addr >= PSRAM_BASE) && (addr < (PSRAM_BASE + 0x01000000U)))
    {
        return "PSRAM";
    }
    if ((addr >= 0x12000000U) && (addr < 0x13000000U))
    {
        return "flash";
    }

    return "elsewhere";
}

/** @brief B9, B11: where the buffers are, and a run and a loop from each region. */
static void ram_regions(void)
{
    uint8_t *heap;
    uint32_t a;
    const uint32_t *flash;

    rt_kprintf("B9 a static uint32_t array is in %s, a static const one in %s\n",
               ram_region((uint32_t)&s_ram_code[0]), ram_region((uint32_t)&s_ram_loop[0]));

    ram_put(s_ram_code, s_ram_basic, 3U);
    ram_print_basic("B9 fetch from RAM0", (uint32_t)&s_ram_code[0]);

    heap = (uint8_t *)rt_malloc(RAM_HEAP_BYTES);
    if (heap == RT_NULL)
    {
        rt_kprintf("B9 RAM1 and RAM2: no reading, no heap block\n");
    }
    else if (((uint32_t)heap > RAM_RAM1_ADDR) || (((uint32_t)heap + RAM_HEAP_BYTES) < (RAM_RAM2_ADDR + 0x100U)))
    {
        rt_kprintf("B9 RAM1 and RAM2: no reading, the heap block is at 0x%08x\n", (unsigned)(uint32_t)heap);
        rt_free(heap);
    }
    else
    {
        a = RAM_RAM1_ADDR;
        ram_put((uint32_t *)a, s_ram_basic, 3U);
        ram_print_basic("B9 fetch from RAM1", a);
        ram_put((uint32_t *)a, s_ram_loop, 2U);
        (void)ram_loop("B9 RAM1 loop SET; JMP_X", a, &s_ram_loop_cfg[0], 0);
        ram_dma_loop("B14 RAM1 loop SET; JMP_X while a DMA channel copies in RAM1", "B14 DMA in RAM1, loop in RAM1", a,
                     (uint32_t *)RAM_DMA_RAM1_SRC, (uint32_t *)RAM_DMA_RAM1_DST, "RAM1");
        ram_dma_loop("B14 RAM1 loop SET; JMP_X while a DMA channel copies in RAM0", "B14 DMA in RAM0, loop in RAM1", a,
                     s_ram_dma_src0, s_ram_dma_dst0, "RAM0");
        a = RAM_RAM2_ADDR;
        ram_put((uint32_t *)a, s_ram_basic, 3U);
        ram_print_basic("B9 fetch from RAM2", a);
        ram_put((uint32_t *)a, s_ram_loop, 2U);
        (void)ram_loop("B9 RAM2 loop SET; JMP_X", a, &s_ram_loop_cfg[0], 0);
        rt_free(heap);
    }

    a = (uint32_t)&s_ram_psram[0];
    ram_put(s_ram_psram, s_ram_basic, 3U);
    (void)mpu_dcache_clean(s_ram_psram, sizeof(s_ram_psram));
    if (a >= PSRAM_BASE)
    {
        ram_print_basic("B9 fetch from PSRAM after a clean of the D-cache", a);
    }
    else
    {
        rt_kprintf("B9 fetch from PSRAM: no reading, the buffer is in %s\n", ram_region(a));
    }

    flash = (s_ram_local == 0) ? s_ram_flash_global : s_ram_flash_local;
    ram_print_basic("B11 fetch from flash (XIP)", (uint32_t)flash);

    /* The TCM through its bus address: words 8 and 9 of the own window. */
    {
        probe_words_t prog = {s_ram_tcm, 10U, &s_ram_cfg[0], &s_ram_io};
        PTM_CoreStatusTypeDef status;
        uint32_t how;

        a = RAM_TCM_BUS + 4U * (PROBE_CORE * PTM_TCM_WORDS_PER_CORE + 8U);
        memcpy(s_ram_tcm, s_ram_entry, sizeof(s_ram_entry));
        s_ram_tcm[0] |= a & 0xFFFFU;
        s_ram_tcm[1] |= a >> 16;
        s_ram_tcm[4] = s_ram_ret[0];
        s_ram_tcm[5] = s_ram_ret[0];
        s_ram_tcm[6] = s_ram_ret[0];
        s_ram_tcm[7] = s_ram_ret[0];
        ram_put(&s_ram_tcm[8], s_ram_flash_local, 2U);
        ram_put(&s_ram_tcm[4], &s_ram_tcm[4], 4U);
        if (probe_claim_words(&prog) == RT_EOK)
        {
            (void)HAL_PTM_CoreStart(&g_probe_core);
            how = ram_finish(10U);
            (void)HAL_PTM_CoreGetStatus(&g_probe_core, &status);
            rt_kprintf("B9 fetch from the own TCM through its bus address: %s, A = 0x%04x, error %u\n",
                       s_ram_how[how], (unsigned)ram_reg(PTM_REG_A), (unsigned)status.error);
            probe_release();
        }
    }
}

void probe_ram(void)
{
    rt_kprintf("\n[6] fetch from a bus address\n");

    ram_b4();
    ram_b5_tcm();
    if (s_ram_local < 0)
    {
        rt_kprintf("B: no reading, the TCM index of JMP_TCMn is not known\n");
        return;
    }
    ram_b5_ram();
    ram_b6();
    ram_timing();
    ram_pair("B2 core 1 RAM loop SET; JMP_X, core 2 not running", RT_NULL, 0U);
    ram_pair("B2 core 1 RAM loop SET; JMP_X, core 2 in a long WAIT in RAM", s_ram_wait_long, 2U);
    ram_pair("B2 core 1 RAM loop SET; JMP_X, core 2 in a RAM loop", s_ram_loop, 2U);
    ram_b7();
    ram_b8();
    ram_b13();
    ram_b12();
    ram_regions();
    ram_b7_hole();
    ram_b15();
    ram_b10();
}
