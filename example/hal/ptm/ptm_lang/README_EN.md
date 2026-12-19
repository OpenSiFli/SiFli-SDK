# PTM Language Example

Source code path: example/hal/ptm/ptm_lang

## Overview

The HCPU runs four [PTM language](/hal/ptm_lang.md) programs on the Parallel Task Machine (PTM). `src/SConscript` calls `env.PtmProgram()` for each one. `src/main.c` uses the generated load functions and reads back the results through the HAL.

## Usage

Follow [Getting Started](/quickstart/get-started.md) to install the SDK. From the SDK root, run `source ./export.sh` on Linux or macOS, or `. .\export.ps1` in Windows PowerShell.

## Supported Boards

The example runs on the SF32LB57x HCPU.

- `sf32lb57-lcd_n16r16_dpi` (verified on hardware)
- `sf32lb57-lcd_n16r16_qspi`, `sf32lb57-lcd_n16r8_dpi` (build verified only)

### Hardware Required

Connect the board to a USB serial port. The programs use PTM registers and on-chip HPSYS RAM. No external wiring is needed. Keep the DPI ramless display driver disabled while using the PTM HAL.

### Configure the Project

The defaults are sufficient. To inspect them, run `sdk.py menuconfig --board=sf32lb57-lcd_n16r16_dpi` in `example/hal/ptm/ptm_lang/project`.

### Build and Flash

From the SDK root, build and flash the example. Replace `COM5` with your serial port.

```bash
cd example/hal/ptm/ptm_lang/project
scons --board=sf32lb57-lcd_n16r16_dpi -j8
sdk.py flash -d build_sf32lb57-lcd_n16r16_dpi_hcpu -p COM5
```

Windows users can also run `build_sf32lb57-lcd_n16r16_dpi_hcpu\uart_download.bat` and select a port.

Look in `build_sf32lb57-lcd_n16r16_dpi_hcpu/src/ptmc/` for each program's `.ptm.c`, `.ptm.h` and instruction listing (`.ptm.lst`). After editing a `.ptm` file, run a normal build before generating an IDE project.

## Example Output

Open the serial console and reset the board. The RAM bank and measured cycles can vary. Check that the line says `at least` and that the four results below match.

```text
PTM example: programs written in the PTM language

[1] count.ptm: a counting loop on any core
    completed: total = 130

[2] pace.ptm: a count down at a fixed pace on core 1
    completed: left = 0, rounds = 5

[3] steps.ptm: wide constants, a comparison and repeat on any core
    completed: value = 899780, hits = 6

[4] checksum.ptm: a checksum again every round, from RAM on any core
    from RAM0, a round takes 244 cycles: at least the 130 of the listing
    stopped: sum = 0x2000

done
```

## Example Breakdown

| Source | What to check |
| --- | --- |
| `src/count.ptm` | `total` starts at 100. The loop calls `bump` ten times, adding 3 each time. |
| `src/pace.ptm` | Core 1 counts down from 5. Each round takes 6 cycles, including the jump after `static_assert`. |
| `src/steps.ptm` | `repeat` adds `0x12345` to an initial 5000 twelve times. Six results exceed `0x80000`. |
| `src/checksum.ptm` | Each round adds eight words and stores the low 16 bits. The listing shows 4 words in TCM, 21 in RAM and at least 130 cycles per round. |

The first three programs finish on their own. `HAL_PTM_CoreWaitDone()` waits for completion. The checksum runs continuously from RAM. Call `HAL_PTM_CoreStop()` before `HAL_PTM_CoreDeInit()` to avoid disrupting RAM instruction fetches across the PTM.

To check a source file or inspect its instructions without building the firmware, run these commands from `example/hal/ptm/ptm_lang`.

```bash
sdk.py ptm check src/pace.ptm
sdk.py ptm build src/count.ptm -o out
```

For automated board verification of the example, run the following command from the SDK root with a configured test runner.

```bash
sdk.py test run -T example/hal/ptm/ptm_lang -p sf32lb57-lcd_n16r16_dpi -t ptm_lang.boot
```

### Hardware Probes (`probe/`)

The sibling `probe/` project contains hardware probes that measure SF32LB57x PTM instruction timing, ALU/half-register behavior, FIFO thresholds, and RAM instruction fetches used to validate `ptmc`'s machine model. Build it manually with:

```bash
cd example/hal/ptm/ptm_lang/probe/project
scons --board=sf32lb57-lcd_n16r16_dpi -j8
```

Its console readings are asserted by `sdk.py test run -T example/hal/ptm/ptm_lang -p sf32lb57-lcd_n16r16_dpi -t ptm_lang.probe`.

## Troubleshooting

| Serial output | What to check |
| --- | --- |
| `CoreInit failed` | Free core 1 for `pace.ptm` or remove `on core 1`. |
| `load failed` | Check for a running core, overlapping TCM windows or a buffer outside HPSYS RAM. |
| `the task did not complete` | Check for a core error or a loop that fails to exit within 1000 ms. |
| `total = 30` | Set the initial value with `HAL_PTM_CoreSetReg()` after loading and before starting. |
| `fewer than` | Compare `CHECKSUM_ROUND_CYCLES` in `main.c` with the lower bound in `checksum.ptm.lst`. |
| `no round` | Check the table address and core status. Reset the chip if you reset a running RAM program without stopping it. |

## Reference

- [PTM Language](/hal/ptm_lang.md)
- [PTM HAL](/hal/ptm.md)
- UM5701, chapter 18 (PTM)
