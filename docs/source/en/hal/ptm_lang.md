# PTM Language

Use `ptmc` to compile `.ptm` programs for the [Parallel Task Machine (PTM)](ptm.md). You can control pins, transfer FIFO data, access memory and check cycle counts. The compiler assigns registers, calculates jumps and generates a C load function with the core and FIFO configuration. To write individual instructions, use the [PTM assembler](ptm_asm.md).

```{note}
The PTM language is experimental. Generated code requires the SF32LB57x HCPU and `HAL_PTM_MODULE_ENABLED`. Keep the DPI ramless display driver disabled. Initializing the PTM HAL can reset the display driver's PTM program.
```

## Capture eight input pins

Save this program as `cam.ptm`. It waits for `vsync` to fall, then samples `CH0` through `CH7` while `vsync` is low and `hsync` is high. The CPU can read the frame count through `frames`.

```text
proc dvp8(d: In<8>, pclk: In<1>, hsync: In<1>, vsync: In<1>,
          rx: ShiftIn<dir = Right, push_every = 32, block = false>)
{
    pub let frames: u32
    loop {
        rx.clear()
        fall(vsync)
        loop {
            let t = rise(pclk)
            if vsync == 1 { break }
            if hsync == 0 { continue }
            static_assert(now - t == 3cyc)
            rx.sample(d)
        }
        frames += 1
    }
}

instance cam = dvp8(d = CH[0..8], pclk = CH8, hsync = CH9, vsync = CH10) on core 1
```

The built-in `rise(pclk)` waits for a low level followed by a high level. `t` records when the core observes the high level. `static_assert` checks that sampling starts exactly three core cycles later. Four 8-bit samples fill one IFIFO word.

## Check and compile

From the SDK root, run `source ./export.sh` or `. .\export.ps1` in Windows PowerShell. In the directory of the source file, run these commands.

```bash
sdk.py ptm check cam.ptm
sdk.py ptm build cam.ptm -o out
```

`check` reports diagnostics without writing files. `build` writes the files below to `-o` / `--out-dir` or the current directory. Add `--dynamic` to either command to cross-check the compiler's source and instruction interpreters on generated scenarios. For `sdk.py ptm asm` and `sdk.py ptm dis`, see the [assembler guide](ptm_asm.md).

| File | Contents |
| --- | --- |
| `cam.ptm.c` | Instruction words, `CCR` / `ICR` / `OCR` configuration, `ptmp_cam_load()` and a RAM buffer if required |
| `cam.ptm.h` | Load function declaration and constants for the core, registers and FIFO sample layout |
| `cam.ptm.lst` | Placement, register assignments, configuration, instruction words, disassembly, source lines and cycle counts |

### Compile during the SDK build

In an application `SConscript` with a `variant_dir` inside the build directory, call `env.PtmProgram()` once per source file.

```python
from building import *

env = GetCurrentEnv()
src = Glob('*.c') + env.PtmProgram('cam.ptm')
group = DefineGroup('Applications', src, depend=[''])
Return('group')
```

The method returns a list containing the generated C source node. It writes all three files under `ptmc/` in the variant directory and adds that directory to the include path. Run a normal build before generating an IDE project and after changing a `.ptm` file. See `example/hal/ptm/ptm_lang` for four programs that need no external wiring.

### Load and start from C

Configure the board's pin multiplexing first. Use a static core handle because the HAL retains its address. Set the initial values of exported variables **after loading and before starting**. The load function resets the core and clears the registers.

```c
#include "cam.ptm.h"

static PTM_CoreHandleTypeDef cam_core;

HAL_StatusTypeDef cam_start(void)
{
    HAL_StatusTypeDef status;

    cam_core.core = PTMP_CAM_CORE;
    status = HAL_PTM_CoreInit(&cam_core);
    if (status != HAL_OK)
    {
        return status;
    }
    status = ptmp_cam_load(&cam_core);
    if (status == HAL_OK)
    {
        status = HAL_PTM_CoreSetReg(&cam_core, PTMP_CAM_REG_FRAMES, 0U);
    }
    if (status == HAL_OK)
    {
        status = HAL_PTM_CoreStart(&cam_core);
    }
    if (status != HAL_OK)
    {
        (void)HAL_PTM_CoreDeInit(&cam_core);
    }
    return status;
}

uint32_t cam_frames(void)
{
    return HAL_PTM_CoreGetReg(&cam_core, PTMP_CAM_REG_FRAMES);
}
```

- Drain the IFIFO with DMA or `HAL_PTM_CorePopIFifo()`. Check `HAL_PTM_CoreGetFifoStatus()` before CPU transfers. Never read an empty IFIFO or write a full OFIFO.
- `cam` runs continuously. Stop it with `HAL_PTM_CoreStop()` and release it with `HAL_PTM_CoreDeInit()`. For a finite program, use `HAL_PTM_CoreWaitDone()` in polling mode.
- The loader returns `HAL_OK` on success or the status of the first failed HAL call. A null handle, wrong core or overlapping TCM allocation gives `HAL_ERROR`. Loading TCM code on a running core gives `HAL_BUSY`. The RAM loader stops the core first.

Use a C identifier for the instance name. The source file name determines the generated file names. The instance name determines the function `ptmp_<instance>_load` and macro prefix `PTMP_<INSTANCE>_`.

| Macro suffix | Use |
| --- | --- |
| `CORE`, `TCM_WORDS`, `RAM_WORDS` | Core number and instruction counts. `RAM_WORDS` appears only for RAM programs. |
| `REG_<NAME>` | Register for a `pub let` variable. Read the header comment before reading it mid-update. |
| `OUT_CHANNELS` | Mask of driven channels, bit `n` for `CHn`. The first output enables its channel. Use `HAL_PTM_SetOutputEnable()` to enable it earlier. |
| `<RX>_WINDOW_SAMPLES`, `<RX>_WINDOW_MASK` | Sample count and valid bits in a complete FIFO word. `<RX>` is the input shift channel name in uppercase. |
| `<RX>_SAMPLE_BITS`, `<RX>_SAMPLE_SHIFT(i)` | Width and lowest bit of sample `i`, oldest first. For `cam`, use `(uint8_t)(word >> PTMP_CAM_RX_SAMPLE_SHIFT(i))` for `i` from 0 to 3. |

## Language reference

### Files and bindings

Use UTF-8, optionally with a BOM. File names must match `[A-Za-z0-9_][A-Za-z0-9_.-]*\.ptm`. Separate statements with a newline or `;`. Use `//` for comments and decimal, `0x` or `0b` for numbers. Underscores can separate digits. Write time in core cycles, such as `3cyc`.

A file can contain constants (`const`), functions (`fn`) and procedures (`proc`), with exactly one `instance`. Brackets below indicate optional clauses.

```text
proc NAME(PARAM: TYPE, ...) [psc N] [in tcm | in ram] { STATEMENTS }
instance NAME = PROC(PARAM = BINDING, ...) [on core N]
```

- `psc N` sets the core frequency to `hclk / (N + 1)`. The range is 0 to 255 and the default is 0. `on core N` selects core 0 through 3. Omit it for `PTM_CORE_ANY`.
- Bind `In<n>` and `Out<n>` to `n` consecutive channels, 1 to 16 pins. `CH8` names one pin and `CH[0..8]` names `CH0` through `CH7`. Bind `Event` to `EVT0..EVT15`. Each event and each channel in a given direction can appear only once.
- `ShiftIn` and `ShiftOut` take their pins from `sample` and `emit`. Omit them from the bindings. Shifted groups in the same direction must start at the same channel. The listing uses `INn` and `OUTn` for `CH[(n + IBASE) % 16]` and `CH[(n + OBASE) % 16]` respectively.

### Variables and calculations

| Declaration | Register |
| --- | --- |
| `let n: u16 = 0` | `A` or `B` |
| `let v: u32` | `X` or `Y` |
| `let lo: u16 in XL` | `in` fixes the register. Only explicit `u16` bindings can use `XL`, `XH`, `YL` or `YH`. |
| `pub let frames: u32` | Exports a register to the CPU. Declare it at the top level of a `proc`. Only `X`, `Y`, `A` or `B` are allowed. |

- Use distinct names for parameters, variables and instants in a procedure. Write local variables on every path before reading them. A `pub let` or shift channel reserves its register throughout the procedure.
- When one variable is read for the last time and another is first written in the same instruction, they can share a register only if their widths match. `Y` overlaps both `YL` and `YH`. Widening a value from `YL` to `u32` needs `X` at that point.
- Copy or add two variables (`v = w`, `v += w`, `v = a + b`). With a constant, use `+ - & | ^ << >>` or the corresponding compound assignment. Shifts take 0 to 31 bits. At runtime, `*`, `/` and `%` require a constant 2<sup>n</sup> (`n` from 0 to 31). That constant can appear on either side of `*` but only on the right of `/` or `%`. Store intermediate results in a variable for more complex expressions.
- Built-in single-instruction `SET` operations without an operator use call syntax `dst = op(src)` or `dst = op(src, k)`: `nop` copies `src`, `accum` adds `src` into `dst`, and `rev32` / `rev16` / `rev8` reverse bits within each 32-, 16- or 8-bit group (none reads the optional 16-bit immediate `k`).
- Each step of a calculation uses the destination width. A `u16` widens with zeros. To retain the high bits of `w + 1`, compute in a `u32` before shifting right by 16. A wide assignment such as `v = 0x12345678` uses two instructions. The CPU can see a partial update of an exported variable.

### Control flow and waits

| Statement | Meaning |
| --- | --- |
| `if c { ... } else if d { ... } else { ... }` | Branch on a condition. The `else` arms are optional. |
| `loop { ... }`, `loop { ... } while c` | Loop forever or test `c` after each round. `break` exits the innermost loop. `continue` advances to the next round, testing `c` if present. |
| `repeat n { ... }` | `n` is a constant from 0 through 2³² or a variable read once at entry. A zero count skips the body. Assign a runtime expression to a variable first. |
| `wait p == 1 hold 2` | Wait for the input to go high, then hold for two more cycles. Omit `hold` for no additional delay. |
| `e.set()`, `(e1, e2).set()` | Set one or more events. The CPU clears them with `HAL_PTM_ClearEvent()`. |

- `if`, `while` and `wait` accept a single input pin or event compared to 0 or 1 with `==`. Only `wait` accepts `trigger.GPTIM1_UPDATE` (names from `PTM_TRIG_*`), `pad.PA00` through `pad.PA79`, and `rx.full`, `rx.empty`, `tx.full` or `tx.empty`.
- `if` and `while` compare unsigned variables or a variable and constant with `== != < > <= >=`. For `n` in `A` or `B`, `n-- != 0` and `n-- == 0` compare the old value and decrement it on either outcome.
- Use `&&` in an `if` without `else`. Use `||` only for a branch consisting of `break` or `continue` with no `else`. Use a single comparison for `while`. If the loop has both `break` and `continue`, put `a <= b` or `a >= b` between two variables in the body instead.

### Functions and compile-time expressions

`pulse.ptm` checks the duration and size of a pulse at every call.

```text
fn pulse(pin: Out<1>, width: int) ! { time: 2cyc, words: 2 } {
    tick { pin = high } hold width - 1
    pin = low
}

fn count(r: Reg) ! { words: 1, regs: [A] } {
    r += 1
}

proc pulses(sck: Out<1>, go: In<1>) {
    let n: u16 in A
    n = 0
    pulse(sck, 1)
    count(n)
    let t = rise(go)
    idle 2
    static_assert(now - t == 3cyc)
}

instance p = pulses(sck = CH3, go = CH4)
```

- Functions expand inline. Parameters can be `int`, `cyc`, `bool`, `Reg` (a variable), `In`, `In<n>`, `Out`, `Out<n>`, `ShiftIn`, `ShiftOut` or `Event`. Functions cannot recurse, declare `pub let` or jump out of the caller's loop.
- A function ending in `wait` can return the observed instant (`-> Instant`). The built-ins `rise(p)` and `fall(p)` wait for rising and falling edges. A local definition of either name overrides the built-in.
- The optional `! { ... }` checks `time` (e.g. `2cyc`, `2cyc..4cyc` or `2cyc..`), `words` and `regs`. List explicitly chosen registers and the shift registers the function uses in `regs`. Omit automatically assigned variables.
- `const N = 3` defines a constant. Compile-time values include signed 64-bit integers, cycle counts and booleans. `comptime for i in 0..N { ... }` expands for `i` from 0 through `N - 1`, up to 4096 iterations. `comptime if N > 2 { ... } else { ... }` selects one branch.

## I/O, FIFO and memory

### One instruction per `tick`

In `spi.ptm`, `tx.emit(mosi)` and `sck = low` take effect together. Supply the first word before the first shift and one new word every eight shifts using the CPU or DMA. With `dir = Left`, put the outgoing byte in bits 31 through 24.

```text
proc spi(sck: Out<1>, cs: Out<1>, mosi: Out<1>,
         tx: ShiftOut<dir = Left, pop_every = 8, block = false>)
{
    cs = low
    loop {
        tick { tx.emit(mosi); sck = low } hold 1
        tick { sck = high } hold 1
    }
}

instance flash = spi(sck = CH0, cs = CH1, mosi = CH2) on core 2
```

`tick { ... } hold d` requires exactly one instruction. The optional `hold` adds `d` cycles. A statement outside `tick` can generate several instructions.

| Contents of `tick` | Maximum `hold` |
| --- | --- |
| Empty, equivalent to `idle (1 + d)` | 65535 |
| One `sample` or `emit` and up to two pin actions (`p = high`, `p = low`, `q[i] = toggle`). The shift is optional. | 63 |
| One register update, FIFO word transfer, `rx.clear()`, event set or memory access | 0 |

Never write the same channel twice in one `tick`. Keep pin actions separate from a blocking shift. `idle d` accepts 0 to 65536 cycles. `wait` accepts `hold` from 0 to 65535. Both delays accept integers or cycle counts.

### Shift channels

- Each procedure can use one `ShiftIn` (pins → `Y` → IFIFO) and one `ShiftOut` (OFIFO → `X` → pins). Set `dir` to `Left` or `Right`, `push_every` or `pop_every` to 1 through 32 bits, and `block` to `true` or `false`. Optional `extra_shift` adds 0 to 31 bits of shift in the same direction before a push or after a pop, default 0.
- `rx.sample(d)` samples a fixed width. Right shifts put input pin 0 in bit 31, left shifts in bit 0. At the threshold the IFIFO receives a word. `rx.clear()` clears `Y` and its bit count, discarding any incomplete word. Restarting without a reset can mix old and new samples. Use the header macros only for complete words and ignore bits outside the mask.
- `tx.emit(q)` shifts a fixed width that divides `pop_every`. Right shifts send bit 0 to output pin 0, left shifts send bit 31. The OFIFO automatically refills `X` when it runs out of bits. For explicit word transfers use `v = tx.fifo` and `rx.fifo = v`. Do not mix `tx.emit(q)` with reads of `tx.fifo`.
- `block = true` lets the core wait for data or space. With `false`, a completed word waiting in `Y` can be lost on the next sample and a direct write to a full IFIFO is dropped. Keep the OFIFO supplied to avoid undefined output on underflow.

### Memory access

- `v = mem[A]` and `mem[A] = v` transfer 32-bit words. Use a 4-byte-aligned constant byte address below `0x80000000` or `mem[base + offset]` with a `u32` base and a signed 16-bit byte offset. `mem[base]` means offset zero.
- A `u16` load keeps the low half. A `u16` store writes a full zero-extended word. These operations, `mem[A] = k` and `mem[A] = mem[B]` need a free `X` or `Y`.
- Keep accesses outside the PTM register, FIFO and TCM ranges. Check computed addresses yourself. Never overwrite a running program's RAM buffer.

## Timing and placement

- `let t = now` captures the start of the next instruction. `let t = wait p == 1 hold 2` captures the cycle when the condition is observed, before the delay. `static_assert(now - t == 3cyc)` checks every path. Use `>=` or `<=` to check a bound. Capturing `now` and checking an assertion take no instructions.
- The listing's `gap` measures cycles since the preceding visible action (pin, shift, FIFO, event, memory or wait). `== k` means exact, `lo..hi` gives a range and `>= k` gives a lower bound. Intervening instructions, branches and delays count. Look for `== 3` on `rx.sample(d)` in `cam.ptm.lst`.
- A wait acts when it sees the condition. A potentially blocking access acts when it completes. Other actions occur at instruction start. In RAM, a pin action can follow a blocking FIFO transfer by just one cycle even when a full instruction fetch takes longer.
- The default placement is TCM for up to 16 words. Larger programs use a generated buffer in **on-chip HPSYS RAM**. PSRAM or flash placement causes `HAL_ERROR` at load time. Specify `in tcm` to enforce the limit or `in ram` to request RAM. RAM entry needs `X` or `Y` free.
- RAM fetches, memory accesses, waits and blocking FIFO operations can take an unbounded time. For `==` and `<=` assertions, the timed section must fit in TCM along with entry and return instructions. Put the pin action directly after the assertion and check the `seg` and `gap` columns. An intervening branch may return to RAM first.
- Cycle counts exclude input synchronization delay. Verify critical timing on your board, especially with a nonzero prescaler, nonzero `IBASE` or a busy bus. Measurements used `sf32lb57-lcd_n16r16_dpi`, mainly with `psc 0` and `IBASE = 0`.

```{warning}
Use each RAM instance on one core at a time. Do not change registers, configuration or code while it runs. Call `HAL_PTM_CoreStop()` **before** `HAL_PTM_CoreReset()` or `HAL_PTM_CoreDeInit()`. Resetting a core during RAM execution can prevent the entire PTM from fetching from RAM until the module is reset.
```

## Diagnostic numbers

`sdk.py ptm` prints the source location and a suggested fix when available. Exit codes are 0 for success, 2 for usage errors and 10 for compilation, decoding or file I/O errors.

- **`E0601`** — Compare the cycle range in the diagnostic with the assertion. Check where timing starts. Move the time capture past a variable delay or assert a bound if the protocol allows one.
- **`E0819`** — Move a wide constant assignment outside `tick` or prepare the value earlier. A single `SET` can load `0..0xFFFF` or `0xFFFF8000..0xFFFFFFFF` into a `u32`.
- **`E0820` / `E0822`** — Shorten variable lifetimes, remove unnecessary `in` constraints or reduce the program to 16 words. Allow for temporary registers used by `repeat`, constant comparisons and memory transfers.

| Number | Meaning |
| --- | --- |
| `E0101`, `E0604`, `E0605`, `E0606` | Internal consistency failure. Report the source and full error message. |
| `E0102` | `break` or `continue` outside a loop |
| `E0103` | Name that does not resolve |
| `E0104` | Duplicate parameter, variable or instant name |
| `E0105` | Value outside its domain |
| `E0106` | `pub let` below the outermost level of a proc |
| `E0107` | Instance that does not bind the parameters of its proc |
| `E0108` | Second shift channel of one direction |
| `E0201` | Effects that do not fit one instruction |
| `E0202` | `hold` longer than the delay field of the instruction |
| `E0203` | Operand that does not fit the instruction |
| `E0204` | Operation the machine model does not define |
| `E0301` | Statement that can never execute |
| `E0302` | Loop condition that no path reaches |
| `E0303` | Proc without any instruction |
| `E0401` | More than 16 words required in TCM |
| `E0402` | Jump target out of reach |
| `E0403` | Timed section cannot stay in TCM |
| `E0501` | No common channel base for the pin bindings |
| `E0502` | Sample bits lost before the FIFO transfer |
| `E0503` | Samples of different widths through one shift channel |
| `E0504` | Mixing `emit` and direct reads of the same OFIFO |
| `E0505` | Inconsistent output widths or `pop_every` is not a multiple of the width |
| `E0601` | Time assertion that does not hold |
| `E0602` | `tick` that may stall and has a single pin action |
| `E0603` | Two effects of one `tick` that write the same channel |
| `E0607` | Variable read before it is written |
| `E0608` | Memory access at an address of the PTM itself |
| `E0701` | Character that starts no token |
| `E0702` | Malformed number literal |
| `E0703` | Unexpected token |
| `E0704` | Statements not separated by `;` or a new line |
| `E0801` | Name that is not defined |
| `E0802` | Name defined twice |
| `E0803` | Name of another kind than its use needs |
| `E0804` | Compile time arithmetic that overflows |
| `E0805` | Compile time division by zero |
| `E0806` | Compile time value of the wrong type or outside its domain |
| `E0807` | Condition invalid for `wait` or for a branch |
| `E0808` | Function or constant defined in terms of itself |
| `E0809` | Call whose arguments do not match the parameters |
| `E0810` | Function without a value used as one |
| `E0811` | Effect signature that does not hold |
| `E0812` | Unsupported syntax or time unit |
| `E0813` | Variable without a type, or whose type or register is not valid |
| `E0814` | Statement in a `tick` that is no single instruction |
| `E0815` | Compile time loop with too many rounds |
| `E0816` | Parameter type that is not valid |
| `E0817` | Statement not allowed in a function |
| `E0819` | Register update in a `tick` whose constant no `SET` gives exactly |
| `E0820` | Variable for which no register is free |
| `E0821` | Expression, condition or count of `repeat` the machine has no instructions for |
| `E0822` | Proc that does not fit a TCM window and cannot be placed in RAM |
| `E0823` | Reserved word `reg`, `drop`, `using` |
| `E0901` | Instance of something that is not a proc |
| `E0902` | Binding that does not match a parameter |
| `E0903` | Channel or event outside the chip |
| `E0904` | Binding width differs from parameter width |
| `E0905` | Duplicate channel or event binding |
| `E0906` | Parameter without a binding |
| `E0907` | Core that does not exist |
| `E0908` | File without exactly one instance |
| `E1001` | Name that is no C identifier |
| `E1002` | `pub let` in half a register |
| `E1003` | Two names that are one constant of the C side |
