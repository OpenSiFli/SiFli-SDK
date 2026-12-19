# PTM Assembler

The assembler turns a `.pasm` file into an array of PTM instruction words. It resolves labels and checks operand ranges. Use the [PTM HAL](ptm.md) on the SF32LB57x HCPU to configure, load and start a core. For automatic register allocation, FIFO configuration and timing checks, see [PTM Language](ptm_lang.md).

## Assemble a program

Save the following program as `blink.pasm`. It drives `OUT0` high and low for 1,000 periods of 200 core cycles each.

```text
; blink.pasm: 1000 periods of 200 cycles on OUT0
HALF   = 100
ROUNDS = 1000

        SET  A = ZERO + ROUNDS - 1
loop:   IO   OUT0_H
        WAIT hold HALF - 2          ; the IO before it is the first cycle of the half
        IO   OUT0_L
        WAIT hold HALF - 3          ; the IO and the JMP are two more
        JMP  loop if A-- != ZERO
end:    WAIT
```

Activate the SDK from its root with `source ./export.sh` or `. .\export.ps1` in Windows PowerShell. Run the following commands in the directory of the source file.

```bash
sdk.py ptm asm blink.pasm -o out
sdk.py ptm dis 0x362F03E7 4C000000 0x25F203FCU
```

`asm` writes three files to `-o` / `--out-dir` (defaulting to the current directory).

| File | Contents |
| --- | --- |
| `blink.pasm.c` | Instruction array `ptma_blink_code` |
| `blink.pasm.h` | Array declaration, `PTMA_BLINK_WORDS` (7) and zero-based label indices `PTMA_BLINK_LOOP` (1) and `PTMA_BLINK_END` (6) |
| `blink.pasm.lst` | Word addresses, machine code, instructions, source lines and labels |

`dis` accepts one to eight hexadecimal digits per word, with optional `0x` and `U`. It numbers the supplied words from zero.

```text
   0  362F03E7  SET  A = ZERO + 999
   1  4C000000  IO   OUT0_H
   2  25F203FC  JMP  -4 if A-- != ZERO
```

To reassemble the words, copy **only the instruction column** into a `.pasm` file. Omit the address and machine code. A word that cannot be decoded appears as `.word 0x...` with a comment. `dis` finishes the listing and returns 10.

## Build and load

Add the generated C source in your application's `SConscript`. The script must have a `variant_dir` inside the build directory.

```python
from building import *

env = GetCurrentEnv()
src = Glob('*.c') + env.PtmAsm('blink.pasm')
group = DefineGroup('Applications', src, depend=[''])
Return('group')
```

`env.PtmAsm()` returns a list containing the generated `.c` node. It places all three files under `ptma/` in the variant directory and adds that directory to the include path. Run a normal build before generating an IDE project.

After `HAL_PTM_CoreInit()` succeeds, load the array and set the end address using the label. This example uses `OBASE = 0` and selects `CH0` for `OUT0`.

```c
#include "bf0_hal.h"
#include "blink.pasm.h"

HAL_StatusTypeDef blink_load(PTM_CoreHandleTypeDef *core)
{
    PTM_CoreCfgTypeDef cfg = {0};
    PTM_IoFifoInitTypeDef io = {0};
    HAL_StatusTypeDef status;

    cfg.end0 = PTMA_BLINK_END;
    status = HAL_PTM_CoreLoadCode(core, ptma_blink_code, PTMA_BLINK_WORDS);
    if (status != HAL_OK)
    {
        return status;
    }
    status = HAL_PTM_CoreConfig(core, &cfg);
    if (status != HAL_OK)
    {
        return status;
    }
    return HAL_PTM_CoreConfigIo(core, &io);
}
```

Configure the board's pin multiplexing for `CH0` before calling `HAL_PTM_CoreStart()`. Check every return status. Each core has a 16-word TCM window. A longer array can overlap another core's window. The HAL rejects a conflict with `HAL_ERROR` and a load on a running core with `HAL_BUSY`.

## Source syntax

- Use UTF-8 with an optional BOM. Name the file `<stem>.pasm`, where the stem matches `[a-z][a-z0-9_]*`. The stem determines the C symbol names.
- Each line holds at most one instruction, a 32-bit raw word (`.word 0x0000ABCD`) or a constant (`HALF = 100`). Comments start with `;` or `//`. Emit at least one word.
- A label such as `loop:` names the next word. Put it on its own line or before that word. Labels and constants support forward references. Constants must have no circular dependencies and stay local to the file.
- Names are case sensitive. Write mnemonics and registers in uppercase. Avoid keywords, register and operand names. Labels become uppercase C macros, so avoid `words` and labels that differ only in case.
- Use decimal, `0x` hexadecimal or `0b` binary literals. Leading decimal zeros and the C suffix `U` are not accepted. Expressions accept parentheses and `+ - ~ * / % << >> & ^ |` with C precedence. Division truncates toward zero. Shift counts range from 0 to 63.
- In `SET` the entire expression after the operator is the immediate. `ZERO - STEP + 1` means `ZERO - (STEP + 1)`.

## Instructions

The following ranges describe the encoded fields in `ptm_ins.h`. Check the board's memory and trigger mappings before running the code.

| Instruction | Operands |
| --- | --- |
| `SET rd = rn + e`, `SET rd = rn - e` | The signed amount added must fit `-32768..32767`. |
| `SET rd = rn op e` | `op` is `^`, `&`, `\|`, `<<`, `>>`, `NOP`, `ACCUM`, `REV32`, `REV16` or `REV8`. Always supply `e` in `0..0xFFFF`. |
| `JMP target [if condition] [hold d]` | Unconditional by default. A taken jump adds `d` cycles (`0..63`). |
| `WAIT [source == p] [hold d]` | `p` is 0 or 1. `d` is `0..65535`. Omitting the condition gives a delay of `1 + d` cycles in TCM. |
| `IO shift out n, o1, o2 hold d` | `shift in` or `shift out`, `n` in `0..16`, up to two outputs, `d` in `0..63`. All parts are optional and keep this order. |
| `LDR rd = [base + e]`, `STR [base - e] = rn` | Use `X` or `Y` as base and an explicit signed offset (`-32768..32767`), even for `[X + 0]`. Data register must be `X`, `Y`, `A`, `B`, `XL`, `XH`, `YL` or `YH`. |
| `LDM rd = [addr]`, `STM [addr] = rn` | Data register must be `X` or `Y`; the byte address is 4-byte aligned in `0..0x7FFFFFFC`. |

- **Registers** include the eight data registers above and `OS`, `OC`, `OEREV`, `IN`, `FIFO`, `EVTS`, `EVTC`, `ALL1` and `ZERO`. Code 14 reads as `ALL1` and writes as `EVTC`.
- **Jump targets** can be a label, a signed offset (`+3`, `-4`), an absolute TCM index (`TCM3` or `TCM(loop)`, encoded as `0..127`), or `X` / `Y`. Relative offsets count from the `JMP` itself and must fit `-127..127` words.
- **Jump conditions** compare two registers with `==`, `!=`, `<` or `>`. Use `A--` or `B--` with `==` or `!=` to decrement after comparing. For `IN0..IN15` and `EVT0..EVT15`, use `==` with 0, 1 or a register.
- **Wait sources** are `TRIG0..TRIG127`, `PA00..PA79`, `OEMPTY`, `OFULL`, `IEMPTY`, `IFULL`, `IN0..IN15` and `EVT0..EVT15`. See `PTM_TRIG_*` in the chip's `ptm.h`.
- **Outputs** are `NOP` or `OUTn_H`, `OUTn_L`, `OUTn_R` (high, low, toggle), with `n` in `0..15`.

(ptm-asm-errors)=

## Errors

`asm` reports the file, line and column and writes no files on assembly errors. Both commands return 0 on success, 2 for usage errors and 10 for source, output or decoding errors.

| Invalid source | Fix |
| --- | --- |
| `SET X = ZERO + 40000` | Use `SET X = ZERO \| 40000` for this unsigned value. |
| `IO OUT0_H hold 99` | Reduce the delay to 63 or less and use `WAIT` for the remaining cycles. |
| `JMP 3` | Write `JMP +3` for a relative jump or `JMP TCM3` for an absolute jump. |
| `JMP +1 if IN3 != 0` | Write `JMP +1 if IN3 == 1`. |
