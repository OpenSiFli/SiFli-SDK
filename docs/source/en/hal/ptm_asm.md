# PTM Assembler

The PTM assembler turns a PTM program written in a `.pasm` text file into the array of instruction words that [`HAL_PTM_CoreLoadCode()`](ptm.md) loads. It runs during the build (`env.PtmAsm()`) or from the command line (`sdk.py ptm asm`), and `sdk.py ptm dis` turns instruction words back into text.

The assembler only makes instruction words. The configuration of `CCR`, `ICR` and `OCR`, the pin multiplexing, loading and starting a core stay in C code through the HAL, as with the `ptm_ins.h` macros.

## Why an assembler

Without it, a PTM program is put together in C with the `ptm_ins.h` macros, one instruction at a time (`example/hal/ptm/ptm_io/src/main.c`):

```c
static const uint32_t program_loop[2] =
{
    PTM_WAIT(0, 0, 100),                            /* 0: pure delay (WAIT NULL), no FIFO access */
    PTM_JMP(-1, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),     /* 1: back to 0 (CCR.REP = 255)     */
};
```

The macros mask every argument to the width of its field: an operand that does not fit is not reported, it silently becomes another instruction. `PTM_IO(..., 99)` puts 35 into its delay field, and `PTM_LDM(PTM_X, 0xDEADBEEFU)` encodes the address `0x5EADBEEC`. The offset of every jump has to be counted by hand, and counted again when an instruction is added in between.

With the assembler, the program is a `.pasm` file. `blink.pasm` below sets and clears `OUT0` in a loop that runs 1000 times:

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

An operand that does not fit its field, a jump that does not reach its target and a name that is not defined are errors that stop the build (see [Errors](#ptm-asm-errors)), and the assembler computes the jump offsets.

## The generated files

`blink.pasm` gives three files: `blink.pasm.lst`, `blink.pasm.h` and `blink.pasm.c`. Their content depends on the source text and the file name only (no time stamp, no directory, `\n` line ends on every host), so the same source gives the same bytes everywhere.

`blink.pasm.lst` is the listing: the address, the word and the instruction as the disassembler prints it, the source line, and the labels that name the word.

```text
; blink.pasm: 7 words
addr  word      instruction             source
   0  362F03E7  SET  A = ZERO + 999     blink.pasm:5
   1  4C000000  IO   OUT0_H             blink.pasm:6   loop:
   2  00000062  WAIT hold 98            blink.pasm:7
   3  48000000  IO   OUT0_L             blink.pasm:8
   4  00000061  WAIT hold 97            blink.pasm:9
   5  25F203FC  JMP  -4 if A-- != ZERO  blink.pasm:10
   6  00000000  WAIT                    blink.pasm:11  end:
```

`blink.pasm.h` gives the C side the word count, the address of every label and the declaration of the array. An address is the index of a word in the program, the first word being 0:

```c
/**
 * @file blink.pasm.h
 * @brief Word count, label addresses and instruction words of the PTM program blink.pasm
 *
 * Generated from blink.pasm by the PTM assembler (tools/ptmc); do not edit.
 * An address is the index of a word in the program, the first word being 0.
 */

#ifndef __BLINK_PASM_H__
#define __BLINK_PASM_H__

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PTMA_BLINK_WORDS    7U  /**< Instruction words */
#define PTMA_BLINK_LOOP     1U  /**< Address of `loop` (blink.pasm:6) */
#define PTMA_BLINK_END      6U  /**< Address of `end` (blink.pasm:11) */

extern const uint32_t ptma_blink_code[PTMA_BLINK_WORDS];

#ifdef __cplusplus
}
#endif

#endif /* __BLINK_PASM_H__ */
```

`blink.pasm.c` is the array. The comment after each word is its address, its instruction and its source line:

```c
/**
 * @file blink.pasm.c
 * @brief Instruction words of the PTM program blink.pasm
 *
 * Generated from blink.pasm by the PTM assembler (tools/ptmc); do not edit.
 */

#include "blink.pasm.h"

const uint32_t ptma_blink_code[PTMA_BLINK_WORDS] =
{
    0x362F03E7U,  /* 0: SET  A = ZERO + 999     blink.pasm:5 */
    0x4C000000U,  /* 1: IO   OUT0_H             blink.pasm:6 */
    0x00000062U,  /* 2: WAIT hold 98            blink.pasm:7 */
    0x48000000U,  /* 3: IO   OUT0_L             blink.pasm:8 */
    0x00000061U,  /* 4: WAIT hold 97            blink.pasm:9 */
    0x25F203FCU,  /* 5: JMP  -4 if A-- != ZERO  blink.pasm:10 */
    0x00000000U,  /* 6: WAIT                    blink.pasm:11 */
};
```

The C side loads the program with the HAL as usual, and takes the end address from the header instead of counting it:

```c
#include "blink.pasm.h"

cfg.rep  = 0U;
cfg.end0 = PTMA_BLINK_END;
(void)HAL_PTM_CoreConfig(&ptm_core, &cfg);
(void)HAL_PTM_CoreLoadCode(&ptm_core, ptma_blink_code, PTMA_BLINK_WORDS);
```

The names come from the file name: the stem `blink` of `blink.pasm` gives the prefix `PTMA_BLINK_` of the macros and the array `ptma_blink_code`, and every label gives `PTMA_BLINK_<LABEL IN UPPER CASE>`. The stem therefore has to start with a lowercase letter and hold only lowercase letters, digits and underscores. Constants do not go into the header.

## Using it in a build

In the `SConscript` of the application sources, add the `.c` that `env.PtmAsm()` returns to the sources:

```python
env = GetCurrentEnv()
src = Glob('*.c') + env.PtmAsm('blink.pasm')
```

The three files are generated in the build directory, in `ptma/` under the variant directory of that `SConscript`, never in the source tree, and that directory is added to the include path, so `#include "blink.pasm.h"` works. They are generated again when the `.pasm` file or a file of the assembler changes. A source with errors fails the build with the diagnostics shown in [Errors](#ptm-asm-errors). The `SConscript` has to be read with a `variant_dir` inside the build directory, as the `src/SConscript` of every example is.

## Using it from the command line

`sdk.py ptm asm` assembles one file and writes the three files into the current directory, or into the directory `-o` / `--out-dir` names:

```text
$ sdk.py ptm asm blink.pasm -o out
wrote out/blink.pasm.c
wrote out/blink.pasm.h
wrote out/blink.pasm.lst
```

`sdk.py ptm dis` disassembles instruction words, the first one at address 0. A word is written in hexadecimal, with or without the `0x` prefix and the `U` suffix, so words can be pasted from C source:

```text
$ sdk.py ptm dis 0x362F03E7 4C000000 0x25F203FCU
   0  362F03E7  SET  A = ZERO + 999
   1  4C000000  IO   OUT0_H
   2  25F203FC  JMP  -4 if A-- != ZERO
```

A word that is no instruction is listed as a `.word`, followed by the reason:

```text
$ sdk.py ptm dis 22F303FD 0x00D00000 01EA0004U
   0  22F303FD  JMP  -3 if IN3 == 0
   1  00D00000  .word 0x00D00000  ; no instruction: WAIT.src: no WaitSrc has code 208
   2  01EA0004  WAIT IN10 == 1 hold 4
1 of 3 words is no instruction
```

Every line `dis` prints, given to the assembler as it is, gives the same word again.

| Exit code | Meaning |
| --- | --- |
| 0 | Success |
| 10 | The source has errors, cannot be read, or the files cannot be written; `dis` was given a word that is no instruction |
| 2 | Usage error: a bad option, a file name that is not `<stem>.pasm` with a valid stem, a word that is not hexadecimal |

## The language

### Lines

**One line holds at most one instruction, written as the disassembler prints it.** A line is one of:

- an instruction: `SET  X = X + 1`;
- a raw word: `.word 0x0000ABCD`, a 32 bit value `0..0xFFFFFFFF` for an encoding the instructions do not cover, or for data;
- a constant: `NAME = expression`;
- empty, or only a comment.

A label `name:` may start an instruction line or a `.word` line, or stand on a line of its own; its value is the address of the next word. A line holds at most one label, and a label is not followed by a constant definition on the same line. A label after the last word is an error, since it names no word. Comments run from `;` or `//` to the end of the line.

A source file is read as UTF-8, with or without a byte order mark, with any line ends. A program without any word is an error.

### Names

Names are case sensitive. Mnemonics, register names and operand names such as `IN3` or `OUT0_H` are written in upper case, as the disassembler prints them. A label or a constant cannot take any of these names, nor a keyword (`if`, `hold`, `shift`, `in`, `out`, `TCM`), and cannot be defined twice. The reserved operand names are whole families: any `INn`, `EVTn`, `TRIGn`, `PAn`, `TCMn` and `OUTn_H` / `_L` / `_R`, whatever the number.

Labels and constants can be used before the line that defines them. A constant defined in terms of itself is an error.

Two labels that differ only in case (`loop` and `Loop`), or a label `words` in any case, would give the same C macro and are errors.

### Numbers and expressions

Wherever a number is written, an expression can stand instead. An expression is made of:

- numbers: decimal (`100`), hexadecimal (`0x64`) or binary (`0b1100100`). A decimal number does not start with `0` (C would read `010` as octal), and there is no `U` suffix;
- constants and labels; a label stands for its address;
- operators, with the precedence of C, from the tightest: unary `-` `+` `~`, then `*` `/` `%`, then `+` `-`, then `<<` `>>`, then `&`, then `^`, then `|`; and parentheses.

Values are exact integers: nothing is truncated to 32 bits along the way, and only the final value has to fit the field it goes into. `/` rounds toward zero and `%` takes the sign of the dividend, as in C (`7 / -2` is `-3`, `-7 % 2` is `-1`). `~x` is `-x - 1`, and `>>` of a negative value rounds toward minus infinity. A shift count is `0..63`; dividing by zero is an error.

### The extras in an example

```text
; tour.pasm: the extras of the assembler
PERIOD = 0x40 * 2                   ; a constant, from an expression

start:  SET  X = ZERO + PERIOD / 3      ; 128 / 3 is 42
        SET  A = ZERO - STEP + 1        ; STEP is defined further down
        JMP  TCM(next)                  ; absolute: the address of next
next:   JMP  +2 if IN3 == 1             ; a signed number is an offset
        JMP  start if EVT2 == 0 hold 3  ; a label: the assembler counts
        .word 0x0000ABCD                ; a raw word

STEP   = 5
```

```text
; tour.pasm: 6 words
addr  word      instruction                  source
   0  360F002A  SET  X = ZERO + 42           tour.pasm:4  start:
   1  362FFFFA  SET  A = ZERO - 6            tour.pasm:5
   2  20FF0083  JMP  TCM3                    tour.pasm:6
   3  22E30002  JMP  +2 if IN3 == 1          tour.pasm:7  next:
   4  23F20FFC  JMP  -4 if EVT2 == 0 hold 3  tour.pasm:8
   5  0000ABCD  .word 0x0000ABCD             tour.pasm:9
```

The second line shows the rule of `SET`: everything after the operator is the immediate. `ZERO - STEP + 1` is `ZERO - (STEP + 1)`, that is `ZERO - 6`.

## Instructions

The table shows every form of the eight instructions. The ranges in the last column are those of the fields in `ptm_ins.h`.

| Instruction | Written as | Operands |
| --- | --- | --- |
| SET | `SET rd = rn + e`, `SET rd = rn - e` | `rd`, `rn`: any register. The immediate is `e` after `+` and `-e` after `-`, and has to be `-32768..32767`: `OP_ADD` reads it as signed |
| | `SET rd = rn ^ e`, `& e`, `\| e` | `e`: `0..0xFFFF`; `OP_XOR`, `OP_AND`, `OP_OR` |
| | `SET rd = rn << e`, `>> e` | `e`: `0..0xFFFF`; `OP_LSL`, `OP_LSR` |
| | `SET rd = rn NOP e`, `ACCUM e`, `REV32 e`, `REV16 e`, `REV8 e` | `e`: `0..0xFFFF`, always written; `OP_NOP`, `OP_ACCUM`, `OP_REV32`, `OP_REV16`, `OP_REV8` |
| JMP | `JMP target if condition hold d` | `target`: see below. `if condition` and `hold d` may be left out; without `if` the jump is unconditional (`if ZERO == ZERO`). `d`: `0..63` |
| WAIT | `WAIT source == p hold d` | Either part may be left out. `source`: `TRIG0..TRIG127` (code n, the `PTM_TRIG_*` of the chip's `ptm.h`), `PA00..PA79`, `OEMPTY`, `OFULL`, `IEMPTY`, `IFULL`, `IN0..IN15`, `EVT0..EVT15` (the `WAIT_*` macros). `p`: `0..1`. `d`: `0..65535`. Without a condition, `WAIT` is `WAIT TRIG0 == 0`, the pure delay of `PTM_WAIT(0, 0, d)` |
| IO | `IO shift out n, o1, o2 hold d`, `IO shift in n, o1, o2 hold d` | Each part may be left out; the ones written keep this order. `shift out n` is `IO_PUSHn`, `shift in n` is `IO_PULLn`, `n`: `0..16`; left out, it is `shift out 0`. `o1`, `o2`: `NOP` (`IO_NOP`) or `OUTc_R`, `OUTc_L`, `OUTc_H` (`IO_OUTc_R` ...), `c`: `0..15`; left out, they are `NOP`. `d`: `0..63` |
| LDR | `LDR rd = [base + e]`, `[base - e]` | `rd`: `X`, `Y`, `A`, `B`, `XL`, `XH`, `YL`, `YH`. `base`: `X` or `Y`. Offset `-32768..32767`, always written with its sign: `[X + 0]` |
| STR | `STR [base + e] = rn`, `[base - e]` | `rn`: as `rd` of LDR. `base` and offset as for LDR |
| LDM | `LDM rd = [addr]` | `rd`: `X` or `Y`. `addr`: a byte address, a multiple of 4 in `0..0x7FFFFFFC` |
| STM | `STM [addr] = rn` | `rn`: `X` or `Y`. `addr` as for LDM |

The registers are `X`, `Y`, `A`, `B`, `XL`, `XH`, `YL`, `YH`, `OS`, `OC`, `OEREV`, `IN`, `FIFO`, `EVTS`, `EVTC`, `ALL1` and `ZERO`. `EVTC` and `ALL1` are the two names `ptm_ins.h` gives code 14; the disassembler prints `EVTC` where the register is written and `ALL1` where it is read, and the assembler accepts either name in both places.

The **target** of a JMP is one of:

| Target | Meaning | `Tgt` of `PTM_JMP` |
| --- | --- | --- |
| `loop` | a label: the assembler computes the offset from the address of the JMP itself to the label, which has to be `-127..127` | relative offset |
| `+3`, `-4`, `+(N * 2)` | an expression that starts with a sign: the offset itself, `-127..127` | relative offset |
| `TCM3`, `TCM(next)` | an absolute TCM index `0..127`; `TCM(expression)` takes any expression, a label included | `JMP_TCMn` |
| `X`, `Y` | the address held in the register | `JMP_X`, `JMP_Y` |

A target without a sign that is a number or a constant (`JMP 3`) is an error, because it could be read both as an offset and as an address: write `+3` for the offset, `TCM3` for the address.

The **condition** of a JMP is one of:

| Condition | `Cond` of `PTM_JMP` |
| --- | --- |
| `rn == rm`, `rn != rm` | `JMP_EQ`, `JMP_NEQ` |
| `rn > rm`, `rn < rm` | `JMP_GT`, `JMP_LT` |
| `rn-- == rm`, `rn-- != rm` | `JMP_EQDEC`, `JMP_NEQDEC` |
| `INn == v`, `n`: `0..15` | `JMP_EQCH` with `PTM_INn` |
| `EVTn == v`, `n`: `0..15` | `JMP_EQEVT` with `PTM_EVTn` |

`rn` and `rm` are registers. `v` is `0` (the register `ZERO`), `1` (the register `ALL1`) or any register.

The disassembler leaves out the parts that hold their default value: `hold 0`, `if ZERO == ZERO`, `TRIG0 == 0`, `shift out 0` next to an output, a second output that is `NOP`. The assembler accepts both the short and the long form, so `JMP +0 if ZERO == ZERO` and `JMP +0` are the same word.

(ptm-asm-errors)=

## Errors

Each operand that does not fit its field, each jump that does not reach its target and each name that is not defined is an error. All the errors of a file are reported together, at most one per line, and when there is any error no file is written. A diagnostic gives the file, the line and the column, the message, the source line and a marker under the faulty part, and the last line gives the count. With two mistakes put into `blink.pasm`:

```text
blink.pasm:6:21: error: IO.dly = 99: expected an integer in 0..63
    6 | loop:   IO   OUT0_H hold HALF - 1
      |                     ^~~~~~~~~~~~~
blink.pasm:10:14: error: `lop` is not defined
   10 |         JMP  lop if A-- != ZERO
      |              ^~~
blink.pasm: 2 errors
```

A jump in `far.pasm` to a label 200 words ahead:

```text
far.pasm:3:14: error: JMP to `done` is 200 words away: a relative jump reaches -127..127 words
    3 |         JMP  done
      |              ^~~~
far.pasm: 1 error
```

In the first one, `PTM_IO(IO_PUSH0, IO_OUT0_H, IO_NOP, 99)` would put 35 into the delay field and compile without a word. A message about an operand value reads `<instruction>.<field> = <value>: <allowed values>`; the field names are the parameter names of the `ptm_ins.h` macros in lower case (`dly`, `imm`, `tgt`, `rm` ...), except `base`, the address register of LDR and STR.

Some common mistakes:

```text
errors.pasm:2:9: error: `set` is not an instruction: mnemonics are upper case, `SET`
    2 |         set  X = ZERO + 1
      |         ^~~
errors.pasm:3:23: error: SET.imm = 40000: expected an integer in -32768..32767
    3 |         SET  X = ZERO + 40000
      |                       ^~~~~~~
errors.pasm:4:19: error: `010` is not a number: a decimal number has no leading 0 (C reads it as octal)
    4 |         WAIT hold 010
      |                   ^~~
errors.pasm:5:14: error: `3` is not a jump target: write a label, a signed offset (+3, -3), TCM3, TCM(expression), X or Y
    5 |         JMP  3
      |              ^
errors.pasm:6:24: error: expected `==` after IN3: an input or an event is compared with ==
    6 |         JMP  +1 if IN3 != 0
      |                        ^~
errors.pasm:7:19: error: LDM.addr = 0xDEADBEEF: 0xdeadbeef is outside 0..0x7ffffffc
    7 |         LDM  X = [0xDEADBEEF]
      |                   ^~~~~~~~~~
errors.pasm:8:20: error: expected + or - and an offset after Y: [Y + 0]
    8 |         LDR  X = [Y]
      |                    ^
errors.pasm: 7 errors
```

- `SET X = ZERO + 40000`: the immediate of `+` and `-` is signed. To set the bit pattern `40000`, write `SET X = ZERO | 40000`.
- `LDM X = [0xDEADBEEF]`: the macro keeps address bits 30..2, which encodes `0x5EADBEEC`; the assembler takes only addresses it can encode.

A column counts characters, a tab being one.

## Compared with the macros

| | `ptm_ins.h` macros | Assembler |
| --- | --- | --- |
| An operand that does not fit | masked to the field width: another instruction, no warning | an error with the file, line and column |
| Jump offsets | counted by hand, from the address of the JMP | computed from labels |
| End address and word count | counted by hand | `PTMA_<STEM>_<LABEL>` and `PTMA_<STEM>_WORDS` in the header |
| Reading the program back | the C source | the listing, and `sdk.py ptm dis` for any word |
| Instructions | all | all, plus `.word` for anything else |
| Operands computed at run time | possible (a macro is a C expression) | not possible: every value is known when assembling |

Both give the same words for the same instructions: the arrays of the `ptm_io`, `ptm_macro` and `ptm_multi` examples, written as `.pasm` files, assemble to the words the macros give.
