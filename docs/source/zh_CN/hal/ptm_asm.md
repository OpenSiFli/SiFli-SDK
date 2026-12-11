# PTM 汇编器

PTM 汇编器把写在 `.pasm` 文本文件里的 PTM 程序变成指令字数组，交给 [`HAL_PTM_CoreLoadCode()`](ptm.md) 装载。它在构建时运行（`env.PtmAsm()`），也可以在命令行运行（`sdk.py ptm asm`）；`sdk.py ptm dis` 则把指令字变回文本。

汇编器只管指令字。`CCR`、`ICR`、`OCR` 的配置、引脚复用、核的装载和启动仍由 C 代码通过 HAL 完成，和用 `ptm_ins.h` 的宏时一样。

## 为什么要汇编器

没有汇编器时，PTM 程序在 C 里用 `ptm_ins.h` 的宏逐条拼出来（`example/hal/ptm/ptm_io/src/main.c`）：

```c
static const uint32_t program_loop[2] =
{
    PTM_WAIT(0, 0, 100),                            /* 0: pure delay (WAIT NULL), no FIFO access */
    PTM_JMP(-1, PTM_ZERO, JMP_EQ, PTM_ZERO, 0),     /* 1: back to 0 (CCR.REP = 255)     */
};
```

宏把每个参数按字段宽度截断：放不进字段的操作数不会报错，只会悄悄变成另一条指令。`PTM_IO(..., 99)` 的延时字段是 35，`PTM_LDM(PTM_X, 0xDEADBEEFU)` 编码的地址是 `0x5EADBEEC`。每个跳转的偏移都要自己数，中间插入一条指令就要重数。

有了汇编器，程序写在一个 `.pasm` 文件里。下面的 `blink.pasm` 在一个执行 1000 次的循环里把 `OUT0` 置高、置低：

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

放不进字段的操作数、够不着目标的跳转、没有定义的名字都是错误，构建因此停止（见[错误](#ptm-asm-errors)）；跳转偏移由汇编器计算。

## 生成的文件

`blink.pasm` 生成三个文件：`blink.pasm.lst`、`blink.pasm.h` 和 `blink.pasm.c`。它们的内容只取决于源文件的文本和文件名（不含时间戳和目录，在任何主机上都用 `\n` 换行），同一个源文件在哪里都生成相同的字节。

`blink.pasm.lst` 是清单：地址、指令字、反汇编打印的指令、源码行，以及指向这个字的标号。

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

`blink.pasm.h` 给 C 侧字数、每个标号的地址和数组的声明。地址是字在程序里的序号，第一个字是 0：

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

`blink.pasm.c` 是那个数组，每个字后面的注释是它的地址、指令和源码行：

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

C 侧照常用 HAL 装载，结束地址从头文件里取，不用再数：

```c
#include "blink.pasm.h"

cfg.rep  = 0U;
cfg.end0 = PTMA_BLINK_END;
(void)HAL_PTM_CoreConfig(&ptm_core, &cfg);
(void)HAL_PTM_CoreLoadCode(&ptm_core, ptma_blink_code, PTMA_BLINK_WORDS);
```

C 的名字来自文件名：`blink.pasm` 的主干 `blink` 给出宏的前缀 `PTMA_BLINK_` 和数组 `ptma_blink_code`，每个标号给出 `PTMA_BLINK_<大写的标号>`。所以主干必须以小写字母开头，只由小写字母、数字和下划线组成。常数不进头文件。

## 在构建中使用

在应用源码的 `SConscript` 里，把 `env.PtmAsm()` 返回的 `.c` 加进源文件：

```python
env = GetCurrentEnv()
src = Glob('*.c') + env.PtmAsm('blink.pasm')
```

三个文件生成在构建目录里，在这个 `SConscript` 的 variant 目录下的 `ptma/` 中，不会出现在源码树里；这个目录会加进包含路径，所以 `#include "blink.pasm.h"` 可以直接用。`.pasm` 文件或汇编器自己的文件改了之后，三个文件会重新生成。源文件有错误时构建失败，并打印[错误](#ptm-asm-errors)一节那样的诊断。这个 `SConscript` 必须带着构建目录里的 `variant_dir` 读入，每个例程的 `src/SConscript` 都是这样。

## 在命令行使用

`sdk.py ptm asm` 汇编一个文件，把三个文件写到当前目录，或写到 `-o` / `--out-dir` 指定的目录：

```text
$ sdk.py ptm asm blink.pasm -o out
wrote out/blink.pasm.c
wrote out/blink.pasm.h
wrote out/blink.pasm.lst
```

`sdk.py ptm dis` 反汇编指令字，第一个字的地址是 0。字用十六进制写，`0x` 前缀和 `U` 后缀可带可不带，方便从 C 源码里直接粘贴：

```text
$ sdk.py ptm dis 0x362F03E7 4C000000 0x25F203FCU
   0  362F03E7  SET  A = ZERO + 999
   1  4C000000  IO   OUT0_H
   2  25F203FC  JMP  -4 if A-- != ZERO
```

不是合法指令的字列成 `.word`，后面说明原因：

```text
$ sdk.py ptm dis 22F303FD 0x00D00000 01EA0004U
   0  22F303FD  JMP  -3 if IN3 == 0
   1  00D00000  .word 0x00D00000  ; no instruction: WAIT.src: no WaitSrc has code 208
   2  01EA0004  WAIT IN10 == 1 hold 4
1 of 3 words is no instruction
```

`dis` 打印的每一行，原样交给汇编器，得到的都是同一个字。

| 退出码 | 含义 |
| --- | --- |
| 0 | 成功 |
| 10 | 源文件有错误、读不了，或生成的文件写不了；`dis` 遇到了不是指令的字 |
| 2 | 用法错误：选项不对，文件名不是主干合规的 `<主干>.pasm`，字不是十六进制 |

## 汇编语言

### 行

**一行最多一条指令，写法就是反汇编打印的写法。** 一行是下面之一：

- 一条指令：`SET  X = X + 1`；
- 一个原始的字：`.word 0x0000ABCD`，32 位的值 `0..0xFFFFFFFF`，用于指令覆盖不到的编码或数据；
- 一个常数：`NAME = 表达式`；
- 空行，或只有注释。

标号 `name:` 可以写在指令行或 `.word` 行的开头，也可以单独占一行，它的值是后面那个字的地址。一行最多一个标号，标号后面不能在同一行定义常数。最后一个字之后的标号是错误，因为它不指向任何字。注释从 `;` 或 `//` 到行尾。

源文件按 UTF-8 读，可以带字节顺序标记（BOM），换行符不限。一个字都没有的程序是错误。

### 名字

名字区分大小写。助记符、寄存器名和 `IN3`、`OUT0_H` 这类操作数名按反汇编的写法大写。标号和常数不能用这些名字，也不能用关键字（`if`、`hold`、`shift`、`in`、`out`、`TCM`），也不能重复定义。保留的操作数名是整族的：任何 `INn`、`EVTn`、`TRIGn`、`PAn`、`TCMn` 以及 `OUTn_H` / `_L` / `_R`，不论编号是多少。

标号和常数都可以在定义它的那一行之前使用。用自己定义自己的常数是错误。

只差大小写的两个标号（`loop` 和 `Loop`），以及任何大小写的标号 `words`，会得到同一个 C 宏，都是错误。

### 数和表达式

凡是写数的地方都可以写表达式。表达式由下面这些组成：

- 数：十进制（`100`）、十六进制（`0x64`）或二进制（`0b1100100`）。十进制数不以 `0` 开头（C 会把 `010` 读成八进制），也没有 `U` 后缀；
- 常数和标号，标号代表它的地址；
- 运算符，优先级与 C 相同，从高到低：一元 `-` `+` `~`，然后 `*` `/` `%`，然后 `+` `-`，然后 `<<` `>>`，然后 `&`，然后 `^`，然后 `|`；以及括号。

值是精确的整数：中间结果不截断到 32 位，只有最终的值要放进它所在的字段。`/` 向零取整，`%` 的符号与被除数相同，和 C 一样（`7 / -2` 是 `-3`，`-7 % 2` 是 `-1`）。`~x` 是 `-x - 1`，负数的 `>>` 向负无穷取整。移位次数是 `0..63`；除以零是错误。

### 一个例子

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

第二行体现了 `SET` 的规则：运算符之后的整段是立即数。`ZERO - STEP + 1` 是 `ZERO - (STEP + 1)`，也就是 `ZERO - 6`。

## 指令

下表列出八种指令的所有写法。最后一列的范围就是 `ptm_ins.h` 里各字段的范围。

| 指令 | 写法 | 操作数 |
| --- | --- | --- |
| SET | `SET rd = rn + e`、`SET rd = rn - e` | `rd`、`rn`：任何寄存器。立即数在 `+` 之后是 `e`，在 `-` 之后是 `-e`，必须在 `-32768..32767` 之内：`OP_ADD` 把它当作有符号数 |
| | `SET rd = rn ^ e`、`& e`、`\| e` | `e`：`0..0xFFFF`；`OP_XOR`、`OP_AND`、`OP_OR` |
| | `SET rd = rn << e`、`>> e` | `e`：`0..0xFFFF`；`OP_LSL`、`OP_LSR` |
| | `SET rd = rn NOP e`、`ACCUM e`、`REV32 e`、`REV16 e`、`REV8 e` | `e`：`0..0xFFFF`，不能省略；`OP_NOP`、`OP_ACCUM`、`OP_REV32`、`OP_REV16`、`OP_REV8` |
| JMP | `JMP target if condition hold d` | `target` 见下文。`if condition` 和 `hold d` 可以省略；没有 `if` 时无条件跳转（`if ZERO == ZERO`）。`d`：`0..63` |
| WAIT | `WAIT source == p hold d` | 两部分都可以省略。`source`：`TRIG0..TRIG127`（编码 n，即芯片 `ptm.h` 的 `PTM_TRIG_*`）、`PA00..PA79`、`OEMPTY`、`OFULL`、`IEMPTY`、`IFULL`、`IN0..IN15`、`EVT0..EVT15`（`WAIT_*` 宏）。`p`：`0..1`。`d`：`0..65535`。没有条件时，`WAIT` 就是 `WAIT TRIG0 == 0`，即 `PTM_WAIT(0, 0, d)` 那种纯延时 |
| IO | `IO shift out n, o1, o2 hold d`、`IO shift in n, o1, o2 hold d` | 每一部分都可以省略，写出的部分保持这个顺序。`shift out n` 是 `IO_PUSHn`，`shift in n` 是 `IO_PULLn`，`n`：`0..16`；省略时是 `shift out 0`。`o1`、`o2`：`NOP`（`IO_NOP`）或 `OUTc_R`、`OUTc_L`、`OUTc_H`（`IO_OUTc_R` 等），`c`：`0..15`；省略时是 `NOP`。`d`：`0..63` |
| LDR | `LDR rd = [base + e]`、`[base - e]` | `rd`：`X`、`Y`、`A`、`B`、`XL`、`XH`、`YL`、`YH`。`base`：`X` 或 `Y`。偏移 `-32768..32767`，总要带符号写：`[X + 0]` |
| STR | `STR [base + e] = rn`、`[base - e]` | `rn`：同 LDR 的 `rd`。`base` 和偏移同 LDR |
| LDM | `LDM rd = [addr]` | `rd`：`X` 或 `Y`。`addr`：字节地址，`0..0x7FFFFFFC` 之内 4 的倍数 |
| STM | `STM [addr] = rn` | `rn`：`X` 或 `Y`。`addr` 同 LDM |

寄存器有 `X`、`Y`、`A`、`B`、`XL`、`XH`、`YL`、`YH`、`OS`、`OC`、`OEREV`、`IN`、`FIFO`、`EVTS`、`EVTC`、`ALL1` 和 `ZERO`。`EVTC` 和 `ALL1` 是 `ptm_ins.h` 给编码 14 起的两个名字；反汇编在写寄存器的位置打印 `EVTC`，在读寄存器的位置打印 `ALL1`，汇编器在两种位置都接受这两个名字。

JMP 的**目标**是下面之一：

| 目标 | 含义 | `PTM_JMP` 的 `Tgt` |
| --- | --- | --- |
| `loop` | 标号：汇编器计算从这条 JMP 自身的地址到标号的偏移，必须在 `-127..127` 之内 | 相对偏移 |
| `+3`、`-4`、`+(N * 2)` | 以正负号开头的表达式：偏移本身，`-127..127` | 相对偏移 |
| `TCM3`、`TCM(next)` | 绝对的 TCM 序号 `0..127`；`TCM(表达式)` 可以写任何表达式，包括标号 | `JMP_TCMn` |
| `X`、`Y` | 寄存器里的地址 | `JMP_X`、`JMP_Y` |

不带符号的数或常数作目标（`JMP 3`）是错误，因为它既可以理解成偏移，也可以理解成地址：偏移写 `+3`，地址写 `TCM3`。

JMP 的**条件**是下面之一：

| 条件 | `PTM_JMP` 的 `Cond` |
| --- | --- |
| `rn == rm`、`rn != rm` | `JMP_EQ`、`JMP_NEQ` |
| `rn > rm`、`rn < rm` | `JMP_GT`、`JMP_LT` |
| `rn-- == rm`、`rn-- != rm` | `JMP_EQDEC`、`JMP_NEQDEC` |
| `INn == v`，`n`：`0..15` | `JMP_EQCH`，配 `PTM_INn` |
| `EVTn == v`，`n`：`0..15` | `JMP_EQEVT`，配 `PTM_EVTn` |

`rn` 和 `rm` 是寄存器。`v` 是 `0`（寄存器 `ZERO`）、`1`（寄存器 `ALL1`）或任何寄存器。

反汇编会省略取默认值的部分：`hold 0`、`if ZERO == ZERO`、`TRIG0 == 0`、与输出同时出现的 `shift out 0`、为 `NOP` 的第二个输出。汇编器既接受省略的写法，也接受完整的写法，所以 `JMP +0 if ZERO == ZERO` 和 `JMP +0` 是同一个字。

(ptm-asm-errors)=

## 错误

每一个放不进字段的操作数、够不着目标的跳转、没有定义的名字都是错误。一个文件的所有错误一次报完，每行最多一个；有任何错误时一个文件都不写。每条诊断给出文件、行、列、说明、源码行和标在出错部分下面的记号，最后一行给出错误的个数。在 `blink.pasm` 里放进两处错误：

```text
blink.pasm:6:21: error: IO.dly = 99: expected an integer in 0..63
    6 | loop:   IO   OUT0_H hold HALF - 1
      |                     ^~~~~~~~~~~~~
blink.pasm:10:14: error: `lop` is not defined
   10 |         JMP  lop if A-- != ZERO
      |              ^~~
blink.pasm: 2 errors
```

`far.pasm` 里一个跳转的目标标号在 200 个字之后：

```text
far.pasm:3:14: error: JMP to `done` is 200 words away: a relative jump reaches -127..127 words
    3 |         JMP  done
      |              ^~~~
far.pasm: 1 error
```

第一个例子里，`PTM_IO(IO_PUSH0, IO_OUT0_H, IO_NOP, 99)` 会把 35 放进延时字段，编译照样通过。关于操作数取值的说明写成 `<指令>.<字段> = <值>: <允许的值>`；字段名是 `ptm_ins.h` 里宏参数名的小写（`dly`、`imm`、`tgt`、`rm` 等），只有 `base` 例外，它是 LDR 和 STR 的地址寄存器。

一些常见的错误：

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

- `SET X = ZERO + 40000`：`+` 和 `-` 的立即数是有符号的。要放进位模式 `40000`，写 `SET X = ZERO | 40000`。
- `LDM X = [0xDEADBEEF]`：宏只保留地址的第 30..2 位，编码出的是 `0x5EADBEEC`；汇编器只接受能编码的地址。

列按字符数计，一个制表符算一列。

## 与手写宏相比

| | `ptm_ins.h` 的宏 | 汇编器 |
| --- | --- | --- |
| 放不进字段的操作数 | 按字段宽度截断：变成另一条指令，没有警告 | 报错，给出文件、行和列 |
| 跳转偏移 | 自己数，从 JMP 自身的地址算起 | 由标号算出 |
| 结束地址和字数 | 自己数 | 头文件里的 `PTMA_<主干>_<标号>` 和 `PTMA_<主干>_WORDS` |
| 回看程序 | 看 C 源码 | 看清单，任何字都可以用 `sdk.py ptm dis` 看 |
| 指令 | 全部 | 全部，其余的用 `.word` |
| 运行期才算出的操作数 | 可以（宏是 C 表达式） | 不行：所有值在汇编时都已知 |

同样的指令两者给出同样的字：`ptm_io`、`ptm_macro`、`ptm_multi` 三个例程里的指令数组改写成 `.pasm` 文件后，汇编出的字与宏给出的相同。
