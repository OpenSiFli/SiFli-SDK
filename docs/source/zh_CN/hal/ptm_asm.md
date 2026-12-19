# PTM 汇编器

汇编器将 `.pasm` 文件转换为 PTM 指令字数组，计算标号偏移并检查操作数范围。在 SF32LB57x 的 HCPU 上，用 [PTM HAL](ptm.md) 配置、装载和启动 PTM 核。如需自动分配寄存器、配置 FIFO 和检查时序，参见 [PTM 语言](ptm_lang.md)。

## 汇编程序

将以下程序保存为 `blink.pasm`。程序让 `OUT0` 输出 1000 个周期的方波，每周期 200 个 PTM 核时钟。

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

在 SDK 根目录执行 `source ./export.sh`，Windows PowerShell 下执行 `. .\export.ps1`。然后在源文件所在目录执行以下命令。

```bash
sdk.py ptm asm blink.pasm -o out
sdk.py ptm dis 0x362F03E7 4C000000 0x25F203FCU
```

`asm` 将三个文件写入 `-o` 或 `--out-dir` 指定的目录，默认为当前目录。

| 文件 | 内容 |
| --- | --- |
| `blink.pasm.c` | 指令字数组 `ptma_blink_code` |
| `blink.pasm.h` | 数组声明、字数 `PTMA_BLINK_WORDS`（7）和从 0 起算的标号下标 `PTMA_BLINK_LOOP`（1）、`PTMA_BLINK_END`（6） |
| `blink.pasm.lst` | 字地址、机器码、指令、源码行号和标号 |

`dis` 的每个参数为 1 到 8 位十六进制数，可带 `0x` 前缀和 `U` 后缀。输出从地址 0 起依次编号。

```text
   0  362F03E7  SET  A = ZERO + 999
   1  4C000000  IO   OUT0_H
   2  25F203FC  JMP  -4 if A-- != ZERO
```

要重新汇编这些字，**只复制指令列**到 `.pasm` 文件，去掉地址和机器码。无法解码的字显示为 `.word 0x...`，注释中会给出原因。此时 `dis` 输出完整清单后返回 10。

## 构建和装载

在应用的 `SConscript` 中加入生成的 C 源文件。该脚本的 `variant_dir` 必须位于构建目录内。

```python
from building import *

env = GetCurrentEnv()
src = Glob('*.c') + env.PtmAsm('blink.pasm')
group = DefineGroup('Applications', src, depend=[''])
Return('group')
```

`env.PtmAsm()` 返回包含生成的 `.c` 节点的列表。三个文件都位于 `variant_dir` 下的 `ptma/`，该目录会自动加入头文件搜索路径。生成 IDE 工程前先执行一次普通编译。

`HAL_PTM_CoreInit()` 成功后，装载数组并用标号设置结束地址。此例将 `OBASE` 设为 0，`OUT0` 对应 `CH0`。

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

调用 `HAL_PTM_CoreStart()` 前，先在板级配置中将引脚复用为 `CH0`。逐次检查返回值。每个核的 TCM 窗口为 16 个字，超出的指令可能占用其他核的窗口。窗口冲突时 HAL 返回 `HAL_ERROR`，向运行中的核装载时返回 `HAL_BUSY`。

## 源文件语法

- 使用 UTF-8 编码，可带 BOM。文件名为 `<stem>.pasm`，其中 `<stem>` 须匹配 `[a-z][a-z0-9_]*`，用来生成 C 符号名。
- 每行最多写一条指令、一个 32 位原始字（`.word 0x0000ABCD`）或一个常量定义（`HALF = 100`）。注释以 `;` 或 `//` 开头。程序至少生成一个字。
- 标号（如 `loop:`）指向下一个字，可独占一行，也可写在该字前。标号和常量均可先引用后定义。常量不能循环引用，只在本文件中有效。
- 名称区分大小写。指令助记符和寄存器名用大写。命名时避开关键字、寄存器名和操作数名。标号要转为大写 C 宏，因此不能使用 `words` 或仅大小写不同的标号。
- 整数可用十进制、`0x` 十六进制、`0b` 二进制。十进制数不能有前导零，文件中的数字不能带 C 后缀 `U`。表达式支持括号和 `+ - ~ * / % << >> & ^ |`，优先级同 C。除法向零取整，移位量为 0 到 63。
- `SET` 将运算符后的整个表达式作为立即数。`ZERO - STEP + 1` 表示 `ZERO - (STEP + 1)`。

## 指令

下表给出 `ptm_ins.h` 的字段编码范围。运行前还要核对芯片的地址映射和触发源。

| 指令 | 操作数 |
| --- | --- |
| `SET rd = rn + e`、`SET rd = rn - e` | 实际相加的有符号数须在 `-32768..32767` 内。 |
| `SET rd = rn op e` | `op` 可为 `^`、`&`、`\|`、`<<`、`>>`、`NOP`、`ACCUM`、`REV32`、`REV16` 或 `REV8`。必须给出 `e`，范围为 `0..0xFFFF`。 |
| `JMP target [if condition] [hold d]` | 默认无条件跳转。跳转发生时额外延时 `d` 拍（`0..63`）。 |
| `WAIT [source == p] [hold d]` | `p` 为 0 或 1，`d` 为 `0..65535`。省略条件时，在 TCM 中延时 `1 + d` 拍。 |
| `IO shift out n, o1, o2 hold d` | `shift in` 或 `shift out`，位数 `n` 为 `0..16`，最多两个输出，`d` 为 `0..63`。各部分均可省略，顺序固定。 |
| `LDR rd = [base + e]`、`STR [base - e] = rn` | 基址为 `X` 或 `Y`。偏移范围 `-32768..32767`，即使为零也要写成 `[X + 0]`。数据寄存器为 `X`、`Y`、`A`、`B`、`XL`、`XH`、`YL` 或 `YH`。 |
| `LDM rd = [addr]`、`STM [addr] = rn` | 数据寄存器为 `X` 或 `Y`，字节地址范围为 `0..0x7FFFFFFC`，按 4 字节对齐。 |

- **寄存器**包括上面的八个数据寄存器及 `OS`、`OC`、`OEREV`、`IN`、`FIFO`、`EVTS`、`EVTC`、`ALL1`、`ZERO`。编码 14 读作 `ALL1`，写作 `EVTC`。
- **跳转目标**可为标号、带符号偏移（`+3`、`-4`）、绝对 TCM 下标（`TCM3` 或 `TCM(loop)`，编码范围为 `0..127`）、`X` 或 `Y`。相对偏移从 `JMP` 自身算起，范围为 `-127..127` 个字。
- **跳转条件**用 `==`、`!=`、`<` 或 `>` 比较两个寄存器。使用 `A--` 或 `B--` 配合 `==` 或 `!=` 可先比较再递减。`IN0..IN15` 和 `EVT0..EVT15` 用 `==` 与 0、1 或寄存器比较。
- **等待源**为 `TRIG0..TRIG127`、`PA00..PA79`、`OEMPTY`、`OFULL`、`IEMPTY`、`IFULL`、`IN0..IN15`、`EVT0..EVT15`。触发源编号见芯片 `ptm.h` 中的 `PTM_TRIG_*`。
- **单脚输出**可写 `NOP` 或 `OUTn_H`、`OUTn_L`、`OUTn_R`（高、低、翻转），`n` 为 `0..15`。

(ptm-asm-errors)=

## 常见错误

汇编出错时，`asm` 标出文件、行号和列号，不生成文件。两个命令成功时返回 0，用法错误返回 2，源文件、输出或解码出错返回 10。

| 错误写法 | 修改方式 |
| --- | --- |
| `SET X = ZERO + 40000` | 该值超出有符号立即数范围，改用 `SET X = ZERO \| 40000`。 |
| `IO OUT0_H hold 99` | 将延时减到 63 拍以内，余下的拍数用 `WAIT` 补齐。 |
| `JMP 3` | 相对跳转写 `JMP +3`，绝对跳转写 `JMP TCM3`。 |
| `JMP +1 if IN3 != 0` | 改为 `JMP +1 if IN3 == 1`。 |
