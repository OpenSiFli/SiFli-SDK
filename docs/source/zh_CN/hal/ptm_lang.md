# PTM 语言

使用 `ptmc` 将 `.ptm` 程序编译为[并行任务机（PTM）](ptm.md)指令。程序可以控制引脚、收发 FIFO 数据、访问内存并检查时序。编译器分配寄存器、计算跳转偏移，生成包含核与 FIFO 配置的 C 装载函数。要逐条编写指令，可使用 [PTM 汇编器](ptm_asm.md)。

```{note}
PTM 语言是实验性功能。生成的代码仅适用于开启 `HAL_PTM_MODULE_ENABLED` 的 SF32LB57x HCPU。请勿同时使用 DPI 无显存屏驱动，PTM HAL 初始化可能复位该驱动的 PTM 程序。
```

## 采集 8 路输入

将以下程序保存为 `cam.ptm`。程序等待 `vsync` 下降沿，随后在 `vsync` 为低、`hsync` 为高时采样 `CH0` 到 `CH7`。CPU 可通过 `frames` 读取帧数。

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

内置函数 `rise(pclk)` 先等低电平，再等高电平。`t` 记录核观察到高电平的时刻。`static_assert` 检查采样是否恰好在 3 拍后开始。每 4 个 8 位样本组成一个 IFIFO 字。

## 检查和编译

在 SDK 根目录执行 `source ./export.sh`，Windows PowerShell 下执行 `. .\export.ps1`。然后在源文件目录执行以下命令。

```bash
sdk.py ptm check cam.ptm
sdk.py ptm build cam.ptm -o out
```

`check` 只检查，不生成文件。`build` 将以下文件写入 `-o` 或 `--out-dir` 指定的目录，默认为当前目录。两个命令均可加 `--dynamic`，在自动生成的场景上交叉比对源码级与指令级两个解释器的执行结果。`sdk.py ptm asm` 和 `sdk.py ptm dis` 的用法见[汇编器指南](ptm_asm.md)。

| 文件 | 内容 |
| --- | --- |
| `cam.ptm.c` | 指令字、`CCR` / `ICR` / `OCR` 配置、`ptmp_cam_load()` 和按需分配的 RAM 缓冲区 |
| `cam.ptm.h` | 装载函数声明，以及核号、寄存器和 FIFO 采样布局常量 |
| `cam.ptm.lst` | 存放位置、寄存器分配、配置、指令字、反汇编、源码行号和拍数 |

### 随 SDK 工程一起编译

在应用的 `SConscript` 中为每个源文件调用一次 `env.PtmProgram()`。脚本的 `variant_dir` 必须位于构建目录内。

```python
from building import *

env = GetCurrentEnv()
src = Glob('*.c') + env.PtmProgram('cam.ptm')
group = DefineGroup('Applications', src, depend=[''])
Return('group')
```

该方法返回包含生成的 C 源文件节点的列表。三个文件都在 `variant_dir` 下的 `ptmc/`，该目录自动加入头文件搜索路径。生成 IDE 工程前、修改 `.ptm` 文件后，先执行一次普通编译。`example/hal/ptm/ptm_lang` 提供了四个无需外接器件的程序。

### 从 C 装载和启动

先在板上配置引脚复用。HAL 会保存核句柄的地址，因此使用静态句柄。装载函数会复位核并清零寄存器，务必在**装载后、启动前**设置导出变量的初值。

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

- 使用 DMA 或 `HAL_PTM_CorePopIFifo()` 及时读取 IFIFO。CPU 收发前用 `HAL_PTM_CoreGetFifoStatus()` 检查状态，不要读取空的 IFIFO 或写入已满的 OFIFO。
- `cam` 持续运行。用 `HAL_PTM_CoreStop()` 停止，再用 `HAL_PTM_CoreDeInit()` 释放核。对于能自行结束的程序，可在轮询模式下用 `HAL_PTM_CoreWaitDone()` 等待完成。
- 装载成功返回 `HAL_OK`，失败返回首个 HAL 错误。空句柄、核号不符或 TCM 分配冲突返回 `HAL_ERROR`。向运行中的核装载纯 TCM 程序返回 `HAL_BUSY`，RAM 程序的装载函数会先停核。

实例名须为合法的 C 标识符。源文件名决定生成的文件名。实例名决定函数名 `ptmp_<instance>_load` 和宏前缀 `PTMP_<INSTANCE>_`。

| 宏后缀 | 用途 |
| --- | --- |
| `CORE`、`TCM_WORDS`、`RAM_WORDS` | 核号和各段指令字数。只有使用 RAM 时才有 `RAM_WORDS`。 |
| `REG_<NAME>` | `pub let` 变量所用的寄存器。运行中读取前，请查看头文件中对更新过程的说明。 |
| `OUT_CHANNELS` | 输出通道掩码，位 `n` 对应 `CHn`。首次输出自动使能该通道，也可用 `HAL_PTM_SetOutputEnable()` 提前使能。 |
| `<RX>_WINDOW_SAMPLES`、`<RX>_WINDOW_MASK` | 一个完整 FIFO 字的样本数和有效位。`<RX>` 为输入移位通道名的大写形式。 |
| `<RX>_SAMPLE_BITS`、`<RX>_SAMPLE_SHIFT(i)` | 样本 `i` 的位宽和最低位位置，从最早的样本开始计数。`cam` 中可用 `(uint8_t)(word >> PTMP_CAM_RX_SAMPLE_SHIFT(i))` 提取样本，`i` 取 0 到 3。 |

## 语法速查

### 文件和绑定

使用 UTF-8 编码，可带 BOM。文件名须匹配 `[A-Za-z0-9_][A-Za-z0-9_.-]*\.ptm`。语句用换行或 `;` 分隔，`//` 开始行注释。整数可用十进制、`0x` 十六进制或 `0b` 二进制，数字间可加下划线。时间以核时钟周期（拍）表示，如 `3cyc`。

文件可包含常量（`const`）、函数（`fn`）和过程（`proc`），必须有且仅有一个实例（`instance`）。下方方括号表示可选项。

```text
proc NAME(PARAM: TYPE, ...) [psc N] [in tcm | in ram] { STATEMENTS }
instance NAME = PROC(PARAM = BINDING, ...) [on core N]
```

- `psc N` 将核频率设为 `hclk / (N + 1)`，`N` 为 0 到 255，默认为 0。`on core N` 指定核 0 到 3，省略时为 `PTM_CORE_ANY`。
- `In<n>` 和 `Out<n>` 绑定到连续的 `n` 个通道，宽度为 1 到 16。`CH8` 表示单脚，`CH[0..8]` 表示 `CH0` 到 `CH7`。`Event` 绑定到 `EVT0..EVT15`。每个事件和同一方向的每个通道只能绑定一次。
- `ShiftIn` 和 `ShiftOut` 使用 `sample` 和 `emit` 传入的引脚，不写进实例绑定。同方向的移位引脚组须从同一通道开始。清单中的 `INn` 和 `OUTn` 分别对应 `CH[(n + IBASE) % 16]` 和 `CH[(n + OBASE) % 16]`。

### 变量和运算

| 声明 | 寄存器 |
| --- | --- |
| `let n: u16 = 0` | `A` 或 `B` |
| `let v: u32` | `X` 或 `Y` |
| `let lo: u16 in XL` | `in` 固定寄存器。只有显式指定的 `u16` 才能使用 `XL`、`XH`、`YL` 或 `YH`。 |
| `pub let frames: u32` | 将寄存器导出给 CPU。只能在 `proc` 最外层声明，限用 `X`、`Y`、`A` 或 `B`。 |

- 过程中的参数、变量和时刻使用不同的名称。局部变量在每条路径上都要先写后读。`pub let` 和移位通道在整个过程中占用各自的寄存器。
- 同一条指令中，旧变量最后一次读取与新变量首次写入只有在等宽时才能共用同一寄存器。`Y` 与 `YL`、`YH` 均重叠，将 `YL` 中的值扩展到 `u32` 时需要空闲的 `X`。
- 变量间可复制或相加（`v = w`、`v += w`、`v = a + b`）。常量运算支持 `+ - & | ^ << >>` 及对应的复合赋值。移位量为 0 到 31。运行时的 `*`、`/`、`%` 要求常量为 2<sup>n</sup>（`n` 为 0 到 31）。常量可在 `*` 的任一侧，但只能在 `/` 或 `%` 的右侧。复杂表达式可先把中间结果存入变量。
- 没有对应运算符的单条 `SET` 内置操作使用调用语法 `dst = op(src)` 或 `dst = op(src, k)`：`nop` 复制 `src`，`accum` 将 `src` 累加到 `dst`，`rev32` / `rev16` / `rev8` 按 32、16 或 8 位分组反转位序（均不读取可选的 16 位立即数 `k`）。
- 每一步计算都按目标位宽截断，`u16` 扩宽时高位补零。要保留 `w + 1` 的高位，先写入 `u32` 变量再右移 16 位。给 `u32` 赋宽常量值（如 `v = 0x12345678`）需要两条指令，CPU 可能读到更新到一半的导出变量。

### 分支、循环和等待

| 语句 | 含义 |
| --- | --- |
| `if c { ... } else if d { ... } else { ... }` | 按条件分支，`else` 分支可省略。 |
| `loop { ... }`、`loop { ... } while c` | 无限循环或每圈结束时判断 `c`。`break` 退出最内层循环，`continue` 进入下一圈，有条件时先判断 `c`。 |
| `repeat n { ... }` | `n` 是 0 到 2³² 的常量，或进入时只读取一次的变量。次数为 0 时跳过循环体。运行时表达式须先赋给变量。 |
| `wait p == 1 hold 2` | 等待输入为高，再延时两拍。可省略 `hold`。 |
| `e.set()`、`(e1, e2).set()` | 置位一个或多个事件。CPU 用 `HAL_PTM_ClearEvent()` 清除。 |

- `if`、`while` 和 `wait` 都能用 `==` 判断单个输入引脚或事件是否为 0 或 1。只有 `wait` 支持 `trigger.GPTIM1_UPDATE` 等触发源（名称取自 `PTM_TRIG_*`）、`pad.PA00` 至 `pad.PA79`，以及 `rx.full`、`rx.empty`、`tx.full`、`tx.empty`。
- `if` 和 `while` 用 `== != < > <= >=` 在两个变量之间或变量和常量之间作无符号比较。`n` 位于 `A` 或 `B` 时，`n-- != 0` 和 `n-- == 0` 先比较旧值，无论是否跳转都递减。
- 无 `else` 的 `if` 可用 `&&`。仅当分支只有一条 `break` 或 `continue` 且无 `else` 时才能用 `||`。`while` 只接受单个比较。若循环体同时有 `break` 和 `continue`，请把两个变量间的 `a <= b` 或 `a >= b` 判断移到循环体内。

### 函数和编译期表达式

`pulse.ptm` 在每个调用点检查脉冲函数的耗时和指令字数。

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

- 函数在调用处展开。参数类型包括 `int`、`cyc`、`bool`、`Reg`（变量）、`In`、`In<n>`、`Out`、`Out<n>`、`ShiftIn`、`ShiftOut` 和 `Event`。函数不能递归、声明 `pub let` 或跳出调用者的循环。
- 以 `wait` 结尾的函数可返回观察到条件成立的时刻（`-> Instant`）。内置函数 `rise(p)` 和 `fall(p)` 分别等待上升沿和下降沿。文件中的同名函数优先。
- 可选的 `! { ... }` 用于检查 `time`（如 `2cyc`、`2cyc..4cyc` 或 `2cyc..`）、`words` 和 `regs`。`regs` 列出函数用到的显式指定寄存器和移位寄存器，省略自动分配的寄存器。
- `const N = 3` 定义常量。编译期值包括有符号 64 位整数、拍数和布尔值。`comptime for i in 0..N { ... }` 按 `i` 从 0 到 `N - 1` 展开，最多 4096 次。`comptime if N > 2 { ... } else { ... }` 只保留选中的分支。

## 引脚、FIFO 和访存

### 每个 `tick` 对应一条指令

在 `spi.ptm` 中，`tx.emit(mosi)` 和 `sck = low` 同时生效。CPU 或 DMA 需要在首次移位前供数，之后每 8 次移位再提供一个字。`dir = Left` 时将待发送字节放在第 31 到 24 位。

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

`tick { ... } hold d` 必须能用一条指令完成，可选的 `hold` 额外延时 `d` 拍。`tick` 外的一条语句可以生成多条指令。

| `tick` 内的操作 | `hold` 上限 |
| --- | --- |
| 空，等效于 `idle (1 + d)` | 65535 |
| 最多一次 `sample` 或 `emit`，最多两个单脚动作（`p = high`、`p = low`、`q[i] = toggle`） | 63 |
| 一次寄存器更新、FIFO 字传输、`rx.clear()`、事件置位或访存 | 0 |

一个 `tick` 中同一通道只能写一次。阻塞移位与单脚动作要分开写。`idle d` 接受 0 到 65536 拍，`wait` 的 `hold` 接受 0 到 65535 拍。延时可用整数或带 `cyc` 的拍数表示。

### 移位通道

- 每个过程最多使用一个 `ShiftIn`（引脚 → `Y` → IFIFO）和一个 `ShiftOut`（OFIFO → `X` → 引脚）。`dir` 取 `Left` 或 `Right`，`push_every` 或 `pop_every` 取 1 到 32 位，`block` 取 `true` 或 `false`。可选的 `extra_shift` 在入队前或出队后沿同一方向额外移位 0 到 31 位，默认为 0。
- `rx.sample(d)` 每次采样相同位宽。右移时输入引脚 0 进入位 31，左移时进入位 0。累计达到阈值后向 IFIFO 写一个字。`rx.clear()` 清空 `Y` 和位计数，丢弃未凑满一个字的样本。不复位就重新启动可能混入上次的样本。仅对完整字使用头文件中的宏，忽略掩码外的位。
- `tx.emit(q)` 每次移出相同位宽，且该位宽必须整除 `pop_every`。右移时输出引脚 0 取位 0，左移时取位 31。`X` 中的位用完后，OFIFO 自动补入下一字。按字收发可写 `v = tx.fifo` 和 `rx.fifo = v`。同一过程中不能既用 `tx.emit(q)` 又读 `tx.fifo`。
- `block = true` 时，数据或空间不足会让核等待。设为 `false` 时，留在 `Y` 中等待入队的完整字可能在下次采样时丢失，直接写入已满 IFIFO 的字也会丢失。及时向 OFIFO 供数，避免欠载时输出不确定。

### 访存

- `v = mem[A]` 和 `mem[A] = v` 读写 32 位字。常量字节地址须小于 `0x80000000` 且按 4 字节对齐。也可用 `mem[base + offset]`，其中基址为 `u32`，字节偏移为有符号 16 位常量。`mem[base]` 的偏移为零。
- 读入 `u16` 时只保留低 16 位，写出 `u16` 时高位补零后写入整个字。这些操作以及 `mem[A] = k`、`mem[A] = mem[B]` 都需要空闲的 `X` 或 `Y`。
- 访存地址须避开 PTM 寄存器、FIFO 和 TCM 地址范围。自行核对运行时计算的地址，禁止覆盖运行中程序的 RAM 缓冲区。

## 时序和存放位置

- `let t = now` 记录下一条指令可开始的时刻。`let t = wait p == 1 hold 2` 记录观察到条件成立的那一拍，早于后续延时。`static_assert(now - t == 3cyc)` 检查所有路径，也可用 `>=` 或 `<=` 检查上下界。记录 `now` 和检查断言都不占指令。
- 清单的 `gap` 记录距上一个可观察动作（引脚、移位、FIFO、事件、访存或等待）的拍数，包含中间指令、跳转和延时。`== k` 表示精确值，`lo..hi` 表示范围，`>= k` 表示下界。`cam.ptm.lst` 中 `rx.sample(d)` 所在行应显示 `== 3`。
- 等待动作按观察到条件成立的那一拍计，可能阻塞的操作按完成拍计，其他动作按指令开始拍计。在 RAM 中，即使整条指令的取指时间较长，阻塞 FIFO 传输完成后也可能只隔一拍就执行引脚动作。
- 程序不超过 16 个字时默认放入 TCM，更长的程序使用生成的 **HPSYS 片上 RAM** 缓冲区。缓冲区位于 PSRAM 或 Flash 时装载返回 `HAL_ERROR`。`in tcm` 强制限制字数，`in ram` 指定使用 RAM。进入 RAM 时需要空闲的 `X` 或 `Y`。
- RAM 取指、访存、等待和阻塞 FIFO 操作的耗时可能没有上界。`==`、`<=` 断言所需的代码段必须连同入口和返回指令一起放入 TCM。请将引脚动作紧接在断言后，并核对 `seg` 和 `gap` 列。若中间有分支，程序可能先返回 RAM。
- 拍数不含输入同步延迟。测量使用 `sf32lb57-lcd_n16r16_dpi`，主要在 `psc 0`、`IBASE = 0` 下进行。关键时序请在目标板核实，尤其是分频器或 `IBASE` 非零、总线繁忙时。

```{warning}
每个 RAM 实例同一时间只装载到一个核。运行中禁止改写寄存器、配置和代码。调用 `HAL_PTM_CoreReset()` 或 `HAL_PTM_CoreDeInit()` **之前**先调用 `HAL_PTM_CoreStop()`。在 RAM 程序运行时直接复位核，可能导致整个 PTM 无法从 RAM 取指，直至模块复位。
```

## 诊断编号

`sdk.py ptm` 会标出错误位置，并尽可能给出修改建议。成功返回 0，用法错误返回 2，编译、解码或文件读写错误返回 10。

- **`E0601`** 对照诊断中的实际拍数范围和断言要求，核对计时起点。将计时起点移到可变延时之后，或在协议允许时改为检查上下界。
- **`E0819`** 将宽常量赋值移到 `tick` 外，或提前准备好数值。一条 `SET` 可以给 `u32` 赋值 `0..0xFFFF` 或 `0xFFFF8000..0xFFFFFFFF`。
- **`E0820` / `E0822`** 缩短变量占用寄存器的时间，去掉不必要的 `in` 限制，或将程序缩到 16 个字以内。为 `repeat`、常量比较和访存预留临时寄存器。

| 编号 | 含义 |
| --- | --- |
| `E0101`、`E0604`、`E0605`、`E0606` | 内部一致性检查失败，请附源文件和完整错误信息反馈。 |
| `E0102` | `break` 或 `continue` 在循环之外 |
| `E0103` | 名字解析不到 |
| `E0104` | 参数、变量或时刻名称重复 |
| `E0105` | 值超出它的取值范围 |
| `E0106` | `pub let` 不在过程的最外层 |
| `E0107` | 实例没有正确绑定过程的形参 |
| `E0108` | 同一方向上有第二个移位通道 |
| `E0201` | 效果放不进一条指令 |
| `E0202` | `hold` 超过指令延时字段的上限 |
| `E0203` | 操作数放不进指令的字段 |
| `E0204` | 机器模型没有定义的运算 |
| `E0301` | 永远不会执行的语句 |
| `E0302` | 没有路径到达的循环条件 |
| `E0303` | 过程没有任何指令 |
| `E0401` | TCM 所需字数超过 16 |
| `E0402` | 跳转目标超出范围 |
| `E0403` | 需要精确时序的代码段无法保留在 TCM |
| `E0501` | 绑定的引脚无法共用同一通道基址 |
| `E0502` | 采样位在进入 FIFO 前丢失 |
| `E0503` | 同一个移位通道上的采样位数不同 |
| `E0504` | 对同一 OFIFO 同时使用 `emit` 和直接读取 |
| `E0505` | 输出位宽不一致，或 `pop_every` 不是位宽的整数倍 |
| `E0601` | 时间断言不成立 |
| `E0602` | 可能停顿的 `tick` 带单脚动作 |
| `E0603` | 同一个 `tick` 里两个效果写同一个通道 |
| `E0607` | 变量在写之前被读 |
| `E0608` | 访问 PTM 自己的地址 |
| `E0701` | 不能开始任何记号的字符 |
| `E0702` | 数字字面量写法错误 |
| `E0703` | 意外的记号 |
| `E0704` | 语句之间没有用 `;` 或换行分隔 |
| `E0801` | 名字没有定义 |
| `E0802` | 名字定义了两次 |
| `E0803` | 名字的种类不符合用法 |
| `E0804` | 编译期算术溢出 |
| `E0805` | 编译期除以零 |
| `E0806` | 编译期的值类型不对或超出范围 |
| `E0807` | 条件不能用于 `wait` 或分支判断 |
| `E0808` | 函数或常量由自身定义 |
| `E0809` | 调用的实参与形参不符 |
| `E0810` | 把没有值的函数当作有值使用 |
| `E0811` | 效果签名不成立 |
| `E0812` | 不支持的语法或时间单位 |
| `E0813` | 变量没有类型，或类型、寄存器无效 |
| `E0814` | `tick` 里的语句不是一条指令 |
| `E0815` | 编译期循环的次数过多 |
| `E0816` | 形参类型无效 |
| `E0817` | 函数里不允许的语句 |
| `E0819` | `tick` 里寄存器更新的常量没有一条 `SET` 能恰好得到 |
| `E0820` | 变量没有空闲的寄存器 |
| `E0821` | 机器做不出的表达式、条件或 `repeat` 次数 |
| `E0822` | 过程放不进 TCM 窗口，也不能放进 RAM |
| `E0823` | 保留字 `reg`、`drop`、`using` |
| `E0901` | 实例的对象不是过程 |
| `E0902` | 绑定与形参不符 |
| `E0903` | 通道或事件超出芯片范围 |
| `E0904` | 绑定宽度与参数宽度不一致 |
| `E0905` | 重复绑定通道或事件 |
| `E0906` | 形参没有绑定 |
| `E0907` | 核不存在 |
| `E0908` | 文件里不是恰好一个实例 |
| `E1001` | 名字不是合法的 C 标识符 |
| `E1002` | `pub let` 放在半个寄存器上 |
| `E1003` | 两个名字在 C 侧是同一个常量 |
