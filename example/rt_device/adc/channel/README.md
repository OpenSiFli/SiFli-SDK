# ADC 示例：单通道电压读取与多通道定时触发采样
源码路径：example\rt_device\adc\channel

```{warning}
未验证
```

## 支持的平台
例程可以运行在以下开发板.
* `sf32lb52-lcd_n16r8`（多通道测试板，示例默认单通道）
* sf32lb52-lcd_52d
* `sf32lb57-lcd_n16r16_qspi`（多通道测试板）
* sf32lb58-lcd_n16r64n4

## 概述
本例有两种模式：单通道模式读取电压；多通道模式用定时器更新事件（TRGO）触发 GPADC 扫描，并通过串口报告每秒收到的 GPADC 中断回调次数。

## 多通道定时触发测试

1. 在 `example/rt_device/adc/channel/project` 目录运行 `sdk.py menuconfig --board=sf32lb52-lcd_n16r8`。测试 57x 时，将板名换为 `sf32lb57-lcd_n16r16_qspi`。
2. 进入 `On-chip Peripherals → ADC`，勾选 `Enable GPADC1` 和 `Enable GPADC multi-channel timer sampling`。在 `GPADC timer trigger source` 中选择一个空闲定时器，在 `GPADC timer trigger period (us)` 中设置周期（单位 µs，范围 2–65535）。测试时先选较长的周期，为整组通道的转换留出时间。

   | HCPU 测试板 | 支持的触发源（仅显示空闲项） | 测试配置示例 | 理论触发频率 |
   | --- | --- | --- | --- |
   | `sf32lb52-lcd_n16r8` | GPTIM1、ATIM1、BTIM1 | BTIM1，1000 µs（手动开启多通道；52x 默认单通道） | 1000 Hz |
   | `sf32lb57-lcd_n16r16_qspi` | GPTIM2、BTIM2 | BTIM2，100 µs | 10000 Hz |

   **`sf32lb52-lcd_n16r8`：如果触发源列表只有 ATIM1**，这是因为板级默认配置把 GPTIM1 分给了 PWM T1，把 BTIM1 分给了通用定时器。按要测试的触发源，在 `On-chip Peripherals` 下取消对应选项：

   | 要给 GPADC 使用的 TIM | menuconfig 操作 |
   | --- | --- |
   | GPTIM1 | 在 `PWM` 中取消 `Using PWM T1(corresponds to HW GPTIM1)`（`BSP_USING_PWMT1`）。保持 `Timer → Enable GPTimer1` 关闭；如果曾启用 GPTIM1 输入捕获（`BSP_USING_INPUT_CAPTURE_GPTIM1`），也要关闭。 |
   | BTIM1 | 在 `Timer` 中取消 `Enable BTimer1`（`BSP_USING_BTIM1`）。只关 BTimer1，不要关闭整个 Timer。 |

   返回 `ADC → GPADC timer trigger source`，选择刚释放的 GPTIM1 或 BTIM1；一次只选一个触发源。如果 GPTIM 已被编码器使用，也需要先关闭对应的编码器选项。对于 57x，如果看不到 BTIM2，检查 `On-chip Peripherals → Timer → Enable BTimer2` 是否已关闭。GPADC 使用硬件 TRGO，无需开启 TIM 更新中断。

   多通道演示会将 52x 的 PA28–PA34 或 57x 的 PA28–PA37 切换为模拟输入。测试时不要同时使用复用这些引脚的板载功能或外接模块。
3. 保存配置，用同一板名编译（例如 `scons --board=sf32lb52-lcd_n16r8 -j8`）。检查 `build_<板名>_hcpu/rtconfig.h`；以 52x 的上述配置为例，应有：

   ```c
   #define BSP_GPADC_SUPPORT_MULTI_CH_SAMPLING 1
   #define BSP_GPADC_USE_BTIM1 1
   #define BSP_GPADC_GPTIME_PEROID 1000
   ```

4. 烧录对应板型的固件后，打开串口观察每秒一行的统计。例如，周期设为 1000 µs 时，输出格式如下（示意，非实测值）：

   ```text
   ADC IRQ: 1000/s (1000 in 1000 ms), TIM trigger period (cfg): 1000 us
   ```

   `ADC IRQ` 是按实际统计窗口换算的 **GPADC 回调次数/秒**，不是 TIM 中断次数，也不是各通道采样点数之和。`cfg` 是配置周期，不是测得的周期。若每次触发都完成一组转换并产生一次回调，回调率应接近 `1000000 / 周期(µs)`。可将周期从 1000 µs 改为 2000 µs，重新编译烧录，检查 `cfg` 是否更新、回调率是否从约 1000/s 降至约 500/s。

关闭 `Enable GPADC multi-channel timer sampling` 后重新编译烧录，即可切回下文的单通道电压读取示例。

## 单通道电压读取示例
### 编译和烧录
* 此例程中用到了adc，在采用RT-Thread操作系统，adc外设会虚拟成了一个rt_device来进行读写操作，此时需要确认所在路径下`rtconfig.h`文件中是否包含了下面2个宏：

> #define BSP_USING_ADC 1
> #define BSP_USING_ADC1 1
> #define RT_USING_ADC 1

只有包含了上面三个宏，在`sifli_adc_init`函数中才会通过`rt_hw_adc_register`函数注册`"bat1"`这个`rt_device`，后面该设备才能`rt_device_find`和`rt_device_control`成功。<br>
* 如果缺失上面三个宏，就需要通过`menuconfig`如下命令进行打开  

> sdk.py menuconfig --board=sf32lb52-lcd_n16r8       525开发板
> sdk.py menuconfig --board=sf32lb52-lcd_52d       52d开发板
> sdk.py menuconfig --board=sf32lb58-lcd_n16r64n4       587开发板

如下图，选择GPADC1,保存并退出menuconfig，查看`rtconfig.h`宏是否生成
![alt text](assets/MENUCONFIG_ADC.png)
* 切换到例程project目录，运行scons命令执行编译：

> scons --board=em-'bread nmae' -j8

* 切换到例程`project/build_xx`目录，运行`uart_download.bat`，按提示选择端口即可进行下载：

> build_sf32lb52-lcd_n16r8_hcpu\uart_download.bat

>Uart Download

>please input the serial port num:5

### sf32lb58-lcd_n16r64n4烧录
sf32lb58-lcd_n16r64n4烧录与52系列烧录不同，需要用到J-link进行烧录。将J-link与开发板和pc进行连接
![alt text](assets/connect.png)
在 J-Link Commandekr 中输入'connect'与'?'命令选择对应型号完成连接，连接成功如下图：

![alt text](assets/J-link.png)
连接成功后回到ConEmu输入'build_sf32lb58-lcd_n16r64n4_hcpu\download.bat'进行烧录
### 硬件连接（52系列）
* PA28为ADC1 Channel 0的固定输出IO    
![alt text](assets/SF32LB52_DevKit_ADC.png)
### 硬件连接（587）
* PB34为ADC1 Channel 2的固定输出IO    
![alt text](assets/5872.png)
#### 例程输出结果展示:
* log输出:
```
   SFBL
   Serial:c2,Chip:4,Package:3,Rev:3  Reason:00000080
    \ | /
   - SiFli Corporation
    / | \     build on Nov  5 2024, 2.2.0 build 00000000
    2020 - 2022 Copyright by SiFli team
   mount /dev sucess
   [32m][490] I/drv.rtc: PSCLR=0x80000100 DivAI=128 DivAF=0 B=256
   [0m][32m][516] I/drv.rtc: RTC use LXT RTC_CR=00000001
   [0m][32m][538] I/drv.rtc: Init RTC, wake = 1
   [0m][32m][565] I/drv.audprc: init 00 ADC_PATH_CFG0 0x606
   [0m][32m][587] I/drv.audprc: HAL_AUDPRC_Init res 0
   [0m][32m][608] I/drv.audcodec: HAL_AUDCODEC_Init res 0
   [0m][32m][630] I/TOUCH: Regist touch screen driver, probe=1203bf69 
   [0mcall par CFG1](35bb)
   fc 9, xtal 2000, pll 2051
   call par CFG1(35bb)
   fc 9, xtal 2000, pll 2051
   Start adc demo!
   [0m]msh />[32m][1567] I/adc: rt_adc_read:0,value:20700
   [0m]adc end!
```
日志中的 `value` 单位为 0.1 mV；例如 20700 表示 2070.0 mV（2.070 V）。

#### adc配置流程
* 确保`rtconfig.h`文件中是否包含了下面4个宏：

>#define BSP_USING_ADC 1
>#define BSP_USING_ADC1 1
>#define RT_USING_ADC 1

* 配置ADC1 Channel 0对应的PA28口
```
    \* set pinmux of channel 0 to analog input *\
    HAL_PIN_Set_Analog(PAD_PA28, 1);
```
**注意**  
1. ADC的输入口为固定的IO口，如下图:<br>52芯片ADC CH1-7分布，对应软件配置的Channel0-6,最后一路CH8(Channel 7)，内部已经连接到电池Vbat检测，未映射到外部IO<br>
![alt text](assets/ADC_MAP.png)
1. `HAL_PIN_Set` `HAL_PIN_Set_Analog` 最后一个参数为hcpu/lcpu选择, 1：选择hcpu，0：选择lcpu<br>


* 先后`rt_device_find`,`rt_device_control`分别查找、配置`bat1`设备接口函数，
`rt_adc_ops`中没有定义`rt_device_open`，不执行`rt_device_open`，并不会影响adc功能，只是会影响`list_device`中`bat1`是否显示打开状态
```c
#define ADC_DEV_NAME        "bat1"      /* ADC1的设备，在rt_hw_adc_register函数内已注册，不能随便修改 */
#define ADC_DEV_CHANNEL     0           /* ADC通道选择 PA28固定为CH1(Channel 0) */
//#define REFER_VOLTAGE       330         /* ADC参考电压，52芯片可以选择1v8或者3v3，目前接口没有开放，固定为3V3 */
static rt_device_t s_adc_dev; /* 定义一个rt_device设备 */
static rt_adc_cmd_read_arg_t read_arg;

void adc_example(void)
{
    rt_err_t r;

    /* 把PA28配置为模拟输入IO，并且不能使能内部上下拉 */
    HAL_PIN_Set_Analog(PAD_PA28, 1);

    /* 找到bat1设备，如果没有打开 BSP_USING_ADC1，会找不到设备，出现死机 */
    s_adc_dev = rt_device_find(ADC_DEV_NAME);

    /* 配置采样通道为 channel 0*/
    read_arg.channel = ADC_DEV_CHANNEL;

    r = rt_adc_enable((rt_adc_device_t)s_adc_dev, read_arg.channel);
    
    /* 这个接口会调用 sifli_adc_control 函数,只读取一次,用户可以自行对数据进行处理 */   
    r = rt_device_control(s_adc_dev, RT_ADC_CMD_READ, &read_arg.channel);
    /* log打印的value值，单位为0.1mV，20846等于2084.6mV或者2.0846V  */
    LOG_I("adc channel:%d,value:%d",read_arg.channel,read_arg.value); /* (0.1mV), 20846 is 2084.6mV or 2.0846V */

    /* 这里演示另一种方式进行ADC采样，这个接口会调用到sifli_get_adc_value函数,会进行默认22次平均  */
    rt_uint32_t value = rt_adc_read((rt_adc_device_t)s_adc_dev, ADC_DEV_CHANNEL);
    /* log打印的value值，单位为0.1mV，20700等于2070.0mV或者2.0700V  */
    LOG_I("rt_adc_read:%d,value:%d",read_arg.channel,value); /* (0.1mV), 20700 is 2070mV or 2.070V */

    /* 采样完成后，关闭 adc */
    rt_adc_disable((rt_adc_device_t)s_adc_dev, read_arg.channel);

}
```


## 异常诊断
* 程序运行死机，log如下
```c
   Start adc demo!
   Assertion failed at function:rt_adc_enable, line number:144 ,(dev)
   Previous ISR enable 0
```
原因：  
`BSP_USING_ADC1`没有定义，导致`rt_hw_adc_register`函数没有注册`"bat1"`，`rt_device_find`该设备时Assert死机  
确保`rtconfig.h`文件中包含了下面3个宏：
```c
#define BSP_USING_ADC 1
#define BSP_USING_ADC1 1
#define RT_USING_ADC 1
```
* ADC采样的电压值不对
1. `pin status 28`命令查看对应PA28的IO状态，是不是跟下面一致  
```
     msh />
 TX:pin status 28
    pin status 28
    [32m][372862432] I/TEST.GPIO: PIN 28, FUNC=15, VAL=0, ANA_IN, GPIO_MODE_INPUT, irqhdr=/, arg=/
    [0m]msh />
```
2. `list_device`命令查看`bat1`设备是不是存在，`adc`驱动在没有`rt_device_open`打开`bat1`设备情况下，不影响adc功能
```
    msh />
 TX:list_device
    list_device
    device           type         ref count
    -------- -------------------- ----------
    audcodec Sound Device         0       
    audprc   Sound Device         0       
    rtc      RTC                  0       
    pwm3     Miscellaneous Device 0       
    pwm2     Miscellaneous Device 0       
    touch    Graphic Device       0       
    lcdlight Character Device     0       
    lcd      Graphic Device       0       
    bat1     Miscellaneous Device 0       
    i2c4     I2C Bus              0       
    i2c1     I2C Bus              0       
    spi1     SPI Bus              0       
    lptim1   Timer Device         0       
    btim1    Timer Device         0       
    gptim1   Timer Device         0       
    uart2    Character Device     0       
    uart1    Character Device     2       
    pin      Miscellaneous Device 0       
    msh />
```
3. 检查ADC硬件是否连接正确，ADC采样的通道为固定IO口，不能任意指定，具体CH0-7为哪个IO，参照芯片手册  
4. ADC输入电压范围为0V - 参考电压（52默认为3v3），不能超出输入范围  
* ADC精确度不够
1. ADC校准参数是否获取和使用
2. 分压电阻的精度是否达到要求
3. ADC参考电压是否稳定和是否有过大纹波(具体参考ADC电压参考芯片手册) 


## 参考文档
* EH-SF32LB52X_Pin_config_V1.3.0_20231110.xlsx
* DS0052-SF32LB52x-芯片技术规格书 V0p3.pdf
* [RT-Thread官网](https://www.rt-thread.org/document/site/#/rt-thread-version/rt-thread-standard/programming-manual/device/adc/adc)<br>
https://www.rt-thread.org/document/site/#/rt-thread-version/rt-thread-standard/programming-manual/device/adc/adc
## 更新记录
|版本 |日期   |发布说明 |
|:---|:---|:---|
|0.0.1 |11/2024 |初始版本 |
| | | |
