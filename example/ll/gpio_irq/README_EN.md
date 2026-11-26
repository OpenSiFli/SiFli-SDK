# LL GPIO IRQ Example

Source path: example/ll/gpio_irq

This is a GPIO interrupt example based on the LL (Low-Level) interface. It periodically toggles the PA41 output in software and configures PA42 as a both-edge interrupt input, demonstrating GPIO interrupt triggering and status reading.

This example uses the SiFli-SDK LL GPIO capability. The absolute-PA-pin helpers are located in the chip-specific `drivers/ll/<chip>/ll_gpio_ex.h` (for example, `drivers/ll/sf32lb52x/ll_gpio_ex.h` and `drivers/ll/sf32lb57x/ll_gpio_ex.h`), including:
- `ll_gpio_pa_set_low()` / `ll_gpio_pa_toggle()`: control the output by absolute PA pin number
- `ll_gpio_pa_config_irq_trigger()`: configure the interrupt trigger type and polarity
- `ll_gpio_pa_enable_irq()` / `ll_gpio_pa_clear_irq_pending()`: interrupt enable and clear
- `ll_gpio_pa_is_irq_pending()` / `ll_gpio_pa_is_input_high()`: query interrupt and input level
- `ll_gpio_pa_is_output_high()`: read the output latch (DOR). For an output pin, read the output latch rather than the input data register (DIR), which only reflects the pin level in input mode

The example also configures the pinmux and electrical attributes of PA41/PA42 with `ll_pinmux_config_pad()` (in `ll_pinmux.h`), and enables the GPIO1 clock with `HAL_RCC_EnableModule(RCC_MOD_GPIO1)`.

This example can be extended for key-press interrupt detection, pulse counting, GPIO event capture, and other applications.

Terminology: LL stands for Low-Level, referring to a lightweight, stateless, header-only driver interface between HAL and the register definitions.

## Usage

The sections below provide only the essential information. For the complete steps to set up SiFli-SDK and build and run a project, refer to the [SiFli-SDK Quick Start](https://docs.sifli.com/projects/sdk/latest/sf32lb52x/quickstart/index.html).

## Supported Development Boards

This example can run on the following development boards:
- sf32lb52-lcd_n16r8
- sf32lb57-lcd_n16r16_qspi

### Hardware Requirements

- One of the development boards listed above
- One jumper wire

The connections are as follows:

| Signal | Pin | Description |
| --- | --- | --- |
| GPIO output | `PA41` | Toggled by the example once per second |
| GPIO input interrupt | `PA42` | Configured for both-edge interrupt |
| Jumper | `PA41` -> `PA42` | Output toggling triggers the input interrupt |

### Software Requirements (Optional)

- No additional software requirements

### Configure the Project

This example runs with the default configuration; no extra menuconfig options are needed. To check the configuration, run the following from the SDK root directory (replace `<board>` with the target board):

```bash
source ./export.sh
cd example/ll/gpio_irq/project
scons --board=<board> --menuconfig
```

From the SDK root directory, build with either of the following commands:

```bash
source ./export.sh
cd example/ll/gpio_irq/project

# SF32LB52x
scons --board=sf32lb52-lcd_n16r8 -j10

# SF32LB57x
scons --board=sf32lb57-lcd_n16r16_qspi -j10
```

## Example Output

If you see the following console output, the example should be running correctly:

```text
LL GPIO IRQ example started.
Please connect PA41 to PA42 with a jumper.
LL GPIO IRQ count=1, out=1, in=1
LL GPIO IRQ count=2, out=0, in=0
```

At runtime, `count` keeps increasing while `out` and `in` alternate with each toggle.

## Troubleshooting

- The interrupt count does not change: make sure `PA41` and `PA42` are properly shorted.
- The output and input levels do not match: check the jumper for a loose connection.
- No log output: make sure the project has been downloaded correctly and view the system log from the serial port.

If you have any technical questions, please file an [issue](https://github.com/OpenSiFli/SiFli-SDK/issues) on GitHub.

## Reference

- [SiFli-SDK Quick Start](https://docs.sifli.com/projects/sdk/latest/sf32lb52x/quickstart/index.html)
