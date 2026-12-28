# Dual-Microphone ADC-to-DAC Power Measurement Example

Source directory: example/pm/dual_mic_loopback

### Supported Boards

This example runs on the following board:

- sf32lb57-core_n1

## Overview

Use the serial console to control dual-microphone audio loopback and compare total board current under ordinary WFI and DeepWFI, both with audio off (`idle`) and with loopback active (`run`).

Both ADCs sample synchronously at 16 kHz with 16-bit resolution and a default gain of +30 dB. DMA transfers the audio frames. Once the buffers are prefilled, the CPU averages corresponding samples from the two channels and sends the result to the mono DAC, which has a gain of −9 dB.

## Hardware Connections

**Power off the board before wiring and disconnect any speakers and amplifiers.** Use only an oscilloscope to observe the DAC output.

### Microphone and DAC Pin Connections

| Signal | Board connector | Connection |
|:---|:---|:---|
| ADC1P (PA55) | J2-12 | MIC1 OUT |
| ADC2P (PA10) | J2-18 | MIC2 OUT |
| DACP | J2-14 | Oscilloscope channel 1 probe tip |
| DACN | J2-15 | Oscilloscope channel 2 probe tip |

Connect both probe ground clips to board GND and observe the DAC output on the oscilloscope.

![SF32LB57X wiring](assets/57x_en.png)

### Building and Flashing

Run the following command from the example's `project` directory:

```shell
scons --board=sf32lb57-core_n1 -j8
```

After the build completes, run the download script for the board:

```powershell
build_sf32lb57-core_n1_hcpu\uart_download.bat
```

Enter the serial port number when prompted:

```text
please input the serial port num:x
```

## Example Output

At startup, the application initializes the audio devices, turns off the audio PLL and audio module clocks, and enters `idle` to wait for serial commands.

### Console Log

Querying the default microphone gain after startup produces the following output:

```text
msh />audio_pm gain
MIC target: 30 dB
```

### Serial Commands

| Command | Behavior |
|---|---|
| `audio_pm run` | Restore audio resources and enter `run` after prefill |
| `audio_pm off` | Stop streaming, release the audio PLL and gate audio clocks, then return to `idle` |
| `audio_pm gain` | Show the requested gain for both microphones without reading the hardware |
| `audio_pm gain 12` | Set both inputs to +12 dB. Accepts integers from −60 to +30, e.g. `audio_pm gain -10` |
| `freq_scale 1` | Enable SDK frequency scaling to allow DeepWFI when conditions permit |
| `freq_scale 0` | Disable frequency scaling and return to ordinary WFI |

## Power Measurement Procedure

1. After power-up, leave the board in ordinary WFI mode. Use the PPK2 to measure and record the `idle` current.
2. Run `audio_pm run`. Speak into the microphones and check the DAC waveform on the oscilloscope to verify the audio path. Record the `run` current with the PPK2.
3. Keep loopback running and enter `freq_scale 1`. Record the `run` current with automatic frequency scaling enabled.
4. Enter `audio_pm off` and record the `idle` current with automatic frequency scaling still enabled. Enter `freq_scale 0` to restore ordinary WFI.

The CPU runs at 240 MHz when processing tasks. During DeepWFI, the target HCLK is 4 MHz in `idle` and 48 MHz in `run`.

## Troubleshooting

- **No serial response:** Check the serial port number, baud rate, TX/RX connections, and common ground.
- **No DAC output:** Confirm that you have run `audio_pm run`. Check the power and signal connections for both microphones and the oscilloscope's differential measurement settings.