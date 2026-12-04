# Camera Framework Driver Tests

Automated test suite for the camera framework component in `customer/peripherals/camera/` with external `camera_framework/0.0.1@sifli` package.

Source code path: `tests/drivers/camera/camera_framework`

| Test Case | Harness | What it validates | Requirements |
|---|---|---|---|
| `camera_framework.board` | `unity` | Camera framework API and capture behavior (device-side assertions) | Board + camera sensor (OV2640/GC032A/BF30A2); capture tests need working sensor |
| `camera_framework.capture` | `pytest` | RGB565 frame geometry, transfer CRC, pixel variation, raw/PNG artifacts, and optional reference-image checks | Board + supported camera sensor and UART console |

This directory provides automated camera-framework tests and UART frame inspection.

The suite captures the largest layout it knows how to transfer that the sensor
advertises: **VGA 640x480** on OV2640 and GC032A, falling back to QVGA 320x240
or 240x320 for BF30A2. One VGA RGB565 frame is 614,400 bytes, so the UART dump
carries about 820 KB of base64 text (roughly 10 s at 1 Mbaud). A settings change
restarts the sensor's AEC/AWB, so eight frames are discarded before the one that
leaves the device; without that warm-up the first frame is dark and green.

## Supported Boards

- `dpi-hdk_lb57eybbn6_n16_qspi`
- `sf32lb57-lcd_n16r16_qspi`
- `sf32lb57-lcd_n16r16_dpi`

## Hardware Requirements

- **Platform**: SF32LB57X-based board (e.g., `dpi-hdk_lb57eybbn6_n16_qspi`)
- **Sensor**: OV2640/GC032A/BF30A2 on SCCB (I2C-compatible)
- **Console**: UART at 1 Mbaud
- **Storage**: External NOR flash for photo storage (optional for basic tests)

## Quick Start

### Environment Setup

The camera_framework component is pulled via `sf-pkg.yaml`. Ensure the SDK environment is initialized:

```bash
source ./export.sh  # or . .\export.ps1 on Windows
```

### Run automated tests

```bash
# Run all tests
sdk.py test run -T tests/drivers/camera/camera_framework -p dpi-hdk_lb57eybbn6_n16_qspi

# Run only device-side Unity tests
sdk.py test run -t camera_framework.board -p dpi-hdk_lb57eybbn6_n16_qspi

# Run host-side UART frame validation
sdk.py test run -t camera_framework.capture -p dpi-hdk_lb57eybbn6_n16_qspi
```

### Manual build

```bash
cd tests/drivers/camera/camera_framework/project
scons --board=dpi-hdk_lb57eybbn6_n16_qspi -j8
```

## Firmware Test Commands

| Command | Description |
|---|---|
| `camera_test_info` | Display sensor ID, resolution, and capture status |
| `camera_test_snapshot` | Capture one frame and save to test-out directory |
| `camera_test_stress [count]` | Stress test: capture N frames (default 10) and report success rate |
| `camera_test_uart_dump` | Capture RGB565 and stream a base64 frame over UART |

**Sensor Status:**
- `sensor=detected`: Camera sensor detected and initialized
- `sensor=not_found`: No sensor detected on SCCB bus

## Test Output Artifacts

Each test run generates timestamped output with captured frames and logs:

```
test-out/2026-11-30T10-20-07/
└── dpi-hdk_lb57eybbn6_n16_qspi/
        └── camera_framework.capture/
        ├── device.log                     # Console transcript
        ├── runner.log                     # Test execution log
        ├── camera_frame.rgb565             # Raw RGB565 frame
        ├── camera_frame.png                # Preview decoded high-byte-first
        └── image_check.json                # Verdict and diagnostics, or a SKIP record
```

The `.rgb565` file preserves the bytes received from the sensor and is the
authoritative frame artifact. The PNG preview takes the byte order from the
frame itself (the DVP path is low-byte-first on the boards tested so far);
pin it with `CAMERA_RGB565_ORDER=le|be` when a sensor disagrees.

Place the reference at `../bt656/imgcheck/imgcheck.png` to enable the reference-image
check. If the `imgcheck/` directory is missing or empty, `camera_framework.capture`
records `verdict: SKIP` in `image_check.json`, logs the reason, and still validates
the capture and saves the RGB565 and PNG files. If the directory has entries but
the configured image is missing, the check reports an input error.

After writing the PNG, the check validates the captured image with camera-health,
then runs vision-anomaly with the configured reference image. The result is
`PASS`, `FAIL`, `ERROR`, or `SKIP` and is recorded in `image_check.json` with the
reference-image order, diagnostics, detector version, and elapsed time. PNG generation alone does not make the
capture test pass when the frame is blank, malformed, or visually anomalous. Use
a real camera photograph with scene texture and detail as the reference image.
Uniform black, white, gray, or single-colour images can fail camera-health due to
their average brightness, colour balance, or zero contrast, even when the
captured image matches the reference exactly.

## Expected Test Behavior Without Camera Sensor

When running tests **without a connected camera**:

**Expected to PASS:**
- `test_camera_api_init` - Framework initialization
- `test_camera_api_capabilities` - Capabilities query reports when no sensor is detected
- `test_camera_api_deinit_reinit` - Handle deinitialization and reinitialization

**Expected to be ignored:**
- `test_camera_api_change_settings` - Requires a detected sensor
- `test_camera_capture_basic` and `test_camera_capture_stress_light` - Require a working camera sensor

This is reported as Unity `IGNORE`, not a failed test. The UART pytest case requires a working sensor and will fail if capture cannot start.

## Negative verification

The checks were confirmed to go red, not just green:

- Sizing the capture request to `caps->max_buffer_size` (3,840,000 bytes on
  OV2640 instead of the 153,600-byte QVGA frame) makes both Unity capture cases
  fail with `capture timeout ... req=3840000`, and the pytest case fails with
  `CAM_DUMP err=2 bytes=0 expected=153600`.
- Truncated, corrupted or CRC-mismatched UART payloads raise `DumpError`; the
  byte-order decision and the PNG geometry are covered by offline cases in
  `pytest/test_camera_capture.py`.

## Project Structure

```
tests/drivers/camera/camera_framework/
├── testcase.yaml           # Unity and pytest test declarations
├── README.md               # This file
├── pytest/                 # Host-side RGB565 UART validation
├── src/                    # Device-side Unity tests
│   ├── SConscript          # Build configuration
│   ├── camera_test_buffer.h # Shared frame buffer and size selection
│   ├── unity_main.c        # Test runner entry point
│   ├── test_camera_api.c   # API tests
│   ├── test_camera_capture.c # Capture tests and shared frame buffer
│   └── camera_test_cmd.c   # MSH test commands
└── project/                # Build configuration
    ├── proj.conf          # Project configuration
    ├── sf-pkg.yaml        # External component dependency
    └── sf-pkgs/           # Local camera_framework package cache
```

## References

- Camera framework: External component `camera_framework/0.0.1@sifli`
- SDK camera module: `customer/peripherals/camera/`
- Automation framework guide: `docs/source/en/app_note/autotest_guide.md`
