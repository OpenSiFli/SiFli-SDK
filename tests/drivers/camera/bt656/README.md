# BT.656 Driver Automated Tests

Automated test suite for the BT.656 video capture driver in
`customer/peripherals/camera/bt656/`.

| Test Case | Harness | What it validates | Requirements |
|---|---|---|---|
| `bt656_driver.board` | `unity` | Driver API and capture behavior (device-side assertions) | Board + ARK7128 decoder; stream tests need video source |
| `bt656_driver.capture` | `pytest` | Frame geometry, content, CRC validation, PNG generation, and optional reference-image checks | Console (UART dump) or debug probe (RAM read) |

**Note**: This is a test suite, not a demo. For application usage examples, see
`example/rt_device/bt656/`.

## Hardware Requirements

- **Platform**: SF32LB57X-based board (e.g., `sf32lb57-lcd_n16r16_qspi`)
- **Decoder**: ARK7128 on I2C1
- **Video Format**: CVBS NTSC (720x240) by default in `project/proj.conf`
  - Other formats (CVBS PAL, AHD 720P) can be selected via board-specific `proj.conf` override
- **Console**: UART at 1 Mbaud (for frame dump, default method)
- **Debug Probe** (optional): JLink for RAM-based frame capture

## Quick Start

### Run automated tests

```bash
source ./export.sh  # or . .\export.ps1 on Windows

# Run all tests
sdk.py test run -T tests/drivers/camera/bt656 -p sf32lb57-lcd_n16r16_qspi

# Run only device-side Unity tests (useful for bench bring-up without video source)
sdk.py test run -t bt656_driver.board -p sf32lb57-lcd_n16r16_qspi

# Run only host-side pytest tests
sdk.py test run -t bt656_driver.capture -p sf32lb57-lcd_n16r16_qspi
```

### Manual build (optional)

```bash
cd tests/drivers/camera/bt656/project
scons --board=sf32lb57-lcd_n16r16_qspi -j8
```

## Firmware Test Commands

| Command | Description |
|---|---|
| `bt656test_info` | Display format, chip ID, lock state, and frame counters |
| `bt656test_snapshot` | Capture frame to PSRAM buffer (for probe-based readback) |
| `bt656test_uart_dump [len]` | Dump frame over console as base64 (default method) |
| `bt656test_stress [count]` | Stress test: borrow/return frames (default 100) and report success rate |

**Signal Status:**
- `signal=locked`: Video source connected and synchronized
- `signal=blue_screen`: No video source (decoder outputs fixed blue YUV values)

## Test Output Artifacts

Each test run generates timestamped output with captured frames and logs:

```
test-out/2026-11-30T10-20-07/
└── sf32lb57-lcd_n16r16_qspi/
    └── bt656_driver.capture/
        ├── device.log                        # Console transcript
        ├── runner.log                        # Test execution log
        ├── frame_0065_720x240_locked.yuv     # Raw UYVY data
        ├── frame_0065_720x240_locked.png     # Decoded image for visual inspection
        └── image_check.json                  # Verdict and diagnostics, or a SKIP record
```

**Frame naming**: `frame_<seq>_<width>x<height>_<signal>.(yuv|png)`
- `signal=locked`: Valid video source
- `signal=blue_screen`: No video source (blue screen pattern)

Place the reference at `imgcheck/imgcheck.png` to enable the reference-image check.
If `imgcheck/` is missing or empty, the capture case records `verdict: SKIP` in
`image_check.json`, logs the reason, and still validates the capture and saves the
YUV and PNG files. If the directory has entries but the configured image is
missing, the check reports an input error.

The check runs after writing the PNG. The first stage validates the image with
camera-health check, then the vision-anomaly stage compares it with
`imgcheck/imgcheck.png`. The final verdict is `PASS`, `FAIL`, `ERROR`, or `SKIP`
and is stored in `image_check.json` together with the reference-image order,
detector diagnostics, and timing. A test can produce a PNG and still fail if the image is
blank, blue-screen-like, or differs from the reference beyond the detector
threshold. The reference image must be a real camera photograph with visible
scene texture and detail. A uniformly black, white, gray, or single-colour image
can fail camera-health because its average brightness, colour balance, or lack of
contrast is treated as an exposure, colour-cast, or obstruction fault, even when
the captured image is identical to the reference.

## Environment Variables

| Variable | Default | Description |
|---|---|---|
| `TEST_OUTPUT_DIR` | `test-out/<timestamp>/...` | Custom output directory for artifacts |
| `BT656_CAPTURE` | `uart` | Capture method: `uart` (console dump) or `probe` (JLink RAM read) |
| `BT656_EXPECTED_GEOMETRY` | `720,240` | Expected frame dimensions (width,height) |
| `BT656_DUMP_TIMEOUT` | Auto (1 Mbaud) | Console dump timeout for non-standard baud rates |

## Running Tests Without Hardware

The YUV decoder and protocol parser can be tested independently without a board:

```bash
# Test YUV to RGB conversion and PNG generation
python -m pytest tests/drivers/camera/bt656/pytest/test_yuv_conversion.py -v

# Test frame dump protocol parsing
python -m pytest tests/drivers/camera/bt656/pytest/test_dump_protocol.py -v
```

These tests use only Python standard library (no numpy, no Pillow) and validate:
- YUV422 to RGB888 conversion correctness
- PNG encoding (IHDR, IDAT, IEND chunks)
- Frame dump protocol parsing and error handling
- CRC validation and corruption detection

## Project Structure

```
tests/drivers/camera/bt656/
├── testcase.yaml                # Test case declarations (unity + pytest)
├── README.md                    # This file
├── RUNBOOK.md                   # Detailed test execution guide
├── src/                         # Device-side Unity tests
│   ├── SConscript              # Build configuration
│   ├── unity_main.c            # Test runner entry point
│   ├── test_bt656_api.c        # API tests (no video source needed)
│   ├── test_bt656_stream.c     # Stream tests (requires video source)
│   └── bt656_test_cmd.c        # MSH test commands
├── project/                     # Build configuration
│   ├── proj.conf               # Video format selection (CVBS NTSC default)
│   └── ...
└── pytest/                      # Host-side Python tests
    ├── test_bt656_capture.py   # Frame capture and validation (needs board)
    ├── test_yuv_conversion.py  # YUV decoder (hardware-free)
    └── test_dump_protocol.py   # Protocol parser (hardware-free)
```

## Expected Test Behavior Without Video Source

When running tests **without a connected camera**:

**✅ Expected to PASS:**
- `test_bt656_api.*` - API behavior tests (11 tests)
- YUV conversion and protocol tests (hardware-free)

**❌ Expected to FAIL (normal behavior):**
- `bt656_stream.signal_locked` - Reports signal not locked (expected)
- `bt656_stream.drop_accounting` - Frame drop counter differs without signal
- Some `bt656_driver.capture` tests - Cannot validate frame content without video

This is **correct behavior** - the tests properly detect the absence of a video signal.

## References

- Driver implementation: `customer/peripherals/camera/bt656/`
- Application example: `example/rt_device/bt656/`
- Automation framework guide: `docs/source/en/app_note/autotest_guide.md`

