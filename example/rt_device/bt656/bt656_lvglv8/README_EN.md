<<<<<<< HEAD   (538c80 fix(middleware/lvgl): align v9 draw buffers for write-back d)
=======
# BT.656 Example (dpi-hdk-lb57e)

Source path: `example/rt_device/bt656`

This example demonstrates the generic BT.656 interface in
`customer/peripherals/camera/bt656`: frames from the ARK7128 decoder (CVBS or
AHD 720P, YUV422) are converted to RGB565 by EPIC and shown on the 1024x600 DPI
panel. It provides two preview modes:

- `camera stream` / `camera frame`: native preview, no LVGL dependency;
- `camera_lvgl start`: the camera picture is shown as an LVGL image widget, so
  other UI can be composed on top.

## 1. Quick Start

### 1.1 Build

In a shell with the SDK environment loaded:

```bash
cd example/rt_device/bt656/project
scons --board=dpi-hdk_lb57eybbn6_n16_qspi -j8
```

### 1.2 Flash and console

Flash the artifacts under `project/build_dpi-hdk_lb57eybbn6_n16_qspi_hcpu/`.
The console is `uart1` at `1000000` baud.

### 1.3 Minimal check

```text
msh /> camera init
msh /> camera info
msh /> camera stream
...
msh /> camera stop
msh /> camera_lvgl start
...
msh /> camera_lvgl stop
```

Expected:

- `camera init` prints `ready: AHD 720P25/30` or `CVBS NTSC/PAL` with
  `signal locked`;
- `camera stream` shows the picture; AHD is scaled to 1024x576 and centered
  with letterboxing;
- the console prints
  `[camera] xx.x fps, yy ms/frame, fail=0, cpu z.z%` every 2 s;
- `camera_lvgl start` shows the picture as an LVGL image and an `FPS xx.x`
  label appears at the top-left.

- The SDK environment loaded (`export.ps1` / `export.sh`), with `scons` and
  `sdk.py` available;
- Optional: LVGL v8 (`CONFIG_PKG_USING_LITTLEVGL2RTT=y`) and its application
  configuration; required only by the `camera_lvgl` preview, see
  "LVGL Integration Example".

<<<<<<< PATCH SET (cb46fa feat(example/rt_device/bt656): add LVGL preview mode for UI )
<<<<<<< HEAD   (0cd56a fix(board/eh-lb520): use project level ptab for 1MB SiP NOR)
### Configure the Project
=======
## 2. Two Preview Modes

| | `camera frame` / `camera stream` | `camera_lvgl start` |
|---|---|---|
| Display path | native EPIC composition into `show_fb` | LVGL image widget; EPIC into the LVGL canvas |
| Dependency | EPIC only, no LVGL | LVGL v8 |
| Extra UI | none | labels, images and other widgets |
| Recommended use | lowest-overhead preview, capture debugging | UI integration and overlays |

`camera frame` and `camera stream` share the same capture and display path; only
the mode name printed by `camera info` differs. `interval_ms` is the minimum
interval between two frames; `0` means full speed.

Default display policy: AHD 1280x720 -> 1024x576 with letterboxing (white bars
in the native path, black bars in LVGL; the LVGL image widget is 1020x574);
CVBS 720x240 is shown 1:1 and centered. Set `SHOW_SCALE_TO_FIT` to `0` in
`bt656_show.c` for a 1:1 center crop.

The two modes are mutually exclusive: both own the LCDC and the two full-screen
canvases. Run `camera stop` before `camera_lvgl start`; while `camera_lvgl` is
running, `camera snapshot` returns busy.

## 3. Data Flow

### 3.1 Capture Side

```text
ARK7128 -- BT.656 --> DCMI --> frame buffer (YUV422/UYVY)
                                  |
                                  +-- bt656_get() borrows a frame
                                  |
                                  +-- bt656_release() returns it
```

- CVBS NTSC: 720x240 per field, one contiguous allocation holds two fields and a
  circular DMA marks each field with HT/TC;
- CVBS PAL: 720x288 per field, three buffers rotate;
- AHD: 1280x720 per frame, one contiguous allocation holds two frames and a
  circular DMA marks each frame with HT/TC;
- If display is slower than capture, the driver drops new frames (counted in
  `dropped`); memory does not accumulate, so one preview thread is enough;
- Capture always keeps the full 1280x720 (or 720x240) frame; cropping and
  scaling happen on the display side.

### 3.2 Display Model: A/B Canvases + EPIC Completion

This is the core of the stable display:

```text
                 +------------- panel keeps scanning -------------+
                 |                                               |
              front canvas                                    back canvas
                 ^                                               |
                 |                                               v
              LCDC/PTC scan                              EPIC 3x2 tile writes
                 ^                                               |
                 |                                               v
                 +---- set_window + draw_rect <--- completion <--- epic_cplt_callback
                                                       last tile
```

- **Two full-screen RGB565 canvases**: one is scanned by LCDC (front), the other
  is composed by EPIC (back). Roles swap per frame; there is no copy between
  them.
- **The completion marker is the last EPIC tile**:
  `epic_cplt_callback()` calls `gpu_unlock()` and `drv_gpu_release()` when the
  final tile finishes, returning `epic_sema` from 0 to 1, then invokes the user
  callback if one is registered.
- **Switch the base only after the whole frame is complete**: the LCDC layer
  base moves to the back canvas only after the completion marker, so the panel
  never scans a half-written frame.
- **Do not count tiles**: intermediate tiles only start the next tile; they do
  not release the semaphore. Waiting once for `epic_sema` is waiting for the
  whole frame.
- **Do not use a fixed delay as completion**: `epic_cplt_callback` is the real
  completion point; a delay does not prove that the frame is complete.

Canvas ownership in the two modes:

| Mode | front (scanned) | back (composed) |
|---|---|---|
| `camera stream` / `camera frame` | `show_fb` | LVGL `buf1_1` (borrowed when LVGL is not running) |
| `camera_lvgl` | `buf1_1` | `show_fb` |

When the LVGL demo is not built there is no second canvas; `camera stream` keeps
the single `show_fb` canvas and updates it in place.

### 3.3 `camera stream` Data Flow

```text
bt656_get() borrows a frame
  +-- show_render() -> show_blit()
        +-- EPIC: YUV422 -> RGB565, writes the back canvas (show_back)
             +-- 1:1 crop: manual 504x504 tiles, drv_epic_blend() per tile
             +-- scaled: one drv_epic_blend() call, driver splits at 505
  +-- each tile completes -> show_epic_done() releases show_epic_sem
  +-- whole frame complete -> show_swap_target()
        +-- show_lcd_send(back canvas): set_window + draw_rect()
             +-- LCDC base switches to the back canvas
  +-- front/back swap; the next frame writes the other canvas
  +-- bt656_release() returns the frame
```

Key points:

- `show_epic_blend_window()` waits for `show_epic_sem` after submitting, so
  `show_render()` returns only after the whole frame is complete;
- `show_swap_target()` is called only if `show_render()` succeeded;
- `show_lcd_send()` only calls `set_window` and `draw_rect` (base switch); it
  does not copy pixels. EPIC completion is followed by `show_epic_report()`
  invalidating the written rows; `show_canvas_fill()` cleans the white canvas
  during initialization;
- Without a second canvas (for example when LVGL is not built),
  `show_back == show_front` and `show_swap_target()` is a no-op; the preview
  stays single-buffered.

### 3.4 `camera_lvgl` Data Flow

```text
bt656_get() borrows a frame
  +-- fill lv_img_dsc_t (zero copy, points to the YUV frame)
        +-- lv_img_set_src()
             +-- LVGL draw_img() -> EPIC YUV->RGB565
                  +-- writes the LVGL back canvas (show_fb)
  +-- lv_refr: draw_buf_flush()
        +-- draw_ctx->wait_for_finish()
             +-- my_gpu_wait() -> drv_gpu_check_done()
                  +-- waits for epic_sema (last tile done)
  +-- cam_lcd_flush()
        +-- cam_lcd_send(): clean + set_window + draw_rect(back canvas)
  +-- lv_disp_flush_ready()
  +-- buf_act swap; the next frame draws the other canvas
```

Key points:

- `draw_buf_flush()` waits for `epic_sema` **before** calling `flush_cb`, so
  `cam_lcd_flush()` always receives a complete `color_p`;
- `cam_lcd_flush()` switches the base; `lv_disp_flush_ready()` lets LVGL swap
  `buf_act` and start the next frame;
- `direct_mode = 1` lets LVGL draw at absolute screen coordinates into the
  full-screen canvas; with `full_refresh = 0`, only dirty areas are drawn;
- `lv_img_set_src()` invalidates the whole image every frame, so the image area
  of the back canvas is always complete;
- the FPS label is drawn by the CPU, after EPIC completes, and its cache lines
  must be cleaned before the base switch. The current implementation cleans the
  whole canvas; when CPU is tight, clean only the label rectangle, but never
  omit CPU-written pixels.

## 4. Configuration

### 4.1 Supported Board

`dpi-hdk_lb57eybbn6_n16_qspi` (board code dpi-hdk-lb57e, SF32LB57x HCPU).

### 4.2 Hardware

- ARK7128 video decoder on I2C1 (SCL `PA23` / SDA `PA22`) and DCMI PINMAP0;
- analog source: CVBS (NTSC/PAL) or AHD 720P (25/30 fps) on VIN2;
- 1024x600 DPI panel (on-board).

### 4.3 Software

- SDK environment loaded (`export.ps1` / `export.sh`);
- `camera_lvgl` needs LVGL v8: `CONFIG_PKG_USING_LITTLEVGL2RTT=y`,
  `CONFIG_LVGL_V8=y`, `CONFIG_RT_USING_MEMHEAP=y` and the Montserrat fonts;
- `project/proj.conf` already contains this set.

### 4.4 menuconfig
>>>>>>> CHANGE (350f5c feat(example/rt_device/bt656): add LVGL preview mode for UI )
=======
| | `camera frame` / `camera stream` | `camera_lvgl start` |
|---|---|---|
| Display path | native EPIC composition into `show_fb` | LVGL image widget; EPIC into the LVGL canvas |
| Dependency | EPIC only, no LVGL | LVGL v8 |
| Extra UI | none | labels, images and other widgets |
| Recommended use | lowest-overhead preview, capture debugging | UI integration and overlays |

`camera frame` and `camera stream` share the same capture and display path; only
the mode name printed by `camera info` differs. `interval_ms` is the minimum
interval between two frames; `0` means full speed.

Default display policy: AHD 1280x720 -> 1024x576 with letterboxing (white bars
in the native path, black bars in LVGL; the LVGL image widget is 1020x574);
CVBS 720x240 is shown 1:1 and centered. Set `SHOW_SCALE_TO_FIT` to `0` in
`bt656_show.c` for a 1:1 center crop.

The two modes are mutually exclusive: both own the LCDC and the two full-screen
canvases. Run `camera stop` before `camera_lvgl start`; while `camera_lvgl` is
running, `camera snapshot` returns busy.

## 3. Data Flow

### 3.1 Capture Side

```text
ARK7128 -- BT.656 --> DCMI --> frame buffer (YUV422/UYVY)
                                  |
                                  +-- bt656_get() borrows a frame
                                  |
                                  +-- bt656_release() returns it
```

- CVBS NTSC: 720x240 per field, one contiguous allocation holds two fields and a
  circular DMA marks each field with HT/TC;
- CVBS PAL: 720x288 per field, three buffers rotate;
- AHD: 1280x720 per frame, one contiguous allocation holds two frames and a
  circular DMA marks each frame with HT/TC;
- If display is slower than capture, the driver drops new frames (counted in
  `dropped`); memory does not accumulate, so one preview thread is enough;
- Capture always keeps the full 1280x720 (or 720x240) frame; cropping and
  scaling happen on the display side.

### 3.2 Display Model: A/B Canvases + EPIC Completion

This is the core of the stable display:

```text
                 +------------- panel keeps scanning -------------+
                 |                                               |
              front canvas                                    back canvas
                 ^                                               |
                 |                                               v
              LCDC/PTC scan                              EPIC 3x2 tile writes
                 ^                                               |
                 |                                               v
                 +---- set_window + draw_rect <--- completion <--- epic_cplt_callback
                                                       last tile
```

- **Two full-screen RGB565 canvases**: one is scanned by LCDC (front), the other
  is composed by EPIC (back). Roles swap per frame; there is no copy between
  them.
- **The completion marker is the last EPIC tile**:
  `epic_cplt_callback()` calls `gpu_unlock()` and `drv_gpu_release()` when the
  final tile finishes, returning `epic_sema` from 0 to 1, then invokes the user
  callback if one is registered.
- **Switch the base only after the whole frame is complete**: the LCDC layer
  base moves to the back canvas only after the completion marker, so the panel
  never scans a half-written frame.
- **Do not count tiles**: intermediate tiles only start the next tile; they do
  not release the semaphore. Waiting once for `epic_sema` is waiting for the
  whole frame.
- **Do not use a fixed delay as completion**: `epic_cplt_callback` is the real
  completion point; a delay does not prove that the frame is complete.

Canvas ownership in the two modes:

| Mode | front (scanned) | back (composed) |
|---|---|---|
| `camera stream` / `camera frame` | `show_fb` | LVGL `buf1_1` (borrowed when LVGL is not running) |
| `camera_lvgl` | `buf1_1` | `show_fb` |

When the LVGL demo is not built there is no second canvas; `camera stream` keeps
the single `show_fb` canvas and updates it in place.

### 3.3 `camera stream` Data Flow

```text
bt656_get() borrows a frame
  +-- show_render() -> show_blit()
        +-- EPIC: YUV422 -> RGB565, writes the back canvas (show_back)
             +-- 1:1 crop: manual 504x504 tiles, drv_epic_blend() per tile
             +-- scaled: one drv_epic_blend() call, driver splits at 505
  +-- each tile completes -> show_epic_done() releases show_epic_sem
  +-- whole frame complete -> show_swap_target()
        +-- show_lcd_send(back canvas): set_window + draw_rect()
             +-- LCDC base switches to the back canvas
  +-- front/back swap; the next frame writes the other canvas
  +-- bt656_release() returns the frame
```

Key points:

- `show_epic_blend_window()` waits for `show_epic_sem` after submitting, so
  `show_render()` returns only after the whole frame is complete;
- `show_swap_target()` is called only if `show_render()` succeeded;
- `show_lcd_send()` only calls `set_window` and `draw_rect` (base switch); it
  does not copy pixels. EPIC completion is followed by `show_epic_report()`
  invalidating the written rows; `show_canvas_fill()` cleans the white canvas
  during initialization;
- Without a second canvas (for example when LVGL is not built),
  `show_back == show_front` and `show_swap_target()` is a no-op; the preview
  stays single-buffered.

### 3.4 `camera_lvgl` Data Flow

```text
bt656_get() borrows a frame
  +-- fill lv_img_dsc_t (zero copy, points to the YUV frame)
        +-- lv_img_set_src()
             +-- LVGL draw_img() -> EPIC YUV->RGB565
                  +-- writes the LVGL back canvas (show_fb)
  +-- lv_refr: draw_buf_flush()
        +-- draw_ctx->wait_for_finish()
             +-- my_gpu_wait() -> drv_gpu_check_done()
                  +-- waits for epic_sema (last tile done)
  +-- cam_lcd_flush()
        +-- cam_lcd_send(): clean + set_window + draw_rect(back canvas)
  +-- lv_disp_flush_ready()
  +-- buf_act swap; the next frame draws the other canvas
```

Key points:

- `draw_buf_flush()` waits for `epic_sema` **before** calling `flush_cb`, so
  `cam_lcd_flush()` always receives a complete `color_p`;
- `cam_lcd_flush()` switches the base; `lv_disp_flush_ready()` lets LVGL swap
  `buf_act` and start the next frame;
- `direct_mode = 1` lets LVGL draw at absolute screen coordinates into the
  full-screen canvas; with `full_refresh = 0`, only dirty areas are drawn;
- `lv_img_set_src()` invalidates the whole image every frame, so the image area
  of the back canvas is always complete;
- the FPS label is drawn by the CPU, after EPIC completes, and its cache lines
  must be cleaned before the base switch. The current implementation cleans the
  whole canvas; when CPU is tight, clean only the label rectangle, but never
  omit CPU-written pixels.

## 4. Configuration

### 4.1 Supported Board

`dpi-hdk_lb57eybbn6_n16_qspi` (board code dpi-hdk-lb57e, SF32LB57x HCPU).

### 4.2 Hardware

- ARK7128 video decoder on I2C1 (SCL `PA23` / SDA `PA22`) and DCMI PINMAP0;
- analog source: CVBS (NTSC/PAL) or AHD 720P (25/30 fps) on VIN2;
- 1024x600 DPI panel (on-board).

### 4.3 Software

- SDK environment loaded (`export.ps1` / `export.sh`);
- `camera_lvgl` needs LVGL v8: `CONFIG_PKG_USING_LITTLEVGL2RTT=y`,
  `CONFIG_LVGL_V8=y`, `CONFIG_RT_USING_MEMHEAP=y` and the Montserrat fonts;
- `project/proj.conf` already contains this set.

### 4.4 menuconfig
>>>>>>> BASE      (8d7bbc feat(example/rt_device/bt656): add AHD 720P support with sca)

| Item | Location |
|---|---|
<<<<<<< HEAD   (0cd56a fix(board/eh-lb520): use project level ptab for 1MB SiP NOR)
| Video input format (NTSC / PAL / AHD 25 / AHD 30) | `menuconfig` → `Board Peripherals` → `Camera` → `BT.656 Camera` → `Decoder chip` → `ARK7128` → `Video input format` |
| LVGL preview (optional) | Top-level option `BT.656 + LVGL preview demo` (requires `CONFIG_PKG_USING_LITTLEVGL2RTT=y`) |
| LCD model / backlight | `project/proj.conf` |
| I2C / DCMI pins | Configured in the board `bsp_pinmux.c` (`BSP_USING_BT656` block) |
=======
| Video input format | `Board Peripherals` -> `Camera` -> `BT.656 Camera` -> `Decoder chip` -> `ARK7128` -> `Video input format` |
| LVGL preview | top-level `BT.656 + LVGL preview demo` |
| LCD / backlight | `project/proj.conf` |
| I2C / DCMI pins | board `bsp_pinmux.c`, `BSP_USING_BT656` block |
>>>>>>> CHANGE (350f5c feat(example/rt_device/bt656): add LVGL preview mode for UI )

> Select the video format in `Video input format` (menuconfig → `Board
> Peripherals` → `Camera` → `BT.656 Camera` → `Decoder chip` → `ARK7128`).
> `camera_lvgl` does not support AHD (it accepts CVBS only), so do not enable
> the LVGL preview together with AHD.

```bash
cd example/rt_device/bt656/project
sdk.py menuconfig --board=dpi-hdk_lb57eybbn6_n16_qspi
```

## 5. Commands and Output

Boot banner:

```text
===== BT.656 camera demo (dpi-hdk-lb57e) =====
usage:
  camera snapshot [loops] [timeout_ms]  capture & show N frames (default 1, 1000 ms)
  camera frame [interval_ms]            continuous frame mode (default 0 ms)
  camera stream [interval_ms]           continuous stream mode (default 0 ms)
  camera init                           initialize decoder
  camera stop                           stop continuous display
  camera cpu                            print CPU usage (last ~2 s window)
  camera info                           print camera status
```

<<<<<<< HEAD   (0cd56a fix(board/eh-lb520): use project level ptab for 1MB SiP NOR)
After `camera init`, confirm the decoder (`camera info` prints the chip ID it
reads). Only lines starting with `[camera]` are excerpted. The driver also
prints `LOG_I/LOG_W` lines such as `[I/bt656]` and `[I/ark7128.*]`: with the
default configuration `RT_DEBUG=y` (`rtos/rtthread/src/Kconfig`) they are
emitted through rtdbg; if `RT_DEBUG` is disabled in menuconfig they are compiled
out and only the `[camera]` `rt_kprintf` output remains. With
`CONFIG_RT_USING_ULOG=y` they go through ulog instead.

> The output below uses the CVBS configuration; with AHD selected it prints
> `AHD 720P25/30` and `progressive`.

```
msh /> camera init
[camera] ready: CVBS NTSC, signal locked
```

### Commands and Interaction

The camera features are provided by the `camera` command; the LVGL preview has
its own `camera_lvgl` command:

=======
>>>>>>> CHANGE (350f5c feat(example/rt_device/bt656): add LVGL preview mode for UI )
| Command | Description |
|---|---|
| `camera init` | initialize the decoder, print format and lock state |
| `camera snapshot [loops] [timeout_ms]` | start stream, capture N frames, stop |
| `camera frame [interval_ms]` | continuous preview (same path as stream) |
| `camera stream [interval_ms]` | continuous preview (same path as frame) |
| `camera stop` | stop continuous preview |
| `camera cpu` | print CPU usage over the last ~2 s |
| `camera info` | print format, signal, preview state and CPU |
| `camera_lvgl start` / `stop` | LVGL image preview (LVGL demo must be enabled) |

Example:

```text
msh /> camera init
[camera] ready: CVBS NTSC, signal locked

msh /> camera info
[camera] format : CVBS NTSC (720x240, stride 1440, interlaced field)
[camera] signal : locked (chip id 0x7128)
[camera] stats  : captured=120, dropped=0, errors=0
[camera] preview: running, mode=frame, captured=120, failed=0
[camera] cpu    : 45.2% (last ~2 s window)

msh /> camera stop
[camera] stopped

msh /> camera stream
[camera] 29.1 fps, 34 ms/frame, fail=0, cpu 45.2%
```

For AHD, `format` is
`AHD 720P25/30 (1280x720, stride 2560, progressive)`.

## 6. Notes

### 6.1 Recommended

- Run `camera init` and confirm `signal locked` before starting a preview;
- Use `camera stream` for continuous preview; use `camera_lvgl` when UI is
  needed;
- Stop the current mode before switching: `camera stop` or `camera_lvgl stop`;
- Switch the LCDC base only after the whole EPIC frame is complete; use
  `epic_sema` (or the user callback), not tile counting and not a fixed delay;
- Keep the 504 tile size for 1:1 YUV422 crops so chroma pairs stay aligned;
- Prefer switching the base in VBI/line-done context. This example switches at
  the flush completion point; if a switch black edge appears, move the switch
  to VBI/line-done instead of guessing with an open-loop delay;
- The LVGL path currently cleans the whole canvas every frame. When CPU is
  tight, clean only the FPS label rectangle; the image area is already handled
  by EPIC `gpu_lock`, but never omit CPU-written pixels.

### 6.2 Do Not

<<<<<<< HEAD   (0cd56a fix(board/eh-lb520): use project level ptab for 1MB SiP NOR)
| | snapshot | frame | stream |
|---|---|---|---|
| Trigger | `camera snapshot` | `camera frame` | `camera stream` |
| DCMI | one `bt656_start()` | same | same |
| Completion criterion | CVBS: GPDMA transfer complete; AHD: HT/TC of the circular DMA | same | same |
| End | `bt656_stop()` after N frames | `camera stop` | `camera stop` |
| Use case | still capture / debugging | continuous preview | continuous preview |
=======
- Do not switch the base before EPIC completes, or the panel may scan a
  half-written canvas;
- Do not wait for `epic_sema` in interrupt context; wait from a thread;
- Do not memcpy between the two canvases; copying into the scanned canvas
  defeats double buffering;
- Do not run `camera snapshot` or `camera stream` while `camera_lvgl` is active;
- Do not convert AHD to an RGB intermediate first; hand the zero-copy
  descriptor to EPIC;
- Do not change the 1:1 YUV tile size from 504 to 505; the next tile would start
  in the middle of a chroma pair and swap U/V for the whole tile;
- Do not write pixels into the canvas being scanned; write the back canvas and
  switch after completion.
>>>>>>> CHANGE (350f5c feat(example/rt_device/bt656): add LVGL preview mode for UI )

## 7. CPU and Memory

<<<<<<< PATCH SET (cb46fa feat(example/rt_device/bt656): add LVGL preview mode for UI )
<<<<<<< HEAD   (0cd56a fix(board/eh-lb520): use project level ptab for 1MB SiP NOR)
> Continuous capture has a known fixed horizontal offset issue (first stream
> after reset, camera power cycle, occasional cases after repeated start/stop);
> the driver does not compensate for it yet.
=======
> AHD now uses one contiguous two-frame buffer plus a circular DMA: the
> half-transfer event marks one completed frame and the transfer-complete event
> the next one. The DMA no longer stops/re-arms per frame, which removes the
> vertical scrolling caused by re-aligning every frame. `camera snapshot` reuses
> the same ring (the first boundary is discarded) and no longer depends on a
> single transfer filling exactly one frame.

> If continuous capture shows a **fixed** horizontal/vertical offset, check the
> `ESCR`/`ESUR` codes and masks first (a wrong frame boundary is exactly a fixed
> offset), see section 4.1.1 of [docs/bt656_ahd.md](docs/bt656_ahd.md). Do not bake
> an offset in with `CWSTRT.VST`/`HOFFCNT` or on the display side.
>>>>>>> BASE      (8d7bbc feat(example/rt_device/bt656): add AHD 720P support with sca)

### Display Path

```
DCMI capture (YUV422/UYVY, always the full 1280x720 / stride 2560)
  └─ preview thread: bt656_get() borrows a frame
       └─ EPIC hardware YUV->RGB565 (src total_width=1280)
            └─ show_fb (1024x600; AHD is scaled to 1024x576 centered by default,
               white border when the source is smaller)
                 └─ the panel continuously scans show_fb via LCDC/PTC
       └─ bt656_release() returns the frame
```

- **EPIC only** (`drv_epic_blend`): the CPU YUV->RGB565 conversion and the
  dirty/flush write-back path are gone. If EPIC fails to start or times out, the
  frame is counted as failed, the previous picture stays and an error is logged
  (rate-limited); there is no CPU fallback;
- **Scaled to fit the panel by default**: the `SHOW_SCALE_TO_FIT` macro at the
  top of `bt656_show.c` selects the display policy. With `1` (default) a source
  larger than the panel is scaled down through the EPIC video layer, keeping the
  aspect ratio (AHD 1280x720 -> 1024x576, 12 white rows above and below), so the
  whole picture is visible. With `0` it falls back to the **1:1 centered crop**
  (source `total_width=1280`, visible `width=1024`, `scale_x/scale_y` stay NONE).
  Capture always keeps the full 1280x720 / 1,843,200 B frame;
- The 57x EPIC coordinate limit is 505; the 1:1 crop path splits 1024x600 into
  **504x504** tiles itself (504 is even, which keeps every tile's source address
  aligned to the 4-byte YUV422 chroma pair; 505 starts the next tile in the
  middle of a pair and swaps U/V for that whole tile), calling
  `drv_epic_blend()` once per tile. The scaled path calls `drv_epic_blend()` once
  and lets the driver split it: the HAL turns every split back into a source
  sub-window (the transform is computed in canvas coordinates, and the source x
  origin is re-aligned to an even pixel), so all splits share the same scale
  phase; whether the result is pixel-exact at the seams has to be confirmed on
  hardware;
- Packed YUV input: after `ESS_SWAP` the DCMI delivers **UYVY** for both
  interlaced and progressive input, and the display reads it as
  `EPIC_INPUT_YUV422_PACKED_UYVY` with no byte offset. `bt656_lvgl.c` hands the
  same buffer to LVGL as `LV_IMG_CF_YUV422_PACKED_UYVY`.
- This panel is RAMLESS DPI + line-buffer bypass: `draw_rect` can only cover the
  whole screen, and the PTC state machine keeps scanning the first buffer it was
  given. Therefore the scan start is pointed at `show_fb` once, and afterwards
  only the canvas is updated;
- `RTGRAPHIC_CTRL_SET_BUF_FORMAT(RGB565)` must be called first, otherwise the
  layer format assertion fires.

### LVGL Integration Example (optional)

`src/bt656_lvgl.c` shows how to embed the camera picture in an LVGL UI as an
image widget:

```c
/* lv_timer callback, executed in the LVGL thread */
if (bt656_get(&f, 0) == RT_EOK) {           /* non-blocking */
    dsc.header.cf = LV_IMG_CF_YUV422_PACKED_UYVY;
    dsc.data      = f.data;
    dsc.data_size = (uint32_t)f.stride * f.height;
    lv_img_set_src(cam_img, &dsc);
    if (prev_held_valid) {                   /* return the previous frame */
        bt656_release(&prev_held);
    }
    prev_held = f;
    prev_held_valid = RT_TRUE;
}
```

LVGL v8's YUV422 image format is handed to EPIC by the SDK LVGL GPU driver, so
no CPU color conversion and no `show_fb` are needed. (The example relies on the
LVGL v8 `lv_img_dsc_t` / `lv_timer_create` APIs; v9 does not apply.)

- Call `lv_img_cache_invalidate_src(&dsc)` for every frame: the buffer address
  does not change but its content does, and without invalidation the LVGL image
  cache serves the stale picture;
- Do not call `bt656_release()` right after `lv_img_set_src()`: EPIC is an
  asynchronous DMA engine, so the previous frame is returned on the next update.

Enable it as follows (LVGL needs a complete LVGL application configuration;
turning on the package switch alone is not enough):

```conf
# project/proj.conf -- use example/lvgl_v8_ttf/project/proj.conf as a reference
CONFIG_RT_USING_MEMHEAP=y
CONFIG_PKG_USING_LITTLEVGL2RTT=y
# CONFIG_LV_USING_EXT_RESOURCE_MANAGER is not set
# The SDK LVSF default theme refers to these font sizes (at 1024x600)
CONFIG_LV_FONT_MONTSERRAT_16=y
CONFIG_LV_FONT_MONTSERRAT_20=y
CONFIG_LV_FONT_MONTSERRAT_24=y
CONFIG_LV_FONT_MONTSERRAT_28=y
CONFIG_LV_FONT_MONTSERRAT_36=y
CONFIG_LV_FONT_DEFAULT_MONTSERRAT_16=y
```

> Measured: with only `CONFIG_PKG_USING_LITTLEVGL2RTT=y`, the SDK LVGL
> middleware first fails because `RT_USING_MEMHEAP` is off and `lang_pack.h` is
> missing; after fixing those it fails because `lv_font_montserrat_*` is not
> declared. The combination above covers all three problems.

Then enable the example's own option. It comes from `project/Kconfig.proj` and
depends on `CONFIG_PKG_USING_LITTLEVGL2RTT=y`, so it appears only after LVGL is
enabled:

```bash
cd example/rt_device/bt656/project
sdk.py menuconfig --board=dpi-hdk_lb57eybbn6_n16_qspi
# top-level option: BT.656 + LVGL preview demo
```

```bash
msh /> camera_lvgl start    # full-screen centered display
msh /> camera_lvgl stop
```

Limitations:

- CVBS only (packed UYVY, `stride == 2*width`); AHD buffers still contain
  timing codes and `lv_img_dsc_t` has no stride field, so AHD is not supported;
- This example creates its own LVGL host thread; if your project already has an
  LVGL thread, move the timer part there;
- Do not run it together with `camera stream` (both claim the `lcd` device).

### CPU Usage Measurement

This follows `example/system/cpu_usage_profiler` and uses the SDK CPU Usage
Profiler, which is enabled by default in `project/proj.conf`:
=======
### 7.1 CPU Usage

`project/proj.conf` enables:
>>>>>>> CHANGE (350f5c feat(example/rt_device/bt656): add LVGL preview mode for UI )

```conf
CONFIG_USING_CPU_USAGE_PROFILER=y
CONFIG_CPU_USAGE_METRICS_ENABLED=y
CONFIG_CPU_USAGE_METRICS_PRINT_DIRECTLY=y
```

- `camera cpu`: CPU usage over the last ~2 s;
- `camera info`: CPU usage at the end;
- `camera frame` / `camera stream` statistics include `cpu xx.x%`.

When CPU is tight, reduce the LVGL full-canvas cache clean first; the EPIC path
is dominated by the YUV->RGB composition and one layer switch per frame.

### 7.2 Memory

<<<<<<< HEAD   (0cd56a fix(board/eh-lb520): use project level ptab for 1MB SiP NOR)
### Memory (PSRAM)

<<<<<<< PATCH SET (cb46fa feat(example/rt_device/bt656): add LVGL preview mode for UI )
| Purpose | CVBS NTSC | CVBS PAL | AHD 720P |
=======
| Use | CVBS | AHD | Location |
>>>>>>> CHANGE (350f5c feat(example/rt_device/bt656): add LVGL preview mode for UI )
=======
| Purpose | CVBS | AHD | Location |
>>>>>>> BASE      (8d7bbc feat(example/rt_device/bt656): add AHD 720P support with sca)
|---|---|---|---|
| Stream buffers | NTSC 2 x 345,600 B / PAL 3 x 414,720 B | 2 x 1,843,200 B | PSRAM1 |
| `show_fb` | 1,228,800 B | same | PSRAM2 (`frambuf`) |
| LVGL `buf1_1` | 1,228,800 B | same | PSRAM2 (`frambuf`) |

PSRAM2 holds only the two full-screen canvases, about 2.4 MB. `LV_FB_TWO_*` is
not enabled and `buf1_2` is not allocated. `camera stream` borrows `buf1_1` as
its back canvas when LVGL is not running.

## 8. Troubleshooting

- `camera info` prints `format not configured`: `bt656_init()` has not succeeded;
  run `camera init` first;
- `chip id 0x0000`: I2C cannot read ARK7128; check module power and I2C1
  (`PA22`/`PA23`);
- `signal: no lock`: verify the source is on the channel selected by Kconfig
  `ARK7128_INPUT_SEL` (default VIN2) and the standard matches
  `Video input format`;
- continuous capture timeout: the driver prints
  `no frame in N ms, restart capture` or
  `no frame in N ms, no signal, waiting for source`;
- 50 consecutive preview failures print
  `[camera] 50 captures failed (ret=-2), check signal`; the thread keeps running;
- fixed horizontal/vertical offset: check `ESCR`/`ESUR` values and masks;
  do not hard-code `CWSTRT.VST`/`HOFFCNT` or a display-side offset;
- `dcmi error 0x1/0x2/0x4/0x40`: OVR, FSM/sync, pack size, DMA error; check
  signal, PCLK and DCMI configuration.

<<<<<<< HEAD   (0cd56a fix(board/eh-lb520): use project level ptab for 1MB SiP NOR)
- `camera info` prints `format not configured`: `bt656_init()` has not succeeded
  yet (run `camera init` first; on failure it prints `decoder init failed`);
  `chip id 0x0000` means the chip cannot be read over I2C, so check the module
  power and the I2C1 (`PA22`/`PA23`) wiring.
- `signal` is `no lock`: make sure the analog source is connected to VIN2 and
  its standard matches `Video input format`.
- On capture timeout the driver behaves according to the signal state:
  - signal present but no frames: prints
    `[W/bt656] no frame in N ms, restart capture` (same wording for AHD and
    CVBS), then resets DCMI to restart the stream;
  - no signal: prints `[W/bt656] no frame in N ms, no signal, waiting for
    source` (at most about once per second), does not reset DCMI, and waits
    for the source to come back.
=======
## 9. Known Limitations
>>>>>>> CHANGE (350f5c feat(example/rt_device/bt656): add LVGL preview mode for UI )

  After 50 consecutive failures the preview thread prints
  `[camera] 50 frames failed (ret=-2), check signal/EPIC` (`-2` is
  `-RT_ETIMEOUT`), then repeats every 50 failures without exiting.

<<<<<<< PATCH SET (cb46fa feat(example/rt_device/bt656): add LVGL preview mode for UI )
<<<<<<< HEAD   (0cd56a fix(board/eh-lb520): use project level ptab for 1MB SiP NOR)
=======
### AHD 720P Bring-up Notes

AHD 720P (1280×720) is larger than the 1024×600 panel. The display path scales it
down to 1024×576 centered by default (12 white rows above and below), so the
whole picture is visible; `SHOW_SCALE_TO_FIT 0` in `bt656_show.c` restores the
1:1 center crop to 1024×600 without scaling. Capture uses one contiguous
two-frame buffer plus a circular DMA: HT marks the end of frame 0, TC the end of
frame 1, and the DMA never stops in between, so the frame boundary is a fixed
byte position instead of a per-frame re-alignment (which caused vertical
scrolling). The display either scales through the EPIC video layer
(`scale_x/scale_y`) or reads a 1:1 source window from the full frame
(`total_width=1280`, visible `1024×600`); the CPU color conversion path has been
removed.

AHD is selected through menuconfig's `Video input format`: choose
`AHD 720P 25fps` for a 25 fps source or `AHD 720P 30fps` for 30 fps, then
rebuild.

First bring-up sequence:

1. `camera init`: `signal` must be `locked` and the format must print as
   `AHD 720P30/25`;
2. `camera snapshot`: one frame must return and the picture must be correct
   (not a solid color or slanted lines);
3. `camera stream`: watch `[camera] ... fps` and `dropped`; AHD has only two
   buffers, so frames are dropped/overwritten when display is slower, which is
   accepted by design;
4. repeat `camera stop` / `camera stream`: the picture must never roll or show a
   fixed offset (that is the direct check of the `ESCR`/`ESUR` frame boundary).

If `no frame in 500 ms, restart capture` repeats, check the signal and format
first: `camera info` reporting `signal: locked` means the decoder is locked; if
it is locked but no frame arrives, check the DCMI mode and whether
`frame_bytes` matches the format table.

The driver logs the DCMI error code at most once per second: `dcmi error 0x1`
is an overrun, `0x2` an FSM/sync error, `0x4` a pack size error and `0x40` a DMA
error. `waiting for a valid frame` means nothing was published yet, so the DCMI
is left alone; `re-sync capture` means frames were already flowing, and the
driver resets DCMI and discards the first boundary after the re-sync. Frequent
re-syncs point at PCLK or signal integrity.

>>>>>>> CHANGE (350f5c feat(example/rt_device/bt656): add LVGL preview mode for UI )
=======
### AHD 720P Bring-up Notes

AHD 720P (1280×720) is larger than the 1024×600 panel. The display path scales it
down to 1024×576 centered by default (12 white rows above and below), so the
whole picture is visible; `SHOW_SCALE_TO_FIT 0` in `bt656_show.c` restores the
1:1 center crop to 1024×600 without scaling. Capture uses one contiguous
two-frame buffer plus a circular DMA: HT marks the end of frame 0, TC the end of
frame 1, and the DMA never stops in between, so the frame boundary is a fixed
byte position instead of a per-frame re-alignment (which caused vertical
scrolling). The display either scales through the EPIC video layer
(`scale_x/scale_y`) or reads a 1:1 source window from the full frame
(`total_width=1280`, visible `1024×600`); the CPU color conversion path has been
removed.

AHD is selected through menuconfig's `Video input format`: choose
`AHD 720P 25fps` for a 25 fps source or `AHD 720P 30fps` for 30 fps, then
rebuild.

First bring-up sequence:

1. `camera init`: `signal` must be `locked` and the format must print as
   `AHD 720P30/25`;
2. `camera snapshot`: one frame must return and the picture must be correct
   (not a solid color or slanted lines);
3. `camera stream`: watch `[camera] ... fps` and `dropped`; AHD has only two
   buffers, so frames are dropped/overwritten when display is slower, which is
   accepted by design;
4. repeat `camera stop` / `camera stream`: the picture must never roll or show a
   fixed offset (that is the direct check of the `ESCR`/`ESUR` frame boundary,
   see [docs/bt656_ahd.md](docs/bt656_ahd.md)).

If `no frame in 500 ms, restart capture` repeats, check the signal and format
first: `camera info` reporting `signal: locked` means the decoder is locked; if
it is locked but no frame arrives, check the DCMI mode and whether
`frame_bytes` matches the format table.

The driver logs the DCMI error code at most once per second: `dcmi error 0x1`
is an overrun, `0x2` an FSM/sync error, `0x4` a pack size error and `0x40` a DMA
error. `waiting for a valid frame` means nothing was published yet, so the DCMI
is left alone; `re-sync capture` means frames were already flowing, and the
driver resets DCMI and discards the first boundary after the re-sync. Frequent
re-syncs point at PCLK or signal integrity.

>>>>>>> BASE      (8d7bbc feat(example/rt_device/bt656): add AHD 720P support with sca)
### Known Limitations

- AHD buffers live in PSRAM2; the second PSRAM must be populated on the board
  (the linker script already reserves the 4 MB partition);
- The default scaled preview reads the whole 1280×720 (about 1.8 MB) per frame
  before writing the smaller picture, so it uses slightly more PSRAM bandwidth
  than the 1:1 crop; set `SHOW_SCALE_TO_FIT` to `0` to avoid that cost;
- `camera stream` and `camera_lvgl` share the two canvases and must not run at
  the same time;
- AHD and CVBS NTSC have only two stream buffers; a slow display
  drops/overwrites frames, which is accepted by design;
- The EPIC output limit is 505. The 1:1 path uses 504 tiles; the scaled path is
  split by the driver at 505, and pixel-exact seams must be checked on hardware;
- The base switch runs in the flush path, not in VBI; a switch black edge is
  possible in extreme cases and requires a VBI/line-done hook to remove
  completely;
- The LVGL path supports only packed YUV422 with `stride == 2 * width`
  (CVBS and the current AHD configuration satisfy this); `lv_img_dsc_t` has no
  stride field;
- Insufficient PCLK signal integrity causes occasional code loss (wrong colors,
  missing codes); this is a hardware issue.

## 10. References

- BT.656 driver and board wiring: [`customer/peripherals/camera/bt656/README.md`](../../../customer/peripherals/camera/bt656/README.md)
- CPU usage profiler: [`example/system/cpu_usage_profiler`](../system/cpu_usage_profiler/README.md)
>>>>>>> CHANGE (ecc1f6 feat(peripheral/ark7128): make the input channel a Kconfig o)
