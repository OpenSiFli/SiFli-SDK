# BT.656 Example (dpi-hdk-lb57e)

Source path: `example/rt_device/bt656`

This example demonstrates the generic BT.656 interface in
`customer/peripherals/camera/bt656`: frames from the ARK7128 decoder (CVBS or
AHD 720P, YUV422) are converted to RGB565 by EPIC and shown on the 1024x600 DPI
panel. It provides two ways to use it:

- `camera stream` / `camera frame`: native preview, no LVGL dependency
  (debugging / capture inspection);
- LVGL video overlay library: two calls, `bt656_video_open()` /
  `bt656_video_close()`, that show the camera full screen and return to whatever
  screen was active before. The demo application (dashboard + shell commands) is
  `bt656_lvgl_switch.c`.

The customer integration guide is **[BT656_LVGL_API.md](BT656_LVGL_API.md)**
(Chinese).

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

msh /> video ui               # LVGL host thread + dashboard
msh /> video open             # bt656_video_open(): full screen video
...
msh /> video close            # bt656_video_close()
msh /> video deinit           # tear the dashboard and LVGL down
```

Expected:

- `camera init` prints `ready: AHD 720P25/30` or `CVBS NTSC/PAL` with
  `signal locked`;
- `camera stream` shows the picture; AHD is scaled to 1024x576 and centered
  with letterboxing;
- the console prints
  `[camera] xx.x fps, yy ms/frame, fail=0, cpu z.z%` every 2 s;
- `video open` shows the picture full screen with an `FPS xx.x` label at the
  top-left; `video close` returns to the dashboard.

## 2. Two Ways to Use It

| | `camera frame` / `camera stream` | LVGL overlay (`bt656_video_open/close`) |
|---|---|---|
| Display path | native EPIC composition into `show_fb` | `lv_image` widget (2 EPIC passes) or `lv_obj` + draw callback (1 pass), see `BT656_VIDEO_FAST_PATH` |
| Dependency | EPIC only, no LVGL | LVGL v9 |
| Extra UI | none (debug only) | customer UI plus full screen video |
| Interface | shell commands | two C calls, see [BT656_LVGL_API.md](BT656_LVGL_API.md) |
| Recommended use | lowest-overhead preview, capture debugging | product UI integration |

`camera frame` and `camera stream` share the same capture and display path; only
the mode name printed by `camera info` differs. `interval_ms` is the minimum
interval between two frames; `0` means full speed.

Default display policy: AHD 1280x720 -> 1024x576 with letterboxing (white bars
in the native path, black bars in LVGL); CVBS 720x240 is shown 1:1 and centered.
Set `SHOW_SCALE_TO_FIT` to `0` in `bt656_show.c` for a 1:1 center crop.

The LVGL picture size is set by `BT656_VIDEO_DISP_W` / `_H` in
`bt656_lvgl.h`: **0 means "the whole screen on that axis"**, so the default
(0/0) fills the panel - the resolution is read at run time and the frame is
scaled onto it. Set explicit pixels to shrink it or to keep a specific aspect
ratio (e.g. 1024/576 for undistorted AHD). X and Y are independent, so the
aspect ratio may change.

The two modes are mutually exclusive: both own the LCDC, and the overlay also
uses both full-screen canvases while the video is open. Run `camera stop` before
`video open`; while the LVGL application runs, `camera snapshot` / `camera
stream` return busy.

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
| `bt656_video_open()` | `buf1_1` | `show_fb` |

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

### 3.4 LVGL Overlay Data Flow (`bt656_video_open` / `_close`)

```text
BT656_VIDEO_FAST_PATH = 0 (default): lv_image, two EPIC passes
bt656_get() borrows a frame (UYVY)
  +-- camera_epic_rgb_inplace(): EPIC converts UYVY -> RGB565 IN PLACE
  |     (both are 2 B/px, so the frame buffer holds either)
  +-- fill lv_image_dsc_t (RGB565) + lv_image_cache_drop() + lv_image_set_src()
  |     + lv_image_set_scale_x/y from BT656_VIDEO_DISP_W/H
  |     +-- LVGL's EPIC draw unit: resample by scale_x/scale_y (independent)
  |         and write the back canvas (show_fb)                       <- pass 2

BT656_VIDEO_FAST_PATH = 1: lv_obj + draw callback, one EPIC pass
bt656_get() borrows a frame (UYVY, content untouched)
  +-- store it + lv_obj_invalidate() (widget size = BT656_VIDEO_DISP_W/H)
  +-- the widget's LV_EVENT_DRAW_MAIN -> video_draw_cb()
  |     +-- camera_epic_blit(canvas, bw, bh, frame, x, y, w, h)
  |           +-- ONE pass: read YUV422, resample, convert to RGB565,
  |               write that window of the back canvas (show_fb)

common:
  +-- lv_refr ends -> draw_buf_flush() (EPIC already waited for)
  +-- ab_lcd_flush() on the last area: clean canvas + set_window + draw_rect()
  +-- lv_display_flush_ready() -> buf_act swap; the next frame uses the other canvas
```

The A/B canvases, the DIRECT render mode and this flush callback only exist
while the video is open: `bt656_video_open()` saves the display fields
(`buf_1/buf_2/buf_act/render_mode/flush_cb/flush_wait_cb`) and
`bt656_video_close()` restores them, so the normal UI keeps the SDK's single
buffer + PARTIAL setup.

If you would rather have one EPIC pass AND an `lv_image`, the SDK would have to be
changed: this LVGL drop cannot take packed YUV422 through its image pipeline.
`lv_color_format_get_bpp(LV_COLOR_FORMAT_UYVY)` has no case (returns 0, so
`img_draw_core()` divides by zero), and even with that patched
`lv_epic_setup_bg_and_output_layer()` builds the output layer from
`lv_img_2_epic_cf(layer->color_format)`, which is not set up for YUV - EPIC then
logs `output cf=0x0` and `wait_gpu_done` asserts. That is why the single-pass mode
uses a plain `lv_obj` instead.

Other notes:

- the widget is a normal LVGL object, so LVGL still owns layout, dirty areas,
  z-order and the draw order; labels are composed on top of it;
- `ab_lcd_flush()` cleans the whole canvas before the base switch, because
  `refr_sync_areas()` copies the previously changed areas into the back buffer
  from the CPU and the FPS label is CPU-drawn too. When CPU is tight, clean only
  the label rectangle plus the synced rectangles, but never omit CPU-written
  pixels;
- one EPIC submission per frame, same as the native preview, and the frame buffer
  is never modified.

## 4. Configuration

### 4.1 Supported Board

`dpi-hdk_lb57eybbn6_n16_qspi` (board code dpi-hdk-lb57e, SF32LB57x HCPU).

### 4.2 Hardware

- ARK7128 video decoder on I2C1 (SCL `PA23` / SDA `PA22`) and DCMI PINMAP0;
- analog source: CVBS (NTSC/PAL) or AHD 720P (25/30 fps) on VIN2;
- 1024x600 DPI panel (on-board).

### 4.3 Software

- SDK environment loaded (`export.ps1` / `export.sh`);
- the LVGL overlay needs LVGL v9: `CONFIG_PKG_USING_LITTLEVGL2RTT=y`,
  `CONFIG_LVGL_V8=y`, `CONFIG_RT_USING_MEMHEAP=y` and the Montserrat fonts;
- `project/proj.conf` already contains this set.

### 4.4 menuconfig

| Item | Location |
|---|---|
| Video input format | `Board Peripherals` -> `Camera` -> `BT.656 Camera` -> `Decoder chip` -> `ARK7128` -> `Video input format` |
| LVGL preview | top-level `BT.656 + LVGL preview demo` |
| LCD / backlight | `project/proj.conf` |
| I2C / DCMI pins | board `bsp_pinmux.c`, `BSP_USING_BT656` block |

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

| Command | Description |
|---|---|
| `camera init` | initialize the decoder, print format and lock state |
| `camera snapshot [loops] [timeout_ms]` | start stream, capture N frames, stop |
| `camera frame [interval_ms]` | continuous preview (same path as stream) |
| `camera stream [interval_ms]` | continuous preview (same path as frame) |
| `camera stop` | stop continuous preview |
| `camera cpu` | print CPU usage over the last ~2 s |
| `camera info` | print format, signal, preview state and CPU |
| `video ui` / `open` / `close` / `deinit` | **customer API**: dashboard / full screen video / back to dashboard / teardown |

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
- Use `camera stream` for continuous preview; use `bt656_video_open()` /
  `bt656_video_close()` when UI is needed (shell: `video open` / `video close`);
- Stop the current mode before switching: `camera stop` or `video close`;
- Switch the LCDC base only after the whole EPIC frame is complete; use
  `epic_sema` (or the user callback), not tile counting and not a fixed delay;
- Keep the 504 tile size for 1:1 YUV422 crops so chroma pairs stay aligned;
- Prefer switching the base in VBI/line-done context. This example switches at
  the flush completion point; if a switch black edge appears, move the switch
  to VBI/line-done instead of guessing with an open-loop delay;
- The overlay cleans the whole canvas every frame. When CPU is tight, clean only
  the FPS label rectangle plus the areas `refr_sync_areas()` copied; the image
  area is already handled by EPIC `gpu_lock`, but never omit CPU-written pixels;
- All lv_*() calls must run on the thread that calls `lv_timer_handler()`; use
  `bt656_lvgl_call()` from other threads.

### 6.2 Do Not

- Do not switch the base before EPIC completes, or the panel may scan a
  half-written canvas;
- Do not wait for `epic_sema` in interrupt context; wait from a thread;
- Do not memcpy between the two canvases; copying into the scanned canvas
  defeats double buffering;
- Do not run `camera snapshot` or `camera stream` while the LVGL application is active;
- Do not convert AHD to an RGB intermediate first; hand the zero-copy
  descriptor to EPIC;
- Do not change the 1:1 YUV tile size from 504 to 505; the next tile would start
  in the middle of a chroma pair and swap U/V for the whole tile;
- Do not write pixels into the canvas being scanned; write the back canvas and
  switch after completion.

## 7. CPU and Memory

### 7.1 CPU Usage

`project/proj.conf` enables:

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

| Use | CVBS | AHD | Location |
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
- `signal: no lock`: verify the source is on VIN2 and the standard matches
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

## 9. Known Limitations

  After 50 consecutive failures the preview thread prints
  `[camera] 50 frames failed (ret=-2), check signal/EPIC` (`-2` is
  `-RT_ETIMEOUT`), then repeats every 50 failures without exiting.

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

### Known Limitations

- AHD buffers live in PSRAM2; the second PSRAM must be populated on the board
  (the linker script already reserves the 4 MB partition);
- The default scaled preview reads the whole 1280×720 (about 1.8 MB) per frame
  before writing the smaller picture, so it uses slightly more PSRAM bandwidth
  than the 1:1 crop; set `SHOW_SCALE_TO_FIT` to `0` to avoid that cost;
- `camera stream` and the LVGL overlay share the LCDC and must not run at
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
