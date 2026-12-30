# Hearthmate Camera Sidecar Firmware (Freenove ESP32-S3-WROOM CAM)

Independent Wi-Fi + MQTT optical/NIR camera sidecar for the **Freenove ESP32-S3-WROOM CAM (`FNK0085`)**.
Captures short ~1–1.5 s bursts of QQVGA (`160×120`) frames every ~10 s (matching the MLX90640 cadence),
crops to the stove glass ROI, downsamples to **32×24**, computes per-pixel **mean intensity** and
**temporal standard deviation (flame flicker)** plus live OV2640 **exposure/gain** and **3-band RGB**
metadata, and publishes compact 3,124-byte little-endian binary packets to MQTT (`burnie/stovelink_cam`).

Also serves a lightweight HTTP aiming & ROI configuration UI at `http://<camera-ip>/`.

## Hardware (`FNK0085`)

- **MCU:** ESP32-S3-WROOM-1, 8 MB Octal PSRAM (`qio_opi`), 8/16 MB Flash (partitioned for 8 MB so both flash sizes work)
- **Camera:** 24-pin DVP OV2640 (`CAMERA_MODEL_ESP32S3_EYE` pinout in [include/camera_pins.h](include/camera_pins.h))
- **Status LED:** WS2812 on GPIO 48 (brief dim boot/error indication; turned off during normal capture to avoid glass reflections)
- **USB-C ports:** Plug into the port labeled **`UART`** (CH343 bridge) for flashing and 115200-baud serial logs.

## Build & Flash (PlatformIO via `uvx`)

No global toolchain install is required if `uv` / `uvx` is installed:

1. Copy credentials template and edit your Wi-Fi / MQTT settings (`include/secrets.h` is gitignored):
   ```bash
   cp camera_firmware/include/secrets.h.example camera_firmware/include/secrets.h
   ```
2. Build firmware:
   ```bash
   cd camera_firmware
   uvx --from platformio pio run -e freenove_esp32_s3_cam
   ```
3. Flash and monitor over the `UART` USB-C port:
   ```bash
   uvx --from platformio pio run -e freenove_esp32_s3_cam -t upload
   uvx --from platformio pio device monitor
   ```
   (Or install PlatformIO persistently with `uv tool install platformio` and run `pio` directly.)

### Running Host Unit Tests

Burst math, ROI cropping, OV2640 gain decoding, and binary packet serialization are tested natively on Linux:

```bash
cd camera_firmware
uvx --from platformio pio test -e native
```

## Aiming & Glass ROI Configuration

Once connected to Wi-Fi, the serial log prints the camera's IP address (`http://<ip>/`):

- **`GET /`** — Interactive aiming UI: drag directly over the stove glass to draw the ROI crop rectangle, view live AEC/AGC/RGB telemetry, and save to NVS.
- **`GET /snapshot`** — Single JPEG frame.
- **`GET /stream`** — Throttled (~4–5 fps) MJPEG stream that yields the camera mutex between frames so MQTT bursts keep running.
- **`GET /api/status`** — Live JSON status (`roi`, `aec_value`, `agc_gain`, `sensor_yavg`, `rgb_bands`, `xclk_hz`, MQTT state).
- **`POST /api/roi?x=..&y=..&w=..&h=..`** — Update and persist ROI in ESP32 NVS (`Preferences`).
- **`POST /api/roi/reset`** — Revert ROI to compile-time defaults in [include/config.h](include/config.h).

## Swapping to the 160° 850 nm (NoIR) 75 mm Ribbon Lens

1. **`CAM_XCLK_FREQ_HZ`** in [include/config.h](include/config.h) already defaults to **`10000000` (10 MHz)** for clean signal integrity on 75 mm ribbons.
2. After plugging in the 160° lens, open `http://<camera-ip>/` and drag a tighter ROI around the stove glass — saved immediately in NVS without recompiling.
3. Optional tuning in [include/config.h](include/config.h) after the 850 nm swap:
   - If the stove glass occupies a small central patch of the 160° FOV, change `CAM_FRAME_SIZE` to `FRAMESIZE_QVGA` (`320×240`) so the cropped ROI still has plenty of source pixels per 32×24 cell.
   - Set `CAM_ENABLE_AWB` to `0` so white-balance channel multipliers stay fixed under narrowband 850 nm light.

## Binary Packet Format (`SLCM` v1, 3,124 bytes, Little-Endian)

| Offset | Size | Type | Field | Notes |
|---:|---:|---|---|---|
| 0 | 4 | `char[4]` | `magic` | `"SLCM"` |
| 4 | 1 | `uint8` | `version` | `1` |
| 5 | 1 | `uint8` | `flags` | bit0=RGB565, bit1=AEC, bit2=AGC, bit3=AWB, bit4=RGB_BANDS |
| 6 | 2 | `uint16` | `header_size` | `52` |
| 8 | 4 | `uint32` | `sequence_id` | Monotonic packet counter |
| 12 | 4 | `uint32` | `timestamp_ms` | Burst end uptime (ms) |
| 16 | 2 | `uint16` | `burst_duration_ms` | Actual burst duration (ms) |
| 18 | 2 | `uint16` | `aec_value` | Live OV2640 Bank1 exposure (`0x45`/`0x10`/`0x04`) |
| 20 | 1 | `uint8` | `agc_gain_raw` | Live OV2640 Bank1 gain (`0x00`) |
| 21 | 1 | `uint8` | `burst_frames` | Frames accumulated in burst (default 12) |
| 22 | 2 | `uint16` | `xclk_mhz_x10` | XCLK in 0.1 MHz units (`100` = 10.0 MHz) |
| 24 | 8 | `4×uint16` | `roi_x,y,w,h` | Active ROI crop in source pixels |
| 32 | 4 | `2×uint16` | `src_w,src_h` | Source frame size (e.g. 160×120 or 320×240) |
| 36 | 2 | `2×uint8` | `out_w,out_h` | Output grid (`32×24`) |
| 38 | 2 | `uint16` | `agc_gain_x100` | Decoded linear AGC gain × 100 (`100`–`3100`) |
| 40 | 9 | `uint8[9]` | `rgb_bands` | `[top, mid, bot] × [R, G, B]` mean (0–255) |
| 49 | 1 | `uint8` | `sensor_yavg` | Live OV2640 Bank1 `0x2F` luminance average |
| 50 | 2 | `uint16` | `reserved` | `0` |
| 52 | 1536 | `768×uint16` | `mean_frame` | 32×24 mean intensity in `0.01` units (`0..25500`) |
| 1588 | 1536 | `768×uint16` | `std_frame` | 32×24 temporal std (flicker) in `0.01` units (`0..25500`) |

### Radiometric Normalization & Exposure Lock

Between bursts, OV2640 AEC and AGC track the full dynamic range from dim coals to roaring flames.
Right before each burst, 3 warm-up frames let AEC/AGC settle, then AEC/AGC are briefly locked for
the ~1.2 s burst (configurable via `CAM_LOCK_EXPOSURE_DURING_BURST`) and immediately re-enabled
afterward. This guarantees that `std_frame` measures pure flame flicker rather than mid-burst
exposure steps, and every frame's relative radiance can be reconstructed as:

```python
relative_radiance = mean_frame / (np.maximum(aec_value, 1) * agc_gain)
```
