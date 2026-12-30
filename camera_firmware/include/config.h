#pragma once

#include <stdint.h>

// ============================================================================
// Camera Capture & Lens Configuration
// ============================================================================
// Default XCLK = 10 MHz for clean DVP signal integrity on 75 mm OV2640 ribbons
// (upcoming 160 deg 850 nm NoIR lens swap). Can be raised to 16-20 MHz on short
// stock ribbons if desired, though 10 MHz already yields ~10-15 fps at QQVGA.
#ifndef CAM_XCLK_FREQ_HZ
#define CAM_XCLK_FREQ_HZ 10000000
#endif

// Source frame size:
//   FRAMESIZE_QQVGA (160x120) is ideal for stock ~66 deg lens and fast bursts.
//   FRAMESIZE_QVGA  (320x240) can be selected after swapping to the 160 deg lens
//   if the stove glass occupies a small central region of the wide FOV.
#ifndef CAM_FRAME_SIZE
#define CAM_FRAME_SIZE FRAMESIZE_QQVGA
#endif

// Pixel format:
//   1 = PIXFORMAT_RGB565 (luminance Y computed per pixel + 3-band R/G/B summary
//       for distinguishing red coals, yellow flames, and blue EPA secondary burn)
//   0 = PIXFORMAT_GRAYSCALE (pure 8-bit luminance; rgb_bands zeroed)
#ifndef CAM_USE_RGB565
#define CAM_USE_RGB565 1
#endif

// Default glass ROI crop in source-frame pixel coordinates.
// These compile-time defaults are used until overridden via the HTTP preview UI
// (which persists ROI changes in NVS across reboots).
// Default (0, 0, 160, 120) covers the full QQVGA frame.
#ifndef CAM_DEFAULT_ROI_X
#define CAM_DEFAULT_ROI_X 0
#endif
#ifndef CAM_DEFAULT_ROI_Y
#define CAM_DEFAULT_ROI_Y 0
#endif
#ifndef CAM_DEFAULT_ROI_W
#define CAM_DEFAULT_ROI_W 160
#endif
#ifndef CAM_DEFAULT_ROI_H
#define CAM_DEFAULT_ROI_H 120
#endif

// Output grid dimensions (matched to MLX90640 32x24 geometry)
static constexpr uint8_t CAM_OUT_WIDTH = 32;
static constexpr uint8_t CAM_OUT_HEIGHT = 24;

// Sensor orientation (adjust if board is mounted upside down or mirrored)
#ifndef CAM_VFLIP
#define CAM_VFLIP 0
#endif
#ifndef CAM_HMIRROR
#define CAM_HMIRROR 0
#endif

// ============================================================================
// Burst Sampling & Cadence
// ============================================================================
// Target interval between published bursts (ms) — matches MLX90640 ~10 s cadence
#ifndef CAM_PUBLISH_INTERVAL_MS
#define CAM_PUBLISH_INTERVAL_MS 10000
#endif

// Number of QQVGA frames accumulated per burst (~10-15 frames over ~1.0-1.5 s)
#ifndef CAM_BURST_FRAMES
#define CAM_BURST_FRAMES 12
#endif

// Warm-up frames grabbed & discarded before locking exposure for a burst so
// OV2640 AEC/AGC converges to current fire brightness after the idle interval.
#ifndef CAM_WARMUP_FRAMES
#define CAM_WARMUP_FRAMES 3
#endif

// Lock OV2640 AEC/AGC for the ~1.2 s duration of a burst, then immediately
// re-enable auto exposure/gain between bursts. Prevents exposure-stepping steps
// from creating fake temporal std (flicker) while keeping auto-exposure active.
#ifndef CAM_LOCK_EXPOSURE_DURING_BURST
#define CAM_LOCK_EXPOSURE_DURING_BURST 1
#endif

// Auto white balance: useful for visible lens color separation; can be set to 0
// after installing the 850 nm bandpass lens so channel gains stay fixed.
#ifndef CAM_ENABLE_AWB
#define CAM_ENABLE_AWB 1
#endif

// ============================================================================
// Network, MQTT, HTTP Preview & Watchdog
// ============================================================================
#ifndef MQTT_BUFFER_SIZE
#define MQTT_BUFFER_SIZE 4096
#endif

#ifndef MQTT_KEEPALIVE_S
#define MQTT_KEEPALIVE_S 60
#endif

#ifndef HTTP_SERVER_PORT
#define HTTP_SERVER_PORT 80
#endif

#ifndef WIFI_RECONNECT_INTERVAL_MS
#define WIFI_RECONNECT_INTERVAL_MS 5000
#endif

#ifndef MQTT_RECONNECT_INTERVAL_MS
#define MQTT_RECONNECT_INTERVAL_MS 5000
#endif

// Task watchdog timeout (seconds). Must comfortably exceed one burst + MQTT retry.
#ifndef WATCHDOG_TIMEOUT_S
#define WATCHDOG_TIMEOUT_S 30
#endif

// Keep WS2812 off during normal capture so stray LED light doesn't reflect off
// stove glass; blink briefly only during boot or fault states.
#ifndef STATUS_LED_ENABLED
#define STATUS_LED_ENABLED 1
#endif
