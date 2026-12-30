#pragma once

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <stdint.h>

#include "burst_processor.h"

namespace stovelink_cam {

struct LiveStatus {
    uint16_t src_w;
    uint16_t src_h;
    RoiRect roi;
    uint32_t xclk_hz;
    uint8_t burst_frames;
    uint32_t interval_ms;
    uint32_t sequence_id;
    uint16_t burst_duration_ms;
    uint16_t aec_value;
    uint8_t agc_gain_raw;
    uint16_t agc_gain_x100;
    uint8_t sensor_yavg;
    uint8_t rgb_bands[9];
    bool is_rgb565;
    bool mqtt_connected;
    int32_t wifi_rssi;
    uint32_t uptime_s;
};

using GetStatusFn = LiveStatus (*)();
using SetRoiFn = RoiRect (*)(RoiRect requested);
using ResetRoiFn = RoiRect (*)();

struct WebPreviewConfig {
    uint16_t port;
    SemaphoreHandle_t camera_mutex;
    GetStatusFn get_status;
    SetRoiFn set_roi;
    ResetRoiFn reset_roi;
};

bool start_web_preview_server(const WebPreviewConfig &cfg);
void stop_web_preview_server();

}  // namespace stovelink_cam
