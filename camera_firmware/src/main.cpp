#include <Arduino.h>
#include <Preferences.h>
#include <PubSubClient.h>
#include <WiFi.h>
#include <esp_camera.h>
#include <esp_idf_version.h>
#include <esp_task_wdt.h>

#include <cstring>

#include "burst_processor.h"
#include "camera_pins.h"
#include "config.h"
#include "web_preview.h"

#if !defined(USE_EXAMPLE_SECRETS) && __has_include("secrets.h")
#include "secrets.h"
#else
#warning "Using include/secrets.h.example placeholders. Copy to include/secrets.h before flashing!"
#include "secrets.h.example"
#endif

namespace {

using stovelink_cam::BurstProcessor;
using stovelink_cam::ExposureMeta;
using stovelink_cam::LiveStatus;
using stovelink_cam::RoiRect;

WiFiClient g_wifi_client;
PubSubClient g_mqtt(g_wifi_client);
Preferences g_prefs;

SemaphoreHandle_t g_camera_mutex = nullptr;
portMUX_TYPE g_state_mux = portMUX_INITIALIZER_UNLOCKED;

BurstProcessor g_processor;
uint8_t g_packet_buf[stovelink_cam::PACKET_SIZE];

uint16_t g_src_w = 160;
uint16_t g_src_h = 120;
RoiRect g_roi = {
    CAM_DEFAULT_ROI_X,
    CAM_DEFAULT_ROI_Y,
    CAM_DEFAULT_ROI_W,
    CAM_DEFAULT_ROI_H,
};

uint32_t g_sequence_id = 0;
uint16_t g_last_burst_ms = 0;
ExposureMeta g_last_meta = {};
uint8_t g_last_rgb_bands[9] = {};

unsigned long g_last_wifi_attempt_ms = 0;
unsigned long g_last_mqtt_attempt_ms = 0;
unsigned long g_last_burst_start_ms = 0;
uint32_t g_consecutive_capture_failures = 0;
bool g_web_started = false;

void set_status_led(uint8_t r, uint8_t g, uint8_t b) {
#if STATUS_LED_ENABLED
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    rgbLedWrite(STATUS_LED_GPIO, r, g, b);
#else
    neopixelWrite(STATUS_LED_GPIO, r, g, b);
#endif
#else
    (void)r;
    (void)g;
    (void)b;
#endif
}

void init_watchdog() {
#if ESP_IDF_VERSION_MAJOR >= 5
    esp_task_wdt_config_t wdt_cfg = {
        .timeout_ms = WATCHDOG_TIMEOUT_S * 1000u,
        .idle_core_mask = 0,
        .trigger_panic = true,
    };
    esp_err_t err = esp_task_wdt_reconfigure(&wdt_cfg);
    if (err == ESP_ERR_INVALID_STATE) {
        esp_task_wdt_init(&wdt_cfg);
    }
    esp_task_wdt_add(nullptr);
#else
    esp_task_wdt_init(WATCHDOG_TIMEOUT_S, true);
    esp_task_wdt_add(nullptr);
#endif
}

void feed_watchdog() {
    esp_task_wdt_reset();
}

void load_roi_from_nvs() {
    RoiRect loaded = {
        CAM_DEFAULT_ROI_X,
        CAM_DEFAULT_ROI_Y,
        CAM_DEFAULT_ROI_W,
        CAM_DEFAULT_ROI_H,
    };
    if (g_prefs.begin("stovelink_cam", true)) {
        if (g_prefs.isKey("roi_w") && g_prefs.isKey("roi_h")) {
            loaded.x = g_prefs.getUShort("roi_x", loaded.x);
            loaded.y = g_prefs.getUShort("roi_y", loaded.y);
            loaded.w = g_prefs.getUShort("roi_w", loaded.w);
            loaded.h = g_prefs.getUShort("roi_h", loaded.h);
        }
        g_prefs.end();
    }
    loaded = stovelink_cam::clamp_roi(loaded, g_src_w, g_src_h);
    portENTER_CRITICAL(&g_state_mux);
    g_roi = loaded;
    portEXIT_CRITICAL(&g_state_mux);
    Serial.printf(
        "[ROI] Active crop: x=%u y=%u w=%u h=%u (src %ux%u)\n",
        loaded.x, loaded.y, loaded.w, loaded.h, g_src_w, g_src_h
    );
}

RoiRect set_roi_and_persist(RoiRect requested) {
    RoiRect clamped = stovelink_cam::clamp_roi(requested, g_src_w, g_src_h);
    portENTER_CRITICAL(&g_state_mux);
    g_roi = clamped;
    portEXIT_CRITICAL(&g_state_mux);

    if (g_prefs.begin("stovelink_cam", false)) {
        g_prefs.putUShort("roi_x", clamped.x);
        g_prefs.putUShort("roi_y", clamped.y);
        g_prefs.putUShort("roi_w", clamped.w);
        g_prefs.putUShort("roi_h", clamped.h);
        g_prefs.end();
    }
    Serial.printf(
        "[ROI] Saved to NVS: x=%u y=%u w=%u h=%u\n",
        clamped.x, clamped.y, clamped.w, clamped.h
    );
    return clamped;
}

RoiRect reset_roi_to_default() {
    if (g_prefs.begin("stovelink_cam", false)) {
        g_prefs.remove("roi_x");
        g_prefs.remove("roi_y");
        g_prefs.remove("roi_w");
        g_prefs.remove("roi_h");
        g_prefs.end();
    }
    RoiRect def = stovelink_cam::clamp_roi(
        {CAM_DEFAULT_ROI_X, CAM_DEFAULT_ROI_Y, CAM_DEFAULT_ROI_W, CAM_DEFAULT_ROI_H},
        g_src_w,
        g_src_h
    );
    portENTER_CRITICAL(&g_state_mux);
    g_roi = def;
    portEXIT_CRITICAL(&g_state_mux);
    Serial.printf(
        "[ROI] Reset to defaults: x=%u y=%u w=%u h=%u\n",
        def.x, def.y, def.w, def.h
    );
    return def;
}

LiveStatus get_live_status() {
    LiveStatus s = {};
    portENTER_CRITICAL(&g_state_mux);
    s.src_w = g_src_w;
    s.src_h = g_src_h;
    s.roi = g_roi;
    s.sequence_id = g_sequence_id;
    s.burst_duration_ms = g_last_burst_ms;
    s.aec_value = g_last_meta.aec_value;
    s.agc_gain_raw = g_last_meta.agc_gain_raw;
    s.agc_gain_x100 = stovelink_cam::decode_ov2640_gain_x100(g_last_meta.agc_gain_raw);
    s.sensor_yavg = g_last_meta.sensor_yavg;
    std::memcpy(s.rgb_bands, g_last_rgb_bands, sizeof(s.rgb_bands));
    portEXIT_CRITICAL(&g_state_mux);

    s.xclk_hz = CAM_XCLK_FREQ_HZ;
    s.burst_frames = CAM_BURST_FRAMES;
    s.interval_ms = CAM_PUBLISH_INTERVAL_MS;
    s.is_rgb565 = (CAM_USE_RGB565 != 0);
    s.mqtt_connected = g_mqtt.connected();
    s.wifi_rssi = (WiFi.status() == WL_CONNECTED) ? WiFi.RSSI() : 0;
    s.uptime_s = millis() / 1000u;
    return s;
}

// Read live OV2640 AEC exposure & AGC gain registers directly from Bank 1.
// In esp32-camera's ov2640.c, bit 8 (0x100) selects Sensor Bank 1 through
// read_reg() so the driver's cached reg_bank stays synchronized.
ExposureMeta read_ov2640_exposure_meta(sensor_t *s) {
    ExposureMeta meta = {};
    if (!s || !s->get_reg) {
        return meta;
    }

    int reg45 = s->get_reg(s, 0x100 | 0x45, 0x3F);  // AEC[15:10]
    int reg10 = s->get_reg(s, 0x100 | 0x10, 0xFF);  // AEC[9:2]
    int reg04 = s->get_reg(s, 0x100 | 0x04, 0x03);  // AEC[1:0]
    int gain  = s->get_reg(s, 0x100 | 0x00, 0xFF);  // GAIN
    int yavg  = s->get_reg(s, 0x100 | 0x2F, 0xFF);  // YAVG

    if (reg45 >= 0 && reg10 >= 0 && reg04 >= 0) {
        meta.aec_value = static_cast<uint16_t>(
            ((reg45 & 0x3F) << 10) | ((reg10 & 0xFF) << 2) | (reg04 & 0x03)
        );
    } else {
        meta.aec_value = static_cast<uint16_t>(s->status.aec_value);
    }

    if (gain >= 0) {
        meta.agc_gain_raw = static_cast<uint8_t>(gain & 0xFF);
    } else {
        meta.agc_gain_raw = static_cast<uint8_t>(s->status.agc_gain & 0xFF);
    }

    meta.sensor_yavg = (yavg >= 0) ? static_cast<uint8_t>(yavg & 0xFF) : 0;

    meta.flags = stovelink_cam::FLAG_AEC_ENABLED | stovelink_cam::FLAG_AGC_ENABLED;
#if CAM_ENABLE_AWB
    meta.flags |= stovelink_cam::FLAG_AWB_ENABLED;
#endif
#if CAM_USE_RGB565
    meta.flags |= (stovelink_cam::FLAG_RGB565 | stovelink_cam::FLAG_HAS_RGB_BANDS);
#endif
    return meta;
}

bool init_camera() {
    camera_config_t config = {};
    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer = LEDC_TIMER_0;
    config.pin_d0 = Y2_GPIO_NUM;
    config.pin_d1 = Y3_GPIO_NUM;
    config.pin_d2 = Y4_GPIO_NUM;
    config.pin_d3 = Y5_GPIO_NUM;
    config.pin_d4 = Y6_GPIO_NUM;
    config.pin_d5 = Y7_GPIO_NUM;
    config.pin_d6 = Y8_GPIO_NUM;
    config.pin_d7 = Y9_GPIO_NUM;
    config.pin_xclk = XCLK_GPIO_NUM;
    config.pin_pclk = PCLK_GPIO_NUM;
    config.pin_vsync = VSYNC_GPIO_NUM;
    config.pin_href = HREF_GPIO_NUM;
    config.pin_sccb_sda = SIOD_GPIO_NUM;
    config.pin_sccb_scl = SIOC_GPIO_NUM;
    config.pin_pwdn = PWDN_GPIO_NUM;
    config.pin_reset = RESET_GPIO_NUM;

    config.xclk_freq_hz = CAM_XCLK_FREQ_HZ;
    config.frame_size = CAM_FRAME_SIZE;
#if CAM_USE_RGB565
    config.pixel_format = PIXFORMAT_RGB565;
#else
    config.pixel_format = PIXFORMAT_GRAYSCALE;
#endif
    config.grab_mode = CAMERA_GRAB_LATEST;
    config.fb_location = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
    config.fb_count = psramFound() ? 2 : 1;
    config.jpeg_quality = 12;

    esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK) {
        Serial.printf("[CAM] esp_camera_init failed: 0x%x\n", err);
        return false;
    }

    sensor_t *s = esp_camera_sensor_get();
    if (s) {
        s->set_exposure_ctrl(s, 1);
        s->set_aec2(s, 1);
        s->set_gain_ctrl(s, 1);
        s->set_whitebal(s, CAM_ENABLE_AWB);
        s->set_awb_gain(s, CAM_ENABLE_AWB);
        s->set_vflip(s, CAM_VFLIP);
        s->set_hmirror(s, CAM_HMIRROR);
    }

    // Grab one probe frame to record exact source dimensions
    camera_fb_t *probe = esp_camera_fb_get();
    if (probe) {
        g_src_w = static_cast<uint16_t>(probe->width);
        g_src_h = static_cast<uint16_t>(probe->height);
        esp_camera_fb_return(probe);
    }
    Serial.printf(
        "[CAM] Ready: %ux%u %s @ %.1f MHz XCLK (PSRAM: %s)\n",
        g_src_w,
        g_src_h,
        CAM_USE_RGB565 ? "RGB565" : "GRAYSCALE",
        static_cast<double>(CAM_XCLK_FREQ_HZ) / 1e6,
        psramFound() ? "yes" : "no"
    );
    return true;
}

void ensure_wifi_connected() {
    if (WiFi.status() == WL_CONNECTED) {
        if (!g_web_started) {
            stovelink_cam::WebPreviewConfig wcfg = {
                .port = HTTP_SERVER_PORT,
                .camera_mutex = g_camera_mutex,
                .get_status = get_live_status,
                .set_roi = set_roi_and_persist,
                .reset_roi = reset_roi_to_default,
            };
            if (stovelink_cam::start_web_preview_server(wcfg)) {
                g_web_started = true;
                Serial.printf(
                    "[HTTP] Preview & ROI UI at http://%s/\n",
                    WiFi.localIP().toString().c_str()
                );
            }
        }
        return;
    }

    unsigned long now = millis();
    if (now - g_last_wifi_attempt_ms < WIFI_RECONNECT_INTERVAL_MS) {
        return;
    }
    g_last_wifi_attempt_ms = now;
    Serial.printf("[WiFi] Connecting to %s...\n", WIFI_SSID);
    set_status_led(8, 4, 0);  // dim amber while connecting
    WiFi.disconnect(false);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}

void ensure_mqtt_connected() {
    if (WiFi.status() != WL_CONNECTED) {
        return;
    }
    if (g_mqtt.connected()) {
        return;
    }

    unsigned long now = millis();
    if (now - g_last_mqtt_attempt_ms < MQTT_RECONNECT_INTERVAL_MS) {
        return;
    }
    g_last_mqtt_attempt_ms = now;

    Serial.printf("[MQTT] Connecting to %s:%d as %s...\n", MQTT_HOST, MQTT_PORT, MQTT_CLIENT_ID);
    bool connected = false;
    if (std::strlen(MQTT_USERNAME) > 0) {
        connected = g_mqtt.connect(MQTT_CLIENT_ID, MQTT_USERNAME, MQTT_PASSWORD);
    } else {
        connected = g_mqtt.connect(MQTT_CLIENT_ID);
    }

    if (connected) {
        Serial.printf("[MQTT] Connected; publishing to %s\n", MQTT_TOPIC_CAM);
        set_status_led(0, 0, 0);  // keep LED off during normal stove monitoring
    } else {
        Serial.printf("[MQTT] Connect failed (rc=%d)\n", g_mqtt.state());
        set_status_led(8, 0, 4);  // dim magenta on MQTT error
    }
}

void capture_and_publish_burst() {
    if (xSemaphoreTake(g_camera_mutex, pdMS_TO_TICKS(3000)) != pdTRUE) {
        Serial.println("[CAM] Timed out waiting for camera mutex");
        return;
    }

    RoiRect active_roi;
    portENTER_CRITICAL(&g_state_mux);
    active_roi = g_roi;
    portEXIT_CRITICAL(&g_state_mux);

    sensor_t *s = esp_camera_sensor_get();

    // 1. Warm-up frames with AEC/AGC active so exposure converges after the idle gap
    for (int i = 0; i < CAM_WARMUP_FRAMES; ++i) {
        feed_watchdog();
        camera_fb_t *fb = esp_camera_fb_get();
        if (fb) {
            esp_camera_fb_return(fb);
        }
    }

    // 2. Lock exposure/gain during the short burst so temporal std measures pure flame flicker
#if CAM_LOCK_EXPOSURE_DURING_BURST
    if (s) {
        s->set_exposure_ctrl(s, 0);
        s->set_gain_ctrl(s, 0);
    }
#endif

    ExposureMeta meta = read_ov2640_exposure_meta(s);

    // 3. Accumulate burst frames into 32x24 mean + temporal std (flicker)
    g_processor.reset(g_src_w, g_src_h, active_roi, CAM_USE_RGB565 != 0);
    const unsigned long burst_start_ms = millis();
    uint8_t captured = 0;

    for (int i = 0; i < CAM_BURST_FRAMES; ++i) {
        feed_watchdog();
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) {
            Serial.println("[CAM] Frame capture returned null");
            g_consecutive_capture_failures++;
            continue;
        }
        g_consecutive_capture_failures = 0;
        if (fb->width != g_src_w || fb->height != g_src_h) {
            g_src_w = static_cast<uint16_t>(fb->width);
            g_src_h = static_cast<uint16_t>(fb->height);
            g_processor.reset(g_src_w, g_src_h, active_roi, CAM_USE_RGB565 != 0);
        }
        if (g_processor.add_frame(fb->buf, fb->len)) {
            captured++;
        }
        esp_camera_fb_return(fb);
    }

    const unsigned long burst_end_ms = millis();
    const uint16_t burst_duration_ms = static_cast<uint16_t>(
        min<unsigned long>(burst_end_ms - burst_start_ms, 65535ul)
    );

    // 4. Re-enable AEC/AGC immediately so sensor tracks brightness changes before next burst
#if CAM_LOCK_EXPOSURE_DURING_BURST
    if (s) {
        s->set_exposure_ctrl(s, 1);
        s->set_gain_ctrl(s, 1);
    }
#endif

    xSemaphoreGive(g_camera_mutex);

    if (captured == 0) {
        Serial.println("[CAM] Burst failed: 0 frames captured");
        if (g_consecutive_capture_failures >= 10) {
            Serial.println("[CAM] Too many consecutive capture failures — restarting");
            ESP.restart();
        }
        return;
    }

    const uint32_t seq = g_sequence_id++;
    const uint16_t xclk_mhz_x10 = static_cast<uint16_t>((CAM_XCLK_FREQ_HZ + 50000ul) / 100000ul);
    const size_t pkt_len = g_processor.serialize_packet(
        g_packet_buf,
        sizeof(g_packet_buf),
        seq,
        static_cast<uint32_t>(burst_end_ms),
        burst_duration_ms,
        xclk_mhz_x10,
        meta
    );

    uint8_t rgb_bands[9];
    g_processor.compute_rgb_bands(rgb_bands);
    portENTER_CRITICAL(&g_state_mux);
    g_last_burst_ms = burst_duration_ms;
    g_last_meta = meta;
    std::memcpy(g_last_rgb_bands, rgb_bands, sizeof(g_last_rgb_bands));
    portEXIT_CRITICAL(&g_state_mux);

    if (pkt_len == 0) {
        Serial.println("[CAM] Packet serialization failed");
        return;
    }

    if (g_mqtt.connected()) {
        bool ok = g_mqtt.publish(MQTT_TOPIC_CAM, g_packet_buf, pkt_len, false);
        Serial.printf(
            "[MQTT] seq=%lu frames=%u dur=%ums aec=%u gain=%.2fx yavg=%u bytes=%u %s\n",
            static_cast<unsigned long>(seq),
            captured,
            burst_duration_ms,
            meta.aec_value,
            static_cast<double>(stovelink_cam::decode_ov2640_gain_x100(meta.agc_gain_raw)) / 100.0,
            meta.sensor_yavg,
            static_cast<unsigned>(pkt_len),
            ok ? "OK" : "FAILED"
        );
    } else {
        Serial.printf(
            "[CAM] seq=%lu frames=%u dur=%ums aec=%u gain=%.2fx (MQTT offline)\n",
            static_cast<unsigned long>(seq),
            captured,
            burst_duration_ms,
            meta.aec_value,
            static_cast<double>(stovelink_cam::decode_ov2640_gain_x100(meta.agc_gain_raw)) / 100.0
        );
    }
}

}  // namespace

void setup() {
    Serial.begin(115200);
    delay(200);
    Serial.println("\n=== Hearthmate ESP32-S3 StoveLink Camera Sidecar ===");

    set_status_led(0, 0, 8);  // dim blue during boot
    init_watchdog();

    g_camera_mutex = xSemaphoreCreateMutex();
    if (!init_camera()) {
        Serial.println("[FATAL] Camera init failed — restarting in 5 s");
        set_status_led(16, 0, 0);
        delay(5000);
        ESP.restart();
    }

    load_roi_from_nvs();

    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.setSleep(false);  // low-latency HTTP preview & stable MQTT
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

    g_mqtt.setServer(MQTT_HOST, MQTT_PORT);
    g_mqtt.setBufferSize(MQTT_BUFFER_SIZE);
    g_mqtt.setKeepAlive(MQTT_KEEPALIVE_S);

    set_status_led(0, 0, 0);
    // Trigger first burst shortly after startup once network settles
    g_last_burst_start_ms = millis() - CAM_PUBLISH_INTERVAL_MS + 2000u;
}

void loop() {
    feed_watchdog();
    ensure_wifi_connected();
    ensure_mqtt_connected();

    if (g_mqtt.connected()) {
        g_mqtt.loop();
    }

    unsigned long now = millis();
    if (now - g_last_burst_start_ms >= CAM_PUBLISH_INTERVAL_MS) {
        g_last_burst_start_ms = now;
        capture_and_publish_burst();
    }

    delay(20);
}
