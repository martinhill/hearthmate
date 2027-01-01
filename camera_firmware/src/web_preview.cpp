#include "web_preview.h"

#include <Arduino.h>
#include <esp_camera.h>
#include <esp_http_server.h>
#include <img_converters.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace stovelink_cam {

namespace {

httpd_handle_t g_httpd = nullptr;
WebPreviewConfig g_cfg = {};

static const char INDEX_HTML[] PROGMEM = R"HTML(<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Hearthmate Camera Sidecar</title>
<style>
  body { font-family: system-ui, sans-serif; background: #14161a; color: #e8ecf1; margin: 20px; }
  h1 { font-size: 1.25rem; margin: 0 0 12px; }
  .layout { display: flex; flex-wrap: wrap; gap: 20px; align-items: flex-start; }
  .viewer { position: relative; display: inline-block; border: 1px solid #333a45; background: #000; }
  .viewer img { display: block; image-rendering: pixelated; }
  .viewer canvas { position: absolute; left: 0; top: 0; cursor: crosshair; }
  .panel { background: #1d2128; border: 1px solid #333a45; border-radius: 8px; padding: 14px; min-width: 280px; max-width: 360px; }
  .row { display: flex; gap: 8px; align-items: center; margin: 8px 0; }
  label { width: 52px; font-size: 0.9rem; color: #aab4c2; }
  input[type=number] { width: 76px; padding: 4px 6px; background: #111419; color: #fff; border: 1px solid #3b4454; border-radius: 4px; }
  button { padding: 6px 12px; border: 1px solid #4a5568; border-radius: 4px; background: #2b6cb0; color: #fff; cursor: pointer; }
  button.secondary { background: #2d3748; }
  button:hover { filter: brightness(1.1); }
  .meta { font-family: ui-monospace, monospace; font-size: 0.82rem; line-height: 1.5; color: #cbd5e1; white-space: pre-wrap; }
  .hint { font-size: 0.8rem; color: #94a3b8; margin-top: 6px; }
</style>
</head>
<body>
<h1>Hearthmate StoveLink Camera Sidecar</h1>
<div class="layout">
  <div>
    <div class="viewer" id="viewer">
      <img id="camImg" src="/snapshot" alt="Camera preview">
      <canvas id="overlay"></canvas>
    </div>
    <div class="row" style="margin-top:10px;">
      <button id="btnRefresh" class="secondary">Snapshot</button>
      <button id="btnStream" class="secondary">Start MJPEG Stream</button>
      <span id="msg" class="hint"></span>
    </div>
    <div class="hint">Drag on the preview image to select the stove glass ROI crop (downsampled to 32&times;24).</div>
  </div>
  <div class="panel">
    <strong>Glass ROI (source pixels)</strong>
    <div class="row"><label>roi_x</label><input id="roi_x" type="number" min="0" value="0">
                     <label>roi_y</label><input id="roi_y" type="number" min="0" value="0"></div>
    <div class="row"><label>roi_w</label><input id="roi_w" type="number" min="1" value="160">
                     <label>roi_h</label><input id="roi_h" type="number" min="1" value="120"></div>
    <div class="row">
      <button id="btnSave">Save ROI to NVS</button>
      <button id="btnReset" class="secondary">Reset Default</button>
    </div>
    <hr style="border:0;border-top:1px solid #333a45;margin:12px 0;">
    <strong>Telemetry</strong>
    <div id="status" class="meta">Loading...</div>
  </div>
</div>
<script>
const SCALE = 3;
const img = document.getElementById('camImg');
const canvas = document.getElementById('overlay');
const ctx = canvas.getContext('2d');
const inputs = {
  x: document.getElementById('roi_x'),
  y: document.getElementById('roi_y'),
  w: document.getElementById('roi_w'),
  h: document.getElementById('roi_h'),
};
let srcW = 160, srcH = 120, streaming = false, dragging = false, startPt = null;

function setCanvasSize(w, h) {
  srcW = w; srcH = h;
  img.width = w * SCALE;
  img.height = h * SCALE;
  canvas.width = w * SCALE;
  canvas.height = h * SCALE;
  drawOverlay();
}

function drawOverlay() {
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  const x = (+inputs.x.value || 0) * SCALE;
  const y = (+inputs.y.value || 0) * SCALE;
  const w = (+inputs.w.value || srcW) * SCALE;
  const h = (+inputs.h.value || srcH) * SCALE;
  ctx.strokeStyle = '#38bdf8';
  ctx.lineWidth = 2;
  ctx.strokeRect(x + 1, y + 1, Math.max(2, w - 2), Math.max(2, h - 2));
  // Draw 3 horizontal firebox zone dividers (secondary / flame / coals)
  ctx.strokeStyle = 'rgba(251, 191, 36, 0.55)';
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.moveTo(x, y + h / 3); ctx.lineTo(x + w, y + h / 3);
  ctx.moveTo(x, y + (2 * h) / 3); ctx.lineTo(x + w, y + (2 * h) / 3);
  ctx.stroke();
}

Object.values(inputs).forEach(el => el.addEventListener('input', drawOverlay));

function eventToSrc(e) {
  const r = canvas.getBoundingClientRect();
  const px = Math.max(0, Math.min(srcW, Math.round((e.clientX - r.left) / SCALE)));
  const py = Math.max(0, Math.min(srcH, Math.round((e.clientY - r.top) / SCALE)));
  return { x: px, y: py };
}

canvas.addEventListener('mousedown', e => {
  dragging = true;
  startPt = eventToSrc(e);
});
window.addEventListener('mousemove', e => {
  if (!dragging || !startPt) return;
  const pt = eventToSrc(e);
  inputs.x.value = Math.min(startPt.x, pt.x);
  inputs.y.value = Math.min(startPt.y, pt.y);
  inputs.w.value = Math.max(4, Math.abs(pt.x - startPt.x));
  inputs.h.value = Math.max(4, Math.abs(pt.y - startPt.y));
  drawOverlay();
});
window.addEventListener('mouseup', () => { dragging = false; });

document.getElementById('btnRefresh').onclick = () => {
  streaming = false;
  document.getElementById('btnStream').textContent = 'Start MJPEG Stream';
  img.src = '/snapshot?t=' + Date.now();
};
document.getElementById('btnStream').onclick = () => {
  streaming = !streaming;
  document.getElementById('btnStream').textContent = streaming ? 'Stop Stream' : 'Start MJPEG Stream';
  img.src = streaming ? '/stream' : ('/snapshot?t=' + Date.now());
};
document.getElementById('btnSave').onclick = async () => {
  const q = `x=${inputs.x.value}&y=${inputs.y.value}&w=${inputs.w.value}&h=${inputs.h.value}`;
  const res = await fetch('/api/roi?' + q, { method: 'POST' });
  const data = await res.json();
  inputs.x.value = data.roi_x; inputs.y.value = data.roi_y;
  inputs.w.value = data.roi_w; inputs.h.value = data.roi_h;
  drawOverlay();
  document.getElementById('msg').textContent = 'ROI saved to NVS';
};
document.getElementById('btnReset').onclick = async () => {
  const res = await fetch('/api/roi/reset', { method: 'POST' });
  const data = await res.json();
  inputs.x.value = data.roi_x; inputs.y.value = data.roi_y;
  inputs.w.value = data.roi_w; inputs.h.value = data.roi_h;
  drawOverlay();
  document.getElementById('msg').textContent = 'ROI reset to defaults';
};

async function pollStatus(initInputs) {
  try {
    const res = await fetch('/api/status');
    const s = await res.json();
    if (s.src_w !== srcW || s.src_h !== srcH || initInputs) {
      if (initInputs) {
        inputs.x.value = s.roi_x; inputs.y.value = s.roi_y;
        inputs.w.value = s.roi_w; inputs.h.value = s.roi_h;
      }
      setCanvasSize(s.src_w, s.src_h);
    }
    document.getElementById('status').textContent =
      `source   : ${s.src_w}x${s.src_h} (${s.format})\n` +
      `xclk     : ${(s.xclk_hz / 1e6).toFixed(1)} MHz\n` +
      `burst    : ${s.burst_frames} frames (${s.burst_duration_ms} ms)\n` +
      `sequence : #${s.sequence_id}\n` +
      `aec_val  : ${s.aec_value}\n` +
      `agc_gain : ${s.agc_gain.toFixed(2)}x (raw 0x${s.agc_gain_raw.toString(16).padStart(2,'0')})\n` +
      `yavg     : ${s.sensor_yavg}\n` +
      `rgb top  : ${s.rgb_bands.slice(0,3).join(', ')}\n` +
      `rgb mid  : ${s.rgb_bands.slice(3,6).join(', ')}\n` +
      `rgb bot  : ${s.rgb_bands.slice(6,9).join(', ')}\n` +
      `mqtt     : ${s.mqtt_connected ? 'connected' : 'disconnected'}\n` +
      `wifi rssi: ${s.wifi_rssi} dBm\n` +
      `uptime   : ${s.uptime_s} s`;
  } catch (err) {
    document.getElementById('status').textContent = 'Status fetch error: ' + err;
  }
}

setCanvasSize(160, 120);
pollStatus(true);
setInterval(() => pollStatus(false), 3000);
</script>
</body>
</html>
)HTML";

bool capture_jpeg(uint8_t **out_buf, size_t *out_len) {
    *out_buf = nullptr;
    *out_len = 0;

    if (!g_cfg.camera_mutex || xSemaphoreTake(g_cfg.camera_mutex, pdMS_TO_TICKS(2500)) != pdTRUE) {
        return false;
    }

    camera_fb_t *fb = esp_camera_fb_get();
    bool ok = false;
    if (fb) {
        if (fb->format == PIXFORMAT_JPEG) {
            *out_buf = static_cast<uint8_t *>(malloc(fb->len));
            if (*out_buf) {
                std::memcpy(*out_buf, fb->buf, fb->len);
                *out_len = fb->len;
                ok = true;
            }
        } else {
            ok = frame2jpg(fb, 85, out_buf, out_len);
        }
        esp_camera_fb_return(fb);
    }

    xSemaphoreGive(g_cfg.camera_mutex);
    return ok && *out_buf != nullptr && *out_len > 0;
}

esp_err_t handle_index(httpd_req_t *req) {
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

esp_err_t handle_snapshot(httpd_req_t *req) {
    uint8_t *jpg_buf = nullptr;
    size_t jpg_len = 0;
    if (!capture_jpeg(&jpg_buf, &jpg_len)) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    httpd_resp_set_type(req, "image/jpeg");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t res = httpd_resp_send(req, reinterpret_cast<const char *>(jpg_buf), jpg_len);
    free(jpg_buf);
    return res;
}

esp_err_t handle_stream(httpd_req_t *req) {
    static const char *STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=frame";
    static const char *STREAM_BOUNDARY = "\r\n--frame\r\n";
    static const char *STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

    esp_err_t res = httpd_resp_set_type(req, STREAM_CONTENT_TYPE);
    if (res != ESP_OK) return res;
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");

    char part_buf[64];
    while (true) {
        uint8_t *jpg_buf = nullptr;
        size_t jpg_len = 0;
        if (!capture_jpeg(&jpg_buf, &jpg_len)) {
            vTaskDelay(pdMS_TO_TICKS(250));
            continue;
        }

        res = httpd_resp_send_chunk(req, STREAM_BOUNDARY, std::strlen(STREAM_BOUNDARY));
        if (res == ESP_OK) {
            int hlen = std::snprintf(
                part_buf, sizeof(part_buf), STREAM_PART, static_cast<unsigned>(jpg_len)
            );
            res = httpd_resp_send_chunk(req, part_buf, hlen);
        }
        if (res == ESP_OK) {
            res = httpd_resp_send_chunk(req, reinterpret_cast<const char *>(jpg_buf), jpg_len);
        }
        free(jpg_buf);
        if (res != ESP_OK) {
            break;
        }
        // Cap preview stream around ~4-5 fps so burst capture & MQTT never starve
        vTaskDelay(pdMS_TO_TICKS(220));
    }
    return res;
}

esp_err_t handle_status(httpd_req_t *req) {
    LiveStatus s = g_cfg.get_status ? g_cfg.get_status() : LiveStatus{};
    char json[512];
    int n = std::snprintf(
        json,
        sizeof(json),
        "{\"src_w\":%u,\"src_h\":%u,\"format\":\"%s\","
        "\"roi_x\":%u,\"roi_y\":%u,\"roi_w\":%u,\"roi_h\":%u,"
        "\"xclk_hz\":%lu,\"burst_frames\":%u,\"interval_ms\":%lu,"
        "\"sequence_id\":%lu,\"burst_duration_ms\":%u,"
        "\"aec_value\":%u,\"agc_gain_raw\":%u,\"agc_gain\":%.2f,\"sensor_yavg\":%u,"
        "\"rgb_bands\":[%u,%u,%u,%u,%u,%u,%u,%u,%u],"
        "\"mqtt_connected\":%s,\"wifi_rssi\":%ld,\"uptime_s\":%lu}",
        s.src_w,
        s.src_h,
        s.is_rgb565 ? "RGB565" : "GRAYSCALE",
        s.roi.x,
        s.roi.y,
        s.roi.w,
        s.roi.h,
        static_cast<unsigned long>(s.xclk_hz),
        s.burst_frames,
        static_cast<unsigned long>(s.interval_ms),
        static_cast<unsigned long>(s.sequence_id),
        s.burst_duration_ms,
        s.aec_value,
        s.agc_gain_raw,
        static_cast<double>(s.agc_gain_x100) / 100.0,
        s.sensor_yavg,
        s.rgb_bands[0], s.rgb_bands[1], s.rgb_bands[2],
        s.rgb_bands[3], s.rgb_bands[4], s.rgb_bands[5],
        s.rgb_bands[6], s.rgb_bands[7], s.rgb_bands[8],
        s.mqtt_connected ? "true" : "false",
        static_cast<long>(s.wifi_rssi),
        static_cast<unsigned long>(s.uptime_s)
    );
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, json, n);
}

esp_err_t send_roi_json(httpd_req_t *req, RoiRect roi) {
    char json[128];
    int n = std::snprintf(
        json,
        sizeof(json),
        "{\"roi_x\":%u,\"roi_y\":%u,\"roi_w\":%u,\"roi_h\":%u}",
        roi.x,
        roi.y,
        roi.w,
        roi.h
    );
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, json, n);
}

esp_err_t handle_roi_update(httpd_req_t *req) {
    LiveStatus s = g_cfg.get_status ? g_cfg.get_status() : LiveStatus{};
    RoiRect requested = s.roi;

    char query[128];
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
        char val[16];
        if (httpd_query_key_value(query, "x", val, sizeof(val)) == ESP_OK) {
            requested.x = static_cast<uint16_t>(std::max(0, std::atoi(val)));
        }
        if (httpd_query_key_value(query, "y", val, sizeof(val)) == ESP_OK) {
            requested.y = static_cast<uint16_t>(std::max(0, std::atoi(val)));
        }
        if (httpd_query_key_value(query, "w", val, sizeof(val)) == ESP_OK) {
            requested.w = static_cast<uint16_t>(std::max(1, std::atoi(val)));
        }
        if (httpd_query_key_value(query, "h", val, sizeof(val)) == ESP_OK) {
            requested.h = static_cast<uint16_t>(std::max(1, std::atoi(val)));
        }
    }

    RoiRect applied = g_cfg.set_roi ? g_cfg.set_roi(requested) : requested;
    return send_roi_json(req, applied);
}

esp_err_t handle_roi_reset(httpd_req_t *req) {
    RoiRect applied = g_cfg.reset_roi ? g_cfg.reset_roi() : RoiRect{0, 0, 160, 120};
    return send_roi_json(req, applied);
}

}  // namespace

bool start_web_preview_server(const WebPreviewConfig &cfg) {
    if (g_httpd != nullptr) {
        return true;
    }
    g_cfg = cfg;

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = cfg.port;
    config.stack_size = 8192;
    config.lru_purge_enable = true;
    config.max_uri_handlers = 8;

    if (httpd_start(&g_httpd, &config) != ESP_OK) {
        g_httpd = nullptr;
        return false;
    }

    const httpd_uri_t uris[] = {
        {"/", HTTP_GET, handle_index, nullptr},
        {"/snapshot", HTTP_GET, handle_snapshot, nullptr},
        {"/stream", HTTP_GET, handle_stream, nullptr},
        {"/api/status", HTTP_GET, handle_status, nullptr},
        {"/api/roi", HTTP_POST, handle_roi_update, nullptr},
        {"/api/roi", HTTP_GET, handle_roi_update, nullptr},
        {"/api/roi/reset", HTTP_POST, handle_roi_reset, nullptr},
    };
    for (const auto &uri : uris) {
        httpd_register_uri_handler(g_httpd, &uri);
    }
    return true;
}

void stop_web_preview_server() {
    if (g_httpd != nullptr) {
        httpd_stop(g_httpd);
        g_httpd = nullptr;
    }
}

}  // namespace stovelink_cam
