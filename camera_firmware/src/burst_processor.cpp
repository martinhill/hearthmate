#include "burst_processor.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace stovelink_cam {

namespace {

inline void write_u16_le(uint8_t *dst, uint16_t v) {
    dst[0] = static_cast<uint8_t>(v & 0xFFu);
    dst[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
}

inline void write_u32_le(uint8_t *dst, uint32_t v) {
    dst[0] = static_cast<uint8_t>(v & 0xFFu);
    dst[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    dst[2] = static_cast<uint8_t>((v >> 16) & 0xFFu);
    dst[3] = static_cast<uint8_t>((v >> 24) & 0xFFu);
}

inline uint16_t float_to_centi_u16(float value) {
    if (value <= 0.0f || std::isnan(value)) {
        return 0;
    }
    float scaled = value * 100.0f + 0.5f;
    if (scaled >= 25500.0f) {
        return 25500;
    }
    return static_cast<uint16_t>(scaled);
}

}  // namespace

uint16_t decode_ov2640_gain_x100(uint8_t agc_gain_raw) {
    uint32_t mult = 1;
    if (agc_gain_raw & 0x10u) mult *= 2;
    if (agc_gain_raw & 0x20u) mult *= 2;
    if (agc_gain_raw & 0x40u) mult *= 2;
    if (agc_gain_raw & 0x80u) mult *= 2;
    uint32_t frac16 = 16u + (agc_gain_raw & 0x0Fu);  // 16..31 representing 1.0..1.9375
    // gain_x100 = round(mult * frac16 * 100 / 16)
    uint32_t gain_x100 = (mult * frac16 * 100u + 8u) / 16u;
    if (gain_x100 > 65535u) {
        return 65535u;
    }
    return static_cast<uint16_t>(gain_x100);
}

RoiRect clamp_roi(RoiRect roi, uint16_t src_w, uint16_t src_h) {
    if (src_w == 0 || src_h == 0) {
        return {0, 0, 0, 0};
    }
    if (roi.x >= src_w) {
        roi.x = static_cast<uint16_t>(src_w - 1);
    }
    if (roi.y >= src_h) {
        roi.y = static_cast<uint16_t>(src_h - 1);
    }
    if (roi.w == 0) {
        roi.w = static_cast<uint16_t>(src_w - roi.x);
    }
    if (roi.h == 0) {
        roi.h = static_cast<uint16_t>(src_h - roi.y);
    }
    if (static_cast<uint32_t>(roi.x) + roi.w > src_w) {
        roi.w = static_cast<uint16_t>(src_w - roi.x);
    }
    if (static_cast<uint32_t>(roi.y) + roi.h > src_h) {
        roi.h = static_cast<uint16_t>(src_h - roi.y);
    }
    if (roi.w == 0) roi.w = 1;
    if (roi.h == 0) roi.h = 1;
    return roi;
}

void rgb565_be_to_rgb_y(uint8_t hi, uint8_t lo, uint8_t &r, uint8_t &g, uint8_t &b, uint8_t &y) {
    uint16_t px = (static_cast<uint16_t>(hi) << 8) | static_cast<uint16_t>(lo);
    uint8_t r5 = static_cast<uint8_t>((px >> 11) & 0x1Fu);
    uint8_t g6 = static_cast<uint8_t>((px >> 5) & 0x3Fu);
    uint8_t b5 = static_cast<uint8_t>(px & 0x1Fu);

    r = static_cast<uint8_t>((r5 << 3) | (r5 >> 2));
    g = static_cast<uint8_t>((g6 << 2) | (g6 >> 4));
    b = static_cast<uint8_t>((b5 << 3) | (b5 >> 2));

    // BT.601 integer luminance approximation: (77*R + 150*G + 29*B + 128) >> 8
    y = static_cast<uint8_t>((77u * r + 150u * g + 29u * b + 128u) >> 8);
}

BurstProcessor::BurstProcessor()
    : src_w_(160), src_h_(120), roi_{0, 0, 160, 120}, is_rgb565_(true), count_(0) {
    std::memset(mean_, 0, sizeof(mean_));
    std::memset(m2_, 0, sizeof(m2_));
    std::memset(rgb_band_sum_, 0, sizeof(rgb_band_sum_));
    std::memset(rgb_band_pixels_, 0, sizeof(rgb_band_pixels_));
}

void BurstProcessor::reset(uint16_t src_w, uint16_t src_h, RoiRect roi, bool is_rgb565) {
    src_w_ = src_w;
    src_h_ = src_h;
    roi_ = clamp_roi(roi, src_w, src_h);
    is_rgb565_ = is_rgb565;
    count_ = 0;
    std::memset(mean_, 0, sizeof(mean_));
    std::memset(m2_, 0, sizeof(m2_));
    std::memset(rgb_band_sum_, 0, sizeof(rgb_band_sum_));
    std::memset(rgb_band_pixels_, 0, sizeof(rgb_band_pixels_));
}

bool BurstProcessor::add_frame(const uint8_t *buf, size_t len) {
    if (!buf || src_w_ == 0 || src_h_ == 0 || roi_.w == 0 || roi_.h == 0) {
        return false;
    }
    const size_t bytes_per_px = is_rgb565_ ? 2u : 1u;
    const size_t required = static_cast<size_t>(src_w_) * src_h_ * bytes_per_px;
    if (len < required) {
        return false;
    }
    if (count_ == 255) {
        return false;
    }

    count_++;
    const float inv_n = 1.0f / static_cast<float>(count_);

    // Downsample ROI to 32x24 via area averaging and update Welford statistics
    for (uint8_t oy = 0; oy < GRID_HEIGHT; ++oy) {
        uint16_t y0 = static_cast<uint16_t>(
            roi_.y + (static_cast<uint32_t>(oy) * roi_.h) / GRID_HEIGHT
        );
        uint16_t y1 = static_cast<uint16_t>(
            roi_.y + (static_cast<uint32_t>(oy + 1) * roi_.h) / GRID_HEIGHT
        );
        if (y1 <= y0) y1 = static_cast<uint16_t>(y0 + 1);
        if (y1 > src_h_) y1 = src_h_;

        // Map output row (0..23) into 3 equal firebox bands:
        //   0 = top (rows 0..7, upper EPA secondary burn zone)
        //   1 = mid (rows 8..15, primary flames)
        //   2 = bot (rows 16..23, coal bed)
        const uint8_t band = static_cast<uint8_t>((oy * 3u) / GRID_HEIGHT);

        for (uint8_t ox = 0; ox < GRID_WIDTH; ++ox) {
            uint16_t x0 = static_cast<uint16_t>(
                roi_.x + (static_cast<uint32_t>(ox) * roi_.w) / GRID_WIDTH
            );
            uint16_t x1 = static_cast<uint16_t>(
                roi_.x + (static_cast<uint32_t>(ox + 1) * roi_.w) / GRID_WIDTH
            );
            if (x1 <= x0) x1 = static_cast<uint16_t>(x0 + 1);
            if (x1 > src_w_) x1 = src_w_;

            uint32_t y_sum = 0;
            uint32_t r_sum = 0;
            uint32_t g_sum = 0;
            uint32_t b_sum = 0;
            uint32_t px_count = 0;

            for (uint16_t sy = y0; sy < y1; ++sy) {
                const size_t row_base = static_cast<size_t>(sy) * src_w_;
                for (uint16_t sx = x0; sx < x1; ++sx) {
                    const size_t idx = row_base + sx;
                    if (is_rgb565_) {
                        uint8_t r, g, b, lum;
                        rgb565_be_to_rgb_y(buf[2u * idx], buf[2u * idx + 1u], r, g, b, lum);
                        y_sum += lum;
                        r_sum += r;
                        g_sum += g;
                        b_sum += b;
                    } else {
                        y_sum += buf[idx];
                    }
                    px_count++;
                }
            }

            const float cell_val = px_count > 0
                ? static_cast<float>(y_sum) / static_cast<float>(px_count)
                : 0.0f;

            const size_t cell_idx = static_cast<size_t>(oy) * GRID_WIDTH + ox;
            const float delta = cell_val - mean_[cell_idx];
            mean_[cell_idx] += delta * inv_n;
            const float delta2 = cell_val - mean_[cell_idx];
            m2_[cell_idx] += delta * delta2;

            if (is_rgb565_ && px_count > 0) {
                rgb_band_sum_[band][0] += static_cast<double>(r_sum);
                rgb_band_sum_[band][1] += static_cast<double>(g_sum);
                rgb_band_sum_[band][2] += static_cast<double>(b_sum);
                rgb_band_pixels_[band] += px_count;
            }
        }
    }

    return true;
}

void BurstProcessor::compute_std_grid(float *out_std) const {
    if (!out_std) return;
    if (count_ <= 1) {
        std::memset(out_std, 0, GRID_PIXELS * sizeof(float));
        return;
    }
    // Sample standard deviation (unbiased variance denominator N - 1)
    const float denom = static_cast<float>(count_ - 1);
    for (size_t i = 0; i < GRID_PIXELS; ++i) {
        float var = m2_[i] / denom;
        out_std[i] = (var > 0.0f) ? std::sqrt(var) : 0.0f;
    }
}

void BurstProcessor::compute_rgb_bands(uint8_t out_rgb_bands[9]) const {
    std::memset(out_rgb_bands, 0, 9);
    if (!is_rgb565_) {
        return;
    }
    for (int band = 0; band < 3; ++band) {
        if (rgb_band_pixels_[band] == 0) continue;
        const double inv = 1.0 / static_cast<double>(rgb_band_pixels_[band]);
        for (int ch = 0; ch < 3; ++ch) {
            double avg = rgb_band_sum_[band][ch] * inv + 0.5;
            if (avg < 0.0) avg = 0.0;
            if (avg > 255.0) avg = 255.0;
            out_rgb_bands[band * 3 + ch] = static_cast<uint8_t>(avg);
        }
    }
}

size_t BurstProcessor::serialize_packet(
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t sequence_id,
    uint32_t timestamp_ms,
    uint16_t burst_duration_ms,
    uint16_t xclk_mhz_x10,
    const ExposureMeta &meta
) const {
    if (!out_buf || out_cap < PACKET_SIZE || count_ == 0) {
        return 0;
    }

    uint8_t flags = meta.flags;
    if (is_rgb565_) {
        flags |= (FLAG_RGB565 | FLAG_HAS_RGB_BANDS);
    } else {
        flags &= static_cast<uint8_t>(~(FLAG_RGB565 | FLAG_HAS_RGB_BANDS));
    }

    const uint16_t agc_gain_x100 = decode_ov2640_gain_x100(meta.agc_gain_raw);
    uint8_t rgb_bands[9];
    compute_rgb_bands(rgb_bands);

    // Header (52 bytes, little-endian)
    out_buf[0] = 'S';
    out_buf[1] = 'L';
    out_buf[2] = 'C';
    out_buf[3] = 'M';
    out_buf[4] = PROTOCOL_VERSION;
    out_buf[5] = flags;
    write_u16_le(out_buf + 6, static_cast<uint16_t>(HEADER_SIZE));
    write_u32_le(out_buf + 8, sequence_id);
    write_u32_le(out_buf + 12, timestamp_ms);
    write_u16_le(out_buf + 16, burst_duration_ms);
    write_u16_le(out_buf + 18, meta.aec_value);
    out_buf[20] = meta.agc_gain_raw;
    out_buf[21] = count_;
    write_u16_le(out_buf + 22, xclk_mhz_x10);
    write_u16_le(out_buf + 24, roi_.x);
    write_u16_le(out_buf + 26, roi_.y);
    write_u16_le(out_buf + 28, roi_.w);
    write_u16_le(out_buf + 30, roi_.h);
    write_u16_le(out_buf + 32, src_w_);
    write_u16_le(out_buf + 34, src_h_);
    out_buf[36] = GRID_WIDTH;
    out_buf[37] = GRID_HEIGHT;
    write_u16_le(out_buf + 38, agc_gain_x100);
    std::memcpy(out_buf + 40, rgb_bands, 9);
    out_buf[49] = meta.sensor_yavg;
    write_u16_le(out_buf + 50, 0);  // reserved

    // Body: 768 x uint16 mean (0.01 intensity units), then 768 x uint16 std (0.01 units)
    float std_grid[GRID_PIXELS];
    compute_std_grid(std_grid);

    uint8_t *mean_dst = out_buf + HEADER_SIZE;
    uint8_t *std_dst = mean_dst + GRID_PIXELS * sizeof(uint16_t);
    for (size_t i = 0; i < GRID_PIXELS; ++i) {
        write_u16_le(mean_dst + i * 2u, float_to_centi_u16(mean_[i]));
        write_u16_le(std_dst + i * 2u, float_to_centi_u16(std_grid[i]));
    }

    return PACKET_SIZE;
}

}  // namespace stovelink_cam
