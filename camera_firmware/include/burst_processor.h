#pragma once

#include <stddef.h>
#include <stdint.h>

namespace stovelink_cam {

static constexpr uint8_t PROTOCOL_VERSION = 1;
static constexpr uint8_t GRID_WIDTH = 32;
static constexpr uint8_t GRID_HEIGHT = 24;
static constexpr size_t GRID_PIXELS = static_cast<size_t>(GRID_WIDTH) * GRID_HEIGHT;  // 768
static constexpr size_t HEADER_SIZE = 52;
static constexpr size_t BODY_SIZE = GRID_PIXELS * sizeof(uint16_t) * 2;               // 3072
static constexpr size_t PACKET_SIZE = HEADER_SIZE + BODY_SIZE;                        // 3124

// Header flags bitmask
static constexpr uint8_t FLAG_RGB565        = 1u << 0;  // 1=RGB565 source, 0=GRAYSCALE
static constexpr uint8_t FLAG_AEC_ENABLED   = 1u << 1;  // Auto exposure enabled between bursts
static constexpr uint8_t FLAG_AGC_ENABLED   = 1u << 2;  // Auto gain enabled between bursts
static constexpr uint8_t FLAG_AWB_ENABLED   = 1u << 3;  // Auto white balance enabled
static constexpr uint8_t FLAG_HAS_RGB_BANDS = 1u << 4;  // rgb_bands[9] contains valid RGB data

struct RoiRect {
    uint16_t x;
    uint16_t y;
    uint16_t w;
    uint16_t h;
};

struct ExposureMeta {
    uint16_t aec_value;     // OV2640 Bank1 16-bit exposure (0x45[5:0]<<10 | 0x10<<2 | 0x04[1:0])
    uint8_t agc_gain_raw;   // OV2640 Bank1 0x00 GAIN register
    uint8_t sensor_yavg;    // OV2640 Bank1 0x2F average luminance readout
    uint8_t flags;          // FLAG_* bitmask
};

// Decode OV2640 Bank1 0x00 GAIN register to linear gain multiplier (1.00 .. 31.00)
// scaled by 100 (100 .. 3100).
// Formula from OV2640 datasheet:
//   gain = (1 + bit7) * (1 + bit6) * (1 + bit5) * (1 + bit4) * (1 + (reg & 0x0F) / 16.0)
uint16_t decode_ov2640_gain_x100(uint8_t agc_gain_raw);

// Clamp an ROI rectangle to valid non-empty bounds inside [0, src_w) x [0, src_h).
RoiRect clamp_roi(RoiRect roi, uint16_t src_w, uint16_t src_h);

// Convert a single big-endian RGB565 pixel (as delivered by esp32-camera OV2640)
// to 8-bit R, G, B channels and ITU-R BT.601 luminance Y (0..255).
void rgb565_be_to_rgb_y(uint8_t hi, uint8_t lo, uint8_t &r, uint8_t &g, uint8_t &b, uint8_t &y);

// Accumulates a short burst of QQVGA/QVGA frames, crops to ROI, area-averages
// onto the 32x24 grid, and computes per-pixel temporal mean and sample standard
// deviation (flicker) via Welford's single-pass online algorithm, plus 3-band
// (top/mid/bottom) mean RGB summaries.
class BurstProcessor {
public:
    BurstProcessor();

    void reset(uint16_t src_w, uint16_t src_h, RoiRect roi, bool is_rgb565);

    // Add one raw camera frame (RGB565 big-endian: 2*src_w*src_h bytes,
    // or GRAYSCALE: src_w*src_h bytes). Returns false if buffer length is too small.
    bool add_frame(const uint8_t *buf, size_t len);

    uint8_t frame_count() const { return count_; }
    uint16_t src_width() const { return src_w_; }
    uint16_t src_height() const { return src_h_; }
    RoiRect roi() const { return roi_; }
    bool is_rgb565() const { return is_rgb565_; }

    // Access finalized statistics (valid when frame_count() > 0)
    const float *mean_grid() const { return mean_; }
    void compute_std_grid(float *out_std) const;
    void compute_rgb_bands(uint8_t out_rgb_bands[9]) const;

    // Serialize header + 32x24 mean + 32x24 std into little-endian binary packet.
    // Returns PACKET_SIZE (3124) on success, 0 on error (buffer too small or no frames).
    size_t serialize_packet(
        uint8_t *out_buf,
        size_t out_cap,
        uint32_t sequence_id,
        uint32_t timestamp_ms,
        uint16_t burst_duration_ms,
        uint16_t xclk_mhz_x10,
        const ExposureMeta &meta
    ) const;

private:
    uint16_t src_w_;
    uint16_t src_h_;
    RoiRect roi_;
    bool is_rgb565_;
    uint8_t count_;

    // Welford accumulators over the 32x24 grid
    float mean_[GRID_PIXELS];
    float m2_[GRID_PIXELS];

    // 3 horizontal ROI bands (top=secondary burn, mid=primary flame, bot=coals) x [R,G,B]
    double rgb_band_sum_[3][3];
    uint64_t rgb_band_pixels_[3];
};

}  // namespace stovelink_cam
