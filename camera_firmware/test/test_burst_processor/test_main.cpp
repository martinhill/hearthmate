#include "burst_processor.h"

#include <unity.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>

namespace {

uint16_t read_u16_le(const uint8_t *p) {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

uint32_t read_u32_le(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

void write_rgb565_be(uint8_t *dst, uint8_t r, uint8_t g, uint8_t b) {
    uint16_t px = static_cast<uint16_t>(
        ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3)
    );
    dst[0] = static_cast<uint8_t>((px >> 8) & 0xFFu);
    dst[1] = static_cast<uint8_t>(px & 0xFFu);
}

void test_ov2640_gain_decode() {
    using stovelink_cam::decode_ov2640_gain_x100;
    TEST_ASSERT_EQUAL_UINT16(100, decode_ov2640_gain_x100(0x00));   // 1.00x
    TEST_ASSERT_EQUAL_UINT16(150, decode_ov2640_gain_x100(0x08));   // 1.50x
    TEST_ASSERT_EQUAL_UINT16(200, decode_ov2640_gain_x100(0x10));   // 2.00x
    TEST_ASSERT_EQUAL_UINT16(400, decode_ov2640_gain_x100(0x30));   // 4.00x
    TEST_ASSERT_EQUAL_UINT16(800, decode_ov2640_gain_x100(0x70));   // 8.00x
    TEST_ASSERT_EQUAL_UINT16(1600, decode_ov2640_gain_x100(0xF0));  // 16.00x
    TEST_ASSERT_EQUAL_UINT16(3100, decode_ov2640_gain_x100(0xFF));  // 31.00x
}

void test_clamp_roi() {
    using stovelink_cam::clamp_roi;
    auto r1 = clamp_roi({200, 150, 50, 50}, 160, 120);
    TEST_ASSERT_EQUAL_UINT16(159, r1.x);
    TEST_ASSERT_EQUAL_UINT16(119, r1.y);
    TEST_ASSERT_EQUAL_UINT16(1, r1.w);
    TEST_ASSERT_EQUAL_UINT16(1, r1.h);

    auto r2 = clamp_roi({100, 80, 100, 100}, 160, 120);
    TEST_ASSERT_EQUAL_UINT16(100, r2.x);
    TEST_ASSERT_EQUAL_UINT16(80, r2.y);
    TEST_ASSERT_EQUAL_UINT16(60, r2.w);
    TEST_ASSERT_EQUAL_UINT16(40, r2.h);

    auto r3 = clamp_roi({10, 20, 0, 0}, 160, 120);
    TEST_ASSERT_EQUAL_UINT16(10, r3.x);
    TEST_ASSERT_EQUAL_UINT16(20, r3.y);
    TEST_ASSERT_EQUAL_UINT16(150, r3.w);
    TEST_ASSERT_EQUAL_UINT16(100, r3.h);
}

void test_grayscale_roi_mean_and_flicker() {
    using namespace stovelink_cam;
    const uint16_t W = 160, H = 120;
    const RoiRect roi = {32, 24, 96, 72};  // Exact 3x3 pixels per output cell

    BurstProcessor proc;
    proc.reset(W, H, roi, false);

    // 4 frames:
    //   - Outside ROI: 255 (ignored)
    //   - Inside ROI left half (ox < 16): steady coal bed = 40
    //   - Inside ROI right half (ox >= 16): flickering flame = [100, 140, 100, 140]
    //     mean = 120, sample std = sqrt(1600 / 3) = 23.0940
    const uint8_t flame_vals[4] = {100, 140, 100, 140};
    std::vector<uint8_t> frame(W * H);

    for (int f = 0; f < 4; ++f) {
        std::fill(frame.begin(), frame.end(), 255);
        for (uint16_t y = roi.y; y < roi.y + roi.h; ++y) {
            for (uint16_t x = roi.x; x < roi.x + roi.w; ++x) {
                bool right_half = (x - roi.x) >= (roi.w / 2);
                frame[y * W + x] = right_half ? flame_vals[f] : 40;
            }
        }
        TEST_ASSERT_TRUE(proc.add_frame(frame.data(), frame.size()));
    }

    TEST_ASSERT_EQUAL_UINT8(4, proc.frame_count());
    float std_grid[GRID_PIXELS];
    proc.compute_std_grid(std_grid);

    const float expected_flame_std = std::sqrt(1600.0f / 3.0f);
    for (int oy = 0; oy < GRID_HEIGHT; ++oy) {
        for (int ox = 0; ox < GRID_WIDTH; ++ox) {
            size_t idx = static_cast<size_t>(oy) * GRID_WIDTH + ox;
            if (ox < 16) {
                TEST_ASSERT_FLOAT_WITHIN(0.01f, 40.0f, proc.mean_grid()[idx]);
                TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, std_grid[idx]);
            } else {
                TEST_ASSERT_FLOAT_WITHIN(0.01f, 120.0f, proc.mean_grid()[idx]);
                TEST_ASSERT_FLOAT_WITHIN(0.02f, expected_flame_std, std_grid[idx]);
            }
        }
    }
}

void test_rgb565_bands_and_packet_serialization() {
    using namespace stovelink_cam;
    const uint16_t W = 160, H = 120;
    BurstProcessor proc;
    proc.reset(W, H, {0, 0, W, H}, true);

    // 3 horizontal bands:
    //   Top third (y=0..39):   blue secondary burn (R=0,   G=0,   B=248)
    //   Mid third (y=40..79):  yellow flame        (R=248, G=252, B=0)
    //   Bot third (y=80..119): red coals           (R=248, G=0,   B=0)
    std::vector<uint8_t> frame(W * H * 2);
    for (uint16_t y = 0; y < H; ++y) {
        uint8_t r = 0, g = 0, b = 0;
        if (y < 40) {
            b = 248;
        } else if (y < 80) {
            r = 248;
            g = 252;
        } else {
            r = 248;
        }
        for (uint16_t x = 0; x < W; ++x) {
            write_rgb565_be(&frame[(y * W + x) * 2], r, g, b);
        }
    }

    TEST_ASSERT_TRUE(proc.add_frame(frame.data(), frame.size()));
    TEST_ASSERT_TRUE(proc.add_frame(frame.data(), frame.size()));

    uint8_t bands[9];
    proc.compute_rgb_bands(bands);
    TEST_ASSERT_EQUAL_UINT8(0, bands[0]);
    TEST_ASSERT_EQUAL_UINT8(0, bands[1]);
    TEST_ASSERT_TRUE(bands[2] >= 248);
    TEST_ASSERT_TRUE(bands[3] >= 248 && bands[4] >= 252);
    TEST_ASSERT_EQUAL_UINT8(0, bands[5]);
    TEST_ASSERT_TRUE(bands[6] >= 248);
    TEST_ASSERT_EQUAL_UINT8(0, bands[7]);
    TEST_ASSERT_EQUAL_UINT8(0, bands[8]);

    ExposureMeta meta = {};
    meta.aec_value = 612;
    meta.agc_gain_raw = 0x18;  // 2 * (1 + 8/16) = 3.00x -> 300
    meta.sensor_yavg = 95;
    meta.flags = FLAG_AEC_ENABLED | FLAG_AGC_ENABLED | FLAG_AWB_ENABLED;

    uint8_t pkt[PACKET_SIZE];
    size_t len = proc.serialize_packet(pkt, sizeof(pkt), 42, 123456, 1180, 100, meta);
    TEST_ASSERT_EQUAL_UINT(PACKET_SIZE, len);
    TEST_ASSERT_EQUAL_INT(0, std::memcmp(pkt, "SLCM", 4));
    TEST_ASSERT_EQUAL_UINT8(PROTOCOL_VERSION, pkt[4]);
    TEST_ASSERT_TRUE((pkt[5] & FLAG_RGB565) != 0);
    TEST_ASSERT_TRUE((pkt[5] & FLAG_HAS_RGB_BANDS) != 0);
    TEST_ASSERT_EQUAL_UINT16(HEADER_SIZE, read_u16_le(pkt + 6));
    TEST_ASSERT_EQUAL_UINT32(42, read_u32_le(pkt + 8));
    TEST_ASSERT_EQUAL_UINT32(123456, read_u32_le(pkt + 12));
    TEST_ASSERT_EQUAL_UINT16(1180, read_u16_le(pkt + 16));
    TEST_ASSERT_EQUAL_UINT16(612, read_u16_le(pkt + 18));
    TEST_ASSERT_EQUAL_UINT8(0x18, pkt[20]);
    TEST_ASSERT_EQUAL_UINT8(2, pkt[21]);
    TEST_ASSERT_EQUAL_UINT16(100, read_u16_le(pkt + 22));
    TEST_ASSERT_EQUAL_UINT16(160, read_u16_le(pkt + 32));
    TEST_ASSERT_EQUAL_UINT16(120, read_u16_le(pkt + 34));
    TEST_ASSERT_EQUAL_UINT8(32, pkt[36]);
    TEST_ASSERT_EQUAL_UINT8(24, pkt[37]);
    TEST_ASSERT_EQUAL_UINT16(300, read_u16_le(pkt + 38));
    TEST_ASSERT_EQUAL_UINT8(95, pkt[49]);

    uint16_t top_centi = read_u16_le(pkt + HEADER_SIZE);
    uint16_t mid_centi = read_u16_le(pkt + HEADER_SIZE + (8 * 32) * 2);
    uint16_t top_std_centi = read_u16_le(pkt + HEADER_SIZE + GRID_PIXELS * 2);
    TEST_ASSERT_FLOAT_WITHIN(1.5f, 29.0f, top_centi / 100.0f);
    TEST_ASSERT_FLOAT_WITHIN(1.5f, 226.0f, mid_centi / 100.0f);
    TEST_ASSERT_EQUAL_UINT16(0, top_std_centi);
}

void test_small_roi_upsample_safety() {
    using namespace stovelink_cam;
    BurstProcessor proc;
    proc.reset(160, 120, {70, 50, 20, 15}, false);
    std::vector<uint8_t> frame(160 * 120, 88);
    TEST_ASSERT_TRUE(proc.add_frame(frame.data(), frame.size()));
    for (size_t i = 0; i < GRID_PIXELS; ++i) {
        TEST_ASSERT_FLOAT_WITHIN(0.01f, 88.0f, proc.mean_grid()[i]);
    }
}

}  // namespace

void setUp() {}
void tearDown() {}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_ov2640_gain_decode);
    RUN_TEST(test_clamp_roi);
    RUN_TEST(test_grayscale_roi_mean_and_flicker);
    RUN_TEST(test_rgb565_bands_and_packet_serialization);
    RUN_TEST(test_small_roi_upsample_safety);
    return UNITY_END();
}
