// One depth frame from the time-of-flight sensor (rover-bot#143). Row 0 is the top row of the sensor's view,
// column 0 its left column, as seen from behind the sensor looking out.
#pragma once
#include <array>
#include <cstdint>

namespace rover::slam {

struct TofFrame {
    static constexpr int kMaxSide = 8;
    std::uint64_t boot_ns = 0;      // CLOCK_BOOTTIME at the end of the read
    std::uint8_t side = 8;          // 4 or 8: the frame is side x side
    std::uint8_t reserved[7] = {};
    std::array<std::uint16_t, kMaxSide * kMaxSide> range_mm{};   // NOLINT(bugprone-implicit-widening-of-multiplication-result) 0 = no target in this zone
    std::array<std::uint16_t, kMaxSide * kMaxSide> sigma_mm{};   // NOLINT(bugprone-implicit-widening-of-multiplication-result) the sensor's own estimate of the range's sd
    std::array<std::uint8_t, kMaxSide * kMaxSide> status{};      // NOLINT(bugprone-implicit-widening-of-multiplication-result) the sensor's target status code, as it gives it
    std::array<std::uint8_t, kMaxSide * kMaxSide> valid{};       // NOLINT(bugprone-implicit-widening-of-multiplication-result) 1 = a range the sensor vouches for (status 5 or 9 per ST), else 0
};

}  // namespace rover::slam
