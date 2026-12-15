// One depth frame from the time-of-flight sensor (rover-bot#143). Row 0 is the top row of the sensor's view,
// column 0 its left column, as seen from behind the sensor looking out.
#pragma once
#include <array>
#include <cstddef>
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

// The frame as the scene is, from the frame as this mount's sensor gives it: columns flipped left to right and/or rows top to bottom (the mount's
// orientation, slam_tof_flip_cols / slam_tof_flip_rows; rover-bot#240). In place; a side x side frame, side 4 or 8.
inline void orient_tof(TofFrame* f, bool flip_cols, bool flip_rows) {
    if (!flip_cols && !flip_rows) return;
    const int n = f->side;
    if (n < 1 || n > TofFrame::kMaxSide) return;
    TofFrame o = *f;
    for (int r = 0; r < n; ++r) {
        for (int c = 0; c < n; ++c) {
            const int rr = flip_rows ? n - 1 - r : r;
            const int cc = flip_cols ? n - 1 - c : c;
            const std::size_t un = static_cast<std::size_t>(n);
            const std::size_t from = static_cast<std::size_t>(rr) * un + static_cast<std::size_t>(cc);
            const std::size_t to = static_cast<std::size_t>(r) * un + static_cast<std::size_t>(c);
            o.range_mm[to] = f->range_mm[from];
            o.sigma_mm[to] = f->sigma_mm[from];
            o.status[to] = f->status[from];
            o.valid[to] = f->valid[from];
        }
    }
    *f = o;
}

}  // namespace rover::slam
