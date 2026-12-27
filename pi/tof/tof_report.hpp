// pi/tof/tof_report.hpp: the lines tof_dump --stats says about the frames, apart so that the host test can read them
// (pi/tof/test_vl53l8cx.cpp). The bench tool's only; roverslam does not include it.
#ifndef ROVER_TOF_TOF_REPORT_HPP
#define ROVER_TOF_TOF_REPORT_HPP

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdio>

#include "vl53l8cx.hpp"

namespace rover {
namespace tof {

inline double frame_rate(const Stats& s, double run_s) { return run_s > 0 ? static_cast<double>(s.frames) / run_s : 0.0; }

inline void print_frames(std::FILE* out, const Stats& s, double run_s, int hz) {
  const auto u = [](std::uint64_t v) { return static_cast<unsigned long long>(v); };
  std::fprintf(out, "frames: %llu in %.2f s = %.2f Hz (asked %d Hz); missed by the clock %llu, corrupted %llu, refused %llu; longest gap %.0f ms\n", u(s.frames),
               run_s, frame_rate(s, run_s), hz, u(s.frames_missed), u(s.corrupted), u(s.rejected), static_cast<double>(s.max_frame_gap_ns) / 1e6);
  // Not a loss: the real sensor's count does not go up by one a frame (vl53l8cx.hpp, FRAMES LOST).
  std::fprintf(out, "stream count (the sensor's own byte, not a count of lost frames): +1 from frame to frame %llu times, anything else %llu", u(s.count_steps_one),
               u(s.count_steps_other));
  const std::size_t n = static_cast<std::size_t>(std::min<std::uint64_t>(s.count_steps_other, kCountStepsKept));
  for (std::size_t i = 0; i < n; ++i) {
    std::fprintf(out, "%s frame %llu %u>%u", i == 0 ? ":" : ",", u(s.count_step[i].frame), s.count_step[i].from, s.count_step[i].to);
  }
  std::fprintf(out, "%s\n", s.count_steps_other > kCountStepsKept ? ", ..." : "");
}

// The line to hold against the pass table of rover-bot#143, Next 1. Its limits are for the wheels still. The table says "the asked
// rate" with no tolerance: 2 % under it is this tool's reading (the clean runs on record gave 0.6 to 1.6 % over).
constexpr double kPassRateFraction = 0.98;

inline bool print_pass_row(std::FILE* out, const Stats& s, double run_s, int hz) {
  const double rate = frame_rate(s, run_s);
  const bool ok = s.frames > 0 && rate >= kPassRateFraction * hz && s.bus_errors == 0 && s.corrupted == 0;
  std::fprintf(out, "PASS TABLE tof, %.0f s: rate %.2f Hz (asked %d, limit %.2f), bus errors %llu (limit 0), corrupted %llu (limit 0): %s the limits at rest\n", run_s,
               rate, hz, kPassRateFraction * hz, static_cast<unsigned long long>(s.bus_errors), static_cast<unsigned long long>(s.corrupted), ok ? "within" : "OUTSIDE");
  return ok;
}

}  // namespace tof
}  // namespace rover

#endif  // ROVER_TOF_TOF_REPORT_HPP
