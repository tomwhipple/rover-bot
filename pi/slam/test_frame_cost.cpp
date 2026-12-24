// Test of the run's cost per frame (pi/slam/frame_cost.hpp, rover-bot#38): the percentiles from the fixed histogram, the maximum, the budget
// count, the dropped and offered frames as differences over the run, a new run starting from nothing, and the lines' names.
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <string>

#include "frame_cost.hpp"

namespace {

using rover::slam::FrameCostRun;

int failures = 0;
void check(bool ok, const char* what) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s\n", what);
    ++failures;
  }
}

std::map<std::string, std::string> as_map(const std::vector<std::pair<std::string, std::string>>& kv) {
  std::map<std::string, std::string> m;
  for (const auto& p : kv) m[p.first] = p.second;
  return m;
}
double val(const std::map<std::string, std::string>& m, const char* k) {
  const auto it = m.find(k);
  if (it == m.end()) {
    std::fprintf(stderr, "FAIL: no line %s\n", k);
    ++failures;
    return -1;
  }
  return std::atof(it->second.c_str());
}

}  // namespace

int main() {
  FrameCostRun fc;
  FrameCostRun::Counters now;  // what the frame path says: the process's counts so far
  now.offered = 1000;
  now.dropped_core = 3;
  now.dropped_recorder = 1;
  fc.set_counters([&now]() { return now; });

  // Frames before the run begins do not count.
  fc.note(50 * 1000000LL, 0);
  fc.extras_begin("");

  // 100 frames: 90 at 6.2 ms, 9 at 10.2 ms, one at 30 ms; latency 40 ms, one at 49 ms.
  for (int i = 0; i < 90; ++i) fc.note(6200000, 40000000);
  for (int i = 0; i < 9; ++i) fc.note(10200000, 40000000);
  fc.note(30000000, 49000000);
  now.offered += 101;
  now.dropped_core += 2;
  now.dropped_recorder += 0;

  auto m = as_map(fc.extras_end());
  check(val(m, "frame_cost_frames") == 100, "100 frames in the run, not 101");
  check(val(m, "frame_cost_p50_ms") == 6.5, "p50: upper edge of the 6.0-6.5 bucket");
  check(val(m, "frame_cost_p95_ms") == 10.5, "p95: upper edge of the 10.0-10.5 bucket");
  check(val(m, "frame_cost_p99_ms") == 30.5, "p99 reaches the one slow frame");
  check(val(m, "frame_cost_max_ms") == 30.0, "max is exact");
  check(val(m, "frame_cost_mean_ms") > 6.7 && val(m, "frame_cost_mean_ms") < 6.9, "mean");
  check(val(m, "frame_cost_over_budget_frames") == 1, "one frame over 14 ms");
  check(val(m, "frame_latency_max_ms") == 49.0, "latency max");
  check(val(m, "frames_offered") == 101, "offered over the run");
  check(val(m, "frames_taken") == 100, "taken by the core");
  check(val(m, "frames_dropped_core_queue") == 2, "dropped by the core's queue over the run only");
  check(val(m, "frames_dropped_recorder_queue") == 0, "none dropped by the recorder's");
  check(m.count("frame_rate_hz") == 1, "the rate is there");

  // A frame over the histogram's range reads as the exact maximum.
  fc.extras_begin("");
  fc.note(90 * 1000000LL, 0);
  m = as_map(fc.extras_end());
  check(val(m, "frame_cost_p95_ms") == 90.0, "overflow bucket reads as the maximum");
  check(val(m, "frame_cost_frames") == 1, "a new run starts from nothing");

  // A run with no frames says zeros, not garbage.
  fc.extras_begin("");
  m = as_map(fc.extras_end());
  check(val(m, "frame_cost_frames") == 0 && val(m, "frame_cost_p95_ms") == 0 && val(m, "frame_cost_max_ms") == 0, "an empty run");

  if (failures == 0) std::printf("test_frame_cost: ok\n");
  return failures == 0 ? 0 : 1;
}
