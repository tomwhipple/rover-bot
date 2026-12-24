// pi/slam/frame_cost.hpp: what each frame cost the core over one run, and whether the run got every frame (rover-bot#38).
//
// The process summary (summary.hpp) has the front end's mean and largest cost per frame, but only at process exit, and roverslam
// runs as a service whose runs are recordings of their own: a run's meta never carried it. This is a RunExtras, so its lines go to the run's
// run.txt and, with the "run_" prefix, to the run's meta.txt when the run ends:
//   run_frame_cost_frames, _mean_ms, _p50_ms, _p95_ms, _p99_ms, _max_ms   the whole on_frame call (front end included) per frame
//   run_frame_cost_over_budget_frames                                     frames over kBudgetMs (14 ms: the budget on two OpenCV threads)
//   run_frame_latency_mean_ms, _max_ms                                    capture to the core taking the frame
//   run_frames_offered, run_frames_taken, run_frames_dropped_core_queue, run_frames_dropped_recorder_queue
//   run_frame_rate_hz                                                     frames taken by the core over the run's seconds
// The percentiles come from a fixed histogram (kBucketMs wide, to kMaxMs, one bucket beyond): each is the upper edge of the bucket the
// rank falls in, so it reads up to one bucket high. The maximum is exact. Nothing allocates after construction.
#ifndef ROVER_SLAM_FRAME_COST_HPP
#define ROVER_SLAM_FRAME_COST_HPP

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "run_observer.hpp"

namespace rover {
namespace slam {

class FrameCostRun : public RunExtras {
 public:
  static constexpr double kBucketMs = 0.5;
  static constexpr int kBuckets = 80;  // 0 .. 40 ms; the last bucket takes anything longer
  static constexpr double kBudgetMs = 14.0;

  // The counters of the frame path since the process began (the run's lines are the difference over the run).
  struct Counters {
    std::uint64_t offered = 0, dropped_core = 0, dropped_recorder = 0;
  };

  FrameCostRun() = default;

  // Once, before the first frame.
  void set_counters(std::function<Counters()> f) { counters_ = std::move(f); }

  // The core thread, after each frame: the whole call's cost and the frame's latency at arrival (ns). No allocation.
  void note(std::int64_t cost_ns, std::int64_t latency_ns) {
    std::lock_guard<std::mutex> g(mu_);
    const double ms = static_cast<double>(cost_ns) / 1e6;
    int b = static_cast<int>(ms / kBucketMs);
    if (b < 0) b = 0;
    if (b >= kBuckets) b = kBuckets;
    ++hist_[b];
    ++n_;
    sum_ns_ += cost_ns;
    if (cost_ns > max_ns_) max_ns_ = cost_ns;
    if (ms > kBudgetMs) ++over_;
    lat_sum_ns_ += latency_ns;
    if (latency_ns > lat_max_ns_) lat_max_ns_ = latency_ns;
  }

  std::vector<std::pair<std::string, std::string>> extras_begin(const std::string&) override {
    std::lock_guard<std::mutex> g(mu_);
    reset_locked();
    at_begin_ = counters_ ? counters_() : Counters();
    t_begin_ = std::chrono::steady_clock::now();
    return {};
  }

  std::vector<std::pair<std::string, std::string>> extras_end() override {
    std::lock_guard<std::mutex> g(mu_);
    const Counters c = counters_ ? counters_() : Counters();
    const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_begin_).count();
    std::vector<std::pair<std::string, std::string>> kv;
    const auto num = [](std::uint64_t v) { return std::to_string(v); };
    const auto dec = [](double v, int d) {
      char b[48];
      std::snprintf(b, sizeof b, "%.*f", d, v);
      return std::string(b);
    };
    const double n = n_ > 0 ? static_cast<double>(n_) : 1.0;
    kv.emplace_back("frame_cost_frames", num(n_));
    kv.emplace_back("frame_cost_mean_ms", dec(static_cast<double>(sum_ns_) / n / 1e6, 2));
    kv.emplace_back("frame_cost_p50_ms", dec(percentile_locked(0.50), 2));
    kv.emplace_back("frame_cost_p95_ms", dec(percentile_locked(0.95), 2));
    kv.emplace_back("frame_cost_p99_ms", dec(percentile_locked(0.99), 2));
    kv.emplace_back("frame_cost_max_ms", dec(static_cast<double>(max_ns_) / 1e6, 2));
    kv.emplace_back("frame_cost_over_budget_frames", num(over_));
    kv.emplace_back("frame_latency_mean_ms", dec(static_cast<double>(lat_sum_ns_) / n / 1e6, 2));
    kv.emplace_back("frame_latency_max_ms", dec(static_cast<double>(lat_max_ns_) / 1e6, 2));
    const auto diff = [](std::uint64_t now, std::uint64_t then) { return now >= then ? now - then : std::uint64_t(0); };
    const std::uint64_t taken = n_;  // the frames the core worked on in the run
    kv.emplace_back("frames_offered", num(diff(c.offered, at_begin_.offered)));
    kv.emplace_back("frames_taken", num(taken));
    kv.emplace_back("frames_dropped_core_queue", num(diff(c.dropped_core, at_begin_.dropped_core)));
    kv.emplace_back("frames_dropped_recorder_queue", num(diff(c.dropped_recorder, at_begin_.dropped_recorder)));
    kv.emplace_back("frame_rate_hz", dec(secs > 0 ? static_cast<double>(taken) / secs : 0, 2));
    return kv;
  }

 private:
  void reset_locked() {
    for (std::uint64_t& h : hist_) h = 0;
    n_ = over_ = 0;
    sum_ns_ = max_ns_ = lat_sum_ns_ = lat_max_ns_ = 0;
  }
  // The upper edge (ms) of the bucket holding rank q; the overflow bucket reads as the exact maximum.
  double percentile_locked(double q) const {
    if (n_ == 0) return 0;
    std::uint64_t rank = static_cast<std::uint64_t>(q * static_cast<double>(n_));
    if (rank >= n_) rank = n_ - 1;
    std::uint64_t seen = 0;
    for (int b = 0; b <= kBuckets; ++b) {
      seen += hist_[b];
      if (seen > rank) return b == kBuckets ? static_cast<double>(max_ns_) / 1e6 : (b + 1) * kBucketMs;
    }
    return static_cast<double>(max_ns_) / 1e6;
  }

  std::mutex mu_;  // the core thread notes, rs-map begins and ends: one uncontended lock a frame
  std::function<Counters()> counters_;
  Counters at_begin_;
  std::chrono::steady_clock::time_point t_begin_ = std::chrono::steady_clock::now();
  std::uint64_t hist_[kBuckets + 1] = {};
  std::uint64_t n_ = 0, over_ = 0;
  std::int64_t sum_ns_ = 0, max_ns_ = 0, lat_sum_ns_ = 0, lat_max_ns_ = 0;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_FRAME_COST_HPP
