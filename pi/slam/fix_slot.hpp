// pi/slam/fix_slot.hpp: the way a pose fix (odometry.hpp PoseFix) gets from the station worker (rs-map, where the corrector runs) to the thread that
// owns the odometry filter (rs-core). One slot: the worker posts the newest fix (an unconsumed older one is replaced and counted), the core looks at one
// atomic flag per frame and, when it is set, takes the fix under a try-lock and applies it before the frame's step. Nothing else crosses: the filter's
// covariance changes, its pose does not (docs/2026-12-08-pose-corrections.md, "the frames").
//
// On the camera's per-frame path the cost is one relaxed-acquire load of an atomic flag (pending()); the rest runs once per accepted fix, a few a run.
// The counters are atomics so that the status line and the trace can read them from any thread.
#ifndef ROVER_SLAM_FIX_SLOT_HPP
#define ROVER_SLAM_FIX_SLOT_HPP

#include <atomic>
#include <cstdint>
#include <mutex>

#include "odometry.hpp"

namespace rover {
namespace slam {

class FixSlot {
 public:
  // rs-map: the fix for the filter. Replaces one that was never taken.
  void post(const PoseFix& f) {
    std::lock_guard<std::mutex> g(mu_);
    if (pending_.load(std::memory_order_relaxed)) dropped_.fetch_add(1, std::memory_order_relaxed);
    fix_ = f;
    pending_.store(true, std::memory_order_release);
    posted_.fetch_add(1, std::memory_order_relaxed);
  }

  // rs-core, every frame: is there a fix? (one load)
  bool pending() const { return pending_.load(std::memory_order_acquire); }

  // rs-core: takes the fix when nobody holds the slot (a producer mid-copy: the next frame will). False: nothing taken.
  bool take(PoseFix* out) {
    std::unique_lock<std::mutex> g(mu_, std::try_to_lock);
    if (!g.owns_lock() || !pending_.load(std::memory_order_relaxed)) return false;
    *out = fix_;
    pending_.store(false, std::memory_order_release);
    return true;
  }

  // rs-core: what became of a fix it applied or refused.
  void done(const FixResult& r) {
    switch (r.why) {
      case kFixApplied: applied_.fetch_add(1, std::memory_order_relaxed); break;
      case kFixGated: gated_.fetch_add(1, std::memory_order_relaxed); break;
      case kFixHeadingSkipped: skipped_.fetch_add(1, std::memory_order_relaxed); break;
      default: degenerate_.fetch_add(1, std::memory_order_relaxed); break;
    }
    if (r.applied) {
      if (r.heading_used) heading_used_.fetch_add(1, std::memory_order_relaxed);
      last_pos_before_mm_.store(static_cast<std::int32_t>(r.pos_sd_before * 1000.0), std::memory_order_relaxed);
      last_pos_after_mm_.store(static_cast<std::int32_t>(r.pos_sd_after * 1000.0), std::memory_order_relaxed);
      if ((r.flags_before & kFlagLost) != 0 && (r.flags_after & kFlagLost) == 0) lost_cleared_.fetch_add(1, std::memory_order_relaxed);
      if ((r.flags_before & kFlagUncertain) != 0 && (r.flags_after & kFlagUncertain) == 0) uncertain_cleared_.fetch_add(1, std::memory_order_relaxed);
    }
  }

  struct Counts {
    std::uint64_t posted = 0, dropped = 0, applied = 0, gated = 0, heading_skipped = 0, degenerate = 0, heading_used = 0, lost_cleared = 0, uncertain_cleared = 0;
    int last_pos_before_mm = 0, last_pos_after_mm = 0;
  };
  Counts counts() const {
    Counts c;
    c.posted = posted_.load(std::memory_order_relaxed);
    c.dropped = dropped_.load(std::memory_order_relaxed);
    c.applied = applied_.load(std::memory_order_relaxed);
    c.gated = gated_.load(std::memory_order_relaxed);
    c.heading_skipped = skipped_.load(std::memory_order_relaxed);
    c.degenerate = degenerate_.load(std::memory_order_relaxed);
    c.heading_used = heading_used_.load(std::memory_order_relaxed);
    c.lost_cleared = lost_cleared_.load(std::memory_order_relaxed);
    c.uncertain_cleared = uncertain_cleared_.load(std::memory_order_relaxed);
    c.last_pos_before_mm = last_pos_before_mm_.load(std::memory_order_relaxed);
    c.last_pos_after_mm = last_pos_after_mm_.load(std::memory_order_relaxed);
    return c;
  }

 private:
  std::mutex mu_;
  PoseFix fix_;
  std::atomic<bool> pending_{false};
  std::atomic<std::uint64_t> posted_{0}, dropped_{0}, applied_{0}, gated_{0}, skipped_{0}, degenerate_{0}, heading_used_{0}, lost_cleared_{0}, uncertain_cleared_{0};
  std::atomic<std::int32_t> last_pos_before_mm_{0}, last_pos_after_mm_{0};
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_FIX_SLOT_HPP
