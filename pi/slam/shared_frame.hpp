// pi/slam/shared_frame.hpp: the filter's frame in the map's (C o O of live_correction.hpp), as the bus thread reads it for every pose
// message while rs-map changes it after a correction. A seqlock: the writer is one thread, readers retry while it writes.
#ifndef ROVER_SLAM_SHARED_FRAME_HPP
#define ROVER_SLAM_SHARED_FRAME_HPP

#include <atomic>
#include <cstdint>

#include "frame_origin.hpp"

namespace rover {
namespace slam {

class SharedFrame {
 public:
  // `corrected_boot_ns`: the boot time of the correction that made this value (0: none yet).
  void store(const FrameOrigin& f, std::int64_t corrected_boot_ns) {
    seq_.fetch_add(1, std::memory_order_acq_rel);  // odd: being written
    on_.store(f.on, std::memory_order_relaxed);
    x_.store(f.x, std::memory_order_relaxed);
    y_.store(f.y, std::memory_order_relaxed);
    h_.store(f.heading, std::memory_order_relaxed);
    corrected_ns_.store(corrected_boot_ns, std::memory_order_relaxed);
    seq_.fetch_add(1, std::memory_order_acq_rel);
  }
  FrameOrigin load(std::int64_t* corrected_boot_ns) const {
    for (;;) {
      const std::uint32_t a = seq_.load(std::memory_order_acquire);
      if ((a & 1u) != 0) continue;
      FrameOrigin f;
      f.on = on_.load(std::memory_order_relaxed);
      f.x = x_.load(std::memory_order_relaxed);
      f.y = y_.load(std::memory_order_relaxed);
      f.heading = h_.load(std::memory_order_relaxed);
      const std::int64_t c = corrected_ns_.load(std::memory_order_relaxed);
      if (seq_.load(std::memory_order_acquire) == a) {
        if (corrected_boot_ns != nullptr) *corrected_boot_ns = c;
        return f;
      }
    }
  }

 private:
  std::atomic<std::uint32_t> seq_{0};
  std::atomic<bool> on_{false};
  std::atomic<double> x_{0}, y_{0}, h_{0};
  std::atomic<std::int64_t> corrected_ns_{0};
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_SHARED_FRAME_HPP
