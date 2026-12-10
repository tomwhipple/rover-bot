// pi/slam/camera_view_publisher.hpp: takes the camera view messages (camera_view.hpp) off the ring rs-map fills and encodes and puts them, on the bus
// thread. No zenoh in here: the tests give it a ring of their own and a put that records, as the pose publisher's.
//
// rs-map (where the camera layer runs) makes a CameraViewMsg at about slam_camera_view_hz and at every stop decision and puts the struct in the ring; the
// encode, the clock conversion and the put are this thread's. When several are waiting only the newest goes out (each stands alone: it describes one
// frame) and the rest are counted as skipped. The encode is one pass into a stack buffer (kMaxCameraViewBytes), allocation-free.
#ifndef ROVER_SLAM_CAMERA_VIEW_PUBLISHER_HPP
#define ROVER_SLAM_CAMERA_VIEW_PUBLISHER_HPP

#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>

#include "boot_clock.hpp"
#include "camera_view.hpp"
#include "spsc_ring.hpp"

namespace rover {
namespace slam {

struct CameraViewStats {
  std::uint64_t published = 0;
  std::uint64_t skipped = 0;          // replaced by a newer one before they were sent
  std::uint64_t encode_failures = 0;  // did not fit the buffer (never, at kMaxCameraViewBytes)
  std::uint64_t put_failures = 0;
  std::int64_t encode_ns_sum = 0, encode_ns_max = 0;
  std::uint64_t bytes_sum = 0, bytes_max = 0;  // the encoded sizes
};

class CameraViewPublisher {
 public:
  explicit CameraViewPublisher(std::string camera = "mast") : camera_(std::move(camera)) {}

  // Sends the newest message in `ring` (none: false). `put(bytes, len)` returns false when the bus refused it.
  template <class Put>
  bool drain(SpscRing<CameraViewMsg>* ring, Put&& put, bool synced) {
    bool have = false;
    while (CameraViewMsg* m = ring->front()) {
      if (have) ++stats_.skipped;
      newest_ = *m;
      have = true;
      ring->pop();
    }
    if (!have) return false;
    unsigned char buf[kMaxCameraViewBytes];
    const std::int64_t t0 = boot_ns();
    const std::int64_t wall = wall_ns();
    CameraViewStamp st;
    st.source_time_ns = static_cast<std::uint64_t>(wall);
    st.synced = synced;
    st.seq = seq_ + 1;
    st.frame_ns = static_cast<std::uint64_t>(wall - (t0 - newest_.b.t_ns));  // the frame's exposure on the UTC clock
    st.camera = camera_.c_str();
    const std::size_t n = encode_camera_view(newest_, st, buf, sizeof buf);
    const std::int64_t t1 = boot_ns();
    if (n == 0) {
      ++stats_.encode_failures;
      return false;
    }
    const bool ok = put(buf, n);
    ++seq_;
    stats_.encode_ns_sum += t1 - t0;
    if (t1 - t0 > stats_.encode_ns_max) stats_.encode_ns_max = t1 - t0;
    stats_.bytes_sum += n;
    if (n > stats_.bytes_max) stats_.bytes_max = n;
    if (!ok) {
      ++stats_.put_failures;
      return false;
    }
    ++stats_.published;
    return true;
  }

  const CameraViewStats& stats() const { return stats_; }

 private:
  std::string camera_;
  std::uint64_t seq_ = 0;
  CameraViewMsg newest_;
  CameraViewStats stats_;
};

// rs-map's side: decides when a view is due (about `hz` a second, and at every stop decision) and puts it in the ring. No clock of its own: `now` is the
// boot clock. The slot is filled in place (the struct is built where it will be read), so the cost on rs-map is the build and nothing else.
class CameraViewFeed {
 public:
  CameraViewFeed(SpscRing<CameraViewMsg>* ring, double hz) : ring_(ring), period_ns_(hz > 0 ? static_cast<std::int64_t>(1e9 / hz) : 0) {}

  bool enabled() const { return ring_ != nullptr && period_ns_ > 0; }

  // One pass of rs-map's loop, after the frame's layers and the explorer have run. `bands` is the mapper's for the newest frame; `g` its geometry (still
  // at that frame's pan); `cam` the range layer's answer for it; `note` the explorer's or null. Returns whether a message was queued.
  bool step(std::int64_t now, const CameraViewBands& bands, const FloorGeometry& g, const CameraStopConfig& sc, double half_m, const CameraRangeIn* cam,
            const CameraStopNote* note) {
    if (!enabled() || !bands.have || bands.seq == 0) return false;
    const bool decision = note != nullptr && note->verdict_n != last_decision_n_;
    const bool new_frame = bands.seq != last_seq_;
    const bool due = new_frame && (last_t_ == 0 || now - last_t_ >= period_ns_);
    if (!due && !decision) return false;
    CameraViewMsg* slot = ring_->claim();
    if (slot == nullptr) return false;  // the bus thread has fallen behind: the next pass makes a newer one
    build_camera_view(bands, g, sc, half_m, cam, note, now, slot);
    ring_->publish();
    last_t_ = now;
    last_seq_ = bands.seq;
    if (note != nullptr) last_decision_n_ = note->verdict_n;
    ++made_;
    return true;
  }
  std::uint64_t made() const { return made_; }

 private:
  SpscRing<CameraViewMsg>* ring_;
  std::int64_t period_ns_;
  std::int64_t last_t_ = 0;
  std::uint64_t last_seq_ = 0, last_decision_n_ = 0, made_ = 0;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_CAMERA_VIEW_PUBLISHER_HPP
