// pi/slam/pose_publisher.hpp: takes the filter's frame results off a queue and turns them into
// PoseEstimate messages for a `put` function (the bus thread's, bus_source.hpp). No zenoh in here: the tests
// give it a queue of their own and a put that records.
//
// It runs on the bus thread, never on rs-core: the core pushes a result into an SpscRing (slam_app.hpp)
// and goes on. Here a result costs one encode into a stack buffer (pose_encode.hpp, no allocation) and
// the put (zenoh copies the bytes once: the bus thread's allocation, off every hot path). Each pose
// stands alone and the newest replaces the last, so when this thread has fallen behind and several
// results are waiting, only the newest is published and the others are counted as skipped.
//
// The pose is published once for each frame the filter ran on: 15 a second while the camera runs, and
// none when it does not. That is deliberate: a pose the filter did not compute must not be published
// as a fresh one, and the console shows a pose older than two seconds as stale.
#ifndef ROVER_SLAM_POSE_PUBLISHER_HPP
#define ROVER_SLAM_POSE_PUBLISHER_HPP

#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>

#include "boot_clock.hpp"
#include "frame_result.hpp"
#include "pose_encode.hpp"
#include "shared_frame.hpp"

namespace rover {
namespace slam {

struct PoseStats {
  std::uint64_t published = 0;
  std::uint64_t skipped = 0;          // results replaced by a newer one before they were published
  std::uint64_t invalid = 0;          // results the filter had no estimate for
  std::uint64_t encode_failures = 0;  // did not fit the buffer (never, at kMaxPoseBytes)
  std::uint64_t put_failures = 0;
  std::int64_t encode_ns_sum = 0, encode_ns_max = 0;  // the encode alone
  std::int64_t put_ns_sum = 0, put_ns_max = 0;        // the put
  std::int64_t lag_ns_sum = 0, lag_ns_max = 0;        // the frame's exposure to the put returning
};

class PosePublisher {
 public:
  explicit PosePublisher(std::string map_id = "") : map_id_(std::move(map_id)) {}

  // Publishes the newest of the results `pop` gives (false when none is left). `put(bytes, len)` returns
  // false when the bus refused it. `synced` is whether the wall clock is synchronised, as the caller
  // last found out. Returns whether a pose was put.
  template <class Pop, class Put>
  bool drain(Pop&& pop, Put&& put, bool synced) {
    FrameResult r;
    bool have = false;
    while (pop(&r)) {
      if (!r.odom.valid) {
        ++stats_.invalid;
        continue;
      }
      if (have) ++stats_.skipped;
      newest_ = r;
      have = true;
    }
    if (!have) return false;

    unsigned char buf[kMaxPoseBytes];
    // The two clocks are read together; the frame's UTC is its boot time carried over by their offset.
    const std::int64_t t0 = boot_ns();
    const std::int64_t wall = wall_ns();
    PoseStamp st;
    st.source_time_ns = static_cast<std::uint64_t>(wall);
    st.synced = synced;
    st.seq = seq_ + 1;
    st.stamp_ns = static_cast<std::uint64_t>(wall - (t0 - newest_.t_ns));
    st.map_id = map_id_.c_str();
    st.map_revision = map_revision_;
    st.origin = origin_;
    st.unverified = unverified_;
    if (shared_ != nullptr) {  // the correction's frame, and whether it changed a moment ago
      std::int64_t corrected_at = 0;
      st.origin = shared_->load(&corrected_at);
      st.corrected = corrected_at != 0 && t0 - corrected_at < kCorrectedFlagNs;
    }
    const std::size_t n = encode_pose(newest_.odom, st, buf, sizeof buf);
    const std::int64_t t1 = boot_ns();
    if (n == 0) {
      ++stats_.encode_failures;
      return false;
    }
    const bool ok = put(buf, n);
    const std::int64_t t2 = boot_ns();
    ++seq_;
    stats_.encode_ns_sum += t1 - t0;
    if (t1 - t0 > stats_.encode_ns_max) stats_.encode_ns_max = t1 - t0;
    stats_.put_ns_sum += t2 - t1;
    if (t2 - t1 > stats_.put_ns_max) stats_.put_ns_max = t2 - t1;
    const std::int64_t lag = t2 - newest_.t_ns;
    stats_.lag_ns_sum += lag;
    if (lag > stats_.lag_ns_max) stats_.lag_ns_max = lag;
    if (!ok) {
      ++stats_.put_failures;
      return false;
    }
    ++stats_.published;
    return true;
  }

  const PoseStats& stats() const { return stats_; }

  // The revision of the map's last message (map_publisher.hpp), for the poses published from now on.
  void set_map_revision(std::uint64_t revision) { map_revision_ = revision; }
  // The run goes on with a saved map: map_pose is carried by `o` and carries the flag MAP_UNVERIFIED (frame_origin.hpp).
  void set_origin(const FrameOrigin& o, bool unverified) {
    origin_ = o;
    unverified_ = unverified;
  }
  // The flag ends when the pose was measured or vouched for (explore_service.hpp map_unverified_any()).
  void set_unverified(bool unverified) { unverified_ = unverified; }
  // The frame as corrections change it (live_correction.hpp): read for every pose; replaces set_origin's.
  void set_shared_frame(const SharedFrame* f) { shared_ = f; }
  static constexpr std::int64_t kCorrectedFlagNs = 3000000000LL;

 private:
  const SharedFrame* shared_ = nullptr;
  FrameOrigin origin_;
  bool unverified_ = false;
  std::string map_id_;
  std::uint64_t map_revision_ = 0;
  std::uint64_t seq_ = 0;
  FrameResult newest_;
  PoseStats stats_;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_POSE_PUBLISHER_HPP
