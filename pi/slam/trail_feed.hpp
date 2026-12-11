// pi/slam/trail_feed.hpp: the rover's driven path (trail.hpp) on its way to the bus (MapTrail, robo-control's robo_v1.proto, rover-bot#163).
//
// Two threads. rs-map's (the MapWorker) offers every mapper pose to add(), breaks the line where the pose is corrected, and calls refresh()
// each pass; refresh() copies the trail into a snapshot, at most once a second and only when the trail changed: one memcpy-sized loop of
// at most 2048 points, never per pose. The bus thread's take() copies the newest snapshot for its encoder (trail_wire.hpp), so nothing of the
// message is built on rs-map. The only lock is the snapshot's, held for that copy on both sides; add() does not take it.
//
// The pose path allocates nothing: the trail and both snapshot copies are fixed arrays, made with the feed.
#ifndef ROVER_SLAM_TRAIL_FEED_HPP
#define ROVER_SLAM_TRAIL_FEED_HPP

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <mutex>

#include "trail.hpp"

namespace rover {
namespace slam {

constexpr std::size_t kTrailCapacity = 2048;  // points on the rover (MapTrail's size on the wire is about 11 bytes a point)

// One copy of the trail as the wire wants it: millimetres, the flags as bits (bit 0 segment start, bit 1 by hand: trail.hpp's own numbers),
// and the boot time (milliseconds, 32 bits, wrapping) of the first and last point.
struct TrailSnapshot {
  std::uint32_t revision = 0;
  std::uint32_t n = 0;
  float spacing_m = 0;
  std::uint32_t first_ms = 0, last_ms = 0;
  std::array<std::int32_t, kTrailCapacity> x_mm, y_mm;
  std::array<std::uint32_t, kTrailCapacity> flags;
  TrailSnapshot() : x_mm(), y_mm(), flags() {}
};

class TrailFeed {
 public:
  explicit TrailFeed(std::int64_t refresh_period_ns = 1000000000) : period_ns_(refresh_period_ns) {}

  // ---- rs-map's thread ----
  // A mapper pose in the map frame. Nothing is added while the pose is LOST (`valid` false or the lost flag): the caller says.
  // O(1), no allocation (the trail's thinning when full is O(N), in place, at most once in many hundreds of poses).
  void add(double x_m, double y_m, double heading_rad, std::int64_t t_ns, bool by_hand) {
    trail_.add(static_cast<float>(x_m), static_cast<float>(y_m), static_cast<float>(heading_rad), static_cast<std::uint32_t>(t_ns / 1000000), by_hand);
  }
  // The pose was corrected (a home fix, a landmark correction, a person's word): the line is not drawn from the point before to the next.
  void break_segment() { trail_.break_segment(); }
  // A new map begins or a saved one is loaded: the path so far is not this map's.
  void clear() { trail_.clear(); }
  // Every pass: the snapshot is brought up to date when the trail changed and a refresh period has passed. True when it was.
  bool refresh(std::int64_t now_ns) {
    if (trail_.revision() == snap_revision_ && have_snap_) return false;
    if (have_snap_ && now_ns - last_refresh_ns_ < period_ns_) return false;
    std::lock_guard<std::mutex> g(mu_);
    TrailSnapshot& s = snap_;
    const std::size_t n = trail_.size();
    s.revision = trail_.revision();
    s.n = static_cast<std::uint32_t>(n);
    s.spacing_m = trail_.spacing_m();
    for (std::size_t i = 0; i < n; ++i) {
      const TrailPoint& p = trail_[i];
      s.x_mm[i] = to_mm(p.x_m);
      s.y_mm[i] = to_mm(p.y_m);
      s.flags[i] = p.flags;
    }
    s.first_ms = n > 0 ? trail_[0].t_ms : 0;
    s.last_ms = n > 0 ? trail_[n - 1].t_ms : 0;
    snap_revision_ = s.revision;
    ++snap_seq_;
    have_snap_ = true;
    last_refresh_ns_ = now_ns;
    return true;
  }
  const Trail<kTrailCapacity>& trail() const { return trail_; }  // rs-map's thread, and the tests

  // ---- the bus thread ----
  // Copies the newest snapshot to *out and says which one it is (*seq rises with every refresh). False when there is none yet or it is the one
  // `seen` (when seen is not 0) already was.
  bool take(TrailSnapshot* out, std::uint64_t* seq, std::uint64_t seen = 0) const {
    std::lock_guard<std::mutex> g(mu_);
    if (!have_snap_ || snap_seq_ == 0 || snap_seq_ == seen) return false;
    *out = snap_;
    *seq = snap_seq_;
    return true;
  }

  static std::int32_t to_mm(float m) {
    const double mm = std::round(static_cast<double>(m) * 1000.0);
    if (mm > 2000000000.0) return 2000000000;
    if (mm < -2000000000.0) return -2000000000;
    return static_cast<std::int32_t>(mm);
  }

 private:
  Trail<kTrailCapacity> trail_;
  std::int64_t period_ns_;
  std::int64_t last_refresh_ns_ = 0;
  std::uint32_t snap_revision_ = 0;
  mutable std::mutex mu_;
  TrailSnapshot snap_;
  std::uint64_t snap_seq_ = 0;
  bool have_snap_ = false;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_TRAIL_FEED_HPP
