// pi/slam/still_view.hpp: could the camera measure a leg from where the rover stands? (rover-bot#332, docs/2026-12-31-lost-leg-loop.md "Still is not tracking").
//
// A frame judged still counts as a camera measurement whatever is in view, so a stop always clears VISION_LOST and says nothing of the next leg. The
// station's sweep does: the front end follows its points while the head turns as it would while the body does. Each frame of it goes in here with where
// the head looked and what the frame could have measured: a turn from the far field (8 points kept), or a motion from the floor fit.
//
//   A TURN over turn_deg is measured by the far field (the floor is smeared by the pivot): of the frames with the head moving, up to side_deg to the
//   side of the turn, the share with a far field. All the turn's first part is there: a leg that is lost is lost in its first 8 frames.
//   A SHORTER TURN, and the drive after it, by either: of all frames looking within ahead_deg of the leg's heading, the share with one of the two.
//
// Under min_share the leg would be lost. Too few frames say nothing, and refuse nothing.
//
// PLAIN LOGIC: no clock, no allocation.
#ifndef ROVER_SLAM_STILL_VIEW_HPP
#define ROVER_SLAM_STILL_VIEW_HPP

#include <array>
#include <cmath>
#include <cstddef>

namespace rover {
namespace slam {

struct StillViewConfig {
  double min_share = 0.25;  // 0: never refuses
  double turn_deg = 30;
  double side_deg = 45;
  double ahead_deg = 15;
  double moving_deg = 1.0;  // the head moves: this much since the frame before (the sweep is 1.7 a frame at 25 deg/s)
  int min_turn_frames = 6, min_ahead_frames = 4;
};

class StillView {
 public:
  struct Share {
    int ok = 0, n = 0;
  };

  void clear() {
    turn_.fill(Share());
    any_.fill(Share());
  }

  // A frame of the stand: the head at pan_deg (left positive) after turning change_deg since the frame before.
  void add(const StillViewConfig& c, double pan_deg, double change_deg, bool far_turn, bool floor_fit) {
    const double b = std::floor((pan_deg + kHalf_deg) / kBin_deg);
    if (!(b >= 0 && b < static_cast<double>(kBins))) return;
    const std::size_t k = static_cast<std::size_t>(b);
    count(&any_[k], far_turn || floor_fit);
    if (std::fabs(change_deg) > c.moving_deg) count(&turn_[k], far_turn);
  }

  // The frames that speak for a leg `turn_deg` to the left (negative: right) of the body's heading.
  Share share(const StillViewConfig& c, double turn_deg) const {
    const bool turn = std::fabs(turn_deg) > c.turn_deg;
    const double lo = !turn ? turn_deg - c.ahead_deg : turn_deg > 0 ? 0.0 : -c.side_deg;
    const double hi = !turn ? turn_deg + c.ahead_deg : turn_deg > 0 ? c.side_deg : 0.0;
    Share s;
    for (std::size_t k = 0; k < kBins; ++k) {
      const double mid = (static_cast<double>(k) + 0.5) * kBin_deg - kHalf_deg;
      if (mid < lo || mid > hi) continue;
      s.ok += turn ? turn_[k].ok : any_[k].ok;
      s.n += turn ? turn_[k].n : any_[k].n;
    }
    return s;
  }

  bool refuses(const StillViewConfig& c, double turn_deg) const {
    const Share s = share(c, turn_deg);
    return s.n >= (std::fabs(turn_deg) > c.turn_deg ? c.min_turn_frames : c.min_ahead_frames) && s.ok < c.min_share * s.n;
  }

 private:
  static constexpr double kBin_deg = 5.0, kHalf_deg = 77.5;  // (bins centred on 0, 5, 10 ... 75 to each side)
  static constexpr std::size_t kBins = 31;
  static void count(Share* s, bool ok) {
    ++s->n;
    if (ok) ++s->ok;
  }
  std::array<Share, kBins> turn_{}, any_{};
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_STILL_VIEW_HPP
