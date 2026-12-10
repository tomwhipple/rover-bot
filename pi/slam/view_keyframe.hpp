// pi/slam/view_keyframe.hpp: single-view keyframes while no run is on (rover-bot#46, docs/2026-12-10-mapping-while-driven.md).
//
// A STATION needs a stop and a wide sweep of the head (station.hpp); a person driving by hand does not sweep, so nothing was kept or
// announced during a hand drive and the labeller got nothing. This rule watches the same two streams the station detector does (the
// pose of each frame in the MAP frame, every State's pan) and says "keep this frame" when the camera has a new view and the frame
// is sharp:
//   * ON THE MOVE: the pose has moved view_d_m (0.5 m), or turned view_a (30 degrees), or the head has panned view_a, since the last
//     keyframe (a station's or a view's).
//   * AT A STOP: the body has been at rest for stop_s (1 s) and the view is new by the station rule's own measure (0.15 m, 30 degrees:
//     station.hpp rule 5), so a person who stops, pans the head to one side and waits a second gets a keyframe there, and one who waits
//     with the head where it was gets none.
//   Both want a SHARP frame: the forward speed under max_speed_mps and the turn rate under max_turn_rad_s (the limits of the home marker's
//   detector, home_fix.hpp), and the head's pan rate under max_pan_dps; a view that is due but blurred waits for the first sharp frame.
//   Never two within gap_s (2 s). Not while the head is sweeping (a span of hold_sweep_deg since the rest began): that is a station's.
// It acts only while the caller says the rover is FREE (no run is on: ExploreService::quiescent()); an explorer's own stops make stations.
//
// Plain C++, fixed storage, no allocation, no clock, no lock; one thread (rs-map). Cost per pose or State: a few dozen flops.
#ifndef ROVER_SLAM_VIEW_KEYFRAME_HPP
#define ROVER_SLAM_VIEW_KEYFRAME_HPP

#include <cmath>
#include <cstddef>
#include <cstdint>

#include "mapper.hpp"

namespace rover {
namespace slam {

// The station id a view keyframe carries: it is in no station (and so not in the pose graph).
constexpr std::uint32_t kViewStation = 0xFFFFFFFFu;

struct ViewConfig {
  bool enabled = false;
  double d_m = 0.5;              // slam_view_d_mm
  double a_rad = 30.0 * 3.14159265358979323846 / 180.0;  // slam_view_deg: heading or pan change
  double gap_s = 2.0;            // slam_view_gap_ms: never two keyframes closer than this
  double stop_s = 1.0;           // a stop this long makes a keyframe when the view is new
  double stop_new_m = 0.15, stop_new_rad = 0.52;  // new by station.hpp's rule 5
  double max_speed_mps = 0.10, max_turn_rad_s = 0.34907;  // home_fix.hpp: what a sharp frame is
  double max_pan_dps = 20.0;     // the head's pan rate for a sharp frame
  double hold_sweep_deg = 60.0;  // a pan span this wide since the rest began is a sweep (a station's)
  double rest_v = 0.03, rest_w = 0.15;  // at rest (station.hpp)
  double grace_s = 2.0;          // after a run (or the start) nothing is taken for this long: the run's parking
  double idle_s = 5.0;           // this long without motion after a view: on_view_idle (the keeper commits)
  double pan_sign = 1.0;         // MapConfig::pan_sign
  std::int64_t pan_lag_ns = 0;   // MapConfig::pan_lag_ns: the image at t shows the pan State gave at t - lag
};

// What the rule asks for: the frame taken at t_ns, the pose it was taken at (map frame) and the pan (degrees, positive left).
struct ViewRequest {
  std::int64_t t_ns = 0;
  double x = 0, y = 0, heading = 0;
  double pan_deg = 0;
  const char* why = "";  // "moving", "turned" or "stopped"
};

struct ViewStats {
  std::uint64_t requests = 0, moving = 0, turned = 0, stopped = 0;
  std::uint64_t blurred_waits = 0;  // poses where a view was due and the frame was not sharp
  std::uint64_t sweeps_held = 0;
};

class ViewKeyframer {
 public:
  explicit ViewKeyframer(const ViewConfig& cfg) : cfg_(cfg) {}

  const ViewConfig& config() const { return cfg_; }
  const ViewStats& stats() const { return stats_; }

  // Whether the rover may be mapped by hand now (no run on). Going false forgets the reference: the next pose begins afresh.
  void set_free(bool free) {
    if (free == free_) return;
    free_ = free;
    free_t0_ = -1;
    have_ref_ = false;
    rest_since_ = -1;
    pending_ = false;
  }
  bool free() const { return free_; }

  // A State (in time order): its pan, as State carries it (degrees).
  void on_state(std::int64_t t_ns, bool have_pan, double pan_deg) {
    if (!have_pan) return;
    Pan& s = pans_[head_ % kPans];
    s.t = t_ns;
    s.deg = cfg_.pan_sign * pan_deg;
    ++head_;
  }

  // A valid pose in the map frame, in time order (one per frame).
  void on_pose(const PoseIn& p) {
    if (!cfg_.enabled || !free_ || !p.valid) return;
    if ((p.flags & kFlagLost) != 0) return;
    // The first grace_s after a run's end (or the start) are the run's own coasting and parking: the reference is set, nothing else.
    if (free_t0_ < 0) free_t0_ = p.t_ns;
    if (static_cast<double>(p.t_ns - free_t0_) * 1e-9 < cfg_.grace_s) {
      double pn = 0;
      const bool hp = pan_at(p.t_ns - cfg_.pan_lag_ns, &pn);
      set_ref(p, pn, hp, p.t_ns);
      last_x_ = p.x;
      last_y_ = p.y;
      have_last_ = true;
      return;
    }
    const bool moving = std::fabs(p.v) >= cfg_.rest_v || std::fabs(p.w) >= cfg_.rest_w || p.driven;
    if (have_last_) {
      const double step = std::hypot(p.x - last_x_, p.y - last_y_);
      if (step < 0.5) path_m_ += step;  // (a jump of the frame is not driving)
    }
    have_last_ = true;
    last_x_ = p.x;
    last_y_ = p.y;
    double pan = 0;
    const bool have_pan = pan_at(p.t_ns - cfg_.pan_lag_ns, &pan);
    if (moving) {
      last_motion_ns_ = p.t_ns;
      rest_since_ = -1;
      idle_armed_ = true;
    } else if (rest_since_ < 0) {
      rest_since_ = p.t_ns;
      pan_lo_ = pan_hi_ = have_pan ? pan : 0.0;
    }
    if (!moving && have_pan) {
      pan_lo_ = pan < pan_lo_ ? pan : pan_lo_;
      pan_hi_ = pan > pan_hi_ ? pan : pan_hi_;
    }
    if (!have_ref_) {  // the first pose with nothing before it: the view as it stands is the reference (the run's stations, or nothing, are there)
      set_ref(p, pan, have_pan, p.t_ns);
      return;
    }
    if (idle_armed_ && !moving && p.t_ns - last_motion_ns_ >= static_cast<std::int64_t>(cfg_.idle_s * 1e9) && views_since_idle_ > 0) {
      idle_pending_ = true;
      idle_armed_ = false;
    }
    const double dist = std::hypot(p.x - ref_x_, p.y - ref_y_);
    const double dh = std::fabs(wrap(p.heading - ref_h_));
    const double dp = have_pan && ref_have_pan_ ? std::fabs(pan - ref_pan_) * kPi / 180.0 : 0.0;
    const bool far = dist >= cfg_.d_m || dh >= cfg_.a_rad || dp >= cfg_.a_rad;
    const bool stopped_long = rest_since_ >= 0 && static_cast<double>(p.t_ns - rest_since_) * 1e-9 >= cfg_.stop_s;
    const bool novel = dist >= cfg_.stop_new_m || dh >= cfg_.stop_new_rad || dp >= cfg_.stop_new_rad;
    const bool due = far || (stopped_long && novel);
    if (!due) return;
    if (rest_since_ >= 0 && pan_hi_ - pan_lo_ >= cfg_.hold_sweep_deg) {  // a sweep: the station detector's
      ++stats_.sweeps_held;
      return;
    }
    if (last_emit_ >= 0 && static_cast<double>(p.t_ns - last_emit_) * 1e-9 < cfg_.gap_s) return;
    const double rate = pan_rate(p.t_ns - cfg_.pan_lag_ns);
    const bool sharp = std::fabs(p.v) <= cfg_.max_speed_mps && std::fabs(p.w) <= cfg_.max_turn_rad_s && rate <= cfg_.max_pan_dps;
    if (!sharp) {
      ++stats_.blurred_waits;
      return;
    }
    req_.t_ns = p.t_ns;
    req_.x = p.x;
    req_.y = p.y;
    req_.heading = p.heading;
    req_.pan_deg = have_pan ? pan : 0.0;
    if (far) {
      req_.why = dist >= cfg_.d_m ? "moving" : "turned";
      if (dist >= cfg_.d_m) ++stats_.moving;
      else ++stats_.turned;
    } else {
      req_.why = "stopped";
      ++stats_.stopped;
    }
    pending_ = true;
    ++stats_.requests;
    ++views_since_idle_;
    set_ref(p, pan, have_pan, p.t_ns);
  }

  // A station was completed here (its keyframes are the reference now): the view is not new until the rover has moved on.
  void note_station(const PoseIn& p) {
    double pan = 0;
    const bool have_pan = pan_at(p.t_ns - cfg_.pan_lag_ns, &pan);
    set_ref(p, pan, have_pan, p.t_ns);
    ++stations_;
  }

  const ViewRequest* pending() const { return pending_ ? &req_ : nullptr; }
  void clear_pending() { pending_ = false; }
  // True once, after a view and then idle_s without motion: the keeper commits what the drive kept.
  bool take_idle() {
    if (!idle_pending_) return false;
    idle_pending_ = false;
    views_since_idle_ = 0;
    return true;
  }

  std::int64_t last_motion_ns() const { return last_motion_ns_; }  // boot time of the newest pose that was moving (0: none)
  double path_m() const { return path_m_; }
  std::uint64_t stations_seen() const { return stations_; }

 private:
  static constexpr double kPi = 3.14159265358979323846;
  static constexpr std::size_t kPans = 32;  // about a second and a half of States
  struct Pan {
    std::int64_t t = 0;
    double deg = 0;
  };

  static double wrap(double a) {
    while (a > kPi) a -= 2 * kPi;
    while (a <= -kPi) a += 2 * kPi;
    return a;
  }

  void set_ref(const PoseIn& p, double pan, bool have_pan, std::int64_t t) {
    have_ref_ = true;
    ref_x_ = p.x;
    ref_y_ = p.y;
    ref_h_ = p.heading;
    ref_pan_ = pan;
    ref_have_pan_ = have_pan;
    last_emit_ = t;
  }

  // The pan (degrees, positive left) at boot time t, interpolated between the States around it; false when there are none within 150 ms.
  bool pan_at(std::int64_t t, double* deg) const {
    if (head_ == 0) return false;
    const std::uint64_t n = head_ < kPans ? head_ : kPans;
    const Pan* before = nullptr;
    const Pan* after = nullptr;
    for (std::uint64_t k = 0; k < n; ++k) {  // newest first
      const Pan& s = pans_[(head_ - 1 - k) % kPans];
      if (s.t <= t) {
        before = &s;
        break;
      }
      after = &s;
    }
    if (before == nullptr) {
      if (after == nullptr || after->t - t > 150000000) return false;
      *deg = after->deg;
      return true;
    }
    if (after == nullptr) {
      if (t - before->t > 150000000) return false;
      *deg = before->deg;
      return true;
    }
    const double span = static_cast<double>(after->t - before->t);
    const double f = span > 0 ? static_cast<double>(t - before->t) / span : 0.0;
    *deg = before->deg + (after->deg - before->deg) * f;
    return true;
  }

  // The pan's rate (degrees a second) around boot time t: the States within 100 ms either side, first to last. 0 when fewer than two (a head that
  // reports nothing is not seen moving).
  double pan_rate(std::int64_t t) const {
    constexpr std::int64_t half = 100000000;
    const Pan* first = nullptr;
    const Pan* last = nullptr;
    const std::uint64_t n = head_ < kPans ? head_ : kPans;
    for (std::uint64_t k = 0; k < n; ++k) {  // newest first
      const Pan& s = pans_[(head_ - 1 - k) % kPans];
      if (s.t > t + half) continue;
      if (s.t < t - half) break;
      if (last == nullptr) last = &s;
      first = &s;
    }
    if (first == nullptr || first == last || last->t <= first->t) return 0.0;
    return std::fabs(last->deg - first->deg) / (static_cast<double>(last->t - first->t) * 1e-9);
  }

  ViewConfig cfg_;
  bool free_ = true;
  Pan pans_[kPans];
  std::uint64_t head_ = 0;
  bool have_ref_ = false, ref_have_pan_ = false;
  double ref_x_ = 0, ref_y_ = 0, ref_h_ = 0, ref_pan_ = 0;
  std::int64_t last_emit_ = -1, rest_since_ = -1, last_motion_ns_ = 0, free_t0_ = -1;
  double pan_lo_ = 0, pan_hi_ = 0;
  bool have_last_ = false;
  double last_x_ = 0, last_y_ = 0, path_m_ = 0;
  bool pending_ = false, idle_pending_ = false, idle_armed_ = false;
  std::uint64_t views_since_idle_ = 0, stations_ = 0;
  ViewRequest req_;
  ViewStats stats_;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_VIEW_KEYFRAME_HPP
