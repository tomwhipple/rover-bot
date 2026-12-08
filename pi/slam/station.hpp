// pi/slam/station.hpp: stations, the nodes of the map's skeleton (docs/slam.md, "Rhythm: drive, stop, sweep"),
// and the rule that finds them. Plain C++ with fixed storage after the constructor: nothing here allocates per
// event, throws, locks or reads a clock. The detector is a consumer of the two streams the mapper takes (the
// filter's pose per frame, every State's pan and range) and sees them in the order the mapper does, so the
// stations are a function of the events alone: roverslam's rs-map thread and slam-replay find the same ones.
//
// WHAT COUNTS AS A STATION. One station is one stop with one wide sweep of the head in it:
//   1. AT REST. The filter's pose has been at rest for rest_s (0.4 s): the forward speed under rest_v
//      (0.03 m/s), the turn rate under rest_w (0.15 rad/s: the head's sweep alone shows up as 0.1 rad/s in the
//      filter's turn) and the wheels not driven, on every pose of the period. The pose at the end of that
//      period is the ANCHOR, the start of the period is when the rover stopped.
//   2. STILL. While a candidate lasts, every pose stays within still_radius_m (0.08 m) of the anchor and
//      still_heading_rad (0.14 rad, 8 degrees) of its heading. The first pose outside ends the candidate, as
//      does a pose that is not valid or says LOST. (A nudge of a few millimetres in place is the filter's
//      noise and the wander's small corrections; a leg is much more.)
//   3. A WIDE SWEEP. Since the stop the head's pan (State's applied pan, turned by the pan sign) has spanned at
//      least sweep_span_deg (100 degrees; the wander's scans and the twin's tours sweep +-70, which is 140) and
//      State has brought at least min_readings (30) sonar readings (one every 50 ms: 1.5 s of sweep).
//   4. FINISHED. The sweep is taken as finished when the pan has settled (it moved less than settle_deg (4
//      degrees) over the last settle_s (1 s) and that long has passed since the span was reached), or the body
//      moved (rule 2 ends the candidate), or max_wait_s (15 s) after the span was reached. Then the station is
//      complete. The rule fires once for an anchor: a rover that sits still and sweeps again makes no second one.
//   5. A NEW PLACE. Not within new_station_m (0.15 m) AND new_station_rad (0.52 rad, 30 degrees) of the
//      station before it: such a stop was already a station (counted in repeats). A turn of 30 degrees or more
//      in place, or a leg, makes a new one.
// The station's pose is the last one within tolerance (its covariance with it), its time the stop's.
// Everything else is no station: a rest with a small head scan (+-20 degrees, the wander's idle looks), a
// sweep while driving, a rover that stops and never sweeps.
//
// WHAT A STATION HOLDS. The pose and its 3 x 3 covariance; the sweep: every State sample since the stop that had a
// pan, as (boot time, pan, range): the pan is State's applied pan in degrees, positive to the left (after the
// pan sign), the range State's in cm or -1 for none. The sonar's beam points where the pan was
// MapConfig::pan_lag_ns before a reading, so "range against pan as the mapper used it" is a reading at time t
// against pan_at(t - lag) (Station::pan_at does the interpolation). The last 24 s at most (kMaxSweep samples)
// are kept. The keyframes (keyframe.hpp) are added by the worker that picks them.
#ifndef ROVER_SLAM_STATION_HPP
#define ROVER_SLAM_STATION_HPP

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>

#include "mapper.hpp"

namespace rover {
namespace slam {

constexpr std::size_t kMaxSweep = 480;  // State samples kept for a station: 24 s at 20 Hz
constexpr std::size_t kMaxStationKeyframes = 8;

struct SweepSample {
  std::int64_t t_ns = 0;  // boot clock, State's arrival time
  float pan_deg = 0;      // State's applied pan, positive to the left
  float range_cm = -1;    // the sonar's, or -1 when State carried none
};

struct Station {  // NOLINT(clang-analyzer-optin.performance.Padding)
  std::uint32_t id = 0;              // rising within a map, never reused
  std::int64_t t_stop_ns = 0;        // boot clock: when the body came to rest
  std::int64_t t_end_ns = 0;         // boot clock: the moment the sweep was found finished
  double x = 0, y = 0, heading = 0;  // the map frame, m, m, rad
  double cov[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};  // of (x, y, heading), row-major
  float pan_min_deg = 0, pan_max_deg = 0;       // the sweep's extremes
  std::uint32_t n_sweep = 0;
  SweepSample sweep[kMaxSweep];
  std::uint32_t n_keyframes = 0;
  std::uint32_t keyframe_ids[kMaxStationKeyframes] = {};

  // The pan at boot time t, interpolated between the sweep's samples; false outside them (more than 150 ms
  // past the ends).
  bool pan_at(std::int64_t t_ns, double* deg) const {
    if (n_sweep == 0) return false;
    if (t_ns < sweep[0].t_ns) {
      if (sweep[0].t_ns - t_ns > 150000000) return false;
      *deg = static_cast<double>(sweep[0].pan_deg);
      return true;
    }
    if (t_ns >= sweep[n_sweep - 1].t_ns) {
      if (t_ns - sweep[n_sweep - 1].t_ns > 150000000) return false;
      *deg = static_cast<double>(sweep[n_sweep - 1].pan_deg);
      return true;
    }
    std::size_t lo = 0, hi = n_sweep - 1;  // sweep[lo].t <= t < sweep[hi].t
    while (hi - lo > 1) {
      const std::size_t mid = (lo + hi) / 2;
      (sweep[mid].t_ns <= t_ns ? lo : hi) = mid;
    }
    const double span = static_cast<double>(sweep[hi].t_ns - sweep[lo].t_ns);
    const double f = span > 0 ? static_cast<double>(t_ns - sweep[lo].t_ns) / span : 0.0;
    *deg = static_cast<double>(sweep[lo].pan_deg) +
           (static_cast<double>(sweep[hi].pan_deg) - static_cast<double>(sweep[lo].pan_deg)) * f;
    return true;
  }
};

// The head's pan at boot time t_ns (degrees, positive left): State's pan before the lag, trailed by the first-order lag when
// tau_ns > 0 (a head that follows its command with a time constant: the twin's servo). The one model of where the head really is,
// for the keyframes' pan (keyframe.hpp) and the sonar's direction (sweep_check.hpp). False outside the sweep (more than 150 ms past
// its ends).
inline bool head_pan_at(const Station& st, std::int64_t t_ns, std::int64_t lag_ns, std::int64_t tau_ns, double* deg) {
  if (tau_ns <= 0 || st.n_sweep < 2) return st.pan_at(t_ns - lag_ns, deg);
  double p = 0;
  if (!st.pan_at(st.sweep[0].t_ns, &p)) return false;
  const std::int64_t t0 = st.sweep[0].t_ns + lag_ns;  // the first command's effect
  const std::int64_t t_end = st.sweep[st.n_sweep - 1].t_ns + lag_ns + 150000000LL;
  if (t_ns < t0 - 150000000LL || t_ns > t_end) return false;
  const std::int64_t step = 5000000LL;
  const double a = 1.0 - std::exp(-static_cast<double>(step) / static_cast<double>(tau_ns));
  double c = 0;
  for (std::int64_t t = t0; t < t_ns; t += step) {
    if (!st.pan_at(t - lag_ns, &c)) c = p;
    p += a * (c - p);
  }
  *deg = p;
  return true;
}

struct StationConfig {
  double pan_sign = 1.0;  // MapConfig::pan_sign: +1, a rising applied pan turns the head to the left
  double rest_v = 0.03;   // m/s
  double rest_w = 0.15;   // rad/s
  double rest_s = 0.4;
  double still_radius_m = 0.08;
  double still_heading_rad = 0.14;
  double sweep_span_deg = 100.0;
  int min_readings = 30;
  // The rover has no range sensor (slam_range_sensor = none): a sweep is the pan's span alone, every pan sample counts as a reading. Without this no
  // station was ever made on the real rover (min_readings sonar readings never came, and the camera-as-range sweep is +-45 deg, 90 deg, under
  // sweep_span_deg), so there were no keyframes and nothing to match (docs/2026-12-08-pose-corrections.md); main.cpp also sets
  // sweep_span_deg to 80 then.
  bool no_range = false;
  // A pose flagged LOST still makes a station (its pose is wrong, its keyframes are not): the corrector can find the place again and the filter
  // is told (odometry.hpp apply_fix), where before a LOST pose could make none and only a restart cleared it. Only with the pose fixes on.
  bool lost_ok = false;
  double settle_s = 1.0;
  double settle_deg = 4.0;
  double max_wait_s = 15.0;
  double new_station_m = 0.15;
  double new_station_rad = 0.52;
};

struct StationStats {
  std::uint64_t stations = 0;
  std::uint64_t repeats = 0;           // a sweep at a place that already was a station
  std::uint64_t rests = 0;             // anchors set (stops)
  std::uint64_t rests_no_sweep = 0;    // stops that ended without a wide sweep
  std::uint64_t ended_by_motion = 0;   // stations completed because the body moved, not because the pan settled
  std::uint64_t lost = 0;              // candidates ended by a pose that was not valid
};

class StationDetector {
 public:
  explicit StationDetector(const StationConfig& cfg = StationConfig(), std::uint32_t first_id = 0)
      : cfg_(cfg), ring_(new SweepSample[kMaxSweep]), next_id_(first_id) {}

  // A map that goes on from an earlier run: the last station's pose, for rule 5.
  void set_last_station(double x, double y, double heading) {
    have_last_ = true;
    last_x_ = x;
    last_y_ = y;
    last_h_ = heading;
  }

  // The filter's pose at a frame (in the map frame), in time order.
  void on_pose(const PoseIn& p) {
    if (!p.valid || ((p.flags & kFlagLost) != 0 && !cfg_.lost_ok)) {
      if (anchored_) ++stats_.lost;
      end_candidate(p.t_ns);
      rest_since_ = -1;
      return;
    }
    if (anchored_) {
      const double d = std::hypot(p.x - ax_, p.y - ay_);
      if (d > cfg_.still_radius_m || std::fabs(wrap(p.heading - ah_)) > cfg_.still_heading_rad) {
        end_candidate(p.t_ns);  // it moved: the candidate is over; rest must be found again
        rest_since_ = -1;
        return;
      }
      still_ = p;
      evaluate(p.t_ns);
      return;
    }
    const bool at_rest = std::fabs(p.v) < cfg_.rest_v && std::fabs(p.w) < cfg_.rest_w && !p.driven;
    if (!at_rest) {
      rest_since_ = -1;
      return;
    }
    if (rest_since_ < 0) rest_since_ = p.t_ns;
    if (static_cast<double>(p.t_ns - rest_since_) * 1e-9 >= cfg_.rest_s) {
      anchored_ = true;
      armed_ = emitted_ = false;
      ax_ = p.x;
      ay_ = p.y;
      ah_ = p.heading;
      anchor_t_ = rest_since_;
      still_ = p;
      ++stats_.rests;
      evaluate(p.t_ns);
    }
  }

  // One State: its boot time and the pan and range it carried (either may be absent).
  void on_state(std::int64_t t_ns, bool have_pan, double pan_deg, bool have_range, double range_cm) {
    if (!have_pan) return;
    SweepSample& s = ring_[head_ % kMaxSweep];
    s.t_ns = t_ns;
    s.pan_deg = static_cast<float>(cfg_.pan_sign * pan_deg);
    s.range_cm = have_range ? static_cast<float>(range_cm) : -1.0f;
    ++head_;
    if (anchored_) evaluate(t_ns);
  }

  // The input ended: a sweep that was under way and had spanned enough is a station.
  void finish(std::int64_t t_ns) { end_candidate(t_ns); }

  // The station completed by the last call, or null; valid until the next call. Clear it with clear_pending().
  const Station* pending() const { return pending_ ? &station_ : nullptr; }
  void clear_pending() { pending_ = false; }

  const StationStats& stats() const { return stats_; }
  const StationConfig& config() const { return cfg_; }
  std::uint32_t next_id() const { return next_id_; }

 private:
  static double wrap(double a) {
    constexpr double pi = 3.14159265358979323846;
    while (a > pi) a -= 2 * pi;
    while (a <= -pi) a += 2 * pi;
    return a;
  }

  // The samples since the stop, oldest first: the indices [first_index(), head_) of the ring's sequence.
  std::uint64_t first_index() const {
    const std::uint64_t oldest = head_ > kMaxSweep ? head_ - kMaxSweep : 0;
    std::uint64_t i = head_;
    while (i > oldest && ring_[(i - 1) % kMaxSweep].t_ns >= anchor_t_) --i;
    return i;
  }

  void evaluate(std::int64_t now) {
    if (emitted_) return;
    if (!armed_) {
      float lo = 1e9f, hi = -1e9f;
      int readings = 0;
      for (std::uint64_t i = first_index(); i < head_; ++i) {
        const SweepSample& s = ring_[i % kMaxSweep];
        lo = std::min(lo, s.pan_deg);
        hi = std::max(hi, s.pan_deg);
        if (s.range_cm >= 0 || cfg_.no_range) ++readings;
      }
      if (static_cast<double>(hi - lo) >= cfg_.sweep_span_deg && readings >= cfg_.min_readings) {
        armed_ = true;
        armed_t_ = now;
      }
      return;
    }
    // Armed: finished when the pan has settled over the last settle_s (and that long has passed since arming),
    // or after max_wait_s.
    const std::int64_t settle = static_cast<std::int64_t>(cfg_.settle_s * 1e9);
    bool settled = false;
    if (now - armed_t_ >= settle) {
      float lo = 1e9f, hi = -1e9f;
      const std::uint64_t oldest = head_ > kMaxSweep ? head_ - kMaxSweep : 0;
      for (std::uint64_t i = head_; i > oldest; --i) {
        const SweepSample& s = ring_[(i - 1) % kMaxSweep];
        if (s.t_ns < now - settle) break;
        lo = std::min(lo, s.pan_deg);
        hi = std::max(hi, s.pan_deg);
      }
      settled = hi >= lo && static_cast<double>(hi - lo) <= cfg_.settle_deg;
    }
    const bool waited = static_cast<double>(now - armed_t_) * 1e-9 >= cfg_.max_wait_s;
    if (settled || waited) emit(now, false);
  }

  void end_candidate(std::int64_t now) {
    if (!anchored_) return;
    if (!emitted_ && armed_) {
      emit(now, true);
    } else if (!emitted_) {
      ++stats_.rests_no_sweep;
    }
    anchored_ = false;
    armed_ = emitted_ = false;
  }

  void emit(std::int64_t now, bool by_motion) {
    emitted_ = true;
    if (have_last_ && std::hypot(still_.x - last_x_, still_.y - last_y_) < cfg_.new_station_m &&
        std::fabs(wrap(still_.heading - last_h_)) < cfg_.new_station_rad) {
      ++stats_.repeats;
      return;
    }
    Station& s = station_;
    s.id = next_id_++;
    s.t_stop_ns = anchor_t_;
    s.t_end_ns = now;
    s.x = still_.x;
    s.y = still_.y;
    s.heading = still_.heading;
    for (int k = 0; k < 9; ++k) s.cov[k] = still_.cov[k];
    const std::uint64_t first = first_index();
    s.n_sweep = static_cast<std::uint32_t>(head_ - first);
    float lo = 1e9f, hi = -1e9f;
    for (std::uint64_t i = first; i < head_; ++i) {
      const SweepSample& q = ring_[i % kMaxSweep];
      s.sweep[i - first] = q;
      lo = std::min(lo, q.pan_deg);
      hi = std::max(hi, q.pan_deg);
    }
    s.pan_min_deg = lo;
    s.pan_max_deg = hi;
    s.n_keyframes = 0;
    pending_ = true;
    have_last_ = true;
    last_x_ = s.x;
    last_y_ = s.y;
    last_h_ = s.heading;
    ++stats_.stations;
    if (by_motion) ++stats_.ended_by_motion;
  }

  StationConfig cfg_;
  std::unique_ptr<SweepSample[]> ring_;
  std::uint64_t head_ = 0;  // samples ever pushed
  bool anchored_ = false, armed_ = false, emitted_ = false;
  double ax_ = 0, ay_ = 0, ah_ = 0;
  std::int64_t anchor_t_ = 0, armed_t_ = 0, rest_since_ = -1;
  PoseIn still_;
  bool have_last_ = false;
  double last_x_ = 0, last_y_ = 0, last_h_ = 0;
  std::uint32_t next_id_;
  Station station_;
  bool pending_ = false;
  StationStats stats_;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_STATION_HPP
