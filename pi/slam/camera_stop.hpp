// pi/slam/camera_stop.hpp: the stop rule for a rover with no range sensor but the camera (slam_range_sensor = none; rover-bot#123,
// docs/2026-12-07-camera-range.md). Pure functions of the numbers below and of what the camera said (camera_range.hpp): no clock, no
// allocation. The explorer drives with them and the tests (the twin's, the real clips') ask them the same questions.
//
// THE MOUNT. The numbers below that are places on the floor in the picture (stop_m, see_near_m, nofloor_mark_m) are the OLD MAST's (lens 165 mm up, 4.7 degrees
// up: the blind strip to 0.565 m); roverslam moves them with the mount (mount_geometry.hpp follow_mount, rover-bot#226: the new head's strip ends at 0.30 m).
// trust_m, err_m and blind_travel_m are tuned on the old mast's foot error and have not been retuned (docs/2026-12-14-new-head-geometry.md).
//
// WHY THESE NUMBERS. The lens sees nothing nearer than 0.55 m (the blind strip); the foot of what is ahead is right to +-0.1 m inside
// 1 m and not beyond. So the stop is at 0.62 m (the strip's edge and a margin) PLUS the run-on: the rover goes on for about lead_s after
// the frame that should stop it (the layer's 10 frames a second, two frames in a row, the Intent period, the coast). The slow-down is
// earlier (0.90 m), still where the foot is good. A foot beyond trust_m is a floor-colour guess and is not used. The speed cap is 0.10 m/s:
// the run-on is then 4 cm, a contact is gentle, and it is above the hit rule's hit_fast_mps (0.07) so that rule still works.
// Nothing nearer than the strip, and nothing the camera cannot see (a thin leg, a pale object on a pale carpet), is stopped by this:
// that is the backstops' (the hit rule, STUCK, off-limits, the run's limits).
#ifndef ROVER_SLAM_CAMERA_STOP_HPP
#define ROVER_SLAM_CAMERA_STOP_HPP

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "camera_range.hpp"

namespace rover {
namespace slam {

// THE SPEED IS THE ONE THE ROVER REALLY DRIVES (rover-bot#123, third part). The cap is a request: the breakaway controller drives at the larger of the
// speed asked and the floor learned for the carpet, and the real rover's sustained speed was 0.14 to 0.3 m/s (0.2 to 0.3 on the taped legs; it cannot
// creep slower than its breakaway allows, docs/2026-12-07-sonar-no-echo.md). So every distance below is for effective_speed(): the filter's speed, but
// never less than speed_floor_mps (0.20, the slowest sustained speed measured), and the run-on is lead_s = 0.5 s of that: 0.13 s for the second of the
// two frames in a row (7.5 followed frames a second), 0.04 s from exposure to answer, 0.05 s of Intent period and 0.28 s of wheel run-on (the
// x-leg1 stop came 6 cm after the reading that should stop it at 0.2 m/s). The camera vouches for a way only as far as it is trusted (trust_m, 1.0
// m): when the stop distance at the speed, plus the foot's +-err_m, would pass that, a clear picture does not vouch for the way (vouches()), so the
// explorer's rule that a leg never goes over blind_travel_m (0.30 m) without a vouching frame turns the drive into short legs (pulses) that
// re-look from where they stand, instead of trusting a foot beyond 1 m. The table: docs/2026-12-07-camera-range.md, "At the speed it really drives".
struct CameraStopConfig {
  double stop_m = 0.62;          // stop when the nearest foot ahead (from the lens) is nearer than this plus the run-on
  double slow_m = 0.90;          // creep when it is nearer than this plus the run-on
  double trust_m = 1.0;          // a foot farther than this is not a range
  double cruise_cap_mps = 0.10;  // the fastest the rover is ASKED to drive on the camera alone (a request: see above)
  double lead_s = 0.5;           // the run-on, in seconds of travel at the speed it really drives
  double speed_floor_mps = 0.20; // the slowest sustained speed the rover drives (the breakaway floor on the carpet)
  double frame_s = 0.133;        // between two followed frames (7.5 a second): the second of the two in a row comes this much later
  double speed_ceiling_mps = 0.80;  // the filter's speed is noisy (0.01 to 0.39 on a steady 0.2 m/s): a spike above this is not believed
  double err_m = 0.10;           // the foot's error inside trust_m
  double blind_s = 0.8;          // no frame vouched for the way for this long (head centred): creep
  double blind_travel_m = 0.30;  // ... and a leg never goes farther than this since a frame last vouched for the way
  double fresh_s = 0.5;          // a frame older than this says nothing
  // ---- the close approach (rover-bot#123, docs/2026-12-09-close-approach.md) ----
  // Near (true): the leg goes on over floor the camera certified earlier, until the body's FRONT is rest_gap_m from the nearest remembered
  // foot, minus the run-on. Far (false): everything above as it was (stop_m + run-on from the lens, blind_travel_m), for comparison.
  bool near_approach = true;
  // The run-on of the close approach, in seconds of the speed it really drives: lead_s (0.5) less what the frame pipeline adds (the second of two
  // frames in a row 0.13 s, exposure to answer 0.04 s): a remembered foot is placed where the body was when its frame was TAKEN (AlongHistory), so those do
  // not delay the stop; what is left is the Intent period (0.05 s) and the wheels' run-on (0.28 s). 0.33 s is 0.066 m at 0.20 m/s.
  double runon_s = 0.33;
  double hold_s = 0.40;          // after a stop the rover stands this long before it backs off (a reverse at once cuts the run-on short)
  double rest_gap_m = 0.08;      // where the body comes to REST from the nearest remembered foot or occupied cell; never over kMaxRestGapM
  double body_front_m = 0.10;    // the body's front ahead of the axle (the round chassis' radius: the repo's figure, not measured)
  double lens_ahead_m = 0.13;    // the lens ahead of the axle (slam_cam_ahead_mm)
  // A leg is never driven onto floor no frame has certified: it stands still up to certify_wait_s for a first frame that does, and then ends.
  // (2026-12-10, the bins: with the picture full of two bins the layer answered nothing for the whole leg, and a 0.10 m / 0.30 m allowance
  // drove the rover 0.27 m at them.)
  double certify_wait_s = 0.6;
  // A frame sharp enough to follow whose floor model does not describe the floor under the camera (status "model does not describe the floor":
  // under mismatch_min of the bands' nearest rows are in the model) is a picture with no floor in it, or one of new floor or no light. In
  // front of a rover that drives straight it is taken as something close: nofloor_frames of them in a row are a stop, marked nofloor_mark_m
  // from the lens (inside the blind strip: the nearest thing the camera cannot place).
  int nofloor_frames = 3;
  double nofloor_mark_m = 0.30;
  int bound_frames = 3;         // a bottom-row bound with no floor certified out to it is a stop only after this many frames in a row
  double see_near_m = 0.60;     // a remembered foot at least this far from the lens is in the camera's view again (the blind strip ends at 0.55)
};

// The owner's limit: the rover comes to rest no more than 0.10 m from the object (Tom, 2026-12-09).
constexpr double kMaxRestGapM = 0.10;
inline bool rest_gap_valid(double gap_m) { return gap_m >= 0.0 && gap_m <= kMaxRestGapM + 1e-9; }

// The speed the distances are for: the filter's, not under the slowest the rover sustains and not above the ceiling.
inline double effective_speed(const CameraStopConfig& c, double v_filter) { return std::min(c.speed_ceiling_mps, std::max(v_filter, c.speed_floor_mps)); }
// From the lens. Far: stop_m and the run-on. Near: the rest gap from the body's front (the lens is lens_ahead_m - body_front_m ahead of it) and the run-on;
// the remembered foot is judged against it (ApproachMemory), a frame's own foot only through the memory.
inline double stop_range_m(const CameraStopConfig& c, double v) {
  const double base = c.near_approach ? c.rest_gap_m - (c.lens_ahead_m - c.body_front_m) : c.stop_m;
  return base + (c.near_approach ? c.runon_s : c.lead_s) * std::max(v, 0.0);
}
inline double slow_range_m(const CameraStopConfig& c, double v) { return c.slow_m + c.lead_s * std::max(v, 0.0); }
inline double speed_cap(const CameraStopConfig& c, double cruise) { return std::min(cruise, c.cruise_cap_mps); }

// How far the camera must see the way clear for a frame to vouch for it at speed v: the stop distance, and the foot's error.
// The foot must be seen first from at least this far: the stop distance, the foot's error, and the second of the two frames in a row (frame_s on)
// travelled while it is waited for.
inline double vouch_need_m(const CameraStopConfig& c, double v) { return stop_range_m(c, v) + c.err_m + std::max(v, 0.0) * c.frame_s; }

// The margin (m) between the farthest the camera is trusted and that distance: what is left of trust_m. Negative: at this speed the camera cannot
// vouch for a stop, and the drive is in pulses.
inline double trust_margin_m(const CameraStopConfig& c, double v) { return c.trust_m - vouch_need_m(c, v); }

// A frame vouches for the way ahead when it answered and either shows a foot (the stop rule then judges it) or followed the floor clear in the
// corridor as far as a stop at speed v needs, no farther than trust_m (beyond it nothing is vouched for).
inline bool vouches(const CameraStopConfig& c, const CameraRangeIn& in, double v) {
  if (!in.answered) return false;
  if (in.foot && in.range_m <= c.trust_m) return true;  // a foot inside the trusted range: the stop rule judges it
  // (a foot beyond trust_m is a floor-colour guess: the floor was followed clear to it, so to trust_m at most)
  const double clear_to = in.foot ? in.range_m : in.clear_to_m;
  return std::min(clear_to, c.trust_m) >= vouch_need_m(c, v);
}

// A foot the rule may act on: the camera answered, there is a foot in the corridor, and it is inside the range where feet are right.
inline bool foot_trusted(const CameraStopConfig& c, const CameraRangeIn& in) {
  return in.answered && in.foot && in.range_m <= c.trust_m;
}

// ---- the close approach: what the camera certified on this leg, kept in the leg's own frame ----
// The leg is a straight line, so a place in the world on it is one number: s, metres along the line from the leg's start (the axle's s is
// `along`; the body's front is s + body_front_m). The odometry carries the rover along it, so a foot seen at 0.8 m from the lens is at the
// same s when the rover is 0.3 m nearer to it, however long ago the frame was and whatever is in the blind strip. Plain arithmetic, no
// allocation, no clock: the explorer feeds it and the tests ask it the same questions.
struct ApproachMemory {
  bool have_clear = false;  // a frame has certified floor on this leg
  double clear_s = 0;       // ... as far as this (the front's s): the floor was followed clear to here, and no farther
  bool foot = false;        // the nearest foot in the corridor, as two frames in a row saw it
  double foot_s = 0;        // ... where it is (the front's s at which the body would touch it)
  double foot_seen_m = 0;   // ... the range from the lens it was last measured at
  bool foot_bound = false;  // ... it is a bottom-row BOUND (something at or inside the blind strip, put at the body's front), not a measured place
  int streak = 0;           // frames in a row with a trusted foot

  void reset() { *this = ApproachMemory(); }
  // The leg's origin moved by d metres along the line (a rolled leg): the places keep their world place.
  void shift(double d) {
    clear_s -= d;
    foot_s -= d;
  }

  // One frame, made when the body's front was at front_s along the line. The lens is l2f = lens_ahead_m - body_front_m (0.03 m) AHEAD of the front: a foot at range r from the lens is r + l2f from the front.
  //  - A trusted foot (inside trust_m), seen by two frames in a row, is remembered. A foot nearer than the remembered one, or within err_m
  //    beyond it (the same object, measured from nearer), replaces it. One farther by more than that replaces it only when the remembered
  //    one is in the camera's view (see_near_m from the lens or more): it should have been seen there, so it was false or has gone. A foot
  //    in the blind strip is not looked at: it stays.
  //  - A foot on the picture's bottom row is "at or inside the blind strip", a bound and not a place: it only counts when it is nearer than
  //    what is remembered, and then the body is at it already (stop).
  //  - The floor followed clear (to the foot, or to the shortest clear band, at most trust_m) certifies the corridor as far as that.
  void observe(const CameraStopConfig& c, const CameraRangeIn& in, double front_s) {
    if (!in.answered) {
      streak = 0;
      return;
    }
    const double l2f = c.lens_ahead_m - c.body_front_m;
    const bool trusted_foot = in.foot && in.range_m <= c.trust_m;
    double to = c.trust_m;
    if (in.foot) to = std::min(to, in.range_m);
    const bool certifies = (in.bands_clear > 0 || in.foot) && !(in.foot && in.at_bottom);
    if (in.bands_clear > 0) to = std::min(to, in.clear_to_m);
    const double cs = front_s + l2f + to;
    if (certifies && (!have_clear || cs > clear_s)) {
      have_clear = true;
      clear_s = cs;
    }
    const double lens_s = front_s + l2f;
    // A bottom-row foot is a BOUND ("something at or inside the blind strip"), not a place, and the bottom row flickers (2026-12-10: three legs
    // from home each ended at 0.00 m by one, on open carpet; docs/2026-12-09-close-approach.md "The first real run"). So it is a stop only when it
    // contradicts floor a frame certified on this leg (below), never one the leg has no certificate for (nothing was driven onto, and the leg's
    // own rule, "no frame has certified the floor", ends it), and never when clear bands in the same corridor were followed: the floor of those
    // bands is certified, as far as they were followed, and the bound is an object narrower than the corridor beside them, not the body's place.
    if (trusted_foot && in.at_bottom && in.bands_clear > 0) {
      streak = 0;
      const double cs_part = front_s + l2f + std::min(c.trust_m, in.clear_to_m);
      if (!have_clear || cs_part > clear_s) {
        have_clear = true;
        clear_s = cs_part;
      }
      return;
    }
    if (trusted_foot) {
      if (++streak < 2) return;
      if (in.at_bottom) {
        // Blocked across the whole corridor at the picture's bottom: the body is at it only where floor was certified up to or past the bound.
        // With nothing certified out to it, only a bound that holds for bound_frames frames in a row (about half a second, shorter than certify_wait_s)
        // is the body's stop (a wall or a cable in the blind strip marks and ends the leg as before); the bottom row's flicker does not.
        const bool contradicts = (have_clear && lens_s + in.range_m < clear_s) || streak >= c.bound_frames;
        if (contradicts && (!foot || foot_s > lens_s + in.range_m + c.err_m)) {  // (the remembered place is beyond the bound by more than its own error)
          foot = true;
          foot_bound = true;
          foot_s = front_s;
          foot_seen_m = in.range_m;
        }
        return;
      }
      const double p = lens_s + in.range_m;
      if (!foot || p <= foot_s + c.err_m || foot_s - lens_s >= c.see_near_m) {
        foot = true;
        foot_bound = false;
        foot_s = p;
        foot_seen_m = in.range_m;
      }
      return;
    }
    streak = 0;
    if (foot && certifies && cs > foot_s + c.err_m && foot_s - lens_s >= c.see_near_m) foot = false;
  }

  // The gap from the front at front_s to the remembered foot (m; a large number when none).
  double foot_gap(double front_s) const { return foot ? foot_s - front_s : 1e9; }
  // How much certified floor is left ahead of the front (m); with nothing certified yet, none.
  double clear_left(double front_s) const { return have_clear ? clear_s - front_s : 0.0; }
};

// The run-on and the rest gap: the remembered foot stops the rover when the gap to it is no more than this.
inline double near_trigger_m(const CameraStopConfig& c, double v) { return c.rest_gap_m + c.runon_s * std::max(v, 0.0); }

// What the explorer tells the camera view (camera_view.hpp, the console's overlay): the numbers the stop rule is acting on that the frame's own
// range (CameraRangeIn) does not carry, and the words of its last stop decision. Fixed storage; the explorer fills it on rs-map, the view reads it there.
struct CameraStopNote {
  static constexpr std::size_t kVerdictBytes = 200;
  std::int64_t t_ns = 0;         // boot clock: when update() last ran (0: never; the view ignores a note older than a second)
  bool near_rule = true;
  double v_eff = 0;              // the speed the stop distance is for (effective_speed)
  int streak = 0;                // frames in a row with a trusted foot (the rule needs two)
  bool mem_foot = false;         // the near rule remembers a foot ...
  double mem_foot_m = 0;         // ... this far from the lens now, along the heading
  char verdict[kVerdictBytes] = {};
  std::int64_t verdict_t_ns = 0;  // when the last stop decision was made
  std::uint64_t verdict_n = 0;    // how many have been made (a change is a new decision)

  // front_s: the body's front along the leg now; the lens is lens_ahead_m - body_front_m ahead of it.
  void update(std::int64_t now, const CameraStopConfig& c, const ApproachMemory& mem, double front_s, double v, int streak_now) {
    t_ns = now;
    near_rule = c.near_approach;
    v_eff = v;
    streak = streak_now;
    mem_foot = c.near_approach && mem.foot;
    mem_foot_m = mem.foot ? mem.foot_gap(front_s) - (c.lens_ahead_m - c.body_front_m) : 0.0;
  }
  void say(std::int64_t now, const char* text) {
    std::size_t n = std::strlen(text);
    if (n > kVerdictBytes - 1) n = kVerdictBytes - 1;
    std::memcpy(verdict, text, n);
    verdict[n] = '\0';
    verdict_t_ns = now;
    ++verdict_n;
  }
};

// The rover's progress along the leg over the last second or so, to put a frame (made a few tenths of a second ago, its pose known only by
// the frame's time) where the body was when it was taken.
class AlongHistory {
 public:
  void clear() { n_ = 0; }
  void push(std::int64_t t_ns, double along) {
    if (n_ > 0 && t_ns - t_[(head_ + kN - 1) % kN] < 20000000) return;  // 50 a second is plenty
    t_[head_] = t_ns;
    a_[head_] = along;
    head_ = (head_ + 1) % kN;
    if (n_ < kN) ++n_;
  }
  // The progress at t_ns: interpolated; before the oldest the oldest, after the newest the newest.
  double at(std::int64_t t_ns) const {
    if (n_ == 0) return 0;
    const std::size_t newest = (head_ + kN - 1) % kN, oldest = (head_ + kN - n_) % kN;
    if (t_ns >= t_[newest]) return a_[newest];
    if (t_ns <= t_[oldest]) return a_[oldest];
    for (std::size_t k = 1; k < n_; ++k) {
      const std::size_t i1 = (oldest + k) % kN, i0 = (oldest + k - 1) % kN;
      if (t_ns <= t_[i1]) {
        const double f = static_cast<double>(t_ns - t_[i0]) / static_cast<double>(t_[i1] - t_[i0]);
        return a_[i0] + (a_[i1] - a_[i0]) * f;
      }
    }
    return a_[newest];
  }

 private:
  static constexpr std::size_t kN = 96;
  std::int64_t t_[kN] = {};
  double a_[kN] = {};
  std::size_t head_ = 0, n_ = 0;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_CAMERA_STOP_HPP
