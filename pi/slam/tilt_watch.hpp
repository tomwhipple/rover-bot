// pi/slam/tilt_watch.hpp: the body has left level (rover-bot#123, docs/2026-12-11-tilt-stop.md). A rover with a camera and no range
// sensor drives its wheel or its nose up onto something low that the camera did not see; the IMU is the only thing that notices.
//
// WHAT IT MEASURES. The direction of "up" in the body's frame, two ways, and it trips only when both say the same thing:
//   * the accelerometer's gravity, an exponential average of the accepted samples (|a| within accel_gate_ms2 of g: a knock is not gravity);
//   * the game rotation vector's up row (2(xz - wy), 2(yz + wx), 1 - 2(x^2 + y^2)) of the BNO085's quaternion (yaw-free, so a pivot does not enter).
// Each is compared with a reference direction of its own. The body is TILTED when the accelerometer's departure from its reference, taken ALONG the
// quaternion's departure, and the quaternion's own departure are both over trip_deg for hold_s of time (a time, not a sample count: the live hub is read
// at about 250 Hz, the recordings keep 100 Hz, the answer is the same). Why both: on 2026-12-09 (20261209-233118, t 507.0) the quaternion alone jumped
// 16 degrees in one sample with the accelerometer level (a fusion artefact after a knock), and the accelerometer alone reads 4 to 7 degrees for single samples
// on every start and stop; each has false alarms the other does not share (docs/2026-12-11-tilt-stop.md).
//
// THE REFERENCE (what "level" is for this rover, here, now). The rover's own level moves by up to 4 degrees with the caster after a pivot, and a floor
// can really slope, so a fixed level is wrong. The reference follows the measurement
//   * with time constant rest_tau_s (1 s) while the gyro has been quiet (|w| under rest_gyro_rad_s) for rest_hold_s: a rover at rest takes its level;
//   * with slow_tau_s (30 s) always, so that a slope the rover is driven up and a drift of the sensor are followed, a climb of a second is not;
//   * at once when a forward command begins (on_command: a leg starts from the level it starts at, which the pivot before it just changed);
//   * never while TILTED: the level the rover was at before it climbed is kept until it is back (a rover that sits at 15 degrees at rest must not take
//     15 degrees for level).
// TILTED is cleared when both measures are under clear_deg for clear_hold_s. trips() counts the times it was set; the details of the last trip are kept.
//
// COST. O(1) per sample, no allocation, no trig on the hot path: a quaternion sample is nine multiplications and a square root; an accelerometer sample
// is the average, two square roots and the comparisons (the chord of the threshold, 2 sin(trip/2), is made once, so no angle is ever computed per sample);
// atan2 and asin are used only when a trip is recorded and by the accessors that make degrees for a log line.
//
// Not thread safe: one owner (the core's thread). A sample out of time order or a non-finite one is ignored.
#ifndef ROVER_SLAM_TILT_WATCH_HPP
#define ROVER_SLAM_TILT_WATCH_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace rover {
namespace slam {

struct TiltConfig {
  double trip_deg = 6.0;       // both measures over this ...
  double hold_s = 0.2;         // ... for this long (continuously) is a trip
  double clear_deg = 3.0;      // under this for clear_hold_s clears it
  double clear_hold_s = 0.5;
  double accel_tau_s = 0.15;   // the accelerometer's average
  double accel_gate_ms2 = 1.2; // a sample whose length is further than this from g is not gravity (a knock) and is skipped
  double rest_gyro_rad_s = 0.04;
  double rest_hold_s = 0.3;
  double rest_tau_s = 1.0;
  double slow_tau_s = 30.0;
  double fresh_s = 0.3;        // the quaternion must be this young for a verdict (and the accelerometer too)
  double forward_cmd_min = 0.05;  // a command over this is "forward" for on_command
  double forward_gap_s = 0.3;     // a forward command after this long without one begins a leg
};

// What the last trip looked like (degrees; pitch positive nose down, roll positive right side down, as attitude.hpp, from the quaternion's departure).
struct TiltTrip {
  std::int64_t t_ns = 0;
  double tilt_deg = 0;
  double pitch_down_deg = 0;
  double roll_right_deg = 0;
};

class TiltWatch {
 public:
  explicit TiltWatch(const TiltConfig& c = TiltConfig()) : c_(c) {
    trip_chord2_ = chord2_of(c_.trip_deg);
    clear_chord2_ = chord2_of(c_.clear_deg);
    hold_ns_ = static_cast<std::int64_t>(c_.hold_s * 1e9);
    clear_hold_ns_ = static_cast<std::int64_t>(c_.clear_hold_s * 1e9);
    fresh_ns_ = static_cast<std::int64_t>(c_.fresh_s * 1e9);
    rest_hold_ns_ = static_cast<std::int64_t>(c_.rest_hold_s * 1e9);
    forward_gap_ns_ = static_cast<std::int64_t>(c_.forward_gap_s * 1e9);
    rest_g2_ = c_.rest_gyro_rad_s * c_.rest_gyro_rad_s;
    trip_chord_ = std::sqrt(trip_chord2_);
  }

  // The gyro (rad/s, the sensor's axes): only whether the body is at rest.
  void add_gyro(std::int64_t t_ns, double gx, double gy, double gz) {
    const double g2 = gx * gx + gy * gy + gz * gz;
    if (!std::isfinite(g2) || t_ns < gyro_t_) return;
    gyro_t_ = t_ns;
    gyro2_ = g2;
  }

  // A forward command (the Intent's linear level; 0 or negative: none). The first one after forward_gap_s without one re-takes the reference.
  void on_command(std::int64_t t_ns, double linear) {
    if (!(linear > c_.forward_cmd_min)) return;
    if (!fwd_ever_ || t_ns - fwd_t_ >= forward_gap_ns_) rebase_ = true;
    fwd_ever_ = true;
    fwd_t_ = t_ns;
  }

  // The game rotation vector (the BNO085's i, j, k, real).
  void add_grv(std::int64_t t_ns, double qx, double qy, double qz, double qw) {
    if (t_ns < grv_t_) return;
    double ux = 2.0 * (qx * qz - qw * qy), uy = 2.0 * (qy * qz + qw * qx), uz = 1.0 - 2.0 * (qx * qx + qy * qy);
    const double n2 = ux * ux + uy * uy + uz * uz;
    if (!std::isfinite(n2) || n2 < 0.5 || n2 > 2.0) return;
    const double inv = 1.0 / std::sqrt(n2);
    ux *= inv;
    uy *= inv;
    uz *= inv;
    const double dt = step_dt(t_ns, grv_t_);
    grv_t_ = t_ns;
    if (!have_g_) {
      have_g_ = true;
      rg_[0] = ux, rg_[1] = uy, rg_[2] = uz;
    }
    if (rebase_g_) {
      rebase_g_ = false;
      rg_[0] = ux, rg_[1] = uy, rg_[2] = uz;
    }
    ug_[0] = ux, ug_[1] = uy, ug_[2] = uz;
    dg_[0] = ux - rg_[0], dg_[1] = uy - rg_[1], dg_[2] = uz - rg_[2];
    dg2_ = dg_[0] * dg_[0] + dg_[1] * dg_[1] + dg_[2] * dg_[2];
    if (!tripped_) follow(rg_, ug_, dt, t_ns);
  }

  // The accelerometer (m/s^2, the sensor's axes). The verdict is made here.
  void add_accel(std::int64_t t_ns, double ax, double ay, double az) {
    if (t_ns < acc_t_) return;
    const double a2 = ax * ax + ay * ay + az * az;
    if (!std::isfinite(a2)) return;
    const double dt = step_dt(t_ns, acc_t_);
    acc_t_ = t_ns;
    // at rest: the gyro has been quiet for rest_hold_s (a gyro that is away is not "quiet": no sample, no rest)
    const bool quiet = gyro_t_ != 0 && t_ns - gyro_t_ <= fresh_ns_ && gyro2_ < rest_g2_;
    if (quiet) {
      if (rest_since_ == 0) rest_since_ = t_ns;
    } else {
      rest_since_ = 0;
    }
    const double g = std::sqrt(a2);
    if (!have_a_) {
      if (g < 1.0) return;
      have_a_ = true;
      ema_[0] = ax, ema_[1] = ay, ema_[2] = az;
    } else if (std::fabs(g - kG) <= c_.accel_gate_ms2) {
      const double k = std::min(1.0, dt / c_.accel_tau_s);
      ema_[0] += (ax - ema_[0]) * k;
      ema_[1] += (ay - ema_[1]) * k;
      ema_[2] += (az - ema_[2]) * k;
    }
    const double en = std::sqrt(ema_[0] * ema_[0] + ema_[1] * ema_[1] + ema_[2] * ema_[2]);
    if (!(en > 1.0)) return;
    const double inv = 1.0 / en;
    ua_[0] = ema_[0] * inv, ua_[1] = ema_[1] * inv, ua_[2] = ema_[2] * inv;
    if (!have_ra_) {
      have_ra_ = true;
      ra_[0] = ua_[0], ra_[1] = ua_[1], ra_[2] = ua_[2];
    }
    if (rebase_ && !tripped_) {  // a leg begins: the level it begins at (both measures)
      rebase_ = false;
      ra_[0] = ua_[0], ra_[1] = ua_[1], ra_[2] = ua_[2];
      rebase_g_ = true;
      if (have_g_) {
        rg_[0] = ug_[0], rg_[1] = ug_[1], rg_[2] = ug_[2];
        rebase_g_ = false;
        dg_[0] = dg_[1] = dg_[2] = 0.0;
        dg2_ = 0.0;
      }
    } else if (rebase_) {
      rebase_ = false;  // (tripped: the reference stays where it was)
    }
    da_[0] = ua_[0] - ra_[0], da_[1] = ua_[1] - ra_[1], da_[2] = ua_[2] - ra_[2];
    if (!tripped_) follow(ra_, ua_, dt, t_ns);
    verdict(t_ns);
  }

  // True while the body is over the limit (set at a trip, cleared when it is back near level).
  bool tilted() const { return tripped_; }
  // How many times it was set; the last one's numbers.
  std::uint64_t trips() const { return trips_; }
  const TiltTrip& last_trip() const { return trip_; }
  // Whether a verdict can be given now (both measures fresh and with a reference).
  bool ready(std::int64_t now_ns) const { return have_g_ && have_ra_ && now_ns - grv_t_ <= fresh_ns_ && now_ns - acc_t_ <= fresh_ns_; }
  // The quaternion's departure from its reference now, in degrees (an asin: for a log line or a once-a-frame snapshot, not per sample).
  double departure_deg() const { return deg_of(dg2_); }
  // The largest departure (degrees) seen since the trip began (while tilted); 0 when not tilted.
  double peak_deg() const { return tripped_ ? deg_of(peak2_) : 0.0; }
  const TiltConfig& config() const { return c_; }

 private:
  static constexpr double kG = 9.80665;
  static constexpr double kRad = 3.14159265358979323846 / 180.0;

  static double chord2_of(double deg) {
    const double c = 2.0 * std::sin(0.5 * deg * kRad);
    return c * c;
  }
  static double deg_of(double chord2) { return 2.0 * std::asin(std::min(1.0, 0.5 * std::sqrt(chord2))) / kRad; }
  static double step_dt(std::int64_t t, std::int64_t prev) {
    if (prev == 0) return 0.01;
    const double dt = static_cast<double>(t - prev) * 1e-9;
    return dt > 0.0 && dt <= 0.5 ? dt : 0.01;
  }

  // The reference follows u: fast at rest, slowly always.
  void follow(double* r, const double* u, double dt, std::int64_t t_ns) {
    const bool rest = rest_since_ != 0 && t_ns - rest_since_ >= rest_hold_ns_;
    const double k = std::min(1.0, dt / (rest ? c_.rest_tau_s : c_.slow_tau_s));
    r[0] += (u[0] - r[0]) * k;
    r[1] += (u[1] - r[1]) * k;
    r[2] += (u[2] - r[2]) * k;
    const double n = std::sqrt(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]);
    if (n > 0.5) {
      const double inv = 1.0 / n;
      r[0] *= inv, r[1] *= inv, r[2] *= inv;
    }
  }

  void verdict(std::int64_t t_ns) {
    if (!ready(t_ns)) {
      over_since_ = 0;
      return;
    }
    // over: the quaternion's departure is over the chord, and the accelerometer's departure ALONG it is too
    bool over = false;
    double dot = 0;
    if (dg2_ > trip_chord2_) {
      dot = da_[0] * dg_[0] + da_[1] * dg_[1] + da_[2] * dg_[2];
      over = dot > trip_chord_ * std::sqrt(dg2_);
    }
    if (!tripped_) {
      if (!over) {
        over_since_ = 0;
        return;
      }
      if (over_since_ == 0) over_since_ = t_ns;
      if (t_ns - over_since_ >= hold_ns_) {
        tripped_ = true;
        ++trips_;
        peak2_ = dg2_;
        under_since_ = 0;
        trip_.t_ns = t_ns;
        trip_.tilt_deg = deg_of(dg2_);
        // pitch and roll of the departure, as attitude.hpp has them (this is the once-per-trip trig)
        trip_.pitch_down_deg = (-std::atan2(ug_[0], std::hypot(ug_[1], ug_[2])) + std::atan2(rg_[0], std::hypot(rg_[1], rg_[2]))) / kRad;
        trip_.roll_right_deg = (std::atan2(ug_[1], ug_[2]) - std::atan2(rg_[1], rg_[2])) / kRad;
        over_since_ = 0;
      }
      return;
    }
    if (dg2_ > peak2_) peak2_ = dg2_;
    const bool near_level = dg2_ < clear_chord2_ && (da_[0] * da_[0] + da_[1] * da_[1] + da_[2] * da_[2]) < clear_chord2_;
    if (near_level) {
      if (under_since_ == 0) under_since_ = t_ns;
      if (t_ns - under_since_ >= clear_hold_ns_) {
        tripped_ = false;
        under_since_ = 0;
        peak2_ = 0;
      }
    } else {
      under_since_ = 0;
    }
  }

  TiltConfig c_;
  double trip_chord2_ = 0, trip_chord_ = 0, clear_chord2_ = 0, rest_g2_ = 0;
  std::int64_t hold_ns_ = 0, clear_hold_ns_ = 0, fresh_ns_ = 0, rest_hold_ns_ = 0, forward_gap_ns_ = 0;

  // the gyro and the commands
  std::int64_t gyro_t_ = 0, rest_since_ = 0, fwd_t_ = 0;
  double gyro2_ = 1.0;
  bool fwd_ever_ = false, rebase_ = false, rebase_g_ = false;

  // the quaternion's up, its reference and departure
  std::int64_t grv_t_ = 0;
  bool have_g_ = false;
  double ug_[3] = {0, 0, 1}, rg_[3] = {0, 0, 1}, dg_[3] = {0, 0, 0};
  double dg2_ = 0;

  // the accelerometer's average, its reference and departure
  std::int64_t acc_t_ = 0;
  bool have_a_ = false, have_ra_ = false;
  double ema_[3] = {0, 0, 0}, ua_[3] = {0, 0, 1}, ra_[3] = {0, 0, 1}, da_[3] = {0, 0, 0};

  // the verdict
  bool tripped_ = false;
  std::int64_t over_since_ = 0, under_since_ = 0;
  double peak2_ = 0;
  std::uint64_t trips_ = 0;
  TiltTrip trip_;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_TILT_WATCH_HPP
