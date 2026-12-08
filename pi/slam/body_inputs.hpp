// pi/slam/body_inputs.hpp: what the front end knows about the body between camera frames, kept in
// fixed rings and asked about by time: the gyro (integrated between two frame times, with the gaps and
// restarts of the IMU left out), and the bus's State and Intent (the head's pan angle interpolated to
// a frame time, the wheels' applied PWM, the commands).
//
// Everything answers from the data with times at or before the question's time, plus the one State
// after it that interpolation needs: so the answer is the same whether the data arrive in the order
// of the boot clock (the replay) or with the IMU a little ahead of the frames (the live program). No
// clock, no I/O, no allocation after construction. Tested in test_inputs.cpp.
#ifndef ROVER_SLAM_BODY_INPUTS_HPP
#define ROVER_SLAM_BODY_INPUTS_HPP

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "odometry.hpp"
#include "rotation_source.hpp"
#include "state_decode.hpp"

namespace rover {
namespace slam {

// A ring of (time, value) in time order. Times that do not advance are refused and counted.
template <class T>
class TimeRing {
 public:
  explicit TimeRing(std::size_t capacity = 128) : t_(capacity), v_(capacity) {}

  bool push(std::int64_t t_ns, const T& v) {
    if (n_ > 0 && t_ns < last_time()) {
      ++refused_;
      return false;
    }
    std::size_t idx;
    if (n_ < t_.size()) {
      idx = (start_ + n_) % t_.size();
      ++n_;
    } else {  // full: the oldest is overwritten
      idx = start_;
      start_ = (start_ + 1) % t_.size();
    }
    t_[idx] = t_ns;
    v_[idx] = v;
    return true;
  }

  std::size_t size() const { return n_; }
  void reset() { start_ = n_ = 0; }  // empty (the refused count stays)
  std::uint64_t refused() const { return refused_; }
  std::int64_t time(std::size_t k) const { return t_[(start_ + k) % t_.size()]; }  // k = 0 is the oldest
  const T& value(std::size_t k) const { return v_[(start_ + k) % t_.size()]; }
  std::int64_t last_time() const { return time(n_ - 1); }

  // The index of the newest entry with time <= t_ns, or -1.
  long at_or_before(std::int64_t t_ns) const {
    std::size_t lo = 0, hi = n_;  // first index with time > t_ns
    while (lo < hi) {
      const std::size_t mid = (lo + hi) / 2;
      if (time(mid) <= t_ns) lo = mid + 1;
      else hi = mid;
    }
    return static_cast<long>(lo) - 1;
  }

 private:
  std::vector<std::int64_t> t_;
  std::vector<T> v_;
  std::size_t start_ = 0, n_ = 0;
  std::uint64_t refused_ = 0;
};

struct GyroResult {
  double angle_rad = 0;          // the integral of the yaw rate over the parts of the interval that had data
  std::int64_t covered_ns = 0;   // how much of the interval that was
  std::int64_t span_ns = 0;
  bool valid = false;            // covered at least min_cover of the span: the angle can be used
};

// The gyro's yaw rate (rad/s, positive to the left after the sign is applied), integrated by the
// trapezoid rule between its samples. A stretch between two samples is left out when it is longer than
// gap_ns (the IMU stopped reporting) or an IMU restart came inside it (the hub's state started over);
// after the last sample the rate is held, but for no longer than gap_ns.
class GyroIntegrator {
 public:
  explicit GyroIntegrator(std::size_t capacity = 512) : ring_(capacity), restarts_(16) {}

  void configure(double sign, std::int64_t gap_ns, double min_cover = 0.9) {
    sign_ = sign;
    gap_ns_ = gap_ns;
    min_cover_ = min_cover;
  }

  // The rate is the sensor's z rate in rad/s (the IMU's up axis is +Z); the sign comes from configure.
  void add_sample(std::int64_t t_ns, double wz_rad_s) { ring_.push(t_ns, wz_rad_s * sign_); }
  void add_restart(std::int64_t t_ns) { restarts_.push(t_ns, 0); }

  std::uint64_t refused() const { return ring_.refused(); }
  std::size_t samples() const { return ring_.size(); }

  // The integral over [t0, t1], using samples with times <= t1 only.
  GyroResult integrate(std::int64_t t0, std::int64_t t1) const {
    GyroResult r;
    r.span_ns = t1 - t0;
    if (t1 <= t0 || ring_.size() == 0) return r;
    double sum = 0;
    std::int64_t covered = 0;
    const long last = ring_.at_or_before(t1);
    for (long i = 0; i <= last; ++i) {
      const std::size_t k = static_cast<std::size_t>(i);
      const std::int64_t ti = ring_.time(k);
      const bool has_next = i < last;
      const std::int64_t te = has_next ? ring_.time(k + 1) : t1;
      if (te <= t0 || te <= ti) continue;
      if (te - ti > gap_ns_) continue;
      if (restart_between(ti, te)) continue;
      const double wi = ring_.value(k);
      const double we = has_next ? ring_.value(k + 1) : wi;
      const std::int64_t a = std::max(ti, t0);
      const double dt_seg = static_cast<double>(te - ti);
      const double wa = wi + (we - wi) * static_cast<double>(a - ti) / dt_seg;
      sum += 0.5 * (wa + we) * static_cast<double>(te - a) * 1e-9;
      covered += te - a;
    }
    r.angle_rad = sum;
    r.covered_ns = covered;
    r.valid = static_cast<double>(covered) >= min_cover_ * static_cast<double>(r.span_ns);
    return r;
  }

 private:
  // A restart noticed in (a, b].
  bool restart_between(std::int64_t a, std::int64_t b) const {
    for (std::size_t k = 0; k < restarts_.size(); ++k) {
      const std::int64_t t = restarts_.time(k);
      if (t > a && t <= b) return true;
    }
    return false;
  }

  TimeRing<double> ring_;
  TimeRing<int> restarts_;
  double sign_ = 1.0;
  std::int64_t gap_ns_ = 50000000;
  double min_cover_ = 0.9;
};

// The gyro's three axes as a running integral (the rotation the sensor has turned through since the first sample), asked about by
// time: the rotation between two times is the difference of two lookups, each interpolated between the samples around its time. A
// stretch between two samples longer than gap_ns, or with a restart in it, adds nothing and starts a new "piece"; a question
// across two pieces has no answer. Like the others it answers from the samples around the time asked (the one after it too), so
// the answer does not depend on how many later samples have come in. Rates are taken as the sensor reports them (rad/s about
// its own x, y, z: no sign applied).
class GyroTrack3 : public RotationSource {
 public:
  explicit GyroTrack3(std::size_t capacity = 512) : ring_(capacity), restarts_(16) {}

  void configure(std::int64_t gap_ns) { gap_ns_ = gap_ns; }

  void add_sample(std::int64_t t_ns, double wx, double wy, double wz) {
    Sample s;
    s.w[0] = wx;
    s.w[1] = wy;
    s.w[2] = wz;
    if (ring_.size() > 0) {
      const std::int64_t tl = ring_.last_time();
      if (t_ns < tl) {
        ring_.push(t_ns, s);  // refused, and counted, by the ring
        return;
      }
      const Sample& l = ring_.value(ring_.size() - 1);
      if (t_ns - tl > gap_ns_ || restart_between(tl, t_ns)) {
        for (int k = 0; k < 3; ++k) s.c[k] = l.c[k];
        s.piece = l.piece + 1;
      } else {
        const double dt = static_cast<double>(t_ns - tl) * 1e-9;
        for (int k = 0; k < 3; ++k) s.c[k] = l.c[k] + 0.5 * (l.w[k] + s.w[k]) * dt;
        s.piece = l.piece;
      }
    }
    ring_.push(t_ns, s);
  }
  void add_restart(std::int64_t t_ns) { restarts_.push(t_ns, 0); }

  bool covers(std::int64_t t_ns) const override { return ring_.size() > 0 && ring_.last_time() >= t_ns; }
  bool alive(std::int64_t t_ns) const override { return ring_.size() > 0 && ring_.last_time() >= t_ns - 300000000; }

  bool rotation_between(std::int64_t t0_ns, std::int64_t t1_ns, double out[3]) const override {
    double c0[3], c1[3];
    std::uint32_t p0, p1;
    if (!at(t0_ns, c0, &p0) || !at(t1_ns, c1, &p1) || p0 != p1) return false;
    for (int k = 0; k < 3; ++k) out[k] = c1[k] - c0[k];
    return true;
  }

 private:
  struct Sample {
    double w[3] = {0, 0, 0};  // rad/s
    double c[3] = {0, 0, 0};  // rad, the running integral
    std::uint32_t piece = 0;
  };

  // The integral at a time, interpolated between the two samples around it; false before the first sample or after the last.
  bool at(std::int64_t t_ns, double c[3], std::uint32_t* piece) const {
    const long i = ring_.at_or_before(t_ns);
    if (i < 0) return false;
    const std::size_t k = static_cast<std::size_t>(i);
    const Sample& a = ring_.value(k);
    const std::int64_t ta = ring_.time(k);
    if (ta == t_ns || k + 1 >= ring_.size()) {
      if (ta != t_ns) return false;  // newer than the newest sample: not known yet
      for (int j = 0; j < 3; ++j) c[j] = a.c[j];
      *piece = a.piece;
      return true;
    }
    const Sample& b = ring_.value(k + 1);
    const std::int64_t tb = ring_.time(k + 1);
    if (b.piece != a.piece) return false;  // inside a gap
    const double f = tb > ta ? static_cast<double>(t_ns - ta) / static_cast<double>(tb - ta) : 0.0;
    for (int j = 0; j < 3; ++j) c[j] = a.c[j] + (b.c[j] - a.c[j]) * f;
    *piece = a.piece;
    return true;
  }

  bool restart_between(std::int64_t a, std::int64_t b) const {
    for (std::size_t k = 0; k < restarts_.size(); ++k) {
      const std::int64_t t = restarts_.time(k);
      if (t > a && t <= b) return true;
    }
    return false;
  }

  TimeRing<Sample> ring_;
  TimeRing<int> restarts_;
  std::int64_t gap_ns_ = 50000000;
};

// The State and Intent messages by time.
class BusHistory {
 public:
  BusHistory() : states_(128), intents_(64) {}

  void add_state(std::int64_t t_ns, const BusState& s) { states_.push(t_ns, s); }
  void add_intent(std::int64_t t_ns, const BusIntent& i) { intents_.push(t_ns, i); }

  // The head's pan angle (degrees, the firmware's applied value) at t_ns, interpolated between the
  // State before and the State after. With none after, the last is held for hold_ns at most.
  bool pan_at(std::int64_t t_ns, double* deg, std::int64_t hold_ns = 150000000) const {
    const long i = states_.at_or_before(t_ns);
    if (i < 0) return false;
    // Skip States without a pan.
    long a = i;
    while (a >= 0 && !states_.value(static_cast<std::size_t>(a)).have_pan) --a;
    if (a < 0) return false;
    const std::size_t ka = static_cast<std::size_t>(a);
    long b = i + 1;
    while (b < static_cast<long>(states_.size()) && !states_.value(static_cast<std::size_t>(b)).have_pan) ++b;
    const double va = states_.value(ka).pan_applied_deg;
    if (b >= static_cast<long>(states_.size())) {
      if (t_ns - states_.time(ka) > hold_ns) return false;
      *deg = va;
      return true;
    }
    const std::size_t kb = static_cast<std::size_t>(b);
    const double vb = states_.value(kb).pan_applied_deg;
    const double span = static_cast<double>(states_.time(kb) - states_.time(ka));
    const double f = span > 0 ? static_cast<double>(t_ns - states_.time(ka)) / span : 0.0;
    *deg = va + (vb - va) * f;
    return true;
  }

  // The newest State at or before t_ns, and its age; false when there is none.
  bool state_at(std::int64_t t_ns, BusState* s, std::int64_t* age_ns) const {
    const long i = states_.at_or_before(t_ns);
    if (i < 0) return false;
    *s = states_.value(static_cast<std::size_t>(i));
    *age_ns = t_ns - states_.time(static_cast<std::size_t>(i));
    return true;
  }

  // The wheels' applied PWM and the pack over [t0, t1] as pieces of constant PWM, in order: each State
  // holds from its time to the next State's, and for no longer than hold_ns (the firmware stops the
  // motors 300 ms after the last command; beyond the hold the wheels are taken as not driven). *known is
  // true when State covered the whole interval. Pieces beyond max are merged into the last. Returns the
  // number of pieces (0 for an empty interval).
  int wheel_segments(std::int64_t t0, std::int64_t t1, WheelSeg* out, int max, bool* known, double default_pack_v,
                     std::int64_t hold_ns = 250000000) const {
    *known = true;
    if (t1 <= t0 || max <= 0) return 0;
    long cur = states_.at_or_before(t0);
    std::int64_t c = t0;
    double pack = default_pack_v;
    for (long k = cur; k >= 0; --k) {  // the newest pack voltage at or before the start
      const float pv = states_.value(static_cast<std::size_t>(k)).pack_v;
      if (pv > 1.0f) {
        pack = static_cast<double>(pv);
        break;
      }
    }
    int n = 0;
    while (c < t1) {
      double l = 0, r = 0;
      bool have = false;
      std::int64_t end = t1;
      const std::size_t next = static_cast<std::size_t>(cur + 1);
      if (next < states_.size()) end = std::min(end, states_.time(next));  // the next State, or the first one
      if (cur >= 0) {
        const std::size_t kc = static_cast<std::size_t>(cur);
        const BusState& s = states_.value(kc);
        const std::int64_t held_until = states_.time(kc) + hold_ns;
        if (s.pack_v > 1.0f) pack = static_cast<double>(s.pack_v);
        have = s.have_wheels && c < held_until;
        if (have) {
          l = static_cast<double>(s.left_applied);
          r = static_cast<double>(s.right_applied);
          end = std::min(end, held_until);  // held too long: then not driven, until the next State
        }
      }
      if (!have) *known = false;
      if (end <= c) end = std::min(t1, c + 1);
      WheelSeg seg;
      seg.dt_s = static_cast<double>(end - c) * 1e-9;
      seg.pwm_l = l;
      seg.pwm_r = r;
      seg.pack_v = pack;
      if (n < max) {
        out[n++] = seg;
      } else {  // merge into the last piece: keep its PWM, add the time
        out[n - 1].dt_s += seg.dt_s;
      }
      c = end;
      // Move to the State that now holds, if time has reached its successor.
      while (static_cast<std::size_t>(cur + 1) < states_.size() && states_.time(static_cast<std::size_t>(cur + 1)) <= c) ++cur;
    }
    return n;
  }

  bool intent_at(std::int64_t t_ns, BusIntent* in, std::int64_t* age_ns) const {
    const long i = intents_.at_or_before(t_ns);
    if (i < 0) return false;
    *in = intents_.value(static_cast<std::size_t>(i));
    *age_ns = t_ns - intents_.time(static_cast<std::size_t>(i));
    return true;
  }

  // Whether a State exists after t_ns (the interpolation's far end).
  bool state_after(std::int64_t t_ns) const { return states_.size() > 0 && states_.last_time() > t_ns; }

 private:
  TimeRing<BusState> states_;
  TimeRing<BusIntent> intents_;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_BODY_INPUTS_HPP
