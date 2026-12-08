// pi/slam/imu_witness.hpp: the gyro as a witness that the body is at rest (rover-bot#42, docs/2026-12-07-imu-motion-witness.md).
//
// What it computes: the rms, over the last window_s seconds, of the gyro's 1.5 to 6 Hz band (summed over the three axes, rad/s): a
// high-pass at lo_hz then a low-pass at hi_hz, one biquad each, run on each axis, the squares of the outputs summed. A rover that rolls
// over carpet rocks in this band (creep at 3 to 5 cm/s 0.014 to 0.12 rad/s, cruise 0.06 to 0.25); a rover with its wheels driven and not
// moving does not (0.002 to 0.003 after the first second of strain, the same as the head sweeping or wheels in the air), and a rover at
// rest reads 0.000. The accelerometer says the same with more noise (no better a witness: docs, section 4), so it is not read.
//
// IT HAS NO CLOCK AND NO ALLOCATION: add_gyro() is 3 axes x 2 biquads of 5 multiplies and the sum of squares (about 36 multiply-adds a
// sample, 3600 a second at 100 Hz), the window is a ring of 256 (time, power) pairs, rms_at() sums at most 50 of them once a frame.
//
// DROPOUTS (the hub restarts under motor power and the gyro goes away for 0.3 s or more): a gap of over gap_ns between samples, or a restart
// noted by add_restart(), clears the filters (their state is zero again: a filter that ran across a hole would ring), and the output is not
// trusted until settle_s of samples have gone through; a window with under 80 % of its samples or a hole of over 3 samples says "not
// valid" and the caller treats that as no evidence either way (the odometry's rule restarts its count).
#ifndef ROVER_SLAM_IMU_WITNESS_HPP
#define ROVER_SLAM_IMU_WITNESS_HPP

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace rover {
namespace slam {

struct ImuWitnessConfig {
  double rate_hz = 100.0;  // the gyro report's rate (imu_gyro_interval_us 10000)
  double lo_hz = 1.5;      // the band: rolling's rocking and the wheels' stick-slip, under the gear tones and over the turn's own rate
  double hi_hz = 6.0;
  double window_s = 0.5;   // the rms is over this (0.3 s: more false calls; 1 s: slower; docs section 3)
  double settle_s = 0.4;   // after a (re)start of the filters their output is not trusted for this long
  std::int64_t gap_ns = 50000000;  // a longer hole between samples restarts the filters (slam_gyro_gap_ms)
};

class ImuWitness {
 public:
  ImuWitness() { configure(ImuWitnessConfig()); }
  explicit ImuWitness(const ImuWitnessConfig& c) { configure(c); }

  void configure(const ImuWitnessConfig& c) {
    cfg_ = c;
    design(&hp_, true, c.lo_hz);
    design(&lp_, false, c.hi_hz);
    reset_state();
    head_ = count_ = 0;
    last_t_ = 0;
    start_t_ = 0;
  }

  // One gyro sample (rad/s about x, y, z) at t_ns (monotonic; an earlier or equal time is ignored).
  void add_gyro(std::int64_t t_ns, double x, double y, double z) {
    if (count_ > 0 && t_ns <= last_t_) return;
    if (count_ == 0 || t_ns - last_t_ > cfg_.gap_ns) {
      reset_state();
      start_t_ = t_ns;
    }
    const double in[3] = {x, y, z};
    double p = 0;
    for (int k = 0; k < 3; ++k) {
      const double y1 = run(&hp_, &s_hp_[k], in[k]);
      const double y2 = run(&lp_, &s_lp_[k], y1);
      p += y2 * y2;
    }
    Entry& e = ring_[head_];
    e.t_ns = t_ns;
    e.power = p;
    e.settled = static_cast<double>(t_ns - start_t_) * 1e-9 >= cfg_.settle_s;
    head_ = (head_ + 1) % kRing;
    if (count_ < kRing) ++count_;
    last_t_ = t_ns;
  }

  // The hub restarted: what came before says nothing about what comes after.
  void add_restart(std::int64_t t_ns) {
    reset_state();
    start_t_ = 0;
    last_t_ = t_ns;  // the next sample starts the filters afresh when it comes
    count_ = 0;
    head_ = 0;
  }

  // The band's rms over (t_ns - window_s, t_ns] (rad/s) and true when the window is whole: at least 80 % of the expected samples, none missing in
  // a run of over 3, and the filters settled for all of them. False: no evidence (*rms is left alone).
  bool rms_at(std::int64_t t_ns, double* rms) const {
    const std::int64_t w = static_cast<std::int64_t>(cfg_.window_s * 1e9);
    int n = 0;
    double sum = 0;
    std::int64_t prev = 0;
    const double max_gap = 3.5 * 1e9 / cfg_.rate_hz;
    for (std::size_t i = 0; i < count_; ++i) {
      const Entry& e = ring_[(head_ + kRing - count_ + i) % kRing];
      if (e.t_ns > t_ns || e.t_ns <= t_ns - w) continue;
      if (!e.settled) return false;
      if (n > 0 && static_cast<double>(e.t_ns - prev) > max_gap) return false;
      prev = e.t_ns;
      sum += e.power;
      ++n;
    }
    if (n < static_cast<int>(0.8 * cfg_.window_s * cfg_.rate_hz)) return false;
    *rms = std::sqrt(sum / n);
    return true;
  }

  const ImuWitnessConfig& config() const { return cfg_; }

 private:
  static constexpr std::size_t kRing = 256;
  struct Entry {
    std::int64_t t_ns = 0;
    double power = 0;
    bool settled = false;
  };
  struct Biquad {
    double b0 = 0, b1 = 0, b2 = 0, a1 = 0, a2 = 0;
  };
  struct State {
    double x1 = 0, x2 = 0, y1 = 0, y2 = 0;
  };

  // RBJ cookbook second-order high- or low-pass, Q = 1/sqrt(2); the same arithmetic as sim/imu_witness.py's biquad().
  void design(Biquad* b, bool high, double f0) const {
    const double kPiL = 3.14159265358979323846;
    const double q = 0.7071067811865476;
    const double w0 = 2.0 * kPiL * f0 / cfg_.rate_hz;
    const double cw = std::cos(w0), sw = std::sin(w0);
    const double alpha = sw / (2.0 * q);
    const double a0 = 1.0 + alpha;
    if (high) {
      b->b0 = (1.0 + cw) / 2.0 / a0;
      b->b1 = -(1.0 + cw) / a0;
      b->b2 = b->b0;
    } else {
      b->b0 = (1.0 - cw) / 2.0 / a0;
      b->b1 = (1.0 - cw) / a0;
      b->b2 = b->b0;
    }
    b->a1 = -2.0 * cw / a0;
    b->a2 = (1.0 - alpha) / a0;
  }

  static double run(const Biquad* b, State* s, double x) {
    const double y = b->b0 * x + b->b1 * s->x1 + b->b2 * s->x2 - b->a1 * s->y1 - b->a2 * s->y2;
    s->x2 = s->x1;
    s->x1 = x;
    s->y2 = s->y1;
    s->y1 = y;
    return y;
  }

  void reset_state() {
    for (int k = 0; k < 3; ++k) s_hp_[k] = s_lp_[k] = State();
  }

  ImuWitnessConfig cfg_;
  Biquad hp_, lp_;
  State s_hp_[3], s_lp_[3];
  Entry ring_[kRing];
  std::size_t head_ = 0, count_ = 0;
  std::int64_t last_t_ = 0, start_t_ = 0;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_IMU_WITNESS_HPP
