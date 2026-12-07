// pi/slam/test_wheels.hpp: the rover's drive as the host tests stand it in, a C++ copy of sim/wheel_model.py (read that file for the
// equations and where they come from). Two motors with a gain and a gearbox friction each, a 1.5 kg body with a drag on its motion and a
// scrub on its turning, a delay from the PWM the firmware showed to the volts, no-slip wheels. Stepped 1 ms at a time, so a run is the same
// each time: nothing here reads a clock.
//
// kCarpet20261207 is sim/wheel_model.py's REDUCED["carpet-2026-12-07"], fitted to the real rover's recordings of 2026-12-07 on carpet
// (sim/fit_wheels.py): the right wheel's gain is 14 % under the left's and its deadband 0.3 V higher, so the rover curves to the right at
// equal PWM and pivots about its right wheel at the lowest levels. kEqual is a matched pair.
#ifndef ROVER_SLAM_TEST_WHEELS_HPP
#define ROVER_SLAM_TEST_WHEELS_HPP

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <vector>

namespace rover {
namespace slam {
namespace testwheels {

struct WheelSet {
  double gain_l, friction_l, gain_r, friction_r;  // m/s per volt, N
  double drag_n, scrub_nm, delay_s;
};

constexpr WheelSet kCarpet20261207 = {0.1174, 0.702, 0.1005, 0.777, 0.851, 0.0102, 0.017};
constexpr WheelSet kEqual = {0.1174, 0.702, 0.1174, 0.702, 0.851, 0.0102, 0.017};
// Other floors, for the stress runs: the right wheel 25 % under the left's (a heavier carpet), the left wheel the weak one (the pair the
// other way round), and the carpet's pair with twice the drag and half again the friction (a deep pile).
constexpr WheelSet kWeakRight25 = {0.1174, 0.702, 0.0880, 0.777, 0.851, 0.0102, 0.017};
constexpr WheelSet kWeakLeft = {0.1005, 0.777, 0.1174, 0.702, 0.851, 0.0102, 0.017};
constexpr WheelSet kDeepPile = {0.1174, 1.05, 0.1005, 1.17, 1.70, 0.0150, 0.017};

constexpr double kTrackM = 0.18, kDropV = 2.6, kMotorK = 6.5588, kMassKg = 1.54, kInertia = 0.014, kSmooth = 0.004;

inline double sat1(double x) { return x < -1 ? -1 : (x > 1 ? 1 : x); }

class RigidPlant {
 public:
  explicit RigidPlant(const WheelSet& w, double pack_v = 12.1) : w_(w), pack_(pack_v) {
    delay_ms_ = static_cast<std::size_t>(std::lround(w.delay_s * 1000.0));
  }

  // One millisecond with the PWMs the firmware shows now.
  void step_ms(int pwm_l, int pwm_r) {
    q_.push_back({pwm_l, pwm_r});
    int l = 0, r = 0;
    if (q_.size() > delay_ms_) {
      l = q_[head_].l;
      r = q_[head_].r;
      ++head_;
      if (head_ > 4096) {
        q_.erase(q_.begin(), q_.begin() + static_cast<std::ptrdiff_t>(head_));
        head_ = 0;
      }
    }
    const double dt = 0.001, b = kTrackM;
    const double ul = v - 0.5 * b * om, ur = v + 0.5 * b * om;
    const double fl = kMotorK * (w_.gain_l * volts(l) - ul) - w_.friction_l * sat1(ul / kSmooth);
    const double fr = kMotorK * (w_.gain_r * volts(r) - ur) - w_.friction_r * sat1(ur / kSmooth);
    const double a = (fl + fr - w_.drag_n * sat1(v / kSmooth)) / kMassKg;
    const double al = (0.5 * b * (fr - fl) - w_.scrub_nm * sat1(om / (kSmooth / b))) / kInertia;
    v += a * dt;
    om += al * dt;
    x += v * std::cos(th) * dt;
    y += v * std::sin(th) * dt;
    th += om * dt;
  }

  double x = 0, y = 0, th = 0, v = 0, om = 0;

 private:
  struct P {
    int l, r;
  };
  double volts(int pwm) const { return pwm == 0 ? 0.0 : std::copysign(std::max(pack_ - kDropV, 0.0) * std::abs(pwm) / 255.0, pwm); }
  WheelSet w_;
  double pack_;
  std::size_t delay_ms_ = 0, head_ = 0;
  std::vector<P> q_;
};

// roverd's mix (pi/roverd/src/protocol.cpp): the PWMs of a linear and an angular level (left positive), the larger scaled to 150.
inline void mix(double lin, double ang, int* l, int* r) {
  lin = sat1(lin);
  ang = sat1(ang);
  double a = (lin - ang) * 150.0, b = (lin + ang) * 150.0;
  const double m = std::max(std::fabs(a), std::fabs(b));
  if (m > 150.0) {
    a *= 150.0 / m;
    b *= 150.0 / m;
  }
  *l = static_cast<int>(std::lround(a));
  *r = static_cast<int>(std::lround(b));
}

}  // namespace testwheels
}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_TEST_WHEELS_HPP
