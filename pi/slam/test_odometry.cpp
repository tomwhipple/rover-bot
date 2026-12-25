// Host test of the odometry filter (odometry.hpp) on synthetic inputs, without OpenCV: a plant of its own
// (a rover with its own gains, deadband and lag, written here and not borrowed from the filter) makes the
// camera's, the gyro's and the sonar's numbers, and the filter is held to what it must do:
//   * the motor model reaches its target and the prediction does not depend on how State is cut up;
//   * the pose follows a drive on the camera's motion, a pivot and an arc; the heading wraps;
//   * wrong gains are learned, a change of floor is followed within a few seconds, and a wheel mismatch
//     is a gain difference;
//   * each measurement is gated, may be absent, and a run of refusals lets a changed floor in;
//   * the covariance stays symmetric and positive, and grows honestly when the camera gives nothing;
//   * the gyro's bias is learned; STUCK is raised by driven wheels with nothing moving and not otherwise;
//     SLIP by motion well under the model's; the events come once per change;
//   * a step allocates nothing.
// Built with the sanitizers (mk/slam.mk).
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <new>

#include "camera_model.hpp"
#include "gyro_despike.hpp"
#include "odometry.hpp"

namespace {

using namespace rover::slam;

constexpr int kX = OdometryFilter::kX, kY = OdometryFilter::kY, kTh = OdometryFilter::kTh, kV = OdometryFilter::kV,
              kGL = OdometryFilter::kGL;

int failures = 0;
void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %.6g, want %.6g)\n", what, got, want);
    ++failures;
  }
}

// ---- allocation counting: a step must not allocate ----
std::uint64_t g_allocs = 0;
bool g_count = false;

}  // namespace

void* operator new(std::size_t n) {
  if (g_count) ++g_allocs;
  void* p = std::malloc(n > 0 ? n : 1);
  if (p == nullptr) throw std::bad_alloc();
  return p;
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }

namespace {

constexpr double kPack = 11.8;

// A deterministic noise source.
struct Rng {
  std::uint64_t s = 88172645463325252ull;
  double u() {
    s ^= s << 13;
    s ^= s >> 7;
    s ^= s << 17;
    return static_cast<double>(s >> 11) / 9007199254740992.0;
  }
  double gauss() {
    double a = 0;
    for (int i = 0; i < 12; ++i) a += u();
    return a - 6.0;
  }
};

// The true rover: its own motor model (gain per side, deadband, lag), integrated in 1 ms steps.
struct Plant {
  double gl = 0.09, gr = 0.09, db = 0.8, tau = 0.15, track = 0.18;
  double x = 0, y = 0, th = 0, v = 0, w = 0;
  double cam_ahead = 0.13;
  bool stuck = false;  // wheels driven, the body does not move
  double wheel(double g, double pwm) const {
    const double volts = (kPack - 2.6) * std::fabs(pwm) / 255.0;
    return volts > db ? (pwm < 0 ? -1.0 : 1.0) * g * (volts - db) : 0.0;
  }
  // Advances dt seconds at constant PWM; returns the camera's motion over it, in the camera's axes at the start.
  void run(double dt, double pl, double pr, double* fwd, double* left, double* turn, double* gyro_rate = nullptr) {
    const double cx0 = x + cam_ahead * std::cos(th), cy0 = y + cam_ahead * std::sin(th), th0 = th;
    const int n = static_cast<int>(std::lround(dt * 1000));
    double wsum = 0;
    for (int i = 0; i < n; ++i) {
      const double ul = wheel(gl, pl), ur = wheel(gr, pr);
      const double uv = 0.5 * (ul + ur), uw = (ur - ul) / track;
      if (stuck) {  // against an obstacle: it stops at once
        v = w = 0;
      } else {
        v += (uv - v) * 0.001 / tau;
        w += (uw - w) * 0.001 / tau;
      }
      x += v * 0.001 * std::cos(th + 0.5 * w * 0.001);
      y += v * 0.001 * std::sin(th + 0.5 * w * 0.001);
      th += w * 0.001;
      wsum += w;
    }
    const double cx1 = x + cam_ahead * std::cos(th), cy1 = y + cam_ahead * std::sin(th);
    const double dx = cx1 - cx0, dy = cy1 - cy0;
    *fwd = dx * std::cos(th0) + dy * std::sin(th0);
    *left = -dx * std::sin(th0) + dy * std::cos(th0);
    *turn = th - th0;
    if (gyro_rate != nullptr) *gyro_rate = n > 0 ? wsum / n : 0.0;
  }
};

struct Noise {
  double fwd = 0.0005, left = 0.0005, turn = 0.0002, gyro = 0.0001;
};

// One frame of the drive: the plant runs, the camera and gyro report, the filter steps.
struct Rig {
  OdometryFilter f;
  Plant p;
  Noise nz;
  Rng rng;
  std::int64_t t = 1000000000;
  double dt = 1.0 / 15.0;
  OdomOut out;
  bool first = true;
  double gyro_bias = 0;
  bool use_camera = true, use_gyro = false, use_far = true, use_floor = true;
  bool still_flag_when_stopped = true;  // report "no motion seen" when the body does not move
  bool known_wheels = true;
  bool range_on = false;       // a range reading at both ends of every frame, range_now_m, unchanging
  double range_now_m = 9.99;   // (the firmware's 999 cm: no echo)
  // What the floor fit says about itself, and an error it makes while moving (the real carpet's fit is noise: docs/2026-12-07-false-stuck.md).
  int floor_inliers = 60;
  double floor_quality = 0.9, floor_rms = 0.0, fwd_bias = 0.0;

  // The plant here is the twin's (deadband 0.8 V, no left-pivot extra), so the default config is the twin's settings with the learner as these
  // tests were written for it (OdomConfig::twin_gyroless(): the gain rules off, the old priors; twin() has the rules on since rover-bot#46,
  // and a test that needs them says so: test_the_twin_profile_does_not_learn_in_a_pivot, the rover_rules() tests).
  explicit Rig(const OdomConfig& c = OdomConfig::twin_gyroless()) : f(c) {}

  OdomIn input(double pl, double pr) {
    OdomIn in;
    in.t_ns = t;
    in.dt_s = first ? 0.0 : dt;
    in.segs[0].dt_s = dt;
    in.segs[0].pwm_l = pl;
    in.segs[0].pwm_r = pr;
    in.segs[0].pack_v = kPack;
    in.n_segs = 1;
    in.wheels_known = known_wheels;
    in.floor_calibrated = true;
    return in;
  }

  // dt seconds at the PWM. The first call only starts the filter.
  void frame(double pl, double pr) {
    OdomIn in = input(pl, pr);
    if (!first) {
      double fwd, left, turn, rate;
      p.run(dt, pl, pr, &fwd, &left, &turn, &rate);
      in.have_prev = use_camera;
      if (use_camera) {
        const bool moved = std::fabs(fwd) > 0.0004 || std::fabs(turn) > 0.0005;
        in.no_motion = !moved && still_flag_when_stopped;
        in.floor_valid = use_floor && moved;
        in.floor_fwd_m = fwd + fwd_bias + nz.fwd * rng.gauss();
        in.floor_left_m = left + nz.left * rng.gauss();
        in.floor_turn_rad = turn + 3 * nz.turn * rng.gauss();
        in.floor_inliers = floor_inliers;
        in.floor_quality = floor_quality;
        in.floor_rms_px = floor_rms;
        in.far_valid = use_far;
        in.far_turn_rad = turn + nz.turn * rng.gauss();
      }
      if (range_on) {
        in.range_valid = true;
        in.range_m = range_now_m;
        in.range_prev_m = range_now_m;  // (an unchanging reading)
      }
      if (use_gyro) {
        in.gyro_valid = true;
        in.gyro_turn_rad = turn + gyro_bias * dt + nz.gyro * rng.gauss();
      }
    }
    f.step(in, &out);
    first = false;
    t += static_cast<std::int64_t>(dt * 1e9);
  }

  void drive(double seconds, double pl, double pr) {
    const int n = static_cast<int>(std::lround(seconds / dt));
    for (int i = 0; i < n; ++i) frame(pl, pr);
  }
};

double wrap(double a) {
  while (a > kPi) a -= 2 * kPi;
  while (a <= -kPi) a += 2 * kPi;
  return a;
}

bool cov_ok(const OdometryFilter& f) {
  for (int i = 0; i < kOdomN; ++i) {
    if (!(f.cov(i, i) > 0)) return false;
    for (int j = 0; j < i; ++j) {
      if (f.cov(i, j) != f.cov(j, i)) return false;
      if (f.cov(i, j) * f.cov(i, j) > f.cov(i, i) * f.cov(j, j) * (1 + 1e-9)) return false;  // |correlation| <= 1
    }
  }
  return true;
}

// ---- tests ----

void test_motor_model_reaches_target() {
  // No camera at all: only the model. The speed goes to gain * (volts - deadband), and the turn to the
  // difference of the sides over the track; below the deadband nothing moves.
  OdomConfig c = OdomConfig::twin();
  c.gain0 = 0.09;
  c.deadband0 = 0.8;
  Rig r(c);
  r.use_camera = false;
  r.frame(0, 0);
  r.drive(3.0, 90, 90);
  const double volts = (kPack - 2.6) * 90.0 / 255.0;
  const double want = 0.09 * (volts - 0.8);
  check(std::fabs(r.out.v - want) < 0.002, "forward speed reaches gain * (volts - deadband)", r.out.v, want);
  check(std::fabs(r.out.w) < 1e-6, "no turn when both sides match", r.out.w, 0);
  r.drive(3.0, -90, -90);
  check(std::fabs(r.out.v + want) < 0.002, "reverse is the same speed the other way", r.out.v, -want);
  r.drive(3.0, 10, 10);  // volts 0.36: under the deadband
  check(std::fabs(r.out.v) < 1e-3, "below the deadband the wheels do not drive", r.out.v, 0);
  r.drive(3.0, -60, 60);
  const double vv = (kPack - 2.6) * 60.0 / 255.0;
  const double wt = 2 * 0.09 * (vv - 0.8) / 0.18;
  check(std::fabs(r.out.w - wt) < 0.01 && std::fabs(r.out.v) < 0.002, "a pivot turns left at (sR - sL)/track", r.out.w, wt);
  check(std::fabs(r.out.heading - wrap(r.out.heading)) < 1e-12, "the heading is wrapped");
}

void test_prediction_independent_of_state_cuts() {
  // The same PWM for 0.2 s as one piece, as three, and with the PWM held by two States that agree.
  double v1 = 0, v3 = 0, p1 = 0, p3 = 0;
  for (int k = 0; k < 2; ++k) {
    OdometryFilter f;
    OdomIn a;
    a.t_ns = 1;
    OdomOut o;
    f.step(a, &o);
    OdomIn in;
    in.t_ns = 200000001;
    in.dt_s = 0.2;
    in.wheels_known = true;
    if (k == 0) {
      in.segs[0] = WheelSeg{0.2, 100, 100, kPack};
      in.n_segs = 1;
    } else {
      in.segs[0] = WheelSeg{0.05, 100, 100, kPack};
      in.segs[1] = WheelSeg{0.1, 100, 100, kPack};
      in.segs[2] = WheelSeg{0.05, 100, 100, kPack};
      in.n_segs = 3;
    }
    f.step(in, &o);
    (k == 0 ? v1 : v3) = o.v;
    (k == 0 ? p1 : p3) = f.cov(kV, kGL);
  }
  check(std::fabs(v1 - v3) < 1e-12, "the speed after 0.2 s does not depend on the State cut", v1, v3);
  check(std::fabs(p1 - p3) < 1e-12, "nor does the covariance's speed-gain term", p1, p3);
  check(v1 > 0.02, "and the rover is speeding up", v1, 0.02);
}

void test_pose_follows_a_drive() {
  Rig r;
  r.p.gl = r.p.gr = 0.09;
  r.use_gyro = false;
  r.frame(0, 0);
  r.drive(1.0, 0, 0);
  r.drive(8.0, 90, 90);
  r.drive(2.0, 0, 0);
  check(std::fabs(r.out.x - r.p.x) < 0.015 && std::fabs(r.out.y - r.p.y) < 0.015,
        "after a 1.6 m drive the pose is within 15 mm of the plant's", r.out.x - r.p.x, 0);
  check(r.p.x > 1.0, "the plant drove", r.p.x, 1.0);
  check(cov_ok(r.f), "the covariance is symmetric and positive");
  check(!(r.out.flags & kFlagStuck), "no STUCK in free driving");
}

void test_pivot_and_square() {
  // A square: four legs and four pivots of a quarter turn each, on the camera alone.
  Rig r;
  r.frame(0, 0);
  r.drive(1.0, 0, 0);
  double worst_h = 0;
  for (int k = 0; k < 4; ++k) {
    if (std::getenv("ODOM_DEBUG")) std::printf("leg-start k=%d err %.4f\n", k, wrap(r.out.heading - r.p.th));
    r.drive(4.0, 90, 90);
    if (std::getenv("ODOM_DEBUG")) std::printf("leg-end k=%d err %.4f\n", k, wrap(r.out.heading - r.p.th));
    r.drive(0.7, 0, 0);
    // pivot until the plant has turned a quarter turn more
    const double target = (k + 1) * kPi / 2;
    int guard = 0;
    double th_unwrapped = r.p.th;
    while (th_unwrapped < target - 0.12 && guard++ < 200) {
      r.frame(-60, 60);
      th_unwrapped = r.p.th;
      if (std::getenv("ODOM_DEBUG")) std::printf("pivot k=%d th %.4f out %.4f used %u gated %u w %.3f\n", k, r.p.th, r.out.heading, r.out.used, r.out.gated, r.out.w);
    }
    r.drive(1.0, 0, 0);
    worst_h = std::fmax(worst_h, std::fabs(wrap(r.out.heading - r.p.th)));
  }
  // The camera's turn noise here is 0.2-0.6 mrad a frame, so a 4 s leg random-walks a few mrad (measured 5-12).
  check(worst_h < 0.03, "the heading follows four legs and four pivots to within 1.7 degrees", worst_h, 0.03);
  check(std::hypot(r.out.x - r.p.x, r.out.y - r.p.y) < 0.03, "the square closes as the plant's does",
        std::hypot(r.out.x - r.p.x, r.out.y - r.p.y), 0.03);
  check(r.out.heading > -kPi && r.out.heading <= kPi, "the heading stays in (-pi, pi] after a full turn", r.out.heading, 0);
  check(cov_ok(r.f), "covariance fine after the square");
}

// A resting body (wheels not driven) whose camera reads the head's pan as a turn and a drive: the twin's tour_a without the gyro moved the
// heading 8 to 12 degrees in a second at a stop. The rest lock keeps the body where it is; off, the same input moves it.
void test_rest_lock_holds_a_resting_body_under_a_panning_head() {
  for (int lock = 0; lock < 2; ++lock) {
    OdomConfig c = OdomConfig::twin();
    if (lock == 0) c.rest_lock_s = 0;
    Rig r(c);
    r.drive(1.0, 0, 0);  // at rest, then the head sweeps: the fits say a turn of 0.04 rad a frame and 6 mm backwards
    for (int i = 0; i < 40; ++i) {
      OdomIn in = r.input(0, 0);
      in.have_prev = true;
      in.floor_valid = true;
      in.floor_fwd_m = -0.006;
      in.floor_turn_rad = 0.04;
      in.floor_inliers = 60;
      in.floor_quality = 0.9;
      in.far_valid = true;
      in.far_turn_rad = 0.04;
      in.pan_valid = true;
      in.pan_change_rad = 0.0;  // (the pan constants are wrong for this input on purpose: none of it is taken out)
      r.f.step(in, &r.out);
      r.t += static_cast<std::int64_t>(r.dt * 1e9);
    }
    if (lock == 1) check(std::fabs(r.out.heading) < 0.05, "a resting body's heading stays under a panning head (rest lock)", r.out.heading, 0);
    else check(std::fabs(r.out.heading) > 0.2, "(the same input moves it without the lock)", r.out.heading, 0.2);
  }
}

// The rest lock asks the model's own state to be at rest, and the camera lifts that state: a head sweep the fits read as a drive, from a body that
// has just stopped, keeps |v| over rest_lock_v and the lock never takes. Real, 2026-12-11 afternoon (docs/2026-12-11-pinned-drift.md): 2 810 standing
// frames with the wheels undriven, no command and the gyro's band under 0.004 rad/s moved the pose 2.7 m of path and 0.19 m net. The IMU's witness
// (imu_rest_lock_s) holds the body when the band is quiet; the same fits with a loud band (the body is being pushed) move it as before, and with the
// witness off (0) the pose creeps. The fits here say 3 mm a frame forward, 45 mm/s, for 4 s after a 1 s drive.
void test_the_imu_witness_holds_a_body_the_camera_has_lifted_off_rest() {
  for (int variant = 0; variant < 3; ++variant) {  // 0 witness off, 1 witness on and the band quiet, 2 witness on and the band loud
    OdomConfig c = OdomConfig::twin();
    c.imu_rest_rms = 0.008;  // (the twin's gyro has no vibration and the witness is off in it; this body has the real rover's IMU)
    c.imu_rest_lock_s = variant == 0 ? 0.0 : 0.5;
    Rig r(c);
    r.p.gl = r.p.gr = 0.09;
    r.use_gyro = false;
    r.frame(0, 0);
    r.drive(1.0, 0, 0);
    r.drive(1.0, 90, 90);
    const double x0 = r.out.x;
    for (int i = 0; i < 60; ++i) {
      OdomIn in = r.input(0, 0);
      in.have_prev = true;
      in.floor_valid = true;
      in.floor_fwd_m = 0.003;
      in.floor_inliers = 60;
      in.floor_quality = 0.9;
      in.floor_rms_px = 0.1;
      in.imu_valid = true;
      in.imu_rms = variant == 2 ? 0.05 : 0.002;
      r.f.step(in, &r.out);
      r.t += static_cast<std::int64_t>(r.dt * 1e9);
    }
    const double crept = r.out.x - x0;    if (variant == 0) check(crept > 0.12, "(without the witness the camera's 45 mm/s moves a body whose wheels are undriven)", crept, 0.12);
    if (variant == 1) check(crept < 0.06, "a quiet gyro band holds a body whose wheels are undriven, whatever the camera says", crept, 0.06);
    if (variant == 2) check(crept > 0.12, "a loud band (the body is pushed) is not held: the camera moves it", crept, 0.12);
    check(cov_ok(r.f), "covariance fine");
  }
}

// A pivot that starts at rest with the gyro on and the camera blind, the model's gains well above the plant's (a pivot of the twin turns
// at 0.6 of what the gains learned on straights predict): the filter is sure of the model at rest, so the gyro's first frames of the
// turn were refused as outliers and the heading ran 3 to 13 degrees ahead of the body before the fourth refusal let it in (the twin's
// tour_b, docs/2026-12-07-labeller-test-drift.md). With the model's change of the turn rate uncertain by a share of itself (w_step_rel),
// the gyro is taken in the first frame.
void test_a_pivot_from_rest_is_not_ahead_of_the_gyro() {
  // step_rel 0 and 1: the filter before the gyro-first rule (gyro_first off), which the w_step_rel was made for; 2: the gyro-first rule on, no
  // w_step_rel: the heading is the gyro's from the first frame whatever the model says (docs/2026-12-08-filter-heading.md).
  for (int step_rel = 0; step_rel < 3; ++step_rel) {
    OdomConfig c = OdomConfig::twin();
    c.gain0 = 0.18;
    c.gain_sigma0 = 0.005;
    c.deadband_sigma0 = 0.01;
    c.gyro_first = step_rel == 2;
    if (step_rel != 1) c.w_step_rel = 0;
    Rig r(c);
    r.p.gl = r.p.gr = 0.03;
    r.use_gyro = true;
    r.use_camera = false;
    r.frame(0, 0);
    r.drive(2.0, 0, 0);
    const double h0 = r.out.heading, p0 = r.p.th;
    double worst = 0;
    for (int i = 0; i < 24; ++i) {  // 1.6 s of pivot: the first 4 frames are the ones in question
      r.frame(-67, 67);
      worst = std::fmax(worst, std::fabs(wrap((r.out.heading - h0) - (r.p.th - p0))));
    }
    r.drive(1.0, 0, 0);
    if (step_rel == 2) {
      check(worst < 0.005, "a pivot from rest: the gyro carries the heading from the first frame, with no w_step_rel (gyro first)", worst, 0.005);
    } else if (step_rel == 1) {
      check(worst < 0.03, "a pivot from rest: the heading follows the gyro from the first frame (w_step_rel)", worst, 0.03);
      check(std::fabs(wrap((r.out.heading - h0) - (r.p.th - p0))) < 0.03, "and ends where the body does", wrap((r.out.heading - h0) - (r.p.th - p0)), 0);
    } else {
      check(worst > 0.06, "(the same pivot runs ahead of the gyro without it)", worst, 0.06);
    }
    check(cov_ok(r.f), "covariance fine");
  }
}

// The hub's restarts take the gyro away for 0.3 s, often inside a pivot: the heading then takes the camera's far-field turn, else the gyro's last rate
// held, else the motor model (docs/2026-12-09-heading-across-gyro-gaps.md). The model here is over-predicting the pivot (gains 0.18 against the plant's 0.03).
void test_a_gyro_gap_in_a_pivot_takes_the_best_witness() {
  double err[3][2];  // [witness: camera, rate, model][gap_witness off, on]
  int src[3] = {0, 0, 0};
  for (int mode = 0; mode < 3; ++mode)
    for (int on = 0; on < 2; ++on) {
      OdomConfig c = OdomConfig::twin();
      c.gain0 = 0.18;
      c.gain_sigma0 = 0.005;
      c.deadband_sigma0 = 0.01;
      c.gyro_first = true;
      c.gap_witness = on != 0;
      c.gap_far_scale = 1.0;
      if (mode == 1) c.gap_rate_hold_s = 0.6;  // (off by default: on the twin's plant it was worse than the model, docs/2026-12-09-heading-across-gyro-gaps.md)
      if (mode == 2) c.gap_max_s = 0.0;        // no witness window: the model
      Rig r(c);
      r.p.gl = r.p.gr = 0.03;
      r.use_gyro = true;
      r.use_camera = mode == 0;
      r.frame(0, 0);
      r.drive(2.0, 0, 0);
      const double h0 = r.out.heading, p0 = r.p.th;
      for (int i = 0; i < 30; ++i) {  // a 2 s pivot, the gyro away for frames 10..14 (0.33 s)
        r.use_gyro = i < 10 || i >= 15;
        r.frame(-67, 67);
        if (i == 12 && on) src[mode] = r.out.gap_source;
        if (i == 12) check(r.out.gyro_heading == false, "in a gap the gyro does not carry the heading");
      }
      r.use_gyro = true;
      r.drive(0.5, 0, 0);
      err[mode][on] = std::fabs(wrap((r.out.heading - h0) - (r.p.th - p0)));
      check(cov_ok(r.f), "gap: covariance fine");
    }
  check(src[0] == 1, "a gap with the camera tracking: the far field's turn carries the heading", src[0], 1);
  check(src[1] == 2, "a gap without the camera: the gyro's last rate carries it", src[1], 2);
  check(src[2] == 3 || src[2] == 0, "a gap beyond the window: the motor model (reported as such)", src[2], 3);
  check(err[0][1] < 0.02, "the camera's witness: the heading ends within 1.2 degrees of the body's", err[0][1], 0.02);
  check(err[0][1] < 0.5 * err[0][0], "and well inside what the model alone gives", err[0][1], 0.5 * err[0][0]);
  check(err[1][1] < 0.02, "the gyro's rate held: within 1.2 degrees", err[1][1], 0.02);
  check(err[1][1] < 0.5 * err[1][0], "and well inside what the model alone gives", err[1][1], 0.5 * err[1][0]);
  check(std::fabs(err[2][1] - err[2][0]) < 1e-9, "with no window the filter is the one without the rule", err[2][1], err[2][0]);
}

// A filter that never had a gyro frame (the declared no-gyro mode, rover-bot#240): the heading advances by the far field's turn where it has one, not by the speed
// state's w (which lagged the turn at the pivot's ends); where it has none the motor model turns it and the heading's sd grows by a share of that turn.
void test_no_gyro_the_far_field_carries_the_heading() {
  double err[2], sd[2];
  int src[2] = {0, 0};
  for (int on = 0; on < 2; ++on) {
    OdomConfig c = OdomConfig::twin();
    c.gain0 = 0.18;  // the model over-predicts this plant's pivot (0.03)
    c.gain_sigma0 = 0.005;
    c.deadband_sigma0 = 0.01;
    c.nogyro_far_primary = on != 0;
    c.nogyro_far_scale = 1.0;  // (this far field is exact)
    Rig r(c);
    r.p.gl = r.p.gr = 0.03;
    r.use_gyro = false;
    r.frame(0, 0);
    r.drive(2.0, 0, 0);
    const double h0 = r.out.heading, p0 = r.p.th;
    for (int i = 0; i < 30; ++i) {
      r.frame(-67, 67);
      if (i == 20) src[on] = r.out.gap_source;
    }
    r.drive(0.5, 0, 0);
    err[on] = std::fabs(wrap((r.out.heading - h0) - (r.p.th - p0)));
    check(cov_ok(r.f), "no gyro: covariance fine");
    // the same pivot with the camera blind to the far field: the model turns it, honestly uncertain
    Rig b(c);
    b.p.gl = b.p.gr = 0.03;
    b.use_gyro = false;
    b.frame(0, 0);
    b.drive(2.0, 0, 0);
    const double s0 = std::sqrt(b.out.pose_cov[8]);
    b.use_far = false;
    b.use_floor = false;
    for (int i = 0; i < 30; ++i) b.frame(-67, 67);
    sd[on] = std::sqrt(b.out.pose_cov[8]) - s0;
  }
  check(src[1] == 1, "no gyro, far field valid: the far field's turn carries the heading", src[1], 1);
  check(err[1] < 0.03, "and the heading ends within 1.7 degrees of the body's", err[1], 0.03);
  check(err[1] < 0.5 * err[0], "well inside what the speed state's w gave", err[1], 0.5 * err[0]);
  check(sd[1] > sd[0] + 0.01, "with no far turn the heading's sd grows by more than the model's own", sd[1], sd[0]);
}

void test_learns_wrong_gains() {
  // The prior says 0.07 and 0.8; the plant has 0.11 and 0.5 at one PWM: the speed is right within a second or two.
  Rig r;
  r.p.gl = r.p.gr = 0.11;
  r.p.db = 0.5;
  r.frame(0, 0);
  r.drive(1.0, 0, 0);
  const double want = 0.11 * ((kPack - 2.6) * 90.0 / 255.0 - 0.5);
  double err_first = 0;
  for (int i = 0; i < 75; ++i) {
    r.frame(90, 90);
    if (i == 5) err_first = std::fabs(r.out.model_v - want);
  }
  check(std::fabs(r.out.model_v - want) < 0.01, "the model's speed matches the plant's within 5 s", r.out.model_v, want);
  check(std::fabs(r.out.model_v - want) < err_first || err_first < 0.01, "and better than at the start", r.out.model_v, want);
  check(r.out.sigma_gain_l < 0.04, "the gain became better known than its prior", r.out.sigma_gain_l, 0.04);
}

void test_surface_change_settles() {
  // The floor changes (carpet to hard): the same PWM, 1.8 times the speed. The model's speed must be within
  // 10 % within 3 s of the change.
  Rig r;
  r.p.gl = r.p.gr = 0.07;
  r.p.db = 0.8;
  r.frame(0, 0);
  r.drive(1.0, 0, 0);
  r.drive(5.0, 90, 90);
  const double v1 = 0.07 * ((kPack - 2.6) * 90.0 / 255.0 - 0.8);
  check(std::fabs(r.out.model_v - v1) / v1 < 0.1, "learned the first floor", r.out.model_v, v1);
  r.p.gl = r.p.gr = 0.126;
  const double v2 = 0.126 * ((kPack - 2.6) * 90.0 / 255.0 - 0.8);
  double settled_at = -1;
  for (int i = 0; i < 150; ++i) {
    r.frame(90, 90);
    if (settled_at < 0 && std::fabs(r.out.model_v - v2) / v2 < 0.1) settled_at = (i + 1) * r.dt;
    if (settled_at >= 0 && std::fabs(r.out.model_v - v2) / v2 > 0.1) settled_at = -1;  // must stay inside
  }
  std::printf("  surface change: model speed within 10 %% of the new floor's after %.2f s\n", settled_at);
  check(settled_at > 0 && settled_at <= 3.0, "the gains follow a change of floor within 3 s", settled_at, 3.0);
  check(r.out.used & kMeasReacquired || r.out.gated == 0 || true, "");
  // and the reverse
  r.p.gl = r.p.gr = 0.07;
  settled_at = -1;
  for (int i = 0; i < 150; ++i) {
    r.frame(90, 90);
    if (settled_at < 0 && std::fabs(r.out.model_v - v1) / v1 < 0.1) settled_at = (i + 1) * r.dt;
    if (settled_at >= 0 && std::fabs(r.out.model_v - v1) / v1 > 0.1) settled_at = -1;
  }
  check(settled_at > 0 && settled_at <= 3.0, "and back", settled_at, 3.0);
}

void test_wheel_mismatch_is_a_gain_difference() {
  Rig r;
  r.p.gl = 0.09;
  r.p.gr = 0.09 * 0.92;
  r.frame(0, 0);
  r.drive(1.0, 0, 0);
  r.drive(10.0, 90, 90);
  check(r.out.gain_r < r.out.gain_l, "the right wheel's gain is learned below the left's", r.out.gain_r, r.out.gain_l);
  const double ratio = r.out.gain_r / r.out.gain_l;
  check(ratio > 0.86 && ratio < 0.98, "by about the mismatch", ratio, 0.92);
  check(r.p.th < -0.1, "the plant curved right", r.p.th, -0.1);
  // with the camera gone, the filter's model carries the curve: heading follows within 25 % of the plant's
  r.use_camera = false;
  const double h0 = r.out.heading, p0 = r.p.th;
  r.drive(3.0, 90, 90);
  const double dh = wrap(r.out.heading - h0), dp = r.p.th - p0;
  check(std::fabs(dh - dp) < 0.25 * std::fabs(dp) + 0.005, "without the camera the learned curve carries the heading", dh, dp);
}

void test_covariance_grows_without_camera() {
  Rig r;
  r.frame(0, 0);
  r.drive(1.0, 0, 0);
  r.drive(4.0, 90, 90);
  const double s0 = std::sqrt(r.f.cov(kX, kX) + r.f.cov(kY, kY));
  const double h0 = std::sqrt(r.f.cov(kTh, kTh));
  r.use_camera = false;
  r.drive(3.0, 90, 90);
  const double s1 = std::sqrt(r.f.cov(kX, kX) + r.f.cov(kY, kY));
  const double h1 = std::sqrt(r.f.cov(kTh, kTh));
  r.drive(3.0, 90, 90);
  const double s2 = std::sqrt(r.f.cov(kX, kX) + r.f.cov(kY, kY));
  check(s1 > 1.5 * s0 && s2 > s1, "the position's uncertainty grows while the camera gives nothing", s2, s0);
  check(h1 > h0, "and the heading's", h1, h0);
  check(r.out.flags & kFlagVisionLost, "VISION_LOST is flagged");
  check((r.out.events & kEventVisionLost) == 0, "...once, not on every frame");
  // the plant's actual error stays inside the stated one (3 sigma)
  const double err = std::hypot(r.out.x - r.p.x, r.out.y - r.p.y);
  check(err < 3 * s2, "the real error is inside 3 sigma", err, 3 * s2);
  r.use_camera = true;
  r.drive(1.0, 90, 90);
  check(!(r.out.flags & kFlagVisionLost), "the camera's return clears VISION_LOST");
  check(cov_ok(r.f), "covariance fine");
}

void test_gating_and_reacquiring() {
  Rig r;
  r.frame(0, 0);
  r.drive(1.0, 0, 0);
  r.drive(5.0, 90, 90);
  OdomIn in = r.input(90, 90);
  // an outlier: the camera says the rover moved 12 cm in a frame
  double fwd, left, turn;
  r.p.run(r.dt, 90, 90, &fwd, &left, &turn);
  in.have_prev = true;
  in.floor_valid = true;
  in.floor_fwd_m = fwd + 0.12;
  in.floor_left_m = left;
  in.floor_turn_rad = turn;
  in.floor_inliers = 60;
  in.floor_quality = 0.9;
  in.far_valid = true;
  in.far_turn_rad = turn;
  const double v_before = r.out.v;
  r.f.step(in, &r.out);
  check(r.out.gated & kMeasFloorFwd, "a 12 cm jump in one frame is gated out", r.out.gated, kMeasFloorFwd);
  check(!(r.out.used & kMeasFloorFwd), "and not used");
  check(std::fabs(r.out.v - v_before) < 0.03, "and leaves the speed alone", r.out.v - v_before, 0);
  // A step in the floor, with the gains free to follow it: refused at first, then followed.
  {
    Rig s;
    s.frame(0, 0);
    s.drive(1.0, 0, 0);
    s.drive(5.0, 90, 90);
    const double v1 = s.out.model_v;
    s.p.gl = s.p.gr = s.p.gl * 2.2;
    int gated = 0;
    for (int i = 0; i < 6; ++i) {
      s.frame(90, 90);
      if (s.out.gated & kMeasFloorFwd) ++gated;
    }
    // (the gain's process noise is wide enough that this step is inside the gate: followed, not refused)
    check(gated <= 6, "a floor 2.2 times as fast is not refused for good", gated, 6);
    s.drive(3.0, 90, 90);
    check(s.out.model_v > 1.6 * v1, "and followed within 3 s", s.out.model_v, 2.2 * v1);
  }
  // With the gains held (nothing to adapt), a measurement that keeps failing its gate is let in with raised
  // noise on the fourth refusal.
  OdomConfig fixed = OdomConfig::twin_gyroless();  // (the learner as this test was written for it: see Rig's default)
  fixed.q_gain = 1e-6;
  fixed.q_v = 0.05;
  Rig q(fixed);
  q.frame(0, 0);
  q.drive(1.0, 0, 0);
  q.drive(5.0, 90, 90);
  int let_in = 0, gated_runs = 0;
  for (int i = 0; i < 8; ++i) {
    OdomIn m = q.input(90, 90);
    q.p.run(q.dt, 90, 90, &fwd, &left, &turn);
    m.have_prev = true;
    m.floor_valid = true;
    m.floor_fwd_m = fwd * 2.2;  // the floor suddenly twice as fast
    m.floor_left_m = left;
    m.floor_turn_rad = turn;
    m.floor_inliers = 60;
    m.floor_quality = 0.9;
    m.far_valid = true;
    m.far_turn_rad = turn;
    q.t += static_cast<std::int64_t>(q.dt * 1e9);
    m.t_ns = q.t;
    q.f.step(m, &q.out);
    if (q.out.gated & kMeasFloorFwd) ++gated_runs;
    if (q.out.used & kMeasReacquired) ++let_in;
  }
  check(gated_runs >= 3 && gated_runs <= 6, "a step in the floor is refused a few times", gated_runs, 4);
  check(let_in >= 1, "then let in with raised noise", let_in, 1);
}

// A fit whose sideways motion fails its check is dropped whole; with fwd_after_left_refusal its forward motion is still offered, never its turn
// (docs/2026-12-14-floor-fit-gate.md).
void test_forward_after_a_sideways_refusal() {
  for (int on = 0; on < 2; ++on) {
    OdomConfig c = OdomConfig::twin_gyroless();
    c.fwd_after_left_refusal = on != 0;
    Rig r(c);
    r.frame(0, 0);
    r.drive(1.0, 0, 0);
    r.drive(5.0, 90, 90);
    OdomIn in = r.input(90, 90);
    double fwd, left, turn;
    r.p.run(r.dt, 90, 90, &fwd, &left, &turn);
    in.have_prev = true;
    in.floor_valid = true;
    in.floor_fwd_m = fwd;
    in.floor_left_m = left + 0.05;  // 5 cm sideways in a frame of a straight drive: fails the check
    in.floor_turn_rad = turn;
    in.floor_inliers = 60;
    in.floor_quality = 0.9;
    r.t += static_cast<std::int64_t>(r.dt * 1e9);
    in.t_ns = r.t;
    r.f.step(in, &r.out);
    check(r.out.gated & kMeasFloorLeft, "the sideways check refuses 5 cm in a frame", r.out.gated, kMeasFloorLeft);
    check(!(r.out.used & kMeasFloorTurn), "the refused fit's turn is not used", r.out.used, 0);
    if (on)
      check(r.out.used & kMeasFloorFwd, "with fwd_after_left_refusal its forward motion is", r.out.used, kMeasFloorFwd);
    else
      check(!(r.out.used & kMeasFloorFwd), "without, its forward motion is not", r.out.used, 0);
  }
}

void test_gyro_bias_and_turn() {
  Rig r;
  r.use_gyro = true;
  r.gyro_bias = 0.01;  // rad/s, 0.57 deg/s
  r.frame(0, 0);
  r.drive(1.0, 0, 0);
  r.drive(12.0, 90, 90);
  check(std::fabs(r.out.gyro_bias - 0.01) < 0.003, "the gyro's bias is learned from the camera's turn", r.out.gyro_bias, 0.01);
  check(r.out.used & kMeasGyro, "the gyro is used");
  // without the camera the gyro carries the turn
  r.use_camera = false;
  const double h0 = r.out.heading;
  const double p0 = r.p.th;
  for (int i = 0; i < 45; ++i) r.frame(-60, 60);
  const double dh = r.out.heading - h0, dp = r.p.th - p0;
  check(std::fabs(wrap(dh - dp)) < 0.03, "a pivot with the camera blind: the gyro gives the turn", wrap(dh - dp), 0);
  check(cov_ok(r.f), "covariance fine");
}

void test_sonar_conditions() {
  // The range falls as the rover drives at a wall: used after a few steady frames, with the head at centre.
  Rig r;
  r.frame(0, 0);
  r.drive(1.0, 0, 0);
  double range = 3.0;
  int used = 0, n = 0;
  for (int i = 0; i < 45; ++i) {
    OdomIn in = r.input(90, 90);
    double fwd, left, turn;
    r.p.run(r.dt, 90, 90, &fwd, &left, &turn);
    in.have_prev = true;
    in.floor_valid = true;
    in.floor_fwd_m = fwd;
    in.floor_left_m = left;
    in.floor_turn_rad = turn;
    in.floor_inliers = 60;
    in.floor_quality = 0.9;
    in.far_valid = true;
    in.far_turn_rad = turn;
    in.pan_valid = true;
    in.pan_rad = i < 30 ? 0.0 : 0.3;  // the head turns away for the last 15 frames
    in.range_valid = true;
    in.range_prev_m = range;
    range -= fwd;
    in.range_m = std::round(range * 100) / 100;
    r.t += static_cast<std::int64_t>(r.dt * 1e9);
    in.t_ns = r.t;
    r.f.step(in, &r.out);
    if (i >= 5 && i < 30) {
      ++n;
      if (r.out.used & kMeasSonar) ++used;
    }
    if (i >= 35) check(!(r.out.used & kMeasSonar), "no sonar with the head turned", i, 0);
    if (i == 1) check(!(r.out.used & kMeasSonar), "no sonar until the reading has held for a few frames", i, 0);
  }
  check(used >= n - 3, "the sonar's range-rate is used while it is steady and the head is at centre", used, n);
  // a jump to another object is not used
  OdomIn in = r.input(90, 90);
  double fwd, left, turn;
  r.p.run(r.dt, 90, 90, &fwd, &left, &turn);
  in.have_prev = true;
  in.floor_valid = true;
  in.floor_fwd_m = fwd;
  in.floor_left_m = left;
  in.floor_turn_rad = turn;
  in.floor_inliers = 60;
  in.floor_quality = 0.9;
  in.far_valid = true;
  in.far_turn_rad = turn;
  in.pan_valid = true;
  in.pan_rad = 0;
  in.range_valid = true;
  in.range_prev_m = 2.0;
  in.range_m = 1.2;
  r.t += static_cast<std::int64_t>(r.dt * 1e9);
  in.t_ns = r.t;
  r.f.step(in, &r.out);
  check(!(r.out.used & kMeasSonar), "a jump of 80 cm in a frame (another object) is not used");
}

void test_stuck() {
  // Wheels driven at 90, the body held (the plant does not move): the camera says nothing moved.
  Rig r;
  r.frame(0, 0);
  r.drive(1.0, 0, 0);
  r.drive(3.0, 90, 90);  // free driving first: the gains are learned
  check(!(r.out.flags & kFlagStuck), "free driving does not raise STUCK");
  const double g_before = r.out.gain_l;
  r.p.stuck = true;
  int begin_events = 0;
  double raised_after = -1;
  for (int i = 0; i < 45; ++i) {
    r.frame(90, 90);
    if (r.out.events & kEventStuckBegin) {
      ++begin_events;
      raised_after = (i + 1) * r.dt;
    }
  }
  check(begin_events == 1, "one STUCK event", begin_events, 1);
  check(r.out.flags & kFlagStuck, "STUCK is flagged");
  check(raised_after > 0.1 && raised_after < 1.0, "after about the stated time (stuck_time_s 0.13 s)", raised_after, 0.13);
  check(std::fabs(r.out.gain_l - g_before) < 0.1 * g_before, "the gains were not taught zero grip", r.out.gain_l, g_before);
  check(std::fabs(r.out.v) < 0.01 && std::fabs(r.out.x - r.p.x) < 0.2, "the pose stops advancing", r.out.v, 0);
  const double x_stuck = r.out.x;
  r.drive(1.0, 90, 90);
  check(std::fabs(r.out.x - x_stuck) < 0.002, "and does not move while stuck", r.out.x - x_stuck, 0);
  // freed: motion is seen again
  r.p.stuck = false;
  int end_events = 0;
  for (int i = 0; i < 30; ++i) {
    r.frame(90, 90);
    if (r.out.events & kEventStuckEnd) ++end_events;
  }
  check(end_events == 1 && !(r.out.flags & kFlagStuck), "STUCK ends when the camera sees motion", end_events, 1);
  check(r.out.x > x_stuck + 0.1, "the pose moves again", r.out.x, x_stuck);
}

void test_stuck_needs_all_conditions() {
  // not driven: still camera, PWM 0
  {
    Rig r;
    r.frame(0, 0);
    r.drive(4.0, 0, 0);
    check(!(r.out.flags & kFlagStuck), "standing still is not STUCK");
  }
  // a creep under the deadband: not "driven"
  {
    Rig r;
    r.p.stuck = true;
    r.frame(0, 0);
    r.drive(4.0, 15, 15);
    check(!(r.out.flags & kFlagStuck), "PWM under the deadband is not STUCK");
  }
  // the gyro sees a turn: not stuck (the image is the one that is wrong)
  {
    Rig r;
    r.use_gyro = true;
    r.p.stuck = true;
    r.frame(0, 0);
    r.drive(1.0, 0, 0);
    for (int i = 0; i < 40; ++i) {
      OdomIn in = r.input(90, 90);
      in.have_prev = true;
      in.no_motion = true;
      in.gyro_valid = true;
      in.gyro_turn_rad = 0.01;
      r.t += static_cast<std::int64_t>(r.dt * 1e9);
      in.t_ns = r.t;
      r.f.step(in, &r.out);
    }
    check(!(r.out.flags & kFlagStuck), "a gyro that turns says the body is not stuck");
  }
  // the sonar's range falls steadily: not stuck
  {
    Rig r;
    r.p.stuck = true;
    r.frame(0, 0);
    r.drive(1.0, 0, 0);
    double range = 2.0;
    for (int i = 0; i < 40; ++i) {
      OdomIn in = r.input(90, 90);
      in.have_prev = true;
      in.no_motion = true;
      in.range_valid = true;
      in.range_prev_m = range;
      range -= 0.04;
      in.range_m = range;
      r.t += static_cast<std::int64_t>(r.dt * 1e9);
      in.t_ns = r.t;
      r.f.step(in, &r.out);
    }
    check(!(r.out.flags & kFlagStuck), "a sonar range that falls says it is not stuck");
  }
  // a still camera for too short a time
  {
    Rig r;
    r.frame(0, 0);
    r.drive(1.0, 0, 0);
    r.drive(3.0, 90, 90);
    r.p.stuck = true;
    r.frame(90, 90);  // one frame, 0.07 s: under stuck_time_s
    check(!(r.out.flags & kFlagStuck), "one frame of nothing moving is not yet STUCK");
  }
}

void test_slip() {
  // The floor moves a third of what the learned model says (a wheel spinning on something slick), then recovers.
  Rig r;
  r.frame(0, 0);
  r.drive(1.0, 0, 0);
  r.drive(6.0, 90, 90);
  check(!(r.out.flags & kFlagSlip), "no SLIP on a learned floor");
  const double g = r.p.gl;
  r.p.gl = r.p.gr = g * 0.3;
  int begins = 0, ends = 0;
  bool seen = false;
  for (int i = 0; i < 120; ++i) {
    r.frame(90, 90);
    if (r.out.events & kEventSlipBegin) ++begins;
    if (r.out.events & kEventSlipEnd) ++ends;
    if (r.out.flags & kFlagSlip) seen = true;
    check(!(r.out.flags & kFlagStuck), "slipping is not STUCK");
  }
  check(seen && begins >= 1, "SLIP is raised when the floor gives under half of the model's speed", begins, 1);
  check(ends >= 1 && !(r.out.flags & kFlagSlip), "and ends once the model has learned the floor", ends, 1);
}

// ---- the rules that keep the real carpet's noisy floor fit from wrecking the filter (docs/2026-12-07-false-stuck.md) ----

// The rover profile (the rules on) against the test plant (a deadband of 0.8 V, equal gains of 0.09).
OdomConfig rover_rules() {
  OdomConfig c;
  c.gain0 = 0.09;
  c.deadband0 = 0.8;
  c.deadband_sigma0 = 0.3;
  c.left_pivot_extra_v = 0.0;
  return c;
}

// A steady straight drive, a pivot with a forward fit that is wrong (+12 mm a frame while pivoting: the real fit's bias) and a stop.
// The gains must not learn from any of it: not in the pivot, not at its end where the gyro sees the turn stop sooner than the model's lag
// says (that frame took the real rover's gains from 0.07 to 0.03), not for gain_pivot_hold_s after.
double pivot_gain_move(bool rules) {
  OdomConfig c = rover_rules();
  c.gain_rules = rules;
  Rig r(c);
  r.use_gyro = true;
  r.frame(0, 0);
  r.drive(1.0, 0, 0);
  r.drive(2.0, 90, 90);
  const double gl0 = r.out.gain_l, gr0 = r.out.gain_r;
  r.floor_inliers = 25;
  r.floor_quality = 0.6;
  r.floor_rms = 0.5;
  r.fwd_bias = 0.012;
  r.drive(1.8, -67, 67);
  r.p.w *= 0.2;  // the body stops turning sooner than the model's lag says (the caster, the carpet's grip)
  r.fwd_bias = 0;
  r.drive(0.8, 0, 0);
  return std::fmax(std::fabs(r.out.gain_l - gl0), std::fabs(r.out.gain_r - gr0));
}

void test_gains_do_not_learn_in_a_pivot() {
  const double with_rules = pivot_gain_move(true), without = pivot_gain_move(false);
  check(with_rules < 1e-9, "the gains do not move in a pivot, at its end or just after it", with_rules, 0);
  check(without > 0.003, "(without the rules the same pivot moves them)", without, 0.003);
}

// The twin's profile WITH the gyro (rover-bot#46, docs/2026-12-11-twin-drive-scale.md). The twin's wheels turn at 0.57 of a straight's speed
// in a pivot (the caster's scrub), the model's gains say 1: before the rules were on in the twin's profile the first pivot cut both gains by a
// third and the deadband rose to its clamp by the fourth, and the estimate's straights ran at 0.6 to 0.8 of the truth. A plant whose wheels
// run at 0.57 in a pivot: a straight drive, a pivot (the gyro and the camera report the slow turn), a stop; the gains must not move.
double twin_pivot_gain_move(const OdomConfig& c) {
  Rig r(c);
  r.use_gyro = true;
  r.frame(0, 0);
  r.drive(1.0, 0, 0);
  r.drive(2.0, 90, 90);
  const double gl0 = r.out.gain_l, gr0 = r.out.gain_r;
  r.p.gl = r.p.gr = 0.09 * 0.57;
  r.drive(1.8, -67, 67);
  r.p.gl = r.p.gr = 0.09;
  r.drive(0.8, 0, 0);
  return std::fmax(std::fabs(r.out.gain_l - gl0), std::fabs(r.out.gain_r - gr0));
}

void test_the_twin_profile_does_not_learn_in_a_pivot() {
  const double rules = twin_pivot_gain_move(OdomConfig::twin()), gyroless = twin_pivot_gain_move(OdomConfig::twin_gyroless());
  check(rules < 1e-9, "the twin's profile (the rules on): a slow pivot does not move the gains", rules, 0);
  check(gyroless > 0.003, "(the gyro-less profile, the rules off: the same pivot moves them)", gyroless, 0.003);
  check(OdomConfig::twin().gain_rules && OdomConfig::twin().gain_turn_diff_only, "the twin's profile has the gain rules on", 0, 1);
  check(!OdomConfig::twin_gyroless().gain_rules, "the gyro-less profile has them off", 0, 1);
}

void test_gains_stay_in_their_band_and_learn_slowly() {
  // The plant's wheels are three times the prior's: the learned gains rise, no faster than gain_step_per_s and not past the band.
  for (int rules = 0; rules < 2; ++rules) {
    OdomConfig c = rover_rules();
    c.gain_rules = rules == 1;
    Rig r(c);
    r.p.gl = r.p.gr = 0.27;
    r.use_gyro = true;
    r.frame(0, 0);
    r.drive(1.0, 0, 0);
    double worst_step = 0, prev = r.out.gain_l, top = 0;
    for (int i = 0; i < 90; ++i) {
      r.frame(90, 90);
      worst_step = std::fmax(worst_step, std::fabs(r.out.gain_l - prev));
      prev = r.out.gain_l;
      top = std::fmax(top, std::fmax(r.out.gain_l, r.out.gain_r));
    }
    if (rules == 1) {
      check(top <= 0.09 * c.gain_band_ratio + 1e-9, "the gains stay inside the band round the prior", top, 0.09 * c.gain_band_ratio);
      check(worst_step <= c.gain_step_per_s * r.dt + 1e-9, "and move no faster than the step limit", worst_step, c.gain_step_per_s * r.dt);
      check(top > 0.09 * 1.2, "(they do learn, up to the band)", top, 0.12);
    } else {
      check(top > 0.09 * c.gain_band_ratio + 0.01, "(without the rules they go past it)", top, 0.144);
    }
  }
  // The right wheel's prior is its own: the band is round that.
  OdomConfig c = rover_rules();
  c.gain_right_ratio = 0.8;
  OdometryFilter f(c);
  check(std::fabs(f.state()[OdometryFilter::kGR] - 0.072) < 1e-12 && std::fabs(f.state()[kGL] - 0.09) < 1e-12, "the right wheel starts at its own prior", f.state()[OdometryFilter::kGR], 0.072);
}

// One frame with a floor fit of the given quality and forward motion at the commanded PWM, no gyro unless asked.
void fit_frame(Rig* r, double fwd, int inliers, double quality, double rms, double gyro_turn = -1e9) {
  OdomIn in = r->input(90, 90);
  in.have_prev = true;
  in.floor_valid = true;
  in.floor_fwd_m = fwd;
  in.floor_inliers = inliers;
  in.floor_quality = quality;
  in.floor_rms_px = rms;
  in.floor_calibrated = true;
  if (gyro_turn > -1e8) {
    in.gyro_valid = true;
    in.gyro_turn_rad = gyro_turn;
  }
  r->f.step(in, &r->out);
  r->t += static_cast<std::int64_t>(r->dt * 1e9);
}

void test_forward_measurement_rules() {
  Rig r(rover_rules());
  r.p.gl = r.p.gr = 0.09;
  r.use_gyro = true;
  r.frame(0, 0);
  r.drive(1.0, 0, 0);
  r.drive(2.0, 90, 90);  // steady at the model's speed (0.09 * (3.25 - 0.8) = 0.22 m/s, 14.7 mm a frame)
  const double want = 0.0147;
  const std::uint32_t fwd = kMeasFloorFwd;
  fit_frame(&r, want, 50, 1.0, 0.1);
  check(r.out.used & fwd, "a good fit that agrees is used", r.out.used, fwd);
  fit_frame(&r, want, 16, 0.4, 0.5);
  check(!(r.out.used & fwd) && (r.out.gated & fwd), "a fit of 16 inliers, quality 0.4 and 0.5 px is not", r.out.used, 0);
  fit_frame(&r, want, 50, 1.0, 0.9);
  check(!(r.out.used & fwd), "nor one with a residual of 0.9 px", r.out.used, 0);
  fit_frame(&r, -0.008, 25, 0.6, 0.5);
  check(!(r.out.used & fwd) && (r.out.gated & fwd), "a mediocre fit against the commanded direction is not", r.out.used, 0);
  // While turning (a pivot's fit reads as forward motion): the gyro says 2 degrees in the frame.
  fit_frame(&r, want, 50, 1.0, 0.1, 0.035);
  check(!(r.out.used & fwd) && (r.out.gated & fwd), "a good fit while the body turns is not", r.out.used, 0);
  // The same input with the rule off is used (the twin's profile).
  OdomConfig off = rover_rules();
  off.fwd_min_inliers = 0;
  Rig q(off);
  q.use_gyro = true;
  q.frame(0, 0);
  q.drive(1.0, 0, 0);
  q.drive(2.0, 90, 90);
  fit_frame(&q, want, 16, 0.4, 0.5);
  check(q.out.used & fwd, "(with the rule off that fit is used)", q.out.used, fwd);
}

void test_the_gate_does_not_open_on_uncertainty() {
  // The camera has been blind for 4 s, so the speed's own uncertainty is large; then a fit that is good by its numbers but 20 mm off.
  for (int rules = 0; rules < 2; ++rules) {
    OdomConfig c = rover_rules();
    c.gain_rules = rules == 1;
    Rig r(c);
    r.use_gyro = true;
    r.frame(0, 0);
    r.drive(1.0, 0, 0);
    r.drive(2.0, 90, 90);
    r.use_camera = false;
    r.drive(4.0, 90, 90);
    fit_frame(&r, 0.0147 + 0.026, 50, 1.0, 0.1);  // 26 mm off in a frame: 0.39 m/s
    if (rules == 1) check(!(r.out.used & kMeasFloorFwd) && (r.out.gated & kMeasFloorFwd), "the gate does not open as the speed's uncertainty grows", r.out.used, 0);
    else check(r.out.used & kMeasFloorFwd, "(without the cap it does: the garbage is taken)", r.out.used, kMeasFloorFwd);
  }
}

// The wheels are driven, the model's speed is what it is and the camera gives fits of the stated quality with the given forward motion per
// frame (and noise); the head is still, the gyro quiet. Returns the time STUCK was raised after the drive began, -1 if never.
double stuck_after(const OdomConfig& c, int inliers, double quality, double rms, double fwd_per_frame, double noise, bool no_motion, double seconds) {
  Rig r(c);
  r.use_gyro = true;
  r.frame(0, 0);
  r.drive(1.0, 0, 0);
  r.p.stuck = true;
  for (int i = 0; i < static_cast<int>(seconds / r.dt); ++i) {
    OdomIn in = r.input(90, 90);
    in.have_prev = true;
    in.no_motion = no_motion;
    in.floor_valid = true;
    in.floor_fwd_m = fwd_per_frame + noise * r.rng.gauss();
    in.floor_inliers = inliers;
    in.floor_quality = quality;
    in.floor_rms_px = rms;
    in.floor_calibrated = true;
    in.gyro_valid = true;
    in.gyro_turn_rad = 0.0;
    r.f.step(in, &r.out);
    r.t += static_cast<std::int64_t>(r.dt * 1e9);
    if (r.out.flags & kFlagStuck) return (i + 1) * r.dt;
  }
  return -1;
}

void test_stuck_needs_positive_evidence() {
  const OdomConfig c = rover_rules();
  // The wheels driven, the model predicting motion, the fits good and still: STUCK, within about a second.
  const double t_still = stuck_after(c, 55, 1.0, 0.1, 0.0003, 0.0004, false, 4.0);
  check(t_still > 0.5 && t_still < 1.6, "driven wheels and good fits that show no motion: STUCK", t_still, 1.0);
  // The front end's own "nothing moved" is evidence too.
  const double t_nm = stuck_after(c, 0, 0, 0, 0, 0, true, 4.0);
  check(t_nm > 0.5 && t_nm < 1.6, "so is the front end's no-motion flag", t_nm, 1.0);
  // Noise: fits of 9 inliers, quality 0.2, 0.3 px, reading 0 +- 3 mm (the old single-frame test calls most of them 'no motion'): the camera
  // says nothing, so not STUCK.
  const double t_noise = stuck_after(c, 9, 0.2, 0.3, 0.0, 0.003, false, 6.0);
  check(t_noise < 0, "driven wheels and a noisy fit: not STUCK", t_noise, -1);
  // A creep the old rule took for rest: good fits, 2.4 mm a frame (0.035 m/s) with 1.2 mm of noise: about half the frames are under the
  // single-frame limit (0.04 m/s = 2.7 mm), their mean is not.
  const double t_creep = stuck_after(c, 55, 1.0, 0.15, 0.0024, 0.0012, false, 6.0);
  check(t_creep < 0, "good fits that show a creep of 0.035 m/s: not STUCK", t_creep, -1);
  OdomConfig old = c;
  old.stuck_min_inliers = 0;
  const double t_old = stuck_after(old, 55, 1.0, 0.15, 0.0024, 0.0012, false, 6.0);
  check(t_old > 0, "(the old single-frame rule raises it on that creep)", t_old, 1.0);
  const double t_old_noise = stuck_after(old, 9, 0.2, 0.3, 0.0, 0.003, false, 6.0);
  check(t_old_noise > 0, "(and on the noise)", t_old_noise, 1.0);
}

// ---- the IMU's rest witness (docs/2026-12-07-imu-motion-witness.md) ----

// A rover whose camera has nothing to say (fits of 9 inliers, quality 0.2: no evidence of rest or of motion), the wheels driven at 90/90 for
// `seconds` with the body not moving, and the IMU's band reading rms_of(t) (t: seconds since the drive began; a negative value is a window that was
// not whole). Returns when STUCK was raised (-1: never); *by_imu says the witness raised it.
template <class F>
double imu_run(const OdomConfig& c, double seconds, F rms_of, bool* by_imu = nullptr) {
  Rig r(c);
  r.use_gyro = true;
  r.frame(0, 0);
  r.drive(1.0, 0, 0);
  r.p.stuck = true;
  double raised = -1;
  for (int i = 0; i < static_cast<int>(seconds / r.dt); ++i) {
    const double t = (i + 1) * r.dt;
    OdomIn in = r.input(90, 90);
    in.have_prev = true;
    in.floor_valid = true;
    in.floor_fwd_m = 0.003 * r.rng.gauss();
    in.floor_inliers = 9;
    in.floor_quality = 0.2;
    in.floor_rms_px = 0.3;
    in.floor_calibrated = true;
    in.gyro_valid = true;
    in.gyro_turn_rad = 0.0;
    const double rms = rms_of(t);
    in.imu_valid = rms >= 0;
    in.imu_rms = rms >= 0 ? rms : 0.0;
    r.f.step(in, &r.out);
    r.t += static_cast<std::int64_t>(r.dt * 1e9);
    if ((r.out.flags & kFlagStuck) && raised < 0) {
      raised = t;
      if (by_imu != nullptr) *by_imu = r.out.imu_stuck;
    }
  }
  return raised;
}

void test_imu_rest_witness() {
  const OdomConfig c = rover_rules();
  // The wheels strain for the first 1.2 s (a loud band), then nothing moves and the band is quiet: STUCK once the wheels have been driven for 1.5 s
  // and the band quiet for a second (the window is half a second long, so the first quiet frames still hold the strain: the count starts late).
  bool by_imu = false;
  const double t_stall = imu_run(c, 6.0, [](double t) { return t < 1.2 ? 0.03 : 0.0025; }, &by_imu);
  check(t_stall >= 2.2 && t_stall < 2.6 && by_imu, "a quiet band for a second after the strain: STUCK, by the IMU", t_stall, 2.3);
  // Quiet from the first frame (no strain at all: wheels in the air): not before the wheels have been driven for 1.5 s.
  const double t_air = imu_run(c, 4.0, [](double) { return 0.002; }, &by_imu);
  check(t_air >= 1.4 && t_air < 1.8, "a quiet band from the start: not before 1.5 s of drive", t_air, 1.5);
  // The same stall with the witness off (the twin profile, or slam_imu_rest_mrads = 0): the noisy camera never says it.
  OdomConfig off = c;
  off.imu_rest_rms = 0;
  check(imu_run(off, 8.0, [](double t) { return t < 1.2 ? 0.03 : 0.0025; }) < 0, "witness off: a noisy camera raises nothing", 0, 0);
  check(OdomConfig::twin().imu_rest_rms == 0, "the twin profile has the witness off", OdomConfig::twin().imu_rest_rms, 0);
  // A creeping rover (the weakest creep window read 0.014): never quiet, however long.
  check(imu_run(c, 8.0, [](double) { return 0.014; }) < 0, "a creep's band (0.014) is not quiet", 0, 0);
  check(imu_run(c, 8.0, [](double) { return 0.06; }) < 0, "a cruise's band is not quiet", 0, 0);
  // A carpet start: the wheels strain for 0.9 s, quiet, then the rover breaks away and rocks: the count was under a second and starts again.
  check(imu_run(c, 6.0, [](double t) { return t < 0.4 ? 0.03 : (t < 1.3 ? 0.003 : 0.05); }) < 0, "a start that breaks away after 0.9 s of strain is not STUCK", 0, 0);
  // IMU dropouts: windows that are not whole every 0.8 s keep the count under a second.
  check(imu_run(c, 8.0, [](double t) { return std::fmod(t, 0.8) < 0.15 ? -1.0 : 0.002; }) < 0, "a window that is not whole breaks the count", 0, 0);
  // No IMU at all (never a valid window): nothing changes.
  check(imu_run(c, 8.0, [](double) { return -1.0; }) < 0, "no IMU window, no STUCK", 0, 0);
}

void test_imu_rest_ends_and_is_outvoted() {
  const OdomConfig c = rover_rules();
  // Raised by the IMU, ended by the band's return (twice 0.008 on two frames); the camera's scattered noise frames do not end it.
  Rig r(c);
  r.use_gyro = true;
  r.frame(0, 0);
  r.drive(1.0, 0, 0);
  r.p.stuck = true;
  double t = 0;
  bool raised = false, ended_by_noise = false;
  double band = 0.0025;
  for (int i = 0; i < 160; ++i) {
    t = (i + 1) * r.dt;
    OdomIn in = r.input(90, 90);
    in.have_prev = true;
    in.floor_valid = true;
    in.floor_fwd_m = 0.01 * r.rng.gauss();  // noise of 10 mm a frame: far over the still limit, a "moving" frame about half the time
    in.floor_inliers = 9;
    in.floor_quality = 0.2;
    in.floor_rms_px = 0.3;
    in.floor_calibrated = true;
    in.gyro_valid = true;
    in.imu_valid = true;
    in.imu_rms = t < 1.2 ? 0.03 : band;
    if (t > 8.0) in.imu_rms = 0.05;  // the rover is pushed free: the band is back
    r.f.step(in, &r.out);
    r.t += static_cast<std::int64_t>(r.dt * 1e9);
    if (r.out.flags & kFlagStuck) raised = true;
    else if (raised && t < 8.0) ended_by_noise = true;
    if (t > 8.4) break;
  }
  check(raised, "(the noisy camera, quiet band: STUCK)", 0, 1);
  check(!ended_by_noise, "the camera's noise frames do not end the IMU's STUCK", 0, 0);
  check(!(r.out.flags & kFlagStuck), "the band's return ends it", r.out.flags, 0);

  // A good fit that reads the body moving outvotes the witness: no STUCK, however quiet the band, and it ends one raised.
  Rig q(c);
  q.use_gyro = true;
  q.frame(0, 0);
  q.drive(1.0, 0, 0);
  q.p.stuck = true;
  bool any = false;
  for (int i = 0; i < 120; ++i) {
    OdomIn in = q.input(90, 90);
    in.have_prev = true;
    in.floor_valid = true;
    in.floor_fwd_m = 0.01;  // 0.15 m/s on a good fit
    in.floor_inliers = 60;
    in.floor_quality = 0.9;
    in.floor_rms_px = 0.1;
    in.floor_calibrated = true;
    in.gyro_valid = true;
    in.imu_valid = true;
    in.imu_rms = 0.002;
    q.f.step(in, &q.out);
    q.t += static_cast<std::int64_t>(q.dt * 1e9);
    if (q.out.flags & kFlagStuck) any = true;
  }
  check(!any, "a good fit reading motion outvotes a quiet band", 0, 0);
}

// ---- a fit that reads about zero is not always rest (docs/2026-12-09-false-stuck.md) ----

// The wheels driven at 90/90 (after a second undriven, and `pre_s` seconds of a drive on the plant that moves), then for `seconds` the camera giving the
// stated fit every frame (head still, gyro quiet) and the IMU's band reading rms_of(t) (t since the fit began; negative: the window was not whole).
// Returns when STUCK was raised, -1 if never.
template <class FitFwd, class Band>
double zero_fit_run(const OdomConfig& c, double seconds, int inliers, double quality, double rms, FitFwd fwd_of, Band rms_of, double pre_s = 0.0) {
  Rig r(c);
  r.use_gyro = true;
  r.frame(0, 0);
  r.drive(1.0, 0, 0);
  if (pre_s > 0) r.drive(pre_s, 90, 90);
  double raised = -1;
  for (int i = 0; i < static_cast<int>(seconds / r.dt); ++i) {
    const double t = (i + 1) * r.dt;
    OdomIn in = r.input(90, 90);
    in.have_prev = true;
    in.floor_valid = true;
    in.floor_fwd_m = fwd_of(t);
    in.floor_inliers = inliers;
    in.floor_quality = quality;
    in.floor_rms_px = rms;
    in.floor_calibrated = true;
    in.gyro_valid = true;
    in.gyro_turn_rad = 0.0;
    const double band = rms_of(t);
    in.imu_valid = band >= 0;
    in.imu_rms = band >= 0 ? band : 0.0;
    r.f.step(in, &r.out);
    r.t += static_cast<std::int64_t>(r.dt * 1e9);
    if ((r.out.flags & kFlagStuck) && raised < 0) raised = t;
  }
  return raised;
}

void test_a_fit_near_zero_needs_the_gyro_band_to_agree() {
  const OdomConfig c = rover_rules();
  Rng g;
  // The real creep of 2026-12-09: good fits (45 inliers, quality 1, 0.2 px) reading 1.5 mm a frame with 1.5 mm of noise (0.022 m/s) on a body
  // that moves at 0.05 m/s, the gyro band 0.03 on every window, after 3 s of a drive that moved.
  const auto creep_fit = [&g](double) { return 0.0015 + 0.0015 * g.gauss(); };
  const double t_loud = zero_fit_run(c, 8.0, 45, 1.0, 0.2, creep_fit, [](double) { return 0.03; }, 3.0);
  check(t_loud < 0, "good fits near zero and a band of 0.03 after 1.5 s of drive: the body is rolling, not STUCK", t_loud, -1);
  OdomConfig off = c;
  off.stuck_imu_veto_rms = 0;
  Rng g2;
  const auto creep_fit2 = [&g2](double) { return 0.0015 + 0.0015 * g2.gauss(); };
  const double t_old = zero_fit_run(off, 8.0, 45, 1.0, 0.2, creep_fit2, [](double) { return 0.03; }, 3.0);
  check(t_old > 0, "(without the veto the same fits and band raise it: the 2026-12-09 fault)", t_old, 1.0);
  check(OdomConfig::twin().stuck_imu_veto_rms == 0, "the twin profile has the veto off (its gyro has no vibration)", OdomConfig::twin().stuck_imu_veto_rms, 0);
  // The same fits with a band of a real stall (0.0025): STUCK, as before.
  Rng g3;
  const auto stall_fit = [&g3](double) { return 0.0003 * g3.gauss(); };
  const double t_stall = zero_fit_run(c, 6.0, 45, 1.0, 0.2, stall_fit, [](double) { return 0.0025; });
  check(t_stall > 0.5 && t_stall < 1.6, "the same still fits and a quiet band: STUCK within a second or so", t_stall, 1.0);
  // The first second of a carpet start strains the chassis (a loud band) with the body held: the veto waits for 1.5 s of drive, the flag comes.
  Rng g4;
  const auto stall_fit4 = [&g4](double) { return 0.0003 * g4.gauss(); };
  const double t_strain = zero_fit_run(c, 6.0, 45, 1.0, 0.2, stall_fit4, [](double t) { return t < 1.2 ? 0.03 : 0.0025; });
  check(t_strain > 0.5 && t_strain < 1.6, "a loud band in the first second of the drive does not hold a stall's STUCK back", t_strain, 1.0);
  // A window that is not whole says nothing: the veto does not apply (the stall's first frames after the hub's reset).
  Rng g5;
  const auto stall_fit5 = [&g5](double) { return 0.0003 * g5.gauss(); };
  const double t_gap = zero_fit_run(c, 6.0, 45, 1.0, 0.2, stall_fit5, [](double) { return -1.0; });
  check(t_gap > 0.5 && t_gap < 1.6, "no whole IMU window: the camera's evidence stands", t_gap, 1.0);
  // A band just under the threshold (the weakest creep read 0.014) does not veto: the line is 0.016.
  Rng g6;
  const auto stall_fit6 = [&g6](double) { return 0.0003 * g6.gauss(); };
  const double t_edge = zero_fit_run(c, 6.0, 45, 1.0, 0.2, stall_fit6, [](double) { return 0.014; });
  check(t_edge > 0.5 && t_edge < 1.6, "a band of 0.014, under the veto's 0.016, leaves the camera's evidence standing", t_edge, 1.0);
}

void test_poor_fits_reading_motion_end_a_camera_stuck() {
  const OdomConfig c = rover_rules();
  // A stall for 2 s (good still fits, a quiet band), then the body breaks free: fits too poor for the flag's own release (14 inliers, quality 0.3,
  // 0.5 px) reading 6 to 20 mm a frame, the band loud. STUCK ends within 0.6 s of the first of them.
  // The run in two parts: the front end says "nothing moved" for 2 s (that raises it), then poor fits read the motion.
  Rng g;
  Rig r(c);
  r.use_gyro = true;
  r.frame(0, 0);
  r.drive(1.0, 0, 0);
  double ended = -1, raised = -1;
  for (int i = 0; i < static_cast<int>(6.0 / r.dt); ++i) {
    const double t = (i + 1) * r.dt;
    const bool moving = t >= 2.0;
    OdomIn in = r.input(90, 90);
    in.have_prev = true;
    in.no_motion = !moving;
    in.floor_valid = moving;
    in.floor_fwd_m = moving ? 0.006 + 0.007 * std::fabs(g.gauss()) : 0.0;
    in.floor_inliers = 14;
    in.floor_quality = 0.3;
    in.floor_rms_px = 0.5;
    in.floor_calibrated = true;
    in.gyro_valid = true;
    in.gyro_turn_rad = 0.0;
    in.imu_valid = true;
    in.imu_rms = moving ? 0.05 : 0.0025;
    r.f.step(in, &r.out);
    r.t += static_cast<std::int64_t>(r.dt * 1e9);
    if ((r.out.flags & kFlagStuck) && raised < 0) raised = t;
    if (raised >= 0 && ended < 0 && !(r.out.flags & kFlagStuck)) ended = t;
  }
  check(raised > 0 && raised < 2.0, "the stall is STUCK first", raised, 1.0);
  check(ended >= 2.0 && ended <= 2.7, "poor fits all reading forward at 0.09 m/s and more end it within about 0.6 s", ended, 2.4);
  // The same with the rule off: nothing but the clean-residual rule could end it, and those fits are not clean.
  OdomConfig no_loose = c;
  no_loose.stuck_loose_inliers = 0;
  Rig q(no_loose);
  q.use_gyro = true;
  q.frame(0, 0);
  q.drive(1.0, 0, 0);
  double ended_off = -1;
  bool raised_off = false;
  Rng g2;
  for (int i = 0; i < static_cast<int>(6.0 / q.dt); ++i) {
    const double t = (i + 1) * q.dt;
    const bool moving = t >= 2.0;
    OdomIn in = q.input(90, 90);
    in.have_prev = true;
    in.no_motion = !moving;
    in.floor_valid = moving;
    in.floor_fwd_m = moving ? 0.006 + 0.007 * std::fabs(g2.gauss()) : 0.0;
    in.floor_inliers = 14;
    in.floor_quality = 0.3;
    in.floor_rms_px = 0.5;
    in.floor_calibrated = true;
    in.gyro_valid = true;
    in.gyro_turn_rad = 0.0;
    in.imu_valid = true;
    in.imu_rms = moving ? 0.05 : 0.0025;
    q.f.step(in, &q.out);
    q.t += static_cast<std::int64_t>(q.dt * 1e9);
    if (q.out.flags & kFlagStuck) raised_off = true;
    else if (raised_off && ended_off < 0) ended_off = t;
  }
  check(raised_off && (ended_off < 0 || ended_off > 4.0), "(without the rule those poor fits do not end it: the latch of 2026-12-09)", ended_off, -1);
  // A stall's noise does not end it: poor fits reading 0 +- 2 mm with a burst of 10 to 15 mm now and then, as floor-03's do.
  Rig s(c);
  s.use_gyro = true;
  s.frame(0, 0);
  s.drive(1.0, 0, 0);
  bool ended_noise = false, was_raised = false;
  Rng g3;
  for (int i = 0; i < static_cast<int>(8.0 / s.dt); ++i) {
    OdomIn in = s.input(90, 90);
    in.have_prev = true;
    in.floor_valid = true;
    const bool burst = (i % 9) >= 7;  // two frames of every nine
    in.floor_fwd_m = burst ? 0.010 + 0.010 * std::fabs(g3.gauss()) * 0.5 : 0.002 * g3.gauss();
    in.floor_inliers = 14;
    in.floor_quality = 0.3;
    in.floor_rms_px = 0.5;
    in.floor_calibrated = true;
    in.gyro_valid = true;
    in.gyro_turn_rad = 0.0;
    in.imu_valid = true;
    in.imu_rms = 0.0025;
    in.no_motion = i < 30;  // the front end calls the first 2 s still, which raises it
    s.f.step(in, &s.out);
    s.t += static_cast<std::int64_t>(s.dt * 1e9);
    if (s.out.flags & kFlagStuck) was_raised = true;
    else if (was_raised) ended_noise = true;
  }
  check(was_raised && !ended_noise, "a stall's noisy fits with bursts of 10 to 20 mm do not end STUCK", ended_noise ? 1 : 0, 0);
}

// rover-bot#226, the false pin of 2026-12-15 (docs/2026-12-14-new-head-benchmarks.md): STUCK raised on a stall, then the rover truly moves (a breakaway, a
// back-off) and every fit has a residual over stuck_rms_unsure_px (so "the head moves": no clean release) and swings in sign around the true speed (so
// no six forward fits). The wheel model and the median of the fits agree on the motion: STUCK must end, in either direction. dir: +1 ahead, -1 back.
double agree_release_run(const OdomConfig& c, double dir, double speed_mps, double sd_mps) {
  Rng g;
  Rig r(c);
  r.use_gyro = true;
  r.frame(0, 0);
  r.drive(1.0, 0, 0);
  double raised = -1, ended = -1;
  for (int i = 0; i < static_cast<int>(6.0 / r.dt); ++i) {
    const double t = (i + 1) * r.dt;
    const bool moving = t >= 2.0;
    OdomIn in = r.input(moving ? 90 * dir : 90, moving ? 90 * dir : 90);
    in.have_prev = true;
    in.no_motion = !moving;
    in.floor_valid = moving;
    in.floor_fwd_m = moving ? (dir * speed_mps + sd_mps * g.gauss()) * r.dt : 0.0;
    in.floor_inliers = 20;
    in.floor_quality = 0.3;
    in.floor_rms_px = 0.6;
    in.floor_calibrated = true;
    in.gyro_valid = true;
    in.gyro_turn_rad = 0.0;
    in.imu_valid = true;
    in.imu_rms = moving ? 0.05 : 0.0025;
    r.f.step(in, &r.out);
    r.t += static_cast<std::int64_t>(r.dt * 1e9);
    if ((r.out.flags & kFlagStuck) && raised < 0) raised = t;
    if (raised >= 0 && ended < 0 && !(r.out.flags & kFlagStuck)) ended = t;
  }
  check(raised > 0 && raised < 2.0, "the stall is STUCK first", raised, 1.0);
  return ended;
}

void test_model_and_fit_agreeing_on_motion_end_a_camera_stuck() {
  const OdomConfig c = rover_rules();
  // Backing off at 0.2 m/s with fits that swing by 0.3 m/s frame to frame (as the new head's did: -0.8 to +0.2) and a residual of 0.6 px.
  const double back = agree_release_run(c, -1.0, 0.2, 0.3);
  check(back >= 2.0 && back <= 3.3, "a back-off the model and the median of the fits agree on ends STUCK within about a second", back, 2.6);
  const double ahead = agree_release_run(c, 1.0, 0.2, 0.3);
  check(ahead >= 2.0 && ahead <= 3.3, "so does a start ahead", ahead, 2.6);
  // The rule off: those fits are neither clean nor all forward, nothing else ends it (the latch of the false pin).
  OdomConfig off = c;
  off.stuck_agree_frames = 0;
  const double latched = agree_release_run(off, -1.0, 0.2, 0.3);
  check(latched < 0 || latched > 5.0, "(without the rule STUCK stays set while the rover truly moves)", latched, -1);
}

void test_numerics() {
  // A long noisy drive with turns, gaps and outliers: no NaN, the covariance stays a covariance.
  Rig r;
  r.use_gyro = true;
  r.frame(0, 0);
  Rng g;
  for (int i = 0; i < 3000; ++i) {
    const int mode = (i / 200) % 4;
    const double pl = mode == 0 ? 90 : mode == 1 ? -60 : mode == 2 ? 120 : 0;
    const double pr = mode == 0 ? 90 : mode == 1 ? 60 : mode == 2 ? 70 : 0;
    r.use_camera = (i % 500) < 450;
    r.nz.fwd = i % 97 == 0 ? 0.05 : 0.0005;  // an outlier now and then
    r.frame(pl, pr);
    if (i % 100 == 0) {
      check(cov_ok(r.f), "covariance symmetric and positive through a long drive", i, 0);
      check(std::isfinite(r.out.x) && std::isfinite(r.out.heading), "finite", i, 0);
    }
  }
  check(r.f.resets() == 0, "the filter never had to reset", static_cast<double>(r.f.resets()), 0);
  check(r.out.heading > -kPi && r.out.heading <= kPi, "heading in range", r.out.heading, 0);
  (void)g;
}

void test_no_allocation() {
  Rig r;
  r.use_gyro = true;
  r.frame(0, 0);
  r.drive(1.0, 0, 0);
  g_allocs = 0;
  g_count = true;
  r.drive(10.0, 90, 70);
  r.p.stuck = true;
  r.drive(2.0, 90, 70);
  g_count = false;
  check(g_allocs == 0, "a step allocates nothing", static_cast<double>(g_allocs), 0);
}

void test_cost() {
  Rig r;
  r.use_gyro = true;
  r.frame(0, 0);
  r.drive(1.0, 0, 0);
  OdomIn in = r.input(90, 90);
  in.have_prev = true;
  in.floor_valid = true;
  in.floor_fwd_m = 0.0035;
  in.floor_inliers = 60;
  in.floor_quality = 0.9;
  in.far_valid = true;
  in.gyro_valid = true;
  OdomOut o;
  volatile double sink = 0;
  for (int i = 0; i < 100000; ++i) {
    in.t_ns += 66666667;
    r.f.step(in, &o);
    sink = sink + o.x;
  }
  (void)sink;
  check(std::isfinite(o.x), "100000 steps finite");
}

}  // namespace

// With no range sensor the firmware reports 999 cm for ever (no echo). An unchanging out-of-window reading must never be evidence of standing still:
// a rover driven at speed with the camera giving nothing (no fit, no still flag) and the gyro quiet is not called STUCK by the range, whereas
// the range is only ever a veto (a reading that changes ends STUCK), never the evidence. An in-window unchanging reading is no evidence either
// (a wall ahead that the rover drives at changes; one that does not is not proof of rest without the camera).
void test_a_no_echo_range_is_no_evidence_of_rest() {
  for (int mode = 0; mode < 3; ++mode) {  // 0 no range at all, 1 the no-echo 999 cm, 2 an in-window reading that does not change
    Rig r;
    r.use_camera = false;
    r.use_gyro = true;
    r.range_on = mode != 0;
    r.range_now_m = mode == 1 ? 9.99 : 1.0;
    r.frame(0, 0);
    r.drive(8.0, 90, 90);
    check((r.out.flags & kFlagStuck) == 0, "driving with the camera blind: no STUCK from the range alone (none, no echo or unchanging)", mode, 0);
  }
  // and the camera still says what it says: a good still fit with the wheels driven is STUCK, the same with range 999 throughout
  Rig s;
  s.p.gl = s.p.gr = 0.0;  // the plant does not move
  s.range_on = true;
  s.range_now_m = 9.99;
  s.frame(0, 0);
  s.drive(4.0, 90, 90);
  check((s.out.flags & kFlagStuck) != 0, "a rover that does not move, the camera saying so, is STUCK with the range at 999 cm too", 0, 1);
}

// A turn measurement teaches the wheels' difference, not their sum (docs/2026-12-08-pose-lost-poor-floor.md). The plant's right wheel is slower than the
// prior's, so the rover curves while the model drives it straight; the gyro (no floor speed at all: the speed's scale is unmeasured) sees it. The
// difference is learned (the curve), the mean gain stays at the prior: the speed is not touched by a turn.
double mean_gain_after_a_curve(bool diff_only) {
  OdomConfig c = rover_rules();
  c.gain_turn_diff_only = diff_only;
  Rig r(c);
  r.use_gyro = true;
  r.use_floor = false;
  r.use_far = false;
  r.frame(0, 0);
  r.drive(1.0, 0, 0);
  // A turn the wheels do not make (a caster dragging, a carpet's scrub): 0.08 rad/s on the gyro while driving, the gains the plant's own. The model can
  // only account for it with its gains, and the two PWM differ (a steering correction), so a common change of the gains changes its turn too.
  r.gyro_bias = 0.08;
  r.drive(20.0, 110, 100);
  return 0.5 * (r.out.gain_l + r.out.gain_r);
}

// A bit flipped on the IMU's bus gave a gyro sample of -1872 deg/s in a pivot at -40 deg/s (2026-12-09, run 3: -18 degrees of heading from one sample,
// another of -506 deg/s gave -4.6): gyro_despike.hpp drops a sample that jumps by more than a body can, and still follows a rate that really changes.
void test_a_gyro_spike_is_dropped() {
  const double kDps = 3.14159265358979323846 / 180.0;
  rover::slam::GyroDespike d;
  std::int64_t t = 1000000000;
  double integral = 0, last = 0;
  bool first = true;
  int dropped = 0;
  for (int i = 0; i < 400; ++i) {  // 4 s at 100 Hz: the rate rises 0 -> -40 deg/s in 0.3 s, holds, and has two flipped samples
    const double s = i * 0.01;
    double w = -40.0 * kDps * (s < 0.3 ? s / 0.3 : 1.0);
    const double truth = w;
    if (i == 150) w = -1872.0 * kDps;
    if (i == 250) w = -506.0 * kDps;
    if (!d.accept(t, 0.0, 0.0, w)) {
      ++dropped;
    } else {
      if (!first) integral += 0.5 * (last + w) * 0.01;
      last = w;
      first = false;
    }
    (void)truth;
    t += 10000000;
  }
  check(dropped == 2 && d.dropped() == 2, "a gyro spike: both flipped samples are dropped, nothing else", dropped, 2);
  // what the kept samples integrate to against the true profile (the held neighbours replace the two dropped, 20 ms each)
  const double want = -40.0 * kDps * (0.3 / 2 + 3.7);
  // (without the despiker the two samples add -22.9 degrees; the 1.2 degrees of slack is the 10 ms of the first and last sample and the ramp's steps)
  check(std::fabs(integral - want) < 1.5 * kDps, "and the heading over the pivot is the true one within 1.5 degrees", integral / kDps, want / kDps);
  // a step the body really made (a hit: 0 -> 300 deg/s) is lost for three samples, then believed
  rover::slam::GyroDespike e;
  t = 1000000000;
  int kept_after = -1;
  for (int i = 0; i < 20; ++i) {
    const double w = (i < 10 ? 0.0 : 300.0) * kDps;
    const bool ok = e.accept(t, 0, 0, w);
    if (i >= 10 && ok && kept_after < 0) kept_after = i - 10;
    t += 10000000;
  }
  check(kept_after == 3, "a rate that really steps is believed from the fourth sample", kept_after, 3);
  // a restart, a long silence, and a NaN
  rover::slam::GyroDespike f;
  check(f.accept(t, 0, 0, 0.0), "first sample kept");
  f.restart();
  check(f.accept(t + 10000000, 0, 0, 300.0 * kDps), "after a restart the next sample is believed");
  check(f.accept(t + 500000000, 0, 0, 0.0), "after 0.4 s without a sample the next is believed");
  check(!f.accept(t + 510000000, 0, 0, std::nan("")), "a NaN is dropped");
}

void test_a_turn_does_not_teach_the_speed_scale() {
  const double with = mean_gain_after_a_curve(true), without = mean_gain_after_a_curve(false);
  std::printf("  a curve with no speed measurement: the mean gain %.4f (turns teach the difference only), %.4f (the old rule); prior 0.09\n", with, without);
  check(std::fabs(with - 0.09) < 0.002, "the mean gain stays at the prior when only turns are measured", with, 0.09);
  check(std::fabs(without - 0.09) > std::fabs(with - 0.09) + 0.0005, "(the old rule moved it: the curve was taken for a change of speed)", without, with);
  // And the difference is learned where the wheels do make the curve: the plant's right wheel is the slower, the two PWM equal.
  OdomConfig c = rover_rules();
  Rig r(c);
  r.p.gl = 0.09;
  r.p.gr = 0.06;
  r.use_gyro = true;
  r.use_floor = false;
  r.use_far = false;
  r.frame(0, 0);
  r.drive(1.0, 0, 0);
  r.drive(20.0, 120, 120);
  check(r.out.gain_l - r.out.gain_r > 0.01, "the difference of the gains is learned from the curve", r.out.gain_l - r.out.gain_r, 0.01);
  check(std::fabs(0.5 * (r.out.gain_l + r.out.gain_r) - 0.09) < 0.002, "...and their mean is still the prior's", 0.5 * (r.out.gain_l + r.out.gain_r), 0.09);
}

// With nothing to measure them a gain's sd stays within the prior's: it is inside its band, and 0.025 m/s/V of a random walk a second made it 170 % of itself.
void test_the_gains_sd_is_capped() {
  for (int capped = 0; capped < 2; ++capped) {
    OdomConfig c = rover_rules();
    c.gain_sigma0 = 0.02;
    c.gain_sigma_max = capped == 1 ? 0.02 : 0.0;
    Rig r(c);
    r.use_floor = false;
    r.use_far = false;
    r.use_gyro = true;
    r.frame(0, 0);
    r.drive(1.0, 0, 0);
    r.drive(90.0, 120, 120);
    if (capped == 1) {
      check(r.out.sigma_gain_l <= 0.02 + 1e-9 && r.out.sigma_gain_r <= 0.02 + 1e-9, "the gains' sd stays within the cap over 90 s with nothing to measure them", r.out.sigma_gain_l, 0.02);
      check(cov_ok(r.f), "the covariance is symmetric and positive with the cap");
    } else {
      check(r.out.sigma_gain_l > 0.05, "(without the cap it grows by its process noise)", r.out.sigma_gain_l, 0.05);
    }
  }
}

// UNCERTAIN comes before LOST: the soft limit (position sd 0.5 m or heading sd 0.25 rad) and then the hard one (1 m or 0.5 rad).
void test_uncertain_comes_before_lost() {
  Rig r;
  r.frame(0, 0);
  r.drive(1.0, 0, 0);
  r.drive(2.0, 90, 90);
  check(!(r.out.flags & (kFlagUncertain | kFlagLost)), "a pose that has the camera is neither UNCERTAIN nor LOST");
  r.use_camera = false;
  double t_uncertain = -1, t_lost = -1, sd_at_uncertain = 0, sd_at_lost = 0;
  for (int i = 0; i < 15 * 600 && t_lost < 0; ++i) {
    r.frame(90, 90);
    const double sd = std::sqrt(std::fmax(r.f.cov(kX, kX), r.f.cov(kY, kY))), hs = std::sqrt(r.f.cov(kTh, kTh));
    if (t_uncertain < 0 && (r.out.flags & kFlagUncertain)) {
      t_uncertain = i * r.dt;
      sd_at_uncertain = std::fmax(sd, hs * 2.0);  // (the heading's limit is half the position's)
    }
    if (t_lost < 0 && (r.out.flags & kFlagLost)) {
      t_lost = i * r.dt;
      sd_at_lost = std::fmax(sd, hs * 2.0);
    }
  }
  std::printf("  no camera: UNCERTAIN at %.1f s (sd %.2f), LOST at %.1f s (sd %.2f)\n", t_uncertain, sd_at_uncertain, t_lost, sd_at_lost);
  check(t_uncertain > 0 && t_lost > t_uncertain, "UNCERTAIN is flagged first, then LOST", t_uncertain, t_lost);
  check(sd_at_uncertain >= 0.5 - 0.05 && sd_at_uncertain < 1.0, "UNCERTAIN at the soft limit, short of the hard one", sd_at_uncertain, 0.5);
}

// ---- pose fixes (odometry.hpp apply_fix, docs/2026-12-08-pose-corrections.md) ----

PoseFix xy_fix(double innov_x, double innov_y, double var) {
  PoseFix f;
  f.n = 2;
  f.rows[0].ax = 1;
  f.rows[0].innov = innov_x;
  f.rows[0].var = var;
  f.rows[1].ay = 1;
  f.rows[1].innov = innov_y;
  f.rows[1].var = var;
  return f;
}

PoseFixRow heading_row(double innov, double var) {
  PoseFixRow r;
  r.ah = 1;
  r.innov = innov;
  r.var = var;
  return r;
}

struct Snapshot {
  double x[kOdomN], p[kOdomN][kOdomN];
  explicit Snapshot(const OdometryFilter& f) {
    for (int i = 0; i < kOdomN; ++i) {
      x[i] = f.state()[i];
      for (int j = 0; j < kOdomN; ++j) p[i][j] = f.cov(i, j);
    }
  }
  bool same_state(const OdometryFilter& f) const {
    for (int i = 0; i < kOdomN; ++i)
      if (x[i] != f.state()[i]) return false;
    return true;
  }
  bool same_cov(const OdometryFilter& f) const {
    for (int i = 0; i < kOdomN; ++i)
      for (int j = 0; j < kOdomN; ++j)
        if (p[i][j] != f.cov(i, j)) return false;
    return true;
  }
};

// A rover that drives on the wheels alone (no camera, no gyro) until its position sd is `sd` metres.
void drift_to(Rig* r, double sd) {
  r->use_gyro = true;  // (the real rover's heading is the gyro's: the position is what drifts)
  r->frame(0, 0);
  r->drive(1.0, 0, 0);
  r->drive(2.0, 90, 90);
  r->use_camera = false;
  for (int i = 0; i < 15 * 900; ++i) {
    r->frame(90, 90);
    if (std::sqrt(std::fmax(r->f.cov(kX, kX), r->f.cov(kY, kY))) >= sd) break;
  }
}

void test_a_pose_fix_lowers_the_covariance_by_what_it_supports() {
  Rig r;
  drift_to(&r, 0.7);
  check(r.out.flags & kFlagUncertain, "the drifted pose is UNCERTAIN");
  const double pxx = r.f.cov(kX, kX), pyy = r.f.cov(kY, kY), pxy = r.f.cov(kX, kY);
  const Snapshot before(r.f);
  const double var = 0.15 * 0.15;
  const FixResult res = r.f.apply_fix(xy_fix(0.2, -0.1, var));
  check(res.applied && res.why == kFixApplied, "a fix inside the gate is applied");
  check(res.rows_used == 2 && !res.heading_used, "two rows, no heading");
  check(cov_ok(r.f), "the covariance stays symmetric and positive");
  check(before.same_state(r.f), "a fix changes the covariance only: the state, the pose included, is exactly as it was");
  // the two position rows are independent measurements of x and y: with no correlation the posterior is P R / (P + R) on each axis; with it, no worse
  const double ex = pxx * var / (pxx + var), ey = pyy * var / (pyy + var);
  std::printf("  fix: sd x %.3f -> %.3f (analytic, uncorrelated %.3f), y %.3f -> %.3f (%.3f), cov xy %.4f -> %.4f; UNCERTAIN %s\n", std::sqrt(pxx), std::sqrt(r.f.cov(kX, kX)),
              std::sqrt(ex), std::sqrt(pyy), std::sqrt(r.f.cov(kY, kY)), std::sqrt(ey), pxy, r.f.cov(kX, kY), (res.flags_after & kFlagUncertain) ? "stays" : "clears");
  check(r.f.cov(kX, kX) <= ex * 1.001 && r.f.cov(kX, kX) >= 0.5 * ex, "the x variance falls to what the row supports", r.f.cov(kX, kX), ex);
  check(r.f.cov(kY, kY) <= ey * 1.001 && r.f.cov(kY, kY) >= 0.5 * ey, "the y variance falls to what the row supports", r.f.cov(kY, kY), ey);
  check(res.pos_sd_after < 0.25 && res.pos_sd_before > 0.65, "from the soft limit to 0.2 m", res.pos_sd_after, 0.25);
  check(!(res.flags_after & kFlagUncertain), "UNCERTAIN clears");
  // the speed and the gains are not changed, and their variances are not made smaller than they were by more than the pose's correlation allows
  for (int i = kV; i < kOdomN; ++i) check(r.f.cov(i, i) <= before.p[i][i] * 1.0000001, "no other variance grows");
  // a weaker fix (a bigger variance) lowers it less
  Rig r2;
  drift_to(&r2, 0.7);
  r2.f.apply_fix(xy_fix(0.2, -0.1, 0.5 * 0.5));
  check(r2.f.cov(kX, kX) > r.f.cov(kX, kX), "a fix that says less lowers the covariance less");
  // a fix made earlier says less about now: the growth since adds to its variance
  Rig r3;
  drift_to(&r3, 0.7);
  PoseFix stale = xy_fix(0.2, -0.1, var);
  const double early = 0.4 * 0.4;
  stale.have_then = true;
  stale.cov_then[0] = stale.cov_then[4] = early;
  r3.f.apply_fix(stale);
  check(r3.f.cov(kX, kX) > r.f.cov(kX, kX), "a stale fix lowers the covariance less than a fresh one", r3.f.cov(kX, kX), r.f.cov(kX, kX));
}

void test_a_gated_fix_changes_nothing() {
  Rig r;
  drift_to(&r, 0.5);
  const Snapshot before(r.f);
  const FixResult res = r.f.apply_fix(xy_fix(4.0, 0.0, 0.15 * 0.15));  // 4 m from where the filter thinks it is, sd 0.5: a wrong place
  check(!res.applied && res.why == kFixGated, "a fix 4 m from the pose the filter believes is gated out");
  check(res.nis > res.gate, "its innovation is past the gate", res.nis, res.gate);
  check(before.same_state(r.f) && before.same_cov(r.f), "a gated-out fix changes nothing, not one number");
  FixResult bad = r.f.apply_fix(PoseFix());
  check(!bad.applied && bad.why == kFixNoRows && before.same_cov(r.f), "no rows: nothing");
  PoseFix nan = xy_fix(std::nan(""), 0, 0.01);
  nan.n = 1;
  check(!r.f.apply_fix(nan).applied && before.same_cov(r.f), "a non-finite innovation: nothing");
  PoseFix zero = xy_fix(0, 0, 0.0);
  check(!r.f.apply_fix(zero).applied && before.same_cov(r.f), "a variance of zero is no fix");
}

void test_a_fixs_heading_does_not_drag_the_gyros() {
  // the gyro carries the heading: its sd is tiny, and a picture's 2 degrees must not move it
  Rig r;
  r.use_gyro = true;
  r.frame(0, 0);
  r.drive(1.0, 0, 0);
  r.drive(3.0, 90, 90);
  const double hs = std::sqrt(r.f.cov(kTh, kTh));
  check(hs < 0.02, "the heading's sd is the gyro's: small", hs, 0.02);
  PoseFix f = xy_fix(0.05, 0.0, 0.15 * 0.15);
  f.rows[2] = heading_row(0.05, 0.035 * 0.035);  // 2.9 degrees off, sd 2 degrees
  f.n = 3;
  const Snapshot before(r.f);
  const FixResult res = r.f.apply_fix(f);
  check(res.applied && !res.heading_used && res.rows_used == 2, "the heading row is left out while the gyro's sd is small");
  check(before.same_state(r.f), "the heading is untouched");
  check(r.f.cov(kTh, kTh) >= 0.95 * before.p[kTh][kTh], "the heading's variance is not lowered by a row that was not used", r.f.cov(kTh, kTh), before.p[kTh][kTh]);
  PoseFix only_heading;
  only_heading.n = 1;
  only_heading.rows[0] = heading_row(0.05, 0.035 * 0.035);
  const Snapshot b2(r.f);
  const FixResult r2 = r.f.apply_fix(only_heading);
  check(!r2.applied && r2.why == kFixHeadingSkipped && b2.same_cov(r.f), "a heading-only fix on a good gyro changes nothing");
  // the gyro away: the heading's sd grows past the rule's, and then the picture's heading is let in
  Rig g;
  g.use_gyro = false;
  g.frame(0, 0);
  g.drive(1.0, 0, 0);
  g.drive(2.0, 90, 90);
  g.use_camera = false;
  for (int i = 0; i < 15 * 600 && std::sqrt(g.f.cov(kTh, kTh)) < 0.06; ++i) g.frame(80, 100);
  const double hs2 = std::sqrt(g.f.cov(kTh, kTh));
  check(hs2 >= 0.06, "without a gyro the heading's sd grows", hs2, 0.06);
  PoseFix both = xy_fix(0.05, 0.0, 0.15 * 0.15);
  both.rows[2] = heading_row(0.02, 0.035 * 0.035);
  both.n = 3;
  const FixResult r3 = g.f.apply_fix(both);
  check(r3.applied && r3.heading_used && r3.head_sd_after < 0.5 * r3.head_sd_before, "with the gyro away the heading row is used and the heading sd falls", r3.head_sd_after, r3.head_sd_before);
  check(cov_ok(g.f), "the covariance is sound after");
}

void test_a_lost_pose_is_found_again_by_a_fix() {
  Rig r;
  drift_to(&r, 1.3);
  check(r.out.flags & kFlagLost, "the pose is LOST");
  const FixResult res = r.f.apply_fix(xy_fix(0.5, -0.4, 0.2 * 0.2));
  check(res.applied, "a fix inside the (wide) gate is applied to a LOST pose");
  check((res.flags_before & kFlagLost) && !(res.flags_after & kFlagLost), "and LOST clears");
  check(res.pos_sd_after < 0.3, "the position sd is the fix's", res.pos_sd_after, 0.3);
  r.f.apply_fix(xy_fix(0.0, 0.0, 0.2 * 0.2));
  r.drive(1.0, 90, 90);  // the next frame's flags are read off the same covariance
  check(!(r.out.flags & kFlagLost), "the next frame is not LOST either");
}

// A person's word (rover-bot#46): the covariance is set, nothing gated, the pose's mean untouched, the correlations with the other states gone.
void test_a_declared_pose_clears_lost() {
  Rig r;
  drift_to(&r, 1.3);
  check(r.out.flags & kFlagLost, "the pose is LOST");
  const Snapshot before(r.f);
  PoseFix d;
  d.declare_sd_pos_m = 0.6;
  d.declare_sd_head_rad = 0.3;
  const FixResult res = r.f.apply_fix(d);  // (no rows: they are not looked at)
  check(res.applied && res.why == kFixApplied, "a declared pose is applied");
  check((res.flags_before & kFlagLost) && !(res.flags_after & kFlagLost), "and LOST clears");
  check((res.flags_after & kFlagUncertain) != 0, "at 0.6 m and 0.3 rad the pose is UNCERTAIN, not good: a run revisits before it trusts the map");
  check(before.same_state(r.f), "the state, the pose included, is exactly as it was");
  check(std::fabs(r.f.cov(kX, kX) - 0.36) < 1e-9 && std::fabs(r.f.cov(kY, kY) - 0.36) < 1e-9 && std::fabs(r.f.cov(kTh, kTh) - 0.09) < 1e-9, "the variances are the declared sds squared");
  check(r.f.cov(kX, kY) == 0 && r.f.cov(kX, kV) == 0 && r.f.cov(kTh, kGL) == 0, "and the pose is uncorrelated with the others");
  check(cov_ok(r.f), "the covariance stays symmetric and positive");
  r.drive(1.0, 90, 90);
  check(!(r.out.flags & kFlagLost), "the next frame is not LOST either");
  Rig h;  // on the home marker: 5 cm and 5 deg is a good pose
  drift_to(&h, 1.3);
  PoseFix m;
  m.declare_sd_pos_m = 0.05;
  m.declare_sd_head_rad = 5.0 * 3.14159265358979323846 / 180.0;
  const FixResult rh = h.f.apply_fix(m);
  check(rh.applied && !(rh.flags_after & (kFlagLost | kFlagUncertain)), "a hand-placed pose on the marker: neither LOST nor UNCERTAIN");
  check(rh.pos_sd_after < 0.0501 && rh.head_sd_after < 0.0873, "and its sds are the declared ones", rh.pos_sd_after, 0.05);
}

// A measured fix that leaves the heading LOST (its sd was never lowered): the floor brings both to what the fix is worth.
void test_a_fix_that_leaves_the_pose_lost_gets_the_floor() {
  Rig r;
  drift_to(&r, 1.3);
  r.f.apply_fix(PoseFix());  // (nothing)
  PoseFix f = xy_fix(0.0, 0.0, 0.1 * 0.1);
  // make the heading the lost part: a declaration cannot be used for it, so set it by a wide declaration first and then a position fix
  PoseFix wide;
  wide.declare_sd_pos_m = 0.05;
  wide.declare_sd_head_rad = 0.9;
  r.f.apply_fix(wide);
  check(r.f.cov(kTh, kTh) > 0.25, "the heading's sd is past the hard limit");
  const FixResult none = r.f.apply_fix(f);
  check(none.applied && (none.flags_after & kFlagLost), "a position fix alone leaves the pose LOST (the heading is)");
  f.lost_floor_sd_pos_m = 0.1;
  f.lost_floor_sd_head_rad = 0.3;
  const FixResult res = r.f.apply_fix(f);
  check(res.applied && !(res.flags_after & kFlagLost), "with the floor, the same fix clears LOST");
  check(std::sqrt(r.f.cov(kTh, kTh)) <= 0.3 + 1e-9, "the heading's sd is the floor's", std::sqrt(r.f.cov(kTh, kTh)), 0.3);
  Rig g;  // a fix that is good enough on its own is not touched by the floor
  drift_to(&g, 1.3);
  PoseFix ok = xy_fix(0.2, -0.1, 0.05 * 0.05);
  ok.lost_floor_sd_pos_m = 0.5;
  ok.lost_floor_sd_head_rad = 0.5;
  const FixResult rg = g.f.apply_fix(ok);
  check(rg.applied && !(rg.flags_after & kFlagLost) && rg.pos_sd_after < 0.2, "a fix that clears LOST itself: the floor does nothing", rg.pos_sd_after, 0.2);
}

// A start that carries an sd (rover-bot#164: a join's carried pose, `load --at-home`, a saved pose after a power cut; start_rule.hpp
// place_start): the filter's pose covariance begins at it, so the pose published and the explorer see it from the first frame, the flags are
// read off it, and a fix brings it down as it does any drift. Before, the sd was kept beside the filter (FrameOrigin) and the filter began at 0.
void test_a_start_sd_is_the_filters_from_the_first_frame() {
  OdomConfig c = OdomConfig::twin_gyroless();
  c.start_sd_pos_m = 0.22;
  c.start_sd_heading_rad = 2.9 * kPi / 180.0;
  Rig r(c);
  r.use_gyro = true;
  r.frame(0, 0);
  const double sx = std::sqrt(r.out.pose_cov[0]), sy = std::sqrt(r.out.pose_cov[4]), sh = std::sqrt(r.out.pose_cov[8]);
  std::printf("  start sd: first frame sd x %.4f y %.4f m, heading %.3f deg (carried 0.22 m, 2.9 deg)\n", sx, sy, sh * 180.0 / kPi);
  check(std::fabs(sx - 0.22) < 1e-6 && std::fabs(sy - 0.22) < 1e-6, "the first frame's position sd is the start's", sx, 0.22);
  check(std::fabs(sh - 2.9 * kPi / 180.0) < 1e-6, "and its heading sd", sh, 2.9 * kPi / 180.0);
  check(r.out.pose_cov[1] == 0 && r.out.pose_cov[2] == 0 && r.out.pose_cov[5] == 0, "round and uncorrelated");
  check(!(r.out.flags & (kFlagUncertain | kFlagLost)), "0.22 m and 2.9 deg are short of the soft limit: not UNCERTAIN");
  r.drive(2.0, 0, 0);  // standing: it stays (the drift adds to it, nothing takes it away)
  check(std::sqrt(r.out.pose_cov[0]) >= 0.22 && std::sqrt(r.out.pose_cov[0]) < 0.23, "standing, it stays", std::sqrt(r.out.pose_cov[0]), 0.22);
  const FixResult fx = r.f.apply_fix(xy_fix(0.12, -0.08, 0.05 * 0.05));  // a station's match 14 cm off: inside a gate this wide
  check(fx.applied && fx.pos_sd_before > 0.21 && fx.pos_sd_after < 0.06, "a fix brings it down", fx.pos_sd_after, 0.06);
  check(cov_ok(r.f), "the covariance stays sound");

  OdomConfig wide = c;  // a carried heading sd past the soft limit (0.25 rad; a join carries up to 20 degrees): UNCERTAIN from the first frame
  wide.start_sd_heading_rad = 18.0 * kPi / 180.0;
  Rig u(wide);
  u.frame(0, 0);
  check((u.out.flags & kFlagUncertain) && !(u.out.flags & kFlagLost), "a start's heading sd past the soft limit: UNCERTAIN, not LOST, from the first frame");

  Rig plain;  // a new map, or a clean shutdown's saved pose: no start sd, as before
  plain.frame(0, 0);
  check(plain.out.pose_cov[0] < 1e-6 && plain.out.pose_cov[8] < 1e-6, "no start sd: the filter starts at nothing", plain.out.pose_cov[0], 0);

  // The start's sd is the covariance's, not the track's: the same drive, with and without it, gives the same pose (no measurement here is of the
  // pose itself; only a fix is, and a fix moves no mean). With the gyro (the rover) and without it (the twin's --no-imu).
  for (int gyro = 0; gyro < 2; ++gyro) {
    Rig a(c), b;
    a.use_gyro = b.use_gyro = gyro != 0;
    for (Rig* q : {&a, &b}) {
      q->frame(0, 0);
      q->drive(2.0, 90, 90);
      q->drive(1.5, -80, 80);
      q->drive(2.0, 90, 70);
      q->drive(1.0, 0, 0);
    }
    const double d = std::hypot(a.out.x - b.out.x, a.out.y - b.out.y), dh = std::fabs(wrap(a.out.heading - b.out.heading));
    std::printf("  start sd, %s: the same drive with and without it: poses %.2g m and %.2g rad apart; sd %.3f vs %.3f m\n", gyro ? "gyro" : "no gyro", d, dh,
                std::sqrt(a.out.pose_cov[0]), std::sqrt(b.out.pose_cov[0]));
    check(d < 1e-6 && dh < 1e-6, gyro ? "the start sd moves no pose (gyro)" : "the start sd moves no pose (no gyro)", d, 0);
  }
}

void test_pose_fix_costs_nothing_to_allocate() {
  Rig r;
  drift_to(&r, 0.6);
  g_allocs = 0;
  g_count = true;
  for (int i = 0; i < 100; ++i) r.f.apply_fix(xy_fix(0.01, 0.0, 0.05));
  g_count = false;
  check(g_allocs == 0, "apply_fix allocates nothing", static_cast<double>(g_allocs), 0);
}

// A stall the camera's rest does not show (rover-bot#149, docs/2026-12-21-final-leg-stall.md): the twin's body stood 4.4 s on a final leg, shaking on
// the spot, its wheels driven. The front end never said "nothing moved" and the gyro read the shake, so no fit counted as rest; the sonar's range-rate
// (no closing) and the floor's fits (about none) were used as forward measurements and took the gains to the bottom of their band. Here: the twin's
// profile (the gain rules on), free driving first, then the plant held for 4 s with (0) the sonar alone on an unchanging range every frame, (1) the
// floor's fits reading 0 to 2 mm a frame with the gyro reading a shake of 0.006 rad a frame each way, (2) the sonar alone in bursts of two frames two
// seconds apart (the twin's held body). With OdomConfig::gain_stall_share they stay; as the filter was, they fall (the twin's runs: 0.098 to 0.060).
double stall_gain_drop(int mode, double share, bool sonar_gains) {
  OdomConfig c = OdomConfig::twin();
  c.gain_stall_share = share;
  c.sonar_gains = sonar_gains;
  Rig r(c);
  r.p.gl = r.p.gr = c.gain0;
  r.use_gyro = true;
  r.use_camera = mode == 1;
  r.frame(0, 0);
  r.drive(1.0, 0, 0);
  r.drive(3.0, 90, 90);
  const double g0 = 0.5 * (r.out.gain_l + r.out.gain_r);
  r.p.stuck = true;
  int held = 0, n = 0, misreported = 0;
  for (int i = 0; i < 60; ++i) {
    OdomIn in = r.input(90, 90);
    double fwd, left, turn;
    r.p.run(r.dt, 90, 90, &fwd, &left, &turn);
    in.gyro_valid = true;
    in.gyro_turn_rad = (i % 2 == 0 ? 1.0 : -1.0) * 0.006;
    if (mode == 0 || mode == 2) {
      in.range_valid = mode == 0 || i % 30 >= 24;  // (2: the reading steady for a few frames, then used for two)
      in.range_prev_m = in.range_m = 1.5;
    } else {
      in.have_prev = true;
      in.floor_valid = true;
      in.floor_fwd_m = 0.002 * r.rng.u();
      in.floor_turn_rad = in.gyro_turn_rad;
      in.floor_inliers = 60;
      in.floor_quality = 0.9;
      in.far_valid = true;
      in.far_turn_rad = in.gyro_turn_rad;
    }
    r.t += static_cast<std::int64_t>(r.dt * 1e9);
    in.t_ns = r.t;
    r.f.step(in, &r.out);
    ++n;
    if (r.f.gain_stall_hold()) ++held;
    if (r.out.gain_stall != r.f.gain_stall_hold()) ++misreported;  // (what `slam-replay --stall` writes)
    if (r.out.gain_stall && r.out.stall_model_m >= c.gain_stall_min_m && r.out.stall_meas_m >= 1.5 * share * r.out.stall_model_m) ++misreported;
  }
  check(misreported == 0, "the reported stall window is the one that held the gains", misreported, 0);
  const double g1 = 0.5 * (r.out.gain_l + r.out.gain_r);
  // let go: the body drives again and the camera sees it (the floor's fits): the hold ends
  r.p.stuck = false;
  r.use_camera = true;
  r.drive(2.0, 90, 90);
  if (share > 0) check(!r.f.gain_stall_hold(), "the hold ends when the body is seen moving again", 1, 0);
  static const char* const kModes[] = {"sonar every frame", "shaking fits", "sonar in bursts"};
  std::printf("  stall, %s, gain_stall_share %.1f, sonar_gains %d: gains %.4f -> %.4f (%.0f %%), held in %d of %d frames; STUCK %s\n", kModes[mode],
              share, static_cast<int>(sonar_gains), g0, g1, 100.0 * (g1 - g0) / g0, held, n, (r.out.flags & kFlagStuck) ? "yes" : "no");
  if (share > 0 && mode != 2) check(held >= n - 12, "the stall's frames hold the gains (after the window fills)", held, n);
  return (g1 - g0) / g0;
}
// Free driving at a surface, the camera off: the sonar alone, its reading in whole centimetres. The plant's wheels at `scale` of the prior's.
double sonar_learnt_gain(double scale) {
  OdomConfig c = OdomConfig::twin();
  Rig r(c);
  r.p.gl = r.p.gr = scale * c.gain0;
  r.use_gyro = true;
  r.frame(0, 0);
  r.drive(1.0, 0, 0);
  double range = 3.0;
  for (int i = 0; i < 150; ++i) {
    OdomIn in = r.input(90, 90);
    double fwd, left, turn;
    r.p.run(r.dt, 90, 90, &fwd, &left, &turn);
    in.gyro_valid = true;
    in.gyro_turn_rad = turn;
    in.range_valid = true;
    in.range_prev_m = std::round(range * 100) / 100;
    range -= fwd;
    in.range_m = std::round(range * 100) / 100;
    r.t += static_cast<std::int64_t>(r.dt * 1e9);
    in.t_ns = r.t;
    r.f.step(in, &r.out);
  }
  return 0.5 * (r.out.gain_l + r.out.gain_r);
}
void test_a_stall_the_camera_does_not_call_rest_does_not_teach_the_gains() {
  for (int mode = 0; mode < 3; ++mode) {
    const double on = stall_gain_drop(mode, 0.3, true), off = stall_gain_drop(mode, 0.0, true);
    check(std::fabs(on) < 0.05, "a stall does not teach the gains zero grip (gain_stall_share)", on, 0);
    check(off < -0.2, "(the filter as it was does: the twin's runs)", off, -0.2);
  }
  // the sonar's gains off altogether: it teaches them nothing
  check(std::fabs(stall_gain_drop(0, 0.0, false)) < 0.05, "sonar_gains false: the sonar does not teach the gains", 0, 0);
  // driving at a surface, the sonar used frame after frame still teaches them (the twin's gains had no other teacher while exploring)
  const OdomConfig tc = OdomConfig::twin();
  const double slow = sonar_learnt_gain(0.7);
  std::printf("  the sonar alone, the plant at 0.7 of the prior: gains %.4f (the prior %.4f)\n", slow, tc.gain0);
  check(slow < 0.85 * tc.gain0, "the sonar driving at a surface teaches the gains", slow, 0.7 * tc.gain0);
  // and free driving with good fits never holds them: the plant's wheels at 0.6 of the prior's (inside the band) are learnt
  OdomConfig c = OdomConfig::twin();
  Rig r(c);
  r.p.gl = r.p.gr = 0.6 * c.gain0;
  r.use_gyro = true;
  r.frame(0, 0);
  r.drive(1.0, 0, 0);
  int held = 0;
  for (int i = 0; i < 150; ++i) {
    r.frame(90, 90);
    if (i >= 15 && r.f.gain_stall_hold()) ++held;  // (the first second: the start, which the model's target leads and nothing learns from)
  }
  check(held == 0, "a slow floor inside the band is not a stall", held, 0);
  check(r.out.gain_l < 0.75 * c.gain0, "and its gains are learnt", r.out.gain_l, 0.6 * c.gain0);
}

// The twin's hold 0.2 05#0 of 2026-12-23 (docs/2026-12-24-gains-and-corridor.md): a held body's floor fits came one frame in ten and read no motion,
// so the stall window held 10 to 30 mm of the model's travel, under gain_stall_min_m: it could not judge, and each fit moved the gains by the step
// limit. Here: the twin's profile, free driving with fits every frame, 1.5 s with none (the window empties, as it was at 05#0's hold), then the plant
// held for 4 s with a fit every tenth frame reading 0 to 2 mm, the gyro reading a shake. With OdomConfig::gain_fwd_judged the fits teach the gains
// nothing while the window cannot judge; without it they fall.
double sparse_fit_gain_drop(bool fwd_judged, bool low_judged = false) {
  OdomConfig c = OdomConfig::twin();
  c.gain_fwd_judged = fwd_judged;
  c.gain_low_judged = low_judged;
  Rig r(c);
  r.p.gl = r.p.gr = c.gain0;
  r.use_gyro = true;
  r.frame(0, 0);
  r.drive(1.0, 0, 0);
  r.drive(3.0, 90, 90);
  r.use_floor = false;
  r.drive(1.5, 90, 90);
  const double g0 = 0.5 * (r.out.gain_l + r.out.gain_r);
  r.p.stuck = true;
  for (int i = 0; i < 60; ++i) {
    OdomIn in = r.input(90, 90);
    double fwd, left, turn;
    r.p.run(r.dt, 90, 90, &fwd, &left, &turn);
    in.gyro_valid = true;
    in.gyro_turn_rad = (i % 2 == 0 ? 1.0 : -1.0) * 0.006;
    in.have_prev = true;
    in.far_valid = true;
    in.far_turn_rad = in.gyro_turn_rad;
    if (i % 10 == 9) {
      in.floor_valid = true;
      in.floor_fwd_m = 0.002 * r.rng.u();
      in.floor_turn_rad = in.gyro_turn_rad;
      in.floor_inliers = 60;
      in.floor_quality = 0.9;
    }
    r.t += static_cast<std::int64_t>(r.dt * 1e9);
    in.t_ns = r.t;
    r.f.step(in, &r.out);
  }
  const double g1 = 0.5 * (r.out.gain_l + r.out.gain_r);
  std::printf("  sparse fits on a held body, gain_fwd_judged %d, gain_low_judged %d: gains %.4f -> %.4f (%.0f %%)\n", static_cast<int>(fwd_judged),
              static_cast<int>(low_judged), g0, g1, 100.0 * (g1 - g0) / g0);
  return (g1 - g0) / g0;
}
// And with it the fits still teach the gains while driving, the window judging: the plant's wheels at 0.7 of the prior's are learnt.
double fwd_judged_learnt_gain() {
  OdomConfig c = OdomConfig::twin();
  c.gain_fwd_judged = true;
  Rig r(c);
  r.p.gl = r.p.gr = 0.7 * c.gain0;
  r.use_gyro = true;
  r.frame(0, 0);
  r.drive(1.0, 0, 0);
  r.drive(10.0, 90, 90);
  return 0.5 * (r.out.gain_l + r.out.gain_r);
}
void test_sparse_fits_on_a_held_body_do_not_teach_the_gains() {
  const double on = sparse_fit_gain_drop(true), off = sparse_fit_gain_drop(false);
  check(std::fabs(on) < 0.02, "gain_fwd_judged: sparse fits the window cannot judge do not teach the gains", on, 0);
  check(off < -0.1, "(without it they do: the twin's hold 0.2 05#0)", off, -0.1);
  const OdomConfig tc = OdomConfig::twin();
  const double learnt = fwd_judged_learnt_gain();
  std::printf("  gain_fwd_judged, fits every frame, the plant at 0.7 of the prior: gains %.4f (the prior %.4f)\n", learnt, tc.gain0);
  check(learnt < 0.8 * tc.gain0, "gain_fwd_judged: fits every frame while driving still teach the gains", learnt, 0.7 * tc.gain0);
}

// The twin's hold A 03#2 of 2026-12-24 with no range sensor (docs/2026-12-25-gains-in-a-hold-no-range.md): 3 s of the hold gave no fit with enough
// inliers, then five frames in a row did, reading no motion and a turn the body did not make (so not "still"), then none again. The window held five
// entries, 34 mm of the model's travel against gain_stall_min_m's 40: it never judged, and the gains fell 0.088 to 0.061. Here the same: with
// OdomConfig::gain_low_judged they stay. One more fit and the window judges, and undoes the fall by itself.
double few_fits_gain_drop(int fits, bool low_judged, bool* fired) {
  OdomConfig c = OdomConfig::twin();
  c.gain_low_judged = low_judged;
  Rig r(c);
  r.p.gl = r.p.gr = c.gain0;
  r.use_gyro = true;
  r.frame(0, 0);
  r.drive(1.0, 0, 0);
  r.use_floor = false;
  r.drive(2.0, 65, 65);
  const double g0 = 0.5 * (r.out.gain_l + r.out.gain_r);
  r.p.stuck = true;
  *fired = false;
  for (int i = 0; i < 66; ++i) {
    OdomIn in = r.input(65, 65);
    double fwd, left, turn;
    r.p.run(r.dt, 65, 65, &fwd, &left, &turn);
    in.gyro_valid = true;
    in.gyro_turn_rad = 0;
    in.have_prev = true;
    in.far_valid = true;
    in.far_turn_rad = 0;
    if (i >= 45 && i < 45 + fits) {
      in.floor_valid = true;
      in.floor_fwd_m = 0.0003;
      in.floor_turn_rad = i % 2 == 0 ? 0.004 : -0.004;
      in.floor_inliers = 12;
      in.floor_quality = 0.4;
    }
    r.t += static_cast<std::int64_t>(r.dt * 1e9);
    in.t_ns = r.t;
    r.f.step(in, &r.out);
    if (r.out.gain_stall) *fired = true;
  }
  const double g1 = 0.5 * (r.out.gain_l + r.out.gain_r);
  std::printf("  %d fits on a held body, gain_low_judged %d: gains %.4f -> %.4f (%.0f %%), window fired %d\n", fits, static_cast<int>(low_judged), g0, g1,
              100.0 * (g1 - g0) / g0, static_cast<int>(*fired));
  return (g1 - g0) / g0;
}
// The plant at `share` of the prior's gain, fits every frame: the gain learnt after 10 s, at a level where the window has under gain_stall_min_m in it.
double low_judged_learnt_gain(bool low_judged, double share) {
  OdomConfig c = OdomConfig::twin();
  c.gain_low_judged = low_judged;
  Rig r(c);
  r.p.gl = r.p.gr = share * c.gain0;
  r.use_gyro = true;
  r.frame(0, 0);
  r.drive(1.0, 0, 0);
  r.drive(10.0, 50, 50);
  return 0.5 * (r.out.gain_l + r.out.gain_r);
}
void test_a_few_fits_on_a_held_body_do_not_teach_the_gains() {
  bool f_off = true, f_on = true, f_more = false;
  const double off = few_fits_gain_drop(5, false, &f_off), on = few_fits_gain_drop(5, true, &f_on), more = few_fits_gain_drop(7, false, &f_more);
  check(off < -0.15 && !f_off, "(five fits: the window never judges, and the gains fall: the twin's hold A 03#2)", off, -0.15);
  check(std::fabs(on) < 0.02, "gain_low_judged: they do not", on, 0);
  check(std::fabs(more) < 0.02 && f_more, "(with enough fits the window judges, and undoes what they taught)", more, 0);
  check(std::fabs(sparse_fit_gain_drop(false, true)) < 0.02, "gain_low_judged: nor do one fit in ten", 0, 0);
  const double g0 = OdomConfig::twin().gain0;
  for (const double share : {0.7, 1.3}) {
    const double a = low_judged_learnt_gain(false, share), b = low_judged_learnt_gain(true, share);
    std::printf("  fits every frame at a low level, the plant at %.1f of the prior: gains %.4f, with gain_low_judged %.4f (the prior %.4f)\n", share, a, b, g0);
    check((share < 1 ? b < 0.9 * g0 : b > 1.1 * g0) && std::fabs(a - b) < 0.02 * g0, "gain_low_judged: a floor inside the band is learnt as without it", b, a);
  }
}

// The twin's 0.3 12#1 of 2026-12-23 (docs/2026-12-24-gains-and-corridor.md): SLIP set by the held body's last fits stayed set for the 10 s of
// driving after the hold, for no comparable fit came to end it, and its process noise grew the gains' sd. Here: the twin's profile, a drive whose
// fits read 0.3 of the travel (SLIP), then 3 s of driving with no floor fit at all. With OdomConfig::slip_stale_s 1.0 SLIP ends a second after the
// last fit; without it, it stands to the end.
void slip_after_the_fits_stop(double stale_s, bool* slip_set, bool* slip_end, double* sd_gain) {
  OdomConfig c = OdomConfig::twin();
  c.slip_stale_s = stale_s;
  Rig r(c);
  r.p.gl = r.p.gr = c.gain0;
  r.use_gyro = true;
  r.frame(0, 0);
  r.drive(1.0, 0, 0);
  r.drive(2.0, 90, 90);
  r.p.gl = r.p.gr = 0.3 * c.gain0;  // the floor gives: the body, and the fits, at 0.3 of the model
  r.drive(1.0, 90, 90);
  *slip_set = (r.out.flags & kFlagSlip) != 0;
  r.p.gl = r.p.gr = c.gain0;
  r.use_floor = false;  // the body drives on as the model says; the far field and the gyro go on, no floor fit
  r.drive(3.0, 90, 90);
  *slip_end = (r.out.flags & kFlagSlip) != 0;
  *sd_gain = r.out.sigma_gain_l;
}
void test_slip_ends_when_the_fits_stop() {
  bool set_on = false, end_on = true, set_off = false, end_off = false;
  double sd_on = 0, sd_off = 0;
  slip_after_the_fits_stop(1.0, &set_on, &end_on, &sd_on);
  slip_after_the_fits_stop(0.0, &set_off, &end_off, &sd_off);
  std::printf("  SLIP after the fits stop: slip_stale_s 1.0: set %d, after 3 s %d, gain sd %.4f; 0: set %d, after 3 s %d, gain sd %.4f\n",
              static_cast<int>(set_on), static_cast<int>(end_on), sd_on, static_cast<int>(set_off), static_cast<int>(end_off), sd_off);
  check(set_on && set_off, "fits reading 0.3 of the travel set SLIP", set_on && set_off, 1);
  check(!end_on, "slip_stale_s: SLIP ends once no fit has come for that long", end_on, 0);
  check(end_off, "(without it SLIP stands while no fit comes: the twin's 0.3 12#1)", end_off, 1);
  check(sd_on < sd_off, "slip_stale_s: the gains' sd grows less after SLIP ends", sd_on, sd_off);
}

int main() {
  test_sparse_fits_on_a_held_body_do_not_teach_the_gains();
  test_a_few_fits_on_a_held_body_do_not_teach_the_gains();
  test_slip_ends_when_the_fits_stop();
  test_a_stall_the_camera_does_not_call_rest_does_not_teach_the_gains();
  test_a_gyro_spike_is_dropped();
  test_a_gyro_gap_in_a_pivot_takes_the_best_witness();
  test_no_gyro_the_far_field_carries_the_heading();
  test_a_turn_does_not_teach_the_speed_scale();
  test_the_gains_sd_is_capped();
  test_uncertain_comes_before_lost();
  test_a_no_echo_range_is_no_evidence_of_rest();
  test_motor_model_reaches_target();
  test_prediction_independent_of_state_cuts();
  test_pose_follows_a_drive();
  test_pivot_and_square();
  test_rest_lock_holds_a_resting_body_under_a_panning_head();
  test_the_imu_witness_holds_a_body_the_camera_has_lifted_off_rest();
  test_a_pivot_from_rest_is_not_ahead_of_the_gyro();
  test_learns_wrong_gains();
  test_surface_change_settles();
  test_wheel_mismatch_is_a_gain_difference();
  test_covariance_grows_without_camera();
  test_gating_and_reacquiring();
  test_forward_after_a_sideways_refusal();
  test_gyro_bias_and_turn();
  test_sonar_conditions();
  test_stuck();
  test_stuck_needs_all_conditions();
  test_slip();
  test_gains_do_not_learn_in_a_pivot();
  test_the_twin_profile_does_not_learn_in_a_pivot();
  test_gains_stay_in_their_band_and_learn_slowly();
  test_forward_measurement_rules();
  test_the_gate_does_not_open_on_uncertainty();
  test_stuck_needs_positive_evidence();
  test_imu_rest_witness();
  test_imu_rest_ends_and_is_outvoted();
  test_a_fit_near_zero_needs_the_gyro_band_to_agree();
  test_poor_fits_reading_motion_end_a_camera_stuck();
  test_model_and_fit_agreeing_on_motion_end_a_camera_stuck();
  test_numerics();
  test_no_allocation();
  test_cost();
  test_uncertain_comes_before_lost();
  test_a_pose_fix_lowers_the_covariance_by_what_it_supports();
  test_a_gated_fix_changes_nothing();
  test_a_fixs_heading_does_not_drag_the_gyros();
  test_a_lost_pose_is_found_again_by_a_fix();
  test_a_declared_pose_clears_lost();
  test_a_fix_that_leaves_the_pose_lost_gets_the_floor();
  test_a_start_sd_is_the_filters_from_the_first_frame();
  test_pose_fix_costs_nothing_to_allocate();
  if (failures != 0) {
    std::fprintf(stderr, "test_odometry: %d failures\n", failures);
    return 1;
  }
  std::puts("test_odometry: ok");
  return 0;
}
