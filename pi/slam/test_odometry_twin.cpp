// The odometry filter on drives of the simulated twin and on a real stuck clip, against the truth.
//
// pi/slam/testdata/twin/NAME holds a short cut of a scenario of sim/slam_drive.py (the real chain: the
// twin's MJPEG stream and its simulated firmware on the bus, roverd, roverslam's recorder), and the
// twin's true pose track beside it (truth.csv, keyed by the frame's boot-clock ns). `make slam-twin-data`
// regenerates them. The library is run over each by replay_recording, the path of slam-replay, and the
// filter's pose is compared with the truth in the frame of the first frame:
//   * position error: the largest over the clip, per metre driven (the clip's true path);
//   * heading error at the end, per radian turned (when the clip turns);
//   * STUCK: raised against the kerb and on the real wheels-up clip, never raised on a free drive;
//   * at the carpet's edge: the time the motor model's speed takes to come within 20 % of the true speed.
// The bounds are the measured values with margin (docs/2026-12-06-slam-odometry-twin.md); the clips are
// the data they were tuned on (the filter's noise values came from the same scenarios), so they say that
// the filter does not regress, not that it generalises. The twin's camera: height 0.267 m (the front end
// reads the twin's floor 4.5 % long at the modelled 0.28 m), calibrated.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

#include "replay.hpp"
#if defined(ROVERSLAM_HAVE_TURBOJPEG)
#include "tj_decoder.hpp"
#endif
#if defined(ROVERSLAM_HAVE_LIBJPEG)
#include "jpeg_decoder.hpp"
#endif

#ifndef ROVERSLAM_TESTDATA_DIR
#error "ROVERSLAM_TESTDATA_DIR"
#endif

namespace {

using namespace rover::slam;

int failures = 0;
void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %.6g, want %.6g)\n", what, got, want);
    ++failures;
  }
}

struct Pose {
  double x = 0, y = 0, yaw = 0;
};

// truth.csv: boot_ns,sim_t,x,y,yaw,pan_deg,left_pwm,right_pwm
bool load_truth(const std::string& path, std::unordered_map<std::int64_t, Pose>* out) {
  std::ifstream f(path);
  if (!f) return false;
  std::string line;
  std::getline(f, line);  // header
  while (std::getline(f, line)) {
    std::stringstream ss(line);
    std::string c;
    std::vector<std::string> v;
    while (std::getline(ss, c, ',')) v.push_back(c);
    if (v.size() < 5) continue;
    Pose p;
    p.x = std::strtod(v[2].c_str(), nullptr);
    p.y = std::strtod(v[3].c_str(), nullptr);
    p.yaw = std::strtod(v[4].c_str(), nullptr);
    (*out)[std::strtoll(v[0].c_str(), nullptr, 10)] = p;
  }
  return !out->empty();
}

double wrap(double a) {
  while (a > M_PI) a -= 2 * M_PI;
  while (a <= -M_PI) a += 2 * M_PI;
  return a;
}

struct Score {
  int frames = 0;
  double path_m = 0, turn_rad = 0;
  double max_pos_mm = 0, end_pos_mm = 0, end_heading_deg = 0;
  bool stuck_raised = false;
  int stuck_events = 0, slip_events = 0;
  double settle_s = -1;  // carpet edge only
  double cost_us_mean = 0;
};

const std::string& data_dir() {
  static const std::string d = [] {
    const char* env = std::getenv("ROVERSLAM_TESTDATA");
    return std::string(env != nullptr ? env : ROVERSLAM_TESTDATA_DIR);
  }();
  return d;
}

bool run_clip(GreyDecoder* dec, const std::string& dir, bool twin, std::vector<FrameResult>* res, bool drop_floor_on_pan = false) {
  ReplayOptions opt;
  opt.decoder = dec;
  opt.threads = 2;
  if (twin) {
    // These clips were recorded without the gyro (imu_status=off in each meta.txt), so the profile is the gyro-less one: the twin's settings
    // with the gain rules off (OdomConfig::twin_gyroless). The bounds below are those of the filter as it was; the live twin, which has the gyro,
    // runs OdomConfig::twin() with the rules on (test_odometry.cpp: a pivot does not move the gains).
    opt.core.odom = OdomConfig::twin_gyroless();
    opt.core.twin_profile = true;  // (no head pitch, no rolling shutter in the twin's gyro and frames)
    opt.core.odom.drop_floor_on_pan = drop_floor_on_pan;
    // The sweeping clips were made with a pan servo of gain 5 (sim/rover_twin.py --pan-kp): the image shows the pan
    // 40 ms after State's (far-field turn minus the pan's change: 0.40 deg rms there, 1.1 at lag 0).
    if (dir.find("_sweep") != std::string::npos) opt.core.pan_lag_ns = 40000000;
    opt.core.camera.height_m = 0.267;
    opt.core.camera.calibrated = true;
  }
  VectorSink keep;
  const ReplayResult r = replay_recording(dir, opt, &keep);
  if (!r.ok) {
    std::fprintf(stderr, "FAIL: replay of %s: %s\n", dir.c_str(), r.error.c_str());
    ++failures;
    return false;
  }
  *res = keep.results;
  return !res->empty();
}

Score score(const std::vector<FrameResult>& res, const std::unordered_map<std::int64_t, Pose>& truth) {
  Score s;
  const Pose* p0 = nullptr;
  Pose prev;
  bool have_prev = false;
  double c0 = 1, s0 = 0;
  for (const FrameResult& f : res) {
    const auto it = truth.find(f.t_ns);
    if (it == truth.end() || !f.odom.valid) continue;
    const Pose& t = it->second;
    if (p0 == nullptr) {
      p0 = &it->second;
      c0 = std::cos(-t.yaw);
      s0 = std::sin(-t.yaw);
    }
    const double tx = t.x - p0->x, ty = t.y - p0->y;
    const double bx = c0 * tx - s0 * ty, by = s0 * tx + c0 * ty;  // the truth in the first frame's axes
    const double th = t.yaw - p0->yaw;
    if (have_prev) {
      s.path_m += std::hypot(t.x - prev.x, t.y - prev.y);
      s.turn_rad += std::fabs(t.yaw - prev.yaw);
    }
    prev = t;
    have_prev = true;
    const double ex = f.odom.x - bx, ey = f.odom.y - by;
    s.max_pos_mm = std::max(s.max_pos_mm, 1000 * std::hypot(ex, ey));
    s.end_pos_mm = 1000 * std::hypot(ex, ey);
    s.end_heading_deg = wrap(f.odom.heading - th) * 180.0 / M_PI;
    ++s.frames;
    if (f.odom.events & kEventStuckBegin) ++s.stuck_events;
    if (f.odom.events & kEventSlipBegin) ++s.slip_events;
    if (f.odom.flags & kFlagStuck) s.stuck_raised = true;
  }
  return s;
}

// The time from the truth's speed falling to under 70 % of its earlier level to the model's speed being
// within 20 % of the truth's, and staying so to the end.
double settle_time(const std::vector<FrameResult>& res, const std::unordered_map<std::int64_t, Pose>& truth) {
  const std::size_t n = res.size();
  std::vector<double> tv(n, 0.0), tt(n, 0.0);
  for (std::size_t i = 0; i < n; ++i) {
    tt[i] = static_cast<double>(res[i].t_ns) * 1e-9;
    if (i < 7) continue;
    const auto a = truth.find(res[i - 7].t_ns), b = truth.find(res[i].t_ns);
    if (a == truth.end() || b == truth.end()) continue;
    const double dt = tt[i] - tt[i - 7];
    tv[i] = dt > 0 ? std::hypot(b->second.x - a->second.x, b->second.y - a->second.y) / dt : 0.0;  // over 7 frames
  }
  double top = 0;
  std::size_t edge = n;
  for (std::size_t i = 8; i < n; ++i) {
    top = std::max(top, tv[i]);
    if (top > 0.12 && tv[i] < 0.7 * top && edge == n) edge = i;
  }
  if (edge == n) return -1;
  std::size_t settled = n;
  for (std::size_t i = edge; i < n; ++i) {
    const bool close = std::fabs(res[i].odom.model_v - tv[i]) < 0.2 * std::max(tv[i], 0.05);
    if (close && settled == n) settled = i;
    if (!close) settled = n;
  }
  if (settled == n) return 1e9;
  return tt[settled] - tt[edge];
}

struct Case {
  const char* name;
  double max_pos_mm_per_m;   // bound on the largest position error, per metre driven
  double end_deg_per_rad;    // bound on |heading error| at the end, degrees per radian turned (0: not asserted)
  double max_heading_deg;    // bound on |heading error| at the end when the clip does not turn
  bool expect_stuck;
  double settle_max_s;       // carpet's edge: the model's speed within 20 % of the truth's after this long (0: not asserted)
};

// Bounds: the measured values (docs/2026-12-06-slam-odometry-twin.md) with margin.
const Case kCases[] = {
    // measured: 25 mm/m, -0.19 deg
    {"line_bare", 40, 0, 1.0, false, 0},
    // 63 mm/m, 0.39 deg: the front end reads this floor 3 % short
    {"line_hard", 100, 0, 1.5, false, 0},
    // 121 mm/m, -0.23 deg: the front end reads this floor 8 % short at 0.1 m/s, and the gains start from the prior
    {"line_carpet", 180, 0, 1.5, false, 0},
    // 21 mm/m, 0.14 deg: the right wheel 8 % weak; the truth turned 19 deg over the full line, the cut 3 deg
    {"mismatch_line", 35, 0, 1.0, false, 0},
    // 34 mm/m; STUCK raised once
    {"kerb", 55, 0, 1.0, true, 0},
    // 29 mm/m, -0.56 deg; the model's speed within 20 % of the truth's 1.1 s after the speed fell
    {"edge_cross", 45, 0, 1.5, false, 2.8},
    // a 90 degree pivot: 8 mm/m and 0.24 deg/rad; 39 mm/m and 0.53 deg/rad; 20 mm/m and 2.0 deg/rad
    {"corner_bare", 15, 1.5, 0, false, 0},
    {"corner_carpet", 60, 1.5, 0, false, 0},
    {"corner_hard", 35, 4.0, 0, false, 0},
    // the same lines with the head sweeping +-20 degrees at 80 deg/s through the drive: the floor fit is a body
    // measurement with the head's turn taken out. Measured: 14.5 mm/m, 0.02 deg; 27.9 mm/m, -0.31 deg; 28.8 mm/m,
    // 0.92 deg (with the floor fit dropped while the head turns: 193, 203 and 558 mm/m). The bounds are the still
    // clips' (the bounds above), which these are well inside.
    {"line_bare_sweep", 40, 0, 1.0, false, 0},
    {"line_hard_sweep", 100, 0, 1.5, false, 0},
    {"line_carpet_sweep", 180, 0, 1.5, false, 0},
};

}  // namespace

int main() {
#if defined(ROVERSLAM_HAVE_TURBOJPEG)
  TjDecoder dec;
  if (!dec.ok()) {
    std::fputs("test_odometry_twin: turbojpeg unusable\n", stderr);
    return 1;
  }
#else
  LibjpegDecoder dec;
#endif
  std::printf("%-14s %6s %7s %8s %8s %9s %6s %6s %7s\n", "clip", "frames", "path_m", "max_mm", "mm/m", "end_deg", "stuck", "slip", "settle");
  for (const Case& c : kCases) {
    std::unordered_map<std::int64_t, Pose> truth;
    const std::string dir = data_dir() + "/twin/" + c.name;
    if (!load_truth(dir + "/truth.csv", &truth)) {
      std::fprintf(stderr, "FAIL: no truth for %s\n", c.name);
      ++failures;
      continue;
    }
    std::vector<FrameResult> res;
    if (!run_clip(&dec, dir, true, &res)) continue;
    const Score s = score(res, truth);
    const double settle = std::string(c.name) == "edge_cross" ? settle_time(res, truth) : -1;
    std::printf("%-14s %6d %7.3f %8.1f %8.1f %9.2f %6d %6d %7.2f\n", c.name, s.frames, s.path_m, s.max_pos_mm,
                s.path_m > 0.05 ? s.max_pos_mm / s.path_m : 0.0, s.end_heading_deg, s.stuck_events, s.slip_events, settle);
    check(s.frames > 20, "the clip has frames with truth", s.frames, 20);
    if (c.max_pos_mm_per_m > 0 && s.path_m > 0.05)
      check(s.max_pos_mm / s.path_m <= c.max_pos_mm_per_m, "position error per metre within its bound", s.max_pos_mm / s.path_m, c.max_pos_mm_per_m);
    if (c.end_deg_per_rad > 0 && s.turn_rad > 0.3)
      check(std::fabs(s.end_heading_deg) / s.turn_rad <= c.end_deg_per_rad, "heading error per radian turned within its bound",
            std::fabs(s.end_heading_deg) / s.turn_rad, c.end_deg_per_rad);
    if (c.max_heading_deg > 0) check(std::fabs(s.end_heading_deg) <= c.max_heading_deg, "end heading within its bound", s.end_heading_deg, c.max_heading_deg);
    if (c.expect_stuck) check(s.stuck_events == 1 && s.stuck_raised, "STUCK raised once against the kerb", s.stuck_events, 1);
    else check(s.stuck_events == 0 && !s.stuck_raised, "no STUCK on a free drive", s.stuck_events, 0);
    if (c.settle_max_s > 0) check(settle >= 0 && settle <= c.settle_max_s, "the gains follow the carpet's edge in time", settle, c.settle_max_s);
    // The sweeping clips again with the floor fit dropped while the head turns (the filter before the pan
    // correction): printed for comparison, not bounded.
    if (std::string(c.name).find("_sweep") != std::string::npos) {
      std::vector<FrameResult> old;
      if (run_clip(&dec, dir, true, &old, true)) {
        const Score o = score(old, truth);
        std::printf("%-14s %6d %7.3f %8.1f %8.1f %9.2f %6d %6d   (floor fit dropped while the head turns)\n", c.name, o.frames, o.path_m,
                    o.max_pos_mm, o.path_m > 0.05 ? o.max_pos_mm / o.path_m : 0.0, o.end_heading_deg, o.stuck_events, o.slip_events);
      }
    }
  }

  // The real clip: the rover on a stand, wheels driven at PWM 45-90 against nothing (wheels-up-03, 2 s).
  {
    std::vector<FrameResult> res;
    if (run_clip(&dec, data_dir() + "/wheels-up-stuck", false, &res)) {
      int events = 0;
      bool flagged = false;
      double gain_move = 0;
      for (const FrameResult& f : res) {
        if (f.odom.events & kEventStuckBegin) ++events;
        if (f.odom.flags & kFlagStuck) flagged = true;
        gain_move = std::max(gain_move, std::fabs(f.odom.gain_l - 0.07));
      }
      std::printf("%-14s %6zu  STUCK events %d  gain moved by at most %.4f\n", "wheels-up", res.size(), events, gain_move);
      check(events == 1 && flagged, "STUCK is raised once on the real wheels-up clip", events, 1);
      check(gain_move < 0.005, "and the gains are not taught zero grip by it", gain_move, 0.005);
    }
  }

  if (failures != 0) {
    std::fprintf(stderr, "test_odometry_twin: %d failures\n", failures);
    return 1;
  }
  std::puts("test_odometry_twin: ok");
  return 0;
}
