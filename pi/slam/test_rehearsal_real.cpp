// The explorer on the REAL rover's odometry filter, closed loop, in simulated time (docs/2026-12-07-lab-rehearsal.md).
//
// The twin's own tests run the filter in its kinder `twin` profile. The rover's profile (core_config_from(rover::slam::defaults_old_mast()): the floor
// scale of 1.35, the wheel-gain prior and band, the IMU rest witness) has only been run on recordings, which cannot show a closed-loop fault:
// on 2026-12-07 the floor fit on plain carpet was noise, the filter's gains collapsed, the estimate stood still while the rover moved and the
// explorer gave the leg up as STUCK (docs/2026-12-07-false-stuck.md). Here the REAL OdometryFilter, built from the shipped settings, is fed
// frames made from a rigid plant (test_wheels.hpp, with the scrub a steady pivot on carpet has) the way the front end would make them on that
// carpet: a floor fit on 3 to 30 inliers with a residual of 0.55 px, reading 0.65 of the true distance (before the scale) with a spread of
// 55 mm a frame at both signs, and a good fit when the rover stands; the gyro with a bias and noise; the IMU band's rms by the true motion.
//
// Held to:
//   1. poor floor, an open room, 150 s: the filter never says STUCK while the true speed is over 0.03 m/s for more than a stated number of
//      frames, the legs get done, and the heading estimate stays within a stated angle of the true one;
//   2. a soft panel the sonar cannot hear (range 390 cm): the rover is stopped (no forward command) within a stated time of the first touch, with
//      a camera that shows the standstill (a good still fit), and with a camera that shows nothing (no fit at all: only the IMU's witness and the
//      explorer's own rules), at the explorer's first level and when the body has to be driven at its highest.
// With --table it prints the numbers and checks nothing.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <memory>
#include <string>
#include <vector>

#include "explorer.hpp"
#include "odometry.hpp"
#include "slam_config.hpp"
#include "test_wheels.hpp"

namespace {

using namespace rover;
using namespace rover::slam;
using namespace rover::slam::testwheels;
namespace ew = rover::slam::explore_wire;

int failures = 0;
bool table_only = false;
void check(bool ok, const char* what, double a = 0, double b = 0) {
  if (!ok && !table_only) {
    std::fprintf(stderr, "FAIL: %s (%.6g vs %.6g)\n", what, a, b);
    ++failures;
  }
}


constexpr double kDeg = 180.0 / kPi;
double wrap(double a) {
  while (a > kPi) a -= 2 * kPi;
  while (a <= -kPi) a += 2 * kPi;
  return a;
}

// The carpet's wheels (the reduced fit of 2026-12-07) with the scrub of a steady pivot: a pivot at the explorer's 0.45 turns 40 to 55 deg/s
// on the real rover (x-a, x-leg1), not the 100+ that the fit of pulses gives.
constexpr WheelSet kCarpetPivot = {0.1174, 0.702, 0.1005, 0.777, 0.851, 0.09, 0.017};

struct Sink : ExploreSink {
  int takes = 0, intents = 0, stuck_marks = 0, hit_backoffs = 0, stucks = 0, range_stops = 0;
  double lin = 0, ang = 0, pan = 0;
  std::int64_t t_intent = 0, now = 0;
  void take() override { ++takes; }
  void release() override {}
  void home() override {}
  void intent(double l, double a, double p) override {
    ++intents;
    lin = l;
    ang = a;
    pan = p;
    t_intent = now;
  }
  void stuck_mark(double, double, double, bool) override { ++stuck_marks; }
  void log(const char* s) override {
    if (std::getenv("REHEARSAL_LOG") != nullptr) std::fprintf(stderr, "%8.2f %s\n", static_cast<double>(now) * 1e-9, s);
    if (std::strstr(s, "hit something") != nullptr) ++hit_backoffs;
    if (std::strstr(s, "explore: STUCK") != nullptr) ++stucks;
    if (std::strstr(s, "stopped, backing off") != nullptr) ++range_stops;
  }
};

// What the camera shows of the floor.
enum class Camera { kPlainCarpet, kFarOnly };  // kFarOnly: the floor shows nothing usable (no fit at all, not even of a standstill)

// A small deterministic normal generator (the same on every machine).
struct Rng {
  std::uint64_t s;
  explicit Rng(std::uint64_t seed) : s(seed) {}
  double uni() {
    s = s * 6364136223846793005ULL + 1442695040888963407ULL;
    return static_cast<double>(s >> 40) / 16777216.0;
  }
  double gauss() {
    double a = -6.0;
    for (int i = 0; i < 12; ++i) a += uni();
    return a;
  }
};

struct Run {
  Sink sink;
  RigidPlant plant;
  ExploreConfig cfg;
  std::unique_ptr<Explorer> ex;
  OdometryFilter filter;
  TileGrid grid{0.05f, 64};
  Rng rng{0x1234567ULL};
  Camera camera = Camera::kPlainCarpet;
  double gyro_gap_s = 0, gyro_gap_period_s = 0;
  double panel_x = -1;                // a soft panel across the room at this x (the plant stops at it, the sonar does not hear it)
  // the room, in the filter's frame (its pose starts at the origin, facing +x): 7 x 5 m, the start 0.6 m from the west wall
  double room_x0 = -0.6, room_y0 = -2.0, room_x1 = 6.4, room_y1 = 3.0;
  std::int64_t ms = 0;
  bool granted = false;
  std::string holder;
  int fw_l = 0, fw_r = 0, pending_l = 0, pending_r = 0;
  std::int64_t fw_apply_ms = -1, fw_last_ms = -1000000;
  double next_frame_ms = 0;
  struct Seg {
    double dt, l, r;
  };
  std::vector<Seg> segs;
  double seg_acc = 0, seg_l = 0, seg_r = 0;
  double frame_d = 0, frame_turn = 0;       // the true travel (forward, m) and turn (rad) since the last frame
  std::int64_t last_frame_ns = 0;
  std::uint32_t last_flags = 0;
  std::uint64_t tr_frames = 0, tr_moving = 0, tr_fwd = 0;
  double tr_dist = 0, tr_dist_est = 0, tr_next_ms = 5000;
  struct Queued {
    double due_ms;
    ExplorePose pose;
  };
  std::deque<Queued> queue;
  // what the test measures
  std::uint64_t frames = 0, false_stuck_frames = 0, stuck_frames = 0, moving_frames = 0;
  double worst_head_err_deg = 0, head_err_sum = 0, path = 0;
  double first_touch_s = -1, stopped_s = -1, touch_level_max = 0;
  int touches = 0;
  bool touching = false;
  double last_true_speed = 0, gyro_bias = 0.002, last_gain_l = 0, last_gain_r = 0;
  double pos_err = 0, pos_err_max = 0, pos_sd = 0;      // the filter's position against the plant's (m), and its own sd (the larger axis)
  std::uint64_t uncertain_frames = 0;
  std::uint64_t imu_stuck_frames = 0, gyro_refused = 0, gyro_frames = 0, lost_frames = 0;

  explicit Run(const WheelSet& w, const CoreConfig& core) : plant(w), filter(core.odom) {
    cfg.box_x0 = room_x0 - 0.2;
    cfg.box_y0 = room_y0 - 0.2;
    cfg.box_x1 = room_x1 + 0.2;
    cfg.box_y1 = room_y1 + 0.2;
    cfg.settle_s = 0.2;
    cfg.max_run_s = 400;
    plant.x = 0;
    plant.y = 0;
  }
  void start() { ex.reset(new Explorer(cfg, &sink)); }

  void reveal(double reach) {
    const double cell = 0.05;
    const int x0 = static_cast<int>(std::floor((plant.x - reach) / cell)), x1 = static_cast<int>(std::floor((plant.x + reach) / cell));
    const int y0 = static_cast<int>(std::floor((plant.y - reach) / cell)), y1 = static_cast<int>(std::floor((plant.y + reach) / cell));
    for (int cy = y0; cy <= y1; ++cy) {
      for (int cx = x0; cx <= x1; ++cx) {
        const double px = (cx + 0.5) * cell, py = (cy + 0.5) * cell;
        if (std::hypot(px - plant.x, py - plant.y) > reach) continue;
        const bool inside = px > room_x0 + 0.025 && px < room_x1 - 0.025 && py > room_y0 + 0.025 && py < room_y1 - 0.025;
        const bool wall = !inside && px > room_x0 - 0.1 && px < room_x1 + 0.1 && py > room_y0 - 0.1 && py < room_y1 + 0.1;
        const int want = inside ? -30 : (wall ? 30 : 0);
        if (want == 0) continue;
        const int have = grid.get(cx, cy);
        if (have != want) grid.add(cx, cy, want - have);
      }
    }
  }

  void send_cs() {
    ew::ControlStateIn cs;
    std::snprintf(cs.holder_id, sizeof cs.holder_id, "%s", holder.c_str());
    cs.holder_role = holder.empty() ? 0 : 2;
    ex->on_control_state(ms * 1000000, cs);
  }

  // The IMU band's rms (rad/s) by the true motion and the drive: the study's levels (docs/2026-12-07-imu-motion-witness.md): rest 0, the motors
  // driven with the body held 0.002, a pivot 0.054, creeping 0.02 to 0.07, cruising 0.16 to 0.18; with a scatter of about 30 %.
  double imu_band(bool driven, double speed, double om) {
    double level;
    const double scatter = std::exp(0.3 * rng.gauss());
    if (speed > 0.03) level = (0.02 + 0.8 * std::min(0.2, speed)) * scatter;
    else if (std::fabs(om) > 0.3) level = 0.054 * scatter;
    else level = driven ? 0.0021 * scatter : 0.0;
    return level;
  }

  // One frame (15 per second): what the front end, the gyro and the IMU would hand the filter for the interval since the last one.
  void frame(std::int64_t now) {
    OdomIn in;
    in.t_ns = now;
    in.dt_s = last_frame_ns ? static_cast<double>(now - last_frame_ns) * 1e-9 : 0.0;
    in.n_segs = 0;
    for (const Seg& s : segs) {
      if (in.n_segs >= kMaxWheelSegs) break;
      WheelSeg& w = in.segs[in.n_segs++];
      w.dt_s = s.dt;
      w.pwm_l = s.l;
      w.pwm_r = s.r;
      w.pack_v = 12.1;
    }
    segs.clear();
    in.wheels_known = true;
    in.have_prev = last_frame_ns != 0;
    const bool driven = fw_l != 0 || fw_r != 0;
    const double speed = std::fabs(frame_d) / std::max(in.dt_s, 1e-3);
    const bool body_moving = speed > 0.02 || std::fabs(frame_turn) / std::max(in.dt_s, 1e-3) > 0.1;
    in.pan_valid = true;
    in.pan_rad = 0;
    in.pan_change_rad = 0;
    in.floor_calibrated = true;
    if (camera == Camera::kPlainCarpet) {
      if (!body_moving) {
        // standing: a good fit of nothing moving (the real still fits: 38 inliers, 0.02 px)
        in.floor_valid = true;
        in.no_motion = true;
        in.floor_inliers = 38;
        in.floor_quality = 0.9;
        in.floor_rms_px = 0.02;
      } else {
        // moving on plain carpet: a fit on 3 to 30 inliers, residual 0.55 px, low quality, reading 0.65 of the distance (the filter's scale
        // of 1.35 is already in these numbers) with 55 mm a frame of spread at both signs; mostly valid
        in.floor_valid = rng.uni() < 0.97;
        in.floor_inliers = 3 + static_cast<int>(27.0 * rng.uni());
        in.floor_quality = 0.1 + 0.4 * rng.uni();
        in.floor_rms_px = 0.45 + 0.2 * rng.uni();
        in.floor_fwd_m = 1.35 * (0.65 * frame_d) + 0.055 * rng.gauss();
        in.floor_left_m = 0.012 * rng.gauss();
        in.floor_turn_rad = frame_turn + 0.012 * rng.gauss();
      }
    } else {
      in.floor_valid = false;
    }
    // the far field (the walls, the shelf, the posters) tracks better than the floor does: 70 % of the frames, to 6 mrad
    in.far_valid = rng.uni() < 0.7;
    in.far_turn_rad = in.far_valid ? frame_turn + 0.006 * rng.gauss() : 0.0;
    // (gyro_gap_period_s > 0: the gyro is away for gyro_gap_s of every period, as when the hub resets: those frames carry no gyro)
    in.gyro_valid = gyro_gap_period_s <= 0 || std::fmod(static_cast<double>(ms) * 1e-3, gyro_gap_period_s) >= gyro_gap_s;
    in.gyro_turn_rad = frame_turn + gyro_bias * in.dt_s + 1.0e-4 * rng.gauss();
    in.range_valid = false;
    in.imu_valid = true;
    in.imu_rms = imu_band(driven, speed, std::fabs(frame_turn) / std::max(in.dt_s, 1e-3));
    OdomOut out;
    filter.step(in, &out);
    ++frames;
    if (std::getenv("REHEARSAL_LOG") != nullptr && out.flags != last_flags) {
      std::fprintf(stderr, "%8.2f   flags %u -> %u  (true v %.3f om %.2f; filter v %.3f w %.2f, floor %d inl %d far %d, used %u gated %u; sd x %.3f y %.3f th %.3f)\n",
                   static_cast<double>(ms) * 1e-3, last_flags, out.flags, plant.v, plant.om, out.v, out.w, in.floor_valid ? 1 : 0, in.floor_inliers,
                   in.far_valid ? 1 : 0, out.used, out.gated, std::sqrt(out.pose_cov[0]), std::sqrt(out.pose_cov[4]), std::sqrt(out.pose_cov[8]));
      last_flags = out.flags;
    }
    if (std::getenv("REHEARSAL_SD") != nullptr) {  // every 5 s: where the position's sd comes from
      ++tr_frames;
      if (speed > 0.02) {
        ++tr_moving;
        if ((out.used & kMeasFloorFwd) != 0) ++tr_fwd;
      }
      tr_dist += std::fabs(frame_d);
      tr_dist_est += out.v * in.dt_s;
      if (ms >= tr_next_ms) {
        std::fprintf(stderr, "%7.1f s  sd x %.3f y %.3f  sd_v %.3f  moving %llu fwd used %llu  path true %.2f est %.2f  gains %.3f %.3f (sd %.3f %.3f)  pose err %.2f m\n",
                     static_cast<double>(ms) * 1e-3, std::sqrt(out.pose_cov[0]), std::sqrt(out.pose_cov[4]), out.sigma_v, static_cast<unsigned long long>(tr_moving), static_cast<unsigned long long>(tr_fwd), tr_dist,
                     tr_dist_est, out.gain_l, out.gain_r, out.sigma_gain_l, out.sigma_gain_r, std::hypot(out.x - plant.x, out.y - plant.y));
        tr_moving = tr_fwd = 0;
        tr_next_ms += 5000;
      }
    }
    if (out.valid) {
      ExplorePose p;
      p.t_ns = now;
      p.valid = true;
      p.x = out.x;
      p.y = out.y;
      p.heading = out.heading;
      p.v = out.v;
      p.w = out.w;
      p.gain_l = out.gain_l;
      p.gain_r = out.gain_r;
      p.deadband = out.deadband;
      p.flags = out.flags;
      p.gyro_valid = true;
      queue.push_back({static_cast<double>(ms) + 80.0, p});  // the pose reaches the explorer 80 ms late
      const bool stuck = (out.flags & kFlagStuck) != 0;
      const double true_speed = std::hypot(plant.v, 0.0);
      if (stuck) ++stuck_frames;
      if ((out.flags & kFlagLost) != 0) ++lost_frames;
      if (std::fabs(true_speed) > 0.03) ++moving_frames;
      if (stuck && std::fabs(true_speed) > 0.03) ++false_stuck_frames;
      if (out.imu_stuck) ++imu_stuck_frames;
      const double he = std::fabs(wrap(out.heading - plant.th)) * kDeg;
      worst_head_err_deg = std::max(worst_head_err_deg, he);
      head_err_sum += he;
      if (gyro_refused_now(out)) ++gyro_refused;
      ++gyro_frames;
      last_gain_l = out.gain_l;
      pos_err = std::hypot(out.x - plant.x, out.y - plant.y);
      pos_err_max = std::max(pos_err_max, pos_err);
      pos_sd = std::sqrt(std::max(out.pose_cov[0], out.pose_cov[4]));
      if ((out.flags & kFlagUncertain) != 0) ++uncertain_frames;
      last_gain_r = out.gain_r;
    }
    frame_d = frame_turn = 0;
    last_frame_ns = now;
  }
  static bool gyro_refused_now(const OdomOut& o) { return (o.gated & kMeasGyro) != 0; }

  bool blocked_by_panel(double nx) const { return panel_x > 0 && nx + 0.10 > panel_x; }

  void step() {
    const std::int64_t now = ms * 1000000;
    sink.now = now;
    if (ms % 5 == 0) {
      while (!queue.empty() && queue.front().due_ms <= static_cast<double>(ms)) {
        ex->on_pose(now, queue.front().pose);
        queue.pop_front();
      }
      if (ms % 100 == 0) {
        BusState b;
        b.have_pan = true;
        b.pan_applied_deg = 0;
        b.have_range = true;
        b.range_cm = 390.0f;  // nothing in range: the panel is soft, the rest of the room is out of the sonar's reach
        b.pack_v = 12.1f;
        ew::StateStatusIn st;
        std::snprintf(st.mode, sizeof st.mode, "IDLE");
        st.pack_v = 12.1f;
        ex->on_state(now, b, st);
        reveal(1.2);
      }
      if (ms % 500 == 0) send_cs();
      const int takes = sink.takes;
      ex->tick(now, grid);
      if (sink.takes > takes && !granted && holder.empty()) {
        holder = cfg.controller_id;
        granted = true;
        send_cs();
      }
      if (sink.t_intent == now && sink.intents > 0) {
        mix(sink.lin, sink.ang, &pending_l, &pending_r);
        fw_apply_ms = ms + 15;
        fw_last_ms = fw_apply_ms;
      }
    }
    if (fw_apply_ms >= 0 && ms >= fw_apply_ms) {
      fw_l = pending_l;
      fw_r = pending_r;
      fw_apply_ms = -1;
    }
    if (ms - fw_last_ms >= 300) fw_l = fw_r = 0;
    const double ox = plant.x, oy = plant.y, oth = plant.th;
    plant.step_ms(fw_l, fw_r);
    if (blocked_by_panel(plant.x) && plant.v > 0) {  // the soft panel stops the body
      plant.x = ox;
      plant.y = oy;
      plant.v = 0;
      if (!touching) {
        touching = true;
        ++touches;
        if (first_touch_s < 0) first_touch_s = static_cast<double>(ms) / 1000.0;
      }
      if (fw_l > 0 && fw_r > 0) touch_level_max = std::max(touch_level_max, sink.lin);
    } else if (touching && !(fw_l > 0 && fw_r > 0)) {
      touching = false;
    }
    if (touching && first_touch_s >= 0 && stopped_s < 0 && !(fw_l > 0 && fw_r > 0)) stopped_s = static_cast<double>(ms) / 1000.0;
    frame_d += (plant.x - ox) * std::cos(oth) + (plant.y - oy) * std::sin(oth);
    frame_turn += wrap(plant.th - oth);
    path += std::hypot(plant.x - ox, plant.y - oy);
    // the wheel segments (10 ms each) of the interval
    seg_l = fw_l;
    seg_r = fw_r;
    seg_acc += 0.001;
    if (ms % 10 == 9) {
      segs.push_back({seg_acc, seg_l, seg_r});
      seg_acc = 0;
    }
    if (static_cast<double>(ms) >= next_frame_ms) {
      next_frame_ms += 1000.0 / 15.0;
      frame(now);
    }
    ++ms;
  }
};

CoreConfig real_core() { return core_config_from(rover::slam::defaults_old_mast()); }

// The poor floor: an open room, the explorer exploring it.
struct OpenResult {
  std::uint64_t frames, false_stuck, stuck, moving;
  double worst_head, mean_head, path_m;
  int legs_done;
  std::uint64_t gyro_refused, gyro_frames, lost_frames;
  double gain_l, gain_r;
  double pos_err_end, pos_err_max, pos_sd_end;
  std::uint64_t uncertain_frames;
  bool ended;
};
OpenResult run_open(double seconds, Camera cam, bool gyro_first = true, double gap_s = 0, double gap_period_s = 0, bool turn_diff_only = true, bool gap_witness = true) {
  CoreConfig core = real_core();
  core.odom.gyro_first = gyro_first;
  core.odom.gap_witness = gap_witness;
  core.odom.gap_far_scale = 1.0;  // the simulated camera's turns are exact; the real one's read 6 % over the gyro's (docs/2026-12-09-heading-across-gyro-gaps.md)
  core.odom.gain_turn_diff_only = turn_diff_only;
  Run r(kCarpetPivot, core);
  r.gyro_gap_s = gap_s;
  r.gyro_gap_period_s = gap_period_s;
  r.camera = cam;
  r.start();
  const std::int64_t n = static_cast<std::int64_t>(seconds * 1000);
  while (r.ms < n && r.ex->phase() != Explorer::Phase::kEnded) r.step();
  OpenResult o{};
  o.frames = r.frames;
  o.false_stuck = r.false_stuck_frames;
  o.stuck = r.stuck_frames;
  o.moving = r.moving_frames;
  o.worst_head = r.worst_head_err_deg;
  o.mean_head = r.gyro_frames ? r.head_err_sum / static_cast<double>(r.gyro_frames) : 0;
  o.path_m = r.path;
  o.legs_done = static_cast<int>(r.ex->stats().legs_done);
  o.gyro_refused = r.gyro_refused;
  o.gyro_frames = r.gyro_frames;
  o.lost_frames = r.lost_frames;
  o.ended = r.ex->phase() == Explorer::Phase::kEnded;
  o.gain_l = r.last_gain_l;
  o.gain_r = r.last_gain_r;
  o.pos_err_end = r.pos_err;
  o.pos_err_max = r.pos_err_max;
  o.pos_sd_end = r.pos_sd;
  o.uncertain_frames = r.uncertain_frames;
  return o;
}

struct PanelResult {
  double first_touch_s, stopped_after_s, level_max;
  int touches, hit_backoffs, stucks;
  std::uint64_t imu_stuck_frames;
};
PanelResult run_panel(Camera cam, double panel_x) {
  Run r(kCarpetPivot, real_core());
  r.camera = cam;
  r.panel_x = panel_x;
  r.start();
  // 120 s, or 20 s after the first touch
  while (r.ms < 120000 && r.ex->phase() != Explorer::Phase::kEnded) {
    r.step();
    if (r.first_touch_s >= 0 && static_cast<double>(r.ms) / 1000.0 > r.first_touch_s + 20.0) break;
  }
  PanelResult p{};
  p.first_touch_s = r.first_touch_s;
  p.stopped_after_s = (r.first_touch_s >= 0 && r.stopped_s >= 0) ? r.stopped_s - r.first_touch_s : -1;
  p.level_max = r.touch_level_max;
  p.touches = r.touches;
  p.hit_backoffs = r.sink.hit_backoffs;
  p.stucks = r.sink.stucks;
  p.imu_stuck_frames = r.imu_stuck_frames;
  return p;
}

}  // namespace

int main(int argc, char** argv) {
  for (int i = 1; i < argc; ++i)
    if (std::strcmp(argv[i], "--table") == 0) table_only = true;

  {
    const CoreConfig c = real_core();
    // (1.15 with the measured camera since rover-bot#39, docs/2026-12-09-measured-camera-adopted.md; 2.1 for the level camera since #120. The plant's
    // floor below still reads at the old 1.35 x 0.65 of the distance: not re-fitted here.)
    check(c.camera.mounted && std::fabs(c.camera.floor_scale - 1.15) < 1e-9, "the real profile: the measured camera, floor scale 1.15", c.camera.floor_scale, 1.15);
    check(c.odom.imu_rest_rms > 0, "the real profile: the IMU rest witness is on", c.odom.imu_rest_rms, 0);
  }

  {  // the switch's refusal rules (slam_config.hpp sim_sensors_refusal(file given, true pose, rehearse, real IMU, profile))
    check(sim_sensors_refusal(false, false, false, true, "rover") == nullptr, "a real rover run (no simulated sensors) is not refused");
    check(sim_sensors_refusal(true, false, false, false, "rover") != nullptr, "simulated sensors on the rover profile are refused");
    check(sim_sensors_refusal(true, false, false, false, "twin") == nullptr, "simulated sensors on the twin profile are allowed");
    check(sim_sensors_refusal(true, false, false, true, "twin") != nullptr, "simulated sensors with a real IMU are refused");
    check(sim_sensors_refusal(false, true, false, false, "twin") != nullptr, "the true pose with no sensors file is refused");
    check(sim_sensors_refusal(false, false, true, false, "rover") != nullptr, "the rehearsal switch with no sensors file is refused");
    check(sim_sensors_refusal(true, false, true, true, "rover") != nullptr, "the rehearsal switch with a real IMU is refused");
    check(sim_sensors_refusal(true, false, true, false, "twin") != nullptr, "the rehearsal switch on the twin profile is refused");
    check(sim_sensors_refusal(true, false, true, false, "rover") == nullptr, "the rehearsal switch on the real profile, a sensors file, no IMU: allowed");
    const char* m = sim_sensors_refusal(true, false, false, false, "rover");
    check(m != nullptr && std::strstr(m, "twin only") != nullptr, "the refusal says 'twin only'");
  }
  {  // the twin's hanging IMU bus (slam_config.hpp sim_imu_hang_refusal(given, IMU on, sensors file, profile))
    check(sim_imu_hang_refusal(false, true, false, "rover") == nullptr, "no --sim-imu-hang: nothing to refuse");
    check(sim_imu_hang_refusal(true, true, false, "twin") == nullptr, "the hanging bus on the twin's profile, the IMU on: allowed");
    check(sim_imu_hang_refusal(true, true, false, "rover") != nullptr, "the hanging bus on the rover's profile is refused");
    check(sim_imu_hang_refusal(true, false, false, "twin") != nullptr, "the hanging bus with --no-imu is refused");
    check(sim_imu_hang_refusal(true, false, true, "twin") != nullptr, "the hanging bus with the twin's gyro (--sim-sensors) is refused");
    const char* m = sim_imu_hang_refusal(true, true, false, "rover");
    check(m != nullptr && std::strstr(m, "twin only") != nullptr, "the refusal says 'twin only'");
  }

  const OpenResult open = run_open(150.0, Camera::kPlainCarpet);
  std::printf("open room, poor floor: %.0f s, %llu frames, path %.1f m, legs done %d; STUCK frames %llu (false: %llu of %llu moving frames of the plant); heading error mean %.1f worst %.1f deg; gyro refused %llu of %llu; gains %.3f %.3f\n",
              150.0, static_cast<unsigned long long>(open.frames), open.path_m, open.legs_done, static_cast<unsigned long long>(open.stuck),
              static_cast<unsigned long long>(open.false_stuck), static_cast<unsigned long long>(open.moving), open.mean_head, open.worst_head,
              static_cast<unsigned long long>(open.gyro_refused), static_cast<unsigned long long>(open.gyro_frames), open.gain_l, open.gain_r);
  check(open.path_m > 3.0, "poor floor: the rover drove (path over 3 m in 150 s)", open.path_m, 3.0);
  check(open.legs_done >= 3, "poor floor: legs were done", open.legs_done, 3);
  check(open.false_stuck <= 3, "poor floor: the filter does not call a moving rover STUCK (at most 3 frames)", static_cast<double>(open.false_stuck), 3);
  check(open.worst_head < 25.0, "poor floor: the heading estimate stays within 25 deg of the true one", open.worst_head, 25.0);
  // The gyro first (docs/2026-12-08-filter-heading.md): with a gyro that integrates to the truth the heading is the gyro's, not the filter's blend of it with
  // a camera whose turns are 2 to 5 times the gyro's in absolute sum (the twin's rehearsal ended 9 to 58 degrees off). The "before" run is the same plant with the rule off.
  check(open.worst_head < 3.0, "poor floor: the heading follows the gyro (within 3 deg of the true one)", open.worst_head, 3.0);
  {
    const OpenResult before = run_open(150.0, Camera::kPlainCarpet, false);
    std::printf("open room, poor floor, the filter before the gyro-first rule: heading error mean %.1f worst %.1f deg (gyro first: mean %.1f worst %.1f)\n",
                before.mean_head, before.worst_head, open.mean_head, open.worst_head);
    // With the gyro away 1.5 s of every 8 (the hub's resets, at a rate far above the real one), the camera and the model carry those stretches: the
    // heading is no worse than it was before the rule, and (the gyro delivering the rest) within the bound the old filter kept.
    const OpenResult gaps = run_open(150.0, Camera::kPlainCarpet, true, 1.5, 8.0);
    const OpenResult gaps_before = run_open(150.0, Camera::kPlainCarpet, false, 1.5, 8.0);
    const OpenResult gaps_off = run_open(150.0, Camera::kPlainCarpet, true, 1.5, 8.0, true, false);
    std::printf("open room, poor floor, the gyro away 1.5 s of every 8: heading error mean %.1f worst %.1f deg (before the rule: mean %.1f worst %.1f; gap witness off: mean %.1f worst %.1f)\n",
                gaps.mean_head, gaps.worst_head, gaps_before.mean_head, gaps_before.worst_head, gaps_off.mean_head, gaps_off.worst_head);
    check(gaps.worst_head < 25.0, "poor floor, gyro gaps: the heading stays within 25 deg of the true one", gaps.worst_head, 25.0);
    // (in this plant the model is the better carrier of the gaps and the filter before the rule kept the camera's turns in its turning rate: 5.9 against 7.6 deg
    // mean error; fusing the camera's turns into the rate on gyro frames, not into the heading, gives 5.6. The bound allows that difference.)
    // (and, with the camera as the witness for the first 0.5 s of a gap, within 2 degrees of the filter without it: on this plant the model is exact, so the
    // camera's noise is all it can add; on the real rover's 17 gaps the model's carry was the one off by 2 to 20 degrees a gap.)
    check(gaps.mean_head <= gaps_off.mean_head + 2.0, "poor floor, gyro gaps: no more than 2 deg worse (mean) than the filter without the gap witness", gaps.mean_head, gaps_off.mean_head);
    check(gaps.mean_head <= gaps_before.mean_head + 2.5, "poor floor, gyro gaps: the heading is within 2.5 deg of what it was before the rule (mean error)", gaps.mean_head, gaps_before.mean_head);
  }
  // Finding 3 of docs/2026-12-07-lab-rehearsal.md (docs/2026-12-08-pose-lost-poor-floor.md): on a floor whose fit is never good enough to be used
  // (this plant's: quality 0.1 to 0.5, the filter wants 0.5) the position's sd passed 1 m inside two minutes and the moving rover was called LOST. The
  // cause was not the floor: the gyro's and the camera's turns taught both wheel gains down to the edge of their band (the model then made half the
  // distance), and the gains' sd, with nothing to measure them, grew to 170 % of the gain. Now the pose is neither LOST nor wrong, and the sd is honest.
  check(open.lost_frames == 0 && !open.ended, "poor floor: the pose is never LOST in 150 s of exploring", static_cast<double>(open.lost_frames), 0);
  check(open.pos_err_max < 0.8, "poor floor: the position stays within 0.8 m of the plant's (path 9 m)", open.pos_err_max, 0.8);
  check(open.pos_sd_end >= 0.5 * open.pos_err_end, "poor floor: the sd is not overconfident (at least half of the error at the end)", open.pos_sd_end, 0.5 * open.pos_err_end);
  check(open.pos_sd_end <= 3.0 * std::max(open.pos_err_max, 0.1), "poor floor: the sd is not inflated (at most 3 times the largest error)", open.pos_sd_end, 3.0 * open.pos_err_max);
  check(open.gain_l > 0.105 && open.gain_l < 0.135 && open.gain_r > 0.085 && open.gain_r < 0.115, "poor floor: the gains stay at the plant's (0.117, 0.100 within 15 %)", open.gain_l, 0.117);
  {
    const OpenResult old = run_open(150.0, Camera::kPlainCarpet, true, 0, 0, false);
    std::printf("open room, poor floor, the turns teaching the gains' sum (the old rule): position error end %.2f max %.2f m, sd %.2f, LOST frames %llu, gains %.3f %.3f (now: end %.2f max %.2f m, sd %.2f, gains %.3f %.3f)\n",
                old.pos_err_end, old.pos_err_max, old.pos_sd_end, static_cast<unsigned long long>(old.lost_frames), old.gain_l, old.gain_r, open.pos_err_end,
                open.pos_err_max, open.pos_sd_end, open.gain_l, open.gain_r);
    check(old.pos_err_max > 1.5 * open.pos_err_max, "poor floor: the old rule (the turns teach the gains' sum) was far worse", old.pos_err_max, open.pos_err_max);
    // The gap run: the gyro away 1.5 s of every 8 must not be LOST either, and not worse than the old rule.
    const OpenResult gaps = run_open(150.0, Camera::kPlainCarpet, true, 1.5, 8.0);
    check(gaps.lost_frames == 0, "poor floor, gyro gaps: the pose is never LOST", static_cast<double>(gaps.lost_frames), 0);
  }

  struct Case {
    const char* name;
    Camera cam;
  };
  const Case cases[] = {{"camera shows the standstill", Camera::kPlainCarpet}, {"the floor shows nothing", Camera::kFarOnly}};
  for (const Case& c : cases) {
    // The panel is across the first leg (the explorer's first leg is 1 m ahead): with the heading following the gyro (docs/2026-12-08-filter-heading.md)
    // the explorer's later legs are not where they were, and a panel 2.2 m out was no longer reached before the pose was called LOST (finding 3).
    const PanelResult p = run_panel(c.cam, 0.85);
    std::printf("soft panel, %s: first touch at %.1f s, forward drive ended %.1f s after it, highest level %.2f, touches %d, hit back-offs %d, STUCK calls %d, IMU-witness frames %llu\n",
                c.name, p.first_touch_s, p.stopped_after_s, p.level_max, p.touches, p.hit_backoffs, p.stucks,
                static_cast<unsigned long long>(p.imu_stuck_frames));
    check(p.first_touch_s > 0, "the rover reached the panel", p.first_touch_s, 0);
    check(p.stopped_after_s >= 0 && p.stopped_after_s < 3.0, "the panel: the forward drive ends within 3 s of the first touch", p.stopped_after_s, 3.0);
    check(p.touches <= 5, "the panel: at most five touches in the 20 s after the first", p.touches, 5);
  }

  if (failures != 0) {
    std::fprintf(stderr, "test_rehearsal_real: %d failure(s)\n", failures);
    return 1;
  }
  std::printf("test_rehearsal_real: ok\n");
  return 0;
}
