// Host test of the explorer with the camera as its only range sensor (slam_range_sensor = none, rover-bot#123,
// docs/2026-12-07-camera-range.md, pi/slam/camera_stop.hpp): the stop rule's numbers, and the explorer on the kinematic stand-in of
// test_explorer.cpp with a sonar that reports no range at all (the firmware's 999 for good) and a camera range made by the test from the
// plant's geometry: the foot of what is in the body's corridor, from the lens (0.13 m ahead of the axle), 15 frames a second, "used", with
// +-0.1 m of noise, clear to 1.5 m when nothing is nearer. Simulated time only (5 ms a tick); every random draw is from a seeded generator.
//
// Checked: (a) a wall the map does not know ahead of a 1.0 m first leg: the rover stops with it at least 0.45 m ahead of the lens, the stop is
// the camera's (counted and logged as such), it never drives faster than 0.10 m/s; (b) open floor (the camera says clear to 1.5 m): the leg
// is driven to its end and nothing stops it; (c) the camera stops answering in the middle of a leg: the rover creeps and the leg ends within
// 0.30 m of travel (and the stop distance); (d) a thing the camera never sees (a kerb, a thin leg) in the way: the hit rule or STUCK ends the
// leg, at a contact speed of 0.10 m/s or less; (e) with camera_range off the camera frames are ignored and the run is the sonar's, to the
// bit (the other explorer tests are that too: they must all pass unchanged).
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "camera_stop.hpp"
#include "explorer.hpp"
#include "tof_map.hpp"
#include "mount_geometry.hpp"
#include "tof_probe.hpp"
#include "tof_world.hpp"

namespace {

using namespace rover;
using namespace rover::slam;

// The probe's checks are written for the old mast's sensor place (0.165 m up, 0.055 m ahead): the lowest row on the floor at 0.40 to 0.46 m. The new head's
// numbers are in test_mount_geometry.cpp.
TofMount old_mast_tof_mount() { return old_mast_tof(); }
// The sensor's place the probe scenes use: the old mast's, but for probe_tof_new_head_test (the new head's design: TofMount's defaults).
TofMount g_probe_mount = old_mast_tof();
// ... and what follows from the mount in begin_probe (explorer.hpp): the foot's last range when it is in the blind strip (the strip's far edge from the lens), the lens
// and the sensor ahead of the axle. The old mast's: 0.55 m (the stand-in's strip), 0.13 m, 0.135 m; the new head's: 0.297 m (docs/2026-12-14-new-head-geometry.md), 0.107 m, 0.103 m.
double g_probe_blind_m = 0.55, g_probe_lens_m = 0.13, g_probe_sensor_m = 0.135;
namespace ew = rover::slam::explore_wire;

int failures = 0;
void check(bool ok, const char* what, double a = 0, double b = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (%.6g vs %.6g)\n", what, a, b);
    ++failures;
  }
}

constexpr std::int64_t kTick = 5000000;  // 5 ms
// The body's true speed on a leg is the level asked for 0.10 m/s, raised to the breakaway floor the drive started with (breakaway.hpp: the
// base is max(asked, the floor learned from the last start), for the whole drive): on this plant the floor is learned a little above the
// level that moves it, so it drives at 0.110 m/s, not 0.100. The cap is on what is asked, and this is what the body then does.
constexpr double kCapTrue = 0.115;

// ---- camera_stop.hpp on its own ----

void stop_rule_tests() {
  CameraStopConfig c;
  c.near_approach = false;  // the far stop's numbers (the near ones: near_rule_tests)
  check(c.stop_m == 0.62 && c.slow_m == 0.90 && c.trust_m == 1.0 && c.cruise_cap_mps == 0.10 && c.lead_s == 0.5 && c.blind_s == 0.8 &&
            c.blind_travel_m == 0.30 && c.fresh_s == 0.5 && c.speed_floor_mps == 0.20 && c.err_m == 0.10,
        "the defaults are the doc's numbers");
  check(std::fabs(stop_range_m(c, 0.0) - 0.62) < 1e-12, "stop range at rest");
  check(std::fabs(stop_range_m(c, 0.10) - 0.67) < 1e-12, "stop range grows with the speed (0.5 s of run-on)", stop_range_m(c, 0.10), 0.67);
  check(std::fabs(slow_range_m(c, 0.10) - 0.95) < 1e-12, "slow range grows with the speed", slow_range_m(c, 0.10), 0.95);
  // The speed it really drives: the filter's, never under the breakaway floor (0.20), never over the ceiling (0.50).
  check(effective_speed(c, 0.0) == 0.20 && effective_speed(c, 0.10) == 0.20 && effective_speed(c, 0.30) == 0.30 && effective_speed(c, 0.9) == 0.80,
        "the effective speed is the filter's between the floor and the ceiling");
  // The table of the doc ("At the speed it really drives"): stop distance, vouching distance and the margin to the 1.0 m trust limit.
  check(std::fabs(stop_range_m(c, 0.20) - 0.72) < 1e-12 && std::fabs(vouch_need_m(c, 0.20) - 0.8466) < 1e-9, "at 0.20 m/s: stop at 0.72 m, vouch to 0.85 m");
  check(trust_margin_m(c, 0.20) > 0.15 && trust_margin_m(c, 0.30) > 0.05 && trust_margin_m(c, 0.40) > 0.0 && trust_margin_m(c, 0.50) < 0.0,
        "the trust margin is 0.15 m at 0.20 m/s, 0.09 at 0.30, 0.03 at 0.40 and gone by 0.50", trust_margin_m(c, 0.40), 0.03);
  {
    CameraRangeIn cl;
    cl.answered = true;
    cl.clear_to_m = 1.0;
    check(vouches(c, cl, 0.20) && vouches(c, cl, 0.30) && vouches(c, cl, 0.40), "a picture clear to 1.0 m vouches at 0.20, 0.30 and 0.40 m/s");
    check(!vouches(c, cl, 0.60), "and does not at 0.60 m/s (the stop distance and the error pass the 1.0 m the camera is trusted to)");
    cl.clear_to_m = 0.70;
    check(!vouches(c, cl, 0.20), "a picture clear to 0.70 m does not vouch at 0.20 m/s (needs 0.85)");
    cl.clear_to_m = 0;
    cl.foot = true;
    cl.range_m = 0.9;
    check(vouches(c, cl, 0.60), "a foot inside 1.0 m vouches at any speed (the stop rule judges it)");
    cl.range_m = 1.4;
    check(!vouches(c, cl, 0.60) && vouches(c, cl, 0.20), "a foot beyond 1.0 m is only as good as 1.0 m of clear floor");
  }
  check(stop_range_m(c, -0.3) == 0.62 && slow_range_m(c, -0.3) == 0.90, "a negative speed adds nothing");
  check(speed_cap(c, 0.15) == 0.10 && speed_cap(c, 0.06) == 0.06 && speed_cap(c, 0.10) == 0.10, "the cruise is capped, a lower one is kept");
  CameraRangeIn in;
  check(!foot_trusted(c, in), "nothing answered: not trusted");
  in.answered = true;
  in.range_m = 0.7;
  check(!foot_trusted(c, in), "answered but no foot (clear): not trusted as a foot");
  in.foot = true;
  check(foot_trusted(c, in), "a foot at 0.7 m is trusted");
  in.range_m = 1.0;
  check(foot_trusted(c, in), "a foot at exactly trust_m is trusted");
  in.range_m = 1.01;
  check(!foot_trusted(c, in), "a foot past trust_m is not");
  in.range_m = 0.7;
  in.answered = false;
  check(!foot_trusted(c, in), "a foot of a frame that did not answer is not");
}

// ---- the stand-in robot (test_explorer.cpp's, without the stall features) ----

struct Sink : ExploreSink {
  int takes = 0;
  double lin = 0, ang = 0, pan = 0;
  std::int64_t last_intent_t = 0, now = 0;
  int intents = 0;
  std::vector<std::string> log_lines;
  void take() override { ++takes; }
  void release() override {}
  void home() override {}
  void intent(double l, double a, double p) override {
    ++intents;
    lin = l;
    ang = a;
    pan = p;
    last_intent_t = now;
  }
  int stuck_marks = 0;
  void stuck_mark(double, double, double, bool) override { ++stuck_marks; }
  void log(const char* s) override { log_lines.push_back(s); }
  bool logged(const char* sub) const {
    for (const auto& l : log_lines)
      if (l.find(sub) != std::string::npos) return true;
    return false;
  }
};

struct Seg {
  double x0, y0, x1, y1;
};

struct Plant {
  double x = 0.5, y = 1.5, th = 0.0, pan = 0;
  double cmd_lin = 0, cmd_ang = 0, cmd_pan = 0;
  std::int64_t cmd_t = 0;
  double vl = 0, vr = 0, last_v = 0, last_w = 0;
  double coast_tau = 0, svl = 0, svr = 0;  // coast_tau > 0: the wheels' speeds lag the command by this (s)
  double room_x0 = 0, room_y0 = 0, room_x1 = 3.0, room_y1 = 3.0;
  std::vector<Seg> seams;         // a floor end the camera sees the foot of and the body drives over (a second carpet)
  std::vector<Seg> kerbs, poles;  // the kerb: blocks, nobody sees it; the pole: blocks, the camera sees its foot, the map does not know it
  double gain = 0.115, deadband = 1.7, pack = 11.0, track = 0.18, curve = 1.0, body_r = 0.10;  // the carpet's (docs/2026-12-07-false-stuck.md)
  std::uint32_t flags = 0;
  double blocked_s = 0, path = 0, min_wall_gap = 1e9;
  bool touched_wall = false, was_blocked = false;
  double contact_speed = -1;  // the speed at the first contact with anything (-1: none yet)
  double min_speed = 0;       // a plant that will not go slower than this while it is driven forward (the real carpet: 0.2 to 0.3 m/s)
  double max_v = 0;           // the fastest forward speed the body had
  double over_s = 0;          // seconds above 0.103 m/s (the breakaway's first push from rest can go above the level asked)

  static double seg_dist(double px, double py, const Seg& s) {
    const double dx = s.x1 - s.x0, dy = s.y1 - s.y0;
    const double l2 = dx * dx + dy * dy;
    double t = l2 > 0 ? ((px - s.x0) * dx + (py - s.y0) * dy) / l2 : 0;
    t = t < 0 ? 0 : (t > 1 ? 1 : t);
    return std::hypot(px - (s.x0 + t * dx), py - (s.y0 + t * dy));
  }
  double wall_gap(double px, double py) const {
    double g = std::min(std::min(px - room_x0, room_x1 - px), std::min(py - room_y0, room_y1 - py));
    for (const Seg& s : poles) g = std::min(g, seg_dist(px, py, s));
    return g - body_r;
  }
  double kerb_gap(double px, double py) const {
    double g = 1e9;
    for (const Seg& s : kerbs) g = std::min(g, seg_dist(px, py, s));
    return g - body_r;
  }
  // How far along heading `a` from (ox, oy) the first wall or pole is (what a camera would see the foot of); 99 = nothing in 3.9 m.
  double ray(double ox, double oy, double a, bool poles_too = true) const {
    for (double d = 0.02; d < 3.9; d += 0.01) {
      const double px = ox + d * std::cos(a), py = oy + d * std::sin(a);
      if (px < room_x0 || px > room_x1 || py < room_y0 || py > room_y1) return d;
      if (poles_too) {
        for (const Seg& s : poles)
          if (seg_dist(px, py, s) < 0.02) return d;
        for (const Seg& s : seams)
          if (seg_dist(px, py, s) < 0.02) return d;
      }
    }
    return 99;
  }
  // The nearest foot in the body's corridor (0.16 m either side), from the lens, along the body's heading.
  double corr_half = 0.16;  // the corridor's half width (the close approach's tests: the body's half width plus its margin)
  double corridor_foot(bool poles_too = true) const {
    double best = 99;
    for (const double off : {-corr_half, 0.0, corr_half}) {
      const double lx = x + 0.13 * std::cos(th) - off * std::sin(th), ly = y + 0.13 * std::sin(th) + off * std::cos(th);
      best = std::min(best, ray(lx, ly, th, poles_too));
    }
    return best;
  }
  void wheel_speeds(double lin, double ang) {
    const double l = std::max(-150.0, std::min(150.0, (lin - ang) * 150.0));
    const double r = std::max(-150.0, std::min(150.0, (lin + ang) * 150.0));
    auto speed = [&](double pwm, double g) {
      if (pwm == 0) return 0.0;
      const double v = g * std::max(0.0, (pack - 2.6) * std::fabs(pwm) / 255.0 - deadband);
      return pwm > 0 ? v : -v;
    };
    vl = speed(l, gain);
    vr = speed(r, gain * curve);
  }
  void step(std::int64_t now, double dt) {
    const bool timed_out = cmd_t == 0 || (now - cmd_t) > 300000000;
    if (timed_out) vl = vr = 0;
    else wheel_speeds(cmd_lin, cmd_ang);
    if (!timed_out && min_speed > 0 && cmd_lin > 0 && (vl + vr) / 2 > 0 && (vl + vr) / 2 < min_speed) {
      const double up = min_speed - (vl + vr) / 2;
      vl += up;
      vr += up;
    }
    if (coast_tau > 0) {  // the wheels' run-on: the speed follows the command with a first-order lag (0.28 s on the real rover, about 6 cm at 0.2 m/s)
      const double a = std::min(1.0, dt / coast_tau);
      svl += (vl - svl) * a;
      svr += (vr - svr) * a;
      vl = svl;
      vr = svr;
    }
    const double d = cmd_pan - pan, m = 62.5 * dt;
    pan += std::fabs(d) <= m ? d : (d > 0 ? m : -m);
    double v = (vl + vr) / 2, w = (vr - vl) / track;
    const double nx = x + v * std::cos(th) * dt, ny = y + v * std::sin(th) * dt;
    const bool blocked = v > 0 && (kerb_gap(nx, ny) < 0 || wall_gap(nx, ny) < 0);
    if (blocked) {
      if (!was_blocked && contact_speed < 0) contact_speed = v;
      v = 0;
      blocked_s += dt;
    } else {
      blocked_s = 0;
      if (v > max_v) max_v = v;
      if (v > 0.103) over_s += dt;
    }
    was_blocked = blocked;
    const double px = x, py = y;
    x += v * std::cos(th) * dt;
    y += v * std::sin(th) * dt;
    th += w * dt;
    while (th > kPi) th -= 2 * kPi;
    while (th <= -kPi) th += 2 * kPi;
    path += std::hypot(x - px, y - py);
    last_v = v;
    last_w = w;
    const double g = wall_gap(x, y);
    if (g < min_wall_gap) min_wall_gap = g;
    if (g < -0.005) touched_wall = true;
    // STUCK as the filter says it: driven forward and not moving for a second
    const bool driving_fwd = !timed_out && cmd_lin > 0.2;
    if (driving_fwd && blocked_s > 1.0) flags |= kFlagStuck;
    if (!driving_fwd || std::fabs(v) > 0.02) flags &= ~static_cast<std::uint32_t>(kFlagStuck);
  }
};

struct World {
  TileGrid grid{0.05f, 64};
  void reveal(const Plant& p, double reach) {
    const double cell = 0.05;
    const int x0 = static_cast<int>(std::floor((p.x - reach) / cell)), x1 = static_cast<int>(std::floor((p.x + reach) / cell));
    const int y0 = static_cast<int>(std::floor((p.y - reach) / cell)), y1 = static_cast<int>(std::floor((p.y + reach) / cell));
    for (int cy = y0; cy <= y1; ++cy) {
      for (int cx = x0; cx <= x1; ++cx) {
        const double px = (cx + 0.5) * cell, py = (cy + 0.5) * cell;
        if (std::hypot(px - p.x, py - p.y) > reach) continue;
        const bool inside = px > p.room_x0 + 0.025 && px < p.room_x1 - 0.025 && py > p.room_y0 + 0.025 && py < p.room_y1 - 0.025;
        const bool wall = !inside && px > p.room_x0 - 0.1 && px < p.room_x1 + 0.1 && py > p.room_y0 - 0.1 && py < p.room_y1 + 0.1;
        const int want = inside ? -30 : (wall ? 30 : 0);
        if (want == 0) continue;
        const int have = grid.get(cx, cy);
        if (have != want) grid.add(cx, cy, want - have);
      }
    }
  }
};

// What the camera says: from the plant's geometry (kGeometry), "clear to 1.5 m" whatever is there (kClear: it does not see the thing), or
// nothing (kSilent: the frames come, none answers).
// kSilent: every frame "model does not describe the floor" (no floor in the picture); kReal: the statuses of the real recording's frames (stream).
enum class CamMode { kGeometry, kClear, kSilent, kReal };

struct Run {
  Sink sink;
  Plant plant;
  World world;
  ExploreConfig cfg;
  std::unique_ptr<Explorer> ex;
  std::int64_t now = 1000000000;
  bool holder_set = false;
  std::string holder;
  CamMode cam = CamMode::kGeometry;
  bool wide_foot = false;    // the foot spans the corridor (8 bands, textured above, no upright structure, all "unknown, floor-like")
  bool soft_flicker = false;  // ... the soft state on every second frame only (a flickering answer: never three in a row)
  std::uint32_t force_flags = 0;  // flags the filter raises whatever the plant does (VISION_LOST)
  bool no_track = false;
  std::function<bool(double)> track;  // whether the camera has something to track looking to this heading (unset: the frames do not say, or no_track)
  double pan_before = 0;
  bool feed_camera = true;  // the owner calls on_camera_range (camera_range or not)
  bool reveal = true;        // the stand-in draws the room into the map (off: the map stays empty, as with no camera evidence yet)
  bool sonar_on = false;    // the sonar reports the plant's range (sonar mode); off: no range at all
  std::uint64_t cam_seq = 0;
  std::int64_t cam_next = 0;
  std::uint32_t rng = 12345;
  double cam_noise = 0.1;
  bool noise_scaled = false;  // the foot's error grows with the square of its range (cam_noise at 1 m) instead of being flat
  std::int64_t cam_delay_ns = 0;         // frames reach the explorer this long after they were taken (0: at once)
  std::vector<CameraRangeIn> pending;
  std::uint64_t tilt_trips = 0;  // the tilt watch's trips, as the pose carries them
  bool bound_beside = false;  // every frame shows a foot on the bottom row with clear bands beside it (the creeping first leg's tests)
  bool blind_strip = false;   //a foot nearer than 0.55 m reads 0.55 m on the bottom row (the real camera), not its true range
  // The twin's order at a seam (rover-bot#123 Next 1c): once the seam (the second carpet, not a wall or pole) is nearer than this from the lens, the
  // picture's bottom row is on the carpet the model does not describe, and the frame says "model does not describe the floor" (0: never). The twin's
  // bottom row is 0.69 m from the lens, so its no-floor rule stops a leg about 0.8 m before the close approach would.
  double seam_nofloor_m = 0;
  // Cells the map marks occupied once the first probe has begun (the mapper's camera layer writing the foot it creeps toward, rover-bot#123): each a
  // point, drawn after the stand-in's reveal so that it holds.
  std::vector<std::pair<double, double>> probe_cells;
  void mark_probe_cells() {
    if (probe_cells.empty() || ex->stats().probes == 0) return;
    for (const auto& c : probe_cells) {
      const int cx = static_cast<int>(std::floor(c.first / 0.05)), cy = static_cast<int>(std::floor(c.second / 0.05));
      const int have = world.grid.get(cx, cy);
      if (have != 30) world.grid.add(cx, cy, 30 - have);
    }
  }
  std::uint64_t cam_frames = 0;
  std::string stream;         // kReal: one character per frame ('n' no floor, 'b' blur, 'u' used, nothing answered); the last one holds
  std::int64_t nofloor_from = 0, nofloor_until = 0;  // frames in [from, until) say "no floor in the picture" (the floor model cannot describe them), as kSilent
  std::size_t stream_k = 0;
  int tick_no = 0;
  // The time-of-flight sensor beside the camera (tof_on; slam_range_sensor = tof): frames from TofWorld (tof_world.hpp: the room's walls 1 m high, each
  // pole tof_pole_h high and tof_pole_rho bright; the seams are flat and not in it), put through the mapper's TofLayer, whose corridor range the
  // explorer is given, 15 a second.
  bool tof_on = false;
  double tof_pole_h = 0.30, tof_pole_rho = 0.5;
  std::vector<TofObject> tof_extra;  // objects only the sensor's world has (a post beside the seam)
  std::unique_ptr<TofLayer> tof_layer;
  TofWorld tof_world;
  std::mt19937_64 tof_rng{7};
  std::int64_t tof_next = 0;
  void start_tof() {
    cfg.tof_range = true;
    cfg.tof.rest_gap_m = cfg.camera.rest_gap_m;  // as main.cpp ties them
    cfg.tof.body_front_m = cfg.camera.body_front_m;
    cfg.tof.lead_s = cfg.camera.runon_s;
    TofMapConfig mc;
    mc.mount = g_probe_mount;
    mc.enabled = true;
    mc.corridor_half_m = 0.10;
    mc.corridor_centre_deg = std::atan(0.10) * 180.0 / kPi + 2.8125;
    cfg.tof_band = tof_floor_band(mc.mount, 8);
    tof_layer.reset(new TofLayer(mc, 0.05));
    auto seg = [](double x0, double y0, double x1, double y1, double h, double rho) {
      TofObject o;
      o.x0 = x0;
      o.y0 = y0;
      o.x1 = x1;
      o.y1 = y1;
      o.height = h;
      o.rho = rho;
      return o;
    };
    const Plant& p = plant;
    tof_world.objects.push_back(seg(p.room_x0, p.room_y0, p.room_x1, p.room_y0, 1.0, 0.5));
    tof_world.objects.push_back(seg(p.room_x1, p.room_y0, p.room_x1, p.room_y1, 1.0, 0.5));
    tof_world.objects.push_back(seg(p.room_x1, p.room_y1, p.room_x0, p.room_y1, 1.0, 0.5));
    tof_world.objects.push_back(seg(p.room_x0, p.room_y1, p.room_x0, p.room_y0, 1.0, 0.5));
    for (const Seg& s : p.poles) tof_world.objects.push_back(seg(s.x0, s.y0, s.x1, s.y1, tof_pole_h, tof_pole_rho));
    for (const TofObject& o : tof_extra) tof_world.objects.push_back(o);
  }
  void feed_tof() {
    if (!tof_on || now < tof_next) return;
    tof_next = tof_next == 0 ? now + 66666667 : tof_next + 66666667;
    const double pan = plant.pan * kPi / 180.0;
    const double hx = plant.x + 0.08 * std::cos(plant.th), hy = plant.y + 0.08 * std::sin(plant.th);
    const double sx = hx + 0.055 * std::cos(plant.th + pan), sy = hy + 0.055 * std::sin(plant.th + pan);
    const TofFrame f = tof_world.frame(tof_layer->geometry(), sx, sy, plant.th + pan, static_cast<std::uint64_t>(now), &tof_rng);
    TofContext ctx;
    ctx.ok = true;
    ctx.x = plant.x;
    ctx.y = plant.y;
    ctx.heading = plant.th;
    ctx.pan_rad = pan;
    ctx.rate_dps = std::fabs(plant.last_w) * 180.0 / kPi;
    tof_layer->apply(f, ctx, [](int, int, int) {});
    ex->on_tof_range(now, tof_layer->range());
  }

  Run() {
    cfg.box_x0 = -0.2;
    cfg.box_y0 = -0.2;
    cfg.box_x1 = 3.2;
    cfg.box_y1 = 3.2;
    cfg.settle_s = 0.2;
    cfg.camera_range = true;
    cfg.camera.near_approach = false;  // these tests are of the far stop (0.62 m from the lens); the close approach's are below (near_*_test)
  }
  void start() {
    if (tof_on) start_tof();
    ex.reset(new Explorer(cfg, &sink));
  }

  double uniform() {  // [-1, 1)
    rng = rng * 1664525u + 1013904223u;
    return static_cast<double>(rng >> 8) / 8388608.0 - 1.0;
  }

  void send_cs() {
    ew::ControlStateIn cs;
    std::snprintf(cs.holder_id, sizeof cs.holder_id, "%s", holder.c_str());
    cs.holder_role = holder.empty() ? 0 : 2;
    ex->on_control_state(now, cs);
  }

  void feed_cam() {
    if (!feed_camera || now < cam_next) return;
    cam_next = cam_next == 0 ? now + 66666667 : cam_next + 66666667;
    CameraRangeIn in;
    in.seq = ++cam_seq;
    in.t_ns = now;
    in.pan_rad = plant.pan * kPi / 180.0;
    in.status = "used";
    ++cam_frames;
    const bool seam_bottom = seam_nofloor_m > 0 && cam == CamMode::kGeometry && plant.corridor_foot() < seam_nofloor_m &&
                             plant.corridor_foot(false) > plant.corridor_foot() + 0.015;
    if (bound_beside) {  // a post in the blind strip: a foot on the picture's bottom row, clear bands beside it
      in.answered = in.foot = in.at_bottom = true;
      in.bands_foot = 1;
      in.range_m = 0.55;
      in.bands_clear = 4;
      in.clear_to_m = 1.0;
    } else if (cam == CamMode::kSilent || (now >= nofloor_from && now < nofloor_until) || seam_bottom) {
      in.status = "model does not describe the floor";
    } else if (cam == CamMode::kReal) {
      const char c = stream.empty() ? 'n' : stream[std::min(stream_k++, stream.size() - 1)];
      in.status = c == 'b' ? "blur (turning)" : (c == 'u' ? "used" : "model does not describe the floor");
    } else {
      const double d = cam == CamMode::kGeometry ? plant.corridor_foot() : 99;
      in.answered = true;
      if (d <= 1.5) {
        in.foot = true;
        in.bands_foot = 3;
        if (wide_foot && plant.corridor_foot(false) > d + 0.015) {  // (the room's walls are not it) the whole corridor is foot, textured, with no upright structure
          in.bands_foot = 8;
          in.foot_tex_bands = 8;
          // the floor model's "unknown, floor-like" on every band (what seam_probe_qualifies() asks for); with soft_flicker on every second frame only
          if (!soft_flicker || cam_seq % 2 == 0) in.foot_soft_bands = 8;
        }
        // (the foot's error: cam_noise flat, or with noise_scaled the lens-model's, growing with the square of the range: cam_noise at 1 m)
        const double sd = noise_scaled ? cam_noise * d * d : cam_noise;
        in.range_m = std::max(0.05, d + sd * uniform());
        in.at_bottom = d < 0.55;
        if (blind_strip && d < 0.55) in.range_m = 0.55;  // the real camera cannot see the floor nearer: the foot is on the picture's bottom row
      } else {
        in.range_m = 1.5;
        in.clear_to_m = 1.5;
        in.bands_clear = 5;
      }
    }
    if (cam_delay_ns <= 0) {
      ex->on_camera_range(now, in);
      return;
    }
    pending.push_back(in);  // (the frame is delivered cam_delay_ns after it was taken: the decode, the follower, the wait for the pan's State)
  }
  void deliver_cam() {
    while (!pending.empty() && now - pending.front().t_ns >= cam_delay_ns) {
      ex->on_camera_range(now, pending.front());
      pending.erase(pending.begin());
    }
  }

  void tick() {
    sink.now = now;
    const int n = tick_no++;
    if (n % 13 == 0) {  // a pose every 65 ms
      ExplorePose p;
      p.t_ns = now;
      p.valid = true;
      p.x = plant.x;
      p.y = plant.y;
      p.heading = plant.th;
      p.v = plant.last_v;
      p.w = plant.last_w;
      p.gain_l = plant.gain;
      p.gain_r = plant.gain;
      p.deadband = plant.deadband;
      p.flags = plant.flags | force_flags;
      p.gyro_valid = true;
      p.tilt_trips = tilt_trips;
      if (no_track || track) {  // the frames say what there is to track where the head looks (no_track: nothing)
        p.view_known = true;
        p.far_turn = p.floor_fit = track && track(plant.th + plant.pan * kPi / 180.0);
        p.pan_deg = plant.pan;
        p.pan_change_deg = plant.pan - pan_before;
        pan_before = plant.pan;
      }
      ex->on_pose(now, p);
    }
    if (n % 20 == 0) {  // a State every 100 ms: the sonar says nothing, ever (the firmware's no range)
      BusState s;
      s.have_pan = true;
      s.pan_applied_deg = static_cast<float>(plant.pan);
      s.have_range = sonar_on;
      s.range_cm = 999;
      if (sonar_on) {  // (sonar mode only: the plant's range, the sonar 0.135 m ahead of the axle along the head)
        const double a = plant.th + plant.pan * kPi / 180.0;
        s.range_cm = static_cast<float>(100.0 * std::min(3.9, plant.ray(plant.x + 0.135 * std::cos(plant.th), plant.y + 0.135 * std::sin(plant.th), a)));
      }
      s.pack_v = static_cast<float>(plant.pack);
      ew::StateStatusIn st;
      std::snprintf(st.mode, sizeof st.mode, "IDLE");
      st.pack_v = static_cast<float>(plant.pack);
      ex->on_state(now, s, st);
      if (reveal) world.reveal(plant, 1.2);
      mark_probe_cells();
    }
    if (n % 100 == 0) send_cs();
    feed_cam();
    deliver_cam();
    feed_tof();
    const int takes_before = sink.takes;
    ex->tick(now, world.grid);
    if (sink.takes > takes_before && holder.empty()) {
      holder = cfg.controller_id;
      send_cs();
    }
    if (sink.intents > 0 && sink.last_intent_t == now) {
      plant.cmd_lin = sink.lin;
      plant.cmd_ang = sink.ang;
      plant.cmd_pan = sink.pan;
      plant.cmd_t = now;
    }
    plant.step(now, kTick / 1e9);
    now += kTick;
  }
};

// ---- (a) a wall the map does not know, ahead of a 1.0 m first leg ----

void wall_test() {
  Run r;
  r.cfg.first_leg_m = 1.0;
  r.cfg.first_leg_heading_rad = 0;
  r.plant.poles.push_back(Seg{1.6, 0.3, 1.6, 2.7});
  r.start();
  double min_ahead = 1e9;       // the true distance from the lens to the wall while the body drove forward
  bool saw_drive = false;
  for (int i = 0; i < 60000 && !r.ex->ended(); ++i) {  // 300 s at most
    r.tick();
    if (r.ex->phase() == Explorer::Phase::kDrive && r.plant.last_v > 0.02) {
      saw_drive = true;
      const double d = r.plant.corridor_foot();
      if (d < min_ahead) min_ahead = d;
    }
    if (r.ex->stats().range_stops_camera >= 1 && r.ex->stats().legs >= 2 && i > 2000 && r.ex->stats().range_stops_camera >= 2) break;
  }
  const ExploreStats& st = r.ex->stats();
  std::printf("  wall: closest the wall came to the lens %.3f m, camera stops %llu (of %llu), fastest %.3f m/s, %llu legs, %s\n", min_ahead,
              static_cast<unsigned long long>(st.range_stops_camera), static_cast<unsigned long long>(st.range_stops), r.plant.max_v,
              static_cast<unsigned long long>(st.legs), r.ex->reason());
  check(saw_drive, "wall: it drove");
  check(st.range_stops_camera >= 1, "wall: the camera stopped a leg", static_cast<double>(st.range_stops_camera), 1);
  check(st.range_stops == st.range_stops_camera, "wall: every range stop is the camera's (range_stops is the total)");
  check(min_ahead >= 0.45, "wall: it never came nearer than 0.45 m of the lens", min_ahead, 0.45);
  check(!r.plant.touched_wall && r.plant.contact_speed < 0, "wall: no contact at all", r.plant.contact_speed, 0);
  check(r.plant.max_v <= kCapTrue, "wall: never faster than 0.10 m/s (plus the breakaway floor's overshoot)", r.plant.max_v, kCapTrue);
  check(r.sink.logged("explore: camera stop: nearest floor end "), "wall: the stop is logged as the camera's, with what it saw");
  check(!r.sink.logged("explore: range "), "wall: and not as the sonar's");
  check(st.camera_frames_used > 100, "wall: the frames were counted", static_cast<double>(st.camera_frames_used), 100);
}

// ---- the speed it really drives (rover-bot#123, third part): a plant that will not go slower than min_speed ----
// The real rover's sustained speed on the carpet is 0.2 to 0.3 m/s, whatever 0.10 is asked: the stop and slow-down distances are for the speed the
// filter says, not under 0.20 (camera_stop.hpp). At 0.25 and 0.30 m/s the stop still comes in time; at 0.60 m/s (a floor much higher than the
// carpet's) the stop distance and the foot's error pass the 1.0 m the camera is trusted to, so a clear picture no longer vouches and the drive is in
// short legs (pulses) of at most 0.30 m, each looked at again, instead of trusting a foot beyond 1 m.

void fast_wall_test(double min_speed, double min_lens_gap) {
  Run r;
  r.plant.min_speed = min_speed;
  r.cfg.first_leg_m = 1.0;
  r.cfg.first_leg_heading_rad = 0;
  r.plant.poles.push_back(Seg{1.6, 0.3, 1.6, 2.7});
  r.start();
  double min_ahead = 1e9, fastest = 0;
  for (int i = 0; i < 40000 && !r.ex->ended(); ++i) {  // 200 s at most
    r.tick();
    if (r.ex->phase() == Explorer::Phase::kDrive && r.plant.last_v > 0.02) {
      min_ahead = std::min(min_ahead, r.plant.corridor_foot());
      fastest = std::max(fastest, r.plant.last_v);
    }
    if (r.ex->stats().legs >= 3 || r.plant.touched_wall) break;
  }
  const ExploreStats& st = r.ex->stats();
  std::printf("  wall at %.2f m/s: closest the wall came to the lens %.3f m (fastest %.3f), camera stops %llu, blind legs %llu, %llu legs\n", min_speed, min_ahead,
              fastest, static_cast<unsigned long long>(st.range_stops_camera), static_cast<unsigned long long>(st.camera_blind_legs),
              static_cast<unsigned long long>(st.legs));
  check(fastest >= min_speed - 0.02, "fast wall: the plant did drive at its floor", fastest, min_speed);
  check(!r.plant.touched_wall && r.plant.contact_speed < 0, "fast wall: no contact", r.plant.contact_speed, 0);
  check(min_ahead >= min_lens_gap, "fast wall: the wall never came nearer to the lens than the pinned gap", min_ahead, min_lens_gap);
  check(st.range_stops_camera >= 1 || st.camera_blind_legs >= 1, "fast wall: the camera ended a leg (a stop, or no vouching)");
}

void fast_open_test() {
  Run r;
  r.plant.min_speed = 0.60;
  r.cfg.first_leg_m = 1.0;
  r.cfg.first_leg_heading_rad = 0;
  r.cam = CamMode::kClear;
  r.start();
  for (int i = 0; i < 12000 && !r.ex->ended(); ++i) r.tick();  // 60 s
  const ExploreStats& st = r.ex->stats();
  const double per_leg = st.legs > 0 ? r.plant.path / static_cast<double>(st.legs) : 0;
  std::printf("  open floor at 0.60 m/s: %llu legs, %llu blind legs, %.2f m, %.2f m a leg\n", static_cast<unsigned long long>(st.legs),
              static_cast<unsigned long long>(st.camera_blind_legs), r.plant.path, per_leg);
  check(st.camera_blind_legs >= 1, "0.60 m/s on open floor: legs end for want of vouching (the pulses)", static_cast<double>(st.camera_blind_legs), 1);
  check(st.legs >= 2 && per_leg <= 0.60, "0.60 m/s on open floor: short legs", per_leg, 0.6);
  // and at 0.25 m/s, the open floor is vouched for to the end of a long leg
  Run q;
  q.plant.min_speed = 0.25;
  q.cfg.first_leg_m = 1.0;
  q.cfg.first_leg_heading_rad = 0;
  q.cam = CamMode::kClear;
  q.start();
  for (int i = 0; i < 12000 && !q.ex->ended(); ++i) q.tick();
  check(q.ex->stats().camera_blind_legs == 0 && q.ex->stats().legs_done >= 1, "0.25 m/s on open floor: vouched for, the leg is driven to its end",
        static_cast<double>(q.ex->stats().camera_blind_legs), 0);
}

// ---- the camera's rate (rover-bot#123, fourth part, docs/2026-12-08-camera-explore-rate.md) ----

// (1) a forward look in place of a sweep after a leg driven to its end with the camera vouching: more path in the same time, no contact, and a
// sweep still every fwd_max_in_row stations. With the camera silent (it cannot vouch) there is none.
void fwd_look_test() {
  double path[3] = {0, 0, 0}, t_end[3] = {0, 0, 0};
  std::uint64_t fwd[3] = {0, 0, 0}, stations[3] = {0, 0, 0}, legs[3] = {0, 0, 0}, rolled[3] = {0, 0, 0};
  for (int on = 0; on < 3; ++on) {
    Run r;
    r.cfg.leg_max_m = 0.4;
    r.cfg.fwd_look = on >= 1;
    r.cfg.roll_legs = on == 2;
    r.cfg.fwd_max_in_row = 3;
    r.cfg.max_run_s = 150;
    r.cam = CamMode::kClear;
    r.start();
    int i = 0;
    for (; i < 32000 && !r.ex->ended(); ++i) r.tick();  // 160 s
    const ExploreStats& st = r.ex->stats();
    t_end[on] = i * 0.005;
    std::printf("  forward look variant %d: ended at %.0f s: %s\n", on, t_end[on], r.ex->reason());
    path[on] = r.plant.path;
    fwd[on] = st.fwd_stations;
    stations[on] = st.stations;
    legs[on] = st.legs;
    rolled[on] = st.legs_rolled;
    check(!r.plant.touched_wall, "forward look: no contact");
    check(r.plant.min_wall_gap > 0.05, "forward look: never within 5 cm of a wall", r.plant.min_wall_gap, 0.05);
  }
  std::printf("  rolling legs: %.2f m, %llu legs, %llu stations, %llu legs carried on\n", path[2], static_cast<unsigned long long>(legs[2]),
              static_cast<unsigned long long>(stations[2]), static_cast<unsigned long long>(rolled[2]));
  check(rolled[0] == 0 && rolled[1] == 0, "rolling legs off: none carried on");
  check(rolled[2] >= 3, "rolling legs on: legs were carried on from where the rover was", static_cast<double>(rolled[2]), 3);
  check(t_end[2] < 0.85 * t_end[1] || path[2] > 1.15 * path[1], "rolling legs on: the room is done sooner, or more path, than with the forward looks alone", t_end[2],
        t_end[1]);
  std::printf("  forward look: off %.2f m, %llu legs, %llu stations; on %.2f m, %llu legs, %llu stations (%llu forward looks)\n", path[0],
              static_cast<unsigned long long>(legs[0]), static_cast<unsigned long long>(stations[0]), path[1], static_cast<unsigned long long>(legs[1]),
              static_cast<unsigned long long>(stations[1]), static_cast<unsigned long long>(fwd[1]));
  check(fwd[0] == 0, "forward look off: none", static_cast<double>(fwd[0]), 0);
  check(fwd[1] >= 3, "forward look on: some stations were forward looks", static_cast<double>(fwd[1]), 3);
  check(fwd[1] < stations[1], "forward look on: and some were sweeps (one in four at the most are forward looks in a row)", static_cast<double>(fwd[1]),
        static_cast<double>(stations[1]));
  check(path[1] > 1.25 * path[0], "forward look on: at least a quarter more path in the same time", path[1], 1.25 * path[0]);
  Run s;
  s.cfg.leg_max_m = 0.4;
  s.cfg.fwd_look = true;
  s.cfg.max_run_s = 60;
  s.cam = CamMode::kSilent;
  s.start();
  for (int i = 0; i < 12000 && !s.ex->ended(); ++i) s.tick();
  check(s.ex->stats().fwd_stations == 0, "forward look: none when the camera cannot vouch", static_cast<double>(s.ex->stats().fwd_stations), 0);
}

// ---- the stops of the first real camera-only runs (docs/2026-12-09-camera-stops-real.md) ----
// (a) A leg that the camera stops before it has moved (the pole 0.68 m from the lens, the map not knowing it): with fast_start_stops the stop
// does not back off and does not sweep, it plans again from where the rover stands, and the same stops cost less time. No contact either way.
void start_stop_test() {
  double t_stops[2] = {0, 0};
  std::uint64_t starts[2] = {0, 0}, quick[2] = {0, 0}, stops[2] = {0, 0};
  for (int fast = 0; fast < 2; ++fast) {
    Run r;
    r.cfg.fast_start_stops = fast == 1;
    r.cfg.first_leg_m = 1.0;
    r.cfg.first_leg_heading_rad = 0;
    r.cfg.max_run_s = 200;
    r.plant.poles.push_back(Seg{1.31, 0.3, 1.31, 2.7});
    r.start();
    int i = 0;
    for (; i < 40000 && !r.ex->ended() && r.ex->stats().range_stops_camera < 3; ++i) r.tick();
    const ExploreStats& st = r.ex->stats();
    t_stops[fast] = i * 0.005;
    starts[fast] = st.camera_start_stops;
    quick[fast] = st.quick_stations;
    stops[fast] = st.range_stops_camera;
    std::printf("  start stop, fast %d: %llu camera stops by %.0f s (%llu without moving, %llu quick stations), %s\n", fast,
                static_cast<unsigned long long>(st.range_stops_camera), t_stops[fast], static_cast<unsigned long long>(st.camera_start_stops),
                static_cast<unsigned long long>(st.quick_stations), r.ex->reason());
    check(!r.plant.touched_wall && r.plant.contact_speed < 0, "start stop: no contact", r.plant.contact_speed, 0);
    check(r.sink.logged("explore: camera stop: nearest floor end "), "start stop: the stop is logged with what the camera saw");
    check(std::strcmp(r.ex->stop_by(), "camera") == 0 && r.ex->stop_range_cm() > 30 && r.ex->stop_range_cm() < 72 && r.ex->stop_need_cm() >= 72,
          "start stop: the last stop says camera, the foot's range and the stop distance in force", r.ex->stop_range_cm(), r.ex->stop_need_cm());
  }
  check(starts[0] == 0 && quick[0] == 0, "start stop off: none counted", static_cast<double>(starts[0]), 0);
  check(starts[1] >= 1 && quick[1] >= 1, "start stop on: a stop with no travel was taken as one, with a quick station", static_cast<double>(starts[1]), 1);
  check(stops[1] >= 3 && t_stops[1] < t_stops[0] - 5.0, "start stop on: the same number of stops comes sooner (no back-off, no sweep)", t_stops[1], t_stops[0]);
}

// (b) Everything the camera sees is nearer than the stop distance (poles on every side, the map empty of them): the first verdict "no leg could be
// driven" is put off for a second look when second_looks = 1, the stops are forgotten, and the run ends only at the second round of them.
void second_look_test() {
  double t_end[2] = {0, 0};
  std::uint64_t looks[2] = {0, 0};
  for (int sl = 0; sl < 2; ++sl) {
    Run r;
    r.cfg.fast_start_stops = true;
    r.cfg.second_looks = sl;
    r.cfg.camera_stops_abort = true;
    r.cfg.retry_passes = 0;
    r.cfg.max_aborted_legs = 3;
    r.cfg.look_giveup = 99;
    r.cfg.max_run_s = 250;
    // a pen round the start (0.5, 1.5), 0.81 m from it on three sides and the room's wall on the fourth: the map knows the room, not the pen
    r.plant.poles.push_back(Seg{1.31, 0.69, 1.31, 2.31});
    r.plant.poles.push_back(Seg{0.0, 0.69, 1.31, 0.69});
    r.plant.poles.push_back(Seg{0.0, 2.31, 1.31, 2.31});
    r.start();
    int i = 0;
    for (; i < 50000 && !r.ex->ended(); ++i) r.tick();
    t_end[sl] = i * 0.005;
    looks[sl] = r.ex->stats().second_looks;
    std::printf("  second look %d: ended at %.0f s: %s (%llu camera stops, %llu second looks)\n", sl, t_end[sl], r.ex->reason(),
                static_cast<unsigned long long>(r.ex->stats().range_stops_camera), static_cast<unsigned long long>(looks[sl]));
    check(!r.plant.touched_wall && r.plant.contact_speed < 0, "second look: no contact", r.plant.contact_speed, 0);
    if (sl == 0) check(std::strstr(r.ex->reason(), "no leg could be driven") != nullptr, "second look off: the run ends 'no leg could be driven'");
  }
  check(looks[0] == 0, "second look off: none made", static_cast<double>(looks[0]), 0);
  check(looks[1] == 1, "second look on: one was made", static_cast<double>(looks[1]), 1);
  check(t_end[1] > t_end[0] + 3.0, "second look on: the verdict came later, after a second round", t_end[1], t_end[0]);
}

// (2) a wall the map does not know that every frontier beyond it runs into: camera stops are not "no leg could be driven" (they are counted as
// not aborted), the frontiers behind it are given up, tried once more (retry pass), and the run then ends with the reason of its own: open floor
// the camera could not certify, counted, and not "explored".
void uncertified_end_test() {
  Run r;
  r.cfg.leg_max_m = 0.5;
  r.cfg.fwd_look = true;
  r.cfg.retry_passes = 1;
  r.cfg.camera_stops_abort = false;
  r.cfg.max_run_s = 500;
  r.plant.poles.push_back(Seg{1.6, -0.5, 1.6, 3.7});
  r.start();
  for (int i = 0; i < 110000 && !r.ex->ended(); ++i) r.tick();  // 550 s at most
  const ExploreStats& st = r.ex->stats();
  std::printf("  uncertified end: %s; %llu camera stops (%llu not aborted), %llu given up, %llu retry passes, %d frontiers left, %.2f m\n", r.ex->reason(),
              static_cast<unsigned long long>(st.range_stops_camera), static_cast<unsigned long long>(st.camera_stops_not_aborted),
              static_cast<unsigned long long>(st.giveups), static_cast<unsigned long long>(st.retry_passes), st.frontiers_left, r.plant.path);
  check(r.ex->ended(), "wall behind the map: the run ended");
  check(st.camera_stops_not_aborted >= 2, "wall behind the map: camera stops did not count as aborted legs", static_cast<double>(st.camera_stops_not_aborted), 2);
  check(std::strstr(r.ex->reason(), "no leg could be driven") == nullptr, "wall behind the map: not 'no leg could be driven'");
  check(st.retry_passes == 1, "wall behind the map: the given-up frontiers were tried once more", static_cast<double>(st.retry_passes), 1);
  check(!r.plant.touched_wall, "wall behind the map: no contact");
  // The frontiers beyond the wall are marked no-go by the stops: frontiers with no way to them are open floor, and the run is not "explored".
  check(std::strstr(r.ex->reason(), "open floor the camera could not certify") != nullptr, "wall behind the map: ended as open floor not certified");
  check(!r.ex->explored() && r.ex->stats().uncertified_ends == 1, "wall behind the map: not 'explored', and counted", static_cast<double>(r.ex->stats().uncertified_ends), 1);

  // The same wall with the old rule (camera_stops_abort, the default): the stops count as aborted legs and none is "not aborted".
  Run o;
  o.cfg.leg_max_m = 0.5;
  o.cfg.max_run_s = 200;
  o.plant.poles.push_back(Seg{1.6, -0.5, 1.6, 3.7});
  o.start();
  for (int i = 0; i < 40000 && !o.ex->ended(); ++i) o.tick();
  check(o.ex->stats().range_stops_camera >= 2 && o.ex->stats().camera_stops_not_aborted == 0,
        "wall behind the map, camera_stops_abort: the stops are counted as aborted legs (none is 'not aborted')",
        static_cast<double>(o.ex->stats().camera_stops_not_aborted), 0);

  // A frontier the camera never settles: the map is drawn once, to 0.6 m, and does not grow (the camera sees no floor to certify), the picture
  // says clear. The frontier at the edge is looked at three times and given up, tried once more, and the run ends saying that there is open floor
  // it could not certify: not "explored".
  Run u;
  u.cfg.leg_max_m = 0.5;
  u.cfg.retry_passes = 1;
  u.cfg.max_run_s = 400;
  u.cam = CamMode::kClear;
  u.reveal = false;
  u.world.reveal(u.plant, 0.6);
  u.start();
  for (int i = 0; i < 80000 && !u.ex->ended(); ++i) u.tick();
  const ExploreStats& su = u.ex->stats();
  std::printf("  unsettled frontier: %s; %llu given up, %llu retry passes, %d frontiers left, %.2f m\n", u.ex->reason(),
              static_cast<unsigned long long>(su.giveups), static_cast<unsigned long long>(su.retry_passes), su.frontiers_left, u.plant.path);
  check(u.ex->ended(), "unsettled frontier: the run ended");
  check(su.retry_passes == 1, "unsettled frontier: looked at, hidden, tried again once", static_cast<double>(su.retry_passes), 1);
  check(su.uncertified_ends == 1 && su.frontiers_left >= 1, "unsettled frontier: the end is counted, with the frontiers left", static_cast<double>(su.uncertified_ends), 1);
  check(std::strstr(u.ex->reason(), "open floor the camera could not certify") != nullptr, "unsettled frontier: the reason says so");
  check(!u.ex->explored(), "unsettled frontier: and it is not 'explored'");
  check(!u.plant.touched_wall, "unsettled frontier: no contact");
}

// (3) a frontier farther than a sweep settles (the map is drawn to 0.9 m and does not grow): looked at from the same place, given up at the
// look_giveup-th look; a narrow sweep for a look. Giving up at 2 looks with a 30 degree half-sweep ends the run sooner than 3 looks of 45 degrees, with
// the same end (the frontier counted, not "explored") and no contact.
void look_giveup_test() {
  double t_end[2] = {0, 0};
  std::uint64_t giveups[2] = {0, 0};
  for (int v = 0; v < 2; ++v) {
    Run r;
    r.cfg.leg_max_m = 0.5;
    r.cfg.sweep_half_deg = 45;
    r.cfg.sweep_rate_dps = 25;
    r.cfg.look_r_m = 0.1;  // a sweep settles only what is within 10 cm of the station: the frontier stays and is looked at again
    r.cfg.look_giveup = v == 0 ? 3 : 2;
    r.cfg.look_sweep_half_deg = v == 0 ? 0 : 30;
    r.cfg.retry_passes = 0;
    r.cfg.max_run_s = 400;
    r.cam = CamMode::kClear;
    r.reveal = false;
    r.world.reveal(r.plant, 0.9);
    r.start();
    int i = 0;
    for (; i < 80000 && !r.ex->ended() && r.ex->stats().giveups < 3; ++i) r.tick();  // until the third give-up
    t_end[v] = i * 0.005;
    giveups[v] = r.ex->stats().giveups;
    std::printf("  look give-up %d (sweep %.0f): %llu given up by %.0f s, %llu stations\n", r.cfg.look_giveup, r.cfg.look_sweep_half_deg,
                static_cast<unsigned long long>(giveups[v]), t_end[v], static_cast<unsigned long long>(r.ex->stats().stations));
    check(giveups[v] >= 3, "look give-up: frontiers were given up after looks", static_cast<double>(giveups[v]), 3);
    check(!r.plant.touched_wall, "look give-up: no contact");
  }
  check(t_end[1] < 0.95 * t_end[0], "look give-up: the third give-up comes sooner with 2 looks of 30 degrees than with 3 of 45", t_end[1], 0.95 * t_end[0]);
}

// ---- (b) open floor: the camera says clear ----

void open_floor_test() {
  Run r;
  r.cfg.first_leg_m = 1.0;
  r.cfg.first_leg_heading_rad = 0;
  r.cam = CamMode::kClear;
  r.start();
  for (int i = 0; i < 12000 && !r.ex->ended(); ++i) r.tick();  // 60 s
  const ExploreStats& st = r.ex->stats();
  std::printf("  open floor: %llu legs, %llu done, %.2f m, range stops %llu, blind legs %llu, fastest %.3f m/s\n", static_cast<unsigned long long>(st.legs),
              static_cast<unsigned long long>(st.legs_done), r.plant.path, static_cast<unsigned long long>(st.range_stops),
              static_cast<unsigned long long>(st.camera_blind_legs), r.plant.max_v);
  std::printf("  open floor: %.3f s above 0.103 m/s\n", r.plant.over_s);
  check(st.legs_done >= 1, "open floor: a leg was driven to its end", static_cast<double>(st.legs_done), 1);
  check(st.range_stops == 0, "open floor: no range stop", static_cast<double>(st.range_stops), 0);
  check(st.camera_blind_legs == 0, "open floor: no leg ended for want of the camera", static_cast<double>(st.camera_blind_legs), 0);
  check(r.plant.max_v <= kCapTrue, "open floor: never faster than 0.10 m/s (plus the breakaway floor's overshoot)", r.plant.max_v, kCapTrue);
  check(r.plant.max_v >= 0.08, "open floor: it did drive at about the cap", r.plant.max_v, 0.08);
  check(!r.plant.touched_wall, "open floor: it touched nothing");
}

// ---- (c) the camera stops answering in the middle of a leg ----

void silent_test() {
  Run r;
  r.cfg.first_leg_m = 1.0;
  r.cfg.first_leg_heading_rad = 0;
  r.cam = CamMode::kClear;
  r.start();
  bool silenced = false, ended_leg = false;
  double path_at = 0, path_end = 0, v_late = 0;
  std::int64_t t_silent = 0;
  for (int i = 0; i < 12000 && !r.ex->ended(); ++i) {
    r.tick();
    if (!silenced && r.ex->phase() == Explorer::Phase::kDrive && r.plant.path > 0.1) {
      // (path counts the first turn too, which is none here: the first leg is along the start heading)
      silenced = true;
      r.cam = CamMode::kSilent;
      path_at = r.plant.path;
      t_silent = r.now;
    }
    if (silenced && !ended_leg) {
      if (r.ex->phase() != Explorer::Phase::kDrive) {
        ended_leg = true;
        path_end = r.plant.path;
      } else if (static_cast<double>(r.now - t_silent) / 1e9 > 1.5 && r.plant.last_v > v_late) {
        v_late = r.plant.last_v;
      }
    }
    if (ended_leg && i > 0 && r.ex->stats().camera_blind_legs >= 1) break;
  }
  const ExploreStats& st = r.ex->stats();
  const double travel = path_end - path_at;
  std::printf("  silent: leg ended %.3f m after the camera went quiet, creeping at %.3f m/s, blind legs %llu, creep ticks %llu\n", travel, v_late,
              static_cast<unsigned long long>(st.camera_blind_legs), static_cast<unsigned long long>(st.blind_creep_ticks));
  check(silenced && ended_leg, "silent: the leg ended");
  check(st.camera_blind_legs >= 1, "silent: counted as a leg the camera could not vouch for", static_cast<double>(st.camera_blind_legs), 1);
  check(st.range_stops == 0, "silent: and not a range stop");
  check(travel <= 0.30 + 0.05 + 0.03, "silent: no more than 0.30 m of travel and the stop distance", travel, 0.38);
  check(st.blind_creep_ticks > 0 && v_late > 0 && v_late < 0.075, "silent: it crept", v_late, 0.075);
  check(r.sink.logged("the camera could not vouch"), "silent: the line says the camera could not vouch");
}

// ---- (d) a thing the camera never sees ----

void kerb_test() {
  Run r;
  r.cfg.first_leg_m = 1.0;
  r.cfg.first_leg_heading_rad = 0;
  r.cam = CamMode::kClear;
  r.plant.kerbs.push_back(Seg{1.0, 0.3, 1.0, 2.7});  // a thin leg or a low frame: the body stops on it, the camera says clear
  r.start();
  for (int i = 0; i < 12000 && !r.ex->ended(); ++i) {
    r.tick();
    if (r.plant.contact_speed >= 0 && r.ex->stats().stucks + r.ex->stats().hit_legs >= 1 && r.ex->phase() != Explorer::Phase::kDrive) break;
  }
  const ExploreStats& st = r.ex->stats();
  std::printf("  kerb: contact at %.3f m/s, stucks %llu, hit legs %llu, range stops %llu\n", r.plant.contact_speed,
              static_cast<unsigned long long>(st.stucks), static_cast<unsigned long long>(st.hit_legs), static_cast<unsigned long long>(st.range_stops));
  check(r.plant.contact_speed >= 0, "kerb: it did touch it (the camera did not see it)");
  check(r.plant.contact_speed <= kCapTrue, "kerb: at 0.10 m/s or less (plus the breakaway floor's overshoot)", r.plant.contact_speed, kCapTrue);
  check(st.range_stops == 0, "kerb: not the camera's stop");
  check(st.hit_legs + st.stucks >= 1, "kerb: the hit rule or STUCK ended the leg", static_cast<double>(st.hit_legs + st.stucks), 1);
}

// ---- the creeping probe (seam_probe.hpp): a leg the camera would stop at a wide floor end goes on at the creep for 0.4 m ----

void probe_decision_test() {
  // The trigger is the floor model's soft state ("unknown, floor-like") on every foot band across the corridor, and the width; nothing else.
  SeamProbeParams p;
  CameraRangeIn s;
  s.foot = true;
  s.bands_foot = 8;
  s.foot_soft_bands = 8;
  check(seam_probe_qualifies(p, s), "probe: every foot band in the corridor soft, wide: qualifies");
  s.foot_up_bands = 5;
  s.foot_tex_bands = 0;
  check(seam_probe_qualifies(p, s), "probe: the old v1 cues (upright, texture) are not asked");
  s.foot_soft_bands = 7;
  check(!seam_probe_qualifies(p, s), "probe: one band not soft: does not");
  s.foot_soft_bands = 5;
  s.bands_foot = 5;
  check(!seam_probe_qualifies(p, s), "probe: narrow (5 bands, all soft): does not");
  s.bands_foot = 8;
  s.foot_soft_bands = 8;
  s.bands_clear = 1;
  check(!seam_probe_qualifies(p, s), "probe: clear floor beside it in the corridor: does not");
  // Model v1 has no soft state: a frame that passed the old v1 rule (wide, textured, nothing upright) no longer qualifies.
  CameraRangeIn u;
  u.foot = true;
  u.bands_foot = 8;
  u.foot_tex_bands = 8;
  check(!seam_probe_qualifies(p, u), "probe: the old v1 rule's frame without the soft state: does not");
  check(seam_probe_v1_rule(u), "probe: (the old v1 rule, kept for the seam log, would have taken it)");
}

void probe_run_test() {
  // A second carpet: the camera sees a wide foot at 1.6 m, nothing blocks.
  Run f;
  f.cfg.first_leg_m = 2.0;
  f.cfg.first_leg_heading_rad = 0;
  f.cfg.seam_probe.enabled = true;
  f.cfg.camera.near_approach = true;
  f.cfg.max_run_s = 200;
  f.wide_foot = true;
  f.plant.seams.push_back(Seg{1.6, 1.0, 1.6, 2.2});
  f.start();
  for (int i = 0; i < 24000 && !f.ex->ended() && f.plant.x < 2.2; ++i) f.tick();
  const ExploreStats& sf = f.ex->stats();
  std::printf("  probe, second carpet: %llu probes, %llu crossed, %llu contact, x %.2f m, %llu camera stops\n", static_cast<unsigned long long>(sf.probes),
              static_cast<unsigned long long>(sf.probes_crossed), static_cast<unsigned long long>(sf.probes_contact), f.plant.x,
              static_cast<unsigned long long>(sf.range_stops_camera));
  for (const std::string& l : f.sink.log_lines)
    if (l.find("probe") != std::string::npos) std::printf("    %s\n", l.c_str());
  // (a second probe may follow along the line when the body turns down it: the stand-in's line is one long segment)
  check(sf.probes >= 1 && sf.probes_crossed == sf.probes && sf.probes_contact == 0, "probe, second carpet: every probe moved freely", static_cast<double>(sf.probes_crossed), 1);
  check(f.plant.x > 1.7, "probe, second carpet: the body went over the line", f.plant.x, 1.7);
  check(!f.plant.touched_wall, "probe, second carpet: no contact");

  // The same foot with a solid thing under it (a low carpet-coloured box): contact, backed off, marked, no second probe at the place.
  Run s;
  s.cfg.first_leg_m = 2.0;
  s.cfg.first_leg_heading_rad = 0;
  s.cfg.seam_probe.enabled = true;
  s.cfg.camera.near_approach = true;
  s.cfg.max_run_s = 300;
  s.wide_foot = true;
  s.plant.poles.push_back(Seg{1.6, 1.0, 1.6, 2.2});
  s.start();
  for (int i = 0; i < 40000 && !s.ex->ended(); ++i) s.tick();
  const ExploreStats& ss = s.ex->stats();
  std::printf("  probe, box: %llu probes, %llu crossed, %llu contact, x max %.2f m, %llu stucks, %llu hit legs\n", static_cast<unsigned long long>(ss.probes),
              static_cast<unsigned long long>(ss.probes_crossed), static_cast<unsigned long long>(ss.probes_contact), s.plant.x, static_cast<unsigned long long>(ss.stucks),
              static_cast<unsigned long long>(ss.hit_legs));
  check(ss.probes_contact >= 1, "probe, box: a probe ended by contact (the body stopped on it, backed off, marked it)", static_cast<double>(ss.probes_contact), 1);
  // never twice at one place: every probe began more than 0.30 m from every other
  std::vector<std::pair<double, double>> starts;
  for (const std::string& l : s.sink.log_lines) {
    const std::size_t at = l.find(" from (");
    double px = 0, py = 0;
    if (l.find("explore: probe ") == 0 && at != std::string::npos && std::sscanf(l.c_str() + at, " from (%lf, %lf)", &px, &py) == 2) starts.emplace_back(px, py);
  }
  bool apart = starts.size() == ss.probes;
  for (std::size_t i = 0; i < starts.size(); ++i)
    for (std::size_t j = i + 1; j < starts.size(); ++j)
      if (std::hypot(starts[i].first - starts[j].first, starts[i].second - starts[j].second) <= 0.30) apart = false;
  check(apart, "probe, box: no place probed twice", static_cast<double>(starts.size()), static_cast<double>(ss.probes));

  // A narrow foot (three bands): never probed.
  Run n;
  n.cfg.first_leg_m = 2.0;
  n.cfg.first_leg_heading_rad = 0;
  n.cfg.seam_probe.enabled = true;
  n.cfg.camera.near_approach = true;
  n.cfg.max_run_s = 100;
  n.plant.poles.push_back(Seg{1.6, 0.0, 1.6, 3.0});
  n.start();
  for (int i = 0; i < 20000 && !n.ex->ended(); ++i) n.tick();
  check(n.ex->stats().probes == 0 && !n.plant.touched_wall, "probe, narrow foot: never probed, no contact", static_cast<double>(n.ex->stats().probes), 0);

  // The second carpet with the soft answer on every second frame only (it flickers, as the real answer does at obstacles): never three in a row, never probed.
  Run k;
  k.cfg.first_leg_m = 2.0;
  k.cfg.first_leg_heading_rad = 0;
  k.cfg.seam_probe.enabled = true;
  k.cfg.camera.near_approach = true;
  k.cfg.max_run_s = 100;
  k.wide_foot = true;
  k.soft_flicker = true;
  k.plant.seams.push_back(Seg{1.6, 1.0, 1.6, 2.2});
  k.start();
  for (int i = 0; i < 20000 && !k.ex->ended(); ++i) k.tick();
  std::printf("  probe, flickering soft answer: %llu probes, x max %.2f m, %llu camera stops\n", static_cast<unsigned long long>(k.ex->stats().probes), k.plant.x,
              static_cast<unsigned long long>(k.ex->stats().range_stops_camera));
  check(k.ex->stats().probes == 0, "probe, flickering soft answer: never probed", static_cast<double>(k.ex->stats().probes), 0);
}

// ---- the probe's time-of-flight half (tof_probe.hpp): nothing standing in the probe's reach ----

// A straight drive along +x at y = 0, the axle from x0 to x1 at 0.2 m/s, frames 15 a second from TofWorld through the mapper's corridor (the close
// approach's corridor, 0.10 m each side); the leg's along is x. Then the test at the stop as begin_probe makes it: the camera's foot at seam_x, the probe
// to the foot's last range (0.55 m from the lens: the blind strip) less the lens's 0.13 m plus 0.40 m, the rest gap 0.08 m.
struct ProbeLook {
  TofProbeVerdict v = TofProbeVerdict::kNoFrame;
  TofRangeIn last;
  TofProbeSight sight;
  double sensor_g = 0, reach_g = 0;
};

ProbeLook probe_look(const std::vector<TofObject>& objs, double x0, double x1, double seam_x, double noise = 0.0) {
  TofMapConfig mc;
  mc.mount = g_probe_mount;
  mc.enabled = true;
  mc.corridor_half_m = 0.10;
  mc.corridor_centre_deg = std::atan(0.10) * 180.0 / kPi + 2.8125;
  TofLayer layer(mc, 0.05);
  TofWorld w;
  w.objects = objs;
  w.p.noise_scale = noise;
  std::mt19937_64 rng(11);
  const TofFloorBand band = tof_floor_band(mc.mount, 8);
  ProbeLook r;
  std::int64_t t = 1000000000;
  for (double x = x0; x <= x1 + 1e-9; x += 0.2 / 15.0, t += 66666667) {
    const TofFrame f = w.frame(layer.geometry(), x + g_probe_sensor_m, 0.0, 0.0, static_cast<std::uint64_t>(t), &rng);
    TofContext ctx;
    ctx.ok = true;
    ctx.x = x;
    layer.apply(f, ctx, [](int, int, int) {});
    r.last = layer.range();
    r.sight.add(r.last, x + g_probe_sensor_m, band);
  }
  r.sensor_g = x1 + g_probe_sensor_m;
  const double probe_d = (g_probe_blind_m - g_probe_lens_m) + 0.40;  // begin_probe: the foot's range (the blind strip's edge) less the lens's lead, plus the creep
  r.reach_g = x1 + probe_d + 0.10 + 0.08;
  r.v = tof_probe_check(r.sight, true, r.last, r.sensor_g, std::max(x1 + 0.10, seam_x - 0.10), r.reach_g, band);
  return r;
}

TofObject tof_box_face(double x, double half_w, double h, double rho = 0.5) {
  TofObject o;
  o.x0 = x;
  o.y0 = -half_w;
  o.x1 = x;
  o.y1 = half_w;
  o.height = h;
  o.rho = rho;
  return o;
}

TofObject tof_post(double x, double y, double r, double h) {
  TofObject o;
  o.post = true;
  o.cx = x;
  o.cy = y;
  o.r = r;
  o.height = h;
  return o;
}

void probe_tof_rule_test() {
  // The geometry (tof_geometry.hpp, 8 x 8, 0.165 m, level): the lowest row's cone reaches the floor from 0.40 m, its centre ray at 0.46 m.
  const TofFloorBand band = tof_floor_band(old_mast_tof_mount(), 8);
  std::printf("  probe tof: the lowest row looks at the floor from %.3f to %.3f m of the sensor\n", band.lo_m, band.hi_m);
  check(std::fabs(band.lo_m - 0.398) < 0.003 && std::fabs(band.hi_m - 0.461) < 0.003, "probe tof: the lowest row's floor band is 0.40 to 0.46 m", band.lo_m, band.hi_m);
  TofMount up = old_mast_tof_mount();
  up.pitch_deg = 2.0;
  check(tof_floor_band(up, 8).hi_m > 0.50, "probe tof: a mount 2 degrees nose-up moves it past 0.50 m (the doc's bench item 3)", tof_floor_band(up, 8).hi_m, 0.50);

  // The height that is "standing": a board across the corridor 1.6 m out, approached from 0.6 m to a stop at the rest gap (the axle at 1.354 m),
  // no noise. The smallest that a frame of the approach calls an obstacle.
  const double seam = 1.6, stop = seam - 0.146 - 0.10;
  double seen_min = -1;
  for (double h = 0.005; h <= 0.0801; h += 0.005) {
    const ProbeLook r = probe_look({tof_box_face(seam, 0.3, h)}, 0.6, stop, seam);
    if (r.sight.standing_g < r.reach_g && seen_min < 0) seen_min = h;
  }
  std::printf("  probe tof: the lowest board a frame of the approach calls standing: %.1f cm\n", seen_min * 100.0);
  check(seen_min > 0 && seen_min <= 0.035, "probe tof: a board 3.5 cm high or more is standing", seen_min, 0.035);
  check(seen_min >= 0.015, "probe tof: a carpet's edge (1 cm) is not", seen_min, 0.015);

  // (a) a floor change with nothing standing (the second carpet is flat: not in the sensor's world): may trigger.
  const ProbeLook flat = probe_look({}, 0.6, stop, seam);
  check(flat.v == TofProbeVerdict::kClear, "probe tof: floor change, nothing standing: may begin", static_cast<double>(flat.v), 0);
  const ProbeLook flat_n = probe_look({}, 0.6, stop, seam, 1.0);
  check(flat_n.v == TofProbeVerdict::kClear, "probe tof: ... with the datasheet's noise too", static_cast<double>(flat_n.v), 0);
  // (b) obstacles: a box 0.30 m high at the seam; a 4 cm board at the seam (the newest frame no longer sees it: under the lowest row's cone); a
  // thin post (a chair leg: 2.5 cm across, 0.30 m high) in the corridor 0.25 m past the seam.
  const ProbeLook box = probe_look({tof_box_face(seam, 0.3, 0.30)}, 0.6, stop, seam);
  check(box.v == TofProbeVerdict::kStanding, "probe tof: a box at the seam: must not begin", static_cast<double>(box.v), 0);
  const ProbeLook low = probe_look({tof_box_face(seam, 0.3, 0.04)}, 0.6, stop, seam);
  check(low.v == TofProbeVerdict::kStanding, "probe tof: a 4 cm board at the seam: must not begin", static_cast<double>(low.v), 0);
  check(!low.last.obstacle, "probe tof: ... though the frame at the stop no longer sees it (the leg's frames do)");
  const ProbeLook leg = probe_look({tof_post(seam + 0.25, 0.04, 0.0125, 0.30)}, 0.6, stop, seam);
  check(leg.v == TofProbeVerdict::kStanding, "probe tof: a thin post in the corridor past the seam: must not begin", static_cast<double>(leg.v), 0);
  // (c) mixed zones: the same post outside the corridor (0.30 m to the side) is not in the way; a black box (2 % reflectance: its zones are
  // silent) past the seam is not "nothing standing": the floor beyond is not certified.
  // (0.30 m to the side: in the sensor's view while it is more than 0.72 m away, in a column whose cone never touches the corridor. At 0.20 m to the
  // side the cone of the column that sees it touches the corridor from 1 m away, and that counts: what the zone says is anywhere in its cone.)
  const ProbeLook side = probe_look({tof_post(seam + 0.25, 0.30, 0.0125, 0.30)}, 0.6, stop, seam);
  check(side.v == TofProbeVerdict::kClear, "probe tof: a post beside the corridor: may begin", static_cast<double>(side.v), 0);
  const ProbeLook side_in = probe_look({tof_post(seam + 0.25, 0.06, 0.0125, 0.30)}, 0.6, stop, seam);
  check(side_in.v == TofProbeVerdict::kStanding, "probe tof: ... and 0.06 m to the side (inside the corridor's 0.10 m): must not", static_cast<double>(side_in.v), 0);
  const ProbeLook dark = probe_look({tof_box_face(seam + 0.30, 0.3, 0.30, 0.005)}, 0.6, stop, seam);
  std::printf("  probe tof: black box past the seam: %s (certified %.2f m)\n", tof_probe_verdict_name(dark.v), dark.last.clear_to_m);
  check(dark.v != TofProbeVerdict::kClear, "probe tof: a black box past the seam: must not begin", static_cast<double>(dark.v), 0);
  TofObject part = tof_box_face(seam + 0.1, 0.3, 0.30);
  part.y0 = 0.03;  // a box over one side of the corridor only (the other side open)
  const ProbeLook one_side = probe_look({part}, 0.6, stop, seam);
  check(one_side.v == TofProbeVerdict::kStanding, "probe tof: a box over half the corridor: must not begin", static_cast<double>(one_side.v), 0);
  // (d) a leg that starts too near the seam: the lowest row never looked at the floor there; and no fresh frame.
  const ProbeLook close = probe_look({}, stop - 0.05, stop, seam);
  check(close.v == TofProbeVerdict::kNotSwept, "probe tof: a leg begun 5 cm short of the stop: the seam was not looked at, refused", static_cast<double>(close.v), 0);
  check(tof_probe_check(flat.sight, false, flat.last, flat.sensor_g, seam - 0.1, flat.reach_g, band) == TofProbeVerdict::kNoFrame, "probe tof: no fresh frame: refused");
  // While creeping: a return nearer than the reach that is left halts it; the wall beyond does not.
  TofRangeIn in;
  in.answered = true;
  in.obstacle = true;
  in.range_m = 0.50;
  check(tof_probe_halts(true, in, 1.5, 2.2), "probe tof: creeping, something at 0.50 m inside the reach: halts");
  in.range_m = 0.80;
  check(!tof_probe_halts(true, in, 1.5, 2.2), "probe tof: creeping, the wall past the reach: goes on");
  check(tof_probe_halts(false, in, 1.5, 2.2), "probe tof: creeping, no fresh frame: halts");
}

// The same rule with the new head's sensor (0.119 m up, 23 mm ahead of the pan axis, 21 mm left; rover-bot#226): the lowest row meets the floor nearer
// (0.29 to 0.33 m), so a thing is seen standing from a lower height and the sensor's floor band is passed nearer the seam. Printed for
// docs/2026-12-14-new-head-geometry.md.
void probe_tof_new_head_test() {
  g_probe_mount = TofMount();
  g_probe_blind_m = 0.3095;
  g_probe_lens_m = 0.107;
  g_probe_sensor_m = 0.103;
  const TofFloorBand band = tof_floor_band(g_probe_mount, 8);
  std::printf("  probe tof, new head: the lowest row looks at the floor from %.3f to %.3f m of the sensor\n", band.lo_m, band.hi_m);
  check(std::fabs(band.lo_m - 0.2873) < 0.004 && std::fabs(band.hi_m - 0.3326) < 0.004, "probe tof, new head: the lowest row's floor band is 0.29 to 0.33 m", band.lo_m, band.hi_m);
  const double seam = 1.6, stop = seam - 0.146 - 0.10;
  double seen_min = -1;
  for (double h = 0.0025; h <= 0.0801; h += 0.0025) {
    const ProbeLook r = probe_look({tof_box_face(seam, 0.3, h)}, 0.6, stop, seam);
    if (r.sight.standing_g < r.reach_g && seen_min < 0) seen_min = h;
  }
  std::printf("  probe tof, new head: the lowest board a frame of the approach calls standing: %.2f cm (the old mast's: 1.5)\n", seen_min * 100.0);
  // The probe's length follows the mount (rover-bot#226 PR 2): begin_probe makes it (the foot's last range less the lens's lead) + 0.40 m, and the foot's last range in
  // the blind strip IS the strip's edge, 0.3095 m here (0.55 m on the old mast). The earlier version of this test used the old mast's 0.55 - 0.13 for the new head too,
  // which made the probe 0.82 m (0.87 m from the sensor): beyond the 0.76 m the sensor's three lowest rows (0.33, 0.46, 0.78 m) certify, "not certified" for ever.
  // With the new head's own strip the probe is 0.59 m and needs 0.67 m from the sensor, which is certified.
  const ProbeLook flat = probe_look({}, 0.6, stop, seam);
  std::printf("  probe tof, new head: floor change, nothing standing: %s (certified %.2f m ahead of the sensor, the probe needs %.2f m)\n",
              tof_probe_verdict_name(flat.v), flat.last.clear_to_m, flat.reach_g - flat.sensor_g);
  check(flat.v == TofProbeVerdict::kClear, "probe tof, new head: floor change, nothing standing: certified, the probe may begin", static_cast<double>(flat.v), 0);
  check(flat.reach_g - flat.sensor_g <= flat.last.clear_to_m + 1e-9, "probe tof, new head: the probe's reach is within the certified reach", flat.reach_g - flat.sensor_g, flat.last.clear_to_m);
  {  // what the old mast's strip would have asked of the new head's sensor: the earlier finding, kept as a number
    g_probe_blind_m = 0.55;
    g_probe_lens_m = 0.13;
    const ProbeLook stale = probe_look({}, 0.6, stop, seam);
    std::printf("  probe tof, new head with the old strip's length: %s (needs %.2f m)\n", tof_probe_verdict_name(stale.v), stale.reach_g - stale.sensor_g);
    check(stale.v == TofProbeVerdict::kNotCertified, "probe tof, new head: the old strip's length is not certified (why the length follows the mount)", static_cast<double>(stale.v), 0);
    g_probe_blind_m = 0.3095;
    g_probe_lens_m = 0.107;
  }
  const ProbeLook box = probe_look({tof_box_face(seam, 0.3, 0.30)}, 0.6, stop, seam);
  check(box.v == TofProbeVerdict::kStanding, "probe tof, new head: a box at the seam: must not begin", static_cast<double>(box.v), 0);
  const ProbeLook low = probe_look({tof_box_face(seam, 0.3, 0.04)}, 0.6, stop, seam);
  check(low.v == TofProbeVerdict::kStanding, "probe tof, new head: a 4 cm board at the seam: must not begin", static_cast<double>(low.v), 0);
  g_probe_mount = old_mast_tof();
  g_probe_blind_m = 0.55;
  g_probe_lens_m = 0.13;
  g_probe_sensor_m = 0.135;
}

void probe_tof_run_test() {
  // The explorer with the sensor (cfg.tof_range): the probe_run_test scenes again.
  auto run = [](bool seam, double pole_h, std::vector<TofObject> extra, double max_s, const char* name) {
    Run r;
    r.cfg.first_leg_m = 2.0;
    r.cfg.first_leg_heading_rad = 0;
    r.cfg.seam_probe.enabled = true;
    r.cfg.camera.near_approach = true;
    r.cfg.max_run_s = max_s;
    r.wide_foot = true;
    r.tof_on = true;
    r.tof_pole_h = pole_h;
    r.tof_extra = std::move(extra);
    if (seam) r.plant.seams.push_back(Seg{1.6, 1.0, 1.6, 2.2});
    else r.plant.poles.push_back(Seg{1.6, 1.0, 1.6, 2.2});
    r.start();
    for (int i = 0; i < static_cast<int>(max_s * 200) && !r.ex->ended() && r.plant.x < 2.2; ++i) r.tick();
    const ExploreStats& st = r.ex->stats();
    std::printf("  probe tof, %s: %llu probes (%llu crossed, %llu contact), %llu refused by the sensor, %llu halted by it, x %.2f m, %llu sensor stops, contact %s\n",
                name, static_cast<unsigned long long>(st.probes), static_cast<unsigned long long>(st.probes_crossed), static_cast<unsigned long long>(st.probes_contact),
                static_cast<unsigned long long>(st.probes_tof_refused), static_cast<unsigned long long>(st.probes_tof_halted), r.plant.x,
                static_cast<unsigned long long>(st.range_stops_tof), r.plant.touched_wall || r.plant.contact_speed >= 0 ? "yes" : "no");
    for (const std::string& l : r.sink.log_lines)
      if (l.find("probe") != std::string::npos) std::printf("    %s\n", l.c_str());
    return r.ex->stats();
  };
  // (a) the second carpet, nothing standing: probed and crossed.
  {
    const ExploreStats st = run(true, 0.30, {}, 200, "second carpet");
    check(st.probes >= 1 && st.probes_crossed >= 1 && st.probes_contact == 0 && st.probes_tof_halted == 0, "probe tof, second carpet: probed and crossed",
          static_cast<double>(st.probes_crossed), 1);
  }
  // (b) a box 0.30 m high under the same soft foot: never probed (the sensor's stop or its refusal), no contact.
  {
    const ExploreStats st = run(false, 0.30, {}, 200, "box");
    check(st.probes == 0 && st.probes_contact == 0, "probe tof, box: never probed", static_cast<double>(st.probes), 0);
  }
  // (b') a board 4 cm high (the camera's foot, soft; under the sensor's rows when close): refused, never probed.
  {
    const ExploreStats st = run(false, 0.04, {}, 200, "4 cm board");
    check(st.probes == 0 && st.probes_tof_refused >= 1, "probe tof, 4 cm board: refused by the sensor, never probed", static_cast<double>(st.probes_tof_refused), 1);
  }
  // (c) mixed: the second carpet with a thin post in the corridor 0.25 m past it (the camera's foot is the seam, the post is the sensor's only): refused.
  // (A post beside the corridor is the rule test's: the stand-in's path wanders by a few degrees, which decides whether a post 0.2 m aside is in it.)
  {
    const ExploreStats st = run(true, 0.30, {tof_post(1.85, 1.52, 0.0125, 0.30)}, 200, "second carpet, post in the way");
    check(st.probes == 0 && st.probes_tof_refused >= 1, "probe tof, post in the way past the seam: refused", static_cast<double>(st.probes), 0);
  }
}

// ---- the probe at a no-floor stop (rover-bot#123 Next 1b, 1c): the twin's order of events ----
// The picture's bottom row reaches the seam (the second carpet at x = 1.6 m) before the close approach would stop: from 0.69 m from the lens (the twin's
// bottom row) every frame says "model does not describe the floor", so the leg stops on the no-floor rule about 0.6 m before the seam, with the seam's
// foot remembered and the probe's camera trigger held up to the stop. The stand-in has the real camera's blind strip as well.
struct NofloorProbe {
  ExploreStats st;
  double begin_x = -1, end_x = -1;  // the axle where the first probe began and where it ended (-1: did not)
  double foot_x = -1;               // the remembered foot the first probe was begun for (from its log line)
  bool at_nofloor = false;          // the first probe was begun at a no-floor stop (its log line says so)
  bool first_abandoned = false;     // the first probe ended by "the map changed under the leg"
  bool contact = false;
  int nofloor_stops = 0;            // camera stops by the no-floor rule
};

NofloorProbe nofloor_probe_run(bool cross, bool tof, double nofloor_m, std::vector<TofObject> extra, std::vector<std::pair<double, double>> cells,
                               double max_s, const char* name) {
  Run r;
  r.cfg.first_leg_m = 2.0;
  r.cfg.first_leg_heading_rad = 0;
  r.cfg.seam_probe.enabled = cross;
  r.cfg.camera.near_approach = true;
  r.cfg.max_run_s = max_s;
  r.wide_foot = true;
  r.blind_strip = true;
  r.cam_noise = 0.03;
  r.seam_nofloor_m = nofloor_m;
  r.tof_on = tof;
  r.tof_extra = std::move(extra);
  r.probe_cells = std::move(cells);
  r.plant.seams.push_back(Seg{1.6, 1.0, 1.6, 2.2});
  r.start();
  NofloorProbe o;
  for (int i = 0; i < static_cast<int>(max_s * 200) && !r.ex->ended() && r.plant.x < 2.4; ++i) {
    const std::uint64_t probes = r.ex->stats().probes, ended = r.ex->stats().probes_crossed + r.ex->stats().probes_contact;
    const std::size_t lines = r.sink.log_lines.size();
    r.tick();
    if (probes == 0 && r.ex->stats().probes == 1) o.begin_x = r.plant.x;
    if (o.end_x < 0 && o.begin_x >= 0 && r.ex->stats().probes_crossed + r.ex->stats().probes_contact > ended) o.end_x = r.plant.x;
    for (std::size_t k = lines; k < r.sink.log_lines.size(); ++k)
      if (o.begin_x >= 0 && o.end_x < 0 && r.sink.log_lines[k].find("the map changed under the leg") != std::string::npos) {
        o.first_abandoned = true;
        o.end_x = r.plant.x;
      }
  }
  o.st = r.ex->stats();
  o.contact = r.plant.touched_wall || r.plant.contact_speed >= 0;
  for (const std::string& l : r.sink.log_lines) {
    if (l.find("explore: camera stop: no floor in the picture") == 0) ++o.nofloor_stops;  // (with a foot remembered too: camera_nofloor_stops does not count those)
    double px = 0, py = 0, ahead = 0;
    const std::size_t at = l.find("past the remembered foot, ");
    const std::size_t from = l.find(" from (");
    if (l.find("explore: probe 1:") == 0 && at != std::string::npos && from != std::string::npos &&
        std::sscanf(l.c_str() + at, "past the remembered foot, %lf cm ahead of the front", &ahead) == 1 && std::sscanf(l.c_str() + from, " from (%lf, %lf)", &px, &py) == 2) {
      o.foot_x = px + r.cfg.camera.body_front_m + ahead / 100.0;
      o.at_nofloor = l.find("at a no-floor stop") != std::string::npos;
    }
  }
  std::printf("  probe at a no-floor stop, %s: %llu probes (%llu crossed, %llu contact, %llu refused by the sensor), %d no-floor stops, %llu map abandons, "
              "probe from x %.2f to %.2f m (foot %.2f m), contact %s\n",
              name, static_cast<unsigned long long>(o.st.probes), static_cast<unsigned long long>(o.st.probes_crossed),
              static_cast<unsigned long long>(o.st.probes_contact), static_cast<unsigned long long>(o.st.probes_tof_refused), o.nofloor_stops,
              static_cast<unsigned long long>(o.st.map_abandons), o.begin_x, o.end_x, o.foot_x, o.contact ? "yes" : "no");
  for (const std::string& l : r.sink.log_lines)
    if (l.find("probe") != std::string::npos || l.find("no floor in the picture") != std::string::npos || l.find("map changed") != std::string::npos)
      std::printf("    %s\n", l.c_str());
  return o;
}

void probe_nofloor_test() {
  const double body_front = CameraStopConfig().body_front_m, len = SeamProbeParams().len_m;
  // (a) cross, the sensor, the seam's foot remembered: the no-floor stop begins the probe; the front goes no more than 0.40 m past the remembered foot,
  // and the axle over the seam.
  {
    const NofloorProbe o = nofloor_probe_run(true, true, 0.69, {}, {}, 120, "cross");
    check(o.st.probes >= 1 && o.at_nofloor, "probe at a no-floor stop: begun there", static_cast<double>(o.st.probes), 1);
    check(o.begin_x > 0 && o.begin_x < 1.6 - 0.45, "probe at a no-floor stop: begun before the close approach's place", o.begin_x, 1.6 - 0.45);
    check(o.foot_x > 1.6 - 0.10 && o.foot_x < 1.6 + 0.10, "probe at a no-floor stop: the remembered foot is the seam", o.foot_x, 1.6);
    check(o.end_x > 0 && o.end_x + body_front <= o.foot_x + len + 0.02 && o.end_x + body_front >= o.foot_x + len - 0.05,
          "probe at a no-floor stop: the front 0.40 m past the remembered foot, no more", o.end_x + body_front - o.foot_x, len);
    check(o.st.probes_crossed >= 1 && o.end_x > 1.6, "probe at a no-floor stop: crossed, the axle over the seam", o.end_x, 1.6);
    check(!o.contact && o.st.probes_contact == 0, "probe at a no-floor stop: no contact");
  }
  // (b) observe: the same no-floor stop, no probe.
  {
    const NofloorProbe o = nofloor_probe_run(false, true, 0.69, {}, {}, 60, "observe");
    check(o.st.probes == 0 && o.nofloor_stops >= 1, "probe at a no-floor stop, observe: stopped by the no-floor rule, no probe", static_cast<double>(o.st.probes), 0);
  }
  // (c) no remembered foot: the bottom row is on the seam from 1.05 m (beyond trust_m, so no foot is remembered; the trigger still holds): no probe.
  {
    const NofloorProbe o = nofloor_probe_run(true, true, 1.05, {}, {}, 60, "no remembered foot");
    check(o.st.probes == 0 && o.nofloor_stops >= 1, "probe at a no-floor stop, no remembered foot: no probe", static_cast<double>(o.st.probes), 0);
  }
  // (d) without the sensor (camera only, as before): a no-floor stop is not offered the probe.
  {
    const NofloorProbe o = nofloor_probe_run(true, false, 0.69, {}, {}, 60, "no sensor");
    check(o.st.probes == 0 && o.nofloor_stops >= 1, "probe at a no-floor stop, no sensor: no probe", static_cast<double>(o.st.probes), 0);
  }
  // (e) the sensor does not vouch (a thin post in the corridor 0.25 m past the seam): refused, no probe.
  {
    const NofloorProbe o = nofloor_probe_run(true, true, 0.69, {tof_post(1.85, 1.5, 0.0125, 0.30)}, {}, 60, "post past the seam");
    check(o.st.probes == 0 && o.st.probes_tof_refused >= 1, "probe at a no-floor stop, post past the seam: refused by the sensor", static_cast<double>(o.st.probes), 0);
  }
  // The map's marks of the probe's own seam (rover-bot#123): the mapper writes the seam's foot as it creeps. (f) cells on the seam across the corridor,
  // occupied once the probe has begun: not abandoned, crossed. (g) a cell in the probe's way 0.25 m past the seam (not its seam): abandoned.
  {
    std::vector<std::pair<double, double>> seam_cells;
    for (double y = 1.30; y <= 1.70; y += 0.05) seam_cells.emplace_back(1.61, y);
    const NofloorProbe o = nofloor_probe_run(true, true, 0.69, {}, seam_cells, 120, "the map marks its seam");
    check(o.st.probes >= 1 && !o.first_abandoned && o.st.probes_crossed >= 1 && o.end_x > 1.6, "probe, the map marks its own seam: not abandoned, crossed",
          o.end_x, 1.6);
  }
  {
    std::vector<std::pair<double, double>> past;
    for (double y = 1.35; y <= 1.65; y += 0.05) past.emplace_back(1.86, y);
    const NofloorProbe o = nofloor_probe_run(true, true, 0.69, {}, past, 60, "the map marks its way past the seam");
    check(o.st.probes >= 1 && o.first_abandoned && o.end_x < 1.86 - body_front, "probe, the map marks its way past the seam: abandoned", o.end_x, 1.86 - body_front);
  }
}

// ---- no camera evidence yet: an empty map is not an explored room ----

void no_evidence_test() {
  Run r;
  r.reveal = false;
  r.feed_camera = false;
  r.start();
  for (int i = 0; i < 12000 && !r.ex->ended(); ++i) r.tick();  // 60 s
  std::printf("  no evidence: %s (explored %d, legs %llu)\n", r.ex->reason(), r.ex->explored() ? 1 : 0, static_cast<unsigned long long>(r.ex->stats().legs));
  check(r.ex->ended(), "no evidence: the run ended");
  check(!r.ex->explored() && std::strstr(r.ex->reason(), "no camera evidence") != nullptr, "no evidence: its own reason, not 'explored'");
  check(std::strstr(r.ex->reason(), "no frontier left") == nullptr, "no evidence: never 'no frontier left'");
  check(r.ex->stats().legs == 0 && r.plant.path < 0.01, "no evidence: nothing was driven", r.plant.path, 0.01);
}

// ---- (e) camera_range off: the frames are ignored and the run is the sonar's ----

struct Snap {
  double x, y, th, path;
  std::uint64_t legs, stops, creep, blind;
};

Snap sonar_run(bool with_camera_frames) {
  Run r;
  r.cfg.camera_range = false;
  r.feed_camera = with_camera_frames;
  r.cfg.first_leg_m = 1.0;
  r.cfg.first_leg_heading_rad = 0;
  r.plant.poles.push_back(Seg{1.6, 0.3, 1.6, 2.7});
  r.sonar_on = true;  // the sonar is back for this run
  r.start();
  for (int i = 0; i < 4000 && !r.ex->ended(); ++i) r.tick();
  const ExploreStats& st = r.ex->stats();
  check(st.range_stops_camera == 0 && st.camera_blind_legs == 0 && st.camera_frames_used == 0, "sonar mode: the camera's counters stay zero");
  return Snap{r.plant.x, r.plant.y, r.plant.th, r.plant.path, st.legs, st.range_stops, st.creep_ticks, st.blind_creep_ticks};
}

void sonar_unchanged_test() {
  const Snap a = sonar_run(false), b = sonar_run(true);
  std::printf("  sonar mode: %llu legs, %llu sonar stops, path %.3f m, with and without camera frames\n", static_cast<unsigned long long>(a.legs),
              static_cast<unsigned long long>(a.stops), a.path);
  check(a.x == b.x && a.y == b.y && a.th == b.th && a.path == b.path, "sonar mode: camera frames change nothing (to the bit)", a.path, b.path);
  check(a.legs == b.legs && a.stops == b.stops && a.creep == b.creep && a.blind == b.blind, "sonar mode: nor do the counters");
  check(a.stops >= 1, "sonar mode: the sonar stopped the leg at the wall as it does", static_cast<double>(a.stops), 1);
}

}  // namespace

// ---- the close approach (docs/2026-12-09-close-approach.md): the stop rule with remembered feet ----

CameraRangeIn foot_frame(double range, bool bottom = false) {
  CameraRangeIn in;
  in.answered = true;
  in.foot = true;
  in.range_m = range;
  in.bands_foot = 3;
  in.at_bottom = bottom;
  return in;
}
CameraRangeIn clear_frame(double to) {
  CameraRangeIn in;
  in.answered = true;
  in.clear_to_m = to;
  in.bands_clear = 5;
  return in;
}

struct Lcg {
  std::uint32_t s;
  double u() {  // [-1, 1)
    s = s * 1664525u + 1013904223u;
    return static_cast<double>(s >> 8) / 8388608.0 - 1.0;
  }
};

// One approach to a foot at F (the front's s at which the body touches it) by the rule, as the explorer drives it: frames at 7.5 a second, the foot's
// error err(r) (flat 0.10, or 0.10 r^2 from the lens), nothing seen inside the blind strip (the bottom row), the stop the moment the gap to the remembered
// foot is under the trigger, then the run-on (lead_s of the speed, +-30 %). Returns the gap from the front to the foot at rest (negative: a touch).
double approach_trial(Lcg& rng, bool flat, double v) {
  const CameraStopConfig c;
  const double l2f = c.lens_ahead_m - c.body_front_m;
  const double F = 1.6;
  ApproachMemory m;
  double front = 0.2;
  double next_frame = 0;
  for (int tick = 0; tick < 4000; ++tick) {
    if (front >= next_frame) {
      next_frame = front + v * c.frame_s;
      const double r = F - front - l2f;  // the true range from the lens
      if (r < 0.55) {
        m.observe(c, foot_frame(0.55, true), front);
      } else if (r <= c.trust_m) {
        const double e = (flat ? 0.10 : 0.10 * r * r) * rng.u();
        m.observe(c, foot_frame(r + e), front);
      } else {
        m.observe(c, clear_frame(c.trust_m), front);
      }
    }
    if (m.foot && m.foot_gap(front) <= near_trigger_m(c, v)) break;
    front += v * 0.005;
  }
  const double runon = c.runon_s * v * (1.0 + 0.3 * rng.u());
  return F - (front + runon);
}

void near_rule_tests() {
  CameraStopConfig c;
  check(c.near_approach && c.rest_gap_m == 0.08 && c.lead_s == 0.5 && c.certify_wait_s == 0.6 && c.nofloor_frames == 3, "near: the defaults (rest gap 0.08 m, run-on 0.5 s)");
  check(kMaxRestGapM == 0.10, "near: the owner's limit is 0.10 m");
  check(rest_gap_valid(0.0) && rest_gap_valid(0.08) && rest_gap_valid(0.10) && !rest_gap_valid(0.1011) && !rest_gap_valid(0.2) && !rest_gap_valid(-0.01),
        "near: a rest gap over 0.10 m (or negative) is refused");
  check(std::fabs(stop_range_m(c, 0.20) - (0.08 - 0.03 + 0.066)) < 1e-12, "near: the stop range from the lens is the rest gap, less the lens' lead, and the run-on",
        stop_range_m(c, 0.20), 0.116);
  check(std::fabs(near_trigger_m(c, 0.20) - 0.146) < 1e-12, "near: the trigger from the front at 0.2 m/s is 0.146 m (rest gap and 0.33 s of run-on)", near_trigger_m(c, 0.20), 0.146);
  {  // an Explorer given a rest gap over the limit holds it at the limit and says so
    ExploreConfig ec;
    ec.camera.rest_gap_m = 0.15;
    Sink s;
    Explorer ex(ec, &s);
    check(!ex.camera_config_ok(), "near: an Explorer given a rest gap of 0.15 m says the setting was refused");
    Sink s2;
    ExploreConfig ok;
    Explorer ex2(ok, &s2);
    check(ex2.camera_config_ok(), "near: and one given 0.08 m does not");
  }
  {  // a foot is remembered after two frames, and carried through the blind strip by the front's progress alone
    ApproachMemory m;
    m.observe(c, foot_frame(0.90), 0.0);
    check(!m.foot, "memory: one frame is not a foot");
    m.observe(c, foot_frame(0.90), 0.0);
    check(m.foot && std::fabs(m.foot_s - 0.93) < 1e-9, "memory: two frames make it: the front's s plus the lens' lead plus the range", m.foot_s, 0.93);
    check(std::fabs(m.foot_gap(0.5) - 0.43) < 1e-9, "memory: 0.5 m on, the gap to it is 0.43 m, with no frame since", m.foot_gap(0.5), 0.43);
    check(m.have_clear && std::fabs(m.clear_s - 0.93) < 1e-9, "memory: the floor was certified clear to the foot", m.clear_s, 0.93);
  }
  {  // a nearer foot replaces it; one a little farther (the same object from nearer) replaces it too
    ApproachMemory m;
    m.observe(c, foot_frame(0.95), 0.0);
    m.observe(c, foot_frame(0.95), 0.0);
    m.observe(c, foot_frame(0.60), 0.2);  // 0.2 + 0.03 + 0.60 = 0.83: nearer
    m.observe(c, foot_frame(0.60), 0.2);
    check(std::fabs(m.foot_s - 0.83) < 1e-9, "memory: a nearer foot replaces it", m.foot_s, 0.83);
    m.observe(c, foot_frame(0.66), 0.2);  // 0.89: 6 cm farther, inside the foot's error: the same object, measured again
    m.observe(c, foot_frame(0.66), 0.2);
    check(std::fabs(m.foot_s - 0.89) < 1e-9, "memory: a foot farther by less than the error replaces it (a nearer view of the same object)", m.foot_s, 0.89);
  }
  {  // a foot far beyond it replaces it only when the remembered one is in the camera's view; in the blind strip it stays
    ApproachMemory m;
    m.observe(c, foot_frame(0.60), 0.0);
    m.observe(c, foot_frame(0.60), 0.0);  // at 0.63, in view from 0.0 (0.60 from the lens)
    m.observe(c, foot_frame(0.95), 0.0);
    m.observe(c, foot_frame(0.95), 0.0);  // 0.98: farther by 0.35, and the remembered one is in view: it was false
    check(std::fabs(m.foot_s - 0.98) < 1e-9, "memory: a far foot replaces a remembered one that is in view (it was false)", m.foot_s, 0.98);
    ApproachMemory b;
    b.observe(c, foot_frame(0.60), 0.0);
    b.observe(c, foot_frame(0.60), 0.0);  // 0.63
    b.observe(c, foot_frame(0.90), 0.35);  // the front is 0.35 on: the remembered foot is 0.25 from the lens, in the blind strip
    b.observe(c, foot_frame(0.90), 0.35);
    check(std::fabs(b.foot_s - 0.63) < 1e-9, "memory: but a far foot seen past a remembered one in the blind strip does not forget it (a thin leg)", b.foot_s, 0.63);
  }
  {  // clear floor beyond a remembered foot, from where it is in view, forgets it; in the blind strip it does not
    ApproachMemory m;
    m.observe(c, foot_frame(0.90), 0.0);
    m.observe(c, foot_frame(0.90), 0.0);  // 0.93
    m.observe(c, clear_frame(1.5), 0.2);  // certified to 0.2 + 0.03 + 1.0 = 1.23 beyond 0.93 + 0.10, and 0.93 is 0.70 from the lens
    check(!m.foot, "memory: clear floor beyond it, from where it is in view, forgets a foot");
    ApproachMemory b;
    b.observe(c, foot_frame(0.90), 0.0);
    b.observe(c, foot_frame(0.90), 0.0);
    b.observe(c, clear_frame(1.5), 0.5);  // the foot is 0.40 from the lens now: the strip
    check(b.foot, "memory: and in the blind strip it does not (the camera cannot see there)");
  }
  {  // the picture's bottom row is a bound, not a place
    ApproachMemory m;
    m.observe(c, foot_frame(0.90), 0.0);
    m.observe(c, foot_frame(0.90), 0.0);
    m.observe(c, foot_frame(0.55, true), 0.5);
    m.observe(c, foot_frame(0.55, true), 0.5);  // the lens is at 0.53: the bound 1.08 is beyond the remembered 0.93: nothing new
    check(std::fabs(m.foot_s - 0.93) < 1e-9, "memory: a bottom-row foot beyond the remembered one changes nothing", m.foot_s, 0.93);
    ApproachMemory b;
    b.observe(c, foot_frame(0.55, true), 0.3);
    b.observe(c, foot_frame(0.55, true), 0.3);
    // (2026-12-10, the first real run) A bound is not a place: with no floor certified on the leg the body is not "at" it. It is no foot and
    // certifies nothing, so the leg's own rule (no certificate: stand, then end the leg) deals with it, and no stop is made at 0.00 m.
    check(!b.foot && !b.have_clear, "memory: a bottom-row foot with nothing certified is not a foot (a bound is no place) and certifies nothing");
    // Held for bound_frames frames in a row (a wall or a cable in the blind strip, not the bottom row's flicker) it is the body's stop, as before.
    ApproachMemory w;
    for (int i = 0; i < c.bound_frames - 1; ++i) w.observe(c, foot_frame(0.55, true), 0.3);
    check(!w.foot, "memory: a bottom-row foot with nothing certified, for fewer than bound_frames frames, is no stop");
    w.observe(c, foot_frame(0.55, true), 0.3);
    check(w.foot && std::fabs(w.foot_gap(0.3)) < 1e-9, "memory: held for bound_frames frames in a row it is a stop where the body stands", w.foot_gap(0.3), 0);
    // Blocked across the corridor with floor certified out to 1.03 from the front's place: a bound inside it contradicts what was certified: stop.
    ApproachMemory k;
    k.observe(c, clear_frame(1.5), 0.0);  // certified to 1.03
    k.observe(c, foot_frame(0.55, true), 0.3);
    k.observe(c, foot_frame(0.55, true), 0.3);
    check(k.foot && std::fabs(k.foot_gap(0.3)) < 1e-9, "memory: a bottom-row foot inside certified floor is a stop where the body stands (something new)", k.foot_gap(0.3), 0);
    // Some clear bands beside it in the corridor: an object narrower than the corridor at the picture's bottom, not a place; the clear bands'
    // floor is certified as far as they were followed, and the leg goes on (open carpet with a chair's caster at the picture's corner).
    ApproachMemory p;
    CameraRangeIn part = foot_frame(0.57, true);
    part.bands_clear = 6;
    part.clear_to_m = 2.2;
    p.observe(c, part, 0.0);
    p.observe(c, part, 0.0);
    check(!p.foot && p.have_clear && std::fabs(p.clear_left(0.0) - 1.03) < 1e-9, "memory: a bottom-row foot with clear bands beside it is no stop and certifies the clear bands' floor", p.clear_left(0.0), 1.03);
    // A true foot ahead of that floor still stops at the rest gap (seen at 0.9 m, the body comes to 0.08 from it), and the foot's gap counts from the front.
    p.observe(c, foot_frame(0.90), 0.05);
    p.observe(c, foot_frame(0.90), 0.05);
    check(p.foot && std::fabs(p.foot_gap(0.05) - 0.93) < 1e-9, "memory: a true foot ahead is remembered at its place after such frames", p.foot_gap(0.05), 0.93);
    check(p.foot_gap(p.foot_s - near_trigger_m(c, 0.2)) <= near_trigger_m(c, 0.2) + 1e-9 && p.foot_gap(p.foot_s - near_trigger_m(c, 0.2) - 0.02) > near_trigger_m(c, 0.2),
          "memory: and the leg stops at the rest gap plus the run-on from it, not before");
    ApproachMemory f;
    f.observe(c, foot_frame(0.95), 0.0);
    f.observe(c, foot_frame(0.95), 0.0);  // 0.98
    f.observe(c, foot_frame(0.55, true), 0.2);  // bound 0.2 + 0.03 + 0.55 = 0.78: nearer than the remembered 0.98: something new
    f.observe(c, foot_frame(0.55, true), 0.2);
    check(f.foot && std::fabs(f.foot_gap(0.2)) < 1e-9, "memory: a bottom-row foot nearer than the remembered one is a stop (something new)");
  }
  {  // what is certified: never beyond trust_m from the lens, never past a foot, nothing certified by a frame that did not answer
    ApproachMemory m;
    m.observe(c, CameraRangeIn(), 0.0);
    check(!m.have_clear, "memory: a frame that did not answer certifies nothing");
    m.observe(c, clear_frame(1.5), 0.0);
    check(std::fabs(m.clear_s - 1.03) < 1e-9, "memory: clear to 1.5 m is certified to trust_m (1.0 m) from the lens", m.clear_s, 1.03);
    m.observe(c, clear_frame(0.7), 0.1);
    check(std::fabs(m.clear_s - 1.03) < 1e-9, "memory: a later frame that sees less does not take it back", m.clear_s, 1.03);
    check(std::fabs(m.clear_left(0.5) - 0.53) < 1e-9, "memory: the certified floor left from the front", m.clear_left(0.5), 0.53);
    ApproachMemory g;
    check(g.clear_left(0.10) == 0.0 && g.clear_left(0.15) == 0.0, "memory: with nothing certified yet, none is left (no grace)", g.clear_left(0.10), 0);
  }
  {  // the along history places a frame where the body was
    AlongHistory h;
    for (int i = 0; i <= 50; ++i) h.push(static_cast<std::int64_t>(i) * 20000000, 0.004 * i);
    check(std::fabs(h.at(500000000) - 0.1) < 1e-9 && std::fabs(h.at(510000000) - 0.102) < 1e-9, "history: interpolated", h.at(510000000), 0.102);
    check(h.at(-5) == 0 && std::fabs(h.at(5000000000) - 0.2) < 1e-9, "history: clamped to the oldest and the newest");
  }
  // How often the rule rests inside 0.10 m of the object, and how often it touches, for the foot's error taken flat at +-0.10 (what the doc says of the
  // lens model inside 1 m) and as the lens model has it (0.10 r^2). Speed 0.2 m/s, the run-on +-30 %.
  for (const bool flat : {true, false}) {
    Lcg rng{777u};
    const int n = 4000;
    int touch = 0, inside = 0, over = 0;
    double sum = 0;
    for (int i = 0; i < n; ++i) {
      const double g = approach_trial(rng, flat, 0.20);
      sum += g;
      if (g < 0) ++touch;
      else if (g <= 0.10) ++inside;
      else ++over;
    }
    std::printf("  approach, foot error %s: rests under 0.10 m %.1f %%, touches %.1f %%, rests over 0.10 m %.1f %%, mean gap %.3f m (%d trials)\n",
                flat ? "flat +-0.10 m" : "0.10 r^2 m", 100.0 * inside / n, 100.0 * touch / n, 100.0 * over / n, sum / n, n);
    if (flat) {
      check(touch <= n / 8, "approach: with the foot's error flat at +-0.10 m, at most 1 in 8 approaches touches", 100.0 * touch / n, 12.5);
    } else {
      check(touch <= n / 100, "approach: with the lens model's error (0.10 r^2), at most 1 approach in 100 touches", 100.0 * touch / n, 1.0);
      check(inside >= n * 3 / 4, "approach: and 3 in 4 rest inside 0.10 m of the foot (the rest gap is 0.08: the run-on's +-30 % and the foot's error spread it)", 100.0 * inside / n, 75.0);
    }
  }
}

// ---- the explorer on a wall the map does not know, with the close approach ----
struct NearResult {
  double nearest = 1e9;  // the body's edge to the wall, closest (m): negative or ~0 is a touch
  double contact_v = -1;
  std::uint64_t camera_stops = 0;
  double fastest = 0;
};

NearResult near_wall_run(std::uint32_t seed, bool flat) {
  Run r;
  r.rng = seed;
  r.cfg.camera.near_approach = true;
  r.cfg.first_leg_m = 1.0;
  r.cfg.first_leg_heading_rad = 0;
  r.plant.poles.push_back(Seg{1.6, 0.3, 1.6, 2.7});
  r.plant.min_speed = 0.20;  // the real rover's sustained speed
  r.plant.corr_half = 0.10;
  r.plant.coast_tau = 0.28;          // run-on of about 6 cm at 0.2 m/s
  r.cam_delay_ns = 150000000;        // frames arrive 0.15 s after they were taken
  r.blind_strip = true;
  r.noise_scaled = !flat;
  r.start();
  for (int i = 0; i < 24000 && !r.ex->ended(); ++i) {  // 120 s
    r.tick();
    if (r.ex->stats().range_stops_camera >= 1 && r.plant.last_v == 0 && i > 400) break;
  }
  NearResult o;
  // (the plant's wall gap is to the pole's middle line; the camera sees its surface 0.02 m before it, ray(): that is the wall)
  o.nearest = r.plant.min_wall_gap - 0.02;
  o.contact_v = r.plant.contact_speed;
  o.camera_stops = r.ex->stats().range_stops_camera;
  o.fastest = r.plant.max_v;
  return o;
}

void near_wall_test() {
  int n = 0, inside = 0, touched = 0, stopped = 0;
  double worst = 1e9, far_most = 0;
  for (const bool flat : {false, true}) {
    n = inside = touched = stopped = 0;
    worst = 1e9;
    far_most = 0;
    for (std::uint32_t s = 1; s <= 12; ++s) {
      const NearResult o = near_wall_run(s * 7919u, flat);
      std::printf("    run %u: closest %.3f m, stops %llu\n", s, o.nearest, static_cast<unsigned long long>(o.camera_stops));
      ++n;
      if (o.camera_stops >= 1) ++stopped;
      if (o.nearest < 0.0 || o.contact_v >= 0) ++touched;
      else if (o.nearest <= 0.10) ++inside;
      worst = std::min(worst, o.nearest);
      if (o.nearest > far_most) far_most = o.nearest;
    }
    std::printf("  near wall, foot error %s: %d runs, camera stops %d, rested inside 0.10 m %d, touched %d, closest %.3f m, farthest rest %.3f m\n",
                flat ? "flat +-0.10 m" : "0.10 r^2 m", n, stopped, inside, touched, worst, far_most);
    check(stopped == n, "near wall: every run ended its leg on the camera's stop", stopped, n);
    if (!flat) {
      check(touched == 0, "near wall: no touch with the lens model's error", touched, 0);
      check(inside >= 8, "near wall: it rests inside 0.10 m of the wall in 8 of 12 runs at least", inside, 8);
      check(far_most <= 0.13, "near wall: and never rests farther than 0.13 m", far_most, 0.13);
    } else {
      check(touched <= 3, "near wall: with the foot's error flat at +-0.10 m, at most 3 of 12 runs touch", touched, 3);
    }
  }
}

// ---- the same object again and again (docs/2026-12-09-close-approach.md, "repeated objects") ----
// A pole across the middle of the room that the map does not know (the camera sees its foot and nothing else does), every frontier past it:
// the rover goes at it, stops 0.08 m from it, backs off, sweeps, and the planner (the map has no pole) sends it again. The second camera stop at the
// same pole gives the frontier up; without the object count (object_giveup 0) the only thing that ends it is the rule that needs two stops IN A ROW.
struct RepeatResult {
  std::uint64_t stops = 0, giveups = 0, object_giveups = 0;
  double nearest = 1e9;
};
RepeatResult repeat_run(int object_giveup) {
  Run r;
  r.cfg.camera.near_approach = true;
  r.cfg.object_giveup = object_giveup;
  r.cfg.first_leg_m = 1.0;
  r.cfg.first_leg_heading_rad = 0;
  r.plant.poles.push_back(Seg{1.6, 0.3, 1.6, 2.7});
  r.plant.min_speed = 0.20;
  r.plant.corr_half = 0.10;
  r.plant.coast_tau = 0.28;
  r.cam_delay_ns = 150000000;
  r.blind_strip = true;
  r.noise_scaled = true;
  r.start();
  for (int i = 0; i < 60000 && !r.ex->ended(); ++i) r.tick();  // 300 s
  RepeatResult o;
  o.stops = r.ex->stats().range_stops_camera;
  o.giveups = r.ex->stats().giveups;
  o.object_giveups = r.ex->stats().object_giveups;
  o.nearest = r.plant.min_wall_gap - 0.02;
  return o;
}

void repeat_test() {
  const RepeatResult off = repeat_run(0), on = repeat_run(2);
  std::printf("  repeated object: object count off: %llu camera stops, %llu frontiers given up; on: %llu stops, %llu given up (%llu by the object count), nearest %.3f m\n",
              static_cast<unsigned long long>(off.stops), static_cast<unsigned long long>(off.giveups), static_cast<unsigned long long>(on.stops),
              static_cast<unsigned long long>(on.giveups), static_cast<unsigned long long>(on.object_giveups), on.nearest);
  check(off.stops >= 2, "repeat: the pole stops the rover more than once without the object count", static_cast<double>(off.stops), 2);
  check(on.object_giveups >= 1, "repeat: the second stop at the same pole gives the frontier up", static_cast<double>(on.object_giveups), 1);
  check(on.stops <= off.stops, "repeat: and it stops no more often than without", static_cast<double>(on.stops), static_cast<double>(off.stops));
  check(on.nearest >= 0.0, "repeat: no touch", on.nearest, 0);
}

// ---- no floor in the picture (docs/2026-12-09-close-approach.md, "the bins") ----
// 2026-12-10, recording 20261210-004214, 466.7 to 470.4 s: two storage bins filled the picture 0.4 m ahead, the layer said "model does not
// describe the floor" for every frame (no foot, nothing clear, nothing vouching), and the old 0.30 m allowance drove the rover 0.27 m at them.
// The close approach drives no leg without certified floor, and takes frames like these as something close: blocked ahead.
const char* const kBinsStream =
#include "testdata/real-bins-nofloor/status.inc"
    ;

void bins_test() {
  {  // the real statuses, from a rover that has just turned to the bins: it does not move, marks the way ahead, ends the leg
    Run r;
    r.cfg.camera.near_approach = true;
    r.cfg.first_leg_m = 1.0;
    r.cfg.first_leg_heading_rad = 0;
    r.cam = CamMode::kReal;
    r.stream = kBinsStream;
    r.start();
    double path = 0, fwd = 0;  // how far from where it stood, and how far ahead along the first leg's heading (the bins' direction)
    const double x0 = r.plant.x, y0 = r.plant.y;
    for (int i = 0; i < 3000 && !r.ex->ended(); ++i) {  // 15 s
      r.tick();
      path = std::max(path, std::hypot(r.plant.x - x0, r.plant.y - y0));
      if (std::fabs(r.plant.th) < 0.2) fwd = std::max(fwd, r.plant.x - x0);
    }
    const ExploreStats& st = r.ex->stats();
    std::printf("  bins (real statuses): farthest from the start %.3f m, farthest ahead %.3f m, no-floor stops %llu, no-go marks %zu, legs done %llu\n", path, fwd,
                static_cast<unsigned long long>(st.camera_nofloor_stops), r.ex->nogo_count(), static_cast<unsigned long long>(st.legs_done));
    check(fwd <= 0.02, "bins: the rover does not advance on a picture with no floor (the real case drove 0.27 m)", fwd, 0.02);
    check(st.camera_nofloor_stops >= 1, "bins: the frames are taken as something close (a no-floor stop)", static_cast<double>(st.camera_nofloor_stops), 1);
    check(r.ex->nogo_count() >= 1, "bins: the way ahead is marked", static_cast<double>(r.ex->nogo_count()), 1);
    check(st.legs_done == 0, "bins: no leg was driven to its end", static_cast<double>(st.legs_done), 0);
    check(r.sink.logged("no floor in the picture"), "bins: the line says no floor in the picture");
    // (2026-12-10: the stop's own line used to read "nearest floor end 30 cm at bearing +0 deg ... 0 frames in a row": a mark in a foot's words)
    check(r.sink.logged("explore: camera stop: no floor in the picture: the floor model did not describe 3 frames in a row"),
          "bins: the stop's line names the no-floor rule and its 3 frames");
    check(!r.sink.logged("camera stop: nearest floor end 30 cm"), "bins: the stop's line is not a floor end at the mark's 30 cm");
  }
  {  // a camera that answers nothing at all (every frame blur): no leg is driven, there is no grace and no creep
    Run r;
    r.cfg.camera.near_approach = true;
    r.cfg.first_leg_m = 1.0;
    r.cfg.first_leg_heading_rad = 0;
    r.cfg.max_run_s = 60;
    r.cam = CamMode::kReal;
    r.stream = "b";
    r.start();
    for (int i = 0; i < 12000 && !r.ex->ended(); ++i) r.tick();
    std::printf("  uncertified (every frame blurred): path %.3f m, legs done %llu, blind legs %llu\n", r.plant.path,
                static_cast<unsigned long long>(r.ex->stats().legs_done), static_cast<unsigned long long>(r.ex->stats().camera_blind_legs));
    check(r.plant.path <= 0.03, "uncertified: nothing is driven on floor no frame has certified", r.plant.path, 0.03);
    check(r.ex->stats().camera_blind_legs >= 1, "uncertified: the legs end as legs the camera could not vouch for", static_cast<double>(r.ex->stats().camera_blind_legs), 1);
  }
  {  // certified floor for a while, then a picture with no floor: stops within the run-on, whatever was certified
    Run r;
    r.cfg.camera.near_approach = true;
    r.cfg.first_leg_m = 1.5;
    r.cfg.first_leg_heading_rad = 0;
    r.cam = CamMode::kClear;
    r.start();
    double path_at = 0;
    bool switched = false;
    for (int i = 0; i < 6000 && !r.ex->ended(); ++i) {
      r.tick();
      if (!switched && r.plant.path > 0.30) {
        switched = true;
        r.cam = CamMode::kSilent;
        path_at = r.plant.path;
      }
      if (switched && r.ex->stats().camera_nofloor_stops >= 1) break;
    }
    // (let it come to rest)
    for (int i = 0; i < 400; ++i) r.tick();
    const double more = r.plant.path - path_at;
    std::printf("  no floor after %.2f m of certified floor: %.3f m more, no-floor stops %llu\n", path_at, more,
                static_cast<unsigned long long>(r.ex->stats().camera_nofloor_stops));
    check(switched && r.ex->stats().camera_nofloor_stops >= 1, "no floor mid-leg: a no-floor stop");
    check(more <= 0.25, "no floor mid-leg: no more than 0.25 m on (3 frames, 0.1 s of pipeline and the run-on at 0.2 m/s)", more, 0.25);
  }
}

// ---- rover-bot#159: a mark the camera made does not outlive the frames that contradict it, and a no-floor face is carried to the next run ----

// The rule itself (Explorer::contra_of), on frames fed by hand at a fixed pose: a face 0.47 m ahead of the axle (a no-floor stop's mark, 0.34 m from the
// lens: inside the blind strip) is lifted only by three frames in a row, head centred, whose bottom row is floor and whose floor is followed past it.
void mark_lift_rule_test() {
  Sink sink;
  ExploreConfig cfg;
  cfg.camera_range = true;
  std::int64_t now = 1000000000;
  std::uint64_t seq = 0;
  NoGo face;
  face.ax = face.bx = 0.47f;
  face.ay = 0.083f;
  face.by = -0.083f;
  face.r = 0.05f;
  auto pose = [&](Explorer& ex, double x, double y, double h) {
    ExplorePose p;
    p.t_ns = now;
    p.valid = true;
    p.x = x;
    p.y = y;
    p.heading = h;
    ex.on_pose(now, p);
  };
  // c: 'n' no floor, 'c' followed clear to 1.5 m, 's' a foot at 0.45 m (short of the face's far edge and margin), 'b' a bound on the bottom row
  // at 0.55 m, 'f' a foot at 0.75 m (past it); pan in degrees
  auto frame = [&](Explorer& ex, char c, double pan_deg = 0) {
    now += 66666667;
    CameraRangeIn in;
    in.seq = ++seq;
    in.t_ns = now;
    in.pan_rad = pan_deg * kPi / 180.0;
    in.status = c == 'n' ? "model does not describe the floor" : "used";
    in.answered = c != 'n';
    if (c == 'c') {
      in.range_m = in.clear_to_m = 1.5;
      in.bands_clear = 5;
    } else if (c == 's' || c == 'b' || c == 'f') {
      in.foot = true;
      in.range_m = c == 's' ? 0.45 : (c == 'b' ? 0.55 : 0.75);
      in.at_bottom = c == 'b';
    }
    ex.on_camera_range(now, in);
  };
  auto feed = [&](Explorer& ex, const char* s, double pan_deg = 0) {
    for (const char* p = s; *p != '\0'; ++p) frame(ex, *p, pan_deg);
  };
  {
    Explorer ex(cfg, &sink);
    pose(ex, 0, 0, 0);
    ex.seed_faces(&face, 1);
    check(ex.nogo_count() == 1 && ex.face_count() == 1 && ex.stats().faces_carried == 1, "lift rule: the carried face is a mark of the run",
          static_cast<double>(ex.nogo_count()), 1);
    feed(ex, "nnnnnn");
    feed(ex, "ssssss");
    feed(ex, "bbbbbb");
    feed(ex, "cc");
    feed(ex, "n");
    feed(ex, "cc");
    feed(ex, "cccccc", 40);  // the head turned away: says nothing of it
    check(ex.nogo_count() == 1 && ex.face_count() == 1, "lift rule: no floor, a foot short of it, a bottom-row bound, two clear frames in a row, a "
          "panned head: the face stays", static_cast<double>(ex.nogo_count()), 1);
    pose(ex, 0, 0, 1.2);  // facing away (the face is beside the corridor)
    feed(ex, "cccccc");
    check(ex.nogo_count() == 1, "lift rule: frames of another heading do not lift it", static_cast<double>(ex.nogo_count()), 1);
    pose(ex, 0.6, 0, 0);  // past it (it is behind the lens)
    feed(ex, "cccccc");
    check(ex.nogo_count() == 1, "lift rule: frames from beyond it do not lift it", static_cast<double>(ex.nogo_count()), 1);
    pose(ex, 0, 0, 0);
    feed(ex, "cff");
    check(ex.nogo_count() == 0 && ex.face_count() == 0 && ex.stats().marks_lifted == 1, "lift rule: three frames that follow the floor past it lift it, "
          "for this run and the next", static_cast<double>(ex.nogo_count()), 0);
    check(sink.logged("marks lifted"), "lift rule: the line says it");
  }
  {  // more faces than are remembered: the oldest is forgotten as a face, and its mark in this run is still lifted as a camera mark
    Explorer ex(cfg, &sink);
    pose(ex, 0, 0, 0);
    ex.seed_faces(&face, 1);
    NoGo far[32];
    for (int k = 0; k < 32; ++k) {
      far[k] = face;
      far[k].ax = far[k].bx = static_cast<float>(5.0 + 0.2 * k);
    }
    ex.seed_faces(far, 32);
    check(ex.face_count() == 32 && ex.nogo_count() == 33, "faces: 32 remembered, the run's 33 marks kept", static_cast<double>(ex.face_count()), 32);
    feed(ex, "ccc");
    check(ex.nogo_count() == 32 && ex.face_count() == 32 && ex.stats().marks_lifted == 1, "faces: the forgotten face's mark is lifted by the frames",
          static_cast<double>(ex.nogo_count()), 32);
  }
  {
    ExploreConfig c0 = cfg;
    c0.mark_contra_frames = 0;
    Explorer ex(c0, &sink);
    pose(ex, 0, 0, 0);
    ex.seed_faces(&face, 1);
    feed(ex, "cccccccc");
    check(ex.nogo_count() == 1 && ex.stats().marks_lifted == 0, "lift rule off: the mark stays", static_cast<double>(ex.nogo_count()), 1);
  }
  {
    ExploreConfig ch = cfg;
    ch.mode = ExploreMode::kHome;
    Explorer ex(ch, &sink);
    ex.seed_faces(&face, 1);
    check(ex.nogo_count() == 0 && ex.face_count() == 1, "carried faces: a go-home run keeps them without planning round them",
          static_cast<double>(ex.nogo_count()), 0);
    ExploreConfig cn = cfg;
    cn.carry_faces = false;
    Explorer en(cn, &sink);
    en.seed_faces(&face, 1);
    ExploreConfig cs = cfg;
    cs.camera_range = false;
    Explorer es(cs, &sink);
    es.seed_faces(&face, 1);
    check(en.nogo_count() == 0 && en.face_count() == 0 && es.nogo_count() == 0 && es.face_count() == 0,
          "carried faces: none with carry_faces off or with the sonar");
  }
}

// THE LOOP (rover-bot#159, the boxed-in record of 2026-12-11): the rover stood in the doorway corner, pivoted to a heading, and the first frames said "no
// floor in the picture" (the corner's darker carpet), heading after heading: each stop left a mark 0.47 m ahead of the axle, five or six of them alive at
// once, a ring round the rover. The floor then is one the model follows (the light, a model that has learnt, a heading the model does describe). With the
// marks kept for the run, the planner finds no way out through its own marks and the run ends at once with open floor all round, every frontier left
// (the same marks, met by a leg already under way, are "the map changed under the leg"). With the marks lifted by the frames that follow the floor
// through them, the run goes on and explores the room. Both with the second look off and on (it forgets the marks only after six aborted legs, and
// a run the planner ends has none).
void stale_mark_loop_test() {
  std::uint64_t legs_done[2][2] = {{0, 0}, {0, 0}}, lifted[2][2] = {{0, 0}, {0, 0}};
  bool early[2][2] = {{false, false}, {false, false}}, explored[2][2] = {{false, false}, {false, false}};
  for (int sl = 0; sl < 2; ++sl) {
    for (int on = 0; on < 2; ++on) {
      Run r;
      r.cfg.camera.near_approach = true;
      r.cfg.fast_start_stops = true;
      r.cfg.second_looks = sl;
      r.cfg.max_run_s = 200;
      r.cfg.mark_contra_frames = on ? 3 : 0;
      r.plant.x = 1.5;
      r.plant.y = 1.5;
      r.start();
      // the ring: six no-floor marks (0.47 m ahead, as wide as the corridor) at headings 60 degrees apart
      NoGo ring[6];
      const double hw = r.cfg.plan.body_radius_m + r.cfg.plan.margin_m - r.cfg.stuck_mark_r_m;
      for (int k = 0; k < 6; ++k) {
        const double h = k * kPi / 3.0, ux = std::cos(h), uy = std::sin(h), cx = 1.5 + 0.47 * ux, cy = 1.5 + 0.47 * uy;
        ring[k].ax = static_cast<float>(cx - uy * hw);
        ring[k].ay = static_cast<float>(cy + ux * hw);
        ring[k].bx = static_cast<float>(cx + uy * hw);
        ring[k].by = static_cast<float>(cy - ux * hw);
        ring[k].r = static_cast<float>(r.cfg.stuck_mark_r_m);
      }
      r.ex->seed_faces(ring, 6);
      for (int i = 0; i < 40000 && !r.ex->ended(); ++i) r.tick();
      const ExploreStats& st = r.ex->stats();
      legs_done[sl][on] = st.legs_done;
      lifted[sl][on] = st.marks_lifted;
      early[sl][on] = r.ex->ended() && r.ex->elapsed_s(r.now) < 60 && r.ex->frontiers() > 0;
      explored[sl][on] = r.ex->explored();
      std::printf("  stale ring of marks, second looks %d, lifting %s: %s after %.0f s; legs done %llu, map-changed abandons %llu, refusal marks %llu, "
                  "marks lifted %llu, second looks %llu, path %.1f m\n", sl, on ? "on" : "off", r.ex->ended() ? r.ex->reason() : "(still running)",
                  r.ex->elapsed_s(r.now), static_cast<unsigned long long>(st.legs_done), static_cast<unsigned long long>(st.map_abandons),
                  static_cast<unsigned long long>(st.leg_refusal_marks), static_cast<unsigned long long>(st.marks_lifted),
                  static_cast<unsigned long long>(st.second_looks), r.plant.path);
      check(!r.plant.touched_wall && r.plant.contact_speed < 0, "stale ring: no contact", r.plant.contact_speed, 0);
    }
  }
  for (int sl = 0; sl < 2; ++sl) {
    check(early[sl][0] && legs_done[sl][0] == 0 && lifted[sl][0] == 0, "stale ring, marks kept: the run ends at once with frontiers left, no leg driven (the loop)",
          static_cast<double>(legs_done[sl][0]), 0);
    check(!early[sl][1] && explored[sl][1] && legs_done[sl][1] >= 3 && lifted[sl][1] >= 1, "stale ring, marks lifted: the run drives its legs and explores the room",
          static_cast<double>(legs_done[sl][1]), 3);
  }

  // The faces of a run that never saw floor go to the next run of the map, which plans round them from its start.
  Run a;
  a.cfg.camera.near_approach = true;
  a.cfg.fast_start_stops = true;
  a.cfg.second_looks = 1;
  a.cfg.max_run_s = 120;
  a.cam = CamMode::kSilent;
  a.start();
  for (int i = 0; i < 30000 && !a.ex->ended(); ++i) a.tick();
  NoGo faces[32];
  const std::size_t n = a.ex->faces(faces, 32);
  std::printf("  carried faces: the first run %s with %llu no-floor stops, %zu faces kept\n", a.ex->reason(),
              static_cast<unsigned long long>(a.ex->stats().camera_nofloor_stops), n);
  check(n >= 1 && n == a.ex->stats().faces_marked, "carried faces: every no-floor stop's face is kept", static_cast<double>(n),
        static_cast<double>(a.ex->stats().faces_marked));
  Run b;
  b.cfg.camera.near_approach = true;
  b.start();
  b.ex->seed_faces(faces, n);
  check(b.ex->nogo_count() == n && b.ex->stats().faces_carried == n, "carried faces: the next run starts with them as marks",
        static_cast<double>(b.ex->nogo_count()), static_cast<double>(n));
}

// ---- the creeping first leg (start_creep.hpp, rover-bot#149, docs/2026-12-28-creep-first-leg.md) ----

// A rover shut in at a new map's start: known floor to 0.95 m round (x0, 0) inside a wall that is known, so that the one frontier is the patch of its blind strip
// that `seen` left unknown, ahead of it (0.20 to 0.35 m); looking from the spot never settles it, as the map does not grow. The camera sees the way clear.
struct ShutIn {
  Run r;
  explicit ShutIn(bool enabled, double x0 = 0.0) {
    r.cfg.box_x0 = r.cfg.box_y0 = -2.0;
    r.cfg.box_x1 = r.cfg.box_y1 = 2.0;
    r.cfg.camera.near_approach = true;
    r.cfg.fast_start_stops = true;
    r.cfg.look_giveup = 2;
    r.cfg.retry_passes = 1;
    r.cfg.second_looks = 1;
    r.cfg.plan.body_radius_m = 0.083;  // main.cpp's, for the camera-only rover
    r.cfg.plan.margin_m = 0.017;
    r.cfg.plan.unknown_near_m = 0.083;
    r.cfg.tilt_mode = ExploreConfig::TiltMode::kStop;
    r.cfg.max_run_s = 200;
    r.cfg.start_creep.enabled = enabled;
    r.plant.x = x0;
    r.plant.y = 0;
    r.plant.room_x0 = r.plant.room_y0 = -2.0;
    r.plant.room_x1 = r.plant.room_y1 = 2.0;
    r.cam = CamMode::kClear;
    r.reveal = false;
    for (int cy = -40; cy < 40; ++cy)
      for (int cx = -40; cx < 40; ++cx) {
        const double x = (cx + 0.5) * 0.05 - x0, y = (cy + 0.5) * 0.05, d = std::hypot(x, y);
        const bool strip = x > 0.20 && x < 0.35 && std::fabs(y) < 0.10;
        if (d < 0.95 && !strip) r.world.grid.add(cx, cy, -30);
        else if (d >= 0.95 && d < 1.05) r.world.grid.add(cx, cy, 30);
      }
  }
  // Runs to the end, or until stop() says so. The fastest it went on a creep, and the intents as one number (to compare two runs).
  double fastest = 0;
  std::uint64_t intents_hash = 1469598103934665603ull;
  template <class Stop>
  void go(const Stop& stop) {
    if (r.ex == nullptr) r.start();
    for (int i = 0; i < 50000 && !r.ex->ended() && !stop(); ++i) {
      r.tick();
      if (r.ex->stats().start_creeps > 0 && r.ex->phase() == Explorer::Phase::kDrive) fastest = std::max(fastest, r.plant.last_v);
      if (r.sink.last_intent_t == r.now - kTick) {
        for (const double v : {r.sink.lin, r.sink.ang, r.sink.pan}) {
          std::uint64_t b;
          std::memcpy(&b, &v, sizeof b);
          intents_hash = (intents_hash ^ b) * 1099511628211ull;
        }
      }
    }
  }
  void go() {
    go([] { return false; });
  }
  const ExploreStats& st() const { return r.ex->stats(); }
};

void start_creep_trigger_test() {
  ShutIn off(false);
  off.go();
  std::printf("  creep off: %s; %.2f m\n", off.r.ex->reason(), off.r.plant.path);
  check(off.r.ex->ended() && off.st().start_creeps == 0 && !off.r.sink.logged("creep"), "creep off: none, and not a word of it", static_cast<double>(off.st().start_creeps), 0);
  check(std::strstr(off.r.ex->reason(), "open floor the camera could not certify") != nullptr, "creep off: shut in, the run ends at its start");
  check(std::hypot(off.r.plant.x, off.r.plant.y) < 0.15, "creep off: it never left", std::hypot(off.r.plant.x, off.r.plant.y), 0);

  ShutIn on(true);
  on.go([&] { return on.st().start_creeps_done >= 1; });
  const double away = std::hypot(on.r.plant.x, on.r.plant.y);
  std::printf("  creep on: at (%.2f, %.2f), fastest %.3f m/s\n", on.r.plant.x, on.r.plant.y, on.fastest);
  check(on.st().start_creeps == 1 && on.st().start_creeps_done == 1, "creep on: one, driven to its end", static_cast<double>(on.st().start_creeps), 1);
  check(on.st().stations == 2 && on.st().retry_passes == 0, "creep on: after a look round from the spot, before the retry pass", static_cast<double>(on.st().stations), 2);
  check(away > 0.15 && away < 0.25, "creep on: 0.2 m from the start", away, 0.2);
  check(on.fastest < 0.09, "creep on: slower than an ordinary leg", on.fastest, 0.09);
  check(std::fabs(std::atan2(on.r.plant.y, on.r.plant.x)) > 25.0 * kPi / 180.0, "creep on: round the unknown patch, not over it: there is floor all round",
        std::atan2(on.r.plant.y, on.r.plant.x), 0.44);

  // Not near the start, and without the push and tilt stops: to the bit what it is with the setting off.
  for (int v = 0; v < 2; ++v) {
    ShutIn a(false, v == 0 ? 0.6 : 0.0), b(true, v == 0 ? 0.6 : 0.0);
    if (v == 1) a.r.cfg.tilt_mode = b.r.cfg.tilt_mode = ExploreConfig::TiltMode::kWatch;
    a.go();
    b.go();
    const char* what = v == 0 ? "creep: 0.6 m from the map's start: none" : "creep: the push and tilt stops only watched: none";
    check(b.r.ex->ended() && b.st().start_creeps == 0, what, static_cast<double>(b.st().start_creeps), 0);
    check(a.intents_hash == b.intents_hash && a.r.sink.log_lines == b.r.sink.log_lines && a.r.sink.intents == b.r.sink.intents, "... and the same intents and log as with it off");
  }

  // A rover that has legs to drive: none, and to the bit the run it is with the setting off (the map grows as it goes, as with slam_start_strip = declare).
  std::uint64_t h[2] = {0, 0};
  for (int v = 0; v < 2; ++v) {
    ShutIn open(v == 1);
    open.r.world.grid = TileGrid(0.05f, 64);
    open.r.reveal = true;
    open.go([&] { return open.r.now > 60000000000; });
    check(open.st().legs_done >= 1 && open.st().start_creeps == 0, "creep: a rover with legs to drive makes none", static_cast<double>(open.st().start_creeps), 0);
    h[v] = open.intents_hash;
  }
  check(h[0] == h[1], "creep: ... and drives as with it off");

  // A run that has been away from the start and is back at it, shut in there: none (the strip is the start's).
  ShutIn back(true);
  back.r.plant.x = 0.5;
  back.go([&] { return back.r.now > 1000000000 && back.r.ex->phase() == Explorer::Phase::kTurn; });
  check(back.st().plans >= 1, "creep: it planned from 0.5 m off");
  back.r.plant.x = 0;
  back.go();
  check(back.r.ex->ended() && back.st().start_creeps == 0, "creep: back at the start after having left it: none", static_cast<double>(back.st().start_creeps), 0);
}

// Something the camera never sees across the way of the creep: the push stop (or another contact rule) ends it, it is marked, and the next one goes elsewhere.
void start_creep_contact_test() {
  ShutIn s(true);
  s.r.start();
  s.go([&] { return s.st().start_creeps == 1; });
  const double h = s.r.ex->wanted_heading();
  const double ux = std::cos(h), uy = std::sin(h);
  // a kerb 0.05 m ahead of the body
  s.r.plant.kerbs.push_back(Seg{0.15 * ux - 0.3 * uy, 0.15 * uy + 0.3 * ux, 0.15 * ux + 0.3 * uy, 0.15 * uy - 0.3 * ux});
  double furthest = 0;
  s.go([&] {
    furthest = std::max(furthest, s.r.plant.x * ux + s.r.plant.y * uy);
    return s.st().start_creeps_contact >= 1;
  });
  const ExploreStats& st = s.st();
  std::printf("  creep into a kerb: %llu push stops, %llu stuck, %llu hits, %.3f m along, contact at %.3f m/s\n", static_cast<unsigned long long>(st.stall_stops),
              static_cast<unsigned long long>(st.stucks), static_cast<unsigned long long>(st.hit_legs), furthest, s.r.plant.contact_speed);
  check(st.start_creeps_contact == 1 && st.start_creeps_done == 0, "creep into a kerb: ended by contact", static_cast<double>(st.start_creeps_contact), 1);
  check(st.stall_stops == 1, "creep into a kerb: the push stop is the one that ended it", static_cast<double>(st.stall_stops), 1);
  check(s.r.plant.contact_speed > 0 && s.r.plant.contact_speed < 0.09, "creep into a kerb: met at the creep", s.r.plant.contact_speed, 0.09);
  check(s.r.sink.stuck_marks == 1, "creep into a kerb: marked", s.r.sink.stuck_marks, 1);
  s.go([&] { return s.st().start_creeps == 2; });
  check(s.st().start_creeps == 2, "creep into a kerb: another is begun");
  {
    const double d = std::fabs(std::remainder(s.r.ex->wanted_heading() - h, 2 * kPi)) * 180.0 / kPi;
    check(d >= 30 - 1e-6, "creep into a kerb: the next one goes another way", d, 30);
  }
  check(s.r.plant.x * ux + s.r.plant.y * uy < furthest, "creep into a kerb: it backed off", s.r.plant.x * ux + s.r.plant.y * uy, furthest);

  // The tilt watch's trip in the middle of a creep ends it the same way.
  ShutIn t(true);
  t.go([&] { return t.st().start_creeps == 1 && t.r.ex->phase() == Explorer::Phase::kDrive && t.r.plant.last_v > 0.02; });
  t.r.tilt_trips = 1;
  t.go([&] { return t.st().start_creeps_contact >= 1 || t.st().start_creeps_done >= 1; });
  check(t.st().tilt_stops == 1 && t.st().start_creeps_contact == 1 && t.r.sink.stuck_marks == 1, "creep: a tilt ends it, marked", static_cast<double>(t.st().tilt_stops), 1);
}

// Bounded whatever becomes of them, and never begun by the wheels over what the camera or the map says is there.
void start_creep_bounds_test() {
  ShutIn s(true);
  s.go();
  std::printf("  creep, a map that never grows: %llu begun, %llu done, ended (%.2f, %.2f): %s\n", static_cast<unsigned long long>(s.st().start_creeps),
              static_cast<unsigned long long>(s.st().start_creeps_done), s.r.plant.x, s.r.plant.y, s.r.ex->reason());
  check(s.r.ex->ended() && s.st().start_creeps >= 1 && s.st().start_creeps <= 3, "creep: at most three a run", static_cast<double>(s.st().start_creeps), 3);
  check(std::hypot(s.r.plant.x, s.r.plant.y) < 0.55, "creep: near the start", std::hypot(s.r.plant.x, s.r.plant.y), 0.55);

  // Each one refused before the wheels turn: a foot on the bottom row beside clear bands, held; frames that answer nothing; no floor in the picture.
  for (int v = 0; v < 3; ++v) {
    ShutIn b(true);
    double path = 0, at0 = -1;
    b.go([&] {
      if (b.st().start_creeps >= 1 && at0 < 0) {
        at0 = b.r.plant.path;
        if (v == 0) b.r.bound_beside = true;
        if (v == 1) b.r.cam = CamMode::kReal, b.r.stream = "u";
        if (v == 2) b.r.cam = CamMode::kSilent;
      }
      if (b.r.plant.last_v > 0 && b.r.ex->phase() == Explorer::Phase::kDrive) path += b.r.plant.last_v * kTick / 1e9;
      return false;
    });
    std::printf("  creep refused by the camera (%d): %llu begun, %llu camera stops, %llu given no answer, %.3f m driven forward: %s\n", v,
                static_cast<unsigned long long>(b.st().start_creeps), static_cast<unsigned long long>(b.st().range_stops_camera),
                static_cast<unsigned long long>(b.st().camera_blind_legs), path, b.r.ex->reason());
    check(b.r.ex->ended() && b.st().start_creeps >= 1 && b.st().start_creeps <= 3 && b.st().start_creeps_done == 0, "creep refused by the camera: at most three begun, none driven",
          static_cast<double>(b.st().start_creeps), 3);
    check(path < 0.005, "creep refused by the camera: the wheels never took it forward", path, 0);
    check(v == 1 ? b.st().camera_blind_legs >= 1 : b.st().range_stops_camera >= 1, "creep refused by the camera: said so");
  }

  // Occupied cells all round, 0.25 m off: no way to creep, so none is begun, and the run ends as with it off.
  ShutIn w(true);
  for (int cy = -10; cy < 10; ++cy)
    for (int cx = -10; cx < 10; ++cx) {
      const double d = std::hypot((cx + 0.5) * 0.05, (cy + 0.5) * 0.05);
      if (d > 0.22 && d < 0.29) w.r.world.grid.add(cx, cy, 30 - w.r.world.grid.get(cx, cy));
    }
  w.go();
  check(w.r.ex->ended() && w.st().start_creeps == 0, "creep: occupied cells on every way: none", static_cast<double>(w.st().start_creeps), 0);

  // One that the map learns of under way: an occupied cell appears ahead of the body's front.
  ShutIn m(true);
  m.go([&] { return m.st().start_creeps == 1 && m.r.ex->phase() == Explorer::Phase::kDrive && m.r.plant.last_v > 0.02; });
  const double h = m.r.plant.th;
  m.r.world.grid.add(TileGrid::cell_of(static_cast<float>(0.27 * std::cos(h)), 0.05f), TileGrid::cell_of(static_cast<float>(0.27 * std::sin(h)), 0.05f), 60);
  const std::uint64_t before = m.st().map_abandons;
  m.go([&] { return m.st().map_abandons > before || m.st().start_creeps_done >= 1; });
  check(m.st().map_abandons == before + 1 && m.st().start_creeps_done == 0, "creep: an occupied cell learned under way ends it before the front is there");
}

// The camera as the range sensor, and every leg from one place on is lost 0.53 s after it sets off (rover-bot#332, test_explorer.cpp lost_leg_loop_test has
// the rest): the retry pass brings the frontiers back but no heading is tried again from there, and the run ends with the lost legs as its reason.
// `seen_view`: the sweep's frames say that there is nothing to track, as the real ones do: then no second leg sets off at all.
void lost_leg_camera_test(bool seen_view) {
  Run r;
  r.no_track = seen_view;
  r.cfg.leg_max_m = 0.5;
  r.cfg.retry_passes = 1;
  r.cfg.max_run_s = 500;
  r.start();
  double unseen = 0;
  std::uint64_t seen = 0;
  std::vector<double> to;  // the stopped legs' headings
  double want = 0;
  for (int i = 0; i < 110000 && !r.ex->ended(); ++i) {
    const bool moving = r.ex->phase() == Explorer::Phase::kTurn || r.ex->phase() == Explorer::Phase::kDrive;
    if (moving) want = r.ex->wanted_heading();
    unseen = moving && r.ex->stats().legs_done >= 1 ? unseen + kTick / 1e9 : 0.0;
    r.force_flags = unseen > 0.53 ? static_cast<std::uint32_t>(kFlagVisionLost) : 0u;
    r.tick();
    if (r.ex->stats().lost_stops > seen) {
      seen = r.ex->stats().lost_stops;
      to.push_back(want);
    }
  }
  int most = 0;
  for (std::size_t a = 0; a < to.size(); ++a) {
    int k = 0;
    for (std::size_t b = a; b < to.size(); ++b) k += std::fabs(std::remainder(to[a] - to[b], 2 * kPi)) <= 30 * kPi / 180;
    most = std::max(most, k);
  }
  std::printf("  lost legs, camera range: %zu stops, at most %d to one heading, %llu retry passes, %s\n", to.size(), most,
              static_cast<unsigned long long>(r.ex->stats().retry_passes), r.ex->ended() ? r.ex->reason() : "still running");
  if (seen_view) {
    check(std::strstr(r.ex->reason(), "(1 legs") != nullptr, "lost legs, camera range, seen: no second leg set off");
    check(r.ex->stats().still_looks == static_cast<std::uint64_t>(r.cfg.still_steps), "lost legs, camera range, seen: the short turns are bounded",
          static_cast<double>(r.ex->stats().still_looks), r.cfg.still_steps);
  } else {
    check(to.size() >= 3 && most <= 3, "lost legs, camera range: at most three stops to one heading", most, 3);
  }
  check(r.ex->ended() && std::strstr(r.ex->reason(), "no leg could be driven: the camera loses the floor") != nullptr, "lost legs, camera range: the reason says so");
  check(!r.ex->explored() && !r.plant.touched_wall, "lost legs, camera range: not explored, no contact");
}

// The 43 s run of 2027-01-01: a leg is lost, the rover turns to look at a frontier beside it, which is tracked, and then the nearest frontier is one the
// camera cannot turn to. The sweep made where it looked is asked too, until the rover is away from the stop; where it has something to track, nothing is refused.
void lost_then_look_test() {
  const double deg = kPi / 180;
  for (const bool dark_left : {true, false}) {
    Run r;
    r.cfg.leg_max_m = 0.5;
    r.cfg.look_giveup = 2;  // (these five as main.cpp sets them for the camera)
    r.cfg.look_sweep_half_deg = 30;
    r.cfg.sweep_half_deg = 45;
    r.cfg.sweep_rate_dps = 25;
    r.cfg.look_r_m = 0.4;
    r.cfg.first_leg_m = 0.5;
    r.cfg.first_leg_heading_rad = -90 * deg;
    r.plant.x = 1.5;
    r.reveal = false;  // the map: the room, but for a patch 0.2 m off at 80 degrees and a band at each end, the left one the nearer
    r.world.reveal(r.plant, 3.0);
    const double px = 1.5 + 0.2 * std::cos(80 * deg), py = 1.5 + 0.2 * std::sin(80 * deg);
    for (int cy = 1; cy < 59; ++cy)
      for (int cx = 1; cx < 59; ++cx) {
        const double x = (cx + 0.5) * 0.05, y = (cy + 0.5) * 0.05;
        if (x < 0.55 || x > 2.7 || std::hypot(x - px, y - py) < 0.11) r.world.grid.add(cx, cy, -r.world.grid.get(cx, cy));
      }
    const auto away = [&r] { return std::hypot(r.plant.x - 1.5, r.plant.y - 1.5) > 0.25; };
    const auto dark = [&](double h) {
      h = std::remainder(h, 2 * kPi) / deg;
      return (h > -70 && h < -25 && r.ex->stats().lost_stops == 0) || (dark_left && (h > 106 || h < -160));
    };
    r.track = [&](double h) { return !away() && !dark(h); };  // (away from the stop there is nothing to track in any sweep, and no leg is lost)
    r.start();
    std::string moves;  // l: a leg, k: a turn to look; L, K: lost
    std::vector<double> to;
    bool was = false;
    std::uint64_t legs = 0, lost = 0, refused_there = 0;
    double unseen = 0;
    for (int i = 0; i < 30000 && !r.ex->ended() && r.ex->stats().legs_done < 3; ++i) {
      const ExploreStats& st = r.ex->stats();
      const bool moving = r.ex->phase() == Explorer::Phase::kTurn || r.ex->phase() == Explorer::Phase::kDrive;
      if (moving && !was) {
        moves += st.legs > legs ? 'l' : 'k';
        to.push_back(r.ex->wanted_heading() / deg);
        legs = st.legs;
      }
      was = moving;
      unseen = moving && !away() && dark(r.plant.th) ? unseen + kTick / 1e9 : 0.0;
      r.force_flags = unseen > 0.53 ? static_cast<std::uint32_t>(kFlagVisionLost) : 0u;
      if (!away()) refused_there = st.still_refusals;
      r.tick();
      if (st.lost_stops > lost) {
        lost = st.lost_stops;
        moves.back() = static_cast<char>(moves.back() - 'a' + 'A');
      }
    }
    std::printf("  lost, then a look, the left %s: moves %s, the third to %.0f deg, %llu refused there, %llu in all, %llu legs driven\n", dark_left ? "dark" : "tracked", moves.c_str(),
                to.size() > 2 ? to[2] : 999.0, static_cast<unsigned long long>(refused_there), static_cast<unsigned long long>(r.ex->stats().still_refusals),
                static_cast<unsigned long long>(r.ex->stats().legs_done));
    check(moves.compare(0, 3, "Lkl") == 0, "lost, then a look: the leg after the look is not lost");
    check(to.size() > 2 && (std::fabs(to[2]) < 60) == dark_left, "lost, then a look: the nearest frontier, unless it cannot be turned to", to.size() > 2 ? to[2] : 999);
    check(refused_there == (dark_left ? 1u : 0u), "lost, then a look: only what the sweep cannot see is refused", static_cast<double>(refused_there), dark_left);
    check(r.ex->stats().still_refusals == refused_there && r.ex->stats().legs_done >= 2, "lost, then a look: away from the stop no sweep is asked",
          static_cast<double>(r.ex->stats().still_refusals), static_cast<double>(refused_there));
  }
}

// A VISION_LOST stop, then a tracked leg that ends by LOST 0.3 m on, with nothing to track there: that stop is not one of the rule's, and it is away from the
// last that was. Its sweep refuses nothing (the review of 2027-01-02: every leg was refused and the run ended after six short turns).
void lost_away_from_stop_test() {
  const double deg = kPi / 180;
  Run r;
  r.cfg.leg_max_m = 0.7;
  r.cfg.look_giveup = 2;
  r.cfg.look_sweep_half_deg = 30;
  r.cfg.sweep_half_deg = 45;
  r.cfg.sweep_rate_dps = 25;
  r.cfg.look_r_m = 0.4;
  r.cfg.first_leg_m = 0.5;
  r.cfg.first_leg_heading_rad = -90 * deg;
  r.cfg.max_run_s = 300;
  r.plant.x = 1.5;
  r.reveal = false;
  r.world.reveal(r.plant, 3.0);
  for (int cy = 1; cy < 59; ++cy)
    for (int cx = 1; cx < 59; ++cx) {
      const double x = (cx + 0.5) * 0.05;
      if (x < 0.55 || x > 2.7) r.world.grid.add(cx, cy, -r.world.grid.get(cx, cy));
    }
  bool lost = false;
  std::int64_t lost_until = 0;
  std::uint64_t refused = 0, legs = 0;
  double unseen = 0;
  r.track = [&lost](double) { return !lost; };
  r.start();
  for (int i = 0; i < 60000 && !r.ex->ended(); ++i) {
    const ExploreStats& st = r.ex->stats();
    const bool moving = r.ex->phase() == Explorer::Phase::kTurn || r.ex->phase() == Explorer::Phase::kDrive;
    unseen = moving && st.lost_stops == 0 ? unseen + kTick / 1e9 : 0.0;
    r.force_flags = unseen > 0.53 ? static_cast<std::uint32_t>(kFlagVisionLost) : 0u;
    if (!lost && st.lost_stops == 1 && r.ex->phase() == Explorer::Phase::kDrive && std::hypot(r.plant.x - 1.5, r.plant.y - 1.5) > 0.3) {
      lost = true;
      lost_until = r.now + 1000000000;
      refused = st.still_refusals;
      legs = st.legs;
    }
    if (r.now < lost_until) r.force_flags = static_cast<std::uint32_t>(kFlagLost);
    r.tick();
  }
  check(lost, "LOST away from the stop: the case came up");
  check(r.ex->stats().still_refusals == refused, "LOST away from the stop: its sweep refuses nothing", static_cast<double>(r.ex->stats().still_refusals),
        static_cast<double>(refused));
  check(r.ex->stats().legs > legs + 2, "LOST away from the stop: exploring goes on", static_cast<double>(r.ex->stats().legs), static_cast<double>(legs));
}

// Shut in at the start, the first creep lost as it turns, and nothing to track until the body has turned `dark` degrees from there: a creep refused for that
// alone takes the short turns too, and creeps out (PR #334's review: it stayed for good). Dark all round, it ends after a bounded number of them.
void start_creep_untracked_test() {
  for (const double dark : {30.0, 400.0}) {
    ShutIn s(true);
    double unseen = 0, at = 99;
    s.go([&] {
      const bool moving = s.r.ex->phase() == Explorer::Phase::kTurn || s.r.ex->phase() == Explorer::Phase::kDrive;
      const bool lost = s.st().lost_stops > 0;
      unseen = moving && !lost && s.st().start_creeps == 1 ? unseen + kTick / 1e9 : 0.0;
      s.r.force_flags = unseen > 0.53 ? static_cast<std::uint32_t>(kFlagVisionLost) : 0u;
      if (lost && at > 9) at = s.r.plant.th;
      s.r.no_track = lost && std::fabs(std::remainder(s.r.plant.th - at, 2 * kPi)) * 180 / kPi < dark;
      return false;
    });
    std::printf("  creep lost, dark %.0f deg: %llu creeps, %llu driven, %llu short turns, %s\n", dark, static_cast<unsigned long long>(s.st().start_creeps),
                static_cast<unsigned long long>(s.st().start_creeps_done), static_cast<unsigned long long>(s.st().still_looks), s.r.ex->reason());
    check(s.st().lost_stops == 1 && s.r.ex->ended(), "creep untracked: lost once, and it ends", static_cast<double>(s.st().lost_stops), 1);
    if (dark < 360) {
      check(s.st().still_looks >= 1 && s.st().start_creeps_done >= 1, "creep untracked: it turns on and creeps out", static_cast<double>(s.st().start_creeps_done), 1);
    } else {
      check(s.st().still_looks == static_cast<std::uint64_t>(s.r.cfg.still_steps), "creep untracked, all round: the short turns are bounded",
            static_cast<double>(s.st().still_looks), s.r.cfg.still_steps);
      check(s.st().start_creeps == 1, "creep untracked, all round: no second creep", static_cast<double>(s.st().start_creeps), 1);
    }
  }
}

int main() {
  lost_leg_camera_test(false);
  lost_leg_camera_test(true);
  lost_then_look_test();
  lost_away_from_stop_test();
  start_creep_untracked_test();
  start_creep_trigger_test();
  start_creep_contact_test();
  start_creep_bounds_test();
  mark_lift_rule_test();
  stale_mark_loop_test();
  bins_test();
  near_rule_tests();
  near_wall_test();
  repeat_test();
  stop_rule_tests();
  wall_test();
  open_floor_test();
  fast_wall_test(0.25, 0.40);
  fast_wall_test(0.30, 0.38);
  fast_wall_test(0.60, 0.30);
  fast_open_test();
  fwd_look_test();
  start_stop_test();
  second_look_test();
  uncertified_end_test();
  look_giveup_test();
  silent_test();
  kerb_test();
  probe_decision_test();
  probe_run_test();
  probe_tof_rule_test();
  probe_tof_new_head_test();
  probe_tof_run_test();
  probe_nofloor_test();
  no_evidence_test();
  sonar_unchanged_test();
  if (failures != 0) {
    std::fprintf(stderr, "test_explorer_camera: %d FAILED\n", failures);
    return 1;
  }
  std::puts("test_explorer_camera: ok");
  return 0;
}
