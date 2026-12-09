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
#include <memory>
#include <string>
#include <vector>

#include "camera_stop.hpp"
#include "explorer.hpp"

namespace {

using namespace rover;
using namespace rover::slam;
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
  const CameraStopConfig c;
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
  double room_x0 = 0, room_y0 = 0, room_x1 = 3.0, room_y1 = 3.0;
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
      if (poles_too)
        for (const Seg& s : poles)
          if (seg_dist(px, py, s) < 0.02) return d;
    }
    return 99;
  }
  // The nearest foot in the body's corridor (0.16 m either side), from the lens, along the body's heading.
  double corridor_foot(bool poles_too = true) const {
    double best = 99;
    for (const double off : {-0.16, 0.0, 0.16}) {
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
enum class CamMode { kGeometry, kClear, kSilent };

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
  bool feed_camera = true;   // the owner calls on_camera_range (camera_range or not)
  bool reveal = true;        // the stand-in draws the room into the map (off: the map stays empty, as with no camera evidence yet)
  bool sonar_on = false;    // the sonar reports the plant's range (sonar mode); off: no range at all
  std::uint64_t cam_seq = 0;
  std::int64_t cam_next = 0;
  std::uint32_t rng = 12345;
  double cam_noise = 0.1;
  std::uint64_t cam_frames = 0;
  int tick_no = 0;

  Run() {
    cfg.box_x0 = -0.2;
    cfg.box_y0 = -0.2;
    cfg.box_x1 = 3.2;
    cfg.box_y1 = 3.2;
    cfg.settle_s = 0.2;
    cfg.camera_range = true;
  }
  void start() { ex.reset(new Explorer(cfg, &sink)); }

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
    if (cam == CamMode::kSilent) {
      in.status = "model does not describe the floor";
    } else {
      const double d = cam == CamMode::kGeometry ? plant.corridor_foot() : 99;
      in.answered = true;
      if (d <= 1.5) {
        in.foot = true;
        in.bands_foot = 3;
        in.range_m = std::max(0.05, d + cam_noise * uniform());
        in.at_bottom = d < 0.55;
      } else {
        in.range_m = 1.5;
        in.clear_to_m = 1.5;
        in.bands_clear = 5;
      }
    }
    ex->on_camera_range(now, in);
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
      p.flags = plant.flags;
      p.gyro_valid = true;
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
    }
    if (n % 100 == 0) send_cs();
    feed_cam();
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

int main() {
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
  no_evidence_test();
  sonar_unchanged_test();
  if (failures != 0) {
    std::fprintf(stderr, "test_explorer_camera: %d FAILED\n", failures);
    return 1;
  }
  std::puts("test_explorer_camera: ok");
  return 0;
}
