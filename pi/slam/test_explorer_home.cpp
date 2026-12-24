// Host test of going to a map pose and going home (rover-bot#149, docs/2026-12-10-go-home.md, pi/slam/explorer.hpp): the explorer on the
// kinematic stand-in of test_explorer_camera.cpp in a 3 m room, a camera range made from the stand-in's geometry (walls and poles are feet;
// "tapes" are feet the body drives over), and a home marker whose sightings the test makes the way the home fixer's agreement does: while the
// marker is 0.62 to 1.3 m away and within 35 degrees of where the body points, one every 0.3 s, in the map frame (here the stand-in's). Simulated time
// only (5 ms a tick).
//
// Checked: go to a pose over known free floor (arrives, turns to the heading asked); no known way (an unknown goal: it ends, it does not explore);
// go home with the marker where the map says; with the marker 1.2 m from where the map says (found by pivoting, the staging pose planned from the
// sighting); never found (parks at the map's origin and says the marker was not seen); a staging pose that cannot be reached (the nearest on the
// ring); no known way home; a foot in the way on the final leg (it stops 8 cm short, tries again, ends); the triangle's own tape (not a foot on the
// final leg, a foot when the exemption is off); the run that goes home after exploring (slam_explore_return_home), and the ends that must not; a stall
// on the final leg (the wheels hold, the pose goes on: no scale learnt from it, and no "parked on the marker" with the pose off: docs/2026-12-21-final-leg-stall.md);
// the leg check's clearance beside the body (corridor_margin_m: a post beside a leg, or beside the final leg, refused with it and not without; a clear way
// still driven; a rover touching a wall still has a leg away from it).
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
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

struct Sink : ExploreSink {
  int takes = 0;
  double lin = 0, ang = 0, pan = 0;
  std::int64_t last_intent_t = 0, now = 0;
  int intents = 0;
  std::vector<std::string> log_lines;
  int stuck_marks = 0;  // the contact marks handed to the map's stuck layer
  void stuck_mark(double, double, double, bool) override { ++stuck_marks; }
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
  std::vector<Seg> poles;   // block the body, the camera sees their foot, the map does not know them
  std::vector<Seg> tapes;   // the camera sees their foot, the body goes over them
  std::vector<Seg> hidden;  // block the body and the camera does not see them (something low, or in the floor model's blind patch)
  double gain = 0.115, deadband = 1.7, pack = 11.0, track = 0.18, body_r = 0.10;
  std::uint32_t flags = 0;
  double blocked_s = 0, path = 0, min_pole_gap = 1e9;
  bool touched = false;
  // The wheels held (Run::stall_at_m): the body does not move, and what it would have driven is the pose's phantom travel (ph_x, ph_y, taken by the Run)
  bool held = false;
  double free_v = 0, ph_x = 0, ph_y = 0;
  // Under 1: the body makes this share of the wheels' speed while the pose makes all of it (Run::drag_s; at odo_scale 1). free_v is then the pose's speed.
  double drag = 1.0;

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
    for (const Seg& s : hidden) g = std::min(g, seg_dist(px, py, s));
    return g - body_r;
  }
  double ray(double ox, double oy, double a) const {
    for (double d = 0.02; d < 3.9; d += 0.01) {
      const double px = ox + d * std::cos(a), py = oy + d * std::sin(a);
      if (px < room_x0 || px > room_x1 || py < room_y0 || py > room_y1) return d;
      for (const Seg& s : poles)
        if (seg_dist(px, py, s) < 0.02) return d;
      for (const Seg& s : tapes)
        if (seg_dist(px, py, s) < 0.02) return d;
    }
    return 99;
  }
  double corridor_foot() const {
    double best = 99;
    for (const double off : {-0.16, 0.0, 0.16}) {
      const double lx = x + 0.13 * std::cos(th) - off * std::sin(th), ly = y + 0.13 * std::sin(th) + off * std::cos(th);
      best = std::min(best, ray(lx, ly, th));
    }
    return best;
  }
  void step(std::int64_t now, double dt) {
    const bool timed_out = cmd_t == 0 || (now - cmd_t) > 300000000;
    if (timed_out) {
      vl = vr = 0;
    } else {
      const double l = std::max(-150.0, std::min(150.0, (cmd_lin - cmd_ang) * 150.0));
      const double r = std::max(-150.0, std::min(150.0, (cmd_lin + cmd_ang) * 150.0));
      auto speed = [&](double pwm) {
        if (pwm == 0) return 0.0;
        const double v = gain * std::max(0.0, (pack - 2.6) * std::fabs(pwm) / 255.0 - deadband);
        return pwm > 0 ? v : -v;
      };
      vl = speed(l);
      vr = speed(r);
    }
    const double d = cmd_pan - pan, m = 62.5 * dt;
    pan += std::fabs(d) <= m ? d : (d > 0 ? m : -m);
    double v = (vl + vr) / 2;
    double w = (vr - vl) / track;
    free_v = 0;
    if (held) {
      free_v = v;
      ph_x += v * std::cos(th) * dt;
      ph_y += v * std::sin(th) * dt;
      v = 0;
      w = 0;
    } else if (drag < 1.0) {
      free_v = v;
      ph_x += (1.0 - drag) * v * std::cos(th) * dt;
      ph_y += (1.0 - drag) * v * std::sin(th) * dt;
      v *= drag;
    }
    const double nx = x + v * std::cos(th) * dt, ny = y + v * std::sin(th) * dt;
    const bool blocked = v > 0 && wall_gap(nx, ny) < 0;
    if (blocked) {
      v = 0;
      blocked_s += dt;
    } else {
      blocked_s = 0;
    }
    const double px = x, py = y;
    x += v * std::cos(th) * dt;
    y += v * std::sin(th) * dt;
    th += w * dt;
    while (th > kPi) th -= 2 * kPi;
    while (th <= -kPi) th += 2 * kPi;
    path += std::hypot(x - px, y - py);
    last_v = v;
    last_w = w;
    for (const Seg& s : poles) min_pole_gap = std::min(min_pole_gap, seg_dist(x, y, s) - body_r);
    if (wall_gap(x, y) < -0.005) touched = true;
    const bool driving_fwd = !timed_out && cmd_lin > 0.2;
    if (driving_fwd && blocked_s > 1.0) flags |= kFlagStuck;
    if (!driving_fwd || std::fabs(v) > 0.02) flags &= ~static_cast<std::uint32_t>(kFlagStuck);
  }
};

struct World {
  TileGrid grid{0.05f, 64};
  double reach = 1.2;
  void reveal(const Plant& p, double reach_m) {
    const double cell = 0.05;
    const int x0 = static_cast<int>(std::floor((p.x - reach_m) / cell)), x1 = static_cast<int>(std::floor((p.x + reach_m) / cell));
    const int y0 = static_cast<int>(std::floor((p.y - reach_m) / cell)), y1 = static_cast<int>(std::floor((p.y + reach_m) / cell));
    for (int cy = y0; cy <= y1; ++cy) {
      for (int cx = x0; cx <= x1; ++cx) {
        const double px = (cx + 0.5) * cell, py = (cy + 0.5) * cell;
        if (std::hypot(px - p.x, py - p.y) > reach_m) continue;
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

struct Run {
  Sink sink;
  Plant plant;
  World world;
  ExploreConfig cfg;
  std::unique_ptr<Explorer> ex;
  std::int64_t now = 1000000000;
  bool holder_set = false;
  std::string holder;
  std::uint64_t cam_seq = 0;
  std::int64_t cam_next = 0, sight_next = 0;
  int tick_no = 0;
  bool reveal_all = true;   // the whole room is known (the map of an earlier run); off: only what the body has been near
  // the marker, as it truly lies (the stand-in's frame is the map's), and whether the finds are made
  bool marker_on = true;
  bool glimpses = false;     // single finds are told too (home_fix.hpp's glimpse sink), from 0.62 to 1.8 m
  char goal_text[64] = {0};  // the first "to a spot 0.85 m ... of home" the explorer had for the status
  bool sonar = false;       // a range sensor at the body's front: the final leg's blind metres stop for a reading the map does not explain
  bool vl_on_final = false;   // the filter says VISION_LOST from the moment the final leg begins (the new head's lens on a plain carpet: rover-bot#226)
  bool tape_nofloor = false;  // within 1.3 m of the marker every frame says "the floor model does not describe the floor" (the tape in the picture)
  // A patch of floor the floor model cannot describe (rover-bot#149, the real corner of 2026-12-11): while the body is inside it every frame says so, and no
  // foot is reported there. x0 > x1: no patch.
  double nf_x0 = 1, nf_x1 = 0, nf_y0 = -9, nf_y1 = 9;
  // The driven path the mapper's trail holds (the retrace follows it); null: none (every other test: the planner only).
  std::unique_ptr<Trail<kTrailCapacity>> trail;
  double trail_t = 0, trail_x = 0, trail_y = 0;
  void drive_to(double x, double y) {  // the trail is made of 1 cm steps: the mapper's poses
    if (!trail) trail.reset(new Trail<kTrailCapacity>());
    if (trail->size() == 0) {
      trail->add(static_cast<float>(x), static_cast<float>(y), 0.0f, 0, false);
      trail_x = x;
      trail_y = y;
      return;
    }
    const double len = std::hypot(x - trail_x, y - trail_y);
    const int n = static_cast<int>(std::ceil(len / 0.01));
    const double h = std::atan2(y - trail_y, x - trail_x);
    for (int i = 1; i <= n; ++i) trail->add(static_cast<float>(trail_x + (x - trail_x) * i / n), static_cast<float>(trail_y + (y - trail_y) * i / n), static_cast<float>(h), static_cast<std::uint32_t>(++trail_t * 100), false);
    trail_x = x;
    trail_y = y;
  }
  bool in_patch() const { return nf_x0 <= nf_x1 && plant.x >= nf_x0 && plant.x <= nf_x1 && plant.y >= nf_y0 && plant.y <= nf_y1; }
  bool still_only = false; // the agreeing sightings are made only while the body stands (as the fixer's rule of sharp frames has it)
  double mk_x = 2.2, mk_y = 1.5, mk_dir = 0;
  double sight_dx = 0.02, sight_dy = -0.02;  // where the finds put the marker's place, off its true one (each find's fwd/left vector stays the true one)
  // Each single find's vector points at that place too, as one camera's finds agree with each other. false (every test but home_stall_restore_test): at the
  // true marker, so the final leg's start distance (from the agreed sighting's place) is sight_dx longer than the finds' ranges and the first scale learnt
  // over 0.15 to 0.2 m reads x1.10 to 1.15 with a true 1.00 (docs/2026-12-26-stall-scale-restore.md, "The stand-in's first scale"). With it on, main ends
  // some of the held legs those tests check farther than their 0.15 m: the high first scale had been making up for the low scale after the stall.
  bool finds_agree = false;
  int pose_every = 13;                        // ticks between poses told to the explorer (about the camera's rate, as on the rover)
  double pose_sd = 0.08;
  // The pose's scale (docs/2026-12-11-park-error.md): the reported pose travels 1 / odo_scale of what the body truly drives, and a home fix (the body still for
  // 0.6 s with the marker in view) puts it right again, moving the frame (on_frame_change). 1: the pose is the body.
  double odo_scale = 1.0;
  double rep_x = 0, rep_y = 0, last_tx = 0, last_ty = 0, still_s = 0;
  bool rep_init = false;
  int fixes = 0;
  // A stall on the final leg (docs/2026-12-21-final-leg-stall.md, the twin of 2026-12-20): once the body is stall_at_m from the marker on a final leg, driving,
  // its wheels hold for stall_s while the reported pose goes on at the speed it would have driven (the pose's travel, none of the body's). 0: none.
  double stall_at_m = 0, stall_s = 0, stall_t = 0;
  bool stall_done = false;
  // For drag_s after the hold lets go the body is slower than the pose (Plant::drag = drag_share): the twin's wheels just letting go. 0: it restarts at once.
  double drag_s = 0, drag_share = 1.0, drag_t = 0;
  bool stall_pose_still = false;  // the pose stands while the wheels hold (the push stop's case), instead of going on
  bool stall_any_leg = false;     // the hold may begin before the final leg too
  // Once the back-off after the first push stop drives, the filter says LOST for this long. 0: never.
  double lost_in_backoff_s = 0, lost_t = 0;
  bool lost_now = false;
  // A false stall late on the final leg (the review of PR #276): once the body is bump_at_m from the marker on a final leg, each single find reads the range
  // bump_m long until the explorer counts a stall on the leg; then bump_after finds more are told true and the finds stop (the visible part's end). 0: none.
  double bump_at_m = 0, bump_m = 0;
  int bump_after = 1, bump_left = -1;
  bool rep_on() const { return odo_scale != 1.0 || stall_at_m > 0; }
  double rx() const { return rep_on() ? rep_x : plant.x; }
  double ry() const { return rep_on() ? rep_y : plant.y; }

  Run() {
    cfg.box_x0 = -0.2;
    cfg.box_y0 = -0.2;
    cfg.box_x1 = 3.2;
    cfg.box_y1 = 3.2;
    cfg.settle_s = 0.2;
    cfg.camera_range = true;  // the close approach, as the rover runs it
    cfg.home_x = 2.2;
    cfg.home_y = 1.5;
    cfg.home_heading = 0;
    cfg.max_run_s = 900;
  }
  void start() {
    ex.reset(new Explorer(cfg, &sink));
    if (trail) ex->set_trail(trail.get());
    if (reveal_all) {
      Plant c;
      c.x = 1.5;
      c.y = 1.5;
      world.reveal(c, 3.0);
    }
  }

  void send_cs() {
    ew::ControlStateIn cs;
    std::snprintf(cs.holder_id, sizeof cs.holder_id, "%s", holder.c_str());
    cs.holder_role = holder.empty() ? 0 : 2;
    ex->on_control_state(now, cs);
  }

  void feed_cam() {
    if (now < cam_next) return;
    cam_next = cam_next == 0 ? now + 66666667 : cam_next + 66666667;
    CameraRangeIn in;
    in.seq = ++cam_seq;
    in.t_ns = now;
    in.pan_rad = plant.pan * kPi / 180.0;
    in.status = "used";
    const double d = plant.corridor_foot();
    in.answered = true;
    if ((tape_nofloor && std::hypot(mk_x - plant.x, mk_y - plant.y) < 1.3) || in_patch()) {  // the tape fills the picture: the floor model does not describe it
      in.status = "model does not describe the floor";
      in.answered = false;
      ex->on_camera_range(now, in);
      return;
    }
    if (d <= 1.5) {
      in.foot = true;
      in.bands_foot = 3;
      in.range_m = std::max(0.05, d);
      in.at_bottom = d < 0.55;
      if (d < 0.55) in.range_m = 0.55;
    } else {
      in.range_m = 1.5;
      in.clear_to_m = 1.5;
      in.bands_clear = 5;
    }
    ex->on_camera_range(now, in);
  }

  // The home fixer's agreement: the marker seen from 0.62 to 1.3 m, within 35 degrees of the body's heading (the head's sweep is not modelled:
  // a pivot of the body is what the search does here).
  void feed_sighting() {
    if (!marker_on || now < sight_next) return;
    sight_next = now + 300000000;
    const double dx = mk_x - plant.x, dy = mk_y - plant.y;
    const double d = std::hypot(dx, dy);
    const double off = std::fabs(std::atan2(std::sin(std::atan2(dy, dx) - plant.th), std::cos(std::atan2(dy, dx) - plant.th)));
    if (glimpses && bump_left != 0 && d >= 0.62 && d <= 1.8 && off <= 30.0 * kPi / 180.0) {  // a single find, sharp or not
      HomeSighting g;
      g.valid = true;
      g.t_ns = now;
      g.x = rx() + (mk_x - plant.x) + sight_dx;
      g.y = ry() + (mk_y - plant.y) + sight_dy;
      // the find's vector in the body's frame: to the true marker, or with finds_agree to the place the finds put it
      const double fx = finds_agree ? dx + sight_dx : dx, fy = finds_agree ? dy + sight_dy : dy;
      g.fwd_m = std::cos(plant.th) * fx + std::sin(plant.th) * fy;
      g.left_m = -std::sin(plant.th) * fx + std::cos(plant.th) * fy;
      g.sigma_m = 0.05;
      g.n = 1;
      if (bump_left > 0) {
        --bump_left;
      } else if (bump_m > 0 && ex->stats().home_final_legs >= 1 && d <= bump_at_m) {  // the range read long, until the stall is counted
        g.fwd_m *= (d + bump_m) / d;
        g.left_m *= (d + bump_m) / d;
      }
      const std::uint64_t stalls = ex->stats().home_leg_stalls;
      ex->on_home_glimpse(now, g);
      if (bump_m > 0 && bump_left < 0 && ex->stats().home_leg_stalls > stalls) bump_left = bump_after;
    }
    if (still_only && (std::fabs(plant.held ? plant.free_v : plant.last_v) > 0.02 || std::fabs(plant.last_w) > 0.05)) return;  // the agreement needs sharp frames (by the pose's speed)
    if (d < 0.62 || d > 1.3 || off > 35.0 * kPi / 180.0) return;
    HomeSighting sg;
    sg.valid = true;
    sg.t_ns = now;
    sg.x = rx() + (mk_x - plant.x) + sight_dx;
    sg.y = ry() + (mk_y - plant.y) + sight_dy;
    sg.sigma_m = 0.04;
    sg.spread_m = 0.05;
    sg.n = 6;
    sg.point_known = true;
    sg.point_dir = mk_dir;
    sg.point_sigma = 0.05;
    ex->on_home_sighting(now, sg);
  }

  void tick() {
    sink.now = now;
    const int n = tick_no++;
    if (rep_on()) {
      if (!rep_init) {
        rep_x = plant.x;
        rep_y = plant.y;
        last_tx = plant.x;
        last_ty = plant.y;
        rep_init = true;
      }
      if (stall_pose_still) plant.ph_x = plant.ph_y = 0;
      rep_x += (plant.x - last_tx) / odo_scale + plant.ph_x;
      rep_y += (plant.y - last_ty) / odo_scale + plant.ph_y;
      plant.ph_x = plant.ph_y = 0;
      last_tx = plant.x;
      last_ty = plant.y;
    }
    if (stall_at_m > 0 && !stall_done) {
      if (!plant.held && (stall_any_leg || ex->stats().home_final_legs >= 1) && plant.cmd_lin > 0.2 && dist_to(mk_x, mk_y) <= stall_at_m) plant.held = true;
      if (plant.held) {
        stall_t += kTick / 1e9;
        if (stall_t >= stall_s) {
          plant.held = false;
          stall_done = true;
        }
      }
    }
    plant.drag = stall_done && drag_t < drag_s ? drag_share : 1.0;
    if (plant.drag < 1.0) drag_t += kTick / 1e9;
    if (odo_scale != 1.0) {
      // (a held body whose pose goes on is not standing to the fixer)
      const bool still = !(plant.held && !stall_pose_still && plant.free_v > 0.02) && std::fabs(plant.last_v) < 0.02 && std::fabs(plant.last_w) < 0.05;
      still_s = still ? still_s + kTick / 1e9 : 0;
      const double dm = std::hypot(mk_x - plant.x, mk_y - plant.y);
      const double bm = std::atan2(mk_y - plant.y, mk_x - plant.x);
      const bool in_view = dm >= 0.62 && dm <= 1.3 && std::fabs(std::atan2(std::sin(bm - plant.th), std::cos(bm - plant.th))) <= 35.0 * kPi / 180.0;
      if (still_s >= 0.6 && in_view && ex->going_home() && std::hypot(rep_x - plant.x, rep_y - plant.y) > 0.02) {  // a home fix: the pose is put right
        rep_x = plant.x;
        rep_y = plant.y;
        ++fixes;
        ex->on_frame_change(now);
        still_s = 0;
      }
    }
    lost_now = lost_t < lost_in_backoff_s && (lost_t > 0 || (ex->stats().stall_stops >= 1 && plant.cmd_lin < 0));
    if (lost_now) lost_t += kTick / 1e9;
    if (n % pose_every == 0) {
      ExplorePose p;
      p.t_ns = now;
      p.valid = true;
      p.x = rx();
      p.y = ry();
      p.heading = plant.th;
      p.v = plant.held ? (stall_pose_still ? 0.0 : plant.free_v) : (plant.drag < 1.0 ? plant.free_v : plant.last_v);  // (a held body's pose goes on)
      p.w = plant.last_w;
      p.gain_l = plant.gain;
      p.gain_r = plant.gain;
      p.deadband = plant.deadband;
      p.flags = plant.flags | ((vl_on_final && ex->stats().home_final_legs >= 1) ? kFlagVisionLost : 0u);
      if (lost_now) p.flags |= kFlagLost;
      p.gyro_valid = true;
      p.sd_m = pose_sd;
      ex->on_pose(now, p);
    }
    if (n % 20 == 0) {
      BusState s;
      s.have_pan = true;
      s.pan_applied_deg = static_cast<float>(plant.pan);
      s.have_range = sonar;
      s.range_cm = 999;
      if (sonar) {  // a range sensor at the front looking along the heading (walls and poles, the tape is flat)
        double best = 99;
        const double fx = plant.x + 0.095 * std::cos(plant.th), fy = plant.y + 0.095 * std::sin(plant.th);
        for (double d = 0.02; d < 3.9 && best == 99; d += 0.01) {
          const double px = fx + d * std::cos(plant.th), py = fy + d * std::sin(plant.th);
          if (px < plant.room_x0 || px > plant.room_x1 || py < plant.room_y0 || py > plant.room_y1) best = d;
          for (const Seg& sg : plant.poles)
            if (Plant::seg_dist(px, py, sg) < 0.02) best = d;
        }
        s.range_cm = static_cast<float>(std::min(999.0, best * 100.0));
      }
      s.pack_v = static_cast<float>(plant.pack);
      ew::StateStatusIn st;
      std::snprintf(st.mode, sizeof st.mode, "IDLE");
      st.pack_v = static_cast<float>(plant.pack);
      ex->on_state(now, s, st);
      if (!reveal_all) world.reveal(plant, world.reach);
    }
    if (n % 100 == 0) send_cs();
    feed_cam();
    feed_sighting();
    const int takes_before = sink.takes;
    ex->tick(now, world.grid);
    if (goal_text[0] == '\0') ex->home_goal_text(goal_text, sizeof goal_text);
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
  // Runs until the explorer ends (at most `seconds` of simulated time).
  void run(double seconds) {
    const int n = static_cast<int>(seconds / (kTick / 1e9));
    for (int i = 0; i < n && !ex->ended(); ++i) tick();
  }
  double dist_to(double x, double y) const { return std::hypot(plant.x - x, plant.y - y); }
  double heading_err_deg(double h) const {
    return std::fabs(std::atan2(std::sin(plant.th - h), std::cos(plant.th - h))) * 180.0 / kPi;
  }
};

void report(const char* name, const Run& r) {
  const ExploreStats& st = r.ex->stats();
  if (std::getenv("HOME_TEST_LOG") != nullptr && std::strstr(name, std::getenv("HOME_TEST_LOG")) != nullptr)
    for (const auto& l : r.sink.log_lines) std::printf("      | %s\n", l.c_str());
  std::printf("  %s: %.0f s, ended \"%s\", at (%.2f, %.2f) heading %.0f deg, %.1f m driven, legs %llu, final legs %llu, search pivots %llu, park error %.2f m\n", name,
              static_cast<double>(r.now - 1000000000) / 1e9, r.ex->reason(), r.plant.x, r.plant.y, r.plant.th * 180.0 / kPi, r.plant.path,
              static_cast<unsigned long long>(st.legs), static_cast<unsigned long long>(st.home_final_legs),
              static_cast<unsigned long long>(st.home_search_pivots), st.home_park_err_m);
}

// ---- go to a map pose ----

void goto_test() {
  Run r;
  r.cfg.mode = ExploreMode::kGoto;
  r.cfg.goto_x = 2.4;
  r.cfg.goto_y = 2.2;
  r.cfg.goto_heading = kPi / 2;
  r.cfg.goto_heading_set = true;
  r.start();
  r.run(600);
  report("goto", r);
  check(r.ex->ended() && r.ex->arrived(), "goto: it arrived");
  check(std::strncmp(r.ex->reason(), "arrived", 7) == 0, "goto: the reason says so");
  check(r.dist_to(2.4, 2.2) <= 0.15, "goto: within 15 cm of the goal", r.dist_to(2.4, 2.2), 0.15);
  check(r.heading_err_deg(kPi / 2) <= 8, "goto: facing the heading asked", r.heading_err_deg(kPi / 2), 8);
  check(!r.plant.touched, "goto: no contact");
  check(r.ex->stats().goto_legs >= 2 && r.ex->stats().goto_plans >= 2, "goto: legs of a plan to a place", static_cast<double>(r.ex->stats().goto_legs), 2);
  check(r.ex->stats().plans == 0, "goto: the frontier planner was not asked");
}

void goto_no_way_test() {
  Run r;
  r.reveal_all = false;  // only 1.2 m round the start is known: the goal is in the unknown
  r.cfg.mode = ExploreMode::kGoto;
  r.cfg.goto_x = 2.6;
  r.cfg.goto_y = 1.5;
  r.start();
  r.run(300);
  report("goto, unknown goal", r);
  check(r.ex->ended() && !r.ex->arrived(), "no way: it ended without arriving");
  check(std::strstr(r.ex->reason(), "no known way") != nullptr, "no way: and says so");
  check(r.dist_to(0.5, 1.5) < 0.4, "no way: it did not go exploring", r.dist_to(0.5, 1.5), 0.4);
  check(r.ex->stats().goto_no_way >= 1, "no way: counted");
}

// ---- go home ----

void home_cfg(Run* r, double limit_s = 600) {
  r->cfg.mode = ExploreMode::kHome;
  r->cfg.max_run_s = limit_s;
}

void home_found_test() {
  Run r;
  home_cfg(&r);
  r.start();
  r.run(600);
  report("home, marker where the map says", r);
  check(r.ex->ended() && r.ex->home_parked(), "home: parked");
  check(r.ex->home_seen(), "home: the marker was seen");
  check(r.dist_to(2.2, 1.5) <= 0.15, "home: within 15 cm of the marker", r.dist_to(2.2, 1.5), 0.15);
  check(r.heading_err_deg(0) <= 8, "home: heading along the point", r.heading_err_deg(0), 8);
  const ExploreStats& st = r.ex->stats();
  check(st.home_approach_legs >= 1 && st.home_final_legs == 1 && st.home_not_seen == 0, "home: approach legs, one final leg, found");
  check(st.home_park_err_m > 0.03 && st.home_park_err_m < 0.20, "home: the park error is estimated from the finds", st.home_park_err_m, 0.1);
  check(st.home_stage_fallbacks == 0, "home: no staging pose was given up");
  check(r.sink.logged("final leg") && r.sink.logged("staging pose") && r.sink.logged("the marker is seen"), "home: the phases are in the log");
  check(std::strstr(r.ex->reason(), "parked on the marker") != nullptr, "home: the reason says parked", 0, 0);
  check(!r.plant.touched, "home: no contact");
}

// The camera loses the floor from the moment the final leg begins and does not find it again: the leg is not ended by it (rover-bot#226), it goes on at the
// creep on the wheels and parks on the marker.
void home_final_vision_lost_test() {
  Run r;
  home_cfg(&r);
  r.vl_on_final = true;
  r.start();
  r.run(600);
  report("home, VISION_LOST from the final leg on", r);
  const ExploreStats& st = r.ex->stats();
  check(r.ex->ended() && r.ex->home_parked(), "final VISION_LOST: parked");
  check(r.dist_to(2.2, 1.5) <= 0.15, "final VISION_LOST: within 15 cm of the marker", r.dist_to(2.2, 1.5), 0.15);
  check(st.home_final_legs == 1 && st.lost_stops == 0, "final VISION_LOST: one final leg, no lost stop", static_cast<double>(st.lost_stops), 0);
  check(r.sink.logged("VISION_LOST on the final leg"), "final VISION_LOST: the log says it went on at the creep");
  check(!r.plant.touched, "final VISION_LOST: no contact");
}

void home_off_test() {
  Run r;
  home_cfg(&r);
  r.mk_x = 1.9;  // 1.2 m from where the map says (2.2, 1.2): found after a pivot of the body, the staging pose planned from the sighting
  r.mk_y = 2.3;
  r.cfg.home_y = 1.2;
  r.start();
  r.run(600);
  report("home, marker 1.2 m off", r);
  check(std::hypot(r.mk_x - r.cfg.home_x, r.mk_y - r.cfg.home_y) > 1.1, "off: the marker is 1.1 m or more from the map's place");
  check(r.ex->ended() && r.ex->home_parked() && r.ex->home_seen(), "off: parked, seen");
  check(r.dist_to(r.mk_x, r.mk_y) <= 0.15, "off: on the marker, not on the map's place", r.dist_to(r.mk_x, r.mk_y), 0.15);
  check(r.dist_to(r.cfg.home_x, r.cfg.home_y) > 0.9, "off: far from the map's place", r.dist_to(r.cfg.home_x, r.cfg.home_y), 0.9);
  check(r.heading_err_deg(0) <= 8, "off: heading along the point", r.heading_err_deg(0), 8);
  check(r.ex->stats().home_search_pivots >= 1, "off: it pivoted to find it", static_cast<double>(r.ex->stats().home_search_pivots), 1);
  check(r.sink.logged("first to the staging pose") || r.ex->stats().home_final_legs == 1, "off: a sighting beyond 1.05 m goes to the staging pose first (or the final leg was short)");
  check(r.ex->stats().home_final_legs == 1, "off: one final leg", static_cast<double>(r.ex->stats().home_final_legs), 1);
}

// The marker 1.5 m from the map's place, in the way of a leg (seen from 1.8 m by single finds, and agreed on only when the rover stands): the glimpse
// stops the rover on its way and turns it to face the triangle, it stands, and the sighting makes the final leg.
void home_glimpse_test() {
  Run r;
  home_cfg(&r);
  r.mk_x = 1.5;
  r.mk_y = 2.6;
  r.cfg.home_y = 1.3;
  r.glimpses = true;
  r.still_only = true;
  r.start();
  r.run(700);
  report("home, glimpse", r);
  check(r.ex->ended() && r.ex->home_parked() && r.ex->home_seen(), "glimpse: parked, seen");
  check(r.dist_to(r.mk_x, r.mk_y) <= 0.15, "glimpse: on the marker", r.dist_to(r.mk_x, r.mk_y), 0.15);
  check(r.ex->stats().home_glimpses >= 1, "glimpse: single finds were told", static_cast<double>(r.ex->stats().home_glimpses), 1);
  check(r.ex->stats().home_glimpses_acted >= 1 && r.sink.logged("a glimpse of the triangle"), "glimpse: one stopped the rover to look", static_cast<double>(r.ex->stats().home_glimpses_acted), 1);
}

// The same, with the new head's rule (rover-bot#226: a glimpse beyond home_glimpse_near_m is driven nearer to, to the staging distance from it, before the stare):
// the rover drives toward the glimpse first, then stares, and the sighting makes the final leg.
void home_glimpse_approach_test() {
  Run r;
  home_cfg(&r);
  r.mk_x = 1.5;
  r.mk_y = 2.6;
  r.cfg.home_y = 1.3;
  r.cfg.home_glimpse_near_m = 1.0;
  r.glimpses = true;
  r.still_only = true;
  r.start();
  r.run(700);
  report("home, glimpse approach", r);
  check(r.ex->ended() && r.ex->home_parked() && r.ex->home_seen(), "glimpse approach: parked, seen");
  check(r.dist_to(r.mk_x, r.mk_y) <= 0.15, "glimpse approach: on the marker", r.dist_to(r.mk_x, r.mk_y), 0.15);
  check(r.ex->stats().home_glimpse_approaches >= 1 && r.sink.logged("nearer to it, then the stare"), "glimpse approach: it drove nearer to the glimpse first",
        static_cast<double>(r.ex->stats().home_glimpse_approaches), 1);
}

void home_never_found_test() {
  Run r;
  home_cfg(&r);
  r.marker_on = false;
  r.start();
  r.run(900);
  report("home, never found", r);
  check(r.ex->ended() && r.ex->home_parked(), "never: it ended parked");
  check(!r.ex->home_seen(), "never: the marker was not seen");
  check(std::strstr(r.ex->reason(), "not seen") != nullptr, "never: and the reason says so");
  check(r.dist_to(2.2, 1.5) <= 0.20, "never: parked at the map's origin by the estimate", r.dist_to(2.2, 1.5), 0.2);
  check(r.ex->stats().home_search_pivots == static_cast<std::uint64_t>(2 * r.cfg.home_search_pivots), "never: the whole search was made, here and at the staging pose",
        static_cast<double>(r.ex->stats().home_search_pivots), 2 * r.cfg.home_search_pivots);
  check(std::fabs(r.ex->home_park_error_m() - r.pose_sd) < 0.01, "never: the error is the filter's own sd", r.ex->home_park_error_m(), r.pose_sd);
  check(r.ex->stats().home_not_seen == 1, "never: counted");
}

// A range sensor, the marker 0.3 m from the wall the map knows: the reading of the wall on the final leg's blind metres is explained, the rover parks on it.
void home_wall_sonar_test() {
  Run r;
  home_cfg(&r);
  r.sonar = true;
  r.cfg.camera_range = false;  // (the camera's close approach and a range sensor are one or the other)
  r.mk_x = r.cfg.home_x = 2.7;
  r.mk_y = r.cfg.home_y = 1.5;
  r.start();
  r.run(600);
  report("home, wall behind the marker, range sensor", r);
  check(r.ex->ended() && r.ex->home_parked() && r.ex->home_seen(), "wall: parked, seen");
  check(r.dist_to(2.7, 1.5) <= 0.15, "wall: on the marker", r.dist_to(2.7, 1.5), 0.15);
  std::printf("  the status text while it approached: \"%s\"\n", r.goal_text);
  check(std::strstr(r.goal_text, "to a spot 0.") != nullptr && std::strstr(r.goal_text, " of home") != nullptr, "the status says where it is heading", 0, 0);
  check(!r.plant.touched, "wall: no contact");
}

// The same, a pole the map does not know right behind the marker (a dog on it): the reading is not explained and the final leg stops short of it.
void home_unexplained_sonar_test() {
  Run r;
  home_cfg(&r);
  r.sonar = true;
  r.cfg.camera_range = false;
  r.mk_x = r.cfg.home_x = 2.0;
  r.mk_y = r.cfg.home_y = 1.5;
  r.plant.poles.push_back(Seg{2.15, 1.2, 2.15, 1.8});
  r.start();
  r.run(600);
  report("home, an unknown thing behind the marker, range sensor", r);
  check(!r.plant.touched, "unexplained: no contact");
  check(r.ex->stats().range_stops >= 1 || r.dist_to(2.0, 1.5) > 0.15, "unexplained: the reading stopped the final leg", static_cast<double>(r.ex->stats().range_stops), 1);
  check(r.plant.min_pole_gap > 0.0, "unexplained: kept clear of the pole", r.plant.min_pole_gap, 0.0);
}

// The pose reads the body's travel 1.5 times short (the twin's pose, 1.1 to 1.9 over the recordings of the parking error): the final leg is driven by the scale the
// home fixes measured, and the body ends on the marker; with the learning off (home_scale_min_m 0) it goes by the pose and overshoots.
void home_scale_run(Run* r, double scale, bool learn, bool servo) {
  home_cfg(r);
  r->odo_scale = scale;
  r->glimpses = servo;  // single finds go on while it drives (the servo's)
  r->plant.x = 1.0;  // 1.2 m from the marker, facing it: a fix at once, then the move to the staging pose and a second fix
  r->plant.y = 1.5;
  r->cfg.home_scale_min_m = learn ? 0.12 : 0;
  r->cfg.home_servo = servo;
  r->start();
  r->run(600);
}
void home_scale_test() {
  // 1. the fixes' scale only (the final leg is as long as the sighting said, by that scale)
  Run on;
  home_scale_run(&on, 1.5, true, false);
  report("home, the pose reads its travel 1.5 times short, scale learned from the fixes", on);
  std::printf("  fixes %d, the pose's scale x%.2f from %llu stretches\n", on.fixes, on.ex->stats().home_scale,
              static_cast<unsigned long long>(on.ex->stats().home_scale_stretches));
  check(on.ex->ended() && on.ex->home_parked() && on.ex->home_seen(), "scale: parked, seen");
  check(on.ex->stats().home_scale_stretches >= 1 && on.ex->stats().home_scale > 1.25 && on.ex->stats().home_scale < 1.75, "scale: learned from the fixes",
        on.ex->stats().home_scale, 1.5);
  check(on.dist_to(on.mk_x, on.mk_y) <= 0.15, "scale: on the marker", on.dist_to(on.mk_x, on.mk_y), 0.15);
  // 2. neither: the pose's own distance, an overshoot of the scale's share of the leg
  Run off;
  home_scale_run(&off, 1.5, false, false);
  report("home, the pose reads its travel 1.5 times short, scale ignored", off);
  check(off.dist_to(off.mk_x, off.mk_y) > on.dist_to(on.mk_x, on.mk_y) + 0.05, "scale: ignoring it costs distance", off.dist_to(off.mk_x, off.mk_y), on.dist_to(on.mk_x, on.mk_y));
  // 3. the servo alone: the marker's own range while the finds go on, and the scale they show
  Run sv;
  home_scale_run(&sv, 1.5, false, true);
  report("home, the pose reads its travel 1.5 times short, final leg servoed on the marker's range", sv);
  std::printf("  the final leg's scale x%.2f from %llu updates\n", sv.ex->stats().home_leg_scale, static_cast<unsigned long long>(sv.ex->stats().home_servo_updates));
  check(sv.ex->stats().home_servo_updates >= 1 && sv.ex->stats().home_leg_scale > 1.3 && sv.ex->stats().home_leg_scale < 1.7, "servo: the leg's scale from the finds",
        sv.ex->stats().home_leg_scale, 1.5);
  check(sv.dist_to(sv.mk_x, sv.mk_y) <= 0.15, "servo: on the marker", sv.dist_to(sv.mk_x, sv.mk_y), 0.15);
  // (the pose short of the marker by the scale's share of the leg is what the scale says, not a park off the marker; nor is a pose that reads short a stall)
  check(std::strstr(sv.ex->reason(), "parked on the marker") != nullptr && sv.ex->stats().home_park_off_m < 0.08, "servo: the scale's gap is not a park off the marker",
        sv.ex->stats().home_park_off_m, 0.08);
  check(sv.ex->stats().home_leg_stalls == 0, "servo: a pose that reads short is no stall", static_cast<double>(sv.ex->stats().home_leg_stalls), 0);
  check(std::strstr(on.ex->reason(), "parked on the marker") != nullptr, "scale: the fixes' scale's gap is not a park off the marker", on.ex->stats().home_park_off_m, 0);
  Run one;
  home_scale_run(&one, 1.0, true, true);
  check(std::fabs(one.ex->stats().home_scale - 1.0) < 0.01, "scale: a true pose keeps 1", one.ex->stats().home_scale, 1.0);
  check(one.dist_to(one.mk_x, one.mk_y) <= 0.15, "servo: a true pose, on the marker", one.dist_to(one.mk_x, one.mk_y), 0.15);
  check(one.ex->stats().home_leg_stalls == 0 && std::strstr(one.ex->reason(), "parked on the marker") != nullptr, "servo: a true pose, no stall, on the marker",
        static_cast<double>(one.ex->stats().home_leg_stalls), 0);
}

// The twin's stall of 2026-12-20 (rover-bot#149, docs/2026-12-21-final-leg-stall.md): on the final leg the wheels hold for 4 s while the pose goes on (about 0.35 m),
// with the finds of the marker going on. The guard: the stall is seen and counted, the leg's scale stays the pose's (1 here: the pose is true but for the
// stall), the leg's end follows the marker's range, so the body ends on the marker; the pose, which went on, is 0.3 m or more from where the leg would end
// on it, so the end does not say "parked on the marker". Without the guard the range closing after the stall over all that travel was taken for the pose's
// scale (the floor, x0.6): the leg grew and the body drove past the triangle; with the park's check off too it said "parked on the marker".
void home_stall_run(Run* r, double share, double off_m) {
  home_cfg(r);
  r->glimpses = true;
  r->plant.x = 1.0;  // 1.2 m from the marker, facing it (home_scale_run's start: the glimpses from 1.8 m of the default start are not this test's)
  r->plant.y = 1.5;
  r->stall_at_m = 0.80;
  r->stall_s = 4.0;
  r->cfg.home_servo_stall_share = share;
  r->cfg.home_stall_sliding = false;  // the stall check in blocks; the same hold with the sliding check, the one shipped, is in home_stall_sliding_test
  r->cfg.home_park_off_m = off_m;
  r->start();
  r->run(600);
}
void home_stall_test() {
  Run g;
  home_stall_run(&g, 0.3, 0.15);
  report("home, the wheels hold 4 s on the final leg, the pose goes on", g);
  const ExploreStats& st = g.ex->stats();
  std::printf("  stalls %llu, leg scale x%.2f, pose off the leg's end on the marker %.2f m, truth %.2f m from the marker\n", static_cast<unsigned long long>(st.home_leg_stalls),
              st.home_leg_scale, st.home_park_off_m, g.dist_to(g.mk_x, g.mk_y));
  check(g.stall_done, "stall: the wheels held and let go on the final leg");
  check(g.ex->ended() && g.ex->home_parked() && g.ex->home_seen(), "stall: parked, seen");
  check(st.home_leg_stalls >= 1 && g.sink.logged("a stall, not a scale"), "stall: seen on the final leg and named in the log", static_cast<double>(st.home_leg_stalls), 1);
  check(std::fabs(st.home_leg_scale - 1.0) < 0.15, "stall: no scale learnt from it", st.home_leg_scale, 1.0);
  check(g.dist_to(g.mk_x, g.mk_y) <= 0.15, "stall: the leg's end followed the range, on the marker", g.dist_to(g.mk_x, g.mk_y), 0.15);
  check(st.home_park_off_m > 0.2, "stall: the pose went on, off where the leg would end", st.home_park_off_m, 0.2);
  check(std::strstr(g.ex->reason(), "parked on the marker") == nullptr && std::strstr(g.ex->reason(), "NOT known to be on it") != nullptr,
        "stall: the end does not say parked on the marker");
  check(st.home_park_err_m >= st.home_park_off_m, "stall: the park error includes the pose's gap", st.home_park_err_m, st.home_park_off_m);
  // without the guard and the park's check: the twin's run
  Run old;
  home_stall_run(&old, 0, 0);
  report("home, the same stall, no guard, no park check", old);
  std::printf("  stalls %llu, leg scale x%.2f, truth %.2f m from the marker\n", static_cast<unsigned long long>(old.ex->stats().home_leg_stalls), old.ex->stats().home_leg_scale,
              old.dist_to(old.mk_x, old.mk_y));
  check(old.ex->stats().home_leg_scale < 0.8, "no guard: the stall was taken for a scale", old.ex->stats().home_leg_scale, 0.8);
  check(old.dist_to(old.mk_x, old.mk_y) > g.dist_to(g.mk_x, g.mk_y) + 0.15, "no guard: the leg grew, past the triangle", old.dist_to(old.mk_x, old.mk_y), g.dist_to(g.mk_x, g.mk_y));
  check(std::strstr(old.ex->reason(), "parked on the marker") != nullptr, "no guard, no check: it said parked on the marker");
  // the park's check needs the guard: a stall taken for a scale is what that scale explains (the pose went past the marker by what the wrong scale says it
  // should), so the check alone does not see it. Both are on by default.
  Run chk;
  home_stall_run(&chk, 0, 0.15);
  report("home, the same stall, no guard, the park's check on", chk);
  check(chk.ex->stats().home_park_off_m < 0.15 && chk.dist_to(chk.mk_x, chk.mk_y) > 0.3, "park check alone: a stall taken for a scale is not seen by it",
        chk.ex->stats().home_park_off_m, 0.15);
}

// A false stall late on the final leg (the review of PR #276): the pose reads its travel 1.5 times short, the finds have learnt that scale, and late on the leg
// the finds read the range 0.3 m long until the stall check fires; one true find follows and then the visible part ends. The stall goes back to the scale
// measured over the travel the check had passed (x1.5), not the run's (1: no fixes' scale here), so the blind part is driven on it and the park, on the
// marker, is not called off it. (Going back to the run's scale, as PR #276 did, ended the body 0.31 m past the marker and the park's check read 0.22 m off.)
void home_late_stall_test() {
  Run r;
  home_cfg(&r);
  r.odo_scale = 1.5;
  r.glimpses = true;
  r.plant.x = 1.0;  // home_scale_run's start
  r.plant.y = 1.5;
  r.cfg.home_scale_min_m = 0;  // (the fixes' scale off: the run's scale is 1, the leg's is the finds')
  r.bump_at_m = 0.9;  // (from 0.9 m the check fires at 0.8 to 0.7 m, after a stretch has passed with the scale learnt)
  r.bump_m = 0.3;
  r.start();
  r.run(600);
  report("home, x1.5 pose, servoed, a false stall late on the final leg", r);
  const ExploreStats& st = r.ex->stats();
  std::printf("  stalls %llu, leg scale x%.2f, pose off the leg's end on the marker %.2f m, truth %.2f m from the marker\n", static_cast<unsigned long long>(st.home_leg_stalls),
              st.home_leg_scale, st.home_park_off_m, r.dist_to(r.mk_x, r.mk_y));
  check(r.ex->ended() && r.ex->home_parked() && r.ex->home_seen(), "late stall: parked, seen");
  check(st.home_leg_stalls == 1 && r.bump_left == 0, "late stall: one stall on the final leg, then the finds ended", static_cast<double>(st.home_leg_stalls), 1);
  check(st.home_leg_scale > 1.3 && st.home_leg_scale < 1.7, "late stall: the leg keeps the scale the finds had learnt", st.home_leg_scale, 1.5);
  check(r.dist_to(r.mk_x, r.mk_y) <= 0.15, "late stall: on the marker", r.dist_to(r.mk_x, r.mk_y), 0.15);
  check(st.home_park_off_m < 0.15 && std::strstr(r.ex->reason(), "parked on the marker") != nullptr, "late stall: and said so (the park's check on the kept scale)",
        st.home_park_off_m, 0.15);
}

// The stall's tail (rover-bot#149, the twin's held runs of 2026-12-21, docs/2026-12-21-final-leg-stall.md): the wheels hold from 0.95 m on the final
// leg, long enough for the stall check to fire and short enough that the body is still held for a while after it. Measured from the stall's find, the
// rest of the stall (the pose going on, the range not closing) went into the next scale: a hold of 3.25 s learnt x0.77, the body ended 0.16 m past the
// marker, and the park's check, on that scale, said "parked on the marker" (0.13 m off); 4.75 s (two stalls): x0.77, 0.16 m past. Measured from where
// the range begins to close again, the leg keeps the pose's own scale (1 here) and ends on the marker, "NOT known to be on it".
void home_stall_tail_test() {
  for (const double hold_s : {3.25, 4.75}) {
    Run r;
    home_cfg(&r);
    r.glimpses = true;
    r.plant.x = 1.0;  // home_scale_run's start
    r.plant.y = 1.5;
    r.stall_at_m = 0.95;
    r.stall_s = hold_s;
    r.start();
    r.run(600);
    report("home, the wheels hold on the final leg past the stall check", r);
    const ExploreStats& st = r.ex->stats();
    std::printf("  hold %.2f s: stalls %llu, leg scale x%.2f, truth %.2f m from the marker (%+.2f m along x), pose off the leg's end on the marker %.2f m\n", hold_s,
                static_cast<unsigned long long>(st.home_leg_stalls), st.home_leg_scale, r.dist_to(r.mk_x, r.mk_y), r.plant.x - r.mk_x, st.home_park_off_m);
    check(r.stall_done && r.ex->ended() && r.ex->home_parked() && r.ex->home_seen(), "stall tail: held and let go on the final leg, parked, seen");
    check(st.home_leg_stalls >= 1, "stall tail: the stall counted", static_cast<double>(st.home_leg_stalls), 1);
    check(std::fabs(st.home_leg_scale - 1.0) < 0.1, "stall tail: the rest of the stall is no part of the scale", st.home_leg_scale, 1.0);
    check(r.plant.x - r.mk_x < 0.08 && r.dist_to(r.mk_x, r.mk_y) <= 0.1, "stall tail: not past the triangle", r.plant.x - r.mk_x, 0.08);
    check(std::strstr(r.ex->reason(), "parked on the marker") == nullptr && std::strstr(r.ex->reason(), "NOT known to be on it") != nullptr,
          "stall tail: the end does not say parked on the marker");
  }
}

// A short hold falls across two blocks of the stall check (rover-bot#149, docs/2026-12-24-fallback-and-gains-batches.md; the twin's B legs 12#1 and 14#2): the pose
// goes on 0.15 to 0.25 m while the wheels hold, the first block is filled out by closing travel before the hold, the second by closing travel after it, neither
// fails, the stall is not counted, and the scale is learnt over the held travel. home_stall_sliding looks at the stretch back from every find instead. Swept over
// where the hold begins and how long it lasts, with the switch off and on; the stand-in's pose travels about 0.085 m/s while held.
void home_hold_run(Run* r, double at_m, double hold_s, bool sliding) {
  home_cfg(r);
  r->glimpses = true;
  r->plant.x = 1.0;  // home_scale_run's start
  r->plant.y = 1.5;
  r->stall_at_m = at_m;
  r->stall_s = hold_s;
  r->cfg.home_stall_sliding = sliding;
  r->start();
  r->run(600);
}
void home_stall_sliding_test() {
  std::printf("home_stall_sliding: short holds (switch off | on): stalls counted, leg scale, truth past the marker (m), says parked on the marker\n");
  int off_missed = 0, held = 0;
  for (const double at_m : {0.95, 0.90, 0.85, 0.80, 0.75, 0.70}) {
    for (const double hold_s : {1.8, 2.2, 2.6}) {
      Run off, on;
      home_hold_run(&off, at_m, hold_s, false);
      home_hold_run(&on, at_m, hold_s, true);
      const ExploreStats& so = off.ex->stats();
      const ExploreStats& sn = on.ex->stats();
      const bool off_parked = std::strstr(off.ex->reason(), "parked on the marker") != nullptr;
      const bool on_parked = std::strstr(on.ex->reason(), "parked on the marker") != nullptr;
      std::printf("  at %.2f m, %.1f s: off stalls %llu x%.2f %+.2f m %s | on stalls %llu x%.2f %+.2f m %s\n", at_m, hold_s, static_cast<unsigned long long>(so.home_leg_stalls),
                  so.home_leg_scale, off.plant.x - off.mk_x, off_parked ? "PARKED-ON-MARKER" : "not-said", static_cast<unsigned long long>(sn.home_leg_stalls), sn.home_leg_scale,
                  on.plant.x - on.mk_x, on_parked ? "PARKED-ON-MARKER" : "not-said");
      ++held;
      if (so.home_leg_stalls == 0) ++off_missed;
      check(on.stall_done && on.ex->ended() && on.ex->home_parked() && on.ex->home_seen(), "sliding: held and let go, parked, seen", at_m, hold_s);
      check(sn.home_leg_stalls >= 1, "sliding: every short hold is counted", static_cast<double>(sn.home_leg_stalls), 1);
      // (a hold of 0.15 m of the pose or so is a pose gap under the park's check, home_park_off_m 0.15: it may say "parked on the marker", and then it is)
      check(!on_parked || on.dist_to(on.mk_x, on.mk_y) <= 0.15, "sliding: it says parked on the marker only on it", on.dist_to(on.mk_x, on.mk_y), 0.15);
      check(on.dist_to(on.mk_x, on.mk_y) <= 0.15, "sliding: parked within 0.15 m of the marker", on.dist_to(on.mk_x, on.mk_y), 0.15);
    }
  }
  std::printf("  with the switch off %d of %d short holds were not counted\n", off_missed, held);
  // the free runs of the other tests count no stall with it on
  for (const double scale : {1.5, 1.0}) {
    Run r;
    r.cfg.home_stall_sliding = true;
    home_scale_run(&r, scale, scale != 1.5, true);
    report("home, servoed free run, home_stall_sliding on", r);
    check(r.ex->stats().home_leg_stalls == 0, "sliding: a free run counts no stall", static_cast<double>(r.ex->stats().home_leg_stalls), 0);
    check(std::strstr(r.ex->reason(), "parked on the marker") != nullptr && r.dist_to(r.mk_x, r.mk_y) <= 0.15, "sliding: a free run parks on the marker",
          r.dist_to(r.mk_x, r.mk_y), 0.15);
  }
  for (const double near_m : {0.0, 1.0}) {  // home_glimpse_test's and home_glimpse_approach_test's runs
    Run r;
    home_cfg(&r);
    r.mk_x = 1.5;
    r.mk_y = 2.6;
    r.cfg.home_y = 1.3;
    if (near_m > 0) r.cfg.home_glimpse_near_m = near_m;
    r.cfg.home_stall_sliding = true;
    r.glimpses = true;
    r.still_only = true;
    r.start();
    r.run(700);
    report("home, glimpses run, home_stall_sliding on", r);
    check(r.ex->stats().home_leg_stalls == 0, "sliding: a glimpses run counts no stall", static_cast<double>(r.ex->stats().home_leg_stalls), 0);
    check(r.ex->ended() && r.ex->home_parked() && std::strstr(r.ex->reason(), "parked on the marker") != nullptr && r.dist_to(r.mk_x, r.mk_y) <= 0.15,
          "sliding: a glimpses run parks on the marker", r.dist_to(r.mk_x, r.mk_y), 0.15);
  }
  // the long and the late stalls of the other tests, with it on
  {
    Run g;
    home_stall_run(&g, 0.3, 0.15);  // (the switch off, for the line below)
    Run s;
    home_cfg(&s);
    s.cfg.home_stall_sliding = true;
    s.glimpses = true;
    s.plant.x = 1.0;
    s.plant.y = 1.5;
    s.stall_at_m = 0.80;
    s.stall_s = 4.0;
    s.cfg.home_park_off_m = 0.15;
    s.start();
    s.run(600);
    report("home, the 4 s hold of home_stall_test, home_stall_sliding on", s);
    const ExploreStats& st = s.ex->stats();
    std::printf("  stalls %llu (off: %llu), leg scale x%.2f, truth %.2f m from the marker, %s\n", static_cast<unsigned long long>(st.home_leg_stalls),
                static_cast<unsigned long long>(g.ex->stats().home_leg_stalls), st.home_leg_scale, s.dist_to(s.mk_x, s.mk_y), s.ex->reason());
    check(s.stall_done && s.ex->ended() && s.ex->home_parked(), "sliding: the 4 s hold, parked");
    // (the leg's scale is printed, not checked: the check fires a third time at the end of the hold, where the finds end before the scale is measured again)
    check(st.home_leg_stalls >= 1, "sliding: the 4 s hold counted", static_cast<double>(st.home_leg_stalls), 1);
    check(s.dist_to(s.mk_x, s.mk_y) <= 0.15 && std::strstr(s.ex->reason(), "parked on the marker") == nullptr, "sliding: the 4 s hold, on the marker and not said parked on it",
          s.dist_to(s.mk_x, s.mk_y), 0.15);
  }
  {
    Run r;  // home_late_stall_test's run
    home_cfg(&r);
    r.cfg.home_stall_sliding = true;
    r.odo_scale = 1.5;
    r.glimpses = true;
    r.plant.x = 1.0;
    r.plant.y = 1.5;
    r.cfg.home_scale_min_m = 0;
    r.bump_at_m = 0.9;
    r.bump_m = 0.3;
    r.start();
    r.run(600);
    report("home, the late false stall of home_late_stall_test, home_stall_sliding on", r);
    const ExploreStats& st = r.ex->stats();
    std::printf("  stalls %llu, leg scale x%.2f, pose off %.2f m, truth %.2f m from the marker, %s\n", static_cast<unsigned long long>(st.home_leg_stalls), st.home_leg_scale,
                st.home_park_off_m, r.dist_to(r.mk_x, r.mk_y), r.ex->reason());
    check(r.ex->ended() && r.ex->home_parked() && st.home_leg_stalls >= 1, "sliding: the late false stall is counted, parked", static_cast<double>(st.home_leg_stalls), 1);
    check(st.home_leg_scale > 1.3 && st.home_leg_scale < 1.7, "sliding: the late false stall leaves the learnt scale", st.home_leg_scale, 1.5);
    check(r.dist_to(r.mk_x, r.mk_y) <= 0.15, "sliding: the late false stall, on the marker", r.dist_to(r.mk_x, r.mk_y), 0.15);
  }
}

// The rover stands 0.45 m from the marker (inside the camera's blind strip: nothing is seen from here) and every frame within 1.3 m of the tape says "no floor": the
// legs to the staging pose are not "blocked ahead" (home_nofloor_near_m); with the exemption off they are, and it ends 0.4 m from home.
void home_near_nofloor_run(Run* r, double near_m) {
  home_cfg(r);
  r->tape_nofloor = true;
  r->plant.x = 1.75;
  r->plant.y = 1.5;
  r->cfg.home_nofloor_near_m = near_m;
  r->start();
  r->run(600);
}
void home_near_nofloor_test() {
  Run on;
  home_near_nofloor_run(&on, 1.3);
  report("home, from 0.45 m, the tape fills the picture, exemption on", on);
  check(on.ex->ended() && on.ex->home_parked() && on.ex->home_seen(), "near: parked, seen");
  check(on.dist_to(on.mk_x, on.mk_y) <= 0.15, "near: on the marker", on.dist_to(on.mk_x, on.mk_y), 0.15);
  Run off;
  home_near_nofloor_run(&off, 0.0);
  report("home, from 0.45 m, the tape fills the picture, exemption off", off);
  check(!(off.ex->home_parked() && off.dist_to(off.mk_x, off.mk_y) <= 0.15), "near: without it the legs are stopped", off.dist_to(off.mk_x, off.mk_y), 0.15);
}

void home_staging_test() {
  Run r;
  home_cfg(&r);
  r.mk_x = r.cfg.home_x = 1.0;  // the staging pose dead ahead (x = 0.15) is inside the wall's clearance
  r.mk_y = r.cfg.home_y = 1.5;
  r.cfg.home_near_m = 0.1;      // (no look all round from the start place: this is the staging pose's test)
  r.cfg.home_nofloor_near_m = 0;  // (and the tape's exemptions near the marker are not its subject: its stops are what sends it to another bearing)
  r.start();
  r.run(600);
  report("home, staging pose out of reach", r);
  check(r.ex->ended() && r.ex->home_parked() && r.ex->home_seen(), "staging: parked, seen");
  check(r.ex->stats().home_stage_bearing_deg != 0, "staging: a reachable pose on the ring (not the one inside the wall's clearance)", r.ex->stats().home_stage_bearing_deg, 0);
  check(r.dist_to(1.0, 1.5) <= 0.15, "staging: on the marker", r.dist_to(1.0, 1.5), 0.15);
  check(!r.plant.touched, "staging: no contact");
}

// The real map of 2026-12-10 16:04 (map-20261210-222933, the rover's own grid: pi/slam/testdata/export_map_cells.py): the rover at (1.2, 2.2), the marker at the
// map's origin 2.5 m away, and the owner's word that the floor behind the marker is not there. The first staging pose chosen must be a reachable one on the
// rover's side of the marker (the one that reads as going home), and the legs must lead toward it, not away (the first real run went 100 to 120 degrees round
// and moved from (1.21, 2.20) to (1.45, 2.11), farther from home).
void home_real_map_test() {
  std::FILE* f = std::fopen("pi/slam/testdata/map-20261210-222933.cells", "r");
  if (f == nullptr) f = std::fopen("testdata/map-20261210-222933.cells", "r");
  if (f == nullptr) {
    std::printf("  home, the real map: SKIPPED (pi/slam/testdata/map-20261210-222933.cells not found from here)\n");
    return;
  }
  Run r;
  home_cfg(&r);
  r.reveal_all = false;
  r.cfg.box_x0 = -10;
  r.cfg.box_y0 = -10;
  r.cfg.box_x1 = 10;
  r.cfg.box_y1 = 10;
  r.cfg.home_x = r.mk_x = 0;
  r.cfg.home_y = r.mk_y = 0;
  r.cfg.home_near_m = 0.1;  // (the staging choice is the test: no look all round first)
  r.plant.room_x0 = r.plant.room_y0 = -10;
  r.plant.room_x1 = r.plant.room_y1 = 10;
  r.plant.x = 1.2;
  r.plant.y = 2.2;
  r.plant.th = -0.34;
  char line[128];
  int n = 0;
  if (std::fgets(line, sizeof line, f) == nullptr) return;
  int cx = 0, cy = 0, v = 0;
  while (std::fgets(line, sizeof line, f) != nullptr) {
    if (std::sscanf(line, "%d %d %d", &cx, &cy, &v) == 3) {
      r.world.grid.add(cx, cy, v);
      ++n;
    }
  }
  std::fclose(f);
  r.start();
  r.run(40);
  std::printf("  home, the real map: %d cells; from (1.20, 2.20): now at (%.2f, %.2f), staging bearing %d deg, %.0f plans\n", n, r.plant.x, r.plant.y,
              static_cast<int>(r.ex->stats().home_stage_bearing_deg), static_cast<double>(r.ex->stats().goto_plans));
  if (std::getenv("HOME_TEST_LOG") != nullptr)
    for (const auto& l : r.sink.log_lines) std::printf("      | %s\n", l.c_str());
  check(r.sink.logged("staging pose") || r.ex->stats().goto_plans > 0, "real map: a staging pose was planned", 0, 0);
  check(std::hypot(r.plant.x, r.plant.y) < std::hypot(1.2, 2.2) - 0.15, "real map: the rover is nearer the marker after 40 s", std::hypot(r.plant.x, r.plant.y), std::hypot(1.2, 2.2));
}

void home_no_way_test() {
  Run r;
  home_cfg(&r);
  r.reveal_all = false;
  r.mk_x = r.cfg.home_x = 2.7;  // the whole ring round it is in the unknown
  r.start();
  r.run(300);
  report("home, no known way", r);
  check(r.ex->ended() && !r.ex->home_parked(), "no way home: ended, not parked");
  check(std::strstr(r.ex->reason(), "no known way home") != nullptr, "no way home: says so");
  check(r.dist_to(0.5, 1.5) < 0.4, "no way home: it did not explore", r.dist_to(0.5, 1.5), 0.4);
}

void home_foot_test() {
  Run r;
  home_cfg(&r);
  r.mk_x = 1.9;  // as in home_off_test: the marker is found from the staging pose after a pivot, 1.2 m away, and the final leg is 1.2 m
  r.mk_y = 2.3;
  r.cfg.home_y = 1.2;
  r.cfg.home_final_max_m = 2.0;  // the final leg is 1.2 m from where the marker is found: no first stop at the staging pose, as the pole below expects
  // a pole across the final leg 0.45 m short of the marker: in the camera's view from the start of the leg, and not the tape (0.25 m from it)
  r.plant.poles.push_back(Seg{1.521, 1.989, 1.879, 1.811});
  r.start();
  r.run(600);
  report("home, a foot on the final leg", r);
  check(r.ex->ended() && !r.ex->home_parked(), "foot: it did not get onto the marker");
  check(std::strstr(r.ex->reason(), "no way onto the home marker") != nullptr, "foot: and says so");
  check(!r.plant.touched, "foot: no contact");
  check(r.plant.min_pole_gap >= 0.08, "foot: it stopped short of the pole (8 cm or more from the body)", r.plant.min_pole_gap, 0.08);
  check(r.ex->stats().home_final_legs == 1, "foot: one final leg, and no second try at what stopped it", static_cast<double>(r.ex->stats().home_final_legs), 1);
  check(r.ex->stats().range_stops_camera >= 1, "foot: a camera stop");
}

// The triangle's tape as feet the camera sees (its three sides, 0.30 m, the point to the south = toward +x here... the point is along the heading):
void add_triangle(Plant* p, double cx, double cy) {
  const double r = 0.1732, a = 0.15;
  const double ax = cx + r, ay = cy;           // the point (along +x)
  const double bx = cx - r / 2, by = cy + a;    // the base's ends
  const double dx = cx - r / 2, dy = cy - a;
  p->tapes.push_back(Seg{ax, ay, bx, by});
  p->tapes.push_back(Seg{ax, ay, dx, dy});
  p->tapes.push_back(Seg{bx, by, dx, dy});
}

void home_tape_test() {
  for (int exempt = 1; exempt >= 0; --exempt) {
    Run r;
    home_cfg(&r);
    add_triangle(&r.plant, r.mk_x, r.mk_y);
    if (!exempt) r.cfg.home_foot_exempt_m = 0;
    r.start();
    r.run(600);
    char name[64];
    std::snprintf(name, sizeof name, "home, the tape (exemption %s)", exempt ? "on" : "off");
    report(name, r);
    if (exempt) {
      check(r.ex->home_parked() && r.dist_to(r.mk_x, r.mk_y) <= 0.15, "tape: parked on the marker", r.dist_to(r.mk_x, r.mk_y), 0.15);
      check(r.ex->stats().home_feet_exempt > 0, "tape: its foot was seen and not taken for an obstacle", static_cast<double>(r.ex->stats().home_feet_exempt), 1);
      check(r.ex->stats().range_stops_camera == 0, "tape: nothing stopped the final leg", static_cast<double>(r.ex->stats().range_stops_camera), 0);
    } else {
      check(!r.ex->home_parked() || r.dist_to(r.mk_x, r.mk_y) > 0.15, "tape, no exemption: the rover does not reach the centre (the tape is a foot)");
      check(r.ex->stats().range_stops_camera >= 1, "tape, no exemption: the camera stops the final leg", static_cast<double>(r.ex->stats().range_stops_camera), 1);
    }
  }
}

// After a stall the scale measured again over home_servo_min_m of the pose's travel, as the wheels let go, reads low, and the blind part driven by it ends past
// the marker (rover-bot#149, docs/2026-12-25-held-legs-batch.md). The stand-in's body restarts at once and reads no low scale, so here the body makes 0.65 of
// the pose's speed for drag_s after the hold lets go (Run::drag_s, two lengths). home_stall_relearn_m 0.25 asks for more travel: off against on.
// What it does not cure here: the held scale may itself have been learnt low, from finds made as the hold began and before the stall was counted. Then a leg
// ends past with the setting on too (1.6 s: two holds, the same as off), and in one hold (1.2 s, 0.90 m, 2.2 s) on is worse than off: off's short measure
// after the first stall replaced that low held scale before the second stall, and on keeps it.
void home_relearn_run(Run* r, double at_m, double hold_s, double relearn_m, double drag_s) {
  home_cfg(r);
  r->glimpses = true;
  r->plant.x = 1.0;  // home_scale_run's start
  r->plant.y = 1.5;
  r->stall_at_m = at_m;
  r->stall_s = hold_s;
  r->drag_s = drag_s;
  r->drag_share = 0.65;
  r->cfg.home_stall_relearn_m = relearn_m;
  r->start();
  r->run(600);
}
void home_stall_relearn_test() {
  check(ExploreConfig{}.home_stall_relearn_m == 0, "relearn: off by default", ExploreConfig{}.home_stall_relearn_m, 0);
  std::printf("home_stall_relearn_m: holds, the body slow for a while after (off | 0.25): stalls counted, leg scale, truth past the marker (m)\n");
  for (const double drag_s : {1.2, 1.6}) {
    int off_past = 0, on_past = 0;
    for (const double at_m : {0.95, 0.90, 0.85, 0.80, 0.75, 0.70}) {  // home_stall_sliding_test's holds
      for (const double hold_s : {1.8, 2.2, 2.6}) {
        Run off, on;
        home_relearn_run(&off, at_m, hold_s, 0, drag_s);
        home_relearn_run(&on, at_m, hold_s, 0.25, drag_s);
        const ExploreStats& so = off.ex->stats();
        const ExploreStats& sn = on.ex->stats();
        const double eo = off.dist_to(off.mk_x, off.mk_y), en = on.dist_to(on.mk_x, on.mk_y);
        const bool worse = en > eo + 0.03;
        std::printf("  slow %.1f s, at %.2f m, %.1f s: off stalls %llu x%.2f %+.2f m | on stalls %llu x%.2f %+.2f m%s%s\n", drag_s, at_m, hold_s,
                    static_cast<unsigned long long>(so.home_leg_stalls), so.home_leg_scale, off.plant.x - off.mk_x, static_cast<unsigned long long>(sn.home_leg_stalls),
                    sn.home_leg_scale, on.plant.x - on.mk_x, en > 0.15 ? "  <- on over 0.15 m" : "", worse ? "  <- on worse" : "");
        check(off.stall_done && off.ex->ended() && off.ex->home_parked() && on.stall_done && on.ex->ended() && on.ex->home_parked(), "relearn: held, let go, parked", at_m, hold_s);
        const bool known_worse = drag_s < 1.4 && std::fabs(at_m - 0.90) < 1e-9 && std::fabs(hold_s - 2.2) < 1e-9;  // (above)
        check(worse == known_worse, "relearn: on is no worse than off, but for the one hold named above", en, eo);
        check(en <= 0.15 || !worse || known_worse, "relearn: on, over 0.15 m only where off is too, but for that hold", en, eo);
        check(en <= 0.18, "relearn: on, never far past", en, 0.18);
        off_past += eo > 0.15 ? 1 : 0;
        on_past += en > 0.15 ? 1 : 0;
      }
    }
    std::printf("  slow %.1f s: over 0.15 m from the marker: off %d, on %d of 18\n", drag_s, off_past, on_past);
    check(off_past >= 3 && on_past < off_past && on_past <= 2, "relearn: fewer legs end far from the marker", on_past, off_past);
  }
  // a free leg counts no stall: the same run, to the tick and the log line
  for (const double scale : {1.0, 1.5}) {
    for (const bool learn : {false, true}) {
      Run off, on;
      on.cfg.home_stall_relearn_m = 0.25;
      home_scale_run(&off, scale, learn, true);
      home_scale_run(&on, scale, learn, true);
      check(off.ex->home_parked() && on.ex->stats().home_leg_stalls == 0 && off.now == on.now && off.plant.x == on.plant.x && off.plant.y == on.plant.y &&
                off.plant.th == on.plant.th && std::strcmp(off.ex->reason(), on.ex->reason()) == 0 && off.sink.log_lines == on.sink.log_lines,
            "relearn: a free go-home is the same run", on.plant.x, off.plant.x);
    }
  }
  // a stall early on a x1.5 leg, with over 0.25 m of the pose's travel still in view: the true scale is learnt all the same
  {
    Run r;
    r.odo_scale = 1.5;
    r.cfg.home_scale_min_m = 0;  // (the run's scale stays 1: the leg's is the finds')
    r.cfg.home_stall_relearn_m = 0.25;
    r.glimpses = true;
    home_cfg(&r);
    r.plant.x = 1.0;
    r.plant.y = 1.5;
    r.stall_at_m = 1.18;
    r.stall_s = 2.4;
    r.start();
    r.run(600);
    report("home, x1.5 pose, a hold early on the final leg, the longer stretch after it", r);
    const ExploreStats& st = r.ex->stats();
    std::printf("  stalls %llu, leg scale x%.2f, truth %.2f m from the marker\n", static_cast<unsigned long long>(st.home_leg_stalls), st.home_leg_scale, r.dist_to(r.mk_x, r.mk_y));
    check(r.stall_done && r.ex->home_parked() && st.home_leg_stalls >= 1, "relearn: the early stall is counted", static_cast<double>(st.home_leg_stalls), 1);
    check(st.home_leg_scale > 1.3 && st.home_leg_scale < 1.7, "relearn: the true scale is still learnt after it", st.home_leg_scale, 1.5);
    check(r.dist_to(r.mk_x, r.mk_y) <= 0.15, "relearn: and on the marker", r.dist_to(r.mk_x, r.mk_y), 0.15);
    // the same leg asking for a stretch it cannot give: nothing is learnt after the stall, the held scale stays
    Run far;
    far.odo_scale = 1.5;
    home_cfg(&far);
    far.cfg.home_scale_min_m = 0;
    far.cfg.home_stall_relearn_m = 10.0;
    far.glimpses = true;
    far.plant.x = 1.0;
    far.plant.y = 1.5;
    far.stall_at_m = 1.18;
    far.stall_s = 2.4;
    far.start();
    far.run(600);
    check(far.ex->stats().home_leg_stalls >= 1 && far.ex->stats().home_leg_scale < 1.1, "relearn: a stretch the leg cannot give: the held scale stays",
          far.ex->stats().home_leg_scale, 1.0);
  }
  // a stall on the first final leg does not count for the second (here a home fix in a second hold, the pose standing, begins the leg again): with a stretch no leg can give (10 m), the second leg, free of
  // stalls, still learns its scale
  {
    Run r;
    r.odo_scale = 1.5;
    home_cfg(&r);
    r.cfg.home_scale_min_m = 0;
    r.cfg.home_stall_relearn_m = 10.0;
    r.glimpses = true;
    r.plant.x = 1.0;
    r.plant.y = 1.5;
    r.stall_at_m = 1.18;
    r.stall_s = 2.4;
    r.start();
    for (int i = 0; i < 120000 && !r.ex->ended() && !r.stall_done; ++i) r.tick();
    const std::uint64_t first = r.ex->stats().home_leg_stalls;
    r.stall_done = false;  // a second hold, the pose standing: a home fix, and a second final leg
    r.stall_t = 0;
    r.stall_pose_still = true;
    r.stall_at_m = 0.95;
    r.stall_s = 1.5;
    for (int i = 0; i < 120000 && !r.ex->ended() && r.ex->stats().home_final_legs < 2; ++i) r.tick();
    const std::uint64_t before_second = r.ex->stats().home_leg_stalls;
    r.run(600);
    report("home, a stall on the first final leg, then a second final leg", r);
    const ExploreStats& st = r.ex->stats();
    std::printf("  stalls %llu on the first leg, %llu on the second, second leg's scale x%.2f\n", static_cast<unsigned long long>(before_second),
                static_cast<unsigned long long>(st.home_leg_stalls - before_second), st.home_leg_scale);
    check(first >= 1 && st.home_final_legs == 2 && st.home_leg_stalls == before_second, "relearn: stalls on the first leg only", static_cast<double>(st.home_final_legs), 2);
    check(st.home_leg_scale > 1.3 && st.home_leg_scale < 1.7, "relearn: the second leg learns as ever", st.home_leg_scale, 1.5);
  }
}

// home_stall_restore_m (rover-bot#149, docs/2026-12-26-stall-scale-restore.md): with home_stall_relearn_m alone a scale learnt low as the hold begins is held
// and never corrected (the named hold of home_stall_relearn_test). On a stall the scale goes back to the one from before the stretch that failed, one stall
// window further back (never below the held one), then the longer stretch is asked for. The same holds as home_stall_sliding_test and
// home_stall_relearn_test, off | relearn 0.25 | restore 0.25, against the bars H3 and H4 of that record, on the stand-in with its finds agreeing
// (Run::finds_agree): with the finds pointing at the true marker while the leg's start distance comes from the sighting's place 0.02 m beyond it, the first
// scale read x1.10 to 1.15 with a true 1.00, and going back to it ended the legs 0.06 to 0.10 m short (the twin's first scale reads low, not high). The
// bars are printed (H3) and counted (H4); the checks hold what must not break: counted, parked, the claim only on the marker, never far past where off is
// not, the free run unchanged, a true scale kept through a late false stall.
void home_restore_one(Run* r, double at_m, double hold_s, double drag_s, double relearn_m, double restore_m) {
  home_cfg(r);
  r->finds_agree = true;
  r->glimpses = true;
  r->plant.x = 1.0;  // home_scale_run's start
  r->plant.y = 1.5;
  r->stall_at_m = at_m;
  r->stall_s = hold_s;
  r->drag_s = drag_s;
  r->drag_share = 0.65;
  r->cfg.home_stall_relearn_m = relearn_m;
  r->cfg.home_stall_restore_m = restore_m;
  r->start();
  r->run(600);
}
void home_stall_restore_test() {
  check(ExploreConfig{}.home_stall_restore_m == 0, "restore: off by default", ExploreConfig{}.home_stall_restore_m, 0);
  std::printf("home_stall_restore_m: holds (off | relearn 0.25 | restore 0.25): stalls counted, leg scale, truth past the marker (m), says parked on the marker\n");
  // home_stall_sliding_test's 18 short holds (the body restarts at once): H3
  {
    double sum_off = 0, sum_on = 0, worst_off = 0, worst_on = 0;
    int claims_on = 0, claims_off = 0;
    for (const double at_m : {0.95, 0.90, 0.85, 0.80, 0.75, 0.70}) {
      for (const double hold_s : {1.8, 2.2, 2.6}) {
        Run off, rel, on;
        home_restore_one(&off, at_m, hold_s, 0, 0, 0);
        home_restore_one(&rel, at_m, hold_s, 0, 0.25, 0);
        home_restore_one(&on, at_m, hold_s, 0, 0, 0.25);
        const double eo = off.dist_to(off.mk_x, off.mk_y), en = on.dist_to(on.mk_x, on.mk_y);
        const bool po = std::strstr(off.ex->reason(), "parked on the marker") != nullptr, pn = std::strstr(on.ex->reason(), "parked on the marker") != nullptr;
        std::printf("  at %.2f m, %.1f s: off x%.2f %+.3f %s | relearn x%.2f %+.3f | restore stalls %llu x%.2f %+.3f %s (run's scale x%.2f)\n", at_m, hold_s, off.ex->stats().home_leg_scale,
                    off.plant.x - off.mk_x, po ? "PARKED-ON-MARKER" : "not-said", rel.ex->stats().home_leg_scale, rel.plant.x - rel.mk_x,
                    static_cast<unsigned long long>(on.ex->stats().home_leg_stalls), on.ex->stats().home_leg_scale, on.plant.x - on.mk_x, pn ? "PARKED-ON-MARKER" : "not-said", on.ex->stats().home_scale);
        check(on.stall_done && on.ex->ended() && on.ex->home_parked() && on.ex->stats().home_leg_stalls >= 1, "restore: short hold counted, parked", at_m, hold_s);
        check(!pn || en <= 0.15, "restore: says parked on the marker only on it", en, 0.15);
        check(en <= 0.15, "restore: short hold parked within 0.15 m", en, 0.15);
        sum_off += eo;
        sum_on += en;
        worst_off = std::max(worst_off, eo);
        worst_on = std::max(worst_on, en);
        claims_off += po ? 1 : 0;
        claims_on += pn ? 1 : 0;
      }
    }
    std::printf("  short holds: mean off %.3f m, restore %.3f m; worst off %.3f, restore %.3f; says parked on the marker off %d, restore %d of 18\n", sum_off / 18,
                sum_on / 18, worst_off, worst_on, claims_off, claims_on);
    std::printf("  H3 (mean no more than 0.01 m above off): %s\n", sum_on <= sum_off + 18 * 0.01 ? "pass" : "FAILS");
    check(worst_on <= worst_off + 0.01, "restore: the worst short hold no farther off than with it off", worst_on, worst_off);
  }
  // home_stall_test's 4 s hold, the sliding check (home_stall_sliding_test's run): H3
  {
    Run off, on;
    for (Run* r : {&off, &on}) {
      home_cfg(r);
      r->finds_agree = true;
      r->glimpses = true;
      r->plant.x = 1.0;
      r->plant.y = 1.5;
      r->stall_at_m = 0.80;
      r->stall_s = 4.0;
      r->cfg.home_park_off_m = 0.15;
      r->cfg.home_stall_restore_m = r == &on ? 0.25 : 0;
      r->start();
      r->run(600);
    }
    const double eo = off.dist_to(off.mk_x, off.mk_y), en = on.dist_to(on.mk_x, on.mk_y);
    std::printf("  the 4 s hold: off x%.2f %.3f m | restore x%.2f %.3f m, %s\n", off.ex->stats().home_leg_scale, eo, on.ex->stats().home_leg_scale, en, on.ex->reason());
    check(on.stall_done && on.ex->home_parked() && en <= eo + 0.03, "restore: the 4 s hold no more than 0.03 m worse", en, eo);
    check(std::strstr(on.ex->reason(), "parked on the marker") == nullptr || en <= 0.15, "restore: the 4 s hold claims the marker only on it", en, 0.15);
  }
  // home_stall_relearn_test's 36 holds with a slow restart: H4
  for (const double drag_s : {1.2, 1.6}) {
    int off_past = 0, rel_past = 0, on_past = 0, on_worse = 0, rel_worse = 0;
    for (const double at_m : {0.95, 0.90, 0.85, 0.80, 0.75, 0.70}) {
      for (const double hold_s : {1.8, 2.2, 2.6}) {
        Run off, rel, on;
        home_restore_one(&off, at_m, hold_s, drag_s, 0, 0);
        home_restore_one(&rel, at_m, hold_s, drag_s, 0.25, 0);
        home_restore_one(&on, at_m, hold_s, drag_s, 0, 0.25);
        const double eo = off.dist_to(off.mk_x, off.mk_y), er = rel.dist_to(rel.mk_x, rel.mk_y), en = on.dist_to(on.mk_x, on.mk_y);
        std::printf("  slow %.1f s, at %.2f m, %.1f s: off x%.2f %+.3f | relearn x%.2f %+.3f | restore x%.2f %+.3f%s%s\n", drag_s, at_m, hold_s, off.ex->stats().home_leg_scale,
                    off.plant.x - off.mk_x, rel.ex->stats().home_leg_scale, rel.plant.x - rel.mk_x, on.ex->stats().home_leg_scale, on.plant.x - on.mk_x,
                    en > 0.15 ? "  <- restore over 0.15 m" : "", en > eo + 0.03 ? "  <- restore worse than off" : "");
        check(on.stall_done && on.ex->ended() && on.ex->home_parked(), "restore: slow restart, held, let go, parked", at_m, hold_s);
        check(en <= 0.15 || en <= eo + 0.005, "restore: slow restart over 0.15 m only where off is too", en, eo);
        on_worse += en > eo + 0.03 ? 1 : 0;
        rel_worse += er > eo + 0.03 ? 1 : 0;
        check(en <= 0.18 || en <= eo + 0.005, "restore: slow restart, never far past where off is not", en, eo);
        off_past += eo > 0.15 ? 1 : 0;
        rel_past += er > 0.15 ? 1 : 0;
        on_past += en > 0.15 ? 1 : 0;
      }
    }
    std::printf("  slow %.1f s: over 0.15 m from the marker: off %d, relearn %d, restore %d of 18; over 0.03 m worse than off: relearn %d, restore %d (H4)\n", drag_s,
                off_past, rel_past, on_past, rel_worse, on_worse);
    check(on_past <= rel_past && on_past < off_past, "restore: no more legs far off than relearn 0.25, fewer than off", on_past, rel_past);
  }
  // a free leg counts no stall: the same run, to the tick and the log line
  for (const double scale : {1.0, 1.5}) {
    for (const bool learn : {false, true}) {
      Run off, on;
      off.cfg.home_stall_restore_m = 0;
      on.cfg.home_stall_restore_m = 0.25;
      off.finds_agree = on.finds_agree = true;
      home_scale_run(&off, scale, learn, true);
      home_scale_run(&on, scale, learn, true);
      check(off.ex->home_parked() && on.ex->stats().home_leg_stalls == 0 && off.now == on.now && off.plant.x == on.plant.x && off.plant.y == on.plant.y &&
                off.plant.th == on.plant.th && std::strcmp(off.ex->reason(), on.ex->reason()) == 0 && off.sink.log_lines == on.sink.log_lines,
            "restore: a free go-home is the same run", on.plant.x, off.plant.x);
    }
  }
  // a stall early on a x1.5 leg, with over 0.25 m of the pose's travel still in view: the true scale is learnt all the same
  {
    Run r;
    r.odo_scale = 1.5;
    home_cfg(&r);
    r.cfg.home_scale_min_m = 0;
    r.cfg.home_stall_restore_m = 0.25;
    r.finds_agree = true;
    r.glimpses = true;
    r.plant.x = 1.0;
    r.plant.y = 1.5;
    r.stall_at_m = 1.18;
    r.stall_s = 2.4;
    r.start();
    r.run(600);
    report("home, x1.5 pose, a hold early on the final leg, restore 0.25", r);
    const ExploreStats& st = r.ex->stats();
    std::printf("  stalls %llu, leg scale x%.2f, truth %.2f m from the marker\n", static_cast<unsigned long long>(st.home_leg_stalls), st.home_leg_scale, r.dist_to(r.mk_x, r.mk_y));
    check(r.stall_done && r.ex->home_parked() && st.home_leg_stalls >= 1, "restore: the early stall is counted", static_cast<double>(st.home_leg_stalls), 1);
    check(st.home_leg_scale > 1.3 && st.home_leg_scale < 1.7, "restore: the true scale is still learnt after it", st.home_leg_scale, 1.5);
    check(r.dist_to(r.mk_x, r.mk_y) <= 0.15, "restore: and on the marker", r.dist_to(r.mk_x, r.mk_y), 0.15);
  }
  // home_late_stall_test's run (x1.5 pose, the scale learnt from the finds, then a false stall late on the leg): going back to the leg's first scale (x1.00)
  // would end it 0.38 m off; never below the held scale keeps x1.5
  {
    Run r;
    home_cfg(&r);
    r.cfg.home_stall_restore_m = 0.25;
    r.finds_agree = true;
    r.odo_scale = 1.5;
    r.glimpses = true;
    r.plant.x = 1.0;
    r.plant.y = 1.5;
    r.cfg.home_scale_min_m = 0;
    r.bump_at_m = 0.9;
    r.bump_m = 0.3;
    r.start();
    r.run(600);
    report("home, the late false stall of home_late_stall_test, restore 0.25", r);
    const ExploreStats& st = r.ex->stats();
    check(st.home_leg_stalls >= 1 && st.home_leg_scale > 1.3, "restore: a late false stall keeps the true scale", st.home_leg_scale, 1.5);
    check(r.dist_to(r.mk_x, r.mk_y) <= 0.15, "restore: the late false stall, on the marker", r.dist_to(r.mk_x, r.mk_y), 0.15);
  }
}

// The tape after a hold (rover-bot#149, docs/2026-12-25-held-legs-no-range.md, the twin with slam_range_sensor = none): the wheels hold on the final leg while the
// pose goes on, so the pose carries the tape's foot away from where the leg began with the marker; past home_foot_exempt_m it was an obstacle, and the
// camera stopped the leg short, inside the blind strip: "the marker was not seen". home_foot_follow: the exemption is where the latest find put the triangle.
void home_foot_follow_run(Run* r, bool follow, double stall_at, double stall_s) {
  home_cfg(r);
  r->glimpses = true;
  r->plant.x = 1.0;
  r->plant.y = 1.5;
  add_triangle(&r->plant, r->mk_x, r->mk_y);
  r->still_only = true;  // (the finds of a driving rover are blurred: no new agreement, so the marker's place stays the leg's first)
  r->stall_at_m = stall_at;
  r->stall_s = stall_s;
  r->cfg.home_foot_follow = follow;
  r->start();
  r->run(600);
}
void home_foot_follow_test() {
  int stopped_off = 0;
  for (const double at : {0.86, 0.82, 0.78}) {  // (nearer than 0.77 m the tape is on the picture's bottom row here, and no foot is remembered)
    for (int follow = 0; follow <= 1; ++follow) {
      Run r;
      home_foot_follow_run(&r, follow != 0, at, 6.0);
      char name[96];
      std::snprintf(name, sizeof name, "home, the tape, held 6 s at %.2f m, the exemption %s", at, follow ? "follows the finds" : "as before");
      report(name, r);
      const ExploreStats& st = r.ex->stats();
      std::printf("  stalls %llu, camera stops %llu, truth %.2f m from the marker: %s\n", static_cast<unsigned long long>(st.home_leg_stalls),
                  static_cast<unsigned long long>(st.range_stops_camera), r.dist_to(r.mk_x, r.mk_y), r.ex->reason());
      check(r.stall_done && r.ex->ended(), "foot follow: held and let go, ended");
      if (!follow) {
        stopped_off += st.range_stops_camera >= 1 && r.dist_to(r.mk_x, r.mk_y) > 0.15 ? 1 : 0;
        check(!r.sink.logged("and at the latest find's"), "foot follow, off: nothing new in the log");
        continue;
      }
      check(st.range_stops_camera == 0, "foot follow: the tape did not stop the leg", static_cast<double>(st.range_stops_camera), 0);
      check(r.ex->home_parked() && st.home_not_seen == 0 && r.dist_to(r.mk_x, r.mk_y) <= 0.15, "foot follow: on the marker", r.dist_to(r.mk_x, r.mk_y), 0.15);
      check(std::strstr(r.ex->reason(), "NOT known to be on it") != nullptr, "foot follow: the end still says it is not known");
      check(r.sink.logged("and at the latest find's"), "foot follow: said so");
    }
  }
  check(stopped_off == 3, "foot follow, off: the tape stops every held leg short (the fault)", stopped_off, 3);
  {  // a free leg: the same end with it on
    Run off, on;
    home_foot_follow_run(&off, false, 0, 0);
    home_foot_follow_run(&on, true, 0, 0);
    check(off.now == on.now && off.plant.x == on.plant.x && off.plant.y == on.plant.y && std::strcmp(off.ex->reason(), on.ex->reason()) == 0,
          "foot follow: a free leg is the same leg", on.plant.x, off.plant.x);
  }
  {  // a real obstacle on the leg, 0.45 m short of the marker, after the same hold: still a stop
    Run r;
    r.plant.poles.push_back(Seg{1.75, 1.3, 1.75, 1.7});
    home_foot_follow_run(&r, true, 1.15, 3.0);
    report("home, a pole on the final leg, held, the exemption follows the finds", r);
    check(!r.plant.touched && r.ex->stats().range_stops_camera >= 1, "foot follow: a foot that is not the tape still stops the leg",
          static_cast<double>(r.ex->stats().range_stops_camera), 1);
  }
}

// A temporary hold on the final leg (rover-bot#149, the twin's pilot with the new head: a push stop on 8 of 12 final legs, 4 of them then ended without a second
// try driven): the pose stands, the push stop fires, and its mark, more than home_tri_m from the marker, refuses the second leg. home_push_again: the first
// such stop holds the mark back.
void home_push_run(Run* r, bool again, double stall_at, double stall_s) {
  home_cfg(r);
  r->cfg.tilt_mode = ExploreConfig::TiltMode::kStop;  // (the push stop acts, as the rover runs it)
  r->cfg.home_push_again = again;
  r->glimpses = true;
  r->plant.x = 1.0;  // home_scale_run's start
  r->plant.y = 1.5;
  r->stall_at_m = stall_at;
  r->stall_s = stall_s;
  r->stall_pose_still = true;
  r->start();
  r->run(600);
}
void home_push_report(const char* name, const Run& r) {
  report(name, r);
  const ExploreStats& st = r.ex->stats();
  std::printf("  push stops %llu, stucks %llu, hit legs %llu, contact marks %d, map abandons %llu, back-offs stronger %llu turned %llu, truth %.2f m from the marker\n",
              static_cast<unsigned long long>(st.stall_stops), static_cast<unsigned long long>(st.stucks), static_cast<unsigned long long>(st.hit_legs), r.sink.stuck_marks,
              static_cast<unsigned long long>(st.map_abandons), static_cast<unsigned long long>(st.contact_strong), static_cast<unsigned long long>(st.contact_turned),
              r.dist_to(r.mk_x, r.mk_y));
}
void home_push_again_test() {
  // 0.80 m: the mark, 0.14 m ahead of the body, is about 0.66 m from the marker. 1.5 s: the first back-off frees it; 3 s: it does not, the stronger one does.
  for (const double hold_s : {1.5, 3.0}) {
    Run off;
    home_push_run(&off, false, 0.80, hold_s);
    home_push_report("home, a temporary hold on the final leg", off);
    check(off.stall_done && off.ex->ended() && off.ex->stats().stall_stops == 1 && off.sink.stuck_marks == 1, "push again, off: one push stop, marked",
          off.sink.stuck_marks, 1);
    check(std::strstr(off.ex->reason(), "no way onto the home marker: the last leg to it could not be driven") != nullptr && off.ex->stats().map_abandons >= 1 &&
              off.dist_to(off.mk_x, off.mk_y) > 0.35,
          "push again, off: the mark refuses the second try (the fault)", off.dist_to(off.mk_x, off.mk_y), 0.35);
    check(off.sink.logged("marking the way ahead (push stop 1)") && !off.sink.logged("not marking it yet"), "push again, off: the log as before");
    Run on;
    home_push_run(&on, true, 0.80, hold_s);
    home_push_report("home, the same hold, the push tried again", on);
    check(on.stall_done && on.ex->ended() && on.ex->stats().stall_stops == 1, "push again: one push stop", static_cast<double>(on.ex->stats().stall_stops), 1);
    check(on.sink.stuck_marks == 0 && on.sink.logged("not marking it yet (final leg) (push stop 1)") && !on.sink.logged("after all"), "push again: no contact mark left",
          on.sink.stuck_marks, 0);
    check(on.ex->stats().home_final_legs == 2 && on.ex->stats().map_abandons == 0, "push again: the second try is driven",
          static_cast<double>(on.ex->stats().home_final_legs), 2);
    check(on.ex->home_parked() && on.dist_to(on.mk_x, on.mk_y) <= 0.15, "push again: parked on the marker", on.dist_to(on.mk_x, on.mk_y), 0.15);
    check((on.ex->stats().contact_strong >= 1) == (hold_s > 2.0), "push again: the hold needed the back-offs it was chosen for",
          static_cast<double>(on.ex->stats().contact_strong), hold_s > 2.0 ? 1 : 0);
  }
  {  // something the camera does not see across the way, 0.52 m short of the marker: the wheels never get through
    Run r;
    r.plant.hidden.push_back(Seg{1.68, 1.3, 1.68, 1.7});  // (the body stops 0.62 m from the marker; its short back-off leaves the marker in the finds' range)
    home_push_run(&r, true, 0, 0);
    home_push_report("home, something unseen on the final leg, the push tried again", r);
    check(r.ex->ended() && r.ex->stats().stall_stops == 2 && r.ex->stats().home_final_legs == 2, "push again, unseen thing: a second push stop and no third",
          static_cast<double>(r.ex->stats().stall_stops), 2);
    check(r.sink.stuck_marks == 1 && r.sink.logged("marking the way ahead (push stop 2)"), "push again, unseen thing: the second marks", r.sink.stuck_marks, 1);
    check(std::strstr(r.ex->reason(), "no way onto the home marker") != nullptr && std::strstr(r.ex->reason(), "parked on the marker") == nullptr,
          "push again, unseen thing: does not claim the marker");
    check(r.plant.x < 1.68 && !r.plant.touched, "push again, unseen thing: not passed", r.plant.x, 1.68);
  }
  {  // a hold that never lets go: not freed by any back-off, so the mark is made after all, as without the switch
    Run r;
    home_push_run(&r, true, 0.80, 1000.0);
    home_push_report("home, a hold that never lets go, the push tried again", r);
    check(r.ex->ended() && std::strstr(r.ex->reason(), "pinned") != nullptr, "push again, pinned: ends pinned");
    check(r.sink.stuck_marks == 1 && r.sink.logged("marking the way ahead after all"), "push again, pinned: marked after all", r.sink.stuck_marks, 1);
  }
  {  // LOST cuts the back-off short: it is not known to have freed the rover
    Run r;
    r.lost_in_backoff_s = 1.0;
    home_push_run(&r, true, 0.80, 3.0);
    home_push_report("home, LOST in the back-off, the push tried again", r);
    check(r.lost_t > 0 && r.sink.logged("LOST: stop and sweep"), "push again, LOST: the back-off was cut short");
    check(r.sink.stuck_marks == 1 && r.sink.logged("marking the way ahead after all"), "push again, LOST: marked after all", r.sink.stuck_marks, 1);
    check(r.ex->stats().map_abandons >= 1, "push again, LOST: and before the second try, which the map refuses", static_cast<double>(r.ex->stats().map_abandons), 1);
  }
  {  // a push stop on the way to the staging pose marks, switch or not
    Run r;
    r.stall_any_leg = true;
    r.plant.th = 0.55;
    home_cfg(&r);
    r.cfg.tilt_mode = ExploreConfig::TiltMode::kStop;
    r.cfg.home_push_again = true;
    r.plant.x = 0.4;
    r.plant.y = 0.4;
    r.stall_at_m = 1.7;
    r.stall_s = 3.0;
    r.stall_pose_still = true;
    r.start();
    for (int i = 0; i < 120000 && !r.ex->ended() && r.ex->stats().stall_stops == 0; ++i) r.tick();
    check(r.ex->stats().stall_stops == 1 && r.ex->stats().home_final_legs == 0, "push again: a push stop before the final leg", static_cast<double>(r.ex->stats().stall_stops), 1);
    check(r.sink.stuck_marks == 1 && r.sink.logged("marking the way ahead (push stop 1)") && !r.sink.logged("not marking it yet"), "push again: it marks",
          r.sink.stuck_marks, 1);
    r.run(600);
    home_push_report("home, a hold on the way to the staging pose, the push tried again", r);
  }
  {  // a free leg: the same end with it on
    Run off, on;
    home_push_run(&off, false, 0, 0);
    home_push_run(&on, true, 0, 0);
    check(off.ex->home_parked() && off.now == on.now && off.plant.x == on.plant.x && off.plant.y == on.plant.y && off.plant.th == on.plant.th &&
              std::strcmp(off.ex->reason(), on.ex->reason()) == 0 && off.sink.log_lines == on.sink.log_lines,
          "push again: a free go-home is the same run", on.plant.x, off.plant.x);
  }
}

// A home fix on the final leg before it is driven (rover-bot#149, the twin's push batch of 2026-12-25, far-B 03 and 10): the leg set up again was counted as a
// second try, and the run gave up with the marker in view. Here the frame change is told to the explorer with the pose unmoved, as each of the final legs `from`
// to `to` has moved the body move_m from where it was set up (0: as it is set up, in the turn).
void run_with_fixes(Run* r, std::uint64_t from, std::uint64_t to, double move_m) {
  std::uint64_t legs = 0;
  bool due = false;
  double sx = 0, sy = 0;
  for (int i = 0; i < 180000 && !r->ex->ended(); ++i) {
    r->tick();
    if (r->ex->stats().home_final_legs > legs) {
      legs = r->ex->stats().home_final_legs;
      due = legs >= from && legs <= to;
      sx = r->plant.x;
      sy = r->plant.y;
    }
    if (due && r->dist_to(sx, sy) >= move_m) {
      due = false;
      r->ex->on_frame_change(r->now);
    }
  }
}
// home_push_run's hold (one try really used: a push stop), then the frame changes as the second leg is set up.
void given_back_hold_setup(Run* r, double stall_at) {
  home_cfg(r);
  r->cfg.tilt_mode = ExploreConfig::TiltMode::kStop;
  r->cfg.home_push_again = true;
  r->glimpses = true;
  r->plant.x = 1.0;
  r->plant.y = 1.5;
  r->stall_at_m = stall_at;
  r->stall_s = 1.5;
  r->stall_pose_still = true;
}
void home_given_back_test() {
  const char* const gave_up = "no way onto the home marker: the last leg to it could not be driven";
  for (const int back_max : {0, 3}) {  // (0: as before, nothing is given back)
    Run r;
    given_back_hold_setup(&r, 0.80);
    r.cfg.home_final_back_max = back_max;
    r.start();
    run_with_fixes(&r, 2, 2, 0);
    home_push_report(back_max == 0 ? "home, a push stop, then a fix before the second leg, nothing given back" : "home, a push stop, then a fix before the second leg", r);
    const ExploreStats& st = r.ex->stats();
    check(st.stall_stops == 1 && r.ex->ended(), "given back: one try used by a push stop", static_cast<double>(st.stall_stops), 1);
    if (back_max == 0) {
      check(st.home_final_legs == 2 && st.home_final_given_back == 0 && std::strstr(r.ex->reason(), gave_up) != nullptr && r.dist_to(r.mk_x, r.mk_y) > 0.35,
            "given back, off: the fix uses up the second try (the fault)", r.dist_to(r.mk_x, r.mk_y), 0.35);
    } else {
      check(st.home_final_legs == 3 && st.home_final_given_back == 1 && r.sink.logged("its try is given back (1 of 3)"), "given back: a third leg, one try given back",
            static_cast<double>(st.home_final_legs), 3);
      check(r.ex->home_parked() && r.dist_to(r.mk_x, r.mk_y) <= 0.15, "given back: parked on the marker", r.dist_to(r.mk_x, r.mk_y), 0.15);
    }
  }
  for (const double move_m : {0.0, 0.02}) {  // a fix on every final leg, in its turn or its first centimetres: the tries given back are bounded, the run ends
    Run r;
    home_cfg(&r);
    r.plant.x = 1.0;
    r.plant.y = 1.5;
    r.start();
    run_with_fixes(&r, 1, 100, move_m);
    report(move_m > 0 ? "home, a fix in every final leg's first centimetres" : "home, a fix as every final leg is set up", r);
    const ExploreStats& st = r.ex->stats();
    check(r.ex->ended() && std::strstr(r.ex->reason(), gave_up) != nullptr, "given back, every leg: the run ends", static_cast<double>(st.home_final_legs), 5);
    check(st.home_final_legs == 5 && st.home_final_given_back == 3, "given back, every leg: three given back, then two counted",
          static_cast<double>(st.home_final_legs), 5);
  }
  {  // a leg that had been driven counts
    Run r;
    home_cfg(&r);
    r.plant.x = 1.0;
    r.plant.y = 1.5;
    r.start();
    run_with_fixes(&r, 1, 100, 0.10);
    report("home, a fix 0.10 m into every final leg", r);
    const ExploreStats& st = r.ex->stats();
    check(r.ex->ended() && std::strstr(r.ex->reason(), gave_up) != nullptr && st.home_final_legs == 2, "given back, driven: two legs, both counted",
          static_cast<double>(st.home_final_legs), 2);
    check(st.home_final_given_back == 0 && !r.sink.logged("given back"), "given back, driven: none given back", static_cast<double>(st.home_final_given_back), 0);
  }
  {  // a push stop in the first centimetres ended the leg, not the fix that comes in its back-off: counted
    Run r;
    given_back_hold_setup(&r, 1.30);  // (the hold begins with the leg)
    r.start();
    for (int i = 0; i < 180000 && !r.ex->ended() && r.ex->stats().stall_stops == 0; ++i) r.tick();
    check(r.ex->stats().stall_stops == 1 && r.ex->stats().home_final_legs == 1 && r.dist_to(1.0, 1.5) < 0.05, "given back, push stop: the leg stopped at its start",
          r.dist_to(1.0, 1.5), 0.05);
    r.ex->on_frame_change(r.now);
    r.run(600);
    home_push_report("home, a push stop at the leg's start, then a fix in the back-off", r);
    check(r.ex->ended() && r.ex->stats().home_final_given_back == 0, "given back, push stop: that try is counted",
          static_cast<double>(r.ex->stats().home_final_given_back), 0);
  }
}

// A hold in the blind part (the same record): the finds end as the hold begins, so no stall is counted, and the park's check, which has only the pose from there,
// passes: "parked on the marker", a third of a metre short. home_park_closed_m: the range must have been seen to close.
void home_park_closed_test() {
  for (const double closed : {0.0, 0.04}) {
    Run r;
    home_cfg(&r);
    r.glimpses = true;
    r.plant.x = 1.565;  // 0.635 m from the marker, the last place the stand-in finds it from (0.62 m)
    r.plant.y = 1.5;
    r.cfg.home_near_m = 0.1;
    r.still_only = true;
    r.stall_at_m = 0.615;
    r.stall_s = 4.4;
    r.cfg.home_stage_m = 0.635;  // (staged that near, as the driven path let the twin's run do)
    r.cfg.home_stage_min_m = 0.55;
    r.cfg.home_park_closed_m = closed;
    r.start();
    r.run(600);
    report(closed > 0 ? "home, held in the blind part, the range must close" : "home, held in the blind part", r);
    const ExploreStats& st = r.ex->stats();
    std::printf("  stalls %llu, pose off %.2f m, park error %.2f m, truth %.2f m from the marker: %s\n", static_cast<unsigned long long>(st.home_leg_stalls),
                st.home_park_off_m, st.home_park_err_m, r.dist_to(r.mk_x, r.mk_y), r.ex->reason());
    check(r.stall_done && r.ex->home_parked() && st.home_leg_stalls == 0 && st.home_park_off_m < 0.15, "blind hold: no stall counted, the park's check passes");
    check(r.dist_to(r.mk_x, r.mk_y) > 0.2, "blind hold: well short of the marker", r.dist_to(r.mk_x, r.mk_y), 0.2);
    const bool claims = std::strstr(r.ex->reason(), "parked on the marker") != nullptr;
    if (closed > 0) {
      check(!claims && std::strstr(r.ex->reason(), "not seen to close") != nullptr && std::strstr(r.ex->reason(), "NOT known to be on it") != nullptr,
            "blind hold: with the switch, not known to be on it");
      check(st.home_park_err_m > 0.5, "blind hold: and the error includes the last range", st.home_park_err_m, 0.6);
    } else {
      check(claims, "blind hold: without it, it says parked on the marker (the fault)");
    }
  }
  {  // a free leg from the usual place still says so
    Run r;
    home_cfg(&r);
    r.glimpses = true;
    r.plant.x = 1.0;
    r.plant.y = 1.5;
    r.cfg.home_park_closed_m = 0.04;
    r.start();
    r.run(600);
    check(r.ex->home_parked() && std::strstr(r.ex->reason(), "parked on the marker") != nullptr, "range closed: a free leg is on the marker");
  }
}

// ---- the way home is the driven path (rover-bot#149, docs/2026-12-12-go-home-retrace.md) ----

// The rover stands in a corner patch (x 0 to 1.1 m) where the floor model describes nothing, 2.0 m from the marker, having driven there from it
// a minute ago. The planner's legs are all "blocked ahead" by no-floor frames; the way back over the same floor is not.
void retrace_corner_setup(Run* r) {
  home_cfg(r);
  r->plant.x = 0.4;
  r->plant.y = 0.5;
  r->nf_x0 = 0.0;
  r->nf_x1 = 1.1;
  r->nf_y0 = -9;
  r->nf_y1 = 9;
  r->drive_to(2.2, 1.5);
  r->drive_to(1.0, 1.5);
  r->drive_to(0.4, 0.5);
}

void retrace_corner_test() {
  Run on;
  retrace_corner_setup(&on);
  on.start();
  on.run(900);
  report("retrace, from a patch the floor model cannot describe", on);
  check(on.ex->ended() && on.ex->home_parked() && on.ex->home_seen(), "corner: parked, seen");
  check(on.dist_to(on.mk_x, on.mk_y) <= 0.15, "corner: on the marker", on.dist_to(on.mk_x, on.mk_y), 0.15);
  check(on.sink.logged("staging pose on the driven path"), "corner: the staging pose is on the driven path (said so)");
  check(on.ex->stats().home_stage_on_path && on.ex->stats().home_retrace_legs >= 2, "corner: retrace legs", static_cast<double>(on.ex->stats().home_retrace_legs), 2);
  check(on.ex->stats().camera_nofloor_stops == 0 && on.ex->stats().range_stops == 0, "corner: no camera stop on the way back", static_cast<double>(on.ex->stats().range_stops), 0);
  check(on.ex->stats().home_retrace_nofloor_frames >= 1, "corner: frames with no floor were met and did not stop it", static_cast<double>(on.ex->stats().home_retrace_nofloor_frames), 1);
  check(on.ex->stats().home_retrace_fallbacks == 0 && std::strstr(on.ex->reason(), "driven path was blocked") == nullptr, "corner: no fallback");
  check(!on.plant.touched, "corner: no contact");
  Run off;  // the same, the switch off: today's behaviour, every leg is stopped in the patch
  retrace_corner_setup(&off);
  off.cfg.home_retrace = false;
  off.start();
  off.run(900);
  report("retrace off, the same patch", off);
  check(!(off.ex->home_parked() && off.dist_to(off.mk_x, off.mk_y) <= 0.15), "corner, retrace off: it does not get home", off.dist_to(off.mk_x, off.mk_y), 0.15);
  check(off.ex->stats().home_retrace_legs == 0 && !off.ex->stats().home_stage_on_path, "corner, retrace off: no retrace leg");
  Run notrail;  // the retrace on, but the explorer has no trail (a new map, a restart): the ring and the planner as before
  retrace_corner_setup(&notrail);
  notrail.trail.reset();
  notrail.start();
  notrail.run(900);
  check(notrail.ex->stats().home_retrace_legs == 0 && notrail.ex->stats().home_retrace_plans == 0, "corner, no trail: no retrace");
}

// A loop in the trail is skipped: the rover came back across its own path and the way home does not go round the loop again.
void retrace_loop_test() {
  Run r;
  home_cfg(&r);
  r.plant.x = 1.4;
  r.plant.y = 0.4;
  r.plant.th = kPi / 2;
  r.drive_to(2.2, 1.5);
  r.drive_to(0.5, 1.5);
  r.drive_to(0.5, 2.6);  // the loop: north, east, and back down across the first path
  r.drive_to(1.4, 2.6);
  r.drive_to(1.4, 1.5);
  r.drive_to(1.4, 0.4);
  r.cfg.home_near_m = 0.1;  // (no look all round from the start place)
  r.start();
  double ymax = 0;
  for (int i = 0; i < 180000 && !r.ex->ended(); ++i) {
    r.tick();
    ymax = std::max(ymax, r.plant.y);
  }
  report("retrace, a loop in the trail", r);
  check(r.ex->ended() && r.ex->home_parked() && r.dist_to(r.mk_x, r.mk_y) <= 0.15, "loop: parked on the marker", r.dist_to(r.mk_x, r.mk_y), 0.15);
  check(ymax < 1.9, "loop: the rover did not go round the loop (never north of 1.9 m)", ymax, 1.9);
  // (north from (1.4, 0.4) to the point of the trail 0.85 m from the marker, (1.4, 1.21): 0.8 m; the whole trail backwards is 6 m)
  check(r.ex->stats().home_retrace_path_m > 0.6 && r.ex->stats().home_retrace_path_m < 1.2, "loop: the path planned is the short way, 0.8 m", r.ex->stats().home_retrace_path_m, 0.8);
}

// An obstacle that has come to stand on the driven path since: the camera sees its foot, the leg stops short of it (a foot is not floor the rover has driven
// over); stopped twice at one place, the planner takes over from there, and the end text says so.
void retrace_foot_test() {
  Run r;
  home_cfg(&r);
  r.drive_to(2.2, 1.5);
  r.drive_to(0.5, 1.5);
  r.plant.x = 0.5;
  r.plant.y = 1.5;
  r.plant.poles.push_back(Seg{1.2, 1.0, 1.2, 2.0});  // (0.57 m from the lens at the start: measured, not a bound in the blind strip)
  r.cfg.home_near_m = 0.1;
  r.start();
  r.run(900);
  report("retrace, a pole on the path", r);
  check(!r.plant.touched, "foot: no contact");
  check(r.plant.min_pole_gap >= 0.05, "foot: it stopped short of the pole", r.plant.min_pole_gap, 0.05);
  check(r.ex->stats().range_stops_camera >= 2, "foot: the camera stopped the leg (the foot is not floor driven over)", static_cast<double>(r.ex->stats().range_stops_camera), 2);
  check(r.ex->stats().home_retrace_fallbacks == 1 && r.sink.logged("the planner over the map takes over"), "foot: blocked twice at one place, the planner took over");
  check(r.ex->ended() && std::strstr(r.ex->reason(), "driven path was blocked") != nullptr, "foot: the end text says so", 0, 0);
}

// Something the camera does not see (the patch hides it) on the path: the leg is driven on, and the stuck handling is what stops it, and the blocked leg
// twice at one place gives the way up to the planner.
void retrace_push_test() {
  Run r;
  retrace_corner_setup(&r);
  r.plant.hidden.push_back(Seg{0.2, 0.9, 0.9, 0.7});
  r.start();
  r.run(900);
  report("retrace, something in the patch the camera cannot see", r);
  check(!r.plant.touched, "push: no contact beyond the body's own push");
  check(r.ex->stats().stucks + r.ex->stats().stall_stops + r.ex->stats().hit_legs + r.ex->stats().tilt_stops >= 1, "push: the stuck handling stopped it", 0, 1);
  check(r.ex->stats().home_retrace_fallbacks == 1 && r.sink.logged("the planner over the map takes over"), "push: blocked, the planner took over");
}

// No point of the driven path is in range of the marker (the trail's first part is gone: the map was continued): the ring, and it says so.
void retrace_ring_test() {
  Run r;
  home_cfg(&r);
  r.plant.x = 0.5;
  r.plant.y = 0.5;
  r.drive_to(0.5, 0.5);
  r.drive_to(0.5, 1.2);
  r.start();
  r.run(900);
  report("retrace, no point of the path in range", r);
  check(r.sink.logged("no point of the driven path in range: a ring place"), "ring: said so");
  check(r.ex->stats().home_retrace_legs == 0 && !r.ex->stats().home_stage_on_path, "ring: no retrace leg");
  check(r.ex->ended() && r.ex->home_parked() && r.dist_to(r.mk_x, r.mk_y) <= 0.15, "ring: the planner got it home", r.dist_to(r.mk_x, r.mk_y), 0.15);
}

// 2026-12-12, real run 2: "goto leg 0.66 m to heading 131 deg" begun four times running with no stop line between. A leg that is silently thrown back to the plan
// (here: a frame change in its turn, as a home fix or a correction makes, every 0.4 s for the first 8 s) is begun again and again from the same place; the third
// in a row is given up (the ring place is marked bad, the leg abandoned) and the run goes on to a place it can reach.
void same_leg_guard_test() {
  Run r;
  home_cfg(&r);
  r.plant.x = 0.5;
  r.plant.y = 0.5;
  r.cfg.home_near_m = 0.1;
  r.start();
  const int spam_ticks = static_cast<int>(8.0 / (kTick / 1e9));
  for (int i = 0; i < 180000 && !r.ex->ended(); ++i) {
    r.tick();
    if (i < spam_ticks && i % 80 == 79) r.ex->on_frame_change(r.now);
  }
  report("home, the same leg thrown back to the plan again and again", r);
  check(r.ex->stats().goto_same_leg_guards >= 1 && r.sink.logged("begun three times from one place"), "guard: the third identical leg was given up",
        static_cast<double>(r.ex->stats().goto_same_leg_guards), 1);
  check(r.ex->stats().goto_same_leg_guards <= 3, "guard: and it does not go on giving up for ever", static_cast<double>(r.ex->stats().goto_same_leg_guards), 3);
  check(r.ex->ended() && r.ex->home_parked() && r.dist_to(r.mk_x, r.mk_y) <= 0.15, "guard: it still got home", r.dist_to(r.mk_x, r.mk_y), 0.15);
}

// ---- one predicate for "this leg can be driven" (rover-bot#149, 2026-12-12: the leg maker and the abandon check disagreed, and the same leg was begun ten times) ----

// An occupied strip of the map (the stand-in's body never meets it: it is a cell row beside the rover, what a stop's mark or a wall near the start is).
void occupy(Run* r, double x0, double x1, double y0, double y1) {
  const double cell = 0.05;
  for (int cy = static_cast<int>(std::floor(y0 / cell)); cy <= static_cast<int>(std::floor((y1 - 1e-9) / cell)); ++cy)
    for (int cx = static_cast<int>(std::floor(x0 / cell)); cx <= static_cast<int>(std::floor((x1 - 1e-9) / cell)); ++cx)
      r->world.grid.add(cx, cy, 30 - r->world.grid.get(cx, cy));
}

// The rover stands 0.10 m from an occupied row (a cell's centre two cells away: the planner's way out, grid_planner.hpp "a way out", lets it leave) and goes
// to a place east of it. The planner's first leg leaves at a small angle; the abandon check's old rules looked at the rover's own footprint at the start
// and found the row there.
void leg_loop_run(Run* r, bool one_predicate) {
  r->cfg.mode = ExploreMode::kGoto;
  r->cfg.goto_x = 2.4;
  r->cfg.goto_y = 1.2;
  r->cfg.leg_one_predicate = one_predicate;
  r->plant.x = 0.6;
  r->plant.y = 1.525;
  r->start();
  occupy(r, 0.2, 1.0, 1.60, 1.65);
  r->run(300);
}

void leg_loop_test() {
  {
    Run r;
    leg_loop_run(&r, false);
    report("leg loop, before the fix (two predicates)", r);
    const ExploreStats& st = r.ex->stats();
    check(st.map_abandons >= 3, "loop: the check abandoned the legs the planner offered, over and over", static_cast<double>(st.map_abandons), 3);
    check(!(r.ex->ended() && r.ex->arrived()), "loop: and the rover did not get there");
  }
  {
    Run r;
    leg_loop_run(&r, true);
    report("leg loop, one predicate", r);
    const ExploreStats& st = r.ex->stats();
    check(r.ex->ended() && r.ex->arrived() && r.dist_to(2.4, 1.2) <= 0.2, "one predicate: it arrived", r.dist_to(2.4, 1.2), 0.2);
    check(st.map_abandons == 0, "one predicate: no leg was abandoned for the map", static_cast<double>(st.map_abandons), 0);
    check(st.goto_same_leg_guards == 0, "one predicate: no leg begun again and again", static_cast<double>(st.goto_same_leg_guards), 0);
  }
  {  // the footprint is not exempt (a rover for which the planner's way out is no way): the leg is refused before it is begun, a way round is asked
     // for, there is none, and the run says so once and ends
    Run r;
    r.cfg.leg_foot_extra_m = -0.1;
    leg_loop_run(&r, true);
    report("leg loop, no way round", r);
    check(r.ex->ended() && !r.ex->arrived(), "no way round: it ended without arriving");
    check(std::strstr(r.ex->reason(), "no way to the goal on the map from here") != nullptr, "no way round: and says why", 0, 0);
    check(r.ex->stats().map_abandons == 0 && r.ex->stats().goto_legs == 0, "no way round: no leg was begun", static_cast<double>(r.ex->stats().goto_legs), 0);
    check(r.ex->stats().leg_refused >= 1 && r.plant.path < 0.05, "no way round: refused before driving", r.plant.path, 0.05);
  }
}

// ---- the leg check's clearance beside the body (corridor_margin_m, slam_explore_corridor_margin_mm; rover-bot#149 Next 7,
// docs/2026-12-24-gains-and-corridor.md Q2: a chair leg 0.063 m along and 0.129 m beside a final leg's start, every cell of it occupied, refused 0 of 132 rows) ----

void occupy_cell(Run* r, int cx, int cy) { r->world.grid.add(cx, cy, 30 - r->world.grid.get(cx, cy)); }

// The predicate alone: the rover at (1.0, 1.5) facing +x, a leg of 1 m, cells of 5 cm (cell (cx, cy) is x 0.05 cx .. +0.05, y 0.05 cy .. +0.05).
void corridor_margin_test() {
  auto refuses = [](double margin_m, void (*setup)(Run*), double hdg) {
    Run r;
    r.cfg.mode = ExploreMode::kGoto;
    r.cfg.goto_x = 2.4;
    r.cfg.goto_y = 1.5;
    r.cfg.corridor_margin_m = margin_m;
    r.start();
    setup(&r);
    return r.ex->map_refuses_leg(r.world.grid, 1.0, 1.5, hdg, 1.0);
  };
  // The 12-20 chair leg: a post 0.05 to 0.10 m along and 0.10 to 0.15 m to the left (its nearest corner 0.112 m from the start: outside the body, inside the
  // old rule's 0.15 m skip).
  auto beside_start = [](Run* r) { occupy_cell(r, 21, 32); };
  check(!refuses(0.0, beside_start, 0.0), "margin: off, a post beside the leg's start is not looked at (today's rule)");
  check(refuses(0.04, beside_start, 0.0), "margin: 40 mm, a post beside the leg's start refuses the leg");
  // A post 0.40 to 0.45 m along whose face is 0.15 m from the centre line (0.05 m past the body's side): inside r + 60 mm, outside r + 40 mm.
  auto beside_ahead = [](Run* r) { occupy_cell(r, 28, 33); };
  check(!refuses(0.0, beside_ahead, 0.0), "margin: off, a post 0.05 m past the body's side is not looked at");
  check(!refuses(0.04, beside_ahead, 0.0), "margin: 40 mm, a post 0.05 m past the body's side is clear of r + 40 mm");
  check(refuses(0.06, beside_ahead, 0.0), "margin: 60 mm, the same post is inside r + 60 mm and refuses the leg");
  // A clear corridor (the walls 1 m and more away) is not refused.
  auto none = [](Run*) {};
  check(!refuses(0.04, none, 0.0) && !refuses(0.08, none, 0.0), "margin: a clear corridor is not refused");
  // Already touching: a wall row at y 1.55 to 1.60 under the body's left side (the body reaches y 1.60). A leg away from it (south) is not refused: the
  // cells the body overlaps where it stands, and what is abreast of it, are what it may leave. A leg along it (east) is: the row beside the way ahead is
  // inside the corridor.
  auto touching = [](Run* r) {
    for (int cx = 12; cx <= 28; ++cx) occupy_cell(r, cx, 31);
  };
  check(!refuses(0.04, touching, -kPi / 2), "margin: touching a wall, the leg away from it is not refused");
  check(refuses(0.04, touching, 0.0), "margin: touching a wall, the leg along it is refused");
}

// The final leg: at the staging pose (the search begins) a post is put in the map 0.10 m along the line to the marker and 0.15 m to its left (outside
// the body, inside r + 60 mm). With the margin the final leg is refused before it is begun, twice, and the run ends saying it could not get onto the marker;
// without it the leg is driven as today (the stand-in's body never meets the post: it is in the map only).
void home_final_corridor_run(Run* r, double margin_m) {
  home_cfg(r);
  r->cfg.corridor_margin_m = margin_m;
  r->start();
  for (int i = 0; i < 200000 && !r->ex->ended() && !r->sink.logged("at the staging pose"); ++i) r->tick();
  const double h = std::atan2(r->mk_y - r->plant.y, r->mk_x - r->plant.x);
  const double px = r->plant.x + 0.10 * std::cos(h) - 0.15 * std::sin(h), py = r->plant.y + 0.10 * std::sin(h) + 0.15 * std::cos(h);
  occupy_cell(r, TileGrid::cell_of(static_cast<float>(px), 0.05f), TileGrid::cell_of(static_cast<float>(py), 0.05f));
  r->run(300);
}

void home_final_corridor_test() {
  {
    Run r;
    home_final_corridor_run(&r, 0.06);
    report("home, a post beside the final leg, margin 60 mm", r);
    const ExploreStats& st = r.ex->stats();
    check(r.sink.logged("at the staging pose"), "final margin: reached the staging pose");
    check(r.sink.logged("the map refuses the final leg"), "final margin: the final leg was refused before it was begun");
    check(st.home_final_legs == 0 && st.leg_refused >= 1, "final margin: no final leg was driven", static_cast<double>(st.home_final_legs), 0);
    check(r.ex->ended() && !r.ex->home_parked() && std::strstr(r.ex->reason(), "no way onto the home marker") != nullptr, "final margin: it ended, saying it could not get on", 0,
          0);
  }
  {
    Run r;
    home_final_corridor_run(&r, 0.0);
    report("home, a post beside the final leg, margin off", r);
    const ExploreStats& st = r.ex->stats();
    check(!r.sink.logged("the map refuses the final leg") && st.home_final_legs >= 1, "final off: the final leg is driven as today",
          static_cast<double>(st.home_final_legs), 1);
    check(r.ex->ended() && r.ex->home_parked() && r.dist_to(r.mk_x, r.mk_y) <= 0.15, "final off: parked on the marker", r.dist_to(r.mk_x, r.mk_y), 0.15);
  }
  {  // a clear way home with the margin on: as without it
    Run r;
    home_cfg(&r);
    r.cfg.corridor_margin_m = 0.06;
    r.start();
    r.run(600);
    report("home, clear, margin 60 mm", r);
    check(r.ex->ended() && r.ex->home_parked() && r.dist_to(r.mk_x, r.mk_y) <= 0.15, "clear margin: parked on the marker", r.dist_to(r.mk_x, r.mk_y), 0.15);
    check(r.ex->stats().home_final_legs == 1 && !r.sink.logged("the map refuses the final leg"), "clear margin: one final leg, not refused",
          static_cast<double>(r.ex->stats().home_final_legs), 1);
  }
  {  // and a go-to over clear floor
    Run r;
    r.cfg.mode = ExploreMode::kGoto;
    r.cfg.goto_x = 2.4;
    r.cfg.goto_y = 2.2;
    r.cfg.corridor_margin_m = 0.06;
    r.start();
    r.run(600);
    report("goto, margin 60 mm", r);
    check(r.ex->ended() && r.ex->arrived() && r.dist_to(2.4, 2.2) <= 0.15, "goto margin: it arrived", r.dist_to(2.4, 2.2), 0.15);
  }
}

// Go home sent with the rover standing on the marker (2026-12-12: it drove 0.8 m out to a staging pose and back): already home, nothing driven.
void already_home_test() {
  Run r;
  home_cfg(&r);
  r.plant.x = 2.23;
  r.plant.y = 1.47;
  r.start();
  r.run(120);
  report("home, sent while standing on the marker", r);
  check(r.ex->ended() && r.ex->home_parked() && std::strstr(r.ex->reason(), "already home") != nullptr, "already home: ended, parked, and says so", 0, 0);
  check(r.plant.path < 0.1, "already home: nothing was driven out and back", r.plant.path, 0.1);
  check(r.ex->stats().home_approach_legs == 0, "already home: no leg to a staging pose", static_cast<double>(r.ex->stats().home_approach_legs), 0);
}

// ---- slam_explore_return_home ----

void return_home_test() {
  {  // an exploring run that ends on its time limit goes home first
    Run r;
    r.reveal_all = false;
    r.cfg.max_run_s = 40;
    r.cfg.return_home = true;
    r.cfg.return_home_s = 400;
    r.start();
    r.run(900);
    report("explore, return home", r);
    check(r.ex->ended(), "return: ended");
    check(std::strncmp(r.ex->reason(), "time limit", 10) == 0, "return: the end is the time limit's", 0, 0);
    // (the run ended 0.3 m from the marker: nearer than the camera sees, so nothing was seen all round and it parked by the pose estimate, saying so)
    check(std::strstr(r.ex->reason(), "parked") != nullptr, "return: and says it parked", 0, 0);
    check(r.ex->stats().home_runs == 1 && r.ex->home_parked(), "return: went home once");
    check(r.dist_to(2.2, 1.5) <= 0.20, "return: on the marker", r.dist_to(2.2, 1.5), 0.2);
  }
  {  // a Stop does not go home
    Run r;
    r.reveal_all = false;
    r.cfg.max_run_s = 400;
    r.cfg.return_home = true;
    r.start();
    r.run(30);
    r.ex->request_end(r.now, "stopped by the operator");
    r.run(60);
    check(r.ex->ended() && r.ex->stats().home_runs == 0, "return: a Stop ends the run where it is", static_cast<double>(r.ex->stats().home_runs), 0);
  }
  {  // off by default: the same run ends where the limit finds it
    Run r;
    r.reveal_all = false;
    r.cfg.max_run_s = 40;
    r.start();
    r.run(200);
    check(r.ex->ended() && r.ex->stats().home_runs == 0 && std::strcmp(r.ex->reason(), "time limit") == 0, "return: off, the run ends on its limit as it did");
  }
}

}  // namespace

int main() {
  goto_test();
  goto_no_way_test();
  home_found_test();
  home_final_vision_lost_test();
  home_off_test();
  home_glimpse_test();
  home_glimpse_approach_test();
  home_never_found_test();
  home_staging_test();
  home_wall_sonar_test();
  home_unexplained_sonar_test();
  home_scale_test();
  home_stall_test();
  home_late_stall_test();
  home_stall_tail_test();
  home_stall_sliding_test();
  home_stall_relearn_test();
  home_stall_restore_test();
  home_near_nofloor_test();
  home_real_map_test();
  home_no_way_test();
  home_foot_test();
  home_tape_test();
  home_foot_follow_test();
  home_park_closed_test();
  home_push_again_test();
  home_given_back_test();
  retrace_corner_test();
  retrace_loop_test();
  retrace_foot_test();
  retrace_push_test();
  retrace_ring_test();
  same_leg_guard_test();
  leg_loop_test();
  corridor_margin_test();
  home_final_corridor_test();
  already_home_test();
  return_home_test();
  if (failures != 0) {
    std::fprintf(stderr, "test_explorer_home: %d failure(s)\n", failures);
    return 1;
  }
  std::printf("test_explorer_home: ok\n");
  return 0;
}
