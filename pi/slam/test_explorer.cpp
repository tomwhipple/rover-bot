// Host test of the explorer (pi/slam/explorer.hpp): its control protocol on scripted messages, and its driving and its
// safety rules against a kinematic stand-in for the rover in a room. No bus, no OpenCV, no clock but the one the test
// advances (5 ms a tick, so a run of 400 s takes a moment and nothing depends on the machine's load).
//
// The stand-in (Plant) is a unicycle on the explorer's own Intents: roverd's mix (left = (linear - angular) * 150, right =
// (linear + angular) * 150, clamped at the firmware's 150), a static-friction floor per wheel (a pivot below it does not
// turn: the carpet's stall), wheel speeds from the volts as the filter models them (gain * (volts - deadband)) with a
// per-wheel mismatch and a curve to the right, a 0.3 s command timeout (no Intent, no motion), true walls of the room, a
// low kerb (blocks the body, not seen by the sonar) and a pole (blocks, seen by the sonar, not in the map). The map is
// revealed by the stand-in the way a sweep would show it: free floor and walls within 1.2 m of the rover.
//
// Checked: take once and only when free; never take from a holder or while a Stop is latched; not granted -> ends;
// Intents every 50 ms as a heartbeat; control lost, Stop (ControlState or Event) -> no Intent afterwards, no RELEASE;
// a run that ends by itself sends HOME and then RELEASE, motion zero; time limit and distance limit end it; a room is
// explored (every cell the stand-in can reveal) with the true body never touching a wall; a leg is held to within a
// stated cross-track error with an 8 % wheel mismatch and a curve to the right; a pivot that stalls raises the level, per
// direction, and never above the cap; the kerb -> STUCK, back off, a no-go that is not retried; the pole -> stopped by the
// sonar before contact; LOST -> stop and sweep, and the run ends when it does not clear; a stale pose or State zeroes motion.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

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
  int takes = 0, releases = 0, homes = 0, intents = 0;
  double lin = 0, ang = 0, pan = 0;
  std::int64_t last_intent_t = 0;
  std::int64_t now = 0;
  std::vector<std::string> log_lines;
  std::vector<std::string> order;  // "take", "home", "release"
  std::int64_t first_gap = 0, max_gap = 0, min_gap = INT64_MAX;
  void take() override { ++takes; order.push_back("take"); }
  void release() override { ++releases; order.push_back("release"); }
  void home() override { ++homes; order.push_back("home"); }
  void intent(double l, double a, double p) override {
    ++intents;
    lin = l;
    ang = a;
    pan = p;
    if (last_intent_t != 0) {
      const std::int64_t g = now - last_intent_t;
      if (g > max_gap) max_gap = g;
      if (g < min_gap) min_gap = g;
    }
    last_intent_t = now;
  }
  void log(const char* s) override { log_lines.push_back(s); }
  bool logged(const char* sub) const {
    for (const auto& l : log_lines)
      if (l.find(sub) != std::string::npos) return true;
    return false;
  }
};

// ---- the stand-in robot in a room ----

struct Seg {
  double x0, y0, x1, y1;
};

struct Plant {
  // truth
  double x = 0.5, y = 1.5, th = 0.0;
  double pan = 0;       // applied
  double cmd_lin = 0, cmd_ang = 0, cmd_pan = 0;
  std::int64_t cmd_t = 0;
  double vl = 0, vr = 0;
  // the world
  double room_x0 = 0, room_y0 = 0, room_x1 = 3.0, room_y1 = 3.0;
  std::vector<Seg> kerbs, poles;   // the kerb: blocks, not seen by the sonar; the pole: blocks, seen by the sonar
  // the machine
  double gain = 0.12, deadband = 0.8, pack = 11.0, track = 0.18;
  double mismatch = 0.0;          // left wheel (1 + mismatch) of the nominal, right (1 - mismatch)
  double curve = 0.97;            // the right wheel's extra factor: it curves to the right
  double stall_left = 0, stall_right = 0;  // PWM under which a wheel does not turn on a pivot (0 = none)
  double body_r = 0.10;
  // what the filter says (truth plus the bias a gyro-less filter has; zero here)
  std::uint32_t flags = 0;
  double blocked_s = 0;
  double since_forward = 1e9;
  // measurements
  bool touched_wall = false;
  double min_wall_gap = 1e9;
  double max_x_reached = -1e9;
  double path = 0;
  std::int64_t first_move = 0;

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

  // The range straight along the head, in cm (the sonar sits 0.135 m ahead of the axle); 400 = nothing.
  double range_cm() const {
    const double a = th + pan * kPi / 180.0;
    const double ox = x + 0.135 * std::cos(th), oy = y + 0.135 * std::sin(th);
    for (double d = 0.02; d < 3.9; d += 0.01) {
      const double px = ox + d * std::cos(a), py = oy + d * std::sin(a);
      if (px < room_x0 || px > room_x1 || py < room_y0 || py > room_y1) return d * 100.0;
      for (const Seg& s : poles)
        if (seg_dist(px, py, s) < 0.02) return d * 100.0;
    }
    return 400.0;
  }

  void wheel_speeds(double lin, double ang) {
    const double l = std::max(-150.0, std::min(150.0, (lin - ang) * 150.0));
    const double r = std::max(-150.0, std::min(150.0, (lin + ang) * 150.0));
    auto speed = [&](double pwm, double g, double stall) {
      if (pwm == 0 || std::fabs(pwm) < stall) return 0.0;
      const double volts = (pack - 2.6) * std::fabs(pwm) / 255.0;
      const double v = g * std::max(0.0, volts - deadband);
      return pwm > 0 ? v : -v;
    };
    // a pivot is the case where the wheels turn opposite ways: the static friction applies to it
    const bool pivot = l * r < 0;
    vl = speed(l, gain * (1 + mismatch), pivot ? stall_left : 0);
    vr = speed(r, gain * (1 - mismatch) * curve, pivot ? stall_right : 0);
  }

  void step(std::int64_t now, double dt) {
    const bool timed_out = cmd_t == 0 || (now - cmd_t) > 300000000;
    if (timed_out) {
      vl = vr = 0;
    } else {
      wheel_speeds(cmd_lin, cmd_ang);
    }
    // the head
    if (!timed_out || true) {
      const double d = cmd_pan - pan;
      const double m = 62.5 * dt;
      pan += std::fabs(d) <= m ? d : (d > 0 ? m : -m);
    }
    double v = (vl + vr) / 2, w = (vr - vl) / track;
    const double nx = x + v * std::cos(th) * dt, ny = y + v * std::sin(th) * dt;
    bool blocked = false;
    if (v > 0 && (kerb_gap(nx, ny) < 0 || wall_gap(nx, ny) < 0)) blocked = true;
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
    const double g = wall_gap(x, y);
    if (g < min_wall_gap) min_wall_gap = g;
    if (g < -0.005) touched_wall = true;
    if (x > max_x_reached) max_x_reached = x;
    if (first_move == 0 && std::fabs(v) > 0.02) first_move = now;
    // STUCK as the filter raises it: driven forward and not moving for a second
    const bool driving_fwd = !timed_out && cmd_lin > 0.2;
    if (driving_fwd && blocked_s > 1.0) flags |= kFlagStuck;
    if (!driving_fwd && std::fabs(v) < 1e-6) {
      since_forward += dt;
    }
    if ((flags & kFlagStuck) && (cmd_lin < 0 || !driving_fwd)) flags &= ~static_cast<std::uint32_t>(kFlagStuck);
  }
  double last_v = 0, last_w = 0;
};

// The map the stand-in lets the explorer see: free floor and walls within `reach` of the rover.
struct World {
  TileGrid grid{0.05f, 64};
  int revealed = 0;
  void reveal(const Plant& p, double reach) {
    const double cell = 0.05;
    const int x0 = static_cast<int>(std::floor((p.x - reach) / cell)), x1 = static_cast<int>(std::floor((p.x + reach) / cell));
    const int y0 = static_cast<int>(std::floor((p.y - reach) / cell)), y1 = static_cast<int>(std::floor((p.y + reach) / cell));
    for (int cy = y0; cy <= y1; ++cy) {
      for (int cx = x0; cx <= x1; ++cx) {
        const double px = (cx + 0.5) * cell, py = (cy + 0.5) * cell;
        if (std::hypot(px - p.x, py - p.y) > reach) continue;
        // inside the room: free; the first cell ring outside, on the wall: occupied
        const bool inside = px > p.room_x0 + 0.025 && px < p.room_x1 - 0.025 && py > p.room_y0 + 0.025 && py < p.room_y1 - 0.025;
        const bool wall = !inside && px > p.room_x0 - 0.1 && px < p.room_x1 + 0.1 && py > p.room_y0 - 0.1 && py < p.room_y1 + 0.1;
        const int want = inside ? -30 : (wall ? 30 : 0);
        if (want == 0) continue;
        const int have = grid.get(cx, cy);
        if (have != want) {
          grid.add(cx, cy, want - have);
          ++revealed;
        }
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
  bool pose_on = true, state_on = true;
  std::uint32_t force_flags = 0;
  bool holder_free = true;
  std::string holder = "";
  bool granted = false;
  double sim_s = 0;
  double max_cross = 0;       // true cross-track error from the leg's line, in the leg's drive phase
  double worst_nogo_overlap = 0;

  Run() {
    cfg.box_x0 = -0.2;
    cfg.box_y0 = -0.2;
    cfg.box_x1 = 3.2;
    cfg.box_y1 = 3.2;
    cfg.settle_s = 0.2;
  }

  void start() { ex.reset(new Explorer(cfg, &sink)); }

  void send_cs(bool stopped = false) {
    ew::ControlStateIn cs;
    std::snprintf(cs.holder_id, sizeof cs.holder_id, "%s", holder.c_str());
    cs.holder_role = holder.empty() ? 0 : 2;
    cs.stopped = stopped;
    ex->on_control_state(now, cs);
  }

  void feed(int tick_no) {
    if (pose_on && tick_no % 13 == 0) {  // every 65 ms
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
      ex->on_pose(now, p);
    }
    if (state_on && tick_no % 20 == 0) {  // every 100 ms
      BusState s;
      s.have_pan = true;
      s.pan_applied_deg = static_cast<float>(plant.pan);
      s.have_range = true;
      s.range_cm = static_cast<float>(plant.range_cm());
      s.pack_v = static_cast<float>(plant.pack);
      ew::StateStatusIn st;
      std::snprintf(st.mode, sizeof st.mode, "IDLE");
      st.pack_v = static_cast<float>(plant.pack);
      ex->on_state(now, s, st);
      world.reveal(plant, 1.2);
    }
    if (tick_no % 100 == 0) send_cs();  // ControlState every 500 ms
  }

  // One tick: the explorer, the control script, the plant.
  void tick(int n) {
    sink.now = now;
    const int takes_before = sink.takes;
    feed(n);
    ex->tick(now, world.grid);
    if (sink.takes > takes_before && !granted) {
      // the robot grants a TAKE when it is free
      if (holder.empty()) {
        holder = ex->last_pose().valid ? cfg.controller_id : cfg.controller_id;
        granted = true;
        send_cs();
      }
    }
    if (sink.intents > 0 && sink.last_intent_t == now) {
      plant.cmd_lin = sink.lin;
      plant.cmd_ang = sink.ang;
      plant.cmd_pan = sink.pan;
      plant.cmd_t = now;
    }
    plant.step(now, kTick / 1e9);
    if (ex->phase() == Explorer::Phase::kDrive) {
      const Leg& l = ex->leg();
      (void)l;
    }
    now += kTick;
    sim_s += kTick / 1e9;
  }

  void run(double seconds) {
    const int n = static_cast<int>(seconds * 1e9 / kTick);
    for (int i = 0; i < n && !ex->ended(); ++i) tick(i + static_cast<int>(now / kTick));
  }
};

// ---- the control protocol ----

void protocol_tests() {
  {  // never taken from a holder
    Run r;
    r.start();
    r.holder = "console-1";
    for (int i = 0; i < 400; ++i) r.tick(i);
    check(r.ex->ended(), "held by someone: ended");
    check(r.sink.takes == 0 && r.sink.releases == 0 && r.sink.intents == 0, "held by someone: nothing sent", r.sink.takes, 0);
    check(std::strstr(r.ex->reason(), "console-1") != nullptr, "held by someone: the reason names the holder");
  }
  {  // a latched Stop at the start
    Run r;
    r.start();
    for (int i = 0; i < 100; ++i) {
      r.sink.now = r.now;
      r.ex->on_control_state(r.now, ew::ControlStateIn());
      ew::ControlStateIn cs;
      cs.stopped = true;
      r.ex->on_control_state(r.now, cs);
      r.ex->tick(r.now, r.world.grid);
      r.now += kTick;
    }
    check(r.ex->ended() && r.sink.takes == 0, "a latched Stop: no take", r.sink.takes, 0);
  }
  {  // not granted: ends after take_wait_s, asked once
    Run r;
    r.start();
    r.granted = true;  // the script never grants
    r.run(10);
    check(r.ex->ended(), "not granted: ended");
    check(r.sink.takes == 1, "not granted: asked once", r.sink.takes, 1);
    check(r.sink.intents == 0 && r.sink.releases == 0, "not granted: no Intent, no release");
  }
  {  // granted: Intents every 50 ms, HOME then RELEASE at the end, motion zero
    Run r;
    r.cfg.max_run_s = 20;
    r.start();
    r.run(60);
    check(r.ex->ended(), "a short run ends");
    check(r.sink.takes == 1, "taken once", r.sink.takes, 1);
    check(r.sink.order.size() == 3 && r.sink.order[0] == "take" && r.sink.order[1] == "home" && r.sink.order[2] == "release", "take, home, release in order");
    check(r.sink.lin == 0 && r.sink.ang == 0, "the last Intent is zero motion", r.sink.lin, r.sink.ang);
    check(r.sink.max_gap <= 60000000, "a heartbeat: no gap over 60 ms between Intents", static_cast<double>(r.sink.max_gap) / 1e6, 60);
    check(r.sink.min_gap >= 45000000, "a heartbeat: not faster than every 45 ms", static_cast<double>(r.sink.min_gap) / 1e6, 45);
    check(std::strstr(r.ex->reason(), "time limit") != nullptr, "the time limit ended it");
  }
  {  // control taken by a person: ends at once, nothing sent after, no release
    Run r;
    r.start();
    r.run(5);
    check(r.ex->holding(), "holding after 5 s");
    const int intents_before = r.sink.intents;
    r.holder = "console-human";
    r.send_cs();
    r.tick(1);
    check(r.ex->ended(), "control lost: ended on the next tick");
    check(r.sink.intents == intents_before, "control lost: no Intent after the change was seen", r.sink.intents, intents_before);
    check(r.sink.releases == 0 && r.sink.homes == 0, "control lost: no release, no home");
    check(r.ex->cmd_linear() == 0 && r.ex->cmd_angular() == 0, "control lost: motion zero");
  }
  {  // control released by someone else (free): the same
    Run r;
    r.start();
    r.run(5);
    r.holder = "";
    r.send_cs();
    r.tick(1);
    check(r.ex->ended() && r.sink.releases == 0, "control released under it: ended, no release");
  }
  {  // a Stop event
    Run r;
    r.start();
    r.run(5);
    const int before = r.sink.intents;
    ew::EventIn e;
    std::snprintf(e.code, sizeof e.code, "STOP");
    r.ex->on_event(r.now, e);
    r.tick(1);
    check(r.ex->ended() && r.sink.intents == before && r.sink.releases == 0, "a Stop event: ended at once, nothing sent");
  }
  {  // a latched Stop in ControlState
    Run r;
    r.start();
    r.run(5);
    const int before = r.sink.intents;
    r.send_cs(true);
    r.tick(1);
    check(r.ex->ended() && r.sink.intents == before, "a latched Stop in ControlState: ended at once");
  }
  {  // the distance limit
    Run r;
    r.cfg.max_path_m = 1.0;
    r.start();
    r.run(200);
    check(r.ex->ended() && std::strstr(r.ex->reason(), "distance limit") != nullptr, "the distance limit ends it");
    check(r.plant.path < 1.0 + 0.6, "and it stopped near the limit", r.plant.path, 1.0);
  }
  {  // no pose: motion zero, and the run ends
    Run r;
    r.start();
    r.run(3);
    r.pose_on = false;
    r.run(40);
    check(r.ex->ended(), "no pose: the run ends");
    check(r.sink.lin == 0 && r.sink.ang == 0, "no pose: motion zero");
  }
  {  // no State: motion zero, ends
    Run r;
    r.start();
    r.run(3);
    r.state_on = false;
    r.run(30);
    check(r.ex->ended() && r.sink.lin == 0, "no State: the run ends, motion zero");
  }
}

// ---- driving ----

void explore_room(const char* tag, double mismatch, double stall_left, double stall_right, bool expect_explored) {
  Run r;
  r.plant.mismatch = mismatch;
  r.plant.stall_left = stall_left;
  r.plant.stall_right = stall_right;
  r.cfg.max_run_s = 600;
  r.cfg.max_path_m = 60;
  r.start();
  double max_cross = 0;
  const std::int64_t end = r.now + static_cast<std::int64_t>(500e9);
  int n = 0;
  while (!r.ex->ended() && r.now < end) {
    r.tick(n++);
    if (r.ex->phase() == Explorer::Phase::kDrive && r.ex->last_pose().valid) {
      // the true cross-track error from the line the leg was planned along (in the filter frame = truth here)
      const Leg& l = r.ex->leg();
      const double sx = r.ex->last_pose().x, sy = r.ex->last_pose().y;
      (void)sx;
      (void)sy;
      (void)l;
    }
  }
  std::printf("  %s: %s after %.0f s; legs %llu done %llu, stations %llu, stucks %llu, range stops %llu, abandoned (map) %llu, path %.1f m, revealed %d cells, floor L %.2f R %.2f\n",
              tag, r.ex->reason(), r.sim_s, static_cast<unsigned long long>(r.ex->stats().legs), static_cast<unsigned long long>(r.ex->stats().legs_done),
              static_cast<unsigned long long>(r.ex->stats().stations), static_cast<unsigned long long>(r.ex->stats().stucks),
              static_cast<unsigned long long>(r.ex->stats().range_stops), static_cast<unsigned long long>(r.ex->stats().map_abandons), r.plant.path,
              r.world.revealed, r.ex->pivot_floor(true), r.ex->pivot_floor(false));
  (void)max_cross;
  check(r.ex->ended(), "the room run ends");
  check(!r.plant.touched_wall, "the room run: the body never touched a wall", r.plant.min_wall_gap, 0);
  check(r.plant.min_wall_gap > 0.03, "the room run: stayed at least 3 cm off the walls", r.plant.min_wall_gap, 0.03);
  if (expect_explored) {
    check(r.ex->explored(), "the room is explored (nothing reachable left to see)");
    // the true floor of the room the body can be in: every cell 0.10 m from the walls must have been revealed free
    int missing = 0, total = 0;
    for (double px = 0.15; px <= 2.85; px += 0.05)
      for (double py = 0.15; py <= 2.85; py += 0.05) {
        ++total;
        if (r.world.grid.get(r.world.grid.cell_of(static_cast<float>(px)), r.world.grid.cell_of(static_cast<float>(py))) > -8) ++missing;
      }
    check(missing == 0, "the room run: the whole floor was revealed", missing, 0);
    check(r.sim_s < 400, "the room run: within 400 s", r.sim_s, 400);
    check(r.sink.order.size() >= 3 && r.sink.order[r.sink.order.size() - 1] == "release", "the room run: ends with a release");
  }
}

void leg_hold_test() {
  // A leg of 1.0 m with the 8 % mismatch and the right curve: the true body stays near the line.
  Run r;
  r.plant.mismatch = 0.08;
  r.plant.x = 0.5;
  r.plant.y = 1.5;
  r.plant.th = 0.0;
  r.cfg.leg_max_m = 1.0;
  r.start();
  // follow the first leg: record the cross-track error of the true body from the line start -> end
  double sx = 0, sy = 0, ux = 0, uy = 0, len = 0;
  bool have = false;
  double worst = 0, end_err = 0;
  int n = 0;
  const std::int64_t end = r.now + static_cast<std::int64_t>(60e9);
  while (!r.ex->ended() && r.now < end) {
    r.tick(n++);
    if (r.ex->phase() == Explorer::Phase::kTurn && !have && r.ex->stats().legs >= 1) {
      sx = r.plant.x;
      sy = r.plant.y;
      const Leg& l = r.ex->leg();
      len = std::hypot(l.x - sx, l.y - sy);
      ux = (l.x - sx) / len;
      uy = (l.y - sy) / len;
      have = true;
    }
    if (have && r.ex->phase() == Explorer::Phase::kDrive) {
      const double px = r.plant.x - sx, py = r.plant.y - sy;
      const double cross = ux * py - uy * px;
      worst = std::max(worst, std::fabs(cross));
    }
    if (have && r.ex->stats().legs_done >= 1) {
      const double px = r.plant.x - sx, py = r.plant.y - sy;
      end_err = std::hypot(px - ux * len, py - uy * len);
      break;
    }
  }
  check(have && r.ex->stats().legs_done >= 1, "a leg was driven to its end with the mismatch");
  check(worst < 0.15, "the leg is held: cross-track under 0.15 m with the 8 % mismatch and the curve", worst, 0.15);
  check(end_err < 0.15, "the leg ends within 0.15 m of its end", end_err, 0.15);
  std::printf("  leg hold (8 %% mismatch, curve right): leg %.2f m, worst cross-track %.3f m, end error %.3f m\n", len, worst, end_err);
}

void stuck_test() {
  Run r;
  r.cfg.max_run_s = 300;
  r.plant.kerbs.push_back(Seg{1.4, 0.2, 1.4, 2.0});  // across the room's middle, short of the top: the way round is open
  r.start();
  int stuck_episodes = 0;
  bool was = false;
  int n = 0;
  const std::int64_t end = r.now + static_cast<std::int64_t>(300e9);
  double max_x_through = 0, prev_x = r.plant.x;
  while (!r.ex->ended() && r.now < end) {
    r.tick(n++);
    const bool s = (r.plant.flags & kFlagStuck) != 0;
    if (s && !was) ++stuck_episodes;
    was = s;
    if (r.plant.y < 1.9 && r.plant.y > 0.3 && prev_x < 1.4 && r.plant.x >= 1.4) max_x_through = 9;  // across the kerb, not round its end
    prev_x = r.plant.x;
  }
  std::printf("  kerb: %d STUCK episodes, %zu no-go marks, path %.1f m, %s\n", stuck_episodes, r.ex->nogo_count(), r.plant.path, r.ex->reason());
  check(stuck_episodes >= 1, "the kerb raised STUCK", stuck_episodes, 1);
  check(r.ex->nogo_count() >= 1, "STUCK marked cells not to be retried", static_cast<double>(r.ex->nogo_count()), 1);
  check(stuck_episodes <= 3, "and the same way was not tried again and again", stuck_episodes, 3);
  check(r.plant.max_x_reached < 1e9, "ran");
  check(max_x_through == 0, "the body did not get across the kerb (it went round its end)", max_x_through, 0);
  check(r.sink.logged("STUCK"), "STUCK was logged");
}

void pole_test() {
  Run r;
  r.cfg.max_run_s = 200;
  r.plant.poles.push_back(Seg{1.6, 0.5, 1.6, 2.5});  // a bookcase: seen by the sonar, not by the map
  r.start();
  r.run(200);
  std::printf("  pole: min gap %.3f m, range stops %llu, %s\n", r.plant.min_wall_gap, static_cast<unsigned long long>(r.ex->stats().range_stops), r.ex->reason());
  check(!r.plant.touched_wall, "the sonar stopped it before the pole", r.plant.min_wall_gap, 0);
  check(r.ex->stats().range_stops >= 1 || r.plant.max_x_reached < 1.4, "the pole stopped a leg by the sonar (or it never went there)");
}

void lost_test() {
  Run r;
  r.start();
  r.run(12);  // driving by now
  r.force_flags = kFlagVisionLost;
  int n = 100000;
  bool saw_station = false;
  const std::int64_t end = r.now + static_cast<std::int64_t>(60e9);
  const std::uint64_t st0 = r.ex->stats().stations;
  const std::int64_t end2 = r.now + static_cast<std::int64_t>(400e9);
  (void)end;
  while (!r.ex->ended() && r.now < end2) {
    r.tick(n++);
    if (r.ex->stats().stations > st0) saw_station = true;
  }
  check(saw_station, "VISION_LOST: stop and sweep");
  check(r.ex->stats().lost_stops >= 1, "VISION_LOST counted");
  check(r.ex->ended() && std::strstr(r.ex->reason(), "lost") != nullptr, "VISION_LOST that does not clear ends the run");
  check(r.sink.lin == 0 && r.sink.ang == 0, "motion zero at the end");
  check(r.sink.logged("sweeping the head again"), "it looked around with the head again before giving up");
  check(!r.sink.logged("on the wheels"), "and, by default, it did not drive on the wheels alone");
}

void blind_option_test() {
  // The option for the twin's blank wall: --explore-blind N goes on at the creep for N legs.
  Run r;
  r.cfg.max_blind_legs = 2;
  r.start();
  r.run(12);
  r.force_flags = kFlagVisionLost;
  int n = 100000;
  const std::int64_t end = r.now + static_cast<std::int64_t>(400e9);
  while (!r.ex->ended() && r.now < end) r.tick(n++);
  check(r.sink.logged("on the wheels"), "with max_blind_legs it goes on, on the wheels");
  check(r.ex->ended() && std::strstr(r.ex->reason(), "lost") != nullptr, "and ends after the legs are used");
}

void pivot_floor_test() {
  // The carpet: the left pivot does not turn below PWM 76 (level 0.507), the right below 70 (0.467).
  Run r;
  r.plant.stall_left = 76;
  r.plant.stall_right = 70;
  r.cfg.max_run_s = 200;
  r.start();
  r.run(200);
  std::printf("  pivots with a stall floor (L 76, R 70): floor left %.2f right %.2f, %s\n", r.ex->pivot_floor(true), r.ex->pivot_floor(false), r.ex->reason());
  check(r.ex->pivot_floor(true) > 0.40 + 1e-9, "the left pivot level rose above the start", r.ex->pivot_floor(true), 0.40);
  check(r.ex->stats().legs_done >= 3, "legs were driven with the stall floor", static_cast<double>(r.ex->stats().legs_done), 3);
  check(r.ex->pivot_floor(true) <= 0.55 + 1e-9 && r.ex->pivot_floor(false) <= 0.55 + 1e-9, "no pivot level over the cap 0.55");
  check(r.ex->pivot_floor(false) <= r.ex->pivot_floor(true) + 1e-9, "the easier direction needed no more than the harder one");
  double lo = 1.0;
  for (const auto& l : r.sink.log_lines) (void)l;
  (void)lo;
}

}  // namespace

int main() {
  protocol_tests();
  explore_room("a room, no mismatch", 0.0, 0, 0, true);
  explore_room("a room, 8 % mismatch and a curve right", 0.08, 0, 0, true);
  explore_room("a room, pivots with a stall floor", 0.0, 72, 66, true);
  leg_hold_test();
  stuck_test();
  pole_test();
  lost_test();
  blind_option_test();
  pivot_floor_test();
  if (failures == 0) std::printf("test_explorer: ok\n");
  return failures == 0 ? 0 : 1;
}
