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
// sonar before contact; LOST -> stop and sweep, and the run ends when it does not clear; a stale pose or State zeroes motion;
// off-limits rectangles the operator fenced before the run: the good and the bad of their text, a frontier inside one is never gone
// for and the track never enters it, and a rover started inside one leaves by the shortest way, says so once and keeps out.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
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
  std::int64_t max_gap = 0, min_gap = INT64_MAX;
  void take() override { ++takes; order.push_back("take"); }
  void release() override { ++releases; order.push_back("release"); }
  void home() override { ++homes; order.push_back("home"); }
  double max_level = 0, max_pivot_level = 0;  // the largest mean level and pivot level that went out
  void intent(double l, double a, double p) override {
    ++intents;
    lin = l;
    ang = a;
    pan = p;
    if (std::fabs(l) > max_level) max_level = std::fabs(l);
    if (l == 0 && std::fabs(a) > max_pivot_level) max_pivot_level = std::fabs(a);
    if (last_intent_t != 0) {
      const std::int64_t g = now - last_intent_t;
      if (g > max_gap) max_gap = g;
      if (g < min_gap) min_gap = g;
    }
    last_intent_t = now;
  }
  void log(const char* s) override { log_lines.push_back(s); }
  // the explore director's offers and the decisions (rover-bot#148)
  std::vector<ExploreOffer> offers;
  std::vector<ChoiceRecord> decisions;
  std::vector<std::int64_t> offer_at;
  void offer(const ExploreOffer& o) override {
    offers.push_back(o);
    offer_at.push_back(now);
  }
  void decided(const ChoiceRecord& r) override { decisions.push_back(r); }
  int stuck_marks = 0, pivot_marks = 0;
  void stuck_mark(double, double, double, bool pivot) override {
    ++stuck_marks;
    if (pivot) ++pivot_marks;
  }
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
  double stall_fwd = 0;                    // PWM under which a wheel does not turn driving straight (carpet: 0 = none); the filter says STUCK
                                           // after stuck_after_s of the wheels driven and the body still, as the real one does (0.75 s)
  double stuck_after_s = 0.75;
  int pin_rev = 0;  // see step()
  double still_drive_s = 0;
  double stall_s_total = 0, stall_s_max = 0, stall_run = 0;  // driven and still (a stall), seconds, in total, the longest, the current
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
      if (pwm == 0 || std::fabs(pwm) < std::max(stall, stall_fwd)) return 0.0;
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
    // Pinned against something behind or beside it (the push stop's recording: a back-off of 0.7 cm): 1 = a straight reverse does not move it, one with a
    // bias on a wheel (an angular command of 0.08 or more) does; 2 = nothing frees it in reverse.
    if (pin_rev != 0 && v < 0 && (pin_rev == 2 || std::fabs(cmd_ang) < 0.08)) {
      v = 0.0;
      if (pin_rev == 2) w = 0.0;
    }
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
    // the wheels driven (any way) and the body not moving: a stall; the filter calls it STUCK after stuck_after_s
    const bool driven = !timed_out && (std::fabs(cmd_lin) > 0.05 || std::fabs(cmd_ang) > 0.05);
    if (driven && std::fabs(v) < 0.005 && std::fabs(w) < 0.01 && !(cmd_lin == 0 && std::fabs(cmd_ang) < 0.3)) {
      still_drive_s += dt;
      stall_run += dt;
      stall_s_total += dt;
      if (stall_run > stall_s_max) stall_s_max = stall_run;
      if (stall_fwd > 0 && cmd_lin > 0.2 && still_drive_s > stuck_after_s) flags |= kFlagStuck;
    } else {
      still_drive_s = 0;
      stall_run = 0;
    }
    if (!driving_fwd && std::fabs(v) < 1e-6) {
      since_forward += dt;
    }
    if ((flags & kFlagStuck) && (cmd_lin < 0 || !driving_fwd || std::fabs(v) > 0.02)) flags &= ~static_cast<std::uint32_t>(kFlagStuck);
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
  bool gyro_ok = true;        // the pose frames say the gyro is there
  std::uint64_t tilt_trips = 0;  // what the tilt watch says (tilt_watch.hpp): the trips so far; force_flags carries kFlagTilted while it holds
  std::function<bool(double)> track;  // whether the camera has something to track looking to this heading (unset: the frames do not say)
  double pan_before = 0;
  std::string holder = "";
  bool granted = false;
  double sim_s = 0;
  double max_cross = 0;      // true cross-track error from the leg's line, in the leg's drive phase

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
      p.gyro_valid = gyro_ok;
      p.tilt_trips = tilt_trips;
      p.tilt_deg = tilt_trips != 0 ? 14.0 : 0.0;
      p.tilt_roll_right_deg = p.tilt_deg;
      if (track) {  // what the picture has in it where the head looks, whether or not the body moves
        p.view_known = true;
        p.far_turn = p.floor_fit = track(plant.th + plant.pan * kPi / 180.0);
        p.pan_deg = plant.pan;
        p.pan_change_deg = plant.pan - pan_before;
        pan_before = plant.pan;
      }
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

// rover-bot#193: a hall (the stand-in's room is 8 m long, 3 m wide) is longer than the box of the other tests: with a box (the default
// -0.2..3.2) the run ends at the box's edge; with no box (has_box = false) the planner and the frontier search cover the whole map, which
// grows as the rover reveals it, and the run goes to the end of the hall and explores it all.
void no_box_hall_test() {
  for (int boxed = 1; boxed >= 0; --boxed) {
    Run r;
    r.plant.room_x1 = 8.0;
    r.cfg.max_run_s = 900;
    r.cfg.max_path_m = 120;
    r.cfg.has_box = boxed == 1;
    r.start();
    const std::int64_t end = r.now + static_cast<std::int64_t>(900e9);
    int n = 0;
    while (!r.ex->ended() && r.now < end) r.tick(n++);
    std::printf("  a hall 8 x 3 m, %s: %s after %.0f s; furthest x %.2f m, path %.1f m\n", boxed ? "with the 3.4 m box" : "no box", r.ex->reason(), r.sim_s,
                r.plant.max_x_reached, r.plant.path);
    check(r.ex->ended() && !r.plant.touched_wall, "the hall run ends and touches no wall");
    if (boxed) {
      check(r.plant.max_x_reached < 3.3, "with a box: the rover stays inside it", r.plant.max_x_reached, 3.3);
    } else {
      check(r.plant.max_x_reached > 6.5, "no box: the rover went past where the old box ended, to the end of the hall", r.plant.max_x_reached, 6.5);
      check(r.ex->explored(), "no box: the whole hall is explored");
    }
  }
}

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
  check(stuck_episodes >= 1 || r.ex->stats().hit_legs >= 1, "the kerb raised STUCK, or the hit rule (moving, then still) ended the leg first", stuck_episodes, 1);
  check(r.ex->nogo_count() >= 1, "STUCK marked cells not to be retried", static_cast<double>(r.ex->nogo_count()), 1);
  check(stuck_episodes <= 3, "and the same way was not tried again and again", stuck_episodes, 3);
  check(r.plant.max_x_reached < 1e9, "ran");
  check(max_x_through == 0, "the body did not get across the kerb (it went round its end)", max_x_through, 0);
  check(r.sink.logged("STUCK") || r.sink.logged("hit something"), "STUCK (or the hit rule: moving, then still) was logged");
  check(r.ex->stats().hit_legs + r.ex->stats().stucks >= 1, "a leg ended on the kerb (the hit rule or STUCK)");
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

// The revisit rule (explorer.hpp try_revisit): UNCERTAIN -> go back to a place already swept, sweep, and on when the pose is corrected; a bounded
// number of trips, then the run goes on as it did; off (revisit_tries 0) it does nothing.
void revisit_test() {
  {  // corrected on arrival: the trip clears it and the room is still explored
    Run r;
    r.cfg.revisit_tries = 2;
    r.start();
    r.run(60);
    check(r.ex->stats().stations >= 3, "there are places swept to go back to", static_cast<double>(r.ex->stats().stations), 3);
    r.force_flags = kFlagUncertain;
    int n = 200000;
    const std::int64_t end = r.now + static_cast<std::int64_t>(200e9);
    while (!r.ex->ended() && r.now < end && r.ex->stats().revisit_arrivals == 0) r.tick(n++);
    check(r.ex->stats().revisit_trips == 1, "UNCERTAIN: one trip to an earlier place", static_cast<double>(r.ex->stats().revisit_trips), 1);
    check(r.ex->stats().revisit_arrivals >= 1, "the trip arrived and swept", static_cast<double>(r.ex->stats().revisit_arrivals), 1);
    check(r.sink.logged("going back"), "and said so");
    r.force_flags = 0;  // the fix came
    const std::uint64_t legs0 = r.ex->stats().legs;
    while (!r.ex->ended() && r.now < end && r.ex->stats().legs < legs0 + 2) r.tick(n++);
    check(r.ex->stats().revisit_cleared >= 1, "corrected: counted as cleared", static_cast<double>(r.ex->stats().revisit_cleared), 1);
    check(r.ex->stats().revisit_trips == 1, "corrected: no further trip", static_cast<double>(r.ex->stats().revisit_trips), 1);
    check(!r.ex->ended(), "and the run goes on");
    check(!r.plant.touched_wall, "without touching a wall");
  }
  {  // never corrected: at most revisit_tries trips, then the run goes on to the frontiers (and does not end for it)
    Run r;
    r.cfg.revisit_tries = 2;
    r.start();
    r.run(60);
    r.force_flags = kFlagUncertain;
    int n = 300000;
    const std::int64_t end = r.now + static_cast<std::int64_t>(300e9);
    while (!r.ex->ended() && r.now < end) r.tick(n++);
    std::printf("  revisit, never corrected: %llu trips, %llu arrivals, %s\n", static_cast<unsigned long long>(r.ex->stats().revisit_trips),
                static_cast<unsigned long long>(r.ex->stats().revisit_arrivals), r.ex->ended() ? r.ex->reason() : "still running");
    check(r.ex->stats().revisit_trips <= 2, "the trips are bounded", static_cast<double>(r.ex->stats().revisit_trips), 2);
    check(r.ex->stats().revisit_trips >= 1, "and there was at least one");
    check(!r.ex->ended() || std::strstr(r.ex->reason(), "lost") == nullptr, "an UNCERTAIN pose that stays so does not end the run as a lost one");
  }
  {  // off by default
    Run r;
    r.start();
    r.run(60);
    r.force_flags = kFlagUncertain;
    int n = 400000;
    const std::int64_t end = r.now + static_cast<std::int64_t>(100e9);
    while (!r.ex->ended() && r.now < end) r.tick(n++);
    check(r.ex->stats().revisit_trips == 0, "off: no trips", static_cast<double>(r.ex->stats().revisit_trips), 0);
  }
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

// The hub's gaps, scripted in simulated time (no luck): the gyro is away `away_s` out of every `period_s` of the run's clock, from `from_s`.
struct GapScript {
  double from_s = 0, period_s = 1.0, away_s = 0.3;
  bool away(double t) const { return t >= from_s && std::fmod(t - from_s, period_s) < away_s; }
};

// Ticks until the run ends or `seconds` pass, the gyro following the script; returns the path moved while the gyro was away (m).
double run_with_gaps(Run& r, const GapScript& g, double seconds) {
  int n = 100000;
  const std::int64_t end = r.now + static_cast<std::int64_t>(seconds * 1e9);
  double moved_away = 0;
  while (!r.ex->ended() && r.now < end) {
    r.gyro_ok = !g.away(r.sim_s);
    const double p0 = r.plant.path;
    r.tick(n++);
    if (!r.gyro_ok) moved_away += r.plant.path - p0;
  }
  return moved_away;
}

// Ticks until the explorer is sending a motion command (a leg, a pivot or a back-off), at most `limit_s`.
bool run_to_motion(Run& r, double limit_s = 60) {
  int n = 300000;
  const std::int64_t end = r.now + static_cast<std::int64_t>(limit_s * 1e9);
  while (!r.ex->ended() && r.now < end) {
    r.tick(n++);
    if (r.sink.lin != 0 || r.sink.ang != 0) return true;
  }
  return false;
}

void gyro_hold_test() {
  {  // the gyro goes away while it drives: the wheels are zero until it is back, then it drives on
    Run r;
    r.start();
    r.run(14);
    check(run_to_motion(r) && r.plant.path > 0.05, "it was driving", r.plant.path, 0.05);
    r.gyro_ok = false;
    r.run(0.4);  // the zero reaches the wheels (the plant holds a command 0.3 s)
    const double p0 = r.plant.path;
    r.run(3.0);
    check(r.plant.path - p0 < 0.005 && !r.ex->ended(), "the gyro away: the wheels are held", r.plant.path - p0, 0.005);
    check(r.sink.lin == 0 && r.sink.ang == 0 && r.ex->gyro_holding(), "and it says it holds them");
    r.gyro_ok = true;
    r.run(4.0);
    check(r.ex->stats().gyro_holds >= 1 && !r.ex->gyro_holding(), "the gyro back: it lets go");
    check(r.plant.path - p0 > 0.05 || r.ex->phase() == Explorer::Phase::kSweep, "and goes on (or is at a station)", r.plant.path - p0, 0.05);
  }
  {  // a train of gaps of 0.3 s every second (what the real hub does at motor power, a quarter of it): it holds each time, never moves on the
     // gyro's absence beyond the frames it takes to notice, and still explores the room
    Run r;
    r.cfg.max_run_s = 1500;
    r.cfg.max_path_m = 80;
    GapScript g;
    g.from_s = 5;
    r.start();
    const double moved = run_with_gaps(r, g, 1200);
    std::printf("  gaps 0.3/1.0 s: %s after %.0f s; holds %llu (%.0f s), path %.1f m, moved with the gyro away %.3f m\n", r.ex->reason(), r.sim_s,
                static_cast<unsigned long long>(r.ex->stats().gyro_holds), r.ex->stats().gyro_hold_s, r.plant.path, moved);
    check(r.ex->explored(), "gaps of 0.3 s every second: the room is still explored");
    check(r.ex->stats().gyro_holds > 20, "it held the wheels many times", static_cast<double>(r.ex->stats().gyro_holds), 20);
    check(!r.plant.touched_wall, "and touched nothing");
    // what it needs to notice: a pose frame (65 ms) and an Intent (50 ms) at the creep to cruise: about a centimetre a time
    check(moved < 0.012 * static_cast<double>(r.ex->stats().gyro_holds), "the body moved about a centimetre per hold while the gyro was away", moved,
          0.012 * static_cast<double>(r.ex->stats().gyro_holds));
  }
  {  // without the gate (gyro_hold off) the same gaps are driven through
    Run r;
    r.cfg.gyro_hold = false;
    r.cfg.max_run_s = 1500;
    GapScript g;
    g.from_s = 5;
    r.start();
    const double moved = run_with_gaps(r, g, 1200);
    check(r.ex->stats().gyro_holds == 0 && moved > 0.2 * r.plant.path, "gyro_hold off: it drives through the gaps", moved, 0.2 * r.plant.path);
  }
  {  // no gyro at all (no IMU, the twin's plain runs): nothing to wait for, it explores as it did before
    Run r;
    r.gyro_ok = false;
    r.cfg.max_run_s = 600;
    r.start();
    int n = 500000;
    const std::int64_t end = r.now + static_cast<std::int64_t>(500e9);
    while (!r.ex->ended() && r.now < end) r.tick(n++);
    check(r.ex->explored() && r.ex->stats().gyro_holds == 0, "a gyro that was never there: no holds, the room is explored");
  }
  {  // the gyro never comes back: it waits gyro_wait_s at rest and ends the run, saying why
    Run r;
    r.start();
    r.run(14);
    run_to_motion(r);
    r.gyro_ok = false;
    const std::int64_t t0 = r.now;
    int n = 200000;
    while (!r.ex->ended() && r.now < t0 + static_cast<std::int64_t>(30e9)) r.tick(n++);
    check(r.ex->ended() && std::strstr(r.ex->reason(), "gyro did not come back") != nullptr, "the gyro never back: the run ends, saying so");
    const double waited = static_cast<double>(r.now - t0) / 1e9;
    check(waited > r.cfg.gyro_wait_s && waited < r.cfg.gyro_wait_s + 6, "after about gyro_wait_s", waited, r.cfg.gyro_wait_s);
    check(r.sink.lin == 0 && r.sink.ang == 0, "motion zero at the end");
  }
  {  // the hub is away nearly all of the time (0.9 s of every second): it ends on the share, saying how much
    Run r;
    GapScript g;
    g.from_s = 5;
    g.period_s = 1.0;
    g.away_s = 0.93;
    r.cfg.gyro_wait_s = 20;
    r.start();
    run_with_gaps(r, g, 400);
    check(r.ex->ended() && std::strstr(r.ex->reason(), "gyro was away") != nullptr, "the gyro away over 85 % of the driving: the run ends, saying so");
    check(r.sink.logged("not exploring on this pose") || std::strstr(r.ex->reason(), "not exploring on this pose") != nullptr, "with its reason");
  }
  {  // and a hub away half of the time does not end it
    Run r;
    GapScript g;
    g.from_s = 5;
    g.period_s = 1.0;
    g.away_s = 0.5;
    r.start();
    run_with_gaps(r, g, 400);
    check(!(r.ex->ended() && std::strstr(r.ex->reason(), "gyro") != nullptr), "the gyro away half of the time: not a reason to end");
  }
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
  check(r.sink.max_pivot_level <= 0.55 + 1e-6, "no pivot level went out over the cap", r.sink.max_pivot_level, 0.55);
  // the left pivot needs 76 PWM (0.507): the floor learned for it is a ladder step that moved the plant, so at least 0.507
  check(r.ex->pivot_floor(true) >= 0.45, "the left floor is what moved it", r.ex->pivot_floor(true), 0.45);
}

// The planner's soft cost from the stuck and surface layers: a mark makes a way dearer, never impossible (a corridor with a saturated mark across
// it is still planned through), a second lane without a mark is preferred to the marked one, and known-good floor is cheaper than floor nobody has
// driven on.
void layer_cost_test() {
  GridPlanner gp(80, 80, 32, 4096);
  const PlanParams pp;
  auto room = [&](rover::TileGrid* g, bool partition) {
    for (int cy = -4; cy < 45; ++cy)
      for (int cx = -4; cx < 64; ++cx) {
        const bool inside = cx >= 0 && cx < 60 && cy >= 0 && cy < 40;
        const bool wall_cell = !inside && cx < 60 && cx >= -4;  // the east side stays unknown
        if (inside) g->add(cx, cy, -30);
        else if (wall_cell) g->add(cx, cy, 30);
      }
    if (partition)  // x 1.0 to 2.0 m, y 0.95 to 1.05 m: two lanes
      for (int cx = 20; cx < 40; ++cx)
        for (int cy = 19; cy <= 20; ++cy) g->add(cx, cy, 60);
  };
  CellRect rect;
  rect.min_cx = 0;
  rect.min_cy = 0;
  rect.max_cx = 59;
  rect.max_cy = 39;
  {  // one corridor: a saturated mark across it
    rover::TileGrid g(0.05f, 64), stuck(0.05f, 64);
    room(&g, false);
    GridPlanner::Status s0 = gp.plan(g, rect, 0.3, 1.0, pp, nullptr, 0, nullptr, 0);
    const std::int32_t c0 = gp.goal_cost();
    for (int cx = 28; cx < 32; ++cx)
      for (int cy = 0; cy < 40; ++cy) stuck.add(cx, cy, 127);
    gp.set_layers(nullptr, &stuck);
    GridPlanner::Status s1 = gp.plan(g, rect, 0.3, 1.0, pp, nullptr, 0, nullptr, 0);
    const std::int32_t c1 = gp.goal_cost();
    gp.set_layers(nullptr, nullptr);
    check(s0 == GridPlanner::kOk && s1 == GridPlanner::kOk, "a corridor with a saturated stuck mark across it is still planned through", s1, 0);
    check(c1 > c0 + 4 * pp.stuck_cost_max - 20 && c1 <= c0 + 4 * pp.stuck_cost_max + 20, "and the mark costs its band's cells, capped, no more",
          static_cast<double>(c1 - c0), 4.0 * pp.stuck_cost_max);
  }
  {  // two lanes: the one with the mark is avoided
    rover::TileGrid g(0.05f, 64), stuck(0.05f, 64);
    room(&g, true);
    gp.plan(g, rect, 0.3, 1.0, pp, nullptr, 0, nullptr, 0);
    Leg plain_leg;
    check(gp.leg(0.3, 1.0, 1.0, &plain_leg), "a leg is found with no marks");
    for (int cx = 24; cx < 28; ++cx)
      for (int cy = 14; cy < 19; ++cy) stuck.add(cx, cy, 127);  // the south lane
    gp.set_layers(nullptr, &stuck);
    gp.plan(g, rect, 0.3, 1.0, pp, nullptr, 0, nullptr, 0);
    Leg marked_leg;
    check(gp.leg(0.3, 1.0, 1.0, &marked_leg), "a leg is found with the south lane marked");
    gp.set_layers(nullptr, nullptr);
    check(marked_leg.y >= 1.0 - 1e-9, "the marked south lane is avoided: the leg goes north", marked_leg.y, 1.0);
  }
  {  // surface: known-good floor costs less than floor not driven on, worst grip costs most
    rover::TileGrid g(0.05f, 64), good(0.05f, 64), poor(0.05f, 64);
    room(&g, false);
    for (int cx = 0; cx < 60; ++cx)
      for (int cy = 0; cy < 40; ++cy) {
        good.add(cx, cy, 127);
        poor.add(cx, cy, 1);
      }
    gp.plan(g, rect, 0.3, 1.0, pp, nullptr, 0, nullptr, 0);
    const std::int32_t c_none = gp.goal_cost();
    gp.set_layers(&good, nullptr);
    gp.plan(g, rect, 0.3, 1.0, pp, nullptr, 0, nullptr, 0);
    const std::int32_t c_good = gp.goal_cost();
    gp.set_layers(&poor, nullptr);
    gp.plan(g, rect, 0.3, 1.0, pp, nullptr, 0, nullptr, 0);
    const std::int32_t c_poor = gp.goal_cost();
    rover::TileGrid empty(0.05f, 64);
    gp.set_layers(&empty, nullptr);
    gp.plan(g, rect, 0.3, 1.0, pp, nullptr, 0, nullptr, 0);
    const std::int32_t c_unknown = gp.goal_cost();
    gp.set_layers(nullptr, nullptr);
    check(c_good == c_none, "the best grip costs nothing extra", c_good, c_none);
    check(c_good < c_unknown && c_unknown < c_poor, "known good floor is cheaper than floor not driven on, and that than poor grip", c_unknown, c_poor);
  }
}

// Carpet: driving straight does not move the rover below PWM 75 (level 0.5), and the filter calls that STUCK after 0.75 s, as it does on
// the real floor. The explorer asks for 0.40 to 0.52 at the creep; the breakaway controller raises it, the leg goes on, and STUCK is not
// the end of the leg (it is not at the cap). The rover is not left standing: each stall is short. The floor it learned is saved by floors().
void carpet_breakaway_test() {
  Run r;
  r.plant.stall_fwd = 75;
  r.cfg.max_run_s = 400;
  r.cfg.max_path_m = 60;
  r.start();
  r.run(400);
  float f[4];
  r.ex->floors(f);
  std::printf("  carpet (straight stalls below PWM 75): %s after %.0f s, legs done %llu, stucks %llu, breakaways %llu, stalls %.1f s in all, longest %.2f s, "
              "floors fwd %.2f rev %.2f left %.2f right %.2f, highest level %.3f\n",
              r.ex->reason(), r.sim_s, static_cast<unsigned long long>(r.ex->stats().legs_done), static_cast<unsigned long long>(r.ex->stats().stucks),
              static_cast<unsigned long long>(r.ex->stats().breakaways), r.plant.stall_s_total, r.plant.stall_s_max, static_cast<double>(f[0]),
              static_cast<double>(f[1]), static_cast<double>(f[2]), static_cast<double>(f[3]), r.sink.max_level);
  check(r.ex->stats().breakaways >= 1, "the level was raised until the rover moved", static_cast<double>(r.ex->stats().breakaways), 1);
  check(r.ex->stats().stucks == 0, "and STUCK, at a level below the cap, did not end a leg", static_cast<double>(r.ex->stats().stucks), 0);
  check(r.ex->stats().legs_done >= 3, "legs were driven on the carpet", static_cast<double>(r.ex->stats().legs_done), 3);
  // (it sinks by 0.02 at each start that moves at once and rises again when that is too low: a saw of about 0.48 to 0.52 around 0.50)
  check(f[0] >= 0.46 && f[0] <= 0.7334, "the forward floor is about the level that moved it (0.50) and under the cap", static_cast<double>(f[0]), 0.5);
  check(r.sink.max_level <= 0.7334, "no level went out over the forward cap", r.sink.max_level, 0.7334);
  check(r.plant.stall_s_max < 2.0, "no stall lasted two seconds", r.plant.stall_s_max, 2.0);
}

// The same carpet, with a start from the floor of the last run: no stall at all at the first drive.
void floors_restored_test() {
  Run r;
  r.plant.stall_fwd = 75;
  r.cfg.max_run_s = 60;
  r.start();
  const float in[4] = {0.52f, 0.52f, 0.5f, 0.5f};
  r.ex->set_floors(in);
  r.run(60);
  check(r.ex->stats().legs >= 1, "a run started from saved floors drove", static_cast<double>(r.ex->stats().legs), 1);
  check(r.plant.stall_s_max < 0.5, "from a floor that moves it there is no stall at the start of a drive", r.plant.stall_s_max, 0.5);
  float f[4];
  r.ex->floors(f);
  check(f[0] >= 0.46 && f[2] >= 0.45, "the floors stayed near what was restored", static_cast<double>(f[0]), 0.46);
}

// Pivots need more than the cap allows (the left one needs PWM 95, level 0.63, the cap is 0.55): the pivot is tried up to the cap, no
// further, is called blocked, and the leg ends as a STUCK one does: backed off, marked, and the run goes on (or ends) without ever
// sending a pivot level over the cap.
void blocked_pivot_test() {
  Run r;
  r.plant.stall_left = 95;  // both wheels: a pivot with one wheel stalled still turns, at half the rate
  r.plant.stall_right = 95;
  r.cfg.max_run_s = 120;
  r.start();
  r.run(120);
  std::printf("  a pivot that needs more than the cap: %s, pivot stalls %llu, blocked legs %llu, marks %d (pivot %d), highest pivot level %.3f\n", r.ex->reason(),
              static_cast<unsigned long long>(r.ex->stats().pivot_stalls), static_cast<unsigned long long>(r.ex->stats().blocked_legs), r.sink.stuck_marks,
              r.sink.pivot_marks, r.sink.max_pivot_level);
  check(r.ex->stats().pivot_stalls >= 1, "a pivot the cap cannot turn is called blocked", static_cast<double>(r.ex->stats().pivot_stalls), 1);
  check(r.sink.pivot_marks >= 1, "and marked in the stuck layer", r.sink.pivot_marks, 1);
  check(r.sink.max_pivot_level <= 0.55 + 1e-6, "no pivot level over the cap went out", r.sink.max_pivot_level, 0.55);
  check(r.sink.max_pivot_level >= 0.55 - 1e-6, "but the pivot was tried at the cap", r.sink.max_pivot_level, 0.55);
  check(r.sink.logged("pivot blocked"), "the blocked pivot was logged");
}

// A low board that stops the rover (the sonar does not see it): the level rises while it pushes, STUCK at the cap (or blocked) ends the leg,
// the strip ahead is marked, and the way is not tried again.
void board_test() {
  Run r;
  r.cfg.max_run_s = 300;
  r.plant.kerbs.push_back(Seg{1.4, 0.2, 1.4, 2.0});
  r.start();
  r.run(300);
  std::printf("  board: marks %d, stucks %llu, blocked legs %llu, highest level %.3f, longest stall %.2f s\n", r.sink.stuck_marks,
              static_cast<unsigned long long>(r.ex->stats().stucks), static_cast<unsigned long long>(r.ex->stats().blocked_legs), r.sink.max_level,
              r.plant.stall_s_max);
  check(r.sink.stuck_marks >= 1, "the board was marked in the stuck layer", r.sink.stuck_marks, 1);
  check(r.sink.max_level <= 0.7334, "pushing the board never went over the cap", r.sink.max_level, 0.7334);
  check(r.ex->stats().stucks <= 3, "the same board was not tried again and again", static_cast<double>(r.ex->stats().stucks), 3);
  check(r.plant.stall_s_max < 4.5, "the push against the board ended within the backstop", r.plant.stall_s_max, 4.5);
}

// ---- off-limits rectangles the operator fenced before the run (ExploreConfig::off_limits: --off-limits, slam_off_limits) ----

// The operator's text: good values, none, and each kind of a bad one. A text that is refused leaves the list as it was.
void off_limits_parse_test() {
  OffLimits off;
  char why[200] = "";
  const auto ok = [&](const char* text) { return parse_off_limits(text, &off, why, sizeof why); };
  check(ok("") && off.size() == 0, "off-limits text: empty is none");
  check(ok("1.2,-0.5,2.0,0.4;-0.3,0.8,0.5,1.5") && off.size() == 2 && off.at(0).x0 == 1.2 && off.at(0).y0 == -0.5 && off.at(0).x1 == 2.0 &&
            off.at(0).y1 == 0.4 && off.at(1).x0 == -0.3 && off.at(1).y0 == 0.8 && off.at(1).x1 == 0.5 && off.at(1).y1 == 1.5,
        "off-limits text: two rectangles, as written");
  check(ok("1.2,-0.5,2.0,0.4;") && off.size() == 1 && off.at(0).x1 == 2.0, "off-limits text: a trailing semicolon is allowed");
  check(ok("1.2,-0.5,2.0,0.4; -0.3,0.8,0.5,1.5") && off.size() == 2, "off-limits text: white space before a number is allowed");
  check(ok("2.0,0.4,1.2,-0.5") && off.size() == 1 && off.at(0).x0 == 1.2 && off.at(0).y0 == -0.5 && off.at(0).x1 == 2.0 && off.at(0).y1 == 0.4,
        "off-limits text: x0 > x1 is swapped into order, as OffLimits::add does");
  check(ok("3.0,1.5,0.5,0.5") && off.size() == 1 && off.at(0).x0 == 0.5 && off.at(0).y0 == 0.5 && off.at(0).x1 == 3.0 && off.at(0).y1 == 1.5,
        "off-limits text: both corners swapped");
  check(ok("0,0,0.02,1") && off.size() == 1, "off-limits text: a side of exactly 0.02 m");
  std::string sixty_four;
  for (int i = 0; i < static_cast<int>(OffLimits::kMax); ++i) sixty_four += std::to_string(i) + ",0," + std::to_string(i + 1) + ",1;";
  check(ok(sixty_four.c_str()) && off.size() == OffLimits::kMax, "off-limits text: as many rectangles as the rover keeps");

  // what a refused text must leave: one rectangle
  off = OffLimits();
  off.add(9, 9, 10, 10);
  const auto bad = [&](const char* text, int rectangle, const char* words) {
    why[0] = '\0';
    const bool parsed = parse_off_limits(text, &off, why, sizeof why);
    check(!parsed, "off-limits text: a malformed value is refused", static_cast<double>(static_cast<int>(parsed)), 0);
    check(off.size() == 1 && off.at(0).x0 == 9 && off.at(0).x1 == 10, "off-limits text: refused, and the list is as it was");
    char who[32];
    std::snprintf(who, sizeof who, "rectangle %d: ", rectangle);
    check(std::strstr(why, who) == why, "off-limits text: the reason names the rectangle", 0, 0);
    check(std::strstr(why, words) != nullptr, "off-limits text: the reason says what is wrong", 0, 0);
  };
  const std::string sixty_five = sixty_four + "100,0,101,1";
  bad(sixty_five.c_str(), 65, "more rectangles than the rover keeps");
  bad("1.2,-0.5,2.0", 1, "four numbers");              // three numbers
  bad("1.2,-0.5,2.0,0.4,0.9", 1, "four numbers");      // five
  bad("1.2,-0.5,2.0,0.4;1,2,3", 2, "four numbers");    // the second rectangle has three
  bad("1,2;3,4", 1, "four numbers");                   // a semicolon for a comma
  bad("1 2 3 4", 1, "four numbers");                   // spaces for commas
  bad("1,2,3,4 ", 1, "four numbers");                  // a space before the end
  bad("a,0,1,1", 1, "\"a\" is not a finite number");   // a letter
  bad("1.2,b,2.0,0.4", 1, "\"b\" is not a finite number");
  bad("1.2,-0.5,2.0,0.4;x,0,1,1", 2, "\"x\" is not a finite number");
  bad("1.2,-0.5,2.0,0.4;;1,2,3,4", 2, "not a finite number");  // an empty rectangle in the middle
  bad("1.2,-0.5,2.0,0.4;;", 2, "not a finite number");
  bad(";1,2,3,4", 1, "not a finite number");           // a leading semicolon
  bad(";", 1, "not a finite number");
  bad(",", 1, "not a finite number");
  bad("0,0,0.0199,1", 1, "each side at least 0.02 m");  // too thin: what OffLimits::add refuses
  bad("0,0,0,1", 1, "each side at least 0.02 m");
  bad("0,0,1000.0001,1", 1, "within 1000 m");
  bad("0,0,1e999,1", 1, "\"1e999\" is not a finite number");
  bad("nan,0,1,1", 1, "\"nan\" is not a finite number");
  // a bad text of more than 24 characters is cut in the reason, and still refused
  bad("0,0,xxxxxxxxxxxxxxxxxxxxxxxxxxx,1", 1, "...\" is not a finite number");
}

// The planner's clearance from an off-limits rectangle (grid_planner.hpp).
double off_clearance(const ExploreConfig& cfg) { return cfg.plan.body_radius_m + cfg.plan.margin_m; }

// The room's north-east corner fenced before the run (1.1 by 1.3 m), with floor already seen well inside it: a frontier inside and
// the others outside. Over a whole run only an outside frontier is gone for, and the rover's track never enters the rectangle.
void off_limits_room_test() {
  Run r;
  r.cfg.max_run_s = 600;
  r.cfg.max_path_m = 80;
  check(parse_off_limits("1.9,1.7,3.0,3.0", &r.cfg.off_limits, nullptr, 0), "off limits: the fence is read");
  // floor seen in a pocket at (2.6, 2.6), further from everywhere the rover may stand than the stand-in's 1.2 m reach: a frontier
  // inside the fence that no sweep from outside settles
  for (int cx = 50; cx < 54; ++cx)
    for (int cy = 50; cy < 54; ++cy) r.world.grid.add(cx, cy, -30);
  r.start();
  const double clear = off_clearance(r.cfg);
  const OffLimits& off = r.cfg.off_limits;
  const auto gap = [&](double x, double y) {  // the distance from a point to the fence (0 in it)
    const double dx = std::max(std::max(1.9 - x, 0.0), x - 3.0), dy = std::max(std::max(1.7 - y, 0.0), y - 3.0);
    return std::sqrt(dx * dx + dy * dy);
  };
  int n = 0, plans = 0, targets_in = 0, first_frontiers = 0;
  double closest = 1e9;
  const std::int64_t end = r.now + static_cast<std::int64_t>(600e9);
  while (!r.ex->ended() && r.now < end) {
    r.tick(n++);
    if (r.ex->stats().plans > static_cast<std::uint64_t>(plans)) {
      if (plans == 0) first_frontiers = r.ex->frontiers();
      plans = static_cast<int>(r.ex->stats().plans);
      if (r.ex->have_target() && off.near(r.ex->target_x(), r.ex->target_y(), clear)) ++targets_in;
    }
    closest = std::min(closest, gap(r.plant.x, r.plant.y));
  }
  std::printf("  off limits, a fence over the room's north-east corner: %s after %.0f s; plans %d (the first saw %d frontiers), legs done %llu, "
              "path %.1f m, closest the rover came to the fence %.3f m\n",
              r.ex->reason(), r.sim_s, plans, first_frontiers, static_cast<unsigned long long>(r.ex->stats().legs_done), r.plant.path, closest);
  check(first_frontiers >= 2, "off limits: the first plan had a frontier inside the fence and others outside", first_frontiers, 2);
  check(plans >= 3, "off limits: the run went on", plans, 3);
  check(targets_in == 0, "off limits: over the whole run no plan went for a frontier inside the fence's clearance", targets_in, 0);
  check(closest > 0.0, "off limits: the rover's track never entered the rectangle (every pose of the run)", closest, 0.0);
  check(r.ex->ended() && r.ex->explored(), "off limits: the floor outside the fence is explored, and the run ends", r.sim_s, 0.0);
  check(!r.plant.touched_wall, "off limits: and it touched no wall", r.plant.min_wall_gap, 0.0);
}

// The operator fenced the spot the rover stands on: it says so once, leaves by the shortest way out, and does not come back.
void off_limits_start_inside_test() {
  Run r;
  r.cfg.max_run_s = 600;
  r.cfg.max_path_m = 80;
  check(parse_off_limits("0.2,1.2,0.9,1.8", &r.cfg.off_limits, nullptr, 0), "off limits: the fence is read");
  r.start();
  const auto gap = [&](double x, double y) {  // the distance from a point to the fence (0 in it)
    const double dx = std::max(std::max(0.2 - x, 0.0), x - 0.9), dy = std::max(std::max(1.2 - y, 0.0), y - 1.8);
    return std::sqrt(dx * dx + dy * dy);
  };
  int n = 0;
  bool left = false, clear_of_it = false;
  double path_at_exit = -1.0, closest_after = 1e9;
  const std::int64_t end = r.now + static_cast<std::int64_t>(600e9);
  while (!r.ex->ended() && r.now < end) {
    r.tick(n++);
    const double g = gap(r.plant.x, r.plant.y);
    if (!left) {
      if (g > 0.0) {
        left = true;
        path_at_exit = r.plant.path;
      }
    } else if (clear_of_it) {
      closest_after = std::min(closest_after, g);
    } else if (g > off_clearance(r.cfg)) {
      clear_of_it = true;  // out of the rectangle's clearance as well: from here on it must keep out of the rectangle
    }
  }
  int notes = 0;
  for (const auto& line : r.sink.log_lines)
    if (line.find("inside an off-limits rectangle") != std::string::npos) ++notes;
  std::printf("  off limits, started on a fenced spot: %s after %.0f s; left it after %.2f m of path and, once clear of it, came no closer than "
              "%.3f m; said so %d times; legs done %llu, path %.1f m\n",
              r.ex->reason(), r.sim_s, path_at_exit, closest_after, notes, static_cast<unsigned long long>(r.ex->stats().legs_done), r.plant.path);
  check(left && path_at_exit > 0.0, "off limits: a start inside the rectangle does not refuse to move: it left", path_at_exit, 0.0);
  check(path_at_exit < 0.8, "off limits: by the shortest way out", path_at_exit, 0.8);
  check(notes == 1, "off limits: it said so once, in its notes", notes, 1);
  check(clear_of_it && closest_after > 0.0, "off limits: and never came back into the rectangle", closest_after, 0.0);
  check(r.ex->ended() && r.ex->explored(), "off limits: the room is explored all the same", r.sim_s, 0.0);
  check(!r.plant.touched_wall, "off limits: touched no wall", r.plant.min_wall_gap, 0.0);
}

// The console fences a place during the run (MapCommand SET_OFF_LIMITS, Explorer::set_off_limits): a rectangle across the leg being
// driven, 0.15 m ahead of the rover. The leg is abandoned at once (the rover stops and sweeps), the next plan keeps out of it, the
// rover's track never enters it, and the room is explored all the same.
void off_limits_set_during_run_test() {
  Run r;
  r.cfg.max_run_s = 600;
  r.cfg.max_path_m = 80;
  r.start();
  int n = 0;
  bool set = false;
  OffLimits fence;
  Explorer::Phase after_set = Explorer::Phase::kDrive;
  double closest = 1e9;
  const std::int64_t end = r.now + static_cast<std::int64_t>(600e9);
  while (!r.ex->ended() && r.now < end) {
    r.tick(n++);
    if (!set && r.ex->phase() == Explorer::Phase::kDrive && r.ex->leg_length_m() > 0.5) {
      const double h = r.plant.th, ax = r.plant.x + std::cos(h) * 0.25, ay = r.plant.y + std::sin(h) * 0.25;
      fence.add(ax - 0.1, ay - 0.1, ax + 0.1, ay + 0.1);
      set = true;
      r.ex->set_off_limits(r.now, fence);
      after_set = r.ex->phase();
    }
    if (set) {
      const OffRect& q = fence.at(0);
      const double dx = std::max(std::max(q.x0 - r.plant.x, 0.0), r.plant.x - q.x1), dy = std::max(std::max(q.y0 - r.plant.y, 0.0), r.plant.y - q.y1);
      closest = std::min(closest, std::sqrt(dx * dx + dy * dy));
    }
  }
  std::printf("  off limits set during a run, across the leg 0.15 m ahead: %s after %.0f s; the leg abandoned %llu time(s); closest the rover came "
              "to it %.3f m; legs done %llu, path %.1f m\n",
              r.ex->reason(), r.sim_s, static_cast<unsigned long long>(r.ex->stats().off_limits_abandons), closest,
              static_cast<unsigned long long>(r.ex->stats().legs_done), r.plant.path);
  check(set, "off limits during a run: a leg was being driven to fence");
  check(after_set == Explorer::Phase::kSettle, "off limits during a run: the leg is abandoned at once (stop, settle, sweep)");
  check(r.ex->stats().off_limits_sets == 1 && r.ex->stats().off_limits_abandons == 1, "off limits during a run: counted");
  check(closest > 0.0, "off limits during a run: the rover's track never entered the rectangle", closest, 0.0);
  check(r.ex->ended() && r.ex->explored(), "off limits during a run: the room is explored all the same", r.sim_s, 0.0);
  check(!r.plant.touched_wall, "off limits during a run: touched no wall", r.plant.min_wall_gap, 0.0);
}

}  // namespace

// ---- the explore director (rover-bot#148) ----

// A scripted director for a room run. mode: 0 never answers; 1 names the reachable candidate that is not the rover's own (else its own);
// 2 answers after the wait; 3 names an id that was never offered; 4 answers decision_id + 1; 5 answers candidate 0; 6 ends the run at its
// third decision; 7 names the own pick. Returns the run for the checks.
struct DirRun {
  Run r;
  std::size_t answered = 0;
  int mode = 0;
  double max_standing_cmd = 0;   // the largest wheel command while standing for a choice
  int standing_ticks = 0, standing_intents_missing = 0;
  void go(int mode_, double seconds, std::uint32_t director = kDirectorExternal) {
    mode = mode_;
    r.cfg.director = director;
    r.cfg.max_run_s = 600;
    r.cfg.max_path_m = 60;
    r.start();
    const std::int64_t end = r.now + static_cast<std::int64_t>(seconds * 1e9);
    int n = 0;
    std::int64_t last_intent = 0;
    while (!r.ex->ended() && r.now < end) {
      r.tick(n++);
      if (r.ex->choosing()) {
        ++standing_ticks;
        max_standing_cmd = std::max(max_standing_cmd, std::max(std::fabs(r.sink.lin), std::fabs(r.sink.ang)));
        if (last_intent != 0 && r.now - r.sink.last_intent_t > 400000000) ++standing_intents_missing;  // the watchdog's window is 500 ms
      }
      last_intent = r.sink.last_intent_t;
      while (answered < r.sink.offers.size()) {
        const ExploreOffer& o = r.sink.offers[answered];
        const std::int64_t at = r.sink.offer_at[answered];
        ChoiceIn c;
        c.decision_id = o.decision_id;
        std::snprintf(c.director, sizeof c.director, "test");
        std::snprintf(c.reason, sizeof c.reason, "scripted answer %zu", answered);
        std::uint32_t own = 0, other = 0;
        for (std::size_t i = 0; i < o.n; ++i) {
          if (o.c[i].own_choice) own = o.c[i].id;
          else if (o.c[i].reachable && other == 0) other = o.c[i].id;
        }
        bool send = true;
        std::int64_t when = at + 1000000000;  // one second after the offer
        switch (mode) {
          case 0: send = false; break;
          case 1: c.candidate_id = other != 0 ? other : own; break;
          case 2: c.candidate_id = other; when = at + static_cast<std::int64_t>((o.wait_s + 1.0) * 1e9); break;
          case 3: c.candidate_id = 9999; break;
          case 4: c.candidate_id = other; ++c.decision_id; break;
          case 5: c.candidate_id = 0; break;
          case 6: if (answered == 2) c.end = true; else c.candidate_id = other != 0 ? other : own; break;
          default: c.candidate_id = own; break;
        }
        if (!send) { ++answered; continue; }
        if (r.now < when) break;  // not yet: the explorer goes on ticking until the answer's time
        r.ex->on_choice(r.now, c);
        ++answered;
      }
    }
  }
};

void director_test() {
  const char* names[] = {"never answers", "names another frontier", "answers after the wait", "names an id never offered", "answers the wrong decision",
                         "answers 0", "ends the run at the third decision", "names the own pick"};
  for (int mode = 0; mode < 8; ++mode) {
    DirRun d;
    d.go(mode, 400);
    const ExploreStats& st = d.r.ex->stats();
    const auto& recs = d.r.sink.decisions;
    std::printf("  director %s: %zu offers, %llu decisions (onboard %llu, director %llu, late %llu, invalid %llu, none heard %llu), differed %llu, waited %.1f s (max %.1f), %s, legs %llu\n",
                names[mode], d.r.sink.offers.size(), static_cast<unsigned long long>(st.decisions), static_cast<unsigned long long>(st.choice_by[1]),
                static_cast<unsigned long long>(st.choice_by[2]), static_cast<unsigned long long>(st.choice_by[3]),
                static_cast<unsigned long long>(st.choice_by[4]), static_cast<unsigned long long>(st.choice_by[5]),
                static_cast<unsigned long long>(st.director_differed), st.wait_sum_s, st.wait_max_s, d.r.ex->reason(), static_cast<unsigned long long>(st.legs));
    check(!d.r.sink.offers.empty(), "the director run made offers");
    check(d.max_standing_cmd == 0, "standing for the choice: the wheels at zero", d.max_standing_cmd, 0);
    check(d.standing_ticks > 0 && d.standing_intents_missing == 0, "standing for the choice: the heartbeat goes on", d.standing_intents_missing, 0);
    // the first offer
    const ExploreOffer& o = d.r.sink.offers[0];
    check(o.decision_id == 1, "the first decision is 1", static_cast<double>(o.decision_id), 1);
    check(o.wait_s == 12.0f, "the first wait is the first-decision wait", o.wait_s, 12);
    check(o.n >= 2 && o.n <= 12, "an offer of 2 to 12 candidates", static_cast<double>(o.n), 2);
    int own = 0;
    for (std::size_t i = 0; i < o.n; ++i) own += o.c[i].own_choice ? 1 : 0;
    check(own == 1, "exactly one candidate is the rover's own pick", own, 1);
    for (std::size_t i = 0; i < d.r.sink.offers.size(); ++i)
      check(d.r.sink.offers[i].decision_id == i + 1, "decision ids rise by one from 1", static_cast<double>(d.r.sink.offers[i].decision_id), static_cast<double>(i + 1));
    check(d.r.sink.offers.size() < 2 || d.r.sink.offers[1].wait_s == 8.0f, "later waits are the plain wait", d.r.sink.offers[1].wait_s, 8);
    // a decision is asked, and every asked decision was recorded
    std::uint64_t asked = 0;
    for (const auto& rec : recs) asked += rec.asked ? 1 : 0;
    check(asked == st.decisions_asked, "asked decisions counted", static_cast<double>(asked), static_cast<double>(st.decisions_asked));
    switch (mode) {
      case 0:
        check(st.choice_by[5] > 0 && st.choice_by[2] == 0 && st.choice_by[3] == 0, "nobody heard: none heard");
        check(st.wait_max_s >= 11.9 && st.wait_max_s < 12.6, "the first wait ran its 12 s", st.wait_max_s, 12);
        break;
      case 1:
        check(st.choice_by[2] > 0, "the director's choice is driven", static_cast<double>(st.choice_by[2]), 1);
        check(st.director_differed > 0, "it differed from the own pick", static_cast<double>(st.director_differed), 1);
        check(st.wait_max_s < 1.6, "a valid choice ends the wait at once", st.wait_max_s, 1.5);
        for (const auto& rec : recs)
          if (rec.source == kChoiceDirector) check(std::strncmp(rec.reason, "scripted answer", 15) == 0, "the director's reason is kept");
        break;
      case 2: check(st.choice_by[3] > 0 && st.choice_by[2] == 0, "after the wait: late", static_cast<double>(st.choice_by[3]), 1); break;
      case 3: check(st.choice_by[4] > 0 && st.choice_by[2] == 0, "an id never offered: invalid", static_cast<double>(st.choice_by[4]), 1); break;
      case 4: check(st.choice_by[2] == 0 && st.choice_by[5] + st.choice_by[3] > 0, "the wrong decision id is not taken"); break;
      case 5: check(st.choice_by[2] == 0 && st.choice_by[3] > 0, "candidate 0: the own pick after the wait", static_cast<double>(st.choice_by[3]), 1); break;
      case 6:
        check(d.r.ex->ended() && d.r.ex->explored(), "the director ended the run, orderly");
        check(std::strstr(d.r.ex->reason(), "director") != nullptr, "the end says the director ended it");
        check(d.r.sink.offers.size() == 3, "no offer after the end", static_cast<double>(d.r.sink.offers.size()), 3);
        break;
      default: check(st.choice_by[2] > 0 && st.director_differed == 0, "naming the own pick: director's, not different"); break;
    }
    check(d.r.ex->ended() || mode != 6, "ended");
  }
  {  // on-board: every decision is the rule's, nothing stands; the offers go out for information (robo-control#124)
    DirRun d;
    d.go(1, 400, kDirectorOnboard);
    check(!d.r.sink.offers.empty(), "on-board: offers for information go out");
    bool all_info = true, rising = true, own_marked = true;
    for (std::size_t i = 0; i < d.r.sink.offers.size(); ++i) {
      const ExploreOffer& o = d.r.sink.offers[i];
      all_info = all_info && o.for_information && o.wait_s == 0.0f;
      rising = rising && (i == 0 || o.decision_id > d.r.sink.offers[i - 1].decision_id) && o.decision_id >= 1;
      int own = 0;
      for (std::size_t j = 0; j < o.n; ++j) own += o.c[j].own_choice ? 1 : 0;
      own_marked = own_marked && own <= 1;
    }
    check(all_info, "on-board: every offer is for information with wait_s 0");
    check(rising, "on-board: decision ids rise from 1");
    check(own_marked, "on-board: at most one own pick in an offer");
    check(d.r.ex->stats().decisions > 0 && d.r.ex->stats().choice_by[1] == d.r.ex->stats().decisions, "on-board: every decision is the rule's");
    check(d.r.ex->stats().wait_sum_s == 0 && d.standing_ticks == 0, "on-board: no standing");
    check(d.r.ex->explored(), "on-board: the room is explored");
  }
  {  // gain ranking on-board: still explores the room
    DirRun d;
    d.r.cfg.rank_gain = true;
    d.go(1, 500, kDirectorOnboard);
    check(!d.r.sink.offers.empty() && d.r.sink.offers[0].for_information, "gain rank: offers for information, none asked");
    check(d.r.ex->stats().decisions_asked == 0 && d.standing_ticks == 0, "gain rank: nothing asked, nothing stands");
    check(d.r.ex->explored(), "gain rank: the room is explored");
    std::printf("  rank gain: %s after %.0f s, legs %llu, path %.1f m\n", d.r.ex->reason(), d.r.sim_s, static_cast<unsigned long long>(d.r.ex->stats().legs), d.r.plant.path);
  }
}

// ---- the tilt backstop and the push stop (rover-bot#123, docs/2026-12-11-tilt-stop.md) ----

// Runs on from where the clock is (Run::run counts its ticks from 0, which skips the State feed after an odd number of ticks).
void run_on(Run& r, double seconds) {
  const int count = static_cast<int>(seconds * 1e9 / kTick);
  int n = static_cast<int>(r.now / kTick);
  for (int i = 0; i < count && !r.ex->ended(); ++i) r.tick(n++);
}

// Runs until the explorer is driving a leg at speed; true when it got there.
bool run_to_drive(Run& r, double max_s) {
  const std::int64_t end = r.now + static_cast<std::int64_t>(max_s * 1e9);
  int n = 0;
  while (!r.ex->ended() && r.now < end) {
    r.tick(n++);
    if (r.ex->phase() == Explorer::Phase::kDrive && r.plant.last_v > 0.05 && r.plant.path > 0.3) return true;
  }
  return false;
}

void tilt_stop_test() {
  {  // a trip in a drive: stopped at once, backed off, marked, counted apart from STUCK, named in the log; a body that comes back is not retried
    Run r;
    r.cfg.max_run_s = 200;
    r.cfg.tilt_mode = ExploreConfig::TiltMode::kStop;
    r.start();
    check(run_to_drive(r, 120), "tilt: the rover drove a leg");
    const std::uint64_t marks0 = static_cast<std::uint64_t>(r.sink.stuck_marks);
    r.tilt_trips = 1;
    r.force_flags |= kFlagTilted;
    int n = 100000;
    const std::int64_t t0 = r.now;
    std::int64_t stopped_at = 0, backed_at = 0;
    while (r.now < t0 + static_cast<std::int64_t>(3e9)) {
      r.tick(n++);
      if (stopped_at == 0 && r.sink.lin <= 0) stopped_at = r.now;
      if (backed_at == 0 && r.sink.lin < 0) backed_at = r.now;
      if (r.ex->phase() == Explorer::Phase::kBackoff && r.now > t0 + static_cast<std::int64_t>(0.5e9)) r.force_flags &= ~kFlagTilted;  // it comes back
    }
    check(stopped_at != 0 && stopped_at - t0 <= 150000000, "tilt: the drive stopped within 0.15 s of the pose that said so", static_cast<double>(stopped_at - t0) / 1e6, 150);
    check(backed_at != 0, "tilt: and it backed off (a reverse Intent)");
    check(r.ex->stats().tilt_stops == 1 && r.ex->stats().tilt_trips == 1, "tilt: one stop, one trip counted", static_cast<double>(r.ex->stats().tilt_stops), 1);
    check(r.ex->stats().stucks == 0, "tilt: counted apart from STUCK", static_cast<double>(r.ex->stats().stucks), 0);
    check(static_cast<std::uint64_t>(r.sink.stuck_marks) == marks0 + 1, "tilt: the cell ahead was marked as found by contact (the map's stuck layer)");
    check(r.ex->nogo_count() >= 1, "tilt: and the planner has a no-go there", static_cast<double>(r.ex->nogo_count()), 1);
    check(r.sink.logged("tilted: the body left level by") && r.sink.logged("climbing onto or levered by something") && r.sink.logged("tilt stop 1"),
          "tilt: the log line names it");
    check(std::strcmp(r.ex->stop_by(), "tilt") == 0, "tilt: stop_by says tilt");
    check(r.ex->stats().tilt_retries == 0, "tilt: it came back, so no harder back-off", static_cast<double>(r.ex->stats().tilt_retries), 0);
    run_on(r, 60);
    check(!r.ex->ended() || std::strstr(r.ex->reason(), "tilted") == nullptr, "tilt: and the run went on");
    check(r.ex->stats().legs >= 2, "tilt: with more legs after it");
  }
  {  // a body that stays tilted: one harder back-off, then the run ends and says why
    Run r;
    r.cfg.max_run_s = 200;
    r.cfg.tilt_mode = ExploreConfig::TiltMode::kStop;
    r.start();
    check(run_to_drive(r, 120), "tilt (stuck on it): the rover drove a leg");
    r.tilt_trips = 1;
    r.force_flags |= kFlagTilted;
    run_on(r, 20);
    check(r.ex->stats().tilt_retries == 1, "tilt (stuck on it): one harder back-off", static_cast<double>(r.ex->stats().tilt_retries), 1);
    check(r.ex->ended() && std::strstr(r.ex->reason(), "still tilted after backing off twice") != nullptr, "tilt (stuck on it): the run ends and says why");
    check(r.sink.max_level >= 0.64, "tilt (stuck on it): the second back-off was the harder one", r.sink.max_level, 0.65);
  }
  {  // a contact stop whose first back-off does not free the rover (the push stop of 20261211-210945: the back-off moved it 0.7 cm, the limit is 3 cm):
     // the stronger back-off, then the turned one, then the run ends "pinned"; a body the stronger or the turned one frees goes on
    for (const int pin : {0, 1, 2}) {
      Run r;
      r.cfg.max_run_s = 200;
      r.cfg.tilt_mode = ExploreConfig::TiltMode::kStop;
      r.plant.pin_rev = pin;
      r.start();
      check(run_to_drive(r, 120), "contact: the rover drove a leg");
      r.tilt_trips = 1;
      r.force_flags |= kFlagTilted;
      int n = 200000;
      const std::int64_t t0 = r.now;
      while (r.now < t0 + static_cast<std::int64_t>(30e9) && !r.ex->ended()) {
        r.tick(n++);
        if (r.ex->phase() == Explorer::Phase::kBackoff && r.now > t0 + static_cast<std::int64_t>(0.5e9)) r.force_flags &= ~kFlagTilted;
      }
      const ExploreStats& s = r.ex->stats();
      std::printf("  pin %d: strong %llu, turned %llu, pinned %llu, legs %llu, highest level %.2f\n", pin, static_cast<unsigned long long>(s.contact_strong),
                  static_cast<unsigned long long>(s.contact_turned), static_cast<unsigned long long>(s.contact_pinned), static_cast<unsigned long long>(s.legs), r.sink.max_level);
      if (pin == 0) {
        check(s.contact_strong == 0 && s.contact_turned == 0, "contact: freed by the first back-off: no second one", static_cast<double>(s.contact_strong), 0);
        check(!r.ex->ended(), "contact: and the run goes on");
      } else if (pin == 1) {
        check(s.contact_strong == 1 && s.contact_turned == 1 && s.contact_pinned == 0, "contact: the stronger one failed, the turned one freed it", static_cast<double>(s.contact_turned), 1);
        check(r.sink.logged("the turned back-off freed the rover") && r.sink.logged("still pinned"), "contact: the log says so");
        check(!r.ex->ended() && s.legs >= 2, "contact: and the run goes on to more legs");
      } else {
        check(s.contact_strong == 1 && s.contact_turned == 1 && s.contact_pinned == 1, "contact: nothing frees it", static_cast<double>(s.contact_pinned), 1);
        check(r.ex->ended() && std::strstr(r.ex->reason(), "pinned: back-off did not free the rover") != nullptr, "contact: the run ends and says why");
        check(r.sink.max_level >= 0.64, "contact: the stronger back-off was the harder one", r.sink.max_level, 0.65);
      }
    }
  }
  {  // contact_escalate = false: the single back-off, and the run goes on as before
    Run r;
    r.cfg.max_run_s = 200;
    r.cfg.tilt_mode = ExploreConfig::TiltMode::kStop;
    r.cfg.contact_escalate = false;
    r.plant.pin_rev = 2;
    r.start();
    check(run_to_drive(r, 120), "contact (off): the rover drove a leg");
    r.tilt_trips = 1;
    r.force_flags |= kFlagTilted;
    int n = 200000;
    const std::int64_t t0 = r.now;
    while (r.now < t0 + static_cast<std::int64_t>(10e9) && !r.ex->ended()) {
      r.tick(n++);
      if (r.ex->phase() == Explorer::Phase::kBackoff && r.now > t0 + static_cast<std::int64_t>(0.5e9)) r.force_flags &= ~kFlagTilted;
    }
    check(r.ex->stats().contact_strong == 0 && !r.ex->ended(), "contact (off): no second back-off, no end");
  }
  {  // a STUCK (not a contact stop) is not measured
    Run r;
    r.cfg.max_run_s = 90;
    r.plant.pin_rev = 2;
    r.plant.stall_fwd = 75;
    r.start();
    r.run(90);
    check(r.ex->stats().contact_strong == 0 && r.ex->stats().contact_pinned == 0, "contact: a STUCK's back-off is not measured", static_cast<double>(r.ex->stats().contact_strong), 0);
  }
  {  // watch: counted and logged, nothing done
    Run r;
    r.cfg.max_run_s = 200;
    r.cfg.tilt_mode = ExploreConfig::TiltMode::kWatch;
    r.start();
    check(run_to_drive(r, 120), "tilt (watch): the rover drove a leg");
    r.tilt_trips = 1;
    r.force_flags |= kFlagTilted;
    run_on(r, 1.0);
    check(r.ex->stats().tilt_trips == 1 && r.ex->stats().tilt_stops == 0 && r.sink.stuck_marks == 0, "tilt (watch): counted, not acted on");
    check(r.sink.logged("watch only"), "tilt (watch): and said so");
    check(r.plant.last_v > 0.0 || r.ex->phase() == Explorer::Phase::kDrive, "tilt (watch): the leg went on");
  }
  {  // off: not even counted; a trip that was there before the run is not the run's
    Run r;
    r.cfg.max_run_s = 60;
    r.tilt_trips = 5;  // from earlier
    r.cfg.tilt_mode = ExploreConfig::TiltMode::kStop;
    r.start();
    r.run(60);
    check(r.ex->stats().tilt_trips == 0 && r.ex->stats().tilt_stops == 0, "tilt: trips from before the run are not counted");
  }
  {  // the push stop: a carpet that does not let go until level 0.67 (stall_fwd): the ladder is stopped at 0.60 and 0.8 s of no ground
    Run r;
    r.cfg.max_run_s = 120;
    r.cfg.tilt_mode = ExploreConfig::TiltMode::kStop;
    r.plant.stall_fwd = 100;  // PWM: the level 0.67 of 150
    r.plant.pack = 12.4;      // the reference pack: the stop's level is 0.60
    r.start();
    r.run(120);
    check(r.ex->stats().stall_stops >= 1, "push stop: a leg that did not move at 0.60 was stopped", static_cast<double>(r.ex->stats().stall_stops), 1);
    check(r.sink.logged("pushing: commanded at level") && r.sink.logged("push stop 1"), "push stop: the log line names it");
    check(r.sink.max_level < 0.70, "push stop: the level never went on up the ladder", r.sink.max_level, 0.70);
  }
  {  // a low pack: a floor that lets go at level 0.62 (stall_fwd 93 PWM) is a legitimate start at 11.25 V (the same torque takes more level on a sagging
     // pack) and is not stopped; the same floor on the reference pack (the stop's level 0.60) is
    for (const double pack : {11.25, 12.4}) {
      Run r;
      r.cfg.max_run_s = 90;
      r.cfg.tilt_mode = ExploreConfig::TiltMode::kStop;
      r.plant.stall_fwd = 93;
      r.plant.pack = pack;
      r.start();
      r.run(90);
      const double level = r.cfg.stall_level * r.cfg.stall_ref_v / pack;
      std::printf("  push stop at %.2f V: level %.3f, stall stops %llu, highest level %.3f\n", pack, level,
                  static_cast<unsigned long long>(r.ex->stats().stall_stops), r.sink.max_level);
      if (pack < 12.0)
        check(r.ex->stats().stall_stops == 0, "push stop, low pack: a start that needs level 0.62 at 11.25 V is not stopped", static_cast<double>(r.ex->stats().stall_stops), 0);
      else
        check(r.ex->stats().stall_stops >= 1, "push stop, reference pack: the same floor is stopped at 0.60", static_cast<double>(r.ex->stats().stall_stops), 1);
    }
  }
  {  // the same carpet with the stop off: the ladder goes on to 0.67 and the rover moves
    Run r;
    r.cfg.max_run_s = 60;
    r.plant.stall_fwd = 100;
    r.start();
    r.run(60);
    check(r.ex->stats().stall_stops == 0 && r.sink.max_level > 0.62, "push stop off: the ladder went on past the stall level", r.sink.max_level, 0.62);
  }
}

// A path that bends at once has a first leg of one cell step (0.05 to 0.07 m): rover-bot#149, 2026-12-12 "the path has no leg to drive from here (first
// leg 0.07 m ...)" five times. leg() with a minimum length merges it with the next steps of the path; the leg without one is as it was.
void merge_leg_test() {
  GridPlanner gp(80, 80, 32, 4096);
  const PlanParams pp;
  rover::TileGrid g(0.05f, 64);
  for (int cy = -4; cy < 45; ++cy)
    for (int cx = -4; cx < 64; ++cx) {
      const bool inside = cx >= 0 && cx < 60 && cy >= 0 && cy < 40;
      g.add(cx, cy, inside ? -30 : 30);
    }
  for (int cx = 14; cx <= 16; ++cx)  // a block east of the start, and a row above the start's row: the way out leads down and round
    for (int cy = 12; cy <= 33; ++cy) g.add(cx, cy, 60);
  for (int cx = 4; cx <= 13; ++cx) g.add(cx, 32, 60);
  CellRect rect;
  rect.min_cx = 0;
  rect.min_cy = 0;
  rect.max_cx = 59;
  rect.max_cy = 39;
  int shorts = 0, fixed = 0, worse = 0, total = 0;
  for (int sx = 1; sx <= 58; ++sx)
    for (int sy = 1; sy <= 38; ++sy) {
      const double x = (sx + 0.5) * 0.05, y = (sy + 0.5) * 0.05;
      bool exact = false;
      double ex = 0, ey = 0;
      if (gp.plan_to(g, rect, x, y, pp, nullptr, 0, 2.4, 1.2, 0.1, &exact, &ex, &ey) != GridPlanner::kOk) continue;
      Leg plain, merged;
      if (!gp.leg(x, y, 1.0, &plain) || !gp.leg(x, y, 1.0, &merged, 0.12)) continue;
      ++total;
      if (merged.length < plain.length - 1e-9) ++worse;
      if (plain.length < 0.12 - 1e-9) {
        ++shorts;
        if (merged.length >= 0.12 - 1e-9 || merged.last) ++fixed;
      }
    }
  std::printf("  merge_leg_test: %d starts planned, %d with a first leg under 0.12 m, %d of them merged\n", total, shorts, fixed);
  check(total > 10 && worse == 0, "a minimum length never makes a leg shorter", worse, 0);
  check(shorts >= 10, "(the scan finds first legs under the minimum)", shorts, 10);
  check(fixed == shorts,"every first leg under the minimum is merged with the next steps of the path", fixed, shorts);
}

// The rover standing on the home triangle (the map's origin): the camera does not call tape floor, so the cells round the start are unknown. 2026-12-12: an
// Explore begun there found 29 frontiers and one with a way, and ended in 17 s "open floor the camera could not certify". The planner must lead the rover
// off the patch it stands on: the cells it can reach are the room, not the start's own few.
void unknown_start_patch_test() {
  GridPlanner gp(80, 80, 32, 4096);
  PlanParams pp;
  pp.patch_x = 1.5;  // (the triangle is here)
  pp.patch_y = 1.0;
  for (const double patch_r : {0.0, 0.20, 0.30, 0.40}) {
    rover::TileGrid g(0.05f, 64);
    for (int cy = -4; cy < 45; ++cy)
      for (int cx = -4; cx < 64; ++cx) {
        const bool inside = cx >= 0 && cx < 60 && cy >= 0 && cy < 40;
        g.add(cx, cy, inside ? -30 : 30);
      }
    const double sx = 1.5, sy = 1.0;
    for (int cy = 0; cy < 40; ++cy)
      for (int cx = 0; cx < 60; ++cx)
        if (std::hypot((cx + 0.5) * 0.05 - sx, (cy + 0.5) * 0.05 - sy) <= patch_r) g.add(cx, cy, 30 - 0 + 0 - g.get(cx, cy) - 30);  // log-odds 0: unknown
    CellRect rect;
    rect.min_cx = 0;
    rect.min_cy = 0;
    rect.max_cx = 59;
    rect.max_cy = 39;
    const GridPlanner::Status s = gp.plan(g, rect, sx, sy, pp, nullptr, 0, nullptr, 0);
    std::printf("  start inside an unknown patch of radius %.2f m: status %d, %zu cells reachable, %d frontiers\n", patch_r, static_cast<int>(s), gp.reachable(),
                gp.frontiers());
    check(gp.reachable() > 500, "a start on an unknown patch (the home triangle) is led off it: the room is reachable", static_cast<double>(gp.reachable()), 500);
  }
}

// The match look (explorer.hpp choose_match_look, ExploreConfig::match_look; rover-bot#45 Next 2): the rule on places made up by hand, then a room run
// with it on (looks are made, each turns to an earlier near station's heading, never two in a row, the room is still explored and no wall touched)
// and off (no look, no line about one).
void match_look_test() {
  const double pi = 3.14159265358979323846;
  auto deg = [&](double d) { return d * pi / 180.0; };
  MatchLookConfig c;
  c.enabled = true;
  auto place = [&](double x, double y, double h_deg, double half) {
    LookPlace p;
    p.x = x;
    p.y = y;
    p.heading = deg(h_deg);
    p.half_deg = half;
    return p;
  };
  {  // wide sweeps (+-70: keyframes +-60): only a station facing more than 135 degrees away looks elsewhere
    std::vector<LookPlace> v = {place(1.5, 1.0, 180, 70), place(2.5, 2.5, 0, 70), place(2.6, 2.4, 0, 70), place(1.0, 1.0, 0, 70)};
    check(choose_match_look(v.data(), v.size(), c) == 0, "match look: the station 0.5 m away facing the other way is looked back at");
    v[0].heading = deg(130);
    check(choose_match_look(v.data(), v.size(), c) == -1, "match look: 130 degrees apart, the +-60 keyframes overlap: no look");
    for (LookPlace& p : v) p.half_deg = 30;  // the time-of-flight sweep's +-30 (keyframes +-20): 130 degrees apart is 90 between keyframes
    check(choose_match_look(v.data(), v.size(), c) == 0, "match look: 130 degrees apart with +-30 sweeps: looked back at");
    v[0].heading = deg(50);
    check(choose_match_look(v.data(), v.size(), c) == -1, "match look: 50 degrees apart with +-30 sweeps: overlapping (10 degrees), no look");
    v[0].heading = deg(180);
    v[0].x = 1.9;
    check(choose_match_look(v.data(), v.size(), c) == -1, "match look: 0.9 m away: past max_m, no look");
    v[0].x = 1.5;
    c.enabled = false;
    check(choose_match_look(v.data(), v.size(), c) == -1, "match look: off: never");
    c.enabled = true;
  }
  {  // the stations just before this one are not looked back at; of several, the nearest
    std::vector<LookPlace> v = {place(1.6, 1.0, 180, 30), place(1.3, 1.0, 170, 30), place(1.2, 1.1, 90, 30), place(1.1, 1.0, 100, 30), place(1.0, 1.0, 0, 30)};
    check(choose_match_look(v.data(), v.size(), c) == 1, "match look: the nearer of two, the two stations before this one skipped");
    c.skip_recent = 4;
    check(choose_match_look(v.data(), v.size(), c) == -1, "match look: skip_recent 4 leaves nothing");
    c.skip_recent = 2;
  }
  {  // one keyframe each (sweeps under +-20): 20 degrees apart is over 15 between keyframes, but a turn of 20 makes no new station
    std::vector<LookPlace> v = {place(1.4, 1.0, 20, 15), place(2.5, 2.5, 0, 15), place(2.6, 2.4, 0, 15), place(1.0, 1.0, 0, 15)};
    check(choose_match_look(v.data(), v.size(), c) == -1, "match look: a turn under min_turn_deg is not made");
    v[0].heading = deg(40);
    check(choose_match_look(v.data(), v.size(), c) == 0, "match look: a turn of 40 degrees is");
  }
  for (const bool on : {true, false}) {
    Run r;
    r.cfg.max_run_s = 600;
    r.cfg.max_path_m = 60;
    r.cfg.sweep_half_deg = 30;  // the time-of-flight sensor's sweep: the stations look a narrow way, so near ones often do not overlap
    r.cfg.match_look.enabled = on;
    r.start();
    struct St {
      double x, y, h;
      bool look;
    };
    std::vector<St> st;
    std::uint64_t looks_seen = 0;
    bool next_is_look = false, chained = false, aimed = true;
    Explorer::Phase prev = r.ex->phase();
    const std::int64_t end = r.now + static_cast<std::int64_t>(600e9);
    int n = 0;
    while (!r.ex->ended() && r.now < end) {
      r.tick(n++);
      if (r.ex->stats().match_looks > looks_seen) {
        looks_seen = r.ex->stats().match_looks;
        if (!st.empty() && st.back().look) chained = true;
        next_is_look = true;
      }
      const Explorer::Phase ph = r.ex->phase();
      if (ph == Explorer::Phase::kSweep && prev != Explorer::Phase::kSweep) {
        St s{r.plant.x, r.plant.y, r.plant.th, next_is_look};
        if (next_is_look) {  // an earlier station near here faced this way (the look turns at least 35 degrees from the one it follows)
          bool found = false;
          for (std::size_t k = 0; k + 1 < st.size(); ++k) {
            const St& o = st[k];
            if (std::hypot(o.x - s.x, o.y - s.y) <= 0.85 && std::fabs(std::remainder(o.h - s.h, 2 * pi)) < deg(8)) found = true;
          }
          if (!found) aimed = false;
        }
        next_is_look = false;
        st.push_back(s);
      }
      prev = ph;
    }
    std::printf("  match look %s: %s after %.0f s; stations %llu, looks %llu, path %.1f m, revealed %d cells\n", on ? "on" : "off", r.ex->reason(), r.sim_s,
                static_cast<unsigned long long>(r.ex->stats().stations), static_cast<unsigned long long>(r.ex->stats().match_looks), r.plant.path, r.world.revealed);
    check(r.ex->ended() && r.ex->explored(), on ? "match look on: the room is still explored" : "match look off: the room is explored");
    check(!r.plant.touched_wall, "match look: no wall touched", r.plant.min_wall_gap, 0);
    if (on) {
      check(r.ex->stats().match_looks >= 2, "match look on: looks were made", static_cast<double>(r.ex->stats().match_looks), 2);
      check(r.sink.logged("match look: turning"), "match look on: and said so");
      check(aimed, "match look on: each look faced an earlier near station's heading");
      check(!chained, "match look on: never a look right after a look");
      check(r.ex->stats().match_looks * 3 <= r.ex->stats().stations + 2, "match look on: at most one look in three stations",
            static_cast<double>(r.ex->stats().match_looks), static_cast<double>(r.ex->stats().stations + 2) / 3);
    } else {
      check(r.ex->stats().match_looks == 0 && !r.sink.logged("match look"), "match look off: no look");
    }
  }
}

// A match look whose turn cannot reach its heading (the review of PR #277): each time the pivot is cut, the body is knocked 25 degrees back from where it
// was going, so every try settles short. The look is dropped without counting an aborted leg (no leg was driven: aborted_in_row is what it was), the
// station made there is no look, and the run goes on and explores the room. (It was abandon_leg: an aborted leg toward "no leg could be driven", and the
// station after it entered as a look.)
void match_look_turn_fails_test() {
  const double pi = 3.14159265358979323846;
  Run r;
  r.cfg.max_run_s = 600;
  r.cfg.max_path_m = 60;
  r.cfg.sweep_half_deg = 30;
  r.cfg.match_look.enabled = true;
  r.start();
  int aborted0 = -1, kicks = 0;
  bool failed = false, after_ok = false, station_seen = false;
  double prev_ang = 0;
  const std::int64_t end = r.now + static_cast<std::int64_t>(600e9);
  int n = 0;
  while (!r.ex->ended() && r.now < end) {
    r.tick(n++);
    if (aborted0 < 0 && r.ex->stats().match_looks == 1) aborted0 = r.ex->aborted_in_row();  // the first look's turn has begun
    if (aborted0 >= 0 && !failed) {
      if (r.ex->phase() == Explorer::Phase::kTurn && prev_ang != 0 && r.plant.cmd_ang == 0) {  // the pivot was cut: knocked back
        r.plant.th -= (prev_ang > 0 ? 1.0 : -1.0) * 25.0 * pi / 180.0;
        ++kicks;
      }
      if (r.sink.logged("match look's turn did not reach its heading")) {
        failed = true;
        after_ok = r.ex->aborted_in_row() == aborted0;
      }
    }
    if (failed && !station_seen && r.ex->phase() == Explorer::Phase::kSweep) {
      station_seen = true;
      check(!r.ex->last_place_look(), "match look, turn fails: the station made there is no look");
    }
    prev_ang = r.plant.cmd_ang;
  }
  std::printf("  match look, turn fails: %s after %.0f s; looks %llu, pivot stalls %llu, kicks %d, stations %llu\n", r.ex->reason(), r.sim_s,
              static_cast<unsigned long long>(r.ex->stats().match_looks), static_cast<unsigned long long>(r.ex->stats().pivot_stalls), kicks,
              static_cast<unsigned long long>(r.ex->stats().stations));
  check(failed && r.ex->stats().pivot_stalls >= 1, "match look, turn fails: the look's turn did not reach its heading, and said so");
  check(after_ok, "match look, turn fails: no aborted leg counted");
  check(station_seen, "match look, turn fails: a station followed");
  check(r.ex->ended() && r.ex->explored(), "match look, turn fails: the room is still explored");
  check(!r.plant.touched_wall, "match look, turn fails: no wall touched", r.plant.min_wall_gap, 0);
}

// A place where the camera finds no floor to track once the rover moves (rover-bot#332). As in the recordings: at rest nothing moves, which clears
// VISION_LOST though nothing is tracked, and a leg set off from there is lost again after 8 frames unseen (0.53 s). `blind_half` is how far from
// `blind_dir` the body's heading is blind (over pi: every heading), within `radius` of the first stop's place.
struct LostRig {
  Run r;
  double blind_dir = 0, blind_half = 0, radius = 0.6;
  double after_s = 12;       // the camera is whole until here, and until a leg is about to be driven
  bool wobble = false;       // the pose shifts a few centimetres from stop to stop, as the real one's did (0.15 m over nine stops)
  bool on = false;
  double px = 0, py = 0, unseen_s = 0;
  bool seen = false;         // the sweep's frames say where there is something to track (ExplorePose::view_known), as the real front end's do
  double whole_dir = 9;      // a leg within 30 degrees of this heading is tracked all the way (9: none is)
  double left_s = -1;        // when the rover was first over `radius` from the place
  struct Stop { double t, x, y, heading; };
  std::vector<Stop> stops;
  int n = 0;
  std::vector<double> script;  // a director answers at once: after stop k, the frontier nearest the first stop's heading plus script[k - 1]
  std::size_t answered = 0;

  static double off(double a, double b) { return std::fabs(std::remainder(a - b, 2 * kPi)); }
  bool blind_to(double heading) const {
    if (!on || std::hypot(r.plant.x - px, r.plant.y - py) > radius) return false;
    return blind_half >= kPi || off(heading, blind_dir) <= blind_half;
  }

  void go(double seconds) {
    if (!r.ex) r.start();
    if (seen) r.track = [this](double heading) { return !blind_to(heading); };
    const std::int64_t end = r.now + static_cast<std::int64_t>(seconds * 1e9);
    std::uint64_t lost = r.ex->stats().lost_stops;
    double want = 0;
    while (!r.ex->ended() && r.now < end) {
      const bool moving = r.ex->phase() == Explorer::Phase::kTurn || r.ex->phase() == Explorer::Phase::kDrive;
      if (moving) want = r.ex->wanted_heading();
      if (!on && r.sim_s > after_s && r.ex->phase() == Explorer::Phase::kDrive) {
        on = true;
        px = r.plant.x;
        py = r.plant.y;
        if (blind_half < kPi) blind_dir = want;
      }
      const double d = std::hypot(r.plant.x - px, r.plant.y - py);
      if (on && left_s < 0 && d > radius) left_s = r.sim_s;
      unseen_s = blind_to(r.plant.th) && moving && (whole_dir >= 9 || off(want, whole_dir) > kPi / 6) ? unseen_s + kTick / 1e9 : 0.0;
      r.force_flags = unseen_s > 0.53 ? static_cast<std::uint32_t>(kFlagVisionLost) : 0u;
      r.tick(n++);
      for (; !script.empty() && answered < r.sink.offers.size(); ++answered) {  // a director: the frontier nearest the way the script names
        const ExploreOffer& o = r.sink.offers[answered];
        ChoiceIn c;
        c.decision_id = o.decision_id;
        const double way = stops.empty() ? 0.0 : stops[0].heading + script[std::min(stops.size(), script.size()) - 1];
        double best = 9;
        for (std::size_t i = 0; i < o.n; ++i) {
          const double e = stops.empty() ? (o.c[i].own_choice ? 0.0 : 8.0) : off(std::atan2(o.c[i].y_m - r.plant.y, o.c[i].x_m - r.plant.x), way);
          if (!o.c[i].reachable || e >= best) continue;
          best = e;
          c.candidate_id = o.c[i].id;
        }
        r.ex->on_choice(r.now, c);
      }
      if (r.ex->stats().lost_stops > lost) {
        lost = r.ex->stats().lost_stops;
        stops.push_back({r.sim_s, r.plant.x, r.plant.y, want});
        if (wobble) r.plant.y += stops.size() % 2 == 0 ? 0.03 : -0.02;
      }
    }
  }
  // The most stops within 0.20 m and 30 degrees of one of them (tools/lost_legs.py counts recordings and the twin's logs by the same rule).
  int most() const {
    int m = 0;
    for (const Stop& a : stops) {
      int k = 0;
      for (const Stop& b : stops)
        k += b.t >= a.t && std::hypot(a.x - b.x, a.y - b.y) <= 0.20 && std::fabs(std::remainder(a.heading - b.heading, 2 * kPi)) <= 30 * kPi / 180;
      m = std::max(m, k);
    }
    return m;
  }
  void report(const char* tag) const {
    std::printf("  lost legs, %s: %zu stops, at most %d at one place to one heading, away at %.0f s, given up %llu, %s after %.0f s\n", tag, stops.size(), most(),
                left_s, static_cast<unsigned long long>(r.ex->stats().giveups), r.ex->ended() ? r.ex->reason() : "still running", r.sim_s);
  }
};

void lost_leg_loop_test() {
  for (int wobble = 0; wobble < 2; ++wobble) {  // one way out is blind: another frontier is gone for, and the one given up is not lost for good
    LostRig l;
    l.wobble = wobble != 0;
    l.blind_half = 40 * kPi / 180;
    l.go(500);
    l.report(wobble != 0 ? "one way blind, the pose shifting" : "one way blind");
    check(l.stops.size() >= 3, "lost legs: the camera was lost on the leg", static_cast<double>(l.stops.size()), 3);
    check(l.most() <= 3, "lost legs: no leg is stopped more than three times at one place", l.most(), 3);
    check(l.left_s > 0, "lost legs: the rover gets away");
    check(l.r.ex->ended() && l.r.ex->explored(), "lost legs: the frontier given up is gone for from elsewhere and the room is explored");
    check(!l.r.sink.logged("on the wheels"), "lost legs: never on the wheels alone");
    check(!l.r.plant.touched_wall, "lost legs: no contact");
  }
  {  // every way is blind: it ends, and says why
    LostRig l;
    l.blind_half = 4;
    l.go(500);
    l.report("every way blind");
    check(l.most() <= 3, "every way blind: no leg is stopped more than three times", l.most(), 3);
    check(l.r.ex->ended() && std::strstr(l.r.ex->reason(), "no leg could be driven: the camera") != nullptr, "every way blind: the run ends with its reason");
    check(!l.r.ex->explored(), "every way blind: not called explored");
    check(!l.r.sink.logged("on the wheels"), "every way blind: never on the wheels alone");
  }
  {  // one frontier only (a box that is a lane ahead of the rover), and it is the blind one
    LostRig l;
    l.after_s = 0;
    l.blind_half = 4;
    l.r.cfg.box_y0 = 1.2;
    l.r.cfg.box_y1 = 1.8;
    l.go(400);
    l.report("few frontiers, blind");
    check(l.stops.size() >= 3 && l.most() <= 3, "few frontiers: stopped three times and no more", l.most(), 3);
    check(l.r.ex->ended() && l.r.sim_s < 200, "few frontiers: ended, long before the time limit", l.r.sim_s, 200);
    check(!l.r.ex->explored(), "few frontiers: not called explored");
  }
  {  // an outside director that names nobody (each choice falls to the rule after its wait): bounded the same way
    LostRig l;
    l.blind_half = 40 * kPi / 180;
    l.r.cfg.director = kDirectorExternal;
    l.go(600);
    l.report("one way blind, a director");
    check(l.stops.size() >= 3 && l.most() <= 3, "lost legs, a director: stopped three times and no more", l.most(), 3);
    check(l.r.ex->ended() && l.r.ex->explored(), "lost legs, a director: the room is explored");
  }
  {  // a go-to keeps its own rule: the third stop goes on at the creep on the wheels, and nothing is given up
    LostRig l;
    l.after_s = 0;
    l.blind_half = 4;
    l.radius = 2.0;
    l.r.cfg.mode = ExploreMode::kGoto;
    l.r.cfg.goto_x = l.r.plant.x + 0.9;
    l.r.cfg.goto_y = l.r.plant.y;
    l.r.world.reveal(l.r.plant, 3.0);
    l.go(200);
    l.report("a go-to");
    check(l.r.sink.logged("goto: VISION_LOST again and again"), "go-to: its own rule, as it was");
    check(l.r.ex->arrived(), "go-to: arrived");
    check(l.r.ex->stats().giveups == 0, "go-to: no frontier given up");
  }
}

// What the frames of a stand say of a leg (still_view.hpp): each bound from both sides.
void still_view_test() {
  const StillViewConfig c;
  // A sweep at 1.7 degrees a frame, centre, right, left, centre; `far` and `floor` say what the picture has at a pan.
  const auto sweep = [&c](const std::function<bool(double)>& far, const std::function<bool(double)>& floor) {
    StillView v;
    double p = 0;
    for (const double to : {-45.0, 45.0, 0.0})
      while (std::fabs(p - to) > 1e-9) {
        const double d = std::max(-1.7, std::min(to - p, 1.7));
        p += d;
        v.add(c, p, d, far(p), floor(p));
      }
    return v;
  };
  const auto all = [](double) { return true; };
  const auto none = [](double) { return false; };
  const StillView empty;
  check(!empty.refuses(c, 90) && !empty.refuses(c, 0), "still view: no frames say nothing");
  const StillView blank = sweep(none, none);
  check(blank.refuses(c, 90) && blank.refuses(c, -90) && blank.refuses(c, 0) && blank.refuses(c, 25), "still view: nothing to track, no leg");
  const StillView whole = sweep(all, all);
  check(!whole.refuses(c, 90) && !whole.refuses(c, -90) && !whole.refuses(c, 0), "still view: all to track, every leg");
  const StillView floor_only = sweep(none, all);
  check(floor_only.refuses(c, 90) && floor_only.refuses(c, -31), "still view: floor but no far field: no turn over 30 degrees");
  check(!floor_only.refuses(c, 30) && !floor_only.refuses(c, 0), "still view: floor but no far field: straight on is measured");
  const StillView left = sweep([](double p) { return p > 20; }, none);
  check(!left.refuses(c, 90) && left.refuses(c, -90) && left.refuses(c, 0), "still view: a far field on the left only: turn left");
  StillView few;
  for (int i = 0; i < 3; ++i) few.add(c, 2, 2, false, false);
  check(!few.refuses(c, 90) && !few.refuses(c, 0), "still view: three frames say nothing");
  StillView still;
  for (int i = 0; i < 100; ++i) still.add(c, 0, 0, true, true);  // standing: the far field is there with the head still, and was not as it swept
  for (int i = 0; i < 20; ++i) still.add(c, i, 2, false, false);
  check(still.refuses(c, 90), "still view: a turn is judged by the frames with the head moving");
  still.clear();
  check(!still.refuses(c, 90), "still view: cleared");
  StillViewConfig off_cfg;
  off_cfg.min_share = 0;
  check(!blank.refuses(off_cfg, 90), "still view: share 0 never refuses");
  // What the explorer is told of a frame, from the front end's own result: the far field, a floor fit the filter would take, and where the head was.
  FrameResult r;
  r.cam.have_prev = r.pan_valid = r.cam.floor_valid = true;
  r.cam.floor_inliers = 12;
  r.cam.floor_quality = 0.3;
  r.pan_deg = -20;
  r.pan_change_rad = 0.03;
  const ExplorePose p = explore_pose_from(r, 1);
  check(p.view_known && !p.far_turn && p.floor_fit && p.pan_deg == -20 && std::fabs(p.pan_change_deg - 1.72) < 0.01, "a frame's view: the floor only", p.pan_change_deg, 1.72);
  r.cam.floor_inliers = 11;
  r.cam.far_valid = true;
  check(explore_pose_from(r, 1).far_turn && !explore_pose_from(r, 1).floor_fit, "a frame's view: a weak floor fit is none");
  check(explore_pose_from(r, -1).pan_deg == 20 && explore_pose_from(r, -1).pan_change_deg == p.pan_change_deg,
        "a frame's view: with slam_pan_sign -1 a falling angle is to the left (the change has its sign already)", explore_pose_from(r, -1).pan_deg, 20);
  r.pan_valid = false;
  check(!explore_pose_from(r, 1).view_known, "a frame's view: unknown without the head's angle");
}

// The legs that set off while the sweep before them had nothing to track: none may (rover-bot#332 Next 1).
void still_not_tracking_test() {
  const auto refusals = [](const LostRig& l) { return static_cast<double>(l.r.ex->stats().still_refusals); };
  const auto looks = [](const LostRig& l) { return static_cast<double>(l.r.ex->stats().still_looks); };
  {  // one way blind: one stop, then another way at once
    LostRig l;
    l.seen = true;
    l.blind_half = 40 * kPi / 180;
    l.go(500);
    l.report("one way blind, seen");
    check(l.stops.size() == 1 && refusals(l) > 0, "seen, one way blind: one stop, no second", static_cast<double>(l.stops.size()), 1);
    check(l.left_s > 0 && l.left_s < 35, "seen, one way blind: away sooner than with three stops (43 s)", l.left_s, 35);
    check(l.r.ex->ended() && l.r.ex->explored(), "seen, one way blind: the frontier given up is gone for from elsewhere");
    check(!l.r.sink.logged("on the wheels") && !l.r.plant.touched_wall, "seen, one way blind: never on the wheels, no contact");
  }
  {  // blind farther round than the sweep sees: it turns a little and sweeps again until it sees a way
    LostRig l;
    l.seen = true;
    l.blind_half = 60 * kPi / 180;
    l.go(500);
    l.report("120 degrees blind, seen");
    check(looks(l) >= 1, "seen, wide: short turns to look from", looks(l), 1);
    check(l.left_s > 0 && l.r.ex->ended() && l.r.ex->explored(), "seen, wide: away, and explored");
  }
  for (int director = 0; director < 2; ++director) {  // nothing to track anywhere: no second leg, and the run ends with its reason
    LostRig l;
    l.seen = true;
    l.blind_half = 4;
    if (director != 0) l.r.cfg.director = kDirectorExternal;
    l.go(500);
    l.report(director != 0 ? "every way blind, seen, a director" : "every way blind, seen");
    check(l.r.ex->ended() && l.r.sim_s < 100, "seen, every way blind: it ends", l.r.sim_s, 100);
    check(std::strstr(l.r.ex->reason(), "no leg could be driven: the camera loses the floor here and found nothing") != nullptr, "seen, every way blind: with its reason");
    check(std::strstr(l.r.ex->reason(), "(1 legs") != nullptr, "seen, every way blind: one leg was stopped and none set off after it");
    check(looks(l) == l.r.cfg.still_steps, "seen, every way blind: the short turns are bounded", looks(l), l.r.cfg.still_steps);
    check(!l.r.ex->explored() && !l.r.sink.logged("on the wheels"), "seen, every way blind: not explored, never on the wheels");
    if (director != 0) {
      std::size_t after = 0;
      for (const std::int64_t t : l.r.sink.offer_at) after += static_cast<double>(t - 1000000000) / 1e9 > l.stops[0].t ? 1u : 0u;
      check(after == 0, "seen, every way blind: a director is not asked about legs that will not set off", static_cast<double>(after), 0);
    }
  }
  {  // a stop with enough to track from there (a blur, a hand over the lens): the next leg sets off as it always did
    LostRig l;
    l.seen = true;
    l.blind_half = 4;
    l.go(19.5);
    check(l.stops.size() == 1, "seen, a passing loss: lost once", static_cast<double>(l.stops.size()), 1);
    l.radius = 0;  // (nothing is blind from here on)
    l.go(480);
    l.report("a passing loss, seen");
    check(refusals(l) == 0 && looks(l) == 0, "seen, a passing loss: nothing refused", refusals(l), 0);
    check(l.stops.size() == 1 && l.r.ex->explored(), "seen, a passing loss: explored");
  }
  {  // a go-to keeps its own rule
    LostRig l;
    l.seen = true;
    l.after_s = 0;
    l.blind_half = 4;
    l.radius = 2.0;
    l.r.cfg.mode = ExploreMode::kGoto;
    l.r.cfg.goto_x = l.r.plant.x + 0.9;
    l.r.cfg.goto_y = l.r.plant.y;
    l.r.world.reveal(l.r.plant, 3.0);
    l.go(200);
    check(l.r.ex->arrived() && refusals(l) == 0 && looks(l) == 0, "seen, a go-to: as it was");
  }
}

// The short turns to sweep from another heading add up: all one way at one place, whichever side the refused leg lies on by then (PR #334's review: six
// turns went to and fro over 20 degrees). Both runs end with their reason: the one frontier left lies in the blind sector.
void still_steps_one_way_test() {
  struct Case { double half_deg, radius, after_s, shift_deg; bool director; };
  for (const Case& c : {Case{29.0, 0.47, 52.9, -18.0, false}, Case{65.9, 0.50, 19.6, -36.1, true}}) {
    LostRig l;
    l.seen = true;
    l.blind_half = c.half_deg * kPi / 180;
    l.radius = c.radius;
    l.after_s = c.after_s;
    if (c.director) l.r.cfg.director = kDirectorExternal;
    bool shifted = false;
    std::uint64_t looks = 0;
    int reversals = 0, way = 0;
    double x = 9, y = 9;
    l.r.start();
    while (!l.r.ex->ended() && l.r.sim_s < 500) {
      l.go(0.02);
      if (l.on && !shifted) {
        shifted = true;
        l.blind_dir += c.shift_deg * kPi / 180;
      }
      if (l.r.ex->stats().still_looks == looks) continue;
      looks = l.r.ex->stats().still_looks;
      const int to = std::remainder(l.r.ex->wanted_heading() - l.r.plant.th, 2 * kPi) >= 0 ? 1 : -1;
      if (std::hypot(l.r.plant.x - x, l.r.plant.y - y) > 0.2) {  // the first at this place
        x = l.r.plant.x;
        y = l.r.plant.y;
      } else if (to != way) {
        ++reversals;
      }
      way = to;
    }
    l.report("short turns");
    check(looks >= 2, "short turns: more than one was needed", static_cast<double>(looks), 2);
    check(reversals == 0, "short turns: all one way at one place", reversals, 0);
    check(l.r.ex->ended() && looks <= static_cast<std::uint64_t>(l.r.cfg.still_steps), "short turns: bounded", static_cast<double>(looks), l.r.cfg.still_steps);
  }
}

// The map's frame moves during such a short turn: a station is made where the rover stands, and no step is taken on the sweep from before the turn.
void still_turn_frame_change_test() {
  LostRig l;
  l.seen = true;
  l.blind_half = 4;
  l.r.start();
  std::uint64_t looks = 0, stations = 0;
  int unswept = 0;
  while (!l.r.ex->ended() && l.r.sim_s < 500) {
    l.go(0.02);
    const ExploreStats& s = l.r.ex->stats();
    if (s.still_looks == looks) continue;
    unswept += looks > 0 && s.stations == stations ? 1 : 0;
    looks = s.still_looks;
    stations = s.stations;
    l.go(0.1);
    if (l.r.ex->phase() == Explorer::Phase::kTurn) l.r.ex->on_frame_change(l.r.now);
  }
  check(l.r.ex->stats().frame_replans >= 3, "a frame change in a short turn: the case", static_cast<double>(l.r.ex->stats().frame_replans), 3);
  check(unswept == 0, "a frame change in a short turn: a sweep before the next one", unswept, 0);
  check(l.r.ex->ended() && looks == static_cast<std::uint64_t>(l.r.cfg.still_steps), "a frame change in a short turn: still bounded", static_cast<double>(looks), l.r.cfg.still_steps);
}

// The map's frame moves while the rover turns to a leg from where a stop was: the leg is planned again with no sweep of its own, and the sweep from before
// the turn, seen from another heading, refuses nothing.
void lost_leg_frame_change_test() {
  int changes = 0, refused = 0;
  for (const double shift_deg : {-60.0, -40.0, 40.0, 60.0}) {
    LostRig l;
    l.seen = true;
    l.blind_half = 80 * kPi / 180;
    l.radius = 0.77;
    l.after_s = 20.7;
    l.r.start();
    bool shifted = false, changed = false;
    double from = 0;  // the heading the turn began at
    while (!l.r.ex->ended() && l.r.sim_s < 500) {
      if (l.r.ex->phase() != Explorer::Phase::kTurn) {
        from = l.r.plant.th;
        changed = false;
      }
      l.go(0.02);
      if (l.on && !shifted) {
        shifted = true;
        l.blind_dir += shift_deg * kPi / 180;
      }
      if (changed || l.stops.empty() || l.r.ex->phase() != Explorer::Phase::kTurn || LostRig::off(l.r.ex->wanted_heading(), l.r.plant.th) > 12 * kPi / 180 ||
          LostRig::off(l.r.plant.th, from) < 25 * kPi / 180)
        continue;
      changed = true;  // (near the end of a long turn)
      ++changes;
      const std::uint64_t before = l.r.ex->stats().still_refusals, stations = l.r.ex->stats().stations;
      l.r.ex->on_frame_change(l.r.now);
      l.go(0.1);
      refused += l.r.ex->stats().stations == stations && l.r.ex->stats().still_refusals > before ? 1 : 0;
    }
  }
  std::printf("  lost legs, the frame moved late in %d turns: %d refused on the sweep before the turn\n", changes, refused);
  check(changes >= 4, "a frame change in a turn after a stop: the case", changes, 4);
  check(refused == 0, "a frame change in a turn after a stop: the sweep before the turn refuses nothing", refused, 0);
}

// The first two stops' headings are remembered as the later ones are (rover-bot#332 Next 2), and do not shut the rover in.
void first_headings_test() {
  for (int opens = 0; opens < 2; ++opens) {
    LostRig l;
    l.blind_half = 4;
    l.r.cfg.director = kDirectorExternal;
    l.after_s = 30;                    // (several frontiers by then)
    l.script = {kPi, 0.5 * kPi, kPi};  // the third stop is to neither of the first two's headings, and then the director wants the second's again
    l.r.start();
    while (l.stops.size() < 3 && l.r.sim_s < 100) l.go(0.1);
    check(l.stops.size() == 3 && LostRig::off(l.stops[0].heading, l.stops[1].heading) > kPi / 6 && LostRig::off(l.stops[2].heading, l.stops[1].heading) > kPi / 6,
          "first headings: the second stop's heading is its own", static_cast<double>(l.stops.size()), 3);
    if (opens != 0) l.whole_dir = l.stops[1].heading;  // that is the one way out from now on
    l.go(500);
    l.report(opens != 0 ? "the second stop's heading is the one way out" : "the headings vary");
    std::printf("    the stops' headings:");
    for (const LostRig::Stop& s : l.stops) std::printf(" %.0f", s.heading * 180 / kPi);
    std::printf("\n");
    check(l.r.sink.logged("tried once more"), "first headings: tried once more when nothing else is left");
    check(l.most() <= 3, "first headings: no leg stopped more than three times", l.most(), 3);
    if (opens != 0) {
      check(l.left_s > 0, "first headings: the rover is not shut in");
    } else {
      check(l.stops.size() > 3 && LostRig::off(l.stops[3].heading, l.stops[1].heading) > kPi / 6 && LostRig::off(l.stops[3].heading, l.stops[0].heading) > kPi / 6,
            "first headings: the fourth stop is not a leg to the first one's heading or the second's", static_cast<double>(l.stops.size()), 4);
      check(l.r.ex->ended() && std::strstr(l.r.ex->reason(), "no leg could be driven: the camera loses the floor each time") != nullptr, "first headings: it ends with its reason");
    }
  }
}

int main() {
  still_view_test();
  still_not_tracking_test();
  still_steps_one_way_test();
  still_turn_frame_change_test();
  lost_leg_frame_change_test();
  first_headings_test();
  lost_leg_loop_test();
  match_look_test();
  match_look_turn_fails_test();
  unknown_start_patch_test();
  merge_leg_test();
  protocol_tests();
  tilt_stop_test();
  director_test();
  explore_room("a room, no mismatch", 0.0, 0, 0, true);
  explore_room("a room, 8 % mismatch and a curve right", 0.08, 0, 0, true);
  explore_room("a room, pivots with a stall floor", 0.0, 72, 66, true);
  no_box_hall_test();
  leg_hold_test();
  stuck_test();
  pole_test();
  lost_test();
  revisit_test();
  blind_option_test();
  gyro_hold_test();
  pivot_floor_test();
  layer_cost_test();
  carpet_breakaway_test();
  floors_restored_test();
  blocked_pivot_test();
  board_test();
  off_limits_parse_test();
  off_limits_room_test();
  off_limits_start_inside_test();
  off_limits_set_during_run_test();
  if (failures == 0) std::printf("test_explorer: ok\n");
  return failures == 0 ? 0 : 1;
}
