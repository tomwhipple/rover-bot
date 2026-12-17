// Host test of the explorer with a time-of-flight sensor beside the camera (slam_range_sensor = tof, rover-bot#143, pi/slam/tof_stop.hpp), on the
// kinematic stand-in of test_explorer_camera.cpp. The camera's range is made from the plant's geometry as there; the sensor's is the nearest
// obstacle in the body's corridor from the sensor (0.135 m ahead of the axle), 15 frames a second, with +-1.5 cm of noise. Simulated time only.
//
// Checked: (a) the stop rule's numbers; (b) a wall the map does not know ahead of a 1.0 m first leg, both sensors seeing it: the stop is the
// sensor's, the rover ends nearer to the wall than the camera alone allows (0.45 m of the lens) and never touches it; (c) a thing only the camera
// sees (a cable laid across the way): the camera stops the rover at the camera's distance, the sensor's silence changes nothing; (d) the sensor
// reporting nothing (no frames): the run is the camera's, to its stop distance; (e) tof_range off: frames are ignored.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "camera_stop.hpp"
#include "explorer.hpp"
#include "tof_stop.hpp"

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

void stop_rule_tests() {
  const TofStopConfig c;
  check(std::fabs(tof_stop_range_m(c, 0.0) - 0.115) < 1e-12, "stop range at rest: the rest gap 0.08 m and the sensor's 0.035 m lead over the bumper", tof_stop_range_m(c, 0.0), 0.115);
  check(std::fabs(tof_stop_range_m(c, 0.20) - 0.215) < 1e-12, "stop range at 0.20 m/s: 0.5 s of run-on", tof_stop_range_m(c, 0.20), 0.215);
  TofStopConfig wide = c;
  wide.rest_gap_m = 0.30;
  check(std::fabs(tof_stop_range_m(wide, 0.0) - 0.135) < 1e-12, "a rest gap over 0.10 m is refused (clamped)", tof_stop_range_m(wide, 0.0), 0.135);
  check(tof_drop_range_m(c, 0.20) > tof_stop_range_m(c, 0.20), "a drop is stopped for earlier than a thing");
  TofRangeIn in;
  in.answered = true;
  in.obstacle = true;
  in.range_m = 0.20;
  check(tof_says_stop(c, in, 0.20), "an obstacle at 0.20 m stops at 0.20 m/s");
  in.range_m = 0.30;
  check(!tof_says_stop(c, in, 0.20), "... not at 0.30 m");
  in.range_m = 0.28;
  check(!tof_says_stop(c, in, 0.20) && tof_says_stop(c, in, 0.20, 0.2), "a 5 Hz sensor (200 ms frames) stops 0.065 m earlier: 0.28 m stops it, not 15 Hz");
  in.drop = true;
  in.range_m = 0.50;
  check(tof_says_stop(c, in, 0.20), "a drop at 0.50 m stops");
  in.answered = false;
  check(!tof_says_stop(c, in, 0.20), "a frame the mapper did not place says nothing");
  in.answered = true;
  in.drop = false;
  in.range_m = 0.7;
  check(tof_corroborates(c, in, 0.72), "a return at the foot is the foot");
  in.range_m = 1.5;
  check(!tof_corroborates(c, in, 0.72), "a return far beyond the foot is not");
  in.drop = true;
  in.range_m = 0.7;
  check(!tof_corroborates(c, in, 0.72), "a drop is not the camera's foot");
}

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
  std::vector<ExploreOffer> offers;  // the explore director's offers and decisions (rover-bot#148)
  std::vector<std::int64_t> offer_at;
  std::vector<ChoiceRecord> decisions;
  void offer(const ExploreOffer& o) override {
    offers.push_back(o);
    offer_at.push_back(now);
  }
  void decided(const ChoiceRecord& r) override { decisions.push_back(r); }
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
  std::vector<Seg> poles;   // blocks; the camera and the sensor both see it (and the map does not know it)
  std::vector<Seg> cables;  // blocks; only the camera sees it
  double gain = 0.115, deadband = 1.7, pack = 11.0, track = 0.18, body_r = 0.10;
  std::uint32_t flags = 0;
  double blocked_s = 0, path = 0, min_wall_gap = 1e9;
  bool touched_wall = false, was_blocked = false;
  double contact_speed = -1;
  double max_v = 0;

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
    for (const Seg& s : cables) g = std::min(g, seg_dist(px, py, s));
    return g - body_r;
  }
  double ray(double ox, double oy, double a, bool poles_too, bool cables_too) const {
    for (double d = 0.02; d < 3.9; d += 0.01) {
      const double px = ox + d * std::cos(a), py = oy + d * std::sin(a);
      if (px < room_x0 || px > room_x1 || py < room_y0 || py > room_y1) return d;
      if (poles_too)
        for (const Seg& s : poles)
          if (seg_dist(px, py, s) < 0.02) return d;
      if (cables_too)
        for (const Seg& s : cables)
          if (seg_dist(px, py, s) < 0.02) return d;
    }
    return 99;
  }
  // The nearest foot in the body's corridor (0.16 m either side), from a point `ahead` m ahead of the axle, along the body's heading.
  double corridor(double ahead, bool poles_too, bool cables_too) const {
    double best = 99;
    for (const double off : {-0.16, 0.0, 0.16}) {
      const double lx = x + ahead * std::cos(th) - off * std::sin(th), ly = y + ahead * std::sin(th) + off * std::cos(th);
      best = std::min(best, ray(lx, ly, th, poles_too, cables_too));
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
    const double w = (vr - vl) / track;
    const double nx = x + v * std::cos(th) * dt, ny = y + v * std::sin(th) * dt;
    const bool blocked = v > 0 && wall_gap(nx, ny) < 0;
    if (blocked) {
      if (!was_blocked && contact_speed < 0) contact_speed = v;
      v = 0;
      blocked_s += dt;
    } else {
      blocked_s = 0;
      if (v > max_v) max_v = v;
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

struct Run {
  Sink sink;
  Plant plant;
  World world;
  ExploreConfig cfg;
  std::unique_ptr<Explorer> ex;
  std::int64_t now = 1000000000;
  bool holder_set = false;
  std::string holder;
  bool feed_tof = true;       // the owner calls on_tof_range
  bool tof_sees_cables = false;
  std::int64_t tof_delay_ns = 0;  // each frame is handed over this long after its own time (a queue: rover-bot#240 gap 10)
  std::uint64_t cam_seq = 0, tof_seq = 0;
  std::int64_t cam_next = 0, tof_next = 0;
  std::uint32_t rng = 12345;
  int tick_no = 0;

  explicit Run(bool tof) {
    cfg.box_x0 = -0.2;
    cfg.box_y0 = -0.2;
    cfg.box_x1 = 3.2;
    cfg.box_y1 = 3.2;
    cfg.settle_s = 0.2;
    cfg.camera_range = true;
    cfg.tof_range = tof;
  }
  void start() { ex.reset(new Explorer(cfg, &sink)); }

  double uniform() {
    rng = rng * 1664525u + 1013904223u;
    return static_cast<double>(rng >> 8) / 8388608.0 - 1.0;
  }
  void send_cs() {
    ew::ControlStateIn cs;
    std::snprintf(cs.holder_id, sizeof cs.holder_id, "%s", holder.c_str());
    cs.holder_role = holder.empty() ? 0 : 2;
    ex->on_control_state(now, cs);
  }
  bool feed_camera = true;    // the camera's frames come (false: it certifies nothing)
  void feed_cam() {
    if (!feed_camera || now < cam_next) return;
    cam_next = cam_next == 0 ? now + 66666667 : cam_next + 66666667;
    CameraRangeIn in;
    in.seq = ++cam_seq;
    in.t_ns = now;
    in.status = "used";
    const double d = plant.corridor(0.13, true, true);
    in.answered = true;
    if (d <= 1.5) {
      in.foot = true;
      in.bands_foot = 3;
      in.range_m = std::max(0.05, d + 0.1 * uniform());
      in.at_bottom = d < 0.55;
    } else {
      in.range_m = 1.5;
      in.clear_to_m = 1.5;
      in.bands_clear = 5;
    }
    ex->on_camera_range(now, in);
  }
  void feed_tof_frame() {
    if (!feed_tof || now < tof_next) return;
    tof_next = tof_next == 0 ? now + 66666667 : tof_next + 66666667;
    TofRangeIn in;
    in.seq = ++tof_seq;
    in.t_ns = now - tof_delay_ns;
    in.answered = true;
    in.status = "used";
    const double d = plant.corridor(0.135, true, tof_sees_cables);
    if (d <= 4.0) {
      in.obstacle = true;
      in.range_m = std::max(0.02, d + 0.015 * uniform());
    } else {
      in.clear_to_m = 4.0;
    }
    ex->on_tof_range(now, in);
  }
  void tick() {
    sink.now = now;
    const int n = tick_no++;
    if (n % 13 == 0) {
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
    if (n % 20 == 0) {
      BusState s;
      s.have_pan = true;
      s.pan_applied_deg = static_cast<float>(plant.pan);
      s.have_range = false;
      s.range_cm = 999;
      s.pack_v = static_cast<float>(plant.pack);
      ew::StateStatusIn st;
      std::snprintf(st.mode, sizeof st.mode, "IDLE");
      st.pack_v = static_cast<float>(plant.pack);
      ex->on_state(now, s, st);
      world.reveal(plant, 1.2);
    }
    if (n % 100 == 0) send_cs();
    feed_cam();
    feed_tof_frame();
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

struct Result {
  double min_sensor_gap = 1e9;  // the nearest the sensor came to the wall (m) while driving
  double min_lens_gap = 1e9;
  std::uint64_t tof_stops = 0, cam_stops = 0, stops = 0, corroborated = 0, old_at_judge = 0;
  bool touched = false;
};

// near: the close approach (the rover's default since rover-bot#123: the rest gap from what the camera remembered); the sensor's stop is then
// made from the same rest gap and run-on, as main.cpp ties them. Far: the camera's stop at 0.62 m plus the run-on.
Result drive_wall(bool tof, bool cable, bool tof_on_feed = true, bool near = false, std::int64_t tof_delay_ns = 0) {
  Run r(tof);
  r.feed_tof = tof_on_feed;
  r.tof_delay_ns = tof_delay_ns;
  r.cfg.camera.near_approach = near;
  if (near) {
    r.cfg.tof.rest_gap_m = r.cfg.camera.rest_gap_m;
    r.cfg.tof.body_front_m = r.cfg.camera.body_front_m;
    r.cfg.tof.lead_s = r.cfg.camera.runon_s;
  }
  r.cfg.first_leg_m = 1.0;
  r.cfg.first_leg_heading_rad = 0;
  if (cable) r.plant.cables.push_back(Seg{1.6, 0.3, 1.6, 2.7});
  else r.plant.poles.push_back(Seg{1.6, 0.3, 1.6, 2.7});
  r.start();
  Result res;
  for (int i = 0; i < 40000 && !r.ex->ended(); ++i) {
    r.tick();
    if (r.ex->phase() == Explorer::Phase::kDrive && r.plant.last_v > 0.02) {
      res.min_sensor_gap = std::min(res.min_sensor_gap, r.plant.corridor(0.135, true, true));
      res.min_lens_gap = std::min(res.min_lens_gap, r.plant.corridor(0.13, true, true));
    }
    if (r.ex->stats().range_stops >= 2 || r.plant.touched_wall) break;
  }
  const ExploreStats& st = r.ex->stats();
  res.tof_stops = st.range_stops_tof;
  res.cam_stops = st.range_stops_camera;
  res.stops = st.range_stops;
  res.corroborated = st.tof_corroborated;
  res.old_at_judge = st.tof_frames_old_at_judge;
  res.touched = r.plant.touched_wall || r.plant.contact_speed >= 0;
  return res;
}

}  // namespace

int main() {
  stop_rule_tests();
  const Result cam = drive_wall(false, false);
  const Result tof = drive_wall(true, false);
  std::printf("  wall: camera alone came to %.3f m of the lens (%llu camera stops); with the sensor %.3f m of the sensor (%llu sensor stops, %llu camera foots taken over)\n",
              cam.min_lens_gap, static_cast<unsigned long long>(cam.cam_stops), tof.min_sensor_gap, static_cast<unsigned long long>(tof.tof_stops),
              static_cast<unsigned long long>(tof.corroborated));
  check(cam.cam_stops >= 1 && cam.tof_stops == 0, "camera alone: the stops are the camera's");
  check(cam.min_lens_gap >= 0.45 && !cam.touched, "camera alone: stops 0.45 m or more off and no contact", cam.min_lens_gap, 0.45);
  check(tof.tof_stops >= 1, "with the sensor: a stop is the sensor's", static_cast<double>(tof.tof_stops), 1);
  check(!tof.touched, "with the sensor: no contact");
  check(tof.min_sensor_gap < cam.min_lens_gap - 0.10, "with the sensor the rover goes nearer to the wall than the camera alone allows", tof.min_sensor_gap,
        cam.min_lens_gap);
  check(tof.min_sensor_gap >= 0.10, "... and never nearer than 0.10 m of the sensor (the bumper 0.065 m from the wall: not touching)", tof.min_sensor_gap, 0.10);
  check(tof.corroborated >= 1, "the sensor took the camera's foot over", static_cast<double>(tof.corroborated), 1);

  // a cable only the camera sees: the camera stops it, the sensor sees nothing
  const Result cable = drive_wall(true, true);
  std::printf("  cable: camera stops %llu, sensor stops %llu, nearest %.3f m of the lens\n", static_cast<unsigned long long>(cable.cam_stops),
              static_cast<unsigned long long>(cable.tof_stops), cable.min_lens_gap);
  check(cable.cam_stops >= 1 && cable.tof_stops == 0, "a cable: the camera stops, the sensor does not", static_cast<double>(cable.cam_stops), 1);
  check(!cable.touched && cable.min_lens_gap >= 0.45, "a cable: stopped at the camera's distance, no contact", cable.min_lens_gap, 0.45);

  // the sensor's frames do not come (the reader reports nothing): the run is the camera's
  const Result silent = drive_wall(true, false, false);
  check(silent.cam_stops >= 1 && silent.tof_stops == 0 && !silent.touched && silent.min_lens_gap >= 0.45, "no frames: the camera's rules alone", silent.min_lens_gap,
        0.45);

  // rover-bot#240 gap 10: a frame is as old as its own time says, not as its hand-over, where it vouches for the way (it does not take the camera's
  // foot over: the camera stops the rover at its own distance, nothing touched); the leg's STOP goes by the hand-over, so that a mapper or core running
  // behind (every frame over fresh_s by its read) does not take the sensor's stop away (old_frame_still_stops below). 0.2 s late frames are fresh.
  const Result late = drive_wall(true, false, true, false, 600000000);
  check(late.cam_stops >= 1 && late.corroborated == 0 && !late.touched && late.min_lens_gap >= 0.45,
        "frames 0.6 s old on arrival: they take no camera foot over, the camera stops at its own distance", late.min_lens_gap, 0.45);
  check(late.old_at_judge > 0, "and the frames judged over fresh_s by their read are counted", static_cast<double>(late.old_at_judge), 1);
  {  // driving a leg the camera certified, two frames that see a pole 0.10 m ahead, read 0.6 s before they are handed over: they stop the rover
    Run r(true);
    r.cfg.first_leg_m = 1.0;
    r.cfg.first_leg_heading_rad = 0;
    r.start();
    for (int i = 0; i < 20000 && !(r.ex->phase() == Explorer::Phase::kDrive && r.plant.last_v > 0.05); ++i) r.tick();
    check(r.ex->phase() == Explorer::Phase::kDrive && r.plant.last_v > 0.05, "old frame: the rover is driving its first leg");
    r.feed_tof = false;
    const std::uint64_t stops0 = r.ex->stats().range_stops_tof, old0 = r.ex->stats().tof_frames_old_at_judge;
    for (int k = 0; k < 2 * r.cfg.tof.stop_frames; ++k) {
      TofRangeIn in;
      in.seq = ++r.tof_seq;
      in.t_ns = r.now - 600000000;
      in.answered = true;
      in.status = "used";
      in.obstacle = true;
      in.range_m = 0.10;
      r.ex->on_tof_range(r.now, in);
      r.tick();
      if (r.ex->stats().range_stops_tof > stops0) break;
    }
    check(r.ex->stats().range_stops_tof > stops0, "old frame: an obstacle the sensor saw 0.6 s ago still stops the leg");
    check(r.ex->stats().tof_frames_old_at_judge > old0, "old frame: and it is counted as judged over fresh_s by its read");
  }
  const Result prompt = drive_wall(true, false, true, false, 200000000);
  check(prompt.tof_stops >= 1 && !prompt.touched, "frames 0.2 s old on arrival: fresh, a stop is the sensor's", static_cast<double>(prompt.tof_stops), 1);
  check(prompt.old_at_judge == 0, "and none is counted as old", static_cast<double>(prompt.old_at_judge), 0);

  // the close approach: the camera alone already comes to the rest gap from a foot it certified; the sensor's stop is at the same rest gap
  // (measured from the sensor: the rest gap + 0.035 m lead), the foot it sees is its own, and a cable is still the camera's.
  const Result cam_n = drive_wall(false, false, true, true);
  const Result tof_n = drive_wall(true, false, true, true);
  std::printf("  near: camera alone to %.3f m of the lens (%llu camera stops); with the sensor %.3f m of the sensor (%llu sensor stops, %llu foots taken over)\n",
              cam_n.min_lens_gap, static_cast<unsigned long long>(cam_n.cam_stops), tof_n.min_sensor_gap, static_cast<unsigned long long>(tof_n.tof_stops),
              static_cast<unsigned long long>(tof_n.corroborated));
  check(cam_n.cam_stops >= 1 && !cam_n.touched, "near, camera alone: its own stop, no contact");
  check(tof_n.tof_stops >= 1 && !tof_n.touched, "near, with the sensor: a stop is the sensor's, no contact", static_cast<double>(tof_n.tof_stops), 1);
  check(tof_n.min_sensor_gap >= 0.10 && tof_n.min_sensor_gap <= 0.25, "near, with the sensor: the front comes to the rest gap (0.08 m + 0.035 m + run-on)",
        tof_n.min_sensor_gap, 0.115);
  const Result cable_n = drive_wall(true, true, true, true);
  check(cable_n.cam_stops >= 1 && cable_n.tof_stops == 0 && !cable_n.touched, "near, a cable: the camera's stop, the sensor's not", static_cast<double>(cable_n.cam_stops), 1);

  // Never onto floor nothing certified (the close approach's rule): with the camera giving no frames, the sensor's clear ranges certify the leg;
  // with neither, the leg is abandoned as blind.
  {
    auto blind_run = [](bool tof, std::int64_t tof_delay_ns = 0) {
      Run r(tof);
      r.feed_camera = false;
      r.tof_delay_ns = tof_delay_ns;
      r.cfg.first_leg_m = 1.0;
      r.cfg.first_leg_heading_rad = 0;
      r.cfg.camera.near_approach = true;
      r.cfg.tof.rest_gap_m = r.cfg.camera.rest_gap_m;
      r.cfg.tof.lead_s = r.cfg.camera.runon_s;
      r.start();
      double travelled = 0;
      for (int i = 0; i < 6000 && !r.ex->ended(); ++i) {
        r.tick();
        travelled = std::max(travelled, r.plant.x);
      }
      return std::make_pair(travelled, r.ex->stats().camera_blind_legs);
    };
    const auto with_tof = blind_run(true);
    const auto without = blind_run(false);
    std::printf("  no camera frames: with the sensor the rover went %.2f m (%llu blind legs); without it %.2f m (%llu blind legs)\n", with_tof.first,
                static_cast<unsigned long long>(with_tof.second), without.first, static_cast<unsigned long long>(without.second));
    check(without.first < 0.6 && without.second >= 1, "no camera frames, no sensor: nothing certified, the rover does not leave its start (0.5 m)", without.first, 0.6);
    check(with_tof.first > 0.5, "no camera frames, the sensor certifies the leg", with_tof.first, 0.5);
    // gap 10, the cautious side: frames 0.6 s old by their read certify nothing, however newly they were handed over
    const auto late_tof = blind_run(true, 600000000);
    std::printf("  no camera frames, the sensor's frames 0.6 s late: the rover went %.2f m (%llu blind legs)\n", late_tof.first,
                static_cast<unsigned long long>(late_tof.second));
    check(late_tof.first < 0.6 && late_tof.second >= 1, "no camera frames, the sensor's frames over fresh_s by their read: nothing certified", late_tof.first, 0.6);
  }

  // The explore director in a time-of-flight run (rover-bot#148): it offers and takes choices exactly as a camera-only run does. A scripted director
  // names, one second after each offer, a reachable candidate that is not the rover's own pick.
  for (const bool tof_mode : {false, true}) {
    Run d(tof_mode);
    d.cfg.director = kDirectorExternal;
    d.cfg.max_run_s = 300;
    d.plant.poles.push_back(Seg{1.6, 0.3, 1.6, 2.7});
    d.start();
    std::size_t answered = 0;
    double max_stand_cmd = 0;
    for (int i = 0; i < 60000 && !d.ex->ended(); ++i) {
      d.tick();
      if (d.ex->choosing()) max_stand_cmd = std::max(max_stand_cmd, std::max(std::fabs(d.sink.lin), std::fabs(d.sink.ang)));
      while (answered < d.sink.offers.size() && d.now >= d.sink.offer_at[answered] + 1000000000) {
        const ExploreOffer& o = d.sink.offers[answered];
        ChoiceIn c;
        c.decision_id = o.decision_id;
        std::snprintf(c.reason, sizeof c.reason, "scripted");
        for (std::size_t k = 0; k < o.n; ++k)
          if (o.c[k].reachable && (!o.c[k].own_choice || c.candidate_id == 0)) c.candidate_id = o.c[k].id;
        d.ex->on_choice(d.now, c);
        ++answered;
      }
    }
    const ExploreStats& st = d.ex->stats();
    std::printf("  director, %s: %zu offers, %llu chosen by the director, %llu decisions, %s\n", tof_mode ? "with the sensor" : "camera alone", d.sink.offers.size(),
                static_cast<unsigned long long>(st.choice_by[kChoiceDirector]), static_cast<unsigned long long>(st.decisions), d.ex->reason());
    check(!d.sink.offers.empty(), "director: an offer goes out", static_cast<double>(d.sink.offers.size()), 1);
    check(st.choice_by[kChoiceDirector] >= 1, "director: a valid choice is taken", static_cast<double>(st.choice_by[kChoiceDirector]), 1);
    check(max_stand_cmd == 0, "director: standing for the choice, the wheels are at zero", max_stand_cmd, 0);
    check(!d.plant.touched_wall, "director: no contact");
  }

  // tof_range off: frames fed are ignored
  Run off(false);
  off.cfg.first_leg_m = 1.0;
  off.cfg.first_leg_heading_rad = 0;
  off.plant.poles.push_back(Seg{1.6, 0.3, 1.6, 2.7});
  off.start();
  for (int i = 0; i < 20000 && !off.ex->ended(); ++i) off.tick();
  check(off.ex->stats().tof_frames_used == 0 && off.ex->stats().range_stops_tof == 0, "tof_range off: the sensor's frames are ignored");

  if (failures != 0) {
    std::fprintf(stderr, "%d failures\n", failures);
    return 1;
  }
  std::printf("test_explorer_tof: ok\n");
  return 0;
}
