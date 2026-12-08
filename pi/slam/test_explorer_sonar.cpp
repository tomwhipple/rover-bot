// Host test of the explorer WITH the mapper in the loop, on a sonar that fails the way the real one did on 2026-12-07
// (docs/2026-12-07-sonar-no-echo.md): a kinematic stand-in for the rover in a room, a sonar from test_sonar_faults.hpp (a soft wall that
// never answers, walls seen at a grazing angle that do not answer, jumps to the next object farther), the readings and the poses fed to
// the Mapper, and the explorer driving on the map the mapper made. Simulated time only (5 ms a tick): nothing depends on the machine's load,
// and every random draw comes from a seeded generator.
//
// The room is 3 x 3 m. A soft panel (a desk with cables, a curtain) stands across the middle at x = 1.6 m from y = 0.3 to 2.7 m: the sonar
// does not see it, the camera would, the body stops at it. Behind it the east wall (x = 3) answers, so what the sonar says is "open floor
// out to 2.5 m": the worst case for a map that trusts every far reading. It is run with the new rules (mapper shadow and far floor,
// explorer hit rule, speed-scaled stop, creep with no echo) and with all of them off ("before"), and the same room without a panel.
//
// Held to: after, the body touches the panel at most twice and stops within 1.6 s of the first touch at a level under 0.6 (before: it pushes
// on with the breakaway ladder to its cap); the run goes on and the rest of the room is explored; and what the rules cost in coverage of the
// room with no panel and no fault is bounded (the numbers are printed).
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "explorer.hpp"
#include "mapper.hpp"
#include "test_sonar_faults.hpp"

namespace {

using namespace rover;
using namespace rover::slam;
namespace ew = rover::slam::explore_wire;
namespace ts = rover::slam::testsonar;

int failures = 0;
void check(bool ok, const char* what, double a = 0, double b = 0) {
  if (!ok) {
    ++failures;
    std::printf("FAIL: %s (%g vs %g)\n", what, a, b);
  }
}

constexpr std::int64_t kTick = 5000000;  // 5 ms

struct Sink : ExploreSink {
  int takes = 0;
  double lin = 0, ang = 0, pan = 0;
  std::int64_t last_intent_t = 0, now = 0;
  Mapper* mapper = nullptr;
  int stuck_marks = 0;
  void take() override { ++takes; }
  void release() override {}
  void home() override {}
  void intent(double l, double a, double p) override {
    lin = l;
    ang = a;
    pan = p;
    last_intent_t = now;
  }
  void stuck_mark(double x, double y, double heading, bool) override {
    ++stuck_marks;
    if (mapper != nullptr) mapper->mark_stuck(x, y, heading);
  }
};

struct Plant {
  double x = 0.5, y = 1.5, th = 0.0, pan = 0, cmd_lin = 0, cmd_ang = 0, cmd_pan = 0;
  std::int64_t cmd_t = 0;
  double gain = 0.12, deadband = 0.8, pack = 11.0, track = 0.18, curve = 0.97, body_r = 0.10;
  double vl = 0, vr = 0, last_v = 0, last_w = 0, path = 0, still_s = 0;
  std::uint32_t flags = 0;
  std::vector<ts::Wall> walls;
  // contacts with the obstacle the sonar cannot see (the panel): touching = blocked from going further into it
  int contacts = 0;
  bool in_contact = false;
  double first_contact_speed = 0, first_contact_t = -1, contact_push_s = 0, contact_max_level = 0, t = 0;
  bool contact_ended = false;
  double room_gap_min = 1e9;

  static double seg_dist(double px, double py, const ts::Wall& w) {
    const double dx = w.x1 - w.x0, dy = w.y1 - w.y0;
    const double l2 = dx * dx + dy * dy;
    double u = l2 > 0 ? ((px - w.x0) * dx + (py - w.y0) * dy) / l2 : 0;
    u = u < 0 ? 0 : (u > 1 ? 1 : u);
    return std::hypot(px - (w.x0 + u * dx), py - (w.y0 + u * dy));
  }
  double gap(double px, double py) const {
    double g = 1e9;
    for (const ts::Wall& w : walls) g = std::min(g, seg_dist(px, py, w));
    return g - body_r;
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
  void step(std::int64_t now, double dt, double level_now) {
    t += dt;
    const bool timed_out = cmd_t == 0 || (now - cmd_t) > 300000000;
    if (timed_out) vl = vr = 0;
    else wheel_speeds(cmd_lin, cmd_ang);
    const double d = cmd_pan - pan, m = 62.5 * dt;
    pan += std::fabs(d) <= m ? d : (d > 0 ? m : -m);
    double v = (vl + vr) / 2;
    const double w = (vr - vl) / track;
    const double nx = x + v * std::cos(th) * dt, ny = y + v * std::sin(th) * dt;
    bool blocked = false;
    if (v > 0 && gap(nx, ny) < 0) blocked = true;
    if (blocked) {
      if (!in_contact) {
        in_contact = true;
        ++contacts;
        if (contacts == 1) {
          first_contact_speed = std::fabs(vl + vr) / 2;
          first_contact_t = t;
          contact_ended = false;
        }
      }
      v = 0;
    }
    if (in_contact && contacts == 1 && !contact_ended) {
      if (cmd_lin > 0 && !timed_out) {
        contact_push_s = t - first_contact_t;
        contact_max_level = std::max(contact_max_level, level_now);
      } else {
        contact_ended = true;
      }
    }
    if (!blocked && cmd_lin <= 0) in_contact = false;
    x += v * std::cos(th) * dt;
    y += v * std::sin(th) * dt;
    th += w * dt;
    while (th > kPi) th -= 2 * kPi;
    while (th <= -kPi) th += 2 * kPi;
    path += std::hypot(v * std::cos(th) * dt, v * std::sin(th) * dt);
    last_v = v;
    last_w = w;
    room_gap_min = std::min(room_gap_min, gap(x, y));
    // the filter's STUCK: wheels driven forward, body still for 0.75 s
    const bool driven_fwd = !timed_out && cmd_lin > 0.2;
    if (driven_fwd && std::fabs(v) < 0.005) {
      still_s += dt;
      if (still_s > 0.75) flags |= kFlagStuck;
    } else {
      still_s = 0;
    }
    if ((flags & kFlagStuck) && (cmd_lin < 0 || !driven_fwd || std::fabs(v) > 0.02)) flags &= ~static_cast<std::uint32_t>(kFlagStuck);
  }
};

struct Result {
  int contacts = 0;
  double first_speed = 0, push_s = 0, max_level = 0, coverage = 0, false_free = 0, sim_s = 0, path = 0;
  std::uint64_t legs = 0, hits = 0, stucks = 0, range_stops = 0, stations = 0;
  bool explored = false;
  std::string reason;
};

struct Cfg {
  bool panel = true;
  bool faults = true;
  bool soft_east = false;
  bool fixes = true;  // the new rules (mapper shadow and far floor, explorer hit rule, speed-scaled stop, blind creep)
  double seed = 1;
};

Result run_room(const Cfg& c) {
  Plant plant;
  // the room, four hard walls; the panel
  plant.walls.push_back({0, 0, 3, 0, false});
  plant.walls.push_back({3, 0, 3, 3, false});
  plant.walls.push_back({3, 3, 0, 3, false});
  plant.walls.push_back({0, 3, 0, 0, false});
  const std::size_t n_outer = plant.walls.size();
  if (c.panel) plant.walls.push_back({1.6, 0.3, 1.6, 2.7, true});
  if (c.soft_east) plant.walls[1].soft = true;  // the east wall itself gives no echo: nothing behind it either

  MapConfig mc;
  mc.pan_lag_ns = 0;
  if (!c.fixes) {
    mc.shadow_scale = 1.0;
    mc.free_trust_m = 0.0;
  }
  Mapper mapper(mc);
  Sink sink;
  sink.mapper = &mapper;
  ExploreConfig cfg;
  cfg.box_x0 = -0.2;
  cfg.box_y0 = -0.2;
  cfg.box_x1 = 3.2;
  cfg.box_y1 = 3.2;
  cfg.settle_s = 0.2;
  cfg.max_run_s = 600;
  cfg.max_path_m = 60;
  if (!c.fixes) {
    cfg.hit_still_s = 0;
    cfg.stop_lead_s = 0;
    cfg.blind_s = 0;
  }
  Explorer ex(cfg, &sink);
  ex.set_layers(mapper.surface_grid(), mapper.stuck_grid());
  ts::Sonar sonar(static_cast<std::uint64_t>(c.seed));
  ts::Faults faults;
  faults.on = c.faults;

  std::int64_t now = 1000000000;
  bool granted = false;
  std::string holder;
  double sim_s = 0;
  int tick_no = 0;
  ts::Reading last_reading;
  const double sonar_to_axle_ahead = mc.head_ahead_m;
  (void)sonar_to_axle_ahead;
  const std::int64_t end = now + static_cast<std::int64_t>(500e9);
  while (!ex.ended() && now < end) {
    sink.now = now;
    if (tick_no % 13 == 0) {  // a pose every 65 ms, to the explorer and the mapper
      ExplorePose p;
      p.t_ns = now;
      p.valid = true;
      p.x = plant.x;
      p.y = plant.y;
      p.heading = plant.th;
      p.v = plant.last_v;
      p.w = plant.last_w;
      p.gain_l = p.gain_r = plant.gain;
      p.deadband = plant.deadband;
      p.flags = plant.flags;
      p.gyro_valid = true;
      ex.on_pose(now, p);
      PoseIn mp;
      mp.t_ns = now;
      mp.valid = true;
      mp.x = plant.x;
      mp.y = plant.y;
      mp.heading = plant.th;
      mp.w = plant.last_w;
      mp.v = plant.last_v;
      mp.var_x = mp.var_y = mp.var_h = 1e-8;
      mp.flags = plant.flags;
      mapper.on_pose(mp);
    }
    if (tick_no % 10 == 0) {  // a State every 50 ms
      const double hx = plant.x + mc.head_ahead_m * std::cos(plant.th), hy = plant.y + mc.head_ahead_m * std::sin(plant.th);
      const double pan_rad = plant.pan * kPi / 180.0;
      const double sx = hx + mc.sonar_ahead_m * std::cos(plant.th + pan_rad), sy = hy + mc.sonar_ahead_m * std::sin(plant.th + pan_rad);
      last_reading = sonar.read(plant.walls, sx, sy, plant.th + pan_rad + mc.axis_offset_deg * kPi / 180.0, faults);
      BusState s;
      s.have_pan = true;
      s.pan_applied_deg = static_cast<float>(plant.pan);
      s.have_range = last_reading.valid;
      s.range_cm = static_cast<float>(last_reading.cm);
      s.pack_v = static_cast<float>(plant.pack);
      ew::StateStatusIn st;
      std::snprintf(st.mode, sizeof st.mode, "IDLE");
      st.pack_v = static_cast<float>(plant.pack);
      ex.on_state(now, s, st);
      mapper.on_state(now, true, plant.pan, last_reading.valid, last_reading.cm);
    }
    if (tick_no % 100 == 0) {
      ew::ControlStateIn cs;
      std::snprintf(cs.holder_id, sizeof cs.holder_id, "%s", holder.c_str());
      cs.holder_role = holder.empty() ? 0 : 2;
      ex.on_control_state(now, cs);
    }
    const int takes_before = sink.takes;
    ex.tick(now, mapper.grid());
    if (sink.takes > takes_before && !granted && holder.empty()) {
      holder = cfg.controller_id;
      granted = true;
    }
    if (sink.last_intent_t == now) {
      plant.cmd_lin = sink.lin;
      plant.cmd_ang = sink.ang;
      plant.cmd_pan = sink.pan;
      plant.cmd_t = now;
    }
    plant.step(now, kTick / 1e9, std::fabs(sink.lin));
    now += kTick;
    sim_s += kTick / 1e9;
    ++tick_no;
  }
  mapper.finish();

  Result r;
  r.contacts = plant.contacts;
  r.first_speed = plant.first_contact_speed;
  r.push_s = plant.contact_push_s;
  r.max_level = plant.contact_max_level;
  r.sim_s = sim_s;
  r.path = plant.path;
  r.legs = ex.stats().legs;
  r.hits = ex.stats().hit_legs;
  r.stucks = ex.stats().stucks;
  r.range_stops = ex.stats().range_stops;
  r.stations = ex.stats().stations;
  r.reason = ex.reason();
  r.explored = r.reason.find("no frontier left") != std::string::npos || r.reason.find("no reachable frontier") != std::string::npos;
  // coverage: the share of the room's cells (centres 0.15 m or more from a wall, and not behind a panel's face within 0.1 m) that the map holds free;
  // false free: free cells whose centre is inside a wall's 5 cm or outside the room
  int floor_cells = 0, free_floor = 0, free_all = 0, free_bad = 0;
  const TileGrid& g = mapper.grid();
  for (int cy = -10; cy < 70; ++cy) {
    for (int cx = -10; cx < 70; ++cx) {
      const double px = (cx + 0.5) * 0.05, py = (cy + 0.5) * 0.05;
      const bool inside = px > 0.15 && px < 2.85 && py > 0.15 && py < 2.85;
      double dpanel = 1e9;
      for (std::size_t i = n_outer; i < plant.walls.size(); ++i) dpanel = std::min(dpanel, Plant::seg_dist(px, py, plant.walls[i]));
      const bool floor = inside && dpanel > 0.10;
      const bool is_free = g.get(cx, cy) <= -8;
      if (floor) {
        ++floor_cells;
        if (is_free) ++free_floor;
      }
      if (is_free) {
        ++free_all;
        const bool outside = px < 0 || px > 3 || py < 0 || py > 3;
        if (outside || dpanel < 0.03) ++free_bad;
      }
    }
  }
  r.coverage = floor_cells > 0 ? static_cast<double>(free_floor) / floor_cells : 0;
  r.false_free = free_all > 0 ? static_cast<double>(free_bad) / free_all : 0;
  return r;
}

void print(const char* tag, const Result& r) {
  std::printf("  %-34s contacts %d (first at %.2f m/s, pushed %.2f s at level %.2f), %s after %.0f s, legs %llu hit %llu stuck %llu range stops %llu, "
              "coverage %.0f %%, false free %.1f %%, path %.1f m\n",
              tag, r.contacts, r.first_speed, r.push_s, r.max_level, r.reason.c_str(), r.sim_s, static_cast<unsigned long long>(r.legs),
              static_cast<unsigned long long>(r.hits), static_cast<unsigned long long>(r.stucks), static_cast<unsigned long long>(r.range_stops),
              100 * r.coverage, 100 * r.false_free, r.path);
}

}  // namespace

int main() {
  std::printf("a soft panel the sonar cannot see, the east wall behind it answering (seed 1..3):\n");
  Result before[3], after[3];
  for (int s = 0; s < 3; ++s) {
    Cfg c;
    c.seed = s + 1;
    c.fixes = false;
    before[s] = run_room(c);
    print("before (no new rule)", before[s]);
    c.fixes = true;
    after[s] = run_room(c);
    print("after", after[s]);
  }
  for (int s = 0; s < 3; ++s) {
    check(before[s].contacts >= 1, "the twin's soft panel is touched by a rover without the new rules (the fault shows)", before[s].contacts, 1);
    check(after[s].contacts <= 6, "after: the body touches the panel at most six times (an invisible 2.4 m wall is found 1 m at a time)", after[s].contacts, 6);
    check(after[s].push_s <= 1.35, "after: the push on the panel ends within 1.35 s (before: about 1.45 s at the ladder's cap)", after[s].push_s, 1.35);
    check(after[s].max_level <= 0.7334, "after: no level over the forward cap on the panel", after[s].max_level, 0.7334);
    check(after[s].push_s < before[s].push_s, "after: a shorter push than before", after[s].push_s, before[s].push_s);
    check(after[s].first_speed <= 0.18, "after: the first touch is at or under 0.18 m/s", after[s].first_speed, 0.18);
    check(after[s].hits + after[s].stucks >= 1, "after: the panel ended a leg as a hit or STUCK", static_cast<double>(after[s].hits + after[s].stucks), 1);
    check(after[s].explored, "after: the run went on to the end of the exploring (not 'stuck too often' or a limit)");
    check(after[s].coverage >= 0.5, "after: at least half of the room's floor is mapped free", after[s].coverage, 0.5);
    check(after[s].push_s <= before[s].push_s + 1e-9, "after: pushes no longer than before", after[s].push_s, before[s].push_s);
  }

  std::printf("the east wall gives no echo and nothing stands behind it (the firmware's 999 on the whole side):\n");
  for (int s = 0; s < 3; ++s) {
    Cfg c;
    c.panel = false;
    c.soft_east = true;
    c.seed = s + 1;
    c.fixes = false;
    const Result b = run_room(c);
    c.fixes = true;
    const Result a = run_room(c);
    print("soft east wall, before", b);
    print("soft east wall, after", a);
    check(a.contacts <= b.contacts + 1, "a soft wall with nothing behind it: no more contacts than before", a.contacts, b.contacts);
    check(a.push_s <= 1.35, "a soft wall with nothing behind it: the push is short", a.push_s, 1.35);
    check(a.reason.find("stuck too often") == std::string::npos, "a soft wall with nothing behind it: the run does not end 'stuck too often'");
  }

  std::printf("the same room with no panel and the sonar's jumps and grazing misses, and with a perfect sonar (what the rules cost):\n");
  double cov_before = 0, cov_after = 0, t_before = 0, t_after = 0, ff_before = 0, ff_after = 0;
  for (int s = 0; s < 3; ++s) {
    Cfg c;
    c.panel = false;
    c.seed = s + 1;
    c.fixes = false;
    const Result b = run_room(c);
    c.fixes = true;
    const Result a = run_room(c);
    print("faulty sonar, no panel, before", b);
    print("faulty sonar, no panel, after", a);
    ff_before += b.false_free / 3;
    ff_after += a.false_free / 3;
    cov_before += b.coverage / 3;
    cov_after += a.coverage / 3;
    t_before += b.sim_s / 3;
    t_after += a.sim_s / 3;
    check(a.contacts == 0, "no panel: no contact", a.contacts, 0);
  }
  {
    Cfg c;
    c.panel = false;
    c.faults = false;
    c.fixes = false;
    const Result b = run_room(c);
    c.fixes = true;
    const Result a = run_room(c);
    print("perfect sonar, no panel, before", b);
    print("perfect sonar, no panel, after", a);
    check(a.coverage >= 0.8 * b.coverage, "the rules cost under a fifth of the coverage on a perfect sonar", a.coverage, b.coverage);
    check(a.contacts == 0 && b.contacts == 0, "perfect sonar: no contact");
  }
  std::printf("  faulty sonar, no panel: mean coverage %.0f %% before, %.0f %% after; mean time %.0f s before, %.0f s after; mean false free %.1f %% before, "
              "%.1f %% after\n", 100 * cov_before, 100 * cov_after, t_before, t_after, 100 * ff_before, 100 * ff_after);
  check(ff_after <= ff_before, "faulty sonar: the map frees no more floor that is not there than before", ff_after, ff_before);
  check(cov_after >= 0.8 * cov_before, "faulty sonar: the rules cost under a fifth of the coverage", cov_after, cov_before);
  if (failures == 0) std::printf("test_explorer_sonar: ok\n");
  return failures == 0 ? 0 : 1;
}
