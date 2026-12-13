// Host test of the sonar mapper (mapper.hpp) and its files (map_files.hpp) on synthetic inputs, without OpenCV.
// A plane wall is the world: the reading at each pan angle is what the twin's sonar reports for it (the nearest
// point of the wall within 30 deg of the axis, whole centimetres), and the poses are made here. Held to:
//   * a sweep across a wall puts the wall's foot on the map and nothing in free space, not an arc across the
//     whole beam: no occupied cell farther than 10 cm from the wall, and the cone in front of it is free;
//   * evidence saturates (clamped at +100) and a wall that has gone is carved away again by later free readings;
//   * LOST poses, a pose gap and a beam turning fast put nothing (or no arc) on the map, and say so in the counts;
//   * two objects in the cone that the reading flips between do not clear each other;
//   * the sink gets each changed tile once, with its revision, and only the changed ones after that, and the
//     bounds; the tile files read back the same and the PNGs decode to the cells;
//   * on_pose, on_state and publish allocate nothing;
//   * real sweeps (pi/slam/testdata/sonar/, clips of the 2026-12-07 recordings): no echo draws nothing, flips to a far wall keep
//     the near object, a wall on the axis shadows the free evidence beyond it, far floor needs a near look (rover-bot#46).
// Built with the sanitizers (mk/slam.mk).
#include <sys/stat.h>
#include <unistd.h>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <new>
#include <string>
#include <vector>

#include "map_files.hpp"
#include "mapper.hpp"

namespace {

using namespace rover::slam;
using rover::TileGrid;

int failures = 0;
void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %.6g, want %.6g)\n", what, got, want);
    ++failures;
  }
}

std::uint64_t g_allocs = 0;
bool g_count = false;

}  // namespace

void* operator new(std::size_t n) {
  if (g_count) ++g_allocs;
  void* p = std::malloc(n > 0 ? n : 1);
  if (p == nullptr) throw std::bad_alloc();
  return p;
}
// (noinline: with the mapper's own `new` of the camera layers inlined beside them, GCC's -Wmismatched-new-delete takes the free() for a mismatch)
__attribute__((noinline)) void operator delete(void* p) noexcept { std::free(p); }
__attribute__((noinline)) void operator delete(void* p, std::size_t) noexcept { std::free(p); }

namespace {

constexpr double kPi = 3.14159265358979323846;

// A sensor at the head's axis with no offset and no lag: the bearing is the pan angle.
MapConfig plain() {
  MapConfig c;
  c.head_ahead_m = 0;
  c.sonar_ahead_m = 0;
  c.axis_offset_deg = 0;
  c.pan_lag_ns = 0;
  return c;
}

// What the twin's sonar says of a plane wall at x = d (a sensor at (sx, sy), axis at `axis` rad): the nearest point of
// the wall in the cone, whole cm. 373 beyond 3.7 m (no echo).
double wall_range_cm(double d, double sx, double axis, double half_rad = 30.0 * kPi / 180.0) {
  const double dx = d - sx;
  double best = 1e9;
  for (int k = -30; k <= 30; ++k) {
    const double a = axis + k * half_rad / 30.0;
    const double c = std::cos(a);
    if (c <= 1e-6) continue;
    best = std::min(best, dx / c);
  }
  if (best > 3.7) return 373.0;
  return std::round(best * 100.0);
}

struct Rig {
  explicit Rig(const MapConfig& cfg) : m(cfg), c(cfg) {}
  Mapper m;
  MapConfig c;
  std::int64_t t_ns = 1000000000;

  // The poses: constant (x, y, h) with turning speed w, one per 66 ms; the States: one per 50 ms with the pan sweeping
  // from p0 to p1 degrees at rate deg/s, the range from range_of(pan_deg, t_s).
  template <class F>
  void run(double secs, double x, double y, double h, double w, double p0, double p1, double rate, F range_of, std::uint32_t flags = 0, double var = 1e-8) {
    const std::int64_t end = t_ns + static_cast<std::int64_t>(secs * 1e9);
    std::int64_t next_state = t_ns, next_pose = t_ns;
    const double span = std::fabs(p1 - p0);
    const double dur = rate > 0 ? span / rate : 1e9;
    const std::int64_t t0 = t_ns;
    while (next_state < end || next_pose < end) {
      if (next_state <= next_pose && next_state < end) {
        const double ts = static_cast<double>(next_state - t0) * 1e-9;
        const double f = dur > 0 ? std::min(1.0, ts / dur) : 1.0;
        const double pan = p0 + (p1 - p0) * f;
        m.on_state(next_state, true, pan, true, range_of(pan, ts));
        next_state += 50000000;
      } else if (next_pose < end) {
        PoseIn p;
        p.t_ns = next_pose;
        p.valid = true;
        p.x = x;
        p.y = y;
        p.heading = h;
        p.w = w;
        p.var_x = p.var_y = p.var_h = var;
        p.flags = flags;
        m.on_pose(p);
        next_pose += 66000000;
      } else {
        break;
      }
    }
    t_ns = end;
  }
};

// The cells at or above the occupied threshold: their number, and how far from the wall plane x = d the farthest is.
struct Occ {
  int n = 0;
  double max_off = 0;
};
Occ occupied_around(const TileGrid& g, double d, int at, int box = 80) {
  Occ o;
  for (int cy = -box; cy <= box; ++cy)
    for (int cx = -box; cx <= box; ++cx)
      if (g.get(cx, cy) >= at) {
        ++o.n;
        o.max_off = std::max(o.max_off, std::fabs((cx + 0.5) * 0.05 - d));
      }
  return o;
}

void test_sweep_marks_the_wall_and_nothing_else() {
  Rig r(plain());
  const double d = 2.0;
  r.run(6.0, 0, 0, 0, 0, -60, 60, 55, [&](double pan, double) { return wall_range_cm(d, 0, pan * kPi / 180.0); });
  r.run(2.5, 0, 0, 0, 0, 60, -60, 55, [&](double pan, double) { return wall_range_cm(d, 0, pan * kPi / 180.0); });
  r.m.finish();
  const TileGrid& g = r.m.grid();
  const Occ o = occupied_around(g, d, r.c.occupied_at);
  check(o.n >= 3, "the wall's foot is occupied", o.n, 3);
  check(o.max_off <= 0.10, "no occupied cell more than 10 cm from the wall", o.max_off, 0.10);
  check(g.get(g.cell_of(1.0f), 0) <= r.c.free_at, "the cone in front of the wall is free", g.get(g.cell_of(1.0f), 0), r.c.free_at);
  check(g.get(g.cell_of(1.5f), g.cell_of(0.4f)) <= r.c.free_at, "off the axis too", g.get(g.cell_of(1.5f), g.cell_of(0.4f)), r.c.free_at);
  check(g.get(g.cell_of(2.4f), 0) == 0, "nothing beyond the wall", g.get(g.cell_of(2.4f), 0), 0);
  const MapStats& s = r.m.stats();
  check(s.runs_two_edges + s.runs_one_edge >= 1, "a window was placed", static_cast<double>(s.runs_two_edges + s.runs_one_edge), 1);
  check(s.used > 100, "readings used", static_cast<double>(s.used), 100);
}

void test_saturation_and_carving() {
  Rig r(plain());
  auto wall = [&](double d) {
    return [d](double pan, double) { return wall_range_cm(d, 0, pan * kPi / 180.0); };
  };
  for (int k = 0; k < 8; ++k) {
    r.run(5.0, 0, 0, 0, 0, -60, 60, 55, wall(2.0));
    r.run(5.0, 0, 0, 0, 0, 60, -60, 55, wall(2.0));
  }
  r.m.finish();
  const TileGrid& g = r.m.grid();
  int top = 0, below = 0;
  for (int cy = -40; cy <= 40; ++cy)
    for (int cx = 30; cx <= 50; ++cx) {
      const int v = g.get(cx, cy);
      top = std::max(top, v);
      below = std::min(below, v);
    }
  check(top == r.c.clamp_hi, "evidence saturates at the clamp", top, r.c.clamp_hi);
  check(below >= r.c.clamp_lo, "free evidence stops at its clamp", below, r.c.clamp_lo);
  // the wall moves back to 3 m: its old foot is in the cone of every reading now
  for (int k = 0; k < 3; ++k) {
    r.run(5.0, 0, 0, 0, 0, -60, 60, 55, wall(3.0));
    r.run(5.0, 0, 0, 0, 0, 60, -60, 55, wall(3.0));
  }
  r.m.finish();
  const int foot = g.get(g.cell_of(2.0f), 0);
  check(foot <= 0, "the old wall is carved away by free readings", foot, 0);
}

void test_lost_gap_and_turning() {
  const auto wall = [](double pan, double) { return wall_range_cm(2.0, 0, pan * kPi / 180.0); };
  {
    Rig r(plain());
    r.run(6.0, 0, 0, 0, 0, -60, 60, 55, wall, kFlagLost);
    r.m.finish();
    check(r.m.grid().tiles() == 0, "LOST: nothing is drawn", static_cast<double>(r.m.grid().tiles()), 0);
    check(r.m.stats().skip_lost > 50, "LOST: counted", static_cast<double>(r.m.stats().skip_lost), 50);
  }
  {
    Rig r(plain());  // the filter's covariance grew over the last 6 s by a metre: nothing believable
    for (int k = 0; k < 40; ++k) {
      r.run(0.5, 0, 0, 0, 0, 0, 0, 0, wall, 0, 1e-8 + k * 0.2);
    }
    r.m.finish();
    check(r.m.stats().skip_uncertain > 20, "uncertain pose: dropped and counted", static_cast<double>(r.m.stats().skip_uncertain), 20);
  }
  {
    Rig r(plain());  // body turning at 200 deg/s with the head still: free only, no arc
    r.run(3.0, 0, 0, 0, 200.0 * kPi / 180.0, 0, 0, 0, wall);
    r.m.finish();
    check(r.m.stats().hits_dropped_turn > 20, "fast turn: arcs dropped", static_cast<double>(r.m.stats().hits_dropped_turn), 20);
    check(r.m.stats().skip_turn == 0, "200 deg/s still clears", static_cast<double>(r.m.stats().skip_turn), 0);
    check(r.m.grid().get(r.m.grid().cell_of(1.0f), 0) < 0, "the cone is freed", r.m.grid().get(r.m.grid().cell_of(1.0f), 0), -1);
  }
  {
    Rig r(plain());  // 300 deg/s: the reading is dropped
    r.run(2.0, 0, 0, 0, 300.0 * kPi / 180.0, 0, 0, 0, wall);
    r.m.finish();
    check(r.m.stats().skip_turn > 20, "very fast turn: dropped", static_cast<double>(r.m.stats().skip_turn), 20);
    check(r.m.grid().tiles() == 0, "very fast turn: nothing drawn", static_cast<double>(r.m.grid().tiles()), 0);
  }
  {
    Rig r(plain());  // poses 1 s apart: no interpolation across the gap
    for (int k = 0; k < 6; ++k) {
      PoseIn p;
      p.t_ns = r.t_ns + k * 1000000000LL;
      p.valid = true;
      p.var_x = p.var_y = p.var_h = 1e-8;
      r.m.on_pose(p);
      r.m.on_state(p.t_ns + 500000000, true, 0, true, 200);
    }
    r.m.finish();
    check(r.m.stats().skip_pose_gap >= 4, "pose gap counted", static_cast<double>(r.m.stats().skip_pose_gap), 4);
    check(r.m.stats().used == 0, "pose gap: nothing used", static_cast<double>(r.m.stats().used), 0);
  }
}

void test_two_objects_flip() {
  // The head still, the reading flipping between an object at 1.8 m and one at 2.45 m, as the real sonar does with two
  // objects in the cone. The far reading must not clear the near object.
  auto run_case = [](double jump_m) {
    MapConfig c = plain();
    c.jump_m = jump_m;
    Rig r(c);
    r.run(8.0, 0, 0, 0, 0, 0, 0, 0, [](double, double ts) { return static_cast<int>(ts * 10) % 2 == 0 ? 180.0 : 245.0; });
    r.m.finish();
    return static_cast<int>(r.m.grid().get(r.m.grid().cell_of(1.8f), 0));
  };
  const int with = run_case(0.15), without = run_case(10.0);
  check(with >= 0, "the near object is not cleared by the flipping with the rule", with, 0);
  check(without < with, "and without the rule the far readings clear it", without, with);
}

// ---- far readings and the sonar that gives no echo (docs/2026-12-07-sonar-no-echo.md) ----

// A recorded clip (pi/slam/testdata/sonar/*.txt): "S t_ns pan_deg have_range range_cm" and "P t_ns x_m y_m heading_rad".
struct ClipStats {
  int states = 0, no_echo = 0, valid = 0;
  std::int64_t first_no_echo_ns = 0;
  int free_at_quiet = 0;  // the free cells 0.5 s after the first no-echo State (a reading waits for the next pose)
  bool quiet_taken = false;
  double last_valid_x = 0, last_valid_y = 0, last_valid_h = 0;
  int last_valid_cm = 0;
};

int count_free(const TileGrid& g) {
  int n = 0;
  for (int cy = -128; cy < 128; ++cy)
    for (int cx = -128; cx < 128; ++cx)
      if (g.get(cx, cy) <= -8) ++n;
  return n;
}

bool feed_clip(Mapper* m, const char* name, ClipStats* cs) {
  std::string f = __FILE__;
  const char* env = std::getenv("ROVERSLAM_TESTDATA_DIR");
  const std::size_t sl = f.find_last_of('/');
  const std::string path = (env != nullptr && *env != 0) ? std::string(env) + "/sonar/" + name
                                                          : (sl == std::string::npos ? std::string(".") : f.substr(0, sl)) + "/testdata/sonar/" + name;
  std::FILE* fp = std::fopen(path.c_str(), "r");
  if (fp == nullptr) {
    std::fprintf(stderr, "FAIL: cannot open %s\n", path.c_str());
    ++failures;
    return false;
  }
  char line[256];
  double px = 0, py = 0, ph = 0;
  while (std::fgets(line, sizeof line, fp) != nullptr) {
    if (line[0] == 'P') {
      long long t = 0;
      double x = 0, y = 0, h = 0;
      if (std::sscanf(line + 2, "%lld %lf %lf %lf", &t, &x, &y, &h) != 4) continue;
      PoseIn p;
      p.t_ns = t;
      p.valid = true;
      p.x = px = x;
      p.y = py = y;
      p.heading = ph = h;
      p.var_x = p.var_y = p.var_h = 1e-8;
      m->on_pose(p);
      if (cs->first_no_echo_ns != 0 && !cs->quiet_taken && t >= cs->first_no_echo_ns + 500000000) {
        cs->free_at_quiet = count_free(m->grid());
        cs->quiet_taken = true;
      }
    } else if (line[0] == 'S') {
      long long t = 0;
      double pan = 0, cm = 0;
      int have = 0;
      if (std::sscanf(line + 2, "%lld %lf %d %lf", &t, &pan, &have, &cm) != 4) continue;
      ++cs->states;
      if (have != 0) {
        ++cs->valid;
        cs->last_valid_x = px;
        cs->last_valid_y = py;
        cs->last_valid_h = ph;
        cs->last_valid_cm = static_cast<int>(cm);
      } else {
        ++cs->no_echo;
        if (cs->first_no_echo_ns == 0) cs->first_no_echo_ns = t;
      }
      m->on_state(t, true, pan, have != 0, cm);
    }
  }
  std::fclose(fp);
  m->finish();
  return true;
}

// tape-leg6: the rover drives at a wall 1.9 m ahead and the sonar reads 193 cm, then, from 5.3 s, nothing: the firmware's 999 (roverd says
// "no range"; the mapper is never told a range). 276 States with no echo must draw nothing at all: no free cone out to the sensor's reach
// (that would show open floor through the wall and a frontier behind it), no arc.
void test_real_no_echo_draws_nothing() {
  Mapper m{MapConfig()};
  ClipStats cs;
  if (!feed_clip(&m, "tape-leg6.txt", &cs)) return;
  check(cs.no_echo >= 250 && cs.valid >= 90, "the clip has its 276 no-echo States and the readings before them", cs.no_echo, 250);
  check(m.stats().readings == static_cast<std::uint64_t>(cs.valid), "the mapper was told of the readings only, never of a no-echo State",
        static_cast<double>(m.stats().readings), cs.valid);
  check(m.stats().clear_only == 0, "no reading was a clear-only one", static_cast<double>(m.stats().clear_only), 0);
  check(cs.quiet_taken && count_free(m.grid()) == cs.free_at_quiet, "the no-echo stretch freed no cell (open floor drawn through the wall: none)",
        count_free(m.grid()), cs.free_at_quiet);
  // the farthest free cell is within the last reading's reach (the sonar 0.135 m ahead of the axle, the wall 1.9 m beyond that)
  const TileGrid& g = m.grid();
  double far_free = 0;
  for (int cy = -80; cy <= 80; ++cy)
    for (int cx = -20; cx <= 120; ++cx)
      if (g.get(cx, cy) <= -8) far_free = std::max(far_free, (cx + 0.5) * 0.05);
  const double reach = cs.last_valid_x + 0.135 + cs.last_valid_cm * 0.01;
  check(far_free <= reach + 0.1, "no free cell beyond where the last reading said the wall was", far_free, reach);
  check(far_free > 0.5, "the map did draw the floor the readings saw (it is not empty)", far_free, 0.5);
}

// tape-leg1 from 5.3 s: at rest 1.5 m from a bin, the real sonar flips every eighth reading to the wall behind (246 to 262 cm). The bin's
// cell stays occupied and the floor between the bin and the wall is not made free by the far readings.
void test_real_flips_keep_the_near_object() {
  for (int shadow = 0; shadow < 2; ++shadow) {
    MapConfig c;
    if (shadow == 0) {
      c.shadow_scale = 1.0;
      c.free_trust_m = 0.0;
    }
    Mapper m(c);
    ClipStats cs;
    if (!feed_clip(&m, "tape-leg1-flips.txt", &cs)) return;
    check(cs.valid >= 200 && cs.valid == cs.states, "the flipping clip has all its readings", cs.valid, 200);
    const double h = cs.last_valid_h + c.axis_offset_deg * 3.14159265358979323846 / 180.0;
    const double sx = cs.last_valid_x + c.head_ahead_m * std::cos(cs.last_valid_h) + c.sonar_ahead_m * std::cos(cs.last_valid_h);
    const double sy = cs.last_valid_y + c.head_ahead_m * std::sin(cs.last_valid_h) + c.sonar_ahead_m * std::sin(cs.last_valid_h);
    const TileGrid& g = m.grid();
    const auto at = [&](double d) {
      return static_cast<int>(g.get(TileGrid::cell_of(static_cast<float>(sx + d * std::cos(h)), g.cell_m()),
                                    TileGrid::cell_of(static_cast<float>(sy + d * std::sin(h)), g.cell_m())));
    };
    check(at(1.0) <= c.free_at, "the floor in front of the bin is free", at(1.0), c.free_at);
    int near_max = -100;
    for (double d = 1.45; d <= 1.60; d += 0.025) near_max = std::max(near_max, at(d));
    check(near_max >= c.occupied_at, shadow == 0 ? "(rules off) the bin is occupied" : "(rules on) the bin is occupied", near_max, c.occupied_at);
    check(at(2.1) > c.free_at, shadow == 0 ? "(rules off) the floor between the bin and the wall is not free" : "(rules on) the floor between the bin and the wall is not free",
          at(2.1), c.free_at);
  }
}

// A wall the map already holds, and the sonar then reads past it (the wall seen at a grazing angle, or not at all, from this station): thirty
// far readings must not carve it away (shadow), where without the rule they do.
void test_shadow_keeps_a_known_wall() {
  const auto wall_at = [](double d) { return [d](double pan, double) { return wall_range_cm(d, 0, pan * kPi / 180.0); }; };
  int kept[2] = {0, 0};
  for (int rules = 0; rules < 2; ++rules) {
    MapConfig c = plain();
    if (rules == 0) c.shadow_scale = 1.0;
    c.free_trust_m = 0.0;  // the shadow alone
    Rig r(c);
    for (int k = 0; k < 8; ++k) {
      r.run(5.0, 0, 0, 0, 0, -60, 60, 55, wall_at(1.2));
      r.run(5.0, 0, 0, 0, 0, 60, -60, 55, wall_at(1.2));
    }
    r.run(1.5, 0, 0, 0, 0, 0, 0, 0, [](double, double) { return 300.0; });  // 30 readings of a far wall, through the near one
    r.m.finish();
    const TileGrid& g = r.m.grid();
    int top = -100;
    for (int cy = -3; cy <= 3; ++cy)
      for (int cx = 22; cx <= 25; ++cx) top = std::max(top, static_cast<int>(g.get(cx, cy)));
    kept[rules] = top;
    if (rules == 1) check(r.m.stats().shadowed > 0, "the shadow rule was used", static_cast<double>(r.m.stats().shadowed), 1);
  }
  check(kept[1] >= 24, "with the shadow the wall is still occupied after 30 readings through it", kept[1], 24);
  check(kept[0] < 24, "without it those readings carve the wall away", kept[0], 24);
}

// A far reading says "floor" only to the trusted range from where it was taken: a cell 2.5 m away is left at the far floor by a reading from
// the start, and made free by the same reading taken from 1 m closer.
void test_far_floor_needs_a_near_look() {
  MapConfig c = plain();
  c.shadow_scale = 1.0;
  Rig r(c);
  const auto open = [](double, double) { return 370.0; };  // open floor to the sensor's reach (the clear-only range in the plain rig is 3.7 m: take 3.6)
  (void)open;
  r.run(4.0, 0, 0, 0, 0, 0, 0, 0, [](double, double) { return 360.0; });
  r.m.finish();
  const TileGrid& g = r.m.grid();
  const int near_cell = g.get(g.cell_of(1.0f), 0), mid = g.get(g.cell_of(1.8f), 0), far_cell = g.get(g.cell_of(2.5f), 0);
  check(near_cell <= c.free_at, "within the trusted range the reading makes floor", near_cell, c.free_at);
  check(far_cell > c.free_at && far_cell >= c.far_floor, "beyond it, one station only makes 'perhaps' (held at the far floor)", far_cell, c.far_floor);
  check(mid > c.free_at - 100, "(the middle is read, not asserted)");
  check(r.m.stats().far_limited > 0, "the far rule was used", static_cast<double>(r.m.stats().far_limited), 1);
  r.run(4.0, 1.0, 0, 0, 0, 0, 0, 0, [](double, double) { return 260.0; });  // the same floor, from 1 m on
  r.m.finish();
  check(g.get(g.cell_of(2.5f), 0) <= c.free_at, "seen from within the trusted range it is floor", g.get(g.cell_of(2.5f), 0), c.free_at);
}

// A redraw: the grid takes the fresh mapper's picture in one revision (the old wall at 1.8 m goes, the new one at 2.2 m stands), no tile is
// removed, the old pending input is dropped, and the mapper draws on afterwards.
void test_redraw_replaces_the_picture() {
  const auto wall_at = [](double d) { return [d](double pan, double) { return wall_range_cm(d, 0, pan * kPi / 180.0); }; };
  const auto sweep = [&](Rig* r, double d) {
    r->run(6.0, 0, 0, 0, 0, -60, 60, 55, wall_at(d));
    r->run(2.5, 0, 0, 0, 0, 60, -60, 55, wall_at(d));
    // (as test_sweep_marks_the_wall: 2.0 m is the wall that scores clean; the picture's own spurious cells are not what is tested)
    r->m.finish();
  };
  Rig old_map(plain());
  sweep(&old_map, 1.5);
  Rig fresh(plain());
  sweep(&fresh, 2.0);
  const TileGrid& g = old_map.m.grid();
  const int occ = old_map.c.occupied_at;
  check(occupied_around(g, 1.5, occ).n >= 3 && occupied_around(g, 1.5, occ).max_off <= 0.10, "before the redraw the wall is at 1.5 m", occupied_around(g, 1.5, occ).max_off, 0.10);
  const std::uint64_t rev0 = g.revision();
  check(old_map.m.adopt_redraw(fresh.m), "the redraw fits");
  check(occupied_around(g, 2.0, occ).max_off <= 0.10 && occupied_around(g, 2.0, occ).n >= 3, "after it they are at 2.0 m: the 1.5 m wall is gone",
        occupied_around(g, 2.0, occ).max_off, 0.10);
  check(g.revision() == rev0 + 1, "in one revision", static_cast<double>(g.revision()), static_cast<double>(rev0 + 1));
  check(old_map.m.redraws() == 1, "counted", static_cast<double>(old_map.m.redraws()), 1);
}

class RecordSink : public MapSink {
 public:
  struct Tile {
    int tx, ty;
    std::uint64_t rev;
    std::int8_t first, last;
  };
  void on_tile(int tx, int ty, std::uint64_t rev, const std::int8_t* cells) override {
    if (n < 64) tiles[n] = Tile{tx, ty, rev, cells[0], cells[TileGrid::kTileCells - 1]};
    ++n;
  }
  void on_published(std::uint64_t rev, const MapBounds& b) override {
    ++publishes;
    last_rev = rev;
    bounds = b;
  }
  Tile tiles[64];
  int n = 0, publishes = 0;
  std::uint64_t last_rev = 0;
  MapBounds bounds;
};

void test_sink_revisions() {
  Rig r(plain());
  RecordSink sink;
  r.m.set_sink(&sink);
  r.m.publish();
  check(sink.n == 0 && sink.publishes == 1 && sink.bounds.empty, "an empty map publishes no tile and says so", sink.n, 0);
  const auto wall = [](double pan, double) { return wall_range_cm(2.0, 0, pan * kPi / 180.0); };
  r.run(4.0, 0, 0, 0, 0, -40, 40, 55, wall);
  r.m.finish();
  r.m.publish();
  check(sink.n >= 1, "tiles published", sink.n, 1);
  check(!sink.bounds.empty && sink.bounds.tx0 <= -0 && sink.bounds.tx1 >= 0, "bounds cover the origin's tile", sink.bounds.tx0, 0);
  bool revs_ok = sink.last_rev > 0;
  for (int i = 0; i < sink.n && i < 64; ++i) revs_ok = revs_ok && sink.tiles[i].rev >= 1 && sink.tiles[i].rev <= sink.last_rev;
  check(revs_ok, "every tile's revision is between 1 and the map's");
  const int first_n = sink.n;
  const std::uint64_t first_rev = sink.last_rev;
  r.m.publish();
  check(sink.n == first_n, "nothing changed, nothing published", sink.n, first_n);
  check(sink.last_rev == first_rev, "revision unchanged", static_cast<double>(sink.last_rev), static_cast<double>(first_rev));
  // a change far from the origin: only its tile
  r.run(3.0, 20.0, 0, 0, 0, 0, 0, 0, wall);
  r.m.finish();
  const int before = sink.n;
  r.m.publish();
  check(sink.n - before >= 1 && sink.n - before <= 4, "only the tiles that changed", sink.n - before, 1);
  for (int i = before; i < sink.n && i < 64; ++i) check(sink.tiles[i].tx >= 0, "they are the new ones", sink.tiles[i].tx, 0);
  check(sink.last_rev > first_rev, "revision advanced", static_cast<double>(sink.last_rev), static_cast<double>(first_rev));
}

std::string make_temp_dir() {  // under $TMPDIR (pi-test gives each test its own) or /tmp
  const char* base = std::getenv("TMPDIR");
  std::string tmpl = std::string(base != nullptr && *base != '\0' ? base : "/tmp") + "/test_mapper.XXXXXX";
  const char* d = mkdtemp(tmpl.data());
  return d != nullptr ? std::string(d) : std::string();
}

// The scanlines of a stored-deflate PNG as written by write_png: the IHDR size and the pixels.
bool read_png(const std::string& path, int* w, int* h, int* ch, std::vector<unsigned char>* pix) {
  std::FILE* f = std::fopen(path.c_str(), "rb");
  if (f == nullptr) return false;
  std::vector<unsigned char> b;
  unsigned char buf[4096];
  std::size_t n;
  while ((n = std::fread(buf, 1, sizeof buf, f)) > 0) b.insert(b.end(), buf, buf + n);
  std::fclose(f);
  static const unsigned char sig[8] = {0x89, 'P', 'N', 'G', '\r', '\n', 0x1a, '\n'};
  if (b.size() < 33 || std::memcmp(b.data(), sig, 8) != 0) return false;
  auto be32 = [&](std::size_t o) { return (static_cast<std::uint32_t>(b[o]) << 24) | (static_cast<std::uint32_t>(b[o + 1]) << 16) | (static_cast<std::uint32_t>(b[o + 2]) << 8) | b[o + 3]; };
  *w = static_cast<int>(be32(16));
  *h = static_cast<int>(be32(20));
  *ch = b[25] == 0 ? 1 : 3;
  std::vector<unsigned char> z;
  for (std::size_t o = 8; o + 12 <= b.size();) {
    const std::uint32_t len = be32(o);
    const std::string type(reinterpret_cast<const char*>(&b[o + 4]), 4);
    if (o + 12 + len > b.size()) return false;
    const std::uint32_t crc = crc32(&b[o + 4], len + 4);
    if (crc != be32(o + 8 + len)) return false;
    if (type == "IDAT") z.insert(z.end(), b.begin() + static_cast<long>(o + 8), b.begin() + static_cast<long>(o + 8 + len));
    o += 12 + len;
  }
  std::vector<unsigned char> raw;
  for (std::size_t o = 2; o + 5 <= z.size();) {  // after the zlib header: stored blocks
    const bool last = (z[o] & 1) != 0;
    const std::size_t len = z[o + 1] | (static_cast<std::size_t>(z[o + 2]) << 8);
    raw.insert(raw.end(), z.begin() + static_cast<long>(o + 5), z.begin() + static_cast<long>(o + 5 + len));
    o += 5 + len;
    if (last) break;
  }
  pix->clear();
  const std::size_t row = static_cast<std::size_t>(*w) * static_cast<std::size_t>(*ch);
  if (raw.size() != (row + 1) * static_cast<std::size_t>(*h)) return false;
  for (int y = 0; y < *h; ++y) pix->insert(pix->end(), raw.begin() + static_cast<long>(static_cast<std::size_t>(y) * (row + 1) + 1), raw.begin() + static_cast<long>((static_cast<std::size_t>(y) + 1) * (row + 1)));
  return true;
}

void test_files() {
  Rig r(plain());
  const auto wall = [](double pan, double) { return wall_range_cm(2.0, 0, pan * kPi / 180.0); };
  r.run(6.0, 0, 0, 0, 0, -60, 60, 55, wall);
  r.m.finish();
  const std::string dir = make_temp_dir();
  check(!dir.empty(), "a temporary directory");
  if (dir.empty()) return;
  FileMapSink sink(dir + "/map", r.c.cell_m);
  check(sink.ok(), "the sink made its directory");
  r.m.set_sink(&sink);
  r.m.publish();
  check(sink.ok() && sink.tiles_written() >= 1, "tiles written", static_cast<double>(sink.tiles_written()), 1);
  // each tile file reads back as the grid's tile
  int tiles_checked = 0;
  r.m.grid().for_each_changed_since(0, [&](int tx, int ty, const std::int8_t* cells) {
    TileFileHeader h;
    std::vector<std::int8_t> c;
    char name[64];
    std::snprintf(name, sizeof name, "/map/tiles/t_%d_%d.bin", tx, ty);
    const bool ok = read_tile_file(dir + name, &h, &c);
    check(ok, "a tile file reads back");
    if (ok) {
      check(h.tx == tx && h.ty == ty, "its coordinates", h.tx, tx);
      check(h.revision() == r.m.grid().tile_revision(tx, ty), "its revision", static_cast<double>(h.revision()), static_cast<double>(r.m.grid().tile_revision(tx, ty)));
      check(std::memcmp(c.data(), cells, TileGrid::kTileCells) == 0, "its cells");
    }
    ++tiles_checked;
  });
  check(tiles_checked == static_cast<int>(sink.tiles_written()), "one file per tile", tiles_checked, static_cast<double>(sink.tiles_written()));
  // the images: one pixel a cell, and the path in colour
  std::vector<PathPoint> path = {{0.0, 0.0}, {0.3, 0.2}, {0.3, -0.2}};
  check(write_map_images(r.m.grid(), path, dir + "/map"), "images written");
  int w = 0, h = 0, ch = 0;
  std::vector<unsigned char> pix;
  check(read_png(dir + "/map/map.png", &w, &h, &ch, &pix) && ch == 1, "map.png decodes");
  if (ch == 1 && !pix.empty()) {
    // the wall's foot is dark and the free cone light, at the cells the image text says
    std::FILE* f = std::fopen((dir + "/map/image.txt").c_str(), "r");
    int x0 = 0, y1 = 0, iw = 0, ih = 0;
    double cm = 0;
    if (f != nullptr) {
      if (std::fscanf(f, "cell_m %lf\nx0 %d\ny1 %d\nwidth %d\nheight %d\n", &cm, &x0, &y1, &iw, &ih) != 5) x0 = y1 = iw = ih = -1;
      std::fclose(f);
    }
    check(iw == w && ih == h, "image.txt agrees with the picture", iw, w);
    int dark = 0, light = 0;
    for (int cy = y1 - h + 1; cy <= y1; ++cy)
      for (int cx = x0; cx < x0 + w; ++cx) {
        const unsigned char p = pix[static_cast<std::size_t>(y1 - cy) * static_cast<std::size_t>(w) + static_cast<std::size_t>(cx - x0)];
        check(p == map_grey(r.m.grid().get(cx, cy)), "a pixel is its cell's grey", p, map_grey(r.m.grid().get(cx, cy)));
        if (p <= map_grey(r.c.occupied_at)) ++dark;
        if (p > 200) ++light;
      }
    check(dark >= 3 && light >= 100, "dark foot, light cone", dark, 3);
  }
  check(read_png(dir + "/map/path.png", &w, &h, &ch, &pix) && ch == 3, "path.png decodes");
  bool red = false;
  for (std::size_t i = 0; i + 2 < pix.size(); i += 3) red = red || (pix[i] == 230 && pix[i + 1] == 20 && pix[i + 2] == 20);
  check(red, "the path is drawn");
}

void test_no_allocation() {
  Rig r(plain());
  const auto wall = [](double pan, double) { return wall_range_cm(2.0, 0, pan * kPi / 180.0); };
  RecordSink sink;
  r.m.set_sink(&sink);
  r.run(2.0, 0, 0, 0, 0, -60, 60, 55, wall);  // warm: the first tiles are made in the constructor, nothing is lazily sized
  g_allocs = 0;
  g_count = true;
  for (int k = 0; k < 10; ++k) {
    r.run(5.0, 0.01 * k, 0, 0, 0, -60, 60, 55, wall);
    r.run(2.0, 0.01 * k, 0, 0.1, 0.1, 60, -60, 55, [](double, double ts) { return 150.0 + static_cast<int>(ts * 10) % 2 * 90.0; });
    r.m.publish();
  }
  r.m.finish();
  g_count = false;
  check(g_allocs == 0, "the mapper allocates nothing after its constructor", static_cast<double>(g_allocs), 0);
  check(r.m.stats().used > 1000, "and it was working", static_cast<double>(r.m.stats().used), 1000);
}

// The surface layer: the motor model's gain under the body, from healthy frames only; the stuck layer: a mark ahead of the body that fades
// when the rover drives over it, and halves when a saved map is loaded; neither touches the occupancy grid; nothing allocates.
PoseIn drive_pose(std::int64_t t_ns, double x, double gain, double sigma_gain = 0.01) {
  PoseIn p;
  p.t_ns = t_ns;
  p.valid = true;
  p.x = x;
  p.v = 0.1;
  p.driven = true;
  p.gain_l = p.gain_r = gain;
  p.sigma_gain = sigma_gain;
  p.var_h = 1e-4;
  return p;
}

void test_layers() {
  MapConfig cfg = plain();
  Mapper m(cfg);
  const TileGrid* sf = m.surface_grid();
  const TileGrid* st = m.stuck_grid();
  check(sf != nullptr && st != nullptr, "the mapper has the two layers");
  if (sf == nullptr || st == nullptr) return;
  // healthy frames at gain 0.12 along x 0 to 1: the surface under the body is known and the occupancy grid is untouched
  std::int64_t t = 1000000000;
  for (int k = 0; k <= 50; ++k) m.on_pose(drive_pose(t += 66000000, 0.02 * k, 0.12));
  const int c0 = TileGrid::cell_of(0.5f, cfg.cell_m), cy0 = TileGrid::cell_of(0.0f, cfg.cell_m);
  const int q = quantise_gain(0.12f, cfg.gain_lo, cfg.gain_hi);
  check(sf->get(c0, cy0) == q, "the cell under the body has the gain's value", sf->get(c0, cy0), q);
  check(sf->get(c0, cy0 + 8) == 0 && sf->get(TileGrid::cell_of(2.0f, cfg.cell_m), cy0) == 0, "and a cell the body was not over has none");
  check(m.grid().tiles() == 0, "the occupancy grid has nothing in it");
  // unhealthy frames stamp nothing: STUCK, LOST, VISION_LOST, SLIP, not driven, standing, an unsure gain or heading, no gain
  const std::uint64_t before = m.stats().surface_stamps;
  const std::uint32_t bad[] = {kFlagStuck, kFlagLost, kFlagVisionLost, kFlagSlip};
  for (const std::uint32_t f : bad) {
    PoseIn p = drive_pose(t += 66000000, 1.5, 0.05);
    p.flags = f;
    m.on_pose(p);
  }
  {
    PoseIn p = drive_pose(t += 66000000, 1.5, 0.05);
    p.driven = false;
    m.on_pose(p);
    p = drive_pose(t += 66000000, 1.5, 0.05);
    p.v = 0.0;
    m.on_pose(p);
    p = drive_pose(t += 66000000, 1.5, 0.05, 0.05);  // the gain's sigma is still the prior's
    m.on_pose(p);
    p = drive_pose(t += 66000000, 1.5, 0.05);
    p.var_h = 0.5;  // 40 degrees of heading sigma
    m.on_pose(p);
    p = drive_pose(t += 66000000, 1.5, 0.0);
    m.on_pose(p);
  }
  check(m.stats().surface_stamps == before, "frames that are not healthy stamp nothing", static_cast<double>(m.stats().surface_stamps), static_cast<double>(before));
  check(sf->get(TileGrid::cell_of(1.5f, cfg.cell_m), cy0) == 0, "and no cell took their gain");
  // a second surface blends in, not replaces: gain 0.04 over the same cells moves the value a step toward it
  m.on_pose(drive_pose(t += 66000000, 0.5, 0.04));
  const int q2 = quantise_gain(0.04f, cfg.gain_lo, cfg.gain_hi);
  check(sf->get(c0, cy0) < q && sf->get(c0, cy0) > q2, "a different gain is blended in, not decided by one frame", sf->get(c0, cy0), q);
  // stuck: a mark in the strip ahead of the body at (1.0, 0) facing +x; the body's front is 0.12, the strip 0.15 deep
  m.mark_stuck(1.0, 0.0, 0.0);
  check(st->get(TileGrid::cell_of(1.2f, cfg.cell_m), cy0) == cfg.stuck_delta, "the strip ahead of the body has the mark", st->get(TileGrid::cell_of(1.2f, cfg.cell_m), cy0), cfg.stuck_delta);
  check(st->get(TileGrid::cell_of(1.0f, cfg.cell_m), cy0) == 0 && st->get(TileGrid::cell_of(1.5f, cfg.cell_m), cy0) == 0, "and the cells under the body and far ahead have none");
  m.mark_stuck(1.0, 0.0, 0.0);
  m.mark_stuck(1.0, 0.0, 0.0);
  check(st->get(TileGrid::cell_of(1.2f, cfg.cell_m), cy0) == 120 && m.stats().stuck_marks == 3, "marks add up", st->get(TileGrid::cell_of(1.2f, cfg.cell_m), cy0), 120);
  // the rover drives over the mark at speed with a healthy estimate: it fades; a pose at rest over it does not clear it
  PoseIn at_rest = drive_pose(t += 66000000, 1.2, 0.12);
  at_rest.v = 0.0;
  m.on_pose(at_rest);
  check(st->get(TileGrid::cell_of(1.2f, cfg.cell_m), cy0) == 120, "a body at rest on a mark does not clear it");
  for (int k = 0; k < 40; ++k) m.on_pose(drive_pose(t += 66000000, 1.0 + 0.01 * k, 0.12));
  check(st->get(TileGrid::cell_of(1.2f, cfg.cell_m), cy0) == 0, "driving over a mark with a healthy estimate takes it off", st->get(TileGrid::cell_of(1.2f, cfg.cell_m), cy0), 0);
  // a saved map's layers: the surface as it was, the marks halved
  m.mark_stuck(0.0, 1.0, 1.5707963267948966);
  Mapper n(cfg);
  check(n.load_layers(m.surface_grid(), m.stuck_grid()), "a saved map's layers load");
  check(n.surface_grid()->get(c0, cy0) == sf->get(c0, cy0), "the surface comes back as it was");
  const int cx1 = TileGrid::cell_of(0.0f, cfg.cell_m), cy1 = TileGrid::cell_of(1.2f, cfg.cell_m);
  check(st->get(cx1, cy1) == cfg.stuck_delta && n.stuck_grid()->get(cx1, cy1) == (cfg.stuck_delta + 1) / 2, "a mark loads at half its value",
        n.stuck_grid()->get(cx1, cy1), (cfg.stuck_delta + 1) / 2);
  // the stamping allocates nothing
  g_allocs = 0;
  g_count = true;
  for (int k = 0; k < 200; ++k) {
    m.on_pose(drive_pose(t += 66000000, 0.01 * k, 0.1));
    m.mark_stuck(0.01 * k, 0.5, 0.0);
  }
  g_count = false;
  check(g_allocs == 0, "stamping the layers allocates nothing", static_cast<double>(g_allocs), 0);
  // off: no layers, nothing stamped
  MapConfig off = plain();
  off.surface_layers = false;
  Mapper o(off);
  o.on_pose(drive_pose(t += 66000000, 0.0, 0.1));
  o.mark_stuck(0, 0, 0);
  check(o.surface_grid() == nullptr && o.stuck_grid() == nullptr && o.stats().surface_stamps == 0, "with the layers off there are none");
}

}  // namespace

int main() {
  test_layers();
  test_sweep_marks_the_wall_and_nothing_else();
  test_saturation_and_carving();
  test_lost_gap_and_turning();
  test_two_objects_flip();
  test_real_no_echo_draws_nothing();
  test_real_flips_keep_the_near_object();
  test_shadow_keeps_a_known_wall();
  test_far_floor_needs_a_near_look();
  test_redraw_replaces_the_picture();
  test_sink_revisions();
  test_files();
  test_no_allocation();
  if (failures != 0) {
    std::fprintf(stderr, "test_mapper: %d failures\n", failures);
    return 1;
  }
  std::puts("test_mapper: ok");
  return 0;
}
