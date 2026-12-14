// Host test of the time-of-flight sensor's geometry (tof_geometry.hpp), its model of what a zone returns (tof_world.hpp, the rule the twin's
// sim/tof_model.py follows) and the mapper's rays (tof_map.hpp through mapper.hpp), rover-bot#143. Held to:
//   * the zones: 5.625 degrees apart, the lower rows meet the floor at 0.46, 0.66 and 1.12 m and the fourth at 3.4 m (h = 0.165 m); a pitch error
//     moves the farther rows' floor by more than the near ones' (and classify() widens the floor's tolerance by that);
//   * the model: a wall at 2 m is in every level row, a floor row sees the floor, a 3 % black target at 2 m answers nothing, a shiny wall at a slant
//     answers nothing, dark and light change the range, and a seed gives the same frame twice;
//   * the map: a wall is marked at its range and the cone in front of it freed, a floor row paints no wall, a doorway stays free and the room beyond
//     it is seen, a chair leg thinner than a zone marks the whole cone's width (the cone is what the sensor knows), a frame with no target frees only
//     the near strip, a drop marks where the floor should be, and nothing is drawn behind a wall.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <random>

#include "mapper.hpp"
#include "tof_geometry.hpp"
#include "tof_record.hpp"
#include "tof_world.hpp"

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

constexpr double kPi = 3.14159265358979323846;

TofMount bare_mount() {
  TofMount m;  // the old mast's height (this test's numbers are for h = 0.165 m; the new head's are in test_mount_geometry.cpp), no offset
  m.height_m = 0.165;
  m.ahead_m = 0;
  m.left_m = 0;
  return m;
}

MapConfig tof_cfg() {
  MapConfig c;
  c.head_ahead_m = 0;
  c.sonar_ahead_m = 0;
  c.axis_offset_deg = 0;
  c.pan_lag_ns = 0;
  c.tof.enabled = true;
  c.tof.mount = bare_mount();
  return c;
}

TofObject wall(double x0, double y0, double x1, double y1, double rho = 0.5) {
  TofObject o;
  o.x0 = x0;
  o.y0 = y0;
  o.x1 = x1;
  o.y1 = y1;
  o.height = 1.0;
  o.rho = rho;
  return o;
}

struct Rig {
  explicit Rig(const MapConfig& cfg) : m(cfg), c(cfg), geom(cfg.tof.mount, 8) { w.p.noise_scale = 0; }
  Mapper m;
  MapConfig c;
  TofGeometry geom;
  TofWorld w;
  std::mt19937_64 rng{7};
  std::int64_t t = 1000000000;

  void run(int frames, double x = 0, double y = 0, double h = 0, bool use_frames = true) {
    for (int k = 0; k < frames; ++k) {
      PoseIn p;
      p.t_ns = t;
      p.valid = true;
      p.x = x;
      p.y = y;
      p.heading = h;
      p.var_x = p.var_y = p.var_h = 1e-8;
      m.on_pose(p);
      m.on_state(t, true, 0.0, false, 0);
      if (use_frames) m.on_tof_frame(w.frame(geom, x, y, h, static_cast<std::uint64_t>(t + 33000000), &rng));
      t += 66000000;
    }
    m.on_pose([&] {
      PoseIn p;
      p.t_ns = t + 200000000;
      p.valid = true;
      p.x = x;
      p.y = y;
      p.heading = h;
      p.var_x = p.var_y = p.var_h = 1e-8;
      return p;
    }());
    m.on_state(t + 300000000, true, 0.0, false, 0);
    m.finish();
  }
  int at(double x, double y) const {
    const TileGrid& g = m.grid();
    return g.get(g.cell_of(static_cast<float>(x)), g.cell_of(static_cast<float>(y)));
  }
  int occupied_count(double x0, double x1, double y0, double y1) const {
    int n = 0;
    for (double x = x0; x <= x1; x += 0.05)
      for (double y = y0; y <= y1; y += 0.05)
        if (at(x, y) >= c.occupied_at) ++n;
    return n;
  }
};

void test_geometry() {
  TofGeometry g(bare_mount(), 8);
  check(std::fabs(g.zone(0, 0).az - g.zone(0, 1).az - 5.625 * kPi / 180.0) < 1e-4, "zones are 5.625 degrees apart");
  check(g.column_az(0) > 0 && g.column_az(7) < 0, "column 0 is the left one");
  check(g.zone(0, 3).floor_slant > 1e8f && g.zone(3, 3).floor_slant > 1e8f, "the upper rows and the level ones do not meet the floor");
  // the rows below the axis meet the floor at the horizontal distance h / tan(depression)
  const double d4 = g.floor_horiz_m(4, 3, 4.0), d5 = g.floor_horiz_m(5, 3, 4.0), d6 = g.floor_horiz_m(6, 3, 4.0), d7 = g.floor_horiz_m(7, 3, 4.0);
  check(std::fabs(d7 - 0.46) < 0.03, "the lowest row meets the floor at 0.46 m", d7, 0.46);
  check(std::fabs(d6 - 0.66) < 0.04, "the next at 0.66 m", d6, 0.66);
  check(std::fabs(d5 - 1.12) < 0.06, "the next at 1.12 m", d5, 1.12);
  check(d4 > 3.0 && d4 < 3.8, "the fourth at about 3.4 m", d4, 3.4);
  // a pitch error moves the far rows' floor by more
  TofMount up = bare_mount();
  up.pitch_deg = 1.0;
  TofGeometry gu(up, 8);
  const double s7 = std::fabs(gu.floor_horiz_m(7, 3, 4.0) - d7), s5 = std::fabs(gu.floor_horiz_m(5, 3, 4.0) - d5);
  check(s5 > 3.0 * s7, "one degree of pitch moves the far floor row several times the near one", s5, 3.0 * s7);
  TofRules r;
  check(g.floor_tolerance_m(g.zone(5, 3), r, 0.02) > 2.0 * g.floor_tolerance_m(g.zone(7, 3), r, 0.02), "the tolerance follows the lever");
}

void test_record() {
  for (const int side : {8, 4}) {
    TofFrame f;
    f.side = static_cast<std::uint8_t>(side);
    f.boot_ns = 77;
    for (int k = 0; k < side * side; ++k) {
      f.range_mm[static_cast<std::size_t>(k)] = static_cast<std::uint16_t>(100 + k);
      f.sigma_mm[static_cast<std::size_t>(k)] = static_cast<std::uint16_t>(k);
      f.status[static_cast<std::size_t>(k)] = 5;
      f.valid[static_cast<std::size_t>(k)] = static_cast<std::uint8_t>(k & 1);
    }
    unsigned char buf[kTofRecordMax];
    const std::size_t n = encode_tof(f, buf);
    check(n == 8 + static_cast<std::size_t>(side * side) * 6, "the record's size", static_cast<double>(n), 0);
    TofFrame g;
    check(decode_tof(77, buf, n, &g) && g.side == side && g.range_mm == f.range_mm && g.valid == f.valid && g.boot_ns == 77, "a record reads back");
    check(!decode_tof(77, buf, n - 1, &g), "a short record is refused");
  }
}

void test_model() {
  TofGeometry g(bare_mount(), 8);
  TofWorld w;
  w.p.noise_scale = 0;
  w.objects.push_back(wall(2.0, -3, 2.0, 3));
  std::mt19937_64 rng(1);
  TofFrame f = w.frame(g, 0, 0, 0, 1, &rng);
  check(f.valid[3 * 8 + 3] == 1 && std::fabs(f.range_mm[3 * 8 + 3] - 2000.0) < 20, "a wall at 2 m in a level row", f.range_mm[3 * 8 + 3], 2000);
  check(f.valid[7 * 8 + 3] == 1 && f.range_mm[7 * 8 + 3] < 600, "the lowest row sees the floor near", f.range_mm[7 * 8 + 3], 480);
  w.objects[0].rho = 0.03;
  f = w.frame(g, 0, 0, 0, 1, &rng);
  check(f.valid[3 * 8 + 3] == 0 && f.status[3 * 8 + 3] == 255 && f.range_mm[3 * 8 + 3] == 0, "a 3 % target at 2 m answers nothing");
  w.objects[0].rho = 0.5;
  w.objects[0].shiny = true;
  f = w.frame(g, 0, 0, 0, 1, &rng);
  check(f.valid[3 * 8 + 3] == 1, "a shiny wall square-on answers");
  f = w.frame(g, 0, 0, 40.0 * kPi / 180.0, 1, &rng);
  check(f.valid[3 * 8 + 3] == 0, "... and not at a slant");
  w.objects[0].shiny = false;
  w.objects[0].rho = 0.17;
  w.p.ambient_klux = 5;
  f = w.frame(g, 0, 0, 0, 1, &rng);
  check(f.valid[3 * 8 + 3] == 0, "a 17 % wall at 2 m in 5 kLux is out of range");
  w.p.ambient_klux = 0;
  w.objects[0].rho = 0.54;
  f = w.frame(g, 0, 0, 0, 1, &rng);
  check(f.valid[3 * 8 + 3] == 1, "... and a 54 % one in the dark is in range");
  w.p.noise_scale = 1;
  std::mt19937_64 a(5), b(5);
  const TofFrame f1 = w.frame(g, 0, 0, 0, 1, &a), f2 = w.frame(g, 0, 0, 0, 1, &b);
  check(f1.range_mm == f2.range_mm && f1.status == f2.status, "a seed gives the same frame");
}

void test_mapper_wall() {
  Rig r(tof_cfg());
  r.w.objects.push_back(wall(2.0, -3, 2.0, 3));
  r.run(60);
  check(r.m.tof_range().seq > 30, "frames were dealt with", static_cast<double>(r.m.tof_range().seq), 30);
  check(r.at(2.0, 0) >= r.c.occupied_at, "the wall is marked at 2 m", r.at(2.0, 0), r.c.occupied_at);
  check(r.at(1.0, 0) <= r.c.free_at, "the cone in front is free at 1 m", r.at(1.0, 0), r.c.free_at);
  check(r.at(1.7, 0.3) <= r.c.free_at, "and off the axis", r.at(1.7, 0.3), r.c.free_at);
  check(r.occupied_count(0.1, 1.8, -1.5, 1.5) == 0, "nothing occupied in front of the wall");
  check(r.at(2.5, 0) == 0, "nothing behind it", r.at(2.5, 0), 0);
  const TofRangeIn& in = r.m.tof_range();
  check(in.answered && in.obstacle && !in.drop && std::fabs(in.range_m - 2.0) < 0.1, "the corridor says 2 m", in.range_m, 2.0);
}

void test_floor_rows_paint_no_wall() {
  Rig r(tof_cfg());
  r.run(60);  // an empty room: the floor and the far nothing
  check(r.occupied_count(-1, 4, -2, 2) == 0, "an empty floor paints no wall");
  check(r.at(0.8, 0) <= r.c.free_at, "the floor is free to the farther row's reach", r.at(0.8, 0), r.c.free_at);
  const TofRangeIn& in = r.m.tof_range();
  check(in.answered && !in.obstacle, "no obstacle on a clear floor");
  check(in.clear_to_m >= 1.0, "the corridor is certified free beyond the camera's 1 m", in.clear_to_m, 1.0);
}

void test_doorway() {
  Rig r(tof_cfg());
  r.w.objects.push_back(wall(1.5, -3, 1.5, -0.35));
  r.w.objects.push_back(wall(1.5, 0.35, 1.5, 3));
  r.w.objects.push_back(wall(2.6, -3, 2.6, 3, 0.88));
  r.run(80);
  check(r.at(1.5, 0.0) <= r.c.free_at, "the doorway is free", r.at(1.5, 0), r.c.free_at);
  check(r.at(1.5, -0.5) >= r.c.occupied_at, "the wall beside it is marked", r.at(1.5, -0.5), r.c.occupied_at);
  check(r.at(1.5, 0.5) >= r.c.occupied_at, "both sides", r.at(1.5, 0.5), r.c.occupied_at);
  check(r.occupied_count(2.55, 2.7, -0.1, 0.1) >= 1, "the far wall through it is marked");
  check(r.at(2.0, 0.0) <= r.c.free_at, "the room between is free", r.at(2.0, 0), r.c.free_at);
}

void test_thin_leg() {
  Rig r(tof_cfg());
  TofObject leg;
  leg.post = true;
  leg.cx = 1.0;
  leg.cy = 0.0;
  leg.r = 0.015;  // 3 cm: under a third of a zone's 9.8 cm at 1 m
  leg.height = 0.45;
  leg.rho = 0.6;
  r.w.objects.push_back(leg);
  r.run(80);
  const TofRangeIn& in = r.m.tof_range();
  check(in.answered && in.obstacle && std::fabs(in.range_m - 0.985) < 0.1, "the leg is the corridor's range", in.range_m, 0.985);
  check(r.occupied_count(0.9, 1.1, -0.2, 0.2) >= 2, "the mark is the cone's width, not the leg's");
  check(r.at(0.5, 0) <= r.c.free_at, "and the way up to it is free", r.at(0.5, 0), r.c.free_at);
}

void test_no_target_frame() {
  Rig r(tof_cfg());
  r.w.p.floor_rho = 0.0001;  // the floor does not answer; nothing else in the room
  r.run(60);
  check(r.m.tof_range().status != nullptr && std::string(r.m.tof_range().status) == "blinded", "no zone answers: blinded");
  check(!r.m.tof_range().answered, "and the corridor is not answered");
  check(r.occupied_count(-1, 4, -2, 2) == 0, "a frame with no target paints nothing occupied");
  check(r.at(0.2, 0) <= r.c.free_at, "the near strip is cleared", r.at(0.2, 0), r.c.free_at);
  check(r.at(1.0, 0) == 0, "beyond it nothing is claimed", r.at(1.0, 0), 0);
}

void test_drop() {
  // a ledge: the floor ends at x = 0.9 (no floor, nothing to return: the rows that would meet the floor beyond it see nothing)
  Rig r(tof_cfg());
  TofGeometry g(bare_mount(), 8);
  std::mt19937_64 rng(3);
  TofFrame f = r.w.frame(g, 0, 0, 0, 1, &rng);
  for (int i = 0; i < 8; ++i)
    for (int j = 0; j < 8; ++j) {
      const std::size_t k = static_cast<std::size_t>(i * 8 + j);
      if (i == 5) {  // this row's floor is at 1.12 m: it returns 1.6 m, the floor 0.5 m farther (a step down)
        f.range_mm[k] = static_cast<std::uint16_t>(1.6 / std::cos(g.zone(5, j).el) * 0 + 1.6 * 1000.0);
        f.status[k] = 5;
        f.valid[k] = 1;
      }
    }
  TofFrameRead rd;
  TofMapConfig mc;
  tof_reduce(g, f, mc, &rd);
  check(rd.n_drop >= 6, "a floor row that returns farther than the floor is a drop", rd.n_drop, 8);
  check(rd.col[3].drop && rd.col[3].hit_m > 0.9 && rd.col[3].hit_m < 1.3, "the column marks where the floor should be", rd.col[3].hit_m, 1.12);
  const TofRangeIn in = tof_corridor(rd, g, mc, 0.0);
  check(in.obstacle && in.drop, "the corridor says a drop");
}

}  // namespace

int main() {
  test_geometry();
  test_record();
  test_model();
  test_mapper_wall();
  test_floor_rows_paint_no_wall();
  test_doorway();
  test_thin_leg();
  test_no_target_frame();
  test_drop();
  if (failures != 0) {
    std::fprintf(stderr, "%d failures\n", failures);
    return 1;
  }
  std::printf("test_tof: ok\n");
  return 0;
}
