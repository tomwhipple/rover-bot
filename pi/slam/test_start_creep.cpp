// Host test of the creeping first leg's settings and its choice of direction (start_creep.hpp, rover-bot#149, docs/2026-12-28-creep-first-leg.md), over maps
// made here. The leg itself, on the kinematic rover with every stop, is start_creep_tests() of test_explorer_camera.cpp.
//
//   direction    the way with the most known floor beyond the creep; round the unknown when it can, over it when it must; the smaller turn on a tie
//   refused      an occupied cell or a mark on the way; too little known floor beyond; a heading tried from here (again from somewhere else)
//   the setting  "off" by default, takes "on"; and what it needs beside it (seen, camera only, the near stop, the tilt stop, a new map)
#include <unistd.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>

#include "../rover_conf.hpp"
#include "start_creep.hpp"

namespace {

using namespace rover::slam;
using rover::TileGrid;

int failures = 0;
void check(bool ok, const std::string& what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %g, want %g)\n", what.c_str(), got, want);
    ++failures;
  }
}

constexpr double kDeg = 3.14159265358979323846 / 180.0;

// Sets every cell whose middle `in(x, y)` holds to v.
template <class In>
void paint(TileGrid* g, int v, const In& in) {
  for (int cy = -30; cy < 30; ++cy)
    for (int cx = -30; cx < 30; ++cx)
      if (in((cx + 0.5) * 0.05, (cy + 0.5) * 0.05)) g->add(cx, cy, v - g->get(cx, cy));
}
// Whether (x, y) is within half_deg of the bearing deg from the start, r0 to r1 m away.
bool in_sector(double x, double y, double deg, double half_deg, double r0, double r1) {
  const double r = std::hypot(x, y);
  return r >= r0 && r <= r1 && std::fabs(std::remainder(std::atan2(y, x) - deg * kDeg, 360 * kDeg)) <= half_deg * kDeg;
}

const auto kNothingRefused = [](double, double) { return false; };

struct Ask {
  double x = 0, y = 0, facing_deg = 0;
  const StartCreepTry* tried = nullptr;
  std::size_t n = 0;
};
template <class Refused>
bool way(const TileGrid& g, const Ask& a, const Refused& refused, StartCreepWay* w) {
  return start_creep_way(g, a.x, a.y, a.facing_deg * kDeg, StartCreepParams(), 0.10, 0.095, 8, -8, a.tried, a.n, refused, w);
}
double off_deg(const StartCreepWay& w, double deg) { return std::fabs(std::remainder(w.heading - deg * kDeg, 360 * kDeg)) / kDeg; }

void direction() {
  StartCreepWay w;
  {  // known floor beyond the strip on one side only, the rover facing elsewhere; the strip itself unknown all round
    TileGrid g;
    paint(&g, -30, [](double x, double y) { return in_sector(x, y, 90, 35, 0.30, 1.1); });
    check(way(g, Ask{0, 0, -20}, kNothingRefused, &w) && off_deg(w, 90) <= 15, "the way is over the unknown strip to the known floor beyond it", w.heading / kDeg, 90);
    check(w.unknown_m > 0.2, "... and the unknown on it is said", w.unknown_m, 0.2);
  }
  {  // floor on two sides: 0.45 to 0.65 m of it ahead, all of it to the left
    TileGrid g;
    paint(&g, -30, [](double x, double y) { return in_sector(x, y, 90, 35, 0.30, 1.1) || in_sector(x, y, 0, 35, 0.30, 0.72); });
    check(way(g, Ask{}, kNothingRefused, &w) && off_deg(w, 90) <= 15, "the more known floor beyond wins over the smaller turn", w.heading / kDeg, 90);
  }
  {  // floor all round but for an unknown patch ahead, where a post would be left unknown: round it
    TileGrid g;
    paint(&g, -30, [](double x, double y) { return std::hypot(x, y) < 1.1 && !(x > 0.15 && x < 0.30 && std::fabs(y) < 0.10); });
    check(way(g, Ask{}, kNothingRefused, &w) && off_deg(w, 0) >= 30, "with floor all round, the way is round the unknown", off_deg(w, 0), 30);
    check(w.unknown_m < 0.01, "... with none of it on the way", w.unknown_m, 0);
  }
  {  // floor all round: where it faces
    TileGrid g;
    paint(&g, -30, [](double x, double y) { return std::hypot(x, y) < 1.1; });
    check(way(g, Ask{0, 0, 37}, kNothingRefused, &w) && off_deg(w, 37) < 1e-6, "all the same: straight on, no turn", w.heading / kDeg, 37);
  }
}

void refused() {
  StartCreepWay w;
  TileGrid g;
  paint(&g, -30, [](double x, double y) { return in_sector(x, y, 0, 25, 0, 1.1); });
  check(way(g, Ask{}, kNothingRefused, &w) && off_deg(w, 0) < 25, "one lane of floor: along it", off_deg(w, 0), 0);
  // marks and off-limits areas, as the explorer says them; it is asked about the way to where the body's front ends
  double longest = 0;
  check(!way(g, Ask{}, [&](double, double len) { longest = len; return true; }, &w), "every way refused by the explorer: none");
  check(std::fabs(longest - 0.295) < 1e-9, "... asked as far as the front goes", longest, 0.295);
  // tried from here, and from somewhere else
  StartCreepTry t;
  t.heading = w.heading = 0;
  check(!way(g, Ask{0, 0, 0, &t, 1}, kNothingRefused, &w) || off_deg(w, 0) >= 30 - 1e-6, "a heading tried from here is not tried again", off_deg(w, 0), 30);
  t.x = 0.25;
  check(way(g, Ask{0, 0, 0, &t, 1}, kNothingRefused, &w) && off_deg(w, 0) < 25, "... but one tried from somewhere else is", off_deg(w, 0), 0);
  // an occupied cell on the way: at the side the body's margin reaches, and in the last of the front's way
  for (const double at : {0.12, 0.28}) {
    TileGrid b;
    paint(&b, -30, [](double x, double y) { return in_sector(x, y, 0, 25, 0, 1.1); });
    paint(&b, 30, [&](double x, double y) { return std::fabs(x - at) < 0.03 && std::fabs(y - 0.06) < 0.03; });
    paint(&b, 30, [&](double x, double y) { return std::fabs(x - at) < 0.03 && std::fabs(y + 0.06) < 0.03; });
    check(!way(b, Ask{}, kNothingRefused, &w) || off_deg(w, 0) > 25, "an occupied cell on the way refuses it", at, off_deg(w, 0));
  }
  // an occupied cell beyond the creep ends the floor that counts: a wall at 0.40 m leaves too little
  TileGrid wall;
  paint(&wall, -30, [](double x, double y) { return in_sector(x, y, 0, 25, 0, 1.1); });
  paint(&wall, 30, [](double x, double) { return x > 0.40 && x < 0.46; });
  check(!way(wall, Ask{}, kNothingRefused, &w), "a wall just beyond the creep: none");
  // nothing known at all
  check(!way(TileGrid(), Ask{}, kNothingRefused, &w), "nothing known beyond: none");
}

void the_setting() {
  check(!StartCreepParams().enabled, "off by default");
  check(StartCreepParams().len_m >= 0.15 && StartCreepParams().len_m <= 0.20, "0.15 to 0.20 m", StartCreepParams().len_m, 0.2);
  const std::string path = "/tmp/rover-start-creep-" + std::to_string(static_cast<long>(::getpid())) + ".conf";
  ::setenv("ROVER_CONF", path.c_str(), 1);
  const auto value = [&](const char* line) {
    std::FILE* f = std::fopen(path.c_str(), "w");
    if (f == nullptr) return std::string("no file");
    std::fputs(line, f);
    std::fclose(f);
    return rover_conf::read("test_start_creep").at("slam_start_creep");
  };
  check(value("") == "off", "slam_start_creep is \"off\" by default");
  check(value("slam_start_creep = on\n") == "on", "slam_start_creep takes \"on\"");
  std::remove(path.c_str());
  check(start_creep_no_effect(true, true, true, true, true) == nullptr, "seen, camera only, near, tilt stop, new map: in effect");
  check(start_creep_no_effect(true, false, true, true, true) != nullptr, "slam_start_strip = declare: no effect");
  check(start_creep_no_effect(false, true, true, true, true) != nullptr, "a sonar: no effect");
  check(start_creep_no_effect(true, true, false, true, true) != nullptr, "the far stop: no effect");
  check(start_creep_no_effect(true, true, true, false, true) != nullptr, "the tilt stop only watched, or off: no effect");
  check(start_creep_no_effect(true, true, true, true, false) != nullptr, "a continued map: no effect");
}

}  // namespace

int main() {
  direction();
  refused();
  the_setting();
  if (failures != 0) {
    std::fprintf(stderr, "test_start_creep: %d failures\n", failures);
    return 1;
  }
  std::puts("test_start_creep: ok");
  return 0;
}
