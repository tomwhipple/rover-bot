// Host test of the way home as the driven path backwards (pi/slam/retrace.hpp, rover-bot#149): the shortest way over a trail's own graph (a loop is skipped,
// a jump breaks the path unless its two sides are within the corridor of each other), the staging point, the legs (corners are cut only inside the corridor),
// and the statuses that send the explorer to its ring of places. Trails are made with the real Trail container, 5 cm / 5 degrees apart.
#include <cmath>
#include <cstdio>

#include "retrace.hpp"

namespace {

using namespace rover::slam;

int failures = 0;
void check(bool ok, const char* what, double a = 0, double b = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (%.6g vs %.6g)\n", what, a, b);
    ++failures;
  }
}

using Tr = Trail<2048>;
using Rt = Retrace<2048>;

// Drives a straight line from the last place to (x, y) in 1 cm steps (the trail keeps 5 cm ones).
struct Driver {
  Tr trail;
  double x = 0, y = 0;
  std::uint32_t t = 0;
  void start(double sx, double sy) {
    x = sx;
    y = sy;
    trail.add(static_cast<float>(x), static_cast<float>(y), 0.0f, t += 100, false);
  }
  void to(double nx, double ny) {
    const double len = std::hypot(nx - x, ny - y);
    const int n = static_cast<int>(std::ceil(len / 0.01));
    const double h = std::atan2(ny - y, nx - x);
    for (int i = 1; i <= n; ++i)
      trail.add(static_cast<float>(x + (nx - x) * i / n), static_cast<float>(y + (ny - y) * i / n), static_cast<float>(h), t += 100, false);
    x = nx;
    y = ny;
  }
  // The estimate was corrected: the next pose is at (nx, ny), not a drive.
  void jump(double nx, double ny) {
    x = nx;
    y = ny;
    trail.add(static_cast<float>(x), static_cast<float>(y), 0.0f, t += 100, false);
  }
};

const auto kSeesAll = [](double, double) { return true; };

double path_len(const Rt& r, double px, double py) {
  double len = 0, x = px, y = py;
  for (std::size_t i = 0; i < r.waypoints(); ++i) {
    len += std::hypot(r.wx(i) - x, r.wy(i) - y);
    x = r.wx(i);
    y = r.wy(i);
  }
  return len;
}

// Out from the marker (0, 0) along +x to (2, 0), a loop round a square back to (2, 0), then south to (2, -1.5): the rover stands at the end.
void loop_test() {
  Driver d;
  d.start(0, 0);
  d.to(2, 0);
  d.to(3, 0);
  d.to(3, 1);
  d.to(2, 1);
  d.to(2, 0);
  d.to(2, -1.5);
  Rt r;
  r.load(d.trail);
  RetraceParams p;
  const RetraceStatus s = r.plan(2, -1.5, 0, 0, p, kSeesAll, nullptr, nullptr, 0);
  check(s == RetraceStatus::kOk, "loop: planned", static_cast<double>(static_cast<int>(s)), 0);
  // the way: north 1.5 m to the corner, west to the staging point 0.85 m from the marker: 2.65 m, not the whole trail backwards (8.5 m)
  check(std::fabs(r.path_m() - 2.65) < 0.12, "loop: the loop is skipped: the path is 2.65 m", r.path_m(), 2.65);
  check(std::fabs(r.stage_x() - 0.85) < 0.04 && std::fabs(r.stage_y()) < 0.03, "loop: the staging point is on the path 0.85 m from the marker", r.stage_x(), 0.85);
  check(std::fabs(r.stage_dist_m() - 0.85) < 0.04, "loop: its distance from the marker", r.stage_dist_m(), 0.85);
  check(r.waypoints() >= 3 && r.waypoints() <= 6, "loop: a handful of legs", static_cast<double>(r.waypoints()), 4);
  check(path_len(r, 2, -1.5) < 2.65 * 1.08, "loop: the legs are no longer than the path", path_len(r, 2, -1.5), 2.65);
  // every waypoint is on the driven path and every leg of one metre or less
  double x = r.wx(0), y = r.wy(0);
  bool legs_ok = true, on_path = true;
  for (std::size_t i = 0; i < r.waypoints(); ++i) {
    if (r.gap_to_path(r.wx(i), r.wy(i)) > 0.02) on_path = false;
    if (std::hypot(r.wx(i) - x, r.wy(i) - y) > p.leg_max_m + 1e-6) legs_ok = false;
    if (i > 0 && !r.in_corridor(x, y, r.wx(i), r.wy(i), p.corridor_m + 1e-6)) legs_ok = false;
    x = r.wx(i);
    y = r.wy(i);
  }
  check(on_path, "loop: every waypoint is on the driven path");
  check(legs_ok, "loop: every leg is at most a metre and inside the corridor");
  // the corner at (2, 0) is not cut across the unknown floor: some waypoint is within a few cm of it
  bool corner = false;
  for (std::size_t i = 0; i < r.waypoints(); ++i)
    if (std::hypot(r.wx(i) - 2.0, r.wy(i)) < 0.12) corner = true;
  check(corner, "loop: the corner of the path is a waypoint (no corner cut outside the corridor)");
  check(r.in_corridor(2, -1.5, 2, 0, 0.1) && !r.in_corridor(2, -1.5, 0, 0, 0.1), "corridor: along the path yes, across the corner no");
  check(r.gap_to_path(1.0, 0.5) > 0.45 && r.gap_to_path(1.0, 0.03) < 0.05, "gap to the path");
}

// A corrected estimate: the path jumps. With the new side on top of the old one (within the corridor in the current frame) the way home goes across;
// with it 0.5 m off, the two sides are not one path.
void jump_test() {
  RetraceParams p;
  for (int near = 1; near >= 0; --near) {
    Driver d;
    d.start(0, 0);
    d.to(2, 0);
    d.jump(1.0, near ? 0.04 : 2.0);
    d.to(1.0, near ? -1.0 : 3.0);  // (away from the first side: it must not cross it; the far side's own points are out of the marker's range)
    Rt r;
    r.load(d.trail);
    const RetraceStatus s = r.plan(d.x, d.y, 0, 0, p, kSeesAll, nullptr, nullptr, 0);
    if (near) {
      check(s == RetraceStatus::kOk, "jump, sides within the corridor: planned", static_cast<double>(static_cast<int>(s)), 0);
      check(std::fabs(r.path_m() - (1.04 + 0.15)) < 0.15, "jump, near: across it to the staging point", r.path_m(), 1.19);
      check(r.stage_x() < 1.0, "jump, near: the staging point is on the first side", r.stage_x(), 1.0);
    } else {
      check(s == RetraceStatus::kNoStage, "jump, sides apart: the first side's points are out of reach", static_cast<double>(static_cast<int>(s)), static_cast<double>(static_cast<int>(RetraceStatus::kNoStage)));
    }
  }
}

// The staging point: the one nearest the staging distance; one that cannot see the marker is not taken; with none in range, no staging point.
void stage_test() {
  RetraceParams p;
  Driver d;
  d.start(0, 0);
  d.to(3, 0);
  Rt r;
  r.load(d.trail);
  check(r.plan(3, 0, 0, 0, p, kSeesAll, nullptr, nullptr, 0) == RetraceStatus::kOk, "stage: planned");
  check(std::fabs(r.stage_x() - 0.85) < 0.04, "stage: 0.85 m from the marker", r.stage_x(), 0.85);
  const auto behind = [](double x, double) { return x >= 0.95; };  // something between the marker and the nearer points
  check(r.plan(3, 0, 0, 0, p, behind, nullptr, nullptr, 0) == RetraceStatus::kOk, "stage: planned past a blocked line of sight");
  check(r.stage_x() >= 0.94 && r.stage_x() < 1.05, "stage: the nearest point that sees the marker", r.stage_x(), 0.95);
  const auto none = [](double, double) { return false; };
  check(r.plan(3, 0, 0, 0, p, none, nullptr, nullptr, 0) == RetraceStatus::kNoStage, "stage: none sees the marker: no staging point");
  const double bx[1] = {0.85}, by[1] = {0.0};
  check(r.plan(3, 0, 0, 0, p, kSeesAll, bx, by, 1) == RetraceStatus::kOk && std::fabs(r.stage_x() - 0.85) > 0.25, "stage: a given-up place is not taken again", r.stage_x(), 0.85);
  check(r.plan(3, 0, 5.0, 0, p, kSeesAll, nullptr, nullptr, 0) == RetraceStatus::kNoStage, "stage: a marker out of range of the whole path");
  // a staging point at the rover's own place: no legs to drive beyond the start
  check(r.plan(0.85, 0, 0, 0, p, kSeesAll, nullptr, nullptr, 0) == RetraceStatus::kOk && r.path_m() < 0.05, "stage: standing on it", r.path_m(), 0);
}

void status_test() {
  RetraceParams p;
  Rt r;
  Tr empty;
  r.load(empty);
  check(r.plan(0, 0, 0, 0, p, kSeesAll, nullptr, nullptr, 0) == RetraceStatus::kNoTrail, "status: no trail");
  Driver d;
  d.start(0, 0);
  d.to(2, 0);
  r.load(d.trail);
  check(r.plan(1, 2.0, 0, 0, p, kSeesAll, nullptr, nullptr, 0) == RetraceStatus::kNotOnPath, "status: 2 m from the path is not on it");
  check(r.start_gap_m() > 1.9, "status: and says how far", r.start_gap_m(), 2.0);
  check(r.plan(1, 0.4, 0, 0, p, kSeesAll, nullptr, nullptr, 0) == RetraceStatus::kOk, "status: 0.4 m off the path joins it");
}

// A long out-and-back trail thinned to legs: a 40 m path is a few dozen waypoints, not a thousand.
void long_test() {
  Driver d;
  d.start(0, 0);
  for (int k = 0; k < 8; ++k) {
    d.to(5.0 * (k % 2 == 0 ? 1 : 0), 0.0 + 0.4 * (k + 1));
  }
  d.to(0, 0.4 * 9);
  Rt r;
  r.load(d.trail);
  RetraceParams p;
  const RetraceStatus s = r.plan(d.x, d.y, 0, 0, p, kSeesAll, nullptr, nullptr, 0);
  check(s == RetraceStatus::kOk, "long: planned", static_cast<double>(static_cast<int>(s)), 0);
  check(r.waypoints() < 80, "long: thinned to legs", static_cast<double>(r.waypoints()), 80);
  check(r.nodes() > 300, "long: the trail has many points", static_cast<double>(r.nodes()), 300);
}

}  // namespace

int main() {
  loop_test();
  jump_test();
  stage_test();
  status_test();
  long_test();
  if (failures != 0) {
    std::fprintf(stderr, "test_retrace: %d failure(s)\n", failures);
    return 1;
  }
  std::printf("test_retrace: ok\n");
  return 0;
}
