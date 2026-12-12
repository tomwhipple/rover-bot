// Offline: the way the retrace (pi/slam/retrace.hpp) would take from a pose over a driven path read from files, as numbers (rover-bot#149).
//
//   retrace_tool FILE... --pose X Y [--marker X Y] [--stage-m 0.85]
//
// Each FILE is read in the order given and its poses are offered to the same Trail container the rover uses (5 cm / 5 degrees apart; a step over 25 cm is a
// corrected estimate and starts a segment). A FILE ending in .csv is a run recording's explore-trace.csv (columns t_s, phase, x, y, heading, ...: the explorer's
// pose in the map frame); any other is text, one pose a line, "x y [heading_rad]", a blank line or "break" starting a segment. The plan is made with the
// explorer's defaults and no map (every trail point sees the marker). Prints the trail's size, the staging point, the legs, and the lengths to compare: the
// straight line, the plan's legs, the whole trail backwards. Pose numbers only: no pictures and no frames are read.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "retrace.hpp"

namespace {

using namespace rover::slam;
constexpr std::size_t kCap = 2048;  // the rover's trail capacity (trail_feed.hpp)

struct Feed {
  Trail<kCap> trail;
  std::size_t offered = 0;
  double t = 0;
  void add(double x, double y, double h) {
    t += 0.067;
    ++offered;
    trail.add(static_cast<float>(x), static_cast<float>(y), static_cast<float>(h), static_cast<std::uint32_t>(t * 1000), false);
  }
};

bool read_file(const std::string& name, Feed* feed) {
  std::FILE* f = std::fopen(name.c_str(), "r");
  if (f == nullptr) {
    std::fprintf(stderr, "retrace_tool: cannot open %s\n", name.c_str());
    return false;
  }
  const bool csv = name.size() > 4 && name.compare(name.size() - 4, 4, ".csv") == 0;
  char line[1200];
  bool first = true;
  while (std::fgets(line, sizeof line, f) != nullptr) {
    if (csv) {
      if (first) {  // the header
        first = false;
        continue;
      }
      char* save = nullptr;
      double v[5] = {0, 0, 0, 0, 0};
      int k = 0;
      for (char* tok = strtok_r(line, ",", &save); tok != nullptr && k < 5; tok = strtok_r(nullptr, ",", &save), ++k) v[k] = std::atof(tok);
      if (k >= 5) feed->add(v[2], v[3], v[4]);
      continue;
    }
    if (line[0] == '\n' || std::strncmp(line, "break", 5) == 0) {
      feed->trail.break_segment();
      continue;
    }
    double x = 0, y = 0, h = 0;
    const int n = std::sscanf(line, "%lf %lf %lf", &x, &y, &h);
    if (n >= 2) feed->add(x, y, n >= 3 ? h : 0.0);
  }
  std::fclose(f);
  return true;
}

}  // namespace

int main(int argc, char** argv) {
  double px = 0, py = 0, mx = 0, my = 0;
  bool have_pose = false;
  RetraceParams p;
  std::vector<std::string> files;
  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--pose") == 0 && i + 2 < argc) {
      px = std::atof(argv[i + 1]);
      py = std::atof(argv[i + 2]);
      have_pose = true;
      i += 2;
    } else if (std::strcmp(argv[i], "--marker") == 0 && i + 2 < argc) {
      mx = std::atof(argv[i + 1]);
      my = std::atof(argv[i + 2]);
      i += 2;
    } else if (std::strcmp(argv[i], "--stage-m") == 0 && i + 1 < argc) {
      p.stage_m = std::atof(argv[i + 1]);
      i += 1;
    } else if (argv[i][0] == '-') {
      std::fprintf(stderr, "retrace_tool: unknown argument %s\n", argv[i]);
      return 2;
    } else {
      files.push_back(argv[i]);
    }
  }
  if (!have_pose || files.empty()) {
    std::fprintf(stderr, "usage: retrace_tool FILE... --pose X Y [--marker X Y] [--stage-m 0.85]\n");
    return 2;
  }
  static Feed feed;
  for (const std::string& f : files)
    if (!read_file(f, &feed)) return 2;
  const Trail<kCap>& trail = feed.trail;
  std::printf("trail: %zu poses offered, %zu kept (spacing now %.2f m), the trail's own length %.1f m\n", feed.offered, trail.size(), static_cast<double>(trail.spacing_m()),
              static_cast<double>(trail.path_length_m()));
  static Retrace<kCap> rt;
  rt.load(trail);
  const auto sees = [](double, double) { return true; };
  const RetraceStatus st = rt.plan(px, py, mx, my, p, sees, nullptr, nullptr, 0);
  std::printf("pose (%.2f, %.2f), marker (%.2f, %.2f): straight line %.2f m; the rover is %.2f m from the nearest trail point\n", px, py, mx, my, std::hypot(px - mx, py - my),
              rt.start_gap_m());
  if (st != RetraceStatus::kOk) {
    std::printf("plan: status %d (1 no trail, 2 not on path, 3 no staging point, 4 too long)\n", static_cast<int>(st));
    return 1;
  }
  double legs = 0, x = px, y = py;
  for (std::size_t i = 0; i < rt.waypoints(); ++i) {
    legs += std::hypot(rt.wx(i) - x, rt.wy(i) - y);
    x = rt.wx(i);
    y = rt.wy(i);
  }
  std::printf("staging point (%.2f, %.2f), %.2f m from the marker; the path to it %.2f m over the graph, %.2f m as %zu legs\n", rt.stage_x(), rt.stage_y(), rt.stage_dist_m(),
              rt.path_m(), legs, rt.waypoints());
  for (std::size_t i = 0; i < rt.waypoints(); ++i) std::printf("  waypoint %zu: (%.2f, %.2f)\n", i, rt.wx(i), rt.wy(i));
  std::size_t near = 0;
  double best = 1e18;
  for (std::size_t i = 0; i < trail.size(); ++i) {
    const double d = std::hypot(trail[i].x_m - px, trail[i].y_m - py);
    if (d < best) {
      best = d;
      near = i;
    }
  }
  double back = 0;
  for (std::size_t i = near; i > 0; --i)
    if ((trail[i].flags & kTrailSegmentStart) == 0) back += std::hypot(trail[i].x_m - trail[i - 1].x_m, trail[i].y_m - trail[i - 1].y_m);
  std::printf("for comparison: the whole trail backwards from the nearest point to its start, %.1f m\n", back);
  return 0;
}
