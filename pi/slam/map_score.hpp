// pi/slam/map_score.hpp: a map against the simulated twin's world. For the tests and the replay tool only
// (it allocates freely). The world is a list of shapes the sonar can hit (sim/world_walls.py writes it from
// the twin's world XML: boxes and cylinders on the floor that reach the sonar's height), the truth is the
// twin's true pose and pan at each frame (truth.csv of sim/slam_drive.py), and the map is in the first
// frame's axes (the odometry frame, or the same axes when the mapper was fed the true pose).
//
// What is scored (docs/2026-12-06-sonar-map.md):
//   seen points     the surface points the sonar could report: from each frame's true sensor position, rays
//                   every 1 deg across the 60 deg cone, each ray's first hit within reach_m; points are
//                   deduplicated on a 2 cm grid. "axis" points are those within 5 deg of the beam's axis whose
//                   range is within 3 cm of the nearest in the cone: where a reading is taken on the axis.
//   recall          the share of seen (or axis) points with an occupied cell whose centre is within d of them
//                   (d = 5 and 10 cm), occupied meaning a cell value >= occupied_at.
//   false occupied  occupied cells whose centre is more than 10 cm from every shape's boundary (and not
//                   inside one): their share of all occupied cells and their area.
//   thickness       along the surface normal into free space from each seen point: the distance to the
//                   far end of the run of occupied samples (1.25 cm steps) that starts within 5 cm behind to
//                   10 cm in front of the face. A single row of occupied cells on the face is 0 to 5 cm.
#ifndef ROVER_SLAM_MAP_SCORE_HPP
#define ROVER_SLAM_MAP_SCORE_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

#include "../vision/grid.hpp"

namespace rover {
namespace slam {

struct WorldShape {
  bool cyl = false;
  double cx = 0, cy = 0, hx = 0, hy = 0;  // box: centre and half sizes (axis aligned); cylinder: centre and radius in hx
};

struct TruthRow {
  std::int64_t t_ns = 0;
  double x = 0, y = 0, yaw = 0, pan_deg = 0;
};

class World {
 public:
  // Lines: "box cx cy hx hy" and "cyl cx cy r"; '#' starts a comment.
  bool load(const std::string& path) {
    std::ifstream f(path);
    if (!f) return false;
    std::string line;
    while (std::getline(f, line)) {
      if (line.empty() || line[0] == '#') continue;
      std::istringstream ss(line);
      std::string kind;
      WorldShape s;
      ss >> kind;
      if (kind == "box") {
        ss >> s.cx >> s.cy >> s.hx >> s.hy;
      } else if (kind == "cyl") {
        s.cyl = true;
        ss >> s.cx >> s.cy >> s.hx;
        s.hy = s.hx;
      } else {
        continue;
      }
      if (ss) shapes_.push_back(s);
    }
    return !shapes_.empty();
  }
  const std::vector<WorldShape>& shapes() const { return shapes_; }

  // Signed distance to the nearest surface (negative inside a shape).
  double sdf(double x, double y) const {
    double best = 1e9;
    for (const WorldShape& s : shapes_) best = std::min(best, sdf_shape(s, x, y));
    return best;
  }

  // First hit of the ray from (x, y) along (ux, uy) within max_t: its distance and the surface normal there.
  bool cast(double x, double y, double ux, double uy, double max_t, double* t, double* nx, double* ny) const {
    bool any = false;
    double best = max_t;
    for (const WorldShape& s : shapes_) {
      double ts = 0, ax = 0, ay = 0;
      if (hit_shape(s, x, y, ux, uy, best, &ts, &ax, &ay) && ts < best) {
        best = ts;
        *nx = ax;
        *ny = ay;
        any = true;
      }
    }
    *t = best;
    return any;
  }

 private:
  static double sdf_shape(const WorldShape& s, double x, double y) {
    if (s.cyl) return std::hypot(x - s.cx, y - s.cy) - s.hx;
    const double qx = std::fabs(x - s.cx) - s.hx, qy = std::fabs(y - s.cy) - s.hy;
    return std::hypot(std::max(qx, 0.0), std::max(qy, 0.0)) + std::min(std::max(qx, qy), 0.0);
  }

  static bool hit_shape(const WorldShape& s, double x, double y, double ux, double uy, double max_t, double* t, double* nx, double* ny) {
    if (s.cyl) {
      const double ox = x - s.cx, oy = y - s.cy;
      const double b = ox * ux + oy * uy, c = ox * ox + oy * oy - s.hx * s.hx;
      const double disc = b * b - c;
      if (disc < 0) return false;
      const double t0 = -b - std::sqrt(disc);
      if (t0 < 0 || t0 > max_t) return false;
      *t = t0;
      *nx = (ox + ux * t0) / s.hx;
      *ny = (oy + uy * t0) / s.hx;
      return true;
    }
    double tmin = 0, tmax = max_t;
    double enx = 0, eny = 0;
    const double o[2] = {x - s.cx, y - s.cy}, d[2] = {ux, uy}, h[2] = {s.hx, s.hy};
    for (int a = 0; a < 2; ++a) {
      if (std::fabs(d[a]) < 1e-12) {
        if (std::fabs(o[a]) > h[a]) return false;
        continue;
      }
      double t1 = (-h[a] - o[a]) / d[a], t2 = (h[a] - o[a]) / d[a];
      double sign = -1;  // entering through the low face: the outward normal points to -axis
      if (t1 > t2) {
        std::swap(t1, t2);
        sign = 1;
      }
      if (t1 > tmin) {
        tmin = t1;
        enx = a == 0 ? sign : 0;
        eny = a == 1 ? sign : 0;
      }
      tmax = std::min(tmax, t2);
      if (tmin > tmax) return false;
    }
    if (tmin <= 0 || tmin > max_t) return false;  // starting inside, or too far
    *t = tmin;
    *nx = enx;
    *ny = eny;
    return true;
  }

  std::vector<WorldShape> shapes_;
};

// truth.csv: boot_ns,sim_t,x,y,yaw,pan_deg,left_pwm,right_pwm.
inline bool load_truth(const std::string& path, std::vector<TruthRow>* out) {
  std::ifstream f(path);
  if (!f) return false;
  std::string line;
  std::getline(f, line);
  while (std::getline(f, line)) {
    std::stringstream ss(line);
    std::string c;
    std::vector<std::string> v;
    while (std::getline(ss, c, ',')) v.push_back(c);
    if (v.size() < 6) continue;
    TruthRow r;
    r.t_ns = std::strtoll(v[0].c_str(), nullptr, 10);
    r.x = std::strtod(v[2].c_str(), nullptr);
    r.y = std::strtod(v[3].c_str(), nullptr);
    r.yaw = std::strtod(v[4].c_str(), nullptr);
    r.pan_deg = std::strtod(v[5].c_str(), nullptr);
    out->push_back(r);
  }
  return !out->empty();
}

struct ScoreConfig {
  double reach_m = 3.0;
  double head_ahead_m = 0.08, sonar_ahead_m = 0.055, axis_offset_deg = 8.0, beam_half_deg = 30.0;  // the twin's
  double axis_core_deg = 5.0, axis_slack_m = 0.03;
  int occupied_at = 24;
  int free_at = -8;  // the planner's free
  double false_dist_m = 0.10;
};

struct MapScore {
  std::size_t seen = 0, axis = 0;
  double recall5 = 0, recall10 = 0, axis_recall5 = 0, axis_recall10 = 0;
  std::size_t occupied = 0, false_occupied = 0;
  double false_frac = 0, false_area_m2 = 0;
  std::size_t thick_n = 0;
  double thick_median_cm = 0, thick_p90_cm = 0;
  std::size_t solid_cells = 0, solid_marked_free = 0;  // cells on or inside a shape (within half a cell of its face), and those the map calls free
};

// frames: the truth rows of the frames whose poses made the map (in time order); origin: the truth row the map's
// frame starts at (the first frame's pose is the origin and the axes).
inline MapScore score_map(const TileGrid& g, const World& w, const std::vector<TruthRow>& frames, const TruthRow& origin,
                          const ScoreConfig& sc = ScoreConfig()) {
  MapScore out;
  const double co = std::cos(-origin.yaw), so = std::sin(-origin.yaw);
  // world -> map frame
  auto to_map = [&](double x, double y, double* mx, double* my) {
    const double dx = x - origin.x, dy = y - origin.y;
    *mx = co * dx - so * dy;
    *my = so * dx + co * dy;
  };
  struct Pt {
    double x, y, nx, ny;  // world frame
    bool axis;
  };
  std::vector<Pt> pts;
  std::unordered_map<std::int64_t, std::size_t> index;  // the 2 cm grid cell of a point -> its place in pts
  const int n_rays = static_cast<int>(2 * sc.beam_half_deg) + 1;
  for (const TruthRow& f : frames) {
    const double pan = f.pan_deg * kPi / 180.0;
    const double hx = f.x + sc.head_ahead_m * std::cos(f.yaw), hy = f.y + sc.head_ahead_m * std::sin(f.yaw);
    const double sx = hx + sc.sonar_ahead_m * std::cos(f.yaw + pan), sy = hy + sc.sonar_ahead_m * std::sin(f.yaw + pan);
    const double axis = f.yaw + pan + sc.axis_offset_deg * kPi / 180.0;
    struct Ray {
      bool hit;
      double t, nx, ny, off;
    };
    std::vector<Ray> rays(static_cast<std::size_t>(n_rays));
    double nearest = 1e9;
    for (int k = 0; k < n_rays; ++k) {
      const double off = (k - sc.beam_half_deg) * kPi / 180.0;
      Ray& r = rays[static_cast<std::size_t>(k)];
      r.off = off;
      r.hit = w.cast(sx, sy, std::cos(axis + off), std::sin(axis + off), 1e3, &r.t, &r.nx, &r.ny);
      if (r.hit) nearest = std::min(nearest, r.t);
    }
    for (const Ray& r : rays) {
      if (!r.hit || r.t > sc.reach_m) continue;
      const double px = sx + r.t * std::cos(axis + r.off), py = sy + r.t * std::sin(axis + r.off);
      const std::int64_t key = static_cast<std::int64_t>(std::llround(px * 50.0)) * 1000003 + std::llround(py * 50.0);
      const bool on_axis = std::fabs(r.off) <= sc.axis_core_deg * kPi / 180.0 && r.t <= nearest + sc.axis_slack_m;
      auto it = index.find(key);
      if (it == index.end()) {
        it = index.emplace(key, pts.size()).first;
        pts.push_back({px, py, r.nx, r.ny, false});
      }
      if (on_axis) pts[it->second].axis = true;
    }
  }

  const double cell = static_cast<double>(g.cell_m());
  auto occupied_near = [&](double mx, double my, double d) {
    const int c0x = TileGrid::cell_of(static_cast<float>(mx - d), g.cell_m()), c1x = TileGrid::cell_of(static_cast<float>(mx + d), g.cell_m());
    const int c0y = TileGrid::cell_of(static_cast<float>(my - d), g.cell_m()), c1y = TileGrid::cell_of(static_cast<float>(my + d), g.cell_m());
    for (int cy = c0y; cy <= c1y; ++cy)
      for (int cx = c0x; cx <= c1x; ++cx)
        if (g.get(cx, cy) >= sc.occupied_at && std::hypot((cx + 0.5) * cell - mx, (cy + 0.5) * cell - my) <= d) return true;
    return false;
  };
  auto occupied_at = [&](double mx, double my) { return g.get(TileGrid::cell_of(static_cast<float>(mx), g.cell_m()), TileGrid::cell_of(static_cast<float>(my), g.cell_m())) >= sc.occupied_at; };

  std::size_t h5 = 0, h10 = 0, a5 = 0, a10 = 0;
  std::vector<double> thick;
  const double step = 0.0125;
  for (const Pt& p : pts) {
    double mx = 0, my = 0;
    to_map(p.x, p.y, &mx, &my);
    const double mnx = co * p.nx - so * p.ny, mny = so * p.nx + co * p.ny;  // the normal in the map frame
    const bool o5 = occupied_near(mx, my, 0.05), o10 = o5 || occupied_near(mx, my, 0.10);
    ++out.seen;
    if (o5) ++h5;
    if (o10) ++h10;
    if (p.axis) {
      ++out.axis;
      if (o5) ++a5;
      if (o10) ++a10;
    }
    // thickness: the run of occupied samples along the normal
    int j0 = -1000;
    for (int j = -4; j <= 8; ++j)
      if (occupied_at(mx + mnx * j * step, my + mny * j * step)) {
        j0 = j;
        break;
      }
    if (j0 == -1000) continue;
    int j = j0;
    while (j < 32 && occupied_at(mx + mnx * (j + 1) * step, my + mny * (j + 1) * step)) ++j;
    thick.push_back(std::max(0, j) * step * 100.0);
  }
  const auto frac = [](std::size_t a, std::size_t b) { return b > 0 ? static_cast<double>(a) / static_cast<double>(b) : 0.0; };
  out.recall5 = frac(h5, out.seen);
  out.recall10 = frac(h10, out.seen);
  out.axis_recall5 = frac(a5, out.axis);
  out.axis_recall10 = frac(a10, out.axis);
  out.thick_n = thick.size();
  if (!thick.empty()) {
    std::sort(thick.begin(), thick.end());
    out.thick_median_cm = thick[thick.size() / 2];
    out.thick_p90_cm = thick[thick.size() * 9 / 10];
  }

  // The occupied cells that are nowhere near anything. Map frame -> world.
  const double cw = std::cos(origin.yaw), sw = std::sin(origin.yaw);
  g.for_each_changed_since(0, [&](int tx, int ty, const std::int8_t* cells) {
    for (int j = 0; j < TileGrid::kTileSide; ++j)
      for (int i = 0; i < TileGrid::kTileSide; ++i) {
        if (cells[j * TileGrid::kTileSide + i] < sc.occupied_at) continue;
        const double mx = (tx * TileGrid::kTileSide + i + 0.5) * cell, my = (ty * TileGrid::kTileSide + j + 0.5) * cell;
        const double wx = origin.x + cw * mx - sw * my, wy = origin.y + sw * mx + cw * my;
        ++out.occupied;
        if (std::fabs(w.sdf(wx, wy)) > sc.false_dist_m && w.sdf(wx, wy) > 0) ++out.false_occupied;
      }
  });
  out.false_frac = frac(out.false_occupied, out.occupied);
  out.false_area_m2 = static_cast<double>(out.false_occupied) * cell * cell;
  // The dangerous error: cells that are solid (the centre inside a shape, or within half a cell of its face) that the map calls free
  // (at or below free_at, the planner's free). Only cells of the map's tiles are looked at.
  g.for_each_tile([&](int tx, int ty, const std::int8_t* cells) {
    for (int j = 0; j < TileGrid::kTileSide; ++j)
      for (int i = 0; i < TileGrid::kTileSide; ++i) {
        const int v = cells[j * TileGrid::kTileSide + i] + 0;  // (promotes: a plain int = int8_t trips bugprone-signed-char-misuse)
        const double mx = (tx * TileGrid::kTileSide + i + 0.5) * cell, my = (ty * TileGrid::kTileSide + j + 0.5) * cell;
        const double wx = origin.x + cw * mx - sw * my, wy = origin.y + sw * mx + cw * my;
        if (w.sdf(wx, wy) > 0.5 * cell) continue;
        ++out.solid_cells;
        if (v <= sc.free_at) ++out.solid_marked_free;
      }
  });
  return out;
}

inline void print_map_score(std::FILE* f, const MapScore& s) {
  std::fprintf(f, "map score: seen %zu points (%zu on the axis)\n", s.seen, s.axis);
  std::fprintf(f, "  recall of seen points  within 5 cm %.1f %%, within 10 cm %.1f %%\n", 100 * s.recall5, 100 * s.recall10);
  std::fprintf(f, "  recall of axis points  within 5 cm %.1f %%, within 10 cm %.1f %%\n", 100 * s.axis_recall5, 100 * s.axis_recall10);
  std::fprintf(f, "  occupied cells %zu, of them more than 10 cm from any surface: %zu (%.1f %%, %.3f m2)\n", s.occupied, s.false_occupied,
               100 * s.false_frac, s.false_area_m2);
  std::fprintf(f, "  thickness on the free side (%zu points with an occupied cell near): median %.1f cm, 90th percentile %.1f cm\n", s.thick_n,
               s.thick_median_cm, s.thick_p90_cm);
  std::fprintf(f, "  solid cells (on or inside a shape) in the map's tiles %zu, of them marked free: %zu\n", s.solid_cells, s.solid_marked_free);
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_MAP_SCORE_HPP
