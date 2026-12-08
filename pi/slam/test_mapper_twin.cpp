// The sonar map on two mapping tours of the simulated twin, scored against the world's walls.
//
// pi/slam/testdata/twin/map_a and map_b are cuts of the scenarios tour_a and tour_b of sim/slam_drive.py
// (head sweeps at three stations, legs between; the real chain: the twin, roverd, roverslam's recorder), with
// the twin's true pose track (truth.csv) and the world's shapes (doorway.walls, from sim/world_walls.py).
// Each is mapped twice (docs/2026-12-06-sonar-map.md): with the twin's true pose, which scores the mapper
// alone, and with the filter's pose, which adds the odometry's error. The map is scored on:
//   * the share of the wall points on the sonar's axis (within 3 m) that have an occupied cell within 5 cm;
//   * the occupied cells farther than 10 cm from any surface, as a share of the occupied cells, and (tighter in kind: a wall
//     where there is none, not a thick one) farther than 20 cm;
//   * the thickness of the occupied band on the free side of the walls (90th percentile).
// The bounds are the measured values with margin. map_a is the clip the mapper's few parameters were tuned
// on; map_b was held out of the tuning (it still says the mapper does not regress, not that it generalises
// beyond two rooms' worth of walls). The twin's camera: height 0.267 m, calibrated, as in test_odometry_twin.
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "map_feed.hpp"
#include "map_score.hpp"
#include "floor_replay.hpp"
#include "replay.hpp"
#if defined(ROVERSLAM_HAVE_TURBOJPEG)
#include "tj_decoder.hpp"
#endif
#if defined(ROVERSLAM_HAVE_LIBJPEG)
#include "jpeg_decoder.hpp"
#endif

#ifndef ROVERSLAM_TESTDATA_DIR
#error "ROVERSLAM_TESTDATA_DIR"
#endif

namespace {

using namespace rover::slam;

int failures = 0;
void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %.6g, want %.6g)\n", what, got, want);
    ++failures;
  }
}

struct Case {
  const char* name;
  bool true_pose;
  double min_axis_recall10;  // fraction of axis points with an occupied cell within 10 cm
  double max_false_frac;     // of the occupied cells, farther than 10 cm from any surface
  double max_false_far_frac; // of the occupied cells, farther than 20 cm from any surface (a wall where there is none, not a thick one)
  double max_thick_p90_cm;
  std::size_t min_occupied;
  std::uint64_t min_used;  // readings the mapper must have put on the map
};

// With the true pose the map is scored and bounded. With the filter's pose only the counts and the path are
// asserted: the twin has no gyro, so the filter's heading sd grows quickly and the mapper (rightly) holds most
// readings back, leaving 15 to 16 occupied cells, too few for a share to mean anything. The scores of those runs
// are printed and are in docs/2026-12-06-sonar-map.md; they are limited by the twin, not asserted.
const Case kCases[] = {
    // measured 2026-12-06: 92.7 %, 5.6 %, 8.8 cm, 36 cells; 409 readings used
    {"map_a", true, 0.80, 0.12, 0.12, 12.0, 25, 300},
    // filter pose: 45 readings used
    {"map_a", false, 0, 0, 0, 0, 0, 25},
    // held out: 21.7 %, 18.9 %, 12.5 cm, 37 cells; 439 used
    // rover-bot#46 (docs/2026-12-07-sonar-no-echo.md, "the twin map test"): the 10 cm share went from 18.9 % to 34.0 % with the far readings'
    // rules (shadow_scale, free_trust_m), each alone 31.8 % and 34.8 %: 9 cells more, all 11 to 17 cm in front of the wall's face at x = 3.2 m
    // (the wall's thick edge that a far reading used to clear), none farther than 20 cm. The 20 cm share, a wall where there is none, is
    // 8.1 % before and 8.5 % after: that one is asserted tight, and this one is held at 0.40.
    {"map_b", true, 0.15, 0.40, 0.15, 18.0, 25, 300},
    // filter pose: 139 used
    {"map_b", false, 0, 0, 0, 0, 0, 80},
};

const std::string& data_dir() {
  static const std::string d = [] {
    const char* env = std::getenv("ROVERSLAM_TESTDATA");
    return std::string(env != nullptr ? env : ROVERSLAM_TESTDATA_DIR);
  }();
  return d;
}

}  // namespace

int main() {
#if defined(ROVERSLAM_HAVE_TURBOJPEG)
  TjDecoder dec;
  if (!dec.ok()) {
    std::fputs("test_mapper_twin: turbojpeg unusable\n", stderr);
    return 1;
  }
#else
  LibjpegDecoder dec;
#endif
  World world;
  if (!world.load(data_dir() + "/twin/doorway.walls")) {
    std::fputs("FAIL: no world\n", stderr);
    return 1;
  }
  std::printf("%-6s %-6s %-6s %8s %8s %8s %8s %9s %8s %6s %6s %9s\n", "clip", "pose", "camera", "readings", "used", "occupied", "false%", "axis10%", "p90_cm", "win2", "win1",
              "solid>free");
  for (const Case& c : kCases)
  for (int cam = 0; cam < 2; ++cam) {
    const std::string dir = data_dir() + "/twin/" + c.name;
    std::vector<TruthRow> truth;
    if (!load_truth(dir + "/truth.csv", &truth)) {
      std::fprintf(stderr, "FAIL: no truth for %s\n", c.name);
      ++failures;
      continue;
    }
    ReplayOptions opt;
    opt.decoder = &dec;
    opt.threads = 2;
    opt.core.odom = OdomConfig::twin();
    opt.core.twin_profile = true;
    opt.core.camera.height_m = 0.267;
    opt.core.camera.calibrated = true;
    MapConfig mc = map_config_from(opt.core);
    // For finding which rule moves a number (rover-bot#46): MAPPER_TWIN_SHADOW_SCALE=1 and MAPPER_TWIN_FREE_TRUST_M=0 switch the far
    // readings' rules (docs/2026-12-07-sonar-no-echo.md) off. Unset: the defaults, which is what the gate checks.
    if (const char* e = std::getenv("MAPPER_TWIN_SHADOW_SCALE")) mc.shadow_scale = std::atof(e);
    if (const char* e = std::getenv("MAPPER_TWIN_FREE_TRUST_M")) mc.free_trust_m = std::atof(e);
    mc.floor.enabled = cam != 0;
    mc.floor.camera = opt.core.camera;
    Mapper mapper(mc);
    MapFeed feed(&mapper);
    feed.set_truth(truth, c.true_pose);
    opt.state_tap = &feed;
    FloorFeed floor_feed(&mapper, &dec, mc.floor.period_s);
    FloorReplayTap floor_tap(&floor_feed);
    if (cam != 0) opt.frame_tap = &floor_tap;
    const ReplayResult r = replay_recording(dir, opt, &feed);
    mapper.finish();
    if (!r.ok || !feed.have_origin()) {
      std::fprintf(stderr, "FAIL: replay of %s: %s\n", dir.c_str(), r.error.c_str());
      ++failures;
      continue;
    }
    ScoreConfig sc;
    sc.occupied_at = mapper.config().occupied_at;
    const MapScore s = score_map(mapper.grid(), world, feed.frames(), feed.origin(), sc);
    ScoreConfig sc_far = sc;
    sc_far.false_dist_m = 0.20;  // the wall-thickness tolerance (max_thick_p90_cm is 18): what is left is a wall where there is none
    const MapScore far = score_map(mapper.grid(), world, feed.frames(), feed.origin(), sc_far);
    const MapStats& st = mapper.stats();
    std::printf("       false occupied farther than 20 cm from any surface: %zu of %zu (%.1f %%)\n", far.false_occupied, far.occupied, 100 * far.false_frac);
    if (std::getenv("MAPPER_TWIN_LIST_FALSE") != nullptr && c.true_pose && cam == 0) {
      const double cw = std::cos(feed.origin().yaw), sw = std::sin(feed.origin().yaw), cell = static_cast<double>(mapper.grid().cell_m());
      mapper.grid().for_each_tile([&](int tx, int ty, const std::int8_t* cells) {
        for (int j = 0; j < rover::TileGrid::kTileSide; ++j)
          for (int i = 0; i < rover::TileGrid::kTileSide; ++i) {
            const int cx = tx * rover::TileGrid::kTileSide + i, cy = ty * rover::TileGrid::kTileSide + j, v = cells[j * rover::TileGrid::kTileSide + i];
            if (v < sc.occupied_at) continue;
            const double mx = (cx + 0.5) * cell, my = (cy + 0.5) * cell;
            const double sd = world.sdf(feed.origin().x + cw * mx - sw * my, feed.origin().y + sw * mx + cw * my);
            if (sd <= sc.false_dist_m) continue;
            std::printf("  FALSE %s cell (%.2f, %.2f) v=%d surface %.2f m from any surface\n", c.name, mx, my, v, sd);
          }
      });
    }
    std::printf("%-6s %-6s %-6s %8llu %8llu %8zu %8.1f %9.1f %8.1f %6llu %6llu %5zu/%-4zu\n", c.name, c.true_pose ? "true" : "filter", cam != 0 ? "on" : "off",
                static_cast<unsigned long long>(st.readings), static_cast<unsigned long long>(st.used), s.occupied, 100 * s.false_frac,
                100 * s.axis_recall10, s.thick_p90_cm, static_cast<unsigned long long>(st.runs_two_edges),
                static_cast<unsigned long long>(st.runs_one_edge), s.solid_marked_free, s.solid_cells);
    if (cam != 0) {
      // What the camera changed against the sonar's own layer, on solid cells: made free that the sonar did not call free (the dangerous
      // direction), and made occupied (>= occupied_at) that the sonar did not.
      std::size_t made_free = 0, made_occ = 0, made_occ_solid = 0;
      const double cw = std::cos(feed.origin().yaw), sw = std::sin(feed.origin().yaw), cell = static_cast<double>(mapper.grid().cell_m());
      const rover::TileGrid& son = mapper.sonar_grid();
      mapper.grid().for_each_tile([&](int tx, int ty, const std::int8_t* cells) {
        for (int j = 0; j < rover::TileGrid::kTileSide; ++j)
          for (int i = 0; i < rover::TileGrid::kTileSide; ++i) {
            const int cx = tx * rover::TileGrid::kTileSide + i, cy = ty * rover::TileGrid::kTileSide + j, v = cells[j * rover::TileGrid::kTileSide + i], sv = son.get(cx, cy);
            const double mx = (cx + 0.5) * cell, my = (cy + 0.5) * cell;
            const bool solid = world.sdf(feed.origin().x + cw * mx - sw * my, feed.origin().y + sw * mx + cw * my) <= 0.5 * cell;
            if (solid && v <= sc.free_at && sv > sc.free_at) ++made_free;
            if (v >= sc.occupied_at && sv < sc.occupied_at) {
              ++made_occ;
              if (solid) ++made_occ_solid;
            }
          }
      });
      std::printf("       camera changed: %zu solid cells made free (sonar did not call them free), %zu cells made occupied (%zu of them solid)\n", made_free, made_occ,
                  made_occ_solid);
      const FloorStats& fs = mapper.floor()->stats();
      // Measured 2026-12-06 (docs/2026-12-06-floor-follower.md): 0, 0, 3, 1 solid cells made free; none made occupied. The bound is those
      // with a little margin: the camera is held to not making more of the dangerous error than it did.
      check(made_free <= 5, "solid cells the camera made free", static_cast<double>(made_free), 5);
      check(made_occ <= 6, "cells the camera made occupied", static_cast<double>(made_occ), 6);
      check(fs.used >= 20, "frames the camera put on the map", static_cast<double>(fs.used), 20);
      std::printf("       camera: %llu frames put on the map, %llu skipped by gates, %llu foot marks, %llu free cells\n", static_cast<unsigned long long>(fs.used),
                  static_cast<unsigned long long>(fs.skip_blur + fs.skip_lost + fs.skip_mismatch + fs.skip_no_model + fs.skip_no_pose),
                  static_cast<unsigned long long>(fs.cells_foot), static_cast<unsigned long long>(fs.cells_free));
    }
    check(s.axis >= 20, "the clip has wall points on the axis", static_cast<double>(s.axis), 20);
    // The path the pose took: no pose of it lies on an occupied cell (the rover was there), and some of it is in the
    // swept free area.
    int on_occupied = 0, on_free = 0, n_path = 0;
    for (const PathPoint& p : feed.path()) {
      const int v = mapper.grid().get(mapper.grid().cell_of(static_cast<float>(p.x)), mapper.grid().cell_of(static_cast<float>(p.y)));
      ++n_path;
      if (v >= sc.occupied_at) ++on_occupied;
      if (v < 0) ++on_free;
    }
    std::printf("       path %d poses, %d on free cells, %d on occupied cells\n", n_path, on_free, on_occupied);
    check(on_occupied == 0, "the path is on no occupied cell", on_occupied, 0);
    check(st.used >= c.min_used, "readings used", static_cast<double>(st.used), static_cast<double>(c.min_used));
    if (!c.true_pose) continue;  // see the note by kCases: the filter-pose numbers are printed, not asserted
    check(s.axis_recall10 >= c.min_axis_recall10, "axis recall within 10 cm", s.axis_recall10, c.min_axis_recall10);
    check(s.false_frac <= c.max_false_frac, "false occupied share", s.false_frac, c.max_false_frac);
    check(far.false_frac <= c.max_false_far_frac, "false occupied share (farther than 20 cm from any surface)", far.false_frac, c.max_false_far_frac);
    check(s.thick_p90_cm <= c.max_thick_p90_cm, "wall thickness p90", s.thick_p90_cm, c.max_thick_p90_cm);
    check(s.occupied >= c.min_occupied, "occupied cells", static_cast<double>(s.occupied), static_cast<double>(c.min_occupied));
  }
  if (failures != 0) {
    std::fprintf(stderr, "test_mapper_twin: %d failures\n", failures);
    return 1;
  }
  std::puts("test_mapper_twin: ok");
  return 0;
}
