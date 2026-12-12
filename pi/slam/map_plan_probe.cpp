// map_plan_probe: what the planner makes of a saved map from a pose (numbers and a character picture of the occupancy grid's classes, no camera pictures).
// An opt-in tool for reading a real run (rover-bot#149, the 17-second Explore of 2026-12-12), not a test:
//   map_plan_probe TILES.rvmap X Y [R_M]
// Prints the plan's status, the frontiers found, the cells reachable, and a window of R_M (default 1.0) metres round the pose: P = a cell the rover may
// drive through (the planner's passable), r = reachable from the pose by the planner's steps, # occupied, u unknown or uncertain, f floor that is not
// passable (too near an occupied or an unknown cell), @ the pose.
#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "explorer.hpp"
#include "map_store.hpp"

using namespace rover;
using namespace rover::slam;

int main(int argc, char** argv) {
  if (argc < 4) {
    std::fprintf(stderr, "usage: map_plan_probe TILES.rvmap X Y [R_M]\n");
    return 2;
  }
  const double px = std::atof(argv[2]), py = std::atof(argv[3]);
  const double rad = argc > 4 ? std::atof(argv[4]) : 1.0;
  TileGrid grid(0.05f, 4096);
  MapStore store;
  if (!store.load(&grid, argv[1])) {
    std::fprintf(stderr, "cannot load %s\n", argv[1]);
    return 1;
  }
  GridPlanner gp(400, 400, 64, 40000);
  const PlanParams pp;
  CellRect rect;
  rect.min_cx = TileGrid::cell_of(static_cast<float>(px - 8.0), grid.cell_m());
  rect.min_cy = TileGrid::cell_of(static_cast<float>(py - 8.0), grid.cell_m());
  rect.max_cx = TileGrid::cell_of(static_cast<float>(px + 8.0), grid.cell_m()) - 1;
  rect.max_cy = TileGrid::cell_of(static_cast<float>(py + 8.0), grid.cell_m()) - 1;
  const GridPlanner::Status st = gp.plan(grid, rect, px, py, pp, nullptr, 0, nullptr, 0);
  std::printf("status %d, frontiers %d, unreachable %d, reachable cells %zu\n", static_cast<int>(st), gp.frontiers(), gp.frontiers_unreachable(), gp.reachable());
  const int c0x = TileGrid::cell_of(static_cast<float>(px), grid.cell_m()), c0y = TileGrid::cell_of(static_cast<float>(py), grid.cell_m());
  const int n = static_cast<int>(rad / grid.cell_m());
  int passable = 0;
  for (int cy = c0y + n; cy >= c0y - n; --cy) {
    char row[512];
    int k = 0;
    for (int cx = c0x - n; cx <= c0x + n; ++cx) {
      const int v = grid.get(cx, cy);
      char ch = 'u';
      if (v >= pp.occupied_min) ch = '#';
      else if (v <= pp.free_max) ch = gp.passable_at(cx, cy) ? 'P' : 'f';
      if (gp.passable_at(cx, cy)) ++passable;
      if (cx == c0x && cy == c0y) ch = '@';
      row[k++] = ch;
    }
    row[k] = '\0';
    std::printf("%6.2f %s\n", (cy + 0.5) * grid.cell_m(), row);
  }
  std::printf("passable cells in the window: %d\n", passable);
  return 0;
}
