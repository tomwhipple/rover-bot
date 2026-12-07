// slam-score-map: a SAVED map (a revision's tiles.rvmap) against the simulated twin's world, with map_score.hpp's scores
// (wall points within 5 and 10 cm, false occupied, wall thickness, solid cells called free). For the twin's evidence runs
// (docs/2026-12-06-live-corrections.md): the live roverslam's saved map, with and without corrections.
//
//   slam-score-map TILES.rvmap WORLD.walls TRUTH.csv
//
// The map's frame is the first truth row's pose (the filter started there). The truth rows are all the rows of the file.
#include <cstdio>
#include <vector>

#include "mapper.hpp"
#include "map_score.hpp"
#include "map_store.hpp"

int main(int argc, char** argv) {
  using namespace rover::slam;
  using rover::TileGrid;
  if (argc != 4) {
    std::fputs("usage: slam-score-map TILES.rvmap WORLD.walls TRUTH.csv\n", stderr);
    return 2;
  }
  TileGrid grid(0.05f, 4096);
  MapStore store;
  if (!store.load(&grid, argv[1])) {
    std::fprintf(stderr, "slam-score-map: cannot load %s: %s\n", argv[1], store.error().c_str());
    return 1;
  }
  World world;
  if (!world.load(argv[2])) {
    std::fprintf(stderr, "slam-score-map: cannot read the world %s\n", argv[2]);
    return 1;
  }
  std::vector<TruthRow> rows;
  if (!load_truth(argv[3], &rows) || rows.empty()) {
    std::fprintf(stderr, "slam-score-map: cannot read the truth %s\n", argv[3]);
    return 1;
  }
  const MapScore sc = score_map(grid, world, rows, rows.front());
  print_map_score(stdout, sc);
  return 0;
}
