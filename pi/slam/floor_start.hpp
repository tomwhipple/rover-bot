// pi/slam/floor_start.hpp: what stands in the start's learning patch (rover-bot#149, docs/2026-12-27-start-patch.md). With no range sensor the floor model is
// begun by declaration: the patch in front of the rover (the nearest patch_rows cell rows of the picture, its whole width) is floor (floor_layer.hpp
// start_frames), and a chair leg in it is learned as floor. This looks at the patch first and says which of its cells are an upright thing's, so that
// they are left out (slam_start_learn = floor). It never refuses a start: what it cannot tell is learned as before.
//
// THE RULE. The patch is learned into a scratch model and its prototypes are put into surfaces: two that are not "apart" (in chroma, in texture, or one
// less than apart_lo/256 as bright as the other) are one surface, and so is a chain of them (a lamp's gradient, a shadow at the edge of the bed). The
// surface with the most cells is the floor. Another one is a THING when
//   * it stands up: in the bands it is in, nothing from its lowest cell to the patch's far edge is the floor's again (up_pct of its cells are in such bands).
//     A leg taller than the lens is so by geometry. A tape, a cable or a spot has the floor beyond it, and is learned as before;
//   * it is narrow: no more than max_bands. A wide one may be a wall or the next room's floor, and the picture does not say which;
//   * the floor is clear: it has floor_pct of the cells that belong to any surface, its prototypes would hold hold_pct of the whole patch (a dark or a
//     mottled picture has most of its cells in no surface, and needs every prototype it can get), and left_pct of the patch remains to learn from.
// The thing's cells are left out with everything above them in its bands that is not the floor's, and the band on each side: a band half leg and half carpet has
// a colour between the two, and a prototype of it holds the leg. Then again without them, for what the full scratch model had no room for.
//
// Plain C++, integers, no allocation; run on the start's few frames only.
#ifndef ROVER_SLAM_FLOOR_START_HPP
#define ROVER_SLAM_FLOOR_START_HPP

#include <algorithm>
#include <cstdint>
#include <cstdlib>

#include "floor_follower.hpp"

namespace rover {
namespace slam {

struct FloorStartParams {
  int apart_c = 20, apart_t = 24, apart_lo = 115;
  int up_pct = 80, max_bands = 20, floor_pct = 50;
  int hold_pct = 50;
  int left_pct = 25;  // less of the patch than this left to learn from: nothing is left out
  int passes = 4;
};

struct FloorStartPatch {
  std::uint8_t skip[kFloorRows][kFloorBands] = {};  // 1: a thing's cell, not to be learned
  int cells = 0;                                    // how many
  int bands = 0;                                    // in how many bands
  int floor_pct = 100;                              // the floor's share of the cells that belong to a surface, as the patch was found
};

inline bool floor_protos_apart(const FloorStartParams& s, const FloorProto& a, const FloorProto& b) {
  return std::abs(a.cu - b.cu) > s.apart_c || std::abs(a.cv - b.cv) > s.apart_c || std::abs(a.t - b.t) > s.apart_t ||
         std::min(a.y, b.y) * 256 < std::max(a.y, b.y) * s.apart_lo;
}

inline void floor_start_things(const FloorFeatures& f, const FloorParams& prm, const FloorStartParams& s, FloorStartPatch* out) {
  *out = FloorStartPatch();
  const int rows = std::min(prm.patch_rows, f.rows), bands = f.bands;
  for (int pass = 0; pass < s.passes; ++pass) {
    FloorModel m;
    m.learn(f, prm, nullptr, 0, rows, true, out->skip);
    const int n = m.size();
    // the surfaces: each prototype's is the lowest index it is chained to
    int surf[kFloorProtos], count[kFloorProtos] = {};
    for (int k = 0; k < n; ++k) surf[k] = k;
    for (int it = 0; it < n; ++it)
      for (int a = 0; a < n; ++a)
        for (int b = 0; b < n; ++b)
          if (!floor_protos_apart(s, m.proto(a), m.proto(b))) surf[a] = surf[b] = std::min(surf[a], surf[b]);
    // each cell's: the closest prototype it would be learned into (not the wide in_* limits: half leg and half carpet is rough, and a rough prototype holds
    // every smoother cell, the floor's own too)
    std::int8_t own[kFloorRows][kFloorBands];
    int held = 0;
    for (int r = 0; r < rows; ++r)
      for (int b = 0; b < bands; ++b) {
        own[r][b] = -1;
        if (out->skip[r][b] != 0) continue;
        int best = -1, bd = 1 << 30;
        for (int k = 0; k < n; ++k) {
          const FloorProto& q = m.proto(k);
          if (!FloorModel::fits(prm, q, f.y[r][b], f.cu[r][b], f.cv[r][b], f.t[r][b])) continue;
          const int d = std::abs(f.y[r][b] - q.y) + 2 * (std::abs(f.cu[r][b] - q.cu) + std::abs(f.cv[r][b] - q.cv));
          if (d < bd) {
            bd = d;
            best = k;
          }
        }
        if (best < 0) continue;
        own[r][b] = static_cast<std::int8_t>(surf[best]);
        ++count[surf[best]];
        ++held;
      }
    if (held == 0) break;
    int fl = 0;
    for (int k = 1; k < n; ++k)
      if (count[k] > count[fl]) fl = k;
    if (pass == 0) out->floor_pct = count[fl] * 100 / held;
    if (count[fl] * 100 < s.floor_pct * held) break;
    // what the floor's prototypes would hold of the patch once learned (the follower's limits): a dark or a mottled picture has most of its cells in no surface
    int floor_cells = 0;
    for (int r = 0; r < rows; ++r)
      for (int b = 0; b < bands; ++b)
        for (int k = 0; k < n; ++k)
          if (surf[k] == fl && floor_in_proto(prm, m.proto(k), f.y[r][b], f.cu[r][b], f.cv[r][b], f.t[r][b])) {
            ++floor_cells;
            break;
          }
    if (floor_cells * 100 < s.hold_pct * rows * bands) break;
    bool found = false;
    for (int k = 0; k < n; ++k) {
      if (k == fl || count[k] < prm.min_cluster) continue;
      int low[kFloorBands], up = 0, wide = 0;
      for (int b = 0; b < bands; ++b) {
        int in = 0, r0 = rows, not_floor = 0;
        for (int r = rows - 1; r >= 0; --r)
          if (own[r][b] == k) {
            ++in;
            r0 = r;
          }
        for (int r = r0; r < rows; ++r) not_floor += own[r][b] != fl ? 1 : 0;
        low[b] = -1;
        if (in == 0 || not_floor * 10 < 9 * (rows - r0)) continue;
        low[b] = r0;
        up += in;
        ++wide;
      }
      if (up * 100 < s.up_pct * count[k] || wide > s.max_bands) continue;
      found = true;
      for (int b = 0; b < bands; ++b) {
        if (low[b] < 0) continue;
        for (int r = low[b]; r < rows; ++r) {
          if (own[r][b] != fl) out->skip[r][b] = 1;
          if (b > 0) out->skip[r][b - 1] = 1;
          if (b + 1 < bands) out->skip[r][b + 1] = 1;
        }
      }
    }
    if (!found) break;
  }
  for (int b = 0; b < bands; ++b) {
    int in = 0;
    for (int r = 0; r < rows; ++r) in += out->skip[r][b];
    out->cells += in;
    out->bands += in > 0 ? 1 : 0;
  }
  if ((rows * bands - out->cells) * 100 < s.left_pct * rows * bands) {
    const int pct = out->floor_pct;
    *out = FloorStartPatch();
    out->floor_pct = pct;
  }
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_FLOOR_START_HPP
