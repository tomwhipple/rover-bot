// pi/slam/map_ledger.hpp: what the map drew, epoch by epoch, so that a correction of the stations can move it (rover-bot#45, the re-anchor).
// Plain C++: it allocates when an epoch is closed and when the map is redrawn (a station is a stop of seconds), never per reading.
//
// THE PROBLEM. The mapper draws every reading (the sonar's cones, the camera's floor, the time-of-flight grid) at the pose the map frame has at
// that moment. A correction (corrector.hpp) moves stations drawn long ago; the cells drawn from them stay where they were drawn, so the map's
// old part and its new part disagree by what the correction moved. Redrawing from the stations' sweeps (LiveCorrector::redraw) keeps only
// the sweeps: the legs, and the camera's floor, which the camera draws on every sharp frame while driving as well as at the stops, are lost.
//
// THE LEDGER. An EPOCH is what was drawn between two stations: from the end of station k-1's work to the end of station k's (the leg and
// the stop with its sweep). When an epoch is closed, each grid's cells are compared with the ledger's copy of the grid as it was at the last
// close, and the differences are kept (sparse: only the cells that changed), with a tag: the two stations at the epoch's ends and their
// poses as the drawing had them. The sum of the epochs' differences is the grid itself (the differences telescope), clamps and all.
//
// A REDRAW (redraw()) makes each grid again as the sum of its epochs' differences, each epoch's moved by what its two stations moved since it was
// drawn: a cell at p goes to (1 - s) Ta(p) + s Tb(p), where Ta and Tb are the moves of the stations at the epoch's start and end and s is
// p's place along the leg between them (0 at the first, 1 at the second, clamped: a sweep's cells around station k follow station k exactly,
// a leg's cells part of each). The moved differences are resampled by looking each target cell up in the source (nearest cell, no holes),
// summed in 32 bits and clamped to the grid's range at the end. When no station moved, the redraw gives the grids back bit for bit.
// The first epoch (base) is what the grids held when the ledger began (a continued map's tiles): it is never moved.
#ifndef ROVER_SLAM_MAP_LEDGER_HPP
#define ROVER_SLAM_MAP_LEDGER_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <unordered_map>
#include <utility>
#include <vector>

#include "../vision/grid.hpp"

namespace rover {
namespace slam {

// A rigid move of the plane: p -> R(h) p + (x, y).
struct RigidMove {
  double x = 0, y = 0, h = 0;
};

// What an epoch's cells follow. node: the stations at its two ends (the corrector's graph nodes; -1 none). Both -1: the base, never moved.
// at: each end's pose in the GRAPH's frame (the corrector's map frame, C o odometry) when the epoch was drawn; shift: the worker's own shift of
// the map frame then (the home marker's or a person's word: map = shift o graph), identity when there was none.
struct EpochTag {
  int node[2] = {-1, -1};
  double at[2][3] = {{0, 0, 0}, {0, 0, 0}};
  double shift[3] = {0, 0, 0};
  bool fixed() const { return node[0] < 0 && node[1] < 0; }
};

struct LedgerStats {
  std::uint64_t epochs = 0;         // closed, the base included
  std::uint64_t entries = 0;        // cells kept, all epochs and grids (the vectors' capacity, which close() trims to the cells: what the cap counts)
  std::uint64_t bytes = 0;          // the memory those hold: entries * 4 plus a SparseTile record per tile (the cap itself counts the entries)
  std::uint64_t redraws = 0;        // redraw() calls that rewrote the grids
  std::uint64_t redraws_refused = 0;  // the grids lacked tiles for the moved map, or the ledger had stopped
  std::uint64_t epochs_moved = 0;   // epochs moved in the last redraw
  std::uint64_t cells_written = 0;  // cells of the last redraw that differ from the grids before it, all grids
  double max_cell_move_m = 0;       // the largest move of an epoch's end station (its place) in the last redraw
};

class MapLedger {
 public:
  static constexpr int kMaxGrids = 2;
  static constexpr int kSide = TileGrid::kTileSide;
  static constexpr std::size_t kCells = TileGrid::kTileCells;

  // n grids (each with its own cell size, which must be the same, and capacity); max_entries: the cells the ledger may keep in all, after which it stops
  // (overflowed(): a redraw is then refused, and the memory is given back).
  MapLedger(const TileGrid* const* grids, int n, std::size_t max_entries) : n_(std::min(n, kMaxGrids)), max_entries_(max_entries) {
    for (int g = 0; g < n_; ++g) snap_[g].reset(new TileGrid(grids[g]->cell_m(), grids[g]->max_tiles()));
  }

  bool overflowed() const { return overflowed_; }
  const LedgerStats& stats() const { return stats_; }
  std::size_t epochs() const { return epochs_.size(); }
  const EpochTag& tag(std::size_t e) const { return epochs_[e].tag; }

  // Closes the epoch drawn since the last close: each grid's cells against the ledger's copy of them. False when the ledger is (or now becomes) full.
  bool close(const TileGrid* const* grids, const EpochTag& tag) {
    if (overflowed_) return false;
    Epoch ep;
    ep.tag = tag;
    std::size_t added = 0, added_tiles = 0;
    for (int g = 0; g < n_; ++g) {
      TileGrid& snap = *snap_[g];
      grids[g]->for_each_tile([&](int tx, int ty, const std::int8_t* cells) {
        std::int8_t* s = snap.tile_cells(tx, ty);  // (the copy has the grid's capacity, and the grid never drops a tile)
        if (s == nullptr) return;
        SparseTile st;
        st.tx = tx;
        st.ty = ty;
        for (std::size_t k = 0; k < kCells; ++k) {
          const int d = static_cast<int>(cells[k]) - static_cast<int>(s[k]);
          if (d != 0) st.cells.push_back(static_cast<std::uint32_t>(k) << 16 | static_cast<std::uint16_t>(static_cast<std::int16_t>(d)));
        }
        std::memcpy(s, cells, kCells);
        if (!st.cells.empty()) {
          st.cells.shrink_to_fit();  // push_back growth leaves up to 2x; keep only what the tile holds, and count what it holds
          added += st.cells.capacity();
          added_tiles += 1;
          ep.tiles[g].push_back(std::move(st));
        }
      });
    }
    if (stats_.entries + added > max_entries_) {
      overflowed_ = true;
      std::vector<Epoch>().swap(epochs_);
      for (int g = 0; g < n_; ++g) snap_[g].reset();
      stats_.entries = 0;
      stats_.bytes = 0;
      tiles_kept_ = 0;
      return false;
    }
    stats_.entries += added;
    tiles_kept_ += added_tiles;
    stats_.bytes = stats_.entries * sizeof(std::uint32_t) + tiles_kept_ * sizeof(SparseTile);
    ++stats_.epochs;
    epochs_.push_back(std::move(ep));
    return true;
  }

  // The grids made again from the epochs, each moved by moves(tag, &ta, &tb): the moves of its two ends, in the frame it was drawn in (a call that
  // returns false leaves the epoch where it was). lo[g], hi[g]: grid g's clamp. Every tile is rewritten in one new revision of each grid and stamped,
  // so a publisher sends them all. The caller closes the open epoch first. False, with nothing changed, when the ledger has stopped or a grid lacks the
  // tiles the moved map needs.
  template <class MoveFn>
  bool redraw(TileGrid* const* grids, const int* lo, const int* hi, MoveFn&& moves) {
    if (overflowed_) {
      ++stats_.redraws_refused;
      return false;
    }
    stats_.epochs_moved = 0;
    stats_.cells_written = 0;
    stats_.max_cell_move_m = 0;
    std::vector<Acc> acc(static_cast<std::size_t>(n_));
    stats_.epochs_moved = accumulate(0, epochs_.size(), grids[0]->cell_m(), moves, &acc);
    std::vector<std::vector<std::pair<int, int>>> keys(static_cast<std::size_t>(n_));  // every tile each grid will have: its own, then the new ones
    for (int g = 0; g < n_; ++g) {  // room for the tiles the moved map needs, before anything is written
      std::vector<std::pair<int, int>>& k = keys[static_cast<std::size_t>(g)];
      std::unordered_map<std::uint64_t, bool> have;
      grids[g]->for_each_tile([&](int tx, int ty, const std::int8_t*) {
        k.emplace_back(tx, ty);
        have[key(tx, ty)] = true;
      });
      for (const auto& kv : acc[static_cast<std::size_t>(g)].tiles)
        if (have.find(kv.first) == have.end()) k.emplace_back(key_tx(kv.first), key_ty(kv.first));
      if (k.size() > grids[g]->max_tiles()) {
        ++stats_.redraws_refused;
        return false;
      }
    }
    for (int g = 0; g < n_; ++g) {
      TileGrid& grid = *grids[g];
      const Acc& a = acc[static_cast<std::size_t>(g)];
      grid.begin_revision();
      for (const auto& k : keys[static_cast<std::size_t>(g)]) {
        std::int8_t* cells = grid.tile_cells(k.first, k.second);
        if (cells == nullptr) continue;  // (room was counted above)
        const auto it = a.tiles.find(key(k.first, k.second));
        for (std::size_t c = 0; c < kCells; ++c) {
          const int v = it == a.tiles.end() ? 0 : std::max(lo[g], std::min(hi[g], it->second[c]));
          if (v != static_cast<int>(cells[c])) ++stats_.cells_written;
          cells[c] = static_cast<std::int8_t>(v);
        }
        grid.mark_changed(k.first, k.second);
        std::int8_t* s = snap_[g]->tile_cells(k.first, k.second);
        if (s != nullptr) std::memcpy(s, cells, kCells);
      }
    }
    ++stats_.redraws;
    return true;
  }

  // For measures (slam-live): grid g of the epochs [e0, e1) alone, moved by `moves` as redraw() moves them, into `out` (an empty grid of the same cell
  // size), clamped to [lo, hi]. False when the ledger has stopped or `out` is full.
  template <class MoveFn>
  bool sum_epochs(std::size_t e0, std::size_t e1, int g, MoveFn&& moves, TileGrid* out, int lo, int hi) {
    if (overflowed_ || g < 0 || g >= n_) return false;
    std::vector<Acc> acc(static_cast<std::size_t>(n_));
    accumulate(e0, std::min(e1, epochs_.size()), out->cell_m(), moves, &acc);
    for (const auto& kv : acc[static_cast<std::size_t>(g)].tiles) {
      std::int8_t* cells = out->tile_cells(key_tx(kv.first), key_ty(kv.first));
      if (cells == nullptr) return false;
      for (std::size_t c = 0; c < kCells; ++c) cells[c] = static_cast<std::int8_t>(std::max(lo, std::min(hi, kv.second[c])));
    }
    return true;
  }

  // The move of an epoch's end: where the corrector's graph has the node now against where the drawing had it, as a move of the drawing's frame
  // (map = shift o graph, so the graph's move is conjugated by the shift). now: the node's pose in the graph's frame now.
  static RigidMove end_move(const EpochTag& t, int end, const double* now) {
    const Pose p_at{t.at[end][0], t.at[end][1], t.at[end][2]}, p_now{now[0], now[1], now[2]}, s{t.shift[0], t.shift[1], t.shift[2]};
    const Pose m = compose(p_now, inverse(p_at));            // graph frame: at -> now
    const Pose d = compose(compose(s, m), inverse(s));       // the drawing's frame
    return RigidMove{d.x, d.y, d.h};
  }

 private:
  struct SparseTile {
    int tx = 0, ty = 0;
    std::vector<std::uint32_t> cells;  // (index in the tile << 16) | the difference as 16 bits
  };
  struct Epoch {
    EpochTag tag;
    std::vector<SparseTile> tiles[kMaxGrids];
  };
  struct Acc {
    std::unordered_map<std::uint64_t, std::vector<int>> tiles;
    std::vector<int>& at(int tx, int ty) {
      std::vector<int>& v = tiles[key(tx, ty)];
      if (v.empty()) v.assign(kCells, 0);
      return v;
    }
  };
  struct Pose {
    double x, y, h;
  };
  static Pose compose(const Pose& a, const Pose& b) {
    const double c = std::cos(a.h), s = std::sin(a.h);
    return {a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, a.h + b.h};
  }
  static Pose inverse(const Pose& p) {
    const double c = std::cos(p.h), s = std::sin(p.h);
    return {-(c * p.x + s * p.y), -(-s * p.x + c * p.y), -p.h};
  }

  static std::uint64_t key(int tx, int ty) { return static_cast<std::uint64_t>(static_cast<std::uint32_t>(tx)) << 32 | static_cast<std::uint32_t>(ty); }
  static int key_tx(std::uint64_t k) { return static_cast<int>(static_cast<std::uint32_t>(k >> 32)); }
  static int key_ty(std::uint64_t k) { return static_cast<int>(static_cast<std::uint32_t>(k & 0xffffffffu)); }
  static int delta_of(std::uint32_t e) { return static_cast<int>(static_cast<std::int16_t>(static_cast<std::uint16_t>(e & 0xffffu))); }

  // An end's move too small to resample for (a tenth of a cell at the station, and 0.06 degrees: 3 mm at 3 m): the epoch is added as drawn. An end that
  // is not there counts as negligible.
  static bool negligible(const EpochTag& t, int end, const RigidMove& m) {
    if (t.node[end] < 0) return true;
    const Pose p = compose(Pose{t.shift[0], t.shift[1], t.shift[2]}, Pose{t.at[end][0], t.at[end][1], t.at[end][2]});
    const double c = std::cos(m.h), s = std::sin(m.h);
    return std::fabs(m.h) < 1e-3 && std::hypot(c * p.x - s * p.y + m.x - p.x, s * p.x + c * p.y + m.y - p.y) < 0.005;
  }

  // The epochs [e0, e1) summed into acc (one per grid), each moved by moves(); the number moved.
  template <class MoveFn>
  std::uint64_t accumulate(std::size_t e0, std::size_t e1, float cell, MoveFn&& moves, std::vector<Acc>* acc) {
    std::uint64_t n_moved = 0;
    for (std::size_t e = e0; e < e1; ++e) {
      const Epoch& ep = epochs_[e];
      RigidMove ta, tb;
      const bool moved = !ep.tag.fixed() && moves(ep.tag, &ta, &tb) && (!negligible(ep.tag, 0, ta) || !negligible(ep.tag, 1, tb));
      if (moved) ++n_moved;
      for (int g = 0; g < n_; ++g) {
        Acc* a = &(*acc)[static_cast<std::size_t>(g)];
        if (!moved) {
          for (const SparseTile& st : ep.tiles[g]) add_straight(st, a);
        } else {
          add_moved(ep, g, cell, ta, tb, a);
        }
      }
    }
    return n_moved;
  }

  static void add_straight(const SparseTile& st, Acc* acc) {
    std::vector<int>& a = acc->at(st.tx, st.ty);
    for (const std::uint32_t e : st.cells) a[e >> 16] += delta_of(e);
  }

  // One epoch's differences of grid g, moved: every target cell that a moved source tile can reach is looked up in the source (the inverse of the
  // blend, by a few fixed-point steps: the blend is a rigid move to within the two ends' difference).
  void add_moved(const Epoch& ep, int g, float cell_f, const RigidMove& ta, const RigidMove& tb, Acc* acc) {
    const double cell = static_cast<double>(cell_f);
    const EpochTag& t = ep.tag;
    const bool two = t.node[0] >= 0 && t.node[1] >= 0;
    const RigidMove& one = t.node[1] >= 0 ? tb : ta;  // a single end: the epoch follows it alone
    // The ends' places in the drawing frame (map = shift o graph), for the blend.
    const Pose s{t.shift[0], t.shift[1], t.shift[2]};
    const Pose pa = compose(s, Pose{t.at[0][0], t.at[0][1], t.at[0][2]}), pb = compose(s, Pose{t.at[1][0], t.at[1][1], t.at[1][2]});
    const double dx = pb.x - pa.x, dy = pb.y - pa.y, l2 = dx * dx + dy * dy;
    const double ca = std::cos(ta.h), sa = std::sin(ta.h), cb = std::cos(tb.h), sb = std::sin(tb.h), co = std::cos(one.h), so = std::sin(one.h);
    const auto blend = [&](double px, double py, double* fx, double* fy, double* fh) {
      if (!two) {
        *fx = co * px - so * py + one.x;
        *fy = so * px + co * py + one.y;
        *fh = one.h;
        return;
      }
      double sp = l2 < 1e-4 ? 1.0 : ((px - pa.x) * dx + (py - pa.y) * dy) / l2;
      sp = std::max(0.0, std::min(1.0, sp));
      const double ax = ca * px - sa * py + ta.x, ay = sa * px + ca * py + ta.y;
      const double bx = cb * px - sb * py + tb.x, by = sb * px + cb * py + tb.y;
      *fx = (1.0 - sp) * ax + sp * bx;
      *fy = (1.0 - sp) * ay + sp * by;
      *fh = (1.0 - sp) * ta.h + sp * tb.h;
    };
    {  // how far the ends moved (the station's place under its own move)
      const auto moved_by = [](const RigidMove& m, const Pose& p) {
        const double c = std::cos(m.h), sn = std::sin(m.h);
        return std::hypot(c * p.x - sn * p.y + m.x - p.x, sn * p.x + c * p.y + m.y - p.y);
      };
      if (t.node[1] >= 0) stats_.max_cell_move_m = std::max(stats_.max_cell_move_m, moved_by(tb, pb));
      if (t.node[0] >= 0) stats_.max_cell_move_m = std::max(stats_.max_cell_move_m, moved_by(ta, pa));
    }
    std::vector<int> dense(kCells);
    for (const SparseTile& st : ep.tiles[g]) {
      std::fill(dense.begin(), dense.end(), 0);
      int kx0 = kSide, ky0 = kSide, kx1 = -1, ky1 = -1;  // the box of the cells this epoch changed in the tile
      for (const std::uint32_t e : st.cells) {
        const int k = static_cast<int>(e >> 16);
        dense[static_cast<std::size_t>(k)] = delta_of(e);
        kx0 = std::min(kx0, k % kSide);
        kx1 = std::max(kx1, k % kSide);
        ky0 = std::min(ky0, k / kSide);
        ky1 = std::max(ky1, k / kSide);
      }
      const int cx0 = st.tx * kSide, cy0 = st.ty * kSide;
      // The target box: that box's corners under both ends' moves (the blend is between them).
      double bx0 = 1e30, by0 = 1e30, bx1 = -1e30, by1 = -1e30;
      for (int corner = 0; corner < 4; ++corner) {
        const double px = (cx0 + ((corner & 1) != 0 ? kx1 + 1 : kx0)) * cell, py = (cy0 + ((corner & 2) != 0 ? ky1 + 1 : ky0)) * cell;
        for (int w = 0; w < 2; ++w) {
          const RigidMove& m = two ? (w == 0 ? ta : tb) : one;
          const double c = std::cos(m.h), sn = std::sin(m.h);
          const double qx = c * px - sn * py + m.x, qy = sn * px + c * py + m.y;
          bx0 = std::min(bx0, qx);
          by0 = std::min(by0, qy);
          bx1 = std::max(bx1, qx);
          by1 = std::max(by1, qy);
        }
      }
      const int ix0 = TileGrid::cell_of(static_cast<float>(bx0), cell_f) - 1, ix1 = TileGrid::cell_of(static_cast<float>(bx1), cell_f) + 1;
      const int iy0 = TileGrid::cell_of(static_cast<float>(by0), cell_f) - 1, iy1 = TileGrid::cell_of(static_cast<float>(by1), cell_f) + 1;
      // The inverse: start from the single (or the end) move's inverse, then step by R(-h) (y - F(x)).
      const RigidMove& inv0 = two ? tb : one;
      const double ic = std::cos(inv0.h), is = std::sin(inv0.h);
      std::vector<int>* cur = nullptr;
      int cur_tx = 0, cur_ty = 0;
      for (int iy = iy0; iy <= iy1; ++iy) {
        for (int ix = ix0; ix <= ix1; ++ix) {
          const double yx = (ix + 0.5) * cell, yy = (iy + 0.5) * cell;
          double xx = ic * (yx - inv0.x) + is * (yy - inv0.y), xy = -is * (yx - inv0.x) + ic * (yy - inv0.y);
          if (two) {
            for (int it = 0; it < 4; ++it) {
              double fx = 0, fy = 0, fh = 0;
              blend(xx, xy, &fx, &fy, &fh);
              const double ex = yx - fx, ey = yy - fy, c = std::cos(fh), sn = std::sin(fh);
              xx += c * ex + sn * ey;
              xy += -sn * ex + c * ey;
            }
          }
          const int sx = static_cast<int>(std::floor(xx / cell)) - cx0, sy = static_cast<int>(std::floor(xy / cell)) - cy0;
          if (sx < 0 || sy < 0 || sx >= kSide || sy >= kSide) continue;
          const int d = dense[static_cast<std::size_t>(sy) * kSide + static_cast<std::size_t>(sx)];
          if (d == 0) continue;
          const int ttx = TileGrid::tile_of(ix), tty = TileGrid::tile_of(iy);
          if (cur == nullptr || ttx != cur_tx || tty != cur_ty) {
            cur = &acc->at(ttx, tty);
            cur_tx = ttx;
            cur_ty = tty;
          }
          (*cur)[static_cast<std::size_t>(TileGrid::in_tile(iy)) * kSide + static_cast<std::size_t>(TileGrid::in_tile(ix))] += d;
        }
      }
    }
  }

  int n_ = 0;
  std::size_t max_entries_ = 0;
  std::size_t tiles_kept_ = 0;
  bool overflowed_ = false;
  std::unique_ptr<TileGrid> snap_[kMaxGrids];
  std::vector<Epoch> epochs_;
  LedgerStats stats_;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_MAP_LEDGER_HPP
