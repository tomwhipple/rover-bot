// pi/vision/grid.hpp: the rover's occupancy grid, a sparse field of 64 x 64 tiles of signed bytes.
//
// The world is divided into cells of cell_m metres; each cell holds the log-odds that it is occupied,
// as a signed byte (0 unknown, positive occupied, negative free). Cells are stored in tiles of 64 x 64
// bytes that exist only where the rover has been, so a map of a large world costs little. Every tile
// and the tile table are allocated in the constructor: add() and cone() never allocate.
#ifndef ROVER_VISION_GRID_HPP
#define ROVER_VISION_GRID_HPP

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>

namespace rover {

class TileGrid {
 public:
  static constexpr int kTileSide = 64;
  static constexpr std::size_t kTileCells = static_cast<std::size_t>(kTileSide) * kTileSide;

  // Allocates every tile and the tile table; nothing is allocated afterwards.
  explicit TileGrid(float cell_m = 0.05f, std::size_t max_tiles = 256)
      : cell_m_(cell_m), max_tiles_(max_tiles) {
    table_size_ = 16;
    while (table_size_ < max_tiles_ * 2 && table_size_ < (std::size_t{1} << 30)) table_size_ <<= 1;
    table_mask_ = table_size_ - 1;
    tiles_.reset(new std::int8_t[max_tiles_ * kTileCells]());
    table_.reset(new Entry[table_size_]);
  }

  // The cell of a position: floor(x / cell_m). Cell -1 is the cell just below zero.
  static int cell_of(float x, float cell_m) { return static_cast<int>(std::floor(x / cell_m)); }
  // The tile of a cell: floor(c / 64). Cell -1 is in tile -1, at index 63.
  static int tile_of(int c) {
    const int q = c / kTileSide;
    return (c < 0 && c % kTileSide != 0) ? q - 1 : q;
  }
  // A cell's index inside its tile: 0..63, with cell -1 at 63.
  static int in_tile(int c) { return static_cast<int>(static_cast<unsigned>(c) & 63u); }

  // The cell of a position, in this grid's units.
  int cell_of(float x) const { return cell_of(x, cell_m_); }

  // The log-odds of a cell; 0 where no tile exists.
  std::int8_t get(int cx, int cy) const {
    const std::size_t i = find(tile_of(cx), tile_of(cy));
    if (table_[i].slot < 0) return 0;
    return tiles_[static_cast<std::size_t>(table_[i].slot) * kTileCells +
                  static_cast<std::size_t>(in_tile(cy)) * kTileSide + in_tile(cx)];
  }

  // Adds delta to a cell, saturating at -127 and +127, creating the tile if needed. Returns false (and
  // counts it in refused()) when a tile is needed and all max_tiles are already used.
  bool add(int cx, int cy, int delta) {
    return add_at(find(tile_of(cx), tile_of(cy)), cx, cy, delta);
  }

  // ---- direct tile access, for update loops that weight and clamp per cell (pi/slam/mapper.hpp) ----
  // (additive: nothing else in this header uses them)

  // The cell size in metres.
  float cell_m() const { return cell_m_; }

  // A tile's 4096 cells, row-major with x fastest, writable; creates the tile (all zero, stamped with the
  // current revision) when it does not exist. nullptr, counted in refused(), when all max_tiles are used.
  // Changing cells through the pointer does not stamp the tile: call mark_changed() when it did change.
  std::int8_t* tile_cells(int tx, int ty) {
    const std::size_t i = find(tx, ty);
    if (table_[i].slot < 0 && !add_at(i, tx * kTileSide, ty * kTileSide, 0)) return nullptr;
    return &tiles_[static_cast<std::size_t>(table_[i].slot) * kTileCells];
  }

  // Stamps an existing tile with the current revision (it changed in it).
  void mark_changed(int tx, int ty) {
    const std::size_t i = find(tx, ty);
    if (table_[i].slot >= 0) table_[i].revision = revision_;
  }

  // The revision a tile was last stamped with (creation, add(), cone() or mark_changed()); 0 when it does not exist.
  std::uint64_t tile_revision(int tx, int ty) const {
    const std::size_t i = find(tx, ty);
    return table_[i].slot < 0 ? 0 : table_[i].revision;
  }

  // Tiles in use.
  std::size_t tiles() const { return tiles_used_; }
  // Tiles it can hold.
  std::size_t max_tiles() const { return max_tiles_; }

  // Tiles refused because max_tiles was reached.
  std::uint64_t refused() const { return refused_; }

  // The revision counter, starting at 0.
  std::uint64_t revision() const { return revision_; }

  // The next revision, and its number.
  std::uint64_t begin_revision() {
    return ++revision_;
  }

  // Calls f(tx, ty, cells) for every tile that changed in a revision greater than rev. cells points at
  // the tile's 4096 bytes, row-major with x fastest, and stays valid for the duration of the call.
  template <class F>
  void for_each_changed_since(std::uint64_t rev, F&& f) const {
    for (std::size_t i = 0; i < table_size_; ++i) {
      const Entry& e = table_[i];
      if (e.slot >= 0 && e.revision > rev)
        f(e.tx, e.ty, &tiles_[static_cast<std::size_t>(e.slot) * kTileCells]);
    }
  }

  // Calls f(tx, ty, cells) for every tile in use, in whatever order the table holds them; cells points
  // at the tile's 4096 bytes, row-major with x fastest, and stays valid for the duration of the call.
  template <class F>
  void for_each_tile(F&& f) const {
    for (std::size_t i = 0; i < table_size_; ++i) {
      const Entry& e = table_[i];
      if (e.slot >= 0) f(e.tx, e.ty, &tiles_[static_cast<std::size_t>(e.slot) * kTileCells]);
    }
  }

  // Puts a whole tile back: the tile at (tx, ty) becomes the 4096 bytes at cells, row-major with x
  // fastest. Returns false when the grid is full (counted in refused()), or when a tile at (tx, ty) is
  // already in place: a duplicate put-back is refused, so a loader can skip and count it. The placed
  // tile is stamped with revision, as a saved map recorded it; restore_revision() brings the grid's
  // counter up to it, so that no tile is newer than the grid.
  bool load_tile(int tx, int ty, const std::int8_t* cells, std::uint64_t revision) {
    const std::size_t i = find(tx, ty);
    if (table_[i].slot >= 0) return false;  // already in place
    if (tiles_used_ >= max_tiles_) {
      ++refused_;
      return false;
    }
    const int slot = static_cast<int>(tiles_used_++);
    table_[i].slot = slot;
    table_[i].tx = tx;
    table_[i].ty = ty;
    table_[i].revision = revision;
    std::memcpy(&tiles_[static_cast<std::size_t>(slot) * kTileCells], cells, kTileCells);
    return true;
  }

  // Raises the revision counter to rev (never lowers it): for a loader, after load_tile() stamped
  // tiles with the revisions a saved map recorded.
  void restore_revision(std::uint64_t rev) {
    if (rev > revision_) revision_ = rev;
  }

  // One sonar reading from (x_m, y_m): a wide cone of half-width half_width_rad about bearing_rad,
  // reaching range_m. Cells nearer than range_m - cell_m are freed, and cells within half a cell of
  // range_m are marked occupied, but only when range_m is below the sensor's limit max_range_m (a
  // reading at the limit marks nothing). A reading beyond max_range_m counts as max_range_m. The cell
  // the sensor is in is always freed; every other cell is changed at most once, and only cells inside
  // the cone's bounding box are visited. A half-width of pi or more is the full circle.
  //
  // The per-cell work is a few multiplications: squared distances against squared limits, and the
  // cone's edge tested with a dot and a cross product against the bearing. No atan2, no sqrt, and the
  // tile table is consulted only when a row of cells enters another tile.
  void cone(float x_m, float y_m, float bearing_rad, float half_width_rad, float range_m,
            float max_range_m, int free_delta, int hit_delta) {
    if (range_m > max_range_m) range_m = max_range_m;
    if (!(range_m > 0.f)) range_m = 0.f;

    const int scx = cell_of(x_m, cell_m_);
    const int scy = cell_of(y_m, cell_m_);
    add(scx, scy, free_delta);  // the sensor's own cell

    const double x0 = x_m, y0 = y_m;
    const double cell = cell_m_;
    const double range = range_m;
    const double half_cell = 0.5 * cell;
    const bool mark_hits = range_m < max_range_m;

    // The squared limits: freed under free2, hit between hit_lo2 and hit_hi2.
    const double free_limit = range - cell;
    const double free2 = free_limit > 0. ? free_limit * free_limit : 0.;
    const double hit_lo = range - half_cell - kDistEps;
    const double hit_hi = range + half_cell + kDistEps;
    const double hit_lo2 = hit_lo > 0. ? hit_lo * hit_lo : -1.;
    const double hit_hi2 = hit_hi * hit_hi;
    const double outer2 = mark_hits ? hit_hi2 : free2;

    // Inside the cone: the angle between the cell and the bearing is at most hw. With
    // dot = d cos(a) and cross = d sin(a), that is sin(hw) * dot - cos(hw) * |cross| >= 0 for hw in
    // [0, pi), whatever the sign of cos(hw).
    const double hw = static_cast<double>(half_width_rad) + kAngleEps;
    if (hw < 0.) return;  // a negative half-width selects nothing
    const bool full_circle = hw >= kPiD;
    const double c0 = std::cos(static_cast<double>(bearing_rad));
    const double s0 = std::sin(static_cast<double>(bearing_rad));
    const double sh = std::sin(hw), ch = std::cos(hw);

    // The bounding box of the sector of radius reach about the bearing: the origin, both edge tips, the
    // axis tip, and each cardinal direction's extreme point when that direction lies in the cone.
    const double reach = range + half_cell + 1e-4;
    double minx = x0, maxx = x0, miny = y0, maxy = y0;
    auto extend = [&](double ux, double uy) {
      const double px = x0 + reach * ux, py = y0 + reach * uy;
      if (px < minx) minx = px;
      if (px > maxx) maxx = px;
      if (py < miny) miny = py;
      if (py > maxy) maxy = py;
    };
    auto in_cone = [&](double ux, double uy) {
      return full_circle || sh * (ux * c0 + uy * s0) - ch * std::fabs(ux * s0 - uy * c0) >= 0.;
    };
    if (full_circle) {
      extend(1., 0.);
      extend(-1., 0.);
      extend(0., 1.);
      extend(0., -1.);
    } else {
      const double b = static_cast<double>(bearing_rad);
      extend(c0, s0);
      extend(std::cos(b - hw), std::sin(b - hw));
      extend(std::cos(b + hw), std::sin(b + hw));
      if (in_cone(1., 0.)) extend(1., 0.);
      if (in_cone(-1., 0.)) extend(-1., 0.);
      if (in_cone(0., 1.)) extend(0., 1.);
      if (in_cone(0., -1.)) extend(0., -1.);
    }

    const int ix0 = static_cast<int>(std::floor(minx / cell)) - 1;
    const int ix1 = static_cast<int>(std::floor(maxx / cell)) + 1;
    const int iy0 = static_cast<int>(std::floor(miny / cell)) - 1;
    const int iy1 = static_cast<int>(std::floor(maxy / cell)) + 1;

    // The tile the last change went to: its table slot, and the cells it covers. Rows run along x, so
    // the table is looked up again only when a cell leaves the tile (or the row enters another one).
    std::size_t slot = 0;
    int tile_cx0 = 1, tile_cx1 = 0, tile_cy = 0;  // an empty range: the first change looks up
    for (int cy = iy0; cy <= iy1; ++cy) {
      const double dy = (static_cast<double>(cy) + 0.5) * cell - y0;
      const double dy2 = dy * dy;
      if (dy2 > outer2) continue;
      for (int cx = ix0; cx <= ix1; ++cx) {
        const double dx = (static_cast<double>(cx) + 0.5) * cell - x0;
        const double d2 = dx * dx + dy2;
        if (d2 > outer2) continue;
        int delta;
        if (d2 < free2) {
          delta = free_delta;
        } else if (mark_hits && d2 >= hit_lo2 && d2 <= hit_hi2) {
          delta = hit_delta;
        } else {
          continue;
        }
        if (cx == scx && cy == scy) continue;  // already freed
        if (!full_circle && sh * (dx * c0 + dy * s0) - ch * std::fabs(dx * s0 - dy * c0) < 0.) continue;

        if (cx < tile_cx0 || cx > tile_cx1 || tile_of(cy) != tile_cy) {
          const int tx = tile_of(cx);
          tile_cy = tile_of(cy);
          tile_cx0 = tx * kTileSide;
          tile_cx1 = tile_cx0 + kTileSide - 1;
          slot = find(tx, tile_cy);
        }
        add_at(slot, cx, cy, delta);
      }
    }
  }

 private:
  // add() once the tile's table slot is known (from find()).
  bool add_at(std::size_t i, int cx, int cy, int delta) {
    if (table_[i].slot < 0) {
      if (tiles_used_ >= max_tiles_) {
        ++refused_;
        return false;
      }
      const int slot = static_cast<int>(tiles_used_++);
      table_[i].slot = slot;
      table_[i].tx = tile_of(cx);
      table_[i].ty = tile_of(cy);
      table_[i].revision = revision_;
      std::memset(&tiles_[static_cast<std::size_t>(slot) * kTileCells], 0, kTileCells);
    }
    std::int8_t& cell = tiles_[static_cast<std::size_t>(table_[i].slot) * kTileCells +
                               static_cast<std::size_t>(in_tile(cy)) * kTileSide + in_tile(cx)];
    int v = static_cast<int>(cell) + delta;
    if (v > 127) v = 127;
    if (v < -127) v = -127;
    cell = static_cast<std::int8_t>(v);
    table_[i].revision = revision_;
    return true;
  }

  // One tile's slot in the table: its coordinates, its index in the tile storage, and the revision in
  // force when it last changed. slot < 0 marks an empty table entry.
  struct Entry {
    std::int32_t tx = 0;
    std::int32_t ty = 0;
    std::int32_t slot = -1;
    std::uint64_t revision = 0;
  };

  static constexpr double kPiD = 3.14159265358979323846;
  static constexpr double kAngleEps = 1e-6;
  static constexpr double kDistEps = 1e-5;

  // The table slot holding a tile, or the first empty slot after its probe sequence.
  std::size_t find(int tx, int ty) const {
    std::size_t i = hash(tx, ty) & table_mask_;
    for (std::size_t n = 0; n <= table_size_; ++n, i = (i + 1) & table_mask_) {
      const Entry& e = table_[i];
      if (e.slot < 0) return i;
      if (e.tx == tx && e.ty == ty) return i;
    }
    return i;  // unreachable: the table is never full
  }

  static std::size_t hash(int tx, int ty) {
    std::uint64_t h = (static_cast<std::uint64_t>(static_cast<std::uint32_t>(tx)) << 32) |
                      static_cast<std::uint32_t>(ty);
    h ^= h >> 33;
    h *= 0xff51afd7ed558ccdULL;
    h ^= h >> 33;
    return static_cast<std::size_t>(h);
  }

  float cell_m_;
  std::size_t max_tiles_;
  std::size_t table_size_ = 0;
  std::size_t table_mask_ = 0;
  std::unique_ptr<std::int8_t[]> tiles_;
  std::unique_ptr<Entry[]> table_;
  std::size_t tiles_used_ = 0;
  std::uint64_t revision_ = 0;
  std::uint64_t refused_ = 0;
};

}  // namespace rover

#endif  // ROVER_VISION_GRID_HPP