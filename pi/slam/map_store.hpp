// pi/slam/map_store.hpp: the rover's map on disk, saved and loaded between power cycles. A map is one
// file, written so that a power loss at any point leaves either the whole old map or the whole new one,
// never a half-written map, and read so that a damaged file is refused whole or repaired tile by tile.
// Header-only, C++17, standard library and POSIX only; no zlib.
//
// The file (version 1, every integer little-endian):
//   header, 32 bytes: magic "RVMAP\0\0\1" (8 bytes), uint32 version = 1, float32 cell_m,
//     uint32 tile_side = 64, uint32 tile_count, uint64 saved_revision (the grid's revision when saved)
//   then tile_count records, each: int32 tx, int32 ty, uint64 tile_revision (the revision the tile was
//     last stamped with: a loaded grid has the same tile revisions and the same revision as the saved
//     one, so what a viewer has already been sent stays valid across a restart, and for_each_changed_since
//     sees the loaded tiles), the tile's 4096 bytes of cells (row-major, y then x, as the grid stores
//     them), uint32 crc32 over the record's preceding 4112 bytes
//   footer, 12 bytes: magic "RVEND\0\0\0" (8 bytes), uint32 crc32 over the 32 header bytes
// CRC-32 is the common one (crc32.hpp, the one function every file of the saved map uses).
//
// Tiles are written in ascending (ty, tx) order, so the same map always gives the same bytes.
//
// ONE TILE FORMAT. The tile record above (4116 bytes: tx, ty, revision, 4096 cells, CRC) is the only on-disk
// form of a tile. map_files.hpp's FileMapSink (the replay viewer's output: one file per changed tile,
// t_<tx>_<ty>.bin, unsynced and overwritten in place) writes exactly one such record per file, with
// encode_tile_record() below, and reads it back with decode_tile_record(): the feed and the saved map are
// the same bytes for a tile. The feed's files are still not synced or kept: a torn tile file costs one picture.
//
// save() takes the grid; save_tiles() takes a list of tiles (the saver of roverslam keeps a copy of the map's
// tiles that is not a TileGrid, see station_worker.hpp) and makes the same file.
//
// Saving writes path + ".tmp", fsyncs the file, closes it, renames it over path, and fsyncs the
// directory. The previous map, if any, is kept as path + ".bak" by a hard link made before the
// temporary file is written, so that at every instant the file at path is a complete map (a rename
// would take path away until the new file stood in its place; see save()). A previous map that is
// itself damaged does not replace a backup that is whole. A failure at any step leaves the previous
// path untouched, removes the temporary file if it can, and returns false with a message from error().
//
// Loading never trusts the file: a wrong magic, version, tile_side or cell_m, a file that is not
// exactly the size the header promises, or a footer that is not the header's making refuses the whole
// file and leaves the grid empty. A tile record whose CRC is wrong is skipped and counted by
// tiles_skipped(), and the rest load; a duplicate (tx, ty) is skipped and counted too, as is a tile
// that does not fit the grid's max_tiles. load_newest() reads the file that is whole: path, unless
// path is refused or has damaged tiles and path + ".bak" is better (whole, or with fewer damaged
// tiles); it says which one it used with loaded_from(). A grid is therefore never filled from a file
// with a tile missing while a whole backup exists.
#ifndef ROVER_SLAM_MAP_STORE_HPP
#define ROVER_SLAM_MAP_STORE_HPP

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include <fcntl.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

#include "../vision/grid.hpp"
#include "crc32.hpp"

namespace rover {
namespace slam {

namespace map_store_detail {

// The file's magic, version and layout, as the format at the top of the file fixes them.
constexpr unsigned char kMagic[8] = {'R', 'V', 'M', 'A', 'P', 0, 0, 1};
constexpr unsigned char kEndMagic[8] = {'R', 'V', 'E', 'N', 'D', 0, 0, 0};
constexpr std::uint32_t kVersion = 1;
constexpr std::size_t kHeaderSize = 32;
constexpr std::size_t kRecordSize = 4 + 4 + 8 + TileGrid::kTileCells + 4;  // 4116
constexpr std::size_t kFooterSize = 12;

// Little-endian field access, written and read one field at a time: records are never dumped as a
// struct, so padding and endianness cannot leak into the file (the recording's own helpers, in its
// detail namespace).
inline void put_u32(unsigned char* p, std::uint32_t v) {
  for (int k = 0; k < 4; ++k) p[k] = static_cast<unsigned char>((v >> (8 * k)) & 0xffu);
}

inline void put_u64(unsigned char* p, std::uint64_t v) {
  for (int k = 0; k < 8; ++k) p[k] = static_cast<unsigned char>((v >> (8 * k)) & 0xffu);
}

inline void put_i32(unsigned char* p, std::int32_t v) {
  put_u32(p, static_cast<std::uint32_t>(v));
}

inline std::uint32_t get_u32(const unsigned char* p) {
  std::uint32_t v = 0;
  for (int k = 0; k < 4; ++k) v |= static_cast<std::uint32_t>(p[k]) << (8 * k);
  return v;
}

inline std::uint64_t get_u64(const unsigned char* p) {
  std::uint64_t v = 0;
  for (int k = 0; k < 8; ++k) v |= static_cast<std::uint64_t>(p[k]) << (8 * k);
  return v;
}

inline std::int32_t get_i32(const unsigned char* p) {
  return static_cast<std::int32_t>(get_u32(p));
}

// A float32 through its bits, so the file is little-endian whatever the machine is.
inline void put_f32(unsigned char* p, float v) {
  static_assert(sizeof(float) == 4, "a float32 is four bytes");
  std::uint32_t bits;
  std::memcpy(&bits, &v, sizeof(bits));
  put_u32(p, bits);
}

inline float get_f32(const unsigned char* p) {
  static_assert(sizeof(float) == 4, "a float32 is four bytes");
  std::uint32_t bits = get_u32(p);
  float v;
  std::memcpy(&v, &bits, sizeof(v));
  return v;
}

// Writes all of n bytes, retrying after EINTR; false with errno from the failing write.
inline bool write_all(int fd, const void* data, std::size_t n) {
  const unsigned char* p = static_cast<const unsigned char*>(data);
  std::size_t left = n;
  while (left > 0) {
    const ssize_t w = ::write(fd, p, left);
    if (w < 0) {
      if (errno == EINTR) continue;
      return false;
    }
    p += w;
    left -= static_cast<std::size_t>(w);
  }
  return true;
}

// Reads exactly n bytes at an offset, retrying after EINTR; false on an error or a file that ends
// early.
inline bool pread_all(int fd, void* out, std::size_t n, std::uint64_t offset) {
  unsigned char* p = static_cast<unsigned char*>(out);
  std::size_t got = 0;
  while (got < n) {
    const ssize_t r = ::pread(fd, p + got, n - got, static_cast<off_t>(offset + got));
    if (r < 0) {
      if (errno == EINTR) continue;
      return false;
    }
    if (r == 0) return false;
    got += static_cast<std::size_t>(r);
  }
  return true;
}

// fsync, retrying after EINTR.
inline bool fsync_all(int fd) {
  for (;;) {
    if (::fsync(fd) == 0) return true;
    if (errno == EINTR) continue;
    return false;
  }
}

// One tile as a record (kRecordSize bytes): tx, ty, the tile's revision, its 4096 cells, the CRC-32 of the rest.
// The only on-disk form of a tile: the saved map holds a run of them, and the replay viewer's tile files
// (map_files.hpp) hold one each.
inline void encode_tile_record(unsigned char* rec, std::int32_t tx, std::int32_t ty, std::uint64_t revision,
                               const std::int8_t* cells) {
  put_i32(rec, tx);
  put_i32(rec + 4, ty);
  put_u64(rec + 8, revision);
  std::memcpy(rec + 16, cells, TileGrid::kTileCells);
  put_u32(rec + kRecordSize - 4, crc32(rec, kRecordSize - 4));
}

// Reads a record back: false when its CRC is wrong. The cells are at rec + 16 (not copied).
inline bool decode_tile_record(const unsigned char* rec, std::int32_t* tx, std::int32_t* ty, std::uint64_t* revision) {
  if (get_u32(rec + kRecordSize - 4) != crc32(rec, kRecordSize - 4)) return false;
  *tx = get_i32(rec);
  *ty = get_i32(rec + 4);
  *revision = get_u64(rec + 8);
  return true;
}

// The directory of a path: everything up to the last '/', or "." for a bare name.
inline std::string dir_of(const std::string& path) {
  const std::size_t slash = path.find_last_of('/');
  if (slash == std::string::npos) return ".";
  if (slash == 0) return "/";
  return path.substr(0, slash);
}

}  // namespace map_store_detail

// Saves a TileGrid to one file and loads it back, safely against a power loss in the middle of a save
// and against a damaged file. See the format and the guarantees at the top of the file.
class MapStore {
 public:
  MapStore() = default;

  MapStore(const MapStore&) = delete;
  MapStore& operator=(const MapStore&) = delete;

  // Saves the grid to path. The previous map at path, if any, is kept as path + ".bak" first, by a
  // hard link: the link gives the old inode a second name and leaves path itself in place, so at
  // every instant - mid-save or not - the file at path is a complete map, and once the link is made
  // path.bak is one too. A rename would take path away until the new file is renamed over it, and a
  // power loss in that window would leave the map only under its backup's name. If an old .bak is in
  // the way it is removed and the link made again: for that instant the backup is missing, but path
  // still holds the complete map. The new map goes to path + ".tmp", is fsynced, and is renamed over
  // path; the directory is fsynced too, so the rename survives a power loss. A failure at any step
  // leaves the previous path untouched, removes the temporary file if it can, and returns false with
  // a message from error().
  bool save(const TileGrid& grid, const char* path) {
    // The tiles as a list; the cell pointers stay valid for the grid's lifetime, and the grid does not change
    // under a save.
    std::vector<TileRef> tiles;
    try {
      tiles.reserve(grid.tiles());
      grid.for_each_tile([&](int tx, int ty, const std::int8_t* cells) {
        tiles.push_back(TileRef{tx, ty, grid.tile_revision(tx, ty), cells});
      });
    } catch (...) {
      err_ = "map store: out of memory";
      return false;
    }
    return save_tiles(tiles.data(), tiles.size(), grid.cell_m(), grid.revision(), path);
  }

  // One tile of a map to be saved: the coordinates, the revision it last changed in and its 4096 cells (valid
  // for the call).
  struct TileRef {
    std::int32_t tx;
    std::int32_t ty;
    std::uint64_t revision;
    const std::int8_t* cells;
  };

  // The same save from a list of tiles (any order; the file has them in ascending (ty, tx)) and the map's
  // revision and cell size: what save() does, for a caller whose copy of the map is not a TileGrid.
  bool save_tiles(const TileRef* list, std::size_t count, float cell_m, std::uint64_t revision, const char* path) {
    err_.clear();
    if (path == nullptr || *path == '\0') {
      err_ = "map store: empty path";
      return false;
    }
    const std::string p(path);
    const std::string tmp = p + ".tmp";
    const std::string bak = p + ".bak";

    // Keep the previous map, if any, as path + ".bak" (the order chosen and why: see above).
    struct stat st;
    if (::stat(p.c_str(), &st) == 0) {
      if (!S_ISREG(st.st_mode)) {
        err_ = "map store: " + p + " is not a regular file";
        return false;
      }
      // A map that has rotted on the card is not worth more than the backup it would replace: the
      // backup is rotated only when the map is whole, or when the backup is not.
      const bool rotate = scan(p, 0.f, false).state == Scan::kWhole || scan(bak, 0.f, false).state != Scan::kWhole;
      err_.clear();
      bool kept = !rotate;
      if (rotate) {
        kept = ::link(p.c_str(), bak.c_str()) == 0;
        if (!kept && errno == EEXIST) {
          ::unlink(bak.c_str());  // the backup of the save before this one is stale
          kept = ::link(p.c_str(), bak.c_str()) == 0;
        }
      }
      if (!kept) {
        err_ = "map store: cannot keep " + bak + ": " + std::strerror(errno);
        return false;
      }
    } else if (errno != ENOENT) {
      err_ = "map store: cannot stat " + p + ": " + std::strerror(errno);
      return false;
    }

    // The tiles in the order they are written: ascending (ty, tx), so the same map always gives the
    // same bytes (the caller's list may be in hash order).
    std::vector<TileRef> tiles;
    try {
      tiles.assign(list, list + count);
    } catch (...) {
      err_ = "map store: out of memory";
      return false;
    }
    std::sort(tiles.begin(), tiles.end(), [](const TileRef& a, const TileRef& b) {
      if (a.ty != b.ty) return a.ty < b.ty;
      return a.tx < b.tx;
    });

    unsigned char header[map_store_detail::kHeaderSize];
    std::memcpy(header, map_store_detail::kMagic, sizeof(map_store_detail::kMagic));
    map_store_detail::put_u32(header + 8, map_store_detail::kVersion);
    map_store_detail::put_f32(header + 12, cell_m);
    map_store_detail::put_u32(header + 16, static_cast<std::uint32_t>(TileGrid::kTileSide));
    map_store_detail::put_u32(header + 20, static_cast<std::uint32_t>(tiles.size()));
    map_store_detail::put_u64(header + 24, revision);

    int fd = ::open(tmp.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0666);
    if (fd < 0) {
      err_ = "map store: cannot create " + tmp + ": " + std::strerror(errno);
      ::unlink(tmp.c_str());  // a stale temporary file from a run before this one goes too
      return false;
    }

    bool ok = map_store_detail::write_all(fd, header, sizeof(header));
    int syserr = ok ? 0 : errno;
    unsigned char rec[map_store_detail::kRecordSize];
    if (ok) {
      for (const TileRef& t : tiles) {
        map_store_detail::encode_tile_record(rec, t.tx, t.ty, t.revision, t.cells);
        ok = map_store_detail::write_all(fd, rec, sizeof(rec));
        if (!ok) {
          syserr = errno;
          break;
        }
      }
    }
    unsigned char footer[map_store_detail::kFooterSize];
    if (ok) {
      std::memcpy(footer, map_store_detail::kEndMagic, sizeof(map_store_detail::kEndMagic));
      map_store_detail::put_u32(footer + 8,
                                crc32(header, sizeof(header)));
      ok = map_store_detail::write_all(fd, footer, sizeof(footer));
      if (!ok) syserr = errno;
    }
    if (ok) {
      ok = map_store_detail::fsync_all(fd);
      if (!ok) syserr = errno;
    }
    ::close(fd);
    if (!ok) {
      err_ = "map store: cannot write " + tmp + ": " + std::strerror(syserr);
      ::unlink(tmp.c_str());  // the temporary file goes; the previous map at path is untouched
      return false;
    }

    if (::rename(tmp.c_str(), p.c_str()) != 0) {
      err_ = "map store: cannot rename " + tmp + " to " + p + ": " + std::strerror(errno);
      ::unlink(tmp.c_str());
      return false;
    }

    // The directory, so the rename survives a power loss too.
    const int dir = ::open(map_store_detail::dir_of(p).c_str(), O_RDONLY | O_CLOEXEC);
    if (dir < 0) {
      err_ = "map store: the map is at " + p + ", but its directory cannot be opened to fsync: " +
             std::strerror(errno);
      return false;
    }
    const bool synced = map_store_detail::fsync_all(dir);
    const int direrr = synced ? 0 : errno;
    ::close(dir);
    if (!synced) {
      err_ = "map store: the map is at " + p +
             ", but its directory cannot be fsynced, so the rename may not be durable: " +
             std::strerror(direrr);
      return false;
    }
    return true;
  }

  // Loads path into grid, which must be empty: a non-empty grid is refused and left as it is. The
  // file is never trusted (see the top of the file); a whole-file refusal leaves the grid empty, a
  // tile record that is damaged, a duplicate, or too large for the grid is skipped and counted by
  // tiles_skipped(), and the rest load. On success loaded_from() names the file that was read.
  bool load(TileGrid* grid, const char* path) {
    err_.clear();
    skipped_ = 0;
    loaded_from_.clear();
    if (grid == nullptr) {
      err_ = "map store: no grid to load into";
      return false;
    }
    if (path == nullptr || *path == '\0') {
      err_ = "map store: empty path";
      return false;
    }
    if (grid->tiles() != 0) {
      err_ = "map store: a map is loaded into an empty grid; this one holds tiles";
      return false;
    }
    const std::string p(path);
    Opened o;
    if (!open_map(p, grid->cell_m(), true, &o)) return false;

    // The tiles, one record at a time through one tile-sized buffer on the stack: nothing here
    // allocates with the file, and the descriptor is closed on every path below. A read error in the
    // middle (the card failing, not a damaged file) returns false with the tiles read so far in the
    // grid; load_newest() has read the whole file once before it comes to this.
    unsigned char rec[map_store_detail::kRecordSize];
    for (std::uint32_t k = 0; k < o.count; ++k) {
      if (!map_store_detail::pread_all(o.fd, rec, sizeof(rec),
                                       map_store_detail::kHeaderSize +
                                           static_cast<std::uint64_t>(k) * map_store_detail::kRecordSize)) {
        err_ = "map store: cannot read tile record " + std::to_string(k) + " of " + p + ": " +
               std::strerror(errno);
        ::close(o.fd);
        return false;
      }
      if (map_store_detail::get_u32(rec + sizeof(rec) - 4) !=
          crc32(rec, sizeof(rec) - 4)) {
        ++skipped_;  // a damaged tile: skipped, and the rest load
        continue;
      }
      const std::int32_t tx = map_store_detail::get_i32(rec);
      const std::int32_t ty = map_store_detail::get_i32(rec + 4);
      // A tile newer than the map it is in cannot be: it is stamped with the map's revision instead.
      const std::uint64_t rev = std::min(map_store_detail::get_u64(rec + 8), o.saved_revision);
      if (!grid->load_tile(tx, ty, reinterpret_cast<const std::int8_t*>(rec + 16), rev)) {
        ++skipped_;  // a duplicate of a tile already in place, or one that does not fit the grid
        continue;
      }
    }
    ::close(o.fd);
    grid->restore_revision(o.saved_revision);
    loaded_from_ = p;
    return true;
  }

  // Tries path and path + ".bak" and loads the better of the two: path if it is whole, else the backup
  // if that is, else the one with fewer damaged tiles (path on a tie). A file is refused entirely, or
  // damaged in some tiles, or whole; each is read once to find out before the grid is touched. On
  // success loaded_from() names the file that was read; when both are refused, error() says why, and
  // the grid is untouched.
  bool load_newest(TileGrid* grid, const char* path) {
    err_.clear();
    if (path == nullptr || *path == '\0') {
      err_ = "map store: empty path";
      return false;
    }
    if (grid == nullptr || grid->tiles() != 0) return load(grid, path);  // refused with its reason
    const std::string p(path), bak = p + ".bak";
    const Scan sm = scan(p, grid->cell_m(), true);
    const Scan sb = scan(bak, grid->cell_m(), true);
    const bool main_ok = sm.state != Scan::kRefused, bak_ok = sb.state != Scan::kRefused;
    if (!main_ok && !bak_ok) {
      err_ = sm.why + "; the backup " + bak + " is refused too: " + sb.why;
      skipped_ = 0;
      loaded_from_.clear();
      return false;
    }
    const bool use_main = main_ok && (!bak_ok || sm.bad <= sb.bad);
    return load(grid, use_main ? p.c_str() : bak.c_str());
  }

  // The message of the failure that made the last call return false, or "" while none has happened.
  const std::string& error() const { return err_; }

  // The path the last successful load read, or "" when none has.
  const std::string& loaded_from() const { return loaded_from_; }

  // Tile records the last load skipped: one whose CRC was wrong, one whose tile was already in place
  // (a duplicate), or one that did not fit the grid's max_tiles.
  std::uint64_t tiles_skipped() const { return skipped_; }

 private:
  // A map file that open_map() has checked as far as its header, size and footer.
  struct Opened {
    int fd = -1;
    std::uint32_t count = 0;
    std::uint64_t saved_revision = 0;
  };

  // What scan() found: the file refused entirely (why says why), or readable with bad damaged tiles
  // (kWhole when none).
  struct Scan {
    enum State { kRefused, kDamaged, kWhole };
    State state = kRefused;
    std::uint64_t bad = 0;
    std::string why;
  };

  // Reads every record of a map file and counts the ones whose CRC is wrong. Changes err_ (callers
  // that must keep it clear it).
  Scan scan(const std::string& p, float want_cell, bool check_cell) {
    Scan s;
    Opened o;
    if (!open_map(p, want_cell, check_cell, &o)) {
      s.why = err_;
      return s;
    }
    unsigned char rec[map_store_detail::kRecordSize];
    for (std::uint32_t k = 0; k < o.count; ++k) {
      if (!map_store_detail::pread_all(o.fd, rec, sizeof(rec),
                                       map_store_detail::kHeaderSize +
                                           static_cast<std::uint64_t>(k) * map_store_detail::kRecordSize)) {
        s.why = "map store: cannot read tile record " + std::to_string(k) + " of " + p + ": " +
                std::strerror(errno);
        ::close(o.fd);
        return s;
      }
      if (map_store_detail::get_u32(rec + sizeof(rec) - 4) != crc32(rec, sizeof(rec) - 4))
        ++s.bad;
    }
    ::close(o.fd);
    s.state = s.bad == 0 ? Scan::kWhole : Scan::kDamaged;
    return s;
  }

  // Opens p and checks what can be checked without reading a tile: size, magic, version, tile side,
  // cell size (when check_cell), the size the tile count promises, the footer and the header's CRC.
  // True with the descriptor open in o (the caller closes it); false with err_ set and nothing open.
  bool open_map(const std::string& p, float want_cell, bool check_cell, Opened* o) {
    const int fd = ::open(p.c_str(), O_RDONLY | O_CLOEXEC | O_NONBLOCK);
    if (fd < 0) {
      err_ = "map store: cannot open " + p + ": " + std::strerror(errno);
      return false;
    }
    struct stat st;
    if (::fstat(fd, &st) != 0) {
      err_ = "map store: cannot stat " + p + ": " + std::strerror(errno);
      ::close(fd);
      return false;
    }
    if (!S_ISREG(st.st_mode)) {
      err_ = "map store: " + p + " is not a regular file";
      ::close(fd);
      return false;
    }
    const std::uint64_t size = static_cast<std::uint64_t>(st.st_size);

    // The header, and the promise the tile count makes about the file's size. Every check below runs
    // before a single tile is read, so a whole-file refusal leaves the grid empty; a tile count the
    // file's size cannot hold is refused here, before any tile is read.
    unsigned char header[map_store_detail::kHeaderSize];
    if (size < map_store_detail::kHeaderSize + map_store_detail::kFooterSize) {
      err_ = "map store: " + p + " is too short to hold a map";
      ::close(fd);
      return false;
    }
    if (!map_store_detail::pread_all(fd, header, sizeof(header), 0)) {
      err_ = "map store: cannot read the header of " + p + ": " + std::strerror(errno);
      ::close(fd);
      return false;
    }
    if (std::memcmp(header, map_store_detail::kMagic, sizeof(map_store_detail::kMagic)) != 0) {
      err_ = "map store: " + p + " is not a map file (its magic is wrong)";
      ::close(fd);
      return false;
    }
    if (map_store_detail::get_u32(header + 8) != map_store_detail::kVersion) {
      err_ = "map store: " + p + " is a version " + std::to_string(map_store_detail::get_u32(header + 8)) +
             " map; this reads version " + std::to_string(map_store_detail::kVersion);
      ::close(fd);
      return false;
    }
    if (map_store_detail::get_u32(header + 16) != static_cast<std::uint32_t>(TileGrid::kTileSide)) {
      err_ = "map store: " + p + " has tiles " + std::to_string(map_store_detail::get_u32(header + 16)) +
             " cells on a side; this reads " + std::to_string(TileGrid::kTileSide);
      ::close(fd);
      return false;
    }
    const float cell_m = map_store_detail::get_f32(header + 12);
    // Written so that a NaN fails it: a comparison with a NaN is false, so "differs by more than" would
    // let it through.
    if (!std::isfinite(cell_m) ||
        (check_cell && !(std::fabs(static_cast<double>(cell_m) - static_cast<double>(want_cell)) <= 1e-6))) {
      err_ = "map store: " + p + " is a map of " + std::to_string(cell_m) + " m cells; the grid's are " +
             std::to_string(want_cell) + " m";
      ::close(fd);
      return false;
    }
    const std::uint32_t tile_count = map_store_detail::get_u32(header + 20);
    const std::uint64_t expected =
        map_store_detail::kHeaderSize +
        static_cast<std::uint64_t>(tile_count) * map_store_detail::kRecordSize +
        map_store_detail::kFooterSize;
    if (size != expected) {
      err_ = "map store: " + p + " holds " + std::to_string(size) + " bytes; a map of " +
             std::to_string(tile_count) + " tiles needs " + std::to_string(expected);
      ::close(fd);
      return false;
    }

    // The footer: its magic, and its CRC over the header just read.
    unsigned char footer[map_store_detail::kFooterSize];
    if (!map_store_detail::pread_all(fd, footer, sizeof(footer), expected - map_store_detail::kFooterSize)) {
      err_ = "map store: cannot read the footer of " + p + ": " + std::strerror(errno);
      ::close(fd);
      return false;
    }
    if (std::memcmp(footer, map_store_detail::kEndMagic, sizeof(map_store_detail::kEndMagic)) != 0 ||
        map_store_detail::get_u32(footer + 8) !=
            crc32(header, sizeof(header))) {
      err_ = "map store: " + p +
             " is damaged: its footer is missing or its header's checksum (CRC) does not match";
      ::close(fd);
      return false;
    }
    o->fd = fd;
    o->count = tile_count;
    o->saved_revision = map_store_detail::get_u64(header + 24);
    return true;
  }

  std::string err_;
  std::string loaded_from_;
  std::uint64_t skipped_ = 0;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_MAP_STORE_HPP