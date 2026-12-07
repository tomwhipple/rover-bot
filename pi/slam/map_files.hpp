// pi/slam/map_files.hpp: the map as files, for the replay tool and the tests (not for the Pi's real-time
// thread: it allocates and does I/O).
//
//   FileMapSink       a MapSink that writes each changed tile to DIR/tiles/t_<tx>_<ty>.bin and, after each
//                     publish, DIR/map.txt (revision, tile bounds, cell size). A tile file is ONE RECORD OF
//                     THE MAP STORE (map_store.hpp: 4116 bytes, little-endian: int32 tx, int32 ty, uint64
//                     revision, the 4096 cells as signed bytes row-major with x fastest, uint32 CRC-32 of the
//                     rest), the one on-disk form of a tile; the tile's cell (0,0) is at x = tx * 64 * cell_m,
//                     the cell size is in map.txt. This is the viewer's live feed (files unsynced and
//                     overwritten in place), not the map's saved copy, which is the same records in one
//                     synced file: pi/slam/map_store.hpp.
//   write_map_images  DIR/map.png (grey, one pixel per cell, +x to the right and +y up, unknown mid-grey, free
//                     lighter, occupied darker) and DIR/path.png (the same in colour with the path drawn: the
//                     start green, the end blue, the line red), both cropped to what the map holds.
//   write_png         a PNG writer with stored (uncompressed) deflate blocks: the images are small.
#ifndef ROVER_SLAM_MAP_FILES_HPP
#define ROVER_SLAM_MAP_FILES_HPP

#include <sys/stat.h>
#include <sys/types.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "crc32.hpp"
#include "map_store.hpp"
#include "mapper.hpp"

namespace rover {
namespace slam {

// Makes dir and the directories above it, as mkdir -p. True when it exists afterwards.
inline bool make_dirs(const std::string& dir) {
  std::string cur;
  for (std::size_t i = 0; i <= dir.size(); ++i) {
    if (i == dir.size() || dir[i] == '/') {
      if (!cur.empty() && ::mkdir(cur.c_str(), 0755) != 0 && errno != EEXIST) return false;
    }
    if (i < dir.size()) cur += dir[i];
  }
  struct stat st;
  return ::stat(dir.c_str(), &st) == 0 && S_ISDIR(st.st_mode);
}

// What a tile file says besides its cells (read_tile_file).
struct TileFileHeader {
  std::int32_t tx = 0, ty = 0;
  std::uint64_t rev = 0;
  std::uint64_t revision() const { return rev; }
};

class FileMapSink : public MapSink {
 public:
  FileMapSink(const std::string& dir, float cell_m) : dir_(dir), cell_m_(cell_m) {
    ok_ = make_dirs(dir_ + "/tiles");
    if (!ok_) std::fprintf(stderr, "map: cannot make %s/tiles: %s\n", dir_.c_str(), std::strerror(errno));
  }
  bool ok() const { return ok_; }
  std::uint64_t tiles_written() const { return tiles_; }

  void on_tile(int tx, int ty, std::uint64_t revision, const std::int8_t* cells) override {
    if (!ok_) return;
    char name[64];
    std::snprintf(name, sizeof name, "/tiles/t_%d_%d.bin", tx, ty);
    std::FILE* f = std::fopen((dir_ + name).c_str(), "wb");
    if (f == nullptr) {
      ok_ = false;
      return;
    }
    unsigned char rec[map_store_detail::kRecordSize];
    map_store_detail::encode_tile_record(rec, tx, ty, revision, cells);
    const bool good = std::fwrite(rec, 1, sizeof rec, f) == sizeof rec;
    ok_ = std::fclose(f) == 0 && good && ok_;
    ++tiles_;
  }

  void on_published(std::uint64_t revision, const MapBounds& b) override {
    if (!ok_) return;
    std::FILE* f = std::fopen((dir_ + "/map.txt").c_str(), "w");
    if (f == nullptr) {
      ok_ = false;
      return;
    }
    std::fprintf(f, "revision %llu\ncell_m %.4f\ntile_cells %d\n", static_cast<unsigned long long>(revision),
                 static_cast<double>(cell_m_), TileGrid::kTileSide);
    if (!b.empty) std::fprintf(f, "tile_bounds %d %d %d %d\n", b.tx0, b.ty0, b.tx1, b.ty1);
    ok_ = std::fclose(f) == 0 && ok_;
  }

 private:
  std::string dir_;
  float cell_m_;
  bool ok_ = false;
  std::uint64_t tiles_ = 0;
};

// Reads a tile file back (the tests, and anything that wants a saved map). False when it is not one: the
// wrong size, or a CRC that does not match.
inline bool read_tile_file(const std::string& path, TileFileHeader* h, std::vector<std::int8_t>* cells) {
  std::FILE* f = std::fopen(path.c_str(), "rb");
  if (f == nullptr) return false;
  unsigned char rec[map_store_detail::kRecordSize + 1];
  const std::size_t n = std::fread(rec, 1, sizeof rec, f);
  std::fclose(f);
  if (n != map_store_detail::kRecordSize) return false;
  if (!map_store_detail::decode_tile_record(rec, &h->tx, &h->ty, &h->rev)) return false;
  cells->assign(reinterpret_cast<const std::int8_t*>(rec + 16), reinterpret_cast<const std::int8_t*>(rec + 16) + TileGrid::kTileCells);
  return true;
}

namespace map_files_detail {

inline void put32(std::vector<unsigned char>* v, std::uint32_t x) {
  for (int s = 24; s >= 0; s -= 8) v->push_back(static_cast<unsigned char>((x >> s) & 0xffu));
}

inline void chunk(std::FILE* f, const char* type, const std::vector<unsigned char>& data) {
  std::vector<unsigned char> b;
  put32(&b, static_cast<std::uint32_t>(data.size()));
  b.insert(b.end(), type, type + 4);
  b.insert(b.end(), data.begin(), data.end());
  put32(&b, crc32(b.data() + 4, b.size() - 4));
  std::fwrite(b.data(), 1, b.size(), f);
}

}  // namespace map_files_detail

// Writes an 8-bit grey (channels 1) or RGB (3) image, rows top to bottom. False when the file could not be written.
inline bool write_png(const std::string& path, int w, int h, int channels, const unsigned char* pix) {
  using namespace map_files_detail;
  if (w <= 0 || h <= 0 || (channels != 1 && channels != 3)) return false;
  std::FILE* f = std::fopen(path.c_str(), "wb");
  if (f == nullptr) return false;
  static const unsigned char sig[8] = {0x89, 'P', 'N', 'G', '\r', '\n', 0x1a, '\n'};
  std::fwrite(sig, 1, 8, f);
  std::vector<unsigned char> ihdr;
  put32(&ihdr, static_cast<std::uint32_t>(w));
  put32(&ihdr, static_cast<std::uint32_t>(h));
  ihdr.push_back(8);
  ihdr.push_back(channels == 1 ? 0 : 2);
  ihdr.push_back(0);
  ihdr.push_back(0);
  ihdr.push_back(0);
  chunk(f, "IHDR", ihdr);
  // The scanlines, each with filter type 0, in a zlib stream of stored blocks.
  std::vector<unsigned char> raw;
  raw.reserve(static_cast<std::size_t>(h) * (static_cast<std::size_t>(w) * static_cast<std::size_t>(channels) + 1));
  for (int y = 0; y < h; ++y) {
    raw.push_back(0);
    const unsigned char* row = pix + static_cast<std::size_t>(y) * static_cast<std::size_t>(w) * static_cast<std::size_t>(channels);
    raw.insert(raw.end(), row, row + static_cast<std::size_t>(w) * static_cast<std::size_t>(channels));
  }
  std::vector<unsigned char> z;
  z.push_back(0x78);
  z.push_back(0x01);
  for (std::size_t off = 0; off < raw.size() || off == 0;) {
    const std::size_t n = std::min<std::size_t>(65535, raw.size() - off);
    const bool last = off + n >= raw.size();
    z.push_back(last ? 1 : 0);
    z.push_back(static_cast<unsigned char>(n & 0xffu));
    z.push_back(static_cast<unsigned char>(n >> 8));
    z.push_back(static_cast<unsigned char>(~n & 0xffu));
    z.push_back(static_cast<unsigned char>((~n >> 8) & 0xffu));
    z.insert(z.end(), raw.begin() + static_cast<long>(off), raw.begin() + static_cast<long>(off + n));
    off += n;
    if (last) break;
  }
  std::uint32_t a = 1, b = 0;
  for (unsigned char c : raw) {
    a = (a + c) % 65521u;
    b = (b + a) % 65521u;
  }
  put32(&z, (b << 16) | a);
  chunk(f, "IDAT", z);
  chunk(f, "IEND", std::vector<unsigned char>());
  return std::fclose(f) == 0;
}

struct PathPoint {
  double x = 0, y = 0;  // metres, the map frame
};

// A cell's grey: unknown 128, free lighter (to 228 at -50), occupied darker (to 0 at +100).
inline unsigned char map_grey(int v) {
  if (v == 0) return 128;
  if (v < 0) return static_cast<unsigned char>(std::min(255, 128 + std::min(-v, 50) * 2));
  return static_cast<unsigned char>(std::max(0, 128 - std::min(v, 100) * 128 / 100));
}

// DIR/map.png and DIR/path.png, one pixel per cell. The picture covers the cells that are not zero and the
// path's, with a margin of two cells. Returns false (and writes nothing more) on an I/O error.
inline bool write_map_images(const TileGrid& g, const std::vector<PathPoint>& path, const std::string& dir, const TileGrid* extent_of = nullptr) {
  if (!make_dirs(dir)) return false;
  const float cm = g.cell_m();
  bool any = false;
  int x0 = 0, x1 = 0, y0 = 0, y1 = 0;
  auto grow = [&](int cx, int cy) {
    if (!any) {
      x0 = x1 = cx;
      y0 = y1 = cy;
      any = true;
      return;
    }
    x0 = std::min(x0, cx);
    x1 = std::max(x1, cx);
    y0 = std::min(y0, cy);
    y1 = std::max(y1, cy);
  };
  g.for_each_tile([&](int tx, int ty, const std::int8_t* cells) {
    for (int j = 0; j < TileGrid::kTileSide; ++j)
      for (int i = 0; i < TileGrid::kTileSide; ++i)
        if (cells[j * TileGrid::kTileSide + i] != 0) grow(tx * TileGrid::kTileSide + i, ty * TileGrid::kTileSide + j);
  });
  // extent_of: another grid whose cells the picture must also cover (the layers of one map are drawn on one extent, to be set side by side)
  if (extent_of != nullptr)
    extent_of->for_each_tile([&](int tx, int ty, const std::int8_t* cells) {
      for (int j = 0; j < TileGrid::kTileSide; ++j)
        for (int i = 0; i < TileGrid::kTileSide; ++i)
          if (cells[j * TileGrid::kTileSide + i] != 0) grow(tx * TileGrid::kTileSide + i, ty * TileGrid::kTileSide + j);
    });
  for (const PathPoint& p : path) grow(TileGrid::cell_of(static_cast<float>(p.x), cm), TileGrid::cell_of(static_cast<float>(p.y), cm));
  if (!any) return false;
  x0 -= 2;
  y0 -= 2;
  x1 += 2;
  y1 += 2;
  const int w = x1 - x0 + 1, h = y1 - y0 + 1;
  std::vector<unsigned char> grey(static_cast<std::size_t>(w) * static_cast<std::size_t>(h), 128);
  g.for_each_tile([&](int tx, int ty, const std::int8_t* cells) {
    for (int j = 0; j < TileGrid::kTileSide; ++j)
      for (int i = 0; i < TileGrid::kTileSide; ++i) {
        const int cx = tx * TileGrid::kTileSide + i, cy = ty * TileGrid::kTileSide + j;
        if (cx < x0 || cx > x1 || cy < y0 || cy > y1) continue;
        grey[static_cast<std::size_t>(y1 - cy) * static_cast<std::size_t>(w) + static_cast<std::size_t>(cx - x0)] =
            map_grey(cells[j * TileGrid::kTileSide + i]);
      }
  });
  if (!write_png(dir + "/map.png", w, h, 1, grey.data())) return false;
  if (std::FILE* t = std::fopen((dir + "/image.txt").c_str(), "w")) {  // where the pictures are: the cells of their corners
    std::fprintf(t, "cell_m %.4f\nx0 %d\ny1 %d\nwidth %d\nheight %d\n", static_cast<double>(cm), x0, y1, w, h);
    std::fclose(t);
  }

  std::vector<unsigned char> rgb(grey.size() * 3);
  for (std::size_t i = 0; i < grey.size(); ++i) rgb[3 * i] = rgb[3 * i + 1] = rgb[3 * i + 2] = grey[i];
  auto put = [&](int cx, int cy, unsigned char r, unsigned char gg, unsigned char b) {
    if (cx < x0 || cx > x1 || cy < y0 || cy > y1) return;
    const std::size_t o = (static_cast<std::size_t>(y1 - cy) * static_cast<std::size_t>(w) + static_cast<std::size_t>(cx - x0)) * 3;
    rgb[o] = r;
    rgb[o + 1] = gg;
    rgb[o + 2] = b;
  };
  for (std::size_t k = 1; k < path.size(); ++k) {  // each segment in steps of a third of a cell
    const double dx = path[k].x - path[k - 1].x, dy = path[k].y - path[k - 1].y;
    const int n = std::max(1, static_cast<int>(std::ceil(std::hypot(dx, dy) / (static_cast<double>(cm) / 3.0))));
    for (int s = 0; s <= n; ++s) {
      const double f = static_cast<double>(s) / n;
      put(TileGrid::cell_of(static_cast<float>(path[k - 1].x + dx * f), cm), TileGrid::cell_of(static_cast<float>(path[k - 1].y + dy * f), cm), 230, 20, 20);
    }
  }
  if (!path.empty()) {
    put(TileGrid::cell_of(static_cast<float>(path.front().x), cm), TileGrid::cell_of(static_cast<float>(path.front().y), cm), 0, 200, 0);
    put(TileGrid::cell_of(static_cast<float>(path.back().x), cm), TileGrid::cell_of(static_cast<float>(path.back().y), cm), 0, 60, 255);
  }
  return write_png(dir + "/path.png", w, h, 3, rgb.data());
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_MAP_FILES_HPP
