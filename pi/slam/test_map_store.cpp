// Host test of the map store (pi/slam/map_store.hpp): the CRC's check value, a round trip whose bytes
// are checked against the format, damage (a flipped byte inside a tile, truncations, wrong magic,
// version, tile side, cell size and tile count, a duplicate record), and the save's safety (the .bak
// of the previous map, a save into a missing directory, load_newest falling back to the .bak).
#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

#include <fcntl.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

#include "map_files.hpp"
#include "map_store.hpp"

namespace {

int failures = 0;

void check(bool ok, const char* what, long long got = 0, long long want = 0) {
  if (!ok) {
    fprintf(stderr, "FAIL: %s (got %lld, want %lld)\n", what, got, want);
    ++failures;
  }
}

void check_eq(long long got, long long want, const char* what) { check(got == want, what, got, want); }

// A fresh directory under $TMPDIR or /tmp, removed by remove_dir() at the end of each test.
std::string temp_dir() {
  const char* base = std::getenv("TMPDIR");
  if (base == nullptr || *base == '\0') base = "/tmp";
  const std::string tmpl = std::string(base) + "/rover-map-XXXXXX";
  std::vector<char> buf(tmpl.begin(), tmpl.end());
  buf.push_back('\0');
  if (mkdtemp(buf.data()) == nullptr) {
    fprintf(stderr, "mkdtemp failed\n");
    std::exit(1);
  }
  return std::string(buf.data());
}

void remove_dir(const std::string& dir) {
  const char* const names[6] = {"map.bin",    "map.bin.tmp", "map.bin.bak",
                                "map2.bin",   "map2.bin.tmp", "map2.bin.bak"};
  for (const char* n : names) ::unlink((dir + "/" + n).c_str());
  ::rmdir(dir.c_str());
}

// Reads a whole file; empty when it cannot be opened.
std::vector<unsigned char> read_file(const std::string& path) {
  std::vector<unsigned char> out;
  const int fd = ::open(path.c_str(), O_RDONLY);
  if (fd < 0) return out;
  unsigned char buf[4096];
  ssize_t n;
  while ((n = ::read(fd, buf, sizeof(buf))) > 0) out.insert(out.end(), buf, buf + n);
  ::close(fd);
  return out;
}

// Writes data over a file, creating it.
bool write_file(const std::string& path, const std::vector<unsigned char>& data) {
  const int fd = ::open(path.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0666);
  if (fd < 0) return false;
  bool ok = true;
  std::size_t off = 0;
  while (off < data.size()) {
    const ssize_t w = ::write(fd, data.data() + off, data.size() - off);
    if (w <= 0) {
      ok = false;
      break;
    }
    off += static_cast<std::size_t>(w);
  }
  ::close(fd);
  return ok;
}

// The footer's CRC recomputed over the file's header as it now stands, for a case that edits the
// header and must be refused for that edit alone.
void fix_footer(std::vector<unsigned char>& f) {
  rover::slam::map_store_detail::put_u32(
      f.data() + f.size() - 4, rover::slam::crc32(f.data(), 32));
}

// A deterministic pseudo-random stream, so a failure is reproducible.
struct Rng {
  std::uint32_t state;
  explicit Rng(std::uint32_t seed) : state(seed) {}
  std::uint32_t next() {
    state = state * 1664525u + 1013904223u;
    return state;
  }
};

// The sample grid's tiles, in the order the store writes them: ascending (ty, tx). Record k of a
// saved sample grid is kSortedTiles[k].
const std::pair<int, int> kSortedTiles[5] = {
    {100, -70}, {-2, -3}, {3, -2}, {0, 0}, {-5, 4},
};

// The same tiles in the order the test fills them; the store sorts them, so the fill order cannot
// reach the file.
const std::pair<int, int> kFillTiles[5] = {
    {0, 0}, {3, -2}, {-5, 4}, {100, -70}, {-2, -3},
};

// The sample map: the sample tiles, every cell of every tile a pseudo-random value. The revision is
// never bumped, so a save of the loaded grid is byte-identical to the first (the store saves the
// grid's revision as it is, and a loaded grid's is 0 too).
void fill_sample(rover::TileGrid& g) {
  Rng rng(20261206u);
  for (const auto& t : kFillTiles) {
    const int tx = t.first, ty = t.second;
    for (int cy = 0; cy < 64; ++cy)
      for (int cx = 0; cx < 64; ++cx)
        g.add(tx * 64 + cx, ty * 64 + cy, static_cast<int>(rng.next() % 255u) - 127);
  }
}

// The coordinates of every tile a grid holds, sorted ascending (ty, tx).
std::vector<std::pair<int, int>> tile_coords(const rover::TileGrid& g) {
  std::vector<std::pair<int, int>> out;
  g.for_each_tile([&](int tx, int ty, const std::int8_t*) { out.push_back({tx, ty}); });
  std::sort(out.begin(), out.end(), [](const std::pair<int, int>& x, const std::pair<int, int>& y) {
    if (x.second != y.second) return x.second < y.second;
    return x.first < y.first;
  });
  return out;
}

// True when the two grids hold the same tiles with the same cells: the same coordinates, and every
// cell of every tile compared.
bool same_grid(const rover::TileGrid& a, const rover::TileGrid& b) {
  if (a.tiles() != b.tiles()) return false;
  if (tile_coords(a) != tile_coords(b)) return false;
  bool ok = true;
  a.for_each_tile([&](int tx, int ty, const std::int8_t* cells) {
    for (int cy = 0; cy < 64 && ok; ++cy)
      for (int cx = 0; cx < 64; ++cx)
        if (cells[cy * 64 + cx] != b.get(tx * 64 + cx, ty * 64 + cy)) ok = false;
  });
  return ok;
}

// The coordinates sorted the way tile_coords() sorts them.
std::vector<std::pair<int, int>> tile_coords_of(const std::vector<std::pair<int, int>>& in) {
  std::vector<std::pair<int, int>> out = in;
  std::sort(out.begin(), out.end(), [](const std::pair<int, int>& x, const std::pair<int, int>& y) {
    if (x.second != y.second) return x.second < y.second;
    return x.first < y.first;
  });
  return out;
}

// True when g holds exactly the tiles at the given coordinates, each with the cells a holds there.
bool holds_tiles_of(const rover::TileGrid& a, const rover::TileGrid& g,
                    const std::vector<std::pair<int, int>>& want) {
  if (tile_coords(g) != tile_coords_of(want)) return false;
  bool ok = true;
  for (const auto& t : want) {
    const int tx = t.first, ty = t.second;
    for (int cy = 0; cy < 64 && ok; ++cy)
      for (int cx = 0; cx < 64; ++cx)
        if (g.get(tx * 64 + cx, ty * 64 + cy) != a.get(tx * 64 + cx, ty * 64 + cy)) ok = false;
  }
  return ok;
}

// The CRC-32's check value, and the empty input.
void crc_test() {
  check_eq(static_cast<long long>(rover::slam::crc32("123456789", 9)),
           0xCBF43926LL, "crc: the check value of 123456789");
  check_eq(static_cast<long long>(rover::slam::crc32("", 0)), 0LL, "crc: empty");
}

// One on-disk tile format: each file FileMapSink (the replay viewer's output) writes is, byte for byte, the
// record the saved map holds for that tile, read_tile_file reads it, and a damaged one is refused; save_tiles
// from a list makes the file save() makes from the grid.
void one_format_test() {
  rover::TileGrid a(0.05f, 64);
  fill_sample(a);
  const std::string dir = temp_dir();
  const std::string path = dir + "/map.bin";
  rover::slam::MapStore store;
  check(store.save(a, path.c_str()), "one format: save");
  const std::vector<unsigned char> f = read_file(path);

  rover::slam::FileMapSink sink(dir + "/feed", a.cell_m());
  check(sink.ok(), "one format: the sink's directory");
  std::vector<std::string> names;
  std::vector<rover::slam::MapStore::TileRef> refs;
  a.for_each_tile([&](int tx, int ty, const std::int8_t* cells) {
    sink.on_tile(tx, ty, a.tile_revision(tx, ty), cells);
    char name[64];
    std::snprintf(name, sizeof name, "/feed/tiles/t_%d_%d.bin", tx, ty);
    names.push_back(dir + name);
    refs.push_back(rover::slam::MapStore::TileRef{tx, ty, a.tile_revision(tx, ty), cells});
  });
  int matched = 0;
  for (const std::string& n : names) {
    const std::vector<unsigned char> t = read_file(n);
    check_eq(static_cast<long long>(t.size()), 4116, "one format: a tile file is one record");
    // the same record is in the saved file
    bool found = false;
    for (std::size_t o = 32; o + 4116 + 12 <= f.size() && !found; o += 4116)
      found = t.size() == 4116 && std::memcmp(t.data(), f.data() + o, 4116) == 0;
    check(found, "one format: the tile file is a record of the saved map");
    matched += found ? 1 : 0;
    rover::slam::TileFileHeader h;
    std::vector<std::int8_t> cells;
    check(rover::slam::read_tile_file(n, &h, &cells) && cells.size() == rover::TileGrid::kTileCells, "one format: read_tile_file");
    if (t.size() == 4116) {  // a flipped cell is refused
      std::vector<unsigned char> bad = t;
      bad[100] ^= 0x10;
      check(write_file(n, bad) && !rover::slam::read_tile_file(n, &h, &cells), "one format: a damaged tile file is refused");
    }
  }
  check_eq(matched, static_cast<long long>(a.tiles()), "one format: every tile matched");
  // the list save is the grid save
  const std::string path2 = dir + "/map2.bin";
  std::reverse(refs.begin(), refs.end());  // any order in, ascending order out
  check(store.save_tiles(refs.data(), refs.size(), a.cell_m(), a.revision(), path2.c_str()), "one format: save_tiles");
  check(read_file(path2) == f, "one format: save_tiles writes the bytes save() writes");
  for (const std::string& n : names) ::unlink(n.c_str());
  ::unlink((dir + "/feed/tiles").c_str());
  ::rmdir((dir + "/feed/tiles").c_str());
  ::rmdir((dir + "/feed").c_str());
  remove_dir(dir);
}

// A grid with tiles at positive, negative and far-apart coordinates saves and loads to an identical
// grid, and saving the loaded grid gives a byte-identical file; the file's bytes are checked against
// the format.
void round_trip_test() {
  rover::TileGrid a(0.05f, 64);
  fill_sample(a);
  check_eq(static_cast<long long>(a.tiles()), 5, "round trip: the sample grid has its five tiles");

  std::string dir = temp_dir();
  const std::string path = dir + "/map.bin";
  rover::slam::MapStore store;
  check(store.save(a, path.c_str()), "round trip: save");
  const std::vector<unsigned char> f = read_file(path);
  check_eq(static_cast<long long>(f.size()), 32 + 5 * 4116 + 12, "round trip: the file's size");

  // The header, against the format.
  check(f.size() >= 32 && std::memcmp(f.data(), "RVMAP\0\0\1", 8) == 0, "round trip: the magic");
  check(f.size() >= 32 && rover::slam::map_store_detail::get_u32(f.data() + 8) == 1u,
        "round trip: the version");
  check(f.size() >= 32 &&
            std::fabs(rover::slam::map_store_detail::get_f32(f.data() + 12) - 0.05f) < 1e-6f,
        "round trip: the cell size");
  check(f.size() >= 32 && rover::slam::map_store_detail::get_u32(f.data() + 16) == 64u,
        "round trip: the tile side");
  check(f.size() >= 32 && rover::slam::map_store_detail::get_u32(f.data() + 20) == 5u,
        "round trip: the tile count");
  check(f.size() >= 32 &&
            rover::slam::map_store_detail::get_u64(f.data() + 24) == a.revision(),
        "round trip: the saved revision");

  // The records: in ascending (ty, tx) order, each with its CRC over its 4112 bytes; the footer.
  bool order_ok = f.size() >= 32;
  bool crcs_ok = true;
  if (order_ok) {
    for (int k = 0; k < 5; ++k) {
      const unsigned char* rec = f.data() + 32 + static_cast<std::size_t>(k) * 4116;
      const int tx = rover::slam::map_store_detail::get_i32(rec);
      const int ty = rover::slam::map_store_detail::get_i32(rec + 4);
      if (tx != kSortedTiles[k].first || ty != kSortedTiles[k].second) order_ok = false;
      if (rover::slam::crc32(rec, 4112) !=
          rover::slam::map_store_detail::get_u32(rec + 4112)) crcs_ok = false;
    }
  }
  check(order_ok, "round trip: the records are in ascending (ty, tx) order");
  check(crcs_ok, "round trip: every record's CRC is over its 4112 bytes");
  check(f.size() >= 12 && std::memcmp(f.data() + f.size() - 12, "RVEND\0\0\0", 8) == 0,
        "round trip: the footer's magic");

  // The load: the same grid, tile for tile and cell for cell.
  rover::TileGrid b(0.05f, 64);
  check(store.load(&b, path.c_str()), "round trip: load");
  check(same_grid(a, b), "round trip: every cell of every tile");
  check_eq(static_cast<long long>(store.tiles_skipped()), 0, "round trip: nothing skipped");
  check(store.loaded_from() == path, "round trip: loaded_from names the file");

  // A non-empty grid is refused, and left as it is.
  rover::slam::MapStore again;
  check(!again.load(&b, path.c_str()), "round trip: a non-empty grid is refused");
  check(!again.error().empty(), "round trip: the refusal has a message");
  check(same_grid(a, b), "round trip: the refused grid is untouched");

  // Saving the loaded grid gives a byte-identical file.
  const std::string path2 = dir + "/map2.bin";
  rover::slam::MapStore store2;
  check(store2.save(b, path2.c_str()), "round trip: save the loaded grid");
  const std::vector<unsigned char> f2 = read_file(path2);
  check(f == f2, "round trip: saving the loaded grid is byte-identical");

  remove_dir(dir);
}

// Damage: a flipped byte inside a tile's cells skips that tile and leaves the rest; truncations, a
// wrong magic, version, tile side, cell size, an absurd tile count and a duplicate record are refused
// or counted as the format says.
void damage_test() {
  rover::TileGrid a(0.05f, 64);
  fill_sample(a);
  std::string dir = temp_dir();
  const std::string path = dir + "/map.bin";
  rover::slam::MapStore store;
  check(store.save(a, path.c_str()), "damage: the map saves");
  const std::vector<unsigned char> base = read_file(path);
  check_eq(static_cast<long long>(base.size()), 32 + 5 * 4116 + 12, "damage: the file's size");

  // A byte flipped inside the first tile record's cells: that tile is skipped and counted, the other
  // four load, and they are the ones that were not damaged. Record 0 is tile (100, -70).
  {
    std::vector<unsigned char> bad = base;
    bad[32 + 16 + 100] ^= 0xFF;  // inside record 0's cells
    check(write_file(path, bad), "damage: write the flipped file");
    rover::TileGrid g(0.05f, 64);
    rover::slam::MapStore s;
    check(s.load(&g, path.c_str()), "damage: the flipped byte loads the rest");
    check_eq(static_cast<long long>(s.tiles_skipped()), 1, "damage: the flipped tile is counted");
    check_eq(static_cast<long long>(g.tiles()), 4, "damage: the other four tiles are there");
    std::vector<std::pair<int, int>> want;
    for (int k = 1; k < 5; ++k) want.push_back(kSortedTiles[k]);
    check(holds_tiles_of(a, g, want), "damage: the other tiles are intact");
  }

  // Truncations: inside the header, header only, mid-record, missing footer - each refused whole,
  // the grid stays empty.
  const std::uint64_t cuts[] = {31, 32, 32 + 100, base.size() - 12};
  for (const std::uint64_t cut : cuts) {
    std::vector<unsigned char> short_file(base.begin(),
                                          base.begin() + static_cast<std::ptrdiff_t>(cut));
    check(write_file(path, short_file), "damage: write the truncated file");
    rover::TileGrid g(0.05f, 64);
    rover::slam::MapStore s;
    check(!s.load(&g, path.c_str()), "damage: a truncated file is refused");
    check(!s.error().empty(), "damage: the refusal has a message");
    check_eq(static_cast<long long>(g.tiles()), 0, "damage: the grid stays empty");
  }

  // A wrong magic, version, tile side and cell size: each refused whole, the grid stays empty. The
  // footer's CRC is recomputed over the edited header, so the edit is the only thing wrong.
  struct Edit {
    const char* what;
    void (*apply)(std::vector<unsigned char>&);
  };
  const Edit edits[] = {
      {"magic",
       [](std::vector<unsigned char>& f) { f[0] ^= 0xFF; }},
      {"version",
       [](std::vector<unsigned char>& f) {
         rover::slam::map_store_detail::put_u32(f.data() + 8, 2u);
       }},
      {"tile side",
       [](std::vector<unsigned char>& f) {
         rover::slam::map_store_detail::put_u32(f.data() + 16, 32u);
       }},
      {"cell size",
       [](std::vector<unsigned char>& f) {
         rover::slam::map_store_detail::put_f32(f.data() + 12, 0.1f);
       }},
  };
  for (const Edit& e : edits) {
    std::vector<unsigned char> bad = base;
    e.apply(bad);
    fix_footer(bad);
    check(write_file(path, bad), "damage: write the edited file");
    rover::TileGrid g(0.05f, 64);
    rover::slam::MapStore s;
    const std::string refused = std::string("damage: the wrong ") + e.what + " is refused";
    check(!s.load(&g, path.c_str()), refused.c_str());
    check(!s.error().empty(), "damage: the refusal has a message");
    check_eq(static_cast<long long>(g.tiles()), 0, "damage: the grid stays empty");
  }

  // An absurd tile count: more tiles than the file's size can hold, refused before any tile is read.
  {
    std::vector<unsigned char> bad = base;
    rover::slam::map_store_detail::put_u32(bad.data() + 20, 0xFFFFFFFFu);
    check(write_file(path, bad), "damage: write the absurd count");
    rover::TileGrid g(0.05f, 64);
    rover::slam::MapStore s;
    check(!s.load(&g, path.c_str()), "damage: the absurd count is refused");
    check(!s.error().empty(), "damage: the refusal has a message");
    check_eq(static_cast<long long>(g.tiles()), 0, "damage: the grid stays empty");
  }

  // A duplicate record: the later one is skipped and counted, the rest load, and the map is whole.
  {
    std::vector<unsigned char> dup = base;
    dup.insert(dup.begin() + 32 + 4116, base.begin() + 32, base.begin() + 32 + 4116);
    rover::slam::map_store_detail::put_u32(dup.data() + 20, 6u);
    fix_footer(dup);
    check(write_file(path, dup), "damage: write the duplicate file");
    rover::TileGrid g(0.05f, 64);
    rover::slam::MapStore s;
    check(s.load(&g, path.c_str()), "damage: the duplicate file loads");
    check_eq(static_cast<long long>(s.tiles_skipped()), 1, "damage: the duplicate is counted");
    check(same_grid(a, g), "damage: the map is whole");
  }

  remove_dir(dir);
}

// The save's safety: the .bak of the previous map, a save into a missing directory, and load_newest
// falling back to the .bak when the main file is damaged in its header.
void safety_test() {
  rover::TileGrid a(0.05f, 64);
  fill_sample(a);
  rover::TileGrid b(0.05f, 64);
  fill_sample(b);
  b.add(0, 0, 10);  // a changed cell, so the second map differs from the first

  std::string dir = temp_dir();
  const std::string path = dir + "/map.bin";
  rover::slam::MapStore store;
  check(store.save(a, path.c_str()), "safety: the first save");
  check(store.save(b, path.c_str()), "safety: the save over it");

  // The previous map is in the .bak and loads; the path holds the new one; no .tmp is left.
  rover::TileGrid g1(0.05f, 64), g2(0.05f, 64);
  rover::slam::MapStore s1, s2;
  check(s1.load(&g1, (path + ".bak").c_str()), "safety: the .bak loads");
  check(s2.load(&g2, path.c_str()), "safety: the path loads");
  check(same_grid(a, g1), "safety: the .bak is the previous map");
  check(same_grid(b, g2), "safety: the path is the new map");
  struct stat st;
  check(::stat((path + ".tmp").c_str(), &st) != 0, "safety: no .tmp is left");

  // load_newest reads the main file when it is whole.
  rover::TileGrid g0(0.05f, 64);
  rover::slam::MapStore s0;
  check(s0.load_newest(&g0, path.c_str()), "safety: load_newest reads the main file");
  check(s0.loaded_from() == path, "safety: it says which file it used");
  check(same_grid(b, g0), "safety: the main file is the new map");

  // A save into a directory that does not exist fails, and leaves no .tmp or .bak.
  rover::slam::MapStore s3;
  check(!s3.save(a, (dir + "/nope/map.bin").c_str()),
        "safety: a save into a missing directory fails");
  check(!s3.error().empty(), "safety: the failure has a message");
  check(::stat((dir + "/nope/map.bin.tmp").c_str(), &st) != 0, "safety: no .tmp is left behind");
  check(::stat((dir + "/nope/map.bin.bak").c_str(), &st) != 0, "safety: no .bak is left behind");

  // load_newest falls back to the .bak when the main file is damaged in its header.
  std::vector<unsigned char> dmg = read_file(path);
  dmg[0] ^= 0xFF;  // the magic
  check(write_file(path, dmg), "safety: damage the main file");
  rover::TileGrid g3(0.05f, 64);
  rover::slam::MapStore s4;
  check(s4.load_newest(&g3, path.c_str()), "safety: load_newest falls back to the .bak");
  check(s4.loaded_from() == path + ".bak", "safety: it says which file it used");
  check(same_grid(a, g3), "safety: the fallback is the previous map");

  remove_dir(dir);
}

// A grid whose max_tiles is smaller than the file's tile count loads what fits and reports the rest
// as skipped.
void small_grid_test() {
  rover::TileGrid a(0.05f, 64);
  fill_sample(a);
  std::string dir = temp_dir();
  const std::string path = dir + "/map.bin";
  rover::slam::MapStore store;
  check(store.save(a, path.c_str()), "small grid: save");
  rover::TileGrid g(0.05f, 3);  // max_tiles smaller than the file's tile count
  rover::slam::MapStore s;
  check(s.load(&g, path.c_str()), "small grid: the load succeeds");
  check_eq(static_cast<long long>(g.tiles()), 3, "small grid: what fits is loaded");
  check_eq(static_cast<long long>(s.tiles_skipped()), 2,
           "small grid: the rest is skipped and counted");
  remove_dir(dir);
}

}  // namespace

int main() {
  crc_test();
  one_format_test();
  round_trip_test();
  damage_test();
  safety_test();
  small_grid_test();
  if (failures) {
    fprintf(stderr, "pi/slam/map_store: %d failed\n", failures);
    return 1;
  }
  printf("pi/slam/map_store: ok\n");
  return 0;
}