// Acceptance check of the map store (pi/slam/map_store.hpp), written from what a map on an SD card has
// to survive, and independent of the unit's own test: it uses only the store's public interface and the
// grid's, parses and builds the file with its own CRC and its own reading of the format, and crafts the
// damage itself. Each property below is one named PASS or FAIL line.
//
//   round trip        random maps, every tile, every tile revision, the grid's revision and cell size,
//                     back byte for byte; the saved file against the format, field by field
//   crash             a stale temporary file of every length; the new file cut at every length; the
//                     rename missing; the write failing at a byte limit (RLIMIT_FSIZE, as a full disk
//                     does): a load gives the whole old map or the whole new one, never a mix
//   bit flips         a flipped bit in every byte of a saved file is detected and the backup is used
//   refusals          other version, cell size, tile side, magic, NaN cell size, impossible tile count,
//                     each with a reason that names the cause
//   fuzz              random and mutated files (some with their CRCs repaired, to get past the checks)
//                     under the sanitizers: no out-of-bounds read, the grid left in a consistent state
//   durability        the order of fsync, link and rename (the calls are intercepted here)
//   resources         load allocates the same few bytes for 4 tiles and for 150
// ROVER_MAP_STORE_EXHAUSTIVE=1 sweeps every byte limit of a failing write (minutes on a slow disk).
#include <dirent.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <signal.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <time.h>
#include <unistd.h>

#include <climits>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <memory>
#include <new>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "map_store.hpp"

using rover::TileGrid;
using rover::slam::MapStore;

// ---- allocation counting: every operator new while g_count is set ----
#pragma GCC diagnostic ignored "-Wmismatched-new-delete"  // new and delete here are malloc and free
namespace {
bool g_count = false;
std::size_t g_alloc_bytes = 0, g_alloc_calls = 0;
}  // namespace

void* operator new(std::size_t n) {
  if (g_count) {
    g_alloc_bytes += n;
    ++g_alloc_calls;
  }
  void* p = std::malloc(n == 0 ? 1 : n);
  if (p == nullptr) std::abort();
  return p;
}
void* operator new[](std::size_t n) { return operator new(n); }
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }

// ---- the calls whose order makes a save durable, logged while g_log is set ----
namespace {
bool g_log = false;
char g_ev[256][400];
int g_nev = 0;

void log_event(const char* fmt, const char* a, const char* b) {
  if (g_nev < 256) std::snprintf(g_ev[g_nev++], sizeof g_ev[0], fmt, a, b);
}
}  // namespace

extern "C" {
int fsync(int fd) noexcept {
  static auto real = reinterpret_cast<int (*)(int)>(dlsym(RTLD_NEXT, "fsync"));
  if (g_log) {
    char link[64], target[300];
    std::snprintf(link, sizeof link, "/proc/self/fd/%d", fd);
    const ssize_t n = ::readlink(link, target, sizeof target - 1);
    target[n < 0 ? 0 : n] = '\0';
    log_event("fsync %s%s", target, "");
  }
  return real(fd);
}
int rename(const char* a, const char* b) noexcept {
  static auto real = reinterpret_cast<int (*)(const char*, const char*)>(dlsym(RTLD_NEXT, "rename"));
  if (g_log) log_event("rename %s %s", a, b);
  return real(a, b);
}
int link(const char* a, const char* b) noexcept {
  static auto real = reinterpret_cast<int (*)(const char*, const char*)>(dlsym(RTLD_NEXT, "link"));
  if (g_log) log_event("link %s %s", a, b);
  return real(a, b);
}
int unlink(const char* a) noexcept {
  static auto real = reinterpret_cast<int (*)(const char*)>(dlsym(RTLD_NEXT, "unlink"));
  if (g_log) log_event("unlink %s%s", a, "");
  return real(a);
}
}

namespace {

#ifndef MAPACC_IGNORE_REVISIONS
#define MAPACC_IGNORE_REVISIONS 0
#endif

typedef std::vector<unsigned char> Bytes;

// ---- scoring ----
int g_checks = 0, g_checks_failed = 0, g_props_ok = 0, g_props_bad = 0, g_prop_fail = 0;
const char* g_prop = "";

void check(bool ok, const std::string& what) {
  ++g_checks;
  if (ok) return;
  ++g_checks_failed;
  if (g_prop_fail++ < 3) std::fprintf(stderr, "  FAIL [%s] %s\n", g_prop, what.c_str());
}
void begin(const char* name) {
  g_prop = name;
  g_prop_fail = 0;
}
void end() {
  if (g_prop_fail == 0) {
    ++g_props_ok;
    std::printf("PASS %s\n", g_prop);
  } else {
    ++g_props_bad;
    std::printf("FAIL %s (%d checks failed)\n", g_prop, g_prop_fail);
  }
}

// ---- files ----
std::string make_dir() {
  const char* base = std::getenv("TMPDIR");
  std::string t = std::string(base != nullptr && *base != '\0' ? base : "/tmp") + "/rover-mapacc-XXXXXX";
  std::vector<char> b(t.begin(), t.end());
  b.push_back('\0');
  if (mkdtemp(b.data()) == nullptr) {
    std::perror("mkdtemp");
    std::exit(1);
  }
  return std::string(b.data());
}

// Removes the files in dir (one level) and the directory. Used on the directories this test made.
void clean_dir(const std::string& dir) {
  ::chmod(dir.c_str(), 0755);
  if (DIR* d = ::opendir(dir.c_str())) {
    while (const dirent* e = ::readdir(d)) {
      const std::string n = e->d_name;
      if (n == "." || n == "..") continue;
      const std::string p = dir + "/" + n;
      if (::unlink(p.c_str()) != 0) ::rmdir(p.c_str());
    }
    ::closedir(d);
  }
  ::rmdir(dir.c_str());
}

bool exists(const std::string& p) {
  struct stat st;
  return ::lstat(p.c_str(), &st) == 0;
}

Bytes read_file(const std::string& p) {
  Bytes out;
  if (std::FILE* f = std::fopen(p.c_str(), "rb")) {
    unsigned char buf[8192];
    std::size_t n;
    while ((n = std::fread(buf, 1, sizeof buf, f)) > 0) out.insert(out.end(), buf, buf + n);
    std::fclose(f);
  }
  return out;
}

void write_file(const std::string& p, const unsigned char* d, std::size_t n) {
  if (std::FILE* f = std::fopen(p.c_str(), "wb")) {
    if (n > 0) std::fwrite(d, 1, n, f);
    std::fclose(f);
  }
}
void write_file(const std::string& p, const Bytes& b) { write_file(p, b.data(), b.size()); }

void remove_if_there(const std::string& p) { ::unlink(p.c_str()); }

// ---- the format, read independently of the unit ----
const std::size_t kHeader = 32, kRecord = 4116, kFooter = 12;

std::uint32_t crc(const unsigned char* d, std::size_t n) {
  std::uint32_t c = 0xFFFFFFFFu;
  for (std::size_t i = 0; i < n; ++i) {
    c ^= d[i];
    for (int k = 0; k < 8; ++k) c = (c & 1u) ? (c >> 1) ^ 0xEDB88320u : c >> 1;
  }
  return ~c;
}
std::uint32_t u32(const Bytes& b, std::size_t o) {
  return static_cast<std::uint32_t>(b[o]) | static_cast<std::uint32_t>(b[o + 1]) << 8 |
         static_cast<std::uint32_t>(b[o + 2]) << 16 | static_cast<std::uint32_t>(b[o + 3]) << 24;
}
std::uint64_t u64(const Bytes& b, std::size_t o) {
  return static_cast<std::uint64_t>(u32(b, o)) | static_cast<std::uint64_t>(u32(b, o + 4)) << 32;
}
void set32(Bytes& b, std::size_t o, std::uint32_t v) {
  for (int k = 0; k < 4; ++k) b[o + static_cast<std::size_t>(k)] = static_cast<unsigned char>(v >> (8 * k));
}
void set64(Bytes& b, std::size_t o, std::uint64_t v) {
  set32(b, o, static_cast<std::uint32_t>(v));
  set32(b, o + 4, static_cast<std::uint32_t>(v >> 32));
}
void set_f32(Bytes& b, std::size_t o, float f) {
  std::uint32_t v;
  std::memcpy(&v, &f, 4);
  set32(b, o, v);
}

// Recomputes every CRC a file's own sizes allow, so an edit is judged on its own merits.
void repair(Bytes& b) {
  if (b.size() < kHeader + kFooter) return;
  const std::size_t body = b.size() - kFooter;
  for (std::size_t o = kHeader; o + kRecord <= body; o += kRecord) set32(b, o + kRecord - 4, crc(&b[o], kRecord - 4));
  std::memcpy(&b[body], "RVEND\0\0\0", 8);
  set32(b, body + 8, crc(b.data(), kHeader));
}
void set_record_coords(Bytes& b, std::size_t k, std::int32_t tx, std::int32_t ty) {
  const std::size_t o = kHeader + k * kRecord;
  set32(b, o, static_cast<std::uint32_t>(tx));
  set32(b, o + 4, static_cast<std::uint32_t>(ty));
}

// ---- grids ----
typedef std::map<std::pair<int, int>, std::pair<std::uint64_t, std::vector<std::int8_t>>> TileMap;
struct Snap {
  std::size_t tiles = 0;
  std::uint64_t rev = 0;
  float cell = 0;
  TileMap m;
};
Snap snap(const TileGrid& g) {
  Snap s;
  s.tiles = g.tiles();
  s.rev = g.revision();
  s.cell = g.cell_m();
  g.for_each_tile([&](int tx, int ty, const std::int8_t* c) {
    s.m[{tx, ty}] = {g.tile_revision(tx, ty), std::vector<std::int8_t>(c, c + TileGrid::kTileCells)};
  });
  return s;
}
// "" when equal, else why not.
std::string diff(const Snap& a, const Snap& b) {
  if (a.tiles != b.tiles) return "tile count " + std::to_string(a.tiles) + " vs " + std::to_string(b.tiles);
  if (a.m.size() != b.m.size()) return "distinct tiles differ";
  // -DMAPACC_IGNORE_REVISIONS: judge the maps by tiles and cells alone, to see the faults that are not
  // about revisions
  const bool revs = !MAPACC_IGNORE_REVISIONS;
  if (revs && a.rev != b.rev) return "grid revision " + std::to_string(a.rev) + " vs " + std::to_string(b.rev);
  if (a.cell != b.cell) return "cell size";
  for (const auto& kv : a.m) {
    const auto it = b.m.find(kv.first);
    if (it == b.m.end()) return "tile missing";
    if (revs && it->second.first != kv.second.first)
      return "tile revision " + std::to_string(kv.second.first) + " vs " + std::to_string(it->second.first);
    if (it->second.second != kv.second.second) return "cells differ";
  }
  return "";
}
// Same tiles and cells, whatever the revisions: what a loader that does not keep revisions can give.
bool same_cells(const Snap& a, const Snap& b) {
  if (a.m.size() != b.m.size()) return false;
  for (const auto& kv : a.m) {
    const auto it = b.m.find(kv.first);
    if (it == b.m.end() || it->second.second != kv.second.second) return false;
  }
  return true;
}

std::unique_ptr<TileGrid> make_grid(std::uint32_t seed, int n, float cell = 0.05f, std::size_t max_tiles = 64) {
  std::mt19937 r(seed);
  std::unique_ptr<TileGrid> g(new TileGrid(cell, max_tiles));
  std::vector<std::pair<int, int>> have;
  while (static_cast<int>(have.size()) < n) {
    int tx, ty;
    switch (r() % 3) {
      case 0: tx = static_cast<int>(r() % 7) - 3; ty = static_cast<int>(r() % 7) - 3; break;
      case 1: tx = static_cast<int>(r() % 200001) - 100000; ty = static_cast<int>(r() % 200001) - 100000; break;
      default: tx = -1 - static_cast<int>(r() % 4); ty = static_cast<int>(r() % 5); break;
    }
    bool dup = false;
    for (const auto& h : have) dup = dup || h == std::make_pair(tx, ty);
    if (dup) continue;
    have.push_back({tx, ty});
    if (r() % 2) g->begin_revision();
    std::int8_t* c = g->tile_cells(tx, ty);
    const unsigned mode = r() % 3;
    for (std::size_t i = 0; i < TileGrid::kTileCells; ++i) {
      const int v = static_cast<int>(r() % 255) - 127;
      c[i] = static_cast<std::int8_t>(mode == 0 ? v : (mode == 1 ? (r() % 10 == 0 ? v : 0) : 17));
    }
    g->mark_changed(tx, ty);
  }
  for (int k = 0; k < 4 && n > 0; ++k) {  // later edits give tiles different revisions
    g->begin_revision();
    const auto& t = have[r() % have.size()];
    g->tile_cells(t.first, t.second)[r() % TileGrid::kTileCells] = static_cast<std::int8_t>(r() % 100);
    g->mark_changed(t.first, t.second);
  }
  g->begin_revision();
  return g;
}

struct Result {
  bool ok = false;
  Snap s;
  std::string from, err;
  std::uint64_t skipped = 0;
};
Result load_it(const std::string& path, bool newest, float cell = 0.05f, std::size_t max_tiles = 8) {
  TileGrid g(cell, max_tiles);
  MapStore st;
  Result r;
  r.ok = newest ? st.load_newest(&g, path.c_str()) : st.load(&g, path.c_str());
  r.s = snap(g);
  r.from = st.loaded_from();
  r.err = st.error();
  r.skipped = st.tiles_skipped();
  return r;
}

Bytes bytes_of(const TileGrid& g, const std::string& dir, const char* name = "gen.bin") {
  const std::string p = dir + "/" + name;
  remove_if_there(p);
  remove_if_there(p + ".bak");
  remove_if_there(p + ".tmp");
  MapStore st;
  if (!st.save(g, p.c_str())) std::fprintf(stderr, "setup: save failed: %s\n", st.error().c_str());
  Bytes b = read_file(p);
  remove_if_there(p);
  remove_if_there(p + ".bak");
  return b;
}

// Puts the directory in a given state: any of the three files absent (nullptr) or holding the bytes.
void state(const std::string& dir, const Bytes* path, const Bytes* bak, const Bytes* tmp) {
  const std::string p = dir + "/map.bin";
  remove_if_there(p);
  remove_if_there(p + ".bak");
  remove_if_there(p + ".tmp");
  if (path != nullptr) write_file(p, *path);
  if (bak != nullptr) write_file(p + ".bak", *bak);
  if (tmp != nullptr) write_file(p + ".tmp", *tmp);
}

bool has(const std::string& s, const char* a, const char* b = nullptr, const char* c = nullptr) {
  std::string l = s;
  for (char& ch : l) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
  return l.find(a) != std::string::npos || (b != nullptr && l.find(b) != std::string::npos) ||
         (c != nullptr && l.find(c) != std::string::npos);
}

// ---- properties ----

void p_format(const std::string& dir) {
  begin("the saved file follows the format, field by field");
  for (std::uint32_t seed = 1; seed <= 6; ++seed) {
    auto g = make_grid(seed, static_cast<int>(seed % 4) + 1);
    const Bytes b = bytes_of(*g, dir);
    const Snap s = snap(*g);
    check(b.size() == kHeader + s.tiles * kRecord + kFooter, "file size");
    if (b.size() < kHeader + kFooter) continue;
    check(std::memcmp(b.data(), "RVMAP\0\0\1", 8) == 0, "magic");
    check(u32(b, 8) == 1, "version");
    float cm;
    const std::uint32_t bits = u32(b, 12);
    std::memcpy(&cm, &bits, 4);
    check(cm == 0.05f, "cell_m");
    check(u32(b, 16) == 64, "tile_side");
    check(u32(b, 20) == s.tiles, "tile_count");
    check(u64(b, 24) == g->revision(), "saved_revision is the grid's revision");
    std::pair<int, int> prev(-2147483647 - 1, -2147483647 - 1);
    for (std::size_t k = 0; k < u32(b, 20) && kHeader + (k + 1) * kRecord + kFooter <= b.size(); ++k) {
      const std::size_t o = kHeader + k * kRecord;
      const int tx = static_cast<int>(u32(b, o)), ty = static_cast<int>(u32(b, o + 4));
      check(std::make_pair(ty, tx) > std::make_pair(prev.second, prev.first) || k == 0, "ascending (ty, tx)");
      prev = {tx, ty};
      check(u64(b, o + 8) == g->tile_revision(tx, ty), "the record carries the tile's revision");
      const auto it = s.m.find({tx, ty});
      check(it != s.m.end() && std::memcmp(&b[o + 16], it->second.second.data(), 4096) == 0, "record cells");
      check(u32(b, o + 4112) == crc(&b[o], 4112), "record crc");
    }
    check(std::memcmp(&b[b.size() - 12], "RVEND\0\0\0", 8) == 0, "end magic");
    check(u32(b, b.size() - 4) == crc(b.data(), 32), "footer crc over the header");
  }
  end();
}

void p_roundtrip(const std::string& dir) {
  begin("random maps round-trip: every tile, tile revision, grid revision, cell size; resave identical");
  for (std::uint32_t seed = 100; seed < 130; ++seed) {
    const int n = static_cast<int>(seed % 9);  // includes the empty map
    const float cell = (seed % 5 == 0) ? 0.1f : 0.05f;
    auto g = make_grid(seed, n, cell);
    const std::string p = dir + "/rt.bin", p2 = dir + "/rt2.bin";
    remove_if_there(p);
    remove_if_there(p2);
    MapStore st;
    check(st.save(*g, p.c_str()), "save: " + st.error());
    Result r = load_it(p, false, cell);
    check(r.ok, "load: " + r.err);
    const std::string d = diff(snap(*g), r.s);
    check(d.empty(), "round trip (seed " + std::to_string(seed) + "): " + d);
    check(r.skipped == 0, "nothing skipped");
    // the loaded grid behaves as the saved one: which tiles an update since revision r would send
    TileGrid h(cell, 8);
    MapStore st2;
    st2.load(&h, p.c_str());
    for (std::uint64_t since : {std::uint64_t{0}, g->revision() / 2}) {
      std::size_t a = 0, b = 0;
      g->for_each_changed_since(since, [&](int, int, const std::int8_t*) { ++a; });
      h.for_each_changed_since(since, [&](int, int, const std::int8_t*) { ++b; });
      check(a == b, "for_each_changed_since(" + std::to_string(since) + ") visits the same tiles after a load");
    }
    TileGrid h2(cell, 8);
    check(st2.save(h, p2.c_str()), "resave");
    check(read_file(p) == read_file(p2), "saving the loaded grid gives the same bytes");
    remove_if_there(p);
    remove_if_there(p2);
    remove_if_there(p + ".bak");
    remove_if_there(p2 + ".bak");
  }
  // a load into a grid that holds tiles is refused and changes nothing
  auto g = make_grid(7, 3);
  const Bytes b = bytes_of(*g, dir);
  write_file(dir + "/ne.bin", b);
  TileGrid full(0.05f, 8);
  full.add(5, 5, 9);
  const Snap before = snap(full);
  MapStore st;
  check(!st.load(&full, (dir + "/ne.bin").c_str()), "a non-empty grid is refused");
  check(diff(before, snap(full)).empty(), "and left as it was");
  end();
}

void p_stale_tmp(const std::string& dir) {
  begin("crash: a leftover temporary file of any length never reaches a load, and the next save replaces it");
  auto ga = make_grid(11, 2), gb = make_grid(12, 3);
  const Bytes A = bytes_of(*ga, dir, "a.bin"), B = bytes_of(*gb, dir, "b.bin");
  const Snap sa = snap(*ga), sb = snap(*gb);
  for (std::size_t len = 0; len <= B.size(); ++len) {
    state(dir, &A, nullptr, nullptr);
    write_file(dir + "/map.bin.tmp", B.data(), len);
    Result r = load_it(dir + "/map.bin", true);
    if (!r.ok || !diff(sa, r.s).empty()) {
      check(false, "load with a " + std::to_string(len) + "-byte .tmp beside the old map: " + r.err);
      break;
    }
  }
  const std::size_t lens[] = {0, 1, 31, 32, 33, 4000, 4148, 4149, B.size() - 1, B.size()};
  for (std::size_t len : lens) {
    state(dir, &A, nullptr, nullptr);
    write_file(dir + "/map.bin.tmp", B.data(), len);
    MapStore st;
    check(st.save(*gb, (dir + "/map.bin").c_str()), "save over a " + std::to_string(len) + "-byte .tmp: " + st.error());
    Result r = load_it(dir + "/map.bin", false);
    check(r.ok && diff(sb, r.s).empty(), "the map after that save is the new one");
    check(!exists(dir + "/map.bin.tmp"), "no .tmp left");
  }
  end();
}

void p_cut_file(const std::string& dir) {
  begin("crash: the new file cut at every length, or its rename missing: the old map comes back whole");
  auto ga = make_grid(21, 2), gb = make_grid(22, 3);
  const Bytes A = bytes_of(*ga, dir, "a.bin"), B = bytes_of(*gb, dir, "b.bin");
  const Snap sa = snap(*ga), sb = snap(*gb);
  const std::string p = dir + "/map.bin";
  int bad = 0;
  for (std::size_t len = 0; len < B.size() && bad < 3; ++len) {
    state(dir, &A, nullptr, nullptr);
    write_file(p, B.data(), len);  // the main file itself cut (a store whose rename is not atomic, a lost tail)
    std::string why;
    // alone, a cut file is refused whole; with the old map as backup the old map loads
    Result alone = load_it(p, false);
    if (alone.ok || alone.s.tiles != 0) why = "a cut file loaded without being refused";
    write_file(p + ".bak", A);
    Result r = load_it(p, true);
    if (why.empty() && !(r.ok && diff(sa, r.s).empty())) why = "load_newest gave neither the old map nor an error: " + r.err;
    if (!why.empty()) {
      ++bad;
      check(false, "new file cut at " + std::to_string(len) + ": " + why);
    }
  }
  check(bad == 0, "every cut length");
  state(dir, nullptr, &A, nullptr);  // the rename gap: only the backup exists
  Result r = load_it(p, true);
  check(r.ok && diff(sa, r.s).empty(), "no main file, a backup: the backup loads");
  state(dir, &B, &A, nullptr);  // renamed, directory not yet synced: both complete
  r = load_it(p, true);
  check(r.ok && diff(sb, r.s).empty(), "new map in place, old one as backup: the new map");
  end();
}

void p_write_fails(const std::string& dir) {
  begin("crash: a write that fails after any number of bytes (a full disk): false, old map intact, no .tmp");
  ::signal(SIGXFSZ, SIG_IGN);
  auto ga = make_grid(31, 2), gb = make_grid(32, 3);
  const Bytes A = bytes_of(*ga, dir, "a.bin"), B = bytes_of(*gb, dir, "b.bin");
  const Snap sa = snap(*ga), sb = snap(*gb);
  const std::string p = dir + "/map.bin";
  std::vector<std::size_t> limits;
  if (std::getenv("ROVER_MAP_STORE_EXHAUSTIVE") != nullptr) {
    for (std::size_t l = 0; l <= B.size(); ++l) limits.push_back(l);
  } else {
    const std::size_t pts[] = {0, 1, 31, 32, 33, 43, 44, 4147, 4148, 4149, 4150, 8263, 8264, 12379, 12380, 12381, B.size() - 1, B.size()};
    for (std::size_t l : pts) limits.push_back(l);
    std::mt19937 r(5);
    for (int i = 0; i < 25; ++i) limits.push_back(r() % B.size());
  }
  struct rlimit old;
  ::getrlimit(RLIMIT_FSIZE, &old);
  for (std::size_t lim : limits) {
    state(dir, &A, nullptr, nullptr);
    struct rlimit rl = old;
    rl.rlim_cur = lim;
    ::setrlimit(RLIMIT_FSIZE, &rl);
    MapStore st;
    const bool ok = st.save(*gb, p.c_str());
    ::setrlimit(RLIMIT_FSIZE, &old);
    const std::string tag = "write limit " + std::to_string(lim) + ": ";
    if (lim < B.size()) {
      check(!ok, tag + "save reported success");
      check(!st.error().empty(), tag + "no message");
      check(read_file(p) == A, tag + "the old map file changed");
      check(!exists(p + ".tmp"), tag + ".tmp left behind");
      Result r = load_it(p, true);
      check(r.ok && diff(sa, r.s).empty(), tag + "load is not the old map");
    } else {
      check(ok, tag + "save failed: " + st.error());
      Result r = load_it(p, false);
      check(r.ok && diff(sb, r.s).empty(), tag + "load is not the new map");
    }
  }
  end();
}

void p_bit_flips(const std::string& dir) {
  begin("a flipped bit anywhere in a saved file is detected, and the backup is used");
  auto ga = make_grid(41, 2), gb = make_grid(42, 3);
  const Bytes A = bytes_of(*ga, dir, "a.bin"), B = bytes_of(*gb, dir, "b.bin");
  const Snap sa = snap(*ga), sb = snap(*gb);
  const std::string p = dir + "/map.bin";
  int bad = 0;
  for (std::size_t i = 0; i < B.size() && bad < 3; ++i) {
    const bool dense = i < 48 || i >= B.size() - 16;
    for (int bit = 0; bit < (dense ? 8 : 1); ++bit) {
      Bytes f = B;
      f[i] ^= static_cast<unsigned char>(1u << ((bit + static_cast<int>(i)) % 8));
      state(dir, &f, &A, nullptr);
      Result alone = load_it(p, false);
      const bool detected = !alone.ok || alone.skipped > 0;
      Result r = load_it(p, true);
      std::string why;
      if (!detected) why = "flip not detected by load()";
      else if (!r.ok) why = "load_newest refused: " + r.err;
      else if (!diff(sa, r.s).empty()) why = "load_newest gave something other than the old map: " + diff(sa, r.s);
      if (!why.empty()) {
        ++bad;
        check(false, "bit flip in byte " + std::to_string(i) + ": " + why);
        break;
      }
    }
  }
  check(bad == 0, "every flipped byte");
  // the same flip with no backup: never a wrong map taken as whole
  Bytes f = B;
  f[100] ^= 4;
  state(dir, &f, nullptr, nullptr);
  Result r = load_it(p, true);
  check(!r.ok || r.skipped > 0, "a damaged map with no backup is not passed off as whole");
  end();
}

void p_failures(const std::string& dir) {
  begin("an unwritable or missing directory, a bad path: false with a reason, old map intact");
  auto ga = make_grid(51, 2), gb = make_grid(52, 3);
  const Bytes A = bytes_of(*ga, dir, "a.bin");
  const Snap sa = snap(*ga);
  MapStore st;
  check(!st.save(*gb, (dir + "/no/such/dir/map.bin").c_str()) && !st.error().empty(), "missing directory");
  check(!exists(dir + "/no"), "and nothing made");
  check(!st.save(*gb, "") && !st.error().empty(), "empty path");
  check(!st.save(*gb, nullptr), "null path");
  ::mkdir((dir + "/isdir.bin").c_str(), 0755);
  check(!st.save(*gb, (dir + "/isdir.bin").c_str()), "the path is a directory");
  const std::string sub = dir + "/ro";
  ::mkdir(sub.c_str(), 0755);
  state(dir, nullptr, nullptr, nullptr);
  write_file(sub + "/map.bin", A);
  ::chmod(sub.c_str(), 0555);
  if (::geteuid() != 0) {
    MapStore s2;
    check(!s2.save(*gb, (sub + "/map.bin").c_str()), "read-only directory: save must fail");
    check(!s2.error().empty(), "with a reason");
    check(read_file(sub + "/map.bin") == A, "old map bytes unchanged");
    check(!exists(sub + "/map.bin.tmp"), "no .tmp");
    Result r = load_it(sub + "/map.bin", true);
    check(r.ok && diff(sa, r.s).empty(), "old map loads");
  }
  ::chmod(sub.c_str(), 0755);
  Result r = load_it(dir + "/absent.bin", true);
  check(!r.ok && !r.err.empty() && r.s.tiles == 0, "loading a file that is not there");
  end();
}

void p_refusals(const std::string& dir) {
  begin("other version, cell size, tile side, magic, impossible counts are refused, with the cause named");
  auto g = make_grid(61, 3);
  const Bytes B = bytes_of(*g, dir);
  const std::string p = dir + "/ref.bin";
  struct Case {
    const char* name;
    void (*edit)(Bytes&);
    const char* k1;
    const char* k2;
    bool refix;
  };
  const Case cases[] = {
      {"magic", [](Bytes& b) { b[0] ^= 0xff; }, "magic", nullptr, true},
      {"version 2", [](Bytes& b) { set32(b, 8, 2); }, "version", nullptr, true},
      {"version 0", [](Bytes& b) { set32(b, 8, 0); }, "version", nullptr, true},
      {"tile side 32", [](Bytes& b) { set32(b, 16, 32); }, "tile", nullptr, true},
      {"cell 0.1", [](Bytes& b) { set_f32(b, 12, 0.1f); }, "cell", nullptr, true},
      {"cell 0.05 + 2e-6", [](Bytes& b) { set_f32(b, 12, 0.050002f); }, "cell", nullptr, true},
      {"cell NaN", [](Bytes& b) { set32(b, 12, 0x7fc00000u); }, "cell", nullptr, true},
      {"cell +inf", [](Bytes& b) { set32(b, 12, 0x7f800000u); }, "cell", nullptr, true},
      {"cell negative", [](Bytes& b) { set_f32(b, 12, -0.05f); }, "cell", nullptr, true},
      {"count 0xFFFFFFFF", [](Bytes& b) { set32(b, 20, 0xffffffffu); }, "bytes", "tiles", true},
      {"count too big by 1", [](Bytes& b) { set32(b, 20, 4); }, "bytes", "tiles", true},
      {"count too small by 1", [](Bytes& b) { set32(b, 20, 2); }, "bytes", "tiles", true},
      {"header bit flipped, CRC not repaired", [](Bytes& b) { b[26] ^= 1; }, "crc", "checksum", false},
      {"footer magic", [](Bytes& b) { b[b.size() - 12] ^= 1; }, "footer", "end", false},
  };
  for (const Case& c : cases) {
    Bytes f = B;
    c.edit(f);
    if (c.refix) set32(f, f.size() - 4, crc(f.data(), 32));
    write_file(p, f);
    Result r = load_it(p, false);
    check(!r.ok, std::string(c.name) + ": must be refused");
    check(r.s.tiles == 0, std::string(c.name) + ": the grid must stay empty");
    check(has(r.err, c.k1, c.k2), std::string(c.name) + ": reason should name the cause, got: " + r.err);
  }
  {  // within the tolerance: loads
    Bytes f = B;
    set_f32(f, 12, 0.0500005f);
    set32(f, f.size() - 4, crc(f.data(), 32));
    write_file(p, f);
    check(load_it(p, false).ok, "a cell size 5e-7 off is within the tolerance and loads");
  }
  write_file(p, B);
  Result r = load_it(p, false, 0.1f);
  check(!r.ok && r.s.tiles == 0 && has(r.err, "cell"), "the grid's cell size differs from the file's: " + r.err);
  for (std::size_t n : {std::size_t{0}, std::size_t{1}, std::size_t{43}}) {
    write_file(p, B.data(), n);
    r = load_it(p, false);
    check(!r.ok && !r.err.empty() && r.s.tiles == 0, "a " + std::to_string(n) + "-byte file");
  }
  end();
}

void p_record_damage(const std::string& dir) {
  begin("a damaged, duplicate or surplus tile is skipped and counted; the rest load; nothing lies");
  auto g = make_grid(71, 3);
  const Bytes B = bytes_of(*g, dir);
  const Snap sb = snap(*g);
  const std::string p = dir + "/rec.bin";
  {
    Bytes f = B;
    f[kHeader + kRecord + 700] ^= 0x40;  // record 1
    write_file(p, f);
    Result r = load_it(p, false);
    check(r.ok && r.skipped == 1 && r.s.tiles == 2, "a flipped cell: that tile skipped, count 1, others loaded");
    for (const auto& kv : r.s.m) {
      const auto it = sb.m.find(kv.first);
      check(it != sb.m.end() && it->second.second == kv.second.second, "loaded tile equals the original");
    }
  }
  {
    Bytes f = B;
    std::memcpy(&f[kHeader + 2 * kRecord], &f[kHeader], 8);  // record 2 names record 0's tile
    repair(f);
    write_file(p, f);
    Result r = load_it(p, false);
    check(r.ok && r.skipped == 1 && r.s.tiles == 2, "a duplicate: skipped, counted");
    const auto it = r.s.m.find({static_cast<int>(u32(B, kHeader)), static_cast<int>(u32(B, kHeader + 4))});
    check(it != r.s.m.end() && it->second.second == std::vector<std::int8_t>(
              reinterpret_cast<const std::int8_t*>(&B[kHeader + 16]), reinterpret_cast<const std::int8_t*>(&B[kHeader + 16]) + 4096),
          "the first of two duplicates wins");
  }
  {
    write_file(p, B);
    Result r = load_it(p, false, 0.05f, 2);
    check(r.ok && r.s.tiles == 2 && r.skipped == 1, "a grid with room for 2 of 3 tiles: loads 2, skips 1");
  }
  {
    Bytes f = B;
    set64(f, kHeader + 8, u64(B, 24) + 1000);  // a tile claiming a revision the map never reached
    repair(f);
    write_file(p, f);
    Result r = load_it(p, false);
    bool sane = r.ok;
    for (const auto& kv : r.s.m) sane = sane && kv.second.first <= r.s.rev;
    check(sane, "no loaded tile is newer than the grid it sits in");
  }
  {
    Bytes f = B;
    set_record_coords(f, 0, 2147483647, -2147483647 - 1);  // extreme coordinates
    repair(f);
    write_file(p, f);
    Result r = load_it(p, false);
    check(r.ok && r.s.tiles == 3, "extreme tile coordinates load without trouble");
  }
  end();
}

void p_no_clobber(const std::string& dir) {
  begin("a save does not replace a good backup with a damaged main file");
  auto ga = make_grid(81, 2), gb = make_grid(82, 3), gc = make_grid(83, 1);
  const Bytes A = bytes_of(*ga, dir, "a.bin"), B = bytes_of(*gb, dir, "b.bin");
  const Snap sa = snap(*ga);
  const std::string p = dir + "/map.bin";
  Bytes f = B;
  f[kHeader + 50] ^= 1;  // the main file rotted on the card
  state(dir, &f, &A, nullptr);
  MapStore st;
  check(st.save(*gc, p.c_str()), "save: " + st.error());
  Result r = load_it(p + ".bak", false);
  check(r.ok && r.skipped == 0, "the backup after the save is a whole map");
  check(r.ok && same_cells(sa, r.s), "and it is still the good one (the old map), not the rotten file");
  end();
}

void p_durability(const std::string& dir) {
  begin("durability: data fsynced before the rename, directory after it, no moment without a map file");
  auto ga = make_grid(91, 2), gb = make_grid(92, 2), gc = make_grid(93, 2);
  const std::string p = dir + "/map.bin";
  char real[PATH_MAX];
  const std::string rdir = ::realpath(dir.c_str(), real) != nullptr ? std::string(real) : dir;
  MapStore st;
  for (int round = 0; round < 3; ++round) {  // first save; save over a map; save over a map with a backup
    const TileGrid& g = round == 0 ? *ga : (round == 1 ? *gb : *gc);
    g_nev = 0;
    g_log = true;
    const bool ok = st.save(g, p.c_str());
    g_log = false;
    check(ok, "save: " + st.error());
    int i_sync_tmp = -1, i_rename = -1, i_sync_dir = -1, i_link = -1;
    for (int i = 0; i < g_nev; ++i) {
      const std::string e = g_ev[i];
      if (e.rfind("fsync ", 0) == 0 && e.size() > 4 && e.substr(e.size() - 4) == ".tmp") i_sync_tmp = i;
      if (e.rfind("fsync ", 0) == 0 && e.substr(6) == rdir) i_sync_dir = i;
      if (e.rfind("rename ", 0) == 0 && e.find(".tmp ") != std::string::npos) i_rename = i;
      if (e.rfind("link ", 0) == 0) i_link = i;
      check(e != "unlink " + p, "the main file is never unlinked");
      check(!(e.rfind("rename " + p + " ", 0) == 0), "the main file is never renamed away");
    }
    const std::string tag = "round " + std::to_string(round) + ": ";
    check(i_sync_tmp >= 0, tag + "the new file is fsynced");
    check(i_rename >= 0, tag + "the new file is renamed over the map");
    check(i_sync_tmp >= 0 && i_rename >= 0 && i_sync_tmp < i_rename, tag + "fsync of the data comes before the rename");
    check(i_sync_dir >= 0, tag + "the directory is fsynced");
    check(i_sync_dir > i_rename, tag + "the directory is fsynced after the rename");
    if (i_link >= 0) check(i_link < i_rename && i_link < i_sync_dir, tag + "the old map is linked before the rename, and the link is synced");
    if (round > 0) check(i_link >= 0, tag + "the old map is kept as a backup");
  }
  end();
}

void p_fuzz(const std::string& dir) {
  begin("fuzz: random and mutated files under the sanitizers leave a consistent grid");
  auto g = make_grid(111, 3);
  const Bytes B = bytes_of(*g, dir);
  const std::string p = dir + "/fz.bin";
  std::mt19937 r(2026);
  const std::size_t caps[] = {1, 4, 64};
  for (int it = 0; it < 4000; ++it) {
    Bytes f;
    const unsigned kind = r() % 4;
    if (kind == 0) {  // random bytes, sometimes with the right magic
      f.resize(r() % 9000);
      for (auto& c : f) c = static_cast<unsigned char>(r());
      if (f.size() >= 8 && r() % 2) std::memcpy(f.data(), "RVMAP\0\0\1", 8);
      if (f.size() >= 12 && r() % 2) set32(f, 8, 1);
    } else {
      f = B;
      const int edits = 1 + static_cast<int>(r() % 5);
      for (int e = 0; e < edits; ++e) {
        switch (r() % 6) {
          case 0: f[r() % f.size()] ^= static_cast<unsigned char>(1u << (r() % 8)); break;
          case 1: f[r() % f.size()] = static_cast<unsigned char>(r()); break;
          case 2: f.resize(r() % (f.size() + 1)); break;
          case 3: f.insert(f.end(), r() % 5000, static_cast<unsigned char>(r())); break;
          case 4: if (f.size() >= 28) { const std::uint32_t v[] = {0, 1, 0x7fffffff, 0x80000000u, 0xffffffffu, 4, 1u << 20}; set32(f, 20, v[r() % 7]); } break;
          default: if (f.size() >= 40) set32(f, kHeader + (r() % 2) * 4, static_cast<std::uint32_t>(r())); break;
        }
        if (f.empty()) break;
      }
      if (r() % 2) repair(f);
    }
    write_file(p, f);
    const std::size_t cap = caps[r() % 3];
    for (int newest = 0; newest < 2; ++newest) {
      TileGrid h(0.05f, cap);
      MapStore st;
      const bool ok = newest ? st.load_newest(&h, p.c_str()) : st.load(&h, p.c_str());
      if (!ok) {
        check(h.tiles() == 0, "a refused file leaves the grid empty");
      } else {
        check(h.tiles() <= cap, "no more tiles than the grid holds");
        if (f.size() >= 24 && !newest) check(h.tiles() + st.tiles_skipped() == u32(f, 20), "tiles loaded + skipped = tile_count");
        bool sane = true;
        h.for_each_tile([&](int tx, int ty, const std::int8_t*) { sane = sane && h.tile_revision(tx, ty) <= h.revision(); });
        check(sane, "tile revisions never exceed the grid's");
      }
    }
  }
  end();
}

void p_resources(const std::string& dir) {
  begin("load allocates a small constant, whatever the file's size");
  auto g4 = make_grid(121, 4, 0.05f, 200), g150 = make_grid(122, 150, 0.05f, 200);
  std::size_t bytes[2] = {0, 0}, calls[2] = {0, 0};
  const TileGrid* gs[2] = {g4.get(), g150.get()};
  for (int i = 0; i < 2; ++i) {
    const std::string p = dir + "/al" + std::to_string(i) + ".bin";
    MapStore st;
    check(st.save(*gs[i], p.c_str()), "save");
    TileGrid h(0.05f, 200);
    g_alloc_bytes = g_alloc_calls = 0;
    g_count = true;
    const bool ok = st.load(&h, p.c_str());
    g_count = false;
    check(ok && h.tiles() == gs[i]->tiles(), "load");
    bytes[i] = g_alloc_bytes;
    calls[i] = g_alloc_calls;
  }
  std::printf("  load allocations: %zu bytes in %zu calls for 4 tiles; %zu bytes in %zu calls for 150\n", bytes[0], calls[0], bytes[1], calls[1]);
  check(bytes[0] == bytes[1], "the same bytes allocated for 4 tiles and for 150");
  check(bytes[1] <= 16384, "no more than 16 KiB in all");
  {
    MapStore st;
    g_alloc_bytes = g_alloc_calls = 0;
    g_count = true;
    st.save(*g150, (dir + "/al9.bin").c_str());
    g_count = false;
    std::printf("  save allocations: %zu bytes in %zu calls for 150 tiles (%zu bytes per tile)\n", g_alloc_bytes, g_alloc_calls, g_alloc_bytes / 150);
  }
  end();
}

void p_timing(const std::string& dir) {
  begin("time to save and load a 10 m x 10 m room at 5 cm cells");
  // 200 x 200 cells, placed off the origin so it spans 4 x 4 tiles at best and 5 x 5 at worst: the worst.
  TileGrid g(0.05f, 256);
  std::mt19937 r(9);
  for (int ty = -2; ty <= 2; ++ty)
    for (int tx = -2; tx <= 2; ++tx) {
      std::int8_t* c = g.tile_cells(tx, ty);
      for (std::size_t i = 0; i < TileGrid::kTileCells; ++i) c[i] = static_cast<std::int8_t>(static_cast<int>(r() % 255) - 127);
      g.mark_changed(tx, ty);
    }
  const char* td = std::getenv("ROVER_MAP_TIME_DIR");
  const std::string p = (td != nullptr ? std::string(td) : dir) + "/room.bin";
  auto now = [] {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return static_cast<double>(t.tv_sec) * 1e3 + static_cast<double>(t.tv_nsec) / 1e6;
  };
  MapStore st;
  double save_ms = 0, load_ms = 0;
  const int reps = 10;
  for (int i = 0; i < reps; ++i) {
    const double t0 = now();
    check(st.save(g, p.c_str()), "save");
    const double t1 = now();
    TileGrid h(0.05f, 256);
    check(st.load(&h, p.c_str()), "load");
    const double t2 = now();
    save_ms += t1 - t0;
    load_ms += t2 - t1;
  }
  std::printf("  25 tiles (%zu bytes): save %.2f ms, load %.2f ms (mean of %d, in %s)\n", kHeader + 25 * kRecord + kFooter, save_ms / reps, load_ms / reps, reps, td != nullptr ? td : dir.c_str());
  check(load_ms / reps < 50.0, "a load takes under 50 ms");
  remove_if_there(p);
  remove_if_there(p + ".bak");
  end();
}

}  // namespace

int main() {
  const std::string dir = make_dir();
  ::signal(SIGXFSZ, SIG_IGN);
  p_format(dir);
  p_roundtrip(dir);
  p_stale_tmp(dir);
  p_cut_file(dir);
  p_write_fails(dir);
  p_bit_flips(dir);
  p_failures(dir);
  p_refusals(dir);
  p_record_damage(dir);
  p_no_clobber(dir);
  p_durability(dir);
  p_fuzz(dir);
  p_resources(dir);
  p_timing(dir);
  clean_dir(dir);
  std::printf("map store acceptance: %d properties passed, %d failed; %d checks, %d failed\n", g_props_ok, g_props_bad, g_checks, g_checks_failed);
  return g_props_bad == 0 ? 0 : 1;
}
