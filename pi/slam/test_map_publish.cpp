// Host test of the map on the bus without OpenCV or zenoh: the MapTiles encoder and the MapRequest reader
// (map_encode.hpp), the bus-thread publisher with its mirror (map_publisher.hpp), and the mapper's stage and
// hand-over (map_service.hpp), on synthetic inputs. Built with the sanitizers (mk/slam.mk).
//
//   test_map_publish                  the checks below; exit 0 when they pass
//   test_map_publish --emit           one line per MapTiles case on stdout for sim/tests/test_map_wire.py: the
//                                     inputs (the tiles as a pattern, so the line stays short) and the bytes the
//                                     encoder made, which that test compares, byte for byte, with robo-control's
//                                     generated Python MapTiles
//   test_map_publish --decode-requests   reads one hex-encoded MapRequest per line on stdin, prints how the reader
//                                     took each (the same test checks them against the library's serialisation)
//   test_map_publish --emit-saved     the answer to a request for a saved map (saved_map_answer.hpp, rover-bot#164), from maps
//                                     written to a scratch directory: "sm <name hex> <message hex>" per message, which
//                                     test_map_wire.py parses with the library and serialises again
//
// Held to:
//   * the encoder and the publisher's poll and answer, and the worker's step and publish, allocate nothing;
//   * the largest message (7 tiles, a 64-byte map id, the biggest numbers) is under the schema's 32 KiB, a buffer
//     that is too small gives 0 and never a part of a message;
//   * the publisher sends the first map as a `full` message, then each batch as the tiles that changed with
//     base_revision the revision before, in parts of at most 7 tiles when it takes more, a `full` map every
//     period, and the whole map on a request (and not for a request that is not one, for another map, for layers
//     that are not there, or twice within a second);
//   * a batch whose end marker has not arrived is not taken (a query between its tiles and its marker is
//     answered with the map before it), and a batch that changes no tile sends nothing;
//   * what a consumer rebuilds from the messages is the mapper's grid, cell for cell;
//   * the worker publishes at most one batch a period, defers (and counts) a batch when the ring has no room, and
//     takes the mapper's events in the order they were pushed;
//   * a request for a saved map is never answered with the live map; from the saved files it is answered with that map's
//     grid cell for cell, as `full` parts of at most 7 tiles that carry its name, its id and its saved revision (the newest map
//     of the name), and not answered for a name no map has, one too long, no maps' directory, or layers without occupancy.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <map>
#include <memory>
#include <new>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <dirent.h>
#include <unistd.h>

#include "map_dir.hpp"
#include "map_encode.hpp"
#include "map_publisher.hpp"
#include "map_service.hpp"
#include "saved_map_answer.hpp"
#include "test_map_decode.hpp"

namespace {
std::uint64_t g_allocs = 0;
bool g_count = false;
}  // namespace

void* operator new(std::size_t n) {
  if (g_count) ++g_allocs;
  void* p = std::malloc(n > 0 ? n : 1);
  if (p == nullptr) throw std::bad_alloc();
  return p;
}
// (noinline: with the mapper's own `new` of the camera layers inlined beside them, GCC's -Wmismatched-new-delete takes the free() for a mismatch)
__attribute__((noinline)) void operator delete(void* p) noexcept { std::free(p); }
__attribute__((noinline)) void operator delete(void* p, std::size_t) noexcept { std::free(p); }

namespace {

using namespace rover::slam;
using rover::TileGrid;

int failures = 0;
void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %.9g, want %.9g)\n", what, got, want);
    ++failures;
  }
}

struct Lcg {
  std::uint64_t s;
  std::uint64_t next() {
    s = s * 6364136223846793005ULL + 1442695040888963407ULL;
    return s >> 11;
  }
};

// A tile's cells as a pattern the Python side rebuilds: cell i = (i * a + b) mod 256.
void fill_pattern(std::int8_t* cells, unsigned a, unsigned b) {
  for (unsigned i = 0; i < kMapTileCells; ++i) cells[i] = static_cast<std::int8_t>(static_cast<std::uint8_t>((i * a + b) & 0xff));
}

struct EmitTile {
  int tx, ty;
  unsigned a, b;
  int layer = 0;
};
struct EmitCase {
  MapStamp st;
  std::string map_id;
  std::vector<EmitTile> tiles;
};

void emit(const EmitCase& c) {
  std::vector<std::vector<std::int8_t>> cells(c.tiles.size(), std::vector<std::int8_t>(kMapTileCells));
  std::vector<TileView> views(c.tiles.size());
  for (std::size_t i = 0; i < c.tiles.size(); ++i) {
    fill_pattern(cells[i].data(), c.tiles[i].a, c.tiles[i].b);
    views[i].tx = c.tiles[i].tx;
    views[i].ty = c.tiles[i].ty;
    views[i].cells = cells[i].data();
    views[i].layer = c.tiles[i].layer;
  }
  MapStamp st = c.st;
  st.map_id = c.map_id.c_str();
  std::vector<unsigned char> buf(kMaxMapMessageBytes);
  const std::size_t n = encode_map_tiles(st, views.data(), views.size(), buf.data(), buf.size());
  std::printf("%llu %d %llu %llu %s %llu %llu %d %a %u %u %zu", static_cast<unsigned long long>(st.source_time_ns), st.synced ? 1 : 0,
              static_cast<unsigned long long>(st.seq), static_cast<unsigned long long>(st.stamp_ns), c.map_id.empty() ? "-" : c.map_id.c_str(),
              static_cast<unsigned long long>(st.revision), static_cast<unsigned long long>(st.base_revision), st.full ? 1 : 0,
              static_cast<double>(st.cell_m), st.part, st.parts, c.tiles.size());
  for (const EmitTile& t : c.tiles) std::printf(" %d:%d:%u:%u:%d", t.tx, t.ty, t.a, t.b, t.layer);
  std::printf(" mask:%u ", st.layer_mask);
  for (std::size_t k = 0; k < n; ++k) std::printf("%02x", buf[k]);
  std::printf("\n");
}

std::vector<EmitCase> emit_cases() {
  std::vector<EmitCase> out;
  {  // a full map of nothing: only the header, the ids and the layer
    EmitCase c;
    c.st.source_time_ns = 1;
    c.st.full = true;
    out.push_back(c);
  }
  {  // a delta with no tile (not sent by the publisher, but a legal message): no layer
    EmitCase c;
    c.st.source_time_ns = 1;
    c.st.revision = 7;
    c.st.base_revision = 6;
    out.push_back(c);
  }
  {  // one tile at the origin: both coordinates are the default and are left out
    EmitCase c;
    c.st.source_time_ns = 1796000000123456789ULL;
    c.st.synced = true;
    c.st.seq = 1;
    c.st.stamp_ns = 1796000000100000000ULL;
    c.map_id = "map-20261206-134501";
    c.st.revision = 12;
    c.st.base_revision = 0;
    c.st.full = true;
    c.tiles = {{0, 0, 3, 5}};
    out.push_back(c);
  }
  {  // negative and extreme coordinates
    EmitCase c;
    c.st.source_time_ns = 5;
    c.map_id = "m";
    c.st.revision = 100;
    c.st.base_revision = 99;
    c.tiles = {{-1, -1, 1, 0}, {-64, 63, 7, 7}, {2147483647, -2147483647 - 1, 255, 255}, {1, 0, 0, 0}, {0, -1, 0, 1}};
    out.push_back(c);
  }
  {  // the largest: 7 tiles, a 64-byte id, the biggest numbers
    EmitCase c;
    c.st.source_time_ns = 18446744073709551615ULL;
    c.st.synced = true;
    c.st.seq = 18446744073709551615ULL;
    c.st.stamp_ns = 18446744073709551615ULL;
    c.map_id = std::string(kMaxMapIdBytes, 'm');
    c.st.revision = 18446744073709551615ULL;
    c.st.base_revision = 18446744073709551614ULL;
    c.st.part = 5;
    c.st.parts = 5;
    for (int i = 0; i < 7; ++i) c.tiles.push_back({-1000000 * i, 1000000 * i, 37u * static_cast<unsigned>(i) + 1, 11u * static_cast<unsigned>(i)});
    out.push_back(c);
  }
  {  // part and parts left at zero (read as 1)
    EmitCase c;
    c.st.source_time_ns = 9;
    c.st.part = 0;
    c.st.parts = 0;
    c.st.revision = 2;
    c.st.base_revision = 1;
    c.tiles = {{3, 4, 5, 6}};
    out.push_back(c);
  }
  {  // the layers: a full map of all three, with tiles of each
    EmitCase c;
    c.st.source_time_ns = 1796000000123456789ULL;
    c.st.synced = true;
    c.st.seq = 4;
    c.st.stamp_ns = 1796000000100000000ULL;
    c.map_id = "map-20261207-090000";
    c.st.revision = 41;
    c.st.full = true;
    c.st.layer_mask = kAllLayers;
    c.tiles = {{0, 0, 3, 5, 0}, {0, 0, 9, 1, 1}, {-1, 2, 7, 7, 2}, {1, -1, 255, 2, 1}, {0, 0, 0, 1, 3}};
    out.push_back(c);
  }
  {  // a full map of all four layers and no tile; one of two layers; an incremental of the surface only; one of stuck and occupancy
    EmitCase c;
    c.st.source_time_ns = 2;
    c.st.full = true;
    c.st.layer_mask = kAllLayers;
    out.push_back(c);
    c.st.layer_mask = kLayerSurface | kLayerStuck;
    c.tiles = {{5, 5, 1, 2, 1}, {5, 5, 2, 3, 2}};
    out.push_back(c);
    EmitCase d;
    d.st.source_time_ns = 3;
    d.st.revision = 50;
    d.st.base_revision = 41;
    d.st.layer_mask = kAllLayers;  // an incremental describes only what its tiles use
    d.tiles = {{0, 0, 4, 4, 1}, {1, 0, 5, 5, 1}};
    out.push_back(d);
    d.tiles = {{0, 0, 4, 4, 2}, {1, 0, 5, 5, 0}};
    out.push_back(d);
  }
  Lcg g{12345};
  for (int k = 0; k < 120; ++k) {
    EmitCase c;
    c.st.source_time_ns = g.next();
    c.st.synced = (g.next() & 1) != 0;
    c.st.seq = g.next() >> (g.next() % 40);
    c.st.stamp_ns = g.next();
    const std::size_t idl = g.next() % (kMaxMapIdBytes + 1);
    for (std::size_t i = 0; i < idl; ++i) c.map_id += static_cast<char>('a' + g.next() % 26);
    c.st.revision = g.next() >> (g.next() % 50);
    c.st.full = (g.next() & 1) != 0;
    c.st.base_revision = c.st.full ? 0 : g.next() >> (g.next() % 50);
    const float cells[] = {0.05f, 0.1f, 0.025f, 0.0f};
    c.st.cell_m = cells[g.next() % 4];
    c.st.parts = static_cast<std::uint32_t>(g.next() % 6);
    c.st.part = c.st.parts == 0 ? 0 : static_cast<std::uint32_t>(1 + g.next() % c.st.parts);
    const std::size_t nt = g.next() % (kTilesPerPart + 1);
    for (std::size_t i = 0; i < nt; ++i)
      c.tiles.push_back({static_cast<int>(static_cast<std::int64_t>(g.next() % 4001) - 2000), static_cast<int>(static_cast<std::int64_t>(g.next() % 4001) - 2000),
                         static_cast<unsigned>(g.next() % 256), static_cast<unsigned>(g.next() % 256)});
    out.push_back(c);
  }
  return out;
}

int hex_val(char c) { return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1; }

int decode_requests() {
  std::string line;
  while (std::getline(std::cin, line)) {
    std::vector<unsigned char> bytes;
    for (std::size_t i = 0; i + 1 < line.size(); i += 2) bytes.push_back(static_cast<unsigned char>(hex_val(line[i]) * 16 + hex_val(line[i + 1])));
    MapRequest r;
    if (!decode_map_request(bytes.data(), bytes.size(), &r)) {
      std::puts("bad");
      continue;
    }
    // (then the saved map's name as hex, "-" for none, and whether it was too long: MapRequest.saved_map, rover-bot#164)
    std::string saved = r.saved_map_len == 0 ? "-" : "";
    for (std::size_t i = 0; i < r.saved_map_len; ++i) {
      char h[3];
      std::snprintf(h, sizeof h, "%02x", static_cast<unsigned char>(r.saved_map[i]));
      saved += h;
    }
    std::printf("ok %s %d %d %d %u %s %d\n", r.map_id_len == 0 ? "-" : r.map_id, r.layers_listed ? 1 : 0, r.wants_occupancy ? 1 : 0, r.map_id_too_long ? 1 : 0,
                r.layer_mask, saved.c_str(), r.saved_map_too_long ? 1 : 0);
  }
  return 0;
}

// ---- the publisher ----

// What a consumer rebuilds from the messages (the library's MapMirror, reduced to what is checked here).
struct Consumer : MapConsumer {
  ~Consumer() { check(problems.empty(), "every message decodes, is within 32 KiB, and its parts agree"); }
};

struct Rig {
  explicit Rig(std::size_t cap = 256, std::int64_t full_period = 60000000000LL) : ring(cap + 8), pub("map-test", cap, full_period) {}
  SpscRing<MapTileMsg> ring;
  MapPublisher pub;
  Consumer sink;
  std::int64_t boot = 1000000000, wall = 1796000000000000000LL;

  // A batch: these tiles (pattern a, b) at the tile revision rev, then the marker with the map's revision.
  void batch(const std::vector<EmitTile>& tiles, std::uint64_t rev, bool with_end = true, std::uint32_t declared = 0xffffffffu) {
    for (const EmitTile& t : tiles) {
      MapTileMsg* m = ring.claim();
      check(m != nullptr, "the test's ring has room");
      m->kind = MapTileMsg::kTile;
      m->tx = t.tx;
      m->ty = t.ty;
      m->revision = rev;
      fill_pattern(m->cells, t.a, t.b);
      ring.publish();
    }
    if (!with_end) return;
    MapTileMsg* e = ring.claim();
    e->kind = MapTileMsg::kEnd;
    e->revision = rev;
    e->change_boot_ns = boot - 5000000;
    e->tiles = declared == 0xffffffffu ? static_cast<std::uint32_t>(tiles.size()) : declared;
    ring.publish();
  }
  bool poll(bool synced = true) {
    return pub.poll(ring, [&](const unsigned char* d, std::size_t n) { sink.on_message(d, n); return true; }, synced, boot, wall);
  }
  MapAnswer ask(const std::vector<unsigned char>& req, Consumer* into) {
    return pub.answer(req.data(), req.size(), [&](const unsigned char* d, std::size_t n) { into->on_message(d, n); return true; }, true, boot, wall);
  }
};

std::vector<EmitTile> grid_of(int w, int h, unsigned a0 = 1) {
  std::vector<EmitTile> v;
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x) v.push_back({x - w / 2, y - h / 2, a0 + static_cast<unsigned>(x + 7 * y), 3u * static_cast<unsigned>(x) + static_cast<unsigned>(y)});
  return v;
}

bool same_tile(const std::vector<std::int8_t>& cells, unsigned a, unsigned b) {
  std::vector<std::int8_t> want(kMapTileCells);
  fill_pattern(want.data(), a, b);
  return cells == want;
}

void test_encoder() {
  std::vector<std::vector<std::int8_t>> cells(kTilesPerPart, std::vector<std::int8_t>(kMapTileCells));
  TileView views[kTilesPerPart];
  for (std::size_t i = 0; i < kTilesPerPart; ++i) {
    fill_pattern(cells[i].data(), static_cast<unsigned>(i + 1), 1);
    views[i] = {-100000 * static_cast<int>(i), 100000 * static_cast<int>(i), cells[i].data()};
  }
  MapStamp st;
  st.source_time_ns = 18446744073709551615ULL;
  st.seq = 18446744073709551615ULL;
  st.stamp_ns = 18446744073709551615ULL;
  const std::string id(kMaxMapIdBytes, 'm');
  st.map_id = id.c_str();
  st.revision = st.base_revision = 18446744073709551615ULL;
  st.part = st.parts = 99;
  std::vector<unsigned char> buf(kMaxMapMessageBytes);
  g_allocs = 0;
  g_count = true;
  const std::size_t n = encode_map_tiles(st, views, kTilesPerPart, buf.data(), buf.size());
  g_count = false;
  check(g_allocs == 0, "encode_map_tiles allocates nothing", static_cast<double>(g_allocs), 0);
  check(n > 7 * 4096 && n < kMaxMapMessageBytes, "the largest message is under 32 KiB", static_cast<double>(n), static_cast<double>(kMaxMapMessageBytes));
  std::printf("largest message: %zu bytes (7 tiles, 64-byte id, the largest numbers)\n", n);
  DecodedMap m;
  check(decode_map_tiles(buf.data(), n, &m) && m.tiles.size() == 7 && m.tiles[6].tx == -600000 && m.tiles[6].ty == 600000, "the largest message decodes");
  check(m.compression == map_wire::kTileNone && m.layers.size() == 1, "TILE_NONE, and the layer's spec because it holds tiles");
  // a buffer that is too small: nothing, never a part of a message
  for (std::size_t cap : {std::size_t{0}, std::size_t{1}, std::size_t{50}, n - 1, std::size_t{4000}}) {
    check(encode_map_tiles(st, views, kTilesPerPart, buf.data(), cap) == 0, "a buffer that is too small gives 0", static_cast<double>(cap), 0);
  }
  check(encode_map_tiles(st, views, kTilesPerPart, buf.data(), n) == n, "a buffer of exactly the size is enough");
  // 8 tiles do not fit 32 KiB: that is why a part holds 7
  std::vector<std::int8_t> c8(kMapTileCells);
  TileView eight[8];
  for (auto& v : eight) v = {1000000, 1000000, c8.data()};
  check(encode_map_tiles(st, eight, 8, buf.data(), kMaxMapMessageBytes) == 0, "eight tiles do not fit 32 KiB");
}

void test_request_reader() {
  MapRequest r;
  const unsigned char empty[1] = {0};
  check(decode_map_request(empty, 0, &r) && r.map_id_len == 0 && !r.layers_listed && r.wants_occupancy, "an empty request asks for everything");
  // map_id = "abc", layers = ["occupancy", "seen"]
  const unsigned char req[] = {0x12, 3, 'a', 'b', 'c', 0x1a, 9, 'o', 'c', 'c', 'u', 'p', 'a', 'n', 'c', 'y', 0x1a, 4, 's', 'e', 'e', 'n'};
  check(decode_map_request(req, sizeof req, &r) && std::string(r.map_id) == "abc" && r.layers_listed && r.wants_occupancy, "id and layers");
  const unsigned char other[] = {0x1a, 4, 's', 'e', 'e', 'n'};
  check(decode_map_request(other, sizeof other, &r) && r.layers_listed && !r.wants_occupancy, "layers without occupancy");
  // saved_map = "lab" (field 4, rover-bot#164), with layers = ["occupancy"]
  const unsigned char saved[] = {0x22, 3, 'l', 'a', 'b', 0x1a, 9, 'o', 'c', 'c', 'u', 'p', 'a', 'n', 'c', 'y'};
  check(decode_map_request(saved, sizeof saved, &r) && r.names_saved_map() && std::string(r.saved_map) == "lab" && r.saved_map_len == 3 &&
            r.map_id_len == 0 && r.wants_occupancy,
        "a saved map's name");
  check(decode_map_request(req, sizeof req, &r) && !r.names_saved_map(), "a request without one names none");
  std::vector<unsigned char> long_name = {0x22, 0x81, 0x02};  // 257 bytes
  long_name.resize(3 + 257, 'n');
  check(decode_map_request(long_name.data(), long_name.size(), &r) && r.saved_map_too_long && r.names_saved_map() && r.saved_map_len == 0,
        "a name longer than any is flagged, not cut");
  const unsigned char cut[] = {0x12, 9, 'a'};
  check(!decode_map_request(cut, sizeof cut, &r), "a cut field is refused");
  const unsigned char junk[] = {0xff, 0xff, 0xff};
  check(!decode_map_request(junk, sizeof junk, &r), "junk is refused");
  Lcg g{99};
  for (int k = 0; k < 2000; ++k) {  // random bytes never crash the reader
    unsigned char b[40];
    const std::size_t n = g.next() % sizeof b;
    for (std::size_t i = 0; i < n; ++i) b[i] = static_cast<unsigned char>(g.next());
    (void)decode_map_request(b, n, &r);
  }
}

void test_publisher() {
  // 1. a batch without its marker is not taken; with it, the first map goes out as a full message in parts of 7
  {
    Rig rig;
    rig.batch(grid_of(4, 3), 5, /*with_end=*/false);  // 12 tiles, no marker yet
    check(!rig.poll() && rig.sink.got.empty(), "tiles without their marker send nothing");
    check(rig.pub.tiles() == 0 && rig.ring.size() == 12, "...and are not taken off the ring", static_cast<double>(rig.ring.size()), 12);
    Consumer late;
    check(rig.ask({}, &late) == MapAnswer::kAnswered && late.got.size() == 1 && late.got[0].tiles.empty() && late.got[0].full && late.got[0].revision == 0,
          "a query before any map is answered with an empty full map at revision 0");
    {  // the marker arrives
      MapTileMsg* e = rig.ring.claim();
      e->kind = MapTileMsg::kEnd;
      e->revision = 5;
      e->change_boot_ns = rig.boot;
      e->tiles = 12;
      rig.ring.publish();
    }
    check(rig.poll(), "the whole batch goes out once its marker is there");
    check(rig.sink.got.size() == 2, "12 tiles are 2 parts (7 + 5)", static_cast<double>(rig.sink.got.size()), 2);
    if (rig.sink.got.size() == 2) {
      const DecodedMap &a = rig.sink.got[0], &b = rig.sink.got[1];
      check(a.full && b.full && a.base_revision == 0 && a.revision == 5 && b.revision == 5, "the first map is full, base 0, revision 5");
      check(a.part == 1 && b.part == 2 && a.parts == 2 && b.parts == 2, "parts 1 of 2 and 2 of 2");
      check(a.tiles.size() == 7 && b.tiles.size() == 5, "7 and 5 tiles");
      check(a.seq == 2 && b.seq == 3, "the sequence counts every message (the empty answer was 1)", static_cast<double>(a.seq), 2);  // answer was seq 1
      check(a.map_id == "map-test" && a.cell_m == 0.05f && a.tile_cells == 64 && a.compression == 1 && a.stamp_clock == 1, "id, cell, tile, TILE_NONE, UTC");
      check(a.layers.size() == 1 && a.layers[0].name == "occupancy" && a.layers[0].type == 1 && a.layers[0].scale == 0.1f && a.layers[0].unit == "log-odds",
            "the occupancy layer: int8, 0.1, log-odds");
      // the marker said the newest change was at this very boot time (change_boot_ns = boot): its UTC is the wall time read with it
      check(a.stamp_ns == static_cast<std::uint64_t>(rig.wall), "the stamp is the newest change on UTC", static_cast<double>(a.stamp_ns), static_cast<double>(rig.wall));
      check(a.source_time_ns == static_cast<std::uint64_t>(rig.wall) && a.synced, "the header's time is now, on UTC, and synced");
    }
    check(rig.pub.revision() == 5 && rig.sink.revision == 5 && rig.sink.tiles.size() == 12, "revision 5 and 12 tiles at the consumer");
    for (const EmitTile& t : grid_of(4, 3)) {
      const auto it = rig.sink.tiles.find({t.tx, t.ty});
      check(it != rig.sink.tiles.end() && same_tile(it->second, t.a, t.b), "a tile arrived whole");
    }
    // 2. an incremental: 9 tiles changed (some new): base = 5, parts 7 + 2, only those tiles
    rig.boot += 1000000000;
    rig.wall += 1000000000;
    std::vector<EmitTile> changed = grid_of(3, 3, 101);  // coordinates overlap the first grid and extend it
    rig.sink.got.clear();
    rig.batch(changed, 9);
    check(rig.poll() && rig.sink.got.size() == 2, "an incremental of 9 tiles is 2 parts", static_cast<double>(rig.sink.got.size()), 2);
    if (rig.sink.got.size() == 2) {
      check(!rig.sink.got[0].full && rig.sink.got[0].base_revision == 5 && rig.sink.got[0].revision == 9, "base 5, revision 9, not full");
      check(rig.sink.got[0].tiles.size() + rig.sink.got[1].tiles.size() == 9, "only the changed tiles");
    }
    check(!rig.sink.needs_full && rig.sink.revision == 9, "the consumer follows it with no gap");
    for (const EmitTile& t : changed) {
      const auto it = rig.sink.tiles.find({t.tx, t.ty});
      check(it != rig.sink.tiles.end() && same_tile(it->second, t.a, t.b), "a changed tile arrived whole");
    }
    // 3. a batch that changed no tile sends nothing and does not move the revision
    rig.sink.got.clear();
    rig.batch({}, 11);
    check(!rig.poll() && rig.sink.got.empty() && rig.pub.revision() == 9, "an empty batch sends nothing");
    // 4. a full map every period, not before
    rig.boot += 58000000000LL;
    check(!rig.poll(), "no full map before its period");
    rig.boot += 2000000000LL;
    rig.sink.got.clear();
    check(rig.poll(), "a full map when the period is up");
    check(!rig.sink.got.empty() && rig.sink.got[0].full && rig.sink.got[0].revision == 9 && rig.sink.got[0].base_revision == 0, "full, base 0, at the last revision");
    std::size_t total = 0;
    for (const DecodedMap& m : rig.sink.got) total += m.tiles.size();
    check(total == rig.pub.tiles() && rig.sink.got.size() == (rig.pub.tiles() + 6) / 7, "every tile, in parts of 7", static_cast<double>(total), static_cast<double>(rig.pub.tiles()));
    rig.sink.got.clear();
    check(!rig.poll(), "and the next one a period later");
    // 5. requests
    rig.boot += 1500000000LL;
    check(rig.ask({0xff, 0xff}, &late) == MapAnswer::kBadRequest, "a request that is not one is not answered");
    check(rig.ask({0x12, 5, 'o', 't', 'h', 'e', 'r'}, &late) == MapAnswer::kOtherMap, "another map's id is not answered");
    check(rig.ask({0x1a, 4, 's', 'e', 'e', 'n'}, &late) == MapAnswer::kNoSuchLayer, "layers that are not there are not answered");
    {
      Consumer saved_asker;
      check(rig.ask({0x22, 3, 'l', 'a', 'b'}, &saved_asker) == MapAnswer::kSavedMap && saved_asker.got.empty() && rig.pub.stats().refused_saved == 1,
            "a request for a saved map is never answered with the live map (rs-savedmap reads it from its files)");
    }
    Consumer asker;
    check(rig.ask({0x12, 8, 'm', 'a', 'p', '-', 't', 'e', 's', 't'}, &asker) == MapAnswer::kAnswered, "the map's own id is answered");
    check(asker.revision == 9 && asker.tiles == rig.sink.tiles && !asker.needs_full, "the answer is the whole map as the consumer holds it");
    check(rig.ask({}, &asker) == MapAnswer::kThrottled, "a second request within a second is not answered");
    rig.boot += 1100000000LL;
    check(rig.ask({}, &asker) == MapAnswer::kAnswered, "...but one a second later is");
    // a late joiner's answer takes the next incremental without a gap
    rig.batch({grid_of(1, 1, 200)[0]}, 20);
    rig.poll();
    check(rig.sink.revision == 20, "the next incremental follows");
    Consumer asker2;
    rig.boot += 2000000000LL;
    check(rig.ask({}, &asker2) == MapAnswer::kAnswered && asker2.revision == 20 && asker2.tiles == rig.sink.tiles, "an answer made after a batch holds it");
  }
  // 6. a mirror that is full refuses a new tile (counted), the rest goes on
  {
    Rig rig(4);
    rig.batch(grid_of(3, 2), 3);
    rig.poll();
    check(rig.pub.stats().tiles_refused == 2 && rig.pub.tiles() == 4, "a mirror of 4 tiles refuses the 5th and 6th", static_cast<double>(rig.pub.stats().tiles_refused), 2);
  }
  // 7. nothing allocates in poll and answer
  {
    Rig rig;
    rig.batch(grid_of(4, 3), 5);
    std::vector<unsigned char> sink_buf;
    sink_buf.reserve(1 << 16);
    std::size_t sent = 0;
    g_allocs = 0;
    g_count = true;
    rig.pub.poll(rig.ring, [&](const unsigned char*, std::size_t n) { sent += n; return true; }, true, rig.boot, rig.wall);
    rig.pub.answer(nullptr, 0, [&](const unsigned char*, std::size_t n) { sent += n; return true; }, true, rig.boot + 5000000000LL, rig.wall);
    g_count = false;
    check(g_allocs == 0, "poll and answer allocate nothing", static_cast<double>(g_allocs), 0);
    check(sent > 0, "...and sent something");
  }
}

// ---- the worker ----

constexpr double kPi = 3.14159265358979323846;

double wall_range_cm(double d, double sx, double axis) {
  const double half = 30.0 * kPi / 180.0;
  double best = 1e9;
  for (int k = -30; k <= 30; ++k) {
    const double a = axis + k * half / 30.0;
    const double c = std::cos(a);
    if (c <= 1e-6) continue;
    best = std::min(best, (d - sx) / c);
  }
  return best > 3.7 ? 373.0 : std::round(best * 100.0);
}

MapConfig plain_cfg() {
  MapConfig c;
  c.head_ahead_m = 0;
  c.sonar_ahead_m = 0;
  c.axis_offset_deg = 0;
  c.pan_lag_ns = 0;
  return c;
}

// Pushes the events of a sweep across a wall at x = d, from (sx, 0): poses every 66 ms, States every 50 ms, pan from -60 to +60.
void push_sweep(MapWorker* w, std::int64_t* t, double secs, double sx, double wall_x) {
  const std::int64_t t0 = *t, end = *t + static_cast<std::int64_t>(secs * 1e9);
  std::int64_t ns = t0, np = t0;
  while (ns < end || np < end) {
    if (ns <= np && ns < end) {
      const double ts = static_cast<double>(ns - t0) * 1e-9;
      const double pan = -60.0 + 120.0 * std::min(1.0, ts / (secs * 0.9));
      MapEvent* e = w->events().claim();
      e->t_ns = ns;
      e->is_pose = false;
      e->have_pan = true;
      e->pan_deg = static_cast<float>(pan);
      e->have_range = true;
      e->range_cm = static_cast<float>(wall_range_cm(wall_x, sx, pan * kPi / 180.0));
      w->events().publish();
      ns += 50000000;
    } else if (np < end) {
      MapEvent* e = w->events().claim();
      e->t_ns = np;
      e->is_pose = true;
      e->pose = PoseIn();
      e->pose.t_ns = np;
      e->pose.valid = true;
      e->pose.x = sx;
      e->pose.var_x = e->pose.var_y = e->pose.var_h = 1e-8;
      w->events().publish();
      np += 66000000;
    } else {
      break;
    }
  }
  *t = end;
}

void test_worker() {
  const std::int64_t period = 1000000000;
  MapWorker w(plain_cfg(), 4096, period);
  MapPublisher pub("map-test", 256);
  Consumer cons;
  const auto put = [&](const unsigned char* d, std::size_t n) { cons.on_message(d, n); return true; };
  std::int64_t t = 1000000000;
  const std::int64_t wall0 = 1796000000000000000LL;
  push_sweep(&w, &t, 3.0, 0.0, 1.0);
  g_allocs = 0;
  g_count = true;
  bool any = w.step(t, true);
  g_count = false;
  check(any, "the worker took the events");
  check(g_allocs == 0, "step() allocates nothing (events in, a batch out)", static_cast<double>(g_allocs), 0);
  check(w.stats().batches == 1 && w.stats().batch_tiles > 0, "the first batch went out at once", static_cast<double>(w.stats().batches), 1);
  check(w.mapper().stats().used > 20, "the mapper used the readings", static_cast<double>(w.mapper().stats().used), 20);
  // a second step within the period makes no second batch, even with more events
  push_sweep(&w, &t, 0.5, 0.0, 1.0);
  w.step(t, true);
  check(w.stats().batches == 1, "at most one batch a period", static_cast<double>(w.stats().batches), 1);
  check(pub.poll(w.tiles(), put, true, t, wall0), "the publisher took the batch");
  check(cons.revision > 0 && cons.revision == w.mapper().published_revision(), "the consumer holds the first batch's revision", static_cast<double>(cons.revision),
        static_cast<double>(w.mapper().published_revision()));
  // the period is up: the second batch goes out as an incremental based on the first
  const std::uint64_t first_rev = cons.revision;
  w.step(t + period, true);
  check(w.stats().batches == 2, "the next batch after the period", static_cast<double>(w.stats().batches), 2);
  pub.poll(w.tiles(), put, true, t + period, wall0 + period);
  check(cons.revision == w.mapper().published_revision() && cons.revision > first_rev, "the consumer is at the batch's revision", static_cast<double>(cons.revision),
        static_cast<double>(w.mapper().published_revision()));
  check(!cons.needs_full, "no gap");
  // what the consumer rebuilt is the grid, cell for cell
  std::size_t tiles = 0, mismatched = 0;
  w.mapper().grid().for_each_changed_since(0, [&](int tx, int ty, const std::int8_t* cells) {
    ++tiles;
    const auto it = cons.tiles.find({tx, ty});
    if (it == cons.tiles.end() || std::memcmp(it->second.data(), cells, kMapTileCells) != 0) ++mismatched;
  });
  check(tiles == cons.tiles.size() && mismatched == 0, "the consumer's map is the mapper's grid", static_cast<double>(mismatched), 0);
  // no room in the ring (the bus thread is not taking batches): the batch is deferred, counted, and the mapper goes on
  MapWorker w2(plain_cfg(), 4096, period);
  std::int64_t t2 = 1000000000;
  push_sweep(&w2, &t2, 3.0, 0.0, 1.0);
  w2.step(t2, true);
  const std::uint64_t b1 = w2.stats().batches;
  // fill the ring (nobody takes the batch), then ask for another: it is deferred for want of room
  push_sweep(&w2, &t2, 3.0, 0.4, 1.0);
  std::size_t free_slots = w2.tiles().capacity() - w2.tiles().size();
  while (free_slots > 1) {
    MapTileMsg* m = w2.tiles().claim();
    m->kind = MapTileMsg::kTile;
    w2.tiles().publish();
    --free_slots;
  }
  w2.step(t2 + period, true);
  check(w2.stats().batches == b1 && w2.stats().deferred >= 1, "a batch is deferred when the ring has no room", static_cast<double>(w2.stats().deferred), 1);
  check(w2.stats().tile_drops == 0, "and no tile is ever lost", static_cast<double>(w2.stats().tile_drops), 0);
  // finish: the last batch goes out
  MapWorker w3(plain_cfg(), 4096, period);
  std::int64_t t3 = 1000000000;
  push_sweep(&w3, &t3, 3.0, 0.0, 1.0);
  w3.finish(t3, true);
  check(w3.stats().batches == 1 && w3.mapper().grid().revision() == w3.mapper().published_revision(), "finish() publishes what is left");
}

// The surface and stuck layers on the bus (docs/2026-12-07-layers-on-the-bus.md): the worker publishes them with the mapper's own batch rule, the
// publisher converts the saved byte to the wire's, one revision counter serves every layer, a request can name layers, and nothing allocates.
PoseIn lane_pose(std::int64_t t_ns, double x, double gain) {
  PoseIn p;
  p.t_ns = t_ns;
  p.valid = true;
  p.x = x;
  p.v = 0.1;
  p.driven = true;
  p.gain_l = p.gain_r = gain;
  p.sigma_gain = 0.01;
  p.var_h = 1e-4;
  return p;
}

void test_layers() {
  const std::int64_t period = 1000000000;
  MapConfig cfg = plain_cfg();
  MapWorker w(cfg, 4096, period);
  MapPublisher pub("map-test", cfg.max_tiles, 60000000000LL, cfg.cell_m);
  pub.set_layers(kAllLayers, cfg.gain_lo, cfg.gain_hi);
  MapConsumer cons;
  const auto put = [&](const unsigned char* d, std::size_t n) { cons.on_message(d, n); return true; };
  Mapper* mp = w.mapper_for_feed();
  std::int64_t t = 1000000000;
  const std::int64_t wall0 = 1796000000000000000LL;
  // a drive at gain 0.12 over x 0..1, and a stuck mark ahead of it: both layers have tiles, occupancy has none
  for (int k = 0; k <= 50; ++k) mp->on_pose(lane_pose(t += 66000000, 0.02 * k, 0.12));
  mp->mark_stuck(1.0, 0.0, 0.0);
  w.step(t, true);
  check(w.stats().batches == 1, "the layers' change makes a batch although occupancy has no tile", static_cast<double>(w.stats().batches), 1);
  check(pub.poll(w.tiles(), put, true, t, wall0), "the publisher sent it");
  check(cons.got.size() == 1 && cons.got[0].full && cons.got[0].base_revision == 0, "the first message is a full map");
  if (cons.got.size() == 1) {
    const DecodedMap& g = cons.got[0];
    check(g.layers.size() == 4 && g.layers[0].name == "occupancy" && g.layers[1].name == "surface_gain" && g.layers[2].name == "stuck" &&
              g.layers[3].name == "off_limits", "a full map describes all four layers");
    if (g.layers.size() == 4) {
      check(g.layers[3].type == 2 && g.layers[3].scale == 1.0f && g.layers[3].unit.empty() && g.layers[3].unknown_raw == 0, "off_limits: uint8, 1, no unit");
      check(g.layers[0].type == 1 && g.layers[0].scale == 0.1f && g.layers[0].unit == "log-odds", "occupancy: int8, 0.1, log-odds");
      check(g.layers[1].type == 2 && g.layers[1].scale == 0.01f && g.layers[1].unit == "m/s/V", "surface_gain: uint8, 0.01, m/s/V");
      check(g.layers[2].type == 2 && g.layers[2].scale == 1.0f && g.layers[2].unit.empty(), "stuck: uint8, 1, no unit");
    }
    check(g.revision == w.mapper().published_revision() && g.revision == w.mapper().map_revision(), "the revision is the map's, all layers", static_cast<double>(g.revision),
          static_cast<double>(w.mapper().map_revision()));
  }
  check(cons.tiles.empty() && !cons.layer_tiles.empty(), "no occupancy tile, tiles of the other layers");
  // the surface bytes: the saved byte as gain / 0.01 (0.12 m/s/V is 12), the stuck bytes as 1
  const TileGrid* sf = mp->surface_grid();
  const TileGrid* sk = mp->stuck_grid();
  std::size_t surf_cells = 0, surf_bad = 0, stuck_cells = 0, stuck_bad = 0;
  sf->for_each_tile([&](int tx, int ty, const std::int8_t* cells) {
    const auto it = cons.layer_tiles.find({"surface_gain", {tx, ty}});
    if (it == cons.layer_tiles.end()) {
      ++surf_bad;
      return;
    }
    for (std::size_t i = 0; i < kMapTileCells; ++i) {
      if (cells[i] > 0) ++surf_cells;
      const int want = cells[i] > 0 ? static_cast<int>(std::lround((static_cast<double>(cfg.gain_lo) + (cells[i] - 1) / 126.0 * static_cast<double>(cfg.gain_hi - cfg.gain_lo)) / 0.01)) : 0;
      if (static_cast<int>(static_cast<std::uint8_t>(it->second[i])) != want) ++surf_bad;
    }
  });
  sk->for_each_tile([&](int tx, int ty, const std::int8_t* cells) {
    const auto it = cons.layer_tiles.find({"stuck", {tx, ty}});
    if (it == cons.layer_tiles.end()) {
      ++stuck_bad;
      return;
    }
    for (std::size_t i = 0; i < kMapTileCells; ++i) {
      if (cells[i] > 0) ++stuck_cells;
      if (it->second[i] != (cells[i] > 0 ? 1 : 0)) ++stuck_bad;
    }
  });
  check(surf_cells > 50 && surf_bad == 0, "the surface tiles carry gain / 0.01 for every known cell", static_cast<double>(surf_cells), 50);
  check(stuck_cells > 0 && stuck_bad == 0, "the stuck tiles carry 1 for every mark", static_cast<double>(stuck_bad), 0);
  {  // the gain 0.12 is byte 1 + 0.10/0.18 * 126 = 71 in the grid and 12 on the wire
    const int c0 = TileGrid::cell_of(0.5f, cfg.cell_m), cy0 = TileGrid::cell_of(0.0f, cfg.cell_m);
    const auto it = cons.layer_tiles.find({"surface_gain", {TileGrid::tile_of(c0), TileGrid::tile_of(cy0)}});
    check(it != cons.layer_tiles.end() && it->second[static_cast<std::size_t>(TileGrid::in_tile(cy0)) * 64 + static_cast<std::size_t>(TileGrid::in_tile(c0))] == 12,
          "a cell at gain 0.12 is 12 on the wire");
  }
  // one more second: only the surface changes (a further healthy stretch): an incremental of one layer, base = the last revision
  const std::uint64_t rev1 = cons.revision;
  cons.got.clear();
  for (int k = 0; k <= 10; ++k) mp->on_pose(lane_pose(t += 66000000, 0.5 + 0.02 * k, 0.08));
  w.step(t + period, true);
  pub.poll(w.tiles(), put, true, t + period, wall0 + period);
  check(cons.got.size() == 1 && !cons.got[0].full && cons.got[0].base_revision == rev1 && cons.got[0].revision > rev1, "an incremental follows the last revision, no gap");
  if (cons.got.size() == 1) {
    bool only_surface = !cons.got[0].tiles.empty();
    for (const DecodedTile& dt : cons.got[0].tiles) only_surface = only_surface && dt.layer == "surface_gain";
    check(only_surface, "it carries surface tiles only (the layers that changed)");
    check(cons.got[0].layers.size() == 1 && cons.got[0].layers[0].name == "surface_gain", "and describes the layers it uses");
  }
  check(!cons.needs_full, "the consumer saw no gap");
  // requests: the layers named are the ones in the answer; "seen" is not a layer here
  {
    std::vector<unsigned char> req = {0x1a, 5, 's', 't', 'u', 'c', 'k'};
    MapConsumer a;
    check(pub.answer(req.data(), req.size(), [&](const unsigned char* d, std::size_t n) { a.on_message(d, n); return true; }, true, t + 3 * period, wall0 + 3 * period) ==
              MapAnswer::kAnswered,
          "a request for stuck is answered");
    bool only_stuck = !a.layer_tiles.empty() && a.tiles.empty();
    for (const auto& kv : a.layer_tiles) only_stuck = only_stuck && kv.first.first == "stuck";
    check(only_stuck && a.got.size() == 1 && a.got[0].layers.size() == 1 && a.got[0].full, "...with the stuck layer's tiles only");
    std::vector<unsigned char> both = {0x1a, 12, 's', 'u', 'r', 'f', 'a', 'c', 'e', '_', 'g', 'a', 'i', 'n', 0x1a, 5, 's', 't', 'u', 'c', 'k'};
    MapConsumer b;
    check(pub.answer(both.data(), both.size(), [&](const unsigned char* d, std::size_t n) { b.on_message(d, n); return true; }, true, t + 5 * period, wall0 + 5 * period) ==
              MapAnswer::kAnswered,
          "a request for both layers is answered");
    check(b.tiles.empty() && b.layer_tiles.size() == cons.layer_tiles.size(), "...with both layers' tiles", static_cast<double>(b.layer_tiles.size()),
          static_cast<double>(cons.layer_tiles.size()));
    MapConsumer all;
    check(pub.answer(nullptr, 0, [&](const unsigned char* d, std::size_t n) { all.on_message(d, n); return true; }, true, t + 7 * period, wall0 + 7 * period) == MapAnswer::kAnswered &&
              all.layer_tiles == cons.layer_tiles && all.tiles == cons.tiles && all.revision == cons.revision,
          "an empty request answers with every layer, equal to what the listener holds");
    std::vector<unsigned char> seen = {0x1a, 4, 's', 'e', 'e', 'n'};
    check(pub.answer(seen.data(), seen.size(), [&](const unsigned char*, std::size_t) { return true; }, true, t + 9 * period, wall0 + 9 * period) == MapAnswer::kNoSuchLayer,
          "a request for a layer there is not is not answered");
    MapPublisher occ_only("map-test", cfg.max_tiles, 60000000000LL, cfg.cell_m);  // a robot without the layers refuses them
    std::vector<unsigned char> sg = {0x1a, 12, 's', 'u', 'r', 'f', 'a', 'c', 'e', '_', 'g', 'a', 'i', 'n'};
    check(occ_only.answer(sg.data(), sg.size(), [&](const unsigned char*, std::size_t) { return true; }, true, t, wall0) == MapAnswer::kNoSuchLayer, "...and so is a layer this map does not have");
  }
  // the largest full message with the three layer specs: 7 tiles, a 64-byte id
  {
    std::vector<std::int8_t> c(kMapTileCells, 100);
    TileView v[kTilesPerPart];
    for (std::size_t i = 0; i < kTilesPerPart; ++i) {
      v[i].tx = -1000000 * static_cast<int>(i);
      v[i].ty = 1000000 * static_cast<int>(i);
      v[i].cells = c.data();
      v[i].layer = static_cast<int>(i % 3);
    }
    MapStamp st;
    const std::string id(kMaxMapIdBytes, 'm');
    st.map_id = id.c_str();
    st.full = true;
    st.layer_mask = kAllLayers;
    st.revision = st.seq = st.source_time_ns = st.stamp_ns = 18446744073709551615ULL;
    std::vector<unsigned char> buf(kMaxMapMessageBytes);
    const std::size_t n = encode_map_tiles(st, v, kTilesPerPart, buf.data(), buf.size());
    check(n > 0 && n < kMaxMapMessageBytes, "7 tiles and three layer specs fit 32 KiB", static_cast<double>(n), static_cast<double>(kMaxMapMessageBytes));
    std::printf("largest layered message: %zu bytes (7 tiles, 3 layer specs, 64-byte id)\n", n);
  }
  // nothing allocates when the layers are published and put on the bus
  {
    MapWorker w2(cfg, 4096, period);
    MapPublisher pub2("map-test", cfg.max_tiles, 60000000000LL, cfg.cell_m);
    pub2.set_layers(kAllLayers, cfg.gain_lo, cfg.gain_hi);
    Mapper* m2 = w2.mapper_for_feed();
    std::int64_t t2 = 1000000000;
    for (int k = 0; k <= 50; ++k) m2->on_pose(lane_pose(t2 += 66000000, 0.02 * k, 0.12));
    m2->mark_stuck(1.0, 0.0, 0.0);
    g_allocs = 0;
    g_count = true;
    w2.step(t2, true);
    pub2.poll(w2.tiles(), [&](const unsigned char*, std::size_t) { return true; }, true, t2, wall0);
    g_count = false;
    check(g_allocs == 0, "publishing the layers allocates nothing", static_cast<double>(g_allocs), 0);
  }
}

// The three threads as they run in roverslam: events in (rs-core's part), the worker (rs-map), the publisher (rs-bus).
void test_threads() {
  MapWorker w(plain_cfg(), 8192, 5000000);
  MapPublisher pub("map-threads", 256);
  MapConsumer cons;
  std::atomic<bool> producing{true}, mapping{true};
  std::thread map_thread([&] {
    for (;;) {
      const bool done = !producing.load(std::memory_order_acquire);
      const bool any = w.step(boot_ns(), true);
      if (done && !any) break;
      if (!any) std::this_thread::sleep_for(std::chrono::microseconds(200));
    }
    w.finish(boot_ns(), true);
    mapping.store(false, std::memory_order_release);
  });
  std::thread bus_thread([&] {
    const auto put = [&](const unsigned char* d, std::size_t n) { cons.on_message(d, n); return true; };
    for (;;) {
      const bool stopping = !mapping.load(std::memory_order_acquire);
      pub.poll(w.tiles(), put, true, 1000000000, 1796000000000000000LL);
      if (stopping) break;
      std::this_thread::sleep_for(std::chrono::microseconds(200));
    }
  });
  // the producer: a wall seen from three places, the events as fast as the ring takes them
  std::int64_t t = 1000000000;
  for (int k = 0; k < 6; ++k) {
    SpscRing<MapEvent>& ring = w.events();
    const double sx = 0.2 * k;
    const std::int64_t t0 = t;
    std::int64_t ns = t, np = t;
    const std::int64_t end = t + 3000000000LL;
    while (ns < end || np < end) {
      MapEvent* e = nullptr;
      while ((e = ring.claim()) == nullptr) std::this_thread::sleep_for(std::chrono::microseconds(100));  // a test must not drop what it compares
      if (ns <= np && ns < end) {
        const double pan = -60.0 + 120.0 * std::min(1.0, static_cast<double>(ns - t0) * 1e-9 / 2.7);
        e->t_ns = ns;
        e->is_pose = false;
        e->have_pan = e->have_range = true;
        e->pan_deg = static_cast<float>(pan);
        e->range_cm = static_cast<float>(wall_range_cm(1.0 + 0.1 * k, sx, pan * kPi / 180.0));
        ns += 50000000;
      } else if (np < end) {
        e->t_ns = np;
        e->is_pose = true;
        e->pose = PoseIn();
        e->pose.t_ns = np;
        e->pose.valid = true;
        e->pose.x = sx;
        e->pose.var_x = e->pose.var_y = e->pose.var_h = 1e-8;
        np += 66000000;
      } else {
        e->t_ns = ns;  // nothing left of this leg: a harmless late State without a range
        e->is_pose = false;
        e->have_pan = false;
        e->have_range = false;
        ns = end;
      }
      ring.publish();
      std::this_thread::sleep_for(std::chrono::microseconds(100));  // events come over time, so batches do
    }
    t = end;
  }
  producing.store(false, std::memory_order_release);
  map_thread.join();
  bus_thread.join();
  check(w.events().dropped() == 0 && w.stats().tile_drops == 0, "nothing dropped between three threads");
  check(w.stats().batches > 2, "several batches", static_cast<double>(w.stats().batches), 2);
  check(cons.problems.empty() && !cons.needs_full, "the consumer saw no gap and no bad message");
  std::size_t tiles = 0, bad = 0;
  w.mapper().grid().for_each_changed_since(0, [&](int tx, int ty, const std::int8_t* cells) {
    ++tiles;
    const auto it = cons.tiles.find({tx, ty});
    if (it == cons.tiles.end() || std::memcmp(it->second.data(), cells, kMapTileCells) != 0) ++bad;
  });
  check(tiles > 0 && tiles == cons.tiles.size() && bad == 0, "the consumer's map is the grid, cell for cell", static_cast<double>(bad), 0);
  std::printf("threads: %llu events, %llu used, %zu tiles, %llu batches, %llu messages\n", static_cast<unsigned long long>(w.stats().events),
              static_cast<unsigned long long>(w.mapper().stats().used), tiles, static_cast<unsigned long long>(w.stats().batches),
              static_cast<unsigned long long>(pub.stats().messages));
}

}  // namespace

// The off-limits layer (Mapper::set_off_limits): 1 in each cell a rectangle covers (OffLimits::for_each_cell at the map's cell size) over
// the tiles the occupancy layer has, sent as a new revision of the map when the list changes, and cleared when it is emptied.
void test_off_limits_layer() {
  const std::int64_t period = 1000000000;
  MapConfig cfg = plain_cfg();
  MapWorker w(cfg, 4096, period);
  MapPublisher pub("map-test", cfg.max_tiles, 60000000000LL, cfg.cell_m);
  pub.set_layers(kAllLayers, cfg.gain_lo, cfg.gain_hi);
  MapConsumer cons;
  const auto put = [&](const unsigned char* d, std::size_t n) { cons.on_message(d, n); return true; };
  std::int64_t t = 1000000000;
  const std::int64_t wall0 = 1796000000000000000LL;
  push_sweep(&w, &t, 3.0, 0.0, 1.0);
  w.step(t, true);
  pub.poll(w.tiles(), put, true, t, wall0);
  const auto ones = [&]() {
    std::size_t n = 0;
    for (const auto& kv : cons.layer_tiles)
      if (kv.first.first == "off_limits")
        for (std::size_t i = 0; i < kMapTileCells; ++i) n += kv.second[i] == 1 ? 1 : 0;
    return n;
  };
  const auto off_tiles = [&]() {
    std::size_t n = 0;
    for (const auto& kv : cons.layer_tiles) n += kv.first.first == "off_limits" ? 1 : 0;
    return n;
  };
  check(!cons.tiles.empty() && off_tiles() == 0, "a map and no off-limits list: no off_limits tile");
  // a rectangle across two of the occupancy layer's tiles, and one far beyond them (no tile is made for it)
  OffLimits list;
  list.add(0.12, -0.31, 0.5, 0.21);
  list.add(40, 40, 41, 41);
  const std::uint64_t rev0 = cons.revision;
  cons.got.clear();
  w.set_off_limits(list);
  w.step(t += period, true);
  pub.poll(w.tiles(), put, true, t, wall0 + period);
  std::size_t want = 0, bad = 0;
  OffLimits::for_each_cell(list.at(0), static_cast<double>(cfg.cell_m), [&](int cx, int cy) {
    ++want;
    const auto it = cons.layer_tiles.find({"off_limits", {TileGrid::tile_of(cx), TileGrid::tile_of(cy)}});
    if (it == cons.layer_tiles.end() || it->second[static_cast<std::size_t>(TileGrid::in_tile(cy)) * 64 + static_cast<std::size_t>(TileGrid::in_tile(cx))] != 1) ++bad;
  });
  check(cons.got.size() == 1 && !cons.got[0].full && cons.got[0].base_revision == rev0 && cons.got[0].revision > rev0, "a new list: an incremental revision");
  check(cons.got.size() == 1 && !cons.got[0].tiles.empty() &&
            std::all_of(cons.got[0].tiles.begin(), cons.got[0].tiles.end(), [](const DecodedTile& d) { return d.layer == "off_limits"; }),
        "... holding only off_limits tiles");
  check(want == 8 * 10 && bad == 0 && ones() == want, "every covered cell is 1 on the wire, and no other", static_cast<double>(ones()), static_cast<double>(want));
  check(off_tiles() == 2, "tiles only where the occupancy layer has them", static_cast<double>(off_tiles()), 2);
  check(cons.revision == w.mapper().map_revision(), "the revision is the map's");
  // the same list again: nothing changes, nothing is sent
  cons.got.clear();
  w.set_off_limits(list);
  w.step(t += period, true);
  pub.poll(w.tiles(), put, true, t, wall0 + 2 * period);
  check(cons.got.empty(), "the same list again: no new revision");
  // the list emptied: the tiles go to 0
  w.set_off_limits(OffLimits());
  w.step(t += period, true);
  pub.poll(w.tiles(), put, true, t, wall0 + 3 * period);
  check(cons.got.size() == 1 && off_tiles() == 2 && ones() == 0, "the list emptied: its tiles are all 0", static_cast<double>(ones()), 0);
  // a full answer carries the layer (the request names it)
  cons.got.clear();
  w.set_off_limits(list);
  w.step(t += period, true);
  pub.poll(w.tiles(), put, true, t, wall0 + 4 * period);
  unsigned char req[64];
  pb_out::Writer rw(req, sizeof req);
  rw.string_field(3, "off_limits", 10);
  MapConsumer late;
  const auto reply = [&](const unsigned char* d, std::size_t n) { late.on_message(d, n); return true; };
  const MapAnswer a = pub.answer(req, rw.size(), reply, true, t + 2 * period, wall0 + 5 * period);
  std::size_t late_ones = 0;
  for (const auto& kv : late.layer_tiles)
    for (std::size_t i = 0; i < kMapTileCells; ++i) late_ones += kv.first.first == "off_limits" && kv.second[i] == 1 ? 1 : 0;
  check(a == MapAnswer::kAnswered && late_ones == want && late.tiles.empty(), "a request for the off_limits layer: its cells", static_cast<double>(late_ones), static_cast<double>(want));
}

// ---- a saved map on request (saved_map_answer.hpp, rover-bot#164) ----

std::string temp_root() {
  const char* base = std::getenv("TMPDIR");
  if (base == nullptr || *base == '\0') base = "/tmp";
  std::string t = std::string(base) + "/rover-savedmap-XXXXXX";
  std::vector<char> buf(t.begin(), t.end());
  buf.push_back('\0');
  if (mkdtemp(buf.data()) == nullptr) std::exit(1);
  return buf.data();
}

// Removes what this test wrote under root (flat directories of files, two levels: <id>/rev-N, <id>/objects), then root.
void remove_tree(const std::string& dir, int depth = 0) {
  if (DIR* d = ::opendir(dir.c_str())) {
    std::vector<std::string> names;
    while (const dirent* e = ::readdir(d)) {
      const std::string n = e->d_name;
      if (n != "." && n != "..") names.push_back(n);
    }
    ::closedir(d);
    for (const std::string& n : names) {
      const std::string p = dir + "/" + n;
      if (depth < 3 && map_dir_detail::is_dir(p)) remove_tree(p, depth + 1);
      else ::unlink(p.c_str());
    }
  }
  ::rmdir(dir.c_str());
}

// A saved map of w x h tiles (tile k's cell i is (i * (k + 1) + seed) mod 200 - 100), named `name` (nullptr: unnamed), saved at `wall`.
TileGrid* save_map(const std::string& root, const char* id, const char* name, int w, int h, unsigned seed, std::int64_t wall) {
  MapDir md(root, id);
  std::uint64_t next = 0;
  check(md.open(&next), md.error().c_str());
  auto* g = new TileGrid(0.05f, 64);
  int k = 0;
  for (int ty = 0; ty < h; ++ty)
    for (int tx = 0; tx < w; ++tx, ++k) {
      g->begin_revision();
      std::int8_t* c = g->tile_cells(tx - w / 2, ty - 1);
      for (std::size_t i = 0; i < TileGrid::kTileCells; ++i)
        c[i] = static_cast<std::int8_t>(static_cast<int>((i * static_cast<std::size_t>(k + 1) + seed) % 200) - 100);
      g->mark_changed(tx - w / 2, ty - 1);
    }
  RevisionInfo info;
  info.seq = next;
  info.map_revision = g->revision();
  info.saved_wall_ns = wall;
  info.cell_m = 0.05f;
  std::vector<MapStore::TileRef> refs;
  g->for_each_tile([&](int tx, int ty, const std::int8_t* c) { refs.push_back(MapStore::TileRef{tx, ty, g->tile_revision(tx, ty), c}); });
  check(md.commit(&info, refs.data(), refs.size()), md.error().c_str());
  if (name != nullptr) {
    std::string err;
    check(map_dir_detail::atomic_write(md.path() + "/name", name, std::strlen(name), &err), err.c_str());
  }
  return g;
}

MapRequest request_for(const std::string& name, const std::vector<std::string>& layers = {}) {
  std::vector<unsigned char> b;
  for (const std::string& l : layers) {
    b.push_back(0x1a);
    b.push_back(static_cast<unsigned char>(l.size()));
    b.insert(b.end(), l.begin(), l.end());
  }
  b.push_back(0x22);
  if (name.size() < 128) {
    b.push_back(static_cast<unsigned char>(name.size()));
  } else {
    b.push_back(static_cast<unsigned char>(0x80 | (name.size() & 0x7f)));
    b.push_back(static_cast<unsigned char>(name.size() >> 7));
  }
  b.insert(b.end(), name.begin(), name.end());
  MapRequest r;
  check(decode_map_request(b.data(), b.size(), &r), "the test's request decodes");
  return r;
}

void test_saved_map_answer() {
  const std::string root = temp_root();
  std::unique_ptr<TileGrid> older(save_map(root, "map-old", "lab", 2, 1, 3, 1000));
  std::unique_ptr<TileGrid> lab(save_map(root, "map-lab", "lab", 4, 3, 7, 3000));  // the newer of the name: the one a load takes
  std::unique_ptr<TileGrid> empty(save_map(root, "map-empty", "nothing yet", 0, 0, 0, 2000));
  std::unique_ptr<TileGrid> unnamed(save_map(root, "map-anon", nullptr, 1, 1, 1, 4000));
  std::uint64_t seq = 0;
  {
    Consumer c;
    const SavedMapAnswer a = answer_saved_map(root, request_for("lab"), [&](const unsigned char* d, std::size_t n) {
      c.on_message(d, n);
      return true;
    }, true, 1796000000000000000LL, &seq);
    check(a.answered && a.why.empty() && a.map_id == "map-lab" && a.tiles == 12 && a.messages == 2, ("a saved map is answered: " + a.why).c_str(),
          static_cast<double>(a.messages), 2);
    check(c.map_id == "map-lab" && c.revision == lab->revision() && !c.needs_full, "... with its id and its saved revision, the newer of the name");
    bool parts_ok = c.got.size() == 2;
    for (std::size_t i = 0; i < c.got.size(); ++i) {
      const DecodedMap& m = c.got[i];
      parts_ok = parts_ok && m.full && m.base_revision == 0 && m.part == i + 1 && m.parts == 2 && m.tiles.size() <= kTilesPerPart && m.saved_map == "lab" &&
                 m.stamp_ns == 3000 && m.layers.size() == 1 && m.layers[0].name == "occupancy" && m.cell_m == 0.05f && m.seq == i + 1;
    }
    check(parts_ok, "... as full parts of at most 7 tiles, each carrying the name, the save's time and the occupancy layer alone");
    std::size_t same = 0;
    lab->for_each_tile([&](int tx, int ty, const std::int8_t* cells) {
      const auto it = c.tiles.find({tx, ty});
      if (it != c.tiles.end() && it->second.size() == TileGrid::kTileCells && std::memcmp(it->second.data(), cells, TileGrid::kTileCells) == 0) ++same;
    });
    check(same == 12 && c.tiles.size() == 12, "... cell for cell the saved grid", static_cast<double>(same), 12);
  }
  {
    Consumer c;
    const SavedMapAnswer a = answer_saved_map(root, request_for("nothing yet", {"occupancy", "stuck"}), [&](const unsigned char* d, std::size_t n) {
      c.on_message(d, n);
      return true;
    }, false, 5, &seq);
    check(a.answered && a.tiles == 0 && c.got.size() == 1 && c.got[0].tiles.empty() && c.got[0].full && c.got[0].saved_map == "nothing yet",
          "a saved map with no tile: one full message with none");
  }
  const auto refused = [&](const MapRequest& r, const std::string& r_root, const char* what) {
    int sent = 0;
    const SavedMapAnswer a = answer_saved_map(r_root, r, [&](const unsigned char*, std::size_t) {
      ++sent;
      return true;
    }, true, 5, &seq);
    check(!a.answered && sent == 0 && !a.why.empty(), (std::string(what) + ": " + a.why).c_str());
  };
  refused(request_for("hall"), root, "a name no saved map has is not answered");
  refused(request_for("map-anon"), root, "a map's id is not its name");
  refused(request_for(std::string(257, 'n')), root, "a name longer than any is not answered");
  refused(request_for("lab", {"stuck"}), root, "layers without occupancy are not answered");
  refused(request_for("lab"), "", "no maps' directory: not answered");
  refused(request_for("lab"), root + "/nowhere", "a maps' directory that is not there: not answered");
  {
    int calls = 0;
    const SavedMapAnswer a = answer_saved_map(root, request_for("lab"), [&](const unsigned char*, std::size_t) { return ++calls != 1; }, true, 5, &seq);
    check(!a.answered && calls == 2 && a.why.find("could not be sent") != std::string::npos, "a part that could not be sent: said so, the rest still sent");
  }
  {
    const std::string evil = "lab\nroverslam: fake line\x1b[2J\\";
    const SavedMapAnswer a = answer_saved_map(root, request_for(evil), [](const unsigned char*, std::size_t) { return true; }, true, 5, &seq);
    check(a.why.find('\n') == std::string::npos && a.why.find("fake") == std::string::npos, "a refusal's words never repeat the name asked for");
    const std::string logged = saved_map_log_name(evil.data(), evil.size());
    check(logged == "lab\\x0aroverslam: fake line\\x1b[2J\\x5c", ("control characters and the backslash escaped: " + logged).c_str());
    const std::string kok = "k\xc3\xb6k";   // "kök": 4 bytes, the ö two
    check(saved_map_log_name(kok.data(), kok.size(), 2) == "k..." && saved_map_log_name(kok.data(), kok.size(), 3) == "k\xc3\xb6..." &&
              saved_map_log_name(kok.data(), kok.size(), 4) == kok,
          "the log's name is cut where a UTF-8 character begins, never inside one");
  }
  remove_tree(root);
}

// "sm <name hex> <message hex>" per message of the answers for two saved maps, a name with characters beyond ASCII among them.
int emit_saved() {
  const std::string root = temp_root();
  std::unique_ptr<TileGrid> a(save_map(root, "map-20261217-010000", "kök lab", 3, 3, 11, 1796000000123456789LL));
  std::unique_ptr<TileGrid> b(save_map(root, "map-20261217-020000", "empty", 0, 0, 0, 1796000000223456789LL));
  std::uint64_t seq = 100;
  for (const char* name : {"kök lab", "empty"}) {
    std::string nh;
    for (const char* p = name; *p != '\0'; ++p) {
      char h[3];
      std::snprintf(h, sizeof h, "%02x", static_cast<unsigned char>(*p));
      nh += h;
    }
    answer_saved_map(root, request_for(name), [&](const unsigned char* d, std::size_t n) {
      std::printf("sm %s ", nh.c_str());
      for (std::size_t i = 0; i < n; ++i) std::printf("%02x", d[i]);
      std::printf("\n");
      return true;
    }, true, 1796000000999999999LL, &seq);
  }
  remove_tree(root);
  return 0;
}

int main(int argc, char** argv) {
  if (argc == 2 && std::strcmp(argv[1], "--emit-saved") == 0) return emit_saved();
  if (argc == 2 && std::strcmp(argv[1], "--emit") == 0) {
    for (const EmitCase& c : emit_cases()) emit(c);
    return 0;
  }
  if (argc == 2 && std::strcmp(argv[1], "--decode-requests") == 0) return decode_requests();
  if (argc != 1) {
    std::fputs("usage: test_map_publish [--emit | --decode-requests | --emit-saved]\n", stderr);
    return 2;
  }
  test_encoder();
  test_request_reader();
  test_publisher();
  test_saved_map_answer();
  test_worker();
  test_layers();
  test_off_limits_layer();
  test_threads();
  if (failures != 0) {
    std::fprintf(stderr, "test_map_publish: %d failures\n", failures);
    return 1;
  }
  std::puts("test_map_publish: ok");
  return 0;
}
