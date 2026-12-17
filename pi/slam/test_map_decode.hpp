// Test helper: reads a MapTiles message back (the fields roverslam writes) with state_decode.hpp's reader, so a
// host test can check what MapPublisher put without a protobuf library. Not part of roverslam.
#ifndef ROVER_SLAM_TEST_MAP_DECODE_HPP
#define ROVER_SLAM_TEST_MAP_DECODE_HPP

#include <cstdint>
#include <cstring>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "state_decode.hpp"

namespace rover {
namespace slam {

struct DecodedTile {
  int tx = 0, ty = 0;
  std::string layer;
  std::vector<std::int8_t> cells;
};

struct DecodedMap {
  std::uint64_t source_time_ns = 0, seq = 0, revision = 0, base_revision = 0, stamp_ns = 0;
  bool synced = false, full = false;
  std::string map_id;
  std::string saved_map;  // MapTiles.saved_map: set in an answer for a saved map
  float cell_m = 0;
  std::uint32_t tile_cells = 0, compression = 0, part = 0, parts = 0, stamp_clock = 0;
  struct Layer {
    std::string name, unit;
    std::uint32_t type = 0;
    float scale = 0, offset = 0;
    std::int32_t unknown_raw = 0;
  };
  std::vector<Layer> layers;
  std::vector<DecodedTile> tiles;
};

inline std::int32_t unzigzag(std::uint64_t v) { return static_cast<std::int32_t>((v >> 1) ^ (~(v & 1) + 1)); }

inline bool decode_map_tiles(const unsigned char* data, std::size_t len, DecodedMap* out) {
  using namespace pb_detail;
  DecodedMap m;
  Reader top{data, data + len};
  std::uint32_t f = 0, w = 0;
  const auto str = [](const unsigned char* d, std::size_t n) { return std::string(reinterpret_cast<const char*>(d), n); };
  while (top.p < top.end) {
    if (!top.tag(&f, &w)) return false;
    std::uint64_t v = 0;
    const unsigned char* d = nullptr;
    std::size_t n = 0;
    if (w == 2) {
      if (!top.bytes(&d, &n)) return false;
      Reader r{d, d + n};
      std::uint32_t g = 0, gw = 0;
      if (f == 1) {  // header
        while (r.p < r.end) {
          if (!r.tag(&g, &gw) || gw != 0 || !r.varint(&v)) return false;
          if (g == 1) m.source_time_ns = v;
          if (g == 2) m.synced = v != 0;
          if (g == 3) m.seq = v;
        }
      } else if (f == 2) {
        m.map_id = str(d, n);
      } else if (f == 15) {  // saved_map: an answer for a saved map (rover-bot#164)
        m.saved_map = str(d, n);
      } else if (f == 9) {  // layer spec
        DecodedMap::Layer l;
        while (r.p < r.end) {
          if (!r.tag(&g, &gw)) return false;
          if (gw == 2) {
            const unsigned char* sd = nullptr;
            std::size_t sn = 0;
            if (!r.bytes(&sd, &sn)) return false;
            if (g == 1) l.name = str(sd, sn);
            if (g == 5) l.unit = str(sd, sn);
          } else if (gw == 5) {
            float fl = 0;
            if (!r.fixed32(&fl)) return false;
            if (g == 3) l.scale = fl;
            if (g == 4) l.offset = fl;
          } else if (gw == 0) {
            if (!r.varint(&v)) return false;
            if (g == 2) l.type = static_cast<std::uint32_t>(v);
            if (g == 6) l.unknown_raw = static_cast<std::int32_t>(v);
          } else {
            return false;
          }
        }
        m.layers.push_back(l);
      } else if (f == 10) {  // tile
        DecodedTile t;
        while (r.p < r.end) {
          if (!r.tag(&g, &gw)) return false;
          if (gw == 0) {
            if (!r.varint(&v)) return false;
            if (g == 1) t.tx = unzigzag(v);
            if (g == 2) t.ty = unzigzag(v);
          } else if (gw == 2) {
            const unsigned char* sd = nullptr;
            std::size_t sn = 0;
            if (!r.bytes(&sd, &sn)) return false;
            if (g == 3) t.layer = str(sd, sn);
            if (g == 4) {
              t.cells.resize(sn);
              if (sn > 0) std::memcpy(t.cells.data(), sd, sn);
            }
          } else {
            return false;
          }
        }
        m.tiles.push_back(std::move(t));
      }
    } else if (w == 0) {
      if (!top.varint(&v)) return false;
      if (f == 3) m.revision = v;
      if (f == 4) m.base_revision = v;
      if (f == 5) m.full = v != 0;
      if (f == 7) m.tile_cells = static_cast<std::uint32_t>(v);
      if (f == 8) m.compression = static_cast<std::uint32_t>(v);
      if (f == 11) m.part = static_cast<std::uint32_t>(v);
      if (f == 12) m.parts = static_cast<std::uint32_t>(v);
      if (f == 13) m.stamp_ns = v;
      if (f == 14) m.stamp_clock = static_cast<std::uint32_t>(v);
    } else if (w == 5) {
      float fl = 0;
      if (!top.fixed32(&fl)) return false;
      if (f == 6) m.cell_m = fl;
    } else {
      return false;
    }
  }
  *out = std::move(m);
  return true;
}

// What a consumer rebuilds from the messages: the library's MapMirror (robo/slam.py) reduced to the rules that matter
// here. A revision is taken once all its parts are in; a delta whose base is not the revision held means a message was
// missed (needs_full); a full message replaces the map. Anything wrong with a message is written to `problems`.
struct MapConsumer {
  std::map<std::pair<int, int>, std::vector<std::int8_t>> tiles;  // the occupancy layer
  std::map<std::pair<std::string, std::pair<int, int>>, std::vector<std::int8_t>> layer_tiles;  // every other layer: (name, (tx, ty))
  std::uint64_t revision = 0;
  std::string map_id;
  bool needs_full = false;
  std::vector<DecodedMap> got;      // every message, as it came
  std::vector<std::string> problems;
  std::size_t largest = 0;

  void on_message(const unsigned char* d, std::size_t n) {
    DecodedMap m;
    if (!decode_map_tiles(d, n, &m)) {
      problems.push_back("a message does not decode");
      return;
    }
    if (n > 32 * 1024) problems.push_back("a message is over 32 KiB");
    if (n > largest) largest = n;
    got.push_back(m);
    pending_.push_back(m);
    if (pending_.size() < (m.parts == 0 ? 1u : m.parts)) return;
    for (const DecodedMap& p : pending_)
      if (p.revision != m.revision || p.base_revision != m.base_revision || p.full != m.full) problems.push_back("the parts of a revision disagree");
    if (m.full) {
      tiles.clear();
      layer_tiles.clear();
    } else if (m.base_revision != revision) {
      needs_full = true;
    }
    for (const DecodedMap& p : pending_)
      for (const DecodedTile& t : p.tiles) {
        if (t.layer == "occupancy") tiles[{t.tx, t.ty}] = t.cells;
        else layer_tiles[{t.layer, {t.tx, t.ty}}] = t.cells;
      }
    revision = m.revision;
    map_id = m.map_id;
    if (m.full) needs_full = false;
    pending_.clear();
  }

 private:
  std::vector<DecodedMap> pending_;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_TEST_MAP_DECODE_HPP
