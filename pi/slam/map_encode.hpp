// pi/slam/map_encode.hpp: the map's tiles as robo-control's MapTiles (schemas/robo_v1.proto, docs/interfaces.md
// section 9), and the MapRequest that asks for the whole map, with the hand-written protobuf writer of
// pb_encode.hpp and the reader of state_decode.hpp: no protobuf library, no allocation, a caller's buffer.
// sim/tests/test_map_wire.py holds the bytes to the library's own serialisation, case by case.
//
// WHAT IS PUBLISHED. One layer, "occupancy": int8, scale 0.1, unit "log-odds", unknown_raw 0 (the schema's own
// description of it). The mapper's cell is a signed byte clamped to [-50, +100] (MapConfig::clamp_lo/hi) and
// 0 is a cell nobody has written, so the byte is published as it is and nothing is scaled or clipped: a cell's
// value on the bus is raw * 0.1, from -5.0 to +10.0. Those are the mapper's evidence units (a free reading
// of the core adds -6, an arc +30: mapper.hpp), taken as tenths of a log-odds unit; they are not calibrated
// probabilities, only ordered evidence, and a consumer must read the sign and the size, not a probability
// (+24 is drawn as occupied, -8 as free, by the same thresholds the mapper's own images use). The grid
// is not the lab's: positive means occupied, negative free, 0 unknown, as the layer says.
//
// COMPRESSION is TILE_NONE: a tile is 4096 bytes and no zlib is linked. A message stays under the schema's
// 32 KiB (kMaxMapMessageBytes), so it holds at most kTilesPerPart (7) tiles; more are sent as `parts`, each
// with part 1..n and parts n, the same revision and base_revision, as the schema describes. The first
// reader's rule is the schema's: a holder moves to `revision` once it has every part.
//
// Field numbers are robo_v1.proto's: MapTiles, MapTile, LayerSpec, MapRequest.
#ifndef ROVER_SLAM_MAP_ENCODE_HPP
#define ROVER_SLAM_MAP_ENCODE_HPP

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "pb_encode.hpp"
#include "pose_encode.hpp"
#include "state_decode.hpp"

namespace rover {
namespace slam {

namespace map_wire {
constexpr std::uint32_t kHdrSourceTime = 1, kHdrSynced = 2, kHdrSeq = 3;
// MapTiles
constexpr std::uint32_t kHeader = 1, kMapId = 2, kRevision = 3, kBaseRevision = 4, kFull = 5, kCellM = 6, kTileCells = 7,
                        kCompression = 8, kLayers = 9, kTiles = 10, kPart = 11, kParts = 12, kStamp = 13, kStampClock = 14,
                        kSavedMap = 15;  // the name of the saved map an answer carries (rover-bot#164; saved_map_answer.hpp)
// LayerSpec
constexpr std::uint32_t kSpecName = 1, kSpecType = 2, kSpecScale = 3, kSpecOffset = 4, kSpecUnit = 5, kSpecUnknown = 6;
// MapTile
constexpr std::uint32_t kTileX = 1, kTileY = 2, kTileLayer = 3, kTileData = 4;
// MapRequest
constexpr std::uint32_t kReqHeader = 1, kReqMapId = 2, kReqLayers = 3, kReqSavedMap = 4;
constexpr std::uint32_t kCellInt8 = 1;      // CellType
constexpr std::uint32_t kTileNone = 1;      // TileCompression
constexpr std::uint32_t kTimeBaseUtc = 1;   // TimeBase
}  // namespace map_wire

constexpr std::size_t kMapTileCells = 4096;           // 64 x 64 one-byte cells
constexpr std::size_t kMaxMapMessageBytes = std::size_t{32} * 1024; // docs/interfaces.md section 9: slam.MAX_MESSAGE_BYTES
// A message's own fields (header, ids, the layer spec) are under 200 bytes with a 64-byte map id; a tile is
// 4096 bytes of cells and under 30 of tag, length, coordinates and layer name. 7 tiles take about 28.9 KB.
constexpr std::size_t kTilesPerPart = 7;
constexpr const char* kOccupancyLayer = "occupancy";

// THE LAYERS (docs/2026-12-07-layers-on-the-bus.md). Index 0..3; robo-control's slam.layer_spec has the same four, byte for byte:
//   occupancy     int8,  scale 0.1,  "log-odds", the mapper's byte as it is
//   surface_gain  uint8, scale 0.01, "m/s/V",    the saved byte (1..127 from gain_lo to gain_hi) as gain / 0.01, rounded; 0 unknown
//   stuck         uint8, scale 1,    "",         1 where the saved byte is above 0 (a mark the planner pays for), else 0
//   off_limits    uint8, scale 1,    "",         1 where an off-limits rectangle covers the cell (its centre: OffLimits::for_each_cell),
//                                                else 0; over the tiles the occupancy layer has (Mapper::set_off_limits)
constexpr std::size_t kMapLayers = 4;
constexpr std::uint32_t kLayerOccupancy = 1, kLayerSurface = 2, kLayerStuck = 4, kLayerOffLimits = 8;  // bits of a layer mask
constexpr std::uint32_t kAllLayers = kLayerOccupancy | kLayerSurface | kLayerStuck | kLayerOffLimits;
struct LayerInfo {
  const char* name;
  std::uint32_t cell_type;  // CellType: INT8 1, UINT8 2
  float scale;
  const char* unit;
};
constexpr LayerInfo kLayerInfo[kMapLayers] = {{"occupancy", 1, 0.1f, "log-odds"}, {"surface_gain", 2, 0.01f, "m/s/V"}, {"stuck", 2, 1.0f, ""},
                                               {"off_limits", 2, 1.0f, ""}};

// The fields of one MapTiles that are not tiles.
struct MapStamp {
  std::uint64_t source_time_ns = 0;  // UTC now
  bool synced = false;
  std::uint64_t seq = 0;
  std::uint64_t stamp_ns = 0;        // UTC of the newest change in this revision
  const char* map_id = "";           // at most kMaxMapIdBytes
  std::uint64_t revision = 0;
  std::uint64_t base_revision = 0;   // 0 with `full`
  bool full = false;
  float cell_m = 0.05f;
  std::uint32_t tile_cells = 64;
  std::uint32_t part = 1, parts = 1;
  std::uint32_t layer_mask = kLayerOccupancy;  // the layers there are: a full message describes each of them, an incremental one those its tiles use
  // An answer to a request for a saved map (MapRequest.saved_map, rover-bot#164): its name, written as MapTiles.saved_map; "" (the live map) writes
  // nothing. At most kMaxSavedMapBytes.
  const char* saved_map = "";
};

// A saved map's name in a MapRequest and in its answer: a name is 1 to 64 characters, so at most 256 bytes (map_command_wire.hpp kMaxName).
constexpr std::size_t kMaxSavedMapBytes = 256;

struct TileView {
  int tx = 0, ty = 0;
  const std::int8_t* cells = nullptr;  // kMapTileCells bytes, as the layer's wire type has them (the caller has converted)
  int layer = 0;                       // 0 occupancy, 1 surface_gain, 2 stuck, 3 off_limits
};

// The largest message encode_map_tiles makes: kTilesPerPart tiles, a 64-byte map id.
constexpr std::size_t kMaxMapBytes = kMaxMapMessageBytes;

// Writes one MapTiles into buf (cap bytes); returns its size, or 0 when it does not fit. Layers: the occupancy
// spec when the message is full or holds a tile (the layers its tiles use; in a full one every layer there is).
// The tiles are written in the order given.
inline std::size_t encode_map_tiles(const MapStamp& st, const TileView* tiles, std::size_t n, unsigned char* buf, std::size_t cap) {
  using namespace map_wire;
  pb_out::Writer w(buf, cap);

  std::size_t m = w.begin(kHeader);
  w.varint_field(kHdrSourceTime, st.source_time_ns);
  w.bool_field(kHdrSynced, st.synced);
  w.varint_field(kHdrSeq, st.seq);
  w.end(m);

  std::size_t id_len = std::strlen(st.map_id);
  if (id_len > kMaxMapIdBytes) id_len = kMaxMapIdBytes;
  w.string_field(kMapId, st.map_id, id_len);
  w.varint_field(kRevision, st.revision);
  w.varint_field(kBaseRevision, st.base_revision);
  w.bool_field(kFull, st.full);
  w.float_field(kCellM, st.cell_m);
  w.varint_field(kTileCells, st.tile_cells);
  w.varint_field(kCompression, kTileNone);

  std::uint32_t used = 0;
  for (std::size_t i = 0; i < n; ++i) used |= std::uint32_t{1} << (tiles[i].layer < 0 || tiles[i].layer >= static_cast<int>(kMapLayers) ? 0 : tiles[i].layer);
  const std::uint32_t described = (st.full ? st.layer_mask : 0u) | used;
  for (std::size_t k = 0; k < kMapLayers; ++k) {
    if ((described & (std::uint32_t{1} << k)) == 0) continue;
    m = w.begin(kLayers);
    w.string_field(kSpecName, kLayerInfo[k].name, std::strlen(kLayerInfo[k].name));
    w.varint_field(kSpecType, kLayerInfo[k].cell_type);
    w.float_field(kSpecScale, kLayerInfo[k].scale);
    w.string_field(kSpecUnit, kLayerInfo[k].unit, std::strlen(kLayerInfo[k].unit));
    w.end(m);
  }

  for (std::size_t i = 0; i < n; ++i) {
    const char* const layer_name = kLayerInfo[tiles[i].layer < 0 || tiles[i].layer >= static_cast<int>(kMapLayers) ? 0 : tiles[i].layer].name;
    const std::size_t layer_len = std::strlen(layer_name);
    const std::int32_t tx = static_cast<std::int32_t>(tiles[i].tx), ty = static_cast<std::int32_t>(tiles[i].ty);
    const auto zz = [](std::int32_t v) { return static_cast<std::uint32_t>((static_cast<std::uint32_t>(v) << 1) ^ (v < 0 ? 0xFFFFFFFFu : 0u)); };
    // the body's size is known, so its length goes first and nothing is moved afterwards
    std::size_t body = 0;
    if (tx != 0) body += 1 + pb_out::Writer::varint_size(zz(tx));
    if (ty != 0) body += 1 + pb_out::Writer::varint_size(zz(ty));
    body += 1 + pb_out::Writer::varint_size(layer_len) + layer_len;
    body += 1 + pb_out::Writer::varint_size(kMapTileCells) + kMapTileCells;
    w.message_header(kTiles, body);
    w.sint32_field(kTileX, tx);
    w.sint32_field(kTileY, ty);
    w.string_field(kTileLayer, layer_name, layer_len);
    w.bytes_field(kTileData, reinterpret_cast<const unsigned char*>(tiles[i].cells), kMapTileCells);
  }

  w.varint_field(kPart, st.part);
  w.varint_field(kParts, st.parts);
  w.varint_field(kStamp, st.stamp_ns);
  w.varint_field(kStampClock, kTimeBaseUtc);
  if (st.saved_map != nullptr && st.saved_map[0] != '\0') {
    std::size_t name_len = std::strlen(st.saved_map);
    if (name_len > kMaxSavedMapBytes) name_len = kMaxSavedMapBytes;  // (the caller passes a name it was asked for, never longer)
    w.string_field(kSavedMap, st.saved_map, name_len);
  }
  return w.size();
}

// A MapRequest, read: which map and which layers it asks for.
struct MapRequest {
  char map_id[kMaxMapIdBytes + 1] = {};  // empty = the map the robot is on
  std::size_t map_id_len = 0;
  bool map_id_too_long = false;          // longer than any id this robot makes: it names another map
  bool layers_listed = false;            // the request names layers
  bool wants_occupancy = false;          // and one of them is "occupancy" (true when none is named)
  std::uint32_t layer_mask = 0;          // the layers named that this robot has (kLayer* bits); every layer when none is named
  // MapRequest.saved_map (rover-bot#164): a saved map by its name, answered from its files (saved_map_answer.hpp), never from the live map.
  char saved_map[kMaxSavedMapBytes + 1] = {};
  std::size_t saved_map_len = 0;
  bool saved_map_too_long = false;       // longer than any name a map can have: no saved map has it (not answered)
  bool names_saved_map() const { return saved_map_len != 0 || saved_map_too_long; }
};

// False when the bytes are not a MapRequest (the query is then not answered, as robo-control's `serve` does).
// Unknown fields are skipped; an empty payload is a request for everything.
inline bool decode_map_request(const unsigned char* data, std::size_t len, MapRequest* out) {
  using namespace pb_detail;
  using namespace map_wire;
  MapRequest r;
  Reader top{data, data + len};
  std::uint32_t f = 0, w = 0;
  while (top.p < top.end) {
    if (!top.tag(&f, &w)) return false;
    if (f == kReqMapId && w == 2) {
      const unsigned char* d = nullptr;
      std::size_t n = 0;
      if (!top.bytes(&d, &n)) return false;
      if (n > kMaxMapIdBytes) {
        r.map_id_too_long = true;
      } else {
        std::memcpy(r.map_id, d, n);
        r.map_id[n] = '\0';
        r.map_id_len = n;
      }
    } else if (f == kReqLayers && w == 2) {
      const unsigned char* d = nullptr;
      std::size_t n = 0;
      if (!top.bytes(&d, &n)) return false;
      r.layers_listed = true;
      for (std::size_t k = 0; k < kMapLayers; ++k)
        if (name_is(d, n, kLayerInfo[k].name)) r.layer_mask |= std::uint32_t{1} << k;
      if (name_is(d, n, kOccupancyLayer)) r.wants_occupancy = true;
    } else if (f == kReqSavedMap && w == 2) {
      const unsigned char* d = nullptr;
      std::size_t n = 0;
      if (!top.bytes(&d, &n)) return false;
      if (n > kMaxSavedMapBytes) {
        r.saved_map_too_long = true;
        r.saved_map_len = 0;
      } else {
        std::memcpy(r.saved_map, d, n);
        r.saved_map[n] = '\0';
        r.saved_map_len = n;
      }
    } else if (f == kReqHeader && w == 2) {
      const unsigned char* d = nullptr;
      std::size_t n = 0;
      if (!top.bytes(&d, &n)) return false;  // its contents do not matter here, but it must be well formed bytes
    } else if (!top.skip(w)) {
      return false;
    }
  }
  if (!r.layers_listed) {
    r.wants_occupancy = true;
    r.layer_mask = kAllLayers;
  }
  *out = r;
  return true;
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_MAP_ENCODE_HPP
