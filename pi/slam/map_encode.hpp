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
                        kCompression = 8, kLayers = 9, kTiles = 10, kPart = 11, kParts = 12, kStamp = 13, kStampClock = 14;
// LayerSpec
constexpr std::uint32_t kSpecName = 1, kSpecType = 2, kSpecScale = 3, kSpecOffset = 4, kSpecUnit = 5, kSpecUnknown = 6;
// MapTile
constexpr std::uint32_t kTileX = 1, kTileY = 2, kTileLayer = 3, kTileData = 4;
// MapRequest
constexpr std::uint32_t kReqHeader = 1, kReqMapId = 2, kReqLayers = 3;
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
};

struct TileView {
  int tx = 0, ty = 0;
  const std::int8_t* cells = nullptr;  // kMapTileCells bytes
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

  if (st.full || n > 0) {
    m = w.begin(kLayers);
    w.string_field(kSpecName, kOccupancyLayer, std::strlen(kOccupancyLayer));
    w.varint_field(kSpecType, kCellInt8);
    w.float_field(kSpecScale, 0.1f);
    w.string_field(kSpecUnit, "log-odds", 8);
    w.end(m);
  }

  const std::size_t layer_len = std::strlen(kOccupancyLayer);
  for (std::size_t i = 0; i < n; ++i) {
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
    w.string_field(kTileLayer, kOccupancyLayer, layer_len);
    w.bytes_field(kTileData, reinterpret_cast<const unsigned char*>(tiles[i].cells), kMapTileCells);
  }

  w.varint_field(kPart, st.part);
  w.varint_field(kParts, st.parts);
  w.varint_field(kStamp, st.stamp_ns);
  w.varint_field(kStampClock, kTimeBaseUtc);
  return w.size();
}

// A MapRequest, read: which map and which layers it asks for.
struct MapRequest {
  char map_id[kMaxMapIdBytes + 1] = {};  // empty = the map the robot is on
  std::size_t map_id_len = 0;
  bool map_id_too_long = false;          // longer than any id this robot makes: it names another map
  bool layers_listed = false;            // the request names layers
  bool wants_occupancy = false;          // and one of them is "occupancy" (true when none is named)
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
      if (name_is(d, n, kOccupancyLayer)) r.wants_occupancy = true;
    } else if (f == kReqHeader && w == 2) {
      const unsigned char* d = nullptr;
      std::size_t n = 0;
      if (!top.bytes(&d, &n)) return false;  // its contents do not matter here, but it must be well formed bytes
    } else if (!top.skip(w)) {
      return false;
    }
  }
  if (!r.layers_listed) r.wants_occupancy = true;
  *out = r;
  return true;
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_MAP_ENCODE_HPP
