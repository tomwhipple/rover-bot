// pi/slam/map_publisher.hpp: the map's tiles as MapTiles messages for a `put` function (the bus thread's, in
// bus_source.hpp): the bus-thread side of map_service.hpp. No zenoh in here: the tests give it a ring of
// their own and a put that records.
//
// WHAT IT KEEPS. A mirror of the map: for each tile the mapper has ever sent, its 4096 cells and the revision it
// last changed in (about 1 MB for the 256 tiles the mapper may hold, allocated in the constructor). It is
// updated from a batch only when the batch's end marker has arrived, and each batch gives one message (or
// several `parts`), so the mirror is, whenever this class is idle, the map exactly as the last message said:
// a full map made from it for a query is consistent with the revisions an incremental message carries.
//
// WHAT IT SENDS (docs/interfaces.md section 9; the schema's comments on MapTiles)
//   * the first map ever: a `full` message (base_revision 0), so a consumer that was already listening starts
//     from a map it can name, and the library's MapMirror, which accepts a delta only on a map it holds, can
//   * after each batch (at most one a second: the mapper makes one a second): the tiles that changed, with
//     base_revision the revision of the last message and revision the batch's. A message that would be over
//     32 KiB (7 tiles: 4096 bytes of cells each, no compression) is split into `parts`, each with the same
//     revisions, part 1..n of n.
//   * a `full` message, every tile, every `full_period` (60 s) when the map has any, so that a consumer that
//     joined late or missed a message settles without asking.
//   * on a query (a MapRequest), the whole map as one or more `full` messages, at most one answer a second.
// A batch with no tile changed sends nothing and does not advance the revision.
//
// Nothing here allocates after construction. The put is the caller's (zenoh copies the bytes once).
#ifndef ROVER_SLAM_MAP_PUBLISHER_HPP
#define ROVER_SLAM_MAP_PUBLISHER_HPP

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <utility>

#include "boot_clock.hpp"
#include "map_encode.hpp"
#include "map_service.hpp"

namespace rover {
namespace slam {

struct MapPubStats {
  std::uint64_t redraw_full = 0;  // full sets sent because the grid was redrawn after a correction
  std::uint64_t first_full = 0, incremental = 0, timed_full = 0;  // sets of messages sent (a set is one revision, one or more parts)
  std::uint64_t answers = 0;                                      // sets sent in answer to a request
  std::uint64_t requests = 0, refused_bad = 0, refused_map = 0, refused_layers = 0, refused_throttled = 0;
  std::uint64_t messages = 0, bytes = 0, tiles_sent = 0;           // each part is a message
  std::uint64_t put_failures = 0, encode_failures = 0;
  std::uint64_t batches = 0, empty_batches = 0, tiles_refused = 0; // tiles_refused: a tile for a mirror that was full
  std::size_t largest_message = 0;
  std::int64_t apply_ns_sum = 0, apply_ns_max = 0;                 // a batch's tiles copied into the mirror
  std::int64_t encode_ns_sum = 0, encode_ns_max = 0;               // one message
  std::int64_t put_ns_sum = 0, put_ns_max = 0;
};

enum class MapAnswer { kAnswered, kBadRequest, kOtherMap, kNoSuchLayer, kThrottled, kFailed };

class MapPublisher {
 public:
  explicit MapPublisher(std::string map_id, std::size_t max_tiles = 256, std::int64_t full_period_ns = 60000000000LL,
                        float cell_m = 0.05f)
      : map_id_(std::move(map_id)), cap_(max_tiles), full_period_ns_(full_period_ns), cell_m_(cell_m),
        tiles_(new Tile[max_tiles]), order_(new std::uint16_t[max_tiles]), buf_(new unsigned char[kMaxMapMessageBytes]) {
    if (map_id_.size() > kMaxMapIdBytes) map_id_.resize(kMaxMapIdBytes);
  }

  const std::string& map_id() const { return map_id_; }
  // The revision of the last message sent (0 before any): what the pose's map_revision says.
  std::uint64_t revision() const { return sent_rev_; }
  std::size_t tiles() const { return used_; }
  const MapPubStats& stats() const { return stats_; }

  // Takes the batches that are complete off the ring, and sends the message each is due, then the timed full map
  // if its time has come. `boot_now` and `wall_now` are the two clocks read together; `synced` is the wall clock's
  // flag. Returns whether anything was put.
  template <class Put>
  bool poll(SpscRing<MapTileMsg>& ring, Put&& put, bool synced, std::int64_t boot_now, std::int64_t wall_now) {
    bool sent = false;
    for (;;) {
      std::size_t k = 0;
      bool found = false;
      while (const MapTileMsg* m = ring.peek(k)) {
        if (m->kind == MapTileMsg::kEnd) {
          found = true;
          break;
        }
        ++k;
      }
      if (!found) break;  // a batch is still being made (or none is waiting): its tiles stay in the ring
      const std::int64_t t0 = boot_ns();
      for (std::size_t i = 0; i < k; ++i) {
        const MapTileMsg* m = ring.front();
        apply_tile(*m);
        ring.pop();
      }
      const MapTileMsg* e = ring.front();
      const End end{e->revision, e->change_boot_ns, e->tiles, e->redraw != 0};
      ring.pop();
      const std::int64_t dt = boot_ns() - t0;
      stats_.apply_ns_sum += dt;
      if (dt > stats_.apply_ns_max) stats_.apply_ns_max = dt;
      ++stats_.batches;
      sent = on_batch(end, put, synced, boot_now, wall_now) || sent;
    }
    if (sent_rev_ > 0 && boot_now - last_full_ns_ >= full_period_ns_) {
      ++stats_.timed_full;
      sent = send_set(true, sent_rev_, last_change_boot_, boot_now, wall_now, synced, put) || sent;
      last_full_ns_ = boot_now;
    }
    return sent;
  }

  // The answer to a MapRequest (the query's payload): the whole map as `full` messages through `reply`. Not
  // answered: bytes that are not a request, another map's id, layers that do not include occupancy, and a
  // second request within a second of the last answer (the asker asks again).
  template <class Reply>
  MapAnswer answer(const unsigned char* req, std::size_t n, Reply&& reply, bool synced, std::int64_t boot_now,
                   std::int64_t wall_now) {
    ++stats_.requests;
    MapRequest r;
    if (!decode_map_request(req, n, &r)) {
      ++stats_.refused_bad;
      return MapAnswer::kBadRequest;
    }
    if (r.map_id_too_long || (r.map_id_len != 0 && map_id_ != r.map_id)) {
      ++stats_.refused_map;
      return MapAnswer::kOtherMap;
    }
    if (!r.wants_occupancy) {
      ++stats_.refused_layers;
      return MapAnswer::kNoSuchLayer;
    }
    if (answered_ && boot_now - last_answer_ns_ < 1000000000LL) {
      ++stats_.refused_throttled;
      return MapAnswer::kThrottled;
    }
    answered_ = true;
    last_answer_ns_ = boot_now;
    ++stats_.answers;
    return send_set(true, sent_rev_, sent_rev_ != 0 ? last_change_boot_ : boot_now, boot_now, wall_now, synced, reply)
               ? MapAnswer::kAnswered
               : MapAnswer::kFailed;
  }

 private:
  struct Tile {
    std::int32_t tx = 0, ty = 0;
    std::uint64_t rev = 0;
    std::int8_t cells[kMapTileCells];  // not initialised until a tile is first written
  };

  Tile* find_or_add(int tx, int ty) {
    for (std::size_t i = 0; i < used_; ++i)
      if (tiles_[i].tx == tx && tiles_[i].ty == ty) return &tiles_[i];
    if (used_ >= cap_) return nullptr;
    Tile* t = &tiles_[used_++];
    t->tx = tx;
    t->ty = ty;
    return t;
  }

  void apply_tile(const MapTileMsg& m) {
    Tile* t = find_or_add(m.tx, m.ty);
    if (t == nullptr) {
      ++stats_.tiles_refused;
      return;
    }
    t->rev = m.revision;
    std::memcpy(t->cells, m.cells, sizeof t->cells);
  }

  struct End {
    std::uint64_t revision;
    std::int64_t change_boot_ns;
    std::uint32_t tiles;
    bool redraw;  // the grid was redrawn (stations corrected): every tile goes out, as a full map
  };

  template <class Put>
  bool on_batch(const End& end, Put&& put, bool synced, std::int64_t boot_now, std::int64_t wall_now) {
    if (end.tiles == 0) {
      ++stats_.empty_batches;
      return false;
    }
    last_change_boot_ = end.change_boot_ns != 0 ? end.change_boot_ns : boot_now;
    const std::int64_t change = last_change_boot_;
    bool ok;
    if (end.redraw && sent_rev_ != 0) {
      ++stats_.redraw_full;
      ok = send_set(true, end.revision, change, boot_now, wall_now, synced, put);
      last_full_ns_ = boot_now;
    } else if (sent_rev_ == 0) {
      ++stats_.first_full;
      ok = send_set(true, end.revision, change, boot_now, wall_now, synced, put);
      last_full_ns_ = boot_now;
    } else {
      ++stats_.incremental;
      ok = send_set(false, end.revision, change, boot_now, wall_now, synced, put);
    }
    sent_rev_ = end.revision;
    return ok;
  }

  // One revision as one or more messages. full: every tile, base_revision 0, revision `rev`; else the tiles newer than
  // the last message's revision. True when every part was put.
  template <class Put>
  bool send_set(bool full, std::uint64_t rev, std::int64_t change_boot, std::int64_t boot_now, std::int64_t wall_now,
                bool synced, Put&& put) {
    const std::uint64_t base = sent_rev_;
    std::size_t n = 0;
    for (std::size_t i = 0; i < used_; ++i)
      if (full || tiles_[i].rev > base) order_[n++] = static_cast<std::uint16_t>(i);
    std::uint16_t* const ord = order_.get();
    std::sort(ord, ord + n, [&](std::uint16_t a, std::uint16_t b) {
      return tiles_[a].ty != tiles_[b].ty ? tiles_[a].ty < tiles_[b].ty : tiles_[a].tx < tiles_[b].tx;
    });
    const std::size_t parts = n == 0 ? 1 : (n + kTilesPerPart - 1) / kTilesPerPart;
    bool all = true;
    for (std::size_t p = 0; p < parts; ++p) {
      TileView views[kTilesPerPart];
      std::size_t m = 0;
      for (std::size_t i = p * kTilesPerPart; i < n && m < kTilesPerPart; ++i, ++m) {
        const Tile& t = tiles_[order_[i]];
        views[m].tx = t.tx;
        views[m].ty = t.ty;
        views[m].cells = t.cells;
      }
      MapStamp st;
      st.source_time_ns = static_cast<std::uint64_t>(wall_now);
      st.synced = synced;
      st.seq = ++seq_;
      st.stamp_ns = static_cast<std::uint64_t>(wall_now - (boot_now - change_boot));
      st.map_id = map_id_.c_str();
      st.revision = rev;
      st.base_revision = full ? 0 : base;
      st.full = full;
      st.cell_m = cell_m_;
      st.part = static_cast<std::uint32_t>(p + 1);
      st.parts = static_cast<std::uint32_t>(parts);
      const std::int64_t t0 = boot_ns();
      const std::size_t len = encode_map_tiles(st, views, m, buf_.get(), kMaxMapMessageBytes);
      const std::int64_t t1 = boot_ns();
      stats_.encode_ns_sum += t1 - t0;
      if (t1 - t0 > stats_.encode_ns_max) stats_.encode_ns_max = t1 - t0;
      if (len == 0) {
        ++stats_.encode_failures;
        all = false;
        continue;
      }
      const bool ok = put(buf_.get(), len);
      const std::int64_t t2 = boot_ns();
      stats_.put_ns_sum += t2 - t1;
      if (t2 - t1 > stats_.put_ns_max) stats_.put_ns_max = t2 - t1;
      ++stats_.messages;
      stats_.bytes += len;
      stats_.tiles_sent += m;
      if (len > stats_.largest_message) stats_.largest_message = len;
      if (!ok) {
        ++stats_.put_failures;
        all = false;
      }
    }
    return all;
  }

  std::string map_id_;
  std::size_t cap_;
  std::int64_t full_period_ns_;
  float cell_m_;
  std::unique_ptr<Tile[]> tiles_;
  std::unique_ptr<std::uint16_t[]> order_;
  std::unique_ptr<unsigned char[]> buf_;
  std::size_t used_ = 0;
  std::uint64_t sent_rev_ = 0;
  std::uint64_t seq_ = 0;
  std::int64_t last_full_ns_ = 0;
  std::int64_t last_change_boot_ = 0;
  bool answered_ = false;
  std::int64_t last_answer_ns_ = 0;
  MapPubStats stats_;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_MAP_PUBLISHER_HPP
