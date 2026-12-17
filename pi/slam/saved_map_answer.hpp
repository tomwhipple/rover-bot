// pi/slam/saved_map_answer.hpp: the answer to a MapRequest that names a SAVED map (MapRequest.saved_map, rover-bot#164): its grid, read
// from its files, as `full` MapTiles that carry the name (MapTiles.saved_map). The mapper publishes only the map it is on; this is how a
// console gets a map it is not on, to draw a join's preview (B's grid over A's, moved by the dry run's transform).
//
// WHAT IS ANSWERED. The newest saved map of that name (named_maps: the one a LOAD_MAP takes), at the revision a load would take (load_map:
// the newest that checks out whole). One layer, occupancy, as the live map's (map_encode.hpp): the saved byte as it is. map_id is the saved
// map's id, revision its tiles' revision, stamp_ns the save's time; the tiles in ascending (ty, tx), at most kTilesPerPart a message, in parts
// 1..n of n. A map with no tile is one message with none. Not answered (nothing sent): no maps' directory, a name no saved map has, a name
// longer than any, a map that does not load, and a request whose layers do not include occupancy.
//
// It reads files and allocates (the grid of up to max_tiles tiles, about 4 MB at 1024): roverslam answers on a thread of its own (rs-savedmap,
// main.cpp), never the bus thread that publishes the pose, and never rs-core.
#ifndef ROVER_SLAM_SAVED_MAP_ANSWER_HPP
#define ROVER_SLAM_SAVED_MAP_ANSWER_HPP

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "map_dir.hpp"
#include "map_encode.hpp"
#include "utf8_cut.hpp"

namespace rover {
namespace slam {

// The tiles a saved map's grid is read into at most (a join's output holds both maps: map_join.hpp JoinConfig's max_tiles).
constexpr std::size_t kSavedMapMaxTiles = 1024;

struct SavedMapAnswer {
  bool answered = false;   // every part was put
  std::string why;         // not answered: why, in words (for the log)
  std::string map_id;      // the saved map's id when it was found
  std::uint64_t revision = 0;
  std::size_t tiles = 0, messages = 0, bytes = 0;
  double seconds = 0;      // reading and sending
};

// A name from the bus as a log line may hold it: at most `max` bytes, cut where a UTF-8 character begins, each control character (a newline, an
// escape sequence's ESC, DEL) and the backslash written as \xNN, so any client's name stays one line of plain text on stderr.
inline std::string saved_map_log_name(const char* s, std::size_t len, std::size_t max = 64) {
  const std::size_t n = utf8_fit(s, len, max);
  std::string out;
  out.reserve(n + 3);
  for (std::size_t i = 0; i < n; ++i) {
    const unsigned char c = static_cast<unsigned char>(s[i]);
    if (c < 0x20 || c == 0x7f || c == '\\') {
      static const char hex[] = "0123456789abcdef";
      out += "\\x";
      out += hex[c >> 4];
      out += hex[c & 0xf];
    } else {
      out += static_cast<char>(c);
    }
  }
  if (n < len) out += "...";
  return out;
}

// The id of the saved map called `name` (the newest of that name, as a load takes it), or "".
inline std::string saved_map_id_of(const std::string& root, const std::string& name) {
  for (const auto& m : named_maps(root))
    if (m.first == name) return m.second;
  return "";
}

// Answers `r` (a request that names a saved map) from the maps under `root` through `reply(bytes, n)`, which returns false when a part could
// not be sent. `seq` numbers the messages' headers (the caller's counter, rising); `wall_now` is the UTC time, `synced` the clock's flag.
template <class Reply>
SavedMapAnswer answer_saved_map(const std::string& root, const MapRequest& r, Reply&& reply, bool synced, std::int64_t wall_now, std::uint64_t* seq,
                                std::size_t max_tiles = kSavedMapMaxTiles) {
  const auto t0 = std::chrono::steady_clock::now();
  SavedMapAnswer a;
  const auto done = [&](const std::string& why) {
    a.why = why;
    a.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    return a;
  };
  if (!r.names_saved_map()) return done("the request names no saved map");
  if (r.saved_map_too_long) return done("the name is longer than any saved map's");
  if (root.empty()) return done("the robot keeps no saved maps");
  if (!r.wants_occupancy) return done("the layers asked for do not include occupancy, the one layer a saved map is answered with");
  const std::string name(r.saved_map, r.saved_map_len);
  const std::string id = saved_map_id_of(root, name);
  if (id.empty()) return done("no saved map is called that");   // (the caller logs the name, escaped: saved_map_log_name)
  LoadedMap lm;
  std::string why;
  if (!load_map(root, id, max_tiles, &lm, &why)) return done("map " + id + " does not load: " + why);
  a.map_id = id;
  a.revision = lm.info.map_revision;
  std::vector<TileView> views;
  lm.grid->for_each_tile([&](int tx, int ty, const std::int8_t* cells) {
    TileView v;
    v.tx = tx;
    v.ty = ty;
    v.cells = cells;
    v.layer = 0;
    views.push_back(v);
  });
  std::sort(views.begin(), views.end(), [](const TileView& p, const TileView& q) { return p.ty != q.ty ? p.ty < q.ty : p.tx < q.tx; });
  a.tiles = views.size();
  const std::size_t parts = views.empty() ? 1 : (views.size() + kTilesPerPart - 1) / kTilesPerPart;
  std::vector<unsigned char> buf(kMaxMapMessageBytes);
  bool all = true;
  for (std::size_t p = 0; p < parts; ++p) {
    const std::size_t first = p * kTilesPerPart, n = std::min(kTilesPerPart, views.size() - std::min(views.size(), first));
    MapStamp st;
    st.source_time_ns = static_cast<std::uint64_t>(wall_now);
    st.synced = synced;
    st.seq = ++*seq;
    st.stamp_ns = static_cast<std::uint64_t>(lm.info.saved_wall_ns > 0 ? lm.info.saved_wall_ns : 0);
    st.map_id = lm.info.map_id.c_str();
    st.revision = lm.info.map_revision;
    st.base_revision = 0;
    st.full = true;
    st.cell_m = lm.info.cell_m;
    st.part = static_cast<std::uint32_t>(p + 1);
    st.parts = static_cast<std::uint32_t>(parts);
    st.layer_mask = kLayerOccupancy;
    st.saved_map = r.saved_map;
    const std::size_t len = encode_map_tiles(st, views.empty() ? nullptr : views.data() + first, n, buf.data(), buf.size());
    if (len == 0) return done("a part of map " + id + " does not fit a message");
    ++a.messages;
    a.bytes += len;
    if (!reply(buf.data(), len)) all = false;
  }
  if (!all) return done("a part of map " + id + " could not be sent");
  a.answered = true;
  return done("");
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_SAVED_MAP_ANSWER_HPP
