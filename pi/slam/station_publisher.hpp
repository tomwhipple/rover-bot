// pi/slam/station_publisher.hpp: the bus-thread side of the stations and keyframes (station_keeper.hpp makes them
// on rs-map). It takes what the keeper queued, keeps the station table (the whole graph, as MapStations carries it), and
// puts MapStations and Keyframe messages through the caller's functions. No zenoh in here: the tests give it a ring of
// their own and puts that record.
//
//   * a keyframe is announced when the keeper's message reaches the bus thread, which is after the keeper has made its
//     JPEG durable on disk (the HTTP endpoint serves from that file): the URL never points at nothing;
//   * a station joins the table when its message arrives (the keeper queues its keyframes first), and the whole
//     graph goes out then, and every 30 s while there is any (the schema: a consumer that joined late or missed one
//     settles without asking), and once at the start when the loaded map had stations;
//   * a graph over kStationsPerPart stations goes as `parts`.
// Allocation here is the bus thread's own (the table grows with the stations).
#ifndef ROVER_SLAM_STATION_PUBLISHER_HPP
#define ROVER_SLAM_STATION_PUBLISHER_HPP

#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include "spsc_ring.hpp"
#include "station_encode.hpp"

namespace rover {
namespace slam {

// What the keeper hands the bus thread: a keyframe that is on disk, or a station (after its keyframes).
struct KeepMsg {  // NOLINT(clang-analyzer-optin.performance.Padding)
  // kPose: station kf_station moved to (x, y, yaw) in a correction; kMatchesBegin: the match edges are about to be sent again
  // (a correction made them new), each as a kMatch (edge); kCommit: the correction is complete, the graph goes out at once.
  enum Kind : std::uint8_t { kKeyframe = 1, kStation = 2, kPose = 3, kMatchesBegin = 4, kMatch = 5, kCommit = 6 };
  std::uint8_t kind = 0;
  std::uint64_t map_revision = 0;
  MatchEdgeMsg edge;  // kMatch
  // kStation
  StationMsg station;
  // kKeyframe
  std::uint32_t kf_id = 0, kf_station = 0;
  float x = 0, y = 0, yaw = 0, pan_rad = 0;
  std::uint64_t capture_wall_ns = 0;
};

struct StationPubStats {
  std::uint64_t graphs = 0, graph_messages = 0, keyframes = 0, put_failures = 0, encode_failures = 0;
  std::uint64_t timed = 0, corrections = 0;
  std::size_t largest = 0;
};

class StationPublisher {
 public:
  StationPublisher(std::string map_id, std::string url_base, const CameraMsg& camera, std::int64_t period_ns = 30000000000LL)
      : map_id_(std::move(map_id)), url_base_(std::move(url_base)), camera_(camera), period_ns_(period_ns) {
    if (map_id_.size() > kMaxMapIdBytes) map_id_.resize(kMaxMapIdBytes);
    buf_.resize(kMaxStationsBytes);
  }

  // The stations of a map that was loaded: sent once at the start.
  void load(const std::vector<StationMsg>& stations, std::uint64_t revision) {
    table_ = stations;
    revision_ = revision;
    due_ = !table_.empty();
  }

  std::size_t stations() const { return table_.size(); }
  const StationPubStats& stats() const { return stats_; }
  const std::string& url_base() const { return url_base_; }

  // Takes what the keeper queued and sends what is due. PutSt/PutKf: bool(const unsigned char*, size_t).
  template <class PutSt, class PutKf>
  bool poll(SpscRing<KeepMsg>& ring, PutSt&& put_stations, PutKf&& put_keyframe, bool synced, std::int64_t boot_now, std::int64_t wall_now) {
    bool sent = false;
    while (const KeepMsg* m = ring.front()) {
      if (m->kind == KeepMsg::kKeyframe) {
        sent = send_keyframe(*m, put_keyframe, synced, wall_now) || sent;
      } else if (m->kind == KeepMsg::kStation) {
        table_.push_back(m->station);
        revision_ = m->map_revision;
        due_ = true;
      } else if (m->kind == KeepMsg::kPose) {
        for (StationMsg& s : table_)
          if (s.id == m->kf_station) {
            s.x = m->x;
            s.y = m->y;
            s.yaw = m->yaw;
          }
      } else if (m->kind == KeepMsg::kMatchesBegin) {
        matches_.clear();
      } else if (m->kind == KeepMsg::kMatch) {
        matches_.push_back(m->edge);
      } else if (m->kind == KeepMsg::kCommit) {
        revision_ = m->map_revision;
        ++stats_.corrections;
        due_ = true;
      }
      ring.pop();
    }
    if (!table_.empty() && (due_ || boot_now - last_graph_ns_ >= period_ns_)) {
      if (!due_) ++stats_.timed;
      sent = send_graph(put_stations, synced, wall_now) || sent;
      last_graph_ns_ = boot_now;
      due_ = false;
    }
    return sent;
  }

 private:
  template <class Put>
  bool send_keyframe(const KeepMsg& m, Put&& put, bool synced, std::int64_t wall_now) {
    std::string url = url_base_ + "/keyframes/" + std::to_string(m.kf_id) + ".jpg";
    KeyframeMsg k;
    k.source_time_ns = static_cast<std::uint64_t>(wall_now);
    k.synced = synced;
    k.seq = ++kf_seq_;
    k.map_id = map_id_.c_str();
    k.id = m.kf_id;
    k.station_id = m.kf_station;
    k.x = m.x;
    k.y = m.y;
    k.yaw = m.yaw;
    k.pan_rad = m.pan_rad;
    k.capture_ns = m.capture_wall_ns;
    k.camera = camera_;
    k.url = url.c_str();
    k.map_revision = m.map_revision;
    unsigned char out[kMaxKeyframeBytes];
    const std::size_t n = encode_keyframe(k, out, sizeof out);
    if (n == 0) {
      ++stats_.encode_failures;
      return false;
    }
    if (!put(out, n)) {
      ++stats_.put_failures;
      return false;
    }
    ++stats_.keyframes;
    return true;
  }

  template <class Put>
  bool send_graph(Put&& put, bool synced, std::int64_t wall_now) {
    const std::size_t parts = (table_.size() + kStationsPerPart - 1) / kStationsPerPart;
    bool all = true;
    for (std::size_t p = 0; p < parts; ++p) {
      StationsStamp st;
      st.source_time_ns = static_cast<std::uint64_t>(wall_now);
      st.synced = synced;
      st.seq = ++st_seq_;
      st.map_id = map_id_.c_str();
      st.revision = revision_;
      st.part = static_cast<std::uint32_t>(p + 1);
      st.parts = static_cast<std::uint32_t>(parts);
      const std::size_t first = p * kStationsPerPart;
      const std::size_t n = std::min(kStationsPerPart, table_.size() - first);
      const std::size_t len = encode_map_stations(st, table_.data(), first, n, buf_.data(), buf_.size(), matches_.data(), matches_.size());
      if (len == 0) {
        ++stats_.encode_failures;
        all = false;
        continue;
      }
      if (len > stats_.largest) stats_.largest = len;
      if (!put(buf_.data(), len)) {
        ++stats_.put_failures;
        all = false;
        continue;
      }
      ++stats_.graph_messages;
    }
    ++stats_.graphs;
    return all;
  }

  std::string map_id_, url_base_;
  CameraMsg camera_;
  std::int64_t period_ns_;
  std::vector<StationMsg> table_;
  std::vector<MatchEdgeMsg> matches_;
  std::vector<unsigned char> buf_;
  std::uint64_t revision_ = 0, st_seq_ = 0, kf_seq_ = 0;
  std::int64_t last_graph_ns_ = 0;
  bool due_ = false;
  StationPubStats stats_;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_STATION_PUBLISHER_HPP
