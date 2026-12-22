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
//   * a graph over kStationsPerPart stations goes as `parts`;
//   * a query on robot/<id>/map/keyframe (a MapRequest, as on map/tiles) is answered with every keyframe of the map, one Keyframe a
//     reply: those of the map that was loaded, which are never announced again, and this run's (answer_keyframes). A reply goes to the asker
//     alone, so no other subscriber, recorder or ring takes an old keyframe for a new one. Its pose is the CURRENT one: a station's keyframe
//     stands where its station does now, after the corrections (the body was still: the announced pose was the station's then).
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
  std::uint64_t answers = 0, answered_keyframes = 0;  // queries on map/keyframe answered to the end, and the keyframes sent for them
  std::size_t largest = 0;
};

constexpr int kNoCamera = -1;

// A keyframe of the map, for the answer to a query: one that was loaded with the map or was announced in this run.
struct HeldKeyframe {
  std::uint32_t id = 0, station_id = 0;
  float x = 0, y = 0, yaw = 0, pan_rad = 0;  // the pose for a keyframe whose station is not in the table (a single view)
  std::uint64_t capture_wall_ns = 0;
  int camera = 0;  // 0 the run's own, k the k-th of load()'s cameras (from 1), kNoCamera: not known
};

// How many keyframes one pass of the bus thread sends for a query: about 2 KB, and the pose goes out between passes (5 ms apart), so a map
// of 600 keyframes (150 KB) takes about 0.4 s.
constexpr std::size_t kAnswerKeyframesPerPass = 8;

class StationPublisher {
 public:
  StationPublisher(std::string map_id, std::string url_base, const CameraMsg& camera, std::int64_t period_ns = 30000000000LL)
      : map_id_(std::move(map_id)), url_base_(std::move(url_base)), camera_(camera), period_ns_(period_ns) {
    if (map_id_.size() > kMaxMapIdBytes) map_id_.resize(kMaxMapIdBytes);
    buf_.resize(kMaxStationsBytes);
  }

  // The stations of a map that was loaded: sent once at the start. Its keyframes (loaded_keyframes.hpp) are not announced, only held for a query.
  void load(const std::vector<StationMsg>& stations, std::uint64_t revision, std::vector<HeldKeyframe> keyframes = {}, std::vector<CameraMsg> cameras = {}) {
    table_ = stations;
    revision_ = revision;
    due_ = !table_.empty();
    held_ = std::move(keyframes);
    cameras_ = std::move(cameras);
  }

  // Whether a query on map/keyframe (its payload: a MapRequest) is for the map this run is on. Any other is not answered.
  bool asks_for_this_map(const unsigned char* payload, std::size_t len) const {
    MapRequest r;
    if (!decode_map_request(payload, len, &r) || r.names_saved_map() || r.map_id_too_long) return false;
    return r.map_id_len == 0 || map_id_.compare(0, std::string::npos, r.map_id, r.map_id_len) == 0;
  }

  // The next part of the answer to a query: at most `max` keyframes from the *next-th on (0 at first), each one Reply. True when the
  // answer is whole, or the asker is gone (a reply failed). One announced while an answer is under way is in it.
  template <class Reply>
  bool answer_keyframes(std::size_t* next, std::size_t max, Reply&& reply, bool synced, std::int64_t wall_now) {
    for (std::size_t n = 0; n < max && *next < held_.size(); ++n) {
      const HeldKeyframe& h = held_[(*next)++];
      const std::string url = url_of(h.id);
      KeyframeMsg k;
      k.source_time_ns = static_cast<std::uint64_t>(wall_now);
      k.synced = synced;
      k.seq = ++answer_seq_;  // (a count of its own: the announcements' has no gap for it)
      k.map_id = map_id_.c_str();
      k.id = h.id;
      k.station_id = h.station_id;
      k.x = h.x;
      k.y = h.y;
      k.yaw = h.yaw;
      for (const StationMsg& s : table_)
        if (s.id == h.station_id) {
          k.x = s.x;
          k.y = s.y;
          k.yaw = s.yaw;
          break;
        }
      k.pan_rad = h.pan_rad;
      k.capture_ns = h.capture_wall_ns;
      k.have_camera = h.camera >= 0 && static_cast<std::size_t>(h.camera) <= cameras_.size();
      if (k.have_camera) k.camera = h.camera == 0 ? camera_ : cameras_[static_cast<std::size_t>(h.camera) - 1];
      k.url = url.c_str();
      k.map_revision = revision_;
      unsigned char out[kMaxKeyframeBytes];
      const std::size_t len = encode_keyframe(k, out, sizeof out);
      if (len == 0) {
        ++stats_.encode_failures;
        continue;
      }
      if (!reply(out, len)) return true;
      ++stats_.answered_keyframes;
    }
    if (*next < held_.size()) return false;
    ++stats_.answers;
    return true;
  }

  std::size_t keyframes() const { return held_.size(); }

  std::size_t stations() const { return table_.size(); }
  const StationPubStats& stats() const { return stats_; }
  const std::string& url_base() const { return url_base_; }

  // Takes what the keeper queued and sends what is due. PutSt/PutKf: bool(const unsigned char*, size_t).
  template <class PutSt, class PutKf>
  bool poll(SpscRing<KeepMsg>& ring, PutSt&& put_stations, PutKf&& put_keyframe, bool synced, std::int64_t boot_now, std::int64_t wall_now) {
    bool sent = false;
    while (const KeepMsg* m = ring.front()) {
      if (m->kind == KeepMsg::kKeyframe) {
        HeldKeyframe h;
        h.id = m->kf_id;
        h.station_id = m->kf_station;
        h.x = m->x;
        h.y = m->y;
        h.yaw = m->yaw;
        h.pan_rad = m->pan_rad;
        h.capture_wall_ns = m->capture_wall_ns;
        held_.push_back(h);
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
  std::string url_of(std::uint32_t id) const { return url_base_ + "/keyframes/" + std::to_string(id) + ".jpg"; }

  template <class Put>
  bool send_keyframe(const KeepMsg& m, Put&& put, bool synced, std::int64_t wall_now) {
    const std::string url = url_of(m.kf_id);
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
  std::vector<HeldKeyframe> held_;
  std::vector<CameraMsg> cameras_;
  std::vector<unsigned char> buf_;
  std::uint64_t revision_ = 0, st_seq_ = 0, kf_seq_ = 0, answer_seq_ = 0;
  std::int64_t last_graph_ns_ = 0;
  bool due_ = false;
  StationPubStats stats_;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_STATION_PUBLISHER_HPP
