// pi/slam/bus_source.hpp: the rover's messages from the bus. roverslam is a listener like any other: it
// opens a zenoh session (robo-control's core/include/robo/bus_env.hpp, the bus settings from the
// environment) and subscribes to the robot's State, the commands (Intent), its Events and its
// ControlState; each message goes, with the boot-clock time its callback ran at, to BusIngest, which
// copies it into the core's and the recorder's queues. This is the only roverslam file that includes
// zenoh; everything else is built and tested without it.
//
// The callbacks run on zenoh's own threads and allocate the message's payload string once (zenoh's
// as_string); that is the bus thread's cost, not the frame path's.
//
// It also publishes: put_pose() puts the already-encoded PoseEstimate (pose_encode.hpp) on the robot's
// pose topic, best effort, called only from the bus thread (main.cpp) with bytes encoded into its own buffer.
// With a ring (set_ring, rec_ring.hpp) every message on pose, map/* and rec/* is numbered (Header.stream, seq) and
// kept there before it is put, and rec/status and the rec/replay queryable are declared with the record's publishers.
#ifndef ROVER_SLAM_BUS_SOURCE_HPP
#define ROVER_SLAM_BUS_SOURCE_HPP

#include <time.h>

#include <algorithm>
#include <cstdlib>
#include <deque>
#include <exception>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "robo/bus_env.hpp"
#include "zenoh.hxx"

#include "boot_clock.hpp"
#include "messages.hpp"
#include "rec_publish.hpp"
#include "rec_ring.hpp"
#include "slam_app.hpp"

namespace rover {
namespace slam {

class ZenohBus {
 public:
  ZenohBus() = default;
  ZenohBus(const ZenohBus&) = delete;
  ZenohBus& operator=(const ZenohBus&) = delete;
  ~ZenohBus() { close(); }

  // Opens the session and subscribes. roverd, on this machine, listens on tcp/[::]:7447: without
  // ROBO_ZENOH_CONNECT in the environment this connects there. False, with a message, when the
  // session cannot be opened.
  // With `publish_pose` it also declares the publisher of robot/<id>/pose (best effort, dropped on
  // congestion, as robo-control's bus_env.hpp says for that topic).
  // With `publish_map` it declares the publisher of robot/<id>/map/tiles (reliable, dropped on congestion) and a
  // queryable on the same key, which answers a MapRequest with the whole map (take_map_query, reply_map).
  // With `publish_control` it declares the publishers of robot/<id>/control/request, cmd/intent and cmd/home, for
  // the explorer (explore_service.hpp), which holds control as an agent; they are the topics' own QoS.
  bool open(const std::string& robot_id, BusIngest* ingest, const std::string& connect, std::string* err,
            bool publish_pose = false, bool publish_map = false, bool publish_control = false, bool publish_stations = false) {
    try {
      if (!connect.empty()) ::setenv("ROBO_ZENOH_CONNECT", connect.c_str(), 0);
      session_.emplace(robo::bus::open_session_from_env());
      if (publish_pose) pose_pub_.emplace(robo::bus::declare_robot_publisher(*session_, robot_id, robo::bus::TOPIC_POSE));
      if (publish_control) {
        ctl_pub_.emplace(robo::bus::declare_robot_publisher(*session_, robot_id, "control/request"));
        intent_pub_.emplace(robo::bus::declare_robot_publisher(*session_, robot_id, "cmd/intent"));
        home_pub_.emplace(robo::bus::declare_robot_publisher(*session_, robot_id, "cmd/home"));
        // The console's way to the explore service: its MapStatus out (reliable, dropped on congestion by robo-control's core when it
        // knows the topic), its MapCommands in (below).
        status_pub_.emplace(robo::bus::declare_robot_publisher(*session_, robot_id, "map/status"));
        // The explore director's offer (ExploreCandidates, rover-bot#148): out here, its ExploreChoice in below.
        candidates_pub_.emplace(robo::bus::declare_robot_publisher(*session_, robot_id, robo::bus::TOPIC_MAP_CANDIDATES));
      }
      if (publish_map) {
        map_pub_.emplace(robo::bus::declare_robot_publisher(*session_, robot_id, robo::bus::TOPIC_MAP_TILES));
        // What the camera believes it sees, for the console's overlay (camera_view.hpp): reliable, dropped on congestion.
        camera_view_pub_.emplace(robo::bus::declare_robot_publisher(*session_, robot_id, robo::bus::TOPIC_MAP_CAMERA_VIEW));
        // The callback runs on zenoh's thread: it only keeps a handle on the query (the answer is made on the bus
        // thread, which owns the map's mirror). A query's replies are sent from any thread until its last handle is dropped.
        map_query_.emplace(session_->declare_queryable(
            zenoh::KeyExpr(robo::bus::robot_key(robot_id, robo::bus::TOPIC_MAP_TILES)),
            [this](zenoh::Query& q) {
              std::lock_guard<std::mutex> lock(query_mu_);
              if (queries_.size() < kMaxPendingQueries) queries_.push_back(q.clone());
            },
            zenoh::closures::none));
        // The driven path (MapTrail, rover-bot#163), the tiles' way: pushed when it changed, the whole of it on a query on the same key.
        trail_pub_.emplace(robo::bus::declare_robot_publisher(*session_, robot_id, robo::bus::TOPIC_MAP_TRAIL));
        trail_query_.emplace(session_->declare_queryable(
            zenoh::KeyExpr(robo::bus::robot_key(robot_id, robo::bus::TOPIC_MAP_TRAIL)),
            [this](zenoh::Query& q) {
              std::lock_guard<std::mutex> lock(query_mu_);
              if (trail_queries_.size() < kMaxPendingQueries) trail_queries_.push_back(q.clone());
            },
            zenoh::closures::none));
      }
      if (publish_stations) {
        stations_pub_.emplace(robo::bus::declare_robot_publisher(*session_, robot_id, robo::bus::TOPIC_MAP_STATIONS));
        keyframe_pub_.emplace(robo::bus::declare_robot_publisher(*session_, robot_id, robo::bus::TOPIC_MAP_KEYFRAME));
        // A keyframe is announced once, when it is taken; a query on the same key is answered with all the map's, the loaded ones too (rover-bot#164).
        keyframe_query_.emplace(session_->declare_queryable(
            zenoh::KeyExpr(robo::bus::robot_key(robot_id, robo::bus::TOPIC_MAP_KEYFRAME)),
            [this](zenoh::Query& q) {
              std::lock_guard<std::mutex> lock(query_mu_);
              if (keyframe_queries_.size() < kMaxPendingQueries) keyframe_queries_.push_back(q.clone());
            },
            zenoh::closures::none));
      }
      struct Topic {
        const char* name;
        std::uint16_t kind;
      };
      const Topic topics[] = {{"state", kEvState},
                              {"cmd/intent", kEvIntent},
                              {"event", kEvBusEvent},
                              {"control/state", kEvControl},
                              {"map/command", kEvMapCommand},
                              {robo::bus::TOPIC_MAP_CHOICE, kEvMapChoice}};
      for (const Topic& t : topics) {
        if ((t.kind == kEvMapCommand || t.kind == kEvMapChoice) && !publish_control) continue;  // only the explore service reads them
        const std::uint16_t kind = t.kind;
        subs_.push_back(session_->declare_subscriber(
            zenoh::KeyExpr(robo::bus::robot_key(robot_id, t.name)),
            [ingest, kind](zenoh::Sample& sample) {
              const std::int64_t t_ns = boot_ns();
              const std::string bytes = sample.get_payload().as_string();
              ingest->on_message(kind, t_ns, reinterpret_cast<const unsigned char*>(bytes.data()), bytes.size());
            },
            zenoh::closures::none));
      }
      // The ring's topics (rec_ring.hpp): every one this process publishes on that a subscriber may ask for again.
      if (pose_pub_) pose_rt_ = ring_topic(robo::bus::TOPIC_POSE);
      if (map_pub_) map_rt_ = ring_topic(robo::bus::TOPIC_MAP_TILES);
      if (camera_view_pub_) camera_view_rt_ = ring_topic(robo::bus::TOPIC_MAP_CAMERA_VIEW);
      if (trail_pub_) trail_rt_ = ring_topic(robo::bus::TOPIC_MAP_TRAIL);
      if (status_pub_) status_rt_ = ring_topic("map/status");
      if (candidates_pub_) candidates_rt_ = ring_topic(robo::bus::TOPIC_MAP_CANDIDATES);
      if (stations_pub_) stations_rt_ = ring_topic(robo::bus::TOPIC_MAP_STATIONS);
      if (keyframe_pub_) keyframe_rt_ = ring_topic(robo::bus::TOPIC_MAP_KEYFRAME);
      return true;
    } catch (const std::exception& e) {
      *err = e.what();
      close();
      return false;
    }
  }

  // The ring that numbers and keeps what this bus publishes on the ringed topics (pose, map/*, rec/*); set before open(), it
  // outlives the session. Without one nothing is numbered here (the rec/ topics are numbered by their publisher all the same).
  void set_ring(rec::Ring* ring) { ring_ = ring; }

  // One PoseEstimate (already serialised) on robot/<id>/pose. Call from one thread (the bus thread):
  // zenoh copies the bytes once. False when there is no publisher or zenoh refused it.
  bool put_pose(const unsigned char* data, std::size_t len) { return put_on(pose_pub_, pose_rt_, data, len); }

  // One control message of the explorer (already serialised): which = 1 control/request, 3 intent, 4 home (the
  // ExploreOutKind numbers; 2 is a release, also a control/request). From the bus thread only.
  bool put_control(int which, const unsigned char* data, std::size_t len) {
    std::optional<zenoh::Publisher>& pub = (which == 3) ? intent_pub_ : (which == 4) ? home_pub_ : ctl_pub_;
    if (!pub) return false;
    zenoh::ZResult err = 0;
    pub->put(zenoh::Bytes(std::string_view(reinterpret_cast<const char*>(data), len)),
             zenoh::Publisher::PutOptions::create_default(), &err);
    return err == 0;
  }

  // One MapStatus (already serialised) on robot/<id>/map/status. From the bus thread only.
  bool put_status(const unsigned char* data, std::size_t len) { return put_on(status_pub_, status_rt_, data, len); }
  // One ExploreCandidates (already serialised) on robot/<id>/map/candidates. From the bus thread only.
  bool put_candidates(const unsigned char* data, std::size_t len) { return put_on(candidates_pub_, candidates_rt_, data, len); }

  // One MapTiles (already serialised) on robot/<id>/map/tiles. From the bus thread only.
  bool put_map(const unsigned char* data, std::size_t len) { return put_on(map_pub_, map_rt_, data, len); }

  // One CameraView (already serialised) on robot/<id>/map/camera_view. From the bus thread only.
  bool put_camera_view(const unsigned char* data, std::size_t len) { return put_on(camera_view_pub_, camera_view_rt_, data, len); }

  // One MapStations on robot/<id>/map/stations, one Keyframe on robot/<id>/map/keyframe. From the bus thread only.
  bool put_stations(const unsigned char* data, std::size_t len) { return put_on(stations_pub_, stations_rt_, data, len); }
  bool put_keyframe(const unsigned char* data, std::size_t len) { return put_on(keyframe_pub_, keyframe_rt_, data, len); }

  // The oldest query on the map's key that has not been answered, or none. From the bus thread only.
  std::optional<zenoh::Query> take_map_query() {
    std::lock_guard<std::mutex> lock(query_mu_);
    if (queries_.empty()) return std::nullopt;
    std::optional<zenoh::Query> q(std::move(queries_.front()));
    queries_.pop_front();
    return q;
  }
  // One MapTrail (already serialised) on robot/<id>/map/trail. From the bus thread only.
  bool put_trail(const unsigned char* data, std::size_t len) { return put_on(trail_pub_, trail_rt_, data, len); }

  // The run's record (rec_publish.hpp): the publishers of rec/events, rec/frames, rec/run and rec/table/<name>, declared after open()
  // on the bus thread, before the publishing thread (rs-rec) starts; put_rec is called from that thread only, until it has ended.
  bool open_record(const std::string& robot_id, std::string* err) {
    if (!session_) return false;
    try {
      for (int t = 0; t < rec::kTopics; ++t) {
        rec_pubs_[t].emplace(robo::bus::declare_robot_publisher(*session_, robot_id, rec::topic_name(t)));
        rec_rt_[t] = ring_topic(rec::topic_name(t).c_str());
      }
      if (ring_ != nullptr) {
        // rec/status and rec/replay (rec_ring.hpp): the queryable's callback, on zenoh's thread, only keeps a handle on the
        // query; the replay thread answers it (take_replay_query, reply_map), one at a time.
        rec_status_pub_.emplace(robo::bus::declare_robot_publisher(*session_, robot_id, robo::bus::TOPIC_REC_STATUS));
        rec_status_rt_ = ring_topic(robo::bus::TOPIC_REC_STATUS);
        replay_query_.emplace(session_->declare_queryable(
            zenoh::KeyExpr(robo::bus::robot_key(robot_id, robo::bus::TOPIC_REC_REPLAY)),
            [this](zenoh::Query& q) {
              std::lock_guard<std::mutex> lock(query_mu_);
              if (replay_queries_.size() < kMaxPendingQueries) replay_queries_.push_back(q.clone());
            },
            zenoh::closures::none));
      }
      return true;
    } catch (const std::exception& e) {
      *err = e.what();
      for (auto& p : rec_pubs_) p.reset();
      rec_status_pub_.reset();
      replay_query_.reset();
      return false;
    }
  }
  // One RecordStatus (rec_ring.hpp) on robot/<id>/rec/status, numbered and kept by the ring. From the record's thread.
  bool put_rec_status(const unsigned char* data, std::size_t len) { return put_on(rec_status_pub_, rec_status_rt_, data, len); }
  // The oldest rec/replay query not yet answered, or none (answer it with reply_map). From the replay thread only.
  std::optional<zenoh::Query> take_replay_query() {
    std::lock_guard<std::mutex> lock(query_mu_);
    if (replay_queries_.empty()) return std::nullopt;
    std::optional<zenoh::Query> q(std::move(replay_queries_.front()));
    replay_queries_.pop_front();
    return q;
  }
  bool put_rec(int topic, const unsigned char* data, std::size_t len) {
    if (topic < 0 || topic >= rec::kTopics) return false;
    return put_on(rec_pubs_[topic], rec_rt_[topic], data, len);
  }
  // The oldest query on the trail's key that has not been answered, or none (answer it with reply_map). From the bus thread only.
  std::optional<zenoh::Query> take_trail_query() {
    std::lock_guard<std::mutex> lock(query_mu_);
    if (trail_queries_.empty()) return std::nullopt;
    std::optional<zenoh::Query> q(std::move(trail_queries_.front()));
    trail_queries_.pop_front();
    return q;
  }
  // The oldest query on the keyframes' key that has not been answered, or none (answer it with reply_map). From the bus thread only.
  std::optional<zenoh::Query> take_keyframe_query() {
    std::lock_guard<std::mutex> lock(query_mu_);
    if (keyframe_queries_.empty()) return std::nullopt;
    std::optional<zenoh::Query> q(std::move(keyframe_queries_.front()));
    keyframe_queries_.pop_front();
    return q;
  }
  // The query's payload (a serialised MapRequest; empty when it has none).
  static std::string query_payload(const zenoh::Query& q) {
    const auto p = q.get_payload();
    return p ? p->get().as_string() : std::string();
  }
  // One reply to the query, on its key. The asker collects every reply until the query's last handle is dropped.
  static bool reply_map(const zenoh::Query& q, const unsigned char* data, std::size_t len) {
    zenoh::ZResult err = 0;
    q.reply(q.get_keyexpr(), zenoh::Bytes(std::string_view(reinterpret_cast<const char*>(data), len)),
            zenoh::Query::ReplyOptions::create_default(), &err);
    return err == 0;
  }

  // Undeclares the subscribers (waiting for callbacks in flight) and the publishers, then closes the session.
  void close() {
    subs_.clear();
    map_query_.reset();
    trail_query_.reset();
    keyframe_query_.reset();
    replay_query_.reset();
    {
      std::lock_guard<std::mutex> lock(query_mu_);
      queries_.clear();
      trail_queries_.clear();
      keyframe_queries_.clear();
      replay_queries_.clear();
    }
    rec_status_pub_.reset();
    trail_pub_.reset();
    pose_pub_.reset();
    map_pub_.reset();
    camera_view_pub_.reset();
    ctl_pub_.reset();
    intent_pub_.reset();
    home_pub_.reset();
    status_pub_.reset();
    candidates_pub_.reset();
    for (auto& p : rec_pubs_) p.reset();
    stations_pub_.reset();
    keyframe_pub_.reset();
    session_.reset();
  }

 private:
  int ring_topic(const char* name) { return ring_ != nullptr ? ring_->topic_id(name) : -1; }

  // A ringed topic's message is numbered (Header.stream, seq) and kept by the ring first (rec_ring.hpp), then put as numbered.
  bool put_on(std::optional<zenoh::Publisher>& pub, int rt, const unsigned char* data, std::size_t len) {
    if (!pub) return false;
    if (ring_ != nullptr && rt >= 0) {
      thread_local std::vector<unsigned char> stamped;  // (one per publishing thread, grown once to the largest message)
      if (stamped.size() < len + 64) stamped.resize(std::max<std::size_t>(len + 64, 65536));
      timespec ts{};
      clock_gettime(CLOCK_REALTIME, &ts);
      const std::uint64_t wall = static_cast<std::uint64_t>(ts.tv_sec) * 1000000000ull + static_cast<std::uint64_t>(ts.tv_nsec);
      const std::size_t m = ring_->publish(rt, data, len, wall, stamped.data(), stamped.size());
      if (m > 0) {
        data = stamped.data();
        len = m;
      }
    }
    zenoh::ZResult err = 0;
    pub->put(zenoh::Bytes(std::string_view(reinterpret_cast<const char*>(data), len)), zenoh::Publisher::PutOptions::create_default(), &err);
    return err == 0;
  }
  std::optional<zenoh::Publisher> camera_view_pub_;
  std::optional<zenoh::Publisher> stations_pub_;
  std::optional<zenoh::Publisher> keyframe_pub_;
  std::optional<zenoh::Publisher> status_pub_;
  std::optional<zenoh::Publisher> candidates_pub_;
  static constexpr std::size_t kMaxPendingQueries = 8;
  std::optional<zenoh::Session> session_;
  std::optional<zenoh::Publisher> pose_pub_;
  std::optional<zenoh::Publisher> map_pub_;
  std::optional<zenoh::Publisher> ctl_pub_, intent_pub_, home_pub_;
  std::optional<zenoh::Queryable<void>> map_query_, trail_query_, keyframe_query_;
  std::optional<zenoh::Publisher> trail_pub_;
  std::optional<zenoh::Publisher> rec_pubs_[rec::kTopics];
  std::optional<zenoh::Publisher> rec_status_pub_;
  std::optional<zenoh::Queryable<void>> replay_query_;
  rec::Ring* ring_ = nullptr;
  int pose_rt_ = -1, map_rt_ = -1, camera_view_rt_ = -1, status_rt_ = -1, candidates_rt_ = -1, stations_rt_ = -1, keyframe_rt_ = -1,
      trail_rt_ = -1, rec_status_rt_ = -1;
  int rec_rt_[rec::kTopics] = {-1, -1, -1, -1, -1, -1, -1, -1, -1};
  std::mutex query_mu_;
  std::deque<zenoh::Query> queries_, trail_queries_, keyframe_queries_, replay_queries_;
  std::vector<zenoh::Subscriber<void>> subs_;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_BUS_SOURCE_HPP
