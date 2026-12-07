// pi/slam/map_service.hpp: the sonar mapper (mapper.hpp) as a live stage of roverslam, and the hand-over of what
// it makes to the bus thread. No zenoh and no clock of its own in here: the tests drive it with their own.
//
//   rs-core   the library. For each frame's pose and for every State it pushes one MapEvent (a copy of the
//             numbers the mapper takes) into an SpscRing and goes on: no allocation, no lock, no wait; a
//             full ring drops the event and counts it.
//   rs-map    MapWorker::step(): pops the events IN THE ORDER rs-core made them and gives them to the Mapper
//             (the same calls, in the same order, as MapFeed makes for slam-replay --map, so the map is
//             the one the replay of the same recording makes), and once a second turns the tiles that changed
//             into a batch for the bus thread.
//   rs-bus    MapPublisher (map_publisher.hpp): takes the batches, keeps its own copy of the map (the mirror),
//             and encodes and puts the messages.
//
// WHY A THREAD OF ITS OWN. The mapper costs about 5 us a reading on a fast host and up to 95 us in the frame
// a window closes; rs-core spends most of a 67 ms frame in the tracker. The cost would fit, but rs-core is
// the one thread whose latency is the pose's latency, and the design (docs/slam.md, "Using the whole Pi")
// gives the map a stage of its own beside it: four cores, the fourth left to roverd and rovercam, so a fifth
// thread that sleeps most of the time is cheaper than a stall in rs-core.
//
// WHY ONE EVENT RING. The mapper applies a reading when a pose after its time has arrived, and a reading's pan
// angle is interpolated between the States around it, so the result depends on which events had arrived when;
// two rings with timing of their own would make the map differ run to run. One ring, in rs-core's own order
// (which is what replay's MapFeed sees), makes the map a function of the events alone.
//
// THE HAND-OVER OF THE MAP (a snapshot scheme). Only rs-map ever touches the grid. Once a second it copies the
// tiles that changed since its last batch (4 KB each) into a second SpscRing, each as a MapTileMsg, followed by
// one end marker that carries the map's revision and the time of the newest change. The bus thread takes a
// batch only when its end marker has arrived (SpscRing::peek), so what it holds is always the whole of a
// revision: it never sees a half-written tile or half a batch, and a query answered between two batches
// is the map as of the last one. A batch is pushed only when the ring has room for every tile the grid holds
// and the marker, so a tile is never lost; if the bus thread has not been taking batches the push waits (and
// is counted) and the mapper goes on.
#ifndef ROVER_SLAM_MAP_SERVICE_HPP
#define ROVER_SLAM_MAP_SERVICE_HPP

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>

#include "frame_origin.hpp"
#include "frame_result.hpp"
#include "mapper.hpp"
#include "state_decode.hpp"
#include "slam_lib.hpp"
#include "spsc_ring.hpp"
#include "station.hpp"

namespace rover {
namespace slam {

// The mapper's settings from the library's: the head's place, the pan's sign and lag (slam_pan_lag_ms, else the wheel lag
// that was measured on the pan: slam_wheel_lag_ms). slam-replay --map and roverslam both take them from here.
inline MapConfig map_config_from(const CoreConfig& c) {
  MapConfig m;
  m.head_ahead_m = c.odom.head_ahead_m;
  m.pan_sign = c.pan_sign;
  m.pan_lag_ns = c.pan_lag_ns != 0 ? c.pan_lag_ns : static_cast<std::int64_t>(c.odom.wheel_lag_ns);
  m.floor.camera = c.camera;  // (the camera's floor stays off until asked: floor.enabled)
  return m;
}

// What rs-core hands the mapper: a frame's pose, or a State's pan and range.
struct MapEvent {  // NOLINT(clang-analyzer-optin.performance.Padding)
  std::int64_t t_ns = 0;
  bool is_pose = false;
  PoseIn pose;
  bool have_pan = false, have_range = false;
  float pan_deg = 0, range_cm = 0;  // as State carries them (float): the mapper takes them as doubles
};

// What rs-map hands the bus thread: a changed tile, then (ending the batch) a marker.
struct MapTileMsg {  // NOLINT(clang-analyzer-optin.performance.Padding)
  enum Kind : std::uint8_t { kTile = 1, kEnd = 2 };
  std::uint8_t kind = 0;
  std::int32_t tx = 0, ty = 0;
  std::uint64_t revision = 0;          // tile: the revision it changed in. end: the map's revision after this batch
  std::int64_t change_boot_ns = 0;     // end: boot time of the newest event that changed the map in this batch
  std::uint32_t tiles = 0;             // end: how many tiles the batch holds
  std::int8_t cells[TileGrid::kTileCells];  // not initialised: a ring's pages are not touched until used
};

// The StateTap and result hook that rs-core calls: one event each, pushed to the ring.
class MapEventTap : public StateTap {
 public:
  explicit MapEventTap(SpscRing<MapEvent>* ring) : ring_(ring) {}
  void on_state(std::int64_t t_ns, const BusState& s) override {
    if (MapEvent* e = ring_->claim()) {
      e->t_ns = t_ns;
      e->is_pose = false;
      e->have_pan = s.have_pan;
      e->pan_deg = s.pan_applied_deg;
      e->have_range = s.have_range;
      e->range_cm = s.range_cm;
      ring_->publish();
    }
  }
  // A frame's result: its pose when the filter has one (as MapFeed does).
  void on_result(const FrameResult& r) {
    if (!r.odom.valid) return;
    if (MapEvent* e = ring_->claim()) {
      e->is_pose = true;
      e->pose = pose_from(r.odom);
      e->pose.t_ns = r.t_ns;
      e->t_ns = r.t_ns;
      ring_->publish();
    }
  }

 private:
  SpscRing<MapEvent>* ring_;
};

// Who is told a station is complete, on rs-map, with the mapper as it stands (the grid belongs to this thread, so a
// handler may read it), and again when the run ends cleanly (station_keeper.hpp).
class StationHandler {
 public:
  virtual ~StationHandler() = default;
  virtual void on_station(const Station& s, const Mapper& m, const PoseIn& last_pose, bool have_last) = 0;
  virtual void on_finish(const Mapper& m, const PoseIn& last_pose, bool have_last) = 0;
};

struct MapWorkerStats {
  std::uint64_t events = 0;             // taken from the ring
  std::uint64_t batches = 0;            // published
  std::uint64_t batch_tiles = 0;        // tiles in them, all
  std::uint64_t deferred = 0;           // a batch was due but the ring had no room (the bus thread was not taking them)
  std::uint64_t tile_drops = 0;         // a tile did not fit although room was checked (never)
  std::int64_t publish_ns_sum = 0, publish_ns_max = 0;  // one batch: the changed tiles copied into the ring
  std::int64_t step_ns_max = 0;         // the longest pass over the events that were waiting
};

// The mapper, the rings and the rule of when to publish. step() is what the thread loops on.
class MapWorker : private MapSink {
 public:
  MapWorker(const MapConfig& cfg, std::size_t event_capacity = 2048, std::int64_t publish_period_ns = 1000000000)
      : mapper_(cfg), events_(event_capacity), tiles_(cfg.max_tiles + 8), period_ns_(publish_period_ns) {
    mapper_.set_sink(this);
  }

  SpscRing<MapEvent>& events() { return events_; }      // producer: rs-core
  SpscRing<MapTileMsg>& tiles() { return tiles_; }      // consumer: the bus thread
  const Mapper& mapper() const { return mapper_; }
  Mapper* mapper_for_feed() { return &mapper_; }  // the camera's floor feed (floor_feed.hpp): rs-map's own, called only from this thread
  const MapWorkerStats& stats() const { return stats_; }
  void set_clock(MapClockFn c) { mapper_.set_clock(c); clock_ = c; }

  // Before the thread starts: the map this run goes on with (its tiles), where the filter's frame is in it (FrameOrigin),
  // and the station detector with the one that is told of each station (null: no stations). The detector sees the poses
  // and States the mapper sees, in the same order, so stations are a function of the events alone.
  bool load_map(const TileGrid& g) { return mapper_.load_grid(g); }
  void set_origin(const FrameOrigin& o) { origin_ = o; }
  void enable_stations(const StationConfig& cfg, std::uint32_t first_id, bool have_last, double lx, double ly, double lh, StationHandler* h) {
    det_.reset(new StationDetector(cfg, first_id));
    handler_ = h;
    if (have_last) det_->set_last_station(lx, ly, lh);
  }
  const StationDetector* stations() const { return det_.get(); }

  // One pass: the events that are waiting go to the mapper, and a batch goes to the bus thread when one is due
  // (publish_on and a second since the last, and the map changed). `now_ns` is the caller's clock. True when it
  // did something.
  bool step(std::int64_t now_ns, bool publish_on) {
    bool any = false;
    const std::int64_t t0 = clock_ != nullptr ? clock_() : 0;
    while (MapEvent* e = events_.front()) {
      any = true;
      ++stats_.events;
      last_event_ns_ = e->t_ns;
      const std::uint64_t used = mapper_.grid().revision();
      if (e->is_pose) {
        PoseIn p = e->pose;
        if (origin_.on) {
          origin_.apply(&p.x, &p.y, &p.heading, p.cov);
          p.var_x = p.cov[0];
          p.var_y = p.cov[4];
          p.var_h = p.cov[8];
        }
        mapper_.on_pose(p);
        if (p.valid) {
          last_pose_ = p;
          have_last_ = true;
        }
        if (det_) det_->on_pose(p);
      } else {
        mapper_.on_state(e->t_ns, e->have_pan, static_cast<double>(e->pan_deg), e->have_range, static_cast<double>(e->range_cm));
        if (det_) det_->on_state(e->t_ns, e->have_pan, static_cast<double>(e->pan_deg), e->have_range, static_cast<double>(e->range_cm));
      }
      if (mapper_.grid().revision() != used) newest_change_ns_ = e->t_ns;  // the grid's own revision: what a tile saw
      events_.pop();
      if (det_ && det_->pending() != nullptr) {
        if (handler_ != nullptr) handler_->on_station(*det_->pending(), mapper_, last_pose_, have_last_);
        det_->clear_pending();
      }
    }
    if (clock_ != nullptr && any) {
      const std::int64_t dt = clock_() - t0;
      if (dt > stats_.step_ns_max) stats_.step_ns_max = dt;
    }
    if (publish_on && (!have_published_ || now_ns - last_publish_ns_ >= period_ns_)) any = publish_if_changed(now_ns) || any;
    return any;
  }

  // The input has ended: the mapper puts on the map what the last pose allows, and the last batch goes out.
  void finish(std::int64_t now_ns, bool publish_on) {
    step(now_ns, false);
    const std::uint64_t before = mapper_.grid().revision();
    mapper_.finish();
    if (mapper_.grid().revision() != before) newest_change_ns_ = last_event_ns_;  // what the last pose allowed: as new as the last event
    if (det_) {
      det_->finish(last_event_ns_);
      if (det_->pending() != nullptr) {
        if (handler_ != nullptr) handler_->on_station(*det_->pending(), mapper_, last_pose_, have_last_);
        det_->clear_pending();
      }
    }
    if (handler_ != nullptr) handler_->on_finish(mapper_, last_pose_, have_last_);
    if (publish_on) publish_if_changed(now_ns);
  }

 private:
  // The changed tiles as a batch, when the map has changed since the last one and the ring has room.
  bool publish_if_changed(std::int64_t now_ns) {
    if (mapper_.grid().revision() == mapper_.published_revision()) return false;
    const std::size_t need = mapper_.grid().tiles() + 1;
    if (tiles_.capacity() - tiles_.size() < need) {
      ++stats_.deferred;
      return false;
    }
    const std::int64_t t0 = clock_ != nullptr ? clock_() : 0;
    batch_tiles_ = 0;
    mapper_.publish();  // on_tile for each changed tile, then on_published
    have_published_ = true;
    last_publish_ns_ = now_ns;
    ++stats_.batches;
    if (clock_ != nullptr) {
      const std::int64_t dt = clock_() - t0;
      stats_.publish_ns_sum += dt;
      if (dt > stats_.publish_ns_max) stats_.publish_ns_max = dt;
    }
    return true;
  }

  void on_tile(int tx, int ty, std::uint64_t revision, const std::int8_t* cells) override {
    MapTileMsg* m = tiles_.claim();
    if (m == nullptr) {
      ++stats_.tile_drops;
      return;
    }
    m->kind = MapTileMsg::kTile;
    m->tx = tx;
    m->ty = ty;
    m->revision = revision;
    std::memcpy(m->cells, cells, sizeof m->cells);
    tiles_.publish();
    ++batch_tiles_;
    ++stats_.batch_tiles;
  }

  void on_published(std::uint64_t revision, const MapBounds&) override {
    MapTileMsg* m = tiles_.claim();
    if (m == nullptr) {
      ++stats_.tile_drops;
      return;
    }
    m->kind = MapTileMsg::kEnd;
    m->revision = revision;
    m->change_boot_ns = newest_change_ns_;
    m->tiles = batch_tiles_;
    tiles_.publish();
  }

  Mapper mapper_;
  SpscRing<MapEvent> events_;
  SpscRing<MapTileMsg> tiles_;
  std::int64_t period_ns_;
  MapClockFn clock_ = nullptr;
  FrameOrigin origin_;
  std::unique_ptr<StationDetector> det_;
  StationHandler* handler_ = nullptr;
  PoseIn last_pose_;
  bool have_last_ = false;
  bool have_published_ = false;
  std::int64_t last_publish_ns_ = 0;
  std::int64_t newest_change_ns_ = 0;
  std::int64_t last_event_ns_ = 0;
  std::uint32_t batch_tiles_ = 0;
  MapWorkerStats stats_;
};

// Every tile the grid holds, to a sink (a debugging dump: slam-replay's tile files), with the map's revision.
inline void dump_grid(const Mapper& m, MapSink* sink) {
  m.grid().for_each_changed_since(0, [&](int tx, int ty, const std::int8_t* cells) {
    sink->on_tile(tx, ty, m.grid().tile_revision(tx, ty), cells);
  });
  sink->on_published(m.grid().revision(), m.bounds());
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_MAP_SERVICE_HPP
