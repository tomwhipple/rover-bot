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

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>

#include "frame_origin.hpp"
#include "frame_result.hpp"
#include "mapper.hpp"
#include "state_decode.hpp"
#include "slam_lib.hpp"
#include "spsc_ring.hpp"
#include "station.hpp"
#include "trail_feed.hpp"
#include "view_keyframe.hpp"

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
  std::uint8_t layer = 0;              // tile: 0 occupancy, 1 surface, 2 stuck, 3 off_limits (the saved bytes of each; the publisher converts them)
  std::int32_t tx = 0, ty = 0;
  std::uint64_t revision = 0;          // tile: the MAP revision of the batch it changed in (one counter for every layer). end: the same, after this batch
  std::int64_t change_boot_ns = 0;     // end: boot time of the newest event that changed the map in this batch
  std::uint32_t tiles = 0;             // end: how many tiles the batch holds
  std::uint8_t redraw = 0;             // end: the grid was redrawn since the last batch (a corrected map): send it whole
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

// Who sees the events the mapper sees, on rs-map, and may ask for the MAP FRAME to move (the home marker's fix: home_service.hpp). A shift is a rigid
// transform of the map frame, applied on top of the correction C: poses from the next event on are in the new frame, and what was drawn stays where
// it was drawn (the map is not redrawn). The observer is told when it was applied, and when a correction changed the frame under it.
class MapObserver {
 public:
  virtual ~MapObserver() = default;
  virtual void on_state(std::int64_t t_ns, bool have_pan, double pan_deg) {
    (void)t_ns;
    (void)have_pan;
    (void)pan_deg;
  }
  // A valid pose in the map frame as it is now (every shift included). True with *shift set: the observer asks for the frame to move by it.
  virtual bool on_pose(const PoseIn& map_pose, FrameOrigin* shift) {
    (void)map_pose;
    (void)shift;
    return false;
  }
  virtual void on_frame_shifted(const FrameOrigin& total) { (void)total; }  // `total` the filter's frame in the map's after the shift
  virtual void on_frame_changed() {}                                        // a correction changed C
  // What the shift that on_pose just asked for is worth (the sighting's sigmas), for a handler that takes it as an anchor instead (StationHandler::on_home_anchor).
  struct ShiftDetail {
    double sigma_m = 0.1, sigma_turn = 0.05;
    bool heading = false;
  };
  virtual ShiftDetail shift_detail() const { return ShiftDetail(); }
};

// Who is told a station is complete, on rs-map, with the mapper as it stands (the grid belongs to this thread, so a
// handler may read it), and again when the run ends cleanly (station_keeper.hpp).
class StationHandler {
 public:
  virtual ~StationHandler() = default;
  // The station is in the ODOMETRY frame (the filter's frame carried by the saved map's origin, never corrected); `last_pose` is in the
  // MAP frame. The mapper is the handler's to re-anchor (Mapper::reanchor) or redraw (Mapper::adopt_redraw) when it corrects the stations.
  virtual void on_station(const Station& s, Mapper& m, const PoseIn& last_pose, bool have_last) = 0;
  virtual void on_finish(const Mapper& m, const PoseIn& last_pose, bool have_last) = 0;
  // The console asked for the map to be saved now (and named): a revision as the mapper stands. False with the reason in *why.
  // Every pass of rs-map (the keeper's start-up check of where the rover is, rest_check.hpp): the mapper as it stands, the newest map-frame pose and
  // the boot clock.
  virtual void on_idle(const Mapper& m, const PoseIn& last_pose, bool have_last, std::int64_t now_ns) {
    (void)m;
    (void)last_pose;
    (void)have_last;
    (void)now_ns;
  }
  virtual bool on_save(const Mapper& m, const PoseIn& last_pose, bool have_last, const char* name, std::string* why) {
    (void)m;
    (void)last_pose;
    (void)have_last;
    (void)name;
    *why = "this run keeps no saved map";
    return false;
  }
  // A view keyframe is asked for (view_keyframe.hpp: no run is on and the camera has a new, sharp view): keep and announce the frame at v.t_ns. Not a
  // station: nothing of the pose graph is touched. Default: nothing is kept.
  virtual void on_view(const ViewRequest& v, Mapper& m, const PoseIn& last_pose, bool have_last) {
    (void)v;
    (void)m;
    (void)last_pose;
    (void)have_last;
  }
  // The hand drive paused (view_keyframe.hpp take_idle): what it kept may be committed to the saved map.
  virtual void on_view_idle(const Mapper& m, const PoseIn& last_pose, bool have_last) {
    (void)m;
    (void)last_pose;
    (void)have_last;
  }
  // After on_station: the correction (map frame = c o odometry frame) when it changed, and whether the grid was redrawn. Once per change.
  virtual bool take_correction(double* cx, double* cy, double* ch, bool* redrawn) {
    (void)cx;
    (void)cy;
    (void)ch;
    (void)redrawn;
    return false;
  }
  // The home marker's fix has been agreed and the rover stands: the map frame should move by `shift` (a rigid transform in the map frame in force). A handler
  // that corrects the map through a pose graph returns TRUE and keeps the sighting as an anchor on the station it is about to make: the graph's solve is then
  // the only thing that moves the frame (never two competing jumps). FALSE (the default, and a shadow corrector, which applies nothing): the worker shifts the
  // frame itself, as it always did. `t_ns`: the boot time of the pose the sighting was held at.
  virtual bool on_home_anchor(const FrameOrigin& shift, const MapObserver::ShiftDetail& detail, std::int64_t t_ns) {
    (void)shift;
    (void)detail;
    (void)t_ns;
    return false;
  }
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
      : mapper_(cfg), events_(event_capacity), tiles_(cfg.max_tiles * (cfg.surface_layers ? 4 : 1) + 8), period_ns_(publish_period_ns) {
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
  bool load_map(const TileGrid& g) {
    trail_.clear();  // the path so far was not this map's
    return mapper_.load_grid(g);
  }
  // The driven path (trail_feed.hpp, rover-bot#163): rs-map adds to it; the bus thread takes snapshots of it.
  TrailFeed* trail() { return &trail_; }
  const TrailFeed* trail() const { return &trail_; }
  void set_origin(const FrameOrigin& o) { origin_ = o; }
  void enable_stations(const StationConfig& cfg, std::uint32_t first_id, bool have_last, double lx, double ly, double lh, StationHandler* h) {
    det_.reset(new StationDetector(cfg, first_id));
    handler_ = h;
    if (have_last) det_->set_last_station(lx, ly, lh);
    last_pose_ = PoseIn();
  }
  const StationDetector* stations() const { return det_.get(); }

  // The view keyframes (view_keyframe.hpp): the rule that asks the handler for a single-view keyframe while no run is on. Before the thread starts;
  // set_free() on rs-map's thread before each step (the explore service says whether a run is on).
  void enable_views(const ViewConfig& cfg) { view_.reset(new ViewKeyframer(cfg)); }
  void set_free_driving(bool free) {
    free_driving_ = free;
    if (view_) view_->set_free(free);
  }
  // While a verified start's check of a continued map runs (rover-bot#198), the pose is the saved one taken on trust and may be metres off (a rover
  // carried while it was off, until the home marker places it): the mapper draws nothing at it, as at a LOST pose. Before the thread starts, then
  // rs-map's thread (the check's outcome, a home fix).
  void hold_drawing(bool hold) { hold_drawing_ = hold; }
  bool drawing_held() const { return hold_drawing_; }
  const ViewKeyframer* views() const { return view_.get(); }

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
      const std::uint64_t used = mapper_.map_revision();
      if (e->is_pose) {
        PoseIn p = e->pose;  // the filter's
        if (origin_.on) {
          origin_.apply(&p.x, &p.y, &p.heading, p.cov);
          p.var_x = p.cov[0];
          p.var_y = p.cov[4];
          p.var_h = p.cov[8];
        }
        if (p.valid) {
          last_odo_ = p;
          have_last_ = true;
        }
        const PoseIn q = p;  // the odometry frame: the stations' and the corrector's
        if (corr_on_) {  // the map frame: what the mapper draws in
          corr_frame_.apply(&p.x, &p.y, &p.heading, p.cov);
          p.var_x = p.cov[0];
          p.var_y = p.cov[4];
          p.var_h = p.cov[8];
        }
        if (shift_.on) {  // the home marker's fixes, on top of the correction
          shift_.apply(&p.x, &p.y, &p.heading, p.cov);
          p.var_x = p.cov[0];
          p.var_y = p.cov[4];
          p.var_h = p.cov[8];
        }
        FrameOrigin ask;
        const bool asked = observer_ != nullptr && p.valid && observer_->on_pose(p, &ask);
        if (hold_drawing_) {  // (hold_drawing: the mapper's copy only)
          PoseIn h = p;
          h.flags |= kFlagLost;
          mapper_.on_pose(h);
        } else {
          mapper_.on_pose(p);
        }
        if (p.valid && (p.flags & kFlagLost) == 0) trail_.add(p.x, p.y, p.heading, p.t_ns, free_driving_);  // (nothing while the pose is LOST)
        if (p.valid) last_pose_ = p;
        if (view_ && p.valid) view_->on_pose(p);
        if (det_) det_->on_pose(q);
        if (asked) {
          // With the graph correcting the map, the sighting goes to it as an anchor and the frame moves once, by the graph's solve at the next station.
          // The observer is told the frame moved by what it asked (as it would have been) so that its bookkeeping and the filter's covariance go on as before.
          if (handler_ != nullptr && handler_->on_home_anchor(ask, observer_->shift_detail(), p.t_ns)) {
            ++anchors_;
            const FrameOrigin base = total_frame();
            observer_->on_frame_shifted(FrameOrigin::compose(ask, base));
          } else {
            apply_shift(ask);
          }
        }
      } else {
        if (observer_ != nullptr) observer_->on_state(e->t_ns, e->have_pan, static_cast<double>(e->pan_deg));
        mapper_.on_state(e->t_ns, e->have_pan, static_cast<double>(e->pan_deg), e->have_range, static_cast<double>(e->range_cm));
        if (det_) det_->on_state(e->t_ns, e->have_pan, static_cast<double>(e->pan_deg), e->have_range, static_cast<double>(e->range_cm));
        if (view_) view_->on_state(e->t_ns, e->have_pan, static_cast<double>(e->pan_deg));
      }
      if (mapper_.map_revision() != used) newest_change_ns_ = e->t_ns;  // the map's revision (the grids' own): what a tile saw
      events_.pop();
      if (view_) {
        if (const ViewRequest* v = view_->pending()) {
          if (handler_ != nullptr) handler_->on_view(*v, mapper_, last_pose_, have_last_);
          view_->clear_pending();
        }
        if (view_->take_idle() && handler_ != nullptr) handler_->on_view_idle(mapper_, last_pose_, have_last_);
      }
      if (det_ && det_->pending() != nullptr) {
        station_done(*det_->pending());
        det_->clear_pending();
      }
    }
    if (clock_ != nullptr && any) {
      const std::int64_t dt = clock_() - t0;
      if (dt > stats_.step_ns_max) stats_.step_ns_max = dt;
    }
    if (publish_on && (!have_published_ || now_ns - last_publish_ns_ >= period_ns_)) any = publish_if_changed(now_ns) || any;
    if (publish_on) trail_.refresh(now_ns);  // the snapshot the bus thread takes (a copy at most once a second, and only when the path changed)
    return any;
  }

  // The off-limits rectangles (the configured or restored list before the thread starts; the console's SET_OFF_LIMITS on rs-map's thread):
  // the mapper's off_limits layer is drawn from them.
  void set_off_limits(const OffLimits& list) { mapper_.set_off_limits(list); }

  // Every pass, after step(): the handler's own work between stations (rs-map's thread).
  void idle(std::int64_t now_ns) {
    if (handler_ != nullptr) handler_->on_idle(mapper_, last_pose_, have_last_, now_ns);
  }

  // A save on request (the console's, through the explore service): on rs-map's thread, between two passes.
  bool save_now(const char* name, std::string* why) {
    if (handler_ == nullptr) {
      *why = "this run keeps no saved map";
      return false;
    }
    return handler_->on_save(mapper_, last_pose_, have_last_, name, why);
  }

  // The input has ended: the mapper puts on the map what the last pose allows, and the last batch goes out.
  void finish(std::int64_t now_ns, bool publish_on) {
    step(now_ns, false);
    const std::uint64_t before = mapper_.map_revision();
    mapper_.finish();
    if (mapper_.map_revision() != before) newest_change_ns_ = last_event_ns_;  // what the last pose allowed: as new as the last event
    if (det_) {
      det_->finish(last_event_ns_);
      if (det_->pending() != nullptr) {
        station_done(*det_->pending());
        det_->clear_pending();
      }
    }
    if (handler_ != nullptr) handler_->on_finish(mapper_, last_pose_, have_last_);
    if (publish_on) publish_if_changed(now_ns);
  }

  // The map frame's transform from the filter's own frame (C o O), where something outside this thread (the explorer, the pose
  // message's) needs it: set once when the correction changes; taken once.
  bool take_frame_change(FrameOrigin* f) {
    if (!frame_changed_) return false;
    *f = total_frame();
    frame_changed_ = false;
    return true;
  }
  FrameOrigin total_frame() const { return corr_on_ || shift_.on ? corr_total_ : origin_; }
  // The home marker (home_service.hpp): who sees the events and may move the frame; the shift in force (the keeper puts it on the rows of the stations
  // it saves, so that a station made after a fix is where the grid has it).
  void set_observer(MapObserver* o) { observer_ = o; }
  const FrameOrigin* frame_shift() const { return &shift_; }
  std::uint64_t shifts() const { return shifts_; }
  std::uint64_t anchors() const { return anchors_; }  // home sightings handed to the graph instead of shifting the frame
  // A SharedFrame (live_correction.hpp) to keep up to date for the bus thread; the first value goes in at once.
  void set_frame_sink(void (*store)(void*, const FrameOrigin&, std::int64_t), void* ctx) {
    store_ = store;
    store_ctx_ = ctx;
  }
  std::uint64_t corrections() const { return corrections_; }

  // A PERSON'S WORD about where the rover is (rover-bot#46; rs-map's thread, between two passes, the rover standing). at_home: it stands on the home
  // marker, so the pose it has now IS the map's origin, heading +x: the map frame moves by what that takes (as a home fix moves it; nothing
  // drawn moves, and the observer's own fix is not called: its bookkeeping starts again). Not at_home: the frame stays and only the filter's
  // covariance is told (the caller's). False, with *why, when the worker has seen no valid pose yet.
  bool declare_pose(bool at_home, std::string* why) {
    if (!have_last_ || !last_pose_.valid) {
      *why = "no valid pose has been seen yet";
      return false;
    }
    trail_.break_segment();  // a person's word about the pose: whatever it moves, the path is not drawn across it
    if (at_home) {
      FrameOrigin s;  // the rigid move that takes the pose now to (0, 0, 0)
      s.on = true;
      const double c = std::cos(last_pose_.heading), sn = std::sin(last_pose_.heading);
      s.heading = FrameOrigin::wrap(-last_pose_.heading);
      s.x = -(c * last_pose_.x + sn * last_pose_.y);
      s.y = -(-sn * last_pose_.x + c * last_pose_.y);
      apply_shift(s, false);
      if (observer_ != nullptr) observer_->on_frame_changed();
    }
    return true;
  }
  // The readings the mapper dropped because the pose was LOST (nothing is drawn while it is), for the log of a declaration.
  std::uint64_t skipped_while_lost() const { return mapper_.stats().skip_lost; }
  // The map-frame pose the worker last saw (valid: have_last_), for the log of a declaration.
  bool last_map_pose(double* x, double* y, double* h) const {
    if (!have_last_ || !last_pose_.valid) return false;
    *x = last_pose_.x;
    *y = last_pose_.y;
    *h = last_pose_.heading;
    return true;
  }

 private:
  // A station is complete: the handler's work (which may correct the stations, redraw the grid and change the frame).
  void station_done(const Station& s) {
    if (handler_ == nullptr) return;
    if (view_ && have_last_) view_->note_station(last_pose_);  // (its keyframes are the reference for the next view)
    handler_->on_station(s, mapper_, last_pose_, have_last_);
    double cx = 0, cy = 0, ch = 0;
    bool redrawn = false;
    if (!handler_->take_correction(&cx, &cy, &ch, &redrawn)) return;
    ++corrections_;
    trail_.break_segment();  // the pose jumps by what the correction moved the frame: not a drive
    corr_on_ = true;
    corr_frame_.on = true;
    corr_frame_.x = cx;
    corr_frame_.y = cy;
    corr_frame_.heading = ch;
    refresh_total();
    if (have_last_) refresh_last_pose();
    if (observer_ != nullptr) observer_->on_frame_changed();
    if (redrawn) {
      redraw_pending_ = true;
      newest_change_ns_ = last_event_ns_;
    }
    frame_changed_ = true;
    if (store_ != nullptr) store_(store_ctx_, corr_total_, last_event_ns_);
  }

  // shift o C o O: the filter's frame in the map's (the explorer's and the pose message's).
  void refresh_total() {
    FrameOrigin t = origin_.on ? origin_ : FrameOrigin();
    t.on = true;
    if (corr_on_) t = FrameOrigin::compose(corr_frame_, t);
    if (shift_.on) t = FrameOrigin::compose(shift_, t);
    corr_total_ = t;
  }
  // The last pose, as the map frame has it now.
  void refresh_last_pose() {
    last_pose_ = last_odo_;
    if (corr_on_) corr_frame_.apply(&last_pose_.x, &last_pose_.y, &last_pose_.heading, last_pose_.cov);
    if (shift_.on) shift_.apply(&last_pose_.x, &last_pose_.y, &last_pose_.heading, last_pose_.cov);
  }
  // The observer's shift: from the next pose on, the map frame is moved by `s` (after C, after everything before). Nothing drawn moves.
  void apply_shift(const FrameOrigin& s, bool tell_observer = true) {
    shift_ = shift_.on ? FrameOrigin::compose(s, shift_) : s;
    shift_.on = true;
    ++shifts_;
    trail_.break_segment();  // a home fix (or a declared pose) moves the pose: the jump is not a drive
    refresh_total();
    if (have_last_) refresh_last_pose();
    frame_changed_ = true;
    if (store_ != nullptr) store_(store_ctx_, corr_total_, last_event_ns_);
    if (tell_observer && observer_ != nullptr) observer_->on_frame_shifted(corr_total_);
  }

  // The changed tiles as a batch, when the map has changed since the last one and the ring has room.
  bool publish_if_changed(std::int64_t now_ns) {
    mapper_.update_off_layer();  // the off-limits layer over tiles the grid has gained: part of this revision
    if (mapper_.map_revision() == mapper_.published_revision()) return false;
    const std::size_t need = mapper_.grid().tiles() + (mapper_.surface_grid() != nullptr ? mapper_.surface_grid()->tiles() : 0) +
                             (mapper_.stuck_grid() != nullptr ? mapper_.stuck_grid()->tiles() : 0) +
                             (mapper_.off_limits_grid() != nullptr ? mapper_.off_limits_grid()->tiles() : 0) + 1;
    cur_rev_ = mapper_.map_revision();  // what every tile of this batch is stamped with (the mirror sends tiles newer than its last message)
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

  void on_tile(int tx, int ty, std::uint64_t revision, const std::int8_t* cells) override { put_tile(0, tx, ty, revision, cells); }
  void on_layer_tile(int layer, int tx, int ty, std::uint64_t revision, const std::int8_t* cells) override {
    put_tile(static_cast<std::uint8_t>(layer), tx, ty, revision, cells);
  }

  void put_tile(std::uint8_t layer, int tx, int ty, std::uint64_t grid_revision, const std::int8_t* cells) {
    (void)grid_revision;  // each grid counts for itself; the batch's map revision is what the bus keeps
    MapTileMsg* m = tiles_.claim();
    if (m == nullptr) {
      ++stats_.tile_drops;
      return;
    }
    m->kind = MapTileMsg::kTile;
    m->layer = layer;
    m->tx = tx;
    m->ty = ty;
    m->revision = cur_rev_;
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
    m->redraw = redraw_pending_ ? 1 : 0;
    redraw_pending_ = false;
    tiles_.publish();
  }

  Mapper mapper_;
  SpscRing<MapEvent> events_;
  SpscRing<MapTileMsg> tiles_;
  std::int64_t period_ns_;
  MapClockFn clock_ = nullptr;
  FrameOrigin origin_;
  FrameOrigin corr_frame_, corr_total_;  // C, and shift o C o O (live_correction.hpp); corr_on_ after the first correction
  FrameOrigin shift_;                     // the observer's moves of the frame, composed (on after the first)
  MapObserver* observer_ = nullptr;
  bool corr_on_ = false, frame_changed_ = false, redraw_pending_ = false;
  std::uint64_t corrections_ = 0, shifts_ = 0, anchors_ = 0;
  void (*store_)(void*, const FrameOrigin&, std::int64_t) = nullptr;
  void* store_ctx_ = nullptr;
  PoseIn last_odo_;
  std::unique_ptr<StationDetector> det_;
  std::unique_ptr<ViewKeyframer> view_;
  StationHandler* handler_ = nullptr;
  PoseIn last_pose_;
  bool have_last_ = false;
  bool have_published_ = false;
  std::int64_t last_publish_ns_ = 0;
  std::int64_t newest_change_ns_ = 0;
  std::int64_t last_event_ns_ = 0;
  std::uint32_t batch_tiles_ = 0;
  std::uint64_t cur_rev_ = 0;
  MapWorkerStats stats_;
  TrailFeed trail_;
  bool free_driving_ = false;  // no run is on (set before each pass): a person drives, and the trail's points say so
  bool hold_drawing_ = false;  // hold_drawing()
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
