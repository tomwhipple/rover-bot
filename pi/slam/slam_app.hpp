// pi/slam/slam_app.hpp: roverslam's threads and queues. main.cpp makes the real parts (the camera's
// socket, the BNO085 on I2C, the zenoh bus, the recording on disk); the tests make fakes of the same
// shape and run this same code.
//
//   frame thread    rs-frame  FrameSource: socket -> MjpegReader -> (JPEG copy) -> recorder queue
//                                                               \-> decode to grey -> core queue
//   IMU thread      rs-imu    Bno08x<ImuBus>::step() on a timer -> core and recorder queues
//   bus thread      (main.cpp) the zenoh session; its callbacks call BusIngest::on_message
//   core thread     rs-core   the library (slam_lib.hpp): frames, IMU, bus messages
//   recorder thread rs-rec    the queues -> the recording (recorder.hpp)
//
// Every queue is a single-producer SpscRing of fixed capacity: when it is full the producer drops
// and counts, never waits. The recorder and the core each have a queue of their own from each
// producer, so a slow disk cannot hold up the core, nor a slow core the recording.
//
// Shutdown is in two steps: stop() ends the producers (frame, IMU), then tells the core and the
// recorder, which drain what is queued and end.
#ifndef ROVER_SLAM_SLAM_APP_HPP
#define ROVER_SLAM_SLAM_APP_HPP

#include <pthread.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
#include <memory>
#include <mutex>
#include <cstdlib>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "../imu/bno08x.hpp"
#include "boot_clock.hpp"
#include "camera_view_publisher.hpp"
#include "explore_service.hpp"
#include "floor_feed.hpp"
#include "frame_cost.hpp"
#include "frame_source.hpp"
#include "hand_drive.hpp"
#include "home_service.hpp"
#include "join_service.hpp"
#include "live_correction.hpp"
#include "messages.hpp"
#include "map_publisher.hpp"
#include "map_service.hpp"
#include "tof_read_loop.hpp"
#include "tof_record.hpp"
#include "pose_publisher.hpp"
#include "recorder.hpp"
#include "sensor_presence.hpp"
#include "slam_lib.hpp"
#include "spsc_ring.hpp"
#include "station_keeper.hpp"

namespace rover {
namespace slam {

// Queue capacities (items), and what they hold at the rates the rover runs:
//   frames to the recorder 128   = 8.5 s of camera at 15/s (a disk stall of that length is ridden out)
//   frames to the core       8   = half a second (the core falls behind, it does not buffer)
//   IMU to the recorder   4096   = 13 s of the three reports at 100 Hz
//   IMU to the core       1024   = 3 s
//   bus to the recorder    512, to the core 256
//   notes                   64
struct Capacities {
  std::size_t rec_frames = 128;
  std::size_t core_frames = 8;
  std::size_t rec_imu = 4096;
  std::size_t core_imu = 1024;
  std::size_t rec_bus = 512;
  std::size_t core_bus = 256;
  std::size_t rec_notes = 64;
  std::size_t odom_rows = 256;  // the filter's frame results to the main thread (odom.csv): 17 s at 15 Hz; a full queue drops
  std::size_t pose_rows = 64;   // and to the bus thread (the pose message): 4 s at 15 Hz; a full queue drops
  std::size_t map_events = 2048;  // the mapper's inputs (a pose per frame, every State): about 37 a second, 55 s; a full queue drops
};

inline void name_thread(const char* name) { pthread_setname_np(pthread_self(), name); }

// rs-core's results to the main thread (odom.csv) and to the bus thread (the pose message), each through a
// queue of its own: never blocks (a full queue drops the result and counts it).
class ResultRing : public ResultSink {
 public:
  // `map`, when given, is told each result too (one small copy into the mapper's event ring). `pan_sign`: CoreConfig's, for the explorer's pose.
  ResultRing(SpscRing<FrameResult>* rows, SpscRing<FrameResult>* pose, double pan_sign, MapEventTap* map = nullptr,
             SpscRing<ExplorePoseMsg>* explore = nullptr)
      : rows_(rows), pose_(pose), pan_sign_(pan_sign), map_(map), explore_(explore) {}
  void on_result(const FrameResult& r) override {
    push(rows_, r);
    push(pose_, r);
    if (map_ != nullptr) map_->on_result(r);
    if (explore_ != nullptr) {
      if (ExplorePoseMsg* m = explore_->claim()) {
        m->pose = explore_pose_from(r, pan_sign_);
        m->rx_ns = boot_ns();
        explore_->publish();
      }
    }
  }

 private:
  static void push(SpscRing<FrameResult>* ring, const FrameResult& r) {
    if (FrameResult* slot = ring->claim()) {
      *slot = r;
      ring->publish();
    }
  }
  SpscRing<FrameResult>* rows_;
  SpscRing<FrameResult>* pose_;
  double pan_sign_;
  MapEventTap* map_;
  SpscRing<ExplorePoseMsg>* explore_;  // the explorer's pose (explore_service.hpp), or null
};

// The bus thread's way in: a message's kind (EventKind), its arrival time and bytes. The zenoh
// callbacks may run on several threads at once; the lock serialises them for the two copies into the
// queues (held for no I/O), which keeps each queue single-producer.
class BusIngest {
 public:
  // `explore`, when given, gets the messages the explorer reads (State, Event, ControlState: not the commands).
  BusIngest(SpscRing<BusMsg>* rec, SpscRing<BusMsg>* core, SpscRing<BusMsg>* explore = nullptr)
      : rec_(rec), core_(core), explore_(explore) {}

  void on_message(std::uint16_t kind, std::int64_t t_ns, const unsigned char* data, std::size_t len) {
    std::lock_guard<std::mutex> lock(mu_);
    ++received_;
    if (kind == kEvMapCommand || kind == kEvMapChoice) {  // the console's request, the director's choice: the explore service's alone (not recorded, not the core's)
      if (len > kMaxBusPayload || explore_ == nullptr) return;
      push(explore_, kind, t_ns, data, len);
      return;
    }
    if (len > kMaxBusPayload) {
      ++oversize_;
      if (rec_ != nullptr) rec_->count_drop();
      if (core_ != nullptr) core_->count_drop();
      if (explore_ != nullptr && kind != kEvIntent) explore_->count_drop();
      return;
    }
    push(rec_, kind, t_ns, data, len);
    push(core_, kind, t_ns, data, len);
    if (kind != kEvIntent) push(explore_, kind, t_ns, data, len);
  }

  std::uint64_t received() const {
    std::lock_guard<std::mutex> lock(mu_);
    return received_;
  }
  std::uint64_t oversize() const {
    std::lock_guard<std::mutex> lock(mu_);
    return oversize_;
  }

 private:
  static void push(SpscRing<BusMsg>* ring, std::uint16_t kind, std::int64_t t_ns, const unsigned char* data,
                   std::size_t len) {
    if (ring == nullptr) return;
    BusMsg* m = ring->claim();
    if (m == nullptr) return;
    m->t_ns = t_ns;
    m->kind = kind;
    m->len = static_cast<std::uint16_t>(len);
    if (len > 0) std::memcpy(m->data, data, len);
    ring->publish();
  }

  mutable std::mutex mu_;
  SpscRing<BusMsg>* rec_;
  SpscRing<BusMsg>* core_;
  SpscRing<BusMsg>* explore_;
  std::uint64_t received_ = 0;
  std::uint64_t oversize_ = 0;
};

// Everything the run counted, gathered after it ended (or while it runs, from the atomics).
struct Summary {  // NOLINT(clang-analyzer-optin.performance.Padding): grouped by meaning, one per run
  // frames
  std::uint64_t frames_received = 0;
  std::uint64_t frames_without_sensor_time = 0;
  std::uint64_t frames_repeated = 0;          // the last frame again (CameraFrameGate): not recorded, not used (rover-bot#240 gap 7)
  std::uint64_t frames_stale = 0;             // older than Parts::camera_stale_ns on arrival: not recorded, not used
  char camera_words[160] = {0};               // "camera on (...)" / "camera absent: ..." / "camera FAILED: ..." (sensor_presence.hpp CameraPresence)
  std::uint64_t frames_dropped_recorder = 0;  // the recorder's queue was full
  std::uint64_t frames_dropped_core = 0;      // the core's queue was full (not decoded)
  std::uint64_t frames_decoded = 0;
  std::uint64_t decode_failures = 0;
  std::int64_t decode_total_ns = 0;
  std::int64_t decode_max_ns = 0;
  std::uint64_t rec_frames_high_water = 0;
  std::uint64_t core_frames_high_water = 0;
  std::uint64_t stream_connects = 0, stream_disconnects = 0, stream_failed_connects = 0, stream_refused = 0,
                stream_stalls = 0, stream_parts_dropped = 0, stream_bytes = 0;
  // IMU
  bool imu_present = false;                  // an IMU is configured and its device node opened (NOT that it answered: imu_reports says that, rover-bot#240)
  std::uint64_t imu_reports = 0;             // valid reports that arrived (the IMU's, or the twin's gyro's)
  std::int64_t imu_last_report_ns = 0;       // boot clock of the newest, 0 = none
  std::uint64_t bus_threads_abandoned = 0;   // bus threads stop() left behind (a bus call stuck in the kernel)
  bool imu_left_behind = false;              // the IMU's thread was one of them: its bus hung (rover-bot#240 gap 1)
  double imu_silent_at_stop_s = -1;          // from the newest report to the stop, when that is over the IMU's window (-1: not silent, or no report)
  bool tof_expected = false;                 // a time-of-flight reader is on (or the twin's frames): tof_words says whether it is there
  char tof_words[160] = {0};                 // "ToF on (N frames, ...)" / "ToF absent: no ranging frame yet (...)" / "ToF FAILED: ..." (sensor_presence.hpp)
  std::uint64_t imu_samples = 0;             // delivered by the reader
  std::uint64_t imu_dropped_recorder = 0;
  std::uint64_t imu_dropped_core = 0;
  std::uint64_t rec_imu_high_water = 0;
  bno08x::Stats imu_stats;
  // bus
  std::uint64_t bus_received = 0;
  std::uint64_t bus_oversize = 0;
  std::uint64_t bus_dropped_recorder = 0;
  std::uint64_t bus_dropped_core = 0;
  std::uint64_t rec_bus_high_water = 0;
  // recorder
  bool recording = false;
  std::uint64_t rec_frames_written = 0, rec_imu_written = 0, rec_imu_restarts_written = 0, rec_bus_written = 0,
                rec_notes_written = 0, rec_lost_to_failure = 0, rec_slow_writes = 0;
  std::int64_t rec_max_write_ns = 0;
  bool rec_failed = false;
  // core
  Report core;
  std::int64_t core_frame_latency_max_ns = 0;  // from the sensor time to the core taking the frame
  std::int64_t core_frame_latency_sum_ns = 0;
  std::uint64_t core_frames_taken = 0;
  int frontend_threads = 0;  // OpenCV's thread count, set by the caller that chose it
  // the pose message (pose_publisher.hpp), set by the caller that runs the publisher on the bus thread
  bool pose_on = false;
  PoseStats pose;
  std::uint64_t pose_dropped_queue = 0;  // results rs-core could not hand over: the queue was full
  // the map (map_service.hpp, map_publisher.hpp): rs-map's counts and the mapper's, and what the bus thread did
  bool map_on = false;
  MapWorkerStats map_worker;
  MapStats mapper;
  std::uint64_t map_tiles = 0, map_revision = 0;
  std::uint64_t map_events_dropped = 0;   // events rs-core could not hand over: the ring was full
  bool map_published = false;
  MapPubStats map_pub;
};

// The sonar map as a stage of the run (map_service.hpp).
struct MapParts {
  bool enabled = false;
  bool publish = false;  // batches are handed to the bus thread (it must take them: Slam::map_tiles())
  MapConfig config;
  std::int64_t publish_period_ns = 1000000000;  // the schema: at most one revision a second
  // The camera's floor (floor_layer.hpp, config.floor.enabled): rs-map's own decoder instance (a colour half-size decode, nothing else
  // shares it). Null: no camera floor, whatever config.floor says.
  GreyDecoder* floor_decoder = nullptr;
  std::size_t floor_ring = 4;  // frames waiting for rs-map
  // The camera view (camera_view.hpp): messages a second for the console's overlay, 0 = none (slam_camera_view = off). Needs the camera's floor.
  double camera_view_hz = 0;
};

// The stations, their keyframes and the saved map (station.hpp, station_keeper.hpp). Needs the map.
struct KeepParts {
  bool enabled = false;                 // detect stations and announce them
  KeeperConfig keeper;                  // root empty: stations only, nothing kept on disk, no keyframes
  StationConfig station;
  KeyframeDescriber* describer = nullptr;  // null: no keyframes
  GreyDecoder* decoder = nullptr;       // the keyframes' full-size decode: its own instance (the frame thread's is not shared)
  const LoadedMap* loaded = nullptr;    // the saved map this run goes on with (a new map: null)
  FrameOrigin origin;                   // where the filter's frame is in that map
  std::size_t frame_ring = 64;          // frames waiting for rs-map
  LiveCorrectionConfig live;            // the corrector at each station (live_correction.hpp); needs keyframes and a maps directory
  MountLines mount;                     // the settings' camera mount (recording_mount.hpp mount_lines): a new map's manifest says it
  std::function<CorrectorConfig(const MountLines&)> join_corr_for_mount;  // a join's matcher for a saved map's mount (map_join.hpp JoinConfig); null: live's
  ViewConfig view;                      // single-view keyframes while no run is on (view_keyframe.hpp): off unless view.enabled
  HandDriveConfig hand;                 // a hand drive as a recorded, announced episode (hand_drive.hpp)
  RestArm rest;                         // the start-up check of where the rover is (rest_check.hpp); armed when a saved map is continued and has a rest record
  std::string start_note;               // how the start went with the saved map (start-status.txt's line), for MapStatus.end_text until a run (rover-bot#198)
  // The continued map's saved floor model (floor_model_store.hpp choose_floor_model), given to the mapper before it starts; and the words the
  // start's status lines end with on a continued map ("; floor model: ...").
  bool have_floor_model = false;
  FloorModel floor_model;
  std::string floor_brief;
};

// The home marker (home_service.hpp): the detector and the fix, for a map whose origin is the home marker. Needs the map and the camera's floor decoder.
struct HomeParts {
  bool map_at_home = false;  // this map's origin is the home marker (whatever the detector's mode): `confirm-pose --at-home` is allowed on it
  bool enabled = false;
  HomeServiceConfig cfg;
  double start_window_s = 0;  // > 0: the marker may place the rover this long at the start (home_fix.hpp open_start; start_rule.hpp)
};

struct Parts {
  MapParts map;
  KeepParts keep;
  HomeParts home;
  StreamUrl url;
  FrameSourceOptions source;
  GreyDecoder* decoder = nullptr;   // null: frames are recorded but not decoded
  bno08x::Config imu;
  bool imu_keep_on = false;         // leave the reports on at the end (default: turn them off)
  // How long stop() waits for the IMU's and the time-of-flight reader's threads (together) before it leaves them behind and goes on with the
  // shutdown (slam_bus_join_ms; rover-bot#240). Well inside systemd's 30 s: the explorer's end takes up to 8 s before it.
  std::int64_t bus_join_ns = 4000000000;
  // The time-of-flight sensor is "there" while a ranging frame came within this long (frames come every 67 to 200 ms; the stop's own freshness is 0.5 s).
  std::int64_t tof_window_ns = 1000000000;
  // The camera (rover-bot#240 gap 7, sensor_presence.hpp CameraFrameGate): a frame whose sensor time is more than camera_stale_ns before its arrival is
  // stale and not used (exposure to the core is about 35 ms, docs/2026-12-07-camera-range.md), nor one that repeats the last; the camera is
  // "there" while a live frame came within camera_window_ns (frames come every 67 ms).
  std::int64_t camera_stale_ns = 1000000000;
  std::int64_t camera_window_ns = 1000000000;
  // The time-of-flight sensor's orientation on its mount (slam_tof_flip_cols, slam_tof_flip_rows): applied to every frame as it enters (push_tof).
  // The new head's real sensor is mirrored left to right (bench 2026-12-15, #143, #228): columns flipped. The twin's frames are already the scene's.
  bool tof_flip_cols = false, tof_flip_rows = false;
  Capacities cap;
  CoreConfig core;                  // the library's settings (camera geometry, gyro and pan signs)
  ImageTracker* tracker = nullptr;  // the front end (front_end.hpp), or null: the library only checks its inputs
  ExploreParts explore;             // the explorer (explore_service.hpp): off unless asked; needs the map
  std::string sim_sensors;          // TWIN ONLY: the twin's gyro and true pose file (--sim-sensors); empty on the rover
  std::string sim_tof;              // TWIN ONLY: the twin's time-of-flight frames (--sim-tof, sim/rover_twin.py --sim-tof); empty on the rover
};

// Writer: RecordingWriter-like (recorder.hpp), or null (nothing is recorded). ImuBus: LinuxI2c-like
// plus sleep_until(boot_ns), or null (no IMU).
template <class Writer, class ImuBus>
class Slam {  // NOLINT(clang-analyzer-optin.performance.Padding)
 public:
  Slam(const Parts& parts, Writer* writer, ImuBus* imu_bus)
      : parts_(parts),
        writer_(writer),
        imu_bus_(imu_bus),
        rec_frames_(parts.cap.rec_frames),
        core_frames_(parts.cap.core_frames),
        rec_imu_(parts.cap.rec_imu),
        core_imu_(parts.cap.core_imu),
        rec_bus_(parts.cap.rec_bus),
        core_bus_(parts.cap.core_bus),
        rec_tof_(64),
        rec_notes_(parts.cap.rec_notes),
        odom_rows_(parts.cap.odom_rows),
        pose_rows_(parts.cap.pose_rows),
        explore_(parts.explore.enabled && parts.map.enabled ? new ExploreService(parts.explore) : nullptr),
        ingest_(writer != nullptr ? &rec_bus_ : nullptr, &core_bus_, explore_ ? &explore_->bus_in() : nullptr),
        source_(parts.url, stop_, parts.source) {
    if (parts.map.enabled) {
      MapConfig mc = parts.map.config;
      if (parts.map.floor_decoder == nullptr || parts.decoder == nullptr) mc.floor.enabled = false;
      map_.reset(new MapWorker(mc, parts.cap.map_events, parts.map.publish_period_ns));
      if (explore_) explore_->set_trail(&map_->trail()->trail());  // (Go home retraces the driven path; both are used on rs-map's thread)
      floor_on_ = mc.floor.enabled;
      const bool home_on = parts.home.enabled && parts.home.cfg.fix.enabled && parts.map.floor_decoder != nullptr && parts.decoder != nullptr;
      if (mc.floor.enabled || home_on) {  // (the home marker's frames travel in the floor's ring and are decoded once with it)
        floor_ring_.reset(new SpscRing<FloorJpegSlot>(parts.map.floor_ring));
        floor_feed_.reset(new FloorFeed(map_->mapper_for_feed(), parts.map.floor_decoder, mc.floor.period_s));
      }
      if (mc.floor.enabled && parts.map.camera_view_hz > 0) {  // what the camera believes, for the console (camera_view.hpp): rs-map fills, the bus thread sends
        camview_ring_.reset(new SpscRing<CameraViewMsg>(4));
        camview_feed_.reset(new CameraViewFeed(camview_ring_.get(), parts.map.camera_view_hz));
        map_->mapper_for_feed()->set_camera_view(true);
      }
      if (home_on) {
        home_.reset(new HomeService(parts.home.cfg, &fix_slot_));
        if (parts.home.start_window_s > 0) home_->open_start(parts.home.start_window_s);
        floor_feed_->set_home(home_.get());
        map_->set_observer(home_.get());
        if (explore_) {
          home_->set_applied_sink([this, e = explore_.get(), h = home_.get()]() {
            e->on_pose_measured(h->start_fix_applied() ? "the home marker, found at the start, placed the rover on the map" : "the home marker's fix was applied: the pose is measured");
            const HomeService::Applied a = h->applied();  // (under HomeService's lock: the count, when, and how far it moved the pose)
            e->on_home_fix(a.n, a.boot_ns, a.shift_m);
            map_->hold_drawing(false);  // (the pose is measured: the mapper may draw at it)
            if (h->start_fix_applied() && !home_start_said_) {  // (once: the start's own line)
              home_start_said_ = true;
              char b[160];
              std::snprintf(b, sizeof b, " (the pose moved %.2f m)", a.shift_m);
              say_start("continuing map " + parts_.keep.keeper.map_id + " at home, pose verified: the home marker was found at the start and places the rover on the map" + b);
            }
          });
        }
        if (explore_) {  // (both on rs-map: go home's sightings, and its glimpses: single finds)
          home_->set_sighting_sink([e = explore_.get()](const HomeSighting& s) { e->on_home_sighting(s); });
          home_->set_glimpse_sink([e = explore_.get()](const HomeSighting& s) { e->on_home_glimpse(s); });
        }
      }
      if (mc.tof.enabled) tof_ring_.reset(new SpscRing<TofFrame>(64));
    }
    if (map_ && parts.keep.enabled) {
      keep_frames_.reset(new SpscRing<KeyFrameSlot>(parts.keep.frame_ring));
      keep_msgs_.reset(new SpscRing<KeepMsg>(256));
      keeper_.reset(new Keeper(parts.keep.keeper, parts.keep.decoder, parts.keep.describer, keep_frames_.get(), keep_msgs_.get()));
      keep_imu_.reset(new SpscRing<ImuMsg>(1024));  // the accelerometer's samples, for the keyframes' attitude (100 Hz: 10 s of room)
      keeper_->set_imu_ring(keep_imu_.get());
      if (parts.keep.live.enabled && parts.keep.describer != nullptr && parts.keep.decoder != nullptr && !parts.keep.keeper.root.empty()) {
        LiveCorrectionConfig lc = parts.keep.live;
        // a saved map's stations of another head through their own camera (live_correction.hpp restore, rover-bot#164); ROVER_MOUNT=conf keeps
        // the settings' for every station, as slam-join does
        const char* mount_env = std::getenv("ROVER_MOUNT");
        if (!lc.corr_for_mount && (mount_env == nullptr || std::string(mount_env) != "conf")) {
          lc.mount = parts.keep.mount;
          lc.corr_for_mount = parts.keep.join_corr_for_mount;
        }
        keeper_->set_live(std::unique_ptr<LiveCorrector>(new LiveCorrector(lc, parts.map.config)));
      }
      keeper_->set_fix_slot(&fix_slot_);
      keeper_->set_frame_shift(map_->frame_shift());
      if (parts.keep.view.enabled) {  // views while a person drives: no run, no sweep (view_keyframe.hpp, hand_drive.hpp)
        ViewConfig vc = parts.keep.view;
        vc.pan_sign = parts.map.config.pan_sign;
        vc.pan_lag_ns = parts.map.config.pan_lag_ns;
        map_->enable_views(vc);
        hand_.reset(new HandDrive(parts.keep.hand));
        if (explore_) explore_->set_run_observer(hand_.get());  // (a run's begin ends an episode first; the recorder is set_run_recorder's)
      }
      if (explore_) keeper_->set_roverd(&explore_->roverd_witness());
      if (parts.keep.loaded != nullptr) {  // a continued map's pose is a record's only once something has checked it, vouched for it or measured it
        ExploreService* e = explore_.get();
        keeper_->set_pose_trusted([e]() { return e != nullptr && !e->map_unverified(); });
      }
      if (explore_) {  // a run's stops are not its end (the settle save waits for it to end)
        ExploreService* e = explore_.get();
        keeper_->set_busy([e]() { return !e->quiescent(); });
      }
      keeper_->arm_rest_check(parts.keep.rest);
      // A verified start's provisional pose draws nothing until the check has said where the rover is (map_service.hpp hold_drawing).
      if (parts.keep.rest.armed && parts.keep.rest.new_on_differ) map_->hold_drawing(true);
    }
    if (explore_ && !parts.keep.start_note.empty()) explore_->set_start_note(parts.keep.start_note.c_str());
    if (explore_) explore_->set_imu_presence(&imu_presence_);
  }

  // The recorder of each run's directory (run_recording.hpp RunRecorder), which a hand drive also begins and ends. Before start(). Without views
  // it goes to the explore service as it always did.
  void set_run_recorder(RunObserver* r) {
    if (hand_) hand_->set_inner(r);
    else if (explore_) explore_->set_run_observer(r);
  }
  const HandDrive* hand_drive() const { return hand_.get(); }

  // What the explore service asks of the map's keeping (explore_service.hpp MapActions), on rs-map's thread: a save goes to the keeper
  // (the same commit a station's is), a new map is a marker file in the maps' directory that the next start reads (main.cpp) and a
  // request to end roverslam, which the service manager starts again: no map is swapped under the threads that hold it.
  class Actions : public MapActions {
   public:
    Actions(MapWorker* m, Keeper* k, std::string root, FixSlot* fixes, bool map_at_home) : map_(m), keeper_(k), root_(std::move(root)), fixes_(fixes), map_at_home_(map_at_home) {}
    // A person's word about the pose (explore_service.hpp MapActions::declare_pose): the frame moves (at_home), and the filter is sent the
    // covariance the word is worth (odometry.hpp PoseFix::declare_*): 5 cm and 5 deg on the marker (a hand placement, as `load --at-home`),
    // otherwise 0.6 m and 0.3 rad: past the soft limit, so UNCERTAIN, not LOST, and a run revisits before it trusts the map.
    bool declare_pose(bool at_home, const char* who, std::string* why) override {
      if (at_home && !map_at_home_) {
        *why = "this map's origin is not the home marker: 'at home' cannot be used on it";
        return false;
      }
      if (fixes_ == nullptr) {
        *why = "this run has no pose filter to tell";
        return false;
      }
      double x = 0, y = 0, h = 0;
      const bool seen = map_->last_map_pose(&x, &y, &h);
      const std::uint64_t skipped = map_->skipped_while_lost();
      if (!map_->declare_pose(at_home, why)) return false;
      PoseFix f;
      f.declare_sd_pos_m = at_home ? 0.05 : 0.6;
      f.declare_sd_head_rad = at_home ? 5.0 * 3.14159265358979323846 / 180.0 : 0.3;
      fixes_->post(f);
      std::fprintf(stderr,
                   "roverslam: pose declared by %s%s: it was (%.2f, %.2f, %.0f deg) in the map%s; the filter's sd is set to %.2f m and %.0f deg; %llu readings were dropped while the pose was LOST (nothing is drawn while it is: the map holds no cells from the lost stretch)\n",
                   who, at_home ? " (on the home marker)" : "", x, y, h * 180.0 / 3.14159265358979323846, at_home && seen ? ", and is now the origin (0, 0, 0)" : "",
                   f.declare_sd_pos_m, f.declare_sd_head_rad * 180.0 / 3.14159265358979323846, static_cast<unsigned long long>(skipped));
      return true;
    }
    bool save(const char* name, std::string* why) override { return map_->save_now(name, why); }
    bool new_map(std::string* why) override {
      if (keeper_ == nullptr || root_.empty()) {
        *why = "this run keeps no saved map (no maps directory)";
        return false;
      }
      static const char text[] = "a new map was asked for from the console\n";
      std::string err;
      if (!map_dir_detail::atomic_write(root_ + "/" + kStartNewMarker, text, sizeof text - 1, &err)) {
        *why = "cannot write the marker for the next start: " + err;
        return false;
      }
      std::remove((root_ + "/" + kStartLoadMarker).c_str());  // (the last request wins)
      return true;
    }
    std::vector<std::string> saved_map_names() const override {
      std::vector<std::string> out;
      if (keeper_ == nullptr || root_.empty()) return out;
      for (const auto& m : named_maps(root_, map_wire::kMaxSavedMaps)) out.push_back(m.first);
      return out;
    }
    bool load_map(const char* name, const char* at_home_by, std::string* why, bool* no_such) override {
      *no_such = false;
      if (keeper_ == nullptr || root_.empty()) {
        *why = "this run keeps no saved map (no maps directory)";
        return false;
      }
      std::string id;
      for (const auto& m : named_maps(root_)) {
        if (m.first == name) {
          id = m.second;
          break;
        }
      }
      if (id.empty()) {
        *no_such = true;
        char b[map_wire::kMaxText + 1];
        std::snprintf(b, sizeof b, "no saved map called '%s'", utf8_cut(name, 80).c_str());
        *why = b;
        return false;
      }
      std::string text = id + "\n";
      if (at_home_by != nullptr && at_home_by[0] != '\0') {
        std::string by = at_home_by;
        for (char& ch : by) ch = (ch == '\n' || ch == '\r') ? ' ' : ch;
        text += "at-home " + by + "\n";  // (line 2: the next start reads it)
      }
      std::string err;
      if (!map_dir_detail::atomic_write(root_ + "/" + kStartLoadMarker, text.data(), text.size(), &err)) {
        *why = "cannot write the marker for the next start: " + err;
        return false;
      }
      std::remove((root_ + "/" + kStartNewMarker).c_str());  // (the last request wins)
      return true;
    }
    // JOIN_AND_CONTINUE (rover-bot#164): the load marker with the carried pose on its second line (map_dir.hpp parse_start_load), which the next
    // start places the rover at and takes as verified.
    bool load_map_carried(const char* name, const CarriedPose& p, std::string* why, bool* no_such) override {
      *no_such = false;
      if (keeper_ == nullptr || root_.empty()) {
        *why = "this run keeps no saved map (no maps directory)";
        return false;
      }
      std::string id;
      if (valid_map_id(p.id) && map_dir_detail::is_dir(root_ + "/" + p.id)) id = p.id;  // the map the join wrote, by its id
      for (const auto& m : named_maps(root_)) {
        if (!id.empty()) break;
        if (m.first == name) id = m.second;
      }
      if (id.empty()) {
        *no_such = true;
        *why = "no saved map called '" + utf8_cut(name, 80) + "'";
        return false;
      }
      timespec ts{};
      clock_gettime(CLOCK_BOOTTIME, &ts);
      const std::string text = start_load_carried_text(id, p.x, p.y, p.h, p.sd_m, p.sd_h, current_boot_id(),
                                                       static_cast<std::int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec, p.by);
      std::string err;
      if (!map_dir_detail::atomic_write(root_ + "/" + kStartLoadMarker, text.data(), text.size(), &err)) {
        *why = "cannot write the marker for the next start: " + err;
        return false;
      }
      std::remove((root_ + "/" + kStartNewMarker).c_str());  // (the last request wins)
      std::fprintf(stderr, "roverslam: the next start continues '%s' (%s) with the rover at (%.3f, %.3f) m, %.1f deg, sd %.2f m and %.1f deg: carried by %s\n", name,
                   id.c_str(), p.x, p.y, p.h * 180.0 / 3.14159265358979323846, p.sd_m, p.sd_h * 180.0 / 3.14159265358979323846, p.by.c_str());
      return true;
    }
    std::uint64_t saved_revision() const override { return keeper_ != nullptr ? keeper_->saved_revision() : 0; }
    std::uint64_t saved_seq() const override { return keeper_ != nullptr ? keeper_->newest_seq() : 0; }
    const char* map_name() const override { return keeper_ != nullptr ? keeper_->map_name() : ""; }
    void set_off_limits(const OffLimits& list) override { map_->set_off_limits(list); }  // the layer, and through the mapper the saved revisions
    // A join of two saved maps (rover-bot#164, join_service.hpp): the names are checked here (rs-map), the join runs on the service's worker
    // and reads only root_ and join_cfg_, which do not change after the start.
    bool join_check(const JoinAsk& ask, std::string* why, std::uint32_t* refusal) override {
      if (keeper_ == nullptr || root_.empty()) {
        *refusal = map_wire::kRefNoMapStore;
        *why = "this run keeps no saved map (no maps directory)";
        return false;
      }
      return join_names_ok(root_, ask, why, refusal);  // A and B saved, the joined map's name not taken
    }
    JoinVerdict join(const JoinAsk& ask) override {
      const std::int64_t now = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
      return run_join(root_, ask, join_cfg_, now);
    }
    void set_join_config(const JoinConfig& c) { join_cfg_ = c; }

   private:
    JoinConfig join_cfg_;
    MapWorker* map_;
    Keeper* keeper_;
    std::string root_;
    FixSlot* fixes_;
    bool map_at_home_;
  };

  // Before start(): opens the saved map's directory, loads the saved map into the mapper and arms the station
  // detector. False when the saved map does not fit this run's mapper; true with *err set when only the directory cannot be
  // used (the run then saves nothing).
  bool prepare_keep(std::string* err) {
    if (!map_) return true;
    const LoadedMap* lm = parts_.keep.loaded;
    if (lm != nullptr && lm->grid && !map_->load_map(*lm->grid)) {
      *err = "the saved map's tiles do not fit this run's mapper";
      return false;
    }
    if (lm != nullptr) map_->mapper_for_feed()->load_layers(lm->surface.get(), lm->stuck.get());  // advisory: a layer that did not load is empty
    if (parts_.keep.have_floor_model) map_->mapper_for_feed()->load_floor_model(parts_.keep.floor_model);
    map_->set_off_limits(parts_.explore.config.off_limits);  // the list at the start (configured, or the continued map's: main.cpp)
    if (explore_) {
      Mapper* mp = map_->mapper_for_feed();
      explore_->set_layers(mp->surface_grid(), mp->stuck_grid());
      explore_->set_stuck_sink([](void* c, double x, double y, double h) { static_cast<Mapper*>(c)->mark_stuck(x, y, h); }, mp);
    }
    map_->set_origin(parts_.keep.origin);
    shared_frame_.store(parts_.keep.origin, 0);
    map_->set_frame_sink([](void* c, const FrameOrigin& f, std::int64_t t) { static_cast<SharedFrame*>(c)->store(f, t); }, &shared_frame_);
    if (explore_) {
      actions_.reset(new Actions(map_.get(), keeper_.get(), parts_.keep.keeper.root, &fix_slot_, parts_.home.map_at_home));
      {  // a join (JOIN_MAPS) matches with the corrector's settings, as slam-join does with the profile's (corrector_setup.hpp)
        JoinConfig jc;
        jc.corr = parts_.keep.live.corr;
        jc.corr_for_mount = parts_.keep.join_corr_for_mount;  // each map through the mount it was made with (map_join.hpp, rover-bot#164)
        jc.settings_mount = parts_.keep.mount;
        jc.clamp_lo = parts_.map.config.clamp_lo;
        jc.clamp_hi = parts_.map.config.clamp_hi;
        actions_->set_join_config(jc);
        // a join cut short by a kill (no stop to cancel it) left its half-built map under the maps' .join-staging: gone at the start
        if (!parts_.keep.keeper.root.empty()) {
          const bool left = map_dir_detail::is_dir(parts_.keep.keeper.root + "/" + kJoinStaging);
          if (!remove_join_staging(parts_.keep.keeper.root))
            std::fprintf(stderr, "roverslam: could not remove %s/%s (a join's leftovers)\n", parts_.keep.keeper.root.c_str(), kJoinStaging);
          else if (left)
            std::fprintf(stderr, "roverslam: removed %s/%s (what a join cut short left)\n", parts_.keep.keeper.root.c_str(), kJoinStaging);
        }
      }
      explore_->set_actions(actions_.get());
    }
    if (!keeper_) return true;
    if (parts_.explore.have_floors) keeper_->set_floors(parts_.explore.floors);  // a run that does not explore saves the floors it started with
    if (!keeper_->start(lm, err)) {
      // The maps' directory cannot be used: the run goes on, finds and announces stations, and saves nothing (*err says why).
    }
    bool have_last = false;
    double lx = 0, ly = 0, lh = 0;
    if (lm != nullptr && !lm->info.stations.empty()) {
      const StationRow& s = lm->info.stations.back();
      have_last = true;
      lx = s.x;
      ly = s.y;
      lh = s.heading;
    }
    map_->enable_stations(parts_.keep.station, keeper_->next_station_id(), have_last, lx, ly, lh, keeper_.get());
    return true;
  }

  // The filter's frame in the map's as corrections change it: the bus thread's PosePublisher reads it for every pose.
  const SharedFrame* shared_frame() const { return &shared_frame_; }
  const FixSlot* fix_slot() const { return &fix_slot_; }
  Keeper* keeper() { return keeper_.get(); }
  const Keeper* keeper() const { return keeper_.get(); }
  // The keeper's announcements for the bus thread's StationPublisher (one consumer), or null.
  SpscRing<KeepMsg>* keep_msgs() { return keep_msgs_.get(); }
  const StationDetector* stations() const { return map_ ? map_->stations() : nullptr; }

  Slam(const Slam&) = delete;
  Slam& operator=(const Slam&) = delete;
  // A Slam with a bus thread left behind (stop() gave up on it) is never destroyed: that thread, stuck in the kernel, will one day return into this
  // object's members. So the process ends here instead (main ends it itself, with its own exit code, before it gets this far). A caller that
  // must go on after an abandonment (a test) leaks the object on purpose.
  ~Slam() {
    stop();
    if (abandoned_.load() != 0) {
      std::fputs("roverslam: BUG: destroying a Slam with an abandoned bus thread: ending the process instead\n", stderr);
      std::fflush(nullptr);
      std::_Exit(70);
    }
  }

  // Bus threads (the IMU's, the time-of-flight reader's) that did not end within the join deadline and were left behind (stop()).
  int abandoned_threads() const { return abandoned_.load(); }
  // The IMU's presence: a valid report within a window (sensor_presence.hpp). Fed by the IMU thread (or the twin's gyro), read by anyone.
  const ImuPresence& imu_presence() const { return imu_presence_; }

  BusIngest& ingest() { return ingest_; }

  // The oldest frame result rs-core has made that the caller has not taken, or false. For the thread that
  // writes odom.csv (one consumer): the core never waits for it, a full queue counts a drop.
  bool pop_result(FrameResult* out) {
    FrameResult* r = odom_rows_.front();
    if (r == nullptr) return false;
    *out = *r;
    odom_rows_.pop();
    return true;
  }
  std::uint64_t results_dropped() const { return odom_rows_.dropped(); }
  // The same for the bus thread's pose message (one consumer: that thread).
  bool pop_pose(FrameResult* out) {
    FrameResult* r = pose_rows_.front();
    if (r == nullptr) return false;
    *out = *r;
    pose_rows_.pop();
    return true;
  }
  std::uint64_t poses_dropped() const { return pose_rows_.dropped(); }
  // The camera view's messages for the bus thread's CameraViewPublisher (one consumer: that thread), or null (slam_camera_view = off, no camera floor).
  SpscRing<CameraViewMsg>* camera_view_ring() { return camview_ring_.get(); }
  // The map's batches of changed tiles, for the bus thread's MapPublisher (one consumer: that thread), or null
  // when the run has no map. Only batches the mapper made with Parts::map.publish.
  SpscRing<MapTileMsg>* map_tiles() { return map_ ? &map_->tiles() : nullptr; }
  // The driven path's snapshots for the bus thread's TrailPublisher (trail_feed.hpp; one consumer: that thread), or null with no map.
  const TrailFeed* trail() const { return map_ ? map_->trail() : nullptr; }
  // The mapper, to read once stop() has returned (its thread has ended).
  const MapWorker* map_worker() const { return map_.get(); }
  const FloorFeed* floor_feed() const { return floor_feed_.get(); }  // after stop()
  HomeService* home() { return home_.get(); }                        // the home marker's detector and fix, or null
  // The cost per frame and the frames dropped, per run, for the run's meta (frame_cost.hpp; rover-bot#38): add it to the run's extras.
  FrameCostRun* frame_cost() {
    if (!frame_cost_wired_) {
      frame_cost_wired_ = true;
      frame_cost_.set_counters([this]() {
        FrameCostRun::Counters c;
        c.offered = frames_received_.load(std::memory_order_relaxed);
        c.dropped_core = core_frames_.dropped();
        c.dropped_recorder = writer_ != nullptr ? rec_frames_.dropped() : 0;
        return c;
      });
    }
    return &frame_cost_;
  }
  std::uint64_t floor_frames_dropped() const { return floor_ring_ ? floor_ring_->dropped() : 0; }
  // A time-of-flight frame (tof_frame.hpp) from its reader: ONE producer thread only (the twin's file reader here, the Pi's sensor reader
  // on the rover: tof_read_loop.hpp). It goes to the recorder as a kEvTof event whenever the recorder runs (a recording, or the record
  // published on the bus, which the console reads: rover-bot#228), whatever the map does with it; then to the mapper (rs-map) when the
  // map has a time-of-flight layer. False when the app has no time-of-flight map (MapConfig::tof.enabled off) or the queue to the mapper
  // was full (counted).
  bool push_tof(const TofFrame& raw) {
    tof_frames_.fetch_add(1, std::memory_order_relaxed);
    tof_presence_.note_frame(boot_ns(), static_cast<std::int64_t>(raw.boot_ns));  // (a ranging frame arrived: this makes the sensor "on"; as fresh as its own time, gap 10)
    // The one place frames enter: the mount's orientation is applied here, once, so that the recording (and so the console), the map and the stop all
    // get the scene's left on the left (rover-bot#240 gap 3; slam_tof_flip_cols / slam_tof_flip_rows, tof_frame.hpp orient_tof).
    TofFrame turned;
    const TofFrame* use = &raw;
    if (parts_.tof_flip_cols || parts_.tof_flip_rows) {
      turned = raw;
      orient_tof(&turned, parts_.tof_flip_cols, parts_.tof_flip_rows);
      use = &turned;
    }
    const TofFrame& f = *use;
    if (writer_ != nullptr) {
      if (BusMsg* m = rec_tof_.claim()) {
        m->t_ns = static_cast<std::int64_t>(f.boot_ns);
        m->kind = kEvTof;
        m->len = static_cast<std::uint16_t>(encode_tof(f, m->data));
        rec_tof_.publish();
      } else {
        rec_tof_.count_drop();
      }
    }
    if (!tof_ring_) return false;
    if (TofFrame* s = tof_ring_->claim()) {
      *s = f;
      tof_ring_->publish();
      return true;
    }
    tof_ring_->count_drop();
    return false;
  }
  std::uint64_t tof_frames() const { return tof_frames_.load(std::memory_order_relaxed); }    // every frame pushed, the map's or not
  std::uint64_t tof_frames_dropped() const { return tof_ring_ ? tof_ring_->dropped() : 0; }  // the mapper's queue was full
  std::uint64_t tof_frames_dropped_recorder() const { return writer_ != nullptr ? rec_tof_.dropped() : 0; }
  // The real sensor's reader (tof_read_loop.hpp), run on a thread of its own (rs-tofrd) from start() to stop(): the one caller of push_tof
  // on the rover. Before start(); not with Parts::sim_tof (the twin's frames are the one producer then, and the reader is not started).
  void set_tof_reader(TofReadLoop* r) {
    tof_reader_ = r;
    if (r != nullptr) r->set_presence(&tof_presence_);
  }
  // Whether the time-of-flight sensor is there and working: "on" only after the first ranging frame (sensor_presence.hpp TofPresence, rover-bot#240 gap 4).
  // Expected when a reader is set or the twin sends frames.
  const TofPresence& tof_presence() const { return tof_presence_; }
  // Whether the camera's frames are live (rover-bot#240 gap 7): a live frame within Parts::camera_window_ns; stale and repeated ones counted, not used.
  const CameraPresence& camera_presence() const { return camera_presence_; }
  // The explorer, or null when it is off. Its out() queue is the bus thread's to take; it is read once stop() has returned.
  ExploreService* explore() { return explore_.get(); }
  const std::atomic<bool>& stop_flag() const { return stop_; }
  const FrameSourceStats& source_stats() const { return source_.stats(); }
  const RecorderStats& recorder_stats() const { return rec_stats_; }

  // Starts the threads.
  void start() {
    if (started_) return;
    started_ = true;
    tof_presence_.set_expected(!parts_.sim_tof.empty() || tof_reader_ != nullptr);
    if (explore_) explore_->set_tof_presence(&tof_presence_);
    camera_presence_.set_expected(true);  // (the frame thread always reads the camera's stream)
    if (explore_) explore_->set_camera_presence(&camera_presence_);
    if (writer_ != nullptr) recorder_thread_ = std::thread([this] { recorder_main(); });
    if (map_) map_thread_ = std::thread([this] { map_main(); });
    core_thread_ = std::thread([this] { core_main(); });
    if (imu_bus_ != nullptr) {
      imu_thread_ = std::thread([this] {
        imu_main();
        imu_done_.store(true, std::memory_order_release);  // (the last thing it does: stop() joins on it, or leaves it behind)
      });
    }
    if (!parts_.sim_sensors.empty()) sim_thread_ = std::thread([this] { sim_sensors_main(); });
    // (The twin's frames are read whether or not the map uses them: the recorder takes them either way, push_tof.)
    if (!parts_.sim_tof.empty()) sim_tof_thread_ = std::thread([this] { sim_tof_main(); });
    if (parts_.sim_tof.empty() && tof_reader_ != nullptr) {
      tof_read_thread_ = std::thread([this] {
        name_thread("rs-tofrd");
        tof_reader_->run(stop_, [this](const TofFrame& f) { push_tof(f); });
        tof_done_.store(true, std::memory_order_release);
      });
    }
    frame_thread_ = std::thread([this] { frame_main(); });
  }

  static constexpr std::int64_t kAfterReleaseNs = 500000000LL;  // stop(): the camera and State run on this long after the RELEASE of a run it ended

  // Ends the producers, then the core and the recorder once they have drained. Safe to call twice.
  void stop() {
    if (!started_ || stopped_) return;
    stopped_ = true;
    // An explorer that holds control ends its run the way a limit does (zero, HOME, RELEASE) while everything
    // still runs: up to 8 s. A join of saved maps under way is cancelled meanwhile, and answered "cancelled" by the service's pass (the map thread
    // runs on until then; the bus thread puts the answer before the bus closes). One that has not ended within the 8 s is waited for by
    // stop_join below, unanswered.
    if (explore_) {
      explore_->cancel_join();
      const bool run_on = !explore_->quiescent();
      explore_->request_end();
      const std::int64_t give_up = boot_ns() + 8000000000;
      while ((!explore_->quiescent() || explore_->join_under_way()) && boot_ns() < give_up) sleep_for_ns(20000000);
      // The RELEASE that ended the run makes roverd stop the wheels once more, one command more in its count. The camera runs on until the State that
      // counts it (every 50 ms) and then a frame have come: else the rest record is older than the last command and has no evidence
      // (station_keeper.hpp write_rest). With no run on, a shutdown sends nothing.
      if (run_on) sleep_for_ns(kAfterReleaseNs);
    }
    stopped_at_ns_.store(boot_ns());  // (the camera's state at the end is judged as of here: summary())
    stop_.store(true, std::memory_order_release);
    if (frame_thread_.joinable()) frame_thread_.join();
    if (sim_thread_.joinable()) sim_thread_.join();
    if (sim_tof_thread_.joinable()) sim_tof_thread_.join();
    // The two threads that touch the I2C bus. A transaction on a bus whose line is held low can block in the kernel for minutes, out of reach of a
    // signal (rover-bot#240: the IMU's failure on 2026-12-14), and a join waits for ever. So each gets one deadline, together, on the monotonic
    // clock; a thread that is not done by then is left behind (join_bounded) and the shutdown goes on: the core, the map and the recorder drain, the
    // map is saved and the recording closed, whatever the bus does. (In the normal case both end within one transaction of stop_, a few ms.)
    {
      const std::int64_t deadline = boot_ns() + parts_.bus_join_ns;
      imu_left_behind_.store(!join_bounded(imu_thread_, imu_done_, deadline, "IMU"));
      join_bounded(tof_read_thread_, tof_done_, deadline, "time-of-flight reader");
    }
    producers_done_.store(true, std::memory_order_release);
    if (core_thread_.joinable()) core_thread_.join();
    if (map_thread_.joinable()) map_thread_.join();
    if (explore_) explore_->stop_join();  // a join of saved maps under way ends, cancelled (it uses actions_, destroyed after this)
    if (hand_) hand_->finish(boot_ns());  // (a hand drive under way ends its recording while the recorder still runs)
    if (recorder_thread_.joinable()) recorder_thread_.join();
  }

  void request_stop() { stop_.store(true, std::memory_order_release); }

  // Joins `t` when `done` says it has ended, waiting (asleep, in 5 ms steps) until the boot-clock `deadline_ns`; else leaves it behind: detached and
  // counted. HOW THAT IS SAFE: the thread keeps running (it is in the kernel), and when it returns it touches this object (its rings, counters and
  // stats) and the bus object main made. Neither is destroyed while it can run: ~Slam ends the process rather than destroy a Slam with a thread left
  // behind (abandoned_), main ends the process (std::_Exit, no destructors) before its own stack goes, and the late writes are to atomics and rings
  // nobody reads any more; the one plain member it writes (imu_stats_) is under imu_stats_mu_ and skipped once the thread is orphaned.
  // False when it left the thread behind.
  bool join_bounded(std::thread& t, const std::atomic<bool>& done, std::int64_t deadline_ns, const char* what) {
    if (!t.joinable()) return true;
    while (!done.load(std::memory_order_acquire) && boot_ns() < deadline_ns) sleep_for_ns(5000000);
    if (done.load(std::memory_order_acquire)) {
      t.join();
      return true;
    }
    {
      std::lock_guard<std::mutex> g(imu_stats_mu_);
      imu_orphaned_ = true;
    }
    std::fprintf(stderr,
                 "roverslam: the %s thread did not end within %.1f s (a bus call stuck in the kernel?): leaving it behind and going on: the map is "
                 "saved and the recording closed without it\n",
                 what, static_cast<double>(parts_.bus_join_ns) / 1e9);
    t.detach();
    abandoned_.fetch_add(1);
    return false;
  }

  // The counts so far (final after stop()).
  Summary summary() const {
    Summary s;
    const FrameSourceStats& f = source_.stats();
    s.frames_received = frames_received_.load(std::memory_order_relaxed);
    s.frames_without_sensor_time = no_sensor_time_.load(std::memory_order_relaxed);
    s.frames_dropped_recorder = writer_ != nullptr ? rec_frames_.dropped() : 0;
    s.frames_dropped_core = core_frames_.dropped();
    s.frames_decoded = decoded_.load(std::memory_order_relaxed);
    s.decode_failures = decode_failures_.load(std::memory_order_relaxed);
    s.decode_total_ns = decode_total_ns_.load(std::memory_order_relaxed);
    s.decode_max_ns = decode_max_ns_.load(std::memory_order_relaxed);
    s.rec_frames_high_water = rec_frames_.high_water();
    s.core_frames_high_water = core_frames_.high_water();
    s.stream_connects = f.connects.load();
    s.stream_disconnects = f.disconnects.load();
    s.stream_failed_connects = f.failed_connects.load();
    s.stream_refused = f.refused.load();
    s.stream_stalls = f.stalls.load();
    s.stream_parts_dropped = f.parts_dropped.load();
    s.stream_bytes = f.bytes.load();
    s.imu_present = imu_bus_ != nullptr;
    s.imu_samples = imu_samples_.load(std::memory_order_relaxed);
    s.imu_dropped_recorder = writer_ != nullptr ? rec_imu_.dropped() : 0;
    s.imu_dropped_core = core_imu_.dropped();
    s.rec_imu_high_water = rec_imu_.high_water();
    if (stopped_) {
      std::lock_guard<std::mutex> g(imu_stats_mu_);
      s.imu_stats = imu_stats_;
    }
    s.imu_reports = imu_presence_.reports();
    s.imu_last_report_ns = imu_presence_.last_ns();
    s.bus_threads_abandoned = static_cast<std::uint64_t>(abandoned_.load());
    s.imu_left_behind = imu_left_behind_.load();
    {  // a gyro that answered and was silent at the stop is not "answering" (rover-bot#240: a bus that hung during the run)
      const std::int64_t at = stopped_at_ns_.load();
      if (s.imu_reports > 0 && at != 0 && at - s.imu_last_report_ns > parts_.explore.gyro.window_ns)
        s.imu_silent_at_stop_s = static_cast<double>(at - s.imu_last_report_ns) / 1e9;
    }
    s.tof_expected = tof_presence_.expected();
    tof_presence_.words(boot_ns(), parts_.tof_window_ns, s.tof_words, sizeof s.tof_words);
    s.frames_repeated = camera_presence_.repeated();
    s.frames_stale = camera_presence_.stale();
    const std::int64_t cam_at = stopped_at_ns_.load();
    camera_presence_.words(cam_at != 0 ? cam_at : boot_ns(), parts_.camera_window_ns, s.camera_words, sizeof s.camera_words);
    s.bus_received = ingest_.received();
    s.bus_oversize = ingest_.oversize();
    s.bus_dropped_recorder = writer_ != nullptr ? rec_bus_.dropped() : 0;
    s.bus_dropped_core = core_bus_.dropped();
    s.rec_bus_high_water = rec_bus_.high_water();
    s.recording = writer_ != nullptr;
    s.rec_frames_written = rec_stats_.frames_written.load();
    s.rec_imu_written = rec_stats_.imu_written.load();
    s.rec_imu_restarts_written = rec_stats_.imu_restarts_written.load();
    s.rec_bus_written = rec_stats_.bus_written.load();
    s.rec_notes_written = rec_stats_.notes_written.load();
    s.rec_lost_to_failure = rec_stats_.lost_to_write_failure.load();
    s.rec_slow_writes = rec_stats_.slow_writes.load();
    s.rec_max_write_ns = rec_stats_.max_write_ns.load();
    s.rec_failed = rec_stats_.failed.load();
    if (map_) {
      s.map_on = true;
      s.map_events_dropped = map_->events().dropped();
      if (stopped_) {
        s.map_worker = map_->stats();
        s.mapper = map_->mapper().stats();
        s.map_tiles = map_->mapper().grid().tiles();
        s.map_revision = map_->mapper().grid().revision();
      }
    }
    if (stopped_) {
      s.core = core_report_;
      s.core_frame_latency_max_ns = core_latency_max_;
      s.core_frame_latency_sum_ns = core_latency_sum_;
      s.core_frames_taken = core_frames_taken_;
    }
    return s;
  }

 private:
  static bool power_of_two(std::uint64_t n) { return n != 0 && (n & (n - 1)) == 0; }

  // ---- frame thread ----
  void frame_main() {
    name_thread("rs-frame");
    const bool rec = writer_ != nullptr;
    source_.run(
        [&](const MjpegFrame& f, std::int64_t arrival_ns) {
          frames_received_.fetch_add(1, std::memory_order_relaxed);
          const bool have_sensor = f.sensor_boot_ns >= 0;
          if (!have_sensor) no_sensor_time_.fetch_add(1, std::memory_order_relaxed);
          const std::int64_t t = have_sensor ? f.sensor_boot_ns : arrival_ns;
          // Only a live frame goes on (rover-bot#240 gap 7): the last one again, or one older than camera_stale_ns on arrival, is counted, said
          // at the 1st, 2nd, 4th... and dropped here, before the recorder (a replay is then what the run used), the core, the keyframes and the floor.
          switch (camera_gate_.judge(f.seq, f.stream_id, f.sensor_boot_ns, arrival_ns)) {
            case CameraFrameGate::Verdict::kLive:
              camera_presence_.note_live(arrival_ns, t);
              break;
            case CameraFrameGate::Verdict::kRepeated:
              camera_presence_.note_repeated(arrival_ns);
              if (power_of_two(camera_presence_.repeated()))
                std::fprintf(stderr, "roverslam: camera: frame %llu (stream %llu) is not newer than the last one (repeated): not used (%llu so far)\n",
                             static_cast<unsigned long long>(f.seq), static_cast<unsigned long long>(f.stream_id),
                             static_cast<unsigned long long>(camera_presence_.repeated()));
              return;
            case CameraFrameGate::Verdict::kStale:
              camera_presence_.note_stale(arrival_ns, arrival_ns - f.sensor_boot_ns);
              if (power_of_two(camera_presence_.stale()))
                std::fprintf(stderr, "roverslam: camera: frame %llu is %.2f s old on arrival (over %.1f s): stale, not used (%llu so far)\n",
                             static_cast<unsigned long long>(f.seq), static_cast<double>(arrival_ns - f.sensor_boot_ns) / 1e9,
                             static_cast<double>(parts_.camera_stale_ns) / 1e9, static_cast<unsigned long long>(camera_presence_.stale()));
              return;
          }
          if (rec) {
            if (f.size > kMaxJpeg) {
              rec_frames_.count_drop();
            } else if (JpegSlot* s = rec_frames_.claim()) {
              s->sensor_boot_ns = t;
              s->arrival_ns = arrival_ns;
              s->seq = f.seq;
              s->camera_stream = f.stream_id;
              s->no_sensor_time = !have_sensor;
              s->size = static_cast<std::uint32_t>(f.size);
              std::memcpy(s->data, f.jpeg, f.size);  // the one copy: the bytes are the socket buffer's
              rec_frames_.publish();
            }
          }
          if (parts_.decoder != nullptr) {
            if (GreySlot* g = core_frames_.claim()) {
              const std::int64_t t0 = boot_ns();
              int w = 0, h = 0;
              if (parts_.decoder->decode_half_grey(f.jpeg, f.size, g->data, kMaxGrey, &w, &h)) {
                const std::int64_t dt = boot_ns() - t0;
                decoded_.fetch_add(1, std::memory_order_relaxed);
                decode_total_ns_.fetch_add(dt, std::memory_order_relaxed);
                if (dt > decode_max_ns_.load(std::memory_order_relaxed)) decode_max_ns_.store(dt, std::memory_order_relaxed);
                g->t_ns = t;
                g->index = f.index;
                g->width = w;
                g->height = h;
                if (keep_frames_) {  // a frame for the keyframes: its JPEG as it came, and how sharp it is (a few thousand pixels)
                  if (f.size > kMaxKeyJpeg) {
                    keep_frames_->count_drop();
                  } else if (KeyFrameSlot* k = keep_frames_->claim()) {
                    k->sensor_boot_ns = t;
                    k->arrival_ns = arrival_ns;
                    k->index = f.index;
                    k->sharpness = frame_sharpness(g->data, w, h);
                    k->size = static_cast<std::uint32_t>(f.size);
                    std::memcpy(k->data, f.jpeg, f.size);
                    keep_frames_->publish();
                  }
                }
                core_frames_.publish();
              } else {
                decode_failures_.fetch_add(1, std::memory_order_relaxed);
              }
            }
            // The camera's floor: one frame in a quarter second, the JPEG copied into a slot made at construction (nothing allocated,
            // no lock, a full ring drops and counts); rs-map decodes and follows it.
            // The home marker's detector shares the ring (one decode), at its own rate, and never on a frame the pipeline is late on: the core has
            // another frame waiting besides this one, or rs-map has not taken the last two.
            const bool want_floor = floor_ring_ && floor_on_ && floor_feed_->due(t);
            const bool want_home = home_ && home_->due(t, core_frames_.size() >= 2 || floor_ring_->size() >= 2);
            if (want_floor || want_home) {
              if (f.size > kMaxKeyJpeg) {
                floor_ring_->count_drop();
              } else if (FloorJpegSlot* fs = floor_ring_->claim()) {
                fs->t_ns = t;
                fs->flags = static_cast<std::uint8_t>((want_floor ? kFrameForFloor : 0) | (want_home ? kFrameForHome : 0));
                fs->size = static_cast<std::uint32_t>(f.size);
                std::memcpy(fs->data, f.jpeg, f.size);
                floor_ring_->publish();
              }
            }
          }
        },
        [&](FrameSource::Note code, std::uint32_t value, std::int64_t t_ns) {
          if (!rec) return;
          if (NoteMsg* n = rec_notes_.claim()) {
            n->t_ns = t_ns;
            n->kind = kEvStream;
            n->len = kStreamPayload;
            std::memset(n->data, 0, sizeof n->data);
            n->data[0] = code;
            wire::put32(n->data + 4, value);
            rec_notes_.publish();
          }
        });
  }

  // ---- IMU thread ----
  void imu_main() {
    name_thread("rs-imu");
    bno08x::Bno08x<ImuBus> drv(*imu_bus_, parts_.imu);
    std::uint64_t seen_restarts = 0, seen_unsolicited = 0, seen_re_enables = 0;
    const bool rec = writer_ != nullptr;
    const auto push = [&](const ImuMsg& m) {
      if (rec) {
        if (ImuMsg* s = rec_imu_.claim()) {
          *s = m;
          rec_imu_.publish();
        }
      }
      if (ImuMsg* s = core_imu_.claim()) {
        *s = m;
        core_imu_.publish();
      }
      if (keep_imu_ && m.report_id == 0x01) {  // a full ring drops a sample: the attitude takes the median of what is left
        if (ImuMsg* s = keep_imu_->claim()) {
          *s = m;
          keep_imu_->publish();
        }
      }
    };
    const auto on_event = [&](const bno08x::Event& e, std::int64_t packet_ns) {
      if (e.kind != bno08x::EventKind::kSample) return;
      const bno08x::Sample& s = e.sample;
      ImuMsg m{};
      m.t_ns = bno08x::sample_time_ns(packet_ns, s);
      m.packet_ns = packet_ns;
      m.kind = 0;
      m.report_id = s.report_id;
      m.accuracy = s.accuracy;
      m.sequence = s.sequence;
      m.count = s.count;
      for (int k = 0; k < 4; ++k) {
        m.raw[k] = s.raw[k];
        m.v[k] = static_cast<float>(s.v[k]);
      }
      imu_samples_.fetch_add(1, std::memory_order_relaxed);
      imu_presence_.note(boot_ns());  // (a report arrived: the device answered; its own sample time may be earlier)
      push(m);
    };
    while (!stop_.load(std::memory_order_relaxed)) {
      const std::int64_t next = drv.step(on_event);
      const bno08x::Stats& st = drv.stats();
      const auto restart = [&](std::uint8_t cause) {
        ImuMsg m{};
        m.t_ns = boot_ns();
        m.kind = cause;
        m.restarts = static_cast<std::uint32_t>(st.restarts);
        m.unsolicited = static_cast<std::uint32_t>(st.unsolicited_resets);
        m.attempts = static_cast<std::uint32_t>(st.attempts);
        push(m);
      };
      if (st.restarts != seen_restarts) {
        seen_restarts = st.restarts;
        restart(1);
      }
      if (st.unsolicited_resets != seen_unsolicited) {
        seen_unsolicited = st.unsolicited_resets;
        restart(2);
      }
      if (st.re_enables != seen_re_enables) {  // a Set Feature sent again: a restart event of cause 3, not a restart
        seen_re_enables = st.re_enables;
        ImuMsg m{};
        m.t_ns = boot_ns();
        m.kind = 3;
        m.restarts = static_cast<std::uint32_t>(st.restarts);
        m.unsolicited = static_cast<std::uint32_t>(st.unsolicited_resets);
        m.attempts = static_cast<std::uint32_t>(st.attempts);
        m.re_enables = static_cast<std::uint32_t>(st.re_enables);
        push(m);
      }
      // Never asleep for long: a stop request is seen within 50 ms.
      const std::int64_t now = boot_ns();
      imu_bus_->sleep_until(next < now + 50000000 ? next : now + 50000000);
    }
    {
      std::lock_guard<std::mutex> g(imu_stats_mu_);
      if (!imu_orphaned_) imu_stats_ = drv.stats();
    }
    if (!parts_.imu_keep_on) drv.shutdown();
  }

  // ---- the twin's simulated gyro and true pose (TWIN ONLY: Parts::sim_sensors is set by --sim-sensors, which main.cpp
  // refuses unless the odometry profile is the twin's) ----
  // The file is appended to by sim/rover_twin.py (--sim-sensors): 48-byte little-endian records, int64 boot_ns, float
  // gyro_z (rad/s, already noisy and quantised like the hub's Q9), uint32 flags (bit 0: the gyro dropped out, no gyro
  // sample), float gyro_x and gyro_y (the roll and pitch rates: 0, or the vibration model's, sim/imu_vibration.py), then
  // float64 x, y, yaw of the true pose in the frame of the twin's start. The gyro goes where the real IMU's
  // reports go (the recorder and the core) as report 0x02; the true pose goes to the core only, as report 0xF0.
  void sim_sensors_main() {
    name_thread("rs-sim");
    std::FILE* f = nullptr;
    while (!stop_.load(std::memory_order_relaxed) && (f = std::fopen(parts_.sim_sensors.c_str(), "rb")) == nullptr) sleep_for_ns(20000000);
    if (f == nullptr) return;
    unsigned char rec[48];
    std::size_t have = 0;
    while (!stop_.load(std::memory_order_relaxed)) {
      const std::size_t n = std::fread(rec + have, 1, sizeof rec - have, f);
      have += n;
      if (have < sizeof rec) {
        std::clearerr(f);
        sleep_for_ns(2000000);
        continue;
      }
      have = 0;
      std::int64_t t_ns;
      float gyro, gyro_x, gyro_y;
      std::uint32_t flags;
      double x, y, yaw;
      std::memcpy(&t_ns, rec, 8);
      std::memcpy(&gyro, rec + 8, 4);
      std::memcpy(&flags, rec + 12, 4);
      std::memcpy(&gyro_x, rec + 16, 4);
      std::memcpy(&gyro_y, rec + 20, 4);
      std::memcpy(&x, rec + 24, 8);
      std::memcpy(&y, rec + 32, 8);
      std::memcpy(&yaw, rec + 40, 8);
      if ((flags & 1u) == 0) {
        ImuMsg m{};
        m.t_ns = t_ns;
        m.packet_ns = t_ns;
        m.kind = 0;
        m.report_id = 0x02;
        m.accuracy = 3;
        m.count = 3;
        m.raw[0] = static_cast<std::int16_t>(std::lround(static_cast<double>(gyro_x) * 512.0));
        m.raw[1] = static_cast<std::int16_t>(std::lround(static_cast<double>(gyro_y) * 512.0));
        m.raw[2] = static_cast<std::int16_t>(std::lround(static_cast<double>(gyro) * 512.0));
        m.v[0] = static_cast<float>(m.raw[0] / 512.0);
        m.v[1] = static_cast<float>(m.raw[1] / 512.0);
        m.v[2] = static_cast<float>(m.raw[2] / 512.0);
        imu_samples_.fetch_add(1, std::memory_order_relaxed);
        imu_presence_.note(boot_ns());  // (the twin's gyro answers while it sends samples: its --gyro-off, or a dropout, sends none)
        if (writer_ != nullptr) {
          if (ImuMsg* s = rec_imu_.claim()) {
            *s = m;
            rec_imu_.publish();
          }
        }
        if (ImuMsg* s = core_imu_.claim()) {
          *s = m;
          core_imu_.publish();
        }
      }
      if (parts_.core.sim_true_pose) {
        ImuMsg m{};
        m.t_ns = t_ns;
        m.packet_ns = t_ns;
        m.kind = 0;
        m.report_id = 0xF0;
        m.count = 3;
        m.v[0] = static_cast<float>(x);
        m.v[1] = static_cast<float>(y);
        m.v[2] = static_cast<float>(yaw);
        if (ImuMsg* s = core_imu_.claim()) {
          *s = m;
          core_imu_.publish();
        }
      }
    }
    std::fclose(f);
  }

  // ---- the twin's simulated time-of-flight frames (TWIN ONLY: Parts::sim_tof, --sim-tof) ----
  // One record per frame: i64 t_ns (the boot clock, as the gyro file's) then the frame as tof_record.hpp writes it (8 x 8: 392 bytes).
  void sim_tof_main() {
    name_thread("rs-tof");
    std::FILE* f = nullptr;
    while (!stop_.load(std::memory_order_relaxed) && (f = std::fopen(parts_.sim_tof.c_str(), "rb")) == nullptr) sleep_for_ns(20000000);
    if (f == nullptr) return;
    constexpr std::size_t kRec = 8 + 8 + 64 * 6;
    unsigned char rec[kRec];
    std::size_t have = 0;
    while (!stop_.load(std::memory_order_relaxed)) {
      const std::size_t n = std::fread(rec + have, 1, kRec - have, f);
      have += n;
      if (have < kRec) {
        std::clearerr(f);
        sleep_for_ns(2000000);
        continue;
      }
      have = 0;
      std::int64_t t_ns;
      std::memcpy(&t_ns, rec, 8);
      TofFrame fr;
      const std::size_t side = rec[8];  // a 4 x 4 frame is the first 8 + 96 bytes of the payload, the rest zeros
      if (decode_tof(t_ns, rec + 8, 8 + side * side * 6, &fr)) push_tof(fr);
    }
    std::fclose(f);
  }

  // ---- core thread ----
  void core_main() {
    name_thread("rs-core");
    MapEventTap map_tap(map_ ? &map_->events() : nullptr);
    ResultRing results(&odom_rows_, &pose_rows_, parts_.core.pan_sign, map_ ? &map_tap : nullptr, explore_ ? &explore_->pose_in() : nullptr);
    Core core(parts_.core, parts_.tracker, &results);
    core.set_clock(&boot_ns);  // the filter's cost per frame
    if (map_) core.set_state_tap(&map_tap);
    if (keeper_ || home_ || actions_) core.set_fix_slot(&fix_slot_);  // (the station corrector's fixes, the home marker's, and a person's word about the pose)
    for (;;) {
      const bool done = producers_done_.load(std::memory_order_acquire);
      bool any = false;
      // The IMU and the bus first: a frame's result wants the gyro and the State up to its time, and
      // those are ahead of the frame by its decode and queue. (The library answers by time, so the
      // order only decides how soon a result is complete.)
      while (ImuMsg* m = core_imu_.front()) {
        any = true;
        if (m->kind == 0) {
          ImuIn in;
          in.t_ns = m->t_ns;
          in.report_id = m->report_id;
          in.accuracy = m->accuracy;
          in.sequence = m->sequence;
          in.count = m->count;
          for (int k = 0; k < 4; ++k) in.v[k] = m->v[k];
          core.on_imu(in);
        } else if (m->kind != 3) {  // cause 3 (a re-enable) is for the recording only: the hub did not restart
          ImuRestartIn in;
          in.t_ns = m->t_ns;
          in.cause = m->kind;
          core.on_imu_restart(in);
        }
        core_imu_.pop();
      }
      while (BusMsg* m = core_bus_.front()) {
        any = true;
        BusIn in;
        in.t_ns = m->t_ns;
        in.kind = m->kind;
        in.bytes = m->data;
        in.len = m->len;
        core.on_bus(in);
        core_bus_.pop();
      }
      if (GreySlot* g = core_frames_.front()) {
        any = true;
        const std::int64_t now = boot_ns();
        const std::int64_t lat = now - g->t_ns;
        core_latency_sum_ += lat;
        if (lat > core_latency_max_) core_latency_max_ = lat;
        ++core_frames_taken_;
        FrameIn in;
        in.t_ns = g->t_ns;
        in.index = g->index;
        in.grey = g->data;
        in.width = g->width;
        in.height = g->height;
        core.on_frame(in);
        const std::int64_t cost = boot_ns() - now;
        core.note_frame_cost(cost);
        frame_cost_.note(cost, lat);
        core_frames_.pop();  // one frame, then the inputs again: a long frame must not leave the IMU queue unread
      }
      if (done && !any) break;
      if (!any) sleep_for_ns(1000000);
    }
    core.flush();
    core_report_ = core.report();
    core_done_.store(true, std::memory_order_release);  // the map's inputs are complete
  }

  // ---- map thread: the mapper (map_service.hpp) ----
  void map_main() {
    name_thread("rs-map");
    map_->set_clock(&boot_ns);  // the cost of a reading and of a batch
    const bool publish = parts_.map.publish;
    if (explore_) explore_->set_clock(&boot_ns);  // the cost of a plan
    if (floor_feed_) floor_feed_->set_clock(&boot_ns);
    if (home_) home_->set_clock(&boot_ns);
    if (explore_) explore_->set_frame(map_->total_frame(), false);
    for (;;) {
      const bool done = core_done_.load(std::memory_order_acquire);
      map_->set_free_driving(!explore_ || explore_->quiescent());  // no run on: a person (or anything) that moves the rover is mapped by hand
      if (keeper_) {
        keeper_->drain_frames();
        keeper_->drain_imu();
      }
      // The camera's frames first: the mapper keeps their cells until the frame's pose has come (the events below).
      bool any = floor_feed_ && floor_feed_->drain(floor_ring_.get());
      if (tof_ring_) {  // the time-of-flight frames: the mapper keeps them until their pose has come
        Mapper* mp = map_->mapper_for_feed();
        while (TofFrame* s = tof_ring_->front()) {
          any = true;
          mp->on_tof_frame(*s);
          tof_ring_->pop();
        }
      }
      any = map_->step(boot_ns(), publish) || any;
      say_start_patch();
      if (keeper_) {  // the start-up check of where the rover is: the first frame at rest against the saved one
        map_->idle(boot_ns());
        RestOutcome ro;
        if (keeper_->take_rest_outcome(&ro)) apply_rest_outcome(ro);
      }
      {
        FrameOrigin changed;
        if (map_->take_frame_change(&changed) && explore_) explore_->set_frame(changed, true);
      }
      // The explorer, if it is on, looks at the map this thread has just brought up to date.
      // The camera's range straight ahead, when a new frame was dealt with (slam_range_sensor = none: the explorer's stop).
      if (explore_ && !done && parts_.explore.config.camera_range) {
        const CameraRangeIn& cr = map_->mapper().camera_range();
        if (cr.seq != cam_range_seq_) {
          cam_range_seq_ = cr.seq;
          explore_->on_camera_range(boot_ns(), cr);
        }
      }
      if (explore_ && !done && tof_ring_ && parts_.explore.config.tof_range) {  // the sensor's range straight ahead (slam_range_sensor = tof)
        const TofRangeIn& tr = map_->mapper().tof_range();
        if (tr.seq != tof_range_seq_) {
          tof_range_seq_ = tr.seq;
          explore_->on_tof_range(boot_ns(), tr);
        }
      }
      if (explore_ && !done) any = explore_->step(boot_ns(), map_->mapper().grid()) || any;
      if (camview_feed_ && map_->mapper().floor() != nullptr) {  // after the explorer, so a stop decision of this pass goes out with its frame
        const Mapper& mp = map_->mapper();
        camview_feed_->step(boot_ns(), mp.camera_view(), mp.floor()->geometry(), parts_.explore.config.camera, mp.floor()->config().corridor_half_m,
                            &mp.camera_range(), explore_ ? explore_->camera_note() : nullptr);
      }
      if (explore_ && keeper_) {  // the floors it has learned go into the next saved revision
        float f[4];
        if (explore_->floors(f)) keeper_->set_floors(f);
      }
      if (hand_ && keeper_ && map_->views() != nullptr && !done) {  // a hand drive: its episode, its words for the status, its recording
        const ViewKeyframer* vk = map_->views();
        HandDriveIn in;
        in.now_ns = boot_ns();
        in.free = !explore_ || explore_->quiescent();
        in.last_motion_ns = vk->last_motion_ns();
        in.views = vk->stats().requests;
        in.kept = keeper_->stats().views;
        in.tiles = map_->mapper().grid().tiles();
        in.path_m = vk->path_m();
        in.stations = vk->stations_seen();
        hand_->step(in);
        if (explore_) explore_->set_note(hand_->note());
      }
      if (done && !any) break;
      if (!any) sleep_for_ns(5000000);
    }
    map_->finish(boot_ns(), publish);
  }

  // slam_start_learn = floor: what was found standing in the patch the floor model is declared from, a line for each of the start's frames (rs-map's thread).
  void say_start_patch() {
    const FloorLayer* fl = map_->mapper().floor();
    if (fl == nullptr || !fl->config().start_floor_only || fl->start_used() == start_said_) return;
    start_said_ = fl->start_used();
    const FloorStartPatch& p = fl->start_patch();
    if (p.cells > 0)
      std::fprintf(stderr, "roverslam: floor model: something stands in the start's patch: %d cells in %d columns not learned as floor\n", p.cells, p.bands);
    else if (p.floor_pct < 90)
      std::fprintf(stderr, "roverslam: floor model: the start's patch is not one surface (the largest has %d %% of it): all of it learned as floor\n", p.floor_pct);
  }

  // What the start-up check came to (rs-map's thread). Agreed: the pose is measured and a start from the console is allowed. Differed, or no view
  // to compare: a start that went on with the newest map only if verified (new_on_differ) drops it for a NEW map, saying why (the map on disk
  // is left as it was saved: this run saves nothing more); a load, or --continue-map, goes on unverified as it always did.
  // The start's line: start-status.txt (what `make deploy` and `make deployed` print) and MapStatus.end_text while idle (the console).
  void say_start(const std::string& line_in) {
    // a continued map's line says which floor model it went on with (floor_model_store.hpp); a NEW map's does not
    const std::string line = line_in.compare(0, 15, "continuing map ") == 0 ? line_in + parts_.keep.floor_brief : line_in;
    write_start_status(parts_.keep.keeper.root, line);
    if (explore_) explore_->set_start_note(line.c_str());
  }

  void apply_rest_outcome(const RestOutcome& ro) {
    map_->hold_drawing(false);  // the check is over: drawing goes on (a map that is dropped for a new one is not saved again)
    const std::string& root = parts_.keep.keeper.root;
    const std::string& id = parts_.keep.keeper.map_id;
    const std::string cont = "continuing map " + id + (ro.after_cut ? " after a power cut (it was not closed cleanly)" : "");
    if (ro.kind == RestOutcome::kAgree) {
      const std::string line = cont + ", pose verified by the view check (" + ro.text + ")";
      std::fprintf(stderr, "roverslam: %s\n", line.c_str());
      say_start(line);
      if (explore_) explore_->on_pose_measured("the first frame at rest agrees with the saved one");
      return;
    }
    if (ro.kind == RestOutcome::kStill) {  // a blank view, and roverd's word that nothing drove the rover since the save (rest_check.hpp)
      const std::string line = cont + ", pose verified by " + ro.text;
      std::fprintf(stderr, "roverslam: %s\n", line.c_str());
      say_start(line);
      if (explore_) explore_->on_pose_measured("the no-motion rule: roverd ran on since the save and relayed no command, and the view has nothing to check");
      return;
    }
    const char* what = ro.kind == RestOutcome::kDiffer ? "the views differ" : ro.kind == RestOutcome::kMeasured ? "not finished" : "no view to compare";
    if (explore_ && !explore_->map_unverified()) {  // the operator vouched for the pose or a home fix measured it while the check ran: that stands
      if (home_start_said_) {  // (the home marker placed the rover at the start: its line is said already)
        std::fprintf(stderr, "roverslam: the view check ended (%s: %s); the home marker's placement stands\n", what, ro.text.c_str());
        return;
      }
      const std::string line = cont + ", pose verified by the operator's word or a home fix (the check: " + std::string(what) + ": " + ro.text + ")";
      std::fprintf(stderr, "roverslam: %s\n", line.c_str());
      say_start(line);
      return;
    }
    if (ro.new_on_differ && explore_) {
      const std::string why = ro.after_cut && ro.kind == RestOutcome::kNoView
                                  ? "the newest saved map " + id + " was not closed cleanly (a power cut or a kill) and nothing checked where the rover is (" + ro.text +
                                        "); load it with --at-home if the rover is on the marker"
                                  : std::string("the saved pose is not where the rover is (") + what + ": " + ro.text + ")" +
                                        (ro.after_cut ? " after a power cut" : "") + "; load it with --at-home if the rover is on the marker";
      std::string err;
      const std::string text = why + "\n";
      std::fprintf(stderr, "roverslam: NEW map: %s\n", why.c_str());
      if (!map_dir_detail::atomic_write(root + "/" + kStartNewMarker, text.data(), text.size(), &err)) {
        std::fprintf(stderr, "roverslam: cannot write the marker for the new map (%s): this map goes on unverified\n", err.c_str());
        say_start("continuing map " + id + ", pose NOT verified: " + ro.text);
        return;
      }
      std::remove((root + "/" + kStartLoadMarker).c_str());
      say_start("NEW map: " + why + " (restarting)");
      keeper_->abandon_final_save();
      explore_->request_restart();
      return;
    }
    const std::string line = "continuing map " + id + ", pose NOT verified (" + what + ": " + ro.text + "); confirm the position by hand, or let the home marker's fix measure it";
    std::fprintf(stderr, "roverslam: %s\n", line.c_str());
    say_start(line);
  }

  // ---- recorder thread ----
  void recorder_main() {
    name_thread("rs-rec");
    RecorderQueues q;
    q.frames = &rec_frames_;
    q.notes = &rec_notes_;
    q.imu = &rec_imu_;
    q.bus = &rec_bus_;
    q.tof = &rec_tof_;
    Recorder<Writer> rec(*writer_, q, producers_done_, rec_stats_);
    rec.run();
  }

  Parts parts_;
  Writer* writer_;
  ImuBus* imu_bus_;

  SpscRing<JpegSlot> rec_frames_;
  SpscRing<GreySlot> core_frames_;
  SpscRing<ImuMsg> rec_imu_;
  SpscRing<ImuMsg> core_imu_;
  SpscRing<BusMsg> rec_bus_;
  SpscRing<BusMsg> core_bus_;
  SpscRing<BusMsg> rec_tof_;  // the time-of-flight frames' own producer to the recorder (push_tof)
  SpscRing<NoteMsg> rec_notes_;
  SpscRing<FrameResult> odom_rows_;
  SpscRing<FrameResult> pose_rows_;
  std::unique_ptr<ExploreService> explore_;  // before ingest_: BusIngest feeds it
  BusIngest ingest_;

  std::atomic<bool> stop_{false};
  std::atomic<bool> producers_done_{false};
  std::atomic<bool> core_done_{false};
  std::unique_ptr<MapWorker> map_;
  std::unique_ptr<SpscRing<CameraViewMsg>> camview_ring_;  // rs-map -> the bus thread: what the camera believes (null: off)
  std::unique_ptr<CameraViewFeed> camview_feed_;
  std::unique_ptr<SpscRing<FloorJpegSlot>> floor_ring_;  // frame thread -> rs-map (null: no camera floor)
  std::unique_ptr<FloorFeed> floor_feed_;                // due() on the frame thread, the rest on rs-map
  bool floor_on_ = false;                                // the camera's floor is on (the ring may also carry the home marker's frames alone)
  std::unique_ptr<HomeService> home_;                    // due() on the frame thread, the rest on rs-map (null: no home marker)
  int start_said_ = 0;                                    // slam_start_learn = floor: how many of the start's frames have been spoken of (rs-map's)
  bool home_start_said_ = false;                         // the home marker placed the rover at the start, and the start's line says so (rs-map's)
  std::uint64_t cam_range_seq_ = 0;                      // the last camera range given to the explorer (rs-map's)
  std::unique_ptr<SpscRing<TofFrame>> tof_ring_;         // the sensor's reader -> rs-map (null: no time-of-flight map)
  std::atomic<std::uint64_t> tof_frames_{0};
  TofReadLoop* tof_reader_ = nullptr;                    // the real sensor's reader (null: none; the twin's file instead, or nothing)
  std::uint64_t tof_range_seq_ = 0;                      // the last time-of-flight range given to the explorer (rs-map's)
  std::unique_ptr<SpscRing<KeyFrameSlot>> keep_frames_;
  std::unique_ptr<SpscRing<KeepMsg>> keep_msgs_;
  SharedFrame shared_frame_;
  FixSlot fix_slot_;                    // the corrector's pose fixes for the filter (rs-map to rs-core)
  std::unique_ptr<SpscRing<ImuMsg>> keep_imu_;  // declared before keeper_: the keeper holds a pointer to it
  std::unique_ptr<Keeper> keeper_;
  std::unique_ptr<HandDrive> hand_;  // before actions_; null: no views (the explore service's observer is then the recorder itself)
  std::unique_ptr<Actions> actions_;  // after map_ and keeper_ (it points at both)
  FrameSource source_;
  RecorderStats rec_stats_;

  std::atomic<std::uint64_t> frames_received_{0}, no_sensor_time_{0}, decoded_{0}, decode_failures_{0},
      imu_samples_{0};
  std::atomic<std::int64_t> decode_total_ns_{0}, decode_max_ns_{0};

  // Written by one thread, read after it was joined.
  bno08x::Stats imu_stats_;
  mutable std::mutex imu_stats_mu_;    // imu_stats_ and imu_orphaned_: a thread left behind (join_bounded) must not write what the summary reads
  bool imu_orphaned_ = false;
  ImuPresence imu_presence_;
  TofPresence tof_presence_;
  CameraFrameGate camera_gate_{parts_.camera_stale_ns};  // the frame thread's (rover-bot#240 gap 7)
  CameraPresence camera_presence_;
  std::atomic<bool> imu_done_{false}, tof_done_{false};
  std::atomic<int> abandoned_{0};
  std::atomic<bool> imu_left_behind_{false};
  Report core_report_;
  std::int64_t core_latency_max_ = 0, core_latency_sum_ = 0;
  std::uint64_t core_frames_taken_ = 0;
  FrameCostRun frame_cost_;  // noted by the core thread, begun and ended with each run on rs-map
  bool frame_cost_wired_ = false;

  bool started_ = false;
  bool stopped_ = false;
  std::atomic<std::int64_t> stopped_at_ns_{0};
  std::thread frame_thread_, imu_thread_, core_thread_, map_thread_, recorder_thread_, sim_thread_, sim_tof_thread_, tof_read_thread_;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_SLAM_APP_HPP
