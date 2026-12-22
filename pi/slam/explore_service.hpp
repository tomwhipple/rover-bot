// pi/slam/explore_service.hpp: the explorer (explorer.hpp) as a stage of roverslam, and its way to the bus. The service is always
// there and idle; a run begins when the console asks (MapCommand on map/command, docs/interfaces.md section 10 of robo-control) or at
// once when roverslam was started with --explore. Like the sonar mapper's (map_service.hpp) it has no zenoh and no clock of its own in
// here: the tests drive it with their own.
//
//   rs-core   puts each frame's pose (ExplorePoseMsg) into `pose_in()`: one small copy, no allocation, no wait
//   bus       BusIngest puts State, ControlState and Event messages, and the console's MapCommands, into `bus_in()`
//   rs-map    step(): takes both, caches the newest of each, answers the requests, feeds the Explorer of the run that is on, ticks it
//             on the mapper's grid (the thread that writes the grid is the one that reads it, so the planner needs no lock), and
//             what it wants sent is encoded here into `out()` (ExploreOut: which topic and the bytes), the MapStatus with it
//   rs-bus    takes out() and puts each message on the bus (bus_source.hpp), 5 ms at most behind
//
// A RUN is one Explorer, made at the start and kept after the end (its numbers are the shutdown summary's): the Explorer is one-shot
// and an ended run is never taken up again, so a person's TAKE or a Stop that ended it is final until the console asks again.
// What decides who may drive is the Explorer's own control rules (explorer.hpp CONTROL): it asks for control as an agent, never takes
// it from a holder and never when a Stop is latched. A start request is refused before the Explorer is made when the answer is
// already known from what the bus said last (a holder, a latched Stop, no fit robot, a LOST pose, an unverified map).
//
// The map thread's tick allocates nothing: a run's Explorer (and its planner's arrays) are made at the start, and the status is
// encoded into fixed buffers. Saving the map and starting a new one go through MapActions, which the app implements (the keeper
// and the maps' directory: the same code as the command-line options).
//
// The trace (`--explore-trace FILE`) is one CSV row each 100 ms while a run is on: for the tests and for looking at a run afterwards.
#ifndef ROVER_SLAM_EXPLORE_SERVICE_HPP
#define ROVER_SLAM_EXPLORE_SERVICE_HPP

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>
#ifdef __linux__
#include <sys/resource.h>
#include <sys/syscall.h>
#include <unistd.h>
#endif

#include "boot_clock.hpp"
#include "explore_wire.hpp"
#include "explore_box.hpp"
#include "explorer.hpp"
#include "frame_origin.hpp"
#include "join_request.hpp"
#include "map_command_wire.hpp"
#include "messages.hpp"
#include "off_limits.hpp"
#include "roverd_witness.hpp"
#include "run_observer.hpp"
#include "rec_publish.hpp"
#include "sensor_presence.hpp"
#include "spsc_ring.hpp"

namespace rover {
namespace slam {

// What rs-core hands over for each frame: the pose and when it was made (boot clock).
struct ExplorePoseMsg {
  ExplorePose pose;
  std::int64_t rx_ns = 0;
};

enum ExploreOutKind : std::uint8_t { kOutTake = 1, kOutRelease = 2, kOutIntent = 3, kOutHome = 4, kOutStatus = 5, kOutCandidates = 6 };

struct ExploreOut {
  std::uint8_t kind = 0;
  std::uint16_t len = 0;
  unsigned char data[map_wire::kMaxStatusBytes];
};

struct ExploreParts {
  bool enabled = false;         // the service exists (the bus and the map are on)
  bool start_now = false;       // --explore: the first run begins with the service
  bool exit_when_done = false;  // roverslam ends when a run does (a run for a test or a one-shot)
  bool map_unverified = false;  // the map was continued without a check of where the robot is: a start from the console is refused
  bool home_map = false;        // this map began on the home marker (its manifest says "home 1"): MapStatus.home_map
  bool have_store = false;     // there is a maps' directory: save and new map can work
  std::string map_id;           // what MapStatus says the map is
  ExploreConfig config;         // the defaults of a run (the command line's options)
  std::string trace_path;
  bool have_floors = false;  // the breakaway floors the run starts from (restored from the map, or the last saved ones): forward, reverse, pivot left, pivot right
  float floors[4] = {0, 0, 0, 0};
  // The gyro: whether one is expected (an IMU is configured, or the twin's gyro), whether a silent one refuses a run (slam_require_imu) and how lately a
  // report must have come (slam_imu_window_ms). With the presence (set_imu_presence) these decide the run's declared mode (sensor_presence.hpp, rover-bot#240).
  GyroPolicy gyro;
  // The time-of-flight sensor (rover-bot#240 gap 5): a frame within tof_window_ns makes it "there". A run configured for it (config.tof_range) that starts
  // with no fresh frame takes the camera's sweep and look from tof_fallback (the values the settings give without the sensor) and its stop, and says so.
  std::int64_t tof_window_ns = 1000000000;
  // The camera (rover-bot#240 gap 7): a live frame within camera_window_ns makes it "there" (Slam's Parts::camera_window_ns: the same default).
  std::int64_t camera_window_ns = 1000000000;
  struct TofFallback {
    bool have = false;
    double sweep_half_deg = 45, look_r_m = 0.4;
  } tof_fallback;
};

// The rover's pose carried into a joined map (JOIN_AND_CONTINUE, rover-bot#164): where the next start places it, what it is worth, and who said so.
struct CarriedPose {
  double x = 0, y = 0, h = 0;  // the joined map's frame
  double sd_m = 0, sd_h = 0;   // the position's sd (the larger axis) and the heading's: added to the filter's at the start (FrameOrigin sd_*)
  std::string by;              // the requester and the join, for the log and the start line
  std::string id;              // the joined map's id, when the join wrote it (the marker names that map, not whichever has the name by then)
};
// How far the rover may have moved, by the filter's pose, between B's save and the end of the join for its pose at the save still to be carried: a
// stand still's jitter, well inside the carried pose's own sd floor and a rest check's tight bound (rest_check.hpp).
constexpr double kCarryMoveM = 0.03;
constexpr double kCarryTurnRad = 2.0 * 3.14159265358979323846 / 180.0;
// The largest carried sd the next start takes as verified: past it the join's evidence does not place the rover well enough to draw with (the
// filter's own UNCERTAIN limits are near these), and the joined map is kept but not gone on with.
constexpr double kCarryMaxSdM = 0.5;
constexpr double kCarryMaxSdRad = 0.35;

// What the service asks of the map's keeping (rs-map's thread: the app implements it on the keeper and the maps' directory).
class MapActions {
 public:
  virtual ~MapActions() = default;
  // Saves a revision now and names the map; false with the reason in *why.
  virtual bool save(const char* name, std::string* why) = 0;
  // Makes the next start a new map (a marker the next start reads; roverslam then ends and the service manager starts it again).
  virtual bool new_map(std::string* why) = 0;
  virtual std::uint64_t saved_revision() const = 0;
  // The newest revision written, by its manifest's number (a join reads that number back: JoinAsk b_seq); 0 when not known.
  virtual std::uint64_t saved_seq() const { return 0; }
  virtual const char* map_name() const = 0;
  // The off-limits rectangles changed (the console's SET_OFF_LIMITS, already checked): the map's off_limits layer is drawn again and the
  // next saved revision keeps the list.
  virtual void set_off_limits(const OffLimits& list) { (void)list; }
  // The names of the saved maps a LOAD_MAP can use, newest saved first (a map never named is not listed; of two with one name, the newer).
  virtual std::vector<std::string> saved_map_names() const { return {}; }
  // A person's word about the pose (CONFIRM_POSE, rs-map's thread, the rover standing): the filter's covariance is set to what the word is worth,
  // and with at_home the map frame moves so that the pose is the map's origin (only a map whose origin is the home marker). False with *why.
  virtual bool declare_pose(bool at_home, const char* who, std::string* why) {
    (void)at_home;
    (void)who;
    *why = "this run cannot declare a pose";
    return false;
  }
  // Makes the next start continue the saved map called `name` (a marker the next start reads, as new_map's); false with the reason in
  // *why, and *no_such set when no saved map has that name.
  // `at_home_by`, when not empty, is who says the rover is on the home marker: the next start places the rover at that map's origin and
  // takes the pose as verified by that word.
  virtual bool load_map(const char* name, const char* at_home_by, std::string* why, bool* no_such) {
    (void)name;
    (void)at_home_by;
    *no_such = false;
    *why = "this run keeps no saved maps";
    return false;
  }
  // As load_map, with the rover's pose in that map said by a join (JOIN_AND_CONTINUE): the next start places the rover there with that sd and takes
  // the pose as verified by the join's evidence.
  virtual bool load_map_carried(const char* name, const CarriedPose& pose, std::string* why, bool* no_such) {
    (void)name;
    (void)pose;
    *no_such = false;
    *why = "this run keeps no saved maps";
    return false;
  }
  // A join of two saved maps (JOIN_MAPS, rover-bot#164). join_check is rs-map's and quick: whether both names are saved maps; false with
  // *why and the MapRefusal in *refusal. join is the join itself (join_service.hpp run_join), on the service's worker thread, alone: it
  // reads and writes only the maps' directory and must touch nothing else of the app's.
  virtual bool join_check(const JoinAsk& ask, std::string* why, std::uint32_t* refusal) {
    (void)ask;
    *why = "this run cannot join maps";
    *refusal = map_wire::kRefNotSupported;
    return false;
  }
  virtual JoinVerdict join(const JoinAsk& ask) {
    (void)ask;
    JoinVerdict v;
    v.refusal = map_wire::kRefNotSupported;
    v.text = "this run cannot join maps";
    return v;
  }
};

class ExploreService : private ExploreSink {
 public:
  explicit ExploreService(const ExploreParts& parts, std::size_t bus_cap = 256, std::size_t pose_cap = 64, std::size_t out_cap = 256)
      : parts_(parts), unverified_flag_(parts.map_unverified), map_unverified_(parts.map_unverified), start_pending_(parts.start_now), bus_(bus_cap), pose_(pose_cap), out_(out_cap), gyro_seen_(parts.config.gyro_window_s) {
    have_floors_ = parts.have_floors;
    for (int k = 0; k < 4; ++k) floors_[k] = parts.floors[k];
    std::snprintf(id_, sizeof id_, "%s", parts.config.controller_id);
    std::snprintf(label_, sizeof label_, "%s", parts.config.label);
    map_wire::set_text(status_.map_id, map_wire::kMaxMapId, parts.map_id.c_str());
    status_.map_unverified = parts.map_unverified;
    status_.home_map = parts.home_map;
    describe_limits(parts.config);
    describe_off_limits();
    if (!parts.trace_path.empty()) {
      trace_ = std::fopen(parts.trace_path.c_str(), "w");
      if (trace_ != nullptr) {
        std::fputs(kTraceHeader, trace_);
      } else {
        std::fprintf(stderr, "roverslam: cannot write the explore trace %s\n", parts.trace_path.c_str());
      }
      // (the decisions of the runs go beside it: one row each, who chose and why; docs/2026-12-09-explore-director-rover.md)
      decisions_ = open_decisions((parts.trace_path + ".decisions.csv").c_str());
    }
  }
  ~ExploreService() override {
    stop_join();
    if (trace_ != nullptr) std::fclose(trace_);
    if (run_trace_ != nullptr) std::fclose(run_trace_);
    if (decisions_ != nullptr) std::fclose(decisions_);
    if (run_decisions_ != nullptr) std::fclose(run_decisions_);
  }
  ExploreService(const ExploreService&) = delete;
  ExploreService& operator=(const ExploreService&) = delete;

  SpscRing<BusMsg>& bus_in() { return bus_; }            // producer: BusIngest
  SpscRing<ExplorePoseMsg>& pose_in() { return pose_; }  // producer: rs-core
  // The mapper's driven path, which Go home retraces (retrace.hpp). Read on rs-map's thread, the trail's writer's; null: none. Set once, before a run.
  void set_trail(const Trail<kTrailCapacity>* trail) { trail_ = trail; }
  SpscRing<ExploreOut>& out() { return out_; }           // consumer: the bus thread

  void set_clock(ClockFn c) { clock_ = c; }
  void set_actions(MapActions* a) {
    actions_ = a;
    describe_saved_maps();
  }
  // Told when a run begins and ends (run_observer.hpp): the run's recording. Before the thread starts. A run that began with a command
  // asking for "exploring" says in the answer when the observer could not record it.
  void set_run_observer(RunObserver* o) { observer_ = o; }
  // Who says whether the gyro is answering (the IMU thread's, or the twin's gyro's): not owned; before the thread starts. Null: no report is ever seen.
  void set_imu_presence(const ImuPresence* p) { imu_presence_ = p; }
  // Who says whether the time-of-flight sensor's frames arrive (Slam's TofPresence): not owned; before the thread starts. Null: the run's settings stand.
  void set_tof_presence(const TofPresence* p) { tof_presence_ = p; }
  // Who says whether the camera's frames are live (Slam's CameraPresence): not owned; before the thread starts. Null: the camera is not judged.
  void set_camera_presence(const CameraPresence* p) { camera_presence_ = p; }
  // The gyro's verdict now, and its words (the start-up line, the recording's meta, the run's answer). "Seen" is carried at the service: the filter's
  // own gyro frames (gyro_seen_) and the presence, over this service's lifetime, not this run's.
  // (The filter's own gyro_valid is not "seen": its first frame counts as valid, "not an absence", with no gyro at all. Only a report is.)
  GyroVerdict gyro_verdict(std::int64_t now) const { return judge_gyro(parts_.gyro, imu_presence_, now); }
  void gyro_text(const GyroVerdict& v, std::int64_t now, char* buf, std::size_t cap, bool brief = true) const {
    const std::int64_t last = imu_presence_ != nullptr ? imu_presence_->last_ns() : 0;
    gyro_words(v, parts_.gyro, last != 0 ? now - last : 0, buf, cap, brief);
  }
  // Words for the status while no run is on ("" = none): "mapping (driven by hand): ..." (hand_drive.hpp). rs-map's thread, as step().
  void set_note(const char* text) { map_wire::set_text(note_, map_wire::kMaxText, text); }
  // How this start went with the saved map (rover-bot#198; the line of start-status.txt: "continuing map X ...", "NEW map ...: why"), for the
  // console: MapStatus.end_text while the mapper is idle and no run or refusal has been since the start (their words replace it; a hand drive's
  // note shows over it and gives it back). rs-map's thread, or before the thread starts.
  void set_start_note(const char* text) {
    if (status_.state != map_wire::kStateIdle || status_.end_reason != map_wire::kEndNone) return;
    map_wire::set_text(note_shown_ ? saved_end_text_ : status_.end_text, map_wire::kMaxText, text);
  }
  // The map's layers (read by the planner as a soft cost) and where a STUCK or blocked leg is marked (the mapper's stuck layer). Before
  // the thread starts; all of it is rs-map's. Each run's Explorer is given them as it is made.
  void set_layers(const TileGrid* surface, const TileGrid* stuck) {
    surface_ = surface;
    stuck_layer_ = stuck;
  }
  void set_stuck_sink(void (*mark)(void*, double, double, double), void* ctx) {
    stuck_mark_ = mark;
    stuck_ctx_ = ctx;
  }
  // The breakaway floors (breakaway.hpp) a run starts from and the newest learned ones (rs-map's thread): false until there are any.
  // They outlive each run's Explorer, so a second run from the console starts from what the first learned.
  bool floors(float out[4]) const {
    for (int k = 0; k < 4; ++k) out[k] = floors_[k];
    return have_floors_;
  }
  // The filter's frame in the map's (rs-map's thread, the one that steps this): the saved map's origin, and after each correction C o O.
  void set_frame(const FrameOrigin& f, bool changed) {
    frame_ = f;
    if (changed) frame_dirty_ = true;
  }
  // Whether the wall clock is synchronised (the bus thread keeps this up to date); goes into the Headers.
  void set_synced(bool s) { synced_.store(s, std::memory_order_relaxed); }
  // Asks the run to end as a limit does (zero, HOME, RELEASE): the shutdown. Safe from any thread.
  void request_end() { end_requested_.store(true, std::memory_order_release); }
  // Whether a run has ended (read from any thread): what --explore-exit waits for.
  bool ended() const { return ended_flag_.load(std::memory_order_acquire); }
  // Whether no run is on (any thread): true when there never was one, and once the run that was has sent its RELEASE.
  bool quiescent() const { return !running_flag_.load(std::memory_order_acquire); }
  // Whether it holds control now (any thread).
  bool holding() const { return holding_flag_.load(std::memory_order_acquire); }
  // Whether a new map was asked for: roverslam ends (exit code 75) for the service manager to start it again (any thread).
  bool restart_requested() const { return restart_flag_.load(std::memory_order_acquire); }

  // A join of saved maps (JOIN_MAPS) is being computed on the worker thread (rs-map's thread, or the tests).
  bool joining() const { return joining_; }
  // Waits for a join's worker to end (finish_join, once it said it is done).
  void wait_join() {
    if (join_thread_.joinable()) join_thread_.join();
  }
  // Cuts a join under way short and waits for its worker: the matching, the grid's re-drawing and the copying look at the flag (map_join.hpp
  // JoinConfig cancel), so it ends within about a station's matching (a second or two on the Pi), and the half-built map is removed
  // (join_service.hpp builds under a hidden directory). For the app's stop(), before the MapActions the worker uses are destroyed (systemd gives a
  // stop 30 s; a join takes a minute and more on the Pi), and the destructor. Its verdict is not answered: the mapper is ending.
  void stop_join() {
    cancel_join();
    wait_join();
  }
  // The same without the wait (any thread; the app's stop() sets it first, so the join winds down while the rest stops). No join starts after.
  void cancel_join() { join_cancel_.store(true, std::memory_order_relaxed); }
  // A join is computing, or its answer has not been published yet (any thread). The app's stop() keeps the passes going (within its 8 s) until
  // this is false, so that a join cancelled by the stop is answered "cancelled" on the bus before it closes (rover-bot#164).
  bool join_under_way() const { return join_flag_.load(std::memory_order_acquire); }

  // Whether a start from the console is still refused because the continued map's pose was never checked (rs-map's thread, or the tests).
  bool map_unverified() const { return map_unverified_; }
  // The same from any thread (the bus thread's pose flag).
  bool map_unverified_any() const { return unverified_flag_.load(std::memory_order_acquire); }
  // What roverd's State said (rs-map's thread): the keeper saves it with the rest record and judges it against the saved one.
  const RoverdWitness& roverd_witness() const { return witness_; }
  // Ends roverslam for the service manager to start it again (exit code 75), as a new map or a load does; the caller has put its marker
  // for the next start in the maps' directory (rs-map's thread, or any).
  void request_restart() { restart_flag_.store(true, std::memory_order_release); }
  // The pose is now measured, not assumed (the home marker's fix was applied on this map, or the rest check agreed; rs-map's thread): the
  // refusal ends. Logged once.
  void on_pose_measured(const char* how) {
    if (!map_unverified_) return;
    map_unverified_ = false;
    status_.map_unverified = false;
    unverified_flag_.store(false, std::memory_order_release);
    std::fprintf(stderr, "roverslam: the continued map's pose is now verified: %s\n", how);
  }

  // A home fix was applied to this map's frame (rs-map's thread, as this is stepped; the numbers are HomeService's, read under its lock): the
  // count of the fixes on this map, when the last was applied (the boot clock) and how far it moved the pose. MapStatus 32 to 34; the age is
  // made at each status.
  void on_home_fix(std::uint64_t fixes, std::int64_t applied_boot_ns, double shift_m) {
    status_.home_fixes = static_cast<std::uint32_t>(fixes);
    home_fix_ns_ = applied_boot_ns;
    status_.home_fix_shift_m = static_cast<float>(shift_m);
    have_home_fix_ = fixes > 0;
  }

  // The last run's Explorer (null when there was none), once the map thread has ended.
  const Explorer* explorer() const { return ex_.get(); }
  // What the camera stop rule of the run that is on is acting on (camera_stop.hpp), for the camera view; null with no run.
  const CameraStopNote* camera_note() const { return running_ && ex_ ? &ex_->camera_note() : nullptr; }
  std::uint64_t out_dropped() const { return out_.dropped(); }
  // The status as it stands (the map thread, or after it has ended): for the tests.
  const map_wire::StatusOut& status() const { return status_; }

  // What the camera says straight ahead for a new frame (the mapper's camera_range(); rs-map, when its seq changed): to the run that is on,
  // which looks at it only with ExploreConfig::camera_range.
  void on_camera_range(std::int64_t now, const CameraRangeIn& in) {
    if (running_) ex_->on_camera_range(now, in);
  }
  // What the home marker's finds agree on (home_fix.hpp, rs-map's thread, as this is stepped): to the run that is on; only a go-home run looks at it.
  void on_home_sighting(const HomeSighting& s) {
    if (running_) ex_->on_home_sighting(last_now_, s);
  }
  void on_home_glimpse(const HomeSighting& s) {
    if (running_) ex_->on_home_glimpse(last_now_, s);
  }
  // ... and the time-of-flight sensor's (the mapper's tof_range(); only looked at with ExploreConfig::tof_range).
  void on_tof_range(std::int64_t now, const TofRangeIn& in) {
    if (running_) ex_->on_tof_range(now, in);
  }

  // One pass: the inputs go to the Explorer of the run that is on, the requests are answered, and it is ticked on `grid`. True
  // when it did something.
  bool step(std::int64_t now, const TileGrid& grid) {
    bool any = false;
    last_now_ = now;
    last_grid_ = &grid;  // (a start with no box reads the map's extent from it; the grid outlives the service's use of it)
    while (BusMsg* m = bus_.front()) {
      any = true;
      switch (m->kind) {
        case kEvState: {
          BusState s;
          explore_wire::StateStatusIn st;
          if (decode_state(m->data, m->len, &s) && explore_wire::decode_state_status(m->data, m->len, &st)) {
            have_state_ = true;
            state_ = s;
            state_status_ = st;
            state_rx_ = m->t_ns;
            witness_.on_state(m->t_ns, s.have_header, s.synced, s.seq, s.source_time_ns, s.last_intent_seq, s.adapter_instance, s.motion_commands);
            if (running_) ex_->on_state(m->t_ns, s, st);
          }
          break;
        }
        case kEvControl: {
          explore_wire::ControlStateIn cs;
          if (explore_wire::decode_control_state(m->data, m->len, &cs)) {
            have_cs_ = true;
            cs_ = cs;
            cs_rx_ = m->t_ns;
            if (running_) ex_->on_control_state(m->t_ns, cs);
          }
          break;
        }
        case kEvBusEvent: {
          explore_wire::EventIn e;
          if (explore_wire::decode_event(m->data, m->len, &e) && running_) ex_->on_event(m->t_ns, e);
          break;
        }
        case kEvMapCommand: {
          map_wire::CommandIn c;
          if (map_wire::decode_map_command(m->data, m->len, &c)) handle_command(now, c);
          break;
        }
        case kEvMapChoice: {  // the explore director's choice (rover-bot#148): the Explorer judges whether it counts
          ChoiceIn ci;
          char map_id[map_wire::kMaxMapId + 1];
          if (explore_wire::decode_choice(m->data, m->len, &ci, map_id, sizeof map_id)) {
            ci.map_ok = map_id[0] == '\0' || parts_.map_id == map_id;
            if (running_) ex_->on_choice(m->t_ns, ci);
          }
          break;
        }
        default: break;
      }
      bus_.pop();
    }
    if (frame_dirty_) {  // the map's frame changed (a correction): later poses are in the new one
      frame_dirty_ = false;
      if (running_) ex_->on_frame_change(now);
    }
    while (ExplorePoseMsg* p = pose_.front()) {
      any = true;
      ExplorePose ep = p->pose;  // the filter's own frame; the explorer plans on the map's
      if (frame_.on) frame_.apply(&ep.x, &ep.y, &ep.heading, nullptr);
      // The hub's gaps only come while the wheels are driven (by anyone: a person's drive before the start counts), so the gyro's share
      // is judged over the driving seen, not over the time: gyro_watch.hpp.
      if (have_pose_) {
        const bool driven = have_state_ && state_.have_wheels && (state_.left_applied != 0.0f || state_.right_applied != 0.0f);
        gyro_seen_.update(static_cast<double>(p->rx_ns - pose_rx_) / 1e9, driven, ep.gyro_valid);
      }
      have_pose_ = true;
      pose_in_map_ = ep;
      pose_rx_ = p->rx_ns;
      if (running_) ex_->on_pose(p->rx_ns, ep);
      pose_.pop();
    }
    if (start_pending_) {  // --explore: the run begins with the service (it waits for what it needs itself: ExploreConfig::ready_wait_s)
      start_pending_ = false;
      const GyroVerdict gv0 = gyro_verdict(now);
      if (gv0.refuse) {  // (slam_require_imu: the same refusal a MapCommand would get)
        char gb[160];
        gyro_text(gv0, now, gb, sizeof gb, true);
        std::fprintf(stderr, "roverslam: explore: %s\n", gb);
        refuse_start(map_wire::CommandIn(), map_wire::kRefRobotUnfit, gb);
      } else {
        begin_run(now, parts_.config, nullptr);
      }
    }
    if (running_) {
      if (end_requested_.load(std::memory_order_acquire) && !shutdown_) {
        shutdown_ = true;
        ex_->request_end(now, "roverslam is shutting down");
      }
      ex_->tick(now, grid);
      ex_->floors(floors_);  // kept for the next run and the saved revisions (also after this run ends)
      n_faces_ = ex_->faces(faces_, kMaxCarriedFaces);  // (and the no-floor faces, for the next run of this map)
      have_floors_ = true;
      holding_flag_.store(ex_->holding(), std::memory_order_release);
      if (ex_->holding()) granted_ = true;
      if (ex_->ended()) end_run(now);
      write_trace(now);
    }
    bool join_answered = false;
    if (joining_ && join_done_.load(std::memory_order_acquire)) {
      finish_join();
      any = true;
      join_answered = true;
    }
    publish_status(now);
    if (join_answered) join_flag_.store(false, std::memory_order_release);  // (the answer is on the out ring now: the app's stop may end the passes)
    return any;
  }

 private:
  // ---- the requests ----
  static bool in_ring(const std::uint64_t* ids, std::size_t n, std::uint64_t id) {
    for (std::size_t i = 0; i < n; ++i) {
      if (ids[i] == id) return true;
    }
    return false;
  }

  void answer(const map_wire::CommandIn& c, bool accepted, std::uint32_t refusal, const char* text) {
    status_.reply_to = c.request_id;
    status_.reply_kind = c.kind;
    status_.reply_accepted = accepted;
    status_.reply_refusal = refusal;
    map_wire::set_text(status_.reply_text, map_wire::kMaxReplyText, text);
  }

  void handle_command(std::int64_t now, const map_wire::CommandIn& c) {
    if (c.request_id != 0) {  // a request is acted on once (the console may send it again)
      if (in_ring(seen_, kSeen, c.request_id)) return;
      seen_[seen_next_++ % kSeen] = c.request_id;
    }
    switch (c.kind) {
      case map_wire::kCmdExplore: return explore_request(now, c, false);
      case map_wire::kCmdGoHome: return explore_request(now, c, true);
      case map_wire::kCmdStopExploring:
        if (!running_) return answer(c, false, map_wire::kRefNone, "not exploring");
        if (!stopping_) {
          stopping_ = true;
          ex_->request_end(now, "stopped by request");
        }
        return answer(c, true, map_wire::kRefNone, "stopping");
      case map_wire::kCmdNewMap: {
        if (running_) return answer(c, false, map_wire::kRefBusy, "stop exploring first");
        if (joining_) return answer(c, false, map_wire::kRefBusy, "a join of saved maps is being computed: wait for its answer");
        if (actions_ == nullptr || !parts_.have_store) return answer(c, false, map_wire::kRefNoMapStore, "the robot keeps no saved maps");
        std::string why;
        if (!actions_->new_map(&why)) return answer(c, false, map_wire::kRefNone, why.c_str());
        restart_flag_.store(true, std::memory_order_release);
        return answer(c, true, map_wire::kRefNone, "saving this map and starting a new one: roverslam restarts");
      }
      case map_wire::kCmdSaveMap: return save_request(c);
      case map_wire::kCmdSetOffLimits: return off_limits_request(now, c);
      case map_wire::kCmdLoadMap: return load_request(c);
      case map_wire::kCmdConfirmPose: return confirm_pose_request(now, c);
      case map_wire::kCmdJoinMaps: return join_request(c);
      case map_wire::kCmdJoinAndContinue: return join_and_continue_request(now, c);
      default: return answer(c, false, map_wire::kRefNotSupported, "unknown command");
    }
  }

  // JOIN_MAPS (rover-bot#164): two saved maps joined into a new saved one by map_join.hpp, as `make slam-join` does, or a dry run. It runs where
  // the maps are, here, on a worker thread (seconds on the lab server, about five times that on the Pi 4: the mapper's loop must not wait), and the
  // answer (reply_to) comes when it is done; MapStatus.join says it is running meanwhile. Refused at once while a run is on (exploring or going
  // home), while another join runs, for a name no saved map has; refused when done on evidence that is thin or disagrees (JOIN_REFUSED, the
  // numbers in reply_text). An operator's alignment (MapCommand 13 to 16) is refused at once when it is not finite or out of range (BAD_ALIGNMENT),
  // else handed to the join, which checks it. Nothing of the map being built changes: A and B are read, the new map is written beside them.
  void join_request(const map_wire::CommandIn& c) {
    if (running_) return answer(c, false, map_wire::kRefBusy, "stop the run first: a join is refused while the rover explores or goes home");
    if (joining_) return answer(c, false, map_wire::kRefBusy, "another join is being computed");
    if (restart_flag_.load(std::memory_order_acquire)) return answer(c, false, map_wire::kRefBusy, "roverslam is restarting");
    if (end_requested_.load(std::memory_order_acquire)) return answer(c, false, map_wire::kRefBusy, "roverslam is shutting down");
    JoinAsk ask;
    if (!join_fields_ok(c, false, &ask)) return;
    if (std::strcmp(c.join_a, c.join_b) == 0) return answer(c, false, map_wire::kRefBadName, "A and B are the same map");
    if (actions_ == nullptr || !parts_.have_store) return answer(c, false, map_wire::kRefNoMapStore, "the robot keeps no saved maps");
    ask.a = c.join_a;
    ask.b = c.join_b;
    ask.name = c.name;
    ask.dry_run = c.dry_run;
    ask.load = c.load_joined && !c.dry_run;
    ask.who = c.requester[0] != '\0' ? c.requester : "(unnamed requester)";
    ask.cancel = &join_cancel_;
    if (join_cancel_.load(std::memory_order_relaxed)) return answer(c, false, map_wire::kRefBusy, "roverslam is shutting down");
    std::string why;
    std::uint32_t refusal = map_wire::kRefNone;
    if (!actions_->join_check(ask, &why, &refusal)) return answer(c, false, refusal, why.c_str());
    start_join(c, ask);
  }

  // The names of a join's command (A, B and the joined map's name; `b_optional`: B may be left out, JOIN_AND_CONTINUE) and its alignment, checked as
  // JOIN_MAPS checks them; false when it answered the refusal. The alignment goes into *ask.
  bool join_fields_ok(const map_wire::CommandIn& c, bool b_optional, JoinAsk* ask) {
    char b[map_wire::kMaxText + 1];
    const struct {
      const char* what;
      const char* name;
      bool cut;
      bool optional;
    } names[] = {{"A", c.join_a, c.join_a_cut, false}, {"B", c.join_b, c.join_b_cut, b_optional}, {"the name", c.name, c.name_cut, true}};
    for (const auto& n : names) {
      if (n.optional && n.name[0] == '\0' && !n.cut) continue;  // (left out: the default)
      if (const char* bad = name_problem(n.name, n.cut)) {
        std::snprintf(b, sizeof b, "%s: %s", n.what, bad);
        answer(c, false, map_wire::kRefBadName, b);
        return false;
      }
    }
    if (c.has_align) {
      if (const char* bad = align_problem(c.align_x_m, c.align_y_m, c.align_heading_rad)) {
        answer(c, false, map_wire::kRefBadAlignment, bad);
        return false;
      }
      ask->align = true;  // (without the flag the numbers are nothing: an older sender, or none meant)
      ask->align_x = static_cast<double>(c.align_x_m);
      ask->align_y = static_cast<double>(c.align_y_m);
      ask->align_h = std::remainder(static_cast<double>(c.align_heading_rad), 2.0 * 3.14159265358979323846);
    }
    return true;
  }

  // JOIN_AND_CONTINUE (rover-bot#164, docs/2026-12-21-continue-from-join.md): "continue map A from here". The rover stands in the map being built
  // (B), its pose verified; B is saved now (under join_b, else the name it has, else its id), joined to the saved map A on the worker as JOIN_MAPS
  // joins, and when the join holds the mapper goes on with the joined map (roverslam restarts) with the rover's pose at B's save carried through the
  // join: the join's evidence is the check, so the pose is verified at the next start (the load marker carries it, slam_app.hpp). Refused at once as
  // JOIN_MAPS is, and while the pose is LOST or unverified (nothing to carry), while the rover moves or has no fresh pose, and for A being B. A dry run
  // saves B and computes the join, and says where the rover would be. If the rover moved while the join was computed, the joined map is saved but not
  // gone on with (finish_join).
  void join_and_continue_request(std::int64_t now, const map_wire::CommandIn& c) {
    if (running_) return answer(c, false, map_wire::kRefBusy, "stop the run first: continuing from a join is refused while the rover explores or goes home");
    if (joining_) return answer(c, false, map_wire::kRefBusy, "another join is being computed");
    if (restart_flag_.load(std::memory_order_acquire)) return answer(c, false, map_wire::kRefBusy, "roverslam is restarting");
    if (end_requested_.load(std::memory_order_acquire) || join_cancel_.load(std::memory_order_relaxed)) return answer(c, false, map_wire::kRefBusy, "roverslam is shutting down");
    JoinAsk ask;
    if (!join_fields_ok(c, true, &ask)) return;
    if (actions_ == nullptr || !parts_.have_store) return answer(c, false, map_wire::kRefNoMapStore, "the robot keeps no saved maps");
    const bool lost = have_pose_ && pose_in_map_.valid && (pose_in_map_.flags & kFlagLost) != 0;
    if (lost) return answer(c, false, map_wire::kRefPoseLost, "the pose is LOST: there is no pose to carry into the joined map");
    if (have_pose_ && pose_in_map_.valid && (pose_in_map_.flags & kFlagUncertain) != 0)
      return answer(c, false, map_wire::kRefPoseLost, "the pose is UNCERTAIN: confirm it first, or the joined map would take a drifted pose as checked");
    if (map_unverified_)
      return answer(c, false, map_wire::kRefMapUnverified, "this map's pose is not verified: confirm it first, or the joined map would take a guess as checked");
    if (!have_pose_ || !pose_in_map_.valid || static_cast<double>(now - pose_rx_) / 1e9 > parts_.config.pose_stale_s)
      return answer(c, false, map_wire::kRefNone, "no fresh pose: wait for the rover's pose to come, with the rover still");
    if (std::fabs(pose_in_map_.v) > 0.02 || std::fabs(pose_in_map_.w) > 0.05) return answer(c, false, map_wire::kRefBusy, "the rover is moving: let it stand still, then ask again");
    std::string bname = c.join_b;
    if (bname.empty()) bname = actions_->map_name();
    if (bname.empty()) bname = parts_.map_id;
    if (const char* bad = name_problem(bname.c_str(), false)) {
      char b[map_wire::kMaxText + 1];
      std::snprintf(b, sizeof b, "B: %s", bad);
      return answer(c, false, map_wire::kRefBadName, b);
    }
    if (bname == c.join_a) return answer(c, false, map_wire::kRefBadName, "A is the map being built: A must be another saved map");
    ask.a = c.join_a;
    ask.b = bname;
    ask.name = c.name;
    ask.dry_run = c.dry_run;
    ask.load = !c.dry_run;
    ask.carry = true;
    ask.live_id = parts_.map_id;
    ask.who = c.requester[0] != '\0' ? c.requester : "(unnamed requester)";
    ask.cancel = &join_cancel_;
    std::string why;
    std::uint32_t refusal = map_wire::kRefNone;
    const std::string result = ask.name.empty() ? join_default_name(ask.a, ask.b) : ask.name;
    if (result == bname) return answer(c, false, map_wire::kRefBadName, "the joined map's name is the name this map is saved under: ask for another");
    {  // before B is saved: A saved and not the map being built, the joined map's name free (a refusal here saves nothing)
      JoinAsk pre = ask;
      pre.b = ask.a;  // (B is not saved under its name yet: the join looks at it after the save)
      pre.name = result;
      if (!actions_->join_check(pre, &why, &refusal)) return answer(c, false, refusal, why.c_str());
    }
    if (!actions_->save(bname.c_str(), &why)) return answer(c, false, map_wire::kRefNone, ("B was not saved: " + why).c_str());
    describe_saved_maps();
    ask.b_seq = actions_->saved_seq();  // (the join refuses if B is saved again before it reads it: the pose at this save is the one carried)
    carry_x_ = pose_in_map_.x;
    carry_y_ = pose_in_map_.y;
    carry_h_ = pose_in_map_.heading;
    std::fprintf(stderr, "roverslam: %s asks to continue '%s' from here: this map saved as '%s' (revision %llu) at x %.2f y %.2f heading %.0f deg\n", ask.who.c_str(), c.join_a,
                 bname.c_str(), static_cast<unsigned long long>(actions_->saved_revision()), carry_x_, carry_y_, carry_h_ * 180.0 / 3.14159265358979323846);
    refusal = map_wire::kRefNone;
    if (!actions_->join_check(ask, &why, &refusal)) return answer(c, false, refusal, why.c_str());
    start_join(c, ask);
  }

  // The join's report while it runs, its command kept for finish_join, and the worker started (after the checks: JOIN_MAPS, JOIN_AND_CONTINUE).
  void start_join(const map_wire::CommandIn& c, const JoinAsk& ask) {
    char b[map_wire::kMaxText + 1];
    map_wire::StatusOut::JoinOut& j = status_.join;
    j = map_wire::StatusOut::JoinOut();
    j.request_id = c.request_id != 0 ? c.request_id : 1;  // (a request without an id still gets a report)
    j.running = true;
    j.dry_run = ask.dry_run;
    j.continue_here = ask.carry;
    j.has_align = ask.align;
    j.align_x_m = static_cast<float>(ask.align_x);
    j.align_y_m = static_cast<float>(ask.align_y);
    j.align_heading_rad = static_cast<float>(ask.align_h);
    map_wire::set_text(j.map_a, map_wire::kMaxName, ask.a.c_str());
    map_wire::set_text(j.map_b, map_wire::kMaxName, ask.b.c_str());
    map_wire::set_text(j.result_name, map_wire::kMaxName, ask.name.empty() ? join_default_name(ask.a, ask.b).c_str() : ask.name.c_str());
    ++lists_rev_;
    join_cmd_ = c;
    join_ask_b_ = ask.b;
    join_done_.store(false, std::memory_order_relaxed);
    std::fprintf(stderr, "roverslam: %s asks to join '%s' and '%s'%s%s: computing\n", ask.who.c_str(), ask.a.c_str(), ask.b.c_str(), ask.dry_run ? " (dry run)" : "",
                 ask.carry ? (ask.load ? " and continue the result from here" : " to continue from here") : ask.load ? " and load the result" : "");
    if (ask.align)
      std::fprintf(stderr, "roverslam: ... with the operator's alignment: B at (%.3f, %.3f) m, %.1f deg in A\n", ask.align_x, ask.align_y,
                   ask.align_h * 180.0 / 3.14159265358979323846);
    try {
      join_thread_ = std::thread([this, ask]() {
#ifdef __linux__
        (void)setpriority(PRIO_PROCESS, static_cast<id_t>(syscall(SYS_gettid)), 10);  // (behind the mapper's own threads)
#endif
        // Whatever the join throws (a bad allocation on a large map, a library's error) is its refusal, never std::terminate: the mapper goes on.
        JoinVerdict v;
        try {
          v = actions_->join(ask);
        } catch (const std::exception& e) {
          v = JoinVerdict();
          v.result_name = ask.name.empty() ? join_default_name(ask.a, ask.b) : ask.name;
          v.text = utf8_cut(std::string("the join failed: ") + e.what(), map_wire::kMaxReplyText);
        } catch (...) {
          v = JoinVerdict();
          v.result_name = ask.name.empty() ? join_default_name(ask.a, ask.b) : ask.name;
          v.text = "the join failed (an unknown error)";
        }
        join_verdict_ = std::move(v);
        join_done_.store(true, std::memory_order_release);
      });
    } catch (const std::exception& e) {
      j = map_wire::StatusOut::JoinOut();
      std::snprintf(b, sizeof b, "the join could not start: %s", utf8_cut(e.what(), 80).c_str());
      return answer(c, false, map_wire::kRefNone, b);
    }
    joining_ = true;
    join_flag_.store(true, std::memory_order_release);
  }

  // The verdict of a join (rs-map's thread, once join_done_ is set): the report, the answer, the saved maps' list, and the load when asked.
  void finish_join() {
    wait_join();
    joining_ = false;
    const JoinVerdict& v = join_verdict_;
    const map_wire::CommandIn& c = join_cmd_;
    map_wire::StatusOut::JoinOut& j = status_.join;
    j.running = false;
    j.joined = v.joined;
    map_wire::set_text(j.result_name, map_wire::kMaxName, v.result_name.c_str());
    j.has_transform = v.has_transform;
    j.t_x_m = static_cast<float>(v.t_x);
    j.t_y_m = static_cast<float>(v.t_y);
    j.t_heading_rad = static_cast<float>(v.t_heading);
    j.t_sd_m = static_cast<float>(v.t_sd_m);
    j.t_sd_heading_rad = static_cast<float>(v.t_sd_heading);
    j.matches_used = static_cast<std::uint32_t>(std::max(0, v.matches_used));
    j.matches_left_out = static_cast<std::uint32_t>(std::max(0, v.matches_left_out));
    j.home_used = v.home_used;
    j.frame_is_b = v.frame_is_b;
    j.stations_a = static_cast<std::uint32_t>(v.stations_a);
    j.stations_b = static_cast<std::uint32_t>(v.stations_b);
    j.seconds = static_cast<float>(v.seconds);
    j.has_solved_origin = v.has_solved_origin;
    j.b_origin_x_m = static_cast<float>(v.b_origin_x);
    j.b_origin_y_m = static_cast<float>(v.b_origin_y);
    j.b_origin_heading_rad = static_cast<float>(v.b_origin_h);
    // (the alignment itself is in the report since the request: a join that failed on the way says what it was asked with too)
    j.align_decided = v.align_decided;
    j.has_align_off = v.has_align_off;
    j.align_off_m = static_cast<float>(v.align_off_m);
    j.align_off_heading_rad = static_cast<float>(v.align_off_h);
    j.has_carried_pose = v.has_carried;
    j.carried_x_m = static_cast<float>(v.carried_x);
    j.carried_y_m = static_cast<float>(v.carried_y);
    j.carried_heading_rad = static_cast<float>(v.carried_h);
    j.carried_sd_m = static_cast<float>(v.carried_sd_m);
    j.carried_sd_heading_rad = static_cast<float>(v.carried_sd_h);
    ++lists_rev_;
    std::string text = v.text;
    if (c.kind == map_wire::kCmdJoinAndContinue) return finish_continue(v, std::move(text));
    if (v.joined && !c.dry_run) {
      describe_saved_maps();  // (the joined map's name is one a load can use now)
      if (c.load_joined) {
        std::string why;
        bool no_such = false;
        if (running_ || restart_flag_.load(std::memory_order_acquire) || end_requested_.load(std::memory_order_acquire)) {
          text += "; not loaded: the mapper is busy";
        } else if (actions_->load_map(v.result_name.c_str(), "", &why, &no_such)) {
          restart_flag_.store(true, std::memory_order_release);
          text += "; loading it: roverslam restarts";
        } else {
          text += "; not loaded: " + why;
        }
      }
    }
    std::fprintf(stderr, "roverslam: join of '%s' and '%s': %s%s\n", c.join_a, c.join_b, v.joined ? "" : "REFUSED: ", text.c_str());
    answer(c, v.joined, v.joined ? map_wire::kRefNone : v.refusal, text.c_str());
  }

  // The verdict of a JOIN_AND_CONTINUE: the mapper goes on with the joined map, the rover's pose carried (the load marker says it, and the next start
  // takes it as verified by the join), unless the join was refused, was a dry run, gave no pose to carry, or the rover moved or lost its pose while it
  // was computed (the pose at B's save is the one carried; State's motion is not looked at: the filter's pose is, as CONFIRM_POSE looks at it). The
  // answer is accepted only when it goes on (or, with a dry run, would): the joined map stays saved either way. A join that held and is not gone on
  // with is NOT_CONTINUED whatever the reason (the text says which), so the code alone tells it from a refusal that left no joined map.
  void finish_continue(const JoinVerdict& v, std::string text) {
    const map_wire::CommandIn& c = join_cmd_;
    map_wire::StatusOut::JoinOut& j = status_.join;
    bool ok = v.joined;
    const std::uint32_t refusal = v.joined ? map_wire::kRefNotContinued : v.refusal;  // (when it is not ok)
    if (v.joined && !c.dry_run) describe_saved_maps();
    if (v.joined && !v.has_carried) {
      ok = false;
      text += "; not continued: the join gave no pose for the rover (B was saved without one)";
    } else if (v.joined && !v.carried_own) {
      ok = false;
      text += "; not continued: B's save left no rest record, so what the carried pose is worth is not known";
    } else if (v.joined && (v.carried_sd_m > kCarryMaxSdM || v.carried_sd_h > kCarryMaxSdRad)) {
      ok = false;
      char b[map_wire::kMaxText + 1];
      std::snprintf(b, sizeof b, "; not continued: the carried pose's sd (%.2f m, %.0f deg) is too large to take as verified", v.carried_sd_m,
                    v.carried_sd_h * 180.0 / 3.14159265358979323846);
      text += b;
    } else if (v.joined && !c.dry_run) {
      const bool lost = have_pose_ && pose_in_map_.valid && (pose_in_map_.flags & kFlagLost) != 0;
      const double moved = std::hypot(pose_in_map_.x - carry_x_, pose_in_map_.y - carry_y_);
      const double turned = std::fabs(std::remainder(pose_in_map_.heading - carry_h_, 2.0 * 3.14159265358979323846));
      char b[map_wire::kMaxText + 1];
      std::string why;
      bool no_such = false;
      if (lost || !have_pose_ || !pose_in_map_.valid) {
        ok = false;
        text += "; not continued: the pose was lost while the join was computed";
      } else if (static_cast<double>(last_now_ - pose_rx_) / 1e9 > parts_.config.pose_stale_s) {
        ok = false;
        text += "; not continued: no fresh pose at the join's end, so whether the rover stayed is not known";
      } else if (moved > kCarryMoveM || turned > kCarryTurnRad || std::fabs(pose_in_map_.v) > 0.02 || std::fabs(pose_in_map_.w) > 0.05) {
        ok = false;
        std::snprintf(b, sizeof b, "; not continued: the rover moved %.2f m and %.0f deg while the join was computed", moved, turned * 180.0 / 3.14159265358979323846);
        text += b;
      } else if (running_ || restart_flag_.load(std::memory_order_acquire) || end_requested_.load(std::memory_order_acquire)) {
        ok = false;
        text += "; not continued: the mapper is busy";
      } else {
        CarriedPose p;
        p.x = v.carried_x;
        p.y = v.carried_y;
        p.h = v.carried_h;
        p.sd_m = v.carried_sd_m;
        p.sd_h = v.carried_sd_h;
        p.id = v.result_id;
        p.by = utf8_cut(std::string(c.requester[0] != '\0' ? c.requester : "(unnamed requester)") + ", the join of '" + utf8_cut(c.join_a, 40) + "' and '" +
                            utf8_cut(join_ask_b_, 40) + "'",
                        160);
        if (actions_->load_map_carried(v.result_name.c_str(), p, &why, &no_such)) {
          restart_flag_.store(true, std::memory_order_release);
          j.continued = true;
          text += "; continuing it from here: roverslam restarts";
        } else {
          ok = false;
          text += "; not continued: " + why;
        }
      }
    }
    std::fprintf(stderr, "roverslam: continue '%s' from here (this map as '%s'): %s%s\n", c.join_a, join_ask_b_.c_str(), ok ? "" : "NOT CONTINUED: ", text.c_str());
    answer(c, ok, ok ? map_wire::kRefNone : refusal, text.c_str());
  }

  // The rectangles of a SET_OFF_LIMITS as a list, all or nothing: false with `why` ("rectangle 3: ...", counted from 1) at the first
  // one the list cannot hold. The rules are OffLimits::add's (finite, |v| <= 1000 m, each side at least 0.02 m once rounded to
  // 0.0001 m), and min <= max as the schema says.
  static bool off_limits_from(const map_wire::CommandIn& c, OffLimits* out, char* why, std::size_t cap) {
    OffLimits list;
    for (std::size_t i = 0; i < c.n_rects; ++i) {
      const map_wire::RectIn& q = c.rects[i];
      const float v[4] = {q.min_x, q.min_y, q.max_x, q.max_y};
      const char* bad = nullptr;
      for (const float x : v) {
        if (!std::isfinite(x)) bad = "a coordinate is not a finite number";
        else if (std::fabs(x) > OffLimits::kMaxCoord_m && bad == nullptr) bad = "a coordinate is farther than 1000 m";
      }
      if (bad == nullptr && (q.min_x > q.max_x || q.min_y > q.max_y)) bad = "a minimum is above its maximum";
      if (bad == nullptr && list.add(q.min_x, q.min_y, q.max_x, q.max_y) == 0) bad = "a side is shorter than 0.02 m";
      if (bad != nullptr) {
        std::snprintf(why, cap, "rectangle %zu: %s", i + 1, bad);
        return false;
      }
    }
    *out = list;
    return true;
  }

  // SET_OFF_LIMITS: the whole list is replaced, or nothing changes. It is the next run's, and the run that is on takes it at once
  // (Explorer::set_off_limits, on this thread: the one that ticks it); the map's layer and the saved revisions follow (MapActions).
  void off_limits_request(std::int64_t now, const map_wire::CommandIn& c) {
    char b[map_wire::kMaxText + 1];
    if (c.rects_over) return answer(c, false, map_wire::kRefBadOffLimits, "more than 64 rectangles");
    OffLimits list;
    if (!off_limits_from(c, &list, b, sizeof b)) return answer(c, false, map_wire::kRefBadOffLimits, b);
    parts_.config.off_limits = list;
    if (running_) ex_->set_off_limits(now, list);
    if (actions_ != nullptr) actions_->set_off_limits(list);
    describe_off_limits();
    if (list.size() == 0) std::snprintf(b, sizeof b, "no off-limits rectangles");
    else std::snprintf(b, sizeof b, "%zu off-limits rectangle%s in force%s", list.size(), list.size() == 1 ? "" : "s", running_ ? ", for this run too" : "");
    answer(c, true, map_wire::kRefNone, b);
  }

  void describe_off_limits() {
    const OffLimits& l = parts_.config.off_limits;
    status_.n_off = std::min(l.size(), map_wire::kMaxRects);
    for (std::size_t i = 0; i < status_.n_off; ++i) {
      const OffRect& r = l.at(i);
      status_.off_limits[i] = {static_cast<float>(r.x0), static_cast<float>(r.y0), static_cast<float>(r.x1), static_cast<float>(r.y1)};
    }
    ++lists_rev_;
  }

  static const char* name_problem(const map_wire::CommandIn& c) { return name_problem(c.name, c.name_cut); }
  static const char* name_problem(const char* name, bool cut) {
    if (cut) return "the name is too long";
    std::size_t chars = 0, nonblank = 0;
    for (const char* p = name; *p != '\0'; ++p) {
      const unsigned char b = static_cast<unsigned char>(*p);
      if (b < 32 || b == 127) return "the name has a control character";
      if ((b & 0xc0) != 0x80) ++chars;
      if (b != ' ') ++nonblank;
    }
    if (nonblank == 0) return "the name is empty";
    if (chars > map_wire::kMaxNameChars) return "the name is longer than 64 characters";
    return nullptr;
  }

  void save_request(const map_wire::CommandIn& c) {
    if (const char* bad = name_problem(c)) return answer(c, false, map_wire::kRefBadName, bad);
    if (actions_ == nullptr || !parts_.have_store) return answer(c, false, map_wire::kRefNoMapStore, "the robot keeps no saved maps");
    std::string why;
    if (!actions_->save(c.name, &why)) return answer(c, false, map_wire::kRefNone, why.c_str());
    describe_saved_maps();  // (the name is one a load can use now)
    char b[map_wire::kMaxText + 1];
    std::snprintf(b, sizeof b, "saved revision %llu as '%s'", static_cast<unsigned long long>(actions_->saved_revision()), utf8_cut(c.name, 60).c_str());
    answer(c, true, map_wire::kRefNone, b);
  }

  // LOAD_MAP: as NEW_MAP, this map is saved as roverslam ends (exit code 75) and the service manager starts it again; the next start
  // continues the saved map called `name` (MapActions::load_map's marker), as --continue-map --map-id would: its poses say MAP_UNVERIFIED.
  void load_request(const map_wire::CommandIn& c) {
    if (running_) return answer(c, false, map_wire::kRefBusy, "stop exploring first");
    if (joining_) return answer(c, false, map_wire::kRefBusy, "a join of saved maps is being computed: wait for its answer");
    if (restart_flag_.load(std::memory_order_acquire)) return answer(c, false, map_wire::kRefBusy, "roverslam is restarting");
    if (const char* bad = name_problem(c)) return answer(c, false, map_wire::kRefBadName, bad);
    if (actions_ == nullptr || !parts_.have_store) return answer(c, false, map_wire::kRefNoMapStore, "the robot keeps no saved maps");
    std::string why;
    bool no_such = false;
    const char* who = c.requester[0] != '\0' ? c.requester : "(unnamed requester)";
    if (!actions_->load_map(c.name, c.at_home ? who : "", &why, &no_such)) return answer(c, false, no_such ? map_wire::kRefNoSuchMap : map_wire::kRefNone, why.c_str());
    restart_flag_.store(true, std::memory_order_release);
    if (c.at_home) std::fprintf(stderr, "roverslam: %s says the rover is on the home marker: '%s' is loaded with the rover at its origin\n", who, c.name);
    char b[map_wire::kMaxText + 1];
    std::snprintf(b, sizeof b, "saving this map and loading '%s'%s: roverslam restarts", utf8_cut(c.name, 50).c_str(), c.at_home ? " at home" : "");
    answer(c, true, map_wire::kRefNone, b);
  }

  // CONFIRM_POSE: the operator says the rover is where the map says (a continued map's pose was not checked). The pose the filter has now is
  // the one vouched for: a person may have driven the rover by hand since the map was continued (the filter tracks the pose through that), and
  // the operator's word covers it. Refused while a run is on. Logged with who sent it.
  //
  // A LOST pose (rover-bot#46) is found again the same way, with the rover standing still: the filter's covariance is SET (a person's word is
  // worth an sd of 0.6 m and 17 deg: UNCERTAIN, not LOST, so a run revisits before it trusts the map) and a run may start. With at_home the
  // rover stands on the home marker (only a map whose origin is the marker): the pose IS the map's origin (heading +x) to 5 cm and 5 deg.
  void confirm_pose_request(std::int64_t now, const map_wire::CommandIn& c) {
    if (running_) return answer(c, false, map_wire::kRefBusy, "stop exploring first");
    const char* who = c.requester[0] != '\0' ? c.requester : "(unnamed requester)";
    const bool lost = have_pose_ && pose_in_map_.valid && (pose_in_map_.flags & kFlagLost) != 0;
    if (!c.at_home && !map_unverified_ && !lost) return answer(c, true, map_wire::kRefNone, "the pose is already verified: nothing changed");
    if (c.at_home || lost) {  // the filter and the frame are changed: the rover must stand, and the pose be fresh
      if (actions_ == nullptr) return answer(c, false, map_wire::kRefNotSupported, "this run cannot declare a pose");
      if (!have_pose_ || !pose_in_map_.valid || static_cast<double>(now - pose_rx_) / 1e9 > parts_.config.pose_stale_s)
        return answer(c, false, map_wire::kRefNone, "no fresh pose: wait for the rover's pose to come, with the rover still");
      if (std::fabs(pose_in_map_.v) > 0.02 || std::fabs(pose_in_map_.w) > 0.05) return answer(c, false, map_wire::kRefBusy, "the rover is moving: let it stand still, then confirm");
      std::string why;
      if (!actions_->declare_pose(c.at_home, who, &why)) return answer(c, false, map_wire::kRefNone, why.c_str());
    }
    const bool was_unverified = map_unverified_;
    map_unverified_ = false;
    status_.map_unverified = false;
    unverified_flag_.store(false, std::memory_order_release);
    std::fprintf(stderr, "roverslam: %s says the rover is %s (request %llu)%s%s\n", who,
                 c.at_home ? "on the home marker: the pose is the map's origin" : "where the map says",
                 static_cast<unsigned long long>(c.request_id), lost ? "; the LOST pose is cleared" : "", was_unverified ? "; the continued map's pose is now verified" : "");
    answer(c, true, map_wire::kRefNone,
           c.at_home ? "pose set to the home marker by the operator: exploring may start" : lost ? "pose confirmed by the operator, the lost pose is cleared: exploring may start" : "pose confirmed by the operator: exploring may start");
  }

  // MapStatus.saved_maps from the maps' directory: at the start and after each save (allocates and reads files: never in the tick).
  void describe_saved_maps() {
    status_.n_saved = 0;
    if (actions_ != nullptr && parts_.have_store) {
      for (const std::string& n : actions_->saved_map_names()) {
        if (status_.n_saved >= map_wire::kMaxSavedMaps) break;
        map_wire::set_text(status_.saved_maps[status_.n_saved++], map_wire::kMaxName, n.c_str());
      }
    }
    ++lists_rev_;
  }

  // The limits a start asks for, or why not.
  const char* limits_problem(const map_wire::LimitsIn& l) const {
    const auto bad = [](float v) { return !std::isfinite(v); };
    if (bad(l.box_min_x) || bad(l.box_min_y) || bad(l.box_max_x) || bad(l.box_max_y) || bad(l.time_limit_s) || bad(l.speed_cap_mps))
      return "a limit is not a number";
    if (l.has_box && !(l.box_max_x - l.box_min_x >= 0.5f && l.box_max_y - l.box_min_y >= 0.5f))
      return "the box must be at least 0.5 m on each side";
    if (l.has_box && (l.box_max_x - l.box_min_x > 40.0f || l.box_max_y - l.box_min_y > 40.0f)) return "the box is larger than 40 m";
    if (l.time_limit_s < 0 || l.time_limit_s > 3600) return "the time limit must be between 0 (the default) and 3600 s";
    if (l.speed_cap_mps < 0 || (l.speed_cap_mps != 0 && (l.speed_cap_mps < 0.03f || l.speed_cap_mps > 0.5f)))
      return "the speed cap must be 0 (the default) or 0.03 to 0.5 m/s";
    return nullptr;
  }

  void refuse_start(const map_wire::CommandIn& c, std::uint32_t refusal, const char* text) {
    answer(c, false, refusal, text);
    // The status says it as well (the console that was not watching the answer): an ended "run" that never began.
    status_.state = map_wire::kStateEnded;
    status_.activity = map_wire::kActNone;
    status_.end_reason = map_wire::kEndRefused;
    status_.refusal = refusal;
    map_wire::set_text(status_.end_text, map_wire::kMaxText, text);
    status_.frontiers_known = false;
    status_.frontiers_left = 0;
    status_.explore_time_s = 0;
    status_.path_m = 0;
  }

  // EXPLORE, or (home) GO_HOME: the same refusals; going home ignores the command's box and director, and the time limit and speed cap apply.
  void explore_request(std::int64_t now, const map_wire::CommandIn& c, bool home) {
    if (running_) return answer(c, false, map_wire::kRefAlreadyExploring, "already exploring");
    if (end_requested_.load(std::memory_order_acquire)) return refuse_start(c, map_wire::kRefBusy, "roverslam is shutting down");
    if (restart_flag_.load(std::memory_order_acquire)) return refuse_start(c, map_wire::kRefBusy, "roverslam is restarting for a new map");
    if (joining_) return refuse_start(c, map_wire::kRefBusy, "a join of saved maps is being computed: wait for its answer");
    if (const char* bad = limits_problem(c.limits)) return refuse_start(c, map_wire::kRefBadLimits, bad);
    char b[map_wire::kMaxText + 1];
    if (!have_cs_) return refuse_start(c, map_wire::kRefRobotUnfit, "no ControlState from the robot yet");
    // (a latched Stop first: the controller that was driving when it came still holds its lease for a few seconds)
    if (cs_.stopped) return refuse_start(c, map_wire::kRefStopLatched, "a Stop is latched: a person clears it by taking control");
    // (held under our own id with no run on: the run that just ended released it, and the ControlState that says so is on its way: the explorer waits for it)
    if (cs_.holder_id[0] != '\0' && std::strcmp(cs_.holder_id, parts_.config.controller_id) != 0) {
      std::snprintf(b, sizeof b, "control is held by %s: it is never taken from a holder", cs_.holder_id);
      return refuse_start(c, map_wire::kRefControlHeld, b);
    }
    if (!have_state_ || static_cast<double>(now - state_rx_) / 1e9 > parts_.config.state_stale_s)
      return refuse_start(c, map_wire::kRefRobotUnfit, "no State from the robot");
    if (state_status_.no_link || state_status_.low_pack || !state_status_.mode_drivable())
      return refuse_start(c, map_wire::kRefRobotUnfit, "the robot is not fit to drive");
    if (!have_pose_ || !pose_in_map_.valid || static_cast<double>(now - pose_rx_) / 1e9 > parts_.config.pose_stale_s)
      return refuse_start(c, map_wire::kRefRobotUnfit, "no pose from the filter");
    if (pose_in_map_.flags & kFlagLost) return refuse_start(c, map_wire::kRefPoseLost, "the pose is lost (its drift passed the hard limit): with the rover still, 'confirm position' (on the home marker, with 'at home') finds it again, or start a new map");
    // The gyro: away over gyro_max_away of the driving seen in the last gyro_window_s (once gyro_min_driven_s of it was seen): the hub is too
    // far gone for the run (the run itself ends on the same share). There is no refusal code for it in the schema: "robot unfit", with the reason.
    if (parts_.config.gyro_max_away > 0 && gyro_seen_.away_share_if(parts_.config.gyro_min_driven_s) > parts_.config.gyro_max_away) {
      std::snprintf(b, sizeof b, "the gyro was away %.0f %% of the last %.0f s of driving (limit %.0f %%): not exploring on this pose",
                    100 * gyro_seen_.away_share(), parts_.config.gyro_window_s, 100 * parts_.config.gyro_max_away);
      return refuse_start(c, map_wire::kRefRobotUnfit, b);
    }
    {  // The gyro must be answering when the run is to need it (slam_require_imu): else the run goes ahead in a declared no-gyro mode (begin_run says so)
      const GyroVerdict gv = gyro_verdict(now);
      if (gv.refuse) {
        gyro_text(gv, now, b, sizeof b);
        return refuse_start(c, map_wire::kRefRobotUnfit, b);
      }
    }
    if (map_unverified_)
      return refuse_start(c, map_wire::kRefMapUnverified, "the map was continued without a check of where the robot is (confirm the pose, or let the home marker's fix measure it)");
    ExploreConfig cfg = parts_.config;
    if (home) {
      cfg.mode = ExploreMode::kHome;
      cfg.return_home = false;
    }
    if (c.limits.has_box && !home) {  // a box that was asked for is kept as asked; the robot must be in it
      cfg.box_x0 = c.limits.box_min_x;
      cfg.box_y0 = c.limits.box_min_y;
      cfg.box_x1 = c.limits.box_max_x;
      cfg.box_y1 = c.limits.box_max_y;
      const BoxRect asked{cfg.box_x0, cfg.box_y0, cfg.box_x1, cfg.box_y1};
      if (!asked.contains(pose_in_map_.x, pose_in_map_.y)) {
        box_refusal_text(b, sizeof b, pose_in_map_.x, pose_in_map_.y, asked);
        return refuse_start(c, map_wire::kRefBadLimits, b);
      }
      cfg.has_box = true;
    } else if (!cfg.default_box) {  // none asked, no default configured (rover-bot#193): no box, the whole map
      cfg.has_box = false;
    } else {  // none asked, a default configured (rover-bot#148): it, widened to hold the robot and the map (explore_box.hpp)
      cfg.has_box = true;
      const BoxRect w = default_explore_box({cfg.box_x0, cfg.box_y0, cfg.box_x1, cfg.box_y1}, pose_in_map_.x, pose_in_map_.y, cfg.box_margin_m, last_grid_);
      cfg.box_x0 = w.x0;
      cfg.box_y0 = w.y0;
      cfg.box_x1 = w.x1;
      cfg.box_y1 = w.y1;
    }
    // Who chooses the next frontier: the command's say (on-board, external); unspecified is the service's setting (rover-bot#148).
    if (home || c.limits.director == kDirectorOnboard) cfg.director = kDirectorOnboard;
    else if (c.limits.director == kDirectorExternal) cfg.director = kDirectorExternal;
    if (c.limits.time_limit_s > 0) cfg.max_run_s = static_cast<double>(c.limits.time_limit_s);
    if (c.limits.speed_cap_mps > 0) {
      cfg.cruise_mps = std::min(cfg.cruise_mps, static_cast<double>(c.limits.speed_cap_mps));
      cfg.creep_mps = std::min(cfg.creep_mps, static_cast<double>(c.limits.speed_cap_mps));
    }
    begin_run(now, cfg, &c);  // (the trace of this run and the observer's note go in the answer)
  }

  // ---- a run ----
  void describe_limits(const ExploreConfig& cfg) {
    status_.has_box = cfg.has_box;  // false: no box, the run covers the whole map (rover-bot#193)
    status_.box_min_x = cfg.has_box ? static_cast<float>(cfg.box_x0) : 0.0f;
    status_.box_min_y = cfg.has_box ? static_cast<float>(cfg.box_y0) : 0.0f;
    status_.box_max_x = cfg.has_box ? static_cast<float>(cfg.box_x1) : 0.0f;
    status_.box_max_y = cfg.has_box ? static_cast<float>(cfg.box_y1) : 0.0f;
    status_.time_limit_s = static_cast<float>(cfg.max_run_s);
    status_.speed_cap_mps = static_cast<float>(cfg.cruise_mps);
    status_.director = cfg.director == kDirectorExternal ? kDirectorExternal : kDirectorOnboard;
  }

  void begin_run(std::int64_t now, const ExploreConfig& cfg_in, const map_wire::CommandIn* by) {
    ExploreConfig cfg = cfg_in;
    // The time-of-flight sensor's settings are taken only while its frames are arriving (rover-bot#240 gap 5): a run configured for the sensor (a narrower
    // sweep and a nearer look, because the sensor sees 45 degrees at once) with no fresh frame takes the camera's sweep, look and stop instead, and says so.
    char tof_words[200] = {0};
    bool tof_fell_back = false;
    if (tof_presence_ != nullptr) {
      tof_presence_->words(now, parts_.tof_window_ns, tof_words, sizeof tof_words);
      if (cfg.tof_range && !tof_presence_->fresh(now, parts_.tof_window_ns)) {
        cfg.tof_range = false;
        if (parts_.tof_fallback.have) {
          cfg.sweep_half_deg = parts_.tof_fallback.sweep_half_deg;
          cfg.look_r_m = parts_.tof_fallback.look_r_m;
        }
        tof_fell_back = true;
        std::fprintf(stderr, "roverslam: explore: %s: this run uses the camera's sweep, look and stop, not the sensor's\n", tof_words);
      }
    }
    ex_.reset(new Explorer(cfg, this));  // (allocates: the planner's arrays; once a run, not in the tick)
    ex_->set_clock(clock_);
    if (have_floors_) ex_->set_floors(floors_);  // the breakaway controller starts from what it knew (the map's, or the last run's)
    ex_->seed_faces(faces_, n_faces_);  // the no-floor faces the runs before it left (rover-bot#159): an exploring run plans round them
    ex_->set_layers(surface_, stuck_layer_);
    ex_->set_trail(trail_);
    // The gyro, said once for the run (rover-bot#240): a run on no gyro is declared as such, and a gyro that was seen in this service's lifetime and is
    // away now keeps today's behaviour: the Explorer knows it was seen, holds the wheels and ends the run after gyro_wait_s.
    const GyroVerdict gv = gyro_verdict(now);
    char gyro_brief[160], gyro_full[320];
    gyro_text(gv, now, gyro_brief, sizeof gyro_brief, true);
    gyro_text(gv, now, gyro_full, sizeof gyro_full, false);
    run_no_gyro_ = gv.no_gyro();  // (MapStatus.no_gyro_run for as long as the run goes on)
    if (imu_presence_ != nullptr && imu_presence_->ever_seen()) ex_->mark_gyro_seen();
    std::fprintf(stderr, "roverslam: explore: %s\n", gyro_full);
    // what the bus said last, as the new run's first inputs
    if (have_state_) ex_->on_state(state_rx_, state_, state_status_);
    if (have_cs_) ex_->on_control_state(cs_rx_, cs_);
    if (have_pose_) ex_->on_pose(pose_rx_, pose_in_map_);
    running_ = true;
    stopping_ = shutdown_ = granted_ = false;
    ended_flag_.store(false, std::memory_order_release);
    running_flag_.store(true, std::memory_order_release);
    t_run_ = now;
    run_mode_ = cfg.mode;
    status_.home_phase[0] = '\0';
    status_.home_park_error_m = 0;
    status_.home_seen = false;
    describe_limits(cfg);
    if (cfg.has_box) {
      std::fprintf(stderr, "roverslam: explore: box x %.2f..%.2f, y %.2f..%.2f m\n", cfg.box_x0, cfg.box_x1, cfg.box_y0, cfg.box_y1);
    } else {
      log("explore: no box (the whole map)");
    }
    status_.state = map_wire::kStateExploring;
    status_.activity = map_wire::kActStarting;
    status_.end_reason = map_wire::kEndNone;
    status_.end_text[0] = '\0';
    status_.refusal = map_wire::kRefNone;
    status_.frontiers_known = false;
    status_.frontiers_left = 0;
    status_.explore_time_s = 0;
    status_.path_m = 0;
    std::string note;
    if (observer_ != nullptr) {  // the run's recording (and its own trace file): a failure to make it never stops the run
      RunBegin rb;
      rb.boot_ns = now;
      rb.by_command = by != nullptr;
      if (by != nullptr) {
        rb.request_id = by->request_id;
        rb.requester = by->requester;
        rb.has_box_asked = by->limits.has_box;
        rb.box_asked[0] = by->limits.box_min_x;
        rb.box_asked[1] = by->limits.box_min_y;
        rb.box_asked[2] = by->limits.box_max_x;
        rb.box_asked[3] = by->limits.box_max_y;
        rb.time_asked_s = by->limits.time_limit_s;
        rb.speed_asked_mps = by->limits.speed_cap_mps;
      }
      rb.has_box = cfg.has_box;
      rb.box[0] = cfg.box_x0;
      rb.box[1] = cfg.box_y0;
      rb.box[2] = cfg.box_x1;
      rb.box[3] = cfg.box_y1;
      rb.time_limit_s = cfg.max_run_s;
      rb.cruise_mps = cfg.cruise_mps;
      rb.range_sensor = cfg.tof_range ? "tof" : cfg.camera_range ? "camera" : "sonar";
      rb.gyro = gyro_full;
      rb.tof = tof_words;
      range_sensor_ = rb.range_sensor;
      rb.creep_mps = cfg.creep_mps;
      const std::string dir = observer_->run_begin(rb, &note);
      if (!dir.empty()) {
        const std::string run_id = rec::run_id_of(dir);
        run_trace_ = open_trace((dir + "/explore-trace.csv").c_str(), &run_id);
        run_decisions_ = open_decisions((dir + "/explore-decisions.csv").c_str(), &run_id);
      }
    }
    status_.last_choice_source = kChoiceNone;
    status_.last_choice_reason[0] = '\0';
    status_.last_choice_decision_id = 0;
    status_.last_choice_candidate_id = 0;
    if (by != nullptr) {
      char b[600];  // (cut to the answer's 120 characters by answer(): the gyro's words come first, the recording's note after)
      const char* what = cfg.mode == ExploreMode::kHome ? "going home" : "exploring";
      const bool say_gyro = gv.mode != GyroMode::kGyro;  // (a gyro that is on is not news; one that is not is the first thing said)
      // ... then the sensor that was asked for and is not there (the run is on the camera's rules)
      char said[300];
      std::snprintf(said, sizeof said, "%s%s%s%s", say_gyro ? gyro_brief : "", say_gyro && tof_fell_back ? "; " : "", tof_fell_back ? tof_words : "",
                    tof_fell_back ? "; camera's rules" : "");
      const bool say = say_gyro || tof_fell_back;
      if (note.empty()) std::snprintf(b, sizeof b, "%s%s%s", what, say ? ": " : "", say ? said : "");
      else std::snprintf(b, sizeof b, "%s%s%s (%s)", what, say ? ": " : "", say ? said : "", note.c_str());
      answer(*by, true, map_wire::kRefNone, b);
    }
    last_trace_ = 0;
  }

  // One row for each decision of a run (rover-bot#148): the explorer's choice of the frontier to go for next, whoever made it.
  static constexpr const char* kDecisionsHeader =
      "t_s,decision,source,asked,offered,reachable,own_id,taken_id,waited_s,took_s,director,reason\n";
  // A run's files (run_id set) are also published, as rec/table/explore-decisions and explore-trace (rec_publish.hpp).
  static std::FILE* open_decisions(const char* path, const std::string* run_id = nullptr) {
    std::FILE* f = run_id != nullptr ? rec::tee_open(path, rec::kExploreDecisions, *run_id) : std::fopen(path, "w");
    if (f == nullptr) {
      std::fprintf(stderr, "roverslam: cannot write the explore decisions %s\n", path);
      return nullptr;
    }
    std::fputs(kDecisionsHeader, f);
    return f;
  }

  static std::FILE* open_trace(const char* path, const std::string* run_id = nullptr) {
    std::FILE* f = run_id != nullptr ? rec::tee_open(path, rec::kExploreTrace, *run_id) : std::fopen(path, "w");
    if (f == nullptr) {
      std::fprintf(stderr, "roverslam: cannot write the explore trace %s\n", path);
      return nullptr;
    }
    std::fputs(kTraceHeader, f);
    return f;
  }

  // heading, v, w are the estimate's (rad, m/s, rad/s); want is the heading the explorer wants (a pivot's target, a leg's line), leg_m
  // the leg's planned length; both count only in the phases turn, drive and backoff (tools/run_report.py reads them).
  static constexpr const char* kTraceHeader =
      "t_s,phase,x,y,heading,v,w,flags,range_cm,pan,cmd_lin,cmd_ang,legs,stations,stucks,holding,gyro,gyro_away,want,leg_m,"
      "cam_foot_cm,cam_bearing,cam_vouch,cam_stop_cm,cam_n,stop_n,stop_by,stop_range_cm,stop_bearing,stop_need_cm,stop_along_m,stop_frame_ms,"
      "choice_n,choice_src,choice_cand,choice_wait_s,home\n";  // (the newest decision: its number, who chose, the frontier's id, how long the rover stood waiting; going home: the phase, else empty)

  // What the Explorer's reason says, as the schema's words.
  void end_run(std::int64_t now) {
    const char* r = ex_->reason();
    const auto starts = [r](const char* p) { return std::strncmp(r, p, std::strlen(p)) == 0; };
    std::uint32_t end = map_wire::kEndOther, refusal = map_wire::kRefNone;
    if (shutdown_) end = map_wire::kEndShutdown;
    else if (ex_->explored() || ex_->arrived() || (run_mode_ == ExploreMode::kHome && ex_->home_parked())) end = map_wire::kEndDone;  // explored; got there; parked
    else if (stopping_) end = map_wire::kEndStoppedByRequest;
    else if (starts("stopped:") || starts("control lost")) end = map_wire::kEndStoppedByPerson;
    else if (starts("time limit")) end = map_wire::kEndTimeLimit;
    else if (starts("distance limit")) end = map_wire::kEndDistanceLimit;
    else if (starts("stuck too often") || starts("no leg could be driven") || starts("no known way") || starts("no way onto the home marker")) end = map_wire::kEndBlocked;
    else if (starts("the pose is lost") || (granted_ && starts("no pose"))) end = map_wire::kEndPoseLost;
    else if (!granted_ && (starts("control is held by") || starts("a Stop is latched") || starts("control not granted") ||
                           starts("no ControlState") || starts("no State") || starts("the robot is not fit") || starts("no pose"))) {
      end = map_wire::kEndRefused;  // the run never began: control was not (or could not be) taken
      if (starts("control is held by") || starts("control not granted:")) refusal = map_wire::kRefControlHeld;
      else if (starts("a Stop is latched")) refusal = map_wire::kRefStopLatched;
      else if (starts("control not granted")) refusal = map_wire::kRefControlNotGranted;
      else refusal = map_wire::kRefRobotUnfit;
    } else if (starts("the robot is not fit") || starts("no State")) {
      end = map_wire::kEndRobotUnfit;
    }
    status_.state = map_wire::kStateEnded;
    status_.activity = map_wire::kActNone;
    status_.end_reason = end;
    status_.refusal = refusal;
    map_wire::set_text(status_.end_text, map_wire::kMaxText, r);
    fill_progress(now);
    fill_home();
    if (observer_ != nullptr) {
      RunEnd re;
      re.mode = run_mode_ == ExploreMode::kHome ? "home" : run_mode_ == ExploreMode::kGoto ? "goto" : "explore";
      {
        const ExploreStats& hs = ex_->stats();
        re.went_home = ex_->went_home();
        re.home_seen = ex_->home_seen();
        re.home_parked = ex_->home_parked();
        re.goto_plans = hs.goto_plans;
        re.goto_legs = hs.goto_legs;
        re.goto_no_way = hs.goto_no_way;
        re.home_approach_legs = hs.home_approach_legs;
        re.home_near_looks = hs.home_near_looks;
        re.home_search_pivots = hs.home_search_pivots;
        re.home_sightings = hs.home_sightings;
        re.home_sightings_dropped = hs.home_sightings_dropped;
        re.home_replans_after_fix = hs.home_replans_after_fix;
        re.home_final_legs = hs.home_final_legs;
        re.home_feet_exempt = hs.home_feet_exempt;
        re.home_stage_fallbacks = hs.home_stage_fallbacks;
        re.home_not_seen = hs.home_not_seen;
        re.home_park_pivots = hs.home_park_pivots;
        re.home_scale_stretches = hs.home_scale_stretches;
        re.home_servo_updates = hs.home_servo_updates;
        re.home_scale = hs.home_scale;
        re.home_leg_scale = hs.home_leg_scale;
        re.home_leg_stalls = hs.home_leg_stalls;
        re.home_park_off_m = hs.home_park_off_m;
        re.home_retrace_legs = hs.home_retrace_legs;
        re.home_retrace_fallbacks = hs.home_retrace_fallbacks;
        re.home_retrace_bounds_ignored = hs.home_retrace_bounds_ignored;
        re.home_retrace_nofloor_frames = hs.home_retrace_nofloor_frames;
        re.home_stage_on_path = hs.home_stage_on_path;
        re.home_retrace_path_m = hs.home_retrace_path_m;
        re.home_approach_s = hs.home_approach_s;
        re.home_search_s = hs.home_search_total_s;
        re.home_final_s = hs.home_final_s;
        re.home_park_err_m = hs.home_park_err_m;
        re.home_stage_bearing_deg = hs.home_stage_bearing_deg;
      }
      re.boot_ns = now;
      re.end = end;
      re.end_name = end_name(end);
      re.text = r;
      re.elapsed_s = ex_->elapsed_s(now);
      const ExploreStats& es = ex_->stats();
      re.path_m = es.path_m;
      re.legs = es.legs;
      re.legs_done = es.legs_done;
      re.stations = es.stations;
      re.stucks = es.stucks;
      re.range_stops = es.range_stops;
      re.range_stops_camera = es.range_stops_camera;
      re.camera_blind_legs = es.camera_blind_legs;
      re.camera_nofloor_stops = es.camera_nofloor_stops;
      re.marks_lifted = es.marks_lifted;
      re.faces_marked = es.faces_marked;
      re.faces_carried = es.faces_carried;
      re.tilt_trips = es.tilt_trips;
      re.tilt_stops = es.tilt_stops;
      re.tilt_retries = es.tilt_retries;
      re.stall_stops = es.stall_stops;
      re.contact_strong = es.contact_strong;
      re.contact_turned = es.contact_turned;
      re.contact_pinned = es.contact_pinned;
      re.range_sensor = range_sensor_;
      re.plans = es.plans;
      re.director = status_.director == kDirectorExternal ? "external" : "onboard";
      re.rank = parts_.config.rank_gain ? "gain" : "nearest";
      re.decisions = es.decisions;
      re.decisions_asked = es.decisions_asked;
      for (std::size_t s = 0; s < 6; ++s) re.choice_by[s] = es.choice_by[s];
      re.director_differed = es.director_differed;
      re.wait_sum_s = es.wait_sum_s;
      re.wait_max_s = es.wait_max_s;
      observer_->run_end(re);
    }
    if (run_decisions_ != nullptr) {
      std::fclose(run_decisions_);
      run_decisions_ = nullptr;
    }
    if (run_trace_ != nullptr) {
      std::fclose(run_trace_);
      run_trace_ = nullptr;
    }
    running_ = false;
    holding_flag_.store(false, std::memory_order_release);
    ended_flag_.store(true, std::memory_order_release);
    running_flag_.store(false, std::memory_order_release);
  }

  static const char* end_name(std::uint32_t e) {
    switch (e) {
      case map_wire::kEndDone: return "done";
      case map_wire::kEndStoppedByRequest: return "stopped_by_request";
      case map_wire::kEndStoppedByPerson: return "stopped_by_person";
      case map_wire::kEndBlocked: return "blocked";
      case map_wire::kEndPoseLost: return "pose_lost";
      case map_wire::kEndTimeLimit: return "time_limit";
      case map_wire::kEndDistanceLimit: return "distance_limit";
      case map_wire::kEndRefused: return "refused";
      case map_wire::kEndRobotUnfit: return "robot_unfit";
      case map_wire::kEndShutdown: return "shutdown";
      default: return "other";
    }
  }

  static std::uint32_t activity_of(Explorer::Phase p) {
    switch (p) {
      case Explorer::Phase::kWaiting:
      case Explorer::Phase::kTaking: return map_wire::kActStarting;
      case Explorer::Phase::kSettle:
      case Explorer::Phase::kSweep:
      case Explorer::Phase::kPost: return map_wire::kActSweeping;
      case Explorer::Phase::kPlan:
      case Explorer::Phase::kChoose: return map_wire::kActPlanning;  // (standing for the director's choice is planning, as far as the status says)
      case Explorer::Phase::kTurn: return map_wire::kActTurning;
      case Explorer::Phase::kDrive: return map_wire::kActDriving;
      case Explorer::Phase::kBackoff: return map_wire::kActBackingOff;
      case Explorer::Phase::kFinish: return map_wire::kActFinishing;
      default: return map_wire::kActNone;
    }
  }

  // Going home: the phase it is in ("approach", "search", "final"; "parked" once parked, kept after the end; empty at the end of a run that did not
  // park and when not going home), whether the marker was seen, and how far from the triangle's centre it believes it parked.
  void fill_home() {
    const char* ph = ex_->home_phase_name();
    if (!running_ || ex_->ended()) ph = ex_->home_parked() ? "parked" : "";
    map_wire::set_text(status_.home_phase, map_wire::kMaxHomePhase, ph);
    // Where it is heading, in words, in the status's reason text (a go-home run has no director's choices to put there): "to a spot 0.85 m south-east of home".
    if (running_ && !ex_->ended() && ex_->going_home()) {
      char goal[64];
      ex_->home_goal_text(goal, sizeof goal);
      if (goal[0] != '\0') map_wire::set_text(status_.last_choice_reason, kMaxChoiceReason, goal);
    }
    status_.home_seen = ex_->home_seen();
    status_.home_park_error_m = ex_->home_parked() ? static_cast<float>(ex_->home_park_error_m()) : 0.0f;
    // The staging pose, while the approach or the search is for it (MapStatus 35 to 37: the console draws it).
    double sx = 0, sy = 0;
    status_.home_stage_valid = running_ && !ex_->ended() && ex_->going_home() && ex_->home_stage(&sx, &sy);
    status_.home_stage_x_m = status_.home_stage_valid ? static_cast<float>(sx) : 0.0f;
    status_.home_stage_y_m = status_.home_stage_valid ? static_cast<float>(sy) : 0.0f;
  }

  // The mapper's own judgment of each sensor, in every status, idle too (MapStatus 38 and 39, robo-control#205). A sensor nobody judges (no presence set:
  // a harness without the IMU thread, or a twin without the reader) is left out: the console reads that as "unknown".
  void fill_sensors(std::int64_t now) {
    status_.n_sensors = 0;
    const auto add = [this](std::uint32_t kind, std::uint32_t state, const char* reason) {
      map_wire::StatusOut::SensorOut& s = status_.sensors[status_.n_sensors++];
      s.kind = kind;
      s.state = state;
      map_wire::set_text(s.reason, map_wire::kMaxSensorReason, reason);
    };
    if (imu_presence_ != nullptr) {
      const GyroVerdict gv = gyro_verdict(now);
      const double window_s = static_cast<double>(parts_.gyro.window_ns) / 1e9;
      char why[map_wire::kMaxSensorReason + 1];
      why[0] = '\0';
      std::uint32_t st = map_wire::kSensorPresent;
      switch (gv.mode) {
        case GyroMode::kGyro:
          break;
        case GyroMode::kNoGyroNotConfigured:
          st = map_wire::kSensorNotConfigured;
          break;
        case GyroMode::kNoGyroSilent:
          st = map_wire::kSensorAbsent;
          std::snprintf(why, sizeof why, "no report in %.1f s", window_s);
          break;
        case GyroMode::kGyroLost:
          st = map_wire::kSensorFailed;
          std::snprintf(why, sizeof why, "last report %.1f s ago", static_cast<double>(now - imu_presence_->last_ns()) / 1e9);
          break;
      }
      add(map_wire::kSensorGyro, st, why);
    }
    if (tof_presence_ != nullptr) {
      char why[map_wire::kMaxSensorReason + 1];
      tof_presence_->reason(now, parts_.tof_window_ns, why, sizeof why);
      std::uint32_t st = map_wire::kSensorNotConfigured;
      switch (tof_presence_->state(now, parts_.tof_window_ns)) {
        case TofPresence::State::kOff: break;
        case TofPresence::State::kAbsent: st = map_wire::kSensorAbsent; break;
        case TofPresence::State::kOn: st = map_wire::kSensorPresent; break;
        case TofPresence::State::kLost: st = map_wire::kSensorFailed; break;
      }
      add(map_wire::kSensorTof, st, why);
    }
    if (camera_presence_ != nullptr) {  // (rover-bot#240 gap 7: live frames; stale and repeated ones are not used, and say so here)
      char why[map_wire::kMaxSensorReason + 1];
      camera_presence_->reason(now, parts_.camera_window_ns, why, sizeof why);
      std::uint32_t st = map_wire::kSensorNotConfigured;
      switch (camera_presence_->state(now, parts_.camera_window_ns)) {
        case CameraPresence::State::kOff: break;
        case CameraPresence::State::kAbsent: st = map_wire::kSensorAbsent; break;
        case CameraPresence::State::kOn: st = map_wire::kSensorPresent; break;
        case CameraPresence::State::kFailed: st = map_wire::kSensorFailed; break;
      }
      add(map_wire::kSensorCamera, st, why);
    }
    status_.no_gyro_run = running_ && ex_ != nullptr && !ex_->ended() && run_no_gyro_;
  }

  void fill_progress(std::int64_t now) {
    status_.explore_time_s = static_cast<float>(ex_->elapsed_s(now));
    status_.path_m = static_cast<float>(ex_->stats().path_m);
    status_.frontiers_known = ex_->stats().plans > 0;
    status_.frontiers_left = status_.frontiers_known ? static_cast<std::uint32_t>(std::max(0, ex_->frontiers())) : 0;
  }

  // ---- the status ----
  explore_wire::Stamp stamp(std::uint64_t* seq) {
    explore_wire::Stamp s;
    s.source_time_ns = static_cast<std::uint64_t>(wall_ns());
    s.synced = synced_.load(std::memory_order_relaxed);
    s.seq = ++*seq;
    return s;
  }

  // On change, each second while a run is on, each 2 s otherwise (so the console knows the mapper is there).
  void publish_status(std::int64_t now) {
    fill_sensors(now);
    if (running_) {
      status_.activity = activity_of(ex_->phase());
      fill_progress(now);
      fill_home();
      note_shown_ = false;  // (begin_run cleared the end text)
    } else if (note_[0] != '\0') {  // no run, and the mapper is working while a person drives (hand_drive.hpp): say so where a console reads text
      if (!note_shown_) std::memcpy(saved_end_text_, status_.end_text, sizeof saved_end_text_);
      note_shown_ = true;
      map_wire::set_text(status_.end_text, map_wire::kMaxText, note_);
    } else if (note_shown_) {
      note_shown_ = false;
      std::memcpy(status_.end_text, saved_end_text_, sizeof status_.end_text);
    }
    if (!running_) {  // (the run that ended no longer heads anywhere)
      status_.home_stage_valid = false;
      status_.home_stage_x_m = 0.0f;
      status_.home_stage_y_m = 0.0f;
    }
    // How long ago the last home fix was applied: a whole second at most, so that it does not make every status "changed".
    status_.home_fix_age_s = have_home_fix_ && now >= home_fix_ns_ ? static_cast<float>(std::floor(static_cast<double>(now - home_fix_ns_) / 1e9)) : 0.0f;
    if (actions_ != nullptr) {
      status_.saved_revision = actions_->saved_revision();
      map_wire::set_text(status_.map_name, map_wire::kMaxName, actions_->map_name());
    }
    const std::int64_t period = running_ ? 1000000000 : 2000000000;
    if (published_ && !changed() && now - last_status_ < period) return;
    ExploreOut* o = out_.claim();
    if (o == nullptr) return;  // no room: the next pass tries again (a status stands alone)
    const std::size_t n = map_wire::encode_map_status(status_, stamp(&seq_status_), o->data, sizeof o->data);
    if (n == 0) return;
    o->kind = kOutStatus;
    o->len = static_cast<std::uint16_t>(n);
    out_.publish();
    last_status_ = now;
    published_ = true;
    pub_ = status_;
    pub_lists_rev_ = lists_rev_;
  }
  // (the kinds and states only: a reason that counts seconds goes out with the next status, not as a change of its own)
  static bool sensors_changed(const map_wire::StatusOut& a, const map_wire::StatusOut& b) {
    if (a.n_sensors != b.n_sensors) return true;
    for (std::size_t i = 0; i < a.n_sensors; ++i)
      if (a.sensors[i].kind != b.sensors[i].kind || a.sensors[i].state != b.sensors[i].state) return true;
    return false;
  }
  bool changed() const {
    const map_wire::StatusOut& a = status_;
    const map_wire::StatusOut& b = pub_;
    return lists_rev_ != pub_lists_rev_ || a.state != b.state || a.activity != b.activity || a.end_reason != b.end_reason || a.refusal != b.refusal ||
           a.frontiers_known != b.frontiers_known || a.frontiers_left != b.frontiers_left || a.saved_revision != b.saved_revision ||
           a.reply_to != b.reply_to || a.reply_accepted != b.reply_accepted || std::strcmp(a.map_name, b.map_name) != 0 ||
           std::strcmp(a.end_text, b.end_text) != 0 || std::strcmp(a.reply_text, b.reply_text) != 0 || a.time_limit_s != b.time_limit_s ||
           a.speed_cap_mps != b.speed_cap_mps || a.box_min_x != b.box_min_x || a.box_max_x != b.box_max_x || a.director != b.director ||
           a.last_choice_decision_id != b.last_choice_decision_id || a.last_choice_source != b.last_choice_source ||
           std::strcmp(a.home_phase, b.home_phase) != 0 || std::strcmp(a.last_choice_reason, b.last_choice_reason) != 0 || a.home_seen != b.home_seen ||
           a.home_park_error_m != b.home_park_error_m || a.map_unverified != b.map_unverified || a.home_fixes != b.home_fixes ||
           a.home_fix_shift_m != b.home_fix_shift_m || a.home_stage_valid != b.home_stage_valid || a.home_stage_x_m != b.home_stage_x_m ||
           a.home_stage_y_m != b.home_stage_y_m || a.no_gyro_run != b.no_gyro_run || sensors_changed(a, b);  // (the age goes out with the next status: each second in a run, each 2 s otherwise)
  }

  // ---- the Explorer's wishes, encoded for the bus thread ----
  void push(ExploreOutKind kind, std::size_t n, const unsigned char* from = nullptr) {
    // (encoded into scratch_, or `from`; a message that did not fit is not sent)
    if (n == 0) return;
    ExploreOut* o = out_.claim();
    if (o == nullptr) return;
    o->kind = kind;
    o->len = static_cast<std::uint16_t>(n);
    std::memcpy(o->data, from != nullptr ? from : scratch_, n);
    out_.publish();
  }
  void take() override {
    push(kOutTake, explore_wire::encode_control_request(id_, explore_wire::kActionTake, label_, stamp(&seq_req_), scratch_, sizeof scratch_));
  }
  void release() override {
    push(kOutRelease, explore_wire::encode_control_request(id_, explore_wire::kActionRelease, label_, stamp(&seq_req_), scratch_, sizeof scratch_));
  }
  void home() override { push(kOutHome, explore_wire::encode_home(id_, stamp(&seq_home_), scratch_, sizeof scratch_)); }
  void intent(double linear, double angular, double pan_deg) override {
    push(kOutIntent, explore_wire::encode_intent(id_, static_cast<float>(linear), static_cast<float>(angular),
                                                 static_cast<float>(pan_deg), stamp(&seq_intent_), scratch_, sizeof scratch_));
  }
  void log(const char* line) override { std::fprintf(stderr, "roverslam: %s\n", line); }
  // The offer of a decision (ExploreCandidates): the limits in force are the status's.
  void offer(const ExploreOffer& o) override {
    explore_wire::LimitsOut l;
    l.has_box = status_.has_box;
    l.box_min_x = status_.box_min_x;
    l.box_min_y = status_.box_min_y;
    l.box_max_x = status_.box_max_x;
    l.box_max_y = status_.box_max_y;
    l.time_limit_s = status_.time_limit_s;
    l.speed_cap_mps = status_.speed_cap_mps;
    l.director = status_.director;
    push(kOutCandidates, explore_wire::encode_candidates(status_.map_id, o, l, stamp(&seq_cand_), scratch_cand_, sizeof scratch_cand_), scratch_cand_);
  }
  // What became of a decision: the status says it, the decisions' file keeps it.
  void decided(const ChoiceRecord& r) override {
    status_.last_choice_source = r.source;
    map_wire::set_text(status_.last_choice_reason, kMaxChoiceReason, r.reason);
    status_.last_choice_decision_id = r.decision_id;
    status_.last_choice_candidate_id = r.candidate_id;
    for (std::FILE* f : {decisions_, run_decisions_}) {
      if (f == nullptr) continue;
      std::string reason(r.reason), who(r.director);  // (allocates: a decision is made a few times a minute, not in a hot loop)
      for (char& ch : reason) ch = (ch == ',' || ch == '\n' || ch == '\r' || ch == '"') ? ';' : ch;
      for (char& ch : who) ch = (ch == ',' || ch == '\n' || ch == '\r' || ch == '"') ? ';' : ch;
      std::fprintf(f, "%.3f,%llu,%s,%d,%u,%u,%u,%u,%.2f,%.2f,%s,%s\n", static_cast<double>(last_now_) / 1e9, static_cast<unsigned long long>(r.decision_id),
                   choice_source_name(r.source), r.asked ? 1 : 0, r.n_offered, r.n_reachable, r.own_id, r.candidate_id, r.waited_s,
                   static_cast<double>(r.took_s), who.c_str(), reason.c_str());
      std::fflush(f);
    }
  }
  void stuck_mark(double x, double y, double heading, bool /*pivot*/) override {
    if (stuck_mark_ != nullptr) stuck_mark_(stuck_ctx_, x, y, heading);
  }

  void write_trace(std::int64_t now) {
    if ((trace_ == nullptr && run_trace_ == nullptr) || !ex_->active()) return;
    if (last_trace_ != 0 && now - last_trace_ < 100000000) return;
    last_trace_ = now;
    const ExplorePose& p = ex_->last_pose();
    const ExploreStats& st = ex_->stats();
    for (std::FILE* f : {trace_, run_trace_}) {  // (--explore-trace's file, and the run's own in its recording)
      if (f == nullptr) continue;
      // (the camera's reading and the last stop's: range_cm is the sonar's and is 0 with no sonar; docs/2026-12-09-camera-stops-real.md)
      std::fprintf(f,
                   "%.3f,%s,%.4f,%.4f,%.4f,%.3f,%.3f,%u,%.0f,%.1f,%.3f,%.3f,%llu,%llu,%llu,%d,%d,%.2f,%.4f,%.3f,%.0f,%.1f,%d,%.0f,%d,%llu,%s,%.0f,%.1f,%.0f,%.3f,%.0f,%llu,%s,%u,%.2f,%s\n",
                   static_cast<double>(now) / 1e9,
                   Explorer::phase_name(ex_->phase()), p.x, p.y, p.heading, p.v, p.w, static_cast<unsigned>(p.flags), ex_->range_cm(),
                   ex_->cmd_pan(), ex_->cmd_linear(), ex_->cmd_angular(), static_cast<unsigned long long>(st.legs),
                   static_cast<unsigned long long>(st.stations), static_cast<unsigned long long>(st.stucks), ex_->holding() ? 1 : 0,
                   p.gyro_valid ? 1 : 0, ex_->gyro_away_share(), ex_->wanted_heading(), ex_->leg_length_m(), ex_->cam_foot_cm(), ex_->cam_bearing_deg(),
                   ex_->cam_vouching() ? 1 : 0, ex_->cam_stop_cm(), ex_->cam_stop_frames(), static_cast<unsigned long long>(ex_->stop_n()),
                   ex_->stop_by()[0] != '\0' ? ex_->stop_by() : "none", ex_->stop_range_cm(), ex_->stop_bearing_deg(), ex_->stop_need_cm(),
                   ex_->stop_along_m(), static_cast<double>(ex_->stop_frame_ns()) / 1e6,
                   static_cast<unsigned long long>(ex_->last_choice().decision_id), choice_source_name(ex_->last_choice().source),
                   ex_->last_choice().candidate_id, ex_->last_choice().waited_s, ex_->home_phase_name());
      std::fflush(f);
    }
  }

  ExploreMode run_mode_ = ExploreMode::kExplore;
  void (*stuck_mark_)(void*, double, double, double) = nullptr;
  void* stuck_ctx_ = nullptr;
  const TileGrid* last_grid_ = nullptr;
  const Trail<kTrailCapacity>* trail_ = nullptr;
  const TileGrid* surface_ = nullptr;
  const TileGrid* stuck_layer_ = nullptr;
  bool have_floors_ = false;
  float floors_[4] = {0, 0, 0, 0};
  // The no-floor faces of this map that the runs have left and no frame has lifted (explorer.hpp carry_faces, rover-bot#159): kept while the
  // service runs, as the floor model that refused the pictures is (neither is saved with the map).
  static constexpr std::size_t kMaxCarriedFaces = 32;
  NoGo faces_[kMaxCarriedFaces];
  std::size_t n_faces_ = 0;
  ExploreParts parts_;
  RoverdWitness witness_;
  std::atomic<bool> unverified_flag_{false};  // map_unverified_ for the bus thread
  bool map_unverified_ = false;  // rs-map's thread only (the start's refusal; ended by the operator's CONFIRM_POSE or a home fix)
  std::unique_ptr<Explorer> ex_;
  const char* range_sensor_ = "sonar";  // the run's (static text): in the run's recording and its summary
  bool running_ = false, stopping_ = false, shutdown_ = false, granted_ = false;
  bool have_home_fix_ = false;
  std::int64_t home_fix_ns_ = 0;  // when the last home fix was applied (boot clock)
  bool start_pending_ = false;
  ClockFn clock_ = nullptr;
  MapActions* actions_ = nullptr;
  std::int64_t t_run_ = 0;
  FrameOrigin frame_;
  bool frame_dirty_ = false;
  SpscRing<BusMsg> bus_;
  SpscRing<ExplorePoseMsg> pose_;
  SpscRing<ExploreOut> out_;
  // what the bus said last (rs-map's thread)
  bool have_cs_ = false, have_state_ = false, have_pose_ = false;
  explore_wire::ControlStateIn cs_;
  BusState state_;
  explore_wire::StateStatusIn state_status_;
  ExplorePose pose_in_map_;
  GyroWatch gyro_seen_;
  bool run_no_gyro_ = false;                   // the run on began without the gyro (a declared no-gyro run)
  const ImuPresence* imu_presence_ = nullptr;  // not owned (sensor_presence.hpp)
  const TofPresence* tof_presence_ = nullptr;  // not owned
  const CameraPresence* camera_presence_ = nullptr;  // not owned
  std::int64_t cs_rx_ = 0, state_rx_ = 0, pose_rx_ = 0;
  // requests acted on
  static constexpr std::size_t kSeen = 16;
  std::uint64_t seen_[kSeen] = {};
  std::size_t seen_next_ = 0;
  // the status
  map_wire::StatusOut status_, pub_;
  std::uint64_t lists_rev_ = 0, pub_lists_rev_ = 0;  // the status's lists (off-limits rectangles, saved maps) changed: counted here
  bool published_ = false;
  std::int64_t last_status_ = 0;
  std::uint64_t seq_status_ = 0;
  char id_[explore_wire::kMaxControllerId + 1] = {0}, label_[explore_wire::kMaxLabel + 1] = {0};
  unsigned char scratch_[explore_wire::kMaxOutBytes] = {};
  unsigned char scratch_cand_[explore_wire::kMaxCandidatesBytes] = {};  // an offer (ExploreCandidates) is longer than the control messages
  std::uint64_t seq_req_ = 0, seq_home_ = 0, seq_intent_ = 0, seq_cand_ = 0;
  std::FILE* decisions_ = nullptr;      // --explore-trace's decisions (one row each), and the run's own beside its trace
  std::FILE* run_decisions_ = nullptr;
  std::int64_t last_now_ = 0;           // the boot clock at this pass (the decisions' time)
  std::atomic<bool> synced_{false}, end_requested_{false}, ended_flag_{false}, holding_flag_{false}, running_flag_{false}, restart_flag_{false};
  std::FILE* trace_ = nullptr;
  std::FILE* run_trace_ = nullptr;  // the run's own, in its recording's directory
  RunObserver* observer_ = nullptr;
  std::int64_t last_trace_ = 0;
  char note_[map_wire::kMaxText + 1] = {0};          // set_note(): what the mapper is doing with no run (hand_drive.hpp), shown in end_text
  char saved_end_text_[map_wire::kMaxText + 1] = {0};  // the end text the note replaced
  bool note_shown_ = false;
  // A join of saved maps (JOIN_MAPS, rover-bot#164): computed on join_thread_ (MapActions::join, seconds to a minute), answered by step()
  // once join_done_ says the verdict is in join_verdict_ (written by the worker before it sets the flag, read here only after).
  std::thread join_thread_;
  std::atomic<bool> join_done_{false};
  std::atomic<bool> join_cancel_{false};  // stop_join(): the worker ends early (JoinAsk cancel)
  bool joining_ = false;
  std::atomic<bool> join_flag_{false};  // join_under_way(): from the join's start until the pass that published its answer
  JoinVerdict join_verdict_;
  map_wire::CommandIn join_cmd_;
  std::string join_ask_b_;  // B's name as the join took it (JOIN_AND_CONTINUE: the name the map being built was saved under)
  double carry_x_ = 0, carry_y_ = 0, carry_h_ = 0;  // JOIN_AND_CONTINUE: the pose at B's save (map frame), against which a move during the join is judged
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_EXPLORE_SERVICE_HPP
