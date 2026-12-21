// pi/slam/run_observer.hpp: what the explore service (explore_service.hpp) tells whoever keeps a recording of each run
// (run_recording.hpp RunRecorder): a run began, a run ended. No dependencies: the service does not know about recordings.
#ifndef ROVER_SLAM_RUN_OBSERVER_HPP
#define ROVER_SLAM_RUN_OBSERVER_HPP

#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace rover {
namespace slam {

struct RunBegin {
  std::int64_t boot_ns = 0;
  bool by_command = false;  // a MapCommand (else roverslam's --explore)
  bool hand = false;        // not a run: a hand drive (hand_drive.hpp), the mapper working while a person drives
  std::uint64_t request_id = 0;
  std::string requester;
  bool has_box_asked = false;  // what the command asked for (0 = the default of each)
  float box_asked[4] = {0, 0, 0, 0}, time_asked_s = 0, speed_asked_mps = 0;
  bool has_box = true;  // false: no box in force (the whole map); box[] is then not meaningful
  double box[4] = {0, 0, 0, 0}, time_limit_s = 0, cruise_mps = 0, creep_mps = 0;  // what is in force
  const char* range_sensor = "sonar";  // what stops the run: "sonar", or "camera" (slam_range_sensor = none)
  std::string tof;   // the time-of-flight sensor's state at the start, in words (sensor_presence.hpp TofPresence::words); "" when nobody judges
  std::string gyro;  // the gyro's state at the start, in words (sensor_presence.hpp gyro_words): "gyro on", "NO GYRO: imu absent: no report in 1.5 s; ..." (rover-bot#240)
};

struct RunEnd {
  std::int64_t boot_ns = 0;
  std::uint32_t end = 0;  // map_wire::kEnd*
  std::string end_name, text;
  double elapsed_s = 0, path_m = 0;
  std::uint64_t legs = 0, legs_done = 0, stations = 0, stucks = 0, range_stops = 0, plans = 0;
  std::uint64_t range_stops_camera = 0, camera_blind_legs = 0, camera_nofloor_stops = 0;  // (range_stops is the total)
  // rover-bot#159: camera marks lifted by frames that followed the floor through them, no-floor faces remembered, and those the run started with.
  std::uint64_t marks_lifted = 0, faces_marked = 0, faces_carried = 0;
  // The tilt backstop and the push stop (explorer.hpp, tilt_watch.hpp): trips of the IMU's tilt watch during the run, the legs and pivots they stopped,
  // the harder second back-offs, and the legs the push stop ended. (A STUCK is `stucks`: these are counted apart.)
  std::uint64_t tilt_trips = 0, tilt_stops = 0, tilt_retries = 0, stall_stops = 0;
  std::uint64_t contact_strong = 0, contact_turned = 0, contact_pinned = 0;  // after a contact stop's back-off that did not free the rover (explorer.hpp contact_*)
  const char* range_sensor = "sonar";
  // Where next, and who said (rover-bot#148): the run's director and rank, the decisions made, by ChoiceSource (index 1 on-board, 2 director,
  // 3 late, 4 invalid, 5 none heard), those the director answered differently from the rule's own pick, and the seconds the rover stood waiting.
  const char* director = "onboard";
  const char* rank = "nearest";
  std::uint64_t decisions = 0, decisions_asked = 0, choice_by[6] = {0, 0, 0, 0, 0, 0}, director_differed = 0;
  double wait_sum_s = 0, wait_max_s = 0;
  // Going to a pose and going home (rover-bot#149): written to run.txt as home_run_* only when the run went to a place or home.
  const char* mode = "explore";  // "explore", "goto" or "home" (a run with return_home is "explore" with home_runs 1)
  bool went_home = false, home_seen = false, home_parked = false;
  std::uint64_t goto_plans = 0, goto_legs = 0, goto_no_way = 0, home_approach_legs = 0, home_near_looks = 0, home_search_pivots = 0, home_sightings = 0,
                home_sightings_dropped = 0, home_replans_after_fix = 0, home_final_legs = 0, home_feet_exempt = 0, home_stage_fallbacks = 0,
                home_not_seen = 0, home_park_pivots = 0, home_scale_stretches = 0, home_servo_updates = 0;
  // The retrace (docs/2026-12-12-go-home-retrace.md): legs along the driven path, runs that fell back to the planner, whether the staging pose was a point of it
  std::uint64_t home_retrace_legs = 0, home_retrace_fallbacks = 0, home_retrace_bounds_ignored = 0, home_retrace_nofloor_frames = 0;
  bool home_stage_on_path = false;
  double home_retrace_path_m = 0;
  double home_approach_s = 0, home_search_s = 0, home_final_s = 0, home_park_err_m = 0, home_stage_bearing_deg = 0;
  double home_scale = 1.0, home_leg_scale = 1.0;  // the pose's scale from the fixes of the run, and of the final leg (docs/2026-12-11-park-error.md)
  // Stalls seen on the final leg (the range not closing as the pose travelled), and at the park the pose's distance from where the leg would end on the marker
  // (docs/2026-12-21-final-leg-stall.md)
  std::uint64_t home_leg_stalls = 0;
  double home_park_off_m = 0;
};

// What else keeps files in a run's directory and counters for its run.txt (the home marker: home_service.hpp), on the map thread like the run itself.
class RunExtras {
 public:
  virtual ~RunExtras() = default;
  // The run's directory (made; "" when the run is not recorded). Returns lines for run.txt (key, value) that say how the extra is set.
  virtual std::vector<std::pair<std::string, std::string>> extras_begin(const std::string& dir) = 0;
  // The run is over: the counters for run.txt, the files closed.
  virtual std::vector<std::pair<std::string, std::string>> extras_end() = 0;
};

// Several extras as one (the home marker's and the corrector's shadow record): begun and ended together, their lines in the order added. Not owned.
class ExtrasList : public RunExtras {
 public:
  void add(RunExtras* e) {
    if (e != nullptr) list_.push_back(e);
  }
  bool empty() const { return list_.empty(); }
  std::vector<std::pair<std::string, std::string>> extras_begin(const std::string& dir) override {
    std::vector<std::pair<std::string, std::string>> kv;
    for (RunExtras* e : list_) {
      auto k = e->extras_begin(dir);
      kv.insert(kv.end(), k.begin(), k.end());
    }
    return kv;
  }
  std::vector<std::pair<std::string, std::string>> extras_end() override {
    std::vector<std::pair<std::string, std::string>> kv;
    for (RunExtras* e : list_) {
      auto k = e->extras_end();
      kv.insert(kv.end(), k.begin(), k.end());
    }
    return kv;
  }

 private:
  std::vector<RunExtras*> list_;
};

class RunObserver {
 public:
  virtual ~RunObserver() = default;
  // A run begins (the map thread). Returns the directory for the run's own files, such as the trace ("" when the run is not
  // recorded); *note gets the words to add to the answer to the start when it is not (why).
  virtual std::string run_begin(const RunBegin& b, std::string* note) = 0;
  virtual void run_end(const RunEnd& e) = 0;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_RUN_OBSERVER_HPP
