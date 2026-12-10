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
  std::uint64_t request_id = 0;
  std::string requester;
  bool has_box_asked = false;  // what the command asked for (0 = the default of each)
  float box_asked[4] = {0, 0, 0, 0}, time_asked_s = 0, speed_asked_mps = 0;
  double box[4] = {0, 0, 0, 0}, time_limit_s = 0, cruise_mps = 0, creep_mps = 0;  // what is in force
  const char* range_sensor = "sonar";  // what stops the run: "sonar", or "camera" (slam_range_sensor = none)
};

struct RunEnd {
  std::int64_t boot_ns = 0;
  std::uint32_t end = 0;  // map_wire::kEnd*
  std::string end_name, text;
  double elapsed_s = 0, path_m = 0;
  std::uint64_t legs = 0, legs_done = 0, stations = 0, stucks = 0, range_stops = 0, plans = 0;
  std::uint64_t range_stops_camera = 0, camera_blind_legs = 0, camera_nofloor_stops = 0;  // (range_stops is the total)
  const char* range_sensor = "sonar";
  // Where next, and who said (rover-bot#148): the run's director and rank, the decisions made, by ChoiceSource (index 1 on-board, 2 director,
  // 3 late, 4 invalid, 5 none heard), those the director answered differently from the rule's own pick, and the seconds the rover stood waiting.
  const char* director = "onboard";
  const char* rank = "nearest";
  std::uint64_t decisions = 0, decisions_asked = 0, choice_by[6] = {0, 0, 0, 0, 0, 0}, director_differed = 0;
  double wait_sum_s = 0, wait_max_s = 0;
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
