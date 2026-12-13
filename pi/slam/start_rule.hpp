// pi/slam/start_rule.hpp: what a start under `slam_map_start = verified` does with the newest saved map (docs/slam.md, "The start rule";
// rover-bot#46, rover-bot#198). Pure: main.cpp gathers the facts (the newest revision's manifest, its rest record, the home marker's mode),
// this decides, and the keeper (station_keeper.hpp) and the home service (home_service.hpp) run the checks it arms.
//
//   the newest revision was saved ...         rest record for it   the map began on the marker   what the start does
//   at a clean shutdown                       yes                  (either)                      continue provisionally; the view check decides
//   NOT cleanly (a power cut, a kill)         yes                  (either)                      the same, with the saved pose's sd raised (kCutSd*)
//   (either)                                  no                   yes, home fix on              continue provisionally; only the marker decides
//   at a clean shutdown                       no                   no                            NEW map: "cannot be checked against the rover's view"
//   NOT cleanly                               no                   no                            NEW map, and which check could not be made
//
// On a map that began on the home marker, with the home fix on, the marker is a check of its own at every such start: found in the first
// kHomeStartWindowS seconds (agreeing finds that read the point: home_fix.hpp's start window), it places the rover on the map whatever the saved
// pose was, and a view that differs waits for that window before it ends the map. The rover parked ON the triangle does not see it (the camera is
// blind nearer than about 0.55 m): that case is the view check's, against the rest record that the end of the run left (station_keeper.hpp, the
// settle save).
#ifndef ROVER_SLAM_START_RULE_HPP
#define ROVER_SLAM_START_RULE_HPP

#include <string>

namespace rover {
namespace slam {

// The saved pose's uncertainty after a start that was not a clean shutdown, added to the filter's (FrameOrigin::sd_*): the rover may have been
// nudged or moved while it was off. The view check's tight bound (rest_check.hpp: the Pi was rebooted, roverd's evidence is gone) already holds the
// move to a few centimetres and 0.8 degree when it agrees; these are a margin over that, not a guess at a carried rover.
constexpr double kCutSdPosM = 0.10;
constexpr double kCutSdHeadingRad = 3.0 * 3.14159265358979323846 / 180.0;
// How long, from the first pose, the home marker may place the rover at a start (and a differing view waits for it).
constexpr double kHomeStartWindowS = 20.0;

struct StartFacts {
  std::string map_id;
  bool clean = false;        // the newest revision was saved at a clean shutdown (its manifest's `clean 1`)
  bool have_rest = false;    // a whole rest record for that revision (rest_check.hpp load_rest_record)
  std::string rest_why;      // why there is none
  bool home_map = false;     // the map began on the home marker (its manifest's `home 1`)
  bool home_fix_on = false;  // this start runs the marker's detector and applies its fixes (slam_home_marker = fix)
};

struct StartPlan {
  bool go_on = false;        // continue the map provisionally (MAP_UNVERIFIED) while the checks run; false: a NEW map
  bool rest_check = false;   // the first frame at rest against the rest record
  bool home_check = false;   // the home marker's start window
  bool after_cut = false;    // the map was not closed cleanly
  double sd_pos_m = 0, sd_heading_rad = 0;  // added to the saved pose's covariance
  std::string why_new;       // !go_on: why the start is a new map (the log, start-status.txt, MapStatus)
  std::string checks;        // go_on: what will decide, in words
};

inline StartPlan plan_verified_start(const StartFacts& f) {
  StartPlan p;
  p.after_cut = !f.clean;
  p.rest_check = f.have_rest;
  p.home_check = f.home_map && f.home_fix_on;
  if (p.after_cut) {
    p.sd_pos_m = kCutSdPosM;
    p.sd_heading_rad = kCutSdHeadingRad;
  }
  p.go_on = p.rest_check || p.home_check;
  if (p.go_on) {
    if (p.rest_check && p.home_check) p.checks = "the view at rest against the saved one, or the home marker found in the first seconds";
    else if (p.rest_check) p.checks = "the view at rest against the saved one";
    else p.checks = "the home marker found in the first seconds (no saved view to compare: " + f.rest_why + ")";
    return p;
  }
  // Nothing can check it: a new map, and which check could not be made.
  const std::string marker = !f.home_map ? "it was not begun on the home marker" : "the home marker's fix is off (slam_home_marker is not fix)";
  if (f.clean) {
    p.why_new = "map " + f.map_id + " cannot be checked against the rover's view: " + f.rest_why;  // (the words of before rover-bot#198)
  } else {
    p.why_new = "the newest saved map " + f.map_id + " was not closed cleanly (a power cut or a kill) and nothing can check where the rover is: no saved view for its newest revision (" +
                f.rest_why + "), and " + marker;
  }
  return p;
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_START_RULE_HPP
