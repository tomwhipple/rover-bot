// pi/slam/home_sighting.hpp: what the home marker's finds agree on, as the explorer's go-home wants it (rover-bot#149, docs/2026-12-10-go-home.md).
//
// The fixer (home_fix.hpp) turns finds into a pose fix when the rover stands and the finds agree and the fix is inside its gate. Going home needs
// the AGREEMENT alone, whether or not a fix follows: a cluster of finds that agree with each other says where the triangle is, in the map frame of the
// moment, even when the pose has drifted so far that the fix is refused by the gate, or is a shadow (watch), or is too small to move the pose. It is
// made on rs-map by the fixer and reaches the explorer on the same thread (ExploreService::on_home_sighting): plain data, no allocation.
#ifndef ROVER_SLAM_HOME_SIGHTING_HPP
#define ROVER_SLAM_HOME_SIGHTING_HPP

#include <cstdint>

namespace rover {
namespace slam {

struct HomeSighting {
  bool valid = false;
  std::int64_t t_ns = 0;    // the newest agreeing find's frame (boot clock)
  double x = 0, y = 0;      // the triangle's centroid, in the map frame as it was at that frame
  double sigma_m = 0;       // the place's sigma: the weights' or the scatter's, whichever is larger, and the floor (home_fix.hpp)
  double spread_m = 0;      // the rms distance of the agreeing finds from their mean
  int n = 0;                // finds that agree
  bool point_known = false;  // at least K of them read the point and the reads agree
  double point_dir = 0;     // the point's direction in the map frame, radians (0 when the map frame is the home frame and the pose has no error in heading)
  double point_sigma = 0;   // radians
  double fwd_m = 0, left_m = 0;  // a glimpse only: the find's vector from the rover (its axle) in the rover's frame at the frame (the final leg's marker range)
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_HOME_SIGHTING_HPP
