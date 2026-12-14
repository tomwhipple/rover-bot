// pi/slam/tof_probe.hpp: the time-of-flight sensor's half of the creeping probe's trigger (rover-bot#123 Next 1, docs/2026-12-14-probe-tof.md).
//
// The camera's half (seam_probe.hpp) says "unknown, floor-like" across the corridor, three frames in a row; measured on the real stops of 2026-12-11 it
// cannot tell the hallway's carpet from a real obstacle (docs/2026-12-14-probe-trigger.md). What separates them is height: a carpet's edge has none
// worth the name, a bin, a panel or the desk's foot has. With slam_range_sensor = tof the probe may begin only when the sensor's zones over the
// corridor show NOTHING STANDING in the probe's reach. Without the sensor nothing here is asked and the probe is what it was.
//
// WHAT "STANDING" IS, from the sensor's geometry (tof_geometry.hpp; 8 x 8, 45 degrees: 5.625 a zone). The numbers in this comment are for the OLD MAST's place
// (0.165 m above the floor, level); the new head's (0.114 m up, 23 mm ahead of the pan axis and 21 mm to its left; rover-bot#226) put the lowest row on the floor
// at 0.275 to 0.319 m and call a board standing from 1.0 cm: docs/2026-12-14-new-head-geometry.md, test_explorer_camera.cpp probe_tof_new_head_test.
//   A zone says "obstacle" when its range is shorter than the floor's by more than the floor's tolerance (3 sigma of the range and of 1 degree of
//   pitch), and the return is below 0.30 m (higher is overhead: a desk's top). The lowest row (centre 19.7 degrees down) meets the floor 0.46 m out
//   (slant 0.49 m, tolerance about 0.08 m); its cone's lower edge (22.5 degrees down) from 0.40 m. So:
//     * at the lowest row's floor point, a thing is "standing" when it is about tolerance * sin(19.7 deg), 2.7 cm, or taller (lower is "floor"),
//       by the centre ray; the zone is a cone and its lower rays meet a board's face nearer than the floor, so on the tests' model of the zone
//       (tof_world.hpp, the twin's rule) a board 1.5 cm high across the corridor is already called standing on the approach, 1 cm is not
//       (test_explorer_camera.cpp probe_tof_rule_test). The real part's answer for a low edge is bench item 2 of docs/2026-12-09-tof-slam-side.md;
//     * nearer than 0.40 m the cone does not reach the floor: a thing at horizontal distance d is in view only above 0.165 - 0.414 d
//       (8 cm at 0.20 m, 12 cm at 0.11 m, where the sensor is when a camera stop rests the body at the seam);
//     * farther, the rows above see the floor at 0.66 m (row 6) and 1.12 m (row 5): a thing between the rows' floor points is in view above the
//       next row's ray (0.165 - 0.25 d for row 6).
//   One frame therefore cannot vouch for the floor at the seam once the rover has stopped near it. The leg's own frames can: as the body drove up,
//   every piece of the corridor passed through the lowest row's floor band (0.40 to 0.46 m from the sensor, 1.3 cm of travel a frame at 0.2 m/s
//   and 15 Hz), where 1.5 to 2.7 cm is enough to be seen.
//
// THE TEST (begin_probe, explorer.hpp), in the leg's along coordinates (the axle's progress; a ground point g is g - along ahead of the axle):
//   (1) a fresh frame (tof_usable: placed, not blinded, no older than fresh_s);
//   (2) no frame of this leg saw anything standing, or a drop, in the corridor nearer than the probe's reach: the body's front at the probe's end
//       plus the rest gap;
//   (3) the near part, from the camera's foot less its 0.10 m error up to where the newest frame's lowest row begins to see the floor, was swept
//       by the lowest row's floor band, frame after frame with no gap: nothing 1.5 to 2.7 cm tall stands there;
//   (4) the far part, from there to the reach, is certified by the newest frame: the corridor's central columns saw the floor where it should be
//       (TofRangeIn::clear_to_m) at least that far. A silent zone (a black bin, glass, sun) certifies nothing beyond 0.30 m, so a thing the sensor
//       cannot see does not pass as "nothing standing".
//   While the probe creeps the sensor keeps looking (tof_probe_halts): a standing return in the corridor nearer than the reach that is left, or no
//   fresh frame, ends it as the sensor's stop (backed off and marked); the creep itself sweeps the far part through the lowest row.
//   Frames from before the leg (the station's sweep) are not used: a leg that starts nearer than 0.40 m from the sensor to the foot has no sweep of
//   it, and is refused.
#ifndef ROVER_SLAM_TOF_PROBE_HPP
#define ROVER_SLAM_TOF_PROBE_HPP

#include <algorithm>
#include <cmath>

#include "tof_geometry.hpp"
#include "tof_map.hpp"

namespace rover {
namespace slam {

// Where the lowest row of zones looks at the floor (horizontal, from the sensor): from its cone's lower edge to its centre ray, at pan 0.
struct TofFloorBand {
  double lo_m = 0.40;  // the cone's lower edge meets the floor (8 x 8, 0.165 m, level: 0.398 m)
  double hi_m = 0.46;  // the centre ray meets the floor (0.461 m)
};

inline TofFloorBand tof_floor_band(const TofMount& m, int side) {
  const TofGeometry g(m, side);
  const int bottom = g.side() - 1, mid = g.side() / 2;
  TofFloorBand b;
  const TofZone& z = g.zone(bottom, mid);
  const double edge = -static_cast<double>(z.el) + g.zone_half_rad();  // the cone's lower edge, depression
  b.lo_m = edge > 1e-3 ? m.height_m / std::tan(edge) : 1e9;
  b.hi_m = g.floor_horiz_m(bottom, mid, 4.0);
  if (!(b.hi_m > 0)) b.hi_m = 1e9;
  if (b.lo_m > b.hi_m) b.lo_m = b.hi_m;
  return b;
}

// What the leg's frames said about the ground ahead, in the leg's along coordinates (see the top).
struct TofProbeSight {
  double standing_g = 1e9;              // the nearest ground where a frame saw something standing, or a drop, in the corridor
  double swept_from = 1e9, swept_to = -1e9;  // ground swept by the lowest row's floor band, with no gap
  int frames = 0;                       // placed frames of the leg

  void reset() { *this = TofProbeSight(); }
  // The origin moves to `along` (a leg carried on from where the rover is: explorer.hpp try_roll).
  void shift(double along) {
    if (standing_g < 1e8) standing_g -= along;
    if (swept_to > swept_from) {
      swept_from -= along;
      swept_to -= along;
    }
  }
  // One frame, made when the sensor was at `sensor_g` along the line. `gap_m`: what counts as no gap between two bands.
  void add(const TofRangeIn& in, double sensor_g, const TofFloorBand& band, double gap_m = 0.02) {
    if (!in.answered) return;
    ++frames;
    if (in.obstacle) standing_g = std::min(standing_g, sensor_g + in.range_m);
    // the lowest row saw the floor where it should be: the frame's floor reaches past the band and nothing stands in front of it
    const bool floor_seen = !in.obstacle ? in.clear_to_m >= band.hi_m : in.range_m >= band.hi_m && in.clear_to_m >= band.hi_m;
    if (!floor_seen) return;
    const double lo = sensor_g + band.lo_m, hi = sensor_g + band.hi_m;
    if (swept_to > swept_from && lo <= swept_to + gap_m && hi >= swept_from - gap_m) {
      swept_from = std::min(swept_from, lo);
      swept_to = std::max(swept_to, hi);
    } else {
      swept_from = lo;
      swept_to = hi;
    }
  }
};

enum class TofProbeVerdict { kClear = 0, kNoFrame, kStanding, kNotSwept, kNotCertified };

inline const char* tof_probe_verdict_name(TofProbeVerdict v) {
  switch (v) {
    case TofProbeVerdict::kClear: return "nothing standing";
    case TofProbeVerdict::kNoFrame: return "no fresh frame";
    case TofProbeVerdict::kStanding: return "something standing in the way";
    case TofProbeVerdict::kNotSwept: return "the floor at the seam was not looked at from far enough";
    case TofProbeVerdict::kNotCertified: return "the floor beyond is not certified (silent or short)";
  }
  return "?";
}

// The test at the probe's start (see the top). `fresh`: the newest frame is usable (tof_usable). `latest`: it. `sensor_g`: where the sensor is
// now; `need_from_g`: the camera's foot less its error (the near part's start); `reach_g`: the probe's end, the body's front plus the rest gap.
inline TofProbeVerdict tof_probe_check(const TofProbeSight& s, bool fresh, const TofRangeIn& latest, double sensor_g, double need_from_g, double reach_g,
                                       const TofFloorBand& band) {
  if (!fresh || !latest.answered) return TofProbeVerdict::kNoFrame;
  if (s.standing_g < reach_g) return TofProbeVerdict::kStanding;
  if (latest.obstacle && sensor_g + latest.range_m < reach_g) return TofProbeVerdict::kStanding;
  const double far_from = sensor_g + band.lo_m;  // nearer than this the newest frame does not see the floor
  const double near_to = std::min(far_from, reach_g);
  if (need_from_g < near_to && !(s.swept_to > s.swept_from && s.swept_from <= need_from_g && s.swept_to >= near_to)) return TofProbeVerdict::kNotSwept;
  if (reach_g > far_from && latest.clear_to_m < reach_g - sensor_g) return TofProbeVerdict::kNotCertified;
  return TofProbeVerdict::kClear;
}

// While the probe creeps: true when it must end (a standing return or a drop in the corridor nearer than the reach that is left, or no fresh frame).
inline bool tof_probe_halts(bool fresh, const TofRangeIn& latest, double sensor_g, double reach_g) {
  if (!fresh || !latest.answered) return true;
  return latest.obstacle && sensor_g + latest.range_m < reach_g;
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_TOF_PROBE_HPP
