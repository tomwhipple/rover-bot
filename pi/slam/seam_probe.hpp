// pi/slam/seam_probe.hpp: whether a floor end that stopped a leg is worth a creeping probe (rover-bot#123, docs/2026-12-10-seam-probe.md,
// docs/2026-12-14-probe-trigger.md).
//
// THE ASSUMPTION. A probe drives the rover, slowly, onto floor the camera has refused. That is safe only where no drop can be reached, which the owner
// states for this house ("the rover cannot reach any stairs"); a camera cannot verify it. It is off by default (slam_floor_seam = cross turns it on).
//
// WHAT IT IS. The floor model's own answer, "unknown, floor-like" (model v2, FloorColumns::soft: docs/2026-12-11-floor-model.md), on a floor end that
//   (a) spans the body's corridor: every band in the corridor is a foot (none is clear) and there are at least wide_bands of them. A seam or a
//       lighting change is wide; a chair leg or a cable is a band or two with clear floor beside it;
//   (b) is soft on every one of those feet;
//   (c) has held (a) and (b) on each of the last `frames` frames with a foot in the corridor (the explorer counts them: explorer.hpp on_camera_range).
// Under model v1 there is no soft state, so nothing qualifies: the v1 rule (wide, nothing upright, textured above) qualified 21 % of the corridor-foot
// frames on the real recordings and 4 of 70 stops at real obstacles, and is gone (it stays in the seam log as a column, for comparison only).
// MEASURED (docs/2026-12-14-probe-trigger.md): no share of soft bands separates the hallway's carpet from a real obstacle on the labelled stops of
// 2026-12-11, so this is not a seam test; the time-of-flight sensor's "nothing standing there" is the one that would make `cross` safe (#123 Next):
// with ExploreConfig::tof_range it is asked as well (tof_probe.hpp, docs/2026-12-14-probe-tof.md), and without the sensor the probe is this alone.
// Everything else (not a place already probed, not toward a remembered foot or an off-limits area, the budget) is the explorer's.
#ifndef ROVER_SLAM_SEAM_PROBE_HPP
#define ROVER_SLAM_SEAM_PROBE_HPP

#include "camera_range.hpp"

namespace rover {
namespace slam {

struct SeamProbeParams {
  bool enabled = false;       // slam_floor_seam = cross
  int wide_bands = 6;         // (a) at least this many feet in the corridor, and no clear band in it
  int frames = 3;             // (c) on each of the last this many frames with a foot in the corridor, none older than qual_age_s
  double len_m = 0.40;        // the probe goes this far from where the leg was stopped
  double mps = 0.05;          // at this speed: the lowest that moves a rover on this carpet (4 to 6 cm/s)
  double qual_age_s = 1.5;   // the last frame with a foot in the corridor must be no older than this at the stop
  double place_r_m = 0.30;    // one probe per place: within this of an earlier probe's start there is none
  int max_probes = 12;        // in a run
  double still_s = 2.0;       // motion that began and has not advanced 1 cm for this long (the wheels driven) is contact
};

// True when one frame passes (a) and (b). `in` is a frame with a foot in the corridor.
inline bool seam_probe_qualifies(const SeamProbeParams& p, const CameraRangeIn& in) {
  return in.foot && in.bands_clear == 0 && in.bands_foot >= p.wide_bands && in.foot_soft_bands >= in.bands_foot;
}

// The rule the probe used under model v1 until 2026-12-14 (wide, at most 20 % of the feet with upright detail above, at least 70 % textured above).
// Not a trigger any more: the seam log keeps it as a column so the old figures can be compared.
inline bool seam_probe_v1_rule(const CameraRangeIn& in) {
  if (!in.foot || in.bands_clear > 0 || in.bands_foot < 6) return false;
  return in.foot_up_bands * 100 <= 20 * in.bands_foot && in.foot_tex_bands * 100 >= 70 * in.bands_foot;
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_SEAM_PROBE_HPP
