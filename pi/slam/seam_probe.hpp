// pi/slam/seam_probe.hpp: whether a floor end that stopped a leg is worth a creeping probe (rover-bot#123, docs/2026-12-10-floor-seam.md).
//
// THE ASSUMPTION. A probe drives the rover, slowly, onto floor the camera has refused. That is safe only where no drop can be reached, which the owner
// states for this house ("the rover cannot reach any stairs"); a camera cannot verify it. It is off by default (slam_floor_seam = cross turns it on).
//
// WHAT IT IS. Not the seam classifier (that flickers: docs/2026-12-10-floor-seam.md). The stop itself: a floor end that
//   (a) spans the body's corridor: every band in the corridor is a foot (none is clear) and there are at least wide_bands of them. A seam or a
//       lighting change is wide; a chair leg or a cable is a band or two with clear floor beside it;
//   (b) has no strong vertical structure above it near the corridor: at most up_pct percent of the corridor's feet have upright detail above
//       them (FloorLayer: foot_up). A bin's face, a door panel, a laundry pile have it; a carpet beyond a line does not.
// Everything else (not a place already probed, not toward a remembered foot or an off-limits area, the budget) is the explorer's.
// This function is the one place a better test (the floor model's coming state "unknown, floor-like") replaces (a) and (b); the probe does not read
// anything else of the frame.
#ifndef ROVER_SLAM_SEAM_PROBE_HPP
#define ROVER_SLAM_SEAM_PROBE_HPP

#include "camera_range.hpp"

namespace rover {
namespace slam {

struct SeamProbeParams {
  bool enabled = false;       // slam_floor_seam = cross
  bool floor_v2 = false;      // slam_floor_model = v2: the trigger is the floor model's soft state (below), not the v1 rule
  int wide_bands = 6;         // (a) at least this many feet in the corridor, and no clear band in it
  int up_pct = 20;            // (b) at most this share of them with upright detail above
  int tex_pct = 70;           // (c) at least this share with textured ground above (a plain wall's paint is not a floor to creep onto)
  double len_m = 0.40;        // the probe goes this far from where the leg was stopped
  double mps = 0.05;          // at this speed: the lowest that moves a rover on this carpet (4 to 6 cm/s)
  double qual_age_s = 1.5;   // the last frame with a foot in the corridor must be no older than this at the stop
  double place_r_m = 0.30;    // one probe per place: within this of an earlier probe's start there is none
  int max_probes = 12;        // in a run
  double still_s = 2.0;       // motion that began and has not advanced 1 cm for this long (the wheels driven) is contact
};

// True when the frame's corridor passes (a) and (b). `in` is a frame with a foot in the corridor.
inline bool seam_probe_qualifies(const SeamProbeParams& p, const CameraRangeIn& in) {
  if (!in.foot || in.bands_clear > 0 || in.bands_foot < p.wide_bands) return false;
  // Floor model v2 (slam_floor_model = v2, docs/2026-12-11-floor-model.md): the floor model's own state "unknown, floor-like" on every foot band
  // across the corridor, and nothing else (the width test above is kept). Under v1 the rule below.
  if (p.floor_v2) return in.foot_soft_bands >= in.bands_foot;
  return in.foot_up_bands * 100 <= p.up_pct * in.bands_foot && in.foot_tex_bands * 100 >= p.tex_pct * in.bands_foot;
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_SEAM_PROBE_HPP
