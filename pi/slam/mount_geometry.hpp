// pi/slam/mount_geometry.hpp: the numbers that follow from where the camera and the time-of-flight sensor are on the rover, worked out ONCE at
// configuration from the settings (rover-bot#226, docs/2026-12-14-new-head-geometry.md). The stop rules, the floor layer, the home marker's
// detector and the sensor's stop used to carry them as literals measured on the old mast (lens 165 mm up, 4.7 degrees up at pan 0); on the new pan head
// (lens about 119 mm up and level) every one of them is different. Plain arithmetic, no allocation, no clock.
//
// HOW THEY FOLLOW. Two kinds:
//   * A distance that is a place on the floor in the picture (the blind strip's far edge, the middle of the floor model's learning patch, the lowest row
//     of the sensor's floor band) is COMPUTED: from the camera model at pan 0 (the pinhole, the mount's pitch and the lens's height), the sensor's
//     TofMount.
//   * A number that is that place plus a margin somebody chose (the stop at 0.62 m is the strip's edge 0.565 m and a margin; the staging mark 0.30 m) is
//     written as its old value times (or plus) how far the place moved. Anchored that way, the OLD mast's settings give back exactly the old value
//     (a test says so), and the new head's moves with the picture. A margin is not retuned here; what the benchmarks show broken is retuned after
//     (PR 2 of #226, each behind its own setting).
#ifndef ROVER_SLAM_MOUNT_GEOMETRY_HPP
#define ROVER_SLAM_MOUNT_GEOMETRY_HPP

#include <cmath>

#include "camera_model.hpp"
#include "camera_stop.hpp"
#include "floor_layer.hpp"
#include "home_marker.hpp"
#include "tof_geometry.hpp"
#include "tof_probe.hpp"
#include "tof_stop.hpp"

namespace rover {
namespace slam {

// The old mast's camera (to 2026-12-12; pi/mounts/mast-2026-12-06.conf): the pan axis tilted 2.0 degrees forward and the camera angled on it, 4.7 degrees
// up at pan 0, the lens 50 mm ahead of the axis and 165 mm up.
inline CameraConfig old_mast_camera() {
  CameraConfig c;
  c.height_m = 0.165;
  c.mounted = true;
  c.mount.axis_pitch = deg_to_rad(-2.0);
  c.mount.axis_roll = deg_to_rad(-0.2);
  c.mount.mount_pitch = deg_to_rad(-2.7);
  c.mount.mount_roll = deg_to_rad(2.3);
  c.mount.gain = 1.016;
  c.mount.lens_ahead_m = 0.05;
  c.mount.pivot_height_m = 0.165;
  return c;
}
// ... and the sensor's place it had in the code (no sensor was fitted: these were TofMount's defaults).
inline TofMount old_mast_tof() {
  TofMount m;
  m.height_m = 0.165;
  m.ahead_m = 0.055;
  m.left_m = 0.0;
  return m;
}

struct MountGeometry {
  // ---- one mount's own numbers (pan 0, the centre column) ----
  double lens_height_m = 0;     // the lens above the floor
  double pitch_down_deg = 0;    // the optical axis below the horizontal (negative: up)
  double half_field_deg = 0;    // half the picture's height as an angle
  double horizon_row = 0;       // the row of the horizon in the half-size picture
  double blind_far_m = 0;       // the floor under the picture's bottom row, from the lens: the blind strip is nearer
  double patch_mid_m = 0;       // the middle of the floor model's learning patch (patch_rows cell rows from the bottom), from the lens
  double m_per_px_1m = 0;       // metres of floor one row of the half-size picture stands for at 1 m (the distance's resolution)
  // ---- the old mast's, the anchors ----
  double old_height_m = 0, old_blind_far_m = 0, old_patch_mid_m = 0;

  // The numbers of a camera; w x h is the picture the front end is given (324 x 243).
  static MountGeometry of(const CameraConfig& c, int w, int h, int patch_rows = 16, int cell_h = 2) {
    MountGeometry g;
    const CameraModel m(c, w, h);
    double x = 0, y = 0;
    g.lens_height_m = c.mounted ? c.mount.pivot_height_m : c.height_m;
    const double tilt = c.mounted ? camera_attitude(c.mount, 0.0).pitch_down : deg_to_rad(c.tilt_deg);
    g.pitch_down_deg = rad_to_deg(tilt);
    g.half_field_deg = rad_to_deg(std::atan(0.5 * static_cast<double>(h) / m.focal()));
    g.horizon_row = m.horizon_row();
    if (m.pixel_to_floor(m.cx(), static_cast<double>(h), &x, &y, 1e6)) g.blind_far_m = x;
    // the patch: patch_rows cell rows from the bottom; its middle is the mean of the nearest edge and the far edge of the last row
    double xa = 0, xb = 0;
    if (m.pixel_to_floor(m.cx(), static_cast<double>(h), &xa, &y, 1e6) &&
        m.pixel_to_floor(m.cx(), static_cast<double>(h - cell_h * patch_rows), &xb, &y, 1e6))
      g.patch_mid_m = 0.5 * (xa + xb);
    // one row at 1 m: the row whose floor point is 1 m out, and the next one up
    double v1 = 0, u1 = 0;
    if (m.floor_to_pixel(1.0, 0.0, &u1, &v1) && m.pixel_to_floor(m.cx(), v1 - 1.0, &xb, &y, 1e6) && m.pixel_to_floor(m.cx(), v1, &xa, &y, 1e6)) g.m_per_px_1m = xb - xa;
    return g;
  }

  // The camera's numbers with the old mast's as the anchors.
  static MountGeometry from(const CameraConfig& c, int w, int h, int patch_rows = 16, int cell_h = 2) {
    MountGeometry g = of(c, w, h, patch_rows, cell_h);
    const MountGeometry o = of(old_mast_camera(), w, h, patch_rows, cell_h);
    g.old_height_m = o.lens_height_m;
    g.old_blind_far_m = o.blind_far_m;
    g.old_patch_mid_m = o.patch_mid_m;
    return g;
  }

  // How far the blind strip's edge moved, new over old (1 for the old mast).
  double strip_scale() const { return old_blind_far_m > 0 ? blind_far_m / old_blind_far_m : 1.0; }
  // How much worse a tilt error moves a floor point at the same distance: sigma = x^2 eps / h (1 for the old mast).
  double error_scale() const { return lens_height_m > 0 ? old_height_m / lens_height_m : 1.0; }

  // ---- what follows (the old values are the literals these replaced) ----
  // The far camera rule's stop: the strip's edge and a margin (0.62 m with the strip at 0.565).
  double stop_m() const { return 0.62 * strip_scale(); }
  // A remembered foot at least this far from the lens is in the camera's view again (0.60).
  double see_near_m() const { return 0.60 * strip_scale(); }
  // Where a no-floor stop is marked, inside the strip (0.30 m from the lens).
  double nofloor_mark_m() const { return 0.30 * strip_scale(); }
  // The last stretch of a go-home leg is driven on odometry alone: the camera cannot see the floor nearer than the strip (0.60).
  double home_blind_m() const { return 0.60 * strip_scale(); }
  // The home marker's detector looks at the floor from this far from the pivot (0.5; its bottom row is the strip's edge).
  double home_min_range_m() const { return 0.5 * strip_scale(); }
  // ... to this far: where a 2 cm tape line is as many rows thick as it was at 1.3 m (a row of floor is x^2 / (f h) metres: the range goes with the root of the height).
  double home_max_range_m() const { return 1.3 * std::sqrt(lens_height_m / old_height_m); }
  // ---- Go home's distances (rover-bot#226, #149). Chosen on the old mast against ITS detector window (0.50 to 1.30 m from the pivot); on a lower lens the
  // window is nearer (new head: 0.26 to 1.08 m), so each is written as its old value moved with the window: ----
  // How far the window's far end moved, new over old (1 for the old mast): what is "seen from here" is this much nearer.
  double home_range_ratio() const { return home_max_range_m() / 1.3; }
  // The staging pose: the triangle's centroid this far from the pivot, in the middle of the window as the old mast's 0.85 m was (the whole triangle,
  // 0.09 m nearer to 0.17 m farther than its centroid, inside it): the old value moved by the mean of the two ends' moves (new head 0.62 m).
  double home_stage_m() const { return 0.85 + 0.5 * ((home_min_range_m() - 0.5) + (home_max_range_m() - 1.3)); }
  // The settings' bounds round it (0.75 to 0.90 against 0.85).
  double home_stage_min_m() const { return home_stage_m() - 0.10; }
  double home_stage_max_m() const { return home_stage_m() + 0.05; }
  // A glimpse of the triangle farther than this is driven nearer to before the stare (ExploreConfig::home_glimpse_near_m). A mount whose window is the old
  // mast's or longer keeps the stare where it stands (0: five of five seen from it); a shorter window (the new head: finds come about once a second at 0.9 to
  // 1.1 m, the stare wants 2.7) goes to the staging distance when the glimpse is more than a quarter of a metre beyond it.
  double home_glimpse_near_m() const { return home_range_ratio() < 0.999 ? home_stage_m() + 0.25 : 0.0; }
  // The driven path's staging point lies between these from the marker (0.62 and 1.30 m on the old mast: the detector's window, 0.12 m in at the near end for
  // the triangle's near edge).
  double home_retrace_min_m() const { return home_min_range_m() + 0.12; }
  double home_retrace_max_m() const { return home_max_range_m(); }
  // A sighting farther than this from the rover is first driven nearer to the staging pose (1.05 m: where the old mast's window is 0.8 gone).
  double home_final_max_m() const { return 1.05 * home_range_ratio(); }
  // Within this of the origin the tape is in the picture whatever the leg is (1.30 m: the detector's far end, 1.10 m for the final leg's own), and the length of
  // a leg there taken as clear (0.80 m).
  double home_nofloor_near_m() const { return home_max_range_m(); }
  double home_nofloor_exempt_m() const { return 1.10 * home_range_ratio(); }
  double home_near_cert_m() const { return 0.80 * home_range_ratio(); }
  // The learning patch has been driven over when the rover is this far ahead of the snapshot (0.55 m: the patch's middle 0.6 m away less the body's reach,
  // the margin the same): moves with the patch's middle.
  double drive_along_m() const { return 0.55 + (patch_mid_m - old_patch_mid_m); }
};

// What follows from the sensor's mount (the camera's rules stay as they are).
struct TofDerived {
  TofFloorBand band;          // where the lowest row sees the floor, from the sensor
  double drop_stop_m = 0.45;  // a drop in the corridor stops the rover nearer than this plus the run-on: the band's far end less a centimetre
  static TofDerived from(const TofMount& m, int side = 8) {
    TofDerived d;
    d.band = tof_floor_band(m, side);
    const TofFloorBand o = tof_floor_band(old_mast_tof(), side);
    d.drop_stop_m = 0.45 + (d.band.hi_m - o.hi_m);
    return d;
  }
};

// ---- the settings of the parts, made to follow (called once, when roverslam is configured; the structs' own defaults are the old mast's literals) ----
inline void follow_mount(const MountGeometry& g, CameraStopConfig* c) {
  c->stop_m = g.stop_m();
  c->see_near_m = g.see_near_m();
  c->nofloor_mark_m = g.nofloor_mark_m();
}
inline void follow_mount(const MountGeometry& g, FloorConfig* f) {
  f->drive_along_m = g.drive_along_m();
  f->lens_height_m = g.lens_height_m;
}
inline void follow_mount(const MountGeometry& g, HomeMarkerParams* p) {
  p->min_range_m = g.home_min_range_m();
  p->max_range_m = g.home_max_range_m();
}
// The sensor's stop: where the lowest row sees the floor decides the drop's distance; the sensor's place along the body is the pan axis's (the camera's
// place less the lens's reach) and the sensor's own reach. cam_ahead_m: slam_cam_ahead_mm; lens_ahead_m: slam_mount_lens_ahead_mm; tof_ahead_m: the sensor's.
inline void follow_mount(const TofDerived& d, double cam_ahead_m, double lens_ahead_m, double tof_ahead_m, TofStopConfig* s) {
  s->drop_stop_m = d.drop_stop_m;
  s->sensor_ahead_m = (cam_ahead_m - lens_ahead_m) + tof_ahead_m;
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_MOUNT_GEOMETRY_HPP
