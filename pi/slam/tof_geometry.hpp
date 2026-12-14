// pi/slam/tof_geometry.hpp: the geometry of the time-of-flight sensor on the pan head (rover-bot#143, docs/2026-12-09-tof-slam-side.md): each
// zone's ray in the head's frame, where it meets the floor at the sensor's height, and what a zone's return means for the map:
//   floor     "the floor where it should be": the slant range is the floor's within the tolerance (a clear, flat floor out to there: free, and
//             a cliff or step check, never a wall)
//   obstacle  nearer than the floor, or a level ray's return, no higher than obstacle_z_max_m: something that stands on the floor in the way
//   overhead  a return from higher than the rover's top (a desk's top, a shelf, the ceiling): no evidence about the floor level
//   drop      farther than the floor should be, or below it: the floor ends (a step down, a stair)
//   none      no target in the zone (absorbing, shiny at a slant, farther than the sensor's range in this light): says little, see the mapper
//   bad       a status the sensor itself does not vouch for
//
// THE SENSOR (ST DS14161 rev 12, July 2025, and UM3109 rev 7; the numbers and where each comes from are in the dated record):
//   * detection volume 45 x 45 degrees (65 diagonal), measured on an 88 % target at 1 m, 8 x 8, 14 % sharpener, 15 Hz (table 2): each of the
//     8 zones across is 45 / 8 = 5.625 degrees; the collector's exclusion zone is 57.6 degrees (the corner zones see a little less than their share)
//   * range 2 cm to 4 m; with 8 x 8 at 15 Hz in the dark 4000 mm on an 88 % target, 1300 to 1500 mm minimum on a 17 % one; in 5 kLux (daylight
//     through a window) 1100 mm on 88 % and 700 to 900 mm on 17 % (table 19)
//   * accuracy at 8 x 8 and 15 Hz, 2.7 sigma (so 99.3 % of readings are inside it): +-11 to 14 mm from 20 to 200 mm and +-5 % (+-6 to 8 % in
//     5 kLux on grey) from 200 to 4000 mm (table 20); corner zones up to 4 % worse; "typically an additional 1 to 2 %" for a mounted board
//   * target status 5 is a valid range, 6 and 9 half-confident ("range valid with large pulse, may be a merged target" for 9), 255 no target,
//     the rest below 50 % (UM3109 table 4)
// What the geometry does with the pitch: the sensor's tilt is known to about a degree at best (the head's own rake, the body's pitch on a
// carpet), and the floor's range depends on it as s * cot(depression) per radian: 4.9 % of the range per degree at the lowest row (19.7 degrees
// down, 0.46 m), 12 % at the second row up from it (1.1 m), 35 % at the next (3.4 m). classify() widens the floor's tolerance by that.
#ifndef ROVER_SLAM_TOF_GEOMETRY_HPP
#define ROVER_SLAM_TOF_GEOMETRY_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "tof_frame.hpp"

namespace rover {
namespace slam {

struct TofMount {
  // The defaults are the new pan head's design (docs/pan-head.md, rover-bot#226); roverslam reads the real ones from slam_tof_*_mm and
  // slam_cam_height_mm (slam_config.hpp tof_mount_from). The old mast's place for it was 0.165 m up, 0.055 m ahead (mount_geometry.hpp old_mast_tof()).
  double height_m = 0.114;       // above the floor (the lens's height on the pan head)
  double pitch_deg = 0.0;        // up positive; the mount's pitch at pan 0, level when the head is
  double roll_deg = 0.0;         // left side up positive
  double yaw_deg = 0.0;          // left of the head's pan direction (the camera's axis)
  double ahead_m = 0.023;        // ahead of the head's axis, along the pan direction (the design's 23.2 mm; the real mount is measured)
  double left_m = 0.021;         // to the left of the same (the design's 20.8 mm)
  double fov_deg = 45.0;         // the detection volume, each way
  double pitch_sigma_deg = 1.0;  // the pitch's 1-sigma uncertainty (mount and body), for the floor tolerance
};

// How a zone's return is read.
struct TofRules {
  double floor_max_m = 4.0;        // a floor point farther (slant) than this is not looked for: the sensor does not range that far
  double tol_sigmas = 3.0;         // the floor tolerance, in sigmas of range and pitch together
  double tol_min_m = 0.02;         // never tighter than this (the sensor's 11 to 14 mm near, and a cell)
  double sigma_frac = 0.0185;      // the range's sd as a share of it: +-5 % at 2.7 sigma (table 20)
  double sigma_floor_m = 0.004;    // and its floor: +-11 mm at 2.7 sigma
  double mount_frac = 0.015;       // the extra 1 to 2 % of a mounted board: added in quadrature to the sd
  double obstacle_z_max_m = 0.30;  // a return above this is overhead: the rover is under it (the head's top is 0.257 m up)
  double below_floor_m = 0.03;     // a level ray's return this far below the floor level is a drop
};

enum class TofKind : std::uint8_t { kNone = 0, kBad, kFloor, kObstacle, kOverhead, kDrop };

// What a zone says, in the head's frame at the sensor.
struct TofZoneRead {
  TofKind kind = TofKind::kNone;
  float horiz_m = 0;     // the return's horizontal distance from the sensor (floor: the floor point's; drop: where the floor was expected)
  float height_m = 0;    // the return's height above the floor
  float slant_m = 0;     // the measured range
  float sigma_m = 0;     // the range's sd, the larger of the sensor's own and the spec's
  float weight = 0;      // 1 for status 5, 0.5 for 6 and 9
};

// The zone's fixed numbers, for a frame of `side` x `side`.
struct TofZone {
  float dx = 1, dy = 0, dz = 0;     // the unit ray in the head's frame (x forward, y left, z up), mount included
  float az = 0;                     // its azimuth in the horizontal plane (left positive), rad
  float el = 0;                     // its elevation (up positive), rad
  float horiz = 1;                  // cos(elevation): the horizontal share of a slant range
  float floor_slant = 1e9f;         // where it meets the floor, slant (1e9: it does not, looking level or up)
  float floor_cot = 0;              // cot(depression): the pitch's lever (ds per radian = floor_slant * floor_cot)
};

class TofGeometry {
 public:
  TofGeometry() { set(TofMount(), 8); }
  TofGeometry(const TofMount& m, int side) { set(m, side); }

  void set(const TofMount& m, int side) {
    mount_ = m;
    side_ = side == 4 ? 4 : 8;
    const double deg = 3.14159265358979323846 / 180.0;
    const double pitch_zone = m.fov_deg / side_ * deg;
    const double cr = std::cos(m.roll_deg * deg), sr = std::sin(m.roll_deg * deg);
    const double cp = std::cos(-m.pitch_deg * deg), sp = std::sin(-m.pitch_deg * deg);  // Ry(-pitch): the x axis rises with a positive pitch
    const double cy = std::cos(m.yaw_deg * deg), sy = std::sin(m.yaw_deg * deg);
    for (int i = 0; i < side_; ++i) {
      for (int j = 0; j < side_; ++j) {
        const double az = (0.5 * (side_ - 1) - j) * pitch_zone;  // column 0 is the left one
        const double el = (0.5 * (side_ - 1) - i) * pitch_zone;  // row 0 is the top one
        double x = std::cos(el) * std::cos(az), y = std::cos(el) * std::sin(az), z = std::sin(el);
        // Rx(roll), then Ry(-pitch), then Rz(yaw)
        double y1 = cr * y - sr * z, z1 = sr * y + cr * z;
        double x2 = cp * x + sp * z1, z2 = -sp * x + cp * z1;
        double x3 = cy * x2 - sy * y1, y3 = sy * x2 + cy * y1;
        TofZone& t = zone_[i * side_ + j];
        t.dx = static_cast<float>(x3);
        t.dy = static_cast<float>(y3);
        t.dz = static_cast<float>(z2);
        t.el = static_cast<float>(std::asin(std::max(-1.0, std::min(1.0, z2))));
        t.horiz = static_cast<float>(std::sqrt(std::max(0.0, 1.0 - z2 * z2)));
        t.az = static_cast<float>(std::atan2(y3, x3));
        if (z2 < -1e-3) {
          t.floor_slant = static_cast<float>(m.height_m / -z2);
          t.floor_cot = static_cast<float>(std::sqrt(std::max(0.0, 1.0 - z2 * z2)) / -z2);
        } else {
          t.floor_slant = 1e9f;
          t.floor_cot = 0;
        }
      }
    }
    // a column's azimuth: the mean over its rows (the mapper draws one ray a column)
    for (int j = 0; j < side_; ++j) {
      double a = 0;
      for (int i = 0; i < side_; ++i) a += zone_[i * side_ + j].az;
      col_az_[j] = static_cast<float>(a / side_);
    }
  }

  const TofMount& mount() const { return mount_; }
  int side() const { return side_; }
  const TofZone& zone(int row, int col) const { return zone_[row * side_ + col]; }
  float column_az(int col) const { return col_az_[col]; }
  // Half the width of a zone's cone, rad.
  double zone_half_rad() const { return 0.5 * mount_.fov_deg / side_ * 3.14159265358979323846 / 180.0; }

  // The horizontal distance at which the zone's ray meets the floor (0: it does not within floor_max_m).
  double floor_horiz_m(int row, int col, double floor_max_m) const {
    const TofZone& t = zone(row, col);
    return t.floor_slant <= floor_max_m ? static_cast<double>(t.floor_slant) * t.horiz : 0.0;
  }

  // The floor point's tolerance (m, slant) for the sensor's range noise and the pitch's uncertainty.
  double floor_tolerance_m(const TofZone& t, const TofRules& r, double range_sd) const {
    const double sp = mount_.pitch_sigma_deg * 3.14159265358979323846 / 180.0;
    const double pitch_term = static_cast<double>(t.floor_slant) * static_cast<double>(t.floor_cot) * sp;
    return std::max(r.tol_min_m, r.tol_sigmas * std::sqrt(range_sd * range_sd + pitch_term * pitch_term));
  }

  // The range's sd by the datasheet: 2.7 sigma = +-5 % (a floor at +-11 mm), and the mounting's extra 1 to 2 %.
  static double range_sd_m(const TofRules& r, double slant_m) {
    const double rel = std::sqrt(r.sigma_frac * r.sigma_frac + r.mount_frac * r.mount_frac) * slant_m;
    return std::max(r.sigma_floor_m, rel);
  }

  // What zone (row, col) of `f` says.
  TofZoneRead classify(const TofFrame& f, int row, int col, const TofRules& r) const {
    TofZoneRead z;
    const int k = row * f.side + col;
    const std::uint8_t st = f.status[static_cast<std::size_t>(k)];
    const double s = static_cast<double>(f.range_mm[static_cast<std::size_t>(k)]) * 1e-3;
    if (!f.valid[static_cast<std::size_t>(k)] || s <= 0.0) {
      // 255, or no range at all: no target. Any other status the sensor does not vouch for (signal too low, sigma too high, ...) is "bad": the
      // zone is there but says nothing it would stand behind.
      z.kind = (st == 255 || s <= 0.0) ? TofKind::kNone : TofKind::kBad;
      return z;
    }
    const TofZone& t = zone_[row * side_ + col];
    z.slant_m = static_cast<float>(s);
    z.weight = st == 5 ? 1.0f : 0.5f;
    const double sd = std::max(range_sd_m(r, s), static_cast<double>(f.sigma_mm[static_cast<std::size_t>(k)]) * 1e-3);
    z.sigma_m = static_cast<float>(sd);
    z.horiz_m = static_cast<float>(s * t.horiz);
    z.height_m = static_cast<float>(mount_.height_m + s * t.dz);
    if (static_cast<double>(t.floor_slant) <= r.floor_max_m) {
      const double tol = floor_tolerance_m(t, r, sd);
      const double fs = static_cast<double>(t.floor_slant);
      if (std::fabs(s - fs) <= tol) {
        z.kind = TofKind::kFloor;
        z.horiz_m = static_cast<float>(fs * t.horiz);
        z.height_m = 0;
      } else if (s < fs) {
        z.kind = TofKind::kObstacle;
      } else {
        z.kind = TofKind::kDrop;
        z.horiz_m = static_cast<float>(fs * t.horiz);  // where the floor should have been
      }
      return z;
    }
    if (z.height_m < -r.below_floor_m) {
      z.kind = TofKind::kDrop;
      return z;
    }
    z.kind = z.height_m > r.obstacle_z_max_m ? TofKind::kOverhead : TofKind::kObstacle;
    return z;
  }

 private:
  TofMount mount_;
  int side_ = 8;
  TofZone zone_[TofFrame::kMaxSide * TofFrame::kMaxSide];
  float col_az_[TofFrame::kMaxSide] = {};
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_TOF_GEOMETRY_HPP
