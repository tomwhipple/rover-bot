// pi/slam/home_marker.hpp: the home marker, a yellow tape triangle on the lab's beige carpet, found in the camera's picture.
// Plain C++, no OpenCV, no clock, no pose, no allocation per frame (the buffers are made once, by the constructor): a half-size colour
// frame and the camera at its pan go in, "found, and where" or "not found, and why" comes out. docs/2026-12-09-home-marker.md has the
// evidence: what the marker looks like to this camera, the numbers below, and how often it fired on the four recordings of 2026-12-10.
//
// THE MARKER (what the pictures show, not what was said). An OUTLINE of tape, not a filled triangle: three sides of about 2 cm tape
// round an equilateral triangle, and the centre line, one more strip of tape from one corner (the POINT, to the south) to the middle of
// the side opposite. The owner measured the sides at about 12 in (0.30 m, the outer edges, 2026-12-09; HomeMarkerParams::side_m);
// the tape's width is read off the pictures (tape_w_m). The map's origin is the triangle's centre, +x along the centre line toward the point.
//
// THE IMAGE is the floor follower's: RGB, three bytes a pixel, the DCT scaled by 1/2 (324 x 243), GreyDecoder::decode_half_rgb.
//
// THE COLOUR. Yellow tape is the one thing in the lab whose BLUE SHARE is far under the carpet's while its brightness is the carpet's.
// Per pixel, as the floor follower does (floor_follower.hpp): y = (77 R + 150 G + 29 B)/256, cu = 256 (B - y)/(y + 24), cv = 256 (R - y)/(y + 24).
// The camera's automatic white balance moves the carpet's cu and cv from frame to frame (a cool-white cast at one exposure, a warm one at the
// next), so the test is against the CARPET OF THE SAME FRAME: the medians of cu and cv over the bottom rows (which are floor).
// A pixel is tape when its cu is at least d_cu under the carpet's, its cv is within [cv_lo, cv_hi] over the carpet's (a yellow-green: the
// cushion's golden yellow and cardboard's brown have a larger cv), and its luma is not dark (y_min, and y_rel of the carpet's).
// Colour alone does not tell the tape from the lab's other yellows (the cushion on the chair, the drawers' wood, tape on a box): THE FLOOR
// PLANE does. Only rows under the floor at max_range_m are looked at; the tape pixels are projected on the floor through the camera model at the
// head's pan; what they make there must be the triangle (the fit below), of about the stated size, at a distance the floor is seen at.
//
// THE SHAPE. The projected tape pixels are thinned to one point per 1.5 cm cell, and an outline triangle with its three centre lines is fitted
// (centre, turn, size within [scale_min, scale_max] of the nominal): a coarse search, then a pattern search. The turn is only defined
// modulo 120 degrees: the outline looks the same from each corner. The result must pass: matched outline length (the model's visible outline
// within the tolerance of a data point) at least min_matched_m, at least min_coverage of the outline that should be in view, two sides at least
// seen, and most of the points near the model. Else "not found".
// THE POINT: the centre line is the one thing that tells the corners apart. Data points inside the triangle, away from the outline, are counted
// along each of the three possible centre lines; one of them clearly ahead of the others is the point's, if there is tape along the whole of it that
// the picture shows (docs/2026-12-29-centre-line.md). Else point_known is false, and the result says only that a corner is at corner_dir (modulo 120
// degrees).
//
// FRAMES. The result is in the rover's frame: x forward, y left of the odometry's reference point (the pose the explorer reports), by the pan
// (State's, after the pan sign: Core's convention) and the mount (pan_mount.hpp): the camera model's head frame, turned by gain x pan, with
// the pivot pivot_ahead_m ahead of the reference point.
#ifndef ROVER_SLAM_HOME_MARKER_HPP
#define ROVER_SLAM_HOME_MARKER_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include "camera_model.hpp"

namespace rover {
namespace slam {

constexpr int kHomeMaxW = 400;       // the widest and tallest image (pixels) the buffers take
constexpr int kHomeMaxH = 300;
constexpr int kHomeMaxPts = 260;    // thinned floor points of one component
constexpr int kHomeCells = 64;       // the thinning grid, cells a side (1.5 cm: 0.96 m)

struct HomeMarkerParams {
  // The marker. side_m is the OUTER edge of the tape triangle (the owner's tape measure, 2026-12-09: "roughly 12 inches"); the fit's outline
  // is the tape's centre line, one tape width inset: side_m - sqrt(3) tape_w_m.
  double side_m = 0.30;
  double tape_w_m = 0.02;
  // The fit may find the marker this much smaller or larger than nominal (the camera's floor scale is not calibrated: docs/2026-12-09-home-marker.md).
  double scale_min = 0.70, scale_max = 1.25;
  // Over 0: the fit leans to the nominal size, by this many metres of its cost per unit of scale off 1 (the cost is the points' mean distance from the
  // figure, some 5 mm for a good fit). Once the picture's bottom edge has cut the triangle's near side off, what is left of it does not say how big it
  // is, and without this the fit takes a smaller figure whose centre is up to several centimetres farther off (docs/2026-12-27-find-scale.md).
  double scale_prior_m = 0;
  // The distances the floor is looked at, from the pivot. The picture's bottom row is the floor at about 0.62 m; beyond 2 m a tape
  // line is under 2 pixels thick and its place is 10 cm uncertain.
  double min_range_m = 0.5, max_range_m = 1.3;
  double pivot_ahead_m = 0.08;       // the pan axis ahead of the odometry's reference point (slam_cam_ahead_mm less the lens's 50 mm)
  // The colour (see above).
  int ref_rows = 40;                 // the carpet's cu and cv: medians over this many bottom rows
  int d_cu = 60, cv_lo = 5, cv_hi = 34;
  // The tape's own colour is far past the d_cu edge (the cu of its pixels is 65 to 170 under the carpet's, a median near 95), the lab's tan wood
  // and cardboard barely past it (62 to 85): a component needs this many pixels (and share of its pixels) at d_cu_core or more.
  int d_cu_core = 95, min_core_px = 12, min_core_pct = 8;
  int y_min = 60;                    // darkest luma of tape ...
  int y_rel_pct = 85;              // ... and the least share of the carpet's luma
  int min_pixels = 30;               // a component's pixels at least
  int max_pixels = 6000;             // more tape-coloured pixels than this in the floor rows: not a marker, a yellow floor or a yellow wall's foot
  int link_px = 2;                   // pixels this close are one component
  // The shape's gates.
  double tol_min_m = 0.015, tol_max_m = 0.05;  // the match tolerance: 2 pixels of floor at the point (its range), between these
  double min_coverage = 0.55;
  double min_matched_m = 0.25;       // metres of outline matched at least
  int min_sides = 2;                 // outline sides with at least min_side_match samples matched
  int min_side_match = 6;
  double min_inlier = 0.70;          // data points within the tolerance of the model
  double min_confidence = 0.30;
  // The point: interior points along a centre line.
  int point_min_pts = 5;
  double point_ratio = 2.0;          // the best centre line holds this many times the next one's points
  // The centre line is one unbroken strip, so the best one must have tape at this share of its samples in the picture, and one sample at least there. When
  // the picture's edge cuts the triangle the fit can settle on a smaller one beside it, and the real strip then runs across a wrong line: it covers about
  // half of it, where the right line is covered whole (docs/2026-12-29-centre-line.md). 0: not asked.
  double point_min_cover = 0.85;
};

struct HomeMarkerResult {
  bool found = false;
  const char* reason = "not run";    // when not found: why
  // Where. The triangle's centre in the rover frame (x forward, y left, metres), its distance and bearing from the pivot's floor point.
  double fwd_m = 0, left_m = 0, range_m = 0, bearing_rad = 0;
  double sigma_m = 0;                // an honest one-sigma of the place (the model's: docs/2026-12-09-home-marker.md)
  // Which way. corner_dir: a corner's direction from the centre (rover frame, left positive), only defined modulo 120 degrees (the outline
  // is symmetric). point_known: the centre line was seen, and point_dir is the direction from the centre to the POINT corner.
  double corner_dir_rad = 0;
  bool point_known = false;
  double point_dir_rad = 0, point_sigma_rad = 0;
  int line_pts[3] = {0, 0, 0};       // interior points along the three centre lines (corner 0, 1, 2 as the fit numbers them)
  int line_vis[3] = {0, 0, 0};       // each centre line's samples (1 cm) inside, clear of the outline, that are in the picture ...
  int line_match[3] = {0, 0, 0};     // ... and of them, those with a tape point within the tolerance
  // How well.
  double side_m = 0;                 // the fitted tape triangle's outer side (nominal x scale), metres
  double scale = 1;
  int area_px = 0;                   // pixels of the chosen component, half-size image
  int core_px = 0;                   // of them, those at the tape's own colour (d_cu_core)
  int mask_px = 0;                   // all tape-coloured pixels in the floor rows
  int n_points = 0;                  // thinned floor points of the component
  double coverage = 0, inlier = 0, rms_m = 0, matched_m = 0, visible_m = 0, confidence = 0;
  int sides_seen = 0;
  double cu_ref = 0, cv_ref = 0;     // the carpet's, this frame
};

class HomeMarkerDetector {
 public:
  explicit HomeMarkerDetector(const HomeMarkerParams& p = HomeMarkerParams())
      : p_(p),
        lab_(static_cast<std::size_t>(kHomeMaxW) * kHomeMaxH, 0),
        cx_(kMaxCand),
        cy_(kMaxCand),
        cl_(kMaxCand),
        cell_n_(static_cast<std::size_t>(kHomeCells) * kHomeCells),
        cell_x_(static_cast<std::size_t>(kHomeCells) * kHomeCells),
        cell_y_(static_cast<std::size_t>(kHomeCells) * kHomeCells) {}

  const HomeMarkerParams& params() const { return p_; }

  // The fitted outline of the last found result, in the rover frame: corner k's place.
  void corner(int k, double* fwd, double* left) const {
    *fwd = vx_[k];
    *left = vy_[k];
  }

  // rgb: w x h x 3. cam: the camera model for this image size (its pan is not used: pan_rad is). pan_rad: the head's, after the pan sign
  // (Core's pan_rad). False with out->reason when the marker is not in the picture; out is always filled in.
  bool detect(const unsigned char* rgb, int w, int h, const CameraModel& cam, double pan_rad, HomeMarkerResult* out) {
    *out = HomeMarkerResult();
    n_cand_ = 0;
    if (rgb == nullptr || w < 64 || h < 64 || w > kHomeMaxW || h > kHomeMaxH || cam.width() != w || cam.height() != h) {
      out->reason = "bad image";
      return false;
    }
    setup(cam, pan_rad);
    const int v0 = first_row(h);
    if (v0 >= h - 8) {
      out->reason = "no floor in view";
      return false;
    }
    // The carpet of this frame.
    int ref_y = 0;
    reference(rgb, w, h, &out->cu_ref, &out->cv_ref, &ref_y);
    const int cu_hi = static_cast<int>(std::lround(out->cu_ref)) - p_.d_cu;
    const int cu_core = static_cast<int>(std::lround(out->cu_ref)) - p_.d_cu_core;
    const int cv_min = static_cast<int>(std::lround(out->cv_ref)) + p_.cv_lo;
    const int cv_max = static_cast<int>(std::lround(out->cv_ref)) + p_.cv_hi;
    const int y_floor = std::max(p_.y_min, ref_y * p_.y_rel_pct / 100);

    // The tape-coloured pixels, labelled as they are found (neighbours within link_px, in raster order: union-find).
    const int cap = std::min(p_.max_pixels, static_cast<int>(kMaxCand));
    const int L = p_.link_px;
    int n_lab = 0;
    bool overflow = false;
    for (int y = v0; y < h && !overflow; ++y) {
      const unsigned char* row = rgb + static_cast<std::size_t>(y) * static_cast<std::size_t>(w) * 3;
      for (int x = 0; x < w; ++x) {
        const unsigned char* px = row + static_cast<std::ptrdiff_t>(x) * 3;
        const int r = px[0], g = px[1], b = px[2];
        const int yy = (77 * r + 150 * g + 29 * b) >> 8;
        if (yy < y_floor) continue;
        const int den = yy + 24;
        const int cu = (256 * (b - yy)) / den;
        if (cu > cu_hi) continue;
        const int cv = (256 * (r - yy)) / den;
        if (cv < cv_min || cv > cv_max) continue;
        if (n_cand_ >= cap) {
          overflow = true;
          break;
        }
        // Label: the smallest label among the neighbours before this pixel (the row above, the rows and columns within L).
        int lab = 0;
        for (int dy = -L; dy <= 0; ++dy) {
          const int ny = y + dy;
          if (ny < v0) continue;
          const int dx_hi = dy == 0 ? -1 : L;
          for (int dx = -L; dx <= dx_hi; ++dx) {
            const int nx = x + dx;
            if (nx < 0 || nx >= w) continue;
            const int nl = lab_[static_cast<std::size_t>(ny) * kHomeMaxW + static_cast<std::size_t>(nx)];
            if (nl == 0) continue;
            const int rl = find(nl);
            if (lab == 0) lab = rl;
            else if (rl != lab) {
              if (rl < lab) {
                parent_[lab] = rl;
                lab = rl;
              } else {
                parent_[rl] = lab;
              }
            }
          }
        }
        if (lab == 0) {
          if (n_lab + 1 >= kMaxLabels) {
            overflow = true;
            break;
          }
          lab = ++n_lab;
          parent_[lab] = lab;
        }
        lab_[static_cast<std::size_t>(y) * kHomeMaxW + static_cast<std::size_t>(x)] = static_cast<std::uint16_t>(lab);
        cx_[static_cast<std::size_t>(n_cand_)] = static_cast<std::int16_t>(x);
        cy_[static_cast<std::size_t>(n_cand_)] = static_cast<std::int16_t>(y);
        cf_[static_cast<std::size_t>(n_cand_)] = cu <= cu_core ? 1 : 0;
        ++n_cand_;
      }
    }
    out->mask_px = n_cand_;
    // Roots and their sizes; clear the label image as it is read.
    for (int l = 1; l <= n_lab; ++l) {
      size_[l] = 0;
      core_[l] = 0;
    }
    for (int i = 0; i < n_cand_; ++i) {
      const std::size_t k = static_cast<std::size_t>(cy_[static_cast<std::size_t>(i)]) * kHomeMaxW + static_cast<std::size_t>(cx_[static_cast<std::size_t>(i)]);
      const int root = find(lab_[k]);
      cl_[static_cast<std::size_t>(i)] = static_cast<std::uint16_t>(root);
      lab_[k] = 0;
      ++size_[root];
      core_[root] += cf_[static_cast<std::size_t>(i)];
    }
    if (overflow) {
      out->reason = "too much yellow";
      return false;
    }
    if (n_cand_ < p_.min_pixels) {
      out->reason = "no tape colour";
      return false;
    }
    // The largest components, each tried by the shape test, the best fit kept.
    int order[3] = {0, 0, 0};
    int n_order = 0;
    for (int l = 1; l <= n_lab; ++l) {
      if (parent_[l] != l || size_[l] < p_.min_pixels) continue;
      if (n_order < 3) {
        order[n_order++] = l;
      } else {
        int smallest = 0;
        for (int k = 1; k < 3; ++k)
          if (size_[order[k]] < size_[order[smallest]]) smallest = k;
        if (size_[l] > size_[order[smallest]]) order[smallest] = l;
      }
    }
    if (n_order == 0) {
      out->reason = "no component big enough";
      return false;
    }
    HomeMarkerResult best;
    bool have = false, have_reason = false;
    for (int k = 0; k < n_order; ++k) {
      HomeMarkerResult r;
      r.mask_px = out->mask_px;
      r.cu_ref = out->cu_ref;
      r.cv_ref = out->cv_ref;
      r.area_px = size_[order[k]];
      r.core_px = core_[order[k]];
      if (core_[order[k]] < p_.min_core_px || core_[order[k]] * 100 < size_[order[k]] * p_.min_core_pct) {
        r.reason = "not saturated";
        if (!have_reason) {
          best = r;
          have_reason = true;
        }
        continue;
      }
      if (!fit_component(order[k], w, h, v0, &r)) {
        if (!have_reason) {
          best = r;
          have_reason = true;
        }
        continue;
      }
      if (!have || r.confidence > best.confidence) {
        best = r;
        have = true;
        save_corners();
      }
    }
    *out = best;
    return have;
  }

 private:
  static constexpr int kMaxLabels = 4096;
  static constexpr std::size_t kMaxCand = 8000;

  // ---- the camera at this pan ----
  void setup(const CameraModel& cam, double pan_rad) {
    cam_ = &cam;
    mounted_ = cam.mounted();
    if (mounted_) pose_ = cam.pose_at(pan_rad);
    const double a = mounted_ ? cam.config().mount.gain * pan_rad : pan_rad;
    ca_ = std::cos(a);
    sa_ = std::sin(a);
    f_ = cam.focal();
  }
  // Image (u, v) to the floor in the head frame (x along the head, y left, from the pivot's floor point).
  bool to_head(double u, double v, double* hx, double* hy, double max_range) const {
    return mounted_ ? cam_->pixel_to_floor(pose_, u, v, hx, hy, max_range) : cam_->pixel_to_floor(u, v, hx, hy, max_range);
  }
  bool from_head(double hx, double hy, double* u, double* v) const {
    return mounted_ ? cam_->floor_to_pixel(pose_, hx, hy, u, v) : cam_->floor_to_pixel(hx, hy, u, v);
  }
  double mpp(double hx, double hy) const { return mounted_ ? cam_->metres_per_pixel(pose_, hx, hy) : cam_->metres_per_pixel(hx); }
  // The head frame to the rover's and back.
  void to_body(double hx, double hy, double* bx, double* by) const {
    *bx = p_.pivot_ahead_m + ca_ * hx - sa_ * hy;
    *by = sa_ * hx + ca_ * hy;
  }
  void to_head_from_body(double bx, double by, double* hx, double* hy) const {
    const double dx = bx - p_.pivot_ahead_m;
    *hx = ca_ * dx + sa_ * by;
    *hy = -sa_ * dx + ca_ * by;
  }
  // The first image row whose floor is nearer than max_range_m (centre column), less a margin for the roll.
  int first_row(int h) const {
    const double cxm = 0.5 * cam_->width();
    int lo = 0, hi = h - 1;  // hi: the floor is nearer than max; lo: it is not (or no floor)
    double hx = 0, hy = 0;
    if (!to_head(cxm, hi + 0.5, &hx, &hy, 1e6) || std::hypot(hx, hy) > p_.max_range_m) return h;
    while (hi - lo > 1) {
      const int mid = (lo + hi) / 2;
      if (to_head(cxm, mid + 0.5, &hx, &hy, p_.max_range_m)) hi = mid;
      else lo = mid;
    }
    return std::max(0, hi - 4);
  }
  // The carpet: medians of cu and cv (and the luma) over the bottom rows.
  void reference(const unsigned char* rgb, int w, int h, double* cu0, double* cv0, int* y0) {
    std::fill(hist_cu_, hist_cu_ + 1024, 0);
    std::fill(hist_cv_, hist_cv_ + 1024, 0);
    std::fill(hist_y_, hist_y_ + 256, 0);
    int n = 0;
    for (int y = std::max(0, h - p_.ref_rows); y < h; ++y) {
      const unsigned char* row = rgb + static_cast<std::size_t>(y) * static_cast<std::size_t>(w) * 3;
      for (int x = 0; x < w; x += 2) {
        const unsigned char* px = row + static_cast<std::ptrdiff_t>(x) * 3;
        const int r = px[0], g = px[1], b = px[2];
        const int yy = (77 * r + 150 * g + 29 * b) >> 8;
        const int den = yy + 24;
        ++hist_cu_[std::min(1023, std::max(0, 512 + (256 * (b - yy)) / den))];
        ++hist_cv_[std::min(1023, std::max(0, 512 + (256 * (r - yy)) / den))];
        ++hist_y_[yy];
        ++n;
      }
    }
    *cu0 = median(hist_cu_, 1024, n) - 512;
    *cv0 = median(hist_cv_, 1024, n) - 512;
    *y0 = median(hist_y_, 256, n);
  }
  static int median(const int* hist, int bins, int n) {
    int acc = 0;
    for (int i = 0; i < bins; ++i) {
      acc += hist[i];
      if (2 * acc >= n) return i;
    }
    return bins - 1;
  }
  int find(int l) {
    while (parent_[l] != l) {
      parent_[l] = parent_[parent_[l]];
      l = parent_[l];
    }
    return l;
  }

  // ---- the outline model ----
  struct Pt {
    double x, y, tol;
  };
  struct Tri {
    double vx[3], vy[3];  // the corners
    double mx[3], my[3];  // the middle of the side opposite corner k
  };
  static Tri make_tri(double cx, double cy, double th, double side) {
    Tri t;
    const double r = side / std::sqrt(3.0);
    for (int k = 0; k < 3; ++k) {
      const double a = th + k * (2.0 * kPi / 3.0);
      t.vx[k] = cx + r * std::cos(a);
      t.vy[k] = cy + r * std::sin(a);
      t.mx[k] = cx - 0.5 * r * std::cos(a);
      t.my[k] = cy - 0.5 * r * std::sin(a);
    }
    return t;
  }
  // Squared distances (a square root only where a distance is wanted: the fit's loop runs them a few million times).
  static double seg_d2(double px, double py, double ax, double ay, double bx, double by) {
    const double dx = bx - ax, dy = by - ay;
    const double l2 = dx * dx + dy * dy;
    double t = l2 > 0 ? ((px - ax) * dx + (py - ay) * dy) / l2 : 0.0;
    t = t < 0 ? 0 : (t > 1 ? 1 : t);
    const double ex = px - (ax + t * dx), ey = py - (ay + t * dy);
    return ex * ex + ey * ey;
  }
  static double seg_dist(double px, double py, double ax, double ay, double bx, double by) { return std::sqrt(seg_d2(px, py, ax, ay, bx, by)); }
  static double edge_dist(const Tri& t, double px, double py) {
    return std::sqrt(std::min(seg_d2(px, py, t.vx[0], t.vy[0], t.vx[1], t.vy[1]),
                              std::min(seg_d2(px, py, t.vx[1], t.vy[1], t.vx[2], t.vy[2]), seg_d2(px, py, t.vx[2], t.vy[2], t.vx[0], t.vy[0]))));
  }
  static double model_dist(const Tri& t, double px, double py) {
    double d = std::min(seg_d2(px, py, t.vx[0], t.vy[0], t.vx[1], t.vy[1]),
                        std::min(seg_d2(px, py, t.vx[1], t.vy[1], t.vx[2], t.vy[2]), seg_d2(px, py, t.vx[2], t.vy[2], t.vx[0], t.vy[0])));
    for (int k = 0; k < 3; ++k) d = std::min(d, seg_d2(px, py, t.vx[k], t.vy[k], t.mx[k], t.my[k]));
    return std::sqrt(d);
  }
  // The fit's cost: the mean of the points' distances to the whole figure, each capped.
  double cost(const Pt* pts, int n, double cx, double cy, double th, double side) const {
    const Tri t = make_tri(cx, cy, th, side);
    double s = 0;
    for (int i = 0; i < n; ++i) s += std::min(model_dist(t, pts[i].x, pts[i].y), p_.tol_max_m);
    return s / n;
  }
  // The place (rover frame) of a floor point in the image: is it in view (a margin inside the picture, within the range band)? Gives the
  // match tolerance there.
  bool visible(double bx, double by, int w, int h, int v0, double* tol) const {
    double hx = 0, hy = 0, u = 0, v = 0;
    to_head_from_body(bx, by, &hx, &hy);
    const double rng = std::hypot(hx, hy);
    if (rng < p_.min_range_m || rng > p_.max_range_m) return false;
    if (!from_head(hx, hy, &u, &v)) return false;
    if (u < 3 || u > w - 4 || v < v0 + 1 || v > h - 3) return false;
    *tol = std::min(p_.tol_max_m, std::max(p_.tol_min_m, 2.0 * mpp(hx, hy)));
    return true;
  }

  bool fit_component(int root, int w, int h, int v0, HomeMarkerResult* r) {
    // The component's pixels to the floor, thinned to one point a cell.
    double minx = 1e9, maxx = -1e9, miny = 1e9, maxy = -1e9;
    npts_raw_ = 0;
    for (int i = 0; i < n_cand_; ++i) {
      if (cl_[static_cast<std::size_t>(i)] != root) continue;
      double hx = 0, hy = 0, bx = 0, by = 0;
      if (!to_head(cx_[static_cast<std::size_t>(i)] + 0.5, cy_[static_cast<std::size_t>(i)] + 0.5, &hx, &hy, p_.max_range_m * 1.5)) continue;
      to_body(hx, hy, &bx, &by);
      raw_x_[npts_raw_] = bx;
      raw_y_[npts_raw_] = by;
      raw_hx_[npts_raw_] = hx;
      raw_hy_[npts_raw_] = hy;
      minx = std::min(minx, bx);
      maxx = std::max(maxx, bx);
      miny = std::min(miny, by);
      maxy = std::max(maxy, by);
      if (++npts_raw_ >= kRaw) break;
    }
    if (npts_raw_ < p_.min_pixels / 2) {
      r->reason = "component off the floor";
      return false;
    }
    const double ext = std::max(maxx - minx, maxy - miny);
    if (ext > (kHomeCells - 2) * kCell || ext > 2.2 * p_.side_m) {
      r->reason = "component too big";
      return false;
    }
    if (ext < 0.4 * (p_.side_m - 1.732 * p_.tape_w_m)) {
      r->reason = "component too small";
      return false;
    }
    std::fill(cell_n_.begin(), cell_n_.end(), 0);
    for (int i = 0; i < npts_raw_; ++i) {
      const int ix = std::min(kHomeCells - 1, static_cast<int>((raw_x_[i] - minx) / kCell));
      const int iy = std::min(kHomeCells - 1, static_cast<int>((raw_y_[i] - miny) / kCell));
      const std::size_t k = static_cast<std::size_t>(iy) * kHomeCells + static_cast<std::size_t>(ix);
      if (cell_n_[k] == 0) {
        cell_x_[k] = 0;
        cell_y_[k] = 0;
        cell_h_[k] = 0;
        cell_k_[k] = 0;
      }
      ++cell_n_[k];
      cell_x_[k] += raw_x_[i];
      cell_y_[k] += raw_y_[i];
      cell_h_[k] += raw_hx_[i];
      cell_k_[k] += raw_hy_[i];
    }
    int n = 0;
    for (std::size_t k = 0; k < cell_n_.size(); ++k) {
      if (cell_n_[k] == 0) continue;
      if (n >= kHomeMaxPts) {  // an outline of this size is about 150 cells at its nearest; more is a filled shape or clutter
        r->reason = "not an outline";
        return false;
      }
      const double c = cell_n_[k];
      pts_[n].x = cell_x_[k] / c;
      pts_[n].y = cell_y_[k] / c;
      pts_[n].tol = std::min(p_.tol_max_m, std::max(p_.tol_min_m, 2.0 * mpp(cell_h_[k] / c, cell_k_[k] / c)));
      ++n;
    }
    r->n_points = n;
    if (n < 12) {
      r->reason = "too few points";
      return false;
    }
    double mx = 0, my = 0;
    for (int i = 0; i < n; ++i) {
      mx += pts_[i].x;
      my += pts_[i].y;
    }
    mx /= n;
    my /= n;

    // Coarse search: turn (modulo 120 degrees), centre, two sizes; keep the best few that are not near one another.
    const double nominal = p_.side_m - std::sqrt(3.0) * p_.tape_w_m;
    struct Cand {
      double c, x, y, th, s;
    };
    Cand top[kTop];
    int n_top = 0;
    const double scales[2] = {1.0, 0.86};
    for (double sc : scales) {
      for (int it = 0; it < 20; ++it) {
        const double th = it * (2.0 * kPi / 3.0) / 20.0;
        for (int ix = -5; ix <= 5; ++ix) {
          for (int iy = -5; iy <= 5; ++iy) {
            const double x = mx + 0.04 * ix, y = my + 0.04 * iy;
            const double c = cost(pts_, n, x, y, th, nominal * sc) + p_.scale_prior_m * std::fabs(sc - 1.0);
            // insert into top (kTop best, at least 0.06 m or 18 degrees apart)
            int same = -1;
            for (int j = 0; j < n_top; ++j) {
              const double dth = std::fabs(std::remainder(th - top[j].th, 2.0 * kPi / 3.0));
              if (std::hypot(x - top[j].x, y - top[j].y) < 0.06 && dth < 0.32) {
                same = j;
                break;
              }
            }
            if (same >= 0) {
              if (c < top[same].c) top[same] = Cand{c, x, y, th, sc};
              continue;
            }
            if (n_top < kTop) {
              top[n_top++] = Cand{c, x, y, th, sc};
            } else {
              int worst = 0;
              for (int j = 1; j < kTop; ++j)
                if (top[j].c > top[worst].c) worst = j;
              if (c < top[worst].c) top[worst] = Cand{c, x, y, th, sc};
            }
          }
        }
      }
    }
    // Refine each, keep the lowest cost.
    double bc = 1e9, bx = 0, by = 0, bth = 0, bs = 1;
    for (int j = 0; j < n_top; ++j) {
      double x = top[j].x, y = top[j].y, th = top[j].th, s = top[j].s;
      double c = top[j].c;
      for (int level = 0; level < 4; ++level) {
        const double sc_ = 0.02 / (1 << level), st = 0.05 / (1 << level), ss = 0.06 / (1 << level);
        for (int iter = 0; iter < 12; ++iter) {
          double bestc = c, nx = x, ny = y, nth = th, ns = s;
          const double dx[8] = {sc_, -sc_, 0, 0, 0, 0, 0, 0}, dy[8] = {0, 0, sc_, -sc_, 0, 0, 0, 0};
          const double dt[8] = {0, 0, 0, 0, st, -st, 0, 0}, ds[8] = {0, 0, 0, 0, 0, 0, ss, -ss};
          for (int m = 0; m < 8; ++m) {
            const double s2 = s + ds[m];
            if (s2 < p_.scale_min || s2 > p_.scale_max) continue;
            const double c2 = cost(pts_, n, x + dx[m], y + dy[m], th + dt[m], nominal * s2) + p_.scale_prior_m * std::fabs(s2 - 1.0);
            if (c2 < bestc - 1e-7) {
              bestc = c2;
              nx = x + dx[m];
              ny = y + dy[m];
              nth = th + dt[m];
              ns = s2;
            }
          }
          if (bestc >= c - 1e-7) break;
          c = bestc;
          x = nx;
          y = ny;
          th = nth;
          s = ns;
        }
      }
      if (c < bc) {
        bc = c;
        bx = x;
        by = y;
        bth = th;
        bs = s;
      }
    }
    // The verdict on the best fit.
    const double side = nominal * bs;
    const Tri t = make_tri(bx, by, bth, side);
    int inl = 0;
    double sq = 0;
    for (int i = 0; i < n; ++i) {
      const double d = model_dist(t, pts_[i].x, pts_[i].y);
      if (d <= pts_[i].tol) {
        ++inl;
        sq += d * d;
      }
    }
    r->inlier = static_cast<double>(inl) / n;
    r->rms_m = inl > 0 ? std::sqrt(sq / inl) : 1.0;
    // Coverage: the outline's samples every 1 cm that are in view, and the share of them with a data point within the tolerance.
    int vis = 0, match = 0, side_match[3] = {0, 0, 0}, side_vis[3] = {0, 0, 0};
    for (int e = 0; e < 3; ++e) {
      const int e2 = (e + 1) % 3;
      const double len = std::hypot(t.vx[e2] - t.vx[e], t.vy[e2] - t.vy[e]);
      const int ns = std::max(2, static_cast<int>(len / 0.01));
      for (int i = 0; i <= ns; ++i) {
        const double f = static_cast<double>(i) / ns;
        const double qx = t.vx[e] + f * (t.vx[e2] - t.vx[e]), qy = t.vy[e] + f * (t.vy[e2] - t.vy[e]);
        double tol = 0;
        if (!visible(qx, qy, w, h, v0, &tol)) continue;
        ++vis;
        ++side_vis[e];
        for (int j = 0; j < n; ++j) {
          if (std::hypot(pts_[j].x - qx, pts_[j].y - qy) <= std::max(tol, pts_[j].tol)) {
            ++match;
            ++side_match[e];
            break;
          }
        }
      }
    }
    r->visible_m = vis * 0.01;
    r->matched_m = match * 0.01;
    r->coverage = vis > 0 ? static_cast<double>(match) / vis : 0.0;
    int sides = 0;
    for (int e = 0; e < 3; ++e)
      if (side_match[e] >= p_.min_side_match) ++sides;
    r->sides_seen = sides;
    r->scale = bs;
    r->side_m = side + std::sqrt(3.0) * p_.tape_w_m;
    r->confidence = std::min(1.0, r->coverage) * std::min(1.0, r->matched_m / 0.5) * r->inlier;
    r->fwd_m = bx;
    r->left_m = by;
    r->corner_dir_rad = std::remainder(bth, 2.0 * kPi / 3.0);
    {
      double hx = 0, hy = 0;
      to_head_from_body(bx, by, &hx, &hy);
      r->range_m = std::hypot(hx, hy);
      r->bearing_rad = std::atan2(by, bx - p_.pivot_ahead_m);
    }
    for (int k = 0; k < 3; ++k) {
      nvx_[k] = t.vx[k];
      nvy_[k] = t.vy[k];
    }
    if (!(r->visible_m >= 0.1)) {
      r->reason = "outline not in view";
      return false;
    }
    if (r->matched_m < p_.min_matched_m) {
      r->reason = "too little outline";
      return false;
    }
    if (r->coverage < p_.min_coverage) {
      r->reason = "outline not matched";
      return false;
    }
    if (r->sides_seen < p_.min_sides) {
      r->reason = "one side only";
      return false;
    }
    if (r->inlier < p_.min_inlier) {
      r->reason = "points off the figure";
      return false;
    }
    if (r->confidence < p_.min_confidence) {
      r->reason = "low confidence";
      return false;
    }
    // The point: interior points (inside the triangle, farther than 1.5 tolerances from the outline) along each centre line, away from the corner.
    int cnt[3] = {0, 0, 0};
    for (int i = 0; i < n; ++i) {
      if (edge_dist(t, pts_[i].x, pts_[i].y) <= 1.5 * pts_[i].tol) continue;
      double best = 1e9;
      int bk = -1;
      for (int k = 0; k < 3; ++k) {
        const double d = seg_dist(pts_[i].x, pts_[i].y, t.vx[k], t.vy[k], t.mx[k], t.my[k]);
        if (d < best) {
          best = d;
          bk = k;
        }
      }
      if (bk >= 0 && best <= pts_[i].tol) ++cnt[bk];
    }
    for (int k = 0; k < 3; ++k) r->line_pts[k] = cnt[k];
    for (int k = 0; k < 3; ++k) {  // how much of each line the picture shows (clear of the outline), and how much of that has tape
      const double len = std::hypot(t.mx[k] - t.vx[k], t.my[k] - t.vy[k]);
      const int ns = std::max(2, static_cast<int>(len / 0.01));
      for (int i = 0; i <= ns; ++i) {
        const double f = static_cast<double>(i) / ns;
        const double qx = t.vx[k] + f * (t.mx[k] - t.vx[k]), qy = t.vy[k] + f * (t.my[k] - t.vy[k]);
        double tol = 0;
        if (!visible(qx, qy, w, h, v0, &tol) || edge_dist(t, qx, qy) <= 1.5 * tol) continue;
        ++r->line_vis[k];
        for (int j = 0; j < n; ++j) {
          if (std::hypot(pts_[j].x - qx, pts_[j].y - qy) <= tol) {
            ++r->line_match[k];
            break;
          }
        }
      }
    }
    int kb = 0;
    for (int k = 1; k < 3; ++k)
      if (cnt[k] > cnt[kb]) kb = k;
    int second = 0;
    for (int k = 0; k < 3; ++k)
      if (k != kb) second = std::max(second, cnt[k]);
    const bool covered = p_.point_min_cover <= 0 || (r->line_vis[kb] > 0 && r->line_match[kb] >= p_.point_min_cover * r->line_vis[kb]);
    if (cnt[kb] >= p_.point_min_pts && cnt[kb] >= p_.point_ratio * std::max(1, second) && covered) {
      r->point_known = true;
      r->point_dir_rad = std::atan2(t.vy[kb] - by, t.vx[kb] - bx);
      r->point_sigma_rad = 0.2;
    }
    // The place's one-sigma, from three things added in quadrature: the fit's own (a pixel of the floor, growing with the range), half a degree
    // of the camera's tilt (not calibrated: 0.055 m per square metre of range) and 4 % of the range for its floor scale (the fitted size of the
    // triangle on the four recordings is within 4 % of the owner's 12 inches). The synthetic frames hold none of the last two: their errors are
    // under 1 cm, far inside this.
    const double rg = r->range_m;
    r->sigma_m = std::sqrt((0.01 + 0.02 * rg) * (0.01 + 0.02 * rg) + (0.055 * rg * rg) * (0.055 * rg * rg) + (0.04 * rg) * (0.04 * rg));
    r->found = true;
    r->reason = "found";
    return true;
  }

  void save_corners() {
    for (int k = 0; k < 3; ++k) {
      vx_[k] = nvx_[k];
      vy_[k] = nvy_[k];
    }
  }

  static constexpr int kTop = 6;
  static constexpr int kRaw = 4096;
  static constexpr double kCell = 0.015;

  HomeMarkerParams p_;
  // per-frame working state
  const CameraModel* cam_ = nullptr;
  bool mounted_ = false;
  CameraModel::Pose pose_;
  double ca_ = 1, sa_ = 0, f_ = 316;
  // buffers (made once)
  std::vector<std::uint16_t> lab_;
  std::vector<std::int16_t> cx_, cy_;
  std::vector<std::uint16_t> cl_;
  int n_cand_ = 0;
  int parent_[kMaxLabels] = {};
  int size_[kMaxLabels] = {};
  int core_[kMaxLabels] = {};
  std::vector<std::uint8_t> cf_ = std::vector<std::uint8_t>(kMaxCand, 0);
  int hist_cu_[1024] = {}, hist_cv_[1024] = {}, hist_y_[256] = {};
  double raw_x_[kRaw] = {}, raw_y_[kRaw] = {}, raw_hx_[kRaw] = {}, raw_hy_[kRaw] = {};
  int npts_raw_ = 0;
  std::vector<int> cell_n_;
  std::vector<double> cell_x_, cell_y_;
  double cell_h_[kHomeCells * kHomeCells] = {}, cell_k_[kHomeCells * kHomeCells] = {};
  Pt pts_[kHomeMaxPts] = {};
  double nvx_[3] = {}, nvy_[3] = {}, vx_[3] = {}, vy_[3] = {};
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_HOME_MARKER_HPP
