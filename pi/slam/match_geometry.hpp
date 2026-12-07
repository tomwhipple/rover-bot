// pi/slam/match_geometry.hpp: what two keyframes of one scene say about how the rover moved between them
// (docs/slam.md, "Staying right: correction"; docs/2026-12-06-station-matching.md has the derivation and the numbers).
// Plain C++, no OpenCV, no I/O, nothing read from a clock; allocation only in the result's vectors (this runs at
// stations on rs-map, never per frame).
//
// THE GEOMETRY. The camera is level on a pan head at a fixed height and the rover moves on a plane, so between two
// stations A and B (B placed at translation t, heading change delta, both in A's body frame, z up) a scene point seen
// from both has the same height above the camera. A pixel gives a unit ray in the station's body frame (x ahead, y
// left, z up): the camera's ray turned by the keyframe's pan. For a match (ray a in A, ray b in B) of one point:
//
//     d_a a = d_b R(delta) b + t        =>   a . ( t x R b ) = 0           (the epipolar constraint)
//
// with t = |t| (cos alpha, sin alpha, 0) and R a turn about z. Because t has no z part, a point on the horizon of
// either view (z = 0) says nothing, and any point with a height says something: 2 unknowns (delta, alpha), one equation
// for each match, so two matches fix them (up to a few discrete solutions), and more matches make them robust and give
// an uncertainty. |t| is not in the constraint: scale does not come from one pair of views; the graph (pose_graph.hpp)
// gets it from odometry, and a third station fixes it by intersecting two such directions.
//
// WHEN THE BASELINE IS SMALL against the scene's depth (|t|/d under the noise: stations a few cm apart, or a scene a
// long way off) every match lies on the epipolar line for any alpha: a . (t x R b) vanishes as |t|/d does. The constraint
// on delta is then still good (the scene turns rigidly by delta: a = R b) and alpha is not observable. The fit tells the
// two apart by its own Jacobian: the information about alpha is the sum of (|t|/d)^2 over the inliers, so a pair with
// no parallax gives alpha a standard deviation of tens of degrees and `translation` false, and the match then
// constrains the heading change only.
//
// A NEAR-PLANAR SCENE (all matches on one wall, which is what a close wall in the camera's view gives) is the classic
// two-solution case: a plane seen from two views is explained by two different motions to within the noise. The fit
// finds the second one too (the best hypothesis away from the first that explains nearly as many of the same matches)
// and, given a prior (the pose estimate's own delta and alpha with their sd), keeps the one inside the prior's gate when
// exactly one is; with no prior, or both or neither inside, the pair is refused as ambiguous.
//
// WHAT IT REFUSES (TwoViewParams): too few inliers; inliers whose rays cover too narrow a band of azimuth (one object
// in a corner of the image fits a whole family of motions); a heading change with a standard deviation over
// max_sd_delta_deg; a second, different motion that explains a good share of OTHER matches (repeated structure: two
// identical posters on different walls give two consistent motions, and which one is right is not for the keyframes to say).
#ifndef ROVER_SLAM_MATCH_GEOMETRY_HPP
#define ROVER_SLAM_MATCH_GEOMETRY_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace rover {
namespace slam {
namespace geom {

constexpr double kPi = 3.14159265358979323846;

inline double wrap(double a) {
  while (a > kPi) a -= 2 * kPi;
  while (a <= -kPi) a += 2 * kPi;
  return a;
}

struct Ray {
  double x = 1, y = 0, z = 0;  // unit, the station's body frame: x ahead, y left, z up
};

struct CameraIntrinsics {
  double f = 632.0, cx = 324.0, cy = 243.0;  // pixels of the keyframe's image
  double tilt_rad = 0;                        // the mount's pitch, positive: pitched down (camera_model.hpp)
  double roll_rad = 0;                        // the mount's roll about the optical axis, positive: the image's right side down
  // The body's own attitude when the keyframe was taken (attitude.hpp: from the IMU, relative to the IMU's level), already
  // multiplied by the sign the user trusts (0 = not used). Applied to the ray after the pan: the head turns about the body's
  // axis, the body leans in the world.
  double body_pitch_rad = 0;                  // positive: nose down
  double body_roll_rad = 0;                   // positive: right side down
};

// The ray of pixel (u, v) of a keyframe taken with the head turned `pan_rad` to the left, in the station's frame.
inline Ray ray_from_pixel(const CameraIntrinsics& k, double u, double v, double pan_rad) {
  const double xn = (u - k.cx) / k.f, yn = (v - k.cy) / k.f;
  const double ct = std::cos(k.tilt_rad), st = std::sin(k.tilt_rad);
  // the roll turns the image about the optical axis before the pitch: a pixel (xn, yn) is where the camera's (xr, yr) is
  const double cr = std::cos(k.roll_rad), sr = std::sin(k.roll_rad);
  const double xr = xn * cr - yn * sr, yr = xn * sr + yn * cr;
  const double fwd = ct - yr * st, down = yr * ct + st, left = -xr;
  const double n = std::sqrt(fwd * fwd + down * down + left * left);
  const double cp = std::cos(pan_rad), sp = std::sin(pan_rad);
  Ray r;
  r.x = (fwd * cp - left * sp) / n;
  r.y = (fwd * sp + left * cp) / n;
  r.z = -down / n;
  if (k.body_pitch_rad != 0.0 || k.body_roll_rad != 0.0) {
    // body frame -> the level frame: roll about x (right side down positive), then pitch about y (nose down positive)
    const double cr2 = std::cos(k.body_roll_rad), sr2 = std::sin(k.body_roll_rad);
    const double y1 = r.y * cr2 - r.z * sr2, z1 = r.y * sr2 + r.z * cr2;
    const double cp2 = std::cos(k.body_pitch_rad), sp2 = std::sin(k.body_pitch_rad);
    const double x2 = r.x * cp2 + z1 * sp2, z2 = -r.x * sp2 + z1 * cp2;
    r.x = x2;
    r.y = y1;
    r.z = z2;
  }
  return r;
}

struct RayMatch {
  Ray a, b;  // the same point as seen from station A and from station B
};

struct TwoViewParams {
  double inlier_rad = 0.0050;      // a match is an inlier within this (Sampson distance, radians: 3 px at f = 632)
  double ray_sigma_rad = 0.0035;   // the noise of one ray (2 px of an ORB keypoint at f = 632), for the covariance
  int min_matches = 12;            // fewer matches than this: no estimate
  int min_inliers = 12;
  double min_leverage = 0.06;      // matches with |a.z| + |b.z| under this (about 3.5 degrees of elevation each way) are left out: see estimate_two_view
  int iterations = 400;
  int min_iterations = 40;         // the adaptive stop never goes below this
  // The inliers' azimuths (either view) must span this much. One keyframe is 54 degrees wide: 60 means inliers from at least two keyframes
  // that look different ways (14 let a wall's matches, all from one picture, fix a motion: wrong by 14 to 24 degrees with a claimed sd
  // of 2 on the twin, docs/2026-12-07-match-truth.md).
  double min_az_span_deg = 60.0;
  double max_sd_delta_deg = 3.0;
  double max_sd_alpha_deg = 25.0;  // above this the direction of travel is not claimed
  // What the matches' own scatter leaves out: the keyframes' pan (the head's mount and its lag), the lens's offset, the textures' bias. The
  // claimed sd of an ACCEPTED pair is its fit's in quadrature with these (the gates above see the fit's own). 2 degrees of heading and 5 of
  // direction: on the twin 5 of 12 directions and 10 of 14 headings were within 2 claimed sd of the truth without them, and on 48 real pairs
  // (the printed board's truth, docs/2026-12-07-match-real.md) 20 of 48 headings; with them 9 of 12 / 11 of 14 and 48 of 48. 0 = the fit's own.
  double sd_floor_delta_deg = 2.0;
  double sd_floor_alpha_deg = 5.0;
  double rot_share = 0.90;         // a rotation-only model with this share of the epipolar inliers: no parallax
  // A rotation-only model with this share (but under rot_share) of the epipolar inliers: weak parallax. The heading change is
  // good, the direction of a move that small is not (the real floor-02#0 / floor-03#0, near-identical views, gave a direction
  // of -15 to -20 degrees and a 1.45 m move from the sonar scan): the pair is given to the graph for its heading only.
  double weak_parallax_share = 0.35;  // (synthetic room, depths about 1 m: a baseline under 10 cm; test_weak_parallax)
  double second_share = 0.5;       // a second motion with this share of the first's inliers (other matches): ambiguous
  double second_sep_deg = 8.0;     // ... and at least this far from the first in delta or alpha
  int min_second_inliers = 8;
  double planar_share = 0.85;      // an alternative motion explaining this share of the same matches: the two-solution case
  double heading_agree_rad = 0.105; // the two solutions' heading changes within this (6 degrees): the heading is used
  double valley_alpha_rad = 0.5;    // ... and if their directions are within this (29 degrees) too, it is one flat valley: the middle, the spread in the sd
  // The pose estimate's own opinion of the pair, to choose between two solutions of the planar case.
  bool has_prior = false;
  double prior_delta = 0, prior_alpha = 0;
  double prior_sd_delta = 0.3, prior_sd_alpha = 0.5;  // radians, already generous
  std::uint32_t seed = 12345;
};

struct TwoView {
  bool ok = false;
  const char* why = "";          // when not ok, the reason (a static string)
  int n_matches = 0, n_inliers = 0;
  int n_leverage = 0;            // the matches left after the horizon band was set aside
  double delta = 0;              // heading of B minus heading of A, radians
  double sd_delta = 1;
  bool translation = false;      // alpha is claimed
  double alpha = 0;              // direction of B's camera from A's, in A's frame, radians
  double sd_alpha = 1;
  double rms_rad = 0;            // of the inliers' Sampson distances (epipolar) or angles (rotation)
  double az_span_deg = 0;        // of the inliers in A, the wider of the two views
  double rot_fraction = 0;       // of the epipolar inliers, the share a rotation alone explains (1: no parallax)
  bool rotation_only = false;    // the data had no parallax
  bool ambiguous = false;        // a second different motion also fits
  bool resolved_by_prior = false;  // the planar case's two solutions, one chosen by the prior
  bool heading_only = false;       // the planar case's two solutions agree on the heading change and not on the direction
  double second_delta = 0, second_alpha = 0;
  int second_inliers = 0;
  std::vector<char> inlier;      // per match
};

namespace detail {

struct Rng {
  std::uint32_t s;
  explicit Rng(std::uint32_t seed) : s(seed ? seed : 1u) {}
  std::uint32_t next() {
    s ^= s << 13;
    s ^= s >> 17;
    s ^= s << 5;
    return s;
  }
  std::size_t below(std::size_t n) { return static_cast<std::size_t>(next()) % n; }
};

// Sampson-like distance (radians) of a match from the epipolar constraint of (delta, alpha), and the depth of the point
// along each view's ray for +t (positive both: in front of both cameras).
struct Eval {
  double d = 0;
  double depth_a = 0, depth_b = 0;
};

inline Eval eval(const RayMatch& m, double delta, double alpha) {
  const double c = std::cos(delta), s = std::sin(delta);
  const double tx = std::cos(alpha), ty = std::sin(alpha);
  const double bx = c * m.b.x - s * m.b.y, by = s * m.b.x + c * m.b.y, bz = m.b.z;  // R b
  const double n1x = ty * bz, n1y = -tx * bz, n1z = tx * by - ty * bx;              // t x Rb
  const double r = m.a.x * n1x + m.a.y * n1y + m.a.z * n1z;
  const double ax = -m.a.z * ty, ay = m.a.z * tx, az = m.a.x * ty - m.a.y * tx;     // a x t
  const double g2 = ax * ax + ay * ay + az * az;
  const double g1 = n1x * n1x + n1y * n1y + n1z * n1z;
  Eval e;
  const double den = std::sqrt(g1 + g2);
  e.d = den > 1e-12 ? r / den : 0.0;
  // d_a a - d_b Rb = t. Crossing with Rb: d_a (a x Rb) = t x Rb. Crossing with a: -d_b (a x Rb) = a x t.
  const double cx_ = m.a.y * bz - m.a.z * by, cy_ = m.a.z * bx - m.a.x * bz, cz_ = m.a.x * by - m.a.y * bx;  // a x Rb
  const double cc = cx_ * cx_ + cy_ * cy_ + cz_ * cz_;
  e.depth_a = cc > 1e-12 ? (cx_ * n1x + cy_ * n1y + cz_ * n1z) / cc : 0.0;
  e.depth_b = cc > 1e-12 ? -(cx_ * ax + cy_ * ay + cz_ * az) / cc : 0.0;
  return e;
}

// g0, g1 of the module comment: eq = sin(alpha) g0 + cos(alpha) g1
inline void g_of(const RayMatch& m, double delta, double* g0, double* g1) {
  const double c = std::cos(delta), s = std::sin(delta);
  *g0 = m.a.x * m.b.z - m.a.z * c * m.b.x + m.a.z * s * m.b.y;
  *g1 = -m.a.y * m.b.z + m.a.z * s * m.b.x + m.a.z * c * m.b.y;
}

inline bool is_inlier(const RayMatch& m, double delta, double alpha, double thr) {
  const Eval e = eval(m, delta, alpha);
  return std::fabs(e.d) < thr && e.depth_a > 0 && e.depth_b > 0;
}

// The count RANSAC runs a few hundred thousand times: the trigonometry once, the distance first (almost every wrong match
// fails it), the depths only for the ones that pass.
inline int count_inliers(const std::vector<RayMatch>& ms, const std::vector<char>* skip, double delta, double alpha, double thr) {
  const double c = std::cos(delta), s = std::sin(delta);
  const double tx = std::cos(alpha), ty = std::sin(alpha);
  int n = 0;
  for (std::size_t i = 0; i < ms.size(); ++i) {
    if (skip != nullptr && (*skip)[i]) continue;
    const RayMatch& m = ms[i];
    const double bx = c * m.b.x - s * m.b.y, by = s * m.b.x + c * m.b.y, bz = m.b.z;
    const double n1x = ty * bz, n1y = -tx * bz, n1z = tx * by - ty * bx;
    const double r = m.a.x * n1x + m.a.y * n1y + m.a.z * n1z;
    const double ax = -m.a.z * ty, ay = m.a.z * tx, az = m.a.x * ty - m.a.y * tx;
    const double den2 = n1x * n1x + n1y * n1y + n1z * n1z + ax * ax + ay * ay + az * az;
    if (den2 < 1e-24) continue;
    if (r * r >= thr * thr * den2) continue;  // |d| = |r| / sqrt(den2) over the threshold
    if (is_inlier(m, delta, alpha, thr)) ++n;
  }
  return n;
}

struct Hyp {
  double delta = 0, alpha = 0;
  int inliers = -1;
};

// Two matches fix (delta, alpha): det(g_i(delta), g_j(delta)) = 0 in delta, scanned and bisected.
inline int solve_two(const RayMatch& mi, const RayMatch& mj, double* deltas, int max_n) {
  auto f = [&](double d) {
    double a0, a1, b0, b1;
    g_of(mi, d, &a0, &a1);
    g_of(mj, d, &b0, &b1);
    return a0 * b1 - a1 * b0;
  };
  int n = 0;
  const int steps = 360;
  double prev_d = -kPi, prev_f = f(prev_d);
  for (int k = 1; k <= steps && n < max_n; ++k) {
    const double d = -kPi + 2 * kPi * k / steps, fv = f(d);
    if (prev_f == 0.0 || prev_f * fv < 0) {
      double lo = prev_d, hi = d, flo = prev_f;
      for (int it = 0; it < 40; ++it) {
        const double mid = 0.5 * (lo + hi), fm = f(mid);
        if (flo * fm <= 0) {
          hi = mid;
        } else {
          lo = mid;
          flo = fm;
        }
      }
      deltas[n++] = 0.5 * (lo + hi);
    }
    prev_d = d;
    prev_f = fv;
  }
  return n;
}

// Gauss-Newton on (delta, alpha) with a Cauchy weight; fills the 2x2 covariance (row-major).
inline void refine(const std::vector<RayMatch>& ms, const std::vector<char>& in, double sigma, double* delta, double* alpha, double* cov, double* rms) {
  const double h = 1e-5;
  for (int it = 0; it < 12; ++it) {
    double JtJ[4] = {0, 0, 0, 0}, Jtr[2] = {0, 0};
    for (std::size_t i = 0; i < ms.size(); ++i) {
      if (!in[i]) continue;
      const double r0 = eval(ms[i], *delta, *alpha).d;
      const double j0 = (eval(ms[i], *delta + h, *alpha).d - eval(ms[i], *delta - h, *alpha).d) / (2 * h);
      const double j1 = (eval(ms[i], *delta, *alpha + h).d - eval(ms[i], *delta, *alpha - h).d) / (2 * h);
      const double u = r0 / (2.5 * sigma);
      const double w = 1.0 / (1.0 + u * u);
      JtJ[0] += w * j0 * j0;
      JtJ[1] += w * j0 * j1;
      JtJ[3] += w * j1 * j1;
      Jtr[0] += w * j0 * r0;
      Jtr[1] += w * j1 * r0;
    }
    const double lam = 1e-6 * (JtJ[0] + JtJ[3]) + 1e-12;
    const double a = JtJ[0] + lam, b = JtJ[1], d = JtJ[3] + lam;
    const double det = a * d - b * b;
    if (!(det > 1e-18)) break;
    const double dd = -(d * Jtr[0] - b * Jtr[1]) / det, da = -(-b * Jtr[0] + a * Jtr[1]) / det;
    *delta += std::max(-0.2, std::min(0.2, dd));
    *alpha += std::max(-0.2, std::min(0.2, da));
    if (std::fabs(dd) < 1e-7 && std::fabs(da) < 1e-7) break;
  }
  *delta = wrap(*delta);
  *alpha = wrap(*alpha);
  double JtJ[4] = {0, 0, 0, 0}, ss = 0;
  int n = 0;
  for (std::size_t i = 0; i < ms.size(); ++i) {
    if (!in[i]) continue;
    const double r0 = eval(ms[i], *delta, *alpha).d;
    const double j0 = (eval(ms[i], *delta + h, *alpha).d - eval(ms[i], *delta - h, *alpha).d) / (2 * h);
    const double j1 = (eval(ms[i], *delta, *alpha + h).d - eval(ms[i], *delta, *alpha - h).d) / (2 * h);
    JtJ[0] += j0 * j0;
    JtJ[1] += j0 * j1;
    JtJ[3] += j1 * j1;
    ss += r0 * r0;
    ++n;
  }
  JtJ[2] = JtJ[1];
  *rms = n > 0 ? std::sqrt(ss / n) : 0.0;
  const double s2 = std::max(sigma, *rms) * std::max(sigma, *rms);
  const double det = JtJ[0] * JtJ[3] - JtJ[1] * JtJ[1];
  if (det > 1e-18) {
    cov[0] = s2 * JtJ[3] / det;
    cov[1] = cov[2] = -s2 * JtJ[1] / det;
    cov[3] = s2 * JtJ[0] / det;
  } else {
    cov[0] = cov[3] = 1e3;
    cov[1] = cov[2] = 0;
  }
}

// The best hypothesis over random pairs of matches. `skip` leaves matches out of the pool and the counts; `away_from`
// refuses hypotheses within `sep` radians of it in both delta and alpha (to find the second solution).
inline bool ransac(const std::vector<RayMatch>& ms, const std::vector<char>* skip, const TwoViewParams& p, Rng* rng, Hyp* best, const Hyp* away_from = nullptr,
                   double sep = 0) {
  std::vector<std::size_t> pool;
  for (std::size_t i = 0; i < ms.size(); ++i)
    if ((skip == nullptr || !(*skip)[i]) && std::fabs(ms[i].a.z) + std::fabs(ms[i].b.z) > 0.02) pool.push_back(i);  // rays on the horizon say nothing
  if (pool.size() < 2) return false;
  best->inliers = -1;
  int limit = p.iterations;  // adaptive: with the inlier share w seen so far, 99.9 % of two-match samples are all inliers after log(0.001) / log(1 - w^2)
  for (int it = 0; it < limit; ++it) {
    const std::size_t i = pool[rng->below(pool.size())];
    const std::size_t j = pool[rng->below(pool.size())];
    if (i == j) continue;
    double ds[8];
    const int n = solve_two(ms[i], ms[j], ds, 8);
    for (int k = 0; k < n; ++k) {
      double g0, g1;
      g_of(ms[i], ds[k], &g0, &g1);
      if (std::fabs(g0) + std::fabs(g1) < 1e-9) continue;
      for (int sgn = 0; sgn < 2; ++sgn) {
        const double alpha = wrap(std::atan2(-g1, g0) + (sgn ? kPi : 0.0));
        if (away_from != nullptr && std::fabs(wrap(ds[k] - away_from->delta)) < sep && std::fabs(wrap(alpha - away_from->alpha)) < sep) continue;
        const int c = count_inliers(ms, skip, ds[k], alpha, p.inlier_rad);
        if (c > best->inliers) {
          best->inliers = c;
          best->delta = ds[k];
          best->alpha = alpha;
          const double w = static_cast<double>(c) / static_cast<double>(pool.size());
          const double w2 = w * w;
          if (w2 > 0.02 && w2 < 0.999) limit = std::min(limit, std::max(p.min_iterations, static_cast<int>(std::ceil(6.9 / -std::log(1.0 - w2)))));
          else if (w2 >= 0.999) limit = std::min(limit, p.min_iterations);
        }
      }
    }
  }
  return best->inliers >= 0;
}

// Rotation-only model: the best delta over the data, and how many matches it explains (angle between a and R b).
inline int rotation_inliers(const std::vector<RayMatch>& ms, double thr, double* delta_out) {
  int best = 0;
  double bd = 0;
  const double cos_thr = std::cos(thr);
  const std::size_t stride = std::max<std::size_t>(1, ms.size() / 80);  // at most 80 hypotheses
  for (std::size_t i = 0; i < ms.size(); i += stride) {
    const double d = wrap(std::atan2(ms[i].a.y, ms[i].a.x) - std::atan2(ms[i].b.y, ms[i].b.x));
    const double c = std::cos(d), s = std::sin(d);
    int n = 0;
    for (const RayMatch& m : ms) {
      const double bx = c * m.b.x - s * m.b.y, by = s * m.b.x + c * m.b.y;
      const double dt = m.a.x * bx + m.a.y * by + m.a.z * m.b.z;
      if (dt > cos_thr) ++n;
    }
    if (n > best) {
      best = n;
      bd = d;
    }
  }
  *delta_out = bd;
  return best;
}

struct Model {
  double delta = 0, alpha = 0;
  double cov[4] = {1, 0, 0, 1};
  double rms = 0;
  int n_in = 0;
  std::vector<char> in;
};

// A hypothesis polished: inliers, Gauss-Newton, the sign of t from the depths, inliers again.
inline Model fit_model(const std::vector<RayMatch>& ms, double delta, double alpha, const TwoViewParams& p) {
  Model m;
  m.in.assign(ms.size(), 0);
  m.delta = delta;
  m.alpha = alpha;
  double thr = p.inlier_rad;
  std::vector<double> ad;
  for (int pass = 0; pass < 4; ++pass) {
    ad.clear();
    for (std::size_t i = 0; i < ms.size(); ++i) {
      const Eval e = eval(ms[i], m.delta, m.alpha);
      m.in[i] = (std::fabs(e.d) < thr && e.depth_a * e.depth_b > 0) ? 1 : 0;
      if (m.in[i]) ad.push_back(std::fabs(e.d));
    }
    refine(ms, m.in, p.ray_sigma_rad, &m.delta, &m.alpha, m.cov, &m.rms);
    if (pass >= 1 && ad.size() >= 8) {  // the gate follows the data: 3 robust sd of what fits, never above the stated gate
      std::nth_element(ad.begin(), ad.begin() + static_cast<long>(ad.size() / 2), ad.end());
      thr = std::min(p.inlier_rad, std::max(0.4 * p.inlier_rad, 3.0 * 1.4826 * ad[ad.size() / 2]));
    }
  }
  const double final_thr = thr;
  int pos = 0, neg = 0;
  for (std::size_t i = 0; i < ms.size(); ++i) {
    if (!m.in[i]) continue;
    const Eval e = eval(ms[i], m.delta, m.alpha);
    (e.depth_a > 0 && e.depth_b > 0 ? pos : neg)++;
  }
  if (neg > pos) m.alpha = wrap(m.alpha + kPi);
  m.n_in = 0;
  for (std::size_t i = 0; i < ms.size(); ++i) {
    m.in[i] = is_inlier(ms[i], m.delta, m.alpha, final_thr) ? 1 : 0;
    m.n_in += m.in[i];
  }
  return m;
}

inline double az_span_deg(const std::vector<RayMatch>& ms, const std::vector<char>& in) {
  double lo_a = 1e9, hi_a = -1e9, lo_b = 1e9, hi_b = -1e9, ref_a = 0, ref_b = 0;
  bool first = true;
  for (std::size_t i = 0; i < ms.size(); ++i) {
    if (!in[i]) continue;
    const double za = std::atan2(ms[i].a.y, ms[i].a.x), zb = std::atan2(ms[i].b.y, ms[i].b.x);
    if (first) {
      ref_a = za;
      ref_b = zb;
      first = false;
    }
    const double da = wrap(za - ref_a), db = wrap(zb - ref_b);
    lo_a = std::min(lo_a, da);
    hi_a = std::max(hi_a, da);
    lo_b = std::min(lo_b, db);
    hi_b = std::max(hi_b, db);
  }
  if (first) return 0;
  return std::max(hi_a - lo_a, hi_b - lo_b) * 180.0 / kPi;
}

}  // namespace detail

// How many matches the best planar motion explains (RANSAC only, no checks): the score the mount calibration scans. A
// pair with no parallax counts its rotation-only inliers if those are more.
inline int best_inliers(const std::vector<RayMatch>& ms, const TwoViewParams& p) {
  using namespace detail;
  Rng rng(p.seed);
  Hyp h;
  int best = 0;
  if (ransac(ms, nullptr, p, &rng, &h)) best = std::max(0, h.inliers);
  double rd = 0;
  best = std::max(best, rotation_inliers(ms, p.inlier_rad * 1.5, &rd));
  return best;
}

namespace detail {
inline TwoView estimate_two_view_all(const std::vector<RayMatch>& ms, const TwoViewParams& p);
}

// Estimate (delta, alpha) from matched rays. Refuses as TwoViewParams says. Matches near the horizon (|a.z| + |b.z| under
// min_leverage) are left out first: the constraint a . (t x R b) = 0 has a z factor in every term, so such a match fits EVERY
// (delta, alpha) to within the noise and would be counted an inlier of whatever motion the others pick (a wall's band at the camera's
// own height, a row of identical squares: 155 "inliers" for a motion 90 degrees wrong, docs/2026-12-07-match-truth.md). The result's
// `inlier` has one entry per match given; the left-out ones are 0.
inline TwoView estimate_two_view(const std::vector<RayMatch>& ms, const TwoViewParams& p = TwoViewParams()) {
  if (p.min_leverage <= 0) return detail::estimate_two_view_all(ms, p);
  std::vector<RayMatch> kept;
  std::vector<std::size_t> idx;
  for (std::size_t i = 0; i < ms.size(); ++i)
    if (std::fabs(ms[i].a.z) + std::fabs(ms[i].b.z) >= p.min_leverage) {
      kept.push_back(ms[i]);
      idx.push_back(i);
    }
  TwoView r = detail::estimate_two_view_all(kept, p);
  std::vector<char> full(ms.size(), 0);
  for (std::size_t k = 0; k < r.inlier.size() && k < idx.size(); ++k) full[idx[k]] = r.inlier[k];
  r.inlier.swap(full);
  r.n_leverage = static_cast<int>(kept.size());
  return r;
}

namespace detail {
inline TwoView estimate_two_view_all(const std::vector<RayMatch>& ms, const TwoViewParams& p) {
  TwoView r;
  r.n_matches = static_cast<int>(ms.size());
  r.inlier.assign(ms.size(), 0);
  if (r.n_matches < p.min_matches) {
    r.why = "too few matches";
    return r;
  }
  Rng rng(p.seed);
  Hyp h;
  if (!ransac(ms, nullptr, p, &rng, &h) || h.inliers < p.min_inliers) {
    r.why = "too few inliers";
    return r;
  }
  Model m = fit_model(ms, h.delta, h.alpha, p);
  const double sep = p.second_sep_deg * kPi / 180.0;

  double rdelta = 0;
  const int n_rot = rotation_inliers(ms, p.inlier_rad * 1.5, &rdelta);
  const bool no_parallax = static_cast<double>(n_rot) >= p.rot_share * m.n_in;
  const bool weak_parallax = !no_parallax && static_cast<double>(n_rot) >= p.weak_parallax_share * m.n_in;

  // The planar case: another motion, away from this one, that explains nearly as many of the same matches (not for a
  // pair with no parallax: there the model is one angle, and every direction fits).
  bool prior_used = false, heading_only = false;
  double extra_sd = 0, extra_sd_alpha = 0;
  if (!no_parallax) {
    Hyp h2;
    Rng rng2(p.seed + 3u);
    Hyp here;
    here.delta = m.delta;
    here.alpha = m.alpha;
    if (ransac(ms, nullptr, p, &rng2, &h2, &here, sep) && h2.inliers >= p.planar_share * m.n_in && h2.inliers >= p.min_inliers) {
      Model m2 = fit_model(ms, h2.delta, h2.alpha, p);
      if (m2.n_in >= p.planar_share * m.n_in && (std::fabs(wrap(m2.delta - m.delta)) > sep || std::fabs(wrap(m2.alpha - m.alpha)) > sep)) {
        r.second_delta = m2.delta;
        r.second_alpha = m2.alpha;
        r.second_inliers = m2.n_in;
        r.ambiguous = true;
        bool pick2 = false, in1 = false, in2 = false;
        if (p.has_prior) {
          const auto inside = [&](const Model& q) {
            return std::fabs(wrap(q.delta - p.prior_delta)) < 3 * p.prior_sd_delta && std::fabs(wrap(q.alpha - p.prior_alpha)) < 3 * p.prior_sd_alpha;
          };
          in1 = inside(m);
          in2 = inside(m2);
          pick2 = in2 && !in1;
        }
        if (!p.has_prior || in1 == in2) {
          const double diff = std::fabs(wrap(m.delta - m2.delta));
          if (diff > p.heading_agree_rad) {
            r.delta = m.delta;
            r.alpha = m.alpha;
            r.n_inliers = m.n_in;
            r.inlier = m.in;
            r.why = "two motions explain the same matches (a near-planar scene)";
            return r;
          }
          // The two solutions agree on the heading change. If they also lie close in direction it is one flat valley of
          // the fit, not two motions: the middle of it, with the spread added to the uncertainty. If they do not, the
          // heading change is safe to use and the direction is not.
          const double diff_a = std::fabs(wrap(m.alpha - m2.alpha));
          const double md = wrap(m.delta + 0.5 * wrap(m2.delta - m.delta));
          extra_sd = 0.5 * diff;
          m.delta = md;
          if (diff_a < p.valley_alpha_rad) {
            m.alpha = wrap(m.alpha + 0.5 * wrap(m2.alpha - m.alpha));
            extra_sd_alpha = 0.5 * diff_a;
            r.ambiguous = false;
            // the inliers of the merged motion, counted again at the strict gate (a flat valley lets wrong matches in)
            m.n_in = 0;
            for (std::size_t i = 0; i < ms.size(); ++i) {
              m.in[i] = std::fabs(eval(ms[i], m.delta, m.alpha).d) < p.inlier_rad ? 1 : 0;
              m.n_in += m.in[i];
            }
          } else {
            heading_only = true;
          }
        } else {
          // Two motions fit the same matches and the prior picked one. The pair itself does not say which is right, so its heading is
          // only as good as the prior's pick: the uncertainty carries the distance between the two solutions (on the twin the pick was
          // wrong by 14 to 24 degrees with a claimed sd of 2: every one of those pairs is now refused as too uncertain).
          // (decisive when the solutions are further apart than six of the prior's own sd: then only one of them is a possible answer
          // for it, and the fit's sd is the honest one)
          const double sep_delta = std::fabs(wrap(m.delta - m2.delta)), sep_alpha = std::fabs(wrap(m.alpha - m2.alpha));
          if (sep_delta <= 6.0 * p.prior_sd_delta && sep_alpha <= 6.0 * p.prior_sd_alpha) {
            extra_sd = 0.5 * sep_delta;
            extra_sd_alpha = 0.5 * sep_alpha;
          }
          if (pick2) m = m2;
          r.ambiguous = false;
          r.resolved_by_prior = true;
          prior_used = true;
        }
      }
    }
  }
  (void)prior_used;

  r.n_inliers = m.n_in;
  r.inlier = m.in;
  r.delta = m.delta;
  r.alpha = m.alpha;
  r.rms_rad = m.rms;
  r.az_span_deg = az_span_deg(ms, m.in);
  r.sd_delta = std::sqrt(std::max(m.cov[0], 0.0) + extra_sd * extra_sd);
  r.sd_alpha = std::sqrt(std::max(m.cov[3], 0.0) + extra_sd_alpha * extra_sd_alpha);
  r.heading_only = heading_only;
  r.rot_fraction = m.n_in > 0 ? static_cast<double>(n_rot) / static_cast<double>(m.n_in) : 0.0;
  if (no_parallax) {
    // No parallax: the heading change from the rotation model; alpha is not claimed.
    r.rotation_only = true;
    r.translation = false;
    const double c = std::cos(rdelta), s = std::sin(rdelta);
    std::vector<char> rin(ms.size(), 0);
    double sum_s = 0, sum_c = 0;
    int n = 0;
    for (std::size_t i = 0; i < ms.size(); ++i) {
      const RayMatch& q = ms[i];
      const double bx = c * q.b.x - s * q.b.y, by = s * q.b.x + c * q.b.y;
      const double dt = q.a.x * bx + q.a.y * by + q.a.z * q.b.z;
      if (std::acos(std::min(1.0, std::max(-1.0, dt))) < p.inlier_rad * 1.5) {
        rin[i] = 1;
        const double d = wrap(std::atan2(q.a.y, q.a.x) - std::atan2(q.b.y, q.b.x));
        sum_s += std::sin(d);
        sum_c += std::cos(d);
        ++n;
      }
    }
    r.delta = std::atan2(sum_s, sum_c);
    r.sd_delta = p.ray_sigma_rad / std::sqrt(static_cast<double>(std::max(1, n)));
    r.n_inliers = n;
    r.inlier = rin;
    r.az_span_deg = az_span_deg(ms, rin);
    r.alpha = 0;
    r.sd_alpha = 1e3;
  } else {
    if (weak_parallax) r.heading_only = true;
    r.translation = !r.heading_only && r.sd_alpha * 180.0 / kPi <= p.max_sd_alpha_deg;
  }
  if (r.n_inliers < p.min_inliers) {
    r.why = "too few inliers";
    return r;
  }
  if (r.az_span_deg < p.min_az_span_deg) {
    r.why = "inliers in a narrow band of the image";
    return r;
  }
  if (r.sd_delta * 180.0 / kPi > p.max_sd_delta_deg) {
    r.why = "heading change too uncertain";
    return r;
  }
  // A second motion that explains OTHER matches (repeated structure)?
  if (!r.rotation_only) {
    std::vector<char> skip(ms.size(), 0);
    for (std::size_t i = 0; i < ms.size(); ++i) skip[i] = r.inlier[i];
    Hyp h2;
    Rng rng2(p.seed + 7u);
    if (ransac(ms, &skip, p, &rng2, &h2) && h2.inliers >= p.min_second_inliers) {
      r.second_inliers = h2.inliers;
      r.second_delta = h2.delta;
      r.second_alpha = h2.alpha;
      const double sep_d = std::fabs(wrap(h2.delta - r.delta)) * 180.0 / kPi, sep_a = std::fabs(wrap(h2.alpha - r.alpha)) * 180.0 / kPi;
      if (h2.inliers >= p.second_share * r.n_inliers && (sep_d > p.second_sep_deg || sep_a > p.second_sep_deg)) {
        r.ambiguous = true;
        r.why = "two different motions fit (repeated structure)";
        return r;
      }
    }
  }
  {
    const double fd = p.sd_floor_delta_deg * kPi / 180.0, fa = p.sd_floor_alpha_deg * kPi / 180.0;
    r.sd_delta = std::sqrt(r.sd_delta * r.sd_delta + fd * fd);
    if (r.translation) r.sd_alpha = std::sqrt(r.sd_alpha * r.sd_alpha + fa * fa);
  }
  r.ok = true;
  return r;
}
}  // namespace detail

}  // namespace geom
}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_MATCH_GEOMETRY_HPP
