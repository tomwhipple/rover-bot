// pi/slam/rigid_fit.hpp: the robust fits of the front end, with no OpenCV and no allocation after the
// constructor: a classic RANSAC for the rover's motion over the floor (a rigid motion in the plane:
// forward, sideways, turn), and a median. Deterministic: the sampling uses a generator of its own
// seeded by the caller, so a replay gives the same numbers every time on every machine.
//
// The model: floor points a_i seen now and b_i seen one frame ago, both in metres in the camera's
// own floor frame (x ahead, y left). A fixed point of the floor satisfies
//     b = R(psi) a + t
// where psi is the rover's turn to the left over the frame and t its displacement, in the earlier
// frame's axes: the rover moved by t and turned by psi. (R(psi) a + t is where the earlier frame
// puts the point that the later frame calls a.)
#ifndef ROVER_SLAM_RIGID_FIT_HPP
#define ROVER_SLAM_RIGID_FIT_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace rover {
namespace slam {

struct FloorPair {
  float ax, ay;  // now
  float bx, by;  // one frame ago
  float tol;     // metres: the residual this pair may have and still count as an inlier
};

struct RigidFit {
  bool ok = false;
  double psi = 0;  // radians, to the left
  double tx = 0;   // metres ahead
  double ty = 0;   // metres to the left
  int pairs = 0;
  int inliers = 0;
  double rms_px = 0;    // rms of the inliers' residuals, in pixels' worth (residual / tol * tol_px)
  double quality = 0;   // 0..1: the inlier share, and enough of them
};

struct RigidFitParams {
  int min_pairs = 8;
  int iterations = 48;
  double min_sample_separation_m = 0.06;
  double tol_px = 1.0;       // the tolerance the pairs were built with, to express residuals in pixels
  int quality_full_inliers = 30;
};

class RigidRansac {
 public:
  explicit RigidRansac(std::size_t capacity = 512) : inlier_(capacity, 0) {}

  // pairs[0..n). n beyond the capacity is cut to it. The result is the same for the same input and seed.
  RigidFit fit(const FloorPair* p, int n, std::uint32_t seed, const RigidFitParams& prm = RigidFitParams()) {
    RigidFit out;
    if (n > static_cast<int>(inlier_.size())) n = static_cast<int>(inlier_.size());
    out.pairs = n;
    if (n < prm.min_pairs || n < 2) return out;

    std::uint32_t rng = seed * 2654435761u + 12345u;
    const auto next = [&rng]() {
      rng = rng * 1664525u + 1013904223u;
      return rng >> 8;
    };

    double best_psi = 0, best_tx = 0, best_ty = 0;
    int best = -1;
    int tries = 0;
    for (int it = 0; it < prm.iterations && tries < prm.iterations * 4; ++tries) {
      const int i = static_cast<int>(next() % static_cast<std::uint32_t>(n));
      const int j = static_cast<int>(next() % static_cast<std::uint32_t>(n));
      if (i == j) continue;
      const double dax = static_cast<double>(p[j].ax) - p[i].ax, day = static_cast<double>(p[j].ay) - p[i].ay;
      const double dbx = static_cast<double>(p[j].bx) - p[i].bx, dby = static_cast<double>(p[j].by) - p[i].by;
      const double la = std::hypot(dax, day), lb = std::hypot(dbx, dby);
      if (la < prm.min_sample_separation_m) continue;
      if (std::fabs(la - lb) > static_cast<double>(p[i].tol) + static_cast<double>(p[j].tol)) continue;  // not a rigid pair
      ++it;
      const double psi = std::atan2(dax * dby - day * dbx, dax * dbx + day * dby);
      const double c = std::cos(psi), s = std::sin(psi);
      const double max_ = 0.5 * (static_cast<double>(p[i].ax) + p[j].ax), may = 0.5 * (static_cast<double>(p[i].ay) + p[j].ay);
      const double mbx = 0.5 * (static_cast<double>(p[i].bx) + p[j].bx), mby = 0.5 * (static_cast<double>(p[i].by) + p[j].by);
      const double tx = mbx - (c * max_ - s * may), ty = mby - (s * max_ + c * may);
      const int cnt = count(p, n, psi, tx, ty, nullptr);
      if (cnt > best) {
        best = cnt;
        best_psi = psi;
        best_tx = tx;
        best_ty = ty;
      }
    }
    if (best < prm.min_pairs / 2 || best < 3) return out;

    // Least squares on the inliers (weighted by 1 / tol^2), and a recount, three times.
    double psi = best_psi, tx = best_tx, ty = best_ty;
    int cnt = count(p, n, psi, tx, ty, inlier_.data());
    for (int round = 0; round < 3 && cnt >= 3; ++round) {
      double sw = 0, sax = 0, say = 0, sbx = 0, sby = 0;
      for (int k = 0; k < n; ++k) {
        if (inlier_[static_cast<std::size_t>(k)] == 0) continue;
        const double w = 1.0 / (static_cast<double>(p[k].tol) * p[k].tol);
        sw += w;
        sax += w * p[k].ax;
        say += w * p[k].ay;
        sbx += w * p[k].bx;
        sby += w * p[k].by;
      }
      const double cax = sax / sw, cay = say / sw, cbx = sbx / sw, cby = sby / sw;
      double sdot = 0, scross = 0;
      for (int k = 0; k < n; ++k) {
        if (inlier_[static_cast<std::size_t>(k)] == 0) continue;
        const double w = 1.0 / (static_cast<double>(p[k].tol) * p[k].tol);
        const double ax = p[k].ax - cax, ay = p[k].ay - cay, bx = p[k].bx - cbx, by = p[k].by - cby;
        sdot += w * (ax * bx + ay * by);
        scross += w * (ax * by - ay * bx);
      }
      psi = std::atan2(scross, sdot);
      const double c = std::cos(psi), s = std::sin(psi);
      tx = cbx - (c * cax - s * cay);
      ty = cby - (s * cax + c * cay);
      cnt = count(p, n, psi, tx, ty, inlier_.data());
    }
    if (cnt < 3) return out;

    double ss = 0;
    const double c = std::cos(psi), s = std::sin(psi);
    for (int k = 0; k < n; ++k) {
      if (inlier_[static_cast<std::size_t>(k)] == 0) continue;
      const double rx = p[k].bx - (c * p[k].ax - s * p[k].ay + tx), ry = p[k].by - (s * p[k].ax + c * p[k].ay + ty);
      const double r_px = std::hypot(rx, ry) / static_cast<double>(p[k].tol) * prm.tol_px;
      ss += r_px * r_px;
    }
    out.ok = true;
    out.psi = psi;
    out.tx = tx;
    out.ty = ty;
    out.inliers = cnt;
    out.rms_px = std::sqrt(ss / cnt);
    const double share = static_cast<double>(cnt) / static_cast<double>(n);
    const double enough = std::min(1.0, static_cast<double>(cnt) / static_cast<double>(prm.quality_full_inliers));
    out.quality = share * enough;
    return out;
  }

 private:
  static int count(const FloorPair* p, int n, double psi, double tx, double ty, std::uint8_t* mark) {
    const double c = std::cos(psi), s = std::sin(psi);
    int cnt = 0;
    for (int k = 0; k < n; ++k) {
      const double rx = p[k].bx - (c * p[k].ax - s * p[k].ay + tx), ry = p[k].by - (s * p[k].ax + c * p[k].ay + ty);
      const bool in = rx * rx + ry * ry < static_cast<double>(p[k].tol) * p[k].tol;
      if (mark != nullptr) mark[k] = in ? 1 : 0;
      cnt += in ? 1 : 0;
    }
    return cnt;
  }

  std::vector<std::uint8_t> inlier_;
};

// The median of v[0..n) (the mean of the two middle ones for an even n); v is reordered. 0 for n = 0.
inline float median_inplace(float* v, int n) {
  if (n <= 0) return 0.0f;
  float* mid = v + n / 2;
  std::nth_element(v, mid, v + n);
  if (n % 2 == 1) return *mid;
  const float hi = *mid;
  const float lo = *std::max_element(v, mid);
  return 0.5f * (lo + hi);
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_RIGID_FIT_HPP
