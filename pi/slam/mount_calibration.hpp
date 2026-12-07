// pi/slam/mount_calibration.hpp: the camera's pitch and roll on the pan head, from stations' matches.
//
// The geometry in match_geometry.hpp turns a pixel into a ray in the station's body frame using the head's pan and a
// mount rotation (pitch down, roll about the optical axis). The mount is one constant per rover, but a wrong value
// is not a small error: a point high in the image and one low in it then disagree about the motion, so a match
// whose every inlier is low in the picture (the floor) while the upper scene is called "outliers" is the signature of
// a wrong pitch or roll (2026-12-06, floor-06-wander50 stations 1 and 2).
//
// The estimate: for every pair of stations that has descriptor matches, the number of matches the best planar motion
// explains (RANSAC) at each (pitch, roll) on a grid; the sum over pairs (each capped, so one same-place pair with a
// thousand matches does not decide) is the score; the best cell is the estimate. The spread is a bootstrap over the
// pairs, and the per-pair optimum is reported too (a pair with little parallax or little overlap is flat). A map
// stores the value; a start on a saved map reads it back.
#ifndef ROVER_SLAM_MOUNT_CALIBRATION_HPP
#define ROVER_SLAM_MOUNT_CALIBRATION_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include "match_geometry.hpp"
#include "station_match.hpp"

namespace rover {
namespace slam {

struct MountGrid {
  double pitch_lo_deg = -8, pitch_hi_deg = 10, pitch_step_deg = 1.0;
  double roll_lo_deg = -6, roll_hi_deg = 6, roll_step_deg = 1.0;
  int cap_per_pair = 400;   // a pair's score is at most this
  int min_matches = 30;     // pairs with fewer pooled matches do not vote
  int bootstrap = 200;
  int iterations = 600;     // RANSAC iterations a cell (this runs once, offline)
};

struct MountEstimate {
  bool ok = false;
  int pairs = 0;
  double pitch_deg = 0, roll_deg = 0;       // the best cell
  double pitch_sd_deg = 0, roll_sd_deg = 0; // bootstrap over the pairs
  int score_best = 0, score_zero = 0;       // summed capped scores at the best cell and at (0, 0)
  // per pair: the best cell, its score and the score at (0, 0)
  struct PerPair {
    int index = 0;
    double pitch_deg = 0, roll_deg = 0;
    int best = 0, at_zero = 0, n_matches = 0;
  };
  std::vector<PerPair> per_pair;
  // the profile: the summed score against pitch at the best roll
  std::vector<double> profile_pitch_deg;
  std::vector<int> profile_score;
};

inline void rays_for_mount(const std::vector<PixelMatch>& pix, const StationMatchParams& p, double pitch_rad, double roll_rad, std::vector<geom::RayMatch>* out) {
  out->clear();
  out->reserve(pix.size());
  for (const PixelMatch& m : pix) {
    geom::CameraIntrinsics ca = scaled_cam(p, m.wa, m.ha), cb = scaled_cam(p, m.wb, m.hb);
    ca.tilt_rad = cb.tilt_rad = pitch_rad;
    ca.roll_rad = cb.roll_rad = roll_rad;
    ca.body_pitch_rad = m.pitch_a;
    ca.body_roll_rad = m.roll_a;
    cb.body_pitch_rad = m.pitch_b;
    cb.body_roll_rad = m.roll_b;
    geom::RayMatch r;
    r.a = geom::ray_from_pixel(ca, static_cast<double>(m.ua), static_cast<double>(m.va), m.pan_a);
    r.b = geom::ray_from_pixel(cb, static_cast<double>(m.ub), static_cast<double>(m.vb), m.pan_b);
    out->push_back(r);
  }
}

inline MountEstimate estimate_mount(const std::vector<std::vector<PixelMatch>>& pairs, const StationMatchParams& p, const MountGrid& g = MountGrid()) {
  MountEstimate e;
  std::vector<std::size_t> use;
  for (std::size_t i = 0; i < pairs.size(); ++i)
    if (static_cast<int>(pairs[i].size()) >= g.min_matches) use.push_back(i);
  e.pairs = static_cast<int>(use.size());
  if (use.empty()) return e;
  const int np = static_cast<int>(std::floor((g.pitch_hi_deg - g.pitch_lo_deg) / g.pitch_step_deg + 0.5)) + 1;
  const int nr = static_cast<int>(std::floor((g.roll_hi_deg - g.roll_lo_deg) / g.roll_step_deg + 0.5)) + 1;
  const double rad = 3.14159265358979323846 / 180.0;
  geom::TwoViewParams tv = p.two_view;
  tv.iterations = g.iterations;
  // score[pair][ip * nr + ir]
  std::vector<std::vector<int>> score(use.size(), std::vector<int>(static_cast<std::size_t>(np) * static_cast<std::size_t>(nr), 0));
  std::vector<geom::RayMatch> rays;
  for (std::size_t u = 0; u < use.size(); ++u)
    for (int ip = 0; ip < np; ++ip)
      for (int ir = 0; ir < nr; ++ir) {
        rays_for_mount(pairs[use[u]], p, (g.pitch_lo_deg + ip * g.pitch_step_deg) * rad, (g.roll_lo_deg + ir * g.roll_step_deg) * rad, &rays);
        score[u][static_cast<std::size_t>(ip) * static_cast<std::size_t>(nr) + static_cast<std::size_t>(ir)] = std::min(g.cap_per_pair, geom::best_inliers(rays, tv));
      }
  auto cell_of = [&](double pitch_deg, double roll_deg) {
    const int ip = static_cast<int>(std::floor((pitch_deg - g.pitch_lo_deg) / g.pitch_step_deg + 0.5));
    const int ir = static_cast<int>(std::floor((roll_deg - g.roll_lo_deg) / g.roll_step_deg + 0.5));
    return static_cast<std::size_t>(std::max(0, std::min(np - 1, ip))) * static_cast<std::size_t>(nr) + static_cast<std::size_t>(std::max(0, std::min(nr - 1, ir)));
  };
  auto argmax_of = [&](const std::vector<std::size_t>& members, int* best_score) {
    std::size_t bc = 0;
    long bs = -1;
    for (std::size_t c = 0; c < static_cast<std::size_t>(np) * static_cast<std::size_t>(nr); ++c) {
      long s = 0;
      for (std::size_t u : members) s += score[u][c];
      if (s > bs) {
        bs = s;
        bc = c;
      }
    }
    if (best_score != nullptr) *best_score = static_cast<int>(bs);
    return bc;
  };
  std::vector<std::size_t> all(use.size());
  for (std::size_t u = 0; u < all.size(); ++u) all[u] = u;
  int bs = 0;
  const std::size_t bc = argmax_of(all, &bs);
  e.ok = true;
  e.score_best = bs;
  const std::size_t b_row = bc / static_cast<std::size_t>(nr), b_col = bc % static_cast<std::size_t>(nr);
  e.pitch_deg = g.pitch_lo_deg + static_cast<double>(b_row) * g.pitch_step_deg;
  e.roll_deg = g.roll_lo_deg + static_cast<double>(b_col) * g.roll_step_deg;
  {
    const std::size_t z = cell_of(0, 0);
    long s = 0;
    for (std::size_t u = 0; u < use.size(); ++u) s += score[u][z];
    e.score_zero = static_cast<int>(s);
  }
  for (std::size_t u = 0; u < use.size(); ++u) {
    MountEstimate::PerPair pp;
    pp.index = static_cast<int>(use[u]);
    pp.n_matches = static_cast<int>(pairs[use[u]].size());
    std::size_t c = 0;
    int b = -1;
    for (std::size_t k = 0; k < score[u].size(); ++k)
      if (score[u][k] > b) {
        b = score[u][k];
        c = k;
      }
    pp.best = b;
    pp.at_zero = score[u][cell_of(0, 0)];
    const std::size_t c_row = c / static_cast<std::size_t>(nr), c_col = c % static_cast<std::size_t>(nr);
    pp.pitch_deg = g.pitch_lo_deg + static_cast<double>(c_row) * g.pitch_step_deg;
    pp.roll_deg = g.roll_lo_deg + static_cast<double>(c_col) * g.roll_step_deg;
    e.per_pair.push_back(pp);
  }
  // bootstrap over the pairs
  {
    std::uint64_t s = 0x9E3779B97F4A7C15ull;
    auto below = [&](std::size_t n) {
      s ^= s << 13;
      s ^= s >> 7;
      s ^= s << 17;
      return static_cast<std::size_t>(s % n);
    };
    double sp = 0, spp = 0, sr = 0, srr = 0;
    for (int b = 0; b < g.bootstrap; ++b) {
      std::vector<std::size_t> m(use.size());
      for (std::size_t& x : m) x = below(use.size());
      const std::size_t c = argmax_of(m, nullptr);
      const std::size_t c_row = c / static_cast<std::size_t>(nr), c_col = c % static_cast<std::size_t>(nr);
      const double pd = g.pitch_lo_deg + static_cast<double>(c_row) * g.pitch_step_deg;
      const double rd = g.roll_lo_deg + static_cast<double>(c_col) * g.roll_step_deg;
      sp += pd;
      spp += pd * pd;
      sr += rd;
      srr += rd * rd;
    }
    const double n = static_cast<double>(std::max(1, g.bootstrap));
    e.pitch_sd_deg = std::sqrt(std::max(0.0, spp / n - (sp / n) * (sp / n)));
    e.roll_sd_deg = std::sqrt(std::max(0.0, srr / n - (sr / n) * (sr / n)));
  }
  // profile along pitch at the best roll
  {
    const std::size_t ir = bc % static_cast<std::size_t>(nr);
    for (int ip = 0; ip < np; ++ip) {
      long s = 0;
      for (std::size_t u = 0; u < use.size(); ++u) s += score[u][static_cast<std::size_t>(ip) * static_cast<std::size_t>(nr) + ir];
      e.profile_pitch_deg.push_back(g.pitch_lo_deg + ip * g.pitch_step_deg);
      e.profile_score.push_back(static_cast<int>(s));
    }
  }
  return e;
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_MOUNT_CALIBRATION_HPP
