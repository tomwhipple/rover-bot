// pi/slam/guided_match.hpp: A STUDY, not used by any join (rover-bot#164, docs/2026-12-20-join-guided.md). What the matcher could assume from an
// operator's alignment of two maps, about a pair of stations the alignment puts close together: nothing of the place (the claim that is to be
// checked), only about how the second view is turned against the first. slam-join --pairs-csv with --align runs it, sim/join_guided.py scores it.
//
//   the turn    the two-view geometry's choice between two motions that explain the same matches (a near-planar scene) is made by the turn alone
//               (estimate_two_view's prior, with no opinion of the direction);
//   the window  ... and a feature is compared only with the other view's features that the turn puts within a window of its ray, so the
//               nearest-neighbour ratio is taken among those and not over the whole picture: more matches, less distinct ones.
// The gates are the matcher's own in both: twins in one picture, the inliers' number, cells and band, the second motion over other matches.
#ifndef ROVER_SLAM_GUIDED_MATCH_HPP
#define ROVER_SLAM_GUIDED_MATCH_HPP

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

#include "station_match.hpp"

namespace rover {
namespace slam {

struct GuideParams {
  double sd_turn_rad = 0.12;                  // the turn's: the operator's 5 degrees and the two maps' drift, about 7
  double window_az_rad = 0.35;                // 3 sd of it (and the parallax of a few decimetres)
  double window_el_rad = 0.14;                // the same camera height: a nearer point moves up or down a little
};

// The matches of every keyframe pair within the window of the turn `delta` (b's heading less a's), twins and duplicates out, the best max_pool.
inline void pool_in_window(const StationRec& a, const StationRec& b, const StationMatchParams& p, const GuideParams& g, double delta, std::vector<geom::RayMatch>* rays,
                           std::vector<unsigned>* cells) {
  struct Pt {
    geom::Ray r;
    double az = 0, el = 0;
  };
  struct Found {
    geom::RayMatch m;
    int dist = 0;
    std::size_t ka = 0, kb = 0;
    float ua = 0, va = 0, ub = 0, vb = 0;
  };
  StationMatchParams own_a, own_b;
  const StationMatchParams& ca = station_params(p, a, &own_a);
  const StationMatchParams& cb = station_params(p, b, &own_b);
  const auto points = [](const StationMatchParams& c, const KeyframeFeat& k, double turn) {
    std::vector<Pt> out(k.pts.size());
    const geom::CameraIntrinsics cam = keyframe_cam(c, k);
    for (std::size_t i = 0; i < out.size(); ++i) {
      out[i].r = keyframe_ray(c, cam, k, static_cast<double>(k.pts[i].x), static_cast<double>(k.pts[i].y));
      out[i].az = std::atan2(out[i].r.y, out[i].r.x) + turn;
      out[i].el = std::asin(std::max(-1.0, std::min(1.0, out[i].r.z)));
    }
    return out;
  };
  std::vector<std::vector<Pt>> pa, pb;
  for (const KeyframeFeat& k : a.kf) pa.push_back(points(ca, k, 0.0));
  for (const KeyframeFeat& k : b.kf) pb.push_back(points(cb, k, delta));
  const auto near = [&g](const Pt& x, const Pt& y) { return std::fabs(x.el - y.el) < g.window_el_rad && std::fabs(geom::wrap(x.az - y.az)) < g.window_az_rad; };
  std::vector<Found> found;
  for (std::size_t ka = 0; ka < a.kf.size(); ++ka)
    for (std::size_t kb = 0; kb < b.kf.size(); ++kb) {
      const KeyframeFeat &fa = a.kf[ka], &fb = b.kf[kb];
      const bool twins = p.self_twin_factor > 0 && fa.self_dist.size() == fa.pts.size() && fb.self_dist.size() == fb.pts.size();
      for (std::size_t i = 0; i < fa.pts.size(); ++i) {
        int d1 = 1 << 20, d2 = 1 << 20;
        std::size_t best = 0;
        for (std::size_t j = 0; j < fb.pts.size(); ++j) {
          if (!near(pa[ka][i], pb[kb][j])) continue;
          const int d = hamming256(&fa.desc[i * 32], &fb.desc[j * 32]);
          if (d < d1) {
            d2 = d1;
            d1 = d;
            best = j;
          } else if (d < d2) {
            d2 = d;
          }
        }
        if (d1 > p.desc.max_dist || static_cast<double>(d1) >= p.desc.ratio * static_cast<double>(d2)) continue;
        bool mine = true;  // the best of b's point too, among a's in its window
        for (std::size_t k = 0; k < fa.pts.size() && mine; ++k)
          if (k != i && near(pa[ka][k], pb[kb][best]) && hamming256(&fa.desc[k * 32], &fb.desc[best * 32]) < d1) mine = false;
        if (!mine) continue;
        const double lim = p.self_twin_factor * static_cast<double>(d1) + p.self_twin_slack;
        if (twins && (static_cast<double>(fa.self_dist[i]) <= lim || static_cast<double>(fb.self_dist[best]) <= lim)) continue;
        found.push_back({{pa[ka][i].r, pb[kb][best].r}, d1, ka, kb, fa.pts[i].x, fa.pts[i].y, fb.pts[best].x, fb.pts[best].y});
      }
    }
  std::stable_sort(found.begin(), found.end(), [](const Found& x, const Found& y) { return x.dist < y.dist; });
  std::vector<Found> keep;  // (one of each cluster within 3 px at both ends, as pool_matches)
  for (const Found& f : found) {
    if (static_cast<int>(keep.size()) >= p.max_pool) break;
    const bool dup = std::any_of(keep.begin(), keep.end(), [&f](const Found& k) {
      return k.ka == f.ka && k.kb == f.kb && std::fabs(k.ua - f.ua) < 3.0f && std::fabs(k.va - f.va) < 3.0f && std::fabs(k.ub - f.ub) < 3.0f && std::fabs(k.vb - f.vb) < 3.0f;
    });
    if (!dup) keep.push_back(f);
  }
  rays->clear();
  cells->clear();
  for (const Found& f : keep) {
    rays->push_back(f.m);
    cells->push_back(static_cast<unsigned>(f.ka) * 4096u + static_cast<unsigned>(static_cast<int>(f.va / 81.0f)) * 64u + static_cast<unsigned>(static_cast<int>(f.ua / 81.0f)));
  }
}

// Station b against a, knowing about how b is turned (`delta`) and nothing of where it stood. windowed: the matches within the window too.
inline PairMatch match_turned(const StationRec& a, const StationRec& b, const StationMatchParams& p, const GuideParams& g, MatchScratch* sc, double delta, bool windowed) {
  PairMatch pm;
  std::vector<geom::RayMatch> rays;
  std::vector<unsigned> cells;
  if (windowed) {
    pool_in_window(a, b, p, g, delta, &rays, &cells);
  } else {
    pool_matches(a, b, p, sc, &pm, &rays);
    for (std::size_t i = 0; i < rays.size(); ++i)
      cells.push_back(static_cast<unsigned>(pm.origin[i].ka) * 4096u + static_cast<unsigned>(static_cast<int>(pm.pix[i].va / 81.0f)) * 64u +
                      static_cast<unsigned>(static_cast<int>(pm.pix[i].ua / 81.0f)));
  }
  pm.unique_matches = static_cast<int>(rays.size());
  geom::TwoViewParams tv = p.two_view;
  tv.has_prior = true;
  tv.prior_delta = delta;
  tv.prior_sd_delta = g.sd_turn_rad;
  tv.prior_sd_alpha = 10.0;  // (no opinion of the direction)
  pm.tv = geom::estimate_two_view(rays, tv);
  if (!pm.tv.ok) {
    pm.why = pm.tv.why;
    return pm;
  }
  std::vector<unsigned> in;
  for (std::size_t i = 0; i < rays.size(); ++i)
    if (pm.tv.inlier[i]) in.push_back(cells[i]);
  std::sort(in.begin(), in.end());
  pm.inlier_cells = static_cast<int>(std::unique(in.begin(), in.end()) - in.begin());
  if (pm.inlier_cells < p.min_inlier_cells) {
    pm.why = "inliers in too few places of the pictures";
    return pm;
  }
  if (pm.tv.translation) pm.sweep = check_match(a.sweep, b.sweep, pm.tv.delta, pm.tv.alpha, p.sweep.lambda_lo, p.sweep.lambda_hi, p.sweep);
  if (pm.sweep.veto) {
    pm.why = "vetoed by the sonar sweeps";
    return pm;
  }
  pm.ok = true;
  return pm;
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_GUIDED_MATCH_HPP
