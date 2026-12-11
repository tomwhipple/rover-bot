// pi/slam/floor_seam.hpp: a SEAM is a class of foot, not an obstacle (rover-bot#123, docs/2026-12-10-floor-seam.md). The follower
// (floor_follower.hpp) says "the floor, as the model knows it, stops here" at the first cell row that is not in the model. At a doorway where
// one carpet meets another the model holds only the lab's, the hallway's is "not floor", and the whole opening is a FOOT. This decides, per
// frame, which feet are really the boundary to FLOOR OF ANOTHER KIND. Plain C++, fixed storage, integer cell statistics, no allocation, no
// clock, no pose: a frame's cells and the follower's columns go in, a mask of bands (and the evidence) comes out.
//
// THE RULE, for a run of feet (all must hold; each one is a number in SeamCand and a bit in its `why`):
//   LINE   the feet, projected through the camera model onto the floor plane (BandPoint), lie on ONE STRAIGHT LINE: x = a + b y (x ahead, y left),
//          |b| <= max_slope, at least min_bands inlier bands spanning min_span_m, each within max(line_tol_m, line_tol_rows cell rows) of the line,
//          the inliers a chain with gaps of at most max_gap bands. An object's foot is short or curved; a wall's and a skirting's is straight too,
//          so the line alone is not enough:
//   FAR    what lies beyond the line is FLOOR UNDER ITS OWN MODEL: a provisional prototype (the median cell of the cell rows skip_rows to
//          skip_rows + learn_rows beyond the line, over the run's bands) holds at least far_share_pct of those cells (one second floor, not a
//          texture of several), and it is followed up each band with the follower's own rule (in the prototype, or a gradual change from the
//          reference without drifting far from it) for beyond_m of FLOOR-PLANE distance beyond the line, in at least beyond_share_pct of the
//          bands. A wall above its foot is smooth and goes on as a wall, but it does not do that with TEXTURE.
//   TEXTURE the far side has the carpet's texture: its median t is within [tex_lo_pct, tex_hi_pct] of the near floor's (the model's prototypes' t
//          at least tex_min_t), so a smooth painted wall, a box's face and a glass door are not another carpet.
//   EDGES  no strong VERTICAL structure rises from the line: of the run's inner bands, at most edge_share_pct have a run of edge_rows cell rows in a row
//          with t above edge_t on the far side (a door frame, a leg, a wall's corner, a cable standing up).
// Nothing here is a gate by itself on the body: the stop rules (camera_stop.hpp) treat a seam band as "the floor is certified up to here, and
// no farther" (the leg may come to rest at it, and no no-go capsule is made of it); everything else about the feet stays as it was.
#ifndef ROVER_SLAM_FLOOR_SEAM_HPP
#define ROVER_SLAM_FLOOR_SEAM_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>

#include "camera_range.hpp"
#include "floor_follower.hpp"

namespace rover {
namespace slam {

struct SeamParams {
  bool enabled = false;  // (set from slam_floor_seam; off the layer is exactly what it was)
  // The feet considered: from the lens, in the camera's frame (the stop rules act on a foot only inside trust_m = 1.0 m).
  double near_m = 0.45, far_m = 1.6;
  int min_bands = 8;
  int max_gap = 2;
  double min_span_m = 0.30;
  double max_slope = 1.5;
  double line_tol_m = 0.03, line_tol_rows = 0.75;
  int inlier_min_pct = 75;          // of the run's candidate bands (the feet in the run's span)
  int skip_rows = 2, learn_rows = 4;
  int far_share_pct = 75;
  double beyond_m = 0.45;           // floor-plane distance followed beyond the line (less where the picture ends first: see min_beyond_view_m)
  double min_beyond_view_m = 0.25;  // the picture must show at least this much floor beyond the line, or the far side cannot be judged
  int beyond_share_pct = 70;
  int tex_lo_pct = 60, tex_hi_pct = 400;
  int tex_min_t = 6;
  int edge_t = 60, edge_rows = 6, edge_share_pct = 10;
  int aniso_rows = 8, aniso_max = 1000;  // (1000: off until the evidence sets it)
};

constexpr int kSeamMaxCands = 3;

// What one candidate line showed: every number the rule reads, accepted or not (the tools print them).
struct SeamCand {
  int b0 = 0, b1 = 0, n_in = 0, n_cand = 0;
  double a = 0, b = 0, rms_m = 0, span_m = 0, foot_x_min = 0, foot_x_max = 0;
  int far_aniso = 0;                 // across-the-bands change / up-the-band change of the far cells' brightness (x 1; 100 would be 100 times)
  int far_y = 0, far_cu = 0, far_cv = 0, far_t = 0, far_share = 0;  // the provisional prototype and the share of its cells it holds (percent)
  double beyond_m = 0;               // the median floor-plane distance followed beyond the line
  int beyond_share = 0, edge_share = 0, near_t = 0;
  std::uint32_t why = 0;             // bit set = that test failed (SeamCand::kWhy*)
  bool seam = false;
  enum : std::uint32_t { kWhyLine = 1, kWhyFarModel = 2, kWhyBeyond = 4, kWhyTexture = 8, kWhyEdges = 16, kWhyView = 32 };
};

struct SeamResult {
  int n = 0;                                 // candidates evaluated
  SeamCand cand[kSeamMaxCands];
  std::uint8_t seam[kFloorBands] = {};       // 1: this band's foot is a seam
  int n_seam_bands = 0;
  double seam_range_m = 0;                   // the nearest seam foot (from the lens; 0 with none)
  void clear() { *this = SeamResult(); }
};

namespace seam_detail {

inline int median_of(int* v, int n) {
  if (n <= 0) return 0;
  std::nth_element(v, v + n / 2, v + n);
  return v[n / 2];
}

}  // namespace seam_detail

// `pts` are the bands' places (camera_band_points). Fills `out` (cleared first). Cost: a few thousand integer operations on the frame's cells and
// the pair search over the feet, nothing when there are fewer than min_bands feet.
inline void floor_seam_classify(const FloorFeatures& f, const FloorColumns& cols, const FloorModel& model, const FloorGeometry& g, const FloorParams& fp,
                                const SeamParams& sp, const BandPoint* pts, SeamResult* out) {
  out->clear();
  if (!sp.enabled || model.empty() || cols.bands <= 0) return;
  const int nb = std::min(cols.bands, kFloorBands), nr = std::min(f.rows, g.rows);
  // The eligible feet.
  bool avail[kFloorBands];
  int n_av = 0;
  for (int b = 0; b < nb; ++b) {
    avail[b] = cols.state[b] == kFloorFoot && cols.foot[b] >= 1 && pts[b].kind == kFloorFoot && pts[b].x >= sp.near_m && pts[b].x <= sp.far_m;
    n_av += avail[b] ? 1 : 0;
  }
  for (int round = 0; round < kSeamMaxCands && n_av >= sp.min_bands; ++round) {
    // The line with the most inliers over the pairs of feet (a deterministic consensus: the bands are in order, so a pair far enough apart is a line).
    int best_n = 0, bi = -1, bj = -1;
    double best_a = 0, best_b = 0;
    int idx[kFloorBands], ni = 0;
    for (int b = 0; b < nb; ++b)
      if (avail[b]) idx[ni++] = b;
    auto tol_at = [&](int band) {
      const int r = std::max(0, std::min(static_cast<int>(cols.foot[band]), g.rows - 1));
      const double step = std::max(1e-3, g.d_far[r] - g.d_near[r]);
      return std::max(sp.line_tol_m, sp.line_tol_rows * step);
    };
    for (int i = 0; i < ni; ++i) {
      for (int j = i + sp.min_bands - 1; j < ni; ++j) {
        const BandPoint& p = pts[idx[i]];
        const BandPoint& q = pts[idx[j]];
        const double dy = static_cast<double>(q.y) - static_cast<double>(p.y);
        if (std::fabs(dy) < 1e-4) continue;
        const double b = (static_cast<double>(q.x) - static_cast<double>(p.x)) / dy;
        if (std::fabs(b) > sp.max_slope) continue;
        const double a = static_cast<double>(p.x) - b * static_cast<double>(p.y);
        int cnt = 0;
        for (int k = 0; k < ni; ++k) {
          const BandPoint& r = pts[idx[k]];
          if (std::fabs(static_cast<double>(r.x) - a - b * static_cast<double>(r.y)) <= tol_at(idx[k])) ++cnt;
        }
        if (cnt > best_n) {
          best_n = cnt;
          best_a = a;
          best_b = b;
          bi = i;
          bj = j;
        }
      }
    }
    if (bi < 0 || best_n < sp.min_bands) break;
    // Refit by least squares on the inliers, and take the longest chain of them with gaps of at most max_gap bands.
    double a = best_a, b = best_b;
    bool in[kFloorBands] = {};
    for (int pass = 0; pass < 2; ++pass) {
      double sy = 0, sx = 0, syy = 0, syx = 0;
      int n = 0;
      for (int k = 0; k < ni; ++k) {
        const BandPoint& r = pts[idx[k]];
        const bool ok = std::fabs(static_cast<double>(r.x) - a - b * static_cast<double>(r.y)) <= tol_at(idx[k]);
        in[idx[k]] = ok;
        if (!ok) continue;
        sy += r.y;
        sx += r.x;
        syy += static_cast<double>(r.y) * r.y;
        syx += static_cast<double>(r.y) * r.x;
        ++n;
      }
      if (n < 2) break;
      const double den = n * syy - sy * sy;
      if (std::fabs(den) < 1e-9) break;
      b = (n * syx - sy * sx) / den;
      a = (sx - b * sy) / n;
    }
    (void)bj;
    // the chain
    int c_best_lo = -1, c_best_hi = -1, c_best_n = 0;
    {
      int lo = -1, last = -1, cnt = 0;
      for (int k = 0; k <= ni; ++k) {
        const int band = k < ni ? idx[k] : 1 << 20;
        const bool ok = k < ni && in[band];
        if (k < ni && !ok) continue;
        if (lo >= 0 && (k == ni || band - last > sp.max_gap + 1)) {
          if (cnt > c_best_n) {
            c_best_n = cnt;
            c_best_lo = lo;
            c_best_hi = last;
          }
          lo = -1;
          cnt = 0;
        }
        if (k == ni) break;
        if (lo < 0) lo = band;
        last = band;
        ++cnt;
      }
    }
    SeamCand& c = out->cand[out->n];
    c = SeamCand();
    if (c_best_n < sp.min_bands) break;
    c.b0 = c_best_lo;
    c.b1 = c_best_hi;
    c.n_in = c_best_n;
    c.a = a;
    c.b = b;
    // every eligible foot inside the chain's span: the inliers' share of them
    int cand_in_span = 0;
    double ymin = 1e9, ymax = -1e9, xmin = 1e9, xmax = -1e9, ss = 0;
    bool chain[kFloorBands] = {};
    for (int k = 0; k < ni; ++k) {
      const int band = idx[k];
      if (band < c.b0 || band > c.b1) continue;
      ++cand_in_span;
      if (!in[band]) continue;
      chain[band] = true;
      const BandPoint& r = pts[band];
      ymin = std::min(ymin, static_cast<double>(r.y));
      ymax = std::max(ymax, static_cast<double>(r.y));
      xmin = std::min(xmin, static_cast<double>(r.x));
      xmax = std::max(xmax, static_cast<double>(r.x));
      const double e = static_cast<double>(r.x) - a - b * static_cast<double>(r.y);
      ss += e * e;
    }
    c.n_cand = cand_in_span;
    c.rms_m = std::sqrt(ss / std::max(1, c_best_n));
    c.span_m = std::hypot(ymax - ymin, b * (ymax - ymin));
    c.foot_x_min = xmin;
    c.foot_x_max = xmax;
    // consumed either way: the next round looks at the other feet
    for (int band = 0; band < nb; ++band)
      if (chain[band]) {
        avail[band] = false;
        --n_av;
      }
    ++out->n;
    if (c.span_m < sp.min_span_m || c.n_in * 100 < sp.inlier_min_pct * c.n_cand || std::fabs(b) > sp.max_slope) {
      c.why |= SeamCand::kWhyLine;
      continue;
    }
    // ---- the far side ----
    int vy[kFloorBands * 8], vcu[kFloorBands * 8], vcv[kFloorBands * 8], vt[kFloorBands * 8];
    int nv = 0;
    int nt[kFloorBands];
    int nn = 0;
    bool view_ok = true;
    for (int band = c.b0; band <= c.b1; ++band) {
      if (!chain[band]) continue;
      const int r0 = cols.foot[band] + sp.skip_rows;
      if (r0 + sp.learn_rows > nr) {
        view_ok = false;
        break;
      }
      for (int r = r0; r < r0 + sp.learn_rows && nv < kFloorBands * 8; ++r) {
        vy[nv] = f.y[r][band];
        vcu[nv] = f.cu[r][band];
        vcv[nv] = f.cv[r][band];
        vt[nv] = f.t[r][band];
        ++nv;
      }
      nt[nn] = f.t[0][band];
      ++nn;
    }
    const double d_end = g.d_far[nr - 1];
    if (!view_ok || nv == 0 || d_end - c.foot_x_max < sp.min_beyond_view_m) {
      c.why |= SeamCand::kWhyView;
      continue;
    }
    {
      int ty[kFloorBands * 8], tcu[kFloorBands * 8], tcv[kFloorBands * 8], tt[kFloorBands * 8];
      for (int i = 0; i < nv; ++i) {
        ty[i] = vy[i];
        tcu[i] = vcu[i];
        tcv[i] = vcv[i];
        tt[i] = vt[i];
      }
      c.far_y = seam_detail::median_of(ty, nv);
      c.far_cu = seam_detail::median_of(tcu, nv);
      c.far_cv = seam_detail::median_of(tcv, nv);
      c.far_t = seam_detail::median_of(tt, nv);
      c.near_t = seam_detail::median_of(nt, nn);
    }
    FloorProto q;
    q.y = static_cast<std::int16_t>(c.far_y);
    q.cu = static_cast<std::int16_t>(c.far_cu);
    q.cv = static_cast<std::int16_t>(c.far_cv);
    q.t = static_cast<std::int16_t>(c.far_t);
    int held = 0;
    for (int i = 0; i < nv; ++i) held += floor_in_proto(fp, q, vy[i], vcu[i], vcv[i], vt[i]) ? 1 : 0;
    c.far_share = held * 100 / nv;
    if (c.far_share < sp.far_share_pct) c.why |= SeamCand::kWhyFarModel;
    // texture: the far side's against the near floor's (the model's prototypes, and the bands' own nearest cells for the scale)
    {
      int mt = 0, nm = 0;
      for (int i = 0; i < model.size(); ++i) {
        mt += model.proto(i).t;
        ++nm;
      }
      const int model_t = nm > 0 ? mt / nm : 0;
      const int ref_t = std::max(1, std::max(model_t, c.near_t));
      if (c.far_t < sp.tex_min_t || c.far_t * 100 < sp.tex_lo_pct * ref_t || c.far_t * 100 > sp.tex_hi_pct * ref_t) c.why |= SeamCand::kWhyTexture;
    }
    // follow it up each band, with the follower's own rule on the provisional prototype
    double beyond[kFloorBands];
    int nbey = 0, enough = 0, n_edge = 0, n_inner = 0;
    for (int band = c.b0; band <= c.b1; ++band) {
      if (!chain[band]) continue;
      const int r0 = cols.foot[band] + sp.skip_rows;
      int ry = q.y, rcu = q.cu, rcv = q.cv, rt = q.t;
      bool fl[kFloorRows] = {};
      int rf = nr;
      for (int r = r0; r < nr; ++r) {
        const int y = f.y[r][band], cu = f.cu[r][band], cv = f.cv[r][band], t = f.t[r][band];
        bool like = floor_in_proto(fp, q, y, cu, cv, t);
        if (!like) {
          const bool chroma_ok = std::abs(cu - rcu) <= fp.step_c && std::abs(cv - rcv) <= fp.step_c;
          const int dy = y - ry;
          const bool yok = dy >= 0 ? dy <= fp.step_y : -dy <= fp.step_y_dark;
          const bool step = chroma_ok && yok && t - rt <= fp.step_t;
          const bool drift = std::abs(y - q.y) <= fp.drift_y && std::abs(cu - q.cu) <= fp.drift_c && std::abs(cv - q.cv) <= fp.drift_c && t - q.t <= fp.drift_t;
          like = step && drift;
        }
        fl[r] = like;
        if (like) {
          ry += (y - ry) >> fp.ref_shift;
          rcu += (cu - rcu) >> fp.ref_shift;
          rcv += (cv - rcv) >> fp.ref_shift;
          rt += (t - rt) >> fp.ref_shift;
        }
      }
      for (int r = r0; r + fp.persist_win <= nr && rf == nr; ++r) {
        if (fl[r]) continue;
        int cnt = 0;
        for (int j = 0; j < fp.persist_win; ++j) cnt += fl[r + j] ? 0 : 1;
        if (cnt >= fp.persist_need) rf = r;
      }
      const double d_foot = g.band_near(band, cols.foot[band]);
      const double d_to = rf >= nr ? g.d_far[nr - 1] : g.band_near(band, rf);
      beyond[nbey++] = d_to - d_foot;
      const double need = std::min(sp.beyond_m, 0.8 * (g.d_far[nr - 1] - d_foot));
      if (d_to - d_foot >= need) ++enough;
      // vertical structure on the far side, in the band's followed rows; the run's two end bands are the corners and are left out
      if (band > c.b0 && band < c.b1) {
        ++n_inner;
        int run = 0, best = 0;
        for (int r = r0; r < std::min(rf, nr); ++r) {
          run = f.t[r][band] > sp.edge_t ? run + 1 : 0;
          best = std::max(best, run);
        }
        if (best >= sp.edge_rows) ++n_edge;
      }
    }
    {
      int tmp[kFloorBands];
      for (int i = 0; i < nbey; ++i) tmp[i] = static_cast<int>(beyond[i] * 1000.0);
      c.beyond_m = seam_detail::median_of(tmp, nbey) / 1000.0;
    }
    // ANISOTROPY: carpet's cells vary alike across and up the picture; wood grain, a board's edge, a wall's features are vertical streaks (they vary
    // across the bands and hardly up a band). H = mean |y difference| between adjacent bands, V = between adjacent rows, over the far cells.
    {
      int sh = 0, sv = 0, nh = 0, nv2 = 0;
      for (int band = c.b0; band < c.b1; ++band) {
        if (!chain[band] || !chain[band + 1]) continue;
        const int r0 = cols.foot[band] + sp.skip_rows;
        for (int r = r0; r < std::min(r0 + sp.aniso_rows, nr - 1); ++r) {
          sh += std::abs(f.y[r][band + 1] - f.y[r][band]);
          ++nh;
          sv += std::abs(f.y[r + 1][band] - f.y[r][band]);
          ++nv2;
        }
      }
      c.far_aniso = nh > 0 && nv2 > 0 ? (sh * 100 / nh) / (sv / nv2 + 1) : 0;  // percent: 100 = as much across as up
      if (c.far_aniso > sp.aniso_max) c.why |= SeamCand::kWhyEdges;
    }
    c.beyond_share = nbey > 0 ? enough * 100 / nbey : 0;
    if (c.beyond_share < sp.beyond_share_pct) c.why |= SeamCand::kWhyBeyond;
    c.edge_share = n_inner > 0 ? n_edge * 100 / n_inner : 0;
    if (c.edge_share > sp.edge_share_pct) c.why |= SeamCand::kWhyEdges;
    if (c.why == 0) {
      c.seam = true;
      for (int band = c.b0; band <= c.b1; ++band) {
        if (!chain[band]) continue;
        out->seam[band] = 1;
        ++out->n_seam_bands;
        const double x = static_cast<double>(pts[band].x);
        if (out->seam_range_m == 0 || x < out->seam_range_m) out->seam_range_m = x;
      }
    }
  }
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_FLOOR_SEAM_HPP
