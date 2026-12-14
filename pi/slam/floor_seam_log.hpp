// pi/slam/floor_seam_log.hpp: what the seam classifier (floor_seam.hpp) said of every frame the camera layer followed, as a CSV for the
// evidence tools (tools/seam_study.py). A FloorObserver, a tool's hook: never on the rover.
//   F,ms,status,x,y,heading,pan,n_foot,n_cand,n_seam_bands,corr_foot_m,corr_foot_band,corr_foot_seam,corr_seam_bands,seam_range_m,corr_seam_m
//   C,ms,i,b0,b1,n_in,n_cand,a,b,rms_m,span_m,foot_x_min,foot_x_max,far_y,far_cu,far_cv,far_t,far_share,beyond_m,beyond_share,edge_share,near_t,why,seam
// "corr" is the body's corridor (FloorConfig::corridor_half_m about the head's heading): the nearest foot in it, whether that band is a seam,
// how many seam bands fall in it, and the nearest of those (m from the lens, 0: none).
#ifndef ROVER_SLAM_FLOOR_SEAM_LOG_HPP
#define ROVER_SLAM_FLOOR_SEAM_LOG_HPP

#include <cmath>
#include <cstdint>
#include <cstdio>

#include "camera_range.hpp"
#include "floor_layer.hpp"
#include "seam_probe.hpp"

namespace rover {
namespace slam {

class SeamLog : public FloorObserver {
 public:
  SeamLog(const FloorLayer* layer, std::FILE* out, FloorObserver* next) : layer_(layer), out_(out), next_(next) {}

  void on_floor_context(std::int64_t t_ns, const FloorContext& c) override {
    ctx_ = c;
    if (next_ != nullptr) next_->on_floor_context(t_ns, c);
  }

  void on_floor_frame(std::int64_t t_ns, const char* status, const FloorColumns* cols, const FloorGeometry& geom) override {
    if (next_ != nullptr) next_->on_floor_frame(t_ns, status, cols, geom);
    if (cols == nullptr) return;
    const SeamResult& s = layer_->last_seam();
    BandPoint pts[kFloorBands];
    camera_band_points(*cols, geom, geom.cam, pts);
    const double half = layer_->config().corridor_half_m;
    const double rel = (geom.cam.mounted() ? geom.cam.config().mount.gain : 1.0) * ctx_.pan_rad;
    const CorridorRange cr = corridor_range(pts, cols->bands, rel, 0.0, half);
    int corr_seam = 0;
    double corr_seam_m = 0;
    const double c = std::cos(rel), sn = std::sin(rel);
    for (int b = 0; b < cols->bands; ++b) {
      if (!s.seam[b]) continue;
      const double ax = c * pts[b].x - sn * pts[b].y, ay = sn * pts[b].x + c * pts[b].y;
      if (std::fabs(ay) > half) continue;
      ++corr_seam;
      if (corr_seam_m == 0 || ax < corr_seam_m) corr_seam_m = ax;
    }
    // The creeping probe's test on this frame (seam_probe.hpp): the corridor's feet, its clear bands, the feet with upright structure above, and the verdict.
    int up = 0, tex = 0, soft = 0;
    for (int b = 0; b < cols->bands; ++b) {
      if (pts[b].kind != kFloorFoot || std::fabs(sn * pts[b].x + c * pts[b].y) > half) continue;
      if (pts[b].soft) ++soft;
      if (layer_->foot_up(b)) ++up;
      if (layer_->foot_tex(b)) ++tex;
    }
    CameraRangeIn in;
    in.foot = cr.foot;
    in.bands_foot = cr.bands_foot;
    in.bands_clear = cr.bands_clear;
    in.foot_up_bands = up;
    in.foot_tex_bands = tex;
    in.foot_soft_bands = soft;
    const bool qual = seam_probe_v1_rule(in);                           // the old v1 rule, for comparison only
    const bool qual2 = seam_probe_qualifies(SeamProbeParams(), in);  // the trigger on this frame (soft only under --floor-param model=2; the explorer also asks `frames` in a row)
    const long long ms = static_cast<long long>(t_ns / 1000000);
    std::fprintf(out_, "F,%lld,%s,%.4f,%.4f,%.5f,%.5f,%d,%d,%d,%.3f,%d,%d,%d,%.3f,%.3f,%d,%d,%d,%d,%d,%d,%d\n", ms, status, ctx_.x, ctx_.y, ctx_.heading, ctx_.pan_rad, cols->n_foot,
                 s.n, s.n_seam_bands, cr.foot ? cr.range_m : 0.0, cr.foot_band, cr.foot && cr.foot_band >= 0 && s.seam[cr.foot_band] ? 1 : 0, corr_seam,
                 s.seam_range_m, corr_seam_m, cr.bands_foot, cr.bands_clear, up, qual ? 1 : 0, tex, soft, qual2 ? 1 : 0);
    for (int i = 0; i < s.n; ++i) {
      const SeamCand& k = s.cand[i];
      std::fprintf(out_, "C,%lld,%d,%d,%d,%d,%d,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%d,%d,%d,%d,%d,%.3f,%d,%d,%d,%u,%d,%d\n", ms, i, k.b0, k.b1, k.n_in, k.n_cand, k.a, k.b,
                   k.rms_m, k.span_m, k.foot_x_min, k.foot_x_max, k.far_y, k.far_cu, k.far_cv, k.far_t, k.far_share, k.beyond_m, k.beyond_share, k.edge_share,
                   k.near_t, static_cast<unsigned>(k.why), k.seam ? 1 : 0, k.far_aniso);
    }
  }

 private:
  const FloorLayer* layer_;
  std::FILE* out_;
  FloorObserver* next_;
  FloorContext ctx_;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_FLOOR_SEAM_LOG_HPP
