// pi/slam/floor_replay.hpp: the camera's floor for slam-replay and the tests: a FrameTap (replay.hpp) that offers each frame's JPEG to a
// FloorFeed, and passes it on to another tap (the keyframe probe) when there is one.
#ifndef ROVER_SLAM_FLOOR_REPLAY_HPP
#define ROVER_SLAM_FLOOR_REPLAY_HPP

#include <cstdio>
#include <cstdlib>
#include <string>

#include "floor_draw.hpp"
#include "floor_feed.hpp"
#include "replay.hpp"

namespace rover {
namespace slam {

class FloorReplayTap : public FrameTap {
 public:
  explicit FloorReplayTap(FloorFeed* feed, FrameTap* next = nullptr, FloorOverlayWriter* pictures = nullptr)
      : feed_(feed), next_(next), pictures_(pictures) {}
  void on_frame(std::int64_t t_ns, const unsigned char* jpeg, std::size_t n, const unsigned char* grey, int w, int h) override {
    if (next_ != nullptr) next_->on_frame(t_ns, jpeg, n, grey, w, h);
    if (pictures_ != nullptr) pictures_->remember(t_ns, jpeg, n);
    feed_->offer(t_ns, jpeg, n);
  }

 private:
  FloorFeed* feed_;
  FrameTap* next_;
  FloorOverlayWriter* pictures_;
};

// "name=value" for one of the camera layer's settings (FloorConfig and FloorParams); false when the name or value is not one.
inline bool set_floor_param(FloorConfig* c, const std::string& kv) {
  const std::size_t eq = kv.find('=');
  if (eq == std::string::npos) return false;
  const std::string k = kv.substr(0, eq);
  char* end = nullptr;
  const double d = std::strtod(kv.c_str() + eq + 1, &end);
  if (end == kv.c_str() + eq + 1 || *end != '\0') return false;
  const int i = static_cast<int>(d);
  FloorParams& p = c->follower;
  if (k == "in_y") p.in_y = i;
  else if (k == "in_y_dark") p.in_y_dark = i;
  else if (k == "in_c") p.in_c = i;
  else if (k == "in_t") p.in_t = i;
  else if (k == "step_y") p.step_y = i;
  else if (k == "step_c") p.step_c = i;
  else if (k == "step_t") p.step_t = i;
  else if (k == "drift_y") p.drift_y = i;
  else if (k == "drift_c") p.drift_c = i;
  else if (k == "persist_win") p.persist_win = i;
  else if (k == "persist_need") p.persist_need = i;
  else if (k == "patch_rows") p.patch_rows = i;
  else if (k == "expose_pct") p.expose_pct = i;
  else if (k == "expose_share_pct") p.expose_share_pct = i;
  else if (k == "model") p.model = i;  // 1: v1, 2: v2 (floor_follower.hpp FloorParams)
  else if (k == "wb_c") p.wb_c = i;
  else if (k == "wb_max") p.wb_max = i;
  else if (k == "soft_c") p.soft_c = i;
  else if (k == "soft_t") p.soft_t = i;
  else if (k == "soft_lo") p.soft_lo = i;
  else if (k == "soft_hi") p.soft_hi = i;
  else if (k == "soft_clip") p.soft_clip = i;
  else if (k == "soft_rows") p.soft_rows = i;
  else if (k == "max_range_m") p.max_range_m = d;
  else if (k == "period_s") c->period_s = d;
  else if (k == "tilt_sigma_deg") c->tilt_sigma_deg = d;
  else if (k == "tilt_deg") c->camera.tilt_deg = d;
  else if (k == "height_m") c->camera.height_m = d;
  else if (k == "free_w0") c->free_w0 = i;
  else if (k == "foot_w0") c->foot_w0 = i;
  else if (k == "cam_lo") c->cam_lo = i;
  else if (k == "cam_hi") c->cam_hi = i;
  else if (k == "hold_at") c->hold_at = i;
  else if (k == "max_mark_m") c->max_mark_m = d;
  else if (k == "blur_dps") c->blur_dps = d;
  else if (k == "mismatch_min") c->mismatch_min = d;
  else if (k == "cert_clear_m") c->cert_clear_m = d;
  else if (k == "drive_along_m") c->drive_along_m = d;
  else if (k == "camera_ahead_m") c->camera_ahead_m = d;
  else if (k == "far_confirm_m") c->far_confirm_m = d;
  else if (k == "far_floor") c->far_floor = i;
  else if (k == "corridor_half_m") c->corridor_half_m = d;
  else if (k == "declare_strip") c->declare_strip = i != 0;
  else if (k == "strip_seen") c->strip_seen = i != 0;
  else if (k == "strip_near_m") c->strip_near_m = d;
  else if (k == "sonar_certifies") c->sonar_certifies = i != 0;
  else if (k == "start_frames") c->start_frames = i;
  else if (k == "start_floor_only") c->start_floor_only = i != 0;
  else if (k == "seam") c->seam.enabled = i != 0;
  else if (k == "seam_act") c->seam_act = i != 0;
  else if (k == "seam_near_m") c->seam.near_m = d;
  else if (k == "seam_far_m") c->seam.far_m = d;
  else if (k == "seam_min_bands") c->seam.min_bands = i;
  else if (k == "seam_max_gap") c->seam.max_gap = i;
  else if (k == "seam_min_span_m") c->seam.min_span_m = d;
  else if (k == "seam_max_slope") c->seam.max_slope = d;
  else if (k == "seam_line_tol_m") c->seam.line_tol_m = d;
  else if (k == "seam_line_tol_rows") c->seam.line_tol_rows = d;
  else if (k == "seam_inlier_min_pct") c->seam.inlier_min_pct = i;
  else if (k == "seam_skip_rows") c->seam.skip_rows = i;
  else if (k == "seam_learn_rows") c->seam.learn_rows = i;
  else if (k == "seam_far_share_pct") c->seam.far_share_pct = i;
  else if (k == "seam_beyond_m") c->seam.beyond_m = d;
  else if (k == "seam_min_beyond_view_m") c->seam.min_beyond_view_m = d;
  else if (k == "seam_beyond_share_pct") c->seam.beyond_share_pct = i;
  else if (k == "seam_tex_lo_pct") c->seam.tex_lo_pct = i;
  else if (k == "seam_tex_hi_pct") c->seam.tex_hi_pct = i;
  else if (k == "seam_tex_min_t") c->seam.tex_min_t = i;
  else if (k == "seam_aniso_max") c->seam.aniso_max = i;
  else if (k == "seam_aniso_rows") c->seam.aniso_rows = i;
  else if (k == "seam_edge_t") c->seam.edge_t = i;
  else if (k == "seam_edge_rows") c->seam.edge_rows = i;
  else if (k == "seam_edge_share_pct") c->seam.edge_share_pct = i;
  else return false;
  return true;
}

inline void print_floor_summary(std::FILE* f, const Mapper& m, const FloorFeed& feed, bool timing) {
  const FloorLayer* l = m.floor();
  if (l == nullptr) return;
  const FloorStats& s = l->stats();
  const FloorFeedStats& fs = feed.stats();
  std::fprintf(f, "floor            %llu frames offered, %llu taken, %llu decode failures; %llu followed and put on the map; model %d prototypes\n",
               static_cast<unsigned long long>(fs.seen), static_cast<unsigned long long>(fs.taken), static_cast<unsigned long long>(fs.decode_failures),
               static_cast<unsigned long long>(s.used), l->model().size());
  std::fprintf(f, "floor skipped    no pose %llu, LOST %llu, blur %llu, no model %llu, model does not describe the floor %llu, geometry %llu, pending overflow %llu\n",
               static_cast<unsigned long long>(s.skip_no_pose), static_cast<unsigned long long>(s.skip_lost), static_cast<unsigned long long>(s.skip_blur),
               static_cast<unsigned long long>(s.skip_no_model), static_cast<unsigned long long>(s.skip_mismatch),
               static_cast<unsigned long long>(s.skip_geometry), static_cast<unsigned long long>(s.dropped_pending));
  std::fprintf(f, "floor learned    %llu patches by sonar certificate, %llu by driving over them\n", static_cast<unsigned long long>(s.learned_sonar),
               static_cast<unsigned long long>(s.learned_drive));
  if (l->config().start_floor_only)
    std::fprintf(f, "floor start      %d frames declared, %llu with something standing in the patch, left out (the last: %d cells in %d bands)\n", l->start_used(),
                 static_cast<unsigned long long>(s.start_things), l->start_patch().cells, l->start_patch().bands);
  std::fprintf(f, "floor bands      %llu with a foot, %llu followed to the limit, %llu unknown; cells: %llu free, %llu foot marks, %llu free over a held sonar cell (not lowered), %llu fused cells changed\n",
               static_cast<unsigned long long>(s.bands_foot), static_cast<unsigned long long>(s.bands_clear), static_cast<unsigned long long>(s.bands_unknown),
               static_cast<unsigned long long>(s.cells_free), static_cast<unsigned long long>(s.cells_foot), static_cast<unsigned long long>(s.cells_contested),
               static_cast<unsigned long long>(s.cells_changed));
  if (timing && s.timed > 0 && fs.timed > 0)
    std::fprintf(f, "floor cost       decode %.1f us, cells %.1f us, follow+marks %.1f us (follow alone %.1f us) per frame taken (mean); decode max %.1f us\n",
                 static_cast<double>(fs.decode_ns_sum) / static_cast<double>(fs.timed) / 1e3, static_cast<double>(fs.features_ns_sum) / static_cast<double>(fs.timed) / 1e3,
                 static_cast<double>(s.ns_sum) / static_cast<double>(s.timed) / 1e3, static_cast<double>(s.ns_follow_sum) / static_cast<double>(s.timed) / 1e3,
                 static_cast<double>(fs.decode_ns_max) / 1e3);
  if (timing && s.seam_frames > 0)
    std::fprintf(f, "floor seam       the classifier ran on %llu frames (found a seam in %llu): %.1f us per frame it ran on, %.1f us per frame taken (mean)\n",
                 static_cast<unsigned long long>(s.seam_frames), static_cast<unsigned long long>(s.seam_found),
                 static_cast<double>(s.ns_seam_sum) / static_cast<double>(s.seam_frames) / 1e3,
                 s.timed > 0 ? static_cast<double>(s.ns_seam_sum) / static_cast<double>(s.timed) / 1e3 : 0.0);
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_FLOOR_REPLAY_HPP
