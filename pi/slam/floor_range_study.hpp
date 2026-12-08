// pi/slam/floor_range_study.hpp: `slam-replay --range-csv FILE` (with --map --floor): for every frame the camera layer dealt with, one line
// "F" (time, status, the pose, the pan, the sonar around it) and one line "B" per band (what the follower said, and the floor point it is at
// for the LEVEL camera and for the camera as the layer has it, the measured mount at the pan when slam_cam_mount = pan). tools/range_study.py
// reads it. A FloorObserver, so it sees what the layer saw; it changes nothing (docs/2026-12-07-camera-range.md).
#ifndef ROVER_SLAM_FLOOR_RANGE_STUDY_HPP
#define ROVER_SLAM_FLOOR_RANGE_STUDY_HPP

#include <cstdio>

#include "camera_range.hpp"
#include "floor_layer.hpp"

namespace rover {
namespace slam {

class RangeStudyWriter : public FloorObserver {
 public:
  // `next` gets everything too (the overlay writer).
  RangeStudyWriter(std::FILE* f, FloorObserver* next, const CameraConfig& level) : f_(f), next_(next), level_cfg_(level) {
    level_cfg_.mounted = false;
    level_cfg_.tilt_deg = 0;
  }
  void on_floor_context(std::int64_t t_ns, const FloorContext& c) override {
    ctx_ = c;
    if (next_ != nullptr) next_->on_floor_context(t_ns, c);
  }
  void on_floor_frame(std::int64_t t_ns, const char* status, const FloorColumns* cols, const FloorGeometry& geom) override {
    if (next_ != nullptr) next_->on_floor_frame(t_ns, status, cols, geom);
    std::fprintf(f_, "F %lld %s %d %.5f %.4f %.4f %.5f %.1f %d %d\n", static_cast<long long>(t_ns / 1000000), status, cols != nullptr ? 1 : 0,
                 ctx_.pan_rad, ctx_.x, ctx_.y, ctx_.heading, ctx_.sonar_cm, ctx_.sonar_n, ctx_.have_pose ? 1 : 0);
    if (cols == nullptr) return;
    if (geom.w != lw_ || geom.h != lh_) {
      level_ = CameraModel(level_cfg_, geom.w, geom.h);
      lw_ = geom.w;
      lh_ = geom.h;
    }
    BandPoint lv[kFloorBands], mt[kFloorBands];
    camera_band_points(*cols, geom, level_, lv);
    camera_band_points(*cols, geom, geom.cam, mt);
    for (int b = 0; b < cols->bands; ++b)
      std::fprintf(f_, "B %lld %d %d %d %d %.4f %.4f %.4f %.4f\n", static_cast<long long>(t_ns / 1000000), b, static_cast<int>(cols->state[b]),
                   static_cast<int>(cols->foot[b]), static_cast<int>(cols->reach[b]), static_cast<double>(lv[b].x), static_cast<double>(lv[b].y),
                   static_cast<double>(mt[b].x), static_cast<double>(mt[b].y));
  }

 private:
  std::FILE* f_;
  FloorObserver* next_;
  CameraConfig level_cfg_;
  CameraModel level_;
  int lw_ = 0, lh_ = 0;
  FloorContext ctx_;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_FLOOR_RANGE_STUDY_HPP
