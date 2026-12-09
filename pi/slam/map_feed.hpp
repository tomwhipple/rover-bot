// pi/slam/map_feed.hpp: the glue between the library and the mapper: a ResultSink that hands each frame's
// pose to the mapper, and a StateTap that hands it every State's range and pan. The pose is the odometry
// filter's, or (for scoring the map apart from the odometry) the twin's true pose in the first frame's axes.
// Keeps the path (one point per frame) for the image of where the rover went.
#ifndef ROVER_SLAM_MAP_FEED_HPP
#define ROVER_SLAM_MAP_FEED_HPP

#include <cmath>
#include <unordered_map>
#include <vector>

#include "map_files.hpp"
#include "map_score.hpp"
#include "map_service.hpp"  // map_config_from: the one place the mapper's settings come from the library's
#include "mapper.hpp"
#include "slam_lib.hpp"
#include "tof_record.hpp"

namespace rover {
namespace slam {

class MapFeed : public ResultSink, public StateTap, public TofTap {
 public:
  void on_tof(const TofFrame& f) override { mapper_->on_tof_frame(f); }
  explicit MapFeed(Mapper* m) : mapper_(m) {}

  // A twin's truth rows (truth.csv, keyed by the frame's boot-clock ns): they give the frames' true poses for
  // scoring, and with true_poses the mapper is fed them in place of the filter's.
  void set_truth(const std::vector<TruthRow>& rows, bool true_poses) {
    truth_.clear();
    for (const TruthRow& r : rows) truth_[r.t_ns] = r;
    true_poses_ = true_poses;
  }

  void on_result(const FrameResult& r) override {
    PoseIn p;
    const TruthRow* t = nullptr;
    if (!truth_.empty()) {
      const auto it = truth_.find(r.t_ns);
      if (it != truth_.end()) t = &it->second;
    }
    if (t != nullptr && !have_origin_ && r.odom.valid) {
      origin_ = *t;
      have_origin_ = true;
    }
    if (t != nullptr && have_origin_) frames_.push_back(*t);
    if (true_poses_) {
      if (t == nullptr || !have_origin_) return;
      const double c = std::cos(-origin_.yaw), s = std::sin(-origin_.yaw);
      const double dx = t->x - origin_.x, dy = t->y - origin_.y;
      p.t_ns = r.t_ns;
      p.valid = true;
      p.x = c * dx - s * dy;
      p.y = s * dx + c * dy;
      const double h = wrap(t->yaw - origin_.yaw);
      p.heading = h;
      if (have_prev_ && r.t_ns > prev_t_) p.w = wrap(h - prev_h_) / (static_cast<double>(r.t_ns - prev_t_) * 1e-9);
      p.var_x = p.var_y = p.var_h = 1e-8;
      prev_t_ = r.t_ns;
      prev_h_ = h;
      have_prev_ = true;
    } else {
      if (!r.odom.valid) return;
      p = pose_from(r.odom);
      p.t_ns = r.t_ns;
    }
    path_.push_back(PathPoint{p.x, p.y});
    mapper_->on_pose(p);
  }

  void on_state(std::int64_t t_ns, const BusState& s) override {
    mapper_->on_state(t_ns, s.have_pan, static_cast<double>(s.pan_applied_deg), s.have_range, static_cast<double>(s.range_cm));
  }

  const std::vector<PathPoint>& path() const { return path_; }
  // With truth: the truth rows of the frames the map was made from, and the row the map's axes start at.
  const std::vector<TruthRow>& frames() const { return frames_; }
  bool have_origin() const { return have_origin_; }
  const TruthRow& origin() const { return origin_; }

 private:
  static double wrap(double a) {
    while (a > 3.14159265358979323846) a -= 2 * 3.14159265358979323846;
    while (a <= -3.14159265358979323846) a += 2 * 3.14159265358979323846;
    return a;
  }

  Mapper* mapper_;
  std::vector<PathPoint> path_;
  std::unordered_map<std::int64_t, TruthRow> truth_;
  std::vector<TruthRow> frames_;
  bool true_poses_ = false, have_origin_ = false, have_prev_ = false;
  TruthRow origin_;
  std::int64_t prev_t_ = 0;
  double prev_h_ = 0;
};

// The mapper's counts as summary lines.
inline void print_map_summary(std::FILE* f, const Mapper& m, std::uint64_t tiles_written, bool timing) {
  const MapStats& s = m.stats();
  const MapConfig& c = m.config();
  std::fprintf(f, "map              %llu States, %llu with a range; %llu put on the map (%llu with an arc, %llu clear only, %llu arc dropped for turning,"
               " %llu with free evidence cut at a jump, %llu weakened by pose uncertainty, %llu shadowed by a wall on the axis,"
               " %llu with the far free evidence held at the floor)\n",
               static_cast<unsigned long long>(s.states), static_cast<unsigned long long>(s.readings), static_cast<unsigned long long>(s.used),
               static_cast<unsigned long long>(s.hits), static_cast<unsigned long long>(s.clear_only),
               static_cast<unsigned long long>(s.hits_dropped_turn), static_cast<unsigned long long>(s.jumps),
               static_cast<unsigned long long>(s.weakened), static_cast<unsigned long long>(s.shadowed),
               static_cast<unsigned long long>(s.far_limited));
  std::fprintf(f, "map skipped      no pan %llu, no pose %llu, pose gap %llu, LOST %llu, range %llu, turning %llu, uncertain %llu; ring overflow %llu\n",
               static_cast<unsigned long long>(s.skip_no_pan), static_cast<unsigned long long>(s.skip_no_pose),
               static_cast<unsigned long long>(s.skip_pose_gap), static_cast<unsigned long long>(s.skip_lost),
               static_cast<unsigned long long>(s.skip_range), static_cast<unsigned long long>(s.skip_turn),
               static_cast<unsigned long long>(s.skip_uncertain), static_cast<unsigned long long>(s.dropped_pending));
  std::fprintf(f, "map windows      %llu placed from both ends, %llu from one end, %llu runs marked reading by reading (weakly)\n",
               static_cast<unsigned long long>(s.runs_two_edges), static_cast<unsigned long long>(s.runs_one_edge),
               static_cast<unsigned long long>(s.runs_unplaced));
  const std::size_t n = m.grid().tiles();
  std::fprintf(f, "map tiles        %zu of %zu (%llu refused), revision %llu, %llu cells changed, %llu tile files written; cell %.3f m, clamp %d..%d\n", n,
               c.max_tiles, static_cast<unsigned long long>(m.grid().refused()),
               static_cast<unsigned long long>(m.grid().revision()), static_cast<unsigned long long>(s.cells_changed),
               static_cast<unsigned long long>(tiles_written), static_cast<double>(c.cell_m), c.clamp_lo, c.clamp_hi);
  if (timing && s.timed > 0)
    std::fprintf(f, "map cost         %.2f us per reading put on the map (mean), %.2f us (max)\n",
                 static_cast<double>(s.ns_sum) / static_cast<double>(s.timed) / 1e3, static_cast<double>(s.ns_max) / 1e3);
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_MAP_FEED_HPP
