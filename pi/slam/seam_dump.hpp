// pi/slam/seam_dump.hpp: the camera layer's input and output for every frame it followed, in one binary file, for tools that study the
// floor offline (tools/seam_study.py, docs/2026-12-10-floor-seam.md). A FloorObserver, a tool's hook: never on the rover.
// (floor_dump.hpp is the labelled floor set's, a later file of the same idea; this one keeps the seam study's format.)
//
// File: "FDMP1\n", then int32 rows, bands, then per followed frame (little endian, packed as written here):
//   int64 t_ns; double x, y, heading, pan, turn_dps; int32 stuck; int32 n_proto; 6 x (int16 y, cu, cv, t, int32 w);
//   uint8 state[48]; int8 foot[48]; int8 reach[48]; int16 y[rows][bands], cu[...], cv[...], t[...] (the cells the follower saw).
#ifndef ROVER_SLAM_SEAM_DUMP_HPP
#define ROVER_SLAM_SEAM_DUMP_HPP

#include <cstdint>
#include <cstdio>

#include "floor_follower.hpp"
#include "floor_layer.hpp"

namespace rover {
namespace slam {

class SeamDump : public FloorObserver {
 public:
  SeamDump(const FloorLayer* layer, std::FILE* out, FloorObserver* next) : layer_(layer), out_(out), next_(next) {}

  void on_floor_context(std::int64_t t_ns, const FloorContext& c) override {
    ctx_ = c;
    if (next_ != nullptr) next_->on_floor_context(t_ns, c);
  }

  void on_floor_frame(std::int64_t t_ns, const char* status, const FloorColumns* cols, const FloorGeometry& geom) override {
    if (next_ != nullptr) next_->on_floor_frame(t_ns, status, cols, geom);
    const FloorFeatures* f = layer_->last_features();
    if (cols == nullptr || f == nullptr || geom.rows == 0) return;
    if (!header_) {
      std::fputs("FDMP1\n", out_);
      const std::int32_t rb[2] = {geom.rows, geom.bands};
      std::fwrite(rb, sizeof rb, 1, out_);
      header_ = true;
    }
    const double d[5] = {ctx_.x, ctx_.y, ctx_.heading, ctx_.pan_rad, ctx_.turn_dps};
    const std::int32_t stuck = ctx_.stuck ? 1 : 0;
    std::fwrite(&t_ns, sizeof t_ns, 1, out_);
    std::fwrite(d, sizeof d, 1, out_);
    std::fwrite(&stuck, sizeof stuck, 1, out_);
    const FloorModel& m = layer_->model();
    const std::int32_t np = m.size();
    std::fwrite(&np, sizeof np, 1, out_);
    for (int i = 0; i < kFloorProtos; ++i) {
      std::int16_t q[4] = {0, 0, 0, 0};
      std::int32_t w = 0;
      if (i < m.size()) {
        q[0] = m.proto(i).y;
        q[1] = m.proto(i).cu;
        q[2] = m.proto(i).cv;
        q[3] = m.proto(i).t;
        w = m.proto(i).w;
      }
      std::fwrite(q, sizeof q, 1, out_);
      std::fwrite(&w, sizeof w, 1, out_);
    }
    std::uint8_t st[kFloorBands] = {};
    std::int8_t ft[kFloorBands], rc[kFloorBands];
    for (int b = 0; b < kFloorBands; ++b) {
      ft[b] = -1;
      rc[b] = 0;
      if (b < cols->bands) {
        st[b] = cols->state[b];
        ft[b] = cols->foot[b];
        rc[b] = cols->reach[b];
      }
    }
    std::fwrite(st, sizeof st, 1, out_);
    std::fwrite(ft, sizeof ft, 1, out_);
    std::fwrite(rc, sizeof rc, 1, out_);
    for (int r = 0; r < geom.rows; ++r) std::fwrite(f->y[r], sizeof(std::int16_t), static_cast<std::size_t>(geom.bands), out_);
    for (int r = 0; r < geom.rows; ++r) std::fwrite(f->cu[r], sizeof(std::int16_t), static_cast<std::size_t>(geom.bands), out_);
    for (int r = 0; r < geom.rows; ++r) std::fwrite(f->cv[r], sizeof(std::int16_t), static_cast<std::size_t>(geom.bands), out_);
    for (int r = 0; r < geom.rows; ++r) std::fwrite(f->t[r], sizeof(std::int16_t), static_cast<std::size_t>(geom.bands), out_);
  }

 private:
  const FloorLayer* layer_;
  std::FILE* out_;
  FloorObserver* next_;
  FloorContext ctx_;
  bool header_ = false;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_SEAM_DUMP_HPP
