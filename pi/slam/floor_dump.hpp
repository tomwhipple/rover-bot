// pi/slam/floor_dump.hpp: the camera layer's frames and model, in a binary file, for the labelled floor set (rover-bot#123,
// tools/floor_set_build.py, docs/2026-12-11-floor-model.md). A tool's hook, never on the rover: a FloorObserver that is also a FrameTap, like
// floor_probe.hpp, but one record for every N-th frame the layer dealt with, whole run long, in a form numpy reads in one go.
//
// FILE: header "FDMP2\0\0\0" then int32 R (cell rows written), bands, w, h, band_w, x0, cell_h, rows (the geometry's), float32 focal, cx.
// RECORD (little endian, packed, in this order):
//   int64 t_ns (boot clock)            char status[24] (NUL padded: "used" or why not)
//   float32 x, y, heading, pan, head_dir, turn_dps, head_ahead   (the FloorContext: the axle in the map's frame; head_dir = heading + gain * pan)
//   uint8 flags (1 have_pose, 2 lost, 4 stuck, 8 has columns)      int32 gain256   int32 learned_drive (the layer's count so far)   int32 n_protos
//   6 x { int16 y, cu, cv, t, gu, gv; int32 w }   the model AFTER this frame's own learning step (unused slots zero); gu, gv: the grey estimate it was learned in
//   int16 grey_u, grey_v                      this frame's own grey estimate (floor_grey)
//   int8 state[48], foot[48], reach[48]      the follower's columns (zero when there are none)
//   float32 gx[R][48], gy[R][48]             the floor point (camera frame, x ahead, y left, m) of each cell's centre; NaN where there is none
//   int16 y[R][48], cu[R][48], cv[R][48], t[R][48]   the cells' features as the follower saw them (before the exposure gain)
// It changes nothing: it reads the layer's model and geometry, decodes the frame again and cuts the cells with floor_features.
#ifndef ROVER_SLAM_FLOOR_DUMP_HPP
#define ROVER_SLAM_FLOOR_DUMP_HPP

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <limits>
#include <memory>
#include <vector>

#include "floor_follower.hpp"
#include "floor_layer.hpp"
#include "frame_source.hpp"
#include "replay.hpp"

namespace rover {
namespace slam {

class FloorDump : public FloorObserver, public FrameTap {
 public:
  static constexpr int kRows = 40;
  FloorDump(const FloorLayer* layer, GreyDecoder* dec, std::FILE* out, int every, FloorObserver* next, FrameTap* next_tap)
      : layer_(layer), dec_(dec), out_(out), every_(every < 1 ? 1 : every), next_(next), next_tap_(next_tap), rgb_(std::size_t{400} * 300 * 3),
        feat_(new FloorFeatures()) {}

  void on_frame(std::int64_t t_ns, const unsigned char* jpeg, std::size_t n, const unsigned char* grey, int w, int h) override {
    if (next_tap_ != nullptr) next_tap_->on_frame(t_ns, jpeg, n, grey, w, h);
    if (ring_.size() >= 16) ring_.pop_front();
    Held hd;
    hd.t = t_ns;
    hd.jpeg.assign(jpeg, jpeg + n);
    ring_.push_back(std::move(hd));
  }

  void on_floor_context(std::int64_t t_ns, const FloorContext& c) override {
    ctx_ = c;
    if (next_ != nullptr) next_->on_floor_context(t_ns, c);
  }

  void on_floor_frame(std::int64_t t_ns, const char* status, const FloorColumns* cols, const FloorGeometry& geom) override {
    if (next_ != nullptr) next_->on_floor_frame(t_ns, status, cols, geom);
    if (n_seen_++ % static_cast<std::uint64_t>(every_) != 0) return;
    for (const Held& h : ring_) {
      if (h.t != t_ns) continue;
      write(h, status, cols, geom);
      return;
    }
  }

 private:
  struct Held {
    std::int64_t t = 0;
    std::vector<unsigned char> jpeg;
  };

  template <class T>
  void put(const T& v) {
    std::fwrite(&v, sizeof(T), 1, out_);
  }

  void write(const Held& h, const char* status, const FloorColumns* cols, const FloorGeometry& geom) {
    if (geom.rows == 0) return;
    int w = 0, hh = 0;
    if (!dec_->decode_half_rgb(h.jpeg.data(), h.jpeg.size(), rgb_.data(), rgb_.size(), &w, &hh)) return;
    if (w != geom.w || hh != geom.h) return;
    const int R = std::min(kRows, geom.rows);
    if (!header_) {
      header_ = true;
      std::fwrite("FDMP2\0\0\0", 1, 8, out_);
      const std::int32_t hd[8] = {kRows, geom.bands, geom.w, geom.h, geom.band_w, geom.x0, geom.cell_h, geom.rows};
      std::fwrite(hd, sizeof(hd), 1, out_);
      put(static_cast<float>(geom.cam.focal()));
      put(static_cast<float>(geom.cam.cx()));
    }
    floor_features(rgb_.data(), geom, feat_.get());
    const FloorModel& m = layer_->model();
    put(static_cast<std::int64_t>(h.t));
    char st[24] = {};
    std::strncpy(st, status, sizeof(st) - 1);
    std::fwrite(st, 1, sizeof(st), out_);
    const double gain_mount = geom.cam.mounted() ? geom.cam.config().mount.gain : 1.0;
    const float f7[7] = {static_cast<float>(ctx_.x),        static_cast<float>(ctx_.y), static_cast<float>(ctx_.heading), static_cast<float>(ctx_.pan_rad),
                         static_cast<float>(ctx_.heading + gain_mount * ctx_.pan_rad), static_cast<float>(ctx_.turn_dps), static_cast<float>(ctx_.head_ahead_m)};
    std::fwrite(f7, sizeof(f7), 1, out_);
    const std::uint8_t flags = static_cast<std::uint8_t>((ctx_.have_pose ? 1 : 0) | (ctx_.lost ? 2 : 0) | (ctx_.stuck ? 4 : 0) | (cols != nullptr ? 8 : 0));
    put(flags);
    put(static_cast<std::int32_t>(layer_->last_gain256()));
    put(static_cast<std::int32_t>(layer_->stats().learned_drive));
    put(static_cast<std::int32_t>(m.size()));
    for (int i = 0; i < kFloorProtos; ++i) {
      std::int16_t q[6] = {0, 0, 0, 0, 0, 0};
      std::int32_t wt = 0;
      if (i < m.size()) {
        q[0] = m.proto(i).y;
        q[1] = m.proto(i).cu;
        q[2] = m.proto(i).cv;
        q[3] = m.proto(i).t;
        q[4] = m.proto(i).gu;
        q[5] = m.proto(i).gv;
        wt = m.proto(i).w;
      }
      std::fwrite(q, sizeof(q), 1, out_);
      put(wt);
    }
    const std::int16_t grey[2] = {feat_->grey_u, feat_->grey_v};
    std::fwrite(grey, sizeof(grey), 1, out_);
    std::int8_t sb[3][kFloorBands] = {};
    if (cols != nullptr)
      for (int b = 0; b < cols->bands && b < kFloorBands; ++b) {
        sb[0][b] = static_cast<std::int8_t>(cols->state[b]);
        sb[1][b] = cols->foot[b];
        sb[2][b] = cols->reach[b];
      }
    std::fwrite(sb, sizeof(sb), 1, out_);
    float gx[kRows][kFloorBands], gy[kRows][kFloorBands];
    const float nan = std::numeric_limits<float>::quiet_NaN();
    for (int r = 0; r < kRows; ++r)
      for (int b = 0; b < kFloorBands; ++b) {
        gx[r][b] = nan;
        gy[r][b] = nan;
        if (r >= R || b >= geom.bands) continue;
        double x = 0, y = 0;
        const double v = static_cast<double>(geom.h) - geom.cell_h * (r + 0.5);
        if (geom.cam.pixel_to_floor(geom.u_centre[b], v, &x, &y, 1e6)) {
          gx[r][b] = static_cast<float>(x);
          gy[r][b] = static_cast<float>(y);
        }
      }
    std::fwrite(gx, sizeof(gx), 1, out_);
    std::fwrite(gy, sizeof(gy), 1, out_);
    std::int16_t cell[4][kRows][kFloorBands] = {};
    for (int r = 0; r < R; ++r)
      for (int b = 0; b < geom.bands; ++b) {
        cell[0][r][b] = feat_->y[r][b];
        cell[1][r][b] = feat_->cu[r][b];
        cell[2][r][b] = feat_->cv[r][b];
        cell[3][r][b] = feat_->t[r][b];
      }
    std::fwrite(cell, sizeof(cell), 1, out_);
  }

  const FloorLayer* layer_;
  GreyDecoder* dec_;
  std::FILE* out_;
  int every_;
  std::uint64_t n_seen_ = 0;
  bool header_ = false;
  FloorContext ctx_;
  FloorObserver* next_;
  FrameTap* next_tap_;
  std::vector<unsigned char> rgb_;
  std::unique_ptr<FloorFeatures> feat_;
  std::deque<Held> ring_;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_FLOOR_DUMP_HPP
