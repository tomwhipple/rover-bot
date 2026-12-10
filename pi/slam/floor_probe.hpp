// pi/slam/floor_probe.hpp: the camera floor model's verdict on the cells of the frames in a time window, for a person to read
// (tools/floor_model_probe.py; docs/2026-12-10-doorway.md). A tool's hook, never on the rover: a FloorObserver that is also a FrameTap.
//
// For each frame the layer dealt with inside the window it writes, to a text file:
//   P ms status n_protos gain256       the frame (ms from the first frame the replay read), what became of it, the model's size, and the
//                                      exposure gain the layer would try (256 = none; computed with the model as it is AFTER the frame's own
//                                      learning step, so it can differ from the layer's by a frame's learning)
//   M i y cu cv t w                    each prototype (the follower's units: y and t in quarter levels, cu and cv in 1/256 of the brightness)
//   G w h bands band_w x0 cell_h rows  the cell grid of the half-size image
//   D row d_near_mm d_far_mm           each cell row's floor distance (mm along the optical axis, at this frame's pan), rows 0 .. n-1
//   B band state foot reach            the follower's verdict per band (state 0 unknown, 1 clear, 2 foot; foot = the cell row, -1 none)
//   C row band y cu cv t in p dy dcu dcv dt   a cell: its features (after the gain), 1 when a prototype holds it (floor_in_proto), the nearest
//                                      prototype p (the follower's own distance) and the cell minus that prototype per feature
// It changes nothing: it reads the layer's model and geometry, decodes the frame again and cuts the cells with floor_features.
#ifndef ROVER_SLAM_FLOOR_PROBE_HPP
#define ROVER_SLAM_FLOOR_PROBE_HPP

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <memory>
#include <vector>

#include "floor_follower.hpp"
#include "floor_layer.hpp"
#include "frame_source.hpp"
#include "replay.hpp"

namespace rover {
namespace slam {

class FloorProbe : public FloorObserver, public FrameTap {
 public:
  // layer: the replay's floor layer (read only). The window is in seconds from the first frame read; rows_out: how many cell rows to write.
  FloorProbe(const FloorLayer* layer, GreyDecoder* dec, std::FILE* out, double from_s, double to_s, int rows_out, FloorObserver* next,
             FrameTap* next_tap)
      : layer_(layer), dec_(dec), out_(out), from_ns_(static_cast<std::int64_t>(from_s * 1e9)), to_ns_(static_cast<std::int64_t>(to_s * 1e9)),
        rows_out_(rows_out), next_(next), next_tap_(next_tap), rgb_(std::size_t{400} * 300 * 3), feat_(new FloorFeatures()) {}

  void on_frame(std::int64_t t_ns, const unsigned char* jpeg, std::size_t n, const unsigned char* grey, int w, int h) override {
    if (next_tap_ != nullptr) next_tap_->on_frame(t_ns, jpeg, n, grey, w, h);
    if (t0_ == 0) t0_ = t_ns;
    const std::int64_t rel = t_ns - t0_;
    if (rel < from_ns_ || rel > to_ns_) return;
    if (ring_.size() >= 16) ring_.pop_front();
    Held hd;
    hd.t = t_ns;
    hd.jpeg.assign(jpeg, jpeg + n);
    ring_.push_back(std::move(hd));
  }

  void on_floor_context(std::int64_t t_ns, const FloorContext& c) override {
    if (next_ != nullptr) next_->on_floor_context(t_ns, c);
  }

  void on_floor_frame(std::int64_t t_ns, const char* status, const FloorColumns* cols, const FloorGeometry& geom) override {
    if (next_ != nullptr) next_->on_floor_frame(t_ns, status, cols, geom);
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

  void write(const Held& h, const char* status, const FloorColumns* cols, const FloorGeometry& geom) {
    if (geom.rows == 0) return;
    int w = 0, hh = 0;
    if (!dec_->decode_half_rgb(h.jpeg.data(), h.jpeg.size(), rgb_.data(), rgb_.size(), &w, &hh)) return;
    if (w != geom.w || hh != geom.h) return;
    const FloorModel& m = layer_->model();
    const FloorParams& p = layer_->config().follower;
    floor_features(rgb_.data(), geom, feat_.get());
    int gain = 256;
    if (p.expose_pct > 0 && !m.empty()) {
      gain = floor_exposure_gain(*feat_, m, p);
      if (gain != 256) floor_apply_gain(feat_.get(), gain);
    }
    std::fprintf(out_, "P %lld %s %d %d\n", static_cast<long long>((h.t - t0_) / 1000000), status, m.size(), gain);
    for (int i = 0; i < m.size(); ++i)
      std::fprintf(out_, "M %d %d %d %d %d %d\n", i, m.proto(i).y, m.proto(i).cu, m.proto(i).cv, m.proto(i).t, m.proto(i).w);
    const int rows = std::min(rows_out_, geom.rows);
    std::fprintf(out_, "G %d %d %d %d %d %d %d\n", geom.w, geom.h, geom.bands, geom.band_w, geom.x0, geom.cell_h, geom.rows);
    for (int r = 0; r < rows; ++r)
      std::fprintf(out_, "D %d %d %d\n", r, static_cast<int>(geom.d_near[r] * 1000), static_cast<int>(geom.d_far[r] * 1000));
    if (cols != nullptr)
      for (int b = 0; b < cols->bands; ++b)
        std::fprintf(out_, "B %d %d %d %d\n", b, static_cast<int>(cols->state[b]), static_cast<int>(cols->foot[b]), static_cast<int>(cols->reach[b]));
    for (int r = 0; r < rows; ++r)
      for (int b = 0; b < geom.bands; ++b) {
        const int y = feat_->y[r][b], cu = feat_->cu[r][b], cv = feat_->cv[r][b], t = feat_->t[r][b];
        int best = -1, bd = 1 << 30;
        bool in = false;
        for (int i = 0; i < m.size(); ++i) {
          const FloorProto& q = m.proto(i);
          in = in || floor_in_proto(p, q, y, cu, cv, t);
          const int d = std::abs(y - q.y) + 2 * (std::abs(cu - q.cu) + std::abs(cv - q.cv));
          if (d < bd) {
            bd = d;
            best = i;
          }
        }
        if (best < 0) {
          std::fprintf(out_, "C %d %d %d %d %d %d 0 -1 0 0 0 0\n", r, b, y, cu, cv, t);
        } else {
          const FloorProto& q = m.proto(best);
          std::fprintf(out_, "C %d %d %d %d %d %d %d %d %d %d %d %d\n", r, b, y, cu, cv, t, in ? 1 : 0, best, y - q.y, cu - q.cu, cv - q.cv, t - q.t);
        }
      }
  }

  const FloorLayer* layer_;
  GreyDecoder* dec_;
  std::FILE* out_;
  std::int64_t from_ns_, to_ns_, t0_ = 0;
  int rows_out_;
  FloorObserver* next_;
  FrameTap* next_tap_;
  std::vector<unsigned char> rgb_;
  std::unique_ptr<FloorFeatures> feat_;
  std::deque<Held> ring_;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_FLOOR_PROBE_HPP
