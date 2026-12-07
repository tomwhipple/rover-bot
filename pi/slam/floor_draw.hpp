// pi/slam/floor_draw.hpp: pictures of what the floor follower decided about a frame (for looking, never on the rover): the frame at
// twice the half-size image, and for each band a green line over the floor followed, a red bar at the foot (where the floor stopped), a
// cyan line where the floor was followed to the limit, a grey tick where the band is unknown; magenta ticks at the left mark 0.5, 1,
// 1.5 and 2 m ahead. FloorOverlayWriter is the slam-replay hook that writes them for the frames the mapper dealt with.
#ifndef ROVER_SLAM_FLOOR_DRAW_HPP
#define ROVER_SLAM_FLOOR_DRAW_HPP

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <deque>
#include <string>
#include <vector>

#include "floor_follower.hpp"
#include "floor_layer.hpp"
#include "frame_source.hpp"
#include "map_files.hpp"

namespace rover {
namespace slam {

// rgb: w x h x 3 (the half-size frame). Returns the picture, 2w x 2h x 3.
inline std::vector<unsigned char> floor_overlay(const unsigned char* rgb, int w, int h, const FloorGeometry& g, const FloorColumns* cols) {
  const int W = 2 * w, H = 2 * h;
  std::vector<unsigned char> big(static_cast<std::size_t>(W) * static_cast<std::size_t>(H) * 3);
  for (int y = 0; y < H; ++y)
    for (int x = 0; x < W; ++x)
      for (int c = 0; c < 3; ++c)
        big[(static_cast<std::size_t>(y) * static_cast<std::size_t>(W) + static_cast<std::size_t>(x)) * 3 + static_cast<std::size_t>(c)] =
            rgb[(static_cast<std::size_t>(y / 2) * static_cast<std::size_t>(w) + static_cast<std::size_t>(x / 2)) * 3 + static_cast<std::size_t>(c)];
  auto box = [&](int x0, int y0, int x1, int y1, int R, int G, int B) {
    for (int y = std::max(0, y0); y <= std::min(H - 1, y1); ++y)
      for (int x = std::max(0, x0); x <= std::min(W - 1, x1); ++x) {
        unsigned char* q = &big[(static_cast<std::size_t>(y) * static_cast<std::size_t>(W) + static_cast<std::size_t>(x)) * 3];
        q[0] = static_cast<unsigned char>(R);
        q[1] = static_cast<unsigned char>(G);
        q[2] = static_cast<unsigned char>(B);
      }
  };
  if (cols != nullptr) {
    for (int b = 0; b < cols->bands; ++b) {
      const int xc = 2 * (g.x0 + b * g.band_w) + g.band_w;
      const int x0 = 2 * (g.x0 + b * g.band_w) + 2, x1 = 2 * (g.x0 + (b + 1) * g.band_w) - 2;
      const int ytop = 2 * (h - g.cell_h * cols->reach[b]);
      if (cols->state[b] == kFloorUnknown) {
        box(xc, H - 7, xc, H - 1, 128, 128, 128);
      } else if (cols->state[b] == kFloorFoot) {
        box(xc, ytop, xc, H - 1, 0, 230, 0);
        box(x0, ytop - 2, x1, ytop + 2, 255, 0, 0);
      } else {
        box(xc, ytop, xc, H - 1, 0, 255, 255);
      }
    }
  }
  for (double d : {0.5, 1.0, 1.5, 2.0}) {
    double u = 0, v = 0;
    if (g.cam.floor_to_pixel(d, 0, &u, &v)) box(0, static_cast<int>(2 * v) - 1, 20, static_cast<int>(2 * v) + 1, 255, 0, 255);
  }
  return big;
}

class FloorOverlayWriter : public FloorObserver {
 public:
  // Writes DIR/<tag>_<ms since the first frame>.png for every `every`-th frame the mapper dealt with, and one line for each in DIR/<tag>.log.
  FloorOverlayWriter(GreyDecoder* dec, const std::string& dir, const std::string& tag, int every)
      : dec_(dec), dir_(dir), tag_(tag), every_(every < 1 ? 1 : every), rgb_(std::size_t{400} * 300 * 3) {
    make_dirs(dir_);
    log_ = std::fopen((dir_ + "/" + tag_ + ".log").c_str(), "w");
  }
  ~FloorOverlayWriter() override {
    if (log_ != nullptr) std::fclose(log_);
  }
  FloorOverlayWriter(const FloorOverlayWriter&) = delete;
  FloorOverlayWriter& operator=(const FloorOverlayWriter&) = delete;

  // Every frame the replay reads (the ones the observer is told of are a few of them).
  void remember(std::int64_t t_ns, const unsigned char* jpeg, std::size_t n) {
    if (t0_ == 0) t0_ = t_ns;
    if (ring_.size() >= 16) ring_.pop_front();
    Held h;
    h.t = t_ns;
    h.jpeg.assign(jpeg, jpeg + n);
    ring_.push_back(std::move(h));
  }

  void on_floor_frame(std::int64_t t_ns, const char* status, const FloorColumns* cols, const FloorGeometry& geom) override {
    const long ms = static_cast<long>((t_ns - t0_) / 1000000);
    if (log_ != nullptr) {
      // The distances of the feet from the lens along the floor (m): the nearest and the median over the bands that have one (-1: none),
      // for comparing with the sonar's range and a tape measure.
      double nearest = -1, median = -1;
      if (cols != nullptr) {
        double r[kFloorBands];
        int n = 0;
        for (int b = 0; b < geom.bands; ++b) {
          double x = 0, y = 0;
          if (cols->state[b] == kFloorFoot && geom.cam.pixel_to_floor(geom.u_centre[b], static_cast<double>(geom.h - geom.cell_h * cols->foot[b]), &x, &y, 1e6))
            r[n++] = std::hypot(x, y);
        }
        if (n > 0) {
          std::sort(r, r + n);
          nearest = r[0];
          median = r[n / 2];
        }
      }
      std::fprintf(log_, "%ld ms  %s  foot %d clear %d unknown %d  nearest %.3f median %.3f\n", ms, status, cols != nullptr ? cols->n_foot : 0,
                   cols != nullptr ? cols->n_clear : 0, cols != nullptr ? cols->n_unknown : 0, nearest, median);
    }
    if ((seen_++ % static_cast<long>(every_)) != 0) return;
    for (const Held& h : ring_) {
      if (h.t != t_ns) continue;
      int w = 0, hh = 0;
      if (!dec_->decode_half_rgb(h.jpeg.data(), h.jpeg.size(), rgb_.data(), rgb_.size(), &w, &hh)) return;
      const std::vector<unsigned char> img = floor_overlay(rgb_.data(), w, hh, geom, cols);
      char name[256];
      std::snprintf(name, sizeof name, "%s/%s_%07ld_%s.png", dir_.c_str(), tag_.c_str(), ms, std::strcmp(status, "used") == 0 ? "used" : "skipped");
      write_png(name, 2 * w, 2 * hh, 3, img.data());
      return;
    }
  }

 private:
  struct Held {
    std::int64_t t = 0;
    std::vector<unsigned char> jpeg;
  };
  GreyDecoder* dec_;
  std::string dir_, tag_;
  long every_;
  std::vector<unsigned char> rgb_;
  std::deque<Held> ring_;
  std::FILE* log_ = nullptr;
  std::int64_t t0_ = 0;
  long seen_ = 0;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_FLOOR_DRAW_HPP
