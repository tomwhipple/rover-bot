// pi/slam/floor_feed.hpp: a frame's JPEG to the camera's floor: decode at half size in colour, cut into cells (floor_features), hand the
// cells to the mapper (Mapper::on_floor_frame), which keeps them until the frame's pose has come. The same class feeds slam-replay (as a
// FrameTap, deciding by time which frames to take) and roverslam (rs-map, fed by a ring from the frame thread that has already decided).
//
// WHERE THE WORK IS. The frame thread, per frame, only decides by time whether this frame is one (at most one in period_s, 0.25 s: four
// a second) and, when it is, copies the JPEG (10 to 40 KB) into a slot of a ring made at construction: no allocation, no lock, never a
// wait (a full ring drops and counts). rs-map decodes it (half size, RGB, with its own decoder instance), makes the cells (about 2000
// of them) and the mapper follows the floor and marks the grid: all on rs-map, none on rs-core, whose latency is the pose's.
#ifndef ROVER_SLAM_FLOOR_FEED_HPP
#define ROVER_SLAM_FLOOR_FEED_HPP

#include <cstdint>
#include <cstring>
#include <memory>
#include <vector>

#include "floor_follower.hpp"
#include "frame_source.hpp"
#include "keyframe.hpp"  // kMaxKeyJpeg
#include "mapper.hpp"
#include "spsc_ring.hpp"

namespace rover {
namespace slam {

// What a frame in the ring is for: the camera's floor (the mapper), the home marker detector (home_service.hpp), or both. One decode serves both.
enum FloorFrameFlag : std::uint8_t { kFrameForFloor = 1, kFrameForHome = 2 };

// One frame as the frame thread hands it over.
struct FloorJpegSlot {
  std::int64_t t_ns;
  std::uint32_t size;
  std::uint8_t flags;
  unsigned char data[kMaxKeyJpeg];
};

// Who gets the decoded half-size RGB picture of a frame marked kFrameForHome (HomeService), on rs-map. It must copy what it keeps.
class HomePicture {
 public:
  virtual ~HomePicture() = default;
  virtual void offer(std::int64_t t_ns, const unsigned char* rgb, int w, int h) = 0;
};

struct FloorFeedStats {
  std::uint64_t seen = 0, taken = 0, decode_failures = 0, no_geometry = 0;
  std::int64_t decode_ns_sum = 0, features_ns_sum = 0, decode_ns_max = 0;
  std::uint64_t timed = 0;
};

class FloorFeed {
 public:
  // `dec` is this feed's own decoder instance (nothing else calls it while the feed runs).
  FloorFeed(Mapper* m, GreyDecoder* dec, double period_s)
      : mapper_(m), dec_(dec), period_ns_(static_cast<std::int64_t>(period_s * 1e9)), rgb_(kMaxRgb), feat_(new FloorFeatures) {}

  void set_clock(MapClockFn c) { clock_ = c; }
  const FloorFeedStats& stats() const { return stats_; }

  // Every frame offered, one in period_s taken (the replay's way in: floor_replay.hpp).
  void offer(std::int64_t t_ns, const unsigned char* jpeg, std::size_t n) {
    ++stats_.seen;
    if (have_last_ && t_ns - last_t_ < period_ns_) return;
    have_last_ = true;
    last_t_ = t_ns;
    feed(t_ns, jpeg, n);
  }

  // Decimation by time for the live frame thread: true when this frame is one to hand over (and notes it).
  bool due(std::int64_t t_ns) {
    if (have_due_ && t_ns - last_due_ < period_ns_) return false;
    have_due_ = true;
    last_due_ = t_ns;
    return true;
  }

  // The home marker's detector (null: none): frames marked kFrameForHome are offered to it, decoded.
  void set_home(HomePicture* h) { home_ = h; }

  // Decodes the JPEG, makes the cells, gives them to the mapper (a frame for the floor), and offers the picture to the home detector (a frame for it).
  void feed(std::int64_t t_ns, const unsigned char* jpeg, std::size_t n, std::uint8_t flags = kFrameForFloor) {
    const std::int64_t t0 = clock_ != nullptr ? clock_() : 0;
    int w = 0, h = 0;
    if (!dec_->decode_half_rgb(jpeg, n, rgb_.data(), rgb_.size(), &w, &h)) {
      ++stats_.decode_failures;
      return;
    }
    if ((flags & kFrameForHome) != 0 && home_ != nullptr) home_->offer(t_ns, rgb_.data(), w, h);
    if ((flags & kFrameForFloor) == 0) return;
    if (!mapper_->floor_set_image(w, h)) {
      ++stats_.no_geometry;
      return;
    }
    const std::int64_t t1 = clock_ != nullptr ? clock_() : 0;
    floor_features(rgb_.data(), *mapper_->floor_geometry(), feat_.get());
    const std::int64_t t2 = clock_ != nullptr ? clock_() : 0;
    ++stats_.taken;
    mapper_->on_floor_frame(t_ns, *feat_);
    if (clock_ != nullptr) {
      stats_.decode_ns_sum += t1 - t0;
      stats_.features_ns_sum += t2 - t1;
      if (t1 - t0 > stats_.decode_ns_max) stats_.decode_ns_max = t1 - t0;
      ++stats_.timed;
    }
  }

  // rs-map: takes every slot the frame thread has put in the ring.
  bool drain(SpscRing<FloorJpegSlot>* ring) {
    bool any = false;
    while (FloorJpegSlot* s = ring->front()) {
      any = true;
      ++stats_.seen;
      feed(s->t_ns, s->data, s->size, s->flags);
      ring->pop();
    }
    return any;
  }

 private:
  static constexpr std::size_t kMaxRgb = static_cast<std::size_t>(kFloorMaxW) * 300 * 3;
  Mapper* mapper_;
  GreyDecoder* dec_;
  std::int64_t period_ns_;
  std::vector<unsigned char> rgb_;
  std::unique_ptr<FloorFeatures> feat_;
  MapClockFn clock_ = nullptr;
  HomePicture* home_ = nullptr;
  bool have_last_ = false, have_due_ = false;
  std::int64_t last_t_ = 0, last_due_ = 0;
  FloorFeedStats stats_;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_FLOOR_FEED_HPP
