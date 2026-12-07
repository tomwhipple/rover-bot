// pi/slam/keyframe.hpp: keyframes, the few frames kept at each station (docs/slam.md, "Rhythm: drive, stop,
// sweep"): which ones, what is kept of each, and the interface to the corner descriptors. No OpenCV in here
// (the describer is an interface, orb_describer.cpp implements it) and no I/O.
//
// WHICH FRAMES. The design does not fix a number or a rule, so: up to kKeyframesPerStation (5) frames, one near
// each of five pan angles spread evenly over the sweep from 10 degrees inside one end to 10 degrees inside the other
// (for the +-70 degree sweeps of the wander and the twin: -60, -30, 0, +30, +60), each the SHARPEST frame whose
// pan was within 8 degrees of the angle, taken from the frames of the sweep (a sweep passes each angle twice, going
// and coming back, so there are several to choose from, and the head moves at 62.5 degrees per second, so a
// frame taken at speed is blurred and loses to one taken near an end of the stroke). An angle with no frame
// within 8 degrees gets none (a sweep narrower than 40 degrees gets one frame at its middle). One frame is
// never taken twice. The pan of a frame is the pan State reported before pan_lag (the image at time t shows the
// pan State gave at t - lag: CoreConfig::pan_lag_ns), turned by the pan sign, positive to the left.
//
// SHARPNESS is the mean squared difference between neighbouring pixels (right and below, on every second row) of the
// half-size grey frame the core takes anyway: a number of no unit, only compared between frames
// of one sweep (frames of the same scene as the head turns).
//
// WHAT IS KEPT OF A FRAME. The JPEG exactly as the camera sent it (bytes copied from the stream's buffer, never
// decoded and re-encoded for the file or the URL), its pan, the station's pose (the body is still), the time of its
// exposure, and the corner features computed at the station (ORB: up to kMaxFeatures keypoints and their 32-byte
// descriptors, on the full-size frame). Features are for the matching to come; nothing here matches.
#ifndef ROVER_SLAM_KEYFRAME_HPP
#define ROVER_SLAM_KEYFRAME_HPP

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "station.hpp"

namespace rover {
namespace slam {

constexpr std::size_t kKeyframesPerStation = 5;
constexpr std::size_t kMaxKeyJpeg = std::size_t{128} << 10;  // a frame bigger than this is not kept (a 648 x 486 frame is 10 to 40 KB)
constexpr std::size_t kMaxFeatures = 500;
constexpr std::size_t kDescriptorBytes = 32;

static_assert(kKeyframesPerStation <= kMaxStationKeyframes, "a station holds the ids of its keyframes");

// One frame as the frame thread hands it over: the camera's JPEG, its time and its sharpness (-1: not measured).
struct KeyFrameSlot {
  std::int64_t sensor_boot_ns;  // the exposure start on the boot clock (the arrival time when the stream gave none)
  std::int64_t arrival_ns;
  std::uint64_t index;          // the stream's frame count
  float sharpness;
  std::uint32_t size;
  unsigned char data[kMaxKeyJpeg];
};

// The sharpness of a grey image (rows packed).
inline float frame_sharpness(const unsigned char* grey, int w, int h) {
  if (w < 3 || h < 3) return 0.0f;
  std::uint64_t sum = 0, n = 0;
  for (int y = 0; y + 1 < h; y += 2) {  // every second row, every column
    const unsigned char* a = grey + static_cast<std::size_t>(y) * static_cast<std::size_t>(w);
    const unsigned char* b = a + w;
    std::uint32_t row = 0;
    for (int x = 0; x + 1 < w; ++x) {
      const int dx = static_cast<int>(a[x + 1]) - static_cast<int>(a[x]);
      const int dy = static_cast<int>(b[x]) - static_cast<int>(a[x]);
      row += static_cast<std::uint32_t>(dx * dx + dy * dy);
    }
    sum += row;
    n += static_cast<std::uint64_t>(w - 1);
  }
  return n == 0 ? 0.0f : static_cast<float>(static_cast<double>(sum) / static_cast<double>(n));
}

// What the chooser needs to know of a frame.
struct FrameInfo {
  std::int64_t t_ns = 0;  // the exposure start
  float sharpness = -1;
};

// What was chosen: an index into the frames given, and the frame's pan.
struct KeyframePick {
  std::size_t frame = 0;
  double pan_deg = 0;  // positive to the left
};

struct KeyframeRule {
  int per_station = static_cast<int>(kKeyframesPerStation);
  double edge_margin_deg = 10.0;
  double window_deg = 8.0;
  std::int64_t pan_lag_ns = 0;  // CoreConfig::pan_lag_ns
  // A head that trails its command by a first-order lag (the twin's servo, 0.2 s; the real head is a delay of 44 to 52 ms and has none) shows a
  // pan that the delay alone gets wrong by up to 6 degrees where it turns round: the pan at a frame is the command (State's, after pan_lag_ns)
  // run through p' = (c - p) / tau. 0 = no such lag (docs/2026-12-07-match-truth.md).
  std::int64_t pan_tau_ns = 0;
};

// Picks the keyframes of a station from the frames that were taken during its sweep. Returns how many (at most
// rule.per_station), written to out in order of rising pan.
inline std::size_t choose_keyframes(const Station& st, const FrameInfo* frames, std::size_t n, const KeyframeRule& rule,
                                    KeyframePick* out) {
  if (st.n_sweep < 2 || n == 0) return 0;
  const std::size_t want = static_cast<std::size_t>(std::max(1, std::min(rule.per_station, static_cast<int>(kMaxStationKeyframes))));
  // Each frame's pan (NaN: outside the sweep).
  std::vector<double> pan(n, std::nan(""));
  for (std::size_t i = 0; i < n; ++i) {
    double p = 0;
    if (head_pan_at(st, frames[i].t_ns, rule.pan_lag_ns, rule.pan_tau_ns, &p)) pan[i] = p;
  }
  double lo = static_cast<double>(st.pan_min_deg), hi = static_cast<double>(st.pan_max_deg);
  double a = lo + rule.edge_margin_deg, b = hi - rule.edge_margin_deg;
  std::size_t k = want;
  if (b - a < 20.0) {  // a narrow sweep: one frame, at its middle
    a = b = 0.5 * (lo + hi);
    k = 1;
  }
  std::vector<bool> taken(n, false);
  std::size_t count = 0;
  for (std::size_t j = 0; j < k; ++j) {
    const double target = k == 1 ? a : a + (b - a) * static_cast<double>(j) / static_cast<double>(k - 1);
    long best = -1;
    for (std::size_t i = 0; i < n; ++i) {
      if (taken[i] || std::isnan(pan[i]) || std::fabs(pan[i] - target) > rule.window_deg) continue;
      // sharper wins; at a tie (or when neither was measured) the nearer to the angle wins
      if (best < 0 || frames[i].sharpness > frames[static_cast<std::size_t>(best)].sharpness ||
          (frames[i].sharpness == frames[static_cast<std::size_t>(best)].sharpness &&
           std::fabs(pan[i] - target) < std::fabs(pan[static_cast<std::size_t>(best)] - target)))
        best = static_cast<long>(i);
    }
    if (best < 0) continue;
    taken[static_cast<std::size_t>(best)] = true;
    out[count].frame = static_cast<std::size_t>(best);
    out[count].pan_deg = pan[static_cast<std::size_t>(best)];
    ++count;
  }
  std::sort(out, out + count, [](const KeyframePick& x, const KeyframePick& y) { return x.pan_deg < y.pan_deg; });
  return count;
}

// ORB's output for one frame: the keypoints and their descriptors (kDescriptorBytes each).
struct KeyPointRec {
  float x = 0, y = 0;        // pixels of the full-size frame
  float size = 0, angle = 0; // the keypoint's diameter and orientation (degrees)
  float response = 0;
  std::int32_t octave = 0;
};

struct FeatureSet {
  std::vector<KeyPointRec> points;
  std::vector<unsigned char> descriptors;  // points.size() * kDescriptorBytes
  std::int32_t width = 0, height = 0;      // of the image they were found in
  std::int64_t ns = 0;                     // what finding them took
};

// Finds the corner features of a grey image (rows packed). Implemented over OpenCV's ORB (orb_describer.cpp);
// tests give fakes. Called at stations only, from the station worker: never from the camera's path.
class KeyframeDescriber {
 public:
  virtual ~KeyframeDescriber() = default;
  virtual bool describe(const unsigned char* grey, int width, int height, FeatureSet* out) = 0;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_KEYFRAME_HPP
