// pi/slam/keyframe_probe.hpp: what roverslam would keep at each station of a recording, for slam-replay --keyframes: the
// frames of the recording go through the same choice (keyframe.hpp), the same full-size decode and the same ORB as
// the live program's station worker (station_keeper.hpp), and the sizes and the costs are printed. Nothing is written.
// The times are this machine's (mira); the Pi's are measured by roverslam itself on the Pi (summary: keyframe_orb_ms_*).
#ifndef ROVER_SLAM_KEYFRAME_PROBE_HPP
#define ROVER_SLAM_KEYFRAME_PROBE_HPP

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <vector>

#include "boot_clock.hpp"
#include "frame_source.hpp"
#include "keyframe.hpp"
#include "replay.hpp"
#include "station_feed.hpp"

namespace rover {
namespace slam {

class KeyframeProbe : public FrameTap, public StationListener {
 public:
  KeyframeProbe(GreyDecoder* decoder, KeyframeDescriber* describer, const KeyframeRule& rule, std::FILE* out)
      : decoder_(decoder), describer_(describer), rule_(rule), out_(out), grey_(kMaxFullGrey) {}

  void on_frame(std::int64_t t_ns, const unsigned char* jpeg, std::size_t n, const unsigned char* grey, int w, int h) override {
    if (n > kMaxKeyJpeg) {
      ++too_big_;
      return;
    }
    Frame f;
    f.t_ns = t_ns;
    f.sharpness = frame_sharpness(grey, w, h);
    f.jpeg.assign(jpeg, jpeg + n);
    hist_.push_back(std::move(f));
    while (hist_.size() > kHistory) hist_.pop_front();
  }

  void on_station(const Station& st) override {
    std::vector<FrameInfo> infos;
    std::vector<std::size_t> idx;
    for (std::size_t i = 0; i < hist_.size(); ++i) {
      const Frame& f = hist_[i];
      if (f.t_ns < st.t_stop_ns - 1000000000LL || f.t_ns > st.t_end_ns + 1000000000LL) continue;
      infos.push_back({f.t_ns, f.sharpness});
      idx.push_back(i);
    }
    KeyframePick picks[kMaxStationKeyframes];
    const std::size_t np = choose_keyframes(st, infos.data(), infos.size(), rule_, picks);
    std::fprintf(out_, "keyframes st %-3u  %zu of %zu frames in the sweep:", st.id, np, infos.size());
    ++stations_;
    if (np == 0) ++stations_without_;
    for (std::size_t p = 0; p < np; ++p) {
      const Frame& f = hist_[idx[picks[p].frame]];
      int w = 0, h = 0;
      const std::int64_t t0 = boot_ns();
      if (!decoder_->decode_full_grey(f.jpeg.data(), f.jpeg.size(), grey_.data(), grey_.size(), &w, &h)) {
        std::fprintf(out_, " (decode failed)");
        continue;
      }
      const std::int64_t t1 = boot_ns();
      FeatureSet fs;
      const bool ok = describer_->describe(grey_.data(), w, h, &fs);
      const std::int64_t t2 = boot_ns();
      if (!ok) {
        std::fprintf(out_, " (ORB failed)");
        continue;
      }
      ++keyframes_;
      jpeg_sum_ += f.jpeg.size();
      jpeg_max_ = std::max<std::uint64_t>(jpeg_max_, f.jpeg.size());
      feat_sum_ += fs.points.size();
      decode_ns_.push_back(t1 - t0);
      orb_ns_.push_back(t2 - t1);
      std::fprintf(out_, " [pan %+.0f, %zu KB, %zu features, decode %.1f ms, ORB %.1f ms]", picks[p].pan_deg, f.jpeg.size() / 1024, fs.points.size(),
                   static_cast<double>(t1 - t0) / 1e6, static_cast<double>(t2 - t1) / 1e6);
    }
    std::fputc('\n', out_);
  }

  void print_totals() {
    if (keyframes_ == 0) {
      std::fprintf(out_, "keyframes        none (%llu stations)\n", static_cast<unsigned long long>(stations_));
      return;
    }
    const auto stat = [](std::vector<std::int64_t> v, double* mean, double* med, double* mx) {
      std::sort(v.begin(), v.end());
      double s = 0;
      for (std::int64_t x : v) s += static_cast<double>(x);
      *mean = s / static_cast<double>(v.size()) / 1e6;
      *med = static_cast<double>(v[v.size() / 2]) / 1e6;
      *mx = static_cast<double>(v.back()) / 1e6;
    };
    double dm, dmed, dmx, om, omed, omx;
    stat(decode_ns_, &dm, &dmed, &dmx);
    stat(orb_ns_, &om, &omed, &omx);
    std::fprintf(out_,
                 "keyframes        %llu at %llu stations (%llu with none): JPEG mean %.1f KB, max %.1f KB; features mean %.0f; full decode mean %.2f ms "
                 "(max %.2f); ORB mean %.2f ms, median %.2f, max %.2f; frames over %zu KB not kept: %llu\n",
                 static_cast<unsigned long long>(keyframes_), static_cast<unsigned long long>(stations_), static_cast<unsigned long long>(stations_without_),
                 static_cast<double>(jpeg_sum_) / static_cast<double>(keyframes_) / 1024.0, static_cast<double>(jpeg_max_) / 1024.0,
                 static_cast<double>(feat_sum_) / static_cast<double>(keyframes_), dm, dmx, om, omed, omx, kMaxKeyJpeg >> 10,
                 static_cast<unsigned long long>(too_big_));
  }

 private:
  struct Frame {
    std::int64_t t_ns = 0;
    float sharpness = 0;
    std::vector<unsigned char> jpeg;
  };
  GreyDecoder* decoder_;
  KeyframeDescriber* describer_;
  KeyframeRule rule_;
  std::FILE* out_;
  std::vector<unsigned char> grey_;
  std::deque<Frame> hist_;
  std::uint64_t stations_ = 0, stations_without_ = 0, keyframes_ = 0, jpeg_sum_ = 0, jpeg_max_ = 0, feat_sum_ = 0, too_big_ = 0;
  std::vector<std::int64_t> decode_ns_, orb_ns_;
  static constexpr std::size_t kHistory = 224;
  static constexpr std::size_t kMaxFullGrey = static_cast<std::size_t>(1280) * 960;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_KEYFRAME_PROBE_HPP
