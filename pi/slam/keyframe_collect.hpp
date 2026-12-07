// pi/slam/keyframe_collect.hpp: the replay's way of making StationRecs (station_match.hpp) from a recording: the
// stations the detector finds, with the keyframes chosen and described exactly as roverslam does it (keyframe.hpp's
// choose_keyframes, the full-size decode, the ORB describer), kept in memory with their JPEGs for pictures. A FrameTap
// (it sees the camera's JPEG of every frame) and a StationListener (it is told each station when it is complete).
// For the tools (slam-match) and the twin's offline correction runs; roverslam itself uses its Keeper.
#ifndef ROVER_SLAM_KEYFRAME_COLLECT_HPP
#define ROVER_SLAM_KEYFRAME_COLLECT_HPP

#include <cstdint>
#include <deque>
#include <vector>

#include "frame_source.hpp"
#include "keyframe.hpp"
#include "replay.hpp"
#include "station_feed.hpp"
#include "station_match.hpp"

namespace rover {
namespace slam {

struct CollectedStation {
  StationRec rec;
  Station station;                           // as the detector made it (the sweep and the times)
  std::vector<std::vector<unsigned char>> jpeg;  // per keyframe
  std::vector<double> pan_deg;
  std::vector<std::int64_t> t_ns;            // per keyframe: the frame's exposure start (for the truth comparison of its pan)
  double orb_ms_total = 0;
};

class KeyframeCollector : public FrameTap, public StationListener {
 public:
  KeyframeCollector(GreyDecoder* decoder, KeyframeDescriber* describer, const KeyframeRule& rule, const StationMatchParams& mp)
      : decoder_(decoder), describer_(describer), rule_(rule), mp_(mp), grey_(kMaxFullGrey) {}

  void on_frame(std::int64_t t_ns, const unsigned char* jpeg, std::size_t n, const unsigned char* grey, int w, int h) override {
    if (n > kMaxKeyJpeg) return;
    Frame f;
    f.t_ns = t_ns;
    f.sharpness = frame_sharpness(grey, w, h);
    f.jpeg.assign(jpeg, jpeg + n);
    hist_.push_back(std::move(f));
    while (hist_.size() > kHistory) hist_.pop_front();
  }

  void on_station(const Station& st) override {
    CollectedStation cs;
    cs.station = st;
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
    cs.rec.id = st.id;
    cs.rec.x = st.x;
    cs.rec.y = st.y;
    cs.rec.heading = st.heading;
    for (int k = 0; k < 9; ++k) cs.rec.cov[k] = st.cov[k];
    for (std::size_t p = 0; p < np; ++p) {
      const Frame& f = hist_[idx[picks[p].frame]];
      int w = 0, h = 0;
      if (!decoder_->decode_full_grey(f.jpeg.data(), f.jpeg.size(), grey_.data(), grey_.size(), &w, &h)) continue;
      FeatureSet fs;
      if (!describer_->describe(grey_.data(), w, h, &fs)) continue;
      KeyframeFeat kf;
      kf.pan_rad = picks[p].pan_deg * 3.14159265358979323846 / 180.0;
      if (attitude_ != nullptr) {
        const Attitude at = attitude_->at(f.t_ns);
        kf.att_valid = at.valid;
        kf.att_pitch_rad = at.pitch_down_rad;
        kf.att_roll_rad = at.roll_right_rad;
      }
      kf.width = w;
      kf.height = h;
      kf.pts = fs.points;
      kf.desc = fs.descriptors;
      cs.rec.kf.push_back(std::move(kf));
      cs.jpeg.push_back(f.jpeg);
      cs.pan_deg.push_back(picks[p].pan_deg);
      cs.t_ns.push_back(f.t_ns);
      cs.orb_ms_total += static_cast<double>(fs.ns) * 1e-6;
    }
    cs.rec.sweep.build(st, mp_.sweep);
    cs.rec.finish(mp_.screen_features);
    out_.push_back(std::move(cs));
  }

  std::vector<CollectedStation>& stations() { return out_; }

  // The IMU's attitude track (attitude.hpp), fed by the core; not owned; may be null.
  void set_attitude(const AttitudeTrack* a) { attitude_ = a; }

 private:
  struct Frame {
    std::int64_t t_ns = 0;
    float sharpness = 0;
    std::vector<unsigned char> jpeg;
  };
  GreyDecoder* decoder_;
  KeyframeDescriber* describer_;
  KeyframeRule rule_;
  StationMatchParams mp_;
  std::vector<unsigned char> grey_;
  const AttitudeTrack* attitude_ = nullptr;
  std::deque<Frame> hist_;
  std::vector<CollectedStation> out_;
  static constexpr std::size_t kHistory = 224;
  static constexpr std::size_t kMaxFullGrey = static_cast<std::size_t>(1280) * 960;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_KEYFRAME_COLLECT_HPP
