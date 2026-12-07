#include "orb_describer.hpp"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <vector>

#include "../vision/cv.hpp"

namespace rover {
namespace slam {

namespace {

class OrbDescriber : public KeyframeDescriber {
 public:
  explicit OrbDescriber(int max_features)
      : orb_(cv::ORB::create(std::min(max_features, static_cast<int>(kMaxFeatures)), 1.2f, 8, 31, 0, 2, cv::ORB::HARRIS_SCORE, 31, 20)) {}

  bool describe(const unsigned char* grey, int width, int height, FeatureSet* out) override {
    if (width < 64 || height < 64) return false;
    const auto t0 = std::chrono::steady_clock::now();
    // The buffer is the caller's and is not changed: Mat wraps it.
    const cv::Mat img(height, width, CV_8UC1, const_cast<unsigned char*>(grey));
    std::vector<cv::KeyPoint> kps;
    cv::Mat desc;
    orb_->detectAndCompute(img, cv::noArray(), kps, desc);
    out->points.clear();
    out->descriptors.clear();
    out->width = width;
    out->height = height;
    if (desc.empty() || desc.cols != static_cast<int>(kDescriptorBytes) || desc.rows != static_cast<int>(kps.size())) {
      out->ns = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - t0).count();
      return desc.empty() && kps.empty();  // a frame with no corner at all is a frame with no features, not a failure
    }
    out->points.reserve(kps.size());
    for (const cv::KeyPoint& k : kps) {
      KeyPointRec r;
      r.x = k.pt.x;
      r.y = k.pt.y;
      r.size = k.size;
      r.angle = k.angle;
      r.response = k.response;
      r.octave = k.octave;
      out->points.push_back(r);
    }
    out->descriptors.resize(kps.size() * kDescriptorBytes);
    for (int i = 0; i < desc.rows; ++i) std::memcpy(out->descriptors.data() + static_cast<std::size_t>(i) * kDescriptorBytes, desc.ptr(i), kDescriptorBytes);
    out->ns = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - t0).count();
    return true;
  }

 private:
  cv::Ptr<cv::ORB> orb_;
};

}  // namespace

std::unique_ptr<KeyframeDescriber> make_orb_describer(int max_features) { return std::make_unique<OrbDescriber>(max_features); }

}  // namespace slam
}  // namespace rover
