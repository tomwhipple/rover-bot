// Makes the keyframes' corner-feature finder without the including file seeing OpenCV (the same reason as
// tracker_factory.hpp): ORB from OpenCV's features module, built only where OpenCV 5.1.0 is (orb_describer.cpp).
#ifndef ROVER_SLAM_ORB_DESCRIBER_HPP
#define ROVER_SLAM_ORB_DESCRIBER_HPP

#include <memory>

#include "keyframe.hpp"

namespace rover {
namespace slam {

// ORB with up to `max_features` keypoints (kMaxFeatures at most), 8 levels at 1.2: 32-byte binary descriptors, to be
// compared later with cv::BFMatcher(cv::NORM_HAMMING) only. Called from the station worker, never per frame.
std::unique_ptr<KeyframeDescriber> make_orb_describer(int max_features);

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_ORB_DESCRIBER_HPP
