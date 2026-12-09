// The only place OpenCV's headers are included. Everything of the rover's that uses OpenCV includes
// "cv.hpp", so the review's rules (rover-bot#37, dependency review of OpenCV 5.1.0 from source,
// conditions 8 and 9) have one place to be read and one place to be enforced.
//
// Built from source, static, six modules only: core, flann, geometry, imgproc, features, video
// (pi/build-opencv.sh; `make opencv` here, `make cross-opencv` for the Pi). Nothing else exists to link.
//
// Rules for code (condition 8):
//   * Include only what is below: core, geometry, features, video/tracking, imgproc. Never
//     <opencv2/calib3d.hpp> (a compat header for modules that are not built) and no imgcodecs,
//     videoio or highgui (no JPEG here: libturbojpeg decodes, the camera is rovercam's).
//   * 5.x moved things: goodFeaturesToTrack, FAST, ORB, BFMatcher are in `features`; the pose,
//     homography, RANSAC and distortion functions in `geometry`; calcOpticalFlowPyrLK in `video`.
//   * SolvePnPMethod by its name (cv::SOLVEPNP_ITERATIVE, ...), never by an integer: the integers
//     changed in 5.x, and DLS and UPNP are gone. Never store one in a config file.
//   * No cv::putText or cv::getTextSize: they throw without HarfBuzz, which is not built.
//   * Call cv::setNumThreads(n) at startup, n <= 2 on the Pi unless a measurement on the Pi says
//     otherwise (the pool's workers spin before they sleep, and the Pi's fourth core belongs to
//     roverd and rovercam). cv::setNumThreads(0) runs on the calling thread alone.
//   * cv::FileStorage only on our own files (calibration), never on input from the network: its
//     YAML/JSON/XML parsers are for trusted files. The environment cannot change OpenCV's
//     behaviour (OPENCV_DISABLE_ENV_SUPPORT); tune in code.
// Two bugs of 5.1.0 that are fixed only after it (condition 9):
//   * Use the classic cv::RANSAC or cv::LMEDS with findHomography, estimateAffinePartial2D and
//     solvePnPRansac. Never the cv::USAC_* methods or the cv::UsacParams overloads (an
//     out-of-bounds read in getLambda).
//   * Match descriptors with cv::BFMatcher(cv::NORM_HAMMING) only. No cv::FlannBasedMatcher and no
//     LSH index (the NEON Hamming distance reads past the end).
// Link through pi/vision/CMakeLists.txt (find_package CONFIG, exact version, --exclude-libs).
#pragma once

#include <opencv2/core.hpp>
#include <opencv2/core/utility.hpp>   // cv::setNumThreads, cv::getBuildInformation: part of core
#include <opencv2/features.hpp>
#include <opencv2/geometry.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

#if defined(CV_VERSION_MAJOR) && (CV_VERSION_MAJOR != 5 || CV_VERSION_MINOR != 1)   // (undefined only for a static analyser without the headers)
#error "rover code is written for the reviewed OpenCV 5.1 (pi/build-opencv.sh); another version needs a new review"
#endif
#ifdef OPENCV_CALIB3D_HPP
#error "opencv2/calib3d.hpp was included: it is not built; use geometry.hpp, features.hpp, video/tracking.hpp"
#endif
