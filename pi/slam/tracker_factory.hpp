// Makes roverslam's camera front end without main.cpp including OpenCV: OpenCV's headers declare a
// cv::Event that clang-tidy's forward-declaration check reads against rover::bno08x::Event in the same
// translation unit, and a factory keeps OpenCV in the one file that needs it (tracker_factory.cpp,
// built only where OpenCV 5.1.0 is).
#ifndef ROVER_SLAM_TRACKER_FACTORY_HPP
#define ROVER_SLAM_TRACKER_FACTORY_HPP

#include <memory>

#include "frame_result.hpp"

namespace rover {
namespace slam {

// A CvTracker (front_end.hpp) for frames of width x height, with OpenCV's thread count set to
// cv_threads and the stage times read from clock. Its buffers (and OpenCV's) are made before it
// returns.
std::unique_ptr<ImageTracker> make_cv_tracker(const CoreConfig& core, int cv_threads, ClockFn clock, int width, int height);

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_TRACKER_FACTORY_HPP
