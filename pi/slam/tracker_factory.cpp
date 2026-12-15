#include "tracker_factory.hpp"

#include "front_end.hpp"

namespace rover {
namespace slam {

std::unique_ptr<ImageTracker> make_cv_tracker(const CoreConfig& core, int cv_threads, ClockFn clock, int width, int height) {
  cv::setNumThreads(cv_threads);
  FrontEndParams front;
  if (core.twin_profile) front.derotate = false;  // the twin's gyro has no head pitch and no rolling shutter
  if (core.corner_min_eig > 0.0) front.corner_min_eig = core.corner_min_eig;
  if (core.floor_corner_min_eig > 0.0) front.floor_corner_min_eig = core.floor_corner_min_eig;
  auto tracker = std::make_unique<CvTracker>(core.camera, front, width, height);
  tracker->set_clock(clock);
  return tracker;
}

}  // namespace slam
}  // namespace rover
