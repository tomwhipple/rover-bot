#include "tracker_factory.hpp"

#include "front_end.hpp"

namespace rover {
namespace slam {

std::unique_ptr<ImageTracker> make_cv_tracker(const CoreConfig& core, int cv_threads, ClockFn clock, int width, int height) {
  cv::setNumThreads(cv_threads);
  auto tracker = std::make_unique<CvTracker>(core.camera, FrontEndParams(), width, height);
  tracker->set_clock(clock);
  return tracker;
}

}  // namespace slam
}  // namespace rover
