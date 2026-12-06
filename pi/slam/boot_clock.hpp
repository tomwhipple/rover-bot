// pi/slam/boot_clock.hpp: the boot clock (CLOCK_BOOTTIME, ns), the one clock everything roverslam
// fuses is stamped on, and a sleep on it. clock_gettime is a vDSO call on the Pi: no system call.
#ifndef ROVER_SLAM_BOOT_CLOCK_HPP
#define ROVER_SLAM_BOOT_CLOCK_HPP

#include <cerrno>
#include <cstdint>
#include <ctime>

namespace rover {
namespace slam {

inline std::int64_t boot_ns() {
  timespec ts;
  clock_gettime(CLOCK_BOOTTIME, &ts);
  return static_cast<std::int64_t>(ts.tv_sec) * 1000000000 + ts.tv_nsec;
}

inline std::int64_t wall_ns() {
  timespec ts;
  clock_gettime(CLOCK_REALTIME, &ts);
  return static_cast<std::int64_t>(ts.tv_sec) * 1000000000 + ts.tv_nsec;
}

// Sleeps until the boot-clock time t_ns, or until a signal handler runs (then returns early).
inline void sleep_until_boot(std::int64_t t_ns) {
  timespec ts;
  ts.tv_sec = static_cast<time_t>(t_ns / 1000000000);
  ts.tv_nsec = static_cast<long>(t_ns % 1000000000);
  clock_nanosleep(CLOCK_BOOTTIME, TIMER_ABSTIME, &ts, nullptr);
}

inline void sleep_for_ns(std::int64_t ns) { sleep_until_boot(boot_ns() + ns); }

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_BOOT_CLOCK_HPP
