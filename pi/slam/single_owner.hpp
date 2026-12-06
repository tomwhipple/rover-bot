// pi/slam/single_owner.hpp: one roverslam at a time may use the IMU. Two readers on the BNO085's I2C bus
// would take each other's packets and start the hub over, so the process that opens the device first
// holds a flock on its node and a second one refuses to start, saying who is in the way (the service, or
// a make slam-record that did not stop it). The kernel drops the lock when the process ends, however it
// ends, so nothing is left behind to clean up. The lock is advisory, on the device node itself: it works
// across users and needs no file of ours.
#ifndef ROVER_SLAM_SINGLE_OWNER_HPP
#define ROVER_SLAM_SINGLE_OWNER_HPP

#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <string>

namespace rover {
namespace slam {

class DeviceLock {
 public:
  DeviceLock() = default;
  DeviceLock(const DeviceLock&) = delete;
  DeviceLock& operator=(const DeviceLock&) = delete;
  ~DeviceLock() { release(); }

  // True when this process now holds the lock on `path`. False, with the reason in *err, when another
  // open file description holds it, or the path cannot be opened.
  bool acquire(const std::string& path, std::string* err) {
    release();
    fd_ = ::open(path.c_str(), O_RDONLY | O_CLOEXEC);
    if (fd_ < 0) {
      *err = std::string("cannot open ") + path + ": " + std::strerror(errno);
      return false;
    }
    if (::flock(fd_, LOCK_EX | LOCK_NB) != 0) {
      *err = errno == EWOULDBLOCK ? path + " is in use by another roverslam (the service: systemctl stop roverslam)"
                                  : std::string("cannot lock ") + path + ": " + std::strerror(errno);
      release();
      return false;
    }
    return true;
  }

  void release() {
    if (fd_ >= 0) ::close(fd_);
    fd_ = -1;
  }

 private:
  int fd_ = -1;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_SINGLE_OWNER_HPP
