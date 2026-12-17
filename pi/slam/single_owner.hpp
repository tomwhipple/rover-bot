// pi/slam/single_owner.hpp: one program at a time per device on an I2C bus. Two readers of one device would take each other's packets
// (the BNO085: the hub starts over) or start it over under each other (the VL53L8CX: its firmware goes over the bus again), so a program
// that reads a device holds a lock on it, and a second one is refused, saying who may be in the way: roverslam (the service, or a make
// slam-record that did not stop it), imu_dump or tof_dump (rover-bot#240 gap 11: the bench tools take it too).
//
// The lock is the DEVICE's, not the bus's: an open-file-description record lock (F_OFD_SETLK) on one byte of the bus's device node, the
// byte at the device's 7-bit address. So roverslam reading the IMU (0x4B on /dev/i2c-3) and tof_dump reading the time-of-flight sensor
// (0x29 on the same bus) run side by side, as the bench needs (docs/2026-12-09-tof-pi-side.md, step 5), while two readers of one device
// cannot. The kernel drops the lock when the holder closes the node or ends, however it ends, so nothing is left behind to clean up. It is
// advisory, on the device node itself: it works across users and needs no file of ours. An OFD lock belongs to its open file
// description, so a second lock in the same process is refused as well (what two roverslam threads on one device would be).
#ifndef ROVER_SLAM_SINGLE_OWNER_HPP
#define ROVER_SLAM_SINGLE_OWNER_HPP

#include <fcntl.h>
#include <unistd.h>

#include <cerrno>
#include <cstdio>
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

  // True when this open of `path` now holds the device at `addr` (0..127). False, with the reason in *err, when another program (or
  // another lock in this one) holds it, or the node cannot be opened for writing (what reading a device on the bus needs anyway).
  bool acquire(const std::string& path, int addr, std::string* err) {
    release();
    char dev[16];
    std::snprintf(dev, sizeof dev, "0x%02X", static_cast<unsigned>(addr) & 0xFFu);
    if (addr < 0 || addr > 0x7F) {
      *err = std::string("cannot lock ") + path + " at " + dev + ": not a 7-bit I2C address";
      return false;
    }
    fd_ = ::open(path.c_str(), O_RDWR | O_CLOEXEC);
    if (fd_ < 0) {
      *err = std::string("cannot open ") + path + ": " + std::strerror(errno);
      return false;
    }
    struct flock fl;
    std::memset(&fl, 0, sizeof fl);
    fl.l_type = F_WRLCK;
    fl.l_whence = SEEK_SET;
    fl.l_start = addr;
    fl.l_len = 1;
    fl.l_pid = 0;  // (an OFD lock: must be 0)
    if (::fcntl(fd_, F_OFD_SETLK, &fl) != 0) {
      const int e = errno;
      *err = e == EAGAIN || e == EACCES
                 ? path + " at " + dev + " is in use by another program: roverslam (the service: systemctl stop roverslam), imu_dump or tof_dump"
                 : std::string("cannot lock ") + path + " at " + dev + ": " + std::strerror(e);
      release();
      return false;
    }
    return true;
  }

  bool held() const { return fd_ >= 0; }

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
