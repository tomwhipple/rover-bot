// pi/tof/tof_node.hpp: the time-of-flight sensor's device node, held as a thing that can come and go (rover-bot#143, option C: the
// sensor on a bus of its own behind a USB adapter, named /dev/i2c-tof by pi/60-rover-i2c-tof.rules). Header-only C++17.
//
// Bus 3 is there from boot to power off. A USB adapter is not: it may be missing at the start, enumerate after roverslam, or drop
// off and come back. NodeTransport is the bus transport plus the sensor's lock (pi/slam/single_owner.hpp), by path:
//   * ready() opens the node and takes the lock, or says why not: "not there" (absent()) or in use by another program;
//   * a call that fails looks whether the path still names the node that is open. When it does not, BOTH descriptors are closed and the call
//     returns ENODEV; every later call tries ready() again, so the reader's own retries (0.2 s doubling to 5 s) find it when it is back.
//
// WHY THE DESCRIPTORS MUST BE CLOSED. The kernel's i2c_del_adapter(), which i2c-tiny-usb calls when it is unplugged, removes the node and
// then waits until the last open descriptor of it is closed (drivers/i2c/i2c-core-base.c: wait_for_completion(&adap->dev_released);
// i2c-dev.c: an open node holds a reference to its adapter). It waits in the USB hub's worker. So a program that keeps the dead node open
// keeps the adapter from ever coming back, and other USB devices from being noticed [read in rpi-6.12.y; not tried on the rover].
#ifndef ROVER_TOF_TOF_NODE_HPP
#define ROVER_TOF_TOF_NODE_HPP

#include <sys/stat.h>

#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <utility>

#include "../slam/single_owner.hpp"
#include "tof_transport.hpp"

namespace rover {
namespace tof {

// Whether two device paths are one bus: the same name, or names of the same node (a symlink such as /dev/i2c-tof followed).
// A name that is not there is no bus's name but its own.
inline bool same_bus(const std::string& a, const std::string& b) {
  if (a == b) return true;
  struct stat sa, sb;
  if (::stat(a.c_str(), &sa) != 0 || ::stat(b.c_str(), &sb) != 0) return false;
  if (S_ISCHR(sa.st_mode) && S_ISCHR(sb.st_mode)) return sa.st_rdev == sb.st_rdev;
  return sa.st_dev == sb.st_dev && sa.st_ino == sb.st_ino;
}

// One thread at a time: the caller's before the reader's thread runs, then the reader's.
class NodeTransport final : public Transport {
 public:
  NodeTransport(std::string path, int address, std::size_t max_transfer) : path_(std::move(path)), address_(address), bus_(max_transfer) {}

  // True when the node is open and the sensor's lock held (opened and taken now if need be). False: *why says which is missing, and nothing
  // is left open. It never touches the bus, so it cannot hang on one.
  bool ready(std::string* why) {
    if (bus_.is_open() && lock_.held()) return true;
    close();
    absent_ = false;
    if (!bus_.open(path_.c_str(), address_)) {
      const int e = errno;
      last_errno_ = e;
      absent_ = e == ENOENT || e == ENODEV || e == ENXIO;
      *why = absent_ ? path_ + " is not there (" + std::strerror(e) + "): its I2C bus is not loaded, or its USB adapter is not plugged in; make board-tof says which"
                     : "cannot open " + path_ + ": " + std::strerror(e);
      return false;
    }
    if (!lock_.acquire(path_, address_, why)) {
      last_errno_ = EBUSY;
      bus_.close();
      return false;
    }
    return true;
  }

  bool absent() const { return absent_; }            // the last ready() failed because there is no such node
  bool is_open() const { return bus_.is_open(); }
  std::uint64_t times_gone() const { return gone_; }  // how often an open node went away under the reader
  const BusCounters& bus_counters() const { return bus_.counters(); }

  std::size_t max_transfer() const override { return bus_.max_transfer(); }

  int write(std::uint16_t reg, const std::uint8_t* data, std::size_t n) override {
    std::string why;
    if (!ready(&why)) return last_errno_ == ENOENT ? ENODEV : last_errno_;
    return after(bus_.write(reg, data, n));
  }
  int read(std::uint16_t reg, std::uint8_t* data, std::size_t n) override {
    std::string why;
    if (!ready(&why)) return last_errno_ == ENOENT ? ENODEV : last_errno_;
    return after(bus_.read(reg, data, n));
  }

 private:
  void close() {
    bus_.close();
    lock_.release();
  }

  // The driver answers EIO for an unplugged adapter as for a bad transfer, so the errno does not tell: the path does.
  int after(int e) {
    if (e == 0 || bus_.names(path_.c_str())) return e;
    ++gone_;
    close();
    return ENODEV;
  }

  std::string path_;
  int address_;
  LinuxI2cTransport bus_;
  rover::slam::DeviceLock lock_;
  bool absent_ = false;
  int last_errno_ = 0;
  std::uint64_t gone_ = 0;
};

}  // namespace tof
}  // namespace rover

#endif  // ROVER_TOF_TOF_NODE_HPP
