// pi/tof/tof_transport.hpp: the byte path between the time-of-flight reader and the sensor (rover-bot#143).
// Header-only C++17, standard library and Linux i2c-dev only; no ST code in here.
//
// The VL53L8CX takes a 16-bit register address, high byte first, and then data; the address counts up
// by one per data byte for as long as the host goes on [doc: DS14161 section 4, "sequential write",
// "sequential read"]. A read is a write of the two address bytes, a repeated start and the read.
// Transport is exactly that, one bus transaction per call, so the reader runs on the kernel's
// i2c-dev (LinuxI2cTransport) or on a simulated sensor (pi/tof/sim_sensor.hpp), and so that anything
// else that must share a software bus can interleave between two calls.
//
// What the transport counts is what the owner needs to see about the bus (tof_dump --stats): the
// transactions, the data bytes, the bits on the wire, and the time the kernel kept the caller in the
// call (the software bus busy-waits for every bit, docs/2026-12-07-imu-own-bus.md).
#ifndef ROVER_TOF_TOF_TRANSPORT_HPP
#define ROVER_TOF_TOF_TRANSPORT_HPP

#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <ctime>

#include <fcntl.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <unistd.h>

#if defined(__has_include)
#if __has_include(<linux/i2c-dev.h>) && __has_include(<linux/i2c.h>)
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#define ROVER_TOF_HAVE_I2C_RDWR 1
#endif
#endif
#ifndef ROVER_TOF_HAVE_I2C_RDWR
#define ROVER_TOF_HAVE_I2C_RDWR 0
#endif

namespace rover {
namespace tof {

inline std::int64_t boot_ns() {
  timespec ts;
  clock_gettime(CLOCK_BOOTTIME, &ts);
  return static_cast<std::int64_t>(ts.tv_sec) * 1000000000 + ts.tv_nsec;
}

struct BusCounters {
  std::uint64_t transactions = 0;
  std::uint64_t failed = 0;       // transactions that returned an error
  std::uint64_t bytes = 0;        // data bytes asked for, the register address not counted
  std::uint64_t wire_bits = 0;    // address bytes, data bytes with their acknowledge bit, starts and stops
  std::int64_t bus_ns = 0;        // time spent inside the calls (on the software bus, the busy-wait)
};

// A transaction on the wire: 9 bits a byte (8 and the acknowledge), start and stop; a read has one more
// start and its own address byte.
inline std::uint64_t wire_bits_write(std::size_t n) { return 9 * (1 + 2 + n) + 2; }
inline std::uint64_t wire_bits_read(std::size_t n) { return 9 * (1 + 2) + 1 + 9 * (1 + n) + 2; }

class Transport {
 public:
  Transport() = default;
  Transport(const Transport&) = delete;
  Transport& operator=(const Transport&) = delete;
  virtual ~Transport() = default;

  // 0 on success, else an errno (ENXIO: nobody answered at the address; EIO and ETIMEDOUT: a bus
  // fault). Both are one transaction of n data bytes after the two address bytes of `reg`.
  virtual int write(std::uint16_t reg, const std::uint8_t* data, std::size_t n) = 0;
  virtual int read(std::uint16_t reg, std::uint8_t* data, std::size_t n) = 0;

  // The longest data a single transaction may carry here; the port splits longer ones, so a
  // transaction is short enough for another device on the same software bus to get in between.
  virtual std::size_t max_transfer() const { return 128; }

  virtual void sleep_ms(std::uint32_t ms) {
    timespec ts;
    ts.tv_sec = ms / 1000;
    ts.tv_nsec = static_cast<long>(ms % 1000) * 1000000L;
    while (nanosleep(&ts, &ts) != 0 && errno == EINTR) {
    }
  }
  virtual std::int64_t now_ns() { return boot_ns(); }

  const BusCounters& counters() const { return counters_; }
  void reset_counters() { counters_ = BusCounters{}; }

 protected:
  BusCounters counters_;
};

// The sensor on /dev/i2c-N at one 7-bit address (0x29 for the VL53L8CX, which ST writes as 0x52 [doc])
// through the kernel's I2C_RDWR ioctl: a read is ONE ioctl with a repeated start, so no other device
// can take the bus between the address and the data.
class LinuxI2cTransport final : public Transport {
 public:
  explicit LinuxI2cTransport(std::size_t max_transfer = 128) : max_transfer_(max_transfer) {}
  ~LinuxI2cTransport() override { close(); }

  // False and errno on failure. I2C_SLAVE is not used: I2C_RDWR carries the address itself, and a
  // kernel driver that owns the address does not stop a plain read, so the address is checked only by
  // the sensor answering.
  bool open(const char* dev = "/dev/i2c-3", int address = 0x29) {
    close();
#if ROVER_TOF_HAVE_I2C_RDWR
    fd_ = ::open(dev, O_RDWR | O_CLOEXEC);
    if (fd_ < 0) return false;
    address_ = static_cast<std::uint16_t>(address);
    return true;
#else
    (void)dev;
    (void)address;
    errno = ENOSYS;
    return false;
#endif
  }
  void close() {
    if (fd_ >= 0) ::close(fd_);
    fd_ = -1;
  }
  bool is_open() const { return fd_ >= 0; }
  // Whether `path` (a symlink is followed) still names the node that is open here: false once an unplugged adapter's node is gone,
  // or the path leads to another one (tof_node.hpp).
  bool names(const char* path) const {
    struct stat open_node, now;
    return fd_ >= 0 && ::fstat(fd_, &open_node) == 0 && ::stat(path, &now) == 0 && open_node.st_dev == now.st_dev && open_node.st_ino == now.st_ino;
  }
  std::size_t max_transfer() const override { return max_transfer_; }

  int write(std::uint16_t reg, const std::uint8_t* data, std::size_t n) override {
#if ROVER_TOF_HAVE_I2C_RDWR
    if (fd_ < 0) return EBADF;
    if (n > kMaxBuffer) return EMSGSIZE;
    std::uint8_t buf[2 + kMaxBuffer];
    buf[0] = static_cast<std::uint8_t>(reg >> 8);
    buf[1] = static_cast<std::uint8_t>(reg & 0xFF);
    if (n != 0) std::memcpy(buf + 2, data, n);
    i2c_msg msg;
    msg.addr = address_;
    msg.flags = 0;
    msg.len = static_cast<std::uint16_t>(2 + n);
    msg.buf = buf;
    return transfer(&msg, 1, n, wire_bits_write(n));
#else
    (void)reg;
    (void)data;
    (void)n;
    return ENOSYS;
#endif
  }

  int read(std::uint16_t reg, std::uint8_t* data, std::size_t n) override {
#if ROVER_TOF_HAVE_I2C_RDWR
    if (fd_ < 0) return EBADF;
    if (n > kMaxBuffer) return EMSGSIZE;
    std::uint8_t addr[2] = {static_cast<std::uint8_t>(reg >> 8), static_cast<std::uint8_t>(reg & 0xFF)};
    i2c_msg msgs[2];
    msgs[0].addr = address_;
    msgs[0].flags = 0;
    msgs[0].len = 2;
    msgs[0].buf = addr;
    msgs[1].addr = address_;
    msgs[1].flags = I2C_M_RD;
    msgs[1].len = static_cast<std::uint16_t>(n);
    msgs[1].buf = data;
    return transfer(msgs, 2, n, wire_bits_read(n));
#else
    (void)reg;
    (void)data;
    (void)n;
    return ENOSYS;
#endif
  }

 private:
  static constexpr std::size_t kMaxBuffer = 4096;

#if ROVER_TOF_HAVE_I2C_RDWR
  int transfer(i2c_msg* msgs, std::size_t count, std::size_t data_bytes, std::uint64_t bits) {
    i2c_rdwr_ioctl_data req;
    req.msgs = msgs;
    req.nmsgs = static_cast<std::uint32_t>(count);
    const std::int64_t t0 = boot_ns();
    int rc;
    do {
      rc = ioctl(fd_, I2C_RDWR, &req);
    } while (rc < 0 && errno == EINTR);
    const int e = errno;
    counters_.bus_ns += boot_ns() - t0;
    ++counters_.transactions;
    counters_.bytes += data_bytes;
    counters_.wire_bits += bits;
    if (rc < 0) {
      ++counters_.failed;
      return e != 0 ? e : EIO;
    }
    if (static_cast<std::size_t>(rc) != count) {
      ++counters_.failed;
      return EIO;
    }
    return 0;
  }
#endif

  int fd_ = -1;
  std::uint16_t address_ = 0x29;
  std::size_t max_transfer_;
};

}  // namespace tof
}  // namespace rover

#endif  // ROVER_TOF_TOF_TRANSPORT_HPP
