// pi/tof/tof_source.hpp: the VL53L8CX reader (vl53l8cx.hpp) as roverslam's time-of-flight source (pi/slam/tof_read_loop.hpp
// TofSource; rover-bot#228, docs/2026-12-15-tof-in-roverslam.md), on the software I2C bus it shares with the IMU.
//
// THE SHARED BUS. Bus 3 is a bit-banged bus (pi/board-imu.sh): the kernel holds it for the whole of each transaction and busy-waits
// every bit, and the IMU's reader (pi/imu/bno08x.hpp) polls it every 4 ms on its own thread. The sensor's driver asks for long
// transfers (a 452-byte frame, 84 KB of firmware at each start). SharedBus, between the reader and the kernel's bus, keeps the IMU's
// polls going:
//   * no transaction carries more than `chunk` bytes (the platform layer cuts every long transfer: vl53l8cx_port.hpp). At 128, the
//     length the bench ran tof_dump with on 2026-12-14, a transaction holds the bus about 8 ms on the 150 kHz software bus: the
//     longest the IMU waits behind the sensor, a third of one frame read;
//   * after each transaction the reader's thread sleeps `yield_ms` before the next, so an IMU poll that came while the bus was held
//     gets it next. The kernel's bus lock is not a queue: without a pause the thread that just let go of it may take it again
//     before the waiting one wakes, and a frame's four chunks (or the firmware's 670) go out back to back;
//   * once the cancel flag is set (roverslam is stopping), every call returns ECANCELED without touching the bus and the driver's
//     waits end, so a start in the middle of its firmware upload ends within one transaction.
#ifndef ROVER_TOF_TOF_SOURCE_HPP
#define ROVER_TOF_TOF_SOURCE_HPP

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <functional>
#include <string>
#include <utility>

#include "../slam/tof_read_loop.hpp"
#include "vl53l8cx.hpp"

namespace rover {
namespace tof {

class SharedBus final : public Transport {
 public:
  SharedBus(Transport& inner, std::size_t chunk, std::uint32_t yield_ms) : inner_(inner), chunk_(std::max<std::size_t>(1, chunk)), yield_ms_(yield_ms) {}

  void set_cancel(const std::atomic<bool>* flag) { cancel_ = flag; }
  bool cancelled() const { return cancel_ != nullptr && cancel_->load(std::memory_order_acquire); }
  std::uint64_t refused() const { return refused_; }  // calls refused after the cancel
  Transport& inner() { return inner_; }

  std::size_t max_transfer() const override { return std::min(inner_.max_transfer(), chunk_); }
  std::int64_t now_ns() override { return inner_.now_ns(); }

  int write(std::uint16_t reg, const std::uint8_t* data, std::size_t n) override {
    if (cancelled()) return refuse();
    const int e = inner_.write(reg, data, n);
    let_go();
    return e;
  }

  int read(std::uint16_t reg, std::uint8_t* data, std::size_t n) override {
    if (cancelled()) return refuse();
    const int e = inner_.read(reg, data, n);
    let_go();
    return e;
  }

  // The driver's waits (10 ms turns while it polls a status, and its start-up pauses), in slices that end at the cancel.
  void sleep_ms(std::uint32_t ms) override {
    while (ms > 0 && !cancelled()) {
      const std::uint32_t s = std::min<std::uint32_t>(ms, 10);
      inner_.sleep_ms(s);
      ms -= s;
    }
  }

 private:
  int refuse() {
    ++refused_;
    return ECANCELED;
  }
  void let_go() {
    if (yield_ms_ > 0) inner_.sleep_ms(yield_ms_);
  }

  Transport& inner_;
  std::size_t chunk_;
  std::uint32_t yield_ms_;
  const std::atomic<bool>* cancel_ = nullptr;
  std::uint64_t refused_ = 0;
};

class Vl53l8cxSource final : public rover::slam::TofSource {
 public:
  using Sleeper = std::function<void(std::int64_t)>;  // sleeps until a boot-clock time; empty: the boot clock itself

  // `inner`: the sensor's bus (LinuxI2cTransport on the rover, a simulated sensor in the tests); `where`: what the log calls it.
  Vl53l8cxSource(Transport& inner, const Config& cfg, std::size_t chunk, std::uint32_t yield_ms, std::string where, Sleeper sleeper = Sleeper())
      : bus_(inner, chunk, yield_ms), reader_(bus_, cfg), where_(std::move(where)), sleeper_(std::move(sleeper)) {}

  std::int64_t now_ns() override { return bus_.now_ns(); }

  void sleep_until(std::int64_t t_ns) override {
    if (sleeper_) {
      sleeper_(t_ns);
      return;
    }
    timespec ts;
    ts.tv_sec = static_cast<time_t>(t_ns / 1000000000);
    ts.tv_nsec = static_cast<long>(t_ns % 1000000000);
    clock_nanosleep(CLOCK_BOOTTIME, TIMER_ABSTIME, &ts, nullptr);
  }

  std::int64_t step(const std::function<void(const rover::slam::TofFrame&)>& on_frame) override {
    return reader_.step([&](const Frame& f) { on_frame(f); });
  }

  rover::slam::TofReaderCounts counts() const override {
    const Stats& s = reader_.stats();
    rover::slam::TofReaderCounts c;
    c.running = reader_.state() == State::kRunning;
    c.attempts = s.attempts;
    c.failed_attempts = s.failed_attempts;
    c.restarts = s.restarts;
    c.bad_frame_restarts = s.bad_frame_restarts;
    c.frames = s.frames;
    c.frames_lost = s.frames_lost;
    c.corrupted = s.corrupted;
    c.rejected = s.rejected;
    c.bus_errors = s.bus_errors;
    c.timeouts = s.timeouts;
    c.wrong_device = s.wrong_device;
    c.last_errno = s.last_errno;
    c.last_start_ns = s.last_start_ns;
    c.max_frame_gap_ns = s.max_frame_gap_ns;
    return c;
  }

  void set_cancel(const std::atomic<bool>* flag) override { bus_.set_cancel(flag); }
  bool shutdown() override { return reader_.shutdown(); }

  std::string describe() const override {
    char b[160];
    std::snprintf(b, sizeof b, "VL53L8CX %dx%d at %d Hz on %s", reader_.config().side, reader_.config().side, reader_.config().hz, where_.c_str());
    return b;
  }

  const Vl53l8cx& reader() const { return reader_; }
  const SharedBus& bus() const { return bus_; }

 private:
  SharedBus bus_;   // before reader_: the reader holds a reference to it
  Vl53l8cx reader_;
  std::string where_;
  Sleeper sleeper_;
};

}  // namespace tof
}  // namespace rover

#endif  // ROVER_TOF_TOF_SOURCE_HPP
